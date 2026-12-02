//! Embassy time driver on a GPT channel: GPT320 (`time-driver-gpt320`, the M85's default) or
//! GPT321 (`time-driver-gpt321`, the M33's). Each core's image picks its own.
//!
//! The channel counts up over the full 32 bits at PCLKD / 4 = 62.5 MHz (GTCR.TPCS = GTCLK/4, GTCLK =
//! PCLKD through the synchronous path). A `period` counter is kept beside it, the usual Embassy
//! two-half-period scheme (as in `embassy-stm32`'s timer driver):
//! - `period` goes up at overflow (counter wraps to 0; the channel's `GPTn_OVF` on `IEL0`) and at
//!   the half (counter reaches 0x8000_0000; compare B, `GPTn_CCMPB` on `IEL1`);
//! - so the counter is in the lower half when `period` is even and the upper half when odd, and
//!   `now()` can tell whether a period start raced its read.
//!
//! Compare A (`GPTn_CCMPA` on `IEL2`) is the alarm. The slots are the running core's own. Its NVIC slot is unmasked only when the alarm
//! falls within the next 3/4 of a counter lap, so its 32-bit compare value is unambiguous.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicU32, Ordering, compiler_fence};

use critical_section::CriticalSection;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::icu::{self, Event, Iel};
use crate::pac;

const SLOT_OVF: Iel = Iel::IEL0;
const SLOT_HALF: Iel = Iel::IEL1;
const SLOT_ALARM: Iel = Iel::IEL2;

const BITS: u32 = 32;
const PERIOD_TICKS: u64 = 1 << (BITS - 1);
const HALF_COUNTER: u32 = 1 << (BITS - 1); // raw-reg: a counter value, not a register bit
/// Arm the alarm compare once the alarm is closer than this to the start of the current period.
const ARM_AHEAD: u64 = 3 << (BITS - 2);

const TICK_HZ: u32 = 62_500_000;
const PCLKD_HZ: u32 = 250_000_000;
// The tick rate embassy-time is built for (tick-hz-62_500_000) is PCLKD / 4.
const _: () = core::assert!(PCLKD_HZ / 4 == TICK_HZ && embassy_time_driver::TICK_HZ == TICK_HZ as u64);

/// GTCR (22.2.13): MD = 0 saw-wave PWM, TPCS = 0b0010 GTCLK/4, CST running or not.
fn gtcr(run: bool) -> pac::gpt32::regs::Gtcr {
    let mut v = pac::gpt32::regs::Gtcr(0);
    v.set_md(0);
    v.set_tpcs(0b0010);
    v.set_cst(run);
    v
}
#[cfg(all(feature = "time-driver-gpt320", feature = "time-driver-gpt321"))]
compile_error!("embassy-ra: enable one time driver, time-driver-gpt320 or time-driver-gpt321");

/// What differs between the channels: registers, claim index, ICU events (User's Manual Table
/// 14.5) and the MSTPCRE module stop bit (11.2.10).
struct Channel {
    name: &'static str,
    regs: pac::gpt32::Gpt32,
    peripheral: u16,
    ovf: Event,
    ccmpb: Event,
    ccmpa: Event,
    module: crate::shared::Module,
}

#[cfg(feature = "time-driver-gpt320")]
const CH: Channel = Channel {
    name: "GPT320",
    regs: pac::GPT320,
    peripheral: crate::peripheral_index::GPT320,
    ovf: Event::GPT0_OVF,
    ccmpb: Event::GPT0_CCMPB,
    ccmpa: Event::GPT0_CCMPA,
    module: crate::shared::Module::Gpt320,
};

#[cfg(feature = "time-driver-gpt321")]
const CH: Channel = Channel {
    name: "GPT321",
    regs: pac::GPT321,
    peripheral: crate::peripheral_index::GPT321,
    ovf: Event::GPT1_OVF,
    ccmpb: Event::GPT1_CCMPB,
    ccmpa: Event::GPT1_CCMPA,
    module: crate::shared::Module::Gpt321,
};

fn gpt() -> pac::gpt32::Gpt32 {
    CH.regs
}

/// The period count where `counter` belongs, given the current `period`: `period` itself when
/// the counter's half matches its parity, else the next one.
fn calc_now(period: u32, counter: u32) -> u64 {
    ((period as u64) << (BITS - 1)) + ((counter ^ ((period & 1) << (BITS - 1))) as u64)
}

struct AlarmState {
    timestamp: Cell<u64>,
}

pub(crate) struct GptDriver {
    period: AtomicU32,
    alarm: Mutex<CriticalSectionRawMutex, AlarmState>,
    queue: Mutex<CriticalSectionRawMutex, RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: GptDriver = GptDriver {
    period: AtomicU32::new(0),
    alarm: Mutex::const_new(CriticalSectionRawMutex::new(), AlarmState { timestamp: Cell::new(u64::MAX) }),
    queue: Mutex::new(RefCell::new(Queue::new())),
});

impl GptDriver {
    fn init(&'static self, _cs: CriticalSection, priority: crate::interrupt::Priority) {
        let pclkd = crate::rcc::clocks().pclkd.0;
        if pclkd != PCLKD_HZ {
            panic!(
                "time driver {} needs PCLKD = 250 MHz for 62.5 MHz ticks, have {} Hz",
                CH.name, pclkd
            );
        }

        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(CH.peripheral));
        // GTCLKCR.BPEN (synchronous PCLKD) was set by init_primary while GPT0 was still stopped.
        crate::shared::set_module_stop(CH.module, false);

        let g = gpt();
        // GTWP (22.2.1): key 0xA5, WP = 0 enables writes.
        g.gtwp().write(|w| w.set_prkey(0xA5));
        g.gtcr().write_value(gtcr(false));
        // GTUDDTYC (22.2.14): UD = 1 up-counting, UDF = 1 forces the direction now.
        g.gtuddtyc().write(|w| {
            w.set_ud(true);
            w.set_udf(true);
        });
        g.gtpr().write(|w| w.set_gtpr(u32::MAX));
        g.gtcnt().write(|w| w.set_gtcnt(0));
        g.gtccrb().write(|w| w.set_gtccr(HALF_COUNTER));
        g.gtccra().write(|w| w.set_gtccr(0));
        g.gtst().write(|_| {});
        // Only software (GTCR.CST) starts, stops and clears this counter: no hardware sources a
        // previous program may have set (GTSSR/GTPSR/GTCSR, 22.2.5-22.2.7).
        g.gtssr().write_value(pac::gpt32::regs::Gtssr(0));
        g.gtpsr().write_value(pac::gpt32::regs::Gtpsr(0));
        g.gtcsr().write_value(pac::gpt32::regs::Gtcsr(0));

        icu::bind(SLOT_OVF, CH.ovf);
        icu::bind(SLOT_HALF, CH.ccmpb);
        icu::bind(SLOT_ALARM, CH.ccmpa);
        for slot in [SLOT_OVF, SLOT_HALF, SLOT_ALARM] {
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
            use crate::interrupt::InterruptExt;
            slot.set_priority(priority);
        }
        // Safety: the handlers below are installed; no critical section relies on them masked.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(SLOT_OVF);
            cortex_m::peripheral::NVIC::unmask(SLOT_HALF);
        }

        g.gtcr().write_value(gtcr(true));
    }

    fn next_period(&self) {
        // Only the timer interrupts change the period, at one priority, so this can't race.
        let period = self.period.load(Ordering::Relaxed) + 1;
        self.period.store(period, Ordering::Relaxed);
        let t = (period as u64) * PERIOD_TICKS;

        critical_section::with(|cs| {
            let at = self.alarm.borrow(cs).timestamp.get();
            if at < t + ARM_AHEAD {
                // `set_alarm` has already written GTCCRA.
                unsafe { cortex_m::peripheral::NVIC::unmask(SLOT_ALARM) };
            }
        });
    }

    fn on_overflow(&self) {
        icu::clear(SLOT_OVF);
        self.next_period();
    }

    fn on_half(&self) {
        icu::clear(SLOT_HALF);
        self.next_period();
    }

    fn on_alarm(&self) {
        icu::clear(SLOT_ALARM);
        critical_section::with(|cs| {
            let at = self.alarm.borrow(cs).timestamp.get();
            // A compare match a lap early (masked and then unmasked with a stale pend) is not
            // the alarm: re-arm instead.
            if at <= self.now() {
                self.trigger_alarm(cs);
            } else if !self.set_alarm(cs, at) {
                self.trigger_alarm(cs);
            }
        });
    }

    fn trigger_alarm(&self, cs: CriticalSection) {
        let mut next = self.queue.borrow(cs).borrow_mut().next_expiration(self.now());
        while !self.set_alarm(cs, next) {
            next = self.queue.borrow(cs).borrow_mut().next_expiration(self.now());
        }
    }

    fn disarm(&self) {
        cortex_m::peripheral::NVIC::mask(SLOT_ALARM);
        icu::clear(SLOT_ALARM);
        cortex_m::peripheral::NVIC::unpend(SLOT_ALARM);
    }

    fn set_alarm(&self, cs: CriticalSection, timestamp: u64) -> bool {
        self.alarm.borrow(cs).timestamp.set(timestamp);

        let t = self.now();
        if timestamp <= t {
            self.disarm();
            self.alarm.borrow(cs).timestamp.set(u64::MAX);
            return false;
        }

        // Drop any compare match from the previous value before writing the new one.
        self.disarm();
        gpt().gtccra().write(|w| w.set_gtccr(timestamp as u32));

        if timestamp - t < ARM_AHEAD {
            unsafe { cortex_m::peripheral::NVIC::unmask(SLOT_ALARM) };
        }

        // The alarm may have passed while it was being set; the caller handles that.
        let t = self.now();
        if timestamp <= t {
            self.disarm();
            self.alarm.borrow(cs).timestamp.set(u64::MAX);
            return false;
        }
        true
    }

    /// Test support: move the counter to `v`, with the period moved forward to match its half.
    #[cfg(feature = "_test")]
    fn set_counter(&self, v: u32) {
        critical_section::with(|cs| {
            let g = gpt();
            g.gtcr().write_value(gtcr(false));
            // An overflow or half event already on its way through the ICU must land before its
            // flags are cleared, or it would count a period a second time: the IELSR read-backs
            // order the stop before the clears.
            cortex_m::asm::dsb();
            let _ = pac::ICU.ielsr(SLOT_OVF as usize).read();
            let _ = pac::ICU.ielsr(SLOT_HALF as usize).read();
            let upper = (v >= HALF_COUNTER) as u32;
            let mut period = self.period.load(Ordering::Relaxed) + 1;
            if period & 1 != upper {
                period += 1;
            }
            self.period.store(period, Ordering::Relaxed);
            g.gtcnt().write(|w| w.set_gtcnt(v));
            g.gtst().write(|_| {});
            for slot in [SLOT_OVF, SLOT_HALF] {
                icu::clear(slot);
                cortex_m::peripheral::NVIC::unpend(slot);
            }
            g.gtcr().write_value(gtcr(true));
            let at = self.alarm.borrow(cs).timestamp.get();
            if at != u64::MAX && !self.set_alarm(cs, at) {
                self.trigger_alarm(cs);
            }
        });
    }
}

impl Driver for GptDriver {
    fn now(&self) -> u64 {
        let period = self.period.load(Ordering::Relaxed);
        compiler_fence(Ordering::Acquire);
        let counter = gpt().gtcnt().read().gtcnt();
        calc_now(period, counter)
    }

    fn schedule_wake(&self, at: u64, waker: &core::task::Waker) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                let mut next = queue.next_expiration(self.now());
                while !self.set_alarm(cs, next) {
                    next = queue.next_expiration(self.now());
                }
            }
        })
    }
}

pub(crate) fn init(cs: CriticalSection, priority: crate::interrupt::Priority) {
    DRIVER.init(cs, priority)
}

/// Test support: set the timer's counter to `v` and re-sync the driver's period count to it.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_set_counter(v: u32) {
    DRIVER.set_counter(v)
}

/// Test support: the driver's half-period count.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_period() -> u32 {
    DRIVER.period.load(Ordering::Relaxed)
}

#[cfg(feature = "rt")]
mod handlers {
    use crate::pac::interrupt;

    #[interrupt]
    fn IEL0() {
        super::DRIVER.on_overflow();
    }

    #[interrupt]
    fn IEL1() {
        super::DRIVER.on_half();
    }

    #[interrupt]
    fn IEL2() {
        super::DRIVER.on_alarm();
    }
}
