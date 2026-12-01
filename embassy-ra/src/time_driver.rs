//! Embassy time driver on GPT320.
//!
//! GPT320 counts up over the full 32 bits at PCLKD / 4 = 62.5 MHz (GTCR.TPCS = GTCLK/4, GTCLK =
//! PCLKD through the synchronous path). A `period` counter is kept beside it, the usual Embassy
//! two-half-period scheme (as in `embassy-stm32`'s timer driver):
//! - `period` goes up at overflow (counter wraps to 0; `GPT0_OVF` on `IEL0`) and at the half
//!   (counter reaches 0x8000_0000; compare B, `GPT0_CCMPB` on `IEL1`);
//! - so the counter is in the lower half when `period` is even and the upper half when odd, and
//!   `now()` can tell whether a period start raced its read.
//!
//! Compare A (`GPT0_CCMPA` on `IEL2`) is the alarm. Its NVIC slot is unmasked only when the alarm
//! falls within the next 3/4 of a counter lap, so its 32-bit compare value is unambiguous.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicU32, Ordering, compiler_fence};

use critical_section::CriticalSection;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::interrupt::{self, Event, Iel};
use crate::pac;

const SLOT_OVF: Iel = Iel::IEL0;
const SLOT_HALF: Iel = Iel::IEL1;
const SLOT_ALARM: Iel = Iel::IEL2;

const BITS: u32 = 32;
const PERIOD_TICKS: u64 = 1 << (BITS - 1);
const HALF_COUNTER: u32 = 1 << (BITS - 1);
/// Arm the alarm compare once the alarm is closer than this to the start of the current period.
const ARM_AHEAD: u64 = 3 << (BITS - 2);

const TICK_HZ: u32 = 62_500_000;
const PCLKD_HZ: u32 = 250_000_000;
// The tick rate embassy-time is built for (tick-hz-62_500_000) is PCLKD / 4.
const _: () = core::assert!(PCLKD_HZ / 4 == TICK_HZ && embassy_time_driver::TICK_HZ == TICK_HZ as u64);

// GTWP: key 0xA5 in 15:8; WP (bit 0) clear enables writes.
const GTWP_UNLOCK: u32 = 0xA500;
// GTCR: CST (0), MD (19:16) = 0 saw-wave PWM, TPCS (26:23) = 0b0010 GTCLK/4.
const GTCR_CST: u32 = 1 << 0;
const GTCR_TPCS_DIV4: u32 = 0b0010 << 23;
// GTUDDTYC: UD (0) = 1 up-counting, UDF (1) = 1 forces the direction now.
const GTUDDTYC_UP: u32 = 0b11;
// MSTPCRE.MSTPE31: GPT320 module stop.
const MSTPE31: u32 = 1 << 31;
// GTCLKCR.BPEN: synchronous core clock (PCLKD). Written while the module is stopped (22.2.47).
const GTCLKCR_BPEN: u32 = 1 << 0;

fn gpt() -> pac::gpt32::Gpt32 {
    pac::GPT320
}

/// The period count where `counter` belongs, given the current `period`: `period` itself when
/// the counter's half matches its parity, else the next one.
fn calc_now(period: u32, counter: u32) -> u64 {
    ((period as u64) << (BITS - 1)) + ((counter ^ ((period & 1) << (BITS - 1))) as u64)
}

struct AlarmState {
    timestamp: Cell<u64>,
}

unsafe impl Send for AlarmState {}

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
    fn init(&'static self, _cs: CriticalSection) {
        let pclkd = crate::rcc::clocks().pclkd.0;
        if pclkd != PCLKD_HZ {
            panic!(
                "time driver GPT320 needs PCLKD = 250 MHz for 62.5 MHz ticks, have {} Hz",
                pclkd
            );
        }

        // Synchronous core clock first, while GPT320 is still module-stopped; then start it.
        // Safety: GPT_GTCLK is GTCLKCR's block (0x4032_3F10, 22.2.47), a 32-bit register.
        unsafe { (pac::GPT_GTCLK as *mut u32).write_volatile(GTCLKCR_BPEN) };
        pac::MSTP.mstpcre().modify(|r| r.0 &= !MSTPE31);
        while pac::MSTP.mstpcre().read().0 & MSTPE31 != 0 {}

        let g = gpt();
        g.gtwp().write_value(pac::gpt32::regs::Gtwp(GTWP_UNLOCK));
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_TPCS_DIV4));
        g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(GTUDDTYC_UP));
        g.gtpr().write_value(pac::gpt32::regs::Gtpr(u32::MAX));
        g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
        g.gtccrb().write_value(pac::gpt32::regs::Gtccrb(HALF_COUNTER));
        g.gtccra().write_value(pac::gpt32::regs::Gtccra(0));
        g.gtst().write_value(pac::gpt32::regs::Gtst(0));

        interrupt::bind(SLOT_OVF, Event::GPT0_OVF);
        interrupt::bind(SLOT_HALF, Event::GPT0_CCMPB);
        interrupt::bind(SLOT_ALARM, Event::GPT0_CCMPA);
        for slot in [SLOT_OVF, SLOT_HALF, SLOT_ALARM] {
            interrupt::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
        }
        // Safety: the handlers below are installed; no critical section relies on them masked.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(SLOT_OVF);
            cortex_m::peripheral::NVIC::unmask(SLOT_HALF);
        }

        g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_TPCS_DIV4 | GTCR_CST));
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
        interrupt::clear(SLOT_OVF);
        self.next_period();
    }

    fn on_half(&self) {
        interrupt::clear(SLOT_HALF);
        self.next_period();
    }

    fn on_alarm(&self) {
        interrupt::clear(SLOT_ALARM);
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
        interrupt::clear(SLOT_ALARM);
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
        gpt().gtccra().write_value(pac::gpt32::regs::Gtccra(timestamp as u32));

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
            g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_TPCS_DIV4));
            let upper = (v >= HALF_COUNTER) as u32;
            let mut period = self.period.load(Ordering::Relaxed) + 1;
            if period & 1 != upper {
                period += 1;
            }
            self.period.store(period, Ordering::Relaxed);
            g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(v));
            g.gtst().write_value(pac::gpt32::regs::Gtst(0));
            for slot in [SLOT_OVF, SLOT_HALF] {
                interrupt::clear(slot);
                cortex_m::peripheral::NVIC::unpend(slot);
            }
            g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_TPCS_DIV4 | GTCR_CST));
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
        let counter = gpt().gtcnt().read().0;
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

pub(crate) fn init(cs: CriticalSection) {
    DRIVER.init(cs)
}

/// Test support: set GPT320's counter to `v` and re-sync the driver's period count to it.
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
