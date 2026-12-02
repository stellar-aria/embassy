//! Octal Serial Peripheral Interface, OSPI (User's Manual section 44): OSPI unit 0 as an xSPI
//! master for an octal NOR flash, in 1S-1S-1S and 8D-8D-8D.
//!
//! The controller's clock is OCTACLK, taken from PLL1Q; the bus clock SCLK is OCTACLK / 2. Chip
//! select 0 maps the device at 0x8000_0000, chip select 1 at 0x9000_0000 (256 MB each, ch11 Fig
//! 5.4); on the EK-RA8M2 the flash is on CS1 (P104).

pub mod flash;

use core::marker::PhantomData;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;

use crate::gpio::{Drive, PeripheralPin};
use crate::icu::{self, Event};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::pac;
use crate::time::Hertz;

/// OCTACKDIVCR.OCTACKDIV codes and their divisions (9.2.40).
const OCTACKDIV: [(u8, u32); 10] = [
    (0b0000, 1),
    (0b0001, 2),
    (0b0101, 3),
    (0b0010, 4),
    (0b0110, 5),
    (0b0011, 6),
    (0b0100, 8),
    (0b0111, 10),
    (0b1000, 16),
    (0b1001, 32),
];

/// The fastest SCLK (OCTACLK / 2) at or below `max_sclk` with OCTACLK = `pll1q` / a division
/// OCTACKDIV offers: (OCTACKDIV code, SCLK). `None` if even /32 is too fast.
pub(crate) fn sclk_plan(pll1q: Hertz, max_sclk: Hertz) -> Option<(u8, Hertz)> {
    OCTACKDIV
        .iter()
        .map(|&(code, div)| (code, Hertz(pll1q.0 / div / 2)))
        .filter(|&(_, sclk)| sclk.0 <= max_sclk.0)
        .max_by_key(|&(_, sclk)| sclk.0)
}

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry OSPI0's ", $what, ".")]
        pub trait $trait: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The chip select (0, 1) or SIO index (0–7); 0 for the others.
            fn number(&self) -> u8;
        }
    };
}
pin_trait!(SclkPin, "clock (OM_0_SCLK)");
pin_trait!(CsPin, "chip select (OM_0_CS0, OM_0_CS1)");
pin_trait!(SioPin, "data line (OM_0_SIO0–7)");
pin_trait!(DqsPin, "data strobe (OM_0_DQS)");
pin_trait!(ResetPin, "device reset (OM_0_RESET)");

macro_rules! impl_ospi_pin {
    ($pin:ident, $trait:ident, $psel:expr, $n:expr) => {
        impl $trait for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn number(&self) -> u8 {
                $n
            }
        }
    };
}
foreach_ospi_pin!(impl_ospi_pin);

/// OSPI configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest SCLK in 1S-1S-1S: 60 MHz, the controller's SDR limit without DQS (Table 62.64).
    pub max_sclk_s1: Hertz,
    /// The fastest SCLK in 8D-8D-8D: 133 MHz, the device's limit (MX25LW51245G; the controller
    /// takes 166 MHz at VSCR_1).
    pub max_sclk_d8: Hertz,
    /// Cycles CS stays high between frames (LIOCFGCSn.CSMIN + 1), from the device's tSHSL.
    pub cs_idle_cycles: u8,
    /// OM_RESET low time and the recovery after it, in µs (a flash profile may wait longer for
    /// the device to answer, see `FlashDevice::T_RESET_MAX_US`).
    pub reset_low_us: u32,
    pub reset_recovery_us: u32,
    /// The OSPI pins' supply (VCC2) is 1.62–2.0 V rather than ≥ 2.7 V: SDR without DQS is limited to
    /// 50 MHz and the DDR sampling margin is 12.5 ns instead of 8.5 ns (Table 62.64).
    pub vcc2_1v8: bool,
}

/// The fastest 1S SCLK for `c`: `max_sclk_s1`, at most 50 MHz with VCC2 at 1.8 V (Table 62.64).
pub(crate) fn sdr_limit(c: &Config) -> Hertz {
    if c.vcc2_1v8 {
        Hertz(c.max_sclk_s1.0.min(50_000_000))
    } else {
        c.max_sclk_s1
    }
}

impl Default for Config {
    fn default() -> Self {
        Self {
            max_sclk_s1: Hertz::mhz(60),
            max_sclk_d8: Hertz::mhz(133),
            cs_idle_cycles: 8,
            reset_low_us: 10,
            reset_recovery_us: 450,
            vcc2_1v8: false,
        }
    }
}

/// The bus protocol of a frame (Table 44.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Protocol {
    /// 1S-1S-1S: one data line, single rate. The command is the upper byte of `Command::cmd`.
    S1,
    /// 8D-8D-8D (xSPI profile 1.0): eight lines, double rate, a two-byte command (opcode and
    /// extension, `Command::cmd`), sampled on DQS.
    D8,
}

/// One xSPI frame for a manual command: the command, an optional address (value, 1–4 bytes), and
/// the latency (dummy) cycles before data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Command {
    pub protocol: Protocol,
    pub cmd: u16,
    pub addr: Option<(u32, u8)>,
    pub latency: u8,
}

/// An OSPI or flash error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A command, status poll or reset didn't finish in time.
    Timeout,
    /// The device didn't toggle DQS during a read (INTS.DSTOCSn). Table 44.8 calls this fatal
    /// outside calibration (reset the master and the device): drop the flash and take it again
    /// with `OspiFlash::new`, which resets the device.
    DsTimeout,
    /// DS calibration found no working delay.
    Calibration,
    /// The device reported a program or erase error (its status byte).
    Device(u8),
    /// The device's configuration isn't the one the profile supports (the register value).
    Configuration(u8),
    /// The device's ID isn't the profile's.
    WrongId([u8; 3]),
    /// An offset or length isn't a multiple of the write or erase size.
    NotAligned,
    /// The range runs past the device.
    OutOfBounds,
}

/// CDTBUFn (44.2.2.7) for `c` with `data_len` bytes, a read if `read`.
pub(crate) fn cdtbuf(c: &Command, data_len: u8, read: bool) -> u32 {
    assert!(
        c.addr.is_none_or(|(_, n)| (1..=4).contains(&n)),
        "embassy-ra: an OSPI address is 1 to 4 bytes"
    );
    assert!(c.latency <= 31, "embassy-ra: OSPI latency is 0 to 31 cycles");
    let cmdsize = match c.protocol {
        Protocol::S1 => 1,
        Protocol::D8 => 2,
    };
    let addsize = c.addr.map_or(0, |(_, n)| n as u32 & 0b111);
    cmdsize
        | addsize << 2
        | (data_len as u32 & 0xF) << 5
        | (c.latency as u32 & 0x1F) << 9
        | (!read as u32) << 15
        | (c.cmd as u32) << 16
}

/// A manual command moves at most 8 data bytes (CDD0BUF + CDD1BUF), and a read at least 1.
pub(crate) fn check_data_len(n: usize, read: bool) {
    let min = read as usize;
    assert!(
        (min..=8).contains(&n),
        "embassy-ra: an OSPI manual command moves 1 to 8 data bytes ({} asked)",
        n
    );
}

// CDCTL0 (44.2.2.4): TRREQ 0, CSSEL 3. INTS/INTC (44.2.4): CMDCMP 0, PATCMP 1, DSTOCS0/1 4/5,
// BUSERRCH0 20. LIOCTL (44.2.2.13): bits 0 and 17 written 1, RSTCS0 16.
const CDCTL0_TRREQ: u32 = 1 << 0;
const INT_CMDCMP: u32 = 1 << 0;
const INT_PATCMP: u32 = 1 << 1;
const INT_DSTOCS0: u32 = 1 << 4;
// LIOCTL: bits 0 and 17 written 1; WPCS1 (bit 1, reset 1) keeps OM_0_WP1 high (not protecting).
const LIOCTL_FIXED: u32 = (1 << 0) | (1 << 1) | (1 << 17);
const LIOCTL_RSTCS0: u32 = 1 << 16;
// BMCFGCH0 (44.2.1.3): MWRCOMB 7, MWRSIZE 15:8 (0x0F = 64 B), PREEN 16. BMCTL1 (44.2.2.2):
// MWRPUSHCH0 8, PBUFCLRCH0 10. COMSTT (44.2.3.1): MEMACCCH0 0, WRBUFNECH0 6.
const BMCFG_MWRCOMB: u32 = 1 << 7;
const BMCFG_MWRSIZE_64: u32 = 0x0F << 8;
const BMCFG_PREEN: u32 = 1 << 16;
const BMCTL1_MWRPUSH: u32 = 1 << 8;
const BMCTL1_PBUFCLR: u32 = 1 << 10;
const COMSTT_MEMACC: u32 = 1 << 0;
const COMSTT_WRBUFNE: u32 = 1 << 6;
// (44.2.3.1 calls MEMACCCH0 and WRBUFNECH0 valid inside the stop flows 44.3.7.2/44.3.7.6; the
// driver also polls them after a write push and before a prefetch clear, where they read as
// expected on the RA8M2.)

/// Polls before a manual command or pattern counts as stuck (well over a frame at 5 MHz).
const POLLS: u32 = 1_000_000;

/// The DS shift to use from a calibration pass bitmap (CASTTCSn, bit x = shift x passed): the
/// middle of the longest run of passes; `None` if nothing passed.
pub(crate) fn pick_ds_shift(pass: u32) -> Option<u8> {
    let (mut best, mut run_start, mut best_len) = (None, 0u32, 0u32);
    for x in 0..=32u32 {
        let on = x < 32 && pass & (1 << x) != 0;
        if !on {
            let len = x - run_start;
            if len > best_len {
                best_len = len;
                best = Some(((run_start + x - 1) / 2) as u8);
            }
            run_start = x + 1;
        }
    }
    best
}

/// LIOCFGCSn.DDRSMPEX for DDR at `sclk`: the smallest n with tPERIOD × (1 + n) − 8.5 ns (12.5 ns
/// at 1.8 V) at least the device's clock-to-DQS delay `t_ckdqs_ns` (Table 62.64), at most 7.
pub(crate) fn ddrsmpex(sclk: Hertz, t_ckdqs_ns: u32, vcc_3v: bool) -> u8 {
    let period_ps = 1_000_000_000_000u64 / sclk.0 as u64;
    let margin_ps = if vcc_3v { 8_500 } else { 12_500 };
    (0..=7u8)
        .find(|&n| period_ps * (1 + n as u64) >= margin_ps + t_ckdqs_ns as u64 * 1000)
        .unwrap_or(7)
}

// LIOCFGCSn (44.2.1.7): CSASTEX 20, DDRSMPEX 31:28. COMCFG (44.2.1.2): OEASTEX 16. CCCTL0CSn
// (44.2.2.14): CAEN 0, CANOWR 1, CASFTEND 28:24. INTS: CAFAILCS0/1 28/29, CASUCCS0/1 30/31.
const LIOCFG_CSASTEX: u32 = 1 << 20;
const COMCFG_OEASTEX: u32 = 1 << 16;
const CCCTL0_CAEN: u32 = 1 << 0;
const CCCTL0_CANOWR: u32 = 1 << 1;
const INT_CAFAILCS0: u32 = 1 << 28;
const INT_CASUCCS0: u32 = 1 << 30;

/// OSPI0_ERR and OSPI0_CMP (Table 14.5).
const EVENT_ERR: Event = Event(0x0BB);
const EVENT_CMP: Event = Event(0x0BC);
// INTS/INTE: PERTO 3 (an OSPI0_ERR source).
const INT_PERTO: u32 = 1 << 3;
// CDCTL0: PERMD 1, PERITV 20:16, PERREP 27:24.
const CDCTL0_PERMD: u32 = 1 << 1;
/// Periodic status poll: one read every 2^(9+1) = 1024 OSPI clocks, 2^10 reads a round.
const PERITV: u32 = 9;
const PERREP: u32 = 10;
/// The OSPI clocks in one periodic round (before PERTO).
pub(crate) const POLL_ROUND_CYCLES: u64 = (1 << (PERITV + 1)) * (1 << PERREP);

static WAKER: AtomicWaker = AtomicWaker::new();

/// Handler for OSPI0_CMP and OSPI0_ERR, both bound with [`Ospi::with_interrupts`].
pub struct InterruptHandler;

impl<T: Interrupt> Handler<T> for InterruptHandler {
    unsafe fn on_interrupt() {
        // The source stays asserted while its INTS flag is set: mask it here (the task reads the
        // flags) so the interrupt doesn't fire again until the next poll enables it.
        pac::OSPI0_B.inte().write_value(pac::ospi::regs::Inte(0));
        icu::clear(T::IRQ);
        WAKER.wake();
    }
}

/// How a periodic status poll ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PollEnd {
    /// The masked status matched (the device is idle).
    Matched,
    /// A round of reads went by without a match (INTS.PERTO).
    Round,
}

/// Cancel a periodic poll and mask its interrupts (TRREQ = 0 cancels, 44.2.2.4).
fn stop_poll() {
    let r = pac::OSPI0_B;
    r.cdctl0().write_value(pac::ospi::regs::Cdctl0(0));
    r.inte().write_value(pac::ospi::regs::Inte(0));
    r.intc().write_value(pac::ospi::regs::Intc(INT_CMDCMP | INT_PERTO));
}

/// A SIO pin's (PSEL, index) and the pin.
fn sio<'d>(p: Peri<'d, impl SioPin>) -> (u8, u8, Peri<'d, crate::gpio::AnyPin>) {
    (p.psel(), p.number(), p.into())
}

/// MSTPCRB.MSTPB16: OSPI0 and DOTF0 (ch17).
const MSTPB_OSPI0: u32 = 1 << 16;

/// OSPI0 driving one device on chip select 0 or 1.
pub struct Ospi<'d> {
    cs: u8,
    sclk: Hertz,
    pub(crate) config: Config,
    _pins: [PeripheralPin<'d>; 11],
    _reset: Option<PeripheralPin<'d>>,
    irqs: Option<[(crate::pac::Interrupt, Event); 2]>,
    _p: PhantomData<&'d ()>,
}

impl<'d> Ospi<'d> {
    /// OSPI0 on `cs`, with the data lines in SIO order, in 1S-1S-1S at up to
    /// `config.max_sclk_s1`. Panics if a SIO pin is out of order, PLL1 is off, or the other core
    /// holds OSPI0 or a pin.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio0: Peri<'d, impl SioPin>,
        sio1: Peri<'d, impl SioPin>,
        sio2: Peri<'d, impl SioPin>,
        sio3: Peri<'d, impl SioPin>,
        sio4: Peri<'d, impl SioPin>,
        sio5: Peri<'d, impl SioPin>,
        sio6: Peri<'d, impl SioPin>,
        sio7: Peri<'d, impl SioPin>,
        dqs: Peri<'d, impl DqsPin>,
        config: Config,
    ) -> Self {
        Self::new_inner(
            peri,
            sclk,
            cs,
            [
                sio(sio0),
                sio(sio1),
                sio(sio2),
                sio(sio3),
                sio(sio4),
                sio(sio5),
                sio(sio6),
                sio(sio7),
            ],
            dqs,
            None,
            config,
        )
    }

    /// [`Self::new`], with the device's reset line (OM_0_RESET, driven through LIOCTL.RSTCS0).
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_reset(
        peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio0: Peri<'d, impl SioPin>,
        sio1: Peri<'d, impl SioPin>,
        sio2: Peri<'d, impl SioPin>,
        sio3: Peri<'d, impl SioPin>,
        sio4: Peri<'d, impl SioPin>,
        sio5: Peri<'d, impl SioPin>,
        sio6: Peri<'d, impl SioPin>,
        sio7: Peri<'d, impl SioPin>,
        dqs: Peri<'d, impl DqsPin>,
        reset: Peri<'d, impl ResetPin>,
        config: Config,
    ) -> Self {
        let psel = reset.psel();
        let reset = PeripheralPin::new(reset, psel, Drive::Middle);
        Self::new_inner(
            peri,
            sclk,
            cs,
            [
                sio(sio0),
                sio(sio1),
                sio(sio2),
                sio(sio3),
                sio(sio4),
                sio(sio5),
                sio(sio6),
                sio(sio7),
            ],
            dqs,
            Some(reset),
            config,
        )
    }

    fn new_inner(
        _peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio: [(u8, u8, Peri<'d, crate::gpio::AnyPin>); 8],
        dqs: Peri<'d, impl DqsPin>,
        reset: Option<PeripheralPin<'d>>,
        config: Config,
    ) -> Self {
        for (i, (_, n, _)) in sio.iter().enumerate() {
            assert_eq!(
                *n as usize, i,
                "embassy-ra: OSPI data lines go in SIO order (sio{} got SIO{})",
                i, n
            );
        }
        let pll1q = pll1q();
        assert!(
            pll1q.0 != 0,
            "embassy-ra: OSPI takes OCTACLK from PLL1Q, and PLL1 is off"
        );
        let (div, sclk_hz) = sclk_plan(pll1q, sdr_limit(&config))
            .unwrap_or_else(|| panic!("embassy-ra: no OSPI clock at or below {} Hz", sdr_limit(&config).0));
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::OSPI0_B));
        let cs_n = cs.number();
        let (sclk_psel, cs_psel, dqs_psel) = (sclk.psel(), cs.psel(), dqs.psel());
        let [s0, s1, s2, s3, s4, s5, s6, s7] = sio;
        // Drive per the OSPI AC timing conditions (Table 62.64): high-speed high on SCLK, SIO
        // and DQS, middle on CS.
        let hs =
            |(psel, _, p): (u8, u8, Peri<'d, crate::gpio::AnyPin>)| PeripheralPin::new(p, psel, Drive::HighSpeedHigh);
        let pins = [
            PeripheralPin::new(sclk, sclk_psel, Drive::HighSpeedHigh),
            PeripheralPin::new(cs, cs_psel, Drive::Middle),
            hs(s0),
            hs(s1),
            hs(s2),
            hs(s3),
            hs(s4),
            hs(s5),
            hs(s6),
            hs(s7),
            PeripheralPin::new(dqs, dqs_psel, Drive::HighSpeedHigh),
        ];
        set_clock(div);
        // The map off, with no drain read: the device's protocol is unknown until it's reset, and
        // BMCTL0's reset value enables accesses (44.2.2.1).
        pac::OSPI0_B.bmctl0().write_value(pac::ospi::regs::Bmctl0(0));
        configure(cs_n, Protocol::S1, &config, 0);
        Self {
            cs: cs_n,
            sclk: sclk_hz,
            config,
            _pins: pins,
            _reset: reset,
            irqs: None,
            _p: PhantomData,
        }
    }

    /// The bus clock now.
    pub fn sclk(&self) -> Hertz {
        self.sclk
    }

    /// The chip select the device is on.
    pub fn chip_select(&self) -> u8 {
        self.cs
    }

    /// Where the device's byte 0 appears: 0x8000_0000 for CS0, 0x9000_0000 for CS1 (ch11 Fig 5.4).
    pub fn map_base(&self) -> u32 {
        0x8000_0000 + 0x1000_0000 * self.cs as u32
    }

    /// Map the device for reads with `read` and for writes (programs, in combined frames of up to
    /// 64 bytes, 44.3.3.3) with `write`, its address bits 31:24 masked by `addrpen` (replaced by
    /// 0) so the frame carries the device offset (44.2.1.4); prefetch on (44.3.3.5). Stops the map
    /// first (44.3.7.2).
    pub(crate) fn map_setup(&mut self, read: &Command, write: &Command, addrpen: u8) {
        self.map_stop();
        let r = pac::OSPI0_B;
        let cs = self.cs as usize;
        let ffmt = match read.protocol {
            Protocol::S1 => 0b00,
            Protocol::D8 => 0b01,
        };
        r.cmcfg0cs(cs)
            .write_value(pac::ospi::regs::Cmcfg0cs(ffmt | 0b11 << 2 | (addrpen as u32) << 16));
        r.cmcfg1cs(cs).write_value(pac::ospi::regs::Cmcfg1cs(
            read.cmd as u32 | (read.latency as u32 & 0x1F) << 16,
        ));
        r.cmcfg2cs(cs).write_value(pac::ospi::regs::Cmcfg2cs(
            write.cmd as u32 | (write.latency as u32 & 0x1F) << 16,
        ));
        r.bmcfgch(0)
            .write_value(pac::ospi::regs::Bmcfgch(BMCFG_PREEN | BMCFG_MWRCOMB | BMCFG_MWRSIZE_64));
        // CH0CSnACC = 11: reads and writes.
        r.bmctl0().write_value(pac::ospi::regs::Bmctl0(0b11 << (2 * cs)));
    }

    /// Turn the map's prefetch on or off (BMCFGCH0.PREEN), with the map stopped around the change
    /// (configuration registers change only after a communication stop, 44.3.7.2).
    pub(crate) fn set_prefetch(&mut self, on: bool) {
        let r = pac::OSPI0_B;
        let acc = r.bmctl0().read().0;
        self.map_stop();
        r.bmcfgch(0)
            .modify(|v| v.0 = if on { v.0 | BMCFG_PREEN } else { v.0 & !BMCFG_PREEN });
        r.bmctl0().write_value(pac::ospi::regs::Bmctl0(acc));
    }

    /// The memory-mapping stop flow (44.3.7.6): a last read to drain the channel if the map is
    /// on, then no access, then nothing in flight or buffered.
    pub(crate) fn map_stop(&mut self) {
        let r = pac::OSPI0_B;
        if r.bmctl0().read().0 & (0b01 << (2 * self.cs)) != 0 {
            // Safety: the device's first word, mapped for reads.
            let _ = unsafe { (self.map_base() as *const u32).read_volatile() };
        }
        r.bmctl0().write_value(pac::ospi::regs::Bmctl0(0));
        poll(|| r.comstt().read().0 & (COMSTT_MEMACC | COMSTT_WRBUFNE) == 0)
            .unwrap_or_else(|_| panic!("embassy-ra: OSPI memory map didn't stop"));
    }

    /// Write `data` (a multiple of 8 bytes, at most 64, inside one 64-byte window) at device
    /// `offset` through the map as one combined frame (44.3.3.3): 64-bit stores (with the D-cache
    /// on, through an uncached MPU window so they reach the controller), then a push, then wait
    /// until the write buffer is empty.
    pub(crate) fn map_write(&mut self, offset: u32, data: &[u8]) {
        debug_assert!(data.len() % 8 == 0 && data.len() <= 64 && offset % 8 == 0);
        let addr = (self.map_base() + offset) as usize;
        let store = || {
            for (i, w) in data.chunks_exact(8).enumerate() {
                let (lo, hi) = (
                    u32::from_le_bytes(w[..4].try_into().unwrap()),
                    u32::from_le_bytes(w[4..].try_into().unwrap()),
                );
                // One 64-bit store (write combination takes only 64-bit writes, 44.2.1.3 note 1).
                // Safety: inside the device's map window, mapped for writes, 8-byte aligned.
                unsafe { store64(addr + 8 * i, lo, hi) };
            }
            cortex_m::asm::dsb();
        };
        if crate::dma::dcache_on() {
            crate::mpu::with_uncached(addr, data.len(), store);
        } else {
            store();
        }
        let r = pac::OSPI0_B;
        r.bmctl1().write_value(pac::ospi::regs::Bmctl1(BMCTL1_MWRPUSH));
        poll(|| r.comstt().read().0 & COMSTT_WRBUFNE == 0)
            .unwrap_or_else(|_| panic!("embassy-ra: OSPI write buffer didn't drain"));
    }

    /// After `[offset, offset + len)` changed on the device: drop the prefetch buffer (44.3.3.5),
    /// then any D-cache and I-cache lines over it, so reads and code fetched through the map see
    /// the new contents.
    pub(crate) fn map_changed(&mut self, offset: u32, len: u32) {
        let r = pac::OSPI0_B;
        // PBUFCLRCH0 only with no memory access in progress (44.2.2.2).
        poll(|| r.comstt().read().0 & COMSTT_MEMACC == 0)
            .unwrap_or_else(|_| panic!("embassy-ra: OSPI memory access didn't finish"));
        r.bmctl1().write_value(pac::ospi::regs::Bmctl1(BMCTL1_PBUFCLR));
        let addr = (self.map_base() + offset) as usize;
        if crate::dma::dcache_on() {
            crate::cache::clean_invalidate(addr, len as usize);
        }
        if crate::cpu::Core::current() == crate::cpu::Core::Cpu0 && crate::cache::icache_enabled() {
            crate::cache::invalidate_icache(addr, len as usize);
        }
    }

    /// The communication-stop flow (44.3.7.2, Fig 44.23): the map drained and off, calibration
    /// off (CAEN = 0), no manual or periodic command (TRREQ = 0), OSPI interrupts masked. Needed
    /// before configuration changes, protocol switches, resets and patterns. The drain read is a
    /// frame in the controller's protocol: stop before changing the device's protocol, not after.
    pub(crate) fn stop(&mut self) {
        let r = pac::OSPI0_B;
        self.map_stop();
        let cs = self.cs as usize;
        if r.ccctl0cs(cs).read().0 & CCCTL0_CAEN != 0 {
            r.ccctl0cs(cs).write_value(pac::ospi::regs::Ccctl0cs(0));
        }
        poll(|| r.ccctl0cs(cs).read().0 & CCCTL0_CAEN == 0)
            .unwrap_or_else(|_| panic!("embassy-ra: OSPI calibration didn't stop"));
        stop_poll();
        poll(|| r.cdctl0().read().0 & CDCTL0_TRREQ == 0)
            .unwrap_or_else(|_| panic!("embassy-ra: OSPI command didn't stop"));
    }

    /// Switch the controller to `protocol` (the device must already be in it): communication stop,
    /// SCLK for the protocol's limit, PRTMD and the frame format, and for 8D the DDR sampling window
    /// for a device whose clock-to-DQS delay is `t_ckdqs_ns` with the output-enable and CS-assert
    /// extensions the AC timing assumes (Table 62.64 conditions). The map is left off.
    pub(crate) fn set_protocol(&mut self, protocol: Protocol, t_ckdqs_ns: u32) {
        self.stop();
        let max = match protocol {
            Protocol::S1 => sdr_limit(&self.config),
            Protocol::D8 => self.config.max_sclk_d8,
        };
        let (div, sclk) =
            sclk_plan(pll1q(), max).unwrap_or_else(|| panic!("embassy-ra: no OSPI clock at or below {} Hz", max.0));
        set_clock(div);
        self.sclk = sclk;
        let smpex = match protocol {
            Protocol::S1 => 0,
            Protocol::D8 => ddrsmpex(sclk, t_ckdqs_ns, !self.config.vcc2_1v8),
        };
        configure(self.cs, protocol, &self.config, smpex);
    }

    /// Automatic DS calibration (44.3.1.4) against the 16-byte `pattern` already in the device at
    /// `offset`, read back with `read` at every DS shift (no write: CANOWR). On success the shift
    /// is set to the middle of the longest passing run and the pass bitmap returned. The map is
    /// left off.
    pub(crate) fn calibrate(&mut self, read: &Command, offset: u32, pattern: &[u8; 16]) -> Result<u32, Error> {
        self.stop();
        let r = pac::OSPI0_B;
        let cs = self.cs as usize;
        r.ccctl0cs(cs).write_value(pac::ospi::regs::Ccctl0cs(0));
        let cmdsize = match read.protocol {
            Protocol::S1 => 1,
            Protocol::D8 => 2,
        };
        // CACMDSIZE 1:0, CAADDSIZE 4:2 (4 bytes), CADATASIZE 8:5 (16 − 1), CARDLATE 28:24.
        r.ccctl1cs(cs).write_value(pac::ospi::regs::Ccctl1cs(
            cmdsize | 4 << 2 | 15 << 5 | (read.latency as u32 & 0x1F) << 24,
        ));
        r.ccctl2cs(cs)
            .write_value(pac::ospi::regs::Ccctl2cs((read.cmd as u32) << 16));
        r.ccctl3cs(cs).write_value(pac::ospi::regs::Ccctl3cs(offset));
        let w = |i: usize| u32::from_le_bytes(pattern[4 * i..4 * i + 4].try_into().unwrap());
        r.ccctl4cs(cs).write_value(pac::ospi::regs::Ccctl4cs(w(0)));
        r.ccctl5cs(cs).write_value(pac::ospi::regs::Ccctl5cs(w(1)));
        r.ccctl6cs(cs).write_value(pac::ospi::regs::Ccctl6cs(w(2)));
        r.ccctl7cs(cs).write_value(pac::ospi::regs::Ccctl7cs(w(3)));
        let (ok, fail) = (INT_CASUCCS0 << cs, INT_CAFAILCS0 << cs);
        r.intc()
            .write_value(pac::ospi::regs::Intc(ok | fail | self.ds_timeout_bit()));
        r.ccctl0cs(cs)
            .write_value(pac::ospi::regs::Ccctl0cs(CCCTL0_CAEN | CCCTL0_CANOWR | 31 << 24));
        let done = poll(|| r.ints().read().0 & (ok | fail) != 0);
        // Clearing CAEN lets the running sequence finish; CAEN reads 0 once it has (44.2.2.14).
        r.ccctl0cs(cs).write_value(pac::ospi::regs::Ccctl0cs(0));
        poll(|| r.ccctl0cs(cs).read().0 & CCCTL0_CAEN == 0)?;
        let ints = r.ints().read().0;
        // A DS timeout during calibration only needs clearing (Table 44.8).
        r.intc()
            .write_value(pac::ospi::regs::Intc(ok | fail | self.ds_timeout_bit()));
        done?;
        if ints & ok == 0 {
            return Err(Error::Calibration);
        }
        let pass = r.casttcs(cs).read().0;
        let shift = pick_ds_shift(pass).ok_or(Error::Calibration)? as u32;
        let sh = if cs == 0 { 8 } else { 24 };
        r.wrapcfg().modify(|v| v.0 = v.0 & !(0x1F << sh) | shift << sh);
        Ok(pass)
    }

    /// Bind OSPI0_CMP to slot `C` and OSPI0_ERR to slot `E`, so flash programs and erases can wait
    /// on interrupts (the async `embedded-storage` traits).
    pub fn with_interrupts<C: Interrupt, E: Interrupt>(
        mut self,
        _irqs: impl Binding<C, InterruptHandler> + Binding<E, InterruptHandler> + 'd,
    ) -> Self {
        let irqs = [(C::IRQ, EVENT_CMP), (E::IRQ, EVENT_ERR)];
        for (slot, event) in irqs {
            icu::bind(slot, event);
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
            // Safety: InterruptHandler is bound to this slot.
            unsafe { cortex_m::peripheral::NVIC::unmask(slot) };
        }
        self.irqs = Some(irqs);
        self
    }

    pub(crate) fn has_interrupts(&self) -> bool {
        self.irqs.is_some()
    }

    /// Poll the status with `c` in hardware (periodic mode, 44.3.2.2) until the bits in `mask`
    /// read 0, waiting on OSPI0_CMP / OSPI0_ERR. Dropping the future cancels the poll.
    pub(crate) async fn poll_status(&mut self, c: &Command, mask: u8) -> PollEnd {
        let r = pac::OSPI0_B;
        stop_poll();
        r.cdtbuf(0).write_value(pac::ospi::regs::Cdtbuf(cdtbuf(c, 1, true)));
        r.cdabuf(0)
            .write_value(pac::ospi::regs::Cdabuf(c.addr.map_or(0, |(a, _)| a)));
        r.cdctl1().write_value(pac::ospi::regs::Cdctl1(0));
        // PERMSK: 1 = ignore; compare only `mask` in the first byte (the 8D pad byte ignored).
        r.cdctl2().write_value(pac::ospi::regs::Cdctl2(!(mask as u32)));
        r.inte().write_value(pac::ospi::regs::Inte(INT_CMDCMP | INT_PERTO));
        let guard = embassy_hal_internal::drop::OnDrop::new(stop_poll);
        r.cdctl0().write_value(pac::ospi::regs::Cdctl0(
            CDCTL0_TRREQ | CDCTL0_PERMD | (self.cs as u32) << 3 | PERITV << 16 | PERREP << 24,
        ));
        let end = core::future::poll_fn(|cx| {
            WAKER.register(cx.waker());
            let ints = r.ints().read().0;
            // A round without a match ends with PERTO and CMDCMP both set (seen on the RA8M2):
            // PERTO decides.
            if ints & INT_PERTO != 0 {
                core::task::Poll::Ready(PollEnd::Round)
            } else if ints & INT_CMDCMP != 0 {
                core::task::Poll::Ready(PollEnd::Matched)
            } else {
                // The handler masks the source; enable it again (it's level: a flag set meanwhile
                // fires at once).
                r.inte().write_value(pac::ospi::regs::Inte(INT_CMDCMP | INT_PERTO));
                core::task::Poll::Pending
            }
        })
        .await;
        guard.defuse();
        stop_poll();
        end
    }

    /// Whether a reset pin was given.
    pub(crate) fn has_reset(&self) -> bool {
        self._reset.is_some()
    }

    /// Issue `c` with no data.
    pub fn command(&mut self, c: &Command) -> Result<(), Error> {
        self.transfer(c, &mut [], false)
    }

    /// Issue `c` and read `data` (1–8 bytes). Panics on other lengths.
    pub fn read(&mut self, c: &Command, data: &mut [u8]) -> Result<(), Error> {
        check_data_len(data.len(), true);
        self.transfer(c, data, true)
    }

    /// Issue `c` and write `data` (0–8 bytes). Panics on more.
    pub fn write(&mut self, c: &Command, data: &[u8]) -> Result<(), Error> {
        check_data_len(data.len(), false);
        let mut buf = [0u8; 8];
        buf[..data.len()].copy_from_slice(data);
        self.transfer(c, &mut buf[..data.len()], false)
    }

    /// One manual command in direct mode (44.3.2.1, Table 44.5): buffer 0, then TRREQ, then
    /// CMDCMP; data in CDD0BUF0/CDD1BUF0, byte 0 lowest.
    fn transfer(&mut self, c: &Command, data: &mut [u8], read: bool) -> Result<(), Error> {
        let r = pac::OSPI0_B;
        poll(|| r.cdctl0().read().0 & CDCTL0_TRREQ == 0)?;
        r.intc()
            .write_value(pac::ospi::regs::Intc(INT_CMDCMP | self.ds_timeout_bit()));
        r.cdtbuf(0)
            .write_value(pac::ospi::regs::Cdtbuf(cdtbuf(c, data.len() as u8, read)));
        r.cdabuf(0)
            .write_value(pac::ospi::regs::Cdabuf(c.addr.map_or(0, |(a, _)| a)));
        if !read {
            let mut b = [0u8; 8];
            b[..data.len()].copy_from_slice(data);
            r.cdd0buf(0)
                .write_value(pac::ospi::regs::Cdd0buf(u32::from_le_bytes([b[0], b[1], b[2], b[3]])));
            r.cdd1buf(0)
                .write_value(pac::ospi::regs::Cdd1buf(u32::from_le_bytes([b[4], b[5], b[6], b[7]])));
        }
        r.cdctl0()
            .write_value(pac::ospi::regs::Cdctl0(CDCTL0_TRREQ | (self.cs as u32) << 3));
        if let Err(e) = poll(|| r.ints().read().0 & INT_CMDCMP != 0) {
            r.cdctl0().write_value(pac::ospi::regs::Cdctl0(0));
            return Err(e);
        }
        r.intc().write_value(pac::ospi::regs::Intc(INT_CMDCMP));
        let ints = r.ints().read().0;
        if ints & self.ds_timeout_bit() != 0 {
            r.intc().write_value(pac::ospi::regs::Intc(self.ds_timeout_bit()));
            return Err(Error::DsTimeout);
        }
        if read {
            let mut b = [0u8; 8];
            b[..4].copy_from_slice(&r.cdd0buf(0).read().0.to_le_bytes());
            b[4..].copy_from_slice(&r.cdd1buf(0).read().0.to_le_bytes());
            data.copy_from_slice(&b[..data.len()]);
        }
        Ok(())
    }

    fn ds_timeout_bit(&self) -> u32 {
        INT_DSTOCS0 << self.cs
    }

    /// Reset the device on OM_RESET (LIOCTL.RSTCS0): low for `config.reset_low_us`, then high and
    /// `config.reset_recovery_us` before the next command. Panics without a reset pin.
    pub fn reset_device(&mut self) {
        assert!(
            self._reset.is_some(),
            "embassy-ra: OSPI reset_device needs the reset pin (new_with_reset)"
        );
        // Nothing may be in flight or mapped across the reset: the device comes back in 1S, which
        // a read in another protocol would turn into a bus error.
        self.stop();
        let r = pac::OSPI0_B;
        r.lioctl().write_value(pac::ospi::regs::Lioctl(LIOCTL_FIXED));
        delay_us(self.config.reset_low_us);
        r.lioctl()
            .write_value(pac::ospi::regs::Lioctl(LIOCTL_FIXED | LIOCTL_RSTCS0));
        delay_us(self.config.reset_recovery_us);
    }

    /// The JEDEC reset signalling (44.3.4.2, LPCTL1.PATREQ = 01): CS toggled four times with SIO0
    /// alternating, each phase 128 cycles (over 500 ns whichever OSPI clock the width counts), then
    /// the reset recovery time.
    pub fn send_reset_pattern(&mut self) -> Result<(), Error> {
        // Patterns need the communication stopped first (Fig 44.29).
        self.stop();
        let r = pac::OSPI0_B;
        // PATREQ 1:0 = 01, CSSEL 3, RSTREP 5:4 = 0 (4 toggles), RSTWID 10:8 = 6 (2^7 cycles),
        // RSTSU 14:12 = 3 (4 cycles).
        r.intc().write_value(pac::ospi::regs::Intc(INT_PATCMP));
        r.lpctl1()
            .write_value(pac::ospi::regs::Lpctl1(0b01 | (self.cs as u32) << 3 | 6 << 8 | 3 << 12));
        poll(|| r.ints().read().0 & INT_PATCMP != 0)?;
        r.intc().write_value(pac::ospi::regs::Intc(INT_PATCMP));
        delay_us(self.config.reset_recovery_us);
        Ok(())
    }
}

/// Configure chip select `cs` for `protocol` (44.3.7.1): PRTMD, the frame format, the CS idle time,
/// and for 8D the DDR sampling extension `ddrsmpex` with the CS-assert and output-enable extensions.
fn configure(cs: u8, protocol: Protocol, config: &Config, ddrsmpex: u8) {
    let r = pac::OSPI0_B;
    let (prtmd, ffmt) = match protocol {
        Protocol::S1 => (0x000, 0b00),
        Protocol::D8 => (0x3FF, 0b01),
    };
    let csmin = (config.cs_idle_cycles.clamp(1, 16) - 1) as u32;
    // CSASTEX (and OEASTEX, which needs it) in both protocols: the AC timings assume them (Table
    // 62.64 notes 2 and 3), SDR included.
    let ddr = match protocol {
        Protocol::S1 => LIOCFG_CSASTEX,
        Protocol::D8 => LIOCFG_CSASTEX | (ddrsmpex as u32 & 0xF) << 28,
    };
    r.liocfgcs(cs as usize)
        .write_value(pac::ospi::regs::Liocfgcs(prtmd | csmin << 16 | ddr));
    r.comcfg().write_value(pac::ospi::regs::Comcfg(COMCFG_OEASTEX));
    // FFMT, a 4-byte address for memory-mapped frames (ADDSIZE 3:2 = 11).
    r.cmcfg0cs(cs as usize)
        .write_value(pac::ospi::regs::Cmcfg0cs(ffmt | 0b11 << 2));
    // OM_RESET released (RSTCS0 = 1).
    r.lioctl()
        .write_value(pac::ospi::regs::Lioctl(LIOCTL_FIXED | LIOCTL_RSTCS0));
}

/// Poll `done` up to POLLS times.
fn poll(mut done: impl FnMut() -> bool) -> Result<(), Error> {
    if (0..POLLS).any(|_| done()) {
        Ok(())
    } else {
        Err(Error::Timeout)
    }
}

/// Busy-wait at least `us` microseconds at this core's clock.
#[cfg(not(test))]
pub(crate) fn delay_us(us: u32) {
    let c = crate::rcc::clocks();
    let hz = match crate::cpu::Core::current() {
        crate::cpu::Core::Cpu0 => c.cpu0,
        crate::cpu::Core::Cpu1 => c.cpu1,
    };
    cortex_m::asm::delay((hz.0 / 1_000_000).saturating_mul(us));
}
#[cfg(test)]
pub(crate) fn delay_us(_us: u32) {}

/// OCTACLK = PLL1Q / `div`, then OSPI0 out of module stop once it's stable (ch17 note 3).
#[cfg(not(test))]
fn set_clock(div: u8) {
    // The switch may module-stop both OSPI units (9.2.45 step 1): OSPI1/DOTF1 (MSTPB17) goes back
    // to how it was, OSPI0 comes out, once OCTACLK is stable (ch17 note 3).
    let before = crate::rcc::set_octaclk(crate::rcc::OctaClkSrc::Pll1Q, div);
    const MSTPB_OSPI1: u32 = 1 << 17;
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| {
        v & !MSTPB_OSPI0 & !MSTPB_OSPI1 | before & MSTPB_OSPI1
    });
    while pac::MSTP.mstpcrb().read().0 & MSTPB_OSPI0 != 0 {}
}

/// One 64-bit store of `lo`, `hi` at `addr` (STRD).
///
/// # Safety
///
/// `addr` is 8-byte aligned and writable.
#[cfg(target_arch = "arm")]
unsafe fn store64(addr: usize, lo: u32, hi: u32) {
    // Safety: the caller's.
    unsafe {
        core::arch::asm!("strd {lo}, {hi}, [{a}]", a = in(reg) addr, lo = in(reg) lo, hi = in(reg) hi, options(nostack, preserves_flags))
    };
}
#[cfg(not(target_arch = "arm"))]
unsafe fn store64(addr: usize, lo: u32, hi: u32) {
    // Safety: the caller's.
    unsafe { (addr as *mut u64).write_volatile(lo as u64 | (hi as u64) << 32) };
}
#[cfg(test)]
fn set_clock(_div: u8) {}

#[cfg(not(test))]
fn pll1q() -> Hertz {
    crate::rcc::clocks().pll1q
}
#[cfg(test)]
fn pll1q() -> Hertz {
    unreachable!("host tests construct no OSPI")
}

impl Drop for Ospi<'_> {
    /// Module-stop OSPI0 and give it back; the pins return to what they were as they drop.
    fn drop(&mut self) {
        self.stop();
        if let Some(irqs) = self.irqs {
            for (slot, event) in irqs {
                cortex_m::peripheral::NVIC::mask(slot);
                icu::unbind(slot, event);
                icu::clear(slot);
            }
        }
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | MSTPB_OSPI0);
        while pac::MSTP.mstpcrb().read().0 & MSTPB_OSPI0 == 0 {}
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::OSPI0_B));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::Hertz;

    #[test]
    fn cdtbuf_encodings() {
        // CDTBUFn (44.2.2.7): CMDSIZE 1:0, ADDSIZE 4:2, DATASIZE 8:5, LATE 13:9, TRTYPE 15 (1 = not
        // a read), CMD 31:16.
        let rdid = Command {
            protocol: Protocol::S1,
            cmd: 0x9F00,
            addr: None,
            latency: 0,
        };
        assert_eq!(cdtbuf(&rdid, 3, true), 0x9F00_0061);
        let sfdp = Command {
            protocol: Protocol::S1,
            cmd: 0x5A00,
            addr: Some((0, 3)),
            latency: 8,
        };
        assert_eq!(cdtbuf(&sfdp, 8, true), 0x5A00_110D);
        let se4b = Command {
            protocol: Protocol::D8,
            cmd: 0x21DE,
            addr: Some((0x03F0_0000, 4)),
            latency: 0,
        };
        assert_eq!(cdtbuf(&se4b, 0, false), 0x21DE_8012);
        let rdsr = Command {
            protocol: Protocol::D8,
            cmd: 0x05FA,
            addr: Some((0, 4)),
            latency: 4,
        };
        assert_eq!(cdtbuf(&rdsr, 2, true), 0x05FA_0852);
    }

    #[test]
    #[should_panic(expected = "address")]
    fn command_address_over_4_bytes_panics() {
        let c = Command {
            protocol: Protocol::S1,
            cmd: 0x0300,
            addr: Some((0, 5)),
            latency: 0,
        };
        cdtbuf(&c, 1, true);
    }

    #[test]
    #[should_panic(expected = "latency")]
    fn command_latency_over_31_panics() {
        let c = Command {
            protocol: Protocol::S1,
            cmd: 0x0B00,
            addr: Some((0, 4)),
            latency: 32,
        };
        cdtbuf(&c, 1, true);
    }

    #[test]
    fn supply_voltage_limits() {
        // Table 62.64: SDR without DQS 60 MHz at VCC2 ≥ 2.7 V, 50 MHz at 1.62–2.0 V; the DDR margin
        // 8.5 ns or 12.5 ns.
        let mut c = Config::default();
        assert_eq!(sdr_limit(&c), Hertz::mhz(60));
        c.vcc2_1v8 = true;
        assert_eq!(sdr_limit(&c), Hertz::mhz(50));
        c.max_sclk_s1 = Hertz::mhz(20);
        assert_eq!(sdr_limit(&c), Hertz::mhz(20));
    }

    #[test]
    #[should_panic(expected = "1 to 8")]
    fn data_over_8_bytes_panics() {
        check_data_len(9, true);
    }

    #[test]
    #[should_panic(expected = "1 to 8")]
    fn empty_read_panics() {
        check_data_len(0, true);
    }

    #[test]
    fn ds_shift_middle_of_longest_run() {
        // CASTTCSn bit x: calibration passed at DS shift x (44.2.3.2).
        assert_eq!(pick_ds_shift(0b0000_0000_0011_1111_1100_0000_0000_0000), Some(17));
        assert_eq!(pick_ds_shift(0), None);
        assert_eq!(pick_ds_shift(0b111 | 0b1_1111 << 10), Some(12), "the longer run wins");
        assert_eq!(pick_ds_shift(1 << 31), Some(31));
        assert_eq!(pick_ds_shift(u32::MAX), Some(15));
    }

    #[test]
    fn ddr_sample_extension() {
        // The smallest n with tPERIOD × (1 + n) − 8.5 ns ≥ the device's clock-to-DQS delay (Table
        // 62.64; −12.5 ns at 1.8 V). The manual's example: 133 MHz, 6 ns → 1.
        assert_eq!(ddrsmpex(Hertz(133_333_333), 6, true), 1);
        assert_eq!(ddrsmpex(Hertz(83_333_333), 9, true), 1);
        assert_eq!(ddrsmpex(Hertz(55_555_555), 9, true), 0);
        assert_eq!(ddrsmpex(Hertz(166_666_666), 8, false), 3);
    }

    #[test]
    fn sclk_from_pll1q() {
        // SCLK = OCTACLK / 2 (Table 44.2 / 9.2); OCTACKDIV codes from 9.2.40.
        let q = Hertz(333_333_333);
        assert_eq!(sclk_plan(q, Hertz::mhz(60)), Some((0b0101, Hertz(55_555_555))));
        assert_eq!(sclk_plan(q, Hertz::mhz(133)), Some((0b0001, Hertz(83_333_333))));
        assert_eq!(sclk_plan(q, Hertz(166_666_667)), Some((0b0000, Hertz(166_666_666))));
        assert_eq!(sclk_plan(q, Hertz::mhz(1)), None, "/32 gives 5.2 MHz, above 1 MHz");
        assert_eq!(sclk_plan(q, Hertz::mhz(6)), Some((0b1001, Hertz(5_208_333))));
    }
}
