//! Serial Peripheral Interface (User's Manual section 43): SPI0 and SPI1 as masters.
//!
//! The SPI's signals are named by channel letter: A for SPI0 (`MOSIA`, `RSPCKA`, `SSLA0`), B for
//! SPI1. A pin's function name also carries a pin group, `_A`, `_B` or `_C` (`MOSIA_B`): all the
//! pins one SPI uses must come from the same group (20.6: "When assigning IIC, SPI, SSIE, and SDHI
//! functionality, select the functional pins having the same suffix"). The pin traits below are
//! generated from the manual's pin-function tables (section 20.6, through `renesas-ra-metapac`'s
//! metadata). The pins get the drive capability the SPI timing assumes (Table 62.63): high-speed
//! high drive for group B's RSPCK, high drive for the rest.
//!
//! The operation clock (TCLK) is PCLKA (SPCR.BPEN = 1, the synchronization circuit bypassed,
//! 43.2.3); the bit rate is TCLK / (2 × (SPBR + 1) × 2^BRDV) (43.2.5).

use core::marker::PhantomData;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embedded_hal_1::spi::{Mode, Phase, Polarity};

use crate::claim::Resource;
use crate::dma::{Dma, Word};
use crate::gpio::{Drive, PeripheralPin};
use crate::icu::Event;
use crate::mode::{Async, Blocking, Mode as DriverMode};
use crate::pac;
use crate::time::Hertz;

/// An SPI error, from SPSR (43.2.9).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Received data was lost (OVRF).
    Overrun,
    /// Another master drove SSL (MODF).
    ModeFault,
}

impl embedded_hal_1::spi::Error for Error {
    fn kind(&self) -> embedded_hal_1::spi::ErrorKind {
        match self {
            Error::Overrun => embedded_hal_1::spi::ErrorKind::Overrun,
            Error::ModeFault => embedded_hal_1::spi::ErrorKind::ModeFault,
        }
    }
}

use pac::spi::regs::{Spcmd, Spcr, Spcr3, Spsr, Spsrc};

/// SPCR (43.2.3) for a transfer-ready master: master, PCLKA as TCLK (BPEN), 4-wire Motorola SPI,
/// full duplex, no delay between burst frames (BFDS, with SPCMD.SSLKP), and RSPCK stopping while
/// the receive FIFO is full instead of overrunning it (SCKASE, 43.3.10.1). SPE, interrupts off.
fn spcr_master() -> Spcr {
    let mut v = Spcr(0);
    v.set_mstr(true);
    v.set_bpen(true);
    v.set_bfds(true);
    v.set_sckase(true);
    v
}

/// SPCR3 (43.2.5) with bit rate register SPBR = `spbr`.
fn spcr3(spbr: u8) -> Spcr3 {
    let mut v = Spcr3(0);
    v.set_spbr(spbr);
    v
}

/// The SPSRC write (43.2.13) clearing the flags `s` shows set: the error flags (OVRF, MODF, PERF,
/// UDRF) only if `errors_only`, else every clearable flag. MODFC and UDRFC clear only when MODF
/// and UDRF are 1; UDRF implies MODF, so they clear together. Bit 25 (reserved) is never written.
fn spsrc_for(s: Spsr, errors_only: bool) -> Spsrc {
    let mut c = Spsrc(0);
    c.set_ovrfc(s.ovrf());
    c.set_modfc(s.modf());
    c.set_perfc(s.perf());
    c.set_udrfc(s.udrf());
    if !errors_only {
        c.set_spdrfc(s.spdrf());
        c.set_sptefc(s.sptef());
        c.set_cendfc(s.cendf());
        c.set_sprfc(s.sprf());
    }
    c
}

/// FIFO stages each way (43.2.1).
const FIFO: usize = 4;
/// Polls without progress before a transfer is declared stalled (a panic naming the SPI's state),
/// in the blocking loop and in the async paths' waits for the transmit FIFO and the bus.
const IDLE_POLLS: u32 = 10_000_000;

/// Bit order of each word on the wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    MsbFirst,
    LsbFirst,
}

/// SPI master configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest bit rate wanted: the driver takes the fastest rate the divider gives at or
    /// below it ([`Spi::frequency`] reports it).
    pub frequency: Hertz,
    pub mode: Mode,
    pub bit_order: BitOrder,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Hertz::mhz(1),
            mode: embedded_hal_1::spi::MODE_0,
            bit_order: BitOrder::MsbFirst,
        }
    }
}

/// The SPBR and BRDV settings for the fastest bit rate at or below `want` with operation clock
/// `tclk`, and that rate. If even the slowest setting (TCLK / 4096) is above `want`, the slowest.
pub(crate) fn divider_for(tclk: Hertz, want: Hertz) -> (u8, u8, Hertz) {
    let mut best = (255u8, 3u8, Hertz(tclk.0 / 4096));
    for brdv in 0..4u8 {
        let unit = 2u64 << brdv; // 2 × 2^BRDV
        // The smallest SPBR + 1 with tclk / (unit × (SPBR + 1)) <= want.
        let n1 = (tclk.0 as u64).div_ceil(unit * want.0.max(1) as u64).max(1);
        if n1 > 256 {
            continue;
        }
        let rate = Hertz((tclk.0 as u64 / (unit * n1)) as u32);
        if rate.0 > best.2.0 {
            best = ((n1 - 1) as u8, brdv, rate);
        }
    }
    best
}

/// SPCMDn (43.2.6) for one command: `mode`, `order`, `bits` per word (4–32) and BRDV, with SSLKP
/// set: with SPCR.BFDS, frames follow each other with no delay between them (Table 43.3). SSLA
/// is SSL0, which no pin carries: chip select is a GPIO (as `embedded-hal`'s `SpiDevice`).
pub(crate) fn spcmd(mode: Mode, order: BitOrder, bits: u8, brdv: u8) -> Spcmd {
    let mut v = Spcmd(0);
    v.set_cpha(mode.phase == Phase::CaptureOnSecondTransition);
    v.set_cpol(mode.polarity == Polarity::IdleHigh);
    v.set_brdv(brdv);
    v.set_sslkp(true);
    v.set_lsbf(order == BitOrder::LsbFirst);
    v.set_spb(bits - 1);
    v
}

pub use crate::gpio::GroupMismatch;
use crate::gpio::check_groups;

/// [`check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(pins: &[(&'static str, Option<char>)]) -> Result<(), GroupMismatch> {
    check_groups(pins)
}

pub(crate) mod sealed {
    pub trait Instance {
        fn regs() -> crate::pac::spi::Spi;
    }
}

/// An SPI channel: `SPI0_B` or `SPI1_B`.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + embassy_hal_internal::PeripheralType + 'static {
    /// The module-stop bit (MSTPCRB).
    const MODULE: crate::shared::Module;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// SPIn_SPRI, receive buffer full (Table 14.5).
    const RXI: Event;
    /// SPIn_SPTI, transmit buffer empty (Table 14.5).
    const TXI: Event;
}

macro_rules! instance {
    ($name:ident, $module:ident, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            fn regs() -> pac::spi::Spi {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MODULE: crate::shared::Module = crate::shared::Module::$module;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
        }
    };
}
// Events: SPI0 0x318 (SPRI), 0x319 (SPTI), 0x31A (SPII), 0x31B (SPEI), 0x31C (SPCEND); SPI1 0x31D..0x321.
instance!(SPI0_B, Spi0, 0x318);
instance!(SPI1_B, Spi1, 0x31D);

#[cfg(not(test))]
fn pclka() -> Hertz {
    crate::rcc::clocks().pclka
}
#[cfg(test)]
fn pclka() -> Hertz {
    unreachable!("host tests construct no SPI")
}

/// An SPI master.
pub struct Spi<'d, M: DriverMode> {
    regs: pac::spi::Spi,
    claim: u16,
    module: crate::shared::Module,
    pclka: Hertz,
    frequency: Hertz,
    config: Config,
    /// SPCMD0.SPB's word size in bits, as last written.
    bits: u8,
    _pins: [Option<PeripheralPin<'d>>; 4],
    /// Async mode's DMA channels, paced by `txi` and `rxi`.
    tx_dma: Option<Dma<'d>>,
    rx_dma: Option<Dma<'d>>,
    txi: Event,
    rxi: Event,
    /// Where async DMA receives the frames that land in a cache line the read buffer only partly
    /// covers, with the M85 D-cache on (copied in by the CPU afterwards).
    bounce: Bounce,
    _mode: PhantomData<(&'d (), M)>,
}

/// Two whole cache lines: the head and the tail edge of a DMA read buffer.
#[repr(C, align(32))]
struct Bounce(core::cell::UnsafeCell<[u8; 2 * crate::cache::LINE]>);

impl<'d> Spi<'d, Blocking> {
    /// A full-duplex master on `sck`, `mosi` and `miso`.
    ///
    /// Panics if the pins come from different pin groups (20.6), or if the other core holds the
    /// channel or a pin.
    pub fn new_blocking<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Self {
        let groups = [("SCK", sck.group()), ("MOSI", mosi.group()), ("MISO", miso.group())];
        let pins = [Some(sck_pin(sck)), Some(mosi_pin(mosi)), Some(miso_pin(miso)), None];
        Self::new_inner(peri, &groups, pins, None, config)
    }

    /// A transmit-only master (no MISO pin; what reads receive is unspecified).
    pub fn new_blocking_txonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Self {
        let groups = [("SCK", sck.group()), ("MOSI", mosi.group())];
        let pins = [Some(sck_pin(sck)), Some(mosi_pin(mosi)), None, None];
        Self::new_inner(peri, &groups, pins, None, config)
    }

    /// A receive-only master (no MOSI; the SPI still clocks out 0x00 words, on no pin).
    pub fn new_blocking_rxonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Self {
        let groups = [("SCK", sck.group()), ("MISO", miso.group())];
        let pins = [Some(sck_pin(sck)), None, Some(miso_pin(miso)), None];
        Self::new_inner(peri, &groups, pins, None, config)
    }
}

/// A pin for [`PeripheralPin::new`]: the pin, its PSEL, and the drive Table 62.63 assumes.
type RoutedPin<'d> = (Peri<'d, crate::gpio::AnyPin>, u8, Drive);

/// RSPCK: high-speed high drive in pin group B, high drive elsewhere (Table 62.63's conditions).
fn sck_pin<'d, T: Instance>(p: Peri<'d, impl SckPin<T>>) -> RoutedPin<'d> {
    let drive = if p.group() == Some('B') {
        Drive::HighSpeedHigh
    } else {
        Drive::High
    };
    let psel = p.psel();
    (p.into(), psel, drive)
}

/// MOSI: high drive (Table 62.63's conditions).
fn mosi_pin<'d, T: Instance>(p: Peri<'d, impl MosiPin<T>>) -> RoutedPin<'d> {
    let psel = p.psel();
    (p.into(), psel, Drive::High)
}

/// MISO: high drive (Table 62.63's conditions; it matters when the pin is an output, in slave mode).
fn miso_pin<'d, T: Instance>(p: Peri<'d, impl MisoPin<T>>) -> RoutedPin<'d> {
    let psel = p.psel();
    (p.into(), psel, Drive::High)
}

impl<'d, M: DriverMode> Spi<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        groups: &[(&'static str, Option<char>)],
        pins: [Option<RoutedPin<'d>>; 4],
        dma: Option<(Dma<'d>, Dma<'d>)>,
        config: Config,
    ) -> Self {
        if let Err(GroupMismatch { a, b }) = check_groups(groups) {
            panic!(
                "embassy-ra: SPI {} is in pin group _{} but {} in _{}; one SPI's pins must share a group (User's Manual 20.6)",
                a.0, a.1, b.0, b.1
            );
        }
        crate::claim::claim_or_panic(Resource::Peripheral(T::CLAIM));
        let pins = pins.map(|p| p.map(|(pin, psel, drive)| PeripheralPin::new(pin, psel, drive)));
        crate::shared::set_module_stop(T::MODULE, false);
        // SPCR2 and SPDECR survive a module stop: whatever a previous driver (or program) left
        // there, loopback included, goes (43.2.2, 43.2.4).
        let r = T::regs();
        r.spcr().write_value(pac::spi::regs::Spcr(0));
        r.spcr2().write_value(pac::spi::regs::Spcr2(0));
        r.spdecr().write_value(pac::spi::regs::Spdecr(0));
        let mut this = Self {
            regs: T::regs(),
            claim: T::CLAIM,
            module: T::MODULE,
            pclka: pclka(),
            frequency: Hertz(0),
            config,
            bits: 8,
            _pins: pins,
            tx_dma: None,
            rx_dma: None,
            txi: T::TXI,
            rxi: T::RXI,
            bounce: Bounce(core::cell::UnsafeCell::new([0; 2 * crate::cache::LINE])),
            _mode: PhantomData,
        };
        if let Some((tx, rx)) = dma {
            this.tx_dma = Some(tx);
            this.rx_dma = Some(rx);
        }
        this.set_config(&config);
        this
    }

    /// Change the bit rate, mode or bit order. Call between transfers.
    pub fn set_config(&mut self, config: &Config) {
        let r = self.regs;
        // SPBR, SPCMD and SPDCR2 change only with the SPI disabled and (SPBR) not a master (43.2.5).
        r.spcr().write(|_| {});
        let (spbr, brdv, actual) = divider_for(self.pclka, config.frequency);
        r.spcr3().write_value(spcr3(spbr));
        r.spcmd(0)
            .write_value(spcmd(config.mode, config.bit_order, self.bits, brdv));
        r.spdcr().write(|_| {});
        r.spdcr2().write(|_| {});
        r.spfcr().write(|w| w.set_spfrst(true)); // Empty both FIFOs.
        clear_flags(r, false);
        r.spcr().write_value(spcr_master());
        self.frequency = actual;
        self.config = *config;
    }

    /// The bit rate the divider gives (at or below [`Config::frequency`]).
    pub fn frequency(&self) -> Hertz {
        self.frequency
    }

    /// Internal loopback (SPCR2.SPLP2: what is sent is received), for the hardware tests.
    #[cfg(feature = "_test")]
    #[doc(hidden)]
    pub fn __test_loopback(&mut self, on: bool) {
        // SPCR2 changes with the SPI disabled; SPE is off between transfers anyway.
        let r = self.regs;
        let spcr = r.spcr().read();
        r.spcr().modify(|w| w.set_spe(false));
        r.spcr2().modify(|w| w.set_splp2(on));
        r.spcr().write_value(spcr);
    }

    /// Set the word size (SPCMD0.SPB) for `W` and burst mode (SSLKP) with the SPI disabled, and
    /// clear the error flags.
    fn prepare<W: Word>(&mut self) {
        let r = self.regs;
        let bits = 8u8 << W::SIZE;
        self.bits = bits;
        r.spcmd(0).modify(|w| {
            w.set_spb(bits - 1);
            w.set_sslkp(true);
        });
        clear_flags(r, true);
    }

    /// [`Self::prepare`], then enable the SPI.
    fn begin<W: Word>(&mut self) {
        self.prepare::<W>();
        self.regs.spcr().modify(|w| w.set_spe(true));
    }

    /// Wait for the last frame to leave, disable the SPI, and report any error flag.
    fn end(&mut self) -> Result<(), Error> {
        let r = self.regs;
        let mut n = 0;
        while r.spsr().read().idlnf() {
            n += 1;
            if n == IDLE_POLLS {
                panic!("embassy-ra: SPI did not go idle");
            }
        }
        r.spcr().modify(|w| w.set_spe(false));
        let s = r.spsr().read();
        clear_flags(r, true);
        if s.ovrf() {
            Err(Error::Overrun)
        } else if s.modf() {
            Err(Error::ModeFault)
        } else {
            Ok(())
        }
    }

    /// Clock `max(read_len, write_len)` words: the `write_len` words at `write`, then 0 words; the
    /// first `read_len` words received go to `read`, the rest are dropped. At most [`FIFO`] words
    /// are in flight, so the receive FIFO can't overrun.
    ///
    /// # Safety
    ///
    /// `read` and `write` are valid for `read_len` and `write_len` words. They may overlap
    /// exactly (in place): word `i` is always sent before word `i` is received.
    unsafe fn blocking_raw<W: Word>(
        &mut self,
        read: *mut W,
        read_len: usize,
        write: *const W,
        write_len: usize,
    ) -> Result<(), Error> {
        let n = read_len.max(write_len);
        if n == 0 {
            return Ok(());
        }
        self.begin::<W>();
        let r = self.regs;
        let (mut sent, mut got) = (0usize, 0usize);
        let mut stall = 0u32;
        while got < n {
            stall += 1;
            if stall == IDLE_POLLS {
                panic!(
                    "embassy-ra: SPI stalled: {} sent, {} received of {}; SPSR {:#x} SPTFSR {} SPRFSR {}",
                    sent,
                    got,
                    n,
                    r.spsr().read().0,   // raw-reg: a diagnostic dump of the register
                    r.sptfsr().read().0, // raw-reg: a diagnostic dump of the register
                    r.sprfsr().read().0  // raw-reg: a diagnostic dump of the register
                );
            }
            // As many frames as the transmit FIFO has room for and the receive FIFO can take.
            let free = r.sptfsr().read().tfdn() as usize;
            let mut k = free.min(FIFO - (sent - got)).min(n - sent);
            if k > 0 && sent + k == n {
                // The last frame goes alone, into an empty FIFO, once the burst can end there.
                k -= 1;
                if k == 0 && free == FIFO {
                    r.spcmd(0).modify(|w| w.set_sslkp(false));
                    k = 1;
                }
            }
            for _ in 0..k {
                // Safety: sent < write_len words of `write`.
                let w = if sent < write_len {
                    unsafe { write.add(sent).read() }.to_u32()
                } else {
                    0
                };
                r.spdr().write_value(pac::spi::regs::Spdr(w));
                sent += 1;
            }
            let avail = r.sprfsr().read().rfdn() as usize;
            for _ in 0..avail {
                let v = r.spdr().read().spd();
                if got < read_len {
                    // Safety: got < read_len words of `read`.
                    unsafe { read.add(got).write(W::from_u32(v)) };
                }
                got += 1;
            }
            if k + avail > 0 {
                stall = 0;
            }
        }
        self.end()
    }

    /// Send `write` and receive into `read` at once. Unequal lengths work as
    /// [`embedded_hal_1::spi::SpiBus::transfer`] says: a shorter `write` is padded with 0 words, a
    /// shorter `read` drops the rest of what is received.
    pub fn blocking_transfer<W: Word>(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        // Safety: both slices, for their lengths.
        unsafe { self.blocking_raw(read.as_mut_ptr(), read.len(), write.as_ptr(), write.len()) }
    }

    /// Send `words`, then replace them with the words received.
    pub fn blocking_transfer_in_place<W: Word>(&mut self, words: &mut [W]) -> Result<(), Error> {
        let (p, n) = (words.as_mut_ptr(), words.len());
        // Safety: one slice, in place.
        unsafe { self.blocking_raw(p, n, p, n) }
    }

    /// Send `words`, dropping what is received.
    pub fn blocking_write<W: Word>(&mut self, words: &[W]) -> Result<(), Error> {
        // Safety: `words`, and no read.
        unsafe { self.blocking_raw(core::ptr::null_mut::<W>(), 0, words.as_ptr(), words.len()) }
    }

    /// Receive into `words`, sending 0 words.
    pub fn blocking_read<W: Word>(&mut self, words: &mut [W]) -> Result<(), Error> {
        // Safety: `words`, and no write.
        unsafe { self.blocking_raw(words.as_mut_ptr(), words.len(), core::ptr::null::<W>(), 0) }
    }
}

impl<'d> Spi<'d, Async> {
    /// A full-duplex master on `sck`, `mosi` and `miso`, moving data with two DMA channels of this
    /// core: `tx_dma` paced by the SPI's transmit-buffer-empty event, `rx_dma` by its
    /// receive-buffer-full event. Blocking transfers work too.
    ///
    /// Panics as [`Spi::new_blocking`] does.
    pub fn new<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        tx_dma: Dma<'d>,
        rx_dma: Dma<'d>,
        config: Config,
    ) -> Self {
        let groups = [("SCK", sck.group()), ("MOSI", mosi.group()), ("MISO", miso.group())];
        let pins = [Some(sck_pin(sck)), Some(mosi_pin(mosi)), Some(miso_pin(miso)), None];
        Self::new_inner(peri, &groups, pins, Some((tx_dma, rx_dma)), config)
    }

    /// Send `write` and receive into `read` at once, by DMA; unequal lengths as
    /// [`Spi::blocking_transfer`].
    ///
    /// With the M85 D-cache on, frames that land in a cache line `read` only partly covers go
    /// through the driver's own buffer and are copied in by the CPU, so data sharing those lines
    /// is safe to write meanwhile. A transfer that stops making progress panics after a while;
    /// wrap it in `embassy_time::with_timeout` to give up sooner.
    pub async fn transfer<W: Word>(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        // Safety: both slices, borrowed for the whole transfer.
        unsafe { self.dma_raw(read.as_mut_ptr(), read.len(), write.as_ptr(), write.len()) }.await
    }

    /// Send `words`, then replace them with the words received, by DMA.
    pub async fn transfer_in_place<W: Word>(&mut self, words: &mut [W]) -> Result<(), Error> {
        let (p, n) = (words.as_mut_ptr(), words.len());
        // Safety: one slice, in place, borrowed for the whole transfer.
        unsafe { self.dma_raw(p, n, p, n) }.await
    }

    /// Send `words` by DMA, dropping what is received.
    pub async fn write<W: Word>(&mut self, words: &[W]) -> Result<(), Error> {
        // Safety: `words`, borrowed for the whole transfer; no read.
        unsafe { self.dma_raw(core::ptr::null_mut::<W>(), 0, words.as_ptr(), words.len()) }.await
    }

    /// Receive into `words` by DMA, sending 0 words.
    pub async fn read<W: Word>(&mut self, words: &mut [W]) -> Result<(), Error> {
        // Safety: `words`, borrowed for the whole transfer; no write.
        unsafe { self.dma_raw(words.as_mut_ptr(), words.len(), core::ptr::null::<W>(), 0) }.await
    }

    /// The DMA counterpart of [`Self::blocking_raw`]. The transfer is cut into segments that each
    /// have one source and one destination mode (the buffers, or a fixed 0 word to send / a
    /// scratch word to receive into where one side is longer) and at most 65 535 frames. The last
    /// frame of all is written by the CPU once the transmit FIFO is empty and the burst can end
    /// there (as the blocking path). Dropping the future stops both channels and the SPI, and
    /// empties the FIFOs.
    ///
    /// # Safety
    ///
    /// As [`Self::blocking_raw`], for the whole (possibly dropped) transfer.
    async unsafe fn dma_raw<W: Word>(
        &mut self,
        read: *mut W,
        read_len: usize,
        write: *const W,
        write_len: usize,
    ) -> Result<(), Error> {
        use crate::dma::{bus_addr, dcache_clean, dcache_invalidate_after, dcache_invalidate_preserving};
        let n = read_len.max(write_len);
        if n == 0 {
            return Ok(());
        }
        let size = core::mem::size_of::<W>();
        // With the D-cache on, frames landing in a line `read` only partly covers (`0..h`, `t..`)
        // are received into `bounce` and copied in by the CPU at the end: the DMA never writes,
        // and nothing invalidates, a line that also holds other data the CPU may be writing.
        let (h, t) = if crate::dma::dcache_on() {
            edge_frames(read as usize, read_len, size)
        } else {
            (0, read_len)
        };
        let bounce = self.bounce.0.get() as *mut u8; // raw-reg: a RAM buffer
        let mid = (read.wrapping_add(h) as usize, (t - h) * size);
        // What the CPU wrote reaches SRAM before the receive buffer's lines leave the cache (in
        // place, the same lines: cleaned first, so nothing is lost). The fill word too: SRAM holds
        // 0 only once it's written back (a cache on before `.bss` was zeroed would hold it).
        dcache_clean(write as usize, write_len * size);
        dcache_clean(SCRATCH.zero() as usize, 4);
        dcache_invalidate_preserving(mid.0, mid.1);
        if h > 0 || t < read_len {
            // The bounce lines are the driver's own: nothing else to preserve.
            crate::cache::clean_invalidate(bounce as usize, 2 * crate::cache::LINE);
        }

        let r = self.regs;
        self.prepare::<W>();
        // The events pace the DMA only with their interrupt requests enabled (43.2.3).
        r.spcr().modify(|w| {
            w.set_sptie(true);
            w.set_sprie(true);
        });
        // On a drop: after the channels have stopped (their futures drop first), the SPI stops,
        // and lines the CPU may have fetched mid-transfer are dropped.
        let guard = OnDrop::new(move || {
            abort(r);
            dcache_invalidate_after(mid.0, mid.1);
        });
        let spdr = bus_addr(r.spdr().as_ptr() as usize);
        let (txi, rxi) = (self.txi, self.rxi);
        let tx_dma = self.tx_dma.as_mut().unwrap();
        let rx_dma = self.rx_dma.as_mut().unwrap();
        let common = read_len.min(write_len);
        // The two sides run as separate chains: in a burst the last frame a segment sends stays
        // open until the next frame comes, so a segment's reception ends only once the transmit
        // side has moved on to the next segment.
        let tx_chain = async {
            for (k, (start, end)) in segments(n, [common]).enumerate() {
                let (addr, inc) = if start < write_len {
                    (bus_addr(write.wrapping_add(start) as usize), true)
                } else {
                    (bus_addr(SCRATCH.zero() as usize), false)
                };
                // The last frame of all is the CPU's (below).
                let count = end - start - (end == n) as usize;
                // Safety: SPDR and this segment's part of `write` (or the 0 word).
                let dma = unsafe { tx_dma.paced::<W>(txi, addr, inc, spdr, false, count) };
                // Once the channel is armed: the SPI enabled (first segment), or the
                // transmit-buffer-empty flag cleared so that it sets, and signals, again (its set
                // condition is a level, 43.2.9).
                let kick = async {
                    if k == 0 {
                        r.spcr().modify(|w| w.set_spe(true));
                    } else {
                        r.spsrc().write(|w| w.set_sptefc(true));
                    }
                };
                embassy_futures::join::join(dma, kick).await;
            }
            wait_for(r, "an empty transmit FIFO", || {
                r.sptfsr().read().tfdn() as usize == FIFO
            })
            .await;
            r.spcmd(0).modify(|w| w.set_sslkp(false));
            // Safety: n - 1 < write_len words of `write`.
            let w = if n - 1 < write_len {
                unsafe { write.add(n - 1).read() }.to_u32()
            } else {
                0
            };
            r.spdr().write_value(pac::spi::regs::Spdr(w));
        };
        let rx_chain = async {
            for (start, end) in segments(n, [common, h, t]) {
                let (addr, inc) = if start < h {
                    (bounce.wrapping_add(start * size) as usize, true)
                } else if start < t {
                    (read.wrapping_add(start) as usize, true)
                } else if start < read_len {
                    (
                        bounce.wrapping_add(crate::cache::LINE + (start - t) * size) as usize,
                        true,
                    )
                } else {
                    (SCRATCH.sink() as usize, false)
                };
                // Safety: SPDR and this segment's part of `read` (or the bounce or scratch words).
                let dma = unsafe { rx_dma.paced::<W>(rxi, spdr, false, bus_addr(addr), inc, end - start) };
                // Frames may already wait in the receive FIFO: clear its flag so that it sets,
                // and signals, again for the newly armed channel. (The first segment's channel is
                // armed before the transmit chain enables the SPI anyway: `join` polls this chain
                // first.)
                let kick = async {
                    r.spsrc().write(|w| w.set_sprfc(true));
                };
                embassy_futures::join::join(dma, kick).await;
            }
        };
        embassy_futures::join::join(rx_chain, tx_chain).await;
        wait_for(r, "the bus to go idle", || !r.spsr().read().idlnf()).await;
        guard.defuse();
        r.spcr().modify(|w| {
            w.set_sptie(false);
            w.set_sprie(false);
        });
        let res = self.end();
        dcache_invalidate_after(mid.0, mid.1);
        if h > 0 || t < read_len {
            // Safety: the driver's own lines, which only the DMA wrote.
            unsafe { crate::cache::invalidate(bounce as usize, 2 * crate::cache::LINE) };
            // Safety: frames 0..h and t..read_len of `read`, from the bounce lines.
            unsafe {
                core::ptr::copy_nonoverlapping(bounce, read as *mut u8, h * size); // raw-reg: RAM buffers
                core::ptr::copy_nonoverlapping(
                    bounce.add(crate::cache::LINE),
                    read.add(t) as *mut u8, // raw-reg: a RAM buffer
                    (read_len - t) * size,
                );
            }
        }
        res
    }
}

/// `[start, end)` ranges covering `0..n`, of at most 65 535 frames (one DMA count), split at each
/// of `cuts` (where a source or destination changes mode or place).
fn segments<const C: usize>(n: usize, cuts: [usize; C]) -> impl Iterator<Item = (usize, usize)> {
    let mut pos = 0;
    core::iter::from_fn(move || {
        if pos >= n {
            return None;
        }
        let mut end = (pos + crate::dma::MAX_COUNT).min(n);
        for c in cuts {
            if c > pos {
                end = end.min(c);
            }
        }
        let s = (pos, end);
        pos = end;
        Some(s)
    })
}

/// The frames of a read buffer at `addr`, `len` frames of `size` bytes, in cache lines it only
/// partly covers: `(h, t)` with frames `0..h` in the head line and `t..len` in the tail line
/// (both at most 31 bytes), `h..t` whole lines.
fn edge_frames(addr: usize, len: usize, size: usize) -> (usize, usize) {
    let line = crate::cache::LINE;
    let h = (((line - addr % line) % line) / size).min(len);
    let t = len.saturating_sub(((addr + len * size) % line) / size).max(h);
    (h, t)
}

/// Clear the flags that are set: the error flags only if `errors_only` (see [`spsrc_for`]).
fn clear_flags(r: pac::spi::Spi, errors_only: bool) {
    let c = spsrc_for(r.spsr().read(), errors_only);
    if c != Spsrc(0) {
        r.spsrc().write_value(c);
    }
}

/// Stop a dropped transfer: SPI and its DMA requests off, FIFOs emptied (SPE already 0, 43.2.14),
/// flags cleared. (The DMA channels stop themselves when their transfer futures drop, first.)
fn abort(r: pac::spi::Spi) {
    r.spcr().modify(|w| {
        w.set_spe(false);
        w.set_sptie(false);
        w.set_sprie(false);
    });
    r.spfcr().write(|w| w.set_spfrst(true));
    clear_flags(r, false);
}

/// Wait, yielding, until `done`; panics with `what` and the SPI's state after [`IDLE_POLLS`] polls.
async fn wait_for(r: pac::spi::Spi, what: &str, done: impl Fn() -> bool) {
    let mut n = 0u32;
    while !done() {
        n += 1;
        if n == IDLE_POLLS {
            panic!(
                "embassy-ra: SPI stalled waiting for {}: SPSR {:#x} SPTFSR {} SPRFSR {}",
                what,
                r.spsr().read().0,   // raw-reg: a diagnostic dump of the register
                r.sptfsr().read().0, // raw-reg: a diagnostic dump of the register
                r.sprfsr().read().0  // raw-reg: a diagnostic dump of the register
            );
        }
        embassy_futures::yield_now().await;
    }
}

/// A fixed 0 word to send and a word to receive into where one side of a DMA transfer is longer
/// than the other. A cache line of its own: the CPU never touches it.
#[repr(C, align(32))]
struct Scratch(core::cell::UnsafeCell<[u32; 2]>);
// Safety: only DMA reads word 0 (always 0) and writes word 1 (never read).
unsafe impl Sync for Scratch {}
static SCRATCH: Scratch = Scratch(core::cell::UnsafeCell::new([0; 2]));
impl Scratch {
    fn zero(&self) -> *const u32 {
        self.0.get() as *const u32 // raw-reg: the DMA scratch word in RAM
    }
    fn sink(&self) -> *mut u32 {
        (self.0.get() as *mut u32).wrapping_add(1) // raw-reg: the DMA scratch word in RAM
    }
}

/// Leave the fill word as a cached 0 over 0xFF in SRAM (as a D-cache turned on before `.bss` was
/// zeroed would), for the hardware tests. Call with the M85 D-cache on.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_scratch_stale() {
    let z = SCRATCH.zero() as *mut u32; // raw-reg: the DMA scratch word in RAM
    // Safety: the scratch word, with no transfer running.
    unsafe { z.write_volatile(0xFFFF_FFFF) }; // raw-reg: the DMA scratch word in RAM
    crate::cache::clean(z as usize, 4);
    unsafe { z.write_volatile(0) }; // raw-reg: the DMA scratch word in RAM
}

macro_rules! spi_bus_async {
    ($w:ty) => {
        impl embedded_hal_async::spi::SpiBus<$w> for Spi<'_, Async> {
            async fn read(&mut self, words: &mut [$w]) -> Result<(), Error> {
                Spi::read(self, words).await
            }
            async fn write(&mut self, words: &[$w]) -> Result<(), Error> {
                Spi::write(self, words).await
            }
            async fn transfer(&mut self, read: &mut [$w], write: &[$w]) -> Result<(), Error> {
                Spi::transfer(self, read, write).await
            }
            async fn transfer_in_place(&mut self, words: &mut [$w]) -> Result<(), Error> {
                Spi::transfer_in_place(self, words).await
            }
            async fn flush(&mut self) -> Result<(), Error> {
                Ok(())
            }
        }
    };
}
spi_bus_async!(u8);
spi_bus_async!(u16);
spi_bus_async!(u32);

impl<M: DriverMode> Drop for Spi<'_, M> {
    fn drop(&mut self) {
        self.regs.spcr().write_value(pac::spi::regs::Spcr(0));
        crate::shared::set_module_stop(self.module, true);
        // The pins go back to their reset state (PeripheralPin's drop), then the channel is free.
        for p in &mut self._pins {
            *p = None;
        }
        crate::claim::release_own(Resource::Peripheral(self.claim));
    }
}

impl<M: DriverMode> embedded_hal_1::spi::ErrorType for Spi<'_, M> {
    type Error = Error;
}

macro_rules! spi_bus {
    ($w:ty) => {
        impl<M: DriverMode> embedded_hal_1::spi::SpiBus<$w> for Spi<'_, M> {
            fn read(&mut self, words: &mut [$w]) -> Result<(), Error> {
                self.blocking_read(words)
            }
            fn write(&mut self, words: &[$w]) -> Result<(), Error> {
                self.blocking_write(words)
            }
            fn transfer(&mut self, read: &mut [$w], write: &[$w]) -> Result<(), Error> {
                self.blocking_transfer(read, write)
            }
            fn transfer_in_place(&mut self, words: &mut [$w]) -> Result<(), Error> {
                self.blocking_transfer_in_place(words)
            }
            fn flush(&mut self) -> Result<(), Error> {
                // Every transfer waits for the bus to go idle before it returns.
                Ok(())
            }
        }
    };
}
spi_bus!(u8);
spi_bus!(u16);
spi_bus!(u32);

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry `T`'s ", $what, ".")]
        pub trait $trait<T: Instance>: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The pin group (`_A`, `_B`, `_C`), if the function has one.
            fn group(&self) -> Option<char>;
        }
    };
}
pin_trait!(SckPin, "clock (RSPCK)");
pin_trait!(MosiPin, "MOSI");
pin_trait!(MisoPin, "MISO");

/// A pin that can carry one of `T`'s slave selects (SSLn0..SSLn3). No constructor takes one yet:
/// chip select is a GPIO (see [`spcmd`]); this is for a hardware-SSL mode later.
pub trait CsPin<T: Instance>: crate::gpio::Pin {
    /// PmnPFS.PSEL for the function.
    fn psel(&self) -> u8;
    /// The pin group (`_A`, `_B`, `_C`), if the function has one.
    fn group(&self) -> Option<char>;
    /// Which SSL (0–3).
    fn ssl(&self) -> u8;
}

macro_rules! impl_spi_pin {
    ($pin:ident, $inst:ident, Cs, $psel:expr, $group:expr, $ssl:expr) => {
        impl CsPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
            fn ssl(&self) -> u8 {
                $ssl
            }
        }
    };
    ($pin:ident, $inst:ident, $trait:ident, $psel:expr, $group:expr) => {
        impl $trait<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
        }
    };
}
foreach_spi_pin!(impl_spi_pin);

#[cfg(test)]
mod tests {
    use embedded_hal_1::spi::{MODE_0, MODE_1, MODE_2, MODE_3};

    use super::*;

    const TCLK: Hertz = Hertz(125_000_000);

    fn rate(tclk: Hertz, spbr: u8, brdv: u8) -> u32 {
        tclk.0 / (2 * (spbr as u32 + 1) << brdv)
    }

    #[test]
    fn divider_exact() {
        assert_eq!(divider_for(TCLK, Hertz(62_500_000)), (0, 0, Hertz(62_500_000)));
        let (spbr, brdv, actual) = divider_for(TCLK, Hertz::mhz(1));
        assert!(actual.0 <= 1_000_000);
        assert_eq!(actual.0, rate(TCLK, spbr, brdv));
        // No setting is faster and still at most 1 MHz.
        for b in 0..4 {
            for n in 0..=255u8 {
                let r = rate(TCLK, n, b);
                assert!(r > 1_000_000 || r <= actual.0, "SPBR {n} BRDV {b} gives {r}");
            }
        }
    }

    #[test]
    fn divider_never_above() {
        for want in [1_000, 7_000_000, 20_000_000, 33_000_000, 61_000_000, 200_000_000] {
            let (spbr, brdv, actual) = divider_for(TCLK, Hertz(want));
            assert!(actual.0 <= want || want < rate(TCLK, 255, 3), "{want}: {actual:?}");
            assert_eq!(actual.0, rate(TCLK, spbr, brdv));
        }
    }

    #[test]
    fn divider_floor() {
        assert_eq!(divider_for(TCLK, Hertz(1_000)), (255, 3, Hertz(125_000_000 / 4096)));
    }

    #[test]
    fn divider_follows_pclka() {
        assert_eq!(divider_for(Hertz(62_500_000), Hertz(62_500_000)).2, Hertz(31_250_000));
    }

    /// The SPI register values equal what the bit-constant code before the PAC conversion wrote
    /// (SPCMD: CPHA 0, CPOL 1, BRDV 3:2, SSLKP 7, LSBF 12, SPB 20:16; SPCR: SCKASE 12, BFDS 13,
    /// MSTR 30, BPEN 31; SPCR3.SPBR 15:8; SPSRC: SPSR's flag bits 23, 24, 26–31).
    #[test]
    fn spi_values() {
        for mode in [MODE_0, MODE_1, MODE_2, MODE_3] {
            for order in [BitOrder::MsbFirst, BitOrder::LsbFirst] {
                for bits in [8u8, 16, 32] {
                    for brdv in 0..4u8 {
                        let cpha = (mode.phase == Phase::CaptureOnSecondTransition) as u32;
                        let cpol = (mode.polarity == Polarity::IdleHigh) as u32;
                        let lsbf = (order == BitOrder::LsbFirst) as u32;
                        let old = cpha | cpol << 1 | (brdv as u32) << 2 | 1 << 7 | lsbf << 12 | (bits as u32 - 1) << 16;
                        assert_eq!(spcmd(mode, order, bits, brdv).0, old);
                    }
                }
            }
        }
        assert_eq!(spcr_master().0, 1 << 30 | 1 << 31 | 1 << 13 | 1 << 12);
        for spbr in [0u8, 1, 124, 255] {
            assert_eq!(spcr3(spbr).0, (spbr as u32) << 8);
        }
        for s in [0u32, 0xFFFF_FFFF, 0x8200_0000, 0x2100_0000, 0x1C80_0000, 0x0200_0000] {
            let s = pac::spi::regs::Spsr(s);
            assert_eq!(spsrc_for(s, true).0, s.0 & (1 << 24 | 1 << 26 | 1 << 27 | 1 << 28));
            assert_eq!(spsrc_for(s, false).0, s.0 & 0xFD80_0000);
        }
    }

    #[test]
    fn spcmd_word_and_mode() {
        // CPHA 0, CPOL 1, BRDV 3:2, SSLKP 7, LSBF 12, SPB 20:16 (bits − 1), SSLA 26:24 = 0.
        let v = spcmd(MODE_3, BitOrder::MsbFirst, 16, 1).0;
        assert_eq!(v, 1 | 1 << 1 | 1 << 2 | 1 << 7 | 0x0F << 16);
        let v = spcmd(MODE_0, BitOrder::LsbFirst, 8, 3).0;
        assert_eq!(v, 3 << 2 | 1 << 7 | 1 << 12 | 0x07 << 16);
        assert_eq!(spcmd(MODE_0, BitOrder::MsbFirst, 32, 0).0, 1 << 7 | 0x1F << 16);
    }

    #[test]
    fn read_edges() {
        // Line-aligned at both ends: no edge frames.
        assert_eq!(edge_frames(0x1000, 64, 1), (0, 64));
        // 4 bytes into a line, 1000 bytes: 28 head bytes, (4 + 1000) % 32 = 12 tail bytes.
        assert_eq!(edge_frames(0x1004, 1000, 1), (28, 988));
        // All in one line.
        assert_eq!(edge_frames(0x1004, 20, 1), (20, 20));
        assert_eq!(edge_frames(0x1004, 0, 1), (0, 0));
        // Halfwords: 0x1010 has 16 head bytes = 8 frames; ends at 0x1010 + 200 = 0x10D8, 24 tail bytes.
        assert_eq!(edge_frames(0x1010, 100, 2), (8, 88));
        // Words, crossing one line boundary only.
        assert_eq!(edge_frames(0x1018, 4, 4), (2, 2));
    }

    #[test]
    fn dma_segments() {
        let v = |r: usize, w: usize| segments(r.max(w), [r.min(w)]).collect::<std::vec::Vec<_>>();
        assert_eq!(v(10, 10), [(0, 10)]);
        assert_eq!(v(10, 4), [(0, 4), (4, 10)]);
        assert_eq!(v(4, 10), [(0, 4), (4, 10)]);
        assert_eq!(v(0, 7), [(0, 7)]);
        assert_eq!(v(100_000, 100_000), [(0, 65_535), (65_535, 100_000)]);
        assert_eq!(v(70_000, 3), [(0, 3), (3, 65_538), (65_538, 70_000)]);
        assert_eq!(v(0, 0), []);
        let e: [(usize, usize); 4] = [(0, 28), (28, 500), (500, 988), (988, 1000)];
        assert_eq!(segments(1000, [1000, 28, 988, 500]).collect::<std::vec::Vec<_>>(), e);
    }

    #[test]
    fn pin_groups() {
        assert_eq!(
            check_groups(&[("SCK", Some('B')), ("MOSI", None), ("MISO", Some('B'))]),
            Ok(())
        );
        assert_eq!(check_groups(&[("SCK", None), ("MOSI", None)]), Ok(()));
        assert_eq!(
            check_groups(&[("SCK", Some('B')), ("MOSI", Some('B')), ("MISO", Some('C'))]),
            Err(GroupMismatch {
                a: ("SCK", 'B'),
                b: ("MISO", 'C')
            })
        );
    }
}
