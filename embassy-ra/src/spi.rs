//! Serial Peripheral Interface (User's Manual section 43): SPI0 and SPI1 as masters.
//!
//! The SPI's signals are named by channel letter: A for SPI0 (`MOSIA`, `RSPCKA`, `SSLA0`), B for
//! SPI1. A pin's function name also carries a pin group, `_A`, `_B` or `_C` (`MOSIA_B`): all the
//! pins one SPI uses must come from the same group (20.6). The pin traits below are generated from
//! the manual's pin-function tables (section 20.6, through `renesas-ra-metapac`'s metadata).
//!
//! The operation clock (TCLK) is PCLKA (SPCR.BPEN = 1, the synchronization circuit bypassed,
//! 43.2.3); the bit rate is TCLK / (2 × (SPBR + 1) × 2^BRDV) (43.2.5).

use core::marker::PhantomData;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embedded_hal_1::spi::{Mode, Phase, Polarity};

use crate::claim::Resource;
use crate::dma::{Dma, Word};
use crate::gpio::PeripheralPin;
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

// SPCR (43.2.3).
const SPCR_SPE: u32 = 1 << 0;
const SPCR_SCKASE: u32 = 1 << 12;
const SPCR_BFDS: u32 = 1 << 13;
const SPCR_SPRIE: u32 = 1 << 17;
const SPCR_SPTIE: u32 = 1 << 20;
const SPCR_MSTR: u32 = 1 << 30;
const SPCR_BPEN: u32 = 1 << 31;
// SPCMDn (43.2.6).
const SPCMD_SSLKP: u32 = 1 << 7;
// SPCR2 (43.2.4).
#[cfg(feature = "_test")]
const SPCR2_SPLP2: u32 = 1 << 17;
// SPSR (43.2.9) and its clear register SPSRC (43.2.13), same bit positions.
const SPSR_OVRF: u32 = 1 << 24;
const SPSR_IDLNF: u32 = 1 << 25;
const SPSR_MODF: u32 = 1 << 26;
const SPSR_ERRORS: u32 = SPSR_OVRF | SPSR_MODF | 1 << 27 | 1 << 28; // OVRF, MODF, PERF, UDRF
const SPSR_SPTEF: u32 = 1 << 29;
const SPSR_SPRF: u32 = 1 << 31;
/// FIFO stages each way (43.2.1).
const FIFO: usize = 4;
/// SPSR polls waiting for the bus to go idle after the last frame.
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
pub(crate) fn spcmd(mode: Mode, order: BitOrder, bits: u8, brdv: u8) -> u32 {
    let cpha = (mode.phase == Phase::CaptureOnSecondTransition) as u32;
    let cpol = (mode.polarity == Polarity::IdleHigh) as u32;
    let lsbf = (order == BitOrder::LsbFirst) as u32;
    cpha | cpol << 1 | (brdv as u32 & 3) << 2 | SPCMD_SSLKP | lsbf << 12 | ((bits as u32 - 1) & 0x1F) << 16
}

/// The pins' groups agree (20.6: one SPI's pins are all `_A`, all `_B` or all `_C`); else the
/// first two that differ.
pub(crate) fn check_groups(groups: &[Option<char>]) -> Result<(), (char, char)> {
    let mut seen: Option<char> = None;
    for g in groups.iter().flatten() {
        match seen {
            Some(s) if s != *g => return Err((s, *g)),
            _ => seen = Some(*g),
        }
    }
    Ok(())
}

/// [`check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(groups: &[Option<char>]) -> Result<(), (char, char)> {
    check_groups(groups)
}

pub(crate) mod sealed {
    pub trait Instance {
        const INDEX: u8;
        fn regs() -> crate::pac::spi::Spi;
    }
}

/// An SPI channel: `SPI0_B` or `SPI1_B`.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + embassy_hal_internal::PeripheralType + 'static {
    /// MSTPCRB bit (11.2): MSTPB19 for SPI0, MSTPB18 for SPI1.
    const MSTPB: u32;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// SPIn_SPRI, receive buffer full (Table 14.5).
    const RXI: Event;
    /// SPIn_SPTI, transmit buffer empty (Table 14.5).
    const TXI: Event;
    /// SPIn_SPEI, error (Table 14.5).
    const ERI: Event;
    /// SPIn_SPCEND, communication end (Table 14.5).
    const CEI: Event;
}

macro_rules! instance {
    ($name:ident, $index:expr, $mstpb:expr, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            const INDEX: u8 = $index;
            fn regs() -> pac::spi::Spi {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MSTPB: u32 = $mstpb;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
            const ERI: Event = Event($event + 3);
            const CEI: Event = Event($event + 4);
        }
    };
}
// Events: SPI0 0x318 (SPRI), 0x319 (SPTI), 0x31A (SPII), 0x31B (SPEI), 0x31C (SPCEND); SPI1 0x31D..0x321.
instance!(SPI0_B, 0, 19, 0x318);
instance!(SPI1_B, 1, 18, 0x31D);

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
    mstpb: u32,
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
    _mode: PhantomData<(&'d (), M)>,
}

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
        let groups = [sck.group(), mosi.group(), miso.group()];
        let (s, o, i) = (sck.psel(), mosi.psel(), miso.psel());
        Self::new_inner(
            peri,
            &groups,
            [
                Some((sck.into(), s)),
                Some((mosi.into(), o)),
                Some((miso.into(), i)),
                None,
            ],
            None,
            config,
        )
    }

    /// A transmit-only master (no MISO): reads return 0.
    pub fn new_blocking_txonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Self {
        let groups = [sck.group(), mosi.group()];
        let (s, o) = (sck.psel(), mosi.psel());
        Self::new_inner(
            peri,
            &groups,
            [Some((sck.into(), s)), Some((mosi.into(), o)), None, None],
            None,
            config,
        )
    }

    /// A receive-only master (no MOSI; the SPI still clocks out 0x00 words, on no pin).
    pub fn new_blocking_rxonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Self {
        let groups = [sck.group(), miso.group()];
        let (s, i) = (sck.psel(), miso.psel());
        Self::new_inner(
            peri,
            &groups,
            [Some((sck.into(), s)), None, Some((miso.into(), i)), None],
            None,
            config,
        )
    }
}

impl<'d, M: DriverMode> Spi<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        groups: &[Option<char>],
        pins: [Option<(Peri<'d, crate::gpio::AnyPin>, u8)>; 4],
        dma: Option<(Dma<'d>, Dma<'d>)>,
        config: Config,
    ) -> Self {
        if let Err((a, b)) = check_groups(groups) {
            panic!(
                "embassy-ra: SPI pins from two pin groups, _{} and _{} (User's Manual 20.6)",
                a, b
            );
        }
        crate::claim::claim_or_panic(Resource::Peripheral(T::CLAIM));
        let pins = pins.map(|p| p.map(|(pin, psel)| PeripheralPin::new(pin, psel)));
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !(1 << T::MSTPB));
        let mut this = Self {
            regs: T::regs(),
            claim: T::CLAIM,
            mstpb: T::MSTPB,
            pclka: pclka(),
            frequency: Hertz(0),
            config,
            bits: 8,
            _pins: pins,
            tx_dma: None,
            rx_dma: None,
            txi: T::TXI,
            rxi: T::RXI,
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
        r.spcr().write_value(pac::spi::regs::Spcr(0));
        let (spbr, brdv, actual) = divider_for(self.pclka, config.frequency);
        r.spcr3().write_value(pac::spi::regs::Spcr3((spbr as u32) << 8));
        r.spcmd(0).write_value(pac::spi::regs::Spcmd(spcmd(
            config.mode,
            config.bit_order,
            self.bits,
            brdv,
        )));
        r.spdcr().write_value(pac::spi::regs::Spdcr(0));
        r.spdcr2().write_value(pac::spi::regs::Spdcr2(0));
        r.spfcr().write_value(pac::spi::regs::Spfcr(1)); // SPFRST: empty both FIFOs.
        r.spsrc().write_value(pac::spi::regs::Spsrc(0xFF80_0000)); // clear every flag
        // Master, PCLKA as TCLK, 4-wire Motorola SPI, full duplex.
        // No delay between burst frames (BFDS, with SPCMD.SSLKP). RSPCK stops while the receive
        // FIFO is full instead of overrunning it (SCKASE, 43.3.10.1).
        r.spcr()
            .write_value(pac::spi::regs::Spcr(SPCR_MSTR | SPCR_BPEN | SPCR_BFDS | SPCR_SCKASE));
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
        let r = self.regs;
        let spcr = r.spcr().read().0;
        r.spcr().write_value(pac::spi::regs::Spcr(spcr & !SPCR_SPE));
        r.spcr2()
            .modify(|v| v.0 = if on { v.0 | SPCR2_SPLP2 } else { v.0 & !SPCR2_SPLP2 });
        r.spcr().write_value(pac::spi::regs::Spcr(spcr & !SPCR_SPE));
    }

    /// Set the word size (SPCMD0.SPB) for `W` and burst mode (SSLKP) with the SPI disabled, and
    /// clear the error flags.
    fn prepare<W: Word>(&mut self) {
        let r = self.regs;
        let bits = 8u8 << W::SIZE;
        self.bits = bits;
        r.spcmd(0)
            .modify(|v| v.0 = (v.0 & !(0x1F << 16)) | ((bits as u32 - 1) << 16) | SPCMD_SSLKP);
        r.spsrc().write_value(pac::spi::regs::Spsrc(SPSR_ERRORS));
    }

    /// [`Self::prepare`], then enable the SPI.
    fn begin<W: Word>(&mut self) {
        self.prepare::<W>();
        self.regs.spcr().modify(|v| v.0 |= SPCR_SPE);
    }

    /// Wait for the last frame to leave, disable the SPI, and report any error flag.
    fn end(&mut self) -> Result<(), Error> {
        let r = self.regs;
        let mut n = 0;
        while r.spsr().read().0 & SPSR_IDLNF != 0 {
            n += 1;
            if n == IDLE_POLLS {
                panic!("embassy-ra: SPI did not go idle");
            }
        }
        r.spcr().modify(|v| v.0 &= !SPCR_SPE);
        let s = r.spsr().read().0;
        r.spsrc().write_value(pac::spi::regs::Spsrc(SPSR_ERRORS));
        if s & SPSR_OVRF != 0 {
            Err(Error::Overrun)
        } else if s & SPSR_MODF != 0 {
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
                    r.spsr().read().0,
                    r.sptfsr().read().0,
                    r.sprfsr().read().0
                );
            }
            // As many frames as the transmit FIFO has room for and the receive FIFO can take.
            let free = (r.sptfsr().read().0 & 7) as usize;
            let mut k = free.min(FIFO - (sent - got)).min(n - sent);
            if k > 0 && sent + k == n {
                // The last frame goes alone, into an empty FIFO, once the burst can end there.
                k -= 1;
                if k == 0 && free == FIFO {
                    r.spcmd(0).modify(|v| v.0 &= !SPCMD_SSLKP);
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
            let avail = (r.sprfsr().read().0 & 7) as usize;
            for _ in 0..avail {
                let v = r.spdr().read().0;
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
        let groups = [sck.group(), mosi.group(), miso.group()];
        let (s, o, i) = (sck.psel(), mosi.psel(), miso.psel());
        Self::new_inner(
            peri,
            &groups,
            [
                Some((sck.into(), s)),
                Some((mosi.into(), o)),
                Some((miso.into(), i)),
                None,
            ],
            Some((tx_dma, rx_dma)),
            config,
        )
    }

    /// Send `write` and receive into `read` at once, by DMA; unequal lengths as
    /// [`Spi::blocking_transfer`].
    ///
    /// With the M85 D-cache on, don't write bytes that share a cache line with `read` while the
    /// transfer runs (see [`crate::dma`]).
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
        // What the CPU wrote reaches SRAM before the receive buffer's lines leave the cache (in
        // place, the same lines: cleaned first, so nothing is lost).
        dcache_clean(write as usize, write_len * size);
        dcache_invalidate_preserving(read as usize, read_len * size);

        let r = self.regs;
        self.prepare::<W>();
        // The events pace the DMA only with their interrupt requests enabled (43.2.3).
        r.spcr().modify(|v| v.0 |= SPCR_SPTIE | SPCR_SPRIE);
        let guard = OnDrop::new(move || abort(r));
        let spdr = bus_addr(r.spdr().as_ptr() as usize);
        let (txi, rxi) = (self.txi, self.rxi);
        let tx_dma = self.tx_dma.as_mut().unwrap();
        let rx_dma = self.rx_dma.as_mut().unwrap();
        // The two sides run as separate chains: in a burst the last frame a segment sends stays
        // open until the next frame comes, so a segment's reception ends only once the transmit
        // side has moved on to the next segment.
        let tx_chain = async {
            for (k, (start, end)) in segments(read_len, write_len).enumerate() {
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
                // transmit-buffer-empty flag cleared so that it sets, and signals, again.
                let kick = async {
                    if k == 0 {
                        r.spcr().modify(|v| v.0 |= SPCR_SPE);
                    } else {
                        r.spsrc().write_value(pac::spi::regs::Spsrc(SPSR_SPTEF));
                    }
                };
                embassy_futures::join::join(dma, kick).await;
            }
            while r.sptfsr().read().0 & 7 != FIFO as u32 {
                embassy_futures::yield_now().await;
            }
            r.spcmd(0).modify(|v| v.0 &= !SPCMD_SSLKP);
            // Safety: n - 1 < write_len words of `write`.
            let w = if n - 1 < write_len {
                unsafe { write.add(n - 1).read() }.to_u32()
            } else {
                0
            };
            r.spdr().write_value(pac::spi::regs::Spdr(w));
        };
        let rx_chain = async {
            for (k, (start, end)) in segments(read_len, write_len).enumerate() {
                let (addr, inc) = if start < read_len {
                    (bus_addr(read.wrapping_add(start) as usize), true)
                } else {
                    (bus_addr(SCRATCH.sink() as usize), false)
                };
                // Safety: SPDR and this segment's part of `read` (or the scratch word).
                let dma = unsafe { rx_dma.paced::<W>(rxi, spdr, false, addr, inc, end - start) };
                // Frames may already wait in the receive FIFO: clear its flag so that it sets,
                // and signals, again for the newly armed channel.
                let kick = async {
                    if k > 0 {
                        r.spsrc().write_value(pac::spi::regs::Spsrc(SPSR_SPRF));
                    }
                };
                embassy_futures::join::join(dma, kick).await;
            }
        };
        embassy_futures::join::join(rx_chain, tx_chain).await;
        while r.spsr().read().0 & SPSR_IDLNF != 0 {
            embassy_futures::yield_now().await;
        }
        guard.defuse();
        r.spcr().modify(|v| v.0 &= !(SPCR_SPTIE | SPCR_SPRIE));
        let res = self.end();
        dcache_invalidate_after(read as usize, read_len * size);
        res
    }
}

/// A DMA transfer's segments: `[start, end)` ranges of at most 65 535 frames, split where the
/// shorter of `read_len` and `write_len` ends (one source and one destination mode each).
fn segments(read_len: usize, write_len: usize) -> impl Iterator<Item = (usize, usize)> {
    let n = read_len.max(write_len);
    let common = read_len.min(write_len);
    let mut pos = 0;
    core::iter::from_fn(move || {
        if pos >= n {
            return None;
        }
        let mut end = (pos + crate::dma::MAX_COUNT).min(n);
        if pos < common {
            end = end.min(common);
        }
        let s = (pos, end);
        pos = end;
        Some(s)
    })
}

/// Stop a dropped transfer: SPI and its DMA requests off, FIFOs emptied, flags cleared. (The DMA
/// channels stop themselves when their transfer futures drop.)
fn abort(r: pac::spi::Spi) {
    r.spcr().modify(|v| v.0 &= !(SPCR_SPE | SPCR_SPTIE | SPCR_SPRIE));
    r.spfcr().write_value(pac::spi::regs::Spfcr(1));
    r.spsrc().write_value(pac::spi::regs::Spsrc(0xFF80_0000));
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
        self.0.get() as *const u32
    }
    fn sink(&self) -> *mut u32 {
        (self.0.get() as *mut u32).wrapping_add(1)
    }
}

impl embedded_hal_async::spi::SpiBus<u8> for Spi<'_, Async> {
    async fn read(&mut self, words: &mut [u8]) -> Result<(), Error> {
        Spi::read(self, words).await
    }
    async fn write(&mut self, words: &[u8]) -> Result<(), Error> {
        Spi::write(self, words).await
    }
    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        Spi::transfer(self, read, write).await
    }
    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Error> {
        Spi::transfer_in_place(self, words).await
    }
    async fn flush(&mut self) -> Result<(), Error> {
        Ok(())
    }
}

impl<M: DriverMode> Drop for Spi<'_, M> {
    fn drop(&mut self) {
        self.regs.spcr().write_value(pac::spi::regs::Spcr(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | (1 << self.mstpb));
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

/// A pin that can carry one of `T`'s slave selects (SSLn0..SSLn3).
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
    use embedded_hal_1::spi::{MODE_0, MODE_3};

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

    #[test]
    fn spcmd_word_and_mode() {
        // CPHA 0, CPOL 1, BRDV 3:2, SSLKP 7, LSBF 12, SPB 20:16 (bits − 1), SSLA 26:24 = 0.
        let v = spcmd(MODE_3, BitOrder::MsbFirst, 16, 1);
        assert_eq!(v, 1 | 1 << 1 | 1 << 2 | 1 << 7 | 0x0F << 16);
        let v = spcmd(MODE_0, BitOrder::LsbFirst, 8, 3);
        assert_eq!(v, 3 << 2 | 1 << 7 | 1 << 12 | 0x07 << 16);
        assert_eq!(spcmd(MODE_0, BitOrder::MsbFirst, 32, 0), 1 << 7 | 0x1F << 16);
    }

    #[test]
    fn dma_segments() {
        let v = |r, w| segments(r, w).collect::<std::vec::Vec<_>>();
        assert_eq!(v(10, 10), [(0, 10)]);
        assert_eq!(v(10, 4), [(0, 4), (4, 10)]);
        assert_eq!(v(4, 10), [(0, 4), (4, 10)]);
        assert_eq!(v(0, 7), [(0, 7)]);
        assert_eq!(v(100_000, 100_000), [(0, 65_535), (65_535, 100_000)]);
        assert_eq!(v(70_000, 3), [(0, 3), (3, 65_538), (65_538, 70_000)]);
        assert_eq!(v(0, 0), []);
    }

    #[test]
    fn pin_groups() {
        assert_eq!(check_groups(&[Some('B'), None, Some('B')]), Ok(()));
        assert_eq!(check_groups(&[None, None]), Ok(()));
        assert_eq!(check_groups(&[Some('A'), Some('B')]), Err(('A', 'B')));
    }
}
