//! Serial Sound Interface Enhanced, SSIE (User's Manual section 46): SSIE0 as an I²S/TDM master.
//!
//! The master clock (AUDIO_MCK) is GPT channel 2's output, GTIOC2A, which SSIE takes internally
//! (SSICR.CKS = 1, Fig 46.4): GPT322 toggles it at PCLKD / (2 × (GTPR + 1)), and SSICR.CKDV divides
//! it down to the bit clock. With no audio oscillator the sample rate is the closest this gives,
//! and [`Ssie::sample_rate`] reports it.

use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use crate::dma::Dma;
use crate::gpio::{Drive, GroupMismatch, PeripheralPin, check_groups};
use crate::icu::Event;
use crate::pac;
use crate::time::Hertz;

/// SSICR.CKDV codes 0x0–0xC and the bit-clock divisions they select (46.2.1).
pub(crate) const CKDV_DIV: [u32; 13] = [1, 2, 4, 8, 16, 32, 64, 128, 6, 12, 24, 48, 96];
/// The fastest bit clock: SSIBCK cycle ≥ 80 ns in master mode (Table 62, SSIE timing).
pub(crate) const MAX_BCK: u64 = 12_500_000;

/// A master-clock plan: GPT322's GTPR, SSICR.CKDV, and the sample rate they give.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ClockPlan {
    pub gtpr: u32,
    pub ckdv: u8,
    pub actual_fs: Hertz,
}

/// The plan whose sample rate is closest to `fs` for frames of `bits_per_frame` bits, with the bit
/// clock at most 12.5 MHz: BCK = PCLKD / (2 × (GTPR + 1)) / CKDV, fs = BCK / bits_per_frame. Ties go
/// to the smaller GTPR (the faster master clock). `Err(fs)` if no setting comes within 5 %.
pub(crate) fn clock_plan(pclkd: Hertz, fs: Hertz, bits_per_frame: u32) -> Result<ClockPlan, Hertz> {
    let p = pclkd.0 as u64;
    let want = fs.0 as u64;
    let mut best: Option<(u64, ClockPlan)> = None;
    for (code, &div) in CKDV_DIV.iter().enumerate() {
        let per_n = 2 * div as u64 * bits_per_frame as u64;
        // n = GTPR + 1 near p / (per_n × fs).
        let ideal = p / (per_n * want.max(1));
        for n in ideal.saturating_sub(1).max(1)..=ideal + 2 {
            if n - 1 > u32::MAX as u64 || p / (2 * n * div as u64) > MAX_BCK {
                continue;
            }
            let actual = p / (n * per_n);
            if actual == 0 {
                continue;
            }
            let err = actual.abs_diff(want);
            let plan = ClockPlan {
                gtpr: (n - 1) as u32,
                ckdv: code as u8,
                actual_fs: Hertz(actual as u32),
            };
            if best.is_none_or(|(e, b)| err < e || err == e && plan.gtpr < b.gtpr) {
                best = Some((err, plan));
            }
        }
    }
    // More than 5 % off (a rate the 12.5 MHz bit clock can't carry, or below one GPT period's
    // reach) counts as unreachable rather than a silently different rate.
    best.filter(|(e, _)| e * 20 <= want).map(|(_, p)| p).ok_or(fs)
}

/// An audio frame format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Format {
    /// I²S (46.3.1): two channels, LRCK low for the left, data one bit clock after the LRCK edge.
    I2s,
    /// TDM (46.3.3): 4, 6 or 8 channels per frame, a frame-sync pulse per frame.
    Tdm { channels: u8 },
}

/// Bits per sample. The system word (slot) is 16 bits for 16-bit data and 32 bits otherwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataBits {
    B16,
    B24,
    B32,
}

/// SSIE configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    pub format: Format,
    pub data_bits: DataBits,
    /// The wanted sample rate (frames per second); the closest achievable one is used
    /// ([`Ssie::sample_rate`]).
    pub sample_rate: Hertz,
    /// Turn on the RXD pin's internal pull-up (an unconnected input then reads ones).
    pub rx_pullup: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            format: Format::I2s,
            data_bits: DataBits::B32,
            sample_rate: Hertz(48_000),
            rx_pullup: false,
        }
    }
}

/// System word length in bits.
fn system_word(c: &Config) -> u32 {
    match c.data_bits {
        DataBits::B16 => 16,
        DataBits::B24 | DataBits::B32 => 32,
    }
}

/// Channels (system words) per frame.
fn channels(c: &Config) -> u32 {
    match c.format {
        Format::I2s => 2,
        Format::Tdm { channels } => channels as u32,
    }
}

/// Bits per frame: channels × system word.
pub(crate) fn bits_per_frame(c: &Config) -> u32 {
    channels(c) * system_word(c)
}

// SSICR (46.2.1).
const SSICR_REN: u32 = 1 << 0;
const SSICR_TEN: u32 = 1 << 1;
const SSICR_MST: u32 = 1 << 14;
const SSICR_CKS: u32 = 1 << 30;

/// SSICR for `c` with bit-clock divider code `ckdv`: master mode on GTIOC2A, standard I²S timing
/// (DEL = 0: data one bit clock after the LRCK/FS edge; LRCKP = 0: the frame starts on the falling
/// edge; BCKP = 0: data changes on falling BCK edges), SWL/DWL from the data bits (16/16, 32/24,
/// 32/32), FRM from the channel count (00 for I²S, 01/10/11 for 4/6/8 TDM channels, Fig 46.13).
/// TEN/REN are left 0.
pub(crate) fn ssicr(c: &Config, ckdv: u8) -> Result<u32, &'static str> {
    let (swl, dwl) = match c.data_bits {
        DataBits::B16 => (0b001, 0b001),
        DataBits::B24 => (0b011, 0b101),
        DataBits::B32 => (0b011, 0b110),
    };
    let frm = match c.format {
        Format::I2s => 0b00,
        Format::Tdm { channels: 4 } => 0b01,
        Format::Tdm { channels: 6 } => 0b10,
        Format::Tdm { channels: 8 } => 0b11,
        Format::Tdm { .. } => return Err("TDM takes 4, 6 or 8 channels (SSICR.FRM, Fig 46.13)"),
    };
    Ok(SSICR_MST | SSICR_CKS | (ckdv as u32 & 0xF) << 4 | swl << 16 | dwl << 19 | frm << 22)
}

/// SSIOFR (46.2.7): OMOD 00 for I²S, 01 for TDM; LRCK/FS keeps running while idle (LRCONT, 46.9.2).
pub(crate) fn ssiofr(c: &Config) -> u32 {
    let omod = match c.format {
        Format::I2s => 0b00,
        Format::Tdm { .. } => 0b01,
    };
    omod | SSIOFR_LRCONT
}
const SSIOFR_LRCONT: u32 = 1 << 8;

/// [`crate::gpio::check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(pins: &[(&'static str, Option<char>)]) -> Result<(), crate::gpio::GroupMismatch> {
    crate::gpio::check_groups(pins)
}

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry SSIE0's ", $what, ".")]
        pub trait $trait: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The pin group (`_A`, `_B`), if the function has one.
            fn group(&self) -> Option<char>;
        }
    };
}
pin_trait!(BckPin, "bit clock (SSIBCK0)");
pin_trait!(LrckPin, "LR clock / frame sync (SSILRCK0 / SSIFS0)");
pin_trait!(TxdPin, "transmit data (SSITXD0)");
pin_trait!(RxdPin, "receive data (SSIRXD0)");

macro_rules! impl_ssie_pin {
    ($pin:ident, $trait:ident, $psel:expr, $group:expr) => {
        impl $trait for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
        }
    };
}
foreach_ssie_pin!(impl_ssie_pin);

// SSIFCR (46.2.3).
const SSIFCR_RFRST: u32 = 1 << 0;
const SSIFCR_TFRST: u32 = 1 << 1;
const SSIFCR_RIE: u32 = 1 << 2;
const SSIFCR_TIE: u32 = 1 << 3;
const SSIFCR_SSIRST: u32 = 1 << 16;
const SSIFCR_AUCKE: u32 = 1 << 31;
// SSISR (46.2.2).
const SSISR_IIRQ: u32 = 1 << 25;
/// SSI0_SSITXI, SSI0_SSIRXI (Table 14.5).
const EVENT_TXI: Event = Event(0x0B3);
const EVENT_RXI: Event = Event(0x0B4);
/// MSTPCRC.MSTPC8: SSIE0 (11.2).
const MSTPC_SSIE0: u32 = 1 << 8;
/// Polls before a wait on SSIE (reset release, idle) is declared stuck.
const POLLS: u32 = 10_000_000;

#[cfg(not(test))]
fn pclkd() -> Hertz {
    crate::rcc::clocks().pclkd
}
#[cfg(test)]
fn pclkd() -> Hertz {
    unreachable!("host tests construct no SSIE")
}

fn wait(what: &str, done: impl Fn() -> bool) {
    if !(0..POLLS).any(|_| done()) {
        panic!("embassy-ra: SSIE {} timed out", what);
    }
}

/// A streaming error. The next call resynchronises with the DMA and goes on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The transmit DMA got ahead of what was written: samples went out that were never written
    /// (stale ones, or zeros), or the transmit FIFO underflowed.
    Underrun,
    /// The receive DMA lapped the reader: samples were lost, or the receive FIFO overflowed.
    Overrun,
}

/// Words left between the writer's resync point and the transmit DMA (zeros), so a write never
/// lands where the DMA is reading.
const TX_LEAD: u64 = 8;
// SSISR error flags (46.2.2); cleared by writing 0.
const SSISR_ROIRQ: u32 = 1 << 26;
const SSISR_TUIRQ: u32 = 1 << 29;

/// One direction of the stream: its DMA channel, ring, and the words written to (TX) or read from
/// (RX) the ring since the stream started (`None` until the first call or after an error).
struct Side<'d> {
    dma: Dma<'d>,
    ring: *mut u32,
    len: usize,
    pos: Option<u64>,
}

impl Side<'_> {
    /// Write `samples` (one word per channel slot, frame after frame) into the transmit ring,
    /// waiting for room as the DMA sends it. `Err(Underrun)` if the DMA has sent past what was
    /// written since the last call (the samples are then not written; the next call starts again
    /// just ahead of the DMA, with zeros in between).
    async fn write(&mut self, samples: &[u32]) -> Result<(), Error> {
        let (ring, len) = (self.ring, self.len);
        let mut done = 0;
        while done < samples.len() {
            let count = self.dma.ring_count();
            if take_flag(SSISR_TUIRQ) {
                self.pos = None;
                return Err(Error::Underrun);
            }
            let written = match self.pos {
                Some(w) if count > w => {
                    self.pos = None;
                    return Err(Error::Underrun);
                }
                Some(w) => w,
                None => {
                    // Resync: zeros for the lead, then write from there.
                    for k in count..count + TX_LEAD {
                        // Safety: inside the ring, ahead of the DMA.
                        unsafe { ring.add((k % len as u64) as usize).write_volatile(0) };
                    }
                    crate::dma::dcache_clean(ring as usize, len * 4);
                    self.pos = Some(count + TX_LEAD);
                    count + TX_LEAD
                }
            };
            let free = len - (written - count) as usize;
            if free == 0 {
                self.wait_wrap().await;
                continue;
            }
            let n = free.min(samples.len() - done);
            for (k, &s) in samples[done..done + n].iter().enumerate() {
                let i = ((written + k as u64) % len as u64) as usize;
                // Safety: inside the ring, in the part the DMA has sent already.
                unsafe { ring.add(i).write_volatile(s) };
            }
            let start = (written % len as u64) as usize;
            let first = n.min(len - start);
            crate::dma::dcache_clean(ring.wrapping_add(start) as usize, first * 4);
            crate::dma::dcache_clean(ring as usize, (n - first) * 4);
            self.pos = Some(written + n as u64);
            done += n;
        }
        Ok(())
    }

    /// Read `samples.len()` words from the receive ring, waiting for the DMA to bring them.
    /// `Err(Overrun)` if the DMA lapped the reader since the last call (the next call starts again
    /// at the DMA's position).
    async fn read(&mut self, samples: &mut [u32]) -> Result<(), Error> {
        let (ring, len) = (self.ring, self.len);
        let mut done = 0;
        while done < samples.len() {
            let count = self.dma.ring_count();
            if take_flag(SSISR_ROIRQ) {
                self.pos = None;
                return Err(Error::Overrun);
            }
            let read = *self.pos.get_or_insert(count);
            let avail = match crate::dma::ring_distance(count, read, len) {
                Ok(a) => a,
                Err(_) => {
                    self.pos = None;
                    return Err(Error::Overrun);
                }
            };
            if avail == 0 {
                self.wait_wrap().await;
                continue;
            }
            let n = avail.min(samples.len() - done);
            let start = (read % len as u64) as usize;
            let first = n.min(len - start);
            // The DMA wrote these words to SRAM; drop any cached copy (whole lines inside the ring,
            // which the CPU never writes).
            // Safety: lines of the RX ring only.
            unsafe {
                crate::cache::invalidate(ring.wrapping_add(start) as usize, first * 4);
                crate::cache::invalidate(ring as usize, (n - first) * 4);
            }
            for (k, s) in samples[done..done + n].iter_mut().enumerate() {
                let i = ((read + k as u64) % len as u64) as usize;
                // Safety: inside the ring, in the part the DMA has written.
                *s = unsafe { ring.add(i).read_volatile() };
            }
            // Lapped while copying: the oldest words were overwritten.
            if crate::dma::ring_distance(self.dma.ring_count(), read, len).is_err() {
                self.pos = None;
                return Err(Error::Overrun);
            }
            self.pos = Some(read + n as u64);
            done += n;
        }
        Ok(())
    }

    /// Wait for the ring's next wrap: room (TX) or data (RX) comes as the DMA moves on.
    async fn wait_wrap(&self) {
        let start = self.dma.ring_count();
        let len = self.len as u64;
        core::future::poll_fn(|cx| {
            self.dma.ring_waker(cx);
            if self.dma.ring_count() / len != start / len {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await
    }
}

/// The transmit half of a split [`Ssie`].
pub struct Writer<'a, 'd> {
    side: &'a mut Side<'d>,
}

impl Writer<'_, '_> {
    /// Write `samples` (one word per channel slot, frame after frame) into the transmit ring,
    /// waiting for room as the DMA sends it. `Err(Underrun)` if the DMA has sent past what was
    /// written since the last call (the samples are then not written; the next call starts again
    /// just ahead of the DMA, with zeros in between).
    pub async fn write(&mut self, samples: &[u32]) -> Result<(), Error> {
        self.side.write(samples).await
    }
}

/// The receive half of a split [`Ssie`].
pub struct Reader<'a, 'd> {
    side: &'a mut Side<'d>,
}

impl Reader<'_, '_> {
    /// Read `samples.len()` words from the receive ring, waiting for the DMA to bring them.
    /// `Err(Overrun)` if the DMA lapped the reader since the last call (the next call starts again
    /// at the DMA's position).
    pub async fn read(&mut self, samples: &mut [u32]) -> Result<(), Error> {
        self.side.read(samples).await
    }
}

/// SSIE0 as an I²S/TDM master, streaming both ways through DMA rings: `tx_ring` is sent round and
/// round (zeros until written), `rx_ring` filled round and round.
pub struct Ssie<'d> {
    tx: Side<'d>,
    rx: Side<'d>,
    sample_rate: Hertz,
    // Dropped after `drop` halts SSIE: the clock (needed until idle), then the pins.
    _clock: AudioClock<'d>,
    _pins: [PeripheralPin<'d>; 4],
    _p: PhantomData<&'d mut [u32]>,
}

impl<'d> Ssie<'d> {
    /// Start SSIE0 as master in `config`'s format at the closest achievable sample rate, its master
    /// clock from GPT322 (GTIOC2A), with both rings running (46.6.1). The rings must be 32-byte
    /// aligned, a multiple of 8 words, and at most 1024 words (one DMA repeat area).
    ///
    /// Panics if the pins come from different pin groups (20.6), the format or rate can't be had,
    /// a ring is unsuitable, or the other core holds SSIE0, GPT322, a pin or a DMA event.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        _peri: Peri<'d, crate::peripherals::SSIE0>,
        gpt: Peri<'d, crate::peripherals::GPT322>,
        bck: Peri<'d, impl BckPin>,
        lrck: Peri<'d, impl LrckPin>,
        txd: Peri<'d, impl TxdPin>,
        rxd: Peri<'d, impl RxdPin>,
        mut tx_dma: Dma<'d>,
        mut rx_dma: Dma<'d>,
        tx_ring: &'d mut [u32],
        rx_ring: &'d mut [u32],
        config: Config,
    ) -> Self {
        let groups = [
            ("BCK", bck.group()),
            ("LRCK", lrck.group()),
            ("TXD", txd.group()),
            ("RXD", rxd.group()),
        ];
        if let Err(GroupMismatch { a, b }) = check_groups(&groups) {
            panic!(
                "embassy-ra: SSIE {} is in pin group _{} but {} in _{}; one SSIE's pins must share a group (User's Manual 20.6)",
                a.0, a.1, b.0, b.1
            );
        }
        for ring in [&*tx_ring, &*rx_ring] {
            assert!(
                ring.as_ptr() as usize % crate::cache::LINE == 0
                    && ring.len() % 8 == 0
                    && (8..=1024).contains(&ring.len()),
                "embassy-ra: an SSIE ring must be 32-byte aligned, a multiple of 8 words, 8 to 1024 words"
            );
        }
        let ssicr_v = ssicr(&config, 0).unwrap_or_else(|e| panic!("embassy-ra: SSIE config: {}", e));
        let plan = clock_plan(pclkd(), config.sample_rate, bits_per_frame(&config))
            .unwrap_or_else(|fs| panic!("embassy-ra: SSIE can't run at {} Hz", fs.0));
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::SSIE0));
        let pins = [
            PeripheralPin::new_with_pull(bck, 0b10010, Drive::Low, false),
            PeripheralPin::new_with_pull(lrck, 0b10010, Drive::Low, false),
            PeripheralPin::new_with_pull(txd, 0b10010, Drive::Low, false),
            PeripheralPin::new_with_pull(rxd, 0b10010, Drive::Low, config.rx_pullup),
        ];
        crate::shared::modify_mstp(crate::shared::MstpReg::C, |v| v & !MSTPC_SSIE0);
        let clock = AudioClock::new(gpt, &plan);

        let r = pac::SSIE0;
        // Software reset (46.8.1): set, clear, and see it clear.
        r.ssifcr().write_value(pac::ssie::regs::Ssifcr(SSIFCR_SSIRST));
        r.ssifcr().write_value(pac::ssie::regs::Ssifcr(0));
        wait("reset", || r.ssifcr().read().0 & SSIFCR_SSIRST == 0);
        // Format, then LRCONT (46.6.1 note 1); one free / filled stage per DMA request.
        r.ssicr()
            .write_value(pac::ssie::regs::Ssicr(ssicr_v | (plan.ckdv as u32) << 4));
        r.ssiofr().write_value(pac::ssie::regs::Ssiofr(ssiofr(&config)));
        r.ssiscr().write_value(pac::ssie::regs::Ssiscr(0));
        // Audio clock in, FIFOs emptied; the DMA requests come on once the rings listen (below).
        r.ssifcr()
            .write_value(pac::ssie::regs::Ssifcr(SSIFCR_AUCKE | SSIFCR_TFRST | SSIFCR_RFRST));
        r.ssifcr().write_value(pac::ssie::regs::Ssifcr(SSIFCR_AUCKE));

        tx_ring.fill(0);
        let (tx, rx) = (
            (tx_ring.as_mut_ptr(), tx_ring.len()),
            (rx_ring.as_mut_ptr(), rx_ring.len()),
        );
        crate::dma::dcache_clean(tx.0 as usize, tx.1 * 4);
        crate::dma::dcache_invalidate_preserving(rx.0 as usize, rx.1 * 4);
        let bus = crate::dma::bus_addr;
        // Safety: the rings are borrowed for 'd, as are the DMA channels; SSIFTDR/SSIFRDR are 32-bit.
        unsafe {
            tx_dma.start_ring::<u32>(
                EVENT_TXI,
                bus(r.ssiftdr().as_ptr() as usize),
                bus(tx.0 as usize),
                tx.1,
                true,
            );
            rx_dma.start_ring::<u32>(
                EVENT_RXI,
                bus(r.ssifrdr().as_ptr() as usize),
                bus(rx.0 as usize),
                rx.1,
                false,
            );
        }
        // The requests on with both channels armed: an empty transmit FIFO requests at once.
        r.ssifcr()
            .write_value(pac::ssie::regs::Ssifcr(SSIFCR_AUCKE | SSIFCR_TIE | SSIFCR_RIE));
        r.ssicr().modify(|v| v.0 |= SSICR_TEN | SSICR_REN);
        Self {
            tx: Side {
                dma: tx_dma,
                ring: tx.0,
                len: tx.1,
                pos: None,
            },
            rx: Side {
                dma: rx_dma,
                ring: rx.0,
                len: rx.1,
                pos: None,
            },
            sample_rate: plan.actual_fs,
            _clock: clock,
            _pins: pins,
            _p: PhantomData,
        }
    }

    /// Write `samples` into the transmit ring (see [`Writer::write`]).
    pub async fn write(&mut self, samples: &[u32]) -> Result<(), Error> {
        self.tx.write(samples).await
    }

    /// Read from the receive ring (see [`Reader::read`]).
    pub async fn read(&mut self, samples: &mut [u32]) -> Result<(), Error> {
        self.rx.read(samples).await
    }

    /// The two directions apart, to stream them from separate tasks (a single task alternating
    /// writes and reads can starve one ring while it waits for room in the other).
    pub fn split(&mut self) -> (Writer<'_, 'd>, Reader<'_, 'd>) {
        (Writer { side: &mut self.tx }, Reader { side: &mut self.rx })
    }

    /// The sample rate (frames per second) the audio clock gives.
    pub fn sample_rate(&self) -> Hertz {
        self.sample_rate
    }

    /// SSISR, for the hardware tests.
    #[cfg(feature = "_test")]
    #[doc(hidden)]
    pub fn __test_ssisr(&self) -> u32 {
        pac::SSIE0.ssisr().read().0
    }
}

/// Take (read and clear) an SSISR error flag (46.6.6).
fn take_flag(flag: u32) -> bool {
    let r = pac::SSIE0;
    if r.ssisr().read().0 & flag == 0 {
        return false;
    }
    r.ssisr().write_value(pac::ssie::regs::Ssisr(!flag));
    true
}

impl Drop for Ssie<'_> {
    /// Halt (46.6.5: TEN = REN = 0, then idle, with the audio clock still running), stop both rings,
    /// empty the FIFOs and stop the audio clock input (46.9.2.1), and module-stop SSIE0.
    fn drop(&mut self) {
        let r = pac::SSIE0;
        r.ssicr().modify(|v| v.0 &= !(SSICR_TEN | SSICR_REN));
        wait("idle", || r.ssisr().read().0 & SSISR_IIRQ != 0);
        self.tx.dma.stop_ring();
        self.rx.dma.stop_ring();
        r.ssifcr()
            .write_value(pac::ssie::regs::Ssifcr(SSIFCR_AUCKE | SSIFCR_TFRST | SSIFCR_RFRST));
        r.ssifcr().write_value(pac::ssie::regs::Ssifcr(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::C, |v| v | MSTPC_SSIE0);
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SSIE0));
    }
}

// GPT32 registers (22.2): GTWP key, GTCR (CST, TPCS = PCLKD/1), GTUDDTYC up-counting, GTIOR.
const GTWP_UNLOCK: u32 = 0xA500;
const GTCR_CST: u32 = 1 << 0;
const GTUDDTYC_UP: u32 = 0b11;
/// GTIOR.GTIOA = 0b01100 (initial low, toggled at cycle end, retained at compare match, Table
/// 22.4), OAE (bit 8).
const GTIOR_TOGGLE_A: u32 = 0b01100 | 1 << 8;
/// MSTPCRE.MSTPE29: GPT2 (11.2).
const MSTPE_GPT2: u32 = 1 << 29;

/// GPT322 toggling GTIOC2A as SSIE's master clock.
pub(crate) struct AudioClock<'d> {
    _p: PhantomData<&'d ()>,
}

impl<'d> AudioClock<'d> {
    /// Start GPT322: saw-wave up-counting over GTPR + 1 PCLKD cycles, GTIOC2A toggled at each cycle
    /// end. No pin is routed: SSIE takes the signal internally.
    pub(crate) fn new(_gpt: Peri<'d, crate::peripherals::GPT322>, plan: &ClockPlan) -> Self {
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::GPT322));
        crate::shared::modify_mstp(crate::shared::MstpReg::E, |v| v & !MSTPE_GPT2);
        let g = pac::GPT322;
        g.gtwp().write_value(pac::gpt32::regs::Gtwp(GTWP_UNLOCK));
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
        g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(GTUDDTYC_UP));
        g.gtpr().write_value(pac::gpt32::regs::Gtpr(plan.gtpr));
        g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
        g.gtior().write_value(pac::gpt32::regs::Gtior(GTIOR_TOGGLE_A));
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_CST));
        Self { _p: PhantomData }
    }
}

impl Drop for AudioClock<'_> {
    fn drop(&mut self) {
        let g = pac::GPT322;
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
        g.gtior().write_value(pac::gpt32::regs::Gtior(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::E, |v| v | MSTPE_GPT2);
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::GPT322));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PCLKD: Hertz = Hertz(250_000_000);

    /// The rate a plan gives, from first principles.
    fn rate(p: &ClockPlan, bits: u32) -> u64 {
        PCLKD.0 as u64 / (2 * (p.gtpr as u64 + 1) * CKDV_DIV[p.ckdv as usize] as u64 * bits as u64)
    }

    fn err_ppm(actual: u32, want: u32) -> u64 {
        (actual as i64 - want as i64).unsigned_abs() * 1_000_000 / want as u64
    }

    #[test]
    fn audio_clock_48k() {
        let p = clock_plan(PCLKD, Hertz(48_000), 64).unwrap();
        assert!(err_ppm(p.actual_fs.0, 48_000) < 10_000, "{:?}", p);
        assert_eq!(p.actual_fs.0 as u64, rate(&p, 64));
    }

    #[test]
    fn audio_clock_44k1() {
        let p = clock_plan(PCLKD, Hertz(44_100), 64).unwrap();
        assert!(err_ppm(p.actual_fs.0, 44_100) < 10_000, "{:?}", p);
        assert_eq!(p.actual_fs.0 as u64, rate(&p, 64));
    }

    #[test]
    fn audio_clock_tdm8() {
        let p = clock_plan(PCLKD, Hertz(48_000), 256).unwrap();
        assert!(err_ppm(p.actual_fs.0, 48_000) < 20_000, "{:?}", p);
    }

    #[test]
    fn audio_clock_closest() {
        for fs in [8_000u32, 16_000, 32_000, 96_000] {
            let p = clock_plan(PCLKD, Hertz(fs), 64).unwrap();
            let best = err_ppm(p.actual_fs.0, fs);
            for (code, &div) in CKDV_DIV.iter().enumerate() {
                for n in 1..20_000u64 {
                    let bck = PCLKD.0 as u64 / (2 * n * div as u64);
                    if bck > MAX_BCK || div == 0 {
                        continue;
                    }
                    let a = (bck / 64) as u32;
                    assert!(
                        err_ppm(a, fs) >= best,
                        "{fs}: CKDV {code} n {n} gives {a}, plan {:?}",
                        p
                    );
                }
            }
        }
    }

    // SSICR fields (46.2.1).
    const MST: u32 = 1 << 14;
    const CKS: u32 = 1 << 30;
    fn swl(v: u32) -> u32 {
        v << 16
    }
    fn dwl(v: u32) -> u32 {
        v << 19
    }

    #[test]
    fn ssicr_i2s_32() {
        // Standard I²S (46.3.1): data one BCK after the LRCK edge (DEL = 0), LRCK falling edge starts
        // the frame (LRCKP = 0), data changes on the falling BCK edge (BCKP = 0).
        let v = ssicr(&Config::default(), 2).unwrap();
        assert_eq!(v, MST | CKS | swl(0b011) | dwl(0b110) | 2 << 4);
    }

    #[test]
    fn ssicr_i2s_16() {
        let mut c = Config::default();
        c.data_bits = DataBits::B16;
        assert_eq!(ssicr(&c, 0).unwrap(), MST | CKS | swl(0b001) | dwl(0b001));
    }

    #[test]
    fn ssicr_tdm8() {
        let mut c = Config::default();
        c.format = Format::Tdm { channels: 8 };
        assert_eq!(
            ssicr(&c, 1).unwrap(),
            MST | CKS | swl(0b011) | dwl(0b110) | 1 << 4 | 0b11 << 22
        );
        assert_eq!(bits_per_frame(&c), 256);
        assert_eq!(ssiofr(&c) & 0b11, 0b01);
        assert_eq!(ssiofr(&Config::default()) & 0b11, 0b00);
    }

    #[test]
    fn config_rejects() {
        let mut c = Config::default();
        for ch in [3u8, 5, 7, 2] {
            c.format = Format::Tdm { channels: ch };
            assert!(ssicr(&c, 0).is_err(), "{ch} channels");
        }
        c.format = Format::Tdm { channels: 8 };
        c.data_bits = DataBits::B24;
        assert!(ssicr(&c, 0).is_ok());
    }

    #[test]
    fn bits_per_frame_sizes() {
        let mut c = Config::default();
        c.data_bits = DataBits::B16;
        assert_eq!(bits_per_frame(&c), 32);
        c.data_bits = DataBits::B24;
        assert_eq!(bits_per_frame(&c), 64);
        c.data_bits = DataBits::B32;
        c.format = Format::Tdm { channels: 4 };
        assert_eq!(bits_per_frame(&c), 128);
    }

    #[test]
    fn audio_clock_unreachable() {
        // A 64 MHz bit clock: above the 12.5 MHz limit (Table 62.x SSIE timing, tO ≥ 80 ns).
        assert_eq!(clock_plan(PCLKD, Hertz(1_000_000), 64), Err(Hertz(1_000_000)));
    }
}
