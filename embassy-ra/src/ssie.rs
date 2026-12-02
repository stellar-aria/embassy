//! Serial Sound Interface Enhanced, SSIE (User's Manual section 46): SSIE0 as an I²S/TDM master.
//!
//! The master clock (AUDIO_MCK) is GPT channel 2's output, GTIOC2A, which SSIE takes internally
//! (SSICR.CKS = 1, Fig 46.4): GPT322 toggles it at PCLKD / (2 × (GTPR + 1)), and SSICR.CKDV divides
//! it down to the bit clock. With no audio oscillator the sample rate is the closest this gives,
//! and [`Ssie::sample_rate`] reports it.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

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
/// The fastest master clock: GTIOC2A / AUDIO_CLK cycle ≥ 20 ns (Table 62.74).
pub(crate) const MAX_MCK: u64 = 50_000_000;
/// The slowest sample rate taken: frames up to 125 µs keep the halt and restart waits short.
pub const MIN_SAMPLE_RATE: Hertz = Hertz(8_000);

/// A master-clock plan: GPT322's GTPR, SSICR.CKDV, and the sample rate they give.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ClockPlan {
    pub gtpr: u32,
    pub ckdv: u8,
    pub actual_fs: Hertz,
}

/// The plan whose sample rate is closest to `fs` for frames of `bits_per_frame` bits, with the
/// master clock at most 50 MHz and the bit clock at most 12.5 MHz: MCK = PCLKD / (2 × (GTPR + 1)),
/// BCK = MCK / CKDV, fs = BCK / bits_per_frame. Ties go to the smaller GTPR (the faster master
/// clock). `Err(fs)` if no setting comes within 5 %.
pub(crate) fn clock_plan(pclkd: Hertz, fs: Hertz, bits_per_frame: u32) -> Result<ClockPlan, Hertz> {
    let p = pclkd.0 as u64;
    let want = fs.0 as u64;
    let mut best: Option<(u64, ClockPlan)> = None;
    for (code, &div) in CKDV_DIV.iter().enumerate() {
        let per_n = 2 * div as u64 * bits_per_frame as u64;
        // n = GTPR + 1 near p / (per_n × fs).
        let ideal = p / (per_n * want.max(1));
        for n in ideal.saturating_sub(1).max(1)..=ideal + 2 {
            if n - 1 > u32::MAX as u64 || p / (2 * n) > MAX_MCK || p / (2 * n * div as u64) > MAX_BCK {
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
///
/// Samples are [`Sample`] words: 16-bit data in `u16` (the FIFO takes halfword accesses for it,
/// Table 46.10); 24-bit data in bits 23:0 of a `u32` (right-justified, SSICR.PDTA = 1, Figs
/// 46.8/46.9: bits 31:24 are not sent; the manual doesn't say what they hold on receive, so mask
/// them);
/// 32-bit data in a whole `u32`.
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

use pac::ssie::regs::{Ssicr, Ssifcr, Ssiofr};

/// SSICR for `c` with bit-clock divider code `ckdv`: master mode on GTIOC2A, data one bit clock
/// after the LRCK/FS edge (DEL = 0) changing on falling BCK edges (BCKP = 0); LRCKP per Table 46.5
/// (I²S: 0, LRCK starts high and its falling edge starts the frame; TDM: 1, FS starts low and its
/// rising edge starts the frame); SWL/DWL from the data bits (16/16, 32/24, 32/32), 24-bit data
/// right-justified in the FIFO word (PDTA = 1); FRM from the channel count (00 for I²S, 01/10/11
/// for 4/6/8 TDM channels, Fig 46.13). TEN/REN are left 0.
pub(crate) fn ssicr(c: &Config, ckdv: u8) -> Result<Ssicr, &'static str> {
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
    let mut v = Ssicr(0);
    v.set_mst(true);
    v.set_cks(true);
    v.set_pdta(c.data_bits == DataBits::B24);
    v.set_lrckp(matches!(c.format, Format::Tdm { .. }));
    v.set_ckdv(ckdv);
    v.set_swl(swl);
    v.set_dwl(dwl);
    v.set_frm(frm);
    Ok(v)
}

/// SSIOFR (46.2.7): OMOD 00 for I²S, 01 for TDM; LRCK/FS keeps running while idle (LRCONT, 46.9.2).
pub(crate) fn ssiofr(c: &Config) -> Ssiofr {
    let mut v = Ssiofr(0);
    v.set_omod(match c.format {
        Format::I2s => 0b00,
        Format::Tdm { .. } => 0b01,
    });
    v.set_lrcont(true);
    v
}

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

/// SSIFCR (46.2.3): the audio clock in (AUCKE), with the DMA requests (TIE, RIE) or not.
fn ssifcr(requests: bool) -> Ssifcr {
    let mut v = Ssifcr(0);
    v.set_aucke(true);
    v.set_tie(requests);
    v.set_rie(requests);
    v
}

/// SSICR.TEN / REN together: start or halt both directions.
fn set_running(r: pac::ssie::Ssie, on: bool) {
    r.ssicr().modify(|w| {
        w.set_ten(on);
        w.set_ren(on);
    });
}
/// SSI0_SSITXI, SSI0_SSIRXI (Table 14.5).
const EVENT_TXI: Event = Event(0x0B3);
const EVENT_RXI: Event = Event(0x0B4);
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
    /// The transmit stream had a gap: the DMA reached samples that weren't written in time (from
    /// then until the next write it sends silence: the ring is zeroed when this is found), or SSIE
    /// was restarted after a hardware FIFO error. The samples of the failing call are not sent;
    /// the next write starts a few samples ahead of the DMA, on a frame boundary.
    Underrun,
    /// The receive stream had a gap: the DMA overwrote samples before they were read, or SSIE was
    /// restarted after a hardware FIFO error. The next read starts at the DMA's position, on a
    /// frame boundary.
    Overrun,
}

/// A sample word: `u16` for 16-bit data, `u32` for 24- and 32-bit data (see [`DataBits`]).
pub trait Sample: crate::dma::Word + Default + Send {}
impl Sample for u16 {}
impl Sample for u32 {}

/// The FIFO access size for the data word length (Table 46.10).
pub(crate) fn check_sample_word(size: usize, bits: DataBits) -> Result<(), &'static str> {
    match (bits, size) {
        (DataBits::B16, 2) | (DataBits::B24 | DataBits::B32, 4) => Ok(()),
        (DataBits::B16, _) => Err("16-bit data takes u16 samples and rings (FIFO halfword access, Table 46.10)"),
        _ => Err("24- and 32-bit data take u32 samples and rings (FIFO word access, Table 46.10)"),
    }
}

/// A ring of `len` units of `size` bytes at `addr`, for a stream of `units_per_ms`: a power of
/// two from 64 to 2048 units (the DMA counts halves of up to 1024), aligned to its size (the DMA
/// wraps it by address bits, Table 17.2), and at least 1 ms long (a half-ring interrupt must be
/// served before the next half ends).
pub(crate) fn check_ring(addr: usize, len: usize, size: usize, units_per_ms: u64) -> Result<(), &'static str> {
    if !len.is_power_of_two() || !(64..=2048).contains(&len) {
        return Err("an SSIE ring is a power of two from 64 to 2048 samples");
    }
    if addr % (len * size) != 0 {
        return Err("an SSIE ring must be aligned to its size in bytes");
    }
    if (len as u64) < units_per_ms {
        return Err("an SSIE ring must hold at least 1 ms of samples");
    }
    Ok(())
}

/// Samples between a resynchronised writer and the transmit DMA (zeros), so the first write of a
/// stream lands ahead of where the DMA reads.
const TX_LEAD: u64 = 16;

/// Where a writer resynchronises: at least `TX_LEAD` past the DMA's `count`, on a frame boundary
/// (a whole number of `frame`s past `phase`, the count whose sample went out in channel 0).
pub(crate) fn tx_resync(count: u64, frame: u64, phase: u64) -> u64 {
    phase + (count + TX_LEAD - phase).div_ceil(frame) * frame
}

/// Where a reader resynchronises: the frame boundary at or before the DMA's `count`.
pub(crate) fn rx_resync(count: u64, frame: u64, phase: u64) -> u64 {
    phase + (count - phase) / frame * frame
}

/// Room in a transmit ring of `len` with `written` samples written and `count` sent; `None` if
/// the DMA has sent past what was written.
pub(crate) fn tx_free(written: u64, count: u64, len: usize) -> Option<usize> {
    len.checked_sub(written.checked_sub(count)? as usize)
}

/// Whether the ring has crossed a half boundary since `start`.
pub(crate) fn block_passed(start: u64, now: u64, half: u64) -> bool {
    now / half != start / half
}

/// The stream's restarts (one SSIE0, so one set): each restart bumps `EPOCH` after storing both
/// rings' snapshots, taken with the DMA quiet, from which each side finds its new slot phase.
static EPOCH: AtomicU32 = AtomicU32::new(0);
static SNAP: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
/// The TX and RX DMA channels.
static CHANNELS: [AtomicU8; 2] = [const { AtomicU8::new(0) }; 2];

/// A hardware fault: a FIFO error flag, or a ring's DMA channel stopped by a transfer error.
fn hw_fault() -> bool {
    // SSISR (46.2.2): the FIFO error flags (cleared by writing 0).
    let s = pac::SSIE0.ssisr().read();
    s.roirq()
        || s.ruirq()
        || s.toirq()
        || s.tuirq()
        || !crate::dma::channel_running(CHANNELS[0].load(Ordering::Relaxed))
        || !crate::dma::channel_running(CHANNELS[1].load(Ordering::Relaxed))
}

/// Restart SSIE after a hardware fault (46.6.6): halt (Fig 46.56: TEN = REN = 0 until idle, the
/// audio clock running, requests off), clear the flags and re-arm a stopped DMA channel (Fig
/// 46.57), empty the FIFOs and resume as at the start. The DMA keeps its place in the rings; the
/// sample each one moves next goes out in (or comes from) channel 0, so both sides take a new
/// phase from the snapshots. Done with interrupts off (a frame or two), once per fault.
fn restart() {
    cortex_m::interrupt::free(|_| {
        if !hw_fault() {
            return;
        }
        let r = pac::SSIE0;
        let (tx, rx) = (CHANNELS[0].load(Ordering::Relaxed), CHANNELS[1].load(Ordering::Relaxed));
        set_running(r, false);
        wait("idle", || r.ssisr().read().iirq());
        r.ssifcr().write_value(ssifcr(false));
        // Every error flag written 0 (cleared); IIRQ is read-only.
        r.ssisr().write(|_| {});
        crate::dma::ring_rearm(tx, EVENT_TXI);
        crate::dma::ring_rearm(rx, EVENT_RXI);
        crate::dma::ring_quiesce(tx);
        crate::dma::ring_quiesce(rx);
        let (st, sr) = (
            crate::dma::ring_snapshot(tx, true),
            crate::dma::ring_snapshot(rx, false),
        );
        for (i, v) in [st.halves, st.addr, sr.halves, sr.addr].into_iter().enumerate() {
            SNAP[i].store(v, Ordering::Relaxed);
        }
        reset_fifos();
        r.ssifcr().write_value(ssifcr(true));
        set_running(r, true);
        wait("start", || !r.ssisr().read().iirq());
        EPOCH.fetch_add(1, Ordering::Release);
    })
}

/// Empty both FIFOs (46.8.1 (2), (3)): reset, release, and see the reset bits read 0.
fn reset_fifos() {
    let r = pac::SSIE0;
    let mut v = ssifcr(false);
    v.set_tfrst(true);
    v.set_rfrst(true);
    r.ssifcr().write_value(v);
    r.ssifcr().write_value(ssifcr(false));
    wait("FIFO reset", || {
        let f = r.ssifcr().read();
        !f.tfrst() && !f.rfrst()
    });
}

/// One direction of the stream: its DMA channel and ring, the samples written to (TX) or read
/// from (RX) the ring since the stream started (`None` until the first call or after an error),
/// and the restart it last saw with the count whose sample is channel 0 (`phase`).
struct Side<'d, W> {
    dma: Dma<'d>,
    ring: *mut W,
    len: usize,
    frame: u64,
    tx: bool,
    pos: Option<u64>,
    epoch: u32,
    phase: u64,
}

// Safety: the ring pointer is the `&'d mut [W]` the Ssie borrowed, used only through this side.
unsafe impl<W: Send> Send for Side<'_, W> {}

impl<W: Sample> Side<'_, W> {
    fn error(&self) -> Error {
        if self.tx { Error::Underrun } else { Error::Overrun }
    }

    /// Restart on a hardware fault; then (or after a restart from the other side) take the new
    /// phase, and report the gap if a stream was running.
    fn check(&mut self) -> Result<(), Error> {
        if hw_fault() {
            restart();
        }
        let e = EPOCH.load(Ordering::Acquire);
        if e != self.epoch {
            self.epoch = e;
            let i = if self.tx { 0 } else { 2 };
            let snap = crate::dma::RingSnap {
                halves: SNAP[i].load(Ordering::Relaxed),
                addr: SNAP[i + 1].load(Ordering::Relaxed),
            };
            self.phase = self.dma.count_at(snap);
            if self.pos.take().is_some() {
                return Err(self.error());
            }
        }
        Ok(())
    }

    /// The ring's index spans for `n` samples from count `at`: (start, first, rest).
    fn spans(&self, at: u64, n: usize) -> (usize, usize, usize) {
        let start = (at % self.len as u64) as usize;
        let first = n.min(self.len - start);
        (start, first, n - first)
    }

    fn assert_frames(&self, n: usize) {
        assert!(
            n as u64 % self.frame == 0,
            "embassy-ra: SSIE reads and writes whole frames ({} samples)",
            self.frame
        );
    }

    /// Copy `src` into the ring from count `at` and clean it to SRAM.
    fn put(&self, at: u64, src: &[W]) {
        let (start, first, rest) = self.spans(at, src.len());
        // Safety: inside the ring, in the part the DMA has sent already.
        unsafe {
            core::ptr::copy_nonoverlapping(src.as_ptr(), self.ring.add(start), first);
            core::ptr::copy_nonoverlapping(src.as_ptr().add(first), self.ring, rest);
        }
        self.clean(start, first);
        self.clean(0, rest);
    }

    /// Zero `n` samples of the ring from count `at` and clean them to SRAM.
    fn zero(&self, at: u64, n: usize) {
        let (start, first, rest) = self.spans(at, n);
        // Safety: inside the ring.
        unsafe {
            core::ptr::write_bytes(self.ring.add(start), 0, first);
            core::ptr::write_bytes(self.ring, 0, rest);
        }
        self.clean(start, first);
        self.clean(0, rest);
    }

    fn clean(&self, index: usize, n: usize) {
        crate::dma::dcache_clean(self.ring.wrapping_add(index) as usize, n * size_of::<W>());
    }

    /// The transmit stream had a gap: silence from here (the whole ring zeroed), resync next.
    fn underrun(&mut self) -> Result<(), Error> {
        self.pos = None;
        self.zero(0, self.len);
        Err(Error::Underrun)
    }

    async fn write(&mut self, samples: &[W]) -> Result<(), Error> {
        self.assert_frames(samples.len());
        let mut done = 0;
        while done < samples.len() {
            self.check()?;
            let count = self.dma.ring_count();
            let written = match self.pos {
                Some(w) => w,
                None => {
                    let p = tx_resync(count, self.frame, self.phase);
                    self.zero(count, (p - count) as usize);
                    self.pos = Some(p);
                    p
                }
            };
            let Some(free) = tx_free(written, count, self.len) else {
                return self.underrun();
            };
            if free == 0 {
                self.wait_half(count).await;
                continue;
            }
            let n = free.min(samples.len() - done);
            self.put(written, &samples[done..done + n]);
            // Sent before it was in SRAM? Then a stale sample went out in its place.
            if self.dma.ring_count() > written {
                return self.underrun();
            }
            self.pos = Some(written + n as u64);
            done += n;
        }
        Ok(())
    }

    async fn read(&mut self, samples: &mut [W]) -> Result<(), Error> {
        self.assert_frames(samples.len());
        let mut done = 0;
        while done < samples.len() {
            self.check()?;
            let count = self.dma.ring_count();
            let read = *self.pos.get_or_insert_with(|| rx_resync(count, self.frame, self.phase));
            let Ok(avail) = crate::dma::ring_distance(count, read, self.len) else {
                self.pos = None;
                return Err(Error::Overrun);
            };
            if avail == 0 {
                self.wait_half(count).await;
                continue;
            }
            let n = avail.min(samples.len() - done);
            let (start, first, rest) = self.spans(read, n);
            // The DMA wrote these to SRAM: drop cached copies (the CPU never writes this ring, and
            // it's aligned to whole lines).
            crate::dma::dcache_invalidate_dma_lines(self.ring.wrapping_add(start) as usize, first * size_of::<W>());
            crate::dma::dcache_invalidate_dma_lines(self.ring as usize, rest * size_of::<W>());
            let dst = &mut samples[done..done + n];
            // Safety: inside the ring, in the part the DMA has written.
            unsafe {
                core::ptr::copy_nonoverlapping(self.ring.add(start), dst.as_mut_ptr(), first);
                core::ptr::copy_nonoverlapping(self.ring, dst.as_mut_ptr().add(first), rest);
            }
            // Lapped while copying: the oldest samples may have been overwritten.
            if crate::dma::ring_distance(self.dma.ring_count(), read, self.len).is_err() {
                self.pos = None;
                return Err(Error::Overrun);
            }
            self.pos = Some(read + n as u64);
            done += n;
        }
        Ok(())
    }

    /// Wait until the ring crosses a half boundary after `start` (the count the caller decided
    /// on), or a hardware fault shows.
    async fn wait_half(&self, start: u64) {
        let half = self.len as u64 / 2;
        core::future::poll_fn(|cx| {
            self.dma.ring_waker(cx);
            if block_passed(start, self.dma.ring_count(), half) || hw_fault() {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await
    }
}

/// The transmit half of a split [`Ssie`].
pub struct Writer<'a, 'd, W: Sample = u32> {
    side: &'a mut Side<'d, W>,
}

impl<W: Sample> Writer<'_, '_, W> {
    /// See [`Ssie::write`].
    pub async fn write(&mut self, samples: &[W]) -> Result<(), Error> {
        self.side.write(samples).await
    }
}

/// The receive half of a split [`Ssie`].
pub struct Reader<'a, 'd, W: Sample = u32> {
    side: &'a mut Side<'d, W>,
}

impl<W: Sample> Reader<'_, '_, W> {
    /// See [`Ssie::read`].
    pub async fn read(&mut self, samples: &mut [W]) -> Result<(), Error> {
        self.side.read(samples).await
    }
}

/// SSIE0 as an I²S/TDM master, streaming both ways through DMA rings: `tx_ring` is sent round and
/// round (zeros until written), `rx_ring` filled round and round. The DMA interrupts at each half
/// ring, so a writer finds room (and a reader data) half a ring at a time, with the other half
/// still buffered: a task may stall for up to half a ring without a gap.
pub struct Ssie<'d, W: Sample = u32> {
    tx: Side<'d, W>,
    rx: Side<'d, W>,
    sample_rate: Hertz,
    // Dropped after `drop` halts SSIE: the clock (needed until idle), then the pins.
    _clock: AudioClock<'d>,
    _pins: [PeripheralPin<'d>; 4],
    _p: PhantomData<&'d mut [W]>,
}

impl<'d, W: Sample> Ssie<'d, W> {
    /// Start SSIE0 as master in `config`'s format at the closest achievable sample rate, its master
    /// clock from GPT322 (GTIOC2A), with both rings running (46.6.1).
    ///
    /// The rings are [`Sample`] words of the data size (`u16` for 16-bit data, `u32` otherwise), a
    /// power of two from 64 to 2048 samples, aligned to their size in bytes (a 512-sample `u32`
    /// ring on a 2 KiB boundary), and at least 1 ms long at the sample rate.
    ///
    /// Panics if the pins come from different pin groups (20.6), the format or rate can't be had
    /// (below [`MIN_SAMPLE_RATE`], or no clock setting within 5 %), a ring or the sample word is
    /// unsuitable, or the other core holds SSIE0, GPT322, a pin or a DMA event.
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
        tx_ring: &'d mut [W],
        rx_ring: &'d mut [W],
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
        let ssicr_v = ssicr(&config, 0).unwrap_or_else(|e| panic!("embassy-ra: SSIE config: {}", e));
        check_sample_word(size_of::<W>(), config.data_bits).unwrap_or_else(|e| panic!("embassy-ra: SSIE: {}", e));
        assert!(
            config.sample_rate.0 >= MIN_SAMPLE_RATE.0,
            "embassy-ra: SSIE sample rates start at {} Hz",
            MIN_SAMPLE_RATE.0
        );
        let plan = clock_plan(pclkd(), config.sample_rate, bits_per_frame(&config))
            .unwrap_or_else(|fs| panic!("embassy-ra: SSIE can't run at {} Hz", fs.0));
        let frame = channels(&config) as u64;
        let per_ms = (frame * plan.actual_fs.0 as u64).div_ceil(1000);
        for ring in [&*tx_ring, &*rx_ring] {
            check_ring(ring.as_ptr() as usize, ring.len(), size_of::<W>(), per_ms)
                .unwrap_or_else(|e| panic!("embassy-ra: {}", e));
        }
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::SSIE0));
        let (bck_psel, lrck_psel, txd_psel, rxd_psel) = (bck.psel(), lrck.psel(), txd.psel(), rxd.psel());
        // The outputs at high drive, which the AC timing assumes (Table 62.74 note 1).
        let pins = [
            PeripheralPin::new_with_pull(bck, bck_psel, Drive::High, false),
            PeripheralPin::new_with_pull(lrck, lrck_psel, Drive::High, false),
            PeripheralPin::new_with_pull(txd, txd_psel, Drive::High, false),
            PeripheralPin::new_with_pull(rxd, rxd_psel, Drive::Low, config.rx_pullup),
        ];
        crate::shared::set_module_stop(crate::shared::Module::Ssie0, false);
        let clock = AudioClock::new(gpt, &plan);

        let r = pac::SSIE0;
        // Software reset (Fig 46.62): set, then write 0 to release (it doesn't clear by itself)
        // and see it read 0 before going on.
        r.ssifcr().write(|w| w.set_ssirst(true));
        r.ssifcr().write(|_| {});
        wait("reset", || !r.ssifcr().read().ssirst());
        // Format, then LRCONT (46.6.1 note 1); one free / filled stage per DMA request.
        let mut cr = ssicr_v;
        cr.set_ckdv(plan.ckdv);
        r.ssicr().write_value(cr);
        r.ssiofr().write_value(ssiofr(&config));
        r.ssiscr().write(|_| {});
        // Audio clock in, FIFOs emptied; the DMA requests come on once the rings listen (below).
        r.ssifcr().write_value(ssifcr(false));
        reset_fifos();

        tx_ring.fill(W::default());
        let (tx, rx) = (
            (tx_ring.as_mut_ptr(), tx_ring.len()),
            (rx_ring.as_mut_ptr(), rx_ring.len()),
        );
        crate::dma::dcache_clean(tx.0 as usize, tx.1 * size_of::<W>());
        crate::dma::dcache_invalidate_preserving(rx.0 as usize, rx.1 * size_of::<W>());
        let bus = crate::dma::bus_addr;
        // Safety: the rings are borrowed for 'd, as are the DMA channels; the FIFO registers take
        // accesses of the sample word's size (Table 46.10).
        unsafe {
            tx_dma.start_ring::<W>(
                EVENT_TXI,
                bus(r.ssiftdr().as_ptr() as usize),
                bus(tx.0 as usize),
                tx.1,
                true,
            );
            rx_dma.start_ring::<W>(
                EVENT_RXI,
                bus(r.ssifrdr().as_ptr() as usize),
                bus(rx.0 as usize),
                rx.1,
                false,
            );
        }
        CHANNELS[0].store(tx_dma.channel(), Ordering::Relaxed);
        CHANNELS[1].store(rx_dma.channel(), Ordering::Relaxed);
        crate::dma::ring_pair(tx_dma.channel(), rx_dma.channel());
        // The requests on with both channels armed: an empty transmit FIFO requests at once.
        r.ssifcr().write_value(ssifcr(true));
        set_running(r, true);
        // Communicating (46.9.4.1): IIRQ goes to 0 once the first frame starts.
        wait("start", || !r.ssisr().read().iirq());
        let epoch = EPOCH.load(Ordering::Acquire);
        let side = |dma, (ring, len), tx| Side {
            dma,
            ring,
            len,
            frame,
            tx,
            pos: None,
            epoch,
            phase: 0,
        };
        Self {
            tx: side(tx_dma, tx, true),
            rx: side(rx_dma, rx, false),
            sample_rate: plan.actual_fs,
            _clock: clock,
            _pins: pins,
            _p: PhantomData,
        }
    }

    /// Write `samples` (one per channel slot, frame after frame: a whole number of frames) into the
    /// transmit ring, waiting for room as the DMA sends it. The first write starts a stream on a
    /// frame boundary (its first sample goes out in channel 0). `Err(Underrun)` if the stream had
    /// a gap since the last call (see [`Error::Underrun`]); the samples are then not written.
    ///
    /// Panics if `samples` isn't a whole number of frames.
    pub async fn write(&mut self, samples: &[W]) -> Result<(), Error> {
        self.tx.write(samples).await
    }

    /// Read `samples.len()` samples (a whole number of frames, the first from channel 0 when a
    /// stream starts) from the receive ring, waiting for the DMA to bring them. `Err(Overrun)` if
    /// the stream had a gap since the last call (see [`Error::Overrun`]).
    ///
    /// Panics if `samples` isn't a whole number of frames.
    pub async fn read(&mut self, samples: &mut [W]) -> Result<(), Error> {
        self.rx.read(samples).await
    }

    /// The two directions apart, to stream them from separate tasks (a single task alternating
    /// writes and reads can starve one ring while it waits for room in the other).
    pub fn split(&mut self) -> (Writer<'_, 'd, W>, Reader<'_, 'd, W>) {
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
        pac::SSIE0.ssisr().read().0 // raw-reg: the whole register, for the tests
    }
}

impl<W: Sample> Drop for Ssie<'_, W> {
    /// Halt (46.6.5: TEN = REN = 0, then idle, with the audio clock still running), stop both rings,
    /// empty the FIFOs and stop the audio clock input (46.9.2.1), drop any cached RX ring lines the
    /// CPU fetched meanwhile, and module-stop SSIE0.
    fn drop(&mut self) {
        let r = pac::SSIE0;
        set_running(r, false);
        wait("idle", || r.ssisr().read().iirq());
        r.ssifcr().write_value(ssifcr(false));
        self.tx.dma.stop_ring();
        self.rx.dma.stop_ring();
        reset_fifos();
        r.ssifcr().write(|_| {});
        crate::dma::dcache_invalidate_after(self.rx.ring as usize, self.rx.len * size_of::<W>());
        crate::shared::set_module_stop(crate::shared::Module::Ssie0, true);
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SSIE0));
    }
}

/// GPT322 toggling GTIOC2A as SSIE's master clock.
pub(crate) struct AudioClock<'d> {
    _p: PhantomData<&'d ()>,
}

impl<'d> AudioClock<'d> {
    /// Start GPT322: saw-wave up-counting over GTPR + 1 PCLKD cycles, GTIOC2A toggled at each cycle
    /// end. No pin is routed: SSIE takes the signal internally.
    pub(crate) fn new(_gpt: Peri<'d, crate::peripherals::GPT322>, plan: &ClockPlan) -> Self {
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::GPT322));
        crate::shared::set_module_stop(crate::shared::Module::Gpt322, false);
        let g = pac::GPT322;
        // GPT32 (22.2): GTWP key with WP = 0; GTCR TPCS = PCLKD/1, stopped; up-counting
        // (GTUDDTYC UD, UDF); GTIOR GTIOA = 0b01100 (initial low, toggled at cycle end, retained at
        // compare match, Table 22.4) with the output on (OAE); then CST.
        g.gtwp().write(|w| w.set_prkey(0xA5));
        g.gtcr().write(|_| {});
        g.gtuddtyc().write(|w| {
            w.set_ud(true);
            w.set_udf(true);
        });
        g.gtpr().write(|w| w.set_gtpr(plan.gtpr));
        g.gtcnt().write(|w| w.set_gtcnt(0));
        g.gtior().write(|w| {
            w.set_gtioa(0b01100);
            w.set_oae(true);
        });
        g.gtcr().write(|w| w.set_cst(true));
        Self { _p: PhantomData }
    }
}

impl Drop for AudioClock<'_> {
    fn drop(&mut self) {
        let g = pac::GPT322;
        g.gtcr().write(|_| {});
        g.gtior().write(|_| {});
        crate::shared::set_module_stop(crate::shared::Module::Gpt322, true);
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

    /// SSICR and SSIOFR equal what the bit-constant code before the PAC conversion built (SSICR:
    /// MST 14, CKS 30, PDTA 9, LRCKP 12, CKDV 7:4, SWL 18:16, DWL 21:19, FRM 23:22; SSIOFR: OMOD
    /// 1:0, LRCONT 8), for every data width, format and divider code.
    #[test]
    fn ssicr_values() {
        for bits in [DataBits::B16, DataBits::B24, DataBits::B32] {
            for (format, frm, lrckp, omod) in [
                (Format::I2s, 0u32, 0u32, 0u32),
                (Format::Tdm { channels: 4 }, 0b01, 1 << 12, 0b01),
                (Format::Tdm { channels: 6 }, 0b10, 1 << 12, 0b01),
                (Format::Tdm { channels: 8 }, 0b11, 1 << 12, 0b01),
            ] {
                let mut c = Config::default();
                c.data_bits = bits;
                c.format = format;
                let (swl, dwl, pdta) = match bits {
                    DataBits::B16 => (0b001, 0b001, 0),
                    DataBits::B24 => (0b011, 0b101, 1 << 9),
                    DataBits::B32 => (0b011, 0b110, 0),
                };
                for ckdv in 0..16u8 {
                    let old = 1 << 14 | 1 << 30 | pdta | lrckp | (ckdv as u32) << 4 | swl << 16 | dwl << 19 | frm << 22;
                    assert_eq!(ssicr(&c, ckdv).unwrap().0, old);
                }
                assert_eq!(ssiofr(&c).0, omod | 1 << 8);
            }
        }
    }

    // SSICR fields (46.2.1).
    const MST: u32 = 1 << 14; // raw-reg: a test value
    const CKS: u32 = 1 << 30; // raw-reg: a test value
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
        let v = ssicr(&Config::default(), 2).unwrap().0;
        assert_eq!(v, MST | CKS | swl(0b011) | dwl(0b110) | 2 << 4);
    }

    #[test]
    fn ssicr_i2s_16() {
        let mut c = Config::default();
        c.data_bits = DataBits::B16;
        assert_eq!(ssicr(&c, 0).unwrap().0, MST | CKS | swl(0b001) | dwl(0b001));
    }

    #[test]
    fn ssicr_tdm8() {
        let mut c = Config::default();
        c.format = Format::Tdm { channels: 8 };
        // TDM frame sync starts low and its rising edge starts the frame: LRCKP = 1 (Table 46.5).
        assert_eq!(
            ssicr(&c, 1).unwrap().0,
            MST | CKS | 1 << 12 | swl(0b011) | dwl(0b110) | 1 << 4 | 0b11 << 22
        );
        assert_eq!(bits_per_frame(&c), 256);
        assert_eq!(ssiofr(&c).0 & 0b11, 0b01);
        assert_eq!(ssiofr(&Config::default()).0 & 0b11, 0b00);
    }

    #[test]
    fn ssicr_i2s_24_right_justified() {
        // 24-bit samples sit in bits 23:0 of the FIFO word: PDTA = 1 (46.2.1, Figs 46.8/46.9).
        let mut c = Config::default();
        c.data_bits = DataBits::B24;
        assert_eq!(ssicr(&c, 0).unwrap().0, MST | CKS | 1 << 9 | swl(0b011) | dwl(0b101));
    }

    #[test]
    fn audio_clock_mck_limit() {
        // GTIOC2A (AUDIO_MCK) cycle ≥ 20 ns (Table 62.74): toggled at PCLKD / (2 × (GTPR + 1)), so
        // GTPR ≥ 2 at 250 MHz. 30 517 Hz at 64 bits/frame is 125 MHz / 64 exactly (GTPR 0, /64).
        for fs in [30_517u32, 40_690, 61_035, 48_000, 8_000, 96_000] {
            for bits in [32u32, 64, 128, 256] {
                if let Ok(p) = clock_plan(PCLKD, Hertz(fs), bits) {
                    let mck = PCLKD.0 as u64 / (2 * (p.gtpr as u64 + 1));
                    assert!(mck <= 50_000_000, "{fs} Hz, {bits} bits: {p:?} gives AUDIO_MCK {mck}");
                }
            }
        }
    }

    #[test]
    fn sample_words() {
        // FIFO access size follows the data word length (Table 46.10).
        assert!(check_sample_word(2, DataBits::B16).is_ok());
        assert!(check_sample_word(4, DataBits::B16).is_err());
        assert!(check_sample_word(2, DataBits::B24).is_err());
        assert!(check_sample_word(4, DataBits::B24).is_ok());
        assert!(check_sample_word(4, DataBits::B32).is_ok());
    }

    #[test]
    fn rings_checked() {
        // 96 words a millisecond: I²S 48 kHz.
        assert!(check_ring(0x2000_0800, 512, 4, 96).is_ok());
        assert!(
            check_ring(0x2000_0400, 512, 4, 96).is_err(),
            "aligned to 1 KiB, not 2 KiB"
        );
        assert!(check_ring(0x2000_0000, 384, 4, 96).is_err(), "not a power of two");
        assert!(check_ring(0x2000_0000, 64, 4, 96).is_err(), "under 1 ms");
        assert!(check_ring(0x2000_0000, 128, 2, 96).is_ok());
        assert!(check_ring(0x2000_0000, 4096, 4, 96).is_err(), "over 2048 units");
        assert!(check_ring(0x2000_0000, 32, 4, 16).is_err(), "under 64 units");
    }

    #[test]
    fn tx_resync_frame_aligned() {
        // The first word after a resync is channel 0: (p - phase) a whole number of frames, at
        // least TX_LEAD ahead of the DMA.
        for phase in [0u64, 3, 37] {
            for frame in [2u64, 4, 6, 8] {
                for count in phase..phase + 40 {
                    let p = tx_resync(count, frame, phase);
                    assert_eq!((p - phase) % frame, 0, "count {count} frame {frame} phase {phase}");
                    assert!(p >= count + TX_LEAD && p < count + TX_LEAD + frame);
                }
            }
        }
    }

    #[test]
    fn rx_resync_frame_aligned() {
        for phase in [0u64, 5, 37] {
            for frame in [2u64, 4, 6, 8] {
                for count in phase..phase + 40 {
                    let p = rx_resync(count, frame, phase);
                    assert_eq!((p - phase) % frame, 0);
                    assert!(p <= count && count - p < frame && p >= phase);
                }
            }
        }
    }

    #[test]
    fn tx_room() {
        assert_eq!(tx_free(100, 90, 64), Some(54));
        assert_eq!(tx_free(154, 90, 64), Some(0));
        assert_eq!(tx_free(90, 90, 64), Some(64));
        assert_eq!(tx_free(90, 91, 64), None, "the DMA passed the writer");
    }

    #[test]
    fn wakes_at_half_rings() {
        // The wait starts from the count the decision used: a boundary crossed in between counts.
        assert!(!block_passed(100, 127, 32));
        assert!(block_passed(100, 128, 32));
        assert!(block_passed(127, 128, 32));
        assert!(!block_passed(128, 159, 32));
    }

    #[test]
    fn ssie_is_send() {
        // Writer and Reader can go to tasks on other executors.
        fn send<T: Send>() {}
        send::<Ssie<'static>>();
        send::<Writer<'static, 'static, u16>>();
        send::<Reader<'static, 'static>>();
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
