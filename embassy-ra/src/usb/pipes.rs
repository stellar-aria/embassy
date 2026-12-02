//! Pipe allocation and register-write rules shared by USBFS and USBHS (36.3.4, 37.3.7).
#![cfg_attr(not(target_os = "none"), allow(dead_code))]

use embassy_usb_driver::{EndpointAllocError, EndpointInterval, EndpointType};

/// The bus speed: what the controller is allowed to run at, or what it negotiated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Speed {
    Full,
    High,
}

/// A pipe's response (PID field of DCPCTR / PIPEnCTR, 36.2.35).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Pid {
    Nak,
    Buf,
    Stall,
}

/// The PID values to write, in order, to go from `from` to `to` (36.2.35, 37.2.38): NAK→STALL
/// 10; BUF→STALL 11; STALL→NAK 10 then 00; STALL→BUF 00 then 01.
pub(crate) fn pid_writes(from: Pid, to: Pid) -> &'static [u16] {
    match (from, to) {
        (a, b) if a == b => &[],
        (Pid::Nak, Pid::Stall) => &[0b10],
        (Pid::Buf, Pid::Stall) => &[0b11],
        (Pid::Stall, Pid::Nak) => &[0b10, 0b00],
        (Pid::Stall, Pid::Buf) => &[0b00, 0b01],
        (_, Pid::Buf) => &[0b01],
        (_, Pid::Nak) => &[0b00],
        (_, Pid::Stall) => &[0b10],
    }
}

/// One endpoint's pipe: its number (1–9), type, direction, endpoint number, packet size, and on
/// USBHS its buffer (PIPEBUF.BUFNMB / BUFSIZE = blocks of 64 B − 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PipePlan {
    pub pipe: u8,
    pub ep_type: EndpointType,
    pub dir_in: bool,
    pub epnum: u8,
    pub mps: u16,
    pub dblb: bool,
    pub bufnmb: u8,
    pub bufsize: u8,
    /// The endpoint's polling period.
    pub interval: EndpointInterval,
    /// PIPEPERI.IITV (isochronous pipes; 0 otherwise), for the bus speed the plan is at.
    pub iitv: u8,
}

impl PipePlan {
    /// The plan with IITV for `speed` (36.2.34 counts frames at full speed, microframes at high
    /// speed), as negotiated at a bus reset.
    pub(crate) fn at_speed(self, speed: Speed) -> Self {
        Self {
            iitv: if self.ep_type == EndpointType::Isochronous {
                iitv_at(self.interval, speed)
            } else {
                0
            },
            ..self
        }
    }
}

/// PIPEPERI.IITV for an isochronous `interval` on a bus at `speed`.
pub(crate) const fn iitv_at(interval: EndpointInterval, speed: Speed) -> u8 {
    let s = match speed {
        Speed::Full => embassy_usb_driver::Speed::Full,
        Speed::High => embassy_usb_driver::Speed::High,
    };
    iitv(interval.b_interval(s, EndpointType::Isochronous))
}

/// PIPEPERI.IITV for an isochronous endpoint's `bInterval` (every 2^(b−1) (micro)frames; IITV n
/// is every 2^n, 36.2.34), clamped to the field's 0–7.
pub(crate) const fn iitv(b_interval: u8) -> u8 {
    let n = b_interval.saturating_sub(1);
    if n > 7 { 7 } else { n }
}

/// Endpoint 0's packet sizes (DCPMAXP.MXPS, 36.2.29; USB 2.0 5.5.3).
pub(crate) const fn valid_ep0_mps(mps: u16) -> bool {
    matches!(mps, 8 | 16 | 32 | 64)
}

/// Whether `mps` is a packet size the hardware carries for `ep_type`, with the controller
/// limited to `cap` (36.3.4.4, 37.3.7.4): bulk 8/16/32/64 at full speed, 512 at high speed
/// (USB 2.0 5.8.3); interrupt
/// 1–64 at either speed; isochronous 1–256 on USBFS, 1–1023 (FS) or 1–1024 (HS) on USBHS.
pub(crate) fn valid_mps(ep_type: EndpointType, mps: u16, cap: Speed, hs_hw: bool) -> bool {
    match ep_type {
        EndpointType::Bulk => match cap {
            Speed::Full => matches!(mps, 8 | 16 | 32 | 64),
            Speed::High => mps == 512,
        },
        EndpointType::Interrupt => (1..=64).contains(&mps),
        EndpointType::Isochronous => match (hs_hw, cap) {
            (false, _) => (1..=256).contains(&mps),
            (true, Speed::Full) => (1..=1023).contains(&mps),
            (true, Speed::High) => (1..=1024).contains(&mps),
        },
        EndpointType::Control => false,
    }
}

/// USBHS buffer blocks for pipes 1–5: 8 to 135 (37.2.35, Table 37.22).
const FIRST_BLOCK: u8 = 8;
const BLOCKS_END: u16 = 136;

/// Hands out pipes 1–9 and endpoint numbers, and on USBHS buffer blocks.
pub(crate) struct Allocator {
    used: u16,
    epnums: [u16; 2],
    next_block: u8,
    hs_hw: bool,
}

impl Allocator {
    /// For USBFS (`hs_hw` false: fixed buffers) or USBHS (`hs_hw` true: PIPEBUF blocks).
    pub(crate) const fn new(hs_hw: bool) -> Self {
        Self {
            used: 0,
            epnums: [0; 2],
            next_block: FIRST_BLOCK,
            hs_hw,
        }
    }

    /// A pipe for an endpoint of `ep_type` in direction `dir_in` with packet size `mps`, at the
    /// endpoint number `epnum` if given (else the lowest free one in that direction).
    pub(crate) fn alloc(
        &mut self,
        ep_type: EndpointType,
        dir_in: bool,
        epnum: Option<u8>,
        mps: u16,
        interval: EndpointInterval,
        cap: Speed,
    ) -> Result<PipePlan, EndpointAllocError> {
        if !valid_mps(ep_type, mps, cap, self.hs_hw) {
            return Err(EndpointAllocError);
        }
        let candidates: &[u8] = match ep_type {
            EndpointType::Bulk => &[3, 4, 5, 1, 2],
            EndpointType::Interrupt => &[6, 7, 8, 9],
            EndpointType::Isochronous => &[1, 2],
            EndpointType::Control => &[],
        };
        let pipe = *candidates
            .iter()
            .find(|&&p| self.used & (1 << p) == 0)
            .ok_or(EndpointAllocError)?;
        let dir = dir_in as usize;
        let epnum = match epnum {
            Some(n) if (1..=15).contains(&n) && self.epnums[dir] & (1 << n) == 0 => n,
            Some(_) => return Err(EndpointAllocError),
            None => (1..=15u8)
                .find(|&n| self.epnums[dir] & (1 << n) == 0)
                .ok_or(EndpointAllocError)?,
        };
        let (dblb, bufnmb, bufsize) = if pipe >= 6 {
            // Interrupt pipes: one 64 B buffer, on USBHS the fixed blocks 4–7.
            (false, if self.hs_hw { pipe - 2 } else { 0 }, 0)
        } else if !self.hs_hw {
            (true, 0, 0)
        } else {
            let size = mps.div_ceil(64) as u16; // blocks per plane
            let free = BLOCKS_END - self.next_block as u16;
            let dblb = 2 * size <= free;
            if !dblb && size > free {
                return Err(EndpointAllocError);
            }
            let start = self.next_block;
            self.next_block += (size * (1 + dblb as u16)) as u8;
            (dblb, start, (size - 1) as u8)
        };
        self.used |= 1 << pipe;
        self.epnums[dir] |= 1 << epnum;
        Ok(PipePlan {
            pipe,
            ep_type,
            dir_in,
            epnum,
            mps,
            dblb,
            bufnmb,
            bufsize,
            interval,
            iitv: 0,
        }
        .at_speed(cap))
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use embassy_usb_driver::EndpointType;

    use super::*;

    fn alloc(a: &mut Allocator, t: EndpointType, dir_in: bool, mps: u16, cap: Speed) -> Result<PipePlan, ()> {
        a.alloc(
            t,
            dir_in,
            None,
            mps,
            embassy_usb_driver::EndpointInterval::from_ms(1),
            cap,
        )
        .map_err(|_| ())
    }

    #[test]
    fn bulk_at_high_speed_is_512_only() {
        // USB 2.0 5.8.3: high-speed bulk endpoints are 512 bytes; full speed 8–64.
        assert!(!valid_mps(EndpointType::Bulk, 64, Speed::High, true));
        assert!(valid_mps(EndpointType::Bulk, 512, Speed::High, true));
        assert!(valid_mps(EndpointType::Bulk, 64, Speed::Full, true));
        assert!(!valid_mps(EndpointType::Bulk, 512, Speed::Full, true));
    }

    #[test]
    fn iitv_follows_the_bus_speed() {
        use embassy_usb_driver::EndpointInterval;
        // Every 4 ms: bInterval 3 at full speed (2^2 frames), 6 at high speed (2^5 microframes):
        // IITV 2 and 5 (36.2.34 counts in the bus's own frames).
        let every_4ms = EndpointInterval::from_ms(4);
        assert_eq!(iitv_at(every_4ms, Speed::Full), 2);
        assert_eq!(iitv_at(every_4ms, Speed::High), 5);
        // Every microframe at high speed, every frame at full speed.
        assert_eq!(iitv_at(EndpointInterval::from_microframes(1), Speed::High), 0);
        assert_eq!(iitv_at(EndpointInterval::from_microframes(1), Speed::Full), 0);
        // A pipe's plan carries the interval; the allocation's IITV is at the controller's limit.
        let mut a = Allocator::new(true);
        let p = a
            .alloc(EndpointType::Isochronous, true, None, 512, every_4ms, Speed::High)
            .unwrap();
        assert_eq!((p.interval, p.iitv), (every_4ms, 5));
        assert_eq!(p.at_speed(Speed::Full).iitv, 2);
    }

    #[test]
    fn iso_interval_to_iitv() {
        // bInterval b: every 2^(b−1) (micro)frames; PIPEPERI.IITV n: every 2^n (36.2.34).
        assert_eq!(iitv(1), 0);
        assert_eq!(iitv(4), 3);
        assert_eq!(iitv(8), 7);
        assert_eq!(iitv(16), 7);
        assert_eq!(iitv(0), 0);
    }

    #[test]
    fn ep0_sizes() {
        for m in [8, 16, 32, 64] {
            assert!(valid_ep0_mps(m));
        }
        for m in [0, 7, 9, 128] {
            assert!(!valid_ep0_mps(m));
        }
    }

    #[test]
    fn alloc_bulk_fs() {
        // Bulk takes pipes 3–5 first (bulk only), then 1–2 (bulk or iso).
        let mut a = Allocator::new(false);
        let pipes: std::vec::Vec<u8> = (0..5)
            .map(|i| {
                alloc(&mut a, EndpointType::Bulk, i % 2 == 0, 64, Speed::Full)
                    .unwrap()
                    .pipe
            })
            .collect();
        assert_eq!(pipes, [3, 4, 5, 1, 2]);
        assert!(alloc(&mut a, EndpointType::Bulk, true, 64, Speed::Full).is_err());
    }

    #[test]
    fn alloc_interrupt() {
        let mut a = Allocator::new(false);
        let pipes: std::vec::Vec<u8> = (0..4)
            .map(|_| {
                alloc(&mut a, EndpointType::Interrupt, true, 8, Speed::Full)
                    .unwrap()
                    .pipe
            })
            .collect();
        assert_eq!(pipes, [6, 7, 8, 9]);
        assert!(alloc(&mut a, EndpointType::Interrupt, true, 8, Speed::Full).is_err());
        let mut b = Allocator::new(true);
        assert!(
            alloc(&mut b, EndpointType::Interrupt, true, 65, Speed::High).is_err(),
            "interrupt ≤ 64 even at HS"
        );
    }

    #[test]
    fn alloc_iso_only_pipes_1_2() {
        let mut a = Allocator::new(false);
        for _ in 0..5 {
            alloc(&mut a, EndpointType::Bulk, true, 64, Speed::Full).unwrap();
        }
        assert!(alloc(&mut a, EndpointType::Isochronous, true, 64, Speed::Full).is_err());
        let mut b = Allocator::new(false);
        assert_eq!(
            alloc(&mut b, EndpointType::Isochronous, true, 256, Speed::Full)
                .unwrap()
                .pipe,
            1
        );
        assert!(
            alloc(&mut b, EndpointType::Isochronous, true, 257, Speed::Full).is_err(),
            "USBFS iso ≤ 256"
        );
    }

    #[test]
    fn epnum_per_direction() {
        let mut a = Allocator::new(false);
        let o = alloc(&mut a, EndpointType::Bulk, false, 64, Speed::Full).unwrap();
        let i = alloc(&mut a, EndpointType::Bulk, true, 64, Speed::Full).unwrap();
        assert_eq!((o.epnum, i.epnum), (1, 1));
        assert_ne!(o.pipe, i.pipe);
        let i2 = alloc(&mut a, EndpointType::Interrupt, true, 8, Speed::Full).unwrap();
        assert_eq!(i2.epnum, 2);
        // A requested address in use is refused.
        assert!(
            a.alloc(
                EndpointType::Bulk,
                true,
                Some(1),
                64,
                embassy_usb_driver::EndpointInterval::NONE,
                Speed::Full
            )
            .is_err()
        );
        assert_eq!(
            a.alloc(
                EndpointType::Bulk,
                true,
                Some(5),
                64,
                embassy_usb_driver::EndpointInterval::NONE,
                Speed::Full
            )
            .unwrap()
            .epnum,
            5
        );
    }

    #[test]
    fn bulk_mps_rules() {
        for (mps, fs_ok, hs_ok) in [
            (8, true, false),
            (64, true, false),
            (512, false, true),
            (100, false, false),
            (32, true, false),
        ] {
            assert_eq!(
                alloc(&mut Allocator::new(false), EndpointType::Bulk, true, mps, Speed::Full).is_ok(),
                fs_ok,
                "FS {mps}"
            );
            assert_eq!(
                alloc(&mut Allocator::new(true), EndpointType::Bulk, true, mps, Speed::High).is_ok(),
                hs_ok,
                "HS {mps}"
            );
        }
        assert!(
            alloc(&mut Allocator::new(true), EndpointType::Bulk, true, 512, Speed::Full).is_err(),
            "HS hardware, FS only"
        );
    }

    #[test]
    fn hs_pipebuf() {
        // Blocks 8–135 for pipes 1–5 (37.2.35): five 512 B double-buffered bulk pipes, 16 blocks each.
        let mut a = Allocator::new(true);
        let p: std::vec::Vec<(u8, u8, u8, bool)> = (0..5)
            .map(|_| {
                let p = alloc(&mut a, EndpointType::Bulk, true, 512, Speed::High).unwrap();
                (p.pipe, p.bufnmb, p.bufsize, p.dblb)
            })
            .collect();
        assert_eq!(
            p,
            [
                (3, 8, 7, true),
                (4, 24, 7, true),
                (5, 40, 7, true),
                (1, 56, 7, true),
                (2, 72, 7, true)
            ]
        );
        // The worst case fits: two 1024 B double-buffered iso pipes and three 512 B double-buffered bulk.
        let mut b = Allocator::new(true);
        assert_eq!(
            alloc(&mut b, EndpointType::Isochronous, true, 1024, Speed::High)
                .unwrap()
                .bufnmb,
            8
        );
        assert_eq!(
            alloc(&mut b, EndpointType::Isochronous, false, 1024, Speed::High)
                .unwrap()
                .bufnmb,
            40
        );
        for _ in 0..3 {
            assert!(alloc(&mut b, EndpointType::Bulk, true, 512, Speed::High).unwrap().dblb);
        }
        // Interrupt pipes use their fixed blocks 4–7 (BUFNMB written as is is ignored).
        assert_eq!(
            alloc(&mut b, EndpointType::Interrupt, true, 64, Speed::High)
                .unwrap()
                .bufnmb,
            4
        );
    }

    #[test]
    fn pid_sequences() {
        // 36.2.35: NAK→STALL 10; BUF→STALL 11; STALL→NAK 10, 00; STALL→BUF 00, 01.
        assert_eq!(pid_writes(Pid::Nak, Pid::Stall), &[0b10]);
        assert_eq!(pid_writes(Pid::Buf, Pid::Stall), &[0b11]);
        assert_eq!(pid_writes(Pid::Stall, Pid::Nak), &[0b10, 0b00]);
        assert_eq!(pid_writes(Pid::Stall, Pid::Buf), &[0b00, 0b01]);
        assert_eq!(pid_writes(Pid::Nak, Pid::Buf), &[0b01]);
        assert_eq!(pid_writes(Pid::Buf, Pid::Nak), &[0b00]);
        assert!(pid_writes(Pid::Buf, Pid::Buf).is_empty());
    }
}
