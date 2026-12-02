//! Octal NOR flash on OSPI0: device profiles and `embedded-storage`.
//!
//! An [`OspiFlash`] drives one device through a [`FlashDevice`] profile, which holds everything
//! device-specific (commands per protocol, status bits, sizes, timeouts, the octal DDR switch).
//! Reads go through the memory map (prefetch on); programs go through the map too, in combined
//! frames of up to 64 bytes after a write enable (the manual's flash flow, Fig 44.31); erases are
//! manual commands. After every program and erase the map's prefetch buffer and the CPU's caches
//! over the changed range are dropped, so reads and code fetched through the map see it.
//!
//! The profiles write only volatile device registers: never an OTP or non-volatile setting.

use embedded_storage::nor_flash::{ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash};

use super::{Command, Error, Ospi, POLL_ROUND_CYCLES, PollEnd, Protocol, delay_us};

/// A device operation a profile provides a command for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Op {
    ReadId,
    ReadStatus,
    WriteEnable,
    /// The memory read the map uses.
    Read,
    /// Page program (the map's write command).
    Program,
    /// Erase one unit of [`FlashDevice::ERASE_SIZE`] (or the unit at its address, see
    /// [`FlashDevice::erase_span`]).
    Erase,
    /// Erase a 4 KB sector.
    EraseSmall,
    /// Clear program/erase error flags.
    ClearErrors,
    ResetEnable,
    Reset,
    /// Read a register holding program/erase failure flags, if the status register doesn't.
    ReadError,
    /// Read a volatile configuration register by address (for [`FlashDevice::check_config`]).
    ReadRegister,
}

/// A decoded status byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    pub busy: bool,
    pub write_enabled: bool,
    /// The status byte, if it flags a program or erase error.
    pub error: Option<u8>,
}

/// A command with an optional one-byte payload, run in order by a profile's setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    pub cmd: Command,
    pub data: Option<u8>,
}

/// What an octal NOR flash device needs from the driver.
pub trait FlashDevice {
    /// RDID's first three bytes (manufacturer, type, density).
    const ID: [u8; 3];
    /// Bytes.
    const SIZE: u32;
    /// The program buffer: a program never crosses one.
    const PAGE: u32;
    /// The erase unit `NorFlash` reports.
    const ERASE_SIZE: u32;
    /// The write unit: the device's ECC chunk, programmed once per erase.
    const WRITE_SIZE: u32 = 16;
    /// Maximum page program and erase times, µs (the waits allow 10 % more).
    const T_PROGRAM_MAX_US: u32;
    const T_ERASE_MAX_US: u32;
    const T_ERASE_SMALL_MAX_US: u32;
    /// Bits of the [`Op::ReadError`] register that flag a failure.
    const ERROR_MASK: u8 = 0;
    /// The device's clock-to-DQS delay in DDR reads, ns (sets the controller's sampling window).
    const T_CKDQS_NS: u32;
    /// The status bits that read 1 while the device is busy (or stuck on an error).
    const BUSY_MASK: u8 = 0x01; // raw-reg: the flash chip's status register, not the MCU's
    /// The longest a device takes to answer again after a reset, interrupted operations included.
    const T_RESET_MAX_US: u32;

    /// Check the device's configuration is one the profile supports, reading registers through
    /// `read` (register address → value). Called once in 1S after the setup.
    fn check_config(read: &mut dyn FnMut(u32) -> Result<u8, Error>) -> Result<(), Error> {
        let _ = read;
        Ok(())
    }

    /// The command for `op` in `p` (an address field holds 0 for the driver to fill), or `None` if
    /// the device has no such command.
    fn cmd(op: Op, p: Protocol) -> Option<Command>;
    /// Decode a status byte.
    fn status(sr: u8) -> Status;
    /// Commands run in 1S after a reset, before anything else.
    fn setup_s1() -> &'static [Step];
    /// Commands run in 1S that switch the device to 8D-8D-8D.
    fn enter_d8() -> &'static [Step];
    /// The erase op and unit size at `addr` (a unit boundary): `(Op::Erase, ERASE_SIZE)` unless
    /// the device has smaller units somewhere.
    fn erase_span(addr: u32) -> (Op, u32) {
        let _ = addr;
        (Op::Erase, Self::ERASE_SIZE)
    }
}

const fn s1(op: u8, addr: bool, latency: u8) -> Command {
    Command {
        protocol: Protocol::S1,
        cmd: (op as u16) << 8,
        addr: if addr { Some((0, 4)) } else { None },
        latency,
    }
}

const fn d8(cmd: u16, addr: bool, latency: u8) -> Command {
    Command {
        protocol: Protocol::D8,
        cmd,
        addr: if addr { Some((0, 4)) } else { None },
        latency,
    }
}

/// Macronix MX25LW51245G (datasheet PM2549 Rev. 0.00): 64 MB, 4 KB sectors, 256 B pages; 8D
/// commands are the opcode and its inverse (8-2), with 20 read dummy cycles (CR2 0x300 DC = 000,
/// the default) and 4 for register reads.
#[derive(Clone, Copy, Debug, Default)]
pub struct Mx25lw51245g;

impl FlashDevice for Mx25lw51245g {
    const ID: [u8; 3] = [0xC2, 0x86, 0x3A];
    const SIZE: u32 = 64 << 20;
    const PAGE: u32 = 256;
    const ERASE_SIZE: u32 = 4096;
    const T_PROGRAM_MAX_US: u32 = 750;
    const T_ERASE_MAX_US: u32 = 400_000;
    const T_ERASE_SMALL_MAX_US: u32 = 400_000;
    /// Security register (9-4): P_FAIL bit 5, E_FAIL bit 6.
    const ERROR_MASK: u8 = 0x60; // raw-reg: the flash chip's status register, not the MCU's
    /// tQSV, clock transient to DQS valid (AC characteristics).
    const T_CKDQS_NS: u32 = 9;
    /// tREADY2 (Table 15): up to 100 ms after a reset that interrupts a chip erase (12 ms for a
    /// 4 KB erase, 40 ms for a register write).
    const T_RESET_MAX_US: u32 = 100_000;

    fn cmd(op: Op, p: Protocol) -> Option<Command> {
        Some(match (op, p) {
            (Op::ReadId, Protocol::S1) => s1(0x9F, false, 0),
            (Op::ReadStatus, Protocol::S1) => s1(0x05, false, 0),
            (Op::WriteEnable, Protocol::S1) => s1(0x06, false, 0),
            (Op::Read, Protocol::S1) => s1(0x0C, true, 8),
            (Op::Program, Protocol::S1) => s1(0x12, true, 0),
            (Op::Erase | Op::EraseSmall, Protocol::S1) => s1(0x21, true, 0),
            (Op::ResetEnable, Protocol::S1) => s1(0x66, false, 0),
            (Op::Reset, Protocol::S1) => s1(0x99, false, 0),
            (Op::ReadError, Protocol::S1) => s1(0x2B, false, 0),
            (Op::ReadId, Protocol::D8) => d8(0x9F60, true, 4),
            (Op::ReadStatus, Protocol::D8) => d8(0x05FA, true, 4),
            (Op::WriteEnable, Protocol::D8) => d8(0x06F9, false, 0),
            (Op::Read, Protocol::D8) => d8(0xEE11, true, 20),
            (Op::Program, Protocol::D8) => d8(0x12ED, true, 0),
            (Op::Erase | Op::EraseSmall, Protocol::D8) => d8(0x21DE, true, 0),
            (Op::ResetEnable, Protocol::D8) => d8(0x6699, false, 0),
            (Op::Reset, Protocol::D8) => d8(0x9966, false, 0),
            (Op::ReadError, Protocol::D8) => d8(0x2BD4, true, 4),
            (Op::ClearErrors | Op::ReadRegister, _) => return None,
        })
    }

    fn status(sr: u8) -> Status {
        // Status register (9-1): WIP bit 0, WEL bit 1.
        Status {
            busy: sr & 1 != 0,
            write_enabled: sr & 2 != 0,
            error: None,
        }
    }

    fn setup_s1() -> &'static [Step] {
        &[]
    }

    fn enter_d8() -> &'static [Step] {
        // WREN, then WRCR2 at 0x0000_0000 = 0x02: DTR OPI (volatile CR2, 9-3 Table 7).
        const S: [Step; 2] = [
            Step {
                cmd: s1(0x06, false, 0),
                data: None,
            },
            Step {
                cmd: Command {
                    protocol: Protocol::S1,
                    cmd: 0x7200,
                    addr: Some((0x0000_0000, 4)),
                    latency: 0,
                },
                data: Some(0x02),
            },
        ];
        &S
    }
}

/// Infineon SEMPER S28HL512T (Rose's flash; written from its datasheet, not yet run on hardware):
/// 64 MB, hybrid sectors by default (32 × 4 KB at the bottom, one 128 KB, then 256 KB, Table 9),
/// 256 B program buffer; 8D commands are the opcode twice (Table 82), 20 read latency cycles
/// (CFR2V MEMLAT default) and 5 for register reads once CFR3V VRGLAT = 10.
#[derive(Clone, Copy, Debug, Default)]
pub struct S28hl512t;

impl FlashDevice for S28hl512t {
    const ID: [u8; 3] = [0x34, 0x5A, 0x1A];
    const SIZE: u32 = 64 << 20;
    const PAGE: u32 = 256;
    const ERASE_SIZE: u32 = 256 << 10;
    const T_PROGRAM_MAX_US: u32 = 2_175;
    /// tSE 256 KB, with Endurance Flex on (5869 ms; 2677 ms off, Table 89): the profile doesn't
    /// check EFX, so it allows for it.
    const T_ERASE_MAX_US: u32 = 5_869_000;
    const T_ERASE_SMALL_MAX_US: u32 = 335_000;
    /// tCKDS ≤ 7.25 ns (HL-T, Table 89), rounded up.
    const T_CKDQS_NS: u32 = 8;
    /// tRH (RESET# low to CS# low) 450 µs, tSR 83 µs (Table 89), with margin.
    const T_RESET_MAX_US: u32 = 1_000;

    fn cmd(op: Op, p: Protocol) -> Option<Command> {
        Some(match (op, p) {
            (Op::ReadId, Protocol::S1) => s1(0x9F, false, 0),
            (Op::ReadStatus, Protocol::S1) => s1(0x05, false, 0),
            (Op::WriteEnable, Protocol::S1) => s1(0x06, false, 0),
            // Fast read with a 4-byte address (after EN4BA in setup), 8 latency cycles (MEMLAT).
            (Op::Read, Protocol::S1) => s1(0x0B, true, 8),
            (Op::Program, Protocol::S1) => s1(0x12, true, 0),
            (Op::Erase, Protocol::S1) => s1(0xDC, true, 0),
            (Op::EraseSmall, Protocol::S1) => s1(0x21, true, 0),
            (Op::ClearErrors, Protocol::S1) => s1(0x82, false, 0),
            (Op::ResetEnable, Protocol::S1) => s1(0x66, false, 0),
            (Op::Reset, Protocol::S1) => s1(0x99, false, 0),
            (Op::ReadId, Protocol::D8) => d8(0x9F9F, true, 5),
            (Op::ReadStatus, Protocol::D8) => d8(0x0505, true, 5),
            (Op::WriteEnable, Protocol::D8) => d8(0x0606, false, 0),
            (Op::Read, Protocol::D8) => d8(0xEEEE, true, 20),
            (Op::Program, Protocol::D8) => d8(0x1212, true, 0),
            (Op::Erase, Protocol::D8) => d8(0xDCDC, true, 0),
            (Op::EraseSmall, Protocol::D8) => d8(0x2121, true, 0),
            (Op::ClearErrors, Protocol::D8) => d8(0x8282, false, 0),
            (Op::ResetEnable, Protocol::D8) => d8(0x6666, false, 0),
            (Op::Reset, Protocol::D8) => d8(0x9999, false, 0),
            // RDARG (65h) of a volatile register: VRGLAT latency, 0 in SPI at its default, 5 in
            // 8D once enter_d8 sets VRGLAT = 10 (Table 57).
            (Op::ReadRegister, Protocol::S1) => s1(0x65, true, 0),
            (Op::ReadRegister, Protocol::D8) => d8(0x6565, true, 5),
            (Op::ReadError, _) => return None,
        })
    }

    fn status(sr: u8) -> Status {
        // STR1V (Table 47): RDYBSY 0, WRPGEN 1, ERSERR 5, PRGERR 6.
        Status {
            busy: sr & 1 != 0,
            write_enabled: sr & 2 != 0,
            error: (sr & 0x60 != 0).then_some(sr),
        }
    }

    fn setup_s1() -> &'static [Step] {
        // EN4BA (B7): 4-byte addresses (volatile CFR2V ADRBYT).
        const S: [Step; 1] = [Step {
            cmd: s1(0xB7, false, 0),
            data: None,
        }];
        &S
    }

    fn enter_d8() -> &'static [Step] {
        // WREN + WRARG CFR3V (0x0080_0004) = 0x80 (VRGLAT = 10: 5-cycle register reads to
        // 166 MHz), then WREN + WRARG CFR5V (0x0080_0006) = 0x43 (octal DDR, Table 60/91).
        const S: [Step; 4] = [
            Step {
                cmd: s1(0x06, false, 0),
                data: None,
            },
            Step {
                cmd: Command {
                    protocol: Protocol::S1,
                    cmd: 0x7100,
                    addr: Some((0x0080_0004, 4)),
                    latency: 0,
                },
                data: Some(0x80),
            },
            Step {
                cmd: s1(0x06, false, 0),
                data: None,
            },
            Step {
                cmd: Command {
                    protocol: Protocol::S1,
                    cmd: 0x7100,
                    addr: Some((0x0080_0006, 4)),
                    latency: 0,
                },
                data: Some(0x43),
            },
        ];
        &S
    }

    fn check_config(read: &mut dyn FnMut(u32) -> Result<u8, Error>) -> Result<(), Error> {
        // The erase map assumes the factory layout: hybrid with the 4 KB sectors grouped at the
        // bottom (CFR1V SP4KBS bit 6 = 0, TB4KBS bit 2 = 0; CFR3V UNHYSA bit 3 = 0; Tables 51, 52,
        // 56). In the uniform layout the device ignores 21h and an "erase" would erase nothing.
        let cfr1 = read(0x0080_0002)?;
        if cfr1 & 0x44 != 0 {
            return Err(Error::Configuration(cfr1));
        }
        let cfr3 = read(0x0080_0004)?;
        if cfr3 & 0x08 != 0 {
            return Err(Error::Configuration(cfr3));
        }
        Ok(())
    }

    fn erase_span(addr: u32) -> (Op, u32) {
        match addr {
            0..0x20000 => (Op::EraseSmall, 4096),
            0x20000 => (Op::Erase, 0x20000),
            _ => (Op::Erase, Self::ERASE_SIZE),
        }
    }
}

/// The erases covering `[from, to)` (unit boundaries): (op, address, size).
pub(crate) fn erase_ops<D: FlashDevice>(from: u32, to: u32) -> impl Iterator<Item = (Op, u32, u32)> {
    let mut a = from;
    core::iter::from_fn(move || {
        (a < to).then(|| {
            let (op, size) = D::erase_span(a);
            let e = (op, a, size);
            a += size;
            e
        })
    })
}

/// A write of `len` bytes at `offset` split into combined frames: at most 64 bytes, never across a
/// 64-byte window or a `page` boundary.
pub(crate) fn pieces(offset: u32, len: u32, page: u32) -> impl Iterator<Item = (u32, u32)> {
    let (mut off, end) = (offset, offset + len);
    core::iter::from_fn(move || {
        (off < end).then(|| {
            let n = (64 - off % 64).min(page - off % page).min(end - off);
            let p = (off, n);
            off += n;
            p
        })
    })
}

/// CMCFG0CSn.ADDRPEN for a device of `size` bytes: address bits 31:24 at and above its top bit
/// replaced (by 0), so a map address carries the device offset.
pub(crate) fn addrpen(size: u32) -> u8 {
    (0xFFu32 << size.trailing_zeros().saturating_sub(24)) as u8
}

impl NorFlashError for Error {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Error::NotAligned => NorFlashErrorKind::NotAligned,
            Error::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            _ => NorFlashErrorKind::Other,
        }
    }
}

/// Where [`OspiFlash::enter_d8`] keeps the DS calibration pattern: a 16-byte-aligned device offset
/// the driver may erase (its whole erase unit) and program if the pattern isn't there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Calibration {
    pub pattern_offset: u32,
}

/// The DS calibration pattern: 16 bytes in which no byte pair repeats and every line toggles.
const PATTERN: [u8; 16] = [
    0x00, 0xFF, 0x55, 0xAA, 0x0F, 0xF0, 0x33, 0xCC, 0x96, 0x69, 0x5A, 0xA5, 0x01, 0xFE, 0x80, 0x7F,
];

/// A flash device on OSPI0, driven through its profile `D`.
pub struct OspiFlash<'d, D: FlashDevice> {
    ospi: Ospi<'d>,
    protocol: Protocol,
    /// An async program or erase was dropped mid-wait: the device may still be busy, so the next
    /// operation waits for it first.
    busy_unknown: bool,
    /// The range an async program or erase was changing when dropped: dropped from the prefetch
    /// buffer and caches once the device is idle.
    dirty: Option<(u32, u32)>,
    _d: D,
}

impl<'d, D: FlashDevice> OspiFlash<'d, D> {
    /// Take the device: reset it to 1S-1S-1S (OM_RESET if the OSPI has the pin, else the
    /// profile's software reset), check its ID, run the profile's setup, and map it. A device
    /// that isn't `D` gets no command past the reset and the ID read: `Err(WrongId)`.
    ///
    /// Without a reset pin the device may be in 8D (left there by a program that stopped, or a
    /// debugger reset): the software reset goes out in 8D, then in 1S. A frame in the wrong
    /// protocol is no command to the device. Dropping an `OspiFlash` doesn't touch the device.
    pub fn new(mut ospi: Ospi<'d>, device: D) -> Result<Self, Error> {
        reset_to_s1::<D>(&mut ospi, None)?;
        let mut f = Self {
            ospi,
            protocol: Protocol::S1,
            busy_unknown: false,
            dirty: None,
            _d: device,
        };
        f.finish_s1()?;
        Ok(f)
    }

    /// In 1S after a reset: the profile's setup, its configuration check, the map.
    fn finish_s1(&mut self) -> Result<(), Error> {
        for s in D::setup_s1() {
            self.step(s)?;
        }
        if let Some(c) = D::cmd(Op::ReadRegister, Protocol::S1) {
            let ospi = &mut self.ospi;
            D::check_config(&mut |addr| {
                let mut v = [0u8; 1];
                ospi.read(
                    &Command {
                        addr: Some((addr, 4)),
                        ..c
                    },
                    &mut v,
                )?;
                Ok(v[0])
            })?;
        }
        self.map();
        Ok(())
    }

    fn step(&mut self, s: &Step) -> Result<(), Error> {
        match s.data {
            Some(b) => self.ospi.write(&s.cmd, &[b]),
            None => self.ospi.command(&s.cmd),
        }
    }

    fn cmd(&self, op: Op) -> Command {
        D::cmd(op, self.protocol).unwrap_or_else(|| panic!("embassy-ra: flash profile has no {:?} command", op))
    }

    fn map(&mut self) {
        let (read, program) = (self.cmd(Op::Read), self.cmd(Op::Program));
        self.ospi.map_setup(&read, &program, addrpen(D::SIZE));
    }

    /// The protocol the device and controller are in.
    pub fn protocol(&self) -> Protocol {
        self.protocol
    }

    /// The bus clock now.
    pub fn sclk(&self) -> crate::time::Hertz {
        self.ospi.sclk()
    }

    /// Switch to 8D-8D-8D: the profile's switch (volatile registers only), the controller at
    /// `Config::max_sclk_d8`, an ID check in 8D, and DS calibration against the pattern at
    /// `cal.pattern_offset` (erased and programmed in 8D if the first calibration fails). On any
    /// failure the device is reset to 1S and the error returned.
    pub fn enter_d8(&mut self, cal: Calibration) -> Result<(), Error> {
        if cal.pattern_offset % 16 != 0 {
            return Err(Error::NotAligned);
        }
        if cal.pattern_offset > D::SIZE - 16 {
            return Err(Error::OutOfBounds);
        }
        if self.protocol == Protocol::D8 {
            return Ok(());
        }
        // A dropped erase still running would ignore the switch (and a reset would abort it).
        self.settle()?;
        let present = self.pattern_present(cal.pattern_offset)?;
        // Nothing mapped or in flight while the device changes protocol: a frame after the switch
        // would go out in the old one.
        self.ospi.stop();
        let steps = D::enter_d8().iter().try_for_each(|s| self.step(s));
        if let Err(e) = steps {
            // Part-way through the switch: the device is still in 1S, with volatile settings
            // that may be changed; a reset puts them back.
            reset_to_s1::<D>(&mut self.ospi, Some(Protocol::S1))?;
            self.finish_s1()?;
            return Err(e);
        }
        self.ospi.set_protocol(Protocol::D8, D::T_CKDQS_NS);
        self.protocol = Protocol::D8;
        let r = self.d8_bring_up(cal, present);
        if r.is_err() {
            let _ = self.exit_d8();
        }
        r
    }

    /// Whether the calibration pattern is at `offset`, read in 1S (as written in 8D it may read
    /// with its byte pairs swapped, MX25LW51245G 10-14).
    fn pattern_present(&mut self, offset: u32) -> Result<bool, Error> {
        let mut got = [0u8; 16];
        let mut c = self.cmd(Op::Read);
        for (i, half) in got.chunks_exact_mut(8).enumerate() {
            c.addr = Some((offset + 8 * i as u32, 4));
            self.ospi.read(&c, half)?;
        }
        let swapped: [u8; 16] = core::array::from_fn(|i| PATTERN[i ^ 1]);
        Ok(got == PATTERN || got == swapped)
    }

    fn d8_bring_up(&mut self, cal: Calibration, present: bool) -> Result<(), Error> {
        // In 8D the MX returns RDID's data in STR (8-2 note 6), so only the first byte compares
        // reliably whatever the part; the 1S ID was checked in `new`.
        let mut id = [0u8; 4];
        let c = self.cmd(Op::ReadId);
        self.ospi.read(&c, &mut id)?;
        if id[0] != D::ID[0] {
            return Err(Error::WrongId([id[0], id[1], id[2]]));
        }
        let read = self.cmd(Op::Read);
        if let Err(e) = self.ospi.calibrate(&read, cal.pattern_offset, &PATTERN) {
            if present {
                // The pattern is there and still no delay works: report it, erase nothing.
                return Err(e);
            }
            // No pattern yet: put it there in 8D (its erase unit is the caller's), then calibrate.
            self.map();
            let unit = cal.pattern_offset / D::ERASE_SIZE * D::ERASE_SIZE;
            self.erase(unit, unit + D::ERASE_SIZE)?;
            self.write(cal.pattern_offset, &PATTERN)?;
            self.ospi.calibrate(&read, cal.pattern_offset, &PATTERN)?;
        }
        self.map();
        Ok(())
    }

    /// Back to 1S-1S-1S: OM_RESET if the OSPI has the pin, else the profile's software reset in
    /// 8D; the device given time to answer; then the controller at `Config::max_sclk_s1`, the 1S
    /// setup, and the map. Waits for a dropped program or erase first.
    pub fn exit_d8(&mut self) -> Result<(), Error> {
        self.settle()?;
        reset_to_s1::<D>(&mut self.ospi, Some(self.protocol))?;
        self.protocol = Protocol::S1;
        self.finish_s1()
    }

    /// The bus address of device `offset` in the memory map, for reading and executing in place
    /// (XIP). The window is Normal, cacheable and executable in the default memory map, so code
    /// there runs with no MPU setup: call a Thumb function at `map_addr(offset) | 1`. Programs and
    /// erases drop the prefetch buffer and the D- and I-cache lines over what they change.
    pub fn map_addr(&self, offset: u32) -> u32 {
        assert!(
            offset < D::SIZE,
            "embassy-ra: flash offset {:#x} past the device",
            offset
        );
        self.ospi.map_base() + offset
    }

    /// The device's bytes through the memory map (borrowed: nothing programs meanwhile). Unlike
    /// `read`, this doesn't wait for a dropped async program or erase to finish, and prefetch stays
    /// on (44.5.2 asks for it off when reading the area's last 128 bytes; `read` does that).
    pub fn mapped(&self) -> &[u8] {
        // Safety: the device's map window, mapped for reads, D::SIZE bytes; the borrow of self
        // keeps programs and erases (which take &mut self) out while the slice lives.
        unsafe { core::slice::from_raw_parts(self.ospi.map_base() as *const u8, D::SIZE as usize) } // raw-reg: the memory-mapped flash window
    }

    /// Read the status byte.
    pub fn status(&mut self) -> Result<Status, Error> {
        let mut sr = [0u8; 1];
        let c = self.cmd(Op::ReadStatus);
        self.ospi.read(&c, &mut sr)?;
        Ok(D::status(sr[0]))
    }

    fn write_enable(&mut self) -> Result<(), Error> {
        let c = self.cmd(Op::WriteEnable);
        self.ospi.command(&c)
    }

    /// Wait until the device isn't busy, at most `max_us` + 10 %; a status error is cleared (if
    /// the device has a command for it) and returned, as is a failure flag in its error register.
    fn wait_ready(&mut self, max_us: u32) -> Result<(), Error> {
        let limit = max_us + max_us / 10;
        let mut waited = 0;
        loop {
            let st = self.status()?;
            if let Some(e) = st.error {
                if let Some(c) = D::cmd(Op::ClearErrors, self.protocol) {
                    self.ospi.command(&c)?;
                }
                return Err(Error::Device(e));
            }
            if !st.busy {
                break;
            }
            if waited >= limit {
                return Err(Error::Timeout);
            }
            delay_us(10);
            waited += 10;
        }
        if let Some(c) = D::cmd(Op::ReadError, self.protocol) {
            let mut v = [0u8; 1];
            self.ospi.read(&c, &mut v)?;
            if v[0] & D::ERROR_MASK != 0 {
                return Err(Error::Device(v[0]));
            }
        }
        Ok(())
    }

    /// After a dropped async operation, wait (blocking) until the device is idle.
    fn settle(&mut self) -> Result<(), Error> {
        if self.busy_unknown {
            self.wait_ready(D::T_ERASE_MAX_US)?;
            self.busy_unknown = false;
        }
        if let Some((offset, len)) = self.dirty.take() {
            self.ospi.map_changed(offset, len);
        }
        Ok(())
    }

    /// [`Self::wait_ready`] on interrupts: the hardware polls the status (periodic mode) and the
    /// task sleeps. Each round of polls without a match is checked for a device error and counted
    /// against `max_us` + 10 % (a round is at least POLL_ROUND_CYCLES OSPI clocks, counted at
    /// OCTACLK = 2 × SCLK so the limit is never short). A dropped future leaves `busy_unknown`.
    async fn wait_ready_async(&mut self, max_us: u32) -> Result<(), Error> {
        assert!(
            self.ospi.has_interrupts(),
            "embassy-ra: async flash operations need Ospi::with_interrupts"
        );
        let round_us = (POLL_ROUND_CYCLES * 1_000_000 / (2 * self.ospi.sclk().0 as u64)).max(1);
        let rounds = (max_us as u64 + max_us as u64 / 10).div_ceil(round_us) + 1;
        let c = self.cmd(Op::ReadStatus);
        self.busy_unknown = true;
        let mut n = 0;
        loop {
            if self.ospi.poll_status(&c, D::BUSY_MASK).await == PollEnd::Matched {
                break;
            }
            let st = self.status()?;
            if st.error.is_some() || !st.busy {
                // An error, or idle with the poll's round just ending: the blocking check decides.
                break;
            }
            n += 1;
            if n >= rounds {
                return Err(Error::Timeout);
            }
        }
        self.busy_unknown = false;
        self.wait_ready(0)
    }

    fn check(offset: u32, len: usize, align: u32) -> Result<(), Error> {
        if offset as u64 + len as u64 > D::SIZE as u64 {
            return Err(Error::OutOfBounds);
        }
        if offset % align != 0 || len as u32 % align != 0 {
            return Err(Error::NotAligned);
        }
        Ok(())
    }
}

/// Reset the device into 1S-1S-1S and wait until it answers with `D::ID` (up to
/// `D::T_RESET_MAX_US`). `from` is the protocol the device is in, if known: with no reset pin the
/// software reset goes out in it (or in 8D and then 1S if unknown; a frame in the wrong protocol
/// is no command to the device). The controller is stopped before the device changes protocol.
fn reset_to_s1<D: FlashDevice>(ospi: &mut Ospi<'_>, from: Option<Protocol>) -> Result<(), Error> {
    if ospi.has_reset() {
        ospi.reset_device();
    } else {
        let protocols: &[Protocol] = match from {
            Some(Protocol::S1) => &[Protocol::S1],
            Some(Protocol::D8) => &[Protocol::D8],
            None => &[Protocol::D8, Protocol::S1],
        };
        for &p in protocols {
            // set_protocol stops the controller first (its drain read is in the protocol the
            // controller and, by then, the device are in).
            ospi.set_protocol(p, D::T_CKDQS_NS);
            for op in [Op::ResetEnable, Op::Reset] {
                if let Some(c) = D::cmd(op, p) {
                    ospi.command(&c)?;
                }
            }
        }
        delay_us(ospi.config.reset_recovery_us);
    }
    ospi.set_protocol(Protocol::S1, D::T_CKDQS_NS);
    let c = D::cmd(Op::ReadId, Protocol::S1).expect("profile has ReadId");
    let mut id = [0u8; 3];
    let mut waited = 0;
    loop {
        ospi.read(&c, &mut id)?;
        if id == D::ID {
            return Ok(());
        }
        if waited >= D::T_RESET_MAX_US {
            return Err(Error::WrongId(id));
        }
        delay_us(100);
        waited += 100;
    }
}

impl<D: FlashDevice> ErrorType for OspiFlash<'_, D> {
    type Error = Error;
}

impl<D: FlashDevice> ReadNorFlash for OspiFlash<'_, D> {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        Self::check(offset, bytes.len(), 1)?;
        self.settle()?;
        // No prefetch for reads into the device's last 128 bytes (44.5.2).
        let near_end = offset as usize + bytes.len() > (D::SIZE - 128) as usize;
        if near_end {
            self.ospi.set_prefetch(false);
        }
        bytes.copy_from_slice(&self.mapped()[offset as usize..][..bytes.len()]);
        if near_end {
            self.ospi.set_prefetch(true);
        }
        Ok(())
    }

    fn capacity(&self) -> usize {
        D::SIZE as usize
    }
}

impl<D: FlashDevice> NorFlash for OspiFlash<'_, D> {
    const WRITE_SIZE: usize = D::WRITE_SIZE as usize;
    const ERASE_SIZE: usize = D::ERASE_SIZE as usize;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Error> {
        if to < from || to > D::SIZE {
            return Err(Error::OutOfBounds);
        }
        if from % D::ERASE_SIZE != 0 || to % D::ERASE_SIZE != 0 {
            return Err(Error::NotAligned);
        }
        self.settle()?;
        let r = (|| {
            for (op, addr, _) in erase_ops::<D>(from, to) {
                self.write_enable()?;
                let mut c = self.cmd(op);
                c.addr = Some((addr, 4));
                self.ospi.command(&c)?;
                let max = if op == Op::EraseSmall {
                    D::T_ERASE_SMALL_MAX_US
                } else {
                    D::T_ERASE_MAX_US
                };
                self.wait_ready(max)?;
            }
            Ok(())
        })();
        self.ospi.map_changed(from, to - from);
        r
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        Self::check(offset, bytes.len(), D::WRITE_SIZE)?;
        self.settle()?;
        let r = (|| {
            for (off, n) in pieces(offset, bytes.len() as u32, D::PAGE) {
                self.write_enable()?;
                let i = (off - offset) as usize;
                self.ospi.map_write(off, &bytes[i..i + n as usize]);
                self.wait_ready(D::T_PROGRAM_MAX_US)?;
            }
            Ok(())
        })();
        self.ospi.map_changed(offset, bytes.len() as u32);
        r
    }
}

impl<D: FlashDevice> embedded_storage_async::nor_flash::ReadNorFlash for OspiFlash<'_, D> {
    const READ_SIZE: usize = 1;

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        ReadNorFlash::read(self, offset, bytes)
    }

    fn capacity(&self) -> usize {
        D::SIZE as usize
    }
}

/// Programs and erases that wait on OSPI0's interrupts (the OSPI needs
/// [`Ospi::with_interrupts`]); reads are the blocking ones (memory-mapped).
impl<D: FlashDevice> embedded_storage_async::nor_flash::NorFlash for OspiFlash<'_, D> {
    const WRITE_SIZE: usize = D::WRITE_SIZE as usize;
    const ERASE_SIZE: usize = D::ERASE_SIZE as usize;

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Error> {
        if to < from || to > D::SIZE {
            return Err(Error::OutOfBounds);
        }
        if from % D::ERASE_SIZE != 0 || to % D::ERASE_SIZE != 0 {
            return Err(Error::NotAligned);
        }
        self.settle()?;
        self.dirty = Some((from, to - from));
        let mut r = Ok(());
        for (op, addr, _) in erase_ops::<D>(from, to) {
            r = async {
                self.write_enable()?;
                let mut c = self.cmd(op);
                c.addr = Some((addr, 4));
                self.ospi.command(&c)?;
                let max = if op == Op::EraseSmall {
                    D::T_ERASE_SMALL_MAX_US
                } else {
                    D::T_ERASE_MAX_US
                };
                self.wait_ready_async(max).await
            }
            .await;
            if r.is_err() {
                break;
            }
        }
        self.dirty = None;
        self.ospi.map_changed(from, to - from);
        r
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        Self::check(offset, bytes.len(), D::WRITE_SIZE)?;
        self.settle()?;
        self.dirty = Some((offset, bytes.len() as u32));
        let mut r = Ok(());
        for (off, n) in pieces(offset, bytes.len() as u32, D::PAGE) {
            r = async {
                self.write_enable()?;
                let i = (off - offset) as usize;
                self.ospi.map_write(off, &bytes[i..i + n as usize]);
                self.wait_ready_async(D::T_PROGRAM_MAX_US).await
            }
            .await;
            if r.is_err() {
                break;
            }
        }
        self.dirty = None;
        self.ospi.map_changed(offset, bytes.len() as u32);
        r
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;
    use crate::ospi::Protocol;

    const OPS: [Op; 12] = [
        Op::ReadRegister,
        Op::ReadId,
        Op::ReadStatus,
        Op::WriteEnable,
        Op::Read,
        Op::Program,
        Op::Erase,
        Op::EraseSmall,
        Op::ClearErrors,
        Op::ResetEnable,
        Op::Reset,
        Op::ReadError,
    ];

    /// Every command a profile can send, with the steps of its 1S setup and 8D entry.
    fn all_commands<D: FlashDevice>() -> Vec<crate::ospi::Command> {
        let mut v: Vec<_> = OPS
            .iter()
            .flat_map(|&op| [Protocol::S1, Protocol::D8].map(|p| D::cmd(op, p)))
            .flatten()
            .collect();
        v.extend(D::setup_s1().iter().chain(D::enter_d8()).map(|s| s.cmd));
        v
    }

    #[test]
    fn profiles_send_only_allowed_opcodes() {
        // An allowlist per profile: anything else (a lock, OTP, password or non-volatile write
        // command) can't go out. The volatile-only test below checks addresses for the writes.
        let mx: &[u8] = &[0x9F, 0x05, 0x06, 0x0C, 0x12, 0x21, 0x66, 0x99, 0x2B, 0xEE, 0x72];
        for c in all_commands::<Mx25lw51245g>() {
            assert!(mx.contains(&((c.cmd >> 8) as u8)), "MX {c:?}");
            if c.protocol == Protocol::D8 {
                assert_eq!(
                    c.cmd as u8,
                    !(c.cmd >> 8) as u8,
                    "MX 8D extension is the inverse: {c:?}"
                );
            }
        }
        let s28: &[u8] = &[
            0x9F, 0x05, 0x06, 0x0B, 0x12, 0xDC, 0x21, 0x82, 0x66, 0x99, 0xB7, 0x65, 0xEE, 0x71,
        ];
        for c in all_commands::<S28hl512t>() {
            assert!(s28.contains(&((c.cmd >> 8) as u8)), "S28 {c:?}");
            if c.protocol == Protocol::D8 {
                assert_eq!(c.cmd as u8, (c.cmd >> 8) as u8, "S28 8D sends the opcode twice: {c:?}");
            }
        }
    }

    #[test]
    fn s28_layout_checked() {
        // Factory default: hybrid, 4 KB sectors at the bottom (CFR3V[3] = 0, CFR1V[6] = 0,
        // CFR1V[2] = 0, Tables 51/52/56). Anything else changes the erase map: refused.
        let regs = |cfr1: u8, cfr3: u8| {
            move |a: u32| match a {
                0x0080_0002 => Ok(cfr1),
                0x0080_0004 => Ok(cfr3),
                _ => panic!("unexpected register {a:#x}"),
            }
        };
        assert_eq!(S28hl512t::check_config(&mut regs(0x00, 0x00)), Ok(()));
        assert_eq!(
            S28hl512t::check_config(&mut regs(0x00, 0x08)),
            Err(Error::Configuration(0x08)),
            "uniform"
        );
        assert_eq!(
            S28hl512t::check_config(&mut regs(0x04, 0x00)),
            Err(Error::Configuration(0x04)),
            "4 KB at top"
        );
        assert_eq!(
            S28hl512t::check_config(&mut regs(0x40, 0x00)),
            Err(Error::Configuration(0x40)),
            "split 4 KB"
        );
        assert_eq!(
            Mx25lw51245g::check_config(&mut |_| panic!("MX reads no registers")),
            Ok(())
        );
    }

    #[test]
    fn profiles_volatile_only() {
        // No OTP or non-volatile writes (plan Global Constraints): no WPSEL (68), no WRSR/WRCR (01,
        // which reaches MX's OTP TB bit); MX WRCR2 (72) only to the volatile CR2 at 0 and 0x300;
        // S28 WRARG (71) only to volatile registers (addresses ≥ 0x0080_0000).
        for c in all_commands::<Mx25lw51245g>() {
            let op = (c.cmd >> 8) as u8;
            assert!(op != 0x68 && op != 0x01, "MX {c:?}");
            if op == 0x72 {
                assert!(matches!(c.addr, Some((0x0000_0000 | 0x0000_0300, 4))), "MX {c:?}");
            }
        }
        for c in all_commands::<S28hl512t>() {
            let op = (c.cmd >> 8) as u8;
            assert!(op != 0x68 && op != 0x01, "S28 {c:?}");
            if op == 0x71 {
                assert!(c.addr.is_some_and(|(a, _)| a >= 0x0080_0000), "S28 {c:?}");
            }
        }
    }

    #[test]
    fn mx_status_decode() {
        assert_eq!(
            Mx25lw51245g::status(0x03),
            Status {
                busy: true,
                write_enabled: true,
                error: None
            }
        );
        assert_eq!(
            Mx25lw51245g::status(0x00),
            Status {
                busy: false,
                write_enabled: false,
                error: None
            }
        );
    }

    #[test]
    fn s28_status_decode() {
        // STR1V: RDYBSY 0, WRPGEN 1, ERSERR 5, PRGERR 6 (Table 47).
        assert_eq!(
            S28hl512t::status(0x61),
            Status {
                busy: true,
                write_enabled: false,
                error: Some(0x61)
            }
        );
        assert_eq!(
            S28hl512t::status(0x02),
            Status {
                busy: false,
                write_enabled: true,
                error: None
            }
        );
    }

    #[test]
    fn erase_spans() {
        let mx: Vec<_> = erase_ops::<Mx25lw51245g>(0x03F0_0000, 0x03F0_2000).collect();
        assert_eq!(mx, [(Op::Erase, 0x03F0_0000, 4096), (Op::Erase, 0x03F0_1000, 4096)]);
        // S28 hybrid default (Table 9): 32 × 4 KB, then the 128 KB sector, then 256 KB sectors.
        let s28: Vec<_> = erase_ops::<S28hl512t>(0, 0x80000).collect();
        assert_eq!(s28.len(), 34);
        assert!(
            s28[..32]
                .iter()
                .enumerate()
                .all(|(i, &e)| e == (Op::EraseSmall, i as u32 * 4096, 4096))
        );
        assert_eq!(s28[32], (Op::Erase, 0x20000, 0x20000));
        assert_eq!(s28[33], (Op::Erase, 0x40000, 0x40000));
    }

    #[test]
    fn program_pieces() {
        // ≤ 64 bytes (one combined write frame), never across a 64-byte window or a page.
        let p: Vec<_> = pieces(0x80, 512, 256).collect();
        assert_eq!(
            p,
            [
                (0x80, 64),
                (0xC0, 64),
                (0x100, 64),
                (0x140, 64),
                (0x180, 64),
                (0x1C0, 64),
                (0x200, 64),
                (0x240, 64)
            ]
        );
        let q: Vec<_> = pieces(0x30, 48, 256).collect();
        assert_eq!(q, [(0x30, 16), (0x40, 32)]);
        let r: Vec<_> = pieces(0xF0, 32, 256).collect();
        assert_eq!(r, [(0xF0, 16), (0x100, 16)]);
    }

    #[test]
    fn address_replacement_keeps_device_bits() {
        // CMCFG0CSn.ADDRPEN: bits 31:26 replaced with 0 for a 64 MB device (A25:A0 kept).
        assert_eq!(addrpen(64 << 20), 0xFC);
        assert_eq!(addrpen(16 << 20), 0xFF);
        assert_eq!(addrpen(128 << 20), 0xF8);
    }
}
