#![no_std]
#![no_main]

//! Manual commands in 1S-1S-1S to the EK-RA8M2's MX25LW51245G (datasheet 8-1): after a reset on
//! OM_RESET, RDID reads C2 86 3A, the status is idle, CR2 says SPI mode, SFDP starts "SFDP", WREN
//! and WRDI set and clear WEL, and the JEDEC reset pattern leaves the part answering.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::{Command, Config, Ospi, Protocol};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

const fn s1(cmd: u8, addr: Option<(u32, u8)>, latency: u8) -> Command {
    Command {
        protocol: Protocol::S1,
        cmd: (cmd as u16) << 8,
        addr,
        latency,
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut ospi = Ospi::new_with_reset(
        p.OSPI0_B,
        p.P808,
        p.P104,
        p.P100,
        p.P803,
        p.P103,
        p.P101,
        p.P102,
        p.P800,
        p.P802,
        p.P804,
        p.P801,
        p.P106,
        Config::default(),
    );
    ospi.reset_device();
    let mut id = [0u8; 3];
    ospi.read(&s1(0x9F, None, 0), &mut id).unwrap();
    defmt::info!("RDID {:x}", id);
    defmt::assert_eq!(id, [0xC2, 0x86, 0x3A]);

    let status = |o: &mut Ospi| {
        let mut sr = [0u8; 1];
        o.read(&s1(0x05, None, 0), &mut sr).unwrap();
        sr[0]
    };
    defmt::assert_eq!(status(&mut ospi) & 0b11, 0, "WIP/WEL after reset");
    let mut cr2 = [0xFFu8; 1];
    ospi.read(&s1(0x71, Some((0, 4)), 0), &mut cr2).unwrap();
    defmt::assert_eq!(cr2[0], 0x00, "CR2 at 0: SPI mode");

    let mut sfdp = [0u8; 8];
    ospi.read(&s1(0x5A, Some((0, 3)), 8), &mut sfdp).unwrap();
    defmt::info!("SFDP header {:x}", sfdp);
    defmt::assert_eq!(&sfdp[..4], b"SFDP");

    ospi.command(&s1(0x06, None, 0)).unwrap();
    defmt::assert_eq!(status(&mut ospi) & 0b10, 0b10, "WEL after WREN");
    ospi.command(&s1(0x04, None, 0)).unwrap();
    defmt::assert_eq!(status(&mut ospi) & 0b10, 0, "WEL after WRDI");

    ospi.send_reset_pattern().unwrap();
    let mut id = [0u8; 3];
    ospi.read(&s1(0x9F, None, 0), &mut id).unwrap();
    defmt::assert_eq!(id, [0xC2, 0x86, 0x3A], "after the reset pattern");
    embassy_ra_tests::pass()
}
