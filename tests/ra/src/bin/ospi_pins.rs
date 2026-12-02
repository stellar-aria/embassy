#![no_std]
#![no_main]

//! OSPI0's pins on the EK-RA8M2 routed (PSEL 28, PMR 1) at the drive the OSPI AC timing assumes
//! (high-speed high on SCLK, SIO and DQS, middle on CS and RESET, Table 62.64) while it runs, with
//! OCTACLK on PLL1Q and OSPI0 out of module stop; after drop the pins are as they were and OSPI0
//! is module-stopped again.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::{Config, Ospi};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

const PSEL_OSPI: u32 = 28 << 24;
const PMR: u32 = 1 << 16;
/// (port, pin, DSCR): SCLK P808, CS1 P104, SIO0–7, DQS P801, RESET P106.
const PINS: [(usize, usize, u32); 12] = [
    (8, 8, 2),
    (1, 4, 1),
    (1, 0, 2),
    (8, 3, 2),
    (1, 3, 2),
    (1, 1, 2),
    (1, 2, 2),
    (8, 0, 2),
    (8, 2, 2),
    (8, 4, 2),
    (8, 1, 2),
    (1, 6, 1),
];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let before = PINS.map(|(port, pin, _)| pfs(port, pin));
    {
        let ospi = Ospi::new_with_reset(
            p.OSPI0_B.reborrow(),
            p.P808.reborrow(),
            p.P104.reborrow(),
            p.P100.reborrow(),
            p.P803.reborrow(),
            p.P103.reborrow(),
            p.P101.reborrow(),
            p.P102.reborrow(),
            p.P800.reborrow(),
            p.P802.reborrow(),
            p.P804.reborrow(),
            p.P801.reborrow(),
            p.P106.reborrow(),
            Config::default(),
        );
        for (port, pin, dscr) in PINS {
            let v = pfs(port, pin);
            defmt::assert_eq!(
                v & (0x1F << 24 | PMR),
                PSEL_OSPI | PMR,
                "P{=usize}{=usize:02}",
                port,
                pin
            );
            defmt::assert_eq!(v >> 10 & 0b11, dscr, "P{=usize}{=usize:02} drive", port, pin);
        }
        defmt::assert_eq!(ospi.chip_select(), 1);
        defmt::assert_eq!(ospi.sclk(), Hertz(55_555_555));
        // OCTACKCR: PLL1Q (0b0111), switching done; OCTACKDIVCR /3 (0b0101).
        let cr = pac::SYSC.octackcr().read().0;
        defmt::assert_eq!(cr, 0b0111, "OCTACKCR {:x}", cr);
        defmt::assert_eq!(pac::SYSC.octackdivcr().read().0, 0b0101);
        defmt::assert_eq!(pac::MSTP.mstpcrb().read().0 & (1 << 16), 0, "OSPI0 module-stopped");
        // LIOCTL keeps OM_0_WP1 high (WPCS1, reset value 1) and OM_RESET released (44.2.2.13).
        defmt::assert_eq!(pac::OSPI0_B.lioctl().read().0, 0x0003_0003, "LIOCTL");
        // The AC timing conditions hold in 1S too: CSASTEX and OEASTEX (Table 62.64 notes 2, 3).
        defmt::assert_ne!(pac::OSPI0_B.liocfgcs(1).read().0 & (1 << 20), 0, "CSASTEX");
        defmt::assert_ne!(pac::OSPI0_B.comcfg().read().0 & (1 << 16), 0, "OEASTEX");
    }
    defmt::assert_eq!(PINS.map(|(port, pin, _)| pfs(port, pin)), before);
    defmt::assert_ne!(pac::MSTP.mstpcrb().read().0 & (1 << 16), 0, "OSPI0 still running");
    embassy_ra_tests::pass()
}
