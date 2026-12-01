#![no_std]
#![no_main]

//! A stuck bus: SCL forced low under the driver (P709 turned into a GPIO driving low). A transfer
//! ends with Timeout or BusBusy, promptly; with SCL released, the driver works again.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::i2c::{Config, Error, I2c, NackSource};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// Rewrite P709's PmnPFS (PWPR unlocked around it).
fn p709(f: impl FnOnce(u32) -> u32) {
    let pwpr = pac::PFS.pwpr_s();
    pwpr.write_value(pac::pfs::regs::PwprS(0));
    pwpr.write_value(pac::pfs::regs::PwprS(1 << 6));
    let r = pac::PFS.pfs(7 * 16 + 9);
    let v = r.read().0;
    r.write_value(pac::pfs::regs::Pfs(f(v)));
    pwpr.write_value(pac::pfs::regs::PwprS(0));
    pwpr.write_value(pac::pfs::regs::PwprS(1 << 7));
}

const PODR: u32 = 1 << 0;
const PDR: u32 = 1 << 2;
const PMR: u32 = 1 << 16;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut config = Config::default();
    config.pullup = true;
    let mut i2c = I2c::new_blocking(p.IIC2, p.P709, p.P708, config);

    // SCL driven low by the pin itself, under the IIC.
    p709(|v| (v & !(PMR | PODR)) | PDR);
    let c0 = embassy_ra_tests::cycles();
    let r = i2c.blocking_write(0x55, &[1]);
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("stuck SCL: {} in {=u32} ns", r, ns);
    defmt::assert!(matches!(r, Err(Error::Timeout) | Err(Error::BusBusy)), "{}", r);
    defmt::assert!(ns < 50_000_000, "{} ns", ns);

    // Released: the next transfer reaches the (empty) bus again.
    p709(|v| (v & !PDR) | PMR);
    // Releasing SCL makes a stop condition on the bus (SCL rises with SDA high); a transfer
    // started within that edge can still time out, so let the bus settle (1 ms) first.
    cortex_m::asm::delay(1_000_000);
    let r2 = i2c.blocking_write(0x55, &[1]);
    defmt::info!(
        "after release: {} ICCR2 {:x} ICCR1 {:x}",
        r2,
        pac::IIC2.iccr2().read().0,
        pac::IIC2.iccr1().read().0
    );
    defmt::assert_eq!(r2, Err(Error::Nack(NackSource::Address)));
    embassy_ra_tests::pass()
}
