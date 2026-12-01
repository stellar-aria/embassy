#![no_std]
#![no_main]

//! Async I2C on IIC2 (P709/P708, an empty bus on the EK-RA8M2): NACKs, a stuck bus, a transfer
//! dropped part way, and recreating the driver.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::i2c::{self, Config, Error, I2c, NackSource};
use embassy_ra::peripherals::IIC2;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => i2c::RxiHandler<IIC2>;
    IEL9 => i2c::TxiHandler<IIC2>;
    IEL10 => i2c::TeiHandler<IIC2>;
    IEL11 => i2c::EeiHandler<IIC2>;
});

const NACK: Result<(), Error> = Err(Error::Nack(NackSource::Address));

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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut config = Config::default();
    config.pullup = true;
    {
        let mut i2c = I2c::new(p.IIC2.reborrow(), p.P709.reborrow(), p.P708.reborrow(), Irqs, config);
        defmt::assert_eq!(i2c.write(0x55, &[1, 2]).await, NACK);
        defmt::assert_eq!(i2c.read(0x55, &mut [0; 2]).await, NACK);
        defmt::assert_eq!(i2c.write_read(0x55, &[1], &mut [0; 2]).await, NACK);
        defmt::assert_eq!(i2c.blocking_write(0x55, &[]), NACK);
        {
            use embedded_hal_1::i2c::{Error as _, ErrorKind, NoAcknowledgeSource};
            use embedded_hal_async::i2c::I2c as _;
            let e = embedded_hal_async::i2c::I2c::write(&mut i2c, 0x55, &[1])
                .await
                .unwrap_err();
            defmt::assert!(matches!(
                e.kind(),
                ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
            ));
        }

        // Stuck SCL.
        p709(|v| (v & !(1 << 16 | 1)) | 1 << 2);
        let c0 = embassy_ra_tests::cycles();
        let r = i2c.write(0x55, &[1]).await;
        let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
        defmt::info!("stuck SCL: {} in {=u32} ns", r, ns);
        defmt::assert!(matches!(r, Err(Error::Timeout) | Err(Error::BusBusy)), "{}", r);
        defmt::assert!(ns < 50_000_000);
        p709(|v| (v & !(1 << 2)) | 1 << 16);
        cortex_m::asm::delay(1_000_000);
        defmt::assert_eq!(i2c.write(0x55, &[1]).await, NACK);

        // A transfer dropped once started.
        {
            let buf = [0u8; 64];
            let mut f = core::pin::pin!(i2c.write(0x55, &buf));
            defmt::assert!(poll_once(f.as_mut()).is_pending());
        }
        cortex_m::asm::delay(10_000_000);
        defmt::assert_eq!(pac::IIC2.iccr2().read().0 & (1 << 7), 0, "bus still busy");
        defmt::assert_eq!(pac::IIC2.icier().read().0, 0, "interrupts left on");
        let c0 = embassy_ra_tests::cycles();
        defmt::assert_eq!(i2c.write(0x55, &[]).await, NACK);
        defmt::assert!(embassy_ra_tests::cycles().wrapping_sub(c0) < 1_000_000);
    }
    let mut i2c = I2c::new(p.IIC2, p.P709, p.P708, Irqs, config);
    defmt::assert_eq!(i2c.write(0x55, &[]).await, NACK);
    embassy_ra_tests::pass()
}
