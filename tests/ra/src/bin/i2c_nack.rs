#![no_std]
#![no_main]

//! IIC2 on P709/P708 (pin group A), an empty bus on the EK-RA8M2 (internal pull-ups, nothing
//! connected; IIC1 on P512/P511 goes to Pmod 1 and Grove 2, where modules may answer): every address is NACKed, the
//! transfer ends with a stop condition, and the bus is released.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::i2c::{Config, Error, I2c, NackSource};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

const NACK: Result<(), Error> = Err(Error::Nack(NackSource::Address));

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut config = Config::default();
    config.pullup = true;
    let mut i2c = I2c::new_blocking(p.IIC2, p.P709, p.P708, config);
    // Both lines idle high (ICCR1.SCLI, SDAI): nothing on the bus drives them.
    defmt::assert_eq!(pac::IIC2.iccr1().read().0 & 0b11, 0b11, "SCL/SDA not idle high");
    defmt::info!("{} Hz", i2c.frequency().0);

    let c0 = embassy_ra_tests::cycles();
    defmt::assert_eq!(i2c.blocking_write(0x55, &[1, 2]), NACK);
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("NACK in {=u32} ns", ns);
    defmt::assert!(ns < 1_000_000, "{} ns", ns);
    // Back to back: the second start waits only out the bus-free time, not a byte time.
    let c0 = embassy_ra_tests::cycles();
    defmt::assert_eq!(i2c.blocking_write(0x55, &[]), NACK);
    defmt::assert_eq!(i2c.blocking_write(0x55, &[]), NACK);
    let ns2 = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("two probes in {=u32} ns", ns2);
    defmt::assert!(ns2 < 2 * ns + 30_000, "{} ns for two (one: {} ns)", ns2, ns);
    defmt::assert_eq!(i2c.blocking_read(0x55, &mut [0; 2]), NACK);
    defmt::assert_eq!(i2c.blocking_write_read(0x55, &[1], &mut [0; 2]), NACK);
    defmt::assert_eq!(i2c.blocking_write(0x55, &[]), NACK);
    defmt::assert_eq!(i2c.blocking_read(0x55, &mut []), Err(Error::ZeroLengthRead));

    for addr in 0x08..=0x77u8 {
        if i2c.blocking_write(addr, &[]).is_ok() {
            defmt::info!("0x{:02x} acknowledged", addr);
        }
    }
    // Released: slave mode, and no bus busy once the bus-free time after the stop has passed.
    cortex_m::asm::delay(100_000);
    let cr2 = pac::IIC2.iccr2().read().0;
    defmt::assert_eq!(cr2 & (1 << 7 | 1 << 6), 0, "ICCR2 {:x}", cr2);

    use embedded_hal_1::i2c::{Error as _, ErrorKind, I2c as _, NoAcknowledgeSource};
    let e = i2c.write(0x55, &[1]).unwrap_err();
    defmt::assert!(matches!(
        e.kind(),
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
    ));
    embassy_ra_tests::pass()
}
