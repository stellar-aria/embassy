#![no_std]
#![no_main]

//! Reads from a real device: the EK-RA8M2's PI4IOE5V6408 I/O expander at 0x43 on IIC1 (P512/P511).
//! Only register reads (and register-pointer writes): register 0x01, Device ID and Control, has
//! the manufacturer ID 101b in bits 7:5. Skips (passes) if nothing answers at 0x43.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::i2c::{self, Config, I2c};
use embassy_ra::peripherals::IIC1;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embedded_hal_1::i2c::Operation;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => i2c::RxiHandler<IIC1>;
    IEL9 => i2c::TxiHandler<IIC1>;
    IEL10 => i2c::TeiHandler<IIC1>;
    IEL11 => i2c::EeiHandler<IIC1>;
});

const DEV: u8 = 0x43;
const ID_REG: u8 = 0x01;

fn is_id(v: u8) -> bool {
    v & 0xE0 == 0xA0
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut i2c = I2c::new(p.IIC1, p.P512, p.P511, Irqs, Config::default());
    if i2c.blocking_write(DEV, &[]).is_err() {
        defmt::info!("no device at 0x43: skipped");
        embassy_ra_tests::pass()
    }

    // One byte, then three (the 1-byte and >= 3-byte receive paths).
    let mut one = [0u8; 1];
    i2c.blocking_write_read(DEV, &[ID_REG], &mut one).unwrap();
    defmt::info!("ID register {:x}", one[0]);
    defmt::assert!(is_id(one[0]), "{:x}", one[0]);
    let mut three = [0u8; 3];
    i2c.write_read(DEV, &[ID_REG], &mut three).await.unwrap();
    defmt::assert_eq!(three[0], one[0]);

    // A read in the middle of a transaction: its last byte NACKed, then a restart (embedded-hal).
    let (mut a, mut b) = ([0u8; 2], [0u8; 1]);
    let mut ops = [
        Operation::Write(&[ID_REG]),
        Operation::Read(&mut a),
        Operation::Write(&[ID_REG]),
        Operation::Read(&mut b),
    ];
    let r = i2c.blocking_transaction(DEV, &mut ops);
    defmt::info!("transaction: {} {:x} {:x}", r, a, b);
    defmt::assert!(r.is_ok() && a[0] == one[0] && b[0] == one[0]);
    // Five reads in a row (one receive).
    let mut c = [[0u8; 1]; 5];
    let [c0, c1, c2, c3, c4] = &mut c;
    let mut ops = [
        Operation::Write(&[ID_REG]),
        Operation::Read(c0),
        Operation::Read(c1),
        Operation::Read(c2),
        Operation::Read(c3),
        Operation::Read(c4),
    ];
    i2c.blocking_transaction(DEV, &mut ops).unwrap();
    defmt::assert_eq!(c[0][0], one[0]);

    // An async read dropped part way through its bytes: the device must be NACKed off the bus.
    for _ in 0..4 {
        i2c.blocking_write(DEV, &[0x00]).unwrap();
        {
            let mut buf = [0u8; 16];
            let mut f = core::pin::pin!(i2c.read(DEV, &mut buf));
            for _ in 0..4 {
                defmt::assert!(poll_once(f.as_mut()).is_pending());
                cortex_m::asm::delay(250_000);
            }
        }
        cortex_m::asm::delay(1_000_000);
        defmt::assert_eq!(
            pac::IIC1.iccr1().read().0 & 0b11,
            0b11,
            "SDA/SCL held low after a dropped read"
        );
        let mut v = [0u8; 1];
        i2c.blocking_write_read(DEV, &[ID_REG], &mut v).unwrap();
        defmt::assert_eq!(v[0], one[0]);
    }

    // Dropped right after its start was requested: no start left pending.
    {
        let mut f = core::pin::pin!(i2c.write(0x55, &[1]));
        defmt::assert!(poll_once(f.as_mut()).is_pending());
    }
    defmt::assert_eq!(pac::IIC1.iccr2().read().0 & 0b110, 0, "ST/RS left pending");
    cortex_m::asm::delay(1_000_000);
    i2c.blocking_write_read(DEV, &[ID_REG], &mut one).unwrap();
    embassy_ra_tests::pass()
}
