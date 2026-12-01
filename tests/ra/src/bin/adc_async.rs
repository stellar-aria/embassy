#![no_std]
#![no_main]

//! Async ADC reads on scan group 0's interrupt (ADC_ADI0): agreement with blocking reads, scans,
//! the unit and length checks, a read dropped after its scan started, and recreating the driver.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::adc::{self, Adc, AnalogPin, CalPoint, Channel, Config, Error, Temperature};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => adc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    {
        let mut adc = Adc::new(p.ADC_B.reborrow(), Irqs, Config::default());
        let a = adc.read(Channel::vref()).await.unwrap();
        let b = adc.blocking_read(Channel::vref()).unwrap();
        defmt::info!("vref async {}, blocking {}", a, b);
        defmt::assert!((a as i32 - b as i32).abs() <= 16);

        let t = Temperature::new(p.TSN.reborrow(), CalPoint::C105);
        let mut out = [0u16; 2];
        adc.read_many(&[Channel::vref(), t.channel()], &mut out).await.unwrap();
        defmt::assert!((out[0] as i32 - b as i32).abs() <= 16 && out[1] > 0 && out[1] < 4095);

        // AN000 is unit 0's, AN006 unit 1's: one scan can't have both.
        let an0 = AnalogPin::new(p.P000.reborrow());
        let an6 = AnalogPin::new(p.P006.reborrow());
        let r = adc.read_many(&[an0.channel(), an6.channel()], &mut out).await;
        defmt::assert_eq!(r, Err(Error::UnitMismatch));
        defmt::assert_eq!(pac::ADC_B.adsr().read().0 & 0b11, 0, "a scan started");
        // The same input twice: the earlier result would be overwritten (53.3.5).
        defmt::assert_eq!(
            adc.read_many(&[Channel::vref(), Channel::vref()], &mut out).await,
            Err(Error::Duplicate)
        );
        let nine = [Channel::vref(); 9];
        let mut out9 = [0u16; 9];
        defmt::assert_eq!(adc.read_many(&nine, &mut out9).await, Err(Error::TooManyChannels));

        // A read dropped once its scan has started.
        {
            let mut f = core::pin::pin!(adc.read(t.channel()));
            defmt::assert!(poll_once(f.as_mut()).is_pending());
        }
        defmt::assert_eq!(pac::ADC_B.adsr().read().0 & 0b11, 0, "converter still running");
        defmt::assert_eq!(pac::ADC_B.adscanendsr().read().0 & 1, 0, "scan end left set");
        let c = adc.read(Channel::vref()).await.unwrap();
        defmt::assert!((c as i32 - b as i32).abs() <= 16, "after the drop: {}", c);
    }
    // Recreated.
    let mut adc = Adc::new(p.ADC_B, Irqs, Config::default());
    let d = adc.read(Channel::vref()).await.unwrap();
    defmt::assert!((800..1200).contains(&d), "{}", d);
    embassy_ra_tests::pass()
}
