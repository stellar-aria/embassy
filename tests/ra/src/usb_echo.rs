//! The USB test device: one vendor interface with a bulk OUT/IN echo pair and an interrupt IN
//! counter, and vendor control requests the host tool (`tests/ra-usb-host`) drives:
//!
//! - 0x01 IN: `wLength` bytes of `i as u8`;
//! - 0x02 OUT: store the data; 0x03 IN: return it;
//! - 0x05 OUT: detach for 200 ms, then re-attach;
//! - 0x06 OUT: done (the firmware passes once the status stage is through);
//! - 0x07 OUT: the next bulk echo is `wValue | wIndex << 16` bytes;
//! - 0x08 IN: 1 byte, 1 if an endpoint read pending during the 0x05 detach returned `Disabled`;
//! - anything else: STALL.
//!
//! The echo reads exactly the announced length and writes it back, with a ZLP after a multiple of
//! the packet size (so 0 bytes is one ZLP each way).

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_futures::join::join3;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Timer;
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};
use embassy_usb::driver::{Driver, Endpoint, EndpointError, EndpointIn, EndpointOut};
use embassy_usb::{Builder, Config, Handler};

static EXPECT: AtomicU32 = AtomicU32::new(0);
static DISABLED_READ: AtomicBool = AtomicBool::new(false);
static DETACH: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

struct Control {
    stored: [u8; 256],
    stored_len: usize,
    reply: [u8; 256],
}

impl Handler for Control {
    fn control_out(&mut self, req: Request, data: &[u8]) -> Option<OutResponse> {
        if req.request_type != RequestType::Vendor || req.recipient != Recipient::Device {
            return None;
        }
        match req.request {
            0x02 => {
                self.stored[..data.len()].copy_from_slice(data);
                self.stored_len = data.len();
            }
            0x05 => {
                defmt::info!("usb test device: detach requested");
                DETACH.signal(())
            }
            0x06 => DONE.signal(()),
            0x07 => EXPECT.store(req.value as u32 | (req.index as u32) << 16, Ordering::Relaxed),
            _ => return Some(OutResponse::Rejected),
        }
        Some(OutResponse::Accepted)
    }

    fn control_in<'a>(&'a mut self, req: Request, _buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if req.request_type != RequestType::Vendor || req.recipient != Recipient::Device {
            return None;
        }
        let n = (req.length as usize).min(256);
        match req.request {
            0x01 => {
                for (i, b) in self.reply[..n].iter_mut().enumerate() {
                    *b = i as u8;
                }
                Some(InResponse::Accepted(&self.reply[..n]))
            }
            0x03 => Some(InResponse::Accepted(&self.stored[..self.stored_len.min(n)])),
            0x08 => {
                self.reply[0] = DISABLED_READ.load(Ordering::Relaxed) as u8;
                Some(InResponse::Accepted(&self.reply[..1.min(n)]))
            }
            _ => Some(InResponse::Rejected),
        }
    }
}

static mut ECHO: [u8; 65536] = [0; 65536];

/// The builder's buffers and the control handler, which must outlive the driver.
struct Buffers {
    config_descriptor: [u8; 256],
    bos_descriptor: [u8; 256],
    msos_descriptor: [u8; 256],
    control_buf: [u8; 256],
    control: Control,
}
static mut BUFFERS: Buffers = Buffers {
    config_descriptor: [0; 256],
    bos_descriptor: [0; 256],
    msos_descriptor: [0; 256],
    control_buf: [0; 256],
    control: Control {
        stored: [0; 256],
        stored_len: 0,
        reply: [0; 256],
    },
};

/// Run the test device on `driver` until the host says done: VID 0xC0DE, `pid`, `product`, bulk
/// packets of `bulk_mps`, interrupt packets of `int_mps`. Panics if the detach test didn't see a
/// pending read end in `Disabled`.
///
/// Call it once per firmware run (it uses static buffers).
pub async fn run<D: Driver<'static>>(driver: D, pid: u16, product: &'static str, bulk_mps: u16, int_mps: u16) {
    let mut config = Config::new(0xC0DE, pid);
    config.manufacturer = Some("embassy-ra");
    config.product = Some(product);
    config.serial_number = Some("0001");
    config.max_packet_size_0 = 64;
    // Safety: one run per firmware, the only user of BUFFERS.
    let b = unsafe { &mut *core::ptr::addr_of_mut!(BUFFERS) };
    let mut builder = Builder::new(
        driver,
        config,
        &mut b.config_descriptor,
        &mut b.bos_descriptor,
        &mut b.msos_descriptor,
        &mut b.control_buf,
    );
    builder.handler(&mut b.control);
    let mut function = builder.function(0xFF, 0, 0);
    let mut interface = function.interface();
    let mut alt = interface.alt_setting(0xFF, 0, 0, None);
    let mut ep_out = alt.endpoint_bulk_out(None, bulk_mps);
    let mut ep_in = alt.endpoint_bulk_in(None, bulk_mps);
    let mut ep_int = alt.endpoint_interrupt_in(None, int_mps, 1);
    drop(function);
    let mut usb = builder.build();

    let device = async {
        loop {
            match select(usb.run(), async {
                DETACH.wait().await;
                // Let the request's status stage go out first.
                Timer::after_millis(20).await;
            })
            .await
            {
                Either::First(_) => unreachable!(),
                Either::Second(()) => {
                    usb.disable().await;
                    Timer::after_millis(200).await;
                }
            }
        }
    };
    let mps = bulk_mps as usize;
    let echo = async {
        // Safety: the only user of ECHO.
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(ECHO) };
        loop {
            ep_out.wait_enabled().await;
            let mut got = match ep_out.read(&mut buf[..mps]).await {
                Ok(n) => n,
                Err(EndpointError::Disabled) => {
                    defmt::info!("usb test device: echo read ended Disabled");
                    DISABLED_READ.store(true, Ordering::Relaxed);
                    continue;
                }
                Err(e) => defmt::panic!("echo read: {}", e),
            };
            let want = (EXPECT.load(Ordering::Relaxed) as usize).min(buf.len());
            while got < want {
                let end = (got + mps).min(buf.len());
                match ep_out.read(&mut buf[got..end]).await {
                    Ok(n) => got += n,
                    Err(_) => break,
                }
            }
            for chunk in buf[..got].chunks(mps) {
                if ep_in.write(chunk).await.is_err() {
                    break;
                }
            }
            if got % mps == 0 {
                let _ = ep_in.write(&[]).await;
            }
        }
    };
    let counter = async {
        let mut n = 0u32;
        loop {
            ep_int.wait_enabled().await;
            Timer::after_millis(10).await;
            if ep_int
                .write(&n.to_le_bytes()[..(int_mps as usize).min(4)])
                .await
                .is_ok()
            {
                n += 1;
            }
        }
    };
    let done = async {
        DONE.wait().await;
        Timer::after_millis(50).await;
    };
    match select(join3(device, echo, counter), done).await {
        Either::First(_) => unreachable!(),
        Either::Second(()) => {}
    }
    defmt::assert!(
        DISABLED_READ.load(Ordering::Relaxed),
        "no pending read ended Disabled at the detach"
    );
}
