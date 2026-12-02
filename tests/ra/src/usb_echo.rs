//! The USB test device: one vendor interface with a bulk OUT/IN echo pair and an interrupt IN
//! counter, and vendor control requests the host tool (`tests/ra-usb-host`) drives:
//!
//! - 0x01 IN: `wLength` bytes of `i as u8`;
//! - 0x02 OUT: store the data; 0x03 IN: return it;
//! - 0x05 OUT: detach for 200 ms, then re-attach;
//! - 0x06 OUT: done (the firmware passes once the status stage is through);
//! - 0x07 OUT: the next bulk echo is `wValue | wIndex << 16` bytes;
//! - 0x08 IN: 1 byte, 1 if an endpoint read pending during the 0x05 detach returned `Disabled`;
//! - 0x09 IN: like 0x01 but `i as u8 ^ 0x5A`, answered only after blocking the executor 300 ms
//!   (the host gives up first and moves on to a new request);
//! - 0x0B IN: 4 bytes, the bus resets the device has seen;
//! - 0x0C IN: exactly 64 bytes of `i as u8` whatever `wLength` (a short reply that is a multiple of
//!   the control packet size: it ends with a ZLP);
//! - 0x0D IN: 8 bytes, isochronous OUT packets received good and bad (u32 LE each); 0x0E OUT:
//!   zero those counts;
//! - anything else: STALL.
//!
//! The echo reads exactly the announced length and writes it back, with a ZLP after a multiple of
//! the packet size (so 0 bytes is one ZLP each way).
//!
//! Interface 1 has alternate setting 1 with an isochronous IN and OUT endpoint (number 3, every
//! (micro)frame). IN packets are full: a u32 LE sequence number, then byte `i` = `seq as u8 + i`.
//! OUT packets are checked against the same pattern.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_futures::join::{join, join4};
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Timer;
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};
use embassy_usb::descriptor::{SynchronizationType, UsageType};
use embassy_usb::driver::{
    Direction as UsbDirection, Driver, Endpoint, EndpointAddress, EndpointError, EndpointIn, EndpointOut,
};
use embassy_usb::{Builder, Config, EndpointOptions, Handler, UsbDeviceSpeed};

static EXPECT: AtomicU32 = AtomicU32::new(0);
static DISABLED_READ: AtomicBool = AtomicBool::new(false);
static RESETS: AtomicU32 = AtomicU32::new(0);
static ISO_GOOD: AtomicU32 = AtomicU32::new(0);
static ISO_BAD: AtomicU32 = AtomicU32::new(0);
static DETACH: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

struct Control {
    stored: [u8; 256],
    stored_len: usize,
    reply: [u8; 256],
}

impl Handler for Control {
    fn reset(&mut self) {
        RESETS.fetch_add(1, Ordering::Relaxed);
    }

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
            0x0E => {
                ISO_GOOD.store(0, Ordering::Relaxed);
                ISO_BAD.store(0, Ordering::Relaxed);
            }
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
            0x09 => {
                embassy_time::block_for(embassy_time::Duration::from_millis(300));
                for (i, b) in self.reply[..n].iter_mut().enumerate() {
                    *b = i as u8 ^ 0x5A;
                }
                Some(InResponse::Accepted(&self.reply[..n]))
            }
            0x0B => {
                self.reply[..4].copy_from_slice(&RESETS.load(Ordering::Relaxed).to_le_bytes());
                Some(InResponse::Accepted(&self.reply[..4.min(n)]))
            }
            0x0C => {
                for (i, b) in self.reply[..64].iter_mut().enumerate() {
                    *b = i as u8;
                }
                Some(InResponse::Accepted(&self.reply[..64.min(n)]))
            }
            0x0D => {
                self.reply[..4].copy_from_slice(&ISO_GOOD.load(Ordering::Relaxed).to_le_bytes());
                self.reply[4..8].copy_from_slice(&ISO_BAD.load(Ordering::Relaxed).to_le_bytes());
                Some(InResponse::Accepted(&self.reply[..8.min(n)]))
            }
            _ => Some(InResponse::Rejected),
        }
    }
}

static mut ECHO: [u8; 65536] = [0; 65536];
static mut ISO_IN: [u8; 1024] = [0; 1024];
static mut ISO_OUT: [u8; 1024] = [0; 1024];

/// What one test firmware asks of the device.
pub struct Options {
    pub pid: u16,
    pub product: &'static str,
    /// Bulk and interrupt packet sizes.
    pub bulk_mps: u16,
    pub int_mps: u16,
    /// Endpoint 0's packet size (8, 16, 32 or 64).
    pub ep0_mps: u8,
    /// The isochronous endpoints' packet size.
    pub iso_mps: u16,
}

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

/// Run the test device on `driver` until the host says done: VID 0xC0DE and the rest from
/// `opts`. Panics if the detach test didn't see a pending read end in `Disabled`.
///
/// Call it once per firmware run (it uses static buffers).
pub async fn run<D: Driver<'static>>(driver: D, opts: Options) {
    let Options {
        pid,
        product,
        bulk_mps,
        int_mps,
        ep0_mps,
        iso_mps,
    } = opts;
    let mut config = Config::new(0xC0DE, pid);
    config.manufacturer = Some("embassy-ra");
    config.product = Some(product);
    config.serial_number = Some("0001");
    config.max_packet_size_0 = ep0_mps;
    // 512-byte bulk is high speed's; full speed's is 64 (the endpoints take the speed's size).
    config.max_speed = if bulk_mps > 64 {
        UsbDeviceSpeed::High
    } else {
        UsbDeviceSpeed::Full
    };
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
    let mut ep_out = alt.endpoint_bulk_out(None, EndpointOptions::new());
    let mut ep_in = alt.endpoint_bulk_in(None, EndpointOptions::new());
    let mut ep_int = alt.endpoint_interrupt_in(None, int_mps, 1);
    let mut iso_if = function.interface();
    iso_if.alt_setting(0xFF, 0, 0, None);
    let mut iso_alt = iso_if.alt_setting(0xFF, 0, 0, None);
    let mut iso_in = iso_alt.endpoint_isochronous_in(
        Some(EndpointAddress::from_parts(3, UsbDirection::In)),
        iso_mps,
        1,
        SynchronizationType::Asynchronous,
        UsageType::DataEndpoint,
        &[],
        EndpointOptions::new(),
    );
    let mut iso_out = iso_alt.endpoint_isochronous_out(
        Some(EndpointAddress::from_parts(3, UsbDirection::Out)),
        iso_mps,
        1,
        SynchronizationType::Asynchronous,
        UsageType::DataEndpoint,
        &[],
        EndpointOptions::new(),
    );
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
            let mut got = match ep_out.read_transfer(&mut buf[..mps]).await {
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
                match ep_out.read_transfer(&mut buf[got..end]).await {
                    Ok(n) => got += n,
                    Err(_) => break,
                }
            }
            // One transfer: the driver splits it into packets and ends a multiple of the packet
            // size (or nothing) with a ZLP.
            let _ = ep_in.write_transfer(&buf[..got], true).await;
        }
    };
    let counter = async {
        let mut n = 0u32;
        loop {
            ep_int.wait_enabled().await;
            Timer::after_millis(10).await;
            if ep_int
                .write_transfer(&n.to_le_bytes()[..(int_mps as usize).min(4)], false)
                .await
                .is_ok()
            {
                n += 1;
            }
        }
    };
    let iso = async {
        // Safety: the only users of ISO_IN / ISO_OUT.
        let (inb, outb) = unsafe {
            (
                &mut *core::ptr::addr_of_mut!(ISO_IN),
                &mut *core::ptr::addr_of_mut!(ISO_OUT),
            )
        };
        let n = iso_mps as usize;
        let tx = async {
            let mut seq = 0u32;
            loop {
                iso_in.wait_enabled().await;
                fill_iso(&mut inb[..n], seq);
                if iso_in.write_transfer(&inb[..n], false).await.is_ok() {
                    seq = seq.wrapping_add(1);
                }
            }
        };
        let rx = async {
            loop {
                iso_out.wait_enabled().await;
                if let Ok(got) = iso_out.read_transfer(&mut outb[..n]).await {
                    let ok = got >= 4 && {
                        let seq = u32::from_le_bytes([outb[0], outb[1], outb[2], outb[3]]);
                        outb[4..got]
                            .iter()
                            .enumerate()
                            .all(|(i, &b)| b == (seq as u8).wrapping_add(i as u8 + 4))
                    };
                    if ok { &ISO_GOOD } else { &ISO_BAD }.fetch_add(1, Ordering::Relaxed);
                }
            }
        };
        join(tx, rx).await
    };
    let done = async {
        DONE.wait().await;
        Timer::after_millis(50).await;
    };
    match select(join4(device, echo, counter, iso), done).await {
        Either::First(_) => unreachable!(),
        Either::Second(()) => {}
    }
    defmt::assert!(
        DISABLED_READ.load(Ordering::Relaxed),
        "no pending read ended Disabled at the detach"
    );
}

/// An isochronous packet: `seq` (u32 LE), then byte `i` = `seq as u8 + i`.
fn fill_iso(buf: &mut [u8], seq: u32) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (seq as u8).wrapping_add(i as u8);
    }
    buf[..4].copy_from_slice(&seq.to_le_bytes());
}
