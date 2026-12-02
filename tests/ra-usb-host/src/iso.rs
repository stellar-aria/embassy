//! Isochronous transfers through Linux usbfs directly (nusb 0.2 has no isochronous API):
//! `include/uapi/linux/usbdevice_fs.h`'s URB ioctls on a second file descriptor for the device
//! node, claiming only the interface with the isochronous endpoints.

use std::ffi::c_void;
use std::fs::{File, OpenOptions};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct IsoPacket {
    length: u32,
    actual_length: u32,
    status: u32,
}

/// `struct usbdevfs_urb` without its trailing `iso_frame_desc[]`.
#[repr(C)]
struct Urb {
    typ: u8,
    endpoint: u8,
    status: i32,
    flags: u32,
    buffer: *mut c_void,
    buffer_length: i32,
    actual_length: i32,
    start_frame: i32,
    number_of_packets: i32,
    error_count: i32,
    signr: u32,
    usercontext: *mut c_void,
}

/// An isochronous URB with its `N` packet descriptors right after it, as usbfs expects.
#[repr(C)]
struct IsoUrb<const N: usize> {
    urb: Urb,
    packets: [IsoPacket; N],
}

const URB_TYPE_ISO: u8 = 0;
const URB_ISO_ASAP: u32 = 2;

const fn ioc(dir: u32, nr: u32, size: usize) -> u64 {
    ((dir << 30) | ((size as u32) << 16) | ((b'U' as u32) << 8) | nr) as u64
}
const IOC_W: u32 = 1;
const IOC_R: u32 = 2;
const SUBMITURB: u64 = ioc(IOC_R, 10, size_of::<Urb>());
const REAPURBNDELAY: u64 = ioc(IOC_W, 13, size_of::<*mut c_void>());
const DISCARDURB: u64 = ioc(0, 11, 0);
const SETINTERFACE: u64 = ioc(IOC_R, 4, 8);
const CLAIMINTERFACE: u64 = ioc(IOC_R, 15, 4);
const RELEASEINTERFACE: u64 = ioc(IOC_R, 16, 4);

/// The device node, with `interface` claimed and set to `alt`.
pub struct IsoDevice {
    file: File,
    interface: u32,
}

fn ioctl(file: &File, req: u64, arg: *mut c_void, what: &str) -> Result<i32> {
    // Safety: a usbfs ioctl with the argument its number encodes.
    let r = unsafe { libc::ioctl(file.as_raw_fd(), req as _, arg) };
    if r < 0 {
        Err(std::io::Error::last_os_error()).with_context(|| what.to_string())
    } else {
        Ok(r)
    }
}

impl IsoDevice {
    pub fn open(busnum: u8, address: u8, interface: u32, alt: u32) -> Result<Self> {
        let path = format!("/dev/bus/usb/{busnum:03}/{address:03}");
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&path)
            .with_context(|| format!("open {path}"))?;
        let mut i = interface;
        ioctl(&file, CLAIMINTERFACE, &mut i as *mut u32 as _, "claim interface")?;
        let d = Self { file, interface };
        d.set_alt(alt)?;
        Ok(d)
    }

    pub fn set_alt(&self, alt: u32) -> Result<()> {
        let mut s = [self.interface, alt];
        ioctl(&self.file, SETINTERFACE, s.as_mut_ptr() as _, "set interface")?;
        Ok(())
    }

    /// Run one isochronous URB of `N` packets of `mps` bytes on `endpoint` (bit 7: IN), `data`
    /// being the packets back to back (filled for OUT, read into for IN). Returns each packet's
    /// (status, actual length).
    pub fn transfer<const N: usize>(&self, endpoint: u8, mps: usize, data: &mut [u8]) -> Result<[(u32, usize); N]> {
        assert_eq!(data.len(), N * mps);
        let mut urb = Box::new(IsoUrb::<N> {
            urb: Urb {
                typ: URB_TYPE_ISO,
                endpoint,
                status: 0,
                flags: URB_ISO_ASAP,
                buffer: data.as_mut_ptr() as _,
                buffer_length: data.len() as i32,
                actual_length: 0,
                start_frame: 0,
                number_of_packets: N as i32,
                error_count: 0,
                signr: 0,
                usercontext: std::ptr::null_mut(),
            },
            packets: [IsoPacket {
                length: mps as u32,
                ..Default::default()
            }; N],
        });
        let p = &mut *urb as *mut IsoUrb<N>;
        ioctl(&self.file, SUBMITURB, p as _, "submit iso URB")?;
        let t0 = Instant::now();
        loop {
            let mut done: *mut c_void = std::ptr::null_mut();
            // Safety: REAPURBNDELAY writes the completed URB's address into `done`.
            let r = unsafe { libc::ioctl(self.file.as_raw_fd(), REAPURBNDELAY as _, &mut done) };
            if r == 0 {
                if done != p as *mut c_void {
                    bail!("reaped an unknown URB");
                }
                break;
            }
            let e = std::io::Error::last_os_error();
            if e.raw_os_error() != Some(libc::EAGAIN) {
                return Err(e).context("reap iso URB");
            }
            if t0.elapsed() > Duration::from_secs(2) {
                let _ = ioctl(&self.file, DISCARDURB, p as _, "discard");
                bail!("iso URB on {endpoint:#04x} timed out");
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        if urb.urb.status != 0 {
            bail!("iso URB on {endpoint:#04x}: status {}", urb.urb.status);
        }
        Ok(std::array::from_fn(|i| {
            (urb.packets[i].status, urb.packets[i].actual_length as usize)
        }))
    }
}

impl Drop for IsoDevice {
    fn drop(&mut self) {
        let _ = self.set_alt(0);
        let mut i = self.interface;
        let _ = ioctl(&self.file, RELEASEINTERFACE, &mut i as *mut u32 as _, "release");
    }
}

/// The device's isochronous packet for `seq`: `seq` (u32 LE), then byte `i` = `seq as u8 + i`.
pub fn packet(seq: u32, len: usize) -> Vec<u8> {
    let mut p: Vec<u8> = (0..len).map(|i| (seq as u8).wrapping_add(i as u8)).collect();
    p[..4].copy_from_slice(&seq.to_le_bytes());
    p
}
