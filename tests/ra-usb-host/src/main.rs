//! Host side of the embassy-ra USB hardware tests: waits for the test device (VID 0xC0DE) that
//! `tests/ra/src/usb_echo.rs` runs, and checks enumeration, control and bulk transfers, halts, the
//! interrupt endpoint and a detach/re-attach. Run through `tests/ra/run-usb.sh <firmware> <set>`.
//!
//! Check sets: `usb_fs` (USBFS on J11), `usb_hs` (USBHS at high speed on J7), `usb_hs_fs` (USBHS
//! held to full speed).

use std::time::{Duration, Instant};

use anyhow::{Context, Result, anyhow, bail, ensure};
use nusb::transfer::{Bulk, ControlIn, ControlOut, ControlType, In, Interrupt, Out, Recipient, TransferError};
use nusb::{Device, DeviceInfo, Interface, MaybeFuture, Speed};

const VID: u16 = 0xC0DE;
const T: Duration = Duration::from_secs(2);

struct Set {
    pid: u16,
    product: &'static str,
    speed: Speed,
    mps: usize,
    echo_lens: &'static [usize],
    throughput_bytes: usize,
    chunk: usize,
    min_mbps: f64,
}

fn set(name: &str) -> Result<Set> {
    Ok(match name {
        "usb_fs" => Set {
            pid: 0xCAFE,
            product: "usb_fs",
            speed: Speed::Full,
            mps: 64,
            echo_lens: &[0, 1, 63, 64, 65, 128, 4095, 4096],
            throughput_bytes: 1 << 20,
            chunk: 4096,
            min_mbps: 0.3,
        },
        "usb_hs" => Set {
            pid: 0xCAFF,
            product: "usb_hs",
            speed: Speed::High,
            mps: 512,
            echo_lens: &[0, 1, 511, 512, 513, 1024, 4095, 4096, 65536],
            throughput_bytes: 16 << 20,
            chunk: 65536,
            min_mbps: 3.0,
        },
        "usb_hs_fs" => Set {
            pid: 0xCAFF,
            product: "usb_hs",
            speed: Speed::Full,
            mps: 64,
            echo_lens: &[0, 1, 63, 64, 65, 128, 4095, 4096],
            throughput_bytes: 1 << 20,
            chunk: 4096,
            min_mbps: 0.3,
        },
        _ => bail!("unknown check set {name}"),
    })
}

fn find(pid: u16) -> Option<DeviceInfo> {
    nusb::list_devices()
        .wait()
        .ok()?
        .find(|d| d.vendor_id() == VID && d.product_id() == pid)
}

fn wait_for(pid: u16, present: bool, within: Duration) -> Result<Option<DeviceInfo>> {
    let t0 = Instant::now();
    loop {
        let d = find(pid);
        if d.is_some() == present {
            return Ok(d);
        }
        if t0.elapsed() > within {
            bail!(
                "device {VID:04x}:{pid:04x} {} within {within:?}",
                if present { "didn't appear" } else { "didn't go away" }
            );
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn vendor_in(dev: &Device, request: u8, length: u16) -> Result<Vec<u8>, TransferError> {
    dev.control_in(
        ControlIn {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request,
            value: 0,
            index: 0,
            length,
        },
        T,
    )
    .wait()
}

fn vendor_out(dev: &Device, request: u8, value: u16, index: u16, data: &[u8]) -> Result<(), TransferError> {
    dev.control_out(
        ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request,
            value,
            index,
            data,
        },
        T,
    )
    .wait()
}

struct Echo {
    out: nusb::Endpoint<Bulk, Out>,
    inp: nusb::Endpoint<Bulk, In>,
    mps: usize,
}

impl Echo {
    fn open(iface: &Interface, mps: usize) -> Result<Self> {
        Ok(Self {
            out: iface.endpoint::<Bulk, Out>(0x01)?,
            inp: iface.endpoint::<Bulk, In>(0x81)?,
            mps,
        })
    }

    /// Send `data` and read it back (announced first with vendor request 0x07).
    fn echo(&mut self, dev: &Device, data: &[u8]) -> Result<Vec<u8>> {
        let n = data.len();
        vendor_out(dev, 0x07, n as u16, (n >> 16) as u16, &[]).context("announce")?;
        self.out.submit(data.to_vec().into());
        let c = self
            .out
            .wait_next_complete(T)
            .ok_or_else(|| anyhow!("bulk OUT timed out"))?;
        c.status.context("bulk OUT")?;
        let want = (n / self.mps + 1) * self.mps;
        self.inp.submit(self.inp.allocate(want));
        let c = self
            .inp
            .wait_next_complete(T)
            .ok_or_else(|| anyhow!("bulk IN timed out"))?;
        c.status.context("bulk IN")?;
        Ok(c.buffer.to_vec())
    }
}

fn pattern(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 7 + n) as u8).collect()
}

fn open(s: &Set) -> Result<(Device, Interface, Echo)> {
    let info = wait_for(s.pid, true, Duration::from_secs(10))?.unwrap();
    ensure!(
        info.speed() == Some(s.speed),
        "speed {:?}, want {:?}",
        info.speed(),
        s.speed
    );
    ensure!(
        info.manufacturer_string() == Some("embassy-ra"),
        "manufacturer {:?}",
        info.manufacturer_string()
    );
    ensure!(
        info.product_string() == Some(s.product),
        "product {:?}",
        info.product_string()
    );
    // udev applies the permissions rule a moment after the device appears: retry briefly.
    let t0 = Instant::now();
    let dev = loop {
        match info.open().wait() {
            Ok(d) => break d,
            Err(e) if t0.elapsed() < Duration::from_secs(3) => {
                let _ = e;
                std::thread::sleep(Duration::from_millis(100));
            }
            Err(e) => return Err(e).context("open"),
        }
    };
    let iface = dev.claim_interface(0).wait()?;
    let echo = Echo::open(&iface, s.mps)?;
    Ok((dev, iface, echo))
}

fn run(name: &str) -> Result<()> {
    let s = set(name)?;
    let (dev, iface, mut echo) = open(&s)?;
    println!("[1] enumerated {VID:04x}:{:04x} at {:?}", s.pid, s.speed);

    for n in [0u16, 1, 63, 64, 65, 200] {
        let d = vendor_in(&dev, 0x01, n).with_context(|| format!("control IN {n}"))?;
        ensure!(
            d == (0..n).map(|i| i as u8).collect::<Vec<_>>(),
            "control IN {n}: {d:?}"
        );
    }
    println!("[2] control IN 0, 1, 63, 64, 65, 200");

    for n in [1usize, 64, 130] {
        let p = pattern(n);
        vendor_out(&dev, 0x02, 0, 0, &p).with_context(|| format!("control OUT {n}"))?;
        let back = vendor_in(&dev, 0x03, n as u16)?;
        ensure!(back == p, "control OUT/IN {n}");
    }
    println!("[3] control OUT round trips 1, 64, 130");

    match vendor_in(&dev, 0x7F, 4) {
        Err(TransferError::Stall) => {}
        r => bail!("unknown request: {r:?}, want a stall"),
    }
    ensure!(vendor_in(&dev, 0x01, 4)? == [0, 1, 2, 3], "EP0 after a stall");
    println!("[4] unknown request stalled, EP0 fine after");

    for &n in s.echo_lens {
        let p = pattern(n);
        let back = echo.echo(&dev, &p).with_context(|| format!("echo {n}"))?;
        ensure!(back == p, "echo {n}: got {} bytes", back.len());
    }
    println!("[5] bulk echo {:?}", s.echo_lens);

    // SET_FEATURE(ENDPOINT_HALT) on EP1 OUT, a stalled transfer, CLEAR_FEATURE, and on.
    dev.control_out(
        ControlOut {
            control_type: ControlType::Standard,
            recipient: Recipient::Endpoint,
            request: 0x03,
            value: 0,
            index: 0x01,
            data: &[],
        },
        T,
    )
    .wait()
    .context("SET_FEATURE halt")?;
    echo.out.submit(vec![1u8; 8].into());
    let c = echo
        .out
        .wait_next_complete(T)
        .ok_or_else(|| anyhow!("halted OUT timed out"))?;
    ensure!(
        matches!(c.status, Err(TransferError::Stall)),
        "halted OUT: {:?}",
        c.status
    );
    echo.out.clear_halt().wait().context("clear halt")?;
    let p = pattern(100);
    ensure!(echo.echo(&dev, &p)? == p, "echo after clearing the halt");
    println!("[6] halt set, stalled, cleared, echo fine");

    let mut ep_int = iface.endpoint::<Interrupt, In>(0x82)?;
    let mut last = None;
    for _ in 0..10 {
        let mps = ep_int.max_packet_size();
        ep_int.submit(ep_int.allocate(mps));
        let c = ep_int
            .wait_next_complete(T)
            .ok_or_else(|| anyhow!("interrupt IN timed out"))?;
        c.status.context("interrupt IN")?;
        let v = u32::from_le_bytes(c.buffer[..4].try_into()?);
        if let Some(l) = last {
            ensure!(v > l, "interrupt counter {v} after {l}");
        }
        last = Some(v);
    }
    println!("[7] interrupt IN counter rising");

    vendor_out(&dev, 0x05, 0, 0, &[]).context("detach request")?;
    drop((echo, ep_int, iface, dev));
    wait_for(s.pid, false, Duration::from_secs(2))?;
    let (dev, _iface, mut echo) = open(&s)?;
    let p = pattern(s.mps + 3);
    ensure!(echo.echo(&dev, &p)? == p, "echo after re-attaching");
    ensure!(
        vendor_in(&dev, 0x08, 1)? == [1],
        "a pending device read didn't end Disabled at the detach"
    );
    println!("[8] detached, re-attached, echo fine, pending read ended Disabled");

    let p = pattern(s.chunk);
    let t0 = Instant::now();
    let mut moved = 0;
    while moved < s.throughput_bytes {
        ensure!(echo.echo(&dev, &p)? == p, "throughput echo");
        moved += s.chunk;
    }
    let mbps = 2.0 * moved as f64 / t0.elapsed().as_secs_f64() / 1e6;
    println!("[9] bulk echo {} MiB: {mbps:.2} MB/s (both directions)", moved >> 20);
    ensure!(mbps >= s.min_mbps, "{mbps:.2} MB/s, want at least {}", s.min_mbps);

    vendor_out(&dev, 0x06, 0, 0, &[]).context("done")?;
    println!("[10] done");
    Ok(())
}

fn main() {
    let name = std::env::args().nth(1).unwrap_or_default();
    match run(&name) {
        Ok(()) => println!("ra-usb-host {name}: all checks passed"),
        Err(e) => {
            eprintln!("ra-usb-host {name}: FAILED: {e:#}");
            std::process::exit(1);
        }
    }
}
