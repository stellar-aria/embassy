//! Host side of the embassy-ra USB hardware tests: waits for the test device (VID 0xC0DE) that
//! `tests/ra/src/usb_echo.rs` runs, and checks enumeration, control and bulk transfers, halts, the
//! interrupt endpoint and a detach/re-attach. Run through `tests/ra/run-usb.sh <firmware> <set>`.
//!
//! Check sets: `usb_fs` (USBFS on J11), `usb_fs_ep0_8` (the same with an 8-byte endpoint 0),
//! `usb_hs` (USBHS at high speed on J7), `usb_hs_fs` (USBHS held to full speed).

mod iso;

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
    /// Endpoint 0's packet size.
    ep0: usize,
    mps: usize,
    /// Isochronous packet size, and the share of iso packets that must arrive (iso has no
    /// retries: a packet the device can't fill or take in its (micro)frame is gone).
    iso_mps: usize,
    iso_min: f64,
    echo_lens: &'static [usize],
    throughput_bytes: usize,
    chunk: usize,
    min_mbps: f64,
}

fn set(name: &str) -> Result<Set> {
    Ok(match name {
        "usb_fs" | "usb_fs_ep0_8" => Set {
            pid: if name == "usb_fs" { 0xCAFE } else { 0xCAFD },
            product: if name == "usb_fs" { "usb_fs" } else { "usb_fs_ep0_8" },
            speed: Speed::Full,
            ep0: if name == "usb_fs" { 64 } else { 8 },
            mps: 64,
            iso_mps: 192,
            iso_min: 1.0,
            echo_lens: &[0, 1, 63, 64, 65, 128, 4095, 4096],
            throughput_bytes: 1 << 20,
            chunk: 4096,
            min_mbps: 0.3,
        },
        "usb_hs" => Set {
            pid: 0xCAFF,
            product: "usb_hs",
            speed: Speed::High,
            ep0: 64,
            mps: 512,
            iso_mps: 1024,
            iso_min: 0.9,
            echo_lens: &[0, 1, 511, 512, 513, 1024, 4095, 4096, 65536],
            throughput_bytes: 16 << 20,
            chunk: 65536,
            min_mbps: 9.1,
        },
        "usb_hs_fs" => Set {
            pid: 0xCAFF,
            product: "usb_hs",
            speed: Speed::Full,
            ep0: 64,
            mps: 64,
            iso_mps: 512,
            iso_min: 1.0,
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
    vendor_in_within(dev, request, length, T)
}

fn vendor_in_within(dev: &Device, request: u8, length: u16, within: Duration) -> Result<Vec<u8>, TransferError> {
    dev.control_in(
        ControlIn {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request,
            value: 0,
            index: 0,
            length,
        },
        within,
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
        self.send(dev, data)?;
        let n = data.len();
        let want = (n / self.mps + 1) * self.mps;
        self.inp.submit(self.inp.allocate(want));
        let c = self
            .inp
            .wait_next_complete(T)
            .ok_or_else(|| anyhow!("bulk IN timed out"))?;
        c.status.context("bulk IN")?;
        Ok(c.buffer.to_vec())
    }

    /// Announce and send `data`, without reading the echo.
    fn send(&mut self, dev: &Device, data: &[u8]) -> Result<()> {
        let n = data.len();
        vendor_out(dev, 0x07, n as u16, (n >> 16) as u16, &[]).context("announce")?;
        self.out.submit(data.to_vec().into());
        let c = self
            .out
            .wait_next_complete(T)
            .ok_or_else(|| anyhow!("bulk OUT timed out"))?;
        c.status.context("bulk OUT")?;
        Ok(())
    }

    /// Read the echo of `n` bytes one packet-sized transfer at a time (a host read smaller than
    /// what the device sends).
    fn read_in_packets(&mut self, n: usize) -> Result<Vec<u8>> {
        let mut got = Vec::new();
        loop {
            self.inp.submit(self.inp.allocate(self.mps));
            let c = self
                .inp
                .wait_next_complete(T)
                .ok_or_else(|| anyhow!("bulk IN timed out"))?;
            c.status.context("bulk IN")?;
            got.extend_from_slice(&c.buffer);
            if c.buffer.len() < self.mps {
                break;
            }
        }
        ensure!(got.len() == n, "read {} of {n} bytes", got.len());
        Ok(got)
    }
}

fn set_halt(dev: &Device, ep: u16) -> Result<()> {
    dev.control_out(
        ControlOut {
            control_type: ControlType::Standard,
            recipient: Recipient::Endpoint,
            request: 0x03,
            value: 0,
            index: ep,
            data: &[],
        },
        T,
    )
    .wait()
    .context("SET_FEATURE halt")
}

fn resets(dev: &Device) -> Result<u32> {
    let b = vendor_in(dev, 0x0B, 4).context("reset count")?;
    Ok(u32::from_le_bytes(b[..4].try_into()?))
}

/// Isochronous IN and OUT on interface 1, alternate setting 1, endpoint 3.
fn iso_checks(info: &DeviceInfo, dev: &Device, s: &Set) -> Result<String> {
    const N: usize = 64;
    let d = iso::IsoDevice::open(info.busnum(), info.device_address(), 1, 1)?;
    // IN: full packets carry consecutive sequence numbers and the pattern; empty ones are
    // (micro)frames the device hadn't refilled in time.
    let mut buf = vec![0u8; N * s.iso_mps];
    let pk = d.transfer::<N>(0x83, s.iso_mps, &mut buf)?;
    let mut full = 0;
    let mut last: Option<u32> = None;
    for (i, &(status, len)) in pk.iter().enumerate() {
        ensure!(status == 0, "iso IN packet {i}: status {status}");
        if len == 0 {
            continue;
        }
        ensure!(len == s.iso_mps, "iso IN packet {i}: {len} bytes");
        let p = &buf[i * s.iso_mps..][..len];
        let seq = u32::from_le_bytes(p[..4].try_into()?);
        ensure!(p == iso::packet(seq, len), "iso IN packet {i}: corrupt");
        if let Some(l) = last {
            ensure!(seq == l.wrapping_add(1), "iso IN packet {i}: seq {seq} after {l}");
        }
        last = Some(seq);
        full += 1;
    }
    ensure!(
        full as f64 >= s.iso_min * N as f64,
        "iso IN: {full} of {N} packets full"
    );
    // OUT: the device checks each packet and counts.
    vendor_out(dev, 0x0E, 0, 0, &[]).context("iso count reset")?;
    let mut out: Vec<u8> = (0..N as u32).flat_map(|q| iso::packet(q, s.iso_mps)).collect();
    let pk = d.transfer::<N>(0x03, s.iso_mps, &mut out)?;
    for (i, &(status, len)) in pk.iter().enumerate() {
        ensure!(
            status == 0 && len == s.iso_mps,
            "iso OUT packet {i}: status {status}, {len} bytes"
        );
    }
    std::thread::sleep(Duration::from_millis(20));
    let c = vendor_in(dev, 0x0D, 8).context("iso counts")?;
    let good = u32::from_le_bytes(c[..4].try_into()?);
    let bad = u32::from_le_bytes(c[4..8].try_into()?);
    ensure!(bad == 0, "iso OUT: {bad} corrupt packets");
    ensure!(
        good as f64 >= s.iso_min * N as f64,
        "iso OUT: {good} of {N} packets arrived"
    );
    Ok(format!(
        "iso IN {full}/{N} full, OUT {good}/{N} good, {} B packets",
        s.iso_mps
    ))
}

fn pattern(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 7 + n) as u8).collect()
}

fn open(s: &Set) -> Result<(DeviceInfo, Device, Interface, Echo)> {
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
    Ok((info, dev, iface, echo))
}

fn run(name: &str) -> Result<()> {
    let s = set(name)?;
    let (info, dev, iface, mut echo) = open(&s)?;
    println!(
        "[1] enumerated {VID:04x}:{:04x} at {:?}, EP0 {} B",
        s.pid, s.speed, s.ep0
    );

    let mut lens = vec![
        0u16,
        1,
        s.ep0 as u16 - 1,
        s.ep0 as u16,
        s.ep0 as u16 + 1,
        63,
        64,
        65,
        200,
    ];
    lens.sort();
    lens.dedup();
    for &n in &lens {
        let d = vendor_in(&dev, 0x01, n).with_context(|| format!("control IN {n}"))?;
        ensure!(
            d == (0..n).map(|i| i as u8).collect::<Vec<_>>(),
            "control IN {n}: {d:?}"
        );
    }
    println!("[2] control IN {lens:?}");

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

    // The device answers 0x09 only after 300 ms; the host gives up at 100 ms and sends new
    // requests, which must get their own data, not the abandoned reply.
    ensure!(
        vendor_in_within(&dev, 0x09, 200, Duration::from_millis(100)).is_err(),
        "the slow request didn't time out"
    );
    for n in [200u16, 4, 0, 64] {
        let d = vendor_in(&dev, 0x01, n).with_context(|| format!("control IN {n} after an abandoned one"))?;
        ensure!(
            d == (0..n).map(|i| i as u8).collect::<Vec<_>>(),
            "control IN {n} after an abandoned one: {d:?}"
        );
    }
    println!("[5] abandoned control IN, new requests fine after");

    for _ in 0..2 {
        let d = vendor_in(&dev, 0x0C, 200).context("short control IN")?;
        ensure!(
            d == (0..64).map(|i| i as u8).collect::<Vec<_>>(),
            "short control IN: {} bytes",
            d.len()
        );
    }
    ensure!(vendor_in(&dev, 0x01, 4)? == [0, 1, 2, 3], "EP0 after a short reply");
    println!("[6] control IN 64 of 200 bytes (ZLP-terminated)");

    for &n in s.echo_lens {
        let p = pattern(n);
        let back = echo.echo(&dev, &p).with_context(|| format!("echo {n}"))?;
        ensure!(back == p, "echo {n}: got {} bytes", back.len());
    }
    println!("[7] bulk echo {:?}", s.echo_lens);

    let n = 3 * s.mps + 5;
    let p = pattern(n);
    echo.send(&dev, &p)?;
    ensure!(echo.read_in_packets(n)? == p, "echo read in packets");
    println!("[8] bulk echo {n} B read one packet at a time");

    // SET_FEATURE(ENDPOINT_HALT) on EP1 OUT, a stalled transfer, CLEAR_FEATURE, and on.
    set_halt(&dev, 0x01)?;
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
    ensure!(echo.echo(&dev, &p)? == p, "echo after clearing the OUT halt");
    println!("[9] OUT halt set, stalled, cleared, echo fine");

    set_halt(&dev, 0x81)?;
    echo.inp.submit(echo.inp.allocate(s.mps));
    let c = echo
        .inp
        .wait_next_complete(T)
        .ok_or_else(|| anyhow!("halted IN timed out"))?;
    ensure!(
        matches!(c.status, Err(TransferError::Stall)),
        "halted IN: {:?}",
        c.status
    );
    echo.inp.clear_halt().wait().context("clear IN halt")?;
    let p = pattern(s.mps + 7);
    ensure!(echo.echo(&dev, &p)? == p, "echo after clearing the IN halt");
    println!("[10] IN halt set, stalled, cleared, echo fine");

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
    println!("[11] interrupt IN counter rising");

    println!("[12] {}", iso_checks(&info, &dev, &s)?);

    vendor_out(&dev, 0x05, 0, 0, &[]).context("detach request")?;
    drop((echo, ep_int, iface, dev));
    wait_for(s.pid, false, Duration::from_secs(2))?;
    let (_info, dev, iface, mut echo) = open(&s)?;
    let p = pattern(s.mps + 3);
    ensure!(echo.echo(&dev, &p)? == p, "echo after re-attaching");
    ensure!(
        vendor_in(&dev, 0x08, 1)? == [1],
        "a pending device read didn't end Disabled at the detach"
    );
    println!("[13] detached, re-attached, echo fine, pending read ended Disabled");

    // A port reset while the device waits for the rest of an announced echo.
    let before = resets(&dev)?;
    vendor_out(&dev, 0x07, 4096, 0, &[]).context("announce")?;
    echo.out.submit(pattern(s.mps).into());
    let c = echo
        .out
        .wait_next_complete(T)
        .ok_or_else(|| anyhow!("partial OUT timed out"))?;
    c.status.context("partial OUT")?;
    dev.reset().wait().context("port reset")?;
    drop((echo, iface, dev));
    std::thread::sleep(Duration::from_millis(200));
    let (_info, dev, _iface, mut echo) = open(&s)?;
    let after = resets(&dev)?;
    ensure!(after > before, "resets {before} → {after}: the port reset wasn't seen");
    let p = pattern(2 * s.mps + 1);
    ensure!(echo.echo(&dev, &p)? == p, "echo after the port reset");
    println!("[14] port reset mid-transfer seen ({before} → {after}), echo fine after");

    let p = pattern(s.chunk);
    let t0 = Instant::now();
    let mut moved = 0;
    while moved < s.throughput_bytes {
        ensure!(echo.echo(&dev, &p)? == p, "throughput echo");
        moved += s.chunk;
    }
    let mbps = 2.0 * moved as f64 / t0.elapsed().as_secs_f64() / 1e6;
    println!("[15] bulk echo {} MiB: {mbps:.2} MB/s (both directions)", moved >> 20);
    ensure!(mbps >= s.min_mbps, "{mbps:.2} MB/s, want at least {}", s.min_mbps);

    vendor_out(&dev, 0x06, 0, 0, &[]).context("done")?;
    println!("[16] done");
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
