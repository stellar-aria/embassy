//! The test mailbox between the two halves of a dual-core hardware test.
//!
//! It sits at a fixed address in SRAM outside both images (`MAILBOX`, 0x2218_1000): the M85
//! half clears it and asserts on it, the M33 half writes it. Both see the same physical SRAM.
#![no_std]

use core::sync::atomic::{AtomicU32, Ordering};

pub const ADDRESS: usize = 0x2218_1000;
/// Written to `magic` by an M33 image that is up.
pub const MAGIC_M33_ALIVE: u32 = 0x3333_A11E;

#[repr(C)]
pub struct Mailbox {
    pub magic: AtomicU32,
    /// The M33 bumps it at each checkpoint; the M85 may write it to step the M33 on.
    pub stage: AtomicU32,
    pub values: [AtomicU32; 16],
    /// Non-zero once the M33 has panicked: the line, and the file name's address and length
    /// (readable from the M85, which sees the same SRAM).
    pub panic_line: AtomicU32,
    pub panic_file_ptr: AtomicU32,
    pub panic_file_len: AtomicU32,
}

/// The mailbox. Both images reserve `MAILBOX` in their memory maps and never link anything there.
pub fn mailbox() -> &'static Mailbox {
    // Safety: ADDRESS is reserved SRAM, word aligned, and Mailbox is all atomics.
    unsafe { &*(ADDRESS as *const Mailbox) }
}

impl Mailbox {
    /// Zero every field (the M85 does this before starting the M33).
    pub fn clear(&self) {
        self.magic.store(0, Ordering::SeqCst);
        self.stage.store(0, Ordering::SeqCst);
        for v in &self.values {
            v.store(0, Ordering::SeqCst);
        }
        self.panic_line.store(0, Ordering::SeqCst);
        self.panic_file_ptr.store(0, Ordering::SeqCst);
        self.panic_file_len.store(0, Ordering::SeqCst);
    }

    /// The M33's panic location, if it panicked.
    pub fn panic_location(&self) -> Option<(&'static str, u32)> {
        let line = self.panic_line.load(Ordering::SeqCst);
        if line == 0 {
            return None;
        }
        let ptr = self.panic_file_ptr.load(Ordering::SeqCst) as *const u8;
        let len = self.panic_file_len.load(Ordering::SeqCst) as usize;
        // Safety: the M33 stored a &'static str from its own image, which stays in SRAM.
        let file = unsafe { core::str::from_utf8_unchecked(core::slice::from_raw_parts(ptr, len)) };
        Some((file, line))
    }

    pub fn value(&self, n: usize) -> u32 {
        self.values[n].load(Ordering::SeqCst)
    }

    pub fn set_value(&self, n: usize, v: u32) {
        self.values[n].store(v, Ordering::SeqCst)
    }

    pub fn set_stage(&self, n: u32) {
        self.stage.store(n, Ordering::SeqCst)
    }
}

/// Spin until the mailbox stage reaches `n`, `read_cycles` returning a free-running cycle count.
/// `Err(stage)` on timeout, or `Err(u32::MAX)` if the M33 panicked.
pub fn wait_stage(n: u32, timeout_cycles: u32, read_cycles: impl Fn() -> u32) -> Result<(), u32> {
    let m = mailbox();
    let start = read_cycles();
    loop {
        if m.panic_line.load(Ordering::SeqCst) != 0 {
            return Err(u32::MAX);
        }
        let s = m.stage.load(Ordering::SeqCst);
        if s >= n {
            return Ok(());
        }
        if read_cycles().wrapping_sub(start) > timeout_cycles {
            return Err(s);
        }
    }
}

#[cfg(feature = "panic-handler")]
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let m = mailbox();
    if let Some(loc) = info.location() {
        m.panic_file_ptr.store(loc.file().as_ptr() as u32, Ordering::SeqCst);
        m.panic_file_len.store(loc.file().len() as u32, Ordering::SeqCst);
        m.panic_line.store(loc.line().max(1), Ordering::SeqCst);
    } else {
        m.panic_line.store(u32::MAX, Ordering::SeqCst);
    }
    loop {
        core::hint::spin_loop();
    }
}
