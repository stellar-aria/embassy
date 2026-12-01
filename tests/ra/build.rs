use std::path::PathBuf;
use std::{env, fs};

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());

    fs::write(out.join("memory.x"), include_bytes!("memory.x")).unwrap();
    fs::write(out.join("link_ram.x"), include_bytes!("../link_ram_cortex_m.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=../link_ram_cortex_m.x");
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink_ram.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    // The HAL's shared state, in SHARED.
    println!("cargo:rustc-link-arg-bins=-Tembassy-ra-shared.x");
    // clocks_dtcm_stack: stack at the top of the M85's DTCM (0x2000_0000, 128 KB).
    println!("cargo:rustc-link-arg-bin=clocks_dtcm_stack=--defsym=_stack_start=0x20020000");
}
