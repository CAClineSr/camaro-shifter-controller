//! Copies `memory.x` (63K FLASH + 1K CAL_FLASH @ 0x0800_FC00 + 20K RAM) into `OUT_DIR`
//! so `cortex-m-rt`'s `link.x` picks it up for the thumbv7m-none-eabi build.

#![allow(clippy::expect_used)]

use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR set by cargo"));
    let manifest_dir =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR set by cargo"));
    fs::copy(manifest_dir.join("memory.x"), out.join("memory.x")).expect("copy memory.x");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
}
