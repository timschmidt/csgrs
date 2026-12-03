//! Exercise vertical factors and their multiplicities alongside residual branches
//! in a bounded square, including a selected quintic root.
#![no_main]
#[path = "support/vertical_components.rs"]
mod acceptance;
libfuzzer_sys::fuzz_target!(|data: &[u8]| acceptance::check(data));
