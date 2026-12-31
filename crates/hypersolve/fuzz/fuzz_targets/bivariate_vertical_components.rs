//! Exercise vertical factors and their multiplicities alongside residual branches
//! in a bounded square, including a selected quintic root.
//!
//! The first five bytes select the factors and residual case. Shorter inputs return before
//! constructing a polynomial.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]
#[path = "support/vertical_components.rs"]
mod acceptance;
libfuzzer_sys::fuzz_target!(|data: &[u8]| acceptance::check(data));
