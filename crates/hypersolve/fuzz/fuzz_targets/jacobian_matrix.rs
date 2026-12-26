//! Fuzz fixed-size Jacobian projection using the bounded polynomial oracle.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]
/// Decode the input and compare the projected matrix with analytic partials.
#[path = "support/jacobian_matrix.rs"]
mod acceptance;
libfuzzer_sys::fuzz_target!(|data: &[u8]| acceptance::check(data));
