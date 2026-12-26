//! Decode eight-byte packets into factored systems and compare the three box certifiers with the integer oracle.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: [u8; 8]) -> ()`")]
#![no_main]
#[path = "../../../hypersolve/tests/support/krawczyk_oracle.rs"]
mod oracle;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|input: [u8; 8]| oracle::check(input));
