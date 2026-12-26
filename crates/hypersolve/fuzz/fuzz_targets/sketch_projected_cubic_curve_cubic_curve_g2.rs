//! Replay projected cubic G2 packets against independent integer expectations.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

#[path = "support/projected_cubic_g2.rs"]
mod projected_cubic_g2;

fuzz_target!(|data: &[u8]| projected_cubic_g2::check_packet(data));
