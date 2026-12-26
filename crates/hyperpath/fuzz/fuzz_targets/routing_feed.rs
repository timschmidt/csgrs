//! Replay exact feed, corner, ramp and polynomial hodograph witnesses from eight bytes.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "../../tests/support/routing_feed.rs"]
mod oracle;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
