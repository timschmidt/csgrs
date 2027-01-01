//! Check rounded footprints, sharp corners and exact disk limits.
//! The first 18 bytes determine a valid rounding radius, an axial trace and
//! disk controls. Shorter inputs return before any comparison.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "../../tests/support/pcb_rounded_rect_pad.rs"]
mod oracle;
#[path = "../../tests/support/pad_inputs.rs"]
mod pad_inputs;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
