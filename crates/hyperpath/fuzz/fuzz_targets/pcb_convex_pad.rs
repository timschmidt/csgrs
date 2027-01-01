//! Check diamond containment and compare two representations of a rectangle.
//! An 18-byte prefix selects the diamond, trace and rectangular control.
//! Shorter inputs return before checking containment or spacing.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "../../tests/support/pcb_convex_pad.rs"]
mod oracle;
#[path = "../../tests/support/pad_inputs.rs"]
mod pad_inputs;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
