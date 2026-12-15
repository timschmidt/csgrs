//! Check diamond containment and compare two representations of a rectangle.

#![no_main]

#[path = "../../tests/support/pcb_convex_pad.rs"]
mod oracle;
#[path = "../../tests/support/pad_inputs.rs"]
mod pad_inputs;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
