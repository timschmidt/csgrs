//! Check drilled via transitions and fabrication decisions on integer board stacks.

#![no_main]

#[path = "../../tests/support/pcb_via_fabrication.rs"]
mod oracle;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
