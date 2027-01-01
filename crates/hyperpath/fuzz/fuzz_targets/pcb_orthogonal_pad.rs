//! Check notched-pad clearance and compare exact rectangle placements on odd and even grids.
//! The first 16 bytes select an L-shaped loop, trace and spacing rule.
//! Shorter inputs return before the invalid diagonal and gap checks.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "../../tests/support/pcb_orthogonal_pad.rs"]
mod oracle;
#[path = "../../tests/support/routing_inputs.rs"]
mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
