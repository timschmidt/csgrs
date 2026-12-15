//! Check exact side choices, route length and closed-disc contact for one to eight bumps.
#![no_main]

#[path = "../../tests/support/routing_keepout.rs"]
mod oracle;
#[path = "../../tests/support/routing_inputs.rs"]
pub mod routing_inputs;

libfuzzer_sys::fuzz_target!(|data: &[u8]| oracle::check(data));
