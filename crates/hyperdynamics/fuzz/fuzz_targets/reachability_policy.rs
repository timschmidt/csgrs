//! Fuzz finite-cover policy boundaries using analytic constant and affine-time fields.
#![no_main]

/// Decode eight input bytes and compare field evidence with integer expectations.
#[path = "../../tests/support/reachability_policy.rs"]
mod oracle;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|input: [u8; 8]| oracle::check(input));
