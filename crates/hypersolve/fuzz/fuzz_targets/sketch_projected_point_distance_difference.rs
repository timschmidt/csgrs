//! Check projected point-pair differences, perturbed lengths and invalid operand types.
//!
//! The check uses the first 14 bytes. Shorter inputs return without building a sketch.
//! Trailing bytes are ignored.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

/// Acceptance assertions shared with deterministic replay of the same input.
#[path = "support/sketch_projected_point_distance_difference.rs"]
mod acceptance;

#[path = "support/sketch_replay.rs"]
mod sketch_replay;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        acceptance::check(input);
    }
});
