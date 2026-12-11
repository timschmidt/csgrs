//! Check the exact length of translated semicircles with positive integer radii.
#![no_main]

#[path = "support/sketch_line_arc_length.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
