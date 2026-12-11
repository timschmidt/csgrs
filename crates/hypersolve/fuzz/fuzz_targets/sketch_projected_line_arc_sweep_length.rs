//! Check projected clockwise major sweep lengths with a nonzero spatial height difference.
#![no_main]

#[path = "support/sketch_projected_line_arc_sweep_length.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
