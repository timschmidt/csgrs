//! Check tangency on translated workplanes for a positive radius and nonzero projected line.
#![no_main]

#[path = "support/sketch_projected_line_circle_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
