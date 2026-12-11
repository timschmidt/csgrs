//! Compare a projected spatial cubic and line under independent heights and check invalid endpoint branches.
#![no_main]

#[path = "support/sketch_projected_cubic_curve_line_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
