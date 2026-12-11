//! Check projected position and acceleration perturbations against the exact parametric C2 rows.
#![no_main]

#[path = "support/sketch_projected_cubic_curve_cubic_curve_c2.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
