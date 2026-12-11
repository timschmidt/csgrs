//! Test arc contact after projecting the spatial cubic into the workplane.
#![no_main]

#[path = "support/sketch_projected_arc_cubic_curve_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
