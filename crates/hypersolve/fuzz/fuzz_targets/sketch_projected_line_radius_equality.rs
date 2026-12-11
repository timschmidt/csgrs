//! Measure the XY projection of a spatial segment against a circle or arc
//! radius. Vary segment direction and endpoint heights, enlarge the radius,
//! and check the diagnostic for passing a scalar in place of a curve.
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_line_radius_equality.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
