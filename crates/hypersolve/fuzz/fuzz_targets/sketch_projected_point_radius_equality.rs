//! Compare XY separation of two spatial points at independent heights with
//! a circle or arc radius. Reverse the horizontal displacement, increase the
//! expected radius, or substitute its distance handle for the curve.
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_point_radius_equality.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
