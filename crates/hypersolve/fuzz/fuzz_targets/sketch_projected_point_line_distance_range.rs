//! Replay inclusive lower and upper bounds for a projected supporting-line distance.
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_point_line_distance_range.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
