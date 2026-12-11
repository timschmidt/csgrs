//! Check unsigned projected distances for horizontal supports and spatially displaced queries.
//! The query may project beyond either endpoint. Replay includes the strict support and unsigned distance guards.
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_point_line_distance.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
