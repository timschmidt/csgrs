//! Check clockwise major sweeps between perpendicular radii against three quarters of a turn.
#![no_main]

#[path = "support/sketch_line_arc_sweep_length.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
