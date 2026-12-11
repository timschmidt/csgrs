//! Exercise oriented turns, opposite branches and invalid planar line references.
#![no_main]

#[path = "support/sketch_oriented_angle.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
