//! Vary horizontal and normal displacement independently in an XY frame.
//! The frame and squared distance residuals both vanish at distance |Δx|.
#![no_main]

#[path = "support/sketch_projected_distance.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
