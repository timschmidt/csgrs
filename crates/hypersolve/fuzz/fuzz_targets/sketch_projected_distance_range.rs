//! Generate an inclusive window around |Δx|, with arbitrary normal displacement
//! and a lower bound clipped at zero. Zero slack exercises both equalities.
#![no_main]

#[path = "support/sketch_projected_distance_range.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
