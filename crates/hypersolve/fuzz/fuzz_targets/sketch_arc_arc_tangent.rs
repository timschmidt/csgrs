//! Check selected endpoint incidence, radial collinearity and branch for two positive-radius arcs.
#![no_main]

#[path = "support/sketch_arc_arc_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
