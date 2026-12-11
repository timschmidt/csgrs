//! Check positive-radius incidence at varying heights in a translated XY frame.
#![no_main]

#[path = "support/sketch_projected_point_on_circle.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
