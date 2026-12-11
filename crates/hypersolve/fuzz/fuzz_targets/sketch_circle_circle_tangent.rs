//! Check isolated internal and external contacts, displaced centers and invalid circle handles.
#![no_main]

#[path = "support/sketch_circle_circle_tangent.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
