//! Project a spatial point onto a planar cubic in a translated XY frame.
//! Equally spaced controls give the independent oracle A + 3tD, including
//! integer parameters outside the unit interval. Perturb U or V separately.
//!
//! The check uses the first 18 bytes. Shorter inputs return without building a sketch.
//! Trailing bytes are ignored.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_point_on_cubic.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
