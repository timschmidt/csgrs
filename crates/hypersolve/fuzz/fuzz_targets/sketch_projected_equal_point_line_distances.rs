//! Compare two projected supporting-line distances with independent spatial heights.
//! Both horizontal support lengths are positive. Independently varied heights disappear on projection.
//!
//! The check uses the first 16 bytes. Shorter inputs return without building a sketch.
//! Trailing bytes are ignored.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_equal_point_line_distances.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
