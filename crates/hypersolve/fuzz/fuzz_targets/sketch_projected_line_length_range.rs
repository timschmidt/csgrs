//! Bound the projected length of an inclined spatial segment on a translated
//! XY plane. Vary slack down to zero and clip the lower length at zero.
//!
//! The check uses the first 14 bytes. Shorter inputs return without building a sketch.
//! Trailing bytes are ignored.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/sketch_range.rs"]
mod sketch_range;
#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_projected_line_length_range.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
