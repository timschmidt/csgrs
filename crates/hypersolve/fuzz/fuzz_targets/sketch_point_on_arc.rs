//! Check both closed endpoints of a translated quarter circle, its antipode and its center.
//!
//! The first 6 bytes are required. The next byte modulo four selects the start, end,
//! antipode or center. Omitting it selects the start.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
#[path = "support/sketch_point_on_arc.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.split_first_chunk() {
        workload::check(input);
    }
});
