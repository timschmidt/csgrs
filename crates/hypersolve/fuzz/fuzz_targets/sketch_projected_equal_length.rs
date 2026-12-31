//! Compare two translated segments with identical XY displacement while varying
//! their changes in height. Both projected lengths agree, even
//! when their spatial lengths differ.
//!
//! The first 18 bytes are required. Two more bytes give the second normal displacement as a
//! little-endian signed integer. Without both bytes it is the negative of the first
//! displacement.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/sketch_projected_equal_length.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.split_first_chunk() {
        workload::check(input);
    }
});
