//! Feed arbitrary bytes to the bounded stack in [`csgrs_fuzz::program`].
//! Empty input performs no work. Only completed operations publish meshes.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    csgrs_fuzz::program::run(bytes);
});
