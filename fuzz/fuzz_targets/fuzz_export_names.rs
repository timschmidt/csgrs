//! Check unit-cube exports with every lossy UTF-8 name, including the
//! empty string. See [`csgrs_fuzz::export::check_names`] for format rules.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    csgrs_fuzz::export::check_names(&String::from_utf8_lossy(bytes));
});
