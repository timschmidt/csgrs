//! Check unit-cube exports with every lossy UTF-8 name, including the
//! empty string. See [`csgrs_fuzz::export::check_names`] for format rules.

#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    csgrs_fuzz::export::check_names(&String::from_utf8_lossy(bytes));
});
