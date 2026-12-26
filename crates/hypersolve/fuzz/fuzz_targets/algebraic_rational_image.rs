//! Check the pole diagnostic and completed integer-root images of linear rational
//! functions. Also exercise a direct rational image of the positive square root
//! of two with a quadratic denominator.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "support/algebraic_rational_image.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
