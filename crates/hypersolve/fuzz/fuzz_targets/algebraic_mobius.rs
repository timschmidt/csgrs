//! Apply integer Möbius coefficients to an exactly witnessed integer root.
//! Require the singular-map or pole status, or the exact witness given by direct division.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "support/algebraic_mobius.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
