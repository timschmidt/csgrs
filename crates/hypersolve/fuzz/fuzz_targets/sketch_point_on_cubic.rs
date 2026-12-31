//! Check both planar Bézier incidence residuals on equally spaced integer
//! controls. The independently constructed point A + 3tD also exercises
//! the polynomial extension for integer t outside the unit interval.
//!
//! The adapter requires 10 bytes for `[i16; 5]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "support/sketch_point_on_cubic.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
