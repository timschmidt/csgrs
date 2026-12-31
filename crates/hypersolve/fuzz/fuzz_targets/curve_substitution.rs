//! Check degree-one Bézier and clamped spline conversions in Cartesian and
//! homogeneous coordinates. For the rational parabola, clearing 1 + t in the
//! height equation gives the expected resultant t² − ht − h.
//!
//! The adapter requires 8 bytes for `[i16; 4]`. The locked array decoder then replaces the
//! last element from the next two bytes in little-endian order, filling missing bytes with
//! zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 4]) -> ()`")]
#![no_main]

#[path = "support/curve_substitution.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
