//! Check both planar Bézier incidence residuals on equally spaced integer
//! controls. The independently constructed point A + 3tD also exercises
//! the polynomial extension for integer t outside the unit interval.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 5]) -> ()`")]
#![no_main]

#[path = "support/sketch_point_on_cubic.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
