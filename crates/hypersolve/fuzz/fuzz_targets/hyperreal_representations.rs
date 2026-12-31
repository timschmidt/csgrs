//! Exercise 22 fixed Hyperreal representations and generated opaque graphs through Hypersolve.
//!
//! Five bytes select the pair stride, graph depth, graph operation, replay scale and pair
//! operation. Missing bytes default to zero. Even the empty input exercises every fixed
//! class.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

#[path = "support/hyperreal_representations.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| workload::check(data));
