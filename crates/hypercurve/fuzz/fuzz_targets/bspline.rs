//! Check native Bézier spans and exact knot insertion and removal on
//! clamped splines. An even first byte selects nine bytes for a quadratic,
//! an odd one eleven for a cubic. Require completion for positive weights.
//! Signed homogeneous weights may give poles and typed errors.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

/// Share both the byte layout and the knot round trip with deterministic tests.
#[path = "../../tests/support/spline_bytes.rs"]
mod spline_bytes;

use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let _ = spline_bytes::check_splines(data);
});
