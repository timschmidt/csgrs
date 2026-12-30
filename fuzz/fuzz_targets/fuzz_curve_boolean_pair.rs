//! Combine a positive rectangle with a translated, sampled 3–34 sided circle.
//! Translation X shares its first byte with the segment selector. After five
//! cyclic words the next byte selects union, rectangle minus polygon,
//! intersection or symmetric difference. Inputs are bounded by ±100.
//!
//! Strict construction, translation, Boolean or finite export may decline.
//! The rectangle must succeed. For a successful export check the coordinates
//! of all rings. Empty output passes without an assertion about set equality.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

#[path = "support/curve_profiles.rs"]
/// Inspect material and hole coordinates on successful finite export.
mod curve_profiles;

use csgrs_fuzz::input::{at_least_tolerance, decode_real};
use curve_profiles::assert_curve_finite;

use csgrs::curve;
use hyperlattice::Real;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if bytes.is_empty() {
        return;
    }
    let decode = |idx: &mut usize| decode_real(bytes, idx, 100.0);
    let mut idx = 0usize;
    let a = curve::rectangle(
        at_least_tolerance(decode(&mut idx).abs()),
        at_least_tolerance(decode(&mut idx).abs()),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .expect("valid planar fixture");
    let Ok(b) = curve::circle(
        at_least_tolerance(decode(&mut idx).abs()),
        (bytes[idx % bytes.len()] as usize % 32) + 3,
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified) else {
        return;
    };
    let Ok(b) = b.transform_affine(
        &Real::one(),
        &Real::zero(),
        &Real::zero(),
        &Real::one(),
        &decode(&mut idx),
        &decode(&mut idx),
    ) else {
        return;
    };
    let result = match bytes[idx % bytes.len()] % 4 {
        0 => a.boolean_region(&b, hypercurve::BooleanOp::Union),
        1 => a.boolean_region(&b, hypercurve::BooleanOp::Difference),
        2 => a.boolean_region(&b, hypercurve::BooleanOp::Intersection),
        _ => a.boolean_region(&b, hypercurve::BooleanOp::Xor),
    };
    if let Ok(result) = result {
        assert_curve_finite(&result, csgrs::GeometryContext::STRICT);
    }
});
