//! Combine a positive rectangle with a translated, sampled 3–34 sided circle.
//! Translation X shares its first byte with the segment selector. After five
//! cyclic words the next byte selects union, rectangle minus polygon,
//! intersection or symmetric difference. Inputs are bounded by ±100.
//!
//! Require a certified rectangle. Circle construction, translation or the
//! selected Boolean may decline. Try finite profiles, triangulation and
//! unit extrusion on every completed result. Empty regions must complete
//! all three. These checks do not establish set equality.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs_fuzz::input::{at_least_tolerance, decode_real};

use csgrs::curve;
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
    let Ok(b) = curve::translated(
        &b,
        decode(&mut idx),
        decode(&mut idx),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified) else {
        return;
    };
    let op = match bytes[idx % bytes.len()] % 4 {
        0 => hypercurve::BooleanOp::Union,
        1 => hypercurve::BooleanOp::Difference,
        2 => hypercurve::BooleanOp::Intersection,
        _ => hypercurve::BooleanOp::Xor,
    };
    let session = csgrs::Csg::strict();
    if let Ok(outcome) = curve::boolean(&a, &b, op, session.context()) {
        let _ = csgrs_fuzz::profile::check_region(outcome, &session);
    }
});
