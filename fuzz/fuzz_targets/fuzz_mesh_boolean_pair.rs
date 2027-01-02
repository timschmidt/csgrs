//! Combine a cube, octahedron or four-sided cylinder with a translated
//! cube, octahedron or rectangular prism. Empty input skips the case.
//! Positive rational dimensions require successful closed primitives.
//! The next selector chooses strict union, ordered difference, intersection
//! or XOR. A Boolean may decline. Check every completed mesh for unique
//! nondegenerate triangles and a certified receipt without assuming
//! manifold edge pairing. The second shape selector also contributes
//! the numerator byte of its X translation.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs::solid::{self, SolidExt};
use hyperlattice::Real;
use hyperlimit::PredicatePolicy;
use libfuzzer_sys::fuzz_target;

/// Smallest positive size, exactly one millionth in model units.
fn tolerance() -> Real {
    (Real::one() / Real::from(1_000_000_u64)).expect("one million is nonzero")
}

/// Replace a zero or smaller decoded magnitude with the fixture floor.
fn at_least_tolerance(value: Real) -> Real {
    let tolerance = tolerance();
    hyperlimit::real_max(&value, &tolerance, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

/// Read two cyclic bytes from nonempty input. Mix in the low byte of
/// each cursor position before reducing to a numerator from −16 to 16
/// and a denominator from 1 to 8. No floating-point conversion occurs.
fn decode_real(bytes: &[u8], idx: &mut usize) -> Real {
    let numerator_byte =
        bytes[*idx % bytes.len()].wrapping_add(idx.to_le_bytes()[0].wrapping_mul(37));
    *idx += 1;
    let denominator_byte =
        bytes[*idx % bytes.len()].wrapping_add(idx.to_le_bytes()[0].wrapping_mul(53));
    *idx += 1;
    let numerator = i16::from(numerator_byte % 33) - 16;
    let denominator = u16::from(denominator_byte % 8) + 1;
    (Real::from(numerator) / Real::from(denominator)).expect("denominator is positive")
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.is_empty() {
        return;
    }
    let mut idx = 0usize;
    let size_a = at_least_tolerance(decode_real(bytes, &mut idx).abs());
    let size_b = at_least_tolerance(decode_real(bytes, &mut idx).abs());
    let segments = 4;
    idx += 1;
    let a = match bytes[idx % bytes.len()] % 3 {
        0 => solid::cube(size_a.clone()).expect("valid primitive fixture"),
        1 => solid::octahedron(size_a.clone()).expect("valid primitive fixture"),
        _ => solid::cylinder(size_a.clone(), size_b.clone(), segments)
            .expect("valid primitive fixture"),
    };
    idx += 1;
    let b = match bytes[idx % bytes.len()] % 3 {
        0 => solid::cube(size_b.clone()).expect("valid primitive fixture"),
        1 => solid::octahedron(size_b.clone()).expect("valid primitive fixture"),
        _ => csgrs_fuzz::rectangular_prism(size_b, size_a),
    }
    .translated(
        decode_real(bytes, &mut idx),
        decode_real(bytes, &mut idx),
        decode_real(bytes, &mut idx),
    )
    .expect("finite rational translation of valid indexed geometry");
    assert!(!a.triangles.is_empty() && !b.triangles.is_empty());
    csgrs_fuzz::validate_triangle_mesh(&a, true);
    csgrs_fuzz::validate_triangle_mesh(&b, true);
    let op = match bytes[idx % bytes.len()] % 4 {
        0 => hypermesh::BooleanOp::Union,
        1 => hypermesh::BooleanOp::Difference,
        2 => hypermesh::BooleanOp::Intersection,
        _ => hypermesh::BooleanOp::SymmetricDifference,
    };
    let session = csgrs::Csg::strict();
    if let Ok(outcome) = solid::boolean_with_context(&a, &b, op, session.context()) {
        let result = csgrs_fuzz::checked_mesh(outcome, &session);
        csgrs_fuzz::validate_triangle_mesh(&result, false);
    }
});
