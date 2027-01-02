//! Checks endpoints, squared length and both midpoint coordinates after translating a
//! quarter-turned unit segment by each pair of eight Hyperreal structural
//! kinds. Reject certified inequality even for touching enclosures. Where
//! equality is undecided, overlap is only a consistency check. The fixed
//! cases run independently of the input bytes.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(_data: &[u8]) -> ()`")]
#![no_main]

use hypercurve::{LineSeg2, Point2, PredicatePolicy, Similarity2};
use hyperreal::{CertifiedRealEquality, Rational, Real, StructuralKind};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|_data: &[u8]| {
    // A rational enclosure endpoint and √2 are provably distinct even though
    // the endpoint belongs to both closed enclosures at this precision.
    let root = Real::from(2).sqrt().expect("positive radicand");
    let [lower, _] = root
        .certified_rational_interval(PredicatePolicy::MAX_REFINEMENT_PRECISION)
        .expect("finite root");
    assert!(!compatible_scalars(&root, &Real::new(lower)));

    let values = representative_values();
    for tx in &values {
        for ty in &values {
            let transform = Similarity2::try_from_real_affine(
                Real::zero(),
                -Real::one(),
                Real::one(),
                Real::zero(),
                tx.clone(),
                ty.clone(),
            )
            .expect("unit quarter-turn similarity");
            let source = LineSeg2::try_new(
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
            )
            .expect("nondegenerate line");
            let transformed = source
                .transform_similarity(&transform)
                .expect("similarity preserves lines");
            assert_compatible_points(transformed.start(), &Point2::new(tx.clone(), ty.clone()));
            assert_compatible_points(
                transformed.end(),
                &Point2::new(tx.clone(), ty + Real::one()),
            );
            assert!(compatible_scalars(
                &transformed.length_squared(),
                &Real::one()
            ));

            let half = Real::new(Rational::fraction(1, 2).expect("valid rational"));
            let midpoint = transformed
                .point_at(half.clone())
                .expect("line midpoint storage");
            assert_compatible_points(&midpoint, &Point2::new(tx.clone(), ty + half));
        }
    }
});

/// Checks each coordinate against its expected scalar at the maximum predicate refinement precision.
fn assert_compatible_points(left: &Point2, right: &Point2) {
    assert!(compatible_scalars(left.x(), right.x()));
    assert!(compatible_scalars(left.y(), right.y()));
}

/// Rejects certified inequality. When equality remains undecided, checks that
/// the two rational enclosures overlap at the predicate's precision limit.
fn compatible_scalars(left: &Real, right: &Real) -> bool {
    let precision = PredicatePolicy::MAX_REFINEMENT_PRECISION;
    match left.certified_eq_until(right, precision) {
        CertifiedRealEquality::Equal { .. } => return true,
        CertifiedRealEquality::NotEqual { .. } => return false,
        CertifiedRealEquality::Unknown { .. } => {}
    }
    let [left_lower, left_upper] = left
        .certified_rational_interval(precision)
        .expect("bounded left value");
    let [right_lower, right_upper] = right
        .certified_rational_interval(precision)
        .expect("bounded right value");
    left_lower <= right_upper && right_lower <= left_upper
}

/// Builds a fixed witness for each of eight structural kinds and checks that each retains its expected classification.
fn representative_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().expect("positive"),
        Real::new(Rational::new(3)).ln().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::ProductConstant,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}
