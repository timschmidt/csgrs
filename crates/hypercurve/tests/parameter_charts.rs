//! Verify selected-root identity, certified chart changes and authored restriction traversal.

/// Exact ratio literals for the chart witnesses.
#[macro_use]
#[path = "../src/test_macros.rs"]
mod test_macros;

use std::cmp::Ordering;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, CurveCertainty,
};
use hyperreal::Real;

/// Select the root of 32t⁵ − 2t − 1 in the unit interval.
fn root() -> BezierParameter2 {
    BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(
                [-1, -2, 0, 0, 0, 32].map(Real::from).to_vec(),
            )
            .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap(),
    )
}

/// Repeatedly reverse and restore the chart, keeping the same selected nonscalar root.
#[test]
fn affine_charts_retain_selected_root_identity_and_orientation() {
    let original = root();
    assert!(original.scalar().is_none());
    let mut replayed = original.clone();
    for _ in 0..64 {
        let mapped = replayed
            .affine_image(&Real::from(-4), &Real::from(9))
            .unwrap();
        assert!(mapped.scalar().is_none());
        assert_eq!(
            mapped
                .cmp_by_refinement(&BezierParameter2::Exact(Real::from(6)))
                .unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            mapped
                .cmp_by_refinement(&BezierParameter2::Exact(Real::from(7)))
                .unwrap(),
            Ordering::Less
        );
        replayed = mapped.affine_image(&r!(-1 / 4), &r!(9 / 4)).unwrap();
        assert_eq!(
            original.cmp_by_refinement(&replayed).unwrap(),
            Ordering::Equal
        );
        assert!(replayed.scalar().is_none());
    }
}

/// A zero scale collapses the chart. An unresolved sign cannot prove
/// orientation. Both policies retain the distinct diagnostics and neither
/// rejection requires an approximate terminal.
#[test]
fn affine_charts_require_certified_nonzero_scale_even_in_a_provisional_scope() {
    use hypercurve::{CurveError, CurveOperation2, ExactCurveError, UncertaintyReason};
    let parameter = root();
    let tiny: Real = "1e-2000".parse().unwrap();
    let scale =
        (Real::pi() + Real::from(2) * &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
    for (factor, collapses) in [(Real::zero(), true), (scale, false)] {
        let query = || parameter.affine_image(&factor, &Real::one());
        let strict = query().unwrap_err();
        let attempted = hypercurve::provisional(query);
        assert_eq!(attempted.certainty(), CurveCertainty::Certified);
        assert_eq!(attempted.into_unverified().unwrap_err(), strict);
        assert_eq!(strict.operation(), CurveOperation2::Evaluation);
        if collapses {
            assert!(matches!(
                strict,
                ExactCurveError::Invalid {
                    cause: CurveError::InvalidBezierRange,
                    ..
                }
            ));
        } else {
            assert!(matches!(strict, ExactCurveError::Blocked(blocker)
                if blocker.reason() == UncertaintyReason::RealSign));
        }
    }
}

/// Transport the known rational value of a linear root through an affine map.
#[test]
fn affine_charts_preserve_an_already_learned_scalar_witness() {
    let root = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![Real::from(-1), Real::from(3)])
            .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    assert_eq!(root.represented_exact_point().unwrap(), Some(r!(1 / 3)));
    let mapped = BezierParameter2::Algebraic(root)
        .affine_image(&Real::from(3), &Real::from(2))
        .unwrap();
    assert_eq!(mapped.scalar(), Some(&Real::from(3)));
}

/// Rebuild a projective image from its root and chart, and reject an identically zero denominator.
#[test]
fn projective_source_evidence_replays_without_refinement_history() {
    let original = root();
    let mapped = original
        .projective_image(&[Real::one(), Real::one()], &[Real::from(2), Real::one()])
        .unwrap()
        .affine_image(&Real::from(-3), &Real::from(5))
        .unwrap();
    let BezierParameter2::Algebraic(mapped_root) = &mapped else {
        panic!("selected image");
    };
    let (source, numerator, denominator) = mapped_root.source_chart().unwrap();
    assert!(source.source_chart().is_none());
    let replayed_source = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(source.polynomial().coefficients().to_vec())
            .unwrap(),
        BezierParameterInterval::try_new(
            source.interval().start().clone(),
            source.interval().end().clone(),
        )
        .unwrap(),
    )
    .unwrap();
    let replayed = BezierParameter2::Algebraic(replayed_source)
        .projective_image(numerator, denominator)
        .unwrap();
    assert_eq!(
        mapped.cmp_by_refinement(&replayed).unwrap(),
        Ordering::Equal
    );
    assert!(mapped.scalar().is_none());
    assert!(replayed.scalar().is_none());
    let pole = hypercurve::provisional(|| {
        original.projective_image(&[Real::zero(), Real::one()], &[Real::zero(), Real::zero()])
    });
    assert_eq!(pole.certainty(), CurveCertainty::Certified);
    assert!(matches!(
        pole.into_unverified(),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if blocker.reason() == hypercurve::UncertaintyReason::Boundary
    ));
}

/// The constant quotient 2(t−1/2)/(t−1/2) has an excluded parameter at 1/2.
/// Check the original denominator before accepting the constant image, even
/// when a selected parameter already has a rational scalar witness.
#[test]
fn a_constant_projective_image_preserves_its_original_pole() {
    let selected = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![Real::from(-1), Real::from(2)])
            .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    assert_eq!(selected.represented_exact_point().unwrap(), Some(r!(1 / 2)));
    let chart = |parameter: &BezierParameter2| {
        parameter.projective_image(&[Real::from(-1), Real::from(2)], &[r!(-1 / 2), Real::one()])
    };
    for pole in [
        BezierParameter2::Exact(r!(1 / 2)),
        BezierParameter2::Algebraic(selected),
    ] {
        assert!(matches!(
            chart(&pole),
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::Boundary
        ));
    }
    for point in [r!(1 / 4), r!(3 / 4)] {
        assert_eq!(
            chart(&BezierParameter2::Exact(point)).unwrap().scalar(),
            Some(&Real::from(2))
        );
    }
}

/// Recover the authored source and ascending interval from a reversed trimmed line.
#[test]
fn authored_restrictions_preserve_scalar_charts_and_reversed_traversal() {
    use hypercurve::{Curve2, CurveParameter2, CurveParameterRange2, LineSeg2, Point2};
    let source = Curve2::try_from(
        LineSeg2::try_new(
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(Real::from(4), Real::zero()),
        )
        .unwrap(),
    )
    .unwrap();
    assert!(source.source_restriction().is_none());
    let quarter = r!(1 / 4);
    let half = r!(1 / 2);
    let restricted = source
        .restrict_source(
            CurveParameterRange2::try_new(
                CurveParameter2::from(quarter.clone()),
                CurveParameter2::from(half.clone()),
            )
            .unwrap(),
        )
        .unwrap();
    assert!(restricted.geometry().is_none());
    let (forward_source, forward_range, reverse) = restricted.source_restriction().unwrap();
    assert_eq!(forward_source, &source);
    assert!(!reverse);
    assert_eq!(forward_range.start().scalar(), Some(&quarter));
    assert_eq!(forward_range.end().scalar(), Some(&half));
    assert!(
        matches!(restricted.native_bezier_fragments(), Err(hypercurve::ExactCurveError::Blocked(blocker)) if blocker.reason() == hypercurve::UncertaintyReason::Unsupported)
    );
    assert_eq!(
        restricted
            .parameter_domain()
            .start()
            .compare(&quarter.into())
            .unwrap(),
        Ordering::Equal
    );
    let reversed = restricted.reversed().unwrap();
    assert_eq!(
        reversed
            .parameter_endpoints()
            .0
            .compare(&half.into())
            .unwrap(),
        Ordering::Equal
    );
    let (retained, range, direction) = reversed.source_restriction().unwrap();
    assert_eq!(retained, &source);
    assert!(direction);
    let restored = retained
        .restrict_source(range.clone())
        .unwrap()
        .reversed()
        .unwrap();
    assert!(restored.start().coincides_with(&reversed.start()).unwrap());
    assert!(restored.end().coincides_with(&reversed.end()).unwrap());
}

/// The public rational subcurve retains both requested root parameters. Splitting its
/// forward or reversed image keeps the untouched outer expressions and one shared seam.
#[test]
fn nested_rational_subdivision_preserves_the_authored_root_parameters() {
    use hypercurve::{Point2, RationalBezier2};
    let source = RationalBezier2::try_new(
        vec![
            Point2::from_values(0, 0),
            Point2::from_values(1, 1),
            Point2::from_values(2, 0),
        ],
        vec![Real::one(), Real::from(2), Real::one()],
    )
    .unwrap();
    let start = (Real::one() + Real::from(2).sqrt().unwrap()) * r!(1 / 8);
    let end = (Real::from(2) + Real::from(3).sqrt().unwrap()) * r!(1 / 4);
    let trim = source.subcurve_between_exact(&start, &end).unwrap();
    let bounds = trim.source_parameter_range();
    assert_eq!(bounds.start(), &start);
    assert_eq!(bounds.end(), &end);
    for (curve, first, last) in [
        (trim.clone(), &start, &end),
        (trim.reversed().unwrap(), &end, &start),
    ] {
        let expected = first + r!(1 / 4) * (last - first);
        let (left, right) = curve.split_at_exact(&r!(1 / 4)).unwrap();
        assert_eq!(left.source_parameter_range().start(), first);
        assert_eq!(left.source_parameter_range().end(), &expected);
        assert_eq!(right.source_parameter_range().start(), &expected);
        assert_eq!(right.source_parameter_range().end(), last);
    }
}
