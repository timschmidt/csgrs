//! Check exact split boundaries, native subdivision and retained source
//! images, including the derivative data reused by later curve operations.

use crate::bezier_split::BezierSplitMaterialization2;
use crate::{
    BezierAlgebraicEndpointImage2, BezierAlgebraicImageStatus, RationalBezierAlgebraicTangentImage2,
};
use crate::{
    BezierParameter2, BezierSplitFragment2, BezierSubcurve2, Classification, CubicBezier2,
    CurveContext, Point2, QuadraticBezier2, RationalQuadraticBezier2, Real, UncertaintyReason,
};
use proptest::prelude::*;

/// Check the carrier of every piece. Callers check fragment count independently
/// because an empty list also satisfies this predicate.
fn is_fully_materialized(split: &BezierSplitMaterialization2) -> bool {
    split
        .fragments()
        .iter()
        .all(|fragment| matches!(fragment, BezierSplitFragment2::Materialized { .. }))
}

/// Detect a piece represented by its original Bézier source and parameter cuts.
/// This does not check endpoint image availability.
fn has_retained_beziers(split: &BezierSplitMaterialization2) -> bool {
    split
        .fragments()
        .iter()
        .any(|fragment| matches!(fragment, BezierSplitFragment2::RetainedBezier { .. }))
}

use crate::test_support::{decided, decided_ok, strict_parameter};

/// Select the midpoint by its linear polynomial, before scalar promotion.
fn algebraic_midpoint_interval(start: Real, end: Real) -> BezierParameter2 {
    BezierParameter2::Algebraic(strict_parameter(vec![r!(-1), r!(2)], start, end))
}

/// Narrow the positive root of 2t² − 1 away from the unit endpoints.
fn algebraic_sqrt_half_interval() -> BezierParameter2 {
    algebraic_sqrt_half_interval_between(r!(2 / 3), r!(3 / 4))
}

/// Retain the supplied isolating interval to test both broad and narrow
/// initial bounds for the same irrational cut.
fn algebraic_sqrt_half_interval_between(start: Real, end: Real) -> BezierParameter2 {
    BezierParameter2::Algebraic(strict_parameter(vec![r!(-1), r!(0), r!(2)], start, end))
}

/// Represent 1/2 as the sole real root of (2t − 1)(1 + t²).
/// This exercises a cold algebraic parameter at a denominator zero.
fn algebraic_cubic_midpoint_interval() -> BezierParameter2 {
    BezierParameter2::Algebraic(strict_parameter(
        vec![r!(-1), r!(2), r!(-1), r!(2)],
        r!(2 / 5),
        r!(3 / 5),
    ))
}

/// Require coordinate representations for both components of a transformed
/// derivative image.
fn assert_transformed_tangent(tangent: &RationalBezierAlgebraicTangentImage2) {
    assert_eq!(tangent.status(), BezierAlgebraicImageStatus::Transformed);
    assert!(tangent.dx().and_then(|dx| dx.representation()).is_some());
    assert!(tangent.dy().and_then(|dy| dy.representation()).is_some());
}

/// Require a retained endpoint with exact point and tangent images. Check a
/// supplied acceleration as well. This helper alone does not require higher
/// orders.
fn assert_endpoint_image(image: &Option<BezierAlgebraicEndpointImage2>) {
    let image = image
        .as_ref()
        .expect("algebraic boundary retains endpoint evidence");
    assert!(image.is_exact());
    let point = decided_ok(image.point());
    assert_eq!(point.status(), BezierAlgebraicImageStatus::Transformed);
    assert!(point.x().and_then(|x| x.representation()).is_some());
    assert!(point.y().and_then(|y| y.representation()).is_some());
    assert_transformed_tangent(decided_ok(image.tangent()));
    if let Some(second) = image.second_derivative() {
        assert_transformed_tangent(second);
    }
}

/// Require transformed acceleration and third derivative images at a finite
/// conic endpoint.
fn assert_rational_second_derivative_endpoint_image(image: &BezierAlgebraicEndpointImage2) {
    assert_transformed_tangent(image.second_derivative().expect("second derivative image"));
    assert_transformed_tangent(image.third_derivative().expect("third derivative image"));
}

/// Split at 1/2 and require two native quadratics joined at (2, 2) with the
/// original outer endpoints.
#[test]
fn exact_quadratic_split_materializes_native_subcurves() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let materialization = match curve
        .split_at_parameters(&[BezierParameter2::Exact(r!(1 / 2))], &CurveContext::STRICT)
        .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("split unexpectedly uncertain: {reason:?}"),
    };

    assert!(is_fully_materialized(&materialization));
    assert_eq!(materialization.fragments().len(), 2);
    let BezierSplitFragment2::Materialized {
        curve: BezierSubcurve2::Quadratic(left),
        ..
    } = &materialization.fragments()[0]
    else {
        panic!("first fragment should be a quadratic");
    };
    let BezierSplitFragment2::Materialized {
        curve: BezierSubcurve2::Quadratic(right),
        ..
    } = &materialization.fragments()[1]
    else {
        panic!("second fragment should be a quadratic");
    };

    let midpoint = curve.point_at(r!(1 / 2)).unwrap();
    assert_eq!(midpoint, pt!(2, 2));
    assert_eq!(left.end(), &midpoint);
    assert_eq!(right.start(), &midpoint);
    assert_eq!(left.start(), curve.start());
    assert_eq!(right.end(), curve.end());
}

/// Restrict to the middle half of the cubic and check both endpoints in the
/// original parameter chart.
#[test]
fn exact_cubic_subcurve_matches_original_endpoints_at_range_bounds() {
    let curve = CubicBezier2::new(pt!(0, 0), pt!(2, 6), pt!(6, -2), pt!(8, 0));
    let subcurve = curve
        .subcurve_between_exact_with_policy(&r!(1 / 4), &r!(3 / 4), &CurveContext::STRICT)
        .unwrap();

    assert_eq!(subcurve.start(), &curve.point_at(r!(1 / 4)).unwrap());
    assert_eq!(subcurve.end(), &curve.point_at(r!(3 / 4)).unwrap());
}

/// Restrict a conic with middle weight 1/2 to its first half. The finite
/// midpoint is (2/3, 2/3) after homogeneous division.
#[test]
fn exact_rational_quadratic_split_preserves_conic_endpoint_evaluation() {
    let curve =
        RationalQuadraticBezier2::try_unit_end_weights(pt!(1, 0), pt!(1, 1), pt!(0, 1), r!(1 / 2))
            .unwrap();
    let Classification::Decided(subcurve) = curve
        .subcurve_between_exact_with_policy(&r!(0), &r!(1 / 2), &CurveContext::STRICT)
        .unwrap()
    else {
        panic!("finite conic cut must be decided");
    };
    let expected_midpoint = match curve.point_at_with_policy(r!(1 / 2), &CurveContext::STRICT) {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            panic!("conic midpoint unexpectedly uncertain: {reason:?}")
        }
    };

    assert_eq!(expected_midpoint, Point2::new(r!(2 / 3), r!(2 / 3)));
    assert_eq!(subcurve.start(), curve.start());
    assert_eq!(subcurve.end(), &expected_midpoint);
}

/// Use the linear selector 2t − 1 and require promotion to a rational cut
/// before native subdivision.
#[test]
fn linear_algebraic_boundary_materializes_native_subcurves() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let materialization = match curve
        .split_at_parameters(
            &[algebraic_midpoint_interval(r!(2 / 5), r!(3 / 5))],
            &CurveContext::STRICT,
        )
        .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("split unexpectedly uncertain: {reason:?}"),
    };

    assert!(is_fully_materialized(&materialization));
    assert!(!has_retained_beziers(&materialization));
    assert_eq!(materialization.fragments().len(), 2);
    let BezierSplitFragment2::Materialized {
        start,
        end,
        curve: BezierSubcurve2::Quadratic(left),
    } = &materialization.fragments()[0]
    else {
        panic!("first fragment should be native after linear-root promotion");
    };
    assert_eq!(start.scalar(), Some(&r!(0)));
    assert_eq!(end.scalar(), Some(&r!(1 / 2)));
    assert_eq!(left.end(), &curve.point_at(r!(1 / 2)).unwrap());
}

/// Bracket the irrational cut by rational cuts. Keep the original quadratic and
/// the selected image on each incident piece.
#[test]
fn algebraic_boundary_carries_endpoint_images_without_approximate_materialization() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let materialization = match curve
        .split_at_parameters(
            &[
                BezierParameter2::Exact(r!(1 / 4)),
                algebraic_sqrt_half_interval(),
                BezierParameter2::Exact(r!(4 / 5)),
            ],
            &CurveContext::STRICT,
        )
        .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("split unexpectedly uncertain: {reason:?}"),
    };

    assert!(has_retained_beziers(&materialization));
    assert_eq!(materialization.fragments().len(), 4);
    assert!(matches!(
        materialization.fragments()[0],
        BezierSplitFragment2::Materialized { .. }
    ));
    let BezierSplitFragment2::RetainedBezier {
        source_curve,
        start_image,
        end_image,
        ..
    } = &materialization.fragments()[1]
    else {
        panic!("left algebraic fragment should carry endpoint images");
    };
    assert!(matches!(source_curve, BezierSubcurve2::Quadratic(_)));
    assert!(start_image.is_none());
    assert_endpoint_image(end_image);

    let BezierSplitFragment2::RetainedBezier {
        source_curve,
        start_image,
        end_image,
        ..
    } = &materialization.fragments()[2]
    else {
        panic!("right algebraic fragment should carry endpoint images");
    };
    assert!(matches!(source_curve, BezierSubcurve2::Quadratic(_)));
    assert_endpoint_image(start_image);
    assert!(end_image.is_none());
}

/// Reverse a selected piece and check unchanged source, ordered bounds and
/// endpoint records. A second reversal must restore the original fragment.
#[test]
fn algebraic_fragment_reversal_retains_source_evidence_and_toggles_traversal() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let materialization = match curve
        .split_at_parameters(&[algebraic_sqrt_half_interval()], &CurveContext::STRICT)
        .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("split unexpectedly uncertain: {reason:?}"),
    };
    let forward = materialization.fragments()[0].clone();
    let reversed = forward.reversed().unwrap();

    let BezierSplitFragment2::RetainedBezier {
        reversed: forward_orientation,
        start: forward_start,
        end: forward_end,
        source_curve: forward_source,
        start_image: forward_start_image,
        end_image: forward_end_image,
    } = &forward
    else {
        panic!("expected algebraic endpoint-image fragment");
    };
    let BezierSplitFragment2::RetainedBezier {
        reversed: reverse_orientation,
        start: reverse_start,
        end: reverse_end,
        source_curve: reverse_source,
        start_image: reverse_start_image,
        end_image: reverse_end_image,
    } = &reversed
    else {
        panic!("reversal must retain the algebraic carrier");
    };

    assert!(!forward_orientation);
    assert!(*reverse_orientation);
    assert_eq!(reverse_start, forward_start);
    assert_eq!(reverse_end, forward_end);
    assert_eq!(reverse_source, forward_source);
    assert_eq!(reverse_start_image, forward_start_image);
    assert_eq!(reverse_end_image, forward_end_image);
    assert_eq!(reversed.reversed().unwrap(), forward);
}

/// Check handle width and actual sharing of the parameter and point across a
/// clone. Pointer identity here tests storage only.
#[test]
fn algebraic_endpoint_image_is_a_clone_shared_handle() {
    assert_eq!(
        std::mem::size_of::<BezierAlgebraicEndpointImage2>(),
        std::mem::size_of::<usize>()
    );
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let BezierParameter2::Algebraic(root) = algebraic_sqrt_half_interval() else {
        unreachable!()
    };
    let image = decided_ok(BezierAlgebraicEndpointImage2::quadratic(
        &curve,
        &root,
        &CurveContext::STRICT,
    ));
    let copy = image.clone();
    assert!(std::ptr::eq(image.parameter(), copy.parameter()));
    let point = decided_ok(image.point());
    let shared = decided_ok(copy.point());
    assert!(std::ptr::eq(point, shared));
}

/// Keep a conic source and its selected image at the irrational end of the
/// interval starting at 1/4.
#[test]
fn rational_algebraic_boundary_carries_conic_endpoint_images() {
    let curve =
        RationalQuadraticBezier2::try_unit_end_weights(pt!(1, 0), pt!(1, 1), pt!(0, 1), r!(1 / 2))
            .unwrap();
    let materialization = match curve
        .split_at_parameters(
            &[
                BezierParameter2::Exact(r!(1 / 4)),
                algebraic_sqrt_half_interval(),
                BezierParameter2::Exact(r!(4 / 5)),
            ],
            &CurveContext::STRICT,
        )
        .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("split unexpectedly uncertain: {reason:?}"),
    };

    assert!(has_retained_beziers(&materialization));
    let BezierSplitFragment2::RetainedBezier {
        source_curve,
        start_image,
        end_image,
        ..
    } = &materialization.fragments()[1]
    else {
        panic!("rational fragment should carry endpoint images");
    };
    assert!(matches!(
        source_curve,
        BezierSubcurve2::RationalQuadratic(_)
    ));
    assert!(start_image.is_none());
    assert_endpoint_image(end_image);
}

/// Require a directly constructed rational quadratic endpoint to carry position
/// and derivatives through order three.
#[test]
fn rational_algebraic_endpoint_retains_second_derivative_when_constructed() {
    let curve =
        RationalQuadraticBezier2::try_new(pt!(-1, 1), pt!(0, -1), pt!(1, 1), r!(1), r!(1), r!(1))
            .unwrap();
    let parameter = match algebraic_midpoint_interval(r!(2 / 5), r!(3 / 5)) {
        BezierParameter2::Algebraic(parameter) => parameter,
        BezierParameter2::Exact(_) => panic!("expected algebraic parameter"),
    };
    let image = decided(
        BezierAlgebraicEndpointImage2::rational_quadratic(
            &curve,
            &parameter,
            &CurveContext::STRICT,
        )
        .unwrap(),
    );

    assert_endpoint_image(&Some(image.clone()));
    assert_rational_second_derivative_endpoint_image(&image);
}

/// The middle weight −1 gives a pole at 1/2. Require the same Unsupported
/// classification for cold, cached, promoted and exact cuts in both conic
/// representations and policies.
#[test]
fn rational_algebraic_boundary_with_zero_denominator_returns_explicit_uncertainty() {
    let curve =
        RationalQuadraticBezier2::try_unit_end_weights(pt!(0, 0), pt!(1, 1), pt!(2, 0), r!(-1))
            .unwrap();
    let general_curve = crate::RationalBezier2::try_from(&curve).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for general in [false, true] {
            let retained = algebraic_cubic_midpoint_interval();
            let Classification::Decided(promoted) = retained
                .clone()
                .promote_represented_exact_point_with_policy(&policy)
                .unwrap()
            else {
                panic!("the rational midpoint must admit an exact scalar view");
            };
            assert!(matches!(retained, BezierParameter2::Algebraic(_)));
            assert!(retained.scalar().is_some());
            assert!(matches!(promoted, BezierParameter2::Exact(_)));
            for (view, parameter) in [
                ("exact", BezierParameter2::Exact(r!(1 / 2))),
                ("cold algebraic", algebraic_cubic_midpoint_interval()),
                ("retained scalar", retained),
                ("promoted", promoted),
            ] {
                let result = if general {
                    general_curve.split_at_parameters(&[parameter], &policy)
                } else {
                    curve.split_at_parameters(&[parameter], &policy)
                };
                assert!(
                    matches!(
                        result,
                        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                    ),
                    "pole boundary must remain unsupported: {view}, general={general}"
                );
            }
        }
    }
}

/// Isolate √(1/2) on the entire unit interval. Both fragments must carry exact
/// images of the shared algebraic boundary under both policies.
#[test]
fn broad_singleton_isolator_materializes_exact_endpoint_images() {
    let curve = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let split = curve
            .split_at_parameters(
                &[algebraic_sqrt_half_interval_between(r!(0), r!(1))],
                &policy,
            )
            .unwrap();

        let Classification::Decided(split) = split else {
            panic!("validated nonroot domain endpoints must order the singleton isolator");
        };
        assert_eq!(split.fragments().len(), 2);
        assert!(has_retained_beziers(&split));

        let BezierSplitFragment2::RetainedBezier {
            start,
            end,
            source_curve,
            start_image,
            end_image,
            ..
        } = &split.fragments()[0]
        else {
            panic!("left fragment must retain exact endpoint images");
        };
        assert_eq!(start.scalar(), Some(&Real::zero()));
        assert!(matches!(end, BezierParameter2::Algebraic(_)));
        assert!(matches!(source_curve, BezierSubcurve2::Quadratic(_)));
        assert!(start_image.is_none());
        assert_endpoint_image(end_image);

        let BezierSplitFragment2::RetainedBezier {
            start,
            end,
            source_curve,
            start_image,
            end_image,
            ..
        } = &split.fragments()[1]
        else {
            panic!("right fragment must retain exact endpoint images");
        };
        assert!(matches!(start, BezierParameter2::Algebraic(_)));
        assert_eq!(end.scalar(), Some(&Real::one()));
        assert!(matches!(source_curve, BezierSubcurve2::Quadratic(_)));
        assert_endpoint_image(start_image);
        assert!(end_image.is_none());
    }
}

proptest! {
    /// Generate nonempty intervals on the sixteenth grid. Compare each
    /// restricted endpoint with evaluation in the original chart.
    #[test]
    fn exact_quadratic_split_endpoints_match_original(
        start_n in 0_i32..=15,
        width_n in 1_i32..=16,
    ) {
        let end_n = (start_n + width_n).min(16);
        prop_assume!(start_n < end_n);
        let start = (Real::from(start_n) / r!(16)).unwrap();
        let end = (Real::from(end_n) / r!(16)).unwrap();
        let curve = QuadraticBezier2::new(pt!(-3, 1), pt!(5, 9), pt!(11, -7));
        let subcurve = curve
            .subcurve_between_exact_with_policy(&start, &end, &CurveContext::STRICT)
            .map_err(|error| TestCaseError::fail(format!("split failed: {error:?}")))?;

        prop_assert_eq!(subcurve.start(), &curve.point_at(start).unwrap());
        prop_assert_eq!(subcurve.end(), &curve.point_at(end).unwrap());
    }
}

/// Submit unordered rational cuts with a duplicate. Check all three native
/// domains and both joins after sorting and deduplication.
#[test]
fn represented_multi_split_materializes_connected_rational_fragments() {
    let curve = crate::test_support::weighted_cubic();
    let policy = CurveContext::STRICT;
    let split = decided(
        curve
            .split_at_parameters(
                &[
                    BezierParameter2::Exact(r!(3 / 4)),
                    BezierParameter2::Exact(r!(1 / 4)),
                    BezierParameter2::Exact(r!(1 / 4)),
                ],
                &policy,
            )
            .unwrap(),
    );

    assert!(is_fully_materialized(&split));
    assert_eq!(split.fragments().len(), 3);
    let curves = split
        .fragments()
        .iter()
        .map(|fragment| match fragment {
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Rational(curve),
                ..
            } => curve,
            _ => panic!("represented rational split did not materialize natively"),
        })
        .collect::<Vec<_>>();
    for (fragment, (lo, hi)) in split.fragments().iter().zip([
        (r!(0), r!(1 / 4)),
        (r!(1 / 4), r!(3 / 4)),
        (r!(3 / 4), r!(1)),
    ]) {
        let BezierSplitFragment2::Materialized { start, end, .. } = fragment else {
            unreachable!()
        };
        assert_eq!(start.scalar(), Some(&lo));
        assert_eq!(end.scalar(), Some(&hi));
    }
    assert_eq!(curves[0].start(), curve.start());
    assert_eq!(curves[0].end(), curves[1].start());
    assert_eq!(curves[1].end(), curves[2].start());
    assert_eq!(curves[2].end(), curve.end());
}

/// Split (t, t²) at its unique unit-domain crossing of y = 1/2. Both sides must
/// retain the selected parameter, position and three source derivatives.
#[test]
fn rational_algebraic_contact_split_retains_exact_derivative_images() {
    let policy = CurveContext::STRICT;
    let half = || r!(1 / 2);
    let parabola = crate::RationalBezier2::try_new(
        vec![
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(half(), Real::zero()),
            pt!(1, 1),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    let horizontal = crate::RationalBezier2::try_new(
        vec![
            Point2::new(Real::zero(), half()),
            Point2::new(Real::one(), half()),
        ],
        vec![Real::one(); 2],
    )
    .unwrap();
    let crate::CurveIntersectionCandidates2::Candidates {
        first_parameters, ..
    } = parabola
        .intersection_candidates(&horizontal, &policy)
        .unwrap()
    else {
        panic!("parabola crossing did not retain resultant candidates");
    };
    let split = decided(
        parabola
            .split_at_parameters(&first_parameters, &policy)
            .unwrap(),
    );
    assert_eq!(split.fragments().len(), 2);
    assert!(split.fragments().iter().all(|fragment| matches!(
        fragment,
        BezierSplitFragment2::RetainedBezier {
            start_image,
            end_image,
            ..
        } if start_image.as_ref().is_none_or(|image| image.is_exact())
            && end_image.as_ref().is_none_or(|image| image.is_exact())
    )));
    let t = (r!(2).sqrt().unwrap() / r!(2)).unwrap();
    for (index, fragment) in split.fragments().iter().enumerate() {
        let BezierSplitFragment2::RetainedBezier {
            start,
            end,
            start_image,
            end_image,
            ..
        } = fragment
        else {
            panic!("both pieces must keep the selected root");
        };
        let (cut, image, outer) = if index == 0 {
            (end, end_image, start_image)
        } else {
            (start, start_image, end_image)
        };
        assert!(outer.is_none());
        assert_endpoint_image(image);
        let image = image.as_ref().unwrap();
        assert_eq!(cut, &BezierParameter2::Algebraic(image.parameter().clone()));
        let point = decided_ok(image.point());
        let velocity = decided_ok(image.tangent());
        let acceleration = image.second_derivative().expect("source acceleration");
        let third = image.third_derivative().expect("source third derivative");
        for (coordinate, expected) in [
            (point.x(), t.clone()),
            (point.y(), half()),
            (velocity.dx(), r!(1)),
            (velocity.dy(), r!(2) * &t),
            (acceleration.dx(), r!(0)),
            (acceleration.dy(), r!(2)),
            (third.dx(), r!(0)),
            (third.dy(), r!(0)),
        ] {
            assert_eq!(
                coordinate.unwrap().compare_to_real(&expected, &policy),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
}
