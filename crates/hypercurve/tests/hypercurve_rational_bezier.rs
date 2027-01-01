//! Exact homogeneous evaluation, incidence, monotonicity and degree elevation
//! through the public rational Bézier APIs.

/// Runs the public operations with the predicate policy selected by each witness.
mod support;
use hypercurve::{
    Axis2, Classification, Curve2, CurveFamily2, CurveOperation2, CurvePoint2, Point2,
    PredicatePolicy, RationalBezier2, RationalQuadraticBezier2, Real,
};
use hyperreal::Rational;
use num::{BigInt, BigUint};

/// Embeds a signed integer exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Builds the exact ratio of two small integers with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Constructs an exact planar point from integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Subtracts a shared π term to leave the positive rational weight 2⁻⁵⁰⁰⁰.
fn tiny_positive_weight() -> Real {
    let tiny = Real::new(
        Rational::from_bigint_fraction(BigInt::from(1_u8), BigUint::from(1_u8) << 5000).unwrap(),
    );
    (Real::pi() + tiny) - Real::pi()
}

use crate::support::{IntoCertified, decided};

/// Local parameters locating `point`, or `None` when the whole curve maps to it.
/// `None` entries are selected parameters without a scalar payload. These
/// fixtures require a decided query and exclude proper continuous components.
fn point_parameters(
    curve: &RationalBezier2,
    point: &Point2,
    policy: &PredicatePolicy,
) -> Option<Vec<Option<Real>>> {
    match crate::support::under(policy, || {
        Curve2::try_from(curve.clone())
            .unwrap()
            .point_locations(&CurvePoint2::from(point.clone()))
    })
    .unwrap()
    .into_certified()
    {
        hypercurve::CurvePointLocations2::EntireCurve => None,
        hypercurve::CurvePointLocations2::Components(_) => {
            panic!("expected isolated visits or the entire curve")
        }
        hypercurve::CurvePointLocations2::Locations(locations) => Some(
            locations
                .iter()
                .map(|location| location.local_parameter().scalar().cloned())
                .collect(),
        ),
    }
}

/// Builds the weighted cubic with weights 1, 2, 3, 4 and endpoints (0, 0) and (4, 0).
fn curve() -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![p(0, 0), p(1, 3), p(3, 3), p(4, 0)],
        vec![r(1), r(2), r(3), r(4)],
    )
    .unwrap()
}

/// Checks both endpoints and the independent homogeneous quotient (49/20, 9/4) at one half.
#[test]
fn general_rational_cubic_evaluates_exactly() {
    let curve = curve();
    let policy = PredicatePolicy::STRICT;
    let half = q(1, 2);

    assert_eq!(
        crate::support::under_value(&policy, || curve.point_at(&r(0))).unwrap(),
        p(0, 0)
    );
    assert_eq!(
        crate::support::under_value(&policy, || curve.point_at(&r(1))).unwrap(),
        p(4, 0)
    );
    assert_eq!(
        crate::support::under_value(&policy, || curve.point_at(&half)).unwrap(),
        Point2::new(q(49, 20), q(9, 4))
    );
}

/// Checks the unequal-weight quadratic at one half against its rational numerator and denominator.
#[test]
fn rational_quadratic_rational_parameter_uses_exact_power_quotient() {
    let curve =
        RationalQuadraticBezier2::try_new(p(0, 0), p(2, 4), p(6, 0), r(1), r(2), r(3)).unwrap();

    assert_eq!(
        decided(crate::support::under_classified(
            &PredicatePolicy::STRICT,
            || curve.point_at(q(1, 2))
        )),
        Point2::new(q(13, 4), r(2))
    );
}

/// A zero of the weight polynomial at 1/π reports a boundary blocker under both policies.
#[test]
fn rational_quadratic_exact_transcendental_pole_stays_projective() {
    // These weights give W(t) = 1 - pi*t. At t = 1/pi the numerator
    // remains nonzero, so this is a genuine projective pole, not an affine
    // point or a removable singularity.
    let curve = RationalQuadraticBezier2::try_new(
        p(0, 0),
        p(2, 4),
        p(6, 0),
        r(1),
        r(1) - (Real::pi() / r(2)).unwrap(),
        r(1) - Real::pi(),
    )
    .unwrap();
    let pole = (r(1) / Real::pi()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            crate::support::under_classified(&policy, || curve.point_at(pole.clone())),
            Classification::Uncertain(hypercurve::UncertaintyReason::Boundary),
        );
        assert_eq!(
            decided(crate::support::under_classified(&policy, || curve.point_at(r(0)))),
            p(0, 0)
        );
        assert_eq!(
            decided(crate::support::under_classified(&policy, || curve.point_at(r(1)))),
            p(6, 0)
        );
    }
}

/// The x component of the quotient derivative vanishes at the single parameter one half.
#[test]
fn rational_quadratic_monotone_root_preserves_unequal_weight_quotient_derivative() {
    let curve = RationalQuadraticBezier2::try_new(
        p(0, 0),
        p(1, 2),
        Point2::new(q(4, 9), r(5)),
        r(1),
        r(2),
        r(3),
    )
    .unwrap();

    assert_eq!(
        decided(crate::support::under_classified(
            &PredicatePolicy::STRICT,
            || curve.axis_monotone_parameters(Axis2::X)
        )),
        vec![q(1, 2)]
    );
}

/// With middle weight π the exact vertical tangent occurs at the unit endpoint.
#[test]
fn rational_quadratic_monotone_root_retains_exact_transcendental_endpoint() {
    // The x derivative vanishes at t=1. Building that root
    // through the generic quadratic formula leaves a cancellative expression
    // involving pi, so endpoint extraction must retain the exact parameter
    // before radical construction.
    let curve = RationalQuadraticBezier2::try_new(
        p(0, 0),
        Point2::new(q(24, 5), q(7, 5)),
        Point2::new(q(24, 5), q(32, 5)),
        r(1),
        Real::pi(),
        r(1),
    )
    .unwrap();

    assert_eq!(
        decided(crate::support::under_classified(
            &PredicatePolicy::STRICT,
            || curve.axis_monotone_parameters(Axis2::X)
        )),
        vec![Real::one()]
    );
    // The rational endpoint derivative is 2*w1/w2 times the final control edge.
    let tangent = RationalBezier2::try_from(&curve)
        .unwrap()
        .derivative_at(&Real::one())
        .unwrap();
    for (actual, expected) in [
        (tangent.dx(), Real::zero()),
        (tangent.dy(), r(10) * Real::pi()),
    ] {
        assert_eq!(
            hypersolve::compare_real_predicate(actual, &expected, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Equal),
        );
    }
}

/// The weighted line has derivative (3, 0) halfway along its chart on both handles.
#[test]
fn general_rational_derivative_agrees_across_clones() {
    let curve = RationalBezier2::try_new(vec![p(0, 0), p(4, 0)], vec![r(1), r(3)]).unwrap();
    let clone = curve.clone();
    let policy = PredicatePolicy::STRICT;

    let derivative =
        crate::support::under_value(&policy, || curve.derivative_at(&q(1, 2))).unwrap();
    assert_eq!(derivative.dx(), &r(3));
    assert_eq!(derivative.dy(), &r(0));
    assert_eq!(
        crate::support::under_value(&policy, || clone.derivative_at(&q(1, 2))).unwrap(),
        derivative
    );
}

/// The degree-one weighted line has nonzero second and third x derivatives at one half.
#[test]
fn general_rational_derivatives_are_not_truncated_at_bezier_degree() {
    let curve = RationalBezier2::try_new(vec![p(0, 0), p(4, 0)], vec![r(1), r(3)]).unwrap();
    let policy = PredicatePolicy::STRICT;

    let derivatives =
        crate::support::under_value(&policy, || curve.derivatives_at(&q(1, 2), 3)).unwrap();

    assert_eq!(derivatives.len(), 3);
    assert_eq!((derivatives[0].dx(), derivatives[0].dy()), (&r(3), &r(0)));
    assert_eq!((derivatives[1].dx(), derivatives[1].dy()), (&r(-6), &r(0)));
    assert_eq!((derivatives[2].dx(), derivatives[2].dy()), (&r(18), &r(0)));
}

/// Cloned handles evaluate the same cubic midpoint under strict policy.
#[test]
fn rational_bezier_clones_evaluate_identically() {
    let curve = curve();
    let clone = curve.clone();
    let policy = PredicatePolicy::STRICT;
    assert_eq!(
        crate::support::under_value(&policy, || clone.point_at(&q(1, 2))).unwrap(),
        crate::support::under_value(&policy, || curve.point_at(&q(1, 2))).unwrap()
    );
}

/// Both handles recognize the independently computed cubic midpoint as incident.
#[test]
fn rational_bezier_clones_have_identical_point_incidence() {
    let curve = curve();
    let clone = curve.clone();
    let policy = PredicatePolicy::STRICT;
    let point = Point2::new(q(49, 20), q(9, 4));
    assert!(crate::support::under_value(&policy, || clone.contains_point(&point)).unwrap());
    assert_eq!(
        crate::support::under_value(&policy, || clone.contains_point(&point)).unwrap(),
        crate::support::under_value(&policy, || curve.contains_point(&point)).unwrap()
    );
}

/// Both cubic pieces evaluate to the original midpoint at their adjoining chart ends.
#[test]
fn general_rational_split_preserves_join_and_degree() {
    let curve = curve();
    let policy = PredicatePolicy::STRICT;
    let half = q(1, 2);
    let expected_join = crate::support::under_value(&policy, || curve.point_at(&half)).unwrap();
    let (left, right) = decided(
        crate::support::under_classified_result(&policy, || curve.split_at_exact(&half)).unwrap(),
    );

    assert_eq!(left.degree(), 3);
    assert_eq!(right.degree(), 3);
    assert_eq!(left.end(), &expected_join);
    assert_eq!(right.start(), &expected_join);
    assert_eq!(
        crate::support::under_value(&policy, || left.point_at(&r(1))).unwrap(),
        expected_join
    );
    assert_eq!(
        crate::support::under_value(&policy, || right.point_at(&r(0))).unwrap(),
        expected_join
    );
}

/// The cubic advances monotonically in x and turns back in y.
#[test]
fn general_rational_cubic_certifies_obvious_axis_monotonicity() {
    let curve = curve();
    let policy = PredicatePolicy::STRICT;

    assert!(crate::support::under_value(&policy, || curve.axis_is_monotone(Axis2::X)).unwrap());
    assert!(!crate::support::under_value(&policy, || curve.axis_is_monotone(Axis2::Y)).unwrap());
}

/// Separates a stationary monotone cubic from two curves with interior direction changes.
#[test]
fn mixed_derivative_controls_use_exact_root_multiplicity_for_monotonicity() {
    let policy = PredicatePolicy::STRICT;
    let stationary_monotone =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 0), p(0, 0), p(1, 0)], vec![r(1); 4]).unwrap();
    let two_extrema =
        RationalBezier2::try_new(vec![p(0, 0), p(3, 0), p(-2, 0), p(1, 0)], vec![r(1); 4]).unwrap();
    let endpoint_sign_reversal =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 0), p(1, 0), p(0, 0)], vec![r(1); 4]).unwrap();

    assert!(
        crate::support::under_value(&policy, || stationary_monotone.axis_is_monotone(Axis2::X))
            .unwrap()
    );
    assert!(
        !crate::support::under_value(&policy, || two_extrema.axis_is_monotone(Axis2::X)).unwrap()
    );
    assert!(
        !crate::support::under_value(&policy, || endpoint_sign_reversal
            .axis_is_monotone(Axis2::X))
        .unwrap()
    );
}

/// The degree-twelve span stays x-monotone with positive weights cycling from one to three.
#[test]
fn high_degree_nonuniform_rational_weights_preserve_axis_monotonicity() {
    let curve = RationalBezier2::try_new(
        (0..=12)
            .map(|index| p(index, (index * index) % 7))
            .collect(),
        (0..=12).map(|index| r(1 + index % 3)).collect(),
    )
    .unwrap();

    assert!(
        crate::support::under_value(&PredicatePolicy::STRICT, || curve
            .axis_is_monotone(Axis2::X))
        .unwrap()
    );
}

/// Checks strict x monotonicity for a degree-forty span with consecutive control abscissae.
#[test]
fn degree_40_rational_monotonicity_does_not_depend_on_u64_binomials() {
    let curve = RationalBezier2::try_new(
        (0..=40).map(|index| p(index, index % 3)).collect(),
        vec![r(1); 41],
    )
    .unwrap();

    assert!(
        crate::support::under_value(&PredicatePolicy::STRICT, || curve
            .axis_is_monotone(Axis2::X))
        .unwrap()
    );
}

/// Cancellation in the first weight preserves the strict monotonicity decision.
#[test]
fn shared_cancellation_resolves_rational_weight_monotonicity_blocker() {
    let curve =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![tiny_positive_weight(), r(1)])
            .unwrap();

    assert!(
        crate::support::under_value(&PredicatePolicy::STRICT, || curve
            .axis_is_monotone(Axis2::X))
        .unwrap()
    );
}

/// The small positive endpoint weight permits evaluation, three derivative orders and certified bounds.
#[test]
fn shared_cancellation_resolves_rational_evaluation_and_bounds_blockers() {
    let curve =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 1)], vec![tiny_positive_weight(), r(1)])
            .unwrap();
    let policy = PredicatePolicy::STRICT;

    assert_eq!(
        crate::support::under_value(&policy, || curve.point_at(&r(0))).unwrap(),
        p(0, 0)
    );
    assert!(crate::support::under_value(&policy, || curve.derivative_at(&r(0))).is_ok());
    assert!(crate::support::under_value(&policy, || curve.derivatives_at(&r(0), 3)).is_ok());
    assert!(curve.certified_bounds().is_ok());
}

/// Promotion exposes one native rational span with the general rational family tag.
#[test]
fn top_level_general_rational_curve_preserves_family_and_native_geometry() {
    let top_level = Curve2::try_from(curve()).unwrap();

    assert_eq!(top_level.family(), CurveFamily2::RationalBezier);
    let fragments = top_level.native_bezier_fragments().unwrap();
    assert_eq!(fragments.len(), 1);
    assert!(matches!(
        fragments[0].curve(),
        hypercurve::CurveGeometry2::RationalBezier(_)
    ));
}

/// Finds the unique midpoint preimage and excludes two points off the weighted cubic.
#[test]
fn general_rational_point_incidence_rechecks_full_homogeneous_image() {
    let curve = curve();
    let policy = PredicatePolicy::STRICT;
    let midpoint = Point2::new(q(49, 20), q(9, 4));

    assert_eq!(
        point_parameters(&curve, &midpoint, &policy),
        Some(vec![Some(q(1, 2))])
    );
    assert!(crate::support::under_value(&policy, || curve.contains_point(&midpoint)).unwrap());
    assert!(!crate::support::under_value(&policy, || curve.contains_point(&p(5, 1))).unwrap());
    assert!(!crate::support::under_value(&policy, || curve.contains_point(&p(2, 1))).unwrap());
}

/// The image (1/2, 1/2) at t² = 1/2 keeps one selected algebraic preimage.
#[test]
fn general_rational_point_incidence_retains_nonlinear_algebraic_parameter() {
    let curve =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 0), p(1, 1)], vec![r(1), r(1), r(1)]).unwrap();
    let policy = PredicatePolicy::STRICT;
    let query = Point2::new(q(1, 2), q(1, 2));
    let Some(parameters) = point_parameters(&curve, &query, &policy) else {
        panic!("nonconstant curve reported whole-curve incidence");
    };

    assert_eq!(parameters.len(), 1);
    assert!(
        parameters[0].is_none(),
        "the root stays a selected algebraic parameter"
    );
    assert!(crate::support::under_value(&policy, || curve.contains_point(&query)).unwrap());
}

/// Endpoint visits of the diagonal quadratic are isolated. The constant span returns its entire domain.
#[test]
fn general_rational_point_incidence_retains_endpoint_and_entire_curve_cases() {
    let policy = PredicatePolicy::STRICT;
    let diagonal =
        RationalBezier2::try_new(vec![p(0, 0), p(0, 0), p(1, 1)], vec![r(1), r(1), r(1)]).unwrap();
    assert_eq!(
        point_parameters(&diagonal, &p(0, 0), &policy),
        Some(vec![Some(r(0))])
    );
    assert_eq!(
        point_parameters(&diagonal, &p(1, 1), &policy),
        Some(vec![Some(r(1))])
    );

    let constant =
        RationalBezier2::try_new(vec![p(2, 3), p(2, 3), p(2, 3)], vec![r(1), r(2), r(3)]).unwrap();
    assert_eq!(point_parameters(&constant, &p(2, 3), &policy), None);
    assert!(!crate::support::under_value(&policy, || constant.contains_point(&p(3, 2))).unwrap());
}

/// Unaddressable element counts and byte layouts stop before degree-by-degree
/// work. A clone can still elevate the same source and preserve its endpoints.
#[test]
fn rational_bezier_degree_elevation_reports_unavailable_storage() {
    let source = curve();
    for target in [
        usize::MAX,
        (isize::MAX as usize) / size_of::<hypercurve::HomogeneousControl2>(),
    ] {
        let error = source.elevated_to_degree(target).unwrap_err();
        assert_eq!(error.operation(), CurveOperation2::DegreeElevation);
        assert_eq!(error.family(), Some(CurveFamily2::RationalBezier));
        assert!(matches!(error, hypercurve::ExactCurveError::Blocked(b)
            if b.reason() == hypercurve::UncertaintyReason::StorageUnavailable));
    }
    let elevated = source.clone().elevated_to_degree(5).unwrap();
    assert_eq!(elevated.degree(), 5);
    assert_eq!(elevated.start(), source.start());
    assert_eq!(elevated.end(), source.end());
}

/// Build a long elevation chain in one call and read every intermediate
/// degree from a clone in reverse order. The homogeneous line from
/// (2, −4, 2) to (15, 3, 3) has Bernstein coefficient i at its value
/// at i/n. Check all three coordinates independently of cache sharing.
#[test]
fn rational_bezier_degree_elevation_retains_each_exact_prefix() {
    let source = RationalBezier2::try_new(vec![p(1, -2), p(5, 1)], vec![r(2), r(3)]).unwrap();
    let clone = source.clone();
    let top = source.elevated_to_degree(64).unwrap();
    for degree in (2..=64).rev() {
        let image = clone.elevated_to_degree(degree).unwrap();
        assert_eq!(image.degree(), degree);
        assert_eq!(
            image.source_parameter_range(),
            source.source_parameter_range()
        );
        assert_eq!(image.homogeneous_controls().len(), degree + 1);
        let n = i32::try_from(degree).unwrap();
        for (index, control) in image.homogeneous_controls().iter().enumerate() {
            let i = i32::try_from(index).unwrap();
            assert_eq!(control.x() * r(n), r(2 * n + 13 * i));
            assert_eq!(control.y() * r(n), r(-4 * n + 7 * i));
            assert_eq!(control.weight() * r(n), r(2 * n + i));
        }
    }
    let replay = clone.elevated_to_degree(64).unwrap();
    assert!(std::ptr::eq(
        top.homogeneous_controls(),
        replay.homogeneous_controls()
    ));
}

/// Checks degree-five weights, five evaluations, the source interval and clone replay.
#[test]
fn rational_bezier_degree_elevation_preserves_exact_parameterized_image_and_lineage() {
    let curve = curve();
    let clone = curve.clone();

    let elevated = curve.elevated_to_degree(5).unwrap();
    assert_eq!(elevated.degree(), 5);
    assert!(
        elevated
            .weights()
            .eq(&[r(1), q(8, 5), q(11, 5), q(14, 5), q(17, 5), r(4)])
    );
    // Weighted controls give X=6t+15t²−5t³, Y=18t−9t²−9t³ and W=1+3t.
    // Check both charts independently so two failed evaluations cannot agree.
    for (parameter, expected) in [
        (r(0), p(0, 0)),
        (q(1, 4), Point2::new(q(151, 112), q(243, 112))),
        (q(1, 2), Point2::new(q(49, 20), q(9, 4))),
        (q(3, 4), Point2::new(q(693, 208), q(297, 208))),
        (r(1), p(4, 0)),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for chart in [&curve, &elevated] {
                let point = support::under(&policy, || chart.point_at(&parameter))
                    .unwrap()
                    .into_certified();
                assert_eq!(point, expected);
            }
        }
    }
    assert_eq!(clone.elevated_to_degree(5).unwrap(), elevated);
    assert_eq!(
        elevated.source_parameter_range(),
        curve.source_parameter_range()
    );
}

/// Lowering degree fails, and elevating a span with a genuine midpoint pole keeps its zero weight.
#[test]
fn rational_bezier_degree_elevation_preserves_projective_controls_and_poles() {
    let curve = curve();
    let invalid = curve.elevated_to_degree(2).unwrap_err();
    assert_eq!(invalid.operation(), CurveOperation2::DegreeElevation);
    assert_eq!(invalid.family(), Some(CurveFamily2::RationalBezier));

    let singular = RationalBezier2::try_new(vec![p(0, 0), p(2, 0)], vec![r(1), r(-1)]).unwrap();
    let first = singular.elevated_to_degree(2).unwrap();
    assert_eq!(first.degree(), 2);
    assert!(first.affine_control_points().unwrap().is_none());
    assert!(first.weights().eq(&[r(1), r(0), r(-1)]));
    assert_eq!(singular.elevated_to_degree(2).unwrap(), first);
    // Representing a zero intermediate weight does not certify a finite curve.
    assert!(
        crate::support::under_value(&PredicatePolicy::STRICT, || first.point_at(&q(1, 2))).is_err()
    );
    assert!(first.certified_bounds().is_err());
}

/// W = 1 + 2t(1−t) and Y = 16t(1−t) give one maximum at 1/2.
/// Reversing before splitting puts 3/4 in the first half and 1/4 in
/// the second. Every stage must support both affine and projective reads.
#[test]
fn projective_views_through_elevation_and_split() {
    #[cfg(feature = "dispatch-trace")]
    use hyperreal::dispatch_trace;

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let work = || {
            crate::support::under(&policy, || -> hypercurve::ExactCurveResult<_> {
                let source = RationalBezier2::from_homogeneous_controls(
                    [(0, 0, 1), (4, 8, 2), (4, 0, 1)]
                        .map(|(x, y, w)| hypercurve::HomogeneousControl2::new(r(x), r(y), r(w)))
                        .to_vec(),
                )?;
                let half = q(1, 2);
                let peak = Point2::new(r(2), q(8, 3));
                let up = source.elevated_to_degree(4)?;
                let reverse = up.reversed()?;
                let (a, b) = reverse.split_at_exact(&half)?;
                assert_eq!(a.end(), &peak);
                assert_eq!(b.start(), &peak);
                for (i, item) in [&source, &up, &reverse, &a, &b].into_iter().enumerate() {
                    let points = item.affine_control_points()?.expect("positive weights");
                    assert!(std::ptr::eq(
                        points,
                        item.clone().affine_control_points()?.unwrap()
                    ));
                    for (index, w) in item.weights().enumerate() {
                        assert!(std::ptr::eq(w, item.homogeneous_controls()[index].weight()));
                    }
                    assert!(item.axis_is_monotone(Axis2::X)?);
                    let turns = item.axis_monotone_parameters(Axis2::Y)?;
                    let midpoint = item.point_at(&half)?;
                    if i < 3 {
                        assert_eq!(turns.len(), 1);
                        assert_eq!(turns[0], half);
                        assert_eq!(midpoint, peak);
                    } else {
                        assert!(turns.is_empty());
                        assert_eq!(
                            midpoint,
                            Point2::new(q(if i == 3 { 30 } else { 14 }, 11), q(24, 11))
                        );
                    }
                }
                Ok(())
            })
        };
        #[cfg(feature = "dispatch-trace")]
        dispatch_trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let result = dispatch_trace::with_recording(work);
        #[cfg(not(feature = "dispatch-trace"))]
        let result = work();
        assert_eq!(
            result.unwrap().certainty,
            hypercurve::CurveCertainty::Certified
        );
        #[cfg(feature = "dispatch-trace")]
        {
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                30
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                98
            );
            assert_eq!(
                trace.path_count("rational", "dot_product", "word-sized"),
                45
            );
        }
    }
}
