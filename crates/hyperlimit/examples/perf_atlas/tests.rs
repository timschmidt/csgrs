//! Regressions for qualification and resource evidence published by the atlas.

use super::*;
use hyperlimit::{RefinementNeed, Sign};
use perf_atlas::Outcome;

/// Pair each normal component with its own signed translation and denominator.
#[test]
fn rational_plane_offset_preserves_axis_pairing_after_widening() {
    let frame = Frame {
        kind: Kind::Rational,
        bits: 4,
        exponent: 2,
        widen: Some((5.into(), [1, 2, -1].map(Int::from))),
        p: 3.into(),
        q: 5.into(),
        tau: [1, -2, -3].map(Int::from),
        tau_den: [3, 5, 7].map(Int::from),
    };
    let Term::Ready(value) = frame.offset(&[2, -3, 4].map(Int::from), &7.into()) else {
        panic!("expected a rational offset");
    };
    // The widened offset is 5·7 − (2 − 6 − 4) = 43.
    // The final offset is (43·3/5 − 2/3 − 6/5 + 12/7)/4.
    assert_eq!(
        value.exact_rational(),
        Some(Rational::fraction(2693, 420).unwrap())
    );
}

/// Two decisions at the same stage can have different certainty.
#[test]
fn refined_decisions_keep_their_certainty() {
    for certainty in [Certainty::Exact, Certainty::Approximate] {
        let receipt = PredicateOutcome::decided(false, certainty, Escalation::Refined);
        for note in [
            receipt.staged().success_note(),
            receipt.decided().success_note(),
        ] {
            assert_eq!(note, Some(format!("{certainty:?}")));
        }
    }
}

/// A mixed enclosure fails the uniform-sign probe with its decision receipt.
/// Refinement failures retain their own diagnostic at the same depth.
#[test]
fn enclosure_probes_distinguish_mixed_signs_from_refinement() {
    let zero = angle_addition_zero();
    let one = Real::one();
    let positive = uniform_sign(classify_interval_sign(&one, &one, STRICT));
    assert!(positive.succeeded());
    assert_eq!(positive.success_note().as_deref(), Some("Filtered"));

    let touching = uniform_sign(classify_ball_sign(&one, &one, STRICT).unwrap());
    let unknown = uniform_sign(classify_interval_sign(&zero, &one, STRICT));
    let qualified = uniform_sign(classify_interval_sign(&zero, &one, APPROX));
    for (probe, reason) in [
        (
            touching,
            "enclosure has mixed endpoint signs (Filtered at Filter)",
        ),
        (unknown, "RealRefinement at Filter"),
        (
            qualified,
            "enclosure has mixed endpoint signs (Approximate at Filter)",
        ),
    ] {
        assert!(!probe.succeeded());
        assert_eq!(probe.reason().as_deref(), Some(reason));
        assert_eq!(probe.shape().unwrap().depth, 1);
    }
}

/// An unresolved batch retains its length, maximum stage and the first missing decision.
#[test]
fn failed_batch_keeps_shape_and_reason() {
    let result = batch(vec![
        PredicateOutcome::decided(Sign::Zero, Certainty::Exact, Escalation::Exact),
        PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Filter),
        PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided),
    ]);
    assert!(!result.succeeded());
    let shape = result.shape().expect("shape of returned batch");
    assert_eq!((shape.nodes, shape.depth), (3, 4));
    let reason = result.reason().unwrap();
    for part in ["1", "Unsupported", "Filter"] {
        assert!(reason.contains(part), "{reason}");
    }
}

/// A batch note separates the three certainty classes, even when all cases have values.
#[test]
fn completed_batches_count_each_qualification() {
    let results = batch(vec![
        PredicateOutcome::decided(Sign::Zero, Certainty::Approximate, Escalation::Refined),
        PredicateOutcome::decided(Sign::Negative, Certainty::Filtered, Escalation::Filter),
        PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Structural),
    ]);
    assert!(results.succeeded());
    assert_eq!(
        results.success_note().as_deref(),
        Some("Exact 1, Filtered 1, Approximate 1")
    );
    let empty = batch(Vec::new());
    assert!(empty.succeeded());
    assert_eq!(empty.shape().unwrap(), perf_atlas::Shape::default());
}

/// Distinguish certified zero, strict refusal and terminal zero in the
/// diagnostic. Only a successful inverse has a scalar output shape.
#[test]
fn reciprocal_reports_domain_and_scalar_shape() {
    for policy in [STRICT, APPROX] {
        let failed = measured_reciprocal(&Real::zero(), policy);
        assert!(!failed.succeeded());
        assert_eq!(
            failed.reason().as_deref(),
            Some("DivideByZero (Exact at Structural)")
        );
        assert_eq!(failed.shape(), None);
        let ok = measured_reciprocal(&Real::from(4), policy);
        assert!(ok.succeeded());
        assert!(ok.success_note().is_some());
        let Staged::Predicate(PredicateOutcome::Decided { value, .. }) = &ok.value else {
            panic!("missing value")
        };
        assert_eq!(value.exact_rational(), Rational::fraction(1, 4).ok());
        assert_eq!(ok.shape(), reals_shape([value]));
    }
    let zero = angle_addition_zero();
    for (policy, reason) in [
        (STRICT, "RealRefinement at Undecided"),
        (APPROX, "DivideByZero (Approximate at Refined)"),
    ] {
        let refused = measured_reciprocal(&zero, policy);
        assert!(!refused.succeeded());
        assert_eq!(refused.reason().as_deref(), Some(reason));
        assert_eq!(refused.shape(), None);
    }
}

/// Dependent coincident planes cannot supply a projective point; parallel distinct planes can meet at infinity.
#[test]
fn projective_intersection_requires_nonzero_minors() {
    let plane = |x, y, z, d| {
        Plane3::new(
            Point3::new(Real::from(x), Real::from(y), Real::from(z)),
            Real::from(d),
        )
    };
    let a = plane(1i32, 0i32, 0i32, 0i32);
    let b = plane(0, 1, 0, 0);
    assert!(checked_projective(intersect_three_planes(&a, &b, &a)).is_err());
    let infinity = checked_projective(intersect_three_planes(&a, &b, &plane(1, 0, 0, -1))).unwrap();
    assert!(infinity.w.definitely_zero());
    assert!(!infinity.z.definitely_zero());
    let finite = checked_projective(intersect_three_planes(&a, &b, &plane(0, 0, 1, -2))).unwrap();
    assert_eq!(
        finite.to_affine_point().unwrap().z.exact_rational(),
        Some(Rational::new(2))
    );
}

/// A perfectly decided infeasible system fails a workload promising a feasible witness.
#[test]
fn feasibility_requires_the_planted_relation() {
    let left = Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), 0.into());
    let right = Plane3::new(Point3::new((-1).into(), 0.into(), 0.into()), 1.into());
    for policy in [STRICT, APPROX] {
        let feasible = measured_feasibility(std::slice::from_ref(&right), policy);
        assert!(feasible.succeeded());
        let Staged::Predicate(PredicateOutcome::Decided { value, .. }) = feasible.0 else {
            panic!("missing witness")
        };
        assert!(
            value
                .witness
                .unwrap()
                .x
                .certified_cmp_until(&Real::one(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_ge()
        );
        let rejected = measured_feasibility(&[left.clone(), right.clone()], policy);
        assert!(!rejected.succeeded());
        assert_eq!(
            rejected.reason().as_deref(),
            Some("expected feasible halfspaces")
        );
    }
}

/// The relation alone cannot replace a missing crossing point or a corrupted parameter ratio.
#[test]
fn crossing_requires_complete_event() {
    let plane = Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), 0.into());
    let a = Point3::new((-1).into(), 3.into(), 0.into());
    let b = Point3::new(2.into(), 6.into(), 0.into());
    let result = checked_crossing(intersect_segment_with_plane(&plane, &a, &b, STRICT));
    assert!(result.succeeded());
    let Staged::Predicate(PredicateOutcome::Decided {
        value: crossing,
        certainty: Certainty::Exact | Certainty::Filtered,
        ..
    }) = result
    else {
        panic!("expected certified crossing")
    };
    assert_eq!(
        crossing.point.as_ref().unwrap().y.exact_rational(),
        Some(Rational::new(4))
    );
    let mut damaged = crossing.clone();
    damaged.point = None;
    assert!(
        checked_crossing(damaged)
            .reason()
            .unwrap()
            .contains("MissingProperCrossingConstruction")
    );
    let mut damaged = crossing;
    damaged.parameter_ratio = None;
    assert!(!checked_crossing(damaged).succeeded());
    assert!(!checked_crossing(intersect_segment_with_plane(&plane, &b, &b, STRICT)).succeeded());
}

/// Replay the prepared sphere sweep where all random candidates missed.
/// Requiring the screened path avoids an impractically large lattice scan.
#[test]
fn sphere_prepared_regression() {
    let target = Int::from(109_352_434_724_985_677_408_777_930_614_u128);
    let mut rng = Rng::new(17_991_487_996_150_506_001);
    let v = screened_three_squares(&target, &target.sqrt(), &mut rng).unwrap();
    assert_eq!(dot(&v, &v), target);
}

/// Unit remainders and composite residuals such as 25 can defeat a prime-only search.
#[test]
fn small_three_square_inputs_complete() {
    assert_eq!(two_squares(&Int::from(9)), None);
    for n in (1..=130).filter(|n| matches!(n % 4, 1 | 2)) {
        let target = Int::from(n);
        let v = three_squares(&target, &mut Rng::new(10));
        assert_eq!(dot(&v, &v), target);
    }
}

/// Malformed lengths must never decode to a ragged simplex and an empty query.
#[test]
fn dimension_decoder_checks_every_row() {
    assert!(nd_rows(vec![Real::zero(); 7], 1).is_none());
    assert!(nd_rows(vec![Real::zero(); 9], 2).is_none());
    assert!(nd_rows(Vec::new(), 1).is_none());
    let (simplex, query) = nd_sphere_build((0..8).map(Real::from).collect());
    assert_eq!(simplex.len(), 3);
    assert!(simplex.iter().all(|row| row.len() == 2));
    assert_eq!(query, vec![Real::from(6), Real::from(7)]);
}

/// Coordinates and lengths share exact dyadic conversion at both binary64 boundaries.
#[test]
fn scaled_lattice_preserves_exact_binary64_values_only() {
    let one = Int::one();
    assert_eq!(scaled_f64(&one, -1074), Some(f64::from_bits(1)));
    assert_eq!(scaled_f64(&(-&one), -1074), Some(-f64::from_bits(1)));
    assert_eq!(scaled_f64(&Int::from(2), -1075), Some(f64::from_bits(1)));
    assert_eq!(scaled_f64(&Int::from(3), -1075), None);
    assert_eq!(scaled_f64(&one, 1024), None);
    assert_eq!(scaled_f64(&one, i64::MIN), None);
    assert_eq!(scaled_f64(&Int::zero(), i64::MAX), Some(0.0));
    assert_eq!(scaled_f64(&((&one << 53) + 1), 0), None);
    assert_eq!(scaled_f64(&(&one << 54), -54), Some(1.0));
}

/// Flipping the denominator sign negates the rational, including after reduction.
#[test]
fn rational_fixture_keeps_denominator_sign() {
    assert_eq!(
        ratio(&Int::from(4), &Int::from(-6)),
        Rational::fraction(-2, 3).unwrap()
    );
    assert_eq!(
        ratio(&Int::from(-4), &Int::from(-6)),
        Rational::fraction(2, 3).unwrap()
    );
}

/// Reference and native planar determinant probes use identical binary coordinates at each level.
#[test]
fn paired_binary64_orientation_agrees_at_exact_degeneracy_and_nearby() {
    let atlas = Atlas::new("hyperlimit", perf_atlas::Config::quick(), None);
    let stream = fixture_stream(&atlas, "orient2", Kind::F64);
    for k in [0.0, 48.0, DEG] {
        let mut native_rng = stream(k);
        let points = orient2_points(&mut native_rng, level(k));
        let frame = Frame::new(Kind::F64, ORIENT2_BITS, 0, &mut native_rng);
        let input = In2::new(Kind::F64, frame.points(&points), geo2_3);
        let mut ref_rng = stream(k);
        let ref_points = orient2_points(&mut ref_rng, level(k));
        let reference = raw2(
            &Frame::new(Kind::F64, ORIENT2_BITS, 0, &mut ref_rng),
            &ref_points,
        );
        assert_eq!(points, ref_points);
        let det = finite_reference(robust::orient2d(
            c2(reference[0]),
            c2(reference[1]),
            c2(reference[2]),
        ))
        .unwrap();
        let expected = if det < 0.0 {
            Sign::Negative
        } else if det > 0.0 {
            Sign::Positive
        } else {
            Sign::Zero
        };
        assert_eq!(expected == Sign::Zero, k == DEG);
        input.run(|g, _| {
            for (point, xy) in g.p.iter().zip(reference) {
                assert_eq!(point.x.to_f64_exact_dyadic(), Some(xy[0]));
                assert_eq!(point.y.to_f64_exact_dyadic(), Some(xy[1]));
            }
            assert_eq!(
                orient2(&g.p[0], &g.p[1], &g.p[2], STRICT).value(),
                Some(expected)
            );
        });
    }
    for invalid in [f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        assert!(finite_reference(invalid).is_err());
    }
}

/// A successful point keeps the constructor's evidence. A determinant with no
/// strict decision and a certified parallel pair fail the point workload distinctly.
#[test]
fn measured_supporting_line_meets_require_a_point() {
    let point = |x: i64, y: i64| Point2::new(Real::from(x), Real::from(y));
    let mut sites = [point(0, 0), point(1, 0), point(0, 1), point(1, -1)];
    let meet = measured_line_intersection(&sites, STRICT);
    assert!(meet.succeeded());
    assert_eq!(meet.success_note().as_deref(), Some("Exact"));
    assert!(meet.shape().is_some());
    sites[3] = point(1, 1);
    let miss = measured_line_intersection(&sites, STRICT);
    assert!(!miss.succeeded());
    assert_eq!(
        miss.reason().as_deref(),
        Some("lines have no unique intersection")
    );
    sites[2] = point(0, 0);
    sites[3].y = angle_addition_zero();
    assert!(matches!(
        measured_line_intersection(&sites, STRICT).value,
        Staged::Predicate(PredicateOutcome::Unknown { .. })
    ));
    assert_eq!(
        measured_line_intersection(&sites, PredicatePolicy::APPROXIMATE_512)
            .reason()
            .as_deref(),
        Some("approximately zero direction determinant")
    );
}

/// Keep the angle-addition identity symbolic to exercise a genuinely
/// unresolved strict turn and the policy-authorized terminal.
fn angle_addition_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// An approximate zero on the bottom edge of a rectangle must change
/// the measurement receipt. A line fails the expected geometry check.
#[test]
fn measured_turns_retain_qualification_and_failure_depth() {
    let point = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let mut sites = [
        point(0, 0),
        point(1, 0),
        point(2, 0),
        point(2, 2),
        point(0, 2),
    ];
    let exact = measured_ring_convexity(&sites, PredicatePolicy::APPROXIMATE_512);
    assert!(exact.succeeded());
    assert_eq!(exact.success_note().as_deref(), Some("Exact"));
    assert_eq!(exact.shape().unwrap().depth, 2);
    sites[2].y = angle_addition_zero();
    let unknown = measured_ring_convexity(&sites, STRICT);
    assert!(!unknown.succeeded());
    assert_eq!(
        unknown.reason().as_deref(),
        Some("RealRefinement at Undecided")
    );
    assert_eq!(unknown.shape().unwrap().depth, 4);
    let qualified = measured_ring_convexity(&sites, PredicatePolicy::APPROXIMATE_512);
    assert!(qualified.succeeded());
    assert_eq!(qualified.success_note().as_deref(), Some("Approximate"));
    assert_eq!(qualified.shape().unwrap().depth, 3);
    let line = measured_ring_convexity(&sites[..3], PredicatePolicy::APPROXIMATE_512);
    assert!(!line.succeeded());
    assert_eq!(
        line.reason().as_deref(),
        Some("degenerate ring (Approximate at Refined)")
    );
    assert_eq!(line.shape().unwrap().depth, 3);
}

/// Reversed winding and a query on an edge are decided but fail the
/// planted polygon expectations. Unknown and approximate failures keep
/// different reasons, and neither is counted as a successful measurement.
#[test]
fn polygon_measurements_require_the_expected_sign_and_location() {
    let points = [(0, 0), (0, 4), (4, 4), (4, 0)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let view = hyperlimit::RingView::direct(&points);
    let area =
        |outcome| measured_polygon_result(outcome, Sign::Positive, "expected positive ring area");
    let wrong = area(view.area_sign(STRICT));
    assert!(!wrong.succeeded());
    assert_eq!(
        wrong.reason().as_deref(),
        Some("expected positive ring area (Exact at Exact)")
    );
    let edge = Point2::new(0.into(), 2.into());
    assert!(
        !measured_polygon_result(
            view.locate_even_odd(&edge, STRICT),
            hyperlimit::RingPointLocation::Inside,
            "expected interior parity"
        )
        .succeeded()
    );
    assert!(
        !measured_polygon_result(
            classify_point_convex_polygon2(&points, &edge, STRICT),
            hyperlimit::ConvexPointLocation::Inside,
            "expected strict convex interior"
        )
        .succeeded()
    );
    let flat = [
        points[0].clone(),
        points[3].clone(),
        Point2::new(2.into(), angle_addition_zero()),
    ];
    let view = hyperlimit::RingView::direct(&flat);
    let unknown = area(view.area_sign(STRICT));
    assert!(!unknown.succeeded());
    assert_eq!(
        unknown.reason().as_deref(),
        Some("RealRefinement at Undecided")
    );
    let qualified = area(view.area_sign(PredicatePolicy::APPROXIMATE_512));
    assert!(!qualified.succeeded());
    assert_eq!(
        qualified.reason().as_deref(),
        Some("expected positive ring area (Approximate at Refined)")
    );
}
