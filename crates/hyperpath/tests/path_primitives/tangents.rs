//! Check oriented joins, residuals and unnormalized derivatives across path families.

use super::*;

/// Use axial vectors to check cross product, dot product and squared norm before
/// classifying scale, reversal, a right angle and a zero vector.
#[test]
fn tangent_alignment_classifies_exact_vector_relations() {
    let east = p(4, 0);
    let east_scaled = p(8, 0);
    let west = p(-2, 0);
    let north = p(0, 3);
    let zero = p(0, 0);

    assert_eq!(tangent_cross(&east, &north), r(12));
    assert_eq!(tangent_dot(&east, &west), r(-8));
    assert_eq!(tangent_norm_squared(&north), r(9));
    assert_eq!(
        classify_tangent_alignment(&east, &east_scaled, PredicatePolicy::STRICT),
        TangentAlignment::SameDirection
    );
    assert_eq!(
        classify_tangent_alignment(&east, &west, PredicatePolicy::STRICT),
        TangentAlignment::OppositeDirection
    );
    assert_eq!(
        classify_tangent_alignment(&east, &north, PredicatePolicy::STRICT),
        TangentAlignment::NotParallel
    );
    assert_eq!(
        classify_tangent_alignment(&east, &zero, PredicatePolicy::STRICT),
        TangentAlignment::Degenerate
    );
}

/// At both ends of the arc the cubic derivative is three times the counterclockwise
/// tangent. Alignment must ignore this positive scale.
#[test]
fn tangent_alignment_accepts_arc_and_bezier_hodographs() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let bezier = CubicBezier::new(p(3, 4), p(-1, 7), p(1, 7), p(-3, 4));

    assert_eq!(
        classify_tangent_alignment(
            &arc.start_tangent(),
            &bezier.derivative(BezierParameter::new(0, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentAlignment::SameDirection
    );
    assert_eq!(
        classify_tangent_alignment(
            &arc.end_tangent(),
            &bezier.derivative(BezierParameter::new(1, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentAlignment::SameDirection
    );
}

/// At (−3, 4) the outgoing cubic follows the incoming arc. Require both endpoint and
/// orientation evidence in the G1 report.
#[test]
fn tangent_join_classifies_endpoint_and_g1_continuity() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let bezier = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));

    assert_eq!(
        classify_tangent_join(
            arc.end(),
            &arc.end_tangent(),
            bezier.start(),
            &bezier.derivative(BezierParameter::new(0, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::G1Continuous,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::SameDirection),
        }
    );
}

/// The segment displacement (−4, 3) matches the arc's counterclockwise tangent at (3,
/// 4), giving a continuous join.
#[test]
fn tangent_join_accepts_line_to_arc_continuity() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(
        classify_tangent_join(
            line.end(),
            &line.end_tangent(),
            arc.start(),
            &arc.start_tangent(),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::G1Continuous,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::SameDirection),
        }
    );
}

/// Separated endpoints skip tangent classification. Check the alignment
/// evidence for perpendicular directions at a common point and a
/// vanishing incoming tangent.
#[test]
fn tangent_join_reports_mismatch_corner_and_degenerate_cases() {
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(1, 0),
            &p(1, 0),
            &p(1, 0),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::EndpointMismatch,
            endpoints_equal: Some(false),
            alignment: None,
        }
    );
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(1, 0),
            &p(0, 0),
            &p(0, 1),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::Corner,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::NotParallel),
        }
    );
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(0, 0),
            &p(0, 0),
            &p(1, 0),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::DegenerateTangent,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::Degenerate),
        }
    );
}

/// Replay the cross-product constraint for a multiple of (3, 4) and a vertical target
/// giving residual 15.
#[test]
fn tangent_alignment_problem_certifies_exact_cross_residual() {
    let satisfied = tangent_alignment_problem(p(3, 4), p(6, 8));
    let violated = tangent_alignment_problem(p(3, 4), p(0, 5));

    let parallel = certify_tangent_alignment_candidate(&satisfied);
    let transverse = certify_tangent_alignment_candidate(&violated);
    assert!(
        parallel.all_satisfied(),
        "parallel tangent residual should certify"
    );
    assert!(
        transverse.has_certified_violation(),
        "nonparallel tangent residual should violate"
    );
    for (report, expected) in [(parallel, 0), (transverse, 15)] {
        assert_eq!(report.rows.len(), 1);
        assert_eq!(report.rows[0].constraint_index, 0);
        assert_eq!(report.rows[0].signed_residual, Some(r(expected)));
    }
}

/// Both targets have zero cross product. The strict dot constraint accepts only the
/// positive multiple.
#[test]
fn oriented_tangent_alignment_problem_rejects_opposite_direction() {
    let same = oriented_tangent_alignment_problem(p(3, 4), p(6, 8));
    let opposite = oriented_tangent_alignment_problem(p(3, 4), p(-6, -8));

    assert!(certify_tangent_alignment_candidate(&same).all_satisfied());
    assert!(certify_tangent_alignment_candidate(&opposite).has_certified_violation());
}

/// Perturb the endpoint and reverse the tangent independently. Either change must
/// violate the previously satisfied G1 constraints.
#[test]
fn g1_join_problem_certifies_endpoint_and_oriented_tangent() {
    let satisfied = g1_join_problem(p(3, 4), p(-4, 3), p(3, 4), p(-8, 6));
    let endpoint_mismatch = g1_join_problem(p(3, 4), p(-4, 3), p(3, 5), p(-8, 6));
    let tangent_reversed = g1_join_problem(p(3, 4), p(-4, 3), p(3, 4), p(8, -6));

    // Hypersolve negates a strict lower-bound residual. The last row
    // must therefore be negative for the two aligned vectors.
    for (model, residuals, failure) in [
        (satisfied, [0, 0, 0, -50], None),
        (endpoint_mismatch, [0, -1, 0, -50], Some(1)),
        (tangent_reversed, [0, 0, 0, 50], Some(3)),
    ] {
        let report = certify_g1_join_candidate(&model);
        assert_eq!(report.all_satisfied(), failure.is_none());
        assert_eq!(report.has_certified_violation(), failure.is_some());
        assert_eq!(report.rows.len(), residuals.len());
        for (i, row) in report.rows.iter().enumerate() {
            assert_eq!(row.constraint_index, i);
            assert_eq!(row.signed_residual, Some(r(residuals[i])));
            assert_eq!(row.status.is_certified_violation(), failure == Some(i));
            assert_eq!(row.status.is_certified_satisfied(), failure != Some(i));
        }
    }
}

/// Check both joins in a line, arc and cubic chain. Changing only the cubic's start
/// tangent puts the first corner at the second join.
#[test]
fn tangent_chain_reports_all_g1_and_first_bad_join() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let cubic = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let spans = vec![
        TangentSpan::from_line_segment(&line),
        TangentSpan::from_explicit_arc(&arc),
        TangentSpan::from_cubic_bezier(&cubic),
    ];

    let report = classify_tangent_chain(&spans, PredicatePolicy::STRICT);
    assert_eq!(report.joins.len(), 2);
    assert!(report.all_g1_continuous());
    assert_eq!(report.first_non_g1_join(), None);

    let mut broken = spans;
    broken[2].start_tangent = p(0, 1);
    let broken_report = classify_tangent_chain(&broken, PredicatePolicy::STRICT);
    assert!(!broken_report.all_g1_continuous());
    assert_eq!(broken_report.first_non_g1_join(), Some(1));
    assert_eq!(broken_report.joins[1].class, TangentJoinClass::Corner);
}

/// Replay both joins through the solver. Moving only the final span's start must certify
/// an endpoint violation at the second join.
#[test]
fn g1_chain_certification_replays_every_adjacent_join() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let cubic = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let spans = vec![
        TangentSpan::from_line_segment(&line),
        TangentSpan::from_explicit_arc(&arc),
        TangentSpan::from_cubic_bezier(&cubic),
    ];

    let report = certify_g1_chain(&spans);
    assert_eq!(report.joins.len(), 2);
    assert!(report.all_certified());
    assert_eq!(report.first_uncertified_join(), None);

    let mut broken = spans;
    broken[2].start = p(-3, 5);
    let broken_report = certify_g1_chain(&broken);
    assert!(!broken_report.all_certified());
    assert_eq!(broken_report.first_uncertified_join(), Some(1));
    assert!(broken_report.joins[1].has_certified_violation());
}

/// Check both endpoints and unnormalized tangents for a line, a quarter turn, polynomial
/// spans of degree two and three and a weight-two conic.
#[test]
fn tangent_span_constructors_retain_primitive_endpoint_hodographs() {
    let line = strict_segment!(p(0, 0), p(3, 4));
    let line_span = TangentSpan::from_line_segment(&line);
    assert_eq!(line_span.start, p(0, 0));
    assert_eq!(line_span.start_tangent, p(3, 4));
    assert_eq!(line_span.end, p(3, 4));
    assert_eq!(line_span.end_tangent, p(3, 4));

    let cardinal = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let cardinal_span = TangentSpan::from_cardinal_arc(&cardinal);
    assert_eq!(cardinal_span.start, p(5, 0));
    assert_eq!(cardinal_span.start_tangent, p(0, 5));
    assert_eq!(cardinal_span.end, p(0, 5));
    assert_eq!(cardinal_span.end_tangent, p(-5, 0));

    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let quadratic_span = TangentSpan::from_quadratic_bezier(&quadratic);
    assert_eq!(quadratic_span.start, p(0, 0));
    assert_eq!(quadratic_span.start_tangent, p(4, 8));
    assert_eq!(quadratic_span.end, p(4, 0));
    assert_eq!(quadratic_span.end_tangent, p(4, -8));

    let cubic = CubicBezier::new(p(0, 0), p(2, 4), p(6, 4), p(8, 0));
    let cubic_span = TangentSpan::from_cubic_bezier(&cubic);
    assert_eq!(cubic_span.start, p(0, 0));
    assert_eq!(cubic_span.start_tangent, p(6, 12));
    assert_eq!(cubic_span.end, p(8, 0));
    assert_eq!(cubic_span.end_tangent, p(6, -12));

    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();
    let conic_span = TangentSpan::from_rational_quadratic_bezier(&conic).unwrap();
    assert_eq!(conic_span.start, p(0, 0));
    assert_eq!(conic_span.start_tangent, p(8, 16));
    assert_eq!(conic_span.end, p(4, 0));
    assert_eq!(conic_span.end_tangent, p(8, -16));
}
