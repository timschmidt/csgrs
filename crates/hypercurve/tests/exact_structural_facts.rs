//! Exact scalar, segment and region facts used by native planar queries.

/// Exact literal macros and policy-scoped query helpers.
#[macro_use]
mod support;
use hypercurve::{
    Aabb2, BezierEndpoint, BulgeVertex2, CancellationToken, CircularArc2, Classification, Contour2,
    CubicBezier2, CurveFamily2, CurveOperation2, CurveRegion2, CurveString2, EndpointTangent2,
    ExactCurveError, FillRule, LineLineIntersection, LineSeg2, Point2, PredicatePolicy,
    QuadraticBezier2, RationalQuadraticBezier2, Real, Segment2, SegmentKind,
    SymbolicDependencyMask, UncertaintyReason, WorkBudget, WorkKind, ZeroKnowledge,
};

use hypersolve::work_budget::{consume, with_budget};

/// Check the complete single-operand diagnostic at the public boundary.
#[track_caller]
fn assert_blocked<T: std::fmt::Debug>(
    result: hypercurve::ExactCurveResult<T>,
    operation: CurveOperation2,
    family: Option<CurveFamily2>,
    reason: UncertaintyReason,
) {
    let Err(ExactCurveError::Blocked(blocker)) = result else {
        panic!("expected a blocker, got {result:?}");
    };
    assert_eq!(blocker.operation(), operation);
    assert_eq!(blocker.family(), family);
    assert_eq!(blocker.counterpart_family(), None);
    assert_eq!(blocker.reason(), reason);
}

/// Lift an integer without rounding.
fn r(value: i32) -> Real {
    value.into()
}

/// Construct a point with exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Pair the integer vertex with its outgoing signed bulge.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), r(bulge))
}

/// Require certified predicate results for the region and intersection queries.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// A tangent is structurally nonzero if either coordinate is known nonzero, including π.
#[test]
fn endpoint_tangents_use_canonical_scalar_zero_knowledge() {
    for (dx, dy, expected) in [
        (r(0), r(0), ZeroKnowledge::Zero),
        (Real::pi(), r(0), ZeroKnowledge::NonZero),
        (r(0), r(-1), ZeroKnowledge::NonZero),
    ] {
        let status: ZeroKnowledge = EndpointTangent2::new(dx, dy).zero_status();
        assert_eq!(status, expected);
    }
}

/// Thirds share a rational denominator. A coordinate of π retains a symbolic dependency.
#[test]
fn point_facts_preserve_exact_scale_and_symbolic_dependencies() {
    let rational = Point2::new(r!(1 / 3), r!(2 / 3));
    let rational_facts = rational.structural_facts();

    assert!(rational_facts.all_exact_rational());
    assert!(rational_facts.has_shared_denominator_schedule());
    assert_eq!(rational_facts.known_zero_mask, 0);
    assert_eq!(
        rational_facts.symbolic_dependencies,
        SymbolicDependencyMask::NONE
    );

    let symbolic = Point2::new(Real::pi(), Real::one());
    let symbolic_facts = symbolic.structural_facts();
    assert!(!symbolic_facts.all_exact_rational());
    assert!(
        symbolic_facts
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
}

/// The horizontal segment has only its y difference known zero. The diagonal changes both coordinates.
#[test]
fn line_segment_facts_certify_axis_alignment_without_float_predicates() {
    let horizontal = LineSeg2::try_new(p(0, 3), p(8, 3)).unwrap();
    let facts = horizontal.structural_facts();

    assert_eq!(facts.delta_known_zero_mask, 0b10);
    assert!(facts.is_axis_aligned());
    assert!(facts.coordinate_exact.all_exact_rational);

    let diagonal = LineSeg2::try_new(p(0, 0), p(8, 3)).unwrap();
    assert!(!diagonal.structural_facts().is_axis_aligned());
}

/// A line followed by a semicircle inherits π and has two certified segment boxes.
#[test]
fn curve_query_facts_summarize_segment_families_and_dependencies() {
    let line = Segment2::Line(
        LineSeg2::try_new(
            Point2::new(Real::pi(), Real::zero()),
            Point2::new(Real::pi(), r(4)),
        )
        .unwrap(),
    );
    let arc = Segment2::from_bulge(
        Point2::new(Real::pi(), r(4)),
        Point2::new(Real::pi() + Real::from(2_i8), r(4)),
        r(1),
    )
    .unwrap();
    let curve = CurveString2::try_new(vec![line, arc]).unwrap();

    let facts = hypercurve::CurveString2::structural_facts(&curve).unwrap();

    assert_eq!(curve.segments().len(), 2);
    assert_eq!(facts.segment_kinds.lines, 1);
    assert_eq!(facts.segment_kinds.arcs, 1);
    assert_eq!(facts.segment_kinds.total(), 2);
    // Hyperreal canonicalizes the arc-cardinal `pi +/- atan` forms before an
    // optional predicate backend is needed, certifying the complete curve box.
    assert_eq!(facts.decided_segment_box_count, 2);
    assert!(facts.has_decided_curve_box);

    assert!(!facts.all_exact_rational());
    assert!(
        facts
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
}

/// Check one material rectangle, its four rational edges, a decided box and a strict interior point.
#[test]
fn region_facts_preserve_all_line_exact_grid_shape() {
    let contour = Contour2::from_bulge_vertices_with_fill_rule(
        &[
            vertex(0, 0, 0),
            vertex(4, 0, 0),
            vertex(4, 3, 0),
            vertex(0, 3, 0),
        ],
        FillRule::NonZero,
    )
    .unwrap();
    let region = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_material_contours(vec![contour])
    })
    .unwrap()
    .into_value();
    let facts = crate::support::under(&policy(), || region.structural_facts())
        .unwrap()
        .into_value();

    assert_eq!(region.boundary_loops()[0].len(), 4);
    assert_eq!(facts.material_contour_count, 1);
    assert_eq!(facts.hole_contour_count, 0);
    assert_eq!(facts.segment_kinds.lines, 4);
    assert_eq!(facts.segment_kinds.arcs, 0);
    assert!(facts.segment_kinds.all_lines());
    assert!(facts.scalar_exact.all_exact_rational);
    assert_eq!(facts.symbolic_dependencies, SymbolicDependencyMask::NONE);
    assert!(facts.has_decided_region_box);

    assert_eq!(
        crate::support::under(&policy(), || region.classify_point(&p(1, 1).into()))
            .unwrap()
            .into_value(),
        hypercurve::RegionPointLocation::Inside
    );
}

/// Inspect a vertical line and a semicircle of unit radius through the segment interface.
#[test]
fn native_segment_facts_evidence_kind_specific_shape() {
    let line = Segment2::Line(LineSeg2::try_new(p(0, 0), p(0, 5)).unwrap());
    let line_facts = line.structural_facts();
    assert_eq!(line_facts.kind, SegmentKind::Line);
    assert!(line_facts.axis_aligned_line);
    assert!(!line_facts.radius_squared_exact_rational);

    let arc = Segment2::from_bulge(p(-1, 0), p(1, 0), r(1)).unwrap();
    let arc_facts = arc.structural_facts();
    assert_eq!(arc_facts.kind, SegmentKind::Arc);
    assert!(arc_facts.radius_squared_exact_rational);
}

/// Opposite signed π bulges select opposite traversals while preserving symbolic data.
#[test]
fn symbolic_bulge_sign_selects_arc_orientation_exactly() {
    let positive = Segment2::from_bulge(p(-1, 0), p(1, 0), Real::pi()).unwrap();
    assert!(!positive.structural_facts().radius_squared_exact_rational);
    let Segment2::Arc(positive) = positive else {
        panic!("nonzero symbolic bulge should produce an arc");
    };
    assert!(!positive.is_clockwise());
    assert!(
        positive
            .structural_facts()
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );

    let negative = Segment2::from_bulge(p(-1, 0), p(1, 0), -Real::pi()).unwrap();
    let Segment2::Arc(negative) = negative else {
        panic!("nonzero symbolic bulge should produce an arc");
    };
    assert!(negative.is_clockwise());
}

/// Collinear closed segments separated by one trillionth remain disjoint.
#[test]
fn certified_line_parameters_keep_tiny_exact_endpoint_gap() {
    let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    let left = LineSeg2::try_new(
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::zero()),
    )
    .unwrap();
    let right = LineSeg2::try_new(
        Point2::new(Real::one() + tiny.clone(), Real::zero()),
        Point2::new(Real::from(2_i8), Real::zero()),
    )
    .unwrap();

    assert_eq!(
        crate::support::under_value(&policy(), || left.intersect_line(&right)).unwrap(),
        LineLineIntersection::None,
        "certified parameter ordering must not collapse a tiny exact gap"
    );
}

/// The shared endpoint is at parameter one on the first segment and zero on the second.
#[test]
fn certified_line_parameters_retain_exact_endpoint_touch() {
    let left = LineSeg2::try_new(
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::zero()),
    )
    .unwrap();
    let right = LineSeg2::try_new(
        Point2::new(Real::one(), Real::zero()),
        Point2::new(Real::from(2_i8), Real::zero()),
    )
    .unwrap();

    let intersection =
        crate::support::under_value(&policy(), || left.intersect_line(&right)).unwrap();
    let LineLineIntersection::Point {
        point,
        a_param,
        b_param,
        kind,
    } = intersection
    else {
        panic!("expected a certified endpoint touch");
    };
    assert_eq!(kind, hypercurve::IntersectionKind::Endpoint);
    assert_eq!(point, p(1, 0));
    assert_eq!(a_param, Real::one());
    assert_eq!(b_param, Real::zero());
}

/// Only a zero component paired with a proved nonzero one defines an axis direction.
#[test]
fn axis_alignment_requires_a_direction() {
    let collapsed = LineSeg2::new_unchecked(p(4, 5), p(4, 5));
    let uncertain =
        LineSeg2::try_new(p(0, 0), pt!(support::terminally_unresolved_zero(), 0)).unwrap();
    for (line, zero, unknown) in [(collapsed, 3, 0), (uncertain, 2, 1)] {
        let facts = line.structural_facts();
        assert_eq!(facts.delta_known_zero_mask, zero);
        assert_eq!(facts.delta_unknown_zero_mask, unknown);
        assert!(!facts.is_axis_aligned(), "{facts:?}");
        assert!(!Segment2::Line(line).structural_facts().axis_aligned_line);
    }
}

/// Either proved nonzero component suffices even when the other square is unresolved.
#[test]
fn tangent_component_evidence_survives_an_opaque_coordinate() {
    let unknown = support::terminally_unresolved_zero();
    assert_eq!(unknown.zero_status(), ZeroKnowledge::Unknown);
    for (dx, dy) in [(unknown.clone(), r(1)), (r(-1), unknown)] {
        assert_eq!(
            EndpointTangent2::new(dx, dy).zero_status(),
            ZeroKnowledge::NonZero
        );
    }
}

/// Each polynomial interpolation refusal names the operation and family.
#[test]
fn quadratic_fit_reports_the_interpolation_operation() {
    for t in [r(-1), r(0), r(1), r(2)] {
        let fit = QuadraticBezier2::interpolate_point_at_parameter(p(0, 0), t, p(1, 1), p(2, 0));
        assert_blocked(
            fit,
            CurveOperation2::Interpolation,
            Some(CurveFamily2::QuadraticBezier),
            UncertaintyReason::Boundary,
        );
    }
}

/// A cancelled fit cannot publish the computed control. Retry without any refinement.
#[test]
fn cancelled_quadratic_fit_retains_the_work_error() {
    let fit =
        || QuadraticBezier2::interpolate_point_at_parameter(p(0, 0), r!(1 / 2), p(1, 1), p(2, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let run = hypercurve::evaluate_with_cancellable_budget(
            policy,
            WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                assert_blocked(
                    fit(),
                    CurveOperation2::Interpolation,
                    Some(CurveFamily2::QuadraticBezier),
                    UncertaintyReason::BudgetExhausted,
                );
            },
        );
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = hypercurve::evaluate_with_budget(policy, WorkBudget::ZERO, fit)
            .result
            .unwrap()
            .certified()
            .unwrap()
            .unwrap();
        assert_eq!(retry.control(), &p(1, 2));
        assert_eq!(retry.point_at(r!(1 / 2)).unwrap(), p(1, 1));
    }
}

/// A denial must stop a cheap point comparison even for an exact endpoint.
#[test]
fn denied_parameter_queries_are_retryable() {
    let q = QuadraticBezier2::new(p(0, 0), p(1, 1), p(2, 0));
    let c = CubicBezier2::new(p(0, 0), p(1, 1), p(2, 1), p(3, 0));
    let conic =
        RationalQuadraticBezier2::try_new(p(0, 0), p(1, 1), p(2, 0), r(1), r(-1), r(1)).unwrap();
    let queries = || {
        [
            (
                CurveFamily2::QuadraticBezier,
                q.contains_point_at_parameter(&p(0, 0), r(0)),
            ),
            (
                CurveFamily2::CubicBezier,
                c.contains_point_at_parameter(&p(0, 0), r(0)),
            ),
            (
                CurveFamily2::RationalQuadraticBezier,
                conic.contains_point_at_parameter(&p(0, 0), r(0)),
            ),
        ]
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            let result = hypercurve::evaluate_under(policy, queries)
                .certified()
                .unwrap();
            for (family, value) in result {
                assert_blocked(
                    value,
                    CurveOperation2::Classification,
                    Some(family),
                    UncertaintyReason::BudgetExhausted,
                );
            }
            assert_blocked(
                conic.point_at(r(0)),
                CurveOperation2::Evaluation,
                Some(CurveFamily2::RationalQuadraticBezier),
                UncertaintyReason::BudgetExhausted,
            );
        });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retry = hypercurve::evaluate_with_budget(policy, WorkBudget::ZERO, queries)
            .result
            .unwrap()
            .certified()
            .unwrap();
        for (_, result) in retry {
            assert!(result.unwrap());
        }
        assert_eq!(conic.point_at(r(0)).unwrap(), p(0, 0));
        assert_blocked(
            conic.contains_point_at_parameter(&p(0, 0), r!(1 / 2)),
            CurveOperation2::Classification,
            Some(CurveFamily2::RationalQuadraticBezier),
            UncertaintyReason::Boundary,
        );
    }
}

/// Control hulls and native region facts are attempted classifications even with warm bounds.
#[test]
fn denied_broad_phase_queries_preserve_the_work_error() {
    let q = QuadraticBezier2::new(p(0, 0), p(1, 1), p(2, 0));
    let c = CubicBezier2::new(p(0, 0), p(1, 1), p(2, 1), p(3, 0));
    let empty = CurveRegion2::empty();
    let facts = empty.structural_facts().unwrap();
    let run = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        for hull in [q.control_hull_box(), c.control_hull_box()] {
            assert_eq!(
                hull,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        }
        assert_blocked(
            empty.structural_facts(),
            CurveOperation2::Classification,
            None,
            UncertaintyReason::BudgetExhausted,
        );
    });
    assert_eq!(run.result.unwrap_err().kind(), WorkKind::AlgebraicPromotion);
    assert_eq!(empty.structural_facts().unwrap(), facts);
    assert!(matches!(q.control_hull_box(), Classification::Decided(_)));
    assert!(matches!(c.control_hull_box(), Classification::Decided(_)));
}

/// Derivative scaling must retain the same component evidence as polynomial endpoints.
#[test]
fn derivative_scaling_preserves_a_proved_nonzero_component() {
    let v = hypercurve::CurveDerivative2::new(r(3), support::terminally_unresolved_zero());
    assert_eq!(v.zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(v.scaled(&r(-2)).zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(v.scaled(&r(0)).zero_status(), ZeroKnowledge::Zero);
}

/// Iteration can revoke the operation after the entry check, even for a singleton.
#[test]
fn point_box_checks_work_before_publishing_the_last_bound() {
    let token = CancellationToken::new();
    let point = p(1, 2);
    let run =
        hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let bbox = Aabb2::from_points(std::iter::once_with(|| {
                token.cancel();
                &point
            }));
            assert_eq!(
                bbox,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
    assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(
        Aabb2::from_points([&point]),
        Classification::Decided(Aabb2::from_point(point))
    );
}

/// A rational squared radius can describe an irrational radius, with no stored bulge.
#[test]
fn arc_snapshot_counts_squared_radius_and_optional_bulge() {
    let arc = CircularArc2::try_from_center(p(1, 1), p(-1, 1), p(0, 0), false).unwrap();
    let facts = arc.structural_facts();
    assert_eq!(arc.radius_squared(), r(2));
    assert!(facts.radius_squared_exact_rational);
    assert_eq!(facts.scalar_exact.len, 7);
    assert!(!facts.has_source_bulge);
    assert_eq!(arc.clone().structural_facts(), facts);
    assert!(
        Segment2::Arc(arc)
            .structural_facts()
            .radius_squared_exact_rational
    );
    let semicircle = Segment2::from_bulge(p(0, 0), p(2, 0), r(1)).unwrap();
    assert_eq!(semicircle.structural_facts().scalar_exact.len, 8);
    let mixed = pt!(0, r!(1 / 2)).structural_facts();
    assert!(mixed.all_exact_rational());
    assert!(!mixed.has_shared_denominator_schedule());
}

/// Three edges (1,0), (0,2), (3,0) have just the outer pair parallel.
#[test]
fn control_masks_are_indexed_in_bernstein_order() {
    let cubic = CubicBezier2::new(p(0, 0), p(1, 0), p(1, 2), p(4, 2));
    let facts = cubic.structural_facts();
    assert_eq!(facts.coordinate_exact.len, 8);
    assert_eq!(facts.derivative_known_zero_mask, 0b10_01_10);
    assert_eq!(facts.derivative_known_nonzero_mask, 0b01_10_01);
    assert_eq!(facts.derivative_unknown_zero_mask, 0);
    assert_eq!(facts.second_difference_known_nonzero_mask, 15);
    assert_eq!(facts.curvature_known_zero_mask, 0b010);
    assert_eq!(facts.curvature_known_nonzero_mask, 0b101);
    assert_eq!(facts.curvature_unknown_zero_mask, 0);
    let folded = QuadraticBezier2::new(p(0, 3), p(2, 3), p(0, 3));
    let facts = folded.structural_facts();
    assert!(facts.derivative_y_components_known_zero());
    assert!(facts.endpoints_known_coincident());
    assert_eq!(folded.point_at(r!(1 / 2)).unwrap(), p(1, 3));
    assert_eq!(folded.endpoint_tangent(BezierEndpoint::End).dx(), &r(-4));
}

/// Quadratic interpolation and cubic Hermite control recovery preserve
/// derivatives, extrapolation and a second evaluation after subdivision.
#[test]
fn polynomial_constraints_replay_at_exact_parameters() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = hypercurve::evaluate_under(policy, || {
            let q = QuadraticBezier2::interpolate_point_at_parameter(
                p(0, 0),
                r!(1 / 3),
                p(2, 4),
                p(6, 0),
            )
            .unwrap();
            assert_eq!(q.control(), &p(3, 9));
            assert_eq!(q.point_at(r!(1 / 3)).unwrap(), p(2, 4));
            assert!(q.contains_point_at_parameter(&p(12, -36), r(2)).unwrap());
            let midpoint = pt!(3, r!(9 / 2));
            let fitted =
                QuadraticBezier2::interpolate_midpoint(p(0, 0), midpoint.clone(), p(6, 0)).unwrap();
            assert_eq!(fitted.point_at(r!(1 / 2)).unwrap(), midpoint);
            assert_eq!(fitted, q);
            let (left, right) = q.split_at_exact(r!(1 / 3)).unwrap();
            assert_eq!(left.end(), &p(2, 4));
            assert_eq!(right.start(), left.end());
            assert_eq!(right.point_at(r!(1 / 4)).unwrap(), midpoint);
            let a = EndpointTangent2::new(r(3), r(6));
            let b = EndpointTangent2::new(r(3), r(-6));
            let c =
                CubicBezier2::interpolate_hermite(p(0, 0), a.clone(), p(3, 0), b.clone()).unwrap();
            assert_eq!(c.control1(), &p(1, 2));
            assert_eq!(c.control2(), &p(2, 2));
            assert_eq!(c.endpoint_tangent(BezierEndpoint::Start), a);
            assert_eq!(c.endpoint_tangent(BezierEndpoint::End), b);
            assert!(c.contains_point_at_parameter(&p(6, -12), r(2)).unwrap());
        });
        assert!(run.is_certified());
    }
}

/// An unresolved comparison with the lower endpoint differs from a proved domain violation.
#[test]
fn unresolved_interpolation_order_is_policy_scoped() {
    let t = support::terminally_unresolved_zero();
    let fit =
        || QuadraticBezier2::interpolate_point_at_parameter(p(0, 0), t.clone(), p(1, 1), p(2, 0));
    assert_blocked(
        fit(),
        CurveOperation2::Interpolation,
        Some(CurveFamily2::QuadraticBezier),
        UncertaintyReason::Ordering,
    );
    let provisional = hypercurve::provisional(fit);
    assert!(!provisional.is_certified());
    assert_blocked(
        provisional.into_unverified(),
        CurveOperation2::Interpolation,
        Some(CurveFamily2::QuadraticBezier),
        UncertaintyReason::Boundary,
    );
    assert_blocked(
        fit(),
        CurveOperation2::Interpolation,
        Some(CurveFamily2::QuadraticBezier),
        UncertaintyReason::Ordering,
    );
}
