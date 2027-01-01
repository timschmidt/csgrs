//! Distinguish direct line contacts from isolated cubic support roots.
//! Check clipping, independent source orders, overlap visits and the
//! exact parameters that permit native subdivision. Exercise refusal
//! and retry through the direct and mixed schedules.

use super::{p, pq, r, represented_roots::assert_selects, rq};
use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperpath::{
    CubicBezier, CurveArrangementCellFaceClass, LineCubicAlgebraicPointDomain,
    LineCubicAlgebraicRootDomain, LineCubicBezierAlgebraicBreakpointDomain,
    LineCubicBezierAlgebraicBreakpointOrderClass,
    LineCubicBezierAlgebraicBreakpointSequenceBlocker,
    LineCubicBezierAlgebraicBreakpointSequenceClass,
    LineCubicBezierAlgebraicBreakpointSequenceSource,
    LineCubicBezierAlgebraicOverlapBreakpointDomain,
    LineCubicBezierAlgebraicOverlapBreakpointOrderClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    LineCubicBezierAlgebraicOverlapSourceSpanBoundary, LineCubicBezierAlgebraicSourceSpanBoundary,
    LineCubicBezierIntersectionClass, LineCubicBezierInverseBoundarySource,
    LineCubicBezierSupportOverlapMonotonicity, LineMixedBezierArrangementError, LinePathSegment,
    LineRationalQuadraticBezierIntersectionClass, RationalQuadraticBezier,
    arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_mixed_beziers,
    arrange_line_segments_with_rational_quadratic_beziers,
    intersect_axis_aligned_line_cubic_bezier, intersect_line_cubic_bezier,
};
use hyperreal::Real;
use hypersolve::AlgebraicRootPolynomialImageStatus;

/// Check both inclusive bounds under strict comparison. An unresolved order fails the assertion.
fn assert_interval_contains(value: Real, lower: &Real, upper: &Real) {
    assert!(
        matches!(
            compare_reals(lower, &value, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ),
        "lower bound should be <= expected value"
    );
    assert!(
        matches!(
            compare_reals(&value, upper, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ),
        "expected value should be <= upper bound"
    );
}

/// The degree-elevated arch reaches height 9/4 at both quarter points.
#[test]
fn line_cubic_bezier_intersection_finds_quadratic_secant_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 9, 4), pq(8, 1, 9, 4));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::TwoPoints);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(2, 1, 9, 4));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, pq(6, 1, 9, 4));
}

/// Retain one visit at the regular maximum of the degree-elevated arch.
#[test]
fn line_cubic_bezier_intersection_classifies_quadratic_tangent() {
    let tangent_curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let tangent_line = strict_segment!(p(0, 3), p(8, 3));

    let report = intersect_axis_aligned_line_cubic_bezier(
        &tangent_line,
        &tangent_curve,
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 2));
    assert_eq!(report.intersections[0].point, p(4, 3));
}

/// The cubic control polygon already represents (8t, 12t(1−t)).
/// Substitution into y = 1 + x/2 gives roots 1/6 and 1/2.
#[test]
fn line_cubic_bezier_intersection_solves_general_diagonal_quadratic_secant() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let axis_report =
        intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);
    assert_eq!(axis_report.class, LineCubicBezierIntersectionClass::Unknown);

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::TwoPoints);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 6));
    assert_eq!(report.intersections[0].point, pq(4, 3, 5, 3));
    assert_eq!(report.intersections[1].parameter, rq(1, 2));
    assert_eq!(report.intersections[1].point, p(4, 3));
}

/// The diagonal y=x+1/3 touches the elevated arch at t=1/6.
#[test]
fn line_cubic_bezier_intersection_solves_general_diagonal_quadratic_tangent() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 1, 3), pq(3, 1, 10, 3));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 6));
    assert_eq!(report.intersections[0].point, pq(4, 3, 5, 3));
}

/// Interior inverse values on a genuine diagonal cubic lack direct split witnesses.
#[test]
fn line_cubic_bezier_intersection_keeps_general_collinear_overlap_unknown() {
    let curve = CubicBezier::new(p(0, 0), p(1, 1), p(7, 7), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// The trisection controls make projected position affine on the diagonal.
#[test]
fn line_cubic_bezier_intersection_promotes_general_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 2));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 6));
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// A segment covering the whole monotone cubic uses its original parameter endpoints.
#[test]
fn line_cubic_bezier_intersection_promotes_general_nonlinear_endpoint_overlap() {
    let curve = CubicBezier::new(p(0, 0), p(1, 1), p(7, 7), p(8, 8));
    let line = strict_segment!(p(-1, -1), p(9, 9));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 8));
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// The returning diagonal cubic covers the segment twice. The direct predicate leaves
/// the class unknown and supplies no isolated roots or overlap record.
#[test]
fn line_cubic_bezier_intersection_keeps_general_nonmonotone_overlap_unknown() {
    let curve = CubicBezier::new(p(0, 0), p(8, 8), p(0, 0), p(0, 0));
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// Invert the affine chart at quarter and three-quarter distance along the cubic.
#[test]
fn line_cubic_bezier_intersection_promotes_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 0, 1), pq(16, 3, 0, 1), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 0));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 0));
}

/// Containing the full monotone image permits the two native endpoints. The larger line's
/// inverse boundaries lie outside the cubic.
#[test]
fn line_cubic_bezier_intersection_promotes_nonlinear_same_support_endpoint_overlap() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(-1, 0), p(9, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 0));
    let overlap = report.support_overlap.as_ref().unwrap();
    assert_eq!(
        overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(overlap.hodograph_controls, [r(3), r(18), r(3)]);
    assert_eq!(overlap.inverse_boundary_roots.len(), 2);
    assert!(overlap.inverse_boundary_roots.iter().all(|boundary| {
        boundary
            .roots
            .iter()
            .all(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::OutsideUnitInterval)
    }));
}

/// For (3t², 2t³), y=1 selects t=2^(-1/3) and line parameter t².
/// Inspect the schedule inside the scope so its own failure cannot be
/// masked by the outer solver receipt.
#[test]
fn cubic_contact_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError::ContactFailure,
    };
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
    };

    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let lines = [strict_segment!(p(0, 1), p(3, 1))];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let schedule = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        let denied = || assert_eq!(schedule().unwrap_err(), ContactFailure(WorkDenied));
        for (refinements, promotions, kind) in [
            (0, 16, WorkKind::RootRefinement),
            (4096, 0, WorkKind::AlgebraicPromotion),
            (4096, 1, WorkKind::AlgebraicPromotion),
        ] {
            let attempt = with_budget(
                WorkBudget {
                    refinements,
                    promotions,
                },
                denied,
            );
            assert_eq!(attempt.result.unwrap_err().kind(), kind);
        }
        let image = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                let raw = intersect_line_cubic_bezier(&lines[0], &curves[0], policy);
                assert_eq!(
                    raw.class,
                    LineCubicBezierIntersectionClass::ContactFailure(WorkDenied)
                );
                let [root] = raw.algebraic_support_roots.as_slice() else {
                    panic!("expected diagnostic evidence for the selected root")
                };
                assert_eq!(
                    root.point_image.x.status,
                    hypersolve::AlgebraicRootPolynomialImageStatus::BudgetExhausted
                );
            },
        );
        assert_eq!(
            image.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let limited = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || {
                let mixed =
                    arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy);
                assert_eq!(
                    mixed.unwrap_err(),
                    LineMixedBezierArrangementError::Cubic(ContactFailure(WorkDenied))
                );
            },
        );
        assert_eq!(
            limited.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let budget = WorkBudget {
            refinements: 4096,
            promotions: 16,
        };
        let token = CancellationToken::new();
        token.cancel();
        let cancelled = with_cancellable_budget(budget, &token, denied);
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);

        let report = with_budget(budget, schedule).result.unwrap().unwrap();
        let [visit] = report.algebraic_breakpoints.as_slice() else {
            panic!("expected one crossing")
        };
        assert_eq!(
            visit.cubic_parameter.polynomial_coefficients,
            [r(-1), r(0), r(0), r(2)]
        );
        assert_eq!(
            visit.domain,
            LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
        );
        let projected = visit.line_parameter.representation.as_ref().unwrap();
        assert!(projected.is_valid());
        assert_eq!(visit.line_parameter.image_coefficients, [r(0), r(0), r(1)]);
        assert_eq!(
            compare_reals(&projected.interval.lower, &rq(1, 2), policy).value(),
            Some(std::cmp::Ordering::Greater)
        );
        assert_eq!(
            compare_reals(&projected.interval.upper, &rq(3, 4), policy).value(),
            Some(std::cmp::Ordering::Less)
        );
    }
}

/// Nearby horizontal cuts meet the same increasing cubic in height order.
/// Spend only the work for both isolated visits, leaving their overlapping
/// brackets to trigger a separate comparison denial.
#[test]
fn cubic_contact_order_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError::ContactFailure,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let height = rq(100001, 100000);
    let lines = [
        strict_segment!(p(0, 1), p(3, 1)),
        strict_segment!(Point2::new(r(0), height.clone()), Point2::new(r(3), height)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let budget = WorkBudget {
            refinements: 4096,
            promotions: 16,
        };
        let schedule = |slice: &[LinePathSegment]| {
            arrange_line_segments_with_cubic_beziers(slice, &curves, policy)
        };
        let refinements = lines
            .iter()
            .map(|line| {
                let single = with_budget(budget, || schedule(std::slice::from_ref(line)));
                assert_eq!(
                    single.result.unwrap().unwrap().algebraic_breakpoints.len(),
                    1
                );
                single.usage.refinements
            })
            .sum();
        let limited = with_budget(
            WorkBudget {
                refinements,
                ..budget
            },
            || {
                assert_eq!(schedule(&lines).unwrap_err(), ContactFailure(WorkDenied));
            },
        );
        assert_eq!(limited.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let report = with_budget(budget, || schedule(&lines))
            .result
            .unwrap()
            .unwrap();
        assert_eq!(report.algebraic_breakpoints.len(), 2);
        let [order] = report.algebraic_breakpoint_orders.as_slice() else {
            panic!("expected one comparison")
        };
        assert_eq!((order.left, order.right), (0, 1));
        assert_eq!(
            order.cubic_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
    }
}

/// Axial inverses are required evidence even when the overlap itinerary
/// remains unresolved. Each cubic boundary has one visit, each conic
/// boundary has two because 16t(1−t) turns back at its maximum.
#[test]
fn inverse_contact_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError,
        LineRationalQuadraticBezierArrangementError,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let cubics = [CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0))];
    let conics = [strict_new!(RationalQuadraticBezier; p(0,0),p(8,0),p(0,0),r(1)).unwrap()];
    let lines = [strict_segment!(p(1, 0), p(3, 0))];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cubic = || arrange_line_segments_with_cubic_beziers(&lines, &cubics, policy);
        let conic =
            || arrange_line_segments_with_rational_quadratic_beziers(&lines, &conics, policy);
        let budget = WorkBudget {
            refinements: 0,
            promotions: 16,
        };
        let first = with_budget(budget, || {
            assert_eq!(
                cubic().unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(WorkDenied)
            )
        });
        let second = with_budget(budget, || {
            assert_eq!(
                conic().unwrap_err(),
                LineRationalQuadraticBezierArrangementError::ContactFailure(WorkDenied)
            )
        });
        for attempt in [first, second] {
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        let report = cubic().unwrap();
        assert_eq!(
            report.events[0].class,
            LineCubicBezierIntersectionClass::Unknown
        );
        assert_eq!(
            report
                .algebraic_overlap_breakpoints
                .iter()
                .filter(|b| b.domain
                    == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve)
                .count(),
            2
        );
        let report = conic().unwrap();
        assert_eq!(
            report.events[0].class,
            LineRationalQuadraticBezierIntersectionClass::Unknown
        );
        assert_eq!(report.algebraic_breakpoints.len(), 4);
        assert_eq!(report.algebraic_breakpoint_orders.len(), 6);
    }
}

/// Each interior segment endpoint selects one in-domain inverse, even while direct
/// topology remains unresolved.
#[test]
fn line_cubic_bezier_intersection_retains_nonlinear_same_support_inverse_roots() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    let overlap = report.support_overlap.as_ref().unwrap();
    assert_eq!(
        overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(overlap.inverse_boundary_roots.len(), 2);
    assert_eq!(
        overlap.inverse_boundary_roots[0].source,
        LineCubicBezierInverseBoundarySource::SegmentStart
    );
    assert_eq!(overlap.inverse_boundary_roots[0].value, r(2));
    assert_eq!(
        overlap.inverse_boundary_roots[0]
            .roots
            .iter()
            .filter(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval)
            .count(),
        1
    );
    assert_eq!(
        overlap.inverse_boundary_roots[1].source,
        LineCubicBezierInverseBoundarySource::SegmentEnd
    );
    assert_eq!(overlap.inverse_boundary_roots[1].value, r(6));
    assert_eq!(
        overlap.inverse_boundary_roots[1]
            .roots
            .iter()
            .filter(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval)
            .count(),
        1
    );
}

/// For the monotone cubic from zero to eight, retain six inverse candidates. Order the
/// two in-domain visits on both sources and bound their spans even though no native cut
/// is promoted.
#[test]
fn line_cubic_bezier_arrangement_retains_same_support_overlap_boundaries() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.support_overlaps.len(), 1);
    assert_eq!(report.support_overlaps[0].line, 0);
    assert_eq!(report.support_overlaps[0].curve, 0);
    assert_eq!(
        report.support_overlaps[0].overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(report.algebraic_overlap_breakpoints.len(), 6);
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| {
                breakpoint.boundary_source == LineCubicBezierInverseBoundarySource::SegmentStart
                    && breakpoint.boundary_value == r(2)
                    && breakpoint.point == p(2, 0)
                    && breakpoint.line_parameter == r(0)
                    && breakpoint.domain
                        == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
            })
    );
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| {
                breakpoint.boundary_source == LineCubicBezierInverseBoundarySource::SegmentEnd
                    && breakpoint.boundary_value == r(6)
                    && breakpoint.point == p(6, 0)
                    && breakpoint.line_parameter == r(1)
                    && breakpoint.domain
                        == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
            })
    );
    assert_eq!(report.algebraic_overlap_breakpoint_orders.len(), 1);
    assert_eq!(
        report.algebraic_overlap_breakpoint_orders[0].cubic_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(
        report.algebraic_overlap_breakpoint_orders[0].line_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(report.algebraic_overlap_breakpoint_sequences.len(), 2);
    let curve_sequence = report
        .algebraic_overlap_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
    );
    assert_eq!(curve_sequence.breakpoints.len(), 2);
    let line_sequence = report
        .algebraic_overlap_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(0)
        })
        .unwrap();
    assert_eq!(
        line_sequence.class,
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
    );
    assert_eq!(line_sequence.breakpoints, curve_sequence.breakpoints);
    let curve_spans: Vec<_> = report
        .algebraic_overlap_source_spans
        .iter()
        .filter(|span| {
            span.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
        })
        .collect();
    assert_eq!(curve_spans.len(), 3);
    assert_eq!(
        curve_spans[0].left,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceStart
    );
    assert_eq!(
        curve_spans[0].right,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(
            curve_sequence.breakpoints[0]
        )
    );
    assert_eq!(
        curve_spans[2].left,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(
            curve_sequence.breakpoints[1]
        )
    );
    assert_eq!(
        curve_spans[2].right,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceEnd
    );
    assert_eq!(report.algebraic_overlap_endpoint_envelopes.len(), 6);
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .is_empty()
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .enumerate()
            .all(|(index, envelope)| envelope.span == index)
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .all(|envelope| {
                compare_reals(
                    &envelope.x_lower,
                    &envelope.x_upper,
                    PredicatePolicy::STRICT,
                )
                .value()
                .is_some_and(std::cmp::Ordering::is_le)
                    && compare_reals(
                        &envelope.y_lower,
                        &envelope.y_upper,
                        PredicatePolicy::STRICT,
                    )
                    .value()
                    .is_some_and(std::cmp::Ordering::is_le)
            })
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(0)
                && envelope.x_upper == r(2)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(6)
                && envelope.x_upper == r(8)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 2);
}

/// Degree elevation of the diagonal preserves affine parameters. Split at 1/4 and 3/4
/// without additional algebraic overlap records.
#[test]
fn line_cubic_bezier_arrangement_splits_general_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.support_overlaps.len(), 0);
    assert_eq!(report.algebraic_overlap_breakpoints.len(), 0);
}

/// Replay the two visits at 9/2 and the intervening maximum of 6, preserving the returning
/// fragment with equal endpoints.
#[test]
fn line_cubic_bezier_arrangement_promotes_exact_overlap_roots() {
    let curve = CubicBezier::new(p(0, 0), p(8, 0), p(8, 0), p(0, 0));
    let line = strict_segment!(p(0, 0), pq(9, 2, 0, 1));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.support_overlaps.len(), 1);
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
                && breakpoint.cubic_parameter.interval.exact_root == Some(rq(1, 4)))
    );
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
                && breakpoint.cubic_parameter.interval.exact_root == Some(rq(3, 4)))
    );
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(1, 4) && promotion.point == pq(9, 2, 0, 1))
    );
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(3, 4) && promotion.point == pq(9, 2, 0, 1))
    );
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| {
                let span = &report.algebraic_overlap_source_spans[envelope.span];
                span.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
                    && span.parameter_lower == rq(1, 4)
                    && span.parameter_upper == rq(3, 4)
                    && envelope.x_lower == rq(9, 2)
                    && envelope.x_upper == r(6)
                    && envelope.y_lower == r(0)
                    && envelope.y_upper == r(0)
            })
    );
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[1].curve.end(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[2].curve.start(), &pq(9, 2, 0, 1));
}

/// For y=12t(1−t), crossing 9/4 splits both charts twice and retains six edges.
#[test]
fn line_cubic_bezier_arrangement_splits_certified_quadratic_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 9, 4), pq(8, 1, 9, 4));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(2, 1, 9, 4));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(2, 1, 9, 4));
    assert_eq!(report.cubic_fragments[1].curve.end(), &pq(6, 1, 9, 4));
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
}

/// Verify the oblique secant's two exact parameter and point witnesses on the restricted
/// cubic.
#[test]
fn line_cubic_bezier_arrangement_splits_general_diagonal_quadratic_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 6));
    assert_eq!(report.cubic_breakpoints[0][1].point, pq(4, 3, 5, 3));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(1, 2));
    assert_eq!(report.cubic_breakpoints[0][2].point, p(4, 3));
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// Replay the two opposite arch walks with signed double areas ±192/5.
#[test]
fn line_cubic_bezier_cell_graph_schedules_cubic_arch_face() {
    let curve = CubicBezier::new(p(0, 0), p(0, 4), p(8, 4), p(8, 0));
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[chord], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded && face.signed_area_twice == rq(192, 5)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -rq(192, 5)
    }));
}

/// For y=t³ at height 1/8, verify the selected root, both parameter charts and all four
/// resulting native fragments.
#[test]
fn line_cubic_bezier_arrangement_promotes_exact_true_cubic_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 1);
    assert_eq!(
        report.algebraic_breakpoints[0].domain,
        LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
    );
    assert_eq!(
        &report.algebraic_breakpoints[0].line_parameter.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    let line_parameter = report.algebraic_breakpoints[0]
        .line_parameter
        .representation
        .as_ref()
        .unwrap();
    assert_selects(line_parameter, &rq(1, 2));
    assert_interval_contains(
        rq(1, 2),
        &line_parameter.interval.lower,
        &line_parameter.interval.upper,
    );
    assert!(report.algebraic_breakpoint_orders.is_empty());
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    assert!(
        report
            .algebraic_breakpoint_sequences
            .iter()
            .all(|sequence| sequence.class
                == LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
                && sequence.breakpoints == vec![0]
                && sequence.blockers.is_empty())
    );
    assert_eq!(report.algebraic_source_spans.len(), 4);
    assert!(
        report
            .algebraic_source_spans
            .iter()
            .all(|span| span.parameter_lower == r(0) || span.parameter_upper == r(1))
    );
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 4);
    assert_eq!(report.algebraic_endpoint_envelopes[0].span, 0);
    assert_eq!(report.algebraic_endpoint_envelopes[3].span, 3);
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].algebraic_breakpoint,
        0
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].cubic_parameter,
        rq(1, 2)
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].line_parameter,
        rq(1, 2)
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].point,
        pq(1, 2, 1, 8)
    );
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.cubic_breakpoints[0].len(), 3);
    assert_eq!(report.line_fragments.len(), 2);
    assert_eq!(report.cubic_fragments.len(), 2);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 2));
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(1, 2, 1, 8));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(1, 2, 1, 8));
}

/// The ordinate factors as (t−1/5)(t−1/2)(t−4/5), with x = t.
/// Check each selection on both sources, the common bracket of
/// adjacent spans and the two interior extrema. The direct class
/// remains unresolved even though all three cuts are promoted.
#[test]
fn line_cubic_bezier_arrangement_orders_multiple_algebraic_breakpoints() {
    let curve = CubicBezier::new(
        Point2::new(r(0), rq(-2, 25)),
        Point2::new(rq(1, 3), rq(7, 50)),
        Point2::new(rq(2, 3), rq(-7, 50)),
        Point2::new(r(1), rq(2, 25)),
    );
    let line = strict_segment!(p(0, 0), p(1, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 3);
    assert!(
        report
            .algebraic_breakpoints
            .iter()
            .all(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
    );
    assert_eq!(report.algebraic_breakpoint_orders.len(), 3);
    for order in &report.algebraic_breakpoint_orders {
        assert_eq!(
            order.cubic_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
        assert_eq!(
            order.line_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
    }
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    let curve_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
    );
    assert_eq!(curve_sequence.breakpoints, vec![0, 1, 2]);
    assert!(curve_sequence.blockers.is_empty());
    let line_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Line(0)
        })
        .unwrap();
    assert_eq!(
        line_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
    );
    assert_eq!(line_sequence.breakpoints, vec![0, 1, 2]);
    assert!(line_sequence.blockers.is_empty());
    assert_eq!(report.algebraic_source_spans.len(), 8);
    let curve_spans: Vec<_> = report
        .algebraic_source_spans
        .iter()
        .filter(|span| span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0))
        .collect();
    assert_eq!(curve_spans.len(), 4);
    assert_eq!(
        curve_spans[0].left,
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceStart
    );
    assert_eq!(
        curve_spans[0].right,
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(0)
    );
    assert_eq!(
        curve_spans[3].left,
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(2)
    );
    assert_eq!(
        curve_spans[3].right,
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceEnd
    );
    let parameters = [rq(1, 5), rq(1, 2), rq(4, 5)];
    for (span, expected) in curve_spans.windows(2).zip(parameters) {
        let LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(index) = span[0].right else {
            panic!("expected a shared cubic cut")
        };
        assert_eq!(span[0].right, span[1].left);
        let cut = &report.algebraic_breakpoints[index];
        assert_selects(&cut.cubic_parameter, &expected);
        assert_selects(
            cut.line_parameter.representation.as_ref().unwrap(),
            &expected,
        );
        assert_interval_contains(expected, &span[1].parameter_lower, &span[0].parameter_upper);
        assert!(
            compare_reals(
                &span[0].parameter_upper,
                &span[1].parameter_lower,
                PredicatePolicy::STRICT
            )
            .value()
            .is_some_and(std::cmp::Ordering::is_ge)
        );
    }
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 8);
    assert!(
        report
            .algebraic_endpoint_envelopes
            .iter()
            .enumerate()
            .all(|(index, envelope)| envelope.span == index)
    );
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        compare_reals(
            &envelope.x_lower,
            &envelope.x_upper,
            PredicatePolicy::STRICT,
        )
        .value()
        .is_some_and(std::cmp::Ordering::is_le)
            && compare_reals(
                &envelope.y_lower,
                &envelope.y_upper,
                PredicatePolicy::STRICT,
            )
            .value()
            .is_some_and(std::cmp::Ordering::is_le)
    }));
    let positive_arch_span = report
        .algebraic_source_spans
        .iter()
        .position(|span| {
            span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
                && span.left == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(0)
                && span.right == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(1)
        })
        .unwrap();
    let positive_arch_envelope = report
        .algebraic_endpoint_envelopes
        .iter()
        .find(|envelope| envelope.span == positive_arch_span)
        .unwrap();
    assert_eq!(
        compare_reals(
            &positive_arch_envelope.y_upper,
            &rq(1, 200),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Greater)
    );
    let negative_arch_span = report
        .algebraic_source_spans
        .iter()
        .position(|span| {
            span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
                && span.left == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(1)
                && span.right == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(2)
        })
        .unwrap();
    let negative_arch_envelope = report
        .algebraic_endpoint_envelopes
        .iter()
        .find(|envelope| envelope.span == negative_arch_span)
        .unwrap();
    assert_eq!(
        compare_reals(
            &negative_arch_envelope.y_lower,
            &rq(-1, 200),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Less)
    );
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 3);
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(1, 5))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(1, 2))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(4, 5))
    );
    assert_eq!(report.line_breakpoints[0].len(), 5);
    assert_eq!(report.cubic_breakpoints[0].len(), 5);
    assert_eq!(report.line_fragments.len(), 4);
    assert_eq!(report.cubic_fragments.len(), 4);
}

/// Two identical lines tie on the cubic but retain independent line spans and boxes.
#[test]
fn line_cubic_bezier_arrangement_blocks_duplicate_algebraic_curve_sequence() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line0 = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));
    let line1 = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report = arrange_line_segments_with_cubic_beziers(
        &[line0, line1],
        &[curve],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.algebraic_breakpoints.len(), 2);
    assert_eq!(report.algebraic_breakpoint_orders.len(), 1);
    assert_eq!(
        report.algebraic_breakpoint_orders[0].cubic_order,
        Some(LineCubicBezierAlgebraicBreakpointOrderClass::Equal)
    );
    assert_eq!(report.algebraic_breakpoint_orders[0].line_order, None);
    let curve_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ambiguous
    );
    assert_eq!(curve_sequence.breakpoints, vec![0, 1]);
    assert_eq!(
        curve_sequence.blockers,
        vec![LineCubicBezierAlgebraicBreakpointSequenceBlocker::EqualOrder { left: 0, right: 1 }]
    );
    let line_spans: Vec<_> = report
        .algebraic_source_spans
        .iter()
        .filter(|span| span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Line(0))
        .collect();
    assert_eq!(line_spans.len(), 2);
    assert!(
        report
            .algebraic_source_spans
            .iter()
            .all(|span| span.source != LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0))
    );
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 4);
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        compare_reals(
            &envelope.x_lower,
            &envelope.x_upper,
            PredicatePolicy::STRICT,
        )
        .value()
        .is_some_and(std::cmp::Ordering::is_le)
    }));
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        report
            .algebraic_source_spans
            .get(envelope.span)
            .is_some_and(|span| {
                matches!(
                    span.source,
                    LineCubicBezierAlgebraicBreakpointSequenceSource::Line(_)
                )
            })
    }));
}

/// The root at one half precedes the segment beginning at three quarters.
#[test]
fn line_cubic_bezier_arrangement_rejects_algebraic_breakpoint_outside_line_span() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(3, 4, 1, 8), pq(1, 1, 1, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(
        report.events[0].intersection.algebraic_support_roots[0]
            .point_image
            .segment_domain,
        LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    );
    assert!(report.algebraic_breakpoints.is_empty());
    assert!(report.algebraic_breakpoint_sequences.is_empty());
    assert!(report.algebraic_source_spans.is_empty());
    assert!(report.algebraic_endpoint_envelopes.is_empty());
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 2);
}

/// Check both coordinate images of the selected contact at (1/2, 1/8).
#[test]
fn line_cubic_bezier_intersection_retains_true_cubic_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    assert_eq!(
        report.algebraic_support_roots[0].parameter_domain,
        LineCubicAlgebraicRootDomain::InsideUnitInterval
    );
    assert_eq!(
        report.algebraic_support_roots[0]
            .parameter
            .interval
            .distinct_root_count,
        1
    );
    let point_image = &report.algebraic_support_roots[0].point_image;
    assert_eq!(
        &point_image.x.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        &point_image.y.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        point_image.segment_domain,
        LineCubicAlgebraicPointDomain::InsideSegmentBounds
    );
    assert_selects(point_image.x.representation.as_ref().unwrap(), &rq(1, 2));
    assert_selects(point_image.y.representation.as_ref().unwrap(), &rq(1, 8));
    let x_image = &point_image.x.representation.as_ref().unwrap().interval;
    let y_image = &point_image.y.representation.as_ref().unwrap().interval;
    assert_interval_contains(rq(1, 2), &x_image.lower, &x_image.upper);
    assert_interval_contains(rq(1, 8), &y_image.lower, &y_image.upper);
}

/// The support root t=2 lies outside both the cubic and the retained horizontal line.
#[test]
fn line_cubic_bezier_intersection_marks_outside_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(p(0, 8), p(1, 8));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    assert_eq!(
        report.algebraic_support_roots[0].parameter_domain,
        LineCubicAlgebraicRootDomain::OutsideUnitInterval
    );
    assert_eq!(
        report.algebraic_support_roots[0].point_image.segment_domain,
        LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    );
}

/// Preserve the image of the irrational cube root of one half as predicate evidence.
#[test]
fn line_cubic_bezier_intersection_keeps_algebraic_point_image_without_topology_promotion() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 2), pq(1, 1, 1, 2));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    let root = &report.algebraic_support_roots[0];
    assert_eq!(
        root.parameter_domain,
        LineCubicAlgebraicRootDomain::InsideUnitInterval
    );
    assert_eq!(
        &root.point_image.x.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        &root.point_image.y.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        root.point_image.segment_domain,
        LineCubicAlgebraicPointDomain::InsideSegmentBounds
    );
    assert!(root.point_image.x.representation.as_ref().is_some());
    let expected = rq(1, 2).cbrt().unwrap();
    for selection in [
        &root.parameter,
        root.point_image.x.representation.as_ref().unwrap(),
    ] {
        super::represented_roots::assert_selects_root_of(selection, &expected, &[-1, 0, 0, 2]);
    }
    assert_selects(
        root.point_image.y.representation.as_ref().unwrap(),
        &rq(1, 2),
    );
    let y_image = &root.point_image.y.representation.as_ref().unwrap().interval;
    assert_interval_contains(rq(1, 2), &y_image.lower, &y_image.upper);
}

/// The diagonal support has three real roots and requires the general line predicate.
#[test]
fn line_cubic_bezier_intersection_retains_general_true_cubic_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));

    let axis_report =
        intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);
    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(axis_report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(axis_report.algebraic_support_roots.is_empty());
    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 3);
    assert!(report.algebraic_support_roots.iter().any(|root| {
        root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval
            && root.point_image.segment_domain == LineCubicAlgebraicPointDomain::InsideSegmentBounds
            && root.point_image.x.status == AlgebraicRootPolynomialImageStatus::Transformed
            && root.point_image.y.status == AlgebraicRootPolynomialImageStatus::Transformed
    }));
    assert!(report.algebraic_support_roots.iter().any(|root| {
        root.parameter_domain == LineCubicAlgebraicRootDomain::OutsideUnitInterval
            && root.point_image.segment_domain
                == LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    }));
}

/// Two diagonal contacts lie in the source domains. Only one supplies a native split.
#[test]
fn line_cubic_bezier_arrangement_retains_general_algebraic_breakpoints() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 2);
    assert!(report.algebraic_breakpoints.iter().all(|breakpoint| {
        breakpoint.domain == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
            && breakpoint.line_parameter.status == AlgebraicRootPolynomialImageStatus::Transformed
            && breakpoint.point_image.segment_domain
                == LineCubicAlgebraicPointDomain::InsideSegmentBounds
    }));
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    assert!(report.algebraic_source_spans.len() >= 2);
    assert!(report.algebraic_endpoint_envelopes.len() >= 2);
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.cubic_breakpoints[0].len(), 3);
}

/// The axial segment cuts an affine cubic at one quarter and three quarters.
#[test]
fn line_cubic_bezier_arrangement_splits_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 0, 1), pq(16, 3, 0, 1), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
}

/// A point segment cannot order cubic events. The arrangement error must identify the
/// line index.
#[test]
fn line_cubic_bezier_arrangement_rejects_degenerate_line_order() {
    let curve = CubicBezier::new(p(0, 0), p(2, 4), p(6, 4), p(8, 0));
    let line = strict_segment!(p(2, 3), p(2, 3));

    let err = arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
        .unwrap_err();

    assert_eq!(
        err,
        hyperpath::LineCubicBezierArrangementError::DegenerateLine { line: 0 }
    );
}

/// The diagonal y = x − 3/8 meets (t, t³) at t = 1/2 and
/// (√13 − 1)/4 in the unit interval. The third root is negative.
/// Reversing the segment changes its parameter to 1−t. Require
/// independent root selection and ordering on the two sources,
/// including the irrational visit that has no native split.
#[test]
fn diagonal_cubic_orders_both_selected_visits_under_reversal() {
    use LineCubicBezierAlgebraicBreakpointOrderClass::{After, Before};
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let expected = [rq(1, 2), (r(13).sqrt().unwrap() - r(1)) * rq(1, 4)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for reverse in [false, true] {
            let mut ends = [pq(0, 1, -3, 8), pq(1, 1, 5, 8)];
            if reverse {
                ends.reverse();
            }
            let [a, b] = ends;
            let line = LinePathSegment::new(a, b, policy).unwrap();
            let report = arrange_line_segments_with_cubic_beziers(
                &[line],
                std::slice::from_ref(&curve),
                policy,
            )
            .unwrap();
            assert_eq!(report.algebraic_breakpoints.len(), 2);
            let [order] = report.algebraic_breakpoint_orders.as_slice() else {
                panic!("expected one comparison between the two admitted roots")
            };
            assert_eq!(order.cubic_order, Some(Before));
            assert_eq!(order.line_order, Some(if reverse { After } else { Before }));
            for (index, t) in [order.left, order.right].into_iter().zip(&expected) {
                let cut = &report.algebraic_breakpoints[index];
                assert_eq!(
                    cut.domain,
                    LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
                );
                assert_selects(&cut.cubic_parameter, t);
                assert_selects(cut.point_image.x.representation.as_ref().unwrap(), t);
                assert_selects(
                    cut.point_image.y.representation.as_ref().unwrap(),
                    &(t - &rq(3, 8)),
                );
                let s = if reverse { r(1) - t.clone() } else { t.clone() };
                assert_selects(cut.line_parameter.representation.as_ref().unwrap(), &s);
            }
            let [promotion] = report.exact_algebraic_breakpoint_promotions.as_slice() else {
                panic!("only the half parameter can be promoted here")
            };
            assert_eq!(promotion.algebraic_breakpoint, order.left);
            assert_eq!(promotion.point, pq(1, 2, 1, 8));
            assert_eq!(report.line_fragments.len(), 2);
            assert_eq!(report.cubic_fragments.len(), 2);
            for point in [
                report.line_fragments[0].segment.end(),
                report.line_fragments[1].segment.start(),
                report.cubic_fragments[0].curve.end(),
                report.cubic_fragments[1].curve.start(),
            ] {
                assert_eq!(point, &promotion.point);
            }
        }
    }
}
