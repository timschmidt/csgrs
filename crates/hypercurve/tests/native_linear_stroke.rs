//! Analytic single-line strokes, their reconstructed regions and the work receipts for
//! direct construction and warm measurements.

mod support;

/// Transfer the stroke to a fresh native document reader.
#[cfg(feature = "svg")]
#[path = "support/replay.rs"]
mod replay;

use hypercurve::{
    BezierParameterPolynomial, CurvePath2, CurveRegion2, ExactCurveError, FillRule, LineSeg2,
    OffsetCap, OffsetCornerStyle2, Point2, PredicatePolicy, Real, RegionPointLocation,
    UncertaintyReason, WorkBudget, WorkUsage, evaluate_under, evaluate_with_budget,
};

/// Require a strict proof of equality of two exact scalar expressions.
fn equal(actual: &Real, expected: &Real) {
    assert_eq!(
        hyperlimit::compare_reals(actual, expected, PredicatePolicy::STRICT).value(),
        Some(std::cmp::Ordering::Equal)
    );
}

/// Build one directed line from the origin to a distinct integer endpoint.
fn path(end: [i32; 2]) -> CurvePath2 {
    CurvePath2::try_new(vec![
        LineSeg2::try_new(
            Point2::from_values(0, 0),
            Point2::from_values(end[0], end[1]),
        )
        .unwrap()
        .try_into()
        .unwrap(),
    ])
    .unwrap()
}

/// Stroke at unit radius with the supplied end caps and round joins.
fn stroke(path: &CurvePath2, cap: OffsetCap) -> CurveRegion2 {
    CurveRegion2::stroke_path(path, Real::one(), &OffsetCornerStyle2::Round, cap).unwrap()
}

/// For six directed segments check the capsule area and extremal coordinates, then
/// rebuild from its boundary and classify the starting center.
#[test]
fn diagonal_capsules_preserve_analytic_area_bounds_and_reusable_boundaries() {
    for end in [[1, 1], [-1, 1], [1, -1], [-1, -1], [3, 4], [0, -2]] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let region = evaluate_under(policy, || stroke(&path(end), OffsetCap::Round))
                .certified()
                .unwrap();
            let length = Real::from(end[0] * end[0] + end[1] * end[1])
                .sqrt()
                .unwrap();
            let area = Real::from(2) * length + Real::pi();
            equal(&region.filled_area().unwrap().unwrap(), &area);
            let bounds = region.bounds().unwrap().unwrap();
            for (actual, expected) in [
                (bounds.min_x(), end[0].min(0) - 1),
                (bounds.min_y(), end[1].min(0) - 1),
                (bounds.max_x(), end[0].max(0) + 1),
                (bounds.max_y(), end[1].max(0) + 1),
            ] {
                equal(actual, &Real::from(expected));
            }
            let rebuilt = CurveRegion2::try_from_boundary_paths(
                &region.boundary_paths().unwrap(),
                FillRule::NonZero,
            )
            .unwrap();
            equal(&rebuilt.filled_area().unwrap().unwrap(), &area);
            let origin = Point2::from_values(0, 0).into();
            assert_eq!(
                rebuilt.classify_point(&origin).unwrap(),
                RegionPointLocation::Inside
            );
        }
    }
}

/// A butt cap ends on the origin. The unit-radius rectangle on each unit diagonal has
/// area twice the square root of two.
#[test]
fn butt_diagonal_area_keeps_the_exact_surd() {
    for end in [[1, 1], [-1, 1], [1, -1], [-1, -1]] {
        let region = stroke(&path(end), OffsetCap::Butt);
        equal(
            &region.filled_area().unwrap().unwrap(),
            &(Real::from(2) * Real::from(2).sqrt().unwrap()),
        );
        assert_eq!(
            region
                .classify_point(&Point2::from_values(0, 0).into())
                .unwrap(),
            RegionPointLocation::Boundary
        );
    }
}

/// An unresolved displacement must propagate the real-sign blocker for both cap styles.
#[test]
fn unresolved_single_line_closure_keeps_the_strict_blocker() {
    let line = LineSeg2::try_new(
        Point2::from_values(0, 0),
        Point2::new(support::terminally_unresolved_zero(), Real::zero()),
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap();
    for cap in [OffsetCap::Butt, OffsetCap::Round] {
        let result = CurveRegion2::stroke_path(&path, Real::one(), &OffsetCornerStyle2::Round, cap);
        assert!(matches!(result, Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == UncertaintyReason::RealSign));
    }
}

/// Rebuild 32 tangent capsules, classify every contact and check the filled area before
/// and after adding an enclosing capsule boundary.
#[test]
fn many_capsules_preserve_tangent_contacts_and_nested_union_area() {
    let mut paths = Vec::new();
    for index in 0..32 {
        let source = CurvePath2::try_new(vec![
            LineSeg2::try_new(
                Point2::from_values(6 * index, 0),
                Point2::from_values(6 * index + 4, 0),
            )
            .unwrap()
            .try_into()
            .unwrap(),
        ])
        .unwrap();
        paths.extend(stroke(&source, OffsetCap::Round).boundary_paths().unwrap());
    }
    let tangent = CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero).unwrap();
    equal(
        &tangent.filled_area().unwrap().unwrap(),
        &(Real::from(32) * (Real::from(8) + Real::pi())),
    );
    for index in 0..31 {
        assert_eq!(
            tangent
                .classify_point(&Point2::from_values(6 * index + 5, 0).into())
                .unwrap(),
            RegionPointLocation::Boundary
        );
    }
    let enclosing = CurveRegion2::stroke_path(
        &path([190, 0]),
        Real::from(2),
        &OffsetCornerStyle2::Round,
        OffsetCap::Round,
    )
    .unwrap();
    paths.extend(enclosing.boundary_paths().unwrap());
    let nested = CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero).unwrap();
    equal(
        &nested.filled_area().unwrap().unwrap(),
        &(Real::from(760) + Real::from(4) * Real::pi()),
    );
}

/// Check the sum of two disjoint capsule areas translated to an x coordinate beyond
/// finite binary64 range.
#[test]
fn capsule_aggregation_keeps_the_exact_path_without_finite_enclosures() {
    let center: Real = "1e400".parse().unwrap();
    let mut paths = Vec::new();
    for y in [0, 10] {
        let source = CurvePath2::try_new(vec![
            LineSeg2::try_new(
                Point2::new(center.clone(), Real::from(y)),
                Point2::new(&center + Real::from(4), Real::from(y)),
            )
            .unwrap()
            .try_into()
            .unwrap(),
        ])
        .unwrap();
        paths.extend(stroke(&source, OffsetCap::Round).boundary_paths().unwrap());
    }
    let combined = CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero).unwrap();
    equal(
        &combined.filled_area().unwrap().unwrap(),
        &(Real::from(16) + Real::from(2) * Real::pi()),
    );
}

/// Compare 40 disjoint capsules translated by pi with the analytic sum of their areas.
/// Also check positivity and overlap of narrow certified intervals.
#[test]
fn independent_diagonal_capsules_preserve_exact_total_area() {
    let mut boundaries = Vec::new();
    let mut expected = Real::zero();
    for index in 0..40 {
        let [dx, dy] = [[1, 2], [2, 3], [3, 5]][index % 3];
        let x = Real::from((10 * index) as u32);
        let start = Point2::new(&x + Real::pi(), Real::from(17));
        let end = Point2::new(start.x() + Real::from(dx), start.y() + Real::from(dy));
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(start, end).unwrap().try_into().unwrap(),
        ])
        .unwrap();
        boundaries.extend(stroke(&path, OffsetCap::Round).boundary_paths().unwrap());
        expected += Real::from(2) * Real::from(dx * dx + dy * dy).sqrt().unwrap() + Real::pi();
    }
    let combined = CurveRegion2::try_from_boundary_paths(&boundaries, FillRule::NonZero).unwrap();
    let area = combined.filled_area().unwrap().unwrap();
    assert_eq!(
        hyperlimit::compare_reals(&area, &Real::zero(), PredicatePolicy::STRICT).value(),
        Some(std::cmp::Ordering::Greater)
    );
    equal(&area, &expected);
    let actual = area.certified_rational_interval(-128).unwrap();
    let expected = expected.certified_rational_interval(-128).unwrap();
    let tolerance = "1e-30".parse::<hypercurve::Real>().unwrap();
    let tolerance = tolerance.exact_rational_ref().unwrap();
    assert!(&actual[1] - &actual[0] < *tolerance);
    assert!(&expected[1] - &expected[0] < *tolerance);
    assert!(actual[0] <= expected[1] && expected[0] <= actual[1]);
}

/// Direct strokes of a length-five segment under a zero work budget must report zero
/// metered usage and certified results with the expected cap areas.
#[test]
fn native_stroke_construction_retains_zero_budget_direct_certificates() {
    for cap in [OffsetCap::Butt, OffsetCap::Round] {
        let result = evaluate_with_budget(PredicatePolicy::STRICT, WorkBudget::ZERO, || {
            stroke(&path([3, 4]), cap)
        });
        assert_eq!(result.usage, WorkUsage::default());
        let region = result.result.unwrap().certified().unwrap();
        let area = if cap == OffsetCap::Round {
            Real::from(10) + Real::pi()
        } else {
            Real::from(10)
        };
        equal(&region.filled_area().unwrap().unwrap(), &area);
    }
}

/// Force a denied root isolation, require the next stroke to report exhaustion, and
/// verify that cached measurements cannot escape the failed outer scope. Recheck the
/// area after leaving that scope.
#[test]
fn native_stroke_and_warm_measurements_cannot_publish_an_exhausted_budget_result() {
    let path = path([3, 4]);
    let region = stroke(&path, OffsetCap::Round);
    region.filled_area().unwrap();
    region.bounds().unwrap();
    let denied = evaluate_with_budget(PredicatePolicy::STRICT, WorkBudget::ZERO, || {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            [-36, 1368, -11034, 31728, -38280, 16620]
                .into_iter()
                .map(Real::from)
                .collect(),
        )
        .unwrap();
        assert!(polynomial.isolate_unit_interval_roots().is_err());
        let construction = CurveRegion2::stroke_path(
            &path,
            Real::one(),
            &OffsetCornerStyle2::Round,
            OffsetCap::Round,
        )
        .unwrap_err();
        assert!(matches!(construction, ExactCurveError::Blocked(blocker)
            if blocker.reason() == UncertaintyReason::BudgetExhausted));
        // Native budgets guard the outer result. Already certified warm
        // measurements need no new work, but cannot escape that failed result.
        (region.filled_area(), region.bounds())
    });
    assert!(denied.result.is_err());
    equal(
        &region.filled_area().unwrap().unwrap(),
        &(Real::from(10) + Real::pi()),
    );
}

/// A positive butt stroke has four ordered sides with a source each.
/// Check the normal projections without using the stroke offset implementation,
/// then consume the boundary through reconstruction and a reversed stroke.
#[test]
fn butt_stroke_has_a_direct_filled_left_certificate() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for [dx, dy] in [[1, 1], [-1, 1], [1, -1], [-1, -1], [3, 4], [0, -2]] {
            let source = path([dx, dy]);
            let build = || evaluate_under(policy, || stroke(&source, OffsetCap::Butt));
            #[cfg(feature = "dispatch-trace")]
            let outcome = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::with_recording(build)
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let outcome = build();
            let region = outcome.certified().unwrap();
            #[cfg(feature = "dispatch-trace")]
            let dispatch = hyperreal::dispatch_trace::take_trace().dispatch;
            let [boundary] = region.boundary_loops() else {
                panic!("expected one closed stroke");
            };
            assert_eq!(boundary.len(), 4);
            assert!(boundary.has_arrangement_sources());
            assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
            assert_eq!(region.filled_side_is_left().unwrap(), &[true]);
            let native = region.native_contours_fast_path().unwrap().unwrap();
            let sides = native.material_contours()[0].segments();
            assert_eq!(sides.len(), 4);
            let length = Real::from(dx * dx + dy * dy).sqrt().unwrap();
            let nx = (Real::from(-dy) / &length).unwrap();
            let ny = (Real::from(dx) / &length).unwrap();
            for (edge, (x, y, sign)) in
                sides
                    .iter()
                    .zip([(0, 0, -1), (dx, dy, -1), (dx, dy, 1), (0, 0, 1)])
            {
                equal(edge.start().x(), &(Real::from(x) + &nx * Real::from(sign)));
                equal(edge.start().y(), &(Real::from(y) + &ny * Real::from(sign)));
            }
            let rebuilt = CurveRegion2::try_from_boundary_paths(
                &region.boundary_paths().unwrap(),
                FillRule::NonZero,
            )
            .unwrap();
            equal(
                &rebuilt.filled_area().unwrap().unwrap(),
                &(Real::from(2) * length),
            );
            let reverse =
                LineSeg2::try_new(Point2::from_values(dx, dy), Point2::from_values(0, 0)).unwrap();
            let reversed = stroke(
                &CurvePath2::try_new(vec![reverse.try_into().unwrap()]).unwrap(),
                OffsetCap::Butt,
            );
            assert!(
                rebuilt
                    .boolean_region(&reversed, hypercurve::BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            #[cfg(feature = "dispatch-trace")]
            {
                let count = |operation, path| {
                    dispatch
                        .iter()
                        .filter(|v| {
                            v.layer == "hypercurve" && v.operation == operation && v.path == path
                        })
                        .map(|v| v.count)
                        .sum::<u64>()
                };
                assert_eq!(
                    count("curve-region-stroke", "butt-rectangle-certificate"),
                    1
                );
                assert_eq!(count("boolean-carrier-preparation", "prepared"), 0);
            }
        }
    }
}

/// Compare the imported diagonal with an independently constructed
/// reversed stroke. A fresh receiver reads the native SVG from stdin.
#[cfg(feature = "svg")]
#[test]
fn diagonal_butt_stroke_replays_before_boolean() {
    use hypercurve::{BooleanOp, SvgGeometry2, export_svg_document, import_svg_document};
    replay::in_fresh_process(
        "diagonal_butt_stroke_replays_before_boolean",
        || {
            let region = stroke(&path([1, 1]), OffsetCap::Butt);
            export_svg_document(&SvgGeometry2::new(region, vec![], vec![])).unwrap()
        },
        |text| {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let outcome = evaluate_under(policy, || {
                    let received = import_svg_document(text).unwrap();
                    assert!(received.wires().is_empty() && received.paths().is_empty());
                    assert_eq!(export_svg_document(&received).unwrap(), text);
                    let region = received.region();
                    equal(
                        &region.filled_area().unwrap().unwrap(),
                        &(Real::from(2) * Real::from(2).sqrt().unwrap()),
                    );
                    let line =
                        LineSeg2::try_new(Point2::from_values(1, 1), Point2::from_values(0, 0))
                            .unwrap();
                    let reverse = stroke(
                        &CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap(),
                        OffsetCap::Butt,
                    );
                    assert!(
                        region
                            .boolean_region(&reverse, BooleanOp::Xor)
                            .unwrap()
                            .is_empty()
                    );
                });
                assert!(outcome.certified().is_some());
            }
        },
    );
}
