//! Exercise full oriented primitive views of stored and generated curves, including source charts and unsupported reductions.
use hypercurve::{
    BezierLineImageFitRelation, BezierParameter2, BezierParameterRange2, CircularArc2,
    CubicBezier2, Curve2, CurveCertainty, CurveFamily2, CurveGeometry2, CurveParameterRange2,
    CurvePath2, CurveRegion2, ExactCurveError, FillRule, LineSeg2, Point2, PredicatePolicy,
    QuadraticBezier2, RationalBezier2, Real, Segment2, UncertaintyReason,
};

/// Construct an exact integer fixture point.
fn p(x: i32, y: i32) -> Point2 {
    Point2::from_values(x, y)
}

/// Construct a rational fixture parameter with nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Repeat the proof on one source and verify both ordered endpoints by exact coincidence.
fn line_image(curve: &Curve2, start: Point2, end: Point2) {
    for _ in 0..2 {
        let image = curve.native_segment().unwrap();
        assert!(std::ptr::eq(image.source(), curve));
        let Segment2::Line(line) = image.segment() else {
            panic!("expected a line image");
        };
        assert!(
            hypercurve::CurvePoint2::from(line.start().clone())
                .coincides_with(&start.clone().into())
                .unwrap()
        );
        assert!(
            hypercurve::CurvePoint2::from(line.end().clone())
                .coincides_with(&end.clone().into())
                .unwrap()
        );
    }
}

/// Require a typed missing native image on this source.
fn unsupported(curve: &Curve2) {
    assert!(matches!(
        curve.native_segment(),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == UncertaintyReason::Unsupported
    ));
}

/// Select the middle half of an eight-unit segment and compare its forward and reversed images.
#[test]
fn native_and_source_restricted_lines_keep_source_charts_and_reversal() {
    let curve = Curve2::try_from(LineSeg2::try_new(p(-2, 3), p(6, 3)).unwrap()).unwrap();
    line_image(&curve, p(-2, 3), p(6, 3));
    let restricted = curve
        .restrict_source(CurveParameterRange2::try_new(q(1, 4).into(), q(3, 4).into()).unwrap())
        .unwrap();
    assert!(restricted.geometry().is_none());
    assert!(restricted.source_restriction().is_some());
    line_image(&restricted, p(0, 3), p(4, 3));
    line_image(&restricted.reversed().unwrap(), p(4, 3), p(0, 3));
    let (start, end) = restricted.parameter_endpoints();
    assert_eq!(start.scalar(), Some(&q(1, 4)));
    assert_eq!(end.scalar(), Some(&q(3, 4)));
}

/// Recover the directed chord emitted by region construction while retaining selected endpoint parameters.
#[test]
fn mixed_region_chord_retains_its_source_and_exact_orientation() {
    let path = CurvePath2::try_new(vec![
        QuadraticBezier2::new(p(-2, 4), p(0, -4), p(2, 4))
            .try_into()
            .unwrap(),
        LineSeg2::try_new(p(2, 4), p(-2, 4))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let region = CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd).unwrap();
    let curves = region.boundary_loops()[0].curves().unwrap();
    let chord = curves
        .iter()
        .find(|curve| curve.family() == CurveFamily2::Line && curve.geometry().is_none())
        .unwrap();
    assert!(chord.parameter_domain().start().scalar().is_none());
    line_image(chord, p(2, 4), p(-2, 4));
    line_image(&chord.reversed().unwrap(), p(-2, 4), p(2, 4));
    assert!(chord.parameter_domain().start().scalar().is_none());
    unsupported(
        curves
            .iter()
            .find(|curve| curve.family() == CurveFamily2::QuadraticBezier)
            .unwrap(),
    );
}

/// Distinguish one full turn from either traversal of its first quarter.
#[test]
fn native_circle_and_restricted_conic_keep_complete_arc_traversal() {
    let curve =
        Curve2::try_from(CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false).unwrap())
            .unwrap();
    let image = curve.native_segment().unwrap();
    assert!(std::ptr::eq(image.source(), &curve));
    let Segment2::Arc(arc) = image.segment() else {
        panic!("expected native circle");
    };
    assert_eq!(arc.start(), &p(1, 0));
    assert_eq!(arc.end(), &p(1, 0));
    assert!(!arc.is_clockwise());
    let quarter = curve
        .restrict_source(
            CurveParameterRange2::try_new(Real::zero().into(), q(1, 4).into()).unwrap(),
        )
        .unwrap();
    assert!(quarter.geometry().is_none());
    for (source, start, end, clockwise) in [
        (quarter.clone(), p(1, 0), p(0, 1), false),
        (quarter.reversed().unwrap(), p(0, 1), p(1, 0), true),
    ] {
        let image = source.native_segment().unwrap();
        let Segment2::Arc(arc) = image.segment() else {
            panic!("expected a quarter circle");
        };
        assert_eq!(arc.start(), &start);
        assert_eq!(arc.end(), &end);
        assert_eq!(arc.center(), &p(0, 0));
        assert_eq!(arc.is_clockwise(), clockwise);
    }
}

/// A 270-degree selection crosses two chart seams. Both traversals cover
/// north and west and exclude the interior of the missing fourth quadrant.
#[test]
fn retained_major_arc_crosses_rational_chart_seams() {
    let circle =
        Curve2::try_from(CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false).unwrap())
            .unwrap();
    let major = circle
        .restrict_source(
            CurveParameterRange2::try_new(Real::zero().into(), q(3, 4).into()).unwrap(),
        )
        .unwrap();
    for (edge, reversed) in [(major.clone(), false), (major.reversed().unwrap(), true)] {
        let image = edge.native_segment().unwrap().into_segment();
        let Segment2::Arc(arc) = image else {
            panic!("expected a selected circular arc")
        };
        let (start, end) = if reversed {
            (p(0, -1), p(1, 0))
        } else {
            (p(1, 0), p(0, -1))
        };
        assert_eq!(arc.start(), &start);
        assert_eq!(arc.end(), &end);
        assert_eq!(arc.is_clockwise(), reversed);
        assert!(arc.contains_point(&p(0, 1)).unwrap());
        assert!(arc.contains_point(&p(-1, 0)).unwrap());
        assert!(!arc.contains_point(&Point2::new(q(3, 5), q(-4, 5))).unwrap());
        let chord = Curve2::try_from(LineSeg2::try_new(end, start).unwrap()).unwrap();
        let path = CurvePath2::try_new(vec![edge, chord]).unwrap();
        let result = path.straight_skeleton().unwrap();
        let graph = result.skeleton().unwrap();
        let expected = ((Real::from(2) + Real::from(2).sqrt().unwrap()) / Real::from(4)).unwrap();
        assert_eq!(
            hyperlimit::compare_reals(graph.maximum_time(), &expected, PredicatePolicy::STRICT)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(graph.arcs().len(), 2);
    }
}

/// Check a translated chord and the exact certainty of its native proof under a permissive policy.
#[test]
fn represented_chord_offsets_stay_distinct_in_approximate_ambient_scope() {
    let gap: Real = "1e-12".parse().unwrap();
    let start = Point2::new(Real::pi(), gap.clone());
    let end = Point2::new(Real::pi() + Real::one(), gap);
    let curve = Curve2::try_line(start.clone().into(), end.clone().into()).unwrap();
    assert!(curve.geometry().is_none());
    let view =
        hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || curve.native_segment());
    assert_eq!(view.certainty(), CurveCertainty::Certified);
    let view = view.into_unverified().unwrap();
    assert!(std::ptr::eq(view.source(), &curve));
    line_image(&curve, start, end);
}

/// Compare the forward and reversed regular parallel with its known unit-displaced endpoints.
#[test]
fn regular_line_parallel_reuses_the_complete_source_proof() {
    let source = QuadraticBezier2::new(p(0, 0), p(2, 0), p(4, 0));
    let range = BezierParameterRange2::try_new(
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    )
    .unwrap();
    let curve =
        Curve2::try_analytic_parallel(source.parallel_left(Real::one()).unwrap(), range).unwrap();
    assert_eq!(curve.family(), CurveFamily2::AnalyticParallel);
    line_image(&curve, p(0, 1), p(4, 1));
    line_image(&curve.reversed().unwrap(), p(4, 1), p(0, 1));
}

/// Use an exact interior overshoot and an exterior quadratic chart to reject unsafe endpoint fits.
#[test]
fn source_line_fit_cannot_certify_a_nonmonotone_trim() {
    // x(t) = 4t(1-t)^3 + t^4 has all controls in [0,1], but reverses
    // between 1/4 and 1/2. Its point at 13/50 exceeds both trim endpoints.
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(1, 0), p(0, 0), p(0, 0), p(1, 0)],
        vec![Real::one(); 5],
    )
    .unwrap();
    assert!(matches!(
        source.fit_exact_line_image().unwrap(),
        BezierLineImageFitRelation::Fit(_)
    ));
    let curve = Curve2::try_from(source).unwrap();
    let middle = curve.point_at(&q(13, 50).into()).unwrap();
    let x = middle.coordinates().unwrap().x();
    assert_eq!(x, &q(2_662_517, 6_250_000));
    assert_eq!(
        x.certified_cmp_until(&q(109, 256), Real::DEFAULT_COMPARISON_FLOOR)
            .ordering(),
        Some(std::cmp::Ordering::Greater)
    );
    let trim = curve
        .restrict_source(CurveParameterRange2::try_new(q(1, 4).into(), q(1, 2).into()).unwrap())
        .unwrap();
    unsupported(&trim);
    unsupported(&curve);

    // The source x=t² is injective only on its original unit chart.
    let exterior = Curve2::try_from_bezier_range(
        CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0))),
        CurveParameterRange2::try_new(Real::from(-1).into(), q(1, 2).into()).unwrap(),
    )
    .unwrap();
    assert!(exterior.geometry().is_none());
    unsupported(&exterior);
}

/// Retain both native NURBS spans unless a whole-source primitive proof covers the interval.
#[test]
fn multiple_spans_are_not_silently_merged() {
    let curve = Curve2::try_nurbs(
        1,
        vec![p(0, 0), p(1, 0), p(2, 0)],
        vec![Real::one(); 3],
        vec![0.into(), 0.into(), 1.into(), 2.into(), 2.into()],
    )
    .unwrap();
    assert_eq!(curve.native_bezier_fragments().unwrap().len(), 2);
    unsupported(&curve);
}

/// Check directed line images for nonuniform polynomial and rational parameterizations.
#[test]
fn native_monotone_polynomial_and_single_span_nurbs_images_remain_oriented() {
    for curve in [
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(4, 0))).unwrap(),
        Curve2::try_from(CubicBezier2::new(p(0, 0), p(0, 0), p(2, 0), p(4, 0))).unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![p(0, 0), p(2, 0), p(4, 0)],
                vec![1.into(), 2.into(), 1.into()],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_nurbs(
            2,
            vec![p(0, 0), p(2, 0), p(4, 0)],
            vec![Real::one(); 3],
            vec![0.into(), 0.into(), 0.into(), 1.into(), 1.into(), 1.into()],
        )
        .unwrap(),
    ] {
        assert!(curve.geometry().is_some());
        line_image(&curve, p(0, 0), p(4, 0));
        line_image(&curve.reversed().unwrap(), p(4, 0), p(0, 0));
    }
}

/// Inspect both views inside the scope so its outer receipt cannot mask a
/// successful publication after refusal. Retry the same warmed source charts.
#[test]
fn native_views_observe_shared_work() {
    use hypercurve::{
        CancellationToken, CurveOperation2, WorkBudget, WorkKind, WorkUsage, evaluate_with_budget,
        evaluate_with_cancellable_budget,
    };

    let stored = Curve2::try_from(LineSeg2::try_new(p(-2, 3), p(6, 3)).unwrap()).unwrap();
    let reversed = stored
        .restrict_source(CurveParameterRange2::try_new(q(1, 4).into(), q(3, 4).into()).unwrap())
        .unwrap()
        .reversed()
        .unwrap();
    let check = |_cold: bool| {
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            for (source, admissions) in [(&stored, 0), (&reversed, 1)] {
                dispatch_trace::reset();
                dispatch_trace::with_recording(|| {
                    source.native_image().unwrap();
                    source.native_segment().unwrap();
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hypercurve", "line-endpoint-admission", "distinct-rational"),
                    2 * admissions
                );
                assert_eq!(trace.layer_count("hypercurve"), 2 * admissions);
                // First use resolves the selected endpoints. The stored
                // line and subsequent views reuse their existing proofs.
                let signs = u64::from(_cold) * 8 * admissions;
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    ),
                    signs
                );
                assert_eq!(trace.layer_count("hyperlimit"), signs);
            }
        }
        let borrowed = stored.native_image().unwrap();
        assert!(std::ptr::eq(
            borrowed.geometry(),
            stored.geometry().unwrap()
        ));
        line_image(&stored, p(-2, 3), p(6, 3));
        let recovered = reversed.native_image().unwrap();
        assert!(std::ptr::eq(recovered.source(), &reversed));
        let CurveGeometry2::Line(line) = recovered.into_geometry() else {
            panic!("expected the selected line");
        };
        assert_eq!(line.start(), &p(4, 3));
        assert_eq!(line.end(), &p(0, 3));
        line_image(&reversed, p(4, 3), p(0, 3));
    };
    let denied = || {
        for curve in [&stored, &reversed] {
            let blocked = |error| {
                matches!(error, Some(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::NativeTopology
                && b.family() == Some(curve.family())
                && b.reason() == UncertaintyReason::BudgetExhausted)
            };
            assert_eq!(
                [
                    blocked(curve.native_image().err()),
                    blocked(curve.native_segment().err())
                ],
                [true; 2]
            );
        }
    };
    check(true);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let exhausted = evaluate_with_budget(policy, WorkBudget::ZERO, || {
            hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            denied();
        });
        assert_eq!(
            exhausted.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        let token = CancellationToken::new();
        let cancelled =
            evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                denied();
            });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = evaluate_with_budget(policy, WorkBudget::ZERO, || check(false));
        assert_eq!(retry.usage, WorkUsage::default());
        retry.result.unwrap().certified().unwrap();
    }
}
