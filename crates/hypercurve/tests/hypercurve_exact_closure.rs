//! Exercise offsets and Booleans after public path admission has regularized the inputs.

/// Run each geometry query under its explicit predicate policy.
mod support;
use hypercurve::{
    BooleanOp, Curve2, CurveCertainty, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule,
    LineSeg2, OffsetCornerStyle2, Point2, PredicatePolicy, RationalBezier2, Real,
    RegionPointLocation,
};

/// Construct an exact planar grid point.
fn point(x: i32, y: i32) -> Point2 {
    Point2::from_values(x, y)
}

/// Form an exact scalar quotient for nonzero fixture denominators.
fn ratio(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Close a degree-five positive-weight rational span with its baseline and mark the loop as material.
fn rational_convex_cap() -> CurveRegion2 {
    // W(t) = 1 + 5t + t^5 is positive. The x-derivative numerator is
    // strictly positive and the curvature numerator is negative inside
    // (0, 1), so this bounds a simple convex cap with the closing line.
    // Both endpoint curvatures vanish, but the squared speeds are 200 and
    // 1250/49: a parallel derivative is not a unit tangent.
    let curve = RationalBezier2::try_new(
        vec![
            point(0, 0),
            point(1, 1),
            point(2, 2),
            point(3, 2),
            point(4, 1),
            point(5, 0),
        ],
        [1, 2, 3, 4, 5, 7].into_iter().map(Real::from).collect(),
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(curve).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(5, 0), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap()
}

/// Explicit regularization of the admitted cap keeps its boundary before offsetting.
#[test]
fn rational_cap_round_offset_after_regularization_replay() {
    let original = rational_convex_cap();
    let cap = original.regularized_region().unwrap();
    assert_eq!(cap, original);
    assert_cap_round_offset(&cap);
}

/// Offset the cap directly when its signed-area integral has no returned scalar.
#[test]
fn authored_rational_cap_offset_does_not_require_a_signed_area_representation() {
    let cap = rational_convex_cap();
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || cap.signed_area())
            .unwrap()
            .value,
        None,
    );
    assert_cap_round_offset(&cap);
}

/// Check the one-tenth round offset at the parallel baseline and on both sides of it.
fn assert_cap_round_offset(cap: &CurveRegion2) {
    let offset = crate::support::under(&PredicatePolicy::STRICT, || {
        cap.offset(ratio(1, 10), &OffsetCornerStyle2::Round)
    })
    .expect("a convex rational cap has an exactly representable round offset");
    assert_eq!(offset.certainty, CurveCertainty::Certified);
    assert_eq!(offset.value.boundary_loops().len(), 1);

    for (sample, expected) in [
        (point(2, 1), RegionPointLocation::Inside),
        (point(0, 0), RegionPointLocation::Inside),
        (
            Point2::new(Real::from(2), ratio(-1, 10)),
            RegionPointLocation::Boundary,
        ),
        (
            Point2::new(Real::from(2), ratio(-1, 20)),
            RegionPointLocation::Inside,
        ),
        (
            Point2::new(Real::from(2), ratio(-1, 5)),
            RegionPointLocation::Outside,
        ),
        (point(2, 3), RegionPointLocation::Outside),
    ] {
        let location = crate::support::under(&PredicatePolicy::STRICT, || {
            offset.value.classify_point(&sample.clone().into())
        })
        .unwrap();
        assert_eq!(location.certainty, CurveCertainty::Certified);
        assert_eq!(location.value, expected);
    }
}

/// Author two overlapping nonzero-winding rectangles whose regularized union is five units by two.
fn overlapping_material_rectangles() -> CurveRegion2 {
    let rectangle = |left, right| {
        let points = [
            point(left, 0),
            point(right, 0),
            point(right, 2),
            point(left, 2),
            point(left, 0),
        ];
        CurvePath2::try_new(
            points
                .windows(2)
                .map(|pair| {
                    Curve2::try_from(LineSeg2::try_new(pair[0].clone(), pair[1].clone()).unwrap())
                        .unwrap()
                })
                .collect(),
        )
        .unwrap()
    };
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[rectangle(0, 3), rectangle(2, 5)],
        &[CurveRegionLoopRole::Material; 2],
        &[FillRule::NonZero; 2],
    )
    .unwrap()
}

/// Admission merges the rectangles. A zero offset must preserve the
/// single material loop, including the interior of the overlap.
#[test]
fn zero_offset_preserves_regularized_material() {
    let region = overlapping_material_rectangles();
    assert_eq!(region.boundary_loops().len(), 1);
    assert_eq!(region.filled_area().unwrap(), Some(Real::from(10)));
    let result = crate::support::under(&PredicatePolicy::STRICT, || {
        region.offset(Real::zero(), &OffsetCornerStyle2::Round)
    })
    .unwrap();
    assert_eq!(result.certainty, CurveCertainty::Certified);
    assert_eq!(result.value.boundary_loops().len(), 1);
    assert_eq!(
        result
            .value
            .classify_point(&Point2::new(ratio(5, 2), Real::one()).into())
            .unwrap(),
        RegionPointLocation::Inside
    );
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || result.value.filled_area())
            .unwrap()
            .value,
        Some(Real::from(10)),
    );

    #[cfg(feature = "dispatch-trace")]
    {
        hyperreal::dispatch_trace::reset();
        let replayed = hyperreal::dispatch_trace::with_recording(|| {
            crate::support::under(&PredicatePolicy::STRICT, || {
                result.value.regularized_region()
            })
        })
        .unwrap();
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(replayed.value, result.value);
        assert_eq!(
            trace.path_count("hypercurve", "regularization-successor", "forced-bijection"),
            0,
            "a compact native boundary must retain its normalization certificate",
        );
    }
}

/// Check all four regularized Boolean operations in batch and individually with identical and empty operands.
#[test]
fn identical_and_empty_booleans_preserve_regularized_material() {
    let region = overlapping_material_rectangles();
    let empty = CurveRegion2::empty();
    let policy = PredicatePolicy::STRICT;
    for (first, second, nonempty_results) in [
        (&region, &region, [true, true, false, false]),
        (&region, &empty, [true, false, true, true]),
        (&empty, &region, [true, false, false, true]),
    ] {
        let batch = crate::support::under(&policy, || first.boolean_regions(second)).unwrap();
        assert_eq!(batch.certainty, CurveCertainty::Certified);
        for ((operation, result), nonempty) in [
            (BooleanOp::Union, batch.value.union()),
            (BooleanOp::Intersection, batch.value.intersection()),
            (BooleanOp::Difference, batch.value.difference()),
            (BooleanOp::Xor, batch.value.xor()),
        ]
        .into_iter()
        .zip(nonempty_results)
        {
            let single =
                crate::support::under(&policy, || first.boolean_region(second, operation)).unwrap();
            assert_eq!(single.certainty, CurveCertainty::Certified);
            for result in [result, &single.value] {
                assert_eq!(result.boundary_loops().len(), usize::from(nonempty));
                assert_eq!(
                    crate::support::under(&policy, || result.filled_area())
                        .unwrap()
                        .value,
                    Some(Real::from(if nonempty { 10 } else { 0 })),
                );
                assert_eq!(
                    crate::support::under(&policy, || result.classify_point(&point(2, 1).into()))
                        .unwrap()
                        .value,
                    if nonempty {
                        RegionPointLocation::Inside
                    } else {
                        RegionPointLocation::Outside
                    },
                );
            }
        }
    }
}

/// A quartic boundary folds under outward offset. An exact distance witness places the folded middle point inside the dilation.
#[test]
fn curved_offset_regularizes_interior_folds_despite_convex_endpoint_turns() {
    // The upper boundary is y = 1 - 8*x^2*(1-x)^2. Every corner
    // turns left, but the upper curve is concave near its middle. At distance
    // 1/4 its parallel folds: the middle parameter maps to (1/2, 3/4),
    // which must be strictly inside the regularized dilation.
    let top = RationalBezier2::try_new(
        vec![
            point(1, 1),
            Point2::new(ratio(3, 4), Real::one()),
            Point2::new(ratio(1, 2), ratio(-1, 3)),
            Point2::new(ratio(1, 4), Real::one()),
            point(0, 1),
        ],
        vec![Real::one(); 5],
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(0, 0), point(1, 0))
            .unwrap()
            .try_into()
            .unwrap(),
        LineSeg2::try_new(point(1, 0), point(1, 1))
            .unwrap()
            .try_into()
            .unwrap(),
        top.try_into().unwrap(),
        LineSeg2::try_new(point(0, 1), point(0, 0))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    let sample = Point2::new(ratio(1, 2), ratio(3, 4));
    let source_witness = Point2::new(ratio(1, 3), ratio(49, 81));
    // This exact boundary witness is strictly less than 1/4 from sample:
    // squared distance is 5125/104976 < 1/16.
    assert_eq!(
        source_witness.distance_squared(&sample),
        ratio(5125, 104976)
    );
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || region
            .classify_point(&source_witness.clone().into()))
        .unwrap()
        .value,
        RegionPointLocation::Boundary,
    );
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::reset();
    #[cfg(feature = "dispatch-trace")]
    let _trace_guard = hyperreal::dispatch_trace::recording_scope();
    let offset = crate::support::under(&PredicatePolicy::STRICT, || {
        region.offset(ratio(1, 4), &OffsetCornerStyle2::Round)
    })
    .unwrap();
    assert_eq!(offset.certainty, CurveCertainty::Certified);
    assert_eq!(offset.value.boundary_loops().len(), 1);
    #[cfg(feature = "dispatch-trace")]
    assert_eq!(
        hyperreal::dispatch_trace::take_trace().path_count(
            "hypercurve",
            "curve-region-exact-offset-regularization",
            "convex-boundary-certificate"
        ),
        0,
        "left-turning junctions alone do not certify a convex curve",
    );
    for sample in [
        Point2::new(ratio(1, 2), ratio(74, 100)),
        sample,
        Point2::new(ratio(1, 2), ratio(76, 100)),
    ] {
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || offset
                .value
                .classify_point(&sample.clone().into()))
            .unwrap()
            .value,
            RegionPointLocation::Inside,
            "the raw fold and both incident faces belong to the regularized dilation",
        );
    }
}

/// A vertical stripe cuts a rational cap. Check all four point-membership combinations under both policies.
#[test]
fn authored_rational_boolean_operands_do_not_require_signed_area() {
    let cap = rational_convex_cap();
    let stripe_vertices = [
        point(2, -1),
        point(3, -1),
        point(3, 3),
        point(2, 3),
        point(2, -1),
    ];
    let stripe_path = CurvePath2::try_new(
        stripe_vertices
            .windows(2)
            .map(|pair| {
                LineSeg2::try_new(pair[0].clone(), pair[1].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let stripe = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[stripe_path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    let samples = [
        (Point2::new(ratio(5, 2), ratio(1, 2)), true, true),
        (Point2::new(ratio(5, 2), ratio(-1, 2)), false, true),
        (Point2::new(Real::one(), ratio(1, 10)), true, false),
        (point(6, 6), false, false),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let batch = crate::support::under(&policy, || cap.boolean_regions(&stripe))
            .expect("an exact Boolean boundary does not require a Green integral");
        assert_eq!(batch.certainty, CurveCertainty::Certified);
        for (operation, result) in [
            (BooleanOp::Union, batch.value.union()),
            (BooleanOp::Intersection, batch.value.intersection()),
            (BooleanOp::Difference, batch.value.difference()),
            (BooleanOp::Xor, batch.value.xor()),
        ] {
            let single =
                crate::support::under(&policy, || cap.boolean_region(&stripe, operation)).unwrap();
            assert_eq!(single.certainty, CurveCertainty::Certified);
            for (sample, in_cap, in_stripe) in &samples {
                let inside = match operation {
                    BooleanOp::Union => in_cap | in_stripe,
                    BooleanOp::Intersection => in_cap & in_stripe,
                    BooleanOp::Difference => in_cap & !in_stripe,
                    BooleanOp::Xor => in_cap ^ in_stripe,
                };
                let expected = if inside {
                    RegionPointLocation::Inside
                } else {
                    RegionPointLocation::Outside
                };
                for result in [result, &single.value] {
                    assert_eq!(
                        crate::support::under(&policy, || result
                            .classify_point(&sample.clone().into()))
                        .unwrap()
                        .value,
                        expected,
                        "{operation:?}, sample {sample:?}",
                    );
                }
            }
        }
    }
}
