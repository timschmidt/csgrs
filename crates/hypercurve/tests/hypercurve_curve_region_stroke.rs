//! Public stroke contracts for cap extent, joins, source singularities and policy receipts.

mod support;
use hypercurve::CurveFamily2;

use hypercurve::{
    BooleanOp, CircularArc2, CubicBezier2, Curve2, CurveCertainty, CurveError, CurvePath2,
    CurveRegion2, ExactCurveError, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2,
    PredicatePolicy, QuadraticBezier2, RationalBezier2, Real, RegionPointLocation,
};

/// Construct an exact integer coordinate or stroke dimension.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a reduced rational fixture value. All denominators in these tests are nonzero.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).unwrap()
}

/// Build a represented planar point from exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Build a directed path segment from two distinct integer-coordinate endpoints.
fn line(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> Curve2 {
    Curve2::try_from(LineSeg2::try_new(p(start_x, start_y), p(end_x, end_y)).unwrap()).unwrap()
}

/// Classify a represented point in a completed stroke using the public region query.
fn location(region: &CurveRegion2, point: Point2) -> RegionPointLocation {
    region.classify_point(&point.clone().into()).unwrap()
}

/// Distinguish butt, round and square caps at rational points beyond the ends of a horizontal line.
#[test]
fn exact_path_stroke_cap_styles_have_their_defined_extent() {
    let path = CurvePath2::try_new(vec![line(0, 0, 4, 0)]).unwrap();
    let stroke =
        |cap| CurveRegion2::stroke_path(&path, s(1), &OffsetCornerStyle2::Round, cap).unwrap();

    let butt = stroke(OffsetCap::Butt);
    assert_eq!(
        location(&butt, Point2::new(q(-1, 2), s(0))),
        RegionPointLocation::Outside
    );
    assert_eq!(
        location(&butt, Point2::new(s(2), q(1, 2))),
        RegionPointLocation::Inside
    );

    let round = stroke(OffsetCap::Round);
    assert_eq!(
        location(&round, Point2::new(q(-1, 2), s(0))),
        RegionPointLocation::Inside
    );
    assert_eq!(
        location(&round, Point2::new(s(-1), s(-1))),
        RegionPointLocation::Outside
    );

    let square = stroke(OffsetCap::Square);
    assert_eq!(
        location(&square, Point2::new(q(-1, 2), q(3, 4))),
        RegionPointLocation::Inside
    );
    assert_eq!(
        location(&square, Point2::new(q(-3, 2), s(0))),
        RegionPointLocation::Outside
    );
}

/// Distinguish bevel, round and miter joins with two points outside a right-angle turn.
#[test]
fn exact_path_stroke_corner_styles_share_the_region_offset_solver() {
    let path = CurvePath2::try_new(vec![line(0, 0, 4, 0), line(4, 0, 4, 4)]).unwrap();
    let stroke = |style: &OffsetCornerStyle2| {
        CurveRegion2::stroke_path(&path, s(1), style, OffsetCap::Butt).unwrap()
    };

    let bevel = stroke(&OffsetCornerStyle2::Bevel);
    let round = stroke(&OffsetCornerStyle2::Round);
    let miter = stroke(&OffsetCornerStyle2::Miter { limit: s(4) });
    let round_only = Point2::new(q(9, 2), q(-3, 4));
    let miter_only = Point2::new(q(19, 4), q(-3, 4));
    assert_eq!(
        location(&bevel, round_only.clone()),
        RegionPointLocation::Outside
    );
    assert_eq!(location(&round, round_only), RegionPointLocation::Inside);
    assert_eq!(
        location(&round, miter_only.clone()),
        RegionPointLocation::Outside
    );
    assert_eq!(location(&miter, miter_only), RegionPointLocation::Inside);
}

/// Check material beyond a reversal for each join convention and beyond both turns of a closed retraced line.
#[test]
fn exact_path_stroke_regularizes_a_parallel_reversal_corner() {
    let path = CurvePath2::try_new(vec![line(0, 0, 2, 0), line(2, 0, 1, 0)]).unwrap();
    let stroke = |style: &OffsetCornerStyle2| {
        CurveRegion2::stroke_path(&path, s(1), style, OffsetCap::Butt).unwrap()
    };
    let round = stroke(&OffsetCornerStyle2::Round);

    assert_eq!(
        location(&round, Point2::new(q(5, 2), s(0))),
        RegionPointLocation::Inside
    );
    assert_eq!(
        location(&round, Point2::new(q(7, 2), s(0))),
        RegionPointLocation::Outside
    );
    for nonround in [
        OffsetCornerStyle2::Bevel,
        OffsetCornerStyle2::Miter { limit: s(4) },
    ] {
        let stroke = stroke(&nonround);
        assert_eq!(
            location(&stroke, Point2::new(q(5, 2), s(0))),
            RegionPointLocation::Outside
        );
        assert_eq!(
            location(&stroke, Point2::new(q(3, 2), s(0))),
            RegionPointLocation::Inside
        );
    }

    let closed = CurvePath2::try_new(vec![line(0, 0, 2, 0), line(2, 0, 0, 0)]).unwrap();
    let capsule =
        CurveRegion2::stroke_path(&closed, s(1), &OffsetCornerStyle2::Round, OffsetCap::Butt)
            .unwrap();
    assert_eq!(
        location(&capsule, Point2::new(q(-1, 2), s(0))),
        RegionPointLocation::Inside
    );
    assert_eq!(
        location(&capsule, Point2::new(q(5, 2), s(0))),
        RegionPointLocation::Inside
    );
}

/// The collinear Bézier has x(t) = 8t − 18t² + 12t³. Its derivative
/// changes sign at 1/3 and 2/3, giving round turns at x = 10/9 and 8/9.
/// At half-width two the turns extend beyond both butt ends of the authored curve.
#[test]
fn round_turns_on_a_retraced_bezier_extend_beyond_its_butt_caps() {
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(2, 0), p(1, 0), p(0, 0), p(2, 0)],
        vec![Real::one(); 5],
    )
    .unwrap();
    for (t, x) in [(q(1, 3), q(10, 9)), (q(2, 3), q(8, 9))] {
        assert_eq!(source.point_at(&t).unwrap(), Point2::new(x, s(0)));
        assert_eq!(source.derivative_at(&t).unwrap().dx(), &s(0));
    }
    let path = CurvePath2::try_new(vec![source.try_into().unwrap()]).unwrap();
    let stroke = crate::support::under(&PredicatePolicy::STRICT, || {
        CurveRegion2::stroke_path(&path, s(2), &OffsetCornerStyle2::Round, OffsetCap::Butt)
    })
    .unwrap();
    assert_eq!(stroke.certainty, CurveCertainty::Certified);
    for x in [-1, 3] {
        assert_eq!(
            location(&stroke.value, p(x, 0)),
            RegionPointLocation::Inside
        );
    }
    for x in [-2, 4] {
        assert_eq!(
            location(&stroke.value, p(x, 0)),
            RegionPointLocation::Outside
        );
    }
}

/// A collinear split adds no corner. The two constructed strokes have empty regularized symmetric difference.
#[test]
fn exact_path_stroke_is_invariant_to_a_collinear_partition() {
    let stroke = |path: CurvePath2| {
        CurveRegion2::stroke_path(&path, s(1), &OffsetCornerStyle2::Round, OffsetCap::Butt).unwrap()
    };
    let whole = stroke(CurvePath2::try_new(vec![line(0, 0, 4, 0)]).unwrap());
    let partitioned =
        stroke(CurvePath2::try_new(vec![line(0, 0, 2, 0), line(2, 0, 4, 0)]).unwrap());
    let symmetric_difference = partitioned.boolean_region(&whole, BooleanOp::Xor).unwrap();
    assert!(symmetric_difference.is_empty());
}

/// Check invalid nonpositive widths and the policy-specific outcome when a width cannot be separated from zero.
#[test]
fn path_stroke_requires_a_policy_positive_half_width() {
    let path = CurvePath2::try_new(vec![line(0, 0, 4, 0)]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for half_width in [s(0), s(-1)] {
            assert!(matches!(
                crate::support::under(&policy, || CurveRegion2::stroke_path(
                    &path,
                    half_width,
                    &OffsetCornerStyle2::Round,
                    OffsetCap::Butt
                )),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidOffsetOptions,
                    ..
                })
            ));
        }
    }

    let undecidable_zero = support::terminally_unresolved_zero();
    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurveRegion2::stroke_path(
            &path,
            undecidable_zero.clone(),
            &OffsetCornerStyle2::Round,
            OffsetCap::Butt)),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == hypercurve::UncertaintyReason::RealSign
    ));
    assert!(matches!(
        crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
            CurveRegion2::stroke_path(
                &path,
                undecidable_zero,
                &OffsetCornerStyle2::Round,
                OffsetCap::Butt,
            )
        }),
        Err(ExactCurveError::Invalid {
            cause: CurveError::InvalidOffsetOptions,
            ..
        })
    ));
}

/// A strict stroke of crossing segments includes their crossing in the material interior.
#[test]
fn self_crossing_source_is_regularized_instead_of_rejected() {
    let path =
        CurvePath2::try_new(vec![line(0, 0, 4, 4), line(4, 4, 0, 4), line(0, 4, 4, 0)]).unwrap();
    let stroke = crate::support::under(&PredicatePolicy::STRICT, || {
        CurveRegion2::stroke_path(&path, q(1, 4), &OffsetCornerStyle2::Round, OffsetCap::Round)
    })
    .unwrap();
    assert_eq!(stroke.certainty, CurveCertainty::Certified);
    assert!(!stroke.value.is_empty());
    assert_eq!(
        location(&stroke.value, p(2, 2)),
        RegionPointLocation::Inside
    );
}

/// All three cap styles produce the same closed-square stroke, including its center hole.
#[test]
fn closed_path_stroke_is_cyclic_and_does_not_apply_caps() {
    let path = CurvePath2::try_new(vec![
        line(0, 0, 4, 0),
        line(4, 0, 4, 4),
        line(4, 4, 0, 4),
        line(0, 4, 0, 0),
    ])
    .unwrap();
    let stroke =
        |cap| CurveRegion2::stroke_path(&path, s(1), &OffsetCornerStyle2::Round, cap).unwrap();
    let butt = stroke(OffsetCap::Butt);
    assert_eq!(butt, stroke(OffsetCap::Round));
    assert_eq!(butt, stroke(OffsetCap::Square));
    assert_eq!(location(&butt, p(2, 2)), RegionPointLocation::Outside);
    assert_eq!(
        location(&butt, Point2::new(s(2), q(1, 2))),
        RegionPointLocation::Inside
    );
}

/// At half-width equal to the source radius the inner semicircle collapses. Check the surviving stroke under strict policy.
#[test]
fn exact_path_stroke_handles_an_arc_parallel_radius_collapse() {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap()).unwrap(),
    ])
    .unwrap();
    let stroke = crate::support::under(&PredicatePolicy::STRICT, || {
        CurveRegion2::stroke_path(&path, s(1), &OffsetCornerStyle2::Round, OffsetCap::Round)
    })
    .unwrap();
    assert_eq!(stroke.certainty, CurveCertainty::Certified);
    assert_eq!(
        location(&stroke.value, Point2::new(s(1), q(-1, 2))),
        RegionPointLocation::Inside
    );
    assert_eq!(
        location(&stroke.value, p(1, 3)),
        RegionPointLocation::Outside
    );
}

/// Probe the circular endpoint in its oriented tangent frame to distinguish butt, round and square caps.
#[test]
fn curved_endpoint_caps_use_the_exact_one_sided_tangent() {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap()).unwrap(),
    ])
    .unwrap();
    let stroke =
        |cap| CurveRegion2::stroke_path(&path, q(1, 2), &OffsetCornerStyle2::Round, cap).unwrap();
    let behind_start = Point2::new(q(-1, 4), q(-1, 4));
    assert_eq!(
        location(&stroke(OffsetCap::Butt), behind_start.clone()),
        RegionPointLocation::Outside
    );
    assert_eq!(
        location(&stroke(OffsetCap::Round), behind_start),
        RegionPointLocation::Inside
    );

    let square_only = Point2::new(q(-9, 20), q(-9, 20));
    assert_eq!(
        location(&stroke(OffsetCap::Round), square_only.clone()),
        RegionPointLocation::Outside
    );
    assert_eq!(
        location(&stroke(OffsetCap::Square), square_only),
        RegionPointLocation::Inside
    );
}

/// Check the square extension at either end of a straight quadratic whose first derivative vanishes there.
#[test]
fn square_cap_uses_the_first_nonzero_endpoint_derivative() {
    let start_singular = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(0, 0), p(4, 0))).unwrap(),
    ])
    .unwrap();
    let start_stroke = CurveRegion2::stroke_path(
        &start_singular,
        s(1),
        &OffsetCornerStyle2::Round,
        OffsetCap::Square,
    )
    .unwrap();
    assert_eq!(
        location(&start_stroke, Point2::new(q(-1, 2), q(1, 2))),
        RegionPointLocation::Inside
    );

    let end_singular = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(4, 0), p(4, 0))).unwrap(),
    ])
    .unwrap();
    let end_stroke = CurveRegion2::stroke_path(
        &end_singular,
        s(1),
        &OffsetCornerStyle2::Round,
        OffsetCap::Square,
    )
    .unwrap();
    assert_eq!(
        location(&end_stroke, Point2::new(q(9, 2), q(1, 2))),
        RegionPointLocation::Inside
    );
}

/// Reverse the cusp (u²,u³) and check the cap on both source traversals using exact inside and outside points.
#[test]
fn nonlinear_source_cusp_endpoint_uses_its_exact_one_sided_frame() {
    // P(u)=(u^2,u^3) has a nonlinear source cusp at its first endpoint.
    // Reversing its controls moves the same cusp to the final endpoint and
    // requires the even-order endpoint derivative to be orientation-corrected.
    let third = q(1, 3);
    let curves = [
        CubicBezier2::new(
            p(0, 0),
            p(0, 0),
            Point2::new(third.clone(), Real::zero()),
            p(1, 1),
        ),
        CubicBezier2::new(p(1, 1), Point2::new(third, Real::zero()), p(0, 0), p(0, 0)),
    ];
    for curve in curves {
        let path = CurvePath2::try_new(vec![Curve2::try_from(curve).unwrap()]).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let stroke_call = || {
                crate::support::under(&policy, || {
                    CurveRegion2::stroke_path(
                        &path,
                        q(1, 4),
                        &OffsetCornerStyle2::Round,
                        OffsetCap::Square,
                    )
                })
            };
            #[cfg(feature = "dispatch-trace")]
            let stroke = hyperreal::dispatch_trace::with_recording(stroke_call);
            #[cfg(not(feature = "dispatch-trace"))]
            let stroke = stroke_call();
            let stroke = stroke.unwrap_or_else(|error| {
                #[cfg(feature = "dispatch-trace")]
                let trace = hyperreal::dispatch_trace::take_trace()
                    .dispatch
                    .into_iter()
                    .filter(|entry| entry.layer == "hypercurve")
                    .collect::<Vec<_>>();
                #[cfg(not(feature = "dispatch-trace"))]
                let trace = ();
                panic!("a nonlinear endpoint source cusp must remain strokeable: policy={policy:?}, error={error:?}; {trace:?}")
            });
            assert_eq!(stroke.certainty, CurveCertainty::Certified);
            assert_eq!(
                location(&stroke.value, Point2::new(q(-1, 8), Real::zero())),
                RegionPointLocation::Inside,
            );
            assert_eq!(
                location(&stroke.value, Point2::new(q(-3, 8), Real::zero())),
                RegionPointLocation::Outside,
            );
        }
    }
}

/// Compare strict and approximate-policy stroke values and inspect the boundary for a retained analytic parallel.
#[test]
fn nonlinear_path_stroke_retains_exact_parallels_under_both_policies() {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(p(0, 0), p(1, 2), p(3, 2), p(4, 0))).unwrap(),
    ])
    .unwrap();
    let run = |policy| {
        crate::support::under(policy, || {
            CurveRegion2::stroke_path(&path, q(1, 10), &OffsetCornerStyle2::Round, OffsetCap::Butt)
        })
    };
    let strict = run(&PredicatePolicy::STRICT).unwrap();
    let approximate = run(&PredicatePolicy::APPROXIMATE_512).unwrap();
    assert_eq!(strict.value, approximate.value);
    assert!(strict.value.boundary_loops().iter().any(|loop_| {
        loop_
            .curves()
            .unwrap()
            .iter()
            .any(|fragment| fragment.family() == CurveFamily2::AnalyticParallel)
    }));
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurveRegion2::stroke_path(
            &path,
            Real::zero(),
            &OffsetCornerStyle2::Round,
            OffsetCap::Butt
        )),
        Err(ExactCurveError::Invalid { .. })
    ));
}

#[test]
#[ignore = "long exact end-to-end source-cusp regression; run explicitly in release mode"]
/// The two incident branches of the semicubical cusp at u=1/2 have opposite one-sided tangents. Check their regularized stroke.
fn exact_path_stroke_splits_an_interior_source_cusp() {
    // P(u) = ((2u - 1)^2, (2u - 1)^3).  Both first derivatives vanish at
    // u=1/2, while the two regular incident branches have exact opposite
    // one-sided tangents.  A stroke must partition at that source singularity
    // and regularize the two branch bands instead of rejecting the whole
    // authored cubic.
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            p(1, -1),
            Point2::new(q(-1, 3), s(1)),
            Point2::new(q(-1, 3), s(-1)),
            p(1, 1),
        ))
        .unwrap(),
    ])
    .unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let stroke_call = || {
            crate::support::under(&policy, || {
                CurveRegion2::stroke_path(
                    &path,
                    q(1, 4),
                    &OffsetCornerStyle2::Round,
                    OffsetCap::Round,
                )
            })
        };
        #[cfg(feature = "dispatch-trace")]
        let stroke = hyperreal::dispatch_trace::with_recording(stroke_call);
        #[cfg(not(feature = "dispatch-trace"))]
        let stroke = stroke_call();
        let stroke = stroke.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace()
                .dispatch
                .into_iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            #[cfg(not(feature = "dispatch-trace"))]
            let trace = ();
            panic!("an exact source cusp must remain strokeable: policy={policy:?}, error={error:?}; {trace:?}")
        });
        assert_eq!(stroke.certainty, CurveCertainty::Certified);
        assert!(!stroke.value.is_empty());
        assert_eq!(
            location(&stroke.value, p(0, 0)),
            RegionPointLocation::Inside
        );
    }
}

#[test]
#[ignore = "long exact degree-four end-to-end regression; about 24 seconds in release mode"]
/// Exercise a quartic with a double tangent zero. Its two incident intervals share a normal sheet at the stationary point.
fn exact_path_stroke_preserves_an_even_multiplicity_stationary_source() {
    // With s=2u-1, P(u)=(s^3,s^4) has P'(u)=s^2(6,8s).
    // The common hodograph factor has even multiplicity, so the two regular
    // branches meet on the same normal sheet and must not acquire a reversal
    // cap at u=1/2. Degree four is represented by an exact unit-weight
    // RationalBezier2 because the public polynomial primitives stop at cubic.
    let curve = RationalBezier2::try_new(
        vec![
            p(-1, 1),
            Point2::new(q(1, 2), s(-1)),
            p(0, 1),
            Point2::new(q(-1, 2), s(-1)),
            p(1, 1),
        ],
        vec![Real::one(); 5],
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![Curve2::try_from(curve).unwrap()]).unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let stroke_call = || {
            crate::support::under(&policy, || {
                CurveRegion2::stroke_path(
                    &path,
                    q(1, 4),
                    &OffsetCornerStyle2::Round,
                    OffsetCap::Round,
                )
            })
        };
        #[cfg(feature = "dispatch-trace")]
        let stroke = hyperreal::dispatch_trace::with_recording(stroke_call);
        #[cfg(not(feature = "dispatch-trace"))]
        let stroke = stroke_call();
        let stroke = stroke.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace()
                .dispatch
                .into_iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            #[cfg(not(feature = "dispatch-trace"))]
            let trace = ();
            panic!("an even-multiplicity stationary source must remain strokeable: policy={policy:?}, error={error:?}; {trace:?}")
        });
        assert_eq!(stroke.certainty, CurveCertainty::Certified);
        assert!(!stroke.value.is_empty());
        assert_eq!(
            location(&stroke.value, p(0, 0)),
            RegionPointLocation::Inside
        );
    }
}

/// Compose the semicubical cusp with t = u / (2 − u). Write v = 2t − 1.
/// The Cartesian point is (v², v³) and its derivative is (2v, 3v²)
/// times 4 / (2 − u)². Multiplying by the squared weight (2 − u)⁶
/// gives the polynomial homogeneous hodograph.
fn rational_cusp() -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![
            p(1, -1),
            Point2::new(q(-1, 3), s(1)),
            Point2::new(q(-1, 3), s(-1)),
            p(1, 1),
        ],
        vec![s(8), s(4), s(2), s(1)],
    )
    .unwrap()
}

/// The rational chart is regular at the polynomial chart's cusp
/// parameter 1/2. Both derivatives vanish at u = 2/3.
#[test]
fn rational_cusp_keeps_the_image_and_moves_the_stationary_parameter() {
    let curve = rational_cusp();
    let regular = q(1, 2);
    assert_eq!(
        curve.point_at(&regular).unwrap(),
        Point2::new(q(1, 9), q(-1, 27))
    );
    let derivative = curve.derivative_at(&regular).unwrap();
    assert_eq!(derivative.dx(), &q(-32, 27));
    assert_eq!(derivative.dy(), &q(16, 27));

    let cusp = q(2, 3);
    assert_eq!(curve.point_at(&cusp).unwrap(), p(0, 0));
    let derivative = curve.derivative_at(&cusp).unwrap();
    assert_eq!(derivative.dx(), &s(0));
    assert_eq!(derivative.dy(), &s(0));
}

#[test]
#[ignore = "long exact rational-cusp end-to-end regression; run explicitly in release mode"]
/// Both policies must certify a stroke containing the image of
/// the rational cusp in its interior after regularization.
fn exact_path_stroke_splits_a_nonuniform_rational_source_cusp() {
    let curve = rational_cusp();
    let path = CurvePath2::try_new(vec![Curve2::try_from(curve).unwrap()]).unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let stroke_call = || {
            crate::support::under(&policy, || {
                CurveRegion2::stroke_path(
                    &path,
                    q(1, 4),
                    &OffsetCornerStyle2::Round,
                    OffsetCap::Round,
                )
            })
        };
        #[cfg(feature = "dispatch-trace")]
        let stroke = hyperreal::dispatch_trace::with_recording(stroke_call);
        #[cfg(not(feature = "dispatch-trace"))]
        let stroke = stroke_call();
        let stroke = stroke.unwrap_or_else(|error| {
            #[cfg(feature = "dispatch-trace")]
            let trace = hyperreal::dispatch_trace::take_trace()
                .dispatch
                .into_iter()
                .filter(|entry| entry.layer == "hypercurve")
                .collect::<Vec<_>>();
            #[cfg(not(feature = "dispatch-trace"))]
            let trace = ();
            panic!("a nonuniform rational source cusp must remain strokeable: policy={policy:?}, error={error:?}; {trace:?}")
        });
        assert_eq!(stroke.certainty, CurveCertainty::Certified);
        assert!(!stroke.value.is_empty());
        assert_eq!(
            location(&stroke.value, p(0, 0)),
            RegionPointLocation::Inside
        );
    }
}

/// Verify policy agreement and retained analytic boundary pieces after decomposition of a rational spline path.
#[test]
fn rational_nurbs_path_stroke_retains_exact_parallels_under_both_policies() {
    let curve = Curve2::try_nurbs(
        2,
        vec![p(0, 0), p(2, 3), p(4, 0)],
        vec![s(1), s(2), s(1)],
        vec![s(0), s(0), s(0), s(1), s(1), s(1)],
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![curve]).unwrap();
    let run = |policy| {
        crate::support::under(policy, || {
            CurveRegion2::stroke_path(&path, q(1, 10), &OffsetCornerStyle2::Round, OffsetCap::Butt)
        })
        .unwrap()
    };

    let strict = run(&PredicatePolicy::STRICT);
    let approximate = run(&PredicatePolicy::APPROXIMATE_512);
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert_eq!(strict.value, approximate.value);
    assert!(strict.value.boundary_loops().iter().any(|loop_| {
        loop_
            .curves()
            .unwrap()
            .iter()
            .any(|fragment| fragment.family() == CurveFamily2::AnalyticParallel)
    }));
}

/// Exercise unresolved endpoint connectivity and check the inherited terminal receipt when querying the completed stroke.
#[test]
fn path_stroke_obeys_the_approximate_512_connectivity_terminal() {
    let (left_form, right_form) = support::terminally_equal_pair(Real::pi() + Real::e());
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(p(0, 0), Point2::new(left_form, Real::zero())).unwrap())
            .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                Point2::new(right_form, Real::zero()),
                Point2::new(s(8), s(0)),
            )
            .unwrap(),
        )
        .unwrap(),
    ];
    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurvePath2::try_new(
            curves.clone()
        )),
        Err(ExactCurveError::Blocked(_))
    ));
    let path = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        CurvePath2::try_new(curves)
    })
    .unwrap()
    .into_value();
    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurveRegion2::stroke_path(
            &path,
            q(1, 2),
            &OffsetCornerStyle2::Round,
            OffsetCap::Butt
        )),
        Err(ExactCurveError::Blocked(_))
    ));
    let stroke = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        CurveRegion2::stroke_path(&path, q(1, 2), &OffsetCornerStyle2::Round, OffsetCap::Butt)
    })
    .unwrap();
    assert_eq!(stroke.certainty, CurveCertainty::Approximate512Consumed);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let location =
            crate::support::under(&policy, || stroke.value.classify_point(&p(1, 0).into()));
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(location, Err(ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
            );
        } else {
            let location =
                location.expect("authorized stroke readback must retain its connectivity receipt");
            assert_eq!(location.certainty, CurveCertainty::Approximate512Consumed);
            assert_eq!(location.into_value(), RegionPointLocation::Inside);
        }
    }
}

/// Exercise unresolved cyclic closure and require the approximation receipt when the terminal permits construction.
#[test]
fn path_stroke_obeys_the_approximate_512_closure_terminal() {
    let (left_form, right_form) = support::terminally_equal_pair(Real::pi() + Real::e());
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(
            LineSeg2::try_new(
                Point2::new(left_form, Real::zero()),
                Point2::new(s(8), s(0)),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                Point2::new(s(8), s(0)),
                Point2::new(right_form, Real::zero()),
            )
            .unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurveRegion2::stroke_path(
            &path,
            q(1, 2),
            &OffsetCornerStyle2::Round,
            OffsetCap::Butt
        )),
        Err(ExactCurveError::Blocked(_))
    ));
    let stroke = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        CurveRegion2::stroke_path(&path, q(1, 2), &OffsetCornerStyle2::Round, OffsetCap::Butt)
    })
    .unwrap();
    assert_eq!(stroke.certainty, CurveCertainty::Approximate512Consumed);
    assert!(!stroke.value.is_empty());
}
