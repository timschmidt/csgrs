//! Policy replay failures remain distinct from malformed boundaries.

#[macro_use]
#[path = "../src/test_macros.rs"]
/// Exact rational fixtures for the seam and interior witness.
mod test_macros;

use hypercurve::{
    BooleanOp, CurveCertainty, CurvePath2, CurvePoint2, CurveRegion2, ExactCurveError, FillRule,
    LineSeg2, Point2, PredicatePolicy, Real, RegionPointLocation, evaluate_under,
};

/// Build the four unit-square edges with the supplied final x coordinate at the seam.
fn square_path(final_x: Real) -> CurvePath2 {
    let points = [
        Point2::from_values(0, 0),
        Point2::from_values(1, 0),
        Point2::from_values(1, 1),
        Point2::from_values(0, 1),
        Point2::new(final_x, Real::zero()),
    ];
    CurvePath2::try_new(
        points
            .windows(2)
            .map(|pair| {
                LineSeg2::try_new(pair[0].clone(), pair[1].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

/// Admit a square whose closing coordinate is an exact trigonometric zero undecidable by strict replay.
fn qualified_square(reversed: bool) -> CurveRegion2 {
    // The addition formula proves z = 0 independently of the predicate kernel.
    // Its current strict evaluation cannot establish that identity.
    let z = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let path = square_path(z);
    let path = if reversed {
        path.reversed().unwrap()
    } else {
        path
    };
    assert!(matches!(
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), FillRule::NonZero),
        Err(ExactCurveError::Blocked(_))
    ));
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero)
    });
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(outcome.clone().certified().is_none());
    outcome.into_unverified().unwrap()
}

#[test]
/// Check classification, intersection and affine replay before and after an authorized query.
fn stricter_replay_of_a_qualified_loop_is_blocked_not_invalid() {
    let half = r!(1 / 2);
    let inside: CurvePoint2 = Point2::new(half.clone(), half).into();
    let square =
        CurveRegion2::try_from_boundary_paths(&[square_path(Real::zero())], FillRule::NonZero)
            .unwrap();
    for reversed in [false, true] {
        let region = qualified_square(reversed);
        for _ in 0..2 {
            for error in [
                region.classify_point(&inside).unwrap_err(),
                region
                    .boolean_region(&square, BooleanOp::Intersection)
                    .unwrap_err(),
                region
                    .transform_affine(
                        &Real::one(),
                        &Real::zero(),
                        &Real::zero(),
                        &Real::one(),
                        &3.into(),
                        &4.into(),
                    )
                    .unwrap_err(),
            ] {
                assert!(
                    matches!(error, ExactCurveError::Blocked(_)),
                    "a valid qualified source must remain retryable: {error:?}"
                );
            }
            let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                region.classify_point(&inside)
            });
            assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(
                outcome.into_unverified().unwrap(),
                RegionPointLocation::Inside
            );
        }
    }
}

#[test]
/// Distinguish a positive rational gap from a structurally closed square under either policy.
fn replay_does_not_relabel_an_open_loop_or_weaken_a_strict_square() {
    let gap = r!(1 / 100);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let invalid = evaluate_under(policy, || {
            CurveRegion2::try_from_boundary_paths(&[square_path(gap.clone())], FillRule::NonZero)
        });
        assert!(matches!(
            invalid.into_unverified(),
            Err(ExactCurveError::Invalid { .. })
        ));
        let valid = evaluate_under(policy, || {
            CurveRegion2::try_from_boundary_paths(&[square_path(Real::zero())], FillRule::NonZero)
        });
        assert!(valid.certified().unwrap().is_ok());
    }
}

#[test]
/// Transport the interior witness and its closure qualification through four affine maps and self-intersections.
fn qualified_affine_continuation_keeps_its_closure_receipt() {
    let half = r!(1 / 2);
    for reversed in [false, true] {
        let mut region = qualified_square(reversed);
        let mut witness = Point2::new(half.clone(), half.clone());
        // Translation, reflection and nonsingular anisotropic scaling share
        // the same closure certificate; source carriers drop at every step.
        for (sx, sy, tx, ty) in [(1, 1, 3, 4), (-1, 1, 0, 0), (2, 3, 0, 0), (1, 1, -6, -12)] {
            let operation = || {
                region.transform_affine(
                    &sx.into(),
                    &Real::zero(),
                    &Real::zero(),
                    &sy.into(),
                    &tx.into(),
                    &ty.into(),
                )
            };
            assert!(matches!(operation(), Err(ExactCurveError::Blocked(_))));
            let transformed = evaluate_under(PredicatePolicy::APPROXIMATE_512, operation);
            assert_eq!(
                transformed.certainty(),
                CurveCertainty::Approximate512Consumed
            );
            assert!(transformed.clone().certified().is_none());
            region = transformed.into_unverified().unwrap();
            witness = Point2::new(
                Real::from(sx) * witness.x() + Real::from(tx),
                Real::from(sy) * witness.y() + Real::from(ty),
            );
            let inside: CurvePoint2 = witness.clone().into();
            assert!(matches!(
                region.classify_point(&inside),
                Err(ExactCurveError::Blocked(_))
            ));
            let classified = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                region.classify_point(&inside)
            });
            assert_eq!(
                classified.certainty(),
                CurveCertainty::Approximate512Consumed
            );
            assert_eq!(
                classified.into_unverified().unwrap(),
                RegionPointLocation::Inside
            );
            let intersection = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                region.boolean_region(&region, BooleanOp::Intersection)
            });
            assert_eq!(
                intersection.certainty(),
                CurveCertainty::Approximate512Consumed
            );
            region = intersection.into_unverified().unwrap();
            assert!(matches!(
                region.classify_point(&inside),
                Err(ExactCurveError::Blocked(_))
            ));
        }
    }
}

#[test]
/// Check the transformed exact area and hole count under either consuming policy.
fn strict_affine_sources_keep_certified_native_views_under_both_policies() {
    let square =
        CurveRegion2::try_from_boundary_paths(&[square_path(Real::zero())], FillRule::NonZero)
            .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let transformed = evaluate_under(policy, || {
            square.transform_affine(
                &2.into(),
                &Real::zero(),
                &Real::zero(),
                &3.into(),
                &4.into(),
                &5.into(),
            )
        })
        .certified()
        .unwrap()
        .unwrap();
        let view = evaluate_under(policy, || transformed.native_contours_fast_path())
            .certified()
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(view.material_contours().len(), 1);
        assert!(view.hole_contours().is_empty());
        assert_eq!(
            view.material_contours()[0].signed_area().unwrap(),
            Some(6.into())
        );
    }
}

/// Preserve the source seam when lowering the square to four exact lines.
/// Taking the view out of the construction scope still requires its junction proof.
#[test]
fn linear_profile_replays_the_qualified_seam() {
    for reversed in [false, true] {
        let region = qualified_square(reversed);
        let view = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            let profiles = region.boundary_profiles().unwrap();
            assert_eq!(profiles.len(), 1);
            profiles[0].linear_contours().unwrap().unwrap()
        });
        assert_eq!(view.certainty(), CurveCertainty::Approximate512Consumed);
        let (contour, holes) = view.into_unverified();
        assert!(holes.is_empty());
        assert_eq!(contour.len(), 4);
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            #[cfg(feature = "triangulation")]
            {
                let mesh = hypercurve::triangulate_linear_contours(
                    &hypertri::TriangulationContext::new(policy),
                    &contour,
                    &holes,
                );
                if policy == PredicatePolicy::STRICT {
                    assert!(matches!(
                        mesh,
                        Err(hypertri::Error::PredicateUndecided {
                            predicate: "contour junction",
                            refinement: None,
                        })
                    ));
                } else {
                    let mesh = mesh.unwrap();
                    assert_eq!(
                        mesh.certainty,
                        hypertri::TriangulationCertainty::Approximate512Consumed
                    );
                    assert_eq!(mesh.value.len(), 2);
                }
            }
            let area = evaluate_under(policy, || contour.signed_area());
            if policy == PredicatePolicy::STRICT {
                assert!(matches!(
                    area.into_unverified(),
                    Err(hypercurve::CurveError::AmbiguousCurveStringConnection)
                ));
            } else {
                assert_eq!(area.certainty(), CurveCertainty::Approximate512Consumed);
                let signed = area.into_unverified().unwrap().unwrap();
                assert_eq!(
                    hypersolve::compare_real_predicate(&signed, &Real::one(), policy).value(),
                    Some(std::cmp::Ordering::Equal)
                );
            }
        }
    }
}

#[cfg(feature = "triangulation")]
/// A triangle of segment starts cannot close a native contour whose last edge ends elsewhere.
#[test]
fn triangulation_rejects_disconnected_exact_contours() {
    use hypercurve::{Contour2, CurveString2, Segment2};
    let p = Point2::from_values;
    let segments = [(p(0, 0), p(2, 0)), (p(2, 0), p(0, 2)), (p(0, 2), p(0, 1))]
        .map(|(a, b)| Segment2::Line(LineSeg2::try_new(a, b).unwrap()))
        .to_vec();
    let invalid = Contour2::new_unchecked(CurveString2::new_unchecked(segments), FillRule::NonZero);
    let triangle = Contour2::try_new(
        [
            (p(-4, -4), p(8, -4)),
            (p(8, -4), p(-4, 8)),
            (p(-4, 8), p(-4, -4)),
        ]
        .map(|(a, b)| Segment2::Line(LineSeg2::try_new(a, b).unwrap()))
        .to_vec(),
    )
    .unwrap();
    let mut edges = triangle.segments().to_vec();
    let start = edges[0].start().clone();
    edges.insert(
        0,
        Segment2::Line(LineSeg2::new_unchecked(start.clone(), start)),
    );
    let degenerate = Contour2::new_unchecked(CurveString2::new_unchecked(edges), FillRule::NonZero);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = hypertri::TriangulationContext::new(policy);
        for ring in [&invalid, &degenerate] {
            for result in [
                hypercurve::triangulate_linear_contours(&context, ring, &[]),
                hypercurve::triangulate_linear_contours(
                    &context,
                    &triangle,
                    std::slice::from_ref(ring),
                ),
            ] {
                assert!(matches!(result, Err(hypertri::Error::InvalidInput { .. })));
            }
        }
        let result = hypercurve::triangulate_linear_contours(&context, &triangle, &[]).unwrap();
        assert_eq!(result.value.len(), 1);
        assert_eq!(
            result.certainty,
            hypertri::TriangulationCertainty::Certified
        );
    }
}
