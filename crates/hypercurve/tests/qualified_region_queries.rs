//! Inherited normalization certainty in region queries, native caches and similarity results.

use hypercurve::{
    Curve2, CurveCertainty, CurvePath2, CurveRegion2, FillRule, Point2, PredicatePolicy,
    QuadraticBezier2, Real, RegionPointLocation,
};

/// Construct a Cartesian control or query point from exact integers.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Build a quadratic cap from (0,0) to (2,0) with control (1,h). Prove h > 0
/// after approximate admission collapses the cap so construction runs without the sign proof.
fn positive_height_qualified_empty_region() -> (Real, CurveRegion2) {
    let height = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
        + Real::from(2).powi_i64(-1024).unwrap();
    let path = CurvePath2::try_new(vec![
        QuadraticBezier2::new(
            point(0, 0),
            Point2::new(Real::one(), height.clone()),
            point(2, 0),
        )
        .try_into()
        .unwrap(),
        Curve2::try_line(point(2, 0).into(), point(0, 0).into()).unwrap(),
    ])
    .unwrap();
    let constructed = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[hypercurve::CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
        .unwrap()
    });
    assert_eq!(
        constructed.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    let region = constructed.into_unverified();
    assert!(region.is_empty());
    // The source cap has positive area 2*height/3. Prove the independent
    // sign after construction so this check does not warm its decision path.
    assert_eq!(
        height.certified_sign_until(-2048).sign(),
        Some(hypercurve::RealSign::Positive)
    );
    (height, region)
}

/// Run a fixture operation with both instrumented work limits at zero and retain its own policy receipt.
fn without_refinement_or_promotion<T>(
    policy: PredicatePolicy,
    query: impl FnOnce() -> T,
) -> hypercurve::Provisional<T> {
    let attempt = hypercurve::evaluate_with_budget(policy, hypercurve::WorkBudget::ZERO, query);
    assert_eq!(
        (attempt.usage.refinements, attempt.usage.promotions),
        (0, 0)
    );
    attempt.result.unwrap()
}

/// Require a typed predicate blocker under strict policy and a consumed-approximation receipt with a value under the authorized policy.
fn check_qualified_region_query<T: std::fmt::Debug>(
    result: hypercurve::Provisional<hypercurve::ExactCurveResult<T>>,
    policy: PredicatePolicy,
) -> Option<T> {
    if policy == PredicatePolicy::STRICT {
        assert_eq!(result.certainty(), CurveCertainty::Certified);
        assert!(
            matches!(result.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
            "strict query lost inherited topology: {:?}",
            result.as_unverified()
        );
        None
    } else {
        assert_eq!(
            result.certainty(),
            CurveCertainty::Approximate512Consumed,
            "{:?}",
            result.as_unverified()
        );
        Some(result.into_unverified().unwrap())
    }
}

/// Query the source-interior point (1,h/4) and an exterior point through scalar and batch membership of the retained empty boundary.
#[test]
fn qualified_empty_membership_queries_retain_topology_receipts() {
    let (height, region) = positive_height_qualified_empty_region();
    let points = [
        Point2::new(Real::one(), (height / Real::from(4)).unwrap()).into(),
        point(3, 1).into(),
    ];
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let one = without_refinement_or_promotion(policy, || region.classify_point(&points[0]));
        if let Some(value) = check_qualified_region_query(one, policy) {
            assert_eq!(value, RegionPointLocation::Outside);
        }
        let batch = without_refinement_or_promotion(policy, || region.classify_points(&points));
        if let Some(values) = check_qualified_region_query(batch, policy) {
            assert_eq!(values, vec![RegionPointLocation::Outside; 2]);
        }
    }
}

/// Require both signed and filled zero area of the collapsed carrier to retain the source qualification.
#[test]
fn qualified_empty_area_queries_retain_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for result in [
            without_refinement_or_promotion(policy, || region.signed_area()),
            without_refinement_or_promotion(policy, || region.filled_area()),
        ] {
            if let Some(area) = check_qualified_region_query(result, policy) {
                assert_eq!(area, Some(Real::zero()));
            }
        }
    }
}

/// Read roles, material/hole counts and profiles across strict, approximate and renewed strict requests.
#[test]
fn qualified_empty_role_queries_retain_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for result in [
            without_refinement_or_promotion(policy, || {
                region.loop_roles().map(|roles| roles.len())
            }),
            without_refinement_or_promotion(policy, || {
                region
                    .loop_role_counts()
                    .map(|(material, holes)| material + holes)
            }),
            without_refinement_or_promotion(policy, || {
                region.boundary_profiles().map(|profiles| profiles.len())
            }),
        ] {
            if let Some(count) = check_qualified_region_query(result, policy) {
                assert_eq!(count, 0);
            }
        }
    }
}

/// Even an empty path list or a structurally closed square can omit the
/// positive-area cap removed by an authorized normalization.
#[test]
fn finite_boundary_projection_replays_removed_material() {
    let (_, empty) = positive_height_qualified_empty_region();
    let square = exact_square_region();
    let union =
        hypercurve::provisional(|| empty.boolean_region(&square, hypercurve::BooleanOp::Union))
            .into_unverified()
            .unwrap();
    let options = hypercurve::FiniteProjectionOptions::try_new(0.001).unwrap();
    for (region, expected) in [(&empty, 0), (&union, 1)] {
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            for result in [
                hypercurve::evaluate_under(policy, || {
                    region.project_to_finite_curve_paths().map(|p| p.len())
                }),
                hypercurve::evaluate_under(policy, || {
                    region.project_to_finite_profiles(&options).map(|p| p.len())
                }),
                hypercurve::evaluate_under(policy, || {
                    region
                        .project_to_finite_profiles_exact(&options)
                        .map(|p| p.len())
                }),
            ] {
                if let Some(count) = check_qualified_region_query(result, policy) {
                    assert_eq!(count, expected);
                }
            }
        }
    }
}

/// The surviving square has exact joints. Reading its profile outside the
/// Boolean operation still depends on the decision that removed the cap.
#[test]
fn detached_profile_replays_qualified_ownership() {
    let (_, empty) = positive_height_qualified_empty_region();
    let square = exact_square_region();
    let union =
        hypercurve::provisional(|| empty.boolean_region(&square, hypercurve::BooleanOp::Union))
            .into_unverified()
            .unwrap();
    let profiles = hypercurve::provisional(|| union.boundary_profiles())
        .into_unverified()
        .unwrap();
    assert_eq!(profiles, square.boundary_profiles().unwrap());
    assert_eq!(profiles.len(), 1);
    let options = hypercurve::FiniteProjectionOptions::try_new(0.001).unwrap();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for view in [
            hypercurve::evaluate_under(policy, || {
                profiles[0].linear_contours().map(|view| view.unwrap())
            }),
            hypercurve::evaluate_under(policy, || profiles[0].sample_to_linear_contours(&options)),
        ] {
            if let Some((material, holes)) = check_qualified_region_query(view, policy) {
                assert_eq!(material.len(), 4);
                assert!(holes.is_empty());
            }
        }
    }
}

/// Warm the empty native contour view under authorized approximation and require strict readback to block again.
#[test]
fn qualified_empty_native_view_retain_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = without_refinement_or_promotion(policy, || {
            region
                .native_contours_fast_path()
                .map(|view| view.map(|view| view.is_empty()))
        });
        if let Some(view) = check_qualified_region_query(result, policy) {
            assert_eq!(view, Some(true));
        }
    }
}

/// Require inherited certainty even when the component list is empty.
#[test]
fn qualified_empty_material_components_retain_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = without_refinement_or_promotion(policy, || region.material_components());
        if let Some(components) = check_qualified_region_query(result, policy) {
            assert!(components.is_empty());
        }
    }
}

/// Read the empty side list and contour counts without certifying the collapsed source.
#[test]
fn qualified_empty_side_and_fact_queries_retain_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let side = without_refinement_or_promotion(policy, || {
            region.filled_side_is_left().map(|sides| sides.len())
        });
        if let Some(count) = check_qualified_region_query(side, policy) {
            assert_eq!(count, 0);
        }
        let facts = without_refinement_or_promotion(policy, || region.structural_facts());
        if let Some(facts) = check_qualified_region_query(facts, policy) {
            assert_eq!(
                (facts.material_contour_count, facts.hole_contour_count),
                (0, 0)
            );
        }
    }
}

/// Require authorized consumption to return absent bounds while strict requests retain the predicate blocker.
#[test]
fn qualified_empty_bounds_keep_topology_receipts() {
    let (_, region) = positive_height_qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = without_refinement_or_promotion(policy, || region.bounds());
        if let Some(bounds) = check_qualified_region_query(result, policy) {
            assert_eq!(bounds, None);
        }
    }
}

/// Translate the collapsed cap by (3,−2) and check strict regularization on the returned empty region.
#[test]
fn qualified_empty_similarity_keeps_native_lowering_receipt() {
    let (_, region) = positive_height_qualified_empty_region();
    let transform = hypercurve::Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::from(3),
        Real::from(-2),
    )
    .unwrap();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = hypercurve::evaluate_under(policy, || region.transform_similarity(&transform));
        if let Some(result) = check_qualified_region_query(result, policy) {
            assert!(result.is_empty());
            assert!(
                matches!(result.regularized_region(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
            );
        }
    }
}

/// Build the disjoint comparison square `[4,6]²` from four directed lines under nonzero fill.
fn exact_square_region() -> CurveRegion2 {
    let points = [point(4, 4), point(6, 4), point(6, 6), point(4, 6)];
    let boundary = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_line(points[i].clone().into(), points[(i + 1) % 4].clone().into())
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    CurveRegion2::try_from_boundary_paths(&[boundary], FillRule::NonZero).unwrap()
}

/// Check the canonical empty set and the square against independent membership, area, topology and translated center membership.
#[test]
fn exact_region_queries_remain_certified_across_policy_changes() {
    let square = without_refinement_or_promotion(PredicatePolicy::STRICT, exact_square_region);
    assert_eq!(square.certainty(), CurveCertainty::Certified);
    for (region, empty) in [
        (CurveRegion2::default(), true),
        (square.into_unverified(), false),
    ] {
        assert_eq!(
            region.is_empty(),
            empty,
            "unexpected emptiness for exact control"
        );
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let result = without_refinement_or_promotion(policy, || {
                let count = usize::from(!empty);
                let area = if empty { Real::zero() } else { Real::from(4) };
                let inside = if empty {
                    RegionPointLocation::Outside
                } else {
                    RegionPointLocation::Inside
                };
                let points = [point(5, 5).into(), point(9, 9).into()];
                assert_eq!(region.classify_point(&points[0]).unwrap(), inside);
                assert_eq!(
                    region.classify_points(&points).unwrap(),
                    vec![inside, RegionPointLocation::Outside]
                );
                assert_eq!(region.signed_area().unwrap(), Some(area.clone()));
                assert_eq!(region.filled_area().unwrap(), Some(area));
                assert_eq!(region.loop_roles().unwrap().len(), count);
                assert_eq!(region.loop_role_counts().unwrap(), (count, 0));
                assert_eq!(region.boundary_profiles().unwrap().len(), count);
                assert_eq!(region.filled_side_is_left().unwrap(), vec![true; count]);
                let facts = region.structural_facts().unwrap();
                assert_eq!(
                    (facts.material_contour_count, facts.hole_contour_count),
                    (count, 0)
                );
                assert_eq!(
                    region.native_contours_fast_path().unwrap().unwrap().len(),
                    count
                );
                assert_eq!(
                    region.bounds().unwrap(),
                    if empty {
                        None
                    } else {
                        Some(hypercurve::Aabb2::new_unchecked(point(4, 4), point(6, 6)))
                    }
                );
                let components = region.material_components().unwrap();
                assert_eq!(components.len(), count);
                for component in components {
                    assert_eq!(component.filled_area().unwrap(), Some(Real::from(4)));
                }
                let transform = hypercurve::Similarity2::try_from_real_affine(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::from(3),
                    Real::from(-2),
                )
                .unwrap();
                let transformed = region.transform_similarity(&transform).unwrap();
                assert_eq!(transformed.is_empty(), empty);
                assert_eq!(
                    transformed.classify_point(&point(8, 3).into()).unwrap(),
                    inside
                );
                assert!(transformed.regularized_region().is_ok());
            });
            assert_eq!(result.certainty(), CurveCertainty::Certified);
        }
    }
}

/// Union the collapsed cap with a disjoint square, then query the retained component and its qualification through repeated policy changes.
#[test]
fn qualified_nonempty_queries_and_components_retain_topology_receipts() {
    let (height, collapsed) = positive_height_qualified_empty_region();
    let square = exact_square_region();
    let result = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        collapsed
            .boolean_region(&square, hypercurve::BooleanOp::Union)
            .unwrap()
    });
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    let region = result.into_unverified();
    assert!(!region.is_empty());
    // The intended union also contains the disjoint positive-height cap;
    // its source area is 4 + 2*height/3, strictly greater than the retained 4.
    let cap_point = Point2::new(Real::one(), (height / Real::from(4)).unwrap());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for (p, expected) in [
            (point(5, 5), RegionPointLocation::Inside),
            (cap_point.clone(), RegionPointLocation::Outside),
        ] {
            if let Some(location) = check_qualified_region_query(
                hypercurve::evaluate_under(policy, || region.classify_point(&p.into())),
                policy,
            ) {
                assert_eq!(location, expected);
            }
        }
        for result in [
            hypercurve::evaluate_under(policy, || region.signed_area()),
            hypercurve::evaluate_under(policy, || region.filled_area()),
        ] {
            if let Some(area) = check_qualified_region_query(result, policy) {
                assert_eq!(area, Some(Real::from(4)));
            }
        }
        for result in [
            hypercurve::evaluate_under(policy, || region.loop_roles().map(|r| r.len())),
            hypercurve::evaluate_under(policy, || region.boundary_profiles().map(|r| r.len())),
            hypercurve::evaluate_under(policy, || region.filled_side_is_left().map(|r| r.len())),
        ] {
            if let Some(count) = check_qualified_region_query(result, policy) {
                assert_eq!(count, 1);
            }
        }
        if let Some(facts) = check_qualified_region_query(
            hypercurve::evaluate_under(policy, || region.structural_facts()),
            policy,
        ) {
            assert_eq!(
                (facts.material_contour_count, facts.hole_contour_count),
                (1, 0)
            );
        }
        if let Some(count) = check_qualified_region_query(
            hypercurve::evaluate_under(policy, || {
                region.native_contours_fast_path().map(|r| r.unwrap().len())
            }),
            policy,
        ) {
            assert_eq!(count, 1);
        }
        if let Some(bounds) = check_qualified_region_query(
            hypercurve::evaluate_under(policy, || region.bounds()),
            policy,
        ) {
            assert_eq!(
                bounds,
                Some(hypercurve::Aabb2::new_unchecked(point(4, 4), point(6, 6)))
            );
        }
        if let Some(components) = check_qualified_region_query(
            hypercurve::evaluate_under(policy, || region.material_components()),
            policy,
        ) {
            assert_eq!(components.len(), 1);
            for component in components {
                assert!(
                    matches!(component.regularized_region(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
                );
                let area = hypercurve::evaluate_under(policy, || component.filled_area());
                assert_eq!(
                    check_qualified_region_query(area, policy),
                    Some(Some(Real::from(4)))
                );
            }
        }
        // Consuming the qualified union does not alter the exact operand.
        assert_eq!(square.filled_area().unwrap(), Some(Real::from(4)));
    }
}

/// Translate the qualified nonempty union, drop its source and query the translated square
/// and missing cap under strict, approximate and renewed strict policies.
#[test]
fn qualified_nonempty_similarity_output_retains_source_topology_receipt() {
    let (height, collapsed) = positive_height_qualified_empty_region();
    let built = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        collapsed
            .boolean_region(&exact_square_region(), hypercurve::BooleanOp::Union)
            .unwrap()
    });
    assert_eq!(built.certainty(), CurveCertainty::Approximate512Consumed);
    let source = built.into_unverified();
    drop(collapsed);
    let translation = hypercurve::Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        3.into(),
        (-2).into(),
    )
    .unwrap();
    let moved = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        source.transform_similarity(&translation).unwrap()
    });
    assert_eq!(moved.certainty(), CurveCertainty::Approximate512Consumed);
    let moved = moved.into_unverified();
    drop(source);
    assert!(
        matches!(moved.regularized_region(), Err(hypercurve::ExactCurveError::Blocked(reason))
        if reason.reason() == hypercurve::UncertaintyReason::Predicate)
    );
    let cap_interior = Point2::new(4.into(), (height / Real::from(4)).unwrap() - Real::from(2));
    let points = [point(8, 3).into(), cap_interior.into()];
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let locations = hypercurve::evaluate_under(policy, || moved.classify_points(&points));
        if let Some(values) = check_qualified_region_query(locations, policy) {
            assert_eq!(
                values,
                [RegionPointLocation::Inside, RegionPointLocation::Outside]
            );
        }
    }
}

/// The two quadratic spans stay within the control strip −1 ≤ y ≤ 1.
/// A radius-three disk cannot fit, so the early round erosion returns empty.
/// The strip only bounds retained material. It cannot validate a discarded
/// positive-height cap from an earlier approximate union.
#[test]
fn round_erosion_strip_proof_retains_normalization_receipts() {
    use hypercurve::{BooleanOp, CurveOperation2, OffsetCornerStyle2, evaluate_under};
    let path = CurvePath2::try_new(vec![
        QuadraticBezier2::new(point(4, 0), point(6, -1), point(8, 0))
            .try_into()
            .unwrap(),
        QuadraticBezier2::new(point(8, 0), point(6, 1), point(4, 0))
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let lens = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[hypercurve::CurveRegionLoopRole::Material],
        &[FillRule::EvenOdd],
    )
    .unwrap();
    let (_, collapsed) = positive_height_qualified_empty_region();
    let approximate = PredicatePolicy::APPROXIMATE_512;
    let qualified = evaluate_under(approximate, || {
        lens.boolean_region(&collapsed, BooleanOp::Union).unwrap()
    });
    assert_eq!(
        qualified.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    let qualified = qualified.into_unverified();
    assert!(!qualified.is_empty());
    let erode = |region: &CurveRegion2| region.offset(Real::from(-3), &OffsetCornerStyle2::Round);
    for policy in [
        PredicatePolicy::STRICT,
        approximate,
        PredicatePolicy::STRICT,
    ] {
        let attempt = without_refinement_or_promotion(policy, || erode(&qualified));
        if let Err(error) = attempt.as_unverified() {
            assert_eq!(error.operation(), CurveOperation2::Offset);
        }
        if let Some(empty) = check_qualified_region_query(attempt, policy) {
            assert!(empty.is_empty());
            for replay in [
                PredicatePolicy::STRICT,
                approximate,
                PredicatePolicy::STRICT,
            ] {
                if let Some(rebuilt) = check_qualified_region_query(
                    without_refinement_or_promotion(replay, || empty.regularized_region()),
                    replay,
                ) {
                    assert!(rebuilt.is_empty());
                }
            }
        }
        // A qualified result must never taint the shared exact empty region.
        let exact = without_refinement_or_promotion(policy, || erode(&lens))
            .certified()
            .unwrap()
            .unwrap();
        assert!(exact.is_empty());
        assert!(exact.regularized_region().unwrap().is_empty());
    }
}
