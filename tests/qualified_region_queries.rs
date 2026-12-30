//! Query wrappers must retain topology qualification even for empty or otherwise exact-looking regions.
//! A positive quadratic cap collapsed by approximate admission supplies an independent nonempty source;
//! strict queries must not certify its qualified replacement or a union inheriting that qualification.

#![cfg(feature = "curve")]

use hypercurve::{
    Curve2, CurveCertainty, CurvePath2, CurveRegion2, FillRule, Point2, PredicatePolicy,
    QuadraticBezier2, Real,
};

/// Creates an exact integer planar point for the native path fixtures.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Builds a quadratic cap with height control `2^-1024` plus an unresolved sine-addition zero.
/// Approximate admission must report qualification and return an empty region. Only afterward,
/// certifies the height positive with precision limit -2048, avoiding an extra preconstruction proof.
/// The original cap has area `2*height/3`; the returned region retains its inherited qualification.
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

/// Builds the exact line-bounded square `[4,6]^2` with nonzero fill as a certified control.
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

#[test]
/// Queries `(1,height/4)`, strictly inside the original cap, through three policy passes.
/// Requires strict undecided errors (including the predicate blocker) and qualified approximate
/// outside results; the ordinary strict wrapper must also retain the undecided category.
fn csgrs_empty_membership_preserves_inherited_topology_receipt() {
    let (height, region) = positive_height_qualified_empty_region();
    let y = (height / Real::from(4)).unwrap();
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
        csgrs::GeometryContext::STRICT,
    ] {
        let result = csgrs::curve::classify_xy(&region, Real::one(), y.clone(), context);
        if context == csgrs::GeometryContext::STRICT {
            let error = result.expect_err("the original cap contains this point; qualified emptiness cannot certify Outside");
            assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::Undecided);
            assert!(
                matches!(error, csgrs::errors::ValidationError::ExactCurve(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason()==hypercurve::UncertaintyReason::Predicate)
            );
        } else {
            let outcome = result.unwrap();
            assert_eq!(outcome.value, csgrs::curve::RegionPointLocation::Outside);
            assert_eq!(
                outcome.certainty,
                csgrs::GeometryCertainty::Approximate512Consumed
            );
        }
    }
    let error =
        csgrs::curve::classify_xy(&region, Real::one(), y, csgrs::GeometryContext::STRICT)
            .unwrap_err();
    assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::Undecided);
}

#[test]
/// Requires qualified absent bounds under approximate policy and undecided errors under strict policy.
/// Repeats strict/approximate/strict against the same collapsed region to check receipt reuse.
fn csgrs_empty_bounds_preserve_inherited_topology_receipt() {
    let (_, region) = positive_height_qualified_empty_region();
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
        csgrs::GeometryContext::STRICT,
    ] {
        let result = csgrs::curve::bounding_box(&region, context);
        if context == csgrs::GeometryContext::STRICT {
            assert_eq!(
                result.unwrap_err().kind(),
                csgrs::errors::ValidationErrorKind::Undecided
            );
        } else {
            let outcome = result.unwrap();
            assert!(outcome.value.is_none());
            assert_eq!(
                outcome.certainty,
                csgrs::GeometryCertainty::Approximate512Consumed
            );
        }
    }
}

#[test]
/// Checks certified empty/square controls, then unions the qualified empty cap with the square.
/// The union's approximate membership/bounds retain qualification and exact square extrema;
/// strict queries remain undecided while the independent original square stays queryable.
fn csgrs_region_query_controls_preserve_exact_and_inherited_certainty() {
    let square = exact_square_region();
    for (region, expected, expected_bounds) in [
        (
            CurveRegion2::empty(),
            csgrs::curve::RegionPointLocation::Outside,
            None,
        ),
        (
            square.clone(),
            csgrs::curve::RegionPointLocation::Inside,
            Some([4, 4, 0, 6, 6, 0]),
        ),
    ] {
        for context in [
            csgrs::GeometryContext::STRICT,
            csgrs::GeometryContext::APPROXIMATE_512,
            csgrs::GeometryContext::STRICT,
        ] {
            let query = csgrs::curve::classify_xy(&region, 5, 5, context).unwrap();
            assert_eq!(query.value, expected);
            assert_eq!(query.certainty, csgrs::GeometryCertainty::Certified);
            assert_eq!(
                csgrs::curve::classify_xy(&region, 5, 5, csgrs::GeometryContext::STRICT)
                    .unwrap()
                    .value,
                expected
            );
            let bounds = csgrs::curve::bounding_box(&region, context).unwrap();
            assert_eq!(
                bounds
                    .value
                    .map(|b| [b.mins.x, b.mins.y, b.mins.z, b.maxs.x, b.maxs.y, b.maxs.z]),
                expected_bounds.map(|coordinates| coordinates.map(Real::from)),
            );
            assert_eq!(bounds.certainty, csgrs::GeometryCertainty::Certified);
        }
    }
    let (_, collapsed) = positive_height_qualified_empty_region();
    let constructed = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        collapsed
            .boolean_region(&square, hypercurve::BooleanOp::Union)
            .unwrap()
    });
    assert_eq!(
        constructed.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    let region = constructed.into_unverified();
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
        csgrs::GeometryContext::STRICT,
    ] {
        let query = csgrs::curve::classify_xy(&region, 5, 5, context);
        let bounds = csgrs::curve::bounding_box(&region, context);
        if context == csgrs::GeometryContext::STRICT {
            assert_eq!(
                query.unwrap_err().kind(),
                csgrs::errors::ValidationErrorKind::Undecided
            );
            assert_eq!(
                bounds.unwrap_err().kind(),
                csgrs::errors::ValidationErrorKind::Undecided
            );
        } else {
            let query = query.unwrap();
            assert_eq!(query.value, csgrs::curve::RegionPointLocation::Inside);
            assert_eq!(
                query.certainty,
                csgrs::GeometryCertainty::Approximate512Consumed
            );
            let bounds = bounds.unwrap();
            assert_eq!(
                bounds.certainty,
                csgrs::GeometryCertainty::Approximate512Consumed
            );
            let bounds = bounds.value.unwrap();
            assert_eq!(
                [
                    bounds.mins.x,
                    bounds.mins.y,
                    bounds.mins.z,
                    bounds.maxs.x,
                    bounds.maxs.y,
                    bounds.maxs.z
                ],
                [4, 4, 0, 6, 6, 0].map(Real::from)
            );
        }
        assert_eq!(
            csgrs::curve::classify_xy(&square, 5, 5, csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            csgrs::curve::RegionPointLocation::Inside
        );
    }
}

/// A collapsed cap has no rows to sweep, but the decision to remove them
/// still belongs to the profile. Check both revolution contracts across retry.
#[test]
fn empty_revolution_preserves_inherited_topology_receipt() {
    use csgrs::{GeometryCertainty, GeometryContext, curve, errors::ValidationErrorKind};
    let (_, region) = positive_height_qualified_empty_region();
    for revolve in [curve::revolve, curve::revolve_solid] {
        for angle in [270, 360] {
            for policy in [
                GeometryContext::STRICT,
                GeometryContext::APPROXIMATE_512,
                GeometryContext::STRICT,
            ] {
                let result = revolve(&region, Real::from(angle), 4, policy);
                if policy == GeometryContext::STRICT {
                    assert_eq!(result.unwrap_err().kind(), ValidationErrorKind::Undecided);
                } else {
                    let outcome = result.unwrap();
                    assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
                    assert!(
                        outcome.value.positions.is_empty()
                            && outcome.value.triangles.is_empty()
                    );
                    assert!(
                        outcome
                            .value
                            .construction_evidence()
                            .approximate_512_consumed()
                    );
                }
            }
        }
    }
}

/// Identity and nonidentity maps must replay an empty region's topology
/// under the caller's policy. Even a subsequent certified operation cannot
/// authorize publication when a previous step consumed the terminal.
#[test]
fn planar_transforms_and_bounds_keep_qualified_emptiness() {
    use csgrs::{
        GeometryCertainty, GeometryContext,
        adapter::RawCurveRegion,
        curve,
        errors::{ValidationError, ValidationErrorKind},
    };
    let (_, empty) = positive_height_qualified_empty_region();
    let raw = RawCurveRegion::from_native(empty.clone());
    for context in [
        GeometryContext::STRICT,
        GeometryContext::APPROXIMATE_512,
        GeometryContext::STRICT,
    ] {
        for result in [
            curve::transformed(&empty, &hyperlattice::Matrix4::identity(), context),
            curve::translated(&empty, 1, -1, context),
            curve::scaled(&empty, -2, 3, context),
            curve::rotated(&empty, 90, context),
        ] {
            if context == GeometryContext::STRICT {
                assert_eq!(result.unwrap_err().kind(), ValidationErrorKind::Undecided);
                continue;
            }
            let mapped = result.unwrap();
            assert!(mapped.value.is_empty());
            assert_eq!(mapped.certainty, GeometryCertainty::Approximate512Consumed);
            let query = mapped
                .and_then(|region| curve::bounding_box(&region, context))
                .unwrap();
            assert!(query.value.is_none());
            assert_eq!(query.certainty, GeometryCertainty::Approximate512Consumed);
            let next = query
                .clone()
                .and_then(|_| curve::bounding_box(&curve::empty(), GeometryContext::STRICT))
                .unwrap();
            assert_eq!(
                next.require_certified(),
                Err(ValidationError::ApproximateOutcome)
            );
            assert_eq!(
                query.require_certified(),
                Err(ValidationError::ApproximateOutcome)
            );
        }
        let query = raw
            .translate(Real::one(), Real::zero(), Real::zero(), context)
            .and_then(|mapped| mapped.and_then(|image| image.bounding_box(context)));
        if context == GeometryContext::STRICT {
            assert!(
                matches!(query,Err(csgrs::adapter::AdapterError::Construction(error))
                if error.kind()==ValidationErrorKind::Undecided)
            );
        } else {
            let bounds = query.unwrap();
            assert!(bounds.value.is_none());
            assert_eq!(
                bounds.require_certified().unwrap_err(),
                ValidationError::ApproximateOutcome
            );
        }
    }
    let exact =
        curve::bounding_box(&curve::empty(), GeometryContext::APPROXIMATE_512).unwrap();
    assert_eq!(exact.require_certified().unwrap(), None);
    assert_eq!(
        ValidationError::ApproximateOutcome.kind(),
        ValidationErrorKind::Undecided
    );
}

/// A collapsed positive cap participates in every selection, even when
/// the answer is empty. A surrounding provisional scope cannot relax a
/// strict call, nor can an intervening approximate call poison its retry.
#[test]
fn scalar_boolean_policy_is_explicit_on_both_operands() {
    use csgrs::{
        GeometryCertainty, GeometryContext,
        adapter::{AdapterError, RawCurveRegion},
        curve::BooleanOp::{Difference, Intersection, Union, Xor},
        errors::{ValidationError, ValidationErrorKind},
    };
    let (_, collapsed) = positive_height_qualified_empty_region();
    let cap = RawCurveRegion::from_native(collapsed);
    let square = RawCurveRegion::from_native(exact_square_region());
    for (left, right, cap_first) in [(&cap, &square, true), (&square, &cap, false)] {
        for op in [Union, Intersection, Difference, Xor] {
            let strict = || {
                let evaluation = hypercurve::provisional(|| {
                    left.boolean(right, op, GeometryContext::STRICT)
                });
                assert!(evaluation.is_certified());
                let AdapterError::Construction(error) =
                    evaluation.into_unverified().unwrap_err()
                else {
                    panic!("strict Boolean lost the topology blocker");
                };
                assert_eq!(error.kind(), ValidationErrorKind::Undecided);
            };
            strict();
            let context = GeometryContext::APPROXIMATE_512;
            let result = left.boolean(right, op, context).unwrap();
            let empty = op == Intersection || (op == Difference && cap_first);
            assert_eq!(result.value.native().is_empty(), empty);
            assert_eq!(result.certainty, GeometryCertainty::Approximate512Consumed);
            let bounds = result.and_then(|image| image.bounding_box(context)).unwrap();
            if empty {
                assert!(bounds.value.is_none());
            } else {
                let b = bounds.value.as_ref().unwrap();
                assert_eq!(b.mins, [4, 4, 0].map(Real::from));
                assert_eq!(b.maxs, [6, 6, 0].map(Real::from));
            }
            assert_eq!(
                bounds.require_certified().unwrap_err(),
                ValidationError::ApproximateOutcome
            );
            strict();
        }
    }
}
