//! Modeling categories and cause chains for projection, triangulation and mesh storage failures.
//! One-shot allocation refusals exercise public operations before retry on the same inputs.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use hypercurve::{CurveError, UncertaintyReason};
#[path = "../crates/hypermesh/src/test_allocation.rs"]
mod test_allocation;
use test_allocation::refuse;

/// Form a radius-two disk from two exact counterclockwise semicircles.
fn radius_two_disk() -> hypercurve::CurveRegion2 {
    use hypercurve::{CircularArc2, CurvePath2, CurveRegion2, FillRule, Point2};
    let point = |x| Point2::from_values(x, 0);
    let arcs = [2, -2].map(|x| {
        CircularArc2::try_from_center(point(x), point(-x), point(0), false)
            .unwrap()
            .try_into()
            .unwrap()
    });
    let path = CurvePath2::try_new(Vec::from(arcs)).unwrap();
    CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap()
}

/// Recover the two owner layouts from a unit-weight linear lift. Only the
/// homogeneous control net is allocated between the lineage and span data.
/// Derive layouts on the current target so later tests can select an owner
/// without assuming a pointer size or a particular reference count header.
fn rational_owner_layouts() -> [std::alloc::Layout; 2] {
    use hypercurve::{Point2, RationalBezier2, Real};
    [0, 2].map(|skip| {
        let points = vec![Point2::from_values(0, 0), Point2::from_values(1, 0)];
        let weights = vec![Real::one(); 2];
        let (result, layout) = test_allocation::try_refuse(None, skip, || {
            RationalBezier2::try_new(points, weights)
        });
        assert_eq!(result.unwrap_err(), CurveError::StorageUnavailable);
        layout.unwrap()
    })
}

/// A zero interior weight is legal in a homogeneous net. Either owner
/// can block construction, but neither refusal is a pole. The original
/// controls project at one half to (1/2, 1/2, 1/2), hence (1, 1).
#[test]
fn projective_owner_refusal_keeps_the_construction_cause() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, Point2,
        RationalBezier2, Real,
    };
    let controls = || {
        [(0, 0, 1), (0, 1, 0), (2, 0, 1)]
            .map(|(x, y, weight)| HomogeneousControl2::new(x.into(), y.into(), weight.into()))
            .to_vec()
    };
    let [root, data] = rational_owner_layouts();
    for layout in [root, data] {
        let net = controls();
        let denied = refuse(Some(layout), 0, || {
            RationalBezier2::from_homogeneous_controls(net)
        });
        assert!(matches!(denied, Err(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Construction
                && b.family() == Some(CurveFamily2::RationalBezier)
                && b.reason() == UncertaintyReason::StorageUnavailable));
    }
    let curve = RationalBezier2::from_homogeneous_controls(controls()).unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(curve.point_at(&half).unwrap(), Point2::from_values(1, 1));

    // With affine controls the zero weight is invalid before any owner is needed.
    let points = vec![Point2::from_values(0, 0), Point2::from_values(1, 1)];
    let weights = vec![Real::one(), Real::zero()];
    let (invalid, used) = test_allocation::try_refuse(Some(root), 0, || {
        RationalBezier2::try_new(points, weights)
    });
    assert_eq!(invalid.unwrap_err(), CurveError::ZeroRationalBezierWeight);
    assert_eq!(used, None);
}

/// Refuse each shared owner during public promotion. The weighted conic
/// must still evaluate at its midpoint after the allocator recovers.
#[test]
fn borrowed_quadratic_promotion_preserves_the_source() {
    use hypercurve::{Point2, RationalBezier2, RationalQuadraticBezier2, Real};
    let span = RationalQuadraticBezier2::try_unit_end_weights(
        Point2::from_values(0, 0),
        Point2::from_values(1, 3),
        Point2::from_values(2, 0),
        Real::from(2),
    )
    .unwrap();
    let promote = || RationalBezier2::try_from(&span);
    for layout in rational_owner_layouts() {
        assert_eq!(
            refuse(Some(layout), 0, promote).unwrap_err(),
            CurveError::StorageUnavailable
        );
    }
    let half = (Real::one() / Real::from(2)).unwrap();
    let expected = Point2::from_values(1, 2);
    assert_eq!(span.point_at(half.clone()).unwrap(), expected);
    assert_eq!(promote().unwrap().point_at(&half).unwrap(), expected);
}

/// A failed second elevation must leave the first cached on every clone.
/// Either child can fail to acquire its owner during subdivision. Only a
/// complete retry may publish the pair and its common endpoint.
#[test]
fn rational_owner_refusal_preserves_the_elevation_prefix() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, Point2, RationalBezier2, Real,
    };
    let [root, data] = rational_owner_layouts();
    assert_ne!(root, data);
    let source = RationalBezier2::try_new(
        vec![Point2::from_values(0, 0), Point2::from_values(4, 0)],
        vec![Real::one(); 2],
    )
    .unwrap();
    let alias = source.clone();
    let check = |error, operation| {
        assert!(matches!(error, ExactCurveError::Blocked(b)
            if b.operation() == operation
                && b.family() == Some(CurveFamily2::RationalBezier)
                && b.reason() == UncertaintyReason::StorageUnavailable));
    };
    check(
        refuse(Some(data), 1, || source.elevated_to_degree(3)).unwrap_err(),
        CurveOperation2::DegreeElevation,
    );
    let (prefix, used) =
        test_allocation::try_refuse(Some(data), 0, || alias.elevated_to_degree(2));
    assert_eq!(used, None);
    assert_eq!(prefix.unwrap().degree(), 2);
    let elevated = alias.elevated_to_degree(3).unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let split = || elevated.split_at_exact(&half);
    for child in 0..2 {
        check(
            refuse(Some(data), child, split).unwrap_err(),
            CurveOperation2::Subdivision,
        );
    }
    let (left, right) = split().unwrap();
    assert_eq!(left.start(), source.start());
    assert_eq!(left.end(), &Point2::from_values(2, 0));
    assert_eq!(left.end(), right.start());
    assert_eq!(right.end(), source.end());
    assert_eq!(
        right.reversed().unwrap().point_at(&half).unwrap(),
        Point2::from_values(3, 0)
    );
}

/// The first elevation of a quadratic retains its original inverse
/// parameter frame. Failure must leave both the frame and higher
/// degree available on retry with the same parameterization.
#[test]
fn refused_quadratic_frame_keeps_the_exact_chart() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, Point2, RationalBezier2, Real,
    };
    let source = || {
        RationalBezier2::try_new(
            vec![
                Point2::from_values(1, 0),
                Point2::from_values(1, 1),
                Point2::from_values(0, 1),
            ],
            vec![Real::one(), Real::one(), Real::from(2)],
        )
        .unwrap()
    };
    source().elevated_to_degree(3).unwrap();
    let curve = source();
    let denied = refuse(None, 0, || curve.elevated_to_degree(3)).unwrap_err();
    assert!(matches!(denied, ExactCurveError::Blocked(b)
        if b.operation() == CurveOperation2::DegreeElevation
            && b.family() == Some(CurveFamily2::RationalBezier)
            && b.reason() == UncertaintyReason::StorageUnavailable));
    // At t = 1/2, (1−t², 2t, 1+t²) projects to (3/5, 4/5).
    let half = (Real::one() / Real::from(2)).unwrap();
    let expected = Point2::new(
        (Real::from(3) / Real::from(5)).unwrap(),
        (Real::from(4) / Real::from(5)).unwrap(),
    );
    assert_eq!(
        curve.elevated_to_degree(3).unwrap().point_at(&half).unwrap(),
        expected
    );
    let (cached, refused) =
        test_allocation::try_refuse(None, 0, || curve.elevated_to_degree(3));
    assert_eq!(refused, None);
    assert_eq!(cached.unwrap().point_at(&half).unwrap(), expected);
}

/// A quarter-circle inverse needs one stored visit, even at an endpoint.
/// Refuse its actual allocation, require the modeling cause and retry.
/// Filtering the visit must not allocate a second parameter list.
#[test]
fn circle_membership_retries_the_single_parameter_allocation() {
    use hypercurve::{
        BezierParameter2, CircularArc2, CurveFamily2, CurveOperation2, ExactCurveError,
        Point2, PredicatePolicy, RationalBezier2, Real, evaluate_under,
    };
    let start = Point2::from_values(1, 0);
    let end = Point2::from_values(0, 1);
    let arc = CircularArc2::try_from_center(
        start.clone(),
        end.clone(),
        Point2::from_values(0, 0),
        false,
    )
    .unwrap();
    let decomposition = arc.rational_bezier_decomposition().unwrap();
    let curve = RationalBezier2::try_from(decomposition.spans()[0].curve()).unwrap();
    let middle = Point2::new(
        (Real::from(3) / Real::from(5)).unwrap(),
        (Real::from(4) / Real::from(5)).unwrap(),
    );
    let layout = Some(std::alloc::Layout::new::<BezierParameter2>());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for point in [&start, &middle, &end] {
            let run = || {
                evaluate_under(policy, || curve.contains_point(point))
                    .certified()
                    .unwrap()
            };
            assert_eq!(run(), Ok(true));
            let denied = refuse(layout, 0, run).unwrap_err();
            assert!(matches!(&denied, ExactCurveError::Blocked(b)
                if b.operation() == CurveOperation2::Intersection
                    && b.family() == Some(CurveFamily2::RationalBezier)
                    && b.reason() == UncertaintyReason::StorageUnavailable));
            let error = ValidationError::from(denied.clone());
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert_eq!(
                std::error::Error::source(&error)
                    .unwrap()
                    .downcast_ref::<ExactCurveError>(),
                Some(&denied)
            );
            assert_eq!(test_allocation::try_refuse(layout, 1, run), (Ok(true), None));
        }
        let outside = Point2::from_values(-1, 0);
        assert_eq!(
            test_allocation::try_refuse(layout, 0, || {
                evaluate_under(policy, || curve.contains_point(&outside))
                    .certified()
                    .unwrap()
            }),
            (Ok(false), None)
        );
    }
}

/// Two affine rational charts cross at their midpoints. Refuse each
/// allocation of the warmed query, including both bounds, the crossing,
/// the source and support tables, the two visits and the report owner.
/// Check both ordered families and the modeling cause on every refusal.
/// The retry must recover the common point and both exact parameters.
#[test]
fn rational_pair_retries_contact_publication() {
    use hypercurve::{
        BezierParameter2, Curve2, CurveFamily2, CurveOperation2, CurveParameter2, CurvePoint2,
        ExactCurveError, Point2, PredicatePolicy, RationalBezier2, Real, RealSign,
        evaluate_under,
    };
    let diagonal = |y: i32| {
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![Point2::from_values(0, y), Point2::from_values(2, 2 - y)],
                vec![Real::one(); 2],
            )
            .unwrap(),
        )
        .unwrap()
    };
    let first = diagonal(0);
    let second = diagonal(2);
    // One strong count followed by the private contact fields. Match the
    // target's layout instead of relying on an absolute allocation index.
    let kernel = Some(std::alloc::Layout::new::<(
        usize,
        (
            BezierParameter2,
            BezierParameter2,
            CurvePoint2,
            bool,
            Option<RealSign>,
        ),
    )>());
    let half = CurveParameter2::from(BezierParameter2::Exact(
        (Real::one() / Real::from(2)).unwrap(),
    ));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            evaluate_under(policy, || first.intersect_curve(&second))
                .certified()
                .unwrap()
        };
        assert!(run().unwrap().is_complete());
        // Keep the original one-owner assertion independent of the
        // allocation sweep. An unexpected duplicate must fail the retry.
        let mut requests = 0;
        for skip in 0.. {
            let (result, refused) = test_allocation::try_refuse(None, skip, run);
            let Some(_) = refused else {
                assert!(result.unwrap().is_complete());
                break;
            };
            requests += 1;
            let denied = result.unwrap_err();
            assert!(matches!(&denied, ExactCurveError::Blocked(b)
            if b.operation() == CurveOperation2::Intersection
                && b.family() == Some(CurveFamily2::RationalBezier)
                && b.counterpart_family() == b.family()
                && b.reason() == UncertaintyReason::StorageUnavailable));
            let error = ValidationError::from(denied.clone());
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert_eq!(
                std::error::Error::source(&error)
                    .unwrap()
                    .downcast_ref::<ExactCurveError>(),
                Some(&denied)
            );
            let (result, extra) = test_allocation::try_refuse(kernel, 1, run);
            assert_eq!(extra, None);
            let result = result.unwrap();
            assert!(result.is_complete());
            assert!(result.overlaps().is_empty());
            assert!(result.parameter_components().is_empty());
            let [crossing] = result.contacts() else {
                panic!("expected exactly one isolated crossing");
            };
            assert_eq!(
                crossing.point(),
                &CurvePoint2::from(Point2::from_values(1, 1))
            );
            assert_eq!(crossing.first().local_parameter(), &half);
            assert_eq!(crossing.second().local_parameter(), &half);
        }
        assert!(requests > 0);
        assert!(matches!(refuse(kernel,0,run),
            Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable));
    }
}

/// Check the control and weight buffers, clamped knots, shared point
/// owners and one-curve path list. Retry on the same net under each policy.
/// The seven collinear controls give x = 6t in the Bézier chart and a
/// symmetric clamped cubic spline with x = 3 at its central knot.
#[cfg(feature = "curve")]
#[test]
fn exact_control_net_storage_retries() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hypercurve::{Curve2, CurveFamily2, CurveOperation2, ExactCurveError, Point2};
    use std::alloc::Layout;

    let controls = [0, 1, 2, 3, 4, 5, 6].map(|x| [Real::from(x), Real::zero()]);
    let (denied, point_layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from(controls[0].clone()));
    assert_eq!(denied.unwrap_err(), CurveError::StorageUnavailable);
    let point = point_layout.expect("one shared coordinate owner");
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for spline in [false, true] {
            let make = || {
                if spline {
                    curve::bspline_path(&controls, 3, context)
                } else {
                    curve::bezier_path(&controls, context)
                }
            };
            let scalars = if spline { 11 } else { 7 };
            for (layout, elements) in [
                (Layout::array::<Point2>(7).unwrap(), 7),
                (Layout::array::<Real>(scalars).unwrap(), scalars),
            ] {
                let error = refuse(Some(layout), 0, make).unwrap_err();
                assert_eq!(error, ValidationError::AllocationFailed { elements });
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            }
            for index in 0..controls.len() {
                let error = refuse(Some(point), index, make).unwrap_err();
                assert_eq!(error, ValidationError::Curve(CurveError::StorageUnavailable));
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            }
            let path = make().unwrap();
            assert_eq!(path.certainty, GeometryCertainty::Certified);
            let t = if spline {
                Real::from(2)
            } else {
                (Real::one() / Real::from(2)).unwrap()
            };
            assert_eq!(
                path.value.curves()[0]
                    .point_at(&t.into())
                    .unwrap()
                    .coordinates(),
                Some(&Point2::from_values(3, 0))
            );
        }
        let line = || curve::bezier_path(&controls[..2], context);
        let error = refuse(Some(Layout::new::<Curve2>()), 0, line).unwrap_err();
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            matches!(error,ValidationError::ExactCurve(ExactCurveError::Blocked(b))
            if b.operation()==CurveOperation2::Construction && b.family()==Some(CurveFamily2::Line) && b.reason()==UncertaintyReason::StorageUnavailable)
        );
        let retry = line().unwrap();
        assert_eq!(retry.certainty, GeometryCertainty::Certified);
        assert_eq!(
            retry.value.end().coordinates(),
            Some(&Point2::from_values(1, 0))
        );
    }
}

/// Exercise both shared owners while promoting a circular span. Dilation
/// knows the curvature support. Erosion can fail while gathering the whole
/// span list. Both paths must allow retry under the same policy.
#[test]
fn circular_offset_owner_refusal_is_retryable() {
    for layout in rational_owner_layouts() {
        for distance in [1, -1] {
            let family =
                (distance > 0).then_some(hypercurve::CurveFamily2::RationalQuadraticBezier);
            check_disk_owner_refusal(layout, 0, distance, family);
        }
    }
}

/// A quarter turn allocates its endpoint list, circle and equation in
/// sequence. Use the equation layout to interrupt both the source and
/// image certificates on the first offset span. Neither failure carries
/// a specific operand family at the region boundary.
#[test]
fn disk_offset_retries_source_and_image_equation_refusals() {
    use hypercurve::{CircularArc2, ExactCurveError, Point2};
    let quarter = || {
        CircularArc2::try_from_center(
            Point2::from_values(2, 0),
            Point2::from_values(0, 2),
            Point2::from_values(0, 0),
            false,
        )
        .unwrap()
    };
    quarter().rational_bezier_decomposition().unwrap();
    let arc = quarter();
    let (attempt, layout) =
        test_allocation::try_refuse(None, 2, || arc.rational_bezier_decomposition());
    assert!(matches!(attempt, Err(ExactCurveError::Blocked(b))
        if b.reason() == UncertaintyReason::StorageUnavailable));
    for distance in [1, -1] {
        for skip in 0..2 {
            check_disk_owner_refusal(layout.unwrap(), skip, distance, None);
        }
    }
}

/// Require an offset blocker and its original cause, then locate the
/// predicted point on the retried disk under the same policy.
fn check_disk_owner_refusal(
    layout: std::alloc::Layout,
    skip: usize,
    distance: i32,
    expected_family: Option<hypercurve::CurveFamily2>,
) {
    use hypercurve::{
        CurveOperation2, ExactCurveError, OffsetCornerStyle2, Point2, PredicatePolicy,
        RegionPointLocation, evaluate_under,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let disk = radius_two_disk();
        let offset = || {
            evaluate_under(policy, || {
                disk.offset(distance.into(), &OffsetCornerStyle2::Round)
            })
            .certified()
            .unwrap()
        };
        let denied = refuse(Some(layout), skip, offset).unwrap_err();
        assert!(matches!(&denied, ExactCurveError::Blocked(b)
                    if b.operation() == CurveOperation2::Offset
                        && b.family() == expected_family
                        && b.reason() == UncertaintyReason::StorageUnavailable));
        let error = ValidationError::from(denied.clone());
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<ExactCurveError>(),
            Some(&denied)
        );
        let radius = 2 + distance;
        let result = offset().unwrap();
        assert_eq!(result.boundary_loops().len(), 1);
        assert_eq!(
            result
                .classify_point(&Point2::from_values(radius, 0).into())
                .unwrap(),
            RegionPointLocation::Boundary
        );
    }
}

/// The offset walk reserves the output loop before visiting a specific
/// conic. Refusal at that point belongs to the region as a whole.
#[test]
fn disk_offset_loop_refusal_precedes_the_first_conic() {
    let layout = std::alloc::Layout::new::<hypercurve::CurveRegionBoundaryLoop2>();
    check_disk_owner_refusal(layout, 0, 1, None);
}

/// The first quarter circle of a radius-two disk needs four coefficients
/// for each horizontal tangent product and five for each turn product.
/// Deny both rows of each pair on a cold source and check that the same
/// disk can still produce an exact radius-three boundary.
#[test]
fn offset_polynomial_products_preserve_the_storage_cause() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, OffsetCornerStyle2, Point2,
        PredicatePolicy, Real, RegionPointLocation, evaluate_under,
    };

    let point = |x| Point2::from_values(x, 0);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for count in [4, 5] {
            let layout = std::alloc::Layout::array::<Real>(count).unwrap();
            // The one-loop output table can share a product's layout.
            // Skip exactly that reservation when the size and alignment match.
            let first_product = usize::from(
                layout == std::alloc::Layout::new::<hypercurve::CurveRegionBoundaryLoop2>(),
            );
            for skip in 0..2 {
                let disk = radius_two_disk();
                let dilate = || {
                    evaluate_under(policy, || {
                        disk.offset(1.into(), &OffsetCornerStyle2::Round)
                    })
                    .certified()
                    .unwrap()
                };
                let denied = refuse(Some(layout), first_product + skip, dilate).unwrap_err();
                assert!(matches!(&denied, ExactCurveError::Blocked(b)
                    if b.operation() == CurveOperation2::Offset
                        && b.family() == Some(CurveFamily2::RationalQuadraticBezier)
                        && b.reason() == UncertaintyReason::StorageUnavailable));
                let error = ValidationError::from(denied.clone());
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                assert_eq!(
                    std::error::Error::source(&error)
                        .unwrap()
                        .downcast_ref::<ExactCurveError>(),
                    Some(&denied)
                );
                let result = dilate().unwrap();
                assert_eq!(result.boundary_loops().len(), 1);
                assert_eq!(
                    result
                        .classify_points(&[point(0).into(), point(3).into(), point(4).into()])
                        .unwrap(),
                    [
                        RegionPointLocation::Inside,
                        RegionPointLocation::Boundary,
                        RegionPointLocation::Outside
                    ]
                );
            }
        }
    }
}

/// Refuse the actual native list and each rational lift buffer on the same
/// quadratic. Classification must keep its operation and source at the
/// modeling boundary and the completed retry must recover the exact tangent.
#[test]
fn native_fragment_storage_survives_the_modeling_boundary() {
    use hypercurve::{
        Curve2, CurveFamily2, CurveOperation2, CurveParameter2, ExactCurveError,
        HomogeneousControl2, NativeBezierFragment2, Point2, QuadraticBezier2, RationalBezier2,
        Real,
    };
    use std::alloc::Layout;
    let curve = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::from_values(2, 4),
        Point2::from_values(4, 0),
    ))
    .unwrap();
    let classify = || curve.has_certified_injective_image();
    for layout in [
        Layout::new::<NativeBezierFragment2>(),
        Layout::new::<RationalBezier2>(),
        Layout::array::<Point2>(3).unwrap(),
        Layout::array::<Real>(3).unwrap(),
        Layout::array::<HomogeneousControl2>(3).unwrap(),
    ] {
        let denied = refuse(Some(layout), 0, classify).unwrap_err();
        assert!(matches!(&denied, ExactCurveError::Blocked(b)
            if b.operation() == CurveOperation2::Classification
                && b.family() == Some(CurveFamily2::QuadraticBezier)
                && b.reason() == UncertaintyReason::StorageUnavailable));
        let error = ValidationError::from(denied.clone());
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<ExactCurveError>(),
            Some(&denied)
        );
    }
    assert!(classify().unwrap());
    let half = CurveParameter2::from((Real::one() / Real::from(2)).unwrap());
    let tangent = curve.derivative_at(&half).unwrap();
    let components = tangent.represented_coordinates().unwrap();
    assert_eq!(components.0, &Real::from(4));
    assert_eq!(components.1, &Real::zero());
}

/// Deny the actual projective control buffer on the public Bézier and NURBS
/// paths. The modeling boundary must keep the cause and permit a fresh retry.
#[test]
fn affine_control_storage_preserves_the_modeling_category() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, NurbsCurve2,
        Point2, RationalBezier2, Real,
    };
    let layout = std::alloc::Layout::array::<HomogeneousControl2>(3).unwrap();
    let controls = || [0, 2, 3].map(|x| Point2::from_values(x, 2 * x)).to_vec();
    let weights = || [2, 3, 4].map(Real::from).to_vec();
    let bezier = || RationalBezier2::try_new(controls(), weights());
    let cause = refuse(Some(layout), 0, bezier).unwrap_err();
    assert_eq!(cause, CurveError::StorageUnavailable);
    let error = ValidationError::from(cause.clone());
    assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<CurveError>(),
        Some(&cause)
    );
    let wrapped = ExactCurveError::Invalid {
        operation: CurveOperation2::Construction,
        family: Some(CurveFamily2::RationalBezier),
        cause,
    };
    assert_eq!(
        ValidationError::from(wrapped).kind(),
        ValidationErrorKind::ResourceUnavailable
    );
    let spline = || {
        NurbsCurve2::try_new(
            2,
            controls(),
            weights(),
            [2, 2, 2, 6, 6, 6].map(Real::from).to_vec(),
        )
    };
    let denied = refuse(Some(layout), 0, spline).unwrap_err();
    assert!(
        matches!(&denied, ExactCurveError::Blocked(b) if b.reason() == UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        ValidationError::from(denied).kind(),
        ValidationErrorKind::ResourceUnavailable
    );
    let midpoint = Point2::from_values(2, 4);
    let half = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(bezier().unwrap().point_at(&half).unwrap(), midpoint);
    assert_eq!(spline().unwrap().point_at(&Real::from(4)).unwrap(), midpoint);
}

/// Admission of a symbolic transform can require a stronger proof or
/// another work budget. Keep that distinction at the modeling boundary.
#[test]
fn similarity_admission_preserves_reason_and_source() {
    for (source, expected) in [
        (
            CurveError::InvalidSimilarityTransform,
            ValidationErrorKind::InvalidInput,
        ),
        (
            CurveError::UncertainSimilarityTransform {
                reason: UncertaintyReason::RealSign,
            },
            ValidationErrorKind::Undecided,
        ),
        (
            CurveError::UncertainSimilarityTransform {
                reason: UncertaintyReason::BudgetExhausted,
            },
            ValidationErrorKind::ResourceExhausted,
        ),
    ] {
        let error = ValidationError::from(source.clone());
        assert_eq!(error.kind(), expected);
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<CurveError>(),
            Some(&source)
        );
    }
}

#[test]
/// Distinguishes unavailable storage, exhausted budget, undecided predicate and
/// unsupported representation, retaining source text and the storage category's stable string.
fn unavailable_storage_is_distinct_from_limits_invalid_input_and_undecided_predicates() {
    for (reason, expected) in [
        (
            UncertaintyReason::StorageUnavailable,
            ValidationErrorKind::ResourceUnavailable,
        ),
        (
            UncertaintyReason::BudgetExhausted,
            ValidationErrorKind::ResourceExhausted,
        ),
        (UncertaintyReason::Predicate, ValidationErrorKind::Undecided),
        (
            UncertaintyReason::Unsupported,
            ValidationErrorKind::Unsupported,
        ),
    ] {
        let source = CurveError::Blocked { reason };
        let error = ValidationError::from(source.clone());
        assert_eq!(error.kind(), expected);
        assert_eq!(
            std::error::Error::source(&error).unwrap().to_string(),
            source.to_string()
        );
    }
    let projected = ValidationError::from(CurveError::Blocked {
        reason: UncertaintyReason::StorageUnavailable,
    });
    assert_eq!(projected.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(projected.kind().as_str(), "resource_unavailable");
}

/// Preserve the counter limit and its resource category at the modeling boundary.
#[test]
fn triangulation_count_limits_retain_their_native_causes() {
    for cause in [
        hypertri::Error::EarcutCounterOverflow,
        hypertri::Error::CollinearLineCountOverflow,
    ] {
        let error = ValidationError::from(cause.clone());
        assert_eq!(error.kind(), ValidationErrorKind::ResourceExhausted);
        assert_eq!(
            std::error::Error::source(&error).and_then(|source| source.downcast_ref()),
            Some(&cause),
        );
    }
}

/// Refuse the membership append and the operation-local copy independently.
/// Retry both with the same facts and verify the exact constrained triangles.
#[test]
fn collinear_reservations_preserve_the_cause_and_retry() {
    use hypertri::cdt::CollinearPointFacts;
    use hypertri::cdt::constrained_triangulation_convex_hull_with_collinear_facts as triangulate;
    use hypertri::{
        Constraint, Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext,
    };

    let points =
        [(0, 0), (1, 0), (2, 0), (1, 1)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let constraints = [[0, 1], [1, 2]].map(|[a, b]| Constraint::new(a, b));
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let mut facts = CollinearPointFacts::new(TriangulationCertainty::Certified);
    let append = refuse(None, 0, || facts.push_line(&[0, 1, 2])).unwrap_err();
    assert!(facts.is_empty());
    facts.push_line(&[0, 1, 2]).unwrap();
    let copy = refuse(None, 0, || {
        triangulate(&context, &points, &constraints, &facts)
    })
    .unwrap_err();
    for (error, stage) in [
        (append, "append collinear memberships"),
        (copy, "index collinear memberships"),
    ] {
        let hypertri::Error::ReservationFailed {
            operation,
            ref source,
        } = error
        else {
            panic!("unexpected reservation error: {error}");
        };
        assert_eq!(operation, stage);
        let mesh = hypermesh::HypermeshError::ReservationFailed {
            operation,
            source: source.clone(),
        };
        for wrapper in [ValidationError::from(error), ValidationError::from(mesh)] {
            assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                std::error::Error::source(&wrapper)
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
        }
    }
    let outcome = triangulate(&context, &points, &constraints, &facts).unwrap();
    assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
    let mut triangles = outcome.value;
    for triangle in &mut triangles {
        triangle.sort_unstable();
    }
    triangles.sort_unstable();
    assert_eq!(triangles, [[0, 1, 3], [1, 2, 3]]);
}

/// Refuse storage during convex certification, numeric point interning, vertex
/// sums and concatenation. Retry each operation on the original tetrahedron.
#[test]
fn addressable_mesh_reservations_keep_the_operation_and_retry() {
    use hypermesh::{
        MeshContext, Point3, PredicatePolicy, Triangle, TriangleMesh, certify_convex_mesh,
    };

    let positions = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
        .map(|(x, y, z)| Point3::new(x.into(), y.into(), z.into()));
    let triangles =
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]].map(|[a, b, c]| Triangle::new(a, b, c));
    let tetrahedron = TriangleMesh::new(positions.to_vec(), triangles.to_vec());
    let zero = TriangleMesh::new(vec![Point3::origin()], vec![]);
    let context = MeshContext::new(PredicatePolicy::STRICT);

    let compact = refuse(None, 0, || {
        certify_convex_mesh(&context, tetrahedron.as_ref())
    })
    .unwrap_err();
    let links = std::alloc::Layout::array::<Option<usize>>(positions.len()).unwrap();
    let intern = refuse(Some(links), 0, || {
        hypermesh::convex_hull(&context, &positions)
    })
    .unwrap_err();
    let hull =
        refuse(None, 0, || csgrs::solid::minkowski_hull(&tetrahedron, &zero)).unwrap_err();
    let joined = refuse(None, 0, || {
        TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron))
    })
    .unwrap_err();
    for (error, stage) in [
        (ValidationError::from(compact), "surface position indices"),
        (ValidationError::from(intern), "point interning"),
        (hull, "Minkowski vertex sums"),
        (
            ValidationError::from(joined),
            "mesh concatenation position reservation",
        ),
    ] {
        assert_eq!(
            error.kind(),
            ValidationErrorKind::ResourceUnavailable,
            "{stage}: {error}"
        );
        let ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
            operation,
            ..
        }) = &error
        else {
            panic!("missing mesh reservation: {error}");
        };
        assert_eq!(*operation, stage);
        assert!(
            std::error::Error::source(&error)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    }
    certify_convex_mesh(&context, tetrahedron.as_ref()).unwrap();
    let retry = hypermesh::convex_hull(&context, &positions).unwrap();
    assert_eq!(retry.certainty, hypermesh::MeshCertainty::Certified);
    assert_eq!(retry.value.positions.len(), 4);
    assert!(
        positions
            .iter()
            .all(|point| retry.value.positions.contains(point))
    );
    assert_eq!(retry.value.triangles.len(), 4);
    assert!(retry.value.has_paired_indexed_edges().unwrap());
    certify_convex_mesh(&context, retry.value.as_ref()).unwrap();
    let hull = csgrs::solid::minkowski_hull(&tetrahedron, &zero).unwrap();
    hull.validate_closed_pwn(&context).unwrap();
    assert_eq!(hull.positions.len(), 4);
    assert_eq!(hull.triangles.len(), 4);
    assert!(positions.iter().all(|p| hull.positions.contains(p)));
    let joined = TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron)).unwrap();
    assert_eq!(&joined.positions[..], &positions[..]);
    assert_eq!(&joined.triangles[..], &triangles[..]);
}

/// Refuse the first polygon box reservation, inspect the original cause,
/// then retry the same hierarchy build and query its original mesh.
#[test]
fn polygon_hierarchy_reservation_can_be_retried() {
    use hypermesh::{
        ApproxBounds, ExactBvh, HypermeshError, MeshCertainty, MeshContext, Point3,
        PredicatePolicy, convex_triangle,
    };
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let point = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygons = [
        convex_triangle(&strict, &point(0, 0), &point(1, 0), &point(0, 1), 0, 0)
            .unwrap()
            .value,
    ];
    let failure = refuse(None, 0, || ExactBvh::build(&strict, &polygons)).unwrap_err();
    assert!(matches!(
        failure,
        HypermeshError::ReservationFailed {
            operation: "polygon hierarchy primitive boxes",
            ..
        }
    ));
    assert!(std::error::Error::source(&failure).is_some());
    assert_eq!(
        ValidationError::from(failure).kind(),
        ValidationErrorKind::ResourceUnavailable
    );
    let tree = ExactBvh::build(&strict, &polygons).unwrap().value;
    let mut hits = Vec::new();
    let result = tree
        .query_bounds(&strict, &ApproxBounds::new(point(0, 0), point(0, 0)), |i| {
            hits.push(i)
        })
        .unwrap();
    assert_eq!(hits, [0]);
    assert_eq!(result.certainty, MeshCertainty::Certified);
}

/// Refuse the classification table and each half of a split independently.
/// The unchanged polygon must still yield both exact closed halves on retry.
#[test]
fn polygon_clip_reservations_return_the_native_cause_and_retry() {
    use hypermesh::{
        MeshCertainty, MeshContext, Plane, Point3, PredicatePolicy,
        clip::{ClipSide, clip_polygon},
        convex_quad,
    };
    use std::alloc::Layout;
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let mut polygon = convex_quad(&ctx, &p(0, 0), &p(4, 0), &p(4, 4), &p(0, 4), 7, 11)
        .unwrap()
        .value;
    polygon.delta_w = vec![-2; 17];
    let split = Plane::axis_aligned(0, 2.into());
    let clip = || clip_polygon(&ctx, &polygon, &split);
    let edges = Some(Layout::array::<Plane>(4).unwrap());
    let winding = Some(Layout::array::<i32>(polygon.delta_w.len()).unwrap());
    for (layout, skip, stage) in [
        (None, 0, "polygon clip classifications"),
        (edges, 0, "polygon clip negative edges"),
        (edges, 1, "polygon clip positive edges"),
        (winding, 0, "polygon clip winding transition"),
        (winding, 1, "polygon clip winding transition"),
    ] {
        let failure = refuse(layout, skip, clip).unwrap_err();
        let wrapper = ValidationError::from(failure);
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(matches!(
            &wrapper,
            ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
                operation, ..
            }) if *operation == stage
        ));
        assert!(
            std::error::Error::source(&wrapper)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let result = clip().unwrap();
        assert_eq!(
            (result.value.side, result.certainty),
            (ClipSide::Both, MeshCertainty::Certified)
        );
        for (piece, x0, x1) in [(result.value.left, 0, 2), (result.value.right, 2, 4)] {
            assert_eq!((piece.mesh_index, piece.polygon_index), (7, 11));
            assert_eq!(piece.delta_w, polygon.delta_w);
            let corners = piece.vertices(&ctx).unwrap();
            assert_eq!(corners.certainty, MeshCertainty::Certified);
            assert_eq!(corners.value.len(), 4);
            assert!(
                [p(x0, 0), p(x1, 0), p(x0, 4), p(x1, 4)]
                    .iter()
                    .all(|p| corners.value.contains(p))
            );
        }
    }
}

/// A refused affine output allocation exposes its native cause for authored
/// and plane-only cycles. Both retain all four exact positions on retry.
#[test]
fn polygon_vertex_table_refusal_leaves_both_carriers_reusable() {
    use hypermesh::{
        MeshCertainty, MeshContext, Plane, Point3, PredicatePolicy, clip::clip_polygon,
        convex_quad,
    };
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygon = convex_quad(&ctx, &p(0, 0), &p(4, 0), &p(4, 4), &p(0, 4), 0, 0)
        .unwrap()
        .value;
    let split = clip_polygon(&ctx, &polygon, &Plane::axis_aligned(0, 2.into()))
        .unwrap()
        .value;
    for (cycle, x1) in [(&polygon, 4), (&split.left, 2)] {
        let error = refuse(None, 0, || cycle.vertices(&ctx)).unwrap_err();
        assert!(matches!(
            &error,
            hypermesh::HypermeshError::ReservationFailed {
                operation: "polygon affine vertices",
                ..
            }
        ));
        assert!(
            std::error::Error::source(&error)
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let vertices = cycle.vertices(&ctx).unwrap();
        assert_eq!(vertices.certainty, MeshCertainty::Certified);
        assert_eq!(vertices.value.len(), 4);
        assert!(
            [p(0, 0), p(x1, 0), p(x1, 4), p(0, 4)]
                .iter()
                .all(|p| vertices.value.contains(p))
        );
    }
}

/// A public multi-root Boolean preserves a refused classification matrix. Its
/// bounded output can be retried through both fallible conversion tables.
#[test]
fn boolean_output_reservations_reach_the_modeling_error_chain() {
    use hypermesh::{
        BooleanExpression, BooleanProgram, MeshCertainty, MeshContext, Point3,
        PredicatePolicy, Triangle, TriangleMesh,
    };
    use std::alloc::Layout;
    let mesh = TriangleMesh::new(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
            .map(|[x, y, z]: [i64; 3]| Point3::new(x.into(), y.into(), z.into()))
            .to_vec(),
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .to_vec(),
    );
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let views = [mesh.as_ref()];
    let nodes = [BooleanExpression::Operand(0)];
    let roots = [0; 109];
    let run = || {
        hypermesh::boolean(
            &ctx,
            &views,
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &roots,
            },
        )
    };
    let check = |err, stage: &str| {
        let wrapper = ValidationError::from(err);
        assert!(
            matches!(&wrapper, ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed { operation, .. }) if *operation == stage),
            "{wrapper}"
        );
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            std::error::Error::source(&wrapper)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    };
    let layout = Layout::array::<i8>(4 * roots.len()).unwrap();
    check(
        refuse(Some(layout), 0, run).unwrap_err(),
        "surface facet expression classifications",
    );
    let result = run().unwrap();
    assert_eq!(result.certainty, MeshCertainty::Certified);
    for (skip, stage) in [
        "Boolean triangle mesh results",
        "Boolean triangle mesh indices",
    ]
    .into_iter()
    .enumerate()
    {
        let copy = result.value.clone();
        check(
            refuse(None, skip, || copy.into_triangle_meshes()).unwrap_err(),
            stage,
        );
    }
    let meshes = result.value.into_triangle_meshes().unwrap();
    assert_eq!(meshes.len(), roots.len());
    for output in meshes {
        assert_eq!(output.triangles.len(), 4);
        assert_eq!(output.positions.len(), 4);
        assert!(
            mesh.positions
                .iter()
                .all(|point| output.positions.contains(point))
        );
        assert!(output.has_paired_geometric_edges(&ctx).unwrap().value);
    }
}

/// Refuse exact and projected GPU buffers at their actual output layouts.
/// The public error keeps the allocator cause and retries with the original rows.
#[test]
fn gpu_buffer_reservations_keep_the_stage_and_retry() {
    use hypermesh::{ExactGpuMeshBuffers, ExactGpuVertex, GpuMeshError, HypermeshError, Real};
    use std::alloc::Layout;
    use std::error::Error;

    let vertex: ExactGpuVertex = ([1, 2, 3].map(Real::from), [0, 0, 1].map(Real::from));
    let triangle: [_; 3] = std::array::from_fn(|_| vertex.clone());
    let exact = ExactGpuMeshBuffers::from_triangles([triangle.clone()]).unwrap();
    let project = || exact.try_approximate_f32();
    let layout = Layout::array::<[f32; 3]>(3).unwrap();
    let index_layout = Layout::array::<u32>(3).unwrap();
    let build = || ExactGpuMeshBuffers::from_triangles(std::iter::once(triangle.clone()));
    let unknown_length = || {
        ExactGpuMeshBuffers::from_triangles(std::iter::once(triangle.clone()).filter(|_| true))
    };
    let mut growth_probe = Vec::<ExactGpuVertex>::new();
    growth_probe.try_reserve(3).unwrap();
    let growth_layout = Layout::array::<ExactGpuVertex>(growth_probe.capacity()).unwrap();
    for (error, stage) in [
        (
            refuse(Some(Layout::array::<ExactGpuVertex>(3).unwrap()), 0, build).unwrap_err(),
            "exact GPU vertices",
        ),
        (
            refuse(Some(index_layout), 0, build).unwrap_err(),
            "exact GPU indices",
        ),
        (
            refuse(Some(growth_layout), 0, unknown_length).unwrap_err(),
            "exact GPU vertices",
        ),
        (refuse(Some(layout), 0, project).unwrap_err(), "GPU positions"),
        (refuse(Some(layout), 1, project).unwrap_err(), "GPU normals"),
        (
            refuse(Some(index_layout), 0, project).unwrap_err(),
            "GPU indices",
        ),
        (
            refuse(
                Some(Layout::array::<([f64; 3], [f64; 3])>(3).unwrap()),
                0,
                || {
                    hypermesh::approximate_interleaved_gpu_mesh_f64(
                        &exact.vertices,
                        &exact.indices,
                    )
                },
            )
            .unwrap_err(),
            "interleaved GPU vertices",
        ),
    ] {
        let wrapper = ValidationError::from(error);
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            matches!(&wrapper, ValidationError::Gpu(GpuMeshError::BufferStorage(
            HypermeshError::ReservationFailed {operation, ..}
        )) if *operation == stage)
        );
        assert!(
            wrapper
                .source()
                .unwrap()
                .source()
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    }
    assert_eq!(build().unwrap(), exact);
    assert_eq!(unknown_length().unwrap(), exact);
    let gpu = project().unwrap();
    assert_eq!(gpu.positions, [[1., 2., 3.]; 3]);
    assert_eq!(gpu.normals, [[0., 0., 1.]; 3]);
    assert_eq!(gpu.indices, [0, 1, 2]);

    // A speculative hint can be refused even if the actual triangle fits.
    let hinted = refuse(Some(Layout::array::<ExactGpuVertex>(6).unwrap()), 0, || {
        ExactGpuMeshBuffers::from_triangles_with_capacity(
            2,
            [Some(triangle.clone()), None].into_iter().flatten(),
        )
    });
    assert_eq!(hinted.unwrap(), exact);
}

/// Refuse the aggregate face table, per-input facts, vertex marks and one face's
/// winding vector. Reusing a mesh in seven operand slots must preserve seven
/// independent winding components and the original oriented triangle cycles.
#[test]
fn polygon_soup_reservations_keep_the_stage_and_retry() {
    use hypermesh::{
        ConvexPolygon, HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy,
        Triangle, TriangleMesh, polygon_soup,
    };
    use std::alloc::Layout;
    use std::error::Error;

    let mesh = TriangleMesh::new(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
            .map(|[x, y, z]| Point3::new(x.into(), y.into(), z.into()))
            .to_vec(),
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .to_vec(),
    );
    let views = [mesh.as_ref(); 7];
    let rows = views.len() * mesh.triangles.len();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let run = || polygon_soup(&ctx, &views);
        let marks = Layout::array::<bool>(mesh.positions.len()).unwrap();
        let classes = Layout::array::<usize>(views.len()).unwrap();
        let winding = Layout::array::<i32>(views.len()).unwrap();
        // On 32-bit targets the earlier plane-class table can match the
        // winding allocation. Refuse the actual winding row on either ABI.
        let winding_skip = usize::from(classes == winding);
        for (layout, skip, stage) in [
            (
                Layout::array::<ConvexPolygon>(rows).unwrap(),
                0,
                "source polygons",
            ),
            (
                Layout::array::<bool>(views.len()).unwrap(),
                0,
                "source embedded-complex facts",
            ),
            (classes, 0, "source plane-class facts"),
            (marks, 0, "source vertex usage"),
            (marks, 1, "source vertex usage"), // first operand already assembled
            (winding, winding_skip, "source polygon winding transition"),
        ] {
            let failure = refuse(Some(layout), skip, run).unwrap_err();
            let error = ValidationError::from(failure);
            assert!(
                matches!(&error, ValidationError::Mesh(HypermeshError::ReservationFailed {
                operation, ..
            }) if *operation == stage),
                "{stage}: {error}"
            );
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );

            let soup = run().unwrap();
            assert_eq!(soup.certainty, MeshCertainty::Certified);
            assert_eq!(soup.value.num_meshes, views.len());
            assert_eq!(soup.value.polygons.len(), rows);
            for (index, face) in soup.value.polygons.iter().enumerate() {
                let operand = index / mesh.triangles.len();
                let source = mesh.triangles[index % mesh.triangles.len()];
                assert_eq!(
                    (face.mesh_index, face.polygon_index),
                    (operand as isize, index as isize)
                );
                let winding: [_; 7] = std::array::from_fn(|slot| i32::from(slot == operand));
                assert_eq!(face.delta_w, winding);
                let vertices = face.vertices(&ctx).unwrap();
                assert_eq!(vertices.certainty, MeshCertainty::Certified);
                assert_eq!(
                    vertices.value,
                    source.indices().map(|i| mesh.positions[i].clone())
                );
            }
        }
    }
}

/// Refuse a coplanar face-list resize and the known-length endpoint table.
/// Native retry preserves every input face ordinal or repeated directed edge.
#[test]
fn section_table_failures_preserve_faces_and_segments_on_retry() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Real, Triangle,
        TriangleMesh,
    };
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let z = Real::zero();
    for (height, count, layout, skip, table) in [
        (
            0,
            128,
            std::alloc::Layout::array::<usize>(128).unwrap(),
            0,
            "coplanar section triangles",
        ),
        (
            1,
            37,
            std::alloc::Layout::array::<[usize; 2]>(37).unwrap(),
            1, // The point interner reserves its equally sized fingerprint links first.
            "section endpoint indices",
        ),
    ] {
        let mesh = TriangleMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(0.into(), 1.into(), height.into()),
            ],
            vec![Triangle::new(0, 1, 2); count],
        );
        let error = refuse(Some(layout), skip, || mesh.slice_z(&context, &z)).unwrap_err();
        assert!(
            matches!(error, HypermeshError::ReservationFailed { operation, .. } if operation == table),
            "{error:?}"
        );
        let error = ValidationError::from(error);
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        use std::error::Error;
        assert!(
            error
                .source()
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let retry = mesh.slice_z(&context, &z).unwrap();
        assert_eq!(retry.certainty, MeshCertainty::Certified);
        let section = retry.value;
        assert!(section.above.is_empty() && section.below.is_empty());
        if height == 0 {
            assert!(section.coplanar_triangles.into_iter().eq(0..count));
            assert!(section.wires.is_empty() && section.segments.is_empty());
        } else {
            assert!(section.coplanar_triangles.is_empty());
            assert!(
                section
                    .segments
                    .iter()
                    .map(|segment| segment.triangle)
                    .eq(0..count)
            );
            assert_eq!(section.wires.len(), count);
            for (i, wire) in section.wires.iter().enumerate() {
                assert!(!wire.closed);
                assert_eq!(wire.segments, [count - 1 - i]);
            }
        }
    }
}

/// Refuse the native sign table after the modeling API has sampled the field.
/// Retry on the same bounds and require a qualified sampled-source record.
#[cfg(feature = "sdf")]
#[test]
fn sampled_field_storage_cause_survives_modeling_and_retry() {
    use csgrs::{GeometryContext, Real, solid};
    use hypermesh::{HypermeshError, Point3, SurfaceNetsError};
    use std::error::Error;
    let run = || {
        solid::sdf_with_context(
            |_| Real::one(),
            (4, 5, 7),
            Point3::origin(),
            Point3::new(3.into(), 4.into(), 6.into()),
            Real::zero(),
            GeometryContext::STRICT,
            Default::default(),
        )
    };
    let error =
        refuse(Some(std::alloc::Layout::array::<bool>(140).unwrap()), 0, run).unwrap_err();
    assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
    let surface = error
        .source()
        .unwrap()
        .downcast_ref::<SurfaceNetsError>()
        .unwrap();
    let cause = surface
        .source()
        .unwrap()
        .downcast_ref::<HypermeshError>()
        .unwrap();
    assert!(matches!(
        cause,
        HypermeshError::ReservationFailed {
            operation: "Surface Nets sample signs",
            ..
        }
    ));
    assert!(
        cause
            .source()
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
    let result = run().unwrap();
    assert_eq!(result.certainty, csgrs::GeometryCertainty::Certified);
    let mesh = result.value.mesh;
    assert!(mesh.construction_evidence().source_sampled());
    assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
}

/// A shared source arena with interior holes needs both filter rows and an ID map.
/// Refuse each table after validation, then replay the soup with the same source IDs.
#[test]
fn source_query_tables_preserve_modeling_storage_causes() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Triangle,
        TriangleMesh, polygon_soup,
    };
    use std::{alloc::Layout, error::Error};

    let mut positions = vec![Point3::origin(); 27];
    positions[1] = Point3::new(1.into(), 0.into(), 0.into());
    positions[2] = Point3::new(0.into(), 1.into(), 0.into());
    positions[26] = Point3::new(0.into(), 0.into(), 1.into());
    let faces = [[0, 2, 1], [0, 1, 26], [0, 26, 2], [1, 2, 26]];
    let mesh = TriangleMesh::new(
        positions,
        faces.map(|[a, b, c]| Triangle::new(a, b, c)).to_vec(),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        mesh.validate_closed_pwn(&context).unwrap();
        let run = || polygon_soup(&context, &[mesh.as_ref()]);
        for (layout, expected) in [
            (
                Layout::array::<hyperreal::RationalLinearForm4Query>(4).unwrap(),
                "retained source point predicate queries",
            ),
            (
                Layout::array::<u32>(27).unwrap(),
                "retained source point predicate query indices",
            ),
        ] {
            let error = ValidationError::from(refuse(Some(layout), 0, run).unwrap_err());
            assert_eq!(
                error.kind(),
                ValidationErrorKind::ResourceUnavailable,
                "{error}"
            );
            assert!(
                matches!(&error, ValidationError::Mesh(HypermeshError::ReservationFailed { operation,.. }) if *operation==expected),
                "{error}"
            );
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let result = run().unwrap();
            assert_eq!(result.certainty, MeshCertainty::Certified);
            assert_eq!(result.value.polygons.len(), faces.len());
            for (index, polygon) in result.value.polygons.iter().enumerate() {
                assert_eq!(polygon.polygon_index, index as isize);
                assert_eq!(
                    polygon.vertices(&context).unwrap().value,
                    faces[index].map(|i| mesh.positions[i].clone())
                );
            }
        }
    }
}

/// Refuse the geometric face key table inside both public queries. Discover
/// its initial allocation on this ABI and check the modeling cause and retry.
#[test]
fn geometric_face_index_refusal_reaches_both_public_queries() {
    use hypermesh::{
        HypermeshError, MeshCertainty, MeshContext, Point3, PredicatePolicy, Triangle,
        TriangleMesh,
    };
    use std::{collections::HashMap, error::Error};
    let (reservation, layout) = test_allocation::try_refuse(None, 0, || {
        HashMap::<[usize; 3], ()>::new().try_reserve(1)
    });
    assert!(reservation.is_err());
    let layout = layout.expect("initial face table allocation");
    let mesh = TriangleMesh::new(
        vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), 1.into(), 0.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let queries = [
            TriangleMesh::has_unique_nondegenerate_triangles,
            TriangleMesh::has_paired_geometric_edges,
        ];
        for (query, expected) in queries.into_iter().zip([true, false]) {
            let error = ValidationError::from(
                refuse(Some(layout), 0, || query(&mesh, &context)).unwrap_err(),
            );
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                matches!(
                    &error,
                    ValidationError::Mesh(HypermeshError::ReservationFailed {
                        operation: "geometric mesh face index",
                        ..
                    })
                ),
                "{error}"
            );
            assert!(
                error
                    .source()
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let retry = query(&mesh, &context).unwrap();
            assert_eq!(
                (retry.value, retry.certainty),
                (expected, MeshCertainty::Certified)
            );
        }
    }
}

/// Allocation refusal is retryable even when reported by a nested font or
/// sampled-grid builder. An impossible inline buffer size remains a capacity error.
#[test]
fn modeling_buffer_failures_distinguish_reservation_from_capacity() {
    use hypercurve::MarchingSquaresError;
    let cases = [
        (
            ValidationError::AllocationFailed { elements: 17 },
            ValidationError::CapacityOverflow,
        ),
        (
            MarchingSquaresError::AllocationFailed { elements: 17 }.into(),
            MarchingSquaresError::CapacityOverflow.into(),
        ),
        #[cfg(feature = "hershey-text")]
        {
            use hypercurve::hershey::{HersheyError, TextError};
            (
                TextError::Font(HersheyError::AllocationFailed { elements: 17 }).into(),
                TextError::Font(HersheyError::CapacityOverflow).into(),
            )
        },
    ];
    for (refused, overflow) in cases {
        assert_eq!(
            refused.kind(),
            ValidationErrorKind::ResourceUnavailable,
            "{refused}"
        );
        assert_eq!(refused.kind().as_str(), "resource_unavailable");
        assert_eq!(overflow.kind(), ValidationErrorKind::ResourceExhausted);
        assert_eq!(overflow.kind().as_str(), "resource_exhausted");
    }
}

/// Refuse each path table before construction and later growth of the two
/// mesh buffers. The same seven retained slices must still form a prism
/// after each error. The two six-row buffers hold chords then unit directions.
#[cfg(feature = "curve")]
#[test]
fn sweep_storage_refusals_preserve_count_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hyperlattice::{Matrix4, Point3, UnitVector3, Vector3};
    use std::alloc::Layout;

    let square = curve::rectangle(Real::one(), Real::one(), csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let path = (0..7)
        .map(|z| Point3::new(Real::zero(), Real::zero(), Real::from(z)))
        .collect::<Vec<_>>();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let run = || curve::sweep(&square, &path, policy);
        for (layout, skip, elements) in [
            (Layout::array::<Point3>(7), 0, 7),
            (Layout::array::<Vector3>(6), 0, 6),
            (Layout::array::<UnitVector3>(6), 1, 6),
            (Layout::array::<(Vector3, UnitVector3)>(7), 0, 7),
            (Layout::array::<(Matrix4, Point3)>(7), 0, 7),
            // Vec doubles on growth. The diagnostic counts required rows,
            // independently of the extra capacity requested by the allocator.
            (Layout::array::<Point3>(16), 0, 9),
            (Layout::array::<hypermesh::Triangle>(64), 0, 33),
        ] {
            let error = refuse(Some(layout.unwrap()), skip, run).unwrap_err();
            assert_eq!(error, ValidationError::AllocationFailed { elements });
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            let result = run().unwrap();
            assert_eq!(result.certainty, GeometryCertainty::Certified);
            assert_eq!(result.value.positions.len(), 28);
            assert_eq!(result.value.triangles.len(), 52);
            assert!(result.value.has_paired_indexed_edges().unwrap());
            assert!(result.value.positions.contains(&Point3::new(
                1.into(),
                1.into(),
                6.into()
            )));
        }
    }
}

/// Only the three scalar signs are needed before accepting an empty
/// twist. In particular, no angle or trigonometric node should be built.
#[cfg(all(feature = "curve", feature = "dispatch-trace"))]
#[test]
fn empty_twist_dispatch_stops_before_section_construction() {
    use csgrs::{GeometryContext, Real, curve};
    use hyperreal::dispatch_trace as trace;

    let empty = curve::empty();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        trace::reset();
        trace::with_recording(|| {
            curve::extrude_twisted(
                &empty,
                Real::one(),
                Real::from(90),
                [Real::one(), Real::one()],
                15,
                policy,
            )
        })
        .unwrap();
        let rows = trace::take_trace();
        assert_eq!(
            rows.operation_count("hyperlimit", "resolve_real_sign_direct"),
            3
        );
        assert_eq!(rows.operation_count("computable", "constructor"), 0);
    }
}

/// The twist table has one more row than the slice count. Check both
/// overflow modes, parameter precedence and retry after a refused table.
/// Empty profiles validate the count without allocating the table.
#[cfg(feature = "curve")]
#[test]
fn twist_section_storage_preserves_count_validation_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let square = curve::rectangle(Real::one(), Real::one(), csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let empty = curve::empty();
    let layout = Layout::array::<[Real; 5]>(4).unwrap();
    let scale = || [Real::one(), Real::one()];
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for region in [&empty, &square] {
            let run = |height, end_scale, slices| {
                curve::extrude_twisted(
                    region,
                    height,
                    Real::from(90),
                    end_scale,
                    slices,
                    policy,
                )
            };
            for slices in [usize::MAX, isize::MAX as usize / size_of::<[Real; 5]>()] {
                let error = run(Real::one(), scale(), slices).unwrap_err();
                assert_eq!(error, ValidationError::CapacityOverflow);
                assert_eq!(error.kind(), ValidationErrorKind::ResourceExhausted);
            }
            assert!(matches!(
                run(Real::zero(), scale(), usize::MAX),
                Err(ValidationError::ZeroParameter { .. })
            ));
            assert!(matches!(
                run(Real::one(), [Real::zero(), Real::one()], usize::MAX),
                Err(ValidationError::NonPositiveParameter { .. })
            ));
            let (result, denied) =
                test_allocation::try_refuse(Some(layout), 0, || run(Real::one(), scale(), 3));
            if region.is_empty() {
                assert_eq!(denied, None);
                let result = result.unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(
                    result.value.positions.is_empty() && result.value.triangles.is_empty()
                );
                assert_eq!(
                    result.value.construction_evidence(),
                    hypermesh::ConstructionEvidence::UNTRACKED
                );
            } else {
                assert_eq!(denied, Some(layout));
                let error = result.unwrap_err();
                assert_eq!(error, ValidationError::AllocationFailed { elements: 4 });
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                let result = run(Real::one(), scale(), 3).unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(result.value.has_paired_indexed_edges().unwrap());
                assert!(result.value.positions.contains(&hyperlattice::Point3::new(
                    (-1).into(),
                    1.into(),
                    1.into()
                )));
            }
        }
    }
}

/// A square with two axis vertices needs two single positions and two
/// full rows. Each off-axis vertex contributes two triangles per interval.
/// Refuse each modeling buffer separately, then retry the same input.
#[cfg(feature = "curve")]
#[test]
fn revolution_profile_and_wall_refusals_preserve_count_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hypercurve::Contour2;
    use hyperlattice::Point3;
    use std::alloc::Layout;

    let square = curve::square(2, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let angle = Real::from(360);
    let samples = Layout::array::<(Real, Real)>(13).unwrap();
    let walls = Layout::array::<hypermesh::Triangle>(52).unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            let run = || revolve(&square, angle.clone(), 13, policy);
            let expected = run().unwrap();
            assert_eq!(expected.certainty, GeometryCertainty::Certified);
            assert_eq!(expected.value.positions.len(), 28);
            assert_eq!(expected.value.triangles.len(), 52);
            assert!(expected.value.has_paired_indexed_edges().unwrap());
            for (layout, skip, elements) in [
                (Layout::array::<(Contour2, Vec<Contour2>)>(1).unwrap(), 0, 1),
                (Layout::array::<hyperreal::RealSign>(4).unwrap(), 0, 4),
                (Layout::array::<(&Contour2, bool)>(1).unwrap(), 0, 1),
                (Layout::array::<hyperlimit::Point2>(4).unwrap(), 0, 4),
                (Layout::array::<Point3>(28).unwrap(), 0, 28),
                // The angle table can have the same layout as the face buffer.
                (walls, usize::from(samples == walls), 52),
            ] {
                let error = refuse(Some(layout), skip, run).unwrap_err();
                assert_eq!(error, ValidationError::AllocationFailed { elements });
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                let retry = run().unwrap();
                assert_eq!(retry.certainty, expected.certainty);
                assert_eq!(retry.value, expected.value);
                assert_eq!(
                    retry.value.construction_evidence(),
                    expected.value.construction_evidence()
                );
            }
        }
    }
}

/// A complete turn previously allocated one index per sample even on
/// the axis. Watch that specific layout and separately refuse the native
/// position interner after the wall buffers have been populated.
#[cfg(feature = "curve")]
#[test]
fn revolution_implicit_rows_keep_validation_errors_typed() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let square = curve::square(2, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let angle = Real::from(360);
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let run = |segments| curve::revolve(&square, angle.clone(), segments, policy);
        let row = Layout::array::<usize>(17).unwrap();
        let (result, refused) = test_allocation::try_refuse(Some(row), 0, || run(17));
        assert_eq!(refused, None);
        let result = result.unwrap();
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        assert_eq!(result.value.positions.len(), 36);
        assert_eq!(result.value.triangles.len(), 68);

        let index = Layout::array::<usize>(28).unwrap();
        let error = refuse(Some(index), 0, || run(13)).unwrap_err();
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            matches!(
                error,
                ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
                    operation: "point interning",
                    ..
                })
            ),
            "{error:?}"
        );
        let retry = run(13).unwrap();
        assert_eq!(retry.certainty, GeometryCertainty::Certified);
        assert!(retry.value.has_paired_indexed_edges().unwrap());
    }
}

/// Both angular lattices need sixteen pairs. Refuse just that table and
/// retry the original profile, retaining its start vertex and closed surface.
#[cfg(feature = "curve")]
#[test]
fn revolution_angular_table_refusal_preserves_count_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let square = curve::square(2, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let layout = Layout::array::<(Real, Real)>(16).unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            for (angle, segments) in [(360, 16), (-225, 15)] {
                let run = || revolve(&square, Real::from(angle), segments, policy);
                let error = refuse(Some(layout), 0, run).unwrap_err();
                assert!(matches!(
                    error,
                    ValidationError::AllocationFailed { elements: 16 }
                ));
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                let result = run().unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(result.value.has_paired_indexed_edges().unwrap());
                assert!(result.value.positions.contains(&hyperlattice::Point3::new(
                    2.into(),
                    2.into(),
                    0.into()
                )));
            }
        }
    }
}

/// A canonical empty input has no angular rows. Keep angle, segment and
/// platform checks ahead of the shortcut and the original construction history.
#[cfg(feature = "curve")]
#[test]
fn empty_revolution_validates_without_allocating_angular_samples() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use std::alloc::Layout;

    let empty = curve::empty();
    let layout = Layout::array::<(Real, Real)>(16).unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            let run = |angle, segments| revolve(&empty, Real::from(angle), segments, policy);
            for (angle, segments) in [(720, 16), (-225, 15)] {
                let (result, refused) =
                    test_allocation::try_refuse(Some(layout), 0, || run(angle, segments));
                assert_eq!(refused, None);
                let result = result.unwrap();
                assert_eq!(result.certainty, GeometryCertainty::Certified);
                assert!(
                    result.value.positions.is_empty() && result.value.triangles.is_empty()
                );
                assert_eq!(
                    result.value.construction_evidence(),
                    hypermesh::ConstructionEvidence::UNTRACKED
                );
            }
            assert!(matches!(run(0, 16), Err(ValidationError::InvalidArguments)));
            assert!(matches!(run(450, 16), Err(ValidationError::InvalidArguments)));
            assert!(matches!(
                run(360, 2),
                Err(ValidationError::FieldLessThan {
                    name: "segments",
                    min: 3
                })
            ));
            assert!(matches!(
                run(90, usize::MAX),
                Err(ValidationError::InvalidArguments)
            ));
            assert!(matches!(
                run(360, usize::MAX),
                Err(ValidationError::CapacityOverflow)
            ));
        }
    }
}

/// Only the two angle predicates should run for a rational partial turn.
/// Even when sampling would use many distinct expressions, none are needed.
#[cfg(all(feature = "curve", feature = "dispatch-trace"))]
#[test]
fn empty_revolution_dispatch_stops_after_angle_validation() {
    use csgrs::{GeometryContext, Real, curve};
    use hyperreal::dispatch_trace as trace;

    let empty = curve::empty();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for revolve in [curve::revolve, curve::revolve_solid] {
            trace::reset();
            trace::with_recording(|| revolve(&empty, Real::from(270), 128, policy)).unwrap();
            let rows = trace::take_trace();
            assert_eq!(rows.operation_count("hyperlimit", "compare_reals"), 1);
            assert_eq!(
                rows.operation_count("hyperlimit", "resolve_real_sign_direct"),
                1
            );
            assert_eq!(rows.operation_count("computable", "constructor"), 0);
        }
    }
}

/// Compare the warm decision counts on integer rings with the original
/// trace. A changed incidence check must not change the predicate sequence.
#[cfg(feature = "dispatch-trace")]
fn check_earcut_trace<T>(run: impl FnOnce() -> hypertri::Result<T>, counts: [u64; 3]) {
    use hyperreal::dispatch_trace as trace;
    trace::reset();
    trace::with_recording(run).unwrap();
    let rows = trace::take_trace();
    assert_eq!(
        [
            rows.path_count("hyperlimit", "compare_reals", "exact-rational"),
            rows.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            rows.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
        ],
        counts
    );
    assert_eq!(
        rows.layer_count("hyperlimit"),
        counts.into_iter().sum::<u64>()
    );
}

/// Deny one Earcut buffer, then require the same exact indices, diagnostics
/// and certainty when the original coordinates are used again.
fn refuse_earcut_buffer<T: std::fmt::Debug + PartialEq>(
    run: impl Fn() -> hypertri::Result<T>,
    expected: &T,
    layout: std::alloc::Layout,
    skip: usize,
    stage: &str,
) {
    let failure = refuse(Some(layout), skip, &run).unwrap_err();
    let hypertri::Error::ReservationFailed { operation, .. } = &failure else {
        panic!("unexpected Earcut failure {failure}");
    };
    assert_eq!(*operation, stage);
    let wrapper = ValidationError::from(failure);
    assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
    assert!(
        std::error::Error::source(&wrapper)
            .unwrap()
            .source()
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
    assert_eq!(&run().unwrap(), expected);
}

/// A collinear input edge needs two splits after normalization.
/// Refuse both the growing work stack and the completed triples.
#[test]
fn earcut_split_storage_retries() {
    use hypertri::{Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext};
    use std::alloc::Layout;

    let points =
        [(0, 0), (1, 0), (2, 0), (3, 0), (0, 3)].map(|(x, y)| Point2::new(x.into(), y.into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        let run = || hypertri::earcut_report(&context, &points, &[]);
        let expected = run().unwrap();
        #[cfg(feature = "dispatch-trace")]
        check_earcut_trace(run, [26, 23, 11]);
        assert_eq!(expected.certainty, TriangulationCertainty::Certified);
        assert_eq!(expected.value.triangles, [0, 1, 4, 1, 2, 4, 2, 3, 4]);
        assert_eq!(expected.value.diagnostics.emitted_triangles, 1);
        for (length, skip, stage) in [
            (5, 0, "open polygon ring"),
            (3, 0, "clip polygon ears"),
            (3, 1, "collect conforming triangles"),
            // The incidence table for one triangle also takes six words.
            (6, 0, "count triangle edges"),
            (6, 1, "split triangle edges"),
            (6, 2, "collect conforming triangles"),
            (12, 0, "collect conforming triangles"),
        ] {
            refuse_earcut_buffer(
                run,
                &expected,
                Layout::array::<usize>(length).unwrap(),
                skip,
                stage,
            );
        }
    }
}

/// The rectangular fast path must check the exterior and hole together.
/// A storage failure during that check cannot fall through to ordinary clipping.
#[test]
fn earcut_annulus_storage_retries() {
    use hypertri::{Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext};
    use std::alloc::Layout;

    let points = [
        (0, 0),
        (8, 0),
        (8, 6),
        (0, 6),
        (2, 2),
        (2, 4),
        (6, 4),
        (6, 2),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        let run = || hypertri::earcut_report(&context, &points, &[4]);
        let expected = run().unwrap();
        #[cfg(feature = "dispatch-trace")]
        check_earcut_trace(run, [42, 8, 0]);
        assert_eq!(expected.certainty, TriangulationCertainty::Certified);
        assert_eq!(expected.value.diagnostics.ear_tests, 0);
        assert_eq!(
            expected.value.triangles,
            [
                0, 1, 7, 0, 7, 4, 1, 2, 6, 1, 6, 7, 2, 3, 5, 2, 5, 6, 3, 0, 4, 3, 4, 5
            ]
        );
        for (layout, stage) in [
            (
                Layout::new::<hypertri::polygon::RingRange>(),
                "partition polygon holes",
            ),
            (Layout::new::<Vec<usize>>(), "normalize polygon holes"),
            (
                Layout::array::<usize>(24).unwrap(),
                "triangulate rectangular annulus",
            ),
            (
                Layout::array::<(usize, usize)>(24).unwrap(),
                "count triangle edges",
            ),
        ] {
            refuse_earcut_buffer(run, &expected, layout, 0, stage);
        }
    }
}

/// The ninth site splits a side of the exterior. It rules out the rectangle
/// shortcut and requires boundary checks both before and after bridging.
#[test]
fn earcut_bridge_storage_retries() {
    use hypertri::{Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext};
    use std::alloc::Layout;
    let points = [
        (0, 0),
        (4, 0),
        (8, 0),
        (8, 6),
        (0, 6),
        (2, 2),
        (2, 4),
        (6, 4),
        (6, 2),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        let run = || hypertri::earcut_report(&context, &points, &[5]);
        let expected = run().unwrap();
        #[cfg(feature = "dispatch-trace")]
        check_earcut_trace(run, [212, 257, 12]);
        assert_eq!(expected.certainty, TriangulationCertainty::Certified);
        assert_eq!(expected.value.diagnostics.ear_tests, 10);
        assert_eq!(
            expected.value.triangles,
            [
                7, 8, 3, 3, 4, 7, 8, 2, 3, 0, 1, 8, 1, 2, 8, 8, 5, 0, 4, 6, 7, 4, 5, 6, 4, 0,
                5
            ]
        );
        let boundary = Layout::array::<(usize, usize)>(points.len()).unwrap();
        for skip in [0, 1] {
            refuse_earcut_buffer(run, &expected, boundary, skip, "index polygon boundary");
        }
        refuse_earcut_buffer(
            run,
            &expected,
            Layout::array::<usize>(10).unwrap(),
            0,
            "bridge polygon hole",
        );
    }
}

/// Require checked directed edges for a clockwise ring whose collinear
/// sites survive both clipping strategies.
#[test]
fn earcut_directed_storage_retries() {
    use hypertri::{
        Point2, PredicatePolicy, Sign, TriangulationCertainty, TriangulationContext,
    };
    use std::alloc::Layout;
    let points =
        [(0, 3), (3, 0), (2, 0), (1, 0), (0, 0)].map(|(x, y)| Point2::new(x.into(), y.into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        for prefer_apex in [false, true] {
            let run = || {
                if prefer_apex {
                    hypertri::triangulate_simple_ring_around(&context, &points, 0)
                } else {
                    hypertri::triangulate_simple_ring(&context, &points)
                }
            };
            let expected = run().unwrap();
            #[cfg(feature = "dispatch-trace")]
            check_earcut_trace(
                run,
                if prefer_apex {
                    [93, 31, 25]
                } else {
                    [106, 44, 33]
                },
            );
            assert_eq!(expected.certainty, TriangulationCertainty::Certified);
            assert_eq!(expected.value.winding, Sign::Negative);
            assert_eq!(
                expected.value.triangles,
                if prefer_apex {
                    [2, 0, 1, 3, 0, 2, 4, 0, 3]
                } else {
                    [4, 0, 3, 3, 0, 2, 2, 0, 1]
                }
            );
            refuse_earcut_buffer(
                run,
                &expected,
                Layout::array::<((usize, usize), usize)>(9).unwrap(),
                0,
                "check directed ring edges",
            );
        }
    }
}

/// The normalized split triangle used to allocate six borrowed product
/// pairs. Also deny the first allocation on a long walk with many live
/// products, repeated closure, cancellation and reversed traversal.
#[test]
fn rational_ring_area_borrows_coordinates_and_products() {
    use hyperlimit::{Certainty, Escalation, Point2, PredicateOutcome, PredicatePolicy, Sign};
    let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let mut long: Vec<_> = (1..=129).map(|i| p(i, 1)).collect();
    long.extend([p(1, 130), p(1, 1)]);
    let triangle = [p(0, 0), p(3, 0), p(0, 3)];
    let line = [p(1, 1), p(2, 2), p(3, 3)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (ring, forward, backward) in [
            (&triangle[..], Sign::Positive, Sign::Negative),
            (&long, Sign::Positive, Sign::Negative),
            (&line, Sign::Zero, Sign::Zero),
        ] {
            let ids: Vec<_> = (0..ring.len()).rev().collect();
            let run = || {
                [
                    hyperlimit::RingView::direct(ring).area_sign(policy),
                    hyperlimit::RingView::indexed(ring, &ids)
                        .unwrap()
                        .area_sign(policy),
                ]
            };
            let expected = [forward, backward].map(|sign| {
                PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact)
            });
            let (outcomes, refused) = test_allocation::try_refuse(None, 0, run);
            assert!(refused.is_none());
            assert_eq!(outcomes, expected);
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                assert_eq!(trace::with_recording(run), expected);
                let rows = trace::take_trace();
                let path = if ring == triangle {
                    "single-term-product"
                } else {
                    "word-sized"
                };
                assert_eq!(
                    rows.path_count("rational", "product_sum_ordering_slice", path),
                    2
                );
                assert_eq!(rows.layer_count("rational"), 2);
            }
        }
    }
}

/// A bad index preempts even the short-ring rule. Once scalar subtraction
/// has initialized, area and turn summaries can share the closed triangle
/// without allocating a copy of its vertex references.
#[test]
fn ring_summaries_validate_indices_before_reading_coordinates() {
    use hyperlimit::{
        Escalation, Point2, PredicateOutcome, PredicatePolicy, RingConvexity, Sign,
    };
    let points = [(0, 0), (3, 0), (0, 3)].map(|(x, y)| Point2::new(x.into(), y.into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            hyperlimit::RingView::indexed(&points, &[0, 2, 1, 0])
                .unwrap()
                .report(policy)
        };
        let _ = &points[0].y - &points[1].x;
        let (report, refused) = test_allocation::try_refuse(None, 0, run);
        assert!(refused.is_none());
        assert_eq!(report, run());
        assert_eq!(report.vertex_count, 4);
        assert_eq!(report.known_degenerate_edges, 1);
        assert_eq!(report.known_axis_aligned_edges, 2);
        assert_eq!(report.unknown_edge_zero_status, 0);
        assert_eq!(
            report.signed_area,
            PredicateOutcome::decided(
                Sign::Negative,
                hyperlimit::Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            report.convexity,
            PredicateOutcome::decided(
                RingConvexity::LocallyConvex,
                hyperlimit::Certainty::Exact,
                Escalation::Exact
            )
        );
        for ids in [&[0, 3][..], &[0, 1, 2, 0, 3]] {
            let (invalid, refused) = test_allocation::try_refuse(None, 0, || {
                hyperlimit::RingView::indexed(&points, ids).err()
            });
            assert!(refused.is_none());
            assert_eq!(
                invalid,
                Some(hyperlimit::error::RingIndexError {
                    position: ids.len() - 1,
                    index: 3,
                    vertex_count: points.len()
                })
            );
        }
    }
}

/// Earcut checks bridge midpoints through the indexed predicate. A location
/// query on this small integer ring needs neither copied references nor an
/// edge report. The final invalid index must precede any boundary shortcut.
#[test]
fn even_odd_location_borrows_the_ring_and_keeps_the_receipt() {
    use hyperlimit::{Point2, PredicateOutcome, PredicatePolicy, RingPointLocation};
    let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let ring = [p(0, 0), p(6, 0), p(6, 4), p(0, 4), p(0, 0)];
    let ids = [0, 1, 2, 3, 4];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (q, location) in [
            (p(2, 1), RingPointLocation::Inside),
            (p(6, 1), RingPointLocation::Boundary),
            (p(7, 3), RingPointLocation::Outside),
        ] {
            let report = hyperlimit::RingView::indexed(&ring, &ids)
                .unwrap()
                .even_odd_report(&q, policy);
            let PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } = report
            else {
                panic!("integer ring must be decided")
            };
            assert_eq!(value.location, location);
            assert_eq!(
                value.replay(
                    hyperlimit::RingView::indexed(&ring, &ids).unwrap(),
                    &q,
                    policy
                ),
                PredicateOutcome::decided(Ok(()), certainty, stage)
            );
            let (results, refused) = test_allocation::try_refuse(None, 0, || {
                [
                    hyperlimit::RingView::direct(&ring).locate_even_odd(&q, policy),
                    hyperlimit::RingView::indexed(&ring, &ids)
                        .unwrap()
                        .locate_even_odd(&q, policy),
                ]
            });
            assert!(refused.is_none());
            for outcome in results {
                assert_eq!(outcome, PredicateOutcome::decided(location, certainty, stage));
            }
            let (inside, refused) = test_allocation::try_refuse(None, 0, || {
                hyperlimit::RingView::indexed(&ring, &ids)
                    .unwrap()
                    .contains_even_odd(&q, policy)
            });
            assert!(refused.is_none());
            assert_eq!(
                inside,
                PredicateOutcome::decided(location.is_inside_or_boundary(), certainty, stage)
            );
        }
        let invalid = [0, 1, 2, 3, 5];
        assert_eq!(
            hyperlimit::RingView::indexed(&ring, &invalid).err(),
            Some(hyperlimit::error::RingIndexError {
                position: 4,
                index: 5,
                vertex_count: ring.len()
            })
        );
    }
}

/// The second bridge tests membership in the first ten-site spliced
/// walk. A Boolean query previously allocated ten edge reports and aborted
/// on refusal. Neither predicate policy should request that array.
#[test]
fn earcut_two_holes_skip_unused_edge_reports() {
    use hypertri::{Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext};
    let points = [
        (0, 0),
        (12, 0),
        (12, 8),
        (0, 8),
        (1, 1),
        (1, 3),
        (3, 3),
        (3, 1),
        (8, 5),
        (8, 7),
        (10, 7),
        (10, 5),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    let reports = std::alloc::Layout::array::<hyperlimit::RingEvenOddEdgeReport>(10).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        let run = || hypertri::earcut_report(&context, &points, &[4, 8]);
        let (result, refused) = test_allocation::try_refuse(Some(reports), 0, run);
        assert!(refused.is_none());
        let outcome = result.unwrap();
        assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
        assert_eq!(
            outcome.value.triangles,
            [
                3, 0, 4, 3, 4, 5, 3, 5, 6, 3, 6, 8, 3, 8, 9, 3, 9, 10, 11, 8, 6, 11, 6, 7, 7,
                4, 0, 7, 0, 1, 2, 3, 10, 2, 10, 11, 11, 7, 1, 11, 1, 2
            ]
        );
        #[cfg(feature = "dispatch-trace")]
        check_earcut_trace(run, [528, 233, 25]);
    }
}

/// For the three ordered planes the determinants are -10, -11 and 8.
/// Short projected walks and a long integer walk also need no vertex buffer.
#[test]
fn projected_area_borrows_coordinates_in_plane_order() {
    use hyperlimit::{
        Certainty, CoplanarProjection::*, Escalation, Point3, PredicateOutcome,
        PredicatePolicy, Sign,
    };
    let p = |x: i32, y: i32, z: i32| Point3::new(x.into(), y.into(), z.into());
    let triangle = [p(0, 0, 0), p(1, 2, 3), p(4, -2, 1)];
    let mut reversed = triangle.clone();
    reversed.reverse();
    let mut long: Vec<_> = (0..129).map(|x| p(x, 0, 0)).collect();
    long.push(p(0, 4, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (ring, plane, sign, stage) in [
            (&triangle[..2], Xy, Sign::Zero, Escalation::Structural),
            (&triangle, Xy, Sign::Negative, Escalation::Exact),
            (&triangle, Xz, Sign::Negative, Escalation::Exact),
            (&triangle, Yz, Sign::Positive, Escalation::Exact),
            (&reversed, Yz, Sign::Negative, Escalation::Exact),
            (&long, Xy, Sign::Positive, Escalation::Exact),
        ] {
            let (result, refused) = test_allocation::try_refuse(None, 0, || {
                hyperlimit::projected_polygon_area2_sign(ring, plane, policy)
            });
            assert!(refused.is_none());
            assert_eq!(
                result,
                PredicateOutcome::decided(sign, Certainty::Exact, stage)
            );
        }
    }
}

/// Refuse the product pairs for a triangle whose doubled area is
/// pi - 103993/33102. Retry the same coordinates through each consumer.
#[test]
fn symbolic_area_refusal_survives_triangulation_and_modeling() {
    use hyperlimit::{
        Certainty, CoplanarProjection, Escalation, Point2, Point3, PredicateOutcome,
        PredicatePolicy, PredicateRefinement, RefinementNeed, Sign,
    };
    use hyperreal::{Rational, Real};
    let triangle = [
        Point2::new(0.into(), 0.into()),
        Point2::new(Real::pi(), 1.into()),
        Point2::new(
            Real::new(Rational::fraction(103993, 33102).unwrap()),
            1.into(),
        ),
    ];
    let xyz = triangle
        .each_ref()
        .map(|p| Point3::new(p.x.clone(), p.y.clone(), Real::zero()));
    let layout = std::alloc::Layout::array::<[Real; 2]>(3).unwrap();
    let request = PredicateRefinement {
        needed: RefinementNeed::StorageUnavailable,
        stage: Escalation::Undecided,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let direct = || hyperlimit::RingView::direct(&triangle).area_sign(policy);
        let indexed = || {
            hyperlimit::RingView::indexed(&triangle, &[0, 1, 2])
                .unwrap()
                .area_sign(policy)
        };
        let projected =
            || hyperlimit::projected_polygon_area2_sign(&xyz, CoplanarProjection::Xy, policy);
        for run in [
            &direct as &dyn Fn() -> PredicateOutcome<Sign>,
            &indexed,
            &projected,
        ] {
            assert_eq!(
                refuse(Some(layout), 0, run),
                PredicateOutcome::unknown(request.needed, request.stage)
            );
            assert_eq!(
                run(),
                PredicateOutcome::decided(
                    Sign::Positive,
                    Certainty::Exact,
                    Escalation::Refined
                )
            );
        }
        // Turn determinants have the same positive sign as the area.
        // Refusing only the area buffer must leave their own receipt intact.
        for view in [
            hyperlimit::RingView::direct(&triangle),
            hyperlimit::RingView::indexed(&triangle, &[0, 1, 2]).unwrap(),
        ] {
            let report = || view.report(policy);
            let refused = refuse(Some(layout), 0, report);
            assert_eq!(
                refused.signed_area,
                PredicateOutcome::unknown(request.needed, request.stage)
            );
            assert_eq!(
                refused.convexity,
                PredicateOutcome::decided(
                    hyperlimit::RingConvexity::LocallyConvex,
                    Certainty::Exact,
                    Escalation::Refined,
                )
            );
            let retry = report();
            assert_eq!(retry.signed_area, direct());
            assert_eq!(
                retry,
                hyperlimit::Ring2Report {
                    signed_area: direct(),
                    ..refused
                }
            );
        }
        // Repeating the origin adds zero wedges. Use a distinct length
        // so neither former filter table aliases scalar scratch space.
        let mut extended = triangle.to_vec();
        extended.resize(67, triangle[0].clone());
        let terms = 2 * extended.len();
        let sum = || hyperlimit::RingView::direct(&extended).area_sign(policy);
        let expected_sign = direct();
        assert_eq!(sum(), expected_sign);
        for scratch in [
            std::alloc::Layout::array::<(&Real, Sign)>(terms).unwrap(),
            std::alloc::Layout::array::<Sign>(terms).unwrap(),
        ] {
            let (outcome, refused) = test_allocation::try_refuse(Some(scratch), 0, sum);
            assert!(refused.is_none());
            assert_eq!(outcome, expected_sign);
        }
        let context = hypertri::TriangulationContext::new(policy);
        let run = || hypertri::earcut_report(&context, &triangle, &[]);
        let expected = run().unwrap();
        assert_eq!(expected.value.triangles, [0, 1, 2]);
        assert_eq!(
            expected.certainty,
            hypertri::TriangulationCertainty::Certified
        );
        let error = refuse(Some(layout), 0, run).unwrap_err();
        assert_eq!(
            error,
            hypertri::Error::PredicateUndecided {
                predicate: "RingView::area_sign",
                refinement: Some(request)
            }
        );
        let wrapper = ValidationError::from(error);
        assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
        assert_eq!(
            std::error::Error::source(&wrapper)
                .unwrap()
                .source()
                .unwrap()
                .downcast_ref(),
            Some(&request)
        );
        let mesh = hypermesh::HypermeshError::PredicateUndecided {
            predicate: "RingView::area_sign",
            refinement: Some(request),
        };
        assert_eq!(
            ValidationError::from(mesh).kind(),
            ValidationErrorKind::ResourceUnavailable
        );
        assert_eq!(run().unwrap(), expected);
    }
}

/// The full and prefix producers reserve one buffer each. A checked
/// replay of these integer decisions needs no second allocation.
#[test]
fn refused_edge_reports_retry_and_replay_without_a_copy() {
    use hyperlimit::{
        Escalation, Point2, PredicateOutcome, PredicatePolicy, RefinementNeed,
        RingEvenOddReport,
    };
    let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let ring = [p(0, 0), p(4, 0), p(4, 4), p(0, 4)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (query, length) in [(p(2, 2), 4), (p(2, 0), 1)] {
            let direct =
                || hyperlimit::RingView::direct(&ring).even_odd_report(&query, policy);
            let indexed = || {
                hyperlimit::RingView::indexed(&ring, &[0, 1, 2, 3])
                    .unwrap()
                    .even_odd_report(&query, policy)
            };
            let expected = direct();
            for run in [
                &direct as &dyn Fn() -> PredicateOutcome<RingEvenOddReport>,
                &indexed,
            ] {
                assert_eq!(
                    refuse(None, 0, run),
                    PredicateOutcome::unknown(
                        RefinementNeed::StorageUnavailable,
                        Escalation::Undecided
                    )
                );
                assert_eq!(run(), expected);
            }
            let report = expected.value().unwrap();
            assert_eq!(report.edges.len(), length);
            let (results, refused) = test_allocation::try_refuse(None, 0, || {
                [
                    hyperlimit::RingView::direct(&ring),
                    hyperlimit::RingView::indexed(&ring, &[0, 1, 2, 3]).unwrap(),
                ]
                .map(|view| report.replay(view, &query, policy))
            });
            assert!(refused.is_none());
            assert_eq!(
                results,
                [PredicateOutcome::decided(
                    Ok(()),
                    hyperlimit::Certainty::Exact,
                    Escalation::Exact
                ); 2]
            );
        }
        let run = |ids: &[usize]| {
            hyperlimit::RingView::indexed(&ring, ids)
                .map(|view| view.even_odd_report(&ring[0], policy))
        };
        let ((short, invalid), refused) =
            test_allocation::try_refuse(None, 0, || (run(&[0, 1]), run(&[0, 1, 2, 4])));
        assert!(refused.is_none());
        assert!(short.unwrap().value().unwrap().edges.is_empty());
        assert_eq!(
            invalid,
            Err(hyperlimit::error::RingIndexError {
                position: 3,
                index: 4,
                vertex_count: 4
            })
        );
    }
}

/// The wide square's bottom edge is stretched to M = (2^63 − 1)^4.
/// Its two live shoelace products give 4M + 16. The previous wide
/// fallback reserved four slots for signs, factor pairs and denominator
/// digits, even on this walk. Deny that layout across all four callers.
#[test]
fn wide_area_and_earcut_do_not_retain_a_product_table() {
    use hyperlimit::{
        Certainty, CoplanarProjection, Escalation, Point2, Point3, PredicateOutcome,
        PredicatePolicy, Sign,
    };
    use hyperreal::{Rational, Real};
    let wide = Rational::new(i64::MAX).powi(4.into()).unwrap();
    let ring = [
        Point2::new(0.into(), 0.into()),
        Point2::new(Real::new(wide), 0.into()),
        Point2::new(4.into(), 4.into()),
        Point2::new(0.into(), 4.into()),
    ];
    let xyz = ring
        .each_ref()
        .map(|p| Point3::new(p.x.clone(), p.y.clone(), Real::zero()));
    let table = std::alloc::Layout::array::<(Sign, [&Rational; 2], Vec<usize>)>(4).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let areas = || {
            [
                hyperlimit::RingView::direct(&ring).area_sign(policy),
                hyperlimit::RingView::indexed(&ring, &[3, 2, 1, 0])
                    .unwrap()
                    .area_sign(policy),
                hyperlimit::projected_polygon_area2_sign(&xyz, CoplanarProjection::Xy, policy),
            ]
        };
        let expected = [Sign::Positive, Sign::Negative, Sign::Positive]
            .map(|sign| PredicateOutcome::decided(sign, Certainty::Exact, Escalation::Exact));
        let (results, refused) = test_allocation::try_refuse(Some(table), 0, areas);
        assert!(refused.is_none());
        assert_eq!(results, expected);
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(trace::with_recording(areas), expected);
            let rows = trace::take_trace();
            assert_eq!(
                rows.path_count(
                    "rational",
                    "product_sum_ordering_slice",
                    "arbitrary-precision"
                ),
                3
            );
            assert_eq!(rows.path_count("rational_algorithm", "gcd", "binary-word"), 6);
            assert_eq!(rows.layer_count("rational"), 3);
            assert_eq!(rows.layer_count("rational_algorithm"), 6);
        }
        let context = hypertri::TriangulationContext::new(policy);
        let triangulate = || hypertri::earcut_report(&context, &ring, &[]);
        let expected = triangulate().unwrap();
        assert_eq!(expected.value.triangles, [3, 0, 1, 1, 2, 3]);
        assert_eq!(
            expected.certainty,
            hypertri::TriangulationCertainty::Certified
        );
        let (result, refused) = test_allocation::try_refuse(Some(table), 0, triangulate);
        assert!(refused.is_none());
        assert_eq!(result.unwrap(), expected);
    }
}

/// Native segment construction, the single material slot and the
/// strict cache key each have their own reservation. Rejecting any
/// one must leave the caller free to retry the identical pentagon.
#[cfg(feature = "curve")]
#[test]
fn ring_admission_storage_preserves_the_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hypercurve::{BulgeVertex2, Contour2, Segment2};
    use std::alloc::Layout;

    let pentagon = |w| [[0, 0], [w, 0], [w, 1], [2, 3], [0, 1]].map(|p| p.map(Real::from));
    let rows = pentagon(4);
    let run = || curve::polygon(&rows, GeometryContext::STRICT);
    let key = Layout::array::<[Real; 2]>(rows.len()).unwrap();
    for (layout, expected) in [
        (
            Layout::array::<BulgeVertex2>(rows.len()).unwrap(),
            ValidationError::Curve(CurveError::StorageUnavailable),
        ),
        (
            Layout::array::<Segment2>(rows.len()).unwrap(),
            ValidationError::Curve(CurveError::StorageUnavailable),
        ),
        (
            Layout::new::<Contour2>(),
            ValidationError::AllocationFailed { elements: 1 },
        ),
        (
            key,
            ValidationError::AllocationFailed {
                elements: rows.len(),
            },
        ),
    ] {
        let error = refuse(Some(layout), 0, run).unwrap_err();
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert_eq!(error, expected);
    }
    let result = run().unwrap();
    assert_eq!(result.certainty, GeometryCertainty::Certified);
    assert_eq!(result.value.filled_area().unwrap(), Some(Real::from(8)));
    // Fill the remaining slots. A refused key must not remove the
    // oldest proof. The next successful insertion must evict it.
    for width in 5..68 {
        let shape = curve::polygon(&pentagon(width), csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert_eq!(shape.filled_area().unwrap(), Some(Real::from(2 * width)));
    }
    let next = pentagon(68);
    let insert = || {
        curve::polygon(&next, csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
    };
    let failed_key = ValidationError::AllocationFailed {
        elements: rows.len(),
    };
    assert_eq!(refuse(Some(key), 0, insert).unwrap_err(), failed_key);
    let (hit, denied) = test_allocation::try_refuse(Some(key), 0, run);
    assert!(denied.is_none());
    assert_eq!(hit.unwrap(), result);
    assert_eq!(
        insert().unwrap().filled_area().unwrap(),
        Some(Real::from(136))
    );
    assert_eq!(refuse(Some(key), 0, run).unwrap_err(), failed_key);
}

/// Keep the decision counts on the same cold pentagon through direct
/// import, finite export and fitted profile recovery. Approximate goes
/// first so neither construction can reuse a strict ring cache entry.
#[cfg(all(feature = "curve", feature = "dispatch-trace"))]
#[test]
fn ring_recovery_dispatch() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hypercurve::{
        Contour2, CurveCertainty, CurveRegion2, CurveString2, FiniteProjectionOptions, Point2,
        PolylineReconstructionOptions, PredicatePolicy, evaluate_under,
    };
    use hyperreal::dispatch_trace as trace;

    let coords = [[0, 0], [4, 0], [4, 1], [2, 3], [0, 1]];
    let rows = coords.map(|p| p.map(Real::from));
    let check = |limit, admissions| {
        let counts = trace::take_trace();
        let sides = counts.path_count(
            "hypercurve",
            "algebraic-chord-side-kernel",
            "unscaled-rational-side",
        );
        assert_eq!(sides, 4);
        assert_eq!(
            counts.path_count("hypercurve", "line-endpoint-admission", "distinct-rational"),
            admissions
        );
        // Four of the same seventeen orientations now finish in the
        // checked support determinant. Pin the remaining paths separately.
        assert_eq!(counts.layer_count("hypercurve"), 14 + sides + admissions);
        assert_eq!(counts.layer_count("hyperlimit") + sides, limit);
        assert_eq!(counts.operation_count("hyperlimit", "orient2d"), 13);
        assert_eq!(counts.operation_count("hyperlimit", "orient2d") + sides, 17);
        assert_eq!(
            counts.path_count("hypercurve", "regularization-successor", "forced-bijection"),
            5
        );
    };
    for (policy, context) in [
        (
            PredicatePolicy::APPROXIMATE_512,
            GeometryContext::APPROXIMATE_512,
        ),
        (PredicatePolicy::STRICT, GeometryContext::STRICT),
    ] {
        trace::reset();
        let result = trace::with_recording(|| curve::polygon(&rows, context)).unwrap();
        check(23, 31);
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        assert_eq!(result.value.filled_area().unwrap(), Some(Real::from(8)));
        trace::reset();
        let replay = trace::with_recording(|| {
            evaluate_under(policy, || {
                let finite = coords.map(|p| p.map(f64::from));
                let path = CurveString2::from_finite_point_iter(finite).unwrap();
                assert_eq!(
                    path,
                    CurveString2::from_real_point_iter(rows.clone()).unwrap()
                );
                let ring = Contour2::from_finite_ring(&finite).unwrap();
                assert_eq!(ring, Contour2::from_real_ring(&rows).unwrap());
                let points = coords.map(|[x, y]| Point2::from_values(x, y));
                let fit = PolylineReconstructionOptions::DEFAULT;
                assert_eq!(
                    Contour2::reconstruct_from_closed_polyline(&points, fit).unwrap(),
                    ring
                );
                let profiles = result
                    .value
                    .project_to_finite_profiles(
                        &FiniteProjectionOptions::try_new(0.01).unwrap(),
                    )
                    .unwrap();
                let region =
                    CurveRegion2::recover_from_finite_profiles(&profiles, fit).unwrap();
                assert_eq!(region.filled_area().unwrap(), Some(Real::from(8)));
                let boundaries = region.boundary_profiles().unwrap();
                assert_eq!(boundaries.len(), 1);
                let (contour, holes) = boundaries[0].linear_contours().unwrap().unwrap();
                assert!(holes.is_empty());
                assert_eq!(contour.segments().len(), 5);
                assert_eq!(contour.segments(), ring.segments());
            })
        });
        assert_eq!(replay.certainty(), CurveCertainty::Certified);
        check(24, 63);
    }
}

/// Deny the actual public request, control and owner allocations. Each
/// attempt uses a cold edit cache. Retry on that same source, and check
/// that insertion no longer duplicates its single-scalar request.
/// Deny every request of insertion, inverse blending and subdivision
/// and check exact recovery.
#[test]
fn nurbs_edits_recover_from_storage_refusal() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, NurbsCurve2,
        Point2, Real,
    };
    use std::alloc::Layout;
    let controls = || {
        vec![
            Point2::from_values(0, 0),
            Point2::from_values(2, 4),
            Point2::from_values(4, 0),
        ]
    };
    let knots = || [0, 0, 0, 2, 2, 2].map(Real::from).to_vec();
    let source =
        || NurbsCurve2::try_new(2, controls(), vec![Real::one(); 3], knots()).unwrap();
    // Measure the owner after the homogeneous net on this target.
    let _ = source();
    let net = controls();
    let weights = vec![Real::one(); 3];
    let chart = knots();
    let (failed, owner) =
        test_allocation::try_refuse(None, 1, || NurbsCurve2::try_new(2, net, weights, chart));
    assert!(
        matches!(failed,Err(ExactCurveError::Blocked(b)) if b.operation()==CurveOperation2::Construction && b.reason()==UncertaintyReason::StorageUnavailable)
    );
    let owner = owner.unwrap();
    let single = Layout::new::<Real>();
    let row = Layout::array::<HomogeneousControl2>(3).unwrap();
    let targeted = [
        (CurveOperation2::KnotInsertion, single, 1),
        (CurveOperation2::KnotInsertion, owner, 1),
        (
            CurveOperation2::KnotRemoval,
            Layout::array::<Real>(7).unwrap(),
            1,
        ),
        (CurveOperation2::KnotRemoval, row, 2),
        (CurveOperation2::KnotRemoval, owner, 1),
        (
            CurveOperation2::Subdivision,
            Layout::array::<Real>(2).unwrap(),
            1,
        ),
        (CurveOperation2::Subdivision, row, 3),
        (CurveOperation2::Subdivision, owner, 3),
    ]
    .map(|(operation, layout, count)| (operation, Some(layout), count));
    // Inverse blending uses the published 3 − 1 after copying the knot
    // and control buffers. The blend factor 1/2 and the integer result 3
    // have inline slots, even on the first insertion or split.
    let all_requests = [
        (CurveOperation2::KnotInsertion, None, 7),
        (CurveOperation2::KnotRemoval, None, 8),
        (CurveOperation2::Subdivision, None, 17),
    ];
    for (operation, layout, count) in targeted.into_iter().chain(all_requests) {
        for skip in 0..=count {
            let source = source();
            let refined = (operation == CurveOperation2::KnotRemoval)
                .then(|| source.insert_knot(Real::one()).unwrap());
            let edit = || match operation {
                CurveOperation2::KnotInsertion => {
                    source.insert_knot(Real::one()).map(|curve| {
                        assert_eq!(curve.homogeneous_controls().len(), 4);
                        assert_eq!(curve.knots()[3], Real::one());
                    })
                },
                CurveOperation2::KnotRemoval => refined
                    .as_ref()
                    .unwrap()
                    .remove_knot(Real::one())
                    .map(|curve| {
                        assert_eq!(curve.unwrap(), source);
                    }),
                CurveOperation2::Subdivision => {
                    source.split_at(Real::one()).map(|(left, right)| {
                        assert_eq!(left.end(), right.start());
                        assert_eq!(
                            (left.end().x(), left.end().y()),
                            (&Real::from(2), &Real::from(2))
                        );
                    })
                },
                _ => unreachable!(),
            };
            let (result, denied) = test_allocation::try_refuse(layout, skip, edit);
            if skip == count {
                assert_eq!(denied, None);
                result.unwrap();
                break;
            }
            let denied = denied.expect("the selected request must be reached");
            if let Some(layout) = layout {
                assert_eq!(denied, layout);
            }
            let error = result.unwrap_err();
            assert_eq!(error.operation(), operation);
            assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
            assert!(
                matches!(&error, ExactCurveError::Blocked(b) if b.reason()==UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                ValidationError::from(error).kind(),
                ValidationErrorKind::ResourceUnavailable
            );
            edit().unwrap();
        }
    }
}

/// A translated chain needs one output segment per input. Refusing that
/// exact buffer leaves all original endpoints available for another attempt.
#[test]
fn similarity_segment_buffer_is_fallible() {
    use hypercurve::{CurveString2, LineSeg2, Point2, Real, Segment2, Similarity2};
    let r = Real::from;
    let map = Similarity2::try_from_real_affine(r(1), r(0), r(0), r(1), r(3), r(4)).unwrap();
    let p = |x| Point2::from_values(x, 0);
    let segments = (0..7)
        .map(|i| Segment2::Line(LineSeg2::try_new(p(i), p(i + 1)).unwrap()))
        .collect();
    let source = CurveString2::try_new(segments).unwrap();
    let layout = std::alloc::Layout::array::<Segment2>(source.segments().len()).unwrap();
    assert_eq!(
        refuse(Some(layout), 0, || source.transform_similarity(&map)),
        Err(CurveError::StorageUnavailable)
    );
    let image = source.transform_similarity(&map).unwrap();
    assert_eq!(image.segments().len(), 7);
    for (i, segment) in (0..7).zip(image.segments()) {
        assert_eq!(segment.start(), &Point2::from_values(i + 3, 4));
        assert_eq!(segment.end(), &Point2::from_values(i + 4, 4));
    }
}

/// Deny the output layout for each public edit, including a link that must
/// reverse its second operand. Retry with the same borrowed chains.
#[test]
fn curve_string_edits_refuse_segment_storage() {
    use hypercurve::{
        CurveOperation2, CurveString2, CurveStringEndpoint2::End,
        CurveStringTrimPoint2 as Cut, ExactCurveError, LineSeg2, Point2, Real, Segment2,
    };
    let p = |x| Point2::from_values(x, 0);
    let chain = |start: i32, end: i32| {
        let step = (end - start).signum();
        CurveString2::try_new(
            (0..(end - start).abs())
                .map(|i| {
                    let x = start + i * step;
                    Segment2::Line(LineSeg2::try_new(p(x), p(x + step)).unwrap())
                })
                .collect(),
        )
        .unwrap()
    };
    let a = chain(0, 3);
    let b = chain(7, 3);
    let c = chain(8, 4);
    let seven = chain(0, 7);
    let eight = chain(0, 8);
    let link = || a.link_connected_endpoints(&b);
    let bridge = || a.connect_nearest_endpoints_with_line(&c);
    let extend = || seven.extend_endpoint_to_point(End, p(9));
    let trim =
        || eight.trim_between_parameters(Cut::new(0, Real::zero()), Cut::new(7, Real::one()));
    let slots = |n| Some(std::alloc::Layout::array::<Segment2>(n).unwrap());
    for (error, operation) in [
        (
            refuse(slots(7), 0, link).unwrap_err(),
            CurveOperation2::Construction,
        ),
        (
            refuse(slots(8), 0, bridge).unwrap_err(),
            CurveOperation2::Construction,
        ),
        (
            refuse(slots(7), 0, extend).unwrap_err(),
            CurveOperation2::Construction,
        ),
        (
            refuse(slots(8), 0, trim).unwrap_err(),
            CurveOperation2::Subdivision,
        ),
    ] {
        assert!(matches!(error, ExactCurveError::Blocked(b)
                if b.operation() == operation && b.reason() == UncertaintyReason::StorageUnavailable));
    }
    assert_eq!(link().unwrap().as_ref(), Some(&seven));
    assert_eq!(bridge().unwrap(), eight);
    assert_eq!(trim().unwrap(), eight);
    let extended = extend().unwrap();
    assert_eq!(&extended.segments()[..6], &seven.segments()[..6]);
    assert_eq!(extended.segments()[6].start(), &p(6));
    assert_eq!(extended.end(), Some(&p(9)));
}

/// Make an x-monotone path of unit-width spans, either on the x-axis or
/// alternating between y = 1 and y = −1 for a crossing at each midpoint.
fn crossing_chain(count: i32, zigzag: bool) -> hypercurve::CurveString2 {
    use hypercurve::{CurveString2, LineSeg2, Point2, Segment2};
    let p = |x| Point2::from_values(x, if zigzag { 1 - 2 * (x % 2) } else { 0 });
    CurveString2::try_new(
        (0..count)
            .map(|x| Segment2::Line(LineSeg2::try_new(p(x), p(x + 1)).unwrap()))
            .collect(),
    )
    .unwrap()
}

/// A zigzag crosses seven consecutive horizontal segments once each.
/// A refused growth after the initial contacts must never publish a prefix.
#[test]
fn curve_string_contact_growth_is_fallible() {
    use hypercurve::{CurveOperation2, CurveStringIntersection, ExactCurveError};
    let first = crossing_chain(7, false);
    let second = crossing_chain(7, true);
    let run = || first.intersect_curve_string(&second);
    let layout = std::alloc::Layout::array::<CurveStringIntersection>(8).unwrap();
    assert!(
        matches!(refuse(Some(layout), 0, run), Err(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Intersection
                && b.reason() == UncertaintyReason::StorageUnavailable)
    );
    let events = run().unwrap();
    assert_eq!(events.len(), 7);
    for (i, event) in events.iter().enumerate() {
        assert_eq!((event.a_segment_index(), event.b_segment_index()), (i, i));
        assert_eq!(event.a_segment_start_point(), first.segments()[i].start());
        assert_eq!(event.b_segment_end_point(), second.segments()[i].end());
    }
}

/// The flat scan checks all 49 pairs. At the sweep threshold and above,
/// the box filter sees one diagonal and two adjacent diagonals including
/// contacts at shared x extrema. Only the central diagonal intersects.
#[cfg(feature = "dispatch-trace")]
#[test]
fn curve_string_contact_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        for (n, expected) in [(7, 49), (64, 190), (257, 769)] {
            let first = crossing_chain(n, false);
            let second = crossing_chain(n, true);
            for _ in 0..2 {
                dispatch_trace::reset();
                let events = dispatch_trace::with_recording(|| {
                    hypercurve::evaluate_under(policy, || {
                        first.intersect_curve_string(&second)
                    })
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "ordered_aabb2s_intersect_coordinates",
                        "exact-rational"
                    ),
                    expected
                );
                let events = events.certified().unwrap().unwrap();
                assert_eq!(events.len(), n as usize);
                for (i, event) in events.iter().enumerate() {
                    assert_eq!((event.a_segment_index(), event.b_segment_index()), (i, i));
                }
            }
        }
    }
}

/// A first offset needs a supporting chord and a signed displacement.
/// Refuse each independently. A subsequent reversal must share both
/// owners for both inline and unpooled distances.
#[test]
fn line_offset_owners_and_reversal() {
    use hypercurve::{LineSeg2, Point2, Real};
    let p = Point2::from_values;
    for skip in [0, 1] {
        let line = LineSeg2::try_new(p(0, 0), p(6, 0)).unwrap();
        let zero = Real::zero();
        assert!(matches!(
            refuse(None, skip, || line.offset_left(zero)),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(line.offset_left(Real::zero()).unwrap(), line);
        for distance in [3, 67] {
            let offset = line.offset_left(Real::from(distance)).unwrap();
            let (rev, request) = test_allocation::try_refuse(None, 0, || offset.reversed());
            assert_eq!(request, None);
            assert_eq!(rev.start(), &p(6, distance));
            assert_eq!(rev.end(), &p(0, distance));
            assert_eq!(rev.reversed(), offset);
            let moved = rev.offset_left(Real::from(distance - 1)).unwrap();
            assert_eq!(moved.start(), &p(6, 1));
            assert_eq!(moved.end(), &p(0, 1));
            assert_eq!(moved.reversed().offset_left(Real::from(-1)).unwrap(), line);
        }
    }
}

/// A reversed quarter circle needs a fresh directed facts owner. Refuse
/// that allocation before any cache is seeded, then consume both directions.
#[test]
fn arc_reversal_storage_is_retryable() {
    use hypercurve::{
        CircularArc2, Curve2, CurveFamily2, CurveOperation2, ExactCurveError, Point2, Segment2,
    };
    let p = Point2::from_values;
    let arc = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
    let (failure, layout) = test_allocation::try_refuse(None, 0, || arc.reversed());
    assert!(matches!(failure, Err(CurveError::StorageUnavailable)));
    assert!(layout.is_some());
    let edge = Segment2::Arc(arc.clone());
    assert!(matches!(
        refuse(layout, 0, || edge.reversed()),
        Err(CurveError::StorageUnavailable)
    ));
    let curve = Curve2::try_from(arc.clone()).unwrap();
    assert!(
        matches!(refuse(layout,0,||curve.reversed()),Err(ExactCurveError::Blocked(b))
        if b.reason()==UncertaintyReason::StorageUnavailable && b.operation()==CurveOperation2::Reversal
        && b.family()==Some(CurveFamily2::CircularArc))
    );
    let rev = arc.reversed().unwrap();
    assert!(rev.is_clockwise());
    assert_eq!(rev.start(), arc.end());
    assert_eq!(rev.end(), arc.start());
    assert_eq!(rev.reversed().unwrap(), arc);
    assert_eq!(edge.reversed().unwrap(), Segment2::Arc(rev));
    let retry = curve.reversed().unwrap();
    assert_eq!(retry.start(), curve.end());
    assert_eq!(retry.end(), curve.start());
}

/// Compare opposite boundaries and reverse traversal without materializing
/// a negated coefficient. Include values outside every pool so a cached
/// opposite cannot mask a new scalar allocation on the first cold call.
#[test]
fn retained_bulge_orientation_storage() {
    use hypercurve::{CircularArc2, Contour2, LineSeg2, Point2, Real, Segment2};
    let p = Point2::from_values;
    let arc = |n: i32, d: i32| {
        let (a, b) = if n > 0 { (1, 4) } else { (4, 1) };
        CircularArc2::from_bulge(p(a, 0), p(b, 0), (Real::from(n) / Real::from(d)).unwrap())
            .unwrap()
    };
    let contour = |a: CircularArc2| {
        let chord = LineSeg2::try_new(a.end().clone(), a.start().clone()).unwrap();
        Contour2::try_new(vec![Segment2::Arc(a), Segment2::Line(chord)]).unwrap()
    };
    for (n, d) in [(7, 11), (67, 71)] {
        let first = contour(arc(n, d));
        let other = contour(arc(-n, d));
        let compare = || first.has_same_exact_boundary(&other);
        assert_eq!(test_allocation::try_refuse(None, 0, compare), (true, None));
    }

    for (n, d) in [(13, 17), (71, 73)] {
        let a = arc(n, d);
        let expected = arc(-n, d);
        let run = || a.reversed();
        assert!(matches!(
            refuse(None, 0, run),
            Err(CurveError::StorageUnavailable)
        ));
        let (reversed, extra) = test_allocation::try_refuse(None, 1, run);
        assert!(extra.is_none());
        let reversed = reversed.unwrap();
        let compare_sign = || {
            reversed.bulge() == expected.bulge() && reversed.bulge() == a.bulge().map(|v| -v)
        };
        assert_eq!(
            test_allocation::try_refuse(None, 0, compare_sign),
            (true, None)
        );
        assert_eq!(reversed, expected);
        assert_eq!(reversed.reversed().unwrap(), a);
    }
}

/// Reject the actual owner allocation in a promoted line and in each
/// split half. No caller may accept an unproved pair after a refusal.
#[test]
fn quadratic_line_owner_storage() {
    use hypercurve::{LineSeg2, Point2, QuadraticBezier2, Real};
    let p = Point2::from_values;
    let line = LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap();
    let promote = || QuadraticBezier2::from_line_segment(line.clone());
    let warm = promote().unwrap();
    assert_eq!(warm.control(), &p(1, 0));
    // One strong count, the line and the optional wide contact pointer.
    let layout = Some(std::alloc::Layout::new::<(usize, LineSeg2, Option<&[u8]>)>());
    assert_eq!(
        refuse(layout, 0, promote),
        Err(CurveError::StorageUnavailable)
    );
    let parallel = hypercurve::BezierParallel2::from_source(
        hypercurve::BezierParallelSource2::Quadratic(warm.clone()),
        Real::one(),
    )
    .unwrap();
    assert_eq!(
        refuse(layout, 0, || parallel.reversed()),
        Err(CurveError::StorageUnavailable)
    );
    let reversed = parallel.reversed().unwrap();
    assert_eq!(reversed.distance(), &-Real::one());
    assert_eq!(reversed.reversed().unwrap(), parallel);
    let q = promote().unwrap();
    assert_eq!(q, warm);
    let half = (Real::one() / Real::from(2)).unwrap();
    let split = || q.split_at_exact(half.clone());
    for skip in 0..2 {
        assert_eq!(
            refuse(layout, skip, split),
            Err(CurveError::StorageUnavailable)
        );
        let (left, right) = split().unwrap();
        assert_eq!(left.start(), line.start());
        assert_eq!(left.end(), &p(1, 0));
        assert_eq!(right.start(), left.end());
        assert_eq!(right.end(), line.end());
    }
}

/// Deny each chord, shared fragment and curve owner after warming comparisons.
/// Reversal must report the same refused layout and keep both endpoints.
#[test]
fn retained_chord_owner_storage() {
    use hypercurve::{Curve2, CurveOperation2, ExactCurveError, Point2};
    let p = Point2::from_values;
    let a = p(0, 0);
    let b = p(2, 0);
    let line = || Curve2::try_line(a.clone().into(), b.clone().into());
    let warm = line().unwrap();
    let reversed = warm.reversed().unwrap();
    assert_eq!(reversed.start().coordinates(), Some(&b));
    for skip in 0..3 {
        let (result, layout) = test_allocation::try_refuse(None, skip, line);
        assert!(
            matches!(result,Err(ExactCurveError::Blocked(blocker)) if blocker.operation()==CurveOperation2::Construction && blocker.reason()==UncertaintyReason::StorageUnavailable)
        );
        let source = line().unwrap();
        assert_eq!(source.start().coordinates(), Some(&a));
        assert_eq!(source.end().coordinates(), Some(&b));
        let (result, reversed_layout) =
            test_allocation::try_refuse(None, skip, || source.reversed());
        assert_eq!(reversed_layout, Some(layout.unwrap()));
        assert!(
            matches!(result,Err(ExactCurveError::Blocked(blocker)) if blocker.operation()==CurveOperation2::Reversal && blocker.reason()==UncertaintyReason::StorageUnavailable)
        );
        let retry = source.reversed().unwrap();
        assert_eq!(retry.start().coordinates(), Some(&b));
        assert_eq!(retry.end().coordinates(), Some(&a));
        assert_eq!(retry.reversed().unwrap(), source);
    }
    for reverse in [false, true] {
        let (result, unexpected) = test_allocation::try_refuse(None, 3, || {
            if reverse { warm.reversed() } else { line() }
        });
        assert_eq!(unexpected, None);
        assert_eq!(
            result.as_ref().unwrap(),
            if reverse { &reversed } else { &warm }
        );
    }
}

/// Reserve the parallel before refusing all further allocation attempts.
/// Selecting the two endpoints only clones references to the same support.
#[test]
fn parallel_endpoint_selection_needs_no_storage() {
    use hypercurve::{
        BezierParameter2, BezierParameterRange2, Curve2, Point2, QuadraticBezier2, Real,
    };
    let p = Point2::from_values;
    let support = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let curve = Curve2::try_analytic_parallel(
        support,
        BezierParameterRange2::try_new(
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
        )
        .unwrap(),
    )
    .unwrap();
    let ([start, end], layout) =
        test_allocation::try_refuse(None, 0, || [curve.start(), curve.end()]);
    assert_eq!(layout, None);
    drop(curve);
    assert!(start.coincides_with(&p(0, 0).into()).unwrap());
    assert!(end.coincides_with(&p(2, 1).into()).unwrap());
}

/// The (3,4) chord has unit left normal (−4/5,3/5). Deny the replay
/// memo, the optional explicit origin and the displacement record in
/// turn. The source and the selected endpoint must survive each failure.
#[test]
fn chord_displacement_replay_storage() {
    use hypercurve::{
        Curve2, CurveOperation2, CurvePointDefinition2, ExactCurveError, Point2,
    };
    let p = Point2::from_values;
    let line = Curve2::try_line(p(0, 0).into(), p(3, 4).into()).unwrap();
    for explicit in [false, true] {
        let expected = if explicit { p(5, 13) } else { p(-2, 2) };
        let definition = CurvePointDefinition2::ChordDisplacement {
            source: line.clone(),
            origin: explicit.then(|| p(7, 11).into()),
            at_end: false,
            distance: 5.into(),
            translation: [2.into(), (-1).into()],
            left_normal: true,
        };
        let warm = definition.clone().into_point().unwrap();
        assert!(warm.coincides_with(&expected.clone().into()).unwrap());
        let count = if explicit { 3 } else { 2 };
        for skip in 0..count {
            let input = definition.clone();
            let (result, layout) =
                test_allocation::try_refuse(None, skip, || input.into_point());
            assert!(layout.is_some());
            assert!(matches!(result, Err(ExactCurveError::Blocked(blocker))
                if blocker.operation() == CurveOperation2::Construction
                && blocker.reason() == UncertaintyReason::StorageUnavailable));
            let retry = definition.clone().into_point().unwrap();
            assert!(retry.coincides_with(&expected.clone().into()).unwrap());
        }
        let (result, layout) =
            test_allocation::try_refuse(None, count, || definition.into_point());
        assert!(layout.is_none());
        let restored = result.unwrap().definition().unwrap().into_point().unwrap();
        assert!(restored.coincides_with(&expected.into()).unwrap());
    }
}

/// Deny each allocation while replaying the reflection and axial
/// crossing. Each failed attempt must leave the same definition usable
/// for strict reconstruction, export and another replay.
#[test]
fn similarity_and_support_intersection_replay_storage() {
    use hypercurve::{
        CurveOperation2::{Construction, Evaluation},
        CurvePointDefinition2 as Definition, ExactCurveError, Point2, Similarity2,
    };
    let p = Point2::from_values;
    let reflection = Definition::Similarity {
        source: p(7, 11).into(),
        transform: Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            0.into(),
        )
        .unwrap(),
    };
    let intersection = Definition::SupportingLineIntersection {
        first: [p(0, 0).into(), p(2, 0).into()],
        second: [p(1, -1).into(), p(1, 1).into()],
    };
    let reflect_steps = [Construction, Construction];
    let crossing_steps = [Construction, Evaluation, Evaluation, Evaluation];
    for (input, expected, steps) in [
        (reflection, p(-7, 11), reflect_steps.as_slice()),
        (intersection, p(1, 0), crossing_steps.as_slice()),
    ] {
        let expected = expected.into();
        let warm = input.clone().into_point().unwrap();
        assert!(warm.coincides_with(&expected).unwrap());
        for (skip, &operation) in steps.iter().enumerate() {
            let attempt = input.clone();
            let result = refuse(None, skip, || attempt.into_point());
            let Err(ExactCurveError::Blocked(blocker)) = result else {
                panic!("missing storage blocker at request {skip}")
            };
            assert_eq!(blocker.reason(), UncertaintyReason::StorageUnavailable);
            assert_eq!(blocker.operation(), operation);
            let retry = input.clone().into_point().unwrap();
            assert!(retry.coincides_with(&expected).unwrap());
        }
        let (result, layout) =
            test_allocation::try_refuse(None, steps.len(), || input.into_point());
        assert!(layout.is_none());
        let restored = result.unwrap().definition().unwrap().into_point().unwrap();
        assert!(restored.coincides_with(&expected).unwrap());
    }
}

/// Equal and distinct Cartesian endpoints require no distance owner,
/// including a vertical line and a noncardinal chord of squared length 65.
#[test]
fn endpoint_equality_needs_no_squared_length_owner() {
    use hypercurve::{CurvePoint2, LineSeg2, Point2};
    let start = Point2::from_values(0, 0);
    for (x, y) in [(1, 8), (0, 65), (65, 0), (0, 0)] {
        let end = Point2::from_values(x, y);
        let a = CurvePoint2::from(start.clone());
        let b = CurvePoint2::from(end.clone());
        let same = x == 0 && y == 0;
        let (equal, denied) = test_allocation::try_refuse(None, 0, || a.coincides_with(&b));
        assert!(denied.is_none());
        assert_eq!(equal.unwrap(), same);
        let (line, denied) = test_allocation::try_refuse(None, 0, || {
            LineSeg2::try_new(start.clone(), end.clone())
        });
        assert!(denied.is_none());
        if same {
            assert_eq!(line, Err(CurveError::ZeroLengthLine));
        } else {
            let line = line.unwrap();
            assert_eq!(line.start(), &start);
            assert_eq!(line.end(), &end);
        }
    }
}

/// Intersect y = mx with y = m(4 − x) outside both chords. Refuse
/// each cold request in a fresh process to exclude warmed scalar caches.
/// Even when m or the squared length exceeds the integer pool, both
/// sweeps need only the memo, two tangent/chord pairs and crossing record.
#[test]
fn oblique_crossing_defers_metric_owners() {
    /// Signed slope and index of the one allocation denied in the child.
    #[cfg(not(target_family = "wasm"))]
    const KEY: &str = "CSGRS_COLD_OBLIQUE_REQUEST";
    #[cfg(not(target_family = "wasm"))]
    {
        if let Ok(case) = std::env::var(KEY) {
            let (slope, index) = case.split_once(',').unwrap();
            check_oblique_crossing(slope.parse().unwrap(), Some(index.parse().unwrap()));
            return;
        }
    }

    for slope in (1..=8).chain([64, 65, 1000]).flat_map(|m| [m, -m]) {
        #[cfg(not(target_family = "wasm"))]
        for index in 0..=6 {
            let child = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "oblique_crossing_defers_metric_owners",
                    "--nocapture",
                ])
                .env(KEY, format!("{slope},{index}"))
                .output()
                .unwrap();
            assert!(
                child.status.success()
                    && String::from_utf8_lossy(&child.stdout).contains("1 passed"),
                "slope {slope}, cold request {index}: {child:?}"
            );
        }
        check_oblique_crossing(slope, None);
    }
}

/// Require (2, 2m) after the sixth request and on every retry and replay.
/// Mandatory refusals must retain the operation and family. With no
/// cold index, warm once before refusing every owner in order.
fn check_oblique_crossing(slope: i32, cold: Option<usize>) {
    use hypercurve::{
        CurveFamily2, CurveOperation2, CurvePointDefinition2, ExactCurveError, Point2,
    };
    let p = Point2::from_values;
    let input = CurvePointDefinition2::SupportingLineIntersection {
        first: [p(0, 0).into(), p(1, slope).into()],
        second: [p(3, slope).into(), p(4, 0).into()],
    };
    let expected = p(2, 2 * slope).into();
    let requests = if let Some(index) = cold {
        index..=index
    } else {
        let warm = input.clone().into_point().unwrap();
        assert!(warm.coincides_with(&expected).unwrap());
        0..=6
    };
    for skip in requests {
        let attempt = input.clone();
        let (result, denied) =
            test_allocation::try_refuse(None, skip, || attempt.into_point());
        assert_eq!(denied.is_none(), skip == 6);
        if skip == 6 {
            assert!(result.unwrap().coincides_with(&expected).unwrap());
        } else {
            let Err(ExactCurveError::Blocked(blocker)) = result else {
                panic!("missing storage blocker at request {skip}");
            };
            let (operation, family) = if skip == 0 {
                (CurveOperation2::Construction, None)
            } else {
                (CurveOperation2::Evaluation, Some(CurveFamily2::Line))
            };
            assert_eq!(blocker.operation(), operation);
            assert_eq!(blocker.family(), family);
            assert_eq!(blocker.counterpart_family(), None);
            assert_eq!(blocker.reason(), UncertaintyReason::StorageUnavailable);
        }
        let retry = input.clone().into_point().unwrap();
        assert!(retry.coincides_with(&expected).unwrap());
        let restored = retry.definition().unwrap().into_point().unwrap();
        assert!(restored.coincides_with(&expected).unwrap());
    }
}

/// Iterating the weights of a freshly generated net must not allocate
/// even when no earlier reader has inspected the new controls.
#[test]
fn generated_nurbs_weights_need_no_storage() {
    use hypercurve::{NurbsCurve2, Point2, Real};
    let curve = NurbsCurve2::try_new(
        2,
        [(0, 0), (2, 4), (4, 0)]
            .map(|(x, y)| Point2::from_values(x, y))
            .to_vec(),
        [1, 3, 1].map(Real::from).to_vec(),
        [0, 0, 0, 2, 2, 2].map(Real::from).to_vec(),
    )
    .unwrap()
    .insert_knot(Real::one())
    .unwrap();
    let expected = [1, 2, 2, 1].map(Real::from);
    let ((), denied) = test_allocation::try_refuse(None, 0, || {
        let mut pairs = expected.iter();
        for weight in curve.weights() {
            assert_eq!(Some(weight), pairs.next());
        }
        assert!(pairs.next().is_none());
    });
    assert!(denied.is_none());
}

/// W(t) = (1−t)² + t² stays positive despite a zero middle weight.
/// Distinguish a refused row from a control at infinity, then read the
/// original weights without allocating or borrowing a projected point.
#[test]
fn generated_bernstein_weights_need_no_storage() {
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, RationalBezier2,
        Real,
    };
    let curve = RationalBezier2::from_homogeneous_controls(
        [(0, 0, 1), (1, 2, 0), (2, 0, 1)]
            .map(|(x, y, w)| HomogeneousControl2::new(x.into(), y.into(), w.into()))
            .to_vec(),
    )
    .unwrap();
    let denied = refuse(None, 0, || curve.affine_control_points());
    assert!(matches!(denied, Err(ExactCurveError::Blocked(b))
        if b.reason() == UncertaintyReason::StorageUnavailable
        && b.operation() == CurveOperation2::Classification
        && b.family() == Some(CurveFamily2::RationalBezier)));
    assert!(curve.affine_control_points().unwrap().is_none());
    let expected = [1, 0, 1].map(Real::from);
    let ((), denied) = test_allocation::try_refuse(None, 0, || {
        let weights = curve.weights();
        assert_eq!(weights.len(), expected.len());
        assert!(weights.clone().eq(&expected));
        for (weight, control) in weights.rev().zip(curve.homogeneous_controls().iter().rev()) {
            assert!(std::ptr::eq(weight, control.weight()));
        }
    });
    assert!(denied.is_none());
}

/// Reject the reversed homogeneous row, its span owner and the already
/// materialized affine row separately. Every retry must reverse all three
/// weights and preserve the rational image through a second reversal.
#[test]
fn rational_reversal_storage_is_retryable() {
    use hypercurve::{
        Curve2, CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, Point2,
        RationalBezier2, Real,
    };
    let points = [(0, 0), (1, 2), (2, 0)].map(|(x, y)| Point2::from_values(x, y));
    let weights = [1, 3, 2].map(Real::from);
    let source = RationalBezier2::try_new(points.to_vec(), weights.to_vec()).unwrap();
    let curve = Curve2::try_from(source.clone()).unwrap();
    let parallel = hypercurve::BezierParallel2::from_source(
        hypercurve::BezierParallelSource2::Rational(source.clone()),
        Real::one(),
    )
    .unwrap();
    let [_, data] = rational_owner_layouts();
    let half = (Real::one() / Real::from(2)).unwrap();
    let expected = Point2::new(
        (Real::from(10) / Real::from(9)).unwrap(),
        (Real::from(4) / Real::from(3)).unwrap(),
    );
    for layout in [
        std::alloc::Layout::array::<HomogeneousControl2>(3).unwrap(),
        data,
        std::alloc::Layout::array::<Point2>(3).unwrap(),
    ] {
        for error in [
            refuse(Some(layout), 0, || source.reversed()).unwrap_err(),
            refuse(Some(layout), 0, || curve.reversed()).unwrap_err(),
        ] {
            assert!(matches!(error, ExactCurveError::Blocked(b)
                if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Reversal
                && b.family() == Some(CurveFamily2::RationalBezier)));
        }
        assert_eq!(
            refuse(Some(layout), 0, || parallel.reversed()),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(parallel.reversed().unwrap().reversed().unwrap(), parallel);
        let reversed = source.reversed().unwrap();
        assert!(reversed.weights().eq(weights.iter().rev()));
        let (view, denied) =
            test_allocation::try_refuse(None, 0, || reversed.affine_control_points());
        assert!(denied.is_none());
        assert!(view.unwrap().unwrap().iter().eq(points.iter().rev()));
        assert_eq!(reversed.point_at(&half).unwrap(), expected);
        assert_eq!(reversed.reversed().unwrap(), source);
        let retry = curve.reversed().unwrap();
        assert_eq!(retry.start(), curve.end());
        assert_eq!(retry.end(), curve.start());
        assert_eq!(
            retry.point_at(&half.clone().into()).unwrap().coordinates(),
            Some(&expected)
        );
    }
}

/// One point owner suffices for a horizontal line. The segment and native
/// wrappers must retain the storage cause. Only the primitive extrapolates.
#[test]
fn line_interpolation_storage_is_retryable() {
    use hypercurve::{
        Curve2, CurveFamily2, CurveOperation2, ExactCurveError, LineSeg2, Point2, Real,
        Segment2,
    };
    let p = |x| Point2::from_values(x, 1);
    let line = LineSeg2::try_new(p(0), p(4)).unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let segment = Segment2::Line(line.clone());
    let curve = Curve2::try_from(line.clone()).unwrap();
    let (result, layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from([Real::zero(), Real::one()]));
    assert_eq!(result, Err(CurveError::StorageUnavailable));
    assert!(layout.is_some());
    assert_eq!(
        refuse(layout, 0, || line.point_at(half.clone())),
        Err(CurveError::StorageUnavailable)
    );
    for error in [
        refuse(layout, 0, || segment.point_at(&half)).unwrap_err(),
        refuse(layout, 0, || curve.point_at(&half.clone().into())).unwrap_err(),
    ] {
        assert!(matches!(error, ExactCurveError::Blocked(b)
            if b.reason() == UncertaintyReason::StorageUnavailable
            && b.operation() == CurveOperation2::Evaluation));
    }
    assert_eq!(
        refuse(layout, 0, || curve.point_at(&half.clone().into()))
            .unwrap_err()
            .family(),
        Some(CurveFamily2::Line)
    );
    let (midpoint, denied) =
        test_allocation::try_refuse(layout, 1, || line.point_at(half.clone()));
    assert!(denied.is_none());
    assert_eq!(midpoint.unwrap(), p(2));
    assert_eq!(segment.point_at(&half).unwrap(), p(2));
    assert_eq!(
        curve.point_at(&half.clone().into()).unwrap().coordinates(),
        Some(&p(2))
    );
    assert_eq!(line.point_at((-1).into()).unwrap(), p(-4));
    assert_eq!(line.point_at(2.into()).unwrap(), p(8));
}

/// A native reversal and span publication each need a fresh carrier even
/// when the source lineage is already shared. The second child must also
/// be able to stop the split without publishing its sibling.
#[test]
fn native_curve_publication_storage_is_retryable() {
    use hypercurve::{
        Curve2, CurveFamily2, CurveOperation2, ExactCurveError, LineSeg2, Point2, Real,
        Similarity2,
    };
    let source =
        LineSeg2::try_new(Point2::from_values(0, 1), Point2::from_values(4, 1)).unwrap();
    let curve = Curve2::try_from(source).unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let split = || curve.split_at(half.clone().into());
    let transform = Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        3.into(),
        4.into(),
    )
    .unwrap();
    let span = &curve.native_bezier_fragments().unwrap()[0];
    let check = |error, op, family| {
        assert!(matches!(error, ExactCurveError::Blocked(b)
            if b.operation() == op && b.family() == Some(family)
            && b.reason() == UncertaintyReason::StorageUnavailable));
    };
    let (result, layout) = test_allocation::try_refuse(None, 0, || curve.reversed());
    check(
        result.unwrap_err(),
        CurveOperation2::Reversal,
        CurveFamily2::Line,
    );
    assert!(layout.is_some());
    check(
        refuse(layout, 0, || curve.transform_similarity(&transform)).unwrap_err(),
        CurveOperation2::Transformation,
        CurveFamily2::Line,
    );
    check(
        refuse(layout, 0, || span.clone().into_curve()).unwrap_err(),
        CurveOperation2::Construction,
        CurveFamily2::QuadraticBezier,
    );
    for skip in 0..2 {
        check(
            refuse(layout, skip, split).unwrap_err(),
            CurveOperation2::Subdivision,
            CurveFamily2::Line,
        );
    }
    let (left, right) = split().unwrap();
    assert_eq!(left.end().coordinates(), Some(&Point2::from_values(2, 1)));
    assert_eq!(left.end(), right.start());
    assert_eq!(curve.reversed().unwrap().end(), curve.start());
    assert_eq!(
        curve
            .transform_similarity(&transform)
            .unwrap()
            .end()
            .coordinates(),
        Some(&Point2::from_values(7, 5))
    );
    let published = span.clone().into_curve().unwrap();
    assert_eq!(
        published.point_at(&half.into()).unwrap().coordinates(),
        Some(&Point2::from_values(2, 1))
    );
}

/// The control at infinity contributes to the numerator on both traversals.
/// Its weight is zero, so no affine control may be demanded to reverse it.
#[test]
fn reversal_and_line_dispatch() {
    use hypercurve::{
        Curve2, HomogeneousControl2, LineSeg2, Point2, PredicatePolicy, QuadraticBezier2,
        RationalBezier2, Real,
    };
    #[cfg(feature = "dispatch-trace")]
    use hyperreal::dispatch_trace as trace;
    let p = Point2::from_values;
    let half = (Real::one() / Real::from(2)).unwrap();
    let t = (Real::one() / Real::from(4)).unwrap();
    let expected = Point2::new(
        (Real::from(12) / Real::from(5)).unwrap(),
        (Real::from(6) / Real::from(5)).unwrap(),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            let line = LineSeg2::try_new(p(0, 1), p(4, 1)).unwrap();
            let mid = line.point_at(half.clone()).unwrap();
            let elevated = QuadraticBezier2::from_line_segment(line).unwrap();
            assert_eq!(mid, p(2, 1));
            assert_eq!(elevated.control(), &mid);
            let span = RationalBezier2::from_homogeneous_controls(
                [(0, 0, 1), (1, 2, 0), (2, 0, 1)]
                    .map(|(x, y, w)| HomogeneousControl2::new(x.into(), y.into(), w.into()))
                    .to_vec(),
            )
            .unwrap();
            let reverse = span.reversed().unwrap();
            assert_eq!(reverse.point_at(&t).unwrap(), expected);
            let curve = Curve2::try_from(reverse).unwrap();
            let view = curve.native_bezier_fragments().unwrap()[0]
                .clone()
                .into_curve()
                .unwrap();
            assert_eq!(
                view.point_at(&t.clone().into()).unwrap().coordinates(),
                Some(&expected)
            );
        };
        #[cfg(feature = "dispatch-trace")]
        trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let outcome = trace::with_recording(|| hypercurve::evaluate_under(policy, run));
        #[cfg(not(feature = "dispatch-trace"))]
        let outcome = hypercurve::evaluate_under(policy, run);
        assert!(outcome.is_certified());
        #[cfg(feature = "dispatch-trace")]
        {
            let counts = trace::take_trace();
            assert_eq!(counts.path_count("real", "mul", "exact-rational"), 14);
            assert_eq!(
                counts.path_count("real", "polynomial", "eval-poly-exact-rational"),
                6
            );
            assert_eq!(counts.path_count("real", "add", "same-symbolic-basis"), 7);
            assert_eq!(counts.correlation_summary().approximation_events, 0);
        }
    }
}

/// Select each actual owner request on a cubic with no line evidence.
/// The unit normal at the midpoint is (0,1). A reversal changes the
/// distance sign and preserves the displaced midpoint and both endpoints.
#[test]
fn analytic_parallel_owner_refusal_is_retryable() {
    use hypercurve::{BezierParallel2, BezierParallelSource2, CubicBezier2, Point2, Real};
    let p = Point2::from_values;
    let cubic = CubicBezier2::new(p(0, 0), p(1, 2), p(3, 2), p(4, 0));
    let build = || {
        BezierParallel2::from_source(BezierParallelSource2::Cubic(cubic.clone()), Real::one())
    };
    let parallel = build().unwrap();
    for skip in 0..2 {
        assert_eq!(refuse(None, skip, build), Err(CurveError::StorageUnavailable));
        assert_eq!(build().unwrap(), parallel);
        assert_eq!(
            refuse(None, skip, || parallel.reversed()),
            Err(CurveError::StorageUnavailable)
        );
        let reversed = parallel.reversed().unwrap();
        assert_eq!(reversed.distance(), &-Real::one());
        let half = (Real::one() / Real::from(2)).unwrap();
        let midpoint = Point2::new(Real::from(2), (Real::from(5) / Real::from(2)).unwrap());
        assert_eq!(reversed.point_at(&half).unwrap(), midpoint);
        assert_eq!(
            reversed.point_at(&Real::zero()).unwrap(),
            parallel.point_at(&Real::one()).unwrap()
        );
        assert_eq!(
            reversed.point_at(&Real::one()).unwrap(),
            parallel.point_at(&Real::zero()).unwrap()
        );
        assert_eq!(reversed.reversed().unwrap(), parallel);
    }
    let (reversed, extra) = test_allocation::try_refuse(None, 2, || parallel.reversed());
    assert!(extra.is_none());
    assert_eq!(
        reversed.unwrap(),
        cubic.parallel_left(Real::one()).unwrap().reversed().unwrap()
    );
}

/// Pin the exact normal and polynomial evaluation paths through reversal,
/// subdivision and reflection. The two split ends must meet at (2, 5/2).
#[test]
fn analytic_parallel_composition_dispatch() {
    use hypercurve::{CubicBezier2, Point2, PredicatePolicy, Real, Similarity2};
    #[cfg(feature = "dispatch-trace")]
    use hyperreal::dispatch_trace as trace;
    let p = Point2::from_values;
    let r = Real::from;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || {
            let cubic = CubicBezier2::new(p(0, 0), p(1, 2), p(3, 2), p(4, 0));
            let half = (r(1) / r(2)).unwrap();
            let parallel = cubic.parallel_left(Real::one()).unwrap();
            let reverse = parallel.reversed().unwrap();
            let expected = Point2::new(r(2), (r(5) / r(2)).unwrap());
            assert_eq!(reverse.point_at(&half).unwrap(), expected);
            let (left, right) = reverse.split_at_exact(&half).unwrap();
            assert_eq!(left.point_at(&Real::one()).unwrap(), expected);
            assert_eq!(right.point_at(&Real::zero()).unwrap(), expected);
            let reflection =
                Similarity2::try_from_real_affine(r(-1), r(0), r(0), r(1), r(0), r(0))
                    .unwrap();
            let reflected = left.transform_similarity(&reflection).unwrap();
            assert_eq!(reflected.distance(), &Real::one());
            assert_eq!(
                reflected.point_at(&Real::one()).unwrap(),
                Point2::new(r(-2), (r(5) / r(2)).unwrap())
            );
            assert_eq!(parallel, reverse.reversed().unwrap());
        };
        #[cfg(feature = "dispatch-trace")]
        trace::reset();
        #[cfg(feature = "dispatch-trace")]
        let outcome = trace::with_recording(|| hypercurve::evaluate_under(policy, run));
        #[cfg(not(feature = "dispatch-trace"))]
        let outcome = hypercurve::evaluate_under(policy, run);
        assert!(outcome.is_certified());
        #[cfg(feature = "dispatch-trace")]
        {
            let counts = trace::take_trace();
            for (operation, path, count) in [
                ("mul", "exact-rational", 121),
                ("add", "same-symbolic-basis", 55),
                ("sub", "same-symbolic-basis", 55),
                ("sqrt", "rational-perfect-square", 5),
                ("polynomial", "eval-poly-exact-rational", 4),
                ("polynomial", "eval-poly-unit-argument", 8),
                ("polynomial", "eval-poly-zero-argument", 4),
            ] {
                assert_eq!(counts.path_count("real", operation, path), count, "{path}");
            }
            assert_eq!(counts.correlation_summary().approximation_events, 0);
        }
    }
}

/// The two allocations for a native line are its parameter root and
/// shared curve. Neither refusal may abort the process or alter a retry.
#[test]
fn native_curve_owner_refusal_retries_the_same_chart() {
    use hypercurve::{Curve2, CurveGeometry2, LineSeg2, Point2, Real};
    let p = Point2::from_values;
    let line = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
    let build = || Curve2::try_from(line.clone());
    for _ in 0..2 {
        for skip in 0..2 {
            assert_eq!(
                refuse(None, skip, build).unwrap_err(),
                CurveError::StorageUnavailable
            );
        }
        let (result, denied) = test_allocation::try_refuse(None, 2, build);
        assert!(denied.is_none());
        let curve = result.unwrap();
        assert_eq!(curve.geometry(), Some(&CurveGeometry2::Line(line.clone())));
        let half = (Real::one() / Real::from(2)).unwrap();
        assert_eq!(
            curve.point_at(&half.into()).unwrap().coordinates(),
            Some(&p(2, 0))
        );
        assert_eq!(
            curve.reversed().unwrap().start().coordinates(),
            Some(&p(4, 0))
        );
    }
}

/// Refuse the path definition, source selection and two translated points
/// of a unit parallel. Reuse the measured reversal layout to target an edit
/// on either child, independently of unrelated scalar and point allocations.
#[test]
fn parallel_fidelity_storage_retries_the_original_path() {
    use hypercurve::{
        BezierParallelVerificationOptions, Curve2, CurveFamily2, CurveOperation2, CurvePath2,
        ExactCurveError, LineSeg2, Point2, Real, Similarity2,
    };
    let p = Point2::from_values;
    let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![line.clone()]).unwrap();
    let options =
        BezierParallelVerificationOptions::try_new((Real::one() / Real::from(20)).unwrap(), 8)
            .unwrap();
    let build = || path.approximate_parallel_blend2d_certified(Real::one(), &options);
    let blocked = |error: ExactCurveError, operation, family| {
        let ExactCurveError::Blocked(b) = error else {
            panic!("expected storage refusal")
        };
        assert_eq!(b.operation(), operation);
        assert_eq!(b.family(), family);
        assert_eq!(b.reason(), UncertaintyReason::StorageUnavailable);
    };
    let family = Some(CurveFamily2::Line);
    for _ in 0..2 {
        for skip in 0..4 {
            blocked(
                refuse(None, skip, build).unwrap_err(),
                CurveOperation2::Offset,
                (skip != 0).then_some(CurveFamily2::Line),
            );
        }
        let built = build().unwrap();
        let curve = &built.path().curves()[0];
        assert_eq!(curve.start().coordinates(), Some(&p(0, 1)));
        assert_eq!(curve.parallel_fidelity().unwrap().source_curve(), &line);
        let (denied, layout) = test_allocation::try_refuse(None, 0, || curve.reversed());
        blocked(denied.unwrap_err(), CurveOperation2::Reversal, family);
        let edit = layout.expect("one reversal record");
        let half = (Real::one() / Real::from(2)).unwrap();
        let split = || curve.split_at(half.clone().into());
        for skip in 0..2 {
            blocked(
                refuse(Some(edit), skip, split).unwrap_err(),
                CurveOperation2::Subdivision,
                family,
            );
        }
        let (left, right) = split().unwrap();
        assert_eq!(left.end().coordinates(), Some(&p(2, 1)));
        assert_eq!(left.end(), right.start());
        let tx = Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            3.into(),
            4.into(),
        )
        .unwrap();
        let shift = || right.transform_similarity(&tx);
        for error in [
            refuse(None, 0, shift),
            refuse(None, 1, shift),
            refuse(Some(edit), 0, shift),
        ] {
            blocked(error.unwrap_err(), CurveOperation2::Transformation, family);
        }
        let image = shift().unwrap().reversed().unwrap();
        assert_eq!(image.start().coordinates(), Some(&p(7, 5)));
        assert_eq!(image.end().coordinates(), Some(&p(5, 5)));
        let proof = image.parallel_fidelity().unwrap();
        blocked(
            refuse(None, 0, || proof.image_transforms()).unwrap_err(),
            CurveOperation2::Evaluation,
            family,
        );
        assert_eq!(proof.image_transforms().unwrap().len(), 1);
        assert_eq!(proof.source_curve(), &line);
        assert_eq!(proof.error_bound(), Real::zero());
    }
}

/// Pin the completed line parallel and its edited reference under each policy.
/// These counts cover the exact midpoint queries and the second reversal too.
#[cfg(feature = "dispatch-trace")]
#[test]
fn parallel_fidelity_composition_dispatch() {
    use hypercurve::{
        BezierParallelVerificationOptions, Curve2, CurvePath2, LineSeg2, Point2,
        PredicatePolicy, Real, Similarity2,
    };
    use hyperreal::dispatch_trace as trace;
    let r = Real::from;
    let p = Point2::from_values;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        trace::reset();
        let run = trace::with_recording(|| {
            hypercurve::evaluate_under(policy, || {
                let line =
                    Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
                let path = CurvePath2::try_new(vec![line.clone()]).unwrap();
                let options =
                    BezierParallelVerificationOptions::try_new((r(1) / r(20)).unwrap(), 8)
                        .unwrap();
                let offset = path
                    .approximate_parallel_blend2d_certified(r(1), &options)
                    .unwrap();
                let orig = &offset.path().curves()[0];
                assert_eq!(orig.start().coordinates(), Some(&p(0, 1)));
                let half = (r(1) / r(2)).unwrap().into();
                let rev = orig.reversed().unwrap();
                assert_eq!(rev.point_at(&half).unwrap().coordinates(), Some(&p(2, 1)));
                let (left, right) = rev.split_at(half).unwrap();
                assert_eq!(left.end().coordinates(), Some(&p(2, 1)));
                assert_eq!(right.start().coordinates(), Some(&p(2, 1)));
                let flip =
                    Similarity2::try_from_real_affine(r(-1), r(0), r(0), r(1), r(0), r(0))
                        .unwrap();
                let flipped = left.transform_similarity(&flip).unwrap();
                assert_eq!(flipped.end().coordinates(), Some(&p(-2, 1)));
                assert_eq!(orig, &rev.reversed().unwrap());
                let receipt = flipped.parallel_fidelity().unwrap();
                assert_eq!(receipt.image_transforms().unwrap().len(), 1);
                assert_eq!(receipt.error_bound(), r(0));
                assert_eq!(receipt.source_curve(), &line);
                assert_eq!(
                    receipt.construction_certainty(),
                    hypercurve::CurveCertainty::Certified
                );
            })
        });
        assert!(run.is_certified());
        let counts = trace::take_trace();
        // Five line admissions and two point comparisons each save a
        // squared distance and its two coordinate differences.
        assert_eq!(
            counts.path_count("hypercurve", "line-endpoint-admission", "distinct-rational"),
            5
        );
        for (operation, path, expected) in [
            ("mul", "exact-rational", 32),
            ("add", "same-symbolic-basis", 19),
            ("sub", "same-symbolic-basis", 15),
            ("sqrt", "rational-perfect-square", 1),
            ("product_sum", "exact-rational-known-shared-denom", 8),
        ] {
            assert_eq!(counts.path_count("real", operation, path), expected, "{path}");
        }
        assert_eq!(counts.correlation_summary().approximation_events, 0);
    }
}

/// Split a translated line before any other test can publish −2. The fifth
/// allocation used to abort in scalar negation during line validation.
/// Run in a fresh process so the signed pools cannot hide a cold miss.
#[cfg(not(target_family = "wasm"))]
#[test]
fn cold_parallel_split_recovers_after_refusal() {
    use hypercurve::{
        BezierParallelVerificationOptions, Curve2, CurveFamily2, CurveOperation2, CurvePath2,
        ExactCurveError, LineSeg2, Point2, Real,
    };
    if std::env::var_os("CSGRS_COLD_PARALLEL_SPLIT").is_none() {
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "cold_parallel_split_recovers_after_refusal",
                "--nocapture",
            ])
            .env("CSGRS_COLD_PARALLEL_SPLIT", "1")
            .output()
            .unwrap();
        assert!(child.status.success(), "{child:?}");
        assert!(
            String::from_utf8_lossy(&child.stdout).contains("1 passed"),
            "{child:?}"
        );
        return;
    }
    let p = Point2::from_values;
    let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![line.clone()]).unwrap();
    let options =
        BezierParallelVerificationOptions::try_new((Real::one() / Real::from(20)).unwrap(), 8)
            .unwrap();
    let built = path
        .approximate_parallel_blend2d_certified(Real::one(), &options)
        .unwrap();
    let curve = &built.path().curves()[0];
    let half = (Real::one() / Real::from(2)).unwrap();
    let split = || curve.split_at(half.clone().into());
    let ExactCurveError::Blocked(error) = refuse(None, 4, split).unwrap_err() else {
        panic!("expected storage refusal")
    };
    assert_eq!(error.operation(), CurveOperation2::Subdivision);
    assert_eq!(error.family(), Some(CurveFamily2::Line));
    assert_eq!(error.reason(), UncertaintyReason::StorageUnavailable);
    let (left, right) = split().unwrap();
    assert_eq!(left.end().coordinates(), Some(&p(2, 1)));
    assert_eq!(left.end(), right.start());
    for piece in [left, right] {
        assert_eq!(piece.parallel_fidelity().unwrap().source_curve(), &line);
    }
}

/// The unit-weight quadratic on knots 0 through 6 has x = 2t − 3 and
/// y = 4 − 2(t − 3)² on `[2,4]`. Warm the scalar paths on another curve,
/// then refuse each request on a fresh net. Required storage must produce
/// a typed blocker. A missed memo may succeed with the same exact answer.
/// Every source must remain usable after the refusal.
#[test]
fn uniform_nurbs_edits_retry_each_allocation() {
    use CurveOperation2::{
        DegreeElevation, Evaluation, Reversal, Subdivision, Transformation,
    };
    use hypercurve::{
        CurveFamily2, CurveOperation2, ExactCurveError, HomogeneousControl2, NurbsCurve2,
        Point2, Real, Similarity2,
    };

    let r = Real::from;
    let source = || {
        NurbsCurve2::try_new(
            2,
            [(0, 0), (2, 4), (4, 4), (6, 0)]
                .map(|(x, y)| Point2::from_values(x, y))
                .to_vec(),
            vec![r(1); 4],
            (0..=6).map(r).collect(),
        )
        .unwrap()
    };
    let map = Similarity2::try_from_real_affine(r(0), r(2), r(2), r(0), r(5), r(-2)).unwrap();
    // Cubic controls obtained from the endpoint jets and the shared C¹ join.
    let cubic = [(3, 6), (5, 10), (7, 12), (11, 12), (13, 10), (15, 6)].map(|(x, y)| {
        HomogeneousControl2::new((r(x) / r(3)).unwrap(), (r(y) / r(3)).unwrap(), r(1))
    });
    let check = |curve: &NurbsCurve2, operation| -> Result<(), ExactCurveError> {
        match operation {
            Evaluation => {
                let row = curve.derivatives_at(&r(3), 1)?;
                assert_eq!((row[0].dx(), row[0].dy()), (&r(2), &r(0)));
            },
            Subdivision => {
                let clamped = curve.clamped_subcurve(r(2), r(4))?;
                assert_eq!(clamped.knots(), [2, 2, 2, 3, 3, 4, 4, 4].map(r));
                assert_eq!(clamped.start(), curve.start());
                assert_eq!(clamped.end(), curve.end());
            },
            DegreeElevation => {
                let raised = curve.elevated_to_degree(3)?;
                assert_eq!(raised.knots(), [2, 2, 2, 2, 3, 3, 4, 4, 4, 4].map(r));
                assert_eq!(raised.homogeneous_controls(), cubic);
            },
            Reversal => {
                let reversed = curve.reversed()?;
                assert_eq!(reversed.start(), curve.end());
                assert_eq!(reversed.end(), curve.start());
                assert_eq!(reversed.knots(), curve.knots());
                assert!(
                    reversed
                        .homogeneous_controls()
                        .iter()
                        .eq(curve.homogeneous_controls().iter().rev())
                );
            },
            Transformation => {
                let image = curve.transform_similarity(&map)?;
                assert_eq!((image.start().x(), image.start().y()), (&r(9), &r(0)));
                assert_eq!((image.end().x(), image.end().y()), (&r(9), &r(8)));
            },
            _ => unreachable!(),
        }
        Ok(())
    };
    // Count required owners separately from optional cache installations,
    // which can already have occurred in another test.
    for (operation, required) in [
        (Evaluation, 8),
        (Subdivision, 5),
        (DegreeElevation, 26),
        (Reversal, 19),
        (Transformation, 19),
    ] {
        check(&source(), operation).unwrap();
        let mut blocked = 0;
        for skip in 0.. {
            let curve = source();
            let edit = || check(&curve, operation);
            let (result, refused) = test_allocation::try_refuse(None, skip, edit);
            if refused.is_none() {
                result.unwrap();
                assert_eq!(blocked, required, "{operation:?}");
                break;
            }
            if let Err(error) = result {
                let ExactCurveError::Blocked(b) = error else {
                    panic!("expected storage refusal")
                };
                assert_eq!(b.operation(), operation);
                assert_eq!(b.family(), Some(CurveFamily2::Nurbs));
                assert_eq!(b.reason(), UncertaintyReason::StorageUnavailable);
                blocked += 1;
            }
            edit().unwrap();
            assert_eq!(curve.point_at(&r(3)).unwrap(), Point2::from_values(3, 4));
        }
    }
}

/// A refused query coordinate owner is a resource error even when
/// the region is empty. Retry the same exact point on both carriers.
#[cfg(feature = "curve")]
#[test]
fn planar_query_point_storage_and_retry() {
    use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
    use hypercurve::{Point2, RegionPointLocation};
    let x = Real::one();
    let y = Real::zero();
    let (denied, layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from([x.clone(), y.clone()]));
    assert_eq!(denied.unwrap_err(), CurveError::StorageUnavailable);
    let owner = layout.expect("coordinate owner");
    for (region, expected) in [
        (curve::empty(), RegionPointLocation::Outside),
        (
            curve::square(2, csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            RegionPointLocation::Boundary,
        ),
    ] {
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let classify = || curve::classify_xy(&region, x.clone(), y.clone(), context);
            let error = refuse(Some(owner), 0, classify).unwrap_err();
            assert_eq!(error, ValidationError::Curve(CurveError::StorageUnavailable));
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            let retry = classify().unwrap();
            assert_eq!(retry.certainty, GeometryCertainty::Certified);
            assert_eq!(retry.value, expected);
        }
    }
}

/// Deny the region-wide loop table before transport. Neither a denied
/// reflection nor its retry may change the source or lose the operation.
#[cfg(feature = "curve")]
#[test]
fn reflected_region_table_allocation_retries() {
    use csgrs::{GeometryCertainty, GeometryContext, curve};
    use hypercurve::{CurveOperation2, CurveRegionBoundaryLoop2, ExactCurveError};
    let square = curve::square(2, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let layout = std::alloc::Layout::array::<CurveRegionBoundaryLoop2>(1).unwrap();
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let reflect = || curve::scaled(&square, -2, 3, context);
        let error = refuse(Some(layout), 0, reflect).unwrap_err();
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert!(
            matches!(error, ValidationError::ExactCurve(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Transformation
                && b.family().is_none()
                && b.reason() == UncertaintyReason::StorageUnavailable)
        );
        let result = reflect().unwrap();
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        let bounds = result
            .and_then(|image| curve::bounding_box(&image, context))
            .unwrap();
        assert_eq!(bounds.certainty, GeometryCertainty::Certified);
        let bounds = bounds.value.unwrap();
        assert_eq!(
            [bounds.mins.x, bounds.mins.y, bounds.maxs.x, bounds.maxs.y],
            [-4, 0, 0, 6].map(csgrs::Real::from)
        );
        assert_eq!(square.filled_area().unwrap(), Some(csgrs::Real::from(4)));
    }
}

/// Reject the first exact XY row table before promotion. Reusing the same
/// input must produce certified area four under either policy.
#[cfg(feature = "curve")]
#[test]
fn scalar_polygon_table_refusal_is_retryable() {
    use csgrs::{
        GeometryContext,
        adapter::{AdapterError, RawCurveRegion},
    };
    let rows = [[0, 0], [2, 0], [2, 2], [0, 2]].map(|pair| pair.map(hypercurve::Real::from));
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let run = || RawCurveRegion::polygon(&rows, context);
        let error = refuse(None, 0, run).unwrap_err();
        assert_eq!(
            error,
            AdapterError::Construction(ValidationError::AllocationFailed { elements: 4 })
        );
        let square = run().unwrap().require_certified().unwrap();
        assert_eq!(square.native().filled_area().unwrap(), Some(4.into()));
    }
}

/// A square frame has two five-point closed rings. Either adapter
/// vertex reservation can fail without losing the original exact hole.
#[cfg(feature = "curve")]
#[test]
fn scalar_profile_vertex_tables_retry_after_each_refusal() {
    use csgrs::{
        GeometryContext,
        adapter::{AdapterError, CurveRegionI128},
        curve::BooleanOp,
    };
    let context = GeometryContext::STRICT;
    let outer = CurveRegionI128::square(4, context)
        .unwrap()
        .require_certified()
        .unwrap();
    let hole = CurveRegionI128::square(2, context)
        .unwrap()
        .and_then(|square| square.translate(1, 1, 0, context))
        .unwrap()
        .require_certified()
        .unwrap();
    let frame = outer
        .boolean(&hole, BooleanOp::Difference, context)
        .unwrap()
        .require_certified()
        .unwrap();
    let layout = std::alloc::Layout::array::<[i128; 2]>(5).unwrap();
    let export = || frame.region_profiles(context);
    for skip in [0, 1] {
        let error = refuse(Some(layout), skip, export).unwrap_err();
        assert_eq!(
            error,
            AdapterError::Construction(ValidationError::AllocationFailed { elements: 5 })
        );
        let profiles = export().unwrap().require_certified().unwrap();
        assert_eq!(profiles.len(), 1);
        assert_eq!(profiles[0].holes.len(), 1);
        for (ring, lo, hi) in [(&profiles[0].exterior, 0, 4), (&profiles[0].holes[0], 1, 3)] {
            assert_eq!(ring.len(), 5);
            assert_eq!(ring[0], ring[4]);
            for vertex in [[lo, lo], [lo, hi], [hi, lo], [hi, hi]] {
                assert!(ring.contains(&vertex));
            }
        }
    }
}

/// The source list, X and Y coordinates and X-fastest sample table are
/// separate reservations. Refuse each in turn before repeating the same
/// construction and checking the sign-equivalent field's central material.
#[cfg(all(feature = "curve", feature = "metaballs"))]
#[test]
fn planar_metaball_tables_recover_after_each_refusal() {
    use csgrs::{GeometryContext, Real, curve};
    use std::alloc::Layout;

    let balls = [(hypercurve::Point2::from_values(0, 0), Real::one())];
    let (nx, ny) = (5, 7);
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let sample = || curve::metaballs(&balls, (nx, ny), 1, 1, context);
        for (elements, layout) in [
            (1, Layout::array::<hypersdf::Metaball>(1)),
            (nx, Layout::array::<Real>(nx)),
            (ny, Layout::array::<Real>(ny)),
            (nx * ny, Layout::array::<Real>(nx * ny)),
        ] {
            let error = refuse(Some(layout.unwrap()), 0, sample).unwrap_err();
            assert_eq!(error, ValidationError::AllocationFailed { elements });
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            let location = sample()
                .unwrap()
                .and_then(|region| curve::classify_xy(&region, 0, 0, GeometryContext::STRICT))
                .unwrap()
                .require_certified()
                .unwrap();
            assert_eq!(location, curve::RegionPointLocation::Inside);
        }
    }
}

/// An order-two grid supplies fifteen source lines. Refusing the table
/// must yield a typed error before trimming, with no partial runs.
#[cfg(feature = "curve")]
#[test]
fn hilbert_source_table_can_be_retried() {
    use csgrs::{GeometryContext, curve};
    let policy = GeometryContext::STRICT;
    let region = curve::square(8, policy).unwrap().require_certified().unwrap();
    let paths = || curve::hilbert_paths(&region, 2, 0, policy);
    let lines = std::alloc::Layout::array::<hypercurve::Curve2>(15).unwrap();
    let error = refuse(Some(lines), 0, paths).unwrap_err();
    assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(error, ValidationError::AllocationFailed { elements: 15 });
    let runs = paths().unwrap().require_certified().unwrap();
    assert_eq!(runs.len(), 1);
    assert_eq!(runs[0].fragments().len(), 15);
}

/// The one-pixel walk allocates the edge list, outgoing index, visit flags,
/// corner scratch and segment table before creating its first point owner.
/// Each refusal discards the attempt. The same image remains usable under
/// either policy, including after refusal of the final closing endpoint.
#[cfg(feature = "image-io")]
#[test]
fn raster_workspace_and_corner_storage_can_be_retried() {
    use csgrs::{GeometryContext, Real, curve};
    use hypercurve::Point2;
    use image::{GrayImage, Luma};

    let image = GrayImage::from_pixel(1, 1, Luma([128]));
    let (point, layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from([Real::zero(), Real::one()]));
    assert_eq!(point.unwrap_err(), CurveError::StorageUnavailable);
    let owner = layout.unwrap();
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let trace = || curve::from_image(&image, 128, policy);
        let retry = || {
            let report = trace().unwrap().require_certified().unwrap();
            assert_eq!(report.solid_pixel_count(), 1);
            assert_eq!(report.boundary_edge_count(), 4);
            assert_eq!(report.region().loop_role_counts().unwrap(), (1, 0));
        };
        for (skip, elements) in [1, 4, 4, 1, 4].into_iter().enumerate() {
            let error = refuse(None, skip, trace).unwrap_err();
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert_eq!(error, ValidationError::AllocationFailed { elements });
            retry();
        }
        for endpoint in 0..8 {
            let error = refuse(Some(owner), endpoint, trace).unwrap_err();
            assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
            assert_eq!(error, ValidationError::Curve(CurveError::StorageUnavailable));
            assert_eq!(
                std::error::Error::source(&error)
                    .unwrap()
                    .downcast_ref::<CurveError>(),
                Some(&CurveError::StorageUnavailable)
            );
            retry();
        }
    }
}

/// Refuse each host table in turn. No incomplete export can enter the
/// graphics cache. A retry preserves original vertex and triangle order.
#[test]
fn mesh_adapters_retry_each_host_table() {
    use csgrs::adapter::{AdapterError, MeshVertex, RawTriangleMesh, Real, TriangleMeshF64};
    use std::alloc::Layout;
    use triomphe::Arc;

    let raw = RawTriangleMesh::cube(Real::one()).unwrap();
    let expected = raw.vertices_and_indices().unwrap();
    assert_eq!((expected.0.len(), expected.1.len()), (8, 12));
    for (layout, elements) in [
        (Layout::array::<[Real; 3]>(8).unwrap(), 8),
        (Layout::array::<[u32; 3]>(12).unwrap(), 12),
    ] {
        let error = refuse(Some(layout), 0, || raw.vertices_and_indices()).unwrap_err();
        assert_eq!(
            error,
            AdapterError::Construction(ValidationError::AllocationFailed { elements })
        );
        assert_eq!(raw.vertices_and_indices().unwrap(), expected);
    }
    let mesh = TriangleMeshF64::from_native(raw.into_native());
    let rows = Some(Layout::array::<MeshVertex<f64>>(36).unwrap());
    for _ in 0..2 {
        let error = refuse(rows, 0, || mesh.graphics_mesh()).unwrap_err();
        assert_eq!(
            error,
            AdapterError::Construction(ValidationError::AllocationFailed { elements: 36 })
        );
    }
    let graphics = mesh.graphics_mesh().unwrap();
    assert_eq!(graphics.vertices.len(), 36);
    assert!(graphics.indices.iter().copied().eq(0..36));
    let (again, miss) = test_allocation::try_refuse(None, 0, || mesh.graphics_mesh());
    assert_eq!(miss, None);
    let again = again.unwrap();
    assert!(Arc::ptr_eq(&graphics.vertices, &again.vertices));
    assert!(Arc::ptr_eq(&graphics.indices, &again.indices));
}

/// The adapter reserves the full coordinate table before importing a
/// polyhedron or transforming a point. Neither operation consumes the input.
#[test]
fn mesh_import_and_point_transform_retry_after_refusal() {
    use csgrs::{
        GeometryContext,
        adapter::{AdapterError, Real, TriangleMeshF64},
    };
    use hyperlattice::Matrix4;
    use std::alloc::Layout;

    let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let faces: &[&[usize]] = &[&[0, 1, 2]];
    let native = Some(Layout::array::<[Real; 3]>(3).unwrap());
    let host = Some(Layout::array::<[f64; 3]>(3).unwrap());
    let plain = || TriangleMeshF64::polyhedron(&points, faces);
    let strict =
        || TriangleMeshF64::polyhedron_with_context(&points, faces, GeometryContext::STRICT);
    let matrix = Matrix4::identity();
    let transform = || TriangleMeshF64::transform_adapter_points(&points, &matrix);
    for error in [
        refuse(native, 0, plain).unwrap_err(),
        refuse(native, 0, strict).unwrap_err(),
        refuse(host, 0, transform).unwrap_err(),
    ] {
        assert_eq!(
            error,
            AdapterError::Construction(ValidationError::AllocationFailed { elements: 3 })
        );
    }
    let expected = (points.to_vec(), vec![[0, 1, 2]]);
    assert_eq!(plain().unwrap().vertices_and_indices().unwrap(), expected);
    assert_eq!(
        strict()
            .unwrap()
            .require_certified()
            .unwrap()
            .vertices_and_indices()
            .unwrap(),
        expected
    );
    assert_eq!(transform().unwrap(), points);
}

/// Identify both owner layouts through the allocator, without assuming a
/// reference-count header size. Denying either must drop the complete row
/// tables, leave no cached success and allow retry on the same source.
#[test]
fn graphics_owner_refusal_is_atomic_and_retryable() {
    use csgrs::adapter::{AdapterError, MeshVertex, TriangleMeshF64};
    use hypermesh::MeshRows;
    use std::alloc::Layout;
    use triomphe::Arc;
    /// Capture the first allocation made when sharing an empty row owner.
    fn header<T>() -> Layout {
        let rows = MeshRows::<T>::from(Vec::new().into_boxed_slice());
        let (result, refused) = test_allocation::try_refuse(None, 0, || Arc::try_new(rows));
        assert!(result.is_err());
        refused.unwrap()
    }
    let mesh = TriangleMeshF64::cube(1.).unwrap();
    let vertices = header::<MeshVertex<f64>>();
    let indices = header::<u32>();
    for (layout, skip) in [(vertices, 0), (indices, usize::from(indices == vertices))] {
        let err = refuse(Some(layout), skip, || mesh.graphics_mesh()).unwrap_err();
        assert_eq!(
            err,
            AdapterError::Construction(ValidationError::AllocationFailed { elements: 1 })
        );
    }
    let result = mesh.graphics_mesh().unwrap();
    assert_eq!(result.vertices.len(), 36);
    assert!(result.indices.iter().copied().eq(0..36));
    let (hit, refused) = test_allocation::try_refuse(None, 0, || mesh.graphics_mesh());
    assert_eq!(refused, None);
    assert!(Arc::ptr_eq(&result.vertices, &hit.unwrap().vertices));
}

/// Refuse each actual control owner, including the shared cut. The
/// primitive and the native curve must both stop on a refused summit.
/// A second point request during evaluation would indicate an
/// intermediate owner escaped the scalar calculation.
#[test]
fn polynomial_bezier_point_storage_is_retryable() {
    use hypercurve::{
        CubicBezier2, Curve2, CurveFamily2, CurveOperation2, ExactCurveError, Point2,
        QuadraticBezier2, Real,
    };
    let p = Point2::from_values;
    let q = QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0));
    let c = CubicBezier2::new(p(0, 0), p(2, 4), p(4, 4), p(6, 0));
    let half = (Real::one() / Real::from(2)).unwrap();
    let (result, layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from([Real::zero(), Real::one()]));
    assert_eq!(result, Err(CurveError::StorageUnavailable));
    assert!(layout.is_some());
    for (family, curve, peak, controls) in [
        (
            CurveFamily2::QuadraticBezier,
            Curve2::try_from(q.clone()).unwrap(),
            p(2, 2),
            3,
        ),
        (
            CurveFamily2::CubicBezier,
            Curve2::try_from(c.clone()).unwrap(),
            p(3, 3),
            5,
        ),
    ] {
        let point = || match family {
            CurveFamily2::QuadraticBezier => q.point_at(half.clone()),
            _ => c.point_at(half.clone()),
        };
        assert_eq!(refuse(layout, 0, point), Err(CurveError::StorageUnavailable));
        let (retry, denied) = test_allocation::try_refuse(layout, 1, point);
        assert!(denied.is_none());
        assert_eq!(retry.unwrap(), peak);
        let parameter = half.clone().into();
        let query = || curve.point_at(&parameter);
        let error = refuse(layout, 0, query).unwrap_err();
        assert_eq!(error.family(), Some(family));
        assert!(
            matches!(error,ExactCurveError::Blocked(b) if b.reason()==UncertaintyReason::StorageUnavailable && b.operation()==CurveOperation2::Evaluation)
        );
        assert_eq!(query().unwrap().coordinates(), Some(&peak));
        let cut = || match family {
            CurveFamily2::QuadraticBezier => q
                .split_at_exact(half.clone())
                .map(|(a, b)| (a.end().clone(), b.start().clone())),
            _ => c
                .split_at_exact(half.clone())
                .map(|(a, b)| (a.end().clone(), b.start().clone())),
        };
        for skip in 0..controls {
            assert_eq!(refuse(layout, skip, cut), Err(CurveError::StorageUnavailable));
            assert_eq!(cut().unwrap(), (peak.clone(), peak.clone()));
        }
    }
}

/// Exercise actual point owners and both cumulative table allocations.
/// The cubic x = 1 + (2t−1)³ has a stationary midpoint but no
/// reversal. With controls alternating between zero and two, the
/// midpoint rows contain only ones. The folded cubic x = 6t(1−t)
/// reverses at 3/2. Its rational shifts and square roots used to
/// allocate infallibly with the same layout as a point on Linux.
#[test]
fn bezier_measurement_storage_is_retryable() {
    use hypercurve::{
        BezierAreaMomentPrefixSums2, BezierAreaMoments2, BezierAreaPrefixSums2, CubicBezier2,
        CurveFamily2, CurveOperation2, ExactCurveError, Point2, Real,
    };
    use std::alloc::Layout;

    let p = Point2::from_values;
    let half = (Real::one() / Real::from(2)).unwrap();
    let (owner, layout) =
        test_allocation::try_refuse(None, 0, || Point2::try_from([Real::zero(), Real::one()]));
    assert_eq!(owner, Err(CurveError::StorageUnavailable));
    assert!(layout.is_some());
    for (x2, x3, total) in [(2, 0, 3), (0, 2, 2)] {
        let c = CubicBezier2::new(p(0, 0), p(2, 0), p(x2, 0), p(x3, 0));
        let length = || c.refined_length_bounds(1);
        for skip in 0..5 {
            assert_eq!(
                refuse(layout, skip, length),
                Err(CurveError::StorageUnavailable)
            );
        }
        let (result, extra) = test_allocation::try_refuse(layout, 5, length);
        assert!(extra.is_none());
        let bounds = result.unwrap();
        assert_eq!(bounds.lower(), &Real::from(total));
        assert_eq!(bounds.upper(), bounds.lower());

        let prefix = || c.prefix_length_bounds(half.clone());
        for skip in 0..3 {
            let error = refuse(layout, skip, prefix).unwrap_err();
            assert_eq!(error.family(), Some(CurveFamily2::CubicBezier));
            assert!(
                matches!(error,ExactCurveError::Blocked(b) if b.reason()==UncertaintyReason::StorageUnavailable && b.operation()==CurveOperation2::Evaluation)
            );
        }
        let (result, extra) = test_allocation::try_refuse(layout, 3, prefix);
        assert!(extra.is_none());
        let bounds = result.unwrap();
        assert_eq!(bounds.lower(), &(Real::from(total) * &half));
        assert_eq!(bounds.upper(), bounds.lower());

        let table = || BezierAreaMomentPrefixSums2::from_cubics([&c]);
        assert_eq!(
            refuse(
                Some(Layout::array::<BezierAreaMoments2>(2).unwrap()),
                0,
                table
            ),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(table().unwrap().total(), &BezierAreaMoments2::zero());
    }
    let areas = || {
        BezierAreaPrefixSums2::from_contributions([Real::one()].into_iter().filter(|_| true))
    };
    for skip in 0..2 {
        assert_eq!(refuse(None, skip, areas), Err(CurveError::StorageUnavailable));
    }
    assert_eq!(areas().unwrap().prefixes(), &[Real::zero(), Real::one()]);
}

#[path = "../crates/hypercurve/tests/support/rectangle_path.rs"]
mod rectangle_path;

/// A failed edge conversion must leave the benchmark without a
/// fixture. Exercise each of the four curve owners before retrying.
#[test]
fn rectangle_refusal() {
    use hypercurve::{Curve2, LineSeg2, Point2};
    let line =
        LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(4, 0)).unwrap();
    let (outcome, layout) = test_allocation::try_refuse(None, 1, || Curve2::try_from(line));
    assert_eq!(outcome, Err(CurveError::StorageUnavailable));
    assert!(layout.is_some());
    let build = || rectangle_path::rectangle_path(0, 0, 4, 4);
    for skip in 0..4 {
        let err = refuse(layout, skip, build).unwrap_err();
        assert_eq!(
            err.downcast_ref::<CurveError>(),
            Some(&CurveError::StorageUnavailable)
        );
    }
    assert_eq!(build().unwrap().curves().len(), 4);
}

/// The rational line x = y = 2t²/(1+t²) runs from zero to one.
/// Both first moments require a basis list and an augmented row table.
/// Four homogeneous derivative products and two basis products
/// each require a four-scalar row. Refuse all ten allocations, even
/// when the header and scalar layouts coincide.
#[test]
fn rational_moment_table_refusal() {
    use hypercurve::{Point2, RationalQuadraticBezier2, Real};
    let curve = RationalQuadraticBezier2::try_new(
        Point2::from_values(0, 0),
        Point2::from_values(0, 0),
        Point2::from_values(1, 1),
        Real::one(),
        Real::one(),
        Real::from(2),
    )
    .unwrap();
    let headers = std::alloc::Layout::array::<Vec<Real>>(8).unwrap();
    let scalars = std::alloc::Layout::array::<Real>(4).unwrap();
    let query = || curve.area_moments_contribution();
    let check = |layout, count| {
        for skip in 0..count {
            assert_eq!(
                refuse(Some(layout), skip, query),
                Err(CurveError::StorageUnavailable)
            );
        }
        let (answer, extra) = test_allocation::try_refuse(Some(layout), count, query);
        assert!(extra.is_none());
        let moments = answer.unwrap().unwrap();
        let sixth = (Real::one() / Real::from(6)).unwrap();
        assert_eq!(moments.signed_area(), &Real::zero());
        assert_eq!(moments.x_moment(), &sixth);
        assert_eq!(moments.y_moment(), &-sixth);
    };
    if headers == scalars {
        check(headers, 10);
    } else {
        check(headers, 4);
        check(scalars, 6);
    }
}

/// For the unit diagonal with weights 2ⁱ, the cubic weight is (1+t)³.
/// The first moments use thirteen coefficients for its fourth power.
/// A failed basis construction cannot publish just the area.
#[test]
fn cubic_moment_power_refusal() {
    use hypercurve::{Point2, RationalBezier2, Real};
    let curve = RationalBezier2::try_new(
        [0, 0, 0, 1].map(|x| Point2::from_values(x, x)).into(),
        [1, 2, 4, 8].map(Real::from).into(),
    )
    .unwrap();
    let query = || curve.area_moments_contribution();
    let layout = std::alloc::Layout::array::<Real>(13).unwrap();
    assert_eq!(
        refuse(Some(layout), 0, query),
        Err(CurveError::StorageUnavailable)
    );
    let moments = query().unwrap().unwrap();
    let sixth = (Real::one() / Real::from(6)).unwrap();
    assert_eq!(moments.signed_area(), &Real::zero());
    assert_eq!(moments.x_moment(), &sixth);
    assert_eq!(moments.y_moment(), &-sixth);
}

/// The left offset of (t,t²) at distance √2 has its sole cusp at 1/2.
/// Refuse the seven coefficients of (1+4t²)³ and then the equally
/// wide difference K²−S³ before cusp isolation.
#[test]
fn cusp_power_refusal() {
    use hypercurve::{
        BezierParameter2, CurveOperation2, CurveParameterRange2, ExactCurveError, Point2,
        QuadraticBezier2, Real,
    };
    let half = (Real::one() / Real::from(2)).unwrap();
    let curve = QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(half.clone(), Real::zero()),
        Point2::from_values(1, 1),
    );
    let parallel = curve.parallel_left(Real::from(2).sqrt().unwrap()).unwrap();
    let range = CurveParameterRange2::unit();
    let query = || parallel.singularity_analysis(&range);
    let layout = std::alloc::Layout::array::<Real>(7).unwrap();
    for skip in 0..2 {
        assert!(matches!(
            refuse(Some(layout), skip, query),
            Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Classification
                    && b.reason() == UncertaintyReason::StorageUnavailable
        ));
    }
    let analysis = query().unwrap();
    assert!(analysis.source_is_regular());
    assert_eq!(analysis.parallel_cusps(), &[BezierParameter2::Exact(half)]);
}

/// Test the same native cause directly and through a segment, exact operation
/// and sampled region. An enclosing stage cannot change the reason category.
#[test]
fn curve_diagnostics_keep_their_category_across_stages() {
    use ValidationErrorKind as Kind;
    use hypercurve::{CurveOperation2, ExactCurveError, MarchingSquaresError};
    use std::error::Error;
    for (reason, expected) in [
        (
            UncertaintyReason::StorageUnavailable,
            Kind::ResourceUnavailable,
        ),
        (UncertaintyReason::BudgetExhausted, Kind::ResourceExhausted),
        (UncertaintyReason::RealSign, Kind::Undecided),
        (UncertaintyReason::Ordering, Kind::Undecided),
        (UncertaintyReason::Predicate, Kind::Undecided),
        (UncertaintyReason::Boundary, Kind::InvalidInput),
        (UncertaintyReason::Unsupported, Kind::Unsupported),
    ] {
        let cause = CurveError::Blocked { reason };
        let exact = ExactCurveError::Invalid {
            operation: CurveOperation2::Arrangement,
            family: None,
            cause: cause.clone(),
        };
        for wrapper in [
            ValidationError::from(cause.clone()),
            ValidationError::from(exact.clone()),
            ValidationError::from(MarchingSquaresError::Curve(cause.clone())),
            ValidationError::from(MarchingSquaresError::Region(exact)),
        ] {
            assert_eq!(wrapper.kind(), expected, "{wrapper:?}");
            let mut source = wrapper.source().unwrap();
            while let Some(inner) = source.source() {
                source = inner;
            }
            assert_eq!(source.downcast_ref::<CurveError>(), Some(&cause));
        }
    }
}

/// A checked segment reservation has a storage cause even when the
/// marching-squares adapter has no contour to publish.
#[test]
fn curve_diagnostics_preserve_segment_storage() {
    let error = ValidationError::from(hypercurve::MarchingSquaresError::Curve(
        CurveError::StorageUnavailable,
    ));
    assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
}

/// Only ordinary curve defects depend on whether the caller supplied the
/// curve or the sampler constructed it. Specific causes take precedence.
#[test]
fn curve_diagnostics_distinguish_authored_and_sampled_defects() {
    use ValidationErrorKind as Kind;
    use hypercurve::{CurveFamily2, CurveOperation2, ExactCurveError, MarchingSquaresError};
    for (cause, direct, sampled) in [
        (CurveError::ZeroLengthLine, Kind::InvalidInput, Kind::Geometry),
        (CurveError::AmbiguousBulge, Kind::Undecided, Kind::Undecided),
        (
            CurveError::UnsupportedFiniteCurveProjection {
                family: CurveFamily2::RationalBezier,
            },
            Kind::Unsupported,
            Kind::Unsupported,
        ),
    ] {
        let exact = ExactCurveError::Invalid {
            operation: CurveOperation2::Construction,
            family: None,
            cause: cause.clone(),
        };
        assert_eq!(ValidationError::from(cause.clone()).kind(), direct);
        assert_eq!(ValidationError::from(exact.clone()).kind(), direct);
        assert_eq!(
            ValidationError::from(MarchingSquaresError::Curve(cause)).kind(),
            sampled
        );
        assert_eq!(
            ValidationError::from(MarchingSquaresError::Region(exact)).kind(),
            sampled
        );
    }
}
