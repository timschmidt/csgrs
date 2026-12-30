//! Allocation, cancellation and identity across polynomial point operations.

use super::*;
use crate::storage::{interrupt_owner as owner, refuse_workspace_for as refuse};
use crate::test_support::{
    assert_same_point, assert_storage_blocker as blocked, bivariate as p,
    check_rational_dispatch as trace, cube_root_half_point, decided_ok, point,
};
use crate::{CurvePointDefinition2, RationalMap2};
use CurveOperation2::{Construction, Evaluation};

/// Select (2,7) from two different exact points. The unused coordinates
/// differ so that interchanging sources or axes changes the result.
fn pair() -> CurvePointDefinition2 {
    CurvePointDefinition2::RationalQueryPair {
        sources: [point(2, 3).into(), point(5, 7).into()],
        numerators: [p(&[&[], &[1]]), p(&[&[0, 1]])],
        denominators: [p(&[&[1]]), p(&[&[1]])],
    }
}

/// Unit-weight translation from (2,7) to (3,7).
fn step() -> RationalMap2 {
    RationalMap2::new([p(&[&[1], &[1]]), p(&[&[0, 1]])], p(&[&[1]]))
}

/// The inner joint recipe and its outer point previously aborted on
/// allocation refusal. Neither may publish a result after cancellation.
#[test]
fn joint_point_owners() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let definition = pair();
        let build = || definition.clone().into_point();
        let recipe = |cancel| owner::<JointQueries2, _>(0, cancel, build);
        let point_owner = |cancel| owner::<PolynomialPoint2, _>(0, cancel, build);
        for run in [&recipe as &dyn Fn(_) -> _, &point_owner] {
            blocked(run(None), Construction);
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(
                    matches!(run(Some(token.clone())),Err(ExactCurveError::Blocked(b))
                    if b.operation()==Construction && b.reason()==UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
        let original = crate::evaluate_under(policy.predicate_policy(), build)
            .certified()
            .unwrap()
            .unwrap();
        let expected = point(2, 7).into();
        assert_same_point(&original, &expected, &policy);
        assert_same_point(
            &original.definition().unwrap().into_point().unwrap(),
            &expected,
            &policy,
        );
        let map = step();
        let apply = || original.rational_image(&map);
        blocked(owner::<PointMap, _>(0, None, apply), Construction);
        blocked(owner::<PolynomialPoint2, _>(0, None, apply), Construction);
        let image = apply().unwrap();
        blocked(
            owner::<PolynomialPoint2, _>(0, None, || image.definition()),
            Evaluation,
        );
        let replay = image.definition().unwrap().into_point().unwrap();
        assert_same_point(&replay, &point(3, 7).into(), &policy);
        assert_same_point(&original, &expected, &policy);
    }
}

/// A failed coordinate grid or either corner of a source or image box
/// must reach the public evaluator. The retry encloses the same point.
#[test]
fn joint_point_bounds_storage() {
    use crate::bbox::tests::refuse_bound_point;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = pair().into_point().unwrap();
        let image = source.rational_image(&step()).unwrap();
        for (value, x, counts) in [(&source, 2, (0, 6)), (&image, 3, (0, 39))] {
            let bounds = || value.bounds();
            blocked(refuse::<Vec<Real>, _>(2, bounds), Evaluation);
            for skip in 0..2 {
                blocked(refuse_bound_point(skip, bounds), Evaluation);
            }
            let answer = trace(counts, || {
                crate::evaluate_under(policy.predicate_policy(), bounds)
            });
            let bounds = answer.certified().unwrap().unwrap();
            // The first enclosure doubles until it brackets each
            // coordinate. Midpoints 6 and 7 then recover y exactly.
            assert_eq!(bounds.min(), &point(2, 4));
            assert_eq!(bounds.max(), &point(if x == 2 { 2 } else { 4 }, 8));
            let CurvePointData2::Polynomial(selected) = &value.0 else {
                panic!("missing polynomial point")
            };
            let bounds = crate::test_support::decided(selected.bounds(2, &policy));
            assert_eq!(bounds.min(), &point(x, 7));
            assert_eq!(bounds.max(), &point(x, 7));
        }
        let native = trace((10, 36), cube_root_half_point);
        let translated = native.rational_image(&step()).unwrap();
        for skip in 0..4 {
            blocked(refuse_bound_point(skip, || translated.bounds()), Evaluation);
        }
        let bounds = translated.bounds().unwrap();
        assert_eq!(bounds.min().x(), &r!(3 / 2));
        assert_eq!(bounds.max().x(), &r!(3 / 2));
    }
}

/// The retained image is (3,7). Recover both coordinates, the affine
/// value 20 and the zero circle residual 3² + (7−3)² − 25.
#[test]
fn joint_point_query_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let image = pair()
            .into_point()
            .unwrap()
            .rational_image(&step())
            .unwrap();
        let CurvePointData2::Polynomial(value) = &image.0 else {
            panic!("missing polynomial image")
        };
        let x = || value.coordinate_parameter(Axis2::X, &policy);
        let y = || value.coordinate_parameter(Axis2::Y, &policy);
        let affine = || value.affine_parameter(&[1.into(), 2.into(), 3.into()], &policy);
        let sign = || value.affine_order(&1.into(), &2.into(), &17.into(), &policy);
        let circle = || value.circle_residual_sign(&point(0, 3), &25.into(), &policy);
        let unavailable = UncertaintyReason::StorageUnavailable;
        for attempt in [
            refuse::<Vec<Real>, _>(2, x),
            refuse::<Real, _>(2, y),
            refuse::<Vec<Real>, _>(2, affine),
            owner::<PolynomialPoint2, _>(0, None, x),
        ] {
            assert!(matches!(attempt,Ok(Classification::Uncertain(reason)) if reason==unavailable));
        }
        assert_eq!(
            refuse::<Vec<Real>, _>(2, sign).unwrap(),
            Classification::Uncertain(unavailable)
        );
        assert_eq!(
            refuse::<Vec<Real>, _>(3, circle).unwrap(),
            Classification::Uncertain(unavailable)
        );
        let n = p(&[&[], &[1]]);
        let d = p(&[&[1]]);
        assert!(matches!(
            owner::<PolynomialPoint2, _>(0, None, || value.source_query(&n, &d)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        for (parameter, expected) in [
            (trace((0, 19), x), 3),
            (y(), 7),
            (trace((0, 29), affine), 20),
        ] {
            assert_eq!(
                decided_ok(parameter)
                    .compare(&Real::from(expected).into())
                    .unwrap(),
                Ordering::Equal
            );
        }
        assert_eq!(decided_ok(trace((0, 23), sign)), Ordering::Equal);
        assert_eq!(
            decided_ok(trace((0, 53), circle)),
            hyperreal::RealSign::Zero
        );
    }
}

/// Over x = 2 the equation y² = 1 has two distinct real roots.
/// Refusing the second owner must drop the first unpublished point.
#[test]
fn native_fiber_point_owners() {
    let interval = |lower: i32, upper: i32| IsolatedRootInterval {
        lower: lower.into(),
        upper: upper.into(),
        exact_root: None,
        distinct_root_count: 1,
    };
    let roots = [interval(-2, 0), interval(0, 2)];
    let build = || {
        PolynomialPoint2::from_fiber(p(&[&[-1, 0, 1]]), BezierParameter2::Exact(2.into()), &roots)
    };
    blocked(refuse::<Real, _>(2, build), Construction);
    for skip in 0..2 {
        blocked(
            owner::<PolynomialPoint2, _>(skip, None, build),
            Construction,
        );
    }
    let points = build().unwrap();
    assert_eq!(points.len(), 2);
    for (source, y) in points.iter().zip([-1, 1]) {
        assert_same_point(source, &point(2, y).into(), &CurveContext::STRICT);
    }
}

/// A line at the ordinate u of (1/2,u) returns (1+2u,1), so
/// (x−1)³ = 4. Refusal must be attributed to evaluating the line.
#[test]
fn polynomial_line_image_owners() {
    let u = cube_root_half_point()
        .affine_form(0.into(), 1.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(u.affine_form_source().is_some());
    let line = crate::Curve2::try_from(crate::LineSeg2::try_new(point(1, 1), point(3, 1)).unwrap())
        .unwrap();
    let evaluate = || line.point_at(&u);
    for error in [
        owner::<PointMap, _>(0, None, evaluate),
        owner::<PolynomialPoint2, _>(0, None, evaluate),
    ] {
        assert!(
            matches!(&error,Err(ExactCurveError::Blocked(b)) if b.family()==Some(crate::CurveFamily2::Line))
        );
        blocked(error, Evaluation);
    }
    let image = evaluate().unwrap();
    for residual in [p(&[&[-5], &[3], &[-3], &[1]]), p(&[&[-1, 1]])] {
        assert_eq!(
            image
                .rational_form(residual, p(&[&[1]]))
                .unwrap()
                .compare_to_real(&0.into())
                .unwrap(),
            Ordering::Equal
        );
    }
}

/// (x(1+x),y(1+x))/(1+x) is the identity on this box.
/// Both the first interval image and the sharper affine image need two
/// corners. The exact scalar image also needs its own point owner.
#[test]
fn rational_image_box_owners() {
    use crate::bbox::tests::refuse_bound_point;
    use crate::bezier_offset::{matching_rows, refuse_matching_row};
    let map = RationalMap2::new(
        [p(&[&[], &[1], &[1]]), p(&[&[0, 1], &[0, 1]])],
        p(&[&[1], &[1]]),
    );
    let domain = Aabb2::new_unchecked(point(1, 2), point(2, 3));
    let run = || map.propagated_bounds(&domain);
    for skip in 0..4 {
        blocked(refuse_bound_point(skip, run), Construction);
    }
    assert_eq!(run().unwrap(), domain);
    let exact: CurvePoint2 = point(2, 3).into();
    let image = || exact.rational_image(&map);
    let calls = matching_rows::<(usize, [Real; 2])>(1, || drop(image().unwrap()));
    blocked(
        refuse_matching_row::<(usize, [Real; 2]), _>(1, calls - 1, image),
        Construction,
    );
    assert_same_point(&image().unwrap(), &exact, &CurveContext::STRICT);
}
