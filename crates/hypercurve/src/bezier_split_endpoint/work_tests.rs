//! Publication and retry at a selected cut, including shared image caches.

use super::*;
use crate::storage::{interrupt_owner, refuse_box_for};
use crate::test_support::{after_denial, decided_ok, sqrt_half_parameter};
use crate::{
    BezierParameter2, BezierParameterRange2, BezierSplitFragment2, CurveError, Point2, Real,
    UncertaintyReason::{BudgetExhausted, StorageUnavailable},
};

/// C(t) = (2t², 4t²) sends the positive root of 2t² − 1 to (1, 2).
fn quadratic_line() -> BezierSubcurve2 {
    BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(2, 4)))
}

/// Check both coordinates and the signs of the two nonzero velocity components.
fn check_image(image: &BezierAlgebraicEndpointImage2, policy: &CurveContext) {
    assert_eq!(
        decided_ok(image.point()).exact_point(policy).unwrap(),
        Some(pt!(1, 2))
    );
    let tangent = decided_ok(image.tangent());
    for x in [true, false] {
        assert_eq!(
            decided_ok(tangent.coordinate_sign(x, policy)),
            crate::RealSign::Positive
        );
    }
}

/// Both materialized and lazily populated images must observe a stopped scope.
/// A later read through a clone still sees the same point and velocity.
#[test]
fn endpoint_warm_denial() {
    let source = quadratic_line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        let lazy = crate::test_support::decided(
            BezierAlgebraicEndpointImage2::from_source_curve_first_order(&source, &root, &policy),
        );
        let eager = decided_ok(BezierAlgebraicEndpointImage2::from_source_curve(
            &source, &root, &policy,
        ));
        for image in [lazy, eager] {
            check_image(&image, &policy);
            let shared = image.clone();
            after_denial(|| {
                assert_eq!(
                    shared.point(),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
                assert_eq!(
                    shared.tangent(),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
            });
            check_image(&shared, &policy);
        }
    }
}

/// A refused source box must withhold both fragments. A live retry shares
/// the selected image across the cut and evaluates it in the original chart.
#[test]
fn endpoint_split_box() {
    let source = quadratic_line();
    let range = BezierParameterRange2::from_exact(r!(0), r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cuts = [BezierParameter2::Algebraic(sqrt_half_parameter())];
        let split = || source.split_at_parameters_refined(&range, &cuts, &policy);
        assert!(matches!(
            refuse_box_for::<BezierSubcurve2, _>(split),
            Ok(Classification::Uncertain(StorageUnavailable))
        ));
        let children = decided_ok(split());
        let [
            BezierSplitFragment2::RetainedBezier {
                end_image: Some(left),
                ..
            },
            BezierSplitFragment2::RetainedBezier {
                start_image: Some(right),
                ..
            },
        ] = children.fragments()
        else {
            panic!("expected two retained children")
        };
        assert!(Arc::ptr_eq(&left.data, &right.data));
        check_image(left, &policy);
    }
}

/// The last owner is fallible even after eager derivative construction.
/// Cancellation at this allocation must drop the unpublished result.
#[test]
fn endpoint_eager_owner() {
    let source = quadratic_line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        let make = || BezierAlgebraicEndpointImage2::from_source_curve(&source, &root, &policy);
        assert_eq!(
            interrupt_owner::<BezierAlgebraicEndpointImageData, _>(0, None, make),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        let token = crate::CancellationToken::new();
        let run = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_owner::<BezierAlgebraicEndpointImageData, _>(
                        0,
                        Some(token.clone()),
                        make
                    ),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
            },
        );
        assert_eq!(
            run.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        check_image(&decided_ok(make()), &policy);
    }
}

/// Restriction keeps a lazy selected endpoint even when traversal is reversed.
/// Losing the owner cannot turn that endpoint into a scalar or absent image.
#[test]
fn endpoint_restriction_owner() {
    let support = crate::curve_support::CurveSupport2::Bezier(quadratic_line());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let range = crate::CurveParameterRange2::new_validated(
            BezierParameter2::Algebraic(sqrt_half_parameter()).into(),
            Real::one().into(),
        );
        let restrict = || support.restrict_certified(range.clone(), None, true, &policy);
        assert_eq!(
            interrupt_owner::<BezierAlgebraicEndpointImageData, _>(0, None, restrict).unwrap_err(),
            CurveError::StorageUnavailable
        );
        let BezierSplitFragment2::RetainedBezier {
            start_image: Some(image),
            reversed: true,
            ..
        } = restrict().unwrap()
        else {
            panic!("expected a reversed restriction")
        };
        assert!(image.is_lazy_first_order());
        check_image(&image, &policy);
    }
}

/// The identity restriction of an ordinary quadratic still publishes a fragment.
#[test]
fn support_identity_denial() {
    use crate::curve_support::CurveSupport2;
    let support = CurveSupport2::Bezier(quadratic_line());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build =
            || support.restrict_with_policy(crate::CurveParameterRange2::unit(), None, false, &ctx);
        after_denial(|| {
            assert_eq!(
                build().unwrap_err(),
                crate::ExactCurveError::blocked(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::QuadraticBezier,
                    BudgetExhausted
                )
            )
        });
        let BezierSplitFragment2::Materialized { curve, .. } = build().unwrap() else {
            panic!()
        };
        assert_eq!(curve, quadratic_line());
    }
}

/// A scalar evaluation at zero has no geometric ambiguity.
#[test]
fn support_value_denial() {
    let support = crate::curve_support::CurveSupport2::Bezier(quadratic_line());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = || support.point_at(&Real::zero(), &ctx);
        after_denial(|| assert_eq!(point(), Ok(Classification::Uncertain(BudgetExhausted))));
        assert_eq!(decided_ok(point()), pt!(0, 0));
    }
}

/// The derivative of (2t²,4t²) at one is (4,8).
#[test]
fn support_velocity_denial() {
    let support = crate::curve_support::CurveSupport2::Bezier(quadratic_line());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let velocity = || support.derivative_at(&Real::one(), &ctx);
        after_denial(|| assert_eq!(velocity(), Ok(Classification::Uncertain(BudgetExhausted))));
        let tangent = decided_ok(velocity());
        assert_eq!(tangent.dx(), &r!(4));
        assert_eq!(tangent.dy(), &r!(8));
    }
}

/// The same support has a polynomial representation with all weights one.
#[test]
fn support_rational_denial() {
    let support = crate::curve_support::CurveSupport2::Bezier(quadratic_line());
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let component = || support.exact_rational_component(&ctx);
        after_denial(|| assert_eq!(component(), Ok(Classification::Uncertain(BudgetExhausted))));
        let curve = decided_ok(component()).unwrap();
        assert_eq!(curve.start(), &pt!(0, 0));
        assert_eq!(curve.end(), &pt!(2, 4));
    }
}
