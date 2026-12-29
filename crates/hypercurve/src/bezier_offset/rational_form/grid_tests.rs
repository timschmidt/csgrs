//! Reservation and algebra checks for shared projections and their consumers.

use super::*;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, bivariate, check_rational_dispatch, decided_ok, point};
use std::cmp::Ordering;

/// The displacement (3,4) projects positively along (1,1). Both
/// original grids must be available even when the operands are exact.
#[test]
fn projection_and_displacement() {
    let a = point(3, 4).into();
    let b = point(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let order = || common_point_linear_order(&a, &b, &Real::one(), &Real::one(), &policy);
        let delta = || common_point_constant_displacement(&a, &b, &policy);
        for skip in [0, 1] {
            assert_eq!(
                interrupt_workspace_for::<Vec<Real>, _>(2, skip, None, order).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                interrupt_workspace_for::<Vec<Real>, _>(2, skip, None, delta).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        after_denial(|| {
            assert_eq!(
                order().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                delta().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 8), order)),
            Ordering::Greater
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 12), delta)),
            Some((3.into(), 4.into()))
        );
    }
}

/// The stored sixth power cancels exactly. Subtraction still needs
/// all seven slots of the result row before it can expose that zero.
#[test]
fn difference_row() {
    let source: CurvePoint2 = point(1, 1).into();
    let form = || {
        PointFormSource2::new(
            source.clone(),
            bivariate(&[&[1, 2, 3, 4, 5, 6, 7]]),
            bivariate(&[&[1]]),
        )
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (a, b) = (form(), form());
        let result =
            refuse_matching_row::<Real, _>(7, 0, || point_form_difference(a, b, &policy)).unwrap();
        assert!(matches!(
            result,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let zero = decided_ok(point_form_difference(form(), form(), &policy));
        assert_eq!(zero.numerator, bivariate(&[&[0; 7]]));
        assert_eq!(zero.denominator, bivariate(&[&[1]]));
    }
}

/// The dot product of (P,P) with itself is 2P². The degree-twelve
/// row has leading coefficient 98. No intermediate vector is needed.
#[test]
fn dot_product_storage() {
    let source: CurvePoint2 = point(3, 4).into();
    let form = || {
        PointFormSource2::new(
            source.clone(),
            bivariate(&[&[1, 2, 3, 4, 5, 6, 7]]),
            bivariate(&[&[1]]),
        )
    };
    let vector = [form(), form()];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let dot = || point_form_dot(&vector, &vector, &policy);
        assert_eq!(
            matching_rows::<PointFormSource2>(2, || {
                let _ = decided_ok(dot());
            }),
            0
        );
        assert!(matches!(
            refuse_matching_row::<Real, _>(13, 0, dot).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let square = decided_ok(check_rational_dispatch((0, 100), dot));
        assert_eq!(
            square.numerator,
            bivariate(&[&[2, 8, 20, 40, 70, 112, 168, 208, 230, 232, 212, 168, 98]])
        );
        assert_eq!(square.denominator, bivariate(&[&[1]]));
    }
}

/// Moving the weight y of 3/y into the numerator of (2/x)/(3/y)
/// must not admit y=0. The stored quotient is 2y²/(3xy).
#[test]
fn division_keeps_both_weights() {
    let source: CurvePoint2 = point(4, 5).into();
    let divide = || {
        let a = PointFormSource2::new(source.clone(), bivariate(&[&[2]]), bivariate(&[&[0], &[1]]));
        let b = PointFormSource2::new(source.clone(), bivariate(&[&[3]]), bivariate(&[&[0, 1]]));
        guarded_quotient(a, b)
    };
    let quotient = crate::test_support::decided(divide());
    assert_eq!(quotient.numerator, bivariate(&[&[0, 0, 2]]));
    assert_eq!(quotient.denominator, bivariate(&[&[0, 0], &[0, 3]]));
}

/// Centers five units apart with radii three and two are externally
/// tangent. A blocked projection is distinct from a zero discriminant.
#[test]
fn circle_discriminant() {
    let a = point(3, 4).into();
    let b = point(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let discriminant = || {
            common_point_circle_pair_discriminant_sign(
                &a,
                &b,
                &Real::from(9),
                &Real::from(4),
                &policy,
            )
        };
        assert_eq!(
            refuse_workspace_for::<Vec<Real>, _>(2, discriminant).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 20), discriminant)),
            RealSign::Zero
        );
    }
}
