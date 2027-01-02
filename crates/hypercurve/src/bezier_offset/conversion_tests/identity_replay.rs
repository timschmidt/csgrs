//! Point identity and coordinate decisions at the shared work boundary.

use super::*;
use crate::test_support::after_denial;
use crate::{CurveOperation2, ExactCurveError};

/// The public comparison must identify the operation and the exhausted
/// work scope before any shortcut can report equality or separation.
fn check_equality(first: &CurvePoint2, second: &CurvePoint2, expected: bool) {
    for (a, b) in [(first, second), (second, first)] {
        after_denial(|| {
            assert!(matches!(
                a.coincides_with(b),
                Err(ExactCurveError::Blocked(reason))
                    if reason.operation() == CurveOperation2::Classification
                        && reason.reason() == UncertaintyReason::BudgetExhausted
            ));
        });
        assert_eq!(a.coincides_with(b), Ok(expected));
    }
}

/// Sharing the handle removes the need to compare coordinates but
/// still requires a live observation.
#[test]
fn shared_point() {
    let point = CurvePoint2::from(pt!(2, -1));
    check_equality(&point, &point, true);
}

/// Two independently constructed scalar points can coincide.
#[test]
fn independent_points() {
    check_equality(&pt!(-1, 3).into(), &pt!(-1, 3).into(), true);
}

/// The squared distance is positive. A refused observation must not
/// publish that sign as a completed separation.
#[test]
fn distinct_points() {
    check_equality(&pt!(-1, 3).into(), &pt!(2, 3).into(), false);
}

/// Check the image admission entry point directly, including when
/// the point has neither a denominator nor a selected parameter.
#[test]
fn exact_admission() {
    let point = CurvePoint2::from(pt!(2, -1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        after_denial(|| {
            assert_eq!(
                point.validate_image(&policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            );
        });
        assert_eq!(
            point.validate_image(&policy).unwrap(),
            Classification::Decided(())
        );
    }
}

/// The independent coordinate path already reports the shared
/// refusal. Require the same result for both coordinate axes.
#[test]
fn scalar_order() {
    let a = CurvePoint2::from(pt!(-1, 3));
    let b = CurvePoint2::from(pt!(2, 3));
    for (axis, order) in [
        (Axis2::X, std::cmp::Ordering::Less),
        (Axis2::Y, std::cmp::Ordering::Equal),
    ] {
        after_denial(|| {
            assert!(matches!(
                a.compare_coordinate(&b, axis),
                Err(ExactCurveError::Blocked(reason))
                    if reason.reason() == UncertaintyReason::BudgetExhausted
            ));
        });
        assert_eq!(a.compare_coordinate(&b, axis), Ok(order));
    }
}

/// Rebuild a rational visit from a selected root without a cached point.
fn selected_identity() -> CurvePoint2 {
    BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        carrier_replay::qualified_root(),
        None,
        Real::one(),
    )
    .unwrap()
    .into()
}

/// The selected visit at 1/2 is (−3/10,3/5). Either operand order
/// must retain the root's qualification after a refused attempt.
#[test]
fn selected_equality() {
    let point = selected_identity();
    let expected = CurvePoint2::from(Point2::new(r!(-3 / 10), r!(3 / 5)));
    for (a, b) in [(&point, &expected), (&expected, &point)] {
        assert!(qualified_replay(|| Ok(
            a.same_point(b, &CurveContext::APPROXIMATE_512)
        )));
    }
}

/// The retained chart alone suffices for each coordinate comparison.
/// Exercise recovery twice, including an unrelated point with the same Y.
#[test]
fn selected_order() {
    let point = selected_identity();
    let other = CurvePoint2::from(Point2::new(r!(0), r!(3 / 5)));
    for (axis, order) in [
        (Axis2::X, std::cmp::Ordering::Less),
        (Axis2::Y, std::cmp::Ordering::Equal),
    ] {
        for (a, b, expected) in [(&point, &other, order), (&other, &point, order.reverse())] {
            assert_eq!(
                qualified_replay(|| algebraic_chord_point_coordinate_order(
                    a,
                    b,
                    axis,
                    &CurveContext::APPROXIMATE_512
                )),
                expected
            );
        }
    }
}

/// A zero ceiling only blocks work that is actually charged. Constant
/// evidence, including a negative result, should still be usable.
#[test]
fn zero_without_denial() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let a = CurvePoint2::from(pt!(0, 0));
    let b = CurvePoint2::from(pt!(0, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || [a.same_point(&a, &policy), a.same_point(&b, &policy)];
        assert_eq!(
            with_budget(WorkBudget::ZERO, query).result.unwrap(),
            [
                Classification::Decided(true),
                Classification::Decided(false)
            ]
        );
    }
}

/// Keep the permission of the independent root through the identity
/// transformation. The stale request must not look like a missing chart.
#[test]
fn selected_recovery() {
    let derived = BezierAlgebraicCuspChordDerivedPoint2::from_mapped_source(
        carrier_replay::qualified_root(),
        None,
        Real::one(),
    )
    .unwrap();
    let permit = CurveContext::APPROXIMATE_512;
    chord_contact_replay::check_optional_contact(
        || {
            derived.identity_source_point(&permit).map(|value| {
                value.map(|point| {
                    let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = point else {
                        panic!("the selected visit must retain its original image");
                    };
                    point.data.policy
                })
            })
        },
        permit,
    );
}

/// A common root and an identical affine map provide a positive
/// equality proof. The underlying observation must still be live.
#[test]
fn selected_self() {
    let point = selected_identity();
    assert!(qualified_replay(|| Ok(
        point.same_point(&point, &CurveContext::APPROXIMATE_512)
    )));
}

/// An algebraic intersection compared with itself and with its exact
/// coordinates must follow the same refusal and retry rules.
#[test]
fn retained_chord() {
    let contact = CurvePoint2::from(cusp_contact::vertical_contact(2, &CurveContext::STRICT));
    check_equality(&contact, &contact, true);
    check_equality(&contact, &pt!(0, 1).into(), true);
    check_equality(&contact, &pt!(1, 1).into(), false);
}

/// An exhausted scalar comparison cannot be rescued by a recognized
/// projection on the other axis. Both explicit refusal channels count.
#[test]
fn axis_refusal() {
    use std::cmp::Ordering::Less;
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        for refused_axis in [Axis2::X, Axis2::Y] {
            for error in [false, true] {
                let mut seen = Vec::new();
                assert_eq!(
                    exact_point_matches_axes(&pt!(3, 4), |axis, _| {
                        seen.push(axis);
                        if axis != refused_axis {
                            Ok(Classification::Decided(Less))
                        } else if error {
                            Err(CurveError::Blocked { reason })
                        } else {
                            Ok(Classification::Uncertain(reason))
                        }
                    }),
                    Classification::Uncertain(reason)
                );
                assert_eq!(seen.last(), Some(&refused_axis));
            }
        }
    }
}

/// The same selected root with opposite homogeneous weights represents
/// the same affine point. Perturbing either numerator changes the point.
#[test]
fn signed_images() {
    use super::super::projective_gauge_tests::gauged_point;
    let a = gauged_point(0, 1, -1);
    check_equality(&a, &gauged_point(0, 1, 1), true);
    check_equality(&a, &gauged_point(1, 1, 1), false);
    check_equality(&a, &gauged_point(0, 2, 1), false);
}

/// A vanishing difference of cross products still consumes the shared
/// parameter. Check the direct local proof before public dispatch.
#[test]
fn shared_parameter_points() {
    use super::super::projective_gauge_tests::gauged_point;
    let a = gauged_point(0, 1, -1);
    let b = gauged_point(0, 1, 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let prove = || {
            a.as_algebraic()
                .unwrap()
                .same_retained_rational_point(b.as_algebraic().unwrap(), &policy)
                .unwrap()
        };
        after_denial(|| {
            assert_eq!(
                prove(),
                Some(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(prove(), Some(Classification::Decided(true)));
    }
}
