//! Exhaustion and retry at the tangent predicates consumed by arrangement walks.

use super::exact_real_status_tests::{cubic_power_curve, selected_parameter};
use super::*;
use crate::UncertaintyReason::BudgetExhausted;
use crate::test_support::{after_denial, decided, decided_ok};

/// At 4t³ = π, take v = (1, 3t²) and its positive quarter turn n.
/// The two vectors have positive determinant and zero dot product.
/// Reuse their retained expressions after a failed comparison.
fn with_frame(
    check: impl Fn(&BezierAlgebraicTangentVector2, &BezierAlgebraicTangentVector2, &CurveContext),
) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = selected_parameter(
            vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
            Real::zero(),
            Real::one(),
            &policy,
        );
        let vector = |rotate| {
            let image = decided_ok(
                cubic_power_curve(rotate, 1).tangent_at_algebraic_parameter(&parameter, &policy),
            );
            let vector = BezierAlgebraicTangentVector2::from_image(&image);
            assert!(vector.represented_coordinates().is_none());
            vector
        };
        check(&vector(false), &vector(true), &policy);
    }
}

/// Observe the inner result before the enclosing budget can mask a lost refusal.
/// The same inputs must still yield a decision in a fresh observation.
#[track_caller]
fn retry<T: std::fmt::Debug>(query: impl Fn() -> Classification<T>) -> T {
    after_denial(|| {
        let result = query();
        assert!(
            matches!(result, Classification::Uncertain(BudgetExhausted)),
            "{result:?}"
        );
    });
    decided(query())
}

/// A refused shared-parameter determinant cannot be rescued by field arithmetic.
#[test]
fn endpoint_cross() {
    with_frame(|v, n, policy| {
        assert_eq!(
            retry(|| algebraic_endpoint_tangent_cross_sign(
                v.image().unwrap(),
                n.image().unwrap(),
                policy
            )),
            RealSign::Positive
        );
    });
}

/// Orthogonality is exact but needs a live proof scope.
#[test]
fn retained_dot() {
    with_frame(|v, n, policy| {
        assert_eq!(retry(|| tangent_dot_sign(v, n, policy)), RealSign::Zero);
    });
}

/// The collinear half-turn test must distinguish the base ray from a stationary vector.
#[test]
fn retained_turn() {
    with_frame(|v, n, policy| {
        for (compare, expected) in [
            (
                compare_algebraic_tangent_turn_from_base as fn(_, _, _, _) -> _,
                BezierTangentTurnOrdering2::FirstBeforeSecond,
            ),
            (
                compare_algebraic_tangent_turn_from_base_sign_only,
                BezierTangentTurnOrdering2::FirstBeforeSecond,
            ),
            (
                compare_algebraic_tangent_filled_left_face_sign_only,
                BezierTangentTurnOrdering2::SecondBeforeFirst,
            ),
        ] {
            let report = retry(|| compare(v, v, n, policy));
            assert_eq!(report.status, BezierAlgebraicTangentOrderStatus::Ordered);
            assert_eq!(report.ordering, Some(expected));
        }
    });
}

/// Opposite normal accelerations put the first branch on the positive side.
#[test]
fn curvature() {
    with_frame(|v, n, policy| {
        let opposite = decided(n.negated(policy)).unwrap();
        let report =
            retry(|| compare_algebraic_same_tangent_second_order(v, n, v, &opposite, policy));
        assert_eq!(
            report.status,
            BezierAlgebraicSameTangentOrderStatus::Ordered
        );
        assert_eq!(
            report.ordering,
            Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
        );
    });
}

/// With vanishing acceleration, the two opposite jerks decide the departure sides.
#[test]
fn third_order() {
    with_frame(|v, n, policy| {
        let opposite = decided(n.negated(policy)).unwrap();
        let report =
            retry(|| compare_algebraic_same_tangent_third_order(v, n, v, &opposite, policy));
        assert_eq!(
            report.status,
            BezierAlgebraicSameTangentOrderStatus::Ordered
        );
        assert_eq!(
            report.ordering,
            Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
        );
    });
}

/// Equal speeds and normal accelerations cancel the curvature terms.
/// The first graph derivative of order three is strictly larger.
#[test]
fn equal_curvature() {
    with_frame(|v, n, policy| {
        let opposite = decided(n.negated(policy)).unwrap();
        let report = retry(|| {
            compare_algebraic_equal_curvature_third_order([v, n, n], [v, n, &opposite], policy)
        });
        assert_eq!(
            report.status,
            BezierAlgebraicSameTangentOrderStatus::Ordered
        );
        assert_eq!(
            report.ordering,
            Some(BezierTangentTurnOrdering2::SecondBeforeFirst)
        );
        assert_eq!(
            report.normalized_difference.unwrap().sign,
            Some(Ordering::Greater)
        );
    });
}

/// A right parallel of this positive-curvature jet preserves orientation.
#[test]
fn parallel_scale() {
    with_frame(|v, n, _| {
        assert_eq!(
            retry(|| parallel_speed_ratio_sign(v, n, &-Real::one())),
            RealSign::Positive
        );
    });
}

/// A free enclosure proof is available at a zero ceiling until work is refused.
#[test]
fn represented_sign() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let root = |n: i32| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap();
    let v = BezierAlgebraicTangentVector2::new(root(1), root(0));
    let n = BezierAlgebraicTangentVector2::new(root(0), root(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cross = || tangent_cross_sign(&v, &n, &policy);
        assert_eq!(
            with_budget(WorkBudget::ZERO, cross).result.unwrap(),
            Classification::Decided(RealSign::Positive)
        );
        assert_eq!(retry(cross), RealSign::Positive);
        assert_eq!(retry(|| tangent_dot_sign(&v, &n, &policy)), RealSign::Zero);
    }
}

/// A refused product followed by a missing sum must keep the original
/// cause even after the arithmetic work scope has ended.
#[test]
fn refused_intermediate_product() {
    let mut product = missing_operand_evidence(AlgebraicRootArithmeticOp::Multiply, "denied");
    product.status = AlgebraicRootArithmeticStatus::BudgetExhausted;
    let sum = missing_operand_evidence(AlgebraicRootArithmeticOp::Add, "missing operand");
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            scalar_sign_evidence(vec![product.clone(), sum.clone()], &policy),
            Classification::Uncertain(BudgetExhausted),
        );
    }
}

/// The field can report a resource failure independently of an active
/// work scope. Only a geometric decline may continue to another chart.
#[test]
fn refused_field_calculation() {
    with_frame(|v, _, policy| {
        let speed = decided(norm_squared_sign(v, policy));
        let result = selected_scalar_calculation(&[&speed], |_, _| {
            Err(AlgebraicFieldError::BudgetExhausted)
        });
        assert_eq!(result, Classification::Uncertain(BudgetExhausted));
    });
}

/// The isolator of 1/2 straddles zero. Refusing the comparison must
/// stop tangent ordering before it reports a missing sign.
#[test]
fn root_order_tangent_refusal() {
    let half = crate::test_support::repeated_half_root();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = || super::represented_sign(&half, &policy);
        assert_eq!(
            crate::bezier_offset::refuse_comparison_row(sign),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        after_denial(|| assert_eq!(sign(), Classification::Uncertain(BudgetExhausted)));
        assert_eq!(decided(sign()), Some(Ordering::Greater));
    }
}

/// Retaining the two source vectors is part of the sign evidence.
/// A denied owner cannot leave a positive dot product without its inputs.
#[test]
fn refused_bilinear_owner() {
    with_frame(|v, _, policy| {
        let query = || norm_squared_sign(v, policy);
        assert_eq!(
            crate::storage::refuse_box_for::<RetainedTangentBilinear, _>(query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let speed = decided(query());
        assert_eq!(speed.sign, Some(Ordering::Greater));
        assert!(matches!(speed.value, Some(TangentScalar::Bilinear(_))));
    });
}

/// Lose the operand table or a coordinate map while embedding the
/// positive squared speed. A retry must still admit the selected scalar
/// in a fresh field and certify the same sign.
#[test]
fn refused_selected_rows() {
    with_frame(|v, _, policy| {
        let speed = decided(norm_squared_sign(v, policy));
        let query = || selected_scalar_calculation(&[&speed], |_, values| Ok(values[0].clone()));
        let unavailable = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        assert_eq!(
            crate::storage::refuse_workspace_for::<AlgebraicFieldValue, _>(1, query),
            unavailable,
        );
        let (x, y, d) = v.image().unwrap().coordinate_polynomials();
        let lengths = [x.len(), d.len(), y.len(), d.len()];
        for (i, len) in lengths.iter().copied().enumerate() {
            let skip = lengths[..i].iter().filter(|&&n| n == len).count();
            assert_eq!(
                crate::storage::interrupt_workspace_for::<Real, _>(len, skip, None, query),
                unavailable,
            );
        }
        let retry = decided(query()).unwrap();
        assert_eq!(retry.sign, Some(Ordering::Greater));
        let value = retry.selected_scalar().unwrap();
        let mut field = AlgebraicField::from_value(value).unwrap();
        assert_eq!(field.sign(value), Ok(Ordering::Greater));
    });
}
