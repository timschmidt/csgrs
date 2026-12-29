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
    let v = BezierAlgebraicTangentVector2::new(root(1), root(0)).unwrap();
    let n = BezierAlgebraicTangentVector2::new(root(0), root(1)).unwrap();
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

/// Build an integral Cartesian vector without selecting a derivative map.
fn cartesian(x: i32, y: i32) -> BezierAlgebraicTangentVector2 {
    let root = |n| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap();
    BezierAlgebraicTangentVector2::new(root(x), root(y)).unwrap()
}

/// Losing the coordinate pair after negation must preserve the original
/// oriented ray. An independent retry reverses it exactly once.
#[test]
fn reversed_pair() {
    let v = cartesian(1, 0);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let reverse = || v.negated(&policy);
        assert_eq!(
            crate::storage::interrupt_owner::<
                (AlgebraicRootRepresentation, AlgebraicRootRepresentation),
                _,
            >(0, None, reverse),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let opposite = decided(crate::test_support::check_rational_dispatch(
            (0, 0),
            reverse,
        ))
        .unwrap();
        assert_eq!(opposite, cartesian(-1, 0));
        assert_eq!(decided(opposite.negated(&policy)), Some(v.clone()));
    }
}

/// The first power and the selected result reuse existing polynomials.
/// Keep the full report and use the selected root after moving the history.
#[test]
fn borrowed_tangent_roots() {
    let root = crate::test_support::repeated_half_root();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let power = power_representation(&root, 1, &policy).unwrap();
        assert!(power.arithmetic.is_empty());
        assert!(std::ptr::eq(power.representation().unwrap(), &root));
        let report = AlgebraicRootArithmeticReport {
            operation: AlgebraicRootArithmeticOp::Multiply,
            status: AlgebraicRootArithmeticStatus::ComputedRepresentation,
            result_representation: Some(root.clone()),
            exact_result: None,
            message: None,
        };
        for skip in 0..2 {
            let retry = vec![report.clone()];
            assert_eq!(
                crate::bezier_offset::refuse_matching_row::<Real, _>(
                    root.polynomial_coefficients.len(),
                    skip,
                    || scalar_sign_evidence(retry, &policy)
                ),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        let history = vec![report];
        let evidence = decided(scalar_sign_evidence(history, &policy));
        assert_eq!(evidence.sign, Some(Ordering::Greater));
        let selected = evidence.represented_scalar().unwrap();
        assert!(std::ptr::eq(
            selected,
            evidence.arithmetic[0]
                .result_representation
                .as_ref()
                .unwrap()
        ));
        assert_eq!(selected, &root);
        assert_eq!(
            decided(super::represented_sign(selected, &policy)),
            Some(Ordering::Greater)
        );
    }
}

/// A three-report refusal must prevent fallback to the available
/// enclosure. Successful retries retain 1, 1 and 2 in operation order.
#[test]
fn product_rows() {
    let a = cartesian(1, 0);
    let b = cartesian(1, 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for i in 0..3 {
            let query = || match i {
                0 => cross_sign(&a, &b, &policy, true),
                1 => dot_sign(&a, &b, &policy, true),
                _ => norm_squared_sign(&b, &policy),
            };
            assert_eq!(
                crate::storage::refuse_workspace_for::<AlgebraicRootArithmeticReport, _>(3, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
            );
            let result = decided(crate::test_support::check_rational_dispatch((0, 2), query));
            assert_eq!(result.sign, Some(Ordering::Greater));
            assert_eq!(result.arithmetic.len(), 3);
            assert_eq!(
                result.represented_scalar().unwrap().exact_point_witness(),
                Some(&Real::from(if i == 2 { 2 } else { 1 }))
            );
        }
        let enclosure = decided(cross_sign(&a, &b, &policy, false));
        assert_eq!(enclosure.sign, Some(Ordering::Greater));
        assert!(matches!(
            enclosure.message,
            Some(Cow::Borrowed(
                "cross-product sign from coordinate root enclosures"
            ))
        ));
        assert!(enclosure.arithmetic.is_empty());
    }
}

/// The two curvature numerators have magnitudes one and two. Refuse
/// their nine-step comparison or any of the three graph history joins.
/// Equal normal jerk gives a tie even when tangential jerk differs.
#[test]
fn derivative_rows() {
    use crate::test_support::check_rational_dispatch;
    let a = cartesian(1, 0);
    let b = cartesian(1, 1);
    let c = cartesian(0, 1);
    let d = cartesian(0, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let second = || compare_algebraic_same_tangent_second_order(&a, &b, &a, &d, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<AlgebraicRootArithmeticReport, _>(9, second),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let result = decided(check_rational_dispatch((0, 16), second));
        assert_eq!(
            result.ordering,
            Some(BezierTangentTurnOrdering2::FirstBeforeSecond)
        );
        let delta = result.normalized_difference.unwrap();
        assert_eq!(delta.arithmetic.len(), 9);
        assert_eq!(
            delta.represented_scalar().unwrap().exact_point_witness(),
            Some(&Real::from(-3))
        );
        let third =
            || compare_algebraic_equal_curvature_third_order([&a, &b, &c], [&a, &b, &b], &policy);
        for skip in 0..3 {
            assert_eq!(
                crate::storage::interrupt_growth::<AlgebraicRootArithmeticReport, _>(
                    skip, None, third
                ),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        let tie = decided(check_rational_dispatch((0, 28), third));
        assert_eq!(
            tie.status,
            BezierAlgebraicSameTangentOrderStatus::SameDirection
        );
        assert_eq!(tie.ordering, None);
        let delta = tie.normalized_difference.unwrap();
        assert_eq!(delta.arithmetic.len(), 7);
        assert_eq!(delta.sign, Some(Ordering::Equal));
    }
}

/// An inconclusive arithmetic step keeps its diagnostic in the original
/// report and in the scalar evidence. Denying either copy is a resource
/// failure, distinct from that inconclusive status.
#[test]
fn tangent_diagnostics() {
    use crate::bezier_offset::refuse_matching_row;
    let message = "the arithmetic engine reported no selected root";
    let format = || diagnostic(format_args!("{}", std::hint::black_box(message)));
    assert_eq!(
        refuse_matching_row::<u8, _>(message.len(), 0, format),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(decided(format()), message);
    let make = || missing_operand_evidence(AlgebraicRootArithmeticOp::Multiply, message);
    let failed = refuse_matching_row::<u8, _>(message.len(), 0, make);
    assert_eq!(
        failed.status,
        AlgebraicRootArithmeticStatus::StorageUnavailable
    );
    assert!(failed.message.is_none());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut report = make();
        report.status = AlgebraicRootArithmeticStatus::Undecided;
        let history = vec![report.clone()];
        assert_eq!(
            refuse_matching_row::<u8, _>(message.len(), 0, || scalar_sign_evidence(
                history, &policy
            )),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let result = decided(scalar_sign_evidence(vec![report], &policy));
        assert_eq!(result.message.as_deref(), Some(message));
        assert_eq!(result.arithmetic[0].message.as_deref(), Some(message));
        assert!(result.sign.is_none());
    }
}
