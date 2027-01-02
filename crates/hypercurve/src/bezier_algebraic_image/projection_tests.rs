//! Storage, cancellation and exact retry of selected Bézier coordinate pairs.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::bezier_offset::refuse_matching_row;
use crate::test_support::{
    after_denial, check_rational_dispatch, decided_ok, sqrt_half_parameter, strict_parameter,
};

/// Check both singleton coordinates independently of the image that produced them.
fn assert_one_two(roots: &[AlgebraicRootRepresentation; 2]) {
    for (root, value) in roots.iter().zip([r!(1), r!(2)]) {
        assert!(root.has_valid_local_evidence());
        assert_eq!(root.exact_point_witness(), Some(&value));
        assert_eq!(root.polynomial_coefficients, [-value, r!(1)]);
    }
}

/// At 2t² = 1, the retained point (2t²,4t²) projects to (1,2).
/// Distinct row lengths isolate all three original copies before reduction.
#[test]
fn retained_projection_rows() {
    let parameter = sqrt_half_parameter();
    let padded = |value: i32, n| {
        let mut row = vec![r!(0); n];
        row[2] = Real::from(value);
        row
    };
    let mut weight = vec![r!(0); 11];
    weight[0] = r!(1);
    let image = RationalBezierAlgebraicPointImage2::from_retained_expression(
        parameter.clone(),
        parameter_representation(&parameter, &CurveContext::STRICT).unwrap(),
        padded(2, 7),
        padded(4, 9),
        weight,
        "retained quadratic",
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || image.represented_coordinates(&policy);
        for length in [7, 9, 11] {
            assert_eq!(
                refuse_matching_row::<Real, _>(length, 0, project),
                Ok(Classification::Uncertain(StorageUnavailable))
            );
            assert_one_two(&decided_ok(check_rational_dispatch(
                (QUADRATIC_IMAGE_COMPARISONS, 4),
                project,
            )));
        }
        let token = crate::CancellationToken::new();
        let stopped = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    crate::storage::interrupt_workspace_for::<Real, _>(
                        11,
                        0,
                        Some(token.clone()),
                        project
                    ),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: BudgetExhausted
                    })
                );
            },
        );
        assert_eq!(
            stopped.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert_one_two(&decided_ok(project()));
        assert_eq!(
            image.status(),
            BezierAlgebraicImageStatus::RetainedRationalExpression
        );
    }
}

/// Refuse the first or second owned equation on an already projected
/// point. Editing the returned copy must leave both original roots intact.
#[test]
fn projected_equations() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let image = decided_ok(rational_point_image_from_power_basis(
            &sqrt_half_parameter(),
            vec![r!(0), r!(0), r!(2)],
            vec![r!(0), r!(0), r!(4)],
            vec![r!(1)],
            &policy,
        ));
        let export = || image.represented_coordinates(&policy);
        for skip in 0..2 {
            assert_eq!(
                refuse_matching_row::<Real, _>(2, skip, export),
                Ok(Classification::Uncertain(StorageUnavailable))
            );
            let mut pair = decided_ok(check_rational_dispatch((0, 0), export));
            assert_one_two(&pair);
            pair[skip].polynomial_coefficients.clear();
        }
        assert_one_two(&decided_ok(export()));
    }
}

/// Constant tangent components (2,1) have scalar witnesses. Neither
/// a direct comparison nor a sign request can bypass an earlier denial.
#[test]
fn projected_tangent_order() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let image = decided_ok(rational_tangent_image_from_power_basis(
            &sqrt_half_parameter(),
            vec![r!(2)],
            vec![r!(1)],
            vec![r!(1)],
            &policy,
        ));
        let order = || image.dx().unwrap().compare_to_real(&r!(2), &policy);
        let sign = || image.coordinate_sign(true, &policy);
        after_denial(|| {
            assert_eq!(order(), Classification::Uncertain(BudgetExhausted));
            assert_eq!(sign(), Ok(Classification::Uncertain(BudgetExhausted)));
        });
        assert_eq!(
            check_rational_dispatch((0, 0), order),
            Classification::Decided(Ordering::Equal)
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 0), sign)),
            RealSign::Positive
        );
    }
}

/// Check both powers of the quadratic derivative and both complete
/// Bernstein expansions before any parameter proof. At t = 1/2 the
/// curves (2t,4t²) and (3t,8t³) have velocities (2,4) and (3,6).
#[test]
fn polynomial_projection_rows() {
    let quadratic = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 4));
    let cubic = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 8));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        let qp = || quadratic.point_at_algebraic_parameter(&parameter, &policy);
        let qt = || quadratic.tangent_at_algebraic_parameter(&parameter, &policy);
        let cp = || cubic.point_at_algebraic_parameter(&parameter, &policy);
        let ct = || cubic.tangent_at_algebraic_parameter(&parameter, &policy);
        for skip in 0..2 {
            assert_eq!(
                refuse_matching_row::<Real, _>(3, skip, qp),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(2, skip, qt),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(4, skip, cp),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(
                refuse_matching_row::<Real, _>(4, skip, ct),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(
            refuse_matching_row::<Real, _>(1, 0, qp),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        let point = decided_ok(check_rational_dispatch((15, 4), qp));
        let tangent = decided_ok(check_rational_dispatch((15, 7), qt));
        assert_eq!(point.exact_point(&policy).unwrap(), Some(pt!(1, 1)));
        assert_eq!(
            decided_ok(tangent.scalar_vector_witness(&policy)),
            Some((r!(2), r!(4)))
        );
        let point = decided_ok(check_rational_dispatch((15, 10), cp));
        let tangent = decided_ok(check_rational_dispatch((15, 18), ct));
        assert_eq!(point.exact_point(&policy).unwrap(), Some(pt!(r!(3 / 2), 1)));
        assert_eq!(
            decided_ok(tangent.scalar_vector_witness(&policy)),
            Some((r!(3), r!(6)))
        );
    }
}

/// Pull back 2x−1 through (t,0). A midpoint root needs a scalar point
/// and the irrational selection needs an identity map. In both cases
/// reuse the complete pullback to sign the quotient after refusal.
#[test]
fn query_parameter_storage() {
    use crate::test_support::bivariate;
    let numerator = bivariate(&[&[-1], &[2]]);
    let denominator = bivariate(&[&[1]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (parameter, sign) in [
            (
                strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1)),
                RealSign::Zero,
            ),
            (sqrt_half_parameter(), RealSign::Positive),
        ] {
            let image = RationalBezierAlgebraicPointImage2::from_retained_expression(
                parameter.clone(),
                parameter_representation(&parameter, &policy).unwrap(),
                vec![r!(0), r!(1)],
                Vec::new(),
                vec![r!(1)],
                "identity",
            )
            .unwrap();
            let query = || image.rational_query_source(&numerator, &denominator, &policy);
            if sign == RealSign::Zero {
                assert_eq!(
                    Point2::refuse_storage(0, query).unwrap_err(),
                    CurveError::StorageUnavailable
                );
            } else {
                // The three singleton source coefficients precede
                // the two-term identity numerator and unit weight.
                for (width, skip) in [(2, 0), (1, 3)] {
                    assert!(matches!(
                        crate::storage::interrupt_workspace_for::<Real, _>(
                            width, skip, None, query
                        ),
                        Ok(Classification::Uncertain(StorageUnavailable))
                    ));
                }
            }
            let form = decided_ok(query());
            assert_eq!(
                decided_ok(crate::bezier_offset::point_rational_form_sign(
                    &form.source,
                    &form.numerator,
                    &form.denominator,
                    &policy
                )),
                sign
            );
        }
    }
}
