//! Preserve selected point identities through zero-distance lifts and affine charts.

use super::*;
use crate::test_support::{decided_ok, sqrt_half_parameter};

/// Lift t = x/2 at (1,2) to (2t,t²). Taking the first coordinate
/// divided by two recovers the original form, including its source.
#[test]
fn cold_pullback() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..3 {
            let original = CurvePoint2::from(pt!(1, 2)).affine_form(r!(1 / 2), r!(0), r!(0));
            let selected = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
                sqrt_half_parameter(),
                r!(1 / 2),
                &policy,
            )
            .unwrap();
            let parameter = selected
                .clone()
                .with_affine_form_identity(original.clone())
                .unwrap();
            let lifted = BezierAnalyticParallelPoint2::new_selected_fiber(
                crate::test_support::homogeneous_parabola()
                    .parallel_left(r!(0))
                    .unwrap(),
                parameter,
                &policy,
            );
            let form = CurvePoint2::from(lifted).affine_form(r!(1 / 2), r!(0), r!(0));
            let attach = || selected.clone().with_affine_form_identity(form.clone());
            let result = crate::storage::interrupt_workspace_for::<Real, _>(3, skip, None, attach);
            assert!(
                matches!(
                    result,
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::StorageUnavailable
                    })
                ),
                "{result:?}"
            );
            assert!(selected.affine_form_source().is_none());
            let attached = attach().unwrap();
            let retained = attached.affine_form_source().unwrap();
            assert_eq!(retained.source(), original.source());
            assert_eq!(retained.coefficients(), original.coefficients());
        }
    }
}

/// The selected midpoint 1/2 needs both a projection cell and a
/// retained parameter record even when its bounds are already certified.
#[test]
fn recursive_parameter_owners() {
    let field = selected_source_field(Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let make = || parallel_point::projective_midpoint(&field, &policy);
        for refused in [
            crate::storage::interrupt_owner::<BezierRecursiveParameterProjection2, _>(
                0, None, make,
            ),
            crate::storage::interrupt_owner::<BezierRecursiveProjectiveParameterData2, _>(
                0, None, make,
            ),
        ] {
            assert!(matches!(refused, Err(CurveError::StorageUnavailable)));
        }
        assert_eq!(
            decided_ok(make()).isolating_bounds(),
            (&r!(1 / 2), &r!(1 / 2))
        );
    }
}

/// The chord from (1/2, ∛(1/2)) to (2,2) meets y=3/2 in its interior.
/// Only a geometric decline can request the selected-field proof.
#[test]
fn selected_fallback() {
    use crate::classify::LineSide::{Left, Right};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let first = decided_ok(BezierAlgebraicChord2::try_new(
            crate::test_support::cube_root_half_point(),
            pt!(2, 2).into(),
            &policy,
        ));
        let second = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            Point2::new(r!(0), r!(3 / 2)).into(),
            Point2::new(r!(4), r!(3 / 2)).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let point = BezierAlgebraicChordPairPoint2::new(
            first,
            second,
            [Right, Left],
            [Left, Right],
            RealSign::Negative,
            &policy,
        )
        .unwrap();
        assert!(point.uses_selected_field());
        let form = CurvePoint2::from(point).affine_form(r!(0), r!(1), r!(0));
        let query = || point_affine_form_parameter(form.source(), form.coefficients(), &policy);
        let stopped = crate::storage::refuse_workspace_for::<
            BezierRecursiveProjectivePointSource2,
            _,
        >(1, query);
        assert_eq!(
            crate::policy::classify_resource_errors(stopped).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let height = decided_ok(query());
        assert!(decided_ok(height.same_value(&r!(3 / 2).into(), &policy)));
        crate::test_support::assert_storage_blocker(
            crate::storage::refuse_workspace_for::<BezierRecursiveProjectivePointSource2, _>(
                1,
                || form.parameter(),
            ),
            crate::CurveOperation2::Evaluation,
        );
        let public = form.parameter().unwrap();
        assert!(decided_ok(public.same_value(&height, &policy)));
    }
}

/// The chart u = 1−t must retain its own map, relation and projection
/// before it can be inverted back to the positive root of 2t²=1.
#[test]
fn chart_owners() {
    let field = selected_source_field(Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = local_polynomial_root(
            &field,
            crate::test_support::decided(recursive_quadratic_real_polynomial(
                &field,
                [r!(-1), r!(0), r!(2)],
            )),
            (r!(0), r!(1)),
            [RealSign::Negative, RealSign::Positive],
            &policy,
        );
        let map = || root.affine_image_unbounded(&r!(-1), &r!(1), &policy);
        for failure in [
            crate::storage::interrupt_owner::<BezierRecursiveParameterChart2, _>(0, None, map),
            crate::storage::interrupt_owner::<BezierRecursiveParameterProjection2, _>(0, None, map),
            crate::storage::interrupt_owner::<BezierRecursivePolynomialParameterAuthority2, _>(
                0, None, map,
            ),
        ] {
            assert!(matches!(failure, Err(CurveError::StorageUnavailable)));
        }
        let inverse = decided_ok(map());
        let restored = decided_ok(inverse.affine_image_unbounded(&r!(-1), &r!(1), &policy));
        assert!(restored.shares_polynomial_root(&root));
    }
}

/// Fail the final owner even after a certified bracket is available.
/// A cancellation raised by that reservation must prevent publication.
#[test]
fn recursive_owner_cancellation() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let field = selected_source_field(Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let result = crate::storage::interrupt_owner::<
                BezierRecursiveProjectiveParameterData2,
                _,
            >(0, Some(token.clone()), || {
                parallel_point::projective_midpoint(&field, &policy)
            });
            assert_eq!(
                crate::policy::classify_resource_errors(result).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
}

/// A detached identity keeps the proof cache shared. Composing 2−3t
/// with t = x/2 gives 2−3x/2 and value 1/2 at x=1.
#[test]
fn shared_affine_identity() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, midpoint) = parallel_point::diagonal_and_midpoint(&policy);
        let source = midpoint.as_recursive_projective().unwrap();
        let point = CurvePoint2::from(pt!(1, 2));
        let form = point.affine_form(r!(1 / 2), r!(0), r!(0));
        let attach = || source.clone().with_affine_form_identity(form.clone());
        for failure in [
            crate::storage::interrupt_owner::<BezierRecursiveProjectiveParameterIdentity2, _>(
                0, None, attach,
            ),
            crate::storage::interrupt_owner::<BezierRecursiveProjectiveParameterData2, _>(
                0, None, attach,
            ),
        ] {
            assert!(matches!(failure, Err(CurveError::StorageUnavailable)));
        }
        let selected = attach().unwrap();
        assert!(triomphe::Arc::ptr_eq(
            &selected.data.projection,
            &source.data.projection
        ));
        let map = || selected.affine_image_unbounded(&r!(-3), &r!(2), &policy);
        let denied = crate::storage::interrupt_owner::<
            BezierRecursiveProjectiveParameterIdentity2,
            _,
        >(0, None, map);
        assert!(matches!(denied, Err(CurveError::StorageUnavailable)));
        let image = decided_ok(crate::test_support::check_rational_dispatch((0, 7), map));
        let attached = image.affine_form_source().unwrap();
        assert_eq!(attached.source(), &point);
        assert_eq!(attached.coefficients(), &[r!(-3 / 2), r!(0), r!(2)]);
        assert_eq!(
            decided_ok(image.order_to_real(&r!(1 / 2), &policy)),
            std::cmp::Ordering::Equal
        );
        assert!(source.affine_form_source().is_none());
        assert_eq!(
            selected.affine_form_source().unwrap().coefficients(),
            form.coefficients()
        );
    }
}

/// Two independent selections of the larger positive root of 8t⁴−8t²+1
/// can share equality evidence only after the cache admits the whole proof.
#[test]
fn equality_cache_growth() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = recursive_comparison_quartic_root(&policy);
        let native = independently_selected_quartic_root(r!(3 / 4));
        let value = BezierParameter2::Algebraic(native.clone());
        let compare = || root.cmp_bezier_parameter(&value, &policy);
        let interrupt = |token| {
            crate::storage::interrupt_growth::<BezierAlgebraicParameter2, _>(0, token, compare)
        };
        assert_eq!(
            interrupt(None).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt(Some(token.clone())).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(!root.data.projection.proved_equal_to(&native));
        assert_eq!(decided_ok(compare()), std::cmp::Ordering::Equal);
        assert!(root.data.projection.proved_equal_to(&native));
    }
}

/// The linear root, both native endpoints, and the double root at
/// 1/2 need an owned list of scalars before parameter construction.
#[test]
fn scalar_root_rows() {
    let field = selected_source_field(Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (coefficients, expected) in [
            (vec![r!(-1), r!(2)], vec![r!(1 / 2)]),
            (vec![r!(0), r!(-1), r!(1)], vec![r!(0), r!(1)]),
            (vec![r!(1), r!(-4), r!(4)], vec![r!(1 / 2)]),
            (vec![r!(-3), r!(16), r!(-16)], vec![r!(1 / 4), r!(3 / 4)]),
        ] {
            let row = crate::test_support::decided(recursive_quadratic_real_polynomial(
                &field,
                coefficients,
            ));
            let roots =
                || recursive_quadratic_polynomial_projective_roots(&field, &row, None, &policy);
            let n = expected.len();
            let failure = crate::storage::refuse_workspace_for::<
                RecursiveQuadraticProjectiveScalar,
                _,
            >(n, roots);
            assert!(matches!(failure, Err(CurveError::StorageUnavailable)));
            let values = roots().unwrap().unwrap();
            assert_eq!(values.len(), n);
            for (value, exact) in values.into_iter().zip(&expected) {
                let selected = decided_ok(BezierRecursiveProjectiveParameter2::new(value, &policy));
                assert_eq!(
                    decided_ok(selected.order_to_real(exact, &policy)),
                    std::cmp::Ordering::Equal
                );
            }
            let query = || {
                recursive_projective_polynomial_parameters_with_crossing(
                    &field,
                    row.clone(),
                    None,
                    SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                    &policy,
                )
            };
            assert_eq!(
                crate::storage::refuse_workspace_for::<CurveParameter2, _>(n, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let result = decided_ok(query());
            assert_eq!(result.len(), n);
            for (actual, exact) in result.iter().zip(expected) {
                assert!(decided_ok(actual.same_value(&exact.into(), &policy)));
            }
        }
    }
}

/// Cancellation at the last reservation for an isolated crossing
/// must discard the bound and permit the same exact midpoint on retry.
#[test]
fn crossing_list_cancellation() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let field = selected_source_field(Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let row = crate::test_support::decided(recursive_quadratic_real_polynomial(
            &field,
            [r!(-1), r!(2)],
        ));
        let query = || {
            recursive_projective_polynomial_parameters_with_crossing(
                &field,
                row.clone(),
                Some(BezierRecursiveQuadraticUnitCrossing2 {
                    lower: r!(0),
                    upper: r!(1),
                    start_sign: RealSign::Negative,
                    end_sign: RealSign::Positive,
                    leading_sign: None,
                }),
                SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                &policy,
            )
        };
        let token = CancellationToken::new();
        let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let stopped = crate::storage::interrupt_workspace_for::<CurveParameter2, _>(
                1,
                0,
                Some(token.clone()),
                query,
            );
            assert_eq!(
                stopped.unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let result = decided_ok(query());
        assert_eq!(result.len(), 1);
        assert!(decided_ok(result[0].same_value(&r!(1 / 2).into(), &policy)));
    }
}
