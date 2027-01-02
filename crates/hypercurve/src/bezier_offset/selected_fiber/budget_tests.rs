//! Work-denial propagation, retry and shared field reuse for a selected fiber.

use super::*;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// Construct an exact rational fixture coefficient with a nonzero denominator.
fn fraction(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Isolate the positive solution of 2α² = 1 for use as a fiber base.
fn selected_base() -> BezierAlgebraicParameter2 {
    BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![
            -fraction(1, 2),
            Real::zero(),
            Real::one(),
        ])
        .unwrap(),
        BezierParameterInterval::try_new(fraction(2, 3), fraction(3, 4)).unwrap(),
    )
    .unwrap()
}

/// Select u = α on a fiber with an additional double root at −1, where 2α² = 1 and α > 0.
fn selected_parameter(policy: &CurveContext) -> BezierAlgebraicSelectedFiberParameter2 {
    let alpha = selected_base();
    // (u-alpha)(u+1)^2, selecting u=alpha. The repeated foreign component
    // must remain explicit when it is saturated out of an image relation.
    let interval = IsolatedRootInterval {
        lower: alpha.interval().start().clone(),
        upper: alpha.interval().end().clone(),
        exact_root: None,
        distinct_root_count: 1,
    };
    BezierAlgebraicSelectedFiberAuthority2::new(
        BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::one(), Real::from(2), Real::one()],
            vec![Real::from(-1), Real::from(-2), Real::from(-1)],
        ]),
        alpha,
        policy,
    )
    .unwrap()
    .parameter(interval)
    .unwrap()
}

/// (u + 1)(z − u) vanishes for every z at the foreign double root.
fn saturated_image() -> BivariatePolynomial {
    BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one()],
        vec![Real::from(-1), Real::one()],
        vec![Real::from(-1)],
    ])
}

/// At u = α with 2α⁷ = 1, materializing z = u⁵ requires the
/// twelve coefficients of z − α⁵. The unique real image has 32z⁷ = 1.
#[test]
fn selected_image_storage_ratio() {
    let alpha = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(
            [-1, 0, 0, 0, 0, 0, 0, 2].map(Real::from).to_vec(),
        )
        .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    let relation =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![-Real::one()]]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected =
            BezierAlgebraicSelectedFiberAuthority2::new(relation.clone(), alpha.clone(), &policy)
                .unwrap()
                .parameter(IsolatedRootInterval {
                    lower: Real::zero(),
                    upper: Real::one(),
                    exact_root: None,
                    distinct_root_count: 1,
                })
                .unwrap();
        let materialize = |attempt: &CurveContext| {
            selected
                .represented_retained_field_rational_value(
                    &[0, 0, 0, 0, 0, 1].map(Real::from),
                    &[Real::one()],
                    attempt,
                )
                .unwrap()
        };
        let ratio = || materialize(&policy);
        for row in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(2, row, ratio),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            k06_selected_field_bench::refuse_matching_row::<Real, _>(12, 0, ratio),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let retry = crate::policy::resolve_certified_value(&policy, materialize);
        assert_eq!(retry.certainty, crate::CurveCertainty::Certified);
        let Classification::Decided(Some(image)) = retry.value else {
            panic!("missing seventh root")
        };
        assert!(image.has_valid_local_evidence());
        assert_eq!(
            image.polynomial_coefficients,
            [-1, 0, 0, 0, 0, 0, 0, 32].map(Real::from)
        );
        assert!(crate::test_support::real_order(&image.interval.lower, &Real::zero()).is_gt());
        assert!(crate::test_support::real_order(&image.interval.upper, &Real::one()).is_le());
    }
}

/// The selected double root u = −1 makes (u+1)(z−u) identically zero.
/// Only a completed factor check permits declining the eliminant.
#[test]
fn selected_image_storage_saturation() {
    let image = saturated_image();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_parameter(&policy);
        let root = source
            .data
            .authority
            .parameter(IsolatedRootInterval {
                lower: Real::from(-2),
                upper: Real::zero(),
                exact_root: None,
                distinct_root_count: 1,
            })
            .unwrap();
        let run = || {
            root.represented_polynomial_image_eliminant(&image, &policy)
                .unwrap()
        };
        // Count the same global projection before refusing the
        // incidence copy and then the common-root specialization.
        assert_eq!(run(), Classification::Decided(None));
        let project = || {
            let Classification::Decided(Some(projected)) = root
                .retained_polynomial_image_relation(&image, &policy)
                .unwrap()
            else {
                panic!("missing saturation evidence")
            };
            projected.identically_zero_source_factor.unwrap()
        };
        let copy = k06_selected_field_bench::matching_rows::<Real>(4, || drop(project()));
        assert_eq!(
            k06_selected_field_bench::refuse_matching_row::<Real, _>(4, copy, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(None));
        let specialize = k06_selected_field_bench::matching_rows::<Vec<Real>>(8, || {
            assert_eq!(
                project().certify_multiple_of(root.defining_fiber().0),
                Classification::Uncertain(UncertaintyReason::Predicate)
            );
        });
        assert_eq!(
            k06_selected_field_bench::refuse_matching_row::<Vec<Real>, _>(8, specialize, run),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(run(), Classification::Decided(None));
        let Classification::Decided(Some((coefficients, _))) = source
            .represented_polynomial_image_eliminant(&image, &policy)
            .unwrap()
        else {
            panic!("the other selection retains z = α")
        };
        assert_eq!(coefficients.len(), 3);
        assert!(coefficients[1].definitely_zero());
        assert!(!coefficients[2].definitely_zero());
        assert_eq!(&coefficients[0] * Real::from(2), -&coefficients[2]);
    }
}

/// Both the candidate list and the checked selection are required
/// for the constant image 1/1. Retry on the original positive root.
#[test]
fn selected_image_storage_singleton() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_parameter(&policy);
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let run = || {
            source
                .rational_image_in_retained_field(&one, &one, &policy)
                .unwrap()
        };
        for skip in 0..2 {
            assert!(matches!(
                crate::storage::with_refused_workspace(1, skip, run),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        // Keep both result-list refusals covered even when a sign
        // query has already requested a singleton column or integer row.
        for attempt in [
            crate::storage::refuse_workspace_for::<Real, _>(1, run),
            crate::storage::refuse_workspace_for::<num::BigInt, _>(1, run),
            crate::storage::refuse_workspace_for::<IsolatedRootInterval, _>(1, run),
            crate::storage::refuse_workspace_for::<BezierAlgebraicSelectedFiberParameter2, _>(
                1, run,
            ),
        ] {
            assert!(matches!(
                attempt,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let Classification::Decided(image) = run() else {
            panic!("lost the constant image")
        };
        assert_eq!(image.root().exact_root.as_ref(), Some(&Real::one()));
        assert_eq!(image.defining_fiber().1, source.defining_fiber().1);
        assert_eq!(
            image.order_to_real(&Real::one(), &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Equal)
        );
    }
}

/// Deny projection and then replay the eliminant or the saturated relation on the same selection.
#[test]
fn selected_image_helpers_stop_on_exhaustion_and_retry_with_exact_saturation_evidence() {
    let image = saturated_image();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let fresh = || {
            let construction = crate::policy::resolve_certified_value(&policy, selected_parameter);
            assert_eq!(construction.certainty, crate::CurveCertainty::Certified);
            construction.value
        };
        let reference = fresh();
        let expected_eliminant = reference
            .represented_polynomial_image_eliminant(&image, &policy)
            .unwrap();
        assert!(matches!(
            expected_eliminant,
            Classification::Decided(Some(_))
        ));
        let Classification::Decided(Some(expected_relation)) = reference
            .retained_polynomial_image_relation(&image, &policy)
            .unwrap()
        else {
            panic!("the unbudgeted retained image must construct");
        };
        for retained_relation in [false, true] {
            let parameter = fresh();
            let denied = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
                if retained_relation {
                    assert!(matches!(
                        parameter
                            .retained_polynomial_image_relation(&image, &policy)
                            .unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ));
                } else {
                    assert_eq!(
                        parameter
                            .represented_polynomial_image_eliminant(&image, &policy)
                            .unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            assert_eq!(denied.usage.promotions, 0);
            let retry = evaluate_with_budget(
                policy.predicate_policy(),
                WorkBudget {
                    refinements: 4096,
                    promotions: 1,
                },
                || {
                    if retained_relation {
                        let Classification::Decided(Some(actual)) = parameter
                            .retained_polynomial_image_relation(&image, &policy)
                            .unwrap()
                        else {
                            panic!("a larger budget must retain the exact image");
                        };
                        assert_eq!(actual.relation, expected_relation.relation);
                        assert_eq!(actual.global_schedule, expected_relation.global_schedule);
                        assert_eq!(
                            actual.identically_zero_source_factor,
                            expected_relation.identically_zero_source_factor
                        );
                        assert_eq!(
                            actual.identically_zero_image_relation,
                            expected_relation.identically_zero_image_relation
                        );
                    } else {
                        assert_eq!(
                            parameter
                                .represented_polynomial_image_eliminant(&image, &policy)
                                .unwrap(),
                            expected_eliminant
                        );
                    }
                },
            );
            assert!(retry.result.unwrap().certified().is_some());
            assert_eq!(retry.usage.promotions, 1);
        }
    }
}

/// Exercise authority reuse, policy receipts and retry after import or refinement is denied.
/// Refinement consumes the original selection's certainty inside its own
/// observation. A later construction on this thread keeps its prior policy.
#[test]
fn selected_field_import_reuses_one_authority_after_budget_retry_and_refinement() {
    use crate::bezier_offset::selected_field_fiber;
    use crate::selected_field::{self as field, FieldError};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let construction = crate::policy::resolve_certified_operation(&policy, |context| {
            if policy == CurveContext::APPROXIMATE_512 {
                context.observe_approximate_512();
            }
            Ok::<_, CurveError>(selected_parameter(context))
        })
        .unwrap();
        assert_eq!(
            construction.certainty,
            if policy == CurveContext::APPROXIMATE_512 {
                crate::CurveCertainty::Approximate512Consumed
            } else {
                crate::CurveCertainty::Certified
            }
        );
        let parameter = construction.value;
        let denied = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
            assert!(matches!(
                selected_field_fiber(&parameter, &policy),
                Err(FieldError::Uncertain(UncertaintyReason::BudgetExhausted))
            ));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let values = selected_field_fiber(&parameter, &policy).unwrap();
        let clone = parameter.clone();
        let prior = policy.retained_object_policy();
        let refinement = crate::policy::resolve_certified_operation(&policy, |attempt| {
            parameter.refined(2, attempt)
        })
        .unwrap();
        assert_eq!(refinement.certainty, construction.certainty);
        assert_eq!(policy.retained_object_policy(), prior);
        let Classification::Decided(refined) = refinement.value else {
            panic!("a valid fiber refinement must complete");
        };
        for source in [&parameter, &clone, &refined] {
            let warm = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
                selected_field_fiber(source, &policy).unwrap()
            });
            let reused = warm.result.unwrap();
            assert_eq!(warm.usage.promotions, 0);
            assert!(reused[0].field().shares_authority(values[0].field()));
            assert!(reused[1].field().shares_authority(values[1].field()));
        }
        let denied = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
            assert!(hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert!(matches!(
                selected_field_fiber(&parameter, &policy),
                Err(FieldError::Uncertain(UncertaintyReason::BudgetExhausted))
            ));
        });
        assert!(denied.result.is_err());
        let opposite = if policy == CurveContext::STRICT {
            CurveContext::APPROXIMATE_512
        } else {
            CurveContext::STRICT
        };
        if policy == CurveContext::APPROXIMATE_512 {
            assert!(matches!(
                selected_field_fiber(&parameter, &opposite),
                Err(FieldError::Context(CurveError::IncompatiblePredicatePolicy))
            ));
        } else {
            let reused = selected_field_fiber(&parameter, &opposite).unwrap();
            assert!(reused[0].field().shares_authority(values[0].field()));
        }
        let translated = parameter.translated(&Real::one()).unwrap();
        let translated = selected_field_fiber(&translated, &policy).unwrap();
        let [original, translated] = field::joined(&values[1], &translated[1], &policy).unwrap();
        assert_eq!(
            field::decided(
                translated
                    .subtract(&original)
                    .unwrap()
                    .subtract(&original.field().constant(Real::one()).unwrap())
                    .unwrap()
                    .sign(&policy)
                    .unwrap()
            )
            .unwrap(),
            RealSign::Zero
        );
    }
}

/// Four imports must share each coordinate's retained authority,
/// including when threaded readers race to initialize the field.
#[test]
fn selected_field_import_readers_share_the_retained_winner() {
    use crate::bezier_offset::selected_field_fiber;
    let parameter = selected_parameter(&CurveContext::STRICT);
    let values = crate::test_support::shared_reads(4, |_| {
        selected_field_fiber(&parameter, &CurveContext::STRICT).unwrap()
    });
    assert_eq!(values.len(), 4);
    for pair in values.windows(2) {
        assert!(pair[0][0].field().shares_authority(pair[1][0].field()));
        assert!(pair[0][1].field().shares_authority(pair[1][1].field()));
    }
}

/// A constant residue equal to one can be materialized after a denied reduction.
#[test]
fn retained_rational_value_preserves_exhaustion_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = selected_parameter(&policy);
        let value = || {
            parameter
                .represented_retained_field_rational_value(&[Real::one()], &[Real::one()], &policy)
                .unwrap()
        };
        let denied = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            assert!(hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).is_err());
            assert_eq!(
                value(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Classification::Decided(Some(one)) = value() else {
            panic!("a fresh budget must admit the constant residue");
        };
        assert_eq!(one.exact_point_witness(), Some(&Real::one()));
    }
}

/// Exhaustion during the shared 64-step base refinement must allow a fresh
/// budget to reach the same bounds as a cold, uninterrupted refinement.
#[test]
fn retained_base_refinement_retries_after_exhaustion() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let reference = selected_parameter(&policy);
        let expected = real_interval_from_parameter(&crate::test_support::decided_ok(
            reference.data.authority.retained_parameter_refined(64),
        ));
        for refinements in [0, 2] {
            let selected = selected_parameter(&policy);
            let authority = &selected.data.authority;
            let denied = hypersolve::work_budget::with_budget(
                WorkBudget {
                    refinements,
                    promotions: 0,
                },
                || {
                    assert_eq!(
                        authority.retained_parameter_refined(64).unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let actual = real_interval_from_parameter(&crate::test_support::decided_ok(
                authority.retained_parameter_refined(64),
            ));
            assert_eq!(actual.lower, expected.lower);
            assert_eq!(actual.upper, expected.upper);
            let warm = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
                real_interval_from_parameter(&crate::test_support::decided_ok(
                    authority.retained_parameter_refined(8),
                ))
            });
            let reused = warm.result.unwrap();
            assert_eq!((reused.lower, reused.upper), (actual.lower, actual.upper));
            assert_eq!(warm.usage.refinements, 0);
        }
    }
}

/// Both degree-135 equations select the same positive root. Keep a denied
/// global promotion visible even when terminal approximate equality is permitted.
#[test]
fn distinct_field_equality_preserves_projection_exhaustion() {
    let policy = CurveContext::APPROXIMATE_512;
    let first = degree_nine_selected_fiber_parameter_for_test(fraction(1, 2), 32768, &policy);
    let second = degree_nine_selected_fiber_parameter_for_test(fraction(1, 1024), 16384, &policy);
    for parameter in [&first, &second] {
        assert!(matches!(
            parameter.refined(1, &policy).unwrap(),
            Classification::Decided(_)
        ));
    }
    let denied = hypersolve::work_budget::with_budget(
        WorkBudget {
            refinements: usize::MAX,
            promotions: 0,
        },
        || {
            assert_eq!(
                first.cmp_by_refinement(&second, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        },
    );
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    let retry = crate::policy::resolve_certified_operation(&policy, |attempt| {
        first.cmp_by_refinement(&second, attempt)
    })
    .unwrap();
    assert_eq!(
        retry.value,
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        retry.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
}

/// Over a shared base, positive roots sqrt(2)/2^1100 and sqrt(3)/2^1100
/// still share the first 1023 bisections of `[0,1]`. Their order is decidable.
#[test]
fn shared_base_orders_distinct_roots_beyond_the_projection_schedule() {
    let outcome =
        crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |policy| {
            let source = selected_parameter(policy);
            let select = |square: i32| {
                let leading = Real::from(2).powi_i64(2200).unwrap();
                BezierAlgebraicSelectedFiberAuthority2::new(
                    BivariatePolynomial::new(vec![vec![
                        Real::from(-square),
                        Real::zero(),
                        leading,
                    ]]),
                    source.defining_fiber().1.clone(),
                    policy,
                )
                .unwrap()
                .parameter(IsolatedRootInterval {
                    lower: Real::zero(),
                    upper: Real::one(),
                    exact_root: None,
                    distinct_root_count: 1,
                })
                .unwrap()
            };
            let first = select(2);
            let second = select(3);
            first.cmp_by_refinement(&second, policy)
        })
        .unwrap();
    assert_eq!(
        outcome.value,
        Classification::Decided(std::cmp::Ordering::Less)
    );
    assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
}

/// At the positive root u = α of (u − α)(u + 1)², both u and its
/// reciprocal-speed and positive-speed multiples are positive. Each query
/// depends on the selected root, even after the isolator has been refined.
#[test]
fn selected_fiber_queries_replay_construction_certainty() {
    use crate::{CurveCertainty, policy::resolve_certified_value};
    let policy = CurveContext::APPROXIMATE_512;
    for qualified in [false, true] {
        let selected = resolve_certified_value(&policy, |attempt| {
            if qualified {
                attempt.observe_approximate_512();
            }
            selected_parameter(attempt)
        })
        .value;
        let u = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
        let zero = BivariatePolynomial::new(vec![vec![Real::zero()]]);
        let four = BivariatePolynomial::new(vec![vec![Real::from(4)]]);
        let single = BezierAlgebraicCuspTwoTermExpression2 {
            rational: zero.clone(),
            radical: u.clone(),
        };
        let double = BezierParallelTwoNormalExpression2 {
            rational: zero.clone(),
            center: zero.clone(),
            candidate: zero.clone(),
            product: u.clone(),
        };
        let expected = if qualified {
            CurveCertainty::Approximate512Consumed
        } else {
            CurveCertainty::Certified
        };
        let parameter = CurveParameter2::from_selected_fiber(selected.clone());
        let independent =
            resolve_certified_value(&policy, |attempt| selected.predicate_sign(&zero, attempt));
        assert_eq!(
            independent.value.unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert_eq!(independent.certainty, CurveCertainty::Certified);
        for query in 0..5 {
            let sign = |attempt: &CurveContext| match query {
                0 => parameter.polynomial_sign(&[Real::zero(), Real::one()], attempt),
                1 => selected.radical_sum_sign(&single, &four, attempt),
                2 => selected.square_root_sum_sign(&single, &four, attempt),
                3 => selected.two_normal_sum_sign(&double, &four, &four, attempt),
                _ => {
                    algebraic_selected_fiber_pair_predicate_sign(&selected, &selected, &u, attempt)
                }
            };
            let result = resolve_certified_value(&policy, sign);
            assert_eq!(
                result.value.unwrap(),
                Classification::Decided(RealSign::Positive)
            );
            assert_eq!(result.certainty, expected, "query {query}");
            if qualified {
                assert!(matches!(
                    policy.strict_predicate_pass(|| sign(&policy)).unwrap(),
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                ));
                assert!(matches!(
                    sign(&CurveContext::STRICT),
                    Err(CurveError::IncompatiblePredicatePolicy)
                ));
            }
        }
        let refined = resolve_certified_value(&policy, |attempt| selected.refined(2, attempt));
        let refined_root = crate::tests::decided(refined.value.unwrap());
        assert!(triomphe::Arc::ptr_eq(
            &selected.data.authority.data,
            &refined_root.data.authority.data
        ));
        assert_eq!(refined.certainty, expected);
        let projected = resolve_certified_value(&policy, |attempt| {
            refined_root.finite_projection_interval(0, attempt)
        });
        let (lower, midpoint, upper) = crate::tests::decided(projected.value.unwrap());
        assert!(
            crate::test_support::real_order(&lower, &midpoint).is_le()
                && crate::test_support::real_order(&midpoint, &upper).is_le()
        );
        assert_eq!(projected.certainty, expected);
    }
}

/// The defining incidence evaluates to zero and a zero-step refinement can
/// reuse its isolator. Neither shortcut can complete a previously refused query.
#[test]
fn selected_fiber_queries_keep_shared_refusal_before_shortcuts() {
    use hypersolve::work_budget::{consume, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = selected_parameter(&policy);
        let incidence = selected.defining_fiber().0;
        let attempt = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                selected.predicate_sign(incidence, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert!(matches!(
                selected.refined(0, &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            selected.predicate_sign(incidence, &policy).unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert_eq!(
            crate::tests::decided(selected.refined(0, &policy).unwrap()).root(),
            selected.root()
        );
    }
}

/// The maps v = 1 − u and w = v/(1 + v) preserve a qualified source.
/// An independent observation after either map may not certify its input.
#[test]
fn selected_fiber_charts_preserve_qualified_source() {
    use crate::{CurveCertainty, policy::resolve_certified_value};
    let policy = CurveContext::APPROXIMATE_512;
    let source = resolve_certified_value(&policy, |attempt| {
        attempt.observe_approximate_512();
        let base = selected_parameter(attempt);
        BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            base.defining_fiber().1.clone(),
            fraction(1, 4),
            attempt,
        )
        .unwrap()
    })
    .value;
    let complement = resolve_certified_value(&policy, |_| source.unit_complement().unwrap()).value;
    assert_eq!(complement.represented_value(), Some(&fraction(3, 4)));
    assert!(matches!(
        complement.validate_policy(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    let affine = resolve_certified_value(&policy, |attempt| {
        source.affine_image_unbounded(&Real::from(-1), &Real::one(), attempt)
    });
    let reflected = crate::tests::decided(affine.value.unwrap());
    assert_eq!(reflected.represented_value(), Some(&fraction(3, 4)));
    assert_eq!(affine.certainty, CurveCertainty::Approximate512Consumed);
    assert!(matches!(
        policy
            .strict_predicate_pass(|| source.affine_image_unbounded(
                &Real::from(-1),
                &Real::one(),
                &policy
            ))
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    ));
    let parameter = CurveParameter2::from_selected_fiber(source.clone());
    let mapped = crate::evaluate_under(policy.predicate_policy(), || {
        parameter.affine_image(&Real::from(-1), &Real::one())
    });
    assert_eq!(mapped.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(mapped.into_unverified().is_ok());
    let project = resolve_certified_value(&policy, |attempt| {
        complement.projective_image_unbounded(
            &[Real::zero(), Real::one()],
            &[Real::one(), Real::one()],
            attempt,
        )
    });
    let image = crate::tests::decided(project.value.unwrap());
    assert_eq!(image.represented_value(), Some(&fraction(3, 7)));
    assert_eq!(project.certainty, CurveCertainty::Approximate512Consumed);
    assert!(matches!(
        image.validate_policy(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Strictly separated bounds and shared authority normally decide these orders
/// immediately. Both answers belong to the current work scope, including a
/// refusal already reached by a sibling predicate.
#[test]
fn selected_fiber_order_shortcuts_preserve_shared_refusal() {
    use hypersolve::work_budget::{consume, with_budget};
    use std::cmp::Ordering;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = selected_parameter(&policy);
        let tower = fraction(1, 2).sqrt().unwrap().sqrt().unwrap();
        assert!(tower.quadratic_tower_positive_rational_branch().is_some());
        let len = tower
            .quadratic_tower_annihilating_polynomial()
            .unwrap()
            .len();
        let compare = || selected.order_positive_rational_tower_branch(&tower, &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(len, compare).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(compare().unwrap(), Classification::Decided(None));
        let orders = || -> CurveResult<_> {
            Ok([
                selected.order_to_real(&Real::from(2), &policy)?,
                selected.cmp_by_refinement(&selected, &policy)?,
            ])
        };
        let refused = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                orders().unwrap(),
                [Classification::Uncertain(UncertaintyReason::BudgetExhausted); 2]
            );
            assert_eq!(
                selected
                    .order_positive_rational_tower_branch(&tower, &policy)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            orders().unwrap(),
            [
                Classification::Decided(Ordering::Less),
                Classification::Decided(Ordering::Equal)
            ]
        );
    }
}

/// The strict coefficient test for F(t,t) distinguishes an unproved zero from
/// a nonzero polynomial. Each selected u is positive, even when the diagonal
/// shortcut declines and the sign comes from the fiber's isolating interval.
#[test]
fn selected_fiber_diagonal_cache_requires_a_coefficient_proof() {
    let base = selected_base();
    let zero = crate::test_support::terminally_unresolved_zero();
    assert_eq!(real_sign(&zero, &CurveContext::STRICT), None);
    let predicate = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
    // F(t,u) = u - t + c + k*t, with alpha in (2/3,3/4).
    // Even with k=1/16 the unique root stays in (1/2,3/4).
    for (constant, slope, expected) in [
        (zero.clone(), Real::zero(), None),
        (zero.clone(), fraction(1, 16), Some(false)),
        (Real::zero(), Real::zero(), Some(true)),
        (fraction(1, 16), Real::zero(), Some(false)),
    ] {
        let incidence =
            BivariatePolynomial::new(vec![vec![constant, Real::one()], vec![slope - Real::one()]]);
        let authority = BezierAlgebraicSelectedFiberAuthority2::new(
            incidence,
            base.clone(),
            &CurveContext::STRICT,
        )
        .unwrap();
        let root = authority
            .parameter(IsolatedRootInterval {
                lower: fraction(1, 2),
                upper: fraction(3, 4),
                exact_root: None,
                distinct_root_count: 1,
            })
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            #[cfg(feature = "dispatch-trace")]
            let _recording = hyperreal::dispatch_trace::recording_scope();
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let result = crate::policy::resolve_certified_value(&policy, |attempt| {
                root.clone().predicate_sign(&predicate, attempt).unwrap()
            });
            assert_eq!(result.value, Classification::Decided(RealSign::Positive));
            assert_eq!(result.certainty, crate::CurveCertainty::Certified);
            #[cfg(feature = "dispatch-trace")]
            assert_eq!(
                hyperreal::dispatch_trace::take_trace().path_count(
                    "hypercurve",
                    "selected-fiber-predicate-sign",
                    "retained-diagonal-identity",
                ),
                u64::from(expected == Some(true))
            );
            assert_eq!(
                authority
                    .data
                    .incidence_has_parameter_diagonal
                    .get()
                    .copied(),
                expected
            );
        }
    }
}

/// A refused cold proof leaves the shared slot open. A refused warm read
/// preserves both the refusal and the previously established identity.
#[test]
fn selected_fiber_diagonal_proof_retries_after_work_refusal() {
    use hypersolve::work_budget::{consume, with_budget};
    let root = selected_parameter(&CurveContext::STRICT);
    let authority = &root.data.authority;
    for warmed in [false, true] {
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                authority.parameter_diagonal_identity(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                authority
                    .data
                    .incidence_has_parameter_diagonal
                    .get()
                    .copied(),
                warmed.then_some(true)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            authority.clone().parameter_diagonal_identity(),
            Classification::Decided(true)
        );
    }
}

/// An authorized endpoint does not authorize an independently built
/// fiber or a new observation. Check restoration after a typed failure
/// on every target and after a panic on unwinding targets.
#[test]
fn selected_endpoint_charges_are_scoped_to_the_owning_projection() {
    use crate::policy::resolve_certified_value;
    let policy = CurveContext::APPROXIMATE_512;
    let make = || {
        resolve_certified_value(&policy, |attempt| {
            attempt.observe_approximate_512();
            selected_parameter(attempt)
        })
        .value
    };
    let first = make();
    let second = make();
    let range = |root| {
        CurveParameterRange2::new_validated(
            CurveParameter2::from_selected_fiber(root),
            CurveParameter2::from(BezierParameter2::Exact(Real::one())),
        )
    };
    let query = |root: &BezierAlgebraicSelectedFiberParameter2| {
        policy
            .strict_predicate_pass(|| root.order_to_real(&Real::zero(), &policy))
            .unwrap()
    };
    let refused = Classification::Uncertain(UncertaintyReason::Unsupported);
    let greater = Classification::Decided(std::cmp::Ordering::Greater);
    let outer = resolve_certified_value(&policy, |attempt| {
        with_admitted_fibers(&range(first.clone()), None, attempt, || {
            assert_eq!(query(&first), greater);
            assert_eq!(query(&second), refused);
            let nested = resolve_certified_value(attempt, |_| query(&first));
            assert_eq!(nested.value, refused);
            assert_eq!(nested.certainty, crate::CurveCertainty::Certified);
            let failed = with_admitted_fibers::<()>(&range(second.clone()), None, attempt, || {
                assert_eq!(query(&second), greater);
                assert_eq!(query(&first), refused);
                Err(CurveError::StorageUnavailable)
            });
            assert!(matches!(failed, Err(CurveError::StorageUnavailable)));
            assert_eq!(query(&first), greater);
            assert_eq!(query(&second), refused);
            #[cfg(panic = "unwind")]
            {
                let unwound = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    with_admitted_fibers::<()>(&range(second.clone()), None, attempt, || {
                        assert_eq!(query(&second), greater);
                        assert_eq!(query(&first), refused);
                        panic!("end inner projection");
                    })
                }));
                let panic = unwound.unwrap_err();
                assert_eq!(panic.downcast_ref::<&str>(), Some(&"end inner projection"));
            }

            assert_eq!(query(&first), greater);
            assert_eq!(query(&second), refused);
            Ok(Classification::Decided(()))
        })
    });
    assert_eq!(outer.value.unwrap(), Classification::Decided(()));
    assert_eq!(
        outer.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(query(&first), refused);
}

/// At the positive root of 2u² = 1 the padded polynomial vanishes, but
/// its value at 1−u is negative. A refused grid or cancelled row must not
/// become a zero sign or change the selection used by a later query.
#[test]
fn selected_scalar_sign_storage() {
    use crate::bezier_offset::refuse_matching_row as deny;
    use crate::test_support::{after_denial, certified, decided_ok};
    use crate::{CancellationToken, evaluate_with_cancellable_budget};

    let coefficients = [-1, 0, 2, 0, 0, 0, 0].map(Real::from);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = CurveParameter2::from_selected_fiber(selected_parameter(&policy));
        let sign = || parameter.polynomial_sign(&coefficients, &policy).unwrap();
        let unavailable = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        assert_eq!(deny::<Vec<Real>, _>(1, 0, sign), unavailable);
        assert_eq!(deny::<Real, _>(coefficients.len(), 0, sign), unavailable);
        let exhausted = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        after_denial(|| assert_eq!(sign(), exhausted));
        let token = CancellationToken::new();
        let attempt = evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    crate::storage::interrupt_workspace(
                        coefficients.len(),
                        0,
                        Some(token.clone()),
                        sign
                    ),
                    exhausted
                );
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let reversed = parameter.unit_complement().unwrap().unwrap();
        let retry = crate::policy::resolve_certified_value(&policy, |attempt| {
            [&parameter, &reversed].map(|u| decided_ok(u.polynomial_sign(&coefficients, attempt)))
        });
        assert_eq!(certified(retry), [RealSign::Zero, RealSign::Negative]);
    }
}

/// The diagonal selection reduces to a square-root sign once. Exterior
/// evaluation must retain the weight proof even for the constant weight 1.
#[cfg(feature = "dispatch-trace")]
#[test]
fn selected_scalar_chart_dispatch() {
    use crate::test_support::point;
    use hyperreal::dispatch_trace;
    let row = [-1, 0, 2, 0, 0, 0, 0].map(Real::from);
    let exterior = CurveParameter2::from(Real::from(-2));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parameter = CurveParameter2::from_selected_fiber(selected_parameter(&policy));
        dispatch_trace::reset();
        let outcome = dispatch_trace::with_recording(|| {
            crate::evaluate_under(policy.predicate_policy(), || {
                let sign = parameter.polynomial_sign(&row, &policy).unwrap();
                let image = exterior
                    .affine_point(3.into(), 1.into(), (-2).into(), 4.into())
                    .unwrap();
                (sign, image)
            })
        });
        let trace = dispatch_trace::take_trace();
        let (sign, image) = outcome.certified().unwrap();
        assert_eq!(sign, Classification::Decided(RealSign::Zero));
        assert_eq!(image.coordinates(), Some(&point(-5, 8)));
        for (operation, path) in [
            (
                "selected-fiber-predicate-sign",
                "retained-diagonal-identity",
            ),
            ("algebraic-parameter-sign", "rational-square-root-tower"),
            ("algebraic-parameter-sign", "retained-interval-sign"),
        ] {
            assert_eq!(trace.path_count("hypercurve", operation, path), 1, "{path}");
        }
    }
}

/// A refused coefficient row cannot certify u = α or disprove it.
/// The next proof must see a cold slot. Once cached, the same proof
/// can be read by a clone without rebuilding the diagonal.
#[test]
fn diagonal_proof_storage() {
    use crate::bezier_offset::refuse_matching_row;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let selected = selected_parameter(&policy);
        let authority = &selected.data.authority;
        assert_eq!(
            refuse_matching_row::<Real, _>(4, 0, || authority.parameter_diagonal_identity()),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert!(
            authority
                .data
                .incidence_has_parameter_diagonal
                .get()
                .is_none()
        );
        assert_eq!(
            authority.clone().parameter_diagonal_identity(),
            Classification::Decided(true)
        );
        assert_eq!(
            authority.data.incidence_has_parameter_diagonal.get(),
            Some(&true)
        );
        assert_eq!(
            k06_selected_field_bench::matching_rows::<Real>(4, || {
                assert_eq!(
                    authority.parameter_diagonal_identity(),
                    Classification::Decided(true)
                );
            }),
            0
        );
    }
}

/// Reverse the positive root of 2u² = 1 without losing the second
/// solution of its incidence at −1. Refusal cannot authorize an
/// alternate scalar chart. The retry selects 1−u and reverses back.
#[test]
fn selected_chart_storage() {
    use crate::bezier_offset::refuse_matching_row as deny;
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_parameter(&policy);
        let parameter = CurveParameter2::from_selected_fiber(source.clone());
        let reverse = || parameter.unit_complement();
        for skip in 0..2 {
            assert!(matches!(
                deny::<Vec<Real>, _>(2, skip, reverse),
                Err(CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            deny::<Real, _>(4, 0, || source.translated(&Real::one())),
            Err(CurveError::StorageUnavailable)
        ));
        let map = || {
            source
                .affine_image_unbounded(&(-1).into(), &Real::one(), &policy)
                .unwrap()
        };
        assert!(matches!(
            deny::<Real, _>(4, 0, map),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let reversed = reverse().unwrap().unwrap();
        let restored = reversed.unit_complement().unwrap().unwrap();
        let retry = crate::policy::resolve_certified_value(&policy, |attempt| {
            assert!(decided_ok(parameter.same_value(&restored, attempt)));
            assert_eq!(
                decided_ok(reversed.polynomial_sign(&[1, -4, 2].map(Real::from), attempt)),
                RealSign::Zero
            );
            assert_eq!(
                decided_ok(reversed.polynomial_sign(&[1, -2].map(Real::from), attempt)),
                RealSign::Positive
            );
        });
        assert_eq!(retry.certainty, crate::CurveCertainty::Certified);
    }
}

/// Both a scalar and an isolated root need a complete incidence row
/// over the selected base. A refusal leaves no reusable selection.
/// Retry and compare the original values on the retained fibers.
#[test]
fn selected_incidence_storage() {
    use crate::bezier_offset::refuse_matching_row;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = selected_base();
        let half = fraction(1, 2);
        for (input, width, expected) in [
            (
                BezierParameter2::Exact(half.clone()),
                2,
                std::cmp::Ordering::Equal,
            ),
            (
                BezierParameter2::Algebraic(base.clone()),
                3,
                std::cmp::Ordering::Greater,
            ),
        ] {
            let run = || {
                BezierAlgebraicSelectedFiberAuthority2::from_bezier_parameter(
                    base.clone(),
                    input.clone(),
                    &policy,
                )
            };
            assert!(matches!(
                refuse_matching_row::<Real, _>(width, 0, run),
                Err(CurveError::StorageUnavailable)
            ));
            let retry = run().unwrap();
            assert_eq!(
                retry.order_to_real(&half, &policy).unwrap(),
                Classification::Decided(expected)
            );
        }
    }
}

/// At the selected repeated half the fiber u = t must receive the
/// exact base on retry. Failed refinement and failed publication must
/// both leave the shared 64-step slot empty.
#[test]
fn native_refinement_fiber_cache_requires_completion() {
    use crate::test_support::{decided_ok, repeated_half_parameter};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let authority = BezierAlgebraicSelectedFiberAuthority2::new(
            BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![-Real::one()]]),
            repeated_half_parameter(),
            &policy,
        )
        .unwrap();
        let refine = || authority.retained_parameter_refined(64).unwrap();
        let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        assert_eq!(refuse_comparison_row(refine), refused);
        assert!(authority.data.retained_refinement_64.get().is_none());
        assert_eq!(
            crate::storage::interrupt_owner::<BezierParameter2, _>(0, None, refine),
            refused
        );
        assert!(authority.data.retained_refinement_64.get().is_none());
        let half = BezierParameter2::Exact(fraction(1, 2));
        assert_eq!(decided_ok(authority.retained_parameter_refined(8)), half);
        let denied = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
            hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                refine(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(refine(), Classification::Decided(half));
    }
}

/// Select u = α with 2α² = 1 and α positive. Padding the x rows
/// gives the temporary column and its rank-one tensor copy a
/// distinctive length. Neither refusal may trigger global promotion.
#[test]
fn selected_fiber_projective_column_storage() {
    use crate::bezier_offset::refuse_matching_row;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = selected_base();
        let interval = IsolatedRootInterval {
            lower: alpha.interval().start().clone(),
            upper: alpha.interval().end().clone(),
            exact_root: None,
            distinct_root_count: 1,
        };
        let mut rows = vec![vec![Real::zero(), Real::one()], vec![-Real::one()]];
        rows.resize_with(13, Vec::new);
        let selected = BezierAlgebraicSelectedFiberAuthority2::new(
            BivariatePolynomial::new(rows),
            alpha,
            &policy,
        )
        .unwrap()
        .parameter(interval)
        .unwrap();
        let project = || selected.recursive_projective_parameter(&policy);
        for skip in 0..=1 {
            assert!(matches!(
                refuse_matching_row::<Real, _>(13, skip, project),
                Err(CurveError::StorageUnavailable)
            ));
            assert!(selected.data.representations.projective.get().is_none());
            assert!(selected.data.representations.bezier.get().is_none());
        }
        let retry = project().unwrap().unwrap();
        crate::test_support::after_denial(|| {
            assert!(matches!(
                project(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        assert_eq!(
            retry
                .polynomial_sign(&[(-1).into(), 0.into(), 2.into()], &policy)
                .unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert_eq!(
            retry.order_to_real(&Real::zero(), &policy).unwrap(),
            Classification::Decided(std::cmp::Ordering::Greater)
        );
        assert!(triomphe::Arc::ptr_eq(
            &retry.data,
            &project().unwrap().unwrap().data
        ));
    }
}

/// The defining incidence must be owned before a scalar can be returned.
/// Retry on the same base and compare with the original rational input.
#[test]
fn native_fiber_authority_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = selected_base();
        let half = fraction(1, 2);
        let select = || {
            BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
                base.clone(),
                half.clone(),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierAlgebraicSelectedFiberAuthorityData2, _>(
                0, None, select
            ),
            Err(CurveError::StorageUnavailable)
        ));
        assert_eq!(select().unwrap().represented_value(), Some(&half));
    }
}

/// A failed second selection must discard the entire replay batch.
/// Retry on two distinct simple roots and verify their order and common base.
#[test]
fn native_fiber_representation_storage() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = selected_base();
        let roots = [Real::zero(), Real::one()].map(|value| IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        });
        let replay = || {
            BezierAlgebraicSelectedFiberParameter2::from_checked_roots(
                BivariatePolynomial::new(vec![vec![Real::zero(), -Real::one(), Real::one()]]),
                base.clone(),
                &roots,
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierSelectedFiberRepresentations2, _>(
                1, None, replay
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let token = crate::CancellationToken::new();
        let stop =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let interrupted = crate::storage::interrupt_owner::<
                    BezierAlgebraicSelectedFiberParameterData2,
                    _,
                >(1, Some(token.clone()), replay);
                assert!(matches!(
                    interrupted,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
        assert_eq!(stop.result.unwrap_err().kind(), WorkKind::Cancellation);
        let selected = decided_ok(replay());
        assert_eq!(selected.len(), 2);
        assert!(triomphe::Arc::ptr_eq(
            &selected[0].data.authority.data,
            &selected[1].data.authority.data
        ));
        assert!(!triomphe::Arc::ptr_eq(
            &selected[0].data.representations,
            &selected[1].data.representations
        ));
        for (parameter, root) in selected.iter().zip(&roots) {
            assert_eq!(parameter.root(), root);
            assert_eq!(parameter.defining_fiber().1, &base);
        }
        assert_eq!(
            decided_ok(selected[0].cmp_by_refinement(&selected[1], &policy)),
            std::cmp::Ordering::Less
        );
    }
}

/// Refinement allocates a new isolator record only. A refusal leaves
/// the old selection available for exact comparison after retry.
#[test]
fn native_fiber_refinement_storage() {
    use crate::test_support::decided_ok;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_parameter(&policy);
        let refine = || source.refined(2, &policy);
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierAlgebraicSelectedFiberParameterData2, _>(
                0, None, refine
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let refined = decided_ok(refine());
        assert_eq!(
            decided_ok(source.cmp_by_refinement(&refined, &policy)),
            std::cmp::Ordering::Equal
        );
    }
}

/// Attaching a definition to one clone must preserve the source record
/// and the proof slots, including after refusal during detachment.
#[test]
fn native_fiber_affine_storage() {
    use crate::test_support::{decided_ok, point};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let value = fraction(1, 2);
        let source = BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            selected_base(),
            value.clone(),
            &policy,
        )
        .unwrap();
        let form = CurvePoint2::from(point(1, 2)).affine_form(value, Real::zero(), Real::zero());
        let attach = || source.clone().with_affine_form_identity(form.clone());
        for failure in [
            crate::storage::interrupt_owner::<crate::CurvePointAffineForm2, _>(0, None, attach),
            crate::storage::interrupt_owner::<BezierAlgebraicSelectedFiberParameterData2, _>(
                0, None, attach,
            ),
        ] {
            assert!(matches!(failure, Err(CurveError::StorageUnavailable)));
        }
        assert!(source.affine_form_source().is_none());
        let attached = attach().unwrap();
        assert!(triomphe::Arc::ptr_eq(
            &attached.data.representations,
            &source.data.representations
        ));
        let retained = attached.affine_form_source().unwrap();
        assert_eq!(retained.source(), form.source());
        assert_eq!(retained.coefficients(), form.coefficients());
        assert!(source.affine_form_source().is_none());
        assert_eq!(
            decided_ok(attached.cmp_by_refinement(&source, &policy)),
            std::cmp::Ordering::Equal
        );
    }
}

/// Strict containment can decline a qualified dependency without rejecting
/// its caller. A second, strictly exterior cut still proves exclusion.
#[test]
fn visit_required_fiber_replay() {
    use crate::bezier_split::{CurveParameterDomain2, CurveParameterRange2};
    use crate::policy::resolve_certified_value;
    let policy = CurveContext::APPROXIMATE_512;
    let cut = resolve_certified_value(&policy, |attempt| {
        attempt.observe_approximate_512();
        CurveParameter2::from_selected_fiber(selected_parameter(attempt))
    })
    .value;
    let unit = CurveParameterRange2::unit();
    let domain = CurveParameterDomain2::new(&unit, None);
    for (end, expected) in [
        (1, Classification::Uncertain(UncertaintyReason::Unsupported)),
        (2, Classification::Decided(false)),
    ] {
        let query = CurveParameterRange2::new_validated(cut.clone(), Real::from(end).into());
        let result = resolve_certified_value(&policy, |attempt| {
            domain.contains_finite_range(&query, attempt)
        });
        assert_eq!(result.value, Ok(expected));
        assert_eq!(result.certainty, crate::CurveCertainty::Certified);
        let admitted = resolve_certified_value(&policy, |attempt| {
            with_admitted_fibers(&query, None, attempt, || {
                domain.contains_finite_range(&query, attempt)
            })
        });
        assert_eq!(admitted.value, Ok(Classification::Decided(end == 1)));
        assert_eq!(
            admitted.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(
            domain.contains_finite_range(&query, &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        );
    }
}

/// A denied ordinary range must not enter its isolator. Even two
/// ordinary scalar inputs must stop before a strict comparison.
#[test]
fn admission_regression_entry() {
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let refused = Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
        crate::test_support::after_denial(|| {
            assert_eq!(
                with_admitted_fibers::<()>(&range, None, &policy, || panic!(
                    "isolated after denial"
                )),
                refused
            );
            assert_eq!(
                strict_fiber_comparison::<()>(None, None, &policy, || panic!(
                    "compared after denial"
                )),
                refused
            );
        });
        assert_eq!(
            strict_fiber_comparison(None, None, &policy, || {
                assert!(!policy.permits_approximate_512());
                Ok(Classification::Decided(()))
            }),
            Ok(Classification::Decided(()))
        );
    }
}

/// Cancellation inside a projection with a charged candidate must
/// withhold the decision and restore the surrounding admission scope.
#[test]
fn admission_regression_cancelled_projection() {
    let policy = CurveContext::APPROXIMATE_512;
    let selected = crate::test_support::qualified_observation(|| {
        policy.observe_approximate_512();
        selected_parameter(&policy)
    });
    let query = |cancel: Option<&crate::CancellationToken>| {
        strict_fiber_comparison(Some(&selected), None, &policy, || {
            let result = selected.order_to_real(&Real::zero(), &policy);
            if let Some(token) = cancel {
                token.cancel();
            }
            result
        })
    };
    let token = crate::CancellationToken::new();
    let denied =
        hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                crate::test_support::qualified_observation(|| query(Some(&token))),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(ADMITTED_FIBERS.with_borrow(|inputs| inputs.iter().all(Option::is_none)));
    assert_eq!(
        crate::test_support::qualified_observation(|| query(None)),
        Ok(Classification::Decided(std::cmp::Ordering::Greater))
    );
}

/// Reusing an exact point root does not remove the inherited
/// qualification. An admitted strict comparison can reuse that proof.
#[test]
fn admission_regression_native_receipt() {
    let policy = CurveContext::APPROXIMATE_512;
    let selected = crate::test_support::qualified_observation(|| {
        policy.observe_approximate_512();
        BezierAlgebraicSelectedFiberAuthority2::exact_parameter(
            selected_base(),
            fraction(3, 4),
            &policy,
        )
        .unwrap()
    });
    let parameter = CurveParameter2::from_selected_fiber(selected.clone());
    let promote = || parameter.promoted_bezier_parameter_complete(&policy);
    let expected = BezierParameter2::Exact(fraction(3, 4));
    assert_eq!(crate::test_support::qualified_replay(promote), expected);
    assert_eq!(
        crate::test_support::qualified_observation(|| {
            strict_fiber_comparison(Some(&selected), None, &policy, promote)
        }),
        Ok(Classification::Decided(expected))
    );
    assert_eq!(
        parameter.promoted_bezier_parameter_complete(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
}

/// An empty scan and a proved native scalar are both subject to work
/// refusal. A live retry can still use the same native representation.
#[test]
fn admission_regression_native_denial() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let native = BezierParameter2::Algebraic(selected_base());
        let selected = BezierAlgebraicSelectedFiberAuthority2::from_bezier_parameter(
            selected_base(),
            native.clone(),
            &policy,
        )
        .unwrap();
        crate::test_support::after_denial(|| {
            let refused = Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
            assert_eq!(selected.promoted_bezier_parameter(&policy), refused);
            assert_eq!(
                selected.select_promoted_bezier_parameter(Vec::new(), &policy),
                refused
            );
        });
        let live = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
            selected.promoted_bezier_parameter_complete(&policy)
        });
        assert_eq!(live.result.unwrap(), Ok(Classification::Decided(native)));
        assert_eq!(live.usage.promotions, 0);
        assert_eq!(
            selected.select_promoted_bezier_parameter(Vec::new(), &policy),
            Ok(Classification::Uncertain(UncertaintyReason::Boundary))
        );
    }
}

/// Cusp overlap uses a strict promotion. It must admit the boundary
/// before entering the strict pass and keep its charge on the result.
#[test]
fn admission_regression_overlap_receipt() {
    let policy = CurveContext::APPROXIMATE_512;
    let native = BezierParameter2::Algebraic(selected_base());
    let cut = crate::test_support::qualified_observation(|| {
        policy.observe_approximate_512();
        CurveParameter2::from_selected_fiber(
            BezierAlgebraicSelectedFiberAuthority2::from_bezier_parameter(
                selected_base(),
                native.clone(),
                &policy,
            )
            .unwrap(),
        )
    });
    assert_eq!(
        crate::test_support::qualified_replay(|| promote_curve_region_bezier_parameter(
            &cut, &policy
        )),
        native
    );
}

/// Matching (1,u) against (1,v) has just the diagonal solution v=u.
/// A refused tangent inverse must leave the original fiber reusable.
#[test]
fn cusp_collection_tangent() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = selected_parameter(&policy);
        let tangent = [vec![Real::one()], vec![Real::zero(), Real::one()]];
        let query = || {
            mapped_circle_tangent_parameter_candidates(
                BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(&source),
                &tangent,
                &tangent,
                &CurveParameterRange2::unit(),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::refuse_workspace_for::<CurveParameter2, _>(1, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let cuts = crate::test_support::decided_ok(query());
        assert_eq!(cuts.len(), 1);
        assert_eq!(
            crate::test_support::decided_ok(cuts[0].cmp_by_refinement(
                &CurveParameter2::from_selected_fiber(source.clone()),
                &policy
            )),
            std::cmp::Ordering::Equal
        );
    }
}

/// Refuse the candidate row when both equations select the same
/// diagonal. A second elimination order must not mask refused work.
#[test]
fn cusp_collection_common_zero() {
    let policy = CurveContext::STRICT;
    let source = selected_parameter(&policy);
    let relation = crate::test_support::bivariate(&[&[0, -1], &[1]]);
    let query = || {
        one_field_common_zero_parameter_candidates(
            BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(&source),
            &relation,
            &relation,
            None,
            &CurveParameterRange2::unit(),
            &policy,
        )
    };
    assert!(matches!(
        crate::storage::refuse_workspace_for::<CurveParameter2, _>(1, query),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
    let cuts = crate::test_support::decided_ok(query()).unwrap();
    assert_eq!(cuts.len(), 1);
    assert_eq!(
        crate::test_support::decided_ok(cuts[0].cmp_by_refinement(
            &CurveParameter2::from_selected_fiber(source.clone()),
            &policy
        )),
        std::cmp::Ordering::Equal
    );
}
