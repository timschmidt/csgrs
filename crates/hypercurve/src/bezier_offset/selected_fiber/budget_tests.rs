//! Work-denial propagation, retry and shared field reuse for a selected fiber.

use super::*;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// Construct an exact rational fixture coefficient with a nonzero denominator.
fn fraction(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Select u = α on a fiber with an additional double root at −1, where 2α² = 1 and α > 0.
fn selected_parameter(policy: &CurveContext) -> BezierAlgebraicSelectedFiberParameter2 {
    let alpha = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![
            -fraction(1, 2),
            Real::zero(),
            Real::one(),
        ])
        .unwrap(),
        BezierParameterInterval::try_new(fraction(2, 3), fraction(3, 4)).unwrap(),
    )
    .unwrap();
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
    .parameter(interval)
}

/// Deny projection and then replay the eliminant or the saturated relation on the same selection.
#[test]
fn selected_image_helpers_stop_on_exhaustion_and_retry_with_exact_saturation_evidence() {
    let image = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one()],
        vec![Real::from(-1), Real::one()],
        vec![Real::from(-1)],
    ]);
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
        let Classification::Decided(refined) = parameter.refined(2, &policy).unwrap() else {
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
        let translated = parameter.translated(&Real::one());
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

/// Start four simultaneous imports and compare the retained authority for each coordinate.
#[test]
fn selected_field_import_concurrent_queries_share_the_retained_winner() {
    use crate::bezier_offset::selected_field_fiber;
    let parameter = selected_parameter(&CurveContext::STRICT);
    let barrier = std::sync::Barrier::new(4);
    let values = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..4)
            .map(|_| {
                scope.spawn(|| {
                    barrier.wait();
                    selected_field_fiber(&parameter, &CurveContext::STRICT).unwrap()
                })
            })
            .collect();
        workers
            .into_iter()
            .map(|worker| worker.join().unwrap())
            .collect::<Vec<_>>()
    });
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
        let expected =
            real_interval_from_parameter(&reference.data.authority.retained_parameter_refined(64));
        for refinements in [0, 2] {
            let selected = selected_parameter(&policy);
            let authority = &selected.data.authority;
            let denied = hypersolve::work_budget::with_budget(
                WorkBudget {
                    refinements,
                    promotions: 0,
                },
                || authority.retained_parameter_refined(64),
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let actual = real_interval_from_parameter(&authority.retained_parameter_refined(64));
            assert_eq!(actual.lower, expected.lower);
            assert_eq!(actual.upper, expected.upper);
            let warm = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
                real_interval_from_parameter(&authority.retained_parameter_refined(8))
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
/// still share the first 1023 bisections of [0,1]. Their order is decidable.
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
                .parameter(IsolatedRootInterval {
                    lower: Real::zero(),
                    upper: Real::one(),
                    exact_root: None,
                    distinct_root_count: 1,
                })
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
