//! Check that selected-axis projection charges only required resultants, propagates work
//! refusal through degree continuation and permits an exact retry.

use super::*;
use crate::test_support::ratio as fraction;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// Select the root of x² = 1/d in the supplied positive rational bracket.
fn source(square_denominator: i32, lower: Real, upper: Real) -> AlgebraicRootRepresentation {
    let parameter = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![
            -fraction(1, i64::from(square_denominator)),
            Real::zero(),
            Real::one(),
        ])
        .unwrap(),
        BezierParameterInterval::try_new(lower, upper).unwrap(),
    )
    .unwrap();
    parameter_representation(&parameter, &CurveContext::STRICT).unwrap()
}

/// Compare ascending rational coefficients up to a nonzero factor using
/// independent integer coefficients with a nonzero constant term. Dense
/// storage can retain zero coefficients above the mathematical degree.
fn assert_equation(actual: &[Real], expected: &[i32]) {
    assert!(actual.len() >= expected.len());
    assert_ne!(actual[0], Real::zero());
    for (power, coefficient) in actual.iter().enumerate() {
        let reference = expected.get(power).copied().unwrap_or(0);
        assert_eq!(
            coefficient * Real::from(expected[0]),
            &actual[0] * Real::from(reference)
        );
    }
}

/// The sum of the two quadratic roots needs two eliminations. The product
/// needs one because its squared value is already rational. Check both
/// eliminants, exact promotion charges and the retry after each smaller budget.
#[test]
fn dense_projection_charges_only_needed_selected_axis_resultants_and_retries_exactly() {
    let sources = [
        source(2, fraction(2, 3), fraction(3, 4)),
        source(3, fraction(1, 2), fraction(2, 3)),
    ];
    // The sum needs two norms. For the product, the first norm contains only
    // y^2, so reduction by y^2=1/3 removes the other source axis exactly.
    for (source_terms, required_promotions, eliminant) in [
        (vec![4, 2], 2, &[1, 0, -60, 0, 36][..]),
        (vec![6], 1, &[-1, 0, 6][..]),
    ] {
        let mut coefficients = vec![Real::zero(); 8];
        coefficients[1] = Real::one();
        for index in source_terms {
            coefficients[index] = -Real::one();
        }
        let relation = DenseTensorPolynomial::try_new(vec![2, 2, 2], coefficients).unwrap();
        let project = || selected_dense_last_axis_projection(&relation, &sources).unwrap();
        let expected = project();
        let Classification::Decided(projected) = &expected else {
            panic!("expected a univariate projection")
        };
        assert_eq!(projected.dimensions().len(), 1);
        // (t² − 5/6)² = 2/3 for the sum. For the product, t² = 1/6.
        assert_equation(projected.coefficients(), eliminant);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for promotions in 0..required_promotions {
                let denied = evaluate_with_budget(
                    policy.predicate_policy(),
                    WorkBudget {
                        refinements: 4096,
                        promotions,
                    },
                    || {
                        assert_eq!(
                            project(),
                            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                        );
                    },
                );
                assert_eq!(
                    denied.result.unwrap_err().kind(),
                    WorkKind::AlgebraicPromotion
                );
                assert_eq!(denied.usage.promotions, promotions);
            }
            let retry = evaluate_with_budget(
                policy.predicate_policy(),
                WorkBudget {
                    refinements: 4096,
                    promotions: required_promotions,
                },
                project,
            );
            assert_eq!(retry.result.unwrap().certified().unwrap(), expected);
            assert_eq!(retry.usage.promotions, required_promotions);
        }
    }
}

/// Eliminating one coordinate from x = y and x² = 1/2 gives 2t² − 1.
/// Preserve a denied continuation at the adapter and recover with one promotion.
#[test]
fn bivariate_projection_adapter_preserves_budget_failure_through_degree_continuation() {
    let first = BivariatePolynomial::new(vec![vec![Real::zero(), -Real::one()], vec![Real::one()]]);
    let second = BivariatePolynomial::new(vec![
        vec![-fraction(1, 2)],
        vec![Real::zero()],
        vec![Real::one()],
    ]);
    let project = || {
        hypersolve::curve_resultant::resultant_bivariate_polynomial_system_complete(
            &first,
            &second,
            CurveResultantParameter::First,
            CurveIntersectionResultantConfig {
                min_precision: -512,
                max_resultant_degree: 0,
            },
        )
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let Classification::Decided(Some(expected)) =
            resultant_parameter_polynomial(project(), &policy).unwrap()
        else {
            panic!("the exact unbudgeted resultant must yield a polynomial");
        };
        let denied = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, || {
            assert!(matches!(
                resultant_parameter_polynomial(project(), &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || resultant_parameter_polynomial(project(), &policy).unwrap(),
        );
        let Classification::Decided(Some(actual)) = retry.result.unwrap().certified().unwrap()
        else {
            panic!("the larger budget must retain the exact polynomial");
        };
        assert_equation(actual.coefficients(), &[-1, 0, 2]);
        assert_eq!(actual.coefficients(), expected.coefficients());
        assert_eq!(retry.usage.promotions, 1);
    }
}

/// With x² = 1/2 the norm of 1 + y⁶ + x is 1/2 + 2y⁶ + y¹².
/// Refusing the first thirteen-entry product must stop projection and
/// leave both the relation and the selected source usable for a retry.
#[test]
fn dense_projection_preserves_quadratic_norm_storage_refusal() {
    use super::super::k06_selected_field_bench::refuse_matching_row;

    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 7],
        [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0]
            .map(Real::from)
            .to_vec(),
    )
    .unwrap();
    let project = || selected_dense_last_axis_projection(&relation, &sources).unwrap();
    assert_eq!(
        refuse_matching_row::<Real, _>(13, 0, project),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let retry = crate::test_support::decided(project());
    assert_eq!(retry.dimensions(), &[13]);
    assert_equation(
        retry.coefficients(),
        &[1, 0, 0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 2],
    );
}

/// An unrelated linear component crosses the isolator of 1/√2 but
/// misses the selected root. Its box certificate alone cannot prove
/// incidence at the candidate. Refining the isolator excludes the crossing.
#[test]
fn dense_projection_distinguishes_a_box_crossing_from_a_selected_root() {
    let root = source(2, fraction(2, 3), fraction(3, 4));
    let candidate = crate::test_support::decided_ok(
        BezierParameter2::from_algebraic_root_representation_unbounded(
            &root,
            &CurveContext::STRICT,
        ),
    );
    let midpoint = ((&root.interval.lower + &root.interval.upper) / Real::from(2)).unwrap();
    assert!(
        crate::test_support::real_order(&root.interval.lower, &midpoint).is_lt()
            && crate::test_support::real_order(&midpoint, &root.interval.upper).is_lt()
    );
    assert_ne!(
        Real::eval_poly(&root.polynomial_coefficients, &midpoint),
        Real::zero()
    );
    let linear =
        DenseTensorPolynomial::try_new(vec![2], vec![-midpoint.clone(), Real::one()]).unwrap();
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Root(crossing))) =
        projected_selected_dense_candidate_box_incidence(&linear, &[], &candidate, 0, 0)
    else {
        panic!("the initial box contains the linear zero")
    };
    assert!(
        crate::test_support::real_order(&crossing.candidate.interval.lower, &midpoint).is_lt()
            && crate::test_support::real_order(&midpoint, &crossing.candidate.interval.upper)
                .is_lt()
    );
    let mut refinement = BezierParameterRefinement2::new(&candidate, &CurveContext::STRICT);
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Disjoint(excluded))) =
        projected_selected_dense_candidate_box_incidence(
            &linear,
            &[],
            crate::test_support::decided_ok(refinement.refine_to(8)),
            0,
            0,
        )
    else {
        panic!("the refined box excludes the linear zero")
    };
    assert!(
        crate::test_support::real_order(&excluded.candidate.interval.upper, &midpoint).is_lt()
            || crate::test_support::real_order(&excluded.candidate.interval.lower, &midpoint)
                .is_gt()
    );
}

/// The selected x drops out of 1 + y⁶. A refused output must not
/// trigger a norm, which would square the polynomial and charge work.
#[test]
fn dense_projection_independent_axis_refusal_stops_before_norm() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    let mut coefficients = vec![Real::zero(); 14];
    coefficients[0] = Real::one();
    coefficients[6] = Real::one();
    let relation = DenseTensorPolynomial::try_new(vec![2, 7], coefficients).unwrap();
    let project = || selected_dense_last_axis_projection(&relation, &sources).unwrap();
    let budget = WorkBudget {
        promotions: 1,
        refinements: 4096,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let denied = evaluate_with_budget(policy.predicate_policy(), budget, || {
            refuse_matching_row::<Real, _>(7, 0, project)
        });
        assert_eq!(
            denied.result.unwrap().certified().unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(denied.usage.promotions, 0);
        let retry = evaluate_with_budget(policy.predicate_policy(), WorkBudget::ZERO, project);
        let result = crate::test_support::decided(retry.result.unwrap().certified().unwrap());
        assert_eq!(retry.usage.promotions, 0);
        assert_eq!(result.dimensions(), &[7]);
        assert_eq!(result.coefficients(), &relation.coefficients()[..7]);
    }
}

/// Stop a temporary batch at the first refused constant row. Earlier
/// removals belong only to that discarded batch. A fresh batch can
/// complete, while a genuine linear dependence permits a fallback.
#[test]
fn dense_projection_output_batch_stops_on_refusal() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let mut terms = vec![Real::zero(); 14];
    terms[0] = Real::one();
    terms[12] = -Real::one();
    let independent = DenseTensorPolynomial::try_new(vec![7, 2], terms.clone()).unwrap();
    let inputs = [independent.clone(), independent.clone(), independent];
    let mut batch = inputs.clone();
    assert_eq!(
        refuse_matching_row::<Real, _>(7, 1, || remove_independent_output_axes(&mut batch, 1)),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(batch[0].dimensions(), &[7]);
    assert_eq!(&batch[1..], &inputs[1..]);
    let mut retry = inputs;
    assert_eq!(
        remove_independent_output_axes(&mut retry, 1),
        Classification::Decided(Some(()))
    );
    for p in retry {
        assert_eq!(p.dimensions(), &[7]);
        assert_eq!(p.coefficients(), [1, 0, 0, 0, 0, 0, -1].map(Real::from));
    }
    terms[1] = Real::one();
    let mut dependent = [DenseTensorPolynomial::try_new(vec![7, 2], terms).unwrap()];
    assert_eq!(
        remove_independent_output_axes(&mut dependent, 1),
        Classification::Decided(None)
    );
    assert_eq!(dependent[0].dimensions(), &[7, 2]);
}

/// Extraction first copies the seven coefficients of the constant
/// parameter term. Refusing either row must reach both the retained
/// field and homogeneous evaluation callers. Retry at x² = 1/2 gives
/// the strictly positive constant 1 + x⁶.
#[test]
fn dense_projection_retained_coefficient_refusal() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let source = source(2, fraction(2, 3), fraction(3, 4));
    let one = DenseTensorPolynomial::try_new(vec![1], vec![Real::one()]).unwrap();
    let field = crate::test_support::decided(RecursiveQuadraticField::base(
        vec![source],
        one.clone(),
        one,
    ))
    .unwrap();
    let RecursiveQuadraticField::Base(base) = &field else {
        unreachable!();
    };
    let row =
        DenseTensorPolynomial::try_new(vec![7, 1], [1, 0, 0, 0, 0, 0, 1].map(Real::from).to_vec())
            .unwrap();
    let expression = TwoSquareRootExpression::from_rational(row).unwrap();
    let one = field.constant(Real::one()).unwrap();
    let extract = || recursive_quadratic_base_expression_coefficient(&expression, 0, base);
    let evaluate = || {
        recursive_quadratic_expression_projective_numerator(
            &expression,
            base,
            &field,
            &one,
            &one,
            0,
        )
    };
    for query in [&extract as &dyn Fn() -> _, &evaluate] {
        for skip in [0, 1] {
            assert!(matches!(
                refuse_matching_row::<Real, _>(7, skip, query),
                Err(UncertaintyReason::StorageUnavailable)
            ));
        }
        let expected = field.constant(fraction(9, 8)).unwrap();
        let difference = query().unwrap().subtract(&expected).unwrap();
        assert_eq!(
            difference.sign(&CurveContext::STRICT).unwrap(),
            Classification::Decided(RealSign::Zero)
        );
    }
}

/// On the positive source x² = 1/2 the target polynomial t² − x²
/// crosses zero at the positive candidate. Refuse the derivative or
/// either face before it can certify a crossing or trigger fallback.
#[test]
fn dense_projection_refused_candidate_rows() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    let candidate = crate::test_support::decided_ok(
        BezierParameter2::from_algebraic_root_representation_unbounded(
            &sources[0],
            &CurveContext::STRICT,
        ),
    );
    let mut terms = vec![Real::zero(); 21];
    terms[2] = Real::one();
    terms[6] = -Real::one();
    let relation = DenseTensorPolynomial::try_new(vec![7, 3], terms).unwrap();
    let incidence =
        || projected_selected_dense_candidate_box_incidence(&relation, &sources, &candidate, 0, 8);
    for (length, skip) in [(14, 0), (7, 0), (7, 1)] {
        assert!(matches!(
            refuse_matching_row::<Real, _>(length, skip, incidence),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    // A refused row of source selections must prevent face evaluation.
    assert!(matches!(
        crate::storage::refuse_workspace_for::<BezierParameter2, _>(sources.len(), incidence),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    // The source equation must also survive preparation of the face signs.
    assert!(matches!(
        crate::storage::with_refused_workspace(3, 0, incidence),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Root(certificate))) =
        incidence()
    else {
        panic!("a narrower positive source bracket separates both target faces")
    };
    assert!(
        crate::test_support::real_order(
            &certificate.candidate.interval.lower,
            &certificate.sources[0].interval.lower
        )
        .is_lt()
    );
    assert!(
        crate::test_support::real_order(
            &certificate.sources[0].interval.upper,
            &certificate.candidate.interval.upper
        )
        .is_lt()
    );
    let degree = || {
        selected_dense_last_axis_active_degree(&relation, &sources, &CurveContext::STRICT).unwrap()
    };
    assert_eq!(
        refuse_matching_row::<Real, _>(7, 0, degree),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(degree(), Classification::Decided(Some(2)));
}

/// Refuse the original fourteen-coefficient copy and the quotient grid
/// of a padded presentation of t⁶ − x. With 2x² = 1 the resulting norm
/// is proportional to 2t¹² − 1. No refusal should cost a promotion.
#[test]
fn dense_projection_refused_input_and_reduction() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    for extent in [2, 11] {
        let mut terms = vec![Real::zero(); extent * 7];
        terms[6] = Real::one();
        terms[7] = -Real::one();
        let p = DenseTensorPolynomial::try_new(vec![extent, 7], terms).unwrap();
        let query = || selected_dense_last_axis_projection(&p, &sources).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let budget = WorkBudget {
                refinements: 4096,
                promotions: 1,
            };
            let denied = evaluate_with_budget(policy.predicate_policy(), budget, || {
                refuse_matching_row::<Real, _>(14, 0, query)
            });
            assert_eq!(
                denied.result.unwrap().certified().unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(denied.usage.promotions, 0);
            let retry = evaluate_with_budget(policy.predicate_policy(), budget, query);
            assert_eq!(retry.usage.promotions, 1);
            let result = crate::test_support::decided(retry.result.unwrap().certified().unwrap());
            assert_eq!(result.dimensions(), &[13]);
            assert_equation(
                result.coefficients(),
                &[-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2],
            );
        }
    }
}

/// A univariate target with explicit padding through the last stored power.
fn target_row(coefficients: &[i32]) -> DenseTensorPolynomial {
    DenseTensorPolynomial::try_new(
        vec![coefficients.len()],
        coefficients.iter().copied().map(Real::from).collect(),
    )
    .unwrap()
}

/// Refusing the copy or primitive row of t⁶ − 1 must stop projection,
/// even though isolation of the full equation could otherwise succeed.
#[test]
fn dense_projection_square_free_refusal() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    let p = target_row(&[-1, 0, 0, 0, 0, 0, 1]);
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || selected_dense_last_axis_univariate(&p, &[], &context).unwrap();
        for result in [
            crate::storage::with_refused_workspace(7, 0, project),
            refuse_matching_row::<&hyperreal::Rational, _>(7, 0, project),
        ] {
            assert!(matches!(
                result,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let Classification::Decided(BezierSelectedDenseLastAxisUnivariate2::Polynomial {
            polynomial,
            square_free: true,
        }) = project()
        else {
            panic!("square-free projection required")
        };
        assert_eq!(polynomial.coefficients(), p.coefficients());
    }
}

/// Withhold each numeric row, the result list and both root equations.
/// Retrying must certify disjoint intervals around −1 and +1. A zero
/// radicand separately declines the numeric guide without claiming roots.
#[test]
fn dense_projection_guide_refusal_and_retry() {
    let p = target_row(&[-1, 0, 1, 0, 0, 0, 0]);
    let zero = target_row(&[0]);
    let one = target_row(&[1]);
    let guide = || selected_dense_guided_quadratic_parameters(&p, &zero, &one, &p, &[]).unwrap();
    for (len, skip) in [(7, 0), (7, 1), (2, 0), (2, 1), (3, 0), (3, 1)] {
        assert!(matches!(
            crate::storage::with_refused_workspace(len, skip, guide),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    let Classification::Decided(Some(roots)) = guide() else {
        panic!("two certified candidates expected")
    };
    assert_eq!(roots.len(), 2);
    for (root, x) in roots.iter().zip([-1, 1]) {
        let BezierParameter2::Algebraic(root) = root else {
            panic!("missing certificate")
        };
        assert_equation(root.polynomial().coefficients(), &[-1, 0, 1]);
        let lower = root.interval().start();
        let upper = root.interval().end();
        assert!(
            crate::test_support::real_order(lower, &Real::from(x)).is_lt()
                && crate::test_support::real_order(&Real::from(x), upper).is_lt()
        );
        assert!(if x < 0 {
            crate::test_support::real_order(upper, &Real::zero()).is_lt()
        } else {
            crate::test_support::real_order(lower, &Real::zero()).is_gt()
        });
    }
    assert!(matches!(
        selected_dense_guided_quadratic_parameters(&p, &zero, &zero, &p, &[]),
        Ok(Classification::Decided(None))
    ));
}

/// The selected equation t² − x with 2x² = 1 has norm 2t⁴ − 1.
/// Check that a denied request cannot return a midpoint guide and
/// that the retry retains the source and last-axis power ordering.
#[test]
fn dense_projection_midpoint_guide() {
    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    let p =
        DenseTensorPolynomial::try_new(vec![2, 3], [0, 0, 1, -1, 0, 0].map(Real::from).to_vec())
            .unwrap();
    let query = || guide_coefficients(&p, &sources);
    for skip in [0, 1] {
        assert_eq!(
            crate::storage::with_refused_workspace(1, skip, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let Classification::Decided(Some(row)) = query() else {
        panic!("missing guide")
    };
    assert!(row[0] < -2.0 / 3.0 && row[0] > -3.0 / 4.0);
    assert_eq!(&row[1..], &[0.0, 1.0]);
    let Classification::Decided(BezierSelectedDenseLastAxisUnivariate2::Polynomial {
        polynomial,
        square_free: true,
    }) = selected_dense_last_axis_univariate(&p, &sources, &CurveContext::STRICT).unwrap()
    else {
        panic!("missing norm")
    };
    assert_equation(polynomial.coefficients(), &[-1, 0, 0, 0, 2]);
}

/// (t − 1/4)(t − 3/4) has two roots in the reversed closed range.
/// Raising the lower bound removes exactly the first. A denied work
/// scope must stop before the general isolation fallback.
#[test]
fn dense_projection_subrange_after_denial() {
    use hypersolve::work_budget::{consume, with_budget};
    let p = BezierParameterPolynomial::try_new_power_basis(vec![
        fraction(3, 16),
        -Real::one(),
        Real::one(),
    ])
    .unwrap();
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (low, expected) in [(1, &[1, 3][..]), (2, &[3][..])] {
            let range =
                CurveParameterRange2::try_new(fraction(7, 8).into(), fraction(low, 4).into())
                    .unwrap();
            let query = || square_free_rational_unit_subrange_roots(&p, &range, &context).unwrap();
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    query(),
                    Some(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
            assert!(denied.result.is_err());
            let Some(Classification::Decided(roots)) = query() else {
                panic!("missing subrange")
            };
            assert_eq!(roots.len(), expected.len());
            for (root, &numerator) in roots.iter().zip(expected) {
                assert_eq!(
                    root.cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(fraction(numerator, 4)),
                        &context
                    )
                    .unwrap(),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
            }
        }
    }
}

/// Compare successful strict and approximate-policy dispatch with the
/// original rational projections, candidate certificates and subrange.
#[cfg(feature = "dispatch-trace")]
#[test]
fn dense_projection_isolation_dispatch_counts() {
    use hyperreal::dispatch_trace;
    let repeated = target_row(&[-1, 0, 3, 0, -3, 0, 1]);
    let p = target_row(&[-1, 0, 1, 0, 0, 0, 0]);
    let zero = target_row(&[0]);
    let one = target_row(&[1]);
    let sources = [source(2, fraction(2, 3), fraction(3, 4))];
    let selected =
        DenseTensorPolynomial::try_new(vec![2, 3], [0, 0, 1, -1, 0, 0].map(Real::from).to_vec())
            .unwrap();
    let range =
        CurveParameterRange2::try_new(fraction(7, 8).into(), fraction(1, 4).into()).unwrap();
    let poly = BezierParameterPolynomial::try_new_power_basis(vec![
        fraction(3, 16),
        -Real::one(),
        Real::one(),
    ])
    .unwrap();
    let check = |comparisons, scales| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
            scales
        );
    };
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(context.predicate_policy(), || {
            for (row, axes, comparisons, scales) in
                [(&repeated, &[][..], 2, 5), (&selected, &sources[..], 3, 3)]
            {
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(|| {
                    selected_dense_last_axis_univariate(row, axes, &context).unwrap()
                });
                assert!(matches!(
                    result,
                    Classification::Decided(BezierSelectedDenseLastAxisUnivariate2::Polynomial {
                        square_free: true,
                        ..
                    })
                ));
                check(comparisons, scales);
            }
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                selected_dense_guided_quadratic_parameters(&p, &zero, &one, &p, &[]).unwrap()
            });
            assert!(matches!(result,Classification::Decided(Some(roots)) if roots.len()==2));
            check(12, 3);
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                square_free_rational_unit_subrange_roots(&poly, &range, &context).unwrap()
            });
            assert!(matches!(result,Some(Classification::Decided(roots)) if roots.len()==2));
            check(27, 3);
        })
        .certified()
        .unwrap();
    }
}

/// Pass actual tagged reports for y = x through the same boundary as
/// quotient projections. The sine identity is exact but its point
/// equation is unresolved. The point one provably violates x = 0.
#[test]
fn tagged_source_replay_keeps_predicate_uncertainty() {
    let relation =
        DenseTensorPolynomial::try_new(vec![2, 2], [0, 1, -1, 0].map(Real::from).to_vec()).unwrap();
    let selection = |point: Real| {
        let mut source = AlgebraicRootRepresentation::from_exact_value(&point).unwrap();
        source.polynomial_coefficients = vec![Real::zero(), Real::one()];
        [source]
    };
    let project = |sources: &[AlgebraicRootRepresentation]| {
        selected_projection_coefficients(project_selected_tensor_fiber_via_tagged_norm(
            &relation, sources,
        ))
    };
    let unresolved = selection(crate::test_support::terminally_unresolved_zero());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            selected_dense_last_axis_active_degree(&relation, &unresolved, &policy).unwrap(),
            Classification::Uncertain(UncertaintyReason::Predicate)
        );
    }
    assert!(matches!(
        project(&unresolved),
        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
    ));
    assert!(matches!(
        project(&selection(Real::one())),
        Err(CurveError::InvalidBezierAlgebraicParameter)
    ));
    let Classification::Decided(row) = project(&selection(Real::zero())).unwrap() else {
        panic!("the certified point must project")
    };
    assert!(row.iter().any(|value| !value.definitely_zero()));
    assert_eq!(Real::eval_poly(&row, &Real::zero()), Real::zero());
}

/// On [2/3, 3/4], (t − 1/2)² has positive endpoint values and
/// derivative. Horner evaluation on the full box reaches zero.
/// Distinguish the five source intervals on a face from the six
/// intervals in the joint value and derivative tests.
#[test]
fn dense_projection_enclosure_refusal() {
    use super::super::k06_selected_field_bench::refuse_matching_row;
    use hypersolve::RealInterval;
    let sources = vec![source(2, fraction(2, 3), fraction(3, 4)); 5];
    let candidate = crate::test_support::decided_ok(
        BezierParameter2::from_algebraic_root_representation_unbounded(
            &sources[0],
            &CurveContext::STRICT,
        ),
    );
    let relation = DenseTensorPolynomial::try_new(
        vec![1, 1, 1, 1, 1, 3],
        vec![fraction(1, 4), -Real::one(), Real::one()],
    )
    .unwrap();
    let query =
        || projected_selected_dense_candidate_box_incidence(&relation, &sources, &candidate, 0, 0);
    assert!(matches!(
        crate::storage::refuse_workspace_for::<AlgebraicRootRepresentation, _>(6, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    for (len, skip) in [(5, 0), (5, 1), (6, 0), (6, 1)] {
        let refused = refuse_matching_row::<RealInterval, _>(len, skip, query);
        assert!(
            matches!(
                refused,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ),
            "len={len} skip={skip} {refused:?}"
        );
    }
    // One combined row serves both tests. Neither the previous step
    // nor the joint evaluation needs a five-root clone.
    use super::super::k06_selected_field_bench::matching_rows;
    for (len, expected) in [(5, 0), (6, 1)] {
        assert_eq!(
            matching_rows::<AlgebraicRootRepresentation>(len, || {
                assert!(matches!(
                    query(),
                    Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Disjoint(_)))
                ));
            }),
            expected
        );
    }
    #[cfg(feature = "dispatch-trace")]
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        let result = trace::with_recording(|| {
            crate::evaluate_under(policy.predicate_policy(), query)
                .certified()
                .unwrap()
        });
        assert!(matches!(
            result,
            Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Disjoint(_)))
        ));
        let snapshot = trace::take_trace();
        assert_eq!(
            snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
            10
        );
        assert_eq!(snapshot.path_count("real", "mul", "exact-rational"), 18);
        assert_eq!(snapshot.correlation_summary().approximation_events, 0);
    }
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Disjoint(certificate))) =
        query()
    else {
        panic!("positive derivative and lower face exclude the entire bracket");
    };
    assert_eq!(certificate.sources.len(), sources.len());
    assert_eq!(certificate.candidate.interval, sources[0].interval);
}

/// On a reversed unit span the lower endpoint is still zero. Drop it
/// without allocating another parameter row or changing isolation order.
#[test]
fn bounds_regression_span_ownership() {
    let range = CurveParameterRange2::try_new(Real::one().into(), Real::zero().into()).unwrap();
    let domain = CurveParameterDomain2::new(&range, None).with_finite_inclusion([false, true]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut input = Some(vec![
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(fraction(1, 2)),
            BezierParameter2::Exact(Real::one()),
        ]);
        let address = input.as_ref().unwrap().as_ptr();
        let projection = crate::test_support::decided_ok(selected_axis_parameters_in_domain(
            domain,
            &policy,
            |_| {
                Ok(Classification::Decided(
                    BezierAlgebraicFiberProjection2::Parameters(input.take().unwrap()),
                ))
            },
        ));
        let BezierAlgebraicFiberProjection2::Parameters(roots) = projection else {
            panic!("expected finite visits")
        };
        assert_eq!(
            roots,
            [
                BezierParameter2::Exact(fraction(1, 2)),
                BezierParameter2::Exact(Real::one())
            ]
        );
        assert_eq!(roots.as_ptr(), address);
    }
}

/// The finite chart supplies zero. The increasing extension supplies two.
/// A refused or cancelled append cannot return the finite prefix.
#[test]
fn bounds_regression_ray_growth() {
    use crate::storage::interrupt_growth;
    let range = CurveParameterRange2::unit();
    let anchor = Real::one();
    let ray = crate::bezier_parameter::BezierParameterRay2 {
        anchor: &anchor,
        direction: BezierParameterRayDirection2::Increasing,
        barrier: None,
    };
    let domain = CurveParameterDomain2::new(&range, Some(ray));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            selected_axis_parameters_in_domain(domain, &policy, |chart| {
                let root = match chart {
                    SelectedThirdAxisDomain2::Finite(_) => Real::zero(),
                    SelectedThirdAxisDomain2::IncidentRay { .. } => Real::from(2),
                    _ => panic!("unexpected chart"),
                };
                Ok(Classification::Decided(
                    BezierAlgebraicFiberProjection2::Parameters(vec![BezierParameter2::Exact(
                        root,
                    )]),
                ))
            })
        };
        assert!(matches!(
            interrupt_growth::<BezierParameter2, _>(0, None, query),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        let token = crate::CancellationToken::new();
        let denied =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(matches!(
                    interrupt_growth::<BezierParameter2, _>(0, Some(token.clone()), query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
            });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        let BezierAlgebraicFiberProjection2::Parameters(roots) =
            crate::test_support::decided_ok(query())
        else {
            panic!("missing projection")
        };
        assert_eq!(
            roots,
            [
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::from(2))
            ]
        );
    }
}

/// A refused work scope must not run the enumerator. Cancellation
/// inside it must withhold a component as well as an empty list.
#[test]
fn bounds_regression_axis_denial() {
    let range = CurveParameterRange2::unit();
    let domain = CurveParameterDomain2::new(&range, None);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::test_support::after_denial(|| {
            let result = selected_axis_parameters_in_domain(domain, &policy, |_| {
                panic!("enumerated after denial")
            });
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        for answer in [
            BezierAlgebraicFiberProjection2::IdenticallyZero,
            BezierAlgebraicFiberProjection2::Parameters(Vec::new()),
        ] {
            let token = crate::CancellationToken::new();
            let denied = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = selected_axis_parameters_in_domain(domain, &policy, |_| {
                        token.cancel();
                        Ok(Classification::Decided(answer.clone()))
                    });
                    assert!(matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ));
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
    }
}

/// Empty and identically zero fibers have different downstream meanings.
/// Even a cached classification must first check the work scope.
#[test]
fn bounds_regression_constant_fiber() {
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for equation in [
            BezierSelectedDenseLastAxisUnivariate2::Empty,
            BezierSelectedDenseLastAxisUnivariate2::IdenticallyZero,
        ] {
            let query = || {
                isolate_selected_dense_last_axis_univariate(
                    &equation,
                    SelectedThirdAxisDomain2::Finite(&range),
                    &policy,
                )
            };
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            match (&equation, crate::test_support::decided_ok(query())) {
                (
                    BezierSelectedDenseLastAxisUnivariate2::Empty,
                    BezierAlgebraicFiberProjection2::Parameters(row),
                ) => assert!(row.is_empty()),
                (
                    BezierSelectedDenseLastAxisUnivariate2::IdenticallyZero,
                    BezierAlgebraicFiberProjection2::IdenticallyZero,
                ) => {}
                _ => panic!("wrong constant fiber"),
            }
        }
    }
}

/// Removing no columns still reports a denied operation, as does
/// processing a nonempty list. Neither case may touch the inputs.
#[test]
fn bounds_regression_output_axes() {
    let mut rows = [target_row(&[1, 0])];
    for len in 0..=1 {
        crate::test_support::after_denial(|| {
            assert_eq!(
                remove_independent_output_axes(&mut rows[..len], 0),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(rows[0].dimensions(), &[2]);
    }
    assert_eq!(
        remove_independent_output_axes(&mut rows, 0),
        Classification::Decided(Some(()))
    );
    assert_eq!(rows[0].coefficients(), &[Real::one()]);
}

/// A nonrational coefficient rules out the rational shortcut only in
/// a live scope. Denial cannot invite a second isolation algorithm.
#[test]
fn bounds_regression_nonrational() {
    let p = BezierParameterPolynomial::try_new_power_basis(vec![
        Real::from(2).sqrt().unwrap(),
        Real::one(),
    ])
    .unwrap();
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || square_free_rational_unit_subrange_roots(&p, &range, &policy).unwrap();
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Some(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert_eq!(query(), None);
    }
}
