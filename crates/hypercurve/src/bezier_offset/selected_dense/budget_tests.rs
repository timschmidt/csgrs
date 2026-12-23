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
    parameter_representation(&parameter, &CurveContext::STRICT)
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
    assert!(root.interval.lower < midpoint && midpoint < root.interval.upper);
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
        crossing.candidate.interval.lower < midpoint
            && midpoint < crossing.candidate.interval.upper
    );
    let mut refinement = BezierParameterRefinement2::new(&candidate, &CurveContext::STRICT);
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Disjoint(excluded))) =
        projected_selected_dense_candidate_box_incidence(
            &linear,
            &[],
            refinement.refine_to(8),
            0,
            0,
        )
    else {
        panic!("the refined box excludes the linear zero")
    };
    assert!(
        excluded.candidate.interval.upper < midpoint
            || excluded.candidate.interval.lower > midpoint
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
    let field = RecursiveQuadraticField::base(vec![source], one.clone(), one).unwrap();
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
    let Classification::Decided(Some(BezierDenseCandidateBoxIncidence2::Root(certificate))) =
        incidence()
    else {
        panic!("a narrower positive source bracket separates both target faces")
    };
    assert!(certificate.candidate.interval.lower < certificate.sources[0].interval.lower);
    assert!(certificate.sources[0].interval.upper < certificate.candidate.interval.upper);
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
