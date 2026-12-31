//! Resource failures in selected elimination, endpoint bounds and chord construction.

use super::*;
use crate::{WorkBudget, WorkKind, evaluate_with_budget};

/// An exact rational fixture coefficient. All denominators used here are nonzero.
fn fraction(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Select the unique real root of a fixture polynomial in its rational isolating interval.
fn parameter(coefficients: Vec<Real>, lower: Real, upper: Real) -> BezierParameter2 {
    BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(coefficients).unwrap(),
            BezierParameterInterval::try_new(lower, upper).unwrap(),
        )
        .unwrap(),
    )
}

/// At the chosen pair the cubic coefficient vanishes and leaves a double contact at
/// the first parameter. Exercise the promotion charge and exact retry under both policies.
#[test]
fn selected_pair_subresultant_budget_preserves_even_contact_after_selected_degree_drop() {
    let third = fraction(1, 3);
    let four_fifths = fraction(4, 5);
    let alpha = parameter(
        vec![-fraction(1, 2), Real::zero(), Real::one()],
        fraction(2, 3),
        fraction(3, 4),
    );
    let beta = parameter(
        vec![
            &third * &four_fifths,
            Real::zero(),
            -(&third + &four_fifths),
            Real::zero(),
            Real::one(),
        ],
        fraction(1, 2),
        fraction(2, 3),
    );
    // (t-alpha)^2 + (beta^2-1/3)t^3 has an even contact at t=alpha.
    // Its cubic coefficient vanishes only in beta's selected factor.
    let mut coefficients = vec![vec![vec![Real::zero(); 4]; 3]; 3];
    coefficients[0][0][2] = Real::one();
    coefficients[1][0][1] = Real::from(-2);
    coefficients[2][0][0] = Real::one();
    coefficients[0][0][3] = -third;
    coefficients[0][2][3] = Real::one();
    let projected = TrivariatePolynomial { coefficients };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            projected_selected_trivariate_candidate_has_subresultant_root_with_resultant_limit(
                &projected, &alpha, &beta, &alpha, 0, &policy,
            )
            .unwrap()
        };
        assert_eq!(project(), Classification::Decided(true));
        for promotions in [0, 1] {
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
                promotions: 64,
            },
            project,
        );
        assert_eq!(
            retry.result.unwrap().certified().unwrap(),
            Classification::Decided(true)
        );
    }
}

/// Project the square of the real cube root of one half. A denied norm promotion must
/// stop projection, and a fresh scope must recover the unique root of `4t³ − 1`.
#[test]
fn selected_trivariate_projection_propagates_norm_budget_without_tensor_fallback() {
    let first = parameter(
        vec![-fraction(1, 2), Real::zero(), Real::zero(), Real::one()],
        fraction(3, 4),
        fraction(4, 5),
    );
    let second = BezierParameter2::Exact(Real::zero());
    // t=x^2 with x^3=1/2 needs the fixed-rank first-axis norm.
    let polynomial = TrivariatePolynomial::from_coefficients(vec![
        vec![vec![Real::zero(), Real::one()]],
        vec![vec![Real::zero()]],
        vec![vec![-Real::one()]],
    ])
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let project = || {
            selected_trivariate_third_axis_parameters_with_resultant_limit(
                &polynomial,
                &first,
                &second,
                SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                32,
                &policy,
            )
            .unwrap()
        };
        let expected = project();
        let Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) =
            &expected
        else {
            panic!("the retained cubic source must yield its exact square");
        };
        assert_eq!(parameters.len(), 1);
        let defining = [Real::from(-1), Real::zero(), Real::zero(), Real::from(4)];
        assert_eq!(
            signed_coefficients_at_parameter(&defining, &parameters[0], &CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        let denied = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                assert!(matches!(
                    project(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = evaluate_with_budget(
            policy.predicate_policy(),
            WorkBudget {
                refinements: 4096,
                promotions: 64,
            },
            project,
        );
        let Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(retried)) =
            retry.result.unwrap().certified().unwrap()
        else {
            panic!("the exact projection must remain available after exhaustion");
        };
        assert_eq!(&retried, parameters);
    }
}

/// A singleton endpoint has an exact box available for a fresh request.
/// It may repair an inconclusive local box, but cannot erase a work or storage
/// refusal reported by the operation that requested it.
#[test]
fn endpoint_box_fallback_preserves_resource_failures() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let point = Point2::new(Real::from(2), Real::from(3));
    let endpoint = CurvePoint2::from(point.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reason in [
            UncertaintyReason::StorageUnavailable,
            UncertaintyReason::BudgetExhausted,
        ] {
            assert_eq!(
                refine_local_endpoint_bounds(
                    &endpoint,
                    0,
                    &policy,
                    Classification::Uncertain(reason)
                ),
                Classification::Uncertain(reason)
            );
        }
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for bounds in [
                algebraic_chord_endpoint_bounds_refined(&endpoint, 0, &policy),
                algebraic_chord_endpoint_local_bounds_refined(&endpoint, 0, &policy),
            ] {
                assert_eq!(
                    bounds,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            }
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            refine_local_endpoint_bounds(
                &endpoint,
                0,
                &policy,
                Classification::Uncertain(UncertaintyReason::Predicate)
            ),
            Classification::Decided(Aabb2::from_point(point.clone()))
        );
    }
}

/// A zero-offset unit line evaluates to (t, 0). Reusing its parameter bracket
/// must surface a refused subdivision and still allow refinement on a fresh budget.
#[test]
fn incremental_endpoint_bounds_preserve_refusal_and_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let origin = Point2::new(Real::zero(), Real::zero());
    let unit = Point2::new(Real::one(), Real::zero());
    let parallel = QuadraticBezier2::from_line_segment(LineSeg2::try_new(origin, unit).unwrap())
        .unwrap()
        .parallel_left(Real::zero())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let alpha = parameter(
            vec![-fraction(1, 2), Real::zero(), Real::one()],
            fraction(2, 3),
            fraction(3, 4),
        );
        let endpoint = CurvePoint2::from(BezierAnalyticParallelPoint2::new(
            parallel.clone(),
            alpha,
            &policy,
        ));
        let mut refinement = AlgebraicChordEndpointBoundsRefinement2::new(&endpoint, &policy);
        let Classification::Decided(coarse) = refinement.refine_to(0) else {
            panic!("the initial parameter bracket must enclose the line point");
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                refinement.refine_to(4),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let Classification::Decided(fine) = refinement.refine_to(4) else {
            panic!("a fresh work scope must tighten the same endpoint bracket");
        };
        assert_ne!(coarse, fine);
        assert_eq!(fine.min_y(), &Real::zero());
        assert_eq!(fine.max_y(), &Real::zero());
        assert!(crate::test_support::real_order(fine.min_x(), &Real::zero()).is_gt());
        assert!(
            crate::test_support::real_order(&(fine.min_x() * fine.min_x()), &fraction(1, 2))
                .is_lt()
        );
        assert!(
            crate::test_support::real_order(&(fine.max_x() * fine.max_x()), &fraction(1, 2))
                .is_gt()
        );

        // The same endpoint path must stop on a refused Sturm row even
        // when it could still publish a conservative box from the input.
        let repeated = BezierParameter2::Algebraic(crate::test_support::repeated_half_parameter());
        let endpoint = CurvePoint2::from(BezierAnalyticParallelPoint2::new(
            parallel.clone(),
            repeated,
            &policy,
        ));
        let mut refinement = AlgebraicChordEndpointBoundsRefinement2::new(&endpoint, &policy);
        assert_eq!(
            refuse_comparison_row(|| refinement.refine_to(2)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            refinement.refine_to(2),
            Classification::Decided(Aabb2::from_point(Point2::new(fraction(1, 2), Real::zero())))
        );
    }
}

/// A cold rational cubic needs an input and output row for each homogeneous
/// component. At zero the box is the origin. Refuse each row before the
/// zero-offset endpoint can select the vertical chord's ordering axis.
#[test]
fn cold_rational_endpoint_projection() {
    use crate::storage::with_refused_workspace;
    use crate::test_support::weighted_cubic;
    let zero = BezierParameter2::Exact(Real::zero());
    let north = CurvePoint2::from(pt!(0, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for row in 0..6 {
            let curve = weighted_cubic();
            let bounds = || rational_bezier_point_bounds_refined(&curve, &zero, 0, &policy);
            assert_eq!(
                with_refused_workspace(4, row, bounds),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                bounds(),
                Classification::Decided(Aabb2::from_point(pt!(0, 0)))
            );
            for reverse in [false, true] {
                let origin = CurvePoint2::from(BezierAnalyticParallelPoint2::new(
                    weighted_cubic().parallel_left(Real::zero()).unwrap(),
                    zero.clone(),
                    &policy,
                ));
                let (a, b) = if reverse {
                    (&north, &origin)
                } else {
                    (&origin, &north)
                };
                let axis = || algebraic_chord_parameter_axis(a, b, &policy);
                assert_eq!(
                    with_refused_workspace(4, row, axis),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                );
                assert_eq!(
                    axis(),
                    Ok(Classification::Decided(
                        BezierAlgebraicChordParameterAxis2 {
                            axis: Axis2::Y,
                            coordinate_increases: !reverse,
                        }
                    ))
                );
            }
        }
    }
}

/// For 4u²=α and 4v²=α with α²=1/2, the equation v³=u³
/// selects only the image on the source's side of zero. A refused
/// five-row Sylvester matrix cannot certify either correspondence.
#[test]
fn selected_pair_subresultant_storage_preserves_the_selected_conjugate() {
    let projected = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::zero(), Real::zero(), Real::one()],
        vec![Real::zero()],
        vec![Real::zero()],
        vec![-Real::one()],
    ]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let BezierParameter2::Algebraic(alpha) = parameter(
            vec![-fraction(1, 2), Real::zero(), Real::one()],
            fraction(2, 3),
            fraction(3, 4),
        ) else {
            unreachable!()
        };
        let authority = BezierAlgebraicSelectedFiberAuthority2::new(
            BivariatePolynomial::new(vec![
                vec![Real::zero(), Real::zero(), Real::from(4)],
                vec![-Real::one()],
            ]),
            alpha,
            &policy,
        )
        .unwrap();
        let select = |lower: i32| {
            authority
                .parameter(IsolatedRootInterval {
                    lower: Real::from(lower),
                    upper: Real::from(lower + 1),
                    exact_root: None,
                    distinct_root_count: 1,
                })
                .unwrap()
        };
        let source = select(0);
        for (image, expected) in [(select(-1), false), (select(0), true)] {
            let correlate = || {
                algebraic_selected_fiber_pair_projected_root_via_subresultants(
                    &source, &image, &projected, None, &policy,
                )
                .unwrap()
            };
            let denied =
                k06_selected_field_bench::refuse_matching_row::<Vec<Real>, _>(25, 0, correlate);
            assert_eq!(
                denied,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(correlate(), Classification::Decided(expected));
        }
    }
}

/// Refusing either axis of a pair cannot run the certificate on a stale
/// rectangle. The tangent query must carry the same refusal across its
/// optional proof boundary. Retry on the exact midpoint in each chart.
#[test]
fn native_refinement_stops_pair_and_tangent_proofs() {
    use crate::test_support::{decided_ok, repeated_half_parameter};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for axis in [0, 1] {
            let repeated = BezierParameter2::Algebraic(repeated_half_parameter());
            let tangent = BezierAnalyticParallelPointParameter2::Bezier(repeated.clone());
            let bounds = || tangent.tangent_parameter_interval(2, &policy);
            assert!(matches!(
                refuse_comparison_row(bounds),
                Err(CurveError::StorageUnavailable)
            ));
            let mut pair = [
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::zero()),
            ];
            pair[axis] = repeated;
            let mut evaluations = 0;
            let query = |count: &mut usize| {
                refine_parameter_pair_for_certificate(&pair[0], &pair[1], &policy, |a, b| {
                    *count += 1;
                    Ok([a, b][axis].scalar().cloned())
                })
            };
            assert_eq!(
                refuse_comparison_row(|| query(&mut evaluations)).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(evaluations, 1);
            let half = fraction(1, 2);
            assert_eq!(decided_ok(query(&mut evaluations)), Some(half.clone()));
            assert_eq!(evaluations, 3);
            let interval = bounds().unwrap().unwrap();
            assert_eq!(interval.lower, half);
            assert_eq!(interval.upper, half);
        }
    }
}
