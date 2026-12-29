//! Contact and ordering over independently selected coefficient fields.

use super::*;

/// A rational cubic at t³ = α meets the chord from (α,0) to (β,1).
/// The unit roots α³=1/2 and β³=1/3 were selected independently.
/// Reversing the chord negates every nonzero side, including displacements
/// smaller than the approximate terminal. Both homogeneous gauges are finite.
#[test]
fn independent_source_chord_replays_cubic_contact() {
    use crate::classify::LineSide::{Left, On, Right};
    use crate::test_support::decided_ok;
    let tiny = Real::from(2).powi_i64(-600).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let unit =
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(pt!(0, 0), pt!(1, 0)).unwrap())
                .unwrap()
                .parallel_left(r!(0))
                .unwrap();
        let alpha = algebraic_parameter(vec![-r!(1 / 2), r!(0), r!(0), r!(1)]);
        let beta = algebraic_parameter(vec![-r!(1 / 3), r!(0), r!(0), r!(1)]);
        let first = BezierAnalyticParallelPoint2::new(unit.clone(), alpha.clone(), &policy);
        let end = BezierAnalyticParallelPoint2::new(unit, beta, &policy)
            .translated(&r!(0), &r!(1), &policy)
            .unwrap();
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            first.into(),
            end.into(),
            &policy,
        ));
        let root = {
            let source = bezier_parameter_root_representation(&alpha).unwrap();
            let field = selected_source_field(vec![source.clone()]);
            let coefficients = vec![
                crate::test_support::decided(field.retained_root_value(&source))
                    .unwrap()
                    .scale(&r!(-1))
                    .unwrap(),
                field.constant(r!(0)).unwrap(),
                field.constant(r!(0)).unwrap(),
                field.constant(r!(1)).unwrap(),
            ];
            let selected = decided_ok(recursive_projective_polynomial_parameters(
                &field,
                coefficients,
                SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                &policy,
            ));
            assert_eq!(selected.len(), 1);
            selected[0].as_recursive_projective().unwrap().clone()
        };
        assert!(root.polynomial_authority().is_some());
        for (shift, forward, reversed) in [
            (r!(0), On, On),
            (tiny.clone(), Right, Left),
            (-tiny.clone(), Left, Right),
        ] {
            for gauge in [r!(1), r!(-2)] {
                let source = RationalBezier2::try_new(
                    vec![
                        Point2::new(shift.clone(), r!(0)),
                        Point2::new(shift.clone(), r!(0)),
                        Point2::new(shift.clone(), r!(0)),
                        Point2::new(&shift + r!(1), r!(0)),
                    ],
                    vec![gauge; 4],
                )
                .unwrap();
                let parallel = source.parallel_left(r!(0)).unwrap();
                if shift == r!(0) {
                    // Excluding the stationary origin preserves the unique contact.
                    // The reversed chord reaches it at its final endpoint.
                    let range = CurveParameterRange2::try_new(
                        BezierParameter2::Exact(r!(1 / 2)).into(),
                        BezierParameter2::Exact(r!(1)).into(),
                    )
                    .unwrap();
                    let line = chord.reversed().unwrap();
                    let visits = decided_ok(
                        line.parallel_intersections_on_regular_range(&parallel, &range, &policy),
                    );
                    let BezierAlgebraicChordParallelIntersections2::Contacts(hits) = visits else {
                        panic!("the cubic crosses once")
                    };
                    assert_eq!(hits.len(), 1);
                    assert_eq!(hits[0].tangent_cross_sign, RealSign::Positive);
                    assert_eq!(hits[0].tangent_dot_sign, RealSign::Positive);
                    assert_eq!(
                        decided_ok(
                            hits[0]
                                .chord_parameter
                                .cmp_by_refinement(&line.end_parameter(), &policy)
                        ),
                        std::cmp::Ordering::Equal
                    );
                    assert_eq!(
                        hits[0]
                            .parallel_parameter
                            .compare(&CurveParameter2::from_recursive_projective(root.clone()))
                            .unwrap(),
                        std::cmp::Ordering::Equal
                    );
                }
                let system = decided_ok(chord.recursive_projective_parallel_system_with_frame(
                    &parallel, None, false, &policy,
                ))
                .expect("the two chord endpoints share a recursive frame");
                assert_eq!(system.field.base_and_extension_path().0.sources().len(), 2);
                let sign = policy.bounded_exact_predicate_pass(|| {
                    system.incidence_sign_at_recursive_parameter(&root, &policy)
                });
                assert_eq!(
                    crate::classify::LineSide::from_real_sign(decided_ok(sign)),
                    forward
                );
                let point = BezierAnalyticParallelPoint2::new_with_tangent_distance_parameter(
                    parallel,
                    BezierAnalyticParallelPointParameter2::RecursiveProjective(root.clone()),
                    r!(0),
                    &policy,
                );
                if shift == Real::zero() {
                    let side = || point.retained_parameter_oriented_side_to_chord(&chord, &policy);
                    assert!(matches!(
                        crate::storage::refuse_workspace_for::<RecursiveQuadraticValue, _>(4, side),
                        Err(CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::StorageUnavailable
                        })
                    ));
                    // Refuse the next four-slot row too. The earlier
                    // coefficient lift must leave later stages retryable.
                    assert!(matches!(
                        crate::storage::interrupt_workspace_for::<RecursiveQuadraticValue, _>(
                            4, 1, None, side
                        ),
                        Err(CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::StorageUnavailable
                        })
                    ));
                    crate::test_support::after_denial(|| {
                        assert!(matches!(
                            side(),
                            Err(CurveError::UncertainFiniteCurveProjection {
                                reason: UncertaintyReason::BudgetExhausted
                            })
                        ))
                    });
                }
                for (line, expected) in [
                    (chord.clone(), forward),
                    (chord.reversed().unwrap(), reversed),
                ] {
                    let outcome = crate::policy::resolve_certified_value(&policy, |attempt| {
                        point
                            .retained_parameter_oriented_side_to_chord(&line, attempt)
                            .unwrap()
                    });
                    assert_eq!(outcome.value, Some(expected));
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                }
                assert!(point.data.recursive_projective_point.get().is_none());
            }
        }
        assert!(root.data.projection.parameter.get().is_none());
    }
}

/// Two local selections agree because the second equation is a positive
/// multiple of the first. Drop the original field handles, deny each
/// coefficient row and then compare the selections through the region API.
#[test]
fn independent_source_order_recovers_from_interrupted_join() {
    use crate::test_support::{after_denial, decided_ok};
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use std::cmp::Ordering;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let select = |foreign: bool| {
            let alpha = selected_square_root_source(r!(1 / 2));
            let beta = selected_square_root_source(r!(3 / 4));
            let field = selected_source_field(if foreign {
                vec![beta.clone(), alpha.clone()]
            } else {
                vec![alpha.clone()]
            });
            let mut relation = shifted_square_relation(&field, &alpha);
            if foreign {
                let scale = doubled_source_value(&field, &beta);
                for value in &mut relation {
                    *value = value.multiply(&scale).unwrap();
                }
            }
            local_polynomial_root(
                &field,
                relation,
                (r!(1), r!(2)),
                [RealSign::Negative, RealSign::Positive],
                &policy,
            )
        };
        let first = select(false);
        let second = select(true);
        let order = || {
            first
                .order_against_polynomial_root(&second, &policy)
                .unwrap()
        };
        after_denial(|| {
            assert_eq!(
                order(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        for skip in 0..2 {
            assert_eq!(
                crate::storage::interrupt_workspace(3, skip, None, order),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let cancel = CancellationToken::new();
            let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
                assert_eq!(
                    crate::storage::interrupt_workspace(3, skip, Some(cancel.clone()), order),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
        #[cfg(feature = "dispatch-trace")]
        let _scope = {
            hyperreal::dispatch_trace::reset();
            hyperreal::dispatch_trace::recording_scope()
        };
        assert_eq!(order(), Classification::Decided(Some(Ordering::Equal)));
        #[cfg(feature = "dispatch-trace")]
        assert_eq!(
            hyperreal::dispatch_trace::take_trace().path_count(
                "hypercurve",
                "recursive-polynomial-sign",
                "joined-source-rows"
            ),
            1
        );
        let a = CurveParameter2::from_recursive_projective(first.clone());
        let b = CurveParameter2::from_recursive_projective(second.clone());
        for (left, right) in [(&a, &b), (&b, &a)] {
            let result = left.compare_with_policy(right, &policy).unwrap();
            assert_eq!(result.value, Classification::Decided(Ordering::Equal));
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert_eq!(left.compare(right).unwrap(), Ordering::Equal);
        }
        assert!(first.data.projection.parameter.get().is_none());
        assert!(second.data.projection.parameter.get().is_none());
        assert_eq!(
            decided_ok(first.refined(4, &policy))
                .order_against_polynomial_root(&second, &policy)
                .unwrap(),
            Classification::Decided(Some(Ordering::Equal))
        );
    }
}

/// A refused point row must stop a two-field merge before it can expose
/// the incoming point alone. The retry keeps the original order and roots.
#[test]
fn source_union_projective_points_retry_after_refusal() {
    use crate::test_support::decided_ok;
    let point = |radicand| {
        let source = selected_square_root_source(radicand);
        let field = selected_source_field(vec![source.clone()]);
        BezierRecursiveQuadraticProjectivePoint2 {
            x: doubled_source_value(&field, &source),
            y: field.constant(r!(0)).unwrap(),
            denominator: field.constant(r!(1)).unwrap(),
        }
    };
    let first = point(r!(1 / 2));
    let second = point(r!(3 / 4));
    let input = [
        first.clone(),
        BezierRecursiveQuadraticProjectivePoint2 {
            x: first.denominator.clone(),
            ..first.clone()
        },
    ];
    let field = first.denominator.field();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let merge = || recursive_merge_projective_point_fields(&field, &input, &second, &policy);
        assert!(matches!(
            crate::storage::refuse_workspace_for::<BezierRecursiveQuadraticProjectivePoint2, _>(
                2, merge
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        crate::test_support::after_denial(|| {
            assert!(matches!(
                merge(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let (joined, prior, incoming) = decided_ok(merge()).unwrap();
        assert_eq!(prior.len(), 2);
        for (point, square) in [(&prior[0], 2), (&prior[1], 1), (&incoming, 3)] {
            assert!(point.x.field().same_field(&joined));
            assert!(point.y.is_structurally_zero());
            assert_eq!(decided_ok(point.x.sign(&policy)), RealSign::Positive);
            let difference = point
                .x
                .square()
                .unwrap()
                .subtract(&joined.constant(Real::from(square)).unwrap())
                .unwrap();
            assert_eq!(decided_ok(difference.sign(&policy)), RealSign::Zero);
            let weight = point
                .denominator
                .subtract(&joined.constant(r!(1)).unwrap())
                .unwrap();
            assert_eq!(decided_ok(weight.sign(&policy)), RealSign::Zero);
        }
    }
}

/// A padded first speed 2x² equals one at x² = 1/2. The independent
/// parameter y² = 3/4 adds a second axis to the joined coefficient field.
#[test]
fn source_union_requires_both_speed_remainders() {
    use crate::bezier_offset::k06_selected_field_bench::{matching_rows, refuse_matching_row};
    #[cfg(feature = "dispatch-trace")]
    use hyperreal::dispatch_trace as trace;
    let x = selected_square_root_source(r!(1 / 2));
    let y = selected_square_root_source(r!(3 / 4));
    let mut coeffs = vec![Real::zero(); 13];
    coeffs[2] = Real::from(2);
    let speed = DenseTensorPolynomial::try_new(vec![13], coeffs).unwrap();
    let unit = DenseTensorPolynomial::try_new(vec![1], vec![Real::one()]).unwrap();
    let field =
        crate::test_support::decided(RecursiveQuadraticField::base(vec![x.clone()], speed, unit))
            .unwrap();
    let base = field.base_and_extension_path().0;
    let make = |field: &RecursiveQuadraticField, source: &AlgebraicRootRepresentation| {
        BezierRecursiveQuadraticProjectivePoint2 {
            x: doubled_source_value(field, source),
            y: field.constant(Real::zero()).unwrap(),
            denominator: field.constant(Real::one()).unwrap(),
        }
    };
    let point = make(&selected_source_field(vec![y.clone()]), &y);
    let before = [make(&field, &x)];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let target = || {
            recursive_quadratic_target_embedding(&field, &base, &y).map(|opt| {
                opt.map(|result| {
                    assert_eq!(result.target_axis, 1);
                    result.field
                })
            })
        };
        // The final two-term row is the independent target variable [0,1].
        // Its field and map alone are insufficient for Horner evaluation.
        let rows = matching_rows::<Real>(2, || {
            assert!(matches!(target(), Classification::Decided(Some(_))));
        });
        assert!(matches!(
            refuse_matching_row::<Real, _>(2, rows - 1, target),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let merge = || {
            recursive_merge_projective_point_fields(&field, &before, &point, &policy)
                .unwrap()
                .map(|opt| opt.map(|(f, _, _)| f))
        };
        let queries: [&dyn Fn() -> Classification<Option<RecursiveQuadraticField>>; 2] =
            [&target, &merge];
        for (query, _zeros) in queries.into_iter().zip([76, 258]) {
            // Both construction and rebase verification embed the speed
            // and divide its 13-term fiber by the equation for x.
            for skip in 0..4 {
                assert!(matches!(
                    refuse_matching_row::<Real, _>(13, skip, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
            }
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ))
            });
            let retry = || {
                crate::evaluate_under(policy.predicate_policy(), query)
                    .certified()
                    .unwrap()
            };
            #[cfg(feature = "dispatch-trace")]
            let result = {
                trace::reset();
                let result = trace::with_recording(retry);
                let snapshot = trace::take_trace();
                assert_eq!(snapshot.path_count("real", "mul", "exact-rational"), 4);
                assert_eq!(snapshot.path_count("real", "constructor", "zero"), _zeros);
                assert_eq!(
                    snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    16
                );
                assert_eq!(snapshot.correlation_summary().approximation_events, 0);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = retry();
            let joined = crate::test_support::decided(result).unwrap();
            let tuple = joined.base_and_extension_path().0;
            // The union compacts both intervals to exact point witnesses.
            // Check the original labels and the positive sheet separately.
            assert_eq!(tuple.sources().len(), 2);
            for (source, original) in tuple.sources().iter().zip([&x, &y]) {
                assert_eq!(source.constraint_index, original.constraint_index);
                assert_eq!(source.symbol, original.symbol);
                assert_eq!(source.interval_index, original.interval_index);
                assert_eq!(
                    source.polynomial_coefficients,
                    original.polynomial_coefficients
                );
                let root = source.exact_point_witness().unwrap();
                let sign = |value| {
                    hypersolve::classify_real_sign_predicate(
                        value,
                        hypersolve::PredicatePolicy::STRICT,
                    )
                    .value()
                };
                assert_eq!(sign(root), Some(hypersolve::PredicateSign::Positive));
                assert_eq!(
                    sign(&(root * root + &original.polynomial_coefficients[0])),
                    Some(hypersolve::PredicateSign::Zero)
                );
            }
            let speed = tuple.first_speed_squared();
            assert_eq!(speed.dimensions(), &[2, 1]);
            assert_eq!(speed.coefficients(), &[Real::one(), Real::zero()]);
            assert_eq!(tuple.second_speed_squared().coefficients(), &[Real::one()]);
        }
    }
}

/// Two coefficient axes select x⁷ = 1/2 on (0,1). Folding x⁶y⁶
/// therefore gives x⁵/2. Both the point map and the weight guard must
/// propagate an unavailable remainder before inspecting the next term.
#[test]
fn folded_axis_point_and_weight_replay() {
    use crate::bezier_offset::k06_selected_field_bench::refuse_matching_row;
    use crate::test_support::decided_ok;
    let x = bezier_parameter_root_representation(&algebraic_parameter(vec![
        -r!(1 / 2),
        r!(0),
        r!(0),
        r!(0),
        r!(0),
        r!(0),
        r!(0),
        r!(1),
    ]))
    .unwrap();
    let target = algebraic_parameter(vec![-r!(3 / 4), r!(0), r!(1)]);
    let field = selected_source_field(vec![x.clone(), x]);
    let base = field.base_and_extension_path().0;
    let mut terms = vec![Real::zero(); 49];
    terms[48] = Real::one();
    let value = recursive_quadratic_rational_value(
        &base,
        DenseTensorPolynomial::try_new(vec![7, 7], terms).unwrap(),
    )
    .unwrap();
    let point = BezierRecursiveQuadraticProjectivePoint2 {
        x: value.clone(),
        y: field.constant(Real::zero()).unwrap(),
        denominator: field.constant(Real::one()).unwrap(),
    };
    let other = selected_source_field(vec![bezier_parameter_root_representation(&target).unwrap()]);
    let unit = BezierRecursiveQuadraticProjectivePoint2 {
        x: other.constant(Real::one()).unwrap(),
        y: other.constant(Real::zero()).unwrap(),
        denominator: other.constant(Real::one()).unwrap(),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let merge = || {
            recursive_merge_projective_point_fields(
                &field,
                std::slice::from_ref(&point),
                &unit,
                &policy,
            )
        };
        let weight = || {
            recursive_quadratic_parallel_candidate_evaluation(
                &field,
                &base,
                std::slice::from_ref(&value),
                &[],
                true,
                &target,
                &policy,
            )
        };
        for skip in 0..2 {
            assert!(matches!(
                refuse_matching_row::<Real, _>(13, skip, merge),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            assert!(matches!(
                refuse_matching_row::<Real, _>(13, skip, weight),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        let (joined, points, _) = decided_ok(merge()).unwrap();
        assert_eq!(points.len(), 1);
        let evaluation = decided_ok(weight()).unwrap();
        let replay = evaluation
            .polynomial_value(std::slice::from_ref(&value))
            .unwrap();
        assert!(points[0].x.field().same_field(&joined));
        for result in [&points[0].x, &replay] {
            let expected = recursive_quadratic_rational_value(
                &result.field().base_and_extension_path().0,
                DenseTensorPolynomial::from_axis_polynomial(
                    2,
                    0,
                    &[r!(0), r!(0), r!(0), r!(0), r!(0), r!(1 / 2)],
                )
                .unwrap(),
            )
            .unwrap();
            assert!(result.subtract(&expected).unwrap().is_structurally_zero());
            assert_eq!(decided_ok(result.sign(&policy)), RealSign::Positive);
        }
    }
}
