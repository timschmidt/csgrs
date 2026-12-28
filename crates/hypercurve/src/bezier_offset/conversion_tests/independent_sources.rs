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
                    let line = chord.reversed();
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
                for (line, expected) in [(chord.clone(), forward), (chord.reversed(), reversed)] {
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
