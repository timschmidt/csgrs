//! Refused work must reach the caller even for stored topology and derivative evidence.
use super::*;
use crate::UncertaintyReason::BudgetExhausted;
use crate::bezier_tangent_order::{tangent_cross_sign, tangent_dot_sign};
use crate::test_support::{after_denial, decided, sqrt_half_parameter};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// A pair of oppositely directed quadratic fragments with certified vertex IDs.
fn two_edge_cycle() -> BezierArrangementGraph2 {
    let edge = |index, a, b| {
        BezierArrangementFragment2::new(
            index,
            0,
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(a, pt!(1, 0), b)),
            },
        )
        .with_topology_vertices(Some(index), Some(1 - index))
    };
    BezierArrangementGraph2::from_certified_fragments(vec![
        edge(0, pt!(0, 0), pt!(2, 0)),
        edge(1, pt!(2, 0), pt!(0, 0)),
    ])
}

/// A labelled two-edge cycle needs no refinement. Distinguish a fresh zero
/// allowance from a refusal already recorded by an enclosing operation.
#[test]
fn certified_cycle() {
    let graph = two_edge_cycle();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for filled in [false, true] {
            let walk = || {
                graph.traverse_retained_with_successor_rule(&[Some(1), Some(0)], filled, &policy)
            };
            let retry = || {
                after_denial(|| {
                    assert!(matches!(walk(), Classification::Uncertain(BudgetExhausted)))
                });
                decided(with_budget(WorkBudget::ZERO, walk).result.unwrap())
            };
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(retry);
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.operation_count("hypercurve", "retained-endpoint-scope"),
                    1
                );
                assert_eq!(
                    trace.path_count(
                        "hypercurve",
                        "retained-endpoint-scope",
                        "topology-connectivity-first"
                    ),
                    1
                );
                assert_eq!(
                    trace.operation_count("hypercurve", "retained-endpoint-image"),
                    0
                );
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = retry();
            assert_eq!(result.chains().len(), 1);
            assert!(result.chains()[0].is_closed());
            assert_eq!(result.chains()[0].fragment_indices(), [0, 1]);
        }
    }
}

/// A certified branch selects the second of two adjacent candidates
/// without requesting any endpoint derivatives.
#[test]
fn certified_branch() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let choose = || successor::choose(0, &[1, 2], &[], &[], Some(2), false, &policy);
        after_denial(|| assert_eq!(choose(), Classification::Uncertain(BudgetExhausted)));
        assert_eq!(decided(choose()), Some(2));
    }
}

/// A comparison can spend the last available work before returning a
/// preference. A third candidate must not trigger another comparison.
#[test]
fn exhausted_comparison() {
    let refused = with_budget(WorkBudget::ZERO, || {
        let result = successor::unique_earliest(3, |i, j| {
            assert_eq!((i, j), (1, 0));
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            Classification::Decided(TurnOrdering::FirstBeforeSecond)
        });
        assert_eq!(result, Classification::Uncertain(BudgetExhausted));
    });
    assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(
        decided(successor::unique_earliest(3, |_, _| {
            Classification::Decided(TurnOrdering::FirstBeforeSecond)
        })),
        2
    );
}

/// Native direction with integral coordinates for independent turn and derivative checks.
fn ray(x: i32, y: i32) -> RetainedTangentVector {
    RetainedTangentVector::Native(Box::new(TangentVector {
        dx: Real::from(x),
        dy: Real::from(y),
    }))
}

/// Two rays above the positive x-axis swap preference for filled-left traversal.
#[test]
fn native_turn() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (filled, expected) in [
            (false, TurnOrdering::FirstBeforeSecond),
            (true, TurnOrdering::SecondBeforeFirst),
        ] {
            let turn = || {
                compare_retained_turn_from_base(&ray(1, 0), &ray(1, 1), &ray(0, 1), filled, &policy)
            };
            after_denial(|| assert_eq!(turn(), Classification::Uncertain(BudgetExhausted)));
            assert_eq!(decided(turn()), expected);
        }
    }
}

/// For (3t,t³) at 2t² = 1 and t positive, the reversed velocity is
/// parallel to (-2,-1). Acceleration stays upward and jerk points down.
#[test]
fn reversed_derivatives() {
    let source = RetainedAlgebraicDerivativeSource {
        curve: Box::new(BezierSubcurve2::Rational(
            crate::RationalBezier2::try_new(
                vec![pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 1)],
                vec![Real::one(); 4],
            )
            .unwrap(),
        )),
        parameter: sqrt_half_parameter(),
        reversed: true,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (order, expected) in [(1, ray(-2, -1)), (2, ray(0, 1)), (3, ray(0, -1))] {
            let replay =
                |saved| retained_algebraic_derivative(saved, Some(&source), order, &policy);
            after_denial(|| {
                assert!(matches!(
                    replay(None),
                    Classification::Uncertain(BudgetExhausted)
                ))
            });
            let derivative = decided(replay(None)).unwrap();
            after_denial(|| {
                assert!(matches!(
                    replay(Some(&derivative)),
                    Classification::Uncertain(BudgetExhausted)
                ))
            });
            let stored = decided(replay(Some(&derivative))).unwrap();
            let actual = retained_tangent_as_algebraic(&stored).unwrap();
            let expected = retained_tangent_as_algebraic(&expected).unwrap();
            assert_eq!(
                decided(tangent_cross_sign(&actual, &expected, &policy)),
                RealSign::Zero
            );
            assert_eq!(
                decided(tangent_dot_sign(&actual, &expected, &policy)),
                RealSign::Positive
            );
        }
    }
}

/// A selected exact scalar remains a selected negative witness on retry.
#[test]
fn selected_negation() {
    let root = AlgebraicRootRepresentation::from_exact_value(&Real::pi()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let negate = || crate::bezier_tangent_order::negate_algebraic_root(&root, &policy);
        after_denial(|| {
            assert!(matches!(
                negate(),
                Classification::Uncertain(BudgetExhausted)
            ))
        });
        assert_eq!(
            decided(negate()).unwrap().exact_point_witness(),
            Some(&-Real::pi())
        );
    }
}

/// A projection can refuse storage or work through either return channel.
/// An unrelated construction failure still uses the caller’s geometric reason.
#[test]
fn projection_refusals() {
    for fallback in [UncertaintyReason::Unsupported, UncertaintyReason::Boundary] {
        assert_eq!(
            arrangement_projection::<()>(Err(CurveError::StorageUnavailable), fallback),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        for reason in [UncertaintyReason::StorageUnavailable, BudgetExhausted] {
            let refusal = Classification::<()>::Uncertain(reason);
            assert_eq!(arrangement_projection(Ok(refusal), fallback), refusal);
            assert_eq!(
                arrangement_projection(
                    Err(CurveError::UncertainFiniteCurveProjection { reason }),
                    fallback
                ),
                refusal
            );
        }
        assert_eq!(
            arrangement_projection::<()>(
                Err(CurveError::Topology("missing chart".into())),
                fallback
            ),
            Classification::Uncertain(fallback)
        );
    }
}

/// Each of the five two-slot workspaces can fail independently, including
/// validation after both edges were walked. The first one-slot allocation
/// grows an outgoing edge list. No attempt may change the next traversal.
#[test]
fn cycle_storage_refusal() {
    let graph = two_edge_cycle();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for filled in [false, true] {
            let walk = || {
                graph.traverse_retained_with_successor_rule(&[Some(1), Some(0)], filled, &policy)
            };
            for (slots, skip) in (0..5).map(|i| (2, i)).chain([(1, 0)]) {
                assert!(matches!(
                    crate::storage::with_refused_workspace(slots, skip, walk),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
                let traversal = decided(walk());
                assert_eq!(traversal.chains().len(), 1);
                assert!(traversal.chains()[0].is_closed());
                assert_eq!(traversal.chains()[0].fragment_indices(), [0, 1]);
            }
        }
    }
}

/// Repeat labelled edges up to the indexing threshold. Refuse the first
/// vertex entry and the first bucket separately. Retry must preserve every
/// opposite edge in fragment order, with its complete predecessor count.
#[test]
fn indexed_adjacency_storage_refusal() {
    let graph = two_edge_cycle();
    let endpoints: Vec<_> = graph
        .fragments()
        .iter()
        .cycle()
        .take(EXACT_ENDPOINT_BUCKET_MIN_COUNT)
        .map(retained_topology_endpoint_data)
        .collect();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let adjacency = || retained_tangent_adjacency(&endpoints, &policy);
        for skip in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(1, skip, adjacency),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let (outgoing, predecessors) = decided(adjacency());
            assert_eq!(outgoing.len(), endpoints.len());
            assert_eq!(predecessors.len(), endpoints.len());
            for i in 0..endpoints.len() {
                let opposite: Vec<_> = (0..endpoints.len()).filter(|j| j % 2 != i % 2).collect();
                assert_eq!(predecessors[i], opposite.len());
                assert_eq!(outgoing[i], opposite);
            }
        }
    }
}

/// Shared coordinate storage requested on promotion or above the source degree.
type Pair = (AlgebraicRootRepresentation, AlgebraicRootRepresentation);

/// Promote two native candidates around a retained base. Neither a
/// refused pair nor cancellation during publication may choose a turn.
/// Retry in each orientation with the original borrowed base.
#[test]
fn mixed_turn_owners() {
    let base = RetainedTangentVector::Algebraic(Box::new(
        retained_tangent_as_algebraic(&ray(1, 0))
            .unwrap()
            .into_owned(),
    ));
    let first = ray(1, 1);
    let second = ray(0, 1);
    assert!(matches!(
        retained_tangent_as_algebraic(&base),
        Ok(Cow::Borrowed(_))
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (filled, expected) in [
            (false, TurnOrdering::FirstBeforeSecond),
            (true, TurnOrdering::SecondBeforeFirst),
        ] {
            let compare =
                || compare_retained_turn_from_base(&base, &first, &second, filled, &policy);
            for skip in 0..2 {
                assert_eq!(
                    crate::storage::interrupt_owner::<Pair, _>(skip, None, compare),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                );
                let token = crate::CancellationToken::new();
                let cancelled = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result = crate::storage::interrupt_owner::<Pair, _>(
                            skip,
                            Some(token.clone()),
                            compare,
                        );
                        assert_eq!(result, Classification::Uncertain(BudgetExhausted));
                    },
                );
                assert_eq!(
                    cancelled.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                assert_eq!(decided(compare()), expected);
            }
        }
    }
}

/// A reversed quadratic has an identically zero third derivative. Refusing
/// the other coordinate, either owner or a stored copy must stop the walk.
#[test]
fn derivative_storage() {
    use crate::storage::{interrupt_owner, refuse_box_for};
    use crate::test_support::check_rational_dispatch;
    use UncertaintyReason::StorageUnavailable;
    let curve = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(0, 0),
        pt!(1, 0),
        pt!(2, 1),
    ));
    let parameter = sqrt_half_parameter();
    let setup = || retained_algebraic_derivative_source(Some(&curve), &parameter);
    assert!(matches!(
        refuse_box_for::<BezierSubcurve2, _>(setup),
        Classification::Uncertain(StorageUnavailable)
    ));
    let mut source = decided(setup()).unwrap();
    source.reversed = true;
    let native = ray(1, -1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let zero = || retained_algebraic_derivative(None, Some(&source), 3, &policy);
        let failure = Classification::Uncertain(StorageUnavailable);
        for denied in [
            crate::bezier_offset::refuse_matching_row::<Real, _>(2, 1, zero),
            interrupt_owner::<Pair, _>(0, None, zero),
            refuse_box_for::<BezierAlgebraicTangentVector2, _>(zero),
        ] {
            assert_eq!(denied.map(|_| ()), failure);
        }
        let saved = decided(check_rational_dispatch((0, 0), zero)).unwrap();
        let read = || retained_algebraic_derivative(Some(&saved), None, 3, &policy);
        assert_eq!(
            refuse_box_for::<BezierAlgebraicTangentVector2, _>(read).map(|_| ()),
            failure
        );
        let Some(RetainedTangentVector::Algebraic(vector)) =
            decided(check_rational_dispatch((0, 0), read))
        else {
            panic!("missing zero derivative")
        };
        let (x, y) = vector.represented_coordinates().unwrap();
        assert_eq!(x, y);
        assert_eq!(x.interval.exact_root.as_ref(), Some(&Real::zero()));
        let first = || retained_algebraic_derivative(Some(&native), None, 1, &policy);
        assert_eq!(
            refuse_box_for::<TangentVector, _>(first).map(|_| ()),
            failure
        );
        let Some(RetainedTangentVector::Native(vector)) =
            decided(check_rational_dispatch((0, 0), first))
        else {
            panic!("missing native derivative")
        };
        assert_eq!((vector.dx, vector.dy), (Real::one(), Real::from(-1)));
    }
}

/// A refused endpoint key cannot become an absent point. Retry with the
/// original isolator, polynomial and local validation message intact.
#[test]
fn endpoint_storage() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::storage::refuse_box_for;
    let graph = two_edge_cycle();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let material = || {
            retained_endpoint_data(
                &graph.fragments()[0],
                RetainedEndpointScope::TangentOrder,
                &policy,
            )
            .unwrap()
        };
        assert!(matches!(
            refuse_box_for::<Point2, _>(material),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        assert!(matches!(
            decided(material()).start,
            Some(RetainedEndpointKey::Exact(_))
        ));
    }
    let mut root = crate::test_support::repeated_half_root();
    let message = "local selection retained for replay";
    root.validation.message = Some(message.to_owned());
    let pair = || RetainedEndpointKey::algebraic(&root, &root);
    for denied in [
        refuse_matching_row::<Real, _>(7, 0, pair),
        refuse_matching_row::<Real, _>(7, 1, pair),
        refuse_matching_row::<u8, _>(message.len(), 0, pair),
        refuse_box_for::<AlgebraicRootRepresentation, _>(pair),
    ] {
        assert!(matches!(
            denied,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
    }
    let RetainedEndpointKey::Algebraic { x, y } = decided(pair()) else {
        panic!("missing selected coordinates")
    };
    assert_eq!(*x, root);
    assert_eq!(*y, root);
}

/// Exercise the original straight quadratic before other tests can warm
/// the integer pool. A point-sized refusal must reach the first endpoint
/// box. Retry and also check nonconstant velocity on a second quadratic.
#[test]
fn quadratic_endpoint_storage() {
    #[cfg(target_os = "linux")]
    if std::env::var_os("HYPERCURVE_COLD_QUADRATIC").is_none() {
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "bezier_arrangement::work_tests::quadratic_endpoint_storage",
                "--nocapture",
            ])
            .env("HYPERCURVE_COLD_QUADRATIC", "1")
            .output()
            .unwrap();
        assert!(
            child.status.success(),
            "{}",
            String::from_utf8_lossy(&child.stderr)
        );
        assert!(String::from_utf8_lossy(&child.stdout).contains("1 passed"));
        return;
    }
    let graph = two_edge_cycle();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            retained_endpoint_data(
                &graph.fragments()[0],
                RetainedEndpointScope::TangentOrder,
                &policy,
            )
            .unwrap()
        };
        assert!(matches!(
            crate::bezier_offset::refuse_matching_row::<Point2, _>(1, 0, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let data = decided(crate::test_support::check_rational_dispatch((0, 4), query));
        let Some(RetainedTangentVector::Native(acc)) = data.start_second_derivative else {
            panic!("missing acceleration")
        };
        assert_eq!((acc.dx, acc.dy), (Real::zero(), Real::zero()));
        let curve = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            pt!(1, 2),
            pt!(3, 5),
            pt!(-1, 4),
        ));
        let data = decided(curve.endpoint_data(&policy));
        let acc = data.start_second_derivative.unwrap();
        assert_eq!((acc.dx, acc.dy), (Real::from(-12), Real::from(-8)));
    }
}
