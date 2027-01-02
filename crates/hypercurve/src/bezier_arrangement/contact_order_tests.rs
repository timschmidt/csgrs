//! Local angular order at regular tangencies, checked against explicit monomials.
use super::*;

/// Make the arc (12t, sign·t^degree) on the unit interval. Unit weights also
/// admit the quartic, whose first three normal derivatives vanish at zero.
fn monomial(degree: usize, sign: i32) -> BezierSubcurve2 {
    let controls: Vec<_> = (0..=degree)
        .map(|i| Point2::from_values((12 * i / degree) as i32, if i == degree { sign } else { 0 }))
        .collect();
    if degree == 2 {
        return BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
        ));
    }
    BezierSubcurve2::Rational(
        crate::RationalBezier2::try_new(controls, vec![Real::one(); degree + 1]).unwrap(),
    )
}

/// Include an incoming straight segment so the graph itself supplies the angular cut.
fn edge(index: usize, curve: BezierSubcurve2) -> BezierArrangementFragment2 {
    BezierArrangementFragment2::new(
        index,
        0,
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve,
        },
    )
}

/// In local coordinates, slopes at the same small positive x are ordered first
/// by sign, then by the first nonzero power. Move the angular cut and repeat
/// after permuting the candidates. Filled-left traversal reverses each half.
#[test]
fn zero_curvature_successors_use_the_departure_side_at_the_cut() {
    // Increasing signed slopes: -t², -t³, -t⁴, 0, t⁴, t³, t².
    let branches = [(2, -1), (3, -1), (4, -1), (2, 0), (4, 1), (3, 1), (2, 1)];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (dx, dy, ccw, filled) in [
            (1, 0, [3, 4, 5, 6, 0, 1, 2], [6, 5, 4, 3, 2, 1, 0]),
            (-1, 0, [0, 1, 2, 3, 4, 5, 6], [2, 1, 0, 6, 5, 4, 3]),
            (0, 1, [0, 1, 2, 3, 4, 5, 6], [6, 5, 4, 3, 2, 1, 0]),
        ] {
            for (i, &(a, sa)) in branches.iter().enumerate() {
                for (j, &(b, sb)) in branches.iter().enumerate() {
                    if i == j {
                        continue;
                    }
                    let incoming = crate::QuadraticBezier2::new(
                        Point2::from_values(-2 * dx, -2 * dy),
                        Point2::from_values(-dx, -dy),
                        pt!(0, 0),
                    );
                    let graph = BezierArrangementGraph2::from_certified_fragments(vec![
                        edge(0, BezierSubcurve2::Quadratic(incoming)),
                        edge(1, monomial(a, sa)),
                        edge(2, monomial(b, sb)),
                    ]);
                    for (left, order) in [(false, ccw), (true, filled)] {
                        let result =
                            graph.traverse_retained_with_successor_rule(&[], left, &policy);
                        let chosen = if order.iter().find(|&&n| n == i || n == j) == Some(&i) {
                            1
                        } else {
                            2
                        };
                        assert!(
                            matches!(result,Classification::Decided(ref walk) if walk.chains()[0].fragment_indices()==[0,chosen]),
                            "incoming ({dx},{dy}), branches {i} and {j}, filled-left {left}, expected {chosen}, got {result:?}"
                        );
                    }
                }
            }
        }
    }
}

/// At the midpoint of the quintic y=(2t−1)^5 the oriented odd derivative
/// changes sign under reversal. Reflect x as well to keep the outgoing tangent
/// pointing right. A vertical incoming direction puts both germs in one half.
#[test]
fn fifth_order_departure_at_forward_and_reversed_selected_cuts() {
    use crate::tests::decided;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let polynomial = decided(
            crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::from(2)],
                &policy,
            )
            .unwrap(),
        );
        let interval = decided(
            crate::BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap(),
        );
        let root = decided(
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                polynomial, interval, &policy,
            )
            .unwrap(),
        );
        for reversed in [false, true] {
            let orientation = if reversed { -1 } else { 1 };
            let controls = (0..=5)
                .map(|i| {
                    Point2::from_values(orientation * (2 * i - 5), if i % 2 == 0 { -1 } else { 1 })
                })
                .collect();
            let curve = BezierSubcurve2::Rational(
                crate::RationalBezier2::try_new(controls, vec![Real::one(); 6]).unwrap(),
            );
            for selected in [false, true] {
                let (cut, image) = if selected {
                    (
                        BezierParameter2::Algebraic(root.clone()),
                        Some(crate::test_support::decided(
                            BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                                &curve, &root, &policy,
                            ),
                        )),
                    )
                } else {
                    (
                        BezierParameter2::Exact(Real::from(Rational::fraction(1, 2).unwrap())),
                        None,
                    )
                };
                let (start, end, start_image, end_image) = if reversed {
                    (BezierParameter2::Exact(Real::zero()), cut, None, image)
                } else {
                    (cut, BezierParameter2::Exact(Real::one()), image, None)
                };
                let branch = BezierArrangementFragment2::new(
                    1,
                    0,
                    BezierSplitFragment2::RetainedBezier {
                        reversed,
                        start,
                        end,
                        source_curve: curve.clone(),
                        start_image,
                        end_image,
                    },
                );
                let incoming = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                    pt!(0, -2),
                    pt!(0, -1),
                    pt!(0, 0),
                ));
                let graph = BezierArrangementGraph2::from_certified_fragments(vec![
                    edge(0, incoming),
                    branch,
                    edge(2, monomial(2, 0)),
                ]);
                for filled_left in [false, true] {
                    let walk = decided(graph.traverse_retained_with_successor_rule(
                        &[],
                        filled_left,
                        &policy,
                    ));
                    let expected = if reversed != filled_left { 1 } else { 2 };
                    assert_eq!(
                        walk.chains()[0].fragment_indices(),
                        [0, expected],
                        "reversed {reversed}, selected {selected}, filled-left {filled_left}"
                    );
                }
            }
        }
    }
}

/// Permute a unique ray and a coincident pair. The north ray is in the
/// first angular half and the south ray in the second for an eastward
/// incoming edge. Within a shared eastward ray the straight departure
/// precedes the positive quartic counterclockwise, and follows it for a
/// filled-left face. An earliest coincident pair has no unique successor.
#[test]
fn only_ties_at_the_earliest_turn_block_the_walk() {
    let segment = |a, b, c| BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(a, b, c));
    let incoming = segment(pt!(-2, 0), pt!(-1, 0), pt!(0, 0));
    let north = segment(pt!(0, 0), pt!(0, 1), pt!(0, 2));
    let south = segment(pt!(0, 0), pt!(0, -1), pt!(0, -2));
    let straight = monomial(2, 0);
    let quartic = monomial(4, 1);

    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (unique, repeated, ccw_unique, filled_unique) in [
            (&north, &south, true, true),
            (&south, &north, false, false),
            (&straight, &quartic, true, false),
            (&quartic, &straight, false, true),
        ] {
            for unique_index in 1..=3 {
                let mut fragments = vec![edge(0, incoming.clone())];
                for index in 1..=3 {
                    let curve = if index == unique_index {
                        unique
                    } else {
                        repeated
                    };
                    fragments.push(edge(index, curve.clone()));
                }
                let graph = BezierArrangementGraph2::from_certified_fragments(fragments);
                for (filled_left, unique_wins) in [(false, ccw_unique), (true, filled_unique)] {
                    let walk =
                        graph.traverse_retained_with_successor_rule(&[], filled_left, &policy);
                    if unique_wins {
                        assert!(
                            matches!(walk,Classification::Decided(ref walk) if walk.chains()[0].fragment_indices()==[0,unique_index]),
                            "expected edge {unique_index}, filled-left {filled_left}, got {walk:?}"
                        );
                    } else {
                        assert!(
                            matches!(walk, Classification::Uncertain(UncertaintyReason::Boundary)),
                            "expected an unresolved earliest pair, got {walk:?}"
                        );
                    }
                }
            }
        }
    }
}

/// A proof of A < B < C suffices even when A and C cannot be compared
/// directly. Exercise every enumeration, including orders that discard B
/// before its comparison with C is needed.
#[test]
fn incomparable_contact_pair_can_be_ordered_through_a_third_peer() {
    for ranks in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        let result = successor::unique_earliest(3, |a, b| match (ranks[a], ranks[b]) {
            (0, 2) | (2, 0) => Classification::Uncertain(UncertaintyReason::RealSign),
            (a, b) if a < b => Classification::Decided(TurnOrdering::FirstBeforeSecond),
            _ => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        });
        assert_eq!(
            result,
            Classification::Decided(ranks.iter().position(|rank| *rank == 0).unwrap())
        );
    }
}

/// Keep an unresolved sign between two minimal contacts. A work or storage
/// refusal during the search for a third-branch witness ends the attempt.
#[test]
fn incomplete_contact_order_preserves_the_blocker_at_the_minimum() {
    for reason in [
        UncertaintyReason::RealSign,
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        let result = successor::unique_earliest(3, |a, b| match (a, b) {
            (0, 1) | (1, 0) => Classification::Uncertain(UncertaintyReason::RealSign),
            _ if reason.is_resource_failure() => Classification::Uncertain(reason),
            (2, _) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
            _ => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        });
        assert_eq!(result, Classification::Uncertain(reason));
    }
}

/// Two southbound directions differ by a symbolic zero that strict predicates
/// can leave unresolved. Both are nevertheless after the northbound ray, and
/// topology labels keep unrelated endpoint comparisons out of the witness.
/// Scope each walk separately so its approximate comparison qualifies that
/// walk and cannot affect a later construction on the same test thread.
#[test]
fn undecided_direction_among_later_peers_admits_the_unique_successor() {
    let zero = crate::test_support::terminally_unresolved_zero();
    let incoming = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(-2, 0),
        pt!(-1, 0),
        pt!(0, 0),
    ));
    let branches = [(Real::zero(), -1), (zero, -1), (Real::zero(), 1)];
    let mut fragments = vec![edge(0, incoming).with_topology_vertices(Some(0), Some(1))];
    for (i, (dx, dy)) in branches.into_iter().enumerate() {
        let branch = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            pt!(0, 0),
            Point2::new(dx.clone(), Real::from(dy)),
            Point2::new(dx * Real::from(2), Real::from(2 * dy)),
        ));
        fragments.push(edge(i + 1, branch).with_topology_vertices(Some(1), Some(i + 2)));
    }
    let graph = BezierArrangementGraph2::from_certified_fragments(fragments);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for filled_left in [false, true] {
            let prior = CurveContext::APPROXIMATE_512.retained_object_policy();
            let outcome = crate::evaluate_under(policy.predicate_policy(), || {
                graph.traverse_retained_with_successor_rule(&[], filled_left, &policy)
            });
            assert_eq!(
                outcome.certainty(),
                if policy == CurveContext::STRICT {
                    crate::CurveCertainty::Certified
                } else {
                    crate::CurveCertainty::Approximate512Consumed
                }
            );
            assert_eq!(
                CurveContext::APPROXIMATE_512.retained_object_policy(),
                prior
            );
            let walk = outcome.into_unverified();
            assert!(
                matches!(walk,Classification::Decided(ref walk) if walk.chains()[0].fragment_indices()==[0,3]),
                "north must precede both southern candidates: {walk:?}"
            );
        }
    }
}

/// Check the walk's own classification inside a denied scope, then retry
/// the same regular three-way junction after the refusal has gone out of scope.
#[test]
fn exhausted_work_cannot_publish_a_branch_then_poison_its_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let incoming = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(-2, 0),
        pt!(-1, 0),
        pt!(0, 0),
    ));
    let graph = BezierArrangementGraph2::from_certified_fragments(vec![
        edge(0, incoming),
        edge(1, monomial(4, 1)),
        edge(2, monomial(4, 1)),
        edge(3, monomial(2, 0)),
    ]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let walk = || graph.traverse_retained_with_tangent_order(&policy);
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                walk(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert!(denied.result.is_err());
        let retry = with_budget(WorkBudget::UNLIMITED, walk).result.unwrap();
        assert!(
            matches!(retry,Classification::Decided(ref walk) if walk.chains()[0].fragment_indices()==[0,3])
        );
    }
}
