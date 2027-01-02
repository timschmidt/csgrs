//! Miter decisions at the boundary between offset spans and emitted geometry.

use super::chord_joins::{qualified_chord, selected_start};
use super::*;
use crate::bezier_offset::algebraic_point_distance_squared_at_most;
use crate::test_support::{after_denial, decided, decided_ok};
use crate::{BezierAlgebraicChord2, PredicatePolicy, evaluate_under};

/// Offset a straight run one unit to its left. Retaining a chord instead
/// of its materialized line keeps the same oriented finite endpoints.
fn span(start: Point2, end: Point2, retained: bool) -> ExactOffsetSpan2 {
    let policy = CurveContext::STRICT;
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        start.into(),
        end.into(),
        &policy,
    ));
    let mut result = decided_ok(exact_offset_span_from_algebraic_chord(
        &chord,
        &Real::one(),
        &policy,
    ));
    if retained {
        let support = decided_ok(BezierAlgebraicChord2::try_new(
            result.offset_start.clone(),
            result.offset_end.clone(),
            &policy,
        ));
        result.fragments = vec![retained_chord_fragment(support)];
        result.start_tangent = Some(CurveTangent2::AlgebraicChord(chord.clone()));
        result.end_tangent = Some(CurveTangent2::AlgebraicChord(chord));
    }
    result
}

/// The incoming line ends at (0,1) and the outgoing line starts at
/// (1,0). Their tangent supports meet outside both cuts at (1,1).
pub(super) fn outer(retained: bool) -> (ExactOffsetSpan2, ExactOffsetSpan2) {
    (
        span(p(-3, 0), p(0, 0), retained),
        span(p(0, 0), p(0, -3), retained),
    )
}

/// Check each directed endpoint independently, including both copies
/// of every shared vertex and the total number of pieces.
pub(super) fn assert_chain(fragments: &[BezierSplitFragment2], vertices: &[Point2]) {
    assert_eq!(fragments.len() + 1, vertices.len());
    for (fragment, pair) in fragments.iter().zip(vertices.windows(2)) {
        for (start, point) in [(true, &pair[0]), (false, &pair[1])] {
            let endpoint = decided_ok(curve_fragment_endpoint_point(
                fragment,
                start,
                &CurveContext::STRICT,
            ))
            .unwrap();
            assert!(decided(
                endpoint.same_point(&point.clone().into(), &CurveContext::STRICT)
            ));
        }
    }
}

/// Both a materialized leg and a zero-length no-op must honor denial.
/// Retry with the same arguments must produce exactly the expected chain.
#[test]
fn represented_leg_replays_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for x in [0, 1] {
            let mut fragments = Vec::new();
            let append = |out: &mut Vec<_>| {
                append_exact_line_join_with_parallel_tangencies(
                    out,
                    &p(0, 1),
                    &p(x, 1),
                    None,
                    &policy,
                )
            };
            after_denial(|| {
                assert_eq!(
                    append(&mut fragments),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                )
            });
            assert!(fragments.is_empty());
            decided_ok(append(&mut fragments));
            if x == 0 {
                assert!(fragments.is_empty());
            } else {
                assert_chain(&fragments, &[p(0, 1), p(1, 1)]);
            }
        }
    }
}

/// Even after one successful leg, refusing the next line owner must
/// restore the existing prefix. A growth failure cannot emit a partial join.
#[test]
fn promoted_miter_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (previous, next) = outer(false);
        let append = |out: &mut Vec<_>| {
            append_exact_miter_join(
                out,
                &previous,
                &next,
                &Real::one(),
                None,
                RealSign::Negative,
                RealSign::Positive,
                &policy,
            )
        };
        let mut fragments = previous.fragments.clone();
        let prefix = fragments.clone();
        for skip in 0..2 {
            let result = crate::bezier::refuse_line_image(skip, || append(&mut fragments));
            assert_eq!(result, Err(CurveError::StorageUnavailable));
            assert_eq!(fragments, prefix);
        }
        let mut empty = Vec::new();
        assert_eq!(
            crate::storage::interrupt_growth::<BezierSplitFragment2, _>(0, None, || append(
                &mut empty
            )),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(empty.is_empty());
        decided_ok(append(&mut fragments));
        assert_eq!(&fragments[..prefix.len()], prefix);
        assert_chain(&fragments[prefix.len()..], &[p(0, 1), p(1, 1), p(1, 0)]);
    }
}

/// The inclusive ratio is √2. Test strict separation on both sides
/// and exact equality for represented, mixed and retained supports.
#[test]
fn miter_limit_is_inclusive() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b) in [(false, false), (true, false), (false, true), (true, true)] {
            let (previous, _) = outer(a);
            let (_, next) = outer(b);
            for (limit, accepted) in [
                (q(7, 5), false),
                (Real::from(2).sqrt().unwrap(), true),
                (q(3, 2), true),
            ] {
                let mut fragments = Vec::new();
                let outcome = evaluate_under(policy.predicate_policy(), || {
                    append_exact_offset_join(
                        &mut fragments,
                        &previous,
                        &next,
                        &Real::one(),
                        &OffsetCornerStyle2::Miter { limit },
                        &policy,
                    )
                });
                assert_eq!(outcome.certainty(), CurveCertainty::Certified);
                decided_ok(outcome.into_unverified());
                if accepted {
                    assert_chain(&fragments, &[p(0, 1), p(1, 1), p(1, 0)]);
                } else {
                    assert_chain(&fragments, &[p(0, 1), p(1, 0)]);
                }
            }
        }
    }
}

/// Reversal produces parallel, distinct offset supports. There is no
/// finite miter apex, so join the two ends by the transverse bevel.
#[test]
fn reversal_joins_both_normal_ends() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b) in [(false, false), (true, false), (false, true), (true, true)] {
            let (previous, _) = outer(a);
            let next = span(p(0, 0), p(-3, 0), b);
            let mut fragments = Vec::new();
            decided_ok(append_exact_offset_join(
                &mut fragments,
                &previous,
                &next,
                &Real::one(),
                &OffsetCornerStyle2::Miter {
                    limit: Real::from(4),
                },
                &policy,
            ));
            assert_chain(&fragments, &[p(0, 1), p(0, -1)]);
        }
    }
}

/// Denied work cannot authorize the smooth-junction shortcut, a bevel
/// or either leg of a miter. Retry must restore the full chain.
#[test]
fn offset_join_replays_work() {
    for retained in [false, true] {
        let (previous, corner) = outer(retained);
        let smooth = span(p(0, 0), p(3, 0), retained);
        for (next, limit, count) in [(&smooth, 2, 0), (&corner, 1, 1), (&corner, 2, 2)] {
            let mut fragments = Vec::new();
            let append = |out: &mut Vec<_>| {
                append_exact_offset_join(
                    out,
                    &previous,
                    next,
                    &Real::one(),
                    &OffsetCornerStyle2::Miter {
                        limit: Real::from(limit),
                    },
                    &CurveContext::STRICT,
                )
            };
            after_denial(|| {
                assert_eq!(
                    append(&mut fragments),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                )
            });
            assert!(fragments.is_empty());
            decided_ok(append(&mut fragments));
            assert_eq!(fragments.len(), count);
        }
    }
}

/// The finite offset chord gives a stronger anchor than re-deriving a tangent.
/// A fast hit must still check work and consume the retained traversal.
#[test]
fn finite_support_replays_policy() {
    let mut selected = span(p(1, -1), p(3, -1), true);
    selected.fragments = vec![retained_chord_fragment(qualified_chord())];
    for at_start in [false, true] {
        let policy = CurveContext::APPROXIMATE_512;
        let query =
            || exact_offset_span_retained_tangent_support(&selected, at_start, &policy).unwrap();
        let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
        let (support, at_end) = decided_ok(outcome.into_unverified());
        assert_eq!(support.policy(), policy);
        assert_ne!(at_end, at_start);
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        assert!(matches!(
            policy.strict_predicate_pass(query),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        ));
        assert!(matches!(
            exact_offset_span_retained_tangent_support(&selected, at_start, &CurveContext::STRICT),
            Some(Err(CurveError::IncompatiblePredicatePolicy))
        ));
    }
}

/// A zero-piece span can still have an authored tangent chord. Its
/// qualification follows the support even without a finite anchor.
#[test]
fn tangent_support_replays_policy() {
    let tangent = CurveTangent2::AlgebraicChord(qualified_chord());
    let endpoint = p(1, 0).into();
    let policy = CurveContext::APPROXIMATE_512;
    let query = || exact_offset_retained_tangent_support(&tangent, &endpoint, &policy).unwrap();
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(decided_ok(outcome.into_unverified()).policy(), policy);
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// If the second cut is unavailable in a strict pass, keep the existing
/// prefix intact. The first leg alone would end at the wrong vertex.
#[test]
fn refused_second_leg_keeps_prefix() {
    let (previous, mut next) = outer(true);
    next.offset_start = selected_start();
    let mut fragments = previous.fragments.clone();
    let prefix = fragments.clone();
    let policy = CurveContext::APPROXIMATE_512;
    let result = policy.strict_predicate_pass(|| {
        append_exact_miter_join(
            &mut fragments,
            &previous,
            &next,
            &Real::one(),
            None,
            RealSign::Negative,
            RealSign::Positive,
            &policy,
        )
    });
    assert_eq!(
        result,
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    );
    assert_eq!(fragments, prefix);
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        append_exact_miter_join(
            &mut fragments,
            &previous,
            &next,
            &Real::one(),
            None,
            RealSign::Negative,
            RealSign::Positive,
            &policy,
        )
    });
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    decided_ok(outcome.into_unverified());
    assert_eq!(fragments.len(), prefix.len() + 2);
}

/// A represented 3-4-5 triangle must remain undecided after denial.
#[test]
fn represented_distance_replays_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            algebraic_point_distance_squared_at_most(
                &p(0, 0).into(),
                &p(3, 4).into(),
                &Real::from(25),
                &policy,
            )
        };
        after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert!(decided(query()));
    }
}

/// A refused selected-point box is terminal in either operand position.
/// Reusing the same point in a fresh scope can separate the squared bound.
#[test]
fn selected_distance_replays_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (_, a) = selected_circle_fixture_center(&policy);
        let b = p(2, 0).into();
        for (first, second) in [(&a, &b), (&b, &a)] {
            let query =
                || algebraic_point_distance_squared_at_most(first, second, &Real::one(), &policy);
            after_denial(|| {
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert!(!decided(query()));
        }
    }
}

/// The unit half-circle admits an interior unit chord, while the
/// diameter and longer cuts cannot be strictly inside the trim.
#[test]
fn circle_setback_replays_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let CurveTangent2::SelectedCircularEndpoint { fragment, .. } =
            tangent_family_with_cardinal_direction(4, 1, 0, &policy)
        else {
            unreachable!()
        };
        for length in [3, 2, 1] {
            let query =
                || fragment.endpoint_chord_setback_cut(true, &Real::from(length), false, &policy);
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            assert_eq!(decided_ok(query()).is_some(), length == 1);
        }
    }
}

/// A failed comparison inside refinement must stop the distance predicate.
/// The selected abscissa is √(1/2), so a box overlapping 1/2 after
/// squaring needs refinement and cannot use a denial as an equality.
#[test]
fn selected_distance_stops_at_failed_refinement() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let strict = CurveContext::STRICT;
    let parameter = crate::test_support::sqrt_half_parameter();
    let line = RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(); 2]).unwrap();
    let point = CurvePoint2::from(decided_ok(
        line.point_at_algebraic_parameter(&parameter, &strict),
    ));
    let origin = p(0, 0).into();
    for policy in [strict, CurveContext::APPROXIMATE_512] {
        let attempt = with_budget(WorkBudget::ZERO, || {
            let result =
                algebraic_point_distance_squared_at_most(&point, &origin, &q(1, 2), &policy);
            assert_eq!(
                result,
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(attempt.result.is_err());
        assert!(decided(algebraic_point_distance_squared_at_most(
            &point,
            &origin,
            &q(3, 4),
            &policy
        )));
    }
}

/// A smooth band needs no corner sector, but a denied scope cannot
/// supply even that decision or the source turn for an outer corner.
#[test]
fn band_semantics_replay_work() {
    let policy = CurveContext::STRICT;
    let (previous, corner) = outer(false);
    let smooth = span(p(0, 0), p(3, 0), false);
    for (next, expected) in [(&smooth, (true, true)), (&corner, (false, false))] {
        let query = || exact_offset_join_band_semantics(&previous, next, &Real::one(), &policy);
        after_denial(|| {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(decided_ok(query()), expected);
    }
}

/// Reversing the tangent at a shared source point selects opposite
/// offset ends. The sign test must wait until work is permitted.
#[test]
fn reversal_predicate_replays_work() {
    let (previous, _) = outer(false);
    let next = span(p(0, 0), p(-3, 0), false);
    let query = || exact_offset_spans_form_reversal(&previous, &next, &CurveContext::STRICT);
    after_denial(|| {
        assert_eq!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        )
    });
    assert!(decided_ok(query()));
}

/// An unavailable second support cannot mask the first support's
/// incompatible policy. Check the direct retained path before fallback.
#[test]
fn missing_support_keeps_policy_error() {
    let mut previous = span(p(1, -1), p(3, -1), true);
    let mut next = span(p(3, -1), p(3, -4), true);
    previous.fragments = vec![retained_chord_fragment(qualified_chord())];
    next.start_tangent = None;
    next.fragments.clear();
    let mut output = Vec::new();
    assert!(matches!(
        append_retained_support_miter_join(
            &mut output,
            &previous,
            &next,
            &Real::one(),
            None,
            RealSign::Negative,
            RealSign::Positive,
            &CurveContext::STRICT
        ),
        Some(Err(CurveError::IncompatiblePredicatePolicy))
    ));
    assert!(output.is_empty());
}

/// A represented source tangent can be recovered after a refused query
/// in both orientations, with magnitude given by the derivative at zero.
#[test]
fn parallel_tangent_replays_work() {
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::one())
        .unwrap();
    for (direction, dx) in [(RealSign::Positive, 2), (RealSign::Negative, -2)] {
        let query = || {
            exact_retained_parallel_represented_tangent(
                &parallel,
                &BezierParameter2::Exact(Real::zero()),
                direction,
                &CurveContext::STRICT,
            )
        };
        after_denial(|| {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(decided_ok(query()), Some((Real::from(dx), Real::zero())));
    }
}

/// A left turn at positive left distance is an inner join. The finite
/// supports meet at (−1,1). The outer miter limit cannot bevel this cut.
#[test]
fn inner_miter_ignores_outer_limit() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            let (previous, _) = outer(retained);
            let next = span(p(0, 0), p(0, 3), retained);
            let mut fragments = Vec::new();
            decided_ok(append_exact_offset_join(
                &mut fragments,
                &previous,
                &next,
                &Real::one(),
                &OffsetCornerStyle2::Miter {
                    limit: Real::zero(),
                },
                &policy,
            ));
            assert_chain(&fragments, &[p(0, 1), p(-1, 1), p(-1, 0)]);
        }
    }
}

/// Even a cut longer than the diameter uses the selected radius.
/// The negative result must carry the required construction policy.
#[test]
fn circle_setback_replays_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    let tangent = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        tangent_family_with_cardinal_direction(4, 1, 0, &policy)
    })
    .into_unverified();
    let CurveTangent2::SelectedCircularEndpoint { fragment, .. } = tangent else {
        unreachable!()
    };
    let query = || fragment.endpoint_chord_setback_cut(true, &Real::from(3), false, &policy);
    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(decided_ok(outcome.into_unverified()).is_none());
    assert!(matches!(
        policy.strict_predicate_pass(query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
}

/// Refusing a retained leg or the first output slot
/// must roll back the first leg, keeping the prefix reusable.
#[test]
fn retained_miter_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (previous, next) = outer(true);
        let append = |out: &mut Vec<_>| {
            append_exact_miter_join(
                out,
                &previous,
                &next,
                &Real::one(),
                None,
                RealSign::Negative,
                RealSign::Positive,
                &policy,
            )
        };
        let mut fragments = previous.fragments.clone();
        let prefix = fragments.clone();
        for skip in 0..2 {
            assert_eq!(
                crate::bezier_offset::refuse_chord(skip, || append(&mut fragments)),
                Err(CurveError::StorageUnavailable)
            );
            assert_eq!(fragments, prefix);
        }
        let mut empty = Vec::new();
        assert_eq!(
            crate::storage::interrupt_growth::<BezierSplitFragment2, _>(0, None, || append(
                &mut empty
            )),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert!(empty.is_empty());
        decided_ok(append(&mut fragments));
        assert_chain(&fragments[prefix.len()..], &[p(0, 1), p(1, 1), p(1, 0)]);
    }
}
