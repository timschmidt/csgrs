//! Refuse preimage storage without confusing a lost visit with an empty locus.
//! The unit source (t,0) makes the authored parameter directly observable.

use super::*;
use crate::CurvePointLocations2::{Components, EntireCurve, Locations};
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::test_support::{after_denial, bivariate, check_rational_dispatch};
use crate::{CancellationToken, CurvePointRationalForm2, RationalMap2, WorkBudget, WorkKind};

/// Use a rational span so both coordinate equations and their guards run.
fn segment() -> Curve2 {
    Curve2::try_from(
        RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0)], vec![r!(1), r!(1)]).unwrap(),
    )
    .unwrap()
}

/// Complete intersection diagnostics for this single rational support.
fn blocked(reason: UncertaintyReason) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Intersection,
        CurveFamily2::RationalBezier,
        reason,
    )
}

/// Make a closed visit in the unit chart without invoking an inverse solver.
fn visit(t: Real) -> CurveLocation2 {
    CurveLocation2::new(0, CurveSpanRange2::from_endpoints(r!(0), r!(1)), t.into())
}

/// A component of the original domain with its directed endpoint flags.
fn interval(a: Real, b: Real, flags: [bool; 2]) -> CurveLocationComponent2 {
    CurveLocationComponent2::from_span_parameters(
        0,
        r!(0),
        r!(1),
        CurveParameterSet2::Range(CurveParameterRange2::try_new(a.into(), b.into()).unwrap()),
        flags,
    )
    .unwrap()
}

/// Two components of `[0,1]` with the midpoint removed.
fn punctured() -> CurvePointLocations2 {
    Components(vec![
        interval(r!(0), r!(1 / 2), [true, false]),
        interval(r!(1 / 2), r!(1), [false, true]),
    ])
}

/// Both copies of the whole-domain identity must poll work. Cancel at
/// the last allocation after the entry check has already passed.
#[test]
fn whole_domain_copies() {
    let source = segment();
    let parts = punctured();
    let visits = Locations(vec![visit(r!(1 / 2))]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let all = || source.intersect_point_locations(&EntireCurve, &parts);
            let one = || source.intersect_point_locations(&visits, &EntireCurve);
            after_denial(|| {
                assert_eq!(all(), Err(blocked(BudgetExhausted)));
                assert_eq!(one(), Err(blocked(BudgetExhausted)));
                assert_eq!(
                    source.intersect_point_locations(&EntireCurve, &EntireCurve),
                    Err(blocked(BudgetExhausted))
                );
            });
            assert_eq!(
                storage::refuse_workspace_for::<CurveLocationComponent2, _>(2, all),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::refuse_workspace_for::<CurveLocation2, _>(1, one),
                Err(blocked(StorageUnavailable))
            );
            let token = CancellationToken::new();
            let stopped = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        storage::interrupt_workspace_for::<CurveLocationComponent2, _>(
                            2,
                            0,
                            Some(token.clone()),
                            all
                        ),
                        Err(blocked(BudgetExhausted))
                    );
                },
            );
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(check_rational_dispatch((0, 0), all).unwrap(), parts);
            assert_eq!(check_rational_dispatch((0, 0), one).unwrap(), visits);
            assert_eq!(
                source
                    .intersect_point_locations(&EntireCurve, &EntireCurve)
                    .unwrap(),
                EntireCurve
            );
        })
        .certified()
        .unwrap();
    }
}

/// Refuse the overlap list, range partition and isolated output. A midpoint
/// visit intersects neither open end, even after retry on the same lists.
#[test]
fn intersect_punctured_domain() {
    let source = segment();
    let parts = punctured();
    let visits = Locations(vec![visit(r!(1 / 2))]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let overlap = || source.intersect_point_locations(&parts, &parts);
            let single = || source.intersect_point_locations(&visits, &visits);
            let hole = || source.intersect_point_locations(&parts, &visits);
            for skip in 0..2 {
                assert_eq!(
                    storage::interrupt_growth::<CurveLocationComponent2, _>(skip, None, overlap),
                    Err(blocked(StorageUnavailable))
                );
            }
            assert_eq!(
                storage::interrupt_growth::<CurveLocationComponent2, _>(0, None, single),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::refuse_workspace_for::<CurveLocation2, _>(1, single),
                Err(blocked(StorageUnavailable))
            );
            let token = CancellationToken::new();
            let stopped = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        storage::interrupt_workspace_for::<CurveLocation2, _>(
                            1,
                            0,
                            Some(token.clone()),
                            single
                        ),
                        Err(blocked(BudgetExhausted))
                    );
                },
            );
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(check_rational_dispatch((0, 0), overlap).unwrap(), parts);
            assert_eq!(check_rational_dispatch((0, 0), single).unwrap(), visits);
            assert_eq!(
                check_rational_dispatch((0, 0), hole).unwrap(),
                Locations(vec![])
            );
        })
        .certified()
        .unwrap();
    }
}

/// Deduplicate covered visits in an unsorted list. The half-open interval
/// absorbs its left endpoint, leaving exactly one visit at its right end.
#[test]
fn mixed_component_order() {
    let source = segment();
    let range = interval(r!(1 / 4), r!(1 / 2), [true, false]);
    let single = |t| CurveLocationComponent2::from_location(visit(t));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let input = vec![
            single(r!(1)),
            single(r!(1 / 2)),
            range.clone(),
            single(r!(1 / 4)),
            single(r!(1)),
            single(r!(0)),
            single(r!(1 / 2)),
        ];
        let answer = source.normalize_point_components(input, &policy).unwrap();
        assert_eq!(
            answer,
            Components(vec![
                single(r!(0)),
                range.clone(),
                single(r!(1 / 2)),
                single(r!(1))
            ])
        );
    }
}

/// Refuse all three identity grids and both coordinate rows. Check the
/// recovered selection by value, then consume it on the original segment.
#[test]
fn identity_grids() {
    let point = CurvePoint2::from(pt!(r!(1 / 2), 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = segment();
        let query = || source.identity_point_locations_raw(&point, &policy);
        for (width, skip) in [(2, 0), (1, 0), (1, 1)] {
            assert_eq!(
                storage::interrupt_workspace_for::<Vec<Real>, _>(width, skip, None, query),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::interrupt_workspace_for::<Real, _>(width, skip, None, query),
                Err(blocked(StorageUnavailable))
            );
        }
        after_denial(|| assert_eq!(query(), Err(blocked(BudgetExhausted))));
        // The first completed query prepares the source. A second
        // projection can reuse it but still has to select the same visit.
        for products in [160, 154] {
            let Locations(items) = check_rational_dispatch((3, products), query).unwrap() else {
                panic!("one isolated visit")
            };
            assert_eq!(items.len(), 1);
            let t = items[0].parameter().unwrap();
            assert_eq!(t.compare(&r!(1 / 2).into()).unwrap(), Ordering::Equal);
            assert!(source.point_at(&t).unwrap().coincides_with(&point).unwrap());
        }
    }
}

/// A zero map over 2x−1 has two preimage intervals. Check the coefficient
/// owners, hole ordering, interval rows and span transfer before using both.
#[test]
fn mapped_pole() {
    let source = segment();
    let origin = CurvePoint2::from(pt!(0, 0));
    let map = RationalMap2::new(
        [bivariate(&[&[0]]), bivariate(&[&[0]])],
        bivariate(&[&[-1], &[2]]),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let query = || source.rational_image_point_locations(&map, &origin);
            after_denial(|| assert_eq!(query(), Err(blocked(BudgetExhausted))));
            assert_eq!(
                storage::refuse_workspace_for::<CurvePointRationalForm2, _>(2, query),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::interrupt_growth::<CurveParameter2, _>(0, None, query),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::interrupt_growth::<(CurveParameterSet2, [bool; 2]), _>(0, None, query),
                Err(blocked(StorageUnavailable))
            );
            for skip in 0..2 {
                assert_eq!(
                    storage::interrupt_growth::<CurveLocationComponent2, _>(skip, None, query),
                    Err(blocked(StorageUnavailable))
                );
            }
            let Components(parts) = check_rational_dispatch((3, 45), query).unwrap() else {
                panic!("two components")
            };
            assert_eq!(parts.len(), 2);
            for (part, (a, b, flags, t)) in parts.iter().zip([
                (r!(0), r!(1 / 2), [true, false], r!(1 / 4)),
                (r!(1 / 2), r!(1), [false, true], r!(3 / 4)),
            ]) {
                assert_eq!(part.span_index(), 0);
                assert_eq!(part.endpoint_inclusion(), flags);
                let CurveParameterSet2::Range(bounds) = part.parameters().unwrap() else {
                    panic!("interval")
                };
                assert_eq!(bounds.start().compare(&a.into()).unwrap(), Ordering::Equal);
                assert_eq!(bounds.end().compare(&b.into()).unwrap(), Ordering::Equal);
                assert!(!part.contains_parameter(&r!(1 / 2).into()).unwrap());
                let value = source.point_at_component(part, &t.into()).unwrap();
                assert!(
                    value
                        .rational_image(&map)
                        .unwrap()
                        .coincides_with(&origin)
                        .unwrap()
                );
            }
        })
        .certified()
        .unwrap();
    }
}

/// Check the discrete result and its chart at the public query boundary.
/// A prior denial must reach the fast paths for identity parameter transport.
#[test]
fn discrete_location_rows() {
    let source = segment();
    let point = CurvePoint2::from(pt!(r!(1 / 2), 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let locate = || source.point_locations(&point);
            assert_eq!(
                storage::interrupt_growth::<CurveLocation2, _>(0, None, locate),
                Err(blocked(StorageUnavailable))
            );
            assert_eq!(
                storage::refuse_workspace_for::<CurveLocation2, _>(1, locate),
                Err(blocked(StorageUnavailable))
            );
            let Locations(visits) = locate().unwrap() else {
                panic!("isolated location")
            };
            assert_eq!(visits.len(), 1);
            let part = CurveLocationComponent2::from_location(visits[0].clone());
            after_denial(|| {
                assert_eq!(locate(), Err(blocked(BudgetExhausted)));
                assert_eq!(
                    visits[0].parameter(),
                    Err(ExactCurveError::blocked_unattributed(
                        CurveOperation2::Evaluation,
                        BudgetExhausted
                    ))
                );
                assert_eq!(
                    part.parameters(),
                    Err(ExactCurveError::blocked_unattributed(
                        CurveOperation2::Evaluation,
                        BudgetExhausted
                    ))
                );
                assert_eq!(
                    part.contains_parameter(&r!(1 / 2).into()),
                    Err(ExactCurveError::blocked_unattributed(
                        CurveOperation2::Intersection,
                        BudgetExhausted
                    ))
                );
                assert_eq!(
                    source.point_at_component(&part, &r!(1 / 2).into()),
                    Err(ExactCurveError::blocked(
                        CurveOperation2::Evaluation,
                        source.family(),
                        BudgetExhausted
                    ))
                );
            });
            assert!(part.contains_parameter(&r!(1 / 2).into()).unwrap());
            assert!(
                source
                    .point_at_component(&part, &r!(1 / 2).into())
                    .unwrap()
                    .coincides_with(&point)
                    .unwrap()
            );
        })
        .certified()
        .unwrap();
    }
}
