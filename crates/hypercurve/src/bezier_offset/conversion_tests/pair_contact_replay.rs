//! Reuse an isolated contact after the operation that selected it has ended.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{CurveCertainty, PredicatePolicy, evaluate_under};

/// Intersect counterclockwise unit halves centered at zero and one on
/// the x axis. Their only contact is (1/2, sqrt(3)/2). The tangent dot
/// is positive and the cuts straddle the midpoint in their own charts.
pub(super) fn upper_contact(
    policy: &CurveContext,
) -> (
    BezierAlgebraicCuspSemicirclePairParameterMap2,
    BezierAlgebraicCuspSemicirclePairContact2,
) {
    let first = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), policy);
    let translate = Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::from(6),
        Real::zero(),
    )
    .unwrap();
    let second = synthetic_reducible_cusp_semicircle((1, 4), ((1, 5), (1, 3)), policy)
        .transform_similarity(&translate)
        .unwrap();
    let BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
        parameter_map,
        contacts,
    } = decided_ok(first.pair_intersections(&second, policy))
    else {
        panic!("the upper halves must meet")
    };
    let [contact] = contacts.as_slice() else {
        panic!("expected one contact")
    };
    assert_eq!(contact.branch, 1);
    assert_eq!(contact.tangent_cross_sign, RealSign::Positive);
    (parameter_map, contact.clone())
}

/// Qualify the construction in a distinct observation so only replay
/// of the stored dependency can qualify a later query.
fn qualified_contact() -> (
    BezierAlgebraicCuspSemicirclePairParameterMap2,
    BezierAlgebraicCuspSemicirclePairContact2,
) {
    let policy = CurveContext::APPROXIMATE_512;
    let pair = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        upper_contact(&policy)
    })
    .into_unverified();
    assert_eq!(pair.0.data.policy, policy);
    pair
}

/// Deny work and then force a strict pass between cold and warm queries. The strict
/// pass must decline the terminal dependency without changing the map.
#[track_caller]
fn qualified_replay<T>(query: impl Fn() -> CurveResult<Classification<T>>) -> T {
    let run = || {
        let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, &query);
        assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
        decided_ok(outcome.into_unverified())
    };
    run();
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert!(matches!(
        CurveContext::APPROXIMATE_512.strict_predicate_pass(&query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    run()
}

/// The dot sign is positive even when all numerical work is exact.
/// Selecting the branch still depends on the qualified solve.
#[test]
fn tangent_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    assert_eq!(
        qualified_replay(|| map.tangent_dot_sign(&contact, &CurveContext::APPROXIMATE_512)),
        RealSign::Positive
    );
}

/// Reusing the angular equation directly must honor its contact proof
/// before endpoint shortcuts or interior sign tests in either chart.
#[test]
fn angular_order_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    for first in [true, false] {
        for t in [Real::zero(), r!(1 / 2), Real::one()] {
            let order = qualified_replay(|| {
                map.represented_contact_order_to_real_for_side(
                    &contact,
                    first,
                    &t,
                    &CurveContext::APPROXIMATE_512,
                )
            });
            assert_eq!(
                order,
                if t == Real::zero() || (!first && t == r!(1 / 2)) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Less
                }
            );
        }
    }
}

/// Importing a represented contact into a recursive field can hit a
/// cached frame. Each use still depends on the selected branch.
#[test]
fn recursive_frame_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    let policy = CurveContext::APPROXIMATE_512;
    for first in [true, false] {
        assert!(
            qualified_replay(|| map.recursive_represented_contact_frame(&contact, first, &policy))
                .is_some()
        );
    }
}

/// The native geometric reconstruction also returns both selected centers.
#[test]
fn geometric_frame_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    assert!(
        qualified_replay(
            || map.recursive_geometric_pair_contact_frame(&contact, &CurveContext::APPROXIMATE_512)
        )
        .is_some()
    );
}

/// Affine materialization preserves the selected positive y root.
#[test]
fn radial_point_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    let [x, y] = qualified_replay(|| {
        map.represented_selected_radial_contact_point(&contact, &CurveContext::APPROXIMATE_512)
    });
    assert!(x.is_valid() && y.is_valid());
    assert_eq!(
        represented_order_to_real(&x, &r!(1 / 2), &CurveContext::STRICT),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        represented_policy_sign(&y, &CurveContext::STRICT),
        Classification::Decided(RealSign::Positive)
    );
}

/// The rational quarter parameter at this contact has square 1/3.
#[test]
fn rational_visit_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    let target = finite_chart_unit_quarter();
    let policy = CurveContext::APPROXIMATE_512;
    let cuts = qualified_replay(|| {
        map.rational_parameters_for_contact(
            &contact,
            true,
            &target,
            &CurveParameterRange2::unit(),
            false,
            &policy,
        )
    });
    assert_eq!(cuts.len(), 1);
    assert_eq!(
        cuts[0]
            .same_value(
                &CurveParameter2::from(BezierParameter2::Exact(r!(1 / 3).sqrt().unwrap())),
                &policy
            )
            .unwrap(),
        Classification::Decided(true)
    );
}

/// The analytic inward offset of a radius-two quarter has the same
/// half-angle chart as the rational unit quarter.
#[test]
fn analytic_visit_replays_branch_policy() {
    let (map, contact) = qualified_contact();
    let policy = CurveContext::APPROXIMATE_512;
    let (_, target, _) = general_analytic_circle_overlap(&policy);
    let cuts = qualified_replay(|| {
        map.parallel_parameters_for_contact(
            &contact,
            true,
            &target,
            &CurveParameterRange2::unit(),
            false,
            &policy,
        )
    });
    assert_eq!(cuts.len(), 1);
    assert_eq!(
        cuts[0]
            .cmp_by_refinement_with_policy(
                &BezierParameter2::Exact(r!(1 / 3).sqrt().unwrap()),
                &policy
            )
            .unwrap(),
        Classification::Decided(std::cmp::Ordering::Equal)
    );
}

/// Refusing even an exact sign must leave the original proof reusable.
#[test]
fn tangent_refusal_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (map, contact) = upper_contact(&policy);
        let query = || map.tangent_dot_sign(&contact, &policy);
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(decided_ok(query()), RealSign::Positive);
    }
}

/// A generated half uses the selected pair contact as its center.
/// Changing its frame by a similarity must keep the inherited receipt.
#[test]
fn generated_half_replays_branch_policy() {
    let policy = CurveContext::APPROXIMATE_512;
    let circle = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        independent_pair_radial_unit_circle(&policy)
    })
    .into_unverified();
    let reflect = Similarity2::try_from_real_affine(
        Real::zero(),
        Real::from(2),
        Real::from(2),
        Real::zero(),
        Real::one(),
        Real::from(-1),
    )
    .unwrap();
    let moved = circle.transform_similarity(&reflect).unwrap();
    for (half, transformed) in [(&circle, false), (&moved, true)] {
        assert_eq!(half.data.frame.evidence_policy(), Some(policy));
        let source = qualified_replay(|| half.selected_radial_frame_source(&policy));
        assert_eq!(source.similarity.is_some(), transformed);
        let frame = qualified_replay(|| half.represented_selected_radial_frame(&policy));
        let center = if transformed {
            [Real::one(), Real::from(-1)]
        } else {
            [Real::zero(), Real::zero()]
        };
        for (coordinate, expected) in frame.center.iter().zip(center) {
            assert_eq!(
                represented_order_to_real(coordinate, &expected, &CurveContext::STRICT),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// An exact contact found with terminal permission must keep its strict
/// proof. Refuse an exhausted cache read and retry both center choices.
#[test]
fn warm_frame_refusal_and_retry() {
    let policy = CurveContext::APPROXIMATE_512;
    let (map, contact) = upper_contact(&policy);
    assert_eq!(map.data.policy, CurveContext::STRICT);
    for first in [true, false] {
        let query = || map.recursive_represented_contact_frame(&contact, first, &policy);
        assert!(decided_ok(query()).is_some());
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            policy.strict_predicate_pass(query)
        });
        assert_eq!(result.certainty(), CurveCertainty::Certified);
        assert!(decided_ok(result.into_unverified()).is_some());
    }
}
