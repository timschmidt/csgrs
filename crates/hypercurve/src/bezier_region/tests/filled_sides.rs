//! Check side decisions at the region cache and at construction. Use
//! exact traversals and check both cold refusal and a subsequent read.

use super::*;
use crate::storage::{interrupt_workspace, with_refused_workspace};

/// A cold area query must publish all sides together. The role-aware
/// path also needs space for the areas and the derived Boolean values.
#[test]
fn filled_side_cache_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for clockwise in [false, true] {
            for with_roles in [false, true] {
                let mut region = single_quadratic_loop_region(clockwise);
                if with_roles {
                    region = region.with_certified_all_material_loop_roles(1).unwrap();
                }
                let query = || {
                    crate::evaluate_under(policy.predicate_policy(), || {
                        region.filled_side_is_left()
                    })
                    .certified()
                    .unwrap()
                };
                let slots = if with_roles { 3 } else { 1 };
                for skip in 0..slots {
                    assert_eq!(
                        with_refused_workspace(1, skip, query),
                        Err(ExactCurveError::blocked_unattributed(
                            CurveOperation2::Classification,
                            UncertaintyReason::StorageUnavailable,
                        )),
                    );
                    assert!(region.data.filled_side_is_left.is_empty());
                }
                let token = crate::CancellationToken::new();
                let attempt = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        assert_eq!(
                            interrupt_workspace(1, slots - 1, Some(token.clone()), || {
                                region.filled_side_is_left()
                            }),
                            Err(ExactCurveError::blocked_unattributed(
                                CurveOperation2::Classification,
                                UncertaintyReason::BudgetExhausted,
                            )),
                        );
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                assert!(region.data.filled_side_is_left.is_empty());
                let sides = query().unwrap();
                assert_eq!(sides, &[!clockwise]);
                assert!(std::ptr::eq(
                    sides,
                    region.clone().filled_side_is_left().unwrap()
                ));
                assert!(region.data.native_boundary_bounds.is_empty());
            }
        }
    }
}

/// An unavailable sign does not prove degenerate topology. A proved
/// zero and a mismatched list of loop roles are invalid evidence.
#[test]
fn role_orientation_blockers() {
    let roles = [CurveRegionLoopRole::Material];
    let decide =
        |areas: &[Real]| filled_sides_from_roles_and_areas(&roles, areas, &CurveContext::STRICT);
    for invalid in [&[][..], &[Real::zero()]] {
        assert!(matches!(decide(invalid), Err(CurveError::Topology(_))));
    }
    let unresolved = decide(&[terminally_unresolved_zero()]);
    assert!(matches!(
        unresolved,
        Ok(Classification::Uncertain(UncertaintyReason::RealSign))
    ));
    crate::test_support::after_denial(|| {
        assert!(matches!(
            decide(&[Real::one()]),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        use CurveRegionLoopRole::{Hole, Material};
        let evidence = filled_sides_from_roles_and_areas(
            &[Material, Hole, Material, Hole],
            &[r!(4), r!(1), r!(-4), r!(-1)],
            &policy,
        )
        .unwrap();
        assert!(matches!(evidence, Classification::Decided(ref sides)
            if sides.as_ref() == [true,false,false,true]));
    }
}

/// The last allocation before marking a pair of analytic loops as
/// filled-left must fail explicitly. A fresh attempt keeps provenance.
#[test]
fn normalized_side_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let construct = || {
            CurveRegion2::new(vec![
                analytic_loop(4, 0, 0, &policy),
                analytic_loop(2, 10, 4, &policy),
            ])
            .unwrap()
        };
        let raw = construct();
        assert_eq!(
            with_refused_workspace(2, 0, || raw.with_regularized_filled_left_topology(&policy))
                .unwrap_err(),
            CurveError::StorageUnavailable
        );
        let region = construct()
            .with_regularized_filled_left_topology(&policy)
            .unwrap();
        assert_eq!(region.filled_side_is_left().unwrap(), &[true, true]);
        assert!(
            region
                .boundary_loops()
                .iter()
                .all(CurveRegionBoundaryLoop2::has_arrangement_sources)
        );
        let owned = region
            .clone()
            .with_certified_all_material_loop_roles(2)
            .unwrap();
        assert!(std::ptr::eq(
            region.filled_side_is_left().unwrap(),
            owned.filled_side_is_left().unwrap(),
        ));
        assert_shared_roles(&region, owned);
    }
}

/// Attaching a side certificate must respect storage refusal. A
/// conflicting second certificate cannot silently replace the first.
#[test]
fn side_evidence_publication() {
    let region = single_quadratic_loop_region(false);
    let publish = || {
        region
            .clone()
            .with_certified_filled_side_is_left(vec![true])
    };
    assert_eq!(
        with_refused_workspace(1, 0, publish).unwrap_err(),
        CurveError::StorageUnavailable
    );
    assert!(region.data.filled_side_is_left.is_empty());
    let token = crate::CancellationToken::new();
    let attempt = crate::evaluate_with_cancellable_budget(
        crate::PredicatePolicy::STRICT,
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            assert_eq!(
                interrupt_workspace(1, 0, Some(token.clone()), publish).unwrap_err(),
                CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                }
            );
        },
    );
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    assert!(region.data.filled_side_is_left.is_empty());
    let published = publish().unwrap();
    assert_eq!(published.filled_side_is_left().unwrap(), &[true]);
    assert!(matches!(
        region
            .clone()
            .with_certified_filled_side_is_left(vec![false]),
        Err(CurveError::Topology(_))
    ));
    assert_eq!(region.filled_side_is_left().unwrap(), &[true]);
}

/// The apex is strictly above the base by 2^-16384. Its height also
/// contains an exact angle-addition zero outside the sign proof's
/// normal form. A terminal zero cannot prove invalid topology.
#[test]
fn role_orientation_near_zero() {
    let mut height = q(1, 2);
    for _ in 0..14 {
        height = &height * &height;
    }
    let exact = filled_sides_from_roles_and_areas(
        &[CurveRegionLoopRole::Material],
        std::slice::from_ref(&height),
        &CurveContext::STRICT,
    )
    .unwrap();
    assert!(matches!(exact, Classification::Decided(sides) if sides.as_ref() == [true]));
    let height = height + terminally_unresolved_zero();
    let apex = Point2::new(r!(1), height);
    let mid = |n| Point2::new(q(n, 2), apex.y() * &q(1, 2));
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![
            quadratic_fragment(p(0, 0), p(1, 0), p(2, 0)),
            quadratic_fragment(p(2, 0), mid(3), apex.clone()),
            quadratic_fragment(apex.clone(), mid(1), p(0, 0)),
        ],
        &CurveContext::STRICT,
    )
    .unwrap();
    let region = CurveRegion2::new(vec![boundary])
        .unwrap()
        .with_certified_all_material_loop_roles(1)
        .unwrap();
    let query = || region.filled_side_is_left();
    let blocked = Err(ExactCurveError::blocked_unattributed(
        CurveOperation2::Classification,
        UncertaintyReason::RealSign,
    ));
    assert_eq!(query(), blocked);
    let attempt = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(attempt.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        attempt.into_unverified(),
        Err(ExactCurveError::blocked_unattributed(
            CurveOperation2::Classification,
            UncertaintyReason::Boundary,
        ))
    );
    assert_eq!(query(), blocked);
    assert!(region.data.filled_side_is_left.is_empty());
}

/// Strict and provisional callers read one initially cold clockwise
/// square. Each must obtain the same certified right-side slice.
/// Threaded hosts exercise simultaneous first publication.
#[test]
fn filled_side_shared_readers() {
    let region = single_quadratic_loop_region(true)
        .with_certified_all_material_loop_roles(1)
        .unwrap();
    assert!(region.data.filled_side_is_left.is_empty());
    let reads = crate::test_support::shared_reads(4, |index| {
        let policy = if index % 2 == 0 {
            CurveContext::STRICT
        } else {
            CurveContext::APPROXIMATE_512
        };
        let result = region.filled_side_is_left_with_policy(&policy).unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let Classification::Decided(sides) = result.value else {
            panic!("the square has a certified orientation")
        };
        assert_eq!(sides, &[false]);
        sides
    });
    assert_eq!(reads.len(), 4);
    let retained = region.filled_side_is_left().unwrap();
    assert!(reads.iter().all(|&sides| std::ptr::eq(sides, retained)));
}
