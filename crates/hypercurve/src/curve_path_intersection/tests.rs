//! Check bounds filtering, report ownership and source splits under refusal and retry.

use super::*;
use crate::storage::with_refused_workspace;
use crate::test_support::{after_denial, certified, point, terminally_unresolved_zero};
use crate::{CurveFamily2, LineSeg2, Point2};

/// Two consecutive horizontal segments at height three.
fn upper_path() -> CurvePath2 {
    CurvePath2::try_new(vec![
        LineSeg2::try_new(point(-1, 3), point(1, 3))
            .unwrap()
            .try_into()
            .unwrap(),
        LineSeg2::try_new(point(1, 3), point(2, 3))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap()
}

/// Cross the first upper segment at its midpoint, missing the second.
fn vertical_cutter() -> CurvePath2 {
    CurvePath2::try_new(vec![
        LineSeg2::try_new(point(0, 2), point(0, 4))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap()
}

/// The x ordering of the lower segment's endpoints is unresolved.
/// Keep both candidates. Their line parameters exclude a shared point.
#[test]
fn path_bounds_geometric_decline() {
    let edge = Curve2::try_from(
        LineSeg2::try_new(
            point(0, 0),
            Point2::new(terminally_unresolved_zero(), r!(1)),
        )
        .unwrap(),
    )
    .unwrap();
    assert_eq!(
        edge.bounds().unwrap_err(),
        ExactCurveError::blocked(
            CurveOperation2::NativeTopology,
            CurveFamily2::Line,
            UncertaintyReason::Ordering
        )
    );
    let lower = CurvePath2::try_new(vec![edge]).unwrap();
    let upper = upper_path();
    for (a, b) in [(&lower, &upper), (&upper, &lower)] {
        let result = certified(
            a.intersect_path_with_policy(b, &CurveContext::STRICT)
                .unwrap(),
        );
        assert_eq!(result.candidate_curve_pair_count(), 2);
        assert!(result.is_disjoint());
    }
}

/// The second path ends two units below the first. Its single
/// edge distinguishes its reservations from the first path's two.
fn separated_paths() -> (CurvePath2, CurvePath2) {
    let upper = upper_path();
    let lower = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(0, 0), point(0, 1))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    (upper, lower)
}

/// Disjoint boxes eliminate every candidate. A refusal after filtering
/// or cancellation must still stop publication. Retry the same context.
#[test]
fn filtered_path_work_retry() {
    let (upper, lower) = separated_paths();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurvePathIntersectionContext::try_new(&upper, &lower, &policy).unwrap();
        assert!(context.pairs.is_empty());
        let denied = || {
            for error in [
                context.build_evidence().unwrap_err(),
                context.build_topology().unwrap_err(),
            ] {
                assert_eq!(
                    error,
                    ExactCurveError::blocked_unattributed(
                        CurveOperation2::Intersection,
                        UncertaintyReason::BudgetExhausted
                    )
                );
            }
        };
        after_denial(denied);
        let token = crate::CancellationToken::new();
        let outcome = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                denied();
            },
        );
        assert_eq!(
            outcome.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        // Each upper line needs both a piece vector and its immutable
        // slice. The lower path then reserves buckets and a split list,
        // followed by the same two allocations for the lower line.
        for skip in [0, 1, 2, 3, 6, 7] {
            assert_eq!(
                with_refused_workspace(1, skip, || context.build_topology()).unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Arrangement,
                    CurveFamily2::Line,
                    UncertaintyReason::StorageUnavailable
                )
            );
        }
        for skip in [4, 5] {
            assert_eq!(
                with_refused_workspace(1, skip, || context.build_topology()).unwrap_err(),
                ExactCurveError::blocked_unattributed(
                    CurveOperation2::Arrangement,
                    UncertaintyReason::StorageUnavailable
                )
            );
        }
        let topology = context.build_topology().unwrap();
        assert!(topology.result().is_disjoint());
        assert_eq!(topology.result().candidate_curve_pair_count(), 0);
        for (pieces, path) in [(topology.first(), &upper), (topology.second(), &lower)] {
            assert_eq!(pieces.len(), path.curves().len());
            for (i, piece) in pieces.iter().enumerate() {
                assert_eq!(piece.curve_index(), i);
                assert_eq!(piece.curves(), &path.curves()[i..=i]);
            }
        }
    }
}

/// Signal cancellation when the second split list is reserved. There
/// are no cuts or further pair predicates to observe it. Check both
/// the inner operation and the enclosing budget before retrying.
#[test]
fn path_topology_cancellation_at_publication() {
    let (upper, lower) = separated_paths();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let token = crate::CancellationToken::new();
        let split = || upper.intersection_topology(&lower);
        let attempt = crate::evaluate_with_cancellable_budget(
            policy,
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = storage::interrupt_workspace_for::<CurvePathSplit2, _>(
                    1,
                    0,
                    Some(token.clone()),
                    split,
                );
                assert_eq!(
                    result.unwrap_err(),
                    ExactCurveError::blocked_unattributed(
                        CurveOperation2::Arrangement,
                        UncertaintyReason::BudgetExhausted
                    )
                );
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let retry = crate::evaluate_under(policy, split)
            .certified()
            .unwrap()
            .unwrap();
        assert!(retry.result().is_disjoint());
        assert_eq!((retry.first().len(), retry.second().len()), (2, 1));
    }
}

/// Refuse the grouping table, a first cut and the ordered split list.
/// No partial output escapes. A retry splits only the first edge.
#[test]
fn path_cut_storage_retry() {
    let path = upper_path();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let split = || {
            split_path(
                &path,
                std::iter::once((0, 0, CurveParameter2::from(r!(1 / 2)))),
                &policy,
            )
        };
        for (slots, skip) in [(2, 0), (1, 0), (2, 1)] {
            assert_eq!(
                with_refused_workspace(slots, skip, split).unwrap_err(),
                ExactCurveError::blocked_unattributed(
                    CurveOperation2::Arrangement,
                    UncertaintyReason::StorageUnavailable
                )
            );
        }
        let parts = split().unwrap();
        assert_eq!(parts.len(), 2);
        let [left, right] = parts[0].curves() else {
            panic!("two halves")
        };
        assert_eq!(left.end().coordinates(), Some(&point(0, 3)));
        assert_eq!(right.start().coordinates(), Some(&point(0, 3)));
        assert_eq!(parts[1].curves(), &path.curves()[1..]);
    }
}

/// Refuse the requested owner, then cancel at the same allocation.
/// Only a retry outside both scopes may publish the completed query.
fn retry_owner<T: ?Sized, R: std::fmt::Debug>(
    skip: usize,
    policy: crate::PredicatePolicy,
    operation: CurveOperation2,
    family: Option<CurveFamily2>,
    query: impl Fn() -> ExactCurveResult<R>,
) -> R {
    use crate::storage::interrupt_owner;
    let failure = |reason| match family {
        Some(family) => ExactCurveError::blocked(operation, family, reason),
        None => ExactCurveError::blocked_unattributed(operation, reason),
    };
    let result = crate::evaluate_under(policy, || interrupt_owner::<T, _>(skip, None, &query));
    assert_eq!(
        result.certified().unwrap().unwrap_err(),
        failure(UncertaintyReason::StorageUnavailable)
    );
    let token = crate::CancellationToken::new();
    let attempt = crate::evaluate_with_cancellable_budget(
        policy,
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            let result = interrupt_owner::<T, _>(skip, Some(token.clone()), &query);
            assert_eq!(
                result.unwrap_err(),
                failure(UncertaintyReason::BudgetExhausted)
            );
        },
    );
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    crate::evaluate_under(policy, query)
        .certified()
        .unwrap()
        .unwrap()
}

/// Bounds rule out both pairs. Even the report with no candidates
/// and the topology with no cuts need fallible publication.
#[test]
fn empty_report_owner() {
    let (a, b) = separated_paths();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let report = retry_owner::<CurvePathIntersectionResultData, _>(
            0,
            policy,
            CurveOperation2::Intersection,
            None,
            || a.intersect_path(&b),
        );
        assert_eq!(report.authored_curve_pair_count(), 2);
        assert_eq!(report.candidate_curve_pair_count(), 0);
        assert!(report.is_disjoint());
        let topology = retry_owner::<CurvePathIntersectionTopologyData, _>(
            0,
            policy,
            CurveOperation2::Arrangement,
            None,
            || a.intersection_topology(&b),
        );
        assert!(topology.result().is_disjoint());
        assert_eq!((topology.first().len(), topology.second().len()), (2, 1));
        let copy = topology.clone();
        assert!(std::ptr::eq(topology.first(), copy.first()));
        assert!(std::ptr::eq(topology.second(), copy.second()));
    }
}

/// The vertical cutter bisects the first upper line. Reject a
/// failure at each of the three independently cloneable splits.
#[test]
fn split_piece_owners() {
    let a = upper_path();
    let b = vertical_cutter();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        for skip in 0..3 {
            let topology = retry_owner::<[Curve2], _>(
                skip,
                policy,
                CurveOperation2::Arrangement,
                Some(CurveFamily2::Line),
                || a.intersection_topology(&b),
            );
            let [hit] = topology.result().contacts() else {
                panic!("one crossing")
            };
            assert_eq!((hit.first_curve_index(), hit.second_curve_index()), (0, 0));
            assert_eq!(topology.first()[1].curves(), &a.curves()[1..]);
            for row in [&topology.first()[0], &topology.second()[0]] {
                let [left, right] = row.curves() else {
                    panic!("two halves")
                };
                assert_eq!(left.end().coordinates(), Some(&point(0, 3)));
                assert_eq!(right.start().coordinates(), Some(&point(0, 3)));
                assert!(std::ptr::eq(row.curves(), row.clone().curves()));
            }
        }
    }
}

/// The constant quadratic at (0,3) contributes a full parameter
/// interval. Its image selects only the midpoint of the first edge.
#[test]
fn component_report_retry() {
    let a = upper_path();
    let constant = crate::QuadraticBezier2::new(point(0, 3), point(0, 3), point(0, 3));
    let b = CurvePath2::try_new(vec![constant.try_into().unwrap()]).unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let query = || a.intersection_topology(&b);
        let check = |topology: &CurvePathIntersectionTopology2| {
            let report = topology.result();
            assert!(report.is_complete() && !report.is_disjoint());
            assert!(report.contacts().is_empty() && report.overlaps().is_empty());
            let [part] = report.parameter_components() else {
                panic!("one point image")
            };
            assert_eq!(
                (part.first_curve_index(), part.second_curve_index()),
                (0, 0)
            );
            assert!(
                matches!(part.component().first_parameters(),crate::CurveParameterSet2::Single(t) if t.scalar()==Some(&r!(1/2)))
            );
            assert!(
                matches!(part.component().second_parameters(),crate::CurveParameterSet2::Range(range) if range.start().scalar()==Some(&r!(0)) && range.end().scalar()==Some(&r!(1)))
            );
            assert_eq!(topology.first()[0].curves().len(), 2);
            assert_eq!(topology.second()[0].curves().len(), 1);
            assert!(std::ptr::eq(
                report.parameter_components(),
                report.clone().parameter_components()
            ));
        };
        check(
            &crate::evaluate_under(policy, query)
                .certified()
                .unwrap()
                .unwrap(),
        );
        let denied = crate::evaluate_under(policy, || {
            crate::storage::refuse_workspace_for::<CurvePathIntersectionParameterComponent2, _>(
                1, query,
            )
        });
        assert_eq!(
            denied.certified().unwrap().unwrap_err(),
            path_storage_error()
        );
        check(
            &retry_owner::<[CurvePathIntersectionParameterComponent2], _>(
                0,
                policy,
                CurveOperation2::Intersection,
                None,
                query,
            ),
        );
        check(&retry_owner::<CurvePathIntersectionResultData, _>(
            0,
            policy,
            CurveOperation2::Intersection,
            None,
            query,
        ));
    }
}

/// Neither the point polynomial's root evidence nor endpoint
/// replay can be discarded in favor of a later successful fallback.
#[test]
fn constant_component_refusals() {
    let a = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(-1, 3), point(1, 3))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let b = CurvePath2::try_new(vec![
        crate::QuadraticBezier2::new(point(0, 3), point(0, 3), point(0, 3))
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let query = || a.intersection_topology(&b);
        let run = || crate::evaluate_under(policy, query).certified().unwrap();
        assert_eq!(run().unwrap().result().parameter_components().len(), 1);
        for skip in 0..6 {
            let blocked =
                storage::interrupt_owner::<hypersolve::UnivariateSturmSequence, _>(skip, None, run);
            crate::test_support::assert_storage_blocker(blocked, CurveOperation2::Intersection);
        }
        let blocked = storage::refuse_workspace_for::<
            (crate::BezierParameter2, crate::BezierParameter2),
            _,
        >(4, run);
        crate::test_support::assert_storage_blocker(blocked, CurveOperation2::Intersection);
        let retry = run().unwrap();
        assert_eq!(retry.result().parameter_components().len(), 1);
        assert_eq!(retry.first()[0].curves().len(), 2);
        assert_eq!(retry.second()[0].curves().len(), 1);
    }
}

/// No partially shared contact or overlap row may escape through
/// either entry point. The first edge crosses the vertical cutter
/// once, and the path intersects itself along both authored edges.
#[test]
fn shared_evidence_rows() {
    let a = upper_path();
    let b = vertical_cutter();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let t = retry_owner::<[CurvePathIntersectionContact2], _>(
            0,
            policy,
            CurveOperation2::Intersection,
            None,
            || a.intersection_topology(&b),
        );
        assert_eq!(t.result().contacts().len(), 1);
        let r = retry_owner::<[CurvePathIntersectionOverlap2], _>(
            0,
            policy,
            CurveOperation2::Intersection,
            None,
            || a.intersect_path(&a),
        );
        assert_eq!(r.overlaps().len(), 2);
        for (i, part) in r.overlaps().iter().enumerate() {
            assert_eq!(
                (part.first_curve_index(), part.second_curve_index()),
                (i, i)
            );
        }
    }
}

/// The homogeneous triple (2t−1,2t−1,2t−1) has an excluded
/// parameter. Refusal cannot turn this incomplete report into
/// disjointness, and retry must still block topology at the pole.
#[test]
fn incomplete_report_storage() {
    let a = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(0, 1), point(2, 1))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let pole = crate::RationalBezier2::from_homogeneous_controls(
        [-1, 0, 1]
            .into_iter()
            .map(|w| crate::HomogeneousControl2::new(w.into(), w.into(), w.into()))
            .collect(),
    )
    .unwrap();
    let b = CurvePath2::try_new(vec![pole.try_into().unwrap()]).unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let report = retry_owner::<[CurvePathIntersectionBlocker2], _>(
            0,
            policy,
            CurveOperation2::Intersection,
            None,
            || a.intersect_path(&b),
        );
        assert!(!report.is_complete() && !report.is_disjoint());
        let [blocked] = report.blockers() else {
            panic!("one blocked pair")
        };
        assert_eq!(
            (blocked.first_curve_index(), blocked.second_curve_index()),
            (0, 0)
        );
        assert_eq!(
            blocked.blocker().kind().uncertainty_reason(),
            UncertaintyReason::Boundary
        );
        let outcome = crate::evaluate_under(policy, || a.intersection_topology(&b));
        assert_eq!(
            outcome.certified().unwrap().unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Arrangement,
                CurveFamily2::Line,
                UncertaintyReason::Boundary
            )
        );
    }
}

/// On warm boxes the two ordered comparisons remove both pairs.
/// The remaining report and cut storage must not add predicates.
#[cfg(feature = "dispatch-trace")]
#[test]
fn filtered_path_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let (a, b) = separated_paths();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let query = || {
            crate::evaluate_under(policy, || a.intersection_topology(&b))
                .certified()
                .unwrap()
                .unwrap()
        };
        assert!(query().result().is_disjoint());
        trace::reset();
        assert!(trace::with_recording(query).result().is_disjoint());
        let events = trace::take_trace();
        assert_eq!(
            events.path_count(
                "hyperlimit",
                "ordered_aabb2s_intersect_coordinates",
                "exact-rational"
            ),
            2
        );
        assert_eq!(events.correlation_summary().dispatch_events, 2);
        assert_eq!(events.correlation_summary().approximation_events, 0);
    }
}

/// The horizontal displacement 3 − 1 is used once for solving the
/// crossing and again to certify its orientation. Both can borrow two.
/// Reversing the cutter reverses the determinant but keeps both midpoints.
#[cfg(feature = "dispatch-trace")]
#[test]
fn crossing_reuses_published_displacement() {
    use hyperreal::{Real, RealSign, dispatch_trace as trace};
    let path = |a, b| {
        CurvePath2::try_new(vec![LineSeg2::try_new(a, b).unwrap().try_into().unwrap()]).unwrap()
    };
    let horizontal = path(point(1, 1), point(3, 1));
    let half = (Real::one() / Real::from(2)).unwrap();
    for (y0, y1, sign) in [(0, 2, RealSign::Positive), (2, 0, RealSign::Negative)] {
        let vertical = path(point(2, y0), point(2, y1));
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let query = || {
                crate::evaluate_under(policy, || horizontal.intersection_topology(&vertical))
                    .certified()
                    .unwrap()
                    .unwrap()
            };
            drop(query());
            trace::reset();
            let topology = trace::with_recording(query);
            let events = trace::take_trace();
            let [hit] = topology.result().contacts() else {
                panic!("expected one crossing");
            };
            let contact = hit.contact();
            assert!(topology.result().is_complete());
            assert!(contact.is_certified_transverse());
            assert_eq!(contact.tangent_cross_sign(), Some(sign));
            assert_eq!(contact.point().coordinates(), Some(&point(2, 1)));
            for location in [contact.first(), contact.second()] {
                assert_eq!(location.parameter().unwrap().scalar(), Some(&half));
            }
            assert_eq!(
                events.path_count("rational", "unit-shift", "published-integer"),
                2
            );
        }
    }
}
