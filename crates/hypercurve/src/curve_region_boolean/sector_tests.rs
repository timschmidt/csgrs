//! Check winding selection for tangent lobes and simple line loops,
//! including insufficient storage and interruption before publication.

use super::*;
use crate::test_support::{certified, point as p};

/// The upper and lower parabolas have the same outgoing tangent, opposite
/// signed curvature and opposite loop orientations. A refused order proof
/// must stop winding selection even when other side probes could succeed.
#[test]
fn tangent_lobes_need_curvature_before_winding() {
    let paths = [2, -2].map(|y| {
        crate::CurvePath2::try_new(vec![
            crate::QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, y))
                .try_into()
                .unwrap(),
            crate::LineSeg2::try_new(p(2, y), p(0, y))
                .unwrap()
                .try_into()
                .unwrap(),
            crate::LineSeg2::try_new(p(0, y), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap()
    });
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let raw = CurveRegion2::try_from_boundary_paths_raw(&paths, &policy).unwrap();
        let context = CurveRegionBooleanContext::try_new_unary(&raw, &policy).unwrap();
        let topology = context.build_split_topology().unwrap();
        let select = || context.regularized_fragment_actions(&topology, None);
        // Each quadratic needs controls, weights, homogeneous controls
        // and three power rows to evaluate its two derivatives.
        let reason = UncertaintyReason::StorageUnavailable;
        // Each ray then needs a two-slot derivative result.
        for (len, skip) in (0..12).map(|n| (3, n)).chain([(2, 0), (2, 1)]) {
            assert_eq!(
                crate::storage::with_refused_workspace(len, skip, select).unwrap_err(),
                ExactCurveError::blocked_pair(
                    CurveOperation2::Boolean,
                    CurveFamily2::QuadraticBezier,
                    CurveFamily2::QuadraticBezier,
                    reason
                ),
                "length {len}, row {skip}"
            );
        }
        // The outgoing ray and winding tables belong to the whole vertex.
        for skip in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(4, skip, select).unwrap_err(),
                ExactCurveError::blocked_unattributed(CurveOperation2::Boolean, reason)
            );
        }
        let selection = select().unwrap();
        use RegionFragmentAction::{Keep, KeepReversed};
        assert_eq!(
            selection.actions,
            [
                [Keep],
                [Keep],
                [Keep],
                [KeepReversed],
                [KeepReversed],
                [KeepReversed]
            ]
        );
        let region = certified(
            CurveRegion2::try_from_boundary_paths_with_policy(&paths, FillRule::NonZero, &policy)
                .unwrap(),
        );
        assert_eq!(region.boundary_loops().len(), 2);
        use RegionPointLocation::{Boundary, Inside, Outside};
        for (x, y, expected) in [
            (0, 0, Boundary),
            (1, 1, Inside),
            (1, -1, Inside),
            (1, 0, Outside),
        ] {
            let outcome = region
                .classify_point_with_policy(&p(x, y).into(), &policy)
                .unwrap();
            assert_eq!(certified(outcome), Classification::Decided(expected));
        }
        // The curves are y = ±x²/2. At x = 1 each ordinate lies
        // strictly between the common tangent and its horizontal cap.
        for sign in [-1, 1] {
            let point = crate::Point2::new(Real::one(), crate::test_support::ratio(sign, 2));
            let outcome = region
                .classify_point_with_policy(&point.into(), &policy)
                .unwrap();
            assert_eq!(certified(outcome), Classification::Decided(Boundary));
        }
        // A straight ray merges its sides with an identical ray, never
        // creating a successor sector between the two traversals.
        let offsets = [0, 1, 2, 3, 4, 5];
        let sectors = |incident: &[(usize, usize, bool)]| {
            regularized_incident_ray_sectors(incident, &topology, &offsets, &context)
        };
        let merged = || sectors(&[(1, 0, true), (1, 0, true)]);
        for skip in 0..3 {
            assert_eq!(
                crate::storage::with_refused_workspace(2, skip, merged).err(),
                Some(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Boolean,
                    reason
                ))
            );
        }
        let links = merged().unwrap().unwrap();
        assert!(!links.distinct);
        assert_eq!(links.winding_links, [(3, 2), (2, 2), (3, 3)]);
        let two = || sectors(&[(0, 0, true), (2, 0, false)]);
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, two).err(),
            Some(ExactCurveError::blocked_unattributed(
                CurveOperation2::Boolean,
                reason
            ))
        );
        let links = two().unwrap().unwrap();
        assert!(links.distinct);
        assert_eq!(links.winding_links, [(1, 5), (4, 0)]);
        crate::test_support::after_denial(|| {
            assert_eq!(
                two().err(),
                Some(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Boolean,
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
    }
}

/// A certified simple loop still needs action and successor storage, and
/// selecting by winding also needs two independent side slots per edge.
#[test]
fn square_selection_storage_and_retry() {
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let topology = context.build_split_topology().unwrap();
        for side in [None, Some(true)] {
            let select = || context.regularized_fragment_actions(&topology, side);
            let blocked =
                |reason| ExactCurveError::blocked_unattributed(CurveOperation2::Boolean, reason);
            // Simple selection reserves the action table, four rows
            // and successors. General selection also builds incidence,
            // offsets, sources, overlap data and the direct action copy.
            let requests: &[(usize, usize)] = if side.is_some() {
                &[(4, 2), (1, 4)]
            } else {
                // Each graph needs adjacency, windings and validity.
                &[(4, 11), (8, 6)]
            };
            for &(len, count) in requests {
                for skip in 0..count {
                    assert_eq!(
                        crate::storage::with_refused_workspace(len, skip, select).unwrap_err(),
                        blocked(UncertaintyReason::StorageUnavailable),
                        "side {side:?}, length {len}, row {skip}"
                    );
                }
            }
            crate::test_support::after_denial(|| {
                assert_eq!(
                    select().unwrap_err(),
                    blocked(UncertaintyReason::BudgetExhausted)
                );
            });
            if side.is_some() {
                // Interrupt the final reservation, after all action rows exist.
                let token = crate::CancellationToken::new();
                let attempt = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result =
                            crate::storage::interrupt_workspace(4, 1, Some(token.clone()), select);
                        assert_eq!(
                            result.unwrap_err(),
                            blocked(UncertaintyReason::BudgetExhausted)
                        );
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
            }
            let result = select().unwrap();
            assert_eq!(result.actions, [[RegionFragmentAction::Keep]; 4]);
            assert_eq!(result.successor_edge_ids, [NO_REGULARIZED_EDGE; 4]);
        }
    }
}

/// Test address limits with synthetic counts, without creating an
/// oversized allocation. The last representable pair has distinct sides.
#[test]
fn regularization_index_limits() {
    use super::regularization::regularization_counts;
    let half = usize::MAX / 2;
    let refused = ExactCurveError::blocked_unattributed(
        CurveOperation2::Boolean,
        UncertaintyReason::StorageUnavailable,
    );
    assert_eq!(regularization_counts([].into_iter()), Ok((0, 0)));
    assert_eq!(
        regularization_counts([half - 1, 0, 1].into_iter()),
        Ok((half, usize::MAX - 1))
    );
    for lengths in [[half, 1], [usize::MAX, 1]] {
        assert_eq!(
            regularization_counts(lengths.into_iter()).unwrap_err(),
            refused
        );
    }
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    let policy = CurveContext::STRICT;
    let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
    let mut topology = context.build_split_topology().unwrap();
    topology.split_fragments[0][0].start_topology_vertex = Some(usize::MAX);
    assert_eq!(
        context
            .regularized_fragment_actions(&topology, None)
            .unwrap_err(),
        refused
    );
}

/// The four open sides need one geometric seed in the general graph.
/// The certified simple-loop shortcut needs no predicate dispatch.
#[cfg(feature = "dispatch-trace")]
#[test]
fn square_selection_trace() {
    use hyperreal::dispatch_trace as trace;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let topology = context.build_split_topology().unwrap();
        for side in [Some(true), None] {
            trace::reset();
            let selection =
                trace::with_recording(|| context.regularized_fragment_actions(&topology, side))
                    .unwrap();
            let counts = trace::take_trace();
            if side.is_some() {
                assert!(counts.dispatch.is_empty());
            }
            assert_eq!(selection.actions, [[RegionFragmentAction::Keep]; 4]);
            assert_eq!(
                counts.path_count(
                    "hypercurve",
                    "regularization-fragment-side",
                    "single-boundary-winding-jump"
                ),
                u64::from(side.is_none())
            );
        }
    }
}

/// The clockwise square has material on the right. Compare the certified
/// shortcut and the winding walk before regularization reverses all edges.
#[test]
fn clockwise_square_keeps_material_on_the_left_after_selection() {
    let square = super::certified_successor_tests::square_region(0, 0, 2, 2);
    let path = square.boundary_paths().unwrap()[0].reversed().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let raw = CurveRegion2::try_from_boundary_paths_raw(std::slice::from_ref(&path), &policy)
            .unwrap();
        let context = CurveRegionBooleanContext::try_new_unary(&raw, &policy).unwrap();
        let topology = context.build_split_topology().unwrap();
        let side = context
            .certified_simple_single_loop_filled_side(&topology)
            .unwrap();
        assert_eq!(side, Some(false));
        for proof in [side, None] {
            let selected = context
                .regularized_fragment_actions(&topology, proof)
                .unwrap();
            assert_eq!(selected.actions, [[RegionFragmentAction::KeepReversed]; 4]);
            assert_eq!(selected.successor_edge_ids, [NO_REGULARIZED_EDGE; 4]);
        }
        let normalized = certified(
            CurveRegion2::try_from_boundary_paths_with_policy(
                std::slice::from_ref(&path),
                FillRule::NonZero,
                &policy,
            )
            .unwrap(),
        );
        assert_eq!(normalized.filled_side_is_left().unwrap(), [true]);
        assert!(
            normalized
                .boolean_region(&square, BooleanOp::Xor)
                .unwrap()
                .is_empty()
        );
    }
}
