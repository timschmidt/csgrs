//! Refuse one step of Boolean pair discovery and inspect its ordered diagnostics.
//! Reuse prepared evidence to distinguish a retry from a second allocation attempt
//! in a lower kernel.

use super::*;

/// Each side of a quadratic lens overlaps its copy and meets the
/// opposite side at the two ends of the lens.
/// Warm the shared kernel before denying just the arrangement copy.
#[test]
fn common_pair_lists_refuse_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let path = crate::region_pipeline_tests::quadratic_lens_path(0, 4, 2);
        let lens = CurveRegion2::try_from_boundary_paths_raw(&[path], &policy).unwrap();
        let context = CurveRegionBooleanContext::try_new(&lens, &lens, &policy).unwrap();
        let mut counts = [0; 2];
        for pair in &context.data.pairs {
            let RegionCarrierPairContext::Common(kernel) = &pair.context else {
                continue;
            };
            let first = &context.data.carriers[pair.first_carrier_index];
            let second = &context.data.carriers[pair.second_carrier_index];
            if first.operand == second.operand {
                continue;
            }
            let result = kernel.result_view().unwrap();
            let discover = || context.pair_result(pair);
            let refused = context.blocked_pair(pair, UncertaintyReason::StorageUnavailable);
            if first.fragment_index == second.fragment_index {
                assert_eq!(result.overlaps().len(), 1);
                assert_eq!(
                    storage::with_refused_workspace(1, 0, discover).unwrap_err(),
                    refused
                );
                let replay = discover().unwrap();
                assert!(replay.blockers.is_empty() && replay.contacts.is_empty());
                assert_eq!(replay.overlaps, result.overlaps());
                counts[0] += 1;
            } else {
                assert_eq!(result.contacts().len(), 2);
                assert_eq!(
                    storage::with_refused_workspace(2, 0, discover).unwrap_err(),
                    refused
                );
                let replay = discover().unwrap();
                assert!(replay.blockers.is_empty() && replay.overlaps.is_empty());
                assert_eq!(replay.contacts.len(), 2);
                for (actual, expected) in replay.contacts.iter().zip(result.contacts()) {
                    assert_eq!(
                        *actual,
                        RegionPairContactEvidence::from_intersection(expected)
                    );
                }
                counts[1] += 1;
            }
        }
        assert_eq!(counts, [2, 2]);
    }
}

/// Two copies of the same disk overlap on corresponding semicircles.
/// Complementary halves share just the two seam endpoints. Neither a
/// denied tangency proof nor a lost list can stand for disjointness.
#[test]
fn circle_pair_lists_refuse_and_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let disk = unit_disk_on_normal(
            &QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0)),
            &policy,
        );
        let context = CurveRegionBooleanContext::try_new(&disk, &disk, &policy).unwrap();
        let mut counts = [0; 2];
        for pair in &context.data.pairs {
            let first = &context.data.carriers[pair.first_carrier_index];
            let second = &context.data.carriers[pair.second_carrier_index];
            if first.operand == second.operand {
                continue;
            }
            assert!(matches!(pair.context, RegionCarrierPairContext::CuspPair));
            let discover = || context.pair_result(pair);
            let denied = context.blocked_pair(pair, UncertaintyReason::StorageUnavailable);
            if first.fragment_index == second.fragment_index {
                assert_eq!(
                    storage::refuse_workspace_for::<CurveIntersectionOverlap2, _>(1, discover)
                        .unwrap_err(),
                    denied
                );
                let replay = discover().unwrap();
                assert!(replay.blockers.is_empty() && replay.contacts.is_empty());
                let [span] = replay.overlaps.as_slice() else {
                    panic!("expected one semicircle")
                };
                assert_eq!(span.orientation, crate::CurveOverlapOrientation2::Same);
                assert_eq!(span.first_range, first.range());
                assert_eq!(span.second_range, second.range());
                counts[0] += 1;
            } else {
                assert_eq!(
                    storage::refuse_workspace_for::<RegionPairContactEvidence, _>(2, discover)
                        .unwrap_err(),
                    denied
                );
                let replay = discover().unwrap();
                assert!(replay.blockers.is_empty() && replay.overlaps.is_empty());
                assert_eq!(replay.contacts.len(), 2);
                for (a, b) in [(&first.start, &second.end), (&first.end, &second.start)] {
                    assert!(replay.contacts.iter().any(|c| &c.first_parameter == a
                        && &c.second_parameter == b
                        && c.tangent_cross_sign == Some(RealSign::Zero)
                        && !c.certified_transverse));
                }
                counts[1] += 1;
            }
        }
        assert_eq!(counts, [2, 2]);
    }
}

/// Coincident centers give a geometric decline only if the work scope
/// still permits the comparison. Retry on the same retained circle.
#[test]
fn circle_tangent_proof_preserves_denial() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let disk = unit_disk_on_normal(
            &QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0)),
            &policy,
        );
        let context = CurveRegionBooleanContext::try_new(&disk, &disk, &policy).unwrap();
        let circle = context.data.carriers[0].geometry.circle();
        let query = || {
            circle
                .unique_shared_tangent_endpoint_contact(circle, &policy)
                .unwrap()
        };
        crate::test_support::after_denial(|| {
            assert!(matches!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ))
        });
        assert!(matches!(query(), Classification::Decided(None)));
    }
}

/// Promoting the upper arc of a quadratic lens uses three controls
/// belonging to the lens, including when the offset is the first operand.
#[test]
fn parallel_rational_control_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [_, cap] = disk_and_tangent_cap(&policy);
        let path = crate::region_pipeline_tests::quadratic_lens_path(-2, 2, 4);
        let lens = CurveRegion2::try_from_boundary_paths_raw(&[path], &policy).unwrap();
        for (first, second, parallel_first) in [(&cap, &lens, true), (&lens, &cap, false)] {
            let context = CurveRegionBooleanContext::try_new(first, second, &policy).unwrap();
            let pair = context
                .data
                .pairs
                .iter()
                .find(|p| {
                    matches!(p.context, RegionCarrierPairContext::ParallelRational { .. })
                        && context.data.carriers[p.first_carrier_index].fragment_index == 0
                        && context.data.carriers[p.second_carrier_index].fragment_index == 0
                })
                .unwrap();
            let index = if parallel_first {
                pair.second_carrier_index
            } else {
                pair.first_carrier_index
            };
            let query = || context.pair_result(pair);
            let error = storage::refuse_workspace_for::<Point2, _>(3, query).unwrap_err();
            assert_eq!(
                error,
                context.blocked(index, UncertaintyReason::StorageUnavailable)
            );
        }
    }
}
