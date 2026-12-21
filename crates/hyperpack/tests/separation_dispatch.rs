//! Run axis-separation search in its own process. Other fixtures can
//! warm the shared rational cache and change the cold dispatch counts.
#![cfg(feature = "dispatch-trace")]

use hyperpack::{AxisBox3, Bin3, FeasibilityStatus, Item3, ItemId, verify_packing_3d};

/// A later face is needed to fit the upright strip. The separation phase
/// must return its successful layout without repeating any predicates.
#[test]
fn separation_search_retains_the_checked_layout() {
    let dims = |x: i32, y: i32| AxisBox3::new(x.into(), y.into(), 1.into()).unwrap();
    let bin = Bin3 { size: dims(4, 3) };
    let items = [("square", 2, 2), ("upright", 1, 3), ("flat", 3, 1)].map(|(name, x, y)| Item3 {
        id: ItemId::new(name).unwrap(),
        size: dims(x, y),
    });
    hyperreal::dispatch_trace::reset();
    let recording = hyperreal::dispatch_trace::recording_scope();
    let report = hyperpack::branch_and_bound_one_bin_3d(
        &bin,
        &items,
        hyperpack::ExactSearchLimit3 {
            max_items: 3,
            max_nodes: 256,
        },
    )
    .unwrap();
    drop(recording);
    let counts = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(report.nodes, 10);
    assert_eq!(report.candidate_points, 12);
    assert_eq!(counts.dispatch_events, 1093);
    assert_eq!(counts.predicate_events, 351);
    assert_eq!(counts.approximation_events, 0);
    assert_eq!(counts.unknown_fact_events, 0);
    let replay = verify_packing_3d(&bin, &items, report.placements.as_deref().unwrap()).unwrap();
    assert_eq!(replay.feasibility.status, FeasibilityStatus::Feasible);
    assert_eq!(report.incumbent, Some(replay));
}
