//! Cold-process dispatch counts for cuboid max-side ordering and placement replay.
#![cfg(feature = "dispatch-trace")]

use hyperpack::{AxisBox3, Bin3, FeasibilityStatus, Item3, ItemId};

/// Compare rational max-side ordering and replay across the shared key scheduler.
#[test]
fn cuboid_max_side_sort_and_replay_dispatch() {
    let bin = Bin3 {
        size: AxisBox3::new(3.into(), 1.into(), 1.into()).unwrap(),
    };
    let items = [("short", 1), ("long", 2)].map(|(name, width)| Item3 {
        id: ItemId::new(name).unwrap(),
        size: AxisBox3::new(width.into(), 1.into(), 1.into()).unwrap(),
    });
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();
    let report = hyperpack::cuboid_first_fit_decreasing_max_side_3d(&bin, &items).unwrap();
    let counts = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(counts.dispatch_events, 266);
    assert_eq!(counts.predicate_events, 64);
    assert_eq!(counts.approximation_events, 0);
    assert_eq!(counts.unknown_fact_events, 0);
    assert_eq!(report.candidates[0].placement.item, items[1].id);
    assert_eq!(
        report.replay.feasibility.status,
        FeasibilityStatus::Feasible
    );
    assert_eq!(report.replay.objective.placed_items, 2);
}
