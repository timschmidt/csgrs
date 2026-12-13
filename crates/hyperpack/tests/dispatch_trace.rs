//! Rational touching-box replay and bound dispatch under instrumentation.
#![cfg(feature = "dispatch-trace")]

use hyperpack::{
    AxisBox3, Bin3, FeasibilityStatus, Item3, ItemId, Placement3, Real, pair_incompatibilities_3d,
    verify_packing_3d,
};
use hyperreal::Rational;

/// Construct an exact fraction from fixture integers with a nonzero denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Touching thirds fit exactly and exercise rational reduction with zero approximate or unknown events.
#[test]
fn exact_replay_and_bounds_do_not_request_approximation() {
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();

    let bin = Bin3 {
        size: AxisBox3::new(q(8, 3), q(4, 3), q(2, 3)).unwrap(),
    };
    let items = vec![
        Item3 {
            id: ItemId::new("left").unwrap(),
            size: AxisBox3::new(q(2, 3), q(4, 3), q(2, 3)).unwrap(),
        },
        Item3 {
            id: ItemId::new("right").unwrap(),
            size: AxisBox3::new(q(2, 3), q(4, 3), q(2, 3)).unwrap(),
        },
    ];
    let placements = vec![
        Placement3 {
            item: items[0].id.clone(),
            x: q(0, 1),
            y: q(0, 1),
            z: q(0, 1),
        },
        Placement3 {
            item: items[1].id.clone(),
            x: q(2, 3),
            y: q(0, 1),
            z: q(0, 1),
        },
    ];

    assert_eq!(
        verify_packing_3d(&bin, &items, &placements)
            .unwrap()
            .feasibility
            .status,
        FeasibilityStatus::Feasible
    );
    let bounds = pair_incompatibilities_3d(&bin, &items).unwrap();
    assert!(bounds.incompatible_pairs.is_empty());

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(correlation.dispatch_events, 199);
    assert_eq!(correlation.predicate_events, 41);
    assert_eq!(correlation.rational_reductions, 10);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}

/// A two-box face search exercises both containment and disjointness before the final replay.
#[test]
fn face_search_consumes_exact_pair_predicates() {
    let bin = Bin3 {
        size: AxisBox3::new(2.into(), 1.into(), 1.into()).unwrap(),
    };
    let items = ["a", "b"].map(|name| Item3 {
        id: ItemId::new(name).unwrap(),
        size: AxisBox3::new(1.into(), 1.into(), 1.into()).unwrap(),
    });
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();
    let report = hyperpack::branch_and_bound_one_bin_3d(
        &bin,
        &items,
        hyperpack::ExactSearchLimit3 {
            max_items: 2,
            max_nodes: 10,
        },
    )
    .unwrap();
    let counts = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(report.nodes, 3);
    assert_eq!(report.candidate_points, 3);
    assert_eq!(counts.dispatch_events, 243);
    assert_eq!(counts.predicate_events, 75);
    assert_eq!(counts.approximation_events, 0);
    assert_eq!(counts.unknown_fact_events, 0);
    assert_eq!(report.status, hyperpack::ExactSearchStatus3::Feasible);
    assert_eq!(report.incumbent.unwrap().objective.placed_items, 2);
}
