//! Cold-process strict predicate counts for rational sheet and cuboid portfolio ranking.
#![cfg(feature = "dispatch-trace")]

use hyperpack::*;

/// Two empty layouts tie at every rank and exercise the equality and duplicate-count tiebreaks.
#[test]
fn tied_portfolio_replays_preserve_their_dispatch() {
    let sheet = SheetBin2::new(Rect2::new(1.into(), 1.into()).unwrap());
    let cuboid = Bin3 {
        size: AxisBox3::new(1.into(), 1.into(), 1.into()).unwrap(),
    };
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();
    let report =
        auto_sheet_portfolio_2d(&sheet, &[], SheetPortfolioBudget2 { max_algorithms: 2 }).unwrap();
    let counts = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(counts.dispatch_events, 40);
    assert_eq!(counts.predicate_events, 10);
    assert_eq!(counts.approximation_events, 0);
    assert_eq!(counts.unknown_fact_events, 0);
    assert!(report.undecided_rankings.is_empty());
    assert_eq!(report.best.as_ref(), report.reports.first());
    hyperreal::dispatch_trace::reset();
    let report =
        auto_cuboid_portfolio_3d(&cuboid, &[], CuboidPortfolioBudget3 { max_algorithms: 2 })
            .unwrap();
    let counts = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(counts.dispatch_events, 40);
    assert_eq!(counts.predicate_events, 8);
    assert_eq!(counts.approximation_events, 0);
    assert_eq!(counts.unknown_fact_events, 0);
    assert!(report.undecided_rankings.is_empty());
    assert_eq!(report.best.as_ref(), report.reports.first());
}
