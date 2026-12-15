//! Trace the exact PCB spacing and meander keepout filters.
#![cfg(feature = "dispatch-trace")]

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ClearanceStatus, LinePathSegment, NetId, PcbTrace, SweptLineSegment, TraceLayer,
    check_trace_clearance,
};
use hyperreal::Real;

/// Lift integer board coordinates without rounding.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Make a ten-unit horizontal trace of width two on the specified net at ordinate y.
fn trace(net: u32, y: i32) -> PcbTrace {
    PcbTrace::new(
        NetId(net),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(point(0, y), point(10, y), PredicatePolicy::STRICT).unwrap(),
            Real::from(2),
            PredicatePolicy::STRICT,
        )
        .unwrap(),
        PredicatePolicy::STRICT,
    )
}

/// Require a certified three-unit copper gap with sign dispatch and no approximation or unknown facts.
#[test]
fn exact_clearance_fast_path_does_not_request_approximation() {
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();

    let report = check_trace_clearance(
        &trace(1, 0),
        &trace(2, 5),
        &Real::from(3),
        PredicatePolicy::STRICT,
    );
    assert_eq!(report.status, ClearanceStatus::CertifiedClear);

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert!(correlation.dispatch_events > 0);
    assert!(correlation.sign_or_zero_query_events > 0);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}

/// Pin the existing integer path when a four-sided keepout blocks the
/// preferred bump. Extra endpoint proof work belongs only to a missing fact.
#[test]
fn orthogonal_keepout_integer_dispatch() {
    use hyperpath::{MeanderKeepout, OffsetSide, keepout_aware_detour_meander};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = LinePathSegment::new(point(0, 0), point(4, 0), policy).unwrap();
        let keepout = MeanderKeepout::OrthogonalPolygon {
            vertices: vec![point(1, 1), point(3, 1), point(3, 2), point(1, 2)],
        };
        // Populate shared scalar caches before comparing the two policies.
        let route = || {
            keepout_aware_detour_meander(
                &source,
                2.into(),
                1,
                OffsetSide::Left,
                vec![keepout.clone()],
                policy,
            )
            .unwrap()
        };
        assert_eq!(route().selected_sides, [OffsetSide::Right]);
        hyperreal::dispatch_trace::reset();
        let _recording = hyperreal::dispatch_trace::recording_scope();
        let routed = route();
        assert_eq!(routed.selected_sides, [OffsetSide::Right]);
        let observed = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
        assert_eq!(observed.dispatch_events, 2562);
        assert_eq!(observed.predicate_events, 715);
        assert_eq!(observed.sign_or_zero_query_events, 674);
        assert_eq!(observed.approximation_events, 0);
        assert_eq!(observed.unknown_fact_events, 0);
    }
}
