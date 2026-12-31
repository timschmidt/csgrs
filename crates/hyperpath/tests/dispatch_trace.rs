//! Trace certified PCB spacing on parallel traces.
#![cfg(feature = "dispatch-trace")]

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;

use hyperlimit::PredicatePolicy;
use hyperpath::{
    ClearanceStatus, LinePathSegment, NetId, PcbTrace, SweptLineSegment, TraceLayer,
    check_trace_clearance,
};
use hyperreal::Real;
use routing_inputs::p;

/// Make a ten-unit horizontal trace of width two on the specified net at ordinate y.
fn trace(net: u32, y: i64) -> PcbTrace {
    PcbTrace::new(
        NetId(net),
        TraceLayer(0),
        SweptLineSegment::new(
            LinePathSegment::new(p(0, y), p(10, y), PredicatePolicy::STRICT).unwrap(),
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
