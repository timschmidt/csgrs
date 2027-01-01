//! Compare arithmetic paths after fixture setup or a retry.

/// Count primitive rational scaling and scalar construction after a
/// retry. Return the trace for path-specific assertions. The division-free
/// radical determinant uses a different route.
pub(super) fn check_quotient_dispatch<T>(
    run: impl FnOnce() -> T,
    scales: u64,
    zeros: u64,
    ones: u64,
) -> hyperreal::dispatch_trace::TraceSnapshot {
    use hyperreal::dispatch_trace;
    dispatch_trace::reset();
    let _report = dispatch_trace::with_recording(run);
    let trace = dispatch_trace::take_trace();
    assert_eq!(
        trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
        scales
    );
    assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
    assert_eq!(trace.path_count("real", "constructor", "one"), ones);
    assert_eq!(trace.correlation_summary().approximation_events, 0);
    trace
}
