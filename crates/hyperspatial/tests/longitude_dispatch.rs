//! Measure signed wrapping in isolation from other users of cached scalar proofs.

#![cfg(feature = "dispatch-trace")]

use hyperspatial::*;

/// Normalizing three half-turns should use only certified remainder work
/// even when the caller permits terminal approximations.
#[test]
fn signed_wrap_uses_certified_remainder() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut ctx = Context::new(policy, Limits::default());
        let longitude = Longitude::unrolled(Angle::degrees(540.into()));
        hyperreal::dispatch_trace::reset();
        let recording = hyperreal::dispatch_trace::recording_scope();
        let wrapped = longitude.wrap_signed(&mut ctx).unwrap();
        drop(recording);
        let snapshot = hyperreal::dispatch_trace::snapshot_trace();
        let trace = snapshot.correlation_summary();
        assert_eq!(
            snapshot.path_count("real", "integer-rounding", "rem-euclid-certified"),
            1
        );
        assert_eq!(wrapped.angle().as_degrees(), Real::from(-180));
        assert_eq!(ctx.steps_used(), 2);
        // The second pass can reuse the first pass's scalar facts.
        let expected = if policy == PredicatePolicy::STRICT {
            26
        } else {
            24
        };
        assert_eq!(trace.dispatch_events, expected);
        assert_eq!(trace.predicate_events, 0);
        assert_eq!(trace.approximation_events, 0);
    }
}
