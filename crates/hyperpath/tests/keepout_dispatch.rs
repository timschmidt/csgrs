//! Measure the keepout route in its own test process. Other fixtures can
//! populate the process-wide rational pool before the first repeat.
#![cfg(feature = "dispatch-trace")]

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;

use hyperlimit::PredicatePolicy;
use hyperpath::LinePathSegment;
use routing_inputs::p;

/// A four-sided keepout blocks the preferred bump. Record both the first
/// repeat and the stable cache state, then verify the same warm path under
/// the permissive policy. All non-rational counts stay fixed.
#[test]
fn orthogonal_keepout_integer_dispatch() {
    use hyperpath::{MeanderKeepout, OffsetSide, keepout_aware_detour_meander};
    for (policy, first_repeat) in [
        (PredicatePolicy::STRICT, true),
        (PredicatePolicy::APPROXIMATE_512, false),
    ] {
        let source = LinePathSegment::new(p(0, 0), p(4, 0), policy).unwrap();
        let keepout = MeanderKeepout::OrthogonalPolygon {
            vertices: vec![p(1, 1), p(3, 1), p(3, 2), p(1, 2)],
        };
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
        for first in [first_repeat, false] {
            hyperreal::dispatch_trace::reset();
            let routed = hyperreal::dispatch_trace::with_recording(route);
            assert_eq!(routed.selected_sides, [OffsetSide::Right]);
            let trace = hyperreal::dispatch_trace::take_trace();
            let observed = trace.correlation_summary();
            // Both the old 14 pooled and 24 retained negations now use the pool.
            // On the first repeat one sum and one difference still take word paths.
            let pending = u64::from(first);
            for (op, path, count) in [
                ("neg", "pooled-integer", 38),
                ("neg", "retained", 0),
                ("add", "word-sized", pending),
                ("sub", "word-sized", pending),
                ("linear", "retained-sum", 1 - pending),
                ("linear", "retained-difference", 77 - pending),
                ("mul", "retained-product", 9),
                ("mul", "word-sized", 4),
                ("unit-shift", "published-integer", 2),
                ("unit-shift", "word-complement", 41),
                ("word-result", "unit", 23),
                ("word-result", "cached-small-integer", 22 + 2 * pending),
            ] {
                assert_eq!(trace.path_count("rational", op, path), count, "{op}/{path}");
            }
            // All three offsets use the certified endpoint order of the source.
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 318);
            let rational = 217 + 2 * pending;
            assert_eq!(trace.layer_count("rational"), rational);
            assert_eq!(observed.rational_temporaries, 469 + 2 * pending);
            assert_eq!(observed.dispatch_events, 2427 + rational);
            assert_eq!(observed.exact_reducer_events, 1292 + rational);
            assert_eq!(observed.predicate_events, 712);
            assert_eq!(observed.sign_or_zero_query_events, 671);
            assert_eq!(observed.approximation_events, 0);
            assert_eq!(observed.unknown_fact_events, 0);
        }
    }
}
