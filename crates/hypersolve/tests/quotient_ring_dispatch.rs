//! Isolate warm quotient arithmetic from concurrent changes to shared scalar caches.
#![cfg(feature = "dispatch-trace")]

/// Require the same constructor and scale counts as the storage regressions.
#[path = "support/quotient_dispatch.rs"]
mod quotient_dispatch;
/// Build exact input rows outside each measured scope.
#[path = "support/represented_roots.rs"]
mod support;

use hypersolve::quotient_ring::{
    determinant_local_bernstein_signs_from_enclosures, quotient_ring_rational_map_matrices,
};
use quotient_dispatch::check_quotient_dispatch;
use support::ints;

/// Preserve warm arithmetic for a quadratic identity map and the
/// cubic repeated-root map tested by the independent derivative oracle.
#[test]
fn quotient_dispatch() {
    use hyperreal::Rational;
    for (p, n, d, zeros, matrix_events, controls) in [
        (ints(&[-2, 0, 1]), ints(&[0, 1]), ints(&[1]), 11, 21, 6),
        (
            ints(&[2, -3, 0, 1]),
            ints(&[1, 1, 0, 0, 1]),
            ints(&[3, 1]),
            20,
            153,
            179,
        ),
    ] {
        let build = || {
            quotient_ring_rational_map_matrices(&p, &n, &d)
                .unwrap()
                .unwrap()
        };
        let matrices = build();
        let l = Rational::new(1);
        let u = Rational::new(2);
        let signs = || {
            determinant_local_bernstein_signs_from_enclosures(&matrices, &l, &u, -16)
                .unwrap()
                .unwrap()
        };
        for _ in 0..4 {
            drop(build());
            drop(signs());
        }
        for (trace, expected) in [
            (check_quotient_dispatch(build, 0, zeros, 0), matrix_events),
            (check_quotient_dispatch(signs, 0, 0, 0), controls),
        ] {
            let summary = trace.correlation_summary();
            assert_eq!(summary.dispatch_events, expected);
            assert_eq!(summary.predicate_events, 0);
        }
    }
}
