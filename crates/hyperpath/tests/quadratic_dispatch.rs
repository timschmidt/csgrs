//! Keep this sequence in its own integration binary. Other geometry
//! tests can populate process-wide scalar caches and change dispatch.
#![cfg(feature = "dispatch-trace")]

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;

use hyperlimit::PredicatePolicy;
use hyperpath::{
    LinePathSegment, LineQuadraticBezierIntersectionClass as Contact, QuadraticBezier,
    RationalQuadraticBezier, intersect_line_quadratic_bezier,
};
use routing_inputs::{p, r};

/// Warm the rational chord and secant in sequence. Skipping the rational
/// chord equation discards arithmetic proofs reused by the later secant.
#[test]
fn rational_chord_and_secant_keep_their_dispatch_counts() {
    use hyperpath::intersect_line_rational_quadratic_bezier;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (height, rational, polynomial) in [(0, 179, 143), (6, 218, 174)] {
            let conic =
                RationalQuadraticBezier::new(p(-8, 0), p(0, 16), p(8, 0), r(1), policy).unwrap();
            let curve = QuadraticBezier::new(p(-8, 0), p(0, 16), p(8, 0));
            let line = LinePathSegment::new(p(8, height), p(-8, height), policy).unwrap();
            let direct = || intersect_line_rational_quadratic_bezier(&line, &conic, policy);
            let unit = || intersect_line_quadratic_bezier(&line, &curve, policy);
            for _ in 0..8 {
                assert_eq!(direct().intersections.len(), 2);
                assert_eq!(unit().intersections.len(), 2);
            }
            dispatch_trace::reset();
            assert_eq!(
                dispatch_trace::with_recording(direct).intersections.len(),
                2
            );
            let observed = dispatch_trace::take_trace().correlation_summary();
            assert_eq!(observed.dispatch_events, rational);
            assert_eq!(observed.approximation_events, 0);
            assert_eq!(
                dispatch_trace::with_recording(unit).class,
                Contact::TwoPoints
            );
            let observed = dispatch_trace::take_trace().correlation_summary();
            assert_eq!(observed.dispatch_events, polynomial);
            assert_eq!(observed.approximation_events, 0);
        }
    }
}
