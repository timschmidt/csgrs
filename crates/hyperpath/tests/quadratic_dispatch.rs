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
use routing_inputs::{p, r, rq};

/// Warm the rational chord and secant in sequence. Skipping the rational
/// chord equation discards arithmetic proofs reused by the later secant.
#[test]
fn rational_chord_and_secant_keep_their_dispatch_counts() {
    use hyperpath::intersect_line_rational_quadratic_bezier;
    use hyperreal::dispatch_trace;
    let mut reports = Vec::new();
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
            let rational_report = dispatch_trace::with_recording(direct);
            assert_eq!(rational_report.intersections.len(), 2);
            let observed = dispatch_trace::take_trace().correlation_summary();
            assert_eq!(observed.dispatch_events, rational);
            assert_eq!(observed.approximation_events, 0);
            let polynomial_report = dispatch_trace::with_recording(unit);
            assert_eq!(polynomial_report.class, Contact::TwoPoints);
            let observed = dispatch_trace::take_trace().correlation_summary();
            assert_eq!(observed.dispatch_events, polynomial);
            assert_eq!(observed.approximation_events, 0);
            reports.push((height, rational_report, polynomial_report));
        }
    }
    // Check x = 16t − 8 and y = 32t(1 − t) after all measured calls
    // so constructing the expected values cannot warm their caches.
    for (height, rational, polynomial) in reports {
        assert_eq!(
            rational.class,
            hyperpath::LineRationalQuadraticBezierIntersectionClass::TwoPoints
        );
        assert!(rational.support_overlap.is_none());
        assert_eq!(polynomial.intersections.len(), 2);
        let visits = if height == 0 {
            [(0, -8), (4, 8)]
        } else {
            [(1, -4), (3, 4)]
        };
        for (i, (quarter, x)) in visits.into_iter().enumerate() {
            let parameter = rq(quarter, 4);
            let point = p(x, height);
            assert_eq!(rational.intersections[i].parameter, parameter);
            assert_eq!(polynomial.intersections[i].parameter, parameter);
            assert_eq!(rational.intersections[i].point, point);
            assert_eq!(polynomial.intersections[i].point, point);
        }
    }
}
