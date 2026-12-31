//! Endpoint-set proofs for segments with individually ordered coordinates.
//! A terminal tie across segments can hide an entire nonzero displacement.

use hyperlimit::{Certainty, Point2, PredicateOutcome, PredicatePolicy};
use hyperpath::LinePathSegment;
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Compare both traversals under a permissive policy between strict queries.
const POLICIES: [PredicatePolicy; 3] = [
    PredicatePolicy::STRICT,
    PredicatePolicy::APPROXIMATE_512,
    PredicatePolicy::STRICT,
];

/// Store ordered coordinates using only certified construction evidence.
fn line([a, b]: [Point2; 2]) -> LinePathSegment {
    LinePathSegment::new(a, b, PredicatePolicy::STRICT).unwrap()
}

/// Neither reversal nor swapping the operands changes an unordered comparison.
fn check_distinct(mut left: [Point2; 2], mut right: [Point2; 2]) {
    for _ in 0..2 {
        for _ in 0..2 {
            let a = line(left.clone());
            let b = line(right.clone());
            for (a, b) in [(&a, &b), (&b, &a)] {
                for policy in POLICIES {
                    let result = a.same_endpoints(b, policy);
                    assert!(
                        matches!(
                            result,
                            PredicateOutcome::Decided {
                                value: false,
                                certainty: Certainty::Exact | Certainty::Filtered,
                                ..
                            }
                        ),
                        "{policy:?} {result:?}"
                    );
                }
            }
            right.reverse();
        }
        left.reverse();
    }
}

/// The symbolic point is the second endpoint, but it cannot also be the first.
#[test]
fn collapsed_segment_cannot_equal_a_nonzero_segment() {
    let point = Point2::new(hidden_positive(), Real::zero());
    let tiny = Real::from(2).powi_i64(-2048).unwrap();
    check_distinct(
        [point.clone(), point],
        [
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(tiny, Real::zero()),
        ],
    );
}

/// One segment has constant x. The other moves by 2⁻²⁰⁴⁸ while rising.
#[test]
fn vertical_and_diagonal_have_different_endpoints() {
    let tiny = Real::from(2).powi_i64(-2048).unwrap();
    check_distinct(
        [
            Point2::new(hidden_positive(), Real::zero()),
            Point2::new(hidden_positive(), Real::one()),
        ],
        [
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(tiny, Real::one()),
        ],
    );
}

/// Changes in both coordinates must agree under the same traversal.
#[test]
fn opposite_slopes_cannot_share_both_endpoints() {
    let tiny = Real::from(2).powi_i64(-2048).unwrap();
    let x = hidden_positive();
    check_distinct(
        [
            Point2::new(x.clone(), Real::zero()),
            Point2::new(&x + &tiny, Real::one()),
        ],
        [
            Point2::new(&tiny + &tiny, Real::zero()),
            Point2::new(tiny, Real::one()),
        ],
    );
}

/// Unequal far ends rule out equality without resolving the two near ends.
#[cfg(feature = "dispatch-trace")]
#[test]
fn decided_inequality_never_needs_a_terminal_tie() {
    use hyperreal::dispatch_trace;
    let a = line([
        Point2::new(hidden_positive(), Real::zero()),
        Point2::new(Real::one(), Real::zero()),
    ]);
    let b = line([
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::from(2), Real::zero()),
    ]);
    for policy in POLICIES {
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| a.same_endpoints(&b, policy));
        let trace = dispatch_trace::take_trace();
        assert!(matches!(
            result,
            PredicateOutcome::Decided {
                value: false,
                certainty: Certainty::Exact,
                ..
            }
        ));
        assert_eq!(
            trace.path_count("hyperlimit", "approximate_real_sign", "decided"),
            0
        );
    }
}

/// Shared direction and compatible bounds cannot turn a terminal tie into
/// proof. The first sites differ by exactly 2⁻²⁰⁴⁸. Only the permissive
/// query can return a match, in either traversal and after a cache replay.
#[test]
fn compatible_orders_do_not_certify_a_match() {
    let far = Point2::new(Real::one(), Real::zero());
    let a = line([Point2::new(hidden_positive(), Real::zero()), far.clone()]);
    let mut ends = [Point2::new(Real::zero(), Real::zero()), far];
    for _ in 0..2 {
        let b = line(ends.clone());
        for policy in POLICIES {
            let result = a.same_endpoints(&b, policy);
            if policy == PredicatePolicy::STRICT {
                assert!(matches!(result, PredicateOutcome::Unknown { .. }));
            } else {
                assert_eq!(
                    result,
                    PredicateOutcome::decided(
                        true,
                        Certainty::Approximate,
                        hyperlimit::Escalation::Refined
                    )
                );
            }
        }
        ends.reverse();
    }
}

/// Rational comparisons need just the four original point probes.
/// The reversed and direct matches use the same two x exclusions and
/// two full comparisons, with no sign refinement or approximation.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_reversal_preserves_the_point_predicate_schedule() {
    use hyperreal::dispatch_trace;
    let mut ends = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::one()),
    ];
    let a = line(ends.clone());
    for _ in 0..2 {
        let b = line(ends.clone());
        for policy in POLICIES {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| a.same_endpoints(&b, policy));
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                result,
                PredicateOutcome::decided(true, Certainty::Exact, hyperlimit::Escalation::Exact)
            );
            assert_eq!(
                trace.path_count("hyperlimit", "point2_equal", "exact-rational-x"),
                2
            );
            assert_eq!(
                trace.path_count("hyperlimit", "point2_equal", "exact-rational-xy"),
                2
            );
            assert_eq!(trace.dispatch.iter().map(|row| row.count).sum::<u64>(), 4);
        }
        ends.reverse();
    }
}
