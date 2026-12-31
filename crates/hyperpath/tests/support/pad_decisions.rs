//! Pad admission and clearance when one comparison has no certified answer.
use hyperlimit::{Escalation, Point2, PredicatePolicy, RefinementNeed};
use hyperpath::{
    CardinalRotation,
    ClearanceStatus::{CertifiedClear, ClearanceViolation, NoShortViolation, Unknown},
    LinePathSegment, NetId, PcbCardinalRectPad, PcbConvexPad, PcbObroundPad, PcbOrientedRectPad,
    PcbOrthogonalPad, PcbRectPad, PcbRoundedRectPad, RectPadCheck, RectPadError, TraceLayer,
    check_trace_convex_pad_clearance, check_trace_obround_pad_clearance,
    check_trace_oriented_rect_pad_clearance, check_trace_orthogonal_pad_clearance,
};

use super::pad_inputs::trace;
use super::routing_inputs::{p, r};
include!("../../../hypersolve/tests/support/hidden_positive.rs");

/// Both policies must retain the unsuccessful real refinement on the named constraint.
fn unresolved(check: RectPadCheck) -> RectPadError {
    RectPadError::Unresolved {
        check,
        needed: RefinementNeed::RealRefinement,
        stage: Escalation::Undecided,
    }
}

/// Run permissive first to expose any mistaken reuse of terminal signs.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT];
/// Copper layer shared by both nets.
const L: TraceLayer = TraceLayer(0);
/// Different from net one of the test traces.
const N: NetId = NetId(2);

/// A negative width and an undecided width require distinct remedies.
#[test]
fn dimension_failures_are_distinguishable() {
    for policy in POLICIES {
        let rect = |w| PcbRectPad::new(N, L, p(0, 0), w, r(2), policy).unwrap_err();
        assert_ne!(rect(r(-1)), rect(hidden_positive()));
        assert_eq!(rect(r(-1)), RectPadError::Invalid(RectPadCheck::Width));
        assert_eq!(rect(hidden_positive()), unresolved(RectPadCheck::Width));
        assert_eq!(rect(-hidden_positive()), unresolved(RectPadCheck::Width));
        let cardinal = |h| {
            PcbCardinalRectPad::new(N, L, p(0, 0), r(2), h, CardinalRotation::Deg90, policy)
                .unwrap_err()
        };
        assert_ne!(cardinal(r(-1)), cardinal(hidden_positive()));
        assert_eq!(cardinal(r(-1)), RectPadError::Invalid(RectPadCheck::Height));
        assert_eq!(
            cardinal(hidden_positive()),
            unresolved(RectPadCheck::Height)
        );
        let pad =
            PcbCardinalRectPad::new(N, L, p(0, 0), r(0), r(2), CardinalRotation::Deg90, policy)
                .unwrap();
        let effective = pad.effective_rect(policy).unwrap();
        assert_eq!((effective.width(), effective.height()), (&r(2), &r(0)));
    }
}

/// An unresolved fit or unit constraint must not imply a geometric violation.
#[test]
fn shape_failures_are_distinguishable() {
    for policy in POLICIES {
        let rounded =
            |radius| PcbRoundedRectPad::new(N, L, p(0, 0), r(2), r(4), radius, policy).unwrap_err();
        assert_ne!(rounded(r(2)), rounded(r(1) + hidden_positive()));
        assert_eq!(
            rounded(hidden_positive()),
            unresolved(RectPadCheck::CornerRadius)
        );
        assert_eq!(
            rounded(r(1) + hidden_positive()),
            unresolved(RectPadCheck::CornerFitsWidth)
        );
        assert_eq!(
            rounded(r(2)),
            RectPadError::Invalid(RectPadCheck::CornerFitsWidth)
        );
        let narrow = |height| {
            PcbRoundedRectPad::new(
                N,
                L,
                p(0, 0),
                r(2),
                height,
                r(1) + hidden_positive(),
                policy,
            )
            .unwrap_err()
        };
        assert_eq!(
            narrow(r(1)),
            RectPadError::Invalid(RectPadCheck::CornerFitsHeight)
        );
        assert_eq!(narrow(r(2)), unresolved(RectPadCheck::CornerFitsWidth));
        let frame = |x| {
            PcbOrientedRectPad::new(N, L, p(0, 0), r(2), r(4), Point2::new(x, r(0)), policy)
                .unwrap_err()
        };
        assert_ne!(frame(r(2)), frame(r(1) + hidden_positive()));
        assert_eq!(frame(r(2)), RectPadError::Invalid(RectPadCheck::UnitAxis));
        assert_eq!(
            frame(r(1) + hidden_positive()),
            unresolved(RectPadCheck::UnitAxis)
        );
        assert_ne!(
            frame(r(2)).to_string(),
            frame(r(1) + hidden_positive()).to_string()
        );
    }
}

/// The first endpoint is nearly on the bottom edge, but the other
/// endpoint lies strictly inside the square in three representations.
#[test]
fn contained_endpoint_certifies_contact_in_either_direction() {
    for policy in POLICIES {
        let vertices = vec![p(-2, 0), p(2, 0), p(2, 4), p(-2, 4)];
        let convex = PcbConvexPad::new(N, L, vertices.clone(), policy).unwrap();
        let polygon = PcbOrthogonalPad::new(N, L, vertices, policy).unwrap();
        let oriented = PcbOrientedRectPad::new(N, L, p(0, 2), r(4), r(4), p(1, 0), policy).unwrap();
        for y in [hidden_positive(), -hidden_positive()] {
            let near = Point2::new(r(1), y);
            for (a, b) in [(near.clone(), p(1, 2)), (p(1, 2), near)] {
                let t = trace(1, L, a, b, 0);
                let statuses = [
                    check_trace_convex_pad_clearance(&t, &convex, &r(0), policy).status,
                    check_trace_orthogonal_pad_clearance(&t, &polygon, &r(0), policy).status,
                    check_trace_oriented_rect_pad_clearance(&t, &oriented, &r(0), policy).status,
                ];
                assert_eq!(
                    statuses,
                    [NoShortViolation, NoShortViolation, NoShortViolation]
                );
            }
        }
    }
}

/// The notch walls at x = ±3 are closer than the floor to this point.
/// The two distances straddle three, but their order is immaterial at two and four.
#[test]
fn notch_spacing_does_not_need_the_nearest_wall() {
    for policy in POLICIES {
        let mut vertices = vec![
            p(-6, -4),
            p(6, -4),
            p(6, 10),
            p(3, 10),
            p(3, 0),
            p(-3, 0),
            p(-3, 10),
            p(-6, 10),
        ];
        for _ in 0..2 {
            let pad = PcbOrthogonalPad::new(N, L, vertices.clone(), policy).unwrap();
            for x in [hidden_positive(), -hidden_positive()] {
                let point = Point2::new(x, r(5));
                for (width, rule, expected) in [
                    (2, 1, CertifiedClear),
                    (2, 2, Unknown),
                    (2, 3, ClearanceViolation),
                    (8, 0, NoShortViolation),
                ] {
                    let t = trace(1, L, point.clone(), point.clone(), width);
                    let actual = check_trace_orthogonal_pad_clearance(&t, &pad, &r(rule), policy);
                    assert_eq!(actual.status, expected);
                }
            }
            vertices.reverse();
        }
    }
}

/// The left end may project just inside or just outside the capsule spine.
/// The right end projects to its middle, three units away.
#[test]
fn capsule_keeps_an_independent_contact() {
    for policy in POLICIES {
        let spine = LinePathSegment::new(p(0, 0), p(4, 0), policy).unwrap();
        let pad = PcbObroundPad::new(N, L, spine, r(4), policy).unwrap();
        for x in [hidden_positive(), -hidden_positive()] {
            let near = Point2::new(x, r(3));
            for (a, b) in [(near.clone(), p(2, 3)), (p(2, 3), near)] {
                let t = trace(1, L, a, b, 2);
                assert_eq!(
                    check_trace_obround_pad_clearance(&t, &pad, &r(0), policy).status,
                    NoShortViolation
                );
            }
        }
    }
}

/// With no independent contact, a point indistinguishable from the bottom
/// edge cannot certify either separation or a short. A stricter spacing rule
/// still cannot distinguish a short from a positive but insufficient gap.
#[test]
fn ambiguous_contact_is_not_clear_or_a_proved_short() {
    for policy in POLICIES {
        let vertices = vec![p(-2, 0), p(2, 0), p(2, 4), p(-2, 4)];
        let convex = PcbConvexPad::new(N, L, vertices.clone(), policy).unwrap();
        let polygon = PcbOrthogonalPad::new(N, L, vertices, policy).unwrap();
        let oriented = PcbOrientedRectPad::new(N, L, p(0, 2), r(4), r(4), p(1, 0), policy).unwrap();
        for y in [hidden_positive(), -hidden_positive()] {
            let near = Point2::new(r(1), y);
            let t = trace(1, L, near.clone(), near, 0);
            for rule in [r(0), r(2)] {
                assert_eq!(
                    check_trace_convex_pad_clearance(&t, &convex, &rule, policy).status,
                    Unknown
                );
                assert_eq!(
                    check_trace_orthogonal_pad_clearance(&t, &polygon, &rule, policy).status,
                    Unknown
                );
                assert_eq!(
                    check_trace_oriented_rect_pad_clearance(&t, &oriented, &rule, policy).status,
                    Unknown
                );
            }
        }
    }
}

/// Measure sign and distance dispatch on a disjoint rational trace.
/// The four footprints have their upper support at y = 2.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_pad_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        let vertices = vec![p(-2, -2), p(2, -2), p(2, 2), p(-2, 2)];
        let t = trace(1, L, p(-4, 6), p(4, 6), 2);
        for shape in 0..4 {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| match shape {
                0 => check_trace_convex_pad_clearance(
                    &t,
                    &PcbConvexPad::new(N, L, vertices.clone(), policy).unwrap(),
                    &r(3),
                    policy,
                ),
                1 => check_trace_orthogonal_pad_clearance(
                    &t,
                    &PcbOrthogonalPad::new(N, L, vertices.clone(), policy).unwrap(),
                    &r(3),
                    policy,
                ),
                2 => check_trace_oriented_rect_pad_clearance(
                    &t,
                    &PcbOrientedRectPad::new(N, L, p(0, 0), r(4), r(4), p(1, 0), policy).unwrap(),
                    &r(3),
                    policy,
                ),
                _ => check_trace_obround_pad_clearance(
                    &t,
                    &PcbObroundPad::new(
                        N,
                        L,
                        LinePathSegment::new(p(-2, 0), p(2, 0), policy).unwrap(),
                        r(4),
                        policy,
                    )
                    .unwrap(),
                    &r(3),
                    policy,
                ),
            });
            let counted = dispatch_trace::take_trace();
            assert_eq!(result.status, CertifiedClear);
            assert_eq!(
                counted.path_count("hyperlimit", "compare_reals", "exact-rational"),
                [99, 132, 80, 19][shape]
            );
            assert_eq!(
                counted.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                [24, 24, 16, 4][shape]
            );
            assert_eq!(
                counted.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                [0, 0, 2, 1][shape]
            );
            assert_eq!(
                counted.path_count("hyperlimit", "approximate_real_sign", "decided"),
                0
            );
        }
    }
}
