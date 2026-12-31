//! Convex polygon and halfspace classifiers.
//!
//! These helpers compose policy-controlled line and plane predicates. They do not
//! own polygon rings, mesh faces, or polyhedron topology; higher crates remain
//! responsible for proving that supplied boundaries are ordered and convex.
//! Decided results retain the weakest consumed certainty and highest stage
//! rank. An unknown side stops evaluation. For a zero side, a missing
//! nondegeneracy proof can still be superseded by another boundary witness
//! or an exclusion. Neither classifier establishes boundedness or valid topology.

use crate::classify::{ConvexPointLocation, PlaneSide};
use crate::geometry::{Plane3, Point2, Point3};
use crate::plane::classify_point_plane_without_filter_with_policy;
use crate::predicate::PredicatePolicy;
use crate::predicate::{Certainty, Escalation, PredicateOutcome, Sign};
use crate::predicates::decision::{max_certainty, max_stage};
use crate::predicates::order::{point2_equal_with_policy, point3_equal_with_policy};
use crate::predicates::orient::orient2d_with_policy;
use crate::predicates::ring::ring_area_sign_with_policy;

/// Classify a point relative to a closed ordered convex 2D polygon with an
/// explicit predicate policy.
///
/// The polygon must be supplied as a consistently ordered convex boundary. The
/// classifier first decides the shoelace area sign, then compares each cyclic
/// edge orientation with that sign. Opposite signs give Outside; otherwise any
/// zero turn on a noncollapsed edge gives Boundary. A consecutive duplicate,
/// including a closing copy of the first vertex, contributes no halfspace.
/// Clockwise and counterclockwise input orders are accepted. Convexity, simple
/// ordering and the validity of the boundary remain caller obligations.
///
/// Fewer than three supplied vertices gives Exact/Structural Degenerate; a
/// decided zero area gives Degenerate with the area decision's qualification.
/// An unresolved area or edge decision stops the scan. Other successes join
/// all consumed receipts, including Approximate under a terminal-permitting policy.
///
/// Only a zero turn needs an endpoint equality test, and only until a
/// noncollapsed contact is found. If collapse remains unresolved and no
/// other edge proves boundary or exclusion, the result is unknown.
pub fn classify_point_convex_polygon2_with_policy(
    vertices: &[Point2],
    point: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<ConvexPointLocation> {
    if vertices.len() < 3 {
        return PredicateOutcome::decided(
            ConvexPointLocation::Degenerate,
            Certainty::Exact,
            Escalation::Structural,
        );
    }

    let orientation = match ring_area_sign_with_policy(vertices, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            if value == Sign::Zero {
                return PredicateOutcome::decided(
                    ConvexPointLocation::Degenerate,
                    certainty,
                    stage,
                );
            }
            (value, certainty, stage)
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };

    let mut certainty = orientation.1;
    let mut stage = orientation.2;
    let mut contacts = ConvexContacts::default();
    for index in 0..vertices.len() {
        let start = &vertices[index];
        let end = &vertices[(index + 1) % vertices.len()];
        let edge = match orient2d_with_policy(start, end, point, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: edge_certainty,
                stage: edge_stage,
            } => {
                certainty = max_certainty(certainty, edge_certainty);
                stage = max_stage(stage, edge_stage);
                value
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        };
        if edge == Sign::Zero {
            contacts.record(|| point2_equal_with_policy(start, end, policy));
        } else if edge != orientation.0 {
            return PredicateOutcome::decided(ConvexPointLocation::Outside, certainty, stage);
        }
    }

    contacts.included_location(certainty, stage)
}

/// Classify a point relative to a closed convex 3D polyhedron represented as
/// oriented bounding planes with an explicit predicate policy.
///
/// The inside convention is `PlaneSide::Below` or `PlaneSide::On` for every
/// plane. This keeps the predicate as an exact halfspace composer instead of a
/// topology owner: callers that store faces with the opposite normal must flip
/// their planes before calling. The composition reuses exact point-plane
/// predicates rather than converting planes to primitive approximations.
///
/// An empty plane list returns Exact/Structural Degenerate, not a whole-space
/// membership result. Nonempty lists use the point-plane path without its
/// front filters. An above result gives Outside and an unknown side stops
/// the scan. On counts as Boundary only for a nonzero normal. A constant
/// inequality either excludes every point or imposes no restriction. A
/// nonempty list of satisfied constants therefore gives Inside everywhere.
///
/// An unresolved normal check matters only if no other constraint proves
/// exclusion or boundary contact. The outcome joins the receipts needed
/// for its decision, including approximate decisions. This scan does not
/// establish feasibility in general, boundedness or full dimension.
pub fn classify_point_convex_planes3_with_policy(
    planes: &[Plane3],
    point: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<ConvexPointLocation> {
    if planes.is_empty() {
        return PredicateOutcome::decided(
            ConvexPointLocation::Degenerate,
            Certainty::Exact,
            Escalation::Structural,
        );
    }

    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;
    let mut contacts = ConvexContacts::default();
    for plane in planes {
        match classify_point_plane_without_filter_with_policy(point, plane, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: plane_certainty,
                stage: plane_stage,
            } => {
                certainty = max_certainty(certainty, plane_certainty);
                stage = max_stage(stage, plane_stage);
                match value {
                    PlaneSide::Above => {
                        return PredicateOutcome::decided(
                            ConvexPointLocation::Outside,
                            certainty,
                            stage,
                        );
                    }
                    PlaneSide::On => contacts.record_normal(&plane.normal, policy),
                    PlaneSide::Below => {}
                }
            }
            PredicateOutcome::Unknown { needed, stage } => {
                return PredicateOutcome::unknown(needed, stage);
            }
        }
    }

    contacts.included_location(certainty, stage)
}

/// Tracks whether every tight constraint seen so far is constant.
/// A zero turn or plane evaluation alone cannot establish a boundary.
pub(super) struct ConvexContacts {
    /// Conjunction of collapse checks, with the receipt needed for this claim.
    all_constant: PredicateOutcome<bool>,
}

impl Default for ConvexContacts {
    /// With no tight constraints there is no boundary witness.
    fn default() -> Self {
        Self {
            all_constant: PredicateOutcome::decided(true, Certainty::Exact, Escalation::Structural),
        }
    }
}

impl ConvexContacts {
    /// A nonconstant contact settles the question even after an unknown
    /// collapse check. Keep testing sides for exclusion regardless.
    fn record(&mut self, is_constant: impl FnOnce() -> PredicateOutcome<bool>) {
        if self.all_constant.value() != Some(false) {
            self.all_constant = self.all_constant.and(is_constant());
        }
    }

    /// At equality with a plane or slab bound, test the linear part.
    /// Any certified nonzero component suffices even if another is unknown.
    pub(super) fn record_normal(&mut self, normal: &Point3, policy: PredicatePolicy) {
        self.record(|| point3_equal_with_policy(normal, &Point3::origin(), policy));
    }

    /// Finish after every side test has admitted the point. One nonconstant
    /// tight inequality proves boundary contact. Interior requires all tight
    /// inequalities to be constant, vacuously true when none are tight.
    /// The conjunction retains only the required collapse decisions. Combine
    /// their receipt with the side tests or propagate the unresolved check.
    pub(super) fn included_location(
        self,
        certainty: Certainty,
        stage: Escalation,
    ) -> PredicateOutcome<ConvexPointLocation> {
        match self.all_constant {
            PredicateOutcome::Decided {
                value,
                certainty: contact_certainty,
                stage: contact_stage,
            } => PredicateOutcome::decided(
                if value {
                    ConvexPointLocation::Inside
                } else {
                    ConvexPointLocation::Boundary
                },
                max_certainty(certainty, contact_certainty),
                max_stage(stage, contact_stage),
            ),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        }
    }
}

/// Convex carrier examples, explicit degenerate cases and policy uncertainty.
#[cfg(test)]
mod tests {
    use super::*;
    use hyperreal::Real;

    /// Allows terminal decisions while rational examples can remain certified.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Require the expected location and reject any terminal approximation
    /// on these integer inputs, even under an approximation-permitted policy.
    #[track_caller]
    fn assert_location(
        result: PredicateOutcome<ConvexPointLocation>,
        expected: ConvexPointLocation,
    ) {
        assert!(
            matches!(result, PredicateOutcome::Decided {
            value,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } if value == expected),
            "expected {expected:?}, got {result:?}"
        );
    }

    /// Constructs an exact integer planar fixture.
    fn p2(x: i32, y: i32) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Constructs an exact integer spatial fixture.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Retains the proved unit-circle identity before returning a separate
    /// angle-addition zero for strict Unknown and approximate-terminal controls.
    fn terminal_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    #[test]
    /// Checks square interior, edge boundary and exterior location values.
    fn convex_polygon2_classifier_composes_edge_halfspaces() {
        let square = vec![p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];

        assert_location(
            crate::classify_point_convex_polygon2(&square, &p2(2, 2), APPROX),
            ConvexPointLocation::Inside,
        );
        assert_location(
            crate::classify_point_convex_polygon2(&square, &p2(4, 2), APPROX),
            ConvexPointLocation::Boundary,
        );
        assert_location(
            crate::classify_point_convex_polygon2(&square, &p2(5, 2), APPROX),
            ConvexPointLocation::Outside,
        );
    }

    #[test]
    /// Checks empty/collinear carriers, clockwise order and area/edge uncertainty.
    /// The approximate query asserts qualification, not a particular location.
    fn convex_polygon2_handles_degenerate_clockwise_and_undecided_inputs() {
        assert_location(
            crate::classify_point_convex_polygon2(&[], &p2(0, 0), APPROX),
            ConvexPointLocation::Degenerate,
        );
        assert_location(
            crate::classify_point_convex_polygon2(
                &[p2(0, 0), p2(1, 1), p2(2, 2)],
                &p2(1, 1),
                APPROX,
            ),
            ConvexPointLocation::Degenerate,
        );

        let clockwise = [p2(0, 0), p2(0, 4), p2(4, 4), p2(4, 0)];
        assert_location(
            crate::classify_point_convex_polygon2(&clockwise, &p2(2, 2), APPROX),
            ConvexPointLocation::Inside,
        );
        assert_location(
            crate::classify_point_convex_polygon2(&clockwise, &p2(0, 2), APPROX),
            ConvexPointLocation::Boundary,
        );

        let unknown_area = [
            p2(0, 0),
            p2(1, 0),
            Point2::new(Real::from(0), terminal_zero()),
        ];
        assert!(matches!(
            crate::classify_point_convex_polygon2(
                &unknown_area,
                &p2(0, 0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let exact_square = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
        let uncertain_point = Point2::new(Real::from(2), terminal_zero());
        assert!(matches!(
            crate::classify_point_convex_polygon2(
                &exact_square,
                &uncertain_point,
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::classify_point_convex_polygon2(&exact_square, &uncertain_point, APPROX),
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                ..
            }
        ));
    }

    #[test]
    /// Checks cube interior, face boundary and exterior using outward plane normals.
    fn convex_planes3_classifier_uses_below_as_inside() {
        let planes = vec![
            Plane3::new(p3(-1, 0, 0), Real::from(0)),
            Plane3::new(p3(1, 0, 0), Real::from(-4)),
            Plane3::new(p3(0, -1, 0), Real::from(0)),
            Plane3::new(p3(0, 1, 0), Real::from(-4)),
            Plane3::new(p3(0, 0, -1), Real::from(0)),
            Plane3::new(p3(0, 0, 1), Real::from(-4)),
        ];

        assert_location(
            crate::classify_point_convex_planes3(&planes, &p3(2, 2, 2), APPROX),
            ConvexPointLocation::Inside,
        );
        assert_location(
            crate::classify_point_convex_planes3(&planes, &p3(4, 2, 2), APPROX),
            ConvexPointLocation::Boundary,
        );
        assert_location(
            crate::classify_point_convex_planes3(&planes, &p3(5, 2, 2), APPROX),
            ConvexPointLocation::Outside,
        );
    }

    #[test]
    /// Checks the empty-list convention, a constant unresolved constraint,
    /// approximate qualification and selected receipt-rank joins.
    fn convex_planes3_handles_empty_and_undecided_carriers() {
        assert_location(
            crate::classify_point_convex_planes3(&[], &p3(0, 0, 0), APPROX),
            ConvexPointLocation::Degenerate,
        );

        let plane = Plane3::new(p3(0, 0, 0), terminal_zero());
        assert!(matches!(
            crate::classify_point_convex_planes3(
                core::slice::from_ref(&plane),
                &p3(0, 0, 0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::classify_point_convex_planes3(&[plane], &p3(0, 0, 0), APPROX),
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                ..
            }
        ));

        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
        assert_eq!(
            max_stage(Escalation::Structural, Escalation::Filter),
            Escalation::Filter
        );
        assert_eq!(
            max_stage(Escalation::Exact, Escalation::Undecided),
            Escalation::Undecided
        );
    }

    /// Appending the first vertex adds no supporting line through the center.
    #[test]
    fn repeated_vertices_preserve_square_locations() {
        let mut square = vec![p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4), p2(0, 0)];
        for _ in 0..2 {
            for policy in [PredicatePolicy::STRICT, APPROX] {
                for (point, expected) in [
                    (p2(2, 2), ConvexPointLocation::Inside),
                    (p2(0, 2), ConvexPointLocation::Boundary),
                    (p2(4, 4), ConvexPointLocation::Boundary),
                    (p2(2, -1), ConvexPointLocation::Outside),
                ] {
                    assert!(
                        matches!(
                            crate::classify_point_convex_polygon2(&square, &point, policy),
                            PredicateOutcome::Decided {
                                value,
                                certainty: Certainty::Exact | Certainty::Filtered,
                                ..
                            } if value == expected
                        ),
                        "{point:?} {policy:?}"
                    );
                }
            }
            square.reverse();
            square.insert(2, square[1].clone());
        }
    }

    /// A vacuous inequality cannot turn the interior of x <= 4 into a face.
    #[test]
    fn constant_constraints_have_no_boundary() {
        let mut planes = [
            Plane3::new(Point3::origin(), Real::zero()),
            Plane3::new(p3(1, 0, 0), Real::from(-4)),
        ];
        for _ in 0..2 {
            for policy in [PredicatePolicy::STRICT, APPROX] {
                for (x, expected) in [
                    (2, ConvexPointLocation::Inside),
                    (4, ConvexPointLocation::Boundary),
                    (5, ConvexPointLocation::Outside),
                ] {
                    assert!(
                        matches!(
                            crate::classify_point_convex_planes3(&planes, &p3(x, 0, 0), policy),
                            PredicateOutcome::Decided {
                                value,
                                certainty: Certainty::Exact | Certainty::Filtered,
                                ..
                            } if value == expected
                        ),
                        "{x} {policy:?}"
                    );
                }
                for (offset, expected) in [
                    (-1, ConvexPointLocation::Inside),
                    (0, ConvexPointLocation::Inside),
                    (1, ConvexPointLocation::Outside),
                ] {
                    let constant = Plane3::new(Point3::origin(), Real::from(offset));
                    assert_location(
                        crate::classify_point_convex_planes3(
                            &[constant],
                            &Point3::origin(),
                            policy,
                        ),
                        expected,
                    );
                }
            }
            planes.reverse();
        }
    }

    /// The plane expression at the origin vanishes for every normal. Only a
    /// nonzero normal makes this equality evidence of boundary membership.
    #[test]
    fn boundary_needs_a_nonconstant_constraint() {
        let uncertain = Plane3::new(
            Point3::new(terminal_zero(), Real::zero(), Real::zero()),
            Real::zero(),
        );
        let locate = |planes: &[Plane3], policy| {
            crate::classify_point_convex_planes3(planes, &Point3::origin(), policy)
        };
        let single = core::slice::from_ref(&uncertain);
        for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
            let result = locate(single, policy);
            if policy == APPROX {
                assert!(
                    matches!(
                        result,
                        PredicateOutcome::Decided {
                            value: ConvexPointLocation::Inside,
                            certainty: Certainty::Approximate,
                            ..
                        }
                    ),
                    "{result:?}"
                );
            } else {
                assert!(
                    matches!(result, PredicateOutcome::Unknown { .. }),
                    "{result:?}"
                );
            }
        }
        let tiny = Plane3::new(
            Point3::new(
                Real::zero(),
                crate::test_support::exact_normal_positive(),
                Real::zero(),
            ),
            Real::zero(),
        );
        let outside = Plane3::new(Point3::origin(), Real::one());
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (plane, expected) in [
                (tiny.clone(), ConvexPointLocation::Boundary),
                (outside.clone(), ConvexPointLocation::Outside),
            ] {
                let result = locate(&[uncertain.clone(), plane], policy);
                assert!(
                    matches!(result, PredicateOutcome::Decided {
                    value,
                    certainty: Certainty::Exact | Certainty::Filtered,
                    ..
                } if value == expected),
                    "{result:?}"
                );
            }
        }
    }

    /// Only a zero turn calls for an equality check. At a corner the first
    /// nonconstant incident edge suffices, even with a closing duplicate.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn only_unresolved_boundary_contacts_need_endpoint_checks() {
        let closed = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4), p2(0, 0)];
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (ring, query, checks, location) in [
                (&closed[..4], p2(2, 2), 0, ConvexPointLocation::Inside),
                (&closed[..], p2(2, 2), 1, ConvexPointLocation::Inside),
                (&closed[..], p2(0, 0), 1, ConvexPointLocation::Boundary),
            ] {
                hyperreal::dispatch_trace::reset();
                let outcome = hyperreal::dispatch_trace::with_recording(|| {
                    crate::classify_point_convex_polygon2(ring, &query, policy)
                });
                let trace = hyperreal::dispatch_trace::take_trace();
                assert_location(outcome, location);
                assert_eq!(trace.operation_count("hyperlimit", "point2_equal"), checks);
            }
        }
    }
}
