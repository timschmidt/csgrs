//! Shared exact predicate helpers for triangulation topology.
//!
//! These wrappers keep algorithm modules from depending directly on predicate
//! provenance details. Exact code only consumes decided signs from the
//! crate-local evaluator, while reusable segment topology is delegated to
//! `hyperlimit` so enum growth and exact overlap refinements stay centralized.

use crate::error::Result;
use crate::predicate_evaluator::PredicateEvaluator;
use crate::types::Point2;
use crate::types::{Sign, TriangleLocation};
/// Closed-segment relations used by constraint recovery and visibility checks.
pub use hyperlimit::SegmentIntersection;

/// Return the ordered turn of `(a,b,c)`, consulting admissible CDT facts when available.
/// A decision updates the evaluator's certainty, and an unresolved turn returns an error.
pub(crate) fn orient2(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    c: &Point2,
) -> Result<Sign> {
    evaluator.orient2(a, b, c)
}

/// Include the interior, edges and vertices of a nondegenerate triangle in either winding.
/// A zero triangle turn or an opposing edge gives false. An unresolved turn
/// needed for the classification propagates as a predicate error.
#[cfg(feature = "earcut")]
pub(crate) fn point_in_or_on_triangle(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    c: &Point2,
    point: &Point2,
) -> Result<bool> {
    Ok(matches!(
        evaluator.classify_point_triangle(a, b, c, point)?,
        TriangleLocation::Inside | TriangleLocation::OnEdge | TriangleLocation::OnVertex
    ))
}

/// Decide triangle containment using an orientation already consumed by the
/// same operation-local predicate evaluator. The sign must belong to this ordering
/// of `abc`. A zero sign gives false, otherwise the three edge turns locate the query.
#[cfg(feature = "cdt")]
pub(crate) fn point_in_or_on_triangle_with_orientation(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    c: &Point2,
    point: &Point2,
    orientation: Sign,
) -> Result<bool> {
    Ok(matches!(
        evaluator.classify_point_triangle_with_orientation(a, b, c, point, orientation)?,
        TriangleLocation::Inside | TriangleLocation::OnEdge | TriangleLocation::OnVertex
    ))
}

/// Include both endpoints of the segment, which may coincide. An admissible CDT
/// collinearity fact supplies the turn while Hyperlimit decides position along the line.
pub(crate) fn point_on_segment(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    point: &Point2,
) -> Result<bool> {
    // This is a direct boundary predicate, not triangulation topology. Route it
    // through hyperlimit's segment classifier so the exact interval and
    // degenerate-segment rules have a single owner.
    #[cfg(feature = "cdt")]
    if let Some(zero) = evaluator.known_zero(a, b, point) {
        // Recorded collinearity leaves only the position along the line.
        return evaluator
            .decide(
                hyperlimit::classify_point_segment_with_known_orientation(
                    a,
                    b,
                    point,
                    zero,
                    evaluator.policy(),
                ),
                "point_on_segment",
            )
            .map(hyperlimit::PointSegmentLocation::is_on_segment);
    }
    evaluator.decide(
        hyperlimit::point_on_segment(a, b, point, evaluator.policy()),
        "point_on_segment",
    )
}

/// Compare rational coordinates directly when possible, then check structural
/// identity before asking Hyperlimit for coordinate equality under the active policy.
#[inline]
pub(crate) fn points_equal(
    evaluator: &PredicateEvaluator,
    left: &Point2,
    right: &Point2,
) -> Result<bool> {
    if let (Some(left_x), Some(right_x)) =
        (left.x.exact_rational_ref(), right.x.exact_rational_ref())
    {
        if left_x != right_x {
            return Ok(false);
        }
        if let (Some(left_y), Some(right_y)) =
            (left.y.exact_rational_ref(), right.y.exact_rational_ref())
        {
            return Ok(left_y == right_y);
        }
    }
    if left == right {
        return Ok(true);
    }

    evaluator.decide(
        hyperlimit::point2_equal(left, right, evaluator.policy()),
        "point2_equal",
    )
}

/// Validate the entire cyclic traversal before a winding or membership test.
/// Keep the first invalid reference in [`crate::Error::InvalidRingIndex`].
/// The position belongs to this traversal, including repeated indices.
pub(crate) fn indexed_ring<'a>(
    vertices: &'a [Point2],
    ring: &'a [usize],
) -> Result<hyperlimit::RingView<'a>> {
    hyperlimit::RingView::indexed(vertices, ring).map_err(crate::Error::InvalidRingIndex)
}

/// Include the boundary when deciding even-odd containment of a checked walk.
/// Only a valid ring can request refinement from the evaluator.
pub(crate) fn point_in_ring_even_odd(
    evaluator: &PredicateEvaluator,
    vertices: &[Point2],
    ring: &[usize],
    point: &Point2,
) -> Result<bool> {
    // Hyperlimit owns the exact crossing-number and boundary predicates;
    // hypertri supplies only index topology.
    evaluator.decide(
        indexed_ring(vertices, ring)?.contains_even_odd(point, evaluator.policy()),
        "RingView::contains_even_odd",
    )
}

/// Classify crossing, contact, overlap, identity or disjointness of two closed segments.
/// CDT facts can establish any subset of the four turns. Hyperlimit resolves the
/// remaining turns and interval comparisons and the evaluator consumes the resulting receipt.
pub(crate) fn segment_intersection(
    evaluator: &PredicateEvaluator,
    a: &Point2,
    b: &Point2,
    c: &Point2,
    d: &Point2,
) -> Result<SegmentIntersection> {
    // Segment intersection is the canonical topological predicate for CDT edge
    // recovery and ear visibility. Keep the four-orientation classifier in
    // hyperlimit, where determinant and interval decisions are implemented.
    // Hypertri consumes only the decided combinatorial relation.
    #[cfg(feature = "cdt")]
    {
        let known = [
            evaluator.known_zero(a, b, c),
            evaluator.known_zero(a, b, d),
            evaluator.known_zero(c, d, a),
            evaluator.known_zero(c, d, b),
        ];
        if known.iter().any(Option::is_some) {
            // Recorded collinearity replaces those determinants; hyperlimit
            // evaluates the others and classifies.
            let unknown = hyperlimit::PredicateOutcome::unknown(
                hyperlimit::RefinementNeed::RealRefinement,
                hyperlimit::Escalation::Undecided,
            );
            let outcome = hyperlimit::classify_segment_intersection_with_known_orientations(
                a,
                b,
                c,
                d,
                known.map(|zero| zero.unwrap_or(unknown)),
                evaluator.policy(),
            );
            return evaluator.decide(outcome, "segment_intersection");
        }
    }
    let outcome = hyperlimit::classify_segment_intersection(a, b, c, d, evaluator.policy());
    evaluator.decide(outcome, "segment_intersection")
}

#[cfg(test)]
/// Boundary degeneracies and distinct scalar representations in topology queries.
mod tests {
    use super::*;
    use crate::context::TriangulationContext;
    use crate::types::Real;

    /// Permit terminal decisions in the predicate delegation fixtures.
    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    /// Start each fixture with a fresh certainty receipt.
    fn evaluator() -> PredicateEvaluator {
        PredicateEvaluator::new(&APPROX)
    }

    /// Construct a site whose two coordinates are exact integers.
    fn p(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Preserve the first bad traversal position even with a boundary hit and a later error.
    #[test]
    fn ring_diagnostic_keeps_the_first_invalid_reference() {
        use std::error::Error;
        let points = [p(0, 0), p(4, 0), p(0, 4)];
        let expected = hyperlimit::error::RingIndexError {
            position: 3,
            index: usize::MAX,
            vertex_count: 3,
        };
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let evaluator = PredicateEvaluator::new(&TriangulationContext::new(policy));
            let error =
                point_in_ring_even_odd(&evaluator, &points, &[0, 1, 2, usize::MAX, 3], &points[0])
                    .unwrap_err();
            assert_eq!(
                error.source().and_then(|cause| cause.downcast_ref()),
                Some(&expected)
            );
            assert!(error.to_string().contains(&expected.to_string()));
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// A boundary hit at the start cannot hide a malformed final reference.
    #[test]
    fn invalid_ring_precedes_boundary_and_refinement() {
        let points = [p(0, 0), p(4, 0), p(0, 4)];
        assert_eq!(
            point_in_ring_even_odd(&evaluator(), &points, &[0, 1, 2, 3], &points[0]),
            Err(crate::Error::InvalidRingIndex(
                hyperlimit::error::RingIndexError {
                    position: 3,
                    index: 3,
                    vertex_count: 3,
                }
            ))
        );
    }

    /// Reversing a closed segment preserves its image and the identical-segment relation.
    #[test]
    fn segment_intersection_delegates_identical_segments_to_hyperlimit() {
        assert_eq!(
            segment_intersection(&evaluator(), &p(0, 0), &p(4, 0), &p(4, 0), &p(0, 0)).unwrap(),
            SegmentIntersection::Identical
        );
    }

    /// A segment collapsed to one site contains exactly that site.
    #[test]
    fn point_on_segment_delegates_degenerate_segments_to_hyperlimit() {
        assert!(point_on_segment(&evaluator(), &p(2, 3), &p(2, 3), &p(2, 3)).unwrap());
        assert!(!point_on_segment(&evaluator(), &p(2, 3), &p(2, 3), &p(2, 4)).unwrap());
    }

    /// Require equal coordinates for commuted sums with distinct representations.
    #[test]
    fn point_equality_uses_numeric_not_representation_equality() {
        let left = Point2::new(Real::pi() + Real::e(), Real::zero());
        let right = Point2::new(Real::e() + Real::pi(), Real::zero());

        assert_ne!(left, right);
        assert_eq!(points_equal(&evaluator(), &left, &right), Ok(true));
    }

    /// Accept an opaque coordinate shared by both operands.
    #[test]
    fn point_equality_short_circuits_identical_opaque_representations() {
        let point = Point2::new(Real::e().sin(), Real::zero());

        assert_eq!(points_equal(&evaluator(), &point, &point), Ok(true));
    }
}
