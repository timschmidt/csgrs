//! Projection overlap from original vertices when a terminal tie can hide an extremum.

use super::bounds_refs_overlap_decision;
use crate::context::DecisionContext;
use crate::geometry::axis_ref;
use crate::polygon::{ApproxBoundsRef, ConvexPolygon, RetainedVertexCycle};
use crate::predicate::compare_real_decision;
use crate::{HypermeshError, HypermeshResult, Point3, Real};

/// A proved coordinate box or the original vertices that still need comparisons.
pub(super) enum Extent<'a> {
    /// The six selected coordinates have admissible ordering evidence.
    Bounds(
        /// Ordered endpoint references backed by the stored primitive or query box.
        ApproxBoundsRef<'a>,
    ),
    /// Immutable source coordinates are already available in traversal order.
    Retained(
        /// The polygon's source cycle, including indexed triangles.
        &'a RetainedVertexCycle,
    ),
    /// A plane-defined cycle needed vertex reconstruction under the query policy.
    Vertices(
        /// Cartesian points reconstructed under the active query policy.
        Vec<Point3>,
    ),
}

impl<'a> Extent<'a> {
    /// Borrow existing vertex evidence or reconstruct a plane-defined cycle under policy.
    pub(super) fn polygon(
        decisions: &DecisionContext,
        polygon: &'a ConvexPolygon,
    ) -> HypermeshResult<Self> {
        match &polygon.known_vertices {
            Some(vertices) => Ok(Self::Retained(vertices)),
            None => Ok(Self::Vertices(polygon.vertices_decision(decisions)?)),
        }
    }

    /// Coordinates eligible to witness a lower or upper projection endpoint.
    fn candidates(&self, axis: usize, upper: bool) -> impl Iterator<Item = &Real> {
        let count = match self {
            Self::Bounds(_) => 1,
            Self::Retained(cycle) => cycle.len(),
            Self::Vertices(points) => points.len(),
        };
        (0..count).map(move |i| match self {
            Self::Bounds(bounds) => {
                if upper {
                    bounds.max[axis]
                } else {
                    bounds.min[axis]
                }
            }
            Self::Retained(cycle) => axis_ref(cycle.get(i).expect("validated cycle index"), axis),
            Self::Vertices(points) => axis_ref(&points[i], axis),
        })
    }

    /// Closed boxes overlap if each lower projection is at most the opposite
    /// upper projection. One pair of vertices can prove each inequality, even
    /// when the order among vertices within a polygon is undecidable.
    /// A later separating axis can resolve a failed witness search.
    /// Comparing two cycles can take their Cartesian product per direction.
    /// A terminal tie can count as contact only under the approximate policy.
    pub(super) fn overlaps(
        &self,
        decisions: &DecisionContext,
        other: &Self,
    ) -> HypermeshResult<bool> {
        if let (Self::Bounds(left), Self::Bounds(right)) = (self, other) {
            return bounds_refs_overlap_decision(decisions, *left, *right);
        }
        let mut unresolved = None;
        for axis in 0..3 {
            for (lower, upper) in [(self, other), (other, self)] {
                match lower.projection_reaches(decisions, upper, axis) {
                    Ok(false) => return Ok(false),
                    Ok(true) => {}
                    Err(error @ HypermeshError::PredicateUndecided { .. }) => {
                        unresolved = Some(error)
                    }
                    Err(error) => return Err(error),
                }
            }
        }
        unresolved.map_or(Ok(true), Err)
    }

    /// Seek any lower coordinate at most an opposing upper coordinate.
    /// Only an undecided comparison can be superseded by a later witness.
    fn projection_reaches(
        &self,
        decisions: &DecisionContext,
        upper: &Self,
        axis: usize,
    ) -> HypermeshResult<bool> {
        let mut unresolved = None;
        for left in self.candidates(axis, false) {
            for right in upper.candidates(axis, true) {
                match compare_real_decision(decisions, left, right) {
                    Ok(order) if order.is_le() => return Ok(true),
                    Ok(_) => {}
                    Err(error @ HypermeshError::PredicateUndecided { .. }) => {
                        unresolved = Some(error)
                    }
                    Err(error) => return Err(error),
                }
            }
        }
        unresolved.map_or(Ok(false), Err)
    }
}
