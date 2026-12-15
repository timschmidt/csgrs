//! Closed orthogonal obstacles for rectangular meanders. Share the pad
//! predicates for nonzero axial edges and point membership. A route blocks
//! on any boundary contact, so no exterior distance minimum is required.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicatePolicy, SegmentIntersection, classify_segment_intersection_with_facts,
    compare_reals,
};
use hyperreal::Real;

use crate::pcb::{BoardContourError, validate_simple_polygon_edges};
use crate::pcb_orthogonal_pad::{point_inside_orthogonal_polygon, validate_orthogonal_edges};
use crate::pcb_shared::{polygon_edges, polygon_signed_area_twice};
use crate::routing::MeanderError;
use crate::segment::LinePathSegment;

/// Accept either winding of a simple rectilinear loop with implicit closure.
/// Check area before edge shape, then test all nonadjacent edge pairs for
/// disjointness. Validation takes quadratic pair work and linear edge storage.
/// Callers require certified decisions, including under the permissive policy.
pub(super) fn validate_orthogonal_keepout_vertices(
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<(), MeanderError> {
    if vertices.len() < 4 {
        return Err(MeanderError::InvalidObstaclePolygon);
    }
    match compare_reals(&polygon_signed_area_twice(vertices), &Real::zero(), policy).value() {
        Some(Ordering::Less | Ordering::Greater) => {}
        Some(Ordering::Equal) => return Err(MeanderError::InvalidObstaclePolygon),
        None => return Err(MeanderError::ObstacleDecisionUnknown),
    }
    validate_orthogonal_edges(vertices, policy)
        .and_then(|()| validate_simple_polygon_edges(vertices, policy))
        .map_err(|error| match error {
            BoardContourError::UnknownOrientation => MeanderError::ObstacleDecisionUnknown,
            _ => MeanderError::InvalidObstaclePolygon,
        })
}

/// Test a closed segment against an admitted loop, including a point
/// segment or a diagonal retained at zero extension. Endpoint containment
/// covers a segment wholly inside. Two exterior endpoints still require
/// edge tests for crossings, vertex contacts and overlaps. Stop at the
/// first hit or undecided predicate.
pub(super) fn segment_intersects_orthogonal_keepout(
    segment: &LinePathSegment,
    vertices: &[Point2],
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    let contains = |point| {
        point_inside_orthogonal_polygon(point, vertices, policy)
            .ok_or(MeanderError::ObstacleDecisionUnknown)
    };
    if contains(segment.start())? || contains(segment.end())? {
        return Ok(true);
    }
    for edge in polygon_edges(vertices, policy).ok_or(MeanderError::ObstacleDecisionUnknown)? {
        let relation = classify_segment_intersection_with_facts(
            segment.start(),
            segment.end(),
            edge.start(),
            edge.end(),
            segment.facts().segment,
            edge.facts().segment,
            policy,
        )
        .value()
        .ok_or(MeanderError::ObstacleDecisionUnknown)?;
        if !matches!(relation, SegmentIntersection::Disjoint) {
            return Ok(true);
        }
    }
    Ok(false)
}
