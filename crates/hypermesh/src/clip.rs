//! Clip an ordered convex polygon by oriented half-spaces, preserving the
//! support plane and reconstructing the edge cycles of any split pieces.

use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{HypermeshResult, reserved};
use crate::geometry::{Aabb, Classification, Plane};
use crate::polygon::ConvexPolygon;
use crate::predicate::classify_homogeneous_plane_form_decision;

/// Result side from clipping a polygon against a plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ClipSide {
    /// The negative output holds the input, including wholly coplanar or short cycles.
    Left,
    /// A positive vertex and no negative vertex put the input in the positive output.
    Right,
    /// Both strict signs occur and the outputs carry separate edge cycles.
    Both,
}

/// Polygon clipping result.
#[derive(Clone, Debug, PartialEq)]
pub struct ClipResult {
    /// Polygon in the closed negative half-space, empty for a right-only result.
    pub left: ConvexPolygon,
    /// Polygon in the closed positive half-space, empty for a left-only result.
    pub right: ConvexPolygon,
    /// Which side was produced.
    pub side: ClipSide,
}

/// Edge supports emitted by one boundary segment into a split piece.
#[derive(Clone, Copy)]
pub(crate) enum ClippedEdge {
    /// No positive-length part of this segment or closing cut is emitted.
    Omit,
    /// Retain a portion or all of the source support.
    Source,
    /// Start the closing cut at an existing on-plane corner.
    Cut,
    /// Retain up to the crossing and continue along the closing cut.
    SourceThenCut,
}

impl ClippedEdge {
    /// Does the source segment contribute a boundary interval?
    pub(crate) fn keeps_source(self) -> bool {
        matches!(self, Self::Source | Self::SourceThenCut)
    }

    /// Is a closing support inserted after the retained source portion?
    pub(crate) fn adds_cut(self) -> bool {
        matches!(self, Self::Cut | Self::SourceThenCut)
    }
}

/// Select supports for the negative and positive pieces of a straddling
/// convex cycle. A segment touching a piece at just one endpoint contributes
/// no source edge to that piece. Preserve traversal order at strict crossings.
pub(crate) fn split_segment(
    start: Classification,
    end: Classification,
) -> (ClippedEdge, ClippedEdge) {
    use Classification::{Negative, On, Positive};
    use ClippedEdge::{Cut, Omit, Source, SourceThenCut};
    match (start, end) {
        (Negative, Positive) => (SourceThenCut, Source),
        (Positive, Negative) => (Source, SourceThenCut),
        (On, Positive) => (Cut, Source),
        (Positive, On) => (Omit, SourceThenCut),
        (Positive, Positive) => (Omit, Source),
        (Negative | On, Negative | On) => (Source, Omit),
    }
}

/// Count the actual emitted supports on each side before reserving the split
/// buffers. This visits the closing segment as well. Each nonzero-sized input
/// row contributes at most two supports per side, so row counts fit `usize`;
/// the larger plane and identity layouts are checked by their reservations.
pub(crate) fn split_edge_counts(signs: &[Classification]) -> [usize; 2] {
    let mut counts = [0, 0];
    if let Some(&last) = signs.last() {
        let mut start = last;
        for &end in signs {
            let (negative, positive) = split_segment(start, end);
            for (count, piece) in counts.iter_mut().zip([negative, positive]) {
                *count += usize::from(piece.keeps_source()) + usize::from(piece.adds_cut());
            }
            start = end;
        }
    }
    counts
}

/// Classify the ordered corners of a convex polygon against a plane.
/// The polygon's consistent traversal gives each strict corner positive
/// homogeneous weight. A selected straight corner uses unit weight, so
/// the homogeneous signs give affine sides without division.
/// A wholly coplanar polygon goes to the left output. A split invalidates
/// the source vertex and bounds caches on both fragments. An authored
/// subdivision point remains attached to each surviving incident interval.
/// Required undecided signs are errors. Successful classifications share one
/// operation-local certainty receipt. Reservations for the classifications,
/// emitted edge cycles and copied winding rows propagate their native failure.
pub fn clip_polygon(
    context: &MeshContext,
    poly: &ConvexPolygon,
    split_plane: &Plane,
) -> HypermeshResult<MeshOutcome<ClipResult>> {
    let decisions = DecisionContext::new(context);
    let result = clip_polygon_decision(&decisions, poly, split_plane)?;
    Ok(decisions.finish(result))
}

/// Preserve the untouched polygon on one-sided input, or walk cyclic edge
/// transitions and add opposite orientations of the clipping support.
pub(crate) fn clip_polygon_decision(
    decisions: &DecisionContext,
    poly: &ConvexPolygon,
    split_plane: &Plane,
) -> HypermeshResult<ClipResult> {
    let n = poly.vertex_count();
    if n < 3 {
        return Ok(ClipResult {
            left: poly.clone(),
            right: ConvexPolygon::empty(),
            side: ClipSide::Left,
        });
    }

    let mut classifications = reserved(n, "polygon clip classifications")?;
    let mut has_pos = false;
    let mut has_neg = false;
    for index in 0..n {
        let classification =
            classify_homogeneous_plane_form_decision(decisions, &poly.vertex(index), split_plane)?;
        has_pos |= classification == Classification::Positive;
        has_neg |= classification == Classification::Negative;
        classifications.push(classification);
    }

    if !has_pos {
        return Ok(ClipResult {
            left: poly.clone(),
            right: ConvexPolygon::empty(),
            side: ClipSide::Left,
        });
    }
    if !has_neg {
        return Ok(ClipResult {
            left: ConvexPolygon::empty(),
            right: poly.clone(),
            side: ClipSide::Right,
        });
    }

    let q_inv = split_plane.inverted();
    let [left_count, right_count] = split_edge_counts(&classifications);
    let mut left_edges = reserved(left_count, "polygon clip negative edges")?;
    let mut right_edges = reserved(right_count, "polygon clip positive edges")?;
    let corner = poly.selected_corner();
    let mut left_corner = None;
    let mut right_corner = None;

    for index in 0..n {
        let next = (index + 1) % n;
        let segment = &poly.edge_planes()[next];
        let (negative, positive) = split_segment(classifications[index], classifications[next]);
        for (piece, edges, closing_plane, outside, retained) in [
            (
                negative,
                &mut left_edges,
                split_plane,
                Classification::Positive,
                &mut left_corner,
            ),
            (
                positive,
                &mut right_edges,
                &q_inv,
                Classification::Negative,
                &mut right_corner,
            ),
        ] {
            if piece.keeps_source() {
                // A retained source interval transports either endpoint that
                // lies in this closed half-space. The edge after its end can
                // be the closing cut or the first edge across the cyclic seam.
                if let Some((outgoing, point)) = corner {
                    if next == outgoing && classifications[index] != outside {
                        *retained = Some((edges.len(), point));
                    } else if (next + 1) % n == outgoing && classifications[next] != outside {
                        *retained = Some((edges.len() + 1, point));
                    }
                }
                edges.push(segment.clone());
            }
            if piece.adds_cut() {
                edges.push(closing_plane.clone());
            }
        }
    }

    let left = poly.clipped_fragment(left_edges, left_corner)?;
    let right = poly.clipped_fragment(right_edges, right_corner)?;

    Ok(ClipResult {
        left,
        right,
        side: ClipSide::Both,
    })
}

/// Clip against the six faces of an ordered, closed box. A polygon on a box
/// face survives that face’s test. A disjoint polygon has an empty edge cycle.
/// Endpoint order is checked even for an empty polygon. The receipt includes
/// endpoint comparisons and vertex classifications under the supplied policy.
pub fn clip_polygon_to_aabb(
    context: &MeshContext,
    poly: &ConvexPolygon,
    aabb: &Aabb,
) -> HypermeshResult<MeshOutcome<ConvexPolygon>> {
    let decisions = DecisionContext::new(context);
    crate::geometry::validate_bounds_order(&decisions, [(&aabb.min, &aabb.max)])?;
    let polygon = clip_polygon_to_aabb_decision(&decisions, poly, aabb)?;
    Ok(decisions.finish(polygon))
}

/// Apply lower and upper axis cuts in xyz order, stopping on an empty cycle.
pub(crate) fn clip_polygon_to_aabb_decision(
    decisions: &DecisionContext,
    poly: &ConvexPolygon,
    aabb: &Aabb,
) -> HypermeshResult<ConvexPolygon> {
    let mut current = poly.clone();

    for axis in 0..3 {
        if current.edge_planes().is_empty() {
            break;
        }

        let min_plane =
            Plane::axis_aligned(axis, crate::geometry::axis_ref(&aabb.min, axis).clone());
        if !polygon_lies_on_plane(decisions, &current, &min_plane)? {
            let min_clip = clip_polygon_decision(decisions, &current, &min_plane)?;
            current = match min_clip.side {
                ClipSide::Left => {
                    let mut empty = current;
                    empty.clear_edge_planes();
                    empty
                }
                ClipSide::Right => current,
                ClipSide::Both => min_clip.right,
            };
        }

        if current.edge_planes().is_empty() {
            break;
        }

        let max_plane =
            Plane::axis_aligned(axis, crate::geometry::axis_ref(&aabb.max, axis).clone());
        if !polygon_lies_on_plane(decisions, &current, &max_plane)? {
            let max_clip = clip_polygon_decision(decisions, &current, &max_plane)?;
            current = match max_clip.side {
                ClipSide::Right => {
                    let mut empty = current;
                    empty.clear_edge_planes();
                    empty
                }
                ClipSide::Left => current,
                ClipSide::Both => max_clip.left,
            };
        }
    }

    Ok(current)
}

/// Return false on the first off-plane vertex and propagate an undecided sign.
fn polygon_lies_on_plane(
    decisions: &DecisionContext,
    poly: &ConvexPolygon,
    plane: &Plane,
) -> HypermeshResult<bool> {
    for index in 0..poly.vertex_count() {
        if classify_homogeneous_plane_form_decision(decisions, &poly.vertex(index), plane)?
            != Classification::On
        {
            return Ok(false);
        }
    }
    Ok(true)
}

#[cfg(test)]
/// Regression fixtures for contact with closed box faces.
mod tests {
    use hyperlattice::{Point3, Real};

    use super::clip_polygon_to_aabb_decision;
    use crate::geometry::Aabb;
    use crate::test_support::{approximate_convex_triangle, approximate_decisions};

    /// Exact Cartesian fixture coordinates.
    fn p(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Both x-aligned box faces retain the complete triangle on their boundary.
    fn clip_polygon_to_aabb_preserves_closed_boundary_faces() {
        let bounds = Aabb::new(p(0, -2, -2), p(2, 2, 2));
        for x in [0, 2] {
            let polygon =
                approximate_convex_triangle(&p(x, -1, -1), &p(x, 1, -1), &p(x, 0, 1), 0, 0);

            let clipped =
                clip_polygon_to_aabb_decision(&approximate_decisions(), &polygon, &bounds).unwrap();

            assert_eq!(clipped, polygon);
        }
    }
}
