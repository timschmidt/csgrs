//! Shared source fixtures and exact wavefront regression tests.

mod admission;
mod carriers;
mod circular_edges;
mod contacts;
mod polygons;
mod simultaneous;
mod splices;
mod trajectories;
mod workspaces;

use super::*;
use crate::test_support::scalar as r;
use crate::{CircularArc2, LineSeg2, Segment2};

/// Join consecutive integer vertices by exact line segments and close the ring back to its
/// first vertex.
fn contour(points: &[(i32, i32)]) -> Contour2 {
    let points = points
        .iter()
        .map(|(x, y)| Point2::new(r(*x), r(*y)))
        .collect::<Vec<_>>();
    let segments = (0..points.len())
        .map(|index| {
            Segment2::Line(
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .unwrap(),
            )
        })
        .collect();
    Contour2::try_new(segments).unwrap()
}

/// Attach the authored index used in circle-lifetime diagnostics.
fn source_support(
    source_edge: usize,
    geometry: ShapePreservingSupport2,
) -> ShapePreservingSupportRecord2 {
    ShapePreservingSupportRecord2 {
        geometry,
        provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
    }
}

/// Assign each source edge its initial moving support and each junction a time-zero node. Seed
/// the live cycle with those source indices and no branch selections.
fn initial_shape_preserving_state(
    contour: &Contour2,
    orientation: RealSign,
) -> (
    Vec<ShapePreservingSupportRecord2>,
    Vec<StraightSkeletonNode2>,
    ActiveShapePreservingCycle2,
) {
    let records = contour
        .segments()
        .iter()
        .enumerate()
        .map(|(source_edge, segment)| {
            source_support(
                source_edge,
                shape_preserving_support(segment, orientation).unwrap(),
            )
        })
        .collect::<Vec<_>>();
    let nodes = contour
        .segments()
        .iter()
        .enumerate()
        .map(|(source_vertex, segment)| StraightSkeletonNode2 {
            point: segment.start().clone(),
            time: Real::zero(),
            kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
        })
        .collect::<Vec<_>>();
    let count = records.len();
    let active = ActiveShapePreservingCycle2 {
        supports: (0..count).collect(),
        pair_start: (0..count)
            .map(|right| (((right + count - 1) % count, right), right))
            .collect(),
        pair_branch: BTreeMap::new(),
    };
    (records, nodes, active)
}
