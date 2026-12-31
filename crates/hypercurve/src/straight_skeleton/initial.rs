//! Prepare an initial wavefront in source order. All rows are private to
//! the attempt until complete. The adjacency maps still use BTreeMap.

use super::*;
use crate::policy::check_curve_work;
use crate::storage::{require_slots, workspace};

impl Contour2 {
    /// Compute each unit inward normal or signed radius once for this
    /// orientation. A failed construction discards all earlier supports.
    pub(super) fn skeleton_supports(
        &self,
        orientation: RealSign,
    ) -> CurveResult<Vec<ShapePreservingSupport2>> {
        let mut supports = require_slots(workspace(self.segments().len()))?;
        for segment in self.segments() {
            require_slots(crate::policy::poll_work())?;
            supports.push(shape_preserving_support(segment, orientation)?);
        }
        Ok(supports)
    }
}

/// Attach source identities to the initial support equations. Move owned
/// equations when only the records will be used by subsequent predictions.
pub(super) fn source_records(
    supports: impl ExactSizeIterator<Item = ShapePreservingSupport2>,
) -> CurveResult<Vec<ShapePreservingSupportRecord2>> {
    let mut records = require_slots(workspace(supports.len()))?;
    for (source_edge, geometry) in supports.enumerate() {
        check_curve_work()?;
        records.push(ShapePreservingSupportRecord2 {
            geometry,
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
        });
    }
    Ok(records)
}

/// Seed one graph node at time zero for each directed edge start.
/// Indices must agree with the corresponding support and adjacency rows.
pub(super) fn source_nodes<'a>(
    points: impl ExactSizeIterator<Item = &'a Point2>,
) -> CurveResult<Vec<StraightSkeletonNode2>> {
    let mut nodes = require_slots(workspace(points.len()))?;
    for (source_vertex, point) in points.enumerate() {
        check_curve_work()?;
        nodes.push(StraightSkeletonNode2 {
            point: point.clone(),
            time: Real::zero(),
            kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
        });
    }
    Ok(nodes)
}

/// Join each support to its predecessor in a nonempty source cycle.
/// The junction starts at the node of the outgoing edge. No branch
/// selector has yet been generated. Only the index row is fallible here.
pub(super) fn source_cycle(count: usize) -> CurveResult<ActiveShapePreservingCycle2> {
    let mut supports = require_slots(workspace(count))?;
    check_curve_work()?;
    supports.extend(0..count);
    let pair_start = (0..count)
        .map(|right| (((right + count - 1) % count, right), right))
        .collect();
    Ok(ActiveShapePreservingCycle2 {
        supports,
        pair_start,
        pair_branch: BTreeMap::new(),
    })
}

/// Gather a contact candidate in the caller's pair and target order.
/// Each index must refer to an existing support. Reserve the three slots
/// before cloning any of the exact equations.
pub(super) fn support_triple(
    supports: &[ShapePreservingSupport2],
    indices: [usize; 3],
) -> CurveResult<Vec<ShapePreservingSupport2>> {
    let mut triple = require_slots(workspace(indices.len()))?;
    for index in indices {
        triple.push(supports[index].clone());
    }
    Ok(triple)
}
