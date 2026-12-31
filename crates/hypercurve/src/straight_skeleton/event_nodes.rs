//! Identity and source-edge provenance of straight-skeleton graph events.

use super::*;

/// Compare absolute wavefront time and position. Separation in either rules out
/// identity even when the other comparison is undecided under the caller's policy.
pub(super) fn same_event_location(
    first_point: &Point2,
    first_time: &Real,
    point: &Point2,
    time: &Real,
    policy: &CurveContext,
) -> Result<bool, StraightSkeletonBlocker2> {
    let time_order = if first_time == time {
        Some(Ordering::Equal)
    } else {
        compare_reals(first_time, time, policy)
    };
    if matches!(time_order, Some(Ordering::Greater | Ordering::Less)) {
        return Ok(false);
    }
    match (
        time_order,
        crate::segment::points_equal(first_point, point, policy),
    ) {
        (_, Some(false)) => Ok(false),
        (Some(Ordering::Equal), Some(true)) => Ok(true),
        (None, _) => Err(StraightSkeletonBlocker2::UncertainEventOrdering),
        _ => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
    }
}

/// Find a matching node among the supplied indices. A distinct time or position
/// suffices to exclude a node. An undecided comparison blocks insertion unless a
/// later candidate establishes the identity in this graph of distinct events.
pub(super) fn find_event_node(
    nodes: &[StraightSkeletonNode2],
    indices: impl IntoIterator<Item = usize>,
    point: &Point2,
    time: &Real,
    policy: &CurveContext,
) -> Result<Option<usize>, StraightSkeletonBlocker2> {
    find_event_location(
        indices
            .into_iter()
            .map(|index| (index, &nodes[index].point, &nodes[index].time)),
        point,
        time,
        policy,
    )
}

/// Return the index of a matching graph node or pending event cluster. Every
/// candidate not excluded by its supports must be separated before reporting absence.
pub(super) fn find_event_location<'a>(
    candidates: impl IntoIterator<Item = (usize, &'a Point2, &'a Real)>,
    point: &Point2,
    time: &Real,
    policy: &CurveContext,
) -> Result<Option<usize>, StraightSkeletonBlocker2> {
    let mut unresolved = None;
    for (index, candidate_point, candidate_time) in candidates {
        match same_event_location(candidate_point, candidate_time, point, time, policy) {
            Ok(true) => return Ok(Some(index)),
            Ok(false) => {}
            Err(blocker) => unresolved = Some(blocker),
        }
    }
    unresolved.map_or(Ok(None), Err)
}

/// Merge evidence at an equal space-time point. The graph stays intact on
/// uncertain identity, incompatible topology or refused storage.
pub(super) fn recorded_shape_preserving_event_node(
    nodes: &mut Vec<StraightSkeletonNode2>,
    point: Point2,
    time: Real,
    kind: StraightSkeletonNodeKind2,
    policy: &CurveContext,
) -> CurveResult<Result<usize, StraightSkeletonBlocker2>> {
    match find_event_node(nodes, 0..nodes.len(), &point, &time, policy) {
        Err(blocker) => Ok(Err(blocker)),
        Ok(Some(index)) => {
            Ok(merge_straight_skeleton_node_kind(&mut nodes[index].kind, kind)?.map(|()| index))
        }
        Ok(None) => {
            let index = nodes.len();
            require_slots(storage::push(
                nodes,
                StraightSkeletonNode2 { point, time, kind },
            ))?;
            Ok(Ok(index))
        }
    }
}

/// Extend a line collapse run once per source edge. Repeated reports need
/// no spare capacity. A refused append preserves the previous sorted list.
pub(super) fn merge_collapsed_edge(
    nodes: &mut [StraightSkeletonNode2],
    node: usize,
    collapsed: usize,
) -> CurveResult<()> {
    if let StraightSkeletonNodeKind2::EdgeEvent {
        collapsed_source_edges,
    } = &mut nodes[node].kind
        && !collapsed_source_edges.contains(&collapsed)
    {
        require_slots(storage::push(collapsed_source_edges, collapsed))?;
        collapsed_source_edges.sort_unstable();
    }
    Ok(())
}

/// Merge an equal event within this simultaneous group. For a new event
/// reserve both rows before publishing either the node or its group index.
pub(super) fn event_node(
    nodes: &mut Vec<StraightSkeletonNode2>,
    event_nodes: &mut Vec<usize>,
    point: Point2,
    time: Real,
    collapsed_source_edge: usize,
    policy: &CurveContext,
) -> CurveResult<Result<usize, StraightSkeletonBlocker2>> {
    match find_event_node(nodes, event_nodes.iter().copied(), &point, &time, policy) {
        Err(blocker) => return Ok(Err(blocker)),
        Ok(Some(index)) => {
            merge_collapsed_edge(nodes, index, collapsed_source_edge)?;
            return Ok(Ok(index));
        }
        Ok(None) => {}
    }
    let index = nodes.len();
    let collapsed_source_edges = require_slots(storage::singleton(collapsed_source_edge))?;
    require_slots(storage::reserve_for_append(event_nodes, 1))?;
    require_slots(storage::push(
        nodes,
        StraightSkeletonNode2 {
            point,
            time,
            kind: StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges,
            },
        },
    ))?;
    event_nodes.push(index);
    Ok(Ok(index))
}

/// Materialize a terminal vertex at the specified time. Accumulate support
/// incidence from earlier cycles and retain every recorded transition.
/// On refusal the graph still contains the original incidence.
pub(super) fn terminal_vertex_node(
    nodes: &mut Vec<StraightSkeletonNode2>,
    point: Point2,
    time: &Real,
    incident_source_edges: Vec<usize>,
    policy: &CurveContext,
) -> CurveResult<Result<usize, StraightSkeletonBlocker2>> {
    let index = match find_event_node(nodes, 0..nodes.len(), &point, time, policy) {
        Err(blocker) => return Ok(Err(blocker)),
        Ok(Some(index)) => index,
        Ok(None) => {
            let index = nodes.len();
            require_slots(storage::push(
                nodes,
                StraightSkeletonNode2 {
                    point,
                    time: time.clone(),
                    kind: StraightSkeletonNodeKind2::VertexEvent {
                        incident_source_edges,
                        collapsed_source_edges: Vec::new(),
                    },
                },
            ))?;
            return Ok(Ok(index));
        }
    };
    let kind = &mut nodes[index].kind;
    if let StraightSkeletonNodeKind2::EdgeEvent {
        collapsed_source_edges,
    } = kind
    {
        *kind = StraightSkeletonNodeKind2::VertexEvent {
            incident_source_edges,
            collapsed_source_edges: std::mem::take(collapsed_source_edges),
        };
        return Ok(Ok(index));
    }
    Ok(merge_straight_skeleton_node_kind(
        kind,
        StraightSkeletonNodeKind2::VertexEvent {
            incident_source_edges,
            collapsed_source_edges: Vec::new(),
        },
    )?
    .map(|()| index))
}

/// Test whether any simultaneous candidate has this position. A known match settles
/// membership even after an inconclusive comparison. Absence requires separation
/// from every candidate selected by the caller's support or provenance filter.
pub(super) fn contains_event_point<'a>(
    candidates: impl IntoIterator<Item = &'a Point2>,
    point: &Point2,
    policy: &CurveContext,
) -> Result<bool, StraightSkeletonBlocker2> {
    let mut separated = Ok(false);
    for candidate in candidates {
        match crate::segment::points_equal(candidate, point, policy) {
            Some(true) => return Ok(true),
            Some(false) => {}
            None => separated = Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
        }
    }
    separated
}

#[cfg(test)]
mod tests;
