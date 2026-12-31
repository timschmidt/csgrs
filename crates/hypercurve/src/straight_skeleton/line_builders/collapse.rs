//! One simultaneous group of line collapses. Each live edge belongs to
//! exactly one cycle position, even when a split copied a support into
//! two children. The old cyclic order determines all new start nodes.

use super::*;

/// Disposition of one position while recording the event arcs.
#[derive(Clone, Copy, Default)]
enum EdgeState {
    /// Keep the supporting edge, possibly with a new incoming junction.
    #[default]
    Live,
    /// A collision is scheduled here but its node has yet to be recorded.
    Pending,
    /// The endpoints of this edge meet at the given graph node.
    Collapsed(
        /// Index in the evolving skeleton graph, shared by this entire run.
        usize,
    ),
}

impl ActiveWavefrontCycle2 {
    /// Start with the source contour and its unmodified vertex numbering.
    /// The general builder renumbers starts after dropping redundant seams.
    pub(super) fn from_source(count: usize) -> CurveResult<Self> {
        let mut source_edges = require_slots(workspace(count))?;
        source_edges.extend(0..count);
        let vertex_start_nodes = require_slots(storage::copy(&source_edges))?;
        Ok(Self {
            source_edges,
            vertex_start_nodes,
        })
    }

    /// Record a nonempty group of edge contacts in ascending position order.
    /// Return the distinct event nodes in graph order and compact the cycle.
    /// On any failure the caller discards the private graph and cycle.
    ///
    /// Adjacent collapsing edges share a vertex, so one node represents
    /// their entire run. A run crossing position zero begins with the
    /// first candidate in traversal order. The final suffix must reuse
    /// that same node. This structural identity avoids comparing alternate
    /// radical expressions for the same intersection. Disjoint runs still
    /// use exact point and time comparison through `event_node`.
    pub(super) fn collapse_edges<'a>(
        &mut self,
        candidates: impl Iterator<Item = &'a EdgeEventCandidate2> + Clone,
        nodes: &mut Vec<StraightSkeletonNode2>,
        arcs: &mut Vec<StraightSkeletonArc2>,
        time: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Result<Vec<usize>, StraightSkeletonBlocker2>> {
        use EdgeState::*;
        let count = self.source_edges.len();
        let mut state = require_slots(storage::defaults(count))?;
        for candidate in candidates.clone() {
            state[candidate.active_index] = Pending;
        }
        // Only a suffix after the last survivor can continue a run through
        // zero. If all edges collapse, the ordinary predecessor suffices.
        let suffix = state
            .iter()
            .rposition(|edge| matches!(edge, Live))
            .map(|i| i + 1);
        let mut event_nodes = Vec::new();
        for candidate in candidates {
            check_curve_work()?;
            let i = candidate.active_index;
            let collapsed = self.source_edges[i];
            let shared = match state[i] {
                Collapsed(node) => Some(node),
                _ => {
                    let previous = if suffix == Some(i) {
                        0
                    } else {
                        i.saturating_sub(1)
                    };
                    match state[previous] {
                        Collapsed(node) => Some(node),
                        _ => None,
                    }
                }
            };
            let node = if let Some(node) = shared {
                merge_collapsed_edge(nodes, node, collapsed)?;
                node
            } else {
                match event_node(
                    nodes,
                    &mut event_nodes,
                    candidate.point.clone(),
                    time.clone(),
                    collapsed,
                    policy,
                )? {
                    Ok(node) => node,
                    Err(blocker) => return Ok(Err(blocker)),
                }
            };
            state[i] = Collapsed(node);
            for vertex in [i, (i + 1) % count] {
                add_arc(
                    arcs,
                    self.vertex_start_nodes[vertex],
                    node,
                    StraightSkeletonArcKind2::VertexBisector {
                        left_source_edge: self.source_edges[(vertex + count - 1) % count],
                        right_source_edge: self.source_edges[vertex],
                    },
                )?;
            }
        }

        // An unchanged adjacency keeps its start. Otherwise the preceding
        // collapsed run ended at the new junction. Read the old indices
        // before overwriting a prefix, including the wraparound at zero.
        let mut kept = 0;
        for (i, edge) in state.iter().enumerate() {
            if matches!(edge, Live) {
                self.vertex_start_nodes[kept] = match state[(i + count - 1) % count] {
                    Live => self.vertex_start_nodes[i],
                    Collapsed(node) => node,
                    Pending => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
                };
                self.source_edges[kept] = self.source_edges[i];
                kept += 1;
            }
        }
        self.vertex_start_nodes.truncate(kept);
        self.source_edges.truncate(kept);
        Ok(Ok(event_nodes))
    }
}

/// Independent cyclic-run and checked reservation tests.
#[cfg(test)]
mod tests;
