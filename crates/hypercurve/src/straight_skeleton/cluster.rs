//! Keep transitions that share one space-time point distinct from their
//! source incidence. Construct replacements separately so failure to store
//! even the last parent of a splice leaves the recorded node intact.

use super::*;
use StraightSkeletonNodeKind2 as Kind;
use StraightSkeletonSupportProvenance2 as Support;

impl Support {
    /// Copy the complete defining history for an independently owned record.
    /// The two leaf forms need no allocations. Each nested splice needs two
    /// boxes and recursion proportional to the depth of its ancestry.
    pub(super) fn copy_history(&self) -> CurveResult<Self> {
        match self {
            Self::SourceEdge { .. } | Self::SpliceArc { .. } => Ok(self.clone()),
            Self::SupportSpliceArc {
                splice_node,
                left,
                right,
            } => Ok(Self::SupportSpliceArc {
                splice_node: *splice_node,
                left: require_slots(storage::boxed(left.copy_history()?))?,
                right: require_slots(storage::boxed(right.copy_history()?))?,
            }),
        }
    }
}

/// Merge two sets of original indices. Reserve before changing the destination.
fn merge_indices(existing: &mut Vec<usize>, incoming: &[usize]) -> CurveResult<()> {
    require_slots(storage::reserve_for_append(existing, incoming.len()))?;
    existing.extend_from_slice(incoming);
    existing.sort_unstable();
    existing.dedup();
    Ok(())
}

/// Preserve first occurrence in a mixed list. During a merge the incoming
/// collapse precedes previously recorded collapses at the same node.
fn collect_collapses(out: &mut Vec<Support>, kind: &Kind) -> CurveResult<()> {
    match kind {
        Kind::EdgeEvent {
            collapsed_source_edges,
        } => {
            for &source_edge in collapsed_source_edges {
                let source = Support::SourceEdge { source_edge };
                if !out.contains(&source) {
                    require_slots(storage::push(out, source))?;
                }
            }
        }
        Kind::SupportEvent { collapsed_supports } => {
            for support in collapsed_supports {
                if !out.contains(support) {
                    require_slots(storage::push(out, support.copy_history()?))?;
                }
            }
        }
        _ => unreachable!("only collapse transitions enter the support list"),
    }
    Ok(())
}

/// Use the compact sorted source list when every collapse is original.
/// Mixed lists retain their order and full ancestry.
fn collapse_kind(supports: Vec<Support>) -> CurveResult<Kind> {
    if supports
        .iter()
        .any(|p| !matches!(p, Support::SourceEdge { .. }))
    {
        return Ok(Kind::SupportEvent {
            collapsed_supports: supports,
        });
    }
    let mut edges = require_slots(workspace(supports.len()))?;
    for support in supports {
        let Support::SourceEdge { source_edge } = support else {
            unreachable!()
        };
        edges.push(source_edge);
    }
    edges.sort_unstable();
    edges.dedup();
    Ok(Kind::EdgeEvent {
        collapsed_source_edges: edges,
    })
}

/// Flatten a borrowed transition into a private replacement row. Collapse
/// evidence and terminal incidence have separate accumulation rules.
fn append_transition(events: &mut Vec<Kind>, kind: &Kind) -> CurveResult<()> {
    if let Kind::EventCluster { events: nested } = kind {
        for event in nested {
            append_transition(events, event)?;
        }
        return Ok(());
    }
    if matches!(kind, Kind::EdgeEvent { .. } | Kind::SupportEvent { .. })
        && let Some(prior) = events
            .iter_mut()
            .find(|k| matches!(k, Kind::EdgeEvent { .. } | Kind::SupportEvent { .. }))
    {
        let mut supports = Vec::new();
        collect_collapses(&mut supports, kind)?;
        collect_collapses(&mut supports, prior)?;
        *prior = collapse_kind(supports)?;
        return Ok(());
    }
    if let Kind::VertexEvent {
        incident_source_edges,
        collapsed_source_edges,
    } = kind
        && let Some(Kind::VertexEvent {
            incident_source_edges: incident,
            collapsed_source_edges: collapsed,
        }) = events
            .iter_mut()
            .find(|k| matches!(k, Kind::VertexEvent { .. }))
    {
        merge_indices(incident, incident_source_edges)?;
        merge_indices(collapsed, collapsed_source_edges)?;
        return Ok(());
    }
    if events.contains(kind) {
        return Ok(());
    }
    require_slots(storage::push(events, kind.copy_transition()?))
}

impl Kind {
    /// Make an independent copy for a trial graph or a flattened cluster.
    /// Preserve nesting in the trial graph, including the original ordering.
    fn copy_transition(&self) -> CurveResult<Self> {
        Ok(match self {
            Kind::SourceVertex { .. }
            | Kind::BubbleEvent { .. }
            | Kind::SpliceEvent { .. }
            | Kind::SplitEvent { .. } => self.clone(),
            Kind::EdgeEvent {
                collapsed_source_edges,
            } => Kind::EdgeEvent {
                collapsed_source_edges: require_slots(storage::copy(collapsed_source_edges))?,
            },
            Kind::VertexEvent {
                incident_source_edges,
                collapsed_source_edges,
            } => Kind::VertexEvent {
                incident_source_edges: require_slots(storage::copy(incident_source_edges))?,
                collapsed_source_edges: require_slots(storage::copy(collapsed_source_edges))?,
            },
            Kind::SupportEvent { collapsed_supports } => Kind::SupportEvent {
                collapsed_supports: require_slots(storage::collect_exact(
                    collapsed_supports.iter().map(Support::copy_history),
                )?)?,
            },
            Kind::SupportSpliceEvent { left, right } => Kind::SupportSpliceEvent {
                left: left.copy_history()?,
                right: right.copy_history()?,
            },
            Kind::SupportSplitEvent { left, right, hit } => Kind::SupportSplitEvent {
                left: left.copy_history()?,
                right: right.copy_history()?,
                hit: hit.copy_history()?,
            },
            Kind::SqueezeEvent { first, second } => Kind::SqueezeEvent {
                first: first.copy_history()?,
                second: second.copy_history()?,
            },
            Kind::EventCluster { events } => Kind::EventCluster {
                events: require_slots(storage::collect_exact(
                    events.iter().map(Self::copy_transition),
                )?)?,
            },
        })
    }
}

impl StraightSkeletonNode2 {
    /// Retain the same point and clock handles while isolating trial mutations
    /// of transition lists and generated support histories.
    pub(super) fn trial_copy(&self) -> CurveResult<Self> {
        Ok(Self {
            point: self.point.clone(),
            time: self.time.clone(),
            kind: self.kind.copy_transition()?,
        })
    }
}

impl StraightSkeletonArc2 {
    /// Copy every owned conic and bisector for an independent trial advance.
    /// A refused branch or either parent stops the trial before scheduling.
    pub(super) fn trial_copy(&self) -> CurveResult<Self> {
        let kind = match &self.kind {
            StraightSkeletonArcKind2::GeneratedVertexBisector(pair) => {
                StraightSkeletonArcKind2::GeneratedVertexBisector(require_slots(storage::boxed(
                    StraightSkeletonGeneratedBisector2 {
                        left: pair.left.copy_history()?,
                        right: pair.right.copy_history()?,
                    },
                ))?)
            }
            StraightSkeletonArcKind2::VertexBisector { .. }
            | StraightSkeletonArcKind2::TerminalRidge => self.kind.clone(),
        };
        let geometry = match &self.geometry {
            StraightSkeletonArcGeometry2::LineSegment => StraightSkeletonArcGeometry2::LineSegment,
            StraightSkeletonArcGeometry2::ConicBranch(branch) => {
                StraightSkeletonArcGeometry2::ConicBranch(require_slots(storage::boxed(
                    (**branch).clone(),
                ))?)
            }
        };
        Ok(Self {
            start_node: self.start_node,
            end_node: self.end_node,
            kind,
            geometry,
        })
    }
}

/// Unwrap the only remaining transition without cloning its evidence.
fn finish(mut events: Vec<Kind>) -> Kind {
    if events.len() == 1 {
        events.pop().unwrap()
    } else {
        Kind::EventCluster { events }
    }
}

/// Combine transitions at one space-time point. Refuse a distinct transition
/// at a source vertex. A storage error leaves the prior evidence unchanged.
pub(super) fn merge_straight_skeleton_node_kind(
    existing: &mut Kind,
    added: Kind,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    if *existing == added {
        return Ok(Ok(()));
    }
    if matches!(existing, Kind::SourceVertex { .. }) || matches!(added, Kind::SourceVertex { .. }) {
        return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
    }
    if let (
        Kind::EdgeEvent {
            collapsed_source_edges: prior,
        },
        Kind::EdgeEvent {
            collapsed_source_edges: next,
        },
    ) = (&mut *existing, &added)
    {
        merge_indices(prior, next)?;
    } else {
        let mut events = Vec::new();
        append_transition(&mut events, existing)?;
        append_transition(&mut events, &added)?;
        *existing = finish(events);
    }
    Ok(Ok(()))
}

/// Convert a source collapse to a bubble. Preserve terminal incidence and
/// move any residual collapse after the other transitions, before the bubble.
/// An absent edge returns false without requesting storage.
pub(super) fn replace_source_collapse_with_bubble(
    kind: &mut Kind,
    source_edge: usize,
) -> CurveResult<bool> {
    if !node_kind_contains_source_collapse(kind, source_edge) {
        return Ok(false);
    }
    let mut events = Vec::new();
    append_transition(&mut events, kind)?;
    if let Some(index) = events.iter().position(|event| {
        matches!(event, Kind::EdgeEvent { .. } | Kind::SupportEvent { .. })
            && node_kind_contains_source_collapse(event, source_edge)
    }) {
        let mut remaining = Vec::new();
        collect_collapses(&mut remaining, &events.remove(index))?;
        remaining.retain(|p| *p != Support::SourceEdge { source_edge });
        if !remaining.is_empty() {
            // Removing the old collapse left a free slot.
            events.push(collapse_kind(remaining)?);
        }
    }
    for event in &mut events {
        if let Kind::VertexEvent {
            collapsed_source_edges,
            ..
        } = event
        {
            collapsed_source_edges.retain(|edge| *edge != source_edge);
        }
    }
    append_transition(&mut events, &Kind::BubbleEvent { source_edge })?;
    *kind = finish(events);
    Ok(true)
}
