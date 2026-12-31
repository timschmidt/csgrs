//! General and convex line straight-skeleton builders.
//!
//! These builders advance every line support at unit speed and process
//! edge collapses, reflex splits and vertex contacts in the time order established
//! by the caller's predicate policy. The caller supplies a validated oriented ring
//! and matching indexed supports. Intermediate cycles and graph nodes are local
//! to the build. An unresolved required decision can return a blocker before
//! publication. Repeated candidate searches and exact scalar growth have no
//! separate total-work or memory bound here.

use super::*;

/// Progress on a blocked build, in order: stage, reason, event-time count and count of times with
/// multiple candidates.
pub(super) type SkeletonBuildBlock = (
    StraightSkeletonStage2,
    StraightSkeletonBlocker2,
    usize,
    usize,
);

/// One live cyclic boundary. Position i names an outgoing edge and the start node of its incoming
/// vertex trajectory.
#[derive(Clone, Debug)]
pub(super) struct ActiveWavefrontCycle2 {
    /// Original support indices in current boundary traversal order.
    source_edges: Vec<usize>,
    /// Graph node at which the vertex preceding each edge began its current path.
    vertex_start_nodes: Vec<usize>,
}

/// Future contact of a reflex vertex with the strict interior of a nonincident edge in the same
/// live cycle.
#[derive(Clone, Debug)]
pub(super) struct SplitCandidate2 {
    /// Cycle index before applying this group of simultaneous events.
    cycle: usize,
    /// Position of the reflex vertex, indexed by its outgoing edge.
    vertex: usize,
    /// Position of the nonincident edge hit by this vertex.
    target_edge: usize,
    /// Absolute wavefront time of the contact.
    time: Real,
    /// Position of the reflex trajectory at the contact time.
    point: Point2,
}

/// Collision of two nonadjacent reflex vertices at a common future point and time.
#[derive(Clone, Debug)]
pub(super) struct VertexCandidate2 {
    /// Cycle containing both vertices when the collision was found.
    cycle: usize,
    /// Position of the first reflex vertex in cyclic order.
    first_vertex: usize,
    /// Position of the second reflex vertex in cyclic order.
    second_vertex: usize,
    /// Absolute time at which both affine paths agree.
    time: Real,
    /// Evaluated collision point on the first path.
    point: Point2,
}

/// Candidate in the current scan. Positions refer to the cycles as they existed before applying
/// the first transition at this time.
#[derive(Clone, Debug)]
pub(super) enum GeneralLineEvent2 {
    /// Two adjacent wavefront vertices meet as their common edge disappears.
    Edge {
        /// Cycle index at scheduling time.
        cycle: usize,
        /// Position of the collapsing edge and its collision point and time.
        candidate: EdgeEventCandidate2,
    },
    /// A reflex vertex reaches the interior of a moving edge.
    Split(
        /// Live cycle, reflex vertex, target edge and predicted contact.
        SplitCandidate2,
    ),
    /// Two nonadjacent reflex trajectories meet.
    Vertex(
        /// Cycle and both vertex indices at their predicted collision.
        VertexCandidate2,
    ),
}

impl GeneralLineEvent2 {
    /// Borrow the absolute collision time used to compare these event families.
    fn time(&self) -> &Real {
        match self {
            Self::Edge { candidate, .. } => &candidate.time,
            Self::Split(candidate) => &candidate.time,
            Self::Vertex(candidate) => &candidate.time,
        }
    }
}

/// Keep only candidates at the earliest time seen so far. An earlier event replaces the group and
/// a tie is appended. Unordered times block scheduling.
pub(super) fn retain_earliest_general_line_event(
    minimum_time: &mut Option<Real>,
    events: &mut Vec<GeneralLineEvent2>,
    candidate: GeneralLineEvent2,
    policy: &CurveContext,
) -> Result<(), StraightSkeletonBlocker2> {
    match minimum_time
        .as_ref()
        .map(|minimum| compare_reals(candidate.time(), minimum, policy))
    {
        None => {
            *minimum_time = Some(candidate.time().clone());
            events.push(candidate);
        }
        Some(Some(Ordering::Less)) => {
            *minimum_time = Some(candidate.time().clone());
            events.clear();
            events.push(candidate);
        }
        Some(Some(Ordering::Equal)) => events.push(candidate),
        Some(Some(Ordering::Greater)) => {}
        Some(None) => return Err(StraightSkeletonBlocker2::UncertainEventOrdering),
    }
    Ok(())
}

/// Count materialized source and generated-support split events, including those nested inside
/// graph-node clusters.
pub(super) fn skeleton_split_event_count(skeleton: &StraightSkeleton2) -> usize {
    /// Count the matching transitions recursively inside one node.
    fn count(kind: &StraightSkeletonNodeKind2) -> usize {
        match kind {
            StraightSkeletonNodeKind2::SplitEvent { .. }
            | StraightSkeletonNodeKind2::SupportSplitEvent { .. } => 1,
            StraightSkeletonNodeKind2::EventCluster { events } => events.iter().map(count).sum(),
            _ => 0,
        }
    }
    skeleton.nodes.iter().map(|node| count(&node.kind)).sum()
}

/// Count materialized vertex events, descending into clusters that share a graph node.
pub(super) fn skeleton_vertex_event_count(skeleton: &StraightSkeleton2) -> usize {
    /// Count the matching transitions recursively inside one node.
    fn count(kind: &StraightSkeletonNodeKind2) -> usize {
        match kind {
            StraightSkeletonNodeKind2::VertexEvent { .. } => 1,
            StraightSkeletonNodeKind2::EventCluster { events } => events.iter().map(count).sum(),
            _ => 0,
        }
    }
    skeleton.nodes.iter().map(|node| count(&node.kind)).sum()
}

/// Build the inward skeleton of an oriented line ring with reflex vertices. Scan every active
/// cycle for edge, split and vertex contacts, process the earliest simultaneous group, and carry
/// surviving cycles forward. Return a graph and event counts on completion, a stage and blocker
/// when topology or order cannot proceed, or an outer scalar or storage error.
pub(super) fn build_general_line_straight_skeleton(
    supports: &[MovingSupport2],
    source_lines: &[&crate::LineSeg2],
    orientation: RealSign,
    policy: &CurveContext,
) -> CurveResult<Result<(StraightSkeleton2, usize, usize), SkeletonBuildBlock>> {
    let source_edge_count = supports.len();
    let mut initial_cycle = ActiveWavefrontCycle2 {
        source_edges: (0..source_edge_count).collect(),
        vertex_start_nodes: (0..source_edge_count).collect(),
    };
    if merge_codirected_coincident_edges(&mut initial_cycle, supports, policy).is_none() {
        return Ok(Err((
            StraightSkeletonStage2::WavefrontPreparation,
            StraightSkeletonBlocker2::UncertainWavefrontRelation,
            0,
            0,
        )));
    }
    let mut nodes = require_slots(workspace(source_edge_count.saturating_mul(2)))?;
    nodes.extend(
        initial_cycle
            .vertex_start_nodes
            .iter()
            .copied()
            .map(|source_vertex| StraightSkeletonNode2 {
                point: source_lines[source_vertex].start().clone(),
                time: Real::zero(),
                kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
            }),
    );
    initial_cycle.vertex_start_nodes = (0..initial_cycle.source_edges.len()).collect();
    let mut arcs = require_slots(workspace(source_edge_count.saturating_mul(2)))?;
    let mut cycles = vec![initial_cycle];
    let mut current_time = Real::zero();
    let mut event_count = 0usize;
    let mut simultaneous_event_count = 0usize;

    while cycles.iter().any(|cycle| cycle.source_edges.len() >= 3) {
        cycles.retain(|cycle| cycle.source_edges.len() >= 3);
        let mut minimum_time = None;
        let mut simultaneous = Vec::with_capacity(1);
        for (cycle_index, cycle) in cycles.iter().enumerate() {
            for active_index in 0..cycle.source_edges.len() {
                match edge_event_candidate(
                    supports,
                    &cycle.source_edges,
                    active_index,
                    &current_time,
                    policy,
                )? {
                    Ok(Some(candidate)) => {
                        if let Err(blocker) = retain_earliest_general_line_event(
                            &mut minimum_time,
                            &mut simultaneous,
                            GeneralLineEvent2::Edge {
                                cycle: cycle_index,
                                candidate,
                            },
                            policy,
                        ) {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                    }
                    Ok(None) => {}
                    Err(blocker) => {
                        return Ok(Err((
                            StraightSkeletonStage2::EventScheduling,
                            blocker,
                            event_count,
                            simultaneous_event_count,
                        )));
                    }
                }
            }
            for vertex in 0..cycle.source_edges.len() {
                match active_vertex_is_reflex(cycle, source_lines, vertex, orientation, policy) {
                    Some(false) => continue,
                    Some(true) => {}
                    None => {
                        return Ok(Err((
                            StraightSkeletonStage2::EventScheduling,
                            StraightSkeletonBlocker2::UncertainWavefrontRelation,
                            event_count,
                            simultaneous_event_count,
                        )));
                    }
                }
                for target_edge in 0..cycle.source_edges.len() {
                    let previous =
                        (vertex + cycle.source_edges.len() - 1) % cycle.source_edges.len();
                    if target_edge == vertex || target_edge == previous {
                        continue;
                    }
                    match general_split_candidate(
                        supports,
                        source_lines,
                        cycle,
                        cycle_index,
                        vertex,
                        target_edge,
                        &current_time,
                        policy,
                    )? {
                        Ok(Some(candidate)) => {
                            if let Err(blocker) = retain_earliest_general_line_event(
                                &mut minimum_time,
                                &mut simultaneous,
                                GeneralLineEvent2::Split(candidate),
                                policy,
                            ) {
                                return Ok(Err((
                                    StraightSkeletonStage2::EventScheduling,
                                    blocker,
                                    event_count,
                                    simultaneous_event_count,
                                )));
                            }
                        }
                        Ok(None) => {}
                        Err(blocker) => {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                    }
                }
            }
            for first_vertex in 0..cycle.source_edges.len() {
                if active_vertex_is_reflex(cycle, source_lines, first_vertex, orientation, policy)
                    != Some(true)
                {
                    continue;
                }
                for second_vertex in (first_vertex + 1)..cycle.source_edges.len() {
                    if second_vertex == first_vertex + 1
                        || (first_vertex == 0 && second_vertex + 1 == cycle.source_edges.len())
                        || active_vertex_is_reflex(
                            cycle,
                            source_lines,
                            second_vertex,
                            orientation,
                            policy,
                        ) != Some(true)
                    {
                        continue;
                    }
                    match vertex_collision_candidate(
                        supports,
                        cycle,
                        cycle_index,
                        first_vertex,
                        second_vertex,
                        &current_time,
                        policy,
                    )? {
                        Ok(Some(candidate)) => {
                            if let Err(blocker) = retain_earliest_general_line_event(
                                &mut minimum_time,
                                &mut simultaneous,
                                GeneralLineEvent2::Vertex(candidate),
                                policy,
                            ) {
                                return Ok(Err((
                                    StraightSkeletonStage2::EventScheduling,
                                    blocker,
                                    event_count,
                                    simultaneous_event_count,
                                )));
                            }
                        }
                        Ok(None) => {}
                        Err(blocker) => {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                    }
                }
            }
        }

        let Some(minimum_time) = minimum_time else {
            return Ok(Err((
                StraightSkeletonStage2::EventScheduling,
                StraightSkeletonBlocker2::MissingFutureEvent,
                event_count,
                simultaneous_event_count,
            )));
        };
        event_count += 1;
        if simultaneous.len() > 1 {
            simultaneous_event_count += 1;
        }

        let split_count = simultaneous
            .iter()
            .filter(|event| matches!(event, GeneralLineEvent2::Split(_)))
            .count();
        let vertex_count = simultaneous
            .iter()
            .filter(|event| matches!(event, GeneralLineEvent2::Vertex(_)))
            .count();
        if split_count + vertex_count != 0 {
            if split_count != 1 || vertex_count != 0 || simultaneous.len() != 1 {
                match topological_event_cycles_are_terminal_after_edge_collapses(
                    &cycles,
                    &simultaneous,
                    supports,
                    &minimum_time,
                    policy,
                ) {
                    Some(true) => {
                        let edge_events = simultaneous
                            .iter()
                            .filter(|event| matches!(event, GeneralLineEvent2::Edge { .. }))
                            .cloned()
                            .collect::<Vec<_>>();
                        if let Err(blocker) = apply_general_edge_events(
                            &mut cycles,
                            &mut nodes,
                            &mut arcs,
                            &edge_events,
                            &minimum_time,
                            supports,
                            policy,
                        )? {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                        if let Err(blocker) = finish_terminal_cycles(
                            &mut cycles,
                            &mut nodes,
                            &mut arcs,
                            &minimum_time,
                            supports,
                            policy,
                        )? {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                    }
                    Some(false) => {
                        if let Err(blocker) = apply_independent_simultaneous_events(
                            &mut cycles,
                            &mut nodes,
                            &mut arcs,
                            &simultaneous,
                            supports,
                            policy,
                        )? {
                            return Ok(Err((
                                StraightSkeletonStage2::EventScheduling,
                                blocker,
                                event_count,
                                simultaneous_event_count,
                            )));
                        }
                    }
                    None => {
                        return Ok(Err((
                            StraightSkeletonStage2::EventScheduling,
                            StraightSkeletonBlocker2::UncertainWavefrontRelation,
                            event_count,
                            simultaneous_event_count,
                        )));
                    }
                }
            } else {
                let GeneralLineEvent2::Split(split) = &simultaneous[0] else {
                    unreachable!()
                };
                if let Err(blocker) = apply_general_split_event(
                    &mut cycles,
                    &mut nodes,
                    &mut arcs,
                    split,
                    supports,
                    policy,
                )? {
                    return Ok(Err((
                        StraightSkeletonStage2::EventScheduling,
                        blocker,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            }
        } else if let Err(blocker) = apply_general_edge_events(
            &mut cycles,
            &mut nodes,
            &mut arcs,
            &simultaneous,
            &minimum_time,
            supports,
            policy,
        )? {
            return Ok(Err((
                StraightSkeletonStage2::EventScheduling,
                blocker,
                event_count,
                simultaneous_event_count,
            )));
        }
        current_time = minimum_time;
    }

    Ok(Ok((
        StraightSkeleton2 {
            nodes,
            arcs,
            source_edge_count,
            maximum_time: current_time,
        },
        event_count,
        simultaneous_event_count,
    )))
}

/// Check cycles touched by a split or vertex contact after hypothetically removing edges that
/// collapse at the same time. All such cycles must be terminal to take the collapse-only route.
pub(super) fn topological_event_cycles_are_terminal_after_edge_collapses(
    cycles: &[ActiveWavefrontCycle2],
    events: &[GeneralLineEvent2],
    supports: &[MovingSupport2],
    time: &Real,
    policy: &CurveContext,
) -> Option<bool> {
    let event_cycles = events
        .iter()
        .filter_map(|event| match event {
            GeneralLineEvent2::Split(candidate) => Some(candidate.cycle),
            GeneralLineEvent2::Vertex(candidate) => Some(candidate.cycle),
            GeneralLineEvent2::Edge { .. } => None,
        })
        .collect::<BTreeSet<_>>();
    for cycle_index in event_cycles {
        let cycle = cycles.get(cycle_index)?;
        let removed = events
            .iter()
            .filter_map(|event| match event {
                GeneralLineEvent2::Edge { cycle, candidate } if *cycle == cycle_index => {
                    Some(candidate.active_index)
                }
                _ => None,
            })
            .collect::<BTreeSet<_>>();
        let survivors = cycle
            .source_edges
            .iter()
            .enumerate()
            .filter(|(index, _)| !removed.contains(index))
            .map(|(_, source_edge)| *source_edge)
            .collect::<Vec<_>>();
        if !terminal_support_set(&survivors, supports, time, policy)? {
            return Some(false);
        }
    }
    Some(true)
}

/// Test whether every surviving support has an opposing coincident partner at this time. Zero or
/// one survivor is terminal. The matching is by live support occurrence.
/// Return false once a support has no possible partner. Return None when the
/// remaining possibilities depend on an unresolved predicate.
pub(super) fn terminal_support_set(
    source_edges: &[usize],
    supports: &[MovingSupport2],
    time: &Real,
    policy: &CurveContext,
) -> Option<bool> {
    if source_edges.len() <= 1 {
        return Some(true);
    }
    let mut terminal = Some(true);
    for (index, source_edge) in source_edges.iter().copied().enumerate() {
        let mut paired = Some(false);
        for (other_index, other_edge) in source_edges.iter().copied().enumerate() {
            if other_index == index {
                continue;
            }
            match supports_are_opposed_and_coincident(
                &supports[source_edge],
                &supports[other_edge],
                time,
                policy,
            ) {
                Some(true) => {
                    paired = Some(true);
                    break;
                }
                None => paired = None,
                Some(false) => {}
            }
        }
        match paired {
            Some(false) => return Some(false),
            None => terminal = None,
            Some(true) => {}
        }
    }
    terminal
}

/// Test three signed line-equation residuals together. One nonzero coefficient
/// disproves coincidence even if another sign is unresolved.
pub(super) fn coincident_line_coefficients(
    signs: impl IntoIterator<Item = Option<RealSign>>,
) -> Option<bool> {
    let mut coincident = Some(true);
    for sign in signs {
        match sign {
            Some(RealSign::Positive | RealSign::Negative) => return Some(false),
            Some(RealSign::Zero) => {}
            None => coincident = None,
        }
    }
    coincident
}

/// Compare unit normals and translated offsets. Opposite normals give the same line when c₁ + c₂ +
/// 2t = 0. The sign queries use the active policy.
pub(super) fn supports_are_opposed_and_coincident(
    first: &MovingSupport2,
    second: &MovingSupport2,
    time: &Real,
    policy: &CurveContext,
) -> Option<bool> {
    first
        .line_equation()
        .opposed_at(second.line_equation(), time, policy)
}

/// Split identified by original support indices so it can be relocated after another transition
/// renumbers cycles.
#[derive(Clone, Debug)]
pub(super) struct StableSplitCandidate2 {
    /// Original incoming support of the reflex vertex.
    left_source_edge: usize,
    /// Original outgoing support of the reflex vertex.
    right_source_edge: usize,
    /// Original support of the contacted edge.
    hit_source_edge: usize,
    /// Absolute event time retained across relocation.
    time: Real,
    /// Contact point retained across relocation.
    point: Point2,
}

/// Collapsing source support and its space-time point, used to find its live occurrence after
/// splits.
#[derive(Clone, Debug)]
pub(super) struct StableEdgeEvent2 {
    /// Original support whose edge collapses.
    source_edge: usize,
    /// Time used to evaluate the relocated endpoints.
    time: Real,
    /// Common position sought for both relocated endpoints.
    point: Point2,
}

/// Ordered incident source pairs collected at a common space-time vertex event before relocation.
#[derive(Clone, Debug)]
pub(super) struct StableVertexCluster2 {
    /// Incoming and outgoing source supports of the colliding vertices.
    source_pairs: Vec<(usize, usize)>,
    /// Shared absolute collision time.
    time: Real,
    /// Position used to group contacts at this time.
    point: Point2,
}

/// Apply simultaneous events at distinct exact points through stable source
/// evidence. Earlier transitions can renumber or split active cycles, so every
/// later transition is relocated by its incident source supports before use.
pub(super) fn apply_independent_simultaneous_events(
    cycles: &mut Vec<ActiveWavefrontCycle2>,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    events: &[GeneralLineEvent2],
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    let mut splits = Vec::new();
    let mut vertices = Vec::<StableVertexCluster2>::new();
    let mut edges = Vec::new();
    for event in events {
        match event {
            GeneralLineEvent2::Split(candidate) => {
                let Some(cycle) = cycles.get(candidate.cycle) else {
                    return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
                };
                let count = cycle.source_edges.len();
                splits.push(StableSplitCandidate2 {
                    left_source_edge: cycle.source_edges[(candidate.vertex + count - 1) % count],
                    right_source_edge: cycle.source_edges[candidate.vertex],
                    hit_source_edge: cycle.source_edges[candidate.target_edge],
                    time: candidate.time.clone(),
                    point: candidate.point.clone(),
                });
            }
            GeneralLineEvent2::Edge { cycle, candidate } => {
                let Some(cycle) = cycles.get(*cycle) else {
                    return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
                };
                edges.push(StableEdgeEvent2 {
                    source_edge: cycle.source_edges[candidate.active_index],
                    time: candidate.time.clone(),
                    point: candidate.point.clone(),
                });
            }
            GeneralLineEvent2::Vertex(candidate) => {
                let Some(cycle) = cycles.get(candidate.cycle) else {
                    return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
                };
                let count = cycle.source_edges.len();
                let pairs = [
                    (
                        cycle.source_edges[(candidate.first_vertex + count - 1) % count],
                        cycle.source_edges[candidate.first_vertex],
                    ),
                    (
                        cycle.source_edges[(candidate.second_vertex + count - 1) % count],
                        cycle.source_edges[candidate.second_vertex],
                    ),
                ];
                let locations = vertices
                    .iter()
                    .enumerate()
                    .map(|(index, cluster)| (index, &cluster.point, &cluster.time));
                let existing =
                    match find_event_location(locations, &candidate.point, &candidate.time, policy)
                    {
                        Ok(index) => index,
                        Err(blocker) => return Ok(Err(blocker)),
                    };
                if let Some(index) = existing {
                    let cluster = &mut vertices[index];
                    cluster.source_pairs.extend(pairs);
                    cluster.source_pairs.sort_unstable();
                    cluster.source_pairs.dedup();
                } else {
                    vertices.push(StableVertexCluster2 {
                        source_pairs: pairs.into_iter().collect(),
                        time: candidate.time.clone(),
                        point: candidate.point.clone(),
                    });
                }
            }
        }
    }

    let topological_points = splits
        .iter()
        .map(|split| &split.point)
        .chain(vertices.iter().map(|vertex| &vertex.point))
        .collect::<Vec<_>>();
    for (index, point) in topological_points.iter().enumerate() {
        let others = topological_points[index + 1..]
            .iter()
            .copied()
            .chain(edges.iter().map(|edge| &edge.point));
        match contains_event_point(others, point, policy) {
            Ok(false) => {}
            Ok(true) => return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)),
            Err(blocker) => return Ok(Err(blocker)),
        }
    }

    vertices.sort_by(|first, second| first.source_pairs.cmp(&second.source_pairs));
    for stable in vertices {
        let vertex = match relocate_vertex_cluster(cycles, &stable) {
            Some(candidate) => candidate,
            None => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
        };
        if let Err(blocker) =
            apply_general_vertex_cluster(cycles, nodes, arcs, &vertex, supports, policy)?
        {
            return Ok(Err(blocker));
        }
    }

    splits.sort_by_key(|split| {
        (
            split.left_source_edge,
            split.right_source_edge,
            split.hit_source_edge,
        )
    });
    for stable in splits {
        let split = match relocate_split_candidate(cycles, &stable) {
            Some(candidate) => candidate,
            None => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
        };
        if let Err(blocker) =
            apply_general_split_event(cycles, nodes, arcs, &split, supports, policy)?
        {
            return Ok(Err(blocker));
        }
    }

    let mut relocated_edges = Vec::new();
    for stable in edges {
        let mut matches = Vec::new();
        for (cycle_index, cycle) in cycles.iter().enumerate() {
            for (active_index, source_edge) in cycle.source_edges.iter().copied().enumerate() {
                if source_edge != stable.source_edge {
                    continue;
                }
                let left =
                    match active_vertex_point(supports, cycle, active_index, &stable.time, policy)?
                    {
                        Ok(point) => point,
                        Err(StraightSkeletonBlocker2::ParallelWavefrontSupports { .. }) => continue,
                        Err(blocker) => return Ok(Err(blocker)),
                    };
                let left_matches = crate::segment::points_equal(&left, &stable.point, policy);
                if left_matches == Some(false) {
                    continue;
                }
                let right = match active_vertex_point(
                    supports,
                    cycle,
                    (active_index + 1) % cycle.source_edges.len(),
                    &stable.time,
                    policy,
                )? {
                    Ok(point) => point,
                    Err(StraightSkeletonBlocker2::ParallelWavefrontSupports { .. }) => continue,
                    Err(blocker) => return Ok(Err(blocker)),
                };
                match (
                    left_matches,
                    crate::segment::points_equal(&right, &stable.point, policy),
                ) {
                    (_, Some(false)) => continue,
                    (Some(true), Some(true)) => {}
                    _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
                }
                matches.push(GeneralLineEvent2::Edge {
                    cycle: cycle_index,
                    candidate: EdgeEventCandidate2 {
                        active_index,
                        time: stable.time.clone(),
                        point: stable.point.clone(),
                    },
                });
            }
        }
        if matches.len() != 1 {
            return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
        }
        relocated_edges.push(matches.pop().unwrap());
    }
    apply_general_edge_events(
        cycles,
        nodes,
        arcs,
        &relocated_edges,
        events[0].time(),
        supports,
        policy,
    )
}

/// Find the unique current reflex support pair and nonincident target matching the saved source
/// indices. Absence or ambiguity prevents relocation.
pub(super) fn relocate_split_candidate(
    cycles: &[ActiveWavefrontCycle2],
    stable: &StableSplitCandidate2,
) -> Option<SplitCandidate2> {
    let mut found = None;
    for (cycle_index, cycle) in cycles.iter().enumerate() {
        let count = cycle.source_edges.len();
        for vertex in 0..count {
            let previous = cycle.source_edges[(vertex + count - 1) % count];
            let current = cycle.source_edges[vertex];
            if previous != stable.left_source_edge || current != stable.right_source_edge {
                continue;
            }
            #[allow(
                clippy::needless_range_loop,
                reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
            )]
            for target_edge in 0..count {
                if cycle.source_edges[target_edge] != stable.hit_source_edge
                    || target_edge == vertex
                    || target_edge == (vertex + count - 1) % count
                {
                    continue;
                }
                if found.is_some() {
                    return None;
                }
                found = Some(SplitCandidate2 {
                    cycle: cycle_index,
                    vertex,
                    target_edge,
                    time: stable.time.clone(),
                    point: stable.point.clone(),
                });
            }
        }
    }
    found
}

/// A stable cluster relocated to positions in one current wavefront cycle.
#[derive(Clone, Debug)]
pub(super) struct VertexClusterCandidate2 {
    /// Current cycle containing the cluster.
    cycle: usize,
    /// Positions of the colliding vertices before this cluster is applied.
    vertices: Vec<usize>,
    /// Absolute time of the retained event.
    time: Real,
    /// Common space-time node position.
    point: Point2,
}

/// Find one current cycle whose matching incident-pair positions cover the saved cluster by count.
/// A missing or ambiguous cycle prevents relocation.
pub(super) fn relocate_vertex_cluster(
    cycles: &[ActiveWavefrontCycle2],
    stable: &StableVertexCluster2,
) -> Option<VertexClusterCandidate2> {
    let mut found = None;
    for (cycle_index, cycle) in cycles.iter().enumerate() {
        let count = cycle.source_edges.len();
        let mut vertices = Vec::new();
        for vertex in 0..count {
            let pair = (
                cycle.source_edges[(vertex + count - 1) % count],
                cycle.source_edges[vertex],
            );
            if stable.source_pairs.contains(&pair) {
                vertices.push(vertex);
            }
        }
        if vertices.len() != stable.source_pairs.len() {
            continue;
        }
        if found.is_some() {
            return None;
        }
        found = Some(VertexClusterCandidate2 {
            cycle: cycle_index,
            vertices,
            time: stable.time.clone(),
            point: stable.point.clone(),
        });
    }
    found
}

/// Classify the source edge turn against contour orientation. A collinear turn is nonreflex; an
/// unresolved determinant has no classification.
pub(super) fn active_vertex_is_reflex(
    cycle: &ActiveWavefrontCycle2,
    source_lines: &[&crate::LineSeg2],
    vertex: usize,
    orientation: RealSign,
    policy: &CurveContext,
) -> Option<bool> {
    let previous =
        cycle.source_edges[(vertex + cycle.source_edges.len() - 1) % cycle.source_edges.len()];
    let current = cycle.source_edges[vertex];
    let (incoming_x, incoming_y) = source_lines[previous].delta();
    let (outgoing_x, outgoing_y) = source_lines[current].delta();
    let turn = &incoming_x * &outgoing_y - &incoming_y * &outgoing_x;
    real_sign(&turn, policy).map(|sign| sign != RealSign::Zero && sign != orientation)
}

/// Intersect the vertex trajectory with the target moving line and require a strictly later time
/// and a projection strictly between the moving edge endpoints. Coincident, absent or out-of-range
/// contact produces no isolated split. Uncertain order or incidence and scalar errors remain
/// distinct.
#[allow(clippy::too_many_arguments)]
pub(super) fn general_split_candidate(
    supports: &[MovingSupport2],
    source_lines: &[&crate::LineSeg2],
    cycle: &ActiveWavefrontCycle2,
    cycle_index: usize,
    vertex: usize,
    target_edge: usize,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Option<SplitCandidate2>, StraightSkeletonBlocker2>> {
    let count = cycle.source_edges.len();
    let previous_source = cycle.source_edges[(vertex + count - 1) % count];
    let current_source = cycle.source_edges[vertex];
    let target_source = cycle.source_edges[target_edge];
    let trajectory = match vertex_trajectory(
        &supports[previous_source],
        &supports[current_source],
        policy,
    )? {
        Ok(trajectory) => trajectory,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let target = &supports[target_source];
    let origin = &target.normal_x * &trajectory.origin_x + &target.normal_y * &trajectory.origin_y
        - &target.constant;
    let velocity = &target.normal_x * &trajectory.velocity_x
        + &target.normal_y * &trajectory.velocity_y
        - Real::one();
    let time = match solve_collision_coordinate(&origin, &velocity, policy)? {
        CollisionCoordinate::Time(time) => time,
        CollisionCoordinate::Coincident | CollisionCoordinate::Never => return Ok(Ok(None)),
        CollisionCoordinate::Uncertain => {
            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
        }
    };
    match compare_reals(&time, current_time, policy) {
        Some(Ordering::Greater) => {}
        Some(Ordering::Less | Ordering::Equal) => return Ok(Ok(None)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    let point = trajectory.point_at(&time);
    let target_start = match active_vertex_point(supports, cycle, target_edge, &time, policy)? {
        Ok(point) => point,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let target_end =
        match active_vertex_point(supports, cycle, (target_edge + 1) % count, &time, policy)? {
            Ok(point) => point,
            Err(blocker) => return Ok(Err(blocker)),
        };
    let (direction_x, direction_y) = source_lines[target_source].delta();
    let query = &direction_x * point.x() + &direction_y * point.y();
    let start = &direction_x * target_start.x() + &direction_y * target_start.y();
    let end = &direction_x * target_end.x() + &direction_y * target_end.y();
    match (
        compare_reals(&start, &query, policy),
        compare_reals(&query, &end, policy),
    ) {
        (Some(Ordering::Less), Some(Ordering::Less)) => Ok(Ok(Some(SplitCandidate2 {
            cycle: cycle_index,
            vertex,
            target_edge,
            time,
            point,
        }))),
        (Some(_), Some(_)) => Ok(Ok(None)),
        _ => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
}

/// Find an isolated future meeting of two affine trajectories. Either coordinate
/// can exclude contact or determine the time. A time obtained from one coordinate
/// must satisfy the other. Two coincident coordinates give no isolated event,
/// and unresolved equality blocks scheduling when neither coordinate excludes it.
pub(super) fn vertex_collision_candidate(
    supports: &[MovingSupport2],
    cycle: &ActiveWavefrontCycle2,
    cycle_index: usize,
    first_vertex: usize,
    second_vertex: usize,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Option<VertexCandidate2>, StraightSkeletonBlocker2>> {
    let count = cycle.source_edges.len();
    let trajectory = |vertex: usize| {
        vertex_trajectory(
            &supports[cycle.source_edges[(vertex + count - 1) % count]],
            &supports[cycle.source_edges[vertex]],
            policy,
        )
    };
    let first = match trajectory(first_vertex)? {
        Ok(trajectory) => trajectory,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let second = match trajectory(second_vertex)? {
        Ok(trajectory) => trajectory,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let delta_origin_x = &first.origin_x - &second.origin_x;
    let delta_origin_y = &first.origin_y - &second.origin_y;
    let delta_velocity_x = &first.velocity_x - &second.velocity_x;
    let delta_velocity_y = &first.velocity_y - &second.velocity_y;
    let x = solve_collision_coordinate(&delta_origin_x, &delta_velocity_x, policy)?;
    let (time, residual) = match x {
        CollisionCoordinate::Never => return Ok(Ok(None)),
        CollisionCoordinate::Time(time) => {
            let residual = &delta_origin_y + &delta_velocity_y * &time;
            (time, Some(residual))
        }
        CollisionCoordinate::Coincident | CollisionCoordinate::Uncertain => {
            match solve_collision_coordinate(&delta_origin_y, &delta_velocity_y, policy)? {
                CollisionCoordinate::Never => return Ok(Ok(None)),
                CollisionCoordinate::Time(time) => {
                    let residual = matches!(x, CollisionCoordinate::Uncertain)
                        .then(|| &delta_origin_x + &delta_velocity_x * &time);
                    (time, residual)
                }
                CollisionCoordinate::Coincident if matches!(x, CollisionCoordinate::Coincident) => {
                    return Ok(Ok(None));
                }
                _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
        }
    };
    if let Some(residual) = residual {
        match real_sign(&residual, policy) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Positive | RealSign::Negative) => return Ok(Ok(None)),
            None => {
                // A coordinate that can coincide only in the past or at the
                // current time rules out a future meeting independently.
                return Ok(match compare_reals(&time, current_time, policy) {
                    Some(Ordering::Less | Ordering::Equal) => Ok(None),
                    _ => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
                });
            }
        }
    }
    match compare_reals(&time, current_time, policy) {
        Some(Ordering::Greater) => Ok(Ok(Some(VertexCandidate2 {
            cycle: cycle_index,
            first_vertex,
            second_vertex,
            point: first.point_at(&time),
            time,
        }))),
        Some(Ordering::Less | Ordering::Equal) => Ok(Ok(None)),
        None => Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
}

/// Evaluate the intersection of the preceding and current supports at absolute time. Parallel
/// supports, unresolved orientation and failed division propagate from trajectory construction.
pub(super) fn active_vertex_point(
    supports: &[MovingSupport2],
    cycle: &ActiveWavefrontCycle2,
    vertex: usize,
    time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Point2, StraightSkeletonBlocker2>> {
    let count = cycle.source_edges.len();
    let previous = cycle.source_edges[(vertex + count - 1) % count];
    let current = cycle.source_edges[vertex];
    Ok(
        vertex_trajectory(&supports[previous], &supports[current], policy)?
            .map(|trajectory| trajectory.point_at(time)),
    )
}

/// Join the colliding vertex paths at one event node and split the parent into cyclic pieces
/// between consecutive hits. Merge codirected supports and finish two-support pieces with a
/// terminal ridge when their opposition and coincidence are established.
pub(super) fn apply_general_vertex_cluster(
    cycles: &mut Vec<ActiveWavefrontCycle2>,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    candidate: &VertexClusterCandidate2,
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    let cycle = cycles.remove(candidate.cycle);
    let count = cycle.source_edges.len();
    if candidate.vertices.len() < 2 {
        return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
    }
    let mut vertices = require_slots(storage::copy(&candidate.vertices))?;
    vertices.sort_unstable();
    vertices.dedup();
    let mut incident_source_edges = require_slots(workspace(vertices.len().saturating_mul(2)))?;
    for vertex in vertices.iter().copied() {
        incident_source_edges.push(cycle.source_edges[(vertex + count - 1) % count]);
        incident_source_edges.push(cycle.source_edges[vertex]);
    }
    incident_source_edges.sort_unstable();
    incident_source_edges.dedup();
    let node = nodes.len();
    require_slots(storage::push(
        nodes,
        StraightSkeletonNode2 {
            point: candidate.point.clone(),
            time: candidate.time.clone(),
            kind: StraightSkeletonNodeKind2::VertexEvent {
                incident_source_edges,
                collapsed_source_edges: Vec::new(),
            },
        },
    ))?;
    for vertex in vertices.iter().copied() {
        let pair = (
            cycle.source_edges[(vertex + count - 1) % count],
            cycle.source_edges[vertex],
        );
        add_arc(
            arcs,
            cycle.vertex_start_nodes[vertex],
            node,
            StraightSkeletonArcKind2::VertexBisector {
                left_source_edge: pair.0,
                right_source_edge: pair.1,
            },
        )?;
    }

    let mut outputs = require_slots(workspace(vertices.len()))?;
    for (index, vertex) in vertices.iter().copied().enumerate() {
        let next_vertex = vertices[(index + 1) % vertices.len()];
        let end = (next_vertex + count - 1) % count;
        outputs.push(split_active_cycle(&cycle, vertex, end, node)?);
    }
    for output in &mut outputs {
        if merge_codirected_coincident_edges(output, supports, policy).is_none() {
            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
        }
    }
    for output in outputs.into_iter().rev() {
        match output.source_edges.len() {
            0 | 1 => {}
            2 => {
                match supports_are_opposed_and_coincident(
                    &supports[output.source_edges[0]],
                    &supports[output.source_edges[1]],
                    &candidate.time,
                    policy,
                ) {
                    Some(true) => {}
                    Some(false) => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
                    None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
                }
                add_arc(
                    arcs,
                    output.vertex_start_nodes[0],
                    output.vertex_start_nodes[1],
                    StraightSkeletonArcKind2::TerminalRidge,
                )?;
            }
            _ => cycles.insert(candidate.cycle, output),
        }
    }
    Ok(Ok(()))
}

/// Repeatedly drop the outgoing edge and its start node at adjacent identical oriented lines.
/// Return whether any seam was removed, or None when a relation is unresolved. The builder owns
/// any partially updated cycle.
pub(super) fn merge_codirected_coincident_edges(
    cycle: &mut ActiveWavefrontCycle2,
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> Option<bool> {
    let mut changed = false;
    loop {
        let count = cycle.source_edges.len();
        if count <= 1 {
            return Some(changed);
        }
        let mut merged = None;
        for vertex in 0..count {
            let previous = cycle.source_edges[(vertex + count - 1) % count];
            let current = cycle.source_edges[vertex];
            match supports_are_codirected_and_coincident(
                &supports[previous],
                &supports[current],
                policy,
            ) {
                Some(true) => {
                    merged = Some(vertex);
                    break;
                }
                Some(false) => {}
                None => return None,
            }
        }
        let Some(vertex) = merged else {
            return Some(changed);
        };
        cycle.source_edges.remove(vertex);
        cycle.vertex_start_nodes.remove(vertex);
        changed = true;
    }
}

/// Check equality of the two inward unit normals and of the constants at time zero. With unit-
/// speed motion this equality persists at later times.
pub(super) fn supports_are_codirected_and_coincident(
    first: &MovingSupport2,
    second: &MovingSupport2,
    policy: &CurveContext,
) -> Option<bool> {
    let normal_x_difference = &first.normal_x - &second.normal_x;
    let normal_y_difference = &first.normal_y - &second.normal_y;
    let constant_difference = &first.constant - &second.constant;
    coincident_line_coefficients([
        real_sign(&normal_x_difference, policy),
        real_sign(&normal_y_difference, policy),
        real_sign(&constant_difference, policy),
    ])
}

/// Connect the reflex trajectory to a new split node. Both child cycles retain the hit support and
/// start their new vertex there. Two simultaneous splits can leave a terminal
/// child between them. Its supports must oppose one another at the split
/// time and both endpoints must lie on the common line at that same time.
pub(super) fn apply_general_split_event(
    cycles: &mut Vec<ActiveWavefrontCycle2>,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    split: &SplitCandidate2,
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    let cycle = cycles.remove(split.cycle);
    let count = cycle.source_edges.len();
    let previous_vertex = (split.vertex + count - 1) % count;
    let left_source_edge = cycle.source_edges[previous_vertex];
    let right_source_edge = cycle.source_edges[split.vertex];
    let hit_source_edge = cycle.source_edges[split.target_edge];
    let node = nodes.len();
    require_slots(storage::push(
        nodes,
        StraightSkeletonNode2 {
            point: split.point.clone(),
            time: split.time.clone(),
            kind: StraightSkeletonNodeKind2::SplitEvent {
                left_source_edge,
                right_source_edge,
                hit_source_edge,
            },
        },
    ))?;
    add_arc(
        arcs,
        cycle.vertex_start_nodes[split.vertex],
        node,
        StraightSkeletonArcKind2::VertexBisector {
            left_source_edge,
            right_source_edge,
        },
    )?;

    let first = split_active_cycle(&cycle, split.vertex, split.target_edge, node)?;
    let second = split_active_cycle(&cycle, split.target_edge, previous_vertex, node)?;
    // Insert in reverse to keep the original traversal order.
    for child in [second, first] {
        match child.source_edges.as_slice() {
            [] | [_] => return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
            [a, b] => {
                let endpoints = [child.vertex_start_nodes[0], child.vertex_start_nodes[1]];
                let lines = (supports[*a].line_equation(), supports[*b].line_equation());
                if let Err(blocker) =
                    add_terminal_ridge(nodes, arcs, endpoints, lines, &split.time, policy)?
                {
                    return Ok(Err(blocker));
                }
            }
            _ => require_slots(storage::insert(cycles, split.cycle, child))?,
        }
    }
    Ok(Ok(()))
}

/// Copy the inclusive forward range of a nonempty cycle in traversal order.
/// Both positions must be live. The new junction replaces the first start
/// node and all others keep their previous graph indices.
fn split_active_cycle(
    source: &ActiveWavefrontCycle2,
    start: usize,
    end: usize,
    split_node: usize,
) -> CurveResult<ActiveWavefrontCycle2> {
    let count = source.source_edges.len();
    let len = if end >= start {
        end - start + 1
    } else {
        count - start + end + 1
    };
    let mut source_edges = require_slots(workspace(len))?;
    let mut vertex_start_nodes = require_slots(workspace(len))?;
    for offset in 0..len {
        let index = (start + offset) % count;
        source_edges.push(source.source_edges[index]);
        vertex_start_nodes.push(if offset == 0 {
            split_node
        } else {
            source.vertex_start_nodes[index]
        });
    }
    Ok(ActiveWavefrontCycle2 {
        source_edges,
        vertex_start_nodes,
    })
}

/// First position of the run of adjacent collapsed positions containing
/// `index` in a cycle of `len` positions. Adjacent edges that collapse at the
/// same time meet at one point, the only point their two non-parallel moving
/// lines share then, so a run gets one node. A run covering the whole cycle
/// collapses to one point; position 0 names it.
fn collapse_run_start(collapsed: &BTreeSet<usize>, len: usize, index: usize) -> usize {
    if collapsed.len() == len {
        return 0;
    }
    let mut start = index;
    while collapsed.contains(&((start + len - 1) % len)) {
        start = (start + len - 1) % len;
    }
    start
}

/// Apply edge-only groups in descending cycle index order. Adjacent collapses share a node.
/// Surviving vertices inherit the old or bridged start nodes; two endpoints of a terminal segment
/// are joined by a ridge.
pub(super) fn apply_general_edge_events(
    cycles: &mut Vec<ActiveWavefrontCycle2>,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    events: &[GeneralLineEvent2],
    time: &Real,
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    let mut by_cycle = BTreeMap::<usize, Vec<EdgeEventCandidate2>>::new();
    for event in events {
        let GeneralLineEvent2::Edge { cycle, candidate } = event else {
            unreachable!()
        };
        require_slots(storage::push(
            by_cycle.entry(*cycle).or_default(),
            candidate.clone(),
        ))?;
    }
    for (cycle_index, mut collapsing) in by_cycle.into_iter().rev() {
        collapsing.sort_by_key(|candidate| candidate.active_index);
        let cycle = cycles.remove(cycle_index);
        let count = cycle.source_edges.len();
        let mut removed = BTreeSet::new();
        let mut event_node_by_edge = BTreeMap::new();
        let mut event_nodes = Vec::new();
        let positions = collapsing
            .iter()
            .map(|candidate| candidate.active_index)
            .collect::<BTreeSet<_>>();
        let mut run_node = BTreeMap::<usize, usize>::new();
        for candidate in &collapsing {
            removed.insert(candidate.active_index);
            let collapsed = cycle.source_edges[candidate.active_index];
            let run = collapse_run_start(&positions, count, candidate.active_index);
            let node = if let Some(&node) = run_node.get(&run) {
                merge_collapsed_edge(nodes, node, collapsed)?;
                node
            } else {
                let node = match event_node(
                    nodes,
                    &mut event_nodes,
                    candidate.point.clone(),
                    time.clone(),
                    collapsed,
                    policy,
                )? {
                    Ok(node) => node,
                    Err(blocker) => return Ok(Err(blocker)),
                };
                run_node.insert(run, node);
                node
            };
            event_node_by_edge.insert(candidate.active_index, node);
            for vertex in [candidate.active_index, (candidate.active_index + 1) % count] {
                add_arc(
                    arcs,
                    cycle.vertex_start_nodes[vertex],
                    node,
                    StraightSkeletonArcKind2::VertexBisector {
                        left_source_edge: cycle.source_edges[(vertex + count - 1) % count],
                        right_source_edge: cycle.source_edges[vertex],
                    },
                )?;
            }
        }
        let mut survivors = require_slots(workspace(count - removed.len()))?;
        survivors.extend((0..count).filter(|index| !removed.contains(index)));
        if survivors.len() <= 1 {
            continue;
        }
        if survivors.len() == 2
            && let [a, b] = event_nodes.as_slice()
        {
            // Both runs already supplied their endpoints. Preserve graph order.
            add_arc(arcs, *a, *b, StraightSkeletonArcKind2::TerminalRidge)?;
            continue;
        }
        let mut source_edges = require_slots(workspace(survivors.len()))?;
        source_edges.extend(survivors.iter().map(|index| cycle.source_edges[*index]));
        let mut vertex_start_nodes = require_slots(workspace(survivors.len()))?;
        for (new_index, old_index) in survivors.iter().copied().enumerate() {
            let previous_old = survivors[(new_index + survivors.len() - 1) % survivors.len()];
            if (previous_old + 1) % count == old_index {
                vertex_start_nodes.push(cycle.vertex_start_nodes[old_index]);
                continue;
            }
            let mut cursor = (previous_old + 1) % count;
            let mut bridge_node = None;
            while cursor != old_index {
                if let Some(node) = event_node_by_edge.get(&cursor) {
                    bridge_node = Some(*node);
                }
                cursor = (cursor + 1) % count;
            }
            let Some(bridge_node) = bridge_node else {
                return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
            };
            vertex_start_nodes.push(bridge_node);
        }
        if let [first, second] = source_edges.as_slice() {
            // A split in this group can already have started one of the two
            // junctions. The collapse list alone then gives just one endpoint.
            let mut endpoints = [vertex_start_nodes[0], vertex_start_nodes[1]];
            endpoints.sort_unstable();
            if endpoints[0] == endpoints[1] || event_nodes.len() != 1 {
                return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
            }
            let lines = (
                supports[*first].line_equation(),
                supports[*second].line_equation(),
            );
            if let Err(blocker) = add_terminal_ridge(nodes, arcs, endpoints, lines, time, policy)? {
                return Ok(Err(blocker));
            }
            continue;
        }
        let next_cycle = ActiveWavefrontCycle2 {
            source_edges,
            vertex_start_nodes,
        };
        match finish_terminal_parallel_cycle(supports, &next_cycle, nodes, arcs, time, policy)? {
            Ok(true) => {}
            Ok(false) => cycles.insert(cycle_index, next_cycle),
            Err(blocker) => return Ok(Err(blocker)),
        }
    }
    Ok(Ok(()))
}

/// Remove completed terminal components in reverse index order. Leave nonterminal cycles live and
/// return the first failure to the owning build.
pub(super) fn finish_terminal_cycles(
    cycles: &mut Vec<ActiveWavefrontCycle2>,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    time: &Real,
    supports: &[MovingSupport2],
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    for cycle_index in (0..cycles.len()).rev() {
        match finish_terminal_parallel_cycle(
            supports,
            &cycles[cycle_index],
            nodes,
            arcs,
            time,
            policy,
        )? {
            Ok(true) => {
                cycles.remove(cycle_index);
            }
            Ok(false) => {}
            Err(blocker) => return Ok(Err(blocker)),
        }
    }
    Ok(Ok(()))
}

/// Finish a wavefront component whose entire support set has collapsed onto
/// coincident opposing supports at the current event time.
///
/// The one-dimensional terminal wavefront is materialized edge by edge. This
/// covers a single vertex-event point (an L or cross) as well as several exact
/// contact points joined by collapsed wavefront edges (a U or T).
pub(super) fn finish_terminal_parallel_cycle(
    supports: &[MovingSupport2],
    cycle: &ActiveWavefrontCycle2,
    nodes: &mut Vec<StraightSkeletonNode2>,
    arcs: &mut Vec<StraightSkeletonArc2>,
    time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<bool, StraightSkeletonBlocker2>> {
    let count = cycle.source_edges.len();
    match terminal_support_set(&cycle.source_edges, supports, time, policy) {
        Some(true) => {}
        Some(false) => return Ok(Ok(false)),
        None => {
            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
        }
    }

    let mut finite_vertices = Vec::<(usize, Point2)>::new();
    let mut boundary_nodes = require_slots(storage::defaults(count))?;

    for (vertex, boundary_node) in boundary_nodes.iter_mut().enumerate() {
        let previous = cycle.source_edges[(vertex + count - 1) % count];
        let current = cycle.source_edges[vertex];
        let first = &supports[previous];
        let second = &supports[current];
        let determinant = &first.normal_x * &second.normal_y - &first.normal_y * &second.normal_x;
        match real_sign(&determinant, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {
                let trajectory = match vertex_trajectory(first, second, policy)? {
                    Ok(trajectory) => trajectory,
                    Err(blocker) => return Ok(Err(blocker)),
                };
                require_slots(storage::push(
                    &mut finite_vertices,
                    (vertex, trajectory.point_at(time)),
                ))?;
            }
            Some(RealSign::Zero) => {
                match supports_are_opposed_and_coincident(first, second, time, policy) {
                    Some(true) => {
                        let start_node = cycle.vertex_start_nodes[vertex];
                        if nodes[start_node].time != *time {
                            match compare_reals(&nodes[start_node].time, time, policy) {
                                Some(Ordering::Equal) => {}
                                Some(_) => {
                                    return Ok(Err(
                                        StraightSkeletonBlocker2::DegenerateSimultaneousEvents,
                                    ));
                                }
                                None => {
                                    return Ok(Err(
                                        StraightSkeletonBlocker2::UncertainEventOrdering,
                                    ));
                                }
                            }
                        }
                        *boundary_node = Some(start_node);
                    }
                    Some(false) => {
                        return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
                    }
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                }
            }
            None => {
                return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
            }
        }
    }

    if finite_vertices.is_empty() {
        return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
    }

    let mut point_nodes = Vec::new();
    for (vertex, point) in finite_vertices {
        let known = match find_event_node(nodes, point_nodes.iter().copied(), &point, time, policy)
        {
            Ok(found) => found,
            Err(blocker) => return Ok(Err(blocker)),
        };
        let event_node = if let Some(node) = known {
            node
        } else {
            let mut incident_source_edges = Vec::new();
            for source_edge in cycle.source_edges.iter().copied() {
                let support = &supports[source_edge];
                let residual = &support.normal_x * point.x() + &support.normal_y * point.y()
                    - &support.constant
                    - time;
                match real_sign(&residual, policy) {
                    Some(RealSign::Zero) => {
                        require_slots(storage::push(&mut incident_source_edges, source_edge))?
                    }
                    Some(RealSign::Positive | RealSign::Negative) => {}
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                }
            }
            incident_source_edges.sort_unstable();
            incident_source_edges.dedup();
            let node =
                match terminal_vertex_node(nodes, point, time, incident_source_edges, policy)? {
                    Ok(node) => node,
                    Err(blocker) => return Ok(Err(blocker)),
                };
            require_slots(storage::push(&mut point_nodes, node))?;
            node
        };
        boundary_nodes[vertex] = Some(event_node);
        let previous = cycle.source_edges[(vertex + count - 1) % count];
        let current = cycle.source_edges[vertex];
        add_arc(
            arcs,
            cycle.vertex_start_nodes[vertex],
            event_node,
            StraightSkeletonArcKind2::VertexBisector {
                left_source_edge: previous,
                right_source_edge: current,
            },
        )?;
    }

    // The collapsed wavefront is a degenerate polygon traced around a tree.
    // One of its edges can pass through another final node that is not a
    // vertex of the cycle (a multi-way vertex event in its interior), so each
    // ridge is split at the final nodes strictly inside it. Joining the two
    // ends directly would close a cycle.
    let final_nodes = boundary_nodes
        .iter()
        .flatten()
        .copied()
        .collect::<BTreeSet<_>>();
    for source_edge_index in 0..count {
        let Some(start_node) = boundary_nodes[source_edge_index] else {
            return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
        };
        let Some(end_node) = boundary_nodes[(source_edge_index + 1) % count] else {
            return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
        };
        if start_node == end_node {
            continue;
        }
        let a = nodes[start_node].point.clone();
        let b = nodes[end_node].point.clone();
        let (dx, dy) = (b.x() - a.x(), b.y() - a.y());
        let length = &dx * &dx + &dy * &dy;
        let mut interior = Vec::new();
        for &node in &final_nodes {
            if node == start_node || node == end_node {
                continue;
            }
            let c = &nodes[node].point;
            let (cx, cy) = (c.x() - a.x(), c.y() - a.y());
            let cross = &dx * &cy - &dy * &cx;
            match real_sign(&cross, policy) {
                Some(RealSign::Zero) => {}
                Some(_) => continue,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let along = &dx * &cx + &dy * &cy;
            let beyond = &along - &length;
            match (real_sign(&along, policy), real_sign(&beyond, policy)) {
                (Some(RealSign::Positive), Some(RealSign::Negative)) => {
                    require_slots(storage::push(&mut interior, (along, node)))?
                }
                (Some(_), Some(_)) => {}
                _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
        }
        let mut order = require_slots(workspace(interior.len()))?;
        for (along, node) in interior {
            let mut position = order.len();
            for (index, (other, _)) in order.iter().enumerate() {
                match compare_reals(&along, other, policy) {
                    Some(Ordering::Less) => {
                        position = index;
                        break;
                    }
                    Some(_) => {}
                    None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
                }
            }
            order.insert(position, (along, node));
        }
        let mut previous = start_node;
        for node in order.into_iter().map(|(_, node)| node).chain([end_node]) {
            add_arc(
                arcs,
                previous,
                node,
                StraightSkeletonArcKind2::TerminalRidge,
            )?;
            previous = node;
        }
    }
    Ok(Ok(true))
}

/// Advance a validated convex line ring by successive edge collapses. Group equal event times,
/// identify adjacent runs by original support order, and propagate start nodes for surviving
/// pairs. Scalar failures and blocked scheduling return before graph publication.
pub(super) fn build_convex_straight_skeleton(
    supports: &[MovingSupport2],
    source_lines: &[&crate::LineSeg2],
    policy: &CurveContext,
) -> CurveResult<Result<(StraightSkeleton2, usize, usize), SkeletonBuildBlock>> {
    let source_edge_count = supports.len();
    let mut nodes = source_nodes(source_lines.iter().map(|line| line.start()))?;
    let mut arcs = Vec::new();
    let mut active = (0..source_edge_count).collect::<Vec<_>>();
    let mut pair_start = BTreeMap::new();
    for index in 0..source_edge_count {
        pair_start.insert(
            (
                active[(index + source_edge_count - 1) % source_edge_count],
                active[index],
            ),
            index,
        );
    }

    let mut current_time = Real::zero();
    let mut event_count = 0usize;
    let mut simultaneous_event_count = 0usize;

    while active.len() >= 3 {
        let mut candidates = Vec::with_capacity(active.len());
        for active_index in 0..active.len() {
            match edge_event_candidate(supports, &active, active_index, &current_time, policy)? {
                Ok(Some(candidate)) => candidates.push(candidate),
                Ok(None) => {}
                Err(blocker) => {
                    return Ok(Err((
                        StraightSkeletonStage2::EventScheduling,
                        blocker,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            }
        }
        let Some(mut minimum_time) = candidates.first().map(|candidate| candidate.time.clone())
        else {
            return Ok(Err((
                StraightSkeletonStage2::EventScheduling,
                StraightSkeletonBlocker2::MissingFutureEvent,
                event_count,
                simultaneous_event_count,
            )));
        };
        for candidate in candidates.iter().skip(1) {
            match compare_reals(&candidate.time, &minimum_time, policy) {
                Some(Ordering::Less) => minimum_time = candidate.time.clone(),
                Some(_) => {}
                None => {
                    return Ok(Err((
                        StraightSkeletonStage2::EventScheduling,
                        StraightSkeletonBlocker2::UncertainEventOrdering,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            }
        }

        let mut collapsing = Vec::new();
        for candidate in candidates {
            match compare_reals(&candidate.time, &minimum_time, policy) {
                Some(Ordering::Equal) => collapsing.push(candidate),
                Some(_) => {}
                None => {
                    return Ok(Err((
                        StraightSkeletonStage2::EventScheduling,
                        StraightSkeletonBlocker2::UncertainEventOrdering,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            }
        }
        if collapsing.len() > 1 {
            simultaneous_event_count += 1;
        }
        event_count += 1;

        let old_pair_start = pair_start.clone();
        let mut removed = BTreeSet::new();
        let mut event_nodes = Vec::new();
        // Each run of adjacent collapsed edges gets one node (see
        // `collapse_run_start`), identified structurally rather than by
        // comparing coordinates, which differ in form and can carry several
        // edge-length radicals.
        let collapsed_positions = collapsing
            .iter()
            .map(|candidate| candidate.active_index)
            .collect::<BTreeSet<_>>();
        let mut run_node = BTreeMap::<usize, usize>::new();
        let mut collapse_node = BTreeMap::<usize, usize>::new();
        for candidate in &collapsing {
            let index = candidate.active_index;
            let previous = active[(index + active.len() - 1) % active.len()];
            let collapsed = active[index];
            let next = active[(index + 1) % active.len()];
            removed.insert(collapsed);

            let run_start = collapse_run_start(&collapsed_positions, active.len(), index);
            let node = if let Some(&node) = run_node.get(&run_start) {
                merge_collapsed_edge(&mut nodes, node, collapsed)?;
                node
            } else {
                let node = match event_node(
                    &mut nodes,
                    &mut event_nodes,
                    candidate.point.clone(),
                    minimum_time.clone(),
                    collapsed,
                    policy,
                )? {
                    Ok(node) => node,
                    Err(blocker) => {
                        return Ok(Err((
                            StraightSkeletonStage2::EventScheduling,
                            blocker,
                            event_count,
                            simultaneous_event_count,
                        )));
                    }
                };
                run_node.insert(run_start, node);
                node
            };
            collapse_node.insert(collapsed, node);
            for pair in [(previous, collapsed), (collapsed, next)] {
                let Some(start_node) = old_pair_start.get(&pair).copied() else {
                    continue;
                };
                add_arc(
                    &mut arcs,
                    start_node,
                    node,
                    StraightSkeletonArcKind2::VertexBisector {
                        left_source_edge: pair.0,
                        right_source_edge: pair.1,
                    },
                )?;
            }
        }

        let next_active = active
            .iter()
            .copied()
            .filter(|support| !removed.contains(support))
            .collect::<Vec<_>>();
        current_time = minimum_time;

        if next_active.len() <= 1 {
            active = next_active;
            break;
        }
        if next_active.len() == 2 {
            let unique = event_nodes
                .iter()
                .copied()
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect::<Vec<_>>();
            if unique.len() == 2 {
                add_arc(
                    &mut arcs,
                    unique[0],
                    unique[1],
                    StraightSkeletonArcKind2::TerminalRidge,
                )?;
            }
            active = next_active;
            break;
        }

        let mut next_pair_start = BTreeMap::new();
        for index in 0..next_active.len() {
            let pair = (
                next_active[(index + next_active.len() - 1) % next_active.len()],
                next_active[index],
            );
            if let Some(node) = old_pair_start.get(&pair).copied() {
                next_pair_start.insert(pair, node);
                continue;
            }
            // The new vertex starts where the edge that followed `pair.0`
            // collapsed.
            let position = active
                .iter()
                .position(|&support| support == pair.0)
                .expect("surviving support was active");
            if let Some(&node) = collapse_node.get(&active[(position + 1) % active.len()]) {
                next_pair_start.insert(pair, node);
                continue;
            }
            let trajectory = match vertex_trajectory(&supports[pair.0], &supports[pair.1], policy)?
            {
                Ok(trajectory) => trajectory,
                Err(blocker) => {
                    return Ok(Err((
                        StraightSkeletonStage2::WavefrontPreparation,
                        blocker,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            };
            let point = trajectory.point_at(&current_time);
            let node = match find_event_node(
                &nodes,
                event_nodes.iter().copied(),
                &point,
                &current_time,
                policy,
            )
            .and_then(|node| node.ok_or(StraightSkeletonBlocker2::InvalidSplitTopology))
            {
                Ok(node) => node,
                Err(blocker) => {
                    return Ok(Err((
                        StraightSkeletonStage2::EventScheduling,
                        blocker,
                        event_count,
                        simultaneous_event_count,
                    )));
                }
            };
            next_pair_start.insert(pair, node);
        }
        active = next_active;
        pair_start = next_pair_start;
    }

    let _ = active;
    Ok(Ok((
        StraightSkeleton2 {
            nodes,
            arcs,
            source_edge_count,
            maximum_time: current_time,
        },
        event_count,
        simultaneous_event_count,
    )))
}

/// Solve the two equations n·p = c + t for the affine position of a wavefront vertex. Parallel
/// unit normals give a typed blocker and an undecided determinant blocks the relation.
pub(super) fn vertex_trajectory(
    first: &MovingSupport2,
    second: &MovingSupport2,
    policy: &CurveContext,
) -> CurveResult<Result<VertexTrajectory2, StraightSkeletonBlocker2>> {
    let determinant = &first.normal_x * &second.normal_y - &first.normal_y * &second.normal_x;
    match real_sign(&determinant, policy) {
        Some(RealSign::Positive | RealSign::Negative) => {}
        Some(RealSign::Zero) => {
            return Ok(Err(StraightSkeletonBlocker2::ParallelWavefrontSupports {
                first_source_edge: first.source_edge,
                second_source_edge: second.source_edge,
            }));
        }
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }

    let origin_x = ((&first.constant * &second.normal_y) - (&first.normal_y * &second.constant))
        / &determinant;
    let origin_y = ((&first.normal_x * &second.constant) - (&first.constant * &second.normal_x))
        / &determinant;
    let velocity_x = (&second.normal_y - &first.normal_y) / &determinant;
    let velocity_y = (&first.normal_x - &second.normal_x) / determinant;
    Ok(Ok(VertexTrajectory2 {
        origin_x: origin_x?,
        origin_y: origin_y?,
        velocity_x: velocity_x?,
        velocity_y: velocity_y?,
    }))
}

/// Solve equality of the adjacent endpoint trajectories along their shared moving edge. A past
/// event is discarded, a present or continuously coincident event fails to advance, and an
/// undecided comparison blocks scheduling.
pub(super) fn edge_event_candidate(
    supports: &[MovingSupport2],
    active: &[usize],
    active_index: usize,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Option<EdgeEventCandidate2>, StraightSkeletonBlocker2>> {
    let previous = active[(active_index + active.len() - 1) % active.len()];
    let edge = active[active_index];
    let next = active[(active_index + 1) % active.len()];
    let left = match vertex_trajectory(&supports[previous], &supports[edge], policy)? {
        Ok(trajectory) => trajectory,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let right = match vertex_trajectory(&supports[edge], &supports[next], policy)? {
        Ok(trajectory) => trajectory,
        Err(blocker) => return Ok(Err(blocker)),
    };

    // Both trajectories are intersections with the moving line of `edge`, so
    // their difference stays parallel to that line for every time. It is
    // zero exactly when its component along the line's direction (-n_y, n_x)
    // is zero; no second coordinate needs checking. Testing both Cartesian
    // components instead would require proving an exact zero across several
    // edge-length radicals, which exact arithmetic cannot always do.
    let direction_x = -&supports[edge].normal_y;
    let direction_y = &supports[edge].normal_x;
    let along = |x: &Real, y: &Real| x * &direction_x + y * direction_y;
    let delta_origin = along(
        &(&left.origin_x - &right.origin_x),
        &(&left.origin_y - &right.origin_y),
    );
    let delta_velocity = along(
        &(&left.velocity_x - &right.velocity_x),
        &(&left.velocity_y - &right.velocity_y),
    );
    let time = match solve_collision_coordinate(&delta_origin, &delta_velocity, policy)? {
        CollisionCoordinate::Time(time) => time,
        CollisionCoordinate::Coincident => {
            return Ok(Err(StraightSkeletonBlocker2::NonAdvancingEvent));
        }
        CollisionCoordinate::Never => return Ok(Ok(None)),
        CollisionCoordinate::Uncertain => {
            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
        }
    };
    match compare_reals(&time, current_time, policy) {
        Some(Ordering::Greater) => Ok(Ok(Some(EdgeEventCandidate2 {
            active_index,
            point: left.point_at(&time),
            time,
        }))),
        Some(Ordering::Less) => Ok(Ok(None)),
        Some(Ordering::Equal) => Ok(Err(StraightSkeletonBlocker2::NonAdvancingEvent)),
        None => Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
}

/// Regression witnesses for terminal classification in the line wavefront.
#[cfg(test)]
mod tests {
    use super::*;

    /// Parallel vertices of a moving horizontal edge have equal velocities.
    /// Unknown horizontal separation blocks its collapse decision. An independent
    /// vertical separation can still rule out a meeting between two vertices.
    #[test]
    fn collision_candidates_preserve_unresolved_separation() {
        let policy = CurveContext::STRICT;
        let now = Real::zero();
        let line = |source_edge, nx, ny, constant| MovingSupport2 {
            source_edge,
            normal_x: Real::from(nx),
            normal_y: Real::from(ny),
            constant,
        };
        let mut supports = [
            line(0, 1, 0, Real::zero()),
            line(1, 0, 1, Real::zero()),
            line(2, 1, 0, crate::test_support::terminally_unresolved_zero()),
            line(3, 0, 1, Real::zero()),
        ];
        let cycle = ActiveWavefrontCycle2 {
            source_edges: (0..4).collect(),
            vertex_start_nodes: (0..4).collect(),
        };
        assert!(matches!(
            edge_event_candidate(&supports, &cycle.source_edges, 1, &now, &policy).unwrap(),
            Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)
        ));
        assert!(matches!(
            vertex_collision_candidate(&supports, &cycle, 0, 1, 3, &now, &policy).unwrap(),
            Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)
        ));
        supports[3].constant = Real::one();
        assert!(matches!(
            vertex_collision_candidate(&supports, &cycle, 0, 1, 3, &now, &policy).unwrap(),
            Ok(None)
        ));
        // The vertical trajectories t and -t meet only at the current time.
        // No future vertex collision is possible, whatever the x separation.
        supports[3].normal_y = -Real::one();
        supports[3].constant = Real::zero();
        assert!(matches!(
            vertex_collision_candidate(&supports, &cycle, 0, 1, 3, &now, &policy).unwrap(),
            Ok(None)
        ));
    }

    /// A possible opposing partner leaves terminal collapse undecided. A proved
    /// partner suffices even when another candidate is unresolved, and a support
    /// with no possible partner disproves collapse for the entire cycle.
    #[test]
    fn terminal_support_pairing_preserves_unknown_and_decisive_witnesses() {
        let policy = CurveContext::STRICT;
        let time = Real::one();
        let hidden_zero = crate::test_support::terminally_unresolved_zero();
        let line = |source_edge, nx, ny, constant| MovingSupport2 {
            source_edge,
            normal_x: Real::from(nx),
            normal_y: Real::from(ny),
            constant,
        };
        let supports = [
            line(0, 1, 0, -Real::one()),
            line(1, -1, 0, &hidden_zero - Real::one()),
            line(2, -1, 0, -Real::one()),
            line(3, 1, 0, -hidden_zero - Real::one()),
            line(4, 0, 1, -Real::one()),
        ];
        assert_eq!(
            supports_are_opposed_and_coincident(&supports[0], &supports[1], &time, &policy),
            None
        );
        for indices in [[0, 1], [1, 0]] {
            assert_eq!(
                terminal_support_set(&indices, &supports, &time, &policy),
                None
            );
        }
        assert_eq!(
            terminal_support_set(&[0, 1, 2, 3], &supports, &time, &policy),
            Some(true)
        );
        for indices in [[0, 1, 4], [4, 1, 0]] {
            assert_eq!(
                terminal_support_set(&indices, &supports, &time, &policy),
                Some(false)
            );
        }
        // A mixed group of edge and reflex events must see the indecision before
        // removing a cycle or publishing any terminal ridge.
        let cycle = ActiveWavefrontCycle2 {
            source_edges: vec![0, 1],
            vertex_start_nodes: vec![0, 1],
        };
        let mut nodes = Vec::new();
        let mut arcs = Vec::new();
        assert_eq!(
            finish_terminal_parallel_cycle(
                &supports, &cycle, &mut nodes, &mut arcs, &time, &policy
            )
            .unwrap(),
            Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)
        );
        assert!(nodes.is_empty() && arcs.is_empty());
    }

    /// Two residual supports after a vertex collision can be proved inconsistent
    /// or can be unresolved. Only the first case proves the split topology invalid.
    #[test]
    fn vertex_cluster_reports_unresolved_terminal_ridge() {
        for (constant, blocker) in [
            (
                crate::test_support::terminally_unresolved_zero() - Real::one(),
                StraightSkeletonBlocker2::UncertainWavefrontRelation,
            ),
            (Real::zero(), StraightSkeletonBlocker2::InvalidSplitTopology),
        ] {
            let supports = [1, -1, 1, -1]
                .into_iter()
                .enumerate()
                .map(|(i, nx)| MovingSupport2 {
                    source_edge: i,
                    normal_x: Real::from(nx),
                    normal_y: Real::zero(),
                    constant: if i == 3 {
                        constant.clone()
                    } else {
                        -Real::one()
                    },
                })
                .collect::<Vec<_>>();
            let mut cycles = vec![ActiveWavefrontCycle2 {
                source_edges: (0..4).collect(),
                vertex_start_nodes: (0..4).collect(),
            }];
            let mut nodes = (0..4)
                .map(|i| StraightSkeletonNode2 {
                    point: Point2::from_values(i as i32, 0),
                    time: Real::zero(),
                    kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex: i },
                })
                .collect::<Vec<_>>();
            let collision = VertexClusterCandidate2 {
                cycle: 0,
                vertices: vec![0, 2],
                time: Real::one(),
                point: Point2::from_values(0, 0),
            };
            assert_eq!(
                apply_general_vertex_cluster(
                    &mut cycles,
                    &mut nodes,
                    &mut Vec::new(),
                    &collision,
                    &supports,
                    &CurveContext::STRICT,
                )
                .unwrap(),
                Err(blocker)
            );
        }
    }
}
