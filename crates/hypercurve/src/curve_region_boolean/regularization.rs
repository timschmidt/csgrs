//! Select the material boundary from a split arrangement.
//!
//! Each oriented split has a left and a right face. The winding of each
//! source loop changes by its signed multiplicity when crossing from right
//! to left. A shared span contributes all its traversals but can supply
//! at most one output edge. Applying the fill rule on both sides removes
//! internal seams and orients the surviving boundary with material on the left.
//!
//! Pair replay supplies incidence and overlap correspondences. A side ray
//! supplies absolute windings, which can propagate through certified local
//! sectors. These decisions run under the context's active predicate policy.
//! A blocked ray alone proves neither absence of material nor zero winding.

use super::*;
use crate::bezier_region::add_ray_winding;
use hypersolve::BivariatePolynomial;

/// An unaddressable index space is a storage failure even with unlimited work.
fn index_overflow() -> ExactCurveError {
    ExactCurveError::blocked_unattributed(
        CurveOperation2::Boolean,
        UncertaintyReason::StorageUnavailable,
    )
}

/// Count flattened splits and their two oriented sides before reserving
/// either table. For every edge `e`, both `2*e` and `2*e+1` then fit.
pub(super) fn regularization_counts(
    mut lengths: impl Iterator<Item = usize>,
) -> ExactCurveResult<(usize, usize)> {
    let edges = lengths
        .try_fold(0usize, usize::checked_add)
        .ok_or_else(index_overflow)?;
    Ok((edges, edges.checked_mul(2).ok_or_else(index_overflow)?))
}

/// Reserve all slots before repeating a scalar, absent value or empty row.
/// The initial value must clone without allocating.
fn filled<T: Clone>(len: usize, value: T) -> ExactCurveResult<Vec<T>> {
    let mut slots = boolean_workspace(len)?;
    slots.resize(len, value);
    Ok(slots)
}

/// Append an arrangement entry whose total count depends on local incidence.
/// A refused growth discards the in-progress selection at the caller.
fn append<T>(row: &mut Vec<T>, value: T) -> ExactCurveResult<()> {
    ExactCurveError::decided(CurveOperation2::Boolean, crate::storage::push(row, value))
}

/// Reserve a complete run of equal-winding sector links before copying it.
fn append_links(links: &mut Vec<(usize, usize)>, pairs: &[(usize, usize)]) -> ExactCurveResult<()> {
    ExactCurveError::decided(
        CurveOperation2::Boolean,
        crate::storage::reserve_for_append(links, pairs.len()),
    )?;
    links.extend_from_slice(pairs);
    Ok(())
}

/// Record each equation in both directions, preserving discovery order.
/// Crossing from right to left adds the jump. A sector link adds zero.
fn link_faces(
    graph: &mut [Vec<RegularizedFaceAdjacency>],
    from: usize,
    to: usize,
    jump: usize,
    direction: i8,
) -> ExactCurveResult<()> {
    append(
        &mut graph[from],
        RegularizedFaceAdjacency {
            face: to,
            jump,
            direction,
        },
    )?;
    append(
        &mut graph[to],
        RegularizedFaceAdjacency {
            face: from,
            jump,
            direction: -direction,
        },
    )
}

impl CurveRegionSplitTopology {
    /// Allocate one slot per split in carrier order, including empty rows.
    /// The initial value is a flag or an absent decision with no owned storage.
    fn split_rows<T: Clone>(&self, value: T) -> ExactCurveResult<Vec<Vec<T>>> {
        let mut rows = boolean_workspace(self.split_fragments.len())?;
        for splits in &self.split_fragments {
            rows.push(filled(splits.len(), value.clone())?);
        }
        Ok(rows)
    }

    /// Rank the supplied splits for geometric probing, starting with
    /// certified segments. The edge table visits carriers and their splits
    /// in ascending order. Sorting the whole tuple preserves that order
    /// within each rank without a second sorting buffer. A refused line fit
    /// or table reservation blocks selection before any probe can run.
    pub(super) fn regularization_work(
        &self,
        edge_sources: &[(usize, usize)],
    ) -> ExactCurveResult<Vec<(u8, usize, usize)>> {
        let mut work = boolean_workspace(edge_sources.len())?;
        for &(carrier, split) in edge_sources {
            let fragment = &self.split_fragments[carrier][split].fragment;
            let rank = match fragment {
                _ if split_fragment_is_affine_line(fragment)? => 0,
                BezierSplitFragment2::AlgebraicChord(_) => 1,
                BezierSplitFragment2::AlgebraicCuspSemicircle(_) => 2,
                BezierSplitFragment2::Materialized { .. }
                | BezierSplitFragment2::RetainedBezier { .. } => 3,
                BezierSplitFragment2::AnalyticParallel(_)
                | BezierSplitFragment2::Polynomial(_)
                | BezierSplitFragment2::SelectedFiber(_) => 4,
            };
            work.push((rank, carrier, split));
        }
        work.sort_unstable();
        Ok(work)
    }
}

impl<'a> CurveRegionBooleanContext<'a> {
    /// Select each split of the first operand after complete unary pair replay.
    ///
    /// A proved simple material loop has a single filled side throughout.
    /// Otherwise pair coincident splits, choose their owner, and propagate
    /// winding jumps from affine side rays, exterior probes and remaining
    /// geometric seeds. Keep the narrower transverse equations separate so
    /// a contradiction involving a tangency need not invalidate both graphs.
    /// Rebuild inferred actions after disabling a contradictory component.
    ///
    /// Resource failures in a geometric seed stop propagation immediately.
    /// An exterior probe may bypass geometric blockers proved strictly
    /// beyond its first transverse event. A refused pair anywhere in the
    /// report blocks that probe before overlap or contact selection.
    /// A geometrically undecided split may inherit a neighbor's action at a degree-two
    /// authored continuation where no boundary crosses. A discarded duplicate
    /// cannot supply that proof. Unresolved splits block publication and
    /// inconsistent orientations are topology errors. Successor IDs refer
    /// to the flattened source splits, including slots for discarded edges.
    /// A count overflow or refused arrangement table blocks the whole
    /// selection. Check the work scope even for a known simple-loop side.
    pub(super) fn regularized_fragment_actions(
        &self,
        topology: &CurveRegionSplitTopology,
        simple_loop_filled_side: Option<bool>,
    ) -> ExactCurveResult<RegularizedFragmentSelection> {
        Self::check_reconstruction_work()?;
        let (edge_count, face_count) =
            regularization_counts(topology.split_fragments.iter().map(Vec::len))?;
        if let Some(filled_side_is_left) = simple_loop_filled_side {
            let action = if filled_side_is_left {
                RegionFragmentAction::Keep
            } else {
                RegionFragmentAction::KeepReversed
            };
            let actions = topology.split_rows(action)?;
            let successor_edge_ids = filled(edge_count, NO_REGULARIZED_EDGE)?;
            Self::check_reconstruction_work()?;
            return Ok(RegularizedFragmentSelection {
                actions,
                successor_edge_ids,
            });
        }

        let mut actions = topology.split_rows(None)?;
        let mut blockers = topology.split_rows(None)?;
        let vertex_count = topology
            .split_fragments
            .iter()
            .flatten()
            .flat_map(|split| [split.start_topology_vertex, split.end_topology_vertex])
            .flatten()
            .max()
            .map_or(Ok(0), |last| last.checked_add(1).ok_or_else(index_overflow))?;
        let mut incidents = filled(vertex_count, Vec::new())?;
        for (carrier_index, splits) in topology.split_fragments.iter().enumerate() {
            for (split_index, split) in splits.iter().enumerate() {
                for (vertex, is_start) in [
                    (split.start_topology_vertex, true),
                    (split.end_topology_vertex, false),
                ] {
                    let Some(vertex) = vertex else {
                        continue;
                    };
                    append(
                        &mut incidents[vertex],
                        (carrier_index, split_index, is_start),
                    )?;
                }
            }
        }
        let authored_successor = |incoming: (usize, usize), outgoing: (usize, usize)| {
            let (incoming_carrier, incoming_split) = incoming;
            let (outgoing_carrier, outgoing_split) = outgoing;
            if incoming_carrier == outgoing_carrier {
                return incoming_split.checked_add(1) == Some(outgoing_split);
            }
            if incoming_split.checked_add(1)
                != Some(topology.split_fragments[incoming_carrier].len())
                || outgoing_split != 0
            {
                return false;
            }
            let incoming = &self.data.carriers[incoming_carrier];
            let outgoing = &self.data.carriers[outgoing_carrier];
            if incoming.operand != outgoing.operand || incoming.loop_index != outgoing.loop_index {
                return false;
            }
            outgoing.fragment_index == incoming.fragment_index.saturating_add(1)
                || outgoing.fragment_index == 0
                    && !self.data.carriers.iter().any(|candidate| {
                        candidate.operand == incoming.operand
                            && candidate.loop_index == incoming.loop_index
                            && candidate.fragment_index > incoming.fragment_index
                    })
        };

        let mut edge_offsets = boolean_workspace(topology.split_fragments.len())?;
        let mut edge_sources = boolean_workspace(edge_count)?;
        for (carrier_index, splits) in topology.split_fragments.iter().enumerate() {
            edge_offsets.push(edge_sources.len());
            edge_sources.extend((0..splits.len()).map(|split_index| (carrier_index, split_index)));
        }
        let edge_index =
            |carrier_index: usize, split_index: usize| edge_offsets[carrier_index] + split_index;
        let left_face = |edge: usize| 2 * edge;
        let right_face = |edge: usize| 2 * edge + 1;
        let mut vertex_sector_links = Vec::new();
        let mut winding_sector_links = Vec::new();
        let mut transverse_winding_sector_links = Vec::new();

        // An authored continuation with no transverse event preserves both
        // local face sectors exactly.
        for (vertex, incident) in incidents.iter().enumerate() {
            // Several pair contacts can share one vertex. No single pair's
            // continuation theorem then owns the complete cyclic order.
            if incident.len() > 2
                && !topology.contact_candidates.contains_key(&vertex)
                && let Some(vertex_sectors) =
                    regularized_incident_ray_sectors(incident, topology, &edge_offsets, self)?
            {
                if vertex_sectors.distinct {
                    record_regularized_vertex_sectors(
                        &mut vertex_sector_links,
                        vertex,
                        &vertex_sectors.winding_links,
                    )?;
                }
                append_links(&mut winding_sector_links, &vertex_sectors.winding_links)?;
                append_links(
                    &mut transverse_winding_sector_links,
                    &vertex_sectors.winding_links,
                )?;
            }
            if incident.len() != 2
                || topology
                    .transverse_vertices
                    .get(vertex)
                    .copied()
                    .unwrap_or(false)
            {
                continue;
            }
            let (incoming, outgoing) = match (incident[0], incident[1]) {
                ((carrier, split, false), (next_carrier, next_split, true)) => {
                    ((carrier, split), (next_carrier, next_split))
                }
                ((next_carrier, next_split, true), (carrier, split, false)) => {
                    ((carrier, split), (next_carrier, next_split))
                }
                _ => continue,
            };
            if !authored_successor(incoming, outgoing) {
                continue;
            }
            let incoming = edge_index(incoming.0, incoming.1);
            let outgoing = edge_index(outgoing.0, outgoing.1);
            append(
                &mut winding_sector_links,
                (left_face(incoming), left_face(outgoing)),
            )?;
            append(
                &mut winding_sector_links,
                (right_face(incoming), right_face(outgoing)),
            )?;
        }

        let overlap_orientation_between_edges =
            |first_edge: usize, second_edge: usize| -> ExactCurveResult<Option<bool>> {
                let (first_carrier_index, first_split_index) = edge_sources[first_edge];
                let (second_carrier_index, second_split_index) = edge_sources[second_edge];
                let first_fragment =
                    &topology.split_fragments[first_carrier_index][first_split_index].fragment;
                let second_fragment =
                    &topology.split_fragments[second_carrier_index][second_split_index].fragment;
                let first_range = first_fragment.curve_region_parameter_range();
                let second_range = second_fragment.curve_region_parameter_range();
                let mut relation = None;
                for overlap in &topology.overlaps {
                    let ranges = if overlap.first_carrier_index == first_carrier_index
                        && overlap.second_carrier_index == second_carrier_index
                    {
                        Some((&overlap.first_range, &overlap.second_range))
                    } else if overlap.second_carrier_index == first_carrier_index
                        && overlap.first_carrier_index == second_carrier_index
                    {
                        Some((&overlap.second_range, &overlap.first_range))
                    } else {
                        None
                    };
                    let Some((first_overlap, second_overlap)) = ranges else {
                        continue;
                    };
                    if !self.data.carriers[first_carrier_index].range_contains_fragment(
                        first_overlap,
                        &first_range,
                        &self.data.policy,
                    )? || !self.data.carriers[second_carrier_index].range_contains_fragment(
                        second_overlap,
                        &second_range,
                        &self.data.policy,
                    )? {
                        continue;
                    }
                    let reversed = (overlap.orientation == CurveOverlapOrientation2::Reversed)
                        ^ self.data.carriers[first_carrier_index].reversed
                        ^ self.data.carriers[second_carrier_index].reversed;
                    match relation {
                        Some(existing) if existing != reversed => {
                            return Err(self.invalid(
                                first_carrier_index,
                                CurveError::Topology(
                                    "overlap orientations disagree at a contact sector".into(),
                                ),
                            ));
                        }
                        Some(_) => {}
                        None => relation = Some(reversed),
                    }
                }
                Ok(relation)
            };

        // Interior crossing and tangent certificates fix the local face
        // sectors without materializing the contact coordinate. At authored
        // corners, order the actual branches before linking their faces.
        for (&vertex, contact) in &topology.contact_candidates {
            let Some(incident) = incidents.get(vertex) else {
                continue;
            };
            let mut branches = [None; 4];
            for &(carrier_index, split_index, is_start) in incident {
                let branch = if contact.first_carrier != contact.second_carrier {
                    if carrier_index == contact.first_carrier {
                        Some(TransitionContactBranch::First)
                    } else if carrier_index == contact.second_carrier {
                        Some(TransitionContactBranch::Second)
                    } else {
                        None
                    }
                } else {
                    let split = &topology.split_fragments[carrier_index][split_index];
                    let range = split.fragment.curve_region_parameter_range();
                    self.transition_contact_branch(
                        topology,
                        carrier_index,
                        Some(vertex),
                        if is_start ^ self.data.carriers[carrier_index].reversed {
                            range.start()
                        } else {
                            range.end()
                        },
                    )?
                };
                let Some(branch) = branch else {
                    continue;
                };
                let slot = match (branch, is_start) {
                    (TransitionContactBranch::First, false) => 0,
                    (TransitionContactBranch::First, true) => 1,
                    (TransitionContactBranch::Second, false) => 2,
                    (TransitionContactBranch::Second, true) => 3,
                };
                let edge = edge_index(carrier_index, split_index);
                if branches[slot].replace(edge).is_some() {
                    branches[slot] = None;
                }
            }
            if incident.len() != 4 || branches.iter().any(Option::is_none) {
                if let Some(vertex_sectors) =
                    regularized_incident_ray_sectors(incident, topology, &edge_offsets, self)?
                {
                    if vertex_sectors.distinct {
                        record_regularized_vertex_sectors(
                            &mut vertex_sector_links,
                            vertex,
                            &vertex_sectors.winding_links,
                        )?;
                    }
                    append_links(&mut winding_sector_links, &vertex_sectors.winding_links)?;
                    append_links(
                        &mut transverse_winding_sector_links,
                        &vertex_sectors.winding_links,
                    )?;
                }
                continue;
            }
            let [
                Some(first_in),
                Some(first_out),
                Some(second_in),
                Some(second_out),
            ] = branches
            else {
                continue;
            };
            if first_in == second_in && first_out == second_out {
                // The pair replay may report the common authored endpoint of
                // consecutive carriers. Both pair identities then resolve to
                // the same boundary walk; it is a join, not a second branch.
                continue;
            }
            let first = &self.data.carriers[contact.first_carrier];
            let second = &self.data.carriers[contact.second_carrier];
            if let Some(source_cross_is_positive) = contact.cross_is_positive {
                let cross_is_positive = source_cross_is_positive ^ first.reversed ^ second.reversed;
                if overlap_orientation_between_edges(first_out, second_in)? == Some(true) {
                    let sector_pairs = if cross_is_positive {
                        [
                            (left_face(first_in), left_face(second_out)),
                            (right_face(second_out), left_face(first_out)),
                            (right_face(first_out), right_face(first_in)),
                        ]
                    } else {
                        [
                            (left_face(first_in), left_face(first_out)),
                            (right_face(first_out), left_face(second_out)),
                            (right_face(second_out), right_face(first_in)),
                        ]
                    };
                    // Coincident endpoint sectors are exact local traversal
                    // links, but the same face can occupy several pinched
                    // sectors at the vertex. The overlap group's aggregate
                    // edge below is the sole global winding constraint.
                    record_regularized_vertex_sectors(
                        &mut vertex_sector_links,
                        vertex,
                        &sector_pairs,
                    )?;
                    continue;
                }
                if overlap_orientation_between_edges(first_in, second_out)? == Some(true) {
                    let sector_pairs = if cross_is_positive {
                        [
                            (right_face(first_out), right_face(second_in)),
                            (left_face(second_in), right_face(first_in)),
                            (left_face(first_in), left_face(first_out)),
                        ]
                    } else {
                        [
                            (right_face(first_out), right_face(first_in)),
                            (left_face(first_in), right_face(second_in)),
                            (left_face(second_in), left_face(first_out)),
                        ]
                    };
                    record_regularized_vertex_sectors(
                        &mut vertex_sector_links,
                        vertex,
                        &sector_pairs,
                    )?;
                    continue;
                }
                let sector_pairs = if cross_is_positive {
                    [
                        (left_face(first_out), right_face(second_out)),
                        (right_face(first_out), right_face(second_in)),
                        (left_face(first_in), left_face(second_out)),
                        (right_face(first_in), left_face(second_in)),
                    ]
                } else {
                    [
                        (left_face(first_out), left_face(second_in)),
                        (right_face(first_out), left_face(second_out)),
                        (left_face(first_in), right_face(second_in)),
                        (right_face(first_in), right_face(second_out)),
                    ]
                };
                record_regularized_vertex_sectors(&mut vertex_sector_links, vertex, &sector_pairs)?;
                append_links(&mut winding_sector_links, &sector_pairs)?;
                append_links(&mut transverse_winding_sector_links, &sector_pairs)?;
                continue;
            }
            let (Some(mut same_direction), Some(mut side)) = (
                contact.tangent_dot_is_positive,
                contact.second_side_of_first,
            ) else {
                continue;
            };
            same_direction ^= first.reversed ^ second.reversed;
            if first.reversed {
                side = match side {
                    LineSide::Left => LineSide::Right,
                    LineSide::Right => LineSide::Left,
                    LineSide::On => continue,
                };
            }
            let sector_pairs = match (same_direction, side) {
                (true, LineSide::Left) => [
                    (left_face(first_in), right_face(second_in)),
                    (right_face(first_out), right_face(first_in)),
                    (left_face(second_in), left_face(second_out)),
                    (right_face(second_out), left_face(first_out)),
                ],
                (true, LineSide::Right) => [
                    (left_face(first_in), left_face(first_out)),
                    (right_face(second_out), right_face(second_in)),
                    (left_face(second_in), right_face(first_in)),
                    (right_face(first_out), left_face(second_out)),
                ],
                (false, LineSide::Left) => [
                    (left_face(first_in), left_face(second_out)),
                    (right_face(first_out), right_face(first_in)),
                    (left_face(second_in), left_face(first_out)),
                    (right_face(second_out), right_face(second_in)),
                ],
                (false, LineSide::Right) => [
                    (left_face(first_in), left_face(first_out)),
                    (left_face(second_in), left_face(second_out)),
                    (right_face(second_out), right_face(first_in)),
                    (right_face(first_out), right_face(second_in)),
                ],
                (_, LineSide::On) => continue,
            };
            record_regularized_vertex_sectors(&mut vertex_sector_links, vertex, &sector_pairs)?;
            append_links(&mut winding_sector_links, &sector_pairs)?;
        }

        let mut edge_overlapped = topology.split_rows(false)?;
        let mut edge_owns_overlap = topology.split_rows(true)?;
        for (carrier_index, splits) in topology.split_fragments.iter().enumerate() {
            for (split_index, split) in splits.iter().enumerate() {
                let range = split.fragment.curve_region_parameter_range();
                for overlap in &topology.overlaps {
                    for (second, side_carrier_index, own_range, other_carrier_index) in [
                        (
                            false,
                            overlap.first_carrier_index,
                            &overlap.first_range,
                            overlap.second_carrier_index,
                        ),
                        (
                            true,
                            overlap.second_carrier_index,
                            &overlap.second_range,
                            overlap.first_carrier_index,
                        ),
                    ] {
                        if side_carrier_index != carrier_index {
                            continue;
                        }
                        let contains = match carrier_overlap_split_interval(overlap, second, splits)
                        {
                            Some(interval) => interval.contains(&split_index),
                            None => self.data.carriers[carrier_index].range_contains_fragment(
                                own_range,
                                &range,
                                &self.data.policy,
                            )?,
                        };
                        // The lower carrier owns a shared span; within one
                        // retraced carrier, its first overlap side owns it.
                        if contains {
                            edge_overlapped[carrier_index][split_index] = true;
                            if other_carrier_index < carrier_index
                                || (second && other_carrier_index == carrier_index)
                            {
                                edge_owns_overlap[carrier_index][split_index] = false;
                            }
                        }
                    }
                }
                if !edge_owns_overlap[carrier_index][split_index] {
                    actions[carrier_index][split_index] = Some(RegionFragmentAction::Discard);
                }
            }
        }

        let mut overlap_links = filled(edge_count, Vec::<(usize, bool)>::new())?;
        for overlap in &topology.overlaps {
            let collect_edges = |carrier_index: usize,
                                 second: bool,
                                 overlap_range: &CurveParameterRange2|
             -> ExactCurveResult<Vec<usize>> {
                let mut edges = Vec::new();
                for (split_index, split) in
                    topology.split_fragments[carrier_index].iter().enumerate()
                {
                    let range = split.fragment.curve_region_parameter_range();
                    let contains = match carrier_overlap_split_interval(
                        overlap,
                        second,
                        &topology.split_fragments[carrier_index],
                    ) {
                        Some(interval) => interval.contains(&split_index),
                        None => self.data.carriers[carrier_index].range_contains_fragment(
                            overlap_range,
                            &range,
                            &self.data.policy,
                        )?,
                    };
                    if contains {
                        append(&mut edges, edge_index(carrier_index, split_index))?;
                    }
                }
                Ok(edges)
            };
            let first_edges =
                collect_edges(overlap.first_carrier_index, false, &overlap.first_range)?;
            let second_edges =
                collect_edges(overlap.second_carrier_index, true, &overlap.second_range)?;
            let first_carrier = &self.data.carriers[overlap.first_carrier_index];
            let second_carrier = &self.data.carriers[overlap.second_carrier_index];
            let reversed = (overlap.orientation == CurveOverlapOrientation2::Reversed)
                ^ first_carrier.reversed
                ^ second_carrier.reversed;

            let mut pairs = boolean_workspace(first_edges.len().min(second_edges.len()))?;
            if first_edges.len() == second_edges.len() {
                for (index, &first_edge) in first_edges.iter().enumerate() {
                    let second_index = if reversed {
                        second_edges.len() - 1 - index
                    } else {
                        index
                    };
                    pairs.push((first_edge, second_edges[second_index], reversed));
                }
            } else {
                let mut used = filled(second_edges.len(), false)?;
                for &first_edge in &first_edges {
                    let (first_carrier_index, first_split_index) = edge_sources[first_edge];
                    let first_split =
                        &topology.split_fragments[first_carrier_index][first_split_index];
                    let mut matched = None;
                    for (second_index, &second_edge) in second_edges.iter().enumerate() {
                        if used[second_index] {
                            continue;
                        }
                        let (second_carrier_index, second_split_index) = edge_sources[second_edge];
                        let second_split =
                            &topology.split_fragments[second_carrier_index][second_split_index];
                        let endpoint_match = if reversed {
                            first_split.start_topology_vertex == second_split.end_topology_vertex
                                && first_split.end_topology_vertex
                                    == second_split.start_topology_vertex
                        } else {
                            first_split.start_topology_vertex == second_split.start_topology_vertex
                                && first_split.end_topology_vertex
                                    == second_split.end_topology_vertex
                        };
                        if endpoint_match
                            && first_split.start_topology_vertex.is_some()
                            && first_split.end_topology_vertex.is_some()
                        {
                            if matched.is_some() {
                                matched = None;
                                break;
                            }
                            matched = Some((second_index, second_edge));
                        }
                    }
                    if let Some((second_index, second_edge)) = matched {
                        used[second_index] = true;
                        pairs.push((first_edge, second_edge, reversed));
                    }
                }
            }

            for (first_edge, second_edge, reversed) in pairs {
                append(&mut overlap_links[first_edge], (second_edge, reversed))?;
                append(&mut overlap_links[second_edge], (first_edge, reversed))?;
            }
        }

        // Source winding is local to an open face sector. A global component
        // can touch itself at a point while carrying different winding values
        // in those sectors, so retain one node per oriented edge side and use
        // explicit zero-jump links for the certified local adjacencies.
        // Links never identify nodes. The checked side indices of one
        // split are distinct even if an equation cycle later contradicts
        // a seed. The two validity masks track those contradictions.
        let faces = |carrier, split| {
            let edge = edge_index(carrier, split);
            [left_face(edge), right_face(edge)]
        };
        let mut face_adjacency = filled(face_count, Vec::new())?;
        let mut transverse_face_adjacency = filled(face_count, Vec::new())?;
        let mut winding_jumps = Vec::new();
        let mut edge_overlap_grouped = filled(edge_count, false)?;
        let mut overlap_orientation = filled(edge_count, None)?;
        for edge in 0..edge_count {
            if overlap_links[edge].is_empty() || overlap_orientation[edge].is_some() {
                continue;
            }
            overlap_orientation[edge] = Some(false);
            // Members double as the breadth-first queue. Each oriented
            // edge is appended only on its first visit.
            let mut members = Vec::new();
            append(&mut members, (edge, false))?;
            let mut cursor = 0;
            while cursor < members.len() {
                let (member, orientation) = members[cursor];
                cursor += 1;
                edge_overlap_grouped[member] = true;
                for &(neighbor, reversed) in &overlap_links[member] {
                    let neighbor_orientation = orientation ^ reversed;
                    match overlap_orientation[neighbor] {
                        Some(existing) if existing != neighbor_orientation => {
                            return Err(self.invalid(
                                edge_sources[member].0,
                                CurveError::Topology(
                                    "coincident carrier orientations are inconsistent".into(),
                                ),
                            ));
                        }
                        Some(_) => {}
                        None => {
                            overlap_orientation[neighbor] = Some(neighbor_orientation);
                            append(&mut members, (neighbor, neighbor_orientation))?;
                        }
                    }
                }
            }
            let mut components = filled(self.data.first.boundary_loops().len(), 0_i32)?;
            for &(member, reversed) in &members {
                let carrier_index = edge_sources[member].0;
                let loop_index = self.data.carriers[carrier_index].loop_index;
                let Some(component) = components.get_mut(loop_index) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "coincident carrier references a missing source loop".into(),
                        ),
                    ));
                };
                *component = add_ray_winding(*component, if reversed { -1 } else { 1 })
                    .map_err(|cause| self.invalid(carrier_index, cause))?;
            }
            let mut nonzero = Vec::new();
            for (index, delta) in components.into_iter().enumerate() {
                if delta != 0 {
                    append(&mut nonzero, (index, delta))?;
                }
            }
            let jump = winding_jumps.len();
            let direction = if nonzero.is_empty() {
                for &(member, _) in &members {
                    let (carrier_index, split_index) = edge_sources[member];
                    actions[carrier_index][split_index] = Some(RegionFragmentAction::Discard);
                }
                // Crossing a cancelling coincident group changes no loop's
                // winding, so its two sides carry equal winding vectors. Link
                // them exactly; otherwise every shared internal edge splits the
                // face equations and asks for another geometric seed.
                append(&mut winding_jumps, RegularizedWindingJump::Zero)?;
                0
            } else {
                append(
                    &mut winding_jumps,
                    RegularizedWindingJump::Aggregate(nonzero),
                )?;
                1
            };
            link_faces(
                &mut face_adjacency,
                right_face(edge),
                left_face(edge),
                jump,
                direction,
            )?;
        }
        for (edge, &(carrier_index, split_index)) in edge_sources.iter().enumerate() {
            // Only the aggregate above can supply an overlap jump.
            // Unpaired spans still need independent side evidence.
            if edge_overlapped[carrier_index][split_index] {
                continue;
            }
            debug_assert!(!edge_overlap_grouped[edge]);
            let loop_index = self.data.carriers[carrier_index].loop_index;
            let jump = winding_jumps.len();
            append(
                &mut winding_jumps,
                RegularizedWindingJump::Single(loop_index),
            )?;
            for graph in [&mut face_adjacency, &mut transverse_face_adjacency] {
                link_faces(graph, right_face(edge), left_face(edge), jump, 1)?;
            }
        }
        if !winding_sector_links.is_empty() || !transverse_winding_sector_links.is_empty() {
            let zero = winding_jumps.len();
            append(&mut winding_jumps, RegularizedWindingJump::Zero)?;
            for (first, second) in winding_sector_links {
                link_faces(&mut face_adjacency, first, second, zero, 0)?;
            }
            for (first, second) in transverse_winding_sector_links {
                link_faces(&mut transverse_face_adjacency, first, second, zero, 0)?;
            }
        }
        // Keep direct overlap and geometric classifications separate from
        // actions inferred through sparse face equations. If later exact
        // evidence disproves an equation component, inference is rebuilt from
        // these authoritative actions instead of retaining stale decisions.
        let mut authoritative_actions = topology.split_rows(None)?;
        authoritative_actions.clone_from(&actions);
        let mut face_windings = LoopWindings::unknown_faces(face_count)?;
        let mut transverse_face_windings = LoopWindings::unknown_faces(face_count)?;
        let mut face_equation_faces_valid = filled(face_count, true)?;
        let mut transverse_face_equation_faces_valid = filled(face_count, true)?;
        let action_from_windings = |carrier_index: usize,
                                    split_index: usize,
                                    windings: &[Option<LoopWindings>]|
         -> ExactCurveResult<Option<RegionFragmentAction>> {
            let [left_face, right_face] = faces(carrier_index, split_index);
            let (Some(left), Some(right)) =
                (windings[left_face].as_ref(), windings[right_face].as_ref())
            else {
                return Ok(None);
            };
            let left = self
                .location_from_loop_windings(self.data.first, left)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            let right = self
                .location_from_loop_windings(self.data.first, right)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            Ok(Some(action_from_result_sides(
                left == RegionPointLocation::Inside,
                right == RegionPointLocation::Inside,
            )))
        };

        // Exact affine fragments are the cheapest authoritative local face
        // seeds. Evaluate them first and propagate their winding equations.
        // Skip the global exterior ray only when those exact seeds already
        // cover every edge; otherwise the historical probe remains the
        // complete fallback rather than merely the no-line fallback.
        for (carrier_index, splits) in topology.split_fragments.iter().enumerate() {
            for (split_index, split) in splits.iter().enumerate() {
                if actions[carrier_index][split_index].is_some()
                    || edge_overlapped[carrier_index][split_index]
                    || !split_fragment_is_affine_line(&split.fragment)?
                {
                    continue;
                }
                // Earlier seeds may already have propagated both side windings
                // to this fragment. Leave its action to the derivation passes
                // below, which rebuild derived actions if a later seed
                // disables a contradictory component; a geometric ray probe
                // here would only rediscover the same face action.
                if action_from_windings(carrier_index, split_index, &transverse_face_windings)?
                    .is_some()
                    || action_from_windings(carrier_index, split_index, &face_windings)?.is_some()
                {
                    continue;
                }
                let decision = self.regularized_fragment_geometric_decision(
                    carrier_index,
                    &split.fragment,
                    true,
                );
                match decision {
                    Ok(decision) => {
                        actions[carrier_index][split_index] = Some(decision.action);
                        authoritative_actions[carrier_index][split_index] = Some(decision.action);
                        let [left, right] = decision.side_windings;
                        let roots = faces(carrier_index, split_index);
                        seed_regularized_face_windings(
                            &mut transverse_face_windings,
                            &mut transverse_face_equation_faces_valid,
                            &transverse_face_adjacency,
                            &winding_jumps,
                            [(roots[0], &left), (roots[1], &right)],
                        )
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                        seed_regularized_face_windings(
                            &mut face_windings,
                            &mut face_equation_faces_valid,
                            &face_adjacency,
                            &winding_jumps,
                            [(roots[0], &left), (roots[1], &right)],
                        )
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    }
                    Err(ExactCurveError::Blocked(blocker))
                        if !blocker.reason().is_resource_failure() =>
                    {
                        blockers[carrier_index][split_index] =
                            Some(ExactCurveError::Blocked(blocker));
                    }
                    Err(error) => return Err(error),
                }
            }
        }
        let exact_local_seeds_cover_arrangement =
            topology
                .split_fragments
                .iter()
                .enumerate()
                .all(|(carrier_index, splits)| {
                    splits.iter().enumerate().all(|(split_index, _)| {
                        actions[carrier_index][split_index].is_some() || {
                            let [left, right] = faces(carrier_index, split_index);
                            face_windings[left].is_some() && face_windings[right].is_some()
                        }
                    })
                });
        if !exact_local_seeds_cover_arrangement {
            let mut retained_bounds = boolean_workspace(self.data.carriers.len())?;
            for carrier in &self.data.carriers {
                let bounds = ExactCurveError::decided_for(
                    CurveOperation2::Boolean,
                    carrier.family,
                    crate::policy::optional_predicate(carrier.coarse_bounds(&self.data.policy)),
                )?
                .cloned();
                retained_bounds.push(bounds);
            }
            if retained_bounds.len() == self.data.carriers.len() {
                let approximate_magnitude = retained_bounds
                    .iter()
                    .flatten()
                    .flat_map(|bounds| {
                        [
                            bounds.min().x(),
                            bounds.min().y(),
                            bounds.max().x(),
                            bounds.max().y(),
                        ]
                    })
                    .filter_map(|coordinate| coordinate.to_f64_lossy())
                    .map(f64::abs)
                    .fold(1.0_f64, f64::max);
                let initial_magnitude = if approximate_magnitude.is_finite()
                    && approximate_magnitude < (i64::MAX / 4) as f64
                {
                    approximate_magnitude.ceil() as i64 + 2
                } else {
                    1
                };
                let mut magnitude = Real::from(initial_magnitude);
                let mut exterior_coordinates = None;
                for _ in 0..64 {
                    let negative = -magnitude.clone();
                    let outside_axis = |axis: Axis2,
                                        value: &Real,
                                        negative_side: bool|
                     -> ExactCurveResult<bool> {
                        for (carrier_index, (carrier, bounds)) in
                            self.data.carriers.iter().zip(&retained_bounds).enumerate()
                        {
                            let outside = if let Some(bounds) = bounds {
                                let boundary = match (axis, negative_side) {
                                    (Axis2::X, true) => bounds.min().x(),
                                    (Axis2::X, false) => bounds.max().x(),
                                    (Axis2::Y, true) => bounds.min().y(),
                                    (Axis2::Y, false) => bounds.max().y(),
                                };
                                let order = compare_reals(value, boundary, &self.data.policy);
                                Self::check_reconstruction_work()?;
                                order
                                    == Some(if negative_side {
                                        Ordering::Less
                                    } else {
                                        Ordering::Greater
                                    })
                            } else if let CurveSupport2::Line(chord) = &carrier.geometry {
                                let expected = if negative_side {
                                    Ordering::Greater
                                } else {
                                    Ordering::Less
                                };
                                Self::optional_line_predicate(
                                    chord
                                        .endpoints_strict_axis_order_to_real(
                                            axis,
                                            value,
                                            expected,
                                            &self.data.policy,
                                        )
                                        .map_err(|cause| self.invalid(carrier_index, cause))?,
                                )? == Some(true)
                            } else {
                                false
                            };
                            if !outside {
                                return Ok(false);
                            }
                        }
                        Ok(true)
                    };
                    let left = outside_axis(Axis2::X, &negative, true)?;
                    let right = outside_axis(Axis2::X, &magnitude, false)?;
                    let below = outside_axis(Axis2::Y, &negative, true)?;
                    let above = outside_axis(Axis2::Y, &magnitude, false)?;
                    if left || right || below || above {
                        exterior_coordinates =
                            Some((negative, magnitude.clone(), [left, right, below, above]));
                        if left && right && below && above {
                            break;
                        }
                    }
                    magnitude *= Real::from(2_u8);
                }
                let half = (Real::one() / Real::from(2_u8))
                    .map_err(|cause| self.invalid(0, cause.into()))?;
                let mut targets = Vec::new();
                for target in topology
                    .split_fragments
                    .iter()
                    .flat_map(|splits| splits.iter())
                    .filter_map(|split| match &split.fragment {
                        BezierSplitFragment2::AlgebraicChord(chord) => {
                            chord.exact_line().map(|line| line.point_at(half.clone()))
                        }
                        BezierSplitFragment2::Materialized { .. }
                        | BezierSplitFragment2::Polynomial(_)
                        | BezierSplitFragment2::RetainedBezier { .. }
                        | BezierSplitFragment2::AnalyticParallel(_)
                        | BezierSplitFragment2::SelectedFiber(_)
                        | BezierSplitFragment2::AlgebraicCuspSemicircle(_) => None,
                    })
                {
                    append(&mut targets, target)?;
                }
                'probe: for target in targets {
                    let Some((negative, positive, certified)) = &exterior_coordinates else {
                        break;
                    };
                    let outside_points = [
                        (
                            certified[0]
                                .then(|| crate::Point2::new(negative.clone(), target.y().clone())),
                            Axis2::X,
                            true,
                        ),
                        (
                            certified[1]
                                .then(|| crate::Point2::new(positive.clone(), target.y().clone())),
                            Axis2::X,
                            false,
                        ),
                        (
                            certified[2]
                                .then(|| crate::Point2::new(target.x().clone(), negative.clone())),
                            Axis2::Y,
                            true,
                        ),
                        (
                            certified[3]
                                .then(|| crate::Point2::new(target.x().clone(), positive.clone())),
                            Axis2::Y,
                            false,
                        ),
                    ];
                    for (outside, probe_axis, coordinate_increases) in outside_points {
                        let Some(outside) = outside else {
                            continue;
                        };
                        let line_error = |cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Boolean,
                                CurveFamily2::Line,
                                cause,
                            )
                        };
                        let Some(probe) = Self::optional_line_predicate(
                            crate::BezierAlgebraicChord2::try_new(
                                CurvePoint2::from(outside),
                                CurvePoint2::from(target.clone()),
                                &self.data.policy,
                            )
                            .map_err(line_error)?,
                        )?
                        else {
                            continue;
                        };
                        let Some(evidence) = crate::error::optional_exact_proof(
                            self.intersect_algebraic_probe_boundary(probe, None),
                        )?
                        else {
                            continue;
                        };
                        if let Some((pair, reason)) = evidence.probe_resource_failure() {
                            return Err(ExactCurveError::blocked_pair(
                                CurveOperation2::Boolean,
                                pair.first().curve().family(),
                                pair.second().curve().family(),
                                reason,
                            ));
                        }
                        if !evidence.overlaps().is_empty() {
                            continue;
                        }
                        let mut contacts = boolean_workspace(evidence.contacts().len())?;
                        contacts.extend(evidence.contacts());
                        let mut ordered = true;
                        for index in 1..contacts.len() {
                            let mut cursor = index;
                            while cursor > 0 {
                                let Some(order) = Self::optional_line_predicate(
                                    contacts[cursor]
                                        .first_parameter()
                                        .cmp_by_refinement(
                                            contacts[cursor - 1].first_parameter(),
                                            &self.data.policy,
                                        )
                                        .map_err(line_error)?,
                                )?
                                else {
                                    ordered = false;
                                    break;
                                };
                                if order != Ordering::Less {
                                    break;
                                }
                                contacts.swap(cursor, cursor - 1);
                                cursor -= 1;
                            }
                            if !ordered {
                                break;
                            }
                        }
                        if !ordered {
                            continue;
                        }
                        // Only the first boundary event can border the known
                        // exterior. Skipping an unresolved event would give a
                        // later face an unproved zero winding.
                        contacts.truncate(1);
                        for contact in contacts {
                            if !contact.is_certified_transverse() {
                                continue;
                            }
                            let Some(probe_parameter) =
                                contact.first_parameter().as_algebraic_chord()
                            else {
                                continue;
                            };
                            let contact_point = probe_parameter.point();
                            let mut blockers_are_after = true;
                            for blocker in evidence.blockers() {
                                let Some(carrier_index) =
                                    blocker.second().carrier_index().checked_sub(1)
                                else {
                                    blockers_are_after = false;
                                    break;
                                };
                                let Some(carrier) = self.data.carriers.get(carrier_index) else {
                                    blockers_are_after = false;
                                    break;
                                };
                                let expected_endpoint_order = if coordinate_increases {
                                    Ordering::Greater
                                } else {
                                    Ordering::Less
                                };
                                let after = if let CurveSupport2::Line(chord) = &carrier.geometry {
                                    let mut after = true;
                                    for endpoint in [chord.start(), chord.end()] {
                                        let order = crate::BezierAlgebraicChord2::point_axis_order(
                                            endpoint,
                                            contact_point,
                                            probe_axis,
                                            &self.data.policy,
                                        )
                                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                                        if Self::optional_line_predicate(order)?
                                            != Some(expected_endpoint_order)
                                        {
                                            after = false;
                                            break;
                                        }
                                    }
                                    after
                                } else if let Some(Some(bounds)) =
                                    retained_bounds.get(carrier_index)
                                {
                                    let boundary = match (probe_axis, coordinate_increases) {
                                        (Axis2::X, true) => bounds.min().x(),
                                        (Axis2::X, false) => bounds.max().x(),
                                        (Axis2::Y, true) => bounds.min().y(),
                                        (Axis2::Y, false) => bounds.max().y(),
                                    };
                                    let expected_contact_order = if coordinate_increases {
                                        Ordering::Less
                                    } else {
                                        Ordering::Greater
                                    };
                                    let order =
                                        crate::BezierAlgebraicChord2::point_axis_order_to_real(
                                            contact_point,
                                            probe_axis,
                                            boundary,
                                            &self.data.policy,
                                        )
                                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                                    ExactCurveError::decided_for(
                                        CurveOperation2::Boolean,
                                        carrier.family,
                                        crate::policy::optional_predicate(order),
                                    )? == Some(expected_contact_order)
                                } else {
                                    false
                                };
                                if !after {
                                    blockers_are_after = false;
                                    break;
                                }
                            }
                            if !blockers_are_after {
                                continue;
                            }
                            let Some(carrier_index) =
                                self.data.carriers.iter().position(|carrier| {
                                    carrier.loop_index == contact.second().loop_index()
                                        && carrier.fragment_index
                                            == contact.second().fragment_index()
                                })
                            else {
                                continue;
                            };
                            let parameter = contact.second_parameter();
                            let mut containing_split = None;
                            for (split_index, split) in
                                topology.split_fragments[carrier_index].iter().enumerate()
                            {
                                let range = split.fragment.curve_region_parameter_range();
                                let compare = |endpoint| {
                                    let order = parameter
                                        .cmp_by_refinement(endpoint, &self.data.policy)
                                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                                    ExactCurveError::decided_for(
                                        CurveOperation2::Boolean,
                                        self.data.carriers[carrier_index].family,
                                        crate::policy::optional_predicate(order),
                                    )
                                };
                                let start = compare(range.start())?;
                                let end = compare(range.end())?;
                                if start == Some(Ordering::Greater) && end == Some(Ordering::Less) {
                                    containing_split = Some(split_index);
                                    break;
                                }
                            }
                            let Some(split_index) = containing_split else {
                                continue;
                            };
                            let Some(mut cross_is_positive) =
                                contact.evidence.tangent_cross_is_positive()
                            else {
                                continue;
                            };
                            cross_is_positive ^= self.data.carriers[carrier_index].reversed;
                            let roots = faces(carrier_index, split_index);
                            let exterior_face = if cross_is_positive {
                                roots[0]
                            } else {
                                roots[1]
                            };
                            seed_regularized_face_windings(
                                &mut face_windings,
                                &mut face_equation_faces_valid,
                                &face_adjacency,
                                &winding_jumps,
                                [(
                                    exterior_face,
                                    &filled(self.data.first.boundary_loops().len(), 0)?,
                                )],
                            )
                            .map_err(|cause| self.invalid(carrier_index, cause))?;
                            break 'probe;
                        }
                    }
                }
            }
        }

        let update_actions_from_faces = |actions: &mut Vec<Vec<Option<RegionFragmentAction>>>,
                                         face_windings: &[Option<LoopWindings>],
                                         transverse_face_windings: &[Option<LoopWindings>],
                                         _blockers: &[Vec<Option<ExactCurveError>>]|
         -> ExactCurveResult<()> {
            for (derived_carrier_index, splits) in topology.split_fragments.iter().enumerate() {
                for derived_split_index in 0..splits.len() {
                    if actions[derived_carrier_index][derived_split_index].is_some() {
                        continue;
                    }
                    let derived_edge = edge_index(derived_carrier_index, derived_split_index);
                    if edge_overlapped[derived_carrier_index][derived_split_index]
                        && (!edge_overlap_grouped[derived_edge]
                            || !edge_owns_overlap[derived_carrier_index][derived_split_index])
                    {
                        continue;
                    }
                    let derived = action_from_windings(
                        derived_carrier_index,
                        derived_split_index,
                        transverse_face_windings,
                    )?;
                    let Some(derived) = derived.or(action_from_windings(
                        derived_carrier_index,
                        derived_split_index,
                        face_windings,
                    )?) else {
                        continue;
                    };
                    match actions[derived_carrier_index][derived_split_index] {
                        Some(existing) if existing != derived => {
                            return Err(self.invalid(
                                derived_carrier_index,
                                CurveError::Topology(
                                    "regularized face winding disagrees with a side classification"
                                        .into(),
                                ),
                            ));
                        }
                        Some(_) => {}
                        None => {
                            actions[derived_carrier_index][derived_split_index] = Some(derived);
                        }
                    }
                }
            }
            Ok(())
        };
        let propagate_authored_actions = |actions: &mut Vec<Vec<Option<RegionFragmentAction>>>,
                                          blockers: &[Vec<Option<ExactCurveError>>]|
         -> ExactCurveResult<()> {
            let mut changed = true;
            while changed {
                changed = false;
                for (vertex, incident) in incidents.iter().enumerate() {
                    if incident.len() != 2
                        || topology
                            .transverse_vertices
                            .get(vertex)
                            .copied()
                            .unwrap_or(false)
                    {
                        continue;
                    }
                    let (incoming, outgoing) = match (incident[0], incident[1]) {
                        ((carrier, split, false), (next_carrier, next_split, true)) => {
                            ((carrier, split), (next_carrier, next_split))
                        }
                        ((next_carrier, next_split, true), (carrier, split, false)) => {
                            ((carrier, split), (next_carrier, next_split))
                        }
                        _ => continue,
                    };
                    if !authored_successor(incoming, outgoing) {
                        continue;
                    }
                    // A coincident edge that lost deterministic overlap
                    // ownership is discarded as a duplicate image.  That
                    // ownership action belongs only to the overlap cell;
                    // it cannot propagate through the authored endpoint
                    // into an adjacent unique edge.
                    if edge_overlapped[incoming.0][incoming.1]
                        && !edge_owns_overlap[incoming.0][incoming.1]
                        || edge_overlapped[outgoing.0][outgoing.1]
                            && !edge_owns_overlap[outgoing.0][outgoing.1]
                    {
                        continue;
                    }
                    let first = actions[incoming.0][incoming.1];
                    let second = actions[outgoing.0][outgoing.1];
                    match (first, second) {
                        (Some(first), Some(second)) if first != second => {
                            return Err(self.invalid(
                                incoming.0,
                                CurveError::Topology(format!(
                                    "a degree-two authored continuation changed regularized faces at vertex {vertex}: incoming {incoming:?} is {first:?}, outgoing {outgoing:?} is {second:?}",
                                )),
                            ));
                        }
                        (Some(action), None) if blockers[outgoing.0][outgoing.1].is_some() => {
                            actions[outgoing.0][outgoing.1] = Some(action);
                            changed = true;
                        }
                        (None, Some(action)) if blockers[incoming.0][incoming.1].is_some() => {
                            actions[incoming.0][incoming.1] = Some(action);
                            changed = true;
                        }
                        (Some(_), Some(_)) | (Some(_), None) | (None, Some(_)) | (None, None) => {}
                    }
                }
            }
            Ok(())
        };

        update_actions_from_faces(
            &mut actions,
            &face_windings,
            &transverse_face_windings,
            &blockers,
        )?;
        propagate_authored_actions(&mut actions, &blockers)?;

        let work = topology.regularization_work(&edge_sources)?;
        loop {
            let mut equation_component_changed = false;
            for &(_, carrier_index, split_index) in &work {
                if actions[carrier_index][split_index].is_some() {
                    continue;
                }
                // Each successful seed propagates exact winding values before
                // the next work item. Consume those values immediately: a
                // second geometric probe can introduce an unrelated algebraic
                // field merely to rediscover an already certified face action.
                // Coincident cells still obey their chosen overlap ownership.
                let edge = edge_index(carrier_index, split_index);
                if !edge_overlapped[carrier_index][split_index]
                    || edge_overlap_grouped[edge] && edge_owns_overlap[carrier_index][split_index]
                {
                    let derived = match action_from_windings(
                        carrier_index,
                        split_index,
                        &transverse_face_windings,
                    )? {
                        Some(action) => Some(action),
                        None => action_from_windings(carrier_index, split_index, &face_windings)?,
                    };
                    if let Some(action) = derived {
                        actions[carrier_index][split_index] = Some(action);
                        continue;
                    }
                }
                let split = &topology.split_fragments[carrier_index][split_index];
                let decision = self.regularized_fragment_geometric_decision(
                    carrier_index,
                    &split.fragment,
                    !edge_overlapped[carrier_index][split_index],
                );
                match decision {
                    Ok(decision) => {
                        actions[carrier_index][split_index] = Some(decision.action);
                        authoritative_actions[carrier_index][split_index] = Some(decision.action);
                        blockers[carrier_index][split_index] = None;
                        let [left, right] = decision.side_windings;
                        let roots = faces(carrier_index, split_index);
                        let transverse_changed = seed_regularized_face_windings(
                            &mut transverse_face_windings,
                            &mut transverse_face_equation_faces_valid,
                            &transverse_face_adjacency,
                            &winding_jumps,
                            [(roots[0], &left), (roots[1], &right)],
                        )
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                        let face_changed = seed_regularized_face_windings(
                            &mut face_windings,
                            &mut face_equation_faces_valid,
                            &face_adjacency,
                            &winding_jumps,
                            [(roots[0], &left), (roots[1], &right)],
                        )
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                        if transverse_changed || face_changed {
                            // A declined equation component may have supplied
                            // earlier actions. Rebuild every derived decision
                            // from the surviving equations and direct exact
                            // classifications before continuing the worklist.
                            actions.clone_from(&authoritative_actions);
                            update_actions_from_faces(
                                &mut actions,
                                &face_windings,
                                &transverse_face_windings,
                                &blockers,
                            )?;
                            propagate_authored_actions(&mut actions, &blockers)?;
                            equation_component_changed = true;
                            break;
                        }
                    }
                    Err(ExactCurveError::Blocked(blocker))
                        if !blocker.reason().is_resource_failure() =>
                    {
                        blockers[carrier_index][split_index] =
                            Some(ExactCurveError::Blocked(blocker));
                    }
                    Err(error) => return Err(error),
                }
            }
            if !equation_component_changed {
                break;
            }
        }

        propagate_authored_actions(&mut actions, &blockers)?;
        update_actions_from_faces(
            &mut actions,
            &face_windings,
            &transverse_face_windings,
            &blockers,
        )?;
        propagate_authored_actions(&mut actions, &blockers)?;

        let mut decided = boolean_workspace(actions.len())?;
        for (carrier_index, carrier_actions) in actions.into_iter().enumerate() {
            let mut carrier_decided = boolean_workspace(carrier_actions.len())?;
            for (split_index, action) in carrier_actions.into_iter().enumerate() {
                let Some(action) = action else {
                    let error = blockers[carrier_index][split_index]
                        .take()
                        .unwrap_or_else(|| {
                            self.blocked(carrier_index, UncertaintyReason::Predicate)
                        });
                    return Err(error);
                };
                carrier_decided.push(action);
            }
            decided.push(carrier_decided);
        }
        let mut successor_edge_ids = filled(edge_count, NO_REGULARIZED_EDGE)?;
        let oriented_sector_edge = |vertex: usize, sector: usize| {
            let edge = sector / 2;
            let &(carrier_index, split_index) = edge_sources.get(edge)?;
            let action = decided[carrier_index][split_index];
            let filled_sector = match action {
                RegionFragmentAction::Keep => left_face(edge),
                RegionFragmentAction::KeepReversed => right_face(edge),
                RegionFragmentAction::Discard => return None,
            };
            if sector != filled_sector {
                return None;
            }
            let split = &topology.split_fragments[carrier_index][split_index];
            let (start, end) = match action {
                RegionFragmentAction::Keep => {
                    (split.start_topology_vertex, split.end_topology_vertex)
                }
                RegionFragmentAction::KeepReversed => {
                    (split.end_topology_vertex, split.start_topology_vertex)
                }
                RegionFragmentAction::Discard => unreachable!(),
            };
            if start == Some(vertex) {
                Some((edge, true))
            } else if end == Some(vertex) {
                Some((edge, false))
            } else {
                None
            }
        };
        for &(vertex, first_sector, second_sector) in &vertex_sector_links {
            let (Some(first), Some(second)) = (
                oriented_sector_edge(vertex, first_sector),
                oriented_sector_edge(vertex, second_sector),
            ) else {
                continue;
            };
            let (incoming, outgoing) = match (first, second) {
                ((incoming, false), (outgoing, true)) | ((outgoing, true), (incoming, false)) => {
                    (incoming, outgoing)
                }
                ((_, true), (_, true)) | ((_, false), (_, false)) => continue,
            };
            match successor_edge_ids[incoming] {
                NO_REGULARIZED_EDGE => {
                    successor_edge_ids[incoming] = outgoing;
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "regularization-successor",
                        "face-sector",
                    );
                }
                AMBIGUOUS_REGULARIZED_EDGE => {}
                existing if existing == outgoing => {}
                _ => successor_edge_ids[incoming] = AMBIGUOUS_REGULARIZED_EDGE,
            }
        }
        Self::check_reconstruction_work()?;
        Ok(RegularizedFragmentSelection {
            actions: decided,
            successor_edge_ids,
        })
    }

    /// Return whether the material lies to the left of the authored walk.
    /// Require one decided material role, a decided side and a simple cyclic
    /// walk. Missing evidence declines this shortcut and leaves both faces
    /// for the general winding classifier. Resource denial during a
    /// carrier, role or side proof stops the arrangement.
    pub(super) fn certified_simple_single_loop_filled_side(
        &self,
        topology: &CurveRegionSplitTopology,
    ) -> ExactCurveResult<Option<bool>> {
        if !self.has_simple_single_loop_carriers(topology)? {
            return Ok(None);
        }
        use crate::policy::{optional_coordinate_proof, require_projection};
        let blocked =
            |cause| ExactCurveError::invalid_unattributed(CurveOperation2::Arrangement, cause);
        let Some(roles) = require_projection(optional_coordinate_proof(
            self.data.first.loop_roles_raw(&self.data.policy),
        ))
        .map_err(blocked)?
        else {
            return Ok(None);
        };
        if roles.as_slice() != [CurveRegionLoopRole::Material] {
            return Ok(None);
        }
        let Some(filled_sides) = require_projection(optional_coordinate_proof(
            self.data.first.filled_side_is_left_raw(&self.data.policy),
        ))
        .map_err(blocked)?
        else {
            return Ok(None);
        };
        let [filled_side_is_left] = filled_sides else {
            return Ok(None);
        };
        Ok(self
            .has_simple_single_loop_vertex_walk(topology)
            .then_some(*filled_side_is_left))
    }

    /// Prove simplicity of the prepared carrier walk after complete pair replay.
    /// This says nothing about orientation or spans removed during preparation.
    /// Path orientation separately requires preservation of every authored span.
    pub(super) fn has_certified_simple_single_loop_topology(
        &self,
        topology: &CurveRegionSplitTopology,
    ) -> ExactCurveResult<bool> {
        Ok(self.has_simple_single_loop_carriers(topology)?
            && self.has_simple_single_loop_vertex_walk(topology))
    }

    /// Require one nonempty first-operand loop of injective carriers, one
    /// split list per carrier and no recorded overlap. Vertex identity and
    /// the number of splits per list are checked separately.
    /// A refused injectivity proof cannot authorize a winding fallback.
    fn has_simple_single_loop_carriers(
        &self,
        topology: &CurveRegionSplitTopology,
    ) -> ExactCurveResult<bool> {
        if self.data.first.boundary_loops().len() != 1
            || self.data.carriers.is_empty()
            || topology.split_fragments.len() != self.data.carriers.len()
            || !topology.overlaps.is_empty()
        {
            return Ok(false);
        }
        for carrier in &self.data.carriers {
            if carrier.operand != CurveRegionBooleanOperand2::First
                || carrier.loop_index != 0
                || !carrier_has_certified_injective_image(carrier, &self.data.policy)?
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Check the nonempty carrier list in traversal order. Every unsplit
    /// edge must join distinct known vertices and end at the next start,
    /// including wraparound. Comparing each start to its predecessors
    /// excludes pinches without materializing selected coordinates.
    fn has_simple_single_loop_vertex_walk(&self, topology: &CurveRegionSplitTopology) -> bool {
        for (index, splits) in topology.split_fragments.iter().enumerate() {
            let [split] = splits.as_slice() else {
                return false;
            };
            let (Some(start), Some(end)) = (split.start_topology_vertex, split.end_topology_vertex)
            else {
                return false;
            };
            if start == end {
                return false;
            }
            let next = &topology.split_fragments[(index + 1) % topology.split_fragments.len()];
            let [next] = next.as_slice() else {
                return false;
            };
            if next.start_topology_vertex != Some(end) {
                return false;
            }
            for previous in &topology.split_fragments[..index] {
                let [previous] = previous.as_slice() else {
                    return false;
                };
                if previous.start_topology_vertex == Some(start) {
                    return false;
                }
            }
        }
        true
    }

    /// Obtain both face windings directly for one split in the source chart.
    /// A strict pass precedes any authorized terminal retry. Only geometric
    /// uncertainty permits that retry. Chords, cusp arcs and polynomial
    /// branches have dedicated routes. Only a chord free of overlaps may
    /// use the unit jump supplied by `has_single_boundary_jump`.
    ///
    /// Other carriers try a bounded number of regular representatives,
    /// moving the upper parameter toward the start. A retained circular arc
    /// may first use its authored endpoint beside a touching isolator.
    /// After a boundary or unsupported result the last regular point can
    /// seed an exterior probe. A resource refusal during parameter selection,
    /// evaluation, the regularity proof or a side ray stops both searches.
    pub(super) fn regularized_fragment_geometric_decision(
        &self,
        carrier_index: usize,
        fragment: &BezierSplitFragment2,
        has_single_boundary_jump: bool,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        // A native side ray may fail an equality that the retained boundary
        // probe can replay from construction evidence. Exhaust both exact
        // routes before a local comparison may consume approximation.
        if self.data.policy.permits_approximate_512() {
            match self.data.policy.strict_predicate_pass(|| {
                self.regularized_fragment_geometric_decision(
                    carrier_index,
                    fragment,
                    has_single_boundary_jump,
                )
            }) {
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() => {}
                result => return result,
            }
        }
        if let BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) = fragment {
            return self.regularized_algebraic_cusp_fragment_decision(carrier_index, fragment);
        }
        if let BezierSplitFragment2::AlgebraicChord(chord) = fragment {
            return self.regularized_algebraic_chord_fragment_decision(
                carrier_index,
                chord,
                has_single_boundary_jump,
            );
        }
        if let BezierSplitFragment2::Polynomial(branch) = fragment {
            let range = branch.parameter_range();
            let parameter = match range
                .start()
                .strict_scalar_between_ordered(range.end(), &self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(parameter) => CurveParameter2::from(parameter),
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            let representative = Curve2::from_polynomial_branch((**branch).clone())
                .point_at_with_policy(&parameter, &self.data.policy)?
                .into_value();
            return self.regularized_fragment_decision_by_boundary_probe(
                carrier_index,
                representative,
                Some(&parameter),
            );
        }
        let carrier = &self.data.carriers[carrier_index];
        let max_representatives = match &carrier.geometry {
            CurveSupport2::Polynomial(_) => 4,
            CurveSupport2::Bezier(
                BezierSubcurve2::Quadratic(_) | BezierSubcurve2::RationalQuadratic(_),
            ) => 4,
            CurveSupport2::Bezier(BezierSubcurve2::Cubic(_)) => 6,
            CurveSupport2::Bezier(BezierSubcurve2::Rational(curve)) => {
                curve.degree().saturating_mul(2).max(2)
            }
            CurveSupport2::Parallel(_) => 4,
            CurveSupport2::Line(_) => 2,
            CurveSupport2::Circle(_) => 4,
        };
        let fragment_parameter_range = fragment.curve_region_parameter_range();
        let (start, end) = (
            fragment_parameter_range.start(),
            fragment_parameter_range.end(),
        );
        let mut upper = end.clone();
        let mut last_reason = UncertaintyReason::Boundary;
        // Retained circular-conic provenance is a construction certificate for
        // a proper rational parametrization of a nondegenerate minor arc.
        let retained_regular_circle = matches!(
            &carrier.geometry,
            CurveSupport2::Bezier(curve) if retained_circular_support(curve).is_some()
        );
        // General rational conversion is only a fallback certificate source.
        // Avoid rebuilding a circular quadratic whose native provenance has
        // already supplied everything this classifier needs.
        let rational_geometry = if retained_regular_circle {
            None
        } else {
            match &carrier.geometry {
                CurveSupport2::Bezier(curve) => {
                    match RationalBezier2::optional_from_subcurve(curve) {
                        Classification::Decided(value) => value,
                        Classification::Uncertain(reason) => {
                            return Err(self.blocked(carrier_index, reason));
                        }
                    }
                }
                CurveSupport2::Parallel(_)
                | CurveSupport2::Line(_)
                | CurveSupport2::Circle(_)
                | CurveSupport2::Polynomial(_) => None,
            }
        };
        let isolator_touches =
            |parameter: &BezierParameter2, boundary: &Real, use_interval_start: bool| {
                match parameter.known_interval_with_policy(&self.data.policy) {
                    Ok(Classification::Decided(interval)) => {
                        compare_reals(
                            if use_interval_start {
                                interval.start()
                            } else {
                                interval.end()
                            },
                            boundary,
                            &self.data.policy,
                        ) == Some(Ordering::Equal)
                    }
                    Ok(Classification::Uncertain(_)) | Err(_) => false,
                }
            };
        // An endpoint witness is only needed when the adjacent algebraic
        // isolator still touches that endpoint. Otherwise the represented
        // interior gap is cheaper and avoids an unnecessary boundary ray.
        let source_endpoint_witness = if retained_regular_circle
            && carrier.start == *start
            && start.scalar().is_some_and(|boundary| {
                end.as_bezier_parameter()
                    .is_some_and(|end| isolator_touches(end, boundary, true))
            }) {
            start.scalar().cloned()
        } else if retained_regular_circle
            && carrier.end == *end
            && end.scalar().is_some_and(|boundary| {
                start
                    .as_bezier_parameter()
                    .is_some_and(|start| isolator_touches(start, boundary, false))
            })
        {
            end.scalar().cloned()
        } else {
            None
        };
        let mut source_endpoint_witness_attempted = false;
        let mut boundary_probe_representative = None;
        for _ in 0..max_representatives {
            // Keep the original chart and its parameter as the winding
            // authority. Sampling a rematerialized circular fragment both
            // expands its coordinate expressions and discards that identity.
            let (parameter, representative, derivative) = {
                let parameter = if !source_endpoint_witness_attempted {
                    source_endpoint_witness_attempted = true;
                    source_endpoint_witness.clone()
                } else {
                    None
                };
                let parameter = match parameter {
                    Some(parameter) => parameter,
                    None => {
                        let parameter = match start
                            .strict_scalar_between_ordered(&upper, &self.data.policy)
                            .map_err(|cause| self.invalid(carrier_index, cause))?
                        {
                            Classification::Decided(parameter) => parameter,
                            Classification::Uncertain(reason) => {
                                last_reason =
                                    self.retryable_witness_reason(carrier_index, reason)?;
                                break;
                            }
                        };
                        upper = CurveParameter2::from(BezierParameter2::Exact(parameter.clone()));
                        parameter
                    }
                };
                let retained_endpoint = source_endpoint_witness
                    .as_ref()
                    .filter(|endpoint| *endpoint == &parameter)
                    .and_then(|endpoint| match &carrier.geometry {
                        CurveSupport2::Bezier(curve) if endpoint == &crate::Real::zero() => {
                            Some(curve.endpoint_refs().0.clone())
                        }
                        CurveSupport2::Bezier(curve) if endpoint == &crate::Real::one() => {
                            Some(curve.endpoint_refs().1.clone())
                        }
                        CurveSupport2::Bezier(_)
                        | CurveSupport2::Parallel(_)
                        | CurveSupport2::Line(_)
                        | CurveSupport2::Circle(_)
                        | CurveSupport2::Polynomial(_) => None,
                    });
                let representative = match retained_endpoint {
                    Some(point) => point,
                    None => match carrier
                        .geometry
                        .point_at(&parameter, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(point) => point,
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            continue;
                        }
                    },
                };
                let derivative = match carrier
                    .geometry
                    .derivative_at(&parameter, &self.data.policy)
                    .map_err(|cause| self.invalid(carrier_index, cause))?
                {
                    Classification::Decided(derivative) => derivative,
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                        continue;
                    }
                };
                (parameter, representative, derivative)
            };
            let tangent_squared =
                derivative.dx() * derivative.dx() + derivative.dy() * derivative.dy();
            let regular = match crate::classify::is_zero(&tangent_squared, &self.data.policy) {
                Some(false) => true,
                Some(true) => {
                    last_reason = UncertaintyReason::Boundary;
                    false
                }
                None if retained_regular_circle => true,
                None => {
                    match rational_geometry.as_ref().map(|curve| {
                        curve.derivative_is_certified_nonzero_at(&parameter, &self.data.policy)
                    }) {
                        Some(Ok(Classification::Decided(true))) => true,
                        Some(Ok(Classification::Uncertain(reason))) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            false
                        }
                        Some(Ok(Classification::Decided(false))) | None => {
                            last_reason = UncertaintyReason::RealSign;
                            false
                        }
                        Some(Err(cause)) => return Err(self.invalid(carrier_index, cause)),
                    }
                }
            };
            if !regular {
                continue;
            }
            let (mut tangent_x, mut tangent_y) = (derivative.dx().clone(), derivative.dy().clone());
            if carrier.reversed {
                tangent_x = -tangent_x;
                tangent_y = -tangent_y;
            }
            let source_parameter = CurveParameter2::from(BezierParameter2::Exact(parameter));
            boundary_probe_representative =
                Some((representative.clone(), source_parameter.clone()));
            let left = match self.fragment_side_classification(
                carrier_index,
                &representative,
                Some(&source_parameter),
                &tangent_x,
                &tangent_y,
                true,
            ) {
                Ok(location) => location,
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    last_reason = blocker.reason();
                    continue;
                }
                Err(error) => return Err(error),
            };
            let right = match self.fragment_side_classification(
                carrier_index,
                &representative,
                Some(&source_parameter),
                &tangent_x,
                &tangent_y,
                false,
            ) {
                Ok(location) => location,
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    last_reason = blocker.reason();
                    continue;
                }
                Err(error) => return Err(error),
            };
            return Ok(RegularizedFragmentDecision::from_classified_sides(
                left, right,
            ));
        }
        if matches!(
            last_reason,
            UncertaintyReason::Boundary | UncertaintyReason::Unsupported
        ) && let Some((representative, parameter)) = boundary_probe_representative
        {
            return self.regularized_fragment_decision_by_boundary_probe(
                carrier_index,
                CurvePoint2::from(representative),
                Some(&parameter),
            );
        }
        Err(self.blocked(carrier_index, last_reason))
    }

    /// Choose a strict interior semicircle parameter and orient its tangent
    /// along the fragment. Prefer scalar side rays when both images resolve.
    /// Otherwise try signs in the selected field, then probe the retained
    /// point on geometric uncertainty. Unsupported point evaluation goes
    /// directly to that probe. Resource refusals and other evaluation
    /// failures propagate.
    pub(super) fn regularized_algebraic_cusp_fragment_decision(
        &self,
        carrier_index: usize,
        fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let start = CurveParameter2::from_algebraic_cusp(fragment.start_parameter().clone());
        let end = CurveParameter2::from_algebraic_cusp(fragment.end_parameter().clone());
        let parameter = match start
            .strict_scalar_between_ordered(&end, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(parameter) => parameter,
            Classification::Uncertain(reason) => return Err(self.blocked(carrier_index, reason)),
        };
        let representative = match fragment
            .semicircle()
            .point_at(&parameter, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(UncertaintyReason::Unsupported) => {
                return self.regularized_algebraic_cusp_fragment_decision_by_probe(
                    carrier_index,
                    fragment,
                    &parameter,
                );
            }
            Classification::Uncertain(reason) => return Err(self.blocked(carrier_index, reason)),
        };
        let tangent = match fragment
            .semicircle()
            .tangent_at(&parameter, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(tangent) => tangent,
            Classification::Uncertain(reason) => return Err(self.blocked(carrier_index, reason)),
        };
        let invalid = |cause| self.invalid(carrier_index, cause);
        let (Some(representative_point), Some((mut tangent_x, mut tangent_y))) = (
            representative
                .scalar_point_witness(&self.data.policy)
                .map(crate::policy::optional_specialization)
                .and_then(crate::policy::require_projection)
                .map_err(invalid)?,
            tangent
                .scalar_vector_witness(&self.data.policy)
                .and_then(crate::policy::require_projection)
                .map_err(invalid)?,
        ) else {
            match self.regularized_algebraic_cusp_fragment_decision_in_selected_field(
                carrier_index,
                fragment,
                &representative,
                &tangent,
            ) {
                Ok(decision) => return Ok(decision),
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    return self.regularized_algebraic_cusp_fragment_decision_by_probe(
                        carrier_index,
                        fragment,
                        &parameter,
                    );
                }
                Err(error) => return Err(error),
            }
        };
        if fragment.is_reversed() {
            tangent_x = -tangent_x;
            tangent_y = -tangent_y;
        }
        let source_parameter = CurveParameter2::from_algebraic_cusp(
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(parameter),
        );
        let left = self.fragment_side_classification(
            carrier_index,
            &representative_point,
            Some(&source_parameter),
            &tangent_x,
            &tangent_y,
            true,
        )?;
        let right = self.fragment_side_classification(
            carrier_index,
            &representative_point,
            Some(&source_parameter),
            &tangent_x,
            &tangent_y,
            false,
        )?;
        Ok(RegularizedFragmentDecision::from_classified_sides(
            left, right,
        ))
    }

    /// Use component signs of the selected tangent to choose rays from the
    /// algebraic point image. Reverse both signs for reverse traversal.
    /// A geometric blocker permits retry by retained boundary incidence.
    pub(super) fn regularized_algebraic_cusp_fragment_decision_in_selected_field(
        &self,
        carrier_index: usize,
        fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
        representative: &crate::RationalBezierAlgebraicPointImage2,
        tangent: &crate::RationalBezierAlgebraicTangentImage2,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let tangent_x = tangent
            .coordinate_sign(true, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?;
        let tangent_y = tangent
            .coordinate_sign(false, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?;
        let reverse_sign = |sign| match sign {
            RealSign::Negative => RealSign::Positive,
            RealSign::Zero => RealSign::Zero,
            RealSign::Positive => RealSign::Negative,
        };
        let tangent_x = tangent_x.map(|sign| {
            if fragment.is_reversed() {
                reverse_sign(sign)
            } else {
                sign
            }
        });
        let tangent_y = tangent_y.map(|sign| {
            if fragment.is_reversed() {
                reverse_sign(sign)
            } else {
                sign
            }
        });
        let left = self.algebraic_fragment_side_classification(
            carrier_index,
            representative,
            tangent_x,
            tangent_y,
            true,
        )?;
        let right = self.algebraic_fragment_side_classification(
            carrier_index,
            representative,
            tangent_x,
            tangent_y,
            false,
        )?;
        Ok(RegularizedFragmentDecision::from_classified_sides(
            left, right,
        ))
    }

    /// Read the first derivative in the point's joint field and decide its
    /// two coordinate signs as rational forms. This keeps a correlated
    /// circle point and derivative available to both oriented side rays.
    fn regularized_circle_point_side_decision(
        &self,
        carrier_index: usize,
        fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
        parameter: &Real,
        representative: &CurvePoint2,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let parameter = CurveParameter2::from_algebraic_cusp(
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(parameter.clone()),
        );
        let derivative = fragment.derivatives_at_parameter(&parameter, 1, &self.data.policy)?;
        let tangent = derivative[0].coordinate_image()?;
        let coordinate_sign = |numerator| {
            crate::bezier_offset::point_rational_form_sign(
                &tangent,
                &numerator,
                &BivariatePolynomial::new(vec![vec![Real::one()]]),
                &self.data.policy,
            )
            .map(|sign| {
                sign.map(|sign| {
                    if fragment.is_reversed() {
                        match sign {
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Zero => RealSign::Zero,
                        }
                    } else {
                        sign
                    }
                })
            })
            .map_err(|cause| self.invalid(carrier_index, cause))
        };
        let tangent_x = coordinate_sign(BivariatePolynomial::new(vec![
            vec![Real::zero()],
            vec![Real::one()],
        ]))?;
        let tangent_y = coordinate_sign(BivariatePolynomial::new(vec![vec![
            Real::zero(),
            Real::one(),
        ]]))?;
        let left = self.retained_point_fragment_side_classification(
            carrier_index,
            representative,
            tangent_x,
            tangent_y,
            true,
        )?;
        let right = self.retained_point_fragment_side_classification(
            carrier_index,
            representative,
            tangent_x,
            tangent_y,
            false,
        )?;
        Ok(RegularizedFragmentDecision::from_classified_sides(
            left, right,
        ))
    }

    /// Recover the two windings at an interior cusp-arc parameter. A joint
    /// field permits direct side rays. Invalid evidence or exhaustion on
    /// that route propagates immediately.
    ///
    /// Otherwise enclose all carriers with up to 512 refinement steps per
    /// bounds request and try the four padded corners. A usable probe has
    /// distinct transverse crossings before the target and one signed
    /// contact with the source there. Sum those crossings from the exterior
    /// and apply the target jump. Ambiguity on every probe leaves a blocker.
    /// Reserve at most one crossing per contact and one count per loop on
    /// each side. Failure to store either side blocks the whole decision.
    pub(super) fn regularized_algebraic_cusp_fragment_decision_by_probe(
        &self,
        carrier_index: usize,
        fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
        parameter: &Real,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let target = match fragment
            .semicircle()
            .point_evidence_at(parameter, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                return Err(self.blocked(carrier_index, reason));
            }
        };

        if crate::bezier_offset::point_retains_joint_field(&target) {
            match self.regularized_circle_point_side_decision(
                carrier_index,
                fragment,
                parameter,
                &target,
            ) {
                Ok(decision) => return Ok(decision),
                Err(error @ ExactCurveError::Invalid { .. }) => return Err(error),
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason().is_resource_failure() =>
                {
                    return Err(ExactCurveError::Blocked(blocker));
                }
                Err(ExactCurveError::Blocked(_)) => {}
            }
        }

        let mut last_reason = UncertaintyReason::Unsupported;
        let outer_bounds = match retained_probe_outer_bounds(&self.data.carriers, &self.data.policy)
        {
            Classification::Decided(bounds) => bounds,
            Classification::Uncertain(reason) => return Err(self.blocked(carrier_index, reason)),
        };
        let one = Real::one();
        let outside_points = [
            crate::Point2::new(outer_bounds.min().x() - &one, outer_bounds.min().y() - &one),
            crate::Point2::new(outer_bounds.max().x() + &one, outer_bounds.min().y() - &one),
            crate::Point2::new(outer_bounds.max().x() + &one, outer_bounds.max().y() + &one),
            crate::Point2::new(outer_bounds.min().x() - &one, outer_bounds.max().y() + &one),
        ];

        for outside in outside_points {
            let probe = match crate::BezierAlgebraicChord2::try_new(
                CurvePoint2::from(outside),
                target.clone(),
                &self.data.policy,
            )
            .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(probe) => probe,
                Classification::Uncertain(reason) => {
                    last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                    continue;
                }
            };
            let probe_end = CurveParameter2::from_algebraic_chord(probe.end_parameter());
            let evidence = match self.intersect_algebraic_probe_boundary(probe, None) {
                Ok(evidence) => evidence,
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    last_reason = blocker.reason();
                    continue;
                }
                Err(error) => return Err(error),
            };
            if let Some(reason) = evidence.probe_obstruction() {
                last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                continue;
            }

            let mut crossings: Vec<(&CurveParameter2, usize, bool)> =
                boolean_workspace(evidence.contacts().len())?;
            let mut target_cross = None;
            let mut ambiguous = false;
            for contact in evidence.contacts() {
                let order = match contact
                    .first_parameter()
                    .cmp_by_refinement(&probe_end, &self.data.policy)
                    .map_err(|cause| self.invalid(carrier_index, cause))?
                {
                    Classification::Decided(order) => order,
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                        ambiguous = true;
                        break;
                    }
                };
                if order == Ordering::Greater {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a regularization boundary probe retained a contact past its endpoint"
                                .into(),
                        ),
                    ));
                }
                let Some(boundary_index) = contact.second().carrier_index().checked_sub(1) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a regularization boundary probe lost its source carrier".into(),
                        ),
                    ));
                };
                let Some(boundary) = self.data.carriers.get(boundary_index) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a regularization boundary probe referenced an unknown carrier".into(),
                        ),
                    ));
                };
                let Some(mut cross_is_positive) = contact.evidence.tangent_cross_is_positive()
                else {
                    last_reason = UncertaintyReason::Boundary;
                    ambiguous = true;
                    break;
                };
                cross_is_positive ^= boundary.reversed;
                if order == Ordering::Equal {
                    if boundary_index != carrier_index
                        || target_cross.replace(cross_is_positive).is_some()
                    {
                        last_reason = UncertaintyReason::Boundary;
                        ambiguous = true;
                        break;
                    }
                    continue;
                }
                if !contact.is_certified_transverse() {
                    last_reason = UncertaintyReason::Boundary;
                    ambiguous = true;
                    break;
                }
                for (parameter, _, _) in &crossings {
                    match contact
                        .first_parameter()
                        .cmp_by_refinement(parameter, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(Ordering::Equal) => {
                            last_reason = UncertaintyReason::Boundary;
                            ambiguous = true;
                            break;
                        }
                        Classification::Decided(Ordering::Less | Ordering::Greater) => {}
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            ambiguous = true;
                            break;
                        }
                    }
                }
                if ambiguous {
                    break;
                }
                crossings.push((contact.first_parameter(), boundary_index, cross_is_positive));
            }
            if ambiguous {
                continue;
            }
            let Some(target_cross) = target_cross else {
                last_reason = UncertaintyReason::Boundary;
                continue;
            };

            let mut incoming = filled(self.data.first.boundary_loops().len(), 0_i32)?;
            for (_, boundary_index, cross_is_positive) in crossings {
                let loop_index = self.data.carriers[boundary_index].loop_index;
                let Some(winding) = incoming.get_mut(loop_index) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a regularization probe crossing lost its boundary loop".into(),
                        ),
                    ));
                };
                *winding = add_ray_winding(*winding, if cross_is_positive { -1 } else { 1 })
                    .map_err(|cause| self.invalid(boundary_index, cause))?;
            }
            let mut outgoing = ExactCurveError::decided(
                CurveOperation2::Boolean,
                crate::storage::copy(&incoming),
            )?;
            let Some(target) = outgoing.get_mut(self.data.carriers[carrier_index].loop_index)
            else {
                return Err(self.invalid(
                    carrier_index,
                    CurveError::Topology("a regularization probe lost its source loop".into()),
                ));
            };
            *target = add_ray_winding(*target, if target_cross { -1 } else { 1 })
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            let (left_windings, right_windings) = if target_cross {
                (incoming, outgoing)
            } else {
                (outgoing, incoming)
            };
            let left = self
                .location_from_windings(self.data.first, &left_windings)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            let right = self
                .location_from_windings(self.data.first, &right_windings)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            Self::check_reconstruction_work()?;
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-regularization-cusp-side",
                "exact-boundary-probe",
            );
            return Ok(RegularizedFragmentDecision::from_classified_sides(
                (left_windings, left),
                (right_windings, right),
            ));
        }
        Self::check_reconstruction_work()?;
        Err(self.blocked(carrier_index, last_reason))
    }

    /// Classify the chord's left side at an interior representative. For a
    /// single boundary traversal subtract one from its loop winding to get
    /// the right side. Overlaps require independent evidence for both sides.
    /// Use a scalar tangent, retained component signs or an exterior probe
    /// according to the available point and support certificates. A boundary
    /// or unsupported ray can fall back to the probe. Refusal to copy the
    /// winding vector blocks both sides, including a previously proved left.
    pub(super) fn regularized_algebraic_chord_fragment_decision(
        &self,
        carrier_index: usize,
        chord: &crate::BezierAlgebraicChord2,
        has_single_boundary_jump: bool,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let representative = match chord
            .representative_point(&self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                return Err(self.blocked(carrier_index, reason));
            }
        };
        // Complete pair replay has split every transverse contact away from
        // this open fragment, and the caller excludes coincident spans.  Its
        // two local sides therefore differ by exactly this oriented source
        // edge's unit winding.  Classify one side and derive the other instead
        // of intersecting a second, antiparallel boundary ray with the entire
        // region.
        let opposite_from_left = |left: &(Vec<i32>, RegionPointLocation)| {
            if !has_single_boundary_jump {
                return Ok(None);
            }
            let carrier = &self.data.carriers[carrier_index];
            let loop_index = carrier.loop_index;
            let mut windings = ExactCurveError::decided_for(
                CurveOperation2::Boolean,
                carrier.family,
                crate::storage::copy(&left.0),
            )?;
            let Some(winding) = windings.get_mut(loop_index) else {
                return Err(self.invalid(
                    carrier_index,
                    CurveError::Topology(
                        "a regularized fragment references a missing source loop".into(),
                    ),
                ));
            };
            *winding = winding.checked_sub(1).ok_or_else(|| {
                self.invalid(
                    carrier_index,
                    CurveError::Topology("a regularized winding underflowed i32".into()),
                )
            })?;
            let location = self
                .location_from_windings(self.region_for_carrier(carrier_index), &windings)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "regularization-fragment-side",
                "single-boundary-winding-jump",
            );
            Ok(Some((windings, location)))
        };
        if let CurvePoint2(CurvePointData2::Exact(representative)) = representative {
            let tangent = chord
                .exact_line()
                .map(|line| line.delta())
                .or_else(|| {
                    chord
                        .strict_provenance_support_line(&self.data.policy)
                        .map(|line| line.delta())
                })
                .or_else(|| chord.certified_unit_tangent());
            let Some((tangent_x, tangent_y)) = tangent else {
                return self.regularized_fragment_decision_by_boundary_probe(
                    carrier_index,
                    CurvePoint2::from(representative),
                    None,
                );
            };
            let source_chord = match &self.data.carriers[carrier_index].geometry {
                CurveSupport2::Line(source) => source,
                CurveSupport2::Bezier(_)
                | CurveSupport2::Parallel(_)
                | CurveSupport2::Circle(_)
                | CurveSupport2::Polynomial(_) => chord,
            };
            // `chord` is an ordered nonempty split of `source_chord`, and its
            // representative is strictly interior to that split.  This
            // construction is a stronger finite-domain certificate than
            // independently reordering the transformed endpoint fields.
            let parameter = CurveParameter2::from_algebraic_chord(
                source_chord.parameter_at_certified_interior_point(CurvePoint2::from(
                    representative.clone(),
                )),
            );
            let classify = |left| {
                self.fragment_side_classification(
                    carrier_index,
                    &representative,
                    Some(&parameter),
                    &tangent_x,
                    &tangent_y,
                    left,
                )
            };
            let left = match classify(true) {
                Ok(classification) => classification,
                Err(ExactCurveError::Blocked(blocker))
                    if matches!(
                        blocker.reason(),
                        UncertaintyReason::Boundary | UncertaintyReason::Unsupported
                    ) =>
                {
                    return self.regularized_fragment_decision_by_boundary_probe(
                        carrier_index,
                        CurvePoint2::from(representative),
                        None,
                    );
                }
                Err(error) => return Err(error),
            };
            let right = match opposite_from_left(&left)? {
                Some(classification) => classification,
                None => match classify(false) {
                    Ok(classification) => classification,
                    Err(ExactCurveError::Blocked(blocker))
                        if matches!(
                            blocker.reason(),
                            UncertaintyReason::Boundary | UncertaintyReason::Unsupported
                        ) =>
                    {
                        return self.regularized_fragment_decision_by_boundary_probe(
                            carrier_index,
                            CurvePoint2::from(representative),
                            None,
                        );
                    }
                    Err(error) => return Err(error),
                },
            };
            return Ok(RegularizedFragmentDecision::from_classified_sides(
                left, right,
            ));
        }
        // Native composite representatives retain an endpoint-winding proof.
        // Keep that authority unless this is the existing algebraic-point path
        // or the joint field handled by the new retained point side ray.
        if !matches!(representative.0, CurvePointData2::Algebraic(_))
            && !crate::bezier_offset::point_retains_joint_field(&representative)
        {
            return self.regularized_fragment_decision_by_boundary_probe(
                carrier_index,
                representative,
                None,
            );
        }
        let tangent = |axis| {
            chord
                .tangent_axis_sign(axis, &self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))
        };
        let [tangent_x, tangent_y] = [tangent(Axis2::X)?, tangent(Axis2::Y)?];
        let classify = |left| {
            self.retained_point_fragment_side_classification(
                carrier_index,
                &representative,
                tangent_x,
                tangent_y,
                left,
            )
        };
        let left = match classify(true) {
            Ok(classification) => classification,
            Err(ExactCurveError::Blocked(blocker))
                if matches!(
                    blocker.reason(),
                    UncertaintyReason::Boundary | UncertaintyReason::Unsupported
                ) =>
            {
                return self.regularized_fragment_decision_by_boundary_probe(
                    carrier_index,
                    representative,
                    None,
                );
            }
            Err(error) => return Err(error),
        };
        let right = match opposite_from_left(&left)? {
            Some(classification) => classification,
            None => match classify(false) {
                Ok(classification) => classification,
                Err(ExactCurveError::Blocked(blocker))
                    if matches!(
                        blocker.reason(),
                        UncertaintyReason::Boundary | UncertaintyReason::Unsupported
                    ) =>
                {
                    return self.regularized_fragment_decision_by_boundary_probe(
                        carrier_index,
                        representative,
                        None,
                    );
                }
                Err(error) => return Err(error),
            },
        };
        Ok(RegularizedFragmentDecision::from_classified_sides(
            left, right,
        ))
    }

    /// Seeds both local faces when a representative lies on a coincident
    /// boundary stack or lives in more than one selected field.
    ///
    /// Start at zero winding outside the carrier bounds. Try an available
    /// retained axis probe first, then up to `2N + 5` exterior candidates for
    /// `N` carriers. Order transverse contacts along each probe. At an authored
    /// join, equal crossing signs count once and opposite signs cancel.
    /// Aggregate the endpoint group to cross from the incoming face to the
    /// other side, using the source sign to identify left and right.
    ///
    /// A retained axis probe can supply its constructed interior endpoint
    /// jump if replay misses that contact. Only geometric ambiguity permits a
    /// retry. A resource refusal ends the search. Invalid references and
    /// winding overflow are errors. Crossing storage is bounded by the
    /// contact count. Each equal-parameter group needs endpoint roles and
    /// pairing flags per visit and a signed delta per loop. A refused row
    /// blocks both sides, including when earlier groups were complete.
    #[cold]
    pub(super) fn regularized_fragment_decision_by_boundary_probe(
        &self,
        carrier_index: usize,
        representative: CurvePoint2,
        source_parameter: Option<&CurveParameter2>,
    ) -> ExactCurveResult<RegularizedFragmentDecision> {
        let outer_bounds = match retained_probe_outer_bounds(&self.data.carriers, &self.data.policy)
        {
            Classification::Decided(bounds) => bounds,
            Classification::Uncertain(reason) => {
                return Err(self.blocked(carrier_index, reason));
            }
        };
        let loop_count = self.data.first.boundary_loops().len();
        let source_loop_index = self.data.carriers[carrier_index].loop_index;
        if source_loop_index >= loop_count {
            return Err(self.invalid(
                carrier_index,
                CurveError::Topology(
                    "a regularization boundary probe references a missing source loop".into(),
                ),
            ));
        }
        let retained_probe = match (&representative, &self.data.carriers[carrier_index].geometry) {
            (
                CurvePoint2(CurvePointData2::AlgebraicChordPair(point)),
                CurveSupport2::Line(boundary),
            ) => point
                .exterior_axis_probe_avoiding(boundary, &outer_bounds, &self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))?,
            _ => None,
        };
        let retained_probe_count = usize::from(retained_probe.is_some());
        let candidate_count = self
            .data
            .carriers
            .len()
            .saturating_mul(2)
            .saturating_add(5)
            .saturating_add(retained_probe_count);
        let mut last_reason = UncertaintyReason::Unsupported;
        let authored_successor = |first_index: usize, second_index: usize| {
            let first = &self.data.carriers[first_index];
            let second = &self.data.carriers[second_index];
            if first.loop_index != second.loop_index {
                return false;
            }
            let fragment_count = self.data.first.boundary_loops()[first.loop_index].len();
            first.fragment_index.checked_add(1) == Some(second.fragment_index)
                || second.fragment_index == 0
                    && first.fragment_index.checked_add(1) == Some(fragment_count)
        };

        'candidate: for candidate_index in 0..candidate_count {
            let probe = if candidate_index < retained_probe_count {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "curve-region-regularization-chord-side",
                    "retained-axis-probe",
                );
                retained_probe
                    .as_ref()
                    .expect("the retained probe count reflects its value")
                    .0
                    .clone()
            } else {
                let Some(outside) = retained_probe_exterior_candidate(
                    &outer_bounds,
                    candidate_index - retained_probe_count,
                ) else {
                    continue;
                };
                match crate::BezierAlgebraicChord2::try_new(
                    CurvePoint2::from(outside),
                    representative.clone(),
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(carrier_index, cause))?
                {
                    Classification::Decided(probe) => probe,
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                        continue;
                    }
                }
            };
            let probe_end = CurveParameter2::from_algebraic_chord(probe.end_parameter());
            let evidence = match self.intersect_algebraic_probe_boundary(
                probe,
                source_parameter.map(|parameter| (carrier_index, parameter)),
            ) {
                Ok(evidence) => evidence,
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    last_reason = blocker.reason();
                    continue;
                }
                Err(error) => return Err(error),
            };
            if let Some(reason) = evidence.probe_obstruction() {
                last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                continue;
            }

            let mut has_nontransverse_endpoint_contact = false;
            for contact in evidence.contacts() {
                let order = contact
                    .first_parameter()
                    .cmp_by_refinement(&probe_end, &self.data.policy)
                    .map_err(|cause| self.invalid(carrier_index, cause))?;
                match order {
                    Classification::Decided(Ordering::Less) => {}
                    Classification::Decided(Ordering::Equal) => {
                        has_nontransverse_endpoint_contact |= !contact.is_certified_transverse();
                    }
                    Classification::Decided(Ordering::Greater) => {
                        return Err(self.invalid(
                            carrier_index,
                            CurveError::Topology(
                                "a retained boundary-side probe kept a contact past its endpoint"
                                    .into(),
                            ),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                        continue 'candidate;
                    }
                }
            }

            let mut crossings = boolean_workspace(evidence.contacts().len())?;
            for contact in evidence.contacts() {
                if !contact.is_certified_transverse() {
                    last_reason = UncertaintyReason::Boundary;
                    continue 'candidate;
                }
                let Some(mut cross_is_positive) = contact.evidence.tangent_cross_is_positive()
                else {
                    last_reason = UncertaintyReason::Predicate;
                    continue 'candidate;
                };
                let Some(boundary_index) = contact.second().carrier_index().checked_sub(1) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a retained boundary-side contact resolved to its probe carrier".into(),
                        ),
                    ));
                };
                let Some(boundary) = self.data.carriers.get(boundary_index) else {
                    return Err(self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "a retained boundary-side contact lost its boundary carrier".into(),
                        ),
                    ));
                };
                cross_is_positive ^= boundary.reversed;
                crossings.push((
                    contact.first_parameter(),
                    contact.second_parameter(),
                    boundary_index,
                    cross_is_positive,
                ));
            }
            for index in 1..crossings.len() {
                let mut cursor = index;
                while cursor > 0 {
                    match crossings[cursor]
                        .0
                        .cmp_by_refinement(crossings[cursor - 1].0, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(Ordering::Less) => {
                            crossings.swap(cursor, cursor - 1);
                            cursor -= 1;
                        }
                        Classification::Decided(Ordering::Equal | Ordering::Greater) => break,
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            continue 'candidate;
                        }
                    }
                }
            }

            let mut windings = filled(loop_count, 0_i32)?;
            let mut group_start = 0_usize;
            while group_start < crossings.len() {
                let mut group_end = group_start + 1;
                while group_end < crossings.len() {
                    match crossings[group_end]
                        .0
                        .cmp_by_refinement(crossings[group_start].0, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(Ordering::Equal) => group_end += 1,
                        Classification::Decided(Ordering::Greater) => break,
                        Classification::Decided(Ordering::Less) => {
                            return Err(self.invalid(
                                carrier_index,
                                CurveError::Topology(
                                    "retained boundary-side probe crossings lost exact order"
                                        .into(),
                                ),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            continue 'candidate;
                        }
                    }
                }
                let group = &crossings[group_start..group_end];
                let endpoint_order = match group[0]
                    .0
                    .cmp_by_refinement(&probe_end, &self.data.policy)
                    .map_err(|cause| self.invalid(carrier_index, cause))?
                {
                    Classification::Decided(order @ (Ordering::Equal | Ordering::Less)) => order,
                    Classification::Decided(Ordering::Greater) => {
                        return Err(self.invalid(
                            carrier_index,
                            CurveError::Topology(
                                "retained boundary-side crossing followed its probe endpoint"
                                    .into(),
                            ),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                        continue 'candidate;
                    }
                };

                let source_cross_is_positive = if endpoint_order == Ordering::Equal {
                    let mut source_cross = None;
                    for &(_, _, boundary_index, cross_is_positive) in group {
                        if boundary_index != carrier_index {
                            continue;
                        }
                        if source_cross.replace(cross_is_positive).is_some() {
                            last_reason = UncertaintyReason::Boundary;
                            continue 'candidate;
                        }
                    }
                    let Some(source_cross) = source_cross else {
                        last_reason = UncertaintyReason::Predicate;
                        continue 'candidate;
                    };
                    Some(source_cross)
                } else {
                    None
                };

                let mut endpoint_roles = boolean_workspace(group.len())?;
                for &(_, parameter, boundary_index, _) in group {
                    let boundary = &self.data.carriers[boundary_index];
                    // Pairing reads the authored loop length before the
                    // delta update. Validate every visit before either use.
                    if boundary.loop_index >= loop_count {
                        return Err(self.invalid(
                            carrier_index,
                            CurveError::Topology(
                                "a retained boundary-side contact references a missing loop".into(),
                            ),
                        ));
                    }
                    let (start, end) = if boundary.reversed {
                        (&boundary.end, &boundary.start)
                    } else {
                        (&boundary.start, &boundary.end)
                    };
                    let endpoint_role = |endpoint| {
                        parameter
                            .same_value(endpoint, &self.data.policy)
                            .map_err(|cause| self.invalid(carrier_index, cause))
                    };
                    let at_start = match endpoint_role(start)? {
                        Classification::Decided(at_start) => at_start,
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            continue 'candidate;
                        }
                    };
                    let at_end = match endpoint_role(end)? {
                        Classification::Decided(at_end) => at_end,
                        Classification::Uncertain(reason) => {
                            last_reason = self.retryable_witness_reason(carrier_index, reason)?;
                            continue 'candidate;
                        }
                    };
                    endpoint_roles.push([at_start, at_end]);
                }
                let mut group_deltas = filled(loop_count, 0_i32)?;
                let mut consumed = filled(group.len(), false)?;
                Self::check_reconstruction_work()?;
                for index in 0..group.len() {
                    if consumed[index] {
                        continue;
                    }
                    let (_, _, boundary_index, cross_is_positive) = group[index];
                    let mut partner = None;
                    for candidate in index + 1..group.len() {
                        if consumed[candidate] {
                            continue;
                        }
                        let candidate_index = group[candidate].2;
                        let adjacent = authored_successor(boundary_index, candidate_index)
                            && endpoint_roles[index][1]
                            && endpoint_roles[candidate][0]
                            || authored_successor(candidate_index, boundary_index)
                                && endpoint_roles[candidate][1]
                                && endpoint_roles[index][0];
                        if !adjacent {
                            continue;
                        }
                        if partner.replace(candidate).is_some() {
                            last_reason = UncertaintyReason::Boundary;
                            continue 'candidate;
                        }
                    }
                    consumed[index] = true;
                    let delta = if let Some(partner) = partner {
                        consumed[partner] = true;
                        if cross_is_positive == group[partner].3 {
                            if cross_is_positive { -1 } else { 1 }
                        } else {
                            0
                        }
                    } else if cross_is_positive {
                        -1
                    } else {
                        1
                    };
                    let loop_index = self.data.carriers[boundary_index].loop_index;
                    let winding = &mut group_deltas[loop_index];
                    *winding = winding.checked_add(delta).ok_or_else(|| {
                        self.invalid(
                            carrier_index,
                            CurveError::Topology(
                                "retained boundary-side winding overflowed i32".into(),
                            ),
                        )
                    })?;
                }
                if let Some(source_cross_is_positive) = source_cross_is_positive {
                    // This is the final group. Its deltas can hold the outgoing
                    // counts while the incoming windings stay intact.
                    let mut opposite = group_deltas;
                    for (winding, delta) in windings.iter().zip(&mut opposite) {
                        *delta = winding.checked_add(*delta).ok_or_else(|| {
                            self.invalid(
                                carrier_index,
                                CurveError::Topology(
                                    "retained boundary-side winding overflowed i32".into(),
                                ),
                            )
                        })?;
                    }
                    let (left_windings, right_windings) = if source_cross_is_positive {
                        (windings, opposite)
                    } else {
                        (opposite, windings)
                    };
                    let left = self
                        .location_from_windings(self.data.first, &left_windings)
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    let right = self
                        .location_from_windings(self.data.first, &right_windings)
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    Self::check_reconstruction_work()?;
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-regularization-chord-side",
                        "retained-endpoint-winding-probe",
                    );
                    return Ok(RegularizedFragmentDecision::from_classified_sides(
                        (left_windings, left),
                        (right_windings, right),
                    ));
                }
                for (winding, delta) in windings.iter_mut().zip(group_deltas) {
                    *winding = winding.checked_add(delta).ok_or_else(|| {
                        self.invalid(
                            carrier_index,
                            CurveError::Topology(
                                "retained boundary-side winding overflowed i32".into(),
                            ),
                        )
                    })?;
                }
                group_start = group_end;
            }
            if has_nontransverse_endpoint_contact {
                last_reason = UncertaintyReason::Boundary;
                continue;
            }
            let Some((_, source_cross_is_positive)) = retained_probe
                .as_ref()
                .filter(|_| candidate_index < retained_probe_count)
            else {
                continue;
            };
            // This retained probe ends at a point constructed strictly inside
            // the split source support. If generic finite-incidence replay did
            // not rediscover that endpoint, its defining-support cross still
            // owns the exact missing source jump. The representative cannot
            // be another event because complete pair replay selected it in an
            // open split fragment.
            let source_cross_is_positive =
                *source_cross_is_positive ^ self.data.carriers[carrier_index].reversed;
            let mut opposite = ExactCurveError::decided(
                CurveOperation2::Boolean,
                crate::storage::copy(&windings),
            )?;
            opposite[source_loop_index] = opposite[source_loop_index]
                .checked_add(if source_cross_is_positive { -1 } else { 1 })
                .ok_or_else(|| {
                    self.invalid(
                        carrier_index,
                        CurveError::Topology(
                            "retained boundary-side winding overflowed i32".into(),
                        ),
                    )
                })?;
            let (left_windings, right_windings) = if source_cross_is_positive {
                (windings, opposite)
            } else {
                (opposite, windings)
            };
            let left = self
                .location_from_windings(self.data.first, &left_windings)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            let right = self
                .location_from_windings(self.data.first, &right_windings)
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            Self::check_reconstruction_work()?;
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-regularization-chord-side",
                "retained-constructed-endpoint-winding-probe",
            );
            return Ok(RegularizedFragmentDecision::from_classified_sides(
                (left_windings, left),
                (right_windings, right),
            ));
        }
        Self::check_reconstruction_work()?;
        Err(self.blocked(carrier_index, last_reason))
    }

    /// Keep the selected Bézier point image as the ray origin and pass the
    /// oriented tangent signs to the retained-point winding classifier.
    pub(super) fn algebraic_fragment_side_classification(
        &self,
        carrier_index: usize,
        representative: &crate::RationalBezierAlgebraicPointImage2,
        tangent_x: Classification<RealSign>,
        tangent_y: Classification<RealSign>,
        left: bool,
    ) -> ExactCurveResult<(Vec<i32>, RegionPointLocation)> {
        self.retained_point_fragment_side_classification(
            carrier_index,
            &representative.clone().into(),
            tangent_x,
            tangent_y,
            left,
        )
    }

    /// Return per-loop windings and fill on one side of a retained point.
    /// A known nonzero normal component suffices for an axis ray. Unknown
    /// components contribute no displacement. If both signs are decided
    /// and a ray meets a boundary ambiguity, try up to `2N + 1` more slopes
    /// in the open half-plane for `N` carriers. Avoiding endpoint directions
    /// cannot guarantee that all other ray predicates decide. A resource
    /// failure in either tangent sign or a ray ends the search immediately.
    pub(super) fn retained_point_fragment_side_classification(
        &self,
        carrier_index: usize,
        representative: &CurvePoint2,
        tangent_x: Classification<RealSign>,
        tangent_y: Classification<RealSign>,
        left: bool,
    ) -> ExactCurveResult<(Vec<i32>, RegionPointLocation)> {
        let carrier = &self.data.carriers[carrier_index];
        let reverse_sign = |sign| match sign {
            RealSign::Negative => RealSign::Positive,
            RealSign::Zero => RealSign::Zero,
            RealSign::Positive => RealSign::Negative,
        };
        let mut last_reason = UncertaintyReason::RealSign;
        let tangent_x = match crate::policy::classification_after_work(tangent_x) {
            Classification::Decided(sign) => Some(sign),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Err(self.blocked(carrier_index, reason));
            }
            Classification::Uncertain(reason) => {
                last_reason = reason;
                None
            }
        };
        let tangent_y = match crate::policy::classification_after_work(tangent_y) {
            Classification::Decided(sign) => Some(sign),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Err(self.blocked(carrier_index, reason));
            }
            Classification::Uncertain(reason) => {
                last_reason = reason;
                None
            }
        };
        let normal_x = tangent_y.map(reverse_sign);
        let normal_y = tangent_x;
        let normal_x = if left {
            normal_x
        } else {
            normal_x.map(reverse_sign)
        };
        let normal_y = if left {
            normal_y
        } else {
            normal_y.map(reverse_sign)
        };
        let unit = |sign: Option<RealSign>| match sign {
            Some(RealSign::Negative) => -1_i8,
            Some(RealSign::Positive) => 1_i8,
            Some(RealSign::Zero) | None => 0_i8,
        };
        let x = unit(normal_x);
        let y = unit(normal_y);
        if x == 0 && y == 0 {
            return Err(self.blocked(carrier_index, last_reason));
        }
        let directions = [
            (x, 0_i8),
            (0_i8, y),
            (x, y),
            (x.saturating_mul(2), y),
            (x, y.saturating_mul(2)),
            (x.saturating_mul(3), y),
            (x, y.saturating_mul(3)),
        ];
        // The cheap sign-scaled directions coincide when the tangent is
        // axis aligned. After an endpoint-collinear ray, try distinct rays
        // in the same certified open half-plane. Each boundary fragment has
        // at most two endpoint directions, so 2N+1 candidates include one
        // that avoids them. Other undecided predicates remain typed.
        let additional = if normal_x.is_some() && normal_y.is_some() {
            self.data.carriers.len().saturating_mul(2).saturating_add(1)
        } else {
            0
        };
        let mut encountered_boundary = false;
        for index in 0..directions.len().saturating_add(additional) {
            let (direction_x, direction_y) = if let Some(&(dx, dy)) = directions.get(index) {
                if dx == 0 && dy == 0 {
                    continue;
                }
                (Real::from(dx), Real::from(dy))
            } else {
                if !encountered_boundary {
                    break;
                }
                let Ok(slope) = u64::try_from(index - directions.len()) else {
                    return Err(self.blocked(carrier_index, UncertaintyReason::Unsupported));
                };
                let slope = Real::from(slope);
                if x != 0 {
                    // A known zero normal-y permits either y direction.
                    (
                        Real::from(x),
                        slope * Real::from(if y == 0 { 1 } else { y }),
                    )
                } else {
                    // Here normal-x is known zero and normal-y is nonzero.
                    (slope, Real::from(y))
                }
            };
            let classification = self
                .region_for_carrier(carrier_index)
                .point_evidence_loop_windings_from_boundary_side_ray(
                    representative,
                    direction_x,
                    direction_y,
                    carrier.loop_index,
                    carrier.fragment_index,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            match crate::policy::classification_after_work(classification) {
                Classification::Decided(windings) => {
                    let location = self
                        .location_from_windings(self.region_for_carrier(carrier_index), &windings)
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    return Ok((windings, location));
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Err(self.blocked(carrier_index, reason));
                }
                Classification::Uncertain(reason) => {
                    encountered_boundary |= reason == UncertaintyReason::Boundary;
                    last_reason = reason;
                }
            }
        }
        Err(self.blocked(carrier_index, last_reason))
    }

    /// Classify one side of a scalar point with a nonzero tangent following
    /// the source traversal. Keep the source parameter when known so the
    /// ray can identify the incident crossing in its original chart.
    pub(super) fn fragment_side_classification(
        &self,
        carrier_index: usize,
        representative: &crate::Point2,
        source_parameter: Option<&CurveParameter2>,
        tangent_x: &crate::Real,
        tangent_y: &crate::Real,
        left: bool,
    ) -> ExactCurveResult<(Vec<i32>, RegionPointLocation)> {
        self.fragment_side_classification_with_reference_tangent(
            carrier_index,
            representative,
            source_parameter,
            tangent_x,
            tangent_y,
            left,
            true,
        )
    }

    /// Interpret left and right relative to a shared nonzero tangent.
    /// For an opposed coincident source, invert the expected crossing at
    /// the ray origin while probing the same physical side. Try available
    /// signed axes, the normal, then four tangent shifts. Return the first
    /// decided winding vector and fill, or the last uncertainty if all fail.
    /// Resource failures stop the search even when other rays remain.
    pub(super) fn fragment_side_classification_with_reference_tangent(
        &self,
        carrier_index: usize,
        representative: &crate::Point2,
        source_parameter: Option<&CurveParameter2>,
        tangent_x: &crate::Real,
        tangent_y: &crate::Real,
        left: bool,
        source_follows_reference_tangent: bool,
    ) -> ExactCurveResult<(Vec<i32>, RegionPointLocation)> {
        let carrier = &self.data.carriers[carrier_index];
        let normal_x = if left {
            -tangent_y.clone()
        } else {
            tangent_y.clone()
        };
        let normal_y = if left {
            tangent_x.clone()
        } else {
            -tangent_x.clone()
        };
        let x_axis = match crate::classify::compare_reals(
            &normal_x,
            &crate::Real::zero(),
            &self.data.policy,
        ) {
            Some(Ordering::Greater) => Some((crate::Real::one(), crate::Real::zero())),
            Some(Ordering::Less) => Some((-crate::Real::one(), crate::Real::zero())),
            Some(Ordering::Equal) | None => None,
        };
        let y_axis = match crate::classify::compare_reals(
            &normal_y,
            &crate::Real::zero(),
            &self.data.policy,
        ) {
            Some(Ordering::Greater) => Some((crate::Real::zero(), crate::Real::one())),
            Some(Ordering::Less) => Some((crate::Real::zero(), -crate::Real::one())),
            Some(Ordering::Equal) | None => None,
        };
        // Axis rays keep the analytic line-incidence coefficients smallest;
        // the tangent-derived directions remain exact fallbacks when an axis
        // contact lands on a harder algebraic ordering boundary.
        let directions = [
            x_axis,
            y_axis,
            Some((normal_x.clone(), normal_y.clone())),
            Some((&normal_x + tangent_x, &normal_y + tangent_y)),
            Some((&normal_x - tangent_x, &normal_y - tangent_y)),
            Some((
                &normal_x * crate::Real::from(2_u8) + tangent_x,
                &normal_y * crate::Real::from(2_u8) + tangent_y,
            )),
            Some((
                &normal_x * crate::Real::from(2_u8) - tangent_x,
                &normal_y * crate::Real::from(2_u8) - tangent_y,
            )),
        ];
        let mut last_reason = UncertaintyReason::Boundary;
        for (direction_x, direction_y) in directions.into_iter().flatten() {
            let result = self
                .region_for_carrier(carrier_index)
                .loop_windings_from_boundary_side_ray(
                    representative,
                    direction_x,
                    direction_y,
                    true,
                    if left == source_follows_reference_tangent {
                        BezierLineCrossingDirection::PositiveToNegative
                    } else {
                        BezierLineCrossingDirection::NegativeToPositive
                    },
                    carrier.loop_index,
                    carrier.fragment_index,
                    source_parameter,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(carrier_index, cause))?;
            match crate::policy::classification_after_work(result) {
                Classification::Decided(windings) => {
                    let location = self
                        .location_from_windings(self.region_for_carrier(carrier_index), &windings)
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    return Ok((windings, location));
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Err(self.blocked(carrier_index, reason));
                }
                Classification::Uncertain(reason) => {
                    last_reason = reason;
                }
            }
        }
        Err(self.blocked(carrier_index, last_reason))
    }
}
