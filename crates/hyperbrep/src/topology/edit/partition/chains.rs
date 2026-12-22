//! Plan open cuts using the complete endpoint contacts in one face chart.
//! This pass orders the edits. Attachment and validation on each successive
//! revision decide whether the proposed paths really split the material.

use crate::reservation::{push_geometry, reserved_geometry_buffer};
use crate::topology::*;

/// One incident end of a canonical trace. The side selects start (0) or
/// end (1) so two paths sharing both endpoints keep distinct contacts.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct TraceEnd {
    /// Index in the sorted, boundary-filtered input.
    pub(super) trace: usize,
    /// Endpoint in the ordered trace's own direction.
    pub(super) side: usize,
}

/// The two lists contain the other trace ends at each interior junction.
pub(super) type Incidence = [Vec<TraceEnd>; 2];

/// Plan one cut at a time. A free end must attach to a boundary, either
/// already present or created by a prior cut. An interior vertex of an
/// earlier path is also available for subsequent attachments. Isolated
/// traces stay in the individual pass.
///
/// Start with the first eligible trace in canonical order and use
/// breadth-first search to find a shortest continuation by piece count. Equal
/// lengths use pair contact order. A proposal cannot consume a partial
/// path. Unreachable pieces remain subject to individual attachment.
/// Each trace enters the queue at most once per search. Scratch is linear
/// in trace count beyond the incidences and the returned chains.
pub(super) fn open_trace_chains(
    mut adjacency: Vec<Incidence>,
    candidates: &[usize],
    boundary_junctions: &[[bool; 2]],
) -> Result<Vec<Vec<usize>>, TopologyEditError> {
    let mut result = Vec::new();
    if candidates
        .iter()
        .all(|&trace| adjacency[trace].iter().all(Vec::is_empty))
    {
        return Ok(result);
    }
    // Mark ineligible traces before filtering the contact lists. Reuse
    // the same slots for completed cuts once the graph is restricted.
    let mut used = reserved_geometry_buffer(adjacency.len())?;
    used.resize(adjacency.len(), true);
    for &trace in candidates {
        used[trace] = false;
    }
    for &trace in candidates {
        for (neighbors, &boundary) in adjacency[trace].iter_mut().zip(&boundary_junctions[trace]) {
            if boundary {
                neighbors.clear();
            } else {
                neighbors.retain(|peer| !used[peer.trace]);
            }
        }
    }
    let mut previous = reserved_geometry_buffer(adjacency.len())?;
    previous.resize(adjacency.len(), None);
    let mut queue = reserved_geometry_buffer(candidates.len())?;
    loop {
        let exposed = |neighbors: &[TraceEnd]| {
            neighbors.is_empty() || neighbors.iter().any(|peer| used[peer.trace])
        };
        let Some((first, entry)) = candidates.iter().copied().find_map(|trace| {
            if used[trace] || adjacency[trace].iter().all(Vec::is_empty) {
                return None;
            }
            adjacency[trace]
                .iter()
                .position(|side| exposed(side))
                .map(|side| (trace, side))
        }) else {
            break;
        };
        queue.clear();
        previous.fill(None);
        previous[first] = Some(first);
        queue.push(TraceEnd {
            trace: first,
            side: entry,
        });
        let mut cursor = 0;
        let last = loop {
            let Some(&TraceEnd { trace, side }) = queue.get(cursor) else {
                return Ok(result);
            };
            cursor += 1;
            let exit = &adjacency[trace][1 - side];
            if exposed(exit) {
                break trace;
            }
            for &peer in exit {
                if previous[peer.trace].is_none() {
                    previous[peer.trace] = Some(trace);
                    queue.push(peer);
                }
            }
        };
        let mut path = Vec::new();
        let mut trace = last;
        loop {
            used[trace] = true;
            push_geometry(&mut path, trace)?;
            if trace == first {
                break;
            }
            trace = previous[trace].expect("every queued trace has a predecessor");
        }
        path.reverse();
        push_geometry(&mut result, path)?;
    }
    Ok(result)
}

/// Walk exact spatial endpoints in candidate order. A loop edit must
/// lie inside a descendant. Exclude pieces meeting an existing boundary
/// or a cut that will become one before deferred chains run. They remain
/// eligible for individual cuts and open chains. A branch in the face
/// chart also rules out a detached loop. Do not take a cycle out of a
/// connected set of cuts merely because its next spatial endpoint matches.
pub(super) fn closed_trace_chains(
    traces: &[OrderedSurfaceCurveTrace],
    candidates: &[usize],
    boundary_junctions: &[[bool; 2]],
    adjacency: &[Incidence],
) -> Result<Vec<Vec<usize>>, TopologyEditError> {
    let mut ends = reserved_geometry_buffer(traces.len())?;
    for trace in traces {
        ends.push(retained_curve_endpoints(trace.intersection.curve())?);
    }
    let equal = |a: &GeometricPoint3, b: &GeometricPoint3| -> Result<bool, TopologyEditError> {
        Ok(a.coincides_with(b)?)
    };
    let mut used = reserved_geometry_buffer(traces.len())?;
    used.resize(traces.len(), false);
    let mut chains = Vec::new();
    let interior = candidates.iter().copied().filter(|&index| {
        !boundary_junctions[index].contains(&true)
            && adjacency[index].iter().all(|side| side.len() <= 1)
    });
    for first in interior.clone() {
        if used[first] {
            continue;
        }
        let mut chain = crate::reservation::geometry_vec([first])?;
        let mut tail = ends[first].1.clone();
        let mut closed = false;
        loop {
            if chain.len() >= 2 && equal(&tail, &ends[first].0)? {
                closed = true;
                break;
            }
            let mut next = None;
            for index in interior.clone() {
                if used[index] || chain.contains(&index) {
                    continue;
                }
                let (start, end) = &ends[index];
                if equal(start, &tail)? {
                    next = Some((index, end.clone()));
                    break;
                }
                if equal(end, &tail)? {
                    next = Some((index, start.clone()));
                    break;
                }
            }
            let Some((index, new_tail)) = next else {
                break;
            };
            push_geometry(&mut chain, index)?;
            tail = new_tail;
        }
        if closed {
            for index in &chain {
                used[*index] = true;
            }
            push_geometry(&mut chains, chain)?;
        }
    }
    Ok(chains)
}
