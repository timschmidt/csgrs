//! Exact constraint recovery with structural or Delaunay legalization.
//!
//! The public [`crate::cdt`] builders supply an initial triangulation over
//! the sites of a planar graph. The general Delaunay builder first adds
//! crossing sites and splits the constraints. The topology builder accepts
//! an already planar graph. Both can recover a missing edge by flipping a
//! single diagonal or rebuilding the faces crossed by the target segment.
//!
//! Finish with local empty-circle checks or deterministic endpoint ordering.
//! The builders check the resulting topology before publishing it. The shared
//! evaluator tracks any qualified predicates across all these steps.
//! A missing turn can be bypassed only with an independent witness,
//! such as a separating line, a different proved ear or disconnected
//! face components on opposite sides of protected edges.
//!
//! A single local replacement checks and reserves its new links and slots
//! before changing live topology. A batch can fail after earlier flips.
//! Callers must discard that working mesh on error. A refused buffer
//! preserves its collection cause and never triggers a geometric retry.

use crate::cdt::{RoundedSite, reserve_more, reset_buffer, try_push};
use crate::error::{Error, Result};
use crate::polygon::{copy_buffer, polygon_buffer};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
use crate::types::Sign;
use crate::types::{Constraint, Point2, Triangle};
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

/// Planarized sites and edges, with predicate certainty held by the evaluator.
pub(crate) struct PlanarConstraints {
    /// Original points plus exact intersection vertices inserted by planarizing
    /// crossing constraints.
    pub(crate) points: Vec<Point2>,
    /// Constraint subsegments over `points`.
    pub(crate) constraints: Vec<Constraint>,
}

/// Insert all constraints into an existing triangulation.
///
/// `triangles` must triangulate the convex hull of `points`. The function keeps
/// every requested segment as a triangulation edge and restores local Delaunay
/// legality for unconstrained interior edges where exact predicates can decide
/// the required flips.
pub(crate) fn insert_constraints(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    mut triangles: Vec<Triangle>,
    constraints: &[Constraint],
) -> Result<Vec<Triangle>> {
    let mut topology = None;
    let constrained_edges = recover_constraints(
        evaluator,
        points,
        &mut triangles,
        constraints,
        &mut topology,
    )?;
    legalize_unconstrained_edges(
        evaluator,
        points,
        &mut triangles,
        &constrained_edges,
        topology,
    )?;
    Ok(triangles)
}

/// Insert every constraint without imposing a triangle-quality policy on the
/// remaining edges.
///
/// Recover planar edges as in [`insert_constraints`], then canonicalize
/// unprotected diagonals by endpoint order without testing empty circles.
/// Retained adjacency must describe the supplied faces.
pub(crate) fn insert_constraints_topology(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    mut triangles: Vec<Triangle>,
    constraints: &[Constraint],
    mut topology: Option<TriangleTopology>,
) -> Result<Vec<Triangle>> {
    let constrained_edges = recover_constraints(
        evaluator,
        points,
        &mut triangles,
        constraints,
        &mut topology,
    )?;
    canonicalize_unconstrained_edges(
        evaluator,
        points,
        &mut triangles,
        &constrained_edges,
        topology,
    )?;
    Ok(triangles)
}

/// Protect planar subsegments in input order. Scan for existing edges until a mutation
/// needs adjacency, then share that topology and the corridor buffers across targets.
/// Return sorted, distinct protected keys. A later failure can follow
/// successful edits. The caller discards the entire working mesh on error.
fn recover_constraints(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    constraints: &[Constraint],
    topology: &mut Option<TriangleTopology>,
) -> Result<Vec<EdgeKey>> {
    let approximate_points = crate::cdt::rounded_sites(points)?;
    let mut constrained_edges = Vec::new();
    let mut cavity = Vec::new();
    let mut incident_triangles = Vec::new();
    let mut left_chain = Vec::new();
    let mut right_chain = Vec::new();
    for &constraint in constraints {
        let edge = EdgeKey::new(constraint.from, constraint.to);
        if topology.is_none() && triangulation_has_edge(triangles, edge) {
            push_unique_edge(&mut constrained_edges, edge)?;
            continue;
        }
        let topology = match topology {
            Some(topology) => topology,
            None => topology.insert(TriangleTopology::new(triangles, points.len())?),
        };
        recover_constraint(
            ConstraintRecovery {
                evaluator,
                points,
                triangles,
                topology,
                constrained_edges: &constrained_edges,
                approximate_points: approximate_points.as_deref(),
                cavity: &mut cavity,
                incident_triangles: &mut incident_triangles,
                left_chain: &mut left_chain,
                right_chain: &mut right_chain,
            },
            constraint,
        )?;
        push_unique_edge(&mut constrained_edges, edge)?;
    }

    Ok(constrained_edges)
}

/// Planarize caller constraints into exact PSLG subsegments.
///
/// Segment insertion algorithms normally work on a planar straight-line graph.
/// When constraints properly cross or pass through existing vertices, the
/// intersection becomes a graph vertex and each original segment is normalized
/// into subsegments. Constraint recovery then operates only on a valid planar
/// straight-line graph. Take ownership of the original site table.
/// A refused projection, new site or subsegment table aborts the build.
pub(crate) fn planarize_constraints(
    evaluator: &PredicateEvaluator,
    mut planar_points: Vec<Point2>,
    constraints: &[Constraint],
) -> Result<PlanarConstraints> {
    let approximate_points = crate::cdt::rounded_sites(&planar_points)?;

    // Rational-to-binary64 rounding is monotone. Disjoint rounded bounds
    // therefore certify disjoint exact bounds, while every survivor still
    // reaches the exact segment predicate below.
    for first in 0..constraints.len() {
        for second in first + 1..constraints.len() {
            let a = constraints[first];
            let b = constraints[second];
            if constraints_share_endpoint(a, b) {
                continue;
            }
            if approximate_points.as_ref().is_some_and(|points| {
                !crate::cdt::approximate_constraint_bounds_overlap(points, a, b)
            }) {
                continue;
            }

            if predicates::segment_intersection(
                evaluator,
                &planar_points[a.from],
                &planar_points[a.to],
                &planar_points[b.from],
                &planar_points[b.to],
            )?
            .is_proper_crossing()
            {
                let point = segment_intersection_point(evaluator, &planar_points, a, b)?;
                push_unique_point(evaluator, &mut planar_points, point)?;
            }
        }
    }

    let split = split_constraints_at_sites(evaluator, &planar_points, constraints)?;
    Ok(PlanarConstraints {
        points: planar_points,
        constraints: split,
    })
}

/// Partition each indexed segment at all stored sites on it and return the union
/// of the resulting undirected edges. Endpoints must index distinct sites.
/// Construction supplies newly inserted crossing sites. Raw validation uses
/// only the stored sites so it cannot silently repair a missing intersection.
/// Reuse the incident-site list between segments. Failure to grow either
/// list returns a reservation error without a partial constraint set.
pub(crate) fn split_constraints_at_sites(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraints: &[Constraint],
) -> Result<Vec<Constraint>> {
    let approximate_points = crate::cdt::rounded_sites(points)?;
    let mut split = Vec::new();
    let mut on_segment = Vec::new();
    for constraint in constraints {
        on_segment.clear();
        for point_index in 0..points.len() {
            if approximate_points.as_ref().is_some_and(|points| {
                !crate::cdt::approximate_point_within_constraint_bounds(
                    points,
                    *constraint,
                    point_index,
                )
            }) {
                continue;
            }
            if predicates::point_on_segment(
                evaluator,
                &points[constraint.from],
                &points[constraint.to],
                &points[point_index],
            )? {
                try_push(&mut on_segment, point_index, "collect sites on constraint")?;
            }
        }

        sort_indices_on_segment(evaluator, points, constraint, &mut on_segment)?;
        for pair in on_segment.windows(2) {
            push_unique_constraint(&mut split, Constraint::new(pair[0], pair[1]))?;
        }
    }

    Ok(split)
}

/// Construct the supporting-line point after the caller has classified a proper
/// segment crossing. Consume the denominator receipt before publishing the site.
/// A terminal zero cannot establish that the input lines lack a unique point.
fn segment_intersection_point(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    first: Constraint,
    second: Constraint,
) -> Result<Point2> {
    let a = &points[first.from];
    let b = &points[first.to];
    let c = &points[second.from];
    let d = &points[second.to];

    let outcome = hyperlimit::intersect_supporting_lines2(a, b, c, d, evaluator.policy())
        .map_err(Error::Scalar)?;
    let qualified = matches!(
        outcome,
        hyperlimit::PredicateOutcome::Decided {
            certainty: hyperlimit::Certainty::Approximate,
            ..
        }
    );
    evaluator
        .decide(outcome, "constraint line intersection")?
        .ok_or(if qualified {
            Error::PredicateUndecided {
                predicate: "proper crossing with an approximately zero line determinant",
                refinement: None,
            }
        } else {
            Error::InvalidInput {
                reason: "properly crossing constraint lines have no unique intersection",
            }
        })
}

/// Return the first equal site's index or append the new exact point. Comparison
/// failures propagate before the point table is extended.
fn push_unique_point(
    evaluator: &PredicateEvaluator,
    points: &mut Vec<Point2>,
    point: Point2,
) -> Result<usize> {
    for (index, candidate) in points.iter().enumerate() {
        if predicates::points_equal(evaluator, candidate, &point)? {
            return Ok(index);
        }
    }

    let index = points.len();
    try_push(points, point, "append constraint intersection")?;
    Ok(index)
}

/// Recognize a common site by index so adjacent segments skip the proper-crossing test.
/// This requires a point table with distinct sites.
fn constraints_share_endpoint(first: Constraint, second: Constraint) -> bool {
    first.from == second.from
        || first.from == second.to
        || first.to == second.from
        || first.to == second.to
}

/// Sort incident sites in increasing x, using y for a vertical segment.
/// If x order is unresolved, a proved change in y also gives an injective
/// coordinate on the supporting line. Either order can reverse the caller's
/// traversal. Comparisons on the chosen axis must succeed even after swaps.
fn sort_indices_on_segment(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraint: &Constraint,
    indices: &mut [usize],
) -> Result<()> {
    let use_x = match compare_segment_axis_reals(
        evaluator,
        &points[constraint.from].x,
        &points[constraint.to].x,
        "compare_constraint_endpoint_x",
    ) {
        Ok(order) => order != Ordering::Equal,
        Err(error) if error.is_deferrable_predicate() => {
            if compare_segment_axis_reals(
                evaluator,
                &points[constraint.from].y,
                &points[constraint.to].y,
                "compare_constraint_endpoint_y",
            )? == Ordering::Equal
            {
                return Err(error);
            }
            false
        }
        Err(error) => return Err(error),
    };

    for index in 1..indices.len() {
        let mut cursor = index;
        while cursor > 0
            && compare_segment_indices(
                evaluator,
                points,
                indices[cursor],
                indices[cursor - 1],
                use_x,
            )? == Ordering::Less
        {
            indices.swap(cursor, cursor - 1);
            cursor -= 1;
        }
    }

    Ok(())
}

/// Compare just the selected varying coordinate of two sites on a segment, preserving the
/// axis in a failure diagnostic.
fn compare_segment_indices(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    left: usize,
    right: usize,
    use_x: bool,
) -> Result<Ordering> {
    if use_x {
        compare_segment_axis_reals(
            evaluator,
            &points[left].x,
            &points[right].x,
            "compare_segment_x",
        )
    } else {
        compare_segment_axis_reals(
            evaluator,
            &points[left].y,
            &points[right].y,
            "compare_segment_y",
        )
    }
}

/// Consume the scalar ordering under the operation policy, recording any qualified
/// decision or returning the named predicate failure.
fn compare_segment_axis_reals(
    evaluator: &PredicateEvaluator,
    left: &crate::types::Real,
    right: &crate::types::Real,
    predicate: &'static str,
) -> Result<Ordering> {
    // Points have already been certified to lie on this segment. The remaining
    // subsegment split order is therefore a scalar exact-ordering predicate,
    // which belongs in hyperlimit rather than CDT topology.
    evaluator.decide(
        hyperlimit::compare_reals(left, right, evaluator.policy()),
        predicate,
    )
}

/// Append only the first occurrence of each undirected subsegment, retaining its position
/// and endpoint order. Propagate any refused growth of the edge table.
fn push_unique_constraint(constraints: &mut Vec<Constraint>, constraint: Constraint) -> Result<()> {
    let edge = EdgeKey::new(constraint.from, constraint.to);
    if !constraints
        .iter()
        .any(|existing| EdgeKey::new(existing.from, existing.to) == edge)
    {
        try_push(constraints, constraint, "append split constraint")?;
    }
    Ok(())
}

/// Result of searching the incident fan for a route from the first endpoint.
#[derive(Clone, Copy)]
enum ConstraintLocation {
    /// One triangle already contains both target indices, so recovery needs no edits.
    ExistingEdge,
    /// The segment must cross an interior edge before it reaches its second endpoint.
    FirstCrossing(
        /// Side and adjacency evidence for the first step of the walk.
        ConstraintCrossing,
    ),
}

/// Incidence and side decisions that seed the corridor without repeating the intersection
/// test.
#[derive(Clone, Copy)]
struct ConstraintCrossing {
    /// Undirected key of the first edge crossed in its relative interior.
    edge: EdgeKey,
    /// Signs of the key's lower and higher indexed sites relative to the directed target,
    /// in that order.
    edge_sides: [Sign; 2],
    /// Triangle containing the starting site and the exit edge.
    before: usize,
    /// Reciprocal neighbor entered across the exit edge.
    after: usize,
}

/// Borrow the current triangulation, policy and reusable search buffers for one planar
/// subsegment. All indices refer to the same point and triangle tables.
struct ConstraintRecovery<'a> {
    /// Operation-local predicate decisions and cumulative certainty, including any
    /// applicable collinearity facts.
    evaluator: &'a PredicateEvaluator,
    /// Distinct sites including any intersections added during planarization.
    points: &'a [Point2],
    /// Faces to patch in place once a replacement passes its local checks.
    triangles: &'a mut Vec<Triangle>,
    /// Neighbor and vertex incidence synchronized with the mutable face table.
    topology: &'a mut TriangleTopology,
    /// Sorted keys of edges recovered earlier that this walk may neither cross nor
    /// discard.
    constrained_edges: &'a [EdgeKey],
    /// Optional monotone rounded coordinates for rejecting disjoint bounding boxes before
    /// testing crossings.
    approximate_points: Option<&'a [RoundedSite]>,
    /// Membership flags for triangles removed together in a multi-edge walk.
    cavity: &'a mut Vec<bool>,
    /// Work list for the starting fan, reused for sorted cavity slot indices.
    incident_triangles: &'a mut Vec<usize>,
    /// Start-to-end walk through positive-side vertices, including repeated visits along
    /// protected chords.
    left_chain: &'a mut Vec<usize>,
    /// Start-to-end walk through negative-side vertices, closed implicitly along the
    /// target.
    right_chain: &'a mut Vec<usize>,
}

/// Accept a represented edge immediately or rebuild its entire crossed corridor. Leave
/// legalization to the caller after the batch.
fn recover_constraint(recovery: ConstraintRecovery<'_>, constraint: Constraint) -> Result<()> {
    let location = locate_constraint_from_endpoint(
        recovery.evaluator,
        recovery.points,
        recovery.triangles,
        recovery.topology,
        constraint,
        recovery.approximate_points,
        recovery.incident_triangles,
    )?;
    let ConstraintLocation::FirstCrossing(first) = location else {
        return Ok(());
    };

    // Recover one complete crossed-triangle corridor. Rebuilding and sorting
    // global edge incidence after each individually legal flip repeats work
    // proportional to the whole triangulation and can become superlinear in
    // the number of crossings. The exact cavity is the standard structural
    // unit of segment insertion; unconstrained Delaunay legality is restored
    // once after all protected segments have been recovered.
    recover_constraint_cavity(recovery, constraint, first)
}

/// Search both directions around the starting site for an incident target edge or a unique
/// proper exit. Reject missing incidence and multiple exits. A missing route or boundary
/// crossing is unsupported.
fn locate_constraint_from_endpoint(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &[Triangle],
    topology: &TriangleTopology,
    constraint: Constraint,
    approximate_points: Option<&[RoundedSite]>,
    incident_triangles: &mut Vec<usize>,
) -> Result<ConstraintLocation> {
    incident_triangles.clear();
    let Some(start) = topology.vertex_triangle(constraint.from) else {
        return Err(Error::InvalidInput {
            reason: "constraint endpoint is absent from triangulation topology",
        });
    };
    try_push(incident_triangles, start, "walk incident faces")?;
    let mut cursor = 0;
    let mut crossing = None;
    while cursor < incident_triangles.len() {
        let triangle_index = incident_triangles[cursor];
        cursor += 1;
        let triangle = triangles[triangle_index];
        if !triangle.contains(&constraint.from) {
            return Err(Error::InvalidInput {
                reason: "vertex topology references a nonincident triangle",
            });
        }
        if triangle.contains(&constraint.to) {
            return Ok(ConstraintLocation::ExistingEdge);
        }

        for edge in triangle_edges(triangle) {
            if edge.contains(constraint.from) {
                if let Some(neighbor) = topology.neighbor_across(triangles, triangle_index, edge)?
                    && !incident_triangles.contains(&neighbor)
                {
                    try_push(incident_triangles, neighbor, "walk incident faces")?;
                }
                continue;
            }
            let Some(edge_sides) = edge_proper_crossing_sides(
                evaluator,
                points,
                edge,
                constraint,
                approximate_points,
            )?
            else {
                continue;
            };
            if crossing.is_some() {
                return Err(Error::InvalidInput {
                    reason: "constraint leaves its endpoint through multiple triangle edges",
                });
            }
            let Some(after) = topology.neighbor_across(triangles, triangle_index, edge)? else {
                return Err(Error::UnsupportedFeature {
                    feature: "constraint cavity crosses a boundary edge",
                });
            };
            crossing = Some(ConstraintLocation::FirstCrossing(ConstraintCrossing {
                edge,
                edge_sides,
                before: triangle_index,
                after,
            }));
        }
    }
    crossing.ok_or(Error::UnsupportedFeature {
        feature: "constraint cavity contains no crossed triangles",
    })
}

/// Walk a planar segment through reciprocal neighbors. Reject protected crossings and
/// inconsistent advancement. Flip a single crossing directly, otherwise triangulate both
/// sides and retry an incomplete patch after closing unprotected holes. Check face count
/// and required edges before committing the patch.
fn recover_constraint_cavity(
    recovery: ConstraintRecovery<'_>,
    constraint: Constraint,
    first: ConstraintCrossing,
) -> Result<()> {
    let ConstraintRecovery {
        evaluator,
        points,
        triangles,
        topology,
        constrained_edges,
        approximate_points,
        cavity,
        incident_triangles,
        left_chain,
        right_chain,
    } = recovery;
    let ConstraintCrossing {
        edge: first_edge,
        edge_sides: first_edge_sides,
        before: first_before,
        after: first_after,
    } = first;
    if constrained_edges.binary_search(&first_edge).is_ok() {
        return Err(Error::InvalidInput {
            reason: "constraint crosses an existing constrained edge",
        });
    }
    let first_adjacent = adjacent_triangles(triangles, first_edge, [first_before, first_after])?;
    // Build both half-hole boundaries while walking the exact line corridor.
    // A non-crossed edge shared by nonconsecutive corridor faces appears once
    // in each direction in its side chain. Retaining that weakly-simple spike
    // preserves prior constrained chords without absorbing the component that
    // they protect or searching the global cavity boundary afterward.
    left_chain.clear();
    right_chain.clear();
    try_push(left_chain, constraint.from, "trace constraint corridor")?;
    try_push(right_chain, constraint.from, "trace constraint corridor")?;
    for (vertex, side) in [first_edge.from, first_edge.to]
        .into_iter()
        .zip(first_edge_sides)
    {
        match side {
            Sign::Positive => try_push(left_chain, vertex, "trace constraint corridor")?,
            Sign::Negative => try_push(right_chain, vertex, "trace constraint corridor")?,
            Sign::Zero => {
                return Err(Error::InvalidInput {
                    reason: "constraint corridor contains an unsplit collinear vertex",
                });
            }
        }
    }
    if left_chain.len() != 2 || right_chain.len() != 2 {
        return Err(Error::InvalidInput {
            reason: "constraint corridor first edge does not straddle the target",
        });
    }
    let mut crossing_count = 1usize;
    let mut incoming = first_edge;
    let mut current = first_after;
    while !triangles[current].contains(&constraint.to) {
        let mut outgoing = None;
        for edge in triangle_edges(triangles[current]) {
            if edge == incoming {
                continue;
            }
            let Some(edge_sides) = edge_proper_crossing_sides(
                evaluator,
                points,
                edge,
                constraint,
                approximate_points,
            )?
            else {
                continue;
            };
            if outgoing.replace((edge, edge_sides)).is_some() {
                return Err(Error::InvalidInput {
                    reason: "constraint crosses multiple outgoing edges of one triangle",
                });
            }
        }
        let Some((edge, edge_sides)) = outgoing else {
            return Err(Error::UnsupportedFeature {
                feature: "constraint corridor ends before its target endpoint",
            });
        };
        if constrained_edges.binary_search(&edge).is_ok() {
            return Err(Error::InvalidInput {
                reason: "constraint crosses an existing constrained edge",
            });
        }
        let Some(next) = topology.neighbor_across(triangles, current, edge)? else {
            return Err(Error::UnsupportedFeature {
                feature: "constraint cavity crosses a boundary edge",
            });
        };
        let next_vertex = triangles[current]
            .iter()
            .copied()
            .find(|&vertex| !incoming.contains(vertex))
            .ok_or(Error::InvalidInput {
                reason: "constraint corridor triangle has no advancing vertex",
            })?;
        let next_side = if next_vertex == edge.from {
            edge_sides[0]
        } else if next_vertex == edge.to {
            edge_sides[1]
        } else {
            return Err(Error::InvalidInput {
                reason: "constraint corridor advancing vertex is absent from its outgoing edge",
            });
        };
        match next_side {
            Sign::Positive => try_push(left_chain, next_vertex, "trace constraint corridor")?,
            Sign::Negative => try_push(right_chain, next_vertex, "trace constraint corridor")?,
            Sign::Zero => {
                return Err(Error::InvalidInput {
                    reason: "constraint corridor contains an unsplit collinear vertex",
                });
            }
        }
        crossing_count += 1;
        if crossing_count > triangles.len() {
            return Err(Error::InvalidInput {
                reason: "constraint corridor does not terminate",
            });
        }
        if crossing_count == 2 {
            reset_buffer(cavity, triangles.len(), false, "mark corridor faces")?;
            mark_cavity_triangles(cavity, first_adjacent);
        }
        mark_cavity_triangles(
            cavity,
            adjacent_triangles(triangles, edge, [current, next])?,
        );
        incoming = edge;
        current = next;
    }
    try_push(left_chain, constraint.to, "trace constraint corridor")?;
    try_push(right_chain, constraint.to, "trace constraint corridor")?;
    if crossing_count == 1 {
        let replacement = EdgeKey::new(first_adjacent[0].opposite, first_adjacent[1].opposite);
        // A proper crossing between the shared edge and the opposite-vertex
        // diagonal is already the exact convex-quadrilateral certificate.
        // Reuse it instead of repeating the same four side orientations.
        if replacement == EdgeKey::new(constraint.from, constraint.to) {
            return replace_adjacent_edge_in_topology(
                evaluator,
                points,
                triangles,
                topology,
                first_edge,
                first_adjacent,
            );
        }
        reset_buffer(cavity, triangles.len(), false, "mark corridor faces")?;
        mark_cavity_triangles(cavity, first_adjacent);
    }
    collect_cavity_indices(incident_triangles, cavity)?;
    let cavity_indices = incident_triangles;
    let target = EdgeKey::new(constraint.from, constraint.to);
    let mut replacement = match triangulate_cavity_region(
        evaluator,
        points,
        triangles,
        cavity_indices.as_slice(),
        [left_chain, right_chain],
        &[],
    ) {
        Ok(replacement) => Some(replacement),
        Err(Error::NoEarFound) => None,
        Err(error) => return Err(error),
    };
    let direct_is_complete = match &replacement {
        Some(replacement) if replacement.len() == cavity_indices.len() => {
            triangulation_has_edge(replacement, target)
                && replacement_retains_chain_constraints(
                    [left_chain, right_chain],
                    constrained_edges,
                    replacement,
                )
        }
        _ => false,
    };
    if !direct_is_complete {
        // A line corridor can wrap around an unselected, unconstrained face
        // component and expose a weak half-hole. Absorb exactly those enclosed
        // components, then erase only the boundary detours that became
        // internal. Protected detours remain in the ordered half-hole.
        close_constraint_cavity_holes(topology, triangles, constrained_edges, cavity)?;
        collect_cavity_indices(cavity_indices, cavity)?;
        let mut boundary_edges = Vec::new();
        collect_cavity_boundary(
            topology,
            triangles,
            cavity,
            cavity_indices.as_slice(),
            &mut boundary_edges,
        )?;
        prune_absorbed_chain_detours(left_chain, constrained_edges, &boundary_edges);
        prune_absorbed_chain_detours(right_chain, constrained_edges, &boundary_edges);
        replacement = Some(triangulate_cavity_region(
            evaluator,
            points,
            triangles,
            cavity_indices.as_slice(),
            [left_chain, right_chain],
            constrained_edges,
        )?);
    }
    let Some(replacement) = replacement else {
        return Err(Error::NoEarFound);
    };
    if replacement.len() != cavity_indices.len() {
        return Err(Error::UnsupportedFeature {
            feature: "constraint cavity retriangulation changed triangle count",
        });
    }
    if !triangulation_has_edge(&replacement, target) {
        return Err(Error::UnsupportedFeature {
            feature: "constraint cavity retriangulation omitted the target edge",
        });
    }
    if !direct_is_complete
        && !replacement_retains_chain_constraints(
            [left_chain, right_chain],
            constrained_edges,
            &replacement,
        )
    {
        return Err(Error::UnsupportedFeature {
            feature: "constraint cavity retriangulation omitted a protected edge",
        });
    }
    topology.replace_region(triangles, cavity_indices.as_slice(), &replacement, None)?;
    Ok(())
}

/// Reuse the incident fan buffer for the sorted faces of a corridor.
/// Recompute from the mask after absorbing enclosed components.
fn collect_cavity_indices(indices: &mut Vec<usize>, cavity: &[bool]) -> Result<()> {
    indices.clear();
    for (index, &selected) in cavity.iter().enumerate() {
        if selected {
            try_push(indices, index, "collect corridor faces")?;
        }
    }
    Ok(())
}

/// Include both owners of a crossed edge in the removal mask, allowing consecutive edges
/// to share a face.
fn mark_cavity_triangles(cavity: &mut [bool], adjacent: [AdjacentTriangle; 2]) {
    cavity[adjacent[0].triangle] = true;
    cavity[adjacent[1].triangle] = true;
}

/// Triangulate the positive and negative walks with their known opposite windings, then
/// reinsert absent cavity sites in index order. On retry retain protected
/// reversals and repeated visits around protected components.
fn triangulate_cavity_region(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &[Triangle],
    cavity_indices: &[usize],
    sides: [&[usize]; 2],
    protected_edges: &[EdgeKey],
) -> Result<Vec<Triangle>> {
    // Each selected face contributes three vertex indices. Both
    // selections come from a mask over the same triangle table.
    let mut cavity_vertices = polygon_buffer(cavity_indices.len() * 3, "collect corridor sites")?;
    for &index in cavity_indices {
        cavity_vertices.extend(triangles[index]);
    }
    cavity_vertices.sort_unstable();
    cavity_vertices.dedup();

    let mut replacement = polygon_buffer(cavity_indices.len(), "rebuild corridor faces")?;
    // The corridor walk orders both half-hole chains from the constraint's
    // start to its end and classifies every interior vertex against that
    // directed line. Closing the positive-side (left) chain along the
    // constraint is therefore clockwise; closing the negative-side (right)
    // chain is counterclockwise. Weakly-simple protected-edge spikes add zero
    // signed area and do not change either winding. Carry that exact topology
    // fact into ear selection instead of rebuilding the whole-ring area.
    for (side, winding) in sides.into_iter().zip([Sign::Negative, Sign::Positive]) {
        if side.len() >= 3 {
            triangulate_cavity_side(
                evaluator,
                points,
                copy_buffer(side, "clip corridor side")?,
                winding,
                protected_edges,
                &mut replacement,
            )?;
        }
    }
    let mut replacement_topology = None;
    for vertex in cavity_vertices {
        if replacement
            .iter()
            .any(|triangle| triangle.contains(&vertex))
        {
            continue;
        }
        crate::cdt::insert_topology_point(
            evaluator,
            points,
            &mut replacement,
            vertex,
            &mut replacement_topology,
        )?;
    }
    Ok(replacement)
}

/// Require every protected consecutive pair of either walk to occur in a replacement face,
/// including chords traversed in both directions.
fn replacement_retains_chain_constraints(
    sides: [&[usize]; 2],
    constrained_edges: &[EdgeKey],
    replacement: &[Triangle],
) -> bool {
    for side in sides {
        for pair in side.windows(2) {
            let edge = EdgeKey::new(pair[0], pair[1]);
            if constrained_edges.binary_search(&edge).is_ok()
                && !triangulation_has_edge(replacement, edge)
            {
                return false;
            }
        }
    }
    true
}

/// Collect and sort the edges with just one owner inside the selected region. Verify
/// reciprocal neighbors while distinguishing a hull edge from a link to an outside face.
fn collect_cavity_boundary(
    topology: &TriangleTopology,
    triangles: &[Triangle],
    cavity: &[bool],
    cavity_indices: &[usize],
    boundary_edges: &mut Vec<EdgeKey>,
) -> Result<()> {
    boundary_edges.clear();
    for &triangle_index in cavity_indices {
        for edge in triangle_edges(triangles[triangle_index]) {
            if topology
                .neighbor_across(triangles, triangle_index, edge)?
                .is_none_or(|neighbor| !cavity[neighbor])
            {
                try_push(boundary_edges, edge, "collect corridor boundary")?;
            }
        }
    }
    boundary_edges.sort_unstable();
    Ok(())
}

/// Remove a closed subwalk only when every traversed edge is now internal and unprotected.
/// Revisit the preceding vertex to catch newly exposed detours.
fn prune_absorbed_chain_detours(
    chain: &mut Vec<usize>,
    constrained_edges: &[EdgeKey],
    boundary_edges: &[EdgeKey],
) {
    let mut first = 0;
    while first + 1 < chain.len() {
        let Some(second) = (first + 1..chain.len()).find(|&index| chain[index] == chain[first])
        else {
            first += 1;
            continue;
        };
        let absorbed = chain[first..=second].windows(2).all(|pair| {
            let edge = EdgeKey::new(pair[0], pair[1]);
            constrained_edges.binary_search(&edge).is_err()
                && boundary_edges.binary_search(&edge).is_err()
        });
        if absorbed {
            chain.drain(first + 1..=second);
            first = first.saturating_sub(1);
        } else {
            first += 1;
        }
    }
}

/// Add only unprotected face components enclosed by the walked corridor.
fn close_constraint_cavity_holes(
    topology: &TriangleTopology,
    triangles: &[Triangle],
    constrained_edges: &[EdgeKey],
    cavity: &mut [bool],
) -> Result<()> {
    let mut visited = polygon_buffer(cavity.len(), "mark corridor components")?;
    visited.resize(cavity.len(), false);
    let mut stack = Vec::new();
    let mut component = Vec::new();
    for seed in 0..cavity.len() {
        if cavity[seed] || visited[seed] {
            continue;
        }
        visited[seed] = true;
        stack.clear();
        component.clear();
        try_push(&mut stack, seed, "visit corridor components")?;
        let mut enclosed = true;
        while let Some(triangle) = stack.pop() {
            try_push(&mut component, triangle, "collect corridor component")?;
            for edge in triangle_edges(triangles[triangle]) {
                if constrained_edges.binary_search(&edge).is_ok() {
                    enclosed = false;
                    continue;
                }
                let Some(neighbor) = topology.neighbor_across(triangles, triangle, edge)? else {
                    enclosed = false;
                    continue;
                };
                if !cavity[neighbor] && !visited[neighbor] {
                    visited[neighbor] = true;
                    try_push(&mut stack, neighbor, "visit corridor components")?;
                }
            }
        }
        if enclosed {
            for &triangle in &component {
                cavity[triangle] = true;
            }
        }
    }
    Ok(())
}

/// Clip ears in the supplied winding, first removing intermediate zero turns
/// except at protected reversals or repeated visits on a protected walk.
/// An unresolved turn cannot authorize removing a vertex. Keep it and
/// look for a proved ear instead. If the scan stalls, return the missing
/// proof or `NoEarFound` when all candidates were decided. The last
/// triangle must have a decided nonzero turn.
/// Append directly to the candidate replacement. A failure
/// can leave earlier ears in this private table, so the caller must
/// discard the entire candidate before a geometric retry.
fn triangulate_cavity_side(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    mut ring: Vec<usize>,
    winding: Sign,
    protected_edges: &[EdgeKey],
    triangles: &mut Vec<Triangle>,
) -> Result<()> {
    // Remove straight-chain vertices before emitting any ears. If a vertex is
    // discarded after an adjacent ear has already been committed, it remains
    // present in that ear while its newly exposed sliver is silently omitted.
    // The caller reinserts every omitted cavity vertex into the completed
    // topology, preserving both the boundary and Euler triangle count.
    let mut undecided = None;
    loop {
        let mut collinear = None;
        for position in 1..ring.len().saturating_sub(1) {
            let previous = ring[position - 1];
            let current = ring[position];
            let next = ring[position + 1];
            // A–B–A has zero turn but carries both sides of the chord A–B.
            if previous == next
                && protected_edges
                    .binary_search(&EdgeKey::new(previous, current))
                    .is_ok()
            {
                continue;
            }
            if candidate_decision(
                predicates::orient2(
                    evaluator,
                    &points[previous],
                    &points[current],
                    &points[next],
                ),
                &mut undecided,
            )? == Some(Sign::Zero)
            {
                // Reinsertion restores only absent sites. On retry, erasing
                // one visit to B in A–B–C–B–A can lose the protected chord
                // B–C or span across B while another face still uses it.
                if !protected_edges.is_empty()
                    && (ring[..position].contains(&current)
                        || ring[position + 1..].contains(&current))
                {
                    continue;
                }
                collinear = Some(position);
                break;
            }
        }
        let Some(position) = collinear else {
            break;
        };
        ring.remove(position);
    }
    if ring.len() < 3 || winding == Sign::Zero {
        return Err(Error::NoEarFound);
    }

    reserve_more(triangles, ring.len() - 2, "rebuild corridor faces")?;
    while ring.len() > 3 {
        let mut ear = None;
        'candidate: for position in 0..ring.len() {
            let previous = ring[(position + ring.len() - 1) % ring.len()];
            let current = ring[position];
            let next = ring[(position + 1) % ring.len()];
            let Some(turn) = candidate_decision(
                predicates::orient2(
                    evaluator,
                    &points[previous],
                    &points[current],
                    &points[next],
                ),
                &mut undecided,
            )?
            else {
                continue;
            };
            if turn != winding {
                continue;
            }
            for &candidate in &ring {
                if candidate == previous || candidate == current || candidate == next {
                    continue;
                }
                let inside = predicates::point_in_or_on_triangle_with_orientation(
                    evaluator,
                    &points[previous],
                    &points[current],
                    &points[next],
                    &points[candidate],
                    turn,
                );
                if candidate_decision(inside, &mut undecided)? != Some(false) {
                    continue 'candidate;
                }
            }
            ear = Some((position, [previous, current, next], turn));
            break;
        }
        let Some((position, triangle, turn)) = ear else {
            return Err(undecided.unwrap_or(Error::NoEarFound));
        };
        triangles.push(oriented_triangle(turn, triangle)?);
        ring.remove(position);
    }
    if ring.len() == 3 {
        triangles.push(make_oriented(
            evaluator,
            points,
            [ring[0], ring[1], ring[2]],
        )?);
    }
    Ok(())
}

/// Retain the first missing predicate proof while looking for a decisive
/// alternative. A storage refusal or any other error stops the search.
/// Callers must propagate the saved error if the search is inconclusive.
fn candidate_decision<T>(result: Result<T>, undecided: &mut Option<Error>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_deferrable_predicate() => {
            undecided.get_or_insert(error);
            Ok(None)
        }
        Err(error) => Err(error),
    }
}

/// A proper crossing requires strict separation in both directions.
/// A zero turn or two matching signs disprove it even when another
/// turn needs refinement. Only four decided signs can prove a crossing.
/// The returned pair follows edge index order relative to the directed
/// constraint. Shared indices and disjoint boxes need no predicates.
fn edge_proper_crossing_sides(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    edge: EdgeKey,
    constraint: Constraint,
    approximate_points: Option<&[RoundedSite]>,
) -> Result<Option<[Sign; 2]>> {
    if edge.contains(constraint.from) || edge.contains(constraint.to) {
        return Ok(None);
    }
    if approximate_points.is_some_and(|points| {
        !crate::cdt::approximate_constraint_bounds_overlap(
            points,
            constraint,
            Constraint::new(edge.from, edge.to),
        )
    }) {
        return Ok(None);
    }
    let mut undecided = None;
    let mut sides = |a: usize, b: usize, c: usize, d: usize| -> Result<[Option<Sign>; 2]> {
        let mut side = |i: usize| {
            candidate_decision(
                predicates::orient2(evaluator, &points[a], &points[b], &points[i]),
                &mut undecided,
            )
        };
        Ok([side(c)?, side(d)?])
    };
    let excludes = |pair: [Option<Sign>; 2]| match pair {
        [Some(a), Some(b)] => !signs_strictly_differ(a, b),
        [Some(Sign::Zero), _] | [_, Some(Sign::Zero)] => true,
        _ => false,
    };
    let edge_sides = sides(constraint.from, constraint.to, edge.from, edge.to)?;
    if excludes(edge_sides) || excludes(sides(edge.from, edge.to, constraint.from, constraint.to)?)
    {
        return Ok(None);
    }
    if let Some(error) = undecided {
        return Err(error);
    }
    Ok(Some(edge_sides.map(|s| s.expect("all four turns decided"))))
}

/// Restore local legality on a triangulated polygon whose only protected edges
/// are its boundary rings. The legalization schedules visit two-owner edges;
/// each exterior or hole boundary edge has just one owner and cannot flip.
#[cfg(feature = "earcut")]
pub(crate) fn legalize_polygon_interior(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    topology: Option<TriangleTopology>,
) -> Result<()> {
    legalize_unconstrained_edges(evaluator, points, triangles, &[], topology)
}

/// Restore local empty-circle legality on unconstrained interior edges. Use a queue when
/// adjacency survived insertion and repeated sorted scans otherwise. Both paths leave
/// cocircular ties in place.
fn legalize_unconstrained_edges(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    constrained_edges: &[EdgeKey],
    topology: Option<TriangleTopology>,
) -> Result<()> {
    match topology {
        Some(topology) => restore_unconstrained_edges(
            evaluator,
            points,
            triangles,
            constrained_edges,
            topology,
            EdgeSchedule::Delaunay,
        ),
        None => restore_unconstrained_edges_by_scan(
            evaluator,
            points,
            triangles,
            constrained_edges,
            EdgeSchedule::Delaunay,
        ),
    }
}

/// Choose one structural triangulation without evaluating empty circles.
///
/// Decreasing single-edge flips cheaply establish the usual canonical cells,
/// but they can stop at different local minima beside collinear vertices.
/// Complete the selection with exact constraint recovery in endpoint-pair
/// order. An admissible edge is protected before considering any later pair,
/// so its choice depends only on the ordered points and authored constraints,
/// not the initial triangulation or the surrounding protected cells.
fn canonicalize_unconstrained_edges(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    constrained_edges: &[EdgeKey],
    topology: Option<TriangleTopology>,
) -> Result<()> {
    match topology {
        Some(topology) => restore_unconstrained_edges(
            evaluator,
            points,
            triangles,
            constrained_edges,
            topology,
            EdgeSchedule::Lexicographic,
        ),
        None => restore_unconstrained_edges_by_scan(
            evaluator,
            points,
            triangles,
            constrained_edges,
            EdgeSchedule::Lexicographic,
        ),
    }?;
    complete_lexicographic_edges(evaluator, points, triangles, constrained_edges)
}

/// Protect the hull and supplied constraints, then select admissible pairs in increasing
/// index order until the original edge count is reached. Recover absent pairs using the
/// same corridor checks. An undecided geometric test permits rejection
/// only when the protected edges separate the endpoint faces. Fail if
/// all pairs are exhausted before completing the mesh.
fn complete_lexicographic_edges(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    constrained_edges: &[EdgeKey],
) -> Result<()> {
    let mut protected = copy_buffer(constrained_edges, "copy protected edges")?;
    let mut edge_count = 0;
    for entry in TopologyEdges::new(triangles)?.iter() {
        let (edge, owners) = entry?;
        edge_count += 1;
        // Every triangulation contains the same subdivided convex-hull edges.
        if owners.is_none() {
            push_unique_edge(&mut protected, edge)?;
        }
    }
    if protected.len() == edge_count {
        return Ok(());
    }

    let approximate_points = crate::cdt::rounded_sites(points)?;
    let mut topology = None;
    let mut cavity = Vec::new();
    let mut incident_triangles = Vec::new();
    let mut left_chain = Vec::new();
    let mut right_chain = Vec::new();
    for from in 0..points.len() {
        for to in from + 1..points.len() {
            let edge = EdgeKey::new(from, to);
            if protected.binary_search(&edge).is_ok() {
                continue;
            }
            let constraint = Constraint::new(from, to);
            if !triangulation_has_edge(triangles, edge) {
                match canonical_edge_is_admissible(
                    evaluator,
                    points,
                    constraint,
                    &protected,
                    approximate_points.as_deref(),
                ) {
                    Ok(true) => {}
                    Ok(false) => continue,
                    Err(error) if error.is_deferrable_predicate() => {
                        if crate::cdt_validate::separated_by_protected_edges(
                            triangles,
                            constraint,
                            |a, b| protected.binary_search(&EdgeKey::new(a, b)).is_ok(),
                        )? {
                            continue;
                        }
                        return Err(error);
                    }
                    Err(error) => return Err(error),
                }
                let topology = match &mut topology {
                    Some(topology) => topology,
                    None => topology.insert(TriangleTopology::new(triangles, points.len())?),
                };
                recover_constraint(
                    ConstraintRecovery {
                        evaluator,
                        points,
                        triangles,
                        topology,
                        constrained_edges: &protected,
                        approximate_points: approximate_points.as_deref(),
                        cavity: &mut cavity,
                        incident_triangles: &mut incident_triangles,
                        left_chain: &mut left_chain,
                        right_chain: &mut right_chain,
                    },
                    constraint,
                )?;
            }
            // An existing edge already has the required incidence proof.
            // Keeping it avoids changing an already canonical triangle stream.
            push_unique_edge(&mut protected, edge)?;
            if protected.len() == edge_count {
                return Ok(());
            }
        }
    }
    Err(Error::InvalidInput {
        reason: "canonical edge selection did not triangulate the convex hull",
    })
}

/// Reject a proposed diagonal if it properly crosses a protected edge or passes through
/// another site. Apply optional bounding-box exclusions before asking for exact or
/// policy-qualified decisions.
fn canonical_edge_is_admissible(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraint: Constraint,
    protected: &[EdgeKey],
    approximate_points: Option<&[RoundedSite]>,
) -> Result<bool> {
    for &edge in protected {
        if edge_proper_crossing_sides(evaluator, points, edge, constraint, approximate_points)?
            .is_some()
        {
            return Ok(false);
        }
    }
    for (index, point) in points.iter().enumerate() {
        if index == constraint.from || index == constraint.to {
            continue;
        }
        if approximate_points.is_some_and(|points| {
            !crate::cdt::approximate_point_within_constraint_bounds(points, constraint, index)
        }) {
            continue;
        }
        if predicates::point_on_segment(
            evaluator,
            &points[constraint.from],
            &points[constraint.to],
            point,
        )? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Rule deciding whether to exchange the diagonal of a strictly convex pair of adjacent
/// triangles.
#[derive(Clone, Copy)]
enum EdgeSchedule {
    /// Flip only on a strict empty-circle violation, preserving ties.
    Delaunay,
    /// Prefer a smaller undirected endpoint pair without evaluating a circle predicate.
    Lexicographic,
}

/// Process two-owner edges in increasing key and slot order. Discard stale entries after
/// flips, check current adjacency and enqueue the changed faces. Errors can follow earlier
/// local edits to the working mesh.
fn restore_unconstrained_edges(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    constrained_edges: &[EdgeKey],
    mut topology: TriangleTopology,
    schedule: EdgeSchedule,
) -> Result<()> {
    let mut pending = BinaryHeap::new();
    for (triangle, indices) in triangles.iter().copied().enumerate() {
        for (slot, edge) in triangle_edges(indices).into_iter().enumerate() {
            let neighbor = topology.neighbors[triangle][slot];
            if neighbor.is_some_and(|neighbor| triangle < neighbor)
                && constrained_edges.binary_search(&edge).is_err()
            {
                queue_edge(&mut pending, edge, triangle)?;
            }
        }
    }
    while let Some(Reverse((edge, owner))) = pending.pop() {
        if constrained_edges.binary_search(&edge).is_ok() {
            continue;
        }
        if !triangles
            .get(owner)
            .is_some_and(|triangle| triangle_contains_edge(*triangle, edge))
        {
            continue;
        }
        let Some(neighbor) = topology.neighbor_across(triangles, owner, edge)? else {
            continue;
        };
        let adjacent = adjacent_triangles(triangles, edge, [owner, neighbor])?;
        let [first, second] = adjacent;
        let should_flip = match schedule {
            EdgeSchedule::Delaunay => {
                edge_is_illegal(evaluator, points, edge, first.opposite, second.opposite)?
            }
            EdgeSchedule::Lexicographic => {
                EdgeKey::new(first.opposite, second.opposite) < edge
                    && edge_is_flippable(evaluator, points, edge, first.opposite, second.opposite)?
            }
        };
        if !should_flip {
            continue;
        }
        let changed = [first.triangle, second.triangle];
        replace_adjacent_edge_in_topology(
            evaluator,
            points,
            triangles,
            &mut topology,
            edge,
            adjacent,
        )?;
        for triangle in changed {
            enqueue_triangle_edges(
                triangles,
                &topology,
                constrained_edges,
                triangle,
                &mut pending,
            )?;
        }
    }
    Ok(())
}

/// Without retained adjacency, rescan sorted edge owners after every accepted flip. Stop
/// on a complete pass without changes and propagate topology or predicate failures.
fn restore_unconstrained_edges_by_scan(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut [Triangle],
    constrained_edges: &[EdgeKey],
    schedule: EdgeSchedule,
) -> Result<()> {
    loop {
        let mut replacement = None;
        for topology in TopologyEdges::new(triangles)?.iter() {
            let (edge, owners) = topology?;
            if constrained_edges.binary_search(&edge).is_ok() {
                continue;
            }
            let Some(owners) = owners else {
                continue;
            };
            let adjacent = adjacent_triangles(triangles, edge, owners)?;
            let [first, second] = adjacent;
            let should_flip = match schedule {
                EdgeSchedule::Delaunay => {
                    edge_is_illegal(evaluator, points, edge, first.opposite, second.opposite)?
                }
                EdgeSchedule::Lexicographic => {
                    EdgeKey::new(first.opposite, second.opposite) < edge
                        && edge_is_flippable(
                            evaluator,
                            points,
                            edge,
                            first.opposite,
                            second.opposite,
                        )?
                }
            };
            if should_flip {
                replacement = Some((edge, adjacent));
                break;
            }
        }
        let Some((edge, adjacent)) = replacement else {
            return Ok(());
        };
        let replacement = adjacent_edge_replacement(evaluator, points, edge, adjacent)?;
        for (owner, triangle) in adjacent.into_iter().zip(replacement) {
            triangles[owner.triangle] = triangle;
        }
    }
}

/// Reserve one heap slot before adding an edge. Keep the original
/// endpoint and owner ordering even for duplicate or stale entries.
fn queue_edge(
    pending: &mut BinaryHeap<Reverse<(EdgeKey, usize)>>,
    edge: EdgeKey,
    triangle: usize,
) -> Result<()> {
    pending
        .try_reserve(1)
        .map_err(|source| Error::ReservationFailed {
            operation: "queue triangulation edge",
            source,
        })?;
    pending.push(Reverse((edge, triangle)));
    Ok(())
}

/// Queue each unprotected shared edge of a changed face with its current owner. Stale and
/// duplicate entries are checked when popped.
fn enqueue_triangle_edges(
    triangles: &[Triangle],
    topology: &TriangleTopology,
    constrained_edges: &[EdgeKey],
    triangle: usize,
    pending: &mut BinaryHeap<Reverse<(EdgeKey, usize)>>,
) -> Result<()> {
    for (slot, edge) in triangle_edges(triangles[triangle]).into_iter().enumerate() {
        let neighbor = topology.neighbors[triangle][slot];
        if neighbor.is_some() && constrained_edges.binary_search(&edge).is_err() {
            queue_edge(pending, edge, triangle)?;
        }
    }
    Ok(())
}

/// Require a flippable pair and a nonzero incircle sign agreeing with the first triangle's
/// orientation. A cocircular fourth point leaves the edge legal.
fn edge_is_illegal(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    edge: EdgeKey,
    first_opposite: usize,
    second_opposite: usize,
) -> Result<bool> {
    if !edge_is_flippable(evaluator, points, edge, first_opposite, second_opposite)? {
        return Ok(false);
    }

    let orientation = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[first_opposite],
    )?;
    if orientation == Sign::Zero {
        return Ok(false);
    }

    let incircle = evaluator.incircle2(
        &points[edge.from],
        &points[edge.to],
        &points[first_opposite],
        &points[second_opposite],
    )?;

    Ok(matches!(
        (orientation, incircle),
        (Sign::Positive, Sign::Positive) | (Sign::Negative, Sign::Negative)
    ))
}

/// Replaces an edge after the caller has certified this exact adjacency and
/// the strict convex-quadrilateral predicate against the current triangles.
/// Keeping the proof beside the selected edge avoids rediscovering topology or
/// repeating the four exact side predicates immediately before the write.
fn replace_adjacent_edge_in_topology(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    topology: &mut TriangleTopology,
    edge: EdgeKey,
    mut adjacent: [AdjacentTriangle; 2],
) -> Result<()> {
    adjacent.sort_unstable_by_key(|owner| owner.triangle);
    let replacement = adjacent_edge_replacement(evaluator, points, edge, adjacent)?;
    let indices = [adjacent[0].triangle, adjacent[1].triangle];
    topology.replace_region(triangles, &indices, &replacement, None)
}

/// Join the opposite vertices and orient one new triangle toward each old endpoint.
/// Propagate an undecided turn or a degenerate replacement before writing either face.
fn adjacent_edge_replacement(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    edge: EdgeKey,
    adjacent: [AdjacentTriangle; 2],
) -> Result<[Triangle; 2]> {
    let [first, second] = adjacent;
    Ok([
        make_oriented(
            evaluator,
            points,
            [first.opposite, second.opposite, edge.from],
        )?,
        make_oriented(
            evaluator,
            points,
            [second.opposite, first.opposite, edge.to],
        )?,
    ])
}

/// Check for distinct opposite sites and strict separation across both diagonals. These
/// tests restrict flips to convex quadrilaterals in the current triangulation.
fn edge_is_flippable(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    edge: EdgeKey,
    first_opposite: usize,
    second_opposite: usize,
) -> Result<bool> {
    if first_opposite == second_opposite
        || edge.contains(first_opposite)
        || edge.contains(second_opposite)
    {
        return Ok(false);
    }

    let first_side = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[first_opposite],
    )?;
    let second_side = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[second_opposite],
    )?;
    let opposite_edge_side = predicates::orient2(
        evaluator,
        &points[first_opposite],
        &points[second_opposite],
        &points[edge.from],
    )?;
    let opposite_other_side = predicates::orient2(
        evaluator,
        &points[first_opposite],
        &points[second_opposite],
        &points[edge.to],
    )?;

    // These four strict sides certify a convex quadrilateral. Its replacement
    // diagonal stays inside the two adjacent triangles; the triangulation
    // invariant therefore proves it cannot cross an existing edge or contain
    // any other represented vertex.
    Ok(signs_strictly_differ(first_side, second_side)
        && signs_strictly_differ(opposite_edge_side, opposite_other_side))
}

/// One owner of a shared edge together with the vertex available for its alternative
/// diagonal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct AdjacentTriangle {
    /// Slot of the current face in the triangle table.
    triangle: usize,
    /// Site of the face outside the shared endpoint pair.
    opposite: usize,
}

/// Incidence record ordered by undirected endpoints and then by face slot for
/// deterministic grouping.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct EdgeUse {
    /// Canonical endpoint pair shared by all uses of this side.
    edge: EdgeKey,
    /// Global slot of the face using the edge, including a planned slot during
    /// replacement.
    triangle: usize,
}

/// Checked triangle adjacency retained from nontrivial point insertion through
/// a batch of constraint mutations.
///
/// Point insertion appends local slots; cavity replacement and edge flips
/// preserve the triangle count. Keeping one reciprocal neighbor row per slot
/// avoids rebuilding and sorting the complete edge-use stream while retaining
/// the same manifold checks at construction and every local patch boundary.
pub(crate) struct TriangleTopology {
    /// One row per face in cyclic edge order. A missing neighbor denotes a boundary side.
    neighbors: Vec<[Option<usize>; 3]>,
    /// One incident face for each represented site, used to enter its fan without scanning
    /// all faces.
    vertex_triangles: Vec<Option<usize>>,
    /// Buffers retained across local edits, including after validation rejects a proposed
    /// patch.
    patch: TopologyPatchScratch,
}

/// Reusable storage for checking a replacement and staging its reciprocal links before
/// mutating live incidence.
#[derive(Default)]
struct TopologyPatchScratch {
    /// Required boundary keys and outside neighbors, adjusted for a permitted hull split
    /// and sorted for lookup.
    old_boundary: Vec<(EdgeKey, Option<usize>)>,
    /// Proposed uses in global slot space, sorted to distinguish boundary and interior
    /// incidence.
    edge_uses: Vec<EdgeUse>,
    /// Proposed neighbor rows indexed by local replacement position, with global
    /// destinations.
    new_neighbors: Vec<[Option<usize>; 3]>,
    /// Deferred changes to outside faces as triples of face slot, side slot and new inside
    /// neighbor.
    outside_updates: Vec<(usize, usize, usize)>,
}

impl TriangleTopology {
    /// Check each triangle for distinct in-range sites, remember the last owner of each
    /// represented site and build reciprocal adjacency. Edge incidence can fail even for
    /// valid site indices. Geometric coverage is checked separately.
    pub(crate) fn new(triangles: &[Triangle], point_count: usize) -> Result<Self> {
        let mut vertex_triangles = polygon_buffer(point_count, "index incident triangles")?;
        vertex_triangles.resize(point_count, None);
        for (triangle_index, triangle) in triangles.iter().copied().enumerate() {
            if triangle[0] == triangle[1]
                || triangle[1] == triangle[2]
                || triangle[2] == triangle[0]
            {
                return Err(Error::InvalidInput {
                    reason: "triangle edge has no opposite vertex",
                });
            }
            for vertex in triangle {
                let representative =
                    vertex_triangles
                        .get_mut(vertex)
                        .ok_or(Error::InvalidInput {
                            reason: "triangle vertex index is out of bounds",
                        })?;
                *representative = Some(triangle_index);
            }
        }
        Ok(Self {
            neighbors: crate::cdt::triangle_neighbors(triangles)?,
            vertex_triangles,
            patch: TopologyPatchScratch::default(),
        })
    }

    /// Borrow all neighbor rows in the same order as the current triangle table.
    pub(crate) fn neighbors(&self) -> &[[Option<usize>; 3]] {
        &self.neighbors
    }

    /// Return a starting face for the incident fan, or `None` for an unused or
    /// out-of-range site.
    fn vertex_triangle(&self, vertex: usize) -> Option<usize> {
        self.vertex_triangles.get(vertex).copied().flatten()
    }

    /// Look up the neighbor across a pair of site indices in either order. A valid
    /// boundary side yields `None`. Invalid incidence propagates an error.
    pub(crate) fn neighbor_across_vertices(
        &self,
        triangles: &[Triangle],
        triangle: usize,
        first: usize,
        second: usize,
    ) -> Result<Option<usize>> {
        self.neighbor_across(triangles, triangle, EdgeKey::new(first, second))
    }

    /// Use the side slot in the matching triangle table and check the reverse link of any
    /// neighbor. Report missing faces, missing edges or inconsistent reciprocity.
    fn neighbor_across(
        &self,
        triangles: &[Triangle],
        triangle: usize,
        edge: EdgeKey,
    ) -> Result<Option<usize>> {
        let indices = *triangles.get(triangle).ok_or(Error::InvalidInput {
            reason: "triangle topology references an absent triangle",
        })?;
        let slot = triangle_edge_slot(indices, edge)?;
        let Some(neighbor) = self.neighbors[triangle][slot] else {
            return Ok(None);
        };
        let neighbor_indices = *triangles.get(neighbor).ok_or(Error::InvalidInput {
            reason: "triangle adjacency references an absent triangle",
        })?;
        let neighbor_slot = triangle_edge_slot(neighbor_indices, edge)?;
        if self.neighbors[neighbor][neighbor_slot] != Some(triangle) {
            return Err(Error::InvalidInput {
                reason: "triangle adjacency is not reciprocal",
            });
        }
        Ok(Some(neighbor))
    }

    /// Patch at most two old faces with up to four new ones for a point insertion. The
    /// optional triple names the split edge and new site. Include both owners when
    /// splitting an interior edge.
    pub(crate) fn replace_point_region(
        &mut self,
        triangles: &mut Vec<Triangle>,
        indices: &[usize],
        replacement: &[Triangle],
        boundary_split: Option<(usize, usize, usize)>,
    ) -> Result<()> {
        if indices.len() > 2 || replacement.len() > 4 {
            return Err(Error::InvalidInput {
                reason: "point insertion exceeds its local topology bound",
            });
        }
        self.replace_region(
            triangles,
            indices,
            replacement,
            boundary_split.map(|(first, second, point)| (EdgeKey::new(first, second), point)),
        )
    }

    /// Atomically replace triangle slots after proving that the new local
    /// triangulation has exactly the old region boundary. Point insertion may
    /// append slots and may refine one hull edge through its inserted vertex;
    /// constraint recovery and flips preserve both boundary and slot count.
    /// Failed reservations leave faces, neighbor links and vertex owners
    /// unchanged. Capacity and reusable scratch may have changed.
    fn replace_region(
        &mut self,
        triangles: &mut Vec<Triangle>,
        indices: &[usize],
        replacement: &[Triangle],
        boundary_split: Option<(EdgeKey, usize)>,
    ) -> Result<()> {
        let mut patch = std::mem::take(&mut self.patch);
        let result = self.replace_region_with_scratch(
            triangles,
            indices,
            replacement,
            boundary_split,
            &mut patch,
        );
        self.patch = patch;
        result
    }

    /// Check sorted old slots, replacement vertices, adjusted boundary equality and
    /// reciprocal links, then update reused slots, append extra faces and redirect outside
    /// links. The caller supplies oriented geometry and preserves all represented sites. A
    /// returned error leaves live incidence intact.
    fn replace_region_with_scratch(
        &mut self,
        triangles: &mut Vec<Triangle>,
        indices: &[usize],
        replacement: &[Triangle],
        boundary_split: Option<(EdgeKey, usize)>,
        patch: &mut TopologyPatchScratch,
    ) -> Result<()> {
        let TopologyPatchScratch {
            old_boundary,
            edge_uses,
            new_neighbors,
            outside_updates,
        } = patch;
        if indices.is_empty() || replacement.len() < indices.len() {
            return Err(Error::InvalidInput {
                reason: "topology replacement has mismatched triangle slots",
            });
        }
        for pair in indices.windows(2) {
            if pair[0] >= pair[1] {
                return Err(Error::InvalidInput {
                    reason: "topology replacement triangle slots are not unique and sorted",
                });
            }
        }
        for &triangle_index in indices {
            if triangle_index >= triangles.len() {
                return Err(Error::InvalidInput {
                    reason: "topology replacement references an absent triangle",
                });
            }
        }
        for triangle in replacement {
            if triangle[0] == triangle[1]
                || triangle[1] == triangle[2]
                || triangle[2] == triangle[0]
                || triangle
                    .iter()
                    .any(|&vertex| vertex >= self.vertex_triangles.len())
            {
                return Err(Error::InvalidInput {
                    reason: "topology replacement contains an invalid triangle",
                });
            }
        }

        let appended = replacement.len() - indices.len();
        triangles
            .len()
            .checked_add(appended)
            .ok_or(Error::InvalidInput {
                reason: "topology replacement triangle count overflow",
            })?;
        let original_len = triangles.len();

        old_boundary.clear();
        for &triangle_index in indices {
            for edge in triangle_edges(triangles[triangle_index]) {
                let neighbor = self.neighbor_across(triangles, triangle_index, edge)?;
                if neighbor.is_none_or(|neighbor| indices.binary_search(&neighbor).is_err()) {
                    try_push(old_boundary, (edge, neighbor), "stage patch boundary")?;
                }
            }
        }
        if let Some((split, point)) = boundary_split {
            if split.contains(point) {
                return Err(Error::InvalidInput {
                    reason: "topology replacement does not split an edge interior",
                });
            }
            let old_uses = indices
                .iter()
                .filter(|&&index| triangle_contains_edge(triangles[index], split))
                .count();
            match old_uses {
                1 => {
                    let position = old_boundary
                        .iter()
                        .position(|&(edge, _)| edge == split)
                        .ok_or(Error::InvalidInput {
                            reason: "split edge is absent from the topology boundary",
                        })?;
                    if old_boundary[position].1.is_some() {
                        return Err(Error::InvalidInput {
                            reason: "split edge omitted an adjacent triangle",
                        });
                    }
                    reserve_more(old_boundary, 1, "stage patch boundary")?;
                    old_boundary.swap_remove(position);
                    old_boundary.extend([
                        (EdgeKey::new(split.from, point), None),
                        (EdgeKey::new(point, split.to), None),
                    ]);
                }
                2 => {
                    if old_boundary.iter().any(|&(edge, _)| edge == split) {
                        return Err(Error::InvalidInput {
                            reason: "interior split edge remained on the topology boundary",
                        });
                    }
                }
                _ => {
                    return Err(Error::InvalidInput {
                        reason: "split edge has invalid topology incidence",
                    });
                }
            }
        }
        old_boundary.sort_unstable_by_key(|&(edge, _)| edge);
        if old_boundary.windows(2).any(|pair| pair[0].0 == pair[1].0) {
            return Err(Error::InvalidInput {
                reason: "topology replacement boundary contains a duplicate edge",
            });
        }

        edge_uses.clear();
        reserve_more(edge_uses, replacement.len() * 3, "stage patch edge uses")?;
        for (local, triangle) in replacement.iter().enumerate() {
            for edge in triangle_edges(*triangle) {
                edge_uses.push(EdgeUse {
                    edge,
                    triangle: replacement_triangle_index(indices, original_len, local),
                });
            }
        }
        edge_uses.sort_unstable();
        reset_buffer(
            new_neighbors,
            replacement.len(),
            [None; 3],
            "stage patch neighbors",
        )?;
        outside_updates.clear();
        let mut boundary_count = 0usize;
        let mut start = 0;
        while start < edge_uses.len() {
            let edge = edge_uses[start].edge;
            let mut end = start + 1;
            while end < edge_uses.len() && edge_uses[end].edge == edge {
                end += 1;
            }
            match end - start {
                1 => {
                    boundary_count += 1;
                    let boundary_position = old_boundary
                        .binary_search_by_key(&edge, |&(candidate, _)| candidate)
                        .map_err(|_| Error::InvalidInput {
                            reason: "topology replacement changes the region boundary",
                        })?;
                    let triangle = edge_uses[start].triangle;
                    let local = replacement_local_index(
                        indices,
                        original_len,
                        replacement.len(),
                        triangle,
                    )?;
                    let slot = triangle_edge_slot(replacement[local], edge)?;
                    let outside = old_boundary[boundary_position].1;
                    new_neighbors[local][slot] = outside;
                    if let Some(outside) = outside {
                        let outside_slot = triangle_edge_slot(triangles[outside], edge)?;
                        let Some(old_inside) = self.neighbors[outside][outside_slot] else {
                            return Err(Error::InvalidInput {
                                reason: "topology replacement boundary is not reciprocal",
                            });
                        };
                        if indices.binary_search(&old_inside).is_err() {
                            return Err(Error::InvalidInput {
                                reason: "topology replacement boundary is not reciprocal",
                            });
                        }
                        try_push(
                            outside_updates,
                            (outside, outside_slot, triangle),
                            "stage reciprocal links",
                        )?;
                    }
                }
                2 => {
                    let first = edge_uses[start].triangle;
                    let second = edge_uses[start + 1].triangle;
                    let first_local =
                        replacement_local_index(indices, original_len, replacement.len(), first)?;
                    let second_local =
                        replacement_local_index(indices, original_len, replacement.len(), second)?;
                    let first_slot = triangle_edge_slot(replacement[first_local], edge)?;
                    let second_slot = triangle_edge_slot(replacement[second_local], edge)?;
                    new_neighbors[first_local][first_slot] = Some(second);
                    new_neighbors[second_local][second_slot] = Some(first);
                }
                _ => {
                    return Err(Error::InvalidInput {
                        reason: "topology replacement contains a non-manifold edge",
                    });
                }
            }
            start = end;
        }
        if boundary_count != old_boundary.len() {
            return Err(Error::InvalidInput {
                reason: "topology replacement omits an existing boundary edge",
            });
        }

        // Both tables must admit all new slots before any live assignment.
        reserve_more(triangles, appended, "append patch faces")?;
        reserve_more(&mut self.neighbors, appended, "append patch neighbors")?;
        for (local, (triangle, neighbors)) in replacement
            .iter()
            .zip(new_neighbors.iter().copied())
            .enumerate()
        {
            let triangle_index = replacement_triangle_index(indices, original_len, local);
            if local < indices.len() {
                triangles[triangle_index] = *triangle;
                self.neighbors[triangle_index] = neighbors;
            } else {
                debug_assert_eq!(triangle_index, triangles.len());
                triangles.push(*triangle);
                self.neighbors.push(neighbors);
            }
            for &vertex in triangle {
                self.vertex_triangles[vertex] = Some(triangle_index);
            }
        }
        for (outside, slot, triangle) in outside_updates.iter().copied() {
            self.neighbors[outside][slot] = Some(triangle);
        }
        Ok(())
    }
}

/// Map a patch position to a reused slot or to the consecutive append range after the
/// original face table.
fn replacement_triangle_index(indices: &[usize], original_len: usize, local: usize) -> usize {
    if local < indices.len() {
        indices[local]
    } else {
        original_len + local - indices.len()
    }
}

/// Invert the slot map for a proposed edge owner. Reject references outside the selected
/// original slots or the planned append range.
fn replacement_local_index(
    indices: &[usize],
    original_len: usize,
    replacement_len: usize,
    triangle: usize,
) -> Result<usize> {
    if triangle < original_len {
        return indices
            .binary_search(&triangle)
            .map_err(|_| Error::InvalidInput {
                reason: "topology replacement edge has no triangle slot",
            });
    }
    let local = indices.len() + triangle - original_len;
    if local < replacement_len {
        Ok(local)
    } else {
        Err(Error::InvalidInput {
            reason: "topology replacement edge has no appended slot",
        })
    }
}

/// Sorted snapshot of the three undirected edge uses per face for scans without a live
/// neighbor table.
struct TopologyEdges {
    /// Consecutive groups share an endpoint pair. Owner counts are checked during
    /// iteration.
    uses: Vec<EdgeUse>,
}

impl TopologyEdges {
    /// Builds one deterministic edge-use stream for the current triangulation.
    /// Sorted owners make every adjacency lookup local and detect malformed or
    /// nonmanifold incidence without a per-edge scan of all triangles.
    /// A refused incidence table returns the original reservation failure.
    fn new(triangles: &[Triangle]) -> Result<Self> {
        let capacity = triangles.len().checked_mul(3).ok_or(Error::InvalidInput {
            reason: "triangle topology capacity overflow",
        })?;
        let mut uses = polygon_buffer(capacity, "scan triangle neighbors")?;
        for (triangle, indices) in triangles.iter().copied().enumerate() {
            if indices[0] == indices[1] || indices[1] == indices[2] || indices[2] == indices[0] {
                return Err(Error::InvalidInput {
                    reason: "triangle edge has no opposite vertex",
                });
            }
            uses.extend([
                EdgeUse {
                    edge: EdgeKey::new(indices[0], indices[1]),
                    triangle,
                },
                EdgeUse {
                    edge: EdgeKey::new(indices[1], indices[2]),
                    triangle,
                },
                EdgeUse {
                    edge: EdgeKey::new(indices[2], indices[0]),
                    triangle,
                },
            ]);
        }
        uses.sort_unstable();
        Ok(Self { uses })
    }

    /// Start a fresh grouped scan of the snapshot from its least endpoint pair.
    fn iter(&self) -> TopologyEdgeIter<'_> {
        TopologyEdgeIter {
            uses: &self.uses,
            next: 0,
        }
    }
}

/// Cursor that consumes all owners of one undirected key at a time.
struct TopologyEdgeIter<'a> {
    /// Borrowed edge uses sorted by key and triangle index.
    uses: &'a [EdgeUse],
    /// First unconsumed record, or the slice length after the last group.
    next: usize,
}

impl Iterator for TopologyEdgeIter<'_> {
    /// An edge and its two interior owners, `None` for a boundary edge, or an incidence
    /// error.
    type Item = Result<(EdgeKey, Option<[usize; 2]>)>;

    /// Advance past one complete key group. Reject repeated ownership by a face or more
    /// than two incident faces.
    fn next(&mut self) -> Option<Self::Item> {
        let first = *self.uses.get(self.next)?;
        let mut end = self.next + 1;
        while self
            .uses
            .get(end)
            .is_some_and(|use_| use_.edge == first.edge)
        {
            end += 1;
        }
        let count = end - self.next;
        self.next = end;
        Some(match count {
            1 => Ok((first.edge, None)),
            2 => {
                let second = self.uses[end - 1];
                if first.triangle == second.triangle {
                    Err(Error::InvalidInput {
                        reason: "triangle contains the same edge more than once",
                    })
                } else {
                    Ok((first.edge, Some([first.triangle, second.triangle])))
                }
            }
            _ => Err(Error::InvalidInput {
                reason: "triangulation edge has more than two adjacent triangles",
            }),
        })
    }
}

/// Look up the opposite site of each supplied owner in caller order, assuming both own the
/// edge. Reject missing slots or an owner without a third site.
fn adjacent_triangles(
    triangles: &[Triangle],
    edge: EdgeKey,
    owners: [usize; 2],
) -> Result<[AdjacentTriangle; 2]> {
    let adjacent = |triangle: usize| -> Result<AdjacentTriangle> {
        let triangle_vertices = triangles.get(triangle).ok_or(Error::InvalidInput {
            reason: "triangle topology references an absent triangle",
        })?;
        let opposite = triangle_vertices
            .iter()
            .copied()
            .find(|&vertex| !edge.contains(vertex))
            .ok_or(Error::InvalidInput {
                reason: "triangle edge has no opposite vertex",
            })?;
        Ok(AdjacentTriangle { triangle, opposite })
    };
    Ok([adjacent(owners[0])?, adjacent(owners[1])?])
}

/// Evaluate the turn under the operation policy and produce a counterclockwise face.
/// Propagate an undecided turn or reject zero area.
fn make_oriented(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangle: Triangle,
) -> Result<Triangle> {
    let sign = predicates::orient2(
        evaluator,
        &points[triangle[0]],
        &points[triangle[1]],
        &points[triangle[2]],
    )?;
    oriented_triangle(sign, triangle)
}

/// Use a known turn to keep the first index fixed and swap the others only for a negative
/// orientation. Reject a zero turn.
fn oriented_triangle(sign: Sign, mut triangle: Triangle) -> Result<Triangle> {
    match sign {
        Sign::Positive => Ok(triangle),
        Sign::Negative => {
            triangle.swap(1, 2);
            Ok(triangle)
        }
        Sign::Zero => Err(Error::InvalidInput {
            reason: "degenerate triangle",
        }),
    }
}

/// Scan for any face containing both distinct endpoints without constructing an adjacency
/// table.
fn triangulation_has_edge(triangles: &[Triangle], edge: EdgeKey) -> bool {
    triangles
        .iter()
        .any(|triangle| triangle_contains_edge(*triangle, edge))
}

/// Test whether both indices of a noncollapsed edge occur among the three sites.
fn triangle_contains_edge(triangle: Triangle, edge: EdgeKey) -> bool {
    triangle.contains(&edge.from) && triangle.contains(&edge.to)
}

/// Enumerate undirected keys in the cyclic side order used by each neighbor row.
fn triangle_edges(triangle: Triangle) -> [EdgeKey; 3] {
    [
        EdgeKey::new(triangle[0], triangle[1]),
        EdgeKey::new(triangle[1], triangle[2]),
        EdgeKey::new(triangle[2], triangle[0]),
    ]
}

/// Find the cyclic neighbor slot for an edge and reject a reference to an absent side.
fn triangle_edge_slot(triangle: Triangle, edge: EdgeKey) -> Result<usize> {
    triangle_edges(triangle)
        .iter()
        .position(|&candidate| candidate == edge)
        .ok_or(Error::InvalidInput {
            reason: "triangle topology references an absent edge",
        })
}

/// Insert a new key at its ordered position in a sorted protection list, leaving an
/// existing key untouched.
fn push_unique_edge(edges: &mut Vec<EdgeKey>, edge: EdgeKey) -> Result<()> {
    if let Err(position) = edges.binary_search(&edge) {
        reserve_more(edges, 1, "protect triangulation edge")?;
        edges.insert(position, edge);
    }
    Ok(())
}

/// Index-based undirected edge identity used for lookup, deterministic ordering and
/// protection.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct EdgeKey {
    /// Lesser endpoint index, independent of authored direction.
    from: usize,
    /// Greater endpoint index for a noncollapsed side.
    to: usize,
}

impl EdgeKey {
    /// Order two indices without checking their range or distinctness. Input validation
    /// handles collapsed edges.
    fn new(first: usize, second: usize) -> Self {
        if first <= second {
            Self {
                from: first,
                to: second,
            }
        } else {
            Self {
                from: second,
                to: first,
            }
        }
    }

    /// Test incidence by site index regardless of the original direction.
    fn contains(self, index: usize) -> bool {
        self.from == index || self.to == index
    }
}

/// Require opposite nonzero signs for strict separation. A zero on either side rules out a
/// proper crossing.
pub(crate) fn signs_strictly_differ(first: Sign, second: Sign) -> bool {
    matches!(
        (first, second),
        (Sign::Negative, Sign::Positive) | (Sign::Positive, Sign::Negative)
    )
}

/// Exercise crossing construction, corridor recovery, adjacency mutation and canonical
/// edge selection on explicit triangulations.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::TriangulationContext;
    use crate::types::Real;

    /// Lift integral fixture coordinates directly into exact planar sites.
    fn p(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Recovery must skip the unresolved turn on a disjoint extension,
    /// yet detect a crossing when a symbolic endpoint spans the target.
    #[test]
    fn mixed_corridor_excludes_only_disjoint_edges() {
        let x = Real::from(3) + crate::test_uncertainty::terminal_zero(Real::zero());
        let points = [
            p(3, 0),
            p(3, 4),
            Point2::new(x, (-1).into()),
            p(4, -2),
            Point2::new(Real::from(2).sqrt().unwrap(), Real::from(2)),
            p(4, 2),
        ];
        let projected = crate::cdt::rounded_sites(&points).unwrap();
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let evaluator = PredicateEvaluator::new(&TriangulationContext::new(policy));
            let sides = |a, b| {
                edge_proper_crossing_sides(
                    &evaluator,
                    &points,
                    EdgeKey::new(a, b),
                    Constraint::new(0, 1),
                    projected.as_deref(),
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let _recording = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::recording_scope()
            };
            assert_eq!(sides(2, 3), Ok(None));
            #[cfg(feature = "dispatch-trace")]
            assert_eq!(
                hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                0
            );
            assert_eq!(sides(4, 5), Ok(Some([Sign::Positive, Sign::Negative])));
            #[cfg(feature = "dispatch-trace")]
            assert_eq!(
                hyperreal::dispatch_trace::take_trace().operation_count("hyperlimit", "orient2d"),
                4
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// Require the same three certified faces from two valid starts beside collinear
    /// sites, with and without retained adjacency under both policies.
    #[test]
    fn canonical_cell_triangulation_escapes_collinear_local_minima() {
        let points = [p(120, 60), p(120, 30), p(90, 30), p(120, 40), p(102, 48)];
        let constraints = [[0, 3], [0, 4], [1, 2], [1, 3], [2, 4]];
        let protected = constraints.map(|[from, to]| EdgeKey::new(from, to));
        let public_constraints = constraints.map(|[from, to]| Constraint::new(from, to));
        let expected = vec![[0, 2, 3], [0, 2, 4], [1, 2, 3]];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            for retained_topology in [false, true] {
                for initial in [
                    vec![[0, 4, 2], [0, 2, 3], [2, 1, 3]],
                    vec![[2, 1, 4], [1, 3, 4], [0, 4, 3]],
                ] {
                    crate::cdt_validate::validate_constrained_convex_hull_topology(
                        &evaluator,
                        &points,
                        &public_constraints,
                        &initial,
                    )
                    .unwrap();
                    let mut triangles = initial;
                    let topology = retained_topology
                        .then(|| TriangleTopology::new(&triangles, points.len()).unwrap());
                    canonicalize_unconstrained_edges(
                        &evaluator,
                        &points,
                        &mut triangles,
                        &protected,
                        topology,
                    )
                    .unwrap();
                    crate::cdt_validate::validate_constrained_convex_hull_topology(
                        &evaluator,
                        &points,
                        &public_constraints,
                        &triangles,
                    )
                    .unwrap();
                    for triangle in &mut triangles {
                        triangle.sort_unstable();
                    }
                    triangles.sort_unstable();
                    assert_eq!(triangles, expected);
                    assert_eq!(
                        evaluator.finish(()).certainty,
                        crate::TriangulationCertainty::Certified
                    );
                }
            }
        }
    }

    /// Construct an exact positive extent with cancelling symbolic terms and a 2^-3000 residual.
    fn exact_normal_positive() -> Real {
        let root_two = Real::from(2).sqrt().unwrap();
        let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
        let half = (Real::from(1) / Real::from(2)).unwrap();
        let shared_offset = root_two.clone() * Real::from(3) + half;
        let contact = (((root_two.clone() * Real::from(4) - shared_offset.clone()) * Real::pi())
            * root_two_over_pi.clone()
            / Real::from(4))
        .unwrap();
        let domain = (((root_two * Real::from(2) - shared_offset) * Real::pi()) * root_two_over_pi
            / Real::from(4))
        .unwrap()
            + Real::from(1);
        contact - domain + Real::from(2).powi_i64(-3000).unwrap()
    }

    /// A strict unresolved determinant is a predicate failure, even when a
    /// caller requests only the point construction from the planarization path.
    #[test]
    fn unresolved_steiner_determinant_is_reported_as_undecided() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let points = [p(0, 0), Point2::new(zero, Real::zero()), p(0, -1), p(0, 1)];
        for (policy, predicate, receipt) in [
            (
                hyperlimit::PredicatePolicy::STRICT,
                "constraint line intersection",
                crate::TriangulationCertainty::Certified,
            ),
            (
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
                "proper crossing with an approximately zero line determinant",
                crate::TriangulationCertainty::Approximate512Consumed,
            ),
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            assert_eq!(
                segment_intersection_point(
                    &evaluator,
                    &points,
                    Constraint::new(0, 1),
                    Constraint::new(2, 3)
                ),
                Err(Error::PredicateUndecided {
                    predicate,
                    refinement: (policy == hyperlimit::PredicatePolicy::STRICT).then_some(
                        hyperlimit::PredicateRefinement {
                            needed: hyperlimit::RefinementNeed::RealRefinement,
                            stage: hyperlimit::Escalation::Undecided,
                        },
                    ),
                })
            );
            assert_eq!(evaluator.finish(()).certainty, receipt);
        }
    }

    /// The public CDT retains a radical Steiner site usable by both audits. Each
    /// source segment contributes two protected edges incident at its exact midpoint.
    #[test]
    fn radical_steiner_point_survives_public_validation() {
        let x = Real::from(2).sqrt().unwrap();
        let points = [
            p(0, 0),
            Point2::new(&x + &x, Real::zero()),
            Point2::new(x.clone(), Real::from(-1)),
            Point2::new(x.clone(), Real::one()),
        ];
        let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let result = crate::cdt::constrained_delaunay(&context, &points, &constraints).unwrap();
            assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
            let mesh = result.value;
            assert_eq!(mesh.points().len(), 5);
            let site = &mesh.points()[4];
            assert_eq!(
                hyperlimit::compare_reals(&site.x, &x, hyperlimit::PredicatePolicy::STRICT).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(site.y, Real::zero());
            assert_eq!(mesh.constraints(), constraints);
            let mut edges: Vec<_> = mesh
                .constraint_edges()
                .iter()
                .map(|edge| EdgeKey::new(edge.from, edge.to))
                .collect();
            edges.sort_unstable();
            assert_eq!(edges, [0, 1, 2, 3].map(|index| EdgeKey::new(index, 4)));
            for audit in [
                mesh.validate(&context),
                mesh.validate_unconstrained_edges_are_delaunay(&context),
            ] {
                assert_eq!(
                    audit.unwrap().certainty,
                    crate::TriangulationCertainty::Certified
                );
            }
        }
    }

    #[test]
    /// Split both constraints at the strictly proved midpoint of a symbolic horizontal span.
    fn crossing_planarization_reuses_the_evaluator_nonzero_policy() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let extent = exact_normal_positive();
        let half = (Real::from(1) / Real::from(2)).unwrap();
        let crossing_x = extent.clone() * &half;
        let points = vec![
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(extent, Real::zero()),
            Point2::new(crossing_x.clone(), Real::from(-1)),
            Point2::new(crossing_x.clone(), Real::from(1)),
        ];
        let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];

        let planar = planarize_constraints(&evaluator, points, &constraints)
            .expect("strict policy should construct the certified crossing");
        assert_eq!(planar.points.len(), 5);
        assert_eq!(
            evaluator.cmp(&planar.points[4].x, &crossing_x),
            Ok(Ordering::Equal)
        );
        assert_eq!(planar.points[4].y, Real::zero());
        assert_eq!(planar.constraints.len(), 4);
    }

    /// Check sorted owners and opposite sites of a shared edge. Distinguish repeated
    /// vertices at construction from a third owner detected on iteration.
    #[test]
    fn sorted_topology_edges_retain_owners_and_reject_malformed_incidence() {
        let triangles = [[0, 1, 2], [1, 0, 3]];
        let edges = TopologyEdges::new(&triangles)
            .unwrap()
            .iter()
            .collect::<Result<Vec<_>>>()
            .unwrap();
        let (_, owners) = edges
            .iter()
            .find(|(edge, _)| *edge == EdgeKey::new(0, 1))
            .copied()
            .unwrap();
        assert_eq!(owners, Some([0, 1]));
        assert_eq!(
            adjacent_triangles(&triangles, EdgeKey::new(0, 1), owners.unwrap()).unwrap(),
            [
                AdjacentTriangle {
                    triangle: 0,
                    opposite: 2,
                },
                AdjacentTriangle {
                    triangle: 1,
                    opposite: 3,
                },
            ]
        );

        assert!(matches!(
            TopologyEdges::new(&[[0, 0, 1]]),
            Err(Error::InvalidInput {
                reason: "triangle edge has no opposite vertex"
            })
        ));
        let nonmanifold = TopologyEdges::new(&[[0, 1, 2], [1, 0, 3], [0, 1, 4]])
            .unwrap()
            .iter()
            .collect::<Result<Vec<_>>>();
        assert_eq!(
            nonmanifold,
            Err(Error::InvalidInput {
                reason: "triangulation edge has more than two adjacent triangles",
            })
        );
    }

    /// Exchange the diagonal of a square and check both neighbor directions and removal of
    /// the old diagonal.
    #[test]
    fn retained_topology_updates_reciprocal_neighbors_after_a_flip() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let mut triangles = vec![[0, 1, 2], [0, 2, 3]];
        let mut topology = TriangleTopology::new(&triangles, points.len()).unwrap();
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let edge = EdgeKey::new(0, 2);
        let adjacent = adjacent_triangles(&triangles, edge, [0, 1]).unwrap();

        replace_adjacent_edge_in_topology(
            &evaluator,
            &points,
            &mut triangles,
            &mut topology,
            edge,
            adjacent,
        )
        .unwrap();

        let replacement = EdgeKey::new(1, 3);
        assert!(!triangulation_has_edge(&triangles, edge));
        assert!(triangulation_has_edge(&triangles, replacement));
        assert_eq!(
            topology.neighbor_across(&triangles, 0, replacement),
            Ok(Some(1))
        );
        assert_eq!(
            topology.neighbor_across(&triangles, 1, replacement),
            Ok(Some(0))
        );
    }

    /// Split face zero while its third edge borders an unchanged outside
    /// face. Deny each staging and commit reservation in turn. Reuse the
    /// very same scratch, representatives and triangles on retry.
    #[test]
    fn patch_refusal_keeps_live_incidence_and_allows_retry() {
        use crate::test_allocation::refuse;
        let original = [[0, 1, 2], [0, 2, 3]];
        let replacement = [[0, 1, 4], [1, 2, 4], [2, 0, 4]];
        for (skip, expected) in [
            "stage patch boundary",
            "stage patch edge uses",
            "stage patch neighbors",
            "stage reciprocal links",
            "append patch faces",
            "append patch neighbors",
        ]
        .into_iter()
        .enumerate()
        {
            let mut triangles = original.to_vec();
            let mut topology = TriangleTopology::new(&triangles, 5).unwrap();
            let before = topology.neighbors.clone();
            let representatives = topology.vertex_triangles.clone();
            let error = refuse(None, skip, || {
                topology.replace_point_region(&mut triangles, &[0], &replacement, None)
            })
            .unwrap_err();
            assert!(
                matches!(&error,Error::ReservationFailed{operation,..} if *operation==expected),
                "{error:?}"
            );
            assert!(
                std::error::Error::source(&error)
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            assert_eq!(triangles, original);
            assert_eq!(topology.neighbors, before);
            assert_eq!(topology.vertex_triangles, representatives);
            topology
                .replace_point_region(&mut triangles, &[0], &replacement, None)
                .unwrap();
            assert_eq!(triangles, [[0, 1, 4], [0, 2, 3], [1, 2, 4], [2, 0, 4]]);
            assert_eq!(
                topology.neighbors,
                crate::cdt::triangle_neighbors(&triangles).unwrap()
            );
            for site in 0..5 {
                assert!(triangles[topology.vertex_triangle(site).unwrap()].contains(&site));
            }
        }
    }

    /// Reject a new boundary endpoint without changing faces, neighbor rows or incident
    /// site representatives.
    #[test]
    fn retained_topology_rejects_a_changed_boundary_atomically() {
        let original = vec![[0, 1, 2]];
        let mut triangles = original.clone();
        let mut topology = TriangleTopology::new(&triangles, 4).unwrap();
        let neighbors = topology.neighbors.clone();
        let vertex_triangles = topology.vertex_triangles.clone();

        assert_eq!(
            topology.replace_region(&mut triangles, &[0], &[[0, 1, 3]], None),
            Err(Error::InvalidInput {
                reason: "topology replacement changes the region boundary",
            })
        );
        assert_eq!(triangles, original);
        assert_eq!(topology.neighbors, neighbors);
        assert_eq!(topology.vertex_triangles, vertex_triangles);
    }

    /// Exercise slot, vertex, split and patch size checks before local replacement can
    /// write malformed faces.
    #[test]
    fn retained_topology_rejects_malformed_local_replacements_before_mutation() {
        /// Build fresh adjacency, require the patch to fail and compare the unchanged face
        /// table before returning the diagnostic.
        fn replacement_error(
            original: &[Triangle],
            point_count: usize,
            indices: &[usize],
            replacement: &[Triangle],
            split: Option<(EdgeKey, usize)>,
        ) -> Error {
            let mut triangles = original.to_vec();
            let mut topology = TriangleTopology::new(&triangles, point_count).unwrap();
            let error = topology
                .replace_region(&mut triangles, indices, replacement, split)
                .unwrap_err();
            assert_eq!(triangles, original);
            error
        }

        let one = [[0, 1, 2]];
        assert_eq!(
            replacement_error(&one, 5, &[], &[[0, 1, 2]], None),
            Error::InvalidInput {
                reason: "topology replacement has mismatched triangle slots"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[0], &[], None),
            Error::InvalidInput {
                reason: "topology replacement has mismatched triangle slots"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[0, 0], &[[0, 1, 2], [0, 1, 2]], None),
            Error::InvalidInput {
                reason: "topology replacement triangle slots are not unique and sorted"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[1], &[[0, 1, 2]], None),
            Error::InvalidInput {
                reason: "topology replacement references an absent triangle"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[0], &[[0, 0, 2]], None),
            Error::InvalidInput {
                reason: "topology replacement contains an invalid triangle"
            }
        );
        assert_eq!(
            replacement_error(&one, 3, &[0], &[[0, 1, 3]], None),
            Error::InvalidInput {
                reason: "topology replacement contains an invalid triangle"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[0], &[[0, 1, 2]], Some((EdgeKey::new(0, 1), 0)),),
            Error::InvalidInput {
                reason: "topology replacement does not split an edge interior"
            }
        );
        assert_eq!(
            replacement_error(&one, 5, &[0], &[[0, 1, 2]], Some((EdgeKey::new(3, 4), 2)),),
            Error::InvalidInput {
                reason: "split edge has invalid topology incidence"
            }
        );

        let mut triangles = one.to_vec();
        let mut topology = TriangleTopology::new(&triangles, 6).unwrap();
        assert_eq!(
            topology.replace_point_region(&mut triangles, &[0, 1, 2], &[[0, 1, 2]], None,),
            Err(Error::InvalidInput {
                reason: "point insertion exceeds its local topology bound"
            })
        );
        assert_eq!(
            topology.replace_point_region(
                &mut triangles,
                &[0],
                &[[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5], [0, 5, 1],],
                None,
            ),
            Err(Error::InvalidInput {
                reason: "point insertion exceeds its local topology bound"
            })
        );
    }

    /// Detect an omitted split owner, broken interior links, a duplicate perimeter and
    /// missing or self-referential backlinks.
    #[test]
    fn retained_topology_detects_corrupted_split_and_boundary_adjacency() {
        let mesh = [[0, 1, 2], [0, 2, 3]];
        let split = EdgeKey::new(0, 2);

        let mut triangles = mesh.to_vec();
        let mut topology = TriangleTopology::new(&triangles, 5).unwrap();
        assert_eq!(
            topology.replace_region(
                &mut triangles,
                &[0],
                &[[0, 1, 4], [1, 2, 4], [2, 0, 4]],
                Some((split, 4)),
            ),
            Err(Error::InvalidInput {
                reason: "split edge omitted an adjacent triangle"
            })
        );

        let mut triangles = mesh.to_vec();
        let mut topology = TriangleTopology::new(&triangles, 5).unwrap();
        topology.neighbors.fill([None; 3]);
        assert_eq!(
            topology.replace_region(
                &mut triangles,
                &[0, 1],
                &[[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
                Some((split, 4)),
            ),
            Err(Error::InvalidInput {
                reason: "interior split edge remained on the topology boundary"
            })
        );

        let duplicate_mesh = [[0, 1, 2], [0, 1, 2]];
        let mut triangles = duplicate_mesh.to_vec();
        let mut topology = TriangleTopology::new(&triangles, 3).unwrap();
        topology.neighbors.fill([None; 3]);
        assert_eq!(
            topology.replace_region(&mut triangles, &[0, 1], &[[0, 1, 2], [0, 1, 2]], None,),
            Err(Error::InvalidInput {
                reason: "topology replacement boundary contains a duplicate edge"
            })
        );

        for bad_backlink in [None, Some(1)] {
            let mut triangles = mesh.to_vec();
            let mut topology = TriangleTopology::new(&triangles, 4).unwrap();
            let outside_slot = triangle_edge_slot(mesh[1], split).unwrap();
            topology.neighbors[1][outside_slot] = bad_backlink;
            assert_eq!(
                topology.replace_region(&mut triangles, &[0], &[mesh[0]], None),
                Err(Error::InvalidInput {
                    reason: "triangle adjacency is not reciprocal"
                })
            );
        }
    }

    /// Reject a proposed third owner, invalid local and global slots, malformed sites,
    /// missing edges and a zero turn.
    #[test]
    fn retained_topology_rejects_nonmanifold_replacement_and_bad_lookup_slots() {
        let mut triangles = vec![[0, 1, 2]];
        let mut topology = TriangleTopology::new(&triangles, 5).unwrap();
        assert_eq!(
            topology.replace_region(
                &mut triangles,
                &[0],
                &[[0, 1, 2], [0, 1, 3], [0, 1, 4]],
                None,
            ),
            Err(Error::InvalidInput {
                reason: "topology replacement contains a non-manifold edge"
            })
        );

        assert_eq!(
            replacement_local_index(&[1], 3, 1, 0),
            Err(Error::InvalidInput {
                reason: "topology replacement edge has no triangle slot"
            })
        );
        assert_eq!(
            replacement_local_index(&[0], 1, 1, 2),
            Err(Error::InvalidInput {
                reason: "topology replacement edge has no appended slot"
            })
        );

        let topology = TriangleTopology::new(&[[0, 1, 2]], 3).unwrap();
        assert!(
            topology
                .neighbor_across(&[[0, 1, 2]], 9, EdgeKey::new(0, 1))
                .is_err()
        );
        assert!(
            topology
                .neighbor_across(&[[0, 1, 2]], 0, EdgeKey::new(0, 9))
                .is_err()
        );

        assert!(TriangleTopology::new(&[[0, 0, 1]], 2).is_err());
        assert!(TriangleTopology::new(&[[0, 1, 3]], 3).is_err());
        assert!(adjacent_triangles(&[[0, 1, 0]], EdgeKey::new(0, 1), [0, 0]).is_err());
        assert_eq!(
            oriented_triangle(Sign::Zero, [0, 1, 2]),
            Err(Error::InvalidInput {
                reason: "degenerate triangle"
            })
        );
    }

    /// Require reordered symbolic sums to reuse the existing site by numerical comparison
    /// under the permissive policy despite different expression trees.
    #[test]
    fn steiner_point_deduplication_uses_numeric_equality() {
        let left = Real::pi() + Real::e();
        let right = Real::e() + Real::pi();
        assert_ne!(left, right);

        let mut points = vec![Point2::new(left, Real::zero())];
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let evaluator = PredicateEvaluator::new(&context);
        assert_eq!(
            push_unique_point(&evaluator, &mut points, Point2::new(right, Real::zero())),
            Ok(0)
        );
        assert_eq!(points.len(), 1);
    }

    /// Recover the horizontal segment while preserving the middle site on the opposite
    /// straight boundary and all four faces under both policies.
    #[test]
    fn cavity_retriangulation_reinserts_collinear_boundary_vertex() {
        let points = vec![p(-2, 0), p(-2, 2), p(0, 2), p(2, 2), p(2, 0), p(0, -3)];
        let original = vec![[5, 0, 1], [5, 1, 2], [5, 2, 3], [5, 3, 4]];
        let constraint = Constraint::new(0, 4);
        let approximate = crate::cdt::rounded_sites(&points).unwrap();

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let mut triangles = original.clone();
            let mut topology = TriangleTopology::new(&triangles, points.len()).unwrap();
            let mut cavity = Vec::new();
            let mut incident_triangles = Vec::new();
            let mut left_chain = Vec::new();
            let mut right_chain = Vec::new();

            recover_constraint(
                ConstraintRecovery {
                    evaluator: &evaluator,
                    points: &points,
                    triangles: &mut triangles,
                    topology: &mut topology,
                    constrained_edges: &[],
                    approximate_points: approximate.as_deref(),
                    cavity: &mut cavity,
                    incident_triangles: &mut incident_triangles,
                    left_chain: &mut left_chain,
                    right_chain: &mut right_chain,
                },
                constraint,
            )
            .unwrap();

            assert_eq!(triangles.len(), original.len());
            assert!(triangulation_has_edge(
                &triangles,
                EdgeKey::new(constraint.from, constraint.to)
            ));
            assert!(triangles.iter().any(|triangle| triangle.contains(&2)));
            crate::cdt_validate::validate_constrained_topology(
                &evaluator,
                &points,
                &[constraint],
                &triangles,
            )
            .unwrap();
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// Reinsert omitted sites of a narrow integral ring after clipping, then check its
    /// closing edge, full site coverage and triangle count.
    #[test]
    fn cavity_side_prunes_straight_chains_before_emitting_ears() {
        // A narrow, exactly integral polygon whose long straight boundary
        // chain previously exposed another collinear vertex only after an ear
        // had already been emitted.
        let points = vec![
            p(131, 40),
            p(136, 48),
            p(142, 58),
            p(162, 92),
            p(182, 126),
            p(202, 160),
            p(222, 194),
            p(242, 228),
            p(262, 262),
            p(148, 68),
            p(134, 44),
            p(140, 54),
            p(132, 40),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let mut triangles = Vec::new();
            triangulate_cavity_side(
                &evaluator,
                &points,
                (0..points.len()).collect(),
                Sign::Negative,
                &[],
                &mut triangles,
            )
            .unwrap();
            for vertex in 0..points.len() {
                if !triangles.iter().any(|triangle| triangle.contains(&vertex)) {
                    crate::cdt::insert_topology_point(
                        &evaluator,
                        &points,
                        &mut triangles,
                        vertex,
                        &mut None,
                    )
                    .unwrap();
                }
            }

            assert_eq!(triangles.len(), points.len() - 2);
            assert!(triangulation_has_edge(
                &triangles,
                EdgeKey::new(0, points.len() - 1)
            ));
            assert!(
                (0..points.len())
                    .all(|vertex| triangles.iter().any(|triangle| triangle.contains(&vertex)))
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// Regressions for collinear backtracking in protected walks.
    mod lattice_corridors;

    /// Proved alternatives to unavailable turn decisions on a constraint corridor.
    mod symbolic_corridors;

    /// The target crosses all seven faces. Removing the tip of 3–4–3 lets
    /// ear 1–0–2 capture site 4, so reinsertion misses its edge to site 3.
    #[test]
    fn corridor_keeps_protected_spike_inside_an_ear() {
        let points = [
            p(0, 0),
            p(10, 0),
            p(2, 3),
            p(5, 6),
            p(5, 1),
            p(8, 3),
            p(2, -2),
            p(8, -2),
        ];
        let original = vec![
            [0, 6, 2],
            [6, 3, 2],
            [6, 4, 3],
            [6, 7, 4],
            [4, 7, 3],
            [7, 5, 3],
            [7, 1, 5],
        ];
        let protected = Constraint::new(3, 4);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for target in [Constraint::new(0, 1), Constraint::new(1, 0)] {
                let evaluator = PredicateEvaluator::new(&context);
                crate::cdt_validate::validate_constrained_convex_hull_topology(
                    &evaluator,
                    &points,
                    &[protected],
                    &original,
                )
                .unwrap();
                let constraints = [protected, target];
                let mut triangles = original.clone();
                let mut topology = None;
                recover_constraints(
                    &evaluator,
                    &points,
                    &mut triangles,
                    &constraints,
                    &mut topology,
                )
                .unwrap();
                assert_eq!(triangles.len(), original.len());
                for [a, b] in [[3, 4], [0, 1]] {
                    assert_eq!(
                        triangles
                            .iter()
                            .filter(|t| t.contains(&a) && t.contains(&b))
                            .count(),
                        2
                    );
                }
                crate::cdt_validate::validate_constrained_convex_hull_topology(
                    &evaluator,
                    &points,
                    &constraints,
                    &triangles,
                )
                .unwrap();
                assert_eq!(
                    topology.unwrap().neighbors(),
                    crate::cdt::triangle_neighbors(&triangles).unwrap()
                );
                assert_eq!(
                    evaluator.finish(()).certainty,
                    crate::TriangulationCertainty::Certified
                );
            }
        }
    }

    /// Site 3 seeds the hull fan. Three interior insertions put both owners
    /// of 3–4 in the corridor. Keep both protected diagonals through final
    /// canonicalization for either order of their endpoints.
    #[test]
    fn hull_recovery_keeps_a_doubled_back_protected_edge() {
        let points = [
            p(0, 0),
            p(0, 10),
            p(-2, 2),
            p(-8, 5),
            p(-1, 5),
            p(-2, 8),
            p(2, 1),
            p(2, 9),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for protected in [Constraint::new(3, 4), Constraint::new(4, 3)] {
                for target in [Constraint::new(0, 1), Constraint::new(1, 0)] {
                    let constraints = [protected, target];
                    let result = crate::cdt::constrained_triangulation_convex_hull(
                        &context,
                        &points,
                        &constraints,
                    )
                    .unwrap();
                    assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
                    // Eight sites with five on the hull require nine faces.
                    assert_eq!(result.value.len(), 9);
                    for edge in constraints {
                        assert_eq!(
                            result
                                .value
                                .iter()
                                .filter(|t| t.contains(&edge.from) && t.contains(&edge.to))
                                .count(),
                            2
                        );
                    }
                }
            }
        }
    }

    /// Recover a segment through a folded corridor without losing the earlier chord
    /// between sites 5 and 6. Check both edges, topology and certainty.
    #[test]
    fn exact_corridor_preserves_a_non_crossed_protected_chord() {
        // The target walks every face in order, but the same-side boundary
        // folds back across protected edge 5--6. A union-boundary cavity sees
        // that chord as internal and used to reject this valid PSLG. Ordered
        // half-hole chains retain the backtracking edge and both incident
        // faces while recovering the target without a fallback algorithm.
        let points = vec![
            p(5209, 6308),
            p(-1052, -12323),
            p(651, 10036),
            p(5378, 6100),
            p(5445, 6017),
            p(7329, 3690),
            p(5502, 5229),
            p(2267, 7287),
            p(5167, 2265),
            p(304, -3637),
            p(-502, -7436),
            p(5228, 676),
            p(3872, -4221),
        ];
        let original = vec![
            [3, 0, 2],
            [4, 3, 2],
            [5, 4, 2],
            [5, 2, 6],
            [6, 2, 7],
            [5, 6, 7],
            [7, 8, 5],
            [7, 9, 8],
            [9, 5, 8],
            [10, 5, 9],
            [5, 10, 11],
            [10, 12, 11],
            [1, 12, 10],
        ];
        let protected = Constraint::new(5, 6);
        let target = Constraint::new(0, 1);
        let protected_edges = [EdgeKey::new(protected.from, protected.to)];
        let approximate = crate::cdt::rounded_sites(&points).unwrap();

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let mut triangles = original.clone();
            let mut topology = TriangleTopology::new(&triangles, points.len()).unwrap();
            let mut cavity = Vec::new();
            let mut incident_triangles = Vec::new();
            let mut left_chain = Vec::new();
            let mut right_chain = Vec::new();

            recover_constraint(
                ConstraintRecovery {
                    evaluator: &evaluator,
                    points: &points,
                    triangles: &mut triangles,
                    topology: &mut topology,
                    constrained_edges: &protected_edges,
                    approximate_points: approximate.as_deref(),
                    cavity: &mut cavity,
                    incident_triangles: &mut incident_triangles,
                    left_chain: &mut left_chain,
                    right_chain: &mut right_chain,
                },
                target,
            )
            .unwrap();

            assert_eq!(triangles.len(), original.len());
            assert!(triangulation_has_edge(&triangles, protected_edges[0]));
            assert!(triangulation_has_edge(
                &triangles,
                EdgeKey::new(target.from, target.to)
            ));
            TriangleTopology::new(&triangles, points.len()).unwrap();
            crate::cdt_validate::validate_constrained_topology(
                &evaluator,
                &points,
                &[protected, target],
                &triangles,
            )
            .unwrap();
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// The center triangle 6–5–7 has no protected side. The corridor
    /// wraps around it without crossing it, forcing a second ear pass
    /// after the component has been absorbed.
    fn enclosed_corridor() -> (Vec<Point2>, Vec<Triangle>) {
        let points = vec![
            p(35, 28),
            p(36, 28),
            p(70, 70),
            p(12, 0),
            p(42, 35),
            p(22, 12),
            p(32, 24),
            p(34, 26),
            p(42, 36),
            p(40, 34),
            p(50, 46),
            p(60, 58),
        ];
        let original = vec![
            [2, 3, 5],
            [0, 3, 9],
            [2, 5, 6],
            [5, 4, 7],
            [4, 6, 7],
            [1, 4, 5],
            [2, 6, 8],
            [6, 4, 8],
            [2, 11, 3],
            [10, 9, 3],
            [11, 10, 3],
            [6, 5, 7],
        ];
        (points, original)
    }

    /// A reservation failure in either clipping pass must not trigger
    /// another geometric strategy or change any live incidence. Sweep
    /// the full enclosed-face regression and retry with the same scratch.
    #[test]
    fn enclosed_corridor_storage_is_atomic() {
        let (points, original) = enclosed_corridor();
        let approximate = crate::cdt::rounded_sites(&points).unwrap();
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let mut operations = Vec::new();
            loop {
                let evaluator = PredicateEvaluator::new(&context);
                let mut triangles = original.clone();
                let mut topology = TriangleTopology::new(&triangles, points.len()).unwrap();
                let neighbors = topology.neighbors.clone();
                let sites = topology.vertex_triangles.clone();
                let mut cavity = Vec::new();
                let mut incident_triangles = Vec::new();
                let mut left_chain = Vec::new();
                let mut right_chain = Vec::new();
                let mut recover =
                    |triangles: &mut Vec<Triangle>, topology: &mut TriangleTopology| {
                        recover_constraint(
                            ConstraintRecovery {
                                evaluator: &evaluator,
                                points: &points,
                                triangles,
                                topology,
                                constrained_edges: &[],
                                approximate_points: approximate.as_deref(),
                                cavity: &mut cavity,
                                incident_triangles: &mut incident_triangles,
                                left_chain: &mut left_chain,
                                right_chain: &mut right_chain,
                            },
                            Constraint::new(0, 1),
                        )
                    };
                let (result, refused) =
                    crate::test_allocation::try_refuse(None, operations.len(), || {
                        recover(&mut triangles, &mut topology)
                    });
                if refused.is_none() {
                    result.unwrap();
                    break;
                }
                let error = result.unwrap_err();
                assert!(
                    std::error::Error::source(&error)
                        .unwrap()
                        .is::<std::collections::TryReserveError>()
                );
                let Error::ReservationFailed { operation, .. } = error else {
                    panic!("{error:?}")
                };
                operations.push(operation);
                assert_eq!(triangles, original);
                assert_eq!(topology.neighbors, neighbors);
                assert_eq!(topology.vertex_triangles, sites);
                recover(&mut triangles, &mut topology).unwrap();
                assert_eq!(
                    topology.neighbors,
                    crate::cdt::triangle_neighbors(&triangles).unwrap()
                );
                assert_eq!(triangles.len(), original.len());
                assert!(triangulation_has_edge(&triangles, EdgeKey::new(0, 1)));
                assert_eq!(
                    evaluator.finish(()).certainty,
                    crate::TriangulationCertainty::Certified
                );
            }
            for operation in [
                "mark corridor components",
                "visit corridor components",
                "collect corridor component",
                "collect corridor boundary",
            ] {
                assert!(operations.contains(&operation), "{operation}");
            }
            assert_eq!(
                operations
                    .iter()
                    .filter(|&&op| op == "collect corridor sites")
                    .count(),
                2
            );
        }
    }

    /// Recover a target whose corridor surrounds a free triangle. Check the restored face
    /// count, target incidence, topology and certified receipt.
    #[test]
    fn exact_corridor_absorbs_an_unprotected_enclosed_face() {
        let (points, original) = enclosed_corridor();
        let target = Constraint::new(0, 1);
        let approximate = crate::cdt::rounded_sites(&points).unwrap();

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let mut triangles = original.clone();
            let mut topology = TriangleTopology::new(&triangles, points.len()).unwrap();
            let mut cavity = Vec::new();
            let mut incident_triangles = Vec::new();
            let mut left_chain = Vec::new();
            let mut right_chain = Vec::new();

            recover_constraint(
                ConstraintRecovery {
                    evaluator: &evaluator,
                    points: &points,
                    triangles: &mut triangles,
                    topology: &mut topology,
                    constrained_edges: &[],
                    approximate_points: approximate.as_deref(),
                    cavity: &mut cavity,
                    incident_triangles: &mut incident_triangles,
                    left_chain: &mut left_chain,
                    right_chain: &mut right_chain,
                },
                target,
            )
            .unwrap();

            assert_eq!(triangles.len(), original.len());
            assert!(triangulation_has_edge(
                &triangles,
                EdgeKey::new(target.from, target.to)
            ));
            TriangleTopology::new(&triangles, points.len()).unwrap();
            crate::cdt_validate::validate_constrained_topology(
                &evaluator,
                &points,
                &[target],
                &triangles,
            )
            .unwrap();
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// Compare unordered face triples after canonicalizing opposing fans of a convex
    /// hexagon through both adjacency schedules under both policies.
    #[test]
    fn lexicographic_topology_is_independent_of_the_initial_convex_fan() {
        let points = vec![p(0, 0), p(2, 0), p(3, 1), p(2, 2), p(0, 2), p(-1, 1)];
        let first = [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]];
        let second = [[3, 4, 5], [3, 5, 0], [3, 0, 1], [3, 1, 2]];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let orient = |triangles: &[[usize; 3]]| {
                triangles
                    .iter()
                    .copied()
                    .map(|triangle| make_oriented(&evaluator, &points, triangle))
                    .collect::<Result<Vec<_>>>()
            };
            let mut first = orient(&first).unwrap();
            let mut second = orient(&second).unwrap();
            let mut retained_first = first.clone();
            let mut retained_second = second.clone();
            let first_topology = TriangleTopology::new(&first, points.len()).unwrap();
            let second_topology = TriangleTopology::new(&second, points.len()).unwrap();

            canonicalize_unconstrained_edges(&evaluator, &points, &mut first, &[], None).unwrap();
            canonicalize_unconstrained_edges(&evaluator, &points, &mut second, &[], None).unwrap();
            canonicalize_unconstrained_edges(
                &evaluator,
                &points,
                &mut retained_first,
                &[],
                Some(first_topology),
            )
            .unwrap();
            canonicalize_unconstrained_edges(
                &evaluator,
                &points,
                &mut retained_second,
                &[],
                Some(second_topology),
            )
            .unwrap();

            let canonical = |mut triangles: Vec<Triangle>| {
                for triangle in &mut triangles {
                    triangle.sort_unstable();
                }
                triangles.sort_unstable();
                triangles
            };
            let first = canonical(first);
            assert_eq!(first, canonical(retained_first));
            assert_eq!(first, canonical(second));
            assert_eq!(first, canonical(retained_second));
        }
    }

    /// A previously recovered side of an enclosed face must retain both
    /// owners. Protect every nonempty subset of the three sides before
    /// recovering the transverse chord in each direction.
    #[test]
    fn corridor_keeps_protected_enclosed_face() {
        let (points, original) = enclosed_corridor();
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for target in [Constraint::new(0, 1), Constraint::new(1, 0)] {
                for mask in 1..8 {
                    let evaluator = PredicateEvaluator::new(&context);
                    let mut constraints = Vec::new();
                    for (i, (a, b)) in [(5, 6), (6, 7), (7, 5)].into_iter().enumerate() {
                        if mask & (1 << i) != 0 {
                            constraints.push(Constraint::new(a, b));
                        }
                    }
                    constraints.push(target);
                    let mut triangles = original.clone();
                    let mut topology = None;
                    recover_constraints(
                        &evaluator,
                        &points,
                        &mut triangles,
                        &constraints,
                        &mut topology,
                    )
                    .unwrap();
                    assert_eq!(triangles.len(), original.len());
                    for edge in &constraints {
                        assert_eq!(
                            triangles
                                .iter()
                                .filter(|t| t.contains(&edge.from) && t.contains(&edge.to))
                                .count(),
                            2
                        );
                    }
                    assert_eq!(
                        topology.unwrap().neighbors(),
                        crate::cdt::triangle_neighbors(&triangles).unwrap()
                    );
                    crate::cdt_validate::validate_constrained_topology(
                        &evaluator,
                        &points,
                        &constraints,
                        &triangles,
                    )
                    .unwrap();
                    assert_eq!(
                        evaluator.finish(()).certainty,
                        crate::TriangulationCertainty::Certified
                    );
                }
            }
        }
    }
}
