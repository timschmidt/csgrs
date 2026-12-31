//! Exact validation helpers for Delaunay and constrained-Delaunay topology.
//!
//! These routines intentionally stay separate from insertion code. They are
//! useful in tests and downstream debug checks, and they document the invariants
//! maintained by the current port: protected PSLG edges are present in the
//! output triangulation, and every unprotected interior edge can be checked with
//! the same empty-circle predicate used by Delaunay insertion.
//!
//! Site, incidence, component and edge tables reserve fallibly. Allocation
//! failure stops an audit before any certificate is returned. Scalar work
//! and its nested storage depend on the point representation.

use crate::cdt_insert::signs_strictly_differ;
use crate::error::{Error, Result};
use crate::polygon::polygon_buffer;
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
use crate::types::Sign;
use crate::types::{Constraint, ExactPoint, Triangle};

/// Validate unconstrained exact Delaunay topology and local edge legality.
pub(crate) fn validate_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    triangles: &[Triangle],
) -> Result<()> {
    let winding = validate_triangles(evaluator, points, triangles)?;
    let edge_uses = sorted_edge_uses(triangles)?;
    validate_edge_adjacency(triangles, &edge_uses)?;
    if !triangulates_convex_hull_with_edge_uses(evaluator, points, triangles, &edge_uses)? {
        return Err(Error::InvalidInput {
            reason: "triangulation does not cover the convex hull",
        });
    }
    validate_embedding(evaluator, points, triangles, &edge_uses, winding)?;
    validate_local_delaunay(evaluator, points, &edge_uses, &[])
}

/// Check hull coverage for an embedded triangulation. With no triangles,
/// accept only a collinear site set. With faces, check site coverage,
/// connectivity, Euler characteristic and boundary turns. Raw records still
/// require separate checks for winding, site identity and embedding.
///
/// This catches finite-supertriangle artifacts that local empty-circle checks
/// cannot see: missing wedges appear as a concave boundary even though every
/// retained interior edge is locally legal.
pub(crate) fn triangulates_convex_hull(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    triangles: &[Triangle],
) -> Result<bool> {
    let edge_uses = sorted_edge_uses(triangles)?;
    triangulates_convex_hull_with_edge_uses(evaluator, points, triangles, &edge_uses)
}

/// Require site coverage, connected faces, disk Euler characteristic and
/// one boundary cycle with a consistent nonzero turn direction. Collinear
/// boundary steps are allowed. Use the incidence order for both neighbors
/// and the first vertex so the predicate sequence is stable. A refused
/// table is an error and cannot trigger a larger enclosing triangle.
fn triangulates_convex_hull_with_edge_uses(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    triangles: &[Triangle],
    edge_uses: &[EdgeUse],
) -> Result<bool> {
    if triangles.is_empty() {
        return points_are_collinear(evaluator, points);
    }

    let mut used = polygon_buffer(points.len(), "mark hull sites")?;
    used.resize(points.len(), false);
    for triangle in triangles {
        if triangle.iter().any(|&vertex| vertex >= points.len()) {
            return Ok(false);
        }
        for &vertex in triangle {
            used[vertex] = true;
        }
    }
    if used.iter().any(|&is_used| !is_used) {
        return Ok(false);
    }

    let mut parents = polygon_buffer(triangles.len(), "connect hull faces")?;
    parents.extend(0..triangles.len());
    let missing = usize::MAX;
    let mut neighbors = polygon_buffer(points.len(), "link hull boundary")?;
    neighbors.resize(points.len(), [missing; 2]);
    let mut boundary_len = 0;
    let mut first = None;
    let mut edge_count = 0_usize;
    let mut start = 0;
    while start < edge_uses.len() {
        let mut end = start + 1;
        while end < edge_uses.len() && edge_uses[end].edge == edge_uses[start].edge {
            end += 1;
        }
        edge_count += 1;
        match end - start {
            1 => {
                let edge = edge_uses[start].edge;
                first.get_or_insert(edge.from);
                boundary_len += 1;
                for (vertex, neighbor) in [(edge.from, edge.to), (edge.to, edge.from)] {
                    let [a, b] = &mut neighbors[vertex];
                    if *a == missing {
                        *a = neighbor;
                    } else if *b == missing {
                        *b = neighbor;
                    } else {
                        return Ok(false);
                    }
                }
            }
            2 => union(
                &mut parents,
                edge_uses[start].triangle,
                edge_uses[start + 1].triangle,
            ),
            _ => return Ok(false),
        }
        start = end;
    }

    let expected_root = root(&mut parents, 0);
    if (1..triangles.len()).any(|triangle| root(&mut parents, triangle) != expected_root)
        || points.len() as i128 - edge_count as i128 + triangles.len() as i128 != 1
        || boundary_len < 3
    {
        return Ok(false);
    }

    let first = first.expect("at least three boundary edges");
    let mut cycle = polygon_buffer(boundary_len, "walk hull boundary")?;
    // Coverage set every bit. Clear a bit when consuming that site.
    let mut previous = missing;
    let mut current = first;
    for _ in 0..boundary_len {
        if !used[current] || neighbors[current][1] == missing {
            return Ok(false);
        }
        used[current] = false;
        cycle.push(current);
        let next = if neighbors[current][0] != previous {
            neighbors[current][0]
        } else {
            neighbors[current][1]
        };
        previous = current;
        current = next;
    }
    if current != first {
        return Ok(false);
    }

    let mut turn = None;
    for index in 0..cycle.len() {
        let sign = predicates::orient2(
            evaluator,
            &points[cycle[(index + cycle.len() - 1) % cycle.len()]],
            &points[cycle[index]],
            &points[cycle[(index + 1) % cycle.len()]],
        )?;
        if sign == Sign::Zero {
            continue;
        }
        if turn.is_some_and(|turn| turn != sign) {
            return Ok(false);
        }
        turn = Some(sign);
    }
    Ok(turn.is_some())
}

/// Extract a single polygon with disjoint holes from a complete planar hull CDT.
/// Compact vertices are in ring order. Entry `boundary[i]` directs vertex `i`
/// to its ring successor. The first `exterior_count` vertices form the exterior.
/// The checked hull has no crossing constraints, unsplit vertices or Steiner points.
///
/// Join faces across unprotected edges, including the unbounded face outside
/// the hull. Every exterior edge must separate the same material component
/// from the unbounded face. Each hole edge must separate that material from
/// a bounded void. This criterion is independent of ring winding and rejects
/// holes outside the declared exterior, reversed ring roles and nested holes.
/// Publish only original vertex indices. Refused component, incidence,
/// side or result arrays return a reservation error with no partial result.
#[cfg(feature = "runtime-select")]
pub(crate) fn polygon_interior_indices(
    triangles: &[Triangle],
    boundary: &[Constraint],
    exterior_count: usize,
    sources: &[usize],
) -> Result<Vec<usize>> {
    let invalid = Error::InvalidInput {
        reason: "polygon rings must bound one exterior with disjoint interior holes",
    };
    let unbounded = triangles.len();
    let mut components = polygon_buffer(unbounded + 1, "label polygon components")?;
    components.extend(0..=unbounded);
    let mut sides = polygon_buffer(boundary.len(), "record polygon boundary sides")?;
    let uses = sorted_edge_uses(triangles)?;
    for group in uses.chunk_by(|a, b| a.edge == b.edge) {
        let first = group[0];
        let neighbor = match group {
            [_] => unbounded,
            [_, second] => second.triangle,
            _ => return Err(invalid),
        };
        let EdgeKey { from, to } = first.edge;
        if boundary[from].to == to || boundary[to].to == from {
            sides.push((from < exterior_count, first.triangle, neighbor));
        } else {
            union(&mut components, first.triangle, neighbor);
        }
    }
    if sides.len() != boundary.len() {
        return Err(invalid);
    }
    // Normalize component handles once; the remaining scans only compare IDs.
    for face in 0..components.len() {
        components[face] = root(&mut components, face);
    }
    let outside = components[unbounded];
    let Some(&(_, a, b)) = sides.iter().find(|(exterior, _, _)| *exterior) else {
        return Err(invalid);
    };
    let material = if components[a] == outside {
        components[b]
    } else {
        components[a]
    };
    if material == outside {
        return Err(invalid);
    }
    for (exterior, a, b) in sides {
        let (a, b) = (components[a], components[b]);
        let other = if a == material {
            b
        } else if b == material {
            a
        } else {
            return Err(invalid);
        };
        if other == material || (other == outside) != exterior {
            return Err(invalid);
        }
    }
    // The final component belongs to the unbounded face. Count only
    // retained triangles before reserving the complete index array.
    let count = components[..unbounded]
        .iter()
        .filter(|&&id| id == material)
        .count();
    let mut indices = polygon_buffer(count * 3, "publish polygon triangles")?;
    for (triangle, component) in triangles.iter().zip(components) {
        if component == material {
            indices.extend(triangle.map(|i| sources[i]));
        }
    }
    Ok(indices)
}

/// Accept a coincident set or use its first distinct pair to check every orientation.
fn points_are_collinear(evaluator: &PredicateEvaluator, points: &[ExactPoint]) -> Result<bool> {
    let Some(first) = points.first() else {
        return Ok(true);
    };
    let mut second = None;
    for candidate in &points[1..] {
        if !predicates::points_equal(evaluator, first, candidate)? {
            second = Some(candidate);
            break;
        }
    }
    let Some(second) = second else {
        return Ok(true);
    };
    for point in points {
        if predicates::orient2(evaluator, first, second, point)? != Sign::Zero {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Test whether protected edges separate the endpoints of a proposed
/// diagonal in an embedded hull triangulation containing both sites.
///
/// An admissible new diagonal passes through a sequence of faces across
/// unprotected sides, never through another vertex. Join all faces at the
/// start to one virtual source, then test reachability of any face at the
/// end. A path is necessary but need not be straight. The caller still
/// needs a geometric proof to admit the diagonal. Reservations for the
/// component and edge tables are fallible.
pub(super) fn separated_by_protected_edges(
    triangles: &[Triangle],
    diagonal: Constraint,
    protected: impl Fn(usize, usize) -> bool,
) -> Result<bool> {
    let source = triangles.len();
    let mut parents = polygon_buffer(source + 1, "connect diagonal faces")?;
    parents.extend(0..=source);
    for (index, face) in triangles.iter().enumerate() {
        if face.contains(&diagonal.from) {
            union(&mut parents, source, index);
        }
    }
    let uses = sorted_edge_uses(triangles)?;
    for group in uses.chunk_by(|a, b| a.edge == b.edge) {
        match group {
            [_] => {}
            [first, second] => {
                if !protected(first.edge.from, first.edge.to) {
                    union(&mut parents, first.triangle, second.triangle);
                }
            }
            _ => {
                return Err(Error::InvalidInput {
                    reason: "triangulation edge has more than two adjacent triangles",
                });
            }
        }
    }
    let start = root(&mut parents, source);
    Ok(!triangles
        .iter()
        .enumerate()
        .any(|(index, face)| face.contains(&diagonal.to) && root(&mut parents, index) == start))
}

/// Find the representative of a face component, shortening the path as it is followed.
fn root(parents: &mut [usize], mut item: usize) -> usize {
    while parents[item] != item {
        parents[item] = parents[parents[item]];
        item = parents[item];
    }
    item
}

/// Connect two face components sharing a traversable edge.
fn union(parents: &mut [usize], first: usize, second: usize) {
    let first = root(parents, first);
    let second = root(parents, second);
    if first != second {
        parents[second] = first;
    }
}

#[cfg(any(feature = "earcut", test))]
/// Check winding, local face incidence and protected edges of a constructed mesh.
/// This assumes the mesh is embedded and its protected edges already represent
/// the source constraints. It does not check empty circles.
pub(crate) fn validate_constrained_topology(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
    triangles: &[Triangle],
) -> Result<()> {
    validated_constrained_edge_uses(evaluator, points, constraints, triangles).map(drop)
}

/// Check triangle winding, edge incidence and presence of each protected segment. Return the shared incidence table.
fn validated_constrained_edge_uses(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
    triangles: &[Triangle],
) -> Result<(Vec<EdgeUse>, Option<Sign>)> {
    validate_constraints(points.len(), constraints)?;
    let winding = validate_triangles(evaluator, points, triangles)?;
    let edge_uses = sorted_edge_uses(triangles)?;
    validate_edge_adjacency(triangles, &edge_uses)?;
    for &constraint in constraints {
        if !triangulation_has_edge(&edge_uses, EdgeKey::from_constraint(constraint)) {
            return Err(Error::InvalidInput {
                reason: "constraint edge missing from triangulation",
            });
        }
    }
    Ok((edge_uses, winding))
}

/// Audit an unchecked record, including its embedding and the correspondence
/// between caller segments and protected mesh edges in either traversal.
pub(crate) fn validate_constrained_record(
    evaluator: &PredicateEvaluator,
    mesh: &crate::cdt::ConstrainedTriangulation,
    check_delaunay: bool,
) -> Result<()> {
    let points = mesh.points();
    let triangles = mesh.triangles();
    let protected = mesh.constraint_edges();
    let (edge_uses, winding) =
        validated_constrained_edge_uses(evaluator, points, protected, triangles)?;
    crate::cdt::validate_constraints(points.len(), mesh.constraints())?;
    validate_embedding(evaluator, points, triangles, &edge_uses, winding)?;
    let protected_keys = sorted_constraint_edges(protected)?;
    if mesh.constraints() != protected {
        let split =
            crate::cdt_insert::split_constraints_at_sites(evaluator, points, mesh.constraints())?;
        if sorted_constraint_edges(&split)? != protected_keys {
            return Err(Error::InvalidInput {
                reason: "protected edges do not match caller constraints",
            });
        }
    }
    if check_delaunay {
        validate_local_delaunay(evaluator, points, &edge_uses, &protected_keys)?;
    }
    Ok(())
}

/// For nondegenerate consistently wound faces, exclude two ways their interiors
/// can overlap: crossing edges and a foreign site in a closed face. The latter
/// also catches a T-junction or an edge that passes through an unreferenced
/// site. Disconnected components and unused sites outside all faces are valid.
fn validate_embedding(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    triangles: &[Triangle],
    edge_uses: &[EdgeUse],
    winding: Option<Sign>,
) -> Result<()> {
    crate::cdt::validate_unique_points(evaluator, points)?;
    let Some(winding) = winding else {
        return Ok(());
    };
    let groups = || edge_uses.chunk_by(|a, b| a.edge == b.edge);
    let mut edges = polygon_buffer(groups().count(), "collect embedding edges")?;
    for group in groups() {
        let edge = group[0].edge;
        edges.push(Constraint::new(edge.from, edge.to));
    }
    let approximate = crate::cdt::rounded_sites(points)?;
    if crate::cdt::crossing_or_overlap(evaluator, points, &edges, approximate.as_deref())?.is_some()
    {
        return Err(Error::InvalidInput {
            reason: "triangulation edges cross or overlap",
        });
    }
    for triangle @ [a, b, c] in triangles {
        let bounds = approximate
            .as_ref()
            .map(|coords| crate::cdt::RoundedSite::triangle_bounds(coords, *triangle));
        for (i, point) in points.iter().enumerate() {
            if triangle.contains(&i) {
                continue;
            }
            if let (Some(coords), Some(bounds)) = (&approximate, bounds)
                && coords[i].outside(bounds)
            {
                continue;
            }
            if predicates::point_in_or_on_triangle_with_orientation(
                evaluator,
                &points[*a],
                &points[*b],
                &points[*c],
                point,
                winding,
            )? {
                return Err(Error::InvalidInput {
                    reason: "triangle contains a nonincident site",
                });
            }
        }
    }
    Ok(())
}

/// Validate a constrained Delaunay triangulation whose domain is the complete
/// convex hull, rather than a boundary-preserving polygon subset.
pub(crate) fn validate_constrained_convex_hull_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
    triangles: &[Triangle],
) -> Result<()> {
    let (edge_uses, _) =
        validated_constrained_edge_uses(evaluator, points, constraints, triangles)?;
    let constrained_edges = sorted_constraint_edges(constraints)?;
    validate_local_delaunay(evaluator, points, &edge_uses, &constrained_edges)?;
    if !triangulates_convex_hull_with_edge_uses(evaluator, points, triangles, &edge_uses)? {
        return Err(Error::InvalidInput {
            reason: "constrained triangulation does not cover the convex hull",
        });
    }
    Ok(())
}

/// Validate positively oriented constrained topology covering the complete
/// convex hull without imposing Delaunay legality on unprotected interior
/// edges.
pub(crate) fn validate_constrained_convex_hull_topology(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
    triangles: &[Triangle],
) -> Result<()> {
    let (edge_uses, winding) =
        validated_constrained_edge_uses(evaluator, points, constraints, triangles)?;
    if winding == Some(Sign::Negative) {
        return Err(Error::InvalidInput {
            reason: "triangle winding is not positive",
        });
    }
    if !triangulates_convex_hull_with_edge_uses(evaluator, points, triangles, &edge_uses)? {
        return Err(Error::InvalidInput {
            reason: "constrained triangulation does not cover the convex hull",
        });
    }
    Ok(())
}

/// Sort and deduplicate unordered endpoint pairs for protected-edge lookup.
fn sorted_constraint_edges(constraints: &[Constraint]) -> Result<Vec<EdgeKey>> {
    let mut edges = polygon_buffer(constraints.len(), "index protected edges")?;
    edges.extend(constraints.iter().copied().map(EdgeKey::from_constraint));
    edges.sort_unstable();
    edges.dedup();
    Ok(edges)
}

/// Reject repeated endpoint indices or endpoints outside the point table.
fn validate_constraints(point_count: usize, constraints: &[Constraint]) -> Result<()> {
    for constraint in constraints {
        if constraint.from >= point_count || constraint.to >= point_count {
            return Err(Error::InvalidInput {
                reason: "constraint edge index out of bounds",
            });
        }
        if constraint.from == constraint.to {
            return Err(Error::InvalidInput {
                reason: "constraint edge endpoints must differ",
            });
        }
    }
    Ok(())
}

/// Check source indices, unique cells and consistent nonzero winding. An empty triangle list has no winding.
/// Reserve space for the normalized triples before inspecting faces.
fn validate_triangles(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    triangles: &[Triangle],
) -> Result<Option<Sign>> {
    let mut seen = polygon_buffer(triangles.len(), "check triangle uniqueness")?;
    let mut winding = None;
    for &triangle in triangles {
        if triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0] {
            return Err(Error::InvalidInput {
                reason: "triangle has duplicate vertex indices",
            });
        }
        if triangle.iter().any(|&index| index >= points.len()) {
            return Err(Error::InvalidInput {
                reason: "triangle index out of bounds",
            });
        }
        let sign = predicates::orient2(
            evaluator,
            &points[triangle[0]],
            &points[triangle[1]],
            &points[triangle[2]],
        )?;
        if sign == Sign::Zero {
            return Err(Error::InvalidInput {
                reason: "triangle is degenerate",
            });
        }
        if winding.is_some_and(|winding| winding != sign) {
            return Err(Error::InvalidInput {
                reason: "triangle winding is inconsistent",
            });
        }
        winding = Some(sign);

        seen.push(normalized_triangle(triangle));
    }
    seen.sort_unstable();
    if seen.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(Error::InvalidInput {
            reason: "duplicate triangle",
        });
    }
    Ok(winding)
}

/// After verifying nonzero consistent winding, each shared edge must be used
/// in opposite directions. This also checks edges exempt from the in-circle test.
fn validate_edge_adjacency(triangles: &[Triangle], edge_uses: &[EdgeUse]) -> Result<()> {
    for group in edge_uses.chunk_by(|a, b| a.edge == b.edge) {
        match group {
            [_] => {}
            [a, b] => {
                if a.follows_index_order(triangles) == b.follows_index_order(triangles) {
                    return Err(Error::InvalidInput {
                        reason: "adjacent triangles are not on opposite sides of edge",
                    });
                }
            }
            _ => {
                return Err(Error::InvalidInput {
                    reason: "triangulation edge has more than two adjacent triangles",
                });
            }
        }
    }
    Ok(())
}

/// Check opposite sides and empty-circle legality for each unprotected two-face edge.
fn validate_local_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    edge_uses: &[EdgeUse],
    constrained_edges: &[EdgeKey],
) -> Result<()> {
    let mut start = 0;
    while start < edge_uses.len() {
        let mut end = start + 1;
        while end < edge_uses.len() && edge_uses[end].edge == edge_uses[start].edge {
            end += 1;
        }
        let edge = edge_uses[start].edge;
        if constrained_edges.binary_search(&edge).is_ok() {
            start = end;
            continue;
        }
        if end - start != 2 {
            start = end;
            continue;
        }

        let first = edge_uses[start].opposite;
        let second = edge_uses[start + 1].opposite;
        if !opposite_sides_of_edge(evaluator, points, edge, first, second)? {
            return Err(Error::InvalidInput {
                reason: "adjacent triangles are not on opposite sides of edge",
            });
        }

        if edge_is_illegal(evaluator, points, edge, first, second)? {
            return Err(Error::InvalidInput {
                reason: "unconstrained interior edge violates Delaunay legality",
            });
        }
        start = end;
    }
    Ok(())
}

/// Test whether the opposite site is strictly inside the oriented face’s circumcircle. Cocircular ties are legal.
fn edge_is_illegal(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    edge: EdgeKey,
    first_opposite: usize,
    second_opposite: usize,
) -> Result<bool> {
    let orientation = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[first_opposite],
    )?;
    if orientation == Sign::Zero {
        return Ok(false);
    }

    let sign = evaluator.incircle2(
        &points[edge.from],
        &points[edge.to],
        &points[first_opposite],
        &points[second_opposite],
    )?;
    Ok(matches!(
        (orientation, sign),
        (Sign::Positive, Sign::Positive) | (Sign::Negative, Sign::Negative)
    ))
}

/// Require strictly opposite orientation signs for the two opposite vertices.
fn opposite_sides_of_edge(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    edge: EdgeKey,
    first: usize,
    second: usize,
) -> Result<bool> {
    let first_side = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[first],
    )?;
    let second_side = predicates::orient2(
        evaluator,
        &points[edge.from],
        &points[edge.to],
        &points[second],
    )?;
    Ok(signs_strictly_differ(first_side, second_side))
}

/// One incident triangle at an undirected edge, sortable by edge then triangle index.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct EdgeUse {
    /// Endpoint pair in ascending index order.
    edge: EdgeKey,
    /// Index into the triangle buffer supplied to this validation.
    triangle: usize,
    /// Third vertex for the adjacent-face and in-circle checks.
    opposite: usize,
}

impl EdgeUse {
    /// Read the shared edge in the cyclic order of its source triangle. The
    /// third vertex determines the edge slot without another coordinate predicate.
    fn follows_index_order(self, triangles: &[Triangle]) -> bool {
        let [a, b, c] = triangles[self.triangle];
        if self.opposite == a {
            b < c
        } else if self.opposite == b {
            c < a
        } else {
            a < b
        }
    }
}

/// Group the three incidences of each source triangle by their unordered endpoint pair.
/// Each triangle is an array of three indices, so the incidence count
/// fits in usize. A larger record size can still exceed addressable storage.
fn sorted_edge_uses(triangles: &[Triangle]) -> Result<Vec<EdgeUse>> {
    let mut edge_uses = polygon_buffer(triangles.len() * 3, "index triangle edge uses")?;
    for (triangle_index, triangle) in triangles.iter().copied().enumerate() {
        edge_uses.extend([
            EdgeUse {
                edge: EdgeKey::new(triangle[0], triangle[1]),
                triangle: triangle_index,
                opposite: triangle[2],
            },
            EdgeUse {
                edge: EdgeKey::new(triangle[1], triangle[2]),
                triangle: triangle_index,
                opposite: triangle[0],
            },
            EdgeUse {
                edge: EdgeKey::new(triangle[2], triangle[0]),
                triangle: triangle_index,
                opposite: triangle[1],
            },
        ]);
    }
    edge_uses.sort_unstable();
    Ok(edge_uses)
}

/// Search the sorted incidence table for either traversal of one edge.
fn triangulation_has_edge(edge_uses: &[EdgeUse], edge: EdgeKey) -> bool {
    edge_uses
        .binary_search_by_key(&edge, |edge_use| edge_use.edge)
        .is_ok()
}

/// Undirected edge key ordered by its smaller, then larger vertex index.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct EdgeKey {
    /// Lower endpoint index.
    from: usize,
    /// Higher endpoint index.
    to: usize,
}

impl EdgeKey {
    /// Discard the constraint traversal when looking up its edge incidence.
    fn from_constraint(constraint: Constraint) -> Self {
        Self::new(constraint.from, constraint.to)
    }

    /// Order endpoint indices so either traversal has the same lookup key.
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
}

/// Sort the three indices to detect duplicate faces regardless of rotation or winding.
fn normalized_triangle(mut triangle: Triangle) -> Triangle {
    triangle.sort();
    triangle
}

#[cfg(test)]
/// Geometric and combinatorial validation witnesses on checked and manually assembled meshes.
mod tests {
    use super::*;
    use crate::TriangulationContext;
    use hyperreal::Real;

    /// Build an exact integer point used by a mesh fixture.
    fn p(x: i64, y: i64) -> ExactPoint {
        ExactPoint::new(Real::from(x), Real::from(y))
    }

    /// Start an operation-local validation receipt under the supplied policy.
    fn evaluator(context: &TriangulationContext) -> PredicateEvaluator {
        PredicateEvaluator::new(context)
    }

    #[test]
    /// Topology-only convex-hull output must have positive winding even when all cells agree.
    fn convex_hull_topology_contract_rejects_consistent_negative_winding() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let points = [
            ExactPoint::new(Real::from(0), Real::from(0)),
            ExactPoint::new(Real::from(1), Real::from(0)),
            ExactPoint::new(Real::from(1), Real::from(1)),
            ExactPoint::new(Real::from(0), Real::from(1)),
        ];

        let error = validate_constrained_convex_hull_topology(
            &evaluator,
            &points,
            &[],
            &[[0, 2, 1], [0, 3, 2]],
        )
        .unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "triangle winding is not positive"
            }
        );
    }

    #[test]
    /// Check rank-deficient empty meshes and reject invalid indices, missing sites, disconnected cells and excessive edge incidence.
    fn convex_hull_certificate_rejects_missing_invalid_disconnected_and_nonmanifold_meshes() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = evaluator(&context);
        assert!(triangulates_convex_hull(&evaluator, &[], &[]).unwrap());
        assert!(points_are_collinear(&evaluator, &[p(0, 0), p(0, 0)]).unwrap());
        assert!(points_are_collinear(&evaluator, &[p(0, 0), p(1, 0), p(2, 0)]).unwrap());
        assert!(!points_are_collinear(&evaluator, &[p(0, 0), p(1, 0), p(0, 1)]).unwrap());

        let triangle_points = [p(0, 0), p(2, 0), p(0, 2)];
        assert!(!triangulates_convex_hull(&evaluator, &triangle_points, &[[0, 1, 9]]).unwrap());

        let unused = [p(0, 0), p(2, 0), p(0, 2), p(1, 1)];
        assert!(!triangulates_convex_hull(&evaluator, &unused, &[[0, 1, 2]]).unwrap());

        let nonmanifold = [p(0, 0), p(2, 0), p(0, 2), p(1, -1), p(1, 3)];
        assert!(!triangulates_convex_hull(
            &evaluator,
            &nonmanifold,
            &[[0, 1, 2], [1, 0, 3], [0, 1, 4]],
        )
        .unwrap());

        let disconnected = [p(0, 0), p(1, 0), p(0, 1), p(4, 0), p(5, 0), p(4, 1)];
        assert!(
            !triangulates_convex_hull(&evaluator, &disconnected, &[[0, 1, 2], [3, 4, 5]],).unwrap()
        );
    }

    #[test]
    /// Require both hull validators to reject a triangulation that omits an exterior site.
    fn constrained_convex_hull_validators_reject_incomplete_coverage() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = evaluator(&context);
        let points = [p(0, 0), p(4, 0), p(0, 4), p(3, 3)];
        let triangles = [[0, 1, 2]];

        assert_eq!(
            validate_constrained_convex_hull_delaunay(&evaluator, &points, &[], &triangles),
            Err(Error::InvalidInput {
                reason: "constrained triangulation does not cover the convex hull"
            })
        );
        assert_eq!(
            validate_constrained_convex_hull_topology(&evaluator, &points, &[], &triangles),
            Err(Error::InvalidInput {
                reason: "constrained triangulation does not cover the convex hull"
            })
        );
    }

    #[test]
    /// Distinguish strict side changes from collinearity and same-side face overlap.
    fn local_delaunay_helpers_cover_same_side_collinear_and_strictly_opposite_cases() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = evaluator(&context);
        let points = [p(0, 0), p(4, 0), p(1, 1), p(3, 1), p(2, -1)];
        let edge = EdgeKey::new(0, 1);
        let same_side = [
            EdgeUse {
                edge,
                triangle: 0,
                opposite: 2,
            },
            EdgeUse {
                edge,
                triangle: 1,
                opposite: 3,
            },
        ];
        assert_eq!(
            validate_local_delaunay(&evaluator, &points, &same_side, &[]),
            Err(Error::InvalidInput {
                reason: "adjacent triangles are not on opposite sides of edge"
            })
        );

        assert!(!edge_is_illegal(&evaluator, &points, edge, 1, 2).unwrap());
        assert!(!opposite_sides_of_edge(&evaluator, &points, edge, 2, 3).unwrap());
        assert!(opposite_sides_of_edge(&evaluator, &points, edge, 2, 4).unwrap());
        assert!(signs_strictly_differ(Sign::Negative, Sign::Positive));
        assert!(!signs_strictly_differ(Sign::Zero, Sign::Positive));
    }

    /// Two consistently wound faces cannot traverse a shared protected edge in
    /// the same direction. Both topology validation and legality validation
    /// must reject the overlap, including after reversing both triangle windings.
    #[test]
    fn protected_edge_cannot_hide_overlapping_adjacent_faces() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let points = vec![p(0, 0), p(4, 0), p(1, 1), p(3, 1)];
        for faces in [vec![[0, 1, 2], [3, 0, 1]], vec![[0, 2, 1], [3, 1, 0]]] {
            for constraints in [vec![], vec![Constraint::new(1, 0)]] {
                let mesh = crate::cdt::ConstrainedTriangulation::from_parts(
                    points.clone(),
                    constraints,
                    faces.clone(),
                );
                for result in [
                    mesh.validate(&context),
                    mesh.validate_unconstrained_edges_are_delaunay(&context),
                ] {
                    assert_eq!(
                        result,
                        Err(Error::InvalidInput {
                            reason: "adjacent triangles are not on opposite sides of edge"
                        })
                    );
                }
            }
        }
    }

    /// Raw buffers can assign two indices to the same geometric site even with no faces.
    #[test]
    fn raw_mesh_validation_checks_site_identity() {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for (points, valid) in [
                (vec![p(0, 0), p(0, 0)], false),
                (vec![p(0, 0), p(1, 0), p(2, 0)], true),
                (vec![p(1_i64 << 54, 0), p((1_i64 << 54) + 1, 0)], true),
            ] {
                let plain = crate::cdt::DelaunayTriangulation::from_parts(points.clone(), vec![]);
                let mesh = crate::cdt::ConstrainedTriangulation::from_parts(points, vec![], vec![]);
                for result in [
                    plain.validate(&context),
                    mesh.validate(&context),
                    mesh.validate_unconstrained_edges_are_delaunay(&context),
                ] {
                    if valid {
                        result.unwrap();
                    } else {
                        assert_eq!(
                            result,
                            Err(Error::InvalidInput {
                                reason: "duplicate points are not supported"
                            })
                        );
                    }
                }
            }
        }
    }

    /// Cancellation on a scalar view cannot move its exact rational site in a rejection filter.
    #[test]
    fn raw_mesh_filter_preserves_rational_identity_with_abort_signal() {
        let mut signalled = p(7, 0);
        signalled
            .x
            .abort(std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
                true,
            )));
        let mesh = crate::cdt::DelaunayTriangulation::from_parts(vec![p(7, 0), signalled], vec![]);
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        assert_eq!(
            mesh.validate(&context),
            Err(Error::InvalidInput {
                reason: "duplicate points are not supported"
            })
        );
    }

    /// A raw record cannot turn an unresolved site equality into a certified
    /// distinction. An approximate equality still rejects coincident sites.
    #[test]
    fn raw_mesh_validation_propagates_unresolved_site_identity() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let opaque_zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let mesh = crate::cdt::ConstrainedTriangulation::from_parts(
            vec![p(0, 0), ExactPoint::new(Real::zero(), opaque_zero)],
            vec![],
            vec![],
        );
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for result in [
                mesh.validate(&context),
                mesh.validate_unconstrained_edges_are_delaunay(&context),
            ] {
                if policy == hyperlimit::PredicatePolicy::STRICT {
                    assert!(
                        matches!(result, Err(Error::PredicateUndecided { .. })),
                        "{result:?}"
                    );
                } else {
                    assert_eq!(
                        result,
                        Err(Error::InvalidInput {
                            reason: "duplicate points are not supported"
                        })
                    );
                }
            }
        }
    }

    /// Both public audits must certify valid integer fixtures and return a geometry
    /// error for malformed records under either policy.
    fn assert_constrained_validation(mesh: &crate::cdt::ConstrainedTriangulation, valid: bool) {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            for result in [
                mesh.validate(&context),
                mesh.validate_unconstrained_edges_are_delaunay(&context),
            ] {
                if valid {
                    assert_eq!(
                        result.unwrap().certainty,
                        crate::TriangulationCertainty::Certified
                    );
                } else {
                    assert!(
                        matches!(result, Err(Error::InvalidInput { .. })),
                        "{result:?}"
                    );
                }
            }
        }
    }

    /// The lower apex lies on the extension of the upper vertical edge.
    /// The unit gap in y proves separation without resolving its x identity.
    /// Moving the same apex onto the edge must still trigger that decision.
    #[test]
    fn mixed_site_embedding_uses_only_proved_separation() {
        use crate::cdt::ConstrainedTriangulation;
        let x = Real::from(3) + crate::test_uncertainty::terminal_zero(Real::zero());
        let mut points = vec![
            p(3, 0),
            p(3, 4),
            p(0, 4),
            ExactPoint::new(x, (-1).into()),
            p(2, -2),
            p(4, -2),
        ];
        let separate = ConstrainedTriangulation::from_parts(
            points.clone(),
            vec![],
            vec![[0, 1, 2], [3, 4, 5]],
        );
        assert_constrained_validation(&separate, true);
        points.truncate(4);
        points[3].y = Real::from(2);
        let touching = ConstrainedTriangulation::from_parts(points, vec![], vec![[0, 1, 2]]);
        let strict = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let approximate = TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        assert!(matches!(
            touching.validate(&strict),
            Err(Error::PredicateUndecided {
                predicate: "orient2",
                ..
            })
        ));
        assert_eq!(
            touching.validate(&approximate),
            Err(Error::InvalidInput {
                reason: "triangle contains a nonincident site"
            })
        );
    }

    /// A missing x extreme cannot shrink the triangle box to its vertical edge.
    /// The site (1,1) lies strictly inside because 1/sqrt(2) + 1/4 < 1.
    #[test]
    fn mixed_triangle_bounds_keep_interior_sites() {
        let points = vec![
            p(0, 0),
            ExactPoint::new(Real::from(2).sqrt().unwrap(), Real::zero()),
            p(0, 4),
            p(1, 1),
        ];
        let mesh =
            crate::cdt::ConstrainedTriangulation::from_parts(points, vec![], vec![[0, 1, 2]]);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            assert_eq!(
                mesh.validate(&TriangulationContext::new(policy)),
                Err(Error::InvalidInput {
                    reason: "triangle contains a nonincident site"
                })
            );
        }
    }

    /// Independent faces may be disconnected or meet at indexed sites, but their
    /// interiors and unshared boundary points must be disjoint.
    #[test]
    fn raw_mesh_validation_checks_embedded_faces() {
        for (other, valid) in [
            ([p(0, 4), p(3, -2), p(6, 4)], false),
            ([p(2, 1), p(4, 1), p(3, 2)], false),
            ([p(2, 0), p(2, -2), p(4, -2)], false),
            ([p(2, 0), p(2, -2), p(4, 0)], false),
            ([p(7, 0), p(9, 0), p(7, 2)], true),
        ] {
            let mut points = vec![p(0, 0), p(6, 0), p(3, 6)];
            points.extend(other);
            let edges = vec![
                Constraint::new(0, 1),
                Constraint::new(1, 2),
                Constraint::new(2, 0),
                Constraint::new(3, 4),
                Constraint::new(4, 5),
                Constraint::new(5, 3),
            ];
            let mesh = crate::cdt::ConstrainedTriangulation::from_parts(
                points,
                edges,
                vec![[0, 1, 2], [3, 4, 5]],
            );
            assert_constrained_validation(&mesh, valid);
        }
        let mesh = crate::cdt::ConstrainedTriangulation::from_parts(
            vec![p(0, 0), p(4, 0), p(0, 4), p(-4, 0), p(0, -4)],
            vec![],
            vec![[0, 1, 2], [0, 3, 4]],
        );
        assert_constrained_validation(&mesh, true);
    }

    /// A protected edge can exist in the mesh while failing to cover the caller's segment.
    #[test]
    fn raw_mesh_validation_checks_constraint_provenance() {
        for (original, protected, valid) in [
            (
                vec![Constraint::new(0, 2)],
                vec![Constraint::new(2, 1), Constraint::new(0, 1)],
                true,
            ),
            (
                vec![Constraint::new(0, 2)],
                vec![Constraint::new(0, 1)],
                false,
            ),
            (
                vec![Constraint::new(0, 2)],
                vec![Constraint::new(0, 3), Constraint::new(3, 2)],
                false,
            ),
            (vec![Constraint::new(0, 8)], vec![], false),
        ] {
            let mesh = crate::cdt::ConstrainedTriangulation::from_parts_with_constraint_edges(
                vec![p(0, 0), p(1, 0), p(2, 0), p(1, 2)],
                original,
                protected,
                vec![[0, 1, 3], [1, 2, 3]],
            );
            assert_constrained_validation(&mesh, valid);
        }
    }

    #[test]
    /// Propagate an undecided turn instead of certifying a face orientation.
    fn strict_triangle_validation_propagates_an_undecided_orientation() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let opaque_zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let points = [p(0, 0), p(1, 0), ExactPoint::new(Real::zero(), opaque_zero)];
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        assert!(matches!(
            validate_triangles(&evaluator(&context), &points, &[[0, 1, 2]]),
            Err(Error::PredicateUndecided { .. })
        ));
    }

    /// Opposite corners of a quadrilateral are separated only when its
    /// other diagonal is protected. Either endpoint may also belong to
    /// both components. Deny each temporary allocation and retry.
    #[test]
    fn protected_diagonal_separates_only_opposite_vertices() {
        let faces = [[0, 1, 2], [0, 2, 3]];
        let separated = |a, b, locked| {
            separated_by_protected_edges(&faces, Constraint::new(a, b), |u, v| {
                locked && (u, v) == (0, 2)
            })
        };
        for (skip, expected) in ["connect diagonal faces", "index triangle edge uses"]
            .into_iter()
            .enumerate()
        {
            let error =
                crate::test_allocation::refuse(None, skip, || separated(1, 3, true)).unwrap_err();
            assert!(
                matches!(&error, Error::ReservationFailed{operation,..} if *operation==expected)
            );
            assert!(
                std::error::Error::source(&error)
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            for (a, b) in [(1, 3), (3, 1)] {
                assert_eq!(separated(a, b, true), Ok(true));
                assert_eq!(separated(a, b, false), Ok(false));
                for shared in [0, 2] {
                    assert_eq!(separated(a, shared, true), Ok(false));
                    assert_eq!(separated(shared, b, true), Ok(false));
                }
            }
        }
    }
}
