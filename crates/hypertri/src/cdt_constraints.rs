//! Constraint graph recognition for polygonal CDT inputs.
//!
//! Recognize degree-two components after index validation and planarization.
//! A single outer cycle may enclose disjoint holes. Other graphs go through
//! convex-hull constraint recovery. Ring traversal retains caller site indices.
//! A refused adjacency, traversal, ordering or flattening table propagates
//! as a reservation error. It cannot justify switching to the hull.

use std::cmp::Ordering;

use crate::cdt::try_push;
use crate::error::Result;
use crate::polygon::polygon_buffer;
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
#[cfg(feature = "earcut")]
use crate::types::ExactPoint;
use crate::types::{Constraint, Point2};

/// Closed polygonal constraint rings ordered as exterior first, then holes.
#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) struct ConstraintPolygon {
    /// Exterior followed by holes in preferred insertion order. Each cycle
    /// lists each vertex once.
    rings: Vec<Vec<usize>>,
}

impl ConstraintPolygon {
    /// Classify a site outside the planarized ring vertex table. The exterior
    /// contributes material and every disjoint hole removes it. An undecided
    /// comparison is reported through the caller's evaluator.
    #[cfg(feature = "earcut")]
    pub(super) fn contains_free_site(
        &self,
        evaluator: &PredicateEvaluator,
        points: &[Point2],
        site: &Point2,
    ) -> Result<bool> {
        if !predicates::point_in_ring_even_odd(evaluator, points, &self.rings[0], site)? {
            return Ok(false);
        }
        for hole in &self.rings[1..] {
            if predicates::point_in_ring_even_odd(evaluator, points, hole, site)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Clone ring sites into Earcut order and return the hole starts and flat-to-source index map.
    /// Ring indices must refer to the same validated point table used by the recognizer.
    /// Reserve all three tables before cloning sites. Nested scalar allocations
    /// remain outside this storage check.
    #[cfg(feature = "earcut")]
    pub(crate) fn to_flat_polygon(
        &self,
        points: &[ExactPoint],
    ) -> Result<(Vec<ExactPoint>, Vec<usize>, Vec<usize>)> {
        // The cycles are vertex-disjoint, so the sum fits the input table.
        let total_len = self.rings.iter().map(Vec::len).sum();
        let mut flat_points = polygon_buffer(total_len, "flatten constraint sites")?;
        let mut hole_indices = polygon_buffer(
            self.rings.len().saturating_sub(1),
            "flatten constraint holes",
        )?;
        let mut source_indices = polygon_buffer(total_len, "map constraint sites")?;

        for (ring_index, ring) in self.rings.iter().enumerate() {
            if ring_index > 0 {
                hole_indices.push(flat_points.len());
            }
            for &source_index in ring {
                flat_points.push(points[source_index].clone());
                source_indices.push(source_index);
            }
        }

        Ok((flat_points, hole_indices, source_indices))
    }
}

/// Recognize a disjoint set of closed constraint rings as one polygon.
///
/// The accepted subset is one exterior cycle plus zero or more hole cycles.
/// Even-odd containment determines ring roles under the active policy.
/// This is the same containment model used by the other polygon
/// algorithms in this crate. Callers supply validated segment indices and planar
/// subsegments. Isolated sites do not participate in cycle recognition. An open,
/// branched or multiply nested graph declines polygon dispatch.
/// Containment failures propagate. Ordering the holes is optional.
pub(crate) fn polygon_from_closed_constraints(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraints: &[Constraint],
) -> Result<Option<ConstraintPolygon>> {
    let Some(rings) = extract_closed_rings(points.len(), constraints)? else {
        return Ok(None);
    };

    order_polygon_rings(evaluator, points, rings)
}

/// Walk disjoint degree-two components in linear time. The first
/// constraint of each cycle determines its start and direction. Isolated
/// sites are allowed. An open chain, branch, loop or two-edge cycle
/// declines polygon dispatch. A refused table propagates as an error.
/// The caller has checked the endpoint bounds.
fn extract_closed_rings(
    point_count: usize,
    constraints: &[Constraint],
) -> Result<Option<Vec<Vec<usize>>>> {
    if constraints.len() < 3 || point_count < 3 || constraints.len() > point_count {
        return Ok(None);
    }

    // A valid cycle uses exactly two neighbors at each participating site.
    // The out-of-range sentinel also marks a site whose cycle was consumed.
    let empty = [point_count; 2];
    let mut adjacency = polygon_buffer(point_count, "index constraint neighbors")?;
    adjacency.resize(point_count, empty);
    for edge in constraints {
        for (i, j) in [(edge.from, edge.to), (edge.to, edge.from)] {
            let [a, b] = &mut adjacency[i];
            if *a == point_count {
                *a = j;
            } else if *b == point_count {
                *b = j;
            } else {
                return Ok(None);
            }
        }
    }
    if adjacency
        .iter()
        .any(|&[a, b]| a != point_count && (b == point_count || a == b))
    {
        return Ok(None);
    }

    let mut rings = Vec::new();
    for edge in constraints {
        let start = edge.from;
        if adjacency[start] == empty {
            continue;
        }
        let mut ring = Vec::new();
        let mut previous = start;
        let mut current = edge.to;
        adjacency[start] = empty;
        try_push(&mut ring, start, "walk constraint cycle")?;
        while current != start {
            try_push(&mut ring, current, "walk constraint cycle")?;
            let [a, b] = std::mem::replace(&mut adjacency[current], empty);
            let next = if a == previous { b } else { a };
            previous = current;
            current = next;
        }
        try_push(&mut rings, ring, "collect constraint cycles")?;
    }
    Ok(Some(rings))
}

/// Retain a single cycle directly. For multiple cycles require one containing exterior and mutually unnested holes.
/// Prefer lexicographic order among holes where their representatives can be compared.
fn order_polygon_rings(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    mut rings: Vec<Vec<usize>>,
) -> Result<Option<ConstraintPolygon>> {
    if rings.len() == 1 {
        return Ok(Some(ConstraintPolygon { rings }));
    }

    let Some(exterior_index) = exterior_ring_index(evaluator, points, &rings)? else {
        return Ok(None);
    };

    // Keep every cycle available for containment checks until the final
    // ordering is known. Move the index buffers only after all decisions.
    let mut holes = polygon_buffer(rings.len() - 1, "order constraint holes")?;
    for ring_index in 0..rings.len() {
        if ring_index == exterior_index {
            continue;
        }
        if ring_is_inside_any_other_hole(evaluator, points, &rings, exterior_index, ring_index)? {
            return Ok(None);
        }
        insert_hole_sorted(evaluator, points, &rings, &mut holes, ring_index)?;
    }
    let mut ordered = polygon_buffer(rings.len(), "order constraint rings")?;
    ordered.push(std::mem::take(&mut rings[exterior_index]));
    ordered.extend(
        holes
            .into_iter()
            .map(|index| std::mem::take(&mut rings[index])),
    );

    Ok(Some(ConstraintPolygon { rings: ordered }))
}

/// Insert before the first greater representative in the preallocated
/// hole list. If the comparison needs an unavailable predicate, append the
/// hole in discovery order. Storage failures propagate. Neither placement
/// changes which side of a boundary belongs to the polygon.
fn insert_hole_sorted(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    rings: &[Vec<usize>],
    holes: &mut Vec<usize>,
    hole: usize,
) -> Result<()> {
    let mut insert_at = holes.len();
    for (candidate_at, candidate) in holes.iter().enumerate() {
        match compare_ring_representatives(evaluator, points, &rings[hole], &rings[*candidate]) {
            Ok(Ordering::Less) => {
                insert_at = candidate_at;
                break;
            }
            Ok(_) => {}
            Err(error) if error.is_deferrable_predicate() => break,
            Err(error) => return Err(error),
        }
    }
    holes.insert(insert_at, hole);
    Ok(())
}

/// Find the unique ring containing a representative vertex from every other planarized cycle.
fn exterior_ring_index(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    rings: &[Vec<usize>],
) -> Result<Option<usize>> {
    let mut candidate = None;
    for (ring_index, ring) in rings.iter().enumerate() {
        let contains_all_other_rings = rings
            .iter()
            .enumerate()
            .filter(|(other_index, _)| *other_index != ring_index)
            .try_fold(true, |contains_all, (_, other)| {
                if !contains_all {
                    return Ok(false);
                }
                predicates::point_in_ring_even_odd(evaluator, points, ring, &points[other[0]])
            })?;

        if contains_all_other_rings {
            if candidate.is_some() {
                return Ok(None);
            }
            candidate = Some(ring_index);
        }
    }

    Ok(candidate)
}

/// Test one vertex of this hole against the other nonexterior rings to detect unsupported nesting.
fn ring_is_inside_any_other_hole(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    rings: &[Vec<usize>],
    exterior_index: usize,
    ring_index: usize,
) -> Result<bool> {
    for (other_index, other) in rings.iter().enumerate() {
        if other_index == exterior_index || other_index == ring_index {
            continue;
        }
        if predicates::point_in_ring_even_odd(
            evaluator,
            points,
            other,
            &points[rings[ring_index][0]],
        )? {
            return Ok(true);
        }
    }

    Ok(false)
}

/// Compare the lexicographically least vertex of each nonempty cycle under the active policy.
fn compare_ring_representatives(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    left: &[usize],
    right: &[usize],
) -> Result<Ordering> {
    let left_rep = leftmost_position(evaluator, points, left)?;
    let right_rep = leftmost_position(evaluator, points, right)?;
    compare_points(evaluator, points, left[left_rep], right[right_rep])
}

/// Return the ring-local position of its least (x, y) pair, keeping the first equal vertex.
fn leftmost_position(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    ring: &[usize],
) -> Result<usize> {
    let mut best = 0;
    for position in 1..ring.len() {
        if compare_points(evaluator, points, ring[position], ring[best])? == Ordering::Less {
            best = position;
        }
    }
    Ok(best)
}

/// Compare two indexed sites lexicographically and accumulate the predicate receipt in the evaluator.
fn compare_points(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    left: usize,
    right: usize,
) -> Result<Ordering> {
    // Ring ordering is not CDT topology; it is a reusable exact point-order
    // predicate. Keep it in hyperlimit so hypertri only chooses how ordered
    // rings are consumed.
    evaluator.decide(
        hyperlimit::compare_point2_lexicographic(&points[left], &points[right], evaluator.policy()),
        "compare_point2_lexicographic",
    )
}

/// Exact graph fixtures for ring recognition, containment ordering and source-index recovery.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::TriangulationContext;
    use crate::types::Real;

    /// Disallow approximate terminal decisions in the ring recognition fixtures.
    const STRICT: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);

    /// Start a fresh strict predicate receipt for an independent fixture.
    fn evaluator() -> PredicateEvaluator {
        PredicateEvaluator::new(&STRICT)
    }

    /// Embed two signed integers in an exact planar site.
    fn point(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Join successive site indices and close the last edge to the first. An empty list yields no edges.
    fn cycle(indices: &[usize]) -> Vec<Constraint> {
        (0..indices.len())
            .map(|index| Constraint::new(indices[index], indices[(index + 1) % indices.len()]))
            .collect()
    }

    /// Reject open, repeated and undersized components and preserve the traversal of two complete cycles.
    #[test]
    fn closed_ring_extraction_rejects_noncycles_and_keeps_all_cycles() {
        assert_eq!(extract_closed_rings(0, &[]).unwrap(), None);
        assert_eq!(
            extract_closed_rings(2, &[Constraint::new(0, 1)]).unwrap(),
            None
        );
        assert_eq!(
            extract_closed_rings(3, &[Constraint::new(0, 1)]).unwrap(),
            None
        );
        assert_eq!(
            extract_closed_rings(3, &[Constraint::new(0, 0)]).unwrap(),
            None
        );
        assert_eq!(
            extract_closed_rings(3, &[Constraint::new(0, 1), Constraint::new(0, 1)]).unwrap(),
            None
        );

        let mut constraints = cycle(&[0, 1, 2]);
        constraints.extend(cycle(&[3, 4, 5, 6]));
        let rings = extract_closed_rings(7, &constraints).unwrap().unwrap();
        assert_eq!(rings.len(), 2);
        assert_eq!(rings[0], vec![0, 1, 2]);
        assert_eq!(rings[1], vec![3, 4, 5, 6]);
    }

    /// A simple graph on six sites is a union of cycles and isolated
    /// vertices exactly when every participating site has degree two.
    /// Compare all edge subsets, alternating direction and mixing the
    /// site order. Check edge conservation and each cycle's first edge.
    #[test]
    fn all_six_site_graphs_preserve_cycle_edges_and_caller_order() {
        let mut edges = Vec::new();
        for i in 0..6 {
            for j in i + 1..6 {
                edges.push(if (i + j) % 2 == 0 {
                    Constraint::new(i, j)
                } else {
                    Constraint::new(j, i)
                });
            }
        }
        edges.rotate_left(7);
        for mask in 0..1u32 << edges.len() {
            let mut degree = [0; 6];
            let mut input = Vec::new();
            for (position, &edge) in edges.iter().enumerate() {
                if mask & (1 << position) != 0 {
                    input.push(edge);
                    degree[edge.from] += 1;
                    degree[edge.to] += 1;
                }
            }
            let result = extract_closed_rings(6, &input).unwrap();
            assert_eq!(
                result.is_some(),
                mask != 0 && degree.iter().all(|&n| n == 0 || n == 2),
                "{input:?}"
            );
            if let Some(rings) = result {
                let mut visited = [false; 6];
                for ring in rings {
                    assert!(ring.len() >= 3);
                    assert_eq!(input[0], Constraint::new(ring[0], ring[1]));
                    for e in cycle(&ring) {
                        assert!(!std::mem::replace(&mut visited[e.from], true));
                        let index = input
                            .iter()
                            .position(|&pair| pair == e || pair == Constraint::new(e.to, e.from))
                            .unwrap();
                        input.remove(index);
                    }
                }
                assert!(input.is_empty());
            }
        }
        for invalid in [Constraint::new(3, 3), Constraint::new(4, 3)] {
            let mut mixed = cycle(&[0, 1, 2]);
            mixed.extend([Constraint::new(3, 4), invalid]);
            assert_eq!(extract_closed_rings(6, &mixed).unwrap(), None);
        }
    }

    /// Place the exterior first and verify that flattening sorted holes recovers their original site indices.
    #[test]
    fn ring_ordering_finds_exterior_and_sorts_holes_lexicographically() {
        let points = vec![
            point(0, 0),
            point(12, 0),
            point(12, 12),
            point(0, 12),
            point(8, 4),
            point(10, 4),
            point(10, 6),
            point(8, 6),
            point(4, 6),
            point(2, 6),
            point(2, 4),
            point(4, 4),
        ];
        // Put the exterior last and rotate both holes so representative search
        // and insertion-before-an-existing-hole are exercised.
        let rings = vec![vec![4, 5, 6, 7], vec![8, 9, 10, 11], vec![0, 1, 2, 3]];
        let polygon = order_polygon_rings(&evaluator(), &points, rings)
            .unwrap()
            .unwrap();

        assert_eq!(polygon.rings[0], vec![0, 1, 2, 3]);
        assert_eq!(polygon.rings[1], vec![8, 9, 10, 11]);
        assert_eq!(polygon.rings[2], vec![4, 5, 6, 7]);

        #[cfg(feature = "earcut")]
        {
            let (flat, hole_indices, source_indices) = polygon.to_flat_polygon(&points).unwrap();
            assert_eq!(flat.len(), 12);
            assert_eq!(hole_indices, vec![4, 8]);
            assert_eq!(source_indices, vec![0, 1, 2, 3, 8, 9, 10, 11, 4, 5, 6, 7]);
        }
    }

    /// Exercise insertion before an existing hole and containment of another hole representative.
    #[test]
    fn private_hole_helpers_cover_prepend_and_nested_detection() {
        let points = vec![
            point(0, 0),
            point(12, 0),
            point(12, 12),
            point(0, 12),
            point(6, 6),
            point(8, 4),
            point(10, 4),
            point(10, 8),
            point(8, 8),
            point(9, 5),
        ];
        let candidates = [vec![5, 6, 7, 8], vec![4]];
        let mut holes = Vec::with_capacity(2);
        holes.push(0);
        insert_hole_sorted(&evaluator(), &points, &candidates, &mut holes, 1).unwrap();
        assert_eq!(holes, [1, 0]);
        assert_eq!(
            holes.iter().map(|&i| &candidates[i]).collect::<Vec<_>>(),
            [&vec![4], &vec![5, 6, 7, 8]]
        );

        let rings = vec![vec![0, 1, 2, 3], vec![5, 6, 7, 8], vec![9]];
        assert!(ring_is_inside_any_other_hole(&evaluator(), &points, &rings, 0, 2).unwrap());
    }

    /// Decline disjoint exteriors, nested holes and a pair with mutually contained representatives.
    #[test]
    fn ring_ordering_rejects_disjoint_nested_and_ambiguous_exteriors() {
        let disjoint = vec![
            point(0, 0),
            point(2, 0),
            point(0, 2),
            point(5, 0),
            point(7, 0),
            point(5, 2),
        ];
        assert_eq!(
            order_polygon_rings(&evaluator(), &disjoint, vec![vec![0, 1, 2], vec![3, 4, 5]])
                .unwrap(),
            None
        );

        let nested = vec![
            point(0, 0),
            point(10, 0),
            point(10, 10),
            point(0, 10),
            point(2, 2),
            point(8, 2),
            point(8, 8),
            point(2, 8),
            point(3, 3),
            point(4, 3),
            point(4, 4),
            point(3, 4),
        ];
        assert_eq!(
            order_polygon_rings(
                &evaluator(),
                &nested,
                vec![vec![0, 1, 2, 3], vec![4, 5, 6, 7], vec![8, 9, 10, 11]],
            )
            .unwrap(),
            None
        );

        let duplicate = vec![
            point(0, 0),
            point(4, 0),
            point(0, 4),
            point(0, 0),
            point(4, 0),
            point(0, 4),
        ];
        assert_eq!(
            exterior_ring_index(&evaluator(), &duplicate, &[vec![0, 1, 2], vec![3, 4, 5]]).unwrap(),
            None
        );
    }

    /// Distinguish a closed cycle with an unused site from an open segment chain.
    #[test]
    fn public_recognizer_distinguishes_cycle_graphs_from_general_pslgs() {
        let points = vec![point(0, 0), point(4, 0), point(0, 4), point(2, 2)];
        let polygon =
            polygon_from_closed_constraints(&evaluator(), &points, &cycle(&[0, 1, 2])).unwrap();
        assert!(polygon.is_some());

        let open = [Constraint::new(0, 1), Constraint::new(1, 2)];
        assert_eq!(
            polygon_from_closed_constraints(&evaluator(), &points, &open).unwrap(),
            None
        );
    }
}
