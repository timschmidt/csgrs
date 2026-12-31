//! Point-set triangulation for constrained topology without empty-circle tests.
//!
//! The optional strict prefix proof can select an insertion schedule.
//! Otherwise use a monotone hull and insert the remaining sites in input
//! order. The caller then enforces constraints and canonical diagonals.
//! Failed reservations and required predicate failures stop construction.

use super::{
    LOCATED_CAVITY_THRESHOLD, RETAINED_ADJACENCY_THRESHOLD, locate_triangle, make_oriented,
    reserve_more, spatial_point_cmp, triangle_if_not_degenerate, triangle_neighbors,
};
use crate::cdt_insert::TriangleTopology;
use crate::error::{Error, Result};
use crate::polygon::{copy_buffer, polygon_buffer};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
use crate::types::{Point2, Sign, Triangle, TriangleLocation};

/// Oriented hull triangles and the optional adjacency built while inserting non-hull sites.
pub(super) struct PointTriangulation {
    /// Positive-winding faces in caller site indices, ready for constraint recovery.
    pub(super) triangles: Vec<Triangle>,
    /// Reusable face-neighbor and incident-vertex records for this triangle ordering.
    pub(super) topology: Option<TriangleTopology>,
}

impl PointTriangulation {
    /// Return a small or empty mesh for which adjacency has not been built.
    fn without_topology(triangles: Vec<Triangle>) -> Self {
        Self {
            triangles,
            topology: None,
        }
    }
}

/// Triangulate unique indexed sites by orientation. Fewer than three yield no faces.
/// Reject a collinear set of three or more. Use an enclosing prefix when proved, otherwise build the hull and insert the other sites.
pub(super) fn triangulate_point_set(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<PointTriangulation> {
    match points.len() {
        0..=2 => return Ok(PointTriangulation::without_topology(Vec::new())),
        3 => {
            let face = triangle_if_not_degenerate(evaluator, points, [0, 1, 2])?.ok_or(
                Error::InvalidInput {
                    reason: "point set is collinear",
                },
            )?;
            return Ok(PointTriangulation::without_topology(copy_buffer(
                &[face],
                "store hull faces",
            )?));
        }
        _ => {}
    }

    if let Some(triangles) = triangulate_from_enclosing_prefix_triangle(evaluator, points)? {
        return Ok(triangles);
    }

    let mut hull = {
        let (order, scratch) = lexicographic_point_order(evaluator, points)?;
        convex_hull_from_order(evaluator, points, &order, scratch)?
    };
    if hull.len() < 3 {
        return Err(Error::InvalidInput {
            reason: "point set is collinear",
        });
    }

    // Start with h-2 fan triangles. Each remaining site adds at most
    // two. Collinear sites on the hull add only one.
    let fan_len = hull.len() - 2;
    let additional = points.len().saturating_sub(hull.len());
    let mut triangles = polygon_buffer(fan_len + 2 * additional, "store hull faces")?;
    for index in 1..hull.len() - 1 {
        triangles.push(make_oriented(
            evaluator,
            points,
            [hull[0], hull[index], hull[index + 1]],
        )?);
    }

    hull.sort_unstable();
    let mut topology = None;
    for point in 0..points.len() {
        if hull.binary_search(&point).is_err() {
            insert_point(evaluator, points, &mut triangles, point, &mut topology)?;
        }
    }

    if !crate::cdt_validate::triangulates_convex_hull(evaluator, points, &triangles)? {
        return Err(Error::InvalidInput {
            reason: "topological point insertion did not cover the convex hull",
        });
    }
    Ok(PointTriangulation {
        triangles,
        topology,
    })
}

/// Consume an already useful point order without making it part of the
/// topology contract. Some producers naturally retain the three vertices of a
/// convex source triangle before the points constructed inside or on it. An
/// isolated STRICT three-halfspace check proves that schedule; an undecided
/// proof or any negative side simply declines to the complete hull discovery
/// above without changing the operation's aggregate certainty.
fn triangulate_from_enclosing_prefix_triangle(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Option<PointTriangulation>> {
    let proof_context =
        crate::context::TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
    let proof_evaluator = PredicateEvaluator::new(&proof_context);
    let (seed, first_edge) = match prove_enclosing_prefix_triangle(&proof_evaluator, points) {
        Ok(Some(proof)) => proof,
        Ok(None) => return Ok(None),
        Err(error) if error.is_deferrable_predicate() => return Ok(None),
        Err(error) => return Err(error),
    };

    // A planar triangulation of n unique points has at most 2n - 5
    // triangles. Reserve that upper bound once instead of growing the
    // one-triangle seed.
    let mut triangles = polygon_buffer(2 * points.len() - 5, "store hull faces")?;
    if let Some([from, to, opposite]) = first_edge {
        triangles.extend([[from, 3, opposite], [3, to, opposite]]);
    } else {
        triangles.extend([
            [seed[0], seed[1], 3],
            [seed[1], seed[2], 3],
            [seed[2], seed[0], 3],
        ]);
    }
    let mut topology = None;
    for point in 4..points.len() {
        insert_point(evaluator, points, &mut triangles, point, &mut topology)?;
    }
    Ok(Some(PointTriangulation {
        triangles,
        topology,
    }))
}

/// Prove that every later site lies inside or on a single edge of the first triangle.
/// Return its positive vertex order and the directed edge and opposite vertex if the fourth site splits an edge.
fn prove_enclosing_prefix_triangle(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Option<(Triangle, Option<[usize; 3]>)>> {
    let Some(seed) = triangle_if_not_degenerate(evaluator, points, [0, 1, 2])? else {
        return Ok(None);
    };
    let mut first_edge = None;
    for (index, point) in points[3..].iter().enumerate() {
        let mut on_edge = None;
        for [from, to, opposite] in [
            [seed[0], seed[1], seed[2]],
            [seed[1], seed[2], seed[0]],
            [seed[2], seed[0], seed[1]],
        ] {
            match predicates::orient2(evaluator, &points[from], &points[to], point)? {
                Sign::Negative => return Ok(None),
                Sign::Zero if on_edge.is_some() => return Ok(None),
                Sign::Zero => on_edge = Some((from, to, opposite)),
                Sign::Positive => {}
            }
        }
        if index == 0
            && let Some((from, to, opposite)) = on_edge
        {
            first_edge = Some([from, to, opposite]);
        }
    }

    Ok(Some((seed, first_edge)))
}

/// Stably sort caller indices by policy-decided planar order. Alternate
/// between two tables and return the cleared spare for hull construction.
/// Propagate failed storage or comparison before inserting any site.
fn lexicographic_point_order(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<(Vec<usize>, Vec<usize>)> {
    let mut order = polygon_buffer(points.len(), "order hull sites")?;
    order.extend(0..points.len());
    let mut merged = polygon_buffer(points.len(), "merge hull order")?;
    merged.resize(points.len(), 0);
    let mut width = 1_usize;
    while width < order.len() {
        let mut start = 0;
        while start < order.len() {
            let middle = start.saturating_add(width).min(order.len());
            let end = middle.saturating_add(width).min(order.len());
            let (mut left, mut right) = (start, middle);
            for output in &mut merged[start..end] {
                let take_left = right == end
                    || (left < middle
                        && spatial_point_cmp(evaluator, points, order[left], order[right], false)?
                            != std::cmp::Ordering::Greater);
                if take_left {
                    *output = order[left];
                    left += 1;
                } else {
                    *output = order[right];
                    right += 1;
                }
            }
            start = end;
        }
        std::mem::swap(&mut order, &mut merged);
        width = width.saturating_mul(2);
    }
    merged.clear();
    Ok((order, merged))
}

/// Build both monotone chains from sorted unique sites, omitting
/// collinear interiors for later insertion. The lower chain reuses
/// the empty site-sized merge buffer. Return counterclockwise indices
/// or fewer than three extremes when all sites are collinear.
fn convex_hull_from_order(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    order: &[usize],
    mut lower: Vec<usize>,
) -> Result<Vec<usize>> {
    /// Pop non-left turns before extending the directed monotone chain by one site.
    fn append(
        evaluator: &PredicateEvaluator,
        points: &[Point2],
        half: &mut Vec<usize>,
        point: usize,
    ) -> Result<()> {
        while half.len() >= 2 {
            let end = half.len();
            if predicates::orient2(
                evaluator,
                &points[half[end - 2]],
                &points[half[end - 1]],
                &points[point],
            )? == Sign::Positive
            {
                break;
            }
            half.pop();
        }
        half.push(point);
        Ok(())
    }

    debug_assert!(lower.is_empty() && lower.capacity() >= order.len());
    for &point in order {
        append(evaluator, points, &mut lower, point)?;
    }
    let mut upper = polygon_buffer(order.len(), "trace upper hull")?;
    for &point in order.iter().rev() {
        append(evaluator, points, &mut upper, point)?;
    }
    lower.pop();
    upper.pop();
    reserve_more(&mut lower, upper.len(), "join hull chains")?;
    lower.extend(upper);
    Ok(lower)
}

/// Insert one indexed point while retaining exact triangle topology once the
/// located schedule has paid to construct it. Faces must have positive orientation.
/// A site must lie in a face or its edge and be distinct from its vertices.
/// Polygon callers first exclude holes and exterior sites. A failed split
/// preserves all live faces and reciprocal links. A valid adjacency table
/// built for the search can remain attached after a failure.
pub(crate) fn insert_point(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    point: usize,
    topology: &mut Option<TriangleTopology>,
) -> Result<()> {
    let mut located = None;
    if triangles.len() >= LOCATED_CAVITY_THRESHOLD {
        let mut temporary_neighbors = None;
        if topology.is_none() && triangles.len() >= RETAINED_ADJACENCY_THRESHOLD {
            *topology = Some(TriangleTopology::new(triangles, points.len())?);
        } else if topology.is_none() {
            temporary_neighbors = Some(triangle_neighbors(triangles)?);
        }
        let retained = topology
            .as_ref()
            .map(|topology| topology.neighbors())
            .or(temporary_neighbors.as_deref())
            .ok_or(Error::InvalidInput {
                reason: "located point insertion did not construct adjacency",
            })?;
        if let Some(triangle) = locate_triangle(
            evaluator,
            points,
            triangles,
            retained,
            point,
            &mut Vec::new(),
        )? {
            let location = evaluator.classify_point_triangle_with_orientation(
                &points[triangles[triangle][0]],
                &points[triangles[triangle][1]],
                &points[triangles[triangle][2]],
                &points[point],
                Sign::Positive,
            )?;
            if location != TriangleLocation::Outside {
                located = Some((triangle, location));
            }
        }
    }
    if located.is_none() {
        for (triangle_index, triangle) in triangles.iter().copied().enumerate() {
            let location = evaluator.classify_point_triangle_with_orientation(
                &points[triangle[0]],
                &points[triangle[1]],
                &points[triangle[2]],
                &points[point],
                Sign::Positive,
            )?;
            if !matches!(
                location,
                TriangleLocation::Outside | TriangleLocation::Degenerate
            ) {
                located = Some((triangle_index, location));
                break;
            }
        }
    }

    let Some((triangle_index, location)) = located else {
        return Err(Error::InvalidInput {
            reason: "point lies outside its convex-hull triangulation",
        });
    };
    match location {
        TriangleLocation::Inside => {
            let [a, b, c] = triangles[triangle_index];
            let replacement = [
                make_oriented(evaluator, points, [a, b, point])?,
                make_oriented(evaluator, points, [b, c, point])?,
                make_oriented(evaluator, points, [c, a, point])?,
            ];
            if let Some(topology) = topology {
                topology.replace_point_region(triangles, &[triangle_index], &replacement, None)?;
            } else {
                reserve_more(triangles, 2, "split triangle interior")?;
                triangles[triangle_index] = replacement[0];
                triangles.extend_from_slice(&replacement[1..]);
            }
            Ok(())
        }
        TriangleLocation::OnEdge => split_edge(
            evaluator,
            points,
            triangles,
            triangle_index,
            point,
            topology,
        ),
        TriangleLocation::OnVertex => Err(Error::InvalidInput {
            reason: "unique point coincides with a triangulation vertex",
        }),
        TriangleLocation::Degenerate => Err(Error::InvalidInput {
            reason: "topological point insertion reached a degenerate triangle",
        }),
        TriangleLocation::Outside => Err(Error::InvalidInput {
            reason: "point lies outside its convex-hull triangulation",
        }),
    }
}

/// Split the one or two faces sharing the edge containing the site. Preserve positive winding and update any retained adjacency.
fn split_edge(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &mut Vec<Triangle>,
    triangle_index: usize,
    point: usize,
    topology: &mut Option<TriangleTopology>,
) -> Result<()> {
    let triangle = triangles[triangle_index];
    let mut edge = None;
    for candidate in [
        (triangle[0], triangle[1]),
        (triangle[1], triangle[2]),
        (triangle[2], triangle[0]),
    ] {
        if predicates::point_on_segment(
            evaluator,
            &points[candidate.0],
            &points[candidate.1],
            &points[point],
        )? {
            edge = Some(candidate);
            break;
        }
    }
    let edge = edge.ok_or(Error::InvalidInput {
        reason: "edge point was not on a triangulation edge",
    })?;

    let mut incident = [triangle_index, usize::MAX];
    let mut incident_len = 1;
    if let Some(retained) = topology.as_ref() {
        if let Some(neighbor) =
            retained.neighbor_across_vertices(triangles, triangle_index, edge.0, edge.1)?
        {
            incident[1] = neighbor;
            incident_len = 2;
            incident[..incident_len].sort_unstable();
        }
    } else {
        incident_len = 0;
        for (index, triangle) in triangles.iter().enumerate() {
            if triangle.contains(&edge.0) && triangle.contains(&edge.1) {
                if incident_len == incident.len() {
                    return Err(Error::InvalidInput {
                        reason: "triangulation edge has invalid incidence",
                    });
                }
                incident[incident_len] = index;
                incident_len += 1;
            }
        }
    }
    if incident_len == 0 || !incident[..incident_len].contains(&triangle_index) {
        return Err(Error::InvalidInput {
            reason: "triangulation edge has invalid incidence",
        });
    }

    let mut first = [[0; 3]; 2];
    let mut second = [[0; 3]; 2];
    for (position, &index) in incident[..incident_len].iter().enumerate() {
        let source = triangles[index];
        let opposite = source
            .into_iter()
            .find(|vertex| *vertex != edge.0 && *vertex != edge.1)
            .ok_or(Error::InvalidInput {
                reason: "triangulation edge has no opposite vertex",
            })?;
        first[position] = make_oriented(evaluator, points, [edge.0, point, opposite])?;
        second[position] = make_oriented(evaluator, points, [point, edge.1, opposite])?;
    }

    if let Some(retained) = topology {
        let mut replacement = [[0; 3]; 4];
        replacement[..incident_len].copy_from_slice(&first[..incident_len]);
        replacement[incident_len..incident_len * 2].copy_from_slice(&second[..incident_len]);
        retained.replace_point_region(
            triangles,
            &incident[..incident_len],
            &replacement[..incident_len * 2],
            Some((edge.0, edge.1, point)),
        )?;
    } else {
        reserve_more(triangles, incident_len, "split triangle edge")?;
        for (position, &index) in incident[..incident_len].iter().enumerate() {
            triangles[index] = first[position];
        }
        triangles.extend_from_slice(&second[..incident_len]);
    }
    Ok(())
}

/// Insertion and seed-schedule fixtures with complete adjacency and hull checks.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::TriangulationContext;
    use crate::types::Real;

    /// Create an exact planar fixture from two integers.
    fn p(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Insert into an existing neighbor table and compare it element-for-element with a fresh build.
    fn insert_with_retained_adjacency(
        evaluator: &PredicateEvaluator,
        points: &[Point2],
        mut triangles: Vec<Triangle>,
        point: usize,
    ) -> Vec<Triangle> {
        let mut topology = Some(TriangleTopology::new(&triangles, points.len()).unwrap());
        insert_point(evaluator, points, &mut triangles, point, &mut topology).unwrap();
        assert_eq!(
            topology
                .expect("retained topology remains initialized")
                .neighbors(),
            triangle_neighbors(&triangles).unwrap(),
        );
        triangles
    }

    /// With no retained topology the face buffer can still need growth,
    /// particularly when inserting free sites into an Earcut polygon.
    /// Neither a face nor either owner of a shared side may be overwritten
    /// if the additional faces do not fit.
    #[test]
    fn unretained_split_reserves_before_writing() {
        use crate::test_allocation::try_refuse;
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            for (point, expected, faces) in [
                (
                    p(3, 1),
                    "split triangle interior",
                    vec![[0, 1, 4], [0, 2, 3], [1, 2, 4], [2, 0, 4]],
                ),
                (
                    p(2, 2),
                    "split triangle edge",
                    vec![[2, 4, 1], [2, 3, 4], [4, 0, 1], [4, 3, 0]],
                ),
            ] {
                let points = [p(0, 0), p(4, 0), p(4, 4), p(0, 4), point];
                let original = [[0, 1, 2], [0, 2, 3]];
                let mut triangles = original.to_vec();
                let mut topology = None;
                let (result, refused) = try_refuse(None, 0, || {
                    insert_point(&evaluator, &points, &mut triangles, 4, &mut topology)
                });
                assert!(refused.is_some());
                assert!(
                    matches!(result,Err(Error::ReservationFailed{operation,..}) if operation==expected),
                    "{result:?}"
                );
                assert_eq!(triangles, original);
                assert!(topology.is_none());
                insert_point(&evaluator, &points, &mut triangles, 4, &mut topology).unwrap();
                assert_eq!(triangles, faces);
            }
        }
    }

    /// Compare retained neighbors after splitting an interior face, a boundary edge and a shared edge under both policies.
    #[test]
    fn retained_adjacency_matches_complete_rebuild_for_every_point_split() {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);

            let interior = [p(0, 0), p(8, 0), p(0, 8), p(1, 1)];
            let interior_triangles =
                insert_with_retained_adjacency(&evaluator, &interior, vec![[0, 1, 2]], 3);
            assert_eq!(interior_triangles.len(), 3);

            let boundary = [p(0, 0), p(8, 0), p(0, 8), p(4, 0)];
            let boundary_triangles =
                insert_with_retained_adjacency(&evaluator, &boundary, vec![[0, 1, 2]], 3);
            assert_eq!(boundary_triangles.len(), 2);

            let shared_edge = [p(0, 0), p(8, 0), p(8, 8), p(0, 8), p(4, 4)];
            let shared_triangles = insert_with_retained_adjacency(
                &evaluator,
                &shared_edge,
                vec![[0, 1, 2], [0, 2, 3]],
                4,
            );
            assert_eq!(shared_triangles.len(), 4);
            assert!(
                crate::cdt_validate::triangulates_convex_hull(
                    &evaluator,
                    &shared_edge,
                    &shared_triangles,
                )
                .unwrap()
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified,
            );
        }
    }

    /// Verify retained adjacency, complete hull coverage and certified predicates on a larger point set.
    #[test]
    fn retained_point_set_topology_matches_complete_adjacency() {
        let points = vec![
            p(0, 0),
            p(64, 0),
            p(0, 64),
            p(1, 1),
            p(8, 0),
            p(0, 8),
            p(8, 8),
            p(16, 4),
            p(4, 16),
            p(16, 16),
            p(24, 8),
            p(8, 24),
            p(24, 24),
            p(32, 4),
            p(4, 32),
            p(32, 16),
            p(16, 32),
            p(32, 24),
            p(24, 32),
            p(40, 8),
            p(8, 40),
            p(40, 16),
            p(16, 40),
            p(40, 20),
            p(20, 40),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let evaluator = PredicateEvaluator::new(&context);
            let triangulation = triangulate_point_set(&evaluator, &points).unwrap();
            let topology = triangulation
                .topology
                .expect("the nontrivial point set retains its checked topology");

            assert_eq!(
                topology.neighbors(),
                triangle_neighbors(&triangulation.triangles).unwrap(),
            );
            assert!(
                crate::cdt_validate::triangulates_convex_hull(
                    &evaluator,
                    &points,
                    &triangulation.triangles,
                )
                .unwrap(),
            );
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified,
            );
        }
    }

    /// Verify that both seed orientations yield certified hull coverage with interior and edge sites.
    #[test]
    fn enclosing_prefix_triangle_is_a_complete_exact_schedule() {
        for points in [
            [p(0, 0), p(6, 0), p(0, 6), p(1, 1), p(3, 0), p(0, 3)],
            [p(0, 0), p(0, 6), p(6, 0), p(3, 0), p(1, 1), p(0, 3)],
        ] {
            for policy in [
                hyperlimit::PredicatePolicy::STRICT,
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
            ] {
                let context = TriangulationContext::new(policy);
                let evaluator = PredicateEvaluator::new(&context);
                let triangulation = triangulate_from_enclosing_prefix_triangle(&evaluator, &points)
                    .unwrap()
                    .expect("the prefix triangle exactly encloses every other point");

                assert!(
                    crate::cdt_validate::triangulates_convex_hull(
                        &evaluator,
                        &points,
                        &triangulation.triangles,
                    )
                    .unwrap()
                );
                assert_eq!(
                    evaluator.finish(()).certainty,
                    crate::TriangulationCertainty::Certified
                );
            }
        }
    }

    /// Require a site outside the prefix to trigger full hull discovery and two output faces.
    #[test]
    fn nonenclosing_prefix_declines_to_general_hull_discovery() {
        let points = [p(0, 0), p(1, 0), p(0, 1), p(2, 2)];
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);

        assert_eq!(
            triangulate_from_enclosing_prefix_triangle(&evaluator, &points)
                .unwrap()
                .map(|triangulation| triangulation.triangles),
            None,
        );
        assert_eq!(
            triangulate_point_set(&evaluator, &points)
                .unwrap()
                .triangles
                .len(),
            2,
        );
    }

    /// Recover a valid two-face triangulation when the first three sites are collinear.
    #[test]
    fn degenerate_prefix_declines_to_general_hull_discovery() {
        let points = [p(0, 0), p(1, 0), p(2, 0), p(0, 1)];
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);

        assert_eq!(
            triangulate_from_enclosing_prefix_triangle(&evaluator, &points)
                .unwrap()
                .map(|triangulation| triangulation.triangles),
            None,
        );
        assert_eq!(
            triangulate_point_set(&evaluator, &points)
                .unwrap()
                .triangles
                .len(),
            2,
        );
    }
}
