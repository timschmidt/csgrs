//! Oriented boundary comparison for Boolean results of rational polyhedra.
//! Plane directions are normalized exactly, allowing comparisons across
//! operand orders, vertex arenas and different coplanar triangulations.

use std::collections::HashMap;

use hypermesh::{BooleanMeshBatch, BooleanMeshResult, Point3};
use hyperreal::Rational;

use crate::planar_edges::PlanarEdges;

/// Signed boundary differences grouped by unoriented rational plane normal.
/// The accumulator for each direction uses full endpoints to separate parallel planes.
#[derive(Default)]
struct FaceDifferences {
    /// Divide each normal by its first nonzero component so both windings use the same key.
    directions: HashMap<[Rational; 3], PlanarEdges>,
}

/// Compare the two finite oriented face chains by subtracting their
/// projected boundaries on each supporting plane.
impl FaceDifferences {
    /// Add a structurally checked row. This fixture requires nondegenerate
    /// triangles and exactly rational world coordinates throughout.
    fn add(&mut self, points: &[Point3], row: &BooleanMeshResult, weight: i64) {
        let coords: Vec<_> = points
            .iter()
            .map(|p| {
                [&p.x, &p.y, &p.z].map(|v| v.exact_rational().expect("rational fixture vertex"))
            })
            .collect();
        for triangle in &row.triangles {
            let [a, b, c] = triangle.map(|i| &points[i as usize]);
            let normal = (b - a)
                .cross(&(c - a))
                .0
                .map(|v| v.exact_rational().expect("rational triangle normal"));
            let axis = normal
                .iter()
                .position(|v| !v.is_zero())
                .expect("validated nondegenerate triangle");
            let direction = normal.each_ref().map(|v| {
                v.checked_div(&normal[axis])
                    .expect("nonzero normal component")
            });
            let plane = self.directions.entry(direction).or_default();
            let [a, b, c] = triangle.map(|i| &coords[i as usize]);
            for (start, end) in [(a, b), (b, c), (c, a)] {
                plane.add_edge(axis, start, end, weight);
            }
        }
    }
}

/// Compare two selected sets, optionally taking the complement of the right
/// operand. Complementation flips both the exterior truth and all windings.
/// Each directed edge check applies to the exact plane carrying its face.
/// Requires valid row and vertex indices, rational vertices throughout
/// both arenas, and nondegenerate faces. Invalid fixtures can panic.
/// Source identifiers and triangle order do not participate.
pub(super) fn matches(
    left: &BooleanMeshBatch,
    li: usize,
    right: &BooleanMeshBatch,
    ri: usize,
    complement: bool,
) -> bool {
    let lhs = &left.results[li];
    let rhs = &right.results[ri];
    if lhs.exterior_inside != (rhs.exterior_inside ^ complement) {
        return false;
    }
    let mut difference = FaceDifferences::default();
    difference.add(&left.vertices, lhs, 1);
    difference.add(&right.vertices, rhs, if complement { 1 } else { -1 });
    difference.directions.values().all(PlanarEdges::is_balanced)
}
