//! Criterion probes for plane classification and convex triangles. Inputs
//! are exact integers. Timing a returned outcome does not verify its certainty.

use criterion::Criterion;
use exactcore_hyper_comparison::{plane3_relation, triangle3_relation};
use hyperlattice::HomogeneousPoint3;
use hypermesh::{
    ConvexPolygon, MeshContext, Plane, Point3, PredicatePolicy, Real, convex_triangle,
    intersect_polygons,
};

/// Permit the −512 terminal during construction and subsequent mesh operations.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Shared timing and retained-fixture setup.
mod support;
use support::pair;

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hypermesh";

/// Lift a fixed integer coordinate exactly.
fn r(value: i64) -> Real {
    value.into()
}

/// Build an exact point for the retained geometry or a timed query.
fn p(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Embed a finite Cartesian point with unit homogeneous weight.
fn h(point: &Point3) -> HomogeneousPoint3 {
    HomogeneousPoint3::new(
        point.x.clone(),
        point.y.clone(),
        point.z.clone(),
        Real::one(),
    )
}

/// Construct a fixed nondegenerate convex triangle with the supplied index.
/// Panic on failure and retain the polygon without the construction receipt.
fn triangle(points: [[i64; 3]; 3], index: isize) -> ConvexPolygon {
    convex_triangle(
        &CONTEXT,
        &p(points[0][0], points[0][1], points[0][2]),
        &p(points[1][0], points[1][1], points[1][2]),
        &p(points[2][0], points[2][1], points[2][2]),
        0,
        index,
    )
    .unwrap()
    .into_value()
}

/// Measure a coplanar point, closed and strict membership, a vertex and
/// a transverse triangle pair. The vertex case builds its projective query
/// and combines two membership tests within each iteration.
fn mesh_benchmarks(criterion: &mut Criterion) {
    let base_points = [[0, 0, 0], [13, 2, 0], [3, 17, 0]];
    let base = triangle(base_points, 0);
    let query = p(4, 4, 0);
    let projective_query = h(&query);
    let point_coordinates = [0, 0, 0, 13, 2, 0, 3, 17, 0, 4, 4, 0, 0, 0, 0, 0, 0, 0];
    let plane = Plane::from_points(&p(0, 0, 0), &p(13, 2, 0), &p(3, 17, 0));

    pair(
        criterion,
        "mesh.plane_point_classification",
        || plane3_relation(1, &point_coordinates),
        || hypermesh::classify_point(&CONTEXT, &query, &plane),
    );
    pair(
        criterion,
        "mesh.triangle_contains_point",
        || triangle3_relation(1, &point_coordinates),
        || base.contains_point(&CONTEXT, &projective_query),
    );
    pair(
        criterion,
        "mesh.triangle_contains_point_strictly",
        || triangle3_relation(3, &point_coordinates),
        || base.contains_point_strictly(&CONTEXT, &projective_query),
    );
    pair(
        criterion,
        "mesh.triangle_boundary_point",
        || {
            triangle3_relation(
                2,
                &[0, 0, 0, 13, 2, 0, 3, 17, 0, 13, 2, 0, 0, 0, 0, 0, 0, 0],
            )
        },
        || {
            let endpoint = h(&p(13, 2, 0));
            let closed = base
                .contains_point(&CONTEXT, &endpoint)
                .unwrap()
                .into_value();
            let strict = base
                .contains_point_strictly(&CONTEXT, &endpoint)
                .unwrap()
                .into_value();
            closed && !strict
        },
    );

    let other_points = [[4, 4, -7], [4, 4, 7], [9, 4, 0]];
    let other = triangle(other_points, 1);
    let intersection_coordinates = [0, 0, 0, 13, 2, 0, 3, 17, 0, 4, 4, -7, 4, 4, 7, 9, 4, 0];
    pair(
        criterion,
        "mesh.triangle_triangle_intersection",
        || triangle3_relation(6, &intersection_coordinates),
        || intersect_polygons(&CONTEXT, &base, &other, 1),
    );
}

/// Configure Criterion from the command line and register the mesh fixtures.
pub fn benches() {
    let mut criterion: Criterion<_> = Criterion::default().configure_from_args();
    mesh_benchmarks(&mut criterion);
}

/// Execute this target and emit Criterion's final summary with the same CLI options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
