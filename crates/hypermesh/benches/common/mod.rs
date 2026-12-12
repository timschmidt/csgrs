//! Exact mesh and coordinate fixtures shared by the benchmark targets.

use hypermesh::{MeshCertainty, MeshOutcome, Point3, Real, Triangle, TriangleMesh};
use std::collections::BTreeMap;

/// Extract a completed geometry result only after checking its measured certainty.
pub fn certified<T>(outcome: MeshOutcome<T>) -> T {
    assert_eq!(
        outcome.certainty,
        MeshCertainty::Certified,
        "benchmark requires certified geometry"
    );
    outcome.value
}

/// A successful 512-bit terminal classification cannot enter a certified workload.
#[test]
#[should_panic(expected = "benchmark requires certified geometry")]
fn qualified_geometry_is_rejected_before_measurement() {
    certified(MeshOutcome {
        value: (),
        certainty: MeshCertainty::Approximate512Consumed,
    });
}

/// Lift an integer exactly.
pub fn r(value: i32) -> Real {
    value.into()
}

/// Form an exact ratio. A zero denominator violates the fixture precondition.
pub fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).expect("benchmark denominator is nonzero")
}

/// Store the three supplied exact coordinates in xyz order.
pub fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Index two outward-facing triangles on each face of the eight-corner cube.
fn cube_triangles() -> Vec<Triangle> {
    vec![
        Triangle::new(4, 5, 6),
        Triangle::new(4, 6, 7),
        Triangle::new(0, 3, 2),
        Triangle::new(0, 2, 1),
        Triangle::new(1, 2, 6),
        Triangle::new(1, 6, 5),
        Triangle::new(0, 4, 7),
        Triangle::new(0, 7, 3),
        Triangle::new(3, 7, 6),
        Triangle::new(3, 6, 2),
        Triangle::new(0, 1, 5),
        Triangle::new(0, 5, 4),
    ]
}

/// Build a cube centered at the supplied position with positive half extent.
pub fn cube(center: [Real; 3], half_extent: Real) -> TriangleMesh {
    let min = [
        &center[0] - &half_extent,
        &center[1] - &half_extent,
        &center[2] - &half_extent,
    ];
    let max = [
        &center[0] + &half_extent,
        &center[1] + &half_extent,
        &center[2] + &half_extent,
    ];
    TriangleMesh::new(
        vec![
            p(min[0].clone(), min[1].clone(), min[2].clone()),
            p(max[0].clone(), min[1].clone(), min[2].clone()),
            p(max[0].clone(), max[1].clone(), min[2].clone()),
            p(min[0].clone(), max[1].clone(), min[2].clone()),
            p(min[0].clone(), min[1].clone(), max[2].clone()),
            p(max[0].clone(), min[1].clone(), max[2].clone()),
            p(max[0].clone(), max[1].clone(), max[2].clone()),
            p(min[0].clone(), max[1].clone(), max[2].clone()),
        ],
        cube_triangles(),
    )
}

/// Place six vertices at the positive radius along both directions of the three axes.
pub fn octahedron(center: [Real; 3], radius: Real) -> TriangleMesh {
    let [cx, cy, cz] = center;
    TriangleMesh::new(
        vec![
            p(&cx + &radius, cy.clone(), cz.clone()),
            p(&cx - &radius, cy.clone(), cz.clone()),
            p(cx.clone(), &cy + &radius, cz.clone()),
            p(cx.clone(), &cy - &radius, cz.clone()),
            p(cx.clone(), cy.clone(), &cz + &radius),
            p(cx, cy, &cz - &radius),
        ],
        vec![
            Triangle::new(0, 2, 4),
            Triangle::new(2, 1, 4),
            Triangle::new(1, 3, 4),
            Triangle::new(3, 0, 4),
            Triangle::new(2, 0, 5),
            Triangle::new(1, 2, 5),
            Triangle::new(3, 1, 5),
            Triangle::new(0, 3, 5),
        ],
    )
}

/// Return overlapping side-two cubes displaced by one half along each axis.
pub fn cube_pair() -> [TriangleMesh; 2] {
    [
        cube([r(0), r(0), r(0)], r(1)),
        cube([q(1, 2), q(1, 2), q(1, 2)], r(1)),
    ]
}

/// Split each input triangle into four per level, sharing the exact midpoint of each indexed edge.
pub fn subdivide_triangles(mut mesh: TriangleMesh, levels: usize) -> TriangleMesh {
    for _ in 0..levels {
        let mut positions = mesh.positions.to_vec();
        let mut edge_midpoints = BTreeMap::new();
        let mut triangles = Vec::with_capacity(mesh.triangles.len() * 4);
        for triangle in mesh.triangles.iter() {
            let [a, b, c] = triangle.indices();
            let mut midpoint = |left: usize, right: usize| {
                let key = (left.min(right), left.max(right));
                *edge_midpoints.entry(key).or_insert_with(|| {
                    let left = &positions[left];
                    let right = &positions[right];
                    let two = r(2);
                    let point = Point3::new(
                        ((&left.x + &right.x) / &two).expect("nonzero midpoint divisor"),
                        ((&left.y + &right.y) / &two).expect("nonzero midpoint divisor"),
                        ((&left.z + &right.z) / &two).expect("nonzero midpoint divisor"),
                    );
                    let index = positions.len();
                    positions.push(point);
                    index
                })
            };
            let ab = midpoint(a, b);
            let bc = midpoint(b, c);
            let ca = midpoint(c, a);
            triangles.extend([
                Triangle::new(a, ab, ca),
                Triangle::new(ab, b, bc),
                Triangle::new(ca, bc, c),
                Triangle::new(ab, bc, ca),
            ]);
        }
        mesh = TriangleMesh::new(positions, triangles);
    }
    mesh
}

/// Refine both overlapping cubes by the requested number of midpoint subdivisions.
pub fn subdivided_cube_pair(levels: usize) -> [TriangleMesh; 2] {
    let [left, right] = cube_pair();
    [
        subdivide_triangles(left, levels),
        subdivide_triangles(right, levels),
    ]
}

/// Return concentric cubes of side lengths four and two, outer first.
pub fn nested_cube_pair() -> [TriangleMesh; 2] {
    [
        cube([r(0), r(0), r(0)], r(2)),
        cube([r(0), r(0), r(0)], r(1)),
    ]
}

/// Return two radius-three octahedra whose centers differ by (1,1,1).
pub fn octahedron_pair() -> [TriangleMesh; 2] {
    [
        octahedron([r(0), r(0), r(0)], r(3)),
        octahedron([r(1), r(1), r(1)], r(3)),
    ]
}

/// Place five disjoint side-two tools along the x axis inside a side-sixteen cube.
pub fn nested_tool_cubes() -> Vec<TriangleMesh> {
    let mut meshes = Vec::with_capacity(6);
    meshes.push(cube([r(0), r(0), r(0)], r(8)));
    for x in [-6, -3, 0, 3, 6] {
        meshes.push(cube([r(x), r(0), r(0)], r(1)));
    }
    meshes
}
