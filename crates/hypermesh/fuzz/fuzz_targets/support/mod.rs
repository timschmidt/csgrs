//! Deterministic fixtures and assertions shared by the Hypermesh fuzz binaries.
//! Mesh generators operate on small integer inputs. Individual targets choose
//! which geometry, provenance and policy properties to assert.
#![allow(dead_code)]

use std::collections::BTreeMap;

use hypermesh::{
    BooleanMeshBatch, BooleanMeshResult, BooleanOp, MeshCertainty, MeshContext, MeshOutcome,
    Point3, PredicatePolicy, Real, Triangle, TriangleMesh, boolean_mesh_closure_evidence,
};
use hyperreal::{Rational, StructuralKind};

/// Policy used by the approximate-terminal campaigns, including their validation predicates.
pub const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Require a certified operation receipt before taking a value from an
/// exact fixture. Inherited construction evidence needs a separate check.
pub fn certified<T>(outcome: MeshOutcome<T>) -> T {
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    outcome.value
}

/// Sequential byte decoder with deterministic zero padding at end of input.
pub struct Bytes<'a> {
    /// Borrowed fuzzer input, consumed in its original order.
    data: &'a [u8],
    /// Position for the next read, saturating at the largest representable index.
    offset: usize,
}

/// Decode in order with no wraparound or implicit restart.
impl<'a> Bytes<'a> {
    /// Start at the first byte of the supplied input.
    pub const fn new(data: &'a [u8]) -> Self {
        Self { data, offset: 0 }
    }

    /// Read one byte and advance. Reads past the end return zero.
    pub fn next(&mut self) -> u8 {
        let value = self.data.get(self.offset).copied().unwrap_or(0);
        self.offset = self.offset.saturating_add(1);
        value
    }

    /// Map a byte into the inclusive symmetric range for magnitudes up to 127.
    /// For larger magnitudes the modulus saturates at 255, yielding values from
    /// `-magnitude` through `254 - magnitude`.
    pub fn bounded_i64(&mut self, magnitude: u8) -> i64 {
        i64::from(self.next() % (magnitude.saturating_mul(2).saturating_add(1)))
            - i64::from(magnitude)
    }

    /// Map a byte into `1..=maximum`. A zero maximum panics at the remainder.
    pub fn positive_i64(&mut self, maximum: u8) -> i64 {
        i64::from(self.next() % maximum) + 1
    }
}

/// Embed an integer exactly for use in fixture coordinates or arithmetic.
pub fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct eight scalar representations and assert their structural tags in order.
/// A change to the chosen expressions’ classifications fails the fixture.
pub fn representative_hyperreal_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).unwrap()),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().unwrap(),
        Real::new(Rational::new(3)).ln().unwrap(),
        Real::new(Rational::fraction(1, 5).unwrap()).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    let expected = [
        StructuralKind::ExactRational,
        StructuralKind::PiLike,
        StructuralKind::ExpLike,
        StructuralKind::SqrtLike,
        StructuralKind::LogLike,
        StructuralKind::TrigExact,
        StructuralKind::ProductConstant,
        StructuralKind::ComputableOpaque,
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        expected,
    );
    values
}

/// Construct a point from three exact integer coordinates.
pub fn p(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Select union, intersection, left difference or symmetric difference from the low two bits.
pub fn operation(value: u8) -> BooleanOp {
    match value % 4 {
        0 => BooleanOp::Union,
        1 => BooleanOp::Intersection,
        2 => BooleanOp::Difference,
        _ => BooleanOp::SymmetricDifference,
    }
}

/// Triangulate six outward box faces from strictly ordered integer corners.
/// The fixture assumes the caller supplies positive extents along all three axes.
pub fn box_mesh(min: [i64; 3], max: [i64; 3]) -> TriangleMesh {
    box_from_coordinates(|axis, high| r(if high { max[axis] } else { min[axis] }))
}

/// Construct the eight corners and twelve outward triangles of an axis-aligned
/// box. Ask for low or high x, y and z independently at each corner so symbolic
/// generators retain their authored coordinate expressions and evaluation order.
/// The callback must return consistent, strictly ordered endpoints per axis.
/// The constructor uses them directly without testing separation.
pub fn box_from_coordinates(coordinate: impl Fn(usize, bool) -> Real) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            Point3::new(
                coordinate(0, false),
                coordinate(1, false),
                coordinate(2, false),
            ),
            Point3::new(
                coordinate(0, true),
                coordinate(1, false),
                coordinate(2, false),
            ),
            Point3::new(
                coordinate(0, true),
                coordinate(1, true),
                coordinate(2, false),
            ),
            Point3::new(
                coordinate(0, false),
                coordinate(1, true),
                coordinate(2, false),
            ),
            Point3::new(
                coordinate(0, false),
                coordinate(1, false),
                coordinate(2, true),
            ),
            Point3::new(
                coordinate(0, true),
                coordinate(1, false),
                coordinate(2, true),
            ),
            Point3::new(
                coordinate(0, true),
                coordinate(1, true),
                coordinate(2, true),
            ),
            Point3::new(
                coordinate(0, false),
                coordinate(1, true),
                coordinate(2, true),
            ),
        ],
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
        ],
    )
}

/// Build an outward-wound right tetrahedron with three positive axial extents.
/// The origin plus each extent must fit in an i64.
pub fn tetrahedron(origin: [i64; 3], extent: [i64; 3]) -> TriangleMesh {
    let [x, y, z] = origin;
    TriangleMesh::new(
        vec![
            p(x, y, z),
            p(x + extent[0], y, z),
            p(x, y + extent[1], z),
            p(x, y, z + extent[2]),
        ],
        vec![
            Triangle::new(0, 2, 1),
            Triangle::new(0, 1, 3),
            Triangle::new(0, 3, 2),
            Triangle::new(1, 2, 3),
        ],
    )
}

/// Join the six axial tips around the center into eight outward triangles.
/// Radii must be positive and center coordinates plus or minus radii must fit in i64.
pub fn octahedron(center: [i64; 3], radius: [i64; 3]) -> TriangleMesh {
    let [x, y, z] = center;
    TriangleMesh::new(
        vec![
            p(x + radius[0], y, z),
            p(x - radius[0], y, z),
            p(x, y + radius[1], z),
            p(x, y - radius[1], z),
            p(x, y, z + radius[2]),
            p(x, y, z - radius[2]),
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

/// Decode a box, tetrahedron or octahedron with origin in −5..=5 per axis
/// and lengths in 1..=4. Rotate the triangle list by a final byte.
pub fn convex_mesh(bytes: &mut Bytes<'_>) -> TriangleMesh {
    let kind = bytes.next() % 3;
    let origin = [
        bytes.bounded_i64(5),
        bytes.bounded_i64(5),
        bytes.bounded_i64(5),
    ];
    let extent = [
        bytes.positive_i64(4),
        bytes.positive_i64(4),
        bytes.positive_i64(4),
    ];
    let mesh = match kind {
        0 => box_mesh(
            origin,
            [
                origin[0] + extent[0],
                origin[1] + extent[1],
                origin[2] + extent[2],
            ],
        ),
        1 => tetrahedron(origin, extent),
        _ => octahedron(origin, extent),
    };
    if !mesh.triangles.is_empty() {
        let mut triangles = mesh.triangles.to_vec();
        let triangle_count = triangles.len();
        triangles.rotate_left(usize::from(bytes.next()) % triangle_count);
        return TriangleMesh::new(mesh.positions.to_vec(), triangles);
    }
    mesh
}

/// Concatenate fixture positions and rebase triangle indices without welding.
/// Assumes valid indices and representable aggregate vector sizes. The new
/// mesh carries only the assembled positions and triangles.
pub fn combine_meshes(meshes: &[TriangleMesh]) -> TriangleMesh {
    let position_count = meshes.iter().map(|mesh| mesh.positions.len()).sum();
    let triangle_count = meshes.iter().map(|mesh| mesh.triangles.len()).sum();
    let mut positions = Vec::with_capacity(position_count);
    let mut triangles = Vec::with_capacity(triangle_count);
    for mesh in meshes {
        let base = positions.len();
        positions.extend(mesh.positions.iter().cloned());
        triangles.extend(mesh.triangles.iter().map(|triangle| {
            Triangle::new(base + triangle.v0, base + triangle.v1, base + triangle.v2)
        }));
    }
    TriangleMesh::new(positions, triangles)
}

/// Split each oriented triangle into four, sharing an exact midpoint per
/// unordered index pair. Requires valid indices and room for four faces per
/// input triangle. Reconstructs geometry from positions and triangle indices.
pub fn subdivide_once(mesh: TriangleMesh) -> TriangleMesh {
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
                    ((&left.x + &right.x) / &two).expect("two is nonzero"),
                    ((&left.y + &right.y) / &two).expect("two is nonzero"),
                    ((&left.z + &right.z) / &two).expect("two is nonzero"),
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
    TriangleMesh::new(positions, triangles)
}

/// Sum oriented origin-based tetrahedral determinants. For a closed outward
/// triangle surface this gives six times its signed volume. Indices must
/// refer to the supplied batch vertex array.
pub fn signed_volume_numerator(vertices: &[Point3], result: &BooleanMeshResult) -> Real {
    let mut volume = Real::zero();
    for triangle in &result.triangles {
        let v0 = &vertices[triangle[0] as usize];
        let v1 = &vertices[triangle[1] as usize];
        let v2 = &vertices[triangle[2] as usize];
        volume += &v0.x * &((&v1.y * &v2.z) - (&v1.z * &v2.y))
            + &v0.y * &((&v1.z * &v2.x) - (&v1.x * &v2.z))
            + &v0.z * &((&v1.x * &v2.y) - (&v1.y * &v2.x));
    }
    volume
}

/// Assert batch validity, unit source orientation signs, absence of boundary
/// edges and unique nondegenerate triangles in each result. The final mesh
/// check uses the campaign policy and discards the successful receipt.
pub fn validate_batch(batch: &BooleanMeshBatch) {
    batch.validate().unwrap();
    for result in batch.results.iter() {
        assert!(
            result
                .sources
                .iter()
                .all(|source| matches!(source.orientation, -1 | 1))
        );
        assert!(boolean_mesh_closure_evidence(result).has_no_boundary());
        let mesh = TriangleMesh::new(
            batch.vertices.to_vec(),
            result
                .triangles
                .iter()
                .map(|triangle| {
                    Triangle::new(
                        triangle[0] as usize,
                        triangle[1] as usize,
                        triangle[2] as usize,
                    )
                })
                .collect(),
        );
        assert!(
            mesh.has_unique_nondegenerate_triangles(&CONTEXT)
                .unwrap()
                .into_value()
        );
    }
}
