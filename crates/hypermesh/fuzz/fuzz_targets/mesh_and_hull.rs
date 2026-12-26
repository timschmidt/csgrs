//! Require exact soup and hull outcomes on small integer fixtures. Independently
//! check supporting half-spaces, shell multiplicity, and GPU rows and indices.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 24]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

/// Shared policy and outward-oriented tetrahedron constructor.
mod support;

use hypermesh::{
    ExactGpuVertex, GpuMeshError, HypermeshError, MeshCertainty, MeshOutcome, Point3, Real,
    Triangle, TriangleMesh, approximate_gpu_mesh_f32, approximate_gpu_mesh_f64,
    approximate_interleaved_gpu_mesh_f32, approximate_interleaved_gpu_mesh_f64, convex_hull,
    convex_hull_with_coplanar_groups, convex_hull_with_retained_facts, polygon_soup,
};
use support::CONTEXT;

/// Embed the fixture's integer x, y and z without approximation.
fn point([x, y, z]: [i32; 3]) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// All geometric decisions for these bounded integer inputs must complete exactly.
fn certified<T>(outcome: MeshOutcome<T>) -> T {
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    outcome.value
}

/// Subtract integer points or vectors in the fixture's bounded coordinate frame.
fn difference(a: [i32; 3], b: [i32; 3]) -> [i32; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

/// Integer cross product. Every geometric vector here has components of
/// magnitude at most eight, so each component fits in [-128,128].
fn cross(a: [i32; 3], b: [i32; 3]) -> [i32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Dot a bounded integer normal with a displacement or the fixed test ray.
/// Even the largest ray component times 128 fits in i32.
fn dot(a: [i32; 3], b: [i32; 3]) -> i32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Classify the single extra triangle on an otherwise closed tetrahedron.
/// After index and area checks, each edge through a new geometric vertex
/// has a single use. Edges between original vertices are already paired.
fn extra_face_error(coordinates: &[[i32; 3]], indices: [usize; 3]) -> HypermeshError {
    if let Some(index) = indices.into_iter().find(|&i| i >= coordinates.len()) {
        return HypermeshError::VertexIndexOutOfBounds {
            index,
            vertex_count: coordinates.len(),
        };
    }
    let [a, b, c] = indices.map(|i| coordinates[i]);
    if cross(difference(b, a), difference(c, a)) == [0; 3] {
        return HypermeshError::DegenerateTriangle {
            mesh_index: 0,
            triangle_index: 4,
        };
    }
    if [a, b, c].iter().any(|p| !coordinates[..4].contains(p)) {
        HypermeshError::OpenInput {
            mesh_index: 0,
            boundary_edges: 2,
        }
    } else {
        HypermeshError::NonPwnInput {
            mesh_index: 0,
            unbalanced_edges: 3,
        }
    }
}

/// Mutate a side-three tetrahedron. An unused point can extend its initial
/// soup bounds, while recomputing bounds from face vertices recovers the seed.
fn check_soup(data: &[u8; 24]) {
    let mesh = support::tetrahedron([0; 3], [3; 3]);
    let mut coordinates = vec![[0; 3], [3, 0, 0], [0, 3, 0], [0, 0, 3]];
    if data[0] & 1 != 0 {
        coordinates.push([data[1], data[2], data[3]].map(|n| i32::from(n % 7) - 3));
    }
    let mut triangles = mesh.triangles.to_vec();
    let defect = if data[0] & 2 != 0 {
        let indices = [data[4], data[5], data[6]].map(|n| usize::from(n % 7));
        triangles.push(Triangle::new(indices[0], indices[1], indices[2]));
        Some(extra_face_error(&coordinates, indices))
    } else {
        None
    };
    let mesh = TriangleMesh::new(coordinates.iter().copied().map(point).collect(), triangles);
    let result = polygon_soup(&CONTEXT, &[mesh.as_ref()]);
    if let Some(expected) = defect {
        assert_eq!(result.unwrap_err(), expected);
        return;
    }
    let mut soup = certified(result.unwrap());
    assert_eq!(soup.num_meshes, 1);
    assert_eq!(soup.polygons.len(), 4);
    assert!(
        soup.polygons
            .iter()
            .all(|p| certified(p.is_valid(&CONTEXT).unwrap()))
    );
    let minimum = std::array::from_fn(|i| coordinates.iter().map(|p| p[i]).min().unwrap());
    assert_eq!(soup.bounds.min, point(minimum));
    assert_eq!(soup.bounds.max, point([3; 3]));
    certified(soup.compute_bounds_from_vertices(&CONTEXT).unwrap());
    assert_eq!(soup.bounds.min, point([0; 3]));
    assert_eq!(soup.bounds.max, point([3; 3]));
}

/// Check a hull of the side-four seed and points in [-4,4] cubed. Every
/// emitted triangle must support the input cloud, use input vertices, and
/// face away from the seed centroid. An index-closed surface on these
/// supports has constant covering multiplicity on the convex boundary.
/// Count crossings on one edge-avoiding ray from the centroid to require
/// exactly one shell. The two inclusions then identify the solid with the hull.
fn hull_matches_cloud(hull: &TriangleMesh, cloud: &[[i32; 3]]) -> bool {
    if hull.positions.len() < 4
        || hull.triangles.is_empty()
        || !hull.has_paired_indexed_edges().unwrap()
    {
        return false;
    }
    let points: Vec<_> = cloud.iter().copied().map(point).collect();
    let Some(vertices) = hull
        .positions
        .iter()
        .map(|p| points.iter().position(|q| q == p).map(|i| cloud[i]))
        .collect::<Option<Vec<_>>>()
    else {
        return false;
    };
    let mut used = vec![false; vertices.len()];
    let mut crossings = 0;
    for t in hull.triangles.iter() {
        let indices = t.indices();
        let [a, b, c] = indices.map(|i| {
            used[i] = true;
            vertices[i]
        });
        let n = cross(difference(b, a), difference(c, a));
        if dot(n, difference([1; 3], a)) >= 0 || cloud.iter().any(|&p| dot(n, difference(p, a)) > 0)
        {
            return false;
        }
        // For each edge, its endpoints and the centroid span a plane with
        // nonzero integer normal of magnitude at most 50 per component.
        // No such normal is orthogonal to (1,512,512²). Positive edge
        // determinants put the ray strictly inside this triangle's cone.
        let [a, b, c] = [a, b, c].map(|p| difference(p, [1; 3]));
        if [(a, b), (b, c), (c, a)]
            .into_iter()
            .all(|(u, v)| dot(cross(u, v), [1, 512, 512 * 512]) > 0)
        {
            crossings += 1;
        }
    }
    crossings == 1 && used.into_iter().all(|v| v)
}

/// Consume each hull through the soup API. Retained groups come directly from
/// z = 0, coordinate IDs encode exact integers, and each source point gets
/// a distinct surface ID so the fixture asserts no generator coincidences.
fn check_hulls(cloud: &[[i32; 3]], points: &[Point3]) {
    let groups = [cloud
        .iter()
        .enumerate()
        .filter_map(|(i, p)| (p[2] == 0).then_some(i))
        .collect()];
    let ids: Vec<_> = cloud
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let [x, y, z] = p.map(|n| (n + 4) as u64);
            [x, y, z, i as u64, 0]
        })
        .collect();
    for result in [
        convex_hull(&CONTEXT, points),
        convex_hull_with_coplanar_groups(&CONTEXT, points, &[]),
        convex_hull_with_coplanar_groups(&CONTEXT, points, &groups),
        convex_hull_with_retained_facts(&CONTEXT, points, &groups, &ids),
    ] {
        let hull = certified(result.unwrap());
        assert_eq!(
            hull.construction_evidence().predicate_certainty(),
            Some(MeshCertainty::Certified)
        );
        assert!(
            hull_matches_cloud(&hull, cloud),
            "incorrect hull for {cloud:?}"
        );
        let soup = certified(polygon_soup(&CONTEXT, &[hull.as_ref()]).unwrap());
        assert!(
            soup.polygons
                .iter()
                .all(|p| certified(p.is_valid(&CONTEXT).unwrap()))
        );
    }
}

/// For these small integer coordinates both float formats are exact. Check
/// each layout against the decoded rows, normals and unchanged index stream.
/// The invalid-index control must report the first offset in all four APIs.
fn check_gpu(cloud: &[[i32; 3]], data: &[u8; 24]) {
    let vertices: Vec<ExactGpuVertex> = cloud
        .iter()
        .map(|p| (p.map(Real::from), [0, 0, 1].map(Real::from)))
        .collect();
    let mut indices: Vec<_> = data
        .iter()
        .map(|v| u32::from(*v) % cloud.len() as u32)
        .collect();
    let invalid = data[0] & 4 != 0;
    if invalid {
        indices[0] = cloud.len() as u32;
    }
    let split32 = approximate_gpu_mesh_f32(&vertices, &indices);
    let split64 = approximate_gpu_mesh_f64(&vertices, &indices);
    let packed32 = approximate_interleaved_gpu_mesh_f32(&vertices, &indices);
    let packed64 = approximate_interleaved_gpu_mesh_f64(&vertices, &indices);
    if invalid {
        let expected = GpuMeshError::IndexOutOfBounds {
            index_offset: 0,
            index: indices[0],
            vertex_count: cloud.len(),
        };
        for err in [
            split32.unwrap_err(),
            split64.unwrap_err(),
            packed32.unwrap_err(),
            packed64.unwrap_err(),
        ] {
            assert_eq!(err, expected);
        }
        return;
    }
    let (split32, split64, packed32, packed64) = (
        split32.unwrap(),
        split64.unwrap(),
        packed32.unwrap(),
        packed64.unwrap(),
    );
    assert_eq!(
        split32.positions,
        cloud
            .iter()
            .map(|p| p.map(|n| n as f32))
            .collect::<Vec<_>>()
    );
    assert_eq!(
        split64.positions,
        cloud.iter().map(|p| p.map(f64::from)).collect::<Vec<_>>()
    );
    assert_eq!(split32.normals, vec![[0., 0., 1.]; cloud.len()]);
    assert_eq!(split64.normals, vec![[0., 0., 1.]; cloud.len()]);
    assert!(
        packed32
            .vertices
            .into_iter()
            .eq(split32.positions.into_iter().zip(split32.normals))
    );
    assert!(
        packed64
            .vertices
            .into_iter()
            .eq(split64.positions.into_iter().zip(split64.normals))
    );
    for actual in [
        split32.indices,
        split64.indices,
        packed32.indices,
        packed64.indices,
    ] {
        assert_eq!(actual, indices);
    }
}

/// Decode up to seven extra integer points around a fixed full-dimensional seed.
fn check_case(data: [u8; 24]) {
    check_soup(&data);
    let mut cloud = vec![[0; 3], [4, 0, 0], [0, 4, 0], [0, 0, 4]];
    for i in 0..usize::from(data[7] % 8) {
        let j = 8 + i * 2;
        cloud.push([data[j], data[j + 1], data[(j + 8) % 24]].map(|n| i32::from(n % 9) - 4));
    }
    let points: Vec<_> = cloud.iter().copied().map(point).collect();
    check_hulls(&cloud, &points);
    check_gpu(&cloud, &data);
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 24]| check_case(data));

/// Independent wrong-hull witnesses and byte-level API replays.
#[cfg(test)]
mod tests {
    use super::*;

    /// Duplicating the entire outward closed tetrahedron leaves every half-space
    /// unchanged. The ray must distinguish two superposed shells from one.
    #[test]
    fn hull_boundary_has_unit_multiplicity() {
        let shell = support::tetrahedron([0; 3], [4; 3]);
        let doubled = support::combine_meshes(&[shell.clone(), shell]);
        assert!(doubled.has_paired_indexed_edges().unwrap());
        assert!(!hull_matches_cloud(
            &doubled,
            &[[0; 3], [4, 0, 0], [0, 4, 0], [0, 0, 4]]
        ));
    }

    /// Replay every flag combination and extra-point count, including unused
    /// source positions, out-of-bounds corners and both GPU index paths.
    #[test]
    fn bounded_mesh_hull_and_gpu_calls_complete() {
        for flags in 0..8 {
            for extras in 0..8 {
                let mut data = std::array::from_fn(|i| (i * 11) as u8);
                data[0] = flags;
                data[7] = extras;
                check_case(data);
            }
        }
    }

    /// Exercise each added-face diagnostic, including a fifth vertex that
    /// coincides with an original corner and one collinear with an edge.
    #[test]
    fn soup_rejects_added_faces_by_geometry() {
        for (extra, indices) in [
            ([3, 3, 3], [4, 1, 2]),
            ([4, 3, 3], [0, 1, 4]),
            ([0, 0, 0], [0, 1, 4]),
            ([3, 3, 3], [0, 4, 6]),
            ([0, 0, 0], [0, 1, 2]),
        ] {
            let mut data = [0; 24];
            data[0] = 3;
            data[1..4].copy_from_slice(&extra);
            data[4..7].copy_from_slice(&indices);
            check_soup(&data);
        }
    }

    /// Exhaust the soup generator independently of the hull and GPU inputs.
    /// Cover absence of the fifth position and all 343 choices when present,
    /// with either no added face or any of the 343 ordered triangle triples.
    #[test]
    #[ignore = "complete soup mutation matrix, run in release mode"]
    fn every_soup_mutation_has_its_declared_outcome() {
        for position in 0..=343 {
            let mut data = [0; 24];
            data[0] = u8::from(position < 343);
            data[1..4].copy_from_slice(&[
                (position % 7) as u8,
                ((position / 7) % 7) as u8,
                (position / 49) as u8,
            ]);
            check_soup(&data);
            data[0] |= 2;
            for face in 0..343 {
                data[4..7].copy_from_slice(&[
                    (face % 7) as u8,
                    ((face / 7) % 7) as u8,
                    (face / 49) as u8,
                ]);
                check_soup(&data);
            }
        }
    }

    /// A valid smaller tetrahedron omits an input extreme.
    #[test]
    fn hull_must_enclose_the_cloud() {
        let hull = support::tetrahedron([0; 3], [4; 3]);
        let cloud = [[0; 3], [4, 0, 0], [0, 4, 0], [0, 0, 4], [-1, 0, 0]];
        assert!(!hull_matches_cloud(&hull, &cloud));
    }

    /// An enclosing tetrahedron with an invented vertex overshoots the convex hull.
    #[test]
    fn hull_vertices_must_come_from_input() {
        let hull = support::tetrahedron([0; 3], [5, 4, 4]);
        let cloud = [[0; 3], [4, 0, 0], [0, 4, 0], [0, 0, 4]];
        assert!(!hull_matches_cloud(&hull, &cloud));
    }

    /// An inward-wound closed mesh has the wrong supporting half-spaces.
    #[test]
    fn hull_faces_must_point_outward() {
        let hull = support::tetrahedron([0; 3], [4; 3]).reversed_winding();
        let cloud = [[0; 3], [4, 0, 0], [0, 4, 0], [0, 0, 4]];
        assert!(!hull_matches_cloud(&hull, &cloud));
    }
}
