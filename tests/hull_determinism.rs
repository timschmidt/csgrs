//! R30: cache state may accelerate the hull, but must not select its rows.
//! Fixed sampled-sphere inputs separate row/evidence determinism from closed-PWN
//! validation and source-vertex retention. The parent/child signature is test text,
//! not an exact geometry interchange format.
use csgrs::{GeometryCertainty, GeometryContext, TriangleMesh, solid};
use hypermesh::{
    ConstructionEvidence, HypermeshError, MeshCertainty, MeshContext, Point3, Triangle,
};
use std::process::Command;

/// An empty cloud lacks input. A nonempty planar cloud lacks affine
/// dimension. Hull construction reads all positions and ignores face indices.
#[test]
fn hull_distinguishes_empty_and_flat_clouds_and_ignores_source_faces() {
    let p = |x: i32, y: i32, z: i32| Point3::new(x.into(), y.into(), z.into());
    let plane = vec![p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(1, 1, 0)];
    let flat = TriangleMesh::new(plane.clone(), vec![]);
    for (cloud, expected) in [
        (solid::empty(), HypermeshError::EmptyInput),
        (flat, HypermeshError::DegeneratePointSet),
    ] {
        assert_eq!(solid::convex_hull(&cloud).unwrap_err(), expected);
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            assert_eq!(
                solid::convex_hull_with_context(&cloud, context).unwrap_err(),
                expected
            );
            assert_eq!(
                cloud.convex_hull(&context.mesh_context()).unwrap_err(),
                expected
            );
        }
    }
    let apex = p(0, 0, 1);
    let mut points = plane;
    points.push(apex.clone());
    let cloud = TriangleMesh::new(points, vec![Triangle::new(0, 1, 99)]);
    let hull = solid::convex_hull(&cloud).unwrap();
    assert!(hull.positions.contains(&apex));
    assert_eq!(hull.positions.len(), 5);
    assert_eq!(hull.triangles.len(), 6);
    assert_eq!(hull.construction_evidence(), ConstructionEvidence::UNTRACKED);
}

/// Identify the child and the start of its complete source-index signature.
const CHILD: &str = "CSGRS_R30_COLD_CHILD";
/// Terminate the signature before libtest resumes its progress reporting.
const END: &str = "CSGRS_R30_ROWS_END";

/// A successful exit can mean no test matched. Require a complete signature
/// from the running executable before accepting the independently rebuilt hull.
fn verify_cold_hull(test: &str, expected: &str) {
    #[cfg(target_os = "linux")]
    let executable = "/proc/self/exe";
    #[cfg(not(target_os = "linux"))]
    let executable = std::env::current_exe().unwrap();
    let output = Command::new(executable)
        .args(["--exact", test, "--nocapture"])
        .env(CHILD, "")
        .output()
        .unwrap();
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(
        output.status.success(),
        "hull child failed: {stdout}{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let (_, rows) = stdout
        .split_once(&format!("\n{CHILD}\n"))
        .expect("missing cold hull signature");
    let (actual, _) = rows
        .split_once(&format!("{END}\n"))
        .expect("incomplete cold hull signature");
    assert!(actual == expected, "fresh-process cold rows differ");
}

/// A typo in the exact test filter must fail even when libtest exits successfully.
#[test]
#[should_panic(expected = "missing cold hull signature")]
fn absent_cold_hull_child_cannot_satisfy_replay() {
    verify_cold_hull("nonexistent_cold_hull_child", "");
}

/// Each sampled sphere position is extreme. Check its retention and sampling
/// history separately from row order, then validate fresh topology buffers.
fn check_sampled_hull(
    hull: &TriangleMesh,
    source: &TriangleMesh,
    vertices: usize,
    faces: usize,
) {
    let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
    assert_eq!(source.positions.len(), vertices);
    assert_eq!(hull.positions.len(), vertices);
    assert_eq!(hull.triangles.len(), faces);
    assert!(source.positions.iter().all(|p| hull.positions.contains(p)));
    assert_eq!(
        hull.construction_evidence(),
        ConstructionEvidence::DECLARED_COORDINATES.with_sampling()
    );
    assert_eq!(
        hull.validate_closed_pwn(&context).unwrap().certainty,
        MeshCertainty::Certified
    );
    let rebuilt = TriangleMesh::new(hull.positions.to_vec(), hull.triangles.to_vec());
    assert_eq!(
        rebuilt.validate_closed_pwn(&context).unwrap().certainty,
        MeshCertainty::Certified
    );
    assert!(rebuilt.has_paired_indexed_edges().unwrap());
}

/// Copies oriented triangle index triples in stored order without canonicalization.
fn rows(mesh: &TriangleMesh) -> Vec<[usize; 3]> {
    mesh.triangles.iter().map(|t| t.indices()).collect()
}

/// Formats source-row identities, hull triangle rows and construction evidence for a child check.
/// Each hull point must match a source point by `PartialEq`; duplicate sources use the first match.
fn signature(mesh: &TriangleMesh, source: &TriangleMesh) -> String {
    let vertices = mesh
        .positions
        .iter()
        .map(|p| {
            source
                .positions
                .iter()
                .position(|q| q == p)
                .expect("original exact hull vertex")
        })
        .collect::<Vec<_>>();
    format!(
        "{:?}\n{:?}\n{:?}\n",
        vertices,
        rows(mesh),
        mesh.construction_evidence()
    )
}

/// Requires identical stored positions, oriented triangle rows and construction evidence.
/// This is fixed-input determinism, not row-order-independent geometric equivalence.
fn assert_same(first: &TriangleMesh, next: &TriangleMesh) {
    assert!(
        first.positions == next.positions,
        "fixed-input hull vertex rows differ"
    );
    assert!(
        rows(first) == rows(next),
        "fixed-input hull triangle rows differ"
    );
    assert_eq!(first.construction_evidence(), next.construction_evidence());
}

#[test]
/// Checks strict/repeated/display-warmed and approximate-policy hulls of a 32-by-16 sampled sphere.
/// Requires certified receipts, matching rows/evidence, closed-PWN validation and all 482 source
/// vertices with 960 faces; then compares a fresh-process child's signature with the first hull.
/// The child reconstructs the sphere, validates its hull and emits its own rows on stdout.
/// A nonempty child variable still selects an external reference file for direct comparison.
fn cold_and_repeated_sampled_sphere_hulls_have_identical_rows() {
    let sphere = solid::cache::with_policy(solid::cache::CachePolicy::DISABLED, || {
        solid::sphere(1, 32, 16).unwrap()
    });
    let first = solid::convex_hull_with_context(&sphere, GeometryContext::STRICT).unwrap();
    assert_eq!(first.certainty, GeometryCertainty::Certified);
    if let Some(path) = std::env::var_os(CHILD) {
        check_sampled_hull(&first.value, &sphere, 482, 960);
        let actual = signature(&first.value, &sphere);
        if !path.is_empty() {
            assert_eq!(actual, std::fs::read_to_string(path).unwrap());
        }
        println!("\n{CHILD}\n{actual}{END}");
        return;
    }
    let second = solid::convex_hull_with_context(&sphere, GeometryContext::STRICT).unwrap();
    assert_eq!(second.certainty, GeometryCertainty::Certified);
    assert_same(&first.value, &second.value);
    for p in sphere.positions.iter() {
        for c in [&p.x, &p.y, &p.z] {
            let _ = c.to_f64_lossy();
        }
    }
    for input in [
        sphere.clone(),
        solid::cache::with_policy(solid::cache::CachePolicy::DISABLED, || {
            solid::sphere(1, 32, 16).unwrap()
        }),
    ] {
        let next =
            solid::convex_hull_with_context(&input, GeometryContext::APPROXIMATE_512).unwrap();
        assert_eq!(next.certainty, GeometryCertainty::Certified);
        assert_same(&first.value, &next.value);
    }
    check_sampled_hull(&first.value, &sphere, 482, 960);
    verify_cold_hull(
        "cold_and_repeated_sampled_sphere_hulls_have_identical_rows",
        &signature(&first.value, &sphere),
    );
}

#[test]
/// Requires certified, identical hull rows/evidence under both policies for 24-by-12 and 17-by-9 spheres.
/// Disables the constructor cache while creating each sampled source; no child process runs here.
fn neighboring_sample_counts_are_stable_under_both_policies() {
    for (segments, stacks) in [(24, 12), (17, 9)] {
        let sphere = solid::cache::with_policy(solid::cache::CachePolicy::DISABLED, || {
            solid::sphere(1, segments, stacks).unwrap()
        });
        let first = solid::convex_hull_with_context(&sphere, GeometryContext::STRICT).unwrap();
        assert_eq!(first.certainty, GeometryCertainty::Certified);
        let next = solid::convex_hull_with_context(&sphere, GeometryContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(next.certainty, GeometryCertainty::Certified);
        assert_same(&first.value, &next.value);
        let vertices = segments * (stacks - 1) + 2;
        check_sampled_hull(&first.value, &sphere, vertices, 2 * vertices - 4);
    }
}
