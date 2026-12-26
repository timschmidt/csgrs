//! Exercise integer and exactly representable binary64 tetrahedron coordinates under
//! approximate policy, testing both closed preparation and an open-face refusal.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    doc,
    doc = "\n\n`fn __libfuzzer_sys_run(data: (u8, bool, bool)) -> ()`"
)]
#![no_main]

use hyperlimit::PredicatePolicy;
use hypermesh::{MeshContext, Point3, Real, Triangle, TriangleMesh};
use hypervoxel::{ExactTriangleSolid, adapt_hypermesh_exact_solid};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: (u8, bool, bool)| {
    let (scale_raw, exact_source, closed_policy) = data;
    let scale = i64::from((scale_raw % 5) + 1);
    let idx = [0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3];
    let coordinate = |value: i64| {
        if exact_source {
            Real::from(value)
        } else {
            Real::try_from(value as f64).unwrap()
        }
    };
    let point = |x, y, z| Point3::new(coordinate(x), coordinate(y), coordinate(z));
    let triangles = if closed_policy {
        idx.chunks_exact(3)
            .map(|triangle| Triangle::new(triangle[0], triangle[1], triangle[2]))
            .collect()
    } else {
        vec![Triangle::new(0, 2, 1)]
    };
    let mesh = TriangleMesh::new(
        vec![
            point(0, 0, 0),
            point(scale, 0, 0),
            point(0, scale, 0),
            point(0, 0, scale),
        ],
        triangles,
    );

    let adapter =
        adapt_hypermesh_exact_solid(&MeshContext::new(PredicatePolicy::APPROXIMATE_512), &mesh);
    if closed_policy {
        let solid = ExactTriangleSolid::new(adapter.unwrap().into_value()).unwrap();
        assert_eq!(solid.triangle_count(), 4);
    } else {
        assert!(adapter.is_err());
    }
});
