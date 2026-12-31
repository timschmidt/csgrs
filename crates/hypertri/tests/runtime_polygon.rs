//! Public runtime CDT must return a triangulation of the declared polygon in caller indices.
#![cfg(all(feature = "runtime-select", feature = "cdt"))]

use hypertri::{
    Error, Point2, PolygonInput, PolygonTriangulationAlgorithm, PredicatePolicy, QualityPolicy,
    Real, TriangulationCertainty, TriangulationContext, TriangulationOptions,
};
use std::collections::BTreeMap;

/// Request the constrained algorithm independently of which other algorithms were compiled.
const CDT: TriangulationOptions = TriangulationOptions {
    algorithm: PolygonTriangulationAlgorithm::ConstrainedDelaunay,
    quality: QualityPolicy::PreferDelaunay,
};

/// Convert the small integer fixtures to exact scalar coordinates.
fn points(coords: &[[i64; 2]]) -> Vec<Point2> {
    coords
        .iter()
        .map(|&[x, y]| Point2::new(Real::from(x), Real::from(y)))
        .collect()
}

/// Check oriented boundary cancellation, positive triangle orientations and exact doubled
/// area for a concavity and two holes. Run all public runtime forms on the same buffers.
#[test]
fn concave_exterior_and_holes_keep_their_oriented_boundary() {
    let exterior = [[0, 0], [12, 0], [12, 8], [8, 8], [8, 6], [0, 6]];
    let left = [[2, 2], [2, 4], [4, 4], [4, 2]];
    let right = [[7, 2], [7, 4], [9, 4], [9, 2]];
    for closed in [false, true] {
        for reversed_rings in 0..8 {
            let mut coords = Vec::new();
            let mut holes = Vec::new();
            let mut expected = BTreeMap::new();
            for (n, ring) in [exterior.as_slice(), &left, &right].into_iter().enumerate() {
                let start = coords.len();
                if n > 0 {
                    holes.push(start);
                }
                coords.extend_from_slice(ring);
                let reverse = reversed_rings & (1 << n) != 0;
                if reverse {
                    coords[start..].reverse();
                }
                for i in 0..ring.len() {
                    let a = start + i;
                    let b = start + (i + 1) % ring.len();
                    expected.insert(
                        (a.min(b), a.max(b)),
                        if (a < b) != reverse { 1i32 } else { -1 },
                    );
                }
                if closed {
                    coords.push(coords[start]);
                }
            }
            let input = PolygonInput::new(points(&coords), holes.clone());
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let ctx = TriangulationContext::new(policy);
                let borrowed = hypertri::runtime::triangulate_polygon_points(
                    &ctx,
                    input.vertices(),
                    &holes,
                    CDT,
                )
                .unwrap();
                let owned = hypertri::triangulate_polygon(&ctx, &input, CDT).unwrap();
                let report = hypertri::triangulate_polygon_with_report(&ctx, &input, CDT).unwrap();
                assert_eq!(report.value.1.algorithm, CDT.algorithm);
                assert_eq!(report.value.1.quality, CDT.quality);
                assert_eq!(&report.value.1.facts, input.facts());
                assert_eq!(borrowed, owned);
                assert_eq!(report.map(|(triangles, _)| triangles), owned);
                assert_eq!(owned.certainty, TriangulationCertainty::Certified);
                let (triangles, rem) = owned.value.as_chunks::<3>();
                assert!(rem.is_empty());
                assert_eq!(triangles.len(), 16);
                let mut boundary = BTreeMap::new();
                let mut doubled_area = 0;
                for &[a, b, c] in triangles {
                    let [p, q, r] = [coords[a], coords[b], coords[c]];
                    let cross = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
                    assert!(cross > 0);
                    doubled_area += cross;
                    for (u, v) in [(a, b), (b, c), (c, a)] {
                        *boundary.entry((u.min(v), u.max(v))).or_insert(0i32) +=
                            if u < v { 1 } else { -1 };
                    }
                }
                boundary.retain(|_, v| *v != 0);
                assert_eq!(boundary, expected);
                assert_eq!(doubled_area, 144);
            }
        }
    }
}

/// Empty geometry succeeds only for an empty layout. A malformed polygon cannot become
/// a successful hull triangulation or return indices into newly constructed vertices.
#[test]
fn malformed_polygon_domains_are_typed_errors() {
    let ctx = TriangulationContext::new(PredicatePolicy::STRICT);
    let empty = hypertri::runtime::triangulate_polygon_points(&ctx, &[], &[], CDT).unwrap();
    assert!(empty.value.is_empty());
    assert_eq!(empty.certainty, TriangulationCertainty::Certified);
    for (coords, holes) in [
        (vec![], vec![0]),
        (vec![[0, 0], [1, 0]], vec![]),
        (vec![[0, 0], [4, 4], [0, 4], [4, 0]], vec![]),
        (
            vec![[0, 0], [4, 0], [0, 4], [5, 0], [6, 0], [5, 1]],
            vec![3],
        ),
        (
            vec![[0, 0], [1, 0], [0, 1], [-2, -2], [5, -2], [-2, 5]],
            vec![3],
        ),
        (
            vec![
                [0, 0],
                [12, 0],
                [0, 12],
                [1, 1],
                [8, 1],
                [1, 8],
                [2, 2],
                [3, 2],
                [2, 3],
            ],
            vec![3, 6],
        ),
    ] {
        let input = PolygonInput::new(points(&coords), holes);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let ctx = TriangulationContext::new(policy);
            let error = hypertri::triangulate_polygon(&ctx, &input, CDT).unwrap_err();
            assert!(matches!(error, Error::InvalidInput { .. }), "{coords:?}");
            assert_eq!(
                hypertri::triangulate_polygon_with_report(&ctx, &input, CDT).unwrap_err(),
                error
            );
            assert_eq!(
                hypertri::runtime::triangulate_polygon_points(
                    &ctx,
                    input.vertices(),
                    input.hole_indices(),
                    CDT
                )
                .unwrap_err(),
                error
            );
        }
    }
}

/// The fourth point lies strictly inside the circle through the first three;
/// local Delaunay legality therefore requires diagonal 1–3, even with earcut compiled.
#[test]
fn cdt_chooses_the_strictly_legal_interior_diagonal() {
    let mut coords = [[0, 0], [4, 0], [4, 4], [0, 1]];
    let ctx = TriangulationContext::new(PredicatePolicy::STRICT);
    for rotation in 0..4 {
        let input = PolygonInput::new(points(&coords), vec![]);
        let outcome = hypertri::triangulate_polygon(&ctx, &input, CDT).unwrap();
        assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
        let (triangles, rem) = outcome.value.as_chunks::<3>();
        assert!(rem.is_empty());
        let mut cells = triangles.to_vec();
        for cell in &mut cells {
            *cell = cell.map(|i| (i + rotation) % 4);
            cell.sort_unstable();
        }
        cells.sort_unstable();
        assert_eq!(cells, [[0, 1, 3], [1, 2, 3]]);
        coords.rotate_left(1);
    }
}
