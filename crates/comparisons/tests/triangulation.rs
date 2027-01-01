//! Compare planar empty-circle triples by original site index. Cocircular
//! sites may contribute overlapping cells. A planar triangulation selects
//! a compatible subset, so require equality only on the unique cases.

use std::collections::BTreeSet;

use exactcore_hyper_comparison::{determinants::orientation2, empty_circle_triples};
use hypertri::{
    ExactPoint, Point2, PointD, PredicatePolicy, Real, TriangulationCertainty, TriangulationContext,
};
use proptest::prelude::*;

/// Allow the approximate terminal, then require certified outcomes on these integer inputs.
const CONTEXT: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Lift two integer coordinates to the planar triangulator without rounding.
fn exact_point(point: [i64; 2]) -> ExactPoint {
    Point2::new(Real::from(point[0]), Real::from(point[1]))
}

/// Store the same two exact coordinates for the arbitrary-dimensional complex.
fn point_d(point: [i64; 2]) -> PointD {
    PointD::new(vec![Real::from(point[0]), Real::from(point[1])])
}

/// Compare unoriented triples without allowing set insertion to conceal
/// repeated faces, repeated vertices or indices outside the input.
fn checked_cells(
    site_count: usize,
    cells: impl IntoIterator<Item = [usize; 3]>,
) -> BTreeSet<[usize; 3]> {
    let mut result = BTreeSet::new();
    for mut face in cells {
        face.sort_unstable();
        let [a, b, c] = face;
        assert!(
            a < b && b < c && c < site_count,
            "invalid triangle {face:?}"
        );
        assert!(result.insert(face), "repeated triangle {face:?}");
    }
    result
}

/// Drop native winding and iteration order after checking each index triple.
fn canonical_core(points: &[[i64; 2]]) -> BTreeSet<[usize; 3]> {
    let cells = empty_circle_triples(points).unwrap();
    checked_cells(
        points.len(),
        cells
            .into_iter()
            .map(|face| face.map(|index| index as usize)),
    )
}

/// Require certified construction and geometric validation of the exhaustive complex before projecting its cells.
fn canonical_hyper_complex(points: &[[i64; 2]]) -> BTreeSet<[usize; 3]> {
    let points = points.iter().copied().map(point_d).collect::<Vec<_>>();
    let result = hypertri::nd::delaunay_complex(&CONTEXT, &points).unwrap();
    assert_eq!(result.certainty, TriangulationCertainty::Certified);
    let complex = result.value;
    assert_eq!(complex.points(), points);
    assert_eq!(
        complex.validate(&CONTEXT).unwrap().certainty,
        TriangulationCertainty::Certified
    );
    checked_cells(
        points.len(),
        complex
            .cells()
            .iter()
            .map(|cell| cell.indices().try_into().unwrap()),
    )
}

/// Require separate certified receipts for planar construction and validation before discarding winding.
fn canonical_hyper_triangulation(points: &[[i64; 2]]) -> BTreeSet<[usize; 3]> {
    let points = points.iter().copied().map(exact_point).collect::<Vec<_>>();
    let result = hypertri::cdt::delaunay(&CONTEXT, &points).unwrap();
    assert_eq!(result.certainty, TriangulationCertainty::Certified);
    let mesh = result.value;
    assert_eq!(mesh.points(), points);
    assert_eq!(
        mesh.validate(&CONTEXT).unwrap().certainty,
        TriangulationCertainty::Certified
    );
    checked_cells(points.len(), mesh.triangles().iter().copied())
}

/// Sorting opposite windings must still expose a repeated face.
#[test]
#[should_panic(expected = "repeated triangle")]
fn repeated_triangle_is_not_silently_deduplicated() {
    checked_cells(3, [[0, 1, 2], [2, 1, 0]]);
}

/// Duplicating the origin at the end gives two cyclic orders. Moving
/// that duplicate before the last vertex reverses the second winding.
/// Each occurrence contributes its own cell, never a cell with both.
#[test]
fn empty_circle_triples_keep_duplicate_site_indices() {
    let [a, b, c] = [[0, 0], [4, 0], [0, 4]];
    for (sites, expected, signs) in [
        ([a, b, c, a], [[0, 1, 2], [1, 2, 3]], [1, 1]),
        ([a, b, a, c], [[0, 1, 3], [1, 2, 3]], [1, -1]),
    ] {
        let cells = empty_circle_triples(&sites).unwrap();
        assert_eq!(cells, expected);
        for (cell, sign) in cells.into_iter().zip(signs) {
            let triangle = cell.map(|i| sites[i as usize]);
            assert_eq!(
                orientation2(triangle.as_flattened().try_into().unwrap()),
                Ok(sign)
            );
        }
        for n in 0..3 {
            assert!(empty_circle_triples(&sites[..n]).unwrap().is_empty());
        }
    }
}

/// At the signed limits a unit displacement is lost in binary64.
/// Keep all four exact ties on each translated square, then exclude
/// the outer triangles of a square spanning the full i64 range.
#[test]
fn empty_circle_triples_preserve_extreme_integer_coordinates() {
    for x in [i64::MIN, i64::MAX - 1] {
        let square = [[x, x], [x + 1, x], [x + 1, x + 1], [x, x + 1]];
        assert_eq!(
            empty_circle_triples(&square).unwrap(),
            [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]]
        );
    }
    let (lo, hi) = (i64::MIN, i64::MAX);
    let sites = [[lo, lo], [hi, lo], [hi, hi], [lo, hi], [0, 0]];
    assert_eq!(
        empty_circle_triples(&sites).unwrap(),
        [[0, 1, 4], [0, 3, 4], [1, 2, 4], [2, 3, 4]]
    );
}

/// Reject coincident site coordinates before attempting to classify their cells.
#[test]
fn hypertri_rejects_duplicate_sites() {
    let points = [[0, 0], [4, 0], [0, 4], [0, 0]].map(point_d);
    assert!(matches!(
        hypertri::nd::delaunay_complex(&CONTEXT, &points),
        Err(hypertri::Error::InvalidInput {
            reason: "duplicate D-dimensional points are not supported"
        })
    ));
}

#[test]
/// Compare every empty-circle triple, including a cocircular square and a collinear set.
fn exhaustive_empty_circle_delaunay_cells_match() {
    let cases: &[&[[i64; 2]]] = &[
        &[[0, 0], [4, 0], [0, 3]],
        &[[0, 0], [5, 0], [1, 4], [2, 1]],
        &[[0, 0], [6, 0], [7, 4], [3, 7], [-2, 4], [2, 3]],
        &[[0, 0], [4, 0], [4, 4], [0, 4]],
        &[[0, 0], [8, 0], [0, 8], [2, 2]],
        &[[0, 0], [1, 0], [2, 0], [3, 0]],
    ];

    for points in cases {
        assert_eq!(
            canonical_core(points),
            canonical_hyper_complex(points),
            "Delaunay complex mismatch for {points:?}",
        );
    }
}

/// The interior site 5 forms a fan with all five hull edges. Each of these
/// circles excludes the three remaining sites strictly. Exercise both
/// implementations against that fixed set, including the original indices.
#[test]
fn six_site_fixture_has_the_five_expected_cells() {
    let points = [[0, 0], [6, 0], [7, 4], [3, 7], [-2, 4], [2, 3]];
    let fan = BTreeSet::from([[0, 1, 5], [0, 4, 5], [1, 2, 5], [2, 3, 5], [3, 4, 5]]);
    assert_eq!(canonical_core(&points), fan);
    assert_eq!(canonical_hyper_complex(&points), fan);
}

#[test]
/// Require the unique planar triangulation to realize exactly the enumerated empty-circle triples.
fn ordinary_hypertri_delaunay_equals_core_when_the_complex_is_simplicial() {
    let cases: &[&[[i64; 2]]] = &[
        &[[0, 0], [4, 0], [0, 3]],
        &[[0, 0], [5, 0], [1, 4], [2, 1]],
        &[[0, 0], [6, 0], [7, 4], [3, 7], [-2, 4], [2, 3]],
        &[[0, 0], [8, 0], [0, 8], [2, 2]],
    ];

    for points in cases {
        assert_eq!(
            canonical_core(points),
            canonical_hyper_triangulation(points),
            "unique triangulation mismatch for {points:?}",
        );
    }
}

#[test]
/// A square admits four independent triples but only two faces in a planar triangulation.
fn cocircular_core_complex_contains_hypertri_tie_broken_triangulation() {
    let points = [[0, 0], [4, 0], [4, 4], [0, 4]];
    let core = canonical_core(&points);
    let complex = canonical_hyper_complex(&points);
    let triangulation = canonical_hyper_triangulation(&points);

    assert_eq!(core, complex);
    assert_eq!(core.len(), 4, "every square triple is an empty-circle cell");
    assert_eq!(triangulation.len(), 2);
    assert!(triangulation.is_subset(&core));
}

#[test]
/// Horizontal, vertical and sloping collinear sites have no independent
/// triples in either complex and no faces in the planar triangulation.
fn collinear_inputs_have_no_two_dimensional_cells() {
    for points in [
        vec![[0, 0], [1, 0], [2, 0]],
        vec![[5, 9], [5, 6], [5, 7], [5, 11]],
        vec![[-3, -5], [-1, -1], [1, 3], [3, 7], [5, 11]],
    ] {
        assert!(canonical_core(&points).is_empty());
        assert!(canonical_hyper_complex(&points).is_empty());
        assert!(canonical_hyper_triangulation(&points).is_empty());
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 96,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    /// Generate three to eight distinct integer sites in the square `[−12,12]²` for exhaustive comparison.
    fn integer_point_delaunay_complexes_match(
        points in prop::collection::vec((-12_i64..=12, -12_i64..=12), 3..9),
    ) {
        let points = points
            .into_iter()
            .map(|(x, y)| [x, y])
            .collect::<Vec<_>>();
        let unique = points.iter().copied().collect::<BTreeSet<_>>();
        prop_assume!(unique.len() == points.len());

        prop_assert_eq!(canonical_core(&points), canonical_hyper_complex(&points));
    }
}

#[test]
#[ignore = "the exactCore-backed adapter accepts duplicate coordinates while hypertri rejects them explicitly"]
/// Retain the native acceptance of coincident coordinates as an explicit precondition discrepancy.
fn duplicate_point_preconditions_match() {
    let points = [[0, 0], [4, 0], [0, 4], [0, 0]];
    let hyper_points = points.iter().copied().map(point_d).collect::<Vec<_>>();
    let core = empty_circle_triples(&points);
    let hyper = hypertri::nd::delaunay_complex(&CONTEXT, &hyper_points);
    assert_eq!(core.is_err(), hyper.is_err());
}
