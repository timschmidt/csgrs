//! Reproducible workloads for the retained timing benchmark and its regression tests.
//! Each seed must produce certified geometry with the expected incidence or the
//! specific duplicate-site error for a rectangle whose two rows coincide.

use hypertri::{
    Constraint, Point2, PointD, PolygonInput, PredicatePolicy, Rational, Real,
    TriangulationContext, TriangulationOptions,
};
use std::hint::black_box;

/// Require a certified receipt before accepting a timed result.
#[path = "../../tests/support/certified.rs"]
mod certified;
use certified::certified;
/// Independent five-site incidence checks shared with both fuzz targets.
#[path = "../../tests/support/fixture_topology.rs"]
mod fixture_topology;
use fixture_topology::{assert_crossing, assert_fan, assert_tetrahedra};
/// Require a complete flat triangle list over the supplied vertices.
#[path = "../../tests/support/triangle_indices.rs"]
mod triangle_indices;
use triangle_indices::assert_triangle_indices;

/// Predicate policy used for every triangulation in this benchmark.
const CONTEXT: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Generate one reproducible 64-bit word from the seed and fixture lane.
fn mix(seed: u64, lane: u64) -> u64 {
    let mut value = seed.wrapping_add(lane.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

/// Embed a signed numerator divided by a positive denominator as an exact rational.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).expect("positive denominator"))
}

/// Construct an exact planar point from integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Use the seed to select a notched polygon, constrained planar segments, planar interior point or five-point 3D complex.
fn topology_case(seed: u64) {
    let x = i64::try_from(mix(seed, 0) % 101).unwrap() - 50;
    let y = i64::try_from(mix(seed, 1) % 101).unwrap() - 50;
    let width = i64::try_from(mix(seed, 2) % 29).unwrap() + 3;
    let height = i64::try_from(mix(seed, 3) % 29).unwrap() + 3;
    match seed % 4 {
        0 => {
            let notch_x =
                i64::try_from(mix(seed, 4) % u64::try_from(width - 1).unwrap()).unwrap() + 1;
            let notch_y =
                i64::try_from(mix(seed, 5) % u64::try_from(height - 1).unwrap()).unwrap() + 1;
            let vertices = vec![
                p(x, y),
                p(x + width, y),
                p(x + width, y + height),
                p(x + notch_x, y + height),
                p(x + notch_x, y + notch_y),
                p(x, y + notch_y),
            ];
            let indices = certified(black_box(hypertri::earcut(&CONTEXT, &vertices, &[])).unwrap());
            assert_triangle_indices(&indices, vertices.len(), 4);
        }
        1 => {
            let denominator = mix(seed, 4) % 31 + 1;
            let points = vec![
                p(x, y),
                Point2::new(Real::from(x + width), q(y + height, denominator)),
                Point2::new(Real::from(x), q(y + height, denominator)),
                p(x + width, y),
            ];
            let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
            let result = black_box(hypertri::cdt::constrained_delaunay(
                &CONTEXT,
                &points,
                &constraints,
            ));
            // The denominator scales the whole upper ordinate, including y.
            if y * denominator as i64 == y + height {
                assert_eq!(
                    result.unwrap_err(),
                    hypertri::Error::InvalidInput {
                        reason: "duplicate points are not supported"
                    }
                );
            } else {
                assert_crossing(&certified(result.unwrap()));
            }
        }
        2 => {
            let points = vec![
                p(x, y),
                p(x + width, y),
                p(x + width, y + height),
                p(x, y + height),
                p(x + width / 2, y + height / 2),
            ];
            let mesh = certified(black_box(hypertri::cdt::delaunay(&CONTEXT, &points)).unwrap());
            assert_eq!(mesh.points(), points);
            assert_fan(mesh.triangles(), [0, 1, 2, 3]);
        }
        _ => {
            let points = vec![
                PointD::new(vec![Real::from(x), Real::from(y), Real::zero()]),
                PointD::new(vec![Real::from(x + width), Real::from(y), Real::zero()]),
                PointD::new(vec![Real::from(x), Real::from(y + height), Real::zero()]),
                PointD::new(vec![Real::from(x), Real::from(y), Real::from(width)]),
                PointD::new(vec![
                    q(x * 4 + width, 4),
                    q(y * 4 + height, 4),
                    q(width + height, 8),
                ]),
            ];
            let complex =
                certified(black_box(hypertri::nd::delaunay_complex(&CONTEXT, &points)).unwrap());
            // The fifth site has barycentric weights 1/4, 1/4 and (w+h)/(8w)
            // along the axes. The weight at the origin is positive iff h < 3w.
            // Its power against the corner sphere is -(19w² + 6wh + 11h²)/64.
            assert_tetrahedra(&complex, height < 3 * width);
        }
    }
}

/// Apply ear cutting to rational translations, spatial Delaunay to π-based translations,
/// or runtime polygon selection to radical translations. The seed couples the family and operation.
fn representation_case(seed: u64) {
    let width = i64::try_from(mix(seed, 0) % 19).unwrap() + 3;
    let height = i64::try_from(mix(seed, 1) % 19).unwrap() + 3;
    let tx = match seed % 3 {
        0 => q(
            i64::try_from(mix(seed, 2) % 101).unwrap() - 50,
            mix(seed, 3) % 31 + 1,
        ),
        1 => Real::pi() * q(i64::try_from(mix(seed, 2) % 11).unwrap() + 1, 7),
        _ => Real::from(i64::try_from(mix(seed, 2) % 31).unwrap() + 1)
            .sqrt()
            .expect("positive fuzz radicand"),
    };
    let ty = &tx + q(i64::try_from(mix(seed, 4) % 17).unwrap() + 1, 11);
    let points = vec![
        Point2::new(tx.clone(), ty.clone()),
        Point2::new(&tx + Real::from(width), ty.clone()),
        Point2::new(&tx + Real::from(width), &ty + Real::from(height)),
        Point2::new(tx.clone(), &ty + Real::from(height)),
    ];
    match seed % 3 {
        0 => {
            let indices = certified(black_box(hypertri::earcut(&CONTEXT, &points, &[])).unwrap());
            assert_triangle_indices(&indices, 4, 2);
        }
        1 => {
            let mesh =
                certified(black_box(hypertri::cdt::delaunay_spatial(&CONTEXT, &points)).unwrap());
            assert_eq!(mesh.points(), points);
            assert_eq!(mesh.triangles().len(), 2);
        }
        _ => {
            let input = PolygonInput::new(points, Vec::new());
            let result = black_box(hypertri::triangulate_polygon(
                &CONTEXT,
                &input,
                TriangulationOptions::default(),
            ));
            assert_triangle_indices(&certified(result.unwrap()), 4, 2);
        }
    }
}

/// Dispatch one registered replay label. An unknown label fails the benchmark.
pub(crate) fn run_case(target: &str, seed: u64) {
    match target {
        "topology_invariants" => topology_case(seed),
        "hyperreal_representations" => representation_case(seed),
        unknown => panic!("unmapped fuzz target {unknown}"),
    }
}

/// A newly qualified result cannot enter the certified timing population.
#[cfg(test)]
#[test]
#[should_panic(expected = "Certified")]
fn rejects_a_qualified_receipt() {
    certified(hypertri::TriangulationOutcome {
        value: (),
        certainty: hypertri::TriangulationCertainty::Approximate512Consumed,
    });
}

/// The right count and a common fifth site alone would accept a repeated cell.
#[cfg(test)]
#[test]
#[should_panic(expected = "missing tetrahedron opposite site 0")]
fn rejects_a_repeated_tetrahedron() {
    let points = [[0, 0, 0], [4, 0, 0], [0, 4, 0], [0, 0, 4], [1, 1, 1]]
        .map(|xyz| PointD::new(xyz.map(Real::from).to_vec()));
    let cells = [[0, 1, 2, 4], [0, 1, 3, 4], [0, 2, 3, 4], [2, 1, 0, 4]]
        .map(|cell| hypertri::Simplex::new(cell.to_vec()));
    let raw = hypertri::DelaunayComplex::from_parts(3, points.to_vec(), cells.to_vec());
    assert_tetrahedra(&raw, true);
}

/// Four faces with one duplicate leave a boundary edge without its incident face.
#[cfg(test)]
#[test]
#[should_panic(expected = "missing fan triangle")]
fn rejects_an_incomplete_fan() {
    assert_fan(&[[0, 1, 4], [1, 2, 4], [2, 3, 4], [1, 0, 4]], [0, 1, 2, 3]);
}
