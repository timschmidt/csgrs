//! Fuzz exact triangulation topology over generated rational inputs.
//!
//! The harness stays on `hyperreal::Real` coordinates through `hypertri`'s
//! public APIs. Each decoded record exercises a notched polygon, rectangle
//! diagonals, disjoint cycles and a tetrahedron with a fifth site. The expected
//! incidence and cell counts follow from the generated coordinates. Coincident
//! diagonal endpoints form the single deliberately invalid configuration.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: RawInput) -> ()`")]
#![no_main]

use arbitrary::Arbitrary;
use hypertri::{
    Constraint, ExactPoint, Point2, PredicatePolicy, Rational, Real, TriangulationCertainty,
    TriangulationContext, TriangulationOutcome,
};
use libfuzzer_sys::fuzz_target;

/// Index checks shared with the representation fixtures and the topology fuzzer.
#[path = "../../tests/support/triangle_indices.rs"]
mod triangle_indices;
use triangle_indices::assert_triangle_indices;

/// Allow the 512-bit terminal while requiring certified outcomes for these small rational inputs.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Two little-endian translations and eight shape controls shared across the four fixtures.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct RawInput {
    /// Signed horizontal translation shared by the planar and spatial inputs.
    origin_x: i16,
    /// Signed base ordinate, also used in the scaled upper ordinate of the crossing fixture.
    origin_y: i16,
    /// Controls the first rectangle width and the tetrahedron base width.
    width: u8,
    /// Controls the first rectangle height and the tetrahedron base height.
    height: u8,
    /// Maps to a strictly interior abscissa for the reentrant corner.
    notch_x: u8,
    /// Maps to a strictly interior ordinate for the reentrant corner.
    notch_y: u8,
    /// Selects a positive horizontal separation between the two cycles.
    gap: u8,
    /// Controls the width of the right-hand rectangular cycle.
    second_width: u8,
    /// Controls the right-hand rectangle height and the tetrahedron depth.
    second_height: u8,
    /// Selects the crossing denominator from 1 to 256 and the spatial denominator from 2 to 257.
    tiny_den: u8,
}

fuzz_target!(|input: RawInput| {
    exercise_l_shape_earcut(input);
    exercise_crossing_constraint_cdt(input);
    exercise_separated_cycle_cdt(input);
    exercise_exact_nd_complex(input);
});

/// Extract a result only after checking that the operation used certified predicates.
fn certified<T>(outcome: TriangulationOutcome<T>) -> T {
    assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
    outcome.value
}

/// Require four triangles and exactly one incident face on each edge of the six-vertex L.
fn exercise_l_shape_earcut(input: RawInput) {
    let width = positive_i32(input.width, 3, 66);
    let height = positive_i32(input.height, 3, 66);
    let notch_x = bounded_i32(input.notch_x, 1, width - 1);
    let notch_y = bounded_i32(input.notch_y, 1, height - 1);
    let x = i32::from(input.origin_x);
    let y = i32::from(input.origin_y);

    let vertices = vec![
        p(x, y),
        p(x + width, y),
        p(x + width, y + height),
        p(x + notch_x, y + height),
        p(x + notch_x, y + notch_y),
        p(x, y + notch_y),
    ];

    let outcome = hypertri::earcut(&APPROX, &vertices, &[]).expect("simple L must triangulate");
    let triangles = certified(outcome);
    assert_triangle_indices(&triangles, vertices.len(), 4);
    for start in 0..vertices.len() {
        let end = (start + 1) % vertices.len();
        assert_eq!(
            triangles
                .as_chunks::<3>()
                .0
                .iter()
                .filter(|face| face.contains(&start) && face.contains(&end))
                .count(),
            1
        );
    }
}

/// Check either the duplicate-site error for a collapsed rectangle or the exact diagonal intersection and its four protected segments.
fn exercise_crossing_constraint_cdt(input: RawInput) {
    let width = positive_i32(input.width, 2, 66);
    let height = positive_i32(input.height, 2, 66);
    let den = u64::from(input.tiny_den).saturating_add(1);
    let x = i32::from(input.origin_x);
    let y = i32::from(input.origin_y);

    let points = vec![
        p(x, y),
        point(q(i64::from(x + width), 1), q(i64::from(y + height), den)),
        point(q(i64::from(x), 1), q(i64::from(y + height), den)),
        p(x + width, y),
    ];
    let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];

    let result = hypertri::cdt::constrained_delaunay(&APPROX, &points, &constraints);
    // The historical source scales the entire upper ordinate. It equals the base
    // exactly when y * den == y + height, independently of any kernel predicate.
    let top_numerator = i64::from(y + height);
    let base_numerator = i64::from(y) * (i64::from(input.tiny_den) + 1);
    if top_numerator == base_numerator {
        assert_eq!(
            result.unwrap_err(),
            hypertri::Error::InvalidInput {
                reason: "duplicate points are not supported"
            }
        );
        return;
    }
    let outcome = result.expect("distinct rectangle diagonals must be split");
    let triangulation = certified(outcome);
    certified(
        triangulation
            .validate(&APPROX)
            .expect("CDT topology must validate"),
    );
    certified(
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .expect("unprotected CDT edges must be locally Delaunay"),
    );
    assert_eq!(triangulation.constraints(), constraints);
    assert_eq!(triangulation.points().len(), 5);
    assert_eq!(triangulation.triangles().len(), 4);
    let midpoint = &triangulation.points()[4];
    for (coordinate, expected) in [
        (&midpoint.x, q(i64::from(2 * x + width), 2)),
        (&midpoint.y, q(base_numerator + top_numerator, 2 * den)),
    ] {
        assert!(matches!(
            coordinate.certified_eq_until(&expected, -512),
            hyperreal::CertifiedRealEquality::Equal { .. }
        ));
    }
    assert_eq!(triangulation.constraint_edges().len(), 4);
    for endpoint in 0..4 {
        assert!(
            triangulation
                .constraint_edges()
                .iter()
                .any(|edge| (edge.from == endpoint && edge.to == 4)
                    || (edge.to == endpoint && edge.from == 4))
        );
    }
}

/// Require both constrained triangulators to retain every edge of two disjoint rectangular cycles.
fn exercise_separated_cycle_cdt(input: RawInput) {
    let first_width = positive_i32(input.width, 1, 40);
    let first_height = positive_i32(input.height, 1, 40);
    let gap = positive_i32(input.gap, 1, 40);
    let second_width = positive_i32(input.second_width, 1, 40);
    let second_height = positive_i32(input.second_height, 1, 40);
    let x = i32::from(input.origin_x);
    let y = i32::from(input.origin_y);
    let second_x = x + first_width + gap;

    let points = vec![
        p(x, y),
        p(x + first_width, y),
        p(x + first_width, y + first_height),
        p(x, y + first_height),
        p(second_x, y),
        p(second_x + second_width, y),
        p(second_x + second_width, y + second_height),
        p(second_x, y + second_height),
    ];
    let constraints = [
        Constraint::new(0, 1),
        Constraint::new(1, 2),
        Constraint::new(2, 3),
        Constraint::new(3, 0),
        Constraint::new(4, 5),
        Constraint::new(5, 6),
        Constraint::new(6, 7),
        Constraint::new(7, 4),
    ];

    let outcome = hypertri::cdt::constrained_delaunay(&APPROX, &points, &constraints)
        .expect("disjoint rectangular cycles must triangulate");
    let triangulation = certified(outcome);
    certified(
        triangulation
            .validate(&APPROX)
            .expect("CDT topology must validate"),
    );
    certified(
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .expect("unprotected CDT edges must be locally Delaunay"),
    );
    for constraint in constraints {
        assert!(
            triangulation
                .triangles()
                .iter()
                .any(|triangle| triangle.contains(&constraint.from)
                    && triangle.contains(&constraint.to)),
            "every generated protected edge must appear in CDT triangles"
        );
    }

    let topology = certified(
        hypertri::cdt::constrained_triangulation_convex_hull(&APPROX, &points, &constraints)
            .expect("generated separated cycles must have exact constrained topology"),
    );
    for constraint in constraints {
        assert!(
            topology
                .iter()
                .any(|triangle| triangle.contains(&constraint.from)
                    && triangle.contains(&constraint.to)),
            "every generated protected edge must appear in topology-only triangles"
        );
    }
}

/// Place a fifth site inside the tetrahedron or on its sloping face and check the resulting four or three cells.
fn exercise_exact_nd_complex(input: RawInput) {
    let width = positive_i32(input.width, 2, 40);
    let height = positive_i32(input.height, 2, 40);
    let depth = positive_i32(input.second_height, 2, 40);
    let den = u64::from(input.tiny_den).saturating_add(2);
    let x = i32::from(input.origin_x);
    let y = i32::from(input.origin_y);

    let points = vec![
        point_d(&[r(i64::from(x)), r(i64::from(y)), r(0)]),
        point_d(&[r(i64::from(x + width)), r(i64::from(y)), r(0)]),
        point_d(&[r(i64::from(x)), r(i64::from(y + height)), r(0)]),
        point_d(&[r(i64::from(x)), r(i64::from(y)), r(i64::from(depth))]),
        point_d(&[
            q(i64::from(x * 4 + width), 4),
            q(i64::from(y * 4 + height), 4),
            q(i64::from(depth), den),
        ]),
    ];

    let outcome = hypertri::nd::delaunay_complex(&APPROX, &points)
        .expect("the four axis sites span a full-dimensional tetrahedron");
    let complex = certified(outcome);
    certified(
        complex
            .validate(&APPROX)
            .expect("exact ND Delaunay complex must validate"),
    );
    assert_eq!(complex.dimension(), 3);
    assert_eq!(complex.cells().len(), if den == 2 { 3 } else { 4 });
    for cell in complex.cells() {
        assert!(cell.indices().contains(&4));
        assert_eq!(cell.indices().len(), complex.dimension() + 1);
        assert!(
            cell.indices()
                .iter()
                .all(|&index| index < complex.points().len())
        );
    }
}

/// Map a byte into the half-open interval from min to min + span, for positive span.
fn positive_i32(value: u8, min: i32, span: i32) -> i32 {
    min + i32::from(value) % span
}

/// Select an integer in the nonempty inclusive interval by modular reduction.
fn bounded_i32(value: u8, min: i32, max_inclusive: i32) -> i32 {
    min + i32::from(value) % (max_inclusive - min + 1)
}

/// Embed integer coordinates as a planar site with exact components.
fn p(x: i32, y: i32) -> ExactPoint {
    point(Real::from(x), Real::from(y))
}

/// Pair two constructed real coordinates into a planar site.
fn point(x: Real, y: Real) -> ExactPoint {
    Point2::new(x, y)
}

/// Embed a rational coordinate. The fixture supplies a positive denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).expect("positive denominator"))
}

/// Embed a signed integer as an exact scalar for a spatial coordinate.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Copy the supplied coordinates into an owned spatial site.
fn point_d(coordinates: &[Real]) -> hypertri::nd::PointD {
    hypertri::nd::PointD::new(coordinates.to_vec())
}
