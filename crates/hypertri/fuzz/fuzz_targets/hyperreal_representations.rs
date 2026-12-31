//! Cross all 22 finite scalar recipes and four opaque expressions through
//! Hypertri. Require certified construction and validation for every selected
//! translation and compare the planar fans and spatial cells to their defining sites.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

/// Shared finite translations with their expected public structural categories.
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod representations;
use representations::fraction as rational;

use hyperreal::{Real, StructuralKind};
use hypertri::{
    Constraint, Point2, PointD, PolygonInput, PredicatePolicy, TriangulationContext,
    TriangulationOptions,
};
use libfuzzer_sys::fuzz_target;

/// Check each operation's own predicate receipt before inspecting its output.
#[path = "../../tests/support/certified.rs"]
mod certified;
use certified::certified;
/// Check complete cell sets against the incidence implied by the input geometry.
#[path = "../../tests/support/fixture_topology.rs"]
mod fixture_topology;
use fixture_topology::{assert_crossing, assert_tetrahedra};

/// Index checks shared with the representation fixtures and the topology fuzzer.
#[path = "../../tests/support/triangle_indices.rs"]
mod triangle_indices;
use triangle_indices::assert_triangle_indices;

/// Use the terminal-permitting policy for both construction and topology validation.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// The first seven input bytes. Missing positions default to zero.
#[derive(Clone, Copy, Debug)]
struct Input {
    /// Sets the rectangle width from 3 through 31.
    width: u8,
    /// Sets the rectangle height from 3 through 31.
    height: u8,
    /// Selects a strictly interior integer x offset.
    interior_x: u8,
    /// Selects a strictly interior integer y offset.
    interior_y: u8,
    /// Rotates the y translation relative to the x translation in the combined corpus.
    representation_stride: u8,
    /// Selects between one and eight steps in the recursive scalar recipe.
    graph_depth: u8,
    /// Selects the first operation in the cyclic six-operation graph sequence.
    graph_opcode: u8,
}

fuzz_target!(|data: &[u8]| {
    // Default missing bytes to zero so even libFuzzer's empty/minimal corpus
    // executes the complete finite representation inventory instead of being
    // rejected by a fixed-size `Arbitrary` decoder.
    let byte = |index| data.get(index).copied().unwrap_or(0);
    let input = Input {
        width: byte(0),
        height: byte(1),
        interior_x: byte(2),
        interior_y: byte(3),
        representation_stride: byte(4),
        graph_depth: byte(5),
        graph_opcode: byte(6),
    };
    let width = i64::from(input.width % 29) + 3;
    let height = i64::from(input.height % 29) + 3;
    let interior_x = i64::from(input.interior_x) % (width - 1) + 1;
    let interior_y = i64::from(input.interior_y) % (height - 1) + 1;
    let mut values = representative_values();
    values.extend(opaque_graph_values(input.graph_depth, input.graph_opcode));
    let stride = usize::from(input.representation_stride) % values.len();

    for (index, tx) in values.iter().enumerate() {
        // Every execution visits all 22 finite classes. Input bytes rotate the
        // second coordinate so libFuzzer reaches every ordered cross-class
        // pairing without an O(n^2) loop on each execution.
        let ty = &values[(index + stride) % values.len()];
        exercise_earcut(tx, ty, width, height);
        exercise_delaunay(tx, ty, width, height, interior_x, interior_y);
        exercise_crossing_constraint_cdt(tx, ty, width, height);
        exercise_nd_delaunay(tx, ty, width, height);
        exercise_runtime_selection(tx, ty, width, height);
    }
});

/// Clip the translated rectangle and check two complete triangles in the original index space.
fn exercise_earcut(tx: &Real, ty: &Real, width: i64, height: i64) {
    let vertices = rectangle(tx, ty, width, height);
    let outcome = hypertri::earcut(&APPROX, &vertices, &[]).expect("translated rectangle earcut");
    assert_triangle_indices(&certified(outcome), vertices.len(), 2);
}

/// Require four triangles on a rectangle with one interior site in both insertion schedules, then validate each result.
fn exercise_delaunay(
    tx: &Real,
    ty: &Real,
    width: i64,
    height: i64,
    interior_x: i64,
    interior_y: i64,
) {
    let points = vec![
        point(tx, ty, 0, 0),
        point(tx, ty, width, 0),
        point(tx, ty, width, height),
        point(tx, ty, 0, height),
        point(tx, ty, interior_x, interior_y),
    ];
    for outcome in [
        hypertri::cdt::delaunay(&APPROX, &points),
        hypertri::cdt::delaunay_spatial(&APPROX, &points),
    ] {
        let triangulation = certified(outcome.expect("translated exact Delaunay"));
        assert_eq!(triangulation.points(), points);
        fixture_topology::assert_fan(triangulation.triangles(), [0, 1, 2, 3]);
        certified(
            triangulation
                .validate(&APPROX)
                .expect("valid translated exact Delaunay"),
        );
    }
}

/// Cross the rectangle diagonals and require a fifth site, four protected subsegments and legal unprotected edges.
fn exercise_crossing_constraint_cdt(tx: &Real, ty: &Real, width: i64, height: i64) {
    let points = vec![
        point(tx, ty, 0, 0),
        point(tx, ty, width, height),
        point(tx, ty, 0, height),
        point(tx, ty, width, 0),
    ];
    let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
    let triangulation = certified(
        hypertri::cdt::constrained_delaunay(&APPROX, &points, &constraints)
            .expect("translated crossing constraints"),
    );
    assert_eq!(&triangulation.points()[..4], points);
    assert_crossing(&triangulation);
    certified(
        triangulation
            .validate(&APPROX)
            .expect("valid translated constrained topology"),
    );
    certified(
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .expect("valid translated constrained Delaunay edges"),
    );
}

/// Validate a 3D Delaunay complex on the four translated tetrahedron vertices and their barycenter.
fn exercise_nd_delaunay(tx: &Real, ty: &Real, width: i64, height: i64) {
    let tz = tx + ty;
    let point_d = |x, y, z| {
        PointD::new(vec![
            tx + Real::from(x),
            ty + Real::from(y),
            &tz + Real::from(z),
        ])
    };
    let points = vec![
        point_d(0, 0, 0),
        point_d(width, 0, 0),
        point_d(0, height, 0),
        point_d(0, 0, width + height),
        PointD::new(vec![
            tx + rational(width, 4),
            ty + rational(height, 4),
            &tz + rational(width + height, 4),
        ]),
    ];
    let complex = certified(
        hypertri::nd::delaunay_complex(&APPROX, &points).expect("translated exact N-D Delaunay"),
    );
    assert_eq!(complex.points(), points);
    assert_tetrahedra(&complex, true);
    certified(
        complex
            .validate(&APPROX)
            .expect("valid translated exact N-D topology"),
    );
}

/// Check the two triangles selected by default runtime dispatch for a hole-free rectangle.
fn exercise_runtime_selection(tx: &Real, ty: &Real, width: i64, height: i64) {
    let input = PolygonInput::new(rectangle(tx, ty, width, height), Vec::new());
    let outcome = hypertri::triangulate_polygon(&APPROX, &input, TriangulationOptions::default())
        .expect("translated runtime-selected triangulation");
    assert_triangle_indices(&certified(outcome), input.vertices().len(), 2);
}

/// Construct counterclockwise corners at positive integer width and height from the translated origin.
fn rectangle(tx: &Real, ty: &Real, width: i64, height: i64) -> Vec<Point2> {
    vec![
        point(tx, ty, 0, 0),
        point(tx, ty, width, 0),
        point(tx, ty, width, height),
        point(tx, ty, 0, height),
    ]
}

/// Add integer coordinates to independent exact scalar translations.
fn point(tx: &Real, ty: &Real, x: i64, y: i64) -> Point2 {
    Point2::new(tx + Real::from(x), ty + Real::from(y))
}

/// Rebuild and validate all 22 finite recipes in the same order as the timing and allocation fixtures.
fn representative_values() -> Vec<Real> {
    let cases = representations::optimized_certificate_representatives();
    assert_eq!(cases.len(), 22, "update the private Real class corpus");
    cases
        .into_iter()
        .map(|case| {
            assert_eq!(
                case.value.detailed_facts().symbolic.kind,
                case.public_kind,
                "{}",
                case.certificate
            );
            case.value
        })
        .collect()
}

/// Return sine, cosine, their Pythagorean identity residual and a bounded-depth recursive expression. The opaque tag describes storage, including for the exact zero residual.
fn opaque_graph_values(depth_seed: u8, opcode_seed: u8) -> Vec<Real> {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let identity_residual = &sine * &sine + &cosine * &cosine - Real::one();
    let mut recursive = &sine + &cosine;

    // Irrational graphs have no finite exhaustive inventory. Vary a bounded
    // DAG so the fuzzer explores depth, node sharing, unary kernels, and
    // binary composition in addition to the finite 22-class corpus.
    for level in 0..=usize::from(depth_seed % 8) {
        recursive = match (usize::from(opcode_seed) + level) % 6 {
            0 => recursive.sin(),
            1 => recursive.cos(),
            2 => recursive.exp().expect("bounded finite graph exponential"),
            3 => &recursive * &recursive + &sine,
            4 => &recursive + &cosine,
            5 => (&recursive * &sine) - &cosine,
            _ => unreachable!(),
        };
    }

    let values = vec![sine, cosine, identity_residual, recursive];
    assert!(
        values.iter().all(|value| {
            value.detailed_facts().symbolic.kind == StructuralKind::ComputableOpaque
        })
    );
    values
}
