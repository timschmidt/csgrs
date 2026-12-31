//! Exact geometry, topology, replay and policy regressions for the triangulation entry points.
#![cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]

#[cfg(feature = "cdt")]
use hypertri::Constraint;
use hypertri::{ExactPoint, Point2, PredicatePolicy, Rational, Real, TriangulationContext};
#[cfg(feature = "earcut")]
use proptest::prelude::*;

/// Require certified predicates when checking circuit partitions and replaying flips.
#[cfg(feature = "nd")]
const STRICT: TriangulationContext = TriangulationContext::new(PredicatePolicy::STRICT);

/// Allow the 512-bit terminal in fixtures that deliberately exercise that policy.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Lift integer pairs to exact planar sites without a floating conversion.
fn p(x: i32, y: i32) -> ExactPoint {
    Point2::new(Real::from(x), Real::from(y))
}

/// Check two integer circle rings yield hull triangulations using every site.
#[test]
#[cfg(feature = "cdt")]
fn exactcore_cocircular_rings_produce_complete_valid_delaunay_topology() {
    let rings: &[&[(i32, i32)]] = &[
        &[
            (5, 0),
            (4, 3),
            (3, 4),
            (0, 5),
            (-3, 4),
            (-4, 3),
            (-5, 0),
            (-4, -3),
            (-3, -4),
            (0, -5),
            (3, -4),
            (4, -3),
        ],
        &[
            (65, 0),
            (60, 25),
            (52, 39),
            (39, 52),
            (25, 60),
            (0, 65),
            (-25, 60),
            (-39, 52),
            (-52, 39),
            (-60, 25),
            (-65, 0),
            (-60, -25),
            (-52, -39),
            (-39, -52),
            (-25, -60),
            (0, -65),
            (25, -60),
            (39, -52),
            (52, -39),
            (60, -25),
        ],
    ];

    for ring in rings {
        let points = ring.iter().map(|&(x, y)| p(x, y)).collect::<Vec<_>>();
        assert_complete_valid_delaunay(&points, points.len() - 2);
    }
}

/// Form planar fixture coordinates from two separately specified exact ratios.
#[cfg(any(feature = "earcut", feature = "cdt"))]
fn q(xn: i64, xd: u64, yn: i64, yd: u64) -> ExactPoint {
    Point2::new(
        Real::from(Rational::fraction(xn, xd).unwrap()),
        Real::from(Rational::fraction(yn, yd).unwrap()),
    )
}

/// Check both Delaunay builders under both policies for the expected face count, complete site coverage and successful validation.
#[cfg(feature = "cdt")]
fn assert_complete_valid_delaunay(points: &[ExactPoint], expected_triangles: usize) {
    for context in [TriangulationContext::new(PredicatePolicy::STRICT), APPROX] {
        for outcome in [
            hypertri::cdt::delaunay(&context, points).unwrap(),
            hypertri::cdt::delaunay_spatial(&context, points).unwrap(),
        ] {
            let triangulation = outcome.value;
            assert_eq!(triangulation.triangles().len(), expected_triangles);
            assert!((0..points.len()).all(|index| {
                triangulation
                    .triangles()
                    .iter()
                    .any(|triangle| triangle.contains(&index))
            }));
            triangulation.validate(&context).unwrap();
        }
    }
}

/// Use successive rational rotations to exercise 24 cocircular sites with growing denominators.
#[test]
#[cfg(feature = "cdt")]
fn exactcore_pythagorean_circle_prefix_produces_complete_valid_delaunay_topology() {
    let mut numerator_x = 3_i64;
    let mut numerator_y = 4_i64;
    let mut denominator = 5_i64;
    let mut points = Vec::with_capacity(24);
    let mut last_triple = (0_i64, 0_i64, 1_i64);

    for _ in 0..24 {
        assert_eq!(
            i128::from(numerator_x).pow(2) + i128::from(numerator_y).pow(2),
            i128::from(denominator).pow(2),
        );
        points.push(q(
            numerator_x,
            denominator as u64,
            numerator_y,
            denominator as u64,
        ));
        last_triple = (numerator_x, numerator_y, denominator);
        (numerator_x, numerator_y, denominator) = (
            3 * numerator_x - 4 * numerator_y,
            4 * numerator_x + 3 * numerator_y,
            5 * denominator,
        );
    }

    assert_eq!(
        last_triple,
        (
            -57_540_563_024_581_727,
            -15_549_832_333_971_936,
            59_604_644_775_390_625,
        ),
    );
    assert_complete_valid_delaunay(&points, points.len() - 2);
}

/// Require eight triangles, including boundary midpoint sites, on decimal and scaled integer grids.
#[test]
#[cfg(feature = "cdt")]
fn exactcore_three_by_three_lattices_produce_complete_valid_delaunay_topology() {
    let decimal_lattice = [1_i64, 5, 9]
        .into_iter()
        .flat_map(|x| [1_i64, 5, 9].into_iter().map(move |y| q(x, 10, y, 10)))
        .collect::<Vec<_>>();
    let large_lattice = [100_000, 500_000, 900_000]
        .into_iter()
        .flat_map(|x| {
            [100_000, 500_000, 900_000]
                .into_iter()
                .map(move |y| p(x, y))
        })
        .collect::<Vec<_>>();

    // Eight boundary sites (including the four collinear edge midpoints) and
    // one interior site give 2n - 2 - h = 8 triangular faces.
    for points in [&decimal_lattice, &large_lattice] {
        assert_complete_valid_delaunay(points, 8);
    }
}

/// Preserve all four exact decimal sites across a separation below a binary64 ulp.
#[test]
#[cfg(feature = "cdt")]
fn exactcore_sub_ulp_decimal_quadrilateral_retains_all_sites() {
    /// Decimal scale placing the last two y coordinates one unit above their diagonals.
    const DENOMINATOR: u64 = 10_000_000_000_000_000;
    let points = vec![
        q(0, 1, 0, 1),
        q(1, 1, 1, 1),
        q(1, 1, 10_000_000_000_000_001, DENOMINATOR),
        q(2, 1, 20_000_000_000_000_001, DENOMINATOR),
    ];

    // The archived decimal separation is below one binary64 ulp at this
    // magnitude, but its two opposite exact orientations are +/- 10^-16.
    assert_eq!("1.0000000000000001".parse::<f64>().unwrap(), 1.0);
    assert_eq!("2.0000000000000001".parse::<f64>().unwrap(), 2.0);
    assert_complete_valid_delaunay(&points, 2);
}

/// Copy the supplied exact coordinates into an arbitrary-dimensional test site.
#[cfg(feature = "nd")]
fn point_d(values: &[Real]) -> hypertri::nd::PointD {
    hypertri::nd::PointD::new(values.to_vec())
}

/// Lift a signed integer fixture value into the kernel scalar.
#[cfg(feature = "nd")]
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Lift an exact ratio with nonzero denominator into the kernel scalar.
#[cfg(feature = "nd")]
fn rq(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Check cached structural facts for a polygon and its supplied ring boundaries.
#[test]
fn polygon_input_retains_ring_structural_facts() {
    let input = hypertri::PolygonInput::new(
        vec![
            p(0, 0),
            p(2, 0),
            p(2, 0),
            p(2, 2),
            p(0, 2),
            p(1, 1),
            p(1, 1),
            p(1, 2),
        ],
        vec![5],
    );

    let facts = input.facts();

    assert_eq!(facts.vertex_count, 8);
    assert_eq!(facts.ring_count, 2);
    assert!(facts.has_holes);
    assert_eq!(facts.exact_rational_coordinates, 16);
    assert_eq!(facts.rings[0].start, 0);
    assert_eq!(facts.rings[0].end, 5);
    assert_eq!(facts.rings[0].known_degenerate_edges, 1);
    assert_eq!(facts.rings[0].known_axis_aligned_edges, 4);
    assert_eq!(facts.rings[0].unknown_edge_zero_status, 0);
    assert_eq!(facts.rings[1].start, 5);
    assert_eq!(facts.rings[1].end, 8);
    assert_eq!(facts.rings[1].known_degenerate_edges, 1);
    assert_eq!(facts.rings[1].known_axis_aligned_edges, 2);
    assert_eq!(facts.rings[1].unknown_edge_zero_status, 0);
    assert_eq!(facts.known_degenerate_edge_count(), 2);
    assert_eq!(facts.unknown_edge_zero_status_count(), 0);
}

/// Require an interior rational point to subdivide a tetrahedron into its four incident cells.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_delaunay_stars_3d_simplex_around_rational_interior_point() {
    let points = vec![
        point_d(&[r(0), r(0), r(0)]),
        point_d(&[r(1), r(0), r(0)]),
        point_d(&[r(0), r(1), r(0)]),
        point_d(&[r(0), r(0), r(1)]),
        point_d(&[rq(1, 4), rq(1, 4), rq(1, 4)]),
    ];

    let complex = hypertri::nd::delaunay_complex(&APPROX, &points)
        .unwrap()
        .value;

    assert_eq!(complex.dimension(), 3);
    assert_eq!(complex.cells().len(), 4);
    assert!(
        complex
            .cells()
            .iter()
            .all(|cell| cell.indices().contains(&4))
    );
    complex.validate(&APPROX).unwrap();
}

/// Require a site in a boundary face to appear in the subdivision of the original tetrahedron.
#[test]
#[cfg(feature = "nd")]
fn exactcore_face_interior_site_subdivides_boundary_tetrahedron() {
    // exactCore's `chull/inputs/degen`: the last point is strictly inside the
    // face x + y + z = 11, so it must remain in the boundary subdivision.
    let points = vec![
        point_d(&[r(0), r(0), r(0)]),
        point_d(&[r(0), r(0), r(11)]),
        point_d(&[r(0), r(11), r(0)]),
        point_d(&[r(11), r(0), r(0)]),
        point_d(&[r(1), r(3), r(7)]),
    ];
    let expected = vec![vec![0, 1, 2, 4], vec![0, 1, 3, 4], vec![0, 2, 3, 4]];

    for context in [TriangulationContext::new(PredicatePolicy::STRICT), APPROX] {
        let complex = hypertri::nd::delaunay_complex(&context, &points)
            .unwrap()
            .value;
        let cells = complex
            .cells()
            .iter()
            .map(|cell| cell.indices().to_vec())
            .collect::<Vec<_>>();

        assert_eq!(cells, expected);
        complex.validate(&context).unwrap();
    }
}

/// Check the removed conflict cells and exposed facets against the insertion oracle's rebuilt complex.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_delaunay_oracle_insertion_reports_conflict_boundary() {
    let base = vec![
        point_d(&[r(0), r(0), r(0)]),
        point_d(&[r(1), r(0), r(0)]),
        point_d(&[r(0), r(1), r(0)]),
        point_d(&[r(0), r(0), r(1)]),
    ];
    let complex = hypertri::nd::delaunay_complex(&APPROX, &base)
        .unwrap()
        .value;

    let report = complex
        .insert_point_oracle(&APPROX, point_d(&[rq(1, 4), rq(1, 4), rq(1, 4)]))
        .unwrap()
        .value;

    assert_eq!(report.inserted_vertex(), 4);
    assert_eq!(report.old_cell_count(), 1);
    assert_eq!(report.conflict_cells().len(), 1);
    assert_eq!(report.boundary_facets().len(), 4);
    assert_eq!(report.new_cell_count(), 4);
    assert!(
        report
            .result()
            .cells()
            .iter()
            .all(|cell| cell.indices().contains(&4))
    );
    report.result().validate(&APPROX).unwrap();
}

/// Exercise cospherical ties in the exhaustive oracle, which retains every empty-sphere simplex.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_delaunay_preserves_cospherical_cells_as_complex() {
    let points = vec![
        point_d(&[r(0), r(0)]),
        point_d(&[r(1), r(0)]),
        point_d(&[r(1), r(1)]),
        point_d(&[r(0), r(1)]),
    ];

    let complex = hypertri::nd::delaunay_complex(&APPROX, &points)
        .unwrap()
        .value;

    assert_eq!(complex.dimension(), 2);
    assert_eq!(
        complex.cells().len(),
        4,
        "cospherical square is represented as a Delaunay complex, not an arbitrary float tie-break"
    );
    complex.validate(&APPROX).unwrap();
}

/// Check candidate cardinalities, replacement cells and the Delaunay verdict on a planar exchange.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_bistellar_flip_report_validates_circuit_and_delaunay_legality() {
    let points = vec![
        point_d(&[r(0), r(0)]),
        point_d(&[r(1), r(0)]),
        point_d(&[r(1), r(1)]),
        point_d(&[r(0), r(1)]),
    ];
    let complex = hypertri::nd::DelaunayComplex::from_parts(
        2,
        points,
        vec![
            hypertri::nd::Simplex::new(vec![0, 1, 2]),
            hypertri::nd::Simplex::new(vec![0, 2, 3]),
        ],
    );
    complex.validate(&APPROX).unwrap();

    let flip = hypertri::BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
    let report = complex.validate_bistellar_flip(&APPROX, &flip).value;

    assert!(report.is_valid(), "{report:?}");
    assert_eq!(report.p(), 2);
    assert_eq!(report.q(), 2);
    assert_eq!(report.removed_cells().len(), 2);
    assert_eq!(report.inserted_cells().len(), 2);
    assert!(!report.blocks_delaunay());

    let applied = complex.flip_oracle(&APPROX, &flip).unwrap().value;
    assert!(applied.validation().is_valid());
    assert_eq!(applied.result().cells().len(), 2);
    assert!(
        applied
            .result()
            .cells()
            .iter()
            .any(|cell| cell.indices() == [0, 1, 3])
    );
    assert!(
        applied
            .result()
            .cells()
            .iter()
            .any(|cell| cell.indices() == [1, 2, 3])
    );
    applied.result().validate(&APPROX).unwrap();

    let bad = hypertri::BistellarFlipD::new(vec![0, 1, 2, 3], vec![0, 1]);
    let bad_report = complex.validate_bistellar_flip(&APPROX, &bad).value;
    assert_eq!(
        bad_report.reason(),
        Some("D-dimensional flip removed cell is not present")
    );
}

/// Link two cells across their shared facet and verify the opposite slots are reciprocal.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_tds_validates_reciprocal_neighbor_facets() {
    let mut tds = hypertri::TriangulationDataStructureD::new(2).unwrap();
    let v0 = tds.add_finite_vertex(point_d(&[r(0), r(0)])).unwrap();
    let v1 = tds.add_finite_vertex(point_d(&[r(1), r(0)])).unwrap();
    let v2 = tds.add_finite_vertex(point_d(&[r(0), r(1)])).unwrap();
    let v3 = tds.add_finite_vertex(point_d(&[r(1), r(1)])).unwrap();

    let c0 = tds
        .add_cell(hypertri::Cell::new(
            vec![v0, v1, v2],
            vec![Some(hypertri::CellHandle::new(1)), None, None],
        ))
        .unwrap();
    let c1 = tds
        .add_cell(hypertri::Cell::new(
            vec![v3, v2, v1],
            vec![Some(c0), None, None],
        ))
        .unwrap();

    assert_eq!(c0, hypertri::CellHandle::new(0));
    assert_eq!(c1, hypertri::CellHandle::new(1));
    let facet = tds.facet(c0, 0).unwrap();
    assert_eq!(facet.opposite_vertex(), 0);
    assert_eq!(tds.facet_key(facet).unwrap().vertices(), &[v1, v2]);
    let report = tds.validate_combinatorial_report();
    assert!(report.is_valid(), "{report:?}");
    assert_eq!(report.dimension(), 2);
    assert_eq!(report.vertex_count(), 4);
    assert_eq!(report.cell_count(), 2);
    assert_eq!(report.facet_count(), 5);
    assert_eq!(report.interior_facet_count(), 2);
    assert_eq!(report.boundary_facet_count(), 4);
    tds.validate_combinatorial().unwrap();
    let manifold = tds.validate_manifold_report(hypertri::TdsBoundaryPolicyD::AllowBoundary);
    assert!(manifold.is_valid(), "{manifold:?}");
    assert_eq!(manifold.finite_facet_count(), 5);
    assert_eq!(manifold.interior_facet_count(), 1);
    assert_eq!(manifold.boundary_facet_count(), 4);
    assert_eq!(
        tds.validate_manifold(hypertri::TdsBoundaryPolicyD::Closed)
            .unwrap_err(),
        hypertri::Error::InvalidInput {
            reason: "finite facet has boundary degree under closed policy"
        }
    );
    let geometric = tds.validate_geometric_report(&APPROX).value;
    assert!(geometric.is_valid(), "{geometric:?}");
    assert_eq!(geometric.finite_cell_count(), 2);
    assert_eq!(geometric.cospherical_boundary_count(), 2);
    tds.validate_geometric(&APPROX).unwrap();
    hypertri::TriangulationD::new(tds).unwrap();
}

/// Keep affine dependence as a geometric violation on structurally admissible topology.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_tds_geometric_report_rejects_affinely_dependent_cell() {
    let mut tds = hypertri::TriangulationDataStructureD::new(2).unwrap();
    let v0 = tds.add_finite_vertex(point_d(&[r(0), r(0)])).unwrap();
    let v1 = tds.add_finite_vertex(point_d(&[r(1), r(0)])).unwrap();
    let v2 = tds.add_finite_vertex(point_d(&[r(2), r(0)])).unwrap();

    tds.add_cell(hypertri::Cell::new(
        vec![v0, v1, v2],
        vec![None, None, None],
    ))
    .unwrap();

    tds.validate_combinatorial().unwrap();
    let report = tds.validate_geometric_report(&APPROX).value;
    assert!(!report.is_valid());
    assert_eq!(report.finite_cell_count(), 1);
    assert!(
        report
            .violations()
            .iter()
            .any(|violation| violation.reason() == "D-dimensional simplex is affinely dependent")
    );
}

/// Reject a degree-two finite facet whose incident cells induce matching orientations.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_tds_manifold_report_rejects_same_induced_facet_orientation() {
    let mut tds = hypertri::TriangulationDataStructureD::new(2).unwrap();
    let v0 = tds.add_finite_vertex(point_d(&[r(0), r(0)])).unwrap();
    let v1 = tds.add_finite_vertex(point_d(&[r(1), r(0)])).unwrap();
    let v2 = tds.add_finite_vertex(point_d(&[r(0), r(1)])).unwrap();
    let v3 = tds.add_finite_vertex(point_d(&[r(1), r(1)])).unwrap();

    let c0 = tds
        .add_cell(hypertri::Cell::new(
            vec![v0, v1, v2],
            vec![Some(hypertri::CellHandle::new(1)), None, None],
        ))
        .unwrap();
    tds.add_cell(hypertri::Cell::new(
        vec![v3, v1, v2],
        vec![Some(c0), None, None],
    ))
    .unwrap();

    tds.validate_combinatorial().unwrap();
    let report = tds.validate_manifold_report(hypertri::TdsBoundaryPolicyD::AllowBoundary);
    assert!(!report.is_valid());
    assert!(
        report
            .violations()
            .iter()
            .any(|violation| violation.reason()
                == "adjacent cells have the same induced facet orientation")
    );
}

/// Report a missing reverse link between cells sharing a facet.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_tds_rejects_nonreciprocal_neighbor_links() {
    let mut tds = hypertri::TriangulationDataStructureD::new(2).unwrap();
    let v0 = tds.add_finite_vertex(point_d(&[r(0), r(0)])).unwrap();
    let v1 = tds.add_finite_vertex(point_d(&[r(1), r(0)])).unwrap();
    let v2 = tds.add_finite_vertex(point_d(&[r(0), r(1)])).unwrap();
    let v3 = tds.add_finite_vertex(point_d(&[r(1), r(1)])).unwrap();

    tds.add_cell(hypertri::Cell::new(
        vec![v0, v1, v2],
        vec![Some(hypertri::CellHandle::new(1)), None, None],
    ))
    .unwrap();
    tds.add_cell(hypertri::Cell::new(
        vec![v3, v2, v1],
        vec![None, None, None],
    ))
    .unwrap();

    let report = tds.validate_combinatorial_report();
    assert!(!report.is_valid());
    assert!(
        report
            .violations()
            .iter()
            .any(|violation| violation.reason() == "TDS neighbor link is not reciprocal")
    );
    assert_eq!(
        tds.validate_combinatorial().unwrap_err(),
        hypertri::Error::InvalidInput {
            reason: "TDS neighbor link is not reciprocal"
        }
    );
}

/// Reject repeated vertex handles and a hull marker inconsistent with its vertices.
#[test]
#[cfg(feature = "nd")]
fn exact_nd_tds_rejects_repeated_vertices_and_bad_infinite_status() {
    let mut tds = hypertri::TriangulationDataStructureD::new(2).unwrap();
    let v0 = tds.add_finite_vertex(point_d(&[r(0), r(0)])).unwrap();
    let v1 = tds.add_finite_vertex(point_d(&[r(1), r(0)])).unwrap();
    let inf = tds.add_infinite_vertex().unwrap();

    assert_eq!(
        tds.add_cell(hypertri::Cell::new(
            vec![v0, v0, v1],
            vec![None, None, None]
        ))
        .unwrap_err(),
        hypertri::Error::InvalidInput {
            reason: "TDS cell repeats a vertex handle"
        }
    );
    assert_eq!(
        tds.add_cell(hypertri::Cell::new(
            vec![v0, v1, inf],
            vec![None, None, None]
        ))
        .unwrap_err(),
        hypertri::Error::InvalidInput {
            reason: "TDS cell finite/infinite status does not match vertices"
        }
    );
    tds.add_cell(hypertri::Cell::with_infinite_status(
        vec![v0, v1, inf],
        vec![None, None, None],
        true,
    ))
    .unwrap();
    tds.validate_combinatorial().unwrap();
}

/// Exercise a rational spike small enough to disappear under coarse coordinate rounding.
#[test]
#[cfg(feature = "earcut")]
fn exact_earcut_keeps_tiny_rational_spike() {
    let vertices = vec![
        p(0, 0),
        q(1, 1_000_000_000_000, 1, 1_000_000_000_000_000),
        p(3, 0),
        p(3, 2),
        p(0, 2),
    ];

    let triangles = hypertri::earcut(&APPROX, &vertices, &[]).unwrap().value;

    assert_eq!(triangles.len(), 9);
}

/// Verify nonfinite binary coordinates fail at the exact input boundary.
#[test]
#[cfg(all(feature = "f64-interop", feature = "earcut"))]
fn f64_boundary_rejects_infinity_before_exact_lift() {
    let vertices = [[0.0, 0.0], [f64::INFINITY, 0.0], [1.0, 1.0]];

    let error = hypertri::f64::earcut(&APPROX, &vertices, &[]).unwrap_err();

    assert_eq!(
        error,
        hypertri::Error::InvalidInput {
            reason: "f64 coordinates must be finite"
        }
    );
}

/// Exercise exact lifting and triangulation on a larger collection of finite binary sites.
#[test]
#[cfg(all(feature = "f64-interop", feature = "cdt"))]
fn f64_delaunay_lifts_larger_point_set_to_exact_path() {
    let points = [
        [0.0, 0.0],
        [3.0, 0.0],
        [5.0, 2.0],
        [4.0, 5.0],
        [1.0, 4.0],
        [2.0, 2.0],
    ];

    let triangulation = hypertri::f64::delaunay(&APPROX, &points).unwrap().value;

    assert_eq!(triangulation.triangles().len(), 5);
    assert!(
        triangulation
            .triangles()
            .iter()
            .flatten()
            .all(|&index| index < points.len())
    );
}

/// Check index bounds and validity after spatial insertion of lifted binary coordinates.
#[test]
#[cfg(all(feature = "f64-interop", feature = "cdt"))]
fn f64_spatial_delaunay_lifts_and_preserves_input_indices() {
    let points = [
        [0.0, 0.0],
        [7.0, 1.0],
        [2.0, 6.0],
        [9.0, 8.0],
        [4.0, 3.0],
        [1.0, 9.0],
        [8.0, 4.0],
        [5.0, 10.0],
        [11.0, 2.0],
    ];

    let triangulation = hypertri::f64::delaunay_spatial(&APPROX, &points)
        .unwrap()
        .value;

    triangulation.validate(&APPROX).unwrap();
    assert!(
        triangulation
            .triangles()
            .iter()
            .flatten()
            .all(|&index| index < points.len())
    );
}

/// Check crossing constraints produce the exact intersection and four split edges.
#[test]
#[cfg(all(feature = "f64-interop", feature = "cdt"))]
fn f64_cdt_returns_inserted_intersection_point() {
    let points = [[0.0, 0.0], [2.0, 2.0], [0.0, 2.0], [2.0, 0.0]];
    let constraints = vec![Constraint::new(0, 1), Constraint::new(2, 3)];

    let triangulation = hypertri::f64::constrained_delaunay(&APPROX, &points, &constraints)
        .unwrap()
        .value;

    assert_eq!(triangulation.constraints(), constraints.as_slice());
    assert_eq!(
        triangulation.constraint_edges(),
        &[
            Constraint::new(0, 4),
            Constraint::new(4, 1),
            Constraint::new(2, 4),
            Constraint::new(4, 3),
        ]
    );
    assert_eq!(triangulation.points().len(), 5);
    assert_eq!(triangulation.points()[4], p(1, 1));
    assert!(
        triangulation
            .triangles()
            .iter()
            .flatten()
            .all(|&index| index < triangulation.points().len())
    );
}

/// Allow an unoriented constraint ring with one edge listed in reverse order.
#[test]
#[cfg(all(feature = "cdt", feature = "earcut"))]
fn cdt_closed_ring_accepts_reversed_constraint_edge() {
    let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
    let constraints = vec![
        Constraint::new(0, 1),
        Constraint::new(2, 1),
        Constraint::new(2, 3),
        Constraint::new(3, 0),
    ];

    let triangulation = hypertri::cdt::constrained_delaunay(&APPROX, &points, &constraints)
        .unwrap()
        .value;

    assert_eq!(triangulation.triangles().len(), 2);
}

/// Require an interior vertex at the crossing of two nearly horizontal rational constraints.
#[test]
#[cfg(feature = "cdt")]
fn cdt_splits_tiny_exact_rational_constraint_crossing() {
    let points = vec![
        p(0, 0),
        q(1, 1, 1, 1_000_000_000_000),
        q(0, 1, 1, 1_000_000_000_000),
        p(1, 0),
    ];
    let constraints = vec![Constraint::new(0, 1), Constraint::new(2, 3)];

    let triangulation = hypertri::cdt::constrained_delaunay(&APPROX, &points, &constraints)
        .unwrap()
        .value;

    assert_eq!(triangulation.constraints(), constraints.as_slice());
    assert_eq!(triangulation.points().len(), 5);
    assert_eq!(triangulation.points()[4], q(1, 2, 1, 2_000_000_000_000));
    assert_eq!(
        triangulation.constraint_edges(),
        &[
            Constraint::new(0, 4),
            Constraint::new(4, 1),
            Constraint::new(2, 4),
            Constraint::new(4, 3),
        ]
    );
    for edge in [
        Constraint::new(0, 4),
        Constraint::new(4, 1),
        Constraint::new(2, 4),
        Constraint::new(4, 3),
    ] {
        assert!(
            triangulation
                .triangles()
                .iter()
                .any(|triangle| triangle.contains(&edge.from) && triangle.contains(&edge.to))
        );
    }
}

/// Round-trip public topology and check the reconstructed polygon's derived ring facts.
#[test]
#[cfg(all(feature = "serde", feature = "cdt"))]
fn serde_roundtrips_public_topology_and_rebuilds_polygon_facts() {
    let input = hypertri::PolygonInput::new(vec![p(0, 0), p(4, 0), p(4, 3), p(0, 3)], vec![]);
    let encoded = serde_json::to_string(&input).unwrap();
    let decoded: hypertri::PolygonInput = serde_json::from_str(&encoded).unwrap();

    assert_eq!(decoded.vertices(), input.vertices());
    assert_eq!(decoded.hole_indices(), input.hole_indices());
    assert_eq!(decoded.facts(), input.facts());

    let triangulation =
        hypertri::cdt::constrained_delaunay(&APPROX, decoded.vertices(), &[Constraint::new(1, 3)])
            .unwrap()
            .value;
    let encoded = serde_json::to_string(&triangulation).unwrap();
    let decoded: hypertri::cdt::ConstrainedTriangulation = serde_json::from_str(&encoded).unwrap();

    decoded.validate(&APPROX).unwrap();
    assert_eq!(decoded.constraints(), triangulation.constraints());
    assert_eq!(decoded.constraint_edges(), triangulation.constraint_edges());
    assert_eq!(decoded.triangles(), triangulation.triangles());
}

/// Exercise the exact hole-bridge visibility test before ear clipping.
#[test]
#[cfg(feature = "earcut")]
fn exact_earcut_hole_bridge_uses_exact_visibility() {
    let vertices = vec![
        p(0, 0),
        p(6, 0),
        p(6, 4),
        p(0, 4),
        q(2, 1, 1, 1),
        q(4, 1, 1, 1),
        q(4, 1, 3, 1),
        q(2, 1, 3, 1),
    ];

    let triangles = hypertri::earcut(&APPROX, &vertices, &[4]).unwrap().value;

    assert_eq!(triangles.len(), 24);
    assert!(triangles.iter().all(|&index| index < vertices.len()));
}

/// Check automatic polygon dispatch reports its chosen algorithm and retained input facts.
#[cfg(all(feature = "runtime-select", feature = "earcut"))]
#[test]
fn runtime_auto_uses_compiled_boundary_preserving_path() {
    let input = hypertri::PolygonInput::new(vec![p(0, 0), p(1, 0), p(1, 1), p(0, 1)], vec![]);

    let (triangles, report) = hypertri::triangulate_polygon_with_report(
        &APPROX,
        &input,
        hypertri::TriangulationOptions::default(),
    )
    .unwrap()
    .value;
    assert_eq!(
        report.algorithm,
        hypertri::PolygonTriangulationAlgorithm::Earcut
    );
    assert_eq!(&report.facts, input.facts());
    assert!(report.facts.all_coordinates_exact_rational());

    assert_eq!(triangles.len(), 6);
}

/// Check explicit constrained Delaunay selection preserves the requested quality policy in the report.
#[cfg(all(feature = "runtime-select", feature = "cdt", feature = "earcut"))]
#[test]
fn runtime_can_choose_cdt_polygon_path_explicitly() {
    let input = hypertri::PolygonInput::new(vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)], vec![]);
    let options = hypertri::TriangulationOptions {
        algorithm: hypertri::PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        quality: hypertri::QualityPolicy::PreferDelaunay,
    };

    let (triangles, report) = hypertri::triangulate_polygon_with_report(&APPROX, &input, options)
        .unwrap()
        .value;
    assert_eq!(
        report.algorithm,
        hypertri::PolygonTriangulationAlgorithm::ConstrainedDelaunay
    );
    assert_eq!(report.quality, hypertri::QualityPolicy::PreferDelaunay);

    assert_eq!(triangles.len(), 6);
}

/// Use a degenerate ring edge to exercise automatic dispatch away from the constrained path.
#[cfg(all(feature = "runtime-select", feature = "cdt", feature = "earcut"))]
#[test]
fn runtime_auto_uses_polygon_facts_to_avoid_cdt_on_degenerate_ring_edges() {
    let input =
        hypertri::PolygonInput::new(vec![p(0, 0), p(2, 0), p(2, 0), p(2, 2), p(0, 2)], vec![]);
    let options = hypertri::TriangulationOptions {
        algorithm: hypertri::PolygonTriangulationAlgorithm::Auto,
        quality: hypertri::QualityPolicy::PreferDelaunay,
    };

    let (_, report) = hypertri::triangulate_polygon_with_report(&APPROX, &input, options)
        .unwrap()
        .value;

    assert_eq!(input.facts().known_degenerate_edge_count(), 1);
    assert_eq!(
        report.algorithm,
        hypertri::PolygonTriangulationAlgorithm::Earcut
    );
    assert_eq!(&report.facts, input.facts());
}

/// Check a polygon with a hole yields bounded indices on the explicitly selected constrained path.
#[cfg(all(feature = "runtime-select", feature = "cdt", feature = "earcut"))]
#[test]
fn runtime_cdt_polygon_path_supports_holes() {
    let input = hypertri::PolygonInput::new(
        vec![
            p(0, 0),
            p(6, 0),
            p(6, 6),
            p(0, 6),
            p(2, 2),
            p(4, 2),
            p(4, 4),
            p(2, 4),
        ],
        vec![4],
    );
    let options = hypertri::TriangulationOptions {
        algorithm: hypertri::PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        quality: hypertri::QualityPolicy::PreferDelaunay,
    };

    let triangles = hypertri::triangulate_polygon(&APPROX, &input, options)
        .unwrap()
        .value;

    assert_eq!(triangles.len(), 24);
    assert!(
        triangles
            .iter()
            .all(|&index| index < input.vertices().len())
    );
}

#[cfg(feature = "earcut")]
proptest! {
    #![proptest_config(ProptestConfig {
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    /// Generate translated rectangles and check triangle indices and containment-stage accounting.
    #[test]
    fn exact_earcut_rectangles_keep_valid_index_topology(
        x in -1_000i32..1_000,
        y in -1_000i32..1_000,
        width in 1i32..1_000,
        height in 1i32..1_000,
    ) {
        let vertices = vec![
            p(x, y),
            p(x + width, y),
            p(x + width, y + height),
            p(x, y + height),
        ];

        let triangles = hypertri::earcut(&APPROX, &vertices, &[]).unwrap().value;
        let report = hypertri::earcut_report(&APPROX, &vertices, &[])
            .unwrap()
            .value;

        prop_assert_eq!(&report.triangles, &triangles);
        prop_assert_eq!(triangles.len(), 6);
        prop_assert!(
            report.diagnostics.containment_convex_rejects
                + report.diagnostics.containment_bbox_rejects
                + report.diagnostics.containment_tests
                <= report.diagnostics.containment_candidates,
            "containment diagnostic stages must account for no more than the candidates scanned"
        );
        prop_assert_eq!(
            report.diagnostics.containment_prepared_reflex_lookups,
            report.diagnostics.containment_candidates,
            "every scanned containment candidate should use the prepared reflex/convex table"
        );
        for triangle in triangles.as_chunks::<3>().0 {
            prop_assert!(triangle.iter().all(|&index| index < vertices.len()));
            prop_assert_ne!(triangle[0], triangle[1]);
            prop_assert_ne!(triangle[1], triangle[2]);
            prop_assert_ne!(triangle[2], triangle[0]);
        }
    }

    /// Generate rectangular holes and check eight triangles and containment diagnostics for every case.
    #[test]
    fn exact_earcut_rectangular_holes_keep_valid_index_topology(
        width in 5i32..100,
        height in 5i32..100,
        hole_x in 1i32..3,
        hole_y in 1i32..3,
    ) {
        let vertices = vec![
            p(0, 0),
            p(width, 0),
            p(width, height),
            p(0, height),
            p(hole_x, hole_y),
            p(width - 1, hole_y),
            p(width - 1, height - 1),
            p(hole_x, height - 1),
        ];

        let triangles = hypertri::earcut(&APPROX, &vertices, &[4]).unwrap().value;
        let report = hypertri::earcut_report(&APPROX, &vertices, &[4])
            .unwrap()
            .value;

        prop_assert_eq!(&report.triangles, &triangles);
        prop_assert_eq!(triangles.len(), 24);
        prop_assert!(
            report.diagnostics.containment_convex_rejects
                + report.diagnostics.containment_bbox_rejects
                + report.diagnostics.containment_tests
                <= report.diagnostics.containment_candidates,
            "containment diagnostic stages must account for no more than the candidates scanned"
        );
        prop_assert_eq!(
            report.diagnostics.containment_prepared_reflex_lookups,
            report.diagnostics.containment_candidates,
            "every scanned containment candidate should use the prepared reflex/convex table"
        );
        for triangle in triangles.as_chunks::<3>().0 {
            prop_assert!(triangle.iter().all(|&index| index < vertices.len()));
            prop_assert_ne!(triangle[0], triangle[1]);
            prop_assert_ne!(triangle[1], triangle[2]);
            prop_assert_ne!(triangle[2], triangle[0]);
        }
    }
}

/// Retain the unknown edge count when a trigonometric identity lacks a structural zero decision.
#[test]
fn polygon_input_counts_edges_with_unknown_zero_status() {
    // sin(2e) - 2 sin(e) cos(e) + 1 is exactly one. Each incident
    // edge has an unresolved x difference in the structural scan.
    // Its y difference is known, even on the vertical edge.
    let e = Real::e();
    let one = (Real::from(2) * e.clone()).sin() - Real::from(2) * e.clone().sin() * e.cos()
        + Real::from(1);
    let input = hypertri::PolygonInput::new(
        vec![p(0, 0), Point2::new(one, Real::from(0)), p(1, 1)],
        vec![],
    );
    let facts = input.facts();
    assert_eq!(facts.rings[0].unknown_edge_zero_status, 2);
    assert_eq!(facts.rings[0].known_degenerate_edges, 0);
    assert_eq!(facts.unknown_edge_zero_status_count(), 2);
}

/// Reject an initial repeated site before triangulating the remaining simple ring.
#[test]
#[cfg(feature = "earcut")]
fn simple_ring_rejects_a_zero_length_first_edge() {
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let result =
        hypertri::triangulate_simple_ring(&context, &[p(0, 0), p(0, 0), p(2, 0), p(2, 2), p(0, 2)]);
    assert!(
        matches!(
            result,
            Err(hypertri::Error::InvalidInput {
                reason: "simple ring has a zero-length edge"
            })
        ),
        "{result:?}"
    );
}

/// Require a typed collinearity error when a convex-hull triangulation has no full-dimensional cell.
#[test]
#[cfg(feature = "cdt")]
fn topological_triangulation_rejects_collinear_point_sets() {
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let points = [p(0, 0), p(1, 0), p(2, 0), p(3, 0)];
    let result = hypertri::cdt::constrained_triangulation_convex_hull(&context, &points, &[]);
    assert!(matches!(
        result,
        Err(hypertri::Error::InvalidInput {
            reason: "point set is collinear"
        })
    ));
}

/// All four points have the same circumcircle. Only opposite diagonals partition
/// the same square. A one-to-three replacement would extend a triangle's image.
#[test]
#[cfg(feature = "nd")]
fn cocircular_flip_preserves_the_selected_region() {
    use hypertri::{BistellarFlipD, DelaunayComplex, Simplex};
    let points = [(0, 0), (2, 0), (2, 2), (0, 2)].map(|(x, y)| point_d(&[r(x), r(y)]));
    for mask in 1u8..15 {
        let omitted: Vec<_> = (0..4).filter(|&i| mask & (1 << i) != 0).collect();
        let cells = omitted
            .iter()
            .map(|i| Simplex::new((0..4).filter(|j| j != i).collect()))
            .collect();
        let complex = DelaunayComplex::from_parts(2, points.to_vec(), cells);
        let flip = BistellarFlipD::new(vec![3, 1, 2, 0], omitted);
        for policy in [STRICT, APPROX] {
            let valid = matches!(mask, 0b0101 | 0b1010);
            let report = complex.validate_bistellar_flip(&policy, &flip);
            assert_eq!(report.value.is_valid(), valid, "partition {mask:04b}");
            let applied = complex.flip_oracle(&policy, &flip);
            assert_eq!(applied.is_ok(), valid, "partition {mask:04b}");
            if let Ok(applied) = applied {
                let reverse = BistellarFlipD::new(
                    vec![0, 1, 2, 3],
                    (0..4).filter(|&i| mask & (1 << i) == 0).collect(),
                );
                let restored = applied
                    .value
                    .result()
                    .flip_oracle(&policy, &reverse)
                    .unwrap();
                assert_eq!(restored.value.result().cells().len(), 2);
                for cell in complex.cells() {
                    assert!(restored.value.result().cells().contains(cell));
                }
            }
        }
    }
}

/// In a cospherical triangular bipyramid the two tetrahedra on the equator
/// exchange with the three tetrahedra on the polar edge in either direction.
#[test]
#[cfg(feature = "nd")]
fn cospherical_bipyramid_has_two_complementary_tetrahedralizations() {
    use hypertri::{BistellarFlipD, DelaunayComplex, Simplex};
    let points =
        [[0, 0, 5], [5, 0, 0], [-3, 4, 0], [0, 0, -5], [-3, -4, 0]].map(|xyz| point_d(&xyz.map(r)));
    let poles = [0, 3];
    let tetra = |i| Simplex::new((0..5).filter(|&j| i != j).collect());
    let complex = DelaunayComplex::from_parts(3, points.to_vec(), poles.map(tetra).to_vec());
    let circuit = vec![4, 0, 2, 3, 1];
    let flipped = complex
        .flip_oracle(
            &STRICT,
            &BistellarFlipD::new(circuit.clone(), poles.to_vec()),
        )
        .unwrap()
        .value;
    let equator = [1, 2, 4];
    assert_eq!(flipped.result().cells().len(), 3);
    for cell in equator.map(tetra) {
        assert!(flipped.result().cells().contains(&cell));
    }
    let restored = flipped
        .result()
        .flip_oracle(
            &STRICT,
            &BistellarFlipD::new(circuit.clone(), equator.to_vec()),
        )
        .unwrap();
    for cell in complex.cells() {
        assert!(restored.value.result().cells().contains(cell));
    }
    assert!(
        !complex
            .validate_bistellar_flip(&STRICT, &BistellarFlipD::new(circuit, vec![0]))
            .value
            .is_valid()
    );
}

/// A local diagonal exchange requires the complete star and an absent replacement edge,
/// including on complexes assembled directly from public buffers.
#[cfg(feature = "nd")]
#[test]
fn flip_rejects_conflicting_incidence_and_unrepresentable_arity() {
    use hypertri::{BistellarFlipD, DelaunayComplex, Error, Simplex};
    let points = [(0, 0), (2, 0), (2, 2), (0, 2), (4, 4)].map(|(x, y)| point_d(&[r(x), r(y)]));
    let flip = BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
    for conflict in [[0, 2, 4], [1, 3, 4], [2, 1, 0]] {
        let complex = DelaunayComplex::from_parts(
            2,
            points.to_vec(),
            [[0, 1, 2], [2, 3, 0], conflict]
                .map(|v| Simplex::new(v.to_vec()))
                .to_vec(),
        );
        let report = complex.validate_bistellar_flip(&STRICT, &flip);
        assert_eq!(
            report.value.reason(),
            Some("D-dimensional flip conflicts with existing incident cells")
        );
        assert!(matches!(
            complex.flip_oracle(&STRICT, &flip),
            Err(Error::InvalidInput { .. })
        ));
    }
    let malformed = DelaunayComplex::from_parts(usize::MAX, points.to_vec(), vec![]);
    assert_eq!(
        malformed
            .validate_bistellar_flip(&STRICT, &flip)
            .value
            .reason(),
        Some("D-dimensional flip circuit has wrong arity")
    );
}

/// Check site coverage, oriented area and split edges in both the polygon and convex-hull feature configurations.
#[cfg(feature = "cdt")]
#[test]
fn closed_constraint_domain_keeps_all_material_sites() {
    let coords = [
        [0, 0],
        [12, 0],
        [12, 12],
        [0, 12],
        [4, 4],
        [8, 4],
        [8, 8],
        [4, 8],
        [2, 2],
        [6, 6],
        [13, 1],
        [6, 0],
    ];
    let points = coords.map(|[x, y]| p(x, y));
    let constraints = [
        (4, 5),
        (6, 5),
        (0, 1),
        (3, 0),
        (2, 3),
        (7, 6),
        (4, 7),
        (1, 2),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = TriangulationContext::new(policy);
        let result = hypertri::cdt::constrained_delaunay(&ctx, &points, &constraints).unwrap();
        assert_eq!(
            result.certainty,
            hypertri::TriangulationCertainty::Certified
        );
        #[cfg(feature = "f64-interop")]
        assert_eq!(
            hypertri::f64::constrained_delaunay(
                &ctx,
                &coords.map(|p| p.map(f64::from)),
                &constraints
            )
            .unwrap(),
            result
        );
        let mesh = result.value;
        assert_eq!(mesh.points(), points);
        assert_eq!(mesh.constraints(), constraints);
        let (expected_faces, expected_area2, expected_used) = if cfg!(feature = "earcut") {
            // Nine boundary sites, one material site and one hole. Doubled area is 2(144 - 16).
            (
                11,
                256,
                [
                    true, true, true, true, true, true, true, true, true, false, false, true,
                ],
            )
        } else {
            // Twelve sites, six on the hull. The exterior site adds a triangle of area six.
            (16, 300, [true; 12])
        };
        assert_eq!(mesh.triangles().len(), expected_faces);
        let mut area2 = 0;
        let mut used = [false; 12];
        for &[a, b, c] in mesh.triangles() {
            let [[x, y], [u, v], [s, t]] = [coords[a], coords[b], coords[c]];
            let cross = (u - x) * (t - y) - (v - y) * (s - x);
            assert!(cross > 0);
            area2 += cross;
            for i in [a, b, c] {
                used[i] = true;
            }
        }
        assert_eq!(area2, expected_area2);
        assert_eq!(used, expected_used);
        assert_eq!(mesh.constraint_edges().len(), 9);
        for [a, b] in [[0, 11], [11, 1]] {
            assert!(
                mesh.constraint_edges()
                    .iter()
                    .any(|edge| [edge.from, edge.to] == [a, b] || [edge.from, edge.to] == [b, a])
            );
        }
        assert_eq!(
            mesh.validate(&ctx).unwrap().certainty,
            hypertri::TriangulationCertainty::Certified
        );
        assert_eq!(
            mesh.validate_unconstrained_edges_are_delaunay(&ctx)
                .unwrap()
                .certainty,
            hypertri::TriangulationCertainty::Certified
        );
    }
}

/// A strictly illegal interior diagonal must flip regardless of which boundary edge starts the cycle.
#[cfg(all(feature = "earcut", feature = "cdt"))]
#[test]
fn closed_constraint_domain_uses_the_legal_diagonal() {
    let points = [p(0, 0), p(4, 0), p(4, 4), p(0, 1)];
    let mut edges = [
        Constraint::new(0, 1),
        Constraint::new(1, 2),
        Constraint::new(2, 3),
        Constraint::new(3, 0),
    ];
    for _ in 0..4 {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let ctx = TriangulationContext::new(policy);
            let result = hypertri::cdt::constrained_delaunay(&ctx, &points, &edges).unwrap();
            assert_eq!(
                result.certainty,
                hypertri::TriangulationCertainty::Certified
            );
            let mut faces = result.value.triangles().to_vec();
            for face in &mut faces {
                face.sort_unstable();
            }
            faces.sort_unstable();
            assert_eq!(faces, [[0, 1, 3], [1, 2, 3]]);
        }
        edges.rotate_left(1);
    }
}

/// Sites before and after the ring in the caller array must survive insertion and legalization with retained adjacency.
#[cfg(all(feature = "earcut", feature = "cdt"))]
#[test]
fn closed_constraint_domain_preserves_dense_site_indices() {
    let mut points = vec![p(-1, 0), p(1, 1), p(0, 0), p(12, 0), p(12, 12), p(0, 12)];
    for x in 1..=4 {
        for y in 1..=4 {
            points.push(p(2 * x, 2 * y));
        }
    }
    let ring = [
        Constraint::new(2, 3),
        Constraint::new(3, 4),
        Constraint::new(4, 5),
        Constraint::new(5, 2),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = TriangulationContext::new(policy);
        let result = hypertri::cdt::constrained_delaunay(&ctx, &points, &ring).unwrap();
        assert_eq!(
            result.certainty,
            hypertri::TriangulationCertainty::Certified
        );
        let mesh = result.value;
        // Four hull sites and seventeen interior sites give 2*21 - 2 - 4 faces.
        assert_eq!(mesh.triangles().len(), 36);
        assert_eq!(mesh.points(), points);
        assert_eq!(mesh.constraint_edges().len(), 4);
        for index in 0..points.len() {
            assert_eq!(
                mesh.triangles().iter().any(|t| t.contains(&index)),
                index != 0
            );
        }
        assert_eq!(
            mesh.validate_unconstrained_edges_are_delaunay(&ctx)
                .unwrap()
                .certainty,
            hypertri::TriangulationCertainty::Certified
        );
    }
}

/// Four distinct collinear sites, like three and five, have no
/// positive-area simplex. All indices must survive in the point table.
#[test]
#[cfg(feature = "cdt")]
fn collinear_delaunay_preserves_every_site_without_faces() {
    use hypertri::{TriangulationCertainty::Certified, cdt};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = TriangulationContext::new(policy);
        for (dx, dy) in [(0, 1), (1, 0), (-2, 3)] {
            let sites = [2, -1, 0, 4, 3].map(|k| p(5 + dx * k, 7 + dy * k));
            for count in [3, 4, 5] {
                let points = &sites[..count];
                for build in [cdt::delaunay, cdt::delaunay_spatial] {
                    let result = build(&context, points).unwrap();
                    assert_eq!(result.certainty, Certified);
                    assert_eq!(result.value.points(), points);
                    assert!(result.value.triangles().is_empty());
                    assert_eq!(
                        result.value.validate(&context).unwrap().certainty,
                        Certified
                    );
                }
                for build in [
                    cdt::constrained_delaunay,
                    cdt::constrained_delaunay_convex_hull,
                ] {
                    let result = build(&context, points, &[]).unwrap();
                    assert_eq!(result.certainty, Certified);
                    assert_eq!(result.value.points(), points);
                    assert!(result.value.constraint_edges().is_empty());
                    assert!(result.value.triangles().is_empty());
                    assert_eq!(
                        result
                            .value
                            .validate_unconstrained_edges_are_delaunay(&context)
                            .unwrap()
                            .certainty,
                        Certified
                    );
                    assert_eq!(
                        build(&context, points, &[Constraint::new(1, 2)]).unwrap_err(),
                        hypertri::Error::InvalidInput {
                            reason: if count == 4 {
                                "four-point set is degenerate"
                            } else {
                                "constraint endpoint is absent from triangulation topology"
                            }
                        }
                    );
                }
            }
        }
    }
}

/// A vertical dyadic line in unsorted input order survives the finite
/// binary64 adapters without reindexing or inventing a diagonal.
#[cfg(all(feature = "cdt", feature = "f64-interop"))]
#[test]
fn binary64_collinear_quad_preserves_input_order() {
    use hypertri::{TriangulationCertainty::Certified, f64};
    let sites = [[0.5, 1.5], [0.5, -1.0], [0.5, 0.5], [0.5, 0.0]];
    let exact = [3, -2, 1, 0].map(|y| q(1, 2, y, 2));
    for context in [TriangulationContext::new(PredicatePolicy::STRICT), APPROX] {
        for build in [f64::delaunay, f64::delaunay_spatial] {
            let outcome = build(&context, &sites).unwrap();
            assert_eq!(outcome.certainty, Certified);
            assert_eq!(outcome.value.points(), exact);
            assert!(outcome.value.triangles().is_empty());
        }
        let outcome = f64::constrained_delaunay(&context, &sites, &[]).unwrap();
        assert_eq!(outcome.certainty, Certified);
        assert_eq!(outcome.value.points(), exact);
        assert!(outcome.value.triangles().is_empty());
    }
}

/// Planarization orders both sloping and vertical sides by increasing
/// coordinate. The preplanarized hull entry preserves the input pairs.
#[cfg(feature = "cdt")]
#[test]
fn protected_edge_order_is_separate_from_caller_direction() {
    use hypertri::{TriangulationCertainty::Certified, cdt};
    let points = [p(3, 1), p(0, 0), p(0, 4)];
    let authored = [Constraint::new(0, 1), Constraint::new(2, 1)];
    let ordered = [Constraint::new(1, 0), Constraint::new(1, 2)];
    for context in [TriangulationContext::new(PredicatePolicy::STRICT), APPROX] {
        let split = cdt::constrained_delaunay(&context, &points, &authored).unwrap();
        let hull = cdt::constrained_delaunay_convex_hull(&context, &points, &authored).unwrap();
        for (outcome, expected) in [(split, ordered), (hull, authored)] {
            assert_eq!(outcome.certainty, Certified);
            let mesh = outcome.value;
            assert_eq!(mesh.points(), points);
            assert_eq!(mesh.constraints(), authored);
            assert_eq!(mesh.constraint_edges(), expected);
            assert_eq!(mesh.validate(&context).unwrap().certainty, Certified);
            let (_, original, protected, _) = mesh.into_parts_with_constraint_edges();
            assert_eq!(original, authored);
            assert_eq!(protected, expected);
        }
    }
}
