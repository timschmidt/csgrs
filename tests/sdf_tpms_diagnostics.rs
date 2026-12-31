//! Native sampled-field coordinates, diagnostic previews and downstream mesh fixtures.
//! Independent rational plane expectations complement shared-path comparisons;
//! indexed closure and lossy volume checks do not establish analytic fidelity.

use csgrs::solid::{self, SolidExt};
use hyperlattice::{Point3, Real};
use hyperlimit::{Point3 as HPoint3, PredicatePolicy};
use hypermesh::{MeshCertainty, MeshContext};
use hyperreal::Rational;
use hypersdf::SdfExpr;
use std::collections::HashMap;

/// Promote a finite binary64 fixture value exactly, without decimal interpretation.
fn r(value: f64) -> Real {
    Real::try_from(value).expect("test values must be finite")
}

/// Native point with exactly promoted binary64 coordinates.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Exact rational fixture with a nonzero denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).expect("exact test rational"))
}

/// Hypersdf point with exactly promoted binary64 coordinates.
fn hp3(x: f64, y: f64, z: f64) -> HPoint3 {
    HPoint3::new(r(x), r(y), r(z))
}

/// Exact `10^-400`, below the positive binary64 range.
fn tiny_exact_real() -> Real {
    let denominator = format!("1{}", "0".repeat(400));
    Real::from(
        format!("1/{denominator}")
            .parse::<Rational>()
            .expect("exact test rational"),
    )
}

/// Exact `10^400`, above the finite binary64 range.
fn huge_exact_real() -> Real {
    Real::from(
        format!("1{}", "0".repeat(400))
            .parse::<Rational>()
            .expect("exact test integer"),
    )
}

/// Report non-two edge valence, same-direction edge pairs, and outgoing/incoming
/// degrees at vertices of non-two-valence edges. Uses indices, not exact geometry;
/// the degree list follows unspecified hash iteration order and is diagnostic only.
fn edge_defects(mesh: &hypermesh::TriangleMesh) -> (usize, usize, Vec<(usize, usize)>) {
    let mut edges = HashMap::<(usize, usize), (usize, isize)>::new();
    let mut directed = Vec::new();
    for triangle in mesh.triangles.iter() {
        for [a, b] in [
            [triangle.v0, triangle.v1],
            [triangle.v1, triangle.v2],
            [triangle.v2, triangle.v0],
        ] {
            let key = if a < b { (a, b) } else { (b, a) };
            let entry = edges.entry(key).or_default();
            entry.0 += 1;
            entry.1 += if a < b { 1 } else { -1 };
            directed.push((a, b));
        }
    }
    let boundary = directed
        .into_iter()
        .filter(|(a, b)| edges[&((*a).min(*b), (*a).max(*b))].0 != 2)
        .collect::<Vec<_>>();
    let mut degree = HashMap::<usize, (usize, usize)>::new();
    for &(a, b) in &boundary {
        degree.entry(a).or_default().0 += 1;
        degree.entry(b).or_default().1 += 1;
    }
    (
        edges.values().filter(|(count, _)| *count != 2).count(),
        edges
            .values()
            .filter(|(count, direction)| *count == 2 && *direction != 0)
            .count(),
        degree.into_values().collect(),
    )
}

/// Lossy coordinate bounds of endpoints on non-two-valence indexed edges.
/// Leaves positive/negative infinity sentinels when no such edge exists; requires
/// all visited coordinates to have finite projections. Used in failure messages.
fn boundary_bounds(mesh: &hypermesh::TriangleMesh) -> ([f64; 3], [f64; 3]) {
    let mut edges = HashMap::<(usize, usize), usize>::new();
    for triangle in mesh.triangles.iter() {
        for [a, b] in [
            [triangle.v0, triangle.v1],
            [triangle.v1, triangle.v2],
            [triangle.v2, triangle.v0],
        ] {
            *edges.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut mins = [f64::INFINITY; 3];
    let mut maxs = [f64::NEG_INFINITY; 3];
    for ((a, b), count) in edges {
        if count == 2 {
            continue;
        }
        for index in [a, b] {
            let point = &mesh.positions[index];
            for (axis, value) in [point.x.clone(), point.y.clone(), point.z.clone()]
                .into_iter()
                .enumerate()
            {
                let value = value.to_f64_lossy().expect("finite test mesh");
                mins[axis] = mins[axis].min(value);
                maxs[axis] = maxs[axis].max(value);
            }
        }
    }
    (mins, maxs)
}

/// Count extra occurrences of unordered index triples, ignoring winding and
/// coordinate equality. Used only as a failure diagnostic.
fn duplicate_triangles(mesh: &hypermesh::TriangleMesh) -> usize {
    let mut counts = HashMap::new();
    for triangle in mesh.triangles.iter() {
        let mut vertices = triangle.indices();
        vertices.sort_unstable();
        *counts.entry(vertices).or_insert(0usize) += 1;
    }
    counts.values().map(|count| count.saturating_sub(1)).sum()
}

/// Sum projected signed tetrahedral contributions divided by six, omitting terms
/// without finite projections. Supplies a diagnostic sign, not an exact volume proof.
fn signed_volume(mesh: &hypermesh::TriangleMesh) -> f64 {
    mesh.triangles
        .iter()
        .filter_map(|triangle| {
            let a = mesh.positions[triangle.v0].to_vector();
            let b = mesh.positions[triangle.v1].to_vector();
            let c = mesh.positions[triangle.v2].to_vector();
            a.dot(&b.cross(&c)).to_f64_lossy()
        })
        .sum::<f64>()
        / 6.0
}

/// The sampled norm-field fixture emits triangles with paired oriented index edges.
#[test]
fn sdf_native_real_surface_nets_produces_closed_mesh() {
    let mesh = solid::sdf(
        |p| p.to_vector().magnitude().expect("rational grid distance") - r(0.6),
        (8, 8, 8),
        p3(-1.0, -1.0, -1.0),
        p3(1.0, 1.0, 1.0),
        r(0.0),
    )
    .expect("valid SDF fixture");

    assert!(!mesh.triangles.is_empty());
    assert!(mesh.has_paired_indexed_edges().unwrap());
}

/// Sub-binary64 field magnitudes retain the independent plane X = 1/3, exact
/// unshifted extrema and expected sign counts. Callback/expression rows and
/// preview reports are also compared, without treating shared paths as independent.
#[test]
fn sdf_expr_preserves_exact_signs_below_float_range() {
    let tiny = tiny_exact_real();
    let closure_scale = tiny.clone();
    let expected_max = tiny.clone();
    let surface_x = q(1, 3);
    let iso = surface_x.clone() * tiny.clone();
    let closure_mesh = solid::sdf(
        move |point| &point.x * &closure_scale,
        (9, 9, 9),
        p3(-1.0, -1.0, -1.0),
        p3(1.0, 1.0, 1.0),
        iso.clone(),
    )
    .expect("valid SDF fixture");
    let solid::SampledMesh {
        mesh: expression_mesh,
        diagnostics: Some(diagnostics),
    } = solid::sdf_expr_with_context(
        SdfExpr::x().mul_expr(SdfExpr::constant(tiny)),
        (9, 9, 9),
        p3(-1.0, -1.0, -1.0),
        p3(1.0, 1.0, 1.0),
        iso,
        csgrs::GeometryContext::STRICT,
        csgrs::solid::SampleOptions::with_diagnostics(),
    )
    .map(|outcome| outcome.value)
    .expect("valid SDF fixture")
    else {
        panic!("requested diagnostics must be returned");
    };

    assert!(!closure_mesh.triangles.is_empty());
    assert_eq!(expression_mesh, closure_mesh);
    assert!(
        expression_mesh
            .positions
            .iter()
            .all(|position| position.x == surface_x)
    );
    assert_eq!(diagnostics.negative_sample_count, 6 * 9 * 9);
    assert_eq!(diagnostics.zero_sample_count, 0);
    assert_eq!(diagnostics.positive_sample_count, 3 * 9 * 9);
    assert_eq!(diagnostics.non_finite_sample_count, 0);
    assert_eq!(diagnostics.min_finite_value, Some(-expected_max.clone()));
    assert_eq!(diagnostics.max_finite_value, Some(expected_max));

    let preview = diagnostics
        .hypersdf_preview
        .as_ref()
        .expect("retained expression preview diagnostics");
    assert!(preview.is_self_consistent());
    assert_eq!(preview.grid_samples.samples.negative_count, 6 * 9 * 9);
    assert_eq!(preview.grid_samples.samples.zero_count, 0);
    assert_eq!(preview.grid_samples.samples.positive_count, 3 * 9 * 9);
    assert_eq!(preview.vertex_count, diagnostics.surface_nets_vertex_count);
    assert_eq!(preview.triangle_count, diagnostics.emitted_triangle_count);
}

/// Magnitudes above binary64 range still produce four vertices and two triangles
/// on the independently expected plane X = 1/3.
#[test]
fn sdf_native_real_surface_nets_handles_values_above_float_range() {
    let scale = huge_exact_real();
    let surface_x = q(1, 3);
    let closure_surface_x = surface_x.clone();
    let mesh = solid::sdf(
        move |point| (&point.x - &closure_surface_x) * &scale,
        (3, 3, 3),
        p3(0.0, 0.0, 0.0),
        p3(1.0, 1.0, 1.0),
        Real::zero(),
    )
    .expect("valid SDF fixture");

    assert_eq!(mesh.positions.len(), 4);
    assert_eq!(mesh.triangles.len(), 2);
    assert!(mesh.positions.iter().all(|position| position.x == surface_x));
}

/// A sampled quadratic field is admitted with a certified polygon-soup receipt
/// and survives intersection with an enclosing cube. Checks nonempty edge closure
/// and positive diagnostic volume, without asserting exact set equality.
#[test]
fn native_real_sdf_mesh_is_hypermesh_boolean_ready() {
    let radius_squared = q(2, 5);
    let mesh = solid::sdf(
        move |point| {
            point.x.clone() * point.x.clone()
                + point.y.clone() * point.y.clone()
                + point.z.clone() * point.z.clone()
                - radius_squared.clone()
        },
        (9, 9, 9),
        p3(-1.0, -1.0, -1.0),
        p3(1.0, 1.0, 1.0),
        Real::zero(),
    )
    .expect("valid SDF fixture");

    assert!(!mesh.triangles.is_empty());
    assert!(mesh.has_paired_indexed_edges().unwrap());
    assert!(signed_volume(&mesh) > 0.0);
    let validation =
        hypermesh::polygon_soup(&MeshContext::new(PredicatePolicy::STRICT), &[mesh.as_ref()])
            .expect("native-real Surface Nets output should be valid Hypermesh input");
    assert_eq!(validation.certainty, MeshCertainty::Certified);

    let enclosing = solid::cube(r(2.0))
        .expect("valid primitive fixture")
        .translated(r(-1.0), r(-1.0), r(-1.0))
        .expect("valid transform fixture");
    let intersection = mesh
        .try_intersection(&enclosing)
        .expect("native-real SDF mesh should be accepted by Hypermesh Boolean operations");
    assert!(!intersection.triangles.is_empty());
    assert!(intersection.has_paired_indexed_edges().unwrap());
    assert!(signed_volume(&intersection) > 0.0);
}

/// A nonzero-iso expression fixture agrees across direct/diagnostic mesh paths
/// and preview counts, with indexed closure and positive diagnostic volume.
#[test]
fn sdf_expr_preview_tracks_nonzero_iso_surface() {
    let expression = SdfExpr::sphere(hp3(0.0, 0.0, 0.0), r(1.0));
    let direct_mesh = solid::sdf_expr(
        expression.clone(),
        (17, 17, 17),
        p3(-2.0, -2.0, -2.0),
        p3(2.0, 2.0, 2.0),
        r(1.0),
    )
    .expect("valid SDF fixture");
    let solid::SampledMesh {
        mesh: diagnostic_mesh,
        diagnostics: Some(diagnostics),
    } = solid::sdf_expr_with_context(
        expression,
        (17, 17, 17),
        p3(-2.0, -2.0, -2.0),
        p3(2.0, 2.0, 2.0),
        r(1.0),
        csgrs::GeometryContext::STRICT,
        csgrs::solid::SampleOptions::with_diagnostics(),
    )
    .map(|outcome| outcome.value)
    .expect("valid SDF fixture")
    else {
        panic!("requested diagnostics must be returned");
    };

    assert_eq!(diagnostic_mesh, direct_mesh);
    assert!(!diagnostic_mesh.triangles.is_empty());
    assert!(diagnostic_mesh.has_paired_indexed_edges().unwrap());
    assert!(signed_volume(&diagnostic_mesh) > 0.0);

    let preview = diagnostics
        .hypersdf_preview
        .as_ref()
        .expect("retained expression preview diagnostics");
    assert!(preview.is_self_consistent());
    assert_eq!(preview.vertex_count, diagnostics.surface_nets_vertex_count);
    assert_eq!(preview.triangle_count, diagnostics.emitted_triangle_count);
    assert_eq!(
        preview.grid_samples.samples.negative_count,
        diagnostics.negative_sample_count
    );
    assert_eq!(
        preview.grid_samples.samples.zero_count,
        diagnostics.zero_sample_count
    );
    assert_eq!(
        preview.grid_samples.samples.positive_count,
        diagnostics.positive_sample_count
    );
}

/// All three clipped TPMS band fixtures emit nonempty, edge-paired meshes with
/// positive diagnostic volume at the retained period and field-value thickness.
#[test]
fn tpms_solid_accepts_positive_hyperreal_period_and_thickness() {
    let volume = solid::cube(r(2.0)).expect("valid primitive fixture");
    let solids = [
        (
            "gyroid",
            solid::gyroid_solid(&volume, 10, r(2.0), r(0.0), r(0.4))
                .expect("valid modeling fixture"),
        ),
        (
            "Schwarz-P",
            solid::schwarz_p_solid(&volume, 10, r(2.0), r(0.0), r(0.4))
                .expect("valid modeling fixture"),
        ),
        (
            "Schwarz-D",
            solid::schwarz_d_solid(&volume, 10, r(2.0), r(0.0), r(0.4))
                .expect("valid modeling fixture"),
        ),
    ];
    for (name, mesh) in solids {
        assert!(!mesh.triangles.is_empty(), "{name}");
        assert!(
            mesh.has_paired_indexed_edges().unwrap(),
            "{name} edge defects: {:?}; boundary bounds: {:?}; duplicates: {}",
            edge_defects(&mesh),
            boundary_bounds(&mesh),
            duplicate_triangles(&mesh)
        );
        assert!(signed_volume(&mesh) > 0.0, "{name} outward winding");
    }
}

/// TPMS and callback sampling reject an unrepresentable axis as capacity overflow.
#[test]
fn implicit_shapes_reject_unrepresentable_grid_dimensions() {
    let volume = solid::cube(r(2.0)).expect("valid primitive fixture");
    assert!(matches!(
        solid::gyroid(&volume, usize::MAX, r(2.0), r(0.0)),
        Err(csgrs::errors::ValidationError::CapacityOverflow)
    ));
    assert!(matches!(
        solid::sdf(
            |point| point.to_vector().magnitude().expect("rational grid distance"),
            (usize::MAX, 2, 2),
            p3(-1.0, -1.0, -1.0),
            p3(1.0, 1.0, 1.0),
            r(0.0),
        ),
        Err(csgrs::errors::ValidationError::CapacityOverflow)
    ));
}

/// One negative central sample on the unit lattice gives a cube with corners
/// at ±1/6. Reversing a sampling bound preserves its outward world-space faces.
#[test]
fn descending_sdf_bounds_preserve_the_oriented_sampled_cube() {
    for (first_x, last_x) in [(-1., 1.), (1., -1.)] {
        for context in [
            csgrs::GeometryContext::STRICT,
            csgrs::GeometryContext::APPROXIMATE_512,
        ] {
            let result = solid::sdf_with_context(
                |p| p.to_vector().dot(&p.to_vector()) - q(1, 2),
                (3, 3, 3),
                p3(first_x, -1., -1.),
                p3(last_x, 1., 1.),
                Real::zero(),
                context,
                Default::default(),
            )
            .unwrap();
            assert_eq!(result.certainty, csgrs::GeometryCertainty::Certified);
            let mesh = result.value.mesh;
            assert!(mesh.construction_evidence().source_sampled());
            assert!(mesh.has_paired_indexed_edges().unwrap());
            assert_eq!((mesh.positions.len(), mesh.triangles.len()), (8, 12));
            for x in [-1, 1] {
                for y in [-1, 1] {
                    for z in [-1, 1] {
                        assert!(mesh.positions.contains(&Point3::new(
                            q(x, 6),
                            q(y, 6),
                            q(z, 6)
                        )));
                    }
                }
            }
            for triangle in mesh.triangles.iter() {
                let [a, b, c] = triangle.indices().map(|i| mesh.positions[i].to_vector());
                assert_eq!(a.dot(&(&b - &a).cross(&(&c - &a))), q(1, 54));
            }
        }
    }
}

/// Opaque zero used to distinguish an approximate sign from a closed-edge proof.
#[path = "support/uncertainty.rs"]
mod uncertainty;

/// The modeling boundary preserves an exterior affine zero as a geometric
/// failure and an unresolved parameter as a predicate failure.
#[test]
fn sdf_reports_exterior_and_unresolved_edge_parameters_separately() {
    use csgrs::errors::{ValidationError, ValidationErrorKind};
    use hypermesh::SurfaceNetsError;
    for (left, right, expected, kind) in [
        (
            -450,
            -600,
            SurfaceNetsError::CrossingOutsideEdge {
                cell: [0; 3],
                samples: [0, 1],
            },
            ValidationErrorKind::Geometry,
        ),
        (
            0,
            -1536,
            SurfaceNetsError::PredicateUndecided {
                operation: "closed edge parameter",
            },
            ValidationErrorKind::Undecided,
        ),
    ] {
        let inside = -Real::from(2).powi_i64(left).unwrap();
        let terminal =
            uncertainty::terminal_zero(Real::zero()) - Real::from(2).powi_i64(right).unwrap();
        let error = solid::sdf_with_context(
            |p| {
                if p.x == Real::zero() {
                    inside.clone()
                } else {
                    terminal.clone()
                }
            },
            (2, 2, 2),
            Point3::origin(),
            p3(1., 1., 1.),
            Real::zero(),
            csgrs::GeometryContext::APPROXIMATE_512,
            Default::default(),
        )
        .unwrap_err();
        assert_eq!(error.kind(), kind);
        assert!(matches!(error, ValidationError::SurfaceNets(source) if source == expected));
    }
}

/// The radius-1/2 sphere lies strictly inside `[0,2]`³. Sampling just the
/// corners misses it. Adding the center exposes six sign-changing edges,
/// whose linear roots are 1/4 from the center. Each cell averages three
/// such points, giving coordinate offsets of 1/12 on the sampled mesh.
#[test]
fn certified_sample_signs_do_not_certify_field_coverage() {
    let sample = |n| {
        let outcome = solid::sdf_expr_with_context(
            SdfExpr::sphere(hp3(1., 1., 1.), q(1, 4)),
            (n, n, n),
            p3(0., 0., 0.),
            p3(2., 2., 2.),
            Real::zero(),
            csgrs::GeometryContext::STRICT,
            solid::SampleOptions::with_diagnostics(),
        )
        .unwrap();
        assert_eq!(outcome.certainty, csgrs::GeometryCertainty::Certified);
        let sample = outcome.value;
        (sample.mesh, sample.diagnostics.unwrap())
    };

    let (coarse, corners) = sample(2);
    assert_eq!(corners.positive_sample_count, 8);
    assert_eq!(corners.min_finite_value, Some(q(11, 4)));
    assert_eq!(corners.crossing_cell_count, 0);
    assert!(coarse.positions.is_empty() && coarse.triangles.is_empty());

    let (fine, refined) = sample(3);
    assert_eq!(refined.negative_sample_count, 1);
    assert_eq!(refined.positive_sample_count, 26);
    assert_eq!(refined.min_finite_value, Some(q(-1, 4)));
    assert_eq!(refined.crossing_cell_count, 8);
    assert_eq!(fine.positions.len(), 8);
    assert_eq!(fine.triangles.len(), 12);
    assert!(fine.has_paired_indexed_edges().unwrap());
    for x in [11, 13] {
        for y in [11, 13] {
            for z in [11, 13] {
                assert!(
                    fine.positions
                        .contains(&HPoint3::new(q(x, 12), q(y, 12), q(z, 12)))
                );
            }
        }
    }
}
