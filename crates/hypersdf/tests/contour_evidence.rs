//! Point samples and cell-interior evidence have distinct contouring contracts.
#[path = "support/uncertainty.rs"]
mod test_uncertainty;

use hyperlimit::Point3;
use hypersdf::{
    Sdf, SdfDualContouringBlocker, SdfDualEdgeRootEvidence, SdfDualGridEdgeAxis, SdfExpr,
    SdfMeshPreviewReport, SdfPreviewGrid, SdfSamplingPrecision,
};

/// Opposite corners of this single cell are the origin and (2,2,2).
fn grid() -> SdfPreviewGrid {
    SdfPreviewGrid::new(
        Point3::new(0.into(), 0.into(), 0.into()),
        Point3::new(2.into(), 2.into(), 2.into()),
        [2; 3],
    )
}

/// x(x−1) has two roots on `[0,2]` although only the first endpoint is zero.
#[test]
fn a_zero_endpoint_does_not_prove_uniqueness() {
    let field = Sdf::new(SdfExpr::x().mul_expr(SdfExpr::x().offset(1.into())));
    let report = field
        .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    let edge = report
        .crossings
        .iter()
        .find(|r| r.axis == SdfDualGridEdgeAxis::X)
        .unwrap();
    assert_eq!(edge.point, Some(grid().origin));
    assert_eq!(edge.root_t, Some(0.into()));
    assert!(!edge.exact_hermite_ready());
    assert_eq!(
        edge.root_evidence,
        SdfDualEdgeRootEvidence::ExactEndpointWithoutUniqueness
    );
    assert!(!edge.root_evidence.has_exact_unique_root());
}

/// x(x−2) vanishes at both endpoints but is −1 at the midpoint.
#[test]
fn two_zero_endpoints_do_not_certify_a_zero_edge() {
    let field = Sdf::new(SdfExpr::x().mul_expr(SdfExpr::x().offset(2.into())));
    let report = field
        .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    let edge = report
        .crossings
        .iter()
        .find(|r| r.axis == SdfDualGridEdgeAxis::X)
        .unwrap();
    assert_eq!(edge.root_evidence, SdfDualEdgeRootEvidence::Unknown);
}

/// A unit sphere centered at (1,1,1) cuts the cell without touching its edges.
/// Moving its center to (6,6,6) certifies a wholly exterior cell.
#[test]
fn inactive_edges_require_a_whole_cell_exclusion() {
    for (center, ready) in [(1, false), (6, true)] {
        let field = Sdf::new(SdfExpr::sphere(
            Point3::new(center.into(), center.into(), center.into()),
            1.into(),
        ));
        let report = field
            .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
            .unwrap();
        assert!(report.crossings.is_empty());
        assert_eq!(report.active_cell_count(), usize::from(!ready));
        assert_eq!(report.is_validation_ready(), ready);
        assert_eq!(
            report
                .blockers
                .contains(&hypersdf::SdfDualContouringBlocker::UnresolvedCellInterior),
            !ready
        );
    }
}

/// A public grid report with a missing row cannot be indexed as a Cartesian mesh.
#[test]
fn mesh_preview_rejects_an_incomplete_grid_before_indexing() {
    let mut samples = Sdf::new(SdfExpr::x())
        .sample_grid_preview(grid(), SdfSamplingPrecision::F32)
        .unwrap();
    samples.samples.samples.pop();
    let mesh = SdfMeshPreviewReport::surface_nets_diagnostic(samples);
    assert!(mesh.vertices.is_empty() && mesh.triangles.is_empty());
    assert!(!mesh.is_self_consistent());
}

/// Connectivity construction needs a valid grid before multiplying cell dimensions.
#[test]
fn invalid_dimensions_do_not_enter_gradient_connectivity() {
    let mut samples = Sdf::new(SdfExpr::x())
        .sample_grid_preview(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    samples.grid.dimensions = [u32::MAX; 3];
    let report = hypersdf::SdfGradientContourReport::from_signed_grid_samples(samples);
    assert!(
        report
            .blockers
            .contains(&hypersdf::SdfGradientContourBlocker::InvalidSampleCount)
    );
    assert!(report.connectivity.is_empty());
}

/// A missing float or a value overflowing the backend's f32 cannot be used
/// as an implicit zero or infinity, even when a caller supplies stale counters.
#[test]
fn mesh_preview_checks_each_backend_scalar() {
    let samples = Sdf::new(SdfExpr::x().offset(1.into()))
        .sample_grid_preview(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    for value in [Some(f64::MAX), None] {
        let mut bad = samples.clone();
        bad.samples.samples[0].value = value;
        let mesh = SdfMeshPreviewReport::surface_nets_diagnostic(bad);
        assert_eq!(mesh.non_finite_output_count, 1);
        assert!(mesh.vertices.is_empty());
    }
}

/// A missing corner can conceal a crossing even if all known corners are positive.
#[test]
fn unknown_corners_do_not_form_inactive_cells() {
    let mut samples = Sdf::new(SdfExpr::constant(1.into()))
        .sample_grid_preview(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    samples.samples.samples[0].value = None;
    samples.samples.non_finite_count = 1;
    let dual = hypersdf::SdfDualContouringReport::from_signed_grid_samples(samples.clone());
    assert_eq!(
        dual.cells[0].topology_status,
        hypersdf::SdfDualCellTopologyStatus::Unknown
    );
    let gradient = hypersdf::SdfGradientContourReport::from_signed_grid_samples(samples);
    assert_eq!(dual.active_cell_count(), 1);
    assert_eq!(gradient.active_cell_count(), 1);
    assert_eq!(gradient.rejected_projection_count(), 1);
    assert_eq!(
        gradient.projections[0].filter_status,
        hypersdf::SdfContourProjectionFilterStatus::UnknownSigns
    );
}

/// The sheared plane is (x − y/2 − 1)/2. Its four X-edge roots
/// and their mean all satisfy that equation with the same world normal.
#[test]
fn affine_plane_supplies_exact_hermite_rows() {
    let frame = hyperlattice::Matrix4([
        [2.into(), 1.into(), 0.into(), 1.into()],
        [0.into(), 2.into(), 0.into(), 0.into()],
        [0.into(), 0.into(), (-1).into(), 0.into()],
        [0.into(), 0.into(), 0.into(), 1.into()],
    ]);
    let field = Sdf::new(SdfExpr::x().affine_transform(frame).unwrap());
    let grid = SdfPreviewGrid::new(
        Point3::origin(),
        Point3::new(2.into(), 1.into(), 1.into()),
        [2; 3],
    );
    let report = field
        .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .unwrap();
    assert!(report.is_validation_ready(), "{:?}", report.blockers);
    assert_eq!(report.crossings.len(), 4);
    let half = (hyperreal::Real::one() / hyperreal::Real::from(2)).unwrap();
    let quarter = &half * &half;
    let normal = hyperlattice::Vector3([half.clone(), -&quarter, 0.into()]);
    for edge in &report.crossings {
        let [x, y, z] = edge.lower_grid_index;
        assert_eq!((x, edge.axis), (0, SdfDualGridEdgeAxis::X));
        let t = &half + hyperreal::Real::from(y) * &quarter;
        assert_eq!(
            edge.root_evidence,
            SdfDualEdgeRootEvidence::ExactAffineEdgeRoot
        );
        assert_eq!(edge.point, Some(Point3::new(&t + &t, y.into(), z.into())));
        assert_eq!(edge.root_t, Some(t));
        assert_eq!(edge.normal.as_ref(), Some(&normal));
    }
    let cell = &report.cells[0];
    assert!(cell.exact_qef_ready());
    assert_eq!(cell.qef_terms.len(), 4);
    assert_eq!(
        cell.proposal_vertex,
        Some(Point3::new(
            hyperreal::Real::one() + quarter,
            half.clone(),
            half
        ))
    );
}

/// Losing a blocker list cannot turn externally sampled signs or finite differences into proof.
#[test]
fn contour_readiness_requires_more_than_a_clear_summary() {
    let field = Sdf::new(SdfExpr::x().offset(1.into()));
    let exact = field
        .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    assert!(exact.is_validation_ready());
    let mut gradient = field
        .gradient_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    let mut sampled =
        hypersdf::SdfDualContouringReport::from_signed_grid_samples(exact.grid_samples.clone());
    let mut hidden = Sdf::new(SdfExpr::sphere(
        Point3::new(1.into(), 1.into(), 1.into()),
        1.into(),
    ))
    .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
    .unwrap();
    assert!(
        !gradient.is_validation_ready()
            && !sampled.is_validation_ready()
            && !hidden.is_validation_ready()
    );
    gradient.blockers.clear();
    sampled.blockers.clear();
    hidden.blockers.clear();
    let mut lost_cell = exact.clone();
    lost_cell.cells.clear();
    let mut lost_normal = exact.clone();
    lost_normal.crossings[0].normal = None;
    let mut lost_vertex = exact.clone();
    lost_vertex.cells[0].proposal_vertex = None;
    let mut lost_term = exact.clone();
    lost_term.cells[0].qef_terms.pop();
    let mut lost_parameter = exact.clone();
    lost_parameter.crossings[0].root_t = None;
    assert!(!gradient.is_validation_ready());
    assert!(!sampled.is_validation_ready());
    assert!(!hidden.is_validation_ready());
    assert!(!lost_cell.is_validation_ready());
    assert!(!lost_normal.is_validation_ready());
    assert!(!lost_vertex.is_validation_ready());
    assert!(!lost_term.is_validation_ready());
    assert!(!lost_parameter.is_validation_ready());
    assert!(!lost_parameter.crossings[0].exact_hermite_ready());
    assert!(!lost_vertex.cells[0].exact_qef_ready());
    assert!(!lost_term.cells[0].exact_qef_ready());
}

/// The plane x = 1 cuts four cells and misses the four cells beyond x = 2.
/// Nine distinct edges provide sixteen terms, including one shared four ways.
#[test]
fn contour_handoff_binds_terms_to_their_incident_edges() {
    let mut volume = grid();
    volume.dimensions = [3; 3];
    let report = Sdf::new(SdfExpr::x().offset(1.into()))
        .dual_contouring_report_from_grid(volume, SdfSamplingPrecision::F32)
        .unwrap();
    assert!(report.is_validation_ready());
    assert_eq!(report.crossings.len(), 9);
    assert_eq!(report.cells.len(), 8);
    assert_eq!(report.active_cell_count(), 4);
    let terms = report.cells.iter().flat_map(|cell| &cell.qef_terms);
    assert_eq!(terms.clone().count(), 16);
    assert_eq!(terms.filter(|t| t.crossing_edge_index == 4).count(), 4);

    let mut foreign = report.clone();
    let other = report.cells[6].qef_terms.last().unwrap().clone();
    foreign.cells[0].crossing_edge_indices[0] = other.crossing_edge_index;
    foreign.cells[0].qef_terms[0] = other;
    assert!(foreign.cells[0].exact_qef_ready());
    assert!(!foreign.is_validation_ready());

    let mut changed = report.clone();
    changed.cells[0].qef_terms[0].point = Point3::origin();
    assert!(!changed.is_validation_ready());
    let mut bad_index = report.clone();
    bad_index.cells[0].crossing_edge_indices[0] = usize::MAX;
    assert!(!bad_index.is_validation_ready());
    let mut shuffled = report.clone();
    shuffled.crossings.swap(0, 1);
    assert!(!shuffled.is_validation_ready());
    let mut missing = report.clone();
    missing.cells[0].crossing_edge_indices.pop();
    missing.cells[0].qef_terms.pop();
    assert!(!missing.is_validation_ready());
    let mut misplaced = report;
    misplaced.cells.swap(1, 3);
    assert!(!misplaced.is_validation_ready());
}

/// Structural checks use retained exact signs, independent of preview rounding.
#[test]
fn contour_handoff_checks_sample_evidence_and_dimensions() {
    let report = Sdf::new(SdfExpr::constant(1.into()))
        .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F32)
        .unwrap();
    assert!(report.is_validation_ready());
    for dimensions in [[0; 3], [1, 2, 4], [u32::MAX; 3]] {
        let mut invalid = report.clone();
        invalid.grid_samples.grid.dimensions = dimensions;
        assert!(!invalid.is_validation_ready());
    }
    for sign in [
        hypersdf::SdfGridSampleSign::Zero,
        hypersdf::SdfGridSampleSign::Unknown,
    ] {
        let mut altered = report.clone();
        altered.samples[0].sign = sign;
        assert!(!altered.is_validation_ready());
    }
    let mut counters = report.clone();
    counters.grid_samples.samples.negative_count = 1;
    counters.grid_samples.samples.positive_count -= 1;
    assert!(counters.is_self_consistent());
    assert!(!counters.is_validation_ready());
    let mut missing = report.clone();
    missing.samples[0].exact_value = None;
    assert!(!missing.is_validation_ready());
    let mut stale = report;
    stale.grid_samples.samples.samples[0].value = Some(f64::INFINITY);
    assert!(!stale.is_validation_ready());
}

/// Flattening a transverse grid axis leaves four crossing indices but only two points.
#[test]
fn a_collapsed_grid_cannot_hand_off_a_volume_cell() {
    let mut collapsed = grid();
    collapsed.step.y = 0.into();
    let mut report = Sdf::new(SdfExpr::x().offset(1.into()))
        .dual_contouring_report_from_grid(collapsed, SdfSamplingPrecision::F64)
        .unwrap();
    assert_eq!(report.crossings.len(), 4);
    assert_eq!(report.crossings[0].point, report.crossings[1].point);
    assert_eq!(
        report.blockers,
        [SdfDualContouringBlocker::ZeroGridStep(
            SdfDualGridEdgeAxis::Y
        )]
    );
    assert!(!report.is_validation_ready());
    report.blockers.clear();
    assert!(!report.is_validation_ready());
}

/// Unresolved layer separation keeps the predicate receipt even for an empty crossing table.
#[test]
fn a_step_without_a_nonzero_proof_blocks_inactive_cells() {
    let mut volume = grid();
    volume.step.z = test_uncertainty::terminal_zero(0.into());
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::compare_reals(
        &volume.step.z,
        &0.into(),
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("the layer separation must remain undecided")
    };
    let mut report = Sdf::new(SdfExpr::constant(1.into()))
        .dual_contouring_report_from_grid(volume, SdfSamplingPrecision::F64)
        .unwrap();
    assert!(report.crossings.is_empty());
    assert_eq!(
        report.blockers,
        [SdfDualContouringBlocker::UndecidedGridStep {
            axis: SdfDualGridEdgeAxis::Z,
            needed,
            stage,
        }]
    );
    assert!(!report.is_validation_ready());
    report.blockers.clear();
    assert!(!report.is_validation_ready());
}

/// A descending x axis and a transverse spacing below binary32 range still span a volume.
#[test]
fn nonzero_exact_steps_do_not_depend_on_preview_precision() {
    let mut volume = grid();
    volume.origin.x = 2.into();
    volume.step.x = (-2).into();
    volume.step.y = hyperreal::Real::try_from(f64::from_bits(1)).unwrap();
    let report = Sdf::new(SdfExpr::x().offset(1.into()))
        .dual_contouring_report_from_grid(volume, SdfSamplingPrecision::F32)
        .unwrap();
    assert!(report.is_validation_ready(), "{:?}", report.blockers);
    assert_eq!(report.crossings.len(), 4);
    assert_ne!(report.crossings[0].point, report.crossings[1].point);
    assert_eq!(
        report.cells[0].proposal_vertex.as_ref().unwrap().x,
        hyperreal::Real::one()
    );
}

/// A single unusable corner removes just its X edge from the four crossings
/// of x = 1. A finite binary64 endpoint can still exceed the backend range.
#[test]
fn preview_crossings_require_two_finite_endpoints() {
    let grid = Sdf::new(SdfExpr::x().offset(1.into()))
        .sample_grid_preview(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    for (index, value, crossings) in [
        (0, Some(f64::NEG_INFINITY), 3),
        (1, Some(f64::INFINITY), 3),
        (0, Some(f64::NAN), 3),
        (0, None, 3),
        (0, Some(-f64::MAX), 4),
    ] {
        let mut input = grid.clone();
        input.samples.samples[index].value = value;
        let mesh = SdfMeshPreviewReport::surface_nets_diagnostic(input);
        assert_eq!(mesh.crossing_edge_count, crossings, "{value:?}");
        assert_eq!(mesh.non_finite_output_count, 1);
        assert!(mesh.vertices.is_empty() && mesh.triangles.is_empty());
    }
}

/// Report rows are editable after construction. Each nonfinite or missing
/// scalar must count once, independent of the original sample summary.
#[test]
fn preview_counts_follow_edited_contour_values() {
    let field = Sdf::new(SdfExpr::x().offset(1.into()));
    let mut dual = field
        .dual_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    let mut gradient = field
        .gradient_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    for (i, value) in [
        Some(f64::NAN),
        Some(f64::INFINITY),
        Some(f64::NEG_INFINITY),
        None,
        Some(f64::MAX),
    ]
    .into_iter()
    .enumerate()
    {
        dual.samples[i].primitive_value = value;
        gradient.samples[i].value = value;
    }
    assert_eq!(
        (
            dual.non_finite_sample_count(),
            gradient.non_finite_sample_count()
        ),
        (4, 4)
    );
}

/// Multiplying x − 1/2 by a finite power of two preserves its affine root.
/// The two endpoint values and the slope fit even when their difference,
/// the eight-corner sums or the squared gradient leave binary64 range.
#[test]
fn preview_projection_preserves_scaled_planes() {
    for exponent in [0, 600, -600, 1023] {
        let scale = 2.0_f64.powi(exponent);
        let half = hyperreal::Real::try_from(0.5).unwrap();
        let field = Sdf::new(
            SdfExpr::x()
                .offset(half)
                .mul_expr(SdfExpr::constant(hyperreal::Real::try_from(scale).unwrap())),
        );
        let report = field
            .gradient_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
            .unwrap();
        let row = &report.projections[0];
        assert_eq!(row.projected_point, Some([0.5, 1., 1.]), "2^{exponent}");
        assert_eq!(row.averaged_gradient, Some([scale, 0., 0.]));
        assert_eq!(row.averaged_value, Some(scale / 2.));
        assert_eq!(report.finite_gradient_count(), 8);
        assert!(row.is_kept());
        assert!(!report.is_validation_ready());
    }
}

/// For f(x) = x/2 the central slope remains one half even when the
/// distance between the two representable endpoints exceeds binary64.
#[test]
fn preview_central_stencil_handles_wide_spacing() {
    let mut volume = grid();
    let large = hyperreal::Real::try_from(2.0_f64.powi(1023)).unwrap();
    volume.origin.x = -&large;
    volume.step.x = large;
    volume.dimensions[0] = 3;
    let field =
        Sdf::new(SdfExpr::x().mul_expr(SdfExpr::constant(hyperreal::Real::try_from(0.5).unwrap())));
    let report = field
        .gradient_contouring_report_from_grid(volume, SdfSamplingPrecision::F64)
        .unwrap();
    assert_eq!(report.gradients.len(), 12);
    for row in &report.gradients {
        assert_eq!(row.gradient, Some([0.5, 0., 0.]), "{:?}", row.grid_index);
    }
}

/// A y-plane with only one representable x face cannot be projected
/// using that face as if it were the entire cell.
#[test]
fn preview_projection_requires_all_corner_positions() {
    let mut volume = grid();
    volume.origin.x = hyperreal::Real::try_from(2.0_f64.powi(1022)).unwrap();
    volume.step.x = hyperreal::Real::try_from(f64::MAX).unwrap();
    let report = Sdf::new(SdfExpr::y().offset(1.into()))
        .gradient_contouring_report_from_grid(volume, SdfSamplingPrecision::F64)
        .unwrap();
    let row = &report.projections[0];
    assert_eq!(
        row.filter_status,
        hypersdf::SdfContourProjectionFilterStatus::NonFiniteProjection
    );
    assert!(row.projected_point.is_none());
    assert!(
        report
            .blockers
            .contains(&hypersdf::SdfGradientContourBlocker::NonFiniteProjection)
    );
    assert_eq!(report.kept_projection_count(), 0);
}

/// Both faces and their midpoint fit. Adding the faces first would overflow.
#[test]
fn preview_projection_preserves_large_finite_centers() {
    let mut volume = grid();
    let large = 2.0_f64.powi(1023);
    volume.origin.x = hyperreal::Real::try_from(large).unwrap();
    volume.step.x = hyperreal::Real::try_from(large / 2.).unwrap();
    let report = Sdf::new(SdfExpr::y().offset(1.into()))
        .gradient_contouring_report_from_grid(volume, SdfSamplingPrecision::F64)
        .unwrap();
    let row = &report.projections[0];
    assert_eq!(row.center, [1.25 * large, 1., 1.]);
    assert_eq!(row.projected_point, Some(row.center));
    assert!(row.is_kept());
}

/// Neither a kept flag nor an old point survives a nonfinite or out-of-cell edit.
#[test]
fn preview_kept_count_requires_a_finite_point_in_the_cell() {
    let mut report = Sdf::new(SdfExpr::x().offset(1.into()))
        .gradient_contouring_report_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    assert_eq!(report.kept_projection_count(), 1);
    for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 3.] {
        report.projections[0].projected_point = Some([x, 1., 1.]);
        assert_eq!(report.kept_projection_count(), 0);
        assert_eq!(report.rejected_projection_count(), 1);
        assert!(!report.is_self_consistent());
    }
}

/// A retained vertex needs finite coordinates and its finite grid-space normal.
/// The metric label must remain the one attached to the source samples.
#[test]
fn preview_mesh_consistency_checks_output_rows_and_labels() {
    let mesh = Sdf::new(SdfExpr::x().offset(1.into()))
        .mesh_preview_from_grid(grid(), SdfSamplingPrecision::F64)
        .unwrap();
    assert_eq!(mesh.vertices.len(), 1);
    assert!(mesh.is_self_consistent());
    let mut bad = mesh.clone();
    bad.vertices[0].position[1] = f32::NAN;
    assert!(!bad.is_self_consistent());
    for normal in [None, Some([0., f32::INFINITY, 1.])] {
        let mut bad = mesh.clone();
        bad.vertices[0].normal = normal;
        assert!(!bad.is_self_consistent());
    }
    let mut bad = mesh.clone();
    bad.normal_status = hypersdf::SdfPreviewNormalStatus::NotGenerated;
    assert!(!bad.is_self_consistent());
    let mut bad = mesh;
    bad.metric_status = hypersdf::SdfMetricStatus::SampledApproximation;
    assert_ne!(bad.metric_status, bad.grid_samples.samples.metric_status);
    assert!(!bad.is_self_consistent());
}
