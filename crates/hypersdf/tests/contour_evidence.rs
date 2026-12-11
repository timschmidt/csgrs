//! Point samples and cell-interior evidence have distinct contouring contracts.
use hyperlimit::Point3;
use hypersdf::{
    Sdf, SdfDualEdgeRootEvidence, SdfDualGridEdgeAxis, SdfExpr, SdfMeshPreviewReport,
    SdfPreviewGrid, SdfSamplingPrecision,
};

/// Opposite corners of this single cell are the origin and (2,2,2).
fn grid() -> SdfPreviewGrid {
    SdfPreviewGrid::new(
        Point3::new(0.into(), 0.into(), 0.into()),
        Point3::new(2.into(), 2.into(), 2.into()),
        [2; 3],
    )
}

/// x(x−1) has two roots on [0,2] although only the first endpoint is zero.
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
