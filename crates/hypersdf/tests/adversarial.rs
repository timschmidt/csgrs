//! Exercise exact field identities, interval bounds, degeneracies and the evidence
//! retained when point queries feed previews, contours, projections or voxels.

#[path = "support/uncertainty.rs"]
mod test_uncertainty;

use hyperlattice::{Matrix4, Vector3};
use hyperlimit::{Plane3, Point3};
use hyperreal::Real;
use hypersdf::{
    Sdf, SdfCellLocation, SdfContourProjectionFilterStatus, SdfCoordinate, SdfDomainStatus,
    SdfDualCellTopologyStatus, SdfDualContouringBlocker, SdfDualContouringReport,
    SdfDualContouringSource, SdfDualEdgeRootEvidence, SdfDualVertexPlacementStatus, SdfExpr,
    SdfFiniteDifferenceStencil, SdfGradientContourBlocker, SdfGradientContourReport,
    SdfGradientContourSource, SdfGradientStatus, SdfGridSamplingReport, SdfLipschitzStatus,
    SdfMetricStatus, SdfPointLocation, SdfPreviewGrid, SdfPreviewSample, SdfProjectionProposal,
    SdfProjectionProposalKind, SdfProjectionReplayStatus, SdfSampleTopologyStatus,
    SdfSamplingPrecision, SdfSamplingReport, SdfVoxelCellGrid,
};
use proptest::prelude::*;

/// Embed a signed integer as a rational with denominator one.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Build a query or primitive center from exact integer coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// Check z−h against the integer ordering of the point and plane heights.
    #[test]
    fn generated_axis_plane_matches_z_order(x in -1000_i32..=1000, y in -1000_i32..=1000, z in -1000_i32..=1000, plane_z in -1000_i32..=1000) {
        let plane = Plane3::new(p(0, 0, 1), r(-plane_z));
        let sdf = Sdf::new(SdfExpr::plane(plane));
        let expected = if z < plane_z {
            SdfPointLocation::Inside
        } else if z == plane_z {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(sdf.classify_point(&p(x, y, z)).location, expected);
    }

    /// Translate the query together with its box and preserve interior membership.
    #[test]
    fn generated_aabb_point_is_translation_invariant(dx in -100_i32..=100, dy in -100_i32..=100, dz in -100_i32..=100) {
        let base = Sdf::new(SdfExpr::aabb(p(-5, -5, -5), p(5, 5, 5)));
        let shifted = Sdf::new(SdfExpr::aabb(p(-5 + dx, -5 + dy, -5 + dz), p(5 + dx, 5 + dy, 5 + dz)));

        prop_assert_eq!(
            base.classify_point(&p(1, 2, 3)).location,
            shifted.classify_point(&p(1 + dx, 2 + dy, 3 + dz)).location
        );
    }

    /// Require whole-cell inclusion for a concentric box with a positive inset.
    #[test]
    fn generated_inner_aabb_cell_is_inside_outer(extent in 2_i32..=100, inset in 1_i32..=50) {
        prop_assume!(inset < extent);
        let sdf = Sdf::new(SdfExpr::aabb(p(-extent, -extent, -extent), p(extent, extent, extent)));

        prop_assert_eq!(
            sdf.classify_cell(&p(-inset, -inset, -inset), &p(inset, inset, inset)).location,
            SdfCellLocation::ConservativeInside
        );
    }

    /// Check |(x−1)(y+2)|−z in integer arithmetic before comparing the preview and sign counts.
    #[test]
    fn generated_arithmetic_preview_matches_exact_scalar(x in -20_i32..=20, y in -20_i32..=20, z in -20_i32..=20) {
        let sdf = Sdf::new(
            SdfExpr::x()
                .sub_expr(SdfExpr::constant(r(1)))
                .mul_expr(SdfExpr::y().add_expr(SdfExpr::constant(r(2))))
                .abs()
                .sub_expr(SdfExpr::z()),
        );
        let point = p(x, y, z);
        let report = sdf.classify_point(&point);
        let samples = sdf.sample_points_preview([point.clone()].iter(), SdfSamplingPrecision::F64);

        let value = ((x - 1) * (y + 2)).abs() - z;
        prop_assert_eq!(report.scalar_value.as_ref(), Some(&r(value)));
        prop_assert!(report.evidence.is_certified());
        prop_assert_eq!(samples.sample_count, 1);
        prop_assert_eq!(samples.samples[0].value, Some(f64::from(value)));
        prop_assert_eq!(samples.negative_count, usize::from(value < 0));
        prop_assert_eq!(samples.zero_count, usize::from(value == 0));
        prop_assert_eq!(samples.positive_count, usize::from(value > 0));
        prop_assert_eq!(
            report.scalar_value.as_ref().and_then(Real::to_f64_lossy),
            samples.samples[0].value
        );
        prop_assert_eq!(
            samples.negative_count + samples.zero_count + samples.positive_count,
            if report.location == SdfPointLocation::Unknown { 0 } else { 1 }
        );
        prop_assert_eq!(
            samples.unknown_sign_count,
            if report.location == SdfPointLocation::Unknown { 1 } else { 0 }
        );
    }

    /// Require the field √(x²)−|x| to vanish for signed integers including zero.
    #[test]
    fn generated_sqrt_of_square_matches_abs(x in -50_i32..=50) {
        let sdf = Sdf::new(
            SdfExpr::x()
                .mul_expr(SdfExpr::x())
                .sqrt()
                .sub_expr(SdfExpr::x().abs()),
        );

        prop_assert_eq!(
            sdf.classify_point(&p(x, 0, 0)).location,
            SdfPointLocation::Boundary
        );
    }

    /// Compare the two representations of 2x−3y+5z−7 against its integer value.
    #[test]
    fn generated_linear_vector3_matches_equivalent_plane(x in -100_i32..=100, y in -100_i32..=100, z in -100_i32..=100) {
        let linear = Sdf::new(SdfExpr::linear(Vector3([r(2), r(-3), r(5)]), r(-7)));
        let plane = Sdf::new(SdfExpr::plane(Plane3::new(p(2, -3, 5), r(-7))));
        let point = p(x, y, z);

        prop_assert_eq!(
            linear.classify_point(&point).location,
            plane.classify_point(&point).location
        );
        for field in [linear, plane] {
            let report = field.classify_point(&point);
            prop_assert_eq!(report.scalar_value, Some(r(2*x - 3*y + 5*z - 7)));
            prop_assert!(report.evidence.is_certified());
        }
    }

    /// Swapping world x and y must turn the child x field into the world y field.
    #[test]
    fn generated_affine_swap_matches_y_coordinate(x in -100_i32..=100, y in -100_i32..=100, z in -100_i32..=100) {
        let swap_xy = Matrix4([
            [r(0), r(1), r(0), r(0)],
            [r(1), r(0), r(0), r(0)],
            [r(0), r(0), r(1), r(0)],
            [r(0), r(0), r(0), r(1)],
        ]);
        let transformed = Sdf::new(
            SdfExpr::x()
                .affine_transform(swap_xy)
                .expect("invertible affine transform"),
        );
        let y_coordinate = Sdf::new(SdfExpr::y());
        let point = p(x, y, z);
        prop_assert_eq!(transformed.evaluate_point(&point).unwrap(), r(y));

        prop_assert_eq!(
            transformed.classify_point(&point).location,
            y_coordinate.classify_point(&point).location
        );
    }

    /// Compute both affine extrema from all eight integer corners, in either axis order.
    #[test]
    fn generated_linear_interval_matches_all_corners(
        ax in -10_i32..=10,
        ay in -10_i32..=10,
        az in -10_i32..=10,
        offset in -20_i32..=20,
        x0 in -20_i32..=20,
        x1 in -20_i32..=20,
        y0 in -20_i32..=20,
        y1 in -20_i32..=20,
        z0 in -20_i32..=20,
        z1 in -20_i32..=20,
    ) {
        let sdf = Sdf::new(SdfExpr::linear(Vector3([r(ax), r(ay), r(az)]), r(offset)));
        let interval = sdf
            .interval_cell(&p(x0, y0, z0), &p(x1, y1, z1))
            .interval
            .expect("exact linear interval");
        let mut values = Vec::with_capacity(8);
        for x in [x0, x1] {
            for y in [y0, y1] {
                for z in [z0, z1] {
                    values.push(ax * x + ay * y + az * z + offset);
                }
            }
        }
        let expected_lower = *values.iter().min().expect("corners");
        let expected_upper = *values.iter().max().expect("corners");
        prop_assert_eq!(interval.lower, r(expected_lower));
        prop_assert_eq!(interval.upper, r(expected_upper));
    }

    /// Check the inverse shear x−y against independently ordered world-coordinate bounds.
    #[test]
    fn generated_sheared_affine_interval_matches_world_corners(
        x0 in -20_i32..=20,
        x1 in -20_i32..=20,
        y0 in -20_i32..=20,
        y1 in -20_i32..=20,
        z0 in -20_i32..=20,
        z1 in -20_i32..=20,
    ) {
        let shear_xy = Matrix4([
            [r(1), r(1), r(0), r(0)],
            [r(0), r(1), r(0), r(0)],
            [r(0), r(0), r(1), r(0)],
            [r(0), r(0), r(0), r(1)],
        ]);
        let sdf = Sdf::new(
            SdfExpr::x()
                .affine_transform(shear_xy)
                .expect("invertible shear"),
        );
        let interval = sdf
            .interval_cell(&p(x0, y0, z0), &p(x1, y1, z1))
            .interval
            .expect("exact affine interval");
        let expected_lower = x0.min(x1) - y0.max(y1);
        let expected_upper = x0.max(x1) - y0.min(y1);
        prop_assert_eq!(interval.lower, r(expected_lower));
        prop_assert_eq!(interval.upper, r(expected_upper));
    }

    /// Compare |z| with the slab half-width, including a collapsed slab.
    #[test]
    fn generated_axis_slab_matches_absolute_z_threshold(x in -100_i32..=100, y in -100_i32..=100, z in -100_i32..=100, half_width in 0_i32..=50) {
        let slab = Sdf::new(SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(half_width)));
        let expected = if z.abs() < half_width {
            SdfPointLocation::Inside
        } else if z.abs() == half_width {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(slab.classify_point(&p(x, y, z)).location, expected);
    }

    /// Check both radial and axial inequalities, counting cap and wall contacts as boundary.
    #[test]
    fn generated_z_cylinder_matches_radial_and_height_thresholds(x in -40_i32..=40, y in -40_i32..=40, z in -40_i32..=40, radius in 0_i32..=20, half_height in 0_i32..=20) {
        let cylinder = Sdf::new(SdfExpr::cylinder(
            SdfCoordinate::Z,
            p(0, 0, 0),
            r(radius * radius),
            r(half_height),
        ));
        let radial_squared = x * x + y * y;
        let radius_squared = radius * radius;
        let expected = if radial_squared < radius_squared && z.abs() < half_height {
            SdfPointLocation::Inside
        } else if radial_squared <= radius_squared && z.abs() <= half_height {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(cylinder.classify_point(&p(x, y, z)).location, expected);
    }

    /// Compare squared distance to the finite axis segment with the squared capsule radius.
    #[test]
    fn generated_z_capsule_matches_segment_distance_thresholds(x in -40_i32..=40, y in -40_i32..=40, z in -40_i32..=40, radius in 0_i32..=20, half_length in 0_i32..=20) {
        let capsule = Sdf::new(SdfExpr::capsule(
            SdfCoordinate::Z,
            p(0, 0, 0),
            r(radius * radius),
            r(half_length),
        ));
        let axial_outside = (z.abs() - half_length).max(0);
        let distance_squared = x * x + y * y + axial_outside * axial_outside;
        let radius_squared = radius * radius;
        let expected = if distance_squared < radius_squared {
            SdfPointLocation::Inside
        } else if distance_squared == radius_squared {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(capsule.classify_point(&p(x, y, z)).location, expected);
    }

    /// Use the quartic sign for all sampled radii, including spindle and zero-minor cases.
    #[test]
    fn generated_z_torus_matches_polynomial_equation(x in -20_i32..=20, y in -20_i32..=20, z in -20_i32..=20, major in 1_i32..=10, minor in 0_i32..=10) {
        let major_squared = major * major;
        let minor_squared = minor * minor;
        let torus = Sdf::new(SdfExpr::torus(
            SdfCoordinate::Z,
            p(0, 0, 0),
            r(major_squared),
            r(minor_squared),
        ));
        let radial_squared = x * x + y * y;
        let q = radial_squared + z * z + major_squared - minor_squared;
        let value = q * q - 4 * major_squared * radial_squared;
        let expected = if value < 0 {
            SdfPointLocation::Inside
        } else if value == 0 {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(torus.classify_point(&p(x, y, z)).location, expected);
    }

    /// Use the largest face residual in the core and squared distance outside, then subtract r².
    #[test]
    fn generated_rounded_aabb_matches_squared_distance_threshold(x in -20_i32..=20, y in -20_i32..=20, z in -20_i32..=20, radius in 0_i32..=8) {
        let rounded = Sdf::new(SdfExpr::rounded_aabb(p(-5, -5, -5), p(5, 5, 5), r(radius * radius)));
        let core_value = [
            -5 - x,
            x - 5,
            -5 - y,
            y - 5,
            -5 - z,
            z - 5,
        ]
        .into_iter()
        .max()
        .expect("nonempty core value candidates");
        let value = if core_value <= 0 {
            core_value - radius * radius
        } else {
            let dx = if x < -5 { -5 - x } else if x > 5 { x - 5 } else { 0 };
            let dy = if y < -5 { -5 - y } else if y > 5 { y - 5 } else { 0 };
            let dz = if z < -5 { -5 - z } else if z > 5 { z - 5 } else { 0 };
            dx * dx + dy * dy + dz * dz - radius * radius
        };
        let expected = if value < 0 {
            SdfPointLocation::Inside
        } else if value == 0 {
            SdfPointLocation::Boundary
        } else {
            SdfPointLocation::Outside
        };

        prop_assert_eq!(rounded.classify_point(&p(x, y, z)).location, expected);
    }

    /// Require a certified zero at integer multiples of π.
    #[test]
    fn generated_sine_integer_pi_multiples_are_exact_boundaries(k in -20_i32..=20) {
        let sdf = Sdf::new(SdfExpr::constant(r(k) * Real::pi()).sin());
        prop_assert!(sdf.classify_point(&p(0, 0, 0)).evidence.is_certified());

        prop_assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );
    }

    /// Check both ordered reports against the derivative (y, x, 2z) of xy+z².
    #[test]
    fn generated_gradient_batch_matches_scalar_reports(x in -20_i32..=20, y in -20_i32..=20, z in -20_i32..=20) {
        let sdf = Sdf::new(
            SdfExpr::x()
                .mul_expr(SdfExpr::y())
                .add_expr(SdfExpr::z().mul_expr(SdfExpr::z())),
        );
        let points = [p(x, y, z), p(x + 1, y - 1, z + 2)];

        let batch = sdf.gradient_points(points.iter());
        let expected = [
            Vector3([r(y), r(x), r(2 * z)]),
            Vector3([r(y - 1), r(x + 1), r(2 * z + 4)]),
        ];
        for ((report, point), gradient) in batch.iter().zip(&points).zip(expected) {
            prop_assert_eq!(&report.point, point);
            prop_assert!(report.is_certified());
            prop_assert_eq!(report.gradient.as_ref(), Some(&gradient));
        }
        prop_assert_eq!(batch.len(), points.len());
        prop_assert_eq!(
            batch,
            points
                .iter()
                .map(|point| sdf.gradient_point(point))
                .collect::<Vec<_>>()
        );
    }

    /// Check the unnormalized normal (2, −3, 5) and point order in both queries.
    #[test]
    fn generated_normal_batch_matches_scalar_reports(x in -20_i32..=20, y in -20_i32..=20, z in -20_i32..=20) {
        let sdf = Sdf::new(SdfExpr::linear(
            Vector3([r(2), r(-3), r(5)]),
            r(11),
        ));
        let points = [p(x, y, z), p(x - 2, y + 3, z - 4)];

        let batch = sdf.normal_points(points.iter());
        prop_assert_eq!(batch.len(), points.len());
        for (report, point) in batch.iter().zip(&points) {
            prop_assert_eq!(&report.point, point);
            prop_assert!(report.is_certified_direction());
            prop_assert_eq!(report.normal.as_ref(), Some(&Vector3([r(2), r(-3), r(5)])));
        }
        prop_assert_eq!(
            batch,
            points
                .iter()
                .map(|point| sdf.normal_point(point))
                .collect::<Vec<_>>()
        );
    }

    /// Check depth two, full index coverage and known classifications for 64 unit voxels.
    #[test]
    fn generated_voxel_batch_is_complete_and_indexed(extent in 1_i32..=4, ox in -4_i32..=4, oy in -4_i32..=4, oz in -4_i32..=4) {
        let sdf = Sdf::new(SdfExpr::aabb(p(ox, oy, oz), p(ox + extent, oy + extent, oz + extent)));
        let grid = SdfVoxelCellGrid::new(p(ox, oy, oz), p(1, 1, 1), [4, 4, 4]);
        let batch = sdf
            .classify_voxel_grid(grid.clone())
            .expect("positive generated grid");

        prop_assert_eq!(grid.hypervoxel_depth(), Some(2));
        prop_assert_eq!(batch.cells.len(), 64);
        prop_assert!(batch.is_complete());
        prop_assert!(!batch.has_unknown());
        prop_assert_eq!(batch.cells.first().unwrap().index, [0, 0, 0]);
        prop_assert_eq!(batch.cells.last().unwrap().index, [3, 3, 3]);
    }

    /// Require four exact crossings and a candidate centered on the plane bisecting the cell.
    #[test]
    fn generated_affine_dual_contouring_cells_are_exact_handoffs(offset in -12_i32..=12, span in 1_i32..=6) {
        let sdf = Sdf::new(SdfExpr::x().sub_expr(SdfExpr::constant(r(offset))));
        let grid = SdfPreviewGrid::new(p(offset - span, -1, -1), p(span * 2, 2, 2), [2, 2, 2]);
        let report = sdf
            .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
            .expect("valid generated dual-contouring grid");

        prop_assert!(report.is_self_consistent());
        prop_assert!(report.is_validation_ready());
        prop_assert_eq!(report.crossing_edge_count(), 4);
        prop_assert_eq!(report.exact_edge_root_count(), 4);
        prop_assert_eq!(report.cells[0].proposal_vertex.as_ref(), Some(&p(offset, 0, 0)));
        prop_assert_eq!(report.active_cell_count(), 1);
        prop_assert_eq!(
            report.cells[0].placement_status,
            SdfDualVertexPlacementStatus::ExactAffineQefCandidate
        );
    }

    /// A plane on the lower x face creates zero touches that prevent a validation handoff.
    #[test]
    fn generated_dual_contouring_zero_endpoint_is_not_handoff(offset in -12_i32..=12, span in 1_i32..=6) {
        let sdf = Sdf::new(SdfExpr::x().sub_expr(SdfExpr::constant(r(offset))));
        let grid = SdfPreviewGrid::new(p(offset, -1, -1), p(span, 2, 2), [2, 2, 2]);
        let report = sdf
            .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
            .expect("valid generated zero-touch grid");

        prop_assert!(report.is_self_consistent());
        prop_assert!(!report.is_validation_ready());
        prop_assert!(report.zero_touch_edge_count() > 0);
        prop_assert!(report.blockers.contains(&SdfDualContouringBlocker::DegenerateZeroTouch));
    }

    /// Keep the centered projection at x = offset with finite-difference provenance.
    #[test]
    fn generated_gradient_contouring_affine_plane_projects_inside_cell(offset in -12_i32..=12, span in 1_i32..=6) {
        let sdf = Sdf::new(SdfExpr::x().sub_expr(SdfExpr::constant(r(offset))));
        let grid = SdfPreviewGrid::new(p(offset - span, -1, -1), p(span * 2, 2, 2), [2, 2, 2]);
        let report = sdf
            .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
            .expect("valid generated gradient-contouring grid");

        prop_assert!(report.is_self_consistent());
        prop_assert!(!report.is_validation_ready());
        prop_assert_eq!(report.active_cell_count(), 1);
        prop_assert_eq!(report.kept_projection_count(), 1);
        prop_assert!(report.blockers.contains(&SdfGradientContourBlocker::LossyGradientApproximation));
        let projected = report.projections[0].projected_point.expect("kept projection");
        prop_assert_eq!(projected[0], f64::from(offset));
        prop_assert_eq!(&projected[1..], &[0.0, 0.0]);
        prop_assert_eq!(
            report.projections[0].filter_status,
            SdfContourProjectionFilterStatus::KeptProposal
        );
    }

    /// Require a certified unit coordinate bound even when the x interval collapses.
    #[test]
    fn generated_coordinate_lipschitz_bound_is_one(a in -50_i32..=50, b in -50_i32..=50) {
        let min_x = a.min(b);
        let max_x = a.max(b);
        let sdf = Sdf::new(SdfExpr::x());
        let report = sdf.lipschitz_cell(&p(min_x, -1, -1), &p(max_x, 1, 1));

        prop_assert!(report.is_certified());
        prop_assert_eq!(report.bound, Some(r(1)));
    }
}

/// A zero-radius sphere keeps the center on its zero set and excludes a neighboring point.
#[test]
fn zero_radius_sphere_keeps_boundary_point_exact() {
    let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(0)));

    assert_eq!(
        sdf.classify_point(&p(0, 0, 0)).location,
        SdfPointLocation::Boundary
    );
    assert_eq!(
        sdf.classify_point(&p(1, 0, 0)).location,
        SdfPointLocation::Outside
    );
}

/// A singleton box and its point cell both retain boundary status.
#[test]
fn degenerate_box_point_cell_is_boundary_not_interior() {
    let sdf = Sdf::new(SdfExpr::aabb(p(0, 0, 0), p(0, 0, 0)));

    assert_eq!(
        sdf.classify_point(&p(0, 0, 0)).location,
        SdfPointLocation::Boundary
    );
    assert_eq!(
        sdf.classify_cell(&p(0, 0, 0), &p(0, 0, 0)).location,
        SdfCellLocation::Boundary
    );
}

/// Compare ordered sphere classifications with single queries and known squared residuals.
#[test]
fn batch_classification_is_not_a_distinct_semantics_path() {
    let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(25)));
    let points = [p(0, 0, 0), p(3, 4, 0), p(6, 0, 0)];

    let batch = sdf.classify_points(points.iter());
    for (report, residual) in batch.iter().zip([-25, 0, 11]) {
        assert_eq!(report.scalar_value, Some(r(residual)));
        assert!(report.evidence.is_certified());
    }
    assert_eq!(
        batch,
        points
            .iter()
            .map(|point| sdf.classify_point(point))
            .collect::<Vec<_>>()
    );
}

/// Moving the plane and query cell up five units preserves the interval [−2, 2].
#[test]
fn translated_plane_interval_matches_shifted_child_interval() {
    let base = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(0))));
    let translated = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(0))).translate(p(0, 0, 5)));

    let report = base.interval_cell(&p(-1, -1, -2), &p(1, 1, 2));
    let bounds = report.interval.as_ref().unwrap();
    assert_eq!((&bounds.lower, &bounds.upper), (&r(-2), &r(2)));
    assert_eq!(
        report.interval,
        translated
            .interval_cell(&p(-1, -1, 3), &p(1, 1, 7))
            .interval
    );
}

/// Three finite samples of a tangent union remain preview data.
#[test]
fn preview_sampling_never_claims_exact_topology() {
    let sdf =
        Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(25)).union(SdfExpr::sphere(p(10, 0, 0), r(25))));
    let points = [p(0, 0, 0), p(5, 0, 0), p(20, 0, 0)];
    let report = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F64);

    assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
    assert_eq!(report.sample_count, points.len());
    assert!(report.samples.iter().all(|sample| sample.value.is_some()));
}

/// A negative squared radius leaves both samples missing and both signs unknown.
#[test]
fn invalid_sphere_domain_does_not_generate_certified_preview_values() {
    let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(-25)));
    let points = [p(0, 0, 0), p(1, 0, 0)];
    let report = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F64);

    assert_eq!(sdf.facts().domain_status, SdfDomainStatus::Invalid);
    assert_eq!(report.sample_count, 2);
    assert_eq!(report.non_finite_count, 2);
    assert_eq!(report.negative_count, 0);
    assert_eq!(report.zero_count, 0);
    assert_eq!(report.positive_count, 0);
    assert_eq!(report.unknown_sign_count, 2);
    assert!(report.is_self_consistent());
    assert!(report.samples.iter().all(|sample| sample.value.is_none()));
}

/// The box exposes a piecewise gradient and a global Lipschitz guarantee.
#[test]
fn box_facts_expose_piecewise_gradient_and_global_lipschitz_status() {
    let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));

    assert_eq!(
        sdf.facts().gradient_status,
        SdfGradientStatus::PiecewiseExact
    );
    assert_eq!(
        sdf.facts().lipschitz_status,
        SdfLipschitzStatus::GlobalExact
    );
}

/// Check the shifted box residuals −2, 0 and 2 against both scalar and preview queries.
#[test]
fn offset_sampling_matches_reported_scalar_values() {
    let sdf = Sdf::new(SdfExpr::aabb(p(-5, -5, -5), p(5, 5, 5)).offset(r(2)));
    let points = [p(5, 0, 0), p(7, 0, 0), p(9, 0, 0)];
    let reports = sdf.classify_points(points.iter());
    let samples = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F64);

    assert_eq!(reports.len(), 3);
    assert_eq!(samples.samples.len(), 3);
    for ((report, sample), value) in reports.iter().zip(&samples.samples).zip([-2, 0, 2]) {
        assert_eq!(report.scalar_value, Some(r(value)));
        assert_eq!(
            report.scalar_value.as_ref().and_then(Real::to_f64_lossy),
            sample.value
        );
    }
}

/// Check x-fast point order and compare all four preview rows on a single z layer.
#[test]
fn grid_preview_matches_explicit_point_preview_order() {
    let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));
    let grid = SdfPreviewGrid::new(p(0, 0, 0), p(1, 1, 1), [2, 2, 1]);
    let points = grid.points().expect("valid grid");
    assert_eq!(points, [p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(1, 1, 0)]);
    let point_report = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F64);
    let grid_report = sdf
        .sample_grid_preview(grid, SdfSamplingPrecision::F64)
        .expect("valid grid");

    assert_eq!(grid_report.samples, point_report);
}

/// A one-dimensional grid keeps all three sphere samples in a preview-only mesh report.
#[test]
fn mesh_preview_report_reuses_grid_sample_report() {
    let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(1)));
    let grid = SdfPreviewGrid::new(p(-1, 0, 0), p(1, 1, 1), [3, 1, 1]);
    let grid_report = sdf
        .sample_grid_preview(grid.clone(), SdfSamplingPrecision::F64)
        .expect("valid grid");
    let mesh_report = sdf
        .mesh_preview_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid grid");

    assert_eq!(mesh_report.grid_samples, grid_report);
    assert_eq!(
        mesh_report.topology_status,
        SdfSampleTopologyStatus::PreviewOnly
    );
}

/// Require four unique affine roots with normals and an active candidate on x = 0.
#[test]
fn dual_contouring_affine_plane_builds_exact_qef_handoff() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let report = sdf
        .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid dual-contouring grid");

    assert!(report.is_self_consistent());
    assert_eq!(report.source, SdfDualContouringSource::ExactSdfReplay);
    assert!(report.is_validation_ready());
    assert!(report.blockers.is_empty());
    assert_eq!(report.crossing_edge_count(), 4);
    assert_eq!(report.exact_edge_root_count(), 4);
    assert_eq!(report.sampled_edge_root_count(), 0);
    assert_eq!(report.active_cell_count(), 1);
    assert!(report.crossings.iter().all(|crossing| {
        crossing.root_evidence == SdfDualEdgeRootEvidence::ExactAffineEdgeRoot
            && crossing.exact_hermite_ready()
    }));

    let cell = &report.cells[0];
    assert_eq!(cell.topology_status, SdfDualCellTopologyStatus::Active);
    assert_eq!(
        cell.placement_status,
        SdfDualVertexPlacementStatus::ExactAffineQefCandidate
    );
    assert_eq!(cell.qef_terms.len(), 4);
    assert_eq!(
        cell.proposal_vertex.as_ref().map(|point| &point.x),
        Some(&r(0))
    );
}

/// The same four sign changes from primitive samples supply no exact roots.
#[test]
fn dual_contouring_signed_samples_stay_lossy_proposals() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let samples = sdf
        .sample_grid_preview(grid, SdfSamplingPrecision::F64)
        .expect("valid sampled grid");
    let report = SdfDualContouringReport::from_signed_grid_samples(samples);

    assert!(report.is_self_consistent());
    assert_eq!(report.source, SdfDualContouringSource::SignedGridSamples);
    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfDualContouringBlocker::LossyPrimitiveSamples)
    );
    assert_eq!(report.crossing_edge_count(), 4);
    assert_eq!(report.exact_edge_root_count(), 0);
    assert_eq!(report.sampled_edge_root_count(), 4);
    assert_eq!(
        report.cells[0].placement_status,
        SdfDualVertexPlacementStatus::ProposalOnly
    );
}

/// Count four incident and four in-plane edge contacts on a degenerate cell.
#[test]
fn dual_contouring_zero_endpoint_reports_degenerate_topology() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(0, -1, -1), p(1, 2, 2), [2, 2, 2]);
    let report = sdf
        .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid zero-touch grid");

    assert!(report.is_self_consistent());
    assert!(!report.is_validation_ready());
    assert_eq!(report.zero_touch_edge_count(), 8);
    assert!(
        report
            .blockers
            .contains(&SdfDualContouringBlocker::DegenerateZeroTouch)
    );
    assert_eq!(
        report.cells[0].topology_status,
        SdfDualCellTopologyStatus::DegenerateZeroTouch
    );
}

/// Four sign changes of x²−1 on [0, 2] still require nonlinear root evidence.
#[test]
fn dual_contouring_nonlinear_edge_crossing_requires_root_replay() {
    let sdf = Sdf::new(
        SdfExpr::x()
            .mul_expr(SdfExpr::x())
            .sub_expr(SdfExpr::constant(r(1))),
    );
    let grid = SdfPreviewGrid::new(p(0, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let report = sdf
        .dual_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid nonlinear grid");

    assert!(report.is_self_consistent());
    assert!(!report.is_validation_ready());
    assert_eq!(report.crossing_edge_count(), 4);
    assert_eq!(report.exact_edge_root_count(), 0);
    assert!(
        report
            .blockers
            .contains(&SdfDualContouringBlocker::UnsupportedEdgeRoot)
    );
    assert_eq!(
        report.cells[0].placement_status,
        SdfDualVertexPlacementStatus::Blocked
    );
}

/// Withhold validation and report the missing rows of a one-sample cube.
#[test]
fn dual_contouring_malformed_signed_grid_does_not_panic_or_claim_handoff() {
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let samples = SdfSamplingReport {
        precision: SdfSamplingPrecision::F64,
        metric_status: SdfMetricStatus::SampledApproximation,
        topology_status: SdfSampleTopologyStatus::PreviewOnly,
        sample_count: 1,
        non_finite_count: 0,
        negative_count: 1,
        zero_count: 0,
        positive_count: 0,
        unknown_sign_count: 0,
        samples: vec![SdfPreviewSample {
            point: p(-1, -1, -1),
            value: Some(-1.0),
        }],
    };
    let report =
        SdfDualContouringReport::from_signed_grid_samples(SdfGridSamplingReport { grid, samples });

    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfDualContouringBlocker::InvalidSampleCount)
    );
    assert!(!report.is_self_consistent());
}

/// Check the forward stencil, averaged unit gradient and retained origin proposal.
#[test]
fn gradient_contouring_plane_reports_projected_sampled_candidates() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let report = sdf
        .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid gradient-contouring grid");

    assert!(report.is_self_consistent());
    assert_eq!(report.source, SdfGradientContourSource::RetainedSdfGrid);
    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfGradientContourBlocker::LossyGradientApproximation)
    );
    assert_eq!(report.sample_count(), 8);
    assert_eq!(report.finite_gradient_count(), 8);
    assert_eq!(report.active_cell_count(), 1);
    assert_eq!(report.kept_projection_count(), 1);
    assert_eq!(report.rejected_projection_count(), 0);
    assert_eq!(
        report.projections[0].filter_status,
        SdfContourProjectionFilterStatus::KeptProposal
    );
    assert_eq!(
        report.projections[0].averaged_gradient,
        Some([1.0, 0.0, 0.0])
    );
    assert_eq!(report.projections[0].projected_point, Some([0.0, 0.0, 0.0]));
    assert_eq!(
        report.gradients[0].stencils,
        [
            SdfFiniteDifferenceStencil::Forward,
            SdfFiniteDifferenceStencil::Forward,
            SdfFiniteDifferenceStencil::Forward,
        ]
    );
}

/// Two adjacent projected cells share one proposed link across a face normal to y.
#[test]
fn gradient_contouring_connectivity_is_sampled_proposal_only() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(-2, 0, 0), p(3, 1, 1), [3, 3, 2]);
    let report = sdf
        .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid connected gradient-contouring grid");

    assert!(report.is_self_consistent());
    assert_eq!(report.active_cell_count(), 2);
    assert_eq!(report.kept_projection_count(), 2);
    assert_eq!(report.connectivity.len(), 1);
    assert_eq!(report.connectivity[0].axis, 1);
    assert_eq!(report.connectivity[0].face_crossing_count, 2);
    assert_eq!(report.connectivity_component_count, 1);
    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfGradientContourBlocker::ConnectivityProposalOnly)
    );
}

/// Reject a cell touching the plane along a face before computing a projected point.
#[test]
fn gradient_contouring_zero_touch_is_filtered_before_projection() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(0, -1, -1), p(1, 2, 2), [2, 2, 2]);
    let report = sdf
        .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid zero-touch gradient-contouring grid");

    assert!(report.is_self_consistent());
    assert_eq!(report.active_cell_count(), 1);
    assert_eq!(report.kept_projection_count(), 0);
    assert_eq!(report.rejected_projection_count(), 1);
    assert_eq!(
        report.projections[0].filter_status,
        SdfContourProjectionFilterStatus::DegenerateZeroTouch
    );
    assert!(
        report
            .blockers
            .contains(&SdfGradientContourBlocker::DegenerateZeroTouch)
    );
}

/// Keep the plane projection from external samples with its approximation blocker.
#[test]
fn gradient_contouring_external_signed_grid_remains_lossy() {
    let sdf = Sdf::new(SdfExpr::x());
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let samples = sdf
        .sample_grid_preview(grid, SdfSamplingPrecision::F64)
        .expect("valid sampled grid");
    let report = SdfGradientContourReport::from_signed_grid_samples(samples);

    assert!(report.is_self_consistent());
    assert_eq!(report.source, SdfGradientContourSource::ExternalSignedGrid);
    assert_eq!(report.kept_projection_count(), 1);
    assert!(!report.is_validation_ready());
    assert!(
        report
            .blockers
            .contains(&SdfGradientContourBlocker::LossyGradientApproximation)
    );
}

/// Distinguish missing primitive values from an unusable zero grid spacing.
#[test]
fn gradient_contouring_reports_nonfinite_samples_and_bad_steps() {
    let invalid = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(-1)));
    let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    let nonfinite = invalid
        .gradient_contouring_report_from_grid(grid, SdfSamplingPrecision::F64)
        .expect("valid grid with invalid SDF values");

    assert!(nonfinite.is_self_consistent());
    assert_eq!(nonfinite.non_finite_sample_count(), 8);
    assert!(
        nonfinite
            .blockers
            .contains(&SdfGradientContourBlocker::NonFinitePrimitiveSample)
    );
    assert!(
        nonfinite
            .blockers
            .contains(&SdfGradientContourBlocker::UnknownSampleSign)
    );

    let samples = SdfSamplingReport {
        precision: SdfSamplingPrecision::F64,
        metric_status: SdfMetricStatus::SampledApproximation,
        topology_status: SdfSampleTopologyStatus::PreviewOnly,
        sample_count: 8,
        non_finite_count: 0,
        negative_count: 4,
        zero_count: 0,
        positive_count: 4,
        unknown_sign_count: 0,
        samples: vec![
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(-1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(-1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(-1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(-1.0),
            },
            SdfPreviewSample {
                point: p(0, 0, 0),
                value: Some(1.0),
            },
        ],
    };
    let bad_step = SdfGradientContourReport::from_signed_grid_samples(SdfGridSamplingReport {
        grid: SdfPreviewGrid::new(p(0, 0, 0), p(0, 1, 1), [2, 2, 2]),
        samples,
    });

    assert!(!bad_step.is_validation_ready());
    assert!(
        bad_step
            .blockers
            .contains(&SdfGradientContourBlocker::NonFiniteOrZeroStep)
    );
}

/// A complete GLSL preview of an offset box retains preview-only status.
#[test]
fn shader_export_is_not_topology_evidence() {
    let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)).offset(r(1)));
    let report = sdf.export_glsl_preview("sdf_value", SdfSamplingPrecision::F32);

    assert!(report.is_complete());
    assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
    assert_eq!(report.non_finite_constant_count, 0);
}

/// Preserve the submitted point and outside classification after rejecting a projection.
#[test]
fn projection_replay_preserves_rejected_candidates_for_audit() {
    let sdf = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(0))));
    let proposal = SdfProjectionProposal::new(
        "external-newton-fixture",
        SdfProjectionProposalKind::LevelSetIntersection,
        p(0, 0, 10),
        p(0, 0, 1),
    );
    let report = sdf.replay_projection_proposal(proposal.clone());

    assert_eq!(report.proposal, proposal);
    assert_eq!(
        report.status,
        SdfProjectionReplayStatus::RejectedByClassification
    );
    assert_eq!(report.candidate_report.location, SdfPointLocation::Outside);
}

/// Check x−1 at three integer coordinates in input order.
#[test]
fn coordinate_preview_samples_match_input_coordinates() {
    let sdf = Sdf::new(SdfExpr::x().offset(r(1)));
    let points = [p(-2, 0, 0), p(-1, 0, 0), p(3, 0, 0)];
    let samples = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F64);

    assert_eq!(samples.samples[0].value, Some(-3.0));
    assert_eq!(samples.samples[1].value, Some(-2.0));
    assert_eq!(samples.samples[2].value, Some(2.0));
    assert_eq!(
        samples.topology_status,
        SdfSampleTopologyStatus::PreviewOnly
    );
}

/// Retain the refined approximate receipt for a sphere center with an unresolved zero coordinate.
#[test]
fn sphere_cell_report_preserves_approximate_axis_selection() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let center = Point3::new(zero, 0.into(), 0.into());
    let field = Sdf::new(SdfExpr::sphere(center, 0.into()));
    let report = field.classify_cell(&p(0, 0, 0), &p(1, 1, 1));
    assert_eq!(report.location, hypersdf::SdfCellLocation::Boundary);
    assert_eq!(
        report.evidence,
        hypersdf::SdfEvidenceStatus::Approximate {
            stage: hyperlimit::Escalation::Refined,
        }
    );
    assert!(!report.evidence.is_certified());
}

/// Certified sign buckets require a strict ordering even when the terminal
/// policy can return an approximate equality.
#[test]
fn preview_sign_counts_require_a_certificate() {
    let zero = test_uncertainty::terminal_zero(r(0));
    let point = p(0, 0, 0);
    for precision in [SdfSamplingPrecision::F32, SdfSamplingPrecision::F64] {
        for (value, known, unknown) in [(zero.clone(), 0, 1), (r(0), 1, 0)] {
            let report =
                Sdf::new(SdfExpr::constant(value)).sample_points_preview([&point], precision);
            assert_eq!(
                (report.zero_count, report.unknown_sign_count),
                (known, unknown)
            );
            assert!(report.is_self_consistent());
        }
    }
}

/// Malformed public counters can overflow even for an empty list of samples.
#[test]
fn preview_sign_counts_reject_overflow() {
    let mut report = Sdf::new(SdfExpr::x()).sample_points_preview([], SdfSamplingPrecision::F64);
    report.negative_count = usize::MAX;
    report.zero_count = 1;
    assert!(!report.is_self_consistent());
}

/// On a 64-bit host the number of points fits usize but the buffer size cannot.
#[test]
fn preview_grid_rejects_unrepresentable_point_buffer() {
    let grid = SdfPreviewGrid::new(p(0, 0, 0), p(1, 1, 1), [u32::MAX, u32::MAX, 1]);
    assert_eq!(
        grid.points(),
        Err(hypersdf::SdfGridSamplingError::TooManySamples)
    );
}

/// A grid whose count fits host indexing can still exceed the voxel-row layout.
#[test]
fn voxel_grid_rejects_unrepresentable_row_buffer() {
    let grid = SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [u32::MAX, u32::MAX, 1]);
    assert_eq!(
        Sdf::new(SdfExpr::x()).classify_voxel_grid(grid),
        Err(hypersdf::SdfVoxelGridError::TooManyCells)
    );
}

/// Completeness is coverage of the Cartesian grid, independent of row order.
#[test]
fn voxel_completeness_requires_each_index_once() {
    let grid = SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [2, 1, 2]);
    let mut batch = Sdf::new(SdfExpr::x()).classify_voxel_grid(grid).unwrap();
    batch.cells.reverse();
    assert!(batch.is_complete());
    let mut duplicate = batch.clone();
    duplicate.cells[0].index = duplicate.cells[1].index;
    assert!(!duplicate.is_complete());
    batch.cells[0].index[1] = 1;
    assert!(!batch.is_complete());
}

/// A present primitive must be finite and fit the declared precision exactly.
#[test]
fn preview_storage_matches_declared_precision() {
    let field = Sdf::new(SdfExpr::constant(1.into()));
    let point = p(0, 0, 0);
    for precision in [SdfSamplingPrecision::F32, SdfSamplingPrecision::F64] {
        let mut preview = field.sample_points_preview([&point], precision);
        assert_eq!(preview.positive_count, 1);
        for value in [1.0, -0.0, f64::from(f32::from_bits(1)), f64::from(f32::MAX)] {
            preview.samples[0].value = Some(value);
            assert!(preview.is_self_consistent());
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            preview.samples[0].value = Some(value);
            assert!(!preview.is_self_consistent(), "{precision:?} {value}");
        }
        for value in [f64::MAX, 1.0 + f64::EPSILON, f64::from_bits(1)] {
            preview.samples[0].value = Some(value);
            assert_eq!(
                preview.is_self_consistent(),
                precision == SdfSamplingPrecision::F64
            );
        }
        preview.samples[0].value = None;
        assert!(!preview.is_self_consistent());
        preview.non_finite_count = 1;
        assert!(preview.is_self_consistent());
    }
}

/// A positive dyadic below binary32 range keeps its location and strict sign.
#[test]
fn rounding_a_preview_value_leaves_the_query_point_exact() {
    let tiny = Real::try_from(f64::from_bits(1)).unwrap();
    let point = Point3::new(tiny, r(0), r(0));
    let field = Sdf::new(SdfExpr::x());
    for (precision, expected) in [
        (SdfSamplingPrecision::F32, 0.0),
        (SdfSamplingPrecision::F64, f64::from_bits(1)),
    ] {
        let preview = field.sample_points_preview([&point], precision);
        assert_eq!(preview.samples[0].point, point);
        assert_eq!(preview.samples[0].value, Some(expected));
        assert_eq!((preview.positive_count, preview.zero_count), (1, 0));
        assert!(preview.is_self_consistent());
    }
}

/// Nearest distance proves disjointness or contact. Only the farthest
/// distance can prove strict containment. Include singleton, flat and
/// reversed cells, a zero-radius center and a rejected squared radius.
#[test]
fn ball_cells_keep_domain_and_both_distance_extrema() {
    use SdfCellLocation::{Boundary, ConservativeInside, ConservativeOutside, Unknown};
    let center = p(0, 0, 0);
    let ball = Sdf::new(SdfExpr::sphere(center.clone(), r(4)));
    for (a, b, location) in [
        (center.clone(), center.clone(), ConservativeInside),
        (p(-1, -1, 0), p(1, 1, 0), ConservativeInside),
        (center.clone(), p(2, 0, 0), Boundary),
        (p(-3, 0, 0), p(3, 0, 0), Boundary),
        (p(2, 0, 0), p(3, 1, 1), Boundary),
        (p(2, 1, 0), p(3, 2, 1), ConservativeOutside),
    ] {
        for (first, second) in [(&a, &b), (&b, &a)] {
            let report = ball.classify_cell(first, second);
            assert_eq!(report.location, location);
            assert!(report.evidence.is_certified());
        }
    }
    let point = Sdf::new(SdfExpr::sphere(center.clone(), r(0)));
    let report = point.classify_cell(&p(-1, -1, -1), &p(1, 1, 1));
    assert_eq!(report.location, Boundary);
    assert!(report.evidence.is_certified());
    let invalid = Sdf::new(SdfExpr::sphere(center.clone(), r(-1)));
    assert_eq!(invalid.facts().domain_status, SdfDomainStatus::Invalid);
    let sample = invalid.classify_point(&center);
    assert_eq!(sample.location, SdfPointLocation::Unknown);
    assert!(!sample.evidence.is_certified());
    let cell = invalid.classify_cell(&center, &center);
    assert_eq!(cell.location, Unknown);
    assert!(!cell.evidence.is_certified());
}

/// Along a cell of width h = 2^-640 the squared distance to r = 2^700
/// crosses r²−1. A terminal tie in width cannot justify discarding the
/// closer endpoint when the caller reverses the cell.
#[test]
fn sphere_cell_crosses_a_terminal_width_in_both_orders() {
    let h = r(2).powi_i64(-640).unwrap();
    let distance = r(2).powi_i64(700).unwrap();
    let threshold = &distance * &distance - Real::one();
    let center = Point3::new(distance, 0.into(), 0.into());
    let field = Sdf::new(SdfExpr::sphere(center, threshold));
    for reverse in [false, true] {
        let a = p(0, 0, 0);
        let b = Point3::new(
            h.clone() + test_uncertainty::terminal_zero(r(0)),
            0.into(),
            0.into(),
        );
        let (first, second) = if reverse { (&b, &a) } else { (&a, &b) };
        let report = field.classify_cell(first, second);
        assert_eq!(report.location, SdfCellLocation::Boundary);
        assert_eq!(
            report.evidence,
            hypersdf::SdfEvidenceStatus::Approximate {
                stage: hyperlimit::Escalation::Refined,
            }
        );
        assert!(report.is_self_consistent());
    }
}
