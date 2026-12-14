//! Direct, prepared and row-based voxelization of exact triangle surfaces and solids.
use hyperreal::{Rational, Real};
use hypervoxel::{
    ExactTriangle3, ExactTriangleSolid, ExactTriangleSolidMesh, ExactTriangleSurfaceMesh,
    GridFrame, HypervoxelError, MaterialRegionId, OccupancyState, VoxelAddress,
    VoxelTriangleMeshClassification, VoxelTriangleSolidClassification, VoxelizationPolicy,
    classify_cell_against_exact_triangle_solid, classify_cell_against_triangle_solid_mesh,
    classify_cell_against_triangle_surface_mesh, voxelize_exact_triangle_solid,
    voxelize_exact_triangle_solid_by_adaptive_axis_sweeps,
    voxelize_exact_triangle_solid_by_adaptive_local_component_consensus,
    voxelize_exact_triangle_solid_by_axis_sweeps,
    voxelize_exact_triangle_solid_by_component_consensus,
    voxelize_exact_triangle_solid_by_components,
    voxelize_exact_triangle_solid_by_consensus_axis_sweeps,
    voxelize_exact_triangle_solid_by_local_component_consensus, voxelize_exact_triangle_solid_mesh,
    voxelize_exact_triangle_surface_mesh,
};
use proptest::prelude::*;

/// Embed a signed coordinate without floating-point conversion.
fn r(value: i64) -> Real {
    value.into()
}

/// Construct the exact fraction used by the shear fixture.
fn rf(numerator: i64, denominator: u64) -> Real {
    Rational::fraction(numerator, denominator).unwrap().into()
}

/// Build a unit-pitch test cube at the given finest level.
fn frame(depth: u8) -> GridFrame {
    GridFrame::unit(depth).unwrap()
}

/// Attach face ID zero to a directed fixture triangle.
fn tri(vertices: [[Real; 3]; 3]) -> ExactTriangle3 {
    ExactTriangle3::new(vertices, Some(0))
}

/// Split each oriented integer box face into two triangles.
fn rectangular_box_triangles(min: [i64; 3], max: [i64; 3]) -> Vec<ExactTriangle3> {
    let p = |x, y, z| [r(x), r(y), r(z)];
    vec![
        tri([
            p(min[0], min[1], min[2]),
            p(min[0], max[1], max[2]),
            p(min[0], max[1], min[2]),
        ]),
        tri([
            p(min[0], min[1], min[2]),
            p(min[0], min[1], max[2]),
            p(min[0], max[1], max[2]),
        ]),
        tri([
            p(max[0], min[1], min[2]),
            p(max[0], max[1], min[2]),
            p(max[0], min[1], max[2]),
        ]),
        tri([
            p(max[0], max[1], min[2]),
            p(max[0], max[1], max[2]),
            p(max[0], min[1], max[2]),
        ]),
        tri([
            p(min[0], min[1], min[2]),
            p(max[0], min[1], min[2]),
            p(min[0], min[1], max[2]),
        ]),
        tri([
            p(max[0], min[1], min[2]),
            p(max[0], min[1], max[2]),
            p(min[0], min[1], max[2]),
        ]),
        tri([
            p(min[0], max[1], min[2]),
            p(min[0], max[1], max[2]),
            p(max[0], max[1], min[2]),
        ]),
        tri([
            p(max[0], max[1], min[2]),
            p(min[0], max[1], max[2]),
            p(max[0], max[1], max[2]),
        ]),
        tri([
            p(min[0], min[1], min[2]),
            p(min[0], max[1], min[2]),
            p(max[0], min[1], min[2]),
        ]),
        tri([
            p(max[0], min[1], min[2]),
            p(min[0], max[1], min[2]),
            p(max[0], max[1], min[2]),
        ]),
        tri([
            p(min[0], min[1], max[2]),
            p(max[0], min[1], max[2]),
            p(min[0], max[1], max[2]),
        ]),
        tri([
            p(max[0], min[1], max[2]),
            p(max[0], max[1], max[2]),
            p(min[0], max[1], max[2]),
        ]),
    ]
}

/// Wrap the twelve triangles of a cube in a retained surface.
fn cube_surface(min: i64, max: i64) -> ExactTriangleSurfaceMesh {
    ExactTriangleSurfaceMesh::new(rectangular_box_triangles([min, min, min], [max, max, max]))
}

/// Shear each cube vertex by adding half its z coordinate to x.
fn sheared_box_surface(min: i64, max: i64) -> ExactTriangleSurfaceMesh {
    let p = |x: i64, y: i64, z: i64| [r(x) + rf(z, 2), r(y), r(z)];
    ExactTriangleSurfaceMesh::new(vec![
        tri([p(min, min, min), p(min, max, max), p(min, max, min)]),
        tri([p(min, min, min), p(min, min, max), p(min, max, max)]),
        tri([p(max, min, min), p(max, max, min), p(max, min, max)]),
        tri([p(max, max, min), p(max, max, max), p(max, min, max)]),
        tri([p(min, min, min), p(max, min, min), p(min, min, max)]),
        tri([p(max, min, min), p(max, min, max), p(min, min, max)]),
        tri([p(min, max, min), p(min, max, max), p(max, max, min)]),
        tri([p(max, max, min), p(min, max, max), p(max, max, max)]),
        tri([p(min, min, min), p(min, max, min), p(max, min, min)]),
        tri([p(max, min, min), p(min, max, min), p(max, max, min)]),
        tri([p(min, min, max), p(max, min, max), p(min, max, max)]),
        tri([p(max, min, max), p(max, max, max), p(min, max, max)]),
    ])
}

/// Prepare a cube with producer closure evidence and a unit-pitch frame.
fn exact_cube(depth: u8, min: i64, max: i64) -> (GridFrame, ExactTriangleSolid) {
    let frame = frame(depth);
    let solid = ExactTriangleSolidMesh::new(cube_surface(min, max), true);
    let solid = ExactTriangleSolid::new(solid).unwrap();
    (frame, solid)
}

/// Check closed-cell contact with a triangle on the zero-z plane.
#[test]
fn exact_triangle_surface_classifies_boundary_without_float_tolerances() {
    let frame = frame(1);
    let mesh = ExactTriangleSurfaceMesh::new(vec![tri([
        [r(0), r(0), r(0)],
        [r(2), r(0), r(0)],
        [r(0), r(2), r(0)],
    ])]);
    let address = VoxelAddress::new(1, [0, 0, 0]).unwrap();
    assert_eq!(
        classify_cell_against_triangle_surface_mesh(address, &frame, &mesh).unwrap(),
        VoxelTriangleMeshClassification::Boundary
    );

    let (grid, report) = voxelize_exact_triangle_surface_mesh(
        frame,
        &mesh,
        MaterialRegionId(3),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert!(!grid.is_empty());
    assert_eq!(report.unknown_cells, 0);
}

/// Reject missing surface rows and a collinear triple during whole-frame intake.
#[test]
fn exact_triangle_surface_rejects_empty_and_degenerate_sources() {
    let frame = frame(1);
    let empty = ExactTriangleSurfaceMesh::new(Vec::new());
    assert!(
        voxelize_exact_triangle_surface_mesh(
            frame.clone(),
            &empty,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .is_err()
    );

    let degenerate = ExactTriangleSurfaceMesh::new(vec![tri([
        [r(0), r(0), r(0)],
        [r(1), r(1), r(1)],
        [r(2), r(2), r(2)],
    ])]);
    assert!(
        voxelize_exact_triangle_surface_mesh(
            frame,
            &degenerate,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .is_err()
    );
}

/// Use three cells to check boundary, interior and exterior decisions.
#[test]
fn exact_triangle_solid_classifies_boundary_inside_and_outside() {
    let frame = frame(3);
    let solid = ExactTriangleSolidMesh::new(cube_surface(2, 6), true);
    let boundary = VoxelAddress::new(3, [2, 3, 3]).unwrap();
    let inside = VoxelAddress::new(3, [3, 3, 3]).unwrap();
    let outside = VoxelAddress::new(3, [0, 0, 0]).unwrap();
    assert_eq!(
        classify_cell_against_triangle_solid_mesh(boundary, &frame, &solid).unwrap(),
        VoxelTriangleSolidClassification::Boundary
    );
    assert_eq!(
        classify_cell_against_triangle_solid_mesh(inside, &frame, &solid).unwrap(),
        VoxelTriangleSolidClassification::Inside
    );
    assert_eq!(
        classify_cell_against_triangle_solid_mesh(outside, &frame, &solid).unwrap(),
        VoxelTriangleSolidClassification::Outside
    );
}

/// Compare stored cells and aggregate facts after exact bounding-box culling.
#[test]
fn scheduled_and_direct_solid_voxelization_match() {
    let (frame, solid) = exact_cube(3, 2, 6);
    let (direct_grid, direct_report) = voxelize_exact_triangle_solid_mesh(
        frame.clone(),
        solid.mesh(),
        MaterialRegionId(4),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    let (scheduled_grid, scheduled_report, schedule) = voxelize_exact_triangle_solid(
        frame,
        &solid,
        MaterialRegionId(4),
        VoxelizationPolicy::conservative_cover(),
    )
    .unwrap();
    assert_eq!(scheduled_grid, direct_grid);
    assert_eq!(scheduled_report.aggregate, direct_report.aggregate);
    assert_eq!(scheduled_report.unknown_cells, 0);
    assert!(schedule.boundary_aabb_rejections > 0);
}

/// The maximum-depth frame cannot fit even one dense classifier array on this host.
#[test]
fn unaddressable_dense_sweep_returns_a_typed_error() {
    let (frame, solid) = exact_cube(21, 1, 2);
    let result = voxelize_exact_triangle_solid_by_axis_sweeps(
        frame,
        &solid,
        MaterialRegionId(1),
        VoxelizationPolicy::conservative_cover(),
    );
    let expected = match usize::try_from(1_u64 << 63) {
        Ok(cells) => HypervoxelError::TriangleScheduleAllocation { cells },
        Err(_) => HypervoxelError::AddressOverflow,
    };
    assert_eq!(result.unwrap_err(), expected);
}

/// Compare per-cell fill with component and axis-sweep schedules.
#[test]
fn component_and_sweep_accelerators_match_per_cell_classification() {
    let (frame, solid) = exact_cube(3, 2, 6);
    let policy = VoxelizationPolicy::conservative_cover();
    let material = MaterialRegionId(5);
    let (expected, _, _) =
        voxelize_exact_triangle_solid(frame.clone(), &solid, material, policy.clone()).unwrap();
    let (components, _, component_schedule) = voxelize_exact_triangle_solid_by_components(
        frame.clone(),
        &solid,
        material,
        policy.clone(),
    )
    .unwrap();
    let (axis, _, axis_schedule) = voxelize_exact_triangle_solid_by_axis_sweeps(
        frame.clone(),
        &solid,
        material,
        policy.clone(),
    )
    .unwrap();
    let (adaptive, _, adaptive_schedule) = voxelize_exact_triangle_solid_by_adaptive_axis_sweeps(
        frame.clone(),
        &solid,
        material,
        policy.clone(),
    )
    .unwrap();
    let (consensus, _, consensus_schedule) =
        voxelize_exact_triangle_solid_by_consensus_axis_sweeps(frame, &solid, material, policy)
            .unwrap();

    assert_eq!(components, expected);
    assert_eq!(axis, expected);
    assert_eq!(adaptive, expected);
    assert_eq!(consensus, expected);
    assert_eq!(component_schedule.unknown_components, 0);
    assert_eq!(component_schedule.exterior_components, 1);
    assert!(axis_schedule.exact_axis_sweep_ready);
    assert!(adaptive_schedule.exact_adaptive_axis_sweep_ready);
    assert!(consensus_schedule.exact_consensus_axis_sweep_ready);
}

/// Compare three component consensus paths on a rationally sheared solid.
#[test]
fn component_consensus_variants_match_per_cell_on_sheared_solid() {
    let frame = frame(3);
    let solid =
        ExactTriangleSolid::new(ExactTriangleSolidMesh::new(sheared_box_surface(1, 5), true))
            .unwrap();
    let policy = VoxelizationPolicy::conservative_cover();
    let material = MaterialRegionId(6);
    let (expected, _, _) =
        voxelize_exact_triangle_solid(frame.clone(), &solid, material, policy.clone()).unwrap();
    let (global, _, global_schedule) = voxelize_exact_triangle_solid_by_component_consensus(
        frame.clone(),
        &solid,
        material,
        policy.clone(),
    )
    .unwrap();
    let (local, _, local_schedule) = voxelize_exact_triangle_solid_by_local_component_consensus(
        frame.clone(),
        &solid,
        material,
        policy.clone(),
    )
    .unwrap();
    let (adaptive, _, adaptive_schedule) =
        voxelize_exact_triangle_solid_by_adaptive_local_component_consensus(
            frame, &solid, material, policy,
        )
        .unwrap();

    assert_eq!(global, expected);
    assert_eq!(local, expected);
    assert_eq!(adaptive, expected);
    assert!(global_schedule.exact_component_consensus_ready);
    assert!(local_schedule.exact_component_consensus_ready);
    assert!(adaptive_schedule.exact_component_consensus_ready);
}

/// Classify an interior cell while counting rejected triangle bounds.
#[test]
fn classifier_reuses_exact_schedule() {
    let (frame, solid) = exact_cube(3, 2, 6);
    let inside = VoxelAddress::new(3, [3, 3, 3]).unwrap();
    let report = classify_cell_against_exact_triangle_solid(inside, &frame, &solid).unwrap();
    assert_eq!(
        report.classification,
        VoxelTriangleSolidClassification::Inside
    );
    assert!(report.boundary_aabb_rejections > 0);
}

/// Refuse preparation when the producer declines closed-solid replay.
#[test]
fn exact_triangle_solid_rejects_open_source() {
    let solid = ExactTriangleSolidMesh::new(cube_surface(1, 3), false);
    assert_eq!(
        ExactTriangleSolid::new(solid),
        Err(HypervoxelError::InvalidSourceGeometry {
            reason: "triangle solid mesh lacks exact closed-solid replay"
        })
    );
}

proptest! {
    /// Vary cube extent and frame depth and compare stored cells, counts and certainty.
    #[test]
    fn generated_cube_solids_match_direct_and_scheduled_paths(
        depth in 2_u8..4,
        min in 0_i64..2,
        extent in 1_i64..3,
    ) {
        let frame = frame(depth);
        let cells = 1_i64 << depth;
        let max = (min + extent).min(cells);
        prop_assume!(min < max);
        let mesh = ExactTriangleSolidMesh::new(cube_surface(min, max), true);
        let solid = ExactTriangleSolid::new(mesh.clone()).unwrap();
        let policy = VoxelizationPolicy::conservative_cover();
        let (direct, direct_report) = voxelize_exact_triangle_solid_mesh(
            frame.clone(), &mesh, MaterialRegionId(9), policy.clone(),
        ).unwrap();
        let (cached, cached_report, _) = voxelize_exact_triangle_solid(
            frame, &solid, MaterialRegionId(9), policy,
        ).unwrap();
        prop_assert_eq!(&cached, &direct);
        prop_assert_eq!(cached_report.aggregate, direct_report.aggregate);
        prop_assert_eq!(cached_report.unknown_cells, 0);
        prop_assert!(!cached.iter().any(|(_, cell)| cell.occupancy == OccupancyState::Unknown));
    }
}

/// All source rows of a single-cell classification must be admissible, even
/// when a preceding triangle already intersects the cell.
#[test]
fn empty_and_partly_degenerate_sources_do_not_publish_cell_classifications() {
    let frame = GridFrame::unit(0).unwrap();
    let address = VoxelAddress::root();
    let good = ExactTriangle3::new(
        [[r(0), r(0), r(0)], [r(1), r(0), r(0)], [r(0), r(1), r(0)]],
        Some(0),
    );
    let bad = ExactTriangle3::new(
        [[r(0), r(0), r(0)], [r(0), r(0), r(0)], [r(0), r(0), r(0)]],
        Some(1),
    );
    for (rows, reason) in [
        (vec![], "triangle surface mesh has no triangles"),
        (
            vec![good.clone(), bad.clone()],
            "triangle surface mesh contains degenerate triangles",
        ),
        (
            vec![bad, good],
            "triangle surface mesh contains degenerate triangles",
        ),
    ] {
        let surface = ExactTriangleSurfaceMesh::new(rows);
        assert_eq!(
            classify_cell_against_triangle_surface_mesh(address, &frame, &surface),
            Err(HypervoxelError::InvalidSourceGeometry { reason })
        );
        let solid = ExactTriangleSolidMesh::new(surface, true);
        assert_eq!(
            classify_cell_against_triangle_solid_mesh(address, &frame, &solid),
            Err(HypervoxelError::InvalidSourceGeometry { reason })
        );
    }
}

/// The addition formula makes this expression zero, while its strict scalar
/// enclosure still spans both signs at the current refinement floor.
fn unresolved_sine_identity() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// The triangle contains the origin and has unit projected area determinant
/// in xy. A small unresolved tilt must allow preflight and closed-cell contact.
#[test]
fn triangle_preflight_uses_a_nonzero_projected_area() {
    let tilt = unresolved_sine_identity() + Real::new("1e-700".parse().unwrap());
    let mesh = ExactTriangleSurfaceMesh::new(vec![tri([
        [r(0), r(0), r(0)],
        [r(1), r(0), tilt],
        [r(0), r(1), r(0)],
    ])]);
    assert!(mesh.report().exact_triangle_source_ready);
    let address = VoxelAddress::new(0, [0; 3]).unwrap();
    assert_eq!(
        classify_cell_against_triangle_surface_mesh(address, &frame(0), &mesh).unwrap(),
        VoxelTriangleMeshClassification::Boundary
    );
}

/// The lower box face has unresolved incidence with z=0. Its upper face lies
/// inside the closed cell at z=1/2. Source order must not hide that contact.
#[test]
fn later_facet_certifies_contact_after_unresolved_cell_ordering() {
    let mut rows = rectangular_box_triangles([0; 3], [1; 3]);
    let bottom = -(unresolved_sine_identity() + Real::new("1e-700".parse().unwrap()));
    for row in &mut rows {
        for vertex in &mut row.vertices {
            vertex[2] = if vertex[2] == Real::zero() {
                bottom.clone()
            } else {
                rf(1, 2)
            };
        }
    }
    rows.rotate_left(8);
    let address = VoxelAddress::new(0, [0; 3]).unwrap();
    // These two bottom facets have no certified point on either side of z=0.
    let bottom_only = ExactTriangleSurfaceMesh::new(rows[..2].to_vec());
    assert!(matches!(
        classify_cell_against_triangle_surface_mesh(address, &frame(0), &bottom_only),
        Err(HypervoxelError::UnknownScalarOrdering {
            field: "triangle-aabb"
        })
    ));
    for (rows, skipped_unknown) in [
        (rows.clone(), true),
        (rows.into_iter().rev().collect(), false),
    ] {
        let surface = ExactTriangleSurfaceMesh::new(rows);
        let solid =
            ExactTriangleSolid::new(ExactTriangleSolidMesh::new(surface.clone(), true)).unwrap();
        assert_eq!(
            classify_cell_against_triangle_surface_mesh(address, &frame(0), &surface).unwrap(),
            VoxelTriangleMeshClassification::Boundary
        );
        let report =
            classify_cell_against_exact_triangle_solid(address, &frame(0), &solid).unwrap();
        assert_eq!(
            report.classification,
            VoxelTriangleSolidClassification::Boundary
        );
        assert_eq!(report.boundary_unknown, skipped_unknown);
        assert_eq!(report.is_fully_certified(), !skipped_unknown);
        assert!(report.ray_attempts.is_empty());
        let (_, counts) = voxelize_exact_triangle_surface_mesh(
            frame(0),
            &surface,
            MaterialRegionId(1),
            VoxelizationPolicy::conservative_cover(),
        )
        .unwrap();
        assert_eq!(counts.boundary_cells, 1);
        assert_eq!(counts.unknown_cells, 0);
    }
}

/// Strict preflight must distinguish an unproved triangle from a proved degenerate row.
#[test]
fn unresolved_triangle_preflight_preserves_predicate_failure() {
    let zero = unresolved_sine_identity();
    let mut rows = rectangular_box_triangles([0; 3], [2; 3]);
    let triangle = tri([[r(0), r(0), r(0)], [r(1), r(0), r(0)], [r(0), zero, r(0)]]);
    assert!(triangle.report().unknown_predicate);
    rows.push(triangle);
    let solid = ExactTriangleSolidMesh::new(ExactTriangleSurfaceMesh::new(rows), true);
    let material = MaterialRegionId(1);
    let policy = VoxelizationPolicy::conservative_cover();
    let surface_error =
        voxelize_exact_triangle_surface_mesh(frame(0), solid.surface(), material, policy.clone())
            .unwrap_err();
    assert_eq!(
        surface_error,
        voxelize_exact_triangle_solid_mesh(frame(0), &solid, material, policy).unwrap_err()
    );
    assert_eq!(surface_error, ExactTriangleSolid::new(solid).unwrap_err());
    assert_eq!(
        surface_error,
        HypervoxelError::TrianglePreflightUndecided {
            triangle_index: 12,
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        }
    );
}

/// Reaching a finite frame face proves exterior only with evidence about the geometry beyond it.
#[test]
fn component_schedulers_classify_solids_that_extend_beyond_the_frame() {
    let frame = frame(2);
    let material = MaterialRegionId(6);
    let policy = VoxelizationPolicy::conservative_cover();
    for max_x in [8, 2] {
        let surface =
            ExactTriangleSurfaceMesh::new(rectangular_box_triangles([-2; 3], [max_x, 8, 8]));
        let solid = ExactTriangleSolid::new(ExactTriangleSolidMesh::new(surface, true)).unwrap();
        let (grid, report, components) = voxelize_exact_triangle_solid_by_components(
            frame.clone(),
            &solid,
            material,
            policy.clone(),
        )
        .unwrap();
        let mut outputs = vec![(grid, report, components.exterior_components)];
        for run in [
            voxelize_exact_triangle_solid_by_component_consensus,
            voxelize_exact_triangle_solid_by_local_component_consensus,
            voxelize_exact_triangle_solid_by_adaptive_local_component_consensus,
        ] {
            let (grid, report, schedule) =
                run(frame.clone(), &solid, material, policy.clone()).unwrap();
            outputs.push((grid, report, schedule.exterior_components));
        }
        for (grid, report, exterior_shortcuts) in outputs {
            for x in 0..4 {
                let expected = if max_x == 8 || x == 0 {
                    OccupancyState::Filled
                } else if x == 3 {
                    OccupancyState::Empty
                } else {
                    OccupancyState::Boundary
                };
                for y in 0..4 {
                    for z in 0..4 {
                        let address = VoxelAddress::new(2, [x, y, z]).unwrap();
                        assert_eq!(
                            grid.get(address).unwrap().occupancy,
                            expected,
                            "box ends at {max_x}, cell {address:?}"
                        );
                    }
                }
            }
            assert_eq!(exterior_shortcuts, 0);
            assert!(report.exact_topology_ready());
        }
    }
}

/// Compare parity schedules to a closed-face and open-interior oracle for two distinct shells.
#[test]
fn nested_and_overlapping_shells_preserve_boundary_and_parity() {
    let frame = frame(3);
    let material = MaterialRegionId(2);
    let policy = VoxelizationPolicy::conservative_cover();
    for shells in [[(0_i64, 8_i64), (2, 6)], [(0, 5), (2, 7)]] {
        let mut triangles = Vec::new();
        for (lo, hi) in shells {
            triangles.extend(rectangular_box_triangles([lo; 3], [hi; 3]));
        }
        let mesh = ExactTriangleSolidMesh::new(ExactTriangleSurfaceMesh::new(triangles), true);
        let (direct, _) =
            voxelize_exact_triangle_solid_mesh(frame.clone(), &mesh, material, policy.clone())
                .unwrap();
        let solid = ExactTriangleSolid::new(mesh).unwrap();
        let (swept, _, _) = voxelize_exact_triangle_solid_by_axis_sweeps(
            frame.clone(),
            &solid,
            material,
            policy.clone(),
        )
        .unwrap();
        let (adaptive, _, _) = voxelize_exact_triangle_solid_by_adaptive_local_component_consensus(
            frame.clone(),
            &solid,
            material,
            policy.clone(),
        )
        .unwrap();
        for x in 0_i64..8 {
            for y in 0_i64..8 {
                for z in 0_i64..8 {
                    let coords = [x, y, z];
                    let mut boundary = false;
                    let mut inside = false;
                    for (lo, hi) in shells {
                        if coords.iter().all(|&n| n + 1 >= lo && n <= hi) {
                            if coords.iter().any(|&n| n <= lo || n + 1 >= hi) {
                                boundary = true;
                            } else {
                                inside = !inside;
                            }
                        }
                    }
                    let expected = if boundary {
                        OccupancyState::Boundary
                    } else if inside {
                        OccupancyState::Filled
                    } else {
                        OccupancyState::Empty
                    };
                    let address = VoxelAddress::new(3, coords.map(|n| n as u64)).unwrap();
                    for grid in [&direct, &swept, &adaptive] {
                        assert_eq!(
                            grid.get(address).unwrap().occupancy,
                            expected,
                            "{shells:?} at {coords:?}"
                        );
                    }
                }
            }
        }
    }
}
