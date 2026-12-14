//! Exact triangle-surface voxelization handoff.
//!
//! This module is the `hypervoxel` consumer-side path for exact
//! mesh/BREP-style triangle evidence. It materializes two related handoffs:
//! a conservative surface cover, where cells whose exact AABBs intersect
//! retained source triangles become boundary cells, and a closed-solid cover,
//! where strict non-boundary cells are filled by exact ray-parity tests.
//!
//! The cell/triangle test is the exact separating-axis test of
//! Akenine-Möller: the three box axes, triangle plane normal, and nine
//! edge-cross-axis directions. Doubled cell-centered coordinates avoid
//! division while retaining exact closed-boundary contact. Topology changes
//! only after proof-producing comparisons; undecided comparisons stay
//! explicit unknowns.

use hyperlimit::{
    Aabb3Intersection, PredicateOutcome, RayTriangleIntersection, Triangle3Location,
    classify_aabb3_intersection, classify_point_triangle3,
    classify_ray_triangle3_intersection_report,
};
use hyperreal::{Rational, Real};

use crate::{
    BoundaryPolicy, CellBounds, GridFrame, HypervoxelError, HypervoxelResult, MaterialRegionId,
    OccupancyState, QuantizationPolicy, SparseVoxelGrid, VoxelAddress, VoxelAggregateFacts,
    VoxelCell, VoxelPayload, VoxelPredicateCertificateReport, VoxelizationPolicy,
    VoxelizationReport,
};

/// Exact triangle supplied by a mesh/BREP owner.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactTriangle3 {
    /// Triangle vertices in source coordinates.
    pub vertices: [[Real; 3]; 3],
    /// Optional retained source face id.
    pub source_face: Option<u64>,
}

impl ExactTriangle3 {
    /// Creates an exact triangle from retained coordinates.
    pub const fn new(vertices: [[Real; 3]; 3], source_face: Option<u64>) -> Self {
        Self {
            vertices,
            source_face,
        }
    }

    /// Reports whether this triangle is structurally usable for voxelization.
    pub fn report(&self) -> ExactTriangle3Report {
        let (_, location) = self.points_and_location();
        let degenerate = matches!(
            location,
            PredicateOutcome::Decided {
                value: Triangle3Location::Degenerate,
                ..
            }
        );
        let unknown_predicate = matches!(location, PredicateOutcome::Unknown { .. });
        ExactTriangle3Report {
            degenerate,
            unknown_predicate,
            exact_triangle_ready: !degenerate && !unknown_predicate,
        }
    }

    /// Convert the vertices once and classify the first point on its own triangle under strict policy.
    fn points_and_location(
        &self,
    ) -> ([hyperlimit::Point3; 3], PredicateOutcome<Triangle3Location>) {
        let points = self.points();
        let location = classify_point_triangle3(
            &points[0],
            &points[1],
            &points[2],
            &points[0],
            hyperlimit::PredicatePolicy::STRICT,
        );
        (points, location)
    }

    /// Return predicate-ready vertices or the first-point test's source-row diagnostic.
    pub(crate) fn checked_points(
        &self,
        triangle_index: usize,
    ) -> HypervoxelResult<[hyperlimit::Point3; 3]> {
        let (points, location) = self.points_and_location();
        match location {
            PredicateOutcome::Decided {
                value: Triangle3Location::Degenerate,
                ..
            } => Err(HypervoxelError::InvalidSourceGeometry {
                reason: "triangle surface mesh contains degenerate triangles",
            }),
            PredicateOutcome::Decided { .. } => Ok(points),
            PredicateOutcome::Unknown { needed, stage } => {
                Err(HypervoxelError::TrianglePreflightUndecided {
                    triangle_index,
                    needed,
                    stage,
                })
            }
        }
    }

    /// Copy exact source coordinates into the predicate kernel in original winding order.
    pub(crate) fn points(&self) -> [hyperlimit::Point3; 3] {
        [
            point3(&self.vertices[0]),
            point3(&self.vertices[1]),
            point3(&self.vertices[2]),
        ]
    }
}

/// Preflight report for one [`ExactTriangle3`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExactTriangle3Report {
    /// The triangle vertices were certified degenerate.
    pub degenerate: bool,
    /// Triangle readiness could not be certified.
    pub unknown_predicate: bool,
    /// The triangle can participate in exact surface voxelization.
    pub exact_triangle_ready: bool,
}

/// Exact triangle-surface handoff from a mesh/BREP owner.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactTriangleSurfaceMesh {
    /// Retained source triangles.
    triangles: Vec<ExactTriangle3>,
    /// Qualifications of the source construction and validation performed on adapter intake.
    #[cfg(feature = "hypermesh-adapter")]
    pub(crate) hypermesh_construction: Option<hypermesh::ConstructionEvidence>,
}

impl ExactTriangleSurfaceMesh {
    /// Creates a retained exact triangle-surface handoff.
    pub fn new(triangles: Vec<ExactTriangle3>) -> Self {
        Self {
            triangles,
            #[cfg(feature = "hypermesh-adapter")]
            hypermesh_construction: None,
        }
    }

    /// Borrow the source triangles in producer order, including their face IDs.
    pub fn triangles(&self) -> &[ExactTriangle3] {
        &self.triangles
    }

    /// Take ownership of the face rows for editing. The returned rows alone
    /// carry face IDs; retain the surface receipt separately for derived data.
    pub fn into_triangles(self) -> Vec<ExactTriangle3> {
        self.triangles
    }

    /// Read inherited source qualifications and the intake’s consumed predicate certainty.
    #[cfg(feature = "hypermesh-adapter")]
    pub fn hypermesh_construction(&self) -> Option<hypermesh::ConstructionEvidence> {
        self.hypermesh_construction
    }

    /// Reports whether this retained triangle set is an exact source handoff.
    pub fn report(&self) -> ExactTriangleSurfaceMeshReport {
        let mut degenerate_triangle_count = 0_usize;
        let mut unknown_triangle_count = 0_usize;
        for triangle in &self.triangles {
            let report = triangle.report();
            degenerate_triangle_count += usize::from(report.degenerate);
            unknown_triangle_count += usize::from(report.unknown_predicate);
        }
        let triangle_count = self.triangles.len();
        let empty_triangle_set = triangle_count == 0;
        let exact_triangle_source_ready =
            !empty_triangle_set && degenerate_triangle_count == 0 && unknown_triangle_count == 0;
        ExactTriangleSurfaceMeshReport {
            triangle_count,
            empty_triangle_set,
            degenerate_triangle_count,
            unknown_triangle_count,
            exact_triangle_source_ready,
        }
    }
}

/// Preflight report for an [`ExactTriangleSurfaceMesh`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExactTriangleSurfaceMeshReport {
    /// Number of retained source triangles.
    pub triangle_count: usize,
    /// Whether no source triangles were supplied.
    pub empty_triangle_set: bool,
    /// Number of certified degenerate triangles.
    pub degenerate_triangle_count: usize,
    /// Number of triangles whose predicate readiness was undecided.
    pub unknown_triangle_count: usize,
    /// Whether source triangles are ready for exact surface voxelization.
    pub exact_triangle_source_ready: bool,
}

/// Exact closed triangle-solid handoff from a mesh/BREP owner.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactTriangleSolidMesh {
    /// Retained source surface triangles.
    surface: ExactTriangleSurfaceMesh,
    /// Whether the producer reported exact closed-solid replay for these
    /// triangles.
    exact_closed_solid_replay_available: bool,
}

impl ExactTriangleSolidMesh {
    /// Associate a producer-supplied closed-solid replay claim with these immutable
    /// rows. Triangle preflight runs separately when classifying or preparing the solid.
    pub const fn new(
        surface: ExactTriangleSurfaceMesh,
        exact_closed_solid_replay_available: bool,
    ) -> Self {
        Self {
            surface,
            exact_closed_solid_replay_available,
        }
    }

    /// Borrow the immutable surface to which the producer attached the replay claim.
    pub fn surface(&self) -> &ExactTriangleSurfaceMesh {
        &self.surface
    }

    /// Transfer the surface and its construction history out of the closed-solid carrier.
    pub fn into_surface(self) -> ExactTriangleSurfaceMesh {
        self.surface
    }

    /// Whether the producer supplied exact closure evidence for this triangle set.
    pub fn exact_closed_solid_replay_available(&self) -> bool {
        self.exact_closed_solid_replay_available
    }

    /// Require producer closure evidence before any solid classification.
    pub(crate) fn require_closed_replay(&self) -> HypervoxelResult<()> {
        if self.exact_closed_solid_replay_available {
            Ok(())
        } else {
            Err(HypervoxelError::InvalidSourceGeometry {
                reason: "triangle solid mesh lacks exact closed-solid replay",
            })
        }
    }

    /// Reports whether this retained triangle set is ready for exact solid
    /// filling.
    pub fn report(&self) -> ExactTriangleSolidMeshReport {
        let surface = self.surface.report();
        let exact_solid_source_ready =
            surface.exact_triangle_source_ready && self.exact_closed_solid_replay_available;
        ExactTriangleSolidMeshReport {
            surface,
            exact_closed_solid_replay_available: self.exact_closed_solid_replay_available,
            exact_solid_source_ready,
        }
    }
}

/// Preflight report for an [`ExactTriangleSolidMesh`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExactTriangleSolidMeshReport {
    /// Surface-triangle source readiness.
    pub surface: ExactTriangleSurfaceMeshReport,
    /// Whether producer-side closed-solid replay was available.
    pub exact_closed_solid_replay_available: bool,
    /// Whether this handoff can drive exact solid filling.
    pub exact_solid_source_ready: bool,
}

/// Classification of one cell against a retained triangle surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoxelTriangleMeshClassification {
    /// Cell AABB is disjoint from all retained triangles.
    Outside,
    /// Cell AABB intersects one or more retained triangles.
    Boundary,
    /// At least one predicate needed to prove disjointness was undecided.
    Unknown,
}

/// Classification of one cell against a retained closed triangle solid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoxelTriangleSolidClassification {
    /// Cell AABB is outside the solid and disjoint from its boundary.
    Outside,
    /// Cell center is inside the solid and the cell AABB is disjoint from the
    /// retained triangle boundary.
    Inside,
    /// Cell AABB intersects one or more retained boundary triangles.
    Boundary,
    /// Exact inside/outside or boundary evidence was ambiguous.
    Unknown,
}

/// Check for empty or degenerate input before deciding contact with the closed cell.
/// A certified contact can decide the result even if another row is unresolved.
/// If no row proves contact, preserve the first scalar-order error. A row
/// with unresolved preflight alone yields an unknown cell classification.
pub fn classify_cell_against_triangle_surface_mesh(
    address: VoxelAddress,
    frame: &GridFrame,
    mesh: &ExactTriangleSurfaceMesh,
) -> HypervoxelResult<VoxelTriangleMeshClassification> {
    validate_surface_geometry(&mesh.report())?;
    classify_surface_cell(address, frame, mesh)
}

/// Search an admitted set of rows for a closed cell contact. Qualified rows
/// leave the answer unknown unless another row proves a boundary contact.
fn classify_surface_cell(
    address: VoxelAddress,
    frame: &GridFrame,
    mesh: &ExactTriangleSurfaceMesh,
) -> HypervoxelResult<VoxelTriangleMeshClassification> {
    let bounds = address.bounds(frame)?;
    let mut saw_unknown = false;
    let mut first_order_error = None;
    for triangle in &mesh.triangles {
        match triangle_intersects_cell(triangle, &bounds) {
            Ok(TriangleCellIntersection::Intersects) => {
                return Ok(VoxelTriangleMeshClassification::Boundary);
            }
            Ok(TriangleCellIntersection::Disjoint) => {}
            Ok(TriangleCellIntersection::Unknown) => saw_unknown = true,
            Err(
                error @ (HypervoxelError::UnknownOrdering { .. }
                | HypervoxelError::UnknownScalarOrdering { .. }),
            ) => {
                first_order_error.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    if let Some(error) = first_order_error {
        return Err(error);
    }
    Ok(if saw_unknown {
        VoxelTriangleMeshClassification::Unknown
    } else {
        VoxelTriangleMeshClassification::Outside
    })
}

/// Classifies one cell against an exact retained closed triangle solid.
///
/// Boundary cells are detected first by the exact surface-cover classifier.
/// Non-boundary cells are classified by exact ray-parity queries from the exact
/// cell center. Proper ray/triangle intersections are counted by unique exact
/// ray parameter; boundary touches and coplanar ray events cause that ray to be
/// skipped, and the classifier returns [`VoxelTriangleSolidClassification::Unknown`]
/// only when every configured exact rational ray is ambiguous. This is an exact
/// parity point-in-polyhedron test using the Möller–Trumbore ray/triangle
/// decomposition; ambiguous events remain explicit instead of being repaired
/// with floating epsilons.
pub fn classify_cell_against_triangle_solid_mesh(
    address: VoxelAddress,
    frame: &GridFrame,
    mesh: &ExactTriangleSolidMesh,
) -> HypervoxelResult<VoxelTriangleSolidClassification> {
    mesh.require_closed_replay()?;
    validate_surface_geometry(&mesh.surface.report())?;
    classify_solid_cell(address, frame, mesh)
}

/// Check surface contact first, then classify the exact center by ray parity.
fn classify_solid_cell(
    address: VoxelAddress,
    frame: &GridFrame,
    mesh: &ExactTriangleSolidMesh,
) -> HypervoxelResult<VoxelTriangleSolidClassification> {
    match classify_surface_cell(address, frame, &mesh.surface)? {
        VoxelTriangleMeshClassification::Boundary => {
            return Ok(VoxelTriangleSolidClassification::Boundary);
        }
        VoxelTriangleMeshClassification::Unknown => {
            return Ok(VoxelTriangleSolidClassification::Unknown);
        }
        VoxelTriangleMeshClassification::Outside => {}
    }

    let bounds = address.bounds(frame)?;
    match classify_point_against_triangle_solid_by_ray(&bounds.center(), mesh)? {
        RayParityPointClassification::Outside => Ok(VoxelTriangleSolidClassification::Outside),
        RayParityPointClassification::Inside => Ok(VoxelTriangleSolidClassification::Inside),
        RayParityPointClassification::Unknown => Ok(VoxelTriangleSolidClassification::Unknown),
    }
}

/// Voxelizes a retained triangle surface as exact boundary cells.
pub fn voxelize_exact_triangle_surface_mesh(
    frame: GridFrame,
    mesh: &ExactTriangleSurfaceMesh,
    material: MaterialRegionId,
    policy: VoxelizationPolicy,
) -> HypervoxelResult<(SparseVoxelGrid, VoxelizationReport)> {
    validate_surface_source(mesh)?;
    let mut grid = SparseVoxelGrid::new(frame.clone());
    let mut boundary_cells = 0_usize;
    let mut unknown_cells = 0_usize;
    let mut outside_cells = 0_usize;
    let mut predicate_boundary_cells = 0_usize;
    let mut predicate_unknown_cells = 0_usize;
    let total_cells = frame.traversal_cell_count()?;
    let cells_per_axis = frame.cells_per_axis();

    for z in 0..cells_per_axis {
        for y in 0..cells_per_axis {
            for x in 0..cells_per_axis {
                let address = VoxelAddress::new(frame.depth(), [x, y, z])?;
                let classifier = match classify_surface_cell(address, &frame, mesh) {
                    Ok(classifier) => classifier,
                    Err(HypervoxelError::UnknownOrdering { .. })
                    | Err(HypervoxelError::UnknownScalarOrdering { .. }) => {
                        VoxelTriangleMeshClassification::Unknown
                    }
                    Err(err) => return Err(err),
                };
                match classifier {
                    VoxelTriangleMeshClassification::Outside => outside_cells += 1,
                    VoxelTriangleMeshClassification::Boundary => predicate_boundary_cells += 1,
                    VoxelTriangleMeshClassification::Unknown => predicate_unknown_cells += 1,
                }

                let cell = match (policy.quantization, policy.boundary, classifier) {
                    (_, _, VoxelTriangleMeshClassification::Outside) => VoxelCell::empty(),
                    (_, _, VoxelTriangleMeshClassification::Unknown) => {
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        QuantizationPolicy::ConservativeInterior,
                        _,
                        VoxelTriangleMeshClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        match policy.boundary {
                            BoundaryPolicy::BoundaryAsUnknown => {
                                unknown_cells += 1;
                                VoxelCell::unknown()
                            }
                            _ => VoxelCell::empty(),
                        }
                    }
                    (
                        _,
                        BoundaryPolicy::BoundaryAsUnknown,
                        VoxelTriangleMeshClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        _,
                        BoundaryPolicy::LossySideChoice,
                        VoxelTriangleMeshClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        VoxelCell {
                            occupancy: OccupancyState::LossyAdapterValue,
                            payload: VoxelPayload::LossyAdapterValue(material.0),
                        }
                    }
                    (
                        _,
                        BoundaryPolicy::KeepBoundary,
                        VoxelTriangleMeshClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        VoxelCell::boundary(VoxelPayload::MaterialRegion(material))
                    }
                };

                if cell.occupancy != OccupancyState::Empty {
                    grid.set(address, cell)?;
                }
            }
        }
    }

    let aggregate = VoxelAggregateFacts::from_explicit_cells_in_frame(
        total_cells,
        grid.iter().map(|(_, cell)| cell),
    )?;
    let report = VoxelizationReport {
        frame,
        policy,
        aggregate,
        unknown_cells,
        boundary_cells,
        predicate_certificates: VoxelPredicateCertificateReport::from_counts(
            0,
            outside_cells,
            predicate_boundary_cells,
            predicate_unknown_cells,
        ),
        #[cfg(feature = "hypermesh-adapter")]
        hypermesh_construction: mesh.hypermesh_construction(),
        legacy_adapter: None,
    };
    Ok((grid, report))
}

/// Voxelizes a retained closed triangle solid into exact filled and boundary
/// cells.
pub fn voxelize_exact_triangle_solid_mesh(
    frame: GridFrame,
    mesh: &ExactTriangleSolidMesh,
    material: MaterialRegionId,
    policy: VoxelizationPolicy,
) -> HypervoxelResult<(SparseVoxelGrid, VoxelizationReport)> {
    validate_surface_source(mesh.surface())?;
    mesh.require_closed_replay()?;

    let mut grid = SparseVoxelGrid::new(frame.clone());
    let mut inside_cells = 0_usize;
    let mut outside_cells = 0_usize;
    let mut boundary_cells = 0_usize;
    let mut unknown_cells = 0_usize;
    let mut predicate_boundary_cells = 0_usize;
    let mut predicate_unknown_cells = 0_usize;
    let total_cells = frame.traversal_cell_count()?;
    let cells_per_axis = frame.cells_per_axis();

    for z in 0..cells_per_axis {
        for y in 0..cells_per_axis {
            for x in 0..cells_per_axis {
                let address = VoxelAddress::new(frame.depth(), [x, y, z])?;
                let classifier = match classify_solid_cell(address, &frame, mesh) {
                    Ok(classifier) => classifier,
                    Err(HypervoxelError::UnknownOrdering { .. })
                    | Err(HypervoxelError::UnknownScalarOrdering { .. }) => {
                        VoxelTriangleSolidClassification::Unknown
                    }
                    Err(err) => return Err(err),
                };
                match classifier {
                    VoxelTriangleSolidClassification::Inside => inside_cells += 1,
                    VoxelTriangleSolidClassification::Outside => outside_cells += 1,
                    VoxelTriangleSolidClassification::Boundary => predicate_boundary_cells += 1,
                    VoxelTriangleSolidClassification::Unknown => predicate_unknown_cells += 1,
                }

                let cell = match (policy.quantization, policy.boundary, classifier) {
                    (_, _, VoxelTriangleSolidClassification::Outside) => VoxelCell::empty(),
                    (_, _, VoxelTriangleSolidClassification::Unknown) => {
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (_, _, VoxelTriangleSolidClassification::Inside) => {
                        VoxelCell::material(material)
                    }
                    (
                        QuantizationPolicy::ConservativeInterior,
                        _,
                        VoxelTriangleSolidClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        match policy.boundary {
                            BoundaryPolicy::BoundaryAsUnknown => {
                                unknown_cells += 1;
                                VoxelCell::unknown()
                            }
                            _ => VoxelCell::empty(),
                        }
                    }
                    (
                        _,
                        BoundaryPolicy::BoundaryAsUnknown,
                        VoxelTriangleSolidClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        _,
                        BoundaryPolicy::LossySideChoice,
                        VoxelTriangleSolidClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        VoxelCell {
                            occupancy: OccupancyState::LossyAdapterValue,
                            payload: VoxelPayload::LossyAdapterValue(material.0),
                        }
                    }
                    (
                        _,
                        BoundaryPolicy::KeepBoundary,
                        VoxelTriangleSolidClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        VoxelCell::boundary(VoxelPayload::MaterialRegion(material))
                    }
                };

                if cell.occupancy != OccupancyState::Empty {
                    grid.set(address, cell)?;
                }
            }
        }
    }

    let aggregate = VoxelAggregateFacts::from_explicit_cells_in_frame(
        total_cells,
        grid.iter().map(|(_, cell)| cell),
    )?;
    let report = VoxelizationReport {
        frame,
        policy,
        aggregate,
        unknown_cells,
        boundary_cells,
        predicate_certificates: VoxelPredicateCertificateReport::from_counts(
            inside_cells,
            outside_cells,
            predicate_boundary_cells,
            predicate_unknown_cells,
        ),
        #[cfg(feature = "hypermesh-adapter")]
        hypermesh_construction: mesh.surface.hypermesh_construction(),
        legacy_adapter: None,
    };
    Ok((grid, report))
}

/// Reject absence and certified degeneracy before any row can decide a cell.
fn validate_surface_geometry(
    source_report: &ExactTriangleSurfaceMeshReport,
) -> HypervoxelResult<()> {
    if source_report.empty_triangle_set {
        return Err(HypervoxelError::InvalidSourceGeometry {
            reason: "triangle surface mesh has no triangles",
        });
    }
    if source_report.degenerate_triangle_count > 0 {
        return Err(HypervoxelError::InvalidSourceGeometry {
            reason: "triangle surface mesh contains degenerate triangles",
        });
    }
    Ok(())
}

/// Whole-frame voxelization requires a nonempty source and certified rows.
/// A proved degeneracy takes precedence over an earlier undecided row.
fn validate_surface_source(source: &ExactTriangleSurfaceMesh) -> HypervoxelResult<()> {
    if source.triangles.is_empty() {
        return Err(HypervoxelError::InvalidSourceGeometry {
            reason: "triangle surface mesh has no triangles",
        });
    }
    let mut first_undecided = None;
    for (index, triangle) in source.triangles.iter().enumerate() {
        match triangle.checked_points(index) {
            Ok(_) => {}
            Err(error @ HypervoxelError::TrianglePreflightUndecided { .. }) => {
                first_undecided.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    first_undecided.map_or(Ok(()), Err)
}

/// Result of testing a retained triangle against a closed metric cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TriangleCellIntersection {
    /// An axis separates the closed sets.
    Disjoint,
    /// Closed projections overlap on every axis or a source vertex belongs to the cell.
    Intersects,
    /// A required triangle preflight predicate was undecided.
    Unknown,
}

/// Parity of distinct proper ray parameters for a non-boundary query.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RayParityPointClassification {
    /// Even number of distinct proper hits.
    Outside,
    /// Odd number of distinct proper hits.
    Inside,
    /// This ray has an ambiguous intersection event.
    Unknown,
}

/// Try the seven fixed directions in order until one gives a parity result.
fn classify_point_against_triangle_solid_by_ray(
    point: &[Real; 3],
    mesh: &ExactTriangleSolidMesh,
) -> HypervoxelResult<RayParityPointClassification> {
    // The direction family is an exact finite retry set, not a symbolic
    // perturbation. Each ray is either a proof-producing parity query or an
    // explicit ambiguous event, avoiding a brittle single-ray dependency for
    // common grid-aligned solids.
    for direction in ray_parity_directions() {
        match classify_point_against_triangle_solid_by_single_ray(point, mesh, &direction)? {
            RayParityPointClassification::Unknown => {}
            decided => return Ok(decided),
        }
    }

    Ok(RayParityPointClassification::Unknown)
}

/// Count distinct proper parameters; a coplanar or boundary-touching triangle declines the ray.
fn classify_point_against_triangle_solid_by_single_ray(
    point: &[Real; 3],
    mesh: &ExactTriangleSolidMesh,
    direction: &hyperlimit::Point3,
) -> HypervoxelResult<RayParityPointClassification> {
    let origin = point3(point);
    let mut parameters: Vec<Real> = Vec::new();

    for triangle in &mesh.surface.triangles {
        let points = triangle.points();
        let report = classify_ray_triangle3_intersection_report(
            &origin,
            direction,
            &points[0],
            &points[1],
            &points[2],
            hyperlimit::PredicatePolicy::STRICT,
        )
        .value()
        .ok_or(HypervoxelError::UnknownScalarOrdering {
            field: "triangle-solid-ray",
        })?;
        match report.relation {
            RayTriangleIntersection::Disjoint => {}
            RayTriangleIntersection::Proper => {
                let Some(parameter) = report.parameter else {
                    return Ok(RayParityPointClassification::Unknown);
                };
                insert_unique_parameter(&mut parameters, parameter)?;
            }
            RayTriangleIntersection::BoundaryTouch | RayTriangleIntersection::Coplanar => {
                return Ok(RayParityPointClassification::Unknown);
            }
        }
    }

    if parameters.len().is_multiple_of(2) {
        Ok(RayParityPointClassification::Outside)
    } else {
        Ok(RayParityPointClassification::Inside)
    }
}

/// The seven integral forward directions shared by direct and scheduled ray queries.
pub(crate) fn ray_parity_directions() -> [hyperlimit::Point3; 7] {
    [
        rational_direction([1, 2, 3], 1),
        rational_direction([1, 3, 5], 1),
        rational_direction([2, 5, 7], 1),
        rational_direction([3, 7, 11], 1),
        rational_direction([5, 11, 17], 1),
        rational_direction([7, 13, 19], 1),
        rational_direction([11, 17, 23], 1),
    ]
}

/// Build an exact direction from three numerators and a positive literal denominator.
fn rational_direction(numerators: [i64; 3], denominator: u64) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(
        Rational::fraction(numerators[0], denominator)
            .expect("positive literal denominator")
            .into(),
        Rational::fraction(numerators[1], denominator)
            .expect("positive literal denominator")
            .into(),
        Rational::fraction(numerators[2], denominator)
            .expect("positive literal denominator")
            .into(),
    )
}

/// Append only after proving inequality with every retained parameter under strict policy.
pub(crate) fn insert_unique_parameter(
    parameters: &mut Vec<Real>,
    parameter: Real,
) -> HypervoxelResult<()> {
    for existing in parameters.iter() {
        match hyperlimit::compare_reals(existing, &parameter, hyperlimit::PredicatePolicy::STRICT)
            .value()
        {
            Some(core::cmp::Ordering::Equal) => return Ok(()),
            Some(_) => {}
            None => {
                return Err(HypervoxelError::UnknownScalarOrdering {
                    field: "triangle-solid-ray-parameter",
                });
            }
        }
    }
    parameters.push(parameter);
    Ok(())
}

/// Preflight the triangle, cull disjoint coordinate bounds, then test the remaining separation axes.
pub(crate) fn triangle_intersects_cell(
    triangle: &ExactTriangle3,
    bounds: &CellBounds,
) -> HypervoxelResult<TriangleCellIntersection> {
    let triangle_report = triangle.report();
    if triangle_report.degenerate {
        return Err(HypervoxelError::InvalidSourceGeometry {
            reason: "triangle surface mesh contains degenerate triangles",
        });
    }
    if triangle_report.unknown_predicate {
        return Ok(TriangleCellIntersection::Unknown);
    }

    let relation = triangle_bounds(triangle).and_then(|triangle_bounds| {
        decide_aabb(classify_aabb3_intersection(
            &point3(&triangle_bounds.min),
            &point3(&triangle_bounds.max),
            &point3(&bounds.min),
            &point3(&bounds.max),
            hyperlimit::PredicatePolicy::STRICT,
        ))
    });
    triangle_cell_contact(triangle, bounds, relation)
}

/// Classify a preflighted triangle using its closed box relation and the remaining
/// separating axes. If an order declines, any source vertex certified inside or
/// on the cell independently proves contact. Otherwise retain the original error.
pub(crate) fn triangle_cell_contact(
    triangle: &ExactTriangle3,
    bounds: &CellBounds,
    relation: HypervoxelResult<Aabb3Intersection>,
) -> HypervoxelResult<TriangleCellIntersection> {
    let result = match relation {
        Ok(Aabb3Intersection::Disjoint) => Ok(TriangleCellIntersection::Disjoint),
        Ok(_) => triangle_intersects_cell_after_aabb(triangle, bounds),
        Err(error) => Err(error),
    };
    match result {
        Err(
            error @ (HypervoxelError::UnknownOrdering { .. }
            | HypervoxelError::UnknownScalarOrdering { .. }),
        ) => {
            let min = point3(&bounds.min);
            let max = point3(&bounds.max);
            if triangle.vertices.iter().any(|vertex| {
                hyperlimit::classify_point_aabb3(
                    &min,
                    &max,
                    &point3(vertex),
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .value()
                .is_some_and(hyperlimit::Aabb3PointLocation::is_inside_or_boundary)
            }) {
                Ok(TriangleCellIntersection::Intersects)
            } else {
                Err(error)
            }
        }
        other => other,
    }
}

/// Test the triangle normal and nine edge/axis crosses after coordinate-axis overlap is known.
fn triangle_intersects_cell_after_aabb(
    triangle: &ExactTriangle3,
    bounds: &CellBounds,
) -> HypervoxelResult<TriangleCellIntersection> {
    let center_sum: [Real; 3] = core::array::from_fn(|axis| &bounds.min[axis] + &bounds.max[axis]);
    let full_extents: [Real; 3] =
        core::array::from_fn(|axis| &bounds.max[axis] - &bounds.min[axis]);
    let centered: [[Real; 3]; 3] = core::array::from_fn(|vertex| {
        core::array::from_fn(|axis| {
            (&triangle.vertices[vertex][axis] * &Real::from(2_u8)) - &center_sum[axis]
        })
    });
    let edges: [[Real; 3]; 3] = core::array::from_fn(|edge| {
        let next = (edge + 1) % 3;
        core::array::from_fn(|axis| &centered[next][axis] - &centered[edge][axis])
    });
    let normal = cross3(&edges[0], &edges[1]);
    if separates_triangle_cell_axis(&centered, &full_extents, &normal)? {
        return Ok(TriangleCellIntersection::Disjoint);
    }
    for edge in &edges {
        let cross_axes = [
            [Real::zero(), edge[2].clone(), Real::zero() - &edge[1]],
            [Real::zero() - &edge[2], Real::zero(), edge[0].clone()],
            [edge[1].clone(), Real::zero() - &edge[0], Real::zero()],
        ];
        for axis in &cross_axes {
            if separates_triangle_cell_axis(&centered, &full_extents, axis)? {
                return Ok(TriangleCellIntersection::Disjoint);
            }
        }
    }
    Ok(TriangleCellIntersection::Intersects)
}

/// Compute the oriented exact cross product used for the triangle plane normal.
fn cross3(left: &[Real; 3], right: &[Real; 3]) -> [Real; 3] {
    [
        &left[1] * &right[2] - &left[2] * &right[1],
        &left[2] * &right[0] - &left[0] * &right[2],
        &left[0] * &right[1] - &left[1] * &right[0],
    ]
}

/// Use doubled centered coordinates and compare projection extrema against the box support radius. A zero axis cannot separate.
fn separates_triangle_cell_axis(
    triangle: &[[Real; 3]; 3],
    full_extents: &[Real; 3],
    axis: &[Real; 3],
) -> HypervoxelResult<bool> {
    let mut magnitudes: [Real; 3] = core::array::from_fn(|_| Real::zero());
    let mut nonzero = false;
    for component in 0..3 {
        match compare(&axis[component], &Real::zero(), component)? {
            core::cmp::Ordering::Less => {
                magnitudes[component] = Real::zero() - &axis[component];
                nonzero = true;
            }
            core::cmp::Ordering::Equal => {}
            core::cmp::Ordering::Greater => {
                magnitudes[component] = axis[component].clone();
                nonzero = true;
            }
        }
    }
    if !nonzero {
        return Ok(false);
    }
    let projections: [Real; 3] = core::array::from_fn(|vertex| {
        (0..3).fold(Real::zero(), |sum, component| {
            &sum + &triangle[vertex][component] * &axis[component]
        })
    });
    let mut min = projections[0].clone();
    let mut max = projections[0].clone();
    for projection in projections.iter().skip(1) {
        if compare(projection, &min, 0)? == core::cmp::Ordering::Less {
            min = projection.clone();
        }
        if compare(projection, &max, 0)? == core::cmp::Ordering::Greater {
            max = projection.clone();
        }
    }
    let radius = (0..3).fold(Real::zero(), |sum, component| {
        &sum + &full_extents[component] * &magnitudes[component]
    });
    Ok(compare(&min, &radius, 0)? == core::cmp::Ordering::Greater
        || compare(&max, &(Real::zero() - &radius), 0)? == core::cmp::Ordering::Less)
}

/// Select all six extrema by strict comparisons; return the axis of an unresolved comparison.
pub(crate) fn triangle_bounds(triangle: &ExactTriangle3) -> HypervoxelResult<crate::ExactAabb3> {
    let mut min = triangle.vertices[0].clone();
    let mut max = triangle.vertices[0].clone();
    for vertex in triangle.vertices.iter().skip(1) {
        for axis in 0..3 {
            if compare(&vertex[axis], &min[axis], axis)? == core::cmp::Ordering::Less {
                min[axis] = vertex[axis].clone();
            }
            if compare(&vertex[axis], &max[axis], axis)? == core::cmp::Ordering::Greater {
                max[axis] = vertex[axis].clone();
            }
        }
    }
    Ok(crate::ExactAabb3 { min, max })
}

/// Require a strict scalar ordering for the named coordinate axis.
fn compare(left: &Real, right: &Real, axis: usize) -> HypervoxelResult<core::cmp::Ordering> {
    hyperlimit::compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .ok_or(HypervoxelError::UnknownOrdering { axis })
}

/// Project the strict AABB relation or identify the undecided triangle bound.
fn decide_aabb(
    outcome: PredicateOutcome<Aabb3Intersection>,
) -> HypervoxelResult<Aabb3Intersection> {
    outcome
        .value()
        .ok_or(HypervoxelError::UnknownScalarOrdering {
            field: "triangle-aabb",
        })
}

/// Copy the three retained coordinates into a predicate point without numeric conversion.
pub(crate) fn point3(values: &[Real; 3]) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(values[0].clone(), values[1].clone(), values[2].clone())
}
