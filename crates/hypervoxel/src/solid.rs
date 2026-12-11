//! Closed convex intersections of linear half-spaces on a finite voxel grid.
//!
//! A cell lies inside when every plane includes it and outside when a plane
//! excludes it. The boundary classification is conservative. Overlap with
//! each half-space individually does not prove overlap with their intersection.

use crate::halfspace::classify_halfspace_cell;
use crate::{
    BoundaryPolicy, ExactHalfSpace, GridFrame, HypervoxelError, HypervoxelResult, MaterialRegionId,
    OccupancyState, QuantizationPolicy, SparseVoxelGrid, VoxelAddress, VoxelAggregateFacts,
    VoxelCell, VoxelHalfSpaceClassification, VoxelPayload, VoxelPredicateCertificateReport,
    VoxelizationPolicy, VoxelizationReport,
};

/// Convex solid represented as an intersection of exact half-spaces.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactConvexHalfSpaceSet {
    /// Half-spaces whose intersection defines the solid.
    pub halfspaces: Vec<ExactHalfSpace>,
}

/// Preflight report for an [`ExactConvexHalfSpaceSet`].
///
/// Empty predicate sets and certified-zero half-space normals are source
/// geometry errors, not exact solids. Half-spaces with undecided normal
/// nonzero status remain visible as uncertainty. Exact topology comes from
/// validated object structure, not degenerate defaults.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExactConvexHalfSpaceSetReport {
    /// Number of half-space predicates in the set.
    pub halfspace_count: usize,
    /// Whether the set has no predicates.
    pub empty_predicate_set: bool,
    /// Number of half-spaces whose normal is certified zero.
    pub zero_normal_halfspaces: usize,
    /// Number with neither a structurally nonzero component nor a proved zero vector.
    pub unknown_normal_halfspaces: usize,
    /// Whether the set is nonempty and every plane meets the structural readiness check.
    pub exact_solid_predicate_ready: bool,
}

impl ExactConvexHalfSpaceSet {
    /// Creates an exact convex half-space set.
    pub fn new(halfspaces: Vec<ExactHalfSpace>) -> Self {
        Self { halfspaces }
    }

    /// Returns `true` when the set contains at least one boundary predicate.
    pub fn has_predicates(&self) -> bool {
        !self.halfspaces.is_empty()
    }

    /// Check every normal before an outside cell can short-circuit the intersection.
    /// Return false if any plane remains undecided and all others are admissible or undecided.
    fn admit_normals(&self) -> HypervoxelResult<bool> {
        if self.halfspaces.is_empty() {
            return Err(HypervoxelError::InvalidSourceGeometry {
                reason: "convex half-space set has no predicates",
            });
        }
        let mut admitted = true;
        for halfspace in &self.halfspaces {
            admitted &= halfspace.admit_normal("convex half-space set contains a zero normal")?;
        }
        Ok(admitted)
    }

    /// Reports structural validity of the half-space intersection.
    pub fn report(&self) -> ExactConvexHalfSpaceSetReport {
        let halfspace_count = self.halfspaces.len();
        let empty_predicate_set = halfspace_count == 0;
        let mut zero_normal_halfspaces = 0_usize;
        let mut unknown_normal_halfspaces = 0_usize;
        let mut exact_solid_predicate_ready = !empty_predicate_set;
        for halfspace in &self.halfspaces {
            let report = halfspace.report();
            zero_normal_halfspaces += usize::from(report.zero_normal_rejected);
            unknown_normal_halfspaces += usize::from(
                report.known_nonzero_normal_axes.is_empty() && !report.zero_normal_rejected,
            );
            exact_solid_predicate_ready &= report.exact_halfspace_ready;
        }
        ExactConvexHalfSpaceSetReport {
            halfspace_count,
            empty_predicate_set,
            zero_normal_halfspaces,
            unknown_normal_halfspaces,
            exact_solid_predicate_ready,
        }
    }
}

/// Classification of one cell against an exact convex half-space set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoxelConvexClassification {
    /// Cell is entirely outside at least one half-space.
    Outside,
    /// Cell is entirely inside every half-space.
    Inside,
    /// Cell may cross one or more half-space boundaries.
    Boundary,
    /// One or more scalar predicate orderings were not certified.
    Unknown,
}

/// Classify one cell after checking every source plane. Empty sets and proved
/// zero normals return a source error. If a normal may be zero, occupancy is
/// unknown. Strict comparison failures propagate from individual planes.
pub fn classify_cell_against_convex_halfspace_set(
    address: VoxelAddress,
    frame: &GridFrame,
    solid: &ExactConvexHalfSpaceSet,
) -> HypervoxelResult<VoxelConvexClassification> {
    let admitted = solid.admit_normals()?;
    classify_convex_cell(address, frame, solid, admitted)
}

/// Classify against a preflighted set. Withhold occupancy when a plane may be degenerate.
fn classify_convex_cell(
    address: VoxelAddress,
    frame: &GridFrame,
    solid: &ExactConvexHalfSpaceSet,
    admitted: bool,
) -> HypervoxelResult<VoxelConvexClassification> {
    let mut touched_boundary = false;
    for halfspace in &solid.halfspaces {
        match classify_halfspace_cell(address, frame, halfspace, admitted)? {
            VoxelHalfSpaceClassification::Outside => return Ok(VoxelConvexClassification::Outside),
            VoxelHalfSpaceClassification::Inside => {}
            VoxelHalfSpaceClassification::Boundary => touched_boundary = true,
            VoxelHalfSpaceClassification::Unknown => return Ok(VoxelConvexClassification::Unknown),
        }
    }
    Ok(if touched_boundary {
        VoxelConvexClassification::Boundary
    } else {
        VoxelConvexClassification::Inside
    })
}

/// Check all normals once, then scan the finest level and apply the requested
/// boundary policy. Predicate counts precede occupancy lowering. The scan can
/// test every plane for every cell and stores explicit nonempty cells.
pub fn voxelize_exact_convex_halfspace_set(
    frame: GridFrame,
    solid: &ExactConvexHalfSpaceSet,
    material: MaterialRegionId,
    policy: VoxelizationPolicy,
) -> HypervoxelResult<(SparseVoxelGrid, VoxelizationReport)> {
    let admitted = solid.admit_normals()?;

    let mut grid = SparseVoxelGrid::new(frame.clone());
    let mut boundary_cells = 0;
    let mut unknown_cells = 0;
    let mut inside_cells = 0;
    let mut outside_cells = 0;
    let mut predicate_boundary_cells = 0;
    let mut predicate_unknown_cells = 0;
    let total_cells = frame.traversal_cell_count()?;
    let cells_per_axis = frame.cells_per_axis();

    for z in 0..cells_per_axis {
        for y in 0..cells_per_axis {
            for x in 0..cells_per_axis {
                let address = VoxelAddress::new(frame.depth(), [x, y, z])?;
                let classifier = match classify_convex_cell(address, &frame, solid, admitted) {
                    Ok(classifier) => classifier,
                    Err(HypervoxelError::UnknownOrdering { .. })
                    | Err(HypervoxelError::UnknownScalarOrdering { .. }) => {
                        VoxelConvexClassification::Unknown
                    }
                    Err(err) => return Err(err),
                };
                match classifier {
                    VoxelConvexClassification::Inside => inside_cells += 1,
                    VoxelConvexClassification::Outside => outside_cells += 1,
                    VoxelConvexClassification::Boundary => predicate_boundary_cells += 1,
                    VoxelConvexClassification::Unknown => predicate_unknown_cells += 1,
                }

                let cell = match (policy.quantization, policy.boundary, classifier) {
                    (_, _, VoxelConvexClassification::Outside) => VoxelCell::empty(),
                    (_, _, VoxelConvexClassification::Unknown) => {
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        QuantizationPolicy::ConservativeInterior,
                        _,
                        VoxelConvexClassification::Boundary,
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
                    (_, _, VoxelConvexClassification::Inside) => VoxelCell::material(material),
                    (_, BoundaryPolicy::BoundaryAsUnknown, VoxelConvexClassification::Boundary) => {
                        boundary_cells += 1;
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (_, BoundaryPolicy::LossySideChoice, VoxelConvexClassification::Boundary) => {
                        boundary_cells += 1;
                        VoxelCell {
                            occupancy: OccupancyState::LossyAdapterValue,
                            payload: VoxelPayload::LossyAdapterValue(material.0),
                        }
                    }
                    (_, BoundaryPolicy::KeepBoundary, VoxelConvexClassification::Boundary) => {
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
        hypermesh_construction: None,
        legacy_adapter: None,
    };
    Ok((grid, report))
}
