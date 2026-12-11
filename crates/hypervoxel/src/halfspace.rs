//! Strict classification and voxelization of a closed linear half-space.
//!
//! For each cell, the plane/AABB predicate finds the extrema of the linear
//! form over closed bounds. Occupancy lowering may discard or qualify boundary
//! cells. The predicate counts retain the classification before lowering.

use hyperlimit::{PredicateOutcome, Sign};
use hyperreal::{Real, ZeroKnowledge};

use crate::{
    BoundaryPolicy, GridFrame, HypervoxelError, HypervoxelResult, MaterialRegionId, OccupancyState,
    QuantizationPolicy, SparseVoxelGrid, VoxelAddress, VoxelAggregateFacts, VoxelCell,
    VoxelPayload, VoxelPredicateCertificateReport, VoxelizationPolicy, VoxelizationReport,
};

/// Exact half-space `normal . point <= offset`.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactHalfSpace {
    /// Exact normal coefficients.
    pub normal: [Real; 3],
    /// Exact offset.
    pub offset: Real,
}

/// Preflight report for an [`ExactHalfSpace`].
///
/// A linear half-space needs at least one nonzero normal component. This report
/// distinguishes a certified zero normal from an undecided one rather than
/// inventing an epsilon threshold.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExactHalfSpaceReport {
    /// Normal axes structurally known to be nonzero.
    pub known_nonzero_normal_axes: Vec<usize>,
    /// Normal axes structurally known to be exactly zero.
    pub known_zero_normal_axes: Vec<usize>,
    /// Normal axes whose zero status is not structurally known.
    pub unknown_normal_axes: Vec<usize>,
    /// Whether the normal is structurally certified as the zero vector.
    pub zero_normal_rejected: bool,
    /// Whether this half-space is ready as exact source predicate geometry.
    ///
    /// Readiness requires a certified nonzero normal and no structurally
    /// unknown normal component. This is a structural inventory. Classification
    /// can admit a plane as soon as one component is proved nonzero and then
    /// evaluates the linear form with all its original coefficients.
    pub exact_halfspace_ready: bool,
}

impl ExactHalfSpace {
    /// Retain the coefficients and offset. Classification checks whether the normal defines a plane.
    pub fn new(normal: [Real; 3], offset: Real) -> Self {
        Self { normal, offset }
    }

    /// Reports structural normal validity without lowering to floats.
    pub fn report(&self) -> ExactHalfSpaceReport {
        let mut known_nonzero_normal_axes = Vec::new();
        let mut known_zero_normal_axes = Vec::new();
        let mut unknown_normal_axes = Vec::new();
        for (axis, component) in self.normal.iter().enumerate() {
            match component.structural_facts().zero {
                ZeroKnowledge::NonZero => {
                    known_nonzero_normal_axes.push(axis);
                }
                ZeroKnowledge::Zero => known_zero_normal_axes.push(axis),
                ZeroKnowledge::Unknown => unknown_normal_axes.push(axis),
            }
        }
        let zero_normal_rejected =
            known_nonzero_normal_axes.is_empty() && unknown_normal_axes.is_empty();
        let exact_halfspace_ready = !zero_normal_rejected
            && !known_nonzero_normal_axes.is_empty()
            && unknown_normal_axes.is_empty();
        ExactHalfSpaceReport {
            known_nonzero_normal_axes,
            known_zero_normal_axes,
            unknown_normal_axes,
            zero_normal_rejected,
            exact_halfspace_ready,
        }
    }
}

/// Classification of one cell against an exact half-space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoxelHalfSpaceClassification {
    /// Cell is entirely outside the half-space.
    Outside,
    /// Cell is entirely inside the half-space.
    Inside,
    /// Cell crosses the half-space boundary.
    Boundary,
    /// Exact ordering was not available.
    Unknown,
}

/// Classify one cell by the extrema of the linear form over its closed bounds.
/// A proved zero normal is invalid. An unresolved normal yields an unknown
/// cell; an undecided extremum comparison returns a scalar-ordering error.
pub fn classify_cell_against_halfspace(
    address: VoxelAddress,
    frame: &GridFrame,
    halfspace: &ExactHalfSpace,
) -> HypervoxelResult<VoxelHalfSpaceClassification> {
    let admitted = halfspace.admit_normal("half-space normal is zero")?;
    classify_halfspace_cell(address, frame, halfspace, admitted)
}

/// After source preflight, check the address and evaluate both extrema under strict policy.
pub(crate) fn classify_halfspace_cell(
    address: VoxelAddress,
    frame: &GridFrame,
    halfspace: &ExactHalfSpace,
    admitted: bool,
) -> HypervoxelResult<VoxelHalfSpaceClassification> {
    let bounds = address.bounds(frame)?;
    if !admitted {
        return Ok(VoxelHalfSpaceClassification::Unknown);
    }
    let report = decide(hyperlimit::classify_plane_aabb3_report(
        &halfspace.predicate_plane(),
        &point3(&bounds.min),
        &point3(&bounds.max),
        hyperlimit::PredicatePolicy::STRICT,
    ))?;
    Ok(match (report.lower_sign, report.upper_sign) {
        (_, Sign::Negative | Sign::Zero) => VoxelHalfSpaceClassification::Inside,
        (Sign::Positive, _) => VoxelHalfSpaceClassification::Outside,
        _ => VoxelHalfSpaceClassification::Boundary,
    })
}

/// Scan the finest level of a finite frame. Reject a proved zero normal before
/// traversal and record undecided cells explicitly. The policy controls how
/// boundary classifications become stored cells. Work scales with frame volume.
pub fn voxelize_exact_halfspace(
    frame: GridFrame,
    halfspace: &ExactHalfSpace,
    material: MaterialRegionId,
    policy: VoxelizationPolicy,
) -> HypervoxelResult<(SparseVoxelGrid, VoxelizationReport)> {
    let admitted = halfspace.admit_normal("half-space normal is zero")?;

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
                let classifier = match classify_halfspace_cell(address, &frame, halfspace, admitted)
                {
                    Ok(classifier) => classifier,
                    Err(HypervoxelError::UnknownOrdering { .. })
                    | Err(HypervoxelError::UnknownScalarOrdering { .. }) => {
                        VoxelHalfSpaceClassification::Unknown
                    }
                    Err(err) => return Err(err),
                };
                match classifier {
                    VoxelHalfSpaceClassification::Inside => inside_cells += 1,
                    VoxelHalfSpaceClassification::Outside => outside_cells += 1,
                    VoxelHalfSpaceClassification::Boundary => predicate_boundary_cells += 1,
                    VoxelHalfSpaceClassification::Unknown => predicate_unknown_cells += 1,
                }

                let cell = match (policy.quantization, policy.boundary, classifier) {
                    (_, _, VoxelHalfSpaceClassification::Outside) => VoxelCell::empty(),
                    (_, _, VoxelHalfSpaceClassification::Unknown) => {
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        QuantizationPolicy::ConservativeInterior,
                        _,
                        VoxelHalfSpaceClassification::Boundary,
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
                    (_, _, VoxelHalfSpaceClassification::Inside) => VoxelCell::material(material),
                    (
                        _,
                        BoundaryPolicy::BoundaryAsUnknown,
                        VoxelHalfSpaceClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        unknown_cells += 1;
                        VoxelCell::unknown()
                    }
                    (
                        _,
                        BoundaryPolicy::LossySideChoice,
                        VoxelHalfSpaceClassification::Boundary,
                    ) => {
                        boundary_cells += 1;
                        VoxelCell {
                            occupancy: OccupancyState::LossyAdapterValue,
                            payload: VoxelPayload::LossyAdapterValue(material.0),
                        }
                    }
                    (_, BoundaryPolicy::KeepBoundary, VoxelHalfSpaceClassification::Boundary) => {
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

impl ExactHalfSpace {
    /// Prove that the vector defines a plane. Refine only when structural zero
    /// knowledge leaves every candidate component unresolved or zero.
    /// A decided nonzero component suffices even if another sign is unknown.
    pub(crate) fn admit_normal(&self, zero_reason: &'static str) -> HypervoxelResult<bool> {
        let facts = self
            .normal
            .each_ref()
            .map(|value| value.structural_facts().zero);
        if facts.contains(&ZeroKnowledge::NonZero) {
            return Ok(true);
        }
        let mut undecided = false;
        for (component, fact) in self.normal.iter().zip(facts) {
            if fact == ZeroKnowledge::Unknown {
                match hyperlimit::classify_real_sign(component, hyperlimit::PredicatePolicy::STRICT)
                {
                    PredicateOutcome::Decided {
                        value: Sign::Zero, ..
                    } => {}
                    PredicateOutcome::Decided { .. } => return Ok(true),
                    PredicateOutcome::Unknown { .. } => undecided = true,
                }
            }
        }
        if undecided {
            Ok(false)
        } else {
            Err(HypervoxelError::InvalidSourceGeometry {
                reason: zero_reason,
            })
        }
    }

    /// Express the half-space boundary as normal dot position minus offset equals zero.
    fn predicate_plane(&self) -> hyperlimit::Plane3 {
        hyperlimit::Plane3::new(point3(&self.normal), -self.offset.clone())
    }
}

/// Project a strictly decided extremum or identify the failed half-space comparison.
fn decide<T>(outcome: PredicateOutcome<T>) -> HypervoxelResult<T> {
    outcome
        .value()
        .ok_or(HypervoxelError::UnknownScalarOrdering {
            field: "half-space",
        })
}

/// Copy the three exact coordinates in lattice-axis order into the predicate kernel.
fn point3(values: &[Real; 3]) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(values[0].clone(), values[1].clone(), values[2].clone())
}
