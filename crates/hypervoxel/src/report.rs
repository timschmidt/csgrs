//! Report-bearing voxelization types.
//!
//! Voxelization reports keep exact predicate accounting next to the resulting
//! grid. Combinatorial classifications are part of the object-level state, not
//! debug text that can be dropped after cells are written.

use crate::{GridFrame, LegacyAdapterStatus, VoxelAggregateFacts};

/// Quantization policy for mapping exact geometry into cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum QuantizationPolicy {
    /// Include every cell touched by the source.
    ConservativeCover,
    /// Include only cells certified fully inside the source.
    ConservativeInterior,
    /// Preserve boundary cells explicitly.
    BoundaryPreserving,
    /// Sample an unsigned address-space distance preview.
    UnsignedDistanceSampling,
    /// Sample a signed address-space distance preview.
    SignedDistanceSampling,
    /// Rasterize exact material-region membership into payload IDs.
    MaterialRegionRasterization,
    /// Rasterize process exposure or dose state into payload IDs.
    ProcessExposureGrid,
    /// Adapter-only preview policy.
    LossyPreview,
}

/// Boundary-cell representation policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BoundaryPolicy {
    /// Keep boundary cells as boundary.
    KeepBoundary,
    /// Mark boundary cells unknown.
    BoundaryAsUnknown,
    /// Adapter chose a side; not exact.
    LossySideChoice,
}

/// Complete policy for a voxelization pass.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VoxelizationPolicy {
    /// Quantization behavior.
    pub quantization: QuantizationPolicy,
    /// Boundary behavior.
    pub boundary: BoundaryPolicy,
}

impl VoxelizationPolicy {
    /// Conservative cover with explicit boundary cells.
    pub fn conservative_cover() -> Self {
        Self {
            quantization: QuantizationPolicy::ConservativeCover,
            boundary: BoundaryPolicy::KeepBoundary,
        }
    }

    /// Returns whether this policy can certify cells without adapter evidence.
    ///
    /// Distance and process policies are still exact report roles when their
    /// inputs are exact, but they are not the same claim as topological
    /// occupancy. A report names the predicate or construction it certifies
    /// rather than inviting topology inference from a grid value.
    pub fn is_exact_semantic_role(&self) -> bool {
        !matches!(self.quantization, QuantizationPolicy::LossyPreview)
    }

    /// Returns whether this policy claims topological occupancy.
    pub fn is_occupancy_policy(&self) -> bool {
        matches!(
            self.quantization,
            QuantizationPolicy::ConservativeCover
                | QuantizationPolicy::ConservativeInterior
                | QuantizationPolicy::BoundaryPreserving
                | QuantizationPolicy::MaterialRegionRasterization
        )
    }
}

/// Exact predicate classification accounting for one voxelization pass.
///
/// The counts are classifier outcomes before an output policy chooses whether
/// boundary cells are stored, omitted, marked unknown, or sent through a lossy
/// adapter. Keeping this separate prevents a conservative-interior policy from
/// erasing evidence that boundary predicates were evaluated.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct VoxelPredicateCertificateReport {
    /// Cells certified fully inside the source.
    pub inside_cells: usize,
    /// Cells certified fully outside the source.
    pub outside_cells: usize,
    /// Cells certified as boundary or partial-overlap cells.
    pub boundary_cells: usize,
    /// Cells whose predicate ordering could not be certified.
    pub unknown_cells: usize,
}

impl VoxelPredicateCertificateReport {
    /// Builds a predicate report from explicit classifier counts.
    pub fn from_counts(
        inside_cells: usize,
        outside_cells: usize,
        boundary_cells: usize,
        unknown_cells: usize,
    ) -> Self {
        Self {
            inside_cells,
            outside_cells,
            boundary_cells,
            unknown_cells,
        }
    }

    /// Returns the number of cells with certified predicate outcomes.
    pub fn certified_cells(&self) -> u128 {
        self.inside_cells as u128 + self.outside_cells as u128 + self.boundary_cells as u128
    }

    /// Returns the full number of classified cells, including unknowns.
    pub fn classified_cells(&self) -> u128 {
        self.certified_cells() + self.unknown_cells as u128
    }

    /// Returns whether this report contains any classified predicate outcome.
    ///
    /// A zero-count certificate packet is a useful absence report, but it is
    /// not predicate evidence. Callers use this gate to reject vacuous
    /// predicate summaries.
    pub fn has_classified_cells(&self) -> bool {
        self.classified_cells() > 0
    }

    /// Returns whether every predicate outcome was certified.
    ///
    /// An exact voxel report may preserve boundary outcomes, but it must not
    /// hide an uncertified predicate as an exact cell decision. It also rejects
    /// empty predicate packets so a zero-count report cannot become a vacuous
    /// certificate.
    pub fn is_fully_certified(&self) -> bool {
        self.has_classified_cells() && self.unknown_cells == 0
    }
}

/// Report from a voxelization or import pass.
#[derive(Clone, Debug, PartialEq)]
pub struct VoxelizationReport {
    /// Grid frame used by the result.
    pub frame: GridFrame,
    /// Voxelization policy.
    pub policy: VoxelizationPolicy,
    /// Exact/certified aggregate facts for the result.
    pub aggregate: VoxelAggregateFacts,
    /// Explicit unknown cell count.
    pub unknown_cells: usize,
    /// Explicit boundary cell count.
    pub boundary_cells: usize,
    /// Predicate certificate accounting before output policy lowering.
    pub predicate_certificates: VoxelPredicateCertificateReport,
    /// Construction history of adapted Hypermesh triangles and their intake validation.
    /// Local voxel predicate counts concern the retained coordinates and cell policy.
    #[cfg(feature = "hypermesh-adapter")]
    pub hypermesh_construction: Option<hypermesh::ConstructionEvidence>,
    /// Optional lossy adapter status.
    pub legacy_adapter: Option<LegacyAdapterStatus>,
}

impl VoxelizationReport {
    /// Returns whether the voxelized topology is certified by exact predicates.
    /// Check the finite frame population against classifier and aggregate counts.
    /// This local claim concerns the chosen voxel policy and retained source;
    /// any source construction qualifications remain separate.
    pub fn exact_topology_ready(&self) -> bool {
        let population = self.frame.cells_per_axis().pow(3);
        self.policy.is_occupancy_policy()
            && self.policy.is_exact_semantic_role()
            && self.unknown_cells == 0
            && self.predicate_certificates.is_fully_certified()
            && self.predicate_certificates.classified_cells() == u128::from(population)
            && self.aggregate.child_count == population
            && self.aggregate.occupancy_interval.total_cells == population
            && self.boundary_cells == self.predicate_certificates.boundary_cells
            && matches!(
                self.aggregate.certainty,
                crate::AggregateCertainty::Exact | crate::AggregateCertainty::Certified
            )
            && matches!(
                self.aggregate.occupancy_interval.certainty,
                crate::AggregateCertainty::Exact | crate::AggregateCertainty::Certified
            )
            && !self.aggregate.has_unknown
            && !self.aggregate.has_lossy
            && self.legacy_adapter.is_none()
    }
}
