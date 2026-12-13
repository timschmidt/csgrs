//! Geometry handle and handoff reports.
//!
//! `hyperparts` indexes geometry provenance but does not own CAD, CSG, curve,
//! mesh, voxel, or footprint kernels. Geometry handoff reports name the owning
//! crate or artifact and whether the geometry is exact, certified, lossy,
//! display-only, or missing. These public fields record source claims. The
//! receiving owner resolves the handle and validates the actual geometry.

use crate::{PartId, PartQueryEvidence};

/// Geometry status for handoff.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GeometryStatus {
    /// Exact native geometry handle.
    Exact,
    /// Certified bounded/imported geometry.
    Certified,
    /// Lossy imported mesh.
    LossyMesh,
    /// Display-only artifact.
    DisplayOnly,
    /// Missing geometry.
    Missing,
}

/// Address of a geometry record in its owner's namespace. Resolving the address
/// and interpreting the optional unit label belong to the receiving owner.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GeometryHandle {
    /// Owning crate or external format.
    pub owner: String,
    /// Handle within the owner.
    pub handle: String,
    /// Units/provenance label.
    pub units: Option<String>,
}

/// Source family for geometry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ShapeSource {
    /// `csgrs` or CSG solid.
    Csg,
    /// Hyper-owned CAD solid or model.
    HyperCad,
    /// `hypercurve` 2D profile.
    HyperCurve,
    /// KiCad/LibrePCB/Altium footprint.
    Footprint,
    /// STEP/WRL/SCAD/STL artifact.
    ModelArtifact,
    /// Replimat/Gridbeam grid definition.
    Grid,
    /// Source-specific geometry.
    Custom(
        /// Name of the external source family.
        String,
    ),
}

/// Model artifact reference.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ModelArtifact {
    /// Artifact handle or path.
    pub handle: String,
    /// Artifact format.
    pub format: String,
}

/// Footprint handle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FootprintHandle {
    /// Library handle.
    pub library: String,
    /// Footprint name.
    pub name: String,
}

/// Package body handle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PackageBodyHandle {
    /// Body handle.
    pub handle: String,
}

/// Curve/profile handle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CurveProfileHandle {
    /// Profile handle.
    pub handle: String,
}

/// Source description of a modular grid. Spacing is retained as text.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GridSystem {
    /// Grid name.
    pub name: String,
    /// Source spelling of the spacing, including any units.
    pub spacing: String,
}

/// Feature tied to a grid.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GridFeature {
    /// Feature handle.
    pub handle: String,
    /// Grid system.
    pub grid: GridSystem,
}

/// Mounting pattern.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MountingPattern {
    /// Pattern handle.
    pub handle: String,
    /// Features in the pattern.
    pub features: Vec<GridFeature>,
}

/// Source classification, reference and evidence for a part's geometry. The
/// classification and the availability of an address are separate facts.
#[derive(Clone, Debug, PartialEq)]
pub struct GeometryHandoffReport {
    /// Part associated with this handoff.
    pub part: PartId,
    /// Shape source.
    pub source: ShapeSource,
    /// Address available to the consumer. EDA intake leaves this absent for missing geometry or an unknown owner.
    pub geometry: Option<GeometryHandle>,
    /// Geometry classification attributed to the source.
    pub status: GeometryStatus,
    /// Sources and facts supporting the handoff, including unresolved references when recorded.
    pub evidence: PartQueryEvidence,
}
