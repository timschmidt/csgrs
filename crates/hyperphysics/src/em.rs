//! Exact electromagnetic setup and constitutive report carriers.
//!
//! Full-wave electromagnetic solvers routinely combine exact CAD geometry,
//! stackup/material tables, meshing heuristics, and lossy floating-point field
//! updates. This module keeps the Hyper boundary exact: materials, field
//! regions, boundary conditions, and simple linear isotropic constitutive
//! reports use [`Real`] values and explicit status before any FDTD/FEM/BEM/MoM
//! adapter is trusted. Topological and material facts remain exact, while
//! approximate solver outputs remain proposals until certified or replayed.
//!
//! The implemented fixture is the local linear isotropic constitutive boundary:
//! `D = epsilon E` and `J = sigma E`. These are the standard macroscopic
//! Maxwell-material and Ohmic conduction relations. The report records the
//! material and field assumptions instead of folding them into an opaque
//! mesh-solver input.

use crate::parameter::{require_nonnegative, require_positive};
use hyperlattice::Vector3;
use hyperreal::Real;

use crate::{AxisAlignedBox3, PhysicsError, PhysicsResult};

/// Status of an electromagnetic setup or report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ElectromagneticReportStatus {
    /// Computed exactly from exact inputs.
    Exact,
    /// A bounded solver certified the value.
    Certified,
    /// Solver or comparison did not decide.
    BoundedUnknown,
    /// Value came from a lossy adapter.
    Lossy,
}

/// Electromagnetic solver or model regime.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ElectromagneticRegime {
    /// Electrostatic field setup.
    Electrostatic,
    /// Magnetostatic field setup.
    Magnetostatic,
    /// Quasi-static coupled electric/magnetic setup.
    QuasiStatic,
    /// Frequency-domain wave setup.
    FrequencyDomain,
    /// Finite-difference time-domain adapter boundary.
    Fdtd,
    /// Finite-element adapter boundary.
    Fem,
    /// Boundary-element adapter boundary.
    Bem,
    /// Method-of-moments adapter boundary.
    Mom,
    /// External black-box adapter boundary.
    External(
        /// Caller-supplied solver identifier.
        String,
    ),
}

/// Region role for EM field setup.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FieldRegionKind {
    /// Dielectric region.
    Dielectric,
    /// Conductive region.
    Conductor,
    /// Magnetic material region.
    Magnetic,
    /// Source region.
    Source,
    /// Boundary-only region.
    Boundary,
    /// Source-specific region class.
    Custom(
        /// Region classification retained from the source.
        String,
    ),
}

/// Boundary condition role for EM adapters.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BoundaryConditionKind {
    /// Perfect electric conductor boundary.
    PerfectElectricConductor,
    /// Perfect magnetic conductor boundary.
    PerfectMagneticConductor,
    /// Dirichlet electric-potential or field value.
    Dirichlet,
    /// Neumann flux/normal derivative value.
    Neumann,
    /// Impedance boundary condition.
    Impedance,
    /// Radiation/open boundary condition.
    Radiation,
    /// Periodic boundary condition.
    Periodic,
    /// Source-specific boundary class.
    Custom(
        /// Boundary classification retained from the source.
        String,
    ),
}

/// Exact scalar electromagnetic material data.
#[derive(Clone, Debug, PartialEq)]
pub struct ElectromagneticMaterial {
    /// Provenance label or material handle.
    pub source: String,
    /// Permittivity used by `D = epsilon E`.
    pub permittivity: Real,
    /// Permeability used by magnetic-field adapters.
    pub permeability: Real,
    /// Electrical conductivity used by `J = sigma E`.
    pub conductivity: Real,
    /// Status of this material data.
    pub status: ElectromagneticReportStatus,
}

/// Exact EM boundary-condition carrier.
#[derive(Clone, Debug, PartialEq)]
pub struct ElectromagneticBoundaryCondition3 {
    /// Boundary handle.
    pub handle: String,
    /// Boundary role.
    pub kind: BoundaryConditionKind,
    /// Optional scalar value, such as potential, flux, or impedance.
    pub value: Option<Real>,
    /// Boundary normal when known.
    pub normal: Option<Vector3>,
    /// Status of the boundary value.
    pub status: ElectromagneticReportStatus,
}

/// Exact EM field-region setup over retained bounds.
#[derive(Clone, Debug, PartialEq)]
pub struct ElectromagneticFieldRegion3 {
    /// Region handle.
    pub handle: String,
    /// Region role.
    pub kind: FieldRegionKind,
    /// Region material.
    pub material: ElectromagneticMaterial,
    /// Exact bounding box used for broad setup, meshing, or adapter export.
    pub bounds: AxisAlignedBox3,
    /// Declared model/solver regime.
    pub regime: ElectromagneticRegime,
    /// Boundary conditions attached to this region.
    pub boundary_conditions: Vec<ElectromagneticBoundaryCondition3>,
}

/// Linear isotropic electric constitutive report.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearIsotropicElectricReport3 {
    /// Material used by the report.
    pub material: ElectromagneticMaterial,
    /// Exact electric field input.
    pub electric_field: Vector3,
    /// Exact displacement field `D = epsilon E`.
    pub displacement_field: Vector3,
    /// Exact conduction-current density `J = sigma E`.
    pub conduction_current_density: Vector3,
    /// Assumption text.
    pub assumption: String,
    /// Qualification inherited from the material used by the two products.
    pub status: ElectromagneticReportStatus,
}

impl ElectromagneticMaterial {
    /// Creates exact isotropic EM material data after validating physical domains.
    pub fn new(
        source: impl Into<String>,
        permittivity: Real,
        permeability: Real,
        conductivity: Real,
    ) -> PhysicsResult<Self> {
        require_positive(
            "permittivity",
            &permittivity,
            PhysicsError::NonPositivePermittivity,
        )?;
        require_positive(
            "permeability",
            &permeability,
            PhysicsError::NonPositivePermeability,
        )?;
        require_nonnegative(
            "conductivity",
            &conductivity,
            PhysicsError::NegativeElectricalConductivity,
        )?;
        Ok(Self {
            source: source.into(),
            permittivity,
            permeability,
            conductivity,
            status: ElectromagneticReportStatus::Exact,
        })
    }

    /// Multiply the current electric field by the current permittivity and
    /// conductivity. The report inherits the material status even when the
    /// products simplify to rationals. This calculation does not revalidate
    /// edited material fields or solve a boundary-value problem.
    pub fn linear_isotropic_electric_response(
        &self,
        electric_field: Vector3,
    ) -> LinearIsotropicElectricReport3 {
        let displacement_field = electric_field.clone() * &self.permittivity;
        let conduction_current_density = electric_field.clone() * &self.conductivity;
        LinearIsotropicElectricReport3 {
            material: self.clone(),
            electric_field,
            displacement_field,
            conduction_current_density,
            assumption: "linear isotropic macroscopic EM material: D = epsilon E, J = sigma E"
                .into(),
            status: self.status,
        }
    }
}

impl ElectromagneticFieldRegion3 {
    /// Creates an EM field region with exact bounds and explicit solver regime.
    pub fn new(
        handle: impl Into<String>,
        kind: FieldRegionKind,
        material: ElectromagneticMaterial,
        bounds: AxisAlignedBox3,
        regime: ElectromagneticRegime,
    ) -> Self {
        Self {
            handle: handle.into(),
            kind,
            material,
            bounds,
            regime,
            boundary_conditions: Vec::new(),
        }
    }

    /// Adds a boundary condition to the region.
    pub fn with_boundary_condition(
        mut self,
        boundary_condition: ElectromagneticBoundaryCondition3,
    ) -> Self {
        self.boundary_conditions.push(boundary_condition);
        self
    }
}

impl ElectromagneticBoundaryCondition3 {
    /// Creates an exact or proposal EM boundary condition.
    pub fn new(
        handle: impl Into<String>,
        kind: BoundaryConditionKind,
        value: Option<Real>,
        normal: Option<Vector3>,
        status: ElectromagneticReportStatus,
    ) -> Self {
        Self {
            handle: handle.into(),
            kind,
            value,
            normal,
            status,
        }
    }
}
