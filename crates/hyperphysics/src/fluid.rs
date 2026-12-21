//! Fluid/SPH setup and single-snapshot particle totals.
//!
//! Fluid solvers are usually approximate particle or grid engines, but their
//! material data, boundary handoff, particle masses, and momentum totals
//! can still be represented exactly. Approximate SPH, DFSPH, and IISPH solvers
//! may propose states, while exact setup and replay diagnostics remain explicit
//! Hyper-owned facts.
//!
//! The policy names identify standard SPH-family adapter boundaries. This
//! module does not advance those solvers; it records the exact material and
//! boundary state plus the mass and momentum diagnostics they must preserve or
//! report as approximate.

use hyperlattice::Vector3;
use hyperreal::Real;

use crate::parameter::require_nonnegative;
use crate::parameter::require_positive;
use crate::{AxisAlignedBox3, PhysicsError, PhysicsResult};

/// Fluid report or diagnostic status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FluidReportStatus {
    /// Computed exactly from exact setup facts.
    Exact,
    /// Bounded solver certified the value.
    Certified,
    /// Solver or comparison did not decide.
    BoundedUnknown,
    /// Value came from a lossy solver proposal.
    Lossy,
}

/// Fluid solver or adapter policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FluidPolicy {
    /// Classic SPH adapter boundary.
    Sph,
    /// Divergence-free SPH adapter boundary.
    Dfsph,
    /// Implicit incompressible SPH adapter boundary.
    Iisph,
    /// Finite-volume/finite-element continuum adapter.
    ContinuumAdapter,
    /// Immersed-boundary adapter.
    ImmersedBoundaryAdapter,
    /// External black-box adapter.
    External(
        /// Caller-supplied identifier for the external solver or adapter.
        String,
    ),
}

/// Boundary classification for fluid/solid handoff.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FluidBoundaryKind {
    /// No-slip rigid boundary.
    NoSlipWall,
    /// Free-slip rigid boundary.
    FreeSlipWall,
    /// Inlet boundary.
    Inlet,
    /// Outlet boundary.
    Outlet,
    /// Free surface marker.
    FreeSurface,
    /// Source-specific boundary class.
    Custom(
        /// Source label retained verbatim for an application-defined boundary.
        String,
    ),
}

/// Exact fluid material data.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidMaterial {
    /// Provenance label or material handle.
    pub source: String,
    /// Rest density.
    pub rest_density: Real,
    /// Dynamic viscosity.
    pub viscosity: Real,
    /// Status of this material data.
    pub status: FluidReportStatus,
}

/// Exact particle setup for SPH-style adapters.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidParticle3 {
    /// Particle handle.
    pub handle: String,
    /// Particle position.
    pub position: Vector3,
    /// Particle velocity.
    pub velocity: Vector3,
    /// Particle mass.
    pub mass: Real,
    /// Particle smoothing length.
    pub smoothing_length: Real,
}

/// Exact fluid boundary handoff.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidBoundary3 {
    /// Boundary handle.
    pub handle: String,
    /// Boundary kind.
    pub kind: FluidBoundaryKind,
    /// Exact broad bounds for the boundary region.
    pub bounds: AxisAlignedBox3,
    /// Boundary normal when known.
    pub normal: Option<Vector3>,
    /// Boundary velocity when known.
    pub velocity: Option<Vector3>,
    /// Boundary status.
    pub status: FluidReportStatus,
}

/// Exact fluid setup for a particle/boundary fixture.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidFixture3 {
    /// Fixture handle.
    pub handle: String,
    /// Material used by this fixture.
    pub material: FluidMaterial,
    /// Solver/adapter policy.
    pub policy: FluidPolicy,
    /// Particles exported to or replayed from an adapter.
    pub particles: Vec<FluidParticle3>,
    /// Exact boundaries exported to or replayed from an adapter.
    pub boundaries: Vec<FluidBoundary3>,
}

/// Mass and linear momentum for one ordered collection of particle records.
/// Arithmetic is relative to the supplied scalars. Conservation across
/// snapshots would also require the intervening fluxes and impulses.
#[derive(Clone, Debug, PartialEq)]
pub struct FluidParticleTotals3 {
    /// Total particle mass.
    pub total_mass: Real,
    /// Total linear momentum.
    pub total_momentum: Vector3,
    /// Number of particles included.
    pub particle_count: usize,
    /// Policy associated with the setup.
    pub policy: FluidPolicy,
    /// Arithmetic status of the sums. Source fidelity and solver behavior are separate.
    pub status: FluidReportStatus,
}

/// Historical name for the mass and momentum totals of one snapshot.
#[deprecated(
    since = "0.3.0",
    note = "use FluidParticleTotals3 for one particle snapshot"
)]
pub type FluidConservationReport3 = FluidParticleTotals3;

impl FluidMaterial {
    /// Require positive rest density, then nonnegative viscosity. An unresolved
    /// density sign carries its native decision stage and refinement request.
    /// An unresolved viscosity sign identifies `viscosity` in the parameter error.
    pub fn new(
        source: impl Into<String>,
        rest_density: Real,
        viscosity: Real,
    ) -> PhysicsResult<Self> {
        crate::material::require_positive_density(&rest_density)?;
        require_nonnegative("viscosity", &viscosity, PhysicsError::NegativeViscosity)?;
        Ok(Self {
            source: source.into(),
            rest_density,
            viscosity,
            status: FluidReportStatus::Exact,
        })
    }
}

impl FluidParticle3 {
    /// Require a positive mass and smoothing length in that order. Each
    /// parameter retains the strict decision receipt when its sign is unresolved.
    /// The position, velocity and handle are retained as supplied.
    pub fn new(
        handle: impl Into<String>,
        position: Vector3,
        velocity: Vector3,
        mass: Real,
        smoothing_length: Real,
    ) -> PhysicsResult<Self> {
        require_positive("mass", &mass, PhysicsError::NonPositiveParticleMass)?;
        require_positive(
            "smoothing_length",
            &smoothing_length,
            PhysicsError::NonPositiveSmoothingLength,
        )?;
        Ok(Self {
            handle: handle.into(),
            position,
            velocity,
            mass,
            smoothing_length,
        })
    }
}

impl FluidBoundary3 {
    /// Store the supplied boundary and mark the record exact. The caller owns
    /// normal orientation and normalization, boundary motion and source fidelity.
    pub fn new(
        handle: impl Into<String>,
        kind: FluidBoundaryKind,
        bounds: AxisAlignedBox3,
        normal: Option<Vector3>,
        velocity: Option<Vector3>,
    ) -> Self {
        Self {
            handle: handle.into(),
            kind,
            bounds,
            normal,
            velocity,
            status: FluidReportStatus::Exact,
        }
    }
}

impl FluidFixture3 {
    /// Creates an exact fluid fixture for a named solver/adapter policy.
    pub fn new(handle: impl Into<String>, material: FluidMaterial, policy: FluidPolicy) -> Self {
        Self {
            handle: handle.into(),
            material,
            policy,
            particles: Vec::new(),
            boundaries: Vec::new(),
        }
    }

    /// Adds one exact particle setup record.
    pub fn with_particle(mut self, particle: FluidParticle3) -> Self {
        self.particles.push(particle);
        self
    }

    /// Adds one exact boundary setup record.
    pub fn with_boundary(mut self, boundary: FluidBoundary3) -> Self {
        self.boundaries.push(boundary);
        self
    }

    /// Return the same snapshot totals as [`Self::particle_totals`].
    #[deprecated(
        since = "0.3.0",
        note = "use particle_totals(). This sums one snapshot"
    )]
    pub fn conservation_report(&self) -> FluidParticleTotals3 {
        self.particle_totals()
    }

    /// Sum the current particle masses and mass-weighted velocities in stored
    /// order. An empty fixture yields exact zero totals. The status describes
    /// arithmetic on these fields. This report does not compare two time steps,
    /// validate edits to the public fields or run the selected solver.
    /// Repeated handles contribute once per record. Material and boundary
    /// qualifications are outside this sum. The scan takes one pass with
    /// no aggregate bound on the size of exact expressions.
    pub fn particle_totals(&self) -> FluidParticleTotals3 {
        let mut total_mass = Real::zero();
        let mut total_momentum = Vector3::zero();
        for particle in &self.particles {
            total_mass += particle.mass.clone();
            total_momentum = total_momentum + particle.velocity.clone() * &particle.mass;
        }
        FluidParticleTotals3 {
            total_mass,
            total_momentum,
            particle_count: self.particles.len(),
            policy: self.policy.clone(),
            status: FluidReportStatus::Exact,
        }
    }
}
