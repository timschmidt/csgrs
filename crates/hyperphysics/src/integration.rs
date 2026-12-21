//! Exact/replayable integration and co-simulation reports.
//!
//! This module does not implement a production dynamics solver. It defines the
//! report surface needed before runtime adapters are trusted: exact force
//! accumulation, explicit step proposals, and energy/momentum diagnostics. An
//! external or lossy integrator can propose a state, but exact quantities must
//! replay through exact data or remain explicitly unknown.
//!
//! Both Euler entry points use the new velocity in the position update.
//! Other scheme names describe adapter policies. Only the discrete step
//! is replayed here. Continuous trajectory verification requires the
//! optional `certified-flow` feature.

use hyperlattice::Vector3;
use hyperreal::Real;

use crate::error::scalar_result;
use crate::parameter::require_positive;
use crate::{PhysicsError, PhysicsResult};

/// Solver or co-simulation policy used to generate a step proposal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum IntegrationPolicy {
    /// Legacy label for the velocity-first Euler replay exposed by the original API.
    ExplicitEulerReplay,
    /// Exact force accumulation plus velocity-first symplectic Euler replay.
    SymplecticEulerReplay,
    /// Symplectic or variational integrator proposal.
    SymplecticVariational,
    /// Implicit Euler proposal.
    ImplicitEuler,
    /// BDF-family proposal.
    BackwardDifferentiation,
    /// Complementarity/contact impulse proposal.
    Complementarity,
    /// IDA/SUNDIALS-style DAE adapter proposal.
    IdaDaeAdapter,
}

/// Cross-domain coupling policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CouplingPolicy {
    /// Thermal field coupling.
    Heat,
    /// Reaction-diffusion coupling.
    ReactionDiffusion,
    /// Photon transport coupling.
    PhotonTransport,
    /// Full-wave EM coupling.
    FullWaveEm,
    /// Modal or eigenvalue coupling.
    ModalEigen,
    /// Fluid-structure interaction coupling.
    FluidStructure,
    /// Field/circuit coupling with `hypercircuit`.
    FieldCircuit,
}

/// Status of a diagnostic quantity in a step report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DiagnosticStatus {
    /// Quantity was computed exactly from exact state.
    Exact,
    /// Quantity was certified by a bounded replay.
    Certified,
    /// Replay did not decide.
    BoundedUnknown,
    /// Quantity came from a lossy adapter.
    Lossy,
}

/// One exact force contribution.
#[derive(Clone, Debug, PartialEq)]
pub struct ForceContribution3 {
    /// Provenance label for this force.
    pub source: String,
    /// Exact force vector.
    pub force: Vector3,
}

/// Exact force accumulator.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ForceAccumulator3 {
    /// Individual contributions in their summation and provenance order.
    contributions: Vec<ForceContribution3>,
}

/// Energy and momentum diagnostics for a step.
#[derive(Clone, Debug, PartialEq)]
pub struct SystemDiagnostics3 {
    /// Total linear momentum.
    pub momentum: Vector3,
    /// Translational kinetic energy.
    pub kinetic_energy: Real,
    /// Diagnostic status.
    pub status: DiagnosticStatus,
}

/// Replay report for one proposed integration step.
#[derive(Clone, Debug, PartialEq)]
pub struct StepReplayReport3 {
    /// Policy that generated or names the step.
    pub policy: IntegrationPolicy,
    /// Coupling policies active during the step.
    pub couplings: Vec<CouplingPolicy>,
    /// Time step.
    pub dt: Real,
    /// Initial position.
    pub initial_position: Vector3,
    /// Initial velocity.
    pub initial_velocity: Vector3,
    /// Accumulated exact force.
    pub accumulated_force: Vector3,
    /// Proposed position.
    pub proposed_position: Vector3,
    /// Proposed velocity.
    pub proposed_velocity: Vector3,
    /// Diagnostics at the proposed state.
    pub diagnostics: SystemDiagnostics3,
    /// Origin flag set by the Euler constructors. Public edits do not
    /// update the flag or recertify the proposed state.
    pub exact_replay: bool,
}

impl ForceAccumulator3 {
    /// Adds an exact force contribution.
    pub fn push(&mut self, contribution: ForceContribution3) {
        self.contributions.push(contribution);
    }

    /// Returns force contributions.
    pub fn contributions(&self) -> &[ForceContribution3] {
        &self.contributions
    }

    /// Returns the exact summed force.
    pub fn total_force(&self) -> Vector3 {
        self.contributions
            .iter()
            .fold(Vector3::zero(), |total, contribution| {
                total + &contribution.force
            })
    }
}

impl StepReplayReport3 {
    /// Builds the legacy exact velocity-first Euler replay for one point mass.
    ///
    /// Despite the historical method name and policy label, the retained update
    /// has always used `v_{n+1}` for the position step and is therefore the
    /// velocity-first symplectic Euler scheme. New callers should prefer
    /// [`Self::symplectic_euler_replay`]; this entry point preserves existing
    /// report identity and numerical behavior.
    #[deprecated(
        since = "0.3.0",
        note = "use symplectic_euler_replay(). Both methods update velocity first"
    )]
    pub fn explicit_euler_replay(
        mass: Real,
        dt: Real,
        initial_position: Vector3,
        initial_velocity: Vector3,
        forces: &ForceAccumulator3,
    ) -> PhysicsResult<Self> {
        Self::velocity_first_euler_replay(
            IntegrationPolicy::ExplicitEulerReplay,
            mass,
            dt,
            initial_position,
            initial_velocity,
            forces,
        )
    }

    /// Builds an exact velocity-first symplectic Euler replay for one point mass.
    ///
    /// The certified kernel is `v_{n+1} = v_n + (F/m)dt` followed by
    /// `x_{n+1} = x_n + v_{n+1}dt`. Diagnostics are evaluated exactly from the
    /// proposed state. Both mass and duration must be strictly positive.
    /// A sign refusal gives [`PhysicsError::UndecidedParameter`]. Checked
    /// division retains its scalar cause. The result carries the summed
    /// force. Keep the accumulator for individual source records.
    pub fn symplectic_euler_replay(
        mass: Real,
        dt: Real,
        initial_position: Vector3,
        initial_velocity: Vector3,
        forces: &ForceAccumulator3,
    ) -> PhysicsResult<Self> {
        Self::velocity_first_euler_replay(
            IntegrationPolicy::SymplecticEulerReplay,
            mass,
            dt,
            initial_position,
            initial_velocity,
            forces,
        )
    }

    /// Admit mass and time step before sharing their quotient across the force vector.
    fn velocity_first_euler_replay(
        policy: IntegrationPolicy,
        mass: Real,
        dt: Real,
        initial_position: Vector3,
        initial_velocity: Vector3,
        forces: &ForceAccumulator3,
    ) -> PhysicsResult<Self> {
        require_positive("mass", &mass, PhysicsError::NonPositiveMass)?;
        require_positive("dt", &dt, PhysicsError::NonPositiveTimeStep)?;
        let accumulated_force = forces.total_force();
        // Share the exact `dt / mass` quotient across all force components.
        // This is algebraically identical to `(F / mass) * dt` but performs
        // one rational division per step instead of one per axis.
        let velocity_delta_scale = scalar_result("Euler velocity scale", &dt / &mass)?;
        let proposed_velocity =
            initial_velocity.clone() + (accumulated_force.clone() * &velocity_delta_scale);
        let proposed_position = initial_position.clone() + (proposed_velocity.clone() * &dt);
        let diagnostics =
            SystemDiagnostics3::from_positive_mass_velocity(&mass, &proposed_velocity)?;
        Ok(Self {
            policy,
            couplings: Vec::new(),
            dt,
            initial_position,
            initial_velocity,
            accumulated_force,
            proposed_position,
            proposed_velocity,
            diagnostics,
            exact_replay: true,
        })
    }
}

impl SystemDiagnostics3 {
    /// Computes exact translational momentum and kinetic energy.
    pub fn from_mass_velocity(mass: &Real, velocity: &Vector3) -> PhysicsResult<Self> {
        require_positive("mass", mass, PhysicsError::NonPositiveMass)?;
        Self::from_positive_mass_velocity(mass, velocity)
    }

    /// Compute momentum and half the mass-weighted squared speed for an admitted mass.
    fn from_positive_mass_velocity(mass: &Real, velocity: &Vector3) -> PhysicsResult<Self> {
        let momentum = velocity.clone() * mass;
        let speed_squared = velocity.dot(velocity);
        let kinetic_energy = (mass * &speed_squared) / Real::from(2);
        Ok(Self {
            momentum,
            kinetic_energy: scalar_result("kinetic energy", kinetic_energy)?,
            status: DiagnosticStatus::Exact,
        })
    }
}
