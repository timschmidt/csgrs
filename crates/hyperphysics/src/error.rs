//! Error types for exact physics construction and reports.

/// Result alias used by `hyperphysics`.
pub type PhysicsResult<T> = Result<T, PhysicsError>;

/// Errors surfaced by exact-aware physics carriers.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PhysicsError {
    /// The closest-point search could not complete the simplex projection in GJK.
    SimplexProjection(
        /// Projection failure, including the original solver work denial.
        hypersolve::SimplexProjectionError,
    ),
    /// A caller supplied an empty identifier for a material, body, or fixture.
    EmptyIdentifier,
    /// A triangle mesh had no triangles.
    EmptyTriangleMesh,
    /// A native triangle row referenced a missing position.
    TriangleIndexOutOfBounds,
    /// Strict sign classification proved the density negative or zero.
    NonPositiveDensity,
    /// Strict sign classification could not decide whether the density is positive.
    UndecidedDensity {
        /// Further capability requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Stage where the decision stopped.
        stage: hyperlimit::Escalation,
    },
    /// Checked scalar division failed while integrating mass properties.
    MassPropertyDivision(
        /// Native Hyperreal failure from the attempted quotient.
        hyperreal::Problem,
    ),
    /// The oriented mesh volume was certified as zero.
    ZeroVolume,
    /// The signed-volume certification budget did not prove an orientation.
    UnknownSignedVolume,
    /// A time step was not certified strictly positive.
    NonPositiveTimeStep,
    /// A mass value was not certified strictly positive.
    NonPositiveMass,
    /// A replay candidate had an unexpected vector length.
    CandidateLengthMismatch,
    /// A replay diagnostic could not certify a sign or equality.
    UnknownDiagnostic,
    /// A thermal conductivity was not certified strictly positive.
    NonPositiveThermalConductivity,
    /// A slab thickness was not certified strictly positive.
    NonPositiveThickness,
    /// A contact area was not certified strictly positive.
    NonPositiveArea,
    /// A resistance was not certified non-negative.
    NegativeResistance,
    /// A thermal denominator was zero or undecidable.
    InvalidThermalDenominator,
    /// A refractive index was not certified strictly positive.
    NonPositiveRefractiveIndex,
    /// An absorption coefficient was certified negative.
    NegativeAbsorptionCoefficient,
    /// A ray/interface classification could not certify a sign.
    UnknownOpticalClassification,
    /// A strict comparison proved that a minimum box coordinate exceeds its maximum.
    InvalidAxisAlignedBox,
    /// A shape query could not certify a sign.
    UnknownShapeQuery,
    /// An exposure value was not certified strictly positive.
    NonPositiveExposure,
    /// A penetration depth was not certified strictly positive.
    NonPositivePenetrationDepth,
    /// A layer thickness was not certified strictly positive.
    NonPositiveLayerThickness,
    /// A concentration was certified negative.
    NegativeConcentration,
    /// A photochemical comparison could not certify an ordering.
    UnknownPhotochemicalDecision,
    /// A property interval had `lower > upper` or could not certify `lower <= upper`.
    InvalidPropertyInterval,
    /// An elastic constant was not certified inside its supported domain.
    InvalidElasticConstant,
    /// A permittivity value was not certified strictly positive.
    NonPositivePermittivity,
    /// A permeability value was not certified strictly positive.
    NonPositivePermeability,
    /// An electrical conductivity value was certified negative.
    NegativeElectricalConductivity,
    /// A photochemical conversion/fraction was outside `[0, 1]` or undecidable.
    InvalidFraction,
    /// A diffusion coefficient was certified negative.
    NegativeDiffusionCoefficient,
    /// A grid spacing was not certified strictly positive.
    NonPositiveGridSpacing,
    /// A thermal capacitance/heat capacity was not certified strictly positive.
    NonPositiveThermalCapacitance,
    /// A viscosity value was certified negative.
    NegativeViscosity,
    /// A particle mass was not certified strictly positive.
    NonPositiveParticleMass,
    /// An SPH smoothing length was not certified strictly positive.
    NonPositiveSmoothingLength,
    /// A friction coefficient was certified negative.
    NegativeFrictionCoefficient,
    /// A restitution coefficient was outside `[0, 1]` or undecidable.
    InvalidRestitutionCoefficient,
}

impl std::fmt::Display for PhysicsError {
    /// Render the typed diagnostic, including any native payload.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Debug::fmt(self, f)
    }
}

impl std::error::Error for PhysicsError {
    /// Expose native scalar failures and solver work-denial receipts for downcasting.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::MassPropertyDivision(problem) => Some(problem),
            Self::SimplexProjection(hypersolve::SimplexProjectionError::WorkDenied(reason)) => {
                Some(reason)
            }
            _ => None,
        }
    }
}
