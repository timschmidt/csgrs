//! Error types for exact physics construction and reports.

/// Result alias used by `hyperphysics`.
pub type PhysicsResult<T> = Result<T, PhysicsError>;

/// Preserve the scalar cause and the calculation that requested it.
pub(crate) fn scalar_result(
    operation: &'static str,
    result: Result<hyperreal::Real, hyperreal::Problem>,
) -> PhysicsResult<hyperreal::Real> {
    result.map_err(|source| PhysicsError::ScalarOperation { operation, source })
}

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
    /// A strict comparison could not establish a physical parameter's domain.
    UndecidedParameter {
        /// Name of the parameter or derived quantity under test.
        parameter: &'static str,
        /// Further capability requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Stage where the decision stopped.
        stage: hyperlimit::Escalation,
    },
    /// A checked scalar operation failed during evaluation of a physical model.
    ScalarOperation {
        /// Calculation that requested the scalar operation.
        operation: &'static str,
        /// Original Hyperreal diagnostic.
        source: hyperreal::Problem,
    },
    /// Checked scalar division failed while integrating mass properties.
    MassPropertyDivision(
        /// Native Hyperreal failure from the attempted quotient.
        hyperreal::Problem,
    ),
    /// The oriented mesh volume was certified as zero.
    ZeroVolume,
    /// The signed-volume sign query ended without proving an orientation.
    UnknownSignedVolume {
        /// Requested binary precision floor from the Hyperreal sign query.
        min_precision: i32,
    },
    /// A time step was not certified strictly positive.
    NonPositiveTimeStep,
    /// A mass value was not certified strictly positive.
    NonPositiveMass,
    /// A replay candidate had an unexpected vector length.
    CandidateLengthMismatch,
    /// An active residual expression failed to evaluate at the supplied bindings.
    ResidualEvaluation(
        /// Original Hypersolve diagnostic, including any expression and scalar causes.
        hypersolve::EvalError,
    ),
    /// A diagnostic comparison remained unresolved, such as ordering support candidates.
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
    /// A passive slab report contained a proved negative optical depth.
    NegativeOpticalDepth,
    /// All components of the plane normal were proved zero.
    ZeroPlaneNormal,
    /// All components of the ray direction were proved zero.
    ZeroRayDirection,
    /// Legacy optical sign diagnostic. Ray classification now returns the unresolved parameter and receipt.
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
    /// The local heat generation of the reaction-diffusion state was proved negative.
    NegativeHeatGeneration,
    /// A photochemical comparison could not certify an ordering.
    UnknownPhotochemicalDecision,
    /// A property interval had certified `lower > upper`.
    InvalidPropertyInterval,
    /// The isotropic shear calculation needs exact numeric evidence for both inputs.
    UnresolvedElasticInputs {
        /// Young's modulus resolution, including any predicate refusal.
        young_modulus: crate::PropertyResolutionStatus,
        /// Poisson ratio resolution, including any predicate refusal.
        poisson_ratio: crate::PropertyResolutionStatus,
    },
    /// Exact input measurements differed in state or condition, or Poisson ratio
    /// did not use the unscaled dimensionless unit `1`.
    IncompatibleElasticScope {
        /// Measurement labels of the Young's modulus input.
        young_modulus: Box<crate::MaterialPropertyScope>,
        /// Measurement labels of the Poisson ratio input.
        poisson_ratio: Box<crate::MaterialPropertyScope>,
    },
    /// Young's modulus or the isotropic shear denominator was proved nonpositive.
    InvalidElasticConstant,
    /// A permittivity value was not certified strictly positive.
    NonPositivePermittivity,
    /// A permeability value was not certified strictly positive.
    NonPositivePermeability,
    /// An electrical conductivity value was certified negative.
    NegativeElectricalConductivity,
    /// A photochemical conversion or fraction was proved outside `[0, 1]`.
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
    /// A restitution coefficient was proved outside `[0, 1]`.
    InvalidRestitutionCoefficient,
}

impl std::fmt::Display for PhysicsError {
    /// Render the typed diagnostic, including any native payload.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Debug::fmt(self, f)
    }
}

impl std::error::Error for PhysicsError {
    /// Expose native scalar, residual evaluation and solver work-denial causes.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::ResidualEvaluation(source) => Some(source),
            Self::MassPropertyDivision(problem)
            | Self::ScalarOperation {
                source: problem, ..
            } => Some(problem),
            Self::SimplexProjection(hypersolve::SimplexProjectionError::WorkDenied(reason)) => {
                Some(reason)
            }
            _ => None,
        }
    }
}

#[cfg(test)]
/// Scalar error transport at the physical calculation boundary.
mod tests {
    use super::*;
    use hyperreal::{Problem, Real};
    use std::error::Error;

    /// Extract the native rejection from a failed physical quotient by downcast.
    #[test]
    fn quotient_failure_retains_its_operation_and_source() {
        let error = scalar_result("test quotient", Real::one() / Real::zero()).unwrap_err();
        assert_eq!(
            error,
            PhysicsError::ScalarOperation {
                operation: "test quotient",
                source: Problem::DivideByZero
            }
        );
        assert_eq!(
            error.source().and_then(|e| e.downcast_ref::<Problem>()),
            Some(&Problem::DivideByZero)
        );
    }
}
