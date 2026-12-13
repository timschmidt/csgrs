//! Exact physical material carriers.

use hyperlimit::{PredicateOutcome, Sign};
use hyperreal::Real;

use crate::{PhysicsError, PhysicsResult};

/// Stable material identifier.
#[derive(Clone, Debug, Eq, Hash, PartialEq)]
pub struct MaterialId(
    /// Nonempty caller text retained verbatim for lookup and equality.
    String,
);

/// Uniform material data used by exact mass-property reports.
///
/// Density is stored as [`Real`] so catalog decimals, exact rationals, and
/// symbolic values are not collapsed into primitive floats at the physics
/// boundary. A strictly positive sign must be certified before construction;
/// this mirrors Yap's exact-geometric-computation requirement that decisions
/// use certified facts rather than hidden tolerances.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactMaterial {
    /// Caller-assigned material identity.
    id: MaterialId,
    /// Display text, which may be empty or shared by multiple materials.
    name: String,
    /// Uniform density admitted by a strict sign decision at construction.
    density: Real,
}

impl MaterialId {
    /// Creates a non-empty material id.
    pub fn new(id: impl Into<String>) -> PhysicsResult<Self> {
        let id = id.into();
        if id.is_empty() {
            return Err(PhysicsError::EmptyIdentifier);
        }
        Ok(Self(id))
    }

    /// Returns the identifier text.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl ExactMaterial {
    /// Creates a material with certified positive density.
    pub fn new(id: MaterialId, name: impl Into<String>, density: Real) -> PhysicsResult<Self> {
        require_positive_density(&density)?;
        Ok(Self {
            id,
            name: name.into(),
            density,
        })
    }

    /// Returns this material's stable id.
    pub const fn id(&self) -> &MaterialId {
        &self.id
    }

    /// Returns the display name supplied by the caller.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the exact density.
    pub const fn density(&self) -> &Real {
        &self.density
    }
}

/// Admit density for materials, fluid rest states and volume integrals. Keep
/// the strict predicate's refinement request and stopping stage on a refusal.
pub(crate) fn require_positive_density(density: &Real) -> PhysicsResult<()> {
    match hyperlimit::classify_real_sign(density, crate::STRICT_PREDICATE_POLICY) {
        PredicateOutcome::Decided {
            value: Sign::Positive,
            ..
        } => Ok(()),
        PredicateOutcome::Decided {
            value: Sign::Negative | Sign::Zero,
            ..
        } => Err(PhysicsError::NonPositiveDensity),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PhysicsError::UndecidedDensity { needed, stage })
        }
    }
}
