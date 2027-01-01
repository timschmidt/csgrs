//! Swept path geometry.
//!
//! Sweeping a closed disk along a straight centerline gives a capsule.
//! The full width is its diameter. Coincident endpoints give a disk and
//! zero width retains just the centerline. PCB spacing checks use the
//! original segment and width directly, including the two round end caps.

use hyperlimit::{
    Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed, Sign, classify_real_sign,
};
use hyperreal::{Real, RealExactSetFacts};

use crate::segment::LinePathSegment;

/// Failure to certify a nonnegative length such as a board radius, drill
/// diameter or full wire width. Zero is a valid dimension. Neither policy
/// may admit a value on the strength of an approximate sign.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DimensionError {
    /// The value is strictly below zero.
    Negative,
    /// A sign proof is still required, even when terminal approximation is enabled.
    Unresolved {
        /// Capability requested by the sign predicate.
        needed: RefinementNeed,
        /// Stage reached before the predicate stopped.
        stage: Escalation,
    },
}

impl std::fmt::Display for DimensionError {
    /// Explain the failed guard without treating uncertainty as a negative value.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Negative => "dimension must be nonnegative",
            Self::Unresolved { .. } => "dimension sign is unresolved",
        })
    }
}

impl std::error::Error for DimensionError {}

/// Require a certified sign and distinguish zero from a positive radial dimension.
pub(crate) fn dimension_is_zero(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<bool, DimensionError> {
    match classify_real_sign(value, policy.certified_only()) {
        PredicateOutcome::Decided {
            value: Sign::Negative,
            ..
        } => Err(DimensionError::Negative),
        PredicateOutcome::Decided { value, .. } => Ok(value == Sign::Zero),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(DimensionError::Unresolved { needed, stage })
        }
    }
}

/// Full diameter of a wire or swept tool, with a certified nonnegative sign.
///
/// Construct this once for a path that shares one width across several
/// centerlines. Zero represents a bare centerline. Board fabrication may
/// require positive copper and impose further limits on bends.
#[derive(Clone, Debug, PartialEq)]
pub struct WireWidth(
    /// Original exact scalar retained after the sign check.
    Real,
);

impl WireWidth {
    /// Reject a negative or unproved diameter. Both policies require a
    /// certified sign, even when a terminal estimate would give zero.
    pub fn new(value: Real, policy: PredicatePolicy) -> Result<Self, DimensionError> {
        dimension_is_zero(&value, policy)?;
        Ok(Self(value))
    }

    /// Borrow the original diameter without exposing mutable access to the checked scalar.
    pub const fn value(&self) -> &Real {
        &self.0
    }

    /// Sweep the certified disk along one segment. Retain the endpoint
    /// and diameter facts without repeating the sign check.
    pub fn sweep(self, centerline: LinePathSegment) -> SweptLineSegment {
        let Self(width) = self;
        let coordinates = [
            &centerline.start().x,
            &centerline.start().y,
            &centerline.end().x,
            &centerline.end().y,
            &width,
        ];
        let facts = SweptLineSegmentFacts {
            exact: Real::exact_set_facts(coordinates),
            width_nonnegative: Some(true),
        };
        SweptLineSegment {
            centerline,
            width,
            facts,
        }
    }
}

/// Cached facts for a swept line segment.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptLineSegmentFacts {
    /// Exact-set facts across centerline endpoints and width.
    pub exact: RealExactSetFacts,
    /// Constructed sweeps carry `Some(true)` after proving the width nonnegative.
    pub width_nonnegative: Option<bool>,
}

/// Centerline segment plus exact sweep width.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptLineSegment {
    /// Exact path between the centers of the two end caps.
    centerline: LinePathSegment,
    /// Full sweep diameter, including zero for the bare centerline.
    width: Real,
    /// Facts established when the width and endpoints were admitted.
    facts: SweptLineSegmentFacts,
}

impl SweptLineSegment {
    /// Retain the centerline and its certified nonnegative full width.
    /// A negative sign and an unresolved sign return distinct errors under either policy.
    pub fn new(
        centerline: LinePathSegment,
        width: Real,
        policy: PredicatePolicy,
    ) -> Result<Self, DimensionError> {
        Ok(WireWidth::new(width, policy)?.sweep(centerline))
    }

    /// Return centerline geometry.
    pub const fn centerline(&self) -> &LinePathSegment {
        &self.centerline
    }

    /// Return exact sweep width.
    pub const fn width(&self) -> &Real {
        &self.width
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &SweptLineSegmentFacts {
        &self.facts
    }

    /// Return the unsigned axial length, including zero for a point.
    /// Diagonals and unresolved endpoint orders give `None`.
    pub fn axis_centerline_length(&self, policy: PredicatePolicy) -> Option<Real> {
        self.centerline.axis_length(policy)
    }
}
