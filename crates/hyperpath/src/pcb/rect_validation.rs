//! Certified input checks shared by sharp, rounded and rotated rectangular pads.

use hyperlimit::{
    Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed, Sign, classify_real_sign,
    compare_reals,
};
use hyperreal::Real;
use std::cmp::Ordering;

use super::TraceWidthClass;

/// Geometric condition required to retain a rectangular copper footprint.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectPadCheck {
    /// Full width along the first local axis is nonnegative.
    Width,
    /// Full height along the second local axis is nonnegative.
    Height,
    /// The rounding radius is nonnegative.
    CornerRadius,
    /// Twice the corner radius fits across the full width.
    CornerFitsWidth,
    /// Twice the corner radius fits across the full height.
    CornerFitsHeight,
    /// The supplied local width direction has squared length one.
    UnitAxis,
}

/// Failure to certify a dimension, corner fit or local frame before retaining a pad.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RectPadError {
    /// A certified comparison disproved the specified condition.
    Invalid(
        /// Condition contradicted by the supplied geometry.
        RectPadCheck,
    ),
    /// The predicate stopped without establishing whether the condition holds.
    Unresolved {
        /// Condition that still needs proof.
        check: RectPadCheck,
        /// Capability requested by the scalar predicate.
        needed: RefinementNeed,
        /// Stage at which the predicate stopped.
        stage: Escalation,
    },
}

impl std::fmt::Display for RectPadError {
    /// Identify the geometric condition and distinguish missing proof from invalid input.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (check, reason) = match self {
            Self::Invalid(check) => (check, "is invalid"),
            Self::Unresolved { check, .. } => (check, "is unresolved"),
        };
        let name = match check {
            RectPadCheck::Width => "width",
            RectPadCheck::Height => "height",
            RectPadCheck::CornerRadius => "corner radius",
            RectPadCheck::CornerFitsWidth => "corner fit across the width",
            RectPadCheck::CornerFitsHeight => "corner fit across the height",
            RectPadCheck::UnitAxis => "unit length of the local width axis",
        };
        write!(f, "rectangular pad {name} {reason}")
    }
}

impl std::error::Error for RectPadError {}

impl RectPadCheck {
    /// Preserve the stage and refinement request when a certified-only call has no answer.
    fn decision<T>(self, outcome: PredicateOutcome<T>) -> Result<T, RectPadError> {
        match outcome {
            PredicateOutcome::Decided { value, .. } => Ok(value),
            PredicateOutcome::Unknown { needed, stage } => Err(RectPadError::Unresolved {
                check: self,
                needed,
                stage,
            }),
        }
    }

    /// Classify a width, height or radius, including the zero limit.
    pub(super) fn nonnegative(
        self,
        value: &Real,
        policy: PredicatePolicy,
    ) -> Result<TraceWidthClass, RectPadError> {
        match self.decision(classify_real_sign(value, policy))? {
            Sign::Negative => Err(RectPadError::Invalid(self)),
            Sign::Zero => Ok(TraceWidthClass::Zero),
            Sign::Positive => Ok(TraceWidthClass::Positive),
        }
    }

    /// Compare both corner constraints in local axis order. A proved excess on
    /// either axis settles rejection even if the other comparison is unresolved.
    pub(super) fn corner_fit(
        diameter: &Real,
        width: &Real,
        height: &Real,
        policy: PredicatePolicy,
    ) -> Result<(), RectPadError> {
        let x = Self::CornerFitsWidth.decision(compare_reals(diameter, width, policy));
        let y = Self::CornerFitsHeight.decision(compare_reals(diameter, height, policy));
        if x == Ok(Ordering::Greater) {
            return Err(RectPadError::Invalid(Self::CornerFitsWidth));
        }
        if y == Ok(Ordering::Greater) {
            return Err(RectPadError::Invalid(Self::CornerFitsHeight));
        }
        x?;
        y?;
        Ok(())
    }

    /// Require squared length exactly one without normalizing the supplied vector.
    pub(crate) fn unit_axis(
        norm_squared: &Real,
        policy: PredicatePolicy,
    ) -> Result<(), RectPadError> {
        if Self::UnitAxis.decision(compare_reals(norm_squared, &Real::one(), policy))?
            != Ordering::Equal
        {
            return Err(RectPadError::Invalid(Self::UnitAxis));
        }
        Ok(())
    }
}

/// Check width before height in the local frame. Both sign classes are retained
/// by oriented pads. All callers supply a certified-only policy.
pub(crate) fn rect_extents(
    width: &Real,
    height: &Real,
    policy: PredicatePolicy,
) -> Result<(TraceWidthClass, TraceWidthClass), RectPadError> {
    Ok((
        RectPadCheck::Width.nonnegative(width, policy)?,
        RectPadCheck::Height.nonnegative(height, policy)?,
    ))
}
