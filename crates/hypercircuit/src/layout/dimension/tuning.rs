//! Admissible pair spacing, bounded length requests and phase tuning limits.
//! These checks do not establish that the requested geometry can be routed.

use super::{LayoutDimension, LayoutDimensionError, check};
use crate::predicate::{positive, required_order, required_sign};
use crate::{DifferentialPair, LengthTuningPattern, PhaseTuningGroup, PhaseTuningSynthesisPolicy};
use hyperreal::Real;

/// Strict requirements on the nominal and reduced sections of a coupled pair.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DifferentialPairCheck {
    /// Positive nominal edge spacing.
    Spacing,
    /// Positive pair skew limit when specified. An atomic phase group may require zero skew.
    MaximumSkew,
    /// Positive impedance target in ohms.
    TargetImpedance,
    /// Positive impedance tolerance in ohms.
    ImpedanceTolerance,
    /// Positive width for each reduced trace.
    NeckdownWidth,
    /// Positive edge spacing through the terminal fanout.
    NeckdownSpacing,
    /// Positive upper bound on each transition length.
    MaximumTransitionLength,
    /// Reduced spacing must be strictly smaller than nominal spacing.
    SpacingReduction,
}

/// Requirement on a retained pattern, phase group or proposed synthesis policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TuningCheck {
    /// Positive target length for the whole net.
    TargetLength,
    /// Nonnegative absolute length deviation.
    Tolerance,
    /// Positive perpendicular excursion per cycle.
    Amplitude,
    /// Positive forward run per half cycle.
    Pitch,
    /// Nonnegative difference allowed between the longest and shortest nets.
    MaximumSkew,
    /// Nonnegative additional clearance to foreign copper and keepouts.
    MinimumClearance,
    /// Nonnegative padding when synthesizing a candidate region.
    RegionMargin,
}

impl DifferentialPair {
    /// Check signs in declaration order, then impedance completeness
    /// and the strict reduction in spacing at paired terminals.
    pub(in crate::layout) fn check_dimensions(&self) -> Result<bool, LayoutDimensionError> {
        use DifferentialPairCheck::*;
        let source = |check| LayoutDimension::DifferentialPair {
            pair: self.id.clone(),
            check,
        };
        for (field, value) in [
            (Spacing, Some(&self.spacing)),
            (MaximumSkew, self.max_skew.as_ref()),
            (TargetImpedance, self.target_impedance_ohms.as_ref()),
            (ImpedanceTolerance, self.impedance_tolerance_ohms.as_ref()),
        ] {
            if let Some(value) = value
                && !check(|| source(field), || positive(value))?
            {
                return Ok(false);
            }
        }
        if self.target_impedance_ohms.is_some() != self.impedance_tolerance_ohms.is_some() {
            return Ok(false);
        }
        let Some(neck) = &self.neckdown else {
            return Ok(true);
        };
        for (field, value) in [
            (NeckdownWidth, &neck.trace_width),
            (NeckdownSpacing, &neck.spacing),
            (MaximumTransitionLength, &neck.maximum_transition_length),
        ] {
            if !check(|| source(field), || positive(value))? {
                return Ok(false);
            }
        }
        check(
            || source(SpacingReduction),
            || required_order(&neck.spacing, &self.spacing).map(|o| o.is_lt()),
        )
    }
}

impl LengthTuningPattern {
    /// Check region arity, signs and cycle cap before even an already
    /// satisfied request can succeed. Containment depends on the chosen path.
    pub(crate) fn check_dimensions(&self) -> Result<bool, LayoutDimensionError> {
        use TuningCheck::*;
        let source = |check| LayoutDimension::LengthTuning {
            pattern: self.id.clone(),
            check,
        };
        Ok(self.region.len() >= 3
            && check(|| source(TargetLength), || positive(&self.target_length))?
            && check(
                || source(Tolerance),
                || required_sign(&self.tolerance).map(|s| s != hyperlimit::Sign::Negative),
            )?
            && check(|| source(Amplitude), || positive(&self.amplitude))?
            && check(|| source(Pitch), || positive(&self.pitch))?
            && self.maximum_cycles != 0)
    }
}

impl PhaseTuningGroup {
    /// Structural admission checks the signs of the two inclusive limits.
    pub(in crate::layout) fn check_dimensions(&self) -> Result<bool, LayoutDimensionError> {
        for (field, value) in [
            (TuningCheck::MaximumSkew, &self.maximum_skew),
            (TuningCheck::MinimumClearance, &self.minimum_clearance),
        ] {
            if !check(
                || LayoutDimension::PhaseTuning {
                    group: self.id.clone(),
                    check: field,
                },
                || required_sign(value).map(|s| s != hyperlimit::Sign::Negative),
            )? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Recheck both limits by comparison with zero during realization,
    /// retaining the comparison receipt separately from the layout sign.
    pub(crate) fn check_limits(&self) -> Result<bool, LayoutDimensionError> {
        let source = |check| LayoutDimension::PhaseTuning {
            group: self.id.clone(),
            check,
        };
        Ok(compare_limit(
            || source(TuningCheck::MaximumSkew),
            &self.maximum_skew,
            true,
        )? && compare_limit(
            || source(TuningCheck::MinimumClearance),
            &self.minimum_clearance,
            true,
        )?)
    }
}

/// Preserve the realization policy's comparison against zero. Inclusive
/// limits allow equality while excursions, pitch and targets must exceed it.
fn compare_limit(
    source: impl FnOnce() -> LayoutDimension,
    value: &Real,
    inclusive: bool,
) -> Result<bool, LayoutDimensionError> {
    check(source, || {
        required_order(value, &Real::zero()).map(|o| o.is_gt() || (inclusive && o.is_eq()))
    })
}

impl PhaseTuningSynthesisPolicy {
    /// Check synthesis dimensions in search order. The integer limits bound
    /// cycles and complete candidate attempts, excluding generation work.
    pub(crate) fn check_dimensions(&self) -> Result<bool, LayoutDimensionError> {
        use TuningCheck::*;
        let source = |check| LayoutDimension::TuningSynthesis {
            group: self.group.clone(),
            check,
        };
        Ok(compare_limit(|| source(Amplitude), &self.amplitude, false)?
            && compare_limit(|| source(Pitch), &self.pitch, false)?
            && self.maximum_cycles > 0
            && compare_limit(|| source(Tolerance), &self.tolerance, true)?
            && compare_limit(|| source(RegionMargin), &self.region_margin, true)?
            && compare_limit(|| source(MaximumSkew), &self.maximum_skew, true)?
            && compare_limit(|| source(MinimumClearance), &self.minimum_clearance, true)?
            && self.maximum_candidate_assemblies > 0
            && match &self.target_length {
                Some(value) => compare_limit(|| source(TargetLength), value, false)?,
                None => true,
            })
    }
}
