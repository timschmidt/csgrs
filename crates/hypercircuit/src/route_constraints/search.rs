//! Exact cycle counts, ordering receipts and cooperative search limits.

use crate::predicate::{UndecidedOrder, required_order};
use hyperreal::Real;
use hypersolve::work_budget::{BudgetExceeded, exhaustion};
use std::cmp::Ordering;

/// Strict comparison still needed to select or certify a tuning proposal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TuningComparison {
    /// Whether the current length already lies within the tolerance.
    CurrentDeviation,
    /// Whether the current length exceeds the upper endpoint.
    UpperBound,
    /// Whether a positive count meets the inclusive tolerance.
    CycleDeviation(
        /// Number of complete excursions under consideration.
        usize,
    ),
    /// Whether a source segment has enough forward run.
    SpanCapacity(
        /// Number of complete excursions to place.
        usize,
    ),
    /// Equality of coordinates used to establish an orthogonal axis.
    AxisAlignment,
    /// Sign of the directed displacement along the chosen axis.
    Direction,
    /// Whether a final straight run remains after the last excursion.
    Endpoint,
    /// Ordering of synthesized region extrema or equality of opposing bounds.
    RegionBounds,
    /// Comparison with the smallest member length so far.
    MinimumLength,
    /// Comparison with the largest member length so far.
    MaximumLength,
    /// Whether the final range of lengths meets the group's inclusive skew limit.
    FinalSkew,
}

/// A search stopped without proving the proposed adjustment infeasible.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TuningSearchError {
    /// Hyperlimit could not decide a strict comparison.
    Undecided {
        /// Step that needs a proof.
        comparison: TuningComparison,
        /// Missing evidence or requested refinement.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage reached.
        stage: hyperlimit::Escalation,
    },
    /// The active solver denied work or observed cancellation.
    WorkDenied(
        /// Original denial, including the resource and requested amount.
        BudgetExceeded,
    ),
    /// The point or segment buffer would overflow or could not be reserved.
    Storage {
        /// Requested number of complete cycles.
        cycles: usize,
    },
}

impl std::fmt::Display for TuningSearchError {
    /// Identify the comparison, solver receipt or unrepresentable request.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Undecided {
                comparison,
                needed,
                stage,
            } => write!(f, "{comparison:?} needs {needed:?} at {stage:?}"),
            Self::WorkDenied(error) => error.fmt(f),
            Self::Storage { cycles } => {
                write!(f, "cannot reserve tuning geometry for {cycles} cycles")
            }
        }
    }
}

impl std::error::Error for TuningSearchError {
    /// Forward the original budget receipt without translating its resource.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            _ => None,
        }
    }
}

/// Check the ambient budget without charging grid or cycle work as algebraic refinement.
pub(super) fn poll() -> Result<(), TuningSearchError> {
    exhaustion().map_or(Ok(()), |error| Err(TuningSearchError::WorkDenied(error)))
}

/// Keep both the strict comparison receipt and any stronger work denial.
pub(super) fn compare(
    left: &Real,
    right: &Real,
    comparison: TuningComparison,
) -> Result<Ordering, TuningSearchError> {
    poll()?;
    let order = required_order(left, right);
    poll()?;
    order.map_err(
        |UndecidedOrder { needed, stage }| TuningSearchError::Undecided {
            comparison,
            needed,
            stage,
        },
    )
}

/// Each cycle contributes two perpendicular excursions and two forward runs.
/// Widen the count before doubling so even the largest native count stays exact.
pub(super) fn twice(cycles: usize) -> Real {
    Real::from((cycles as u128) * 2)
}

/// Find the first positive count meeting the tolerance after establishing
/// that the original length is below the target interval. The amplitude is
/// strictly positive. For a large rational request, solve the lower bound
/// directly, then check the original absolute deviation to catch overshoot.
/// Keep the ordered scan on symbolic data and short requests. An undecided
/// earlier count precludes claiming that a later count is the first.
pub(super) fn matching_cycle_count(
    original: &Real,
    target: &Real,
    tolerance: &Real,
    amplitude: &Real,
    maximum: usize,
) -> Result<Option<usize>, TuningSearchError> {
    poll()?;
    let fits = |count| {
        let added = amplitude.clone() * twice(count);
        compare(
            &(original.clone() + added - target.clone()).abs(),
            tolerance,
            TuningComparison::CycleDeviation(count),
        )
        .map(|order| !order.is_gt())
    };
    // The cutoff only chooses the algorithm. No count is excluded.
    if maximum > usize::BITS as usize
        && [original, target, tolerance, amplitude]
            .iter()
            .all(|value| value.exact_rational_ref().is_some())
        && let Ok(lower) = ((target - tolerance - original) / (amplitude.clone() * twice(1)))
            .and_then(|ratio| ratio.ceil_certified())
    {
        poll()?;
        let Ok(count) = usize::try_from(lower) else {
            return Ok(None);
        };
        return Ok((count <= maximum && fits(count)?).then_some(count));
    }
    for count in 1..=maximum {
        poll()?;
        if fits(count)? {
            return Ok(Some(count));
        }
    }
    Ok(None)
}
