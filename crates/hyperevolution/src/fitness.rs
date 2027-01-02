//! Exact fitness values and comparisons.
//!
//! Fitness is report-bearing evidence, not a primitive score. Exact scalar and
//! vector comparisons use `hyperreal::Real`; interval comparisons keep overlap
//! and invalid bounds visible instead of ranking candidates through lossy
//! midpoint or endpoint floats. Proposal search may be heuristic, but archive
//! promotion needs exact or explicitly uncertain evidence. The README lists
//! the supporting interval-analysis and exact-computation references.

use std::cmp::Ordering;

use hyperreal::Real;

use crate::{CandidateId, ReplayStatus, SurrogateStage};

/// Direction of an objective.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FitnessDirection {
    /// Smaller values are better.
    Minimize,
    /// Larger values are better.
    Maximize,
}

/// Exact fitness payload.
#[derive(Clone, Debug, PartialEq)]
pub enum FitnessValue {
    /// Single exact objective.
    Scalar(
        /// Exact objective compared under the requested minimization or maximization direction.
        Box<Real>,
    ),
    /// Ordered exact objectives.
    Lexicographic(
        /// Priority-ordered objectives. Comparison of equal-length vectors stops at the first unequal or undecided pair.
        Vec<Real>,
    ),
    /// Pareto objective vector.
    Pareto(
        /// Objectives aligned by index across candidates. Dominance requires equal lengths and a decided comparison on each coordinate.
        Vec<Real>,
    ),
    /// Claimed bounds on one objective. Comparison checks their order before ranking.
    Interval(
        /// Supplied enclosure, checked for endpoint order before testing equality or strict separation.
        Box<FitnessInterval>,
    ),
}

/// Exact scalar endpoints supplied as a fitness enclosure. Construction accepts either order.
#[derive(Clone, Debug, PartialEq)]
pub struct FitnessInterval {
    /// Lower enclosure endpoint.
    pub lower: Real,
    /// Upper enclosure endpoint.
    pub upper: Real,
}

/// An objective, its source and the domain owner's replay claim.
///
/// A surrogate may estimate the fitness of a candidate that has passed domain
/// checks. Keep the stage attached until the owner supplies a direct score.
#[derive(Clone, Debug, PartialEq)]
pub struct FitnessReport {
    /// Candidate id.
    pub candidate: CandidateId,
    /// Fitness value.
    pub value: FitnessValue,
    /// Replay status from the domain crate.
    pub replay: ReplayStatus,
    /// Stage that produced this score, even if the stage is lossless.
    /// Direct evaluations use `None`. Any stage prevents promotion.
    pub surrogate_stage: Option<Box<SurrogateStage>>,
    /// Evidence strings from predicates/residuals/domain reports.
    pub evidence: Vec<String>,
}

/// An evaluator returned evidence for a candidate other than the one queried.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CandidateReportMismatch {
    /// Identity supplied to the evaluator.
    pub expected: CandidateId,
    /// Identity attached to the returned fitness.
    pub reported: CandidateId,
}

impl std::fmt::Display for CandidateReportMismatch {
    /// Identify both sides of the failed binding.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "expected fitness for {:?}, received fitness for {:?}",
            self.expected.as_str(),
            self.reported.as_str()
        )
    }
}

impl std::error::Error for CandidateReportMismatch {}

impl FitnessReport {
    /// Record a direct scalar objective without evidence strings. For a
    /// surrogate estimate set [`Self::surrogate_stage`] before returning it.
    pub fn scalar(candidate: CandidateId, value: Real, replay: ReplayStatus) -> Self {
        Self {
            candidate,
            value: FitnessValue::Scalar(Box::new(value)),
            replay,
            surrogate_stage: None,
            evidence: Vec::new(),
        }
    }

    /// Require both accepted replay and a direct objective. This checks the
    /// producer's claims. It cannot verify a certificate, establish freshness
    /// or decide whether the objective is comparable with another report.
    pub fn is_promotable(&self) -> bool {
        self.replay == ReplayStatus::Accepted && self.surrogate_stage.is_none()
    }

    /// Check the evaluator's subject before consuming its replay status or score.
    pub(crate) fn check_candidate(
        &self,
        expected: &CandidateId,
    ) -> Result<(), CandidateReportMismatch> {
        if &self.candidate == expected {
            Ok(())
        } else {
            Err(CandidateReportMismatch {
                expected: expected.clone(),
                reported: self.candidate.clone(),
            })
        }
    }
}

/// Ranking of scalar, lexicographic or interval objectives, including undecided comparisons.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FitnessComparison {
    /// Left report is better.
    Better,
    /// Right report is better.
    Worse,
    /// Reports tie under the selected objective order.
    Equal,
    /// Exact comparison could not certify an ordering.
    Unknown,
}

/// Explicit comparison result for interval fitness enclosures.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FitnessIntervalComparison {
    /// Left interval is strictly better than right.
    Better,
    /// Right interval is strictly better than left.
    Worse,
    /// Endpoints are exactly equal.
    Equal,
    /// Intervals overlap, so the ordering is policy-dependent.
    Overlapping,
    /// At least one interval has `lower > upper`.
    InvalidBounds,
    /// Exact endpoint ordering could not be certified.
    Unknown,
}

/// Pareto relation between two objective vectors.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ParetoRelation {
    /// Left dominates right.
    Dominates,
    /// Left is dominated by right.
    Dominated,
    /// Neither vector dominates.
    NonDominated,
    /// Vectors are equal.
    Equal,
    /// Exact comparison could not certify the relation.
    Unknown,
}

/// An interval comparison proved that at least one lower endpoint exceeds its upper endpoint.
pub(crate) struct InvalidIntervalBounds;

impl FitnessValue {
    /// Rank like-shaped scalar, lexicographic or interval values in the chosen direction.
    /// Overlap, invalid intervals, unequal vector lengths, mixed families and undecided
    /// predicates can all yield `Unknown`.
    pub fn compare_total(&self, other: &Self, direction: FitnessDirection) -> FitnessComparison {
        self.checked_order(other, direction)
            .unwrap_or(FitnessComparison::Unknown)
    }

    /// Preserve proved invalid bounds for search callers that distinguish them from an
    /// unresolved order. Mixed families remain incomparable without testing endpoints.
    pub(crate) fn checked_order(
        &self,
        other: &Self,
        direction: FitnessDirection,
    ) -> Result<FitnessComparison, InvalidIntervalBounds> {
        Ok(match (self, other) {
            (Self::Scalar(left), Self::Scalar(right)) => compare_real(left, right, direction),
            (Self::Lexicographic(left), Self::Lexicographic(right)) => {
                if left.len() != right.len() {
                    return Ok(FitnessComparison::Unknown);
                }
                for (left, right) in left.iter().zip(right) {
                    let comparison = compare_real(left, right, direction);
                    if comparison != FitnessComparison::Equal {
                        return Ok(comparison);
                    }
                }
                FitnessComparison::Equal
            }
            (Self::Interval(left), Self::Interval(right)) => match left.compare(right, direction) {
                FitnessIntervalComparison::Better => FitnessComparison::Better,
                FitnessIntervalComparison::Worse => FitnessComparison::Worse,
                FitnessIntervalComparison::Equal => FitnessComparison::Equal,
                FitnessIntervalComparison::InvalidBounds => return Err(InvalidIntervalBounds),
                FitnessIntervalComparison::Overlapping | FitnessIntervalComparison::Unknown => {
                    FitnessComparison::Unknown
                }
            },
            _ => FitnessComparison::Unknown,
        })
    }

    /// Compares Pareto vectors exactly under a shared objective direction.
    pub fn compare_pareto(&self, other: &Self, direction: FitnessDirection) -> ParetoRelation {
        let (Self::Pareto(left), Self::Pareto(right)) = (self, other) else {
            return ParetoRelation::Unknown;
        };
        if left.len() != right.len() {
            return ParetoRelation::Unknown;
        }

        let mut better = false;
        let mut worse = false;
        for (left, right) in left.iter().zip(right) {
            match compare_real(left, right, direction) {
                FitnessComparison::Better => better = true,
                FitnessComparison::Worse => worse = true,
                FitnessComparison::Equal => {}
                FitnessComparison::Unknown => return ParetoRelation::Unknown,
            }
        }
        match (better, worse) {
            (false, false) => ParetoRelation::Equal,
            (true, false) => ParetoRelation::Dominates,
            (false, true) => ParetoRelation::Dominated,
            (true, true) => ParetoRelation::NonDominated,
        }
    }
}

impl FitnessInterval {
    /// Store the supplied endpoints. Call `has_valid_bounds` to check their order.
    pub fn new(lower: Real, upper: Real) -> Self {
        Self { lower, upper }
    }

    /// Returns true when `lower <= upper` can be certified exactly.
    pub fn has_valid_bounds(&self) -> Option<bool> {
        match crate::predicate::compare(&self.lower, &self.upper) {
            Some(Ordering::Less | Ordering::Equal) => Some(true),
            Some(Ordering::Greater) => Some(false),
            None => None,
        }
    }

    /// Compares two interval enclosures without midpoint or float fallback.
    ///
    /// For minimization, `self` is strictly better only when its upper endpoint
    /// is less than the other's lower endpoint. For maximization, the direction
    /// is reversed. Overlapping intervals return [`FitnessIntervalComparison::Overlapping`]
    /// so selection policies can refine, keep both, or use a named surrogate
    /// rather than silently inventing an ordering.
    pub fn compare(&self, other: &Self, direction: FitnessDirection) -> FitnessIntervalComparison {
        match (self.has_valid_bounds(), other.has_valid_bounds()) {
            (Some(true), Some(true)) => {}
            (Some(false), _) | (_, Some(false)) => {
                return FitnessIntervalComparison::InvalidBounds;
            }
            (None, _) | (_, None) => return FitnessIntervalComparison::Unknown,
        }
        if crate::predicate::equal(&self.lower, &other.lower) == Some(true)
            && crate::predicate::equal(&self.upper, &other.upper) == Some(true)
        {
            return FitnessIntervalComparison::Equal;
        }

        // These are the only two cross-interval orderings needed below. Keep
        // them because the overlap/unknown cases otherwise repeat both exact
        // endpoint comparisons after the strict-separation checks fail.
        let lower_against_upper = crate::predicate::compare(&self.lower, &other.upper);
        let upper_against_lower = crate::predicate::compare(&self.upper, &other.lower);
        match direction {
            FitnessDirection::Minimize => {
                if matches!(upper_against_lower, Some(Ordering::Less)) {
                    FitnessIntervalComparison::Better
                } else if matches!(lower_against_upper, Some(Ordering::Greater)) {
                    FitnessIntervalComparison::Worse
                } else if upper_against_lower.is_none() || lower_against_upper.is_none() {
                    FitnessIntervalComparison::Unknown
                } else {
                    FitnessIntervalComparison::Overlapping
                }
            }
            FitnessDirection::Maximize => {
                if matches!(lower_against_upper, Some(Ordering::Greater)) {
                    FitnessIntervalComparison::Better
                } else if matches!(upper_against_lower, Some(Ordering::Less)) {
                    FitnessIntervalComparison::Worse
                } else if lower_against_upper.is_none() || upper_against_lower.is_none() {
                    FitnessIntervalComparison::Unknown
                } else {
                    FitnessIntervalComparison::Overlapping
                }
            }
        }
    }
}

/// Map strict scalar ordering into the selected optimization direction, preserving undecided fitness.
fn compare_real(left: &Real, right: &Real, direction: FitnessDirection) -> FitnessComparison {
    match crate::predicate::compare(left, right) {
        Some(Ordering::Less) => match direction {
            FitnessDirection::Minimize => FitnessComparison::Better,
            FitnessDirection::Maximize => FitnessComparison::Worse,
        },
        Some(Ordering::Greater) => match direction {
            FitnessDirection::Minimize => FitnessComparison::Worse,
            FitnessDirection::Maximize => FitnessComparison::Better,
        },
        Some(Ordering::Equal) => FitnessComparison::Equal,
        None => FitnessComparison::Unknown,
    }
}
