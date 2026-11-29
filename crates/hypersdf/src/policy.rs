//! Central predicate-policy boundary for retained SDF evaluation.
//!
//! Comparisons that construct a scalar, interval, transform, gradient, or
//! topology certificate must remain strict: an approximate branch choice
//! cannot be repaired by a later predicate. Only a terminal decision whose
//! report retains `Certainty::Approximate` may use Hyperlimit's configured
//! final approximation.

use core::cmp::Ordering;

use crate::status::{merge_certainty, merge_outcome_provenance, merge_stage};
use hyperlimit::{
    Certainty, Escalation, Point3, PredicateOutcome, PredicatePolicy, RefinementNeed,
};
use hyperreal::Real;

/// Policy for comparisons whose result feeds another exact construction.
pub(crate) const CONSTRUCTION_PREDICATE_POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Policy for terminal decisions retained with their certainty evidence.
pub(crate) const FINAL_PREDICATE_POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Compare retained scalars without allowing a terminal approximate branch.
#[inline(always)]
pub(crate) fn compare_reals_for_construction(
    left: &Real,
    right: &Real,
) -> PredicateOutcome<Ordering> {
    hyperlimit::compare_reals(left, right, CONSTRUCTION_PREDICATE_POLICY)
}

/// Compare retained scalars for a final report-bearing decision.
#[inline(always)]
pub(crate) fn compare_reals_for_final_decision(
    left: &Real,
    right: &Real,
) -> PredicateOutcome<Ordering> {
    hyperlimit::compare_reals(left, right, FINAL_PREDICATE_POLICY)
}

/// A construction can stop at the first required undecided comparison.
pub(crate) type ConstructionResult<T> = Result<T, (RefinementNeed, Escalation)>;

/// Combine predicate receipts within a single construction. Each caller owns its
/// evidence, so nested queries and retries cannot reuse another query's decisions.
pub(crate) struct ConstructionEvidence {
    /// Weakest certainty of the consumed decisions.
    certainty: Certainty,
    /// Furthest stage reached by a successful prerequisite.
    stage: Escalation,
}

impl ConstructionEvidence {
    /// Start with the evidence of an exact calculation that needs no predicate.
    pub(crate) fn new() -> Self {
        Self {
            certainty: Certainty::Exact,
            stage: Escalation::Structural,
        }
    }

    /// Retain the receipt of a successful prerequisite, or return its refinement need.
    pub(crate) fn consume<T>(&mut self, outcome: PredicateOutcome<T>) -> ConstructionResult<T> {
        match outcome {
            PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } => {
                self.certainty = merge_certainty(self.certainty, certainty);
                self.stage = merge_stage(self.stage, stage);
                Ok(value)
            }
            PredicateOutcome::Unknown { needed, stage } => Err((needed, stage)),
        }
    }

    /// Publish a completed value with its accumulated evidence. A failed construction
    /// publishes only the reason and stage of the required decision that stopped it.
    pub(crate) fn finish<T>(&self, result: ConstructionResult<T>) -> PredicateOutcome<T> {
        match result {
            Ok(value) => PredicateOutcome::decided(value, self.certainty, self.stage),
            Err((needed, stage)) => PredicateOutcome::unknown(needed, stage),
        }
    }

    /// Attach successful construction prerequisites to a later query outcome.
    /// An unresolved final decision keeps its own stopping reason and stage.
    pub(crate) fn qualify<T>(&self, outcome: PredicateOutcome<T>) -> PredicateOutcome<T> {
        merge_outcome_provenance(outcome, self.certainty, self.stage)
    }

    /// Enforce the primitive's strict domain before constructing its range. Preserve
    /// a failed comparison and distinguish it from a proved invalid dimension.
    pub(crate) fn require_domain(
        &mut self,
        outcome: PredicateOutcome<bool>,
    ) -> ConstructionResult<()> {
        if self.consume(outcome)? {
            Ok(())
        } else {
            Err((RefinementNeed::Unsupported, Escalation::Undecided))
        }
    }

    /// Compare once under strict policy and retain the deciding receipt.
    pub(crate) fn compare(&mut self, a: &Real, b: &Real) -> ConstructionResult<Ordering> {
        self.consume(compare_reals_for_construction(a, b))
    }

    /// Order one closed interval. Equal endpoints keep their authored order.
    pub(crate) fn ordered_endpoints<'a>(
        &mut self,
        a: &'a Real,
        b: &'a Real,
    ) -> ConstructionResult<(&'a Real, &'a Real)> {
        Ok(if self.compare(a, b)? == Ordering::Greater {
            (b, a)
        } else {
            (a, b)
        })
    }

    /// Strictly order both opposite corners on all three axes.
    pub(crate) fn ordered_box_corners(
        &mut self,
        a: &Point3,
        b: &Point3,
    ) -> ConstructionResult<(Point3, Point3)> {
        let (lx, hx) = self.ordered_endpoints(&a.x, &b.x)?;
        let (ly, hy) = self.ordered_endpoints(&a.y, &b.y)?;
        let (lz, hz) = self.ordered_endpoints(&a.z, &b.z)?;
        Ok((
            Point3::new(lx.clone(), ly.clone(), lz.clone()),
            Point3::new(hx.clone(), hy.clone(), hz.clone()),
        ))
    }

    /// Choose the lesser endpoint, retaining the left operand at equality.
    pub(crate) fn min_real(&mut self, left: Real, right: Real) -> ConstructionResult<Real> {
        Ok(if self.compare(&left, &right)? == Ordering::Greater {
            right
        } else {
            left
        })
    }

    /// Choose the greater endpoint, retaining the left operand at equality.
    pub(crate) fn max_real(&mut self, left: Real, right: Real) -> ConstructionResult<Real> {
        Ok(if self.compare(&left, &right)? == Ordering::Less {
            right
        } else {
            left
        })
    }

    /// Accumulate the lesser and greater endpoint products on each independent axis, starting
    /// at the offset. Either order of each endpoint pair yields the same range.
    pub(crate) fn affine_interval(
        &mut self,
        coefficients: [&Real; 3],
        offset: &Real,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<(Real, Real)> {
        let lower_endpoints = [&min.x, &min.y, &min.z];
        let upper_endpoints = [&max.x, &max.y, &max.z];
        let mut lower = offset.clone();
        let mut upper = offset.clone();

        for axis in 0..3 {
            let from_lower = coefficients[axis] * lower_endpoints[axis];
            let from_upper = coefficients[axis] * upper_endpoints[axis];
            lower = &lower + &self.min_real(from_lower.clone(), from_upper.clone())?;
            upper = &upper + &self.max_real(from_lower, from_upper)?;
        }
        Ok((lower, upper))
    }
}

/// Evaluate a field query only after its dimension is admitted. Retain both
/// the prerequisite receipt and the query's own evidence on success.
pub(crate) fn in_valid_domain<T>(
    domain: PredicateOutcome<bool>,
    query: impl FnOnce() -> PredicateOutcome<T>,
) -> PredicateOutcome<T> {
    let mut evidence = ConstructionEvidence::new();
    let result = evidence
        .require_domain(domain)
        .and_then(|()| evidence.consume(query()));
    evidence.finish(result)
}
