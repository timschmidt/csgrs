//! Cooperative checks for spatial predicates, evidence construction and atomic batches.

use std::{
    cmp::Ordering,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering as AtomicOrdering},
    },
};

use hyperlimit::{PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::{Decision, Error, InputProvenance, Receipt, Result};

/// Limits on Hyperspatial orchestration, not bounds on scalar heap bytes/time.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Maximum work checkpoints, including operation entries and predicates.
    pub max_steps: u64,
    /// Maximum number of elements in one atomic batch.
    pub max_batch_len: usize,
    /// Maximum retained evidence path length.
    pub max_receipt_depth: usize,
}

impl Default for Limits {
    /// Allow one million checkpoints, 100,000 elements per native batch and 128 evidence levels.
    fn default() -> Self {
        Self {
            max_steps: 1_000_000,
            max_batch_len: 100_000,
            max_receipt_depth: 128,
        }
    }
}

/// Explicit predicate policy and cooperative resource accounting.
///
/// A step counts a Hyperspatial checkpoint, not every scalar instruction.
/// Hyperlimit currently owns its fixed certified-refinement precision limit.
/// Checkpoints observe cancellation between stages, including on both sides
/// of a scalar comparison. A running scalar operation has its own resource
/// behavior. Retained coordinates can be consumed with a fresh context.
#[derive(Debug)]
pub struct Context {
    /// Policy forwarded to scalar order comparisons that establish local claims.
    policy: PredicatePolicy,
    /// Independent caps for charged checkpoints, batch cardinality and receipt depth.
    limits: Limits,
    /// Charged checkpoints across calls, including work spent before an operation failed.
    steps: u64,
    /// Shared level-triggered signal polled at checkpoints before charging work.
    cancelled: Arc<AtomicBool>,
}

impl Context {
    /// Creates a fresh evaluation context with an explicit decision policy.
    pub fn new(policy: PredicatePolicy, limits: Limits) -> Self {
        Self {
            policy,
            limits,
            steps: 0,
            cancelled: Arc::new(AtomicBool::new(false)),
        }
    }
    /// Decision policy used for new local predicates.
    pub fn policy(&self) -> PredicatePolicy {
        self.policy
    }
    /// Configured orchestration limits.
    pub fn limits(&self) -> Limits {
        self.limits
    }
    /// Number of work checkpoints consumed so far, including failed operations.
    pub fn steps_used(&self) -> u64 {
        self.steps
    }
    /// Shared cooperative cancellation flag; setting it does not mutate results.
    pub fn cancellation_signal(&self) -> Arc<AtomicBool> {
        self.cancelled.clone()
    }

    /// Observe cancellation, then charge one work unit if capacity remains. A refused checkpoint consumes zero units.
    pub(crate) fn checkpoint(&mut self) -> Result<()> {
        if self.cancelled.load(AtomicOrdering::Relaxed) {
            return Err(Error::Cancelled);
        }
        if self.steps >= self.limits.max_steps {
            return Err(Error::ResourceExhausted("work checkpoints"));
        }
        self.steps += 1;
        Ok(())
    }

    /// Charge checkpoints before and after comparing the exact operands. Append evidence only after both checks and a decided ordering.
    pub(crate) fn compare(
        &mut self,
        claim: &'static str,
        left: &Real,
        right: &Real,
        decisions: &mut Vec<Decision>,
    ) -> Result<Ordering> {
        self.compare_with_policy(claim, left, right, self.policy, decisions)
    }

    /// Evaluate a comparison under this context's policy or its certified
    /// subpolicy. Each attempted proof pays both checkpoints. An unknown
    /// ordering adds no decision to the receipt.
    pub(crate) fn compare_with_policy(
        &mut self,
        claim: &'static str,
        left: &Real,
        right: &Real,
        policy: PredicatePolicy,
        decisions: &mut Vec<Decision>,
    ) -> Result<Ordering> {
        debug_assert!(policy == self.policy || policy == self.policy.certified_only());
        self.checkpoint()?;
        let outcome = compare_reals(left, right, policy);
        self.checkpoint()?;
        match outcome {
            PredicateOutcome::Decided { value, .. } => {
                decisions.push(Decision {
                    claim,
                    left: left.clone(),
                    right: right.clone(),
                    outcome,
                });
                Ok(value)
            }
            PredicateOutcome::Unknown { needed, stage } => Err(Error::Unknown {
                claim,
                needed,
                stage,
            }),
        }
    }

    /// Charge one checkpoint and admit a node one level deeper than its deepest parent. A root requires a depth allowance of at least one.
    pub(crate) fn receipt(
        &mut self,
        operation: &'static str,
        parents: Vec<Receipt>,
        decisions: Vec<Decision>,
        input: Option<InputProvenance>,
    ) -> Result<Receipt> {
        self.checkpoint()?;
        let depth = parents.iter().map(Receipt::depth).max().unwrap_or(0);
        if depth >= self.limits.max_receipt_depth {
            return Err(Error::ResourceExhausted("evidence depth"));
        }
        Ok(Receipt::build(operation, parents, decisions, input))
    }

    /// Check admission and reserve space before visiting inputs in order. Return the complete vector only after the final checkpoint, including for an empty batch. Any error drops the provisional output.
    pub(crate) fn batch<I, O>(
        &mut self,
        inputs: &[I],
        mut operation: impl FnMut(&I, &mut Self) -> Result<O>,
    ) -> Result<Vec<O>> {
        self.checkpoint()?;
        if inputs.len() > self.limits.max_batch_len {
            return Err(Error::ResourceExhausted("batch length"));
        }
        let mut output = Vec::new();
        output
            .try_reserve_exact(inputs.len())
            .map_err(|_| Error::ResourceExhausted("batch allocation"))?;
        for input in inputs {
            output.push(operation(input, self)?);
        }
        self.checkpoint()?;
        Ok(output)
    }
}
