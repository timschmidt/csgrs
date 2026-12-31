//! Immutable predicate policy and compact operation outcomes.

use std::cell::{Cell, RefCell};
use std::sync::atomic::{AtomicU8, Ordering};

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy};

use crate::error::{HypermeshError, HypermeshResult};

/// Immutable policy selected for one mesh operation.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct MeshContext {
    /// Policy used for each predicate required by this operation.
    predicates: PredicatePolicy,
}

impl MeshContext {
    /// Construct a context with the selected Hyperlimit predicate policy.
    pub const fn new(predicates: PredicatePolicy) -> Self {
        Self { predicates }
    }

    /// Return the selected predicate policy.
    pub const fn predicate_policy(self) -> PredicatePolicy {
        self.predicates
    }
}

/// Aggregate certainty consumed by a completed mesh operation.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum MeshCertainty {
    /// Every consumed predicate was exact or certified.
    Certified,
    /// At least one decision consumed the authorized terminal at precision exponent -512.
    Approximate512Consumed,
}

/// A completed value paired with its operation-local predicate certainty.
/// Native meshes and Boolean batches additionally retain their construction
/// qualifications; a certified local receipt does not certify preceding intent.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MeshOutcome<T> {
    /// Completed operation value.
    pub value: T,
    /// Weakest certainty consumed while producing `value`.
    pub certainty: MeshCertainty,
}

impl<T> MeshOutcome<T> {
    /// Pair a successful value with the weakest decision used to obtain it.
    const fn new(value: T, certainty: MeshCertainty) -> Self {
        Self { value, certainty }
    }

    /// Transform the value while carrying its existing receipt. Any further
    /// decisions made inside the closure require separate accounting.
    pub fn map<U>(self, map: impl FnOnce(T) -> U) -> MeshOutcome<U> {
        MeshOutcome::new(map(self.value), self.certainty)
    }

    /// Return the value and discard the operation-local certainty receipt.
    pub fn into_value(self) -> T {
        self.value
    }
}

/// Operation-local owner of policy and aggregate predicate certainty.
pub(crate) struct DecisionContext {
    /// Policy for all decisions recorded by this owner.
    policy: PredicatePolicy,
    /// Weakest consumed decision in the active operation or local receipt scope.
    certainty: Cell<MeshCertainty>,
    /// Reusable rational plane filters shared across local scopes but never copied to isolated work.
    pub(crate) rational_linear_form4_filters:
        RefCell<crate::predicate::RationalLinearForm4FilterCache>,
}

impl DecisionContext {
    /// Start an operation with certified initial certainty and an empty filter cache.
    pub(crate) const fn new(context: &MeshContext) -> Self {
        Self {
            policy: context.predicate_policy(),
            certainty: Cell::new(MeshCertainty::Certified),
            rational_linear_form4_filters: RefCell::new(
                crate::predicate::RationalLinearForm4FilterCache::new(),
            ),
        }
    }

    /// Return the caller-selected policy without changing the receipt.
    pub(crate) const fn policy(&self) -> PredicatePolicy {
        self.policy
    }

    /// Read the aggregate certainty consumed in the current scope.
    pub(crate) fn certainty(&self) -> MeshCertainty {
        self.certainty.get()
    }

    /// Start independent predicate storage and certainty under the same policy.
    pub(crate) const fn isolated(&self) -> Self {
        Self {
            policy: self.policy,
            certainty: Cell::new(MeshCertainty::Certified),
            rational_linear_form4_filters: RefCell::new(
                crate::predicate::RationalLinearForm4FilterCache::new(),
            ),
        }
    }

    /// Record the receipt for a new independent fact using the current policy
    /// and predicate caches. Restore the enclosing aggregate on every exit.
    pub(crate) fn with_local_receipt<T>(
        &self,
        operation: impl FnOnce() -> HypermeshResult<T>,
    ) -> HypermeshResult<MeshOutcome<T>> {
        /// Rejoin the previous certainty with any decisions the operation consumed.
        struct Restore<'a> {
            /// Shared decision owner whose active receipt is scoped.
            context: &'a DecisionContext,
            /// Aggregate recorded before the local proof began.
            previous: MeshCertainty,
        }
        impl Drop for Restore<'_> {
            /// Also restore the outer scope if a caller unwinds.
            fn drop(&mut self) {
                self.context.absorb(self.previous);
            }
        }
        let _restore = Restore {
            context: self,
            previous: self.certainty.replace(MeshCertainty::Certified),
        };
        operation().map(|value| self.finish(value))
    }

    /// Attach the current aggregate to a completed value.
    pub(crate) fn finish<T>(&self, value: T) -> MeshOutcome<T> {
        MeshOutcome::new(value, self.certainty.get())
    }

    /// Join an already admitted receipt into the aggregate.
    pub(crate) fn absorb(&self, certainty: MeshCertainty) {
        if certainty == MeshCertainty::Approximate512Consumed {
            self.certainty.set(certainty);
        }
    }

    /// Record reusable evidence only when the current policy admits it.
    pub(crate) fn consume_fact(&self, certainty: MeshCertainty) -> bool {
        match certainty {
            MeshCertainty::Certified => true,
            MeshCertainty::Approximate512Consumed
                if self.policy == PredicatePolicy::APPROXIMATE_512 =>
            {
                self.absorb(certainty);
                true
            }
            MeshCertainty::Approximate512Consumed => false,
        }
    }

    /// Attach the operation's predicate name to an unresolved Hyperlimit request.
    pub(crate) fn decide<T>(
        &self,
        outcome: PredicateOutcome<T>,
        predicate: &'static str,
    ) -> HypermeshResult<T> {
        self.resolve(outcome)
            .map_err(|request| HypermeshError::PredicateUndecided {
                predicate,
                refinement: Some(request),
            })
    }

    /// Consume one optional decision while allowing a caller to try another
    /// sufficient proof path when this predicate is undecided.
    pub(crate) fn probe<T>(&self, outcome: PredicateOutcome<T>) -> Option<T> {
        self.resolve(outcome).ok()
    }

    /// Consume a decision or retain its request while another component can
    /// still prove a composite result. An unknown leaves certainty unchanged.
    /// Supply a fresh outcome under this policy or a stricter one. Replayed
    /// facts require the policy check in [`Self::consume_fact`].
    pub(crate) fn resolve<T>(
        &self,
        outcome: PredicateOutcome<T>,
    ) -> Result<T, hyperlimit::PredicateRefinement> {
        match outcome {
            PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                if certainty == Certainty::Approximate {
                    self.certainty.set(MeshCertainty::Approximate512Consumed);
                }
                Ok(value)
            }
            PredicateOutcome::Unknown { needed, stage } => {
                Err(hyperlimit::PredicateRefinement { needed, stage })
            }
        }
    }
}

/// Bit set after certification of this immutable fact.
const CERTIFIED_FACT: u8 = 1;
/// Bit set after a policy-authorized terminal decision.
const APPROXIMATE_512_FACT: u8 = 2;

/// Monotonic reusable proof state that can be upgraded from approximate to
/// certified when a later strict operation proves the same immutable fact.
#[derive(Debug, Default)]
pub(crate) struct CertaintyFact(
    /// Monotone union of independent proof bits, initially zero.
    AtomicU8,
);

impl CertaintyFact {
    /// Publish a proof bit without erasing a stronger or concurrent proof.
    /// The bits are the whole payload. Relaxed access publishes no other data.
    pub(crate) fn record(&self, certainty: MeshCertainty) {
        let bit = match certainty {
            MeshCertainty::Certified => CERTIFIED_FACT,
            MeshCertainty::Approximate512Consumed => APPROXIMATE_512_FACT,
        };
        self.0.fetch_or(bit, Ordering::Relaxed);
    }

    /// Replay the strongest recorded proof if the requesting policy admits it.
    pub(crate) fn consume(&self, decisions: &DecisionContext) -> bool {
        self.certainty()
            .is_some_and(|certainty| decisions.consume_fact(certainty))
    }

    /// Prefer certification to the terminal bit and return None for an unproved fact.
    pub(crate) fn certainty(&self) -> Option<MeshCertainty> {
        let facts = self.0.load(Ordering::Relaxed);
        if facts & CERTIFIED_FACT != 0 {
            Some(MeshCertainty::Certified)
        } else if facts & APPROXIMATE_512_FACT != 0 {
            Some(MeshCertainty::Approximate512Consumed)
        } else {
            None
        }
    }
}

#[cfg(test)]
/// Receipt-scope and compact storage regressions.
mod tests {
    use super::*;

    /// Required decisions retain the unresolved capability and the stopping stage.
    #[test]
    fn mesh_decisions_retain_refinement_diagnostics() {
        use hyperlimit::{Escalation, RefinementNeed};
        let ctx = DecisionContext::new(&MeshContext::new(PredicatePolicy::STRICT));
        let failure = |needed, stage| {
            ctx.decide(PredicateOutcome::<()>::unknown(needed, stage), "probe")
                .unwrap_err()
        };
        let first = failure(RefinementNeed::ExactArithmetic, Escalation::Filter);
        assert_ne!(
            first,
            failure(RefinementNeed::RealRefinement, Escalation::Filter)
        );
        assert_ne!(
            first,
            failure(RefinementNeed::ExactArithmetic, Escalation::Undecided)
        );
        assert_eq!(ctx.certainty(), MeshCertainty::Certified);
    }

    /// Nested evidence is local to each result and the enclosing aggregate
    /// survives a typed error or, on unwind-enabled targets, a panic.
    #[test]
    fn scoped_receipts_rejoin_outer_evidence_on_exit() {
        let ctx = DecisionContext::new(&MeshContext::new(PredicatePolicy::APPROXIMATE_512));
        let result = ctx
            .with_local_receipt(|| {
                assert!(ctx.consume_fact(MeshCertainty::Approximate512Consumed));
                let inner = ctx.with_local_receipt(|| Ok(3))?;
                assert_eq!(inner.certainty, MeshCertainty::Certified);
                Ok(inner.value)
            })
            .unwrap();
        assert_eq!(result.value, 3);
        assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
        let error = ctx.with_local_receipt::<()>(|| {
            assert_eq!(ctx.certainty(), MeshCertainty::Certified);
            Err(HypermeshError::EmptyInput)
        });
        assert_eq!(error, Err(HypermeshError::EmptyInput));
        assert_eq!(ctx.certainty(), MeshCertainty::Approximate512Consumed);
        #[cfg(panic = "unwind")]
        {
            let unwind = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                ctx.with_local_receipt::<()>(|| panic!("leave proof scope"))
            }));
            assert!(unwind.is_err());
            assert_eq!(ctx.certainty(), MeshCertainty::Approximate512Consumed);
        }
    }

    #[test]
    /// Keep the policy, receipt and reusable proof bit set in one byte each.
    fn policy_context_and_certainty_are_one_byte() {
        assert_eq!(core::mem::size_of::<MeshContext>(), 1);
        assert_eq!(core::mem::size_of::<MeshCertainty>(), 1);
        assert_eq!(core::mem::size_of::<CertaintyFact>(), 1);
    }
}
