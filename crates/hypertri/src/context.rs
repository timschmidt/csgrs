//! Immutable policy input and compact operation outcomes.

use hyperlimit::PredicatePolicy;

/// Immutable policy selected for one triangulation operation.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct TriangulationContext {
    /// Decision policy consumed by every predicate in the operation.
    predicates: PredicatePolicy,
}

impl TriangulationContext {
    /// Construct a context with the selected Hyperlimit predicate policy.
    pub const fn new(predicates: PredicatePolicy) -> Self {
        Self { predicates }
    }

    /// Return the selected predicate policy.
    pub const fn predicate_policy(self) -> PredicatePolicy {
        self.predicates
    }
}

/// Aggregate certainty consumed by a completed triangulation operation.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum TriangulationCertainty {
    /// No approximate terminal was consumed. This also covers operations
    /// requiring no predicate. The receipt concerns the supplied coordinates
    /// and assumes any caller-provided incidence evidence is sound.
    Certified,
    /// At least one decision consumed the authorized terminal at precision exponent -512.
    Approximate512Consumed,
}

/// A completed value paired with the weakest predicate evidence used in this
/// operation. A fresh validation has its own receipt. Callers composing values
/// across operations must also retain the qualifications of their inputs.
/// Cloning copies the payload and receipt. Equality compares both fields and
/// inherits the payload's equality semantics. For indexed triangles a different
/// order can represent the same geometric set and still compare unequal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TriangulationOutcome<T> {
    /// Completed operation value.
    pub value: T,
    /// Weakest certainty consumed while producing `value`.
    pub certainty: TriangulationCertainty,
}

impl<T> TriangulationOutcome<T> {
    /// Pair a completed value with the weakest decision consumed by its producer.
    pub(crate) const fn new(value: T, certainty: TriangulationCertainty) -> Self {
        Self { value, certainty }
    }

    /// Project or reorganize the completed value and carry its existing receipt.
    /// The closure is not observed for additional predicate decisions.
    pub fn map<U>(self, map: impl FnOnce(T) -> U) -> TriangulationOutcome<U> {
        TriangulationOutcome::new(map(self.value), self.certainty)
    }

    /// Consume the outcome and discard its certainty receipt. Retain the
    /// receipt separately before passing a qualified result to another operation.
    pub fn into_value(self) -> T {
        self.value
    }
}

/// Layout contracts for policy and certainty values passed through geometric operations.
#[cfg(test)]
mod tests {
    use super::*;

    /// Projection preserves the received qualification even if it ignores the payload.
    #[test]
    fn projecting_an_outcome_keeps_its_qualification() {
        let certainty = TriangulationCertainty::Approximate512Consumed;
        let outcome = TriangulationOutcome::new(vec![0, 1, 2], certainty);
        assert_eq!(
            outcome.map(|_| ()),
            TriangulationOutcome::new((), certainty)
        );
    }

    /// Guard the one-byte storage contract for the policy and aggregate receipt.
    #[test]
    fn policy_context_and_certainty_remain_one_byte() {
        assert_eq!(core::mem::size_of::<TriangulationContext>(), 1);
        assert_eq!(core::mem::size_of::<TriangulationCertainty>(), 1);
    }
}
