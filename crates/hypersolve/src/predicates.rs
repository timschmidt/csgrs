//! Structural sign classification for solver clients that can proceed with an unknown sign.
//!
//! [`StructuralPredicateBackend`] reads the sign already present in a scalar's
//! structural facts. Its [`PredicateReport`] describes that observation.
//! For a policy-driven sign query with a certainty outcome, see
//! [`classify_real_sign_predicate`](crate::classify_real_sign_predicate).

use hyperreal::Real;

/// Labels a backend can assign to a query. The crate root re-exports this
/// enum as [`crate::Classification`]. A structural sign query uses four of
/// its labels. Inside and outside are available to membership backends.
/// Exact operations that return a value or a typed reason use
/// [`crate::classification::Classification`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Classification {
    /// A backend has classified membership in the interior of its set.
    Inside,
    /// A backend has classified the query outside its set.
    Outside,
    /// A boundary case, used for a structurally zero scalar.
    Boundary,
    /// The structural sign backend has a positive sign witness.
    Satisfied,
    /// The structural sign backend has a negative sign witness.
    Violated,
    /// The available facts do not decide the classification.
    Unknown,
}

/// Backend classification together with its diagnostic explanation.
#[derive(Clone, Debug)]
pub struct PredicateReport {
    /// Outcome returned by the selected backend.
    pub classification: Classification,
    /// Human-readable explanation supplied by that backend. The structural
    /// backend identifies its source even when the sign remains unknown.
    pub reason: String,
}

/// A backend that classifies a scalar sign using its own decision procedure.
pub trait PredicateBackend {
    /// Classify the supplied exact scalar and report the basis for the decision.
    fn classify_sign(&self, value: &Real) -> PredicateReport;
}

/// Read Hyperreal’s structural sign fact without requesting a refined sign decision.
/// The report's reason names this source for every outcome, including an unknown sign.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{Classification, PredicateBackend, predicates::StructuralPredicateBackend};
///
/// let backend = StructuralPredicateBackend;
/// for (value, expected) in [(1, Classification::Satisfied), (0, Classification::Boundary),
///                           (-1, Classification::Violated)] {
///     assert_eq!(backend.classify_sign(&Real::from(value)).classification, expected);
/// }
/// ```
#[derive(Clone, Debug, Default)]
pub struct StructuralPredicateBackend;

impl PredicateBackend for StructuralPredicateBackend {
    /// Map positive, negative and zero facts directly and preserve an absent sign as unknown.
    fn classify_sign(&self, value: &Real) -> PredicateReport {
        let facts = value.structural_facts();
        let classification = match facts.sign {
            Some(hyperreal::RealSign::Positive) => Classification::Satisfied,
            Some(hyperreal::RealSign::Negative) => Classification::Violated,
            Some(hyperreal::RealSign::Zero) => Classification::Boundary,
            None => Classification::Unknown,
        };
        PredicateReport {
            classification,
            reason: "hyperreal structural sign fact".to_owned(),
        }
    }
}
