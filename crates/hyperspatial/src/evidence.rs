//! Retained coordinate provenance and the predicate decisions consumed by each transformation.

use std::{cmp::Ordering, sync::Arc};

use hyperlimit::{Certainty, PredicateOutcome};
use hyperreal::Real;

/// Physical/input accuracy, independent of arithmetic certainty.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InputAccuracy {
    /// No accuracy information was provided; this does not mean zero error.
    Unspecified,
    /// Values define an exact mathematical model, without a physical claim.
    ExactModel,
    /// A retained qualification supplied by the input producer.
    Qualified(
        /// Producer-supplied text retained verbatim with the source.
        Arc<str>,
    ),
}

/// Source description supplied at an explicit coordinate ingress boundary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InputProvenance {
    /// Description recorded by the caller at coordinate ingress.
    source: Arc<str>,
    /// Model or measurement qualification supplied with this source.
    accuracy: InputAccuracy,
}

impl InputProvenance {
    /// Names the source and explicitly states what is known about its accuracy.
    pub fn new(source: impl Into<Arc<str>>, accuracy: InputAccuracy) -> Self {
        Self {
            source: source.into(),
            accuracy,
        }
    }

    /// Source identity/description retained unchanged by transformations.
    pub fn source(&self) -> &str {
        &self.source
    }

    /// Physical/model qualification of this input.
    pub fn accuracy(&self) -> &InputAccuracy {
        &self.accuracy
    }
}

/// An actual predicate result bound to the operands and claim it decided.
#[derive(Clone, Debug)]
pub struct Decision {
    /// Name of the branch or domain check that consumed the ordering.
    pub(crate) claim: &'static str,
    /// Exact left operand at the time of the comparison.
    pub(crate) left: Real,
    /// Exact right operand in the same order passed to Hyperlimit.
    pub(crate) right: Real,
    /// Ordering, certainty and escalation stage accepted by the producing context.
    pub(crate) outcome: PredicateOutcome<Ordering>,
}

impl Decision {
    /// Domain/branch claim examined by the predicate.
    pub fn claim(&self) -> &'static str {
        self.claim
    }
    /// Exact represented left operand.
    pub fn left(&self) -> &Real {
        &self.left
    }
    /// Exact represented right operand.
    pub fn right(&self) -> &Real {
        &self.right
    }
    /// Decision, certainty and escalation stage supplied by Hyperlimit.
    pub fn outcome(&self) -> PredicateOutcome<Ordering> {
        self.outcome
    }
}

/// An immutable evidence node with cached depth and arithmetic certainty.
#[derive(Debug)]
struct Node {
    /// Producer of this transformation or ingress record.
    operation: &'static str,
    /// Shared predecessor receipts in the order supplied by the producer.
    parents: Vec<Receipt>,
    /// Comparisons consumed directly by this operation.
    decisions: Vec<Decision>,
    /// Original source qualification when this node records coordinate ingress.
    input: Option<InputProvenance>,
    /// Weakest certainty among parent summaries and locally decided predicates.
    certainty: Certainty,
    /// Number of nodes on the longest path ending here. A root has depth one.
    depth: usize,
}

/// Immutable shared evidence graph; cloning a receipt does not copy its history.
///
/// Certainty concerns arithmetic and consumed predicates. Inspect [`Receipt::input`]
/// at every visited node for model or measurement qualification. Geodetic and
/// projected ingress can have both an input record and parents. A later strict operation
/// retains any earlier approximate decision in this graph.
#[derive(Clone, Debug)]
pub struct Receipt(
    /// Shared immutable node, including the handles to its predecessor receipts.
    Arc<Node>,
);

impl Receipt {
    /// Build an admitted node from the supplied evidence. Inspect only direct parents
    /// and local decisions, using the summaries already cached on each parent.
    pub(crate) fn build(
        operation: &'static str,
        parents: Vec<Self>,
        decisions: Vec<Decision>,
        input: Option<InputProvenance>,
    ) -> Self {
        let depth = parents.iter().map(Self::depth).max().unwrap_or(0) + 1;
        let certainty = parents
            .iter()
            .map(Self::certainty)
            .chain(
                decisions
                    .iter()
                    .filter_map(|decision| match decision.outcome {
                        PredicateOutcome::Decided { certainty, .. } => Some(certainty),
                        PredicateOutcome::Unknown { .. } => None,
                    }),
            )
            .fold(Certainty::Exact, weaker);
        Self(Arc::new(Node {
            operation,
            parents,
            decisions,
            input,
            certainty,
            depth,
        }))
    }

    /// Operation that produced this node.
    pub fn operation(&self) -> &'static str {
        self.0.operation
    }
    /// Retained source operations, including their inherited qualification.
    pub fn parents(&self) -> &[Self] {
        &self.0.parents
    }
    /// Domain decisions made locally by this operation.
    pub fn decisions(&self) -> &[Decision] {
        &self.0.decisions
    }
    /// Source qualification at an ingress node, if this is one.
    pub fn input(&self) -> Option<&InputProvenance> {
        self.0.input.as_ref()
    }
    /// Weakest numerical certainty consumed anywhere in this ancestry.
    pub fn certainty(&self) -> Certainty {
        self.0.certainty
    }
    /// Maximum path length through the retained evidence graph.
    pub fn depth(&self) -> usize {
        self.0.depth
    }
}

/// Approximation dominates a filtered proof, which in turn dominates exact certainty in the receipt summary.
fn weaker(left: Certainty, right: Certainty) -> Certainty {
    match (left, right) {
        (Certainty::Approximate, _) | (_, Certainty::Approximate) => Certainty::Approximate,
        (Certainty::Filtered, _) | (_, Certainty::Filtered) => Certainty::Filtered,
        _ => Certainty::Exact,
    }
}
