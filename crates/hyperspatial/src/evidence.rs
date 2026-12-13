//! Retained coordinate provenance and the predicate decisions consumed by each transformation.

use std::{
    cmp::Ordering,
    collections::{HashMap, HashSet},
    fmt,
    sync::Arc,
};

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
/// Debug formatting lists nodes in ancestry order, with zero-based parent
/// indices local to the diagnostic. Each node retains its decisions and input.
#[derive(Clone)]
pub struct Receipt(
    /// Shared immutable node, including the handles to its predecessor receipts.
    Arc<Node>,
);

impl fmt::Debug for Receipt {
    /// Render the reachable graph as a list, retaining repeated parent roles by index.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let nodes: Vec<_> = self.ancestry().collect();
        let indices: HashMap<_, _> = nodes
            .iter()
            .enumerate()
            .map(|(index, node)| (Arc::as_ptr(&node.0), index))
            .collect();
        let mut list = f.debug_list();
        for node in nodes {
            let parents = fmt::from_fn(|f| {
                f.debug_list()
                    .entries(
                        node.parents()
                            .iter()
                            .map(|parent| indices[&Arc::as_ptr(&parent.0)]),
                    )
                    .finish()
            });
            list.entry(&fmt::from_fn(|f| {
                f.debug_struct("Receipt")
                    .field("operation", &node.operation())
                    .field("parents", &parents)
                    .field("decisions", &node.decisions())
                    .field("input", &node.input())
                    .field("certainty", &node.certainty())
                    .field("depth", &node.depth())
                    .finish()
            }));
        }
        list.finish()
    }
}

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
    /// Visit this receipt first, then its parents depth-first in their recorded
    /// order. Each shared evidence node is yielded on its first encounter.
    /// Independently produced nodes with equal contents each appear. Use
    /// [`Self::parents`] when the individual edges or repeated roles matter.
    ///
    /// A full traversal takes expected work proportional to reachable nodes and
    /// parent links. The iterator stores one identity per visited node and one
    /// parent cursor per active level. It can stop early and consumes no context
    /// checkpoints. Traversal does not evaluate scalars or recheck decisions.
    pub fn ancestry(&self) -> impl Iterator<Item = &Self> {
        let mut parents = self.parents().iter();
        let mut suspended = Vec::new();
        let mut seen = HashSet::new();
        std::iter::once(self).chain(std::iter::from_fn(move || {
            loop {
                if let Some(parent) = parents.next() {
                    if seen.insert(Arc::as_ptr(&parent.0).addr()) {
                        if !parent.parents().is_empty() {
                            suspended
                                .push(std::mem::replace(&mut parents, parent.parents().iter()));
                        }
                        return Some(parent);
                    }
                } else {
                    parents = suspended.pop()?;
                }
            }
        }))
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

/// Acceptance of shared evidence traversal and diagnostic formatting.
#[cfg(test)]
mod tests {
    use super::*;

    /// Build two independent equal observations and repeatedly reuse the same
    /// receipt in both parent roles, as in operations on derived geometry.
    fn shared_history() -> Receipt {
        let observed = || {
            Receipt::build(
                "observation",
                Vec::new(),
                Vec::new(),
                Some(InputProvenance::new("sensor", InputAccuracy::ExactModel)),
            )
        };
        let mut receipt = Receipt::build("pair", vec![observed(), observed()], Vec::new(), None);
        for _ in 0..10 {
            receipt = Receipt::build("reuse", vec![receipt.clone(), receipt], Vec::new(), None);
        }
        receipt
    }

    /// Visit independent equal observations separately and shared nodes once.
    #[test]
    fn ancestry_preserves_independent_observations_without_replaying_shared_paths() {
        let root = shared_history();
        let nodes: Vec<_> = root.ancestry().collect();
        assert_eq!(nodes.len(), 13);
        assert_eq!(
            nodes.iter().filter(|node| node.input().is_some()).count(),
            2
        );
        assert_eq!(root.parents().len(), 2);
    }

    /// Follow the first parent's branch before its sibling, including a shared
    /// leaf once even when both branches refer to it.
    #[test]
    fn ancestry_visits_parents_in_depth_first_order() {
        let leaf = Receipt::build("shared", vec![], vec![], None);
        let left = Receipt::build("left", vec![leaf.clone()], vec![], None);
        let right = Receipt::build("right", vec![leaf], vec![], None);
        let root = Receipt::build("root", vec![left, right], vec![], None);
        assert_eq!(
            root.ancestry().map(Receipt::operation).collect::<Vec<_>>(),
            ["root", "left", "shared", "right"]
        );
    }

    /// Repeated parent roles must remain visible without duplicating their histories in diagnostics.
    #[test]
    fn debug_lists_each_observation_once_and_retains_parent_roles() {
        let output = format!("{:?}", shared_history());
        assert_eq!(output.matches("sensor").count(), 2);
        assert!(output.contains("parents: [1, 1]"));
    }
}
