//! Select a unique outgoing fragment from certified topology or local angular comparisons.

use super::*;
use crate::policy::classification_after_work;

/// Outgoing fragment with its oriented velocity available for repeated comparisons.
struct Candidate {
    /// Original graph index retained in the ordered chain.
    index: usize,
    /// First derivative at this fragment’s selected traversal start.
    tangent: RetainedTangentVector,
}

impl Candidate {
    /// Borrow the source chart and higher endpoint evidence for a shared-ray comparison.
    fn branch<'a>(
        &'a self,
        endpoints: &'a [RetainedEndpointData],
        fragments: &'a [BezierArrangementFragment2],
    ) -> contact_order::Branch<'a> {
        contact_order::Branch {
            endpoint: &endpoints[self.index],
            fragment: fragments[self.index].fragment(),
            tangent: &self.tangent,
        }
    }
}

/// Accept a sole candidate or an adjacent certified successor directly. At an uncovered branch
/// rank directions before requesting higher derivatives on a shared ray. If some
/// directions are incomparable, seek strict predecessors across the candidate set.
/// A tie at the minimum without a certified successor leaves the walk unresolved.
pub(super) fn choose(
    current: usize,
    candidates: &[usize],
    endpoints: &[RetainedEndpointData],
    fragments: &[BezierArrangementFragment2],
    certified_successor: Option<usize>,
    filled_left_faces: bool,
    policy: &CurveContext,
) -> Classification<Option<usize>> {
    decided!(decided_after_work(()));
    if candidates.is_empty() {
        return Classification::Decided(None);
    }
    if candidates.len() == 1 {
        return Classification::Decided(Some(candidates[0]));
    }
    if let Some(successor) = certified_successor
        && candidates.contains(&successor)
    {
        return Classification::Decided(Some(successor));
    }

    let base = match classification_after_work(retained_algebraic_derivative(
        endpoints[current].end_tangent.as_ref(),
        endpoints[current].end_derivative_source.as_ref(),
        1,
        policy,
    )) {
        Classification::Decided(Some(tangent)) => tangent,
        Classification::Decided(None) => {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        }
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    };
    let outgoing = |index: usize| {
        let endpoint = &endpoints[index];
        match classification_after_work(retained_algebraic_derivative(
            endpoint.start_tangent.as_ref(),
            endpoint.start_derivative_source.as_ref(),
            1,
            policy,
        )) {
            Classification::Decided(Some(tangent)) => {
                Classification::Decided(Candidate { index, tangent })
            }
            Classification::Decided(None) => Classification::Uncertain(UncertaintyReason::Boundary),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }
    };
    let direction = |a: &Candidate, b: &Candidate| {
        classification_after_work(compare_retained_turn_from_base(
            &base,
            &a.tangent,
            &b.tangent,
            filled_left_faces,
            policy,
        ))
    };
    let contact = |a: &Candidate, b: &Candidate| {
        classification_after_work(contact_order::compare(
            &base,
            a.branch(endpoints, fragments),
            b.branch(endpoints, fragments),
            filled_left_faces,
            policy,
        ))
    };

    let mut first = decided!(outgoing(candidates[0]));
    let mut same_ray = Vec::new();
    for &index in &candidates[1..] {
        let candidate = decided!(outgoing(index));
        let order = match direction(&candidate, &first) {
            Classification::Decided(order) => order,
            Classification::Uncertain(reason)
                if reason.is_resource_failure() || candidates.len() == 2 =>
            {
                return Classification::Uncertain(reason);
            }
            Classification::Uncertain(reason) => {
                // Equality of these directions is unknown. Peers on other rays
                // may still rule both out, so retain the full candidate set.
                return unique_earliest(candidates.len(), |i, j| {
                    let pair = (candidates[i], candidates[j]);
                    if pair == (index, first.index) || pair == (first.index, index) {
                        return Classification::Uncertain(reason);
                    }
                    let a = decided!(outgoing(candidates[i]));
                    let b = decided!(outgoing(candidates[j]));
                    match direction(&a, &b) {
                        Classification::Decided(TurnOrdering::SameDirection) => contact(&a, &b),
                        order => order,
                    }
                })
                .map(|i| Some(candidates[i]));
            }
        };
        match order {
            TurnOrdering::FirstBeforeSecond => {
                first = candidate;
                same_ray.clear();
            }
            TurnOrdering::SecondBeforeFirst => {}
            TurnOrdering::SameDirection => {
                if same_ray.try_reserve(1).is_err() {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                }
                same_ray.push(candidate);
            }
        }
    }
    if same_ray.is_empty() {
        return Classification::Decided(Some(first.index));
    }
    let candidate_at = |i: usize| if i == 0 { &first } else { &same_ray[i - 1] };
    unique_earliest(same_ray.len() + 1, |i, j| {
        contact(candidate_at(i), candidate_at(j))
    })
    .map(|i| Some(candidate_at(i).index))
}

/// Find the unique earliest of at least two regular branches under a strict turn order.
/// Strict pair comparisons eliminate later branches transitively. When a pair
/// cannot be ordered, a third branch may still supply a strict predecessor.
/// A resource refusal stops the search even if a different comparison could win.
pub(super) fn unique_earliest(
    count: usize,
    compare: impl Fn(usize, usize) -> Classification<TurnOrdering>,
) -> Classification<usize> {
    decided!(decided_after_work(()));
    let compare = |i, j| classification_after_work(compare(i, j));
    let mut best = 0;
    for candidate in 1..count {
        let blocker = match compare(candidate, best) {
            Classification::Decided(TurnOrdering::FirstBeforeSecond) => {
                best = candidate;
                continue;
            }
            Classification::Decided(TurnOrdering::SecondBeforeFirst) => continue,
            Classification::Decided(TurnOrdering::SameDirection) => UncertaintyReason::Boundary,
            Classification::Uncertain(reason) => reason,
        };
        if blocker.is_resource_failure() || count == 2 {
            return Classification::Uncertain(blocker);
        }
        return earliest_with_incomparable_branches(count, best, candidate, blocker, &compare);
    }
    Classification::Decided(best)
}

/// A branch can be excluded once any peer strictly precedes it, including
/// a peer that itself has a predecessor. In a finite strict order a sole
/// branch left without a predecessor precedes every other by transitivity.
/// Two surviving branches leave their mutual comparison unresolved. This
/// fallback takes at most quadratic comparisons and constant scratch space.
fn earliest_with_incomparable_branches(
    count: usize,
    prefix_best: usize,
    first_unranked: usize,
    first_blocker: UncertaintyReason,
    compare: &impl Fn(usize, usize) -> Classification<TurnOrdering>,
) -> Classification<usize> {
    let mut earliest = None;
    // Every earlier prefix rival already has a strict predecessor.
    'candidate: for candidate in std::iter::once(prefix_best).chain(first_unranked..count) {
        let mut mutual_blocker = UncertaintyReason::Boundary;
        let start = if candidate == prefix_best {
            first_unranked
        } else {
            0
        };
        for other in start..count {
            if candidate == other {
                continue;
            }
            let known_pair = (other == prefix_best && candidate == first_unranked)
                || (candidate == prefix_best && other == first_unranked);
            let order = if known_pair {
                Classification::Uncertain(first_blocker)
            } else {
                compare(other, candidate)
            };
            match order {
                Classification::Decided(TurnOrdering::FirstBeforeSecond) => continue 'candidate,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Classification::Uncertain(reason);
                }
                Classification::Uncertain(reason) if Some(other) == earliest => {
                    mutual_blocker = reason
                }
                _ => {}
            }
        }
        if earliest.is_some() {
            return Classification::Uncertain(mutual_blocker);
        }
        earliest = Some(candidate);
    }
    earliest.map_or(
        Classification::Uncertain(UncertaintyReason::Boundary),
        Classification::Decided,
    )
}
