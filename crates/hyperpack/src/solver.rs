//! Bounded exact search backends for small 3D packing instances.
//!
//! This module is deliberately small and explicit about limits. It uses exact
//! candidate points and exact replay: the search may enumerate combinatorial
//! proposals, but accepted placements are certified by exact predicates.

use hyperreal::Real;

use crate::search::sites;
use crate::{
    Bin3, CapacityBoundStatus, Item3, PackResult, PackingVerification3, Placement3,
    capacity_bounds_3d, verify_packing_3d,
};

/// Limits for bounded exact one-bin search.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ExactSearchLimit3 {
    /// Maximum item count accepted by this backend.
    pub max_items: usize,
    /// Maximum DFS nodes visited before returning [`ExactSearchStatus3::Unknown`].
    pub max_nodes: usize,
}

/// Status returned by bounded exact one-bin search.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExactSearchStatus3 {
    /// A feasible placement set was found and replayed exactly.
    Feasible,
    /// A capacity violation or exhaustive separation search ruled out a complete layout.
    Infeasible,
    /// An item or node limit, or an undecided exact predicate, prevented a proof.
    Unknown,
}

/// Condition that prevented a bounded one-bin decision.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExactSearchBlocker3 {
    /// The inventory exceeds the item limit and capacity did not prove infeasibility.
    ItemLimit,
    /// A further search node was needed after the shared allowance ran out.
    NodeLimit,
    /// Search exhausted its decidable branches with an unresolved geometric comparison.
    UndecidedPredicate,
}

/// Report from bounded exact one-bin cuboid search.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactSearchReport3 {
    /// Search result.
    pub status: ExactSearchStatus3,
    /// Reason for an unknown result. Node exhaustion takes precedence if
    /// another branch also encountered an undecided predicate.
    pub blocker: Option<ExactSearchBlocker3>,
    /// DFS nodes visited.
    pub nodes: usize,
    /// Face-induced candidate origins tested during the initial proposal search.
    pub candidate_points: usize,
    /// Exact capacity-bound status checked before branching.
    pub lower_bound_status: CapacityBoundStatus,
    /// Exact lower corners of the first complete packing, in search order.
    /// Match by item id. A feasible empty inventory gives `Some(vec![])`.
    /// Infeasible and unknown results have no placements or incumbent.
    pub placements: Option<Vec<Placement3>>,
    /// Replay of [the returned placements](Self::placements) at search time.
    /// The volume sum follows search order. Replay in a different inventory
    /// order can yield structurally distinct expressions for the same value.
    /// After editing the model or layout, call [`verify_packing_3d`] again.
    pub incumbent: Option<PackingVerification3>,
}

/// Searches for a fixed-orientation one-bin 3D packing with explicit limits.
///
/// Searches face-induced origins first, prioritizing certified larger volumes.
/// When those proposals run out, branches on the six possible axis separations
/// of an overlapping pair. For each branch, the earliest origins satisfying
/// the chosen inequalities give a componentwise lower bound on every layout
/// in that branch. An earliest far face outside the bin rules out the branch.
/// Every feasible packing separates each overlapping pair in at least one
/// of the six ways. Boundary contact is allowed and rotations are excluded.
///
/// A feasible result retains one [`Placement3`] per input item, including
/// the exact coordinate expressions and owned ids. The vector moves out
/// of the successful branch. No partial layout escapes a stopped search.
///
/// Both searches share the node limit. A limit or undecided predicate can
/// leave the result unknown. The node count bounds neither elapsed time nor
/// scalar refinement work. Duplicate identifiers and uncertified positive
/// dimensions are errors, including on the capacity-bound shortcut.
pub fn branch_and_bound_one_bin_3d(
    bin: &Bin3,
    items: &[Item3],
    limit: ExactSearchLimit3,
) -> PackResult<ExactSearchReport3> {
    let lower_bound = capacity_bounds_3d(bin, items)?;
    if lower_bound.status == CapacityBoundStatus::Violated {
        return Ok(ExactSearchReport3 {
            status: ExactSearchStatus3::Infeasible,
            blocker: None,
            nodes: 0,
            candidate_points: 0,
            lower_bound_status: lower_bound.status,
            placements: None,
            incumbent: None,
        });
    }
    if items.len() > limit.max_items {
        return Ok(ExactSearchReport3 {
            status: ExactSearchStatus3::Unknown,
            blocker: Some(ExactSearchBlocker3::ItemLimit),
            nodes: 0,
            candidate_points: 0,
            lower_bound_status: lower_bound.status,
            placements: None,
            incumbent: None,
        });
    }

    let mut ordered_items = items.to_vec();
    // Insert across certified smaller volumes only. Undecided comparisons do
    // not form the total order required by slice::sort_by.
    for index in 1..ordered_items.len() {
        let volume = ordered_items[index].size.volume();
        let mut at = index;
        while at > 0
            && compare_desc(&volume, &ordered_items[at - 1].size.volume())
                == Some(std::cmp::Ordering::Less)
        {
            at -= 1;
        }
        ordered_items[at..=index].rotate_right(1);
    }
    let mut state = SearchState3 {
        nodes: 0,
        candidate_points: 0,
        hit_limit: false,
        hit_uncertainty: false,
        incumbent: None,
    };
    let mut placements = Vec::new();
    dfs(
        bin,
        &ordered_items,
        0,
        limit.max_nodes,
        &mut placements,
        &mut state,
    )?;

    if state.incumbent.is_none() && !state.hit_limit {
        // The complete search is independent of the initial proposals.
        state.hit_uncertainty = false;
        separation_search(bin, &ordered_items, limit.max_nodes, &mut state)?;
    }

    let (status, blocker) = if state.incumbent.is_some() {
        (ExactSearchStatus3::Feasible, None)
    } else if state.hit_limit {
        (
            ExactSearchStatus3::Unknown,
            Some(ExactSearchBlocker3::NodeLimit),
        )
    } else if state.hit_uncertainty {
        (
            ExactSearchStatus3::Unknown,
            Some(ExactSearchBlocker3::UndecidedPredicate),
        )
    } else {
        (ExactSearchStatus3::Infeasible, None)
    };
    let (placements, incumbent) = state.incumbent.unzip();
    Ok(ExactSearchReport3 {
        status,
        blocker,
        nodes: state.nodes,
        candidate_points: state.candidate_points,
        lower_bound_status: lower_bound.status,
        placements,
        incumbent,
    })
}

/// Shared accounting and evidence for one bounded solver invocation.
struct SearchState3 {
    /// Visited proposal and separation nodes, including roots.
    nodes: usize,
    /// Origins tested by the proposal search.
    candidate_points: usize,
    /// A further node was needed after consuming the allowance.
    hit_limit: bool,
    /// At least one branch could not be decided under the active policy.
    hit_uncertainty: bool,
    /// Keep the accepted layout and its replay together until publication.
    incumbent: Option<(Vec<Placement3>, PackingVerification3)>,
}

impl SearchState3 {
    /// Charge a visited node or record the first denied visit.
    fn enter_node(&mut self, max_nodes: usize) -> bool {
        if self.nodes == max_nodes {
            self.hit_limit = true;
            return false;
        }
        self.nodes += 1;
        true
    }
}

/// Select one of six directed axis separations for a pair of source boxes.
struct Separation {
    /// Earlier item index in search order.
    left: usize,
    /// Later item index in search order.
    right: usize,
    /// Two directions per axis in x, y, z order. Even choices put the left box first.
    choice: u8,
}

/// Reason a set of chosen axis separations could not produce an in-bin layout.
enum BranchObstruction {
    /// Positive lengths imply an inconsistent directed cycle.
    PositiveCycle,
    /// An earliest possible far face already exceeds the bin.
    OutsideBin,
    /// A necessary comparison lacked a certified answer.
    Undecided,
}

/// Compute earliest nonnegative origins by relaxing the selected inequalities.
/// A path through distinct boxes has fewer edges than there are boxes. An
/// improvement on pass n therefore witnesses a positive cycle. A bin overflow
/// or cycle proves the branch impossible; an undecided comparison is distinct.
fn earliest_layout(
    bin: &Bin3,
    items: &[Item3],
    edges: &[Separation],
) -> Result<Vec<Placement3>, BranchObstruction> {
    let mut origins = vec![[Real::zero(), Real::zero(), Real::zero()]; items.len()];
    for pass in 0..items.len() {
        let mut changed = false;
        for edge in edges {
            let axis = usize::from(edge.choice / 2);
            let (before, after) = if edge.choice.is_multiple_of(2) {
                (edge.left, edge.right)
            } else {
                (edge.right, edge.left)
            };
            let size = &items[before].size;
            let bound = &origins[before][axis] + [&size.x, &size.y, &size.z][axis];
            if !leq(&bound, &origins[after][axis]).ok_or(BranchObstruction::Undecided)? {
                if pass + 1 == items.len() {
                    return Err(BranchObstruction::PositiveCycle);
                }
                origins[after][axis] = bound;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let mut placements = Vec::with_capacity(items.len());
    for (item, [x, y, z]) in items.iter().zip(origins) {
        let placement = Placement3 {
            item: item.id.clone(),
            x,
            y,
            z,
        };
        if !crate::replay::contains(bin, &item.size, placement.coordinates())
            .ok_or(BranchObstruction::Undecided)?
        {
            return Err(BranchObstruction::OutsideBin);
        }
        placements.push(placement);
    }
    Ok(placements)
}

/// Find an overlapping pair to separate, or certify that the layout is ready for replay.
fn first_overlap(
    items: &[Item3],
    placements: &[Placement3],
) -> Result<Option<Separation>, BranchObstruction> {
    for right in 1..items.len() {
        for left in 0..right {
            if !crate::replay::disjoint(
                &items[left].size,
                placements[left].coordinates(),
                &items[right].size,
                placements[right].coordinates(),
            )
            .ok_or(BranchObstruction::Undecided)?
            {
                return Ok(Some(Separation {
                    left,
                    right,
                    choice: 0,
                }));
            }
        }
    }
    Ok(None)
}

/// Explore the six separations for each conflicting pair. The explicit stack
/// holds one choice per pair along the current path. Only the current layout
/// is materialized, including when advancing a sibling after a conflict.
fn separation_search(
    bin: &Bin3,
    items: &[Item3],
    max_nodes: usize,
    state: &mut SearchState3,
) -> PackResult<()> {
    let mut edges = Vec::new();
    while state.enter_node(max_nodes) {
        let layout = earliest_layout(bin, items, &edges).and_then(|placements| {
            let conflict = first_overlap(items, &placements)?;
            Ok((placements, conflict))
        });
        match layout {
            Ok((_, Some(pair))) => {
                edges.push(pair);
                continue;
            }
            Ok((placements, None)) => {
                let replay = verify_packing_3d(bin, items, &placements)?;
                if replay.feasibility.status == crate::FeasibilityStatus::Feasible {
                    state.incumbent = Some((placements, replay));
                    return Ok(());
                }
                state.hit_uncertainty = true;
            }
            Err(BranchObstruction::Undecided) => state.hit_uncertainty = true,
            Err(BranchObstruction::PositiveCycle | BranchObstruction::OutsideBin) => {}
        }
        while let Some(pair) = edges.last_mut() {
            if pair.choice < 5 {
                pair.choice += 1;
                break;
            }
            edges.pop();
        }
        if edges.is_empty() {
            break;
        }
    }
    Ok(())
}

/// Try lower corners exposed by previously placed boxes, replaying complete proposals.
fn dfs(
    bin: &Bin3,
    items: &[Item3],
    index: usize,
    max_nodes: usize,
    placements: &mut Vec<Placement3>,
    state: &mut SearchState3,
) -> PackResult<()> {
    if state.incumbent.is_some() || state.hit_limit {
        return Ok(());
    }
    if !state.enter_node(max_nodes) {
        return Ok(());
    }
    if index == items.len() {
        let replay = verify_packing_3d(bin, items, placements)?;
        if replay.feasibility.status == crate::FeasibilityStatus::Feasible
            && replay.objective.unplaced_items == 0
            && replay.objective.duplicate_placements == 0
        {
            state.incumbent = Some((std::mem::take(placements), replay));
        }
        return Ok(());
    }

    let item = &items[index];
    // The DFS places the supplied order without skipping items.
    debug_assert_eq!(placements.len(), index);
    let points = sites::points(
        placements
            .iter()
            .zip(items)
            .map(|(p, i)| (&i.size, p.coordinates())),
    );
    for point in points {
        state.candidate_points += 1;
        match sites::fits(
            bin,
            &item.size,
            placements
                .iter()
                .zip(items)
                .map(|(p, i)| (&i.size, p.coordinates())),
            &point,
        ) {
            Some(true) => {}
            Some(false) => continue,
            None => {
                state.hit_uncertainty = true;
                continue;
            }
        }
        placements.push(Placement3 {
            item: item.id.clone(),
            x: point.x,
            y: point.y,
            z: point.z,
        });
        dfs(bin, items, index + 1, max_nodes, placements, state)?;
        if state.incumbent.is_some() {
            return Ok(());
        }
        placements.pop();
        if state.hit_limit {
            return Ok(());
        }
    }
    Ok(())
}

/// Order certified larger volumes first; preserve undecided comparisons.
fn compare_desc(left: &Real, right: &Real) -> Option<std::cmp::Ordering> {
    crate::predicate::compare(left, right).map(std::cmp::Ordering::reverse)
}

/// Decide a closed upper bound, preserving undecided comparison.
fn leq(left: &Real, right: &Real) -> Option<bool> {
    Some(!crate::predicate::compare(left, right)?.is_gt())
}
