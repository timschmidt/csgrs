//! Replay-gated local search schedulers for packing proposals.
//!
//! Order search tries the bin origin and the positive faces of placed boxes in
//! generation order. It replays the emitted subset and ranks the resulting
//! objectives. A site's fit can be undecided even when that subset is feasible.
//! Each search reports unresolved decisions from the entire run. Limits count
//! steps, neighbors, trials, bins or starts. Work inside one trial and storage
//! for retained layouts have no separate budget. Replay propagates model
//! admission errors, including duplicate identifiers and invalid extents.

use hyperreal::Real;

pub(crate) mod sites;

use crate::{
    Bin3, BinId, BinInstance3, Item3, ItemId, MultiBinPlacement3, MultiBinVerification3,
    PackResult, PackingVerification3, Placement3, verify_multi_bin_packing_3d, verify_packing_3d,
};

/// Counts unresolved decisions across the initial layout and every inspected proposal, including discarded trials.
/// A limit status can therefore carry uncertainty from earlier work.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SearchUncertainty3 {
    /// Visited sites where neither a fit nor a violation was proved.
    pub candidate_fits: usize,
    /// Objective comparisons whose deciding scalar order was unresolved.
    pub objective_comparisons: usize,
    /// Relocation proposals withheld because multi-bin replay returned Unknown.
    pub relocation_replays: usize,
}

impl SearchUncertainty3 {
    /// Count one unresolved scalar ranking and preserve its undecided result.
    fn compare(&mut self, left: &Real, right: &Real) -> Option<std::cmp::Ordering> {
        let order = crate::predicate::compare(left, right);
        if order.is_none() {
            self.objective_comparisons += 1;
        }
        order
    }
}

/// Local-search move over an item-order permutation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum OrderMove3 {
    /// Swap two order positions.
    Swap {
        /// First position in the pre-move permutation.
        left: usize,
        /// Second position in the pre-move permutation.
        right: usize,
    },
    /// Remove the item and insert it at its final index.
    Insert {
        /// Position to remove from the original permutation.
        from: usize,
        /// Destination index after removal, including the end of the shortened sequence.
        to: usize,
    },
    /// Reverse an inclusive order range.
    Reverse {
        /// First position included in the reversal.
        start: usize,
        /// Last position included in the reversal.
        end: usize,
    },
}

/// Limits for deterministic local search over 3D item order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct LocalSearchConfig3 {
    /// Maximum accepted-improvement passes.
    pub max_steps: usize,
    /// Maximum neighbor moves inspected per pass.
    pub max_neighbors_per_step: usize,
}

/// Local-search completion status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LocalSearchStatus3 {
    /// The full neighborhood supplied no improvement and the run recorded no unresolved decisions.
    LocalOptimum,
    /// The neighborhood ended without an accepted move and this run encountered an unresolved decision.
    Undecided,
    /// Search stopped after reaching `max_steps`.
    StepLimit,
    /// Search stopped after reaching `max_neighbors_per_step` in a pass.
    NeighborLimit,
}

/// Exact replay result for one item-order candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderEvaluation3 {
    /// Item ids in evaluated order.
    pub order: Vec<ItemId>,
    /// Unplaced items with at least one undecided fit in this evaluation, in attempted order.
    pub undecided_fit_items: Vec<ItemId>,
    /// Placements proposed by deterministic corner first-fit in that order.
    pub placements: Vec<Placement3>,
    /// Exact replay of the proposal.
    pub replay: PackingVerification3,
}

/// Report from deterministic order local search.
#[derive(Clone, Debug, PartialEq)]
pub struct LocalSearchReport3 {
    /// Unresolved decisions encountered during this run.
    pub uncertainty: SearchUncertainty3,
    /// Initial order evaluation.
    pub initial: OrderEvaluation3,
    /// Preferred replayed subset among the evaluated orders.
    pub best: OrderEvaluation3,
    /// Accepted improving moves.
    pub accepted_moves: Vec<OrderMove3>,
    /// Accepted improvements, excluding a final scan that accepted no move.
    pub steps: usize,
    /// Candidate neighbor moves evaluated.
    pub evaluated_moves: usize,
    /// Completion status.
    pub status: LocalSearchStatus3,
}

/// Limits for deterministic tabu search over 3D item order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TabuSearchConfig3 {
    /// Maximum accepted-neighbor steps.
    pub max_steps: usize,
    /// Maximum neighbor moves inspected per step.
    pub max_neighbors_per_step: usize,
    /// Number of accepted moves retained in tabu memory.
    pub tabu_tenure: usize,
}

/// Tabu-search completion status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TabuSearchStatus3 {
    /// A full scan supplied no admissible move and the run recorded no unresolved decisions.
    LocalOptimum,
    /// The neighborhood ended without an accepted move and this run encountered an unresolved decision.
    Undecided,
    /// Search stopped after reaching `max_steps`.
    StepLimit,
    /// Search stopped after reaching `max_neighbors_per_step` in a step.
    NeighborLimit,
}

/// Report from deterministic replay-gated tabu search.
#[derive(Clone, Debug, PartialEq)]
pub struct TabuSearchReport3 {
    /// Unresolved decisions encountered during this run.
    pub uncertainty: SearchUncertainty3,
    /// Initial order evaluation.
    pub initial: OrderEvaluation3,
    /// Preferred replayed subset among the evaluated orders.
    pub best: OrderEvaluation3,
    /// Accepted moves, including non-improving admissible moves.
    pub accepted_moves: Vec<OrderMove3>,
    /// Final tabu memory after the search stops.
    pub tabu_memory: Vec<OrderMove3>,
    /// Candidate neighbor moves evaluated.
    pub evaluated_moves: usize,
    /// Evaluated tabu candidates rejected because aspiration did not apply.
    pub tabu_rejections: usize,
    /// Accepted-neighbor steps performed.
    pub steps: usize,
    /// Completion status.
    pub status: TabuSearchStatus3,
}

/// Limits for deterministic seeded multistart over 3D item order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct MultistartConfig3 {
    /// First deterministic seed used to generate candidate orders.
    pub seed: u64,
    /// Number of seeded starts to evaluate.
    pub starts: usize,
}

/// Seeded multistart completion status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MultistartStatus3 {
    /// All requested starts were evaluated.
    Complete,
    /// No starts were requested, so no candidate order was evaluated.
    BudgetExhausted,
}

/// One seeded order evaluation.
#[derive(Clone, Debug, PartialEq)]
pub struct SeededOrderEvaluation3 {
    /// Seed used to produce this item order.
    pub seed: u64,
    /// Exact replayed evaluation for the seed order.
    pub evaluation: OrderEvaluation3,
}

/// Report from deterministic seeded multistart order search.
#[derive(Clone, Debug, PartialEq)]
pub struct MultistartReport3 {
    /// Unresolved decisions encountered during this run.
    pub uncertainty: SearchUncertainty3,
    /// Completion status.
    pub status: MultistartStatus3,
    /// Evaluated seed-order candidates.
    pub evaluations: Vec<SeededOrderEvaluation3>,
    /// Preferred replayed subset among the requested starts, when at least one ran.
    pub best: Option<SeededOrderEvaluation3>,
}

/// One deterministic reinsert-unplaced repair move.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ReinsertMove3 {
    /// Item id selected from the current exact replay's unplaced set.
    pub item: ItemId,
    /// Candidate insertion index in the current item order after removing the item.
    pub insert_at: usize,
}

/// Limits for deterministic reinsert-unplaced repair.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReinsertUnplacedConfig3 {
    /// Maximum accepted-improvement passes.
    pub max_passes: usize,
    /// Maximum candidate reinsertions inspected per pass.
    pub max_trials_per_pass: usize,
}

/// Reinsert-unplaced completion status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReinsertUnplacedStatus3 {
    /// The current replay places every item, so no repair remains.
    Complete,
    /// A full repair pass found no improvement and the run recorded no unresolved decisions.
    LocalOptimum,
    /// The neighborhood ended without an accepted move and this run encountered an unresolved decision.
    Undecided,
    /// Repair stopped after reaching `max_passes`.
    PassLimit,
    /// Repair stopped after reaching `max_trials_per_pass` in a pass.
    TrialLimit,
}

/// Report from deterministic reinsert-unplaced repair.
#[derive(Clone, Debug, PartialEq)]
pub struct ReinsertUnplacedReport3 {
    /// Unresolved decisions encountered during this run.
    pub uncertainty: SearchUncertainty3,
    /// Initial order evaluation.
    pub initial: OrderEvaluation3,
    /// Best exact-replayed evaluation found.
    pub best: OrderEvaluation3,
    /// Accepted improving reinsertion moves.
    pub accepted_moves: Vec<ReinsertMove3>,
    /// Candidate reinsertions evaluated.
    pub evaluated_reinsertions: usize,
    /// Number of passes that committed an improvement.
    pub passes: usize,
    /// Completion status.
    pub status: ReinsertUnplacedStatus3,
}

/// One accepted deterministic bin-emptying move.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BinEmptyingMove3 {
    /// Bin whose assignments were removed from the candidate layout.
    pub emptied_bin: BinId,
    /// Item ids moved out of `emptied_bin`.
    pub moved_items: Vec<ItemId>,
}

/// Limits for deterministic multi-bin bin-emptying repair.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BinEmptyingConfig3 {
    /// Maximum accepted-improvement passes.
    pub max_passes: usize,
    /// Maximum source bins inspected per pass.
    pub max_bins_per_pass: usize,
}

/// Bin-emptying completion status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BinEmptyingStatus3 {
    /// The current assignment already uses zero or one bin.
    Complete,
    /// A full source-bin scan found no feasible improvement and the run recorded no unresolved decisions.
    LocalOptimum,
    /// The neighborhood ended without an accepted move and this run encountered an unresolved decision.
    Undecided,
    /// Search stopped after reaching `max_passes`.
    PassLimit,
    /// Search stopped after reaching `max_bins_per_pass` in a pass.
    BinLimit,
}

/// Exact replay result for one multi-bin assignment candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiBinEvaluation3 {
    /// Candidate multi-bin placements.
    pub placements: Vec<MultiBinPlacement3>,
    /// Exact replay of the candidate assignment.
    pub replay: MultiBinVerification3,
}

/// Report from deterministic multi-bin bin-emptying repair.
#[derive(Clone, Debug, PartialEq)]
pub struct BinEmptyingReport3 {
    /// Unresolved decisions encountered during this run.
    pub uncertainty: SearchUncertainty3,
    /// Initial exact multi-bin replay.
    pub initial: MultiBinEvaluation3,
    /// Best exact-replayed assignment found.
    pub best: MultiBinEvaluation3,
    /// Accepted bin-emptying moves.
    pub accepted_moves: Vec<BinEmptyingMove3>,
    /// Source-bin emptying candidates evaluated.
    pub evaluated_bins: usize,
    /// Number of passes that committed an improvement.
    pub passes: usize,
    /// Completion status.
    pub status: BinEmptyingStatus3,
}

/// Runs deterministic local search over item order for fixed-orientation cuboids.
///
/// Each order is packed by a simple exact-candidate corner first-fit proposal.
/// Objective comparison first minimizes unplaced item count, then maximizes
/// exact used volume, then prefers fewer duplicate placements. Moves are
/// generated in swap, insert, and reverse order. The first certified improvement
/// ends the pass. A zero step limit still evaluates the initial order.
pub fn local_search_order_3d(
    bin: &Bin3,
    items: &[Item3],
    config: LocalSearchConfig3,
) -> PackResult<LocalSearchReport3> {
    let mut uncertainty = SearchUncertainty3::default();
    let initial = evaluate_order(bin, items, items, &mut uncertainty)?;
    let mut best = initial.clone();
    let mut current_items = items.to_vec();
    let mut accepted_moves = Vec::new();
    let mut evaluated_moves = 0_usize;

    for step in 0..config.max_steps {
        let mut accepted = None::<(OrderMove3, Vec<Item3>, OrderEvaluation3)>;
        for (inspected, order_move) in order_moves(current_items.len()).enumerate() {
            if inspected >= config.max_neighbors_per_step {
                return Ok(LocalSearchReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    steps: step,
                    evaluated_moves,
                    status: LocalSearchStatus3::NeighborLimit,
                });
            }
            let neighbor_items = apply_order_move(&current_items, &order_move);
            let evaluation = evaluate_order(bin, items, &neighbor_items, &mut uncertainty)?;
            evaluated_moves += 1;
            if evaluation_better(&evaluation, &best, &mut uncertainty) {
                accepted = Some((order_move, neighbor_items, evaluation));
                break;
            }
        }
        match accepted {
            Some((order_move, neighbor_items, evaluation)) => {
                accepted_moves.push(order_move);
                current_items = neighbor_items;
                best = evaluation;
            }
            None => {
                return Ok(LocalSearchReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    steps: step,
                    evaluated_moves,
                    status: if uncertainty == SearchUncertainty3::default() {
                        LocalSearchStatus3::LocalOptimum
                    } else {
                        LocalSearchStatus3::Undecided
                    },
                });
            }
        }
    }

    Ok(LocalSearchReport3 {
        uncertainty,
        initial,
        best,
        accepted_moves,
        steps: config.max_steps,
        evaluated_moves,
        status: LocalSearchStatus3::StepLimit,
    })
}

/// Runs deterministic tabu search over fixed-orientation cuboid order.
///
/// Each neighbor order is converted into exact corner first-fit placements and
/// replayed before ranking. The tabu memory stores accepted order moves for a
/// bounded tenure. A tabu move is admissible only if it improves the best
/// objective observed so far. A truncated scan retains observed improvements
/// in `best` and commits no move from the unfinished step.
pub fn tabu_search_order_3d(
    bin: &Bin3,
    items: &[Item3],
    config: TabuSearchConfig3,
) -> PackResult<TabuSearchReport3> {
    let mut uncertainty = SearchUncertainty3::default();
    let initial = evaluate_order(bin, items, items, &mut uncertainty)?;
    let mut best = initial.clone();
    let mut current_items = items.to_vec();
    let mut accepted_moves = Vec::new();
    let mut tabu_memory = Vec::<OrderMove3>::new();
    let mut evaluated_moves = 0_usize;
    let mut tabu_rejections = 0_usize;

    for step in 0..config.max_steps {
        let mut selected = None::<(OrderMove3, Vec<Item3>, OrderEvaluation3)>;
        for (inspected, order_move) in order_moves(current_items.len()).enumerate() {
            if inspected >= config.max_neighbors_per_step {
                return Ok(TabuSearchReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    tabu_memory,
                    evaluated_moves,
                    tabu_rejections,
                    steps: step,
                    status: TabuSearchStatus3::NeighborLimit,
                });
            }
            let neighbor_items = apply_order_move(&current_items, &order_move);
            let evaluation = evaluate_order(bin, items, &neighbor_items, &mut uncertainty)?;
            evaluated_moves += 1;
            let improves_best = evaluation_better(&evaluation, &best, &mut uncertainty);
            if is_tabu(&tabu_memory, &order_move) && !improves_best {
                tabu_rejections += 1;
                continue;
            }
            if improves_best {
                best = evaluation.clone();
            }
            if selected.as_ref().is_none_or(|(_, _, selected_evaluation)| {
                evaluation_better(&evaluation, selected_evaluation, &mut uncertainty)
            }) {
                selected = Some((order_move, neighbor_items, evaluation));
            }
        }

        let Some((order_move, neighbor_items, _)) = selected else {
            return Ok(TabuSearchReport3 {
                uncertainty,
                initial,
                best,
                accepted_moves,
                tabu_memory,
                evaluated_moves,
                tabu_rejections,
                steps: step,
                status: if uncertainty == SearchUncertainty3::default() {
                    TabuSearchStatus3::LocalOptimum
                } else {
                    TabuSearchStatus3::Undecided
                },
            });
        };

        remember_tabu(&mut tabu_memory, order_move.clone(), config.tabu_tenure);
        accepted_moves.push(order_move);
        current_items = neighbor_items;
    }

    Ok(TabuSearchReport3 {
        uncertainty,
        initial,
        best,
        accepted_moves,
        tabu_memory,
        evaluated_moves,
        tabu_rejections,
        steps: config.max_steps,
        status: TabuSearchStatus3::StepLimit,
    })
}

/// Runs deterministic seeded multistart over fixed-orientation cuboid order.
///
/// Each start shuffles the input item order with a deterministic xorshift
/// generator derived from the wrapping sum of the seed and start index. It proposes placements with
/// the same exact corner first-fit evaluator as [`local_search_order_3d`], and
/// ranks candidates by replayed objective values. The report retains every evaluation. A request for zero starts skips input admission.
pub fn multistart_order_3d(
    bin: &Bin3,
    items: &[Item3],
    config: MultistartConfig3,
) -> PackResult<MultistartReport3> {
    let mut uncertainty = SearchUncertainty3::default();
    if config.starts == 0 {
        return Ok(MultistartReport3 {
            uncertainty,
            status: MultistartStatus3::BudgetExhausted,
            evaluations: Vec::new(),
            best: None,
        });
    }

    let mut evaluations = Vec::new();
    let mut best = None::<SeededOrderEvaluation3>;
    for start in 0..config.starts {
        let seed = config.seed.wrapping_add(start as u64);
        let ordered_items = shuffled_order(items, seed);
        let evaluation = evaluate_order(bin, items, &ordered_items, &mut uncertainty)?;
        let seeded = SeededOrderEvaluation3 { seed, evaluation };
        if best.as_ref().is_none_or(|current| {
            evaluation_better(&seeded.evaluation, &current.evaluation, &mut uncertainty)
        }) {
            best = Some(seeded.clone());
        }
        evaluations.push(seeded);
    }

    Ok(MultistartReport3 {
        uncertainty,
        status: MultistartStatus3::Complete,
        evaluations,
        best,
    })
}

/// Tries to repair a one-bin 3D order by reinserting currently unplaced items.
///
/// This is a deterministic proposal stage for the common packing repair move
/// "take an unplaced item and try it earlier/later in the construction order."
/// A reinsertion is accepted only after rebuilding placements and comparing
/// exact replay reports.
pub fn reinsert_unplaced_order_3d(
    bin: &Bin3,
    items: &[Item3],
    config: ReinsertUnplacedConfig3,
) -> PackResult<ReinsertUnplacedReport3> {
    let mut uncertainty = SearchUncertainty3::default();
    let initial = evaluate_order(bin, items, items, &mut uncertainty)?;
    let mut best = initial.clone();
    let mut current = initial.clone();
    let mut current_items = items.to_vec();
    let mut accepted_moves = Vec::new();
    let mut evaluated_reinsertions = 0_usize;

    if current.replay.unplaced.is_empty() {
        return Ok(ReinsertUnplacedReport3 {
            uncertainty,
            initial,
            best,
            accepted_moves,
            evaluated_reinsertions,
            passes: 0,
            status: ReinsertUnplacedStatus3::Complete,
        });
    }

    for pass in 0..config.max_passes {
        let mut accepted = None::<(ReinsertMove3, Vec<Item3>, OrderEvaluation3)>;
        let mut pass_trials = 0_usize;
        let unplaced = current.replay.unplaced.clone();

        'moves: for item_id in unplaced {
            let Some(item) = items.iter().find(|item| item.id == item_id).cloned() else {
                continue;
            };
            let without_item = current_items
                .iter()
                .filter(|candidate| candidate.id != item_id)
                .cloned()
                .collect::<Vec<_>>();
            for insert_at in 0..=without_item.len() {
                if pass_trials >= config.max_trials_per_pass {
                    return Ok(ReinsertUnplacedReport3 {
                        uncertainty,
                        initial,
                        best,
                        accepted_moves,
                        evaluated_reinsertions,
                        passes: pass,
                        status: ReinsertUnplacedStatus3::TrialLimit,
                    });
                }
                let mut repaired = without_item.clone();
                repaired.insert(insert_at, item.clone());
                let evaluation = evaluate_order(bin, items, &repaired, &mut uncertainty)?;
                pass_trials += 1;
                evaluated_reinsertions += 1;
                if evaluation_better(&evaluation, &best, &mut uncertainty) {
                    accepted = Some((
                        ReinsertMove3 {
                            item: item_id.clone(),
                            insert_at,
                        },
                        repaired,
                        evaluation,
                    ));
                    break 'moves;
                }
            }
        }

        match accepted {
            Some((repair_move, repaired, evaluation)) => {
                accepted_moves.push(repair_move);
                current_items = repaired;
                current = evaluation.clone();
                best = evaluation;
                if best.replay.unplaced.is_empty() {
                    return Ok(ReinsertUnplacedReport3 {
                        uncertainty,
                        initial,
                        best,
                        accepted_moves,
                        evaluated_reinsertions,
                        passes: pass + 1,
                        status: ReinsertUnplacedStatus3::Complete,
                    });
                }
            }
            None => {
                return Ok(ReinsertUnplacedReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    evaluated_reinsertions,
                    passes: pass,
                    status: if uncertainty == SearchUncertainty3::default() {
                        ReinsertUnplacedStatus3::LocalOptimum
                    } else {
                        ReinsertUnplacedStatus3::Undecided
                    },
                });
            }
        }
    }

    Ok(ReinsertUnplacedReport3 {
        uncertainty,
        initial,
        best,
        accepted_moves,
        evaluated_reinsertions,
        passes: config.max_passes,
        status: ReinsertUnplacedStatus3::PassLimit,
    })
}

/// Tries to reduce a multi-bin assignment by emptying used bins.
///
/// A bin-emptying move removes every placement assigned to one source bin and
/// tries to reinsert those items into the remaining bins using the same exact
/// face-induced corner candidates as the one-bin order search. This is a repair
/// proposal. [`verify_multi_bin_packing_3d`] must certify the candidate as
/// feasible before ranking by bin count, cost, assignment accounting and used
/// volume. The initial assignment is returned with its own replay status if
/// no improvement is accepted. A zero- or one-bin initial assignment already
/// meets the bin-count stopping condition.
pub fn empty_bins_3d(
    bins: &[BinInstance3],
    items: &[Item3],
    placements: &[MultiBinPlacement3],
    config: BinEmptyingConfig3,
) -> PackResult<BinEmptyingReport3> {
    let mut uncertainty = SearchUncertainty3::default();
    let initial = evaluate_multi_bin(bins, items, placements)?;
    let mut best = initial.clone();
    let mut current = initial.clone();
    let mut accepted_moves = Vec::new();
    let mut evaluated_bins = 0_usize;

    if current.replay.objective.used_bins <= 1 {
        return Ok(BinEmptyingReport3 {
            uncertainty,
            initial,
            best,
            accepted_moves,
            evaluated_bins,
            passes: 0,
            status: BinEmptyingStatus3::Complete,
        });
    }

    for pass in 0..config.max_passes {
        let mut accepted = None::<(BinEmptyingMove3, MultiBinEvaluation3)>;
        for (inspected_this_pass, source_bin) in
            used_bin_order(&current.placements).into_iter().enumerate()
        {
            if inspected_this_pass >= config.max_bins_per_pass {
                return Ok(BinEmptyingReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    evaluated_bins,
                    passes: pass,
                    status: BinEmptyingStatus3::BinLimit,
                });
            }
            evaluated_bins += 1;
            let Some((repair_move, evaluation)) = try_empty_bin(
                bins,
                items,
                &current.placements,
                &source_bin,
                &mut uncertainty,
            )?
            else {
                continue;
            };
            if evaluation.replay.status == crate::FeasibilityStatus::Unknown {
                uncertainty.relocation_replays += 1;
            }
            if evaluation.replay.status == crate::FeasibilityStatus::Feasible
                && multi_evaluation_better(&evaluation, &best, &mut uncertainty)
            {
                accepted = Some((repair_move, evaluation));
                break;
            }
        }

        match accepted {
            Some((repair_move, evaluation)) => {
                accepted_moves.push(repair_move);
                current = evaluation.clone();
                best = evaluation;
                if best.replay.objective.used_bins <= 1 {
                    return Ok(BinEmptyingReport3 {
                        uncertainty,
                        initial,
                        best,
                        accepted_moves,
                        evaluated_bins,
                        passes: pass + 1,
                        status: BinEmptyingStatus3::Complete,
                    });
                }
            }
            None => {
                return Ok(BinEmptyingReport3 {
                    uncertainty,
                    initial,
                    best,
                    accepted_moves,
                    evaluated_bins,
                    passes: pass,
                    status: if uncertainty == SearchUncertainty3::default() {
                        BinEmptyingStatus3::LocalOptimum
                    } else {
                        BinEmptyingStatus3::Undecided
                    },
                });
            }
        }
    }

    Ok(BinEmptyingReport3 {
        uncertainty,
        initial,
        best,
        accepted_moves,
        evaluated_bins,
        passes: config.max_passes,
        status: BinEmptyingStatus3::PassLimit,
    })
}

/// Pack one permutation at its first certified sites. Preserve omitted-item evidence and replay the emitted subset.
fn evaluate_order(
    bin: &Bin3,
    all_items: &[Item3],
    ordered_items: &[Item3],
    uncertainty: &mut SearchUncertainty3,
) -> PackResult<OrderEvaluation3> {
    let mut occupied = Vec::<(&Item3, Placement3)>::new();
    let mut undecided_fit_items = Vec::new();
    for item in ordered_items {
        let before = uncertainty.candidate_fits;
        let placed = occupied.iter().map(|(i, p)| (&i.size, p.coordinates()));
        if let Some(point) =
            sites::first_fit(bin, &item.size, placed, &mut uncertainty.candidate_fits)
        {
            occupied.push((
                item,
                Placement3 {
                    item: item.id.clone(),
                    x: point.x,
                    y: point.y,
                    z: point.z,
                },
            ));
        } else if uncertainty.candidate_fits > before {
            undecided_fit_items.push(item.id.clone());
        }
    }
    let placements: Vec<_> = occupied.into_iter().map(|(_, p)| p).collect();
    let replay = verify_packing_3d(bin, all_items, &placements)?;
    Ok(OrderEvaluation3 {
        order: ordered_items.iter().map(|i| i.id.clone()).collect(),
        placements,
        undecided_fit_items,
        replay,
    })
}

/// Replay every assignment, retaining the supplied order and the complete accounting result.
fn evaluate_multi_bin(
    bins: &[BinInstance3],
    items: &[Item3],
    placements: &[MultiBinPlacement3],
) -> PackResult<MultiBinEvaluation3> {
    let replay = verify_multi_bin_packing_3d(bins, items, placements)?;
    Ok(MultiBinEvaluation3 {
        placements: placements.to_vec(),
        replay,
    })
}

/// List each used bin at its first occurrence in placement order.
fn used_bin_order(placements: &[MultiBinPlacement3]) -> Vec<BinId> {
    let mut bins = Vec::<BinId>::new();
    for placement in placements {
        if !bins.iter().any(|bin| bin == &placement.bin) {
            bins.push(placement.bin.clone());
        }
    }
    bins
}

/// Try all assignments from one source in order against other bins in declaration order. Discard the partial relocation if any item cannot be placed.
fn try_empty_bin(
    bins: &[BinInstance3],
    items: &[Item3],
    placements: &[MultiBinPlacement3],
    source_bin: &BinId,
    uncertainty: &mut SearchUncertainty3,
) -> PackResult<Option<(BinEmptyingMove3, MultiBinEvaluation3)>> {
    let mut candidate = placements
        .iter()
        .filter(|placement| &placement.bin != source_bin)
        .cloned()
        .collect::<Vec<_>>();
    let moved = placements
        .iter()
        .filter(|placement| &placement.bin == source_bin)
        .cloned()
        .collect::<Vec<_>>();
    let moved_items = moved
        .iter()
        .map(|placement| placement.item.clone())
        .collect::<Vec<_>>();

    for placement in moved {
        let item = items
            .iter()
            .find(|item| item.id == placement.item)
            .ok_or(crate::PackError::MissingItem)?;
        let mut placed = false;
        for bin in bins.iter().filter(|bin| &bin.id != source_bin) {
            let target_placements = candidate
                .iter()
                .filter(|candidate| candidate.bin == bin.id)
                .map(|p| {
                    let i = items
                        .iter()
                        .find(|i| i.id == p.item)
                        .ok_or(crate::PackError::MissingItem)?;
                    Ok((&i.size, [&p.x, &p.y, &p.z]))
                })
                .collect::<PackResult<Vec<_>>>()?;
            if let Some(point) = sites::first_fit(
                &bin.bin,
                &item.size,
                target_placements.iter().copied(),
                &mut uncertainty.candidate_fits,
            ) {
                candidate.push(MultiBinPlacement3 {
                    bin: bin.id.clone(),
                    item: item.id.clone(),
                    x: point.x,
                    y: point.y,
                    z: point.z,
                });
                placed = true;
                break;
            }
        }
        if !placed {
            return Ok(None);
        }
    }

    let evaluation = evaluate_multi_bin(bins, items, &candidate)?;
    Ok(Some((
        BinEmptyingMove3 {
            emptied_bin: source_bin.clone(),
            moved_items,
        },
        evaluation,
    )))
}

/// Yield swaps, ordered insertions and inclusive reversals in index order, allocating no move list.
fn order_moves(len: usize) -> impl Iterator<Item = OrderMove3> {
    let swaps = (0..len)
        .flat_map(move |left| (left + 1..len).map(move |right| OrderMove3::Swap { left, right }));
    let inserts = (0..len).flat_map(move |from| {
        (0..len)
            .filter(move |&to| from != to)
            .map(move |to| OrderMove3::Insert { from, to })
    });
    let reverses = (0..len)
        .flat_map(move |start| (start + 1..len).map(move |end| OrderMove3::Reverse { start, end }));
    swaps.chain(inserts).chain(reverses)
}

/// Clone the order, then apply a move generated from indices of that same permutation.
fn apply_order_move(items: &[Item3], order_move: &OrderMove3) -> Vec<Item3> {
    let mut moved = items.to_vec();
    match *order_move {
        OrderMove3::Swap { left, right } => moved.swap(left, right),
        OrderMove3::Insert { from, to } => {
            let item = moved.remove(from);
            moved.insert(to, item);
        }
        OrderMove3::Reverse { start, end } => moved[start..=end].reverse(),
    }
    moved
}

/// Match the move descriptor against retained accepted moves, including its indices.
fn is_tabu(tabu_memory: &[OrderMove3], order_move: &OrderMove3) -> bool {
    tabu_memory.iter().any(|tabu| tabu == order_move)
}

/// Append an accepted descriptor and expire the oldest when the tenure is exceeded.
fn remember_tabu(tabu_memory: &mut Vec<OrderMove3>, order_move: OrderMove3, tabu_tenure: usize) {
    if tabu_tenure == 0 {
        tabu_memory.clear();
        return;
    }
    tabu_memory.push(order_move);
    if tabu_memory.len() > tabu_tenure {
        tabu_memory.remove(0);
    }
}

/// Shuffle a cloned inventory backwards using one 64-bit draw per exchange. A fixed nonzero state substitutes for seed zero.
fn shuffled_order(items: &[Item3], seed: u64) -> Vec<Item3> {
    let mut ordered = items.to_vec();
    let mut state = if seed == 0 {
        0x9e37_79b9_7f4a_7c15
    } else {
        seed
    };
    for index in (1..ordered.len()).rev() {
        let next = next_seed(&mut state);
        let swap_with = (next % (index as u64 + 1)) as usize;
        ordered.swap(index, swap_with);
    }
    ordered
}

/// Advance the xorshift64 state with left 13, right 7 and left 17, returning the new word.
fn next_seed(state: &mut u64) -> u64 {
    let mut value = *state;
    value ^= value << 13;
    value ^= value >> 7;
    value ^= value << 17;
    *state = value;
    value
}

/// Prefer fewer omissions, then larger used volume, then fewer duplicate placements after a certified volume tie.
fn evaluation_better(
    candidate: &OrderEvaluation3,
    current: &OrderEvaluation3,
    uncertainty: &mut SearchUncertainty3,
) -> bool {
    let a = &candidate.replay.objective;
    let b = &current.replay.objective;
    if a.unplaced_items != b.unplaced_items {
        return a.unplaced_items < b.unplaced_items;
    }
    match uncertainty.compare(&a.used_volume, &b.used_volume) {
        Some(std::cmp::Ordering::Greater) => true,
        Some(std::cmp::Ordering::Equal) => a.duplicate_placements < b.duplicate_placements,
        _ => false,
    }
}

/// Rank an admitted relocation by bin count, total cost, omissions, duplicates and used volume in that order.
fn multi_evaluation_better(
    candidate: &MultiBinEvaluation3,
    current: &MultiBinEvaluation3,
    uncertainty: &mut SearchUncertainty3,
) -> bool {
    let a = &candidate.replay.objective;
    let b = &current.replay.objective;
    if a.used_bins != b.used_bins {
        return a.used_bins < b.used_bins;
    }
    match uncertainty.compare(&a.total_cost, &b.total_cost) {
        Some(std::cmp::Ordering::Less) => return true,
        Some(std::cmp::Ordering::Equal) => {}
        _ => return false,
    }
    if a.unplaced_items != b.unplaced_items {
        return a.unplaced_items < b.unplaced_items;
    }
    if a.duplicate_assignments != b.duplicate_assignments {
        return a.duplicate_assignments < b.duplicate_assignments;
    }
    uncertainty.compare(&a.used_volume, &b.used_volume) == Some(std::cmp::Ordering::Greater)
}

/// Exercise the indices emitted by the deterministic move schedule.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::AxisBox3;

    /// Both insertion directions reach the requested final index and a forward adjacent move changes the order.
    #[test]
    fn insert_moves_reach_their_final_indices() {
        let items = ["a", "b", "c"].map(|name| Item3 {
            id: ItemId::new(name).unwrap(),
            size: AxisBox3::new(1.into(), 1.into(), 1.into()).unwrap(),
        });
        let moves: Vec<_> = order_moves(3).collect();
        assert_eq!(moves.len(), 12);
        for (from, to, expected) in [
            (0, 1, ["b", "a", "c"]),
            (0, 2, ["b", "c", "a"]),
            (2, 0, ["c", "a", "b"]),
        ] {
            let m = OrderMove3::Insert { from, to };
            assert!(moves.contains(&m));
            let result = apply_order_move(&items, &m);
            assert_eq!(
                result.iter().map(|i| i.id.as_str()).collect::<Vec<_>>(),
                expected
            );
        }
    }
}
