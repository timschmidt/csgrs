//! Candidate, population, archive, and proposal-policy carriers.
//!
//! Local search is still proposal generation: a neighbor can be evaluated
//! quickly, but promotion depends on exact/certified fitness and replay status.
//! The hill-climb helper uses deterministic first/best improvement, while exact
//! evidence—not primitive-float surrogate scores—ranks candidates. Selection
//! and variation operators preserve exact genes and return reportable
//! unsupported/unknown states instead of treating hidden random floats as
//! proof. The README collects the underlying search references.

use hyperreal::Real;

use crate::{
    CandidateId, CandidateReportMismatch, FitnessComparison, FitnessDirection, FitnessReport,
    FitnessValue, ParetoRelation,
};

/// Exact replay status for a proposed candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReplayStatus {
    /// Domain replay accepted the candidate.
    Accepted,
    /// Domain replay rejected the candidate.
    Rejected,
    /// Replay has not certified a decision.
    Unknown,
}

/// Ordered exact-valued coordinates. Their units and admissible values belong to the evaluator.
#[derive(Clone, Debug, PartialEq)]
pub struct Genome {
    /// Coordinates indexed from zero by variation operators. An empty genome has no hill-climb neighbors.
    pub genes: Vec<Real>,
}

/// Candidate and reproducible proposal state.
#[derive(Clone, Debug, PartialEq)]
pub struct Candidate {
    /// Identity the evaluator must return with this proposal’s fitness.
    pub id: CandidateId,
    /// Coordinates passed to the evaluator for this proposal.
    pub genome: Genome,
    /// Caller-supplied seed carried through mutation and hill climbing. Crossover preserves the prefix parent’s seed.
    pub proposal_seed: u64,
}

/// Candidate population.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Population {
    /// Proposals in insertion order. Duplicate IDs or genomes are permitted.
    pub candidates: Vec<Candidate>,
}

/// Description of a selection rule. The tournament caller supplies the actual index sequence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SelectionPolicy {
    /// Deterministic best-by-exact-fitness selection.
    ExactBest,
    /// Tournament proposal policy.
    Tournament {
        /// Requested number of entries in a proposed tournament.
        size: usize,
    },
}

/// Mutation policy carrier.
#[derive(Clone, Debug, PartialEq)]
pub enum MutationPolicy {
    /// Add an exact delta to one gene.
    ExactDelta {
        /// Zero-based coordinate to mutate.
        gene: usize,
        /// Signed exact increment to add to the selected gene.
        delta: Box<Real>,
    },
    /// External stochastic proposal.
    StochasticProposal {
        /// Caller-supplied identifier for the external proposal rule.
        name: String,
    },
}

/// Crossover policy carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CrossoverPolicy {
    /// One-point crossover proposal.
    OnePoint {
        /// First coordinate of the suffix exchanged between equal-length parents.
        index: usize,
    },
    /// No crossover.
    None,
}

/// Result of exact/certified selection.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SelectionError {
    /// Candidate and report slices had different lengths.
    CandidateReportCountMismatch,
    /// The selection set was empty.
    EmptyPopulation,
    /// A fitness report did not name the candidate at the same aligned index.
    CandidateReportIdMismatch {
        /// Misaligned index.
        index: usize,
    },
    /// A tournament index was outside the candidate slice.
    TournamentIndexOutOfBounds {
        /// Bad index.
        index: usize,
        /// Candidate count.
        candidate_count: usize,
    },
    /// No candidate in the selection set had accepted replay evidence.
    NoAcceptedReplay,
    /// An interval under consideration has a lower endpoint above its upper endpoint.
    InvalidIntervalBounds,
    /// The endpoint order of a sole interval or the ranking of two reports was unresolved.
    UnknownComparison,
}

/// Report from a deterministic selection helper.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectionReport {
    /// Selected candidate.
    pub candidate: Candidate,
    /// Selected candidate fitness.
    pub fitness: FitnessReport,
    /// Number of visited indices, including repeated tournament entries and skipped replays.
    pub inspected: usize,
}

/// Result of exact variation operators.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum VariationError {
    /// The requested gene index did not exist.
    GeneIndexOutOfBounds {
        /// Bad index.
        index: usize,
        /// Genome length.
        len: usize,
    },
    /// Parent genomes had different arity.
    GenomeLengthMismatch {
        /// First parent length.
        left: usize,
        /// Second parent length.
        right: usize,
    },
    /// The crossover point was outside `0..=len`.
    CrossoverIndexOutOfBounds {
        /// Bad index.
        index: usize,
        /// Genome length.
        len: usize,
    },
}

/// Exact structural diversity relation between two genomes.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DiversityRelation {
    /// Genomes are exactly equal term-for-term.
    Identical,
    /// Matching lengths with at least one pair of structurally unequal scalar representations.
    Distinct,
    /// Genomes have different arity, so equality is not a same-shape diversity metric.
    ShapeMismatch {
        /// First genome length.
        left: usize,
        /// Second genome length.
        right: usize,
    },
}

/// Pairwise structural genome counts for one population. The four pair counts
/// can reach `n * (n - 1) / 2` for `n` candidates, which fits in `u128` on
/// all supported index widths.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DiversityReport {
    /// Number of candidates inspected.
    pub candidate_count: usize,
    /// Number of pairwise comparisons.
    pub pair_count: u128,
    /// Pairs that are exactly identical.
    pub identical_pairs: u128,
    /// Equal-length pairs where structural comparison failed to establish identity.
    pub distinct_pairs: u128,
    /// Pairs with incompatible genome lengths.
    pub shape_mismatch_pairs: u128,
}

impl DiversityReport {
    /// Count a visited unordered pair in the total and exactly one structural category.
    fn record_pair(&mut self, relation: DiversityRelation) {
        self.pair_count += 1;
        match relation {
            DiversityRelation::Identical => self.identical_pairs += 1,
            DiversityRelation::Distinct => self.distinct_pairs += 1,
            DiversityRelation::ShapeMismatch { .. } => self.shape_mismatch_pairs += 1,
        }
    }
}

/// Simulated annealing proposal schedule.
#[derive(Clone, Debug, PartialEq)]
pub struct SimulatedAnnealingPolicy {
    /// Initial exact temperature surrogate.
    pub initial_temperature: Real,
    /// Cooling ratio as an exact scalar.
    pub cooling_ratio: Real,
}

/// Report-bearing simulated-annealing acceptance decision.
///
/// Better exact/certified neighbors are accepted deterministically. Worse
/// neighbors require evaluating an exponential acceptance probability, which is
/// a proposal-stage computation unless a caller supplies an exact/certified
/// probabilistic comparison. Exact promotion remains separate from stochastic
/// acceptance.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AnnealingAcceptance {
    /// Neighbor is exactly better and can be accepted.
    AcceptImprovement,
    /// Neighbor ties exactly and can be accepted as a plateau move.
    AcceptEqual,
    /// Neighbor is worse; a named probabilistic proposal stage is required.
    RequiresProbabilisticProposal,
    /// Neighbor replay did not certify acceptance.
    RejectUncertifiedReplay,
    /// Fitness comparison was unknown or unsupported.
    UnknownComparison,
    /// Temperature or cooling schedule ordering could not be certified.
    UnknownSchedule,
    /// Temperature or cooling data is outside the exact supported domain.
    InvalidSchedule,
}

/// Hill-climbing proposal policy.
#[derive(Clone, Debug, PartialEq)]
pub struct HillClimbPolicy {
    /// Signed increment used in both directions. Zero yields only the current genome.
    pub step: Real,
    /// Maximum number of neighborhood scans. Each can evaluate several proposals.
    pub max_steps: usize,
    /// Improvement scan strategy.
    pub strategy: HillClimbStrategy,
    /// Whether exact ties may be accepted as plateau moves.
    pub accept_equal_plateau: bool,
    /// Number of previous genomes excluded in addition to the current genome.
    /// Zero permits revisiting any earlier, structurally different genome.
    pub tabu_memory: usize,
}

/// Deterministic hill-climb scan strategy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HillClimbStrategy {
    /// Accept the first exact improvement in deterministic neighbor order.
    FirstImprovement,
    /// Evaluate all one-step neighbors and accept the best exact improvement.
    BestImprovement,
}

/// Reason a hill-climb run stopped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HillClimbStopReason {
    /// No eligible neighbor was selected under the replay, comparison, plateau and history rules.
    LocalOptimum,
    /// Reversed bounds blocked the initial evaluation or a required interval comparison.
    InvalidIntervalBounds,
    /// Accepted replay evidence left the initial bounds or an order needed for the scan undecided.
    /// The incumbent and the history contain only previously accepted moves.
    UnknownComparison,
    /// The configured number of neighborhood scans was used.
    BudgetExhausted,
    /// The initial candidate did not replay as accepted.
    InitialReplayRejected,
    /// The initial fitness could not participate in exact total comparison.
    InitialFitnessUnsupported,
}

/// Report from deterministic exact hill climbing.
#[derive(Clone, Debug, PartialEq)]
pub struct HillClimbReport {
    /// Starting candidate.
    pub initial: Candidate,
    /// Final candidate after accepted moves.
    pub final_candidate: Candidate,
    /// Final fitness report.
    pub final_fitness: FitnessReport,
    /// Stopping reason.
    pub reason: HillClimbStopReason,
    /// Number of evaluator calls, including the initial candidate.
    pub evaluations: usize,
    /// Number of accepted moves.
    pub accepted_steps: usize,
    /// Reports in acceptance order, starting with the initial evaluation only
    /// if its replay was accepted. This records replay even if the starting fitness
    /// blocks the search. A refused initial replay leaves this empty.
    pub accepted_reports: Vec<FitnessReport>,
}

/// Insertion-ordered archive of reports with accepted replay. Pareto pruning runs
/// only through `insert_non_dominated`; equal and incomparable reports can coexist.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Archive {
    /// Accepted reports in insertion order after any explicit Pareto pruning.
    reports: Vec<FitnessReport>,
}

impl Population {
    /// Adds a candidate to the population.
    pub fn push(&mut self, candidate: Candidate) {
        self.candidates.push(candidate);
    }
}

impl HillClimbPolicy {
    /// Builds a first-improvement hill-climb policy with no plateau or tabu memory.
    pub fn first_improvement(step: Real, max_steps: usize) -> Self {
        Self {
            step,
            max_steps,
            strategy: HillClimbStrategy::FirstImprovement,
            accept_equal_plateau: false,
            tabu_memory: 0,
        }
    }

    /// Builds a best-improvement hill-climb policy with no plateau or tabu memory.
    pub fn best_improvement(step: Real, max_steps: usize) -> Self {
        Self {
            step,
            max_steps,
            strategy: HillClimbStrategy::BestImprovement,
            accept_equal_plateau: false,
            tabu_memory: 0,
        }
    }
}

/// Runs deterministic exact hill climbing over one-step genome neighbors.
///
/// Each iteration proposes `gene - step` and `gene + step` for every gene in
/// order. A neighbor can replace the current candidate only when the evaluator
/// returns [`ReplayStatus::Accepted`] and the exact fitness comparison reports
/// an improvement, or an exact tie when plateau moves are enabled. Unknown,
/// overlapping interval, rejected, or lossy-surrogate-only evidence never
/// becomes an implicit improvement. A best-improvement scan must also establish
/// that every other replay-accepted, non-tabu neighbor is no better than the
/// selected move. A still-unresolved order stops the scan with its incumbent.
/// A first-improvement scan may continue past an undecided neighbor to a
/// certified move. The evaluator owns the replay evidence. A mismatched
/// candidate ID terminates the call with [`CandidateReportMismatch`].
///
/// The initial evaluation runs even with zero scans. After replay acceptance,
/// a reversed initial interval stops with [`HillClimbStopReason::InvalidIntervalBounds`]
/// and unresolved bounds stop with [`HillClimbStopReason::UnknownComparison`].
/// First improvement can skip a malformed interval to take a certified move.
/// Best improvement needs every eligible interval to have valid bounds.
///
/// Each scan visits at most
/// two neighbors per gene. First improvement builds genomes on demand. Best
/// improvement materializes the neighborhood and retains unresolved fitness
/// values until it can check the final choice. The step limit does not bound
/// time or memory inside the evaluator.
pub fn hill_climb_exact<F>(
    initial: Candidate,
    policy: &HillClimbPolicy,
    direction: FitnessDirection,
    mut evaluate: F,
) -> Result<HillClimbReport, CandidateReportMismatch>
where
    F: FnMut(&Candidate) -> FitnessReport,
{
    let initial_report = evaluate(&initial);
    initial_report.check_candidate(&initial.id)?;
    if initial_report.replay != ReplayStatus::Accepted {
        return Ok(HillClimbReport {
            initial: initial.clone(),
            final_candidate: initial,
            final_fitness: initial_report,
            reason: HillClimbStopReason::InitialReplayRejected,
            evaluations: 1,
            accepted_steps: 0,
            accepted_reports: Vec::new(),
        });
    }
    if let Some(reason) = initial_fitness_blocker(&initial_report.value) {
        return Ok(HillClimbReport {
            initial: initial.clone(),
            final_candidate: initial,
            final_fitness: initial_report.clone(),
            reason,
            evaluations: 1,
            accepted_steps: 0,
            accepted_reports: vec![initial_report],
        });
    }

    let mut current = initial.clone();
    let mut current_report = initial_report;
    let mut accepted_reports = vec![current_report.clone()];
    let mut recent = vec![current.genome.clone()];
    let mut evaluations = 1_usize;
    let mut accepted_steps = 0_usize;

    let mut reason = HillClimbStopReason::BudgetExhausted;
    for _ in 0..policy.max_steps {
        let mut selected: Option<(Candidate, FitnessReport)> = None;
        let mut saw_unknown = false;
        let mut invalid_bounds = false;
        let mut unresolved = Vec::new();
        let mut inspect = |neighbor: Candidate| -> Result<bool, CandidateReportMismatch> {
            if recent_contains(&recent, &neighbor.genome) {
                return Ok(false);
            }
            let report = evaluate(&neighbor);
            evaluations += 1;
            report.check_candidate(&neighbor.id)?;
            if report.replay != ReplayStatus::Accepted {
                return Ok(false);
            }
            let Ok(order) = report.value.checked_order(&current_report.value, direction) else {
                invalid_bounds = true;
                return Ok(false);
            };
            match order {
                FitnessComparison::Unknown => {
                    saw_unknown = true;
                    if policy.strategy == HillClimbStrategy::BestImprovement {
                        unresolved.push(report.value);
                    }
                    return Ok(false);
                }
                FitnessComparison::Equal if !policy.accept_equal_plateau => return Ok(false),
                FitnessComparison::Worse => return Ok(false),
                FitnessComparison::Better | FitnessComparison::Equal => {}
            }
            if let Some((_, leader)) = &selected {
                match report.value.compare_total(&leader.value, direction) {
                    FitnessComparison::Equal | FitnessComparison::Worse => return Ok(false),
                    FitnessComparison::Unknown => {
                        unresolved.push(report.value);
                        return Ok(false);
                    }
                    FitnessComparison::Better => {}
                }
            }
            selected = Some((neighbor, report));
            Ok(true)
        };
        match policy.strategy {
            HillClimbStrategy::FirstImprovement => {
                for neighbor in first_step_neighbors(&current, &policy.step) {
                    if inspect(neighbor)? {
                        break;
                    }
                }
            }
            HillClimbStrategy::BestImprovement => {
                for neighbor in one_step_neighbors(&current, &policy.step) {
                    inspect(neighbor)?;
                }
            }
        }

        if invalid_bounds
            && (selected.is_none() || policy.strategy == HillClimbStrategy::BestImprovement)
        {
            reason = HillClimbStopReason::InvalidIntervalBounds;
            break;
        }
        let Some((candidate, report)) = selected else {
            reason = if saw_unknown {
                HillClimbStopReason::UnknownComparison
            } else {
                HillClimbStopReason::LocalOptimum
            };
            break;
        };
        // A later leader can strictly separate intervals that overlapped earlier.
        if unresolved.iter().any(|value| {
            !matches!(
                value.compare_total(&report.value, direction),
                FitnessComparison::Worse | FitnessComparison::Equal
            )
        }) {
            reason = HillClimbStopReason::UnknownComparison;
            break;
        }
        current = candidate;
        current_report = report;
        accepted_steps += 1;
        accepted_reports.push(current_report.clone());
        recent.push(current.genome.clone());
        if recent.len() > policy.tabu_memory.saturating_add(1) {
            recent.remove(0);
        }
    }

    Ok(HillClimbReport {
        initial,
        final_candidate: current,
        final_fitness: current_report,
        reason,
        evaluations,
        accepted_steps,
        accepted_reports,
    })
}

/// Classifies one simulated-annealing neighbor acceptance decision.
///
/// The schedule must certify a positive temperature and a cooling ratio in (0, 1].
/// The caller supplies the incumbent fitness. Only the neighbor’s replay status is checked.
/// This helper deliberately does not approximate `exp(-delta / T)` with a
/// primitive float. Exact improvements and ties are accepted immediately;
/// worse accepted-replay neighbors return
/// [`AnnealingAcceptance::RequiresProbabilisticProposal`] so a caller can route
/// the stochastic draw through a seeded, report-bearing proposal stage.
pub fn classify_simulated_annealing_neighbor(
    current: &FitnessReport,
    neighbor: &FitnessReport,
    policy: &SimulatedAnnealingPolicy,
    direction: FitnessDirection,
) -> AnnealingAcceptance {
    let schedule_checks = [
        crate::predicate::positive(&policy.initial_temperature),
        crate::predicate::positive(&policy.cooling_ratio),
        crate::predicate::leq(&policy.cooling_ratio, &Real::one()),
    ];
    if schedule_checks.contains(&Some(false)) {
        return AnnealingAcceptance::InvalidSchedule;
    }
    if schedule_checks.contains(&None) {
        return AnnealingAcceptance::UnknownSchedule;
    }
    if neighbor.replay != ReplayStatus::Accepted {
        return AnnealingAcceptance::RejectUncertifiedReplay;
    }
    match neighbor.value.compare_total(&current.value, direction) {
        FitnessComparison::Better => AnnealingAcceptance::AcceptImprovement,
        FitnessComparison::Equal => AnnealingAcceptance::AcceptEqual,
        FitnessComparison::Worse => AnnealingAcceptance::RequiresProbabilisticProposal,
        FitnessComparison::Unknown => AnnealingAcceptance::UnknownComparison,
    }
}

/// Selects the exact best accepted candidate from aligned candidates/reports.
///
/// Rejected and unknown replay reports are ignored. Ties keep the first
/// candidate in source order so replay is deterministic. Any unknown
/// comparison between accepted candidates is returned as an explicit error.
/// Even a sole accepted interval requires certified endpoint order. Reversed
/// bounds return [`SelectionError::InvalidIntervalBounds`] and undecided
/// bounds return [`SelectionError::UnknownComparison`].
pub fn select_exact_best(
    candidates: &[Candidate],
    reports: &[FitnessReport],
    direction: FitnessDirection,
) -> Result<SelectionReport, SelectionError> {
    select_best_from_indices(candidates, reports, 0..candidates.len(), direction)
}

/// Selects the exact best accepted candidate from explicit tournament indices.
///
/// The caller owns randomness and can store/replay the chosen indices. This
/// helper only performs exact ranking and replay gating; it does not sample
/// hidden random bits. Repeated indices count separately, and only visited IDs are checked.
/// An empty schedule on a nonempty population returns `NoAcceptedReplay`.
/// Interval admission follows [`select_exact_best`] even for one accepted visit.
pub fn select_tournament_by_indices(
    candidates: &[Candidate],
    reports: &[FitnessReport],
    indices: &[usize],
    direction: FitnessDirection,
) -> Result<SelectionReport, SelectionError> {
    select_best_from_indices(candidates, reports, indices.iter().copied(), direction)
}

/// Clone the genome, add the signed delta at the given index, and assign the child ID. An absent index is an error.
pub fn mutate_exact_delta(
    candidate: &Candidate,
    gene: usize,
    delta: Real,
    child_id: CandidateId,
) -> Result<Candidate, VariationError> {
    if gene >= candidate.genome.genes.len() {
        return Err(VariationError::GeneIndexOutOfBounds {
            index: gene,
            len: candidate.genome.genes.len(),
        });
    }
    let mut genome = candidate.genome.clone();
    genome.genes[gene] = genome.genes[gene].clone() + delta;
    Ok(Candidate {
        id: child_id,
        genome,
        proposal_seed: candidate.proposal_seed,
    })
}

/// Produces two exact one-point crossover children.
///
/// `index == 0` swaps whole genomes; `index == len` copies both parents. Both
/// endpoints are valid because they are deterministic variation proposals, not
/// proof of diversity or quality.
pub fn crossover_one_point(
    left: &Candidate,
    right: &Candidate,
    index: usize,
    left_child_id: CandidateId,
    right_child_id: CandidateId,
) -> Result<(Candidate, Candidate), VariationError> {
    let len = left.genome.genes.len();
    if right.genome.genes.len() != len {
        return Err(VariationError::GenomeLengthMismatch {
            left: len,
            right: right.genome.genes.len(),
        });
    }
    if index > len {
        return Err(VariationError::CrossoverIndexOutOfBounds { index, len });
    }
    let mut left_genes = Vec::with_capacity(len);
    let mut right_genes = Vec::with_capacity(len);
    left_genes.extend_from_slice(&left.genome.genes[..index]);
    left_genes.extend_from_slice(&right.genome.genes[index..]);
    right_genes.extend_from_slice(&right.genome.genes[..index]);
    right_genes.extend_from_slice(&left.genome.genes[index..]);
    Ok((
        Candidate {
            id: left_child_id,
            genome: Genome { genes: left_genes },
            proposal_seed: left.proposal_seed,
        },
        Candidate {
            id: right_child_id,
            genome: Genome { genes: right_genes },
            proposal_seed: right.proposal_seed,
        },
    ))
}

/// Reports exact structural genome diversity for a population.
///
/// Inspect each unordered pair once using genome length and Hyperreal’s structural
/// equality. Different expressions for the same real value can count as distinct.
/// Candidate IDs, proposal seeds and distances do not enter the comparison.
pub fn exact_structural_diversity(candidates: &[Candidate]) -> DiversityReport {
    let mut report = DiversityReport {
        candidate_count: candidates.len(),
        pair_count: 0,
        identical_pairs: 0,
        distinct_pairs: 0,
        shape_mismatch_pairs: 0,
    };
    for left in 0..candidates.len() {
        for right in (left + 1)..candidates.len() {
            report.record_pair(compare_genome_structure(
                &candidates[left].genome,
                &candidates[right].genome,
            ));
        }
    }
    report
}

impl Archive {
    /// Borrow surviving reports in insertion order. Duplicate IDs and fitness values can occur.
    pub fn reports(&self) -> &[FitnessReport] {
        &self.reports
    }

    /// Append a report marked accepted by its producer. Return false for rejected or unknown replay.
    pub fn insert_replayed(&mut self, report: FitnessReport) -> bool {
        if report.replay != ReplayStatus::Accepted {
            return false;
        }
        self.reports.push(report);
        true
    }

    /// Reject an unaccepted report or one dominated by an archived report.
    /// Otherwise remove reports it provably dominates and append it. Equal,
    /// incomparable and undecided comparisons keep both entries. A caller
    /// maintaining a Pareto frontier must use consistent objective shapes and
    /// direction throughout insertion.
    pub fn insert_non_dominated(
        &mut self,
        report: FitnessReport,
        direction: FitnessDirection,
    ) -> bool {
        if report.replay != ReplayStatus::Accepted {
            return false;
        }
        if self.reports.iter().any(|existing| {
            existing.value.compare_pareto(&report.value, direction) == ParetoRelation::Dominates
        }) {
            return false;
        }
        self.reports.retain(|existing| {
            report.value.compare_pareto(&existing.value, direction) != ParetoRelation::Dominates
        });
        self.reports.push(report);
        true
    }
}

impl FitnessReport {
    /// Pair the scalar objective with the supplied subject and replay status, initially without evidence strings.
    pub fn scalar(candidate: CandidateId, value: Real, replay: ReplayStatus) -> Self {
        Self {
            candidate,
            value: FitnessValue::Scalar(Box::new(value)),
            replay,
            evidence: Vec::new(),
        }
    }
}

/// Yield minus then plus for each successive gene, cloning only the neighbors requested by the scan.
fn first_step_neighbors<'a>(
    candidate: &'a Candidate,
    step: &'a Real,
) -> impl Iterator<Item = Candidate> + 'a {
    candidate
        .genome
        .genes
        .iter()
        .enumerate()
        .flat_map(move |(gene_index, _)| {
            [("minus", -step.clone()), ("plus", step.clone())]
                .into_iter()
                .map(move |(label, signed_step)| {
                    let mut genome = candidate.genome.clone();
                    genome.genes[gene_index] = genome.genes[gene_index].clone() + signed_step;
                    let id = CandidateId::new(format!(
                        "{}:hill:{gene_index}:{label}",
                        candidate.id.as_str()
                    ))
                    .expect("generated hill-climb id is non-empty");
                    Candidate {
                        id,
                        genome,
                        proposal_seed: candidate.proposal_seed,
                    }
                })
        })
}

/// Materialize two single-coordinate moves per gene for best improvement, preserving scan order and seed.
fn one_step_neighbors(candidate: &Candidate, step: &Real) -> Vec<Candidate> {
    let mut neighbors = Vec::with_capacity(candidate.genome.genes.len() * 2);
    for (gene_index, _) in candidate.genome.genes.iter().enumerate() {
        for (label, signed_step) in [("minus", -step.clone()), ("plus", step.clone())] {
            let mut genome = candidate.genome.clone();
            genome.genes[gene_index] = genome.genes[gene_index].clone() + signed_step;
            let id = CandidateId::new(format!(
                "{}:hill:{gene_index}:{label}",
                candidate.id.as_str()
            ))
            .expect("generated hill-climb id is non-empty");
            neighbors.push(Candidate {
                id,
                genome,
                proposal_seed: candidate.proposal_seed,
            });
        }
    }
    neighbors
}

/// Check the starting objective before spending a scan or claiming a local optimum.
fn initial_fitness_blocker(value: &FitnessValue) -> Option<HillClimbStopReason> {
    match value {
        FitnessValue::Pareto(_) => Some(HillClimbStopReason::InitialFitnessUnsupported),
        FitnessValue::Interval(interval) => match interval.has_valid_bounds() {
            Some(true) => None,
            Some(false) => Some(HillClimbStopReason::InvalidIntervalBounds),
            None => Some(HillClimbStopReason::UnknownComparison),
        },
        FitnessValue::Scalar(_) | FitnessValue::Lexicographic(_) => None,
    }
}

/// Check structural genome equality against the retained history before invoking the evaluator.
fn recent_contains(recent: &[Genome], genome: &Genome) -> bool {
    recent.iter().any(|existing| existing == genome)
}

/// Compare length first, then structural gene equality in order. Scalar refinement is outside this metric.
fn compare_genome_structure(left: &Genome, right: &Genome) -> DiversityRelation {
    if left.genes.len() != right.genes.len() {
        return DiversityRelation::ShapeMismatch {
            left: left.genes.len(),
            right: right.genes.len(),
        };
    }
    if left == right {
        DiversityRelation::Identical
    } else {
        DiversityRelation::Distinct
    }
}

/// Check aligned candidate IDs and keep the first accepted maximum or minimum under the chosen direction.
/// Repeated indices count as inspections. A required undecided comparison fails the selection.
fn select_best_from_indices<I>(
    candidates: &[Candidate],
    reports: &[FitnessReport],
    indices: I,
    direction: FitnessDirection,
) -> Result<SelectionReport, SelectionError>
where
    I: IntoIterator<Item = usize>,
{
    if candidates.len() != reports.len() {
        return Err(SelectionError::CandidateReportCountMismatch);
    }
    if candidates.is_empty() {
        return Err(SelectionError::EmptyPopulation);
    }
    let mut inspected = 0_usize;
    let mut selected: Option<usize> = None;
    let mut compared = false;
    for index in indices {
        if index >= candidates.len() {
            return Err(SelectionError::TournamentIndexOutOfBounds {
                index,
                candidate_count: candidates.len(),
            });
        }
        inspected += 1;
        if reports[index].candidate != candidates[index].id {
            return Err(SelectionError::CandidateReportIdMismatch { index });
        }
        if reports[index].replay != ReplayStatus::Accepted {
            continue;
        }
        let Some(current) = selected else {
            selected = Some(index);
            continue;
        };
        compared = true;
        match reports[index]
            .value
            .checked_order(&reports[current].value, direction)
            .map_err(|_| SelectionError::InvalidIntervalBounds)?
        {
            FitnessComparison::Better => selected = Some(index),
            FitnessComparison::Equal | FitnessComparison::Worse => {}
            FitnessComparison::Unknown => return Err(SelectionError::UnknownComparison),
        }
    }
    let Some(index) = selected else {
        return Err(SelectionError::NoAcceptedReplay);
    };
    // Successful pairwise comparisons already certified both intervals.
    if !compared && let FitnessValue::Interval(interval) = &reports[index].value {
        match interval.has_valid_bounds() {
            Some(true) => {}
            Some(false) => return Err(SelectionError::InvalidIntervalBounds),
            None => return Err(SelectionError::UnknownComparison),
        }
    }
    Ok(SelectionReport {
        candidate: candidates[index].clone(),
        fitness: reports[index].clone(),
        inspected,
    })
}

/// Regression coverage for pair counts wider than a population index.
#[cfg(test)]
mod tests {
    use super::*;

    /// Exercise the counting step after a prefix of pairs fills a machine word.
    #[test]
    fn diversity_pair_counts_cross_index_width() {
        for relation in [
            DiversityRelation::Identical,
            DiversityRelation::Distinct,
            DiversityRelation::ShapeMismatch { left: 0, right: 1 },
        ] {
            let prefix = usize::MAX as u128;
            let mut report = DiversityReport {
                candidate_count: usize::MAX,
                pair_count: prefix,
                identical_pairs: 0,
                distinct_pairs: 0,
                shape_mismatch_pairs: 0,
            };
            let category = match relation {
                DiversityRelation::Identical => &mut report.identical_pairs,
                DiversityRelation::Distinct => &mut report.distinct_pairs,
                DiversityRelation::ShapeMismatch { .. } => &mut report.shape_mismatch_pairs,
            };
            *category = prefix;
            report.record_pair(relation);
            let expected = usize::MAX as u128 + 1;
            assert_eq!(report.pair_count, expected);
            assert_eq!(
                report.identical_pairs + report.distinct_pairs + report.shape_mismatch_pairs,
                expected
            );
        }
    }
}
