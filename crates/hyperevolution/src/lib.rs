//! Exact-aware evolutionary and proposal-search carriers.
//!
//! `hyperevolution` owns candidate encodings, populations, fitness reports,
//! exact comparison policies, archives, and replay evidence for the Hyper
//! ecosystem. A search evaluator supplies a candidate ID, fitness value and
//! replay status. Selection ranks direct scores with accepted replay by
//! strict comparisons. The owner supplies the underlying certificate.
//!
//! Search heuristics can propose candidates, but exact ranking and replay
//! evidence remain first-class data. The README collects the search,
//! interval-analysis, and exact-computation references behind this boundary.

pub mod domain;
pub mod fitness;
pub mod gp;
pub mod identity;
pub mod oracle;
mod predicate;
pub mod search;

/// Links a candidate to its replay owner, target and dependency records.
///
pub use domain::DomainReplayManifest;
/// Carries the replay status and evidence handles supplied by the domain owner.
///
pub use domain::DomainReplayReport;
/// Names the domain responsible for validating a proposal.
///
pub use domain::DomainReplayTarget;
/// Prepare a replay request with no dependencies and a cache label based on target text.
///
pub use domain::domain_replay_manifest;
/// Identifies the requested candidate and the different subject named by an evaluator.
///
pub use fitness::CandidateReportMismatch;
/// Records a ranking, a tie or the absence of a certified order.
///
pub use fitness::FitnessComparison;
/// Selects minimization or maximization for the compared objectives.
///
pub use fitness::FitnessDirection;
/// Stores claimed endpoints whose order still needs validation.
///
pub use fitness::FitnessInterval;
/// Distinguishes strict separation, equality, overlap, invalid bounds and unresolved order.
///
pub use fitness::FitnessIntervalComparison;
/// Keeps an objective, any surrogate stage and replay evidence bound to the candidate ID.
///
pub use fitness::FitnessReport;
/// Supports scalar, lexicographic, Pareto and interval objectives with distinct order rules.
///
pub use fitness::FitnessValue;
/// Separates equal and incomparable vectors from dominance and unresolved comparisons.
///
pub use fitness::ParetoRelation;
/// Identifies the ordered arithmetic operation on a node’s two children.
pub use gp::GpBinaryOp;
/// Describes one leaf or operator in an expression’s prefix traversal.
pub use gp::GpNode;
/// Encodes arithmetic trees over native real constants and indexed input slots.
///
pub use gp::GpRealExpr;
/// Identifies structural limit violations and errors encountered during evaluation.
///
pub use gp::GpValidationIssue;
/// Sets arity, depth and node thresholds checked by a full traversal.
///
pub use gp::GpValidationLimits;
/// Returns observed tree dimensions and the issues found before evaluation.
///
pub use gp::GpValidationReport;
/// Evaluate trees against a shared sparse input map with a separate result for each.
///
pub use gp::eval_gp_batch;
/// Represents genes and objective values whose strict ordering may remain undecided.
///
pub use hyperreal::Real;
/// Requires a nonempty label and preserves its spelling for report matching.
///
pub use identity::CandidateId;
/// Keeps evaluation cost and replay dependencies alongside the qualified score.
///
pub use oracle::BlackBoxEvaluationReport;
/// Names an input whose freshness the evaluator must check before reusing a result.
///
pub use oracle::ConstructionDependency;
/// Labels a cached evaluation without certifying that its dependencies remain current.
///
pub use oracle::EvaluationCacheKey;
/// Records the call count and domain-specific units reported by the evaluator.
///
pub use oracle::EvaluationCost;
/// Supplies a report for a proposed candidate, including replay and cost claims.
///
pub use oracle::FitnessOracle;
/// Identifies the domain and target needed to repeat a certification.
///
pub use oracle::ReplayHook;
/// Rejects a proposal, keeps it provisional or requests domain replay.
///
pub use oracle::SurrogateDecision;
/// Evaluates a proposal before the domain owner checks it for acceptance.
///
pub use oracle::SurrogateScreen;
/// Preserves the screening decision and stage for the named candidate.
///
pub use oracle::SurrogateScreenReport;
/// Labels a screening step and records whether it is lossy.
///
pub use oracle::SurrogateStage;
/// Invoke the evaluator once and reject fitness attributed to another candidate.
///
pub use oracle::evaluate_candidate_with_oracle;
/// Distinguishes accepted moves from refusals, unresolved comparisons and probabilistic proposals.
///
pub use search::AnnealingAcceptance;
/// Stores replay-accepted reports and offers explicit Pareto pruning.
///
pub use search::Archive;
/// Pairs a genome with its identity and reproducible proposal seed.
///
pub use search::Candidate;
/// Describes a one-point split or a request to skip crossover.
///
pub use search::CrossoverPolicy;
/// Compares genome shape and structural identity without proving scalar inequality.
///
pub use search::DiversityRelation;
/// Counts unordered pairs by structural match, difference or incompatible arity.
///
pub use search::DiversityReport;
/// Holds an ordered sequence of real genes interpreted by the evaluator.
///
pub use search::Genome;
/// Sets the signed step, scan budget, strategy, plateau rule and recent history length.
///
pub use search::HillClimbPolicy;
/// Returns the incumbent, stopping reason, evaluation counts and accepted replay history.
///
pub use search::HillClimbReport;
/// Separates scan exhaustion and stalled search from replay or comparison blockers.
///
pub use search::HillClimbStopReason;
/// Chooses the first certified improvement or scans the neighborhood for the best.
///
pub use search::HillClimbStrategy;
/// Describes a signed change to one gene or an external stochastic proposal.
///
pub use search::MutationPolicy;
/// Preserves proposal order and permits duplicate identities and genomes.
///
pub use search::Population;
/// Records domain acceptance, rejection or an outstanding decision.
///
pub use search::ReplayStatus;
/// Reports invalid alignment, indices or bounds, missing replay or unresolved ranking.
///
pub use search::SelectionError;
/// Names a deterministic ranking rule or a tournament whose indices the caller supplies.
///
pub use search::SelectionPolicy;
/// Preserves the winning proposal, its fitness and the number of indices visited.
///
pub use search::SelectionReport;
/// Supplies the temperature and cooling ratio checked before classifying a neighbor.
///
pub use search::SimulatedAnnealingPolicy;
/// Identifies an invalid mutation index, parent length mismatch or out-of-range split.
///
pub use search::VariationError;
/// Classify a proposed move without sampling a probability for a worse neighbor.
///
pub use search::classify_simulated_annealing_neighbor;
/// Exchange genome suffixes at a shared index, including either endpoint.
///
pub use search::crossover_one_point;
/// Compare every unordered genome pair independently of labels and proposal seeds.
///
pub use search::exact_structural_diversity;
/// Scan signed one-gene moves while checking evaluator identities and replay status.
///
pub use search::hill_climb_exact;
/// Add a signed delta to one gene while preserving the parent seed.
///
pub use search::mutate_exact_delta;
/// Rank aligned proposals with accepted replay and keep the first winner on ties.
///
pub use search::select_exact_best;
/// Rank accepted entries in caller-supplied order, counting repeated visits.
///
pub use search::select_tournament_by_indices;
