//! Exact-aware evolutionary and proposal-search carriers.
//!
//! `hyperevolution` owns candidate encodings, populations, fitness reports,
//! exact comparison policies, archives, and replay evidence for the Hyper
//! ecosystem. A search evaluator supplies a candidate ID, fitness value and
//! replay status. Selection uses strict comparisons and the domain owner's
//! replay status. The owner supplies the underlying certificate.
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

pub use domain::{
    DomainReplayManifest, DomainReplayReport, DomainReplayTarget, domain_replay_manifest,
};
pub use fitness::{
    CandidateReportMismatch, FitnessComparison, FitnessDirection, FitnessInterval,
    FitnessIntervalComparison, FitnessReport, FitnessValue, ParetoRelation,
};
pub use gp::{
    GpRealExpr, GpValidationIssue, GpValidationLimits, GpValidationReport, eval_gp_batch,
};
pub use hyperreal::Real;
pub use identity::CandidateId;
pub use oracle::{
    BlackBoxEvaluationReport, ConstructionDependency, EvaluationCacheKey, EvaluationCost,
    FitnessOracle, ReplayHook, SurrogateDecision, SurrogateScreen, SurrogateScreenReport,
    SurrogateStage, evaluate_candidate_with_oracle,
};
pub use search::{
    AnnealingAcceptance, Archive, Candidate, CrossoverPolicy, DiversityRelation, DiversityReport,
    Genome, HillClimbPolicy, HillClimbReport, HillClimbStopReason, HillClimbStrategy,
    MutationPolicy, Population, ReplayStatus, SelectionError, SelectionPolicy, SelectionReport,
    SimulatedAnnealingPolicy, VariationError, classify_simulated_annealing_neighbor,
    crossover_one_point, exact_structural_diversity, hill_climb_exact, mutate_exact_delta,
    select_exact_best, select_tournament_by_indices,
};
