//! Verify exact fitness decisions, evaluator identity, search history and domain replay handoff.

use hyperevolution::{
    AnnealingAcceptance, Archive, BlackBoxEvaluationReport, Candidate, CandidateId,
    ConstructionDependency, DomainReplayReport, DomainReplayTarget, EvaluationCacheKey,
    EvaluationCost, FitnessComparison, FitnessDirection, FitnessInterval,
    FitnessIntervalComparison, FitnessOracle, FitnessReport, FitnessValue, Genome, GpRealExpr,
    GpValidationIssue, GpValidationLimits, HillClimbPolicy, HillClimbStopReason, ParetoRelation,
    Real, ReplayHook, ReplayStatus, SelectionError, SimulatedAnnealingPolicy, SurrogateDecision,
    SurrogateScreenReport, SurrogateStage, VariationError, classify_simulated_annealing_neighbor,
    crossover_one_point, domain_replay_manifest, eval_gp_batch, evaluate_candidate_with_oracle,
    exact_structural_diversity, hill_climb_exact, mutate_exact_delta, select_exact_best,
    select_tournament_by_indices,
};
use proptest::prelude::*;
use std::collections::HashMap;

/// Require a nonempty fixture ID.
fn id(value: &str) -> CandidateId {
    CandidateId::new(value).unwrap()
}

/// Pair the supplied coordinates and ID with a deterministic zero seed.
fn candidate(name: &str, genes: Vec<Real>) -> Candidate {
    Candidate {
        id: id(name),
        genome: Genome { genes },
        proposal_seed: 0,
    }
}

/// Return accepted fitness x² for a nonempty genome with first coordinate x.
fn square_fitness(candidate: &Candidate) -> FitnessReport {
    let x = candidate.genome.genes[0].clone();
    FitnessReport::scalar(candidate.id.clone(), x.clone() * x, ReplayStatus::Accepted)
}

/// Supply one exact square evaluation with dependency, cache and replay metadata.
struct SquareOracle;

/// Return an otherwise promotable report for the wrong candidate.
struct MisboundOracle;

impl FitnessOracle for MisboundOracle {
    /// Preserve the square fixture's value and replay status while changing its subject.
    fn evaluate(&self, candidate: &Candidate) -> BlackBoxEvaluationReport {
        let mut report = SquareOracle.evaluate(candidate);
        report.fitness.candidate = id("other");
        report
    }
}

/// The public oracle adapter must reject evidence for a different candidate.
#[test]
fn oracle_rejects_a_misbound_report() {
    let supplied = candidate("queried", vec![Real::one()]);
    let error = evaluate_candidate_with_oracle(&MisboundOracle, &supplied).unwrap_err();
    assert_eq!(error.expected, supplied.id);
    assert_eq!(error.reported, id("other"));
}

impl FitnessOracle for SquareOracle {
    /// Bind the square, cache label and replay target to the queried candidate ID.
    fn evaluate(&self, candidate: &Candidate) -> BlackBoxEvaluationReport {
        let x = candidate.genome.genes[0].clone();
        BlackBoxEvaluationReport {
            fitness: FitnessReport::scalar(
                candidate.id.clone(),
                x.clone() * x,
                ReplayStatus::Accepted,
            ),
            cost: EvaluationCost::one_call(),
            cache_key: Some(EvaluationCacheKey(format!(
                "square:{}",
                candidate.id.as_str()
            ))),
            dependencies: vec![ConstructionDependency("fixture-domain".into())],
            replay_hooks: vec![ReplayHook {
                domain: "fixture".into(),
                target: candidate.id.as_str().into(),
            }],
        }
    }
}

/// Check opposite objective directions, the second lexicographic component and an arity mismatch.
#[test]
fn exact_scalar_and_lexicographic_fitness_compare_without_float_surrogates() {
    let low = FitnessValue::Scalar(Box::new(Real::from(1)));
    let high = FitnessValue::Scalar(Box::new(Real::from(2)));
    assert_eq!(
        low.compare_total(&high, FitnessDirection::Minimize),
        FitnessComparison::Better
    );
    assert_eq!(
        low.compare_total(&high, FitnessDirection::Maximize),
        FitnessComparison::Worse
    );

    let left = FitnessValue::Lexicographic(vec![Real::from(1), Real::from(9)]);
    let right = FitnessValue::Lexicographic(vec![Real::from(1), Real::from(10)]);
    assert_eq!(
        left.compare_total(&right, FitnessDirection::Minimize),
        FitnessComparison::Better
    );

    let different_arity = FitnessValue::Lexicographic(vec![Real::from(1)]);
    assert_eq!(
        left.compare_total(&different_arity, FitnessDirection::Minimize),
        FitnessComparison::Unknown
    );
}

/// Replace (5,5) by (3,4) while excluding a rejected (1,1) report.
#[test]
fn pareto_archive_keeps_only_accepted_non_dominated_reports() {
    let mut archive = Archive::default();
    let dominated = FitnessReport {
        candidate: id("dominated"),
        value: FitnessValue::Pareto(vec![Real::from(5), Real::from(5)]),
        replay: ReplayStatus::Accepted,
        surrogate_stage: None,
        evidence: vec!["fixture".into()],
    };
    let dominant = FitnessReport {
        candidate: id("dominant"),
        value: FitnessValue::Pareto(vec![Real::from(3), Real::from(4)]),
        replay: ReplayStatus::Accepted,
        surrogate_stage: None,
        evidence: vec!["fixture".into()],
    };
    let rejected = FitnessReport {
        candidate: id("rejected"),
        value: FitnessValue::Pareto(vec![Real::from(1), Real::from(1)]),
        replay: ReplayStatus::Rejected,
        surrogate_stage: None,
        evidence: vec![],
    };

    assert!(archive.insert_non_dominated(dominated, FitnessDirection::Minimize));
    assert!(!archive.insert_non_dominated(rejected, FitnessDirection::Minimize));
    assert!(archive.insert_non_dominated(dominant, FitnessDirection::Minimize));
    assert_eq!(archive.reports().len(), 1);
    assert_eq!(archive.reports()[0].candidate.as_str(), "dominant");
}

/// Require a tradeoff when the first objective improves and the second worsens.
#[test]
fn pareto_relation_reports_non_dominated_vectors() {
    let left = FitnessValue::Pareto(vec![Real::from(1), Real::from(5)]);
    let right = FitnessValue::Pareto(vec![Real::from(2), Real::from(4)]);
    assert_eq!(
        left.compare_pareto(&right, FitnessDirection::Minimize),
        ParetoRelation::NonDominated
    );
}

/// Distinguish separated, overlapping and reversed endpoint intervals.
#[test]
fn interval_fitness_comparison_reports_overlap_and_invalid_bounds() {
    let certain_low = FitnessInterval::new(Real::from(1), Real::from(2));
    let certain_high = FitnessInterval::new(Real::from(5), Real::from(7));
    assert_eq!(
        certain_low.compare(&certain_high, FitnessDirection::Minimize),
        FitnessIntervalComparison::Better
    );
    assert_eq!(
        certain_low.compare(&certain_high, FitnessDirection::Maximize),
        FitnessIntervalComparison::Worse
    );

    let overlapping = FitnessInterval::new(Real::from(2), Real::from(6));
    assert_eq!(
        certain_high.compare(&overlapping, FitnessDirection::Minimize),
        FitnessIntervalComparison::Overlapping
    );
    assert_eq!(
        FitnessValue::Interval(Box::new(certain_high.clone())).compare_total(
            &FitnessValue::Interval(Box::new(overlapping)),
            FitnessDirection::Minimize
        ),
        FitnessComparison::Unknown
    );

    let invalid = FitnessInterval::new(Real::from(10), Real::from(9));
    assert_eq!(
        invalid.compare(&certain_high, FitnessDirection::Minimize),
        FitnessIntervalComparison::InvalidBounds
    );
}

/// Require exactly three accepted unit moves from x = 3 to the minimizer of x².
#[test]
fn exact_hill_climb_reaches_integer_quadratic_local_optimum() {
    let policy = HillClimbPolicy::best_improvement(Real::from(1), 8);
    let report = hill_climb_exact(
        candidate("start", vec![Real::from(3)]),
        &policy,
        FitnessDirection::Minimize,
        square_fitness,
    )
    .unwrap();

    assert_eq!(report.reason, HillClimbStopReason::LocalOptimum);
    assert_eq!(report.accepted_steps, 3);
    assert_eq!(report.final_candidate.genome.genes, vec![Real::from(0)]);
    assert_eq!(
        report.final_fitness.value,
        FitnessValue::Scalar(Box::new(Real::from(0)))
    );
}

/// On a two-state plateau, zero history permits returning to the prior state.
/// A maximal history excludes that state without overflowing its capacity.
#[test]
fn plateau_revisits_follow_the_requested_tabu_memory() {
    for strategy in [
        HillClimbPolicy::first_improvement,
        HillClimbPolicy::best_improvement,
    ] {
        for (memory, steps, reason) in [
            (0, 3, HillClimbStopReason::BudgetExhausted),
            (1, 1, HillClimbStopReason::LocalOptimum),
            (usize::MAX, 1, HillClimbStopReason::LocalOptimum),
        ] {
            let mut policy = strategy(Real::one(), 3);
            policy.accept_equal_plateau = true;
            policy.tabu_memory = memory;
            let report = hill_climb_exact(
                candidate("origin", vec![Real::zero()]),
                &policy,
                FitnessDirection::Minimize,
                |neighbor| {
                    let x = &neighbor.genome.genes[0];
                    let replay = if x == &Real::zero() || x == &Real::one() {
                        ReplayStatus::Accepted
                    } else {
                        ReplayStatus::Rejected
                    };
                    FitnessReport::scalar(neighbor.id.clone(), Real::zero(), replay)
                },
            )
            .unwrap();
            assert_eq!((report.accepted_steps, report.reason), (steps, reason));
        }
    }
}

/// An initial replay refusal records the evaluator's diagnostic without admitting a candidate.
#[test]
fn unaccepted_initial_evaluation_has_no_accepted_history() {
    for replay in [ReplayStatus::Unknown, ReplayStatus::Rejected] {
        let initial = candidate("start", vec![Real::one()]);
        let report = hill_climb_exact(
            initial.clone(),
            &HillClimbPolicy::best_improvement(Real::one(), 1),
            FitnessDirection::Minimize,
            |c| FitnessReport::scalar(c.id.clone(), Real::zero(), replay),
        )
        .unwrap();
        assert_eq!(report.reason, HillClimbStopReason::InitialReplayRejected);
        assert_eq!(report.final_fitness.replay, replay);
        assert_eq!(report.evaluations, 1);
        assert_eq!(report.accepted_steps, 0);
        assert!(report.accepted_reports.is_empty());
    }
}

/// Neither overlapping improvement interval certifies the best move.
#[test]
fn overlapping_improvements_cannot_win_a_best_improvement_scan() {
    let initial = candidate("start", vec![Real::zero()]);
    let report = hill_climb_exact(
        initial.clone(),
        &HillClimbPolicy::best_improvement(Real::one(), 1),
        FitnessDirection::Minimize,
        |c| {
            let (lo, hi) = if c.genome.genes[0] == Real::zero() {
                (10, 11)
            } else if c.genome.genes[0] == Real::one() {
                (2, 4)
            } else {
                (0, 3)
            };
            FitnessReport {
                candidate: c.id.clone(),
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: Vec::new(),
                value: FitnessValue::Interval(Box::new(FitnessInterval::new(lo.into(), hi.into()))),
            }
        },
    )
    .unwrap();
    assert_eq!(report.evaluations, 3);
    assert_eq!(report.reason, HillClimbStopReason::UnknownComparison);
    assert_eq!(report.accepted_steps, 0);
    assert_eq!(report.final_candidate, initial);
}

/// A later strictly separated interval can beat both overlapping challengers.
/// A neighbor overlapping the incumbent alone cannot certify an optimum.
#[test]
fn interval_scans_distinguish_uncertainty_from_a_later_certified_winner() {
    for direction in [FitnessDirection::Minimize, FitnessDirection::Maximize] {
        for (strategy, bounds, expected, steps, calls, reason) in [
            (
                HillClimbPolicy::best_improvement as fn(_, _) -> _,
                [(10, 11), (0, 3), (2, 4), (-2, -1), (13, 15)],
                [0, -1],
                1,
                5,
                HillClimbStopReason::BudgetExhausted,
            ),
            (
                HillClimbPolicy::best_improvement,
                [(10, 11), (5, 12), (0, 4), (13, 15), (13, 15)],
                [1, 0],
                1,
                5,
                HillClimbStopReason::BudgetExhausted,
            ),
            (
                HillClimbPolicy::first_improvement,
                [(10, 11), (5, 12), (0, 4), (13, 15), (13, 15)],
                [1, 0],
                1,
                3,
                HillClimbStopReason::BudgetExhausted,
            ),
            (
                HillClimbPolicy::first_improvement,
                [(10, 11), (5, 12), (13, 15), (13, 15), (13, 15)],
                [0, 0],
                0,
                5,
                HillClimbStopReason::UnknownComparison,
            ),
            (
                HillClimbPolicy::best_improvement,
                [(10, 11), (5, 12), (13, 15), (13, 15), (13, 15)],
                [0, 0],
                0,
                5,
                HillClimbStopReason::UnknownComparison,
            ),
        ] {
            let mut scores = bounds.into_iter();
            let result = hill_climb_exact(
                candidate("origin", vec![Real::zero(); 2]),
                &strategy(Real::one(), 1),
                direction,
                |c| {
                    let (lo, hi): (i32, i32) = scores.next().unwrap();
                    let (lo, hi) = if direction == FitnessDirection::Minimize {
                        (lo, hi)
                    } else {
                        (-hi, -lo)
                    };
                    FitnessReport {
                        candidate: c.id.clone(),
                        replay: ReplayStatus::Accepted,
                        surrogate_stage: None,
                        evidence: Vec::new(),
                        value: FitnessValue::Interval(Box::new(FitnessInterval::new(
                            lo.into(),
                            hi.into(),
                        ))),
                    }
                },
            )
            .unwrap();
            assert_eq!(
                (result.accepted_steps, result.evaluations, result.reason),
                (steps, calls, reason)
            );
            assert_eq!(
                result.final_candidate.genome.genes,
                expected.map(Real::from)
            );
        }
    }
}

/// A misbound initial or neighbor report stops the evaluator on that call.
#[test]
fn mismatched_evaluation_cannot_enter_hill_climb_history() {
    let initial = candidate("start", vec![Real::zero()]);
    for strategy in [
        HillClimbPolicy::first_improvement,
        HillClimbPolicy::best_improvement,
    ] {
        for bad_call in [0, 1, 2] {
            let mut calls = 0;
            let mut expected = initial.id.clone();
            let error = hill_climb_exact(
                initial.clone(),
                &strategy(Real::one(), 1),
                FitnessDirection::Minimize,
                |c| {
                    let mut report = square_fitness(c);
                    if calls == bad_call {
                        expected = c.id.clone();
                        report.candidate = id("other");
                    }
                    calls += 1;
                    report
                },
            )
            .unwrap_err();
            assert_eq!(calls, bad_call + 1);
            assert_eq!(error.expected, expected);
            assert_eq!(error.reported, id("other"));
        }
    }
}

/// A refused second scan keeps the first move and its attached evidence intact.
#[test]
fn uncertain_scan_preserves_previous_accepted_evidence() {
    let mut intervals = [(10, 11), (5, 6), (12, 14), (1, 3), (2, 4)].into_iter();
    let result = hill_climb_exact(
        candidate("origin", vec![Real::zero()]),
        &HillClimbPolicy::best_improvement(Real::one(), 2),
        FitnessDirection::Minimize,
        |c| {
            let (lo, hi) = intervals.next().unwrap();
            FitnessReport {
                candidate: c.id.clone(),
                value: FitnessValue::Interval(Box::new(FitnessInterval::new(lo.into(), hi.into()))),
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: vec![format!("{lo}..{hi}")],
            }
        },
    )
    .unwrap();
    assert_eq!(result.reason, HillClimbStopReason::UnknownComparison);
    assert_eq!((result.evaluations, result.accepted_steps), (5, 1));
    assert_eq!(result.final_candidate.genome.genes, [-Real::one()]);
    assert_eq!(result.accepted_reports.len(), 2);
    assert_eq!(result.final_fitness, result.accepted_reports[1]);
    assert_eq!(result.final_fitness.candidate, result.final_candidate.id);
    assert_eq!(result.final_fitness.evidence, ["5..6"]);
}

/// Keep the incumbent when the improving neighbor has a rejected replay.
#[test]
fn exact_hill_climb_rejects_uncertified_neighbors() {
    let policy = HillClimbPolicy::first_improvement(Real::from(1), 4);
    let report = hill_climb_exact(
        candidate("start", vec![Real::from(1)]),
        &policy,
        FitnessDirection::Minimize,
        |candidate| {
            let x = candidate.genome.genes[0].clone();
            let replay = if x == Real::from(0) {
                ReplayStatus::Rejected
            } else {
                ReplayStatus::Accepted
            };
            FitnessReport::scalar(candidate.id.clone(), x, replay)
        },
    )
    .unwrap();

    assert_eq!(report.reason, HillClimbStopReason::LocalOptimum);
    assert_eq!(report.accepted_steps, 0);
    assert_eq!(report.final_candidate.genome.genes, vec![Real::from(1)]);
}

/// Count one initial evaluation and one neighbor evaluation for a 32-gene first-improvement scan.
#[test]
fn first_improvement_does_not_evaluate_the_unvisited_neighborhood_tail() {
    let policy = HillClimbPolicy::first_improvement(Real::from(1), 1);
    let mut calls = 0_usize;
    let report = hill_climb_exact(
        candidate("wide", vec![Real::from(4); 32]),
        &policy,
        FitnessDirection::Minimize,
        |candidate| {
            calls += 1;
            square_fitness(candidate)
        },
    )
    .unwrap();

    assert_eq!(report.accepted_steps, 1);
    assert_eq!(report.evaluations, 2);
    assert_eq!(calls, 2);
}

/// Check exact improvement, rejection, probabilistic deferral and invalid cooling schedules.
#[test]
fn simulated_annealing_acceptance_keeps_worse_moves_report_bearing() {
    let policy = SimulatedAnnealingPolicy {
        initial_temperature: Real::from(10),
        cooling_ratio: Real::from(1),
    };
    let current = FitnessReport::scalar(id("current"), Real::from(5), ReplayStatus::Accepted);
    let better = FitnessReport::scalar(id("better"), Real::from(4), ReplayStatus::Accepted);
    let worse = FitnessReport::scalar(id("worse"), Real::from(6), ReplayStatus::Accepted);
    let rejected = FitnessReport::scalar(id("rejected"), Real::from(4), ReplayStatus::Rejected);

    assert_eq!(
        classify_simulated_annealing_neighbor(
            &current,
            &better,
            &policy,
            FitnessDirection::Minimize
        ),
        AnnealingAcceptance::AcceptImprovement
    );
    assert_eq!(
        classify_simulated_annealing_neighbor(
            &current,
            &worse,
            &policy,
            FitnessDirection::Minimize
        ),
        AnnealingAcceptance::RequiresProbabilisticProposal
    );
    assert_eq!(
        classify_simulated_annealing_neighbor(
            &current,
            &rejected,
            &policy,
            FitnessDirection::Minimize
        ),
        AnnealingAcceptance::RejectUncertifiedReplay
    );

    let invalid = SimulatedAnnealingPolicy {
        initial_temperature: Real::from(0),
        cooling_ratio: Real::from(1),
    };
    assert_eq!(
        classify_simulated_annealing_neighbor(
            &current,
            &better,
            &invalid,
            FitnessDirection::Minimize
        ),
        AnnealingAcceptance::InvalidSchedule
    );

    let heating = SimulatedAnnealingPolicy {
        initial_temperature: Real::from(10),
        cooling_ratio: Real::from(2),
    };
    assert_eq!(
        classify_simulated_annealing_neighbor(
            &current,
            &better,
            &heating,
            FitnessDirection::Minimize
        ),
        AnnealingAcceptance::InvalidSchedule
    );
}

/// Zero by sine addition, unresolved under the strict comparison and division budgets.
fn sine_addition_residual() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Check interval admission even when replay leaves no second value to compare.
#[test]
fn interval_admission_precedes_unopposed_selection_and_search() {
    let candidates = [candidate("skip", vec![]), candidate("only", vec![])];
    let unresolved = sine_addition_residual();
    for (lower, expected) in [(Real::one(), Some(false)), (unresolved, None)] {
        let interval = FitnessInterval::new(lower, Real::zero());
        assert_eq!(interval.has_valid_bounds(), expected);
        let reports = [
            FitnessReport::scalar(id("skip"), Real::one(), ReplayStatus::Rejected),
            FitnessReport {
                candidate: id("only"),
                value: FitnessValue::Interval(Box::new(interval)),
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: vec!["claimed enclosure".into()],
            },
        ];
        let population = select_exact_best(&candidates, &reports, FitnessDirection::Minimize);
        let tournament =
            select_tournament_by_indices(&candidates, &reports, &[1], FitnessDirection::Maximize);
        let (error, reason) = if expected == Some(false) {
            (
                SelectionError::InvalidIntervalBounds,
                HillClimbStopReason::InvalidIntervalBounds,
            )
        } else {
            (
                SelectionError::UnknownComparison,
                HillClimbStopReason::UnknownComparison,
            )
        };
        assert_eq!(population.unwrap_err(), error);
        assert_eq!(tournament.unwrap_err(), error);
        assert_eq!(
            select_tournament_by_indices(
                &candidates,
                &reports,
                &[1, 1],
                FitnessDirection::Maximize
            )
            .unwrap_err(),
            error,
        );
        for policy in [
            HillClimbPolicy::first_improvement(Real::one(), 0),
            HillClimbPolicy::best_improvement(Real::one(), 1),
        ] {
            let report = hill_climb_exact(
                candidates[1].clone(),
                &policy,
                FitnessDirection::Minimize,
                |_| reports[1].clone(),
            )
            .unwrap();
            assert_eq!(report.reason, reason);
            assert_eq!((report.evaluations, report.accepted_steps), (1, 0));
            assert_eq!(report.final_candidate, candidates[1]);
            assert_eq!(report.final_fitness, reports[1]);
            assert_eq!(report.accepted_reports, reports[1..]);
        }
    }
}

/// A rejected interval cannot block a valid point interval or enter the search history.
#[test]
fn replay_and_identity_checks_precede_interval_admission() {
    let candidates = [candidate("rejected", vec![]), candidate("valid", vec![])];
    let mut reports = [
        FitnessReport {
            candidate: id("rejected"),
            value: FitnessValue::Interval(Box::new(FitnessInterval::new(
                Real::one(),
                Real::zero(),
            ))),
            replay: ReplayStatus::Rejected,
            surrogate_stage: None,
            evidence: Vec::new(),
        },
        FitnessReport {
            candidate: id("valid"),
            value: FitnessValue::Interval(Box::new(FitnessInterval::new(Real::one(), Real::one()))),
            replay: ReplayStatus::Accepted,
            surrogate_stage: None,
            evidence: Vec::new(),
        },
    ];
    let direction = FitnessDirection::Minimize;
    let winner = select_exact_best(&candidates, &reports, direction).unwrap();
    assert_eq!(winner.fitness, reports[1]);
    assert_eq!(winner.inspected, 2);
    for (index, reason, history) in [
        (0, HillClimbStopReason::InitialReplayRejected, &reports[..0]),
        (1, HillClimbStopReason::LocalOptimum, &reports[1..]),
    ] {
        let result = hill_climb_exact(
            candidates[index].clone(),
            &HillClimbPolicy::best_improvement(Real::one(), 1),
            direction,
            |_| reports[index].clone(),
        )
        .unwrap();
        assert_eq!(result.reason, reason);
        assert_eq!(result.accepted_reports, history);
    }
    reports[0].candidate = id("wrong");
    assert_eq!(
        select_exact_best(&candidates, &reports, direction).unwrap_err(),
        SelectionError::CandidateReportIdMismatch { index: 0 }
    );
}

/// First improvement may skip a broken enclosure. Best improvement needs all eligible bounds.
#[test]
fn reversed_neighbor_blocks_only_scans_that_require_its_order() {
    let start = candidate("start", vec![Real::zero()]);
    for (policy, last, steps, reason) in [
        (
            HillClimbPolicy::first_improvement(Real::one(), 1),
            (1, 2),
            1,
            HillClimbStopReason::BudgetExhausted,
        ),
        (
            HillClimbPolicy::best_improvement(Real::one(), 1),
            (1, 2),
            0,
            HillClimbStopReason::InvalidIntervalBounds,
        ),
        (
            HillClimbPolicy::first_improvement(Real::one(), 1),
            (7, 8),
            0,
            HillClimbStopReason::InvalidIntervalBounds,
        ),
    ] {
        let mut bounds = [(5, 6), (4, 3), last].into_iter();
        let result = hill_climb_exact(start.clone(), &policy, FitnessDirection::Minimize, |c| {
            let (lower, upper) = bounds.next().unwrap();
            FitnessReport {
                candidate: c.id.clone(),
                value: FitnessValue::Interval(Box::new(FitnessInterval::new(
                    lower.into(),
                    upper.into(),
                ))),
                replay: ReplayStatus::Accepted,
                surrogate_stage: None,
                evidence: Vec::new(),
            }
        })
        .unwrap();
        assert_eq!(
            (result.reason, result.accepted_steps, result.evaluations),
            (reason, steps, 3)
        );
        assert_eq!(result.accepted_reports.len(), steps + 1);
        assert_eq!(
            result.final_candidate.genome.genes,
            vec![Real::from(steps as i32)]
        );
    }
}

/// Select the accepted minimum in a population and a tournament, then reject bad indices and IDs.
#[test]
fn exact_selection_uses_replay_gated_fitness_without_float_fallback() {
    let candidates = vec![
        candidate("a", vec![Real::from(0)]),
        candidate("b", vec![Real::from(0)]),
        candidate("c", vec![Real::from(0)]),
    ];
    let reports = vec![
        FitnessReport::scalar(id("a"), Real::from(7), ReplayStatus::Accepted),
        FitnessReport::scalar(id("b"), Real::from(1), ReplayStatus::Rejected),
        FitnessReport::scalar(id("c"), Real::from(3), ReplayStatus::Accepted),
    ];

    let selected = select_exact_best(&candidates, &reports, FitnessDirection::Minimize).unwrap();
    assert_eq!(selected.candidate.id.as_str(), "c");
    assert_eq!(selected.inspected, 3);

    let tournament =
        select_tournament_by_indices(&candidates, &reports, &[0, 2], FitnessDirection::Minimize)
            .unwrap();
    assert_eq!(tournament.candidate.id.as_str(), "c");

    let bad = select_tournament_by_indices(&candidates, &reports, &[9], FitnessDirection::Minimize)
        .unwrap_err();
    assert_eq!(
        bad,
        SelectionError::TournamentIndexOutOfBounds {
            index: 9,
            candidate_count: 3
        }
    );

    let mut misaligned = reports.clone();
    misaligned[0].candidate = id("not-a");
    assert_eq!(
        select_exact_best(&candidates, &misaligned, FitnessDirection::Minimize).unwrap_err(),
        SelectionError::CandidateReportIdMismatch { index: 0 }
    );
}

/// Check child coordinates, retained parent seeds, index bounds and unequal parent lengths.
#[test]
fn exact_mutation_and_one_point_crossover_preserve_genome_shape() {
    let left = candidate("left", vec![Real::from(1), Real::from(2), Real::from(3)]);
    let right = candidate("right", vec![Real::from(8), Real::from(9), Real::from(10)]);

    let mutated = mutate_exact_delta(&left, 1, Real::from(5), id("mutated")).unwrap();
    assert_eq!(
        mutated.genome.genes,
        vec![Real::from(1), Real::from(7), Real::from(3)]
    );
    assert_eq!(mutated.proposal_seed, left.proposal_seed);
    assert_eq!(
        mutate_exact_delta(&left, 4, Real::from(1), id("bad")).unwrap_err(),
        VariationError::GeneIndexOutOfBounds { index: 4, len: 3 }
    );

    let (child_a, child_b) =
        crossover_one_point(&left, &right, 2, id("child-a"), id("child-b")).unwrap();
    assert_eq!(
        child_a.genome.genes,
        vec![Real::from(1), Real::from(2), Real::from(10)]
    );
    assert_eq!(
        child_b.genome.genes,
        vec![Real::from(8), Real::from(9), Real::from(3)]
    );
    assert_eq!(child_a.proposal_seed, left.proposal_seed);
    assert_eq!(child_b.proposal_seed, right.proposal_seed);

    let short = candidate("short", vec![Real::from(1)]);
    assert_eq!(
        crossover_one_point(&left, &short, 1, id("x"), id("y")).unwrap_err(),
        VariationError::GenomeLengthMismatch { left: 3, right: 1 }
    );
}

/// Partition six unordered pairs by equality, different genes and different arity.
#[test]
fn exact_structural_diversity_counts_equal_distinct_and_shape_mismatch_pairs() {
    let report = exact_structural_diversity(&[
        candidate("a", vec![Real::from(1), Real::from(2)]),
        candidate("b", vec![Real::from(1), Real::from(2)]),
        candidate("c", vec![Real::from(1), Real::from(3)]),
        candidate("d", vec![Real::from(1)]),
    ]);

    assert_eq!(report.candidate_count, 4);
    assert_eq!(report.pair_count, 6);
    assert_eq!(report.identical_pairs, 1);
    assert_eq!(report.distinct_pairs, 2);
    assert_eq!(report.shape_mismatch_pairs, 3);
}

/// Require separate diagnostics for the input index, tree depth, node count and zero divisor.
#[test]
fn gp_real_expr_validates_arity_bloat_and_zero_division_before_eval() {
    let expression = GpRealExpr::Div(
        Box::new(GpRealExpr::Add(
            Box::new(GpRealExpr::Input(2)),
            Box::new(GpRealExpr::Constant(Box::new(Real::from(1)))),
        )),
        Box::new(GpRealExpr::Constant(Box::new(Real::zero()))),
    );

    let report = expression.validate(GpValidationLimits {
        input_arity: 2,
        max_depth: 2,
        max_nodes: 4,
    });

    assert!(!report.is_valid());
    assert!(
        report
            .issues
            .contains(&GpValidationIssue::InputOutOfBounds { input: 2, arity: 2 })
    );
    assert!(report.issues.contains(&GpValidationIssue::DepthExceeded {
        depth: 3,
        max_depth: 2
    }));
    assert!(
        report
            .issues
            .contains(&GpValidationIssue::NodeBudgetExceeded {
                nodes: 5,
                max_nodes: 4
            })
    );
    assert!(report.issues.contains(&GpValidationIssue::DivisionByZero));
}

/// Check explicit zero, uncertain denominator, sparse lookup and successful retry.
#[test]
fn gp_division_preserves_scalar_failures_in_both_input_modes() {
    let expression = GpRealExpr::Div(
        Box::new(GpRealExpr::Input(0)),
        Box::new(GpRealExpr::Input(1)),
    );
    let unresolved = sine_addition_residual();
    assert_eq!(
        Real::zero() / &unresolved,
        Err(hyperreal::Problem::UnknownZero)
    );
    let direct = expression.eval(&[Real::zero(), Real::zero()]);
    let unknown = expression.eval(&[Real::zero(), unresolved.clone()]);
    let inputs = HashMap::from([(0, Real::zero()), (1, unresolved), (2, Real::from(3))]);
    let batch = eval_gp_batch(
        &[
            GpRealExpr::Div(
                Box::new(GpRealExpr::Input(2)),
                Box::new(GpRealExpr::Input(0)),
            ),
            GpRealExpr::Neg(Box::new(expression.clone())),
            GpRealExpr::Div(
                Box::new(GpRealExpr::Input(3)),
                Box::new(GpRealExpr::Input(0)),
            ),
            GpRealExpr::Input(2),
        ],
        &inputs,
    );
    assert_eq!(
        unknown,
        Err(GpValidationIssue::DivisionFailed(
            hyperreal::Problem::UnknownZero
        ))
    );
    let failure = unknown.as_ref().unwrap_err();
    assert_eq!(
        std::error::Error::source(failure)
            .and_then(|source| source.downcast_ref::<hyperreal::Problem>()),
        Some(&hyperreal::Problem::UnknownZero)
    );
    assert_eq!(direct, Err(GpValidationIssue::DivisionByZero));
    assert_eq!(batch[0], direct);
    assert_eq!(batch[1], unknown);
    assert_eq!(batch[2], Err(GpValidationIssue::MissingInput { input: 3 }));
    assert_eq!(batch[3], Ok(Real::from(3)));
    assert_eq!(
        expression.eval(&[Real::from(6), Real::from(2)]),
        Ok(Real::from(3))
    );
}

/// Validate the supported arithmetic tree and evaluate (3 + 2) × 4.
#[test]
fn gp_real_expr_evaluates_exactly_after_validation() {
    let expression = GpRealExpr::Mul(
        Box::new(GpRealExpr::Add(
            Box::new(GpRealExpr::Input(0)),
            Box::new(GpRealExpr::Constant(Box::new(Real::from(2)))),
        )),
        Box::new(GpRealExpr::Input(1)),
    );
    let report = expression.validate(GpValidationLimits {
        input_arity: 2,
        max_depth: 4,
        max_nodes: 7,
    });

    assert!(report.is_valid());
    assert_eq!(
        expression.eval(&[Real::from(3), Real::from(4)]).unwrap(),
        Real::from(20)
    );
}

/// Keep the observed value for slot zero and return a missing-input error for slot one.
#[test]
fn gp_batch_keeps_sparse_inputs_missing_instead_of_filling_zero() {
    let expressions = [GpRealExpr::Input(0), GpRealExpr::Input(1)];
    let inputs = HashMap::from([(0, Real::from(7))]);
    let results = eval_gp_batch(&expressions, &inputs);

    assert_eq!(results[0], Ok(Real::from(7)));
    assert_eq!(
        results[1],
        Err(GpValidationIssue::MissingInput { input: 1 })
    );
}

/// Check the square oracle’s bound ID, exact value, cost, cache label and replay metadata.
#[test]
fn black_box_oracle_reports_cache_cost_dependencies_and_replay_hooks() {
    let candidate = candidate("oracle", vec![Real::from(4)]);
    let report = evaluate_candidate_with_oracle(&SquareOracle, &candidate).unwrap();

    assert!(report.fitness.is_promotable());
    assert!(report.fitness.surrogate_stage.is_none());
    assert_eq!(report.fitness.replay, ReplayStatus::Accepted);
    assert_eq!(report.cost, EvaluationCost::one_call());
    assert_eq!(
        report.cache_key,
        Some(EvaluationCacheKey("square:oracle".into()))
    );
    assert_eq!(
        report.dependencies,
        vec![ConstructionDependency("fixture-domain".into())]
    );
    assert_eq!(report.replay_hooks[0].domain, "fixture");
    assert_eq!(
        report.fitness.value,
        FitnessValue::Scalar(Box::new(Real::from(16)))
    );
}

/// Attach a screening stage to an accepted domain claim. The stage still
/// qualifies this score until an independent direct evaluation supplies it.
struct ScreenedSquare {
    /// Whether the proposal used a lossy representation.
    lossy: bool,
}

impl FitnessOracle for ScreenedSquare {
    /// Reuse the direct fixture's subject, replay claim and cost.
    fn evaluate(&self, candidate: &Candidate) -> BlackBoxEvaluationReport {
        let mut report = SquareOracle.evaluate(candidate);
        report.fitness.surrogate_stage = Some(Box::new(SurrogateStage {
            name: "screen".into(),
            lossy: self.lossy,
        }));
        report
    }
}

/// Keep a screened score out of both archive paths even after extracting it
/// from the oracle result. A direct reevaluation may then prune the frontier.
#[test]
fn surrogate_cannot_enter_or_prune_an_archive() {
    for lossy in [true, false] {
        let proposal = candidate("proposed", vec![Real::zero()]);
        let screened =
            evaluate_candidate_with_oracle(&ScreenedSquare { lossy }, &proposal).unwrap();
        assert!(!screened.fitness.is_promotable());
        assert_eq!(
            screened.fitness.surrogate_stage.as_ref().unwrap().lossy,
            lossy
        );
        let mut score = screened.fitness;
        assert_eq!(score.replay, ReplayStatus::Accepted);
        let mut archive = Archive::default();
        assert!(!archive.insert_replayed(score.clone()));
        assert!(archive.reports().is_empty());

        let mut incumbent = square_fitness(&candidate("current", vec![Real::one()]));
        incumbent.value = FitnessValue::Pareto(vec![Real::one()]);
        let direction = FitnessDirection::Minimize;
        assert!(archive.insert_non_dominated(incumbent.clone(), direction));
        score.value = FitnessValue::Pareto(vec![Real::zero()]);
        assert!(!archive.insert_non_dominated(score, direction));
        assert_eq!(archive.reports(), [incumbent]);
        let mut replayed = evaluate_candidate_with_oracle(&SquareOracle, &proposal)
            .unwrap()
            .fitness;
        replayed.value = FitnessValue::Pareto(vec![Real::zero()]);
        assert!(archive.insert_non_dominated(replayed.clone(), direction));
        assert_eq!(archive.reports(), [replayed]);
    }
}

/// Selection must skip the lower screened score, including repeated visits.
#[test]
fn surrogate_cannot_win_selection_or_tournament() {
    let candidates = [
        candidate("proposal", vec![Real::zero()]),
        candidate("direct", vec![Real::one()]),
    ];
    let screened = ScreenedSquare { lossy: true }
        .evaluate(&candidates[0])
        .fitness;
    let reports = [screened, square_fitness(&candidates[1])];
    let direction = FitnessDirection::Minimize;
    let winner = select_exact_best(&candidates, &reports, direction).unwrap();
    assert_eq!(winner.fitness, reports[1]);
    assert_eq!(winner.inspected, 2);
    assert_eq!(
        select_tournament_by_indices(&candidates, &reports, &[0, 0], direction),
        Err(SelectionError::NoAcceptedReplay)
    );
}

/// Neither an initial screen nor an improving screened neighbor may enter
/// the accepted history of either deterministic search strategy.
#[test]
fn surrogate_cannot_seed_or_advance_a_climb() {
    let initial = candidate("initial", vec![Real::one()]);
    let screen = ScreenedSquare { lossy: false };
    for strategy in [
        HillClimbPolicy::first_improvement,
        HillClimbPolicy::best_improvement,
    ] {
        let policy = strategy(Real::one(), 1);
        let direction = FitnessDirection::Minimize;
        let result = hill_climb_exact(initial.clone(), &policy, direction, |c| {
            if c.id == initial.id {
                square_fitness(c)
            } else {
                screen.evaluate(c).fitness
            }
        })
        .unwrap();
        assert_eq!(result.accepted_reports, [square_fitness(&initial)]);
        assert_eq!(result.final_candidate, initial);
        assert_eq!((result.evaluations, result.accepted_steps), (3, 0));
        let blocked = hill_climb_exact(initial.clone(), &policy, direction, |c| {
            screen.evaluate(c).fitness
        })
        .unwrap();
        assert_eq!(blocked.reason, HillClimbStopReason::InitialReplayRejected);
        assert_eq!(blocked.evaluations, 1);
        assert!(blocked.accepted_reports.is_empty());
        assert_eq!(blocked.final_fitness, screen.evaluate(&initial).fitness);
    }
}

/// Neither side of a deterministic annealing comparison can use a screen.
#[test]
fn surrogate_cannot_decide_an_annealing_move() {
    let policy = SimulatedAnnealingPolicy {
        initial_temperature: Real::one(),
        cooling_ratio: Real::one(),
    };
    let direct = square_fitness(&candidate("direct", vec![Real::one()]));
    let screened = ScreenedSquare { lossy: true }
        .evaluate(&candidate("screen", vec![Real::zero()]))
        .fitness;
    for (current, neighbor) in [(&direct, &screened), (&screened, &direct)] {
        assert_eq!(
            classify_simulated_annealing_neighbor(
                current,
                neighbor,
                &policy,
                FitnessDirection::Minimize
            ),
            AnnealingAcceptance::RejectUncertifiedReplay
        );
    }
}

/// Keep the lossy screen’s decision to send a proposal for domain replay.
#[test]
fn surrogate_screening_promotes_only_to_replay() {
    let report = SurrogateScreenReport {
        candidate: id("candidate"),
        stage: SurrogateStage {
            name: "cheap-float-screen".into(),
            lossy: true,
        },
        decision: SurrogateDecision::PromoteToReplay,
        cache_key: Some(EvaluationCacheKey("surrogate:candidate".into())),
    };

    assert_eq!(report.candidate, id("candidate"));
    assert_eq!(report.decision, SurrogateDecision::PromoteToReplay);
    assert!(report.stage.lossy);
}

/// Check the solver replay hook, target-derived cache label and unresolved report.
#[test]
fn domain_replay_manifest_names_hyper_owner_without_taking_domain_truth() {
    let manifest = domain_replay_manifest(
        id("seed"),
        DomainReplayTarget::Hypersolve,
        "residual-block-7",
    );

    assert_eq!(manifest.hook.domain, "hypersolve");
    assert_eq!(manifest.hook.target, "residual-block-7");
    assert_eq!(
        manifest.cache_key,
        Some(EvaluationCacheKey("domain-replay:residual-block-7".into()))
    );

    let report = DomainReplayReport {
        manifest,
        status: ReplayStatus::Unknown,
        evidence: vec!["interval proof pending".into()],
    };
    assert!(!report.is_accepted());
    assert!(report.needs_followup());
}

proptest! {
    /// Accept generated nonempty text and reject the empty identifier.
    #[test]
    fn empty_candidate_ids_are_rejected(id in "\\PC*") {
        if id.is_empty() {
            prop_assert!(CandidateId::new(id).is_err());
        } else {
            prop_assert!(CandidateId::new(id).is_ok());
        }
    }

    /// Order two integer intervals separated by a positive generated gap in both directions.
    #[test]
    fn generated_disjoint_interval_ordering_is_exact(
        left_low in -100_i16..=100,
        left_width in 0_i16..=20,
        gap in 1_i16..=20,
        right_width in 0_i16..=20,
    ) {
        let left_high = left_low + left_width;
        let right_low = left_high + gap;
        let right_high = right_low + right_width;
        let left = FitnessInterval::new(
            Real::from(i64::from(left_low)),
            Real::from(i64::from(left_high)),
        );
        let right = FitnessInterval::new(
            Real::from(i64::from(right_low)),
            Real::from(i64::from(right_high)),
        );

        prop_assert_eq!(
            left.compare(&right, FitnessDirection::Minimize),
            FitnessIntervalComparison::Better
        );
        prop_assert_eq!(
            left.compare(&right, FitnessDirection::Maximize),
            FitnessIntervalComparison::Worse
        );
    }

    /// Reach zero from each sampled integer with enough unit-step scans to classify its neighbors.
    #[test]
    fn generated_integer_square_hill_climb_reaches_zero(start in -20_i16..=20) {
        let policy = HillClimbPolicy::best_improvement(Real::from(1), usize::from(start.unsigned_abs()) + 2);
        let report = hill_climb_exact(
            candidate("generated", vec![Real::from(i64::from(start))]),
            &policy,
            FitnessDirection::Minimize,
            square_fitness,
        ).unwrap();

        prop_assert_eq!(report.reason, HillClimbStopReason::LocalOptimum);
        prop_assert_eq!(report.final_candidate.genome.genes, vec![Real::from(0)]);
    }

    /// Compare both child coordinates with the independently requested signed increment.
    #[test]
    fn generated_exact_delta_mutation_changes_only_one_gene(
        a in -20_i16..=20,
        b in -20_i16..=20,
        index in 0_usize..2,
        delta in -10_i16..=10,
    ) {
        let base = candidate("base", vec![Real::from(i64::from(a)), Real::from(i64::from(b))]);
        let mutated = mutate_exact_delta(
            &base,
            index,
            Real::from(i64::from(delta)),
            id("generated-mutated"),
        ).unwrap();

        for gene_index in 0..2 {
            let expected = if gene_index == index {
                base.genome.genes[gene_index].clone() + Real::from(i64::from(delta))
            } else {
                base.genome.genes[gene_index].clone()
            };
            prop_assert_eq!(mutated.genome.genes[gene_index].clone(), expected);
        }
    }

    /// Check that each returned square report carries its input ID in its cache and replay labels.
    #[test]
    fn generated_oracle_cache_keys_replay_candidate_ids(value in -20_i16..=20) {
        let candidate = candidate(&format!("oracle-{value}"), vec![Real::from(i64::from(value))]);
        let report = evaluate_candidate_with_oracle(&SquareOracle, &candidate).unwrap();

        prop_assert_eq!(
            report.cache_key.clone(),
            Some(EvaluationCacheKey(format!("square:oracle-{value}")))
        );
        prop_assert_eq!(report.replay_hooks[0].target.as_str(), candidate.id.as_str());
        prop_assert!(report.fitness.is_promotable());
    }
}

/// A sole interval needs one endpoint comparison. Pairwise ranking must avoid a second admission pass.
#[cfg(feature = "dispatch-trace")]
#[test]
fn interval_selection_checks_bounds_once_per_compared_operand() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let candidates = [candidate("a", vec![]), candidate("b", vec![])];
    let reports = [("a", 1, 2), ("b", 3, 4)].map(|(name, lower, upper)| FitnessReport {
        candidate: id(name),
        value: FitnessValue::Interval(Box::new(FitnessInterval::new(lower.into(), upper.into()))),
        replay: ReplayStatus::Accepted,
        surrogate_stage: None,
        evidence: Vec::new(),
    });
    for (count, comparisons) in [(2, 5), (1, 1)] {
        reset();
        let winner = with_recording(|| {
            select_exact_best(
                &candidates[..count],
                &reports[..count],
                FitnessDirection::Minimize,
            )
        })
        .unwrap();
        let trace = take_trace();
        assert_eq!(winner.candidate, candidates[0]);
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(trace.correlation_summary().dispatch_events, comparisons);
    }
}

/// A surrogate cannot trigger a predicate on malformed bounds or bypass the
/// subject check. The direct scalar wins without any ranking work.
#[cfg(feature = "dispatch-trace")]
#[test]
fn screening_precedes_ranking_but_follows_identity_checks() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let candidates = [
        candidate("direct", vec![Real::one()]),
        candidate("screened", vec![Real::zero()]),
    ];
    let mut screened = ScreenedSquare { lossy: true }
        .evaluate(&candidates[1])
        .fitness;
    screened.value =
        FitnessValue::Interval(Box::new(FitnessInterval::new(Real::one(), Real::zero())));
    let mut reports = [square_fitness(&candidates[0]), screened];
    reset();
    let winner =
        with_recording(|| select_exact_best(&candidates, &reports, FitnessDirection::Minimize))
            .unwrap();
    assert_eq!(take_trace().correlation_summary().dispatch_events, 0);
    assert_eq!(winner.fitness, reports[0]);
    reports[1].candidate = id("wrong");
    assert_eq!(
        select_exact_best(&candidates, &reports, FitnessDirection::Minimize),
        Err(SelectionError::CandidateReportIdMismatch { index: 1 })
    );
}
