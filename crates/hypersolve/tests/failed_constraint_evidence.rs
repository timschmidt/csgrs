//! Check diagnostic queries after public row or probe edits leave the replay totals stale.

use hypersolve::{
    Constraint, EvaluationContext, Expr, FailedConstraintRemovalStatus, FailedConstraintStatus,
    Problem, SketchEntityHandle, SketchSolveProblem, diagnose_failed_constraints,
    diagnose_sketch_failed_constraints, search_failed_constraint_minimal_removals,
    search_failed_constraint_pair_removals, search_failed_constraint_set_removals,
    search_failed_constraint_single_removals,
};

/// Each constant nonzero equality blocks independently, so all rows must be removed.
fn contradictions(count: usize) -> Problem {
    let mut problem = Problem::default();
    for i in 0..count {
        problem.add_constraint(Constraint::equality(format!("miss {i}"), Expr::int(1)));
    }
    problem
}

/// Replace the only diagnostic by one with the opposite blocking status, in both directions.
#[test]
fn generic_queries_follow_current_diagnostics() {
    let ctx = EvaluationContext::default();
    let mut duplicate = Problem::default();
    duplicate.add_constraint(Constraint::equality("always zero", Expr::zero()));
    let mut redundant = diagnose_failed_constraints(&duplicate.analyze(), &ctx);
    let mut blocked = diagnose_failed_constraints(&contradictions(1).analyze(), &ctx);
    assert!(redundant.only_rank_redundancy());
    assert_eq!(
        blocked.rows[0].status,
        FailedConstraintStatus::CertifiedContradiction
    );
    std::mem::swap(&mut redundant.rows, &mut blocked.rows);
    assert!(redundant.has_blocking_rows());
    assert!(!redundant.only_rank_redundancy());
    assert!(!blocked.has_blocking_rows());
    assert!(!blocked.only_rank_redundancy());
    redundant.rows.clear();
    assert!(!redundant.has_blocking_rows());
    assert!(!redundant.only_rank_redundancy());
}

/// A contradictory total cannot support the stronger claim that all rows are redundant.
#[test]
fn generic_redundancy_requires_consistent_totals() {
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality("zero", Expr::zero()));
    let report = diagnose_failed_constraints(&problem.analyze(), &EvaluationContext::default());
    assert!(report.only_rank_redundancy());
    for field in 0..7 {
        let mut edited = report.clone();
        match field {
            0 => edited.blocking_rows = 1,
            1 => edited.certified_contradictions = 1,
            2 => edited.certified_candidate_violations = 1,
            3 => edited.rank_redundant_rows = 0,
            4 => edited.did_not_converge_only_rows = 1,
            5 => edited.replay_failure_rows = 1,
            _ => edited.bounded_unknown_rows = 1,
        }
        assert!(!edited.has_blocking_rows());
        assert!(!edited.only_rank_redundancy(), "counter {field}");
    }
}

/// A missing point prevents lowering. Its row must still block after replacing a redundant row.
#[test]
fn sketch_queries_follow_current_source_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", 0.into(), 0.into());
    let b = sketch.add_point2d("b", 0.into(), 0.into());
    sketch.add_points_coincident("first", a, b);
    sketch.add_points_coincident("second", a, b);
    let mut redundant = diagnose_sketch_failed_constraints(&sketch);
    assert!(redundant.only_rank_redundancy());
    redundant.lowering_failure_rows = 1;
    assert!(!redundant.only_rank_redundancy());
    redundant.lowering_failure_rows = 0;
    redundant.exact_failure_rows = 1;
    assert!(!redundant.only_rank_redundancy());
    redundant.exact_failure_rows = 0;

    sketch.add_points_coincident("missing", a, SketchEntityHandle(999));
    let mut blocked = diagnose_sketch_failed_constraints(&sketch);
    assert_eq!(blocked.lowering_failure_rows, 1);
    let missing = blocked
        .rows
        .iter()
        .find(|row| row.failed.is_none())
        .unwrap();
    redundant.rows[0] = missing.clone();
    assert!(!redundant.only_rank_redundancy());
    assert!(redundant.has_blocking_rows());
    blocked.rows.clear();
    assert!(!blocked.has_blocking_rows());
    assert!(!blocked.only_rank_redundancy());
}

/// A single clearing trial is evidence even if the count changes. Dropping it removes the witness.
#[test]
fn single_resolution_requires_a_current_clearing_probe() {
    let mut report = search_failed_constraint_single_removals(
        &contradictions(1).analyze(),
        &EvaluationContext::default(),
    );
    assert!(report.has_single_removal_resolution());
    report.clearing_single_removals = 0;
    assert!(report.has_single_removal_resolution());
    report.clearing_single_removals = 1;
    report.probes.clear();
    assert!(!report.has_single_removal_resolution());
}

/// A pair of misses requires both indices and a retained clearing outcome.
#[test]
fn pair_resolution_requires_a_current_clearing_probe() {
    let mut report = search_failed_constraint_pair_removals(
        &contradictions(2).analyze(),
        &EvaluationContext::default(),
    );
    assert!(report.has_pair_removal_resolution());
    report.probes[0].removal_status =
        FailedConstraintRemovalStatus::StillBlocking { blocking_rows: 1 };
    assert!(!report.has_pair_removal_resolution());
    report.probes.clear();
    assert!(!report.has_pair_removal_resolution());
}

/// The only clearing pair is outside a reduced one-row bound. Its singletons cannot replace it.
#[test]
fn set_resolution_requires_a_current_in_bound_probe() {
    let mut report = search_failed_constraint_set_removals(
        &contradictions(2).analyze(),
        &EvaluationContext::default(),
        2,
    );
    assert_eq!(report.probes.len(), 3);
    assert!(report.has_removal_resolution());
    report.max_cardinality = 1;
    assert!(!report.has_removal_resolution());
    report.max_cardinality = 2;
    report.probes.pop();
    assert!(!report.has_removal_resolution());
}

/// The recorded minimum must be in range and supported by a clearing set of that size.
#[test]
fn minimal_resolution_requires_a_matching_clearing_probe() {
    let mut report = search_failed_constraint_minimal_removals(
        &contradictions(2).analyze(),
        &EvaluationContext::default(),
        2,
    );
    assert_eq!(report.minimal_cardinality, Some(2));
    assert!(report.has_minimal_removal_resolution());
    report.minimal_cardinality = Some(1);
    assert!(!report.has_minimal_removal_resolution());
    report.minimal_cardinality = Some(2);
    report.max_cardinality = 1;
    assert!(!report.has_minimal_removal_resolution());
    report.max_cardinality = 2;
    report.probes.clear();
    assert!(!report.has_minimal_removal_resolution());
}

/// Repeating a source row cannot supply two distinct deactivations, even with a clearing label.
#[test]
fn repeated_source_indices_cannot_witness_a_pair() {
    let problem = contradictions(2);
    let analysis = problem.analyze();
    let ctx = EvaluationContext::default();
    let mut pair = search_failed_constraint_pair_removals(&analysis, &ctx);
    let mut sets = search_failed_constraint_set_removals(&analysis, &ctx, 2);
    let mut minimal = search_failed_constraint_minimal_removals(&analysis, &ctx, 2);
    pair.probes[0].second_constraint_index = pair.probes[0].first_constraint_index;
    sets.probes.last_mut().unwrap().constraint_indices = vec![0, 0];
    minimal.probes[0].constraint_indices = vec![0, 0];
    assert!(!pair.has_pair_removal_resolution());
    assert!(!sets.has_removal_resolution());
    assert!(!minimal.has_minimal_removal_resolution());
}
