//! Pin evidence from each preprocessing pass independently of numerical steps.

use super::*;
use crate::{Constraint, DirectSolveError, Expr, test_support::terminal_zero};
use ProposalPreprocessingFailure::*;

/// Request all seed passes without taking a numerical direction.
fn preprocess(problem: Problem) -> ProposalPreprocessingReport {
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..Default::default()
    };
    let result = run_proposal(SolverState { problem, config });
    assert_eq!(result.reason, ConvergenceReason::MaxIterations);
    assert!(result.linear_reports.is_empty());
    assert!(result.preprocessing.requested);
    result.preprocessing
}

/// Give two constraints the same symbols so the class needs an offset proof.
fn two_variables() -> (Problem, Expr, Expr) {
    let mut problem = Problem::default();
    problem.add_variable("x", 7.into());
    problem.add_variable("y", 8.into());
    (
        problem,
        Expr::anonymous_symbol(SymbolId(0)),
        Expr::anonymous_symbol(SymbolId(1)),
    )
}

/// A proved empty root set supplies no assignment to reject.
#[test]
fn no_real_roots_are_separate_from_rejected_seeds() {
    let (mut problem, x, _) = two_variables();
    problem.add_constraint(Constraint::equality("empty", x.powi(2) + Expr::int(1)));
    let report = preprocess(problem);
    assert_eq!(report.quadratic_soluble_alone_rows, 1);
    assert!(report.completed());
    assert_eq!(report.no_real_root_rows, 1);
    assert_eq!(report.quadratic_seed_assignments, 0);
    assert_eq!(report.rejected_quadratic_seed_assignments, 0);
}

/// Discovering both edges does not make their contradictory offsets usable.
#[test]
fn inconsistent_offsets_block_substitution_seeding() {
    let (mut problem, x, y) = two_variables();
    let diff = x - y;
    problem.add_constraint(Constraint::equality("same", diff.clone()));
    problem.add_constraint(Constraint::equality("different", diff - Expr::int(1)));
    let report = preprocess(problem);
    assert_eq!(report.equality_substitutions, 2);
    assert_eq!(report.substitution_seed_assignments, 0);
    assert!(!report.completed());
    let [SubstitutionValidation(validation)] = report.failures.as_slice() else {
        panic!("{report:?}")
    };
    assert!(validation.has_inconsistency());
    assert!(!validation.has_undecided_offsets());
}

/// A real identity can be beyond the refinement budget. Preserve the graph
/// evidence without claiming that the offsets contradict each other.
#[test]
fn undecided_offsets_remain_distinct_from_inconsistency() {
    let (mut problem, x, y) = two_variables();
    let diff = x - y;
    problem.add_constraint(Constraint::equality("same", diff.clone()));
    problem.add_constraint(Constraint::equality(
        "identity",
        diff - Expr::real(terminal_zero()),
    ));
    let report = preprocess(problem);
    assert_eq!(report.equality_substitutions, 2);
    assert_eq!(report.substitution_seed_assignments, 0);
    assert!(!report.completed());
    let [SubstitutionValidation(validation)] = report.failures.as_slice() else {
        panic!("{report:?}")
    };
    assert!(validation.has_undecided_offsets());
    assert!(!validation.has_inconsistency());
}

/// Exercise both radical formulas twice. The affine anchor and substitution
/// still seed their variables even though neither quadratic batch finishes.
#[test]
fn radical_failure_keeps_each_pass_and_prior_counts() {
    for shift in [0, 1] {
        let (mut problem, x, y) = two_variables();
        problem.add_constraint(Constraint::equality("anchor", x.clone()));
        problem.add_constraint(Constraint::equality("link", x - y.clone()));
        problem.add_constraint(Constraint::equality(
            "unknown",
            (y - Expr::int(shift)).powi(2) + Expr::real(terminal_zero()),
        ));
        for _ in 0..2 {
            let report = preprocess(problem.clone());
            let cause = DirectSolveError::SquareRootFailed {
                constraint_index: 2,
                source: hyperreal::Problem::Exhausted,
            };
            assert!(!report.completed());
            assert_eq!(
                report.failures,
                [QuadraticDiscovery(cause.clone()), QuadraticSeeding(cause)]
            );
            assert_eq!(report.affine_soluble_alone_rows, 1);
            assert_eq!(report.affine_seed_assignments, 1);
            assert_eq!(report.equality_substitutions, 1);
            assert_eq!(report.substitution_seed_assignments, 2);
            assert_eq!(report.quadratic_soluble_alone_rows, 0);
            assert_eq!(report.quadratic_seed_assignments, 0);
            assert_eq!(report.no_real_root_rows, 0);
            assert_eq!(report.rejected_quadratic_seed_assignments, 0);
        }
    }
}

/// Discovery stops on an unknown affine coefficient. The quadratic pass
/// still finds and installs the repeated root of an independent equation.
#[test]
fn first_discovery_failure_does_not_hide_later_passes() {
    let (mut problem, x, y) = two_variables();
    problem.add_constraint(Constraint::equality(
        "coefficient",
        Expr::real(terminal_zero()) * y,
    ));
    problem.add_constraint(Constraint::equality("independent", x.powi(2)));
    let report = preprocess(problem);
    let cause = DirectSolveError::UnknownCoefficientSign {
        constraint_index: 0,
        variable_column: 1,
    };
    assert_eq!(
        report.failures,
        [
            SubstitutionDiscovery(cause.clone()),
            AffineSeeding(cause.clone()),
            SubstitutionSeeding(cause)
        ]
    );
    assert_eq!(report.quadratic_soluble_alone_rows, 0);
    assert_eq!(report.quadratic_seed_assignments, 1);
}

/// The affine assignment does not mask an empty root set. The two real
/// roots of the other equation contribute one skipped row, even on retry.
#[test]
fn empty_and_ambiguous_quadratics_have_disjoint_counts() {
    let (mut problem, x, y) = two_variables();
    problem.add_constraint(Constraint::equality("seed", x.clone()));
    problem.add_constraint(Constraint::equality(
        "empty",
        (x - Expr::int(1)).powi(2) + Expr::real(terminal_zero() + Real::one()),
    ));
    problem.add_constraint(Constraint::equality("ambiguous", y.powi(2) - Expr::int(4)));
    for _ in 0..2 {
        let report = preprocess(problem.clone());
        assert!(report.completed());
        assert_eq!(report.affine_seed_assignments, 1);
        assert_eq!(report.quadratic_soluble_alone_rows, 2);
        assert_eq!(report.no_real_root_rows, 1);
        assert_eq!(report.rejected_quadratic_seed_assignments, 1);
        assert_eq!(report.quadratic_seed_assignments, 0);
    }
}

/// A loose numerical threshold allows convergence even when the two
/// substitutions cannot both hold. An unseeded attempt skips the graph.
#[test]
fn numerical_convergence_is_independent_of_preprocessing() {
    let (mut problem, x, y) = two_variables();
    let diff = x - y;
    problem.add_constraint(Constraint::equality("same", diff.clone()));
    problem.add_constraint(Constraint::equality("different", diff - Expr::int(1)));
    for proposal_engine in [
        ProposalEngineKind::DampedLeastSquares,
        ProposalEngineKind::SeededDampedLeastSquares,
    ] {
        let report = run_proposal(SolverState {
            problem: problem.clone(),
            config: SolverConfig {
                proposal_engine,
                residual_tolerance: Real::from(3),
                ..Default::default()
            },
        });
        assert_eq!(report.reason, ConvergenceReason::Converged);
        assert_eq!(report.iterations, 0);
        let seeded = proposal_engine == ProposalEngineKind::SeededDampedLeastSquares;
        assert_eq!(report.preprocessing.requested, seeded);
        assert_eq!(report.preprocessing.completed(), !seeded);
        if seeded {
            assert!(matches!(report.preprocessing.failures.as_slice(),
                [SubstitutionValidation(validation)] if validation.has_inconsistency()));
        } else {
            assert_eq!(
                report.preprocessing,
                ProposalPreprocessingReport::not_requested()
            );
        }
    }
}

/// Recording a failure or a proved empty set must not repeat scalar work.
/// Keep both the successful and rejected two-edge class traversals pinned.
#[cfg(feature = "dispatch-trace")]
#[test]
fn evidence_preserves_scalar_dispatch() {
    use hyperreal::dispatch_trace;
    for (offset, events) in [(None, 242), (Some(0), 165), (Some(1), 157)] {
        let (mut problem, x, y) = two_variables();
        if let Some(value) = offset {
            let diff = x - y;
            problem.add_constraint(Constraint::equality("edge", diff.clone()));
            problem.add_constraint(Constraint::equality("edge2", diff - Expr::int(value)));
        } else {
            problem.add_constraint(Constraint::equality("q", x.powi(2) + Expr::int(1)));
        }
        let state = SolverState {
            problem,
            config: SolverConfig {
                proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
                max_iterations: 0,
                ..Default::default()
            },
        };
        dispatch_trace::reset();
        let report = dispatch_trace::with_recording(|| run_proposal(state.clone()));
        let trace = dispatch_trace::take_trace().correlation_summary();
        assert_eq!(report.preprocessing.completed(), offset != Some(1));
        assert_eq!(trace.dispatch_events, events);
        assert_eq!(trace.approximation_events, 0);
    }
}
