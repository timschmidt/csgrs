//! Exercise direct construction, replay, branch selection and active-set consumers.

use super::*;
use crate::test_support::terminal_zero;
use crate::{
    ActiveSetQuadraticRegenerationConfig, ActiveSetQuadraticRegenerationStatus, Constraint,
    ExactBranchStatus, Expr, Problem, context_from_problem,
    enumerate_direct_univariate_quadratic_branches, regenerate_active_set_quadratic_candidates,
};

/// Put the quadratic after an inactive row. A shift of one forces the discriminant
/// formula. A shift of zero uses the signed pair from the ratio of coefficients.
fn equation(shift: i64, offset: Real) -> Problem {
    let mut problem = Problem::default();
    problem.add_variable("x", 7.into());
    let mut inactive = Constraint::equality("inactive", Expr::int(1));
    inactive.active = false;
    problem.add_constraint(inactive);
    let x = Expr::anonymous_symbol(SymbolId(0));
    problem.add_constraint(Constraint::equality(
        "square plus offset",
        (x - Expr::int(shift)).powi(2) + Expr::real(offset),
    ));
    problem
}

/// Sine addition makes the offset exactly one. No real square is minus one.
/// Each consumer gets a fresh expression so earlier calls cannot supply its sign.
fn check_negative(shift: i64) {
    for consumer in 0..4 {
        let p = equation(shift, terminal_zero() + Real::one());
        let a = p.analyze();
        let base = context_from_problem(&p);
        for _ in 0..2 {
            match consumer {
                0 => {
                    let rows = solve_direct_univariate_quadratic_equalities(&a).unwrap();
                    assert_eq!(rows.len(), 1);
                    assert_eq!(rows[0].constraint_index, 1);
                    assert_eq!(rows[0].symbol, SymbolId(0));
                    assert!(rows[0].roots.is_empty());
                }
                1 => {
                    let reports = certify_direct_univariate_quadratic_roots(&a, &base).unwrap();
                    assert_eq!(reports.len(), 1);
                    let row = &reports[0];
                    assert_eq!(row.constraint_index, 1);
                    assert_eq!(row.status, DirectQuadraticCandidateStatus::NoRealRoots);
                    assert!(
                        row.root.is_none()
                            && row.root_index.is_none()
                            && row.certification.is_none()
                    );
                }
                2 => {
                    let report = enumerate_direct_univariate_quadratic_branches(&a, &base);
                    assert_eq!(report.no_real_root_rows, 1);
                    assert_eq!(report.unsupported_rows, 0);
                    assert_eq!(report.construction_failures, 0);
                    assert_eq!(report.branches.len(), 1);
                    let row = &report.branches[0];
                    assert_eq!(row.status, ExactBranchStatus::NoRealRoots);
                    assert_eq!(row.constraint_index, 1);
                    assert_eq!(row.symbol, Some(SymbolId(0)));
                    assert!(
                        row.root.is_none()
                            && row.root_index.is_none()
                            && row.certification.is_none()
                    );
                    assert!(!report.has_certified_branch());
                }
                _ => {
                    let report = regenerate_active_set_quadratic_candidates(
                        &a,
                        &base,
                        &[false, true],
                        ActiveSetQuadraticRegenerationConfig::default(),
                    );
                    assert_eq!(
                        report.status,
                        ActiveSetQuadraticRegenerationStatus::NoRealRoots {
                            constraint_index: 1
                        }
                    );
                    assert!(report.direct_error.is_none());
                    assert!(report.candidates.is_empty());
                    assert!(report.direct_solutions[0].roots.is_empty());
                }
            }
            assert_eq!(base.bindings()[&SymbolId(0)], Real::from(7));
        }
    }
}

/// A sign proof from the square root of `-c/a` establishes an empty real root set.
#[test]
fn negative_ratio_is_not_a_construction_failure() {
    check_negative(0);
}

/// A sign proof from the square root of `b² - 4ac` also establishes emptiness.
#[test]
fn negative_discriminant_is_not_a_construction_failure() {
    check_negative(1);
}

/// An existential claim needs a current root and a satisfied replay of its own equality.
#[test]
fn branch_claim_requires_current_evidence() {
    let p = equation(1, Real::zero());
    let original =
        enumerate_direct_univariate_quadratic_branches(&p.analyze(), &context_from_problem(&p));
    assert!(original.has_certified_branch());
    for change in 0..8 {
        let mut report = original.clone();
        let branch = &mut report.branches[0];
        match change {
            0 => branch.root = None,
            1 => branch.root_index = None,
            2 => branch.symbol = None,
            3 => branch.status = ExactBranchStatus::ReplayRejected,
            4 => branch.certification = None,
            5 => branch.constraint_index = 0,
            6 => branch.certification.as_mut().unwrap().rows[0].signed_residual = None,
            _ => report.branches.clear(),
        }
        assert!(!report.has_certified_branch(), "mutation {change}");
    }
}

/// A square solution loses its completeness when assignments or source rows are lost.
#[test]
fn solved_requires_a_complete_square_report() {
    let mut p = Problem::default();
    assert!(solve_direct_affine_system(&p.analyze()).solved());
    for i in 0..2 {
        p.add_variable("v", Real::zero());
        p.add_constraint(Constraint::equality(
            "row",
            Expr::anonymous_symbol(SymbolId(i)),
        ));
    }
    let original = solve_direct_affine_system(&p.analyze());
    assert!(original.solved());
    let mut reordered = original.clone();
    reordered.assignments.reverse();
    assert!(reordered.solved());
    for change in 0..6 {
        let mut report = original.clone();
        match change {
            0 => report.assignments.truncate(1),
            1 => report.constraint_indices.clear(),
            2 => report.equality_rows = 1,
            3 => report.variable_count = 1,
            4 => report.constraint_indices[1] = 0,
            _ => report.assignments[1].symbol = SymbolId(0),
        }
        assert!(!report.solved(), "mutation {change}");
    }
}

/// An unanchored class is allowed. An inconsistent or undecided row cannot
/// disappear behind the original totals after a report is edited.
#[test]
fn consistency_checks_each_class_outcome() {
    let classes = equality_substitution_classes(&[EqualitySubstitution {
        constraint_index: 0,
        left: SymbolId(0),
        right: SymbolId(1),
        offset: Real::one(),
    }])
    .unwrap();
    let mut ctx = EvaluationContext::default();
    let skipped = apply_equality_substitution_classes(&mut ctx, &classes);
    assert!(skipped.all_consistent());
    assert_eq!(skipped.skipped_classes, 1);
    ctx.bind(SymbolId(1), Real::zero());
    let original = apply_equality_substitution_classes(&mut ctx, &classes);
    assert!(original.all_consistent());
    for change in 0..5 {
        let mut report = original.clone();
        match change {
            0 => {
                report.rows[0].status =
                    EqualitySubstitutionClassApplicationStatus::InconsistentBoundMember {
                        symbol: SymbolId(0),
                        expected: Real::one(),
                        actual: Real::zero(),
                    }
            }
            1 => {
                report.rows[0].status =
                    EqualitySubstitutionClassApplicationStatus::UndecidedBoundMember {
                        symbol: SymbolId(0),
                        expected: Real::one(),
                        actual: terminal_zero() + Real::one(),
                    }
            }
            2 => report.rows[0].applied_symbols.clear(),
            3 => report.skipped_classes = 1,
            _ => report.applied_bindings = usize::MAX,
        }
        assert!(!report.all_consistent(), "mutation {change}");
    }
}

/// An undecided sine identity leaves the radical open. Neither formula can
/// claim an empty root set. Row-local enumeration still visits a later square.
#[test]
fn exhausted_sign_is_retained_across_consumers() {
    for shift in [0, 1] {
        let mut p = equation(shift, terminal_zero());
        let x = Expr::anonymous_symbol(SymbolId(0));
        p.add_constraint(Constraint::equality("later", x.powi(2)));
        let a = p.analyze();
        let base = context_from_problem(&p);
        let failure = DirectSolveError::SquareRootFailed {
            constraint_index: 1,
            source: ScalarError::Exhausted,
        };
        assert_eq!(
            std::error::Error::source(&failure)
                .unwrap()
                .downcast_ref::<ScalarError>(),
            Some(&ScalarError::Exhausted)
        );
        assert_eq!(
            solve_direct_univariate_quadratic_equalities(&a),
            Err(failure.clone())
        );
        assert_eq!(
            certify_direct_univariate_quadratic_roots(&a, &base),
            Err(failure.clone())
        );
        let report = enumerate_direct_univariate_quadratic_branches(&a, &base);
        assert_eq!(report.construction_failures, 1);
        assert_eq!(report.unsupported_rows, 0);
        assert_eq!(report.no_real_root_rows, 0);
        assert_eq!(report.branches.len(), 2);
        assert_eq!(
            report.branches[0].status,
            ExactBranchStatus::SquareRootFailed(ScalarError::Exhausted)
        );
        assert_eq!(report.branches[0].symbol, Some(SymbolId(0)));
        assert!(report.branches[0].certification.is_none());
        assert_eq!(report.branches[1].constraint_index, 2);
        assert_eq!(report.branches[1].root, Some(Real::zero()));
        assert_eq!(report.branches[1].status, ExactBranchStatus::ReplayRejected);
        let masked = regenerate_active_set_quadratic_candidates(
            &a,
            &base,
            &[false, true, true],
            ActiveSetQuadraticRegenerationConfig::default(),
        );
        assert_eq!(
            masked.status,
            ActiveSetQuadraticRegenerationStatus::DirectSolveFailed
        );
        assert_eq!(masked.direct_error, Some(failure));
        assert!(masked.direct_solutions.is_empty());
        assert!(masked.candidates.is_empty());
    }
}

/// The coefficient's column follows the declared variable order even when
/// symbol IDs are sparse. No candidate is published for the uncertain degree.
#[test]
fn unresolved_leading_coefficient_names_its_column() {
    let mut p = Problem::default();
    p.add_variable("unused", Real::one());
    p.add_variable("selected", Real::zero());
    let id = SymbolId(17);
    p.variables[1].symbol = id;
    let x = Expr::anonymous_symbol(id);
    p.add_constraint(Constraint::equality(
        "opaque",
        Expr::real(terminal_zero()) * x.powi(2) + Expr::int(1),
    ));
    let a = p.analyze();
    let failure = DirectSolveError::UnknownCoefficientSign {
        constraint_index: 0,
        variable_column: 1,
    };
    assert_eq!(
        solve_direct_univariate_quadratic_equalities(&a),
        Err(failure.clone())
    );
    let report = enumerate_direct_univariate_quadratic_branches(&a, &context_from_problem(&p));
    assert_eq!(report.construction_failures, 1);
    assert_eq!(report.unsupported_rows, 0);
    assert_eq!(report.branches[0].symbol, Some(id));
    assert_eq!(
        report.branches[0].status,
        ExactBranchStatus::UnknownCoefficientSign
    );
}

/// Both formulas must decide rational negative and zero radicands structurally.
/// Only a positive radicand enters scalar square root. No approximation is needed.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_root_construction_dispatch() {
    use hyperreal::dispatch_trace;

    for shift in [0, 1] {
        for (offset, count) in [(-2, 2), (0, 1), (1, 0)] {
            let p = equation(shift, Real::from(offset));
            let analysis = p.analyze();
            dispatch_trace::reset();
            let solved = dispatch_trace::with_recording(|| {
                solve_direct_univariate_quadratic_equalities(&analysis)
            })
            .unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(solved[0].roots.len(), count);
            let radical = u64::from(count == 2);
            assert_eq!(
                trace.path_count("real", "structural_facts", "exact-rational"),
                3 + radical
            );
            assert_eq!(
                trace.path_count("real", "certified_sign_until", "structural-facts"),
                radical
            );
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}
