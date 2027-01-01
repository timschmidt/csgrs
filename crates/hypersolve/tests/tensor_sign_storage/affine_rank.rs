//! Refuse individual affine rank buffers after analysis has retained the source rows.

use super::{cancel_row, refuse_matching_row, refuse_row};
use hyperreal::{Rational, Real};
use hypersolve::{
    AffineResidual, BareissError, Constraint, ConstraintKind, ExactAffineRankReport,
    ExactAffineRankStatus as Status, Expr, Problem, analyze_exact_affine_rank,
};

include!("../support/hidden_positive.rs");

/// A refused workspace cannot certify a smaller matrix or an empty system.
fn storage_stop(report: ExactAffineRankReport) {
    assert_eq!(
        report.status,
        Status::Stopped(BareissError::StorageUnavailable)
    );
    assert_eq!(
        (
            report.coefficient_rank,
            report.augmented_rank,
            report.degrees_of_freedom
        ),
        (None, None, None)
    );
    assert!(report.unsupported_rows.is_empty());
}

/// Two fractional rows agree on x but disagree on the constant. Six
/// variables separate the seven-entry normalization rows from the index
/// tables. The unused columns must survive normalization and retry.
#[test]
fn rectangular_workspace() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    for i in 1..6 {
        p.add_variable(format!("y{i}"), Real::zero());
    }
    let half = Expr::real((Real::one() / Real::from(2)).unwrap());
    for c in [0, 1] {
        p.add_constraint(Constraint::equality(
            "row",
            half.clone() * x.clone() + Expr::int(c),
        ));
    }
    let analysis = p.analyze();
    let run = || analyze_exact_affine_rank(&analysis, -64);
    storage_stop(refuse_row::<Vec<Real>, _>(2, run));
    storage_stop(refuse_row::<(usize, &AffineResidual), _>(2, run));
    storage_stop(refuse_row::<Real, _>(7, run));
    storage_stop(refuse_row::<&Rational, _>(7, run));
    storage_stop(refuse_row::<num::BigInt, _>(7, run));
    storage_stop(refuse_matching_row::<Real, _>(7, 1, run));
    cancel_row::<Vec<Real>>(2, || {
        let report = run();
        assert!(matches!(
            report.status,
            Status::Stopped(BareissError::WorkDenied(_))
        ));
        assert_eq!(report.coefficient_rank, None);
    });
    let retry = run();
    assert_eq!(retry.status, Status::Inconsistent);
    assert_eq!(retry.coefficient_rank, Some(1));
    assert_eq!(retry.augmented_rank, Some(2));
    assert_eq!(retry.degrees_of_freedom, Some(5));
}

/// A missing unsupported-row list must not hide a nonlinear equality.
/// Keep the active affine and inequality counts, then restore both source
/// indices on retry, even with a skipped row between them.
#[test]
fn unsupported_indices() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    p.add_constraint(Constraint::equality("linear", x.clone()));
    p.add_constraint(Constraint::equality("square", x.clone().powi(2)));
    let mut skip = Constraint::equality("skip", x.clone());
    skip.kind = ConstraintKind::LessOrEqual;
    p.add_constraint(skip);
    p.add_constraint(Constraint::equality("cube", x.powi(3)));
    let analysis = p.analyze();
    let run = || analyze_exact_affine_rank(&analysis, -64);
    let stopped = refuse_row::<usize, _>(2, run);
    assert_eq!(stopped.equality_row_count, 1);
    assert_eq!(stopped.skipped_non_equality_rows, 1);
    storage_stop(stopped);
    let retry = run();
    assert_eq!(retry.status, Status::UnsupportedNonAffineRows);
    assert_eq!(retry.unsupported_rows, [1, 3]);
}

/// The single equation x = 0 takes one scalar minor per search. Refuse
/// both index vectors and both matrix layers in each search, including
/// the second search after the coefficient rank has been established.
#[test]
fn minor_selections_and_matrix() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    p.add_constraint(Constraint::equality("linear", x));
    let analysis = p.analyze();
    let run = || analyze_exact_affine_rank(&analysis, -64);
    for i in 0..4 {
        storage_stop(refuse_matching_row::<usize, _>(1, i, run));
    }
    for i in 0..2 {
        storage_stop(refuse_matching_row::<Vec<Real>, _>(1, i, run));
        storage_stop(refuse_matching_row::<Real, _>(1, i, run));
    }
    let retry = run();
    assert_eq!(retry.status, Status::Certified);
    assert_eq!(retry.coefficient_rank, Some(1));
    assert_eq!(retry.augmented_rank, Some(1));
    assert_eq!(retry.degrees_of_freedom, Some(0));
}

/// An unresolved constant is the only augmented minor. Losing either
/// source index vector must not turn that obstruction into rank zero.
#[test]
fn open_minor_evidence() {
    let mut p = Problem::default();
    p.add_constraint(Constraint::equality(
        "masked",
        Expr::real(hidden_positive()),
    ));
    let analysis = p.analyze();
    let run = || analyze_exact_affine_rank(&analysis, -64);
    for later in 0..2 {
        storage_stop(super::refuse_row_from_end::<usize, _>(1, later, run));
    }
    let open = run();
    assert_eq!(
        open.status,
        Status::UndecidedMinor {
            constraint_indices: vec![0],
            columns: vec![0],
            min_precision: -64,
        }
    );
    assert_eq!(open.coefficient_rank, Some(0));
    assert_eq!(open.degrees_of_freedom, Some(0));
    assert_eq!(open.augmented_rank, None);
    assert_eq!(
        analyze_exact_affine_rank(&analysis, -4096).status,
        Status::Inconsistent
    );
}

/// A stopped full-system rank cannot justify deleting either duplicate
/// equation. Retry with the same exact residual receipts to recover both
/// independent removal witnesses.
#[test]
fn stopped_rank_blocks_redundancy() {
    use hypersolve::{
        certify_candidate, context_from_problem, diagnose_failed_constraints_from_certification,
    };
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    for _ in 0..2 {
        p.add_constraint(Constraint::equality("duplicate", x.clone()));
    }
    let analysis = p.analyze();
    let receipts = certify_candidate(&analysis, &context_from_problem(&p));
    let first = receipts.clone();
    let stopped = refuse_row::<Vec<Real>, _>(2, || {
        diagnose_failed_constraints_from_certification(&analysis, first, -64)
    });
    assert_eq!(stopped.rank_redundant_rows, 0);
    assert!(!stopped.only_rank_redundancy());
    storage_stop(stopped.affine_rank);

    let retry = diagnose_failed_constraints_from_certification(&analysis, receipts, -64);
    assert_eq!(retry.affine_rank.status, Status::Certified);
    assert_eq!(retry.rank_redundant_rows, 2);
    assert!(retry.only_rank_redundancy());
}
