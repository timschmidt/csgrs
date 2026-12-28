//! Independent witnesses for affine ranks, augmented obstructions and budget handling.

use hyperreal::Real;
use hypersolve::{
    Constraint, ConstraintKind, ExactAffineRankStatus as Status, Expr, Problem,
    analyze_exact_affine_rank,
    work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, exhaustion, with_budget,
        with_cancellable_budget,
    },
};

include!("support/hidden_positive.rs");

/// The two rows agree on x and have no y term. The difference of their
/// constants is positive but masked at the requested refinement floor.
#[test]
fn affine_rank_preserves_the_homogeneous_result_when_consistency_is_open() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    p.add_variable("y", Real::zero());
    p.add_constraint(Constraint::equality("first", x.clone()));
    p.add_constraint(Constraint::equality(
        "second",
        x + Expr::real(hidden_positive()),
    ));
    let a = p.analyze();
    let report = analyze_exact_affine_rank(&a, -64);
    assert_eq!(
        report.status,
        Status::UndecidedMinor {
            constraint_indices: vec![0, 1],
            columns: vec![0, 2],
            min_precision: -64,
        }
    );
    assert_eq!(report.augmented_rank, None);
    assert_eq!(report.coefficient_rank, Some(1));
    assert_eq!(report.degrees_of_freedom, Some(1));
    let retry = analyze_exact_affine_rank(&a, -4096);
    assert_eq!(retry.status, Status::Inconsistent);
    assert_eq!(retry.augmented_rank, Some(2));
}

/// Active cancellation and a prior exhausted refinement must both stop
/// publication, including when no determinant needs to be evaluated.
#[test]
fn affine_rank_checks_denial_even_without_an_active_row() {
    let mut tall = Problem::default();
    let x = Expr::anonymous_symbol(tall.add_variable("x", Real::zero()).into());
    for _ in 0..3 {
        tall.add_constraint(Constraint::equality("repeated", x.clone()));
    }
    for p in [Problem::default(), tall] {
        let a = p.analyze();
        let denied = || {
            let receipt = exhaustion().unwrap();
            let r = analyze_exact_affine_rank(&a, -64);
            assert_eq!(
                r.status,
                Status::Stopped(hypersolve::BareissError::WorkDenied(receipt))
            );
            assert_eq!(
                (r.coefficient_rank, r.augmented_rank, r.degrees_of_freedom),
                (None, None, None)
            );
        };
        let token = CancellationToken::new();
        token.cancel();
        assert_eq!(
            with_cancellable_budget(WorkBudget::UNLIMITED, &token, denied)
                .result
                .unwrap_err()
                .kind(),
            WorkKind::Cancellation
        );
        assert_eq!(
            with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                denied();
            })
            .result
            .unwrap_err()
            .kind(),
            WorkKind::RootRefinement
        );
        assert_eq!(analyze_exact_affine_rank(&a, -64).status, Status::Certified);
    }
}

#[cfg(feature = "dispatch-trace")]
/// Each unit vector occurs twice. The extra constant column vanishes.
/// Rational rank must not expand the 792 order-seven minors of [A | 0].
#[test]
fn affine_rank_tall_rational_rows_avoid_minor_sign_search() {
    use hyperreal::dispatch_trace;
    let mut p = Problem::default();
    for i in 0..6 {
        p.add_variable(format!("x{i}"), Real::zero());
    }
    for i in 0..12 {
        p.add_constraint(Constraint::equality(
            "unit",
            Expr::anonymous_symbol(hypersolve::SymbolId(i % 6)),
        ));
    }
    let a = p.analyze();
    dispatch_trace::reset();
    let report = dispatch_trace::with_recording(|| analyze_exact_affine_rank(&a, -64));
    let trace = dispatch_trace::take_trace();
    assert_eq!(report.status, Status::Certified);
    assert_eq!(
        (report.coefficient_rank, report.augmented_rank),
        (Some(6), Some(6))
    );
    assert_eq!(
        trace.path_count("real", "certified_sign_until", "structural-facts"),
        0
    );
    // Only the duplicate of each pivot row needs updating. The six
    // suffixes, including the constant column, have lengths 6 down to 1.
    assert_eq!(trace.dispatch.len(), 2, "{trace:?}");
    assert_eq!(trace.path_count("real", "constructor", "one"), 1);
    assert_eq!(trace.path_count("real", "constructor", "rational"), 21);
    assert_eq!(trace.rational.temporary_rationals, 22);
}

/// An independent two-row criterion. A pair has rank two exactly when
/// two columns have nonzero cross product. Exercise all 729 signed ternary
/// augmented matrices, with each row divided by its own positive integer.
#[test]
fn affine_rank_signed_fraction_pairs_match_cross_products() {
    for mut code in 0..729 {
        let [a, b, c, d, e, f] = std::array::from_fn(|_| {
            let value = code % 3 - 1;
            code /= 3;
            value
        });
        let rank = if a * e != b * d {
            2
        } else {
            usize::from([a, b, d, e] != [0; 4])
        };
        let augmented = if rank == 2 || a * f != c * d || b * f != c * e {
            2
        } else {
            usize::from([a, b, c, d, e, f] != [0; 6])
        };
        let mut p = Problem::default();
        let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
        let y = Expr::anonymous_symbol(p.add_variable("y", Real::zero()).into());
        for (u, v, w, q) in [(a, b, c, 3), (d, e, f, 5)] {
            let entry = |z| Expr::real((Real::from(z) / Real::from(q)).unwrap());
            p.add_constraint(Constraint::equality(
                "pair",
                entry(u) * x.clone() + entry(v) * y.clone() + entry(w),
            ));
        }
        let r = analyze_exact_affine_rank(&p.analyze(), -64);
        assert_eq!(r.coefficient_rank, Some(rank));
        assert_eq!(r.augmented_rank, Some(augmented));
        assert_eq!(r.degrees_of_freedom, Some(2 - rank));
        assert_eq!(
            r.status,
            if rank == augmented {
                Status::Certified
            } else {
                Status::Inconsistent
            }
        );
    }
}

/// One zero column, two row interchanges and a dependent soft row.
/// Scaling the last row by 2^160/7 leaves the same solution set. A
/// change in its constant alone makes the system inconsistent.
#[test]
fn affine_rank_swaps_skip_a_fixed_free_column_and_keep_the_constant() {
    for offset in [0, 1] {
        let mut p = Problem::default();
        let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
        p.add_variable("unused", Real::zero());
        p.variables[1].fixed = true;
        let y = Expr::anonymous_symbol(p.add_variable("y", Real::zero()).into());
        let z = Expr::anonymous_symbol(p.add_variable("z", Real::zero()).into());
        let first = Expr::int(-3) * x + y.clone() + Expr::int(1);
        let second = Expr::int(5) * y - z.clone();
        let third = Expr::int(7) * z + Expr::int(2);
        let combination =
            first.clone() - Expr::int(2) * second.clone() + third.clone() + Expr::int(offset);
        for row in [second, third, first] {
            p.add_constraint(Constraint::equality("basis", row));
        }
        let scale = (Real::from(2).powi_i64(160).unwrap() / Real::from(7)).unwrap();
        let mut soft = Constraint::equality("dependent", Expr::real(scale) * combination);
        soft.kind = ConstraintKind::Soft;
        p.add_constraint(soft.clone());
        p.add_constraint(soft);
        let r = analyze_exact_affine_rank(&p.analyze(), -64);
        assert_eq!(r.equality_row_count, 5);
        assert_eq!(r.coefficient_rank, Some(3));
        assert_eq!(r.augmented_rank, Some(if offset == 0 { 3 } else { 4 }));
        assert_eq!(r.degrees_of_freedom, Some(1));
        assert_eq!(
            r.status,
            if offset == 0 {
                Status::Certified
            } else {
                Status::Inconsistent
            }
        );
    }
}

/// With no columns, only the constants can contribute a pivot.
#[test]
fn affine_rank_constant_only_systems_have_zero_homogeneous_dimension() {
    for constant in [0, 1] {
        let mut p = Problem::default();
        for c in [0, constant] {
            p.add_constraint(Constraint::equality("constant", Expr::int(c)));
        }
        let r = analyze_exact_affine_rank(&p.analyze(), -64);
        assert_eq!(
            (r.coefficient_rank, r.augmented_rank, r.degrees_of_freedom),
            (Some(0), Some(constant as usize), Some(0))
        );
    }
}

/// The first open minor names source indices across an inequality and
/// an inactive row. Certified homogeneous rank alone cannot justify
/// deleting any equation in the downstream diagnostic.
#[test]
fn affine_rank_open_minor_tracks_original_constraints_through_diagnostics() {
    use hypersolve::{context_from_problem, diagnose_failed_constraints};
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
    let mut inequality = Constraint::equality("skip", x.clone());
    inequality.kind = ConstraintKind::LessOrEqual;
    p.add_constraint(inequality);
    p.add_constraint(Constraint::equality("one", x.clone()));
    let mut inactive = Constraint::equality("inactive", x.clone().powi(2));
    inactive.active = false;
    p.add_constraint(inactive);
    p.add_constraint(Constraint::equality(
        "two",
        x.clone() + Expr::real(hidden_positive()),
    ));
    p.add_constraint(Constraint::equality("three", x));
    let report = diagnose_failed_constraints(&p.analyze(), &context_from_problem(&p));
    let r = &report.affine_rank;
    assert_eq!(
        r.status,
        Status::UndecidedMinor {
            constraint_indices: vec![1, 3],
            columns: vec![0, 1],
            min_precision: hypersolve::CandidateCertificationConfig::default().min_precision,
        }
    );
    assert_eq!(r.skipped_non_equality_rows, 1);
    assert_eq!(r.coefficient_rank, Some(1));
    assert_eq!(r.augmented_rank, None);
    assert_eq!(report.rank_redundant_rows, 0);
    assert!(!report.only_rank_redundancy());
}
