//! Check Bareiss pivot evidence, affine rank, singularity and policy-qualified residual replay.

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign};
use hyperreal::Real;
use hypersolve::{
    BareissError, solve_dense_linear_system_bareiss, solve_dense_linear_system_bareiss_multi_rhs,
};

include!("support/hidden_positive.rs");

/// Exercise independent single-column and batched elimination, including a batch without RHS columns.
fn check_error(matrix: &[Vec<Real>], policy: PredicatePolicy, expected: BareissError) {
    let rhs = vec![Real::zero(); matrix.len()];
    assert_eq!(
        solve_dense_linear_system_bareiss(matrix, &rhs, -64, policy).unwrap_err(),
        expected
    );
    for columns in [vec![], vec![rhs.clone(), rhs.clone()]] {
        assert_eq!(
            solve_dense_linear_system_bareiss_multi_rhs(matrix, &columns, -64, policy).unwrap_err(),
            expected
        );
    }
}

/// A diagonal matrix loses its first available pivot exactly at the missing diagonal entry.
#[test]
fn singularity_identifies_the_exhausted_column() {
    for pivot in 0..3 {
        let mut matrix = vec![vec![Real::zero(); 3]; 3];
        for (i, row) in matrix.iter_mut().enumerate() {
            if i != pivot {
                row[i] = Real::one();
            }
        }
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            check_error(&matrix, policy, BareissError::Singular { pivot });
        }
    }
}

/// The determinant is exactly 2^-2048 in each system. A rounded zero cannot prove singularity
/// at the final determinant check or during the preceding search for a pivot.
#[test]
fn approximate_zero_cannot_prove_singularity() {
    let tiny = hidden_positive();
    assert!(matches!(
        classify_real_sign(&tiny, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    for matrix in [
        vec![vec![tiny.clone()]],
        vec![vec![tiny, Real::zero()], vec![Real::zero(), Real::one()]],
    ] {
        for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
            check_error(
                &matrix,
                policy,
                BareissError::UndecidedPivot {
                    pivot: matrix.len() - 1,
                },
            );
        }
    }
}

/// A single affine equation involving y with coefficient one has rank one
/// regardless of the unknown sign of the preceding x coefficient. A second
/// independent row can raise the rank and requires an actual determinant proof.
#[test]
fn rank_requires_one_nonzero_minor_at_the_highest_possible_order() {
    use hypersolve::{
        Constraint, ExactAffineRankStatus, Expr, Problem, SymbolId, analyze_exact_affine_rank,
    };
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    problem.add_variable("y", Real::zero());
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    problem.add_constraint(Constraint::equality(
        "row",
        Expr::real(hidden_positive()) * x + y.clone(),
    ));
    let rank = analyze_exact_affine_rank(&problem.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Certified);
    assert_eq!(
        (
            rank.coefficient_rank,
            rank.augmented_rank,
            rank.degrees_of_freedom
        ),
        (Some(1), Some(1), Some(1))
    );
    problem.add_constraint(Constraint::equality("independent", y));
    let rank = analyze_exact_affine_rank(&problem.analyze(), -64);
    assert_eq!(
        rank.status,
        ExactAffineRankStatus::UndecidedMinor {
            constraint_indices: vec![0, 1],
            columns: vec![0, 1],
            min_precision: -64
        }
    );
    assert_eq!(rank.degrees_of_freedom, None);
    assert_eq!((rank.coefficient_rank, rank.augmented_rank), (None, None));
}

/// A bounded pivot search can use the division-free determinant before a
/// stronger proof. After refinement the same input admits a fraction-free
/// pivot. Each independently constructed delayed pivot exercises the cold path.
#[test]
fn bounded_determinant_preserves_the_positive_pivot_across_proof_reuse() {
    use hypersolve::{BareissDeterminantMethod, determinant_bareiss};

    for _ in 0..2 {
        let pi = Real::pi();
        let [_, upper] = pi.certified_rational_interval(-256).unwrap();
        let pivot = Real::from(upper) - pi;
        let matrix = [vec![pivot, Real::zero()], vec![Real::zero(), Real::one()]];
        let cold = determinant_bareiss(&matrix, -128).unwrap();
        assert_eq!(
            cold.method,
            BareissDeterminantMethod::PivotFreeFaddeevLeverrier
        );
        assert!(matches!(
            classify_real_sign(&cold.determinant, PredicatePolicy::STRICT),
            PredicateOutcome::Decided {
                value: Sign::Positive,
                certainty: Certainty::Exact,
                ..
            }
        ));
        let warm = determinant_bareiss(&matrix, -128).unwrap();
        assert_eq!(warm.method, BareissDeterminantMethod::FractionFree);
        assert_eq!(warm.pivots.len(), 1);
        assert_eq!(warm.determinant, matrix[0][0]);
    }
}

/// A zero right-hand side replays exactly in the symmetric (e, π) system.
/// A nonzero column needs terminal replay. Swapping columns preserves each
/// receipt and the weakest batch certainty, including after a strict retry.
#[test]
fn multi_rhs_preserves_terminal_replay_per_column() {
    let e = Real::e();
    let pi = Real::pi();
    let matrix = [vec![e.clone(), pi.clone()], vec![pi, e]];
    let mut columns = [vec![Real::zero(); 2], vec![Real::one(), Real::from(2)]];
    for zero_column in [0, 1] {
        let approximate = solve_dense_linear_system_bareiss_multi_rhs(
            &matrix,
            &columns,
            -128,
            PredicatePolicy::APPROXIMATE_512,
        )
        .unwrap();
        assert_eq!(approximate.certainty, Certainty::Approximate);
        assert_eq!(
            approximate.solutions[zero_column],
            [Real::zero(), Real::zero()]
        );
        assert_eq!(approximate.residual_replays.len(), 2);
        for (index, replay) in approximate.residual_replays.iter().enumerate() {
            assert!(replay.accepted);
            assert_eq!(replay.rows.len(), 2);
            assert_eq!(
                replay.certainty,
                if index == zero_column {
                    Certainty::Exact
                } else {
                    Certainty::Approximate
                }
            );
            assert_eq!(
                replay
                    .rows
                    .iter()
                    .any(|row| row.certainty == Certainty::Approximate),
                index != zero_column
            );
        }
        assert_eq!(
            solve_dense_linear_system_bareiss_multi_rhs(
                &matrix,
                &columns,
                -128,
                PredicatePolicy::STRICT
            )
            .unwrap_err(),
            BareissError::UnknownResidual
        );
        columns.swap(0, 1);
    }
}

/// The triangular equations x + y = π + e and y = π certify the same
/// exact solution under either policy. The solver can return e on a different
/// symbolic basis, so compare the mathematical values through a certified predicate.
#[test]
fn triangular_replay_is_exact_under_both_policies() {
    let matrix = [
        vec![Real::one(), Real::one()],
        vec![Real::zero(), Real::one()],
    ];
    let rhs = [Real::pi() + Real::e(), Real::pi()];
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let report = solve_dense_linear_system_bareiss(&matrix, &rhs, -128, policy).unwrap();
        assert_eq!(report.solution.len(), 2);
        for (value, expected) in report.solution.iter().zip([Real::e(), Real::pi()]) {
            assert_eq!(
                value.certified_cmp_until(&expected, -128).ordering(),
                Some(std::cmp::Ordering::Equal)
            );
        }
        assert!(report.residual_replay.accepted);
        assert_eq!(report.residual_replay.rows.len(), 2);
        assert!(
            report
                .residual_replay
                .rows
                .iter()
                .all(|row| row.certainty == Certainty::Exact)
        );
        assert_eq!(report.residual_replay.certainty, Certainty::Exact);
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Preserve the identical denial on valid determinant, single-column and batched
/// queries. A fresh zero-work scope can solve the rational system on the same inputs.
#[test]
fn denied_dense_work_reaches_determinants_and_solutions() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let scalar = vec![vec![Real::from(2)]];
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::RootRefinement, 1).unwrap_err();
        for matrix in [&[][..], scalar.as_slice()] {
            assert_eq!(
                hypersolve::determinant_bareiss(matrix, -64).unwrap_err(),
                BareissError::WorkDenied(receipt)
            );
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                check_error(matrix, policy, BareissError::WorkDenied(receipt));
            }
        }
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let retry = with_budget(WorkBudget::ZERO, || {
        assert_eq!(
            hypersolve::determinant_bareiss(&scalar, -64)
                .unwrap()
                .determinant,
            Real::from(2)
        );
        let solved = solve_dense_linear_system_bareiss_multi_rhs(
            &scalar,
            &[vec![Real::from(6)], vec![Real::from(-8)]],
            -64,
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert_eq!(
            solved.solutions,
            [vec![Real::from(3)], vec![Real::from(-4)]]
        );
        assert!(solved.residual_replays.iter().all(|r| r.accepted));
    });
    retry.result.unwrap();
}

/// Pre-cancellation blocks empty residual replay and singleton projection before either
/// publishes an otherwise valid result. The scope and both operations return the same receipt.
#[test]
fn denied_dense_work_reaches_replay_and_simplex() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, exhaustion, with_cancellable_budget,
    };
    let token = CancellationToken::new();
    token.cancel();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let receipt = exhaustion().unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                hypersolve::replay_dense_linear_residuals(&[], &[], &[], -64, policy).unwrap_err(),
                hypersolve::DenseResidualReplayError::WorkDenied(receipt)
            );
        }
        assert_eq!(
            hypersolve::project_origin_onto_simplex(&[vec![Real::one()]]).unwrap_err(),
            hypersolve::SimplexProjectionError::WorkDenied(receipt)
        );
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(
        hypersolve::replay_dense_linear_residuals(&[], &[], &[], -64, PredicatePolicy::STRICT)
            .unwrap()
            .accepted
    );
}

/// The coefficient √2 − √3 is strictly negative. Both affine entry points
/// must isolate x = 1 before rank analysis has warmed the scalar sign.
#[test]
fn direct_affine_pivot_is_independent_of_rank_warmup() {
    use hypersolve::{
        ActiveSetAffineRegenerationStatus, Constraint, Expr, Problem, SymbolId,
        analyze_exact_affine_rank, regenerate_active_set_affine_candidate,
        solve_direct_affine_equalities, solve_direct_affine_system,
    };
    for single_first in [false, true] {
        let coefficient = Real::from(2).sqrt().unwrap() - Real::from(3).sqrt().unwrap();
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        let x = Expr::anonymous_symbol(SymbolId(0));
        problem.add_constraint(Constraint::equality(
            "scaled",
            Expr::real(coefficient.clone()) * x - Expr::real(coefficient),
        ));
        let analysis = problem.analyze();
        let check_single = || {
            let single = solve_direct_affine_equalities(&analysis).unwrap();
            assert_eq!(single.len(), 1);
            assert_eq!(single[0].value, Real::one());
        };
        let check_square = || {
            let direct = solve_direct_affine_system(&analysis);
            assert!(direct.solved(), "{:?}", direct.status);
            assert_eq!(direct.assignments.len(), 1);
            assert_eq!(direct.assignments[0].value, Real::one());
        };
        if single_first {
            check_single();
        } else {
            check_square();
        }
        let rank = analyze_exact_affine_rank(&analysis, -64);
        assert_eq!(rank.coefficient_rank, Some(1));
        assert_eq!(rank.augmented_rank, Some(1));
        check_square();
        check_single();
        let replay = regenerate_active_set_affine_candidate(&analysis, &[true], Default::default());
        assert_eq!(replay.status, ActiveSetAffineRegenerationStatus::Certified);
        assert!(replay.audit.unwrap().all_consistent());
    }
}

/// Approximation can hide 2^-2048. An unresolved column must not be
/// called singular, including after warming the approximate predicate.
#[test]
fn direct_affine_pivot_unknown_is_distinct_from_singular() {
    use hypersolve::{
        Constraint, DirectAffineSystemStatus, DirectSolveError, Expr, Problem, SymbolId,
        solve_direct_affine_equalities, solve_direct_affine_system,
    };
    let tiny = hidden_positive();
    assert!(matches!(
        classify_real_sign(&tiny, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    for (coefficient, expected) in [
        (tiny, DirectAffineSystemStatus::UndecidedPivot { pivot: 0 }),
        (
            Real::zero(),
            DirectAffineSystemStatus::Singular { pivot: 0 },
        ),
    ] {
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.add_constraint(Constraint::equality(
            "scaled",
            Expr::real(coefficient) * Expr::anonymous_symbol(SymbolId(0)),
        ));
        let analysis = problem.analyze();
        let direct = solve_direct_affine_system(&analysis);
        assert_eq!(direct.status, expected);
        assert!(!direct.solved());
        assert!(direct.assignments.is_empty());
        assert_eq!(direct.constraint_indices, [0]);
        let single = solve_direct_affine_equalities(&analysis);
        if matches!(expected, DirectAffineSystemStatus::UndecidedPivot { .. }) {
            assert_eq!(
                single.unwrap_err(),
                DirectSolveError::UnknownCoefficientSign {
                    constraint_index: 0,
                    variable_column: 0
                }
            );
        } else {
            assert!(single.unwrap().is_empty());
        }
    }
}

/// The first entry is undecided. A later strict negative pivot still
/// establishes the unique zero solution, even after the row swap.
#[test]
fn direct_affine_pivot_can_follow_an_undecided_entry() {
    use hypersolve::{
        Constraint, Expr, Problem, SymbolId, certify_candidate, context_from_problem,
        solve_direct_affine_system,
    };
    let mut problem = Problem::default();
    problem.add_variable("x", Real::one());
    problem.add_variable("y", Real::one());
    let x = Expr::anonymous_symbol(SymbolId(0));
    let y = Expr::anonymous_symbol(SymbolId(1));
    let negative = Real::from(2).sqrt().unwrap() - Real::from(3).sqrt().unwrap();
    problem.add_constraint(Constraint::equality(
        "first",
        Expr::real(hidden_positive()) * x.clone() + y,
    ));
    problem.add_constraint(Constraint::equality("second", Expr::real(negative) * x));
    let analysis = problem.analyze();
    let solved = solve_direct_affine_system(&analysis);
    assert!(solved.solved(), "{:?}", solved.status);
    assert_eq!(solved.constraint_indices, [0, 1]);
    assert_eq!(solved.assignments.len(), 2);
    let mut ctx = context_from_problem(&problem);
    for assignment in solved.assignments {
        assert_eq!(assignment.value, Real::zero());
        ctx.bind(assignment.symbol, assignment.value);
    }
    assert!(certify_candidate(&analysis, &ctx).all_satisfied());
}

/// The single rational equation x = 0 requires no strict fallback. Pin
/// every scalar path for rank, one-row isolation and square elimination.
#[cfg(feature = "dispatch-trace")]
#[test]
fn direct_affine_rational_dispatch_counts() {
    use hyperreal::dispatch_trace::{self, RationalTraceStats};
    use hypersolve::{
        Constraint, Expr, Problem, SymbolId, analyze_exact_affine_rank,
        solve_direct_affine_equalities, solve_direct_affine_system,
    };
    let check = |temporaries, paths: &[(&str, &str, u64)]| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(trace.dispatch.len(), paths.len(), "{trace:?}");
        for &(operation, path, count) in paths {
            assert_eq!(
                trace.path_count("real", operation, path),
                count,
                "{trace:?}"
            );
        }
        assert_eq!(
            trace.rational,
            RationalTraceStats {
                temporary_rationals: temporaries,
                ..Default::default()
            }
        );
    };
    let mut p = Problem::default();
    p.add_variable("x", Real::zero());
    p.add_constraint(Constraint::equality(
        "row",
        Expr::anonymous_symbol(SymbolId(0)),
    ));
    let a = p.analyze();
    dispatch_trace::reset();
    let rank = dispatch_trace::with_recording(|| analyze_exact_affine_rank(&a, -64));
    assert_eq!(rank.coefficient_rank, Some(1));
    check(
        0,
        &[
            ("certified_sign_until", "structural-facts", 2),
            ("structural_facts", "exact-rational", 2),
        ],
    );
    dispatch_trace::reset();
    let single = dispatch_trace::with_recording(|| solve_direct_affine_equalities(&a)).unwrap();
    assert_eq!(single.len(), 1);
    check(
        1,
        &[
            ("constructor", "zero", 1),
            ("div", "zero", 1),
            ("structural_facts", "exact-rational", 1),
        ],
    );
    dispatch_trace::reset();
    assert!(dispatch_trace::with_recording(|| solve_direct_affine_system(&a)).solved());
    check(
        1,
        &[
            ("constructor", "rational", 1),
            ("constructor", "zero", 1),
            ("div", "same-class", 1),
            ("div", "zero", 1),
            ("structural_facts", "exact-rational", 1),
        ],
    );
}
