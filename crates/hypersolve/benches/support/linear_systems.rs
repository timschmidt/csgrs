//! Time determinants, linear solves, symbolic schedules and residuals.
//! Check each returned report inside the timed call. Keep setup and
//! registration order stable so the same fixtures warm scalar caches.

use super::{exact_normal_positive, r, solve_checks};
use criterion::{BatchSize, Criterion};
use hyperreal::{Rational, Real};
use hypersolve::{
    SparseLinearSystem, SparseResidualTerm, analyze_sparse_bareiss_elimination_pattern,
    determinant_bareiss, replay_dense_linear_residuals, replay_sparse_linear_residuals,
    solve_dense_linear_system_bareiss, solve_dense_linear_system_bareiss_multi_rhs,
    solve_sparse_linear_system_bareiss, solve_sparse_linear_system_bareiss_minimum_degree,
    solve_sparse_linear_system_bareiss_pattern_preserving,
};

/// Stamp one integer coefficient without building a dense matrix.
fn term(row: usize, column: usize, value: i64) -> SparseResidualTerm {
    SparseResidualTerm {
        row,
        column,
        coefficient: r(value),
    }
}

/// Each order-32 fixture has the all-ones solution. The arrowhead creates
/// 31 × 30 off-diagonal fills when the hub goes first. Eliminating leaves
/// first avoids all fill, as does either ordering of the tridiagonal system.
fn both_orders(
    c: &mut Criterion,
    name: &str,
    terms: &[SparseResidualTerm],
    rhs: &[Real],
    authored_fill: usize,
) {
    let n = rhs.len();
    assert_eq!(n, 32);
    let expected = vec![r(1); n];
    c.bench_function(&format!("{name}/authored_order"), |b| {
        b.iter(|| {
            let report =
                solve_sparse_linear_system_bareiss_pattern_preserving(n, n, terms, rhs, -64)
                    .expect("authored ordering");
            solve_checks::authored(&report, &expected).expect("authored replay");
            assert_eq!(report.fill_in_positions.len(), authored_fill);
            report
        })
    });
    c.bench_function(&format!("{name}/minimum_degree"), |b| {
        b.iter(|| {
            let report = solve_sparse_linear_system_bareiss_minimum_degree(n, n, terms, rhs, -64)
                .expect("minimum-degree ordering");
            solve_checks::reordered(&report, &expected).expect("permuted and source replay");
            assert!(report.permuted_solve.fill_in_positions.is_empty());
            report
        })
    });
}

/// Use exact integer solutions for the ordinary fixtures. The triangular
/// transcendental case checks its exact receipt without comparing expressions.
/// For the obscured pivot, a certified replay of the nonsingular equation
/// suffices. The pivot is rebuilt outside each timed call.
pub(super) fn bareiss(c: &mut Criterion) {
    let determinant = r(-3);
    let expected = [[r(2), r(1)], [r(1), r(-2)]];
    c.bench_function("determinant_bareiss", |b| {
        b.iter(|| {
            let report = determinant_bareiss(&[vec![r(2), r(1)], vec![r(1), r(-1)]], -64)
                .expect("square determinant");
            assert_eq!(report.determinant, determinant);
            assert_eq!(
                report.method,
                hypersolve::BareissDeterminantMethod::FractionFree
            );
            report
        })
    });
    let commuted_sum_zero = (Real::pi() + Real::e()) - (Real::e() + Real::pi());
    let commuted_sum_matrix = [
        vec![commuted_sum_zero, Real::zero()],
        vec![Real::zero(), Real::one()],
    ];
    c.bench_function("determinant_bareiss_commuted_sum_zero_2", |b| {
        b.iter(|| {
            let report = determinant_bareiss(&commuted_sum_matrix, -128).unwrap();
            assert_eq!(
                report.method,
                hypersolve::BareissDeterminantMethod::FractionFree
            );
            assert!(
                report
                    .determinant
                    .exact_rational_ref()
                    .is_some_and(Rational::is_zero)
            );
            report
        })
    });
    c.bench_function("solve_dense_linear_system_bareiss", |b| {
        b.iter(|| {
            let report = solve_dense_linear_system_bareiss(
                &[vec![r(2), r(1)], vec![r(1), r(-1)]],
                &[r(5), r(1)],
                -64,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .expect("solve_dense_linear_system_bareiss");
            solve_checks::dense(&report, 2).expect("certified dense replay");
            assert_eq!(report.solution, expected[0]);
            assert_eq!(report.determinant.determinant, determinant);
            report
        })
    });
    let triangular_matrix = [vec![r(1), r(1)], vec![r(0), r(1)]];
    let triangular_rhs = [Real::pi() + Real::e(), Real::pi()];
    c.bench_function("solve_dense_bareiss_exact_triangular_replay", |b| {
        b.iter(|| {
            let report = solve_dense_linear_system_bareiss(
                &triangular_matrix,
                &triangular_rhs,
                -128,
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
            )
            .unwrap();
            check_two_row_replay(&report, hyperlimit::Certainty::Exact);
            report
        })
    });
    let dense_multi_rhs_matrix = [vec![r(2), r(1)], vec![r(1), r(-1)]];
    let dense_multi_rhs = [vec![r(5), r(1)], vec![r(0), r(3)]];
    c.bench_function("solve_dense_bareiss_two_rhs_sequential", |b| {
        b.iter(|| {
            let solve = |index: usize| {
                let report = solve_dense_linear_system_bareiss(
                    &dense_multi_rhs_matrix,
                    &dense_multi_rhs[index],
                    -64,
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .expect("sequential dense solve");
                solve_checks::dense(&report, 2).expect("certified dense replay");
                assert_eq!(report.solution, expected[index]);
                assert_eq!(report.determinant.determinant, determinant);
                report
            };
            (solve(0), solve(1))
        })
    });
    c.bench_function("solve_dense_bareiss_two_rhs_shared", |b| {
        b.iter(|| {
            let report = solve_dense_linear_system_bareiss_multi_rhs(
                &dense_multi_rhs_matrix,
                &dense_multi_rhs,
                -64,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .expect("shared dense solve");
            assert_eq!(report.determinant.determinant, determinant);
            assert_ne!(report.certainty, hyperlimit::Certainty::Approximate);
            assert_eq!(report.solutions, expected);
            assert_eq!(report.residual_replays.len(), expected.len());
            assert_eq!(report.numerators.len(), expected.len());
            for (replay, numerators) in report.residual_replays.iter().zip(&report.numerators) {
                solve_checks::dense_replay(replay, 2).expect("certified shared replay");
                assert_eq!(numerators.len(), 2);
            }
            report
        })
    });
    let dense_bareiss_order = 8_usize;
    let dense_bareiss_matrix = (0..dense_bareiss_order)
        .map(|row| {
            (0..dense_bareiss_order)
                .map(|column| {
                    if row == column {
                        r(4)
                    } else if row.abs_diff(column) == 1 {
                        r(-1)
                    } else {
                        r(0)
                    }
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let dense_bareiss_rhs = (0..dense_bareiss_order)
        .map(|row| {
            if row == 0 || row + 1 == dense_bareiss_order {
                r(3)
            } else {
                r(2)
            }
        })
        .collect::<Vec<_>>();
    let dense_expected = vec![r(1); dense_bareiss_order];
    c.bench_function("solve_dense_linear_system_bareiss_tridiagonal_8", |b| {
        b.iter(|| {
            let report = solve_dense_linear_system_bareiss(
                &dense_bareiss_matrix,
                &dense_bareiss_rhs,
                -64,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .expect("solve_dense_linear_system_bareiss_tridiagonal_8");
            solve_checks::dense(&report, dense_bareiss_order).expect("certified dense replay");
            assert_eq!(report.solution, dense_expected);
            report
        })
    });
    c.bench_function("solve_sparse_linear_system_bareiss", |b| {
        b.iter(|| {
            let report = solve_sparse_linear_system_bareiss(
                2,
                2,
                &[term(0, 0, 2), term(0, 1, 1), term(1, 0, 1), term(1, 1, -1)],
                &[r(5), r(1)],
                -64,
            )
            .expect("solve_sparse_linear_system_bareiss");
            solve_checks::general(&report, &expected[0]).expect("dense and sparse replay");
            report
        })
    });
    let fill_solution = [r(1), r(2), r(2)];
    c.bench_function(
        "solve_sparse_linear_system_bareiss_pattern_preserving",
        |b| {
            b.iter(|| {
                let report = solve_sparse_linear_system_bareiss_pattern_preserving(
                    3,
                    3,
                    &[
                        term(0, 0, 2),
                        term(0, 2, 1),
                        term(1, 0, 1),
                        term(1, 1, 1),
                        term(2, 2, 3),
                    ],
                    &[r(4), r(3), r(6)],
                    -64,
                )
                .expect("solve_sparse_linear_system_bareiss_pattern_preserving");
                solve_checks::authored(&report, &fill_solution).expect("authored replay");
                assert_eq!(report.fill_in_positions, [(1, 2)]);
                report
            })
        },
    );
    c.bench_function(
        "solve_sparse_linear_system_bareiss_pattern_preserving/strict_exact_normal_pivot",
        |b| {
            b.iter_batched(
                || {
                    let pivot = exact_normal_positive();
                    (
                        [SparseResidualTerm {
                            row: 0,
                            column: 0,
                            coefficient: pivot.clone(),
                        }],
                        [pivot],
                    )
                },
                |(terms, rhs)| {
                    let report = solve_sparse_linear_system_bareiss_pattern_preserving(
                        1, 1, &terms, &rhs, -64,
                    )
                    .expect("obscured positive pivot");
                    solve_checks::factor(&report, 1).expect("strict pivot replay");
                    report
                },
                BatchSize::SmallInput,
            )
        },
    );
    let arrowhead_order = 32_usize;
    let mut arrowhead_terms = Vec::with_capacity(arrowhead_order * 3);
    arrowhead_terms.push(term(0, 0, arrowhead_order as i64 + 1));
    for index in 1..arrowhead_order {
        arrowhead_terms.extend([term(0, index, 1), term(index, 0, 1), term(index, index, 2)]);
    }
    let mut arrowhead_rhs = vec![r(3); arrowhead_order];
    arrowhead_rhs[0] = r((2 * arrowhead_order) as i64);
    both_orders(
        c,
        "sparse_bareiss_arrowhead_32",
        &arrowhead_terms,
        &arrowhead_rhs,
        930,
    );
    let tridiagonal_order = 32_usize;
    let tridiagonal_terms = (0..tridiagonal_order)
        .flat_map(|row| {
            let mut terms = vec![term(row, row, 4)];
            if row > 0 {
                terms.push(term(row, row - 1, -1));
            }
            if row + 1 < tridiagonal_order {
                terms.push(term(row, row + 1, -1));
            }
            terms
        })
        .collect::<Vec<_>>();
    let tridiagonal_rhs = (0..tridiagonal_order)
        .map(|row| {
            if row == 0 || row + 1 == tridiagonal_order {
                r(3)
            } else {
                r(2)
            }
        })
        .collect::<Vec<_>>();
    both_orders(
        c,
        "sparse_bareiss_tridiagonal_32",
        &tridiagonal_terms,
        &tridiagonal_rhs,
        0,
    );
    c.bench_function("analyze_sparse_bareiss_elimination_pattern", |b| {
        b.iter(|| {
            let report = analyze_sparse_bareiss_elimination_pattern(
                3,
                3,
                &[
                    term(0, 0, 1),
                    term(0, 2, 1),
                    term(1, 0, 1),
                    term(1, 1, 1),
                    term(2, 2, 1),
                ],
                -64,
            )
            .expect("analyze_sparse_bareiss_elimination_pattern");
            assert!(report.fully_certified_pattern());
            assert_eq!(report.steps.len(), 3);
            assert_eq!(report.fill_in_positions, [(1, 2)]);
            report
        })
    });
    let sparse_cyclic_order = 64_usize;
    let sparse_cyclic_terms = (0..sparse_cyclic_order)
        .map(|row| term(row, (row + 1) % sparse_cyclic_order, 1))
        .collect::<Vec<_>>();
    c.bench_function("analyze_sparse_bareiss_cyclic_row_swaps_64", |b| {
        b.iter(|| {
            let report = analyze_sparse_bareiss_elimination_pattern(
                sparse_cyclic_order,
                sparse_cyclic_order,
                &sparse_cyclic_terms,
                -64,
            )
            .expect("analyze_sparse_bareiss_cyclic_row_swaps_64");
            assert!(report.fully_certified_pattern());
            assert_eq!(report.steps.len(), sparse_cyclic_order);
            assert_eq!(
                report.steps.iter().filter(|s| s.row_swap.is_some()).count(),
                sparse_cyclic_order - 1
            );
            assert!(report.fill_in_positions.is_empty());
            assert!(
                report
                    .final_pattern
                    .iter()
                    .copied()
                    .eq((0..sparse_cyclic_order).map(|i| (i, i)))
            );
            report
        })
    });
}

/// Time single and batched replays of the same two exact equations.
/// Require every candidate and its ordered row evidence to agree.
pub(super) fn replays(c: &mut Criterion) {
    c.bench_function("replay_dense_linear_residuals", |b| {
        b.iter(|| {
            let report = replay_dense_linear_residuals(
                &[vec![r(2), r(1)], vec![r(1), r(-1)]],
                &[r(5), r(1)],
                &[r(2), r(1)],
                -64,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .expect("valid dense replay");
            assert!(report.accepted);
            solve_checks::dense_replay(&report, 2).expect("certified dense replay");
            report
        })
    });
    c.bench_function("replay_sparse_linear_residuals", |b| {
        b.iter(|| {
            let report = replay_sparse_linear_residuals(
                2,
                2,
                &[term(0, 0, 2), term(0, 1, 1), term(1, 0, 1), term(1, 1, -1)],
                &[r(5), r(1)],
                &[r(2), r(1)],
                -64,
            )
            .expect("valid sparse replay");
            assert!(report.accepted);
            solve_checks::sparse_replay(&report, 2).expect("certified sparse replay");
            report
        })
    });
    let sparse_batch_terms = [term(0, 0, 2), term(0, 1, 1), term(1, 0, 1), term(1, 1, -1)];
    let sparse_batch_system =
        SparseLinearSystem::from_terms(2, 2, &sparse_batch_terms, &[r(5), r(1)]).unwrap();
    let sparse_batch_candidates = (0..16).map(|_| vec![r(2), r(1)]).collect::<Vec<_>>();
    c.bench_function("sparse_linear_batch_replay", |b| {
        b.iter(|| {
            let report = sparse_batch_system
                .replay_batch(&sparse_batch_candidates, -64)
                .expect("valid sparse batch");
            assert_eq!(report.accepted_candidates, sparse_batch_candidates.len());
            assert_eq!(report.candidates.len(), sparse_batch_candidates.len());
            assert_eq!(report.candidate_count, sparse_batch_candidates.len());
            assert_eq!(report.rejected_candidates, 0);
            for (i, candidate) in report.candidates.iter().enumerate() {
                assert_eq!(candidate.candidate_index, i);
                assert_eq!(
                    candidate.status,
                    hypersolve::SparseResidualBatchStatus::Accepted
                );
                assert!(candidate.nonzero_rows.is_empty() && candidate.first_nonzero_row.is_none());
                solve_checks::sparse_replay(&candidate.replay, 2).expect("certified batch replay");
            }
            report
        })
    });
}

/// Require two zero residual signs in source order and the expected qualification
/// of both the replay and solve. Read the returned receipts without querying the scalars.
fn check_two_row_replay(report: &hypersolve::BareissSolveReport, expected: hyperlimit::Certainty) {
    let replay = &report.residual_replay;
    assert!(replay.accepted);
    assert_eq!(report.solution.len(), 2);
    assert_eq!(report.numerators.len(), 2);
    assert_eq!(replay.residuals.len(), 2);
    assert_eq!(replay.rows.len(), 2);
    for (i, row) in replay.rows.iter().enumerate() {
        assert_eq!(row.row_index, i);
        assert_eq!(row.sign, hyperreal::RealSign::Zero);
    }
    assert_eq!(replay.certainty, expected);
    assert_eq!(report.certainty, expected);
    assert_eq!(
        replay
            .rows
            .iter()
            .any(|row| row.certainty == hyperlimit::Certainty::Approximate),
        expected == hyperlimit::Certainty::Approximate
    );
}

/// Exercise bounded determinant fallback and policy-qualified dense replay.
/// Each timed call checks its method or certainty receipt. The determinant
/// gets a fresh pivot per call because refining its sign can warm subsequent solves.
pub(super) fn bareiss_fallbacks(c: &mut Criterion) {
    c.bench_function("determinant_bareiss_delayed_positive_pivot_free_2", |b| {
        b.iter_batched(
            || {
                let pi = Real::pi();
                let [_, upper] = pi.certified_rational_interval(-256).unwrap();
                [
                    vec![Real::from(upper) - pi, Real::zero()],
                    vec![Real::zero(), Real::one()],
                ]
            },
            |matrix| {
                let report = determinant_bareiss(&matrix, -128).unwrap();
                assert_eq!(
                    report.method,
                    hypersolve::BareissDeterminantMethod::PivotFreeFaddeevLeverrier
                );
                report
            },
            BatchSize::SmallInput,
        );
    });

    let e = Real::e();
    let pi = Real::pi();
    let matrix = [vec![e.clone(), pi.clone()], vec![pi, e]];
    let rhs = [r(1), r(2)];
    c.bench_function("solve_dense_bareiss_transcendental_terminal_replay", |b| {
        b.iter(|| {
            let report = solve_dense_linear_system_bareiss(
                &matrix,
                &rhs,
                -128,
                hyperlimit::PredicatePolicy::APPROXIMATE_512,
            )
            .unwrap();
            check_two_row_replay(&report, hyperlimit::Certainty::Approximate);
            report
        });
    });
}
