//! Exact fixture identities and observable atlas completion contracts.

use super::*;

/// The public atlas outcome must retain a solver failure reason even when an
/// ordinary zero-residual control succeeds without taking a step.
#[test]
fn nonlinear_atlas_preserves_solver_status() {
    use perf_atlas::Outcome;
    let mut problem = Problem::default();
    let engine = ProposalEngineKind::Bfgs;
    assert!(nonlinear_proposal(&problem, engine).succeeded());
    let huge = Real::from(2).powi_i64(1024).unwrap();
    problem.add_constraint(Constraint::equality("huge", Expr::real(huge)));
    let failed = nonlinear_proposal(&problem, engine);
    assert!(!failed.succeeded());
    assert_eq!(failed.reason().as_deref(), Some("EvaluationFailed"));
}

/// Substitute both labeled roots using integer homogeneous coordinates, including gaps below f64 resolution.
#[test]
fn close_pair_has_the_advertised_roots() {
    for k in [1u32, 8, 64, 1024] {
        let denominator = BigInt::from(1) << k;
        let half: BigInt = &denominator / 2;
        let p = close_pair(4, k);
        for numerator in [
            half.clone(),
            half + 1,
            -&denominator,
            -(&denominator * 2i32),
        ] {
            let homogeneous: BigInt = p
                .iter()
                .enumerate()
                .map(|(i, c)| c * numerator.pow(i as u32) * denominator.pow((4 - i) as u32))
                .sum();
            assert_eq!(homogeneous, BigInt::from(0), "k={k}");
        }
    }
}

/// At degree two the leading monomial contributes to the quadratic coefficient.
#[test]
fn quadratic_mignotte_combines_like_terms() {
    assert_eq!(mignotte(2, 16), [-2, 64, -511].map(BigInt::from));
}

/// Mixed fixtures must respect the smallest published maximum degree for every family.
#[test]
fn mixed_polynomials_respect_degree_one() {
    for seed in 1..=64 {
        assert_eq!(fuzz_poly(1.0, &mut Rng::new(seed)).len(), 2, "seed {seed}");
    }
}

/// The linear term of x^8 − 2(2^k x − 1)^2 scales beyond machine shifts.
#[test]
fn cluster_coefficient_uses_the_whole_axis() {
    for k in [1, 62, 64, 128] {
        assert_eq!(mignotte_cluster(k)[1], BigInt::from(4) << k);
    }
}

/// A rootless polynomial is a completed isolation and supplies no refinement operand.
#[test]
fn refinement_requires_the_selected_root() {
    let p = radical(2, -1);
    isolate(&univariate(p.clone())).unwrap();
    assert!(
        refinement_input(&p, 0)
            .unwrap_err()
            .contains("no real root")
    );
    assert!(refinement_input(&radical(2, 2), 2).is_err());
    assert!(refinement_input(&radical(2, 2), 1).is_ok());
}

/// Certified isolation can stop before the requested width. A larger allowance must recover.
#[test]
fn budget_width_and_exhaustion_are_distinct() {
    let u = univariate(radical(3, 2));
    assert!(
        budgeted_isolation(&u, usize::MAX, 0)
            .unwrap_err()
            .contains("width")
    );
    assert!(
        budgeted_isolation(&u, 0, 64)
            .unwrap_err()
            .contains("RootRefinement")
    );
    budgeted_isolation(&u, usize::MAX, 64).unwrap();
}

/// Solving A x = b requires zero residuals in addition to a completed sign replay.
#[test]
fn sparse_replay_requires_the_planted_solution() {
    let (terms, rhs, mut solution) = tridiagonal(4, true, &mut Rng::new(9));
    replay_candidate(4, &terms, &rhs, &solution).unwrap();
    solution[2] += Real::one();
    assert!(
        replay_candidate(4, &terms, &rhs, &solution)
            .unwrap_err()
            .contains("nonzero")
    );
    assert!(
        replay_candidate(4, &terms, &rhs, &[])
            .unwrap_err()
            .contains("DimensionMismatch")
    );
}

/// The atlas must report a denied replay separately from a nonzero
/// residual, even when the planted solution satisfies every equation.
#[test]
fn sparse_replay_preserves_work_denial() {
    use hypersolve::work_budget::{WorkKind, consume};
    let (terms, rhs, solution) = tridiagonal(4, true, &mut Rng::new(9));
    let replay = || replay_candidate(4, &terms, &rhs, &solution);
    let result = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        let reason = replay().unwrap_err();
        assert!(reason.contains("WorkDenied"), "{reason}");
        assert!(reason.contains("RootRefinement"), "{reason}");
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::RootRefinement);
    replay().unwrap();
}

/// The deficient sweep promises floor(n/2) independent rows, including its one-variable endpoint.
#[test]
fn planted_affine_ranks_match_the_axis() {
    for n in [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 16, 24, 32] {
        for deficient in [true, false] {
            let (problem, _) = affine_system(n, deficient, &Real::zero(), &mut Rng::new(13));
            let report = analyze_exact_affine_rank(&problem.analyze(), MIN_PRECISION);
            let rank = Some(if deficient { n / 2 } else { n });
            assert_eq!(report.status, ExactAffineRankStatus::Certified);
            assert_eq!(report.coefficient_rank, rank);
            assert_eq!(report.augmented_rank, rank);
            check_planted_rank(&problem, deficient).unwrap();
            assert!(check_planted_rank(&problem, !deficient).is_err());
        }
    }
}

/// The balanced reduction uses zero as its identity and sums products in input order.
#[test]
fn balanced_sum_of_products_has_the_labeled_value() {
    assert_eq!(
        balanced_sum(&[]).eval_real(&Default::default()).unwrap(),
        Real::zero()
    );
    let p = program("balanced sum of products", 4);
    assert_eq!(
        p.eval_real(&[int(2), int(3), int(5), int(7)], &mut graph())
            .unwrap(),
        [int(70)]
    );
}

/// A source pole keeps its Taylor refusal through the shared reporting interface.
#[test]
fn taylor_reports_pole_and_recovers_on_regular_domain() {
    use perf_atlas::Outcome;
    let p = taylor_program("1/(1−x)");
    let bad = taylor_model(&p, taylor_request(1, 2, 0));
    assert!(bad.reason().unwrap().contains("ContainsZero"));
    assert!(taylor_model(&p, taylor_request(1, 2, 4)).succeeded());
}

/// The modular filter can prove coprimality, while a shared factor only yields an indication.
#[test]
fn modular_status_keeps_qualification() {
    use perf_atlas::Outcome;
    let p = radical(2, 2);
    for (q, reason) in [
        (radical(2, 3), None),
        (p.clone(), Some("CommonFactorLikely")),
    ] {
        let result = completed(
            univariate_polynomials_modular_coprimality(&p, &q),
            &[ModularCoprimality::Coprime],
        );
        assert_eq!(result.succeeded(), reason.is_none());
        assert_eq!(result.reason().as_deref(), reason);
    }
}

/// Factoring or planting a double contact must leave the total degree on its labeled axis.
#[test]
fn planted_factors_preserve_degree_and_contact() {
    for degree in [2, 4, 8, 24] {
        let mut rng = Rng::new(9);
        let repeated = repeated_factor_polynomial(degree, &mut rng);
        assert_eq!(repeated.len(), degree + 1);
        assert!(square_free_part(repeated, POLICY).unwrap().len() <= degree);
        for touching in [false, true] {
            let p = nonnegative_polynomial(degree, touching, &mut rng);
            assert_eq!(p.len(), degree + 1);
            let x = frac(1, 3);
            let at_contact = p.iter().rev().fold(Real::zero(), |y, c| y * &x + c);
            if touching {
                assert_eq!(at_contact.exact_rational(), Some(Rational::zero()));
            } else {
                assert!(
                    (at_contact)
                        .certified_cmp_until(
                            &Real::one(),
                            hyperreal::Real::DEFAULT_COMPARISON_FLOOR
                        )
                        .ordering()
                        .unwrap()
                        .is_ge()
                );
            }
        }
    }
}

/// A monic draw can have only negative roots or no real root. Preserve both cases in operand setup.
#[test]
fn monic_draw_preserves_signed_roots_and_rootless_status() {
    assert_eq!(
        top_root(radical(2, -1)).unwrap_err(),
        AlgebraicRootRepresentationStatus::NoRealRoots
    );
    let negative = top_root(vec![int(2), int(3), int(1)]).unwrap();
    assert_eq!(negative.interval_index, 1);
    let interval = &negative.interval;
    if let Some(point) = &interval.exact_root {
        assert_eq!(point.exact_rational(), int(-1).exact_rational());
    } else {
        assert!(
            (interval.lower)
                .certified_cmp_until(&int(-2), hyperreal::Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_ge()
                && (interval.lower)
                    .certified_cmp_until(&int(-1), hyperreal::Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .unwrap()
                    .is_lt()
        );
        assert!(
            (interval.upper)
                .certified_cmp_until(&int(-1), hyperreal::Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_ge()
        );
    }
}

/// A completed empty-input query has no homogeneous degree to measure.
/// Only a produced row counts, and work or storage failures keep their cause.
#[test]
fn composition_requires_an_output_row() {
    use hypersolve::PolynomialProofError::StorageUnavailable;
    use perf_atlas::Outcome;
    let evaluate = |p: &[Real]| {
        polynomial_outcome(compose_univariate_polynomial_linear_fractional(
            p,
            &int(3),
            &int(1),
            &int(2),
            &int(5),
            POLICY,
        ))
    };
    assert!(evaluate(&[int(0)]).succeeded());
    let declined = evaluate(&[]);
    assert!(!declined.succeeded());
    assert_eq!(declined, Err(None));
    let failure = polynomial_outcome::<Vec<Real>, _>(Err(StorageUnavailable));
    assert!(!failure.succeeded());
    assert_eq!(failure, Err(Some(StorageUnavailable)));
}

/// Only an actual sign completes an atlas sample. A selected endpoint
/// is a decline, while cancellation must retain its resource reason.
#[test]
fn selected_root_atlas_completion() {
    use hypersolve::classification::UncertaintyReason::BudgetExhausted;
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    use perf_atlas::Outcome;
    let p = [int(-1), int(1)];
    let sign = |lower| {
        let interval = IsolatedRootInterval {
            lower: int(lower),
            upper: int(2),
            exact_root: None,
            distinct_root_count: 1,
        };
        polynomial_outcome(sign_at_selected_root(&p, &p, &interval))
    };
    assert_eq!(sign(0), Ok(std::cmp::Ordering::Equal));
    assert!(sign(0).succeeded());
    let decline = sign(1);
    assert!(!decline.succeeded());
    assert_eq!(decline, Err(None));
    let token = CancellationToken::new();
    token.cancel();
    let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let denied = sign(0);
        assert!(!denied.succeeded());
        assert_eq!(denied, Err(Some(BudgetExhausted)));
    });
    assert!(denied.result.is_err());
    assert_eq!(sign(0), Ok(std::cmp::Ordering::Equal));
}

/// A valid replay for a different system cannot validate the planted
/// coordinates. All strategies must reject the perturbed fixture and
/// preserve work denial independently of the mismatch.
#[test]
fn sparse_solve_checks_the_planted_coordinates_and_denial() {
    use hypersolve::work_budget::{WorkKind, consume};
    let (terms, rhs, expected) = tridiagonal(5, false, &mut Rng::new(9));
    let mut wrong = expected.clone();
    wrong[2] += Real::one();
    for kind in ["general", "pattern-preserving", "minimum-degree"] {
        let solve = |x: &[Real]| sparse_solve(kind, &terms, &rhs, x);
        assert_eq!(solve(&wrong).unwrap_err(), "unexpected source solution");
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            let error = solve(&expected).unwrap_err();
            assert!(
                error.contains("WorkDenied") && error.contains("RootRefinement"),
                "{error}"
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        solve(&expected).unwrap();
    }
}

/// Change one receipt at a time on a completed solve. Neither a rejected
/// row nor an approximate decision may enter the exact series.
#[test]
fn dense_solve_requires_certified_receipts() {
    use hyperlimit::Certainty;
    let a = [vec![int(2), int(1)], vec![int(1), int(-1)]];
    let b = [int(5), int(1)];
    assert_eq!(dense_solve(&a, &b).unwrap(), [int(2), int(1)]);
    assert!(
        dense_solve(&a, &[])
            .unwrap_err()
            .contains("DimensionMismatch")
    );
    let report = solve_dense_linear_system_bareiss(&a, &b, MIN_PRECISION, POLICY).unwrap();
    let check = |r| solve_checks::dense(r, 2);
    let mut bad = report.clone();
    bad.residual_replay.accepted = false;
    assert_eq!(check(&bad), Err("rejected dense replay"));
    let mut bad = report.clone();
    bad.certainty = Certainty::Approximate;
    assert_eq!(check(&bad), Err("approximate dense solve"));
    let mut bad = report.clone();
    bad.residual_replay.certainty = Certainty::Approximate;
    assert_eq!(check(&bad), Err("approximate dense replay"));
    let mut bad = report.clone();
    bad.residual_replay.rows[1].certainty = Certainty::Approximate;
    assert_eq!(check(&bad), Err("approximate dense replay"));
    let mut bad = report.clone();
    bad.residual_replay.rows[1].row_index = 0;
    assert!(check(&bad).is_err());
    check(&report).unwrap();
}

/// Both orders of a permuted solve and both representations of a
/// materialized solve must pass, even when all coordinates are correct.
#[test]
fn nested_replays_are_required() {
    let (terms, rhs, x) = tridiagonal(4, false, &mut Rng::new(7));
    let mut general =
        solve_sparse_linear_system_bareiss(4, 4, &terms, &rhs, MIN_PRECISION).unwrap();
    solve_checks::general(&general, &x).unwrap();
    general.dense_solve.residual_replay.accepted = false;
    assert!(solve_checks::general(&general, &x).is_err());
    general.dense_solve.residual_replay.accepted = true;
    general.sparse_residual_replay.accepted = false;
    assert!(solve_checks::general(&general, &x).is_err());
    let mut reordered =
        solve_sparse_linear_system_bareiss_minimum_degree(4, 4, &terms, &rhs, MIN_PRECISION)
            .unwrap();
    solve_checks::reordered(&reordered, &x).unwrap();
    reordered.source_residual_replay.accepted = false;
    assert!(solve_checks::reordered(&reordered, &x).is_err());
    reordered.source_residual_replay.accepted = true;
    reordered.permuted_solve.sparse_residual_replay.accepted = false;
    assert!(solve_checks::reordered(&reordered, &x).is_err());
    reordered.permuted_solve.sparse_residual_replay.accepted = true;
    reordered.permuted_solve.sparse_residual_replay.rows.pop();
    assert!(solve_checks::reordered(&reordered, &x).is_err());
}
