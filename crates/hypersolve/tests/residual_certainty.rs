//! Preserve source-row identity and scalar certainty in residual-ball certification.

use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::{Real, RealSign};
use hypersolve::{
    CandidateResidualBall, CertifiedCandidateStatus, Constraint, ConstraintKind, EvaluationContext,
    Expr, FailedConstraintStatus, IntervalBoxCertificationPackage, IntervalBoxCertificationStatus,
    Problem, certify_candidate_with_residual_balls, certify_interval_box_candidate,
    diagnose_failed_constraints_from_certification,
};

/// Return a signed step of magnitude 2^-2048 with an optional
/// angle-addition zero that hides the sign at the predicate floor.
fn signed_step(positive: bool, exact_control: bool) -> Real {
    // The angle-addition identity is independently zero; the retained tiny
    // rational shift makes every equality/soft residual strictly nonzero.
    let zero = if exact_control {
        Real::zero()
    } else {
        (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin()
    };
    let tiny = Real::from(2).powi_i64(-2048).unwrap();
    zero + if positive { tiny } else { -tiny }
}

/// Use the signed step as the only active constraint in a scalar replay.
fn problem(kind: ConstraintKind, positive: bool, exact_control: bool) -> Problem {
    let value = signed_step(positive, exact_control);
    let mut problem = Problem::default();
    problem.add_constraint(Constraint {
        name: "nonzero residual".to_owned(),
        kind,
        residual: Expr::real(value),
        weight: Real::one(),
        active: true,
    });
    problem
}

/// Check every sign, certainty and satisfaction combination in a ball receipt.
#[test]
fn ball_summary_helpers_require_exact_or_filtered_evidence() {
    for certainty in [
        Certainty::Exact,
        Certainty::Filtered,
        Certainty::Approximate,
    ] {
        for sign in [RealSign::Negative, RealSign::Zero, RealSign::Positive] {
            for satisfied in [false, true] {
                let status = CertifiedCandidateStatus::BallSign {
                    sign,
                    certainty,
                    satisfied,
                };
                let certified = certainty != Certainty::Approximate;
                assert_eq!(status.is_certified_satisfied(), certified && satisfied);
                assert_eq!(status.is_certified_violation(), certified && !satisfied);
                assert_eq!(status.is_unknown(), !certified);
                assert!(!status.is_lossy_adapter_only());
            }
        }
    }
}

/// Compare positive and negative subterminal residuals with exact rational controls at both policies.
#[test]
fn approximate_residual_receipts_never_become_exact_summary_claims() {
    for kind in [
        ConstraintKind::Equality,
        ConstraintKind::Soft,
        ConstraintKind::LessOrEqual,
        ConstraintKind::GreaterOrEqual,
    ] {
        for positive in [false, true] {
            for exact_control in [false, true] {
                for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                    let problem = problem(kind, positive, exact_control);
                    let report = certify_candidate_with_residual_balls(
                        &problem.analyze(),
                        &EvaluationContext::default(),
                        &[CandidateResidualBall {
                            active_row: 0,
                            radius: Real::zero(),
                        }],
                        policy,
                    )
                    .unwrap();
                    assert_eq!(report.rows.len(), 1);
                    assert_eq!(report.rows[0].constraint_index, 0);
                    assert_eq!(report.rows[0].kind, kind);
                    assert!(report.rows[0].signed_residual.is_some());
                    assert_eq!(report.replay_failure_rows, 0);
                    assert_eq!(report.lossy_adapter_only_rows, 0);
                    if exact_control {
                        let satisfied = matches!(
                            (kind, positive),
                            (ConstraintKind::LessOrEqual, false)
                                | (ConstraintKind::GreaterOrEqual, true)
                        );
                        assert!(matches!(
                            report.rows[0].status,
                            CertifiedCandidateStatus::BallSign {
                                certainty: Certainty::Exact | Certainty::Filtered,
                                ..
                            }
                        ));
                        assert_eq!(report.all_satisfied(), satisfied);
                        assert_eq!(report.has_certified_violation(), !satisfied);
                        assert_eq!(report.bounded_unknown_rows, 0);
                    } else {
                        if policy == PredicatePolicy::STRICT {
                            assert!(matches!(
                                report.rows[0].status,
                                CertifiedCandidateStatus::BallUnknown(
                                    hyperlimit::PredicateRefinement {
                                        needed: hyperlimit::RefinementNeed::RealRefinement,
                                        stage: hyperlimit::Escalation::Filter
                                    }
                                )
                            ));
                        } else {
                            assert!(matches!(
                                report.rows[0].status,
                                CertifiedCandidateStatus::BallSign {
                                    certainty: Certainty::Approximate,
                                    sign: RealSign::Zero,
                                    satisfied: true
                                }
                            ));
                        }
                        assert_eq!(report.certified_satisfied_rows, 0);
                        assert_eq!(report.certified_violation_rows, 0);
                        assert_eq!(report.bounded_unknown_rows, 1);
                        assert!(!report.all_satisfied());
                        assert!(!report.has_certified_violation());
                        assert!(report.has_only_uncertainty());
                    }
                }
            }
        }
    }
}

/// Run all three box packages on subterminal point residuals and retain their unresolved status.
#[test]
fn interval_box_facades_preserve_residual_uncertainty() {
    for kind in [
        ConstraintKind::Equality,
        ConstraintKind::Soft,
        ConstraintKind::LessOrEqual,
        ConstraintKind::GreaterOrEqual,
    ] {
        for positive in [false, true] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                for package in [
                    IntervalBoxCertificationPackage::Affine,
                    IntervalBoxCertificationPackage::UnivariateQuadratic,
                    IntervalBoxCertificationPackage::MultivariateQuadratic,
                ] {
                    let problem = problem(kind, positive, false);
                    let report = certify_interval_box_candidate(
                        &problem.analyze(),
                        &EvaluationContext::default(),
                        vec![],
                        package,
                        policy,
                    );
                    assert_eq!(report.status(), IntervalBoxCertificationStatus::Unknown);
                    let inner = report.certification().unwrap();
                    assert_eq!(inner.certified_satisfied_rows, 0);
                    assert_eq!(inner.certified_violation_rows, 0);
                    assert_eq!(inner.bounded_unknown_rows, 1);
                }
            }
        }
    }
}

/// Track the approximate receipt from candidate replay into the failed-constraint diagnostic.
#[test]
fn failed_constraint_diagnostics_retain_approximate_ball_receipts() {
    let problem = problem(ConstraintKind::Equality, true, false);
    let analysis = problem.analyze();
    let report = certify_candidate_with_residual_balls(
        &analysis,
        &EvaluationContext::default(),
        &[CandidateResidualBall {
            active_row: 0,
            radius: Real::zero(),
        }],
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let original = report.rows[0].clone();
    let diagnostic = diagnose_failed_constraints_from_certification(&analysis, report, -512);
    assert_eq!(diagnostic.rows.len(), 1);
    assert_eq!(diagnostic.rows[0].constraint_index, 0);
    assert_eq!(
        diagnostic.rows[0].status,
        FailedConstraintStatus::BoundedUnknown
    );
    assert_eq!(diagnostic.rows[0].certification.as_ref(), Some(&original));
}

/// A source index is not an active-row ordinal after an inactive constraint.
/// A missing requested ball must prevent publication of a successful point proof.
#[test]
fn missing_ball_selector_cannot_publish_a_successful_point_report() {
    let mut problem = Problem::default();
    let mut inactive = Constraint::equality("inactive", Expr::int(1));
    inactive.active = false;
    problem.add_constraint(inactive);
    problem.add_constraint(Constraint::equality("active", Expr::zero()));
    let analysis = problem.analyze();
    let ctx = EvaluationContext::default();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let select = |active_row, radius: i32| CandidateResidualBall {
            active_row,
            radius: radius.into(),
        };
        for absent in [1, usize::MAX] {
            assert_eq!(
                certify_candidate_with_residual_balls(
                    &analysis,
                    &ctx,
                    &[select(0, 0), select(absent, 1)],
                    policy
                )
                .unwrap_err(),
                hypersolve::ResidualBallIndexError {
                    ball_index: 1,
                    active_row: absent,
                    active_row_count: 1
                }
            );
        }
        for (radii, satisfied) in [([1, 0], true), ([0, 1], false)] {
            let report = certify_candidate_with_residual_balls(
                &analysis,
                &ctx,
                &radii.map(|r| select(0, r)),
                policy,
            )
            .unwrap();
            assert_eq!(report.rows.len(), 1);
            assert_eq!(report.rows[0].constraint_index, 1);
            assert_eq!(report.all_satisfied(), satisfied);
            assert_eq!(report.bounded_unknown_rows, usize::from(!satisfied));
        }
        let empty = Problem::default();
        assert_eq!(
            certify_candidate_with_residual_balls(&empty.analyze(), &ctx, &[select(0, 0)], policy)
                .unwrap_err(),
            hypersolve::ResidualBallIndexError {
                ball_index: 0,
                active_row: 0,
                active_row_count: 0
            }
        );
    }
}

/// A certified zero from a point ball licenses the same affine rank check as point replay.
#[test]
fn filtered_zero_preserves_redundancy_and_source_rank_evidence() {
    for kind in [ConstraintKind::Equality, ConstraintKind::Soft] {
        let mut problem = Problem::default();
        let x = problem.add_variable("x", Real::one());
        let residual = Expr::anonymous_symbol(x.into()) - Expr::int(1);
        let mut selected = Constraint::equality("selected", residual.clone());
        selected.kind = kind;
        problem.add_constraint(selected);
        problem.add_constraint(Constraint::equality("multiple", Expr::int(2) * residual));
        let analysis = problem.analyze();
        let ctx = hypersolve::context_from_problem(&problem);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = certify_candidate_with_residual_balls(
                &analysis,
                &ctx,
                &[CandidateResidualBall {
                    active_row: 0,
                    radius: Real::zero(),
                }],
                policy,
            )
            .unwrap();
            let receipt = report.rows[0].clone();
            assert!(matches!(
                receipt.status,
                CertifiedCandidateStatus::BallSign {
                    certainty: Certainty::Exact | Certainty::Filtered,
                    sign: RealSign::Zero,
                    satisfied: true
                }
            ));
            let diagnostics =
                diagnose_failed_constraints_from_certification(&analysis, report, -512);
            assert_eq!(diagnostics.rank_redundant_rows, 2);
            assert!(diagnostics.only_rank_redundancy());
            assert_eq!(diagnostics.rows[0].certification.as_ref(), Some(&receipt));
            for (index, row) in diagnostics.rows.iter().enumerate() {
                assert_eq!(row.constraint_index, index);
                let reduced = row.rank_without_row.as_ref().unwrap();
                assert_eq!(reduced.coefficient_rank, Some(1));
                assert_eq!(reduced.augmented_rank, Some(1));
            }
        }
    }
}

/// Replacing a proof by an unresolved ball decision must invalidate the
/// verdict even when the stored counters and the row count are unchanged.
#[test]
fn current_residual_rows_override_stale_satisfaction() {
    let ctx = EvaluationContext::default();
    let exact = problem(ConstraintKind::LessOrEqual, false, true);
    let unresolved = problem(ConstraintKind::Equality, true, false);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = hypersolve::certify_candidate(&exact.analyze(), &ctx);
        assert!(report.all_satisfied());
        let other = certify_candidate_with_residual_balls(
            &unresolved.analyze(),
            &ctx,
            &[CandidateResidualBall {
                active_row: 0,
                radius: Real::zero(),
            }],
            policy,
        )
        .unwrap();
        assert!(other.rows[0].status.is_unknown());
        report.rows = other.rows;
        assert_eq!(report.certified_satisfied_rows, 1);
        assert!(!report.all_satisfied());
        assert!(!report.has_certified_violation());
        assert!(report.has_only_uncertainty());
    }
}

/// Satisfaction requires consistent replay totals, including the subset
/// of unresolved rows carrying proposal-only evidence.
#[test]
fn current_residual_rows_reject_conflicting_totals() {
    let exact = problem(ConstraintKind::LessOrEqual, false, true);
    let report = hypersolve::certify_candidate(&exact.analyze(), &EvaluationContext::default());
    for field in 0..5 {
        let mut edited = report.clone();
        match field {
            0 => edited.certified_satisfied_rows = 0,
            1 => edited.certified_violation_rows = 1,
            2 => edited.bounded_unknown_rows = 1,
            3 => edited.lossy_adapter_only_rows = 1,
            _ => edited.replay_failure_rows = 1,
        }
        assert!(!edited.all_satisfied(), "counter {field}");
        assert!(!edited.has_certified_violation());
        assert!(!edited.has_only_uncertainty());
    }
}

/// A violation follows the retained row in either direction of a swap.
/// Clearing the rows cannot leave an existential proof behind.
#[test]
fn current_residual_rows_determine_violations() {
    let ctx = EvaluationContext::default();
    let mut valid = hypersolve::certify_candidate(
        &problem(ConstraintKind::LessOrEqual, false, true).analyze(),
        &ctx,
    );
    let mut failed = hypersolve::certify_candidate(
        &problem(ConstraintKind::Equality, false, true).analyze(),
        &ctx,
    );
    assert!(valid.all_satisfied());
    assert!(failed.has_certified_violation());
    std::mem::swap(&mut valid.rows, &mut failed.rows);
    assert!(valid.has_certified_violation());
    assert!(!valid.all_satisfied());
    assert!(!failed.has_certified_violation());
    assert!(!failed.all_satisfied());
    failed.rows.clear();
    assert!(!failed.has_certified_violation());
    assert!(!failed.all_satisfied());
    assert!(!failed.has_only_uncertainty());
}

/// Uncertainty may coexist with satisfied rows. A replay failure, invalid
/// radius or proved violation precludes an uncertainty-only report.
#[test]
fn current_residual_rows_distinguish_uncertainty_from_failure() {
    let ctx = EvaluationContext::default();
    let mut mixed = problem(ConstraintKind::Equality, false, false);
    mixed.add_constraint(Constraint::equality("zero", Expr::zero()));
    let mut report = hypersolve::certify_candidate(&mixed.analyze(), &ctx);
    assert!(report.has_only_uncertainty());
    let failed = hypersolve::certify_candidate(
        &problem(ConstraintKind::Equality, false, true).analyze(),
        &ctx,
    );
    for status in [
        CertifiedCandidateStatus::InvalidBallRadius,
        CertifiedCandidateStatus::ReplayFailure {
            error: hypersolve::EvalError::Expr(hypersolve::ExprEvalError::UnboundSymbol(
                hypersolve::SymbolRef::new(hypersolve::SymbolId(0), Some("unbound".into())),
            )),
        },
        failed.rows[0].status.clone(),
    ] {
        report.rows[1].status = status;
        assert!(!report.has_only_uncertainty());
    }
    report.rows.clear();
    assert!(!report.has_only_uncertainty());
}

/// A successful equality at the center cannot certify the whole interval.
/// Keep a mixed endpoint pair, an unresolved radius and a proved domain
/// error distinct even when the same constraint is replayed repeatedly.
#[test]
fn residual_ball_distinguishes_mixed_unknown_and_invalid() {
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality("origin", Expr::zero()));
    let analysis = problem.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let replay = |radius| {
            certify_candidate_with_residual_balls(
                &analysis,
                &EvaluationContext::default(),
                &[CandidateResidualBall {
                    active_row: 0,
                    radius,
                }],
                policy,
            )
            .unwrap()
        };
        let hidden = signed_step(false, false);
        let unresolved = replay(hidden.clone());
        assert_eq!(
            unresolved.rows[0].status,
            CertifiedCandidateStatus::BallUnknown(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Filter,
            })
        );
        assert!(unresolved.has_only_uncertainty());
        assert!(!unresolved.all_satisfied());
        let mixed = replay(Real::one());
        assert_eq!(
            mixed.rows[0].status,
            CertifiedCandidateStatus::MixedBallSigns {
                certainty: Certainty::Filtered
            }
        );
        assert!(mixed.has_only_uncertainty());
        assert_eq!(mixed.bounded_unknown_rows, 1);
        assert!(!mixed.has_certified_violation());
        assert_eq!(
            hidden.certified_cmp_until(&Real::zero(), -2304).ordering(),
            Some(core::cmp::Ordering::Less)
        );
        let invalid = replay(hidden);
        assert_eq!(
            invalid.rows[0].status,
            CertifiedCandidateStatus::InvalidBallRadius
        );
        assert_eq!(invalid.replay_failure_rows, 1);
        assert!(!invalid.has_only_uncertainty());
        assert!(replay(Real::zero()).all_satisfied());
    }
}

/// A near-zero lower endpoint and a strictly positive upper endpoint
/// give a qualified mixed pair. The original refusal survives a strict retry.
#[test]
fn residual_ball_preserves_mixed_sign_qualification() {
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality(
        "touch",
        Expr::real(Real::one() + signed_step(false, false)),
    ));
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let report = certify_candidate_with_residual_balls(
            &problem.analyze(),
            &EvaluationContext::default(),
            &[CandidateResidualBall {
                active_row: 0,
                radius: Real::one(),
            }],
            policy,
        )
        .unwrap();
        let expected = if policy == PredicatePolicy::STRICT {
            CertifiedCandidateStatus::BallUnknown(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Filter,
            })
        } else {
            CertifiedCandidateStatus::MixedBallSigns {
                certainty: Certainty::Approximate,
            }
        };
        assert_eq!(report.rows[0].status, expected);
        assert!(report.has_only_uncertainty());
        assert_eq!(report.bounded_unknown_rows, 1);
        assert!(!report.all_satisfied());
        assert!(!report.has_certified_violation());
    }
}
