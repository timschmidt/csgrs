//! Check that replay summaries and sketch fixtures reject incomplete or contradictory evidence.

use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::RealSign;
use hypersolve::{
    CandidateResidualBall, CertifiedCandidateStatus, Constraint, ConstraintKind, EvaluationContext,
    Expr, Problem, SketchCompatibilityFixtureKind, SketchCompatibilityReplayReport,
    certify_candidate, certify_candidate_with_residual_balls, replay_sketch_compatibility_fixture,
    sketch_compatibility_fixtures,
};

/// Replay the catalog entry with its authored bindings and check the unmodified control.
fn replay(kind: SketchCompatibilityFixtureKind) -> SketchCompatibilityReplayReport {
    let fixture = sketch_compatibility_fixtures()
        .into_iter()
        .find(|fixture| fixture.kind == kind)
        .unwrap();
    let report = replay_sketch_compatibility_fixture(&fixture);
    assert!(report.is_certified_fixture(fixture.expected_generated_rows));
    report
}

/// A missing center invalidates point evidence even when all the replay totals still agree.
#[test]
fn fixture_requires_the_signed_residual() {
    let mut report = replay(SketchCompatibilityFixtureKind::Free3DPointCoincidence);
    report.certification.rows[1].signed_residual = None;
    assert!(!report.is_certified_fixture(3));
    assert!(!report.certification.all_satisfied());
    assert!(!report.certification.has_certified_violation());
}

/// An inequality proof cannot discharge an equality or vice versa, even within one fixture.
#[test]
fn proof_must_match_the_source_relation() {
    let report = replay(SketchCompatibilityFixtureKind::ConstraintCoverage2D);
    let rows = &report.certification.rows;
    let equality = rows
        .iter()
        .position(|r| r.kind == ConstraintKind::Equality)
        .unwrap();
    let bound = rows
        .iter()
        .position(|r| {
            matches!(
                r.status,
                CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
            )
        })
        .unwrap();
    for (target, source) in [(equality, bound), (bound, equality)] {
        let mut edited = report.clone();
        edited.certification.rows[target].status = rows[source].status.clone();
        assert!(!edited.is_certified_fixture(7));
        assert!(!edited.certification.all_satisfied());
        assert!(!edited.certification.has_certified_violation());
    }
}

/// An empty replay has no active proofs, failures, proposals or uncertainty to count.
#[test]
fn entity_only_replay_requires_zero_counts() {
    let report = replay(SketchCompatibilityFixtureKind::EntityCoverage);
    assert!(!report.certification.all_satisfied());
    for field in 0..5 {
        let mut edited = report.clone();
        match field {
            0 => edited.certification.certified_satisfied_rows = 1,
            1 => edited.certification.certified_violation_rows = 1,
            2 => edited.certification.bounded_unknown_rows = 1,
            3 => edited.certification.lossy_adapter_only_rows = 1,
            _ => edited.certification.replay_failure_rows = 1,
        }
        assert!(!edited.is_certified_fixture(0), "counter {field}");
    }
}

/// Supply all fifteen relation and sign pairs with the expected raw comparison.
fn check_relations(mut check: impl FnMut(Problem, ConstraintKind, bool)) {
    use ConstraintKind::*;
    for kind in [Equality, Soft, LessOrEqual, GreaterOrEqual, GreaterThan] {
        for raw in [-1, 0, 1] {
            let satisfied = match kind {
                Equality | Soft => raw == 0,
                LessOrEqual => raw <= 0,
                GreaterOrEqual => raw >= 0,
                GreaterThan => raw > 0,
            };
            let mut problem = Problem::default();
            let mut row = Constraint::equality("check", Expr::int(raw));
            row.kind = kind;
            problem.add_constraint(row);
            check(problem, kind, satisfied);
        }
    }
}

/// Verify point replay for every relation and reject a violation with a feasible sign.
#[test]
fn point_violation_requires_an_infeasible_sign() {
    check_relations(|problem, kind, satisfied| {
        let analysis = problem.analyze();
        let ctx = EvaluationContext::default();
        let mut point = certify_candidate(&analysis, &ctx);
        assert_eq!(point.all_satisfied(), satisfied);
        assert_eq!(point.has_certified_violation(), !satisfied);
        if let CertifiedCandidateStatus::CertifiedViolation { sign, .. } = &mut point.rows[0].status
        {
            *sign = if kind == ConstraintKind::GreaterThan {
                RealSign::Negative
            } else {
                RealSign::Zero
            };
            assert!(!point.has_certified_violation());
            assert!(!point.all_satisfied());
        }
    });
}

/// Replay every raw integer sign. Inverting the recorded verdict contradicts the
/// normalized sign even when the edited counters agree with the new flag.
#[test]
fn ball_sign_must_justify_its_verdict() {
    check_relations(|problem, _, satisfied| {
        let analysis = problem.analyze();
        let ctx = EvaluationContext::default();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let mut report = certify_candidate_with_residual_balls(
                &analysis,
                &ctx,
                &[CandidateResidualBall {
                    active_row: 0,
                    radius: 0.into(),
                }],
                policy,
            )
            .unwrap();
            assert_eq!(report.all_satisfied(), satisfied);
            assert_eq!(report.has_certified_violation(), !satisfied);
            let CertifiedCandidateStatus::BallSign {
                satisfied: flag,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            } = &mut report.rows[0].status
            else {
                panic!("integer point must have a certified ball sign")
            };
            *flag = !satisfied;
            report.certified_satisfied_rows = usize::from(!satisfied);
            report.certified_violation_rows = usize::from(satisfied);
            assert!(!report.all_satisfied());
            assert!(!report.has_certified_violation());
            assert!(!report.has_only_uncertainty());
        }
    });
}

/// An unresolved neighbor does not turn incomplete evidence into uncertainty alone.
#[test]
fn uncertainty_requires_other_proofs_to_be_intact() {
    let mut report = replay(SketchCompatibilityFixtureKind::Free3DPointCoincidence).certification;
    report.rows[0].status = CertifiedCandidateStatus::BoundedUnknown {
        min_precision: -512,
    };
    assert!(report.has_only_uncertainty());
    report.rows[2].signed_residual = None;
    assert!(!report.has_only_uncertainty());
    assert!(!report.all_satisfied());
    assert!(!report.has_certified_violation());
}
