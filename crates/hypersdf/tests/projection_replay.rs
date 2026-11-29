//! Candidate classifications must refer to the point and metric used by replay.
use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{
    Sdf, SdfExpr, SdfProjectionProposal, SdfProjectionProposalKind, SdfProjectionReplayReport,
    SdfProjectionReplayStatus,
};

/// Query a coordinate field on its zero level, then supply that classification
/// for an off-surface point or change a previously consistent replay report.
#[test]
fn zero_level_certificate_cannot_move_to_another_point() {
    let field = Sdf::new(SdfExpr::x());
    let origin = Point3::new(0.into(), 0.into(), 0.into());
    let outside = Point3::new(1.into(), 0.into(), 0.into());
    let proposal = SdfProjectionProposal::new(
        "fixture",
        SdfProjectionProposalKind::ClosestPoint,
        outside.clone(),
        origin.clone(),
    );
    let mut valid = field.replay_projection_proposal(proposal.clone());
    assert_eq!(valid.status, SdfProjectionReplayStatus::BoundaryCertified);
    assert_eq!(valid.displacement_squared, Real::one());
    assert!(valid.is_self_consistent());
    let mut moved = proposal;
    moved.candidate = outside;
    let invalid = SdfProjectionReplayReport::from_candidate_report(
        moved.clone(),
        field.classify_point(&origin),
        field.metric_status(),
    );
    assert_eq!(
        invalid.status,
        SdfProjectionReplayStatus::InconsistentReport
    );
    assert!(!invalid.is_self_consistent());
    valid.proposal = moved;
    assert!(!valid.is_self_consistent());
}

/// Prove equality from the trigonometric identity when it is recognized;
/// an independent unresolved identity cannot authorize attaching the report.
#[test]
fn candidate_binding_uses_strict_semantic_equality() {
    let field = Sdf::new(SdfExpr::x());
    let origin = Point3::new(0.into(), 0.into(), 0.into());
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    assert_ne!(
        zero,
        Real::zero(),
        "the control must need semantic equality"
    );
    let hidden = uncertainty::terminal_zero(zero.clone());
    for (value, expected) in [
        (zero, SdfProjectionReplayStatus::BoundaryCertified),
        (hidden, SdfProjectionReplayStatus::Unknown),
    ] {
        let candidate = Point3::new(value, 0.into(), 0.into());
        let proposal = SdfProjectionProposal::new(
            "external",
            SdfProjectionProposalKind::LevelSetIntersection,
            origin.clone(),
            candidate,
        );
        let report = SdfProjectionReplayReport::from_candidate_report(
            proposal,
            field.classify_point(&origin),
            field.metric_status(),
        );
        assert_eq!(report.status, expected);
        if expected == SdfProjectionReplayStatus::Unknown {
            assert!(matches!(
                report.evidence,
                hypersdf::SdfEvidenceStatus::Unknown {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    ..
                }
            ));
        } else {
            assert!(report.evidence.is_certified());
        }
        assert!(report.is_self_consistent());
    }
}

/// Inspect a copied report for a changed displacement, invalid metric or
/// inconsistent evidence, and distinguish an approximate sign from a proof.
#[test]
fn replay_checks_metric_displacement_and_qualification() {
    use hypersdf::{SdfEvidenceStatus, SdfMetricStatus};
    let field = Sdf::new(SdfExpr::x());
    let origin = Point3::new(0.into(), 0.into(), 0.into());
    let outside = Point3::new(1.into(), 0.into(), 0.into());
    let proposal = SdfProjectionProposal::new(
        "fixture",
        SdfProjectionProposalKind::External,
        origin,
        outside.clone(),
    );
    let classify = || field.classify_point(&outside);
    let replay = |report, metric| {
        SdfProjectionReplayReport::from_candidate_report(proposal.clone(), report, metric)
    };
    let mut valid = replay(classify(), field.metric_status());
    assert_eq!(
        valid.status,
        SdfProjectionReplayStatus::RejectedByClassification
    );
    assert!(valid.is_self_consistent());
    valid.displacement_squared = Real::zero();
    assert!(!valid.is_self_consistent());
    let wrong = replay(classify(), SdfMetricStatus::Unknown);
    assert_eq!(wrong.status, SdfProjectionReplayStatus::InconsistentReport);
    assert!(!wrong.is_self_consistent());
    let mut supplied = classify();
    supplied.evidence = SdfEvidenceStatus::Approximate {
        stage: hyperlimit::Escalation::Refined,
    };
    let qualified = replay(supplied, field.metric_status());
    assert_eq!(qualified.status, SdfProjectionReplayStatus::Unknown);
    assert_eq!(
        qualified.evidence,
        SdfEvidenceStatus::Approximate {
            stage: hyperlimit::Escalation::Refined
        }
    );
    assert!(qualified.is_self_consistent());
}

#[path = "support/uncertainty.rs"]
mod uncertainty;
