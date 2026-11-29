//! Solver and projection proposal replay reports.
//!
//! Iterative closest-point projection, ray/level-set intersection, fitting, and
//! calibration are proposal mechanisms. `hypersdf` records those proposals and
//! replays their candidates through exact/certified field classification
//! instead of hiding numeric iteration inside topology decisions. This matches
//! the Hyper stack split where `hypersolve` owns residual
//! construction and nonlinear iteration while geometry crates own replayable
//! evidence.

use core::cmp::Ordering;
use hyperlimit::{Certainty, Escalation, Point3, PredicateOutcome};
use hyperreal::Real;

use crate::policy::{CONSTRUCTION_PREDICATE_POLICY, compare_reals_for_construction};
use crate::primitive::squared_distance3;
use crate::status::{
    SdfEvidenceStatus, SdfMetricStatus, SdfPointClassificationReport, SdfPointLocation,
    merge_certainty, merge_stage,
};

/// Kind of external proposal being replayed through `hypersdf`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfProjectionProposalKind {
    /// Closest-point projection candidate.
    ClosestPoint,
    /// Ray or segment level-set intersection candidate.
    LevelSetIntersection,
    /// Field fitting or calibration candidate.
    Fitting,
    /// Caller-defined proposal kind.
    External,
}

/// Acceptance status after exact/certified replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfProjectionReplayStatus {
    /// Candidate was replayed on the zero level set.
    BoundaryCertified,
    /// Candidate replayed strictly inside or outside, so it is not accepted as
    /// a zero-level projection.
    RejectedByClassification,
    /// The supplied classification has inconsistent fields, names another metric
    /// or was proved to refer to a different point.
    InconsistentReport,
    /// Candidate identity or a certified classification could not be established.
    Unknown,
}

/// Caller-supplied projection/intersection/fitting candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfProjectionProposal {
    /// Human-readable adapter or solver source.
    pub source: String,
    /// Proposal kind.
    pub kind: SdfProjectionProposalKind,
    /// Original query point.
    pub query: Point3,
    /// Candidate returned by an external proposal route.
    pub candidate: Point3,
}

impl SdfProjectionProposal {
    /// Construct a proposal from an external adapter or solver.
    pub fn new(
        source: impl Into<String>,
        kind: SdfProjectionProposalKind,
        query: Point3,
        candidate: Point3,
    ) -> Self {
        Self {
            source: source.into(),
            kind,
            query,
            candidate,
        }
    }
}

/// Exact replay report for a projection candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfProjectionReplayReport {
    /// Original proposal.
    pub proposal: SdfProjectionProposal,
    /// Classification of the candidate point.
    pub candidate_report: SdfPointClassificationReport,
    /// Squared displacement from query to candidate.
    pub displacement_squared: Real,
    /// Metric claim of the source field.
    pub metric_status: SdfMetricStatus,
    /// Evidence for the replay status, including the strict comparison that binds
    /// a supplied report to the candidate. A certified inconsistency describes
    /// a rejected report. Only `BoundaryCertified` admits zero-level membership.
    pub evidence: SdfEvidenceStatus,
    /// Acceptance status after replay.
    pub status: SdfProjectionReplayStatus,
}

impl SdfProjectionReplayReport {
    /// Bind a supplied field classification to the candidate by exact point
    /// equality. The caller supplies the classification from the intended field.
    /// For replay against a retained field, use [`crate::Sdf::replay_projection_proposal`].
    /// Boundary membership alone gives no closest-point or uniqueness guarantee.
    pub fn from_candidate_report(
        proposal: SdfProjectionProposal,
        candidate_report: SdfPointClassificationReport,
        metric_status: SdfMetricStatus,
    ) -> Self {
        let displacement_squared = squared_distance3(&proposal.query, &proposal.candidate);
        let (status, evidence) =
            replay_status(&proposal.candidate, &candidate_report, metric_status);
        Self {
            proposal,
            candidate_report,
            displacement_squared,
            metric_status,
            evidence,
            status,
        }
    }

    /// Recheck point identity, field qualifications, status and squared
    /// displacement from the stored inputs. Returns false for contradictory
    /// inputs or an unproved displacement. The source expression is external.
    pub fn is_self_consistent(&self) -> bool {
        let (status, evidence) = replay_status(
            &self.proposal.candidate,
            &self.candidate_report,
            self.metric_status,
        );
        if status == SdfProjectionReplayStatus::InconsistentReport
            || status != self.status
            || evidence != self.evidence
        {
            return false;
        }
        let displacement = squared_distance3(&self.proposal.query, &self.proposal.candidate);
        displacement == self.displacement_squared
            || matches!(
                compare_reals_for_construction(&displacement, &self.displacement_squared),
                PredicateOutcome::Decided {
                    value: Ordering::Equal,
                    ..
                }
            )
    }
}

/// Bind candidate, metric and classification. Structural identity suffices for
/// the ordinary replay path. Independently represented coordinates use a strict
/// semantic comparison before classification evidence can qualify the candidate.
fn replay_status(
    candidate: &Point3,
    report: &SdfPointClassificationReport,
    metric: SdfMetricStatus,
) -> (SdfProjectionReplayStatus, SdfEvidenceStatus) {
    let structural = SdfEvidenceStatus::Certified {
        certainty: Certainty::Exact,
        stage: Escalation::Structural,
    };
    if report.metric_status != metric || !report.is_self_consistent() {
        return (SdfProjectionReplayStatus::InconsistentReport, structural);
    }
    let identity = if *candidate == report.point {
        PredicateOutcome::decided(true, Certainty::Exact, Escalation::Structural)
    } else {
        hyperlimit::point3_equal(candidate, &report.point, CONSTRUCTION_PREDICATE_POLICY)
    };
    let (certainty, stage) = match identity {
        PredicateOutcome::Decided {
            value: true,
            certainty,
            stage,
        } => (certainty, stage),
        PredicateOutcome::Decided { value: false, .. } => {
            return (
                SdfProjectionReplayStatus::InconsistentReport,
                SdfEvidenceStatus::from_outcome(&identity),
            );
        }
        PredicateOutcome::Unknown { .. } => {
            return (
                SdfProjectionReplayStatus::Unknown,
                SdfEvidenceStatus::from_outcome(&identity),
            );
        }
    };
    match report.evidence {
        SdfEvidenceStatus::Certified {
            certainty: child,
            stage: child_stage,
        } => {
            let status = match report.location {
                SdfPointLocation::Boundary => SdfProjectionReplayStatus::BoundaryCertified,
                SdfPointLocation::Inside | SdfPointLocation::Outside => {
                    SdfProjectionReplayStatus::RejectedByClassification
                }
                SdfPointLocation::Unknown => SdfProjectionReplayStatus::InconsistentReport,
            };
            (
                status,
                SdfEvidenceStatus::Certified {
                    certainty: merge_certainty(certainty, child),
                    stage: merge_stage(stage, child_stage),
                },
            )
        }
        SdfEvidenceStatus::Approximate { stage: child_stage } => (
            SdfProjectionReplayStatus::Unknown,
            SdfEvidenceStatus::Approximate {
                stage: merge_stage(stage, child_stage),
            },
        ),
        unknown @ SdfEvidenceStatus::Unknown { .. } => {
            (SdfProjectionReplayStatus::Unknown, unknown)
        }
    }
}
