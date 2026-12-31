//! Public status and report types for exact-aware SDF classification.
//!
//! The sign of a field can express membership without measuring distance.
//! Keep the metric status and decision evidence separate. Only certified
//! decisions can justify an exact topological conclusion. A report can
//! also carry an approximate label or an unresolved request.

use hyperlimit::{Certainty, Escalation, PredicateOutcome, RefinementNeed};

/// Preserve the weakest certainty used by a composed SDF decision.
#[inline(always)]
pub(crate) const fn merge_certainty(left: Certainty, right: Certainty) -> Certainty {
    match (left, right) {
        (Certainty::Approximate, _) | (_, Certainty::Approximate) => Certainty::Approximate,
        (Certainty::Filtered, _) | (_, Certainty::Filtered) => Certainty::Filtered,
        (Certainty::Exact, Certainty::Exact) => Certainty::Exact,
    }
}

/// Preserve the furthest escalation stage used by a composed SDF decision.
#[inline(always)]
pub(crate) const fn merge_stage(left: Escalation, right: Escalation) -> Escalation {
    if stage_rank(right) > stage_rank(left) {
        right
    } else {
        left
    }
}

/// Attach prerequisite decision provenance to a derived outcome.
#[inline(always)]
pub(crate) fn merge_outcome_provenance<T>(
    outcome: PredicateOutcome<T>,
    certainty: Certainty,
    stage: Escalation,
) -> PredicateOutcome<T> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: outcome_certainty,
            stage: outcome_stage,
        } => PredicateOutcome::decided(
            value,
            merge_certainty(certainty, outcome_certainty),
            merge_stage(stage, outcome_stage),
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Rank predicate stages for recording the furthest stage reached by a chain.
#[inline(always)]
const fn stage_rank(stage: Escalation) -> u8 {
    match stage {
        Escalation::Structural => 0,
        Escalation::Filter => 1,
        Escalation::Exact => 2,
        Escalation::Refined => 3,
        Escalation::Undecided => 4,
    }
}

/// Domain validity for a retained SDF expression.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfDomainStatus {
    /// All checked domain requirements are certified valid.
    Valid,
    /// At least one checked domain requirement is certified invalid.
    Invalid,
    /// Domain validity could not be certified.
    Unknown,
}

impl SdfDomainStatus {
    /// Invalid takes precedence over Unknown. Both components must be
    /// valid for the combined domain to be valid.
    pub const fn combine(self, other: Self) -> Self {
        match (self, other) {
            (Self::Invalid, _) | (_, Self::Invalid) => Self::Invalid,
            (Self::Unknown, _) | (_, Self::Unknown) => Self::Unknown,
            (Self::Valid, Self::Valid) => Self::Valid,
        }
    }
}

/// Structural classification for scheduling a differential query. The point
/// report carries the vector and evidence for the particular input.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfGradientStatus {
    /// The field has a symbolic derivative rule. Primitive domain admission
    /// and successful evaluation of its arguments are still required.
    ExactSymbolic,
    /// Conservative class for compositions and primitive families whose
    /// derivative may require a domain or branch decision. A tie between active slopes can
    /// leave the field without a derivative at the query point.
    PiecewiseExact,
    /// Gradient data is not available for this expression.
    Unavailable,
}

impl SdfGradientStatus {
    /// Either missing rule makes the pair unavailable. Even two symbolic
    /// rules can disagree at a min/max tie, so all other pairs are piecewise.
    pub const fn csg_pair(self, other: Self) -> Self {
        match (self, other) {
            (Self::Unavailable, _) | (_, Self::Unavailable) => Self::Unavailable,
            (Self::PiecewiseExact, _) | (_, Self::PiecewiseExact) => Self::PiecewiseExact,
            (Self::ExactSymbolic, Self::ExactSymbolic) => Self::PiecewiseExact,
        }
    }
}

/// Validity of a normal direction derived from an exact gradient.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfNormalStatus {
    /// A certified nonzero gradient gives an exact unnormalized normal direction.
    ExactDirection,
    /// The gradient is certified zero, so no normal direction exists.
    ZeroGradient,
    /// A normal direction could not be certified.
    Unknown,
}

impl SdfNormalStatus {
    /// Returns whether the status carries a usable exact direction.
    pub const fn has_direction(self) -> bool {
        matches!(self, Self::ExactDirection)
    }
}

/// Conservative Lipschitz evidence for a retained scalar field.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfLipschitzStatus {
    /// A global exact bound is structurally known.
    GlobalExact,
    /// A bound may be derived for a bounded query domain.
    LocalOnly,
    /// No Lipschitz evidence is currently exposed.
    Unknown,
}

impl SdfLipschitzStatus {
    /// Min and max preserve the larger bound. Both bounds must be global
    /// for a global claim. Unknown dominates, with remaining cases local.
    pub const fn csg_pair(self, other: Self) -> Self {
        match (self, other) {
            (Self::GlobalExact, Self::GlobalExact) => Self::GlobalExact,
            (Self::Unknown, _) | (_, Self::Unknown) => Self::Unknown,
            _ => Self::LocalOnly,
        }
    }
}

/// Metric meaning carried by an SDF or implicit-field expression.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfMetricStatus {
    /// The scalar is a true signed Euclidean distance where supported.
    ExactSignedDistance,
    /// The scalar has the correct inside/outside sign and zero set, but is not
    /// certified as a Euclidean distance.
    SignEquivalent,
    /// The scalar is an unsigned distance-like quantity.
    UnsignedDistance,
    /// The scalar is a conservative lower distance bound.
    ConservativeLowerBound,
    /// The value came from a sampled approximation.
    SampledApproximation,
    /// The value came from a lossy adapter such as preview meshing or shader
    /// lowering.
    LossyAdapterValue,
    /// No metric claim is available.
    Unknown,
}

impl SdfMetricStatus {
    /// Min and max of signed fields preserve sign semantics when both
    /// operands support them. Even two distances may lose the metric
    /// property. Other combinations carry no claim here.
    pub const fn csg_pair(self, other: Self) -> Self {
        match (self, other) {
            (Self::ExactSignedDistance, Self::ExactSignedDistance) => Self::SignEquivalent,
            (Self::SignEquivalent, Self::ExactSignedDistance)
            | (Self::ExactSignedDistance, Self::SignEquivalent)
            | (Self::SignEquivalent, Self::SignEquivalent) => Self::SignEquivalent,
            _ => Self::Unknown,
        }
    }

    /// Negate the field and exchange inside and outside. Signed distance
    /// and sign equivalence survive, as do sampling and loss qualifications.
    /// A negated unsigned distance can be negative. A negated lower bound
    /// becomes an upper bound. Neither has a matching status here.
    pub const fn complemented(self) -> Self {
        match self {
            Self::UnsignedDistance | Self::ConservativeLowerBound => Self::Unknown,
            other => other,
        }
    }
}

/// Local decision qualification or unresolved request attached to a report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfEvidenceStatus {
    /// Classification was decided by an exact or certified Hyper predicate.
    Certified {
        /// Certainty reported by the underlying predicate.
        certainty: Certainty,
        /// Escalation stage that decided the predicate.
        stage: Escalation,
    },
    /// Classification used the policy-authorized terminal approximation.
    Approximate {
        /// Escalation stage that produced the terminal approximation.
        stage: Escalation,
    },
    /// Classification could not be certified under the selected policy.
    Unknown {
        /// Additional capability requested by the underlying predicate.
        needed: RefinementNeed,
        /// Escalation stage where evaluation stopped.
        stage: Escalation,
    },
}

impl SdfEvidenceStatus {
    /// Convert a Hyperlimit predicate outcome into SDF evidence.
    pub const fn from_outcome<T>(outcome: &PredicateOutcome<T>) -> Self {
        match outcome {
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                stage,
                ..
            } => Self::Approximate { stage: *stage },
            PredicateOutcome::Decided {
                certainty, stage, ..
            } => Self::Certified {
                certainty: *certainty,
                stage: *stage,
            },
            PredicateOutcome::Unknown { needed, stage } => Self::Unknown {
                needed: *needed,
                stage: *stage,
            },
        }
    }

    /// Accept only Exact or Filtered certainty in a Certified record.
    /// This inspects labels without authenticating the underlying proof.
    pub const fn is_certified(self) -> bool {
        matches!(
            self,
            Self::Certified {
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        )
    }
}

/// Sign classification for a negative-inside field. Check the accompanying
/// [`SdfPointClassificationReport::evidence`] before relying on the sign.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfPointLocation {
    /// The query lies inside the negative side of the field.
    Inside,
    /// The query lies on the zero level set.
    Boundary,
    /// The query lies outside the field.
    Outside,
    /// The selected policy could not certify the location.
    Unknown,
}

impl SdfPointLocation {
    /// Returns the complemented location for `-field`.
    pub const fn complemented(self) -> Self {
        match self {
            Self::Inside => Self::Outside,
            Self::Boundary => Self::Boundary,
            Self::Outside => Self::Inside,
            Self::Unknown => Self::Unknown,
        }
    }
}

/// Whole-cell classification for a closed axis-aligned box.
///
/// Check [`SdfCellClassificationReport::evidence`] before using a sign to
/// exclude a zero of the field. An approximate label cannot certify
/// exclusion. A certified Boundary can also mean that the enclosure
/// left the question open.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfCellLocation {
    /// The query placed the entire cell strictly inside.
    ConservativeInside,
    /// A zero is possible. This includes proved contact and an enclosure
    /// spanning zero without any proved contact.
    Boundary,
    /// The query placed the entire cell strictly outside.
    ConservativeOutside,
    /// The selected policy could not certify a conservative answer.
    Unknown,
}

impl SdfCellLocation {
    /// Returns the complemented location for `-field`.
    pub const fn complemented(self) -> Self {
        match self {
            Self::ConservativeInside => Self::ConservativeOutside,
            Self::Boundary => Self::Boundary,
            Self::ConservativeOutside => Self::ConservativeInside,
            Self::Unknown => Self::Unknown,
        }
    }
}

/// Composed certainty and report consistency witnesses.
#[cfg(test)]
mod tests {
    use super::*;

    /// A positive unsigned value becomes negative. If b ≤ d then
    /// −b ≥ −d, so a lower bound alone cannot certify a lower bound
    /// after negation. Loss and sampling tags remain applicable.
    #[test]
    fn complement_preserves_only_sign_symmetric_metric_claims() {
        use SdfMetricStatus::*;
        for (input, expected) in [
            (ExactSignedDistance, ExactSignedDistance),
            (SignEquivalent, SignEquivalent),
            (UnsignedDistance, Unknown),
            (ConservativeLowerBound, Unknown),
            (SampledApproximation, SampledApproximation),
            (LossyAdapterValue, LossyAdapterValue),
            (Unknown, Unknown),
        ] {
            assert_eq!(input.complemented(), expected, "{input:?}");
        }
    }

    /// Check mixed certainty joins and manually inconsistent evidence.
    #[test]
    fn composed_certainty_never_upgrades_approximate_evidence() {
        assert_eq!(
            merge_certainty(Certainty::Exact, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(
            merge_certainty(Certainty::Filtered, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(
            merge_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );

        let outcome = PredicateOutcome::decided((), Certainty::Approximate, Escalation::Refined);
        let evidence = SdfEvidenceStatus::from_outcome(&outcome);
        assert_eq!(
            evidence,
            SdfEvidenceStatus::Approximate {
                stage: Escalation::Refined
            }
        );
        assert!(!evidence.is_certified());

        let malformed = SdfPointClassificationReport {
            point: hyperlimit::Point3::new(
                hyperreal::Real::zero(),
                hyperreal::Real::zero(),
                hyperreal::Real::zero(),
            ),
            location: SdfPointLocation::Inside,
            scalar_value: None,
            metric_status: SdfMetricStatus::Unknown,
            evidence: SdfEvidenceStatus::Certified {
                certainty: Certainty::Approximate,
                stage: Escalation::Refined,
            },
        };
        assert!(!malformed.is_self_consistent());
    }
}

/// Report returned by point classification.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfPointClassificationReport {
    /// Query point.
    pub point: hyperlimit::Point3,
    /// Decided or unknown point location.
    pub location: SdfPointLocation,
    /// Optional retained scalar or sign-equivalent value.
    pub scalar_value: Option<hyperreal::Real>,
    /// Metric claim for `scalar_value` and the underlying field.
    pub metric_status: SdfMetricStatus,
    /// Decision evidence for location, including prerequisites of a published scalar.
    pub evidence: SdfEvidenceStatus,
}

impl SdfPointClassificationReport {
    /// Validate report-field consistency without replaying the source expression.
    ///
    /// This is an audit helper for copied reports. It does not prove the
    /// classification correct; it only rejects internally inconsistent status
    /// combinations before downstream consumers rely on them.
    pub const fn is_self_consistent(&self) -> bool {
        match self.evidence {
            SdfEvidenceStatus::Certified { certainty, .. } => {
                !matches!(certainty, Certainty::Approximate)
                    && !matches!(self.location, SdfPointLocation::Unknown)
            }
            SdfEvidenceStatus::Approximate { .. } => {
                !matches!(self.location, SdfPointLocation::Unknown)
            }
            SdfEvidenceStatus::Unknown { .. } => matches!(self.location, SdfPointLocation::Unknown),
        }
    }
}

/// Report returned by AABB/cell classification.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfCellClassificationReport {
    /// First query corner, retained in the supplied axis order.
    pub min: hyperlimit::Point3,
    /// Opposite query corner, retained in the supplied axis order.
    pub max: hyperlimit::Point3,
    /// Conservative cell location.
    pub location: SdfCellLocation,
    /// Metric claim for the underlying field.
    pub metric_status: SdfMetricStatus,
    /// Local certainty and stage, or the reason a decision was unavailable.
    pub evidence: SdfEvidenceStatus,
}

impl SdfCellClassificationReport {
    /// Check that Unknown location and evidence coincide and that Certified
    /// carries a nonterminal certainty. An approximate location can pass.
    /// This does not replay the field or validate the corners or metric.
    pub const fn is_self_consistent(&self) -> bool {
        match self.evidence {
            SdfEvidenceStatus::Certified { certainty, .. } => {
                !matches!(certainty, Certainty::Approximate)
                    && !matches!(self.location, SdfCellLocation::Unknown)
            }
            SdfEvidenceStatus::Approximate { .. } => {
                !matches!(self.location, SdfCellLocation::Unknown)
            }
            SdfEvidenceStatus::Unknown { .. } => matches!(self.location, SdfCellLocation::Unknown),
        }
    }
}
