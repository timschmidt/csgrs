//! Exact PCB path rule wrappers backed by `hyperpath` geometry.
//!
//! `hyperpath` owns traces, pads, vias, board outlines, and exact geometric
//! helper predicates. This module owns fabrication-readiness policy labels that
//! interpret those exact path objects as DRC/DFM evidence.

use hyperlimit::PredicatePolicy;
use hyperpath::{PcbViaStack, ViaDrillIntent};
use hyperreal::Real;

/// Exact annular-ring certification result.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AnnularRingStatus {
    /// The via land is certified large enough for drill plus minimum ring.
    Certified,
    /// The via land is certified too small.
    Violation,
    /// No drill diameter was available.
    UnknownNoDrill,
    /// The minimum annular ring was invalid.
    InvalidMinimum,
    /// Exact comparison could not decide.
    Unknown,
}

/// Exact fabrication-policy class for a retained via drill.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaDrillPolicyClass {
    /// No drill diameter was available.
    MissingDrill,
    /// A plated drill is present; annular-ring certification applies.
    PlatedCopperVia,
    /// A non-plated drill is present; annular-ring certification is not applicable.
    NonPlatedMechanicalHole,
    /// A drill exists, but the plating intent was not retained.
    UnspecifiedDrilledHole,
}

/// Exact via drill fabrication-policy report.
#[derive(Clone, Debug, PartialEq)]
pub struct ViaDrillPolicyReport {
    /// Classified drill policy.
    pub class: ViaDrillPolicyClass,
    /// Retained drill intent.
    pub intent: ViaDrillIntent,
    /// Exact drill diameter when present.
    pub drill_diameter: Option<Real>,
    /// Annular-ring certification for plated drills.
    pub annular_ring: Option<AnnularRingStatus>,
}

/// Translate the Hyperpath ring certificate into a DRC status. The minimum sign
/// and the land margin each require a certified decision. A missing drill,
/// invalid minimum and unresolved predicate remain distinct outcomes.
pub fn certify_annular_ring(
    via: &PcbViaStack,
    minimum: &Real,
    policy: PredicatePolicy,
) -> AnnularRingStatus {
    use hyperpath::ViaAnnularRingReport as Ring;
    match via.certify_annular_ring(minimum, policy) {
        Ring::Certified => AnnularRingStatus::Certified,
        Ring::Violation => AnnularRingStatus::Violation,
        Ring::UnknownNoDrill => AnnularRingStatus::UnknownNoDrill,
        Ring::InvalidMinimum => AnnularRingStatus::InvalidMinimum,
        Ring::Unknown => AnnularRingStatus::Unknown,
    }
}

/// Classify retained drill fabrication policy exactly.
pub fn classify_via_drill_policy(
    via: &PcbViaStack,
    minimum_annular_ring: &Real,
    policy: PredicatePolicy,
) -> ViaDrillPolicyReport {
    let Some(drill_diameter) = via.drill_diameter() else {
        return ViaDrillPolicyReport {
            class: ViaDrillPolicyClass::MissingDrill,
            intent: via.drill_intent(),
            drill_diameter: None,
            annular_ring: None,
        };
    };
    match via.drill_intent() {
        ViaDrillIntent::Plated => ViaDrillPolicyReport {
            class: ViaDrillPolicyClass::PlatedCopperVia,
            intent: via.drill_intent(),
            drill_diameter: Some(drill_diameter.clone()),
            annular_ring: Some(certify_annular_ring(via, minimum_annular_ring, policy)),
        },
        ViaDrillIntent::NonPlated => ViaDrillPolicyReport {
            class: ViaDrillPolicyClass::NonPlatedMechanicalHole,
            intent: via.drill_intent(),
            drill_diameter: Some(drill_diameter.clone()),
            annular_ring: None,
        },
        ViaDrillIntent::Unspecified => ViaDrillPolicyReport {
            class: ViaDrillPolicyClass::UnspecifiedDrilledHole,
            intent: via.drill_intent(),
            drill_diameter: Some(drill_diameter.clone()),
            annular_ring: None,
        },
    }
}

#[cfg(test)]
/// Check the public DRC labels against geometric inequalities and an undecided minimum.
mod tests {
    use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
    use hyperreal::Real;
    use std::cmp::Ordering;

    /// The permitted approximate equality is insufficient evidence for a plated-via certificate.
    #[test]
    fn annular_ring_requires_certified_minimum_evidence() {
        // cos(pi/5) = (1 + sqrt 5)/4 is a trigonometric identity that no
        // structural rule proves: strict refinement cannot certify the zero,
        // while the approximate policy accepts it below 2^-512. (Cancelling
        // sums such as (pi + e) - (e + pi) are now proved zero structurally
        // and no longer exercise this guard.)
        let fifth_pi = (Real::pi() / Real::from(5_i32)).unwrap();
        let golden_quarter =
            ((Real::one() + Real::from(5_i32).sqrt().unwrap()) / Real::from(4_i32)).unwrap();
        let unresolved_zero = fifth_pi.cos() - golden_quarter;

        assert_eq!(
            compare_reals(&unresolved_zero, &Real::zero(), PredicatePolicy::STRICT).value(),
            None
        );
        assert!(matches!(
            compare_reals(
                &unresolved_zero,
                &Real::zero(),
                PredicatePolicy::APPROXIMATE_512
            ),
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                certainty: Certainty::Approximate,
                ..
            }
        ));
        let via = hyperpath::PcbViaStack::with_drill(
            hyperpath::NetId(1),
            hyperpath::TraceLayer(0),
            hyperpath::TraceLayer(1),
            hyperlimit::Point2::new(Real::zero(), Real::zero()),
            Real::from(3),
            Real::one(),
            PredicatePolicy::STRICT,
        )
        .unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                super::certify_annular_ring(&via, &unresolved_zero, policy),
                super::AnnularRingStatus::Unknown
            );
            assert_eq!(
                super::classify_via_drill_policy(&via, &unresolved_zero, policy).annular_ring,
                Some(super::AnnularRingStatus::Unknown)
            );
            for (minimum, expected) in [
                (-1, super::AnnularRingStatus::InvalidMinimum),
                (1, super::AnnularRingStatus::Certified),
                (2, super::AnnularRingStatus::Violation),
            ] {
                assert_eq!(
                    super::certify_annular_ring(&via, &Real::from(minimum), policy),
                    expected
                );
            }
        }
    }
}
