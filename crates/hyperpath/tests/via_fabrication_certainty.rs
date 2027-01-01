//! Certifying a plated via requires proved dimensions, fabrication inputs and rule comparisons.

use hyperlimit::{Certainty, Point2, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign};
use hyperpath::{
    NetId, PcbViaStack, TraceLayer, ViaAnnularRingReport, ViaFabricationAcceptance,
    ViaFabricationPolicy, certify_via_fabrication_policy,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Use a plated through via with a unit drill on a two-layer board.
fn via(land: Real) -> PcbViaStack {
    PcbViaStack::with_drill(
        NetId(1),
        TraceLayer(0),
        TraceLayer(1),
        Point2::new(Real::zero(), Real::zero()),
        land,
        Real::one(),
        PredicatePolicy::STRICT,
    )
    .unwrap()
}

/// A loose geometric margin cannot compensate for an unproved minimum sign.
#[test]
fn annular_ring_requires_a_nonnegative_minimum() {
    let negative = -hidden_positive();
    assert!(matches!(
        classify_real_sign(&negative, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    let via = via(Real::from(3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            via.certify_annular_ring(&negative, policy),
            ViaAnnularRingReport::Unknown
        );
        assert_eq!(
            via.classify_drill_policy(&negative, policy).annular_ring,
            Some(ViaAnnularRingReport::Unknown)
        );
        assert_eq!(
            via.certify_annular_ring(&Real::from(-1), policy),
            ViaAnnularRingReport::InvalidMinimum
        );
    }
}

/// A land smaller than the threshold by 2⁻²⁰⁴⁸ must not pass as equal at the approximate terminal.
#[test]
fn annular_ring_requires_a_certified_land_margin() {
    let small = via(Real::from(3) - hidden_positive());
    let equal = via(Real::from(3));
    let rule = ViaFabricationPolicy::through_only(2, Real::one(), Real::one(), Real::one());
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            small.certify_annular_ring(&Real::one(), policy),
            ViaAnnularRingReport::Unknown
        );
        assert_eq!(
            certify_via_fabrication_policy(&small, &rule, policy)
                .unwrap()
                .acceptance,
            ViaFabricationAcceptance::Unknown
        );
        assert_eq!(
            certify_via_fabrication_policy(&equal, &rule, policy)
                .unwrap()
                .acceptance,
            ViaFabricationAcceptance::Accepted
        );
    }
}

/// A warm approximate zero cannot admit a negative land or drill diameter.
#[test]
fn via_diameters_require_certified_nonnegative_values() {
    let negative = -hidden_positive();
    assert!(matches!(
        classify_real_sign(&negative, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Sign::Zero,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let drilled = |land, drill| {
            PcbViaStack::with_drill(
                NetId(1),
                TraceLayer(0),
                TraceLayer(1),
                Point2::new(Real::zero(), Real::zero()),
                land,
                drill,
                policy,
            )
        };
        let error = hyperpath::DimensionError::Unresolved {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        };
        assert_eq!(
            drilled(negative.clone(), Real::one()).unwrap_err(),
            hyperpath::ViaError::Land(error)
        );
        assert_eq!(
            drilled(Real::one(), negative.clone()).unwrap_err(),
            hyperpath::ViaError::Drill(error)
        );
        assert!(drilled(Real::zero(), Real::zero()).is_ok());
    }
}

/// A proved positive thickness still needs a certified comparison against the allowed aspect ratio.
#[test]
fn fabrication_requires_a_certified_aspect_margin() {
    use hyperpath::ViaAspectRatioReport;
    let plated = via(Real::from(3));
    let rule = ViaFabricationPolicy::through_only(
        2,
        Real::one() + hidden_positive(),
        Real::one(),
        Real::one(),
    );
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let report = certify_via_fabrication_policy(&plated, &rule, policy).unwrap();
        assert_eq!(
            report.drill_policy.annular_ring,
            Some(ViaAnnularRingReport::Certified)
        );
        assert_eq!(report.aspect_ratio, ViaAspectRatioReport::Unknown);
        assert_eq!(report.acceptance, ViaFabricationAcceptance::Unknown);
    }
}

/// Unproved process inputs require their own outcome even when the actual via has ample copper.
#[test]
fn fabrication_separates_unresolved_policy_signs_from_invalid_limits() {
    use hyperpath::{ViaFabricationError, ViaFabricationField};
    let plated = via(Real::from(3));
    let tiny = hidden_positive();
    let one = Real::one();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (thickness, ring, ratio, field) in [
            (
                tiny.clone(),
                one.clone(),
                one.clone(),
                ViaFabricationField::BoardThickness,
            ),
            (
                one.clone(),
                -tiny.clone(),
                one.clone(),
                ViaFabricationField::MinimumAnnularRing,
            ),
            (
                one.clone(),
                one.clone(),
                tiny.clone(),
                ViaFabricationField::MaximumAspectRatio,
            ),
        ] {
            let rule = ViaFabricationPolicy::through_only(2, thickness, ring, ratio);
            assert_eq!(
                certify_via_fabrication_policy(&plated, &rule, policy).unwrap_err(),
                ViaFabricationError::PolicySignUnresolved {
                    field,
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }
            );
        }
    }
}
