//! Exercise sketch proof reports on exact inputs below the terminal sign resolution.
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::Real;
use hypersolve::{
    SketchDegeneracyStatus, SketchEntityDomain, SketchEntityDomainStatus, SketchParameterDomain,
    SketchParameterDomainStatus, SketchRoundTripMetadata, SketchSolveProblem,
    SketchUnitToleranceStatus, SketchWorkplaneFrameStatus,
    audit_sketch_unit_tolerances_with_policy, lift_sketch_point2_to_workplane3_with_policy,
    preflight_sketch_degeneracies_with_policy, preflight_sketch_entity_domains_with_policy,
    preflight_sketch_parameter_domains_with_policy,
    project_sketch_point3_to_workplane2_with_policy, sketch_workplane_frame_with_policy,
};
use std::cmp::Ordering;

include!("support/hidden_positive.rs");

/// Confirm that the permissive scalar comparison really returns an approximate equality.
fn warm_terminal(value: &Real, reference: &Real) {
    assert!(matches!(
        compare_reals(value, reference, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: Certainty::Approximate,
            ..
        }
    ));
}

/// Exercise both proof policies and retry the permissive call after the strict call.
const POLICIES: [PredicatePolicy; 3] = [
    PredicatePolicy::APPROXIMATE_512,
    PredicatePolicy::STRICT,
    PredicatePolicy::APPROXIMATE_512,
];

/// A strictly positive value can neither be certified equal to zero nor certified nonpositive by terminal rounding.
#[test]
fn scalar_domain_rows_require_certified_comparisons() {
    let tiny = hidden_positive();
    warm_terminal(&tiny, &Real::zero());
    let mut sketch = SketchSolveProblem::new();
    let scalar = sketch.add_parameter("positive", tiny);
    for domain in [
        SketchParameterDomain::Locked {
            value: Real::zero(),
        },
        SketchParameterDomain::Positive,
        SketchParameterDomain::Bounded {
            lower: None,
            upper: Some(Real::zero()),
        },
    ] {
        assert!(sketch.add_parameter_domain(scalar, domain));
    }
    for policy in POLICIES {
        let report = preflight_sketch_parameter_domains_with_policy(&sketch, policy);
        assert_eq!(report.unknown_checks, 3, "{report:?}");
        assert!(
            report
                .checks
                .iter()
                .all(|row| row.status == SketchParameterDomainStatus::Unknown)
        );
        assert!(!report.all_certified_valid());
        assert!(!report.has_certified_invalid_domain());
    }
}

/// Retain the positive-radius obligation when only a terminal sign is available.
#[test]
fn radius_admission_preserves_uncertainty() {
    let mut sketch = SketchSolveProblem::new();
    let tiny = hidden_positive();
    warm_terminal(&tiny, &Real::zero());
    let radius = sketch.add_distance("radius", tiny);
    let center = sketch.add_point2d("center", Real::zero(), Real::zero());
    let circle = sketch.add_circle2("circle", center, radius);
    assert!(sketch.add_entity_domain(circle, SketchEntityDomain::PositiveRadius));
    for policy in POLICIES {
        let domain = preflight_sketch_entity_domains_with_policy(&sketch, policy);
        assert_eq!(domain.checks[0].status, SketchEntityDomainStatus::Unknown);
        assert_eq!(domain.unknown_checks, 1);
        assert!(!domain.all_certified_valid());
    }
}

/// A tiny circle with a nonzero squared radius must not receive a degeneracy proof.
#[test]
fn degeneracy_requires_a_certified_zero_radius() {
    let mut sketch = SketchSolveProblem::new();
    let tiny = hidden_positive();
    warm_terminal(&(&tiny * &tiny), &Real::zero());
    let radius = sketch.add_distance("radius", tiny);
    let center = sketch.add_point2d("center", Real::zero(), Real::zero());
    sketch.add_circle2("circle", center, radius);
    for policy in POLICIES {
        let degeneracy = preflight_sketch_degeneracies_with_policy(&sketch, policy);
        assert_eq!(degeneracy.checks[0].status, SketchDegeneracyStatus::Unknown);
        assert_eq!(degeneracy.unknown_checks, 1);
        assert!(!degeneracy.has_certified_degeneracy());
    }
}

/// A slightly negative tolerance with a unit must never enter the certified declaration count.
#[test]
fn negative_tolerance_cannot_be_certified_by_a_terminal_zero() {
    let mut sketch = SketchSolveProblem::new();
    let tolerance = -hidden_positive();
    warm_terminal(&tolerance, &Real::zero());
    let parameter = sketch.add_parameter("parameter", Real::one());
    assert!(sketch.set_parameter_metadata(
        parameter,
        SketchRoundTripMetadata {
            source_unit: Some("mm".into()),
            declared_tolerance: Some(tolerance),
            ..Default::default()
        }
    ));
    for policy in POLICIES {
        let report = audit_sketch_unit_tolerances_with_policy(&sketch, policy);
        assert_eq!(
            report.rows[0].status,
            SketchUnitToleranceStatus::UnknownToleranceSign {
                missing_unit: false
            }
        );
        assert_eq!(report.unknown_declarations, 1);
        assert_eq!(report.certified_declared_tolerances, 0);
    }
}

/// A quaternion of norm slightly above one cannot certify an orthonormal frame, a lift or a projection.
#[test]
fn uncertain_unit_quaternion_withholds_frame_dependent_coordinates() {
    let mut sketch = SketchSolveProblem::new();
    let w = Real::one() + hidden_positive();
    warm_terminal(&(&w * &w), &Real::one());
    let normal = sketch.add_normal3d("quaternion", w, Real::zero(), Real::zero(), Real::zero());
    let origin = sketch.add_point3d("origin", Real::zero(), Real::zero(), Real::zero());
    let plane = sketch.add_workplane("workplane", origin, normal);
    let point = sketch.add_point2d("point", Real::one(), Real::one());
    for policy in POLICIES {
        let frame = sketch_workplane_frame_with_policy(&sketch, plane, policy);
        assert!(matches!(
            frame.status,
            SketchWorkplaneFrameStatus::UnknownNormalUnit { .. }
        ));
        let lift = lift_sketch_point2_to_workplane3_with_policy(&sketch, plane, point, policy);
        assert!(matches!(
            lift.status,
            SketchWorkplaneFrameStatus::UnknownNormalUnit { .. }
        ));
        assert!(lift.lifted_coordinates.is_none());
        let projection =
            project_sketch_point3_to_workplane2_with_policy(&sketch, plane, origin, policy);
        assert!(matches!(
            projection.status,
            SketchWorkplaneFrameStatus::UnknownNormalUnit { .. }
        ));
        assert!(projection.projected_coordinates.is_none());
    }
}

/// A satisfied residual cannot settle an undecided precondition. A proved violation takes precedence.
#[test]
fn construction_reports_unresolved_and_invalid_preflight_separately() {
    use hypersolve::{SketchConstructionCertificateStatus as Status, certify_sketch_construction};
    let mut sketch = SketchSolveProblem::new();
    let scalar = sketch.add_parameter("tiny", hidden_positive());
    assert!(sketch.add_parameter_domain(scalar, SketchParameterDomain::Positive));
    let p = sketch.add_point2d("point", Real::zero(), Real::one());
    sketch.add_points_coincident("identity", p, p);
    let unresolved = certify_sketch_construction(&sketch);
    assert!(unresolved.residual_replay().all_satisfied());
    assert_eq!(unresolved.parameter_domains().unknown_checks, 1);
    assert_eq!(unresolved.status(), Status::UnresolvedPreflight);
    let zero = sketch.add_parameter("zero", Real::zero());
    assert!(sketch.add_parameter_domain(zero, SketchParameterDomain::Positive));
    let invalid = certify_sketch_construction(&sketch);
    assert_eq!(invalid.parameter_domains().unknown_checks, 1);
    assert_eq!(invalid.parameter_domains().certified_invalid_checks, 1);
    assert_eq!(invalid.status(), Status::InvalidPreflight);
}

/// An editor reference carries provenance alongside a satisfied active row. It supplies no residual proof itself.
#[test]
fn reference_dimension_preserves_active_construction_certification() {
    use hypersolve::{
        SketchConstructionCertificateStatus as Status, SketchGeneratedRowStatus,
        SketchRoundTripRole, certify_sketch_construction,
    };
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("first", Real::zero(), Real::zero());
    let q = sketch.add_point2d("second", Real::one(), Real::zero());
    let reference = sketch.add_points_coincident("display only", p, q);
    assert!(sketch.set_constraint_metadata(
        reference,
        SketchRoundTripMetadata {
            role: SketchRoundTripRole::ReferenceDimension,
            ..Default::default()
        }
    ));
    let alone = certify_sketch_construction(&sketch);
    assert!(alone.residual_replay().rows.is_empty());
    assert!(!alone.is_certified());
    sketch.add_points_coincident("active", p, p);
    let certificate = certify_sketch_construction(&sketch);
    assert_eq!(certificate.status(), Status::Certified);
    assert!(
        certificate
            .lowering()
            .rows
            .iter()
            .any(|row| row.constraint == reference
                && row.status == SketchGeneratedRowStatus::ReferenceOnly
                && row.residual_index.is_none())
    );
    assert_eq!(certificate.residual_replay().certified_satisfied_rows, 2);
}

/// Membership fails when the value exceeds the upper endpoint even if the relative
/// order of the two endpoints cannot be certified at the available precision.
#[test]
fn a_proved_bound_violation_survives_unresolved_endpoint_order() {
    let mut sketch = SketchSolveProblem::new();
    let scalar = sketch.add_parameter("outside", Real::one());
    let lower = hidden_positive();
    warm_terminal(&lower, &Real::zero());
    for domain in [
        SketchParameterDomain::Bounded {
            lower: Some(lower.clone()),
            upper: Some(Real::zero()),
        },
        SketchParameterDomain::AngularRange {
            lower,
            upper: Real::zero(),
        },
    ] {
        assert!(sketch.add_parameter_domain(scalar, domain));
    }
    for policy in POLICIES {
        let report = preflight_sketch_parameter_domains_with_policy(&sketch, policy);
        assert_eq!(report.certified_invalid_checks, 2);
        assert_eq!(report.unknown_checks, 0);
    }
}

/// Empty preflight passes. A retained unknown, violation or missing
/// reference cannot inherit a previous row's validity through the counts.
#[test]
fn sketch_domain_summaries_require_current_proof_rows() {
    for policy in POLICIES {
        let mut sketch = SketchSolveProblem::new();
        assert!(
            preflight_sketch_parameter_domains_with_policy(&sketch, policy).all_certified_valid()
        );
        assert!(preflight_sketch_entity_domains_with_policy(&sketch, policy).all_certified_valid());
        let scalar = sketch.add_parameter("scale", Real::one());
        assert!(sketch.add_parameter_domain(scalar, SketchParameterDomain::Positive));
        let mut parameters = preflight_sketch_parameter_domains_with_policy(&sketch, policy);
        assert!(parameters.all_certified_valid());
        parameters.checks[0].status = SketchParameterDomainStatus::Unknown;
        assert!(!parameters.all_certified_valid());
        assert!(!parameters.has_certified_invalid_domain());
        parameters.checks[0].status = SketchParameterDomainStatus::CertifiedInvalid;
        assert!(parameters.has_certified_invalid_domain());
        assert!(!parameters.all_certified_valid());
        parameters.checks.clear();
        assert!(!parameters.all_certified_valid());
        assert!(!parameters.has_certified_invalid_domain());

        let radius = sketch.add_distance("radius", Real::one());
        let center = sketch.add_point2d("center", Real::zero(), Real::zero());
        let circle = sketch.add_circle2("circle", center, radius);
        assert!(sketch.add_entity_domain(circle, SketchEntityDomain::PositiveRadius));
        let mut entities = preflight_sketch_entity_domains_with_policy(&sketch, policy);
        assert!(entities.all_certified_valid());
        entities.checks[0].status = SketchEntityDomainStatus::MissingEntity { handle: circle };
        assert!(!entities.all_certified_valid());
        assert!(!entities.has_certified_invalid_domain());
        entities.checks[0].status = SketchEntityDomainStatus::CertifiedInvalid;
        assert!(entities.has_certified_invalid_domain());
        assert!(!entities.all_certified_valid());
        entities.checks.clear();
        assert!(!entities.all_certified_valid());
        assert!(!entities.has_certified_invalid_domain());
    }
}

/// A missing unit refutes the declaration independently of the tolerance
/// sign. Keep both facts after warming a terminal equality in either direction.
#[test]
fn missing_unit_survives_an_unresolved_tolerance_sign() {
    for tolerance in [hidden_positive(), -hidden_positive()] {
        warm_terminal(&tolerance, &Real::zero());
        let mut sketch = SketchSolveProblem::new();
        let parameter = sketch.add_parameter("length", Real::one());
        assert!(sketch.set_parameter_metadata(
            parameter,
            SketchRoundTripMetadata {
                declared_tolerance: Some(tolerance),
                ..Default::default()
            }
        ));
        for policy in POLICIES {
            let report = audit_sketch_unit_tolerances_with_policy(&sketch, policy);
            assert_eq!(report.invalid_declarations, 1);
            assert_eq!(report.unknown_declarations, 1);
            assert_eq!(report.certified_declared_tolerances, 0);
            assert_eq!(
                report.rows[0].status,
                SketchUnitToleranceStatus::UnknownToleranceSign { missing_unit: true }
            );
            assert!(report.rows[0].status.is_invalid());
            assert!(report.has_invalid_declaration());
        }
    }
}

/// Summary queries should only report a violation backed by a current row.
/// Changing a status cannot revalidate the underlying geometry or metadata.
#[test]
fn tolerance_summary_requires_current_rows() {
    let mut sketch = SketchSolveProblem::new();
    let parameter = sketch.add_parameter("length", Real::one());
    assert!(sketch.set_parameter_metadata(
        parameter,
        SketchRoundTripMetadata {
            declared_tolerance: Some(Real::one()),
            ..Default::default()
        }
    ));
    let mut report = hypersolve::audit_sketch_unit_tolerances(&sketch);
    assert!(report.has_invalid_declaration());
    let row = report.rows.pop().unwrap();
    assert!(!report.has_invalid_declaration());
    report.invalid_declarations = 0;
    report.rows.push(row);
    assert!(report.has_invalid_declaration());
}

/// Keep a scalar witness distinct from the current verdict on that witness.
#[test]
fn degeneracy_summary_requires_current_rows() {
    let mut sketch = SketchSolveProblem::new();
    let radius = sketch.add_distance("radius", Real::zero());
    let center = sketch.add_point2d("center", Real::zero(), Real::zero());
    sketch.add_circle2("circle", center, radius);
    let mut report = hypersolve::preflight_sketch_degeneracies(&sketch);
    assert!(report.has_certified_degeneracy());
    report.checks[0].status = SketchDegeneracyStatus::Unknown;
    assert!(!report.has_certified_degeneracy());
    report.certified_degenerate_checks = 0;
    report.checks[0].status = SketchDegeneracyStatus::CertifiedDegenerate;
    assert!(report.has_certified_degeneracy());
}

/// Only the detached copy can lose a replay row. Changing the source
/// requires fresh certification and leaves the first snapshot intact.
#[test]
fn construction_requires_complete_active_replay() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", Real::zero(), Real::zero());
    sketch.add_points_coincident("same", p, p);
    let certificate = hypersolve::certify_sketch_construction(&sketch);
    assert!(certificate.is_certified());
    assert_eq!(certificate.residual_replay().rows.len(), 2);
    let mut replay = certificate.residual_replay().clone();
    replay.rows.pop();
    assert!(!replay.all_satisfied());
    let other = sketch.add_point2d("q", Real::one(), Real::zero());
    sketch.add_points_coincident("different", p, other);
    let rejected = hypersolve::certify_sketch_construction(&sketch);
    assert!(!rejected.is_certified());
    assert!(rejected.residual_replay().has_certified_violation());
    assert_eq!(certificate.residual_replay().rows.len(), 2);
    assert!(certificate.residual_replay().all_satisfied());
    assert!(certificate.is_certified());
}
