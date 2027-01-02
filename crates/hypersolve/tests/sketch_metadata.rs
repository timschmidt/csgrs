//! Exercise retained annotations across extraction, diagnostics and exact construction replay.

use hyperreal::Real;
use hypersolve::{
    SketchConstructionCertificateStatus as Status, SketchGeneratedRowStatus, SketchParameterHandle,
    SketchResidualFormsStatus, SketchRoundTripMetadata, SketchRoundTripRole as Role,
    SketchSolveProblem, audit_sketch_unit_tolerances, certify_sketch_construction,
    diagnose_sketch_failed_constraints,
};

/// A comment and a declared tolerance accompany the role, so changing only
/// the role must explain any difference in the equations.
fn annotation(role: Role) -> SketchRoundTripMetadata {
    SketchRoundTripMetadata {
        role,
        comment: Some("review the alignment".into()),
        source_unit: Some("mm".into()),
        declared_tolerance: Some(Real::from(5)),
        lossy_adapter_label: Some("preview".into()),
        ..Default::default()
    }
}

/// A diagnostic must never certify a sketch by itself, even if its equation
/// would be satisfied. A reference stays a reference across metadata edits.
#[test]
fn annotations_cannot_supply_an_active_proof() {
    for role in [Role::DiagnosticOnly, Role::ReferenceDimension] {
        let mut sketch = SketchSolveProblem::new();
        let x = sketch.add_parameter("x", Real::one());
        let handle = sketch.add_parameter_ordering("note", x, x);
        assert!(sketch.set_constraint_metadata(handle, annotation(role)));
        let snapshot = certify_sketch_construction(&sketch);
        assert_eq!(snapshot.status(), Status::ReplayRejected);
        assert!(snapshot.residual_replay().rows.is_empty());
        assert_eq!(
            snapshot.provenance().last().unwrap().metadata,
            annotation(role)
        );
        assert_eq!(snapshot.traces().lossy_adapter_metadata_rows, 1);
        assert_eq!(
            audit_sketch_unit_tolerances(&sketch).certified_declared_tolerances,
            1
        );

        assert!(sketch.set_constraint_metadata(handle, Default::default()));
        assert!(sketch.constraints()[0].reference);
        assert!(sketch.lower_to_problem().problem.constraints.is_empty());
        assert_eq!(snapshot.provenance().last().unwrap().metadata.role, role);
    }
}

/// Skip even malformed operands before looking up their handles. Keep the
/// source row so subsequent equations still have their own indices.
#[test]
fn diagnostic_skips_stale_operands_before_form_extraction() {
    let mut sketch = SketchSolveProblem::new();
    let x = sketch.add_parameter("x", Real::one());
    let note = sketch.add_parameter_ordering("obsolete", SketchParameterHandle(9), x);
    assert!(sketch.set_constraint_metadata(note, annotation(Role::DiagnosticOnly)));
    let live = sketch.add_parameter_range("live", x, Some(Real::zero()), None);
    let report = sketch.residual_forms_for_constraint(note);
    assert_eq!(report.status, SketchResidualFormsStatus::ReferenceOnly);
    assert!(report.forms.is_empty() && report.diagnostics.is_empty());

    let snapshot = certify_sketch_construction(&sketch);
    assert_eq!(snapshot.status(), Status::Certified);
    let rows = &snapshot.lowering().rows;
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].constraint, note);
    assert_eq!(rows[0].name, "obsolete");
    assert_eq!(rows[0].status, SketchGeneratedRowStatus::ReferenceOnly);
    assert_eq!(rows[0].residual_index, None);
    assert_eq!(rows[1].constraint, live);
    assert_eq!(rows[1].residual_index, Some(0));
    assert!(!diagnose_sketch_failed_constraints(&sketch).has_blocking_rows());
}

/// Neither object annotations nor construction labels switch off a driving
/// constraint. Its exact violation persists despite a large declared tolerance.
/// Changing the constraint itself to a diagnostic removes both coordinate rows.
#[test]
fn only_the_constraint_role_can_suppress_the_conflict() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", 0.into(), 0.into());
    let b = sketch.add_point2d("b", 1.into(), 0.into());
    let note = sketch.add_points_coincident("conflict", a, b);
    let x = sketch.parameters()[0].handle;
    sketch.add_parameter_range("keep", x, None, Some(Real::zero()));
    assert!(sketch.set_entity_metadata(a, annotation(Role::DiagnosticOnly)));
    assert!(sketch.set_parameter_metadata(x, annotation(Role::ReferenceDimension)));
    for role in [Role::Normal, Role::Construction] {
        assert!(sketch.set_constraint_metadata(note, annotation(role)));
        let snapshot = certify_sketch_construction(&sketch);
        assert_eq!(snapshot.status(), Status::ReplayRejected);
        assert!(snapshot.residual_replay().has_certified_violation());
        assert_eq!(snapshot.lowering().problem.constraints.len(), 3);
        assert!(diagnose_sketch_failed_constraints(&sketch).has_blocking_rows());
    }
    assert!(sketch.set_constraint_metadata(note, annotation(Role::DiagnosticOnly)));
    let snapshot = certify_sketch_construction(&sketch);
    assert_eq!(snapshot.status(), Status::Certified);
    assert_eq!(snapshot.residual_replay().certified_satisfied_rows, 1);
    assert_eq!(snapshot.lowering().problem.constraints.len(), 1);
    assert!(!diagnose_sketch_failed_constraints(&sketch).has_blocking_rows());
}

/// A lock domain checks the retained value. Only locking the parameter
/// sets the solver flag. Group labels and annotations do not filter either check.
#[test]
fn parameter_annotations_preserve_preflight_and_fixed_flags() {
    use hyperlimit::PredicatePolicy;
    use hypersolve::{
        SketchGroupHandle, SketchParameterDomain, preflight_sketch_parameter_domains_with_policy,
    };
    let mut sketch = SketchSolveProblem::new();
    let x = sketch.add_parameter_in_group("x", 3.into(), Some(SketchGroupHandle(7)));
    let y = sketch.add_parameter("y", 5.into());
    assert!(sketch.add_parameter_domain(x, SketchParameterDomain::Locked { value: 4.into() }));
    assert!(sketch.lock_parameter(y));
    assert!(sketch.set_parameter_metadata(x, annotation(Role::DiagnosticOnly)));
    assert!(sketch.set_parameter_metadata(y, annotation(Role::ReferenceDimension)));
    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.variables.len(), 2);
    assert!(!lowered.problem.variables[0].fixed);
    assert!(lowered.problem.variables[1].fixed);
    assert!(lowered.problem.constraints.is_empty());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report = preflight_sketch_parameter_domains_with_policy(&sketch, policy);
        assert_eq!(report.certified_invalid_checks, 1);
        assert_eq!(report.certified_valid_checks, 1);
        assert_eq!(report.unknown_checks, 0);
    }
    assert_eq!(
        certify_sketch_construction(&sketch).status(),
        Status::InvalidPreflight
    );
}

/// Neither path may evaluate the otherwise invalid margin of an annotation.
#[cfg(feature = "dispatch-trace")]
#[test]
fn annotation_skips_structural_bound_checks() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for role in [Role::DiagnosticOnly, Role::ReferenceDimension] {
        let mut sketch = SketchSolveProblem::new();
        let x = sketch.add_parameter("x", 0.into());
        let note = sketch.add_parameter_margin("ignored", x, x, (-1).into());
        assert!(sketch.set_constraint_metadata(note, annotation(role)));
        reset();
        with_recording(|| {
            assert_eq!(
                sketch.residual_forms_for_constraint(note).status,
                SketchResidualFormsStatus::ReferenceOnly
            );
        });
        assert_eq!(take_trace().correlation_summary().dispatch_events, 0);
        reset();
        with_recording(|| {
            assert_eq!(
                sketch.lower_to_problem().rows[0].status,
                SketchGeneratedRowStatus::ReferenceOnly
            );
        });
        // The sole variable receives its default unit scale.
        let trace = take_trace();
        assert_eq!(trace.correlation_summary().dispatch_events, 1);
        assert_eq!(trace.path_count("real", "constructor", "one"), 1);
    }
}
