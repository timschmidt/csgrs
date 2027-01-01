//! Single-point circle contacts must remain regular at the evaluated candidate.

use hypersolve::{
    CertifiedCandidateStatus, ConstraintKind, SketchCircleTangencyBranch, SketchConstraintHandle,
    SketchResidualFormKind, SketchResidualFormRole, SketchSolveProblem, certify_candidate,
    context_from_problem,
};

/// Reuse one lowering for both the valid initial contact and a candidate whose
/// tangency equation still vanishes. Check the exact row that rules out contact.
fn check_rebinding(
    sketch: &SketchSolveProblem,
    handle: SketchConstraintHandle,
    changes: &[(&str, i32)],
    failed_guard: usize,
    expected_kind: SketchResidualFormKind,
) {
    let lowered = sketch.lower_to_problem();
    let analysis = lowered.problem.analyze();
    let initial = context_from_problem(&lowered.problem);
    let mut candidate = initial.clone();
    for &(name, value) in changes {
        let variable = lowered
            .problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap();
        candidate.bind(variable.symbol, value.into());
    }
    let result = certify_candidate(&analysis, &candidate);
    assert!(!result.all_satisfied(), "{changes:?}");
    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.forms.len(), lowered.rows.len());
    for (index, (form, source)) in forms.forms.iter().zip(&lowered.rows).enumerate() {
        let row = &lowered.problem.constraints[source.residual_index.unwrap()];
        assert_eq!(source.constraint, handle);
        assert_eq!(form.role, SketchResidualFormRole::ExactProof);
        assert_eq!(form.strategy, source.strategy);
        assert_eq!(form.residual, row.residual);
        assert_eq!(
            matches!(
                result.rows[index].status,
                CertifiedCandidateStatus::CertifiedViolation { .. }
            ),
            index == failed_guard
        );
        assert_eq!(
            result.rows[index].status.is_certified_satisfied(),
            index != failed_guard
        );
        if index == failed_guard {
            assert_eq!(form.kind, expected_kind);
            assert_eq!(row.kind, ConstraintKind::GreaterThan);
        }
    }
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
}

/// A spatial line can have distinct endpoints and a zero projected direction.
/// Squaring the radius also admits a spurious negative value on the tangent line.
#[test]
fn projected_contact_requires_a_line_and_a_positive_radius() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let normal = sketch.add_normal3d("frame", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = sketch.add_workplane("XY", origin, normal);
    let a = sketch.add_point3d("a", 0.into(), 1.into(), 0.into());
    let b = sketch.add_point3d("b", 2.into(), 1.into(), 7.into());
    let line = sketch.add_line_segment3("line", a, b);
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let radius = sketch.add_distance("r", 1.into());
    let circle = sketch.add_circle2("circle", center, radius);
    let handle = sketch.add_projected_line_circle_tangent3("tangent", plane, line, circle);
    check_rebinding(
        &sketch,
        handle,
        &[("b.x", 0)],
        2,
        SketchResidualFormKind::PositiveDenominatorLengthSquared,
    );
    check_rebinding(
        &sketch,
        handle,
        &[("r.value", -1)],
        3,
        SketchResidualFormKind::PositiveCircleRadius,
    );
    check_rebinding(
        &sketch,
        handle,
        &[("r.value", 0), ("center.y", 1)],
        3,
        SketchResidualFormKind::PositiveCircleRadius,
    );
}

/// In a translated YZ plane the foot of the perpendicular lies outside the
/// segment. Check the four proof expressions and replay after moving the center
/// toward or away from the supporting line without rebuilding the sketch.
#[test]
fn rotated_workplane_contact_can_lie_beyond_the_projected_segment() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 10.into(), 20.into(), 30.into());
    // This unit quaternion cycles the coordinate axes: U = +Y, V = +Z, N = +X.
    let half = hyperreal::Real::from(hyperreal::Rational::fraction(1, 2).unwrap());
    let normal = sketch.add_normal3d("frame", half.clone(), half.clone(), half.clone(), half);
    let frame = sketch.add_workplane("YZ", origin, normal);
    let a = sketch.add_point3d("a", 14.into(), 27.into(), 32.into());
    let b = sketch.add_point3d("b", 6.into(), 29.into(), 32.into());
    let line = sketch.add_line_segment3("line", a, b);
    // The projected segment runs from (7,2) to (9,2). Its support touches at (2,2).
    let center = sketch.add_point2d("center", 2.into(), (-1).into());
    let radius = sketch.add_distance("radius", 3.into());
    let circle = sketch.add_circle2("circle", center, radius);
    let handle = sketch.add_projected_line_circle_tangent3("contact", frame, line, circle);
    let lowered = sketch.lower_to_problem();
    let analysis = lowered.problem.analyze();
    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(
        forms.status,
        hypersolve::SketchResidualFormsStatus::Generated
    );
    let mut candidate = context_from_problem(&lowered.problem);
    let center_v = lowered
        .problem
        .variables
        .iter()
        .find(|v| v.name == "center.y")
        .unwrap()
        .symbol;
    for (v, expected) in [(-1, 0), (0, -20), (-2, 28), (-1, 0)] {
        candidate.bind(center_v, v.into());
        let values = forms
            .forms
            .iter()
            .map(|form| form.residual.eval_real(candidate.bindings()).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(values, [0, expected, 4, 3].map(hyperreal::Real::from));
        let replay = certify_candidate(&analysis, &candidate);
        assert_eq!(replay.rows.len(), 4);
        assert_eq!(
            replay.certified_satisfied_rows,
            if expected == 0 { 4 } else { 3 }
        );
        assert_eq!(replay.rows[1].signed_residual, Some(expected.into()));
        assert_eq!(replay.certified_violation_rows, usize::from(expected != 0));
    }
}

/// Coincident circles satisfy the internal distance equation. Zero and negative
/// radii can satisfy either branch equation with suitably chosen centers.
#[test]
fn ordinary_circle_tangency_requires_two_regular_circles_and_isolated_contact() {
    for branch in [
        SketchCircleTangencyBranch::External,
        SketchCircleTangencyBranch::Internal,
    ] {
        let mut sketch = SketchSolveProblem::new();
        let a = sketch.add_point2d("a", 0.into(), 0.into());
        let external = branch == SketchCircleTangencyBranch::External;
        let b = sketch.add_point2d("b", if external { 4 } else { 2 }.into(), 0.into());
        let r = sketch.add_distance("r", 3.into());
        let s = sketch.add_distance("s", 1.into());
        let first = sketch.add_circle2("first", a, r);
        let second = sketch.add_circle2("second", b, s);
        let handle = sketch.add_circle_circle_tangent2("contact", first, second, branch);
        check_rebinding(
            &sketch,
            handle,
            &[("r.value", 0), ("b.x", 1)],
            1,
            SketchResidualFormKind::PositiveCircleRadius,
        );
        check_rebinding(
            &sketch,
            handle,
            &[("s.value", -1), ("b.x", if external { 2 } else { 4 })],
            2,
            SketchResidualFormKind::PositiveCircleRadius,
        );
        if !external {
            check_rebinding(
                &sketch,
                handle,
                &[("r.value", 1), ("b.x", 0)],
                3,
                SketchResidualFormKind::PositiveCenterSeparationSquared,
            );
        }
    }
}

/// Reusing one circle handle on the internal branch cannot certify one isolated
/// contact, even with a valid positive radius and no optional preflight checks.
#[test]
fn construction_rejects_internal_tangency_of_a_circle_with_itself() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let radius = sketch.add_distance("radius", 2.into());
    let circle = sketch.add_circle2("circle", center, radius);
    sketch.add_circle_circle_tangent2(
        "self contact",
        circle,
        circle,
        SketchCircleTangencyBranch::Internal,
    );
    let certificate = hypersolve::certify_sketch_construction(&sketch);
    assert_eq!(
        certificate.status(),
        hypersolve::SketchConstructionCertificateStatus::ReplayRejected
    );
    assert!(matches!(
        certificate.residual_replay().rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certificate.residual_replay().rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}
