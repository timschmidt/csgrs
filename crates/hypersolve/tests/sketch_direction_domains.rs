//! Domain and orientation of line pairs under exact candidate replay.

use hypersolve::{
    CertifiedCandidateStatus, SketchConstraintHandle, SketchSolveProblem, certify_candidate,
    certify_sketch_construction, context_from_problem,
};

/// Rebind one endpoint coordinate and compare every violated row's source, then retry
/// the original candidate against the same analysis.
fn check_candidate(
    sketch: &SketchSolveProblem,
    coordinate: &str,
    value: i32,
    violations: &[SketchConstraintHandle],
) {
    let lowered = sketch.lower_to_problem();
    let initial = context_from_problem(&lowered.problem);
    let analysis = lowered.problem.analyze();
    let mut candidate = initial.clone();
    let var = lowered
        .problem
        .variables
        .iter()
        .find(|v| v.name == coordinate)
        .unwrap();
    candidate.bind(var.symbol, value.into());
    let replay = certify_candidate(&analysis, &candidate);
    let failed: Vec<_> = lowered
        .rows
        .iter()
        .filter_map(|row| {
            let index = row.residual_index.unwrap();
            matches!(
                replay.rows[index].status,
                CertifiedCandidateStatus::CertifiedViolation { .. }
            )
            .then_some(row.constraint)
        })
        .collect();
    assert_eq!(failed, violations, "{coordinate} = {value}");
    assert_eq!(replay.all_satisfied(), violations.is_empty());
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
}

/// Direction reversal preserves parallelism and perpendicularity. Collapsing either
/// operand invalidates each direction relation that uses it.
#[test]
fn planar_replay_requires_two_directions() {
    let mut sketch = SketchSolveProblem::new();
    let o = sketch.add_point2d("o", 0.into(), 0.into());
    let a = sketch.add_point2d("a", 1.into(), 0.into());
    let b = sketch.add_point2d("b", 2.into(), 0.into());
    let c = sketch.add_point2d("c", 0.into(), 3.into());
    let a = sketch.add_line_segment2("first", o, a);
    let b = sketch.add_line_segment2("second", o, b);
    let c = sketch.add_line_segment2("third", o, c);
    let p = sketch.add_parallel_lines2("parallel", a, b);
    let q = sketch.add_perpendicular_lines2("perpendicular", a, c);
    let s = sketch.add_same_direction_lines2("same", a, b);
    let t = sketch.add_tangent_same_direction_lines2("tangent", a, b);
    check_candidate(&sketch, "a.x", 0, &[p, q, s, t]);
    check_candidate(&sketch, "b.x", 0, &[p, s, t]);
    check_candidate(&sketch, "c.y", 0, &[q]);
    check_candidate(&sketch, "a.x", -1, &[s, t]);
    check_candidate(&sketch, "c.y", -1, &[]);
}

/// Distinct endpoint heights keep the spatial lines regular even when a projection vanishes.
#[test]
fn projected_replay_requires_two_directions_in_the_workplane() {
    for x in [0, 1] {
        let mut sketch = SketchSolveProblem::new();
        let o = sketch.add_point3d("o", 0.into(), 0.into(), 0.into());
        let a = sketch.add_point3d("a", x.into(), 0.into(), 4.into());
        let b = sketch.add_point3d("b", 2.into(), 0.into(), 5.into());
        let c = sketch.add_point3d("c", 0.into(), 3.into(), 6.into());
        let normal = sketch.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = sketch.add_workplane("XY", o, normal);
        let a = sketch.add_line_segment3("first", o, a);
        let b = sketch.add_line_segment3("second", o, b);
        let c = sketch.add_line_segment3("third", o, c);
        let p = sketch.add_projected_parallel_lines3("parallel", plane, a, b);
        let q = sketch.add_projected_perpendicular_lines3("perpendicular", plane, a, c);
        let s = sketch.add_projected_same_direction_lines3("same", plane, a, b);
        let certificate = certify_sketch_construction(&sketch);
        assert_eq!(certificate.is_certified(), x != 0);
        for handle in [p, q, s] {
            let forms = sketch.residual_forms_for_constraint(handle).forms;
            let rows: Vec<_> = certificate
                .lowering()
                .rows
                .iter()
                .filter(|r| r.constraint == handle)
                .collect();
            assert_eq!(forms.len(), rows.len());
            for (form, source) in forms.iter().zip(rows) {
                let row =
                    &certificate.lowering().problem.constraints[source.residual_index.unwrap()];
                assert_eq!(form.residual, row.residual);
                assert_eq!(form.strategy, source.strategy);
                assert_eq!(form.role, hypersolve::SketchResidualFormRole::ExactProof);
                let positive = matches!(form.kind,
                    hypersolve::SketchResidualFormKind::PositiveDirectionLengthSquared |
                    hypersolve::SketchResidualFormKind::ProjectedDirectionSameOrientationPredicate);
                assert_eq!(
                    row.kind == hypersolve::ConstraintKind::GreaterThan,
                    positive
                );
            }
        }
        if x != 0 {
            check_candidate(&sketch, "a.x", 0, &[p, q, s]);
            check_candidate(&sketch, "b.x", 0, &[p, s]);
            check_candidate(&sketch, "c.y", 0, &[q]);
            check_candidate(&sketch, "b.x", -2, &[s]);
        }
    }
}

/// Rotate the frame from XY to YZ while leaving two parallel X segments fixed.
/// The new frame is unit and the determinant is still zero, but both directions disappear.
#[test]
fn rotating_the_frame_rechecks_each_projected_operand() {
    let mut sketch = SketchSolveProblem::new();
    let o = sketch.add_point3d("o", 0.into(), 0.into(), 0.into());
    let a = sketch.add_point3d("a", 1.into(), 0.into(), 0.into());
    let b = sketch.add_point3d("b", 2.into(), 0.into(), 0.into());
    let normal = sketch.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = sketch.add_workplane("plane", o, normal);
    let first = sketch.add_line_segment3("first", o, a);
    let second = sketch.add_line_segment3("second", o, b);
    sketch.add_projected_parallel_lines3("parallel", plane, first, second);
    let lowered = sketch.lower_to_problem();
    let analysis = lowered.problem.analyze();
    let initial = context_from_problem(&lowered.problem);
    let mut rotated = initial.clone();
    let half = hyperreal::Rational::from(1) / hyperreal::Rational::from(2);
    for name in ["q.w", "q.x", "q.y", "q.z"] {
        let parameter = lowered
            .problem
            .variables
            .iter()
            .find(|p| p.name == name)
            .unwrap();
        rotated.bind(parameter.symbol, half.clone().into());
    }
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
    let replay = certify_candidate(&analysis, &rotated);
    assert_eq!(replay.rows.len(), 4);
    for row in &replay.rows[..2] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
        ));
    }
    for row in &replay.rows[2..] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedViolation {
                sign: hyperreal::RealSign::Zero,
                ..
            }
        ));
    }
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
}

/// A collapsed segment has no supporting line, even when its two handles are distinct.
/// The query at (3, 0) lies beyond the original endpoint and remains a valid incidence.
#[test]
fn point_on_line_requires_a_direction_at_each_candidate() {
    let mut sketch = SketchSolveProblem::new();
    let start = sketch.add_point2d("start", 0.into(), 0.into());
    let end = sketch.add_point2d("end", 1.into(), 0.into());
    let line = sketch.add_line_segment2("line", start, end);
    let query = sketch.add_point2d("query", 3.into(), 0.into());
    let handle = sketch.add_point_on_line2("on supporting line", query, line);
    check_candidate(&sketch, "end.x", 0, &[handle]);
    check_candidate(&sketch, "end.x", -1, &[]);
    check_candidate(&sketch, "query.y", 1, &[handle]);
}

/// A spatial line parallel to the workplane normal passes spatial degeneracy preflight
/// but cannot supply an in-plane supporting line. Varying the query height is immaterial.
#[test]
fn projected_point_on_line_requires_a_direction_in_the_workplane() {
    for x in [0, 1] {
        let mut sketch = SketchSolveProblem::new();
        let start = sketch.add_point3d("start", 0.into(), 0.into(), 0.into());
        let end = sketch.add_point3d("end", x.into(), 0.into(), 4.into());
        let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = sketch.add_workplane("XY", start, normal);
        let line = sketch.add_line_segment3("line", start, end);
        let query = sketch.add_point3d("query", 3.into(), 0.into(), 7.into());
        let h = sketch.add_projected_point_on_line3("projected incidence", plane, query, line);
        let certificate = certify_sketch_construction(&sketch);
        assert_eq!(certificate.is_certified(), x != 0);
        if x == 0 {
            assert_eq!(
                certificate.status(),
                hypersolve::SketchConstructionCertificateStatus::ReplayRejected
            );
            assert_eq!(certificate.residual_replay().certified_violation_rows, 1);
            assert!(matches!(
                certificate.residual_replay().rows[2].status,
                CertifiedCandidateStatus::CertifiedViolation {
                    sign: hyperreal::RealSign::Zero,
                    ..
                }
            ));
        } else {
            check_candidate(&sketch, "end.x", 0, &[h]);
            check_candidate(&sketch, "query.z", -25, &[]);
        }
    }
}
