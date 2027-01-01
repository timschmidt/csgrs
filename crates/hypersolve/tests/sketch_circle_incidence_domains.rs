//! Candidate radius signs, projected center membership and source attribution for circle incidence.

use hypersolve::{
    SketchConstraintHandle, SketchSolveProblem, certify_candidate, certify_sketch_construction,
    context_from_problem,
};

/// Place the query at the given planar displacement from the center. The spatial
/// query also carries an arbitrary height above a translated XY workplane.
fn incidence(
    projected: bool,
    radius: i32,
    (x, y): (i32, i32),
) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut s = SketchSolveProblem::new();
    let c = s.add_point2d("center", 0.into(), 0.into());
    let r = s.add_distance("radius", radius.into());
    let circle = s.add_circle2("circle", c, r);
    let h = if projected {
        let o = s.add_point3d("origin", 2.into(), (-1).into(), 7.into());
        let n = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = s.add_workplane("plane", o, n);
        let p = s.add_point3d("p", (2 + x).into(), (y - 1).into(), 24.into());
        s.add_projected_point_on_circle3("on", plane, p, circle)
    } else {
        let p = s.add_point2d("p", x.into(), y.into());
        s.add_point_on_circle("on", p, circle)
    };
    (s, h)
}

/// Squaring loses the sign of the radius. Each constraint must catch the changed
/// sign at the current candidate even after the original radius has certified.
#[test]
fn radius_rebinding_preserves_the_unsquared_distance_domain() {
    for projected in [false, true] {
        let (s, h) = incidence(projected, 5, (3, 4));
        let lower = s.lower_to_problem();
        let analysis = lower.problem.analyze();
        let ctx = context_from_problem(&lower.problem);
        let mut edited = ctx.clone();
        let r = lower
            .problem
            .variables
            .iter()
            .find(|v| v.name == "radius.value")
            .unwrap();
        edited.bind(r.symbol, (-5).into());
        let replay = certify_candidate(&analysis, &edited);
        assert_eq!(replay.certified_violation_rows, 1);
        let guard = 1 + usize::from(projected);
        assert!(replay.rows[guard].status.is_certified_violation());
        assert_eq!(replay.certified_satisfied_rows, guard);
        assert_eq!(lower.rows[guard].constraint, h);
        let guard_index = lower.rows[guard].residual_index.unwrap();
        assert_eq!(
            lower.problem.constraints[guard_index].kind,
            hypersolve::ConstraintKind::GreaterOrEqual
        );
        assert!(certify_candidate(&analysis, &ctx).all_satisfied());
        let forms = s.residual_forms_for_constraint(h).forms;
        let proofs: Vec<_> = forms
            .iter()
            .filter(|f| f.role == hypersolve::SketchResidualFormRole::ExactProof)
            .collect();
        assert_eq!(proofs.len(), lower.rows.len());
        assert_eq!(
            proofs[guard].kind,
            hypersolve::SketchResidualFormKind::NonnegativeCircleRadius
        );
        for (form, source) in proofs.into_iter().zip(&lower.rows) {
            let row = &lower.problem.constraints[source.residual_index.unwrap()];
            assert_eq!(form.residual, row.residual);
            assert_eq!(form.strategy, source.strategy);
        }
    }
}

/// A negative source radius fails aggregate certification even when its square gives
/// the exact measured distance squared and the circle passes the zero-radius check.
#[test]
fn construction_rejects_negative_radius_with_matching_magnitude() {
    for projected in [false, true] {
        let (s, _) = incidence(projected, -5, (3, 4));
        let c = certify_sketch_construction(&s);
        assert_eq!(
            c.status(),
            hypersolve::SketchConstructionCertificateStatus::ReplayRejected
        );
        assert_eq!(c.residual_replay().certified_violation_rows, 1);
    }
}

/// Report a spatial center as the malformed planar-circle operand in both lowering paths.
#[test]
fn planar_incidence_names_the_invalid_center() {
    let mut s = SketchSolveProblem::new();
    let c = s.add_point3d("center", 0.into(), 0.into(), 0.into());
    let p = s.add_point2d("query", 1.into(), 0.into());
    let r = s.add_distance("radius", 1.into());
    let circle = s.add_circle2("circle", c, r);
    let h = s.add_point_on_circle("on", p, circle);
    let lower = s.lower_to_problem();
    let forms = s.residual_forms_for_constraint(h);
    assert!(lower.problem.constraints.is_empty());
    for rows in [&lower.rows, &forms.diagnostics] {
        assert_eq!(rows.len(), 1);
        assert!(
            matches!(rows[0].status, hypersolve::SketchGeneratedRowStatus::WrongEntityKind { handle, .. } if handle == c)
        );
        assert_eq!(rows[0].constraint, h);
    }
}

/// Zero radius admits precisely the projected or planar center during distance replay.
/// Construction separately reports the collapsed circle at either candidate.
#[test]
fn zero_radius_selects_only_the_center_and_retains_preflight_degeneracy() {
    for projected in [false, true] {
        for (offset, at_center) in [((0, 0), true), ((1, 0), false)] {
            let (s, _) = incidence(projected, 0, offset);
            let c = certify_sketch_construction(&s);
            assert_eq!(
                c.status(),
                hypersolve::SketchConstructionCertificateStatus::InvalidPreflight
            );
            assert!(c.degeneracies().has_certified_degeneracy());
            assert_eq!(c.residual_replay().all_satisfied(), at_center);
            assert_eq!(
                c.residual_replay().certified_violation_rows,
                usize::from(!at_center)
            );
            assert_eq!(
                c.residual_replay().rows[usize::from(projected)]
                    .status
                    .is_certified_violation(),
                !at_center
            );
            assert_eq!(
                c.residual_replay().certified_satisfied_rows,
                1 + usize::from(projected) + usize::from(at_center)
            );
        }
    }
}
