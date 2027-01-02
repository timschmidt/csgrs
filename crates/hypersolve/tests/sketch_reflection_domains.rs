//! Domain and fixed-point checks for exact mirror constraints in measured coordinates.

use hypersolve::{
    SketchConstraintHandle, SketchSolveProblem, certify_candidate, certify_sketch_construction,
    context_from_problem,
};

/// Build a horizontal mirror through (0,1). In the spatial case the mirror segment
/// rises in Z and its shadow can collapse while the spatial segment remains regular.
fn mirror(projected: bool, run: i32) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut s = SketchSolveProblem::new();
    let h = if projected {
        let o = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let n = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = s.add_workplane("plane", o, n);
        let p = s.add_point3d("start", 0.into(), 1.into(), 0.into());
        let q = s.add_point3d("end", run.into(), 1.into(), 1.into());
        let axis = s.add_line_segment3("axis", p, q);
        let a = s.add_point3d("a", 3.into(), 4.into(), 7.into());
        let b = s.add_point3d("b", 3.into(), (-2).into(), 9.into());
        s.add_projected_symmetric_line3("reflection", plane, a, b, axis)
    } else {
        let p = s.add_point2d("start", 0.into(), 1.into());
        let q = s.add_point2d("end", run.into(), 1.into());
        let axis = s.add_line_segment2("axis", p, q);
        let a = s.add_point2d("a", 3.into(), 4.into());
        let b = s.add_point2d("b", 3.into(), (-2).into());
        s.add_symmetric_line2("reflection", a, b, axis)
    };
    (s, h)
}

/// Reuse the lowered equations across an axis collapse, a reversal, an on-axis fixed point
/// and two independent errors. The midpoint can lie outside the defining segment.
#[test]
fn reflection_rechecks_the_measured_axis_at_each_candidate() {
    for projected in [false, true] {
        let (s, h) = mirror(projected, 1);
        let lower = s.lower_to_problem();
        let ctx = context_from_problem(&lower.problem);
        let analysis = lower.problem.analyze();
        let shift = usize::from(projected);
        for (bindings, expected) in [
            (vec![("end.x", 0)], Some(shift + 2)),
            (vec![("end.x", -1)], None),
            (vec![("a.y", 1), ("b.y", 1)], None),
            (vec![("a.y", 4), ("b.y", 4)], Some(shift)),
            (vec![("b.x", 4)], Some(shift + 1)),
        ] {
            let mut candidate = ctx.clone();
            for (name, value) in bindings {
                let p = lower
                    .problem
                    .variables
                    .iter()
                    .find(|v| v.name == name)
                    .unwrap();
                candidate.bind(p.symbol, value.into());
            }
            let replay = certify_candidate(&analysis, &candidate);
            assert_eq!(
                replay.certified_violation_rows,
                usize::from(expected.is_some())
            );
            assert_eq!(
                replay.certified_satisfied_rows + replay.certified_violation_rows,
                replay.rows.len()
            );
            if let Some(i) = expected {
                assert!(replay.rows[i].status.is_certified_violation());
                assert_eq!(lower.rows[i].constraint, h);
            }
            assert!(certify_candidate(&analysis, &ctx).all_satisfied());
        }
    }
}

/// A vertical spatial segment projects to a point in XY. The unit frame, midpoint
/// and perpendicularity rows all vanish even for a collapsed mirror.
#[test]
fn projected_construction_requires_a_line_in_the_workplane() {
    let (s, h) = mirror(true, 0);
    let cert = certify_sketch_construction(&s);
    assert!(!cert.is_certified());
    assert_eq!(cert.residual_replay().certified_violation_rows, 1);
    assert!(
        cert.residual_replay().rows[3]
            .status
            .is_certified_violation()
    );
    let forms = s.residual_forms_for_constraint(h).forms;
    assert_eq!(forms.len(), cert.lowering().rows.len());
    for (form, source) in forms.iter().zip(&cert.lowering().rows) {
        let row = &cert.lowering().problem.constraints[source.residual_index.unwrap()];
        assert_eq!(form.residual, row.residual);
        assert_eq!(form.strategy, source.strategy);
        assert_eq!(form.role, hypersolve::SketchResidualFormRole::ExactProof);
        assert_eq!(
            row.kind == hypersolve::ConstraintKind::GreaterThan,
            form.kind == hypersolve::SketchResidualFormKind::PositiveDirectionLengthSquared
        );
    }
}

/// A unit quaternion (1,1,1,1)/2 cycles the coordinate axes. An X-directed
/// spatial mirror disappears in the new YZ projection when only the frame changes.
#[test]
fn rotating_the_frame_revalidates_the_projected_mirror() {
    let mut s = SketchSolveProblem::new();
    let origin = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let end = s.add_point3d("end", 1.into(), 0.into(), 0.into());
    let axis = s.add_line_segment3("axis", origin, end);
    let n = s.add_normal3d("q", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = s.add_workplane("plane", origin, n);
    s.add_projected_symmetric_line3("fixed point", plane, origin, origin, axis);
    let lower = s.lower_to_problem();
    let analysis = lower.problem.analyze();
    let initial = context_from_problem(&lower.problem);
    let half = hyperreal::Rational::from(1) / hyperreal::Rational::from(2);
    let mut rotated = initial.clone();
    for name in ["q.w", "q.x", "q.y", "q.z"] {
        let v = lower
            .problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap();
        rotated.bind(v.symbol, half.clone().into());
    }
    let report = certify_candidate(&analysis, &rotated);
    assert_eq!(report.certified_satisfied_rows, 3);
    assert!(report.rows[3].status.is_certified_violation());
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
}

/// A point can be its own midpoint and reflection across both coordinate axes
/// through it. These affine constraints remain meaningful with coincident operands.
#[test]
fn affine_midpoint_and_coordinate_mirrors_admit_fixed_points() {
    let mut s = SketchSolveProblem::new();
    let p = s.add_point2d("p", 2.into(), 3.into());
    s.add_at_midpoint2("midpoint", p, p, p);
    s.add_symmetric_horizontal2("horizontal", p, p, 3.into());
    s.add_symmetric_vertical2("vertical", p, p, 2.into());
    let cert = certify_sketch_construction(&s);
    assert!(cert.is_certified());
    assert_eq!(cert.residual_replay().certified_satisfied_rows, 6);
}

/// The quaternion (1, 2, 2, 0)/3 sends the normal to (4, −4, −7)/9.
/// Moving the second point by (9, 18, 27) adds −25 to the doubled
/// midpoint equation and (2, −19, 12) to the normality equations.
#[test]
fn oblique_workplane_reflection_keeps_world_component_order() {
    use hyperreal::{Rational, Real};
    use hypersolve::SketchResidualFormKind::{
        WorkplaneSymmetryMidpointPlanePolynomial, WorkplaneSymmetryNormalOffsetPolynomial,
        WorkplaneUnitQuaternionPolynomial,
    };

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 1.into(), 2.into(), 3.into());
    let third = Real::from(Rational::fraction(1, 3).unwrap());
    let twice = third.clone() + third.clone();
    let normal = sketch.add_normal3d("q", third, twice.clone(), twice, 0.into());
    let plane = sketch.add_workplane("mirror", origin, normal);
    // The midpoint (6, 7, 3) lies in the plane, five units along each of X and Y from its origin.
    let a = sketch.add_point3d("a", 10.into(), 3.into(), (-4).into());
    let b = sketch.add_point3d("b", 2.into(), 11.into(), 10.into());
    let forward = sketch.add_symmetric_workplane3("forward", a, b, plane);
    let reverse = sketch.add_symmetric_workplane3("reverse", b, a, plane);
    let lower = sketch.lower_to_problem();
    let analysis = lower.problem.analyze();
    let original = context_from_problem(&lower.problem);
    assert!(certify_candidate(&analysis, &original).all_satisfied());
    let mut moved = original.clone();
    for (name, value) in [("b.x", 11), ("b.y", 29), ("b.z", 37)] {
        let variable = lower
            .problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap();
        moved.bind(variable.symbol, value.into());
    }
    let replay = certify_candidate(&analysis, &moved);
    assert_eq!(replay.certified_satisfied_rows, 2);
    assert_eq!(replay.certified_violation_rows, 8);
    let mut rows = lower.rows.iter();
    for (handle, sign) in [(forward, 1), (reverse, -1)] {
        let forms = sketch.residual_forms_for_constraint(handle).forms;
        assert_eq!(forms.len(), 5);
        assert_eq!(forms[0].kind, WorkplaneUnitQuaternionPolynomial);
        assert_eq!(forms[1].kind, WorkplaneSymmetryMidpointPlanePolynomial);
        assert!(
            forms[2..]
                .iter()
                .all(|form| form.kind == WorkplaneSymmetryNormalOffsetPolynomial)
        );
        for (form, value) in forms.iter().zip([0, -25, 2 * sign, -19 * sign, 12 * sign]) {
            let row = rows.next().unwrap();
            assert_eq!(row.constraint, handle);
            assert_eq!(
                form.residual.eval_real(moved.bindings()).unwrap(),
                Real::from(value)
            );
            assert_eq!(
                replay.rows[row.residual_index.unwrap()].signed_residual,
                Some(value.into())
            );
        }
    }
    assert!(rows.next().is_none());
    assert!(certify_candidate(&analysis, &original).all_satisfied());
}
