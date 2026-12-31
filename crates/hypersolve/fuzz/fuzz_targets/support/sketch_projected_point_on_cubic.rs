//! Project a spatial point onto a planar cubic in a translated XY frame.
//! Equally spaced controls give the independent oracle A + 3tD, including
//! integer parameters outside the unit interval. Perturb U or V separately.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Project a spatial point onto a planar cubic in a translated XY frame.
/// Equally spaced controls give the independent oracle A + 3tD, including
/// integer parameters outside the unit interval. Perturb U or V separately.
pub(super) fn check(data: &[u8; 18]) {
    let mode = data[0] % 4;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let ax = coordinate(data, 7);
    let ay = coordinate(data, 9);
    let dx = i64::from(data[11] % 9) - 4;
    let dy = i64::from(data[12] % 9) - 4;
    let t = i64::from(data[13] % 7) - 3;
    let z = coordinate(data, 14);
    let offset = i64::from(data[16] % 7) + 1;

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", Real::from(ox), Real::from(oy), Real::from(oz));
    let normal = sketch.add_normal3d(
        "normal",
        Real::from(1),
        Real::from(0),
        Real::from(0),
        Real::from(0),
    );
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point2d("p0", Real::from(ax), Real::from(ay));
    let p1 = sketch.add_point2d("p1", Real::from(ax + dx), Real::from(ay + dy));
    let p2 = sketch.add_point2d("p2", Real::from(ax + 2 * dx), Real::from(ay + 2 * dy));
    let p3 = sketch.add_point2d("p3", Real::from(ax + 3 * dx), Real::from(ay + 3 * dy));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let du = if mode == 1 { offset } else { 0 };
    let dv = if mode == 3 { offset } else { 0 };
    let point = sketch.add_point3d(
        "point",
        Real::from(ox + ax + 3 * dx * t + du),
        Real::from(oy + ay + 3 * dy * t + dv),
        Real::from(oz + z),
    );
    let parameter = sketch.add_parameter("t", Real::from(t));
    if mode == 2 {
        let wrong_cubic = sketch.add_distance("wrong cubic", Real::from(offset));
        sketch.add_projected_point_on_cubic3(
            "wrong cubic kind",
            workplane,
            point,
            wrong_cubic,
            parameter,
        );
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }
    let handle = sketch.add_projected_point_on_cubic3(
        "projected point on cubic",
        workplane,
        point,
        cubic,
        parameter,
    );

    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 3);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicBezierIncidence)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        3,
        match mode {
            1 => &[1],
            3 => &[2],
            _ => &[],
        },
    );

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicBezierIncidencePolynomial
    );
}
