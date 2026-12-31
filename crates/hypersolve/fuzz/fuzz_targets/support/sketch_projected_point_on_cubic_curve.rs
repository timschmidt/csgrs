//! Project four spatial controls and a spatial point with independent heights
//! into a translated XY frame. Their projected cubic is A + 3tD. Check both
//! coordinate equations through extrapolation and single-coordinate errors.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Project four spatial controls and a spatial point with independent heights
/// into a translated XY frame. Their projected cubic is A + 3tD. Check both
/// coordinate equations through extrapolation and single-coordinate errors.
pub(super) fn check(data: &[u8; 24]) {
    let mode = data[0] % 4;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let ax = coordinate(data, 7);
    let ay = coordinate(data, 9);
    let dx = i64::from(data[11] % 9) - 4;
    let dy = i64::from(data[12] % 9) - 4;
    let t = i64::from(data[13] % 7) - 3;
    let z0 = coordinate(data, 14);
    let z1 = coordinate(data, 16);
    let z2 = coordinate(data, 18);
    let z3 = coordinate(data, 20);
    let point_z = coordinate(data, 22);
    let offset = i64::from(data[23] % 7) + 1;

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
    let p0 = sketch.add_point3d(
        "p0",
        Real::from(ox + ax),
        Real::from(oy + ay),
        Real::from(oz + z0),
    );
    let p1 = sketch.add_point3d(
        "p1",
        Real::from(ox + ax + dx),
        Real::from(oy + ay + dy),
        Real::from(oz + z1),
    );
    let p2 = sketch.add_point3d(
        "p2",
        Real::from(ox + ax + 2 * dx),
        Real::from(oy + ay + 2 * dy),
        Real::from(oz + z2),
    );
    let p3 = sketch.add_point3d(
        "p3",
        Real::from(ox + ax + 3 * dx),
        Real::from(oy + ay + 3 * dy),
        Real::from(oz + z3),
    );
    let cubic = sketch.add_cubic3("cubic", p0, p1, p2, p3);
    let point_x = if mode == 1 {
        ax + 3 * dx * t + offset
    } else {
        ax + 3 * dx * t
    };
    let point_y = if mode == 2 {
        ay + 3 * dy * t + offset
    } else {
        ay + 3 * dy * t
    };
    let point = sketch.add_point3d(
        "point",
        Real::from(ox + point_x),
        Real::from(oy + point_y),
        Real::from(oz + point_z),
    );
    let parameter = sketch.add_parameter("t", Real::from(t));

    if mode == 3 {
        sketch.add_projected_point_on_cubic_curve3(
            "wrong cubic kind",
            workplane,
            point,
            point,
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

    let handle = sketch.add_projected_point_on_cubic_curve3(
        "projected point on cubic curve",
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
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveIncidence)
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
            2 => &[2],
            _ => &[],
        },
    );

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicCurveIncidencePolynomial
    );
}
