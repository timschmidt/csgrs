//! Check projected position and acceleration perturbations against the exact parametric C2 rows.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Compare the projected position and two derivatives at integer t
/// and zero. Moving every second-curve control horizontally changes
/// only position. Moving its third control vertically changes only
/// the second derivative at zero.
pub(super) fn check(data: &[u8; 30]) {
    let mode = data[0] % 4;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let ax = coordinate(data, 7);
    let ay = coordinate(data, 9);
    let mut dx = i64::from(data[11] % 9) - 4;
    let dy = i64::from(data[12] % 9) - 4;
    if dx == 0 && dy == 0 {
        dx = 1;
    }
    let t = i64::from(data[13] % 7) - 3;
    let z0 = coordinate(data, 14);
    let z1 = coordinate(data, 16);
    let z2 = coordinate(data, 18);
    let z3 = coordinate(data, 20);
    let qz0 = coordinate(data, 22);
    let qz1 = coordinate(data, 24);
    let qz2 = coordinate(data, 26);
    let qz3 = coordinate(data, 28);
    let offset = i64::from(data[29] % 7) + 1;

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
    let first = sketch.add_cubic3("first", p0, p1, p2, p3);
    let junction_x = ox + ax + 3 * dx * t;
    let junction_y = oy + ay + 3 * dy * t;
    let q0_x = if mode == 1 {
        junction_x + offset
    } else {
        junction_x
    };
    let q2_y = if mode == 2 {
        junction_y + 2 * dy + offset
    } else {
        junction_y + 2 * dy
    };
    let q0 = sketch.add_point3d(
        "q0",
        Real::from(q0_x),
        Real::from(junction_y),
        Real::from(oz + qz0),
    );
    let q1 = sketch.add_point3d(
        "q1",
        Real::from(q0_x + dx),
        Real::from(junction_y + dy),
        Real::from(oz + qz1),
    );
    let q2 = sketch.add_point3d(
        "q2",
        Real::from(q0_x + 2 * dx),
        Real::from(q2_y),
        Real::from(oz + qz2),
    );
    let q3 = sketch.add_point3d(
        "q3",
        Real::from(q0_x + 3 * dx),
        Real::from(junction_y + 3 * dy),
        Real::from(oz + qz3),
    );
    let second = sketch.add_cubic3("second", q0, q1, q2, q3);
    let first_parameter = sketch.add_parameter("first t", Real::from(t));
    let second_parameter = sketch.add_parameter("second t", Real::zero());

    if mode == 3 {
        sketch.add_projected_cubic_curve_cubic_curve_c2_continuity3(
            "wrong second cubic kind",
            workplane,
            first,
            first_parameter,
            q0,
            second_parameter,
        );
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }

    let handle = sketch.add_projected_cubic_curve_cubic_curve_c2_continuity3(
        "projected cubic curve/cubic curve c2",
        workplane,
        first,
        first_parameter,
        second,
        second_parameter,
    );

    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 7);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    check_rows(
        &certification,
        7,
        match mode {
            0 => &[],
            1 => &[1],
            2 => &[6],
            _ => unreachable!(),
        },
    );

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial
    );
}
