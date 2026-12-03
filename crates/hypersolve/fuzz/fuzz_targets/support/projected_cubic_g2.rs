//! Compare projected G2 proof rows with integer incidence, orientation and curvature expectations.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Decode a signed little-endian coordinate after the harness checks the packet length.
fn value(data: &[u8], index: usize) -> i64 {
    i64::from(i16::from_le_bytes([data[index], data[index + 1]]))
}

/// Decode a projected cubic pair and compare its retained forms and certified rows with
/// the expected geometry. Packets shorter than 30 bytes do not encode a complete case.
pub(crate) fn check_packet(data: &[u8]) {
    if data.len() < 30 {
        return;
    }
    let mode = data[0] % 4;
    let ox = value(data, 1);
    let oy = value(data, 3);
    let oz = value(data, 5);
    let ax = value(data, 7);
    let ay = value(data, 9);
    let mut dx = i64::from(data[11] % 9) - 4;
    let dy = i64::from(data[12] % 9) - 4;
    if dx == 0 && dy == 0 {
        dx = 1;
    }
    let z0 = value(data, 14);
    let z1 = value(data, 16);
    let z2 = value(data, 18);
    let z3 = value(data, 20);
    let qz1 = value(data, 22);
    let qz2 = value(data, 24);
    let qz3 = value(data, 26);
    let offset = i64::from(data[28] % 7) + 1;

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
    let q0_x = if mode == 1 {
        ox + ax + 3 * dx + offset
    } else {
        ox + ax + 3 * dx
    };
    let q1_y = if mode == 2 {
        oy + ay + 4 * dy + offset
    } else {
        oy + ay + 4 * dy
    };
    let q0 = sketch.add_point3d(
        "q0",
        Real::from(q0_x),
        Real::from(oy + ay + 3 * dy),
        Real::from(oz + qz1),
    );
    let q1 = sketch.add_point3d(
        "q1",
        Real::from(q0_x + dx),
        Real::from(q1_y),
        Real::from(oz + qz1),
    );
    let q2 = sketch.add_point3d(
        "q2",
        Real::from(q0_x + 2 * dx),
        Real::from(oy + ay + 5 * dy),
        Real::from(oz + qz2),
    );
    let q3 = sketch.add_point3d(
        "q3",
        Real::from(q0_x + 3 * dx),
        Real::from(oy + ay + 6 * dy),
        Real::from(oz + qz3),
    );
    let first = sketch.add_cubic3("first", p0, p1, p2, p3);
    let second = sketch.add_cubic3("second", q0, q1, q2, q3);
    let first_parameter = sketch.add_parameter("first t", Real::from(1));
    let second_parameter = sketch.add_parameter("second t", Real::zero());

    if mode == 3 {
        sketch.add_projected_cubic_curve_cubic_curve_g2_continuity3(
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

    let handle = sketch.add_projected_cubic_curve_cubic_curve_g2_continuity3(
        "projected cubic curve/cubic curve g2",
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
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    // Changing the second control's Y displacement can preserve vertical G2 contact.
    // The first curve is straight. The second has zero curvature numerator exactly
    // when dx times the added displacement vanishes.
    let shift = if mode == 2 { offset } else { 0 };
    let collinear = dx * shift == 0;
    let aligned = dx * dx + dy * (dy + shift) > 0;
    let expected = [true, mode != 1, true, collinear, aligned, collinear, true];
    assert_eq!(certification.rows.len(), expected.len());
    for (row, satisfied) in certification.rows.iter().zip(expected) {
        assert_eq!(row.status.is_certified_satisfied(), satisfied);
        assert_eq!(row.status.is_certified_violation(), !satisfied);
    }
    assert_eq!(
        certification.all_satisfied(),
        expected.into_iter().all(|ok| ok)
    );

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial
    );
}
