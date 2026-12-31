//! Project exact integer reflections at varying heights and check perturbations and wrong operand kinds.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualStrategy, SketchSolveProblem, certify_candidate,
    context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Reflect about a projected line. A horizontal displacement changes
/// midpoint incidence in proportion to the axis y component and
/// perpendicularity in proportion to x. A collapsed axis must fail
/// the direction guard even when both equations vanish.
pub(super) fn check(data: &[u8; 18]) {
    let mode = data[0] % 5;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let sx = coordinate(data, 7);
    let sy = coordinate(data, 9);
    let ux = i64::from(data[11] % 15) - 7;
    let uy = i64::from(data[12] % 15) - 7;
    let t = i64::from(data[13] % 9) - 4;
    let offset = i64::from(data[14] % 9) - 4;
    let z0 = coordinate(data, 15);
    let z1 = i64::from(data[17]) - 128;
    let midpoint_x = sx + t * ux;
    let midpoint_y = sy + t * uy;
    let normal_x = -uy;
    let normal_y = ux;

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
    let axis_start = sketch.add_point3d(
        "axis start",
        Real::from(ox + sx),
        Real::from(oy + sy),
        Real::from(oz + z0),
    );
    let axis_end = sketch.add_point3d(
        "axis end",
        Real::from(ox + sx + ux),
        Real::from(oy + sy + uy),
        Real::from(oz + z1),
    );
    let axis = sketch.add_line_segment3("axis", axis_start, axis_end);
    let point2 = sketch.add_point2d("point2", Real::from(sx), Real::from(sy));
    let wrong_shift = i64::from(data[17] % 7) + 1;
    let a = sketch.add_point3d(
        "a",
        Real::from(ox + midpoint_x + offset * normal_x),
        Real::from(oy + midpoint_y + offset * normal_y),
        Real::from(oz + z0 + z1),
    );
    let b = match mode {
        1 => sketch.add_point3d(
            "wrong midpoint",
            Real::from(ox + midpoint_x - offset * normal_x + wrong_shift),
            Real::from(oy + midpoint_y - offset * normal_y),
            Real::from(oz - z0 - z1),
        ),
        2 => sketch.add_point3d(
            "wrong perpendicular",
            Real::from(ox + midpoint_x - offset * normal_x + wrong_shift * ux),
            Real::from(oy + midpoint_y - offset * normal_y + wrong_shift * uy),
            Real::from(oz - z0 - z1),
        ),
        _ => sketch.add_point3d(
            "b",
            Real::from(ox + midpoint_x - offset * normal_x),
            Real::from(oy + midpoint_y - offset * normal_y),
            Real::from(oz - z0 - z1),
        ),
    };

    if mode == 3 {
        sketch.add_projected_symmetric_line3("wrong axis", workplane, a, b, point2);
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }

    sketch.add_projected_symmetric_line3("projected line symmetry", workplane, a, b, axis);
    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..].iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && row.strategy == Some(SketchResidualStrategy::ProjectedLineSymmetryPolynomial)
    }));
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        4,
        match mode {
            _ if ux == 0 && uy == 0 => &[3],
            0 | 4 => &[],
            1 if ux == 0 => &[1],
            1 if uy != 0 => &[1, 2],
            1 | 2 => &[2],
            _ => unreachable!(),
        },
    );
}
