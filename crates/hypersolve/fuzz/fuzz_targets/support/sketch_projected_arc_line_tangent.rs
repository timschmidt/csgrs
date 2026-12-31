//! Exercise selected arc-line endpoint contact, signed orientation and invalid operand domains.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchArcEndpoint, SketchGeneratedRowStatus, SketchLineEndpoint,
    SketchResidualStrategy, SketchSolveProblem, SketchTangentOrientation, certify_candidate,
    context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Check the line start against the selected arc start. Distinguish
/// radial, clockwise and collapsed directions, displaced contact, and
/// a negative radius that still satisfies the squared radius equation.
pub(super) fn check(data: &[u8; 16]) {
    let mode = data[0] % 9;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let cx = coordinate(data, 7);
    let cy = coordinate(data, 9);
    let radius = i64::from(data[11] % 16) + 1;
    let tangent = if mode == 7 {
        0
    } else {
        i64::from(data[12] % 16) + 1
    };
    let wrong_shift = i64::from(data[13] % 7) + 1;
    let z0 = coordinate(data, 14);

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
    let center = sketch.add_point2d("center", Real::from(cx), Real::from(cy));
    let start = sketch.add_point2d("start", Real::from(cx + radius), Real::from(cy));
    let end = sketch.add_point2d("end", Real::from(cx), Real::from(cy + radius));
    let radius_entity = sketch.add_distance(
        "radius",
        Real::from(if mode == 5 {
            radius + wrong_shift
        } else if mode == 8 {
            -radius
        } else {
            radius
        }),
    );
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius_entity);
    let line_start = match mode {
        4 => sketch.add_point3d(
            "wrong projected start",
            Real::from(ox + cx + radius + wrong_shift),
            Real::from(oy + cy),
            Real::from(oz + z0),
        ),
        _ => sketch.add_point3d(
            "line start",
            Real::from(ox + cx + radius),
            Real::from(oy + cy),
            Real::from(oz + z0),
        ),
    };
    let line_end = match mode {
        1 => sketch.add_point3d(
            "radial end",
            Real::from(ox + cx + radius + tangent),
            Real::from(oy + cy),
            Real::from(oz - z0),
        ),
        2 => sketch.add_point3d(
            "clockwise end",
            Real::from(ox + cx + radius),
            Real::from(oy + cy - tangent),
            Real::from(oz - z0),
        ),
        _ => sketch.add_point3d(
            "ccw end",
            Real::from(ox + cx + radius),
            Real::from(oy + cy + tangent),
            Real::from(oz - z0),
        ),
    };
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let point2 = sketch.add_point2d("point2", Real::from(cx), Real::from(cy));

    if mode == 3 {
        sketch.add_projected_arc_line_tangent3(
            "wrong line",
            workplane,
            arc,
            SketchArcEndpoint::Start,
            point2,
            SketchLineEndpoint::Start,
            SketchTangentOrientation::CounterClockwise,
        );
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }

    sketch.add_projected_arc_line_tangent3(
        "projected arc line tangent",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 7);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..].iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && row.strategy == Some(SketchResidualStrategy::ProjectedArcLineTangent)
    }));
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        7,
        match mode {
            0 | 6 => &[],
            1 => &[4, 5],
            2 | 7 => &[5],
            4 => &[2, 4],
            5 => &[1],
            8 => &[6],
            _ => unreachable!(),
        },
    );

    if mode == 2 {
        assert!(matches!(
            certification.rows[5].status,
            CertifiedCandidateStatus::CertifiedViolation { .. }
        ));
    }
}
