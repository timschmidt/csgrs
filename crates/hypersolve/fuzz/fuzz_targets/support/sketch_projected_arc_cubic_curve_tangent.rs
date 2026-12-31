//! Test arc contact after projecting the spatial cubic into the workplane.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchArcEndpoint, SketchGeneratedRowStatus, SketchResidualFormKind,
    SketchResidualFormsStatus, SketchResidualStrategy, SketchSolveProblem,
    SketchTangentOrientation, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Project a vertical cubic at parameter zero. Reversing its derivative,
/// translating the controls and changing the radius independently violate
/// orientation, horizontal incidence and the endpoint radius equation.
pub(super) fn check(data: &[u8; 24]) {
    let mode = data[0] % 7;
    let ox = coordinate(data, 1);
    let oy = coordinate(data, 3);
    let oz = coordinate(data, 5);
    let cx = coordinate(data, 7);
    let cy = coordinate(data, 9);
    let radius = i64::from(data[11] % 16) + 1;
    let tangent = i64::from(data[12] % 16) + 1;
    let wrong_shift = i64::from(data[13] % 7) + 1;
    let z0 = coordinate(data, 14);
    let z1 = coordinate(data, 16);
    let z2 = coordinate(data, 18);
    let z3 = coordinate(data, 20);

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
        } else {
            radius
        }),
    );
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius_entity);
    let p0_x = if mode == 4 {
        ox + cx + radius + wrong_shift
    } else {
        ox + cx + radius
    };
    let tangent_sign = if mode == 2 { -1 } else { 1 };
    let p0 = sketch.add_point3d(
        "p0",
        Real::from(p0_x),
        Real::from(oy + cy),
        Real::from(oz + z0),
    );
    let p1 = sketch.add_point3d(
        "p1",
        Real::from(p0_x),
        Real::from(oy + cy + tangent_sign * tangent),
        Real::from(oz + z1),
    );
    let p2 = sketch.add_point3d(
        "p2",
        Real::from(p0_x),
        Real::from(oy + cy + 2 * tangent_sign * tangent),
        Real::from(oz + z2),
    );
    let p3 = sketch.add_point3d(
        "p3",
        Real::from(p0_x),
        Real::from(oy + cy + 3 * tangent_sign * tangent),
        Real::from(oz + z3),
    );
    let cubic = sketch.add_cubic3("cubic", p0, p1, p2, p3);
    let point2 = sketch.add_point2d("point2", Real::from(cx), Real::from(cy));
    let parameter = sketch.add_parameter("t", Real::zero());

    if mode == 3 {
        sketch.add_projected_arc_cubic_curve_tangent3(
            "wrong cubic",
            workplane,
            arc,
            SketchArcEndpoint::Start,
            point2,
            parameter,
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

    let handle = sketch.add_projected_arc_cubic_curve_tangent3(
        "projected arc cubic tangent",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        cubic,
        parameter,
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
            && row.strategy == Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent)
    }));
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        7,
        match mode {
            0 | 1 | 6 => &[],
            2 => &[5],
            4 => &[2],
            5 => &[1],
            _ => unreachable!(),
        },
    );

    if mode == 2 {
        assert!(matches!(
            certification.rows[5].status,
            CertifiedCandidateStatus::CertifiedViolation { .. }
        ));
    }

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveTangentOrientationPredicate
    );
}
