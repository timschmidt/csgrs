//! Compare XY separation of two spatial points at independent heights with
//! a circle or arc radius. Reverse the horizontal displacement, increase the
//! expected radius, or substitute its distance handle for the curve.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Compare XY separation of two spatial points at independent heights with
/// a circle or arc radius. Reverse the horizontal displacement, increase the
/// expected radius, or substitute its distance handle for the curve.
pub(super) fn check(data: &[u8; 12]) {
    let mode = data[0] % 5;
    let sx = coordinate(data, 1);
    let sy = coordinate(data, 3);
    let z0 = coordinate(data, 5);
    let z1 = coordinate(data, 7);
    let radius = i64::from(data[9] % 16) + 1;
    let signed_radius = if data[10] & 1 == 0 { radius } else { -radius };
    let bad_delta = if mode == 2 {
        i64::from(data[11] % 7) + 1
    } else {
        0
    };

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", Real::from(0), Real::from(0), Real::from(0));
    let normal = sketch.add_normal3d(
        "normal",
        Real::from(1),
        Real::from(0),
        Real::from(0),
        Real::from(0),
    );
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", Real::from(sx), Real::from(sy), Real::from(z0));
    let b = sketch.add_point3d(
        "b",
        Real::from(sx + signed_radius),
        Real::from(sy),
        Real::from(z1),
    );
    let center = sketch.add_point2d("center", Real::from(0), Real::from(0));
    let start = sketch.add_point2d("start", Real::from(radius), Real::from(0));
    let end = sketch.add_point2d("end", Real::from(0), Real::from(radius));
    let radius_entity = sketch.add_distance("radius", Real::from(radius + bad_delta));
    let circle = sketch.add_circle2("circle", center, radius_entity);
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius_entity);
    let curve = if mode == 1 { arc } else { circle };
    let handle = if mode == 4 {
        sketch.add_projected_point_radius_equality3(
            "wrong projected point radius",
            workplane,
            a,
            b,
            radius_entity,
        )
    } else {
        sketch.add_projected_point_radius_equality3(
            "projected point radius",
            workplane,
            a,
            b,
            curve,
        )
    };

    let lowered = sketch.lower_to_problem();
    if mode == 4 {
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        let forms = sketch.residual_forms_for_constraint(handle);
        assert_eq!(forms.status, SketchResidualFormsStatus::InvalidInputs);
        return;
    }

    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointRadiusEquality)
    );
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(&certification, 2, if bad_delta != 0 { &[1] } else { &[] });

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointRadiusEqualityPolynomial
    );
}
