//! Replay projected direction relations in an XY frame over generated integer endpoints.

use hyperreal::Real;
use hypersolve::{
    SketchResidualFormKind, SketchResidualFormsStatus, SketchResidualStrategy, SketchSolveProblem,
    certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Use positive rescalings of (dx, dy) and (−dy, dx). If the projection
/// collapses, the cross and dot product equalities still hold. Check both
/// direction guards for each relation and the strict orientation sign.
pub(super) fn check(data: &[u8; 18]) {
    let ox = coordinate(data, 0);
    let oy = coordinate(data, 2);
    let oz = coordinate(data, 4);
    let dx = coordinate(data, 6);
    let dy = coordinate(data, 8);
    let parallel_scale = coordinate(data, 10).abs() + 1;
    let perpendicular_scale = coordinate(data, 12).abs() + 1;
    let a_z = coordinate(data, 14);
    let b_z = coordinate(data, 16);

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
    let base = sketch.add_point3d("base", Real::from(ox), Real::from(oy), Real::from(oz));
    let a_end = sketch.add_point3d(
        "a end",
        Real::from(ox + dx),
        Real::from(oy + dy),
        Real::from(oz + a_z),
    );
    let b_end = sketch.add_point3d(
        "b end",
        Real::from(ox + parallel_scale * dx),
        Real::from(oy + parallel_scale * dy),
        Real::from(oz + b_z),
    );
    let c_end = sketch.add_point3d(
        "c end",
        Real::from(ox - perpendicular_scale * dy),
        Real::from(oy + perpendicular_scale * dx),
        Real::from(oz - b_z),
    );
    let a = sketch.add_line_segment3("a", base, a_end);
    let b = sketch.add_line_segment3("b", base, b_end);
    let c = sketch.add_line_segment3("c", base, c_end);
    let parallel = sketch.add_projected_parallel_lines3("projected parallel", workplane, a, b);
    let perpendicular =
        sketch.add_projected_perpendicular_lines3("projected perpendicular", workplane, a, c);
    let same_direction =
        sketch.add_projected_same_direction_lines3("projected same direction", workplane, a, b);

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 11);
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionCrossProduct)
    );
    assert_eq!(
        lowered.rows[5].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionDotProduct)
    );
    assert_eq!(
        lowered.rows[9].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionSameOrientation)
    );
    assert_eq!(
        lowered.rows[10].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionSameOrientation)
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        11,
        if dx == 0 && dy == 0 {
            &[2, 3, 6, 7, 10]
        } else {
            &[]
        },
    );

    let parallel_forms = sketch.residual_forms_for_constraint(parallel);
    assert_eq!(parallel_forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(
        parallel_forms.forms[1].kind,
        SketchResidualFormKind::ProjectedDirectionCrossProductPolynomial
    );
    let perpendicular_forms = sketch.residual_forms_for_constraint(perpendicular);
    assert_eq!(
        perpendicular_forms.status,
        SketchResidualFormsStatus::Generated
    );
    assert_eq!(
        perpendicular_forms.forms[1].kind,
        SketchResidualFormKind::ProjectedDirectionDotProductPolynomial
    );
    let same_direction_forms = sketch.residual_forms_for_constraint(same_direction);
    assert_eq!(
        same_direction_forms.status,
        SketchResidualFormsStatus::Generated
    );
    assert_eq!(
        same_direction_forms.forms[2].kind,
        SketchResidualFormKind::ProjectedDirectionSameOrientationPredicate
    );
}
