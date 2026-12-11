//! Replay projected spatial segment ratios with a nonzero denominator displacement.

use super::sketch_replay::{check_rows, coordinate};
use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Replay the regular ratio, collapse both projections at fixed heights, then retry the original bindings.
pub(crate) fn check(data: &[u8; 16]) {
    let ax = coordinate(data, 0);
    let ay = coordinate(data, 2);
    let bx = coordinate(data, 4);
    let by = coordinate(data, 6);
    let mut dx = coordinate(data, 8);
    let dy = coordinate(data, 10);
    if dx == 0 && dy == 0 {
        dx = 1;
    }
    let scale = i64::from(data[12] % 4) + 1;
    let az = coordinate(data, 13);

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
    let a0 = sketch.add_point3d("a0", Real::from(ax), Real::from(ay), Real::from(az));
    let a1 = sketch.add_point3d(
        "a1",
        Real::from(ax + scale * dx),
        Real::from(ay + scale * dy),
        Real::from(az + 7),
    );
    let b0 = sketch.add_point3d("b0", Real::from(bx), Real::from(by), Real::from(-az));
    let b1 = sketch.add_point3d(
        "b1",
        Real::from(bx + dx),
        Real::from(by + dy),
        Real::from(-az - 11),
    );
    let a = sketch.add_line_segment3("a", a0, a1);
    let b = sketch.add_line_segment3("b", b0, b1);
    let handle = sketch.add_projected_length_ratio_lines3(
        "projected length ratio",
        workplane,
        a,
        b,
        Real::from(scale),
        Real::from(1),
    );

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 3);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio)
    );

    let analysis = lowered.problem.analyze();
    let original = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&analysis, &original);
    assert_eq!(certification.rows.len(), lowered.problem.constraints.len());
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));

    check_rows(&certification, None);

    // Preserve the spatial heights while collapsing both XY displacements. The
    // cleared equality is still zero, but the quotient has no denominator.
    let mut collapsed = original.clone();
    for variable in &lowered.problem.variables {
        let value = match variable.name.as_str() {
            "a1.x" => ax,
            "a1.y" => ay,
            "b1.x" => bx,
            "b1.y" => by,
            _ => continue,
        };
        collapsed.bind(variable.symbol, Real::from(value));
    }
    let rejected = certify_candidate(&analysis, &collapsed);
    assert_eq!(rejected.rows.len(), 3);
    assert!(matches!(
        rejected.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    check_rows(&rejected, Some(2));
    assert!(certify_candidate(&analysis, &original).all_satisfied());

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthRatioPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
}
