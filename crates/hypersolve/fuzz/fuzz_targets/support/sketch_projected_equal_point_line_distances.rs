//! Compare two projected supporting-line distances with independent spatial heights.
//! Both horizontal support lengths are positive. Independently varied heights disappear on projection.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Compare two projected supporting-line distances with independent spatial heights.
/// Both horizontal support lengths are positive. Independently varied heights disappear on projection.
pub(super) fn check(data: &[u8; 16]) {
    let x0 = coordinate(data, 0);
    let y0 = coordinate(data, 2);
    let distance = coordinate(data, 4).abs();
    let z0 = coordinate(data, 6);
    let z1 = coordinate(data, 8);
    let z2 = coordinate(data, 10);
    let z3 = coordinate(data, 12);
    let z4 = coordinate(data, 14);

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
    let a_point = sketch.add_point3d(
        "a_point",
        Real::from(x0),
        Real::from(y0 + distance),
        Real::from(z0),
    );
    let a0 = sketch.add_point3d("a0", Real::from(x0 - 3), Real::from(y0), Real::from(z1));
    let a1 = sketch.add_point3d("a1", Real::from(x0 + 3), Real::from(y0), Real::from(z2));
    let b_point = sketch.add_point3d(
        "b_point",
        Real::from(x0 + 1),
        Real::from(y0 + 17 + distance),
        Real::from(z3),
    );
    let b0 = sketch.add_point3d(
        "b0",
        Real::from(x0 - 5),
        Real::from(y0 + 17),
        Real::from(z4),
    );
    let b1 = sketch.add_point3d(
        "b1",
        Real::from(x0 + 5),
        Real::from(y0 + 17),
        Real::from(-z4),
    );
    let a_line = sketch.add_line_segment3("a_line", a0, a1);
    let b_line = sketch.add_line_segment3("b_line", b0, b1);
    let handle = sketch.add_projected_equal_point_line_distances3(
        "projected equal point-line distances",
        workplane,
        a_point,
        a_line,
        b_point,
        b_line,
    );

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedEqualPointLineDistances)
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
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

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedEqualPointLineDistancesPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
}
