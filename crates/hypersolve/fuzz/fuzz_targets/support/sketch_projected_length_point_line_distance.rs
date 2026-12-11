//! Compare a horizontal projected segment and an independently positioned query with equal offset.
//! The measured segment may have zero projected length. The horizontal support always has length two.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Compare a horizontal projected segment and an independently positioned query with equal offset.
/// The measured segment may have zero projected length. The horizontal support always has length two.
pub(super) fn check(data: &[u8; 14]) {
    let x0 = coordinate(data, 0);
    let y0 = coordinate(data, 2);
    let length = coordinate(data, 4).abs();
    let z0 = coordinate(data, 6);
    let z1 = coordinate(data, 8);
    let z2 = coordinate(data, 10);
    let z3 = coordinate(data, 12);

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
    let len0 = sketch.add_point3d("len0", Real::from(x0), Real::from(y0 + 7), Real::from(z0));
    let len1 = sketch.add_point3d(
        "len1",
        Real::from(x0 + length),
        Real::from(y0 + 7),
        Real::from(z1),
    );
    let point = sketch.add_point3d(
        "point",
        Real::from(x0),
        Real::from(y0 + length),
        Real::from(z2),
    );
    let dist0 = sketch.add_point3d("dist0", Real::from(x0 - 1), Real::from(y0), Real::from(z3));
    let dist1 = sketch.add_point3d("dist1", Real::from(x0 + 1), Real::from(y0), Real::from(-z3));
    let length_line = sketch.add_line_segment3("length_line", len0, len1);
    let distance_line = sketch.add_line_segment3("distance_line", dist0, dist1);
    let handle = sketch.add_projected_equal_length_point_line_distance3(
        "projected length equals point-line distance",
        workplane,
        length_line,
        point,
        distance_line,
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
        Some(SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance)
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
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthPointLineDistancePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
}
