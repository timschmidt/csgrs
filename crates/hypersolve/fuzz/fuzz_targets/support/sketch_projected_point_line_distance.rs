//! Check unsigned projected distances for horizontal supports and spatially displaced queries.
//! The query may project beyond either endpoint. Replay includes the strict support and unsigned distance guards.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Check unsigned projected distances for horizontal supports and spatially displaced queries.
/// The query may project beyond either endpoint. Replay includes the strict support and unsigned distance guards.
pub(super) fn check(data: &[u8; 16]) {
    let lx = coordinate(data, 0);
    let ly = coordinate(data, 2);
    let lz = coordinate(data, 4);
    let mut length = coordinate(data, 6).abs();
    if length == 0 {
        length = 1;
    }
    let distance = coordinate(data, 8).abs();
    let point_x_offset = coordinate(data, 10);
    let point_z_offset = coordinate(data, 12);
    let line_z_offset = coordinate(data, 14);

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
    let start = sketch.add_point3d("start", Real::from(lx), Real::from(ly), Real::from(lz));
    let end = sketch.add_point3d(
        "end",
        Real::from(lx + length),
        Real::from(ly),
        Real::from(lz + line_z_offset),
    );
    let line = sketch.add_line_segment3("line", start, end);
    let point = sketch.add_point3d(
        "point",
        Real::from(lx + point_x_offset),
        Real::from(ly + distance),
        Real::from(lz + point_z_offset),
    );
    let distance = sketch.add_distance("distance", Real::from(distance));
    let handle = sketch.add_projected_point_line_distance(
        "projected point-line",
        workplane,
        point,
        line,
        distance,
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
        Some(SketchResidualStrategy::SquaredProjectedPointLineDistance)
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
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointLineDistancePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::NonnegativePointLineDistance
    );
}
