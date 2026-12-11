//! Replay inclusive lower and upper bounds for a projected supporting-line distance.
#![no_main]

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, SketchResidualFormKind, SketchResidualFormsStatus,
    SketchResidualStrategy, SketchSolveProblem, certify_candidate, context_from_problem,
};
use libfuzzer_sys::fuzz_target;

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
use sketch_replay::{check_rows, coordinate};

fuzz_target!(|data: &[u8]| {
    if data.len() < 16 {
        return;
    }
    let lx = coordinate(data, 0);
    let ly = coordinate(data, 2);
    let lz = coordinate(data, 4);
    let length = coordinate(data, 6).abs() + 1;
    let distance = coordinate(data, 8).abs();
    let slack = coordinate(data, 10).abs();
    let point_z_offset = coordinate(data, 12);
    let line_z_offset = coordinate(data, 14);
    let lower = (distance - slack).max(0);
    let upper = distance + slack;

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
    let line_start =
        sketch.add_point3d("line start", Real::from(lx), Real::from(ly), Real::from(lz));
    let line_end = sketch.add_point3d(
        "line end",
        Real::from(lx + length),
        Real::from(ly),
        Real::from(lz + line_z_offset),
    );
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let point = sketch.add_point3d(
        "point",
        Real::from(lx + length / 2),
        Real::from(ly + distance),
        Real::from(lz + point_z_offset),
    );
    let handle = sketch.add_projected_point_line_distance_range(
        "projected point-line clearance window",
        workplane,
        point,
        line,
        Some(Real::from(lower)),
        Some(Real::from(upper)),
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
        Some(SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance)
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
    check_rows(&certification, None);

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::BoundedSquaredProjectedPointLineDistancePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
});
