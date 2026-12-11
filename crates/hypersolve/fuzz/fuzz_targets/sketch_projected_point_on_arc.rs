//! Check quarter-circle membership after XY projection at an independent workplane origin and query height.
#![no_main]

use hyperreal::Real;
use hypersolve::{
    SketchArcPointSweep, SketchResidualFormKind, SketchResidualFormsStatus, SketchResidualStrategy,
    SketchSolveProblem, certify_candidate, context_from_problem,
};
use libfuzzer_sys::fuzz_target;

#[path = "support/sketch_replay.rs"]
mod sketch_replay;
use sketch_replay::{check_rows, coordinate};

fuzz_target!(|data: &[u8]| {
    if data.len() < 14 {
        return;
    }
    let ox = coordinate(data, 0);
    let oy = coordinate(data, 2);
    let oz = coordinate(data, 4);
    let cx = coordinate(data, 6);
    let cy = coordinate(data, 8);
    let normal_offset = coordinate(data, 10);
    let radius = coordinate(data, 12).unsigned_abs().clamp(1, 32) as i64;

    // The original minimum-length input selects the closed start endpoint.
    let site = data.get(14).copied().unwrap_or(0) % 4;
    let (px, py) = match site {
        0 => (cx + radius, cy),
        1 => (cx, cy + radius),
        2 => (cx - radius, cy),
        _ => (cx, cy),
    };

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
    let radius_entity = sketch.add_distance("radius", Real::from(radius));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius_entity);
    let point = sketch.add_point3d(
        "point",
        Real::from(ox + px),
        Real::from(oy + py),
        Real::from(oz + normal_offset),
    );
    let handle = sketch.add_projected_point_on_arc3(
        "projected point on arc",
        workplane,
        point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 9);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(
        lowered.rows[1..].iter().all(|row| {
            row.strategy == Some(SketchResidualStrategy::ProjectedPointArcIncidence)
        })
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert_eq!(certification.rows.len(), lowered.problem.constraints.len());
    if site == 2 {
        // The antipode lies on the circle but fails both the end half-plane and the angular bound.
        assert!(certification.rows[6].status.is_certified_violation());
        assert!(certification.rows[7].status.is_certified_violation());
        assert_eq!(
            certification.certified_satisfied_rows,
            certification.rows.len() - 2
        );
    } else {
        // Only the radius equation excludes the center. Both endpoints pass every row.
        check_rows(&certification, (site == 3).then_some(3));
    }

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedArcIncidenceSweepBranchPredicate
    );
    assert_eq!(
        forms.forms[6].kind,
        SketchResidualFormKind::ProjectedArcIncidencePointBranchPredicate
    );
    assert_eq!(forms.forms.len(), 9);
    assert_eq!(
        forms.forms[7].kind,
        SketchResidualFormKind::ProjectedArcIncidencePointBranchPredicate
    );
    assert_eq!(
        forms.forms[8].kind,
        SketchResidualFormKind::PositiveArcRadius
    );
});
