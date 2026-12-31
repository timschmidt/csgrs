//! Check both closed endpoints of a translated quarter circle, its antipode and its center.

use hyperreal::Real;
use hypersolve::{
    SketchArcPointSweep, SketchResidualFormKind, SketchResidualFormsStatus, SketchResidualStrategy,
    SketchSolveProblem, certify_candidate, context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Check both closed endpoints of a translated quarter circle, its antipode and its center.
pub(super) fn check((data, tail): (&[u8; 6], &[u8])) {
    let cx = coordinate(data, 0);
    let cy = coordinate(data, 2);
    let radius = coordinate(data, 4).unsigned_abs().clamp(1, 32) as i64;

    // The original minimum-length input selects the closed start endpoint.
    let site = tail.first().copied().unwrap_or(0) % 4;
    let (px, py) = match site {
        0 => (cx + radius, cy),
        1 => (cx, cy + radius),
        2 => (cx - radius, cy),
        _ => (cx, cy),
    };

    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", Real::from(cx), Real::from(cy));
    let start = sketch.add_point2d("start", Real::from(cx + radius), Real::from(cy));
    let end = sketch.add_point2d("end", Real::from(cx), Real::from(cy + radius));
    let radius_entity = sketch.add_distance("radius", Real::from(radius));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius_entity);
    let point = sketch.add_point2d("point", Real::from(px), Real::from(py));
    let handle = sketch.add_point_on_arc2(
        "point on arc",
        point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );

    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 8);
    assert!(
        lowered
            .rows
            .iter()
            .all(|row| { row.strategy == Some(SketchResidualStrategy::PointArcIncidence) })
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    // The antipode fails the end half-plane and angular bound. Only
    // the radius equation excludes the center. Both endpoints pass.
    check_rows(
        &certification,
        8,
        match site {
            2 => &[5, 6],
            3 => &[2],
            _ => &[],
        },
    );

    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ArcIncidenceSweepBranchPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ArcIncidencePointBranchPredicate
    );
    assert_eq!(forms.forms.len(), 8);
    assert_eq!(
        forms.forms[6].kind,
        SketchResidualFormKind::ArcIncidencePointBranchPredicate
    );
    assert_eq!(
        forms.forms[7].kind,
        SketchResidualFormKind::PositiveArcRadius
    );
}
