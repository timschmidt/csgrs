//! Candidate-dependent domains of oriented planar and workplane arc-line contact.

#[path = "support/sketch_contact.rs"]
mod sketch_contact;

use hypersolve::{
    SketchArcEndpoint, SketchConstraintHandle, SketchLineEndpoint, SketchSolveProblem,
    SketchTangentOrientation, certify_sketch_construction,
};

/// Place the selected point at (1, 0) and vary the tangent rise. The spatial endpoint retains its
/// workplane coordinates at a different height, including when the line projects to a point.
fn contact(projected: bool, rise: i32) -> (SketchSolveProblem, SketchConstraintHandle) {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let start = sketch.add_point2d("start", 1.into(), 0.into());
    let end = sketch.add_point2d("end", 0.into(), 1.into());
    let radius = sketch.add_distance("radius", 1.into());
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let handle = if projected {
        let origin = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let normal = sketch.add_normal3d("frame", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = sketch.add_workplane("XY", origin, normal);
        let point = sketch.add_point3d("point", 1.into(), 0.into(), 2.into());
        let tip = sketch.add_point3d("tip", 1.into(), rise.into(), 5.into());
        let line = sketch.add_line_segment3("line", point, tip);
        sketch.add_projected_arc_line_tangent3(
            "contact",
            plane,
            arc,
            SketchArcEndpoint::Start,
            line,
            SketchLineEndpoint::Start,
            SketchTangentOrientation::CounterClockwise,
        )
    } else {
        let tip = sketch.add_point2d("tip", 1.into(), rise.into());
        let line = sketch.add_line_segment2("line", start, tip);
        sketch.add_arc_line_tangent2(
            "contact",
            arc,
            SketchArcEndpoint::Start,
            line,
            SketchLineEndpoint::Start,
            SketchTangentOrientation::CounterClockwise,
        )
    };
    (sketch, handle)
}

/// Check a rebound line operand against the contact authored at rise three.
fn check_replay(projected: bool, bindings: &[(&str, i32)], expected: &[usize]) {
    let (sketch, handle) = contact(projected, 3);
    sketch_contact::check_replay(&sketch, handle, bindings, expected);
}

/// At zero tangent, perpendicularity and incidence still hold but the orientation disappears.
#[test]
fn replay_requires_a_nonzero_measured_tangent() {
    for projected in [false, true] {
        let orientation = 4 + usize::from(projected);
        check_replay(projected, &[("tip.y", 0)], &[orientation]);
        check_replay(projected, &[("tip.y", -3)], &[orientation]);
        check_replay(projected, &[("tip.y", 2)], &[]);
    }
}

/// A spatial line normal to the workplane has nonzero spatial length and no projected direction.
#[test]
fn a_regular_spatial_segment_can_have_no_tangent_in_the_workplane() {
    let (sketch, _) = contact(true, 0);
    assert_eq!(
        certify_sketch_construction(&sketch).status(),
        hypersolve::SketchConstructionCertificateStatus::ReplayRejected
    );
}

/// Squaring the radius loses its sign. Check the original radius in addition to the
/// endpoint-on-circle equation and the strict oriented-area test.
#[test]
fn replay_requires_a_positive_radius_at_the_selected_endpoint() {
    for projected in [false, true] {
        let orientation = 4 + usize::from(projected);
        check_replay(projected, &[("radius.value", -1)], &[orientation + 1]);
        check_replay(
            projected,
            &[("center.x", 1), ("radius.value", 0)],
            &[orientation, orientation + 1],
        );
    }
}

/// Project an end-to-start line into a translated YZ frame. Contact at the selected
/// arc end uses its radius and the outward radial direction independently of the other end.
#[test]
fn translated_yz_contact_measures_the_selected_end_and_inward_segment_direction() {
    let mut s = SketchSolveProblem::new();
    let center = s.add_point2d("center", 2.into(), (-1).into());
    let start = s.add_point2d("start", 2.into(), 4.into());
    let end = s.add_point2d("end", 5.into(), 3.into());
    let radius = s.add_distance("radius", 5.into());
    let arc = s.add_arc_of_circle2("arc", center, start, end, radius);
    let origin = s.add_point3d("origin", 7.into(), 11.into(), 13.into());
    let half = hyperreal::Real::new(hyperreal::Rational::fraction(1, 2).unwrap());
    let q = s.add_normal3d("frame", half.clone(), half.clone(), half.clone(), half);
    let plane = s.add_workplane("YZ", origin, q);
    // Local endpoint (5,3), radial (3,4), and clockwise direction (8,-6).
    let tip = s.add_point3d("tip", (-8).into(), 24.into(), 10.into());
    let point = s.add_point3d("point", 30.into(), 16.into(), 16.into());
    let segment = s.add_line_segment3("segment", tip, point);
    let handle = s.add_projected_arc_line_tangent3(
        "contact",
        plane,
        arc,
        SketchArcEndpoint::End,
        segment,
        SketchLineEndpoint::End,
        SketchTangentOrientation::Clockwise,
    );
    let lowered = s.lower_to_problem();
    let ctx = hypersolve::context_from_problem(&lowered.problem);
    let values: Vec<_> = s
        .residual_forms_for_constraint(handle)
        .forms
        .iter()
        .map(|form| form.residual.eval_real(ctx.bindings()).unwrap())
        .collect();
    assert_eq!(values, [0, 0, 0, 0, 0, 50, 5].map(hyperreal::Real::from));
    sketch_contact::check_replay(&s, handle, &[("origin.y", 12)], &[2]);
    sketch_contact::check_replay(&s, handle, &[("start.y", 1), ("point.x", 100)], &[]);
    sketch_contact::check_replay(&s, handle, &[("tip.y", 8), ("tip.z", 22)], &[5]);
}
