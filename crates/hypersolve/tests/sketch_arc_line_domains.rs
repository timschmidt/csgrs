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
        certify_sketch_construction(&sketch).status,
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
