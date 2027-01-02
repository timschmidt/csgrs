//! Generate an inclusive window around |Δx|, with arbitrary normal displacement
//! and a lower bound clipped at zero. Zero slack exercises both equalities.

use hyperreal::Real;
use hypersolve::{SketchResidualFormKind as Form, SketchResidualStrategy, SketchSolveProblem};

use super::{sketch_range::check_window, sketch_replay::coordinate};

/// Check each raw bound on the projected point pair and its normalized replay sign.
/// Only the X coordinates differ in the workplane.
pub(super) fn check(data: &[u8; 12]) {
    let ax = coordinate(data, 0);
    let ay = coordinate(data, 2);
    let az = coordinate(data, 4);
    let u = coordinate(data, 6);
    let normal_offset = coordinate(data, 8);
    let slack = coordinate(data, 10).abs();
    let distance = u.abs();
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
    let a = sketch.add_point3d("a", Real::from(ax), Real::from(ay), Real::from(az));
    let b = sketch.add_point3d(
        "b",
        Real::from(ax + u),
        Real::from(ay),
        Real::from(az + normal_offset),
    );
    let handle = sketch.add_projected_point_point_distance_range(
        "projected clearance window",
        workplane,
        a,
        b,
        Some(Real::from(lower)),
        Some(Real::from(upper)),
    );

    check_window(
        &sketch,
        handle,
        SketchResidualStrategy::BoundedSquaredProjectedDistance,
        [
            Form::SquaredProjectedDistanceLowerBound,
            Form::SquaredProjectedDistanceUpperBound,
        ],
        distance,
        [lower, upper],
        None,
    );
}
