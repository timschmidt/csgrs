//! Replay inclusive lower and upper bounds for a projected supporting-line distance.

use hyperreal::Real;
use hypersolve::{SketchResidualFormKind as Form, SketchResidualStrategy, SketchSolveProblem};

use super::{sketch_range::check_window, sketch_replay::coordinate};

/// Compare the raw and normalized bound residuals after clearing the positive
/// squared support length. Even the largest 16-bit inputs give magnitudes
/// at most `65536² × 32769²`, within signed 64-bit range.
pub(super) fn check(data: &[u8; 16]) {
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

    check_window(
        &sketch,
        handle,
        SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
        [
            Form::SquaredProjectedPointLineDistanceLowerBound,
            Form::SquaredProjectedPointLineDistanceUpperBound,
        ],
        distance,
        [lower, upper],
        Some(length.pow(2)),
    );
}
