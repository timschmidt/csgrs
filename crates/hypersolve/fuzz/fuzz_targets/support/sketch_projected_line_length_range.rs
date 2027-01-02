//! Bound the projected length of an inclined spatial segment on a translated
//! XY plane. Vary slack down to zero and clip the lower length at zero.

use hyperreal::Real;
use hypersolve::{SketchResidualFormKind as Form, SketchResidualStrategy, SketchSolveProblem};

use super::{sketch_range::check_window, sketch_replay::coordinate};

/// Check both bound labels and signed residuals for a nonzero projected length.
/// All squared differences fit in a signed 64-bit integer.
pub(super) fn check(data: &[u8; 14]) {
    let lx = coordinate(data, 0);
    let ly = coordinate(data, 2);
    let lz = coordinate(data, 4);
    let length = coordinate(data, 6).abs() + 1;
    let slack = coordinate(data, 8).abs();
    let lower = (length - slack).max(0);
    let upper = length + slack;
    let line_z_offset = coordinate(data, 10);
    let origin_z = coordinate(data, 12);

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", Real::from(0), Real::from(0), Real::from(origin_z));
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
    let handle = sketch.add_projected_line_length_range3(
        "projected line length window",
        workplane,
        line,
        Some(Real::from(lower)),
        Some(Real::from(upper)),
    );

    check_window(
        &sketch,
        handle,
        SketchResidualStrategy::BoundedSquaredProjectedLineLength,
        [
            Form::SquaredProjectedLineLengthLowerBound,
            Form::SquaredProjectedLineLengthUpperBound,
        ],
        length,
        [lower, upper],
        None,
    );
}
