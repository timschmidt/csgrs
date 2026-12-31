//! Exercise planar and projected supporting-line incidence on exact integer data, including
//! collapsed directions, off-line queries and operands with the wrong dimension.

use hyperreal::Real;
use hypersolve::{
    SketchGeneratedRowStatus, SketchResidualStrategy, SketchSolveProblem, certify_candidate,
    context_from_problem,
};

use super::sketch_replay::{check_rows, coordinate};

/// Offset the query along a perpendicular to the supporting direction.
/// For a zero direction this offset vanishes too. Only the direction
/// guard should fail, even with a nonzero spatial height change.
pub(super) fn check(data: &[u8; 16]) {
    let mode = data[0] % 6;
    let sx = coordinate(data, 1);
    let sy = coordinate(data, 3);
    let ux = i64::from(data[5] % 15) - 7;
    let uy = i64::from(data[6] % 15) - 7;
    let has_direction = ux != 0 || uy != 0;
    let t = i64::from(data[7] % 9) - 4;
    let off = i64::from(data[8] % 7) + 1;
    let ox = coordinate(data, 9);
    let oy = coordinate(data, 11);
    let oz = coordinate(data, 13);
    let normal_offset = i64::from(data[15]) - 128;

    let mut sketch = SketchSolveProblem::new();
    if mode < 3 {
        let start = sketch.add_point2d("start", Real::from(sx), Real::from(sy));
        let end = sketch.add_point2d("end", Real::from(sx + ux), Real::from(sy + uy));
        let line = sketch.add_line_segment2("line", start, end);
        let point = if mode == 1 {
            sketch.add_point2d(
                "off line",
                Real::from(sx + t * ux - off * uy),
                Real::from(sy + t * uy + off * ux),
            )
        } else {
            sketch.add_point2d("point", Real::from(sx + t * ux), Real::from(sy + t * uy))
        };
        if mode == 2 {
            let wrong_line = sketch.add_distance("wrong line", Real::from(off));
            sketch.add_point_on_line2("wrong line kind", point, wrong_line);
            let lowered = sketch.lower_to_problem();
            assert_eq!(lowered.problem.constraints.len(), 0);
            assert!(matches!(
                lowered.rows[0].status,
                SketchGeneratedRowStatus::WrongEntityKind { .. }
            ));
            return;
        }
        sketch.add_point_on_line2("point on line", point, line);
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 2);
        assert_eq!(
            lowered.rows[0].strategy,
            Some(SketchResidualStrategy::PointLineIncidence)
        );
        let certification = certify_candidate(
            &lowered.problem.analyze(),
            &context_from_problem(&lowered.problem),
        );
        check_rows(
            &certification,
            2,
            if !has_direction {
                &[1]
            } else if mode == 1 {
                &[0]
            } else {
                &[]
            },
        );
        return;
    }

    let origin = sketch.add_point3d("origin", Real::from(ox), Real::from(oy), Real::from(oz));
    let normal = sketch.add_normal3d(
        "normal",
        Real::from(1),
        Real::from(0),
        Real::from(0),
        Real::from(0),
    );
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let start = sketch.add_point3d(
        "start",
        Real::from(ox + sx),
        Real::from(oy + sy),
        Real::from(oz + normal_offset),
    );
    let end = sketch.add_point3d(
        "end",
        Real::from(ox + sx + ux),
        Real::from(oy + sy + uy),
        Real::from(oz - normal_offset),
    );
    let line = sketch.add_line_segment3("line", start, end);
    let point = if mode == 4 {
        sketch.add_point3d(
            "off projected line",
            Real::from(ox + sx + t * ux - off * uy),
            Real::from(oy + sy + t * uy + off * ux),
            Real::from(oz + off),
        )
    } else {
        sketch.add_point3d(
            "point",
            Real::from(ox + sx + t * ux),
            Real::from(oy + sy + t * uy),
            Real::from(oz + off),
        )
    };
    if mode == 5 {
        let wrong_line = sketch.add_point2d("wrong line", Real::from(sx), Real::from(sy));
        sketch.add_projected_point_on_line3("wrong line kind", workplane, point, wrong_line);
        let lowered = sketch.lower_to_problem();
        assert_eq!(lowered.problem.constraints.len(), 0);
        assert!(matches!(
            lowered.rows[0].status,
            SketchGeneratedRowStatus::WrongEntityKind { .. }
        ));
        return;
    }
    sketch.add_projected_point_on_line3("projected point on line", workplane, point, line);
    let lowered = sketch.lower_to_problem();
    assert_eq!(lowered.problem.constraints.len(), 3);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedPointLineIncidence)
    );
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    check_rows(
        &certification,
        3,
        if !has_direction {
            &[2]
        } else if mode == 4 {
            &[1]
        } else {
            &[]
        },
    );
}
