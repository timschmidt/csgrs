//! KiCad arc reconstruction helpers.
//!
//! KiCad commonly stores arcs as start/mid/end triples. Keeping the
//! circumcircle math here lets board graphics and custom-pad primitives share
//! the same sweep convention.

use hyperlimit::{Point2, Sign, orient2};

use crate::PREDICATE_POLICY;
use crate::geometry::{RuleGeometryProvenance, SourceGridFacts, SourceUnit};

use super::ParsedPoint2;

/// Lift finite binary coordinates for the orientation test and reconstruct the
/// projected circumcircle. The signed sweep in degrees passes through `mid`.
/// Returns `None` for a failed lift, unresolved orientation, collinear points,
/// or non-finite input or output.
#[cfg(test)]
pub(super) fn arc_center_start_angle(
    start: [f64; 2],
    mid: [f64; 2],
    end: [f64; 2],
) -> Option<ProjectedArc> {
    if !all_finite(start) || !all_finite(mid) || !all_finite(end) {
        return None;
    }
    arc_center_start_angle_checked(start, mid, end, exact_arc_orientation(start, mid, end)?)
}

/// Binary64 center, start and signed sweep in degrees for the chord sampler.
type ProjectedArc = ([f64; 2], [f64; 2], f64);

/// Require a strict turn on the original triple before projecting for
/// the chord sampler. The signed sweep can exceed 180 degrees. Reject
/// projection collapse, orientation reversal and missing finite coordinates.
/// Only proved source collinearity yields `Ok(None)`.
/// This gives no bound on radius error or deviation from the source.
pub(super) fn arc_center_start_angle_source(
    start: &ParsedPoint2,
    mid: &ParsedPoint2,
    end: &ParsedPoint2,
) -> Result<Option<ProjectedArc>, crate::PcbGeometryUncertainty> {
    let invalid = |detail| crate::operations::failure("kicad-arc", None, detail);
    let orientation = exact_arc_orientation_source(start, mid, end)
        .ok_or_else(|| invalid("undecided source orientation"))?;
    if orientation == Sign::Zero {
        return Ok(None);
    }
    let a = crate::projection::report_point(&start.exact)?;
    let b = crate::projection::report_point(&mid.exact)?;
    let c = crate::projection::report_point(&end.exact)?;
    if exact_arc_orientation(a, b, c) != Some(orientation) {
        return Err(invalid("projected triple lost its source orientation"));
    }
    arc_center_start_angle_checked(a, b, c, orientation)
        .map(Some)
        .ok_or_else(|| invalid("cannot preserve the source turn in the projected arc"))
}

/// Reject a proved zero orientation and reconstruct the circumcircle in binary
/// arithmetic. Select the counterclockwise sweep if it contains the projected
/// midpoint and the complementary clockwise sweep otherwise.
fn arc_center_start_angle_checked(
    start: [f64; 2],
    mid: [f64; 2],
    end: [f64; 2],
    orientation: Sign,
) -> Option<ProjectedArc> {
    if orientation == Sign::Zero {
        return None;
    }

    let d = 2.0
        * (start[0] * (mid[1] - end[1])
            + mid[0] * (end[1] - start[1])
            + end[0] * (start[1] - mid[1]));
    if !d.is_finite() || d == 0.0 || (d > 0.) != (orientation == Sign::Positive) {
        return None;
    }

    let start_sq = start[0] * start[0] + start[1] * start[1];
    let mid_sq = mid[0] * mid[0] + mid[1] * mid[1];
    let end_sq = end[0] * end[0] + end[1] * end[1];
    let center = [
        (start_sq * (mid[1] - end[1])
            + mid_sq * (end[1] - start[1])
            + end_sq * (start[1] - mid[1]))
            / d,
        (start_sq * (end[0] - mid[0])
            + mid_sq * (start[0] - end[0])
            + end_sq * (mid[0] - start[0]))
            / d,
    ];
    if !all_finite(center) || center == start || center == mid || center == end {
        return None;
    }

    let start_angle = (start[1] - center[1]).atan2(start[0] - center[0]);
    let mid_angle = (mid[1] - center[1]).atan2(mid[0] - center[0]);
    let end_angle = (end[1] - center[1]).atan2(end[0] - center[0]);
    let ccw_delta = positive_angle_delta(start_angle, end_angle);
    let mid_delta = positive_angle_delta(start_angle, mid_angle);
    if ccw_delta == 0. || mid_delta == 0. || mid_delta == ccw_delta {
        return None;
    }
    let angle = if mid_delta < ccw_delta {
        ccw_delta.to_degrees()
    } else {
        -(std::f64::consts::TAU - ccw_delta).to_degrees()
    };

    (angle.is_finite()
        && angle != 0.0
        && angle.abs() < 360.0
        && (angle > 0.0) == (orientation == Sign::Positive))
        .then_some((center, start, angle))
}

/// Wrap the difference of two finite `atan2` angles into one counterclockwise turn in radians.
fn positive_angle_delta(start: f64, end: f64) -> f64 {
    let mut delta = end - start;
    while delta < 0.0 {
        delta += std::f64::consts::TAU;
    }
    while delta >= std::f64::consts::TAU {
        delta -= std::f64::consts::TAU;
    }
    delta
}

/// Require both projected coordinates to be finite before consuming the point.
fn all_finite(point: [f64; 2]) -> bool {
    point[0].is_finite() && point[1].is_finite()
}

/// Decide orientation after lifting each finite binary coordinate with its primitive provenance.
fn exact_arc_orientation(start: [f64; 2], mid: [f64; 2], end: [f64; 2]) -> Option<Sign> {
    let provenance = RuleGeometryProvenance::new(
        "kicad-arc-orientation",
        SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter),
    );
    let start = lift_point(start, provenance)?;
    let mid = lift_point(mid, provenance)?;
    let end = lift_point(end, provenance)?;
    orient2(&start, &mid, &end, PREDICATE_POLICY).value()
}

/// Return the strict orientation decision on the three retained coordinate pairs, if resolved.
fn exact_arc_orientation_source(
    start: &ParsedPoint2,
    mid: &ParsedPoint2,
    end: &ParsedPoint2,
) -> Option<Sign> {
    let start = exact_point(start);
    let mid = exact_point(mid);
    let end = exact_point(end);
    orient2(&start, &mid, &end, PREDICATE_POLICY).value()
}

/// Share the retained source scalars with the predicate layer.
fn exact_point(point: &ParsedPoint2) -> Point2 {
    Point2::new(point.exact[0].clone(), point.exact[1].clone())
}

/// Lift both binary coordinates through the geometry provenance, propagating a failed conversion.
fn lift_point(point: [f64; 2], provenance: RuleGeometryProvenance) -> Option<Point2> {
    Some(Point2::new(
        provenance.lift_f64(point[0])?,
        provenance.lift_f64(point[1])?,
    ))
}

/// Exercise source-coordinate degeneracy and the signed sweep delivered to the stroker.
#[cfg(test)]
mod tests {
    use super::{arc_center_start_angle, arc_center_start_angle_source};
    use crate::kicad::xy_from_child_source;
    use crate::sexp;

    /// A non-finite projected coordinate precludes constructing a circumcircle.
    #[test]
    fn arc_center_start_angle_rejects_non_finite_inputs() {
        assert!(arc_center_start_angle([f64::NAN, 0.0], [1.0, 1.0], [2.0, 0.0]).is_none());
    }

    /// A small nonzero orientation survives ingestion of decimal KiCad coordinates.
    #[test]
    fn arc_center_start_angle_source_uses_decimal_token_exactness() {
        // hyperlimit owns the orientation predicate laws; this test only checks
        // that KiCad decimal-token source facts reach that predicate boundary.
        let parsed =
            sexp::parse("(gr_arc (start 0.0 0.0) (mid 1.0 0.000000000001) (end 2.0 0.0))").unwrap();
        let start = xy_from_child_source(&parsed, "start").unwrap();
        let mid = xy_from_child_source(&parsed, "mid").unwrap();
        let end = xy_from_child_source(&parsed, "end").unwrap();

        let arc = arc_center_start_angle_source(&start, &mid, &end)
            .unwrap()
            .expect("exact source-token orientation should keep a tiny nonzero arc");

        assert!(arc.0[0].is_finite());
        assert!(arc.0[1].is_finite());
        assert!(arc.2.is_finite());
    }

    /// Reversing a major arc preserves its center and reverses the 270-degree sweep.
    #[test]
    fn source_midpoint_selects_major_sweep_in_both_directions() {
        let parsed = sexp::parse("(gr_arc (start 1 0) (mid -1 0) (end 0 -1))").unwrap();
        let start = xy_from_child_source(&parsed, "start").unwrap();
        let mid = xy_from_child_source(&parsed, "mid").unwrap();
        let end = xy_from_child_source(&parsed, "end").unwrap();
        assert_eq!(
            arc_center_start_angle_source(&start, &mid, &end),
            Ok(Some(([0.0, 0.0], [1.0, 0.0], 270.0)))
        );
        assert_eq!(
            arc_center_start_angle_source(&end, &mid, &start),
            Ok(Some(([0.0, 0.0], [0.0, -1.0], -270.0)))
        );
    }

    /// A noncollinear decimal triple can project to a line in the stroker.
    #[test]
    fn source_orientation_does_not_guarantee_a_finite_projected_circle() {
        let parsed =
            sexp::parse("(gr_arc (start 1 1) (mid 2 2.0000000000000000001) (end 3 3))").unwrap();
        let start = xy_from_child_source(&parsed, "start").unwrap();
        let mid = xy_from_child_source(&parsed, "mid").unwrap();
        let end = xy_from_child_source(&parsed, "end").unwrap();
        assert_eq!(
            super::exact_arc_orientation_source(&start, &mid, &end),
            Some(super::Sign::Negative)
        );
        assert!(arc_center_start_angle_source(&start, &mid, &end).is_err());
    }

    /// The source turn is negative. Nearest-even rounds the first two
    /// heights to the diagonal and the third above it.
    #[test]
    fn projected_triple_cannot_reverse_the_source_turn() {
        let triple=sexp::parse("(gr_arc (start 1 1.00000000000000010) (mid 2 2.00000000000000021) (end 3 3.00000000000000023))").unwrap();
        let [a, b, c] =
            ["start", "mid", "end"].map(|key| xy_from_child_source(&triple, key).unwrap());
        assert_eq!(
            super::exact_arc_orientation_source(&a, &b, &c),
            Some(super::Sign::Negative)
        );
        assert_eq!(
            super::exact_arc_orientation([1., 1.], [2., 2.], [3., 3f64.next_up()]),
            Some(super::Sign::Positive)
        );
        assert!(arc_center_start_angle_source(&a, &b, &c).is_err());
    }
}
