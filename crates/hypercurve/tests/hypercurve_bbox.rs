//! Exact axis-aligned boxes for native segments, curve strings and filled regions.
//! Check the bounds together with the geometric decisions that consume them.

/// Shared policy scopes and certainty assertions for geometric operations.
mod support;
use hypercurve::{
    Aabb2, BulgeVertex2, CircularArc2, Classification, Contour2, CurveRegion2, CurveString2,
    LineSeg2, Point2, PredicatePolicy, Real, Segment2,
};
use support::IntoCertified;

/// Lift an integer without rounding for a coordinate or straight-edge bulge.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a Cartesian point from exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Construct the nondegenerate oriented segment between the two fixture points.
fn line(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> LineSeg2 {
    LineSeg2::try_new(p(start_x, start_y), p(end_x, end_y)).unwrap()
}

/// Wrap the oriented line for a piecewise curve-string fixture.
fn line_segment(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> Segment2 {
    Segment2::Line(line(start_x, start_y, end_x, end_y))
}

/// Run the region and intersection queries with strict predicate decisions.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Compare both stored corners with independent exact coordinates.
fn assert_bbox(bbox: &Aabb2, min: Point2, max: Point2) {
    assert_eq!(bbox.min(), &min);
    assert_eq!(bbox.max(), &max);
}

/// Reversing either coordinate interval invalidates an otherwise ordered box.
#[test]
fn aabb_ordering_classifier_rejects_reversed_unchecked_box() {
    let valid = Aabb2::new_unchecked(p(0, -1), p(2, 3));
    let reversed_x = Aabb2::new_unchecked(p(2, -1), p(0, 3));
    let reversed_y = Aabb2::new_unchecked(p(0, 3), p(2, -1));

    assert_eq!(valid.has_valid_ordering(), Classification::Decided(true));
    assert_eq!(
        reversed_x.has_valid_ordering(),
        Classification::Decided(false)
    );
    assert_eq!(
        reversed_y.has_valid_ordering(),
        Classification::Decided(false)
    );
}

/// If the candidate extends x but its y order is undecided, retain both original
/// corners. A subsequent point with decidable coordinates can extend the box.
#[test]
fn undecided_second_axis_preserves_both_corners() {
    let original = Aabb2::new_unchecked(p(0, 0), p(1, 1));
    let mut bounds = original.clone();
    let point = Point2::new(s(2), support::terminally_unresolved_zero());
    assert_eq!(
        bounds.include_point(&point),
        Classification::Uncertain(hypercurve::UncertaintyReason::Ordering)
    );
    assert_eq!(bounds, original);
    assert_eq!(bounds.include_point(&p(2, 0)), Classification::Decided(()));
    assert_bbox(&bounds, p(0, 0), p(2, 1));
}

/// The descending x-coordinate and ascending y-coordinate supply opposite extrema.
#[test]
fn line_aabb_sorts_reversed_endpoint_coordinates() {
    let Classification::Decided(bbox) = Aabb2::from_line(&line(5, -2, -1, 3)) else {
        panic!("line bbox should be decided");
    };

    assert_bbox(&bbox, p(-1, -2), p(5, 3));
}

/// Changing traversal between antipodes selects the upper or lower semicircle.
#[test]
fn semicircle_aabb_includes_only_swept_cardinal_extreme() {
    let ccw_top = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap();
    let Classification::Decided(top_box) = Aabb2::from_arc(&ccw_top).unwrap() else {
        panic!("ccw semicircle bbox should be decided");
    };
    assert_bbox(&top_box, p(-5, 0), p(5, 5));

    let clockwise_bottom = CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), true).unwrap();
    let Classification::Decided(bottom_box) = Aabb2::from_arc(&clockwise_bottom).unwrap() else {
        panic!("clockwise semicircle bbox should be decided");
    };
    assert_bbox(&bottom_box, p(-5, -5), p(5, 0));
}

/// The two axis endpoints bound the first-quadrant arc of radius five.
#[test]
fn quarter_arc_aabb_uses_endpoint_extrema_when_no_cardinal_point_is_internal() {
    let arc = CircularArc2::try_from_center(p(5, 0), p(0, 5), p(0, 0), false).unwrap();
    let Classification::Decided(bbox) = Aabb2::from_arc(&arc).unwrap() else {
        panic!("quarter arc bbox should be decided");
    };

    assert_bbox(&bbox, p(0, 0), p(5, 5));
}

/// Common edges and single corners give overlap for closed boxes. A positive gap separates them.
#[test]
fn aabb_overlap_is_inclusive_at_edge_and_corner_contacts() {
    let Classification::Decided(first) = Aabb2::from_line(&line(0, 0, 2, 2)) else {
        panic!("first line bbox should be decided");
    };
    let Classification::Decided(edge_touching) = Aabb2::from_line(&line(2, -1, 4, 1)) else {
        panic!("edge-touching line bbox should be decided");
    };
    let Classification::Decided(corner_touching) = Aabb2::from_line(&line(2, 2, 4, 4)) else {
        panic!("corner-touching line bbox should be decided");
    };
    let Classification::Decided(disjoint) = Aabb2::from_line(&line(3, 3, 4, 4)) else {
        panic!("disjoint line bbox should be decided");
    };

    assert_eq!(
        crate::support::under_outcome_classification(&policy(), || first.overlaps(&edge_touching))
            .into_certified(),
        Classification::Decided(true)
    );
    assert_eq!(
        crate::support::under_outcome_classification(&policy(), || first
            .overlaps(&corner_touching))
        .into_certified(),
        Classification::Decided(true)
    );
    assert_eq!(
        crate::support::under_outcome_classification(&policy(), || first.overlaps(&disjoint))
            .into_certified(),
        Classification::Decided(false)
    );
}

/// Only the corner intersection returns a point. The edge intersection has positive length.
#[test]
fn singleton_box_intersection_requires_zero_extent_on_both_axes() {
    let first = Aabb2::new_unchecked(p(0, 0), p(2, 2));
    let corner = Aabb2::new_unchecked(p(2, 2), p(4, 4));
    let edge = Aabb2::new_unchecked(p(2, 1), p(4, 3));
    let disjoint = Aabb2::new_unchecked(p(3, 3), p(4, 4));

    assert_eq!(
        first.singleton_intersection(&corner),
        Classification::Decided(Some(p(2, 2)))
    );
    assert_eq!(
        first.singleton_intersection(&edge),
        Classification::Decided(None)
    );
    assert_eq!(
        first.singleton_intersection(&disjoint),
        Classification::Decided(None)
    );
}

/// Interior vertices supply the rightmost extent of this three-segment open path.
#[test]
fn curve_string_aabb_unions_segment_boxes() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 4, 0),
        line_segment(4, 0, 4, 3),
        line_segment(4, 3, -2, 3),
    ])
    .unwrap();
    let Classification::Decided(bbox) = Aabb2::from_curve_string(&curve).unwrap() else {
        panic!("curve string bbox should be decided");
    };

    assert_bbox(&bbox, p(-2, 0), p(4, 3));
}

/// A disjoint subtractive contour contributes neither material nor bounds. Check a point on its edge and one in its interior.
#[test]
fn region_aabb_ignores_holes_outside_material() {
    let material = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(0, 0), s(0)),
        BulgeVertex2::new(p(10, 0), s(0)),
        BulgeVertex2::new(p(10, 10), s(0)),
        BulgeVertex2::new(p(0, 10), s(0)),
    ])
    .unwrap();
    let hole = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(20, 2), s(0)),
        BulgeVertex2::new(p(24, 2), s(0)),
        BulgeVertex2::new(p(24, 6), s(0)),
        BulgeVertex2::new(p(20, 6), s(0)),
    ])
    .unwrap();
    let region = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_contours(vec![material], vec![hole])
    })
    .unwrap()
    .into_certified();

    let bbox = crate::support::under(&policy(), || region.bounds())
        .unwrap()
        .into_certified()
        .expect("a nonempty region has bounds");
    assert_bbox(&bbox, p(0, 0), p(10, 10));
    for point in [p(20, 4), p(22, 4)] {
        assert_eq!(
            crate::support::under(&policy(), || region.classify_point(&point.clone().into()))
                .unwrap()
                .into_certified(),
            hypercurve::RegionPointLocation::Outside
        );
    }
}

/// The canonical empty region returns a successful absent bound.
#[test]
fn empty_region_has_no_aabb() {
    assert_eq!(
        crate::support::under(&policy(), || CurveRegion2::empty().bounds())
            .unwrap()
            .into_certified(),
        None
    );
}

/// After box pruning, the middle segments cross at (3, 0), halfway along each directed segment.
#[test]
fn curve_string_intersection_broad_phase_keeps_real_hits() {
    let first = CurveString2::try_new(vec![
        line_segment(0, 0, 2, 0),
        line_segment(2, 0, 4, 0),
        line_segment(4, 0, 6, 0),
    ])
    .unwrap();
    let second = CurveString2::try_new(vec![
        line_segment(1, 2, 3, 2),
        line_segment(3, 2, 3, -2),
        line_segment(3, -2, 5, -2),
    ])
    .unwrap();

    let intersections = crate::support::under(&policy(), || first.intersect_curve_string(&second))
        .unwrap()
        .into_certified();

    assert_eq!(intersections.len(), 1);
    assert_eq!(intersections[0].a_segment_index, 1);
    assert_eq!(intersections[0].b_segment_index, 1);
    let half = (s(1) / s(2)).unwrap();
    assert_eq!(
        intersections[0].relation,
        hypercurve::SegmentIntersection::LineLine(hypercurve::LineLineIntersection::Point {
            point: p(3, 0),
            a_param: half.clone(),
            b_param: half,
            kind: hypercurve::IntersectionKind::Crossing,
        })
    );
}

/// The end before an unchecked gap and the final end of an open contour can
/// each be the unique extremum of the supplied segments.
#[test]
fn unchecked_line_bounds_include_every_unmatched_endpoint() {
    let curve =
        CurveString2::new_unchecked(vec![line_segment(0, 0, 9, 4), line_segment(1, 1, 2, -6)]);
    let contour = Contour2::new_unchecked(curve.clone(), hypercurve::FillRule::NonZero);
    for bounds in [
        Aabb2::from_curve_string(&curve),
        Aabb2::from_contour(&contour),
    ] {
        let Classification::Decided(bounds) = bounds.unwrap() else {
            panic!("integer endpoints must have decidable bounds");
        };
        assert_bbox(&bounds, p(0, -6), p(9, 4));
    }
}
