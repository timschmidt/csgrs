//! Keep unavailable report rings distinct from failed sampled geometry.

use super::{
    LineString, MultiPolygon, Polygon, arc_line_polygons, bezier_line_polygons, circle_polygon,
    multipolygon_to_shapes_scalar, polygon_from_points, polygon_to_profile, polygons_to_profile,
    rect_polygon, rounded_rect_polygon, transform_polygon,
};
use crate::{LayerMetadata, PcbRegionExt, Scalar};

/// Require exact material even when the requested view cannot be stored.
/// Selection can exclude the unavailable view before any copying.
fn missing_view(polygon: Polygon) {
    assert_eq!(
        polygon.try_bounds().unwrap(),
        Some([(-1).into(), (-1).into(), 1.into(), 1.into()])
    );
    assert_eq!(
        crate::scalar::try_compare(&polygon.try_area().unwrap(), &Scalar::pi()),
        Ok(std::cmp::Ordering::Equal)
    );
    assert!(polygon.exterior().0.is_empty());
    let report = MultiPolygon(vec![polygon.clone()]);
    assert!(
        multipolygon_to_shapes_scalar(&report, &4.into())
            .unwrap()
            .is_empty()
    );
    assert!(multipolygon_to_shapes_scalar(&report, &Scalar::zero()).is_err());
    let moved = transform_polygon(&polygon, [2., 3.], 90.);
    let region = polygon_to_profile(moved, Some(LayerMetadata { name: "pad".into() }));
    assert_eq!(
        region.try_native_bounds().unwrap(),
        Some([1.into(), 2.into(), 3.into(), 4.into()])
    );
    let error = region.try_to_multipolygon().unwrap_err();
    assert_eq!(error.operation, "report-sampling");
    assert_eq!(error.source.as_deref(), Some("pad"));
    let profiles = region.native_profiles().unwrap();
    assert_eq!(profiles.len(), 1);
    assert_eq!(profiles[0].report("pad").unwrap_err(), error);
}

/// Even the closing point cannot fit in the requested vertex count.
#[test]
fn circle_endpoint_overflow() {
    missing_view(circle_polygon([0., 0.], 1., usize::MAX));
}

/// Count arithmetic fits but the byte layout exceeds the addressable range.
#[test]
fn circle_layout_overflow() {
    missing_view(circle_polygon([0., 0.], 1., isize::MAX as usize));
}

/// Four inclusive sample ranges overflow before the closing point.
#[test]
fn rounded_corner_product_overflow() {
    missing_view(rounded_rect_polygon(
        [0., 0.],
        [2., 2.],
        1.,
        0.,
        usize::MAX / 4,
    ));
}

/// A rejected sampled stroke must fail before and after assembly.
fn rejected(strokes: Vec<Polygon>) {
    assert_eq!(strokes.len(), 1);
    assert!(
        strokes[0]
            .try_exact_region()
            .unwrap_err()
            .detail
            .contains("sampling")
    );
    assert!(strokes[0].try_area().is_err());
    let region = polygons_to_profile(strokes, None);
    assert!(region.try_is_empty().is_err());
    assert!(region.try_to_multipolygon().is_err());
}

/// Reject an unrepresentable sweep before taking even the first sample.
#[test]
fn arc_endpoint_overflow() {
    rejected(arc_line_polygons([0., 0.], [1., 0.], 90., 1., usize::MAX));
}

/// The inclusive parameter iterator itself can exceed vector capacity.
#[test]
fn cubic_layout_overflow() {
    rejected(bezier_line_polygons(
        &[[0., 0.], [1., 0.], [1., 1.], [2., 1.]],
        1.,
        usize::MAX,
    ));
}

/// No finite exterior is available even though the exact rectangle has area.
#[test]
fn missing_exterior_cannot_report_zero_area() {
    let rect = rect_polygon([f64::MAX, 0.], [f64::MAX, 2.], 0.);
    assert!(rect.try_area().is_ok());
    assert!(rect.report_area().is_err());
}

/// A missing drawing must not become a successful shape with no vertices.
#[test]
fn absent_shape_is_not_an_empty_success() {
    let rect = rect_polygon([f64::MAX, 0.], [f64::MAX, 2.], 0.);
    assert!(
        multipolygon_to_shapes_scalar(&MultiPolygon(vec![rect.clone()]), &Scalar::zero()).is_err()
    );
    assert!(
        polygon_to_profile(rect, None)
            .try_to_multipolygon()
            .is_err()
    );
}

/// A nonfinite coordinate has no dyadic lift, unlike a finite collinear traversal.
#[test]
fn invalid_and_zero_area_are_distinct() {
    let flat = polygon_from_points(vec![[0., 0.], [1., 0.], [2., 0.]]);
    assert_eq!(flat.report_area().unwrap(), 0.);
    let mut bad = flat.exterior().clone();
    bad.0[1].x = f64::NAN;
    assert!(Polygon::new(bad, vec![]).report_area().is_err());
    assert!(
        Polygon::new(LineString(vec![]), vec![])
            .report_area()
            .is_err()
    );
}

/// A second unrepresentable display must not erase a sampling failure
/// or merge two native occurrences into one projected component.
#[test]
fn mixed_missing_drawings_preserve_both_profiles() {
    let disk = circle_polygon([0., 0.], 1., usize::MAX);
    let mut invalid = circle_polygon([0., 0.], 1., 16).exterior().clone();
    invalid.0[1].y = f64::INFINITY;
    let bad = Polygon::from_shared_exact_region(disk.shared_exact_region(), invalid, vec![]);
    let region = polygons_to_profile(vec![disk, bad], None);
    assert_eq!(
        region.try_to_multipolygon().unwrap_err().operation,
        "report-sampling"
    );
    let profiles = region.native_profiles().unwrap();
    assert_eq!(profiles.len(), 2);
    assert_eq!(
        profiles[0].report("pad").unwrap_err().operation,
        "report-sampling"
    );
    assert!(
        profiles[1]
            .report("pad")
            .unwrap_err()
            .detail
            .contains("non-finite")
    );
    assert_eq!(
        crate::scalar::try_compare(&region.try_area().unwrap(), &Scalar::pi()),
        Ok(std::cmp::Ordering::Equal)
    );
}

/// Crossing the maximum count across spans is a whole-request failure.
#[test]
fn two_span_count_overflow() {
    rejected(bezier_line_polygons(
        &[
            [0., 0.],
            [1., 0.],
            [1., 1.],
            [2., 1.],
            [3., 1.],
            [3., 0.],
            [4., 0.],
        ],
        1.,
        usize::MAX / 2 + 1,
    ));
}

/// A rejected reservation cannot affect a new smaller request. No drawing
/// allocation is needed for a rectangle or for a known empty sweep.
#[test]
fn ordinary_retry_and_unused_counts() {
    rejected(arc_line_polygons([0., 0.], [1., 0.], 90., 1., usize::MAX));
    let strokes = arc_line_polygons([0., 0.], [1., 0.], 90., 1., 8);
    assert_eq!(strokes.len(), 8);
    assert!(strokes.iter().all(|p| p.try_area().is_ok()));
    assert!(arc_line_polygons([0., 0.], [1., 0.], 0., 1., usize::MAX).is_empty());
    let rect = rounded_rect_polygon([0., 0.], [2., 2.], 0., 0., usize::MAX);
    assert_eq!(rect.exterior().0.len(), 5);
    assert_eq!(rect.try_area().unwrap(), Scalar::from(4));
}

/// A triangle at the binary64 spacing limit still has an exact signed
/// area. Reverse its implicit closing edge along with the traversal.
#[test]
fn signed_dyadic_cancellation_and_reversal() {
    let x = 9_007_199_254_740_992.;
    let mut ring = polygon_from_points(vec![[x, x], [x + 2., x], [x, x + 2.]])
        .exterior()
        .clone();
    ring.0.pop();
    assert_eq!(ring.signed_area(), Ok(Scalar::from(2)));
    ring.0.reverse();
    assert_eq!(ring.signed_area(), Ok(Scalar::from(-2)));
    ring.0.push(ring.0[0]);
    assert_eq!(ring.signed_area(), Ok(Scalar::from(-2)));
    ring.0[2].y = f64::NAN;
    assert!(ring.signed_area().is_err());
    assert!(LineString::default().signed_area().is_err());
}

/// Area underflow in the display and a denied scope cannot certify zero.
#[test]
fn signed_underflow_and_retry() {
    let tiny = f64::from_bits(1);
    let polygon = polygon_from_points(vec![[0., 0.], [tiny, 0.], [tiny, tiny], [0., tiny]]);
    let side = Scalar::try_from(tiny).unwrap();
    let expected = &side * &side;
    assert_eq!(polygon.exterior().signed_area().unwrap(), expected);
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            assert!(polygon.exterior().signed_area().is_err());
            assert!(polygon.report_area().is_err());
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(polygon.exterior().signed_area().unwrap(), expected);
}

/// Reject a sweep whose radius vector overflows before evaluating its first point.
#[test]
fn finite_arc_with_overflowing_intermediates() {
    rejected(arc_line_polygons(
        [-f64::MAX, 0.],
        [f64::MAX, 0.],
        90.,
        1.,
        4,
    ));
}

/// An overflowing control difference on the second span invalidates
/// the four successful strokes from the first span as well.
#[test]
fn failed_second_cubic_does_not_return_first_span() {
    rejected(bezier_line_polygons(
        &[
            [0., 0.],
            [1., 0.],
            [1., 1.],
            [2., 1.],
            [f64::MAX, 1.],
            [-f64::MAX, 0.],
            [4., 0.],
        ],
        1.,
        4,
    ));
}

/// The report conversion can overflow even when every vertex is finite.
/// A complete exact signed integral is still available in both traversals.
#[test]
fn signed_display_overflow_is_unavailable() {
    let polygon = rect_polygon([0., 0.], [f64::MAX, 4.], 0.);
    let area = Scalar::try_from(f64::MAX).unwrap() * Scalar::from(4);
    assert_eq!(polygon.exterior().signed_area().unwrap(), area);
    assert!(polygon.report_area().is_err());
    let mut reverse = polygon.exterior().clone();
    reverse.0.reverse();
    assert_eq!(reverse.signed_area().unwrap(), -area);
}

/// A missing sample array cannot erase native arcs or their Boolean identity.
#[test]
fn drawing_failure_does_not_change_native_composition() {
    let unavailable = polygon_to_profile(circle_polygon([0., 0.], 1., usize::MAX), None);
    let ordinary = polygon_to_profile(circle_polygon([0., 0.], 1., 32), None);
    assert!(unavailable.try_to_multipolygon().is_err());
    assert!(
        unavailable
            .try_xor(&ordinary)
            .unwrap()
            .try_is_empty()
            .unwrap()
    );
    assert!(ordinary.try_to_multipolygon().is_ok());
    let aggregate = super::regions_to_profile(&[&ordinary, &unavailable], None).unwrap();
    assert!(aggregate.try_to_multipolygon().is_err());
    assert_eq!(aggregate.native_profiles().unwrap().len(), 2);
    assert!(
        crate::checks::board_outline_self_intersection_readiness("edge", &aggregate).is_empty()
    );
    let diagnostics = crate::checks::layer_sanity("edge", &aggregate, None);
    assert_eq!(diagnostics.len(), 1);
    assert_eq!(diagnostics[0].check(), "geometry-uncertainty");
}

/// Preserve the failed capacity request when the sampling error is
/// attached to a named source after moving an otherwise valid circle.
#[test]
fn retained_report_cause_for_sample_reservation() {
    let disk = circle_polygon([0., 0.], 1., isize::MAX as usize);
    let moved = transform_polygon(&disk, [1., 2.], 90.);
    let drawing_error = moved.report_area().unwrap_err();
    let region = polygon_to_profile(
        moved,
        Some(LayerMetadata {
            name: "F.Cu".into(),
        }),
    );
    let error = region.try_to_multipolygon().unwrap_err();
    assert_eq!(error.cause, drawing_error.cause);
    assert_eq!(error.source.as_deref(), Some("F.Cu"));
    assert!(
        error
            .detail
            .contains(&(isize::MAX as usize + 1).to_string())
    );
    assert!(
        matches!(error.cause, Some(crate::PcbGeometryCause::Reservation(_))),
        "{error:?}"
    );
}

/// The native triangle and traversal survive two placements while the
/// original drawing retains the vertex, coordinate and range failure.
#[test]
fn retained_report_cause_for_source_ring() {
    let x = crate::scalar::scalar("1e400");
    let local = Polygon::from_source_ring(&[
        [x.clone(), 0.into()],
        [&x + Scalar::from(2), 0.into()],
        [x, 1.into()],
    ]);
    let placed = transform_polygon(&local, [1., 0.], 90.);
    let placed = transform_polygon(&placed, [0., 2.], 90.);
    assert!(placed.source_contour().is_some());
    assert_eq!(placed.try_area().unwrap(), Scalar::one());
    let drawing_error = placed.report_area().unwrap_err();
    let profile = polygon_to_profile(
        placed,
        Some(LayerMetadata {
            name: "edge".into(),
        }),
    );
    let error = profile.try_to_multipolygon().unwrap_err();
    assert_eq!(error.cause, drawing_error.cause);
    assert_eq!(error.source.as_deref(), Some("edge"));
    assert_eq!(error.operation, "point-report-projection");
    assert!(error.detail.contains("vertex 0"));
    assert_eq!(
        error.cause,
        Some(crate::PcbGeometryCause::ReportCoordinate {
            axis: 0,
            problem: hyperreal::Problem::OutOfRange,
        })
    );
}

/// A single-ulp excursion of the fifth control gives a nonconstant
/// second cubic, even though all its evaluated chords have zero length.
#[test]
fn collapsed_samples_reject_an_incomplete_cubic_drawing() {
    let mut points = [
        [0., 0.],
        [1., 0.],
        [2., 0.],
        [3., 0.],
        [3., 0.],
        [3., 0.],
        [3., 0.],
    ];
    assert_eq!(bezier_line_polygons(&points, 0.25, 16).len(), 16);
    points[4][0] = 3_f64.next_up();
    rejected(bezier_line_polygons(&points, 0.25, 16));
}

/// The smallest nonzero sweep in degrees rounds to zero in radians.
/// This is distinct from requesting a zero sweep or supplying zero radius.
#[test]
fn collapsed_samples_reject_a_nonzero_arc() {
    rejected(arc_line_polygons(
        [0., 0.],
        [1., 0.],
        f64::from_bits(1),
        1.,
        16,
    ));
}
