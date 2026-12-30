//! Compact boundary of a single positive-width native line stroke.

use super::*;

/// Construct the two exact parallel sides and butt or semicircular caps of
/// one line. Traverse the right side first to keep material on the left.
/// The caller has proved distinct endpoints, positive half-width, connectivity
/// and valid corner style. Square caps take the general path.
/// A refused edge or contour vector blocks the line offset before promotion.
/// Later contour validation and region construction retain their own errors.
/// A butt rectangle can certify its oriented topology directly outside
/// preview when the retained policy does not select approximate arithmetic.
pub(super) fn native_line_stroke(
    line: &LineSeg2,
    half_width: &Real,
    cap: OffsetCap,
    policy: &CurveContext,
) -> ExactCurveResult<CurveRegion2> {
    let error = |cause| curve_region_edit_error(CurveOperation2::Offset, cause);
    let left = line.offset_left(half_width.clone()).map_err(error)?;
    let right = line.offset_left(-half_width.clone()).map_err(error)?;
    let cap_edge = |start: Point2, end: Point2, center: &Point2| match cap {
        OffsetCap::Butt => LineSeg2::try_new(start, end)
            .map(Segment2::Line)
            .map_err(error),
        OffsetCap::Round => {
            // The two parallels are displaced by opposite radius vectors of
            // length half_width. Their endpoints are antipodal about this
            // authored endpoint; traversing right-to-left closes a CCW cap.
            Ok(Segment2::Arc(
                CircularArc2::new_with_certified_radius_and_sweep(
                    start,
                    end,
                    center.clone(),
                    half_width * half_width,
                    false,
                    crate::arc_bezier::ArcSweepKind::Semicircle,
                )
                .map_err(error)?,
            ))
        }
        OffsetCap::Square => unreachable!("single-line square caps use the general stroke path"),
    };
    let end_cap = cap_edge(right.end().clone(), left.end().clone(), line.end())?;
    let start_cap = cap_edge(left.start().clone(), right.start().clone(), line.start())?;
    let mut edges = ExactCurveError::decided_for(
        CurveOperation2::Offset,
        CurveFamily2::Line,
        storage::workspace(4),
    )?;
    edges.extend([
        Segment2::Line(right),
        end_cap,
        Segment2::Line(left.reversed()),
        start_cap,
    ]);
    let contour = Contour2::try_new(edges).map_err(error)?;
    let material = ExactCurveError::decided_for(
        CurveOperation2::Offset,
        CurveFamily2::Line,
        storage::singleton(contour),
    )?;
    let mut region = CurveRegion2::try_from_native_contours_raw(material, vec![], policy)?;
    if cap == OffsetCap::Butt
        && !policy.is_edge_preview()
        && !policy.retained_object_policy().selects_approximate_512()
    {
        // In the directed orthonormal frame of the source, the four
        // vertices are (0,-h), (length,-h), (length,h), (0,h).
        // Both dimensions are strictly positive. The single traversal is
        // simple and counterclockwise, so no intersection or winding
        // selection can change it. Keep the four original source indices.
        region = region
            .with_regularized_filled_left_topology(policy)
            .map_err(error)?;
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "curve-region-stroke",
            "butt-rectangle-certificate",
        );
    }
    region.finish_construction(policy)
}

/// Refuse each boundary vector on both direct cap paths. A later attempt
/// on the same length-five segment must recover the full rectangle or capsule.
#[test]
fn native_line_stroke_retries_boundary_storage() {
    use crate::{
        PredicatePolicy, evaluate_under, storage::refuse_workspace_for,
        test_support::assert_storage_blocker,
    };
    let line = LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(3, 4)).unwrap();
    let path = CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for cap in [OffsetCap::Butt, OffsetCap::Round] {
            let stroke = || {
                evaluate_under(policy, || {
                    CurveRegion2::stroke_path(&path, Real::one(), &OffsetCornerStyle2::Round, cap)
                })
                .certified()
                .unwrap()
            };
            for result in [
                refuse_workspace_for::<Segment2, _>(4, stroke),
                refuse_workspace_for::<Contour2, _>(1, stroke),
            ] {
                assert_eq!(
                    result.as_ref().unwrap_err().family(),
                    Some(CurveFamily2::Line)
                );
                assert_storage_blocker(result, CurveOperation2::Offset);
            }
            let region = stroke().unwrap();
            assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
            let expected = if cap == OffsetCap::Round {
                Real::from(10) + Real::pi()
            } else {
                Real::from(10)
            };
            assert_eq!(
                hyperlimit::compare_reals(
                    &region.filled_area().unwrap().unwrap(),
                    &expected,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }
}
