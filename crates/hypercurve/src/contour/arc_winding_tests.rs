//! Check circular winding against the supporting disk and the closing
//! chord. An unavailable chart must block a crossing and allow retry.

use super::*;
use crate::storage::with_refused_workspace;
use crate::test_support::{assert_storage_blocker, point as p};
use crate::{
    CircularArc2, CurveOperation2, CurvePoint2, CurveRegion2, LineSeg2, RegionPointLocation,
};

/// Follow the directed arc, closing distinct endpoints with a straight
/// chord. Coincident endpoints select a single full turn.
fn circular_segment(start: Point2, end: Point2, clockwise: bool) -> Contour2 {
    let arc =
        CircularArc2::try_from_center(start.clone(), end.clone(), p(0, 0), clockwise).unwrap();
    let mut segments = vec![Segment2::Arc(arc)];
    if start != end {
        segments.push(Segment2::Line(LineSeg2::try_new(end, start).unwrap()));
    }
    Contour2::try_new(segments).unwrap()
}

/// In the disk x²+y² ≤ 25, the major segment from (3,4) to (4,3)
/// occupies x+y ≤ 7. At (4,−2) both inequalities are strict. The
/// middle chart parameter left more than π for the second crossing
/// test and formerly gave zero winding. Include the split itself and
/// reverse traversal without changing the filled set.
#[test]
fn antipode_preserves_major_segment() {
    use ContourPointLocation::*;
    let points = [p(4, -2), p(-3, -4), p(3, 4), p(4, 3), p(4, 4)];
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for clockwise in [false, true] {
            let (start, end) = if clockwise {
                (p(4, 3), p(3, 4))
            } else {
                (p(3, 4), p(4, 3))
            };
            let contour = circular_segment(start, end, clockwise);
            crate::evaluate_under(ctx.predicate_policy(), || {
                let expected = if clockwise { -1 } else { 1 };
                assert_eq!(contour.winding_number(&points[0]), Ok(expected));
                assert_eq!(contour.classify_point(&points[0]), Ok(Inside));
                assert_eq!(
                    contour.classify_points(&points).unwrap(),
                    [Inside, Boundary, Boundary, Boundary, Outside].map(Ok)
                );
                let region =
                    CurveRegion2::try_from_native_material_contours(vec![contour.clone()]).unwrap();
                let queries = points.each_ref().map(|p| CurvePoint2::from(p.clone()));
                use RegionPointLocation as R;
                assert_eq!(region.classify_point(&queries[0]), Ok(R::Inside));
                assert_eq!(
                    region.classify_points(&queries).unwrap(),
                    [R::Inside, R::Boundary, R::Boundary, R::Boundary, R::Outside]
                );
            })
            .certified()
            .unwrap();
        }
    }
}

/// Test all integer grid points off the supporting circle and chord
/// line in seven radius-five fixtures. The material lies on the left
/// of the directed closing chord within the disk. Include the 270°
/// case and sweeps that leave a very short complementary arc.
#[test]
fn major_segment_grid() {
    for (a, b, c, d) in [
        (5, 0, 4, -3),
        (4, 3, 5, 0),
        (3, 4, 4, 3),
        (0, 5, 3, 4),
        (-5, 0, -4, 3),
        (0, -5, -3, -4),
        (5, 0, 0, -5),
    ] {
        for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let contour = circular_segment(p(a, b), p(c, d), false);
            crate::evaluate_under(ctx.predicate_policy(), || {
                for x in -5..=5 {
                    for y in -5..=5 {
                        let radius = x * x + y * y;
                        let side = (a - c) * (y - d) - (b - d) * (x - c);
                        if radius == 25 || side == 0 {
                            continue;
                        }
                        let winding = i32::from(radius < 25 && side > 0);
                        assert_eq!(
                            contour.winding_number(&p(x, y)),
                            Ok(winding),
                            "{a},{b} to {c},{d} at {x},{y}"
                        );
                    }
                }
            })
            .certified()
            .unwrap();
        }
    }
}

/// Refuse both chart buffers on a fresh 270° or 360° arc. The center
/// is inside each contour. A local chart refusal belongs to its own
/// point in the prepared batch. A later exterior point needs no chart.
#[test]
fn circular_winding_requires_chart_storage() {
    let center = p(0, 0);
    let points = [center.clone(), p(3, 0)];
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (end, count) in [(p(0, -2), 4), (p(2, 0), 5)] {
            for slots in [count, count - 1] {
                let fresh = || circular_segment(p(2, 0), end.clone(), false);
                crate::evaluate_under(ctx.predicate_policy(), || {
                    let operation = CurveOperation2::Classification;
                    let ring = fresh();
                    let wind = || ring.winding_number(&center);
                    assert_storage_blocker(with_refused_workspace(slots, 0, wind), operation);
                    assert_eq!(wind(), Ok(1));
                    let ring = fresh();
                    let locate = || ring.classify_point(&center);
                    assert_storage_blocker(with_refused_workspace(slots, 0, locate), operation);
                    assert_eq!(locate(), Ok(ContourPointLocation::Inside));
                    let ring = fresh();
                    let batch = || ring.classify_points(&points);
                    let blocked = with_refused_workspace(slots, 0, batch).unwrap();
                    assert_eq!(blocked.len(), 2);
                    assert_storage_blocker(blocked[0].clone(), operation);
                    assert_eq!(blocked[1], Ok(ContourPointLocation::Outside));
                    assert_eq!(
                        batch().unwrap(),
                        [
                            Ok(ContourPointLocation::Inside),
                            Ok(ContourPointLocation::Outside)
                        ]
                    );
                })
                .certified()
                .unwrap();
            }
        }
    }
}
