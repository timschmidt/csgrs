//! Compare a closed singleton against a horizontal segment before and after
//! embedding the plane at z = 0. CORE findings S1 and S3 are observations of
//! the pinned revision. The mathematical classification follows from y alone.

use exactcore_hyper_comparison::{
    lines::segment2_reported_dimension, spatial::segment3_reported_dimension,
};
use hyperlattice::{Point2, Point3};
use hyperlimit::{
    Certainty, PredicateOutcome, PredicatePolicy, Segment3Intersection, SegmentIntersection,
    classify_segment_intersection, classify_segment3_intersection,
};

/// Swapping operands leaves the intersection unchanged. A singleton at
/// (2,y) meets `[0,4]` on the x-axis exactly when y = 0, always in one point.
/// The native false positives differ by dimension and operand order.
#[test]
fn singleton_intersection_is_symmetric_in_the_plane_and_in_space() {
    for (y, planar, spatial) in [
        (0, [1, 1], [1, 1]),
        (1, [1, -1], [-1, 1]),
        (2, [1, -1], [-1, -1]),
        (3, [-1, -1], [-1, -1]),
    ] {
        let mut sites = [[0_i64, 0], [4, 0], [2, y], [2, y]];
        for (dim2, dim3) in planar.into_iter().zip(spatial) {
            let [[ax, ay], [bx, by], [cx, cy], [dx, dy]] = sites;
            let xy = [ax, ay, bx, by, cx, cy, dx, dy];
            let xyz = [ax, ay, 0, bx, by, 0, cx, cy, 0, dx, dy, 0];
            assert_eq!(segment2_reported_dimension(xy), Ok(dim2), "{xy:?}");
            assert_eq!(segment3_reported_dimension(xyz), Ok(dim3), "{xyz:?}");

            let [a, b, c, d] = sites.map(|[x, y]| Point2::new(x.into(), y.into()));
            let [e, f, g, h] = sites.map(|[x, y]| Point3::new(x.into(), y.into(), 0.into()));
            let expected2 = if y == 0 {
                SegmentIntersection::EndpointTouch
            } else {
                SegmentIntersection::Disjoint
            };
            let expected3 = if y == 0 {
                Segment3Intersection::EndpointTouch
            } else {
                Segment3Intersection::CoplanarDisjoint
            };
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let result2 = classify_segment_intersection(&a, &b, &c, &d, policy);
                let result3 = classify_segment3_intersection(&e, &f, &g, &h, policy);
                assert!(
                    matches!(
                        result2,
                        PredicateOutcome::Decided {
                            value,
                            certainty: Certainty::Exact | Certainty::Filtered,
                            ..
                        } if value == expected2
                    ),
                    "{xy:?} {result2:?}"
                );
                assert!(
                    matches!(
                        result3,
                        PredicateOutcome::Decided {
                            value,
                            certainty: Certainty::Exact | Certainty::Filtered,
                            ..
                        } if value == expected3
                    ),
                    "{xyz:?} {result3:?}"
                );
            }
            sites.rotate_left(2);
        }
    }
}
