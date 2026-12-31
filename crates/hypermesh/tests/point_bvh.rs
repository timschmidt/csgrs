//! Regression tests for source and policy binding of point hierarchy bounds.

#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use hyperlimit::PredicatePolicy;
use hypermesh::{ExactPointBvh, HypermeshError, MeshCertainty, MeshContext, Plane, Point3, Real};
use test_uncertainty::terminal_zero;

/// Build an exact integer point for which plane signs can be read from coordinates.
fn point(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Moving a point across x=0 changes all three query answers, even in the
/// original allocation. Boundary points are excluded on both oriented sides.
#[test]
fn point_queries_follow_current_coordinates() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let a = point(0, 0, 0);
    let b = point(0, 1, 0);
    let c = point(0, 0, 1);
    let plane = Plane::axis_aligned(0, Real::zero());
    for original in [1, -1] {
        let mut points = [point(original, 0, 0)];
        let tree = ExactPointBvh::build(&context, &points).unwrap().value;
        for x in [-original, 0, original] {
            points[0] = point(x, 0, 0);
            for query in 0..3 {
                let mut hits = Vec::new();
                let collect = |index| hits.push(index);
                let (outcome, expected) = match query {
                    0 => (
                        tree.query_positive_halfspace(&context, &points, &plane, collect),
                        x > 0,
                    ),
                    1 => (
                        tree.query_positive_oriented_plane(&context, &points, &a, &b, &c, collect),
                        x < 0,
                    ),
                    _ => (
                        tree.query_negative_oriented_plane(&context, &points, &a, &b, &c, collect),
                        x > 0,
                    ),
                };
                assert_eq!(outcome.unwrap().certainty, MeshCertainty::Certified);
                assert_eq!(
                    hits,
                    if expected { vec![0] } else { vec![] },
                    "x={x}, query={query}"
                );
            }
        }
    }
}

/// Bounds selected by a terminal x comparison qualify a later pruning result.
/// A strict query can still prove the y signs directly from the two points.
#[test]
fn point_queries_respect_build_certainty() {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let points = [
        point(0, 2, 0),
        Point3::new(terminal_zero(Real::zero()), 3.into(), 0.into()),
    ];
    let built = ExactPointBvh::build(&approx, &points).unwrap();
    assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
    let y = Plane::axis_aligned(1, Real::zero());
    for (context, expected) in [
        (approx, MeshCertainty::Approximate512Consumed),
        (strict, MeshCertainty::Certified),
    ] {
        let mut hits = Vec::new();
        let result = built
            .value
            .query_positive_halfspace(&context, &points, &y, |index| hits.push(index))
            .unwrap();
        assert_eq!(result.certainty, expected);
        hits.sort_unstable();
        assert_eq!(hits, [0, 1]);
    }
    let x = Plane::axis_aligned(0, Real::zero());
    assert!(matches!(
        built
            .value
            .query_positive_halfspace(&strict, &points, &x, |_| ()),
        Err(HypermeshError::PredicateUndecided { .. })
    ));

    // A replacement point set has no dependency on the approximate extrema.
    let replacement = [point(1, 2, 0), point(0, 3, 0)];
    let mut hits = Vec::new();
    let fresh = built
        .value
        .query_positive_halfspace(&approx, &replacement, &x, |i| hits.push(i))
        .unwrap();
    assert_eq!(fresh.certainty, MeshCertainty::Certified);
    assert_eq!(hits, [0]);
}

/// Rebuilding is optional for reordered coordinates. Cloning the hierarchy
/// preserves its original snapshot after the caller drops the input.
#[test]
fn reordered_points_and_owned_snapshot_keep_their_indices() {
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let plane = Plane::axis_aligned(0, Real::zero());
    let mut points: Vec<_> = (-10..=10).map(|x| point(x, 0, 0)).collect();
    let tree = ExactPointBvh::build(&context, &points).unwrap().value;
    assert!(tree.node_count() > 1);
    points.reverse();
    let collect = |tree: &ExactPointBvh, points: &[Point3]| {
        let mut hits = Vec::new();
        let result = tree
            .query_positive_halfspace(&context, points, &plane, |i| hits.push(i))
            .unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        hits.sort_unstable();
        hits
    };
    assert_eq!(collect(&tree, &points), (0..10).collect::<Vec<_>>());
    let cloned = tree.clone();
    drop((tree, points));
    assert_eq!(
        collect(&cloned, cloned.points()),
        (11..21).collect::<Vec<_>>()
    );
    let empty = ExactPointBvh::default();
    assert!(empty.is_empty());
    assert!(collect(&empty, empty.points()).is_empty());
    assert!(matches!(
        cloned.query_positive_halfspace(&context, &[], &plane, |_| panic!("unexpected callback")),
        Err(HypermeshError::PointCountMismatch {
            expected: 21,
            actual: 0
        })
    ));
}

/// A terminal zero in the normal can exchange the maximizing and
/// minimizing corners. The two affine values are exactly -1 and 1.
#[test]
fn terminal_normal_cannot_prune_a_certified_hit() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let wide = Real::from(2).powi_i64(2101).unwrap();
    let tiny = Real::from(2).powi_i64(-2100).unwrap();
    let points = [Point3::new(wide, 0.into(), 0.into()), Point3::origin()];
    let tree = ExactPointBvh::build(&strict, &points).unwrap().value;
    for invert in [false, true] {
        let normal = terminal_zero(Real::zero()) - &tiny;
        let plane = Plane::from_coefficients(normal, 0.into(), 0.into(), 1.into());
        let plane = if invert { plane.inverted() } else { plane };
        let expected = usize::from(!invert);
        for (step, context) in [approximate, strict, approximate].into_iter().enumerate() {
            let mut hits = Vec::new();
            let result = tree
                .query_positive_halfspace(&context, tree.points(), &plane, |i| hits.push(i))
                .unwrap();
            assert_eq!(hits, [expected]);
            for (i, p) in points.iter().enumerate() {
                let sign = hypermesh::classify_point(&strict, p, &plane).unwrap();
                assert_eq!(sign.certainty, MeshCertainty::Certified);
                assert_eq!(sign.value.is_positive(), i == expected);
            }
            if step == 0 {
                assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
            }
            if context == strict {
                assert_eq!(result.certainty, MeshCertainty::Certified);
            }
        }
    }
}

/// Approximate comparisons can leave both box extrema at the origin.
/// Multiplication by a power of two separates the point signs exactly.
#[test]
fn terminal_extrema_cannot_hide_points_from_the_query() {
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let tiny = terminal_zero(Real::zero()) + Real::from(2).powi_i64(-2100).unwrap();
    let points = [Point3::origin(), Point3::new(tiny, 0.into(), 0.into())];
    let built = ExactPointBvh::build(&approximate, &points).unwrap();
    assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
    let wide = Real::from(2).powi_i64(2101).unwrap();
    let plane = Plane::from_coefficients(wide, 0.into(), 0.into(), (-1).into());
    for (context, certainty) in [
        (approximate, MeshCertainty::Approximate512Consumed),
        (strict, MeshCertainty::Certified),
    ] {
        for (plane, expected) in [(&plane, 1), (&plane.inverted(), 0)] {
            let mut hits = Vec::new();
            let answer = built
                .value
                .query_positive_halfspace(&context, &points, plane, |i| hits.push(i))
                .unwrap();
            assert_eq!(hits, [expected]);
            assert_eq!(answer.certainty, certainty);
        }
    }
}

/// A terminal comparison can lose a positive x extremum at the root.
/// Use the determinant in both directions and check the complete index
/// sets after crossing a partition, including repeated x coordinates.
#[test]
fn both_orientations_scan_past_a_terminal_root_extent() {
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let tiny = terminal_zero(Real::zero()) + Real::from(2).powi_i64(-2100).unwrap();
    let points: Vec<_> = (0..20)
        .map(|i| {
            Point3::new(
                if i % 2 == 0 {
                    Real::zero()
                } else {
                    tiny.clone()
                },
                0.into(),
                i.into(),
            )
        })
        .collect();
    let built = ExactPointBvh::build(&approximate, &points).unwrap();
    assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
    assert!(built.value.node_count() > 1);
    // Cross-product plane 2^2101 x - y - 1, opposite to orient3.
    let a = point(0, -1, 0);
    let b = Point3::new(
        1.into(),
        Real::from(2).powi_i64(2101).unwrap() - Real::one(),
        0.into(),
    );
    let c = point(0, -1, 1);
    for (context, certainty) in [
        (approximate, MeshCertainty::Approximate512Consumed),
        (strict, MeshCertainty::Certified),
    ] {
        let tree = &built.value;
        for parity in 0..2 {
            let mut hits = Vec::new();
            let collect = |i| hits.push(i);
            let result = if parity == 0 {
                tree.query_positive_oriented_plane(&context, tree.points(), &a, &b, &c, collect)
            } else {
                tree.query_negative_oriented_plane(&context, tree.points(), &a, &b, &c, collect)
            }
            .unwrap();
            assert_eq!(result.certainty, certainty);
            hits.sort_unstable();
            assert_eq!(hits, (parity..20).step_by(2).collect::<Vec<_>>());
        }
    }
}
