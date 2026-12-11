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
