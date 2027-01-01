//! Plane and triangle queries with retained Cartesian and projective inputs.
//! Construction and every query must succeed with a certified receipt.
//! A refusal, weaker certainty or incorrect witness panics.

use crate::distance_benchmark::p3;
use hyperlattice::HomogeneousPoint3;
use hypermesh::{
    Classification, ConvexPolygon, MeshCertainty, MeshContext, MeshOutcome, PairwiseIntersection,
    Plane, Real, convex_triangle, intersect_polygons,
};

/// Embed an xy-plane query with unit homogeneous weight.
fn query(x: i64, y: i64) -> HomogeneousPoint3 {
    HomogeneousPoint3::new(x.into(), y.into(), Real::zero(), Real::one())
}

/// Require a certified operation before comparing its value. Panics if
/// the operation consumed an approximate terminal. Check construction
/// and each subsequent query separately because receipts are local.
pub fn certified<T>(outcome: MeshOutcome<T>) -> T {
    assert_eq!(
        outcome.certainty,
        MeshCertainty::Certified,
        "uncertified mesh benchmark"
    );
    outcome.value
}

/// Use a counterclockwise triangle in the z = 0 plane as polygon zero.
fn base(context: &MeshContext) -> ConvexPolygon {
    certified(convex_triangle(context, &p3(0, 0, 0), &p3(13, 2, 0), &p3(3, 17, 0), 0, 0).unwrap())
}

/// Require exact incidence of (4,4,0) on the retained support.
pub fn plane_point_classification(context: MeshContext) -> impl Fn() -> Classification {
    let plane = Plane::from_points(&p3(0, 0, 0), &p3(13, 2, 0), &p3(3, 17, 0));
    let q = p3(4, 4, 0);
    move || {
        let side = certified(hypermesh::classify_point(&context, &q, &plane).unwrap());
        assert_eq!(side, Classification::On);
        side
    }
}

/// The three positive oriented edge determinants place (4,4) in the closed triangle.
pub fn triangle_contains_point(context: MeshContext) -> impl Fn() -> bool {
    let (triangle, q) = (base(&context), query(4, 4));
    move || {
        let inside = certified(triangle.contains_point(&context, &q).unwrap());
        assert!(inside);
        inside
    }
}

/// The same query lies strictly inside, away from all three edges.
pub fn triangle_contains_point_strictly(context: MeshContext) -> impl Fn() -> bool {
    let (triangle, q) = (base(&context), query(4, 4));
    move || {
        let inside = certified(triangle.contains_point_strictly(&context, &q).unwrap());
        assert!(inside);
        inside
    }
}

/// At the second vertex require closed membership and reject strict membership.
pub fn triangle_boundary_point(context: MeshContext) -> impl Fn() -> bool {
    let (triangle, q) = (base(&context), query(13, 2));
    move || {
        let closed = certified(triangle.contains_point(&context, &q).unwrap());
        let strict = certified(triangle.contains_point_strictly(&context, &q).unwrap());
        assert!(closed && !strict);
        closed && !strict
    }
}

/// The vertical edge crosses z = 0 at (4,4,0). The opposite vertex (9,4,0)
/// also lies inside the base. Check the whole segment in either traversal.
pub fn triangle_triangle_intersection(context: MeshContext) -> impl Fn() -> PairwiseIntersection {
    let a = base(&context);
    let b = certified(
        convex_triangle(&context, &p3(4, 4, -7), &p3(4, 4, 7), &p3(9, 4, 0), 0, 1).unwrap(),
    );
    let (start, end) = (p3(4, 4, 0), p3(9, 4, 0));
    move || {
        let hit = certified(intersect_polygons(&context, &a, &b, 1).unwrap());
        let PairwiseIntersection::NonCoplanarSegment(segment) = &hit else {
            panic!("expected transverse segment")
        };
        assert_eq!(segment.other_polygon_idx, 1);
        assert!(
            (segment.v0 == start && segment.v1 == end)
                || (segment.v0 == end && segment.v1 == start)
        );
        hit
    }
}

#[cfg(test)]
/// Check certified completion independently of terminal permissions.
mod tests {
    use super::*;
    use hypermesh::PredicatePolicy;

    #[test]
    /// Each policy must deliver the same exact answers.
    fn mesh_witnesses() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let context = MeshContext::new(policy);
            plane_point_classification(context)();
            triangle_contains_point(context)();
            triangle_contains_point_strictly(context)();
            triangle_boundary_point(context)();
            triangle_triangle_intersection(context)();
        }
    }

    #[test]
    #[should_panic(expected = "uncertified mesh benchmark")]
    /// A plausible Boolean cannot stand in for a certified predicate.
    fn terminal_receipt() {
        certified(MeshOutcome {
            value: true,
            certainty: MeshCertainty::Approximate512Consumed,
        });
    }
}
