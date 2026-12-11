//! Value-only helpers for integration fixtures using the 512-bit predicate policy.
//! Each successful query drops its certainty receipt. Tests that check certainty
//! call the kernel directly. Query callbacks can run before a later failure.

#![allow(dead_code)]

use hypermesh::clip::{ClipResult, clip_polygon};
use hypermesh::{
    Aabb, Classification, ConvexPolygon, ExactBvh, ExactPointBvh, HypermeshResult, MeshContext,
    MeshOutcome, Plane, Point3, PredicatePolicy, TriangleMeshRef,
};

/// Permit the approximate terminal in shared mesh fixtures.
pub const APPROXIMATE_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Extract a completed value, preserving the operation error and discarding its receipt.
fn value<T>(result: HypermeshResult<MeshOutcome<T>>) -> HypermeshResult<T> {
    result.map(MeshOutcome::into_value)
}

/// Construct a fixture triangle with the supplied source labels or panic on construction failure.
pub fn approximate_convex_triangle(
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    mesh_index: isize,
    polygon_index: isize,
) -> ConvexPolygon {
    value(hypermesh::convex_triangle(
        &APPROXIMATE_CONTEXT,
        p0,
        p1,
        p2,
        mesh_index,
        polygon_index,
    ))
    .expect("approximate-policy triangle fixture must be nondegenerate")
}

/// Construct a fixture quad from its coplanar vertices in winding order, panicking on failure.
pub fn approximate_convex_quad(
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    p3: &Point3,
    mesh_index: isize,
    polygon_index: isize,
) -> ConvexPolygon {
    value(hypermesh::convex_quad(
        &APPROXIMATE_CONTEXT,
        p0,
        p1,
        p2,
        p3,
        mesh_index,
        polygon_index,
    ))
    .expect("approximate-policy quad fixture must be nondegenerate")
}

/// Prepare the polygon soup from indexed meshes under the shared policy.
pub fn approximate_polygon_soup(
    meshes: &[TriangleMeshRef<'_>],
) -> HypermeshResult<hypermesh::PolygonSoup> {
    value(hypermesh::polygon_soup(&APPROXIMATE_CONTEXT, meshes))
}

/// Classify the plane expression at the given point.
pub fn approximate_classify_point(
    point: &Point3,
    plane: &Plane,
) -> HypermeshResult<Classification> {
    value(hypermesh::classify_point(
        &APPROXIMATE_CONTEXT,
        point,
        plane,
    ))
}

/// Compute the pair intersection using the supplied index for the second polygon.
pub fn approximate_intersect_polygons(
    polygon: &ConvexPolygon,
    other: &ConvexPolygon,
    other_polygon_idx: usize,
) -> HypermeshResult<hypermesh::PairwiseIntersection> {
    value(hypermesh::intersect_polygons(
        &APPROXIMATE_CONTEXT,
        polygon,
        other,
        other_polygon_idx,
    ))
}

/// Split a fixture polygon against the oriented plane and return its clipping outcome.
pub fn approximate_clip_polygon(
    polygon: &ConvexPolygon,
    split_plane: &Plane,
) -> HypermeshResult<ClipResult> {
    value(clip_polygon(&APPROXIMATE_CONTEXT, polygon, split_plane))
}

/// Check closed bounding-box overlap, including touching extrema.
pub fn approximate_bounds_overlap(
    left: &hypermesh::ApproxBounds,
    right: &hypermesh::ApproxBounds,
) -> HypermeshResult<bool> {
    value(hypermesh::bvh::bounds_overlap(
        &APPROXIMATE_CONTEXT,
        left,
        right,
    ))
}

/// Check inclusion of the point along all three closed coordinate intervals.
pub fn approximate_aabb_contains_point(bounds: &Aabb, point: &Point3) -> HypermeshResult<bool> {
    value(bounds.contains_point(&APPROXIMATE_CONTEXT, point))
}

/// Run the polygon validity predicates under the fixture policy.
pub fn approximate_polygon_is_valid(polygon: &ConvexPolygon) -> HypermeshResult<bool> {
    value(polygon.is_valid(&APPROXIMATE_CONTEXT))
}

/// Require successful closed convex surface certification under the fixture policy.
pub fn approximate_certify_convex_mesh(mesh: TriangleMeshRef<'_>) -> HypermeshResult<()> {
    value(hypermesh::certify_convex_mesh(&APPROXIMATE_CONTEXT, mesh))
}

/// Build the polygon bounds hierarchy for subsequent broad-phase queries.
pub fn approximate_exact_bvh_build(polygons: &[ConvexPolygon]) -> HypermeshResult<ExactBvh> {
    value(ExactBvh::build(&APPROXIMATE_CONTEXT, polygons))
}

/// Visit candidate polygon index pairs whose primitive boxes overlap.
pub fn approximate_exact_bvh_intersect_pairs<F>(
    left: &ExactBvh,
    right: &ExactBvh,
    callback: F,
) -> HypermeshResult<()>
where
    F: FnMut(usize, usize),
{
    value(left.intersect_pairs(&APPROXIMATE_CONTEXT, right, callback))
}

/// Build the spatial hierarchy for the supplied ordered point coordinates.
pub fn approximate_exact_point_bvh_build(points: &[Point3]) -> HypermeshResult<ExactPointBvh> {
    value(ExactPointBvh::build(&APPROXIMATE_CONTEXT, points))
}

/// Visit indices strictly on the positive side of the plane in the supplied equal-length point slice.
pub fn approximate_query_positive_halfspace<F>(
    bvh: &ExactPointBvh,
    points: &[Point3],
    plane: &Plane,
    callback: F,
) -> HypermeshResult<()>
where
    F: FnMut(usize),
{
    value(bvh.query_positive_halfspace(&APPROXIMATE_CONTEXT, points, plane, callback))
}

/// Visit indices with positive orient3 sign for the ordered triple in the supplied equal-length point slice.
pub fn approximate_query_positive_oriented_plane<F>(
    bvh: &ExactPointBvh,
    points: &[Point3],
    a: &Point3,
    b: &Point3,
    c: &Point3,
    callback: F,
) -> HypermeshResult<()>
where
    F: FnMut(usize),
{
    value(bvh.query_positive_oriented_plane(&APPROXIMATE_CONTEXT, points, a, b, c, callback))
}

/// Visit indices with negative orient3 sign for the ordered triple in the supplied equal-length point slice.
pub fn approximate_query_negative_oriented_plane<F>(
    bvh: &ExactPointBvh,
    points: &[Point3],
    a: &Point3,
    b: &Point3,
    c: &Point3,
    callback: F,
) -> HypermeshResult<()>
where
    F: FnMut(usize),
{
    value(bvh.query_negative_oriented_plane(&APPROXIMATE_CONTEXT, points, a, b, c, callback))
}
