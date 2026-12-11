//! Test assertions for storage failures and fixtures for the 512-bit terminal policy.
//! Call the production entry points directly when a test needs a certainty receipt.

use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult};
use crate::geometry::{Classification, Plane};
use crate::mesh::{PolygonSoup, TriangleMeshRef};
use crate::polygon::ConvexPolygon;
use crate::{Point3, PredicatePolicy};

/// A native refusal must be distinguishable from geometric and count failures.
pub(crate) fn assert_refusal<T>(result: HypermeshResult<T>, expected: &str) {
    let Err(error) = result else {
        panic!("expected refusal at {expected}")
    };
    assert!(
        matches!(&error, HypermeshError::ReservationFailed { operation, .. } if *operation == expected),
        "{error}"
    );
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
}

/// Shared policy for geometry-only approximate-policy fixtures.
pub(crate) const APPROXIMATE_CONTEXT: MeshContext =
    MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Start an independent decision receipt with the shared policy.
pub(crate) fn approximate_decisions() -> DecisionContext {
    DecisionContext::new(&APPROXIMATE_CONTEXT)
}

/// Discard a successful fixture receipt and preserve an error unchanged.
fn value<T>(result: HypermeshResult<MeshOutcome<T>>) -> HypermeshResult<T> {
    result.map(MeshOutcome::into_value)
}

/// Build an authored triangle carrying the supplied mesh and polygon labels. Panics on constructor failure.
pub(crate) fn approximate_convex_triangle(
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    mesh_index: isize,
    polygon_index: isize,
) -> ConvexPolygon {
    value(crate::convex_triangle(
        &APPROXIMATE_CONTEXT,
        p0,
        p1,
        p2,
        mesh_index,
        polygon_index,
    ))
    .expect("approximate-policy triangle fixture must be nondegenerate")
}

/// Convert indexed triangle inputs to a soup, propagating validation and predicate errors.
pub(crate) fn approximate_polygon_soup(
    meshes: &[TriangleMeshRef<'_>],
) -> HypermeshResult<PolygonSoup> {
    value(crate::polygon_soup(&APPROXIMATE_CONTEXT, meshes))
}

/// Return the affine plane sign, including a policy-authorized terminal sign.
pub(crate) fn approximate_classify_point(
    point: &Point3,
    plane: &Plane,
) -> HypermeshResult<Classification> {
    value(crate::classify_point(&APPROXIMATE_CONTEXT, point, plane))
}

/// Construct the mesh hull or propagate the geometry or predicate failure.
pub(crate) fn approximate_convex_hull(points: &[Point3]) -> HypermeshResult<crate::TriangleMesh> {
    value(crate::convex_hull(&APPROXIMATE_CONTEXT, points))
}
