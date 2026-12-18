//! Binary64 input adapters for the exact-coordinate triangulators.
//!
//! With `f64-interop`, enable `earcut` for `f64::earcut` or `cdt` for
//! `f64::delaunay`, `f64::delaunay_spatial` and `f64::constrained_delaunay`.
//! Both sets can coexist. Without either algorithm this module is empty.
//!
//! Finite inputs enter as their exact binary values. For example, `0.1_f64`
//! differs from the rational `1/10`. Use an exact ratio with the native point
//! APIs when the decimal value is authoritative. NaNs and infinities fail
//! validation. The supplied context governs all subsequent predicates.

#[cfg(feature = "cdt")]
use crate::cdt::{ConstrainedTriangulation, DelaunayTriangulation};
#[cfg(any(feature = "earcut", feature = "cdt"))]
use crate::context::{TriangulationContext, TriangulationOutcome};
#[cfg(any(feature = "earcut", feature = "cdt"))]
use crate::error::{Error, Result};
#[cfg(feature = "cdt")]
use crate::types::Constraint;
#[cfg(feature = "earcut")]
use crate::types::TriangleIndices;
#[cfg(any(feature = "earcut", feature = "cdt"))]
use crate::types::{ExactPoint, Point2, Real};

/// Triangulate finite `f64` polygon input after exact dyadic lifting.
///
/// `hyperreal::Real::try_from(f64)` decodes IEEE-754 values as exact dyadic
/// rationals. This boundary therefore preserves the caller's finite binary
/// input exactly. Ring layout, empty exteriors, hole admission and certainty
/// follow [`crate::earcut()`]. Output indices address the caller's vertices.
#[cfg(feature = "earcut")]
pub fn earcut(
    context: &TriangulationContext,
    vertices: &[[f64; 2]],
    hole_indices: &[usize],
) -> Result<TriangulationOutcome<TriangleIndices>> {
    crate::earcut::triangulate(context, &lift_vertices(vertices)?, hole_indices)
}

/// Lift finite sites in input order and call [`crate::cdt::delaunay`].
/// Duplicate sites and undecided geometric comparisons propagate as errors.
#[cfg(feature = "cdt")]
pub fn delaunay(
    context: &TriangulationContext,
    points: &[[f64; 2]],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    validate_f64_vertices(points)?;
    let exact = lift_vertices(points)?;
    crate::cdt::delaunay(context, &exact)
}

/// Triangulate finite `f64` points with the BRIO-style batch schedule after
/// exact dyadic lifting. See [`crate::cdt::delaunay_spatial`] for tie behavior.
#[cfg(feature = "cdt")]
pub fn delaunay_spatial(
    context: &TriangulationContext,
    points: &[[f64; 2]],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    validate_f64_vertices(points)?;
    let exact = lift_vertices(points)?;
    crate::cdt::delaunay_spatial(context, &exact)
}

/// Check finiteness and constraint endpoint indices before lifting the sites.
/// [`crate::cdt::constrained_delaunay`] can append exact intersections of
/// crossing constraints. Output indices refer to the returned point table.
#[cfg(feature = "cdt")]
pub fn constrained_delaunay(
    context: &TriangulationContext,
    points: &[[f64; 2]],
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<ConstrainedTriangulation>> {
    validate_f64_vertices(points)?;
    validate_constraints(points.len(), constraints)?;
    let exact = lift_vertices(points)?;
    crate::cdt::constrained_delaunay(context, &exact, constraints)
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Require both components of every site to be finite before allocating exact points.
fn validate_f64_vertices(vertices: &[[f64; 2]]) -> Result<()> {
    for point in vertices {
        if !point[0].is_finite() || !point[1].is_finite() {
            return Err(Error::InvalidInput {
                reason: "f64 coordinates must be finite",
            });
        }
    }

    Ok(())
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Lift each validated coordinate in source order, retaining the index space for constraints.
fn lift_vertices(vertices: &[[f64; 2]]) -> Result<Vec<ExactPoint>> {
    validate_f64_vertices(vertices)?;
    vertices
        .iter()
        .map(|point| Ok(Point2::new(lift_real(point[0])?, lift_real(point[1])?)))
        .collect()
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Decode one binary64 value, mapping a failed conversion to the boundary input error.
fn lift_real(value: f64) -> Result<Real> {
    Real::try_from(value).map_err(|_| Error::InvalidInput {
        reason: "f64 coordinates must be finite",
    })
}

#[cfg(feature = "cdt")]
/// Require distinct, in-range endpoint indices. Geometric incidence is decided after lifting.
fn validate_constraints(point_count: usize, constraints: &[Constraint]) -> Result<()> {
    for constraint in constraints {
        if constraint.from >= point_count || constraint.to >= point_count {
            return Err(Error::InvalidInput {
                reason: "constraint index out of bounds",
            });
        }
        if constraint.from == constraint.to {
            return Err(Error::InvalidInput {
                reason: "constraint endpoints must differ",
            });
        }
    }

    Ok(())
}

#[cfg(all(test, feature = "earcut"))]
/// Admission of runtime coordinates through the polygon adapter and scalar decoder.
mod tests {
    use super::*;

    /// Permit terminal decisions for the finite-input adapter fixtures.
    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    #[cfg(feature = "earcut")]
    /// A unit square contributes six indices through the binary64 entry point.
    #[test]
    fn f64_earcut_accepts_plain_runtime_points() {
        let vertices = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

        let triangles = earcut(&APPROX, &vertices, &[]).unwrap().value;

        assert_eq!(triangles.len(), 6);
    }

    #[cfg(feature = "earcut")]
    /// Reject a nonfinite polygon vertex before invoking geometric predicates.
    #[test]
    fn f64_rejects_nan() {
        let vertices = [[0.0, 0.0], [f64::NAN, 0.0], [1.0, 1.0]];

        let error = earcut(&APPROX, &vertices, &[]).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "f64 coordinates must be finite"
            }
        );
    }

    /// The scalar decoder itself reports the same input failure for NaN.
    #[test]
    fn direct_scalar_lift_maps_nonfinite_conversion_errors() {
        assert_eq!(
            lift_real(f64::NAN).unwrap_err(),
            Error::InvalidInput {
                reason: "f64 coordinates must be finite"
            }
        );
    }
}
