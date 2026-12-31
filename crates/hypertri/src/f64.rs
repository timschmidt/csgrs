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
//!
//! Each adapter rejects nonfinite sites before reserving
//! one exact point table. A refused table returns [`crate::Error::ReservationFailed`]
//! with its original cause. CDT takes ownership of the lifted sites.
//! Decoding a finite input can still allocate integer digits and shared
//! scalar storage. Refusal there can abort the process before a table
//! error can be returned. Subsequent arithmetic and triangulation have
//! no total work or memory budget.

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
    validate_f64_vertices(vertices)?;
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
    crate::cdt::delaunay_inner(context, lift_vertices(points)?.into())
}

/// Triangulate finite `f64` points with the BRIO-style batch schedule after
/// exact dyadic lifting. See [`crate::cdt::delaunay_spatial`] for tie behavior.
#[cfg(feature = "cdt")]
pub fn delaunay_spatial(
    context: &TriangulationContext,
    points: &[[f64; 2]],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    validate_f64_vertices(points)?;
    crate::cdt::delaunay_spatial_inner(context, lift_vertices(points)?.into())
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
    crate::cdt::validate_constraints(points.len(), constraints)?;
    crate::cdt::constrained_delaunay_inner(context, lift_vertices(points)?.into(), constraints)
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
/// Reserve before decoding the prechecked sites in source order. A failed
/// reservation or conversion publishes no partial point table.
fn lift_vertices(vertices: &[[f64; 2]]) -> Result<Vec<ExactPoint>> {
    let mut points = crate::polygon::polygon_buffer(vertices.len(), "lift binary64 sites")?;
    for &[x, y] in vertices {
        points.push(Point2::new(lift_real(x)?, lift_real(y)?));
    }
    Ok(points)
}

#[cfg(any(feature = "earcut", feature = "cdt"))]
/// Decode one binary64 value, mapping a failed conversion to the boundary input error.
fn lift_real(value: f64) -> Result<Real> {
    Real::try_from(value).map_err(|_| Error::InvalidInput {
        reason: "f64 coordinates must be finite",
    })
}

#[cfg(all(test, feature = "earcut"))]
/// Admission of runtime coordinates through the polygon adapter and scalar decoder.
mod tests {
    use super::*;

    /// Permit terminal decisions for the finite-input adapter fixtures.
    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    /// Both policies must return a certified triangulation of the square.
    /// Either diagonal is admissible, with each input corner used.
    #[test]
    fn f64_earcut_accepts_plain_runtime_points() {
        let vertices = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let result = earcut(&TriangulationContext::new(policy), &vertices, &[]).unwrap();
            assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
            assert_eq!(result.value.len(), 6);
            let mut triangles = Vec::from(result.value.as_chunks::<3>().0);
            for face in &mut triangles {
                face.sort_unstable();
            }
            triangles.sort_unstable();
            assert!(triangles == [[0, 1, 2], [0, 2, 3]] || triangles == [[0, 1, 3], [1, 2, 3]]);
        }
    }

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

/// Verify the retained dyadic values independently of a float round trip.
/// The smallest subnormal and the largest finite value need wide integers.
/// The two signed zeros denote the same mathematical coordinate.
#[cfg(all(test, any(feature = "cdt", feature = "earcut")))]
#[test]
fn lift_preserves_extreme_dyadics_and_order() {
    use crate::Rational;
    let points = lift_vertices(&[[0.1, -0.0], [f64::from_bits(1), f64::MAX], [0.0, -0.1]]).unwrap();
    let tenth = Rational::fraction(3602879701896397, 36028797018963968).unwrap();
    let tiny = Rational::new(2).powi((-1074).into()).unwrap();
    let huge = Rational::new((1_i64 << 53) - 1) * Rational::new(2).powi(971.into()).unwrap();
    assert_eq!(
        points,
        [
            Point2::new(Real::from(tenth.clone()), Real::zero()),
            Point2::new(Real::from(tiny), Real::from(huge)),
            Point2::new(Real::zero(), Real::from(-tenth))
        ]
    );
    assert_ne!(points[0].x, Real::from(Rational::fraction(1, 10).unwrap()));
}
