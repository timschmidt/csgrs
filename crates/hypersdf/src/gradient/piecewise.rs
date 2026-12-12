//! Differentiate native piecewise fields in object coordinates. Each vector is
//! the derivative of the retained scalar, including its magnitude.

use core::cmp::Ordering;
use hyperlattice::Vector3;
use hyperlimit::{Aabb3PointLocation, Point3, PredicateOutcome, classify_point_aabb3};
use hyperreal::Real;

use super::{axis_gradient, decided, neg_vector, scale_vector, unsupported, zero_vector};
use crate::evaluation::SdfEvaluationError;
use crate::expr::SdfCoordinate;
use crate::policy::{
    CONSTRUCTION_PREDICATE_POLICY, ConstructionEvidence, compare_reals_for_construction as compare,
};
use crate::primitive::{
    closest_point_on_aabb, cylinder_residuals, face_residuals, ordered_core, rounded_aabb_domain,
};

/// A successful branch query can prove that the scalar has no derivative at
/// the point. Failed prerequisites retain their own evaluation diagnostic.
type BranchGradient = Result<Option<Vector3>, SdfEvaluationError>;

/// Attach all strict comparison receipts to a vector. A nonsmooth point has
/// no vector, and a stopped prerequisite keeps its refinement need and stage.
pub(super) fn certify(
    build: impl FnOnce(&mut ConstructionEvidence) -> BranchGradient,
) -> PredicateOutcome<Vector3> {
    let mut evidence = ConstructionEvidence::new();
    match build(&mut evidence) {
        Ok(Some(vector)) => evidence.qualify(decided(vector)),
        Ok(None) => unsupported(),
        Err(error) => error.unknown_outcome(),
    }
}

/// Use the maximal face for plain boxes and rounded-core interiors. Outside a
/// rounded core the derivative is twice the displacement from its projection.
/// On a full-dimensional core boundary the two slopes disagree. A collapsed
/// core has empty ambient interior and squared distance has derivative zero there.
pub(super) fn box_gradient(
    evidence: &mut ConstructionEvidence,
    first: &Point3,
    second: &Point3,
    radius_squared: Option<&Real>,
    point: &Point3,
) -> BranchGradient {
    if let Some(radius) = radius_squared {
        evidence.scalar_domain(rounded_aabb_domain(radius), "rounded AABB radius squared")?;
    }
    let (lo, hi) = ordered_core(evidence, first, second)?;
    if radius_squared.is_some() {
        match evidence.scalar_decision(
            classify_point_aabb3(&lo, &hi, point, CONSTRUCTION_PREDICATE_POLICY),
            "rounded AABB point location",
        )? {
            Aabb3PointLocation::Outside => {
                let closest = closest_point_on_aabb(evidence, point, &lo, &hi)?;
                return Ok(Some(scale_vector(point - &closest, &Real::from(2))));
            }
            Aabb3PointLocation::Boundary => {
                for (a, b) in [(&lo.x, &hi.x), (&lo.y, &hi.y), (&lo.z, &hi.z)] {
                    if evidence.scalar_decision(compare(a, b), "rounded AABB core width")?
                        == Ordering::Equal
                    {
                        return Ok(Some(zero_vector()));
                    }
                }
                return Ok(None);
            }
            Aabb3PointLocation::Inside => {}
        }
    }
    let faces = face_residuals(&lo, &hi, point);
    let mut best = 0;
    let mut tied = false;
    for face in 1..faces.len() {
        match evidence.scalar_decision(compare(&faces[best], &faces[face]), "AABB maximum")? {
            Ordering::Less => {
                best = face;
                tied = false;
            }
            Ordering::Equal => tied = true,
            Ordering::Greater => {}
        }
    }
    if tied {
        return Ok(None);
    }
    let mut direction = zero_vector();
    direction.0[best / 2] = Real::from(if best % 2 == 0 { -1 } else { 1 });
    Ok(Some(direction))
}

/// Index of the authored axial coordinate in a Cartesian displacement.
fn axial_index(axis: SdfCoordinate) -> usize {
    match axis {
        SdfCoordinate::X => 0,
        SdfCoordinate::Y => 1,
        SdfCoordinate::Z => 2,
    }
}

/// A strict radial maximum differentiates the transverse quadratic. A strict
/// axial maximum differentiates the signed cap away from zero. At a tie the
/// transverse and axial derivatives disagree.
pub(super) fn cylinder_gradient(
    evidence: &mut ConstructionEvidence,
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared: &Real,
    half_height: &Real,
    point: &Point3,
) -> BranchGradient {
    let (radial, axial, axial_sign) =
        cylinder_residuals(evidence, axis, center, radius_squared, half_height, point)?;
    match evidence.scalar_decision(compare(&radial, &axial), "cylinder maximum")? {
        Ordering::Greater => {
            let mut delta = point - center;
            delta.0[axial_index(axis)] = Real::zero();
            Ok(Some(scale_vector(delta, &Real::from(2))))
        }
        Ordering::Less => Ok(match axial_sign {
            Ordering::Greater => Some(axis_gradient(axis)),
            Ordering::Less => Some(neg_vector(axis_gradient(axis))),
            Ordering::Equal => None,
        }),
        Ordering::Equal => Ok(None),
    }
}

/// Twice the displacement from the nearest point on the admitted segment.
/// For axial displacement t and half-length h, twice the clamped coordinate
/// is |t+h| − |t−h|. Exact scalar absolute values keep this continuous rule
/// available even when a cap-side comparison would be undecided.
pub(super) fn capsule_gradient(
    axis: SdfCoordinate,
    center: &Point3,
    half_length: &Real,
    point: &Point3,
) -> Vector3 {
    let delta = point - center;
    let i = axial_index(axis);
    let t = &delta.0[i];
    let twice_clamped = (t + half_length).abs() - (t - half_length).abs();
    let mut gradient = scale_vector(delta, &Real::from(2));
    gradient.0[i] = &gradient.0[i] - twice_clamped;
    gradient
}
