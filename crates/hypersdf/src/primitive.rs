//! Analytic SDF primitives with retained exact geometry.
//!
//! The primitive carriers keep their authored structure instead of lowering
//! immediately into a generic scalar expression. This lets `hypersdf` replay
//! topology decisions through `hyperlimit`
//! predicates such as point-plane, point-sphere, and AABB/sphere classifiers.

use hyperlimit::{
    Aabb3PointLocation, Plane3, PlaneSide, Point3, PredicateOutcome, SpherePointLocation,
    classify_point_aabb3, classify_point_plane, classify_point_sphere3,
};
use hyperreal::Real;
use std::cmp::Ordering;

use crate::evaluation::SdfEvaluationError;
use crate::expr::SdfCoordinate;
use crate::policy::{
    CONSTRUCTION_PREDICATE_POLICY, ConstructionEvidence, FINAL_PREDICATE_POLICY,
    compare_reals_for_construction as compare_reals, compare_reals_for_final_decision,
};
use crate::status::{SdfMetricStatus, SdfPointLocation};

/// Exact-friendly primitive node.
#[derive(Clone, Debug, PartialEq)]
pub enum SdfPrimitive {
    /// Oriented half-space whose inside is the plane's `Below` side.
    Plane {
        /// Oriented normal and constant defining the plane residual.
        plane: Plane3,
    },
    /// Sphere or ball represented by center and squared radius.
    ///
    /// The squared radius keeps classification square-root-free, mirroring the
    /// exact squared-distance route used by `hyperlimit`.
    Sphere {
        /// Center used for the squared-distance residual.
        center: Point3,
        /// Squared radius, required to be nonnegative when evaluated.
        radius_squared: Real,
    },
    /// Closed axis-aligned box.
    Aabb {
        /// First of two opposite corners. Axis order may differ.
        min: Point3,
        /// Opposite corner delimiting the closed box.
        max: Point3,
    },
    /// Rounded axis-aligned box represented as an AABB dilated by a radius.
    ///
    /// The retained field is sign-equivalent and square-root-free: points
    /// outside the core AABB use squared distance to the AABB minus
    /// `radius_squared`; points on or inside the core use the AABB support
    /// value minus `radius_squared`. This preserves the boundary of the
    /// Minkowski sum without introducing a square root into topology
    /// predicates.
    RoundedAabb {
        /// First of two opposite corners of the core box.
        min: Point3,
        /// Opposite corner of the core box. Axis order may differ.
        max: Point3,
        /// Squared dilation radius.
        radius_squared: Real,
    },
    /// Finite axis-aligned cylinder.
    ///
    /// The retained sign-equivalent field is
    /// `max(radial_squared - radius_squared, abs(axis_delta) - half_height)`.
    /// This preserves the authored cylinder object and keeps classification
    /// square-root-free so topology predicates operate on retained packages.
    Cylinder {
        /// Cylinder axis.
        axis: SdfCoordinate,
        /// Center of the cylinder frame.
        center: Point3,
        /// Squared cylinder radius.
        radius_squared: Real,
        /// Half height along `axis`.
        half_height: Real,
    },
    /// Axis-aligned capsule or segment tube.
    ///
    /// The retained field is squared distance to the axis segment minus the
    /// squared radius. Like the sphere and cylinder routes, this avoids square
    /// roots in topology predicates and keeps the authored segment-tube object
    /// visible before scalar expansion.
    Capsule {
        /// Capsule segment axis.
        axis: SdfCoordinate,
        /// Center of the capsule segment.
        center: Point3,
        /// Squared capsule radius.
        radius_squared: Real,
        /// Half length of the central segment.
        half_length: Real,
    },
    /// Axis-aligned torus represented by its polynomial implicit equation.
    ///
    /// For radial squared distance `rho2`, axial delta `z`, major squared
    /// radius `R2`, and minor squared radius `r2`, the retained field is
    /// `(rho2 + z*z + R2 - r2)^2 - 4*R2*rho2`. This is the standard implicit
    /// torus equation in square-root-free form, kept as an exact object package
    /// before scalar expansion.
    Torus {
        /// Torus symmetry axis.
        axis: SdfCoordinate,
        /// Center of the torus frame.
        center: Point3,
        /// Squared major radius. Must be strictly positive.
        major_radius_squared: Real,
        /// Squared minor radius. Must be nonnegative.
        minor_radius_squared: Real,
    },
    /// Finite slab around a plane, represented as `abs(plane(point)) - half_width`.
    ///
    /// This is a sign-equivalent implicit field for the closed region between
    /// two parallel planes. The half-width is retained and validated exactly,
    /// keeping the slab as a geometric object package rather than immediately
    /// lowering it into arithmetic nodes.
    Slab {
        /// Oriented plane defining the central zero level.
        plane: Plane3,
        /// Nonnegative bound on the absolute unnormalized plane residual.
        half_width: Real,
    },
}

impl SdfPrimitive {
    /// Construct an oriented plane/half-space primitive.
    pub const fn plane(plane: Plane3) -> Self {
        Self::Plane { plane }
    }

    /// Construct a sphere primitive from center and squared radius.
    pub const fn sphere(center: Point3, radius_squared: Real) -> Self {
        Self::Sphere {
            center,
            radius_squared,
        }
    }

    /// Construct a closed axis-aligned box primitive.
    pub const fn aabb(min: Point3, max: Point3) -> Self {
        Self::Aabb { min, max }
    }

    /// Construct a rounded axis-aligned box from a core box and squared radius.
    pub const fn rounded_aabb(min: Point3, max: Point3, radius_squared: Real) -> Self {
        Self::RoundedAabb {
            min,
            max,
            radius_squared,
        }
    }

    /// Construct a finite axis-aligned cylinder.
    pub const fn cylinder(
        axis: SdfCoordinate,
        center: Point3,
        radius_squared: Real,
        half_height: Real,
    ) -> Self {
        Self::Cylinder {
            axis,
            center,
            radius_squared,
            half_height,
        }
    }

    /// Construct an axis-aligned capsule or segment tube.
    pub const fn capsule(
        axis: SdfCoordinate,
        center: Point3,
        radius_squared: Real,
        half_length: Real,
    ) -> Self {
        Self::Capsule {
            axis,
            center,
            radius_squared,
            half_length,
        }
    }

    /// Construct an axis-aligned torus from squared radii.
    pub const fn torus(
        axis: SdfCoordinate,
        center: Point3,
        major_radius_squared: Real,
        minor_radius_squared: Real,
    ) -> Self {
        Self::Torus {
            axis,
            center,
            major_radius_squared,
            minor_radius_squared,
        }
    }

    /// Construct a finite slab around an oriented plane.
    pub const fn slab(plane: Plane3, half_width: Real) -> Self {
        Self::Slab { plane, half_width }
    }

    /// Return the primitive's metric claim.
    pub const fn metric_status(&self) -> SdfMetricStatus {
        match self {
            Self::Plane { .. } => SdfMetricStatus::SignEquivalent,
            Self::Sphere { .. } => SdfMetricStatus::SignEquivalent,
            Self::Aabb { .. } => SdfMetricStatus::SignEquivalent,
            Self::RoundedAabb { .. } => SdfMetricStatus::SignEquivalent,
            Self::Cylinder { .. } => SdfMetricStatus::SignEquivalent,
            Self::Capsule { .. } => SdfMetricStatus::SignEquivalent,
            Self::Torus { .. } => SdfMetricStatus::SignEquivalent,
            Self::Slab { .. } => SdfMetricStatus::SignEquivalent,
        }
    }

    /// Compute a retained scalar or sign-equivalent value when cheap.
    ///
    /// Sphere values are squared-distance-minus-radius-squared, so they are
    /// sign-equivalent rather than metric distances. This deliberately avoids
    /// square-root construction in topology paths.
    ///
    /// This compatibility convenience discards failure diagnostics. Use
    /// [`Self::try_scalar_value`] when the cause must survive downstream use.
    pub fn scalar_value(&self, point: &Point3) -> Option<Real> {
        self.try_scalar_value(point).ok()
    }

    /// Construct a scalar value, preserving invalid domains and undecided branches.
    /// All construction predicates use the strict policy.
    pub fn try_scalar_value(&self, point: &Point3) -> Result<Real, SdfEvaluationError> {
        self.evaluate_scalar(point, &mut ConstructionEvidence::new())
    }

    /// Evaluate the native field, retaining the strict comparisons that admit
    /// its dimensions, order its bounds and select its active formula.
    pub(crate) fn evaluate_scalar(
        &self,
        point: &Point3,
        evidence: &mut ConstructionEvidence,
    ) -> Result<Real, SdfEvaluationError> {
        match self {
            Self::Plane { plane } => Ok(plane_value(plane, point)),
            Self::Sphere {
                center,
                radius_squared,
            } => {
                evidence.scalar_domain(
                    radius_squared_domain(radius_squared),
                    "sphere radius squared",
                )?;
                Ok(&squared_distance3(center, point) - radius_squared)
            }
            Self::Aabb { min, max } => {
                let (lo, hi) = ordered_core(evidence, min, max)?;
                aabb_value(evidence, &lo, &hi, point)
            }
            Self::RoundedAabb {
                min,
                max,
                radius_squared,
            } => rounded_aabb_value(evidence, min, max, radius_squared, point),
            Self::Cylinder {
                axis,
                center,
                radius_squared,
                half_height,
            } => cylinder_value(evidence, *axis, center, radius_squared, half_height, point),
            Self::Capsule {
                axis,
                center,
                radius_squared,
                half_length,
            } => capsule_value(evidence, *axis, center, radius_squared, half_length, point),
            Self::Torus {
                axis,
                center,
                major_radius_squared,
                minor_radius_squared,
            } => torus_value(
                evidence,
                *axis,
                center,
                major_radius_squared,
                minor_radius_squared,
                point,
            ),
            Self::Slab { plane, half_width } => slab_value(evidence, plane, half_width, point),
        }
    }

    /// Classify a point using Hyperlimit predicates.
    pub fn classify_point(&self, point: &Point3) -> hyperlimit::PredicateOutcome<SdfPointLocation> {
        match self {
            Self::Plane { plane } => {
                map_plane_point(classify_point_plane(point, plane, FINAL_PREDICATE_POLICY))
            }
            Self::Sphere {
                center,
                radius_squared,
            } => crate::policy::in_valid_domain(radius_squared_domain(radius_squared), || {
                map_sphere_point(classify_point_sphere3(
                    center,
                    radius_squared,
                    point,
                    FINAL_PREDICATE_POLICY,
                ))
            }),
            Self::Aabb { min, max } => map_aabb_point(classify_point_aabb3(
                min,
                max,
                point,
                FINAL_PREDICATE_POLICY,
            )),
            Self::RoundedAabb { .. }
            | Self::Cylinder { .. }
            | Self::Capsule { .. }
            | Self::Torus { .. }
            | Self::Slab { .. } => {
                let mut evidence = ConstructionEvidence::new();
                let scalar = self.evaluate_scalar(point, &mut evidence);
                evidence.qualify(classify_scalar_value(scalar.as_ref()))
            }
        }
    }
}

/// Certify whether a squared radius is nonnegative.
pub(crate) fn radius_squared_domain(radius_squared: &Real) -> PredicateOutcome<bool> {
    nonnegative_domain(radius_squared)
}

/// Certify whether a rounded-box squared radius is nonnegative.
pub(crate) fn rounded_aabb_domain(radius_squared: &Real) -> PredicateOutcome<bool> {
    radius_squared_domain(radius_squared)
}

/// Certify whether a slab half-width is nonnegative.
pub(crate) fn half_width_domain(half_width: &Real) -> PredicateOutcome<bool> {
    nonnegative_domain(half_width)
}

/// Certify whether both cylinder radial and axial domain parameters are valid.
pub(crate) fn cylinder_domain(radius_squared: &Real, half_height: &Real) -> PredicateOutcome<bool> {
    match hyperlimit::classify_real_sign_pair(
        radius_squared,
        half_height,
        CONSTRUCTION_PREDICATE_POLICY,
    ) {
        PredicateOutcome::Decided {
            value: (radius, height),
            certainty,
            stage,
        } => PredicateOutcome::decided(
            radius != hyperlimit::Sign::Negative && height != hyperlimit::Sign::Negative,
            certainty,
            stage,
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Certify whether both capsule radius and half-length parameters are valid.
pub(crate) fn capsule_domain(radius_squared: &Real, half_length: &Real) -> PredicateOutcome<bool> {
    cylinder_domain(radius_squared, half_length)
}

/// Certify whether torus squared radii are in-domain.
pub(crate) fn torus_domain(
    major_radius_squared: &Real,
    minor_radius_squared: &Real,
) -> PredicateOutcome<bool> {
    match hyperlimit::classify_real_sign_pair(
        major_radius_squared,
        minor_radius_squared,
        CONSTRUCTION_PREDICATE_POLICY,
    ) {
        PredicateOutcome::Decided {
            value: (major, minor),
            certainty,
            stage,
        } => PredicateOutcome::decided(
            major == hyperlimit::Sign::Positive && minor != hyperlimit::Sign::Negative,
            certainty,
            stage,
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Certify the sign restriction for a retained dimension using the construction policy.
fn nonnegative_domain(value: &Real) -> PredicateOutcome<bool> {
    match compare_reals(value, &Real::zero()) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value != Ordering::Less, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Decide the sign of a constructed scalar under the final policy. Forward a
/// strict branch's refinement request when construction stopped there.
pub(crate) fn classify_scalar_value(
    value: Result<&Real, &SdfEvaluationError>,
) -> PredicateOutcome<SdfPointLocation> {
    let value = match value {
        Ok(value) => value,
        Err(error) => return error.unknown_outcome(),
    };
    match compare_reals_for_final_decision(value, &Real::zero()) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            let location = match value {
                Ordering::Less => SdfPointLocation::Inside,
                Ordering::Equal => SdfPointLocation::Boundary,
                Ordering::Greater => SdfPointLocation::Outside,
            };
            PredicateOutcome::decided(location, certainty, stage)
        }
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Translate oriented plane side to field location and retain the predicate receipt.
fn map_plane_point(
    outcome: hyperlimit::PredicateOutcome<PlaneSide>,
) -> hyperlimit::PredicateOutcome<SdfPointLocation> {
    match outcome {
        hyperlimit::PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            let location = match value {
                PlaneSide::Below => SdfPointLocation::Inside,
                PlaneSide::On => SdfPointLocation::Boundary,
                PlaneSide::Above => SdfPointLocation::Outside,
            };
            hyperlimit::PredicateOutcome::decided(location, certainty, stage)
        }
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
            hyperlimit::PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Translate radial relation to field location and retain the predicate receipt.
fn map_sphere_point(
    outcome: hyperlimit::PredicateOutcome<SpherePointLocation>,
) -> hyperlimit::PredicateOutcome<SdfPointLocation> {
    match outcome {
        hyperlimit::PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            let location = match value {
                SpherePointLocation::Inside => SdfPointLocation::Inside,
                SpherePointLocation::On => SdfPointLocation::Boundary,
                SpherePointLocation::Outside => SdfPointLocation::Outside,
            };
            hyperlimit::PredicateOutcome::decided(location, certainty, stage)
        }
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
            hyperlimit::PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Translate box incidence to field location and retain the predicate receipt.
fn map_aabb_point(
    outcome: hyperlimit::PredicateOutcome<Aabb3PointLocation>,
) -> hyperlimit::PredicateOutcome<SdfPointLocation> {
    match outcome {
        hyperlimit::PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            let location = match value {
                Aabb3PointLocation::Inside => SdfPointLocation::Inside,
                Aabb3PointLocation::Boundary => SdfPointLocation::Boundary,
                Aabb3PointLocation::Outside => SdfPointLocation::Outside,
            };
            hyperlimit::PredicateOutcome::decided(location, certainty, stage)
        }
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
            hyperlimit::PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Evaluate the authored normal dot product plus plane offset.
pub(crate) fn plane_value(plane: &Plane3, point: &Point3) -> Real {
    let nx = &plane.normal.x * &point.x;
    let ny = &plane.normal.y * &point.y;
    let nz = &plane.normal.z * &point.z;
    &(&(&nx + &ny) + &nz) + &plane.offset
}

/// Resolve the authored box for scalar evaluation, preserving the failed axis
/// comparison’s refinement request if the corners cannot be ordered.
pub(crate) fn ordered_core(
    evidence: &mut ConstructionEvidence,
    a: &Point3,
    b: &Point3,
) -> Result<(Point3, Point3), SdfEvaluationError> {
    evidence
        .ordered_box_corners(a, b)
        .map_err(|(needed, stage)| SdfEvaluationError::Undecided {
            operation: "AABB corner order",
            needed,
            stage,
        })
}

/// Signed lower and upper face residuals in x, y, z order for an ordered box.
/// Their maximum defines the box field, and a unique maximizer selects its gradient.
pub(crate) fn face_residuals(min: &Point3, max: &Point3, point: &Point3) -> [Real; 6] {
    [
        &min.x - &point.x,
        &point.x - &max.x,
        &min.y - &point.y,
        &point.y - &max.y,
        &min.z - &point.z,
        &point.z - &max.z,
    ]
}

/// Maximum of the six signed face residuals for a componentwise ordered box.
fn aabb_value(
    evidence: &mut ConstructionEvidence,
    min: &Point3,
    max: &Point3,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    let candidates = face_residuals(min, max, point);
    let mut value = candidates[0].clone();
    for candidate in candidates.iter().skip(1) {
        if evidence.scalar_decision(compare_reals(&value, candidate), "AABB maximum")?
            == Ordering::Less
        {
            value = candidate.clone();
        }
    }
    Ok(value)
}

/// Classify against the ordered core, then use the support residual inside or squared
/// distance outside, subtracting the squared radius in either branch.
fn rounded_aabb_value(
    evidence: &mut ConstructionEvidence,
    min: &Point3,
    max: &Point3,
    radius_squared: &Real,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    evidence.scalar_domain(
        rounded_aabb_domain(radius_squared),
        "rounded AABB radius squared",
    )?;
    let (min, max) = ordered_core(evidence, min, max)?;
    match evidence.scalar_decision(
        classify_point_aabb3(&min, &max, point, CONSTRUCTION_PREDICATE_POLICY),
        "rounded AABB point location",
    )? {
        Aabb3PointLocation::Inside | Aabb3PointLocation::Boundary => {
            aabb_value(evidence, &min, &max, point).map(|value| &value - radius_squared)
        }
        Aabb3PointLocation::Outside => {
            let closest = closest_point_on_aabb(evidence, point, &min, &max)?;
            Ok(&squared_distance3(point, &closest) - radius_squared)
        }
    }
}

/// Compute the absolute plane value minus a certified nonnegative half-width.
fn slab_value(
    evidence: &mut ConstructionEvidence,
    plane: &Plane3,
    half_width: &Real,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    evidence.scalar_domain(half_width_domain(half_width), "slab half width")?;
    let value = plane_value(plane, point);
    match evidence.scalar_decision(compare_reals(&value, &Real::zero()), "slab absolute value")? {
        Ordering::Less => Ok(-&value - half_width),
        _ => Ok(&value - half_width),
    }
}

/// Return the larger of the radial squared-distance residual and axial cap residual after
/// dimension validation.
fn cylinder_value(
    evidence: &mut ConstructionEvidence,
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared: &Real,
    half_height: &Real,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    let (radial, axial, _) =
        cylinder_residuals(evidence, axis, center, radius_squared, half_height, point)?;
    match evidence.scalar_decision(compare_reals(&radial, &axial), "cylinder maximum")? {
        Ordering::Less => Ok(axial),
        _ => Ok(radial),
    }
}

/// Validate both dimensions, then form the transverse and cap residuals in
/// evaluation order. Retain the axial sign so a derivative can distinguish
/// the two cap directions and the cusp without repeating the decision.
pub(crate) fn cylinder_residuals(
    evidence: &mut ConstructionEvidence,
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared: &Real,
    half_height: &Real,
    point: &Point3,
) -> Result<(Real, Real, Ordering), SdfEvaluationError> {
    evidence.scalar_domain(
        cylinder_domain(radius_squared, half_height),
        "cylinder parameters",
    )?;
    let radial = &radial_squared(axis, center, point) - radius_squared;
    let axis_delta = axis_value(axis, point) - axis_value(axis, center);
    let axial_sign = evidence.scalar_decision(
        compare_reals(&axis_delta, &Real::zero()),
        "cylinder absolute value",
    )?;
    let axial = match axial_sign {
        Ordering::Less => -&axis_delta - half_height,
        _ => &axis_delta - half_height,
    };
    Ok((radial, axial, axial_sign))
}

/// Subtract the squared radius from the squared distance to the capped axial segment.
fn capsule_value(
    evidence: &mut ConstructionEvidence,
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared: &Real,
    half_length: &Real,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    evidence.scalar_domain(
        capsule_domain(radius_squared, half_length),
        "capsule parameters",
    )?;
    let radial = radial_squared(axis, center, point);
    let axis_delta = axis_value(axis, point) - axis_value(axis, center);
    let zero = Real::zero();
    let outside_axis = match evidence
        .scalar_decision(compare_reals(&axis_delta, &zero), "capsule absolute value")?
    {
        Ordering::Less => {
            let positive_delta = -&axis_delta;
            match evidence.scalar_decision(
                compare_reals(&positive_delta, half_length),
                "capsule axial extent",
            )? {
                Ordering::Greater => &positive_delta - half_length,
                _ => zero,
            }
        }
        _ => match evidence.scalar_decision(
            compare_reals(&axis_delta, half_length),
            "capsule axial extent",
        )? {
            Ordering::Greater => &axis_delta - half_length,
            _ => zero,
        },
    };
    Ok(&(&radial + &(&outside_axis * &outside_axis)) - radius_squared)
}

/// Evaluate the square-root-free torus polynomial after admitting its two squared radii.
fn torus_value(
    evidence: &mut ConstructionEvidence,
    axis: SdfCoordinate,
    center: &Point3,
    major_radius_squared: &Real,
    minor_radius_squared: &Real,
    point: &Point3,
) -> Result<Real, SdfEvaluationError> {
    evidence.scalar_domain(
        torus_domain(major_radius_squared, minor_radius_squared),
        "torus squared radii",
    )?;
    let radial = radial_squared(axis, center, point);
    let axis_delta = axis_value(axis, point) - axis_value(axis, center);
    let axial_squared = &axis_delta * &axis_delta;
    let q = &(&(&radial + &axial_squared) + major_radius_squared) - minor_radius_squared;
    let q_squared = &q * &q;
    let four = Real::from(4_i32);
    let radial_term = &(&four * major_radius_squared) * &radial;
    Ok(&q_squared - &radial_term)
}

/// Sum the squared coordinate displacements perpendicular to the selected axis.
pub(crate) fn radial_squared(axis: SdfCoordinate, center: &Point3, point: &Point3) -> Real {
    let (a0, a1, b0, b1) = match axis {
        SdfCoordinate::X => (&center.y, &center.z, &point.y, &point.z),
        SdfCoordinate::Y => (&center.x, &center.z, &point.x, &point.z),
        SdfCoordinate::Z => (&center.x, &center.y, &point.x, &point.y),
    };
    let d0 = a0 - b0;
    let d1 = a1 - b1;
    &(&d0 * &d0) + &(&d1 * &d1)
}

/// Borrow the axial coordinate used in the cap, segment or torus equation.
fn axis_value(axis: SdfCoordinate, point: &Point3) -> &Real {
    match axis {
        SdfCoordinate::X => &point.x,
        SdfCoordinate::Y => &point.y,
        SdfCoordinate::Z => &point.z,
    }
}

/// Return the sum of squared displacements without constructing a square root.
pub(crate) fn squared_distance3(a: &Point3, b: &Point3) -> Real {
    let dx = &a.x - &b.x;
    let dy = &a.y - &b.y;
    let dz = &a.z - &b.z;
    let dx2 = &dx * &dx;
    let dy2 = &dy * &dy;
    let dz2 = &dz * &dz;
    &(&dx2 + &dy2) + &dz2
}

/// Return the exact maximum squared distance from `center` to an AABB.
///
/// Squared Euclidean distance is separable, so the farthest corner contribution
/// is the larger squared endpoint offset on each axis. This is equivalent to
/// enumerating all eight corners but avoids constructing them and repeating
/// the other two axis terms for every corner.
pub(crate) fn farthest_squared_distance3_to_aabb(
    center: &Point3,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<Real> {
    let centers = [&center.x, &center.y, &center.z];
    let lower_endpoints = [&min.x, &min.y, &min.z];
    let upper_endpoints = [&max.x, &max.y, &max.z];
    let mut distance_squared = Real::zero();

    let mut evidence = ConstructionEvidence::new();
    for axis in 0..3 {
        let lower_delta = lower_endpoints[axis] - centers[axis];
        let upper_delta = upper_endpoints[axis] - centers[axis];
        let lower_squared = &lower_delta * &lower_delta;
        let upper_squared = &upper_delta * &upper_delta;
        let farthest = match evidence.max_real(lower_squared, upper_squared) {
            Ok(value) => value,
            Err((needed, stage)) => return PredicateOutcome::unknown(needed, stage),
        };
        distance_squared = &distance_squared + &farthest;
    }

    evidence.finish(Ok(distance_squared))
}

/// Project onto an ordered closed box by clamping each coordinate under strict policy.
pub(crate) fn closest_point_on_aabb(
    evidence: &mut ConstructionEvidence,
    point: &Point3,
    min: &Point3,
    max: &Point3,
) -> Result<Point3, SdfEvaluationError> {
    Ok(Point3::new(
        clamp_to_interval(evidence, &point.x, &min.x, &max.x)?,
        clamp_to_interval(evidence, &point.y, &min.y, &max.y)?,
        clamp_to_interval(evidence, &point.z, &min.z, &max.z)?,
    ))
}

/// Clamp to an already ordered closed interval. An unresolved branch retains its evaluation
/// diagnostic.
fn clamp_to_interval(
    evidence: &mut ConstructionEvidence,
    value: &Real,
    min: &Real,
    max: &Real,
) -> Result<Real, SdfEvaluationError> {
    match evidence.scalar_decision(compare_reals(value, min), "AABB lower clamp")? {
        Ordering::Less => Ok(min.clone()),
        _ => match evidence.scalar_decision(compare_reals(value, max), "AABB upper clamp")? {
            Ordering::Greater => Ok(max.clone()),
            _ => Ok(value.clone()),
        },
    }
}
