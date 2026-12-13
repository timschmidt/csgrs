//! Exact optical setup and report carriers.
//!
//! Optical simulation often crosses between exact geometry, empirical material
//! data, and lossy ray/field solvers. This module keeps the first boundary
//! exact: media, rays, planar interfaces, Beer-Lambert optical depth, and
//! normal-incidence Snell/Fresnel reports are expressed with [`Real`] values
//! and explicit status. Approximate optics adapters may propose samples, but
//! boundary classification and closed-form reports retain exact provenance or
//! return explicit uncertainty.
//!
//! Beer-Lambert attenuation uses optical depth, normal-incidence refraction
//! records Snell's law (`n_1 sin(theta_1) = n_2 sin(theta_2)`), and normal
//! reflectance uses Fresnel amplitude coefficients.

use hyperlattice::Vector3;
use hyperreal::{Real, RealSign};

use crate::error::scalar_result;
use crate::parameter::require_nonnegative;
use crate::parameter::require_positive;
use crate::{PhysicsError, PhysicsResult};

/// Status of an optical report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OpticalReportStatus {
    /// Report was computed exactly from exact inputs.
    Exact,
    /// A bounded solver certified the report.
    Certified,
    /// Classification or scalar sign was not decided.
    BoundedUnknown,
    /// Report came from a lossy adapter.
    Lossy,
}

/// Optical medium with exact scalar properties.
#[derive(Clone, Debug, PartialEq)]
pub struct OpticalMedium {
    /// Medium/source label.
    pub source: String,
    /// Refractive index.
    pub refractive_index: Real,
    /// Absorption coefficient used by Beer-Lambert slab reports.
    pub absorption_coefficient: Real,
}

/// Exact ray carrier.
#[derive(Clone, Debug, PartialEq)]
pub struct OpticalRay3 {
    /// Ray origin.
    pub origin: Vector3,
    /// Ray direction. The direction need not be normalized for classification.
    pub direction: Vector3,
}

/// Planar optical interface carrier.
#[derive(Clone, Debug, PartialEq)]
pub struct OpticalInterface3 {
    /// A point on the plane.
    pub point: Vector3,
    /// Plane normal. The normal need not be unit length.
    pub normal: Vector3,
    /// Medium on the normal-positive side.
    pub positive_medium: OpticalMedium,
    /// Medium on the normal-negative side.
    pub negative_medium: OpticalMedium,
}

/// Exact ray/interface relation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RayInterfaceClassification {
    /// Ray starts on the interface.
    OnInterface,
    /// Ray crosses toward the interface plane.
    Incident,
    /// Ray points away from the interface plane.
    Receding,
    /// Ray direction is parallel to the interface plane.
    Parallel,
}

/// Normal-incidence Snell report.
#[derive(Clone, Debug, PartialEq)]
pub struct SnellNormalReport {
    /// Incident medium.
    pub incident: OpticalMedium,
    /// Transmitted medium.
    pub transmitted: OpticalMedium,
    /// Exact refractive ratio `n1 / n2`.
    pub refractive_ratio: Real,
    /// Exact sine invariant, zero for normal incidence.
    pub sine_invariant: Real,
    /// Report status.
    pub status: OpticalReportStatus,
}

/// Normal-incidence Fresnel reflectance report.
#[derive(Clone, Debug, PartialEq)]
pub struct FresnelNormalReport {
    /// Incident medium.
    pub incident: OpticalMedium,
    /// Transmitted medium.
    pub transmitted: OpticalMedium,
    /// Exact power reflectance `((n1 - n2) / (n1 + n2))^2`.
    pub reflectance: Real,
    /// Exact transmittance complement `1 - reflectance`.
    pub transmittance: Real,
    /// Report status.
    pub status: OpticalReportStatus,
}

/// Beer-Lambert slab attenuation report.
#[derive(Clone, Debug, PartialEq)]
pub struct BeerLambertSlabReport {
    /// Medium used by the slab.
    pub medium: OpticalMedium,
    /// Path length through the slab.
    pub thickness: Real,
    /// Exact optical depth `alpha * thickness`.
    pub optical_depth: Real,
    /// Symbolic expression label for transmittance `exp(-optical_depth)`.
    pub transmittance_expression: String,
    /// Report status.
    pub status: OpticalReportStatus,
}

impl BeerLambertSlabReport {
    /// Evaluates the exact-real Beer-Lambert transmittance `exp(-optical_depth)`.
    ///
    /// Optical depth remains the compact retained fact; the transcendental
    /// expression is built only for callers that need transmitted intensity.
    pub fn transmittance(&self) -> PhysicsResult<Real> {
        require_nonnegative(
            "optical_depth",
            &self.optical_depth,
            PhysicsError::NegativeOpticalDepth,
        )?;
        scalar_result(
            "Beer-Lambert transmittance",
            (-self.optical_depth.clone()).exp(),
        )
    }
}

impl OpticalMedium {
    /// Creates an optical medium after validating positive `n` and non-negative absorption.
    pub fn new(
        source: impl Into<String>,
        refractive_index: Real,
        absorption_coefficient: Real,
    ) -> PhysicsResult<Self> {
        require_positive(
            "refractive_index",
            &refractive_index,
            PhysicsError::NonPositiveRefractiveIndex,
        )?;
        require_nonnegative(
            "absorption_coefficient",
            &absorption_coefficient,
            PhysicsError::NegativeAbsorptionCoefficient,
        )?;
        Ok(Self {
            source: source.into(),
            refractive_index,
            absorption_coefficient,
        })
    }
}

impl OpticalInterface3 {
    /// Classifies a ray against this exact plane interface.
    ///
    /// The signs of `(origin - point) dot normal` and `direction dot normal`
    /// are strict sign queries. The caller supplies a nonzero plane normal
    /// and ray direction. Classification uses the supplied vectors directly.
    pub fn classify_ray(&self, ray: &OpticalRay3) -> PhysicsResult<RayInterfaceClassification> {
        let offset = &ray.origin - &self.point;
        let signed_distance = offset.dot(&self.normal);
        let direction_dot = ray.direction.dot(&self.normal);
        let distance_sign = crate::strict_real_sign(&signed_distance)
            .ok_or(PhysicsError::UnknownOpticalClassification)?;
        let direction_sign = crate::strict_real_sign(&direction_dot)
            .ok_or(PhysicsError::UnknownOpticalClassification)?;
        match (distance_sign, direction_sign) {
            (RealSign::Zero, _) => Ok(RayInterfaceClassification::OnInterface),
            (_, RealSign::Zero) => Ok(RayInterfaceClassification::Parallel),
            (RealSign::Positive, RealSign::Negative) | (RealSign::Negative, RealSign::Positive) => {
                Ok(RayInterfaceClassification::Incident)
            }
            (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
                Ok(RayInterfaceClassification::Receding)
            }
        }
    }
}

/// Ensure the two indices used by the normal-incidence formulas are currently positive.
fn validate_interface_indices(
    incident: &OpticalMedium,
    transmitted: &OpticalMedium,
) -> PhysicsResult<()> {
    require_positive(
        "incident_refractive_index",
        &incident.refractive_index,
        PhysicsError::NonPositiveRefractiveIndex,
    )?;
    require_positive(
        "transmitted_refractive_index",
        &transmitted.refractive_index,
        PhysicsError::NonPositiveRefractiveIndex,
    )
}

impl SnellNormalReport {
    /// Check both current refractive indices and report their ratio at normal incidence.
    pub fn new(incident: OpticalMedium, transmitted: OpticalMedium) -> PhysicsResult<Self> {
        validate_interface_indices(&incident, &transmitted)?;
        let refractive_ratio = scalar_result(
            "Snell refractive ratio",
            &incident.refractive_index / &transmitted.refractive_index,
        )?;
        Ok(Self {
            incident,
            transmitted,
            refractive_ratio,
            sine_invariant: Real::zero(),
            status: OpticalReportStatus::Exact,
        })
    }
}

impl FresnelNormalReport {
    /// Require two positive indices before computing the squared Fresnel amplitude.
    pub fn new(incident: OpticalMedium, transmitted: OpticalMedium) -> PhysicsResult<Self> {
        validate_interface_indices(&incident, &transmitted)?;
        let numerator = incident.refractive_index.clone() - transmitted.refractive_index.clone();
        let denominator = incident.refractive_index.clone() + transmitted.refractive_index.clone();
        require_positive(
            "refractive_index_sum",
            &denominator,
            PhysicsError::NonPositiveRefractiveIndex,
        )?;
        let amplitude = scalar_result("Fresnel amplitude", &numerator / &denominator)?;
        let reflectance = &amplitude * &amplitude;
        let transmittance = Real::one() - reflectance.clone();
        Ok(Self {
            incident,
            transmitted,
            reflectance,
            transmittance,
            status: OpticalReportStatus::Exact,
        })
    }
}

impl BeerLambertSlabReport {
    /// Check positive thickness and the current nonnegative absorption before forming their product.
    pub fn through_slab(medium: OpticalMedium, thickness: Real) -> PhysicsResult<Self> {
        require_positive("thickness", &thickness, PhysicsError::NonPositiveThickness)?;
        require_nonnegative(
            "absorption_coefficient",
            &medium.absorption_coefficient,
            PhysicsError::NegativeAbsorptionCoefficient,
        )?;
        let optical_depth = &medium.absorption_coefficient * &thickness;
        Ok(Self {
            medium,
            thickness,
            transmittance_expression: "exp(-optical_depth)".into(),
            optical_depth,
            status: OpticalReportStatus::Exact,
        })
    }
}
