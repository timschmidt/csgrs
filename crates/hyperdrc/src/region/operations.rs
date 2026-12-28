//! Guarded PCB operations over the authoritative native region.

use crate::{PREDICATE_POLICY, PcbGeometryUncertainty, PcbRegion, Scalar};
use hypercurve::{BooleanOp, OffsetCornerStyle2, Point2, RegionPointLocation};
use hyperlattice::{Aabb, Point3};

/// Require a strict receipt and reject work denial before or during the callback, attaching its source name.
pub(super) fn evaluate<T>(
    operation: &str,
    source: Option<&str>,
    body: impl FnOnce() -> Result<T, PcbGeometryUncertainty>,
) -> Result<T, PcbGeometryUncertainty> {
    check_budget(operation, source)?;
    let result = hypercurve::evaluate_under(PREDICATE_POLICY, body);
    check_budget(operation, source)?;
    result
        .certified()
        .ok_or_else(|| failure(operation, source, "missing STRICT receipt"))?
}

/// Report any existing shared solver exhaustion against the operation and optional PCB layer.
fn check_budget(operation: &str, source: Option<&str>) -> Result<(), PcbGeometryUncertainty> {
    match hypersolve::work_budget::exhaustion() {
        Some(exhaustion) => Err(failure(
            operation,
            source,
            format!("work budget exhausted: {exhaustion:?}"),
        )),
        None => Ok(()),
    }
}

/// Preserve the operation, optional source name and displayed diagnostic detail.
pub(crate) fn failure(
    operation: &str,
    source: Option<&str>,
    detail: impl std::fmt::Display,
) -> PcbGeometryUncertainty {
    PcbGeometryUncertainty {
        cause: None,
        operation: operation.to_owned(),
        source: source.map(str::to_owned),
        detail: detail.to_string(),
    }
}

/// Preserve the requested additional entry count on capacity overflow or allocator refusal.
/// An allocator that aborts or overcommits memory cannot be detected here.
pub(crate) fn reservation_failure(
    operation: &str,
    source: Option<&str>,
    count: usize,
    error: std::collections::TryReserveError,
) -> PcbGeometryUncertainty {
    PcbGeometryUncertainty {
        operation: operation.to_owned(),
        source: source.map(str::to_owned),
        detail: format!("buffer reservation for {count} entries failed: {error}"),
        cause: Some(crate::PcbGeometryCause::Reservation(error)),
    }
}

/// Reserve a known count before consuming any entries. This checks the
/// outer vector only. Elements and subsequent operations can still allocate.
pub(crate) fn buffer<T>(
    count: usize,
    operation: &str,
    source: Option<&str>,
) -> Result<Vec<T>, PcbGeometryUncertainty> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|error| reservation_failure(operation, source, count, error))?;
    Ok(values)
}

/// Check growth before appending to a private geometry buffer. Attribute
/// the additional count to its owner. The caller discards the prefix on error.
pub(crate) fn reserve<T>(
    values: &mut Vec<T>,
    count: usize,
    operation: &str,
    source: Option<&str>,
) -> Result<(), PcbGeometryUncertainty> {
    values
        .try_reserve(count)
        .map_err(|error| reservation_failure(operation, source, count, error))
}

/// Collect a source sequence in order, reserving the lower size hint
/// and checking growth even for iterators with an inexact hint. Failure
/// drops the partial buffer. Element construction can allocate separately.
pub(crate) fn collect_buffer<T>(
    values: impl Iterator<Item = T>,
    operation: &str,
    source: Option<&str>,
) -> Result<Vec<T>, PcbGeometryUncertainty> {
    let mut result = buffer(values.size_hint().0, operation, source)?;
    for value in values {
        reserve(&mut result, 1, operation, source)?;
        result.push(value);
    }
    Ok(result)
}

impl PcbRegion {
    /// Validate retained construction status before lending the native region to a strict operation.
    pub(crate) fn evaluate_native<T>(
        &self,
        operation: &str,
        body: impl FnOnce(&hypercurve::CurveRegion2) -> Result<T, PcbGeometryUncertainty>,
    ) -> Result<T, PcbGeometryUncertainty> {
        evaluate(
            operation,
            self.metadata.as_ref().map(|m| m.name.as_str()),
            || {
                self.ensure_exact_geometry(operation)?;
                body(&self.region)
            },
        )
    }

    /// Determine whether the filled region is empty under STRICT. Reject
    /// retained construction failures and inherited approximate topology,
    /// including a qualified collapse to a boundary with no loops.
    pub fn try_is_empty(&self) -> Result<bool, PcbGeometryUncertainty> {
        self.evaluate_native("region-emptiness", |region| Ok(region.is_empty()))
    }

    /// Measure the exact filled area under STRICT. An unavailable integral is
    /// an error; a certified empty set has area zero.
    pub fn try_area(&self) -> Result<Scalar, PcbGeometryUncertainty> {
        self.evaluate_native("region-area", |region| {
            region
                .filled_area()
                .map_err(|error| self.geometry_uncertainty("region-area", error))?
                .ok_or_else(|| {
                    self.geometry_uncertainty("region-area", "area integral unavailable")
                })
        })
    }

    /// Export native geometry after checking the source and shared work budget.
    /// PCB metadata and report views are discarded. Subsequent native queries
    /// use the caller's predicate policy and work budget. This transfer
    /// preserves inherited qualification without certifying the filled set.
    pub fn try_into_native(self) -> Result<hypercurve::CurveRegion2, PcbGeometryUncertainty> {
        evaluate(
            "native-handoff",
            self.metadata.as_ref().map(|m| m.name.as_str()),
            || self.ensure_constructed("native-handoff"),
        )?;
        Ok(std::sync::Arc::unwrap_or_clone(self.region))
    }

    /// Replace the authoritative geometry, retaining layer metadata and clearing
    /// all facts, failures and report/component caches belonging to the old input.
    pub fn replace_native(&mut self, region: hypercurve::CurveRegion2) {
        *self = Self::new(region, self.metadata.take());
    }

    /// Offset native filled geometry under STRICT, retaining typed failures.
    ///
    /// Bounds belong to the resulting geometry: erosion can remove components
    /// or the entire region, so input bounds cannot stand in for result bounds.
    pub fn offset(&self, distance: Scalar) -> Result<Self, PcbGeometryUncertainty> {
        evaluate(
            "profile-offset",
            self.metadata.as_ref().map(|m| m.name.as_str()),
            || {
                self.ensure_exact_geometry("profile-offset")?;
                let region = self
                    .region
                    .offset(distance, &OffsetCornerStyle2::Round)
                    .map_err(|error| self.geometry_uncertainty("profile-offset", error))?;
                let mut result = Self::new(region, self.metadata.clone());
                result.had_non_finite_input = self.had_non_finite_input;
                Ok(result)
            },
        )
    }

    /// Certified regularized difference under STRICT and the shared work budget.
    pub fn try_difference(&self, other: &Self) -> Result<Self, PcbGeometryUncertainty> {
        self.try_boolean(other, BooleanOp::Difference, "profile-difference")
    }
    /// Certified regularized union under STRICT and the shared work budget.
    pub fn try_union(&self, other: &Self) -> Result<Self, PcbGeometryUncertainty> {
        self.try_boolean(other, BooleanOp::Union, "profile-union")
    }
    /// Certified regularized intersection under STRICT and the shared work budget.
    pub fn try_intersection(&self, other: &Self) -> Result<Self, PcbGeometryUncertainty> {
        self.try_boolean(other, BooleanOp::Intersection, "profile-intersection")
    }
    /// Certified regularized symmetric difference under STRICT and the shared work budget.
    pub fn try_xor(&self, other: &Self) -> Result<Self, PcbGeometryUncertainty> {
        self.try_boolean(other, BooleanOp::Xor, "profile-xor")
    }

    /// Validate both sources and regularize the native result. Carry the left layer metadata and both input flags.
    fn try_boolean(
        &self,
        other: &Self,
        kind: BooleanOp,
        operation: &str,
    ) -> Result<Self, PcbGeometryUncertainty> {
        evaluate(
            operation,
            self.metadata.as_ref().map(|m| m.name.as_str()),
            || {
                self.ensure_binary_exact_geometry(other, operation)?;
                let native = self
                    .region
                    .boolean_region(&other.region, kind)
                    .map_err(|error| self.geometry_uncertainty(operation, error))?;
                let mut result = Self::new(native, self.metadata.clone());
                result.had_non_finite_input =
                    self.had_non_finite_input || other.had_non_finite_input;
                Ok(result)
            },
        )
    }

    /// Return native planar bounds embedded in XY, or `None` for an empty set.
    /// Failed or denied bounds remain an error, never an origin placeholder.
    pub fn try_bounding_box(&self) -> Result<Option<Aabb>, PcbGeometryUncertainty> {
        Ok(self.try_native_bounds()?.map(|bounds| {
            Aabb::new(
                Point3::new(bounds[0].clone(), bounds[1].clone(), Scalar::zero()),
                Point3::new(bounds[2].clone(), bounds[3].clone(), Scalar::zero()),
            )
        }))
    }

    /// Classify a point under STRICT, distinguishing boundary from uncertainty.
    /// The empty region classifies every point as outside.
    pub fn classify_xy(
        &self,
        x: Scalar,
        y: Scalar,
    ) -> Result<RegionPointLocation, PcbGeometryUncertainty> {
        evaluate(
            "point-classification",
            self.metadata.as_ref().map(|m| m.name.as_str()),
            || {
                self.ensure_exact_geometry("point-classification")?;
                self.region
                    .classify_point(&Point2::new(x, y).into())
                    .map_err(|error| self.geometry_uncertainty("point-classification", error))
            },
        )
    }
}
