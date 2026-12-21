//! Report-bearing preview sampling adapters.
//!
//! Each query attempts strict scalar construction and sign classification before
//! projecting to a primitive float. An unresolved sign and an unavailable float
//! are counted independently. The projected grid is for display and adapters.

use core::cmp::Ordering;
use hyperlimit::{Point3, PredicateOutcome};
use hyperreal::Real;

use crate::expr::SdfExpr;
use crate::policy::compare_reals_for_construction;
use crate::status::SdfMetricStatus;

/// Certified or reported sign of one signed-grid sample.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfGridSampleSign {
    /// The retained or sampled scalar is strictly negative.
    Negative,
    /// The retained or sampled scalar is exactly zero.
    Zero,
    /// The retained or sampled scalar is strictly positive.
    Positive,
    /// The sign was not available or could not be certified.
    Unknown,
}

impl SdfGridSampleSign {
    /// Returns whether the sign is known.
    pub const fn is_known(self) -> bool {
        !matches!(self, Self::Unknown)
    }

    /// Returns whether the sample lies on the reported zero level set.
    pub const fn is_zero(self) -> bool {
        matches!(self, Self::Zero)
    }

    /// Classify a retained scalar with strict comparison. A missing or undecided
    /// value contributes an unknown sign to both grid replay and sampling counts.
    pub(crate) fn from_exact(value: Option<&Real>) -> Self {
        let Some(value) = value else {
            return Self::Unknown;
        };
        match compare_reals_for_construction(value, &Real::zero()) {
            PredicateOutcome::Decided {
                value: Ordering::Less,
                ..
            } => Self::Negative,
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                ..
            } => Self::Zero,
            PredicateOutcome::Decided {
                value: Ordering::Greater,
                ..
            } => Self::Positive,
            PredicateOutcome::Unknown { .. } => Self::Unknown,
        }
    }

    /// Read the sign of a finite preview value at its stored precision.
    pub(crate) fn from_primitive(value: Option<f64>) -> Self {
        let Some(value) = finite_sample_value(value) else {
            return Self::Unknown;
        };
        if value < 0.0 {
            Self::Negative
        } else if value > 0.0 {
            Self::Positive
        } else {
            Self::Zero
        }
    }
}

/// Primitive scalar precision requested from a preview sampler.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfSamplingPrecision {
    /// Lower values to `f32`.
    F32,
    /// Lower values to `f64`.
    F64,
}

/// Whether sampled values may be used as topology evidence.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfSampleTopologyStatus {
    /// Preview values are explicitly not topology evidence.
    PreviewOnly,
    /// Exact replay accepted the samples for a specific downstream purpose.
    CertifiedReplay,
    /// The adapter could not establish topology status.
    Unknown,
}

/// One lossy preview sample.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfPreviewSample {
    /// Query point.
    pub point: Point3,
    /// Finite scalar stored in `f64`, or `None` when evaluation or lowering failed.
    ///
    /// `F32` samples are widened after `Real::to_f32_lossy` so reports can
    /// store one scalar field while preserving the requested precision.
    pub value: Option<f64>,
}

/// Read a stored preview scalar, treating missing values, NaNs and both infinities
/// as unavailable even when a public sample row has been edited.
pub(crate) fn finite_sample_value(value: Option<f64>) -> Option<f64> {
    value.filter(|value| value.is_finite())
}

/// Report returned by preview sampling.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfSamplingReport {
    /// Requested primitive precision.
    pub precision: SdfSamplingPrecision,
    /// Metric claim of the source expression before scalar lowering.
    pub metric_status: SdfMetricStatus,
    /// Whether the samples may be consumed as topology evidence.
    pub topology_status: SdfSampleTopologyStatus,
    /// Number of query points.
    pub sample_count: usize,
    /// Number of missing sample values after scalar construction and float conversion.
    pub non_finite_count: usize,
    /// Number of retained scalar values certified negative before lowering.
    pub negative_count: usize,
    /// Number of retained scalar values certified zero before lowering.
    pub zero_count: usize,
    /// Number of retained scalar values certified positive before lowering.
    pub positive_count: usize,
    /// Number of query points with missing scalar values or unresolved strict signs.
    pub unknown_sign_count: usize,
    /// Lowered sample records.
    pub samples: Vec<SdfPreviewSample>,
}

impl SdfSamplingReport {
    /// Check the counts, preview label and storage precision in one pass over the rows.
    ///
    /// Present values must be finite. An `F32` value must round-trip through
    /// `f32` unchanged. The sign counts refer to the field before lowering,
    /// so even a stored zero can come from a strictly positive value.
    /// This check cannot certify those signs or the topology.
    pub fn is_self_consistent(&self) -> bool {
        if self.sample_count != self.samples.len() {
            return false;
        }
        let mut missing = 0;
        for sample in &self.samples {
            let Some(value) = sample.value else {
                missing += 1;
                continue;
            };
            if !value.is_finite()
                || (self.precision == SdfSamplingPrecision::F32 && f64::from(value as f32) != value)
            {
                return false;
            }
        }
        self.non_finite_count == missing
            && [
                self.negative_count,
                self.zero_count,
                self.positive_count,
                self.unknown_sign_count,
            ]
            .into_iter()
            .try_fold(0_usize, usize::checked_add)
                == Some(self.sample_count)
            && matches!(self.topology_status, SdfSampleTopologyStatus::PreviewOnly)
    }
}

/// Axis-aligned exact preview grid.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfPreviewGrid {
    /// Exact origin of grid index `(0, 0, 0)`.
    pub origin: Point3,
    /// Exact per-axis step between adjacent samples.
    pub step: Point3,
    /// Number of samples on each axis.
    pub dimensions: [u32; 3],
}

impl SdfPreviewGrid {
    /// Construct an exact preview grid.
    pub const fn new(origin: Point3, step: Point3, dimensions: [u32; 3]) -> Self {
        Self {
            origin,
            step,
            dimensions,
        }
    }

    /// Return the total number of grid points, validating dimensions.
    pub fn point_count(&self) -> Result<usize, SdfGridSamplingError> {
        if self.dimensions.contains(&0) {
            return Err(SdfGridSamplingError::EmptyDimension);
        }
        let count = self
            .dimensions
            .iter()
            .try_fold(1_u64, |acc, dimension| {
                acc.checked_mul(u64::from(*dimension))
            })
            .ok_or(SdfGridSamplingError::TooManySamples)?;
        usize::try_from(count).map_err(|_| SdfGridSamplingError::TooManySamples)
    }

    /// Return all exact grid points in z-major, then y, then x-fast order.
    pub fn points(&self) -> Result<Vec<Point3>, SdfGridSamplingError> {
        let mut points = Vec::new();
        points
            .try_reserve_exact(self.point_count()?)
            .map_err(|_| SdfGridSamplingError::TooManySamples)?;
        let xs = axis_coordinates(&self.origin.x, &self.step.x, self.dimensions[0]);
        let ys = axis_coordinates(&self.origin.y, &self.step.y, self.dimensions[1]);
        let zs = axis_coordinates(&self.origin.z, &self.step.z, self.dimensions[2]);
        for z in &zs {
            for y in &ys {
                for x in &xs {
                    points.push(Point3::new(x.clone(), y.clone(), z.clone()));
                }
            }
        }
        Ok(points)
    }
}

/// Generate one axis in index order, retaining exact origin and step arithmetic.
fn axis_coordinates(origin: &Real, step: &Real, count: u32) -> Vec<Real> {
    (0..count)
        .map(|index| origin + &(step * &Real::from(index)))
        .collect()
}

/// Input validation error for preview-grid sampling.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfGridSamplingError {
    /// At least one grid dimension is zero.
    EmptyDimension,
    /// The point count overflows host indexing or its point buffer cannot be reserved.
    TooManySamples,
}

/// Report returned by regular-grid preview sampling.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfGridSamplingReport {
    /// Exact grid frame that generated the query points.
    pub grid: SdfPreviewGrid,
    /// Point-sampling report over generated grid points.
    pub samples: SdfSamplingReport,
}

impl SdfGridSamplingReport {
    /// Check the grid count and the nested report's counters, label and scalar storage.
    /// This does not reconstruct the grid coordinates or evaluate the field.
    pub fn is_self_consistent(&self) -> bool {
        self.grid.point_count().ok() == Some(self.samples.sample_count)
            && self.samples.is_self_consistent()
    }
}

/// Sample in caller order, counting certified signs before lossy scalar conversion.
pub(crate) fn sample_expr_points_preview<'a, I>(
    expr: &SdfExpr,
    points: I,
    precision: SdfSamplingPrecision,
    metric_status: SdfMetricStatus,
) -> SdfSamplingReport
where
    I: IntoIterator<Item = &'a Point3>,
{
    let mut samples = Vec::new();
    let mut non_finite_count = 0_usize;
    let mut sign_counts = SdfSampleSignCounts::default();
    for point in points {
        let exact_value = scalar_expr_point(expr, point);
        sign_counts.add(exact_value.as_ref());
        let value = exact_value.as_ref().and_then(|value| match precision {
            SdfSamplingPrecision::F32 => value.to_f32_lossy().map(f64::from),
            SdfSamplingPrecision::F64 => value.to_f64_lossy(),
        });
        if value.is_none() {
            non_finite_count += 1;
        }
        samples.push(SdfPreviewSample {
            point: point.clone(),
            value,
        });
    }
    SdfSamplingReport {
        precision,
        metric_status,
        topology_status: SdfSampleTopologyStatus::PreviewOnly,
        sample_count: samples.len(),
        non_finite_count,
        negative_count: sign_counts.negative,
        zero_count: sign_counts.zero,
        positive_count: sign_counts.positive,
        unknown_sign_count: sign_counts.unknown,
        samples,
    }
}

/// Disjoint sign counts across query points, independent of float conversion.
#[derive(Default)]
struct SdfSampleSignCounts {
    /// Strictly negative retained values.
    negative: usize,
    /// Retained values proved equal to zero.
    zero: usize,
    /// Strictly positive retained values.
    positive: usize,
    /// Missing values and unresolved comparisons.
    unknown: usize,
}

impl SdfSampleSignCounts {
    /// Accumulate the same strict sign used by exact dual-contour endpoint replay.
    fn add(&mut self, value: Option<&Real>) {
        match SdfGridSampleSign::from_exact(value) {
            SdfGridSampleSign::Negative => self.negative += 1,
            SdfGridSampleSign::Zero => self.zero += 1,
            SdfGridSampleSign::Positive => self.positive += 1,
            SdfGridSampleSign::Unknown => self.unknown += 1,
        }
    }
}

/// Sample the generated grid in x-fast order and retain its exact frame.
pub(crate) fn sample_expr_grid_preview(
    expr: &SdfExpr,
    grid: SdfPreviewGrid,
    precision: SdfSamplingPrecision,
    metric_status: SdfMetricStatus,
) -> Result<SdfGridSamplingReport, SdfGridSamplingError> {
    let points = grid.points()?;
    let samples = sample_expr_points_preview(expr, points.iter(), precision, metric_status);
    Ok(SdfGridSamplingReport { grid, samples })
}

/// Return the strictly constructed scalar when available for sampling or endpoint replay.
pub(crate) fn scalar_expr_point(expr: &SdfExpr, point: &Point3) -> Option<Real> {
    crate::policy::ConstructionEvidence::new()
        .evaluate_expr(expr, point)
        .ok()
}
