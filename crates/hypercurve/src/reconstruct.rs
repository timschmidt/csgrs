//! Exact straight-edge import and approximate polyline reconstruction.
//!
//! Direct line and ring constructors retain native coordinates or embed
//! finite binary64 values exactly. No curve fitting takes place there.
//! A refused row, sample, span, vertex or segment buffer returns
//! [`CurveError::StorageUnavailable`]. Region recovery reports that reason
//! as a construction blocker. These checks do not bound allocations in
//! scalar operations, contour caches or caller-supplied iterators.
//!
//! Fitting is lossy. It uses finite `f64` projections of the input points.
//! A local power of two keeps line and circle products in range across
//! changes of length unit. At zero distance allowance a line must pass
//! through the projected samples in order. An allowance at or below the
//! scaled chord length times binary64 epsilon also uses exact dyadic
//! comparisons. Larger allowances and circle fits use floating point.
//! The retained endpoints keep their original native coordinates.
//! These tests supply no global error or topology certificate for the source.
//!
//! Arc promotion uses local finite-difference curvature witnesses. The
//! three-point circle behind that witness is the reciprocal-radius idea of
//! Menger curvature. The code chooses a deterministic streaming circumcircle
//! instead of a multi-point least-squares fit.

use std::f64::consts::PI;

use crate::storage::{self, require_slots, workspace};
use hyperreal::Real;

use crate::{
    BulgeVertex2, Contour2, CurveContext, CurveError, CurveFamily2, CurveOperation2, CurveOutcome,
    CurveRegion2, CurveResult, CurveString2, ExactCurveError, ExactCurveResult, FillRule,
    FinitePolyline2, FiniteRegionProfile2, LineSeg2, Point2, Segment2,
};

/// Absolute model-space deviation for default line and circular fits.
const DEFAULT_DISTANCE_TOLERANCE: f64 = 1e-6;
/// Default additional deviation per unit chord length or radius.
const DEFAULT_RELATIVE_TOLERANCE: f64 = 1e-9;
/// Default normalized turn threshold and angular progression tolerance.
const DEFAULT_COLLINEAR_TOLERANCE: f64 = 1e-7;
/// Default maximum separation for coalescing consecutive samples.
const DEFAULT_DUPLICATE_POINT_TOLERANCE: f64 = 1e-12;
/// Require one confirming sample after the initial triple by default.
const DEFAULT_MIN_ARC_POINTS: usize = 4;
/// Smallest sample count that determines a circumcircle.
const MIN_ARC_POINTS: usize = 3;

/// Controls reconstruction of line and circular-arc segments from sampled
/// polyline points.
///
/// All tolerances must be finite and nonnegative. Defaults merge nearly
/// collinear runs and require four samples for arc promotion. Setting both
/// distance terms to zero requires exact collinearity of the projected
/// samples for a line fit. Duplicate removal and arc promotion still apply.
/// Setting the duplicate threshold to zero keeps all distinct projections.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolylineReconstructionOptions {
    /// Absolute part of the permitted line or radial deviation in model units.
    /// The relative contribution is added when a run is extended.
    pub distance_tolerance: f64,
    /// Relative tolerance scaled by the candidate chord length or radius.
    pub relative_tolerance: f64,
    /// Dimensionless signed-area tolerance used to treat a three-point finite
    /// difference as collinear. Also used as an angular tolerance in radians
    /// for sample progression and the half-turn limit.
    pub collinear_tolerance: f64,
    /// Distance at or below which adjacent input samples are treated as duplicate
    /// polyline points.
    pub duplicate_point_tolerance: f64,
    /// Minimum number of sampled points required before a run can be promoted
    /// to a circular arc.
    pub min_arc_points: usize,
}

impl PolylineReconstructionOptions {
    /// Constructs conservative reconstruction options with a custom absolute
    /// distance tolerance. Reconstruction validates it when the options are used.
    pub const fn new(distance_tolerance: f64) -> Self {
        Self {
            distance_tolerance,
            ..Self::DEFAULT
        }
    }

    /// Default reconstruction options.
    pub const DEFAULT: Self = Self {
        distance_tolerance: DEFAULT_DISTANCE_TOLERANCE,
        relative_tolerance: DEFAULT_RELATIVE_TOLERANCE,
        collinear_tolerance: DEFAULT_COLLINEAR_TOLERANCE,
        duplicate_point_tolerance: DEFAULT_DUPLICATE_POINT_TOLERANCE,
        min_arc_points: DEFAULT_MIN_ARC_POINTS,
    };

    /// Require finite nonnegative tolerances and at least three arc samples.
    fn validate(self) -> CurveResult<Self> {
        let finite_nonnegative = [
            self.distance_tolerance,
            self.relative_tolerance,
            self.collinear_tolerance,
            self.duplicate_point_tolerance,
        ]
        .into_iter()
        .all(|value| value.is_finite() && value >= 0.0);

        if !finite_nonnegative || self.min_arc_points < MIN_ARC_POINTS {
            return Err(CurveError::InvalidReconstructionOptions);
        }
        Ok(self)
    }

    /// Express the model-space allowance in the same units as the fitted chord or radius.
    fn distance_limit(self, length: f64, scale: FitScale) -> f64 {
        self.distance_tolerance * scale.0 + self.relative_tolerance * length
    }
}

impl Default for PolylineReconstructionOptions {
    /// Use the standard four-sample arc threshold and the default binary64 tolerances.
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl BulgeVertex2 {
    /// Fit projected line and arc runs and return native bulge vertices.
    ///
    /// Retained endpoints keep their input coordinates. Each fitted bulge is the
    /// exact binary value of the computed float. Nonfinite projections and invalid
    /// tolerances fail, as do inputs with fewer than two retained samples.
    /// Collapse a flat run with nondecreasing chord projection to a zero
    /// bulge. Otherwise try a circular arc with `|bulge| <= 1` from the
    /// first three samples. A failed reservation or interrupted dyadic
    /// comparison stops the fit before publication.
    pub fn reconstruct_polyline(
        points: &[Point2],
        options: PolylineReconstructionOptions,
    ) -> CurveResult<Vec<Self>> {
        let options = options.validate()?;
        let samples = sample_open_points(points, options)?;
        if samples.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let spans = reconstruct_spans(&samples, options)?;
        bulge_vertices_from_reconstruction_spans(&samples, &spans)
    }
}

/// Collect coordinate rows in order. Reserve the lower size hint and
/// check later growth as well, including for iterators without a bound.
fn coordinate_rows<T>(points: impl IntoIterator<Item = [T; 2]>) -> CurveResult<Vec<[T; 2]>> {
    let iter = points.into_iter();
    let mut rows = require_slots(workspace(iter.size_hint().0))?;
    for row in iter {
        require_slots(storage::push(&mut rows, row))?;
    }
    Ok(rows)
}

impl CurveString2 {
    /// Constructs an open line-segment curve string from hyperreal points.
    ///
    /// This is the native counterpart to [`CurveString2::from_finite_line_string`].
    /// It keeps already-promoted coordinates in `Real` form and builds exact-aware
    /// line segments directly. Supply at least two points. A known zero
    /// chord fails instead of being skipped. A refused point owner or segment list returns
    /// [`CurveError::StorageUnavailable`].
    pub fn from_real_line_string(points: &[[Real; 2]]) -> CurveResult<Self> {
        if points.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let mut segments = require_slots(workspace(points.len() - 1))?;
        for edge in points.windows(2) {
            let start = Point2::try_from(edge[0].clone())?;
            let end = Point2::try_from(edge[1].clone())?;
            let line = crate::LineSeg2::try_new(start, end)?;
            segments.push(crate::Segment2::Line(line));
        }
        Self::try_new(segments)
    }

    /// Constructs an open line-segment curve string from an iterator of
    /// hyperreal points. Collect the rows before applying
    /// [`Self::from_real_line_string`]. A refused reservation stops
    /// iteration and returns [`CurveError::StorageUnavailable`].
    pub fn from_real_point_iter<I>(points: I) -> CurveResult<Self>
    where
        I: IntoIterator<Item = [Real; 2]>,
    {
        let points = coordinate_rows(points)?;
        Self::from_real_line_string(&points)
    }

    /// Constructs an open line-segment curve string from finite `f64` points.
    ///
    /// This is an API-boundary import adapter: primitive floats are accepted at
    /// the boundary, immediately promoted to [`Real`], and stored as native
    /// line geometry before any topology-sensitive operation runs. That follows
    /// exact-computation discipline. Adjacent equal finite points contribute no edge.
    /// An all-duplicate sequence of at least two points returns `EmptyCurveString`.
    /// Unlike [`CurveString2::reconstruct_from_polyline`], this constructor
    /// makes no attempt to infer arcs from samples. A refused point owner or segment
    /// list returns [`CurveError::StorageUnavailable`].
    pub fn from_finite_line_string(points: &[[f64; 2]]) -> CurveResult<Self> {
        if points.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let mut segments = require_slots(workspace(points.len() - 1))?;
        for edge in points.windows(2) {
            let start = point_from_finite_xy(edge[0])?;
            let end = point_from_finite_xy(edge[1])?;
            match LineSeg2::try_new(start, end) {
                Ok(line) => segments.push(Segment2::Line(line)),
                Err(CurveError::ZeroLengthLine) => {}
                Err(error) => return Err(error),
            }
        }
        Self::try_new(segments)
    }

    /// Constructs an open line-segment curve string from an iterator of finite
    /// `f64` points.
    ///
    /// This is the ownership-friendly counterpart to
    /// [`CurveString2::from_finite_line_string`] for callers that generate
    /// finite boundary samples lazily. The samples are still a boundary import:
    /// they are collected, promoted to [`Real`], and stored as native line
    /// geometry before topology-sensitive work proceeds. A refused row buffer stops
    /// iteration with [`CurveError::StorageUnavailable`].
    pub fn from_finite_point_iter<I>(points: I) -> CurveResult<Self>
    where
        I: IntoIterator<Item = [f64; 2]>,
    {
        let points = coordinate_rows(points)?;
        Self::from_finite_line_string(&points)
    }

    /// Reconstructs an open curve string from sampled polyline points.
    ///
    /// Uses the same finite fitting rules and failure modes as
    /// [bulge reconstruction](BulgeVertex2::reconstruct_polyline).
    /// Native segment and connection validation can also fail.
    /// Subsequent topology concerns the reconstructed line and arc model.
    pub fn reconstruct_from_polyline(
        points: &[Point2],
        options: PolylineReconstructionOptions,
    ) -> CurveResult<Self> {
        let options = options.validate()?;
        let samples = sample_open_points(points, options)?;
        if samples.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let spans = reconstruct_spans(&samples, options)?;
        let vertices = bulge_vertices_from_reconstruction_spans(&samples, &spans)?;
        Self::from_bulge_vertices(&vertices)
    }
}

impl Contour2 {
    /// Constructs a closed straight-segment contour from hyperreal ring points.
    ///
    /// A repeated final point equal to the first point is accepted and removed
    /// before native contour construction. Unlike [`Contour2::from_finite_ring`],
    /// this constructor does not cross a primitive-float boundary.
    /// The closing copy is recognized by representation equality. At least
    /// three rows must remain. Other known zero-length edges are errors.
    /// Refused point owners, vertex tables and segment buffers return [`CurveError::StorageUnavailable`].
    pub fn from_real_ring(points: &[[Real; 2]]) -> CurveResult<Self> {
        Self::from_real_ring_with_fill_rule(points, FillRule::NonZero)
    }

    /// Constructs a closed straight-segment contour from hyperreal ring points
    /// and an explicit fill rule.
    pub fn from_real_ring_with_fill_rule(
        points: &[[Real; 2]],
        fill_rule: FillRule,
    ) -> CurveResult<Self> {
        if points.len() < 3 {
            return Err(CurveError::InsufficientVertices);
        }

        let repeated_closing_point = points.len() > 1 && points.first() == points.last();
        let end = if repeated_closing_point {
            points.len() - 1
        } else {
            points.len()
        };
        if end < 3 {
            return Err(CurveError::InsufficientVertices);
        }

        let mut vertices = require_slots(workspace(end))?;
        for point in &points[..end] {
            vertices.push(BulgeVertex2::new(
                Point2::try_from(point.clone())?,
                Real::zero(),
            ));
        }
        Self::from_bulge_vertices_with_fill_rule(&vertices, fill_rule)
    }

    /// Constructs a closed straight-segment contour from finite `f64` ring points.
    ///
    /// A repeated final point equal to the first point is accepted and removed
    /// before native contour construction. This is the closed-ring counterpart
    /// to [`CurveString2::from_finite_line_string`]; it imports finite boundary
    /// coordinates as exact-aware line topology without fitting arcs.
    /// Adjacent duplicate points collapse, including across the seam.
    /// At least three rows must remain. Nonfinite coordinates are rejected.
    /// A refused coordinate owner, point list or segment list returns [`CurveError::StorageUnavailable`].
    pub fn from_finite_ring(points: &[[f64; 2]]) -> CurveResult<Self> {
        Self::from_finite_ring_with_fill_rule(points, FillRule::NonZero)
    }

    /// Constructs a closed straight-segment contour from finite `f64` ring
    /// points and an explicit fill rule.
    pub fn from_finite_ring_with_fill_rule(
        points: &[[f64; 2]],
        fill_rule: FillRule,
    ) -> CurveResult<Self> {
        if points.len() < 3 {
            return Err(CurveError::InsufficientVertices);
        }

        let retained_points = finite_ring_points(points)?;
        let mut segments = require_slots(workspace(retained_points.len()))?;
        for index in 0..retained_points.len() {
            let start = retained_points[index].clone();
            let end = retained_points[(index + 1) % retained_points.len()].clone();
            // `finite_ring_points` rejects non-finite input and removes every
            // adjacent (including closing) duplicate before exact dyadic
            // promotion. Promotion preserves finite `f64` equality, while
            // shared cloned endpoints make this chain connected and closed by
            // construction. Repeating those exact distance predicates here is
            // therefore unnecessary work at this finite adapter boundary.
            segments.push(Segment2::Line(LineSeg2::new_unchecked(start, end)));
        }
        Ok(Self::new_unchecked(
            CurveString2::new_unchecked(segments),
            fill_rule,
        ))
    }

    /// Reconstructs a closed contour from sampled polyline points using the
    /// non-zero fill rule.
    ///
    /// The input may include or omit a repeated final point equal to the first
    /// point. Reconstruction is performed on the explicit closed sample chain.
    /// At least three samples must survive duplicate removal. Failure to
    /// reserve closure or fitting storage returns [`CurveError::StorageUnavailable`].
    pub fn reconstruct_from_closed_polyline(
        points: &[Point2],
        options: PolylineReconstructionOptions,
    ) -> CurveResult<Self> {
        Self::reconstruct_from_closed_polyline_with_fill_rule(points, options, FillRule::NonZero)
    }

    /// Reconstructs a closed contour from sampled polyline points with an
    /// explicit fill rule.
    pub fn reconstruct_from_closed_polyline_with_fill_rule(
        points: &[Point2],
        options: PolylineReconstructionOptions,
        fill_rule: FillRule,
    ) -> CurveResult<Self> {
        let options = options.validate()?;
        let mut samples = sample_open_points(points, options)?;
        if samples.len() >= 2
            && distance(&samples[0], &samples[samples.len() - 1])
                <= options.duplicate_point_tolerance
        {
            samples.pop();
        }
        if samples.len() < 3 {
            return Err(CurveError::InsufficientVertices);
        }

        require_slots(storage::reserve_for_append(&mut samples, 1))?;
        samples.push(samples[0].clone());
        let spans = reconstruct_spans(&samples, options)?;
        let vertices = bulge_vertices_from_reconstruction_spans(&samples, &spans)?;
        let curve = CurveString2::from_bulge_vertices(&vertices)?;
        Self::try_new_with_fill_rule(curve.into_segments(), fill_rule)
    }
}

impl CurveRegion2 {
    /// Recovers a regularized region from segmented finite profiles.
    ///
    /// Material and hole roles come from the profile structure. Reconstructed
    /// native contours enter the same exact region admission as authored
    /// contours, resolving overlaps and canceled seams before publication.
    /// Admission predicates contribute to the enclosing policy receipt.
    /// Invalid reconstruction options also fail for an empty profile list.
    /// Reconstruction is lossy relative to the original source curves; the
    /// resulting exact set is defined by the reconstructed line/arc contours.
    /// A refused point owner, profile table or fitting buffer blocks construction with
    /// [`crate::UncertaintyReason::StorageUnavailable`]. No partial profile
    /// escapes if a hole fails after its exterior succeeds.
    pub fn recover_from_finite_profiles(
        profiles: &[FiniteRegionProfile2],
        options: PolylineReconstructionOptions,
    ) -> crate::ExactCurveResult<Self> {
        Self::recover_from_finite_profiles_with_policy(
            profiles,
            options,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::recover_from_finite_profiles`] under an explicit predicate policy.
    pub(crate) fn recover_from_finite_profiles_with_policy(
        profiles: &[FiniteRegionProfile2],
        options: PolylineReconstructionOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        let options = options.validate().map_err(curve_region_recovery_error)?;
        let mut material_contours =
            require_slots(workspace(profiles.len())).map_err(curve_region_recovery_error)?;
        let hole_count = profiles
            .iter()
            .try_fold(0usize, |total, profile| {
                total.checked_add(profile.holes().len())
            })
            .ok_or_else(|| curve_region_recovery_error(CurveError::StorageUnavailable))?;
        let mut hole_contours =
            require_slots(workspace(hole_count)).map_err(curve_region_recovery_error)?;

        for profile in profiles {
            material_contours.push(recover_finite_ring(profile.material(), options)?);

            for hole in profile.holes() {
                hole_contours.push(recover_finite_ring(hole, options)?);
            }
        }

        Self::try_from_native_contours_with_policy(material_contours, hole_contours, policy)
    }
}

/// Require a closed finite profile, promote its coordinates and fit a nonzero-fill contour.
fn recover_finite_ring(
    ring: &FinitePolyline2,
    options: PolylineReconstructionOptions,
) -> ExactCurveResult<Contour2> {
    if !ring.is_closed() {
        return Err(curve_region_recovery_error(CurveError::Topology(
            "curve-region recovery requires explicitly closed finite rings".into(),
        )));
    }
    let points = promote_finite_points(ring.points()).map_err(curve_region_recovery_error)?;
    Contour2::reconstruct_from_closed_polyline(&points, options)
        .map_err(curve_region_recovery_error)
}

/// Attribute an import or reconstruction failure to native profile construction.
fn curve_region_recovery_error(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Construction, CurveFamily2::Line, cause)
}

/// Promote every finite coordinate pair in order without fitting or
/// removing duplicates. A rejected coordinate discards the entire prefix.
fn promote_finite_points(points: &[[f64; 2]]) -> CurveResult<Vec<Point2>> {
    require_slots(storage::collect_exact(
        points.iter().copied().map(point_from_finite_xy),
    )?)
}

/// Collapse cyclic and adjacent duplicates before exact promotion. Use
/// the projection normalizer but report nonfinite input as an import error.
fn finite_ring_points(points: &[[f64; 2]]) -> CurveResult<Vec<Point2>> {
    let vertices =
        crate::finite_projection::normalize_finite_ring_vertices(points).map_err(|cause| {
            match cause {
                CurveError::NonFiniteProjectionPoint => CurveError::NonFiniteReconstructionPoint,
                CurveError::UncertainFiniteCurveProjection { reason } => {
                    storage::proof_error(reason)
                }
                other => other,
            }
        })?;
    if vertices.len() < 3 {
        return Err(CurveError::InsufficientVertices);
    }
    promote_finite_points(&vertices)
}

/// Copy retained span starts and finite fitted bulges, then append the final endpoint with zero outgoing bulge.
fn bulge_vertices_from_reconstruction_spans(
    samples: &[SamplePoint],
    spans: &[Span],
) -> CurveResult<Vec<BulgeVertex2>> {
    let count = spans
        .len()
        .checked_add(1)
        .ok_or(CurveError::StorageUnavailable)?;
    let mut vertices = require_slots(workspace(count))?;
    for span in spans {
        vertices.push(BulgeVertex2::new(
            samples[span.start].point.clone(),
            real_from_f64(span.bulge)?,
        ));
    }
    vertices.push(BulgeVertex2::new(
        samples[samples.len() - 1].point.clone(),
        Real::zero(),
    ));
    Ok(vertices)
}

/// A retained source point and its binary64 coordinates used by the fit.
#[derive(Clone, Debug)]
struct SamplePoint {
    /// Original coordinates reused at retained segment endpoints.
    point: Point2,
    /// Finite working abscissa.
    x: f64,
    /// Finite working ordinate.
    y: f64,
}

impl SamplePoint {
    /// Recover the exact dyadic sample used by the fitter. A non-dyadic
    /// source still supplies the native vertex if this sample is retained.
    fn projected(&self) -> CurveResult<Point2> {
        if self.point.x().to_f64_exact_dyadic() == Some(self.x)
            && self.point.y().to_f64_exact_dyadic() == Some(self.y)
        {
            Ok(self.point.clone())
        } else {
            point_from_finite_xy([self.x, self.y])
        }
    }
}

/// One selected run, with indices into the deduplicated input.
#[derive(Clone, Copy, Debug)]
struct Span {
    /// Included starting sample.
    start: usize,
    /// Included final sample shared with the following run.
    end: usize,
    /// Signed fitted tangent of one quarter of the sweep, or zero for a straight run.
    bulge: f64,
}

/// Finite circumcircle of the first three samples of an arc candidate.
#[derive(Clone, Copy, Debug)]
struct Circle {
    /// Scale of vectors relative to the initial sample.
    scale: FitScale,
    /// Fitted center abscissa in the local frame.
    cx: f64,
    /// Fitted center ordinate in the local frame.
    cy: f64,
    /// Positive fitted distance from the center to the first sample.
    radius: f64,
    /// Orientation of the ordered initial triple, positive for counterclockwise.
    sign: f64,
}

/// Circular prefix accepted after the initial triple failed the line test.
#[derive(Clone, Copy, Debug)]
struct ArcCandidate {
    /// Index of the last accepted sample.
    end: usize,
    /// Signed fitted bulge for the sweep from the initial to the final sample.
    bulge: f64,
}

/// Project points to finite coordinates and drop samples within the duplicate threshold of the last retained point.
fn sample_open_points(
    points: &[Point2],
    options: PolylineReconstructionOptions,
) -> CurveResult<Vec<SamplePoint>> {
    let mut samples = require_slots(workspace(points.len()))?;
    for point in points {
        let sample = sample_point(point)?;
        if samples.last().is_some_and(|previous| {
            distance(previous, &sample) <= options.duplicate_point_tolerance
        }) {
            continue;
        }
        samples.push(sample);
    }
    Ok(samples)
}

/// Reject nonfinite ordinates before promoting either exact binary value.
/// A refused shared coordinate owner remains a native storage error.
fn point_from_finite_xy(point: [f64; 2]) -> CurveResult<Point2> {
    if !point[0].is_finite() || !point[1].is_finite() {
        return Err(CurveError::NonFiniteReconstructionPoint);
    }
    Point2::try_from([real_from_f64(point[0])?, real_from_f64(point[1])?])
}

/// Retain the native point alongside the finite working coordinates or report an unavailable projection.
fn sample_point(point: &Point2) -> CurveResult<SamplePoint> {
    let Some(x) = point.x().to_f64_lossy() else {
        return Err(CurveError::NonFiniteReconstructionPoint);
    };
    let Some(y) = point.y().to_f64_lossy() else {
        return Err(CurveError::NonFiniteReconstructionPoint);
    };
    if !x.is_finite() || !y.is_finite() {
        return Err(CurveError::NonFiniteReconstructionPoint);
    }
    Ok(SamplePoint {
        point: point.clone(),
        x,
        y,
    })
}

/// Promote a finite binary64 value without decimal rounding and propagate conversion failure.
fn real_from_f64(value: f64) -> CurveResult<Real> {
    if !value.is_finite() {
        return Err(CurveError::NonFiniteReconstructionPoint);
    }
    Real::try_from(value).map_err(CurveError::from)
}

/// Extend a line first. Only try a circular fit when its initial triple
/// failed the line test. Each run must advance the shared endpoint index.
fn reconstruct_spans(
    samples: &[SamplePoint],
    options: PolylineReconstructionOptions,
) -> CurveResult<Vec<Span>> {
    let mut spans = Vec::new();
    let mut start = 0;

    while start + 1 < samples.len() {
        let line_end = line_run_end(samples, start, options)?;
        let mut span = Span {
            start,
            end: line_end,
            bulge: 0.0,
        };
        if line_end == start + 1
            && let Some(arc) = arc_run(samples, start, options)
        {
            span.end = arc.end;
            span.bulge = arc.bulge;
        }

        if span.end <= start {
            return Err(CurveError::Topology(
                "polyline reconstruction made no forward progress".to_owned(),
            ));
        }
        start = span.end;
        require_slots(storage::push(&mut spans, span))?;
    }

    Ok(spans)
}

/// A common power of two for the displacements in one candidate fit.
/// Length tolerances follow this scale. Relative and angular tolerances
/// are dimensionless. Never rescale the stored native endpoints.
#[derive(Clone, Copy, Debug)]
struct FitScale(
    /// Finite positive multiplier applied to a displacement in model units.
    f64,
);

impl FitScale {
    /// Bring the largest component near one, clamping the multiplier to
    /// normal powers of two. If the entire extent is subnormal, its
    /// scaled magnitude reaches at least 2⁻⁵². The multiplier's biased
    /// exponent is twice the binary64 bias minus the clamped exponent.
    fn for_extent(extent: f64) -> Self {
        let exponent = (extent.to_bits() >> 52).clamp(1, 2045);
        Self(f64::from_bits((2046 - exponent) << 52))
    }

    /// Subtract before scaling to preserve small local features at a large
    /// origin. Opposite extreme coordinates can overflow that subtraction,
    /// in which case scale the two operands first.
    fn delta(self, a: &SamplePoint, b: &SamplePoint) -> [f64; 2] {
        let component = |x: f64, y: f64| {
            let d = y - x;
            if d.is_finite() {
                d * self.0
            } else {
                y * self.0 - x * self.0
            }
        };
        [component(a.x, b.x), component(a.y, b.y)]
    }
}

/// Largest absolute component, possibly infinite for a chord spanning
/// both extremes of the binary64 range.
fn extent(a: &SamplePoint, b: &SamplePoint) -> f64 {
    (b.x - a.x).abs().max((b.y - a.y).abs())
}

/// Extend until the first rejected prefix. With both distance terms
/// zero each new point must continue the very first directed line, so
/// testing only that point and the preceding step suffices. A directed
/// axis-aligned prefix also fits any positive allowance. At its first
/// bend, check the entire prefix against the new chord.
fn line_run_end(
    samples: &[SamplePoint],
    start: usize,
    options: PolylineReconstructionOptions,
) -> CurveResult<usize> {
    let mut end = start + 1;
    let a = &samples[start];
    let exact = options.distance_tolerance == 0.0 && options.relative_tolerance == 0.0;
    if exact || a.x == samples[end].x || a.y == samples[end].y {
        while end + 1 < samples.len() && continues_line(a, &samples[end], &samples[end + 1])? {
            end += 1;
        }
        if exact {
            return Ok(end);
        }
    }
    for candidate in (end + 1)..samples.len() {
        if !line_span_ok(&samples[start..=candidate], options)? {
            break;
        }
        end = candidate;
    }
    Ok(end)
}

/// Check order on a nonconstant coordinate and collinearity on the
/// projected binary64 points. A rounded zero determinant cannot certify
/// collinearity. Reuse native values only for lossless projections.
fn continues_line(a: &SamplePoint, b: &SamplePoint, c: &SamplePoint) -> CurveResult<bool> {
    if a.x == b.x {
        return Ok(b.x == c.x && (b.y > a.y) == (c.y > b.y));
    }
    if b.x == c.x || (b.x > a.x) != (c.x > b.x) {
        return Ok(false);
    }
    if a.y == b.y {
        return Ok(b.y == c.y);
    }
    if Real::certified_affine_det2_sign_exact_dyadic_f64([a.x, a.y], [b.x, b.y], [c.x, c.y])
        .is_some()
    {
        return Ok(false);
    }
    let side = crate::classify::classify_oriented_line(
        &a.projected()?,
        &b.projected()?,
        &c.projected()?,
        &CurveContext::STRICT,
    );
    Ok(crate::policy::require_projection(side)? == crate::classify::LineSide::On)
}

/// Check monotone progress and perpendicular deviations in a common
/// local frame. A nonfinite intermediate cannot admit an extension.
fn line_span_ok(
    samples: &[SamplePoint],
    options: PolylineReconstructionOptions,
) -> CurveResult<bool> {
    let a = &samples[0];
    let b = &samples[samples.len() - 1];
    let scale = FitScale::for_extent(extent(a, b));
    let [dx, dy] = scale.delta(a, b);
    let length = dx.hypot(dy);
    if length <= options.duplicate_point_tolerance * scale.0 {
        return Ok(false);
    }
    let limit = options.distance_limit(length, scale);
    // When the allowance is at most the chord length times machine
    // epsilon, a rounded determinant can lose the entire distinction.
    if limit <= f64::EPSILON * length {
        return precise_line_span(samples, options);
    }
    for pair in samples.windows(2) {
        let [x, y] = scale.delta(&pair[0], &pair[1]);
        let advance = x * dx + y * dy;
        if !advance.is_finite() || advance < 0.0 {
            return Ok(false);
        }
    }
    Ok(samples[1..samples.len() - 1].iter().all(|p| {
        let distance = point_line_distance(scale.delta(a, p), [dx, dy], length);
        distance.is_finite() && distance <= limit
    }))
}

/// Resolve small allowances on the projected dyadics. For chord length
/// L and absolute determinant D, the distance test is
/// `D − relative * L² ≤ absolute * L`. Only square a positive left
/// side. Compare successive dot products before admitting the prefix.
fn precise_line_span(
    samples: &[SamplePoint],
    options: PolylineReconstructionOptions,
) -> CurveResult<bool> {
    use crate::classify::{classified_real_sign, orient2_real_expr};
    use hyperreal::RealSign::{Negative, Positive};
    let sign = |value: &Real| {
        crate::policy::require_projection(classified_real_sign(value, &CurveContext::STRICT))
    };
    let a = samples[0].projected()?;
    let b = samples[samples.len() - 1].projected()?;
    let (dx, dy) = b.delta_from(&a);
    let length2 = a.distance_squared(&b);
    let relative = real_from_f64(options.relative_tolerance)? * &length2;
    let absolute = real_from_f64(options.distance_tolerance)?;
    let allowance2 = &absolute * &absolute * &length2;
    let mut previous = a.clone();
    for sample in &samples[1..samples.len() - 1] {
        let point = sample.projected()?;
        let (x, y) = point.delta_from(&previous);
        if sign(&Real::dot2_refs([&dx, &dy], [&x, &y]))? == Negative {
            return Ok(false);
        }
        let excess = orient2_real_expr(&a, &b, &point).abs() - &relative;
        if sign(&excess)? == Positive && sign(&(&excess * &excess - &allowance2))? == Positive {
            return Ok(false);
        }
        previous = point;
    }
    let (x, y) = b.delta_from(&previous);
    Ok(sign(&Real::dot2_refs([&dx, &dy], [&x, &y]))? != Negative)
}

/// Fit the first triple, then extend while radial error, successive signed sweeps and local turns satisfy the fitting tolerances. Emit at most a half-turn.
fn arc_run(
    samples: &[SamplePoint],
    start: usize,
    options: PolylineReconstructionOptions,
) -> Option<ArcCandidate> {
    if start + 2 >= samples.len() {
        return None;
    }

    let p0 = &samples[start];
    let p1 = &samples[start + 1];
    let p2 = &samples[start + 2];
    let circle = circumcircle(p0, p1, p2, options)?;
    let first_sweep = directed_sweep(&circle, p0, p1)?;
    let mut final_sweep = directed_sweep(&circle, p0, p2)?;
    if first_sweep <= options.collinear_tolerance
        || final_sweep <= first_sweep + options.collinear_tolerance
        || final_sweep > PI + options.collinear_tolerance
    {
        return None;
    }

    let mut end = start + 2;
    for candidate in (start + 3)..samples.len() {
        let point = &samples[candidate];
        let [x, y] = circle.scale.delta(p0, point);
        let radial_error = ((x - circle.cx).hypot(y - circle.cy) - circle.radius).abs();
        if !radial_error.is_finite()
            || radial_error > options.distance_limit(circle.radius, circle.scale)
        {
            break;
        }

        let Some(sweep) = directed_sweep(&circle, p0, point) else {
            break;
        };
        if sweep <= final_sweep + options.collinear_tolerance {
            break;
        }
        if sweep > PI + options.collinear_tolerance {
            break;
        }

        // Compare the signed turn with a dimensionless bound.
        let [ux, uy] = circle
            .scale
            .delta(&samples[candidate - 2], &samples[candidate - 1]);
        let [vx, vy] = circle.scale.delta(&samples[candidate - 1], point);
        let local_turn = ux * vy - uy * vx;
        if !local_turn.is_finite()
            || (local_turn.signum() != circle.sign
                && local_turn.abs() > options.collinear_tolerance * ux.hypot(uy) * vx.hypot(vy))
        {
            break;
        }

        end = candidate;
        final_sweep = sweep;
    }

    if end - start + 1 < options.min_arc_points {
        return None;
    }

    let sweep = final_sweep.min(PI);
    let mut bulge = circle.sign * (sweep * 0.25).tan();
    if bulge.abs() > 1.0 && bulge.abs() <= 1.0 + options.collinear_tolerance {
        bulge = circle.sign;
    }
    if bulge.abs() > 1.0 {
        return None;
    }

    Some(ArcCandidate { end, bulge })
}

/// Compute the oriented circumcircle of the initial sample triple and decline degenerate or nonfinite fits.
fn circumcircle(
    a: &SamplePoint,
    b: &SamplePoint,
    c: &SamplePoint,
    options: PolylineReconstructionOptions,
) -> Option<Circle> {
    let frame = FitScale::for_extent(extent(a, b).max(extent(a, c)));
    let [abx, aby] = frame.delta(a, b);
    let [acx, acy] = frame.delta(a, c);
    let chord = acx.hypot(acy);
    if point_line_distance([abx, aby], [acx, acy], chord) <= options.distance_limit(chord, frame) {
        return None;
    }
    let cross = abx * acy - aby * acx;
    let scale = abx.hypot(aby) * acx.hypot(acy);
    // Adjacent duplicate samples have already been removed using lengths.
    // Both the cross product and its normalization scale have units of area.
    if scale == 0.0 || cross.abs() <= options.collinear_tolerance * scale {
        return None;
    }

    // This is the three-point circumcircle behind the finite curvature test.
    // Algebraic multi-point fits such as Kåsa's method are better for noisy
    // whole-run least squares, but this local formula keeps reconstruction
    // streaming and deterministic.
    let ab2 = abx * abx + aby * aby;
    let ac2 = acx * acx + acy * acy;
    let denom = 2.0 * cross;
    let cx = (acy * ab2 - aby * ac2) / denom;
    let cy = (abx * ac2 - acx * ab2) / denom;
    let radius = cx.hypot(cy);
    if !cx.is_finite() || !cy.is_finite() || !radius.is_finite() || radius <= 0.0 {
        return None;
    }

    Some(Circle {
        scale: frame,
        cx,
        cy,
        radius,
        sign: cross.signum(),
    })
}

/// Measure the angle from the initial radius in the fitted direction, wrapping to one turn and rejecting nonfinite results.
fn directed_sweep(circle: &Circle, start: &SamplePoint, point: &SamplePoint) -> Option<f64> {
    let [x, y] = circle.scale.delta(start, point);
    let start_x = -circle.cx;
    let start_y = -circle.cy;
    let point_x = x - circle.cx;
    let point_y = y - circle.cy;
    let cross = start_x * point_y - start_y * point_x;
    let dot = start_x * point_x + start_y * point_y;
    if !cross.is_finite() || !dot.is_finite() || (cross == 0.0 && dot == 0.0) {
        return None;
    }
    let raw = cross.atan2(dot);
    if !raw.is_finite() {
        return None;
    }

    let sweep = if circle.sign >= 0.0 {
        if raw < 0.0 { raw + 2.0 * PI } else { raw }
    } else if raw > 0.0 {
        -raw + 2.0 * PI
    } else {
        -raw
    };
    if sweep.is_finite() { Some(sweep) } else { None }
}

/// Perpendicular distance in the local frame, given a point and chord
/// relative to the same origin. A closed chord cannot define a line.
fn point_line_distance([x, y]: [f64; 2], [dx, dy]: [f64; 2], length: f64) -> f64 {
    if length == 0.0 {
        return f64::INFINITY;
    }
    (x * dy - y * dx).abs() / length
}

/// Compute the Euclidean distance between two finite working samples.
fn distance(left: &SamplePoint, right: &SamplePoint) -> f64 {
    (left.x - right.x).hypot(left.y - right.y)
}

/// Interruption and retry at the boundary between coordinate import,
/// finite fitting and native region admission.
#[cfg(test)]
mod storage_tests {
    use super::*;
    use crate::storage::{interrupt_growth, interrupt_workspace_for, refuse_workspace_for};
    use crate::test_support::{certified, point};
    use crate::{FiniteProjectionOptions, UncertaintyReason};

    /// The exact middle ordinate exceeds one but its projection is one.
    /// Refusing the projected owner or denying work must not admit a
    /// different fit. Retry should collapse the projected diagonal.
    #[test]
    fn projected_line_retry() {
        let middle = Point2::new(
            Real::one(),
            Real::one() + Real::from(2).powi_i64(-100).unwrap(),
        );
        let points = [point(0, 0), middle, point(2, 2)];
        for tolerance in [0.0, f64::MIN_POSITIVE] {
            let fit = || {
                BulgeVertex2::reconstruct_polyline(
                    &points,
                    PolylineReconstructionOptions {
                        distance_tolerance: tolerance,
                        relative_tolerance: 0.0,
                        ..PolylineReconstructionOptions::DEFAULT
                    },
                )
            };
            assert_eq!(
                Point2::refuse_storage(0, fit).unwrap_err(),
                CurveError::StorageUnavailable
            );
            crate::test_support::after_denial(|| {
                assert!(matches!(
                    fit(),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                ));
            });
            let vertices = fit().unwrap();
            assert_eq!(vertices.len(), 2);
            assert_eq!(vertices[0].point(), &points[0]);
            assert_eq!(vertices[0].bulge(), &Real::zero());
            assert_eq!(vertices[1].point(), &points[2]);
        }
    }

    /// Each ring and each open line must propagate refusal of any Cartesian
    /// point owner. A repeated closing row contributes no additional owner.
    /// On retry the finite and exact inputs agree on both directed edges
    /// and the exact area of the three-corner ring.
    #[test]
    fn coordinate_owner_failures_discard_the_whole_import() {
        let input = [[0, 0], [3, 0], [3, 2], [0, 0]];
        let real = input.map(|p| p.map(Real::from));
        let finite = input.map(|p| p.map(f64::from));
        let native_ring = || Contour2::from_real_ring(&real);
        let finite_ring = || Contour2::from_finite_ring(&finite);
        let native_open = || CurveString2::from_real_line_string(&real[..3]);
        let finite_open = || CurveString2::from_finite_line_string(&finite[..3]);
        for index in 0..3 {
            for err in [
                Point2::refuse_storage(index, native_ring).unwrap_err(),
                Point2::refuse_storage(index, finite_ring).unwrap_err(),
            ] {
                assert_eq!(err, CurveError::StorageUnavailable);
            }
        }
        for index in 0..4 {
            for err in [
                Point2::refuse_storage(index, native_open).unwrap_err(),
                Point2::refuse_storage(index, finite_open).unwrap_err(),
            ] {
                assert_eq!(err, CurveError::StorageUnavailable);
            }
        }
        let ring = native_ring().unwrap();
        assert_eq!(ring.signed_area().unwrap(), Some(Real::from(3)));
        assert_eq!(ring.segments(), finite_ring().unwrap().segments());
        let open = native_open().unwrap();
        assert_eq!(open.len(), 2);
        assert_eq!(open, finite_open().unwrap());
    }

    /// The closing row repeats the first vertex. Exact import keeps all
    /// four sides and the chosen winding rule after either buffer fails.
    #[test]
    fn real_ring_storage_preserves_closure() {
        let rows = [[0, 0], [4, 0], [4, 2], [0, 2], [0, 0]].map(|p| p.map(Real::from));
        let ring = || Contour2::from_real_ring_with_fill_rule(&rows, FillRule::EvenOdd);
        for failure in [
            refuse_workspace_for::<BulgeVertex2, _>(4, ring),
            refuse_workspace_for::<Segment2, _>(4, ring),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let contour = ring().unwrap();
        assert_eq!(contour.fill_rule(), FillRule::EvenOdd);
        assert_eq!(contour.segments().len(), 4);
        assert_eq!(contour.signed_area().unwrap(), Some(Real::from(8)));
    }

    /// Both cyclic and adjacent duplicate rows disappear before promotion.
    /// A refused buffer must not masquerade as an insufficient point count.
    #[test]
    fn finite_ring_storage_preserves_dyadic_vertices() {
        let rows = [[0., 0.], [0.5, 0.], [0.5, 0.], [0., 4.], [0., 0.]];
        let ring = || Contour2::from_finite_ring(&rows);
        for failure in [
            refuse_workspace_for::<[f64; 2], _>(4, ring),
            refuse_workspace_for::<Point2, _>(3, ring),
            refuse_workspace_for::<Segment2, _>(3, ring),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let contour = ring().unwrap();
        assert_eq!(contour.segments().len(), 3);
        assert_eq!(contour.signed_area().unwrap(), Some(Real::one()));
    }

    /// Refuse the iterator rows and the final open string separately.
    /// Neither stage may turn a rejected edge into a shorter success.
    #[test]
    fn line_string_storage_preserves_both_edges() {
        let rows = [[0, 0], [2, 0], [2, 1]];
        let native = || CurveString2::from_real_point_iter(rows.map(|p| p.map(Real::from)));
        let finite = || CurveString2::from_finite_point_iter(rows.map(|p| p.map(f64::from)));
        for failure in [
            refuse_workspace_for::<[Real; 2], _>(3, native),
            refuse_workspace_for::<[f64; 2], _>(3, finite),
            refuse_workspace_for::<Segment2, _>(2, native),
            refuse_workspace_for::<Segment2, _>(2, finite),
            interrupt_growth::<[Real; 2], _>(0, None, || {
                CurveString2::from_real_point_iter(
                    rows.map(|p| p.map(Real::from)).into_iter().filter(|_| true),
                )
            }),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let path = native().unwrap();
        assert_eq!(path.len(), 2);
        assert_eq!(path, finite().unwrap());
    }

    /// The extra closing sample, span list, bulges and final segments
    /// are separate allocations. Retry must recover all four sides.
    #[test]
    fn closed_fit_storage_preserves_the_last_side() {
        let rows = [point(0, 0), point(4, 0), point(4, 2), point(0, 2)];
        let fit = || {
            Contour2::reconstruct_from_closed_polyline(
                &rows,
                PolylineReconstructionOptions::DEFAULT,
            )
        };
        for failure in [
            refuse_workspace_for::<SamplePoint, _>(4, fit),
            interrupt_growth::<SamplePoint, _>(0, None, fit),
            interrupt_growth::<Span, _>(0, None, fit),
            refuse_workspace_for::<BulgeVertex2, _>(5, fit),
            refuse_workspace_for::<Segment2, _>(4, fit),
        ] {
            assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
        }
        let contour = fit().unwrap();
        assert_eq!(contour.segments().len(), 4);
        assert_eq!(contour.signed_area().unwrap(), Some(Real::from(8)));
    }

    /// Failure while fitting a hole must block the whole construction.
    /// The same projected rings recover area 24 − 2 under either policy.
    #[test]
    fn profile_storage_preserves_the_hole_and_receipt() {
        let rectangle = |rows: [[i32; 2]; 4]| {
            Contour2::from_real_ring(&rows.map(|p| p.map(Real::from))).unwrap()
        };
        let region = CurveRegion2::try_from_native_contours(
            vec![rectangle([[0, 0], [6, 0], [6, 4], [0, 4]])],
            vec![rectangle([[1, 1], [1, 2], [3, 2], [3, 1]])],
        )
        .unwrap();
        let profiles = region
            .project_to_finite_profiles(&FiniteProjectionOptions::try_new(0.01).unwrap())
            .unwrap();
        assert_eq!(profiles.len(), 1);
        assert_eq!(profiles[0].holes().len(), 1);
        let count = profiles[0].holes()[0].points().len();
        assert_eq!(profiles[0].material().points().len(), count);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let recover = || {
                CurveRegion2::recover_from_finite_profiles_with_policy(
                    &profiles,
                    PolylineReconstructionOptions::DEFAULT,
                    &policy,
                )
            };
            for refusal in [
                refuse_workspace_for::<Contour2, _>(1, recover),
                interrupt_workspace_for::<Contour2, _>(1, 1, None, recover),
                interrupt_workspace_for::<Point2, _>(count, 1, None, recover),
                Point2::refuse_storage(count, recover),
            ] {
                assert!(matches!(refusal, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Construction
                    && b.family() == Some(CurveFamily2::Line)
                    && b.reason() == UncertaintyReason::StorageUnavailable));
            }
            let restored = certified(recover().unwrap());
            assert_eq!(restored.filled_area().unwrap(), Some(Real::from(22)));
            assert_eq!(restored.boundary_profiles().unwrap()[0].holes().len(), 1);
        }
    }
}
