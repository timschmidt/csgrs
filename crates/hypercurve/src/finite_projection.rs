//! Finite polyline projection for display, interchange and explicitly sampled contours.
//!
//! The path samplers emit binary64 coordinates. Even a straight span can lose
//! precision at its endpoints. Bézier control hulls and analytic parallel boxes
//! bound their represented spans relative to the emitted chords. Other families
//! have their own projection rules, including display representatives for selected
//! parameters. Exact topology and incidence use the original curves and regions.
//! Resource refusal while obtaining a control hull or growing a projected
//! vertex list stops sampling. Only a geometric decline permits refinement.

use crate::bezier_offset::algebraic_chord_endpoint_bounds_refined;
use crate::bezier_parameter::BezierParameterRefinement2;
use crate::policy::{
    check_curve_work, curve_result_with_work, optional_predicate, optional_specialization,
    require_projection,
};
use crate::{
    BezierParallel2, BezierParameter2, BezierSplitFragment2, BezierSubcurve2, CircularArc2,
    Classification, Contour2, Curve2, CurveContext, CurveError, CurveOutcome, CurveParameter2,
    CurvePath2, CurvePoint2, CurveRegion2, CurveRegionBoundaryLoop2, CurveRegionProfile2,
    CurveResult, CurveString2, Point2, Segment2,
};
use hyperreal::Real;
use std::ops::ControlFlow;

/// Exact enclosure tests shared by the finite path samplers.
#[path = "finite_projection_capsule.rs"]
mod capsule;
#[cfg(test)]
#[path = "finite_projection_chart_tests.rs"]
mod chart_tests;
#[path = "finite_projection_polynomial.rs"]
mod polynomial;

/// Options for projecting native curves to binary64 polylines.
///
/// The requested distance controls sampling. Its interpretation depends
/// on the carrier. Native strings round line endpoints directly, Bézier
/// spans test their control hulls and selected semicircles estimate arc
/// height in binary64. None of these operations certifies the topology
/// of the emitted vertices.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FiniteProjectionOptions {
    /// Requested maximum distance from a curve to its display chords.
    chord_error: f64,
    /// Maximum emitted edges per circular segment of a native string or contour.
    arc_chord_limit: usize,
    /// Maximum polynomial subdivision level, with the root at zero.
    polynomial_max_depth: usize,
    /// Maximum number of polynomial parameter boxes visited across a path.
    polynomial_max_boxes: usize,
}

/// Finite `f64` polyline emitted from a native curve object.
#[derive(Clone, Debug, PartialEq)]
pub struct FinitePolyline2 {
    /// Projected binary64 coordinates in traversal order.
    points: Vec<[f64; 2]>,
    /// Tolerance requested by the caller, in the same units as the coordinates.
    chord_error: f64,
    /// Whether the vertices represent a closed traversal.
    closed: bool,
}

/// A finite material ring and the finite hole rings owned by it.
///
/// Exact profile projection obtains hole ownership from region topology. Display
/// projection can also assign holes by projected winding and containment when
/// the exact profile query is undecided. This carrier stores the resulting rings.
#[derive(Clone, Debug, PartialEq)]
pub struct FiniteRegionProfile2 {
    /// Projected outer boundary of this connected material component.
    material: FinitePolyline2,
    /// Projected boundaries of the holes assigned to that component.
    holes: Vec<FinitePolyline2>,
}

impl FiniteProjectionOptions {
    /// Constructs projection options with a positive finite chord-error budget.
    pub fn try_new(chord_error: f64) -> CurveResult<Self> {
        if chord_error.is_finite() && chord_error > 0.0 {
            Ok(Self {
                chord_error,
                arc_chord_limit: 65_536,
                polynomial_max_depth: 128,
                polynomial_max_boxes: 65_536,
            })
        } else {
            Err(CurveError::InvalidFiniteProjectionOptions)
        }
    }

    /// Limit the number of chords emitted per circular segment by
    /// [`CurveString2::project_to_finite_polyline`] and [`Contour2::project_to_finite_ring`].
    /// The default is 65,536. An arc requiring more chords fails the projection.
    /// The independent subdivision depth limit is 32 per rational chart.
    pub const fn with_arc_chord_limit(mut self, chords: usize) -> Self {
        self.arc_chord_limit = chords;
        self
    }

    /// Bounds polynomial graph projection by subdivision depth and total
    /// attempted parameter boxes per path. Zero permits a denied-budget probe.
    /// Defaults are depth 128 and 65,536 boxes. Selected-point enclosures use
    /// at most 512 refinement steps per attempt; shared solver budgets also
    /// apply. These limits do not bound coefficient arithmetic or heap bytes.
    pub const fn with_polynomial_subdivision_limits(mut self, depth: usize, boxes: usize) -> Self {
        self.polynomial_max_depth = depth;
        self.polynomial_max_boxes = boxes;
        self
    }

    /// Returns the maximum requested chord error.
    pub const fn chord_error(&self) -> f64 {
        self.chord_error
    }
}

impl FinitePolyline2 {
    /// Pairs the sampled vertices with the requested tolerance and closure flag.
    fn new(points: Vec<[f64; 2]>, chord_error: f64, closed: bool) -> Self {
        Self {
            points,
            chord_error,
            closed,
        }
    }

    /// Returns the finite projected vertices.
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// Consumes the projection and returns finite vertices.
    pub fn into_points(self) -> Vec<[f64; 2]> {
        self.points
    }

    /// Returns the chord-error budget requested for this projection.
    pub const fn chord_error(&self) -> f64 {
        self.chord_error
    }

    /// Report whether projection treated the traversal as closed.
    /// Contours and region rings request closure. A [`CurvePath2`] checks
    /// its source seam under the active policy. A [`CurveString2`] projects
    /// as an open sequence even if its endpoints coincide. Distinct
    /// endpoints can also round to the same pair.
    pub const fn is_closed(&self) -> bool {
        self.closed
    }

    /// Measure the signed area of the emitted vertices with an implicit
    /// closing edge, even for an open traversal. See [`finite_ring_signed_area`]
    /// for duplicate handling, rounding and possible failures. For native
    /// measurements use [`Contour2::signed_area`] or [`CurveRegion2::filled_area`].
    pub fn signed_ring_area(&self) -> CurveResult<f64> {
        finite_ring_signed_area(&self.points)
    }

    /// Average the emitted vertices with [`finite_polyline_vertex_centroid`].
    /// An empty projection has no mean. A singleton contributes once even if
    /// several source points rounded to that vertex. Reject nonfinite sums.
    pub fn vertex_centroid(&self) -> CurveResult<Option<[f64; 2]>> {
        finite_polyline_vertex_centroid(&self.points)
    }
}

impl FiniteRegionProfile2 {
    /// Collects a projected material boundary with its assigned hole rings.
    fn new(material: FinitePolyline2, holes: Vec<FinitePolyline2>) -> Self {
        Self { material, holes }
    }

    /// Returns the projected material ring.
    pub const fn material(&self) -> &FinitePolyline2 {
        &self.material
    }

    /// Returns the projected hole rings owned by the material ring.
    pub fn holes(&self) -> &[FinitePolyline2] {
        &self.holes
    }

    /// Subtract the sum of absolute projected hole areas from the absolute
    /// projected material area. Propagate each [`FinitePolyline2::signed_ring_area`]
    /// failure and reject nonfinite sums or differences. Rounding or lossy
    /// grouping can give zero or a negative result. This measurement does
    /// not validate nesting. Use [`CurveRegion2::filled_area`] for native area.
    pub fn projected_filled_area(&self) -> CurveResult<f64> {
        let material = self.material.signed_ring_area()?.abs();
        let holes = self.holes.iter().try_fold(0.0, |sum, hole| {
            let next = sum + hole.signed_ring_area()?.abs();
            next.is_finite()
                .then_some(next)
                .ok_or(CurveError::NonFiniteProjectionPoint)
        })?;
        let area = material - holes;
        area.is_finite()
            .then_some(area)
            .ok_or(CurveError::NonFiniteProjectionPoint)
    }
}

impl CurveRegionProfile2<'_> {
    /// Sample curved interiors while retaining exact line members and native
    /// endpoints. Reusing this profile requires a policy compatible with the
    /// normalization and hole-ownership decisions that selected it.
    ///
    /// Each certified join uses one endpoint representation. A native
    /// endpoint keeps its exact coordinates in the returned contour even
    /// when sampling its incident curve required a finite projection.
    /// Nonlinear interiors and endpoints without native coordinates use the
    /// existing finite projection. This is a sampled modeling boundary, not an
    /// exact representation of the source curves or a topology/error certificate.
    /// Consumers must retain the sampling and coordinate-projection qualification.
    /// Denied work or storage for fragments, joins, promoted sample points,
    /// output segments or holes blocks the entire result.
    pub fn sample_to_linear_contours(
        &self,
        options: &FiniteProjectionOptions,
    ) -> crate::ExactCurveResult<(Contour2, Vec<Contour2>)> {
        crate::policy::resolve_certified_operation(&crate::policy::principal_context(), |policy| {
            let operation = crate::CurveOperation2::Evaluation;
            crate::ExactCurveError::decided(operation, crate::policy::decided_after_work(()))?;
            self.replay_ownership(operation, policy)?;
            let material = sample_modeling_loop(self.material(), options, policy)?;
            let holes = crate::ExactCurveError::decided(
                operation,
                crate::storage::collect_exact(
                    self.holes()
                        .iter()
                        .map(|boundary| sample_modeling_loop(boundary, options, policy)),
                )?,
            )?;
            crate::ExactCurveError::decided(
                operation,
                crate::policy::decided_after_work((material, holes)),
            )
        })
        .map(CurveOutcome::into_value)
    }
}

/// Sample nonlinear interiors, joining each fragment to its neighbor at one shared
/// endpoint representation. Propagate unproved joins and finite sampling failures.
fn sample_modeling_loop(
    boundary: &CurveRegionBoundaryLoop2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
) -> crate::ExactCurveResult<Contour2> {
    use crate::bezier_region::{
        curve_fragment_endpoint_point, retained_line_fragment_segment, retained_native_line_point,
    };
    use crate::{CurveOperation2, ExactCurveError, UncertaintyReason};

    let invalid = |cause| ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause);
    boundary.replay_connectivity(policy)?;
    let fragments = boundary.fragments();
    let mut lines = ExactCurveError::decided(
        CurveOperation2::Evaluation,
        crate::storage::workspace(fragments.len()),
    )?;
    let mut samples = ExactCurveError::decided(
        CurveOperation2::Evaluation,
        crate::storage::workspace(fragments.len()),
    )?;
    for fragment in fragments {
        let line = match retained_line_fragment_segment(fragment, policy).map_err(invalid)? {
            Classification::Decided(line) => Some(line),
            Classification::Uncertain(UncertaintyReason::Unsupported) => None,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Evaluation,
                    reason,
                ));
            }
        };
        let mut points = Vec::new();
        if line.is_none() {
            append_curve_fragment_samples(&mut points, fragment, options, policy, usize::MAX)
                .map_err(invalid)?;
        }
        lines.push(line);
        samples.push(points);
    }
    let native_endpoint = |index: usize, start| -> crate::ExactCurveResult<Option<Point2>> {
        let operation = CurveOperation2::Evaluation;
        let endpoint =
            curve_fragment_endpoint_point(&fragments[index], start, policy).map_err(invalid)?;
        let Some(point) =
            ExactCurveError::decided(operation, crate::policy::optional_specialization(endpoint))?
        else {
            return Ok(None);
        };
        let native = retained_native_line_point(&point, policy).map_err(invalid)?;
        ExactCurveError::decided(operation, crate::policy::optional_predicate(native))
    };
    let finite_to_native = |[x, y]: [f64; 2]| -> crate::ExactCurveResult<Point2> {
        Point2::try_new(
            Real::try_from(x).map_err(|cause| invalid(cause.into()))?,
            Real::try_from(y).map_err(|cause| invalid(cause.into()))?,
        )
        .map_err(invalid)
    };
    // A joint is shared by both incident spans. Prefer a native point on either
    // side, including a line whose curved neighbour has a selected endpoint.
    let mut joints = ExactCurveError::decided(
        CurveOperation2::Evaluation,
        crate::storage::workspace(fragments.len()),
    )?;
    for index in 0..fragments.len() {
        let previous = (index + fragments.len() - 1) % fragments.len();
        let point = if let Some(line) = &lines[index] {
            line.start().clone()
        } else if let Some(line) = &lines[previous] {
            line.end().clone()
        } else if let Some(point) = native_endpoint(index, true)? {
            point
        } else if let Some(point) = native_endpoint(previous, false)? {
            point
        } else {
            let point = samples[index]
                .first()
                .or_else(|| samples[previous].last())
                .ok_or_else(|| invalid(CurveError::NonFiniteProjectionPoint))?;
            finite_to_native(*point)?
        };
        joints.push(point);
    }
    let mut segments = Vec::new();
    for index in 0..fragments.len() {
        let mut previous = joints[index].clone();
        // The first and last finite samples are endpoint projections. Replace
        // them with the shared authority, never epsilon-deduplicate it.
        let interior = samples[index]
            .iter()
            .skip(1)
            .take(samples[index].len().saturating_sub(2));
        for next in interior
            .map(|point| finite_to_native(*point))
            .chain(std::iter::once(Ok(
                joints[(index + 1) % joints.len()].clone()
            )))
        {
            let next = next?;
            if previous != next {
                let line = crate::LineSeg2::try_new(previous, next.clone()).map_err(invalid)?;
                ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    crate::storage::push(&mut segments, Segment2::Line(line)),
                )?;
            }
            previous = next;
        }
    }
    Contour2::try_new(segments).map_err(invalid)
}

/// Compute the signed binary64 shoelace area, closing the ring implicitly.
///
/// Validate every coordinate before collapsing adjacent duplicates and
/// omitting a repeated closing vertex. Fewer than three remaining vertices
/// give zero. Counterclockwise simple rings have positive orientation.
/// Cancellation, rounding and underflow can change the measured sign.
/// This statistic cannot certify the topology of the source.
///
/// Return [`CurveError::NonFiniteProjectionPoint`] for nonfinite input or
/// arithmetic overflow. Rings without adjacent duplicates are borrowed.
/// A refused normalization buffer or exhausted shared work scope returns
/// [`CurveError::Blocked`] with the specific reason.
pub fn finite_ring_signed_area(ring: &[[f64; 2]]) -> CurveResult<f64> {
    curve_result_with_work(|| {
        if ring.windows(2).any(|edge| edge[0] == edge[1]) {
            signed_area_of_vertices(&normalize_finite_ring_vertices(ring)?)
        } else {
            signed_area_of_vertices(checked_polyline_vertices(ring)?)
        }
    })
}

/// Sum consecutive edge determinants in traversal order, including the
/// final edge back to the first vertex. The caller has checked finiteness
/// and removed adjacent repeats and the explicit closing copy.
fn signed_area_of_vertices(ring: &[[f64; 2]]) -> CurveResult<f64> {
    if ring.len() < 3 {
        return Ok(0.0);
    }

    let mut area = 0.0;
    for edge in ring.windows(2) {
        area = checked_shoelace_sum(area, edge[0], edge[1])?;
    }
    if let (Some(first), Some(last)) = (ring.first(), ring.last()) {
        area = checked_shoelace_sum(area, *last, *first)?;
    }
    let area = 0.5 * area;
    area.is_finite()
        .then_some(area)
        .ok_or(CurveError::NonFiniteProjectionPoint)
}

/// Average the binary64 vertex coordinates in input order.
///
/// Return `Ok(None)` only for empty input. A singleton counts once.
/// Omit one repeated closing vertex and count all interior repetitions.
/// Each retained vertex has equal weight regardless of edge length.
/// The mean can lie outside a concave polygon. Nonfinite coordinates or overflow
/// during accumulation give [`CurveError::NonFiniteProjectionPoint`].
/// An exhausted shared work scope blocks publication, including `None`.
pub fn finite_polyline_vertex_centroid(points: &[[f64; 2]]) -> CurveResult<Option<[f64; 2]>> {
    curve_result_with_work(|| {
        // A closing copy compares equal to a retained first vertex.
        // Once a sum is infinite or NaN, no later binary64 addition
        // or division by the positive count can make it finite again.
        let vertices = without_closing_vertex(points);
        if vertices.is_empty() {
            return Ok(None);
        }
        let count = vertices.len() as f64;
        let (sum_x, sum_y) = vertices
            .iter()
            .fold((0.0, 0.0), |(x, y), point| (x + point[0], y + point[1]));
        let centroid = [sum_x / count, sum_y / count];
        centroid
            .iter()
            .all(|value| value.is_finite())
            .then_some(Some(centroid))
            .ok_or(CurveError::NonFiniteProjectionPoint)
    })
}

/// Validate finite coordinates, collapse consecutive duplicate vertices and remove a
/// repeated closing vertex. Reserve the full input bound after validation.
/// A refused buffer leaves the original slice unchanged.
pub(crate) fn normalize_finite_ring_vertices(ring: &[[f64; 2]]) -> CurveResult<Vec<[f64; 2]>> {
    let vertices = checked_polyline_vertices(ring)?;
    let mut normalized = require_projection(crate::storage::workspace(vertices.len()))?;
    for &point in vertices {
        if normalized.last() == Some(&point) {
            continue;
        }
        normalized.push(point);
    }
    if normalized.len() > 1 && normalized.first() == normalized.last() {
        normalized.pop();
    }
    Ok(normalized)
}

/// Omit one closing copy only when another vertex precedes it. Preserve
/// interior repetitions because each contributes to the vertex mean.
fn without_closing_vertex(points: &[[f64; 2]]) -> &[[f64; 2]] {
    match points.split_last() {
        Some((last, rest)) if rest.first() == Some(last) => rest,
        _ => points,
    }
}

/// Reject nonfinite coordinates, then borrow the vertices used for
/// measurement or further ring normalization.
fn checked_polyline_vertices(points: &[[f64; 2]]) -> CurveResult<&[[f64; 2]]> {
    for &[x, y] in points {
        if !x.is_finite() || !y.is_finite() {
            return Err(CurveError::NonFiniteProjectionPoint);
        }
    }
    Ok(without_closing_vertex(points))
}

/// Accumulate one oriented edge determinant, rejecting nonfinite intermediate sums.
fn checked_shoelace_sum(sum: f64, start: [f64; 2], end: [f64; 2]) -> CurveResult<f64> {
    let term = start[0] * end[1] - end[0] * start[1];
    let next = sum + term;
    next.is_finite()
        .then_some(next)
        .ok_or(CurveError::NonFiniteProjectionPoint)
}

impl CurveString2 {
    /// Projects this curve string to a finite polyline for IO and display.
    ///
    /// Treat the string as open and coalesce adjacent equal display
    /// vertices. Lines emit rounded endpoints without a distance test.
    /// Arcs use rational circle charts and accept
    /// each chord when its error capsule contains the chart’s control hull.
    /// The arc and chord checks use strict predicates even inside a display preview.
    /// Subdivision reports exhaustion at depth 32 or on exceeding the selected
    /// chord limit (65,536 per arc by default). Exact topology uses the source segments.
    pub fn project_to_finite_polyline(
        &self,
        options: &FiniteProjectionOptions,
    ) -> CurveResult<FinitePolyline2> {
        project_curve_string(self, options, false)
    }
}

impl CurvePath2 {
    /// Projects a full higher-order path to a finite polyline.
    ///
    /// Bézier spans use their affine control hull, and procedural parallels
    /// use whole-interval bounds in the source chart. Each accepted hull lies
    /// within the requested distance of the actual binary64 segment. Reaching
    /// the subdivision cap returns a typed evaluation blocker. Selected Bézier
    /// trims can use a display representative of an isolated endpoint.
    /// Selected semicircles use a binary64 estimate of arc height above
    /// the chord, with three quarters of the tolerance for this estimate
    /// and a depth limit of 32. That estimate does not certify rounding
    /// of the emitted vertices. The original path retains its exact
    /// sources and parameters. Refinement
    /// may retry an inconclusive geometric bound. Denied work or storage
    /// stops the projection even when another representative might fit.
    ///
    /// Projection first replays connectivity and closure. A denied work
    /// request or unavailable endpoint witness blocks evaluation before
    /// sampling. An undecided scalar sign at the closing seam keeps the
    /// topology diagnostic for that ambiguity.
    #[inline]
    pub fn project_to_finite_polyline(
        &self,
        options: &FiniteProjectionOptions,
    ) -> crate::ExactCurveResult<FinitePolyline2> {
        self.project_to_finite_polyline_with_policy(options, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
    }

    /// [`Self::project_to_finite_polyline`] under an explicit predicate policy.
    pub(crate) fn project_to_finite_polyline_with_policy(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<FinitePolyline2>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.project_to_finite_polyline_raw(options, attempt)
        })
    }

    /// Projects every span without a consumer-imposed segment limit.
    fn project_to_finite_polyline_raw(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<FinitePolyline2> {
        self.project_with_segment_limit(options, policy, usize::MAX)
            .map(|result| result.expect("an addressable polyline fits the unlimited segment count"))
    }

    /// Returns the complete projection or `None` after more than the allowed
    /// number of successive finite segments have been produced. A rejected
    /// prefix remains local. Bézier, parallel and selected semicircle
    /// subdivision can stop inside a span.
    pub(crate) fn project_with_segment_limit(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
        limit: usize,
    ) -> CurveResult<Option<FinitePolyline2>> {
        require_projection(
            crate::curve::validate_curve_path_connectivity(self, policy)
                .map_err(projection_error)?,
        )?;
        let closed = match crate::curve::curve_path_is_closed(self, policy) {
            // Preserve the existing diagnostic for an unresolved symbolic
            // seam. A denied proof or unavailable image has its own cause.
            Classification::Uncertain(crate::UncertaintyReason::RealSign) => {
                return Err(CurveError::Topology(
                    "finite path projection could not decide closure: RealSign".into(),
                ));
            }
            decision => require_projection(decision)?,
        };
        let mut points = require_projection(crate::storage::workspace(self.curves().len() + 1))?;
        let mut polynomial_boxes = 0;
        for curve in self.curves() {
            if let Some(branch) = curve.polynomial_branch() {
                polynomial::append(
                    &mut points,
                    curve,
                    branch,
                    options,
                    policy,
                    &mut polynomial_boxes,
                )?;
            } else if let Some(spans) = curve
                .restricted_source_spans(policy, crate::CurveOperation2::Evaluation)
                .map_err(projection_error)?
            {
                for span in spans {
                    append_curve_fragment_samples(
                        &mut points,
                        &span.fragment,
                        options,
                        policy,
                        limit,
                    )?;
                    if points.len().saturating_sub(1) > limit {
                        return Ok(None);
                    }
                }
            } else if let Some(fragment) = curve.retained_fragment() {
                append_curve_fragment_samples(&mut points, fragment, options, policy, limit)?;
            } else {
                let fragments = curve
                    .native_bezier_fragments_for_operation(
                        policy,
                        crate::CurveOperation2::Evaluation,
                    )
                    .map_err(projection_error)?;
                for fragment in fragments {
                    append_bezier_subcurve_samples(
                        &mut points,
                        fragment.native_curve(),
                        options,
                        policy,
                        limit,
                        0,
                        None,
                    )?;
                }
            }
            if points.len().saturating_sub(1) > limit {
                return Ok(None);
            }
        }
        if closed {
            close_ring(&mut points);
        }
        Ok(Some(FinitePolyline2::new(
            points,
            options.chord_error,
            closed,
        )))
    }
}

impl CurveRegion2 {
    /// Replay the decisions that selected or removed boundaries before any export.
    fn replay_projection_topology(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        crate::ExactCurveError::classify_result(
            self.validate_regularized_topology_replay(crate::CurveOperation2::Evaluation, policy),
        )
    }

    /// Export supported boundary loops as connected Bézier and line paths.
    ///
    /// Replays the source normalization before reading even an empty boundary.
    /// Materialized Béziers retain their family. Selected Bézier trims can use
    /// finite parameter representatives and algebraic chords require a native
    /// line. Other fragment families currently return an unsupported blocker.
    /// The projected joins describe the export geometry. A refused trim
    /// or endpoint reconstruction blocks evaluation with its original reason.
    #[inline]
    pub fn project_to_finite_curve_paths(&self) -> crate::ExactCurveResult<Vec<CurvePath2>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Evaluation,
            self.project_to_finite_curve_paths_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::project_to_finite_curve_paths`] under an explicit predicate policy.
    pub(crate) fn project_to_finite_curve_paths_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<CurvePath2>>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.project_to_finite_curve_paths_raw(attempt)
        })
    }

    /// Check the source topology receipt before projecting each surviving loop.
    #[inline]
    fn project_to_finite_curve_paths_raw(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurvePath2>>> {
        decided!(self.replay_projection_topology(policy)?, Ok);
        let mut paths = decided!(crate::storage::workspace(self.boundary_loops().len()), Ok);
        for boundary in self.boundary_loops() {
            let Some(path) = project_curve_region_loop_to_curve_path(boundary, policy)? else {
                return Ok(Classification::Uncertain(
                    crate::UncertaintyReason::Unsupported,
                ));
            };
            paths.push(path);
        }
        Ok(crate::policy::decided_after_work(paths))
    }

    /// Projects retained higher-order region loops into material profiles.
    ///
    /// Replays the source normalization, including for an empty region. When
    /// native ownership succeeds, its material and hole indices select the
    /// projected rings. Only a geometric decline permits grouping by
    /// projected winding and containment. Denied work or storage blocks
    /// evaluation. For simple projected rings without crossings the
    /// fallback tests a point on each hole boundary against the material
    /// rings. The smallest enclosing absolute area wins, with ties in
    /// traversal order. Zero measured orientation, unresolved coincident
    /// boundaries and nonfinite arithmetic fail grouping. This binary64
    /// heuristic cannot certify native nesting or detect every crossing
    /// introduced by sampling. For native ownership use
    /// [`Self::project_to_finite_profiles_exact`].
    /// The active policy governs native predicates and their certainty.
    #[inline]
    pub fn project_to_finite_profiles(
        &self,
        options: &FiniteProjectionOptions,
    ) -> crate::ExactCurveResult<Vec<FiniteRegionProfile2>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Evaluation,
            self.project_to_finite_profiles_with_policy(
                options,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::project_to_finite_profiles`] under an explicit predicate policy.
    pub(crate) fn project_to_finite_profiles_with_policy(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<FiniteRegionProfile2>>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.project_to_finite_profiles_raw(options, attempt)
        })
    }

    /// Group finite rings by native ownership or, for a decided filled side, projected nesting.
    pub(crate) fn project_to_finite_profiles_raw(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<FiniteRegionProfile2>>> {
        self.project_grouped_profiles(options, policy, false)
    }

    /// Sample the boundary into finite rings grouped by native material and hole ownership.
    ///
    /// Source normalization and native ownership must be admissible under the
    /// calling policy. An authorized approximate decision contributes to the
    /// operation receipt. If native grouping is undecided, its blocker propagates.
    /// The returned coordinates are finite display representatives.
    #[inline]
    pub fn project_to_finite_profiles_exact(
        &self,
        options: &FiniteProjectionOptions,
    ) -> crate::ExactCurveResult<Vec<FiniteRegionProfile2>> {
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Evaluation,
            self.project_to_finite_profiles_exact_with_policy(
                options,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::project_to_finite_profiles_exact`] under an explicit predicate policy.
    pub(crate) fn project_to_finite_profiles_exact_with_policy(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Vec<FiniteRegionProfile2>>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.project_to_finite_profiles_exact_raw(options, attempt)
        })
    }

    /// Project each surviving ring and require native ownership to assemble it into a profile.
    pub(crate) fn project_to_finite_profiles_exact_raw(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<FiniteRegionProfile2>>> {
        self.project_grouped_profiles(options, policy, true)
    }

    /// Replay normalization, sample each loop once, then decide ownership.
    /// Both exports use native grouping when available. Only the display
    /// export may request projected grouping after a geometric decline.
    fn project_grouped_profiles(
        &self,
        options: &FiniteProjectionOptions,
        policy: &CurveContext,
        require_native: bool,
    ) -> CurveResult<Classification<Vec<FiniteRegionProfile2>>> {
        decided!(self.replay_projection_topology(policy)?, Ok);
        if self.is_empty() {
            return Ok(crate::policy::decided_after_work(Vec::new()));
        }
        let projected = self
            .boundary_loops()
            .iter()
            .map(|boundary| project_curve_region_loop(boundary, options, policy).map(Some));
        let mut rings = decided!(crate::storage::collect_exact(projected)?, Ok);
        let native = self.boundary_profiles_raw(policy)?;
        let profiles = if require_native {
            crate::policy::classification_after_work(native).map(Some)
        } else {
            optional_predicate(native)
        };
        let profiles = decided!(profiles, Ok);
        if let Some(profiles) = profiles {
            // Native ownership partitions the boundary indices. Move each
            // vertex list once, retaining the native profile and hole order.
            let mut take_ring = |index: usize| {
                rings.get_mut(index).and_then(Option::take).ok_or_else(|| {
                    CurveError::Topology("missing or repeated projected boundary index".into())
                })
            };
            let mut grouped = decided!(crate::storage::workspace(profiles.len()), Ok);
            for profile in profiles {
                let material = take_ring(profile.material_loop_index())?;
                let holes = decided!(
                    crate::storage::collect_exact(
                        profile
                            .hole_loop_indices()
                            .iter()
                            .copied()
                            .map(&mut take_ring),
                    )?,
                    Ok
                );
                grouped.push(FiniteRegionProfile2::new(material, holes));
            }
            if rings.iter().any(Option::is_some) {
                return Err(CurveError::Topology("unassigned projected boundary".into()));
            }
            return Ok(crate::policy::decided_after_work(grouped));
        }
        let filled_sides = decided!(self.filled_side_is_left_raw(policy)?, Ok);
        group_display_rings(rings, filled_sides)
    }
}

/// Classify projected loops by signed area and the retained filled side.
/// Preserve encounter order for material rings, holes and equal-area ties.
/// A collapsed projection has no orientation. Test containment on
/// the hole boundary so an island inside it cannot claim the hole.
fn group_display_rings(
    rings: Vec<Option<FinitePolyline2>>,
    filled_sides: &[bool],
) -> CurveResult<Classification<Vec<FiniteRegionProfile2>>> {
    if rings.len() != filled_sides.len() {
        return Err(CurveError::Topology(
            "projected boundary count disagrees with filled sides".into(),
        ));
    }
    let mut profiles = Vec::new();
    let mut holes = Vec::new();
    for (ring, &left) in rings.into_iter().zip(filled_sides) {
        let ring = ring.ok_or_else(|| CurveError::Topology("missing projected boundary".into()))?;
        let area = ring.signed_ring_area()?;
        if area == 0.0 {
            return Err(CurveError::Topology(
                "projected boundary has no orientation".into(),
            ));
        }
        if (area > 0.0) == left {
            decided!(
                crate::storage::push(&mut profiles, FiniteRegionProfile2::new(ring, Vec::new())),
                Ok
            );
        } else {
            decided!(crate::storage::push(&mut holes, ring), Ok);
        }
    }
    for hole in holes {
        let mut owner = None;
        let mut smallest = f64::INFINITY;
        for profile in &mut profiles {
            let material = profile.material.points();
            if display_ring_encloses_hole(material, hole.points())? {
                let area = profile.material.signed_ring_area()?.abs();
                if area < smallest {
                    smallest = area;
                    owner = Some(profile);
                }
            }
        }
        let owner = owner.ok_or_else(|| {
            CurveError::Topology("projected curved-region hole has no material owner".into())
        })?;
        decided!(crate::storage::push(&mut owner.holes, hole), Ok);
    }
    Ok(crate::policy::decided_after_work(profiles))
}

/// Preserve typed uncertainty and domain errors across the projection boundary.
fn projection_error(error: crate::ExactCurveError) -> CurveError {
    match error {
        crate::ExactCurveError::Blocked(blocker) => CurveError::Blocked {
            reason: blocker.reason(),
        },
        crate::ExactCurveError::Invalid { cause, .. } => cause,
    }
}

/// Project supported fragments and use the preceding end as each exported join.
/// Reuse a structurally connected materialized cycle directly. Return `None`
/// for an unavailable geometric conversion. Keep storage and work refusals
/// distinct so that they reach the caller as evaluation blockers.
fn project_curve_region_loop_to_curve_path(
    boundary: &CurveRegionBoundaryLoop2,
    policy: &CurveContext,
) -> CurveResult<Option<CurvePath2>> {
    let finish = |curves| {
        CurvePath2::try_new_raw(curves, policy)
            .map(Some)
            .map_err(projection_error)
    };
    let fragments = boundary.fragments();
    let fully_materialized = !fragments.is_empty()
        && fragments
            .iter()
            .all(|fragment| matches!(fragment, BezierSplitFragment2::Materialized { .. }));
    let structurally_connected = fully_materialized
        && fragments
            .iter()
            .zip(fragments.iter().cycle().skip(1))
            .all(|(left, right)| match (left, right) {
                (
                    BezierSplitFragment2::Materialized {
                        curve: left_curve, ..
                    },
                    BezierSplitFragment2::Materialized {
                        curve: right_curve, ..
                    },
                ) => {
                    projection_points_are_structurally_equal(left_curve.end(), right_curve.start())
                }
                _ => unreachable!("the materialized fast path checked every fragment"),
            });
    if structurally_connected {
        let mut curves = require_projection(crate::storage::workspace(fragments.len()))?;
        for fragment in fragments {
            let BezierSplitFragment2::Materialized { curve, .. } = fragment else {
                unreachable!("the materialized fast path checked every fragment");
            };
            curves.push(Curve2::try_from(crate::CurveGeometry2::from_bezier(
                curve.clone(),
            ))?);
        }
        return CurvePath2::from_structurally_closed_curves(curves).map(Some);
    }
    if fully_materialized {
        for (left, right) in fragments.iter().zip(fragments.iter().cycle().skip(1)) {
            let (
                BezierSplitFragment2::Materialized {
                    curve: left_curve, ..
                },
                BezierSplitFragment2::Materialized {
                    curve: right_curve, ..
                },
            ) = (left, right)
            else {
                unreachable!("the materialized connectivity path checked every fragment");
            };
            match crate::classify::is_zero(
                &left_curve.end().distance_squared(right_curve.start()),
                policy,
            ) {
                Some(true) => {}
                Some(false) => {
                    return Err(CurveError::Topology(
                        "materialized finite curve projection contains a disconnected join".into(),
                    ));
                }
                None => {
                    check_curve_work()?;
                    return Ok(None);
                }
            }
        }
    }

    // Pieces of the projected loop: Bezier subcurves, plus line segments for
    // chords whose endpoints are exact points.
    /// Display support with endpoints available for a shared cyclic join.
    enum Piece {
        /// Native or display-trimmed Bézier span.
        Bezier(
            /// Traversal-oriented span before replacing the displayed join.
            BezierSubcurve2,
        ),
        /// Chord with native endpoints.
        Line(
            /// Directed line before choosing the shared displayed start.
            crate::LineSeg2,
        ),
    }
    let mut subcurves = require_projection(crate::storage::workspace(fragments.len()))?;
    for fragment in fragments {
        let curve = match fragment {
            BezierSplitFragment2::Polynomial(_) => return Ok(None),
            BezierSplitFragment2::Materialized { curve, .. } => Piece::Bezier(curve.clone()),
            BezierSplitFragment2::RetainedBezier {
                reversed,
                start,
                end,
                source_curve: source,
                ..
            } => {
                let (start, end) = finite_parameter_pair(start, end, policy)?;
                let Some(curve) = require_projection(optional_predicate(finite_display_subcurve(
                    source, &start, &end, policy,
                )?))?
                else {
                    return Ok(None);
                };
                Piece::Bezier(if *reversed { curve.reversed()? } else { curve })
            }
            BezierSplitFragment2::AlgebraicChord(chord) => match chord.exact_line() {
                Some(line) => Piece::Line(line),
                None => return Ok(None),
            },
            BezierSplitFragment2::AnalyticParallel(_)
            | BezierSplitFragment2::AlgebraicCuspSemicircle(_) => return Ok(None),
            BezierSplitFragment2::SelectedFiber(_) => return Ok(None),
        };
        subcurves.push(curve);
    }
    // Keep only the preceding join. The last endpoint starts the cycle.
    let endpoint = |piece: &Piece| match piece {
        Piece::Bezier(curve) => curve.end().clone(),
        Piece::Line(line) => line.end().clone(),
    };
    let Some(last) = subcurves.last() else {
        return Ok(None);
    };
    let mut previous = endpoint(last);
    let curves = require_projection(crate::storage::collect_exact(subcurves.into_iter().map(
        |piece| {
            let end = endpoint(&piece);
            let start = std::mem::replace(&mut previous, end.clone());
            match piece {
                Piece::Bezier(curve) => {
                    projected_subcurve_with_endpoints(curve, start, end).and_then(Curve2::try_from)
                }
                Piece::Line(_) => crate::LineSeg2::try_new(start, end)
                    .map_err(|_| {
                        CurveError::Topology(
                            "finite curve projection produced a degenerate line".into(),
                        )
                    })
                    .and_then(Curve2::try_from),
            }
        },
    ))?)?;
    finish(curves)
}

/// Recognize a shared point or equal represented coordinates without a sign predicate.
fn projection_points_are_structurally_equal(left: &Point2, right: &Point2) -> bool {
    if left.shares_storage(right) {
        return true;
    }
    if let (Some(left_x), Some(left_y), Some(right_x), Some(right_y)) = (
        left.x().exact_rational_ref(),
        left.y().exact_rational_ref(),
        right.x().exact_rational_ref(),
        right.y().exact_rational_ref(),
    ) {
        return left_x == right_x && left_y == right_y;
    }
    left == right
}

/// Materializes a display chart for ordered finite parameters. Inside the
/// unit interval rational spans keep their native subdivision and conic evidence.
/// Extensions use affine substitution, with a denominator proof on the supplied range.
fn finite_display_subcurve(
    source: &BezierSubcurve2,
    start: &Real,
    end: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierSubcurve2>> {
    if matches!(
        source,
        BezierSubcurve2::Rational(_) | BezierSubcurve2::RationalQuadratic(_)
    ) && crate::classify::in_closed_unit_interval(start, policy) == Some(true)
        && crate::classify::in_closed_unit_interval(end, policy) == Some(true)
    {
        source.subcurve_between_exact(start, end, policy)
    } else {
        source.subcurve_between_affine_exact(start, end, policy)
    }
}

/// Refine the two display representatives through 64 steps until their order is strictly
/// increasing. Report an invalid range if this fails.
fn finite_parameter_pair(
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<(Real, Real)> {
    check_curve_work()?;
    let mut start_refinement = BezierParameterRefinement2::new(start, policy);
    let mut end_refinement = BezierParameterRefinement2::new(end, policy);
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64] {
        let start = crate::storage::require_slots(start_refinement.refine_to(refinement_steps)?)?;
        let end = crate::storage::require_slots(end_refinement.refine_to(refinement_steps)?)?;
        let start = finite_parameter_representative(start, policy)?;
        let end = finite_parameter_representative(end, policy)?;
        let order = crate::classify::compare_reals(&start, &end, policy);
        check_curve_work()?;
        if order == Some(std::cmp::Ordering::Less) {
            return Ok((start, end));
        }
    }
    Err(CurveError::InvalidBezierRange)
}

/// Rebuild a displayed Bézier span with shared joins, preserving interior controls and
/// endpoint weights. Rational reconstruction can fail.
fn projected_subcurve_with_endpoints(
    curve: BezierSubcurve2,
    start: Point2,
    end: Point2,
) -> CurveResult<BezierSubcurve2> {
    Ok(match curve {
        BezierSubcurve2::Quadratic(curve) => BezierSubcurve2::Quadratic(
            crate::QuadraticBezier2::new(start, curve.control().clone(), end),
        ),
        BezierSubcurve2::Cubic(curve) => BezierSubcurve2::Cubic(crate::CubicBezier2::new(
            start,
            curve.control1().clone(),
            curve.control2().clone(),
            end,
        )),
        BezierSubcurve2::RationalQuadratic(curve) => {
            BezierSubcurve2::RationalQuadratic(crate::RationalQuadraticBezier2::try_new(
                start,
                curve.control().clone(),
                end,
                curve.start_weight().clone(),
                curve.control_weight().clone(),
                curve.end_weight().clone(),
            )?)
        }
        BezierSubcurve2::Rational(curve) => {
            let mut controls =
                require_projection(crate::storage::copy(curve.homogeneous_controls()))?;
            controls[0] =
                crate::HomogeneousControl2::from_affine(&start, controls[0].weight().clone());
            let last = controls
                .last_mut()
                .expect("rational Bezier controls are nonempty");
            *last = crate::HomogeneousControl2::from_affine(&end, last.weight().clone());
            let curve = require_projection(
                crate::RationalBezier2::from_homogeneous_controls_with_policy(
                    controls,
                    &CurveContext::STRICT,
                )?,
            )?;
            BezierSubcurve2::Rational(curve)
        }
    })
}

impl Contour2 {
    /// Projects this closed contour to a finite closed ring for IO and display.
    ///
    /// The contour itself remains authoritative for area, containment, and
    /// winding. This method only emits a finite boundary ring after all points
    /// can cross the API boundary as `f64`. Circular segments use the chord-error
    /// checks and resource limits of [`CurveString2::project_to_finite_polyline`].
    pub fn project_to_finite_ring(
        &self,
        options: &FiniteProjectionOptions,
    ) -> CurveResult<FinitePolyline2> {
        self.validate_connections(&crate::policy::principal_context())?;
        project_curve_string(self.curve_string(), options, true)
    }
}

/// Emit the first vertex and successive line endpoints or arc samples. For a previously
/// validated closed traversal, reuse the first projection at the end.
fn project_curve_string(
    curve: &CurveString2,
    options: &FiniteProjectionOptions,
    close: bool,
) -> CurveResult<FinitePolyline2> {
    let first = curve.start().ok_or(CurveError::EmptyCurveString)?;
    let mut points = require_projection(crate::storage::workspace(curve.len() + 1))?;
    push_if_new(&mut points, finite_point(first)?)?;

    for (index, segment) in curve.segments().iter().enumerate() {
        match segment {
            Segment2::Line(line) => {
                push_if_new(&mut points, finite_point(line.end())?)?;
            }
            Segment2::Arc(arc) => {
                let terminal = (close && index + 1 == curve.len()).then(|| points[0]);
                crate::with_strict_topology(|| {
                    append_arc_samples(&mut points, arc, options, terminal)
                })?;
            }
        }
    }

    if close {
        close_ring(&mut points);
    }

    Ok(FinitePolyline2::new(points, options.chord_error, close))
}

/// Check the retained junctions and sample the loop as one closed finite polyline.
fn project_curve_region_loop(
    boundary: &CurveRegionBoundaryLoop2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
) -> CurveResult<FinitePolyline2> {
    boundary
        .replay_connectivity(policy)
        .map_err(projection_error)?;
    if boundary
        .fragments()
        .iter()
        .any(|fragment| matches!(fragment, BezierSplitFragment2::Polynomial(_)))
    {
        // Keep polynomial boundaries in the same selected-curve projection
        // path, including its shared per-path budget and whole-arc certificates.
        let path = CurvePath2::try_new_raw(
            require_projection(crate::storage::copy(
                boundary.curves().map_err(projection_error)?,
            ))?,
            policy,
        )
        .map_err(projection_error)?;
        let projected = path.project_to_finite_polyline_raw(options, policy)?;
        if !projected.is_closed() {
            return Err(CurveError::Topology(
                "finite region projection requires a closed boundary path".into(),
            ));
        }
        return Ok(projected);
    }
    let mut points = require_projection(crate::storage::workspace(boundary.fragments().len() + 1))?;
    for fragment in boundary.fragments() {
        append_curve_fragment_samples(&mut points, fragment, options, policy, usize::MAX)?;
    }
    close_ring(&mut points);
    Ok(FinitePolyline2::new(points, options.chord_error, true))
}

/// Append one fragment. Subdivision can stop as soon as the emitted
/// edges exceed the caller's limit. Unlimited callers pass `usize::MAX`.
fn append_curve_fragment_samples(
    points: &mut Vec<[f64; 2]>,
    fragment: &BezierSplitFragment2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
    limit: usize,
) -> CurveResult<()> {
    match fragment {
        BezierSplitFragment2::Polynomial(_) => {
            return Err(CurveError::UnsupportedFiniteCurveProjection {
                family: crate::CurveFamily2::ImplicitPolynomial,
            });
        }
        BezierSplitFragment2::Materialized { curve, .. } => {
            append_bezier_subcurve_samples(points, curve, options, policy, limit, 0, None)?;
        }
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve: source,
            ..
        } => {
            let start = finite_sample_parameter_representative(start, source, options, policy)?;
            let end = finite_sample_parameter_representative(end, source, options, policy)?;
            let subcurve =
                require_projection(finite_display_subcurve(source, &start, &end, policy)?)?;
            let subcurve = if *reversed {
                subcurve.reversed()?
            } else {
                subcurve
            };
            append_bezier_subcurve_samples(points, &subcurve, options, policy, limit, 0, None)?;
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            append_analytic_parallel_samples(points, fragment, options, policy, limit)?;
        }
        BezierSplitFragment2::AlgebraicChord(chord) => {
            if points.is_empty() {
                push_if_new(
                    points,
                    finite_retained_point(chord.start(), options.chord_error, policy)?,
                )?;
            }
            push_if_new(
                points,
                finite_retained_point(chord.end(), options.chord_error, policy)?,
            )?;
        }
        BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
            append_algebraic_cusp_semicircle_samples(points, fragment, options, policy, limit)?;
        }
        BezierSplitFragment2::SelectedFiber(fragment) => {
            append_selected_fiber_samples(points, fragment, options, policy, limit)?;
        }
    }
    Ok(())
}

/// Closed enclosure and display representative for one exact or selected parameter.
struct FiniteParameterProjection2 {
    /// Inclusive lower bound in the source chart.
    lower: Real,
    /// Scalar used to construct a display anchor within the enclosure.
    value: Real,
    /// Inclusive upper bound in the same chart.
    upper: Real,
}

/// Refine a parameter in its own source chart and retain bounds beside its display anchor.
/// Selected fibers and recursive projective parameters provide their own
/// representatives. A Bézier bracket left unchanged by work exhaustion cannot
/// be published as the result of the requested refinement.
fn finite_region_parameter_projection(
    parameter: &CurveParameter2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> CurveResult<FiniteParameterProjection2> {
    check_curve_work()?;
    if let Some(parameter) = parameter.as_bezier_parameter() {
        let refined = crate::storage::require_slots(
            parameter
                .clone()
                .refined_isolating_interval(refinement_steps, policy)?,
        )?;
        check_curve_work()?;
        return Ok(match refined {
            BezierParameter2::Exact(value) => FiniteParameterProjection2 {
                lower: value.clone(),
                value: value.clone(),
                upper: value,
            },
            BezierParameter2::Algebraic(parameter) => {
                let lower = parameter.interval().start().clone();
                let upper = parameter.interval().end().clone();
                FiniteParameterProjection2 {
                    value: ((&lower + &upper) / Real::from(2_u8))?,
                    lower,
                    upper,
                }
            }
        });
    }
    if let Some(parameter) = parameter.as_polynomial_query() {
        let refined = require_projection(parameter.refined(refinement_steps, policy)?)?;
        let (lower, upper) = refined.isolating_bounds();
        // This representative is only consumed by the finite display sampler.
        // The selected query and its original guards remain authoritative.
        return Ok(FiniteParameterProjection2 {
            lower: lower.clone(),
            value: ((lower + upper) / Real::from(2_u8))?,
            upper: upper.clone(),
        });
    }
    let projection = if let Some(parameter) = parameter.as_recursive_projective() {
        parameter.finite_projection_interval(refinement_steps, policy)?
    } else if let Some(parameter) = parameter.as_selected_fiber() {
        parameter.finite_projection_interval(refinement_steps, policy)?
    } else {
        return Err(CurveError::Topology(
            "finite projection encountered a non-source selected parameter domain".into(),
        ));
    };
    let (lower, value, upper) = require_projection(projection)?;
    Ok(FiniteParameterProjection2 {
        lower,
        value,
        upper,
    })
}

/// Select a midpoint for a finite endpoint box once both projected widths fit the
/// sampling allowance. The rounding floor scales with each coordinate independently.
fn finite_endpoint_box_midpoint(
    minimum: [f64; 2],
    maximum: [f64; 2],
    chord_error: f64,
) -> Option<[f64; 2]> {
    let midpoint = [
        minimum[0].midpoint(maximum[0]),
        minimum[1].midpoint(maximum[1]),
    ];
    let fits = (0..2).all(|axis| {
        let resolution = f64::EPSILON * midpoint[axis].abs().max(1.0) * 8.0;
        maximum[axis] - minimum[axis] <= (chord_error * 0.125).max(resolution)
    });
    fits.then_some(midpoint)
}

/// Choose a binary64 display point from native coordinates or a refined endpoint box.
/// Accept a projected box when each width fits the larger of one eighth of the
/// chord error and eight machine epsilons scaled by that axis’s magnitude (at least one).
/// A lazy endpoint can fall back to its fragment enclosure after an ordinary decline.
/// Resource refusals stop refinement and leave the selection available for retry.
fn finite_retained_point(
    point: &CurvePoint2,
    chord_error: f64,
    policy: &CurveContext,
) -> CurveResult<[f64; 2]> {
    check_curve_work()?;
    if let Some(point) = point.coordinates() {
        return finite_point(point);
    }
    if let crate::CurvePointData2::Endpoint(endpoint) = &point.0
        && let Some(resolved) =
            require_projection(optional_specialization(endpoint.resolve(policy)?))?
    {
        return finite_retained_point(&resolved, chord_error, policy);
    }
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let bounds = match &point.0 {
            crate::CurvePointData2::AnalyticParallel(point) => {
                point.conservative_bounds_at_refinement(refinement_steps, policy)
            }
            _ => algebraic_chord_endpoint_bounds_refined(point, refinement_steps, policy),
        };
        let Some(bounds) = require_projection(optional_predicate(bounds))? else {
            continue;
        };
        let minimum = finite_point(bounds.min())?;
        let maximum = finite_point(bounds.max())?;
        if let Some(projected) = finite_endpoint_box_midpoint(minimum, maximum, chord_error) {
            return Ok(projected);
        }
    }
    Err(CurveError::Topology(
        "finite projection could not resolve a retained endpoint within its chord-error budget"
            .into(),
    ))
}

/// Resolves traversal endpoints and bounds the procedural support on its original chart.
fn append_analytic_parallel_samples(
    points: &mut Vec<[f64; 2]>,
    fragment: &crate::BezierParallelFragment2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
    limit: usize,
) -> CurveResult<()> {
    let endpoint = |parameter: &BezierParameter2| -> CurveResult<_> {
        if let Some(parameter) = parameter.scalar() {
            return require_projection(
                fragment
                    .parallel()
                    .point_at_with_policy(parameter, policy)?,
            )
            .map(CurvePoint2::from);
        }
        Ok(CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new(
            fragment.parallel().clone(),
            parameter.clone(),
            policy,
        )))
    };
    let source_start = endpoint(fragment.range().start())?;
    let source_end = endpoint(fragment.range().end())?;
    let (start, end) = if fragment.is_reversed() {
        (&source_end, &source_start)
    } else {
        (&source_start, &source_end)
    };
    let start = finite_retained_point(start, options.chord_error, policy)?;
    let end = finite_retained_point(end, options.chord_error, policy)?;
    let range_start = CurveParameter2::from(fragment.range().start().clone());
    let range_end = CurveParameter2::from(fragment.range().end().clone());
    append_retained_parallel_range_samples(
        points,
        fragment.parallel(),
        &range_start,
        &range_end,
        fragment.is_reversed(),
        start,
        end,
        options.chord_error,
        policy,
        limit,
    )
}

/// Keep the selected semicircle's lower bound, representative and upper bound
/// together. A denied or undecided refinement blocks this projection.
fn finite_cusp_parameter_projection(
    parameter: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> CurveResult<FiniteParameterProjection2> {
    check_curve_work()?;
    let (lower, value, upper) =
        require_projection(parameter.finite_projection_interval(refinement_steps, policy)?)?;
    Ok(FiniteParameterProjection2 {
        lower,
        value,
        upper,
    })
}

/// Compute the sine and cosine of half the sweep between two ordered
/// unit cuts. The chart doubles the angle of (1−t, t), so the determinant
/// of the two half-angle vectors is simply upper − lower. Subtract before
/// rounding to preserve a small separation near the end of the chart.
/// These display estimates carry no exact angular or incidence proof.
fn finite_cusp_half_angle(lower: &Real, upper: &Real) -> CurveResult<(f64, f64)> {
    let a = finite_display_scalar(lower)?;
    let b = finite_display_scalar(upper)?;
    let cross = finite_display_scalar(&(upper - lower))?;
    let dot = (1.0 - a) * (1.0 - b) + a * b;
    let norm = cross.hypot(dot);
    Ok((cross / norm, dot / norm))
}

/// Prefer retained traversal endpoints, refining separated parameter boxes for missing
/// endpoints. Commit only a successful traversal or the first oversized prefix
/// needed by a bounded caller. Discard failed attempts locally.
fn append_algebraic_cusp_semicircle_samples(
    points: &mut Vec<[f64; 2]>,
    fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
    limit: usize,
) -> CurveResult<()> {
    let finite_endpoint = |start_endpoint| -> CurveResult<Option<[f64; 2]>> {
        require_projection(optional_specialization(
            fragment.endpoint_point_evidence(start_endpoint, policy)?,
        ))?
        .as_ref()
        .map(|point| finite_retained_point(point, options.chord_error, policy))
        .transpose()
    };
    let retained_start = finite_endpoint(true)?;
    let retained_end = finite_endpoint(false)?;
    let radius = finite_display_scalar(&fragment.semicircle().radial_distance().abs())?;
    let remaining = limit.saturating_sub(points.len().saturating_sub(1));
    let mut last_error = None;
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let range_start =
            finite_cusp_parameter_projection(fragment.start_parameter(), refinement_steps, policy)?;
        let range_end =
            finite_cusp_parameter_projection(fragment.end_parameter(), refinement_steps, policy)?;
        let order = crate::classify::compare_reals(
            &range_start.upper,
            &range_end.lower,
            &CurveContext::STRICT,
        );
        check_curve_work()?;
        if order != Some(std::cmp::Ordering::Less) {
            continue;
        }
        let (start_range, end_range) = if fragment.is_reversed() {
            (&range_end, &range_start)
        } else {
            (&range_start, &range_end)
        };
        let projected_endpoint = |range: &FiniteParameterProjection2| -> CurveResult<Option<_>> {
            let (sine, _) = finite_cusp_half_angle(&range.lower, &range.upper)?;
            // The endpoint chord has length 2R sin(a) and gets one
            // eighth of the tolerance. Avoid doubling a large radius.
            if radius * sine.abs() > options.chord_error / 16.0 {
                return Ok(None);
            }
            let Some(point) = require_projection(optional_predicate(
                fragment
                    .semicircle()
                    .point_evidence_at(&range.value, policy)?,
            ))?
            else {
                return Ok(None);
            };
            finite_retained_point(&point, options.chord_error, policy).map(Some)
        };
        let start = match retained_start {
            Some(start) => start,
            None => match projected_endpoint(start_range)? {
                Some(start) => start,
                None => continue,
            },
        };
        let end = match retained_end {
            Some(end) => end,
            None => match projected_endpoint(end_range)? {
                Some(end) => end,
                None => continue,
            },
        };
        // Count edges from the vertex already emitted at the shared join.
        let start = points.last().copied().unwrap_or(start);
        let mut projected = require_projection(crate::storage::singleton(start))?;
        // Bisect inside both cuts. An outer endpoint box can still be
        // too wide for its adjacent chord even at the depth limit.
        let (first, last) = if fragment.is_reversed() {
            (&range_end.lower, &range_start.upper)
        } else {
            (&range_start.upper, &range_end.lower)
        };
        match append_cusp_parameter_samples(
            &mut projected,
            fragment,
            first,
            last,
            &range_start.lower,
            &range_end.upper,
            end,
            radius,
            options.chord_error,
            policy,
            remaining,
            0,
        ) {
            Ok(ControlFlow::Break(())) => {
                let exhausted = CurveError::Blocked {
                    reason: crate::UncertaintyReason::BudgetExhausted,
                };
                if range_start.lower == range_start.upper && range_end.lower == range_end.upper {
                    return Err(exhausted);
                }
                last_error = Some(exhausted);
            }
            Ok(ControlFlow::Continue(())) => {
                // Each caller appends consecutive spans of one validated
                // path, boundary, or source subdivision. Their shared exact
                // vertex already has a projection in `points`.
                let skip_start = usize::from(!points.is_empty());
                for point in projected.into_iter().skip(skip_start) {
                    push_if_new(points, point)?;
                }
                return Ok(());
            }
            // Tighter endpoint boxes can change the midpoint. Preserve that
            // retry for geometric declines, never for a denied proof.
            Err(error @ CurveError::Blocked { reason }) if !reason.is_resource_failure() => {
                last_error = Some(error);
            }
            Err(error @ CurveError::Topology(_)) => last_error = Some(error),
            Err(error) => return Err(error),
        }
    }
    Err(last_error.unwrap_or_else(|| {
        CurveError::Topology(
            "finite selected-circle projection could not separate its exact parameter endpoints"
                .into(),
        )
    }))
}

/// Bisect until the estimated sagitta fits three quarters of the chord
/// tolerance. Stop after the first excess edge. Break at depth 32
/// so the caller can refine any remaining endpoint brackets before
/// reporting exhaustion. Errors propagate independently of this limit.
#[allow(clippy::too_many_arguments)]
fn append_cusp_parameter_samples(
    points: &mut Vec<[f64; 2]>,
    fragment: &crate::BezierAlgebraicCuspSemicircleFragment2,
    start_parameter: &Real,
    end_parameter: &Real,
    bounds_lower: &Real,
    bounds_upper: &Real,
    end_point: [f64; 2],
    radius: f64,
    chord_error: f64,
    policy: &CurveContext,
    limit: usize,
    depth: usize,
) -> CurveResult<ControlFlow<()>> {
    /// Maximum number of bisections along one subdivision branch.
    const MAX_DEPTH: usize = 32;
    if points.len().saturating_sub(1) > limit {
        return Ok(ControlFlow::Continue(()));
    }
    let (sine, cosine) = finite_cusp_half_angle(bounds_lower, bounds_upper)?;
    // 1 − cos(a) = sin²(a)/(1 + cos(a)). For a half sweep in
    // [0, π/2] the denominator is at least one. Multiply by the
    // radius first so a tiny sine need not survive squaring alone.
    let sagitta = (radius * sine) * (sine / (1.0 + cosine));
    if sagitta <= chord_error * 0.75 {
        push_if_new(points, end_point)?;
        return Ok(ControlFlow::Continue(()));
    }
    if depth >= MAX_DEPTH {
        return Ok(ControlFlow::Break(()));
    }
    let midpoint = ((start_parameter + end_parameter) / Real::from(2_u8))?;
    let midpoint_evidence =
        require_projection(fragment.semicircle().point_evidence_at(&midpoint, policy)?)?;
    let midpoint_point = finite_retained_point(&midpoint_evidence, chord_error, policy)?;
    let increasing =
        match crate::classify::compare_reals(start_parameter, end_parameter, &CurveContext::STRICT)
        {
            Some(std::cmp::Ordering::Less) => true,
            Some(std::cmp::Ordering::Greater) => false,
            Some(std::cmp::Ordering::Equal) | None => {
                return Err(CurveError::Topology(
                    "finite selected-circle projection lost parameter ordering".into(),
                ));
            }
        };
    let (first_lower, first_upper, second_lower, second_upper) = if increasing {
        (bounds_lower, &midpoint, &midpoint, bounds_upper)
    } else {
        (&midpoint, bounds_upper, bounds_lower, &midpoint)
    };
    if let ControlFlow::Break(()) = append_cusp_parameter_samples(
        points,
        fragment,
        start_parameter,
        &midpoint,
        first_lower,
        first_upper,
        midpoint_point,
        radius,
        chord_error,
        policy,
        limit,
        depth + 1,
    )? {
        return Ok(ControlFlow::Break(()));
    }
    append_cusp_parameter_samples(
        points,
        fragment,
        &midpoint,
        end_parameter,
        second_lower,
        second_upper,
        end_point,
        radius,
        chord_error,
        policy,
        limit,
        depth + 1,
    )
}

/// Projects a selected rational fiber as a zero-distance parallel, or uses its retained
/// normal parallel directly. Both routes preserve the selected range and traversal.
fn append_selected_fiber_samples(
    points: &mut Vec<[f64; 2]>,
    fragment: &crate::bezier_split::BezierSelectedFiberFragment2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
    limit: usize,
) -> CurveResult<()> {
    let parallel = fragment.parallel_carrier()?;
    let start_point = finite_retained_point(fragment.start_point(), options.chord_error, policy)?;
    let end_point = finite_retained_point(fragment.end_point(), options.chord_error, policy)?;
    append_retained_parallel_range_samples(
        points,
        &parallel,
        fragment.range().start(),
        fragment.range().end(),
        fragment.is_reversed(),
        start_point,
        end_point,
        options.chord_error,
        policy,
        limit,
    )
}

/// Refines selected endpoint enclosures before publishing a traversal. A bounded
/// caller may receive a prefix containing one excess edge, which it discards.
#[allow(clippy::too_many_arguments)]
fn append_retained_parallel_range_samples(
    points: &mut Vec<[f64; 2]>,
    parallel: &BezierParallel2,
    range_start_parameter: &CurveParameter2,
    range_end_parameter: &CurveParameter2,
    reversed: bool,
    start_point: [f64; 2],
    end_point: [f64; 2],
    chord_error: f64,
    policy: &CurveContext,
    limit: usize,
) -> CurveResult<()> {
    // Bound every emitted segment against the actual shared start vertex.
    let start_point = points.last().copied().unwrap_or(start_point);
    let error = capsule::real(chord_error)?;
    let remaining = limit.saturating_sub(points.len().saturating_sub(1));
    let exact_endpoints = [range_start_parameter, range_end_parameter]
        .iter()
        .all(|p| matches!(p.as_bezier_parameter(), Some(BezierParameter2::Exact(_))));
    let mut oversized = None;
    let mut last_error = None;
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let range_start =
            finite_region_parameter_projection(range_start_parameter, refinement_steps, policy)?;
        let range_end =
            finite_region_parameter_projection(range_end_parameter, refinement_steps, policy)?;
        let order = crate::classify::compare_reals(
            &range_start.upper,
            &range_end.lower,
            &CurveContext::STRICT,
        );
        check_curve_work()?;
        if order != Some(std::cmp::Ordering::Less) {
            continue;
        }
        let (start_parameter, end_parameter) = if reversed {
            (&range_end.value, &range_start.value)
        } else {
            (&range_start.value, &range_end.value)
        };
        let mut projected = require_projection(crate::storage::singleton(start_point))?;
        match append_parallel_parameter_samples(
            &mut projected,
            parallel,
            start_parameter,
            end_parameter,
            &range_start.lower,
            &range_end.upper,
            start_point,
            end_point,
            &error,
            policy,
            remaining,
            0,
        ) {
            Ok(()) if projected.len().saturating_sub(1) > remaining && !exact_endpoints => {
                // A tighter enclosure of a selected endpoint can change the subdivision.
                // Retain the oversized prefix only to report the reached output limit
                // if none of the remaining enclosures admits a complete path.
                oversized = Some(projected);
            }
            Ok(()) => {
                // Each caller appends consecutive spans of one validated
                // path, boundary, or source subdivision. Their shared exact
                // vertex already has a projection in `points`.
                let skip_start = usize::from(!points.is_empty());
                for point in projected.into_iter().skip(skip_start) {
                    push_if_new(points, point)?;
                }
                return Ok(());
            }
            Err(
                error @ CurveError::Blocked {
                    reason: crate::UncertaintyReason::StorageUnavailable,
                },
            ) => return Err(error),
            Err(error @ (CurveError::Topology(_) | CurveError::Blocked { .. })) => {
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Err(CurveError::Blocked {
                        reason: crate::UncertaintyReason::BudgetExhausted,
                    });
                }
                if exact_endpoints {
                    return Err(error);
                }
                last_error = Some(error);
            }
            Err(error) => return Err(error),
        }
    }
    if let Some(projected) = oversized {
        let skip_start = usize::from(!points.is_empty());
        let suffix = projected.into_iter().skip(skip_start);
        require_projection(crate::storage::reserve_for_append(points, suffix.len()))?;
        points.extend(suffix);
        return Ok(());
    }
    Err(last_error.unwrap_or_else(|| {
        CurveError::Topology(
            "finite retained-parallel projection could not separate its exact parameter endpoints"
                .into(),
        )
    }))
}

/// Bounds the analytic normal image over the entire parameter interval, then certifies or bisects its chord.
#[allow(clippy::too_many_arguments)]
fn append_parallel_parameter_samples(
    points: &mut Vec<[f64; 2]>,
    parallel: &BezierParallel2,
    start_parameter: &Real,
    end_parameter: &Real,
    bounds_lower: &Real,
    bounds_upper: &Real,
    start_point: [f64; 2],
    end_point: [f64; 2],
    error: &Real,
    policy: &CurveContext,
    limit: usize,
    depth: usize,
) -> CurveResult<()> {
    /// Maximum number of bisections along one subdivision branch.
    const MAX_DEPTH: usize = 32;
    if points.len().saturating_sub(1) > limit {
        return Ok(());
    }
    let bounds = match parallel.finite_projection_bounds_over_parameter_interval(
        bounds_lower,
        bounds_upper,
        policy,
    ) {
        Classification::Decided(bounds) => Some(bounds),
        // A wide interval can contain zero in its denominator or speed
        // enclosure even when the retained branch is regular. Subdivision
        // tightens that enclosure; it never substitutes samples for a proof.
        Classification::Uncertain(crate::UncertaintyReason::Ordering) => None,
        Classification::Uncertain(reason) => {
            return Err(CurveError::Blocked { reason });
        }
    };
    if let Some(bounds) = bounds
        && capsule::contains_hull(
            capsule::corners(&bounds),
            start_point,
            end_point,
            error,
            &policy.strict_counterpart(),
        )?
    {
        push_if_new(points, end_point)?;
        return Ok(());
    }
    if depth >= MAX_DEPTH {
        return Err(CurveError::Blocked {
            reason: crate::UncertaintyReason::BudgetExhausted,
        });
    }

    let midpoint = ((start_parameter + end_parameter) / Real::from(2_u8))?;
    let midpoint_point = match parallel.point_at_with_policy(&midpoint, policy)? {
        Classification::Decided(point) => finite_point(&point)?,
        Classification::Uncertain(reason) => {
            return Err(CurveError::Blocked { reason });
        }
    };
    let increasing =
        match crate::classify::compare_reals(start_parameter, end_parameter, &CurveContext::STRICT)
        {
            Some(std::cmp::Ordering::Less) => true,
            Some(std::cmp::Ordering::Greater) => false,
            Some(std::cmp::Ordering::Equal) | None => {
                return Err(CurveError::Topology(
                    "finite retained-parallel projection lost parameter ordering".into(),
                ));
            }
        };
    let (first_lower, first_upper, second_lower, second_upper) = if increasing {
        (bounds_lower, &midpoint, &midpoint, bounds_upper)
    } else {
        (&midpoint, bounds_upper, bounds_lower, &midpoint)
    };
    append_parallel_parameter_samples(
        points,
        parallel,
        start_parameter,
        &midpoint,
        first_lower,
        first_upper,
        start_point,
        midpoint_point,
        error,
        policy,
        limit,
        depth + 1,
    )?;
    append_parallel_parameter_samples(
        points,
        parallel,
        &midpoint,
        end_parameter,
        second_lower,
        second_upper,
        midpoint_point,
        end_point,
        error,
        policy,
        limit,
        depth + 1,
    )
}

/// Use the scalar directly or take the midpoint of the currently known isolating interval
/// for display.
fn finite_parameter_representative(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Real> {
    check_curve_work()?;
    if let Some(exact) = parameter.scalar() {
        return Ok(exact.clone());
    }
    let interval = require_projection(parameter.known_interval_with_policy(policy)?)?;
    Ok(((interval.start() + interval.end()) / Real::from(2_u8))?)
}

/// Return an exact parameter directly or select a display representative
/// from a refined isolator. Test the rounded affine hull on each axis.
/// An inconclusive interval, restriction or hull allows another attempt,
/// up to 512 subdivisions of the original isolator per attempt. A resource
/// stop blocks projection before any different midpoint can be selected.
fn finite_sample_parameter_representative(
    parameter: &BezierParameter2,
    source: &BezierSubcurve2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
) -> CurveResult<Real> {
    check_curve_work()?;
    if let Some(exact) = parameter.scalar() {
        return Ok(exact.clone());
    }
    for steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let refined = crate::storage::require_slots(
            parameter
                .clone()
                .refined_isolating_interval(steps, policy)?,
        )?;
        check_curve_work()?;
        if let Some(exact) = refined.scalar() {
            return Ok(exact.clone());
        }
        let Some(interval) = require_projection(optional_predicate(
            refined.known_interval_with_policy(policy)?,
        ))?
        else {
            continue;
        };
        let Some(subcurve) = require_projection(optional_predicate(finite_display_subcurve(
            source,
            interval.start(),
            interval.end(),
            policy,
        )?))?
        else {
            continue;
        };
        let Some(controls) =
            require_projection(subcurve.convex_hull_controls(&policy.strict_counterpart()))?
        else {
            continue;
        };
        let mut vertices = controls.iter();
        let mut minimum = finite_point(
            vertices
                .next()
                .expect("a Bézier hull contains both endpoints"),
        )?;
        let mut maximum = minimum;
        for point in vertices {
            let point = finite_point(point)?;
            for axis in 0..2 {
                minimum[axis] = minimum[axis].min(point[axis]);
                maximum[axis] = maximum[axis].max(point[axis]);
            }
        }
        if finite_endpoint_box_midpoint(minimum, maximum, options.chord_error).is_some() {
            return Ok(((interval.start() + interval.end()) / Real::from(2_u8))?);
        }
    }
    Err(CurveError::Topology(
        "finite projection could not resolve a retained parameter within its chord-error budget"
            .into(),
    ))
}

/// Test the finite chord against the affine hull when all weights share
/// a strict sign. Bisect geometric declines only. Propagate denied hull
/// storage, work exhaustion and the depth limit before publishing a polyline.
fn append_bezier_subcurve_samples(
    points: &mut Vec<[f64; 2]>,
    curve: &BezierSubcurve2,
    options: &FiniteProjectionOptions,
    policy: &CurveContext,
    limit: usize,
    depth: usize,
    terminal: Option<[f64; 2]>,
) -> CurveResult<()> {
    /// Maximum number of bisections along one subdivision branch.
    const MAX_DEPTH: usize = 32;
    check_curve_work()?;
    if points.len().saturating_sub(1) > limit {
        return Ok(());
    }
    let strict = policy.strict_counterpart();
    if let Some(controls) = require_projection(curve.convex_hull_controls(&strict))? {
        let start = match points.last() {
            Some(shared) => *shared,
            None => finite_point(curve.start())?,
        };
        let end = match terminal {
            Some(end) => end,
            None => finite_point(curve.end())?,
        };
        let error = capsule::real(options.chord_error)?;
        let fits = capsule::contains_hull(
            controls.iter().map(|p| (p.x(), p.y())),
            start,
            end,
            &error,
            &strict,
        )?;
        if require_projection(Classification::Decided(fits))? {
            if points.is_empty() {
                push_if_new(points, start)?;
            }
            push_if_new(points, end)?;
            return Ok(());
        }
    }
    if depth >= MAX_DEPTH {
        return Err(CurveError::Blocked {
            reason: crate::UncertaintyReason::BudgetExhausted,
        });
    }

    let half = (Real::one() / Real::from(2_u8))?;
    let left = require_projection(curve.subcurve_between_exact(&Real::zero(), &half, policy)?)?;
    let right = require_projection(curve.subcurve_between_exact(&half, &Real::one(), policy)?)?;
    append_bezier_subcurve_samples(points, &left, options, policy, limit, depth + 1, None)?;
    append_bezier_subcurve_samples(points, &right, options, policy, limit, depth + 1, terminal)
}

/// For noncrossing simple rings a point on the hole boundary away from
/// contact determines containment. Try the vertices first, then chord
/// midpoints if all vertices touch. Both rings repeat their first vertex.
/// Sampling and binary64 arithmetic limit this test to display grouping.
fn display_ring_encloses_hole(material: &[[f64; 2]], hole: &[[f64; 2]]) -> CurveResult<bool> {
    let midpoints = hole.windows(2).map(|edge| {
        [
            edge[0][0].midpoint(edge[1][0]),
            edge[0][1].midpoint(edge[1][1]),
        ]
    });
    for point in without_closing_vertex(hole)
        .iter()
        .copied()
        .chain(midpoints)
    {
        check_curve_work()?;
        match display_ring_location(material, point)? {
            crate::RegionPointLocation::Inside => return Ok(true),
            crate::RegionPointLocation::Outside => return Ok(false),
            crate::RegionPointLocation::Boundary => continue,
        }
    }
    Err(CurveError::Topology(
        "projected hole has no distinguishable boundary sample".into(),
    ))
}

/// Cast a horizontal ray across a closed projected ring. Include the
/// lower endpoint and exclude the upper when counting crossings, but
/// recognize contacts at either endpoint and on horizontal edges.
/// Reject nonfinite differences or intersections before toggling parity.
fn display_ring_location(
    ring: &[[f64; 2]],
    [x, y]: [f64; 2],
) -> CurveResult<crate::RegionPointLocation> {
    use crate::RegionPointLocation;
    let mut inside = false;
    for edge in ring.windows(2) {
        let [[ax, ay], [bx, by]] = [edge[0], edge[1]];
        if [ax, ay] == [x, y] || (ay == y && by == y && ax.min(bx) <= x && x <= ax.max(bx)) {
            return Ok(RegionPointLocation::Boundary);
        }
        if (ay > y) != (by > y) {
            let dy = by - ay;
            let crossing = (bx - ax) * (y - ay) / dy + ax;
            if !dy.is_finite() || !crossing.is_finite() {
                return Err(CurveError::NonFiniteProjectionPoint);
            }
            if x == crossing {
                return Ok(RegionPointLocation::Boundary);
            }
            if x < crossing {
                inside = !inside;
            }
        }
    }
    Ok(if inside {
        RegionPointLocation::Inside
    } else {
        RegionPointLocation::Outside
    })
}

/// Convert both coordinates for display, propagating failure on either axis.
fn finite_point(point: &Point2) -> CurveResult<[f64; 2]> {
    Ok([
        finite_display_scalar(point.x())?,
        finite_display_scalar(point.y())?,
    ])
}

/// Project one coordinate, weight or bulge to a finite binary64 display value.
///
/// This uses [`Real::to_f64_lossy`]. Underflow and an unresolved symbolic
/// sign can display as zero. Keep the source for geometry decisions.
/// Overflow gives [`CurveError::NonFiniteProjectionPoint`]. A stop observed
/// on a symbolic input gives [`CurveError::Scalar`] with
/// [`hyperreal::Problem::Cancelled`]. Keep the flag asserted through return
/// and clear it before retry. Stored ratios round directly even on a stop.
pub fn finite_display_scalar(value: &Real) -> CurveResult<f64> {
    value.to_f64_lossy().ok_or_else(|| {
        if value.is_aborted() && value.exact_rational_ref().is_none() {
            CurveError::Scalar(hyperreal::Problem::Cancelled)
        } else {
            CurveError::NonFiniteProjectionPoint
        }
    })
}

impl crate::RationalQuadraticBezier2 {
    /// Project all three Bernstein weights for a finite Cartesian editor.
    ///
    /// The source denominator must stay nonzero throughout `[0, 1]`. Return
    /// weights in start, control, end order with their original signs. Use
    /// direct binary64 projections when possible. If the common scale causes
    /// overflow, underflow or inexact subnormals, try one positive rescaling
    /// of the entire triple. This leaves numerator and denominator in the
    /// same ratio before rounding. Check the rounded denominator exactly too.
    ///
    /// This lossy view preserves neither the precise locus nor contacts with
    /// other curves. Keep the original chart for subsequent geometry. A
    /// source denominator zero gives [`CurveError::RationalQuadraticDenominatorZero`].
    /// [`CurveError::InvalidDisplayWeights`] means the attempted projection
    /// failed, without ruling out every possible scale. Unresolved signs,
    /// stopped symbolic inputs, arithmetic failures and denied work propagate.
    /// A retry requires clearing the stop. Normalization can allocate large
    /// scalars and refine without a total work or memory bound.
    pub fn finite_display_weights(&self) -> crate::ExactCurveResult<[f64; 3]> {
        use crate::rational_bezier::pole_free_quadratic_weight_signs;
        use hyperreal::RealSign;

        let weights = self.weights();
        let project = || {
            let (endpoint, control) = match self.common_nonzero_weight_sign(&CurveContext::STRICT) {
                Some(sign) => (sign, sign),
                None => require_projection(pole_free_quadratic_weight_signs(
                    weights,
                    &CurveContext::STRICT,
                ))?
                .ok_or(CurveError::RationalQuadraticDenominatorZero)?,
            };
            if control == RealSign::Zero {
                return Err(CurveError::ZeroRationalBezierWeight);
            }
            let values = project_weight_triple(weights)?;
            for (value, sign) in values.into_iter().zip([endpoint, control, endpoint]) {
                if value == 0.0 || value.is_sign_negative() != (sign == RealSign::Negative) {
                    return Err(CurveError::InvalidDisplayWeights);
                }
            }
            // A common sign already proves the rounded chart finite by
            // convexity. Mixed signs require the actual dyadic discriminant.
            if endpoint != control {
                let [a, b, c] = values.map(Real::try_from);
                if require_projection(pole_free_quadratic_weight_signs(
                    [&a?, &b?, &c?],
                    &CurveContext::STRICT,
                ))?
                .is_none()
                {
                    return Err(CurveError::InvalidDisplayWeights);
                }
            }
            Ok(values)
        };
        curve_result_with_work(|| {
            let check_stop = || {
                if weights
                    .iter()
                    .any(|w| w.is_aborted() && w.exact_rational_ref().is_none())
                {
                    return Err(CurveError::Scalar(hyperreal::Problem::Cancelled));
                }
                Ok(())
            };
            check_stop()?;
            let result = project();
            check_stop()?;
            result
        })
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Evaluation,
                crate::CurveFamily2::RationalQuadraticBezier,
                cause,
            )
        })
    }
}

/// Keep ordinary weights and exact subnormals unchanged. For a range
/// failure, use a large magnitude as a common divisor. An unresolved
/// comparison can choose a smaller pivot, which is harmless provided the
/// resulting triple passes all range, sign and denominator checks. If a
/// unit pivot still leaves tiny weights, use the top of the binary64 range
/// and round again from exact ratios, avoiding a second rounding of zero.
fn project_weight_triple(weights: [&Real; 3]) -> CurveResult<[f64; 3]> {
    let mut values = [0.0; 3];
    let mut rescale = false;
    for (value, weight) in values.iter_mut().zip(weights) {
        match finite_display_scalar(weight) {
            Ok(w) if w.is_normal() || (w != 0.0 && weight.to_f64_exact_dyadic().is_some()) => {
                *value = w
            }
            Ok(_) | Err(CurveError::NonFiniteProjectionPoint) => rescale = true,
            Err(error) => return Err(error),
        }
    }
    if !rescale {
        return Ok(values);
    }
    let [a, b, c] = weights.map(Real::abs);
    let pivot = a
        .max_until(&b, Real::DEFAULT_COMPARISON_FLOOR)
        .unwrap_or(&a);
    let pivot = pivot
        .max_until(&c, Real::DEFAULT_COMPARISON_FLOOR)
        .unwrap_or(pivot);
    let [a, b, c] = weights.map(|w| w / pivot);
    let ratios = [a?, b?, c?];
    for (value, ratio) in values.iter_mut().zip(&ratios) {
        *value = finite_display_scalar(ratio)?;
    }
    if values.iter().any(|w| !w.is_normal()) {
        let scale = Real::try_from(f64::MAX)?;
        for (value, ratio) in values.iter_mut().zip(&ratios) {
            *value = finite_display_scalar(&(ratio * &scale))?;
        }
    }
    Ok(values)
}

/// Estimate a nonzero bulge magnitude after strict sweep selection.
/// Require lossless binary64 coordinates, a normal chord and finite
/// normal division. For radius vectors u and v, the norms of u−v and
/// u+v are the chord and twice the center-to-midpoint distance. Their
/// hypotenuse is the diameter. The minor bulge is chord divided by
/// diameter plus that distance term, and the major one its reciprocal.
/// Subtract endpoints directly so forming radii cannot lose the chord.
/// An extreme scale or unavailable coordinate declines this display
/// shortcut. Rounded lengths are never used to classify the sweep.
fn dyadic_bulge_magnitude(arc: &CircularArc2, major: bool) -> Option<f64> {
    let x = arc.start().x().to_f64_exact_dyadic()?;
    let y = arc.start().y().to_f64_exact_dyadic()?;
    let u = arc.end().x().to_f64_exact_dyadic()?;
    let v = arc.end().y().to_f64_exact_dyadic()?;
    let cx = arc.center().x().to_f64_exact_dyadic()?;
    let cy = arc.center().y().to_f64_exact_dyadic()?;
    let chord = (u - x).hypot(v - y);
    if !chord.is_normal() {
        return None;
    }
    let sum = ((x - cx) + (u - cx)).hypot((y - cy) + (v - cy));
    let denominator = chord.hypot(sum) + sum;
    let value = if major {
        denominator / chord
    } else {
        chord / denominator
    };
    value.is_normal().then_some(value)
}

impl CircularArc2 {
    /// Project the signed CAD bulge for editing. A full circle returns
    /// `Ok(None)` because no finite bulge can turn a zero chord into a
    /// circle. Use two semicircles with bulges +1 or −1 in that case.
    ///
    /// Prefer the [retained coefficient](Self::bulge) with its traversal
    /// sign. Otherwise check circle incidence and classify the sweep under
    /// strict predicates. Losslessly representable coordinates can use
    /// binary64 chord lengths. Otherwise form the quarter-angle tangent
    /// algebraically before projecting, even when the center or both
    /// endpoints would coincide on the display. Positive means counterclockwise.
    ///
    /// This lossy view certifies neither coordinates nor topology. A zero
    /// or wrong-sign projection gives [`CurveError::AmbiguousBulge`].
    /// Propagate invalid support, unresolved predicates, scalar failures,
    /// nonfinite projections and denied shared work. Keep a stop asserted
    /// through return. Scalar construction can allocate and refine without
    /// a total work or memory bound.
    pub fn finite_display_bulge(&self) -> crate::ExactCurveResult<Option<f64>> {
        curve_result_with_work(|| {
            let value = if let Some(bulge) = self.bulge() {
                let value = finite_display_scalar(bulge.source())?;
                match bulge {
                    hyperreal::SignedRealRef::Direct(_) => value,
                    hyperreal::SignedRealRef::Negated(_) => -value,
                }
            } else {
                use crate::arc_bezier::ArcSweepKind;
                let check_stop = || {
                    for point in [self.start(), self.end(), self.center()] {
                        for value in [point.x(), point.y()] {
                            if value.is_aborted() && value.exact_rational_ref().is_none() {
                                return Err(CurveError::Scalar(hyperreal::Problem::Cancelled));
                            }
                        }
                    }
                    Ok(())
                };
                check_stop()?;
                self.validate_circle_support(
                    crate::CurveOperation2::Evaluation,
                    crate::CurveFamily2::CircularArc,
                    &CurveContext::STRICT,
                )
                .map_err(projection_error)?;
                let sweep = crate::arc_bezier::classify_sweep(self).map_err(projection_error)?;
                check_stop()?;
                let direction = if self.is_clockwise() { -1 } else { 1 };
                let magnitude = match sweep {
                    ArcSweepKind::FullCircle => return Ok(None),
                    ArcSweepKind::Semicircle => 1.0,
                    ArcSweepKind::Minor | ArcSweepKind::Major => {
                        if let Some(magnitude) =
                            dyadic_bulge_magnitude(self, sweep == ArcSweepKind::Major)
                        {
                            return Ok(Some(f64::from(direction) * magnitude));
                        }
                        // For positive traversal magnitude θ, q = cot(θ/2)
                        // = 2 oriented_cross / chord². The positive root of
                        // b² + 2qb − 1 = 0 is tan(θ/4) on both sweeps.
                        let (x, y) = self.start().delta_from(self.center());
                        let (u, v) = self.end().delta_from(self.center());
                        let cross = Real::diff_of_products(&x, &v, &y, &u);
                        let chord_squared = self.start().distance_squared(self.end());
                        let q = ((Real::from(2 * direction) * cross) / chord_squared)?;
                        let bulge = Real::hypot_minus(&q, &Real::one())?;
                        check_stop()?;
                        finite_display_scalar(&bulge)?
                    }
                };
                f64::from(direction) * magnitude
            };
            if value == 0.0 || value.is_sign_negative() != self.is_clockwise() {
                return Err(CurveError::AmbiguousBulge);
            }
            Ok(Some(value))
        })
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Evaluation,
                crate::CurveFamily2::CircularArc,
                cause,
            )
        })
    }
}

/// Subdivide exact rational circle charts against their emitted binary64 chords.
/// The final span of a contour uses the already emitted seam for its end cap.
fn append_arc_samples(
    points: &mut Vec<[f64; 2]>,
    arc: &CircularArc2,
    options: &FiniteProjectionOptions,
    terminal: Option<[f64; 2]>,
) -> CurveResult<()> {
    let policy = CurveContext::STRICT;
    check_curve_work()?;
    let charts = crate::arc_bezier::display_charts(arc, &policy).map_err(projection_error)?;
    let charts = require_projection(charts)?;
    // All chart seams must cross the display boundary. Check them before
    // spending subdivision work on a prefix of an unrepresentable arc.
    for span in charts.spans() {
        finite_point(span.curve().end())?;
    }
    let limit = points
        .len()
        .saturating_sub(1)
        .saturating_add(options.arc_chord_limit);
    for (index, span) in charts.spans().iter().enumerate() {
        let end = if index + 1 == charts.spans().len() {
            terminal
        } else {
            None
        };
        append_bezier_subcurve_samples(
            points,
            &BezierSubcurve2::RationalQuadratic(span.curve().clone()),
            options,
            &policy,
            limit,
            0,
            end,
        )?;
        if points.len().saturating_sub(1) > limit {
            return Err(CurveError::Blocked {
                reason: crate::UncertaintyReason::BudgetExhausted,
            });
        }
    }
    Ok(())
}

/// Close an already sampled, certified cycle by reusing its first projected vertex.
/// Independent expressions for the shared exact endpoint can round differently.
fn close_ring(points: &mut [[f64; 2]]) {
    if points.len() >= 2 {
        let first = points[0];
        *points.last_mut().expect("a sampled ring has an endpoint") = first;
    }
}

/// Append unless both binary64 coordinates match the previous vertex.
/// Refused growth preserves the existing prefix for the caller to discard.
fn push_if_new(points: &mut Vec<[f64; 2]>, point: [f64; 2]) -> CurveResult<()> {
    if points.last() != Some(&point) {
        require_projection(crate::storage::push(points, point))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    //! Path and region fixtures for policy replay, provenance and finite sampling limits.

    use super::*;

    /// Give the weight checks fixed noncollinear, exactly representable controls.
    fn display_conic([a, b, c]: [Real; 3]) -> crate::RationalQuadraticBezier2 {
        crate::RationalQuadraticBezier2::try_new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 1),
            Point2::from_values(2, 0),
            a,
            b,
            c,
        )
        .unwrap()
    }

    /// Keep exact subnormals, rescue wide ratios and avoid rounding the
    /// inexact subnormal 3·2⁻¹⁰⁷⁵ to twice the endpoint weight.
    #[test]
    fn display_weights_preserve_scales_and_signed_charts() {
        let unit = Real::from(2).powi_i64(-1074).unwrap();
        let tiny = f64::from_bits(1);
        let subnormal = display_conic([unit.clone(), Real::one(), unit.clone()]);
        let scaled = display_conic([
            unit.clone(),
            (&unit * Real::from(3) / Real::from(2)).unwrap(),
            unit,
        ]);
        let wide = display_conic([
            Real::from(2).powi_i64(1500).unwrap(),
            Real::one(),
            Real::one(),
        ]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            crate::evaluate_under(policy.predicate_policy(), || {
                assert_eq!(subnormal.finite_display_weights(), Ok([tiny, 1.0, tiny]));
                assert_eq!(
                    scaled.finite_display_weights(),
                    Ok([2.0 / 3.0, 1.0, 2.0 / 3.0])
                );
                let [a, b, c] = wide.finite_display_weights().unwrap();
                assert_eq!(a, f64::MAX);
                assert!(b.is_normal() && b == c);
                assert_eq!(
                    Real::try_from(b).unwrap() * wide.start_weight(),
                    Real::try_from(a).unwrap()
                );
                for sign in [-1, 1] {
                    let scale = Real::from(2).powi_i64(-1200).unwrap() * Real::from(sign);
                    let mixed = display_conic([&scale * Real::from(2), -scale.clone(), scale]);
                    let s = f64::from(sign);
                    assert_eq!(mixed.finite_display_weights(), Ok([s, -0.5 * s, 0.5 * s]));
                }
            })
            .certified()
            .unwrap();
        }
    }

    /// The rounded and source denominators can disagree in either
    /// direction. Only a zero of the original chart indicts the source.
    #[test]
    fn display_weights_separate_poles_from_rounding_failures() {
        let delta = Real::from(2).powi_i64(-53).unwrap();
        for (weights, cause) in [
            (
                [Real::one(), -Real::one(), Real::one()],
                CurveError::RationalQuadraticDenominatorZero,
            ),
            (
                [Real::one(), Real::one(), -Real::one()],
                CurveError::RationalQuadraticDenominatorZero,
            ),
            (
                [
                    Real::one(),
                    -(Real::one() + &delta),
                    Real::one() + &delta + &delta,
                ],
                CurveError::RationalQuadraticDenominatorZero,
            ),
            (
                [
                    Real::one(),
                    Real::from(2).powi_i64(-60).unwrap() - Real::one(),
                    Real::one(),
                ],
                CurveError::InvalidDisplayWeights,
            ),
            (
                [
                    Real::one(),
                    Real::from(2).powi_i64(-2400).unwrap(),
                    Real::one(),
                ],
                CurveError::InvalidDisplayWeights,
            ),
        ] {
            let curve = display_conic(weights);
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                assert_eq!(
                    crate::evaluate_under(policy.predicate_policy(), || curve
                        .finite_display_weights())
                    .certified()
                    .unwrap(),
                    Err(crate::ExactCurveError::Invalid {
                        operation: crate::CurveOperation2::Evaluation,
                        family: Some(crate::CurveFamily2::RationalQuadraticBezier),
                        cause: cause.clone(),
                    })
                );
            }
        }
    }

    /// Cancellation of a symbolic weight or denial of shared work must
    /// survive a warm sign cache. Neither failure poisons a later retry.
    #[test]
    fn display_weights_honor_interruption_and_retry() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        let flag = Arc::new(AtomicBool::new(false));
        let mut weight = Real::pi();
        weight.abort(flag.clone());
        let curve = display_conic([Real::one(), weight, Real::one()]);
        let expected = Ok([1.0, std::f64::consts::PI, 1.0]);
        assert_eq!(curve.finite_display_weights(), expected);
        flag.store(true, Ordering::Relaxed);
        assert_eq!(
            curve.finite_display_weights(),
            Err(crate::ExactCurveError::Invalid {
                operation: crate::CurveOperation2::Evaluation,
                family: Some(crate::CurveFamily2::RationalQuadraticBezier),
                cause: CurveError::Scalar(hyperreal::Problem::Cancelled),
            })
        );
        flag.store(false, Ordering::Relaxed);
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(curve.finite_display_weights(),
                Err(crate::ExactCurveError::Blocked(b))
                if b.operation()==crate::CurveOperation2::Evaluation
                    && b.family()==Some(crate::CurveFamily2::RationalQuadraticBezier)
                    && b.reason()==crate::UncertaintyReason::BudgetExhausted));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(curve.finite_display_weights(), expected);
    }

    /// The same quarter turn in opposite sweep classes has reciprocal
    /// bulge magnitudes. A translated non-dyadic center forces algebraic
    /// evaluation. Both routes must preserve traversal and scale.
    #[test]
    fn display_bulge_agrees_across_exact_and_display_coordinates() {
        for shift in [Real::zero(), (Real::one() / Real::from(3)).unwrap()] {
            for clockwise in [false, true] {
                let arc = CircularArc2::try_from_center(
                    Point2::new(&shift + Real::one(), Real::zero()),
                    Point2::new(shift.clone(), Real::one()),
                    Point2::new(shift.clone(), Real::zero()),
                    clockwise,
                )
                .unwrap();
                let expected = if clockwise {
                    -2.0_f64.sqrt() - 1.0
                } else {
                    2.0_f64.sqrt() - 1.0
                };
                let projected = arc.finite_display_bulge().unwrap().unwrap();
                assert!((projected - expected).abs() <= 2.0 * f64::EPSILON);
                assert_eq!(
                    dyadic_bulge_magnitude(&arc, clockwise).is_some(),
                    shift == Real::zero()
                );
                assert_eq!(
                    arc.reversed().unwrap().finite_display_bulge(),
                    Ok(Some(-projected))
                );
            }
        }
    }

    /// Forget the source coefficient after building a circle with a known
    /// bulge. Both constructions must retain the directed value, including
    /// when the center lies outside the binary64 range.
    #[test]
    fn display_bulge_round_trips_exact_chords() {
        for exponent in [-1024, -60, -1, 0, 1, 60, 1023] {
            for sign in [-1, 1] {
                let b = Real::from(sign) * Real::from(2).powi_i64(exponent).unwrap();
                let target = b.to_f64_rounded(0).unwrap();
                let native = CircularArc2::from_bulge(
                    Point2::from_values(0, 0),
                    Point2::from_values(4, 0),
                    b,
                )
                .unwrap();
                let recovered = CircularArc2::try_from_center(
                    native.start().clone(),
                    native.end().clone(),
                    native.center().clone(),
                    native.is_clockwise(),
                )
                .unwrap();
                for arc in [native, recovered] {
                    assert_eq!(arc.finite_display_bulge(), Ok(Some(target)));
                    assert_eq!(
                        arc.reversed().unwrap().finite_display_bulge(),
                        Ok(Some(-target))
                    );
                }
            }
        }
    }

    /// Neither a vanishing nor an overflowing coefficient describes
    /// a full circle. Preserve the distinct errors on both routes.
    #[test]
    fn display_bulge_rejects_out_of_range_coefficients() {
        for (exponent, error) in [
            (-1076, CurveError::AmbiguousBulge),
            (1024, CurveError::NonFiniteProjectionPoint),
        ] {
            let arc = CircularArc2::from_bulge(
                Point2::from_values(0, 0),
                Point2::from_values(4, 0),
                Real::from(2).powi_i64(exponent).unwrap(),
            )
            .unwrap();
            let recovered = CircularArc2::try_from_center(
                arc.start().clone(),
                arc.end().clone(),
                arc.center().clone(),
                false,
            )
            .unwrap();
            let expected = Err(crate::ExactCurveError::Invalid {
                operation: crate::CurveOperation2::Evaluation,
                family: Some(crate::CurveFamily2::CircularArc),
                cause: error,
            });
            assert_eq!(arc.finite_display_bulge(), expected);
            assert_eq!(recovered.finite_display_bulge(), expected);
        }
    }

    /// Stops and denied work must reach a warm consumer even when the
    /// recovered coefficient is the rational one. Retry on the same arc.
    #[test]
    fn display_bulge_preserves_stop_and_work_refusals() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        let flag = Arc::new(AtomicBool::new(false));
        let mut x = Real::pi();
        x.abort(flag.clone());
        let arc = CircularArc2::try_from_center(
            Point2::new(x.clone(), Real::one()),
            Point2::new(x.clone(), -Real::one()),
            Point2::new(x, Real::zero()),
            false,
        )
        .unwrap();
        assert_eq!(arc.finite_display_bulge(), Ok(Some(1.0)));
        flag.store(true, Ordering::Relaxed);
        assert_eq!(
            arc.finite_display_bulge(),
            Err(crate::ExactCurveError::Invalid {
                operation: crate::CurveOperation2::Evaluation,
                family: Some(crate::CurveFamily2::CircularArc),
                cause: CurveError::Scalar(hyperreal::Problem::Cancelled),
            })
        );
        flag.store(false, Ordering::Relaxed);
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                arc.finite_display_bulge(),
                Err(crate::ExactCurveError::Blocked(b))
                if b.operation() == crate::CurveOperation2::Evaluation
                && b.family() == Some(crate::CurveFamily2::CircularArc)
                && b.reason() == crate::UncertaintyReason::BudgetExhausted
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(arc.finite_display_bulge(), Ok(Some(1.0)));
    }

    /// Refuse a stopped symbolic coordinate even after a cache hit.
    /// Exact rational inputs still use their own rounding and range checks.
    #[test]
    fn finite_display_retains_interruption_and_range() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        let flag = Arc::new(AtomicBool::new(false));
        let mut coord = Real::pi();
        coord.abort(flag.clone());
        assert_eq!(finite_display_scalar(&coord), Ok(std::f64::consts::PI));
        flag.store(true, Ordering::Relaxed);
        assert_eq!(
            finite_display_scalar(&coord),
            Err(CurveError::Scalar(hyperreal::Problem::Cancelled))
        );
        let mut wide = Real::from(2).powi_i64(1024).unwrap();
        wide.abort(flag.clone());
        assert_eq!(
            finite_display_scalar(&wide),
            Err(CurveError::NonFiniteProjectionPoint)
        );
        flag.store(false, Ordering::Relaxed);
        assert_eq!(finite_display_scalar(&coord), Ok(std::f64::consts::PI));
    }

    /// Refine a selected polynomial query for display, retaining its enclosing interval and
    /// its typed work refusal.
    #[test]
    fn selected_query_projection_keeps_enclosures_and_budget_failure() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
        let point = |n: i32| {
            crate::CurvePointDefinition2::PolynomialFiber {
                equation: BivariatePolynomial::new(vec![
                    vec![0.into(), 0.into(), 0.into(), 1.into()],
                    vec![(-1).into()],
                ]),
                parameter: BezierParameter2::Exact(n.into()).into(),
                root: IsolatedRootInterval {
                    lower: 1.into(),
                    upper: 2.into(),
                    exact_root: None,
                    distinct_root_count: 1,
                },
            }
            .into_point()
            .unwrap()
        };
        let first = point(2);
        let second = point(3);
        let y = |point: &CurvePoint2| {
            point
                .rational_form(
                    BivariatePolynomial::new(vec![vec![0.into(), 1.into()]]),
                    BivariatePolynomial::new(vec![vec![1.into()]]),
                )
                .unwrap()
        };
        let value = y(&first)
            .add(&y(&second))
            .unwrap()
            .scaled(&r!(1 / 4))
            .unwrap();
        let Classification::Decided(parameter) =
            crate::bezier_offset::point_rational_form_parameter(
                value.source(),
                value.numerator(),
                value.denominator(),
                &CurveContext::STRICT,
            )
            .unwrap()
        else {
            panic!("the exact selected query must be admitted");
        };
        let failed = with_budget(WorkBudget::ZERO, || {
            assert!(matches!(
                finite_region_parameter_projection(&parameter, 8, &CurveContext::STRICT),
                Err(CurveError::Blocked {
                    reason: crate::UncertaintyReason::BudgetExhausted,
                })
            ));
        });
        assert!(failed.result.is_err());
        let projection =
            finite_region_parameter_projection(&parameter, 8, &CurveContext::STRICT).unwrap();
        assert_ne!(
            value.compare_to_real(&projection.lower).unwrap(),
            std::cmp::Ordering::Less
        );
        assert_ne!(
            value.compare_to_real(&projection.upper).unwrap(),
            std::cmp::Ordering::Greater
        );
        assert!(projection.value.to_f64_lossy().unwrap() > 0.5);
        assert!(projection.value.to_f64_lossy().unwrap() < 0.75);
        let complement = parameter.unit_complement().unwrap().unwrap();
        let complement_projection =
            finite_region_parameter_projection(&complement, 8, &CurveContext::STRICT).unwrap();
        assert_eq!(complement_projection.lower, Real::one() - projection.upper);
        assert_eq!(complement_projection.upper, Real::one() - projection.lower);
        assert_eq!(
            complement
                .unit_complement()
                .unwrap()
                .unwrap()
                .compare(&parameter)
                .unwrap(),
            std::cmp::Ordering::Equal
        );
    }
    use crate::QuadraticBezier2;
    use crate::{CubicBezier2, Curve2, LineSeg2};

    /// Build an exact integer vertex for the path and region fixtures.
    fn point(x: i64, y: i64) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Warming the exact incidence cache or requesting a finer display tolerance
    /// must preserve the original coarse polyline, for both lazy and rebuilt endpoints.
    #[test]
    fn selected_parallel_chord_projection_is_stable_after_exact_queries() {
        use crate::{
            BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial,
            BezierParameterRange2, CurvePointLocations2,
        };
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for direct_point in [false, true] {
            let beta = BezierParameter2::Algebraic(
                BezierAlgebraicParameter2::try_isolate(
                    BezierParameterPolynomial::try_new_power_basis(vec![
                        (-1).into(),
                        0.into(),
                        2.into(),
                    ])
                    .unwrap(),
                    BezierParameterInterval::try_new(q(1, 2), q(3, 4)).unwrap(),
                )
                .unwrap(),
            );
            let source =
                QuadraticBezier2::new(point(0, 0), Point2::new(q(1, 2), 0.into()), point(1, 1));
            let curve = Curve2::try_analytic_parallel(
                source.parallel_left(q(-1, 4)).unwrap(),
                BezierParameterRange2::try_new(BezierParameter2::Exact(Real::zero()), beta)
                    .unwrap(),
            )
            .unwrap();
            let endpoint = curve.end();
            let definition = endpoint.definition().unwrap();
            let endpoint = if direct_point {
                definition.into_point().unwrap()
            } else {
                endpoint
            };
            let chord = Curve2::try_line(endpoint, point(2, 0).into()).unwrap();
            let path = CurvePath2::try_new(vec![curve, chord]).unwrap();
            let options = FiniteProjectionOptions::try_new(0.01).unwrap();
            let before = path.project_to_finite_polyline(&options).unwrap();

            // C(t)=(t,t²), d=-1/4 and t²=1/2 give this independent
            // endpoint. Querying its incidence warms retained point bounds.
            let t = q(1, 2).sqrt().unwrap();
            let speed = Real::from(3).sqrt().unwrap();
            let expected = Point2::new(
                &t + (&t / (Real::from(2) * &speed)).unwrap(),
                q(1, 2) - (q(1, 4) / speed).unwrap(),
            )
            .into();
            assert!(path.curves()[1].start().coincides_with(&expected).unwrap());
            let CurvePointLocations2::Locations(locations) =
                path.curves()[1].point_locations(&expected).unwrap()
            else {
                panic!("one shared endpoint");
            };
            assert_eq!(locations.len(), 1);
            let after = path.project_to_finite_polyline(&options).unwrap();
            assert_eq!(before.points(), after.points());

            let fine = path
                .project_to_finite_polyline(&FiniteProjectionOptions::try_new(0.001).unwrap())
                .unwrap();
            assert!(fine.points().len() >= before.points().len());
            let coarse_again = path.project_to_finite_polyline(&options).unwrap();
            assert_eq!(before.points(), coarse_again.points());
            assert!(path.curves()[0].end().coincides_with(&expected).unwrap());
        }
    }

    /// Check normalization of the trigonometric square identity, then use an unresolved
    /// angle-addition identity to exercise terminal equality.
    fn terminally_equal_x_pair() -> (Real, Real) {
        let start = Real::e().sin();
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            unresolved_zero.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        let unresolved_zero = crate::test_support::terminally_unresolved_zero();
        let end = start.clone() + unresolved_zero;
        (start, end)
    }

    /// Join three line segments to a cubic arch to form a closed test path.
    fn cubic_cap() -> CurvePath2 {
        CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
            Curve2::try_from(CubicBezier2::new(
                point(4, 4),
                point(3, 5),
                point(1, 5),
                point(0, 4),
            ))
            .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
        ])
        .unwrap()
    }

    /// Stop a single span at its first excess edge. A larger retry recovers
    /// the complete arch, including its independently known midpoint.
    #[test]
    fn bounded_bezier_projection_discards_only_an_oversized_prefix() {
        let arch = QuadraticBezier2::new(point(0, 0), point(8, 16), point(16, 0));
        let span = BezierSubcurve2::Quadratic(arch.clone());
        let options = FiniteProjectionOptions::try_new(0.125).unwrap();
        let strict = &CurveContext::STRICT;
        let mut prefix = Vec::new();
        append_bezier_subcurve_samples(&mut prefix, &span, &options, strict, 1, 0, None).unwrap();
        assert_eq!(prefix.len(), 3);
        let path = CurvePath2::try_new(vec![arch.try_into().unwrap()]).unwrap();
        assert!(
            path.project_with_segment_limit(&options, strict, 1)
                .unwrap()
                .is_none()
        );
        let full = path.project_to_finite_polyline(&options).unwrap();
        assert!(full.points().contains(&[8.0, 8.0]));
        assert!(full.points().starts_with(&prefix));
        let edges = full.points().len() - 1;
        assert_eq!(
            path.project_with_segment_limit(&options, strict, edges)
                .unwrap(),
            Some(full)
        );
        assert!(
            path.project_with_segment_limit(&options, strict, edges - 1)
                .unwrap()
                .is_none()
        );
    }

    /// Sample a closed cubic cap and check that its source still exposes the cubic
    /// geometry.
    #[test]
    fn projects_higher_order_path_without_demoting_source() {
        let path = cubic_cap();
        let projection = path
            .project_to_finite_polyline_with_policy(
                &FiniteProjectionOptions::try_new(1.0e-3).unwrap(),
                &CurveContext::STRICT,
            )
            .unwrap()
            .into_value();

        assert!(projection.is_closed());
        assert!(projection.points().len() > path.curves().len() + 1);
        assert!(matches!(
            path.curves()[2].geometry(),
            Some(crate::CurveGeometry2::CubicBezier(_))
        ));
    }

    /// Compare strict refusal of a symbolic closure with explicitly qualified projection
    /// under the terminal policy.
    #[test]
    fn path_projection_obeys_terminal_policy_and_reports_consumption() {
        let (start_x, end_x) = terminally_equal_x_pair();
        let start = Point2::new(start_x, Real::zero());
        let end = Point2::new(end_x, Real::zero());
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(start, point(0, 1), end)).unwrap(),
        ])
        .unwrap();
        let options = FiniteProjectionOptions::try_new(10.0).unwrap();

        assert!(matches!(
            path.project_to_finite_polyline_with_policy(&options, &CurveContext::STRICT),
            Err(CurveError::Topology(message))
                if message.starts_with("finite path projection could not decide")
        ));
        let approximate = path
            .project_to_finite_polyline_with_policy(&options, &CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(
            approximate.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(approximate.value.is_closed());
    }

    #[test]
    /// A raw loop exposes its original junction check to both the curve-path
    /// exporter and the polyline sampler before region normalization.
    fn region_curve_path_projection_rechecks_symbolic_materialized_joins() {
        let (start_x, end_x) = terminally_equal_x_pair();
        let start = Point2::new(start_x, Real::zero());
        let end = Point2::new(end_x, Real::zero());
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(start, point(0, 1), end)).unwrap(),
        ])
        .unwrap();
        let region =
            crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
                CurveRegion2::try_from_boundary_paths_raw(std::slice::from_ref(&path), attempt)
            })
            .unwrap()
            .into_value();

        let strict = region
            .project_to_finite_curve_paths_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(strict.certainty, crate::CurveCertainty::Certified);
        assert_eq!(
            strict.value,
            Classification::Uncertain(crate::UncertaintyReason::Unsupported)
        );
        let options = FiniteProjectionOptions::try_new(10.0).unwrap();
        for profiles in [
            region.project_to_finite_profiles_exact(&options),
            region.project_to_finite_profiles(&options),
        ] {
            assert!(
                matches!(
                    profiles,
                    Err(crate::ExactCurveError::Blocked(ref blocker))
                        if blocker.reason() == crate::UncertaintyReason::RealSign
                ),
                "{profiles:?}"
            );
        }
        let approximate = region
            .project_to_finite_curve_paths_with_policy(&CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(
            approximate.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        let Classification::Decided(paths) = approximate.value else {
            panic!("the authorized terminal must project the symbolic loop");
        };
        assert_eq!(paths.len(), 1);
        assert_eq!(paths[0].start(), paths[0].end());
    }

    /// Compare both projected profiles of a cubic cap with one material loop and no holes.
    #[test]
    fn projects_higher_order_region_after_exact_role_assignment() {
        let region = CurveRegion2::try_from_boundary_paths_with_policy(
            &[cubic_cap()],
            crate::FillRule::EvenOdd,
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
        let options = FiniteProjectionOptions::try_new(1.0e-3).unwrap();
        let policy = CurveContext::STRICT;
        let profiles = region
            .project_to_finite_profiles_with_policy(&options, &policy)
            .unwrap()
            .into_value();
        let exact_profiles = region
            .project_to_finite_profiles_exact_with_policy(&options, &policy)
            .unwrap()
            .into_value();
        let Classification::Decided(profiles) = profiles else {
            panic!("cubic region roles should be decided");
        };
        let Classification::Decided(exact_profiles) = exact_profiles else {
            panic!("exact cubic region roles should be decided");
        };

        assert_eq!(profiles, exact_profiles);
        assert_eq!(profiles.len(), 1);
        assert!(profiles[0].material().points().len() > 5);
        assert!(profiles[0].holes().is_empty());
    }

    /// Reconstruct a circle from two semicircles and require the projected spans to retain
    /// circular conic evidence.
    #[test]
    fn materialized_curve_path_projection_preserves_conic_provenance() {
        let circle = CurvePath2::try_new(vec![
            Curve2::try_from(
                CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false)
                    .unwrap(),
            )
            .unwrap(),
            Curve2::try_from(
                CircularArc2::try_from_center(point(-1, 0), point(1, 0), point(0, 0), false)
                    .unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        let region = CurveRegion2::try_from_boundary_paths_with_policy(
            &[circle],
            crate::FillRule::EvenOdd,
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
        let Classification::Decided(paths) = region
            .project_to_finite_curve_paths_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value()
        else {
            panic!("the materialized circle must project to native curve paths");
        };

        assert!(paths[0].curves().iter().all(|curve| {
            matches!(
                curve.geometry(),
                Some(crate::CurveGeometry2::RationalQuadraticBezier(conic))
                    if conic.retained_circular_conic().is_some()
            )
        }));
    }

    /// A cubic joined to a line at non-dyadic coordinates retains both native joins in a sampled contour.
    #[test]
    fn modeling_samples_keep_native_cubic_endpoints() {
        let third = r!(1 / 3);
        let a = Point2::new(third.clone(), Real::zero());
        let b = Point2::new(&third + Real::from(4), Real::zero());
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(a.clone(), b.clone()).unwrap()).unwrap(),
            Curve2::try_from(CubicBezier2::new(
                b.clone(),
                point(4, 3),
                point(0, 3),
                a.clone(),
            ))
            .unwrap(),
        ])
        .unwrap();
        let region =
            CurveRegion2::try_from_boundary_paths(&[path], crate::FillRule::EvenOdd).unwrap();
        let options = FiniteProjectionOptions::try_new(1.0e-3).unwrap();
        let profile = region.boundary_profiles().unwrap().remove(0);
        assert!(profile.linear_contours().unwrap().is_none());
        let (material, holes) = profile.sample_to_linear_contours(&options).unwrap();
        assert!(holes.is_empty());
        for endpoint in [a, b] {
            assert!(
                material
                    .segments()
                    .iter()
                    .any(|segment| segment.start() == &endpoint)
            );
        }
        assert!(material.segments().len() > 3);
        // Finite export remains an intentional all-coordinate boundary.
        let finite = region.project_to_finite_profiles_exact(&options).unwrap();
        assert!(
            finite[0]
                .material()
                .points()
                .iter()
                .all(|[x, _]| Real::try_from(*x).unwrap() != third)
        );
    }

    /// Replay of a terminally accepted cubic closure keeps its qualification and blocks strict reuse.
    #[test]
    fn modeling_samples_cannot_upgrade_qualified_endpoint_connectivity() {
        let (start_x, end_x) = terminally_equal_x_pair();
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(CubicBezier2::new(
                Point2::new(start_x, Real::zero()),
                point(2, 0),
                point(2, 1),
                Point2::new(end_x, Real::zero()),
            ))
            .unwrap(),
        ])
        .unwrap();
        let qualified =
            crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
                CurveRegion2::try_from_boundary_paths_raw(std::slice::from_ref(&path), attempt)
            })
            .unwrap();
        assert_eq!(
            qualified.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        let region = qualified.value;
        let options = FiniteProjectionOptions::try_new(1.0e-3).unwrap();
        let sample = |policy: &CurveContext| {
            sample_modeling_loop(&region.boundary_loops()[0], &options, policy)
        };
        assert!(matches!(
            sample(&CurveContext::STRICT),
            Err(crate::ExactCurveError::Blocked(_))
        ));
        let sampled =
            crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, sample)
                .unwrap();
        assert_eq!(
            sampled.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(sampled.value.segments().len() > 3);
        assert!(matches!(
            sample(&CurveContext::STRICT),
            Err(crate::ExactCurveError::Blocked(_))
        ));
    }
}

#[cfg(test)]
mod projection_boundaries {
    //! Regression witnesses for finite coordinate selection and denied profile sampling.

    use super::*;
    use crate::{CurveOperation2, ExactCurveError, FillRule, LineSeg2, UncertaintyReason};

    /// At the far end of the semicircle, two distinct cuts can round
    /// to one. Their exact difference still determines the half-angle
    /// sine to binary64 precision.
    #[test]
    fn short_sweep_survives_equal_display_parameters() {
        let gap = Real::from(2).powi_i64(-60).unwrap();
        let lower = Real::one() - gap;
        assert_eq!(finite_display_scalar(&lower), Ok(1.0));
        assert_eq!(
            finite_cusp_half_angle(&lower, &Real::one()),
            Ok((2.0_f64.powi(-60), 1.0))
        );
    }

    /// The open arch has x = 2⁵⁴ + t² and y = 8t(1−t). All abscissas
    /// round to 2⁵⁴. The midpoint still requires a split. A tolerance
    /// below one cannot cover the exact last endpoint on this grid.
    #[test]
    fn rounded_chord_keeps_the_open_arch() {
        let base = 1_i64 << 54;
        let point = |dx: i64, y: i32| Point2::from_values(base + dx, y);
        let arch = crate::QuadraticBezier2::new(point(0, 0), point(0, 4), point(1, 0));
        let path = CurvePath2::try_new(vec![arch.try_into().unwrap()]).unwrap();
        let x = base as f64;
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            crate::evaluate_under(policy, || {
                let project = |error| {
                    path.project_to_finite_polyline(
                        &FiniteProjectionOptions::try_new(error).unwrap(),
                    )
                };
                assert!(matches!(project(0.5), Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Evaluation
                    && b.reason() == UncertaintyReason::BudgetExhausted));
                let sampled = project(1.0).unwrap();
                assert!(!sampled.is_closed());
                assert_eq!(sampled.points(), &[[x, 0.0], [x, 2.0], [x, 0.0]]);
            })
            .certified()
            .unwrap();
        }
    }

    /// The return arch splits once at (2,2). Two box corners and three
    /// de Casteljau points per half precede promotion of the interior
    /// sample to a modeling vertex. Deny each owner and retry the loop.
    #[test]
    fn sampled_vertex_storage_retry() {
        use crate::test_support::point;
        let base = LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap();
        let arch = crate::QuadraticBezier2::new(point(4, 0), point(2, 4), point(0, 0));
        let path =
            CurvePath2::try_new(vec![base.try_into().unwrap(), arch.try_into().unwrap()]).unwrap();
        let region = CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd).unwrap();
        let profile = region.boundary_profiles().unwrap().remove(0);
        let options = FiniteProjectionOptions::try_new(1.0).unwrap();
        let sample = || profile.sample_to_linear_contours(&options);
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            crate::evaluate_under(policy, || {
                let (material, holes) = sample().unwrap();
                assert!(holes.is_empty());
                assert_eq!(material.segments().len(), 3);
                assert!(
                    material
                        .segments()
                        .iter()
                        .any(|s| s.start() == &point(2, 2))
                );
                for skip in 0..=8 {
                    assert!(matches!(Point2::refuse_storage(skip, sample),
                        Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::Evaluation
                        && b.reason() == UncertaintyReason::StorageUnavailable), "owner {skip}");
                    let (retry, holes) = sample().unwrap();
                    assert!(holes.is_empty());
                    assert_eq!(retry.segments(), material.segments());
                }
            })
            .certified()
            .unwrap();
        }
    }

    /// A fully certified triangle has cheap line witnesses at every join.
    /// Even a warm profile must stop after denied work, and a fresh scope
    /// can sample the same exact vertices.
    #[test]
    fn modeling_projection_stops_after_work_denial() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let vertices = [(0, 0), (4, 0), (0, 3)].map(|(x, y)| Point2::from_values(x, y));
        let path = CurvePath2::try_new(
            (0..3)
                .map(|i| {
                    Curve2::try_from(
                        LineSeg2::try_new(vertices[i].clone(), vertices[(i + 1) % 3].clone())
                            .unwrap(),
                    )
                    .unwrap()
                })
                .collect(),
        )
        .unwrap();
        let region = CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd).unwrap();
        let profile = region.boundary_profiles().unwrap().remove(0);
        let options = FiniteProjectionOptions::try_new(0.01).unwrap();
        for _ in 0..2 {
            let denied = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                let result = profile.sample_to_linear_contours(&options);
                assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Evaluation && b.reason() == UncertaintyReason::BudgetExhausted));
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let (material, holes) = profile.sample_to_linear_contours(&options).unwrap();
            assert!(holes.is_empty());
            assert_eq!(material.segments().len(), 3);
            for vertex in &vertices {
                assert!(
                    material
                        .segments()
                        .iter()
                        .any(|segment| segment.start() == vertex)
                );
            }
        }
    }

    /// A direct native coordinate must respect the same denied scope as a selected
    /// endpoint. Reusing the point outside that scope returns its finite coordinates.
    #[test]
    fn denied_native_endpoint_projection_recovers() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let point = CurvePoint2::from(Point2::from_values(3, -5));
        let sample = || finite_retained_point(&point, 0.01, &CurveContext::STRICT);
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(
                sample(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(sample().unwrap(), [3.0, -5.0]);
    }

    /// A translation along x leaves the independently known ordinate t = 1/√2
    /// unchanged on the vertical Bézier (x, t).
    #[test]
    fn retained_trim_refinement_is_independent_of_translation() {
        let parameter = BezierParameter2::Algebraic(
            crate::BezierAlgebraicParameter2::try_isolate(
                crate::BezierParameterPolynomial::try_new_power_basis(vec![
                    (-1).into(),
                    0.into(),
                    2.into(),
                ])
                .unwrap(),
                crate::BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
            )
            .unwrap(),
        );
        let options = FiniteProjectionOptions::try_new(0.001).unwrap();
        for x in [0.0, 1.0e200] {
            let x = Real::try_from(x).unwrap();
            let span = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                Point2::new(x.clone(), 0.into()),
                Point2::new(x.clone(), r!(1 / 2)),
                Point2::new(x, 1.into()),
            ));
            let t = finite_sample_parameter_representative(
                &parameter,
                &span,
                &options,
                &CurveContext::STRICT,
            )
            .unwrap()
            .to_f64_lossy()
            .unwrap();
            assert!(
                (t - std::f64::consts::FRAC_1_SQRT_2).abs() <= options.chord_error() / 8.0,
                "t={t}"
            );
        }
    }

    /// Singleton abscissas at either binary64 extreme have finite midpoints.
    /// The nonrational ordinate keeps the point on the selected-field bounds path.
    #[test]
    fn finite_retained_point_handles_extreme_abscissas() {
        use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
        for x in [-f64::MAX, 1e200, f64::MAX] {
            let point = crate::CurvePointDefinition2::PolynomialFiber {
                equation: BivariatePolynomial::new(vec![vec![(-2).into(), 0.into(), 1.into()]]),
                parameter: BezierParameter2::Exact(Real::try_from(x).unwrap()).into(),
                root: IsolatedRootInterval {
                    lower: 1.into(),
                    upper: 2.into(),
                    exact_root: None,
                    distinct_root_count: 1,
                },
            }
            .into_point()
            .unwrap();
            assert!(point.coordinates().is_none());
            let [px, py] = finite_retained_point(&point, 0.01, &CurveContext::STRICT).unwrap();
            assert_eq!(px, x);
            assert!((py - std::f64::consts::SQRT_2).abs() <= 0.01 / 8.0);
        }
    }

    /// Refusing the output, native promotion or affine hull must block
    /// the path query. At tolerance one the control (1,0) lies strictly
    /// inside the capsule of the chord from (0,0) to (2,1).
    #[test]
    fn finite_chord_storage() {
        use crate::storage::with_refused_workspace;
        use crate::test_support::homogeneous_parabola;
        use crate::{CurveOperation2, ExactCurveError, PredicatePolicy, UncertaintyReason};

        let options = FiniteProjectionOptions::try_new(1.0).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            crate::evaluate_under(policy, || {
                let path =
                    CurvePath2::try_new(vec![homogeneous_parabola().try_into().unwrap()]).unwrap();
                let project = || path.project_to_finite_polyline(&options);
                let refused = Err(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Evaluation,
                    UncertaintyReason::StorageUnavailable,
                ));
                for len in [2, 1, 3] {
                    assert_eq!(with_refused_workspace(len, 0, project), refused);
                }
                let expected = [[0.0, 0.0], [2.0, 1.0]];
                assert_eq!(project().unwrap().points(), &expected);
                assert_eq!(project().unwrap().points(), &expected);
                let mut prefix = Vec::with_capacity(1);
                prefix.push(expected[0]);
                assert_eq!(
                    with_refused_workspace(1, 0, || push_if_new(&mut prefix, expected[1])),
                    Err(CurveError::Blocked {
                        reason: UncertaintyReason::StorageUnavailable
                    })
                );
                assert_eq!(prefix, [expected[0]]);
                push_if_new(&mut prefix, expected[1]).unwrap();
                assert_eq!(prefix, expected);
            })
            .certified()
            .unwrap();
        }
    }

    /// Four independent cold nets require twelve nonzero and twelve zero
    /// coordinate divisions. Warm queries reuse the projected controls.
    /// The direct determinant formula, Green integrals and two chord tests
    /// must still run under either predicate policy.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn projected_measurement_dispatch() {
        use crate::BezierFlatteningOptions;
        use crate::test_support::{decided, homogeneous_parabola};
        use hyperreal::dispatch_trace;

        let chords = BezierFlatteningOptions::try_new(Real::one(), 8).unwrap();
        let display = FiniteProjectionOptions::try_new(1.0).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let area = homogeneous_parabola();
            let moments = homogeneous_parabola();
            let exact = BezierSubcurve2::Rational(homogeneous_parabola());
            let sampled = BezierSubcurve2::Rational(homogeneous_parabola());
            for cold in [true, false] {
                dispatch_trace::reset();
                let outcome = dispatch_trace::with_recording(|| {
                    crate::evaluate_under(policy.predicate_policy(), || {
                        let a = area.signed_area_contribution().unwrap().unwrap();
                        let m = moments.area_moments_contribution().unwrap().unwrap();
                        let line = decided(exact.flatten_certified_with_policy(&chords, &policy));
                        let mut vertices = Vec::new();
                        append_bezier_subcurve_samples(
                            &mut vertices,
                            &sampled,
                            &display,
                            &policy,
                            1,
                            0,
                            None,
                        )
                        .unwrap();
                        (a, m, line, vertices)
                    })
                });
                let trace = dispatch_trace::take_trace();
                let (a, m, line, vertices) = outcome.certified().unwrap();
                assert_eq!(a, r!(1 / 3));
                assert_eq!(m.signed_area(), &a);
                assert_eq!(line.certificate().segment_count(), 1);
                assert_eq!(vertices, [[0.0, 0.0], [2.0, 1.0]]);
                assert_eq!(
                    trace.path_count("real", "product_sum", "diff-of-products-exact-rational"),
                    3
                );
                assert_eq!(
                    trace.path_count("real", "div", "same-class"),
                    if cold { 19 } else { 7 }
                );
                assert_eq!(
                    trace.path_count("real", "div", "zero"),
                    if cold { 25 } else { 13 }
                );
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    ),
                    if cold { 9 } else { 6 }
                );
            }
        }
    }
}
