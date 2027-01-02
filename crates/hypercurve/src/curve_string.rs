//! Connected lines and circular arcs in traversal order.
//!
//! Endpoints remain individually addressable even when a string returns
//! to its start. A full circle is one segment with a positive sweep extent.
//! Editing and intersection queries propagate work denial and cancellation
//! without publishing a partial string or list of contacts. Refusal of
//! segment, sweep or contact storage blocks the exact operation with
//! [`UncertaintyReason::StorageUnavailable`]. Scalar and segment internals
//! have their own allocation requirements.

use std::cmp::Ordering;
use std::iter::Copied;
use std::ops::Range;
use std::slice;

use hyperreal::{Rational, Real, RealSign};

use crate::bbox::{Aabb2, aabbs_decided_disjoint, segment_query_bounds};
use crate::classify::{compare_reals, in_closed_unit_interval, is_zero, real_sign};
use crate::storage::{self, require_slots};
use crate::{
    ArcArcIntersection, BulgeVertex2, CircularArc2, Classification, CurveContext, CurveError,
    CurveResult, LineArcIntersection, LineLineIntersection, LineSeg2, LineSide, ParamRange, Point2,
    Segment2, SegmentIntersection, SegmentKind, UncertaintyReason,
};

/// One segment-pair event between two curve strings.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveStringIntersection {
    /// Segment index in the first curve string.
    pub a_segment_index: usize,
    /// Segment index in the second curve string.
    pub b_segment_index: usize,
    /// Primitive family of the first source segment.
    pub a_segment_kind: SegmentKind,
    /// Primitive family of the second source segment.
    pub b_segment_kind: SegmentKind,
    /// Exact start point of the first source segment.
    pub a_segment_start_point: Point2,
    /// Exact end point of the first source segment.
    pub a_segment_end_point: Point2,
    /// Exact start point of the second source segment.
    pub b_segment_start_point: Point2,
    /// Exact end point of the second source segment.
    pub b_segment_end_point: Point2,
    /// Segment relation for this pair.
    pub relation: SegmentIntersection,
}

/// Endpoint selector for open curve-string editing evidence.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveStringEndpoint2 {
    /// First point of the curve string.
    Start,
    /// Final point of the curve string.
    End,
}

/// Orientation selected when two open curve strings are linked.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveStringLinkKind2 {
    /// `first.end == second.start`; output is `first + second`.
    FirstEndToSecondStart,
    /// `first.end == second.end`; output is `first + reverse(second)`.
    FirstEndToSecondEnd,
    /// `first.start == second.start`; output is `reverse(first) + second`.
    FirstStartToSecondStart,
    /// `first.start == second.end`; output is `second + first`.
    FirstStartToSecondEnd,
}

/// Segment-local retained trim point on an open curve string.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveStringTrimPoint2 {
    /// Zero-based position in the segment sequence to be trimmed.
    segment_index: usize,
    /// Local affine fraction for a line or directed sweep fraction for an arc. A usable
    /// cut lies in the closed unit interval.
    param: Real,
}

/// An ordered sequence of connected native segments.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveString2 {
    /// Traversal order, including authored backtracking, repeated vertices and whole
    /// circles. Only unchecked construction can produce an empty vector.
    segments: Vec<Segment2>,
}

/// Check adjacent endpoints in traversal order. Open strings have no closing junction.
pub(crate) fn validate_segment_connections(segments: &[Segment2]) -> CurveResult<()> {
    for pair in segments.windows(2) {
        validate_segment_junction(pair[0].end(), pair[1].start())?;
    }
    Ok(())
}

/// Accept a shared endpoint or a proved zero squared separation. An unresolved
/// exact comparison has its own diagnostic, including inside provisional operations.
pub(crate) fn validate_segment_junction(first: &Point2, second: &Point2) -> CurveResult<()> {
    if first == second {
        return Ok(());
    }
    let distance = first.distance_squared(second);
    match distance.zero_status() {
        hyperreal::ZeroKnowledge::Zero => Ok(()),
        hyperreal::ZeroKnowledge::NonZero => Err(CurveError::DisconnectedCurveString),
        hyperreal::ZeroKnowledge::Unknown => match is_zero(&distance, &CurveContext::STRICT) {
            Some(true) => Ok(()),
            Some(false) => Err(CurveError::DisconnectedCurveString),
            None => Err(CurveError::AmbiguousCurveStringConnection),
        },
    }
}

impl CurveString2 {
    /// Require a nonempty sequence and a proved junction between each adjacent
    /// pair. A disconnected or undecidable junction is an error. Reject lines
    /// known to have zero length, and rely on the segment constructors for
    /// other validity checks, including circle incidence. The last point
    /// need not coincide with the first.
    pub fn try_new(segments: Vec<Segment2>) -> CurveResult<Self> {
        if segments.is_empty() {
            return Err(CurveError::EmptyCurveString);
        }

        for segment in &segments {
            // Equal arc endpoints denote a full circle, not a zero-length
            // chord. CircularArc2 owns radius/incidence validation; only line
            // segments need this extra check for public unchecked construction.
            let Segment2::Line(segment) = segment else {
                continue;
            };
            if segment.start() == segment.end() {
                return Err(CurveError::ZeroLengthLine);
            }
            match segment
                .start()
                .distance_squared(segment.end())
                .zero_status()
            {
                hyperreal::ZeroKnowledge::Zero => return Err(CurveError::ZeroLengthLine),
                hyperreal::ZeroKnowledge::NonZero | hyperreal::ZeroKnowledge::Unknown => {}
            }
        }

        validate_segment_connections(&segments)?;
        Ok(Self { segments })
    }

    /// Store the sequence verbatim, accepting empty and disconnected inputs.
    /// Callers must establish the required nonempty, connected domain before
    /// using operations that assume a valid string.
    pub const fn new_unchecked(segments: Vec<Segment2>) -> Self {
        Self { segments }
    }

    /// Join consecutive vertices using each starting vertex's bulge. Require
    /// at least two vertices. There is no automatic closing segment, and
    /// invalid segment geometry or connectivity propagates as an error.
    /// A refused segment buffer returns [`CurveError::StorageUnavailable`].
    pub fn from_bulge_vertices(vertices: &[BulgeVertex2]) -> CurveResult<Self> {
        if vertices.len() < 2 {
            return Err(CurveError::InsufficientVertices);
        }

        let mut segments =
            crate::storage::require_slots(crate::storage::workspace(vertices.len() - 1))?;
        for adjacent in vertices.windows(2) {
            segments.push(adjacent[0].segment_to(&adjacent[1])?);
        }
        Self::try_new(segments)
    }

    /// Returns the segments in order.
    pub fn segments(&self) -> &[Segment2] {
        &self.segments
    }

    /// Consumes the curve string and returns its segments.
    pub fn into_segments(self) -> Vec<Segment2> {
        self.segments
    }

    /// Returns the segment count.
    pub fn len(&self) -> usize {
        self.segments.len()
    }

    /// Returns true when there are no segments.
    pub fn is_empty(&self) -> bool {
        self.segments.is_empty()
    }

    /// Returns the first point of the curve string.
    pub fn start(&self) -> Option<&Point2> {
        self.segments.first().map(Segment2::start)
    }

    /// Returns the final point of the curve string.
    pub fn end(&self) -> Option<&Point2> {
        self.segments.last().map(Segment2::end)
    }

    /// Test for zero squared distance between the selected endpoints under
    /// the active policy. Empty operands are invalid. Unresolved incidence
    /// or denied work blocks the decision.
    pub fn endpoint_connection(
        &self,
        other: &Self,
        first_endpoint: CurveStringEndpoint2,
        second_endpoint: CurveStringEndpoint2,
    ) -> crate::ExactCurveResult<bool> {
        self.endpoint_connection_with_policy(
            other,
            first_endpoint,
            second_endpoint,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Classification,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
        })
    }

    /// [`Self::endpoint_connection`] under an explicit predicate policy.
    pub(crate) fn endpoint_connection_with_policy(
        &self,
        other: &Self,
        first_endpoint: CurveStringEndpoint2,
        second_endpoint: CurveStringEndpoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        crate::policy::classify_result_with_work(|| {
            Ok(self
                .classify_endpoint_pair(other, first_endpoint, second_endpoint, policy)?
                .1)
        })
    }

    /// Join and orient the strings at their sole matching endpoint pair.
    /// Return `None` when every pair is disjoint. Multiple matches or an
    /// unresolved comparison block the choice. Empty inputs are invalid.
    /// Reversal writes directly into the fallible output buffer.
    pub fn link_connected_endpoints(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<Option<CurveString2>> {
        self.link_connected_endpoints_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::link_connected_endpoints`] under an explicit predicate policy.
    pub(crate) fn link_connected_endpoints_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveString2>>> {
        crate::policy::classify_result_with_work(|| {
            let pairs = self.endpoint_link_pairs(other, policy)?;
            let mut exact_kind = None;
            let mut unresolved = None;
            for pair in pairs {
                match pair.connection {
                    Classification::Decided(true) => {
                        if exact_kind.replace(pair.kind).is_some() {
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => unresolved = Some(reason),
                }
            }
            if let Some(reason) = unresolved {
                return Ok(Classification::Uncertain(reason));
            }
            match exact_kind {
                Some(kind) => Ok(Classification::Decided(Some(linked_curve_string(
                    self, other, kind,
                )?))),
                None => Ok(Classification::Decided(None)),
            }
        })
    }

    /// Join each input to the accumulated string by its unique matching
    /// endpoint pair, allowing reversals. Empty input is invalid. A missing
    /// or ambiguous link or refused segment buffer blocks the chain
    /// without returning a prefix.
    pub fn link_ordered_connected_endpoints(
        curve_strings: impl IntoIterator<Item = Self>,
    ) -> crate::ExactCurveResult<CurveString2> {
        Self::link_ordered_connected_endpoints_with_policy(
            curve_strings,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::link_ordered_connected_endpoints`] under an explicit predicate policy.
    pub(crate) fn link_ordered_connected_endpoints_with_policy(
        curve_strings: impl IntoIterator<Item = Self>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let mut iter = curve_strings.into_iter();
            let Some(mut accumulated) = iter.next() else {
                return Err(CurveError::EmptyCurveString);
            };
            for next in iter {
                accumulated =
                    match accumulated.link_connected_endpoints_with_policy(&next, policy)? {
                        Classification::Decided(Some(linked)) => linked,
                        Classification::Decided(None) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
            }
            Ok(Classification::Decided(accumulated))
        })
    }

    /// Insert a line from this end to the other start in the given order.
    /// Already connected endpoints block construction of a zero-length line.
    /// The output buffer must hold both strings and the connector.
    pub fn connect_end_to_start_with_line(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.connect_end_to_start_with_line_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::connect_end_to_start_with_line`] under an explicit predicate policy.
    pub(crate) fn connect_end_to_start_with_line_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        self.connect_endpoints_with_line_with_policy(
            other,
            CurveStringLinkKind2::FirstEndToSecondStart,
            policy,
        )
    }

    /// Orient both strings as specified and bridge the selected endpoints
    /// with a straight line. Coincident endpoints, unresolved separation
    /// and a refused segment buffer block the operation.
    pub fn connect_endpoints_with_line(
        &self,
        other: &Self,
        kind: CurveStringLinkKind2,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.connect_endpoints_with_line_with_policy(
            other,
            kind,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::connect_endpoints_with_line`] under an explicit predicate policy.
    pub(crate) fn connect_endpoints_with_line_with_policy(
        &self,
        other: &Self,
        kind: CurveStringLinkKind2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            match self.endpoint_pair_for_kind(other, kind, policy)?.connection {
                Classification::Decided(true) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                }
                Classification::Decided(false) => {
                    let curve_string = connected_curve_string(self, other, kind)?;
                    Ok(Classification::Decided(curve_string))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })
    }

    /// Require all four endpoint pairs to be disconnected and bridge the
    /// unique minimum squared distance. A tie at that minimum, an existing
    /// connection or an undecided comparison blocks the selection.
    /// Refused output storage blocks construction after selection.
    pub fn connect_nearest_endpoints_with_line(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.connect_nearest_endpoints_with_line_with_policy(
            other,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::connect_nearest_endpoints_with_line`] under an explicit predicate policy.
    pub(crate) fn connect_nearest_endpoints_with_line_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let mut best: Option<(CurveStringLinkKind2, Real)> = None;
            let mut best_is_tied = false;
            for pair in self.endpoint_link_pairs(other, policy)? {
                match pair.connection {
                    Classification::Decided(true) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Decided(false) => {}
                }
                match best.as_ref() {
                    None => best = Some((pair.kind, pair.distance_squared)),
                    Some((_, best_distance)) => {
                        match compare_reals(&pair.distance_squared, best_distance, policy) {
                            Some(Ordering::Less) => {
                                best = Some((pair.kind, pair.distance_squared));
                                best_is_tied = false;
                            }
                            Some(Ordering::Equal) => best_is_tied = true,
                            Some(Ordering::Greater) => {}
                            None => {
                                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                            }
                        }
                    }
                }
            }
            if best_is_tied {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            let Some((kind, _)) = best else {
                return Err(CurveError::EmptyCurveString);
            };
            let curve_string = connected_curve_string(self, other, kind)?;
            Ok(Classification::Decided(curve_string))
        })
    }

    /// Merges adjacent same-direction line segments when collinearity is certified.
    ///
    /// Each merged run becomes a new line between its outer vertices. The
    /// result carries no mapping to the removed junctions. Arcs and collinear
    /// reversals interrupt a run. Unresolved collinearity or direction
    /// blocks the merge. An approximate terminal cannot certify a
    /// removable junction. If the first support test is inconclusive,
    /// a strict test from the other end can still prove a corner.
    /// A refused output buffer blocks construction
    /// with [`UncertaintyReason::StorageUnavailable`].
    pub fn merge_adjacent_collinear_lines(&self) -> crate::ExactCurveResult<CurveString2> {
        self.merge_adjacent_collinear_lines_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::merge_adjacent_collinear_lines`] under an explicit predicate policy.
    pub(crate) fn merge_adjacent_collinear_lines_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let mut merged_segments = decided!(crate::storage::workspace(self.len()), Ok);
            let mut current_segment = self
                .segments
                .first()
                .cloned()
                .ok_or(CurveError::EmptyCurveString)?;

            for next_segment in self.segments.iter().skip(1) {
                match merge_adjacent_line_segments(&current_segment, next_segment, policy)? {
                    Classification::Decided(Some(merged)) => {
                        current_segment = Segment2::Line(merged);
                    }
                    Classification::Decided(None) => {
                        merged_segments.push(current_segment);
                        current_segment = next_segment.clone();
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }

            merged_segments.push(current_segment);
            CurveString2::try_new(merged_segments).map(Classification::Decided)
        })
    }

    /// Removes adjacent exact reversed duplicate segment pairs.
    ///
    /// This is a structural de-duplication utility for authored backtracking,
    /// not an overlap resolver: only a structural match to the reversed segment is removed.
    /// Same-support partial overlaps, same-direction repeats, and geometric
    /// coincidences with different segmentation remain intact for the
    /// arrangement pipeline. If every segment cancels, no empty `CurveString2`
    /// is materialized and the evidence carries an explicit boundary blocker.
    /// A refused segment stack returns [`UncertaintyReason::StorageUnavailable`]
    /// before examining the first pair. Comparison does not build a reversed arc.
    pub fn remove_adjacent_reversed_duplicates(&self) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let mut retained = decided!(crate::storage::workspace(self.len()), Ok);

            for segment in self.segments.iter().cloned() {
                if retained
                    .last()
                    .is_some_and(|previous: &Segment2| previous.is_reverse_of(&segment))
                {
                    retained.pop();
                } else {
                    retained.push(segment);
                }
            }

            if retained.is_empty() {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }

            CurveString2::try_new(retained).map(Classification::Decided)
        })
    }

    /// Keep the nonempty forward interval between segment-local cuts.
    /// Missing indices, out-of-domain fractions and reversed or empty
    /// ranges are invalid. Whole segments keep their original definitions.
    /// An undecidable ordering blocks subdivision. The output reserves
    /// one slot per covered source segment before skipping empty ends.
    pub fn trim_between_parameters(
        &self,
        start: CurveStringTrimPoint2,
        end: CurveStringTrimPoint2,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.trim_between_parameters_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Subdivision,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
            })
    }

    /// [`Self::trim_between_parameters`] under an explicit predicate policy.
    pub(crate) fn trim_between_parameters_with_policy(
        &self,
        start: CurveStringTrimPoint2,
        end: CurveStringTrimPoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            validate_trim_point(self, &start, policy)?;
            validate_trim_point(self, &end, policy)?;
            match compare_trim_points(&start, &end, policy) {
                Some(Ordering::Less) => {}
                Some(Ordering::Equal | Ordering::Greater) => {
                    return Err(CurveError::InvalidCurveRange);
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }

            let mut trimmed_segments = decided!(
                storage::workspace(end.segment_index - start.segment_index + 1),
                Ok
            );
            #[allow(
                clippy::needless_range_loop,
                reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
            )]
            for source_segment_index in start.segment_index..=end.segment_index {
                let range_start = if source_segment_index == start.segment_index {
                    start.param.clone()
                } else {
                    Real::zero()
                };
                let range_end = if source_segment_index == end.segment_index {
                    end.param.clone()
                } else {
                    Real::one()
                };
                let source_range = ParamRange::new(range_start, range_end);
                match trim_segment_by_range(
                    &self.segments[source_segment_index],
                    &source_range,
                    policy,
                )? {
                    SegmentTrimMaterialization::Materialized(segment) => {
                        trimmed_segments.push(segment);
                    }
                    SegmentTrimMaterialization::SkippedEmpty => {}
                    SegmentTrimMaterialization::Unresolved(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }

            if trimmed_segments.is_empty() {
                return Err(CurveError::InvalidCurveRange);
            }
            CurveString2::try_new(trimmed_segments).map(Classification::Decided)
        })
    }

    /// Keep the forward interval between two unambiguous point locations.
    /// Count an adjacent end and start as a single junction. Missing or
    /// repeated nonadjacent locations block selection.
    ///
    /// A full circle visits its seam at both zero and one. If both cuts
    /// lie on that circle, keep the unique positive forward interval,
    /// including a whole turn for two seam cuts. With the other cut
    /// outside the circle the seam is ambiguous. Use
    /// [`Self::trim_between_parameters`] to select a visit explicitly.
    /// A whole intervening circle retains its traversal.
    /// A refused location or segment buffer blocks the entire trim.
    pub fn trim_between_points(
        &self,
        start_point: &Point2,
        end_point: &Point2,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.trim_between_points_with_policy(
            start_point,
            end_point,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
        })
    }

    /// [`Self::trim_between_points`] under an explicit predicate policy.
    pub(crate) fn trim_between_points_with_policy(
        &self,
        start_point: &Point2,
        end_point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let start = decided!(locate_trim_point(self, start_point, policy)?, Ok);
            let end = decided!(locate_trim_point(self, end_point, policy)?, Ok);

            if (start.is_seam() || end.is_seam()) && start.segment_index() != end.segment_index() {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            let start = start.into_cut(self, CurveStringEndpoint2::Start);
            let end = end.into_cut(self, CurveStringEndpoint2::End);
            match compare_trim_points(&start.trim_point, &end.trim_point, policy) {
                Some(Ordering::Less) => {}
                Some(Ordering::Equal | Ordering::Greater) => {
                    return Err(CurveError::InvalidCurveRange);
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }

            self.trim_between_located_points(start, end, policy)
        })
    }

    /// Require one isolated point record from each cutter and trim between
    /// the located points in cutter order. Overlaps, repeated hits and
    /// uncertain contacts block selection, even at a common vertex.
    /// A single hit at a full circle's seam follows the visit rules of
    /// [`Self::trim_between_points`].
    /// Missing geometric bounds permit a full scan. Refused storage for
    /// bounds, sweep, contacts, locations or retained segments stops the trim.
    pub fn trim_between_curve_intersections(
        &self,
        start_cutter: &Self,
        end_cutter: &Self,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.trim_between_curve_intersections_with_policy(
            start_cutter,
            end_cutter,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Subdivision, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Subdivision, value)
        })
    }

    /// [`Self::trim_between_curve_intersections`] under an explicit predicate policy.
    pub(crate) fn trim_between_curve_intersections_with_policy(
        &self,
        start_cutter: &Self,
        end_cutter: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let source_boxes = decided!(segment_query_bounds(self.segments()), Ok);
            let start_boxes = decided!(segment_query_bounds(start_cutter.segments()), Ok);
            let end_boxes = decided!(segment_query_bounds(end_cutter.segments()), Ok);
            let start_events = intersect_curve_strings_with_cached_aabbs(
                self,
                start_cutter,
                &source_boxes,
                &start_boxes,
                policy,
            )?;
            let end_events = intersect_curve_strings_with_cached_aabbs(
                self,
                end_cutter,
                &source_boxes,
                &end_boxes,
                policy,
            )?;
            self.trim_between_curve_intersection_events(start_events, end_events, policy)
        })
    }

    /// Move one outer vertex along its existing support. A line target
    /// must lie beyond that end. An arc target must lie on the circle
    /// outside the old sweep. Reject an empty string and block off-support,
    /// ambiguous or nonextending choices. Refusal to copy the source
    /// segment array leaves the original endpoints available for retry.
    pub fn extend_endpoint_to_point(
        &self,
        endpoint: CurveStringEndpoint2,
        target_point: Point2,
    ) -> crate::ExactCurveResult<CurveString2> {
        self.extend_endpoint_to_point_with_policy(
            endpoint,
            target_point,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::extend_endpoint_to_point`] under an explicit predicate policy.
    pub(crate) fn extend_endpoint_to_point_with_policy(
        &self,
        endpoint: CurveStringEndpoint2,
        target_point: Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let source_segment_index = match endpoint {
                CurveStringEndpoint2::Start => 0,
                CurveStringEndpoint2::End => self
                    .len()
                    .checked_sub(1)
                    .ok_or(CurveError::EmptyCurveString)?,
            };
            let segment = self
                .segments
                .get(source_segment_index)
                .ok_or(CurveError::EmptyCurveString)?;
            match segment {
                Segment2::Line(line) => self.extend_line_endpoint_segment_to_point(
                    endpoint,
                    source_segment_index,
                    line,
                    target_point,
                    policy,
                ),
                Segment2::Arc(arc) => self.extend_arc_endpoint_segment_to_point(
                    endpoint,
                    source_segment_index,
                    arc,
                    target_point,
                    policy,
                ),
            }
        })
    }

    /// Require incidence on the supporting line and a parameter strictly beyond the
    /// selected end. Rebuild the outer line and recheck the junctions. A point in the
    /// old interval cannot extend the string.
    fn extend_line_endpoint_segment_to_point(
        &self,
        endpoint: CurveStringEndpoint2,
        source_segment_index: usize,
        line: &LineSeg2,
        target_point: Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        match line.classify_point_with_policy(&target_point, policy) {
            Classification::Decided(crate::LineSide::On) => {}
            Classification::Decided(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        let source_param = decided!(line_point_parameter(line, &target_point, policy)?, Ok);
        let outside = match endpoint {
            CurveStringEndpoint2::Start => compare_reals(&source_param, &Real::zero(), policy),
            CurveStringEndpoint2::End => compare_reals(&source_param, &Real::one(), policy),
        };
        match (endpoint, outside) {
            (CurveStringEndpoint2::Start, Some(Ordering::Less))
            | (CurveStringEndpoint2::End, Some(Ordering::Greater)) => {}
            (_, Some(_)) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            (_, None) => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }

        let output_segment = match endpoint {
            CurveStringEndpoint2::Start => LineSeg2::try_new(target_point, line.end().clone())?,
            CurveStringEndpoint2::End => LineSeg2::try_new(line.start().clone(), target_point)?,
        };
        let mut segments = decided!(storage::copy(&self.segments), Ok);
        segments[source_segment_index] = Segment2::Line(output_segment);
        CurveString2::try_new(segments).map(Classification::Decided)
    }

    /// Extend the directed arc to an incident point outside its current sweep. Require
    /// the new sweep to contain the replaced endpoint and an interior representative
    /// before validating the result.
    fn extend_arc_endpoint_segment_to_point(
        &self,
        endpoint: CurveStringEndpoint2,
        source_segment_index: usize,
        arc: &CircularArc2,
        target_point: Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        let radius_delta = target_point.distance_squared(arc.center()) - arc.radius_squared();
        match is_zero(&radius_delta, policy) {
            Some(true) => {}
            Some(false) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }

        match arc.contains_point_with_policy(&target_point, policy) {
            Classification::Decided(false) => {}
            Classification::Decided(true) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        let extended_arc = match endpoint {
            CurveStringEndpoint2::Start => CircularArc2::new_unchecked_with_radius(
                target_point,
                arc.end().clone(),
                arc.center().clone(),
                arc.radius_squared(),
                arc.is_clockwise(),
                None,
            )?,
            CurveStringEndpoint2::End => CircularArc2::new_unchecked_with_radius(
                arc.start().clone(),
                target_point,
                arc.center().clone(),
                arc.radius_squared(),
                arc.is_clockwise(),
                None,
            )?,
        };

        let retained_endpoint = match endpoint {
            CurveStringEndpoint2::Start => arc.start(),
            CurveStringEndpoint2::End => arc.end(),
        };
        match extended_arc.contains_point_with_policy(retained_endpoint, policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        let representative = decided!(arc.representative_point_with_policy(policy)?, Ok);
        match extended_arc.contains_point_with_policy(&representative, policy) {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }

        let mut segments = decided!(storage::copy(&self.segments), Ok);
        segments[source_segment_index] = Segment2::Arc(extended_arc);
        CurveString2::try_new(segments).map(Classification::Decided)
    }

    /// Require exactly one point record per cutter and no blocking relations. Locate
    /// those coordinates on this string again to detect ambiguous visits and enforce
    /// traversal order.
    pub(crate) fn trim_between_curve_intersection_events(
        &self,
        start_events: Vec<CurveStringIntersection>,
        end_events: Vec<CurveStringIntersection>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        crate::policy::classify_result_with_work(|| {
            let start_point = match single_curve_trim_hit(&start_events) {
                Ok(point) => point,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let end_point = match single_curve_trim_hit(&end_events) {
                Ok(point) => point,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };

            self.trim_between_points_with_policy(start_point, end_point, policy)
        })
    }

    /// Assemble a nonempty trim between ordered locations. Use the supplied points at
    /// the cuts and stored vertices elsewhere. A blocked restriction prevents
    /// publication of the whole string.
    fn trim_between_located_points(
        &self,
        start: LocatedTrimPoint2,
        end: LocatedTrimPoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveString2>> {
        let mut trimmed_segments = decided!(
            storage::workspace(end.trim_point.segment_index - start.trim_point.segment_index + 1),
            Ok
        );
        #[allow(
            clippy::needless_range_loop,
            reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
        )]
        for source_segment_index in start.trim_point.segment_index..=end.trim_point.segment_index {
            let range_start = if source_segment_index == start.trim_point.segment_index {
                start.trim_point.param.clone()
            } else {
                Real::zero()
            };
            let range_end = if source_segment_index == end.trim_point.segment_index {
                end.trim_point.param.clone()
            } else {
                Real::one()
            };
            let range_start_point = if source_segment_index == start.trim_point.segment_index {
                start.point.clone()
            } else {
                self.segments[source_segment_index].start().clone()
            };
            let range_end_point = if source_segment_index == end.trim_point.segment_index {
                end.point.clone()
            } else {
                self.segments[source_segment_index].end().clone()
            };
            let source_range = ParamRange::new(range_start, range_end);
            match trim_segment_by_point_range(
                &self.segments[source_segment_index],
                &source_range,
                &range_start_point,
                &range_end_point,
                policy,
            )? {
                SegmentTrimMaterialization::Materialized(segment) => {
                    trimmed_segments.push(segment);
                }
                SegmentTrimMaterialization::SkippedEmpty => {}
                SegmentTrimMaterialization::Unresolved(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }

        if trimmed_segments.is_empty() {
            return Err(CurveError::InvalidCurveRange);
        }
        CurveString2::try_new(trimmed_segments).map(Classification::Decided)
    }

    /// Return point, overlap and uncertain segment relations in lexicographic
    /// source index order. Missing bounds leave the pair eligible. An empty
    /// list means no contacts survived. Refused storage for bounds, a
    /// sweep or contacts blocks the operation. Denied work or cancellation
    /// also blocks disjoint queries.
    pub fn intersect_curve_string(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<Vec<CurveStringIntersection>> {
        self.intersect_curve_string_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Intersection,
                    cause,
                )
            })
    }

    /// [`Self::intersect_curve_string`] under an explicit predicate policy.
    pub(crate) fn intersect_curve_string_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Vec<CurveStringIntersection>> {
        crate::policy::check_curve_work()?;
        let self_boxes = crate::policy::require_projection(segment_query_bounds(self.segments()))?;
        let other_boxes =
            crate::policy::require_projection(segment_query_bounds(other.segments()))?;
        intersect_curve_strings_with_cached_aabbs(self, other, &self_boxes, &other_boxes, policy)
    }

    /// Count available segment boxes and test whether their union is decided.
    ///
    /// A geometric decline leaves that segment uncounted. Later segments
    /// still contribute. Separate scans read symbolic dependencies and exact
    /// scalar facts, counting shared endpoints on both segments.
    ///
    /// The temporary box row grows with the segment count. Refused storage
    /// or exhausted work returns a classification blocker without a summary.
    pub fn structural_facts(&self) -> crate::ExactCurveResult<crate::CurveStringFacts> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            crate::prepared::curve_string_facts(self),
        )
    }

    /// Borrow the selected outer vertex. An unchecked empty sequence has neither
    /// endpoint.
    fn endpoint(&self, endpoint: CurveStringEndpoint2) -> CurveResult<&Point2> {
        match endpoint {
            CurveStringEndpoint2::Start => self.start().ok_or(CurveError::EmptyCurveString),
            CurveStringEndpoint2::End => self.end().ok_or(CurveError::EmptyCurveString),
        }
    }

    /// Return the squared endpoint distance and the policy decision on its vanishing.
    /// Preserve an unresolved sign independently of the distance expression.
    fn classify_endpoint_pair(
        &self,
        other: &Self,
        first_endpoint: CurveStringEndpoint2,
        second_endpoint: CurveStringEndpoint2,
        policy: &CurveContext,
    ) -> CurveResult<(Real, Classification<bool>)> {
        let first_point = self.endpoint(first_endpoint)?;
        let second_point = other.endpoint(second_endpoint)?;
        let distance_squared = first_point.distance_squared(second_point);
        let connection = match is_zero(&distance_squared, policy) {
            Some(is_connected) => Classification::Decided(is_connected),
            None => Classification::Uncertain(UncertaintyReason::RealSign),
        };
        Ok((distance_squared, connection))
    }

    /// Evaluate the four oriented endpoint choices in link order so uniqueness and
    /// distance comparisons consider the same pairs.
    fn endpoint_link_pairs(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<[CurveStringEndpointPair2; 4]> {
        Ok([
            self.endpoint_pair_for_kind(
                other,
                CurveStringLinkKind2::FirstEndToSecondStart,
                policy,
            )?,
            self.endpoint_pair_for_kind(other, CurveStringLinkKind2::FirstEndToSecondEnd, policy)?,
            self.endpoint_pair_for_kind(
                other,
                CurveStringLinkKind2::FirstStartToSecondStart,
                policy,
            )?,
            self.endpoint_pair_for_kind(
                other,
                CurveStringLinkKind2::FirstStartToSecondEnd,
                policy,
            )?,
        ])
    }

    /// Map a link orientation to endpoints on the original operands and attach their
    /// separation and connection evidence.
    fn endpoint_pair_for_kind(
        &self,
        other: &Self,
        kind: CurveStringLinkKind2,
        policy: &CurveContext,
    ) -> CurveResult<CurveStringEndpointPair2> {
        let (first_endpoint, second_endpoint) = match kind {
            CurveStringLinkKind2::FirstEndToSecondStart => {
                (CurveStringEndpoint2::End, CurveStringEndpoint2::Start)
            }
            CurveStringLinkKind2::FirstEndToSecondEnd => {
                (CurveStringEndpoint2::End, CurveStringEndpoint2::End)
            }
            CurveStringLinkKind2::FirstStartToSecondStart => {
                (CurveStringEndpoint2::Start, CurveStringEndpoint2::Start)
            }
            CurveStringLinkKind2::FirstStartToSecondEnd => {
                (CurveStringEndpoint2::Start, CurveStringEndpoint2::End)
            }
        };
        let (distance_squared, connection) =
            self.classify_endpoint_pair(other, first_endpoint, second_endpoint, policy)?;
        Ok(CurveStringEndpointPair2 {
            kind,
            distance_squared,
            connection,
        })
    }
}

impl CurveStringTrimPoint2 {
    /// Store a zero-based segment index and fraction without checking a
    /// particular string. The trim operation checks the index and range.
    pub const fn new(segment_index: usize, param: Real) -> Self {
        Self {
            segment_index,
            param,
        }
    }

    /// Returns the source segment index.
    pub const fn segment_index(&self) -> usize {
        self.segment_index
    }

    /// Returns the local segment parameter.
    pub const fn param(&self) -> &Real {
        &self.param
    }
}

/// Outcome of restricting a single source segment while assembling a string in traversal
/// order.
enum SegmentTrimMaterialization {
    /// A positive-length piece is ready for connectivity validation.
    Materialized(
        /// The retained line or circular arc in the source direction.
        Segment2,
    ),
    /// The selected parameter range has zero width and contributes no segment.
    SkippedEmpty,
    /// The caller must stop assembling the trim.
    Unresolved(
        /// Decision that prevented materialization of this interval.
        UncertaintyReason,
    ),
}

/// One occurrence of a point on a string, retaining both its local chart and the
/// coordinate used to establish incidence.
#[derive(Clone, Debug, PartialEq)]
struct LocatedTrimPoint2 {
    /// The segment index and local parameter distinguish different visits to the same
    /// point.
    trim_point: CurveStringTrimPoint2,
    /// Incident coordinate reused as the new vertex without reevaluation from an angular
    /// fraction.
    point: Point2,
}

/// One oriented endpoint choice with the evidence needed for direct linking or a nearest
/// connector.
struct CurveStringEndpointPair2 {
    /// Reversal and concatenation choice if this pair is selected.
    kind: CurveStringLinkKind2,
    /// Squared chord length used to compare candidates without square roots.
    distance_squared: Real,
    /// Whether the endpoints coincide under the active policy.
    connection: Classification<bool>,
}

/// Borrow the only isolated point, counting repeated records separately.
/// Keep scanning after a second hit so a later overlap or undecided
/// relation retains its diagnostic. Resource refusals are terminal.
fn single_curve_trim_hit(events: &[CurveStringIntersection]) -> Result<&Point2, UncertaintyReason> {
    let mut point = None;
    let mut multiple = false;
    let mut blocker = None;
    for event in events {
        let next = match &event.relation {
            SegmentIntersection::LineLine(LineLineIntersection::None)
            | SegmentIntersection::LineArc {
                result: LineArcIntersection::None,
                ..
            }
            | SegmentIntersection::ArcArc(ArcArcIntersection::None) => continue,
            SegmentIntersection::LineLine(LineLineIntersection::Point { point, .. }) => point,
            SegmentIntersection::LineArc {
                result: LineArcIntersection::Point(hit),
                ..
            } => &hit.point,
            SegmentIntersection::ArcArc(ArcArcIntersection::Point(hit)) => &hit.point,
            SegmentIntersection::LineArc {
                result: LineArcIntersection::TwoPoints { .. },
                ..
            }
            | SegmentIntersection::ArcArc(ArcArcIntersection::TwoPoints { .. }) => {
                multiple = true;
                continue;
            }
            SegmentIntersection::LineLine(LineLineIntersection::Overlap { .. })
            | SegmentIntersection::ArcArc(
                ArcArcIntersection::Overlap { .. }
                | ArcArcIntersection::OverlapAndPoint { .. }
                | ArcArcIntersection::TwoOverlaps(_),
            ) => {
                blocker = Some(UncertaintyReason::Unsupported);
                continue;
            }
            SegmentIntersection::LineLine(LineLineIntersection::Uncertain { reason })
            | SegmentIntersection::LineArc {
                result: LineArcIntersection::Uncertain { reason },
                ..
            }
            | SegmentIntersection::ArcArc(ArcArcIntersection::Uncertain { reason }) => {
                if reason.is_resource_failure() {
                    return Err(*reason);
                }
                blocker = Some(*reason);
                continue;
            }
        };
        multiple |= point.replace(next).is_some();
    }
    match (blocker, multiple, point) {
        (Some(reason), _, _) => Err(reason),
        (None, false, Some(point)) => Ok(point),
        _ => Err(UncertaintyReason::Boundary),
    }
}

/// For adjacent lines sharing a junction, require collinearity and a strictly positive
/// direction dot product. A merge constructs a new line between the outer vertices.
/// Removing a vertex requires proof even under APPROXIMATE_512.
/// Testing the other support can expose a short nonzero turn without
/// subtracting nearly equal terms. Use that test only to keep a vertex.
/// A second inconclusive result leaves the original blocker intact.
pub(crate) fn merge_adjacent_line_segments(
    current: &Segment2,
    next: &Segment2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<LineSeg2>>> {
    let (Segment2::Line(current), Segment2::Line(next)) = (current, next) else {
        return Ok(Classification::Decided(None));
    };

    let policy = &policy.strict_counterpart();
    match current.classify_point_with_policy(next.end(), policy) {
        Classification::Decided(LineSide::On) => {}
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(UncertaintyReason::Predicate) => {
            let reverse = crate::policy::classify_with_work(|| {
                next.classify_point_with_policy(current.start(), policy)
            });
            return Ok(match reverse {
                Classification::Decided(LineSide::Left | LineSide::Right) => {
                    Classification::Decided(None)
                }
                Classification::Decided(LineSide::On) => {
                    Classification::Uncertain(UncertaintyReason::Predicate)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    let (current_dx, current_dy) = current.delta();
    let (next_dx, next_dy) = next.delta();
    let dot = (&current_dx * &next_dx) + (&current_dy * &next_dy);
    match real_sign(&dot, policy) {
        Some(RealSign::Positive) => Ok(Classification::Decided(Some(LineSeg2::try_new(
            current.start().clone(),
            next.end().clone(),
        )?))),
        Some(RealSign::Zero | RealSign::Negative) => Ok(Classification::Decided(None)),
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Reject a missing segment or a proved parameter outside the unit interval. An
/// unresolved comparison leaves ordering and endpoint checks to the trim kernel.
fn validate_trim_point(
    curve_string: &CurveString2,
    point: &CurveStringTrimPoint2,
    policy: &CurveContext,
) -> CurveResult<()> {
    if point.segment_index >= curve_string.len() {
        return Err(CurveError::InvalidCurveRange);
    }
    match in_closed_unit_interval(&point.param, policy) {
        Some(true) => Ok(()),
        Some(false) => Err(CurveError::InvalidCurveParameter),
        None => Ok(()),
    }
}

/// Order locations by segment index, comparing local parameters under the policy only
/// within one segment.
fn compare_trim_points(
    start: &CurveStringTrimPoint2,
    end: &CurveStringTrimPoint2,
    policy: &CurveContext,
) -> Option<Ordering> {
    match start.segment_index.cmp(&end.segment_index) {
        Ordering::Less => Some(Ordering::Less),
        Ordering::Greater => Some(Ordering::Greater),
        Ordering::Equal => compare_reals(&start.param, &end.param, policy),
    }
}

/// Validate local direction and distinguish zero width from a full interval before
/// restricting the source. Reuse a full segment, including its retained construction
/// evidence.
fn trim_segment_by_range(
    source_segment: &Segment2,
    source_range: &ParamRange,
    policy: &CurveContext,
) -> CurveResult<SegmentTrimMaterialization> {
    let ordering = match compare_reals(source_range.start(), source_range.end(), policy) {
        Some(ordering) => ordering,
        None => {
            return Ok(SegmentTrimMaterialization::Unresolved(
                UncertaintyReason::Ordering,
            ));
        }
    };
    match ordering {
        Ordering::Greater => return Err(CurveError::InvalidCurveRange),
        Ordering::Equal => return Ok(SegmentTrimMaterialization::SkippedEmpty),
        Ordering::Less => {}
    }

    let is_full_range = trim_range_is_full(source_range, policy);
    match is_full_range {
        Some(true) => Ok(SegmentTrimMaterialization::Materialized(
            source_segment.clone(),
        )),
        Some(false) => match source_segment {
            Segment2::Line(line) => trim_line_segment_by_range(line, source_range),
            Segment2::Arc(arc) => trim_arc_segment_by_range(arc, source_range, policy),
        },
        None => Ok(SegmentTrimMaterialization::Unresolved(
            UncertaintyReason::Ordering,
        )),
    }
}

/// Evaluate the ordered endpoints on the line and retain its supporting line, offset
/// provenance and forward direction in the fragment.
fn trim_line_segment_by_range(
    line: &LineSeg2,
    source_range: &ParamRange,
) -> CurveResult<SegmentTrimMaterialization> {
    let start = line.point_at(source_range.start().clone())?;
    let end = line.point_at(source_range.end().clone())?;
    line.fragment_between_with_certified_direction(start, end, false)
        .map(Segment2::Line)
        .map(SegmentTrimMaterialization::Materialized)
}

/// Evaluate two sweep fractions and restrict the parent arc with the same range. An
/// unresolved endpoint or fragment blocks the trim.
fn trim_arc_segment_by_range(
    arc: &CircularArc2,
    source_range: &ParamRange,
    policy: &CurveContext,
) -> CurveResult<SegmentTrimMaterialization> {
    let start = match arc.point_at_sweep_fraction_with_policy(source_range.start(), policy)? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            return Ok(SegmentTrimMaterialization::Unresolved(reason));
        }
    };
    let end = match arc.point_at_sweep_fraction_with_policy(source_range.end(), policy)? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            return Ok(SegmentTrimMaterialization::Unresolved(reason));
        }
    };
    match arc.fragment_between_sweep_range(start, end, source_range, policy)? {
        Classification::Decided(fragment) => Ok(SegmentTrimMaterialization::Materialized(
            Segment2::Arc(fragment),
        )),
        Classification::Uncertain(reason) => Ok(SegmentTrimMaterialization::Unresolved(reason)),
    }
}

/// Restrict an ordered interval using already located vertices. Skip zero width, reject
/// reversed bounds and preserve source support when constructing the piece.
fn trim_segment_by_point_range(
    source_segment: &Segment2,
    source_range: &ParamRange,
    start_point: &Point2,
    end_point: &Point2,
    policy: &CurveContext,
) -> CurveResult<SegmentTrimMaterialization> {
    let ordering = match compare_reals(source_range.start(), source_range.end(), policy) {
        Some(ordering) => ordering,
        None => {
            return Ok(SegmentTrimMaterialization::Unresolved(
                UncertaintyReason::Ordering,
            ));
        }
    };
    match ordering {
        Ordering::Greater => return Err(CurveError::InvalidCurveRange),
        Ordering::Equal => return Ok(SegmentTrimMaterialization::SkippedEmpty),
        Ordering::Less => {}
    }

    match source_segment {
        Segment2::Line(line) => line
            .fragment_between_with_certified_direction(
                start_point.clone(),
                end_point.clone(),
                false,
            )
            .map(Segment2::Line)
            .map(SegmentTrimMaterialization::Materialized),
        Segment2::Arc(arc) => {
            trim_arc_segment_by_point_range(arc, source_range, start_point, end_point, policy)
        }
    }
}

/// Check both points against the source arc. For positive width a return to the same
/// point needs proof of the full traversal before reusing the arc. Distinct endpoints
/// retain the parent sweep chart.
fn trim_arc_segment_by_point_range(
    source_arc: &CircularArc2,
    source_range: &ParamRange,
    start_point: &Point2,
    end_point: &Point2,
    policy: &CurveContext,
) -> CurveResult<SegmentTrimMaterialization> {
    match (
        source_arc.contains_point_with_policy(start_point, policy),
        source_arc.contains_point_with_policy(end_point, policy),
    ) {
        (Classification::Decided(true), Classification::Decided(true)) => {}
        (Classification::Decided(false), _) | (_, Classification::Decided(false)) => {
            return Err(CurveError::InvalidCurveRange);
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            return Ok(SegmentTrimMaterialization::Unresolved(reason));
        }
    }

    let distance = start_point.distance_squared(end_point);
    match is_zero(&distance, policy) {
        // The parameter interval already has positive width. A full
        // traversal of a circle returns to its seam without losing length.
        Some(true)
            if start_point == source_arc.start()
                && end_point == source_arc.end()
                && trim_range_is_full(source_range, &policy.strict_counterpart()) == Some(true) =>
        {
            Ok(SegmentTrimMaterialization::Materialized(Segment2::Arc(
                source_arc.clone(),
            )))
        }
        Some(true) => Ok(SegmentTrimMaterialization::Unresolved(
            UncertaintyReason::Boundary,
        )),
        Some(false) => match source_arc.fragment_between_sweep_range(
            start_point.clone(),
            end_point.clone(),
            source_range,
            policy,
        )? {
            Classification::Decided(fragment) => Ok(SegmentTrimMaterialization::Materialized(
                Segment2::Arc(fragment),
            )),
            Classification::Uncertain(reason) => Ok(SegmentTrimMaterialization::Unresolved(reason)),
        },
        None => Ok(SegmentTrimMaterialization::Unresolved(
            UncertaintyReason::RealSign,
        )),
    }
}

/// Check whether the range starts at zero and ends at one. An undecided bound leaves
/// full coverage unknown.
fn trim_range_is_full(range: &ParamRange, policy: &CurveContext) -> Option<bool> {
    let start_is_zero = compare_reals(range.start(), &Real::zero(), policy)? == Ordering::Equal;
    let end_is_one = compare_reals(range.end(), &Real::one(), policy)? == Ordering::Equal;
    Some(start_is_zero && end_is_one)
}

/// A point cut can identify one visit or both ends of a single full turn.
/// Preserve the latter choice until the other cut has also been located.
enum TrimVisits2 {
    /// One traversal position after merging adjacent junctions.
    Single(
        /// Prefer the outgoing segment when the cut is a shared vertex.
        LocatedTrimPoint2,
    ),
    /// Both endpoints of one full turn, including any adjacent joins.
    Seam(
        /// Index of the arc whose stored endpoints define the two cuts.
        usize,
    ),
}

impl TrimVisits2 {
    /// Whether the other cut must constrain the choice of visit.
    fn is_seam(&self) -> bool {
        matches!(self, Self::Seam(_))
    }

    /// The source segment on which the cut can be made.
    fn segment_index(&self) -> usize {
        match self {
            Self::Single(hit) => hit.trim_point.segment_index,
            Self::Seam(index) => *index,
        }
    }

    /// Once the other cut is known to lie on the same turn, only the
    /// first seam visit can begin a positive range and only the last can
    /// end one. Preserve the corresponding source endpoint in either case.
    fn into_cut(self, source: &CurveString2, endpoint: CurveStringEndpoint2) -> LocatedTrimPoint2 {
        match self {
            Self::Single(hit) => hit,
            Self::Seam(index) => {
                let segment = &source.segments[index];
                let (param, point) = match endpoint {
                    CurveStringEndpoint2::Start => (Real::zero(), segment.start()),
                    CurveStringEndpoint2::End => (Real::one(), segment.end()),
                };
                LocatedTrimPoint2 {
                    trim_point: CurveStringTrimPoint2::new(index, param),
                    point: point.clone(),
                }
            }
        }
    }
}

/// Test each segment for incidence and recover its local parameter. Unresolved incidence
/// blocks selection, as do missing or ambiguous locations.
fn locate_trim_point(
    curve_string: &CurveString2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<TrimVisits2>> {
    let mut located = Vec::new();
    for (segment_index, segment) in curve_string.segments().iter().enumerate() {
        match segment.contains_point_with_policy(point, policy) {
            Classification::Decided(true) => {
                let param = decided!(segment_point_parameter(segment, point, policy)?, Ok);
                decided!(
                    storage::push(
                        &mut located,
                        LocatedTrimPoint2 {
                            trim_point: CurveStringTrimPoint2::new(segment_index, param),
                            point: point.clone(),
                        }
                    ),
                    Ok
                );
            }
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }

    // Each segment contributes at most one hit, in traversal order.
    // An arc inverse returns literal zero at its start. For a full turn,
    // compare the incoming join there and the outgoing join at one.
    let mut seam = None;
    let mut previous = None;
    for mut hit in located {
        if let Some(left) = &previous
            && !adjacent_vertex_duplicate(left, &hit, policy)
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        let index = hit.trim_point.segment_index;
        if let Segment2::Arc(arc) = &curve_string.segments[index]
            && hit.trim_point.param.zero_status() == hyperreal::ZeroKnowledge::Zero
        {
            match arc.is_full_turn(policy) {
                Some(true) => {
                    if seam.replace(index).is_some() {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    hit.trim_point.param = Real::one();
                }
                Some(false) => {}
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        previous = Some(hit);
    }
    Ok(match (seam, previous) {
        (Some(index), _) => Classification::Decided(TrimVisits2::Seam(index)),
        (None, Some(hit)) => Classification::Decided(TrimVisits2::Single(hit)),
        (None, None) => Classification::Uncertain(UncertaintyReason::Boundary),
    })
}

/// Require adjacent source indices and the local parameters one then zero. Unresolved
/// fractions cannot certify a shared junction.
fn adjacent_vertex_duplicate(
    left: &LocatedTrimPoint2,
    right: &LocatedTrimPoint2,
    policy: &CurveContext,
) -> bool {
    if left.trim_point.segment_index + 1 != right.trim_point.segment_index {
        return false;
    }
    let left_at_end = compare_reals(&left.trim_point.param, &Real::one(), policy);
    let right_at_start = compare_reals(&right.trim_point.param, &Real::zero(), policy);
    left_at_end == Some(Ordering::Equal) && right_at_start == Some(Ordering::Equal)
}

/// Recover a local chart coordinate for a point already admitted by the segment's
/// incidence predicate.
fn segment_point_parameter(
    segment: &Segment2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    match segment {
        Segment2::Line(line) => line_point_parameter(line, point, policy),
        Segment2::Arc(arc) => arc_sweep_parameter(arc, point, policy),
    }
}

/// Invert the line chart along a nonzero component, preferring x. Permit parameters
/// outside the segment for extension and propagate an unresolved component or division
/// error.
fn line_point_parameter(
    line: &LineSeg2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    let (dx, dy) = line.delta();
    let delta = point.delta_from(line.start());
    match is_zero(&dx, policy) {
        Some(false) => (delta.0 / dx)
            .map(Classification::Decided)
            .map_err(Into::into),
        Some(true) => (delta.1 / dy)
            .map(Classification::Decided)
            .map_err(Into::into),
        None => match is_zero(&dy, policy) {
            Some(false) => (delta.1 / dy)
                .map(Classification::Decided)
                .map_err(Into::into),
            Some(true) => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        },
    }
}

/// Recover the directed fraction of the selected sweep for a point known to lie on the
/// arc.
fn arc_sweep_parameter(
    arc: &CircularArc2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    arc.sweep_fraction_for_incident_point(point, policy)
}

impl CurveStringIntersection {
    /// Returns the segment index in the first curve string.
    pub const fn a_segment_index(&self) -> usize {
        self.a_segment_index
    }

    /// Returns the segment index in the second curve string.
    pub const fn b_segment_index(&self) -> usize {
        self.b_segment_index
    }

    /// Returns the primitive family of the first source segment.
    pub const fn a_segment_kind(&self) -> SegmentKind {
        self.a_segment_kind
    }

    /// Returns the primitive family of the second source segment.
    pub const fn b_segment_kind(&self) -> SegmentKind {
        self.b_segment_kind
    }

    /// Returns the exact start point of the first source segment.
    pub const fn a_segment_start_point(&self) -> &Point2 {
        &self.a_segment_start_point
    }

    /// Returns the exact end point of the first source segment.
    pub const fn a_segment_end_point(&self) -> &Point2 {
        &self.a_segment_end_point
    }

    /// Returns the exact start point of the second source segment.
    pub const fn b_segment_start_point(&self) -> &Point2 {
        &self.b_segment_start_point
    }

    /// Returns the exact end point of the second source segment.
    pub const fn b_segment_end_point(&self) -> &Point2 {
        &self.b_segment_end_point
    }

    /// Returns the exact segment relation retained for this pair.
    pub const fn relation(&self) -> &SegmentIntersection {
        &self.relation
    }
}

/// Apply the chosen operand order and reversals, concatenate without a connector and
/// validate all resulting junctions.
fn linked_curve_string(
    first: &CurveString2,
    second: &CurveString2,
    kind: CurveStringLinkKind2,
) -> CurveResult<CurveString2> {
    let mut segments = require_slots(storage::workspace(first.len() + second.len()))?;
    match kind {
        CurveStringLinkKind2::FirstEndToSecondStart => {
            segments.extend(first.segments().iter().cloned());
            segments.extend(second.segments().iter().cloned());
        }
        CurveStringLinkKind2::FirstEndToSecondEnd => {
            segments.extend(first.segments().iter().cloned());
            append_reversed(&mut segments, second.segments())?;
        }
        CurveStringLinkKind2::FirstStartToSecondStart => {
            append_reversed(&mut segments, first.segments())?;
            segments.extend(second.segments().iter().cloned());
        }
        CurveStringLinkKind2::FirstStartToSecondEnd => {
            segments.extend(second.segments().iter().cloned());
            segments.extend(first.segments().iter().cloned());
        }
    }

    CurveString2::try_new(segments)
}

/// Orient both inputs, insert a line and validate the completed string.
/// Reserve all slots before copying segments. Missing endpoints and invalid
/// connector geometry retain their original errors.
fn connected_curve_string(
    first: &CurveString2,
    second: &CurveString2,
    kind: CurveStringLinkKind2,
) -> CurveResult<CurveString2> {
    let mut segments = require_slots(storage::workspace(first.len() + 1 + second.len()))?;
    let (connector_start, connector_end) = match kind {
        CurveStringLinkKind2::FirstEndToSecondStart => {
            segments.extend(first.segments().iter().cloned());
            let connector_start = first.end().ok_or(CurveError::EmptyCurveString)?.clone();
            let connector_end = second.start().ok_or(CurveError::EmptyCurveString)?.clone();
            (connector_start, connector_end)
        }
        CurveStringLinkKind2::FirstEndToSecondEnd => {
            segments.extend(first.segments().iter().cloned());
            let connector_start = first.end().ok_or(CurveError::EmptyCurveString)?.clone();
            let connector_end = second.end().ok_or(CurveError::EmptyCurveString)?.clone();
            (connector_start, connector_end)
        }
        CurveStringLinkKind2::FirstStartToSecondStart => {
            append_reversed(&mut segments, first.segments())?;
            let connector_start = first.start().ok_or(CurveError::EmptyCurveString)?.clone();
            let connector_end = second.start().ok_or(CurveError::EmptyCurveString)?.clone();
            (connector_start, connector_end)
        }
        CurveStringLinkKind2::FirstStartToSecondEnd => {
            segments.extend(second.segments().iter().cloned());
            let connector_start = second.end().ok_or(CurveError::EmptyCurveString)?.clone();
            let connector_end = first.start().ok_or(CurveError::EmptyCurveString)?.clone();
            (connector_start, connector_end)
        }
    };

    segments.push(Segment2::Line(LineSeg2::try_new(
        connector_start,
        connector_end,
    )?));
    match kind {
        CurveStringLinkKind2::FirstEndToSecondStart => {
            segments.extend(second.segments().iter().cloned());
        }
        CurveStringLinkKind2::FirstEndToSecondEnd => {
            append_reversed(&mut segments, second.segments())?;
        }
        CurveStringLinkKind2::FirstStartToSecondStart => {
            segments.extend(second.segments().iter().cloned());
        }
        CurveStringLinkKind2::FirstStartToSecondEnd => {
            segments.extend(first.segments().iter().cloned());
        }
    }

    CurveString2::try_new(segments)
}

/// Append the opposite traversal to a reserved output. Callers drop the
/// unpublished destination if any arc cannot retain its directed facts.
pub(crate) fn append_reversed(
    output: &mut Vec<Segment2>,
    segments: &[Segment2],
) -> CurveResult<()> {
    debug_assert!(output.capacity() - output.len() >= segments.len());
    for segment in segments.iter().rev() {
        output.push(segment.reversed()?);
    }
    Ok(())
}

/// Reuse per-segment bounds in the original traversal order. Scan scheduled or all
/// pairs, skip only proved misses and retain source indices, endpoints and undecided
/// relations. A short bounds table disables scheduling on both sides so
/// the unknown suffix participates. Work denial discards the partial list.
pub(crate) fn intersect_curve_strings_with_cached_aabbs(
    first: &CurveString2,
    second: &CurveString2,
    first_segment_boxes: &[Option<Aabb2>],
    second_segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> CurveResult<Vec<CurveStringIntersection>> {
    crate::policy::curve_result_with_work(|| {
        let mut intersections = Vec::new();
        let x_overlap_schedule = match (
            first_segment_boxes.get(..first.len()),
            second_segment_boxes.get(..second.len()),
        ) {
            (Some(a), Some(b)) => curve_string_x_overlap_schedule(a, b)?,
            _ => None,
        };

        for (a_segment_index, a_segment) in first.segments.iter().enumerate() {
            crate::policy::check_curve_work()?;
            let candidates = x_overlap_schedule.as_ref().map_or_else(
                || CurveStringXOverlapCandidates::All(0..second.segments.len()),
                |schedule| schedule.candidates_for(a_segment_index),
            );
            for (position, b_segment_index) in candidates.enumerate() {
                if position % 256 == 255 {
                    crate::policy::check_curve_work()?;
                }
                let b_segment = &second.segments[b_segment_index];
                if let (Some(Some(a_box)), Some(Some(b_box))) = (
                    first_segment_boxes.get(a_segment_index),
                    second_segment_boxes.get(b_segment_index),
                ) && aabbs_decided_disjoint(a_box, b_box, policy)
                {
                    continue;
                }

                let relation = a_segment.intersect_segment_with_policy(b_segment, policy)?;
                if let SegmentIntersection::LineLine(LineLineIntersection::Uncertain { reason })
                | SegmentIntersection::LineArc {
                    result: LineArcIntersection::Uncertain { reason },
                    ..
                }
                | SegmentIntersection::ArcArc(ArcArcIntersection::Uncertain { reason }) =
                    &relation
                    && reason.is_resource_failure()
                {
                    return Err(storage::proof_error(*reason));
                }
                if !relation.is_none() {
                    require_slots(storage::push(
                        &mut intersections,
                        CurveStringIntersection {
                            a_segment_index,
                            b_segment_index,
                            a_segment_kind: a_segment.kind(),
                            b_segment_kind: b_segment.kind(),
                            a_segment_start_point: a_segment.start().clone(),
                            a_segment_end_point: a_segment.end().clone(),
                            b_segment_start_point: b_segment.start().clone(),
                            b_segment_end_point: b_segment.end().clone(),
                            relation,
                        },
                    ))?;
                }
            }
        }

        Ok(intersections)
    })
}

/// Binary precision requested for certified rational enclosures when an x extremum lacks
/// a borrowed rational representation.
const CURVE_STRING_X_SWEEP_PRECISION: i32 = -32;

/// Tie order for closed x intervals. Activating both operands before removing either one
/// preserves point contacts at equal coordinates.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
enum CurveStringXEventKind {
    /// Activate a first-string segment and record the currently active second segments.
    FirstStart,
    /// Activate a second-string segment and add it to each active first row.
    SecondStart,
    /// Remove a first-string segment after all starts at this coordinate.
    FirstEnd,
    /// Remove a second-string segment after all starts at this coordinate.
    SecondEnd,
}

/// One conservative interval endpoint used to count and then enumerate possible segment
/// pairs.
#[derive(Clone, Debug)]
struct CurveStringXEvent {
    /// Rational lower or upper x bound for the source segment.
    coordinate: Rational,
    /// Operand and activation order at coincident boundaries.
    kind: CurveStringXEventKind,
    /// Segment position within the operand identified by the event kind.
    segment_index: usize,
}

/// Sparse candidate rows for one fixed pair of segment sequences. Each row may still
/// contain disjoint segments.
#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) struct CurveStringXOverlapSchedule {
    /// Sorted distinct second indices for each first segment. No y or incidence test has
    /// been applied.
    candidates: Vec<Vec<usize>>,
}

impl CurveStringXOverlapSchedule {
    /// Borrow the candidate row for a valid first segment index. An out-of-bounds index
    /// panics.
    pub(crate) fn candidates_for(&self, first_index: usize) -> CurveStringXOverlapCandidates<'_> {
        CurveStringXOverlapCandidates::Scheduled(self.candidates[first_index].iter().copied())
    }
}

/// Iterate the second indices for one first segment in original traversal order, with or
/// without a sweep schedule.
pub(crate) enum CurveStringXOverlapCandidates<'a> {
    /// Use the full second sequence when no schedule was admitted.
    All(
        /// Unvisited portion of the second segment range.
        Range<usize>,
    ),
    /// Use only pairs surviving the conservative x sweep.
    Scheduled(
        /// Remaining second indices in one borrowed candidate row.
        Copied<slice::Iter<'a, usize>>,
    ),
}

impl Iterator for CurveStringXOverlapCandidates<'_> {
    /// Zero-based segment position in the second string.
    type Item = usize;

    /// Advance the underlying range or borrowed row by one candidate.
    fn next(&mut self) -> Option<Self::Item> {
        match self {
            Self::All(indices) => indices.next(),
            Self::Scheduled(indices) => indices.next(),
        }
    }
}

/// Try a closed-interval sweep for at least 4,096 pairs. Missing bounds or enclosures,
/// sampled density, or a count above half the Cartesian product or 1,048,576 candidates
/// selects a flat scan. A refused buffer or interrupted sweep stops
/// the query before any candidate is visited.
pub(crate) fn curve_string_x_overlap_schedule(
    first_boxes: &[Option<Aabb2>],
    second_boxes: &[Option<Aabb2>],
) -> CurveResult<Option<CurveStringXOverlapSchedule>> {
    /// Avoid sorting endpoints below this many Cartesian segment pairs.
    const MINIMUM_FLAT_PAIR_COUNT: usize = 4_096;
    /// Cap the retained schedule at 1,048,576 pairs even when the input product is much
    /// larger.
    const MAXIMUM_MATERIALIZED_PAIR_COUNT: usize = 1 << 20;

    crate::policy::check_curve_work()?;
    let flat_pair_count = first_boxes.len().saturating_mul(second_boxes.len());
    if flat_pair_count < MINIMUM_FLAT_PAIR_COUNT {
        return Ok(None);
    }
    if first_boxes.iter().chain(second_boxes).any(Option::is_none)
        || sampled_exact_rational_x_overlap_is_dense(first_boxes, second_boxes)
    {
        return Ok(None);
    }
    let event_count = (first_boxes.len() + second_boxes.len()).saturating_mul(2);
    let mut events = require_slots(storage::workspace(event_count))?;
    use CurveStringXEventKind::{FirstEnd, FirstStart, SecondEnd, SecondStart};
    for (boxes, start_kind, end_kind) in [
        (first_boxes, FirstStart, FirstEnd),
        (second_boxes, SecondStart, SecondEnd),
    ] {
        for (segment_index, bbox) in boxes.iter().flatten().enumerate() {
            crate::policy::check_curve_work()?;
            let Some([minimum, maximum]) = conservative_x_interval(bbox) else {
                crate::policy::check_curve_work()?;
                return Ok(None);
            };
            events.push(CurveStringXEvent {
                coordinate: minimum,
                kind: start_kind,
                segment_index,
            });
            events.push(CurveStringXEvent {
                coordinate: maximum,
                kind: end_kind,
                segment_index,
            });
        }
    }

    // Starts precede ends at an equal coordinate so endpoint contact remains
    // a candidate. Source indices break remaining ties deterministically.
    events.sort_unstable_by(|left, right| {
        left.coordinate
            .partial_cmp(&right.coordinate)
            .expect("rational sweep endpoints are totally ordered")
            .then_with(|| left.kind.cmp(&right.kind))
            .then_with(|| left.segment_index.cmp(&right.segment_index))
    });

    let dense_pair_limit = flat_pair_count / 2;
    let mut active_first_count = 0_usize;
    let mut active_second_count = 0_usize;
    let mut candidate_pair_count = 0_usize;
    for (position, event) in events.iter().enumerate() {
        if position % 256 == 0 {
            crate::policy::check_curve_work()?;
        }
        match event.kind {
            FirstStart => {
                candidate_pair_count += active_second_count;
                active_first_count += 1;
            }
            SecondStart => {
                candidate_pair_count += active_first_count;
                active_second_count += 1;
            }
            FirstEnd => {
                active_first_count -= 1;
            }
            SecondEnd => {
                active_second_count -= 1;
            }
        }
        if candidate_pair_count > dense_pair_limit
            || candidate_pair_count > MAXIMUM_MATERIALIZED_PAIR_COUNT
        {
            return Ok(None);
        }
    }

    // Each overlap has exactly one earlier start in the total event order.
    // At that start record how many opposite intervals have already opened.
    // At its end take every opposite start since then, including ties at
    // the closing coordinate. Each history grows once per source segment.
    crate::policy::check_curve_work()?;
    let mut first_starts = require_slots(storage::workspace(first_boxes.len()))?;
    crate::policy::check_curve_work()?;
    let mut second_starts = require_slots(storage::workspace(second_boxes.len()))?;
    crate::policy::check_curve_work()?;
    let mut first_offsets = require_slots(storage::defaults::<usize>(first_boxes.len()))?;
    crate::policy::check_curve_work()?;
    let mut second_offsets = require_slots(storage::defaults::<usize>(second_boxes.len()))?;
    crate::policy::check_curve_work()?;
    let mut candidates = require_slots(storage::defaults::<Vec<usize>>(first_boxes.len()))?;
    for event in events {
        crate::policy::check_curve_work()?;
        let index = event.segment_index;
        match event.kind {
            FirstStart => {
                first_offsets[index] = second_starts.len();
                first_starts.push(index);
            }
            SecondStart => {
                second_offsets[index] = first_starts.len();
                second_starts.push(index);
            }
            FirstEnd => {
                let opened = &second_starts[first_offsets[index]..];
                let row = &mut candidates[index];
                require_slots(storage::reserve_for_append(row, opened.len()))?;
                row.extend_from_slice(opened);
            }
            SecondEnd => {
                for &first in &first_starts[second_offsets[index]..] {
                    require_slots(storage::push(&mut candidates[first], index))?;
                    crate::policy::check_curve_work()?;
                }
            }
        }
    }

    let mut materialized_candidate_pair_count = 0;
    for row in &mut candidates {
        crate::policy::check_curve_work()?;
        row.sort_unstable();
        row.dedup();
        materialized_candidate_pair_count += row.len();
    }
    debug_assert_eq!(candidate_pair_count, materialized_candidate_pair_count);
    crate::policy::check_curve_work()?;
    Ok(Some(CurveStringXOverlapSchedule { candidates }))
}

/// Use rational extrema directly when available. Otherwise enclose each extremum outward
/// and decline the sweep if either enclosure fails.
fn conservative_x_interval(bbox: &Aabb2) -> Option<[Rational; 2]> {
    Some([
        bbox.min_x().exact_rational_ref().cloned().or_else(|| {
            bbox.min_x()
                .certified_rational_interval(CURVE_STRING_X_SWEEP_PRECISION)
                .map(|interval| interval[0].clone())
        })?,
        bbox.max_x().exact_rational_ref().cloned().or_else(|| {
            bbox.max_x()
                .certified_rational_interval(CURVE_STRING_X_SWEEP_PRECISION)
                .map(|interval| interval[1].clone())
        })?,
    ])
}

/// Prefer a flat scan if more than half the sampled exact x intervals overlap across
/// operands. Missing rational sample data leaves the full sweep eligible.
fn sampled_exact_rational_x_overlap_is_dense(
    first: &[Option<Aabb2>],
    second: &[Option<Aabb2>],
) -> bool {
    /// Maximum sample positions per operand for the density estimate.
    const SAMPLE_COUNT: usize = 8;

    /// Space sample indices across the sequence, including both extremes when at least
    /// two entries exist.
    fn indices(len: usize) -> impl ExactSizeIterator<Item = usize> + Clone {
        let count = len.min(SAMPLE_COUNT);
        (0..count).map(move |index| index * (len - 1) / (count - 1).max(1))
    }

    let first_indices = indices(first.len());
    let second_indices = indices(second.len());
    let sampled_pair_count = first_indices.len() * second_indices.len();
    if sampled_pair_count == 0 {
        return false;
    }
    let mut overlap_count = 0_usize;
    for first_index in first_indices {
        let Some(first_box) = &first[first_index] else {
            return false;
        };
        let (Some(first_minimum), Some(first_maximum)) = (
            first_box.min_x().exact_rational_ref(),
            first_box.max_x().exact_rational_ref(),
        ) else {
            return false;
        };
        for second_index in second_indices.clone() {
            let Some(second_box) = &second[second_index] else {
                return false;
            };
            let (Some(second_minimum), Some(second_maximum)) = (
                second_box.min_x().exact_rational_ref(),
                second_box.max_x().exact_rational_ref(),
            ) else {
                return false;
            };
            overlap_count +=
                usize::from(first_minimum <= second_maximum && second_minimum <= first_maximum);
        }
    }
    // This sample chooses only between the sweep and the authoritative flat
    // scan. A false dense result can cost an optimization opportunity but
    // cannot reject a geometric candidate or change topology.
    overlap_count * 2 > sampled_pair_count
}

/// Verify that native line trims preserve the source support, signed offset and traversal
/// through subsequent operations.
#[cfg(test)]
mod line_trim_provenance_tests {
    use super::*;

    /// Build a directed segment between distinct exact points.
    fn line(a: Point2, b: Point2) -> Segment2 {
        Segment2::Line(LineSeg2::try_new(a, b).unwrap())
    }

    /// A 64-gon chord followed by a short horizontal tangent still
    /// turns left. In either direction the unsigned determinant is
    /// step × (1 − cos(π/32)), strictly positive below 512-bit resolution.
    #[test]
    fn short_tangent_preserves_the_turn() {
        use crate::{PredicatePolicy, evaluate_under};
        let angle = crate::test_support::ratio(1, 32);
        let step = Real::from(10).powi_i64(-170).unwrap();
        let a = Point2::new(angle.clone().sin_pi(), angle.cos_pi());
        let b = Point2::from_values(0, 1);
        let c = Point2::new(-step, Real::one());
        for (a, c) in [(a.clone(), c.clone()), (c, a)] {
            let path = CurveString2::try_new(vec![line(a, b.clone()), line(b.clone(), c)]).unwrap();
            for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
                let result = evaluate_under(policy, || path.merge_adjacent_collinear_lines());
                assert!(result.is_certified());
                assert_eq!(result.certified().unwrap().unwrap(), path);
            }
        }
    }

    /// Neither support can prove collinearity for this symbolic zero.
    /// A provisional request still cannot erase the middle vertex.
    #[test]
    fn unresolved_line_merge_keeps_its_blocker() {
        use crate::{PredicatePolicy, evaluate_under};
        let a = crate::test_support::point(0, 0);
        let b = crate::test_support::point(1, 0);
        let c = Point2::new(
            Real::from(2),
            crate::test_support::terminally_unresolved_zero(),
        );
        let path = CurveString2::try_new(vec![line(a, b.clone()), line(b, c)]).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = evaluate_under(policy, || path.merge_adjacent_collinear_lines());
            assert!(
                matches!(result.certified(), Some(Err(crate::ExactCurveError::Blocked(b))) if b.reason() == UncertaintyReason::Predicate)
            );
            assert_eq!(path.len(), 2);
        }
    }

    /// The same two edges fuse in an open run and across a contour
    /// seam. Check both collinearity decisions, the four turns and
    /// the cancellation of a separate return under each policy.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn line_run_dispatch() {
        use crate::test_support::point as p;
        use crate::{Contour2, FillRule, PredicatePolicy, evaluate_under};
        use hyperreal::dispatch_trace;

        let first = line(p(0, 0), p(1, 0));
        let second = line(p(1, 0), p(2, 0));
        let open = CurveString2::try_new(vec![first.clone(), second.clone()]).unwrap();
        let ring = Contour2::new_unchecked(
            CurveString2::try_new(vec![
                second.clone(),
                line(p(2, 0), p(2, 1)),
                line(p(2, 1), p(0, 1)),
                line(p(0, 1), p(0, 0)),
                first.clone(),
            ])
            .unwrap(),
            FillRule::EvenOdd,
        );
        let back =
            CurveString2::try_new(vec![first.clone(), second, line(p(2, 0), p(1, 0))]).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            dispatch_trace::reset();
            let (straight, closed) = dispatch_trace::with_recording(|| {
                evaluate_under(policy, || {
                    (
                        open.merge_adjacent_collinear_lines().unwrap(),
                        ring.merge_adjacent_collinear_lines().unwrap(),
                    )
                })
                .certified()
                .unwrap()
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
                2
            );
            assert_eq!(
                trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                4
            );
            assert_eq!(straight.segments(), &[line(p(0, 0), p(2, 0))]);
            assert_eq!(closed.len(), 4);
            assert_eq!(closed.segments()[0], straight.segments()[0]);

            dispatch_trace::reset();
            let retained = dispatch_trace::with_recording(|| {
                evaluate_under(policy, || {
                    back.remove_adjacent_reversed_duplicates().unwrap()
                })
                .certified()
                .unwrap()
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("rational", "product_sum", "dyadic-word-accumulator"),
                1
            );
            assert_eq!(
                retained,
                Classification::Decided(CurveString2::try_new(vec![first.clone()]).unwrap())
            );
        }
    }

    /// A collinear return interrupts a merge. Only an exact adjacent
    /// reverse cancels a segment. Both operations must propagate a
    /// refused output table and retain the original operands for retry.
    #[test]
    fn string_merge_storage_retry() {
        use crate::test_support::point as p;
        let edge = |a, b| line(p(a, 0), p(b, 0));
        let input = CurveString2::try_new(vec![edge(0, 1), edge(1, 2), edge(2, 0)]).unwrap();
        let run = || input.merge_adjacent_collinear_lines();
        assert!(matches!(
            crate::storage::with_refused_workspace(3, 0, run),
            Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == crate::CurveOperation2::Construction
        ));
        let merged = run().unwrap();
        assert_eq!(merged.segments(), &[edge(0, 2), edge(2, 0)]);
        let cancel = || merged.remove_adjacent_reversed_duplicates().unwrap();
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, cancel),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            cancel(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
        assert_eq!(
            input.remove_adjacent_reversed_duplicates().unwrap(),
            Classification::Decided(input)
        );
    }

    /// Retain the complete unit circle between two partial lines. The
    /// negative x axis must still meet the circle after either trim.
    #[test]
    fn open_string_trim_keeps_interior_full_turn() {
        use crate::test_support::point as p;
        let cutter = |a, b| CurveString2::try_new(vec![line(a, b)]).unwrap();
        for clockwise in [false, true] {
            let arc = Segment2::Arc(
                CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), clockwise).unwrap(),
            );
            let source = CurveString2::try_new(vec![
                line(p(3, 0), p(1, 0)),
                arc.clone(),
                line(p(1, 0), p(1, 4)),
            ])
            .unwrap();
            let expected = [(0, p(2, 0), p(1, 0)), (2, p(1, 0), p(1, 2))];
            let from_points = source.trim_between_points(&p(2, 0), &p(1, 2)).unwrap();
            let from_cutters = source
                .trim_between_curve_intersections(
                    &cutter(p(2, -1), p(2, 1)),
                    &cutter(p(0, 2), p(2, 2)),
                )
                .unwrap();
            assert_eq!([from_points.len(), from_cutters.len()], [3, 3]);
            for trimmed in [from_points, from_cutters] {
                assert_eq!(trimmed.segments()[1], arc);
                for (index, start, end) in &expected {
                    let (Segment2::Line(original), Segment2::Line(piece)) =
                        (&source.segments()[*index], &trimmed.segments()[*index])
                    else {
                        panic!("the adjoining pieces must remain lines");
                    };
                    assert_eq!((piece.start(), piece.end()), (start, end));
                    assert!(piece.has_retained_support() && piece.shares_support_line(original));
                }
                let events = trimmed
                    .intersect_curve_string(&cutter(p(-2, 0), p(0, 0)))
                    .unwrap();
                assert_eq!(events.len(), 1);
                assert_eq!(events[0].a_segment_index(), 1);
                let SegmentIntersection::LineArc {
                    order: crate::LineArcOrder::ArcThenLine,
                    result: LineArcIntersection::Point(hit),
                } = events[0].relation()
                else {
                    panic!("the negative x radius must intersect only the retained arc");
                };
                assert_eq!(hit.point, p(-1, 0));
                for value in [&hit.line_param, &hit.arc_param] {
                    assert_eq!(
                        compare_reals(value, &r!(1 / 2), &CurveContext::STRICT),
                        Some(Ordering::Equal)
                    );
                }
            }
        }
    }

    /// A recorded denial must block even a disjoint scan, an unchanged
    /// full trim or a single-string join. Verify exact recovery on retry.
    #[test]
    fn open_string_edits_after_denial() {
        use crate::test_support::point as p;
        use CurveStringEndpoint2::{End, Start};
        let path = |x, y| CurveString2::try_new(vec![line(p(x, 0), p(y, 0))]).unwrap();
        let first = path(0, 2);
        let next = path(2, 4);
        let far = path(4, 6);
        let trim = || {
            first.trim_between_parameters(
                CurveStringTrimPoint2::new(0, Real::zero()),
                CurveStringTrimPoint2::new(0, Real::one()),
            )
        };
        let extend = || first.extend_endpoint_to_point(End, p(4, 0));
        let first_box = crate::test_support::decided(segment_query_bounds(first.segments()));
        let far_box = crate::test_support::decided(segment_query_bounds(far.segments()));
        assert!(first_box[0].is_some() && far_box[0].is_some());
        let cached = || {
            intersect_curve_strings_with_cached_aabbs(
                &first,
                &far,
                &first_box,
                &far_box,
                &CurveContext::STRICT,
            )
        };
        crate::test_support::after_denial(|| {
            let blocked = |error: Option<crate::ExactCurveError>| {
                matches!(error, Some(crate::ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted)
            };
            assert_eq!(
                [
                    blocked(first.intersect_curve_string(&far).err()),
                    matches!(
                        cached(),
                        Err(CurveError::Blocked {
                            reason: UncertaintyReason::BudgetExhausted
                        })
                    ),
                    blocked(first.endpoint_connection(&next, End, Start).err()),
                    blocked(first.link_connected_endpoints(&next).err()),
                    blocked(CurveString2::link_ordered_connected_endpoints([first.clone()]).err()),
                    blocked(first.connect_end_to_start_with_line(&far).err()),
                    blocked(first.connect_nearest_endpoints_with_line(&far).err()),
                    blocked(first.merge_adjacent_collinear_lines().err()),
                    blocked(trim().err()),
                    blocked(first.trim_between_points(&p(0, 0), &p(1, 0)).err()),
                    blocked(extend().err()),
                    matches!(
                        first.remove_adjacent_reversed_duplicates(),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ),
                ],
                [true; 12]
            );
        });
        assert!(first.intersect_curve_string(&far).unwrap().is_empty());
        assert!(cached().unwrap().is_empty());
        assert!(first.endpoint_connection(&next, End, Start).unwrap());
        assert_eq!(trim().unwrap(), first);
        assert_eq!(extend().unwrap(), path(0, 4));
        let joined = first.link_connected_endpoints(&next).unwrap().unwrap();
        assert_eq!(joined.merge_adjacent_collinear_lines().unwrap(), path(0, 4));
    }

    /// Check support, offset and traversal after line restrictions by parameters and
    /// points, including reversal and repeated offset.
    #[test]
    fn native_line_trims_keep_support_offset_and_traversal() {
        let policy = CurveContext::STRICT;
        let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
        let source = LineSeg2::try_new(
            center.clone(),
            center.translated(Real::from(5), Real::from(-3)),
        )
        .unwrap();
        let half = r!(1 / 2);
        let step = r!(1 / 8);
        let offset = source.offset_left(half.clone()).unwrap();
        let other = source.offset_left(-half.clone()).unwrap();
        let range = ParamRange::new(
            (Real::one() / Real::from(3).sqrt().unwrap()).unwrap(),
            r!(3 / 4),
        );
        for reversed in [false, true] {
            let line = if reversed {
                offset.reversed()
            } else {
                offset.clone()
            };
            let segment = Segment2::Line(line.clone());
            let start = line.point_at(range.start().clone()).unwrap();
            let end = line.point_at(range.end().clone()).unwrap();
            let results = [
                trim_segment_by_range(&segment, &range, &policy).unwrap(),
                trim_segment_by_point_range(&segment, &range, &start, &end, &policy).unwrap(),
            ];
            for result in results {
                let SegmentTrimMaterialization::Materialized(Segment2::Line(image)) = result else {
                    panic!("a native line trim");
                };
                assert_eq!(image.start(), &start);
                assert_eq!(image.end(), &end);
                assert!(image.shares_support_line(&offset));
                assert_eq!(
                    image.retained_offset_relation(&other, &policy),
                    Some(crate::segment::RetainedLineRelation2::ParallelDistinct)
                );
                let repeated = image.offset_left(step.clone()).unwrap();
                let expected = source
                    .offset_left(if reversed {
                        &half - &step
                    } else {
                        &half + &step
                    })
                    .unwrap();
                assert_eq!(
                    repeated.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
            }
        }
    }
}

#[cfg(test)]
mod storage_tests {
    //! Check ordered candidate selection, interrupted edits and retries.
    use super::*;
    use crate::storage::{interrupt_growth, interrupt_workspace_for, refuse_workspace_for};
    use crate::test_support::point as p;
    use crate::{CurveOperation2, ExactCurveError};

    /// Compare every scheduled pair with independent inclusive integer
    /// inequalities. Include opposite traversal, zero-width boxes, ties
    /// at both ends, and segments that open inside a longer interval.
    #[test]
    fn sparse_closed_sweep() {
        let boxes = |intervals: &[(i32, i32)]| {
            intervals
                .iter()
                .map(|&(lo, hi)| Some(Aabb2::new_unchecked(p(lo, 0), p(hi, 1))))
                .collect::<Vec<_>>()
        };
        for width in [0, 1, 7, 19] {
            let first = (0..64).map(|i| (i, i + width)).collect::<Vec<_>>();
            let second = (0..65).rev().map(|i| (i, i + i % 5)).collect::<Vec<_>>();
            let a = boxes(&first);
            let b = boxes(&second);
            let schedule = curve_string_x_overlap_schedule(&a, &b).unwrap().unwrap();
            for (i, &(lo, hi)) in first.iter().enumerate() {
                let expected = second
                    .iter()
                    .enumerate()
                    .filter_map(|(j, &(l, r))| (lo <= r && l <= hi).then_some(j));
                assert!(schedule.candidates_for(i).eq(expected));
            }
        }
        let mut a = boxes(&[(1, 2); 64]);
        let b = boxes(&[(2, 3); 64]);
        assert_eq!(curve_string_x_overlap_schedule(&a, &b), Ok(None));
        a[23] = None;
        assert_eq!(
            curve_string_x_overlap_schedule(&a, &boxes(&[(5, 6); 64])),
            Ok(None)
        );
    }

    /// Only the last edges cross, at (129/2, 0). A 64-entry prefix of
    /// either table still reaches the sparse sweep threshold on its own.
    #[test]
    fn partial_sweep_keeps_last_crossing() {
        let path = |y| {
            CurveString2::try_new(
                (0..65)
                    .map(|x| {
                        Segment2::Line(
                            LineSeg2::try_new(p(x, y), p(x + 1, if x == 64 { -y } else { y }))
                                .unwrap(),
                        )
                    })
                    .collect(),
            )
            .unwrap()
        };
        let a = path(0);
        let b = path(1);
        let first = crate::test_support::decided(segment_query_bounds(a.segments()));
        let second = crate::test_support::decided(segment_query_bounds(b.segments()));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (n, m) in [(65, 64), (64, 65), (64, 64), (65, 65)] {
                let hits = intersect_curve_strings_with_cached_aabbs(
                    &a,
                    &b,
                    &first[..n],
                    &second[..m],
                    &policy,
                )
                .unwrap();
                assert_eq!(hits.len(), 1, "bounds {n} by {m}");
                assert_eq!(
                    (hits[0].a_segment_index(), hits[0].b_segment_index()),
                    (64, 64)
                );
                assert!(
                    matches!(hits[0].relation(),SegmentIntersection::LineLine(LineLineIntersection::Point{point,..}) if point==&Point2::new(r!(129 / 2),Real::zero()))
                );
            }
        }
    }

    /// Cancellation in the first history must precede allocation of
    /// the second history and both offset rows. Retry includes all ties.
    #[test]
    fn sparse_sweep_stops_at_cancelled_history() {
        use crate::{CancellationToken, WorkBudget, WorkKind};
        let bounds = (0..64)
            .map(|i| Some(Aabb2::new_unchecked(p(i, 0), p(i + 1, 0))))
            .collect::<Vec<_>>();
        let run = || curve_string_x_overlap_schedule(&bounds, &bounds);
        let token = CancellationToken::new();
        let report = crate::evaluate_with_cancellable_budget(
            crate::PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            &token,
            || {
                let allocated = crate::bezier_offset::matching_rows::<usize>(64, || {
                    let failed =
                        interrupt_workspace_for::<usize, _>(64, 0, Some(token.clone()), run);
                    assert_eq!(
                        failed,
                        Err(CurveError::Blocked {
                            reason: UncertaintyReason::BudgetExhausted
                        })
                    );
                });
                assert_eq!(allocated, 1);
            },
        );
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
        let schedule = run().unwrap().unwrap();
        for i in 0..64usize {
            assert!(
                schedule
                    .candidates_for(i)
                    .eq(i.saturating_sub(1)..=(i + 1).min(63))
            );
        }
    }

    /// Every refusal in the sparse schedule is terminal. A cancelled event
    /// reservation cannot publish an empty result or suppress a later retry.
    #[test]
    fn sweep_storage_and_cancellation() {
        use crate::{CancellationToken, WorkBudget, WorkKind};
        let source = CurveString2::try_new(
            (0..64)
                .map(|x| Segment2::Line(LineSeg2::try_new(p(x, 0), p(x + 1, 0)).unwrap()))
                .collect(),
        )
        .unwrap();
        let run = || source.intersect_curve_string(&source);
        let refusal = ExactCurveError::blocked_unattributed(
            CurveOperation2::Intersection,
            UncertaintyReason::StorageUnavailable,
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            crate::evaluate_under(policy.predicate_policy(), || {
                assert_eq!(
                    refuse_workspace_for::<CurveStringXEvent, _>(256, run).unwrap_err(),
                    refusal
                );
                for skip in 0..4 {
                    assert_eq!(
                        interrupt_workspace_for::<usize, _>(64, skip, None, run).unwrap_err(),
                        refusal
                    );
                }
                assert_eq!(
                    refuse_workspace_for::<Vec<usize>, _>(64, run).unwrap_err(),
                    refusal
                );
                for skip in [0, 1, 63] {
                    assert_eq!(
                        interrupt_growth::<usize, _>(skip, None, run).unwrap_err(),
                        refusal
                    );
                }
                assert_eq!(
                    interrupt_growth::<CurveStringIntersection, _>(1, None, run).unwrap_err(),
                    refusal
                );
            })
            .certified()
            .unwrap();
            let token = CancellationToken::new();
            let cancelled = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert!(
                        matches!(interrupt_workspace_for::<CurveStringXEvent,_>(256,0,Some(token.clone()),run),
                    Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            let events = crate::evaluate_under(policy.predicate_policy(), run)
                .certified()
                .unwrap()
                .unwrap();
            assert_eq!(events.len(), 64 + 2 * 63);
            let mut pairs = events.iter();
            for i in 0..64usize {
                for j in i.saturating_sub(1)..=(i + 1).min(63) {
                    let event = pairs.next().unwrap();
                    assert_eq!((event.a_segment_index, event.b_segment_index), (i, j));
                    if i == j {
                        assert!(matches!(
                            event.relation,
                            SegmentIntersection::LineLine(LineLineIntersection::Overlap { .. })
                        ));
                    } else {
                        assert!(
                            matches!(&event.relation, SegmentIntersection::LineLine(LineLineIntersection::Point{point,..}) if *point==p(i.max(j) as i32,0))
                        );
                    }
                }
            }
        }
    }

    /// Deny the two location queries and the final output row separately.
    /// The cut at the shared vertex must retain the original outgoing line.
    #[test]
    fn located_trim_storage() {
        let source = CurveString2::try_new(
            (0..4)
                .map(|i| Segment2::Line(LineSeg2::try_new(p(i, 0), p(i + 1, 0)).unwrap()))
                .collect(),
        )
        .unwrap();
        let run = || source.trim_between_points(&p(1, 0), &p(4, 0));
        let refusal = ExactCurveError::blocked_unattributed(
            CurveOperation2::Subdivision,
            UncertaintyReason::StorageUnavailable,
        );
        for skip in 0..2 {
            assert_eq!(
                interrupt_growth::<LocatedTrimPoint2, _>(skip, None, run).unwrap_err(),
                refusal
            );
        }
        assert_eq!(
            refuse_workspace_for::<Segment2, _>(3, run).unwrap_err(),
            refusal
        );
        assert_eq!(run().unwrap().segments(), &source.segments()[1..]);
    }
}
