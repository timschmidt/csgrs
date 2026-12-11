//! Split markers extracted from normalized contour events.
//!
//! This is the intersection-insertion stage used by later boolean selection:
//! every event becomes an ordered marker on each affected source segment before
//! fragments are rebuilt. Polygon clipping uses the same "insert intersections,
//! then traverse classified pieces" shape. Finite display output can disturb
//! marker order, so the preview-only comparator is intentionally isolated here.

use std::cmp::Ordering;

use hyperreal::Real;

use crate::classify::{
    compare_reals, compare_reals_for_split_ordering, in_closed_unit_interval, is_zero,
};
use crate::contour::ContourSource;
use crate::events::ContourEventPolicy;
use crate::{
    Classification, Contour2, ContourIntersection, ContourIntersectionSet, ContourOperand,
    CurveContext, CurveError, CurveResult, Point2, UncertaintyReason,
};

/// A local split parameter on one contour segment.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentSplitPoint {
    /// Segment index in the source contour.
    pub segment_index: usize,
    /// Local segment parameter.
    pub param: Real,
}

/// A local split marker with both ordering parameter and geometric point.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentSplitMarker {
    /// Segment index in the source contour.
    pub segment_index: usize,
    /// Local segment ordering parameter.
    pub param: Real,
    /// Exact split point on the source segment.
    pub point: Point2,
}

/// Point-bearing split markers grouped by source contour segment.
#[derive(Clone, Debug)]
pub struct ContourSplitMarkers {
    /// Ordered marker sequences indexed by directed source segment.
    segment_markers: Vec<Vec<SegmentSplitMarker>>,
    /// Original source for the endpoints and every native insertion certified on the same chart.
    source: Option<ContourSource>,
    /// Inserted points still needing replay on that source. Raw bins without a
    /// source are checked in full and do not need a second copy of any marker.
    pending: Vec<SegmentSplitMarker>,
    /// Qualification of the collected events and marker ordering.
    policy: ContourEventPolicy,
}

impl PartialEq for ContourSplitMarkers {
    /// Compare marker bins and availability of incidence evidence, independently of allocation identity.
    fn eq(&self, other: &Self) -> bool {
        self.segment_markers == other.segment_markers
            && self.source.is_some() == other.source.is_some()
            && self.pending == other.pending
            && self.policy == other.policy
    }
}

impl ContourSplitMarkers {
    /// Check segment indices and strictly ordered unit parameters including both
    /// endpoints. Fragment construction checks point incidence on its supplied contour.
    pub fn new(segment_markers: Vec<Vec<SegmentSplitMarker>>) -> CurveResult<Self> {
        validate_split_markers(&segment_markers)?;
        Ok(Self {
            segment_markers,
            source: None,
            pending: Vec::new(),
            policy: ContourEventPolicy::default(),
        })
    }

    /// Constructs a marker set containing only each segment's endpoints.
    pub fn with_contour_endpoints(contour: &Contour2) -> Self {
        let mut segment_markers = Vec::with_capacity(contour.len());
        for (segment_index, segment) in contour.segments().iter().enumerate() {
            segment_markers.push(vec![
                SegmentSplitMarker {
                    segment_index,
                    param: Real::zero(),
                    point: segment.start().clone(),
                },
                SegmentSplitMarker {
                    segment_index,
                    param: Real::one(),
                    point: segment.end().clone(),
                },
            ]);
        }

        Self {
            segment_markers,
            source: Some(contour.source_identity()),
            pending: Vec::new(),
            policy: ContourEventPolicy::default(),
        }
    }

    /// Bind the selected operand to this contour. Native events can reuse their
    /// source proof. Other events must agree with the indexed primitive and its
    /// local chart before the resulting markers can certify a split.
    pub fn from_intersections(
        contour: &Contour2,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
    ) -> crate::ExactCurveResult<Self> {
        Self::from_event_operands(
            contour,
            intersections,
            &[operand],
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Arrangement, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Arrangement, value)
        })
    }

    /// Builds split markers from self-intersection events on one contour.
    ///
    /// Each retained event contributes markers for both participating source
    /// segments. Ordinary adjacent connectivity points should already have
    /// been filtered by the self-intersection collector.
    pub fn from_self_intersections(
        contour: &Contour2,
        intersections: &ContourIntersectionSet,
    ) -> crate::ExactCurveResult<Self> {
        Self::from_event_operands(
            contour,
            intersections,
            &[ContourOperand::First, ContourOperand::Second],
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Arrangement, cause)
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Arrangement, value)
        })
    }

    /// Bind each supplied event operand to the indexed primitive and validate
    /// new points before returning a reusable source proof. Native events from
    /// the same contour already carry that incidence.
    pub(crate) fn from_event_operands(
        contour: &Contour2,
        events: &ContourIntersectionSet,
        operands: &[ContourOperand],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let mut markers = Self::with_contour_endpoints(contour);
        if !markers.shares_event_source(events, operands) {
            for event in events.events() {
                for &operand in operands {
                    let segment = event
                        .segment_index(operand)
                        .and_then(|index| contour.segments().get(index))
                        .ok_or_else(|| {
                            CurveError::Topology(
                                "contour intersection references a segment outside the contour"
                                    .into(),
                            )
                        })?;
                    if event.segment_kind(operand) != segment.kind() {
                        return Err(CurveError::Topology(
                            "contour intersection event references a different segment kind".into(),
                        ));
                    }
                }
            }
        }
        decided!(markers.merge_operands(events, operands, policy), Ok);
        decided!(markers.validate_on(contour, policy)?, Ok);
        markers.pending = Vec::new();
        markers.policy = ContourEventPolicy::retained(policy);
        Ok(crate::policy::classification_after_work(
            Classification::Decided(markers),
        ))
    }

    /// Returns all segment marker bins.
    pub fn segments(&self) -> &[Vec<SegmentSplitMarker>] {
        &self.segment_markers
    }

    /// Returns markers for one segment.
    pub fn markers_for_segment(&self, segment_index: usize) -> Option<&[SegmentSplitMarker]> {
        self.segment_markers
            .get(segment_index)
            .map(std::vec::Vec::as_slice)
    }

    /// Returns the segment count represented by this marker set.
    pub fn segment_count(&self) -> usize {
        self.segment_markers.len()
    }

    /// Returns true when the marker set contains no segments.
    pub fn is_empty(&self) -> bool {
        self.segment_markers.is_empty()
    }

    /// Require every selected operand's chart to belong to this marker source.
    fn shares_event_source(
        &self,
        events: &ContourIntersectionSet,
        operands: &[ContourOperand],
    ) -> bool {
        let (Some(source), Some(sources)) = (&self.source, &events.sources) else {
            return false;
        };
        operands.iter().all(|operand| {
            source.same_source(
                &sources[match operand {
                    ContourOperand::First => 0,
                    ContourOperand::Second => 1,
                }],
            )
        })
    }

    /// Replay the inherited policy and check incidence on the supplied charts.
    /// Only pending points need replay on the original source. Foreign contours
    /// and raw bins require every point and local parameter to match.
    pub(crate) fn validate_on(
        &self,
        contour: &Contour2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        if let Err(reason) = self.policy.replay(policy) {
            return Ok(Classification::Uncertain(reason));
        }
        if contour.len() != self.segment_count() {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        if self
            .source
            .as_ref()
            .is_some_and(|s| s.same_source(&contour.source_identity()))
        {
            crate::fragment::validate_marker_incidence(contour, &self.pending, policy)
        } else {
            crate::fragment::validate_marker_incidence(
                contour,
                self.segment_markers.iter().flatten(),
                policy,
            )
        }
    }

    /// Merge one operand in event order. A failure leaves the prior bins intact.
    /// Points added without a matching native source proof are checked when
    /// fragments are constructed on a supplied contour.
    pub fn merge_intersections(
        &mut self,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
    ) -> crate::ExactCurveResult<()> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Arrangement,
            self.merge_intersections_with_policy(
                intersections,
                operand,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::merge_intersections`] under an explicit predicate policy.
    pub(crate) fn merge_intersections_with_policy(
        &mut self,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
        policy: &CurveContext,
    ) -> Classification<()> {
        self.merge_operands(intersections, &[operand], policy)
    }

    /// Merge both visits of each self-intersection. A failure on either visit
    /// rolls back all additions from this call.
    pub fn merge_self_intersections(
        &mut self,
        intersections: &ContourIntersectionSet,
    ) -> crate::ExactCurveResult<()> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Arrangement,
            self.merge_self_intersections_with_policy(
                intersections,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::merge_self_intersections`] under an explicit predicate policy.
    pub(crate) fn merge_self_intersections_with_policy(
        &mut self,
        intersections: &ContourIntersectionSet,
        policy: &CurveContext,
    ) -> Classification<()> {
        self.merge_operands(
            intersections,
            &[ContourOperand::First, ContourOperand::Second],
            policy,
        )
    }

    /// Insert in event and operand order. A failed comparison, unresolved
    /// event or work refusal rolls back all insertions from this request.
    fn merge_operands(
        &mut self,
        events: &ContourIntersectionSet,
        operands: &[ContourOperand],
        policy: &CurveContext,
    ) -> Classification<()> {
        if let Err(reason) = self.policy.replay(policy) {
            return Classification::Uncertain(reason);
        }
        let needs_replay = self.source.is_some() && !self.shares_event_source(events, operands);
        let mut pending = Vec::new();
        let mut edits = SplitEdits::new(&mut self.segment_markers);
        let result = visit_splits(
            events,
            operands,
            policy,
            |segment_index, param, point, interior| {
                let marker = SegmentSplitMarker {
                    segment_index,
                    param: param.clone(),
                    point: point.clone(),
                };
                edits
                    .insert(segment_index, marker, |markers, marker| {
                        let range = if interior {
                            1..markers.len() - 1
                        } else {
                            0..markers.len()
                        };
                        marker_insertion_index(markers, marker, policy, range)
                    })
                    .map(|inserted| {
                        if needs_replay && let Some(marker) = inserted {
                            pending.push(marker.clone());
                        }
                    })
            },
        );
        if let Err(reason) = edits.finish(result) {
            return Classification::Uncertain(reason);
        }
        self.pending.extend(pending);
        self.policy = ContourEventPolicy::retained(policy);
        Classification::Decided(())
    }

    /// Returns all markers flattened in segment order.
    pub fn split_markers(&self) -> Vec<SegmentSplitMarker> {
        let mut split_markers = Vec::new();
        for markers in &self.segment_markers {
            for marker in markers {
                split_markers.push(marker.clone());
            }
        }
        split_markers
    }
}

/// Per-segment split parameters for a contour.
///
/// Every segment starts with `0` and `1` so downstream fragment assembly can
/// build intervals directly after event parameters are merged in.
#[derive(Clone, Debug, PartialEq)]
pub struct ContourSplitMap {
    /// Ascending local parameters in each segment's chart.
    segment_splits: Vec<Vec<Real>>,
    /// Required policy for subsequent event merges.
    policy: ContourEventPolicy,
}

impl ContourSplitMap {
    /// Constructs a split map from already-normalized per-segment parameters.
    pub fn new(segment_splits: Vec<Vec<Real>>) -> CurveResult<Self> {
        validate_split_params(&segment_splits)?;
        Ok(Self {
            segment_splits,
            policy: ContourEventPolicy::default(),
        })
    }

    /// Constructs a split map containing only segment endpoints.
    pub fn with_segment_count(segment_count: usize) -> Self {
        let mut segment_splits = Vec::with_capacity(segment_count);
        for _ in 0..segment_count {
            segment_splits.push(vec![Real::zero(), Real::one()]);
        }
        Self {
            segment_splits,
            policy: ContourEventPolicy::default(),
        }
    }

    /// Builds a split map from one contour-pair event set.
    pub fn from_intersections(
        segment_count: usize,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
    ) -> crate::ExactCurveResult<Self> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Arrangement,
            Self::from_intersections_with_policy(
                segment_count,
                intersections,
                operand,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::from_intersections`] under an explicit predicate policy.
    pub(crate) fn from_intersections_with_policy(
        segment_count: usize,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
        policy: &CurveContext,
    ) -> Classification<Self> {
        let mut map = Self::with_segment_count(segment_count);
        match map.merge_intersections_with_policy(intersections, operand, policy) {
            Classification::Decided(()) => Classification::Decided(map),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }

    /// Returns the split parameters for all segments.
    pub fn segments(&self) -> &[Vec<Real>] {
        &self.segment_splits
    }

    /// Returns the split parameters for one segment.
    pub fn params_for_segment(&self, segment_index: usize) -> Option<&[Real]> {
        self.segment_splits
            .get(segment_index)
            .map(std::vec::Vec::as_slice)
    }

    /// Returns the segment count represented by this map.
    pub fn segment_count(&self) -> usize {
        self.segment_splits.len()
    }

    /// Returns true when the map contains no segments.
    pub fn is_empty(&self) -> bool {
        self.segment_splits.is_empty()
    }

    /// Insert one operand's parameters in sorted order. A blocked comparison,
    /// unknown event, invalid index or work refusal rolls back the whole merge.
    pub fn merge_intersections(
        &mut self,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
    ) -> crate::ExactCurveResult<()> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Arrangement,
            self.merge_intersections_with_policy(
                intersections,
                operand,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::merge_intersections`] under an explicit predicate policy.
    pub(crate) fn merge_intersections_with_policy(
        &mut self,
        intersections: &ContourIntersectionSet,
        operand: ContourOperand,
        policy: &CurveContext,
    ) -> Classification<()> {
        if let Err(reason) = self.policy.replay(policy) {
            return Classification::Uncertain(reason);
        }
        let mut edits = SplitEdits::new(&mut self.segment_splits);
        let result = visit_splits(intersections, &[operand], policy, |index, param, _, _| {
            edits
                .insert(index, param.clone(), |params, param| {
                    param_insertion_index(params, param, policy)
                })
                .map(|_| ())
        });
        match edits.finish(result) {
            Ok(_) => {
                self.policy = ContourEventPolicy::retained(policy);
                Classification::Decided(())
            }
            Err(reason) => Classification::Uncertain(reason),
        }
    }

    /// Returns all split points flattened in segment order.
    pub fn split_points(&self) -> Vec<SegmentSplitPoint> {
        let mut split_points = Vec::new();
        for (segment_index, params) in self.segment_splits.iter().enumerate() {
            for param in params {
                split_points.push(SegmentSplitPoint {
                    segment_index,
                    param: param.clone(),
                });
            }
        }
        split_points
    }
}

/// Visit each point or both directed overlap endpoints on the requested operands.
/// Only point events classified as interior can skip the first and last marker.
fn visit_splits(
    events: &ContourIntersectionSet,
    operands: &[ContourOperand],
    policy: &CurveContext,
    mut visit: impl FnMut(usize, &Real, &Point2, bool) -> Result<(), UncertaintyReason>,
) -> Result<(), UncertaintyReason> {
    events.policy.replay(policy)?;
    for event in events.events() {
        for operand in operands {
            match event {
                ContourIntersection::Point(point) => {
                    let (index, param) = match operand {
                        ContourOperand::First => (point.a_segment_index, &point.a_param),
                        ContourOperand::Second => (point.b_segment_index, &point.b_param),
                    };
                    visit(
                        index,
                        param,
                        &point.point,
                        point.kind != crate::IntersectionKind::Endpoint,
                    )?;
                }
                ContourIntersection::Overlap(overlap) => {
                    let (index, range) = match operand {
                        ContourOperand::First => (overlap.a_segment_index, &overlap.a_range),
                        ContourOperand::Second => (overlap.b_segment_index, &overlap.b_range),
                    };
                    visit(index, range.start(), overlap.segment.start(), false)?;
                    visit(index, range.end(), overlap.segment.end(), false)?;
                }
                ContourIntersection::Uncertain(event) => return Err(event.reason),
            }
        }
    }
    Ok(())
}

/// Records only new bin entries. Reverse removal restores earlier insertion
/// indices even when a later entry sorted ahead of them in the same bin.
struct SplitEdits<'a, T> {
    /// Exclusive access prevents readers observing a partially merged batch.
    bins: &'a mut [Vec<T>],
    /// Segment and insertion index of each new entry, in execution order.
    inserted: Vec<(usize, usize)>,
}

impl<'a, T> SplitEdits<'a, T> {
    /// Begin a merge without copying existing bins.
    fn new(bins: &'a mut [Vec<T>]) -> Self {
        Self {
            bins,
            inserted: Vec::new(),
        }
    }

    /// Use the caller's ordering and duplicate rules, recording an index only
    /// when a new entry is inserted. An unknown segment declines the merge.
    fn insert(
        &mut self,
        segment: usize,
        value: T,
        locate: impl FnOnce(&[T], &T) -> Result<Option<usize>, UncertaintyReason>,
    ) -> Result<Option<&T>, UncertaintyReason> {
        let bin = self
            .bins
            .get_mut(segment)
            .ok_or(UncertaintyReason::Unsupported)?;
        if let Some(index) = locate(bin, &value)? {
            bin.insert(index, value);
            self.inserted.push((segment, index));
            return Ok(Some(&bin[index]));
        }
        Ok(None)
    }

    /// Publish a completed merge after observing the current work scope.
    fn finish(mut self, result: Result<(), UncertaintyReason>) -> Result<(), UncertaintyReason> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        result?;
        self.inserted.clear();
        Ok(())
    }
}

impl<T> Drop for SplitEdits<'_, T> {
    /// Undo the uncommitted suffix on ordinary failure or unwinding.
    fn drop(&mut self) {
        for (segment, index) in self.inserted.drain(..).rev() {
            self.bins[segment].remove(index);
        }
    }
}

/// Find a sorted insertion position or recognize an existing parameter.
fn param_insertion_index(
    params: &[Real],
    param: &Real,
    policy: &CurveContext,
) -> Result<Option<usize>, UncertaintyReason> {
    for (index, existing) in params.iter().enumerate() {
        match compare_reals_for_split_ordering(param, existing, policy) {
            Some(Ordering::Equal) => return Ok(None),
            Some(Ordering::Less) => return Ok(Some(index)),
            Some(Ordering::Greater) => {}
            None => return Err(UncertaintyReason::Ordering),
        }
    }
    Ok(Some(params.len()))
}

/// Find the marker's sorted position in its eligible range. Equal parameters
/// require coincident points before the existing marker may stand for both.
fn marker_insertion_index(
    markers: &[SegmentSplitMarker],
    marker: &SegmentSplitMarker,
    policy: &CurveContext,
    range: std::ops::Range<usize>,
) -> Result<Option<usize>, UncertaintyReason> {
    let end = range.end;
    for index in range {
        match compare_reals_for_split_ordering(&marker.param, &markers[index].param, policy) {
            Some(Ordering::Equal) => {
                let distance = marker.point.distance_squared(&markers[index].point);
                return match is_zero(&distance, policy) {
                    Some(true) => Ok(None),
                    Some(false) => Err(UncertaintyReason::Unsupported),
                    None => Err(UncertaintyReason::RealSign),
                };
            }
            Some(Ordering::Less) => return Ok(Some(index)),
            Some(Ordering::Greater) => {}
            None => return Err(UncertaintyReason::Ordering),
        }
    }
    Ok(Some(end))
}

/// Require at least one segment and validate the full ordered chart of each bin.
fn validate_split_params(segment_splits: &[Vec<Real>]) -> CurveResult<()> {
    if segment_splits.is_empty() {
        return Err(CurveError::Topology(
            "contour split evidence must carry at least one source segment".to_owned(),
        ));
    }
    for params in segment_splits {
        validate_split_param_sequence(params)?;
    }
    Ok(())
}

/// Require at least one bin and verify its markers carry that segment index.
fn validate_split_markers(segment_markers: &[Vec<SegmentSplitMarker>]) -> CurveResult<()> {
    if segment_markers.is_empty() {
        return Err(CurveError::Topology(
            "contour split marker evidence must carry at least one source segment".to_owned(),
        ));
    }
    for (segment_index, markers) in segment_markers.iter().enumerate() {
        validate_split_marker_sequence(segment_index, markers)?;
    }
    Ok(())
}

/// Check bin ownership before validating its ordered parameters under STRICT.
fn validate_split_marker_sequence(
    segment_index: usize,
    markers: &[SegmentSplitMarker],
) -> CurveResult<()> {
    if markers
        .iter()
        .any(|marker| marker.segment_index != segment_index)
    {
        return Err(CurveError::Topology(
            "contour split marker bin carries mismatched segment index evidence".to_owned(),
        ));
    }
    validate_split_param_sequence(markers.iter().map(|marker| &marker.param))
}

/// Require the exact endpoints zero and one, decided membership in the closed
/// unit interval and strict increase across each consecutive pair.
fn validate_split_param_sequence<'a>(
    params: impl IntoIterator<Item = &'a Real>,
) -> CurveResult<()> {
    let params = params.into_iter().collect::<Vec<_>>();
    if params.len() < 2 {
        return Err(CurveError::Topology(
            "contour split evidence must include both segment endpoints".to_owned(),
        ));
    }

    let policy = CurveContext::STRICT;
    if compare_reals(params[0], &Real::zero(), &policy) != Some(Ordering::Equal)
        || compare_reals(params[params.len() - 1], &Real::one(), &policy) != Some(Ordering::Equal)
    {
        return Err(CurveError::Topology(
            "contour split evidence must start at 0 and end at 1".to_owned(),
        ));
    }

    for param in &params {
        if in_closed_unit_interval(param, &policy) != Some(true) {
            return Err(CurveError::Topology(
                "contour split parameter evidence must lie inside the unit interval".to_owned(),
            ));
        }
    }

    for window in params.windows(2) {
        match compare_reals(window[0], window[1], &policy) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal | Ordering::Greater) => {
                return Err(CurveError::Topology(
                    "contour split parameter evidence must be strictly increasing".to_owned(),
                ));
            }
            None => {
                return Err(CurveError::Topology(
                    "contour split parameter ordering must be certified".to_owned(),
                ));
            }
        }
    }

    Ok(())
}
