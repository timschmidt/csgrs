//! Contour fragments produced from split markers.
//!
//! After intersections are inserted, fragment construction rebuilds the
//! source geometry between adjacent split markers so boolean selection can work
//! on atomic boundary pieces. This mirrors polygon clipping's
//! split-then-classify structure, with explicit uncertainty for ordering or
//! finite-preview cases that would otherwise create invalid graph topology.

use std::cmp::Ordering;
use triomphe::Arc;

use hyperreal::Real;

use crate::classify::{
    compare_reals, compare_reals_for_split_ordering, in_closed_unit_interval, is_zero,
    require_parameter_order,
};
use crate::segment::LineSupport2;
use crate::{
    CircularArc2, Classification, Contour2, ContourSplitMarkers, CurveContext, CurveError,
    CurveResult, ParamRange, Point2, Segment2, SegmentSplitMarker, UncertaintyReason,
};

/// One source-contour fragment between adjacent split markers.
#[derive(Clone, Debug, PartialEq)]
pub struct ContourFragment {
    /// Source segment index in the original contour.
    pub source_segment_index: usize,
    /// Exact start point of the original source segment.
    pub source_segment_start_point: Point2,
    /// Exact end point of the original source segment.
    pub source_segment_end_point: Point2,
    /// Parameter interval on the source segment.
    pub source_range: ParamRange,
    /// Fragment geometry in source traversal direction.
    pub segment: Segment2,
}

/// Ordered fragments from a split contour.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContourFragmentSet {
    /// Retained pieces in caller-supplied or source traversal order.
    fragments: Vec<ContourFragment>,
}

impl ContourFragmentSet {
    /// Keep the supplied order, including an empty set. Require forward
    /// ranges inside the unit chart and disjoint interiors on each segment.
    /// Shared endpoints are allowed. A proved violation gives a topology
    /// error. Unresolved order and denied work retain their typed reasons.
    ///
    /// These pairwise checks can take quadratic work. Use [`Self::from_split_markers`]
    /// to construct pieces with incidence checked against a source contour.
    pub fn new(fragments: Vec<ContourFragment>) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            validate_contour_fragments(&fragments, &CurveContext::STRICT)?;
            Ok(Self { fragments })
        })
    }

    /// Build fragments in source traversal order. Replay raw or foreign marker
    /// positions on the supplied charts. A refuted incidence is invalid and
    /// an unresolved comparison or incompatible preview scope blocks the split.
    /// Refusal of the fragment row prevents publication of any pieces.
    ///
    /// In edge preview, split lines use the displayed endpoints as their
    /// chord. They carry the source index and range but cannot inherit
    /// exact support or offset proofs from a tolerance check. A collapsed
    /// preview chord blocks subdivision with [`UncertaintyReason::Unsupported`].
    pub fn from_split_markers(
        contour: &Contour2,
        markers: &ContourSplitMarkers,
    ) -> crate::ExactCurveResult<Self> {
        Self::from_split_markers_with_policy(contour, markers, &crate::policy::principal_context())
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

    /// [`Self::from_split_markers`] under an explicit predicate policy.
    pub(crate) fn from_split_markers_with_policy(
        contour: &Contour2,
        markers: &ContourSplitMarkers,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(markers.validate_on(contour, policy)?, Ok);

        let fragment_capacity = markers
            .segments()
            .iter()
            .map(|markers| markers.len().saturating_sub(1).max(1))
            .sum();
        // Each bin contributes at most one piece per adjacent pair.
        // The live marker rows already hold at least this many elements.
        let mut fragments = decided!(crate::storage::workspace(fragment_capacity), Ok);
        for (segment_index, source_segment) in contour.segments().iter().enumerate() {
            decided!(crate::policy::decided_after_work(()), Ok);
            let Some(segment_markers) = markers.markers_for_segment(segment_index) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };

            if segment_markers.is_empty() {
                fragments.push(ContourFragment {
                    source_segment_index: segment_index,
                    source_segment_start_point: source_segment.start().clone(),
                    source_segment_end_point: source_segment.end().clone(),
                    source_range: ParamRange::new(Real::zero(), Real::one()),
                    segment: source_segment.clone(),
                });
                continue;
            }

            match append_segment_fragments(
                &mut fragments,
                source_segment,
                segment_index,
                segment_markers,
                policy,
            )? {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }

        // Marker validation and adjacent-pair construction already certify
        // forward, disjoint source ranges. Re-running the generic fragment-set
        // validator here discards that ordering provenance and asks exact-real
        // arithmetic to rediscover equal shared marker parameters.
        Ok(crate::policy::decided_after_work(Self { fragments }))
    }

    /// Borrow the supplied order or the traversal order produced by subdivision.
    pub fn fragments(&self) -> &[ContourFragment] {
        &self.fragments
    }

    /// Consumes the set and returns the fragments.
    pub fn into_fragments(self) -> Vec<ContourFragment> {
        self.fragments
    }

    /// Returns true when no fragments were built.
    pub fn is_empty(&self) -> bool {
        self.fragments.is_empty()
    }

    /// Returns the number of fragments.
    pub fn len(&self) -> usize {
        self.fragments.len()
    }
}

/// Admit caller-supplied fragments with certified forward, pairwise disjoint range interiors.
fn validate_contour_fragments(
    fragments: &[ContourFragment],
    policy: &CurveContext,
) -> CurveResult<()> {
    for fragment in fragments {
        validate_contour_fragment_source_range(fragment, policy)?;
    }

    for (left_index, left) in fragments.iter().enumerate() {
        crate::policy::check_curve_work()?;
        if fragments[left_index + 1..]
            .iter()
            .any(|right| right == left)
        {
            return Err(CurveError::Topology(
                "contour fragment set must not contain duplicate fragments".into(),
            ));
        }
        for right in &fragments[left_index + 1..] {
            validate_contour_fragment_source_ranges_disjoint(left, right, policy)?;
        }
    }
    Ok(())
}

/// Require a positive traversal interval with both bounds in the closed unit domain.
fn validate_contour_fragment_source_range(
    fragment: &ContourFragment,
    policy: &CurveContext,
) -> CurveResult<()> {
    if !require_parameter_order(in_closed_unit_interval(
        fragment.source_range.start(),
        policy,
    ))? || !require_parameter_order(in_closed_unit_interval(
        fragment.source_range.end(),
        policy,
    ))? {
        return Err(CurveError::Topology(
            "contour fragment source range endpoints must be certified inside the unit interval"
                .into(),
        ));
    }
    match require_parameter_order(compare_reals_for_split_ordering(
        fragment.source_range.start(),
        fragment.source_range.end(),
        policy,
    ))? {
        Ordering::Less => Ok(()),
        Ordering::Equal => Err(CurveError::Topology(
            "contour fragment source range must be positive-dimensional".into(),
        )),
        Ordering::Greater => Err(CurveError::Topology(
            "contour fragment source range must be forward in source parameter".into(),
        )),
    }
}

/// Permit shared endpoints and reject overlapping interiors on a common source segment.
fn validate_contour_fragment_source_ranges_disjoint(
    left: &ContourFragment,
    right: &ContourFragment,
    policy: &CurveContext,
) -> CurveResult<()> {
    if left.source_segment_index != right.source_segment_index {
        return Ok(());
    }

    let left_before_right = require_parameter_order(compare_reals_for_split_ordering(
        left.source_range.end(),
        right.source_range.start(),
        policy,
    ))?
    .is_le();
    let right_before_left = require_parameter_order(compare_reals_for_split_ordering(
        right.source_range.end(),
        left.source_range.start(),
        policy,
    ))?
    .is_le();
    if !left_before_right && !right_before_left {
        return Err(CurveError::Topology(
            "contour fragment set must not overlap retained source ranges".into(),
        ));
    }
    Ok(())
}

/// Replay each unverified marker against the corresponding affine line or
/// directed angular arc chart. A foreign index or refuted point is invalid.
pub(crate) fn validate_marker_incidence<'a>(
    contour: &Contour2,
    markers: impl IntoIterator<Item = &'a SegmentSplitMarker>,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    for marker in markers {
        let segment = contour
            .segments()
            .get(marker.segment_index)
            .ok_or_else(|| {
                CurveError::Topology(
                    "contour split marker references a different source segment".into(),
                )
            })?;
        decided!(
            split_marker_matches_source_segment(segment, marker, policy)?,
            Ok
        );
    }
    Ok(Classification::Decided(()))
}

/// Check affine evaluation for a line or radial and angular incidence for an arc.
fn split_marker_matches_source_segment(
    source_segment: &Segment2,
    marker: &SegmentSplitMarker,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    match source_segment {
        Segment2::Line(line) => {
            let expected = line.point_at(marker.param.clone())?;
            let distance = marker.point.distance_squared(&expected);
            match point_distance_is_zero(&distance, &marker.point, &expected, policy) {
                Some(true) => Ok(Classification::Decided(())),
                Some(false) if policy.is_edge_preview() => {
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                }
                Some(false) => Err(CurveError::Topology(
                    "contour split marker point does not match source line parameter".into(),
                )),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        Segment2::Arc(arc) => split_marker_matches_source_arc(arc, marker, policy),
    }
}

/// Check coincidence, allowing coordinate-scaled displacement only in
/// edge preview. When squaring the finite tolerance would overflow or
/// lose normal precision, compare the square in the scalar domain.
fn point_distance_is_zero(
    distance_squared: &Real,
    left: &crate::Point2,
    right: &crate::Point2,
    policy: &CurveContext,
) -> Option<bool> {
    if !policy.is_edge_preview() {
        return is_zero(distance_squared, policy);
    }
    let Some(options) = crate::policy::preview_tolerance() else {
        return is_zero(distance_squared, &CurveContext::STRICT);
    };
    let scale = match (point_coordinate_scale(left), point_coordinate_scale(right)) {
        (Some(a), Some(b)) => a.max(b).max(1.0),
        _ => return is_zero(distance_squared, &CurveContext::STRICT),
    };
    let tolerance = options.absolute.max(options.relative * scale);
    let squared = tolerance * tolerance;
    if squared.is_normal()
        && let Some(distance) = distance_squared.to_f64_lossy()
        && distance.is_finite()
    {
        return Some(distance <= squared);
    }
    let tolerance = Real::try_from(tolerance).ok()?;
    compare_reals(
        distance_squared,
        &(&tolerance * &tolerance),
        &CurveContext::STRICT,
    )
    .map(|order| order != Ordering::Greater)
}

/// Return the largest absolute Cartesian coordinate when both preview conversions are finite.
fn point_coordinate_scale(point: &crate::Point2) -> Option<f64> {
    let x = point.x().to_f64_lossy()?;
    let y = point.y().to_f64_lossy()?;
    if x.is_finite() && y.is_finite() {
        Some(x.abs().max(y.abs()))
    } else {
        None
    }
}

/// Check the supporting circle, directed sweep and normalized angular parameter in that order.
fn split_marker_matches_source_arc(
    source_arc: &CircularArc2,
    marker: &SegmentSplitMarker,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let radius_squared = source_arc.radius_squared();
    let radius_delta = marker.point.distance_squared(source_arc.center()) - &radius_squared;
    match radius_delta_is_zero(&radius_delta, &radius_squared, policy) {
        Some(true) => {}
        Some(false) if policy.is_edge_preview() => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Some(false) => {
            return Err(CurveError::Topology(
                "contour split marker point does not lie on source arc circle".into(),
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }

    match source_arc.contains_sweep_point_with_policy(&marker.point, policy) {
        Classification::Decided(true) => {}
        Classification::Decided(false) if policy.is_edge_preview() => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Decided(false) => {
            return Err(CurveError::Topology(
                "contour split marker point does not lie on source arc sweep".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    // Inverting the seam of a full circle returns its first visit. The last
    // visit is also valid on the complete directed chart.
    if compare_reals(&marker.param, &Real::one(), policy) == Some(Ordering::Equal)
        && crate::segment::points_equal(&marker.point, source_arc.end(), policy) == Some(true)
    {
        return Ok(Classification::Decided(()));
    }

    let expected_param = decided!(
        source_arc.sweep_fraction_for_incident_point(&marker.point, policy)?,
        Ok
    );
    match compare_reals(&marker.param, &expected_param, policy) {
        Some(Ordering::Equal) => Ok(Classification::Decided(())),
        Some(_) if policy.is_edge_preview() => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        Some(_) => Err(CurveError::Topology(
            "contour split marker parameter does not match source arc sweep fraction".into(),
        )),
        None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
}

/// Split one operand in its traversal order, binding each selected event to the supplied contour.
pub(crate) fn split_contour_at_intersections(
    contour: &Contour2,
    intersections: &crate::ContourIntersectionSet,
    operand: crate::ContourOperand,
    policy: &CurveContext,
) -> CurveResult<Classification<ContourFragmentSet>> {
    let markers = decided!(
        ContourSplitMarkers::from_event_operands(contour, intersections, &[operand], policy)?,
        Ok
    );
    ContourFragmentSet::from_split_markers_with_policy(contour, &markers, policy)
}

/// Split both participating segments of each self-event on their common source contour.
pub(crate) fn split_contour_at_self_intersections(
    contour: &Contour2,
    intersections: &crate::ContourIntersectionSet,
    policy: &CurveContext,
) -> CurveResult<Classification<ContourFragmentSet>> {
    let markers = decided!(
        ContourSplitMarkers::from_event_operands(
            contour,
            intersections,
            &[crate::ContourOperand::First, crate::ContourOperand::Second],
            policy
        )?,
        Ok
    );
    ContourFragmentSet::from_split_markers_with_policy(contour, &markers, policy)
}

/// Emit pieces between successive validated markers and retain the original segment for a complete chart.
fn append_segment_fragments(
    fragments: &mut Vec<ContourFragment>,
    source_segment: &Segment2,
    segment_index: usize,
    markers: &[SegmentSplitMarker],
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    // A validated marker lies at its parameter on the source. Affine line
    // parameters are injective when the source endpoints are already proven
    // distinct, so strict marker ordering also proves distinct fragment
    // endpoints. Arcs retain the geometric check because a full-circle sweep
    // can revisit its start point at a different parameter.
    let ordered_line_markers_are_distinct = matches!(
        source_segment,
        Segment2::Line(line) if line.endpoints_decided_distinct()
    );
    let unsplit_source_segment = markers.len() == 2;
    let line_support = match source_segment {
        Segment2::Line(line) if !unsplit_source_segment && !policy.is_edge_preview() => {
            Some(line.fragment_support()?)
        }
        _ => None,
    };
    for adjacent in markers.windows(2) {
        let start = &adjacent[0];
        let end = &adjacent[1];

        // Preview incidence can admit displaced or coincident points at
        // different parameters. Check the chord before using it below.
        let preview_chord = !unsplit_source_segment
            && matches!(source_segment, Segment2::Line(_))
            && policy.is_edge_preview();
        if preview_chord || !ordered_line_markers_are_distinct {
            let distance = start.point.distance_squared(&end.point);
            match is_zero(&distance, policy) {
                Some(true) if preview_chord => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Some(true) => {
                    let Segment2::Arc(arc) = source_segment else {
                        continue;
                    };
                    if !unsplit_source_segment {
                        continue;
                    }
                    // Coincident ends enclose the full turn on a nonzero circle.
                    match is_zero(arc.radius_squared_ref(), policy) {
                        Some(false) => {}
                        Some(true) => return Err(CurveError::ZeroRadiusArc),
                        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                    }
                }
                Some(false) => {}
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }

        let segment = decided!(
            build_fragment_segment(
                source_segment,
                start,
                end,
                unsplit_source_segment,
                line_support.as_ref(),
                policy,
            )?,
            Ok
        );
        fragments.push(ContourFragment {
            source_segment_index: segment_index,
            source_segment_start_point: source_segment.start().clone(),
            source_segment_end_point: source_segment.end().clone(),
            source_range: ParamRange::new(start.param.clone(), end.param.clone()),
            segment,
        });
    }

    Ok(Classification::Decided(()))
}

/// Reuse a complete source or restrict its line support or circular sweep to two adjacent markers.
fn build_fragment_segment(
    source_segment: &Segment2,
    start: &SegmentSplitMarker,
    end: &SegmentSplitMarker,
    unsplit_source_segment: bool,
    line_support: Option<&Arc<LineSupport2>>,
    policy: &CurveContext,
) -> CurveResult<Classification<Segment2>> {
    // Every ContourSplitMarkers constructor certifies a strict sequence from
    // zero to one, and incidence was checked before this call. Two markers
    // therefore denote the complete source without point-equality replay.
    if unsplit_source_segment {
        return Ok(Classification::Decided(source_segment.clone()));
    }

    match source_segment {
        // A preview chord can differ in both slope and direction from
        // the source. Its defining points are the displayed vertices.
        Segment2::Line(_) if policy.is_edge_preview() => {
            crate::LineSeg2::try_new(start.point.clone(), end.point.clone())
                .map(|line| Classification::Decided(Segment2::Line(line)))
        }
        // `append_segment_fragments` has just certified these endpoints as
        // distinct. Preserve that proof and the shared source support instead
        // of asking exact-real arithmetic to prove it a second time.
        Segment2::Line(line) => Ok(Classification::Decided(Segment2::Line(
            line.fragment_between_after_distinct_endpoints(
                start.point.clone(),
                end.point.clone(),
                line_support
                    .expect("split line fragments have prepared source support")
                    .clone(),
            ),
        ))),
        Segment2::Arc(arc) => arc
            .fragment_between_sweep_range(
                start.point.clone(),
                end.point.clone(),
                &ParamRange::new(start.param.clone(), end.param.clone()),
                policy,
            )
            .map(|classification| classification.map(Segment2::Arc)),
    }
}

/// Test a squared-radius residual, allowing a radius-scaled finite tolerance during edge preview.
fn radius_delta_is_zero(
    delta: &Real,
    radius_squared: &Real,
    policy: &CurveContext,
) -> Option<bool> {
    if is_zero(delta, policy) == Some(true) {
        return Some(true);
    }

    if policy.is_edge_preview() {
        let (absolute, relative) = crate::policy::preview_tolerance()
            .map(|tolerance| (tolerance.absolute, tolerance.relative))
            .unwrap_or((1e-12, 1e-12));
        let radius_scale = radius_squared
            .to_f64_lossy()
            .filter(|value| value.is_finite())
            .map(|value| value.abs().max(1.0))
            .unwrap_or(1.0);
        let tolerance = absolute.max(relative * radius_scale);
        return delta
            .to_f64_lossy()
            .filter(|value| value.is_finite())
            .map(|value| value.abs() <= tolerance);
    }

    is_zero(delta, policy)
}

/// Check the storage and directed support proofs retained across line subdivision.
#[cfg(test)]
mod tests {
    use triomphe::Arc;

    use super::*;
    use crate::LineSeg2;

    /// Enforce the published pointer-width-specific size caps on native segment storage.
    #[test]
    fn native_segment_storage_remains_compact() {
        #[cfg(target_pointer_width = "64")]
        {
            assert!(std::mem::size_of::<Point2>() <= 8);
            assert!(std::mem::size_of::<LineSeg2>() <= 48);
            assert!(std::mem::size_of::<crate::CircularArc2>() <= 8);
            assert!(std::mem::size_of::<Segment2>() <= 48);
        }
    }

    /// Construct a point on the horizontal fixture axis.
    fn point(x: i32) -> Point2 {
        Point2::new(Real::from(x), Real::zero())
    }

    /// Construct a rational local parameter with a nonzero denominator.
    fn fraction(numerator: i32, denominator: i32) -> Real {
        (Real::from(numerator) / Real::from(denominator)).unwrap()
    }

    /// Compare disjoint intervals on the common line of two nonadjacent fragments.
    #[test]
    fn sibling_line_fragments_share_retained_source_support() {
        let source = Segment2::Line(LineSeg2::try_new(point(0), point(6)).unwrap());
        let marker = |coordinate, numerator| SegmentSplitMarker {
            segment_index: 0,
            param: fraction(numerator, 3),
            point: point(coordinate),
        };
        let markers = [marker(0, 0), marker(2, 1), marker(4, 2), marker(6, 3)];
        let policy = CurveContext::STRICT;
        let mut fragments = Vec::new();

        assert!(matches!(
            append_segment_fragments(&mut fragments, &source, 0, &markers, &policy).unwrap(),
            Classification::Decided(())
        ));
        let (Segment2::Line(first), Segment2::Line(last)) =
            (&fragments[0].segment, &fragments[2].segment)
        else {
            panic!("expected line fragments");
        };
        assert_eq!(
            first.retained_support_intervals_decided_disjoint(last, &policy),
            Some(true)
        );
    }

    /// Require repeated support queries to share a proof and a reversed line to use its own orientation.
    #[test]
    fn source_line_reuses_support_and_reversal_drops_the_oriented_cache() {
        let source = LineSeg2::try_new(point(0), point(6)).unwrap();
        let original_start = source.start().clone();
        let original_end = source.end().clone();
        let first = source.fragment_support().unwrap();
        let second = source.fragment_support().unwrap();

        assert!(Arc::ptr_eq(&first, &second));

        let reversed = source.into_reversed();
        let reversed_support = reversed.fragment_support().unwrap();
        assert!(!Arc::ptr_eq(&first, &reversed_support));
        let fragment = reversed.fragment_between_after_distinct_endpoints(
            original_end.clone(),
            point(3),
            reversed_support,
        );
        assert_eq!(fragment.support_start(), &original_end);
        assert_eq!(
            fragment.support_delta(),
            original_start.delta_from(&original_end)
        );
    }

    /// Check endpoint interval separation after reversing a fragment of a vertical line.
    #[test]
    fn retained_support_interval_orders_vertical_reversed_fragments_from_endpoints() {
        let vertical_point = |y| Point2::new(Real::zero(), Real::from(y));
        let source = LineSeg2::try_new(vertical_point(0), vertical_point(6)).unwrap();
        let support = source.fragment_support().unwrap();
        let first = source
            .fragment_between_after_distinct_endpoints(
                vertical_point(0),
                vertical_point(2),
                support.clone(),
            )
            .into_reversed();
        let last = source.fragment_between_after_distinct_endpoints(
            vertical_point(4),
            vertical_point(6),
            support,
        );

        assert_eq!(
            first.retained_support_intervals_decided_disjoint(&last, &CurveContext::STRICT),
            Some(true)
        );
    }
}
