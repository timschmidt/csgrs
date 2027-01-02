//! Self-contact detection for curve strings and closed contours.

use crate::bbox::{Aabb2, aabbs_decided_disjoint, segment_query_bounds};
use crate::classify::is_zero;
use crate::{
    ArcArcIntersection, Classification, Contour2, CurveContext, CurveResult, CurveString2,
    LineArcIntersection, LineLineIntersection, Point2, Segment2, SegmentIntersection,
    UncertaintyReason,
};

impl CurveString2 {
    /// Detect crossings, overlaps and repeated points between different segments.
    /// Consecutive segments may meet at their connecting endpoint. A full
    /// circular sweep revisits that endpoint and counts as a contact with
    /// its neighbor even when their only intersection is the join. A return to
    /// the first endpoint counts as a contact in an open string of three or more
    /// segments. An unresolved intersection or point comparison can block the query.
    /// A failed box or schedule reservation blocks the scan.
    pub fn has_self_contacts(&self) -> crate::ExactCurveResult<bool> {
        self.has_self_contacts_with_policy(&crate::policy::principal_context())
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

    /// [`Self::has_self_contacts`] under an explicit predicate policy.
    pub(crate) fn has_self_contacts_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let boxes = decided!(segment_query_bounds(self.segments()), Ok);
        segments_have_self_contacts_with_cached_aabbs(self.segments(), &boxes, false, policy)
    }
}

impl Contour2 {
    /// Detect intersections between segments beyond the junctions of this closed traversal.
    /// Adjacent edges may cross again or overlap. For two edges the cycle has two
    /// junctions, and returning twice to the same junction is a self-contact.
    /// Invalid closure is an error. An unresolved comparison can block the query.
    /// A failed box or schedule reservation blocks the scan.
    pub fn has_self_contacts(&self) -> crate::ExactCurveResult<bool> {
        self.has_self_contacts_with_policy(&crate::policy::principal_context())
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

    /// [`Self::has_self_contacts`] under an explicit predicate policy.
    pub(crate) fn has_self_contacts_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        self.validate_connections(policy)?;
        if let [first, second] = self.segments()
            && !matches!((first, second), (Segment2::Line(_), Segment2::Line(_)))
        {
            for segment in [first, second] {
                if let Segment2::Arc(arc) = segment {
                    decided!(
                        crate::ExactCurveError::classify_result(arc.validate_circle_support(
                            crate::CurveOperation2::Classification,
                            crate::CurveFamily2::CircularArc,
                            policy,
                        ))?,
                        Ok
                    );
                }
            }
            return validated_closed_pair_has_self_contact(first, second, policy);
        }
        let boxes = decided!(segment_query_bounds(self.segments()), Ok);
        segments_have_self_contacts_with_cached_aabbs(self.segments(), &boxes, true, policy)
    }
}

/// Classify two adjacent edges known to form a closed contour, with validated
/// circle incidences. Distinct junctions exhaust the possible intersections
/// of distinct supports. Arcs on a shared circle overlap when their traversals
/// oppose. Two full arcs sharing a junction revisit it between laps.
pub(crate) fn validated_closed_pair_has_self_contact(
    first: &Segment2,
    second: &Segment2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    crate::policy::classify_result_with_work(|| {
        let same_junction = [first, second]
            .into_iter()
            .find_map(|edge| match edge {
                Segment2::Line(line) if line.endpoints_decided_distinct() => Some(false),
                Segment2::Arc(arc) => arc
                    .retained_facts
                    .sweep_kind
                    .certified()
                    .map(|kind| *kind == crate::arc_bezier::ArcSweepKind::FullCircle),
                _ => None,
            })
            .or_else(|| crate::segment::points_equal(first.start(), first.end(), policy));

        if same_junction == Some(true) {
            return match (first, second) {
                (Segment2::Arc(_), Segment2::Arc(_)) => Ok(Classification::Decided(true)),
                _ => Err(crate::CurveError::ZeroLengthLine),
            };
        }
        let overlaps = match (first, second) {
            (Segment2::Arc(a), Segment2::Arc(b)) if a.is_clockwise() != b.is_clockwise() => {
                crate::segment::points_equal(a.center(), b.center(), policy)
            }
            (Segment2::Line(_), Segment2::Line(_)) => Some(true),
            _ => Some(false),
        };
        Ok(match (same_junction, overlaps) {
            (_, Some(true)) => Classification::Decided(true),
            (Some(false), Some(false)) => Classification::Decided(false),
            _ => Classification::Uncertain(UncertaintyReason::RealSign),
        })
    })
}

/// Inspect segment pairs in source order, skipping certified disjoint bounds.
/// Report the first proved contact or undecided relation. Only closed traversals
/// grant a junction to the first and last segments. A short table disables
/// the rank filter. Individual known bounds can still exclude a pair.
pub(crate) fn segments_have_self_contacts_with_cached_aabbs(
    segments: &[Segment2],
    boxes: &[Option<Aabb2>],
    closed: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    crate::policy::classify_result_with_work(|| {
        let x_overlap_schedule = match boxes.get(..segments.len()) {
            Some(bounds) => decided!(self_contact_x_overlap_schedule(bounds), Ok),
            None => None,
        };

        for first_index in 0..segments.len() {
            decided!(crate::policy::poll_work(), Ok);
            for second_index in (first_index + 1)..segments.len() {
                if second_index % 256 == 0 {
                    decided!(crate::policy::poll_work(), Ok);
                }
                if x_overlap_schedule
                    .as_ref()
                    .is_some_and(|schedule| !schedule.overlaps(first_index, second_index))
                {
                    continue;
                }
                if let (Some(Some(first_box)), Some(Some(second_box))) =
                    (boxes.get(first_index), boxes.get(second_index))
                    && aabbs_decided_disjoint(first_box, second_box, policy)
                {
                    continue;
                }

                let relation = segments[first_index]
                    .intersect_segment_with_policy(&segments[second_index], policy)?;
                let connectivity_vertices =
                    connected_segments_vertices(segments, first_index, second_index, closed);
                match segment_relation_has_contact(&relation, connectivity_vertices, policy) {
                    Classification::Decided(true) => {
                        return Ok(Classification::Decided(true));
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }

        Ok(Classification::Decided(false))
    })
}

/// Index the overlap of conservative horizontal bounds. A missing box or rational
/// enclosure disables this filter. Touching endpoints remain candidates.
fn self_contact_x_overlap_schedule(
    boxes: &[Option<Aabb2>],
) -> Classification<Option<SelfContactXSchedule>> {
    /// Binary precision requested for the outward rational bounds used only for pruning.
    const ENCLOSURE_PRECISION: i32 = -32;
    decided!(crate::policy::poll_work());
    let count = boxes.len();
    if boxes.iter().any(Option::is_none) {
        return crate::policy::decided_after_work(None);
    }
    let mut x_intervals = decided!(crate::storage::workspace(count));
    for bbox in boxes.iter().flatten() {
        decided!(crate::policy::poll_work());
        let Some(lower) = bbox
            .min_x()
            .certified_rational_interval(ENCLOSURE_PRECISION)
        else {
            return crate::policy::decided_after_work(None);
        };
        let Some(upper) = bbox
            .max_x()
            .certified_rational_interval(ENCLOSURE_PRECISION)
        else {
            return crate::policy::decided_after_work(None);
        };
        x_intervals.push([lower, upper]);
    }
    let mut order = decided!(crate::storage::workspace(count));
    decided!(crate::policy::poll_work());
    order.extend(0..count);

    // Sort conservative lower endpoints. This need not recover the exact total
    // order of overlapping coordinates: a pair is pruned only when the later
    // lower bound is strictly above the earlier segment's certified upper
    // bound.
    order.sort_unstable_by(|left, right| {
        x_intervals[*left][0][0]
            .partial_cmp(&x_intervals[*right][0][0])
            .expect("rational interval endpoints are totally ordered")
            .then_with(|| left.cmp(right))
    });

    decided!(crate::policy::poll_work());
    let mut ranks = decided!(crate::storage::workspace(count));
    decided!(crate::policy::poll_work());
    ranks.resize(count, 0);
    for (rank, &segment_index) in order.iter().enumerate() {
        ranks[segment_index] = rank;
    }
    let mut overlap_ends = decided!(crate::storage::workspace(count));
    for (position, &first_index) in order.iter().enumerate() {
        decided!(crate::policy::poll_work());
        let first_maximum_upper = &x_intervals[first_index][1][1];
        let mut overlap_end = position;
        for (second_position, &second_index) in order[position + 1..].iter().enumerate() {
            if second_position % 256 == 255 {
                decided!(crate::policy::poll_work());
            }
            let second_minimum_lower = &x_intervals[second_index][0][0];
            if second_minimum_lower > first_maximum_upper {
                break;
            }
            overlap_end = position + second_position + 1;
        }
        overlap_ends.push(overlap_end);
    }
    crate::policy::decided_after_work(Some(SelfContactXSchedule {
        ranks,
        overlap_ends,
    }))
}

/// Candidate ranges in order of increasing lower x bound, indexed back to traversal order.
struct SelfContactXSchedule {
    /// Sorted position of each source segment.
    ranks: Vec<usize>,
    /// Last candidate rank for each sorted position, including the position itself.
    overlap_ends: Vec<usize>,
}

impl SelfContactXSchedule {
    /// Whether the later lower bound can reach the earlier upper bound.
    #[inline]
    fn overlaps(&self, first_index: usize, second_index: usize) -> bool {
        let first_rank = self.ranks[first_index];
        let second_rank = self.ranks[second_index];
        let (earlier, later) = if first_rank <= second_rank {
            (first_rank, second_rank)
        } else {
            (second_rank, first_rank)
        };
        later <= self.overlap_ends[earlier]
    }
}

/// A full arc reaches the common point at two distinct traversal parameters.
/// Only one of those visits is the declared join. Prefer the certified sweep
/// kind, falling back to endpoint equality when no sweep proof is retained.
pub(crate) fn join_is_revisited(
    incident: [&Segment2; 2],
    policy: &CurveContext,
) -> Classification<bool> {
    let mut result = Classification::Decided(false);
    for segment in incident {
        if let Segment2::Arc(arc) = segment {
            let full = arc
                .retained_facts
                .sweep_kind
                .certified()
                .map(|kind| *kind == crate::arc_bezier::ArcSweepKind::FullCircle)
                .or_else(|| crate::segment::points_equal(arc.start(), arc.end(), policy));
            match full {
                Some(true) => return Classification::Decided(true),
                Some(false) => {}
                None => result = Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
    }
    result
}

/// Potentially exempt junctions for one pair of adjacent source segments.
#[derive(Clone, Copy)]
struct ConnectivityVertices<'a> {
    /// Edges whose sweeps determine whether the join is visited again.
    incident: [&'a Segment2; 2],
    /// The consecutive join or, for the last and first segments, the cyclic seam.
    first: &'a Point2,
    /// Additional closing join when the entire contour consists of this pair.
    second: Option<&'a Point2>,
}

/// Find the declared junctions of two distinct indices supplied in increasing order.
fn connected_segments_vertices(
    segments: &[Segment2],
    first: usize,
    second: usize,
    closed: bool,
) -> Option<ConnectivityVertices<'_>> {
    if first + 1 == second {
        return Some(ConnectivityVertices {
            incident: [&segments[first], &segments[second]],
            first: segments[first].end(),
            second: (closed && first == 0 && second + 1 == segments.len())
                .then(|| segments[first].start()),
        });
    }

    if closed && first == 0 && second + 1 == segments.len() {
        return Some(ConnectivityVertices {
            incident: [&segments[first], &segments[second]],
            first: segments[first].start(),
            second: None,
        });
    }

    None
}

/// Apply the same adjacency exemptions to each native pairwise intersection family.
fn segment_relation_has_contact(
    relation: &SegmentIntersection,
    connectivity_vertices: Option<ConnectivityVertices<'_>>,
    policy: &CurveContext,
) -> Classification<bool> {
    match relation {
        SegmentIntersection::LineLine(result) => {
            line_line_has_contact(result, connectivity_vertices, policy)
        }
        SegmentIntersection::LineArc { result, .. } => {
            line_arc_has_contact(result, connectivity_vertices, policy)
        }
        SegmentIntersection::ArcArc(result) => {
            arc_arc_has_contact(result, connectivity_vertices, policy)
        }
    }
}

/// A collinear overlap always counts. An isolated line hit counts outside the joins.
fn line_line_has_contact(
    result: &LineLineIntersection,
    connectivity_vertices: Option<ConnectivityVertices<'_>>,
    policy: &CurveContext,
) -> Classification<bool> {
    match result {
        LineLineIntersection::None => Classification::Decided(false),
        LineLineIntersection::Uncertain { reason } => Classification::Uncertain(*reason),
        LineLineIntersection::Point { point, .. } => {
            contact_is_non_connectivity(point, connectivity_vertices, policy)
        }
        LineLineIntersection::Overlap { .. } => Classification::Decided(true),
    }
}

/// Check both roots when present. Either root outside the connecting vertices suffices.
fn line_arc_has_contact(
    result: &LineArcIntersection,
    connectivity_vertices: Option<ConnectivityVertices<'_>>,
    policy: &CurveContext,
) -> Classification<bool> {
    match result {
        LineArcIntersection::None => Classification::Decided(false),
        LineArcIntersection::Uncertain { reason } => Classification::Uncertain(*reason),
        LineArcIntersection::Point(hit) => {
            contact_is_non_connectivity(&hit.point, connectivity_vertices, policy)
        }
        LineArcIntersection::TwoPoints { first, second } => either_contact_is_non_connectivity(
            contact_is_non_connectivity(&first.point, connectivity_vertices, policy),
            contact_is_non_connectivity(&second.point, connectivity_vertices, policy),
        ),
    }
}

/// A shared sweep is a contact. Isolated circle hits are checked against the actual joins.
fn arc_arc_has_contact(
    result: &ArcArcIntersection,
    connectivity_vertices: Option<ConnectivityVertices<'_>>,
    policy: &CurveContext,
) -> Classification<bool> {
    match result {
        ArcArcIntersection::None => Classification::Decided(false),
        ArcArcIntersection::Uncertain { reason } => Classification::Uncertain(*reason),
        ArcArcIntersection::Point(hit) => {
            contact_is_non_connectivity(&hit.point, connectivity_vertices, policy)
        }
        ArcArcIntersection::TwoPoints { first, second } => either_contact_is_non_connectivity(
            contact_is_non_connectivity(&first.point, connectivity_vertices, policy),
            contact_is_non_connectivity(&second.point, connectivity_vertices, policy),
        ),
        ArcArcIntersection::Overlap { .. }
        | ArcArcIntersection::OverlapAndPoint { .. }
        | ArcArcIntersection::TwoOverlaps(_) => Classification::Decided(true),
    }
}

/// A hit away from all declared joins counts. A join exempts only a single visit.
fn contact_is_non_connectivity(
    point: &Point2,
    connectivity_vertices: Option<ConnectivityVertices<'_>>,
    policy: &CurveContext,
) -> Classification<bool> {
    let Some(connectivity_vertices) = connectivity_vertices else {
        return Classification::Decided(true);
    };

    let mut uncertainty = None;
    for connectivity_point in [
        Some(connectivity_vertices.first),
        connectivity_vertices.second,
    ]
    .into_iter()
    .flatten()
    {
        match point_matches_connectivity(point, connectivity_point, policy) {
            Classification::Decided(true) => {
                return join_is_revisited(connectivity_vertices.incident, policy);
            }
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => uncertainty = Some(reason),
        }
    }
    uncertainty.map_or(Classification::Decided(true), Classification::Uncertain)
}

/// Decide zero squared distance first. Only edge preview may then use its active
/// tolerance and finite lossy distance to resolve the comparison.
fn point_matches_connectivity(
    point: &Point2,
    connectivity_point: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    let distance = point.distance_squared(connectivity_point);
    match is_zero(&distance, policy) {
        Some(equal) => return Classification::Decided(equal),
        None if !policy.is_edge_preview() => {
            return Classification::Uncertain(UncertaintyReason::RealSign);
        }
        None => {}
    }

    if let (Some(distance), Some(tolerance)) =
        (distance.to_f64_lossy(), crate::policy::preview_tolerance())
    {
        let tolerance = tolerance.absolute.max(tolerance.relative);
        if distance.is_finite() {
            return Classification::Decided(distance <= tolerance * tolerance);
        }
    }

    Classification::Uncertain(UncertaintyReason::RealSign)
}

/// Combine two hit classifications. A proved extra contact settles the result even
/// when the other hit cannot be distinguished from a junction.
fn either_contact_is_non_connectivity(
    first: Classification<bool>,
    second: Classification<bool>,
) -> Classification<bool> {
    match (first, second) {
        (Classification::Decided(true), _) | (_, Classification::Decided(true)) => {
            Classification::Decided(true)
        }
        (Classification::Decided(false), Classification::Decided(false)) => {
            Classification::Decided(false)
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            Classification::Uncertain(reason)
        }
    }
}

/// Regression witnesses for undecided point comparisons and cyclic adjacency.
#[cfg(test)]
mod tests {
    use super::either_contact_is_non_connectivity;
    use crate::{
        CircularArc2, Classification, Contour2, CurveContext, Point2, Segment2, UncertaintyReason,
    };
    use hyperreal::Real;

    /// Construct an exact Cartesian point for the unit-circle fixture.
    fn point(x: i8, y: i8) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// An undecided hit stays undecided unless the other hit proves contact.
    #[test]
    fn unresolved_connectivity_is_not_relabelled_as_a_decided_contact() {
        assert_eq!(
            either_contact_is_non_connectivity(
                Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided(false),
            ),
            Classification::Uncertain(UncertaintyReason::RealSign),
        );
        assert_eq!(
            either_contact_is_non_connectivity(
                Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided(true),
            ),
            Classification::Decided(true),
        );
    }

    /// Complementary semicircles meet at both legal junctions of their closed contour.
    #[test]
    fn two_segment_closed_contour_accepts_both_connectivity_vertices() {
        let right = point(1, 0);
        let left = point(-1, 0);
        let center = point(0, 0);
        let contour = Contour2::try_new(vec![
            Segment2::Arc(
                CircularArc2::try_from_center(right.clone(), left.clone(), center.clone(), false)
                    .unwrap(),
            ),
            Segment2::Arc(CircularArc2::try_from_center(left, right, center, false).unwrap()),
        ])
        .unwrap();

        assert_eq!(
            contour
                .has_self_contacts_with_policy(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(false),
        );
    }
    /// Distinct junctions on a chord cannot certify an unchecked arc's radius.
    #[test]
    fn two_edge_contact_requires_both_endpoints_on_the_stored_circle() {
        let a = point(1, 0);
        let b = point(-1, 0);
        let arc = CircularArc2::new_unchecked_with_radius(
            a.clone(),
            b.clone(),
            point(0, 0),
            Real::from(4_i8),
            false,
            None,
        )
        .unwrap();
        let ring = Contour2::try_new(vec![
            Segment2::Arc(arc),
            Segment2::Line(crate::LineSeg2::try_new(b, a).unwrap()),
        ])
        .unwrap();
        assert_eq!(
            ring.has_self_contacts_with_policy(&CurveContext::STRICT),
            Err(crate::CurveError::RadiusMismatch)
        );
    }
}

/// A partial bound table may prune known disjoint pairs. Missing suffix
/// entries cannot rule out the crossing of the first and third edges.
#[test]
fn self_scan_keeps_unknown_suffix() {
    let ring = Contour2::from_bulge_vertices(&[(0, 0), (4, 4), (0, 4), (4, 0)].map(|(x, y)| {
        crate::BulgeVertex2::new(Point2::from_values(x, y), hyperreal::Real::zero())
    }))
    .unwrap();
    let segments = ring.segments();
    let bounds = crate::test_support::decided(segment_query_bounds(segments));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for len in 0..=segments.len() {
            assert_eq!(
                segments_have_self_contacts_with_cached_aabbs(
                    segments,
                    &bounds[..len],
                    true,
                    &policy
                ),
                Ok(Classification::Decided(true))
            );
        }
    }
}

/// Cancellation while reserving the x order must stop before allocating
/// the rank and overlap rows even when all horizontal intervals overlap.
#[test]
fn self_scan_cancels_before_rank_rows() {
    use crate::storage::interrupt_workspace_for;
    use crate::{CancellationToken, WorkBudget, WorkKind};
    /// Use a distinctive layout for each horizontal index row.
    const COUNT: usize = 257;
    let boxes = vec![Some(Aabb2::from_point(pt!(0, 0))); COUNT];
    let token = CancellationToken::new();
    let report = crate::evaluate_with_cancellable_budget(
        crate::PredicatePolicy::STRICT,
        WorkBudget::UNLIMITED,
        &token,
        || {
            let rows = crate::bezier_offset::matching_rows::<usize>(COUNT, || {
                let result =
                    interrupt_workspace_for::<usize, _>(COUNT, 0, Some(token.clone()), || {
                        self_contact_x_overlap_schedule(&boxes)
                    });
                assert!(matches!(
                    result,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(rows, 1);
        },
    );
    assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    let schedule = crate::test_support::decided(self_contact_x_overlap_schedule(&boxes)).unwrap();
    assert!(schedule.overlaps(COUNT - 1, 0));
}
