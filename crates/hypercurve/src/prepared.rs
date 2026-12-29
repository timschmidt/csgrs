//! Retained borrowed query structures for repeated topology classification.
//!
//! Each query borrows its source geometry and owns the predicate inputs, boxes
//! and optional indices used to classify multiple points. Decided box misses
//! eliminate candidates. Remaining candidates enter the line or arc predicates
//! under the caller's policy.

use std::cmp::Ordering;

use crate::bbox::{
    Aabb2, aabb_decided_misses_point, aabb_decided_strictly_right_of_point, segment_query_bounds,
};
use crate::events::SegmentAabbXIndex;
use crate::facts::{CurveStringFacts, RegionFacts};
use crate::policy::decided_after_work;
use crate::region::LineArcRegion2;
use crate::storage::workspace;
use crate::{
    CircularArc2, Classification, Contour2, ContourPointLocation, CurveContext, CurveString2,
    FillRule, LineSeg2, LineSide, Point2, RegionPointLocation, Segment2, UncertaintyReason,
};

/// Retained point-line classifier for a fixed [`LineSeg2`].
///
/// Retains both directed endpoints and their orientation descriptor. A side
/// query concerns the infinite supporting line. Finite segment membership
/// also needs the endpoint interval.
#[derive(Clone, Debug)]
pub(crate) struct PreparedLineSeg2<'a> {
    /// Source of segment bounds and edge-preview classification.
    line: &'a LineSeg2,
    /// Exact start coordinates in predicate storage.
    predicate_start: hyperlimit::Point2,
    /// Exact end coordinates in predicate storage.
    predicate_end: hyperlimit::Point2,
    /// Orientation descriptor for the directed supporting line.
    predicate_orientation: hyperlimit::Line2Orientation,
}

impl PartialEq for PreparedLineSeg2<'_> {
    /// Compare the source geometry and predicate coordinates. The orientation is derived from those coordinates.
    fn eq(&self, other: &Self) -> bool {
        if self.line != other.line {
            return false;
        }
        {
            self.predicate_start == other.predicate_start
                && self.predicate_end == other.predicate_end
        }
    }
}

impl<'a> PreparedLineSeg2<'a> {
    /// Store the fixed endpoint coordinates and their Hyperlimit orientation descriptor.
    pub fn from_line_segment(line: &'a LineSeg2) -> Self {
        {
            let predicate_start = predicate_point(line.start());
            let predicate_end = predicate_point(line.end());
            let predicate_orientation =
                hyperlimit::line2_orientation(&predicate_start, &predicate_end);
            Self {
                line,
                predicate_start,
                predicate_end,
                predicate_orientation,
            }
        }
    }

    /// Returns the borrowed source line segment.
    pub const fn line_segment(&self) -> &'a LineSeg2 {
        self.line
    }

    /// Classifies a point relative to this segment's oriented supporting line.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<LineSide> {
        if !policy.is_edge_preview() {
            // Reuse the fixed endpoint conversion and orientation evidence, then let
            // hyperlimit select the exact determinant schedule. This is the
            // certified orientation predicate at the curve-object
            // boundary, with the exactness model's exact/approximate split preserved by
            // keeping EdgePreview outside the certified path.
            let query = predicate_point(point);
            return classify_oriented_line(
                &self.predicate_start,
                &self.predicate_end,
                &self.predicate_orientation,
                &query,
                policy,
            );
        }

        self.line.classify_point_with_policy(point, policy)
    }
}

/// Retained sweep and circle classifier for a fixed [`CircularArc2`].
///
/// Retains the center and both directed radial lines. Angular membership uses
/// their sides and the selected sweep. Finite membership also requires circle
/// incidence, which a stored, certified endpoint can supply directly.
#[derive(Clone, Debug)]
pub(crate) struct PreparedCircularArc2<'a> {
    /// Source of the selected sweep, stored radius and endpoint certificates.
    arc: &'a CircularArc2,
    /// Common origin of the two radial orientation tests.
    predicate_center: hyperlimit::Point2,
    /// Exact start used by the first radial predicate.
    predicate_start: hyperlimit::Point2,
    /// Exact end used by the second radial predicate.
    predicate_end: hyperlimit::Point2,
    /// Orientation descriptor from the center to the start.
    center_start_orientation: hyperlimit::Line2Orientation,
    /// Orientation descriptor from the center to the end.
    center_end_orientation: hyperlimit::Line2Orientation,
}

impl PartialEq for PreparedCircularArc2<'_> {
    /// Compare the source arc and all three predicate points defining its radial lines.
    fn eq(&self, other: &Self) -> bool {
        if self.arc != other.arc {
            return false;
        }
        {
            self.predicate_center == other.predicate_center
                && self.predicate_start == other.predicate_start
                && self.predicate_end == other.predicate_end
        }
    }
}

impl<'a> PreparedCircularArc2<'a> {
    /// Cache both directed center-to-endpoint lines without deciding the radius or sweep.
    pub fn from_circular_arc(arc: &'a CircularArc2) -> Self {
        {
            let predicate_center = predicate_point(arc.center());
            let predicate_start = predicate_point(arc.start());
            let predicate_end = predicate_point(arc.end());
            let center_start_orientation =
                hyperlimit::line2_orientation(&predicate_center, &predicate_start);
            let center_end_orientation =
                hyperlimit::line2_orientation(&predicate_center, &predicate_end);
            Self {
                arc,
                predicate_center,
                predicate_start,
                predicate_end,
                center_start_orientation,
                center_end_orientation,
            }
        }
    }

    /// Returns the borrowed source arc.
    pub const fn circular_arc(&self) -> &'a CircularArc2 {
        self.arc
    }

    /// Test the inclusive angular sweep. The caller handles radial incidence separately.
    pub fn contains_sweep_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if !policy.is_edge_preview() {
            if point == self.arc.start() || point == self.arc.end() {
                return Classification::Decided(true);
            }
            let sweep_kind = match crate::arc_bezier::classify_sweep_with_policy(self.arc, policy) {
                Ok(Classification::Decided(kind)) => kind,
                Ok(Classification::Uncertain(reason)) => {
                    return Classification::Uncertain(reason);
                }
                Err(crate::ExactCurveError::Blocked(blocker)) => {
                    return Classification::Uncertain(blocker.reason());
                }
                Err(crate::ExactCurveError::Invalid { .. }) => {
                    return Classification::Uncertain(UncertaintyReason::Predicate);
                }
            };
            let query = predicate_point(point);
            return self
                .arc
                .classify_sweep_sides(sweep_kind, policy, |at_start| {
                    let (endpoint, orientation) = if at_start {
                        (&self.predicate_start, &self.center_start_orientation)
                    } else {
                        (&self.predicate_end, &self.center_end_orientation)
                    };
                    classify_oriented_line(
                        &self.predicate_center,
                        endpoint,
                        orientation,
                        &query,
                        policy,
                    )
                });
        }

        self.arc.contains_sweep_point_with_policy(point, policy)
    }

    /// Classifies whether a point lies on this finite circular arc.
    pub fn contains_point(&self, point: &Point2, policy: &CurveContext) -> Classification<bool> {
        // Retained endpoint identity can decide incidence even when an
        // independently evaluated radial equation would consume a terminal.
        if self.arc.endpoints_on_stored_circle_are_certified()
            && (point == self.arc.start() || point == self.arc.end())
        {
            return Classification::Decided(true);
        }
        let radius_delta = point.distance_squared(self.arc.center()) - self.arc.radius_squared();
        match crate::classify::is_zero(&radius_delta, policy) {
            Some(false) => Classification::Decided(false),
            Some(true) => self.contains_sweep_point(point, policy),
            None => Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }
}

/// Retained exact-predicate handle for a native segment.
///
/// This enum mirrors [`Segment2`] at the query-object layer. It gives curve
/// strings and contours a place to retain per-segment line/arc predicate
/// handles discovered during query construction, while keeping segment topology owned
/// by `hypercurve` and scalar/predicate decisions owned by `hyperlimit`.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub(crate) enum PreparedSegment2<'a> {
    /// Retained source segment and supporting-line predicate.
    Line(
        /// Borrowed line and its reusable orientation data.
        PreparedLineSeg2<'a>,
    ),
    /// Retained circle support and the two radial predicates.
    Arc(
        /// Borrowed arc and its reusable radial data.
        PreparedCircularArc2<'a>,
    ),
}

impl<'a> PreparedSegment2<'a> {
    /// Builds a borrowed query for a segment handle.
    pub fn from_segment(segment: &'a Segment2) -> Self {
        match segment {
            Segment2::Line(line) => Self::Line(PreparedLineSeg2::from_line_segment(line)),
            Segment2::Arc(arc) => Self::Arc(PreparedCircularArc2::from_circular_arc(arc)),
        }
    }

    /// Classifies whether a point lies on this finite query segment.
    pub fn contains_point(&self, point: &Point2, policy: &CurveContext) -> Classification<bool> {
        match self {
            Self::Line(line) => {
                let side = decided!(line.classify_point(point, policy));
                line.line_segment()
                    .contains_point_with_classified_side(point, side, policy)
            }
            Self::Arc(arc) => arc.contains_point(point, policy),
        }
    }
}

/// Collect all segment bounds before forming the union. Count later
/// bounds even if an earlier geometric decline prevents a complete box.
/// Refused workspace or work blocks publication of the entire summary.
pub(crate) fn curve_string_facts(curve: &CurveString2) -> Classification<CurveStringFacts> {
    let boxes = decided!(segment_query_bounds(curve.segments()));
    let bounds = decided!(union_all_decided_boxes(boxes.iter().map(Option::as_ref)));
    decided_after_work(crate::facts::segment_slice_facts(
        curve.segments(),
        boxes.iter().flatten().count(),
        bounds.is_some(),
    ))
}

/// Form each contour box from its segment row before combining contours.
/// Keep at most one segment row alongside the contour row. An unavailable
/// geometric bound disables the union. Resource failure drops both rows.
pub(crate) fn region_facts(region: &LineArcRegion2) -> Classification<RegionFacts> {
    decided!(decided_after_work(()));
    let count = region.material_contours().len() + region.hole_contours().len();
    let mut contours = decided!(workspace(count));
    for contour in region.contours() {
        let boxes = decided!(segment_query_bounds(contour.segments()));
        contours.push(decided!(union_all_decided_boxes(
            boxes.iter().map(Option::as_ref)
        )));
    }
    let bounds = decided!(union_all_decided_boxes(contours.iter().map(Option::as_ref)));
    decided_after_work(crate::facts::region_facts(region, bounds.is_some()))
}

/// A borrowed contour with cached contour and segment bounding boxes.
///
/// For a point query the whole-contour box can reject an exterior point.
/// The boundary pass checks candidate segments first. For the remaining
/// points, line/arc ray crossings determine nonzero or even-odd fill.
/// Larger contours can retain an x-interval index for boundary candidates,
/// and all-line contours can retain three coordinate orders for winding.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ContourQuery2<'a> {
    /// Borrowed segment order and fill rule used for every query.
    contour: &'a Contour2,
    /// Predicate handles in source segment order.
    prepared_segments: Vec<PreparedSegment2<'a>>,
    /// Conservative per-segment boxes with missing entries retained in place.
    segment_boxes: Vec<Option<Aabb2>>,
    /// Optional interval index for retrieving possible boundary segments.
    segment_x_index: Option<SegmentAabbXIndex>,
    /// Shared right-edge order for line ranks and the general winding fallback.
    winding_segment_indices_by_max_x: Option<Vec<usize>>,
    /// Optional half-open ray filter for all-line contours.
    line_winding_index: Option<PreparedLineWindingIndex>,
    /// Complete segment-box union when every bound and union was decided.
    contour_box: Option<Aabb2>,
}

#[derive(Clone, Debug, PartialEq)]
/// Height orders, ranks and directions for the half-open ray test.
/// Maximum x ranks invert the order held by the enclosing contour.
struct PreparedLineWindingIndex {
    /// Segment ordinals in nondecreasing minimum y order.
    segment_indices_by_min_y: Vec<usize>,
    /// Segment ordinals in nondecreasing maximum y order.
    segment_indices_by_max_y: Vec<usize>,
    /// Position of each source segment in maximum x order.
    max_x_ranks: Vec<usize>,
    /// Position of each source segment in minimum y order.
    min_y_ranks: Vec<usize>,
    /// Position of each source segment in maximum y order.
    max_y_ranks: Vec<usize>,
    /// Traversal direction in y per source segment, +1 upward, −1 downward, zero horizontal.
    directions: Vec<i8>,
}

impl<'a> ContourQuery2<'a> {
    /// Cache segment predicates and available bounds, preparing indices where the
    /// size, segment families and available coordinate orders permit them.
    /// Missing geometric bounds disable pruning. Refused storage or shared
    /// work prevents publication of the query. Polling between segments
    /// does not interrupt an individual predicate, allocation or slice sort.
    pub fn from_contour(contour: &'a Contour2, policy: &CurveContext) -> Classification<Self> {
        let segment_boxes = decided!(segment_query_bounds(contour.segments()));
        let segment_x_index = if segment_boxes.len() >= 128
            && let Some(mut index) = decided!(SegmentAabbXIndex::try_new(
                &segment_boxes,
                segment_boxes.len(),
                policy
            ))
            && decided!(index.prepare_interval_queries(&segment_boxes, policy))
        {
            Some(index)
        } else {
            None
        };
        let winding_segment_indices_by_max_x =
            decided!(segment_indices_sorted_by_max_x(&segment_boxes, policy));
        let line_winding_index = decided!(prepared_line_winding_index(
            contour.segments(),
            &segment_boxes,
            winding_segment_indices_by_max_x.as_deref(),
            policy,
        ));
        let contour_box = decided!(union_all_decided_boxes(
            segment_boxes.iter().map(Option::as_ref)
        ));
        let mut prepared_segments = decided!(workspace(contour.len()));
        for segment in contour.segments() {
            decided!(crate::policy::poll_work());
            prepared_segments.push(PreparedSegment2::from_segment(segment));
        }

        crate::policy::decided_after_work(Self {
            contour,
            prepared_segments,
            segment_boxes,
            segment_x_index,
            winding_segment_indices_by_max_x,
            line_winding_index,
            contour_box,
        })
    }

    /// Returns the cached whole-contour box when every segment box was decided.
    pub const fn contour_box(&self) -> Option<&Aabb2> {
        self.contour_box.as_ref()
    }

    /// Exclude a box miss, then test boundary incidence before winding.
    /// Candidate and crossing scans poll shared work even on misses.
    /// A refused candidate buffer blocks this point and leaves the index
    /// available for a later query.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<ContourPointLocation> {
        crate::policy::classify_with_work(|| {
            if self
                .contour_box
                .as_ref()
                .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
            {
                return Classification::Decided(ContourPointLocation::Outside);
            }

            match prepared_point_on_contour_boundary(self, point, policy) {
                Classification::Decided(true) => {
                    return Classification::Decided(ContourPointLocation::Boundary);
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }

            let winding = decided!(prepared_contour_winding_number_unchecked(
                self, point, policy
            ));
            let inside = match self.contour.fill_rule() {
                FillRule::NonZero => winding != 0,
                FillRule::EvenOdd => winding.rem_euclid(2) != 0,
            };
            Classification::Decided(if inside {
                ContourPointLocation::Inside
            } else {
                ContourPointLocation::Outside
            })
        })
    }
}

/// Cached contour and region bounds borrowing the native contour slices.
///
/// Each contour keeps its role and its own boundary and winding predicates.
/// A point outside the combined box has depth zero. An undecided geometric
/// bound permits a scan. A resource refusal blocks preparation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RegionQuery2<'a> {
    /// Queries contributing positive depth for material interiors.
    material_prepared_contours: Vec<ContourQuery2<'a>>,
    /// Queries contributing negative depth for hole interiors.
    hole_prepared_contours: Vec<ContourQuery2<'a>>,
    /// Union available only if all required contour boxes and their union were decided.
    region_box: Option<Aabb2>,
}

impl<'a> RegionQuery2<'a> {
    /// Prepare every contour in role order and combine available boxes into a region bound.
    /// A refusal in either role or in the combined bound discards the entire prefix.
    pub fn from_region(region: &'a LineArcRegion2, policy: &CurveContext) -> Classification<Self> {
        let prepare = |contours: &'a [Contour2]| {
            let mut result = decided!(workspace(contours.len()));
            for contour in contours {
                result.push(decided!(ContourQuery2::from_contour(contour, policy)));
            }
            Classification::Decided(result)
        };
        let material_prepared_contours = decided!(prepare(region.material_contours()));
        let hole_prepared_contours = decided!(prepare(region.hole_contours()));
        let region_box = decided!(union_all_decided_boxes(
            material_prepared_contours
                .iter()
                .chain(hole_prepared_contours.iter())
                .map(ContourQuery2::contour_box),
        ));
        crate::policy::decided_after_work(Self {
            material_prepared_contours,
            hole_prepared_contours,
            region_box,
        })
    }

    /// Map positive depth to Inside and a boundary stop to Boundary, preserving other blockers.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<RegionPointLocation> {
        let depth = match self.signed_depth(point, policy) {
            Classification::Decided(depth) => depth,
            Classification::Uncertain(UncertaintyReason::Boundary) => {
                return Classification::Decided(RegionPointLocation::Boundary);
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };

        Classification::Decided(if depth > 0 {
            RegionPointLocation::Inside
        } else {
            RegionPointLocation::Outside
        })
    }

    /// Returns signed containment depth for a non-boundary point.
    ///
    /// Add one per containing material contour, then subtract one per containing hole.
    /// The two addressable contour slices bound the signed count. A boundary hit
    /// returns `Uncertain(Boundary)`. Other unresolved predicates retain their reason.
    pub fn signed_depth(&self, point: &Point2, policy: &CurveContext) -> Classification<isize> {
        crate::policy::classify_with_work(|| {
            if self
                .region_box
                .as_ref()
                .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
            {
                return Classification::Decided(0);
            }

            let mut depth = 0;
            match accumulate_depth(
                &mut depth,
                &self.material_prepared_contours,
                point,
                1,
                policy,
            ) {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
            match accumulate_depth(&mut depth, &self.hole_prepared_contours, point, -1, policy) {
                Classification::Decided(()) => Classification::Decided(depth),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        })
    }
}

/// Use a point-box overlap query when indexed, then restore source order for boundary decisions.
fn prepared_point_on_contour_boundary(
    contour: &ContourQuery2<'_>,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    if let Some(index) = contour.segment_x_index.as_ref() {
        let mut candidates = decided!(index.collect_overlapping(
            &contour.segment_boxes,
            &Aabb2::from_point(point.clone()),
            policy,
        ));
        candidates.sort_unstable();
        return prepared_point_on_contour_boundary_candidates(
            contour,
            candidates.into_iter(),
            point,
            policy,
        );
    }
    prepared_point_on_contour_boundary_candidates(
        contour,
        0..contour.prepared_segments.len(),
        point,
        policy,
    )
}

/// Stop on resource refusal. Otherwise a hit takes precedence over earlier
/// geometric uncertainty, whose first reason survives if no segment hits.
fn prepared_point_on_contour_boundary_candidates(
    contour: &ContourQuery2<'_>,
    candidates: impl Iterator<Item = usize>,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    let mut blocker = None;
    for index in candidates {
        decided!(crate::policy::poll_work());
        let segment = &contour.prepared_segments[index];
        if contour
            .segment_boxes
            .get(index)
            .and_then(Option::as_ref)
            .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
        {
            continue;
        }
        match segment.contains_point(point, policy) {
            Classification::Decided(true) => return Classification::Decided(true),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => {
                if reason.is_resource_failure() {
                    return Classification::Uncertain(reason);
                }
                blocker.get_or_insert(reason);
            }
        }
    }
    match blocker {
        Some(reason) => Classification::Uncertain(reason),
        None => Classification::Decided(false),
    }
}

/// After boundary exclusion, select crossings by line ranks, a max-x suffix or a full scan.
fn prepared_contour_winding_number_unchecked(
    contour: &ContourQuery2<'_>,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<i64> {
    if let Some(index) = contour.line_winding_index.as_ref()
        && let Some(cuts) = line_winding_candidate_cuts(contour, index, point, policy)
    {
        return accumulate_indexed_line_winding(contour, index, cuts, point, policy);
    }

    if let Some(candidate_indices) = sorted_winding_candidate_indices(contour, point, policy) {
        return accumulate_prepared_contour_winding(
            contour,
            candidate_indices.iter().copied(),
            false,
            point,
            policy,
        );
    }

    accumulate_prepared_contour_winding(
        contour,
        0..contour.prepared_segments.len(),
        true,
        point,
        policy,
    )
}

/// Sum signed contributions. Only an unsorted scan still needs to
/// test the right bound per segment. Poll before that test so even a
/// run of rejected segments can be interrupted. A geometrically
/// unresolved crossing yields Ordering.
fn accumulate_prepared_contour_winding(
    contour: &ContourQuery2<'_>,
    segment_indices: impl Iterator<Item = usize>,
    check_max_x: bool,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<i64> {
    let mut winding = 0;
    for index in segment_indices {
        decided!(crate::policy::poll_work());
        let segment_box = contour.segment_boxes[index].as_ref();
        if check_max_x
            && segment_box.is_some_and(|bbox| {
                matches!(
                    crate::classify::compare_reals(bbox.max_x(), point.x(), policy),
                    Some(Ordering::Less)
                )
            })
        {
            continue;
        }
        let segment = &contour.prepared_segments[index];
        let delta = match segment {
            PreparedSegment2::Line(line) => prepared_line_winding(line, segment_box, point, policy),
            PreparedSegment2::Arc(arc) => Some(decided!(crate::contour::process_arc_winding(
                arc.circular_arc(),
                point,
                policy
            ))),
        };
        let Some(delta) = delta else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        winding += i64::from(delta);
    }
    decided_after_work(winding)
}

/// Prepare the right-edge ordering outside edge preview when every comparison succeeds.
fn segment_indices_sorted_by_max_x(
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> Classification<Option<Vec<usize>>> {
    if policy.is_edge_preview() {
        return decided_after_work(None);
    }
    segment_indices_sorted_by_box_coordinate(segment_boxes, policy, Aabb2::max_x)
}

/// Borrow the right-edge order and build both height orders, inverse
/// ranks and line directions. Small, mixed, preview or
/// unordered inputs permit a scan. Denied work or storage
/// discards the entire index and stops preparation.
fn prepared_line_winding_index(
    segments: &[Segment2],
    segment_boxes: &[Option<Aabb2>],
    segment_indices_by_max_x: Option<&[usize]>,
    policy: &CurveContext,
) -> Classification<Option<PreparedLineWindingIndex>> {
    /// Minimum segment count for preparing the extra two y orders and direction cache.
    const MIN_INDEXED_LINE_SEGMENTS: usize = 8;
    if segments.len() < MIN_INDEXED_LINE_SEGMENTS || policy.is_edge_preview() {
        return decided_after_work(None);
    }
    let Some(max_x) = segment_indices_by_max_x else {
        return decided_after_work(None);
    };
    let Some(segment_indices_by_min_y) = decided!(segment_indices_sorted_by_box_coordinate(
        segment_boxes,
        policy,
        Aabb2::min_y
    )) else {
        return decided_after_work(None);
    };
    let Some(segment_indices_by_max_y) = decided!(segment_indices_sorted_by_box_coordinate(
        segment_boxes,
        policy,
        Aabb2::max_y
    )) else {
        return decided_after_work(None);
    };
    let mut directions = decided!(workspace(segments.len()));
    for segment in segments {
        decided!(crate::policy::poll_work());
        let Segment2::Line(line) = segment else {
            return decided_after_work(None);
        };
        directions.push(
            match crate::classify::compare_reals(line.start().y(), line.end().y(), policy) {
                Some(Ordering::Less) => 1,
                Some(Ordering::Equal) => 0,
                Some(Ordering::Greater) => -1,
                None => return decided_after_work(None),
            },
        );
    }

    decided_after_work(Some(PreparedLineWindingIndex {
        max_x_ranks: decided!(sorted_segment_ranks(max_x)),
        min_y_ranks: decided!(sorted_segment_ranks(&segment_indices_by_min_y)),
        max_y_ranks: decided!(sorted_segment_ranks(&segment_indices_by_max_y)),
        segment_indices_by_min_y,
        segment_indices_by_max_y,
        directions,
    }))
}

/// Sort ordinals only with complete boxes and certified order. A refused
/// permutation or preview table blocks preparation before scan fallback.
fn segment_indices_sorted_by_box_coordinate(
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
    coordinate: crate::events::BoxCoordinate,
) -> Classification<Option<Vec<usize>>> {
    if segment_boxes.iter().any(Option::is_none) {
        return decided_after_work(None);
    }
    let mut indices = decided!(workspace(segment_boxes.len()));
    decided!(crate::policy::poll_work());
    indices.extend(0..segment_boxes.len());
    crate::events::sort_segment_indices_by_certified_box_coordinate(
        &mut indices,
        segment_boxes,
        segment_boxes.len(),
        policy,
        coordinate,
    )
    .map(|ordered| ordered.then_some(indices))
}

/// Reserve and invert a dense permutation for constant-time rank lookup.
fn sorted_segment_ranks(indices: &[usize]) -> Classification<Vec<usize>> {
    let mut ranks = decided!(workspace(indices.len()));
    decided!(crate::policy::poll_work());
    ranks.resize(indices.len(), 0);
    for (rank, segment_index) in indices.iter().copied().enumerate() {
        if rank.is_multiple_of(64) {
            decided!(crate::policy::poll_work());
        }
        ranks[segment_index] = rank;
    }
    decided_after_work(ranks)
}

/// Select max x ≥ query x, min y ≤ query y and max y > query y using the three ordered partitions.
fn line_winding_candidate_cuts(
    contour: &ContourQuery2<'_>,
    index: &PreparedLineWindingIndex,
    point: &Point2,
    policy: &CurveContext,
) -> Option<(usize, usize, usize)> {
    let max_x_start = sorted_box_coordinate_partition(
        contour.winding_segment_indices_by_max_x.as_deref()?,
        &contour.segment_boxes,
        point.x(),
        policy,
        Aabb2::max_x,
        false,
    )?;
    let min_y_end = sorted_box_coordinate_partition(
        &index.segment_indices_by_min_y,
        &contour.segment_boxes,
        point.y(),
        policy,
        Aabb2::min_y,
        true,
    )?;
    let max_y_start = sorted_box_coordinate_partition(
        &index.segment_indices_by_max_y,
        &contour.segment_boxes,
        point.y(),
        policy,
        Aabb2::max_y,
        true,
    )?;
    Some((max_x_start, min_y_end, max_y_start))
}

/// Find the first coordinate outside the lower partition. Check both neighbors of a finite preview guess
/// before accepting it, otherwise binary-search under the predicate policy.
fn sorted_box_coordinate_partition(
    indices: &[usize],
    segment_boxes: &[Option<Aabb2>],
    query: &crate::Real,
    policy: &CurveContext,
    coordinate: for<'a> fn(&'a Aabb2) -> &'a crate::Real,
    include_equal_in_lower_partition: bool,
) -> Option<usize> {
    if !policy.is_edge_preview()
        && let Some(query_preview) = query.to_f64_lossy().filter(|value| value.is_finite())
    {
        let mut preview_start = 0;
        let mut preview_end = indices.len();
        let mut preview_succeeded = true;
        while preview_start < preview_end {
            let middle = preview_start + (preview_end - preview_start) / 2;
            let bbox = segment_boxes[indices[middle]].as_ref()?;
            let Some(value) = coordinate(bbox)
                .to_f64_lossy()
                .filter(|value| value.is_finite())
            else {
                preview_succeeded = false;
                break;
            };
            if value < query_preview || include_equal_in_lower_partition && value == query_preview {
                preview_start = middle + 1;
            } else {
                preview_end = middle;
            }
        }
        if preview_succeeded
            && partition_boundary_is_certified(
                indices,
                segment_boxes,
                query,
                policy,
                coordinate,
                include_equal_in_lower_partition,
                preview_start,
            )
        {
            return Some(preview_start);
        }
    }

    let mut start = 0;
    let mut end = indices.len();
    while start < end {
        let middle = start + (end - start) / 2;
        let bbox = segment_boxes[indices[middle]].as_ref()?;
        match crate::classify::compare_reals(coordinate(bbox), query, policy)? {
            Ordering::Less => start = middle + 1,
            Ordering::Equal if include_equal_in_lower_partition => start = middle + 1,
            Ordering::Equal | Ordering::Greater => end = middle,
        }
    }
    Some(start)
}

/// Check the predecessor and successor against the chosen equality rule in an already ordered sequence.
fn partition_boundary_is_certified(
    indices: &[usize],
    segment_boxes: &[Option<Aabb2>],
    query: &crate::Real,
    policy: &CurveContext,
    coordinate: for<'a> fn(&'a Aabb2) -> &'a crate::Real,
    include_equal_in_lower_partition: bool,
    partition: usize,
) -> bool {
    let lower_is_valid = partition == 0 || {
        let Some(bbox) = segment_boxes[indices[partition - 1]].as_ref() else {
            return false;
        };
        match crate::classify::compare_reals(coordinate(bbox), query, policy) {
            Some(Ordering::Less) => true,
            Some(Ordering::Equal) => include_equal_in_lower_partition,
            Some(Ordering::Greater) | None => false,
        }
    };
    let upper_is_valid = partition == indices.len() || {
        let Some(bbox) = segment_boxes[indices[partition]].as_ref() else {
            return false;
        };
        match crate::classify::compare_reals(coordinate(bbox), query, policy) {
            Some(Ordering::Greater) => true,
            Some(Ordering::Equal) => !include_equal_in_lower_partition,
            Some(Ordering::Less) | None => false,
        }
    };
    lower_is_valid && upper_is_valid
}

/// Borrow the max-x suffix that can meet the positive ray. An unresolved cut requests the scan fallback.
fn sorted_winding_candidate_indices<'a>(
    contour: &'a ContourQuery2<'_>,
    point: &Point2,
    policy: &CurveContext,
) -> Option<&'a [usize]> {
    let indices = contour.winding_segment_indices_by_max_x.as_deref()?;
    let mut start = 0;
    let mut end = indices.len();
    while start < end {
        let middle = start + (end - start) / 2;
        let bbox = contour.segment_boxes[indices[middle]].as_ref()?;
        match crate::classify::compare_reals(bbox.max_x(), point.x(), policy) {
            Some(Ordering::Less) => start = middle + 1,
            Some(Ordering::Equal | Ordering::Greater) => end = middle,
            None => return None,
        }
    }
    Some(&indices[start..])
}

/// Use half-open endpoint heights to select upward or downward crossings for an off-boundary point.
fn prepared_line_winding(
    line: &PreparedLineSeg2<'_>,
    segment_box: Option<&Aabb2>,
    point: &Point2,
    policy: &CurveContext,
) -> Option<i32> {
    let source = line.line_segment();
    let start_at_or_below = !matches!(
        crate::classify::compare_reals(source.start().y(), point.y(), policy)?,
        Ordering::Greater
    );
    let crosses_upward = start_at_or_below
        && matches!(
            crate::classify::compare_reals(source.end().y(), point.y(), policy)?,
            Ordering::Greater
        );
    if crosses_upward {
        return prepared_line_crossing_winding(line, segment_box, point, 1, policy);
    }
    if start_at_or_below {
        return Some(0);
    }

    let end_at_or_below = !matches!(
        crate::classify::compare_reals(source.end().y(), point.y(), policy)?,
        Ordering::Greater
    );
    if !end_at_or_below {
        return Some(0);
    }
    prepared_line_crossing_winding(line, segment_box, point, -1, policy)
}

/// After a y crossing, count its direction if the line meets the positive ray. A box wholly right of the query certifies that the crossing counts.
fn prepared_line_crossing_winding(
    line: &PreparedLineSeg2<'_>,
    segment_box: Option<&Aabb2>,
    point: &Point2,
    direction: i32,
    policy: &CurveContext,
) -> Option<i32> {
    // The y tests or retained interval index prove one ray crossing. If the
    // complete line box is strictly right of the query, that crossing is on
    // the positive ray and no orientation predicate is needed. Equality and
    // uncertain x order stay on the exact predicate path.
    if segment_box.is_some_and(|bbox| aabb_decided_strictly_right_of_point(bbox, point, policy)) {
        return Some(direction);
    }
    match (direction, line.classify_point(point, policy)) {
        (1, Classification::Decided(LineSide::Left))
        | (-1, Classification::Decided(LineSide::On | LineSide::Right)) => Some(direction),
        (1, Classification::Decided(LineSide::On | LineSide::Right))
        | (-1, Classification::Decided(LineSide::Left)) => Some(0),
        (_, Classification::Uncertain(_)) => None,
        _ => None,
    }
}

/// Intersect three rank intervals in source order. Poll every 64
/// ranks even if the intervals exclude every line, and before each
/// crossing predicate. Horizontal lines cannot contribute.
fn accumulate_indexed_line_winding(
    contour: &ContourQuery2<'_>,
    index: &PreparedLineWindingIndex,
    (max_x_start, min_y_end, max_y_start): (usize, usize, usize),
    point: &Point2,
    policy: &CurveContext,
) -> Classification<i64> {
    let mut winding = 0;
    for segment_index in 0..index.directions.len() {
        if segment_index.is_multiple_of(64) {
            decided!(crate::policy::poll_work());
        }
        if index.max_x_ranks[segment_index] < max_x_start
            || index.min_y_ranks[segment_index] >= min_y_end
            || index.max_y_ranks[segment_index] < max_y_start
        {
            continue;
        }
        let PreparedSegment2::Line(line) = &contour.prepared_segments[segment_index] else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let direction = i32::from(index.directions[segment_index]);
        if direction == 0 {
            continue;
        }
        decided!(crate::policy::poll_work());
        let Some(delta) = prepared_line_crossing_winding(
            line,
            contour.segment_boxes[segment_index].as_ref(),
            point,
            direction,
            policy,
        ) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        winding += i64::from(delta);
    }
    decided_after_work(winding)
}

/// Clone the exact coordinates into the predicate kernel’s planar point.
fn predicate_point(point: &Point2) -> hyperlimit::Point2 {
    hyperlimit::Point2::new(point.x().clone(), point.y().clone())
}

/// Submit the directed line and its cached orientation to the policy and translate a decided side.
fn classify_oriented_line(
    from: &hyperlimit::Point2,
    to: &hyperlimit::Point2,
    orientation: &hyperlimit::Line2Orientation,
    point: &hyperlimit::Point2,
    policy: &CurveContext,
) -> Classification<LineSide> {
    match policy.consume_predicate(hyperlimit::classify_point_line_with_orientation(
        from,
        to,
        point,
        orientation,
        policy.predicate_policy(),
    )) {
        Some(value) => Classification::Decided(line_side_from_hyperlimit(value)),
        None => Classification::Uncertain(UncertaintyReason::Predicate),
    }
}

/// Preserve left, on-line and right classifications across the kernel boundary.
const fn line_side_from_hyperlimit(side: hyperlimit::LineSide) -> LineSide {
    match side {
        hyperlimit::LineSide::Left => LineSide::Left,
        hyperlimit::LineSide::Right => LineSide::Right,
        hyperlimit::LineSide::On => LineSide::On,
    }
}

/// Enclose a nonempty sequence. Missing bounds and ordinary geometric
/// declines disable this filter. Resource failures discard the partial union.
fn union_all_decided_boxes<'a>(
    mut boxes: impl Iterator<Item = Option<&'a Aabb2>>,
) -> Classification<Option<Aabb2>> {
    let Some(Some(first)) = boxes.next() else {
        return crate::policy::decided_after_work(None);
    };
    let mut merged = first.clone();
    for bbox in boxes {
        let Some(bbox) = bbox else {
            return crate::policy::decided_after_work(None);
        };
        let Some(next) = decided!(crate::policy::optional_predicate(merged.union(bbox))) else {
            return Classification::Decided(None);
        };
        merged = next;
    }
    crate::policy::decided_after_work(Some(merged))
}

/// Apply a role sign of +1 or −1 to each containing contour. Stop at the first boundary or unresolved classification.
fn accumulate_depth(
    depth: &mut isize,
    contours: &[ContourQuery2<'_>],
    point: &Point2,
    sign: isize,
    policy: &CurveContext,
) -> Classification<()> {
    for contour in contours {
        decided!(crate::policy::poll_work());
        if contour
            .contour_box()
            .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
        {
            continue;
        }

        match contour.classify_point(point, policy) {
            Classification::Decided(ContourPointLocation::Inside) => *depth += sign,
            Classification::Decided(ContourPointLocation::Outside) => {}
            Classification::Decided(ContourPointLocation::Boundary) => {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
    }

    Classification::Decided(())
}

/// Depth range witnesses for targets whose contour counts can exceed 32 bits.
#[cfg(all(test, target_pointer_width = "64"))]
mod depth_tests {
    use super::*;

    /// Apply a real containing contour at each signed 32-bit limit. The seed
    /// represents the already counted prefix, avoiding billions of allocations.
    #[test]
    fn containing_contour_crosses_both_i32_depth_limits() {
        let contour = Contour2::from_real_ring(&[
            [0.into(), 0.into()],
            [4.into(), 0.into()],
            [0.into(), 4.into()],
        ])
        .unwrap();
        let point = Point2::from_values(1, 1);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let contours = [crate::test_support::decided(ContourQuery2::from_contour(
                &contour, &policy,
            ))];
            for (start, sign) in [(i32::MAX, 1), (i32::MIN, -1)] {
                let mut depth = start as _;
                assert_eq!(
                    accumulate_depth(&mut depth, &contours, &point, sign, &policy),
                    Classification::Decided(())
                );
                assert_eq!(depth as i64, i64::from(start) + sign as i64);
            }
        }
    }
}

#[cfg(test)]
mod summary_tests;

#[cfg(test)]
mod winding_tests;
