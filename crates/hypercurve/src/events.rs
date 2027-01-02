//! Normalized topology events for contour-level algorithms.
//!
//! Small event collections use a candidate-filtered pair scan. Medium contour
//! pairs scan boxes ordered by exact minimum x; dense certified pairs also use
//! retained exact coordinate ranks, while large sampled-sparse pairs augment
//! the x order with one exact subtree-maximum witness per segment. Bounding
//! boxes only remove pairs whose disjointness is decided; every remaining
//! candidate goes through the exact segment kernels.

use std::cmp::Ordering;

use hyperreal::{AffineDet2Filter, Real};

use crate::bbox::{Aabb2, aabbs_decided_disjoint, contour_query_bounds, segment_query_bounds};
use crate::classify::{
    at_unit_interval_endpoint, compare_reals, compare_reals_for_split_ordering,
    in_closed_unit_interval, is_zero, min_real, require_parameter_order,
};
use crate::intersect::{
    CertifiedLineSegmentSupportRelation,
    certified_line_segment_support_relation_with_exact_dyadic_f64_filter,
};
use crate::policy::{decided_after_work, require_projection};
use crate::storage::{push, workspace};
use crate::{
    ArcArcIntersection, Classification, Contour2, CurveContext, CurveError, CurveResult,
    IntersectionKind, LineArcIntersection, LineArcOrder, LineLineIntersection, ParamRange, Point2,
    Segment2, SegmentIntersection, SegmentKind, UncertaintyReason,
};

/// Which side of a contour-pair event to inspect.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContourOperand {
    /// First contour passed to the intersection query.
    First,
    /// Second contour passed to the intersection query.
    Second,
}

/// Predicate qualification of collected events and split decisions. Exact
/// evidence can be consumed under either policy. Preview evidence also
/// requires the original absolute and relative thresholds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct ContourEventPolicy {
    /// Whether the construction used the terminal 512-bit predicate.
    approximate: bool,
    /// Thresholds active during lossy edge-preview construction.
    preview: Option<crate::policy::PreviewTolerance>,
}

impl ContourEventPolicy {
    /// Capture the observation after the last predicate contributing to the result.
    pub(crate) fn retained(policy: &CurveContext) -> Self {
        Self {
            approximate: policy.retained_object_policy().selects_approximate_512(),
            preview: if policy.is_edge_preview() {
                crate::policy::preview_tolerance()
            } else {
                None
            },
        }
    }

    /// Require compatible preview evidence and record any inherited approximate decision.
    pub(crate) fn replay(self, policy: &CurveContext) -> Result<(), UncertaintyReason> {
        if self.preview.is_some()
            && (!policy.is_edge_preview() || self.preview != crate::policy::preview_tolerance())
        {
            return Err(UncertaintyReason::Unsupported);
        }
        if self.approximate
            && !policy.consume_certainty(crate::CurveCertainty::Approximate512Consumed)
        {
            return Err(UncertaintyReason::Unsupported);
        }
        Ok(())
    }
}

/// A normalized set of contour-pair topology events.
#[derive(Clone, Debug, Default)]
pub struct ContourIntersectionSet {
    /// Records in collector or caller-supplied order. Per-segment sorting borrows these records.
    events: Vec<ContourIntersection>,
    /// Native collectors know which ordered segment sequence owns each chart.
    pub(crate) sources: Option<[crate::contour::ContourSource; 2]>,
    /// Qualification required to consume these events in another geometric decision.
    pub(crate) policy: ContourEventPolicy,
}

impl PartialEq for ContourIntersectionSet {
    /// Compare the ordered event records independently of the collector's reusable proofs.
    fn eq(&self, other: &Self) -> bool {
        self.events == other.events
    }
}

impl ContourIntersectionSet {
    /// Keep caller-supplied records in input order. Strict local checks
    /// reject duplicates, incorrect contact labels, out-of-chart parameters,
    /// collapsed overlaps and inconsistent primitive kinds with
    /// [`CurveError::Topology`]. Either overlap range may descend.
    ///
    /// An unproved parameter relation or overlap size returns
    /// [`CurveError::Blocked`] with
    /// [`UncertaintyReason::Ordering`] or [`UncertaintyReason::RealSign`].
    /// Denied work or cancellation gives [`UncertaintyReason::BudgetExhausted`]
    /// even for empty input. A supplied uncertain event remains a diagnostic,
    /// including a recorded resource failure. It blocks ordering on the
    /// affected segments. Native collection aborts on a live resource
    /// failure before publishing any events.
    /// Validation of segment indices and incidence needs the original contours.
    pub fn new(events: Vec<ContourIntersection>) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            validate_contour_intersection_events(&events, &CurveContext::STRICT)?;
            Ok(Self {
                events,
                ..Self::default()
            })
        })
    }

    /// Finish a collector whose segment kernels already supplied normalized records.
    fn from_normalized_events(
        events: Vec<ContourIntersection>,
        first: &Contour2,
        second: &Contour2,
        policy: &CurveContext,
    ) -> Self {
        // Module-private collectors normalize each relation as it is appended;
        // public or forged event vectors still go through `new` above.
        Self {
            events,
            sources: Some([first.source_identity(), second.source_identity()]),
            policy: ContourEventPolicy::retained(policy),
        }
    }

    /// Borrow the events in collection order, or the input order for [`Self::new`].
    pub fn events(&self) -> &[ContourIntersection] {
        &self.events
    }

    /// Consume the set and return its records in order. The vector omits source
    /// identity and policy qualification. Rebuilding a set from these records
    /// requires fresh incidence checks when it is used to split a contour.
    pub fn into_events(self) -> Vec<ContourIntersection> {
        self.events
    }

    /// Returns true when no events were collected.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Returns the number of collected events.
    pub fn len(&self) -> usize {
        self.events.len()
    }

    /// Returns retained point intersection events.
    pub fn point_event_count(&self) -> usize {
        self.events
            .iter()
            .filter(|event| matches!(event, ContourIntersection::Point(_)))
            .count()
    }

    /// Returns retained overlap intersection events.
    pub fn overlap_event_count(&self) -> usize {
        self.events
            .iter()
            .filter(|event| matches!(event, ContourIntersection::Overlap(_)))
            .count()
    }

    /// Returns retained unresolved intersection events.
    pub fn uncertain_event_count(&self) -> usize {
        self.events
            .iter()
            .filter(|event| matches!(event, ContourIntersection::Uncertain(_)))
            .count()
    }

    /// Borrow the events on this operand's segment in ascending local order.
    /// An overlap sorts at its smaller parameter. Ties retain collection order.
    /// An unresolved event on this segment or an undecided parameter comparison
    /// blocks ordering. A refused insertion or result row discards the
    /// selection. A single match needs only the result slot. Work denial
    /// or cancellation blocks even an empty selection.
    pub fn sorted_events_for_segment(
        &self,
        operand: ContourOperand,
        segment_index: usize,
    ) -> crate::ExactCurveResult<Vec<&ContourIntersection>> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Arrangement,
            self.sorted_events_for_segment_with_policy(
                operand,
                segment_index,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::sorted_events_for_segment`] under an explicit predicate policy.
    pub(crate) fn sorted_events_for_segment_with_policy<'a>(
        &'a self,
        operand: ContourOperand,
        segment_index: usize,
        policy: &CurveContext,
    ) -> Classification<Vec<&'a ContourIntersection>> {
        crate::policy::classify_with_work(|| {
            if let Err(reason) = self.policy.replay(policy) {
                return Classification::Uncertain(reason);
            }
            let mut first = None;
            let mut sorted: Vec<(&ContourIntersection, Real)> = Vec::new();

            for event in self.events() {
                decided!(crate::policy::decided_after_work(()));
                if event.source_segment_index(operand) != segment_index {
                    continue;
                }

                let order_param = match event.order_param(operand, policy) {
                    Ok(order_param) => order_param,
                    Err(reason) => return Classification::Uncertain(reason),
                };

                // A lone match still needs a valid parameter, but no sorting row.
                // On the second match seed the row before comparing the two.
                if let Some(previous) = first.take() {
                    decided!(push(&mut sorted, previous));
                } else if sorted.is_empty() {
                    first = Some((event, order_param));
                    continue;
                }

                let Some(insert_at) = insertion_index(&sorted, &order_param, policy) else {
                    return Classification::Uncertain(UncertaintyReason::Ordering);
                };
                // Sorted local events are the contour-level analogue of the event
                // ordering used by sweep-line clipping algorithms. We keep the
                // order proof explicit because a wrong tie-breaker here can create
                // branch vertices in the downstream boundary graph.
                decided!(crate::storage::reserve_for_append(&mut sorted, 1));
                sorted.insert(insert_at, (event, order_param));
            }

            if let Some((event, _)) = first {
                return crate::storage::singleton(event);
            }
            let mut events = decided!(workspace(sorted.len()));
            events.extend(sorted.into_iter().map(|(event, _)| event));
            Classification::Decided(events)
        })
    }
}

/// Check each record locally and reject any equal later record. An empty
/// collection succeeds. The duplicate scan takes at most quadratic comparisons.
fn validate_contour_intersection_events(
    events: &[ContourIntersection],
    policy: &CurveContext,
) -> CurveResult<()> {
    for (left_index, left) in events.iter().enumerate() {
        crate::policy::check_curve_work()?;
        validate_contour_intersection_event(left, policy)?;
        if events[left_index + 1..].iter().any(|right| right == left) {
            return Err(CurveError::Topology(
                "contour intersection set must not contain duplicate events".into(),
            ));
        }
    }
    Ok(())
}

/// Check point and overlap evidence available without either contour.
/// An uncertain record carries its reason without claiming a location.
fn validate_contour_intersection_event(
    event: &ContourIntersection,
    policy: &CurveContext,
) -> CurveResult<()> {
    match event {
        ContourIntersection::Point(point) => {
            validate_event_unit_parameter(&point.a_param, policy, "first point")?;
            validate_event_unit_parameter(&point.b_param, policy, "second point")?;
            validate_point_event_kind(point, policy)
        }
        ContourIntersection::Overlap(overlap) => {
            validate_overlap_event_geometry(&overlap.segment, policy)?;
            validate_event_unit_range(&overlap.a_range, policy, "first overlap")?;
            validate_event_unit_range(&overlap.b_range, policy, "second overlap")?;
            let kind = overlap.segment.kind();
            if overlap.a_segment_kind != kind || overlap.b_segment_kind != kind {
                return Err(CurveError::Topology(
                    "contour overlap geometry must match both operand segment kinds".into(),
                ));
            }
            Ok(())
        }
        ContourIntersection::Uncertain(_) => Ok(()),
    }
}

/// Require an endpoint label exactly when either unit parameter lies on
/// a boundary. Crossing and tangency are interior point classifications.
fn validate_point_event_kind(
    point: &ContourPointIntersection,
    policy: &CurveContext,
) -> CurveResult<()> {
    let a_endpoint = require_parameter_order(at_unit_interval_endpoint(&point.a_param, policy))?;
    let b_endpoint = require_parameter_order(at_unit_interval_endpoint(&point.b_param, policy))?;
    let endpoint_contact = a_endpoint || b_endpoint;
    match (point.kind, endpoint_contact) {
        (IntersectionKind::Endpoint, true)
        | (IntersectionKind::Crossing | IntersectionKind::Tangent, false) => Ok(()),
        (IntersectionKind::Overlap, _) => Err(CurveError::Topology(
            "contour point event must not carry overlap contact kind".into(),
        )),
        (IntersectionKind::Endpoint, false) => Err(CurveError::Topology(
            "contour endpoint event kind must carry endpoint parameter evidence".into(),
        )),
        (IntersectionKind::Crossing | IntersectionKind::Tangent, true) => {
            Err(CurveError::Topology(
                "contour interior point event kind must not carry endpoint parameter evidence"
                    .into(),
            ))
        }
    }
}

/// Name the operand on a proved chart violation. An unproved bound blocks admission.
fn validate_event_unit_parameter(
    parameter: &Real,
    policy: &CurveContext,
    name: &str,
) -> CurveResult<()> {
    if !require_parameter_order(in_closed_unit_interval(parameter, policy))? {
        return Err(CurveError::Topology(format!(
            "contour intersection {name} parameter must be certified inside the unit interval"
        )));
    }
    Ok(())
}

/// Check both unit bounds and prove positive extent in either traversal direction.
fn validate_event_unit_range(
    range: &ParamRange,
    policy: &CurveContext,
    name: &str,
) -> CurveResult<()> {
    validate_event_unit_parameter(range.start(), policy, name)?;
    validate_event_unit_parameter(range.end(), policy, name)?;
    match require_parameter_order(compare_reals_for_split_ordering(
        range.start(),
        range.end(),
        policy,
    ))? {
        Ordering::Less | Ordering::Greater => Ok(()),
        Ordering::Equal => Err(CurveError::Topology(format!(
            "contour intersection {name} range must be positive-dimensional"
        ))),
    }
}

/// Require a decided nonzero squared line length or squared arc radius.
fn validate_overlap_event_geometry(segment: &Segment2, policy: &CurveContext) -> CurveResult<()> {
    let value = match segment {
        Segment2::Line(line) => line.length_squared(),
        Segment2::Arc(arc) => arc.radius_squared(),
    };
    let degenerate = require_projection(is_zero(&value, policy).map_or(
        Classification::Uncertain(UncertaintyReason::RealSign),
        Classification::Decided,
    ))?;
    if degenerate {
        return Err(CurveError::Topology(
            "contour overlap event must carry nondegenerate overlap geometry".into(),
        ));
    }
    Ok(())
}

/// One normalized contour-pair topology event.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum ContourIntersection {
    /// A single point event.
    Point(
        /// Contact with local parameters and original segment indices on both contours.
        ContourPointIntersection,
    ),
    /// A finite overlap event, boxed to keep point-event arrays compact.
    Overlap(
        /// Shared geometry and its two oriented parameter ranges.
        Box<ContourOverlapIntersection>,
    ),
    /// Segment-pair classification could not be completed.
    Uncertain(
        /// The affected segment pair and the reason classification stopped.
        ContourUncertainIntersection,
    ),
}

impl ContourIntersection {
    /// Return the zero-based segment index recorded for this operand.
    /// Point, overlap and uncertain events all identify both segments.
    /// An index in a caller-supplied record still needs a bounds check
    /// against the corresponding contour.
    pub const fn source_segment_index(&self, operand: ContourOperand) -> usize {
        let (first, second) = match self {
            Self::Point(event) => (event.a_segment_index, event.b_segment_index),
            Self::Overlap(event) => (event.a_segment_index, event.b_segment_index),
            Self::Uncertain(event) => (event.a_segment_index, event.b_segment_index),
        };
        match operand {
            ContourOperand::First => first,
            ContourOperand::Second => second,
        }
    }

    /// Returns the retained primitive family on one side of the event.
    pub const fn segment_kind(&self, operand: ContourOperand) -> SegmentKind {
        match self {
            Self::Point(event) => match operand {
                ContourOperand::First => event.a_segment_kind,
                ContourOperand::Second => event.b_segment_kind,
            },
            Self::Overlap(event) => match operand {
                ContourOperand::First => event.a_segment_kind,
                ContourOperand::Second => event.b_segment_kind,
            },
            Self::Uncertain(event) => match operand {
                ContourOperand::First => event.a_segment_kind,
                ContourOperand::Second => event.b_segment_kind,
            },
        }
    }

    /// Select the point parameter or the lesser overlap bound for this operand.
    /// An unresolved pair contributes its original reason to the sorting failure.
    fn order_param(
        &self,
        operand: ContourOperand,
        policy: &CurveContext,
    ) -> Result<Real, UncertaintyReason> {
        match self {
            Self::Point(event) => Ok(match operand {
                ContourOperand::First => event.a_param.clone(),
                ContourOperand::Second => event.b_param.clone(),
            }),
            Self::Overlap(event) => {
                let range = match operand {
                    ContourOperand::First => &event.a_range,
                    ContourOperand::Second => &event.b_range,
                };
                min_real(range.start().clone(), range.end().clone(), policy)
                    .ok_or(UncertaintyReason::Ordering)
            }
            Self::Uncertain(event) => Err(event.reason),
        }
    }
}

/// A point event between two contours.
#[derive(Clone, Debug, PartialEq)]
pub struct ContourPointIntersection {
    /// Segment index in the first contour.
    pub a_segment_index: usize,
    /// Segment index in the second contour.
    pub b_segment_index: usize,
    /// Primitive family of the first contour segment.
    pub a_segment_kind: SegmentKind,
    /// Primitive family of the second contour segment.
    pub b_segment_kind: SegmentKind,
    /// Intersection point.
    pub point: Point2,
    /// Affine line parameter or directed angular sweep fraction on the first segment.
    pub a_param: Real,
    /// Affine line parameter or directed angular sweep fraction on the second segment.
    pub b_param: Real,
    /// Local contact kind.
    pub kind: IntersectionKind,
}

/// A finite overlap event between two contours.
#[derive(Clone, Debug, PartialEq)]
pub struct ContourOverlapIntersection {
    /// Segment index in the first contour.
    pub a_segment_index: usize,
    /// Segment index in the second contour.
    pub b_segment_index: usize,
    /// Primitive family of the first contour segment.
    pub a_segment_kind: SegmentKind,
    /// Primitive family of the second contour segment.
    pub b_segment_kind: SegmentKind,
    /// Positive-dimensional common subsegment of the family recorded for both operands.
    pub segment: Segment2,
    /// Parameters of the overlap's start and end on the first segment.
    /// A circular arc uses directed angular sweep fractions.
    pub a_range: ParamRange,
    /// Corresponding start and end on the second segment, descending for
    /// opposite traversal. Circular arcs use the same angular convention.
    pub b_range: ParamRange,
}

/// An uncertain segment-pair relation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ContourUncertainIntersection {
    /// Segment index in the first contour.
    pub a_segment_index: usize,
    /// Segment index in the second contour.
    pub b_segment_index: usize,
    /// Primitive family of the first contour segment.
    pub a_segment_kind: SegmentKind,
    /// Primitive family of the second contour segment.
    pub b_segment_kind: SegmentKind,
    /// Why classification stopped.
    pub reason: UncertaintyReason,
}

/// Collect events for two connected contours. Prefer lossless dyadic line bounds when
/// both operands provide them, otherwise retain every pair whose bounds fail to prove
/// separation. Failed box or table allocation stops discovery.
pub(crate) fn intersect_contours(
    a: &Contour2,
    b: &Contour2,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    crate::policy::check_curve_work()?;
    if let (Some(a_boxes), Some(b_boxes)) = (
        a.exact_dyadic_line_aabbs(policy)?,
        b.exact_dyadic_line_aabbs(policy)?,
    ) {
        return intersect_contours_with_exact_dyadic_line_aabbs(a, b, &a_boxes, &b_boxes, policy);
    }
    // Missing geometric bounds retain candidates in both scheduled and
    // Cartesian scans. Storage failure stops either scan.
    let a_box = require_projection(contour_query_bounds(a))?;
    let b_box = require_projection(contour_query_bounds(b))?;
    let a_boxes = require_projection(segment_query_bounds(a.segments()))?;
    let b_boxes = require_projection(segment_query_bounds(b.segments()))?;

    intersect_contours_with_cached_aabbs(
        a,
        b,
        a_box.as_ref(),
        b_box.as_ref(),
        &a_boxes,
        &b_boxes,
        None,
        policy,
    )
}

/// Choose a sweep for exact dyadic line boxes from these same contours. Retain crossing
/// pairs only for 256 through 4,194,304 combinations with both indices representable in
/// 16 bits.
#[inline(always)]
pub(crate) fn intersect_contours_with_exact_dyadic_line_aabbs(
    a: &Contour2,
    b: &Contour2,
    a_boxes: &crate::contour::ExactDyadicLineAabbs,
    b_boxes: &crate::contour::ExactDyadicLineAabbs,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    crate::policy::curve_result_with_work(|| {
        /// Use a direct sweep below this many potential pairs.
        const MIN_RETAINED_CERTIFICATE_PAIR_COUNT: usize = 256;
        /// Bound the packed candidate count by the Cartesian product size.
        const MAX_RETAINED_CERTIFICATE_PAIR_COUNT: usize = 4_194_304;
        let pair_count = a.len().saturating_mul(b.len());
        if (MIN_RETAINED_CERTIFICATE_PAIR_COUNT..=MAX_RETAINED_CERTIFICATE_PAIR_COUNT)
            .contains(&pair_count)
            && a.len() <= usize::from(u16::MAX) + 1
            && b.len() <= usize::from(u16::MAX) + 1
        {
            intersect_contours_with_retained_line_candidates(a, b, a_boxes, b_boxes, policy)
        } else {
            intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
                a, b, a_boxes, b_boxes, policy,
            )
        }
    })
}

/// Sort the second contour by minimum x with index tie breaks. Visit overlapping closed
/// boxes in that order for each first segment and normalize the kernel results as they
/// arrive.
fn intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
    a: &Contour2,
    b: &Contour2,
    a_boxes: &crate::contour::ExactDyadicLineAabbs,
    b_boxes: &crate::contour::ExactDyadicLineAabbs,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    if a_boxes.contour.is_disjoint(b_boxes.contour) {
        return Ok(ContourIntersectionSet::from_normalized_events(
            Vec::new(),
            a,
            b,
            policy,
        ));
    }
    debug_assert_eq!(a_boxes.segments.len(), a.len());
    debug_assert_eq!(b_boxes.segments.len(), b.len());

    let mut b_order = require_projection(crate::storage::workspace(b.len()))?;
    b_order.extend(0..b.len());
    b_order.sort_unstable_by(|left, right| {
        b_boxes.segments[*left]
            .min_x
            .total_cmp(&b_boxes.segments[*right].min_x)
            .then_with(|| left.cmp(right))
    });
    let mut events = Vec::new();
    for (a_segment_index, a_box) in a_boxes.segments.iter().copied().enumerate() {
        crate::policy::check_curve_work()?;
        for (position, &b_segment_index) in b_order.iter().enumerate() {
            if position % 256 == 255 {
                crate::policy::check_curve_work()?;
            }
            let b_box = b_boxes.segments[b_segment_index];
            if b_box.min_x > a_box.max_x {
                break;
            }
            if a_box.is_disjoint(b_box) {
                continue;
            }
            let a_segment = &a.segments()[a_segment_index];
            let b_segment = &b.segments()[b_segment_index];
            let relation =
                a_segment.intersect_segment_with_certified_aabb_overlap(b_segment, policy)?;
            append_segment_relation_events(
                &mut events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                relation,
                policy,
            )?;
        }
    }
    Ok(ContourIntersectionSet::from_normalized_events(
        events, a, b, policy,
    ))
}

/// Use prefix maxima to skip disjoint boxes and pack certified crossings into four bytes
/// per pair. A missing index, inconclusive orientation or unexpected relation restarts
/// the ordinary dyadic sweep without publishing a partial list.
fn intersect_contours_with_retained_line_candidates(
    a: &Contour2,
    b: &Contour2,
    a_boxes: &crate::contour::ExactDyadicLineAabbs,
    b_boxes: &crate::contour::ExactDyadicLineAabbs,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    if a_boxes.contour.is_disjoint(b_boxes.contour) {
        return Ok(ContourIntersectionSet::from_normalized_events(
            Vec::new(),
            a,
            b,
            policy,
        ));
    }
    debug_assert_eq!(a_boxes.segments.len(), a.len());
    debug_assert_eq!(b_boxes.segments.len(), b.len());
    let Some(b_order) = &b_boxes.min_x_order_with_prefix_max else {
        return intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
            a, b, a_boxes, b_boxes, policy,
        );
    };

    /// One strictly crossing line pair awaiting point and parameter construction.
    #[derive(Clone, Copy)]
    struct Candidate(
        /// The first segment occupies the low half and the second the high half.
        u32,
    );

    impl Candidate {
        /// Pack two already range-checked indices without truncating either one.
        fn new(a_segment_index: u16, b_segment_index: u16) -> Self {
            Self(u32::from(a_segment_index) | (u32::from(b_segment_index) << 16))
        }

        /// Extract the first contour index from the low sixteen bits.
        fn a_segment_index(self) -> u16 {
            self.0 as u16
        }

        /// Extract the second contour index from the high sixteen bits.
        fn b_segment_index(self) -> u16 {
            (self.0 >> 16) as u16
        }
    }
    /// Require four bytes per queued crossing at compile time so packing
    /// the two checked segment indices cannot silently grow the record.
    const _: () = assert!(std::mem::size_of::<Candidate>() == 4);

    let mut candidates = Vec::new();
    for (a_segment_index, a_box) in a_boxes.segments.iter().copied().enumerate() {
        crate::policy::check_curve_work()?;
        let a_endpoints = a_boxes.segment_endpoints(a_segment_index);
        let a_filter = AffineDet2Filter::from_f64(a_endpoints[0], a_endpoints[1]);
        let Segment2::Line(a_line) = &a.segments()[a_segment_index] else {
            unreachable!("exact dyadic line bounds contain only line segments");
        };
        let first_possible_overlap = b_boxes.first_possible_x_overlap(a_box.min_x);
        for (position, &packed_b_index) in b_order[first_possible_overlap..].iter().enumerate() {
            if position % 256 == 255 {
                crate::policy::check_curve_work()?;
            }
            let b_segment_index =
                crate::contour::ExactDyadicLineAabbs::ordered_segment_index(packed_b_index);
            let b_box = b_boxes.segments[b_segment_index];
            if b_box.min_x > a_box.max_x {
                break;
            }
            if a_box.is_disjoint(b_box) {
                continue;
            }
            let b_segment = &b.segments()[b_segment_index];
            let Segment2::Line(b_line) = b_segment else {
                unreachable!("exact dyadic line bounds contain only line segments");
            };
            let b_endpoints = b_boxes.segment_endpoints(b_segment_index);
            let relation = certified_line_segment_support_relation_with_exact_dyadic_f64_filter(
                a_line,
                b_line,
                a_filter,
                a_endpoints,
                b_endpoints,
            );
            match relation {
                CertifiedLineSegmentSupportRelation::ProperCrossing(_) => {
                    if candidates.is_empty() {
                        candidates = require_projection(workspace(a.len().min(b.len()).min(64)))?;
                    }
                    // The dispatcher admits this path only when both contour
                    // lengths fit the packed candidate indices.
                    require_projection(push(
                        &mut candidates,
                        Candidate::new(a_segment_index as u16, b_segment_index as u16),
                    ))?;
                }
                CertifiedLineSegmentSupportRelation::Unknown => {
                    return intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
                        a, b, a_boxes, b_boxes, policy,
                    );
                }
                CertifiedLineSegmentSupportRelation::Separated => {}
            }
        }
    }
    let mut events = require_projection(workspace(candidates.len()))?;
    for candidate in candidates {
        crate::policy::check_curve_work()?;
        let a_segment_index = usize::from(candidate.a_segment_index());
        let b_segment_index = usize::from(candidate.b_segment_index());
        let a_segment = &a.segments()[a_segment_index];
        let b_segment = &b.segments()[b_segment_index];
        let (Segment2::Line(a_line), Segment2::Line(b_line)) = (a_segment, b_segment) else {
            unreachable!("exact dyadic line bounds contain only line segments");
        };
        let LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } = a_line.intersect_line_with_certified_exact_dyadic_proper_crossing(b_line, policy)?
        else {
            return intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
                a, b, a_boxes, b_boxes, policy,
            );
        };
        events.push(ContourIntersection::Point(ContourPointIntersection {
            a_segment_index,
            b_segment_index,
            a_segment_kind: SegmentKind::Line,
            b_segment_kind: SegmentKind::Line,
            point,
            a_param,
            b_param,
            kind,
        }));
    }
    Ok(ContourIntersectionSet::from_normalized_events(
        events, a, b, policy,
    ))
}

/// Bound each segment of a connected contour once for the unordered self-intersection
/// scan. Geometric declines keep pairs eligible. A refused box or table blocks the scan.
pub(crate) fn intersect_contour_self(
    contour: &Contour2,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    crate::policy::check_curve_work()?;
    let segment_boxes = require_projection(segment_query_bounds(contour.segments()))?;

    intersect_contour_self_with_cached_aabbs(contour, &segment_boxes, policy)
}

/// Reuse bounds and an optional second index for the supplied contours in their current
/// segment order. After whole-contour rejection try the indexed visitor, falling back to
/// a complete pair scan when no schedule is available.
pub(crate) fn intersect_contours_with_cached_aabbs(
    a: &Contour2,
    b: &Contour2,
    a_box: Option<&Aabb2>,
    b_box: Option<&Aabb2>,
    a_segment_boxes: &[Option<Aabb2>],
    b_segment_boxes: &[Option<Aabb2>],
    b_x_index: Option<&SegmentAabbXIndex>,
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    crate::policy::curve_result_with_work(|| {
        if let (Some(a_box), Some(b_box)) = (a_box, b_box)
            && aabbs_decided_disjoint(a_box, b_box, policy)
        {
            return Ok(ContourIntersectionSet::from_normalized_events(
                Vec::new(),
                a,
                b,
                policy,
            ));
        }

        let mut events = Vec::new();
        if require_projection(visit_aabb_pair_candidates(
            a_segment_boxes,
            b_segment_boxes,
            a.segments().len(),
            b.segments().len(),
            b_x_index,
            policy,
            |a_segment_index, b_segment_index, aabb_overlap_certified| {
                let a_segment = &a.segments()[a_segment_index];
                let b_segment = &b.segments()[b_segment_index];
                let relation = if aabb_overlap_certified {
                    a_segment.intersect_segment_with_certified_aabb_overlap(b_segment, policy)?
                } else {
                    a_segment.intersect_segment_with_policy(b_segment, policy)?
                };
                append_segment_relation_events(
                    &mut events,
                    a_segment_index,
                    b_segment_index,
                    a_segment,
                    b_segment,
                    relation,
                    policy,
                )
            },
        )?)? == PairVisit::Scan
        {
            for (a_segment_index, a_segment) in a.segments().iter().enumerate() {
                crate::policy::check_curve_work()?;
                for (b_segment_index, b_segment) in b.segments().iter().enumerate() {
                    if b_segment_index % 256 == 255 {
                        crate::policy::check_curve_work()?;
                    }
                    if let (Some(Some(a_box)), Some(Some(b_box))) = (
                        a_segment_boxes.get(a_segment_index),
                        b_segment_boxes.get(b_segment_index),
                    ) && aabbs_decided_disjoint(a_box, b_box, policy)
                    {
                        continue;
                    }

                    let relation = a_segment.intersect_segment_with_policy(b_segment, policy)?;
                    append_segment_relation_events(
                        &mut events,
                        a_segment_index,
                        b_segment_index,
                        a_segment,
                        b_segment,
                        relation,
                        policy,
                    )?;
                }
            }
        }

        Ok(ContourIntersectionSet::from_normalized_events(
            events, a, b, policy,
        ))
    })
}

/// Partition the indices of one fixed segment sequence into ordered boxes and unbounded
/// candidates. Reuse requires the same bounds and compatible comparison policy.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SegmentAabbXIndex {
    /// Segment indices with known bounds in nondecreasing minimum x order.
    ordered: Vec<usize>,
    /// Indices without a usable box, retained in input order for every query.
    unknown: Vec<usize>,
    /// For each subtree midpoint, the position in the ordered slice attaining its
    /// greatest maximum x. Empty until prepared or after a failed comparison.
    subtree_maxima: Vec<usize>,
}

impl SegmentAabbXIndex {
    /// Partition the requested prefix by box availability. Missing entries
    /// stay eligible for every query. Undecided minimum x order permits
    /// a scan. Storage or work refusal blocks index construction.
    pub(crate) fn try_new(
        boxes: &[Option<Aabb2>],
        segment_count: usize,
        policy: &CurveContext,
    ) -> Classification<Option<Self>> {
        decided!(crate::policy::poll_work());
        let bounded = boxes.iter().take(segment_count).flatten().count();
        let mut ordered = decided!(workspace(bounded));
        decided!(crate::policy::poll_work());
        let mut unknown = decided!(workspace(segment_count - bounded));
        for index in 0..segment_count {
            if index.is_multiple_of(64) {
                decided!(crate::policy::poll_work());
            }
            if boxes.get(index).is_some_and(Option::is_some) {
                ordered.push(index);
            } else {
                unknown.push(index);
            }
        }
        if !decided!(sort_segment_indices_by_certified_box_coordinate(
            &mut ordered,
            boxes,
            segment_count,
            policy,
            Aabb2::min_x,
        )) {
            return Classification::Decided(None);
        }
        decided_after_work(Some(Self {
            ordered,
            unknown,
            subtree_maxima: Vec::new(),
        }))
    }

    /// Publish a complete tree or leave the ordered scan available after
    /// a geometric decline. A refused witness table blocks this attempt.
    pub(crate) fn prepare_interval_queries(
        &mut self,
        boxes: &[Option<Aabb2>],
        policy: &CurveContext,
    ) -> Classification<bool> {
        decided!(crate::policy::poll_work());
        let len = self.ordered.len();
        let mut maxima = decided!(workspace(len));
        decided!(crate::policy::poll_work());
        maxima.resize(len, 0);
        if len != 0
            && build_x_interval_index(boxes, &self.ordered, &mut maxima, 0, len, policy).is_none()
        {
            maxima.clear();
        }
        self.subtree_maxima = decided!(decided_after_work(maxima));
        Classification::Decided(self.supports_interval_queries())
    }

    /// Count both the ordered segments and those requiring unconditional visits.
    fn segment_count(&self) -> usize {
        self.ordered.len() + self.unknown.len()
    }

    /// Permit recursive queries only when every ordered entry has a corresponding
    /// subtree witness or there are no ordered entries.
    fn supports_interval_queries(&self) -> bool {
        self.ordered.is_empty() || self.subtree_maxima.len() == self.ordered.len()
    }

    /// Append candidates with known bounds using a prepared tree. The caller handles
    /// missing boxes separately.
    fn collect(
        &self,
        boxes: &[Option<Aabb2>],
        query: &Aabb2,
        policy: &CurveContext,
        candidates: &mut Vec<usize>,
    ) -> Classification<()> {
        self.collect_range(boxes, 0, self.ordered.len(), query, policy, candidates)
    }

    /// Collect unknown segments first, then all known boxes without
    /// proved separation. Grow only for candidates. A refusal discards
    /// the prefix. Missing subtree witnesses select an ordered scan.
    /// Poll shared work before visiting each subtree or scan entry.
    pub(crate) fn collect_overlapping(
        &self,
        boxes: &[Option<Aabb2>],
        query: &Aabb2,
        policy: &CurveContext,
    ) -> Classification<Vec<usize>> {
        decided!(crate::policy::poll_work());
        let mut candidates = decided!(crate::storage::copy(&self.unknown));
        if self.supports_interval_queries() {
            decided!(self.collect(boxes, query, policy, &mut candidates));
        } else {
            for &index in &self.ordered {
                decided!(crate::policy::poll_work());
                if !aabbs_decided_disjoint(query, boxes[index].as_ref().unwrap(), policy) {
                    decided!(push(&mut candidates, index));
                }
            }
        }
        decided_after_work(candidates)
    }

    /// Query a half-open range of the prepared tree in order. Strict separation from the
    /// least minimum or greatest maximum x prunes the subtree. Check both axes at the
    /// midpoint.
    fn collect_range(
        &self,
        boxes: &[Option<Aabb2>],
        start: usize,
        end: usize,
        query: &Aabb2,
        policy: &CurveContext,
        candidates: &mut Vec<usize>,
    ) -> Classification<()> {
        decided!(crate::policy::poll_work());
        if start == end
            || matches!(
                compare_box(
                    boxes[self.ordered[start]].as_ref().unwrap().min_x(),
                    query.max_x(),
                    policy,
                ),
                Some(Ordering::Greater)
            )
        {
            return Classification::Decided(());
        }
        let middle = start + (end - start) / 2;
        if matches!(
            compare_box(
                boxes[self.ordered[self.subtree_maxima[middle]]]
                    .as_ref()
                    .unwrap()
                    .max_x(),
                query.min_x(),
                policy,
            ),
            Some(Ordering::Less)
        ) {
            return Classification::Decided(());
        }
        decided!(self.collect_range(boxes, start, middle, query, policy, candidates));
        decided!(crate::policy::poll_work());
        let index = self.ordered[middle];
        if !aabbs_decided_disjoint(query, boxes[index].as_ref().unwrap(), policy) {
            decided!(push(candidates, index));
        }
        self.collect_range(boxes, middle + 1, end, query, policy, candidates)
    }
}

/// Borrow one scalar extremum from a box for sorting, certification and binary search.
pub(crate) type BoxCoordinate = for<'a> fn(&'a Aabb2) -> &'a Real;

/// Recognize the same coordinate by reference and compare rational carriers directly,
/// using lossless binary64 views for wide dyadics when possible. Defer other comparisons
/// to the policy.
fn compare_box(left: &Real, right: &Real, policy: &CurveContext) -> Option<Ordering> {
    if std::ptr::eq(left, right) {
        return Some(Ordering::Equal);
    }
    if let (Some(left_rational), Some(right_rational)) =
        (left.exact_rational_ref(), right.exact_rational_ref())
    {
        // Lossless binary64 views preserve exact order. Use them only after
        // native-word comparison stops being the cheaper broad-phase filter.
        let wide = left_rational.numerator().bits() > 32
            || left_rational.denominator().bits() > 32
            || right_rational.numerator().bits() > 32
            || right_rational.denominator().bits() > 32;
        if wide
            && let (Some(left), Some(right)) =
                (left.to_f64_exact_dyadic(), right.to_f64_exact_dyadic())
        {
            return left.partial_cmp(&right);
        }
        return left_rational.partial_cmp(right_rational);
    }
    compare_reals(left, right, policy)
}

/// Order indices with known bounds by a selected extremum. A finite floating sort
/// proposes a permutation. Verify adjacent values and retry in scalar arithmetic if
/// needed. False leaves the order unusable. Failed preview storage
/// or denied shared work blocks the caller before a fallback scan.
/// Poll while extracting and certifying keys. A library slice sort
/// runs to completion before cancellation can stop certification.
pub(crate) fn sort_segment_indices_by_certified_box_coordinate(
    ordered: &mut [usize],
    boxes: &[Option<Aabb2>],
    segment_count: usize,
    policy: &CurveContext,
    coordinate: BoxCoordinate,
) -> Classification<bool> {
    decided!(crate::policy::poll_work());
    let mut preview = decided!(workspace(segment_count));
    decided!(crate::policy::poll_work());
    preview.resize(segment_count, 0.0);
    let mut used_preview = true;
    for &index in ordered.iter() {
        decided!(crate::policy::poll_work());
        let Some(value) = coordinate(boxes[index].as_ref().unwrap())
            .to_f64_lossy()
            .filter(|value| value.is_finite())
        else {
            used_preview = false;
            break;
        };
        preview[index] = value;
    }
    decided!(crate::policy::poll_work());
    if used_preview {
        ordered.sort_unstable_by(|left, right| {
            preview[*left]
                .total_cmp(&preview[*right])
                .then_with(|| left.cmp(right))
        });
    }
    drop(preview);
    if used_preview && segment_box_coordinate_order_is_certified(ordered, boxes, policy, coordinate)
    {
        return decided_after_work(true);
    }

    decided!(crate::policy::poll_work());
    let sorted = sort_segment_indices_by_exact_box_coordinate(ordered, boxes, policy, coordinate);
    decided_after_work(
        sorted.is_some()
            && segment_box_coordinate_order_is_certified(ordered, boxes, policy, coordinate),
    )
}

/// Sort rational keys directly. For other keys, propose a permutation
/// in place by extracting successive maxima with fallible comparisons.
/// Only proved equality permits an index tie break. Comparing indices
/// on unresolved pairs could form a cycle with decided pairs, violating
/// the total order required by a standard slice sort. Stop on the first
/// missing comparison. The caller discards that permutation.
fn sort_segment_indices_by_exact_box_coordinate(
    ordered: &mut [usize],
    boxes: &[Option<Aabb2>],
    policy: &CurveContext,
    coordinate: BoxCoordinate,
) -> Option<()> {
    let key = |i: usize| coordinate(boxes[i].as_ref().unwrap());
    let compare = |i: usize, j: usize| {
        compare_box(key(i), key(j), policy).map(|order| order.then_with(|| i.cmp(&j)))
    };
    // The rational reducer compares every pair exactly, including
    // wide rationals that have no lossless binary64 view.
    if ordered
        .iter()
        .all(|&i| key(i).exact_rational_ref().is_some())
    {
        ordered.sort_unstable_by(|&i, &j| compare(i, j).expect("rational order is total"));
        return Some(());
    }
    // The children are already heaps. Move the smaller parent down
    // through the larger child until the root holds the subtree maximum.
    let sift = |heap: &mut [usize], mut root: usize| {
        if hypersolve::work_budget::exhaustion().is_some() {
            return None;
        }
        while root < heap.len() / 2 {
            let mut child = 2 * root + 1;
            if child + 1 < heap.len() && compare(heap[child], heap[child + 1])?.is_lt() {
                child += 1;
            }
            if !compare(heap[root], heap[child])?.is_lt() {
                break;
            }
            heap.swap(root, child);
            root = child;
        }
        Some(())
    };
    for root in (0..ordered.len() / 2).rev() {
        sift(ordered, root)?;
    }
    for end in (1..ordered.len()).rev() {
        ordered.swap(0, end);
        sift(&mut ordered[..end], 0)?;
    }
    Some(())
}

/// Require every adjacent coordinate pair to be decided in nondecreasing order. An empty
/// or singleton permutation needs no comparison.
fn segment_box_coordinate_order_is_certified(
    ordered: &[usize],
    boxes: &[Option<Aabb2>],
    policy: &CurveContext,
    coordinate: BoxCoordinate,
) -> bool {
    !ordered.windows(2).any(|window| {
        hypersolve::work_budget::exhaustion().is_some()
            || !matches!(
                compare_box(
                    coordinate(boxes[window[0]].as_ref().unwrap()),
                    coordinate(boxes[window[1]].as_ref().unwrap()),
                    policy,
                ),
                Some(Ordering::Less | Ordering::Equal)
            )
    })
}

/// Encode the four closed-box inequalities for a dense scan as a prefix bound and three
/// rank comparisons per candidate.
struct DenseAabbRankSchedule {
    /// For each first box, store the exclusive upper cut for minimum x, inclusive lower
    /// cut for maximum x, and corresponding minimum and maximum y cuts.
    cuts: Vec<[u32; 4]>,
    /// Ranks of each known second box by maximum x, minimum y and maximum y. Missing
    /// boxes bypass the rank comparison.
    ranks: Vec<[u32; 3]>,
}

impl DenseAabbRankSchedule {
    /// Build cuts for fully bounded first segments against the supplied second index.
    /// Decline edge preview, oversized ranks or unresolved order so the caller can scan
    /// conservatively. A refused cut, rank, permutation or preview row
    /// stops the sweep before any pair is visited.
    fn try_new(
        first_boxes: &[Option<Aabb2>],
        second_boxes: &[Option<Aabb2>],
        first_segment_count: usize,
        second_segment_count: usize,
        second_index: &SegmentAabbXIndex,
        policy: &CurveContext,
    ) -> Classification<Option<Self>> {
        if policy.is_edge_preview() || u32::try_from(second_segment_count).is_err() {
            return decided_after_work(None);
        }
        let Some(first) = first_boxes.get(..first_segment_count) else {
            return decided_after_work(None);
        };
        if first.iter().any(Option::is_none) {
            return decided_after_work(None);
        }
        decided!(crate::policy::poll_work());
        let mut cuts = decided!(workspace(first_segment_count));
        for bbox in first.iter().flatten() {
            decided!(crate::policy::poll_work());
            let Some(cut) = sorted_box_coordinate_partition(
                &second_index.ordered,
                second_boxes,
                bbox.max_x(),
                policy,
                Aabb2::min_x,
                true,
            ) else {
                return decided_after_work(None);
            };
            // Each cut and rank is bounded by the checked second count.
            cuts.push([cut as u32, 0, 0, 0]);
        }

        let dimensions: [(BoxCoordinate, BoxCoordinate, bool); 3] = [
            (Aabb2::max_x, Aabb2::min_x, false),
            (Aabb2::min_y, Aabb2::max_y, true),
            (Aabb2::max_y, Aabb2::min_y, false),
        ];
        decided!(crate::policy::poll_work());
        let mut ranks = decided!(workspace(second_segment_count));
        decided!(crate::policy::poll_work());
        ranks.resize(second_segment_count, [u32::MAX; 3]);
        let mut ordered = decided!(workspace(second_index.ordered.len()));
        for (rank_slot, (second_coordinate, first_query, include_equal)) in
            dimensions.into_iter().enumerate()
        {
            decided!(crate::policy::poll_work());
            ordered.clear();
            ordered.extend_from_slice(&second_index.ordered);
            if !decided!(sort_segment_indices_by_certified_box_coordinate(
                &mut ordered,
                second_boxes,
                second_segment_count,
                policy,
                second_coordinate,
            )) {
                return Classification::Decided(None);
            }
            for (rank, index) in ordered.iter().copied().enumerate() {
                ranks[index][rank_slot] = rank as u32;
            }
            for (cut, bbox) in cuts.iter_mut().zip(first.iter().flatten()) {
                decided!(crate::policy::poll_work());
                let Some(position) = sorted_box_coordinate_partition(
                    &ordered,
                    second_boxes,
                    first_query(bbox),
                    policy,
                    second_coordinate,
                    include_equal,
                ) else {
                    return decided_after_work(None);
                };
                cut[rank_slot + 1] = position as u32;
            }
        }
        decided_after_work(Some(Self { cuts, ranks }))
    }
}

/// Binary search a certified coordinate order for the prefix below the query, including
/// ties only when requested. Missing bounds or comparisons prevent a cut.
fn sorted_box_coordinate_partition(
    ordered: &[usize],
    boxes: &[Option<Aabb2>],
    query: &Real,
    policy: &CurveContext,
    coordinate: BoxCoordinate,
    include_equal_in_lower_partition: bool,
) -> Option<usize> {
    let mut start = 0;
    let mut end = ordered.len();
    while start < end {
        let middle = start + (end - start) / 2;
        let bbox = boxes[ordered[middle]].as_ref()?;
        match compare_box(coordinate(bbox), query, policy)? {
            Ordering::Less => start = middle + 1,
            Ordering::Equal if include_equal_in_lower_partition => start = middle + 1,
            Ordering::Equal | Ordering::Greater => end = middle,
        }
    }
    Some(start)
}

/// Smallest Cartesian pair count for trying the general ordered sweep before a flat
/// scan.
pub(crate) const MIN_AABB_SWEEP_PAIR_COUNT: usize = 256;

/// Whether the sweep completed the visit or left the whole product to its caller.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum PairVisit {
    /// The sweep visited every eligible pair, possibly none.
    Complete,
    /// The caller must scan the Cartesian product. No visitor ran.
    Scan,
}

/// Visit eligible pairs in authored order. Missing bounds keep candidates.
/// Only a geometric decline or an inapplicable schedule requests a scan.
/// Resource refusal stops the attempt. Visitor errors retain their own
/// type and never trigger a second visit.
pub(crate) fn visit_aabb_pair_candidates<F, E>(
    first_boxes: &[Option<Aabb2>],
    second_boxes: &[Option<Aabb2>],
    first_segment_count: usize,
    second_segment_count: usize,
    prepared_second_index: Option<&SegmentAabbXIndex>,
    policy: &CurveContext,
    mut visit: F,
) -> Result<Classification<PairVisit>, E>
where
    F: FnMut(usize, usize, bool) -> Result<(), E>,
{
    /// Consider rank comparisons only at or above this Cartesian pair count.
    const MIN_RANKED_PAIR_COUNT: usize = 4_096;
    /// Sample x overlap for possible interval indexing from this pair count up.
    const MIN_INDEXED_PAIR_COUNT: usize = 16_384;

    decided!(decided_after_work(()), Ok);
    let Some(cartesian_pair_count) = first_segment_count.checked_mul(second_segment_count) else {
        return Ok(Classification::Decided(PairVisit::Scan));
    };
    if cartesian_pair_count < MIN_AABB_SWEEP_PAIR_COUNT {
        return Ok(Classification::Decided(PairVisit::Scan));
    }

    let prepared_index =
        prepared_second_index.filter(|index| index.segment_count() == second_segment_count);
    let mut local_index = None;
    if prepared_index.is_none() {
        local_index = decided!(
            SegmentAabbXIndex::try_new(second_boxes, second_segment_count, policy),
            Ok
        );
    }
    let Some(index) = prepared_index.or(local_index.as_ref()) else {
        return Ok(Classification::Decided(PairVisit::Scan));
    };
    let sparse = cartesian_pair_count >= MIN_INDEXED_PAIR_COUNT
        && !sampled_x_overlap_is_dense(first_boxes, second_boxes, index, policy);
    if sparse && let Some(index) = &mut local_index {
        decided!(index.prepare_interval_queries(second_boxes, policy), Ok);
    }
    let second_index = prepared_index
        .or(local_index.as_ref())
        .expect("the selected index remains present");
    let indexed = sparse && second_index.supports_interval_queries();
    let rank_schedule = if cartesian_pair_count >= MIN_RANKED_PAIR_COUNT && !indexed {
        decided!(
            DenseAabbRankSchedule::try_new(
                first_boxes,
                second_boxes,
                first_segment_count,
                second_segment_count,
                second_index,
                policy,
            ),
            Ok
        )
    } else {
        None
    };
    decided!(crate::policy::poll_work(), Ok);
    let mut candidates = decided!(workspace(second_segment_count), Ok);
    for first_index in 0..first_segment_count {
        decided!(decided_after_work(()), Ok);
        candidates.clear();
        if let Some(Some(first_box)) = first_boxes.get(first_index) {
            candidates.extend(second_index.unknown.iter().copied());
            if indexed {
                decided!(
                    second_index.collect(second_boxes, first_box, policy, &mut candidates),
                    Ok
                );
            } else if let Some(rank_schedule) = &rank_schedule {
                let [min_x_end, max_x_start, min_y_end, max_y_start] =
                    rank_schedule.cuts[first_index];
                for (position, &candidate_index) in second_index.ordered[..min_x_end as usize]
                    .iter()
                    .enumerate()
                {
                    if position % 256 == 255 {
                        decided!(crate::policy::poll_work(), Ok);
                    }
                    let [max_x_rank, min_y_rank, max_y_rank] = rank_schedule.ranks[candidate_index];
                    if max_x_rank < max_x_start
                        || min_y_rank >= min_y_end
                        || max_y_rank < max_y_start
                    {
                        continue;
                    }
                    candidates.push(candidate_index);
                }
            } else {
                for (position, &candidate_index) in second_index.ordered.iter().enumerate() {
                    if position % 256 == 255 {
                        decided!(crate::policy::poll_work(), Ok);
                    }
                    let second_box = second_boxes[candidate_index].as_ref().unwrap();
                    match compare_box(second_box.min_x(), first_box.max_x(), policy) {
                        Some(Ordering::Greater) => break,
                        Some(Ordering::Less | Ordering::Equal) | None => {}
                    }
                    if matches!(
                        compare_box(second_box.max_x(), first_box.min_x(), policy),
                        Some(Ordering::Less)
                    ) || matches!(
                        compare_box(first_box.max_y(), second_box.min_y(), policy),
                        Some(Ordering::Less)
                    ) || matches!(
                        compare_box(second_box.max_y(), first_box.min_y(), policy),
                        Some(Ordering::Less)
                    ) {
                        continue;
                    }
                    candidates.push(candidate_index);
                }
            }
        } else {
            candidates.extend(0..second_segment_count);
        }
        candidates.sort_unstable();
        decided!(crate::policy::poll_work(), Ok);
        for second_index in candidates.iter().copied() {
            let aabb_overlap_certified = rank_schedule.is_some()
                && first_boxes
                    .get(first_index)
                    .and_then(Option::as_ref)
                    .is_some()
                && second_boxes
                    .get(second_index)
                    .and_then(Option::as_ref)
                    .is_some();
            visit(first_index, second_index, aabb_overlap_certified)?;
            decided!(decided_after_work(()), Ok);
        }
    }
    Ok(decided_after_work(PairVisit::Complete))
}

/// Sample up to eight positions per side to choose a schedule. More than one eighth
/// potential x overlaps or a sampled missing first box favors a dense scan. Sampling
/// never removes a pair.
fn sampled_x_overlap_is_dense(
    first: &[Option<Aabb2>],
    second_boxes: &[Option<Aabb2>],
    second_index: &SegmentAabbXIndex,
    policy: &CurveContext,
) -> bool {
    /// Limit each sampled axis to this many positions when choosing a schedule.
    const SAMPLE_COUNT: usize = 8;

    let first_count = first.len().min(SAMPLE_COUNT);
    let second_count = second_index.ordered.len().min(SAMPLE_COUNT);
    let sample_count = first_count * second_count;
    if sample_count == 0 {
        return false;
    }
    let mut overlaps = 0;
    for first_sample in 0..first_count {
        let first_index = first_sample * (first.len() - 1) / first_count.saturating_sub(1).max(1);
        let Some(first) = &first[first_index] else {
            return true;
        };
        for second_sample in 0..second_count {
            let second_position = second_sample * (second_index.ordered.len() - 1)
                / second_count.saturating_sub(1).max(1);
            let second = second_boxes[second_index.ordered[second_position]]
                .as_ref()
                .unwrap();
            overlaps += usize::from(
                !matches!(
                    compare_box(first.max_x(), second.min_x(), policy),
                    Some(Ordering::Less)
                ) && !matches!(
                    compare_box(second.max_x(), first.min_x(), policy),
                    Some(Ordering::Less)
                ),
            );
        }
    }
    overlaps * 8 > sample_count
}

/// For a nonempty half-open slice, combine the midpoint and child winners by maximum x.
/// Store the winning ordered position at the midpoint. Stop descending on
/// cancellation. The caller checks work before accepting a missing witness
/// as an ordinary comparison decline.
fn build_x_interval_index(
    boxes: &[Option<Aabb2>],
    ordered: &[usize],
    maxima: &mut [usize],
    start: usize,
    end: usize,
    policy: &CurveContext,
) -> Option<usize> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return None;
    }
    let middle = start + (end - start) / 2;
    let mut maximum = middle;
    for candidate in [
        (start < middle)
            .then(|| build_x_interval_index(boxes, ordered, maxima, start, middle, policy)),
        (middle + 1 < end)
            .then(|| build_x_interval_index(boxes, ordered, maxima, middle + 1, end, policy)),
    ]
    .into_iter()
    .flatten()
    {
        let candidate = candidate?;
        if matches!(
            compare_box(
                boxes[ordered[maximum]].as_ref().unwrap().max_x(),
                boxes[ordered[candidate]].as_ref().unwrap().max_x(),
                policy,
            )?,
            Ordering::Less
        ) {
            maximum = candidate;
        }
    }
    maxima[middle] = maximum;
    Some(maximum)
}

/// Inspect each unordered pair once. Omit only confirmed connectivity points at adjacent
/// vertices, including closure. Keep overlaps and turn unresolved vertex identity into
/// an uncertain event.
pub(crate) fn intersect_contour_self_with_cached_aabbs(
    contour: &Contour2,
    segment_boxes: &[Option<Aabb2>],
    policy: &CurveContext,
) -> CurveResult<ContourIntersectionSet> {
    crate::policy::curve_result_with_work(|| {
        let segments = contour.segments();
        let mut events = Vec::new();

        for first_index in 0..segments.len() {
            crate::policy::check_curve_work()?;
            for second_index in (first_index + 1)..segments.len() {
                if second_index % 256 == 255 {
                    crate::policy::check_curve_work()?;
                }
                if let (Some(Some(first_box)), Some(Some(second_box))) = (
                    segment_boxes.get(first_index),
                    segment_boxes.get(second_index),
                ) && aabbs_decided_disjoint(first_box, second_box, policy)
                {
                    continue;
                }

                let relation = segments[first_index]
                    .intersect_segment_with_policy(&segments[second_index], policy)?;
                let mut pair_events = Vec::new();
                append_segment_relation_events(
                    &mut pair_events,
                    first_index,
                    second_index,
                    &segments[first_index],
                    &segments[second_index],
                    relation,
                    policy,
                )?;

                for event in pair_events {
                    match is_contour_connectivity_event(
                        &event,
                        segments,
                        first_index,
                        second_index,
                        policy,
                    ) {
                        Classification::Decided(true) => continue,
                        Classification::Decided(false) => {
                            require_projection(push(&mut events, event))?
                        }
                        Classification::Uncertain(reason) => append_uncertain(
                            &mut events,
                            first_index,
                            second_index,
                            &segments[first_index],
                            &segments[second_index],
                            reason,
                        )?,
                    }
                }
            }
        }

        Ok(ContourIntersectionSet::from_normalized_events(
            events, contour, contour, policy,
        ))
    })
}

/// Converts the primitive relation to contour events with the original segment indices.
/// Each continuous overlap range and each isolated hit contributes its own
/// event for marker replay. Callers discard the output on failed growth,
/// overlap allocation or resource denial from the primitive relation.
fn append_segment_relation_events(
    events: &mut Vec<ContourIntersection>,
    a_segment_index: usize,
    b_segment_index: usize,
    a_segment: &Segment2,
    b_segment: &Segment2,
    relation: SegmentIntersection,
    policy: &CurveContext,
) -> CurveResult<()> {
    let mut append_overlap = |segment, a_range, b_range| -> CurveResult<()> {
        let overlap = require_projection(crate::storage::boxed(ContourOverlapIntersection {
            a_segment_index,
            b_segment_index,
            a_segment_kind: a_segment.kind(),
            b_segment_kind: b_segment.kind(),
            segment,
            a_range,
            b_range,
        }))?;
        require_projection(push(events, ContourIntersection::Overlap(overlap)))
    };
    match relation {
        SegmentIntersection::LineLine(LineLineIntersection::None) => {}
        SegmentIntersection::LineLine(LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        }) => require_projection(push(
            events,
            ContourIntersection::Point(ContourPointIntersection {
                a_segment_index,
                b_segment_index,
                a_segment_kind: a_segment.kind(),
                b_segment_kind: b_segment.kind(),
                point,
                a_param,
                b_param,
                kind,
            }),
        ))?,
        SegmentIntersection::LineLine(LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        }) => append_overlap(Segment2::Line(segment), a_range, b_range)?,
        SegmentIntersection::LineLine(LineLineIntersection::Uncertain { reason }) => {
            append_uncertain(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                reason,
            )?;
        }
        SegmentIntersection::LineArc { order, result } => {
            append_line_arc_events(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                order,
                result,
                policy,
            )?;
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::None) => {}
        SegmentIntersection::ArcArc(ArcArcIntersection::Point(hit)) => {
            append_certified_point_event(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                hit.point,
                hit.a_param,
                hit.b_param,
                hit.kind,
                policy,
            )?;
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::TwoPoints { first, second }) => {
            append_certified_point_event(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                first.point,
                first.a_param,
                first.b_param,
                first.kind,
                policy,
            )?;
            append_certified_point_event(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                second.point,
                second.a_param,
                second.b_param,
                second.kind,
                policy,
            )?;
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::Overlap {
            segment,
            a_range,
            b_range,
        }) => {
            append_overlap(Segment2::Arc(segment), a_range, b_range)?;
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::OverlapAndPoint { overlap, point }) => {
            append_overlap(
                Segment2::Arc(overlap.segment),
                overlap.a_range,
                overlap.b_range,
            )?;
            append_certified_point_event(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                point.point,
                point.a_param,
                point.b_param,
                point.kind,
                policy,
            )?;
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::TwoOverlaps(parts)) => {
            for part in *parts {
                append_overlap(Segment2::Arc(part.segment), part.a_range, part.b_range)?;
            }
        }
        SegmentIntersection::ArcArc(ArcArcIntersection::Uncertain { reason }) => {
            append_uncertain(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                reason,
            )?;
        }
    }

    Ok(())
}

/// Expand zero, one or two mixed contacts in line order, retaining the original operand
/// order on each event. Keep an unresolved relation as one diagnostic.
#[allow(clippy::too_many_arguments)]
fn append_line_arc_events(
    events: &mut Vec<ContourIntersection>,
    a_segment_index: usize,
    b_segment_index: usize,
    a_segment: &Segment2,
    b_segment: &Segment2,
    order: LineArcOrder,
    result: LineArcIntersection,
    policy: &CurveContext,
) -> CurveResult<()> {
    match result {
        LineArcIntersection::None => {}
        LineArcIntersection::Point(hit) => {
            append_line_arc_hit(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                order,
                hit,
                policy,
            )?;
        }
        LineArcIntersection::TwoPoints { first, second } => {
            append_line_arc_hit(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                order,
                first,
                policy,
            )?;
            append_line_arc_hit(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                order,
                second,
                policy,
            )?;
        }
        LineArcIntersection::Uncertain { reason } => {
            append_uncertain(
                events,
                a_segment_index,
                b_segment_index,
                a_segment,
                b_segment,
                reason,
            )?;
        }
    }

    Ok(())
}

/// Assign the line and sweep parameters to their original operand slots before checking
/// the two local charts.
fn append_line_arc_hit(
    events: &mut Vec<ContourIntersection>,
    a_segment_index: usize,
    b_segment_index: usize,
    a_segment: &Segment2,
    b_segment: &Segment2,
    order: LineArcOrder,
    hit: crate::LineArcIntersectionPoint,
    policy: &CurveContext,
) -> CurveResult<()> {
    let (a_param, b_param) = match order {
        LineArcOrder::LineThenArc => (hit.line_param, hit.arc_param),
        LineArcOrder::ArcThenLine => (hit.arc_param, hit.line_param),
    };

    append_certified_point_event(
        events,
        a_segment_index,
        b_segment_index,
        a_segment,
        b_segment,
        hit.point,
        a_param,
        b_param,
        hit.kind,
        policy,
    )
}

/// Append a point only if both supplied parameters are known to lie in the closed unit
/// interval. Otherwise record ordering uncertainty for this pair.
fn append_certified_point_event(
    events: &mut Vec<ContourIntersection>,
    a_segment_index: usize,
    b_segment_index: usize,
    a_segment: &Segment2,
    b_segment: &Segment2,
    point: Point2,
    a_param: Real,
    b_param: Real,
    kind: IntersectionKind,
    policy: &CurveContext,
) -> CurveResult<()> {
    if in_closed_unit_interval(&a_param, policy) == Some(true)
        && in_closed_unit_interval(&b_param, policy) == Some(true)
    {
        require_projection(push(
            events,
            ContourIntersection::Point(ContourPointIntersection {
                a_segment_index,
                b_segment_index,
                a_segment_kind: a_segment.kind(),
                b_segment_kind: b_segment.kind(),
                point,
                a_param,
                b_param,
                kind,
            }),
        ))
    } else {
        append_uncertain(
            events,
            a_segment_index,
            b_segment_index,
            a_segment,
            b_segment,
            UncertaintyReason::Ordering,
        )
    }
}

/// Retain the operand indices, families and reason for a pair whose contacts could not
/// be resolved geometrically. A resource refusal blocks the entire
/// collection and cannot stand in for an uncertain geometric event.
fn append_uncertain(
    events: &mut Vec<ContourIntersection>,
    a_segment_index: usize,
    b_segment_index: usize,
    a_segment: &Segment2,
    b_segment: &Segment2,
    reason: UncertaintyReason,
) -> CurveResult<()> {
    if reason.is_resource_failure() {
        return Err(CurveError::Blocked { reason });
    }
    require_projection(push(
        events,
        ContourIntersection::Uncertain(ContourUncertainIntersection {
            a_segment_index,
            b_segment_index,
            a_segment_kind: a_segment.kind(),
            b_segment_kind: b_segment.kind(),
            reason,
        }),
    ))
}

/// Compare a point event against the forward and closing joins applicable to the pair. A
/// two-segment loop may have both. A full lap revisits the join, so that
/// contact survives along with overlaps and unresolved events.
fn is_contour_connectivity_event(
    event: &ContourIntersection,
    segments: &[Segment2],
    first_index: usize,
    second_index: usize,
    policy: &CurveContext,
) -> Classification<bool> {
    match event {
        ContourIntersection::Point(point) => {
            let forward_vertex =
                (first_index + 1 == second_index).then(|| segments[first_index].end());
            let closing_vertex = (first_index == 0 && second_index + 1 == segments.len())
                .then(|| segments[first_index].start());
            let at_join = forward_vertex
                .into_iter()
                .chain(closing_vertex)
                .map(|shared| points_match_for_connectivity(&point.point, shared, policy))
                .fold(Classification::Decided(false), combine_connectivity_match);
            if decided!(at_join) {
                crate::self_intersect::join_is_revisited(
                    [&segments[first_index], &segments[second_index]],
                    policy,
                )
                .map(|revisited| !revisited)
            } else {
                Classification::Decided(false)
            }
        }
        ContourIntersection::Overlap(_) | ContourIntersection::Uncertain(_) => {
            Classification::Decided(false)
        }
    }
}

/// Decide vertex identity from squared distance. Only edge preview may resolve an
/// undecided zero by comparing the finite distance squared with a squared tolerance.
fn points_match_for_connectivity(
    point: &Point2,
    expected: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    let distance = point.distance_squared(expected);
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

/// Combine possible vertex matches by logical disjunction. One match suffices, while a
/// negative result needs two decided exclusions.
fn combine_connectivity_match(
    accumulated: Classification<bool>,
    next: Classification<bool>,
) -> Classification<bool> {
    match (accumulated, next) {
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

/// Insert after existing ties. An undecided comparison leaves the local order unavailable.
fn insertion_index(
    sorted: &[(&ContourIntersection, Real)],
    order_param: &Real,
    policy: &CurveContext,
) -> Option<usize> {
    for (index, (_, existing_param)) in sorted.iter().enumerate() {
        match compare_reals(order_param, existing_param, policy)? {
            std::cmp::Ordering::Less => return Some(index),
            std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => {}
        }
    }
    Some(sorted.len())
}

/// Check connectivity and event certainty on replay and compare sweep candidates with
/// exhaustive box filtering.
#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Even a pruned pair or a simple loop must report denied work. Verify
    /// that retry still removes just the adjacent corners of the rectangle.
    #[test]
    fn contour_intersections_after_work_denial() {
        let source = rectangle(0, 0, 4, 4);
        let far = rectangle(10, 10, 12, 12);
        let cutter = rectangle(1, -1, 3, 1);
        crate::test_support::after_denial(|| {
            let results = [
                source.intersect_self(),
                source.intersect_contour(&far),
                source.intersect_contour(&cutter),
            ];
            assert_eq!(
                results.map(|r| matches!(r, Err(crate::ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted)),
                [true; 3]
            );
        });
        assert!(source.intersect_self().unwrap().is_empty());
        assert!(source.intersect_contour(&far).unwrap().is_empty());
        let events = source.intersect_contour(&cutter).unwrap();
        assert_eq!(events.len(), 2);
        let ordered = events
            .sorted_events_for_segment(ContourOperand::First, 0)
            .unwrap();
        assert_eq!(ordered.len(), 2);
        for (hit, x) in ordered.into_iter().zip([1, 3]) {
            assert!(
                matches!(hit, ContourIntersection::Point(p) if p.kind == IntersectionKind::Crossing && p.point == Point2::from_values(x, 0))
            );
        }
    }

    /// Cancellation inside a live scope blocks admission and replay even
    /// when there are no comparisons. The same inputs remain usable on retry.
    #[test]
    fn empty_event_admission_and_order_after_cancellation() {
        let admit = || ContourIntersectionSet::new(Vec::new());
        let events = admit().unwrap();
        let order = || events.sorted_events_for_segment(ContourOperand::First, 0);
        let token = crate::CancellationToken::new();
        let run = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                let result = admit();
                assert_eq!(
                    result.as_ref().unwrap_err().to_string(),
                    "curve operation blocked by BudgetExhausted"
                );
                let admission = matches!(
                    result,
                    Err(CurveError::Blocked {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                );
                let ordering = matches!(order(), Err(crate::ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted);
                assert_eq!((admission, ordering), (true, true));
            },
        );
        assert_eq!(
            run.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert!(admit().unwrap().is_empty());
        assert!(order().unwrap().is_empty());
    }

    /// A terminal consumed while collecting events qualifies every later replay,
    /// including a disjoint pair whose event list is empty.
    #[test]
    fn event_and_marker_replay_preserves_terminal_qualification() {
        use crate::{ContourFragmentSet, ContourSplitMarkers, CurveCertainty, PredicatePolicy};
        let source = rectangle(0, 0, 4, 4);
        for cutter in [rectangle(1, -1, 3, 1), rectangle(10, 10, 12, 12)] {
            let events = crate::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                crate::policy::principal_context().observe_approximate_512();
                source.intersect_contour(&cutter).unwrap()
            });
            assert_eq!(events.certainty(), CurveCertainty::Approximate512Consumed);
            let events = events.into_unverified();
            let markers =
                || ContourSplitMarkers::from_intersections(&source, &events, ContourOperand::First);
            assert!(
                matches!(markers(), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
            );
            let markers = crate::evaluate_under(PredicatePolicy::APPROXIMATE_512, markers);
            assert_eq!(markers.certainty(), CurveCertainty::Approximate512Consumed);
            let markers = markers.into_unverified().unwrap();
            let fragments = || ContourFragmentSet::from_split_markers(&source, &markers);
            assert!(
                matches!(fragments(), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
            );
            let replay = crate::evaluate_under(PredicatePolicy::APPROXIMATE_512, fragments);
            assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(
                replay.into_unverified().unwrap().len(),
                source.len() + events.len()
            );
        }
    }

    /// Require a possible join to remain unresolved after a mismatch and let a proved
    /// match settle the disjunction.
    #[test]
    fn unresolved_connectivity_is_not_relabelled_as_a_non_match() {
        assert_eq!(
            combine_connectivity_match(
                Classification::Decided(false),
                Classification::Uncertain(UncertaintyReason::RealSign),
            ),
            Classification::Uncertain(UncertaintyReason::RealSign),
        );
        assert_eq!(
            combine_connectivity_match(
                Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided(true),
            ),
            Classification::Decided(true),
        );
    }

    /// Use the given integer extrema directly. The caller must order both coordinate
    /// ranges.
    pub(super) fn bbox(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Aabb2 {
        Aabb2::new_unchecked(
            Point2::new(Real::from(min_x), Real::from(min_y)),
            Point2::new(Real::from(max_x), Real::from(max_y)),
        )
    }

    /// Connect the corners of a positive-width, positive-height box counterclockwise with
    /// line segments.
    pub(crate) fn rectangle(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Contour2 {
        let points = [
            Point2::new(min_x.into(), min_y.into()),
            Point2::new(max_x.into(), min_y.into()),
            Point2::new(max_x.into(), max_y.into()),
            Point2::new(min_x.into(), max_y.into()),
        ];
        Contour2::try_new(
            (0..points.len())
                .map(|index| {
                    crate::LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .map(Segment2::Line)
                })
                .collect::<CurveResult<Vec<_>>>()
                .unwrap(),
        )
        .unwrap()
    }

    /// Alternate radii at equally spaced angles. The contour uses exact conversions of
    /// rounded floating-point vertices, so the analytic star is only a generator.
    pub(super) fn star(
        vertex_count: usize,
        center: (f64, f64),
        radii: (f64, f64),
        rotation: f64,
    ) -> Contour2 {
        let points = (0..vertex_count)
            .map(|index| {
                let angle = rotation + std::f64::consts::TAU * index as f64 / vertex_count as f64;
                let radius = if index % 2 == 0 { radii.0 } else { radii.1 };
                Point2::new(
                    Real::try_from(center.0 + radius * angle.cos()).unwrap(),
                    Real::try_from(center.1 + radius * angle.sin()).unwrap(),
                )
            })
            .collect::<Vec<_>>();
        Contour2::try_new(
            (0..points.len())
                .map(|index| {
                    crate::LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .map(Segment2::Line)
                })
                .collect::<CurveResult<Vec<_>>>()
                .unwrap(),
        )
        .unwrap()
    }

    /// Compare ordered event records from the exact dyadic and general box sweeps for
    /// two crossing rectangles.
    #[test]
    fn exact_dyadic_line_sweep_matches_exact_box_sweep() {
        let policy = CurveContext::STRICT;
        let first = rectangle(0, 0, 8, 6);
        let second = rectangle(3, -2, 11, 4);
        let first_box = crate::test_support::decided(contour_query_bounds(&first));
        let second_box = crate::test_support::decided(contour_query_bounds(&second));
        let first_boxes = crate::test_support::decided(segment_query_bounds(first.segments()));
        let second_boxes = crate::test_support::decided(segment_query_bounds(second.segments()));
        let exact_box_events = intersect_contours_with_cached_aabbs(
            &first,
            &second,
            first_box.as_ref(),
            second_box.as_ref(),
            &first_boxes,
            &second_boxes,
            None,
            &policy,
        )
        .unwrap();
        let dyadic_events = intersect_contours(&first, &second, &policy).unwrap();

        assert_eq!(dyadic_events, exact_box_events);
    }

    /// Compare retained and ordinary sweep records for two rotated stars and require
    /// fewer than 64 isolated events with no overlap records.
    #[test]
    fn retained_line_candidates_match_unreserved_dense_sweep() {
        let policy = CurveContext::STRICT;
        let first = star(64, (0.0, 0.0), (100.0, 72.0), 0.0);
        let second = star(64, (18.0, 7.0), (96.0, 68.0), std::f64::consts::PI / 64.0);
        let first_boxes = first.exact_dyadic_line_aabbs(&policy).unwrap().unwrap();
        let second_boxes = second.exact_dyadic_line_aabbs(&policy).unwrap().unwrap();
        let retained = intersect_contours_with_retained_line_candidates(
            &first,
            &second,
            &first_boxes,
            &second_boxes,
            &policy,
        )
        .unwrap();
        let unreserved = intersect_contours_with_unreserved_exact_dyadic_line_aabbs(
            &first,
            &second,
            &first_boxes,
            &second_boxes,
            &policy,
        )
        .unwrap();

        assert!(retained.len() < 64);
        assert!(
            retained
                .events()
                .iter()
                .all(|event| matches!(event, ContourIntersection::Point(_)))
        );
        assert_eq!(retained, unreserved);
    }

    /// Enumerate pairs without an index, excluding only proved disjoint boxes. Missing
    /// bounds or uncertain separation keep a candidate.
    fn flat_candidates(
        first: &[Option<Aabb2>],
        second: &[Option<Aabb2>],
        policy: &CurveContext,
    ) -> Vec<(usize, usize)> {
        let mut candidates = Vec::new();
        for (first_index, first_box) in first.iter().enumerate() {
            for (second_index, second_box) in second.iter().enumerate() {
                if !matches!((first_box, second_box), (Some(first_box), Some(second_box))
                    if aabbs_decided_disjoint(first_box, second_box, policy))
                {
                    candidates.push((first_index, second_index));
                }
            }
        }
        candidates
    }

    /// Compare both local and prepared interval scans with flat enumeration in authored
    /// pair order.
    #[test]
    fn indexed_sweep_candidates_match_flat_decided_aabb_filter() {
        let policy = CurveContext::STRICT;
        let first: Vec<_> = (0..128)
            .map(|index| Some(bbox(index * 3, -1, index * 3 + 2, 1)))
            .collect();
        let mut second: Vec<_> = (0..128)
            .map(|index| Some(bbox(index * 3 + 1, 0, index * 3 + 3, 2)))
            .collect();
        second[7] = None;

        let mut swept = Vec::new();
        assert_eq!(
            crate::test_support::decided(
                visit_aabb_pair_candidates(
                    &first,
                    &second,
                    first.len(),
                    second.len(),
                    None,
                    &policy,
                    |first_index, second_index, _| {
                        swept.push((first_index, second_index));
                        Ok::<_, CurveError>(())
                    },
                )
                .expect("candidate visitor succeeds")
            ),
            PairVisit::Complete,
            "large exact boxes support the retained x sweep"
        );
        let mut index = crate::test_support::decided(SegmentAabbXIndex::try_new(
            &second,
            second.len(),
            &policy,
        ))
        .unwrap();
        assert!(crate::test_support::decided(
            index.prepare_interval_queries(&second, &policy)
        ));
        let mut prepared = Vec::new();
        assert_eq!(
            crate::test_support::decided_ok(visit_aabb_pair_candidates(
                &first,
                &second,
                first.len(),
                second.len(),
                Some(&index),
                &policy,
                |first_index, second_index, _| {
                    prepared.push((first_index, second_index));
                    Ok::<_, CurveError>(())
                },
            )),
            PairVisit::Complete
        );
        let flat = flat_candidates(&first, &second, &policy);

        assert_eq!(swept, flat);
        assert_eq!(prepared, flat);
    }

    /// Check the dense schedule against flat enumeration and require box certificates on
    /// its known candidates.
    #[test]
    fn dense_ranked_candidates_match_flat_decided_aabb_filter() {
        let policy = CurveContext::STRICT;
        let first: Vec<_> = (0..64)
            .map(|index| Some(bbox(0, index * 3, 10, index * 3 + 2)))
            .collect();
        let mut second: Vec<_> = (0..64)
            .map(|index| Some(bbox(10, index * 3 + 2, 15, index * 3 + 4)))
            .collect();
        second[7] = None;

        let mut ranked = Vec::new();
        assert_eq!(
            crate::test_support::decided(
                visit_aabb_pair_candidates(
                    &first,
                    &second,
                    first.len(),
                    second.len(),
                    None,
                    &policy,
                    |first_index, second_index, aabb_overlap_certified| {
                        ranked.push((first_index, second_index, aabb_overlap_certified));
                        Ok::<_, CurveError>(())
                    },
                )
                .expect("candidate visitor succeeds")
            ),
            PairVisit::Complete,
            "dense exact boxes support the retained rank schedule"
        );
        assert_eq!(
            ranked
                .iter()
                .map(|&(first, second, _)| (first, second))
                .collect::<Vec<_>>(),
            flat_candidates(&first, &second, &policy),
        );
        assert!(
            ranked
                .iter()
                .all(|&(_, second, certified)| certified == (second != 7))
        );
    }

    /// Retain unknown boxes and stop the visitor at its first error without restarting a
    /// fallback scan.
    #[test]
    fn aabb_candidates_preserve_unknown_queries_and_visitor_errors() {
        for count in [16, 64, 128] {
            let mut first = (0..count)
                .map(|index| Some(bbox(index * 3, -1, index * 3 + 2, 1)))
                .collect::<Vec<_>>();
            let mut second = (0..count)
                .map(|index| Some(bbox(index * 3 + 1, 0, index * 3 + 3, 2)))
                .collect::<Vec<_>>();
            first[3] = None;
            second[7] = None;
            let mut candidates = Vec::new();
            let result = visit_aabb_pair_candidates(
                &first,
                &second,
                first.len(),
                second.len(),
                None,
                &CurveContext::STRICT,
                |first_index, second_index, _| {
                    candidates.push((first_index, second_index));
                    Ok::<_, &'static str>(())
                },
            );
            assert_eq!(result, Ok(Classification::Decided(PairVisit::Complete)));
            assert_eq!(
                candidates,
                flat_candidates(&first, &second, &CurveContext::STRICT)
            );
            assert_eq!(
                candidates.iter().filter(|(first, _)| *first == 3).count(),
                count as usize
            );

            let mut visits = 0;
            let result = visit_aabb_pair_candidates(
                &first,
                &second,
                first.len(),
                second.len(),
                None,
                &CurveContext::STRICT,
                |_, _, _| {
                    visits += 1;
                    Err("retained kernel blocker")
                },
            );
            assert_eq!(result, Err("retained kernel blocker"));
            assert_eq!(visits, 1);
        }
    }

    /// Recover increasing order for `1` and `1 + 2⁻¹⁰⁰` when both round to the same
    /// binary64 value.
    #[test]
    fn preview_min_x_sort_recovers_from_rounded_ties() {
        let policy = CurveContext::STRICT;
        let one = Real::one();
        let epsilon = (Real::one() / Real::from(1_u128 << 100)).unwrap();
        let larger = &one + epsilon;
        assert_eq!(one.to_f64_lossy(), larger.to_f64_lossy());
        let boxes = [
            Some(Aabb2::new_unchecked(
                Point2::new(larger.clone(), Real::zero()),
                Point2::new(larger, Real::zero()),
            )),
            Some(Aabb2::new_unchecked(
                Point2::new(one.clone(), Real::zero()),
                Point2::new(one, Real::zero()),
            )),
        ];

        let index =
            crate::test_support::decided(SegmentAabbXIndex::try_new(&boxes, boxes.len(), &policy))
                .unwrap();

        assert_eq!(index.ordered, [1, 0]);
    }
}

/// Storage and cancellation regressions for native sweep and winding queries.
#[cfg(test)]
mod storage_tests;

/// Exact sweep ordering and caller-supplied event admission.
#[cfg(test)]
mod order_tests;
