//! Exactness-aware axis-aligned bounding boxes for planar curve primitives.
//!
//! A decided separation can exclude a candidate before an intersection or
//! membership test. A geometric decline keeps the candidate. Work or
//! storage failure while computing bounds blocks the query.

use std::cmp::Ordering;

use hyperreal::Real;

use crate::classify::compare_reals;
use crate::region::LineArcRegion2;
use crate::{
    CircularArc2, Classification, Contour2, CurveContext, CurveResult, CurveString2, LineSeg2,
    Point2, Segment2, UncertaintyReason,
};

/// An axis-aligned bounding box for two-dimensional curve geometry.
///
/// The box is closed: points on `min`/`max` edges are considered contained and
/// two boxes whose edges touch are considered overlapping. Construction and
/// enclosure evidence use only certified decisions, independently of topology
/// or preview policy. Unresolved ordering returns uncertainty unless the source
/// primitive provides a certified conservative envelope.
#[derive(Clone, Debug, PartialEq)]
pub struct Aabb2 {
    /// Coordinatewise lower corner of an ordered box.
    min: Point2,
    /// Coordinatewise upper corner of an ordered box.
    max: Point2,
}

impl Aabb2 {
    /// Constructs a box without checking `min <= max`.
    ///
    /// Prefer the geometry constructors unless the caller already proved the
    /// coordinate ordering.
    pub const fn new_unchecked(min: Point2, max: Point2) -> Self {
        Self { min, max }
    }

    /// Constructs a zero-area box containing exactly one point.
    pub fn from_point(point: Point2) -> Self {
        Self {
            min: point.clone(),
            max: point,
        }
    }

    /// Constructs the smallest box containing all supplied points.
    ///
    /// Empty input is reported as unsupported because there is no neutral finite
    /// bounding box for an empty point set in this crate's Real model.
    /// Ordering uses strict comparisons. An undecided comparison or a denied
    /// work scope stops the scan without publishing partial bounds. The work
    /// checks cannot interrupt an iterator while it produces the next point.
    /// A singleton shares its point. For longer inputs, refusal of either
    /// final corner returns [`UncertaintyReason::StorageUnavailable`].
    pub fn from_points<'a, I>(points: I) -> Classification<Self>
    where
        I: IntoIterator<Item = &'a Point2>,
    {
        crate::policy::classify_with_work(|| {
            let mut points = points.into_iter();
            let Some(first) = points.next() else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };

            let Some(second) = points.next() else {
                return Classification::Decided(Self::from_point(first.clone()));
            };
            // The initial bounds coincide. One certified comparison per axis
            // establishes both extrema; comparing the same pair twice adds no proof.
            let Some((mut min_x, mut max_x)) = ordered_coordinate_pair(first.x(), second.x())
            else {
                return Classification::Uncertain(UncertaintyReason::Ordering);
            };
            let Some((mut min_y, mut max_y)) = ordered_coordinate_pair(first.y(), second.y())
            else {
                return Classification::Uncertain(UncertaintyReason::Ordering);
            };

            for point in points {
                decided!(crate::policy::decided_after_work(()));
                if include_coordinate(&mut min_x, &mut max_x, point.x()).is_none()
                    || include_coordinate(&mut min_y, &mut max_y, point.y()).is_none()
                {
                    return Classification::Uncertain(UncertaintyReason::Ordering);
                }
            }

            Self::from_ordered_extrema(min_x, min_y, max_x, max_y)
        })
    }

    /// Allocate a candidate extremum or stored corner without losing the
    /// reason for a refused point owner.
    pub(crate) fn bound_point(x: Real, y: Real) -> Classification<Point2> {
        let allocate = || Point2::try_new(x, y);
        #[cfg(test)]
        let allocate = || tests::allocate_bound_point(allocate);
        allocate().map_or_else(crate::policy::projection_failure, Classification::Decided)
    }

    /// Store both corners after the caller has established their order.
    /// A refusal drops the first corner before a partial box can escape.
    pub(crate) fn from_ordered_extrema(
        min_x: Real,
        min_y: Real,
        max_x: Real,
        max_y: Real,
    ) -> Classification<Self> {
        crate::policy::decided_after_work(Self {
            min: decided!(Self::bound_point(min_x, min_y)),
            max: decided!(Self::bound_point(max_x, max_y)),
        })
    }

    /// Widen each axis by a known nonnegative radius. This encloses every
    /// displacement of Euclidean length at most that radius, in any direction.
    pub(crate) fn expanded_by(&self, radius: &Real) -> Classification<Self> {
        Self::from_ordered_extrema(
            self.min_x() - radius,
            self.min_y() - radius,
            self.max_x() + radius,
            self.max_y() + radius,
        )
    }

    /// Constructs the bounding box of a finite line segment.
    pub fn from_line(line: &LineSeg2) -> Classification<Self> {
        Self::from_points([line.start(), line.end()])
    }

    /// Constructs the bounding box of a finite circular arc.
    ///
    /// Use both endpoints and cardinal extrema on the selected sweep. If endpoint
    /// ordering, sweep membership or an extremum comparison is undecided, use an
    /// envelope of the full circle and both stored endpoints. A square-root
    /// failure from the stored radius is propagated. Work or storage
    /// refusal stops construction even when a full circle would fit.
    pub fn from_arc(arc: &CircularArc2) -> CurveResult<Classification<Self>> {
        crate::policy::classify_result_with_work(|| {
            let endpoints = crate::policy::classification_after_work(Self::from_points([
                arc.start(),
                arc.end(),
            ]));
            let mut bbox = match endpoints {
                Classification::Decided(bbox) => bbox,
                Classification::Uncertain(UncertaintyReason::Ordering) => {
                    return Ok(Self::arc_circle_envelope(
                        arc,
                        &arc.radius_squared().sqrt()?,
                    ));
                }
                blocked => return Ok(blocked),
            };
            let radius = arc.radius_squared().sqrt()?;
            let center = arc.center();
            let candidates = [
                decided!(
                    Self::bound_point(center.x() + &radius, center.y().clone()),
                    Ok
                ),
                decided!(
                    Self::bound_point(center.x() - &radius, center.y().clone()),
                    Ok
                ),
                decided!(
                    Self::bound_point(center.x().clone(), center.y() + &radius),
                    Ok
                ),
                decided!(
                    Self::bound_point(center.x().clone(), center.y() - &radius),
                    Ok
                ),
            ];
            for candidate in &candidates {
                let on_sweep =
                    arc.contains_sweep_point_with_policy(candidate, &CurveContext::STRICT);
                match decided!(crate::policy::optional_predicate(on_sweep), Ok) {
                    Some(false) => continue,
                    Some(true)
                        if decided!(
                            crate::policy::optional_predicate(bbox.include_point(candidate)),
                            Ok
                        )
                        .is_some() => {}
                    _ => return Ok(Self::arc_circle_envelope(arc, &radius)),
                }
            }
            Ok(Classification::Decided(bbox))
        })
    }

    /// Enclose the circle without deciding its sweep. When endpoint incidence
    /// lacks a certificate, each half-extent must also bound both endpoint
    /// displacements. Adding two nonnegative extents bounds either one if
    /// their maximum cannot be selected.
    fn arc_circle_envelope(arc: &CircularArc2, radius: &Real) -> Classification<Self> {
        let center = arc.center();
        let extent = |origin: &Real, start: &Real, end: &Real| {
            let mut bound = radius.clone();
            if !arc.endpoints_on_stored_circle_are_certified() {
                for coordinate in [start, end] {
                    let displacement = (coordinate - origin).abs();
                    match compare_reals(&displacement, &bound, &CurveContext::STRICT) {
                        Some(Ordering::Greater) => bound = displacement,
                        Some(Ordering::Less | Ordering::Equal) => {}
                        None => bound += displacement,
                    }
                }
            }
            bound
        };
        let x = extent(center.x(), arc.start().x(), arc.end().x());
        let y = extent(center.y(), arc.start().y(), arc.end().y());
        Self::from_ordered_extrema(
            center.x() - &x,
            center.y() - &y,
            center.x() + x,
            center.y() + y,
        )
    }

    /// Constructs the bounding box of a native line or circular-arc segment.
    pub fn from_segment(segment: &Segment2) -> CurveResult<Classification<Self>> {
        match segment {
            Segment2::Line(line) => Ok(Self::from_line(line)),
            Segment2::Arc(arc) => Self::from_arc(arc),
        }
    }

    /// Enclose every segment of an open string. A line endpoint can be skipped
    /// when its equality to the following start is established.
    pub fn from_curve_string(curve: &CurveString2) -> CurveResult<Classification<Self>> {
        if curve
            .segments()
            .iter()
            .all(|segment| matches!(segment, Segment2::Line(_)))
        {
            let segments = curve.segments();
            return Ok(Self::from_points(segments.iter().enumerate().flat_map(
                |(index, segment)| {
                    let end = segment.end();
                    let repeats_next_start = segments
                        .get(index + 1)
                        .is_some_and(|next| end == next.start());
                    std::iter::once(segment.start()).chain((!repeats_next_start).then_some(end))
                },
            )));
        }

        let mut segments = curve.segments().iter();
        let Some(first) = segments.next() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };

        let mut bbox = decided!(Self::from_segment(first)?, Ok);

        for segment in segments {
            let segment_bbox = decided!(Self::from_segment(segment)?, Ok);
            bbox = decided!(bbox.union(&segment_bbox), Ok);
        }

        Ok(Classification::Decided(bbox))
    }

    /// Enclose the stored segments. For a proved closed line chain, the starts
    /// already cover every endpoint. Unchecked contours also account for unmatched ends.
    pub fn from_contour(contour: &Contour2) -> CurveResult<Classification<Self>> {
        if contour.has_certified_connections()
            && contour
                .segments()
                .iter()
                .all(|segment| matches!(segment, Segment2::Line(_)))
        {
            // A contour is closed and endpoint-connected, so its segment starts
            // are exactly its distinct authored vertex visits. The final end is
            // the first start and need not be compared again.
            return Ok(Self::from_points(
                contour.segments().iter().map(Segment2::start),
            ));
        }
        Self::from_curve_string(contour.curve_string())
    }

    /// Enclose the boundary by visiting material contours and then holes.
    /// An empty region has no box and returns `Unsupported`. Stop on the
    /// first failed contour or union, retaining its error or uncertainty.
    pub(crate) fn from_region(region: &LineArcRegion2) -> CurveResult<Classification<Self>> {
        let mut contours = region.contours();
        let Some(first) = contours.next() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };

        let mut bbox = decided!(Self::from_contour(first)?, Ok);

        for contour in contours {
            let contour_bbox = decided!(Self::from_contour(contour)?, Ok);
            bbox = decided!(bbox.union(&contour_bbox), Ok);
        }

        Ok(Classification::Decided(bbox))
    }

    /// Returns the minimum corner.
    pub const fn min(&self) -> &Point2 {
        &self.min
    }

    /// Returns the maximum corner.
    pub const fn max(&self) -> &Point2 {
        &self.max
    }

    /// Returns the minimum x coordinate.
    pub fn min_x(&self) -> &Real {
        self.min.x()
    }

    /// Returns the minimum y coordinate.
    pub fn min_y(&self) -> &Real {
        self.min.y()
    }

    /// Returns the maximum x coordinate.
    pub fn max_x(&self) -> &Real {
        self.max.x()
    }

    /// Returns the maximum y coordinate.
    pub fn max_y(&self) -> &Real {
        self.max.y()
    }

    /// Classifies whether the stored corners satisfy `min <= max` on both axes.
    ///
    /// This certifies boxes that entered through [`Self::new_unchecked`] before
    /// they are retained as provenance-bearing evidence. A denied work
    /// scope takes precedence over an unresolved ordering.
    pub fn has_valid_ordering(&self) -> Classification<bool> {
        crate::policy::classify_with_work(|| {
            let Some(x_order) = compare_reals(self.min_x(), self.max_x(), &CurveContext::STRICT)
            else {
                return Classification::Uncertain(UncertaintyReason::Ordering);
            };
            let Some(y_order) = compare_reals(self.min_y(), self.max_y(), &CurveContext::STRICT)
            else {
                return Classification::Uncertain(UncertaintyReason::Ordering);
            };
            Classification::Decided(
                !matches!(x_order, Ordering::Greater) && !matches!(y_order, Ordering::Greater),
            )
        })
    }

    /// Expand the stored extrema to include `point` using strict coordinate
    /// comparisons. Both axes are computed before either corner is replaced.
    /// An undecided comparison returns `UncertaintyReason::Ordering`.
    /// Ordering, work and storage failures all leave the input box intact.
    pub fn include_point(&mut self, point: &Point2) -> Classification<()> {
        decided!(crate::policy::decided_after_work(()));
        let mut min_x = self.min.x().clone();
        let mut min_y = self.min.y().clone();
        let mut max_x = self.max.x().clone();
        let mut max_y = self.max.y().clone();

        if include_coordinate(&mut min_x, &mut max_x, point.x()).is_none()
            || include_coordinate(&mut min_y, &mut max_y, point.y()).is_none()
        {
            return crate::policy::classification_after_work(Classification::Uncertain(
                UncertaintyReason::Ordering,
            ));
        }

        *self = decided!(Self::from_ordered_extrema(min_x, min_y, max_x, max_y));
        Classification::Decided(())
    }

    /// Returns the smallest box containing both inputs.
    pub fn union(&self, other: &Self) -> Classification<Self> {
        let mut merged = self.clone();
        match merged.include_point(other.min()) {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
        match merged.include_point(other.max()) {
            Classification::Decided(()) => Classification::Decided(merged),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }
    }

    /// Returns an exact-rational outer envelope without ordering either stored
    /// endpoint against an unrelated algebraic value.
    ///
    /// Every coordinate interval is a certified enclosure supplied by
    /// `hyperreal`; choosing the lower enclosure for `min` and the upper
    /// enclosure for `max` can only widen this box.  This is therefore safe in
    /// STRICT as well as APPROXIMATE_512 and does not consume an approximate
    /// equality decision. Initial queries use 32-bit computable precision;
    /// further refinement increases it without imposing a fixed ceiling on
    /// separation. Exact rational coordinates retain their original values.
    /// Missing coordinate intervals or unrepresentable precision decline
    /// conversion. A refused corner or work limit blocks the caller.
    pub(crate) fn certified_rational_outer_envelope(
        &self,
        refinement_steps: usize,
    ) -> Classification<Option<Self>> {
        crate::policy::classify_with_work(|| {
            let coordinates = || {
                let precision = -i32::try_from(refinement_steps.max(32)).ok()?;
                let [min_x, _] = self.min_x().certified_rational_interval(precision)?;
                let [min_y, _] = self.min_y().certified_rational_interval(precision)?;
                let [_, max_x] = self.max_x().certified_rational_interval(precision)?;
                let [_, max_y] = self.max_y().certified_rational_interval(precision)?;
                Some([min_x, min_y, max_x, max_y].map(Real::new))
            };
            let Some([min_x, min_y, max_x, max_y]) = coordinates() else {
                return Classification::Decided(None);
            };
            Self::from_ordered_extrema(min_x, min_y, max_x, max_y).map(Some)
        })
    }

    /// Keep the existing enclosure if rational intervals are unavailable.
    /// A denied conversion still blocks the consuming proof.
    pub(crate) fn prefer_rational_envelope(self, refinement_steps: usize) -> Classification<Self> {
        self.certified_rational_outer_envelope(refinement_steps)
            .map(|bounds| bounds.unwrap_or(self))
    }

    /// Exclude a pair only when both optional boxes exist and a separating
    /// axis is certified. Callers must propagate failed hull reservations
    /// before passing the remaining geometric evidence.
    pub(crate) fn prove_separation(
        first: Option<Self>,
        second: Option<Self>,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let (Some(first), Some(second)) = (first, second) else {
            return crate::policy::decided_after_work(false);
        };
        crate::policy::optional_predicate(first.overlaps_with_policy(&second, policy))
            .map(|overlap| overlap == Some(false))
    }

    /// Classifies whether this closed box contains `point`.
    /// Denied shared work blocks the decision even for rational coordinates.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            crate::policy::classify_with_work(|| {
                self.contains_point_with_policy(point, &crate::policy::principal_context())
            }),
        )
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if !policy.is_edge_preview() {
            return match policy.consume_predicate(hyperlimit::point_in_ordered_aabb2_coordinates(
                [self.min_x(), self.min_y()],
                [self.max_x(), self.max_y()],
                [point.x(), point.y()],
                policy.predicate_policy(),
            )) {
                Some(value) => Classification::Decided(value),
                None => Classification::Uncertain(UncertaintyReason::Ordering),
            };
        }

        let Some(x_inside) = real_between(point.x(), self.min_x(), self.max_x(), policy) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        if !x_inside {
            return Classification::Decided(false);
        }

        let Some(y_inside) = real_between(point.y(), self.min_y(), self.max_y(), policy) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        Classification::Decided(y_inside)
    }

    /// Classifies whether two closed boxes overlap.
    ///
    /// Edge and corner contacts count as overlap. This inclusive convention is
    /// necessary for tangent, endpoint, and shared-boundary curve topology.
    /// Denied shared work blocks the decision even for rational coordinates.
    pub fn overlaps(&self, other: &Self) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            crate::policy::classify_with_work(|| {
                self.overlaps_with_policy(other, &crate::policy::principal_context())
            }),
        )
    }

    /// [`Self::overlaps`] under an explicit predicate policy.
    pub(crate) fn overlaps_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if !policy.is_edge_preview() {
            return match policy.consume_predicate(hyperlimit::ordered_aabb2s_intersect_coordinates(
                [self.min_x(), self.min_y()],
                [self.max_x(), self.max_y()],
                [other.min_x(), other.min_y()],
                [other.max_x(), other.max_y()],
                policy.predicate_policy(),
            )) {
                Some(value) => Classification::Decided(value),
                None => Classification::Uncertain(UncertaintyReason::Ordering),
            };
        }

        for (direction, (left, right)) in [
            (self.max_x(), other.min_x()),
            (other.max_x(), self.min_x()),
            (self.max_y(), other.min_y()),
            (other.max_y(), self.min_y()),
        ]
        .into_iter()
        .enumerate()
        {
            #[cfg(not(feature = "dispatch-trace"))]
            let _ = direction;
            match real_less(left, right, policy) {
                Some(true) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "aabb-overlap",
                        match direction {
                            0 => "separated-first-x",
                            1 => "separated-second-x",
                            2 => "separated-first-y",
                            3 => "separated-second-y",
                            _ => unreachable!("AABB has four directed separation tests"),
                        },
                    );
                    return Classification::Decided(false);
                }
                Some(false) => {}
                None => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record("hypercurve", "aabb-overlap", "uncertain");
                    return Classification::Uncertain(UncertaintyReason::Ordering);
                }
            }
        }

        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record("hypercurve", "aabb-overlap", "overlap");
        Classification::Decided(true)
    }

    /// Returns the sole point in the intersection of two closed boxes.
    ///
    /// `None` means the boxes are disjoint or their intersection has positive
    /// extent in at least one axis. Uncertain coordinate order, denied work
    /// and refusal of the shared point owner remain explicit.
    pub fn singleton_intersection(&self, other: &Self) -> Classification<Option<Point2>> {
        crate::policy::classify_with_work(|| {
            let x = decided!(singleton_interval_intersection(
                self.min_x(),
                self.max_x(),
                other.min_x(),
                other.max_x(),
            ));
            let y = decided!(singleton_interval_intersection(
                self.min_y(),
                self.max_y(),
                other.min_y(),
                other.max_y(),
            ));
            match x.zip(y) {
                Some((x, y)) => Self::bound_point(x, y).map(Some),
                None => crate::policy::decided_after_work(None),
            }
        })
    }
}

/// Return the shared coordinate only when the larger lower bound equals the smaller upper bound.
fn singleton_interval_intersection(
    first_min: &Real,
    first_max: &Real,
    second_min: &Real,
    second_max: &Real,
) -> Classification<Option<Real>> {
    let lower = match compare_reals(first_min, second_min, &CurveContext::STRICT) {
        Some(Ordering::Less) => second_min,
        Some(Ordering::Equal | Ordering::Greater) => first_min,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    let upper = match compare_reals(first_max, second_max, &CurveContext::STRICT) {
        Some(Ordering::Less | Ordering::Equal) => first_max,
        Some(Ordering::Greater) => second_max,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    match compare_reals(lower, upper, &CurveContext::STRICT) {
        Some(Ordering::Equal) => Classification::Decided(Some(lower.clone())),
        Some(Ordering::Less | Ordering::Greater) => Classification::Decided(None),
        None => Classification::Uncertain(UncertaintyReason::Ordering),
    }
}

/// Keep one enclosure or geometric decline per source segment. Reserve
/// the whole table first. A denied construction discards the prefix,
/// preserving the reason even if a later segment would prove a hit.
pub(crate) fn segment_query_bounds(segments: &[Segment2]) -> Classification<Vec<Option<Aabb2>>> {
    decided!(crate::policy::decided_after_work(()));
    let mut boxes = decided!(crate::storage::workspace(segments.len()));
    for segment in segments {
        boxes.push(decided!(crate::policy::optional_coordinate_proof(
            Aabb2::from_segment(segment)
        )));
    }
    crate::policy::decided_after_work(boxes)
}

/// Allow exact traversal after an unavailable contour box. A resource
/// failure blocks the traversal before it can replace the missing proof.
pub(crate) fn contour_query_bounds(contour: &Contour2) -> Classification<Option<Aabb2>> {
    crate::policy::optional_coordinate_proof(Aabb2::from_contour(contour))
}

/// Prune a pair only when its closed boxes are decided disjoint under the supplied policy.
pub(crate) fn aabbs_decided_disjoint(first: &Aabb2, second: &Aabb2, policy: &CurveContext) -> bool {
    matches!(
        first.overlaps_with_policy(second, policy),
        Classification::Decided(false)
    )
}

/// Test for a decided exterior point, preserving boundary and undecided candidates.
pub(crate) fn aabb_decided_misses_point(
    bbox: &Aabb2,
    point: &Point2,
    policy: &CurveContext,
) -> bool {
    matches!(
        bbox.contains_point_with_policy(point, policy),
        Classification::Decided(false)
    )
}

/// Certify that every enclosed x is greater than the query x for positive-ray winding.
pub(crate) fn aabb_decided_strictly_right_of_point(
    bbox: &Aabb2,
    point: &Point2,
    policy: &CurveContext,
) -> bool {
    matches!(
        compare_reals(bbox.min_x(), point.x(), policy),
        Some(Ordering::Greater)
    )
}

/// Use one strict comparison to establish both extrema for the first two coordinates.
fn ordered_coordinate_pair(first: &Real, second: &Real) -> Option<(Real, Real)> {
    Some(match compare_reals(second, first, &CurveContext::STRICT)? {
        Ordering::Less => (second.clone(), first.clone()),
        Ordering::Equal => (first.clone(), first.clone()),
        Ordering::Greater => (first.clone(), second.clone()),
    })
}

/// Update a pair of working extrema by strict comparisons. The caller stages both axes before publishing.
fn include_coordinate(min: &mut Real, max: &mut Real, value: &Real) -> Option<()> {
    if matches!(
        compare_reals(value, min, &CurveContext::STRICT)?,
        Ordering::Less
    ) {
        *min = value.clone();
    }
    if matches!(
        compare_reals(value, max, &CurveContext::STRICT)?,
        Ordering::Greater
    ) {
        *max = value.clone();
    }
    Some(())
}

/// Use the edge-preview tolerance on finite projected values, otherwise compare under the selected policy.
fn real_less(left: &Real, right: &Real, policy: &CurveContext) -> Option<bool> {
    if policy.is_edge_preview()
        && let (Some(left), Some(right)) = (left.to_f64_lossy(), right.to_f64_lossy())
        && left.is_finite()
        && right.is_finite()
    {
        return Some(left < right - edge_preview_tolerance());
    }

    Some(matches!(
        compare_reals(left, right, policy)?,
        Ordering::Less
    ))
}

/// Test closed interval membership with preview tolerance where available. Otherwise a finite estimate can schedule the first bound check.
fn real_between(value: &Real, min: &Real, max: &Real, policy: &CurveContext) -> Option<bool> {
    if policy.is_edge_preview()
        && let (Some(value), Some(min), Some(max)) =
            (value.to_f64_lossy(), min.to_f64_lossy(), max.to_f64_lossy())
        && value.is_finite()
        && min.is_finite()
        && max.is_finite()
    {
        let tolerance = edge_preview_tolerance();
        return Some(value >= min - tolerance && value <= max + tolerance);
    }

    // Approximation only chooses which exact bound to test first. Values above
    // a box are common in broad-phase scans; checking the upper bound first in
    // that case avoids an otherwise guaranteed lower-bound comparison without
    // allowing the lossy view to decide topology.
    let check_upper_first = matches!(
        (
            value.to_f64_lossy(),
            min.to_f64_lossy(),
            max.to_f64_lossy(),
        ),
        (Some(value), Some(_), Some(max)) if value.is_finite() && max.is_finite() && value > max
    );
    if check_upper_first {
        let upper = compare_reals(value, max, policy)?;
        if matches!(upper, Ordering::Greater) {
            return Some(false);
        }
        let lower = compare_reals(value, min, policy)?;
        return Some(!matches!(lower, Ordering::Less));
    }

    let lower = compare_reals(value, min, policy)?;
    if matches!(lower, Ordering::Less) {
        return Some(false);
    }
    let upper = compare_reals(value, max, policy)?;
    Some(!matches!(upper, Ordering::Greater))
}

/// Use the larger configured preview tolerance, falling back to the default when no preview scope is present.
fn edge_preview_tolerance() -> f64 {
    crate::policy::preview_tolerance()
        .map(|tolerance| tolerance.absolute.max(tolerance.relative))
        .unwrap_or(1e-12)
}

/// Construction and enclosure witnesses for strict coordinates, optional bounds and preview scopes.
#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::policy::resolve_certified_value;
    use crate::{CurveCertainty, CurvePreviewOptions};

    thread_local! {
        /// Count box point owners only. Scalar temporaries may share the
        /// same layout and use an infallible allocator.
        static SKIP_POINTS: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
    }

    /// Arm the allocator only inside the chosen fallible point constructor.
    pub(super) fn allocate_bound_point(
        allocate: impl FnOnce() -> CurveResult<Point2>,
    ) -> CurveResult<Point2> {
        if let Some(skip) = SKIP_POINTS.take() {
            if skip == 0 {
                return crate::bezier_offset::refuse_matching_row::<(usize, [Real; 2]), _>(
                    1, 0, allocate,
                );
            }
            SKIP_POINTS.set(Some(skip - 1));
        }
        allocate()
    }

    /// Require the query to reach and refuse the specified point owner.
    /// Preserve a pending corner index on a rejected nested call and
    /// discard it if the enclosing query unwinds.
    pub(crate) fn refuse_bound_point<T>(skip: usize, query: impl FnOnce() -> T) -> T {
        let (result, pending) = crate::storage::with_allocation_probe(&SKIP_POINTS, skip, query);
        assert_eq!(pending, None, "missing point allocation");
        result
    }

    /// A caught panic before the first corner must leave both owners
    /// available to the next box on this thread.
    #[cfg(panic = "unwind")]
    #[test]
    fn bound_point_scope_clears_after_unwind() {
        let aborted = std::panic::catch_unwind(|| {
            refuse_bound_point(0, || panic!("before either corner"));
        });
        assert!(aborted.is_err());
        let bounds = Aabb2::from_points(&[pt!(1, 4), pt!(3, 2)]);
        assert_eq!(
            bounds,
            Classification::Decided(Aabb2::new_unchecked(pt!(1, 2), pt!(3, 4)))
        );
    }

    /// Reject a nested refusal without moving the outer target from
    /// the upper corner to the lower one.
    #[cfg(panic = "unwind")]
    #[test]
    fn bound_point_scope_keeps_outer_skip() {
        let refused = refuse_bound_point(1, || {
            let nested = std::panic::catch_unwind(|| refuse_bound_point(0, || {}));
            assert!(nested.is_err());
            let first = Aabb2::bound_point(r!(1), r!(2));
            let second = Aabb2::bound_point(r!(3), r!(4));
            (first, second)
        });
        assert_eq!(refused.0, Classification::Decided(pt!(1, 2)));
        assert_eq!(
            refused.1,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }

    /// Deny either shared point owner during insertion and expansion.
    /// Even a refused upper corner must leave both old extrema available.
    #[test]
    fn aabb_corner_refusal_is_atomic() {
        let original = Aabb2::from_point(pt!(0, 0));
        let point = pt!(-2, 3);
        let radius = r!(2);
        let mut bounds = original.clone();
        for skip in 0..2 {
            assert_eq!(
                refuse_bound_point(skip, || bounds.include_point(&point)),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(bounds, original);
            assert_eq!(
                refuse_bound_point(skip, || bounds.expanded_by(&radius)),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        crate::test_support::after_denial(|| {
            assert_eq!(
                bounds.include_point(&point),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(bounds, original);
        assert_eq!(bounds.include_point(&point), Classification::Decided(()));
        assert_eq!(bounds, Aabb2::new_unchecked(pt!(-2, 0), pt!(0, 3)));
        assert_eq!(
            bounds.expanded_by(&radius),
            Classification::Decided(Aabb2::new_unchecked(pt!(-4, -2), pt!(2, 5)))
        );
    }

    /// The first quadrant touches both positive cardinal extrema.
    /// Refuse both initial corners, all four candidates and both corners
    /// of each accepted extremum. A full disk cannot replace a denied insertion.
    #[test]
    fn arc_bounds_refuse_cardinal_storage() {
        let arc = CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap();
        let query = || Aabb2::from_arc(&arc).unwrap();
        for skip in 0..10 {
            assert_eq!(
                refuse_bound_point(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        let expected = Aabb2::new_unchecked(pt!(0, 0), pt!(1, 1));
        assert_eq!(query(), Classification::Decided(expected));
    }

    /// An unavailable precision can retain the old box. An allocation
    /// failure must block even when the original corners are rational.
    #[test]
    fn rational_envelope_refusal_blocks_reuse() {
        let bounds = Aabb2::from_point(pt!(1, 2));
        let query = || bounds.clone().prefer_rational_envelope(0);
        for skip in 0..2 {
            assert_eq!(
                refuse_bound_point(skip, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            refuse_bound_point(0, || bounds.singleton_intersection(&bounds)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            bounds.singleton_intersection(&bounds),
            Classification::Decided(Some(pt!(1, 2)))
        );
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(
            bounds.certified_rational_outer_envelope(usize::MAX),
            Classification::Decided(None)
        );
        assert_eq!(bounds.clone().prefer_rational_envelope(usize::MAX), query());
        assert_eq!(query(), Classification::Decided(bounds));
    }

    /// A single shared corner witnesses inclusive overlap. Even exact
    /// integer coordinates require a live work scope to publish a decision.
    #[test]
    fn closed_box_predicates_check_denied_work() {
        let a = Aabb2::new_unchecked(pt!(0, 0), pt!(1, 1));
        let b = Aabb2::new_unchecked(pt!(1, 1), pt!(3, 2));
        let reason = UncertaintyReason::BudgetExhausted;
        let error = crate::ExactCurveError::blocked_unattributed(
            crate::CurveOperation2::Classification,
            reason,
        );
        crate::test_support::after_denial(|| {
            assert_eq!(a.has_valid_ordering(), Classification::Uncertain(reason));
            assert_eq!(
                a.singleton_intersection(&b),
                Classification::Uncertain(reason)
            );
            assert_eq!(a.contains_point(b.min()).unwrap_err(), error);
            assert_eq!(a.overlaps(&b).unwrap_err(), error);
        });
        assert_eq!(a.has_valid_ordering(), Classification::Decided(true));
        assert_eq!(
            a.singleton_intersection(&b),
            Classification::Decided(Some(pt!(1, 1)))
        );
        assert!(a.contains_point(b.min()).unwrap());
        assert!(a.overlaps(&b).unwrap());
    }

    /// Verify each decided point, segment, insertion or union box encloses both exact source points under both policies.
    #[test]
    fn aabb_construction_keeps_exact_input_points() {
        for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
            for operation in 0..4 {
                for axis in 0..2 {
                    for reverse in [false, true] {
                        // Fresh positive values whose signs need more than 512
                        // bits prevent earlier proofs from warming this query.
                        let exponent = 607
                            + operation * 4
                            + axis * 2
                            + i64::from(reverse)
                            + i64::from(policy == CurveContext::STRICT) * 16;
                        let epsilon =
                            Real::one() - Real::from(2_i8).powi_i64(-exponent).unwrap().cos();
                        let mut points = [
                            Point2::from_values(0, 0),
                            if axis == 0 {
                                Point2::new(epsilon, Real::one())
                            } else {
                                Point2::new(Real::one(), epsilon)
                            },
                        ];
                        if reverse {
                            points.reverse();
                        }
                        let outcome = resolve_certified_value(&policy, |_| match operation {
                            0 => Aabb2::from_points(&points),
                            1 => Aabb2::from_line(
                                &LineSeg2::try_new(points[0].clone(), points[1].clone()).unwrap(),
                            ),
                            2 => {
                                let mut bounds = Aabb2::from_point(points[0].clone());
                                bounds.include_point(&points[1]).map(|()| bounds)
                            }
                            3 => Aabb2::from_point(points[0].clone())
                                .union(&Aabb2::from_point(points[1].clone())),
                            _ => unreachable!(),
                        });
                        assert_eq!(
                            outcome.certainty,
                            CurveCertainty::Certified,
                            "operation={operation}, axis={axis}, reverse={reverse}, policy={policy:?}",
                        );
                        // An optional bound may decline unresolved order. A
                        // returned bound must contain every source coordinate.
                        let Classification::Decided(bounds) = outcome.value else {
                            continue;
                        };
                        for point in &points {
                            for (lower, upper, value) in [
                                (bounds.min_x(), bounds.max_x(), point.x()),
                                (bounds.min_y(), bounds.max_y(), point.y()),
                            ] {
                                assert!(matches!(
                                    lower.certified_cmp_until(value, -3200).ordering(),
                                    Some(Ordering::Less | Ordering::Equal),
                                ));
                                assert!(matches!(
                                    upper.certified_cmp_until(value, -3200).ordering(),
                                    Some(Ordering::Greater | Ordering::Equal),
                                ));
                            }
                        }
                    }
                }
            }
        }
    }

    /// A positive sub-resolution displacement cannot certify a reversed axis interval.
    #[test]
    fn aabb_ordering_evidence_rejects_near_zero_reversed_corners() {
        for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
            for axis in 0..2 {
                let exponent = 653 + axis + i64::from(policy == CurveContext::STRICT) * 2;
                let epsilon = Real::one() - Real::from(2_i8).powi_i64(-exponent).unwrap().cos();
                let bounds = if axis == 0 {
                    Aabb2::new_unchecked(
                        Point2::new(epsilon, Real::zero()),
                        Point2::from_values(0, 1),
                    )
                } else {
                    Aabb2::new_unchecked(
                        Point2::new(Real::zero(), epsilon),
                        Point2::from_values(1, 0),
                    )
                };
                let outcome = resolve_certified_value(&policy, |_| bounds.has_valid_ordering());
                assert_ne!(outcome.value, Classification::Decided(true));
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
            }
        }
    }

    /// A tiny positive separation between singleton boxes must never become a certified point contact.
    #[test]
    fn aabb_singleton_evidence_keeps_distinct_point_boxes_disjoint() {
        for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
            let exponent = 677 + i64::from(policy == CurveContext::STRICT);
            let epsilon = Real::one() - Real::from(2_i8).powi_i64(-exponent).unwrap().cos();
            let first = Aabb2::from_point(Point2::from_values(0, 0));
            let second = Aabb2::from_point(Point2::new(epsilon, Real::zero()));
            let outcome =
                resolve_certified_value(&policy, |_| first.singleton_intersection(&second));
            assert!(!matches!(outcome.value, Classification::Decided(Some(_))));
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }

    /// The stored circle alone can exclude both authored endpoints when their
    /// incidence is unchecked and the two x coordinates cannot be ordered.
    #[test]
    fn circle_envelope_includes_unverified_endpoints() {
        let start = Point2::from_values(2, 0);
        let end = Point2::new(
            Real::from(2) + crate::test_support::terminally_unresolved_zero(),
            Real::one(),
        );
        let arc = CircularArc2::new_unchecked_with_radius(
            start.clone(),
            end.clone(),
            Point2::from_values(0, 0),
            Real::one(),
            false,
            None,
        )
        .unwrap();
        let Classification::Decided(bounds) = Aabb2::from_arc(&arc).unwrap() else {
            panic!("the circle and both endpoints admit a finite enclosing box");
        };
        for point in [&start, &end, &Point2::from_values(-1, 0)] {
            assert!(bounds.contains_point(point).unwrap());
        }
    }

    /// Require the exact north extremum of a radius-√3 arc to survive both preview scopes.
    #[test]
    fn preview_arc_bounds_keep_exact_cardinal_extrema() {
        for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
            let x = Real::from(2_i8).sqrt().unwrap();
            let arc = CircularArc2::try_from_center(
                Point2::new(x.clone(), Real::one()),
                Point2::new(-x, Real::one()),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap();
            let preview = CurvePreviewOptions::try_new(policy, 1e-12, 1e-12).unwrap();
            let Classification::Decided(bounds) =
                preview.evaluate(|| Aabb2::from_arc(&arc).unwrap())
            else {
                panic!("the radius-squared-3 arc has certified bounds");
            };
            // The native circle and its CCW sweep contain this exact point.
            // Rounding sqrt(3) to f64 moves the previous upper bound inward.
            let radius = Real::from(3_i8).sqrt().unwrap();
            assert_eq!(
                bounds.contains_point_with_policy(
                    &Point2::new(Real::zero(), radius),
                    &CurveContext::STRICT,
                ),
                Classification::Decided(true),
            );
        }
    }
}
