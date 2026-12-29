//! Intersection result types and early segment topology.
//!
//! The primitive line-line, line-circle, and circle-circle formulas are the
//! standard parametric constructions. This module
//! keeps their algebraic branch points explicit so sign/order uncertainty can
//! propagate instead of being hidden behind a global epsilon.

use std::cmp::Ordering;

use hyperreal::{
    AffineDet2ExactWordFilter, AffineDet2Filter, AffineDet2PairFilter, Real, RealSign,
};

use crate::classify::{
    at_unit_interval_endpoint, compare_reals, in_closed_unit_interval, is_zero, max_real, min_real,
    sort_pair,
};
use crate::segment::RetainedLineRelation2;
use crate::{
    CircularArc2, Classification, CurveContext, CurveError, CurveResult, LineSeg2, Point2,
    Segment2, UncertaintyReason,
};

/// Two scalar endpoints in a parameter chart, in traversal order. A range
/// may descend, have coincident endpoints or use coordinates outside the unit
/// interval. Its consumer determines whether that range is admissible.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamRange {
    /// Parameter at the beginning of traversal.
    start: Real,
    /// Parameter at the end of traversal.
    end: Real,
}

impl ParamRange {
    /// Store both endpoint expressions in their supplied order without testing or normalizing them.
    pub const fn new(start: Real, end: Real) -> Self {
        Self { start, end }
    }

    /// Borrow the first parameter in traversal order.
    pub const fn start(&self) -> &Real {
        &self.start
    }

    /// Borrow the last parameter in traversal order.
    pub const fn end(&self) -> &Real {
        &self.end
    }

    /// Apply the affine map from the unit chart to these endpoints. A structural
    /// match with zero or one returns the stored endpoint expression in either traversal.
    pub(crate) fn parameter_at_unit(&self, local: &Real) -> Real {
        if local == &Real::zero() {
            return self.start.clone();
        }
        if local == &Real::one() {
            return self.end.clone();
        }
        &self.start + local * (&self.end - &self.start)
    }
}

/// Paired local parameters for a positive-length common interval in one source chart.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct OrientedParamRangeOverlap {
    /// Local bounds on the first span, ascending in its own unit chart.
    pub(crate) first: ParamRange,
    /// Local bounds on the second span, paired with the first span's endpoints.
    pub(crate) second: ParamRange,
    /// Whether increasing local parameters traverse both images in the same direction.
    pub(crate) same_orientation: bool,
}

/// Intersect two oriented scalar ranges in their common source chart and map the
/// result back to both unit charts. Disjoint or singleton intersections have no
/// positive-length overlap. Indeterminate order or inverse mapping remains uncertain.
pub(crate) fn oriented_param_range_overlap(
    first: &ParamRange,
    second: &ParamRange,
    policy: &CurveContext,
) -> Classification<Option<OrientedParamRangeOverlap>> {
    let first_direction = match compare_reals(first.start(), first.end(), policy) {
        Some(Ordering::Equal) => return Classification::Decided(None),
        Some(direction) => direction,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    let second_direction = match compare_reals(second.start(), second.end(), policy) {
        Some(Ordering::Equal) => return Classification::Decided(None),
        Some(direction) => direction,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    let (first_low, first_high) = if first_direction == Ordering::Less {
        (first.start(), first.end())
    } else {
        (first.end(), first.start())
    };
    let (second_low, second_high) = if second_direction == Ordering::Less {
        (second.start(), second.end())
    } else {
        (second.end(), second.start())
    };
    let overlap_low = match compare_reals(first_low, second_low, policy) {
        Some(Ordering::Less) => second_low,
        Some(_) => first_low,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    let overlap_high = match compare_reals(first_high, second_high, policy) {
        Some(Ordering::Greater) => second_high,
        Some(_) => first_high,
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    match compare_reals(overlap_low, overlap_high, policy) {
        Some(Ordering::Less) => {}
        Some(Ordering::Equal | Ordering::Greater) => return Classification::Decided(None),
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    }

    let (source_start, source_end) = if first_direction == Ordering::Less {
        (overlap_low, overlap_high)
    } else {
        (overlap_high, overlap_low)
    };
    let Some(first_start) = local_parameter_in_range(first, source_start) else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let Some(first_end) = local_parameter_in_range(first, source_end) else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let Some(second_start) = local_parameter_in_range(second, source_start) else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let Some(second_end) = local_parameter_in_range(second, source_end) else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    Classification::Decided(Some(OrientedParamRangeOverlap {
        first: ParamRange::new(first_start, first_end),
        second: ParamRange::new(second_start, second_end),
        same_orientation: first_direction == second_direction,
    }))
}

/// Invert a nonconstant affine chart. Division failure leaves the local parameter unavailable.
fn local_parameter_in_range(range: &ParamRange, source_parameter: &Real) -> Option<Real> {
    ((source_parameter - range.start()) / (range.end() - range.start())).ok()
}

/// Local intersection kind.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntersectionKind {
    /// Proper crossing at both segment interiors.
    Crossing,
    /// Contact at one or more segment endpoints.
    Endpoint,
    /// Tangential contact away from segment endpoints.
    Tangent,
    /// Collinear overlap.
    Overlap,
}

/// Intersection between two line segments.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum LineLineIntersection {
    /// No intersection.
    None,
    /// A single intersection point.
    Point {
        /// Intersection point.
        point: Point2,
        /// Parameter on the first segment.
        a_param: Real,
        /// Parameter on the second segment.
        b_param: Real,
        /// Local kind of point contact.
        kind: IntersectionKind,
    },
    /// A collinear overlapping interval.
    Overlap {
        /// Overlapping segment geometry.
        segment: LineSeg2,
        /// Parameter range on the first segment.
        a_range: ParamRange,
        /// Parameter range on the second segment.
        b_range: ParamRange,
    },
    /// The active policy could not classify this relation.
    Uncertain {
        /// Why classification stopped.
        reason: UncertaintyReason,
    },
}

impl LineLineIntersection {
    /// Returns true when this result has no intersection.
    pub const fn is_none(&self) -> bool {
        matches!(self, Self::None)
    }
}

/// Relation between an oriented supporting line and a full circle.
///
/// The line is represented by a finite [`LineSeg2`], but this relation is
/// intentionally about the infinite supporting line. The returned parameters
/// are affine coordinates on that segment's support, so downstream segment and
/// arc filters can reuse the same roots without recomputing the quadratic. This
/// is the line-circle primitive described in standard geometric constructions, exposed as a separate
/// exact predicate boundary in the exactness model's sense: derive the algebraic relation once,
/// then let higher-level objects decide which roots lie on their finite
/// topology.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum LineCircleRelation {
    /// The supporting line does not meet the circle.
    Disjoint,
    /// The supporting line touches the circle at one point.
    Tangent {
        /// Tangency point.
        point: Point2,
        /// Affine parameter on the line support.
        line_param: Real,
    },
    /// The supporting line crosses the circle at two points.
    Secant {
        /// First point in increasing line-parameter order.
        first_point: Point2,
        /// First affine parameter on the line support.
        first_param: Real,
        /// Second point in increasing line-parameter order.
        second_point: Point2,
        /// Second affine parameter on the line support.
        second_param: Real,
    },
    /// The active policy could not decide the relation.
    Uncertain {
        /// Why classification stopped.
        reason: UncertaintyReason,
    },
}

impl LineCircleRelation {
    /// Returns true when the supporting line is disjoint from the circle.
    pub const fn is_disjoint(&self) -> bool {
        matches!(self, Self::Disjoint)
    }

    /// Returns true when the supporting line has exactly one tangent contact.
    pub const fn is_tangent(&self) -> bool {
        matches!(self, Self::Tangent { .. })
    }

    /// Returns true when the supporting line crosses the circle at two points.
    pub const fn is_secant(&self) -> bool {
        matches!(self, Self::Secant { .. })
    }
}

/// One point in a line-arc intersection result.
#[derive(Clone, Debug, PartialEq)]
pub struct LineArcIntersectionPoint {
    /// Intersection point.
    pub point: Point2,
    /// Parameter on the line segment.
    pub line_param: Real,
    /// Exact directed-angular sweep fraction on the arc segment.
    ///
    /// This is retained event-ordering evidence in `[0, 1]`. It supports minor,
    /// semicircular, major, and full-circle traversal and is not a
    /// primitive-float approximation.
    pub arc_param: Real,
    /// Local kind of point contact.
    pub kind: IntersectionKind,
}

/// Intersection between a line segment and a circular arc.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum LineArcIntersection {
    /// No intersection.
    None,
    /// A single intersection point.
    Point(
        /// The surviving hit with its affine line parameter and directed sweep fraction.
        LineArcIntersectionPoint,
    ),
    /// Two intersection points, ordered by line parameter.
    TwoPoints {
        /// First hit along the line.
        first: LineArcIntersectionPoint,
        /// Second hit along the line.
        second: LineArcIntersectionPoint,
    },
    /// The active policy could not classify this relation.
    Uncertain {
        /// Why classification stopped.
        reason: UncertaintyReason,
    },
}

impl LineArcIntersection {
    /// Returns true when this result has no intersection.
    pub const fn is_none(&self) -> bool {
        matches!(self, Self::None)
    }
}

/// Relation between two full circles supporting circular arcs.
///
/// This is deliberately a circle predicate, not an arc predicate: coincident,
/// disjoint, tangent, and secant outcomes are classified before either arc's
/// angular sweep is considered. Arc-arc intersection then filters the returned
/// point witnesses through finite sweep predicates. The radical-axis
/// construction is the standard circle-circle primitive in standard geometric constructions;
/// exposing it separately follows the exactness model's recommendation to keep exact algebraic
/// predicates at explicit object boundaries.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum CircleCircleRelation {
    /// The two full circles are the same circle.
    Coincident,
    /// The two full circles do not meet.
    Disjoint,
    /// The two full circles touch at one point.
    Tangent {
        /// Tangency point.
        point: Point2,
    },
    /// The two full circles cross at two points.
    Secant {
        /// First point in deterministic radical-axis construction order.
        first_point: Point2,
        /// Second point in deterministic radical-axis construction order.
        second_point: Point2,
    },
    /// The active policy could not decide the relation.
    Uncertain {
        /// Why classification stopped.
        reason: UncertaintyReason,
    },
}

impl CircleCircleRelation {
    /// Returns true when the circles are coincident.
    pub const fn is_coincident(&self) -> bool {
        matches!(self, Self::Coincident)
    }

    /// Returns true when the circles are disjoint.
    pub const fn is_disjoint(&self) -> bool {
        matches!(self, Self::Disjoint)
    }

    /// Returns true when the circles have exactly one tangent contact.
    pub const fn is_tangent(&self) -> bool {
        matches!(self, Self::Tangent { .. })
    }

    /// Returns true when the circles have two crossings.
    pub const fn is_secant(&self) -> bool {
        matches!(self, Self::Secant { .. })
    }
}

/// One point in an arc-arc intersection result.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcArcIntersectionPoint {
    /// Intersection point.
    pub point: Point2,
    /// Exact directed-angular sweep fraction on the first arc segment.
    pub a_param: Real,
    /// Exact directed-angular sweep fraction on the second arc segment.
    pub b_param: Real,
    /// Local kind of point contact.
    pub kind: IntersectionKind,
}

/// A positive-length common sweep with paired, continuous angular parameter ranges.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcArcOverlap {
    /// Common segment oriented in the first operand's traversal direction.
    pub segment: CircularArc2,
    /// Increasing sweep fractions on the first operand.
    pub a_range: ParamRange,
    /// Sweep fractions on the second operand, paired in the same geometric order.
    pub b_range: ParamRange,
}

/// Intersection between two circular arcs.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum ArcArcIntersection {
    /// No intersection.
    None,
    /// A single intersection point.
    Point(
        /// The shared point and local fractions on the two arcs in operand order.
        ArcArcIntersectionPoint,
    ),
    /// Two intersection points.
    TwoPoints {
        /// First hit in deterministic construction order.
        first: ArcArcIntersectionPoint,
        /// Second hit in deterministic construction order.
        second: ArcArcIntersectionPoint,
    },
    /// A single same-circle interval with continuous parameter ranges on both operands.
    Overlap {
        /// Overlapping arc geometry, oriented in the first arc's direction.
        segment: CircularArc2,
        /// Increasing angular fractions on the first arc segment.
        a_range: ParamRange,
        /// Angular fractions at the corresponding points on the second operand.
        b_range: ParamRange,
    },
    /// Two proper sweeps share one closed interval and one isolated endpoint.
    OverlapAndPoint {
        /// Shared interval with its original directed parameter ranges.
        overlap: Box<ArcArcOverlap>,
        /// Isolated common endpoint with its fraction on each input.
        point: ArcArcIntersectionPoint,
    },
    /// Two common intervals in first-operand order. A full-turn seam can divide one
    /// connected geometric overlap into two continuous parameter correspondences.
    TwoOverlaps(
        /// Each part contains its own geometry and both local parameter ranges.
        Box<[ArcArcOverlap; 2]>,
    ),
    /// The active policy could not classify this relation, or the relation is
    /// outside this slice.
    Uncertain {
        /// Why classification stopped.
        reason: UncertaintyReason,
    },
}

impl ArcArcIntersection {
    /// Returns true when this result has no intersection.
    pub const fn is_none(&self) -> bool {
        matches!(self, Self::None)
    }
}

/// Operand order for a line-arc segment intersection.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineArcOrder {
    /// The first operand is the line and the second operand is the arc.
    LineThenArc,
    /// The first operand is the arc and the second operand is the line.
    ArcThenLine,
}

/// Intersection between two native segments.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum SegmentIntersection {
    /// Line-line relation.
    LineLine(
        /// The finite relation with parameters in the original line order.
        LineLineIntersection,
    ),
    /// Line-arc relation, with explicit operand order.
    LineArc {
        /// Whether the original operands were line-then-arc or arc-then-line.
        order: LineArcOrder,
        /// The line-arc intersection result. Point parameters are on the line.
        result: LineArcIntersection,
    },
    /// Arc-arc relation.
    ArcArc(
        /// The finite sweep relation with oriented ranges for any common subarcs.
        ArcArcIntersection,
    ),
}

impl SegmentIntersection {
    /// Returns true when this result has no intersection.
    pub const fn is_none(&self) -> bool {
        match self {
            Self::LineLine(result) => result.is_none(),
            Self::LineArc { result, .. } => result.is_none(),
            Self::ArcArc(result) => result.is_none(),
        }
    }
}

impl Segment2 {
    /// Intersects this segment with another native segment.
    ///
    /// A mixed pair records which operand supplied the line. The relation
    /// retains geometric uncertainty for the corresponding pair of families.
    /// Work denial or cancellation blocks the query even for disjoint segments.
    pub fn intersect_segment(&self, other: &Self) -> crate::ExactCurveResult<SegmentIntersection> {
        self.intersect_segment_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Intersection,
                    cause,
                )
            })
    }

    /// [`Self::intersect_segment`] under an explicit predicate policy.
    pub(crate) fn intersect_segment_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<SegmentIntersection> {
        self.intersect_segment_impl(other, policy, false)
    }

    /// Reuse a caller's proof of box overlap to skip axis separation on a pair of lines.
    /// Other families still test their finite domains.
    pub(crate) fn intersect_segment_with_certified_aabb_overlap(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<SegmentIntersection> {
        self.intersect_segment_impl(other, policy, true)
    }

    /// Dispatch by family. Mixed pairs always solve with the line first and record the
    /// operand permutation for contour event replay.
    fn intersect_segment_impl(
        &self,
        other: &Self,
        policy: &CurveContext,
        aabb_overlap_certified: bool,
    ) -> CurveResult<SegmentIntersection> {
        match (self, other) {
            (Self::Line(a), Self::Line(b)) => a
                .intersect_line_impl(b, policy, aabb_overlap_certified)
                .map(SegmentIntersection::LineLine),
            (Self::Line(line), Self::Arc(arc)) => Ok(SegmentIntersection::LineArc {
                order: LineArcOrder::LineThenArc,
                result: line.intersect_arc_with_policy(arc, policy)?,
            }),
            (Self::Arc(arc), Self::Line(line)) => Ok(SegmentIntersection::LineArc {
                order: LineArcOrder::ArcThenLine,
                result: line.intersect_arc_with_policy(arc, policy)?,
            }),
            (Self::Arc(a), Self::Arc(b)) => a
                .intersect_arc_with_policy(b, policy)
                .map(SegmentIntersection::ArcArc),
        }
    }
}

impl LineSeg2 {
    /// Intersects this line segment with another line segment.
    ///
    /// Uses the standard parametric cross-product relation
    /// `p + t r = q + u s`. Parallel, collinear, point, and overlap cases stay
    /// separate because polygon clipping degeneracies need those distinctions
    /// later in the boolean pipeline.
    ///
    /// A positive overlap follows this segment. The other parameter range
    /// may descend. Denied work or cancellation blocks even an early box rejection.
    /// A nonparallel crossing can reuse a known endpoint. Refusal to
    /// store a newly constructed crossing point returns a storage blocker.
    pub fn intersect_line(&self, other: &Self) -> crate::ExactCurveResult<LineLineIntersection> {
        self.intersect_line_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::Line,
                    cause,
                )
            })
    }

    /// [`Self::intersect_line`] under an explicit predicate policy.
    pub(crate) fn intersect_line_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<LineLineIntersection> {
        self.intersect_line_impl(other, policy, false)
    }

    /// Construct a strict interior crossing already certified for the supplied exact
    /// dyadic endpoints. Respect retained source relations and compute parameters on the
    /// fragments. The caller must establish the crossing before entry.
    pub(crate) fn intersect_line_with_certified_exact_dyadic_proper_crossing(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<LineLineIntersection> {
        crate::policy::curve_result_with_work(|| {
            debug_assert!(matches!(
                certified_line_segment_support_relation(self, other),
                CertifiedLineSegmentSupportRelation::ProperCrossing(_)
            ));
            if self.retained_support_intervals_decided_disjoint(other, policy) == Some(true) {
                return Ok(LineLineIntersection::None);
            }
            if let Some(relation) = self.retained_offset_relation(other, policy) {
                return match relation {
                    RetainedLineRelation2::Coincident => intersect_collinear(self, other, policy),
                    RetainedLineRelation2::ParallelDistinct => Ok(LineLineIntersection::None),
                    RetainedLineRelation2::Uncertain => Ok(LineLineIntersection::Uncertain {
                        reason: UncertaintyReason::RealSign,
                    }),
                };
            }
            if !self.has_retained_support()
                && !other.has_retained_support()
                && let Some((a_param, b_param, [x, y])) =
                    Real::exact_rational_line_intersection2_known_dyadic(
                        [self.start().x(), self.start().y()],
                        [self.end().x(), self.end().y()],
                        [other.start().x(), other.start().y()],
                        [other.end().x(), other.end().y()],
                    )
            {
                return Ok(LineLineIntersection::Point {
                    point: Point2::try_new(x, y)?,
                    a_param,
                    b_param,
                    kind: IntersectionKind::Crossing,
                });
            }
            let (rx, ry) = self.delta();
            let (sx, sy) = other.delta();
            let first_retained_support_delta =
                self.has_retained_support().then(|| self.support_delta());
            let second_retained_support_delta =
                other.has_retained_support().then(|| other.support_delta());
            let (support_rx, support_ry) = first_retained_support_delta
                .as_ref()
                .map_or((&rx, &ry), |(x, y)| (x, y));
            let (support_sx, support_sy) = second_retained_support_delta
                .as_ref()
                .map_or((&sx, &sy), |(x, y)| (x, y));
            debug_assert!(
                [self.start(), self.end(), other.start(), other.end()]
                    .into_iter()
                    .flat_map(|point| [point.x(), point.y()])
                    .all(|coordinate| coordinate.to_f64_exact_dyadic().is_some())
            );
            let denominator = if self.has_retained_support() || other.has_retained_support() {
                cross(support_rx, support_ry, support_sx, support_sy)
            } else {
                cross_exact_dyadic(support_rx, support_ry, support_sx, support_sy)
            };
            let fragment_denominator = (!self.has_retained_support()
                && !other.has_retained_support())
            .then_some(denominator);
            intersect_non_parallel(
                self,
                other,
                policy,
                &rx,
                &ry,
                &sx,
                &sy,
                other.start().delta_from(self.start()),
                fragment_denominator,
                true,
                true,
            )
        })
    }

    /// Prune separated intervals and preserve retained line relations before solving for
    /// contact. Only a certified box pair outside edge preview uses the extra
    /// orientation filter. An inconclusive filter leaves the full support test in
    /// charge.
    #[inline(always)]
    fn intersect_line_impl(
        &self,
        other: &Self,
        policy: &CurveContext,
        aabb_overlap_certified: bool,
    ) -> CurveResult<LineLineIntersection> {
        crate::policy::curve_result_with_work(|| {
            if !aabb_overlap_certified && line_segments_decided_axis_separated(self, other, policy)
            {
                return Ok(LineLineIntersection::None);
            }
            if self.retained_support_intervals_decided_disjoint(other, policy) == Some(true) {
                return Ok(LineLineIntersection::None);
            }
            // The dense rank schedule has already certified overlapping boxes and
            // crossed its measured 4,096-pair threshold. Reuse that crossover for
            // a bounded orientation filter; small/public pairs retain their lean
            // exact path, and preview tolerance semantics remain unchanged.
            let certified_support_relation = if !aabb_overlap_certified || policy.is_edge_preview()
            {
                CertifiedLineSegmentSupportRelation::Unknown
            } else {
                certified_line_segment_support_relation(self, other)
            };
            if matches!(
                certified_support_relation,
                CertifiedLineSegmentSupportRelation::Separated
            ) {
                return Ok(LineLineIntersection::None);
            }
            if !policy.is_edge_preview()
                && let Some(contact) = opposed_shared_endpoint_intersection(self, other)
            {
                return Ok(contact);
            }
            if let Some(relation) = self.retained_offset_relation(other, policy) {
                return match relation {
                    RetainedLineRelation2::Coincident => intersect_collinear(self, other, policy),
                    RetainedLineRelation2::ParallelDistinct => Ok(LineLineIntersection::None),
                    RetainedLineRelation2::Uncertain => Ok(LineLineIntersection::Uncertain {
                        reason: UncertaintyReason::RealSign,
                    }),
                };
            }

            let (rx, ry) = self.delta();
            let (sx, sy) = other.delta();
            let first_retained_support_delta =
                self.has_retained_support().then(|| self.support_delta());
            let second_retained_support_delta =
                other.has_retained_support().then(|| other.support_delta());
            let (support_rx, support_ry) = first_retained_support_delta
                .as_ref()
                .map_or((&rx, &ry), |(x, y)| (x, y));
            let (support_sx, support_sy) = second_retained_support_delta
                .as_ref()
                .map_or((&sx, &sy), |(x, y)| (x, y));

            let denominator = cross(support_rx, support_ry, support_sx, support_sy);
            let proper_crossing_certified = matches!(
                certified_support_relation,
                CertifiedLineSegmentSupportRelation::ProperCrossing(_)
            );
            if proper_crossing_certified {
                let fragment_denominator = (!self.has_retained_support()
                    && !other.has_retained_support())
                .then_some(denominator);
                return intersect_non_parallel(
                    self,
                    other,
                    policy,
                    &rx,
                    &ry,
                    &sx,
                    &sy,
                    other.start().delta_from(self.start()),
                    fragment_denominator,
                    true,
                    false,
                );
            }
            match is_zero(&denominator, policy) {
                Some(false) => {
                    // Without retained support, this is the fragment determinant:
                    // reuse the nonzero proof instead of rebuilding it below.
                    let fragment_denominator = (!self.has_retained_support()
                        && !other.has_retained_support())
                    .then_some(denominator);
                    intersect_non_parallel(
                        self,
                        other,
                        policy,
                        &rx,
                        &ry,
                        &sx,
                        &sy,
                        other.start().delta_from(self.start()),
                        fragment_denominator,
                        false,
                        false,
                    )
                }
                Some(true) => intersect_parallel(
                    self,
                    other,
                    policy,
                    support_rx,
                    support_ry,
                    other.support_start().delta_from(self.support_start()),
                ),
                None if !aabb_overlap_certified
                    && line_segments_decided_axis_separated(self, other, policy) =>
                {
                    Ok(LineLineIntersection::None)
                }
                None => Ok(LineLineIntersection::Uncertain {
                    reason: UncertaintyReason::RealSign,
                }),
            }
        })
    }

    /// Intersects this line segment with a circular arc.
    ///
    /// Substitutes the segment's affine parameter into the circle equation and
    /// classifies the resulting quadratic roots once at the supporting-line
    /// layer, then filters those roots by the finite line interval and by the
    /// arc sweep. Two surviving hits follow the segment's traversal.
    /// Either operand's endpoint takes precedence over tangency or crossing.
    ///
    /// A single unresolved candidate makes the relation uncertain. Denied
    /// work or cancellation blocks the query before any hits are published.
    pub fn intersect_arc(
        &self,
        arc: &CircularArc2,
    ) -> crate::ExactCurveResult<LineArcIntersection> {
        self.intersect_arc_with_policy(arc, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::Line,
                    cause,
                )
            })
    }

    /// [`Self::intersect_arc`] under an explicit predicate policy.
    pub(crate) fn intersect_arc_with_policy(
        &self,
        arc: &CircularArc2,
        policy: &CurveContext,
    ) -> CurveResult<LineArcIntersection> {
        crate::policy::curve_result_with_work(|| {
            if policy.is_edge_preview()
                && let Some(result) = intersect_line_arc_edge_preview(self, arc, policy)?
            {
                return Ok(result);
            }

            match self.supporting_line_circle_relation_with_policy(arc, policy)? {
                LineCircleRelation::Disjoint => Ok(LineArcIntersection::None),
                LineCircleRelation::Tangent { point, line_param } => {
                    match line_arc_hit_candidate(
                        arc,
                        point,
                        line_param,
                        IntersectionKind::Tangent,
                        policy,
                    )? {
                        LineArcCandidate::Hit(hit) => Ok(LineArcIntersection::Point(hit)),
                        LineArcCandidate::Miss => Ok(LineArcIntersection::None),
                        LineArcCandidate::Uncertain(reason) => {
                            Ok(LineArcIntersection::Uncertain { reason })
                        }
                    }
                }
                LineCircleRelation::Secant {
                    first_point,
                    first_param,
                    second_point,
                    second_param,
                } => line_arc_two_candidates(
                    arc,
                    (first_point, first_param),
                    (second_point, second_param),
                    policy,
                ),
                LineCircleRelation::Uncertain { reason } => {
                    Ok(LineArcIntersection::Uncertain { reason })
                }
            }
        })
    }

    /// Classifies the relation between this segment's supporting line and an
    /// arc's full circle.
    ///
    /// This method ignores the finite line interval and the finite arc sweep.
    /// It returns affine parameters on the line support so callers can perform
    /// those object-level filters without recomputing the line-circle
    /// quadratic. Strictly certified incident segment endpoints supply roots
    /// directly when possible. Otherwise the discriminant decides the number
    /// of contacts. Secant roots follow increasing affine parameter, including
    /// roots outside the segment. An undecided discriminant yields
    /// [`LineCircleRelation::Uncertain`].
    ///
    /// The upward segment from the top of the unit circle has one finite
    /// contact. Its supporting line also meets the bottom at parameter −2.
    ///
    /// ```
    /// use hypercurve::{CircularArc2, LineArcIntersection, LineCircleRelation, LineSeg2, Point2, Real};
    ///
    /// let p = Point2::from_values;
    /// let upper = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false)?;
    /// let line = LineSeg2::try_new(p(0, 1), p(0, 2))?;
    /// let LineCircleRelation::Secant { first_point, first_param, second_point, second_param }
    ///     = line.supporting_line_circle_relation(&upper)? else { panic!("expected a secant") };
    /// assert_eq!((first_point, first_param), (p(0, -1), Real::from(-2)));
    /// assert_eq!((second_point, second_param), (p(0, 1), Real::zero()));
    /// let LineArcIntersection::Point(hit) = line.intersect_arc(&upper)? else {
    ///     panic!("expected one finite contact");
    /// };
    /// assert_eq!(hit.point, p(0, 1));
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// Work denial or cancellation blocks even a contact established
    /// directly from an incident segment endpoint.
    pub fn supporting_line_circle_relation(
        &self,
        arc: &CircularArc2,
    ) -> crate::ExactCurveResult<LineCircleRelation> {
        self.supporting_line_circle_relation_with_policy(arc, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::Line,
                    cause,
                )
            })
    }

    /// [`Self::supporting_line_circle_relation`] under an explicit predicate policy.
    pub(crate) fn supporting_line_circle_relation_with_policy(
        &self,
        arc: &CircularArc2,
        policy: &CurveContext,
    ) -> CurveResult<LineCircleRelation> {
        crate::policy::curve_result_with_work(|| {
            // A line endpoint certified on the stored circle deflates the
            // line-circle quadratic exactly. Arc endpoints are recognized by
            // identity; any other endpoint, such as an earlier cut of this line
            // at the same circle, by its exact circle residual. Solving the
            // undeflated quadratic would instead reach that endpoint through a
            // new square root whose parameter cannot be certified to be 0 or 1.
            let endpoints_certified = arc.endpoints_on_stored_circle_are_certified();
            let incident = |point: &Point2| {
                (endpoints_certified
                    && arc.contains_endpoint(point, &CurveContext::STRICT) == Some(true))
                    || {
                        let (dx, dy) = point.delta_from(arc.center());
                        crate::classify::is_zero(
                            &(dot(&dx, &dy, &dx, &dy) - arc.radius_squared_ref()),
                            &CurveContext::STRICT,
                        ) == Some(true)
                    }
            };
            if let Some(relation) = line_circle_relation_at_endpoints(
                self,
                arc.center(),
                [incident(self.start()), incident(self.end())],
                policy,
            )? {
                return Ok(relation);
            }
            line_circle_relation_from_supports(self, arc.center(), arc.radius_squared_ref(), policy)
        })
    }
}

/// Deflates a certified circle contact at a line endpoint. In the local
/// coordinate u from that endpoint the circle equation is
/// u * (|D|^2 u + 2 (P-C).D), so replay needs no new square root.
fn line_circle_relation_at_endpoints(
    line: &LineSeg2,
    center: &Point2,
    incident: [bool; 2],
    policy: &CurveContext,
) -> CurveResult<Option<LineCircleRelation>> {
    if incident == [false, false] {
        return Ok(None);
    }
    let (dx, dy) = line.delta();
    let a = dot(&dx, &dy, &dx, &dy);
    if crate::classify::real_sign(&a, &CurveContext::STRICT) != Some(RealSign::Positive) {
        return Ok(None);
    }
    if incident == [true, true] {
        return Ok(Some(LineCircleRelation::Secant {
            first_point: line.start().clone(),
            first_param: Real::zero(),
            second_point: line.end().clone(),
            second_param: Real::one(),
        }));
    }
    let (point, parameter) = if incident[0] {
        (line.start(), Real::zero())
    } else {
        (line.end(), Real::one())
    };
    let radial = point.delta_from(center);
    let projection = dot(&radial.0, &radial.1, &dx, &dy);
    // The directed support is a positive multiple of the segment delta, so
    // it decides the same sign without the fragment's wide endpoint
    // difference; a cut offset line keeps its exact source direction there.
    let support_sign = || {
        let (support_x, support_y) = line.directed_support_delta();
        crate::classify::real_sign(
            &dot(&radial.0, &radial.1, &support_x, &support_y),
            &CurveContext::STRICT,
        )
    };
    let sign = match crate::classify::real_sign(&projection, &CurveContext::STRICT)
        .or_else(|| line.has_retained_support().then(support_sign).flatten())
    {
        Some(RealSign::Zero) => {
            return Ok(Some(LineCircleRelation::Tangent {
                point: point.clone(),
                line_param: parameter,
            }));
        }
        Some(sign) => sign,
        None => return Ok(None),
    };
    let other_parameter = &parameter - ((Real::from(2_u8) * projection) / a)?;
    let other_point = line_point_at_for_policy(line, &other_parameter, policy)?;
    let (first_point, first_param, second_point, second_param) = if sign == RealSign::Positive {
        (other_point, other_parameter, point.clone(), parameter)
    } else {
        (point.clone(), parameter, other_point, other_parameter)
    };
    Ok(Some(LineCircleRelation::Secant {
        first_point,
        first_param,
        second_point,
        second_param,
    }))
}

/// Solves |A+tD−C|² = r² on a nondegenerate line with supplied circle data.
/// The sign of the reduced discriminant selects zero, one or two contacts.
/// In the secant case |D|² is positive, so the minus root precedes the plus
/// root. Neither segment nor arc clipping is applied here.
pub(crate) fn line_circle_relation_from_supports(
    line: &LineSeg2,
    circle_center: &Point2,
    circle_radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<LineCircleRelation> {
    crate::policy::curve_result_with_work(|| {
        let (dx, dy) = line.delta();
        let start_from_center = line.start().delta_from(circle_center);
        let a = dot(&dx, &dy, &dx, &dy);
        let half_b = dot(&start_from_center.0, &start_from_center.1, &dx, &dy);
        let c = dot(
            &start_from_center.0,
            &start_from_center.1,
            &start_from_center.0,
            &start_from_center.1,
        ) - circle_radius_squared;
        let discriminant = (&half_b * &half_b) - (&a * &c);

        match crate::classify::real_sign(&discriminant, policy) {
            Some(RealSign::Negative) => Ok(LineCircleRelation::Disjoint),
            Some(RealSign::Zero) => {
                let parameter = ((-half_b) / &a)?;
                let point = line_point_at_for_policy(line, &parameter, policy)?;
                Ok(LineCircleRelation::Tangent {
                    point,
                    line_param: parameter,
                })
            }
            Some(RealSign::Positive) => {
                let sqrt_discriminant = discriminant.clone().sqrt()?;
                let negative_half_b = -half_b;
                // Positive discriminant proves a=|D|^2>0, hence these two
                // quadratic branches already certify increasing parameter order.
                let first_param = ((&negative_half_b - &sqrt_discriminant) / &a)?;
                let second_param = ((negative_half_b + sqrt_discriminant) / &a)?;
                let first_point = line_point_at_for_policy(line, &first_param, policy)?;
                let second_point = line_point_at_for_policy(line, &second_param, policy)?;
                Ok(LineCircleRelation::Secant {
                    first_point,
                    first_param,
                    second_point,
                    second_param,
                })
            }
            None => Ok(LineCircleRelation::Uncertain {
                reason: UncertaintyReason::RealSign,
            }),
        }
    })
}

/// Solve the line quadratic in binary64 for edge preview only. The scaled discriminant
/// band merges near tangencies. Unusable inputs or discriminants decline the shortcut.
/// Conversion errors propagate and accepted roots still require finite domain checks.
fn intersect_line_arc_edge_preview(
    line: &LineSeg2,
    arc: &CircularArc2,
    policy: &CurveContext,
) -> CurveResult<Option<LineArcIntersection>> {
    let data = [
        line.start().x().to_f64_lossy(),
        line.start().y().to_f64_lossy(),
        line.end().x().to_f64_lossy(),
        line.end().y().to_f64_lossy(),
        arc.center().x().to_f64_lossy(),
        arc.center().y().to_f64_lossy(),
        arc.radius_squared().to_f64_lossy(),
    ];
    let [
        Some(x0),
        Some(y0),
        Some(x1),
        Some(y1),
        Some(cx),
        Some(cy),
        Some(radius_squared),
    ] = data
    else {
        return Ok(None);
    };
    let values = [x0, y0, x1, y1, cx, cy, radius_squared];
    if !values.iter().all(|value| value.is_finite()) || radius_squared < 0.0 {
        return Ok(None);
    }

    let dx = x1 - x0;
    let dy = y1 - y0;
    let from_center_x = x0 - cx;
    let from_center_y = y0 - cy;
    let a = dx.mul_add(dx, dy * dy);
    if !a.is_finite() || a == 0.0 {
        return Ok(None);
    }
    let half_b = from_center_x.mul_add(dx, from_center_y * dy);
    let c = from_center_x.mul_add(from_center_x, from_center_y * from_center_y) - radius_squared;
    let discriminant = half_b.mul_add(half_b, -(a * c));
    if !discriminant.is_finite() {
        return Ok(None);
    }

    // The preview path deliberately works at the finite-output boundary. Use
    // a scale-aware discriminant band only to merge numerically tangent roots;
    // certified topology continues through `supporting_line_circle_relation`.
    let length_scale = [x0, y0, x1, y1, cx, cy, radius_squared.sqrt()]
        .into_iter()
        .map(f64::abs)
        .fold(1.0_f64, f64::max);
    let epsilon = crate::policy::preview_tolerance()
        .map(|tolerance| tolerance.relative.max(tolerance.absolute / length_scale))
        .unwrap_or(1e-12);
    let discriminant_tolerance = epsilon * half_b.mul_add(half_b, (a * c).abs()).abs().max(1.0);

    if discriminant < -discriminant_tolerance {
        return Ok(Some(LineArcIntersection::None));
    }
    if discriminant.abs() <= discriminant_tolerance {
        let line_param = Real::try_from(-half_b / a)?;
        let point = line_point_at_for_policy(line, &line_param, policy)?;
        return Ok(Some(
            match line_arc_hit_candidate(arc, point, line_param, IntersectionKind::Tangent, policy)?
            {
                LineArcCandidate::Hit(hit) => LineArcIntersection::Point(hit),
                LineArcCandidate::Miss => LineArcIntersection::None,
                LineArcCandidate::Uncertain(reason) => LineArcIntersection::Uncertain { reason },
            },
        ));
    }

    let sqrt_discriminant = discriminant.sqrt();
    let q = -half_b - half_b.signum() * sqrt_discriminant;
    let (first, second) = if q == 0.0 {
        (
            (-half_b - sqrt_discriminant) / a,
            (-half_b + sqrt_discriminant) / a,
        )
    } else {
        (q / a, c / q)
    };
    let (first, second) = if first <= second {
        (first, second)
    } else {
        (second, first)
    };
    let candidate = |parameter| {
        let parameter = Real::try_from(parameter)?;
        Ok::<_, CurveError>((
            line_point_at_for_policy(line, &parameter, policy)?,
            parameter,
        ))
    };
    line_arc_two_candidates(arc, candidate(first)?, candidate(second)?, policy).map(Some)
}

/// Partial orientation proof for two finite line segments. Neither a common endpoint nor
/// collinear overlap is a proper crossing.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum CertifiedLineSegmentSupportRelation {
    /// Both endpoints of one segment lie strictly on the same side of the other's line.
    Separated,
    /// Each pair of endpoints strictly straddles the other supporting line.
    ProperCrossing(
        /// Side of the second start point relative to the directed first line.
        RealSign,
    ),
    /// Some needed sign is missing or zero. Resolve the pair with the general kernel.
    Unknown,
}

/// Filter orientations from the original coordinates of both segments. Missing floating
/// signs can still be supplied by checked rational arithmetic.
pub(crate) fn certified_line_segment_support_relation(
    first: &LineSeg2,
    second: &LineSeg2,
) -> CertifiedLineSegmentSupportRelation {
    let floating = AffineDet2PairFilter::from_reals(
        [first.start().x(), first.start().y()],
        [first.end().x(), first.end().y()],
        [second.start().x(), second.start().y()],
        [second.end().x(), second.end().y()],
    );
    certified_line_segment_support_relation_with_filter(first, second, floating)
}

/// Reuse the first determinant filter across a sweep row. Both arrays must be lossless
/// binary64 views of their corresponding endpoints in traversal order.
pub(crate) fn certified_line_segment_support_relation_with_exact_dyadic_f64_filter(
    first: &LineSeg2,
    second: &LineSeg2,
    first_filter: Option<AffineDet2Filter>,
    first_endpoints: [[f64; 2]; 2],
    second_endpoints: [[f64; 2]; 2],
) -> CertifiedLineSegmentSupportRelation {
    certified_line_segment_support_relation_with_floating_signs(
        first,
        second,
        || {
            first_filter.map_or((None, None), |filter| {
                filter.signs_exact_dyadic_f64(second_endpoints)
            })
        },
        || {
            AffineDet2Filter::from_f64(second_endpoints[0], second_endpoints[1])
                .map_or((None, None), |filter| {
                    filter.signs_exact_dyadic_f64(first_endpoints)
                })
        },
    )
}

/// Ask the paired filter for each direction only when needed. A missing filter leaves
/// all four signs available for exact fallback.
fn certified_line_segment_support_relation_with_filter(
    first: &LineSeg2,
    second: &LineSeg2,
    floating: Option<AffineDet2PairFilter>,
) -> CertifiedLineSegmentSupportRelation {
    certified_line_segment_support_relation_with_floating_signs(
        first,
        second,
        || floating.map_or((None, None), |filter| filter.first_signs()),
        || floating.map_or((None, None), |filter| filter.second_signs()),
    )
}

/// Fill missing orientation signs with checked word arithmetic. One same-side proof
/// suffices for separation. A crossing needs strict opposite signs in both directions.
fn certified_line_segment_support_relation_with_floating_signs<FirstSigns, SecondSigns>(
    first: &LineSeg2,
    second: &LineSeg2,
    first_floating_signs: FirstSigns,
    second_floating_signs: SecondSigns,
) -> CertifiedLineSegmentSupportRelation
where
    FirstSigns: FnOnce() -> (Option<RealSign>, Option<RealSign>),
    SecondSigns: FnOnce() -> (Option<RealSign>, Option<RealSign>),
{
    /// Keep certified signs and try checked rational determinants for the missing ones.
    fn orientations(
        line: &LineSeg2,
        first: &Point2,
        second: &Point2,
        mut signs: (Option<RealSign>, Option<RealSign>),
    ) -> (Option<RealSign>, Option<RealSign>) {
        let start = [line.start().x(), line.start().y()];
        let end = [line.end().x(), line.end().y()];
        let first = [first.x(), first.y()];
        let second = [second.x(), second.y()];
        if signs.0.is_some() && signs.1.is_some() {
            return signs;
        }

        // Inconclusive rational inputs get the checked homogeneous i128
        // filter; overflow or symbolic coordinates retain `None` for the
        // arbitrary-precision fallback.
        if let Some(exact) = AffineDet2ExactWordFilter::from_reals(start, end) {
            signs.0 = signs.0.or_else(|| exact.sign(first));
            signs.1 = signs.1.or_else(|| exact.sign(second));
        }
        signs
    }

    /// Require two decided, equal nonzero signs to exclude the segment.
    fn strictly_same_side(first: Option<RealSign>, second: Option<RealSign>) -> bool {
        matches!(
            (first, second),
            (Some(RealSign::Positive), Some(RealSign::Positive))
                | (Some(RealSign::Negative), Some(RealSign::Negative))
        )
    }

    /// Require a strict sign change, excluding endpoints on the line.
    fn strictly_opposite_sides(first: Option<RealSign>, second: Option<RealSign>) -> bool {
        matches!(
            (first, second),
            (Some(RealSign::Positive), Some(RealSign::Negative))
                | (Some(RealSign::Negative), Some(RealSign::Positive))
        )
    }

    let (second_start, second_end) =
        orientations(first, second.start(), second.end(), first_floating_signs());
    if strictly_same_side(second_start, second_end) {
        return CertifiedLineSegmentSupportRelation::Separated;
    }

    let (first_start, first_end) =
        orientations(second, first.start(), first.end(), second_floating_signs());
    if strictly_same_side(first_start, first_end) {
        return CertifiedLineSegmentSupportRelation::Separated;
    }

    if strictly_opposite_sides(second_start, second_end)
        && strictly_opposite_sides(first_start, first_end)
    {
        CertifiedLineSegmentSupportRelation::ProperCrossing(
            second_start.expect("strict opposite sides have decided signs"),
        )
    } else {
        CertifiedLineSegmentSupportRelation::Unknown
    }
}

/// Reject a pair only when every cross-segment endpoint comparison along one axis proves
/// a strict gap in the same direction. Equality keeps touching boxes eligible.
fn line_segments_decided_axis_separated(
    first: &LineSeg2,
    second: &LineSeg2,
    policy: &CurveContext,
) -> bool {
    /// Prove all four strict inequalities on one axis without sorting either pair.
    fn endpoints_strictly_before(
        first: [&Real; 2],
        second: [&Real; 2],
        policy: &CurveContext,
    ) -> bool {
        first.into_iter().all(|left| {
            second
                .iter()
                .all(|right| compare_reals(left, right, policy) == Some(Ordering::Less))
        })
    }

    let first_x = [first.start().x(), first.end().x()];
    let second_x = [second.start().x(), second.end().x()];
    if endpoints_strictly_before(first_x, second_x, policy)
        || endpoints_strictly_before(second_x, first_x, policy)
    {
        return true;
    }

    let first_y = [first.start().y(), first.end().y()];
    let second_y = [second.start().y(), second.end().y()];
    endpoints_strictly_before(first_y, second_y, policy)
        || endpoints_strictly_before(second_y, first_y, policy)
}

impl CircularArc2 {
    /// Classifies the relation between this arc's full circle and another.
    ///
    /// This ignores both finite arc sweeps. Equal centers require only a
    /// comparison of squared radii. For distinct centers, the two secant
    /// witnesses lie to the left and right, respectively, of the directed
    /// line from this center to the other.
    ///
    /// Work denial or cancellation blocks the query even for coincident circles.
    pub fn circle_relation(&self, other: &Self) -> crate::ExactCurveResult<CircleCircleRelation> {
        self.circle_relation_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
    }

    /// [`Self::circle_relation`] under an explicit predicate policy.
    pub(crate) fn circle_relation_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<CircleCircleRelation> {
        circle_relation_from_supports(
            self.center(),
            self.radius_squared_ref(),
            other.center(),
            other.radius_squared_ref(),
            policy,
        )
    }

    /// Intersects this circular arc with another circular arc.
    ///
    /// Distinct centers use the usual radical-axis construction; coincident
    /// centers split into same-radius overlap handling and disjoint concentric
    /// circles. Proper same-circle arcs that share an interval and a separate
    /// endpoint return both in [`ArcArcIntersection::OverlapAndPoint`].
    /// A positive-length intersection crossing a full-turn seam is split into
    /// continuous paired ranges. Two disconnected shared intervals on proper
    /// arcs also yield [`ArcArcIntersection::TwoOverlaps`].
    ///
    /// An unresolved sweep can make the relation uncertain. Denied work
    /// or cancellation blocks publication of isolated and shared contacts alike.
    pub fn intersect_arc(&self, other: &Self) -> crate::ExactCurveResult<ArcArcIntersection> {
        self.intersect_arc_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::CircularArc,
                    cause,
                )
            })
    }

    /// [`Self::intersect_arc`] under an explicit predicate policy.
    pub(crate) fn intersect_arc_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<ArcArcIntersection> {
        crate::policy::curve_result_with_work(|| {
            let center_delta = other.center().delta_from(self.center());
            let center_distance_squared = dot(
                &center_delta.0,
                &center_delta.1,
                &center_delta.0,
                &center_delta.1,
            );

            match is_zero(&center_distance_squared, policy) {
                Some(true) => intersect_concentric_arcs(self, other, policy),
                Some(false) => intersect_distinct_circle_arcs(
                    self,
                    other,
                    center_delta,
                    center_distance_squared,
                    policy,
                ),
                None => Ok(ArcArcIntersection::Uncertain {
                    reason: UncertaintyReason::RealSign,
                }),
            }
        })
    }
}

/// Classify full circles from their centers and squared radii without requiring arc
/// endpoints. Resolve concentricity before dividing by the squared center distance and
/// preserve undecided signs.
pub(crate) fn circle_relation_from_supports(
    first_center: &Point2,
    first_radius_squared: &Real,
    second_center: &Point2,
    second_radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<CircleCircleRelation> {
    crate::policy::curve_result_with_work(|| {
        let center_delta = second_center.delta_from(first_center);
        let center_distance_squared = dot(
            &center_delta.0,
            &center_delta.1,
            &center_delta.0,
            &center_delta.1,
        );
        match is_zero(&center_distance_squared, policy) {
            Some(true) => {
                let radius_delta = first_radius_squared - second_radius_squared;
                match is_zero(&radius_delta, policy) {
                    Some(true) => Ok(CircleCircleRelation::Coincident),
                    Some(false) => Ok(CircleCircleRelation::Disjoint),
                    None => Ok(CircleCircleRelation::Uncertain {
                        reason: UncertaintyReason::RealSign,
                    }),
                }
            }
            Some(false) => circle_relation_for_distinct_supports(
                first_center,
                first_radius_squared,
                second_radius_squared,
                center_delta,
                center_distance_squared,
                policy,
            ),
            None => Ok(CircleCircleRelation::Uncertain {
                reason: UncertaintyReason::RealSign,
            }),
        }
    })
}

/// Solve the two nonparallel fragment parameters by determinants. Prefer known symbolic
/// endpoints, reuse supplied denominator or interior proofs, and construct a dyadic
/// quotient directly only with certified dyadic inputs. Unresolved membership blocks a
/// hit.
fn intersect_non_parallel(
    a: &LineSeg2,
    b: &LineSeg2,
    policy: &CurveContext,
    rx: &Real,
    ry: &Real,
    sx: &Real,
    sy: &Real,
    qmp: (Real, Real),
    known_denominator: Option<Real>,
    proper_crossing_certified: bool,
    exact_dyadic_fragments: bool,
) -> CurveResult<LineLineIntersection> {
    // Exact-rational parameters make endpoint incidence decidable from the
    // parametric solution. Symbolic/mixed lines keep the endpoint-first path:
    // a source endpoint can remain decidable even when an expanded parameter
    // is too complicated to order later in the pipeline.
    let exact_rational_endpoints = proper_crossing_certified
        || (line_endpoints_are_exact_rational(a) && line_endpoints_are_exact_rational(b));
    if !exact_rational_endpoints
        && let Some(intersection) = non_parallel_endpoint_intersection(a, b, policy)?
    {
        return Ok(intersection);
    }

    let denominator = if let Some(denominator) = known_denominator {
        denominator
    } else {
        let denominator = cross(rx, ry, sx, sy);
        if !proper_crossing_certified && is_zero(&denominator, policy) != Some(false) {
            return Ok(LineLineIntersection::Uncertain {
                reason: UncertaintyReason::RealSign,
            });
        }
        denominator
    };
    let t_numerator = if exact_dyadic_fragments {
        cross_exact_dyadic(&qmp.0, &qmp.1, sx, sy)
    } else {
        cross(&qmp.0, &qmp.1, sx, sy)
    };
    // A rational quotient is in [0, 1] exactly when its numerator lies between
    // zero and its denominator in denominator-sign order. Prove misses and
    // endpoint incidence on borrowed carriers before allocating the quotient.
    let t_exact_location = if proper_crossing_certified {
        Some(ExactUnitIntervalLocation::Interior)
    } else {
        exact_rational_quotient_unit_interval(&t_numerator, &denominator)
    };
    if t_exact_location == Some(ExactUnitIntervalLocation::Outside) {
        return Ok(LineLineIntersection::None);
    }
    let u_numerator = if exact_dyadic_fragments {
        cross_exact_dyadic(&qmp.0, &qmp.1, rx, ry)
    } else {
        cross(&qmp.0, &qmp.1, rx, ry)
    };
    let u_exact_location = if proper_crossing_certified {
        Some(ExactUnitIntervalLocation::Interior)
    } else {
        exact_rational_quotient_unit_interval(&u_numerator, &denominator)
    };
    if u_exact_location == Some(ExactUnitIntervalLocation::Outside) {
        return Ok(LineLineIntersection::None);
    }
    let (t, u, exact_dyadic_point) = if exact_dyadic_fragments {
        let (parameter, [x, y]) = Real::exact_rational_parameterized_point2_known_dyadic(
            [a.start().x(), a.start().y()],
            [rx, ry],
            &t_numerator,
            &denominator,
        )?;
        let other_parameter =
            Real::exact_rational_quotient_known_dyadic(&u_numerator, &denominator)?;
        (parameter, other_parameter, Some(Point2::try_new(x, y)?))
    } else {
        let reciprocal = denominator.inverse_ref_assuming_nonzero()?;
        (&t_numerator * &reciprocal, &u_numerator * reciprocal, None)
    };

    let t_in_range = match t_exact_location {
        Some(ExactUnitIntervalLocation::Interior | ExactUnitIntervalLocation::Endpoint) => true,
        Some(ExactUnitIntervalLocation::Outside) => {
            unreachable!("exact miss returned before quotient construction")
        }
        None => match in_closed_unit_interval(&t, policy) {
            Some(in_range) => in_range,
            None => {
                return Ok(LineLineIntersection::Uncertain {
                    reason: UncertaintyReason::Ordering,
                });
            }
        },
    };
    let u_in_range = match u_exact_location {
        Some(ExactUnitIntervalLocation::Interior | ExactUnitIntervalLocation::Endpoint) => true,
        Some(ExactUnitIntervalLocation::Outside) => {
            unreachable!("exact miss returned before quotient construction")
        }
        None => match in_closed_unit_interval(&u, policy) {
            Some(in_range) => in_range,
            None => {
                return Ok(LineLineIntersection::Uncertain {
                    reason: UncertaintyReason::Ordering,
                });
            }
        },
    };

    if !(t_in_range && u_in_range) {
        return Ok(LineLineIntersection::None);
    }

    let t_endpoint = match t_exact_location {
        Some(location) => location == ExactUnitIntervalLocation::Endpoint,
        None => at_unit_interval_endpoint(&t, policy).ok_or_else(|| {
            crate::CurveError::Real("could not classify first line parameter endpoint".into())
        })?,
    };
    let u_endpoint = match u_exact_location {
        Some(location) => location == ExactUnitIntervalLocation::Endpoint,
        None => at_unit_interval_endpoint(&u, policy).ok_or_else(|| {
            crate::CurveError::Real("could not classify second line parameter endpoint".into())
        })?,
    };
    let kind = if t_endpoint || u_endpoint {
        IntersectionKind::Endpoint
    } else {
        IntersectionKind::Crossing
    };
    let point = if let Some(point) = exact_dyadic_point {
        debug_assert!(!t_endpoint && !u_endpoint);
        point
    } else if t_endpoint {
        line_point_at_unit_endpoint(a, &t, policy)
            .map_or_else(|| line_intersection_point_at(a, &t, rx, ry), Ok)?
    } else if u_endpoint {
        line_point_at_unit_endpoint(b, &u, policy)
            .map_or_else(|| line_intersection_point_at(a, &t, rx, ry), Ok)?
    } else {
        line_intersection_point_at(a, &t, rx, ry)?
    };

    Ok(LineLineIntersection::Point {
        point,
        a_param: t,
        b_param: u,
        kind,
    })
}

/// Location of a rational parameter relative to the closed segment before forming its
/// quotient.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ExactUnitIntervalLocation {
    /// Strictly below zero or above one, so the finite segment misses.
    Outside,
    /// Strictly between zero and one, excluding both vertices.
    Interior,
    /// Equal to zero or one. The caller chooses which stored vertex to reuse.
    Endpoint,
}

/// Compare a borrowed rational numerator with zero and its signed denominator. A zero
/// denominator or missing rational representation yields no certificate.
fn exact_rational_quotient_unit_interval(
    numerator: &Real,
    denominator: &Real,
) -> Option<ExactUnitIntervalLocation> {
    let numerator = numerator.exact_rational_ref()?;
    let denominator = denominator.exact_rational_ref()?;
    let inside = if denominator.is_positive() {
        !numerator.is_negative() && numerator <= denominator
    } else if denominator.is_negative() {
        !numerator.is_positive() && numerator >= denominator
    } else {
        return None;
    };
    if !inside {
        Some(ExactUnitIntervalLocation::Outside)
    } else if numerator.is_zero() || numerator == denominator {
        Some(ExactUnitIntervalLocation::Endpoint)
    } else {
        Some(ExactUnitIntervalLocation::Interior)
    }
}

/// Check for borrowed rational carriers on all four coordinates before relying on the
/// parameter solve to detect endpoint contacts.
fn line_endpoints_are_exact_rational(line: &LineSeg2) -> bool {
    [
        line.start().x(),
        line.start().y(),
        line.end().x(),
        line.end().y(),
    ]
    .into_iter()
    .all(|coordinate| coordinate.exact_rational_ref().is_some())
}

/// Evaluate the first fragment at the solved parameter using its already computed
/// displacement and affine scalar operations.
fn line_intersection_point_at(
    line: &LineSeg2,
    parameter: &Real,
    delta_x: &Real,
    delta_y: &Real,
) -> CurveResult<Point2> {
    Point2::try_new(
        Real::affine(line.start().x(), parameter, delta_x),
        Real::affine(line.start().y(), parameter, delta_y),
    )
}

/// Reuse the stored start or end when comparison establishes zero or one. Any missing
/// proof leaves the caller to evaluate the point.
fn line_point_at_unit_endpoint(
    line: &LineSeg2,
    parameter: &Real,
    policy: &CurveContext,
) -> Option<Point2> {
    match compare_reals(parameter, &Real::zero(), policy)? {
        Ordering::Equal => Some(line.start().clone()),
        Ordering::Less | Ordering::Greater => (compare_reals(parameter, &Real::one(), policy)?
            == Ordering::Equal)
            .then(|| line.end().clone()),
    }
}

/// Search shared vertices first, then test each endpoint against the opposite segment.
/// Nonparallel supports guarantee uniqueness. A miss here still leaves the interior
/// solve.
fn non_parallel_endpoint_intersection(
    a: &LineSeg2,
    b: &LineSeg2,
    policy: &CurveContext,
) -> CurveResult<Option<LineLineIntersection>> {
    for (a_point, a_param) in [(a.start(), Real::zero()), (a.end(), Real::one())] {
        for (b_point, b_param) in [(b.start(), Real::zero()), (b.end(), Real::one())] {
            if a_point == b_point {
                return Ok(Some(LineLineIntersection::Point {
                    point: a_point.clone(),
                    a_param,
                    b_param,
                    kind: IntersectionKind::Endpoint,
                }));
            }
        }
    }
    for (point, a_param) in [(a.start(), Real::zero()), (a.end(), Real::one())] {
        if b.contains_point_with_policy(point, policy) == Classification::Decided(true) {
            return Ok(Some(LineLineIntersection::Point {
                point: point.clone(),
                a_param,
                b_param: parameter_on_line(b, point, policy)?,
                kind: IntersectionKind::Endpoint,
            }));
        }
    }
    for (point, b_param) in [(b.start(), Real::zero()), (b.end(), Real::one())] {
        if a.contains_point_with_policy(point, policy) == Classification::Decided(true) {
            return Ok(Some(LineLineIntersection::Point {
                point: point.clone(),
                a_param: parameter_on_line(a, point, policy)?,
                b_param,
                kind: IntersectionKind::Endpoint,
            }));
        }
    }
    Ok(None)
}

/// At an identical endpoint a strictly negative dot product of outgoing directions
/// excludes collinear overlap. Otherwise defer to the general support predicates.
fn opposed_shared_endpoint_intersection(
    a: &LineSeg2,
    b: &LineSeg2,
) -> Option<LineLineIntersection> {
    for (a_point, a_other, a_param) in [
        (a.start(), a.end(), Real::zero()),
        (a.end(), a.start(), Real::one()),
    ] {
        for (b_point, b_other, b_param) in [
            (b.start(), b.end(), Real::zero()),
            (b.end(), b.start(), Real::one()),
        ] {
            if a_point != b_point {
                continue;
            }
            let (ax, ay) = a_other.delta_from(a_point);
            let (bx, by) = b_other.delta_from(b_point);
            // Distinct supports have only this common point. Coincident
            // supports also have only this point when their outgoing rays
            // oppose each other. A strictly negative dot product proves both
            // cases without deciding an expanded zero cross product.
            if compare_reals(&(ax * bx + ay * by), &Real::zero(), &CurveContext::STRICT)
                == Some(Ordering::Less)
            {
                return Some(LineLineIntersection::Point {
                    point: a_point.clone(),
                    a_param,
                    b_param,
                    kind: IntersectionKind::Endpoint,
                });
            }
        }
    }
    None
}

/// For parallel directions test the displacement against the first direction. Only a
/// decided zero determinant admits interval clipping.
fn intersect_parallel(
    a: &LineSeg2,
    b: &LineSeg2,
    policy: &CurveContext,
    rx: &Real,
    ry: &Real,
    qmp: (Real, Real),
) -> CurveResult<LineLineIntersection> {
    let collinear_test = cross(&qmp.0, &qmp.1, rx, ry);
    match is_zero(&collinear_test, policy) {
        Some(false) => Ok(LineLineIntersection::None),
        Some(true) => intersect_collinear(a, b, policy),
        None => Ok(LineLineIntersection::Uncertain {
            reason: UncertaintyReason::RealSign,
        }),
    }
}

/// Clip the second segment to the first unit interval. Distinguish a gap, a shared
/// endpoint and positive extent. Preserve the second parameter direction even when
/// reversed.
fn intersect_collinear(
    a: &LineSeg2,
    b: &LineSeg2,
    policy: &CurveContext,
) -> CurveResult<LineLineIntersection> {
    let t0 = parameter_on_line(a, b.start(), policy)?;
    let t1 = parameter_on_line(a, b.end(), policy)?;
    let Some((t_min, t_max)) = sort_pair(t0, t1, policy) else {
        return Ok(LineLineIntersection::Uncertain {
            reason: UncertaintyReason::Ordering,
        });
    };

    let overlap_start = max_real(t_min, Real::zero(), policy);
    let overlap_end = min_real(t_max, Real::one(), policy);
    let (Some(overlap_start), Some(overlap_end)) = (overlap_start, overlap_end) else {
        return Ok(LineLineIntersection::Uncertain {
            reason: UncertaintyReason::Ordering,
        });
    };

    match compare_reals(&overlap_start, &overlap_end, policy) {
        Some(Ordering::Greater) => Ok(LineLineIntersection::None),
        Some(Ordering::Equal) => {
            let point = a.point_at(overlap_start.clone())?;
            let b_param = parameter_on_line(b, &point, policy)?;
            Ok(LineLineIntersection::Point {
                point,
                a_param: overlap_start,
                b_param,
                kind: IntersectionKind::Endpoint,
            })
        }
        Some(Ordering::Less) => {
            let start_point = a.point_at(overlap_start.clone())?;
            let end_point = a.point_at(overlap_end.clone())?;
            let b_start = parameter_on_line(b, &start_point, policy)?;
            let b_end = parameter_on_line(b, &end_point, policy)?;
            let segment = LineSeg2::try_new(start_point, end_point)?;
            Ok(LineLineIntersection::Overlap {
                segment,
                a_range: ParamRange::new(overlap_start, overlap_end),
                b_range: ParamRange::new(b_start, b_end),
            })
        }
        None => Ok(LineLineIntersection::Uncertain {
            reason: UncertaintyReason::Ordering,
        }),
    }
}

/// Recover an unrestricted parameter for an incident point on a nondegenerate line,
/// preferring the x component. Propagate division failure or inability to choose a
/// usable component.
fn parameter_on_line(line: &LineSeg2, point: &Point2, policy: &CurveContext) -> CurveResult<Real> {
    let (dx, dy) = line.delta();
    let delta = point.delta_from(line.start());

    match is_zero(&dx, policy) {
        Some(false) => (delta.0 / dx).map_err(Into::into),
        Some(true) => (delta.1 / dy).map_err(Into::into),
        None => match is_zero(&dy, policy) {
            Some(false) => (delta.1 / dy).map_err(Into::into),
            _ => Err(crate::CurveError::Real(
                "could not choose nonzero line component".into(),
            )),
        },
    }
}

/// Evaluate the oriented planar determinant as a difference of products for support and
/// parameter tests.
fn cross(ax: &Real, ay: &Real, bx: &Real, by: &Real) -> Real {
    Real::diff_of_products(ax, by, ay, bx)
}

/// Use the exact signed product sum for a planar determinant whose four components are
/// already known to be dyadic.
fn cross_exact_dyadic(ax: &Real, ay: &Real, bx: &Real, by: &Real) -> Real {
    Real::exact_rational_signed_product_sum_known_dyadic([true, false], [[ax, by], [ay, bx]])
}

/// Pair two planar vectors with the Euclidean inner product used by the circle
/// equations.
fn dot(ax: &Real, ay: &Real, bx: &Real, by: &Real) -> Real {
    Real::dot2_refs([ax, ay], [bx, by])
}

/// Filter both secant roots in increasing line order. An unresolved candidate blocks
/// publication even when the other hit is known.
fn line_arc_two_candidates(
    arc: &CircularArc2,
    first: (Point2, Real),
    second: (Point2, Real),
    policy: &CurveContext,
) -> CurveResult<LineArcIntersection> {
    // Both the certified circle relation and the explicit preview adapter
    // supply increasing roots. Preserve that order through finite filtering.
    let first = line_arc_hit_candidate(arc, first.0, first.1, IntersectionKind::Crossing, policy)?;
    let second =
        line_arc_hit_candidate(arc, second.0, second.1, IntersectionKind::Crossing, policy)?;

    match (first, second) {
        (LineArcCandidate::Hit(first), LineArcCandidate::Hit(second)) => {
            Ok(LineArcIntersection::TwoPoints { first, second })
        }
        (LineArcCandidate::Hit(hit), LineArcCandidate::Miss)
        | (LineArcCandidate::Miss, LineArcCandidate::Hit(hit)) => {
            Ok(LineArcIntersection::Point(hit))
        }
        (LineArcCandidate::Miss, LineArcCandidate::Miss) => Ok(LineArcIntersection::None),
        (LineArcCandidate::Uncertain(reason), _) | (_, LineArcCandidate::Uncertain(reason)) => {
            Ok(LineArcIntersection::Uncertain { reason })
        }
    }
}

/// Resolves the remaining radius equality after the centers have been proved equal.
fn intersect_concentric_arcs(
    a: &CircularArc2,
    b: &CircularArc2,
    policy: &CurveContext,
) -> CurveResult<ArcArcIntersection> {
    let radius_delta = a.radius_squared() - b.radius_squared();
    match is_zero(&radius_delta, policy) {
        Some(false) => Ok(ArcArcIntersection::None),
        Some(true) => intersect_same_circle_arcs(a, b, policy),
        None => Ok(ArcArcIntersection::Uncertain {
            reason: UncertaintyReason::RealSign,
        }),
    }
}

/// A distinct common endpoint with its directed sweep fraction on each input.
#[derive(Clone, Debug)]
struct SameCircleArcCandidate {
    /// Exact point admitted by both sweeps.
    point: Point2,
    /// Fraction along the first arc, used to order candidate intervals.
    a_param: Real,
    /// Corresponding fraction along the second arc, including reversed traversal.
    b_param: Real,
}

impl SameCircleArcCandidate {
    /// Publish an isolated common endpoint with the two certified sweep fractions.
    fn endpoint_hit(&self) -> ArcArcIntersectionPoint {
        ArcArcIntersectionPoint {
            point: self.point.clone(),
            a_param: self.a_param.clone(),
            b_param: self.b_param.clone(),
            kind: IntersectionKind::Endpoint,
        }
    }
}

/// Uses shared endpoints to partition coincident supports in first-operand order.
/// A common full-turn seam contributes both limits of its angular chart.
fn intersect_same_circle_arcs(
    a: &CircularArc2,
    b: &CircularArc2,
    policy: &CurveContext,
) -> CurveResult<ArcArcIntersection> {
    if let Some(contact) = same_circle_adjacent_minor_arc_contact(a, b, policy) {
        return Ok(contact);
    }
    if same_circle_minor_arcs_decided_axis_separated(a, b, policy) {
        return Ok(ArcArcIntersection::None);
    }

    // Common endpoints delimit possible overlap intervals on the first sweep.
    let mut candidates = Vec::new();
    let mut indices = [None; 4];
    for (slot, point) in indices
        .iter_mut()
        .zip([a.start(), a.end(), b.start(), b.end()])
    {
        match insert_same_circle_candidate(&mut candidates, a, b, point, policy)? {
            Classification::Decided(index) => *slot = index,
            Classification::Uncertain(reason) => {
                return Ok(ArcArcIntersection::Uncertain { reason });
            }
        }
    }
    // Deduplication already proved which endpoint pairs name the same common point.
    // Only a seam on the common image needs a second parameter value.
    let a_seam = indices[0].filter(|index| Some(*index) == indices[1]);
    let b_seam = indices[2].is_some() && indices[2] == indices[3];
    if a_seam.is_some() || b_seam {
        for arc in [a, b] {
            if let Classification::Uncertain(reason) =
                crate::ExactCurveError::classify_result(arc.validate_circle_support(
                    crate::CurveOperation2::Intersection,
                    crate::CurveFamily2::CircularArc,
                    policy,
                ))?
            {
                return Ok(ArcArcIntersection::Uncertain { reason });
            }
        }
    }

    if candidates.is_empty() {
        return Ok(ArcArcIntersection::None);
    }

    if let Some(index) = a_seam {
        let mut last = candidates[index].clone();
        last.a_param = Real::one();
        candidates.push(last);
    }
    if let Some(reason) = sort_same_circle_candidates(&mut candidates, policy) {
        return Ok(ArcArcIntersection::Uncertain { reason });
    }

    if let Some(overlap) =
        same_circle_overlap_intervals(a, b, &candidates, a_seam.is_some(), b_seam, policy)?
    {
        return Ok(overlap);
    }

    match candidates.len() {
        1 => Ok(ArcArcIntersection::Point(candidates[0].endpoint_hit())),
        2 => Ok(ArcArcIntersection::TwoPoints {
            first: candidates[0].endpoint_hit(),
            second: candidates[1].endpoint_hit(),
        }),
        _ => Ok(ArcArcIntersection::Uncertain {
            reason: UncertaintyReason::Unsupported,
        }),
    }
}

/// Recognizes exactly one structurally shared endpoint once both directed sweeps
/// are proved minor and the endpoint roles give disjoint interiors.
fn same_circle_adjacent_minor_arc_contact(
    a: &CircularArc2,
    b: &CircularArc2,
    policy: &CurveContext,
) -> Option<ArcArcIntersection> {
    let same_orientation = a.is_clockwise() == b.is_clockwise();
    let (first_match, second_match) = if same_orientation {
        (a.end() == b.start(), a.start() == b.end())
    } else {
        (a.start() == b.start(), a.end() == b.end())
    };
    let (point, a_param, b_param) = match (same_orientation, first_match, second_match) {
        (true, true, false) => (a.end().clone(), Real::one(), Real::zero()),
        (true, false, true) => (a.start().clone(), Real::zero(), Real::one()),
        (false, true, false) => (a.start().clone(), Real::zero(), Real::zero()),
        (false, false, true) => (a.end().clone(), Real::one(), Real::one()),
        _ => return None,
    };
    // Degenerate arcs may make a second endpoint pair coincide. Preserve the
    // exact-one-common-endpoint requirement without paying for these two
    // comparisons on the overwhelmingly common nonadjacent path.
    let other_endpoint_matches = if same_orientation {
        a.start() == b.start() || a.end() == b.end()
    } else {
        a.start() == b.end() || a.end() == b.start()
    };
    if other_endpoint_matches {
        return None;
    }

    if !matches!(
        crate::arc_bezier::classify_sweep_with_policy(a, policy),
        Ok(Classification::Decided(
            crate::arc_bezier::ArcSweepKind::Minor
        ))
    ) || !matches!(
        crate::arc_bezier::classify_sweep_with_policy(b, policy),
        Ok(Classification::Decided(
            crate::arc_bezier::ArcSweepKind::Minor
        ))
    ) {
        return None;
    }

    Some(ArcArcIntersection::Point(ArcArcIntersectionPoint {
        point,
        a_param,
        b_param,
        kind: IntersectionKind::Endpoint,
    }))
}

/// Uses opposite sides of a center axis to exclude an intersection of two minor
/// sweeps. At least one side must be strict at both endpoints.
fn same_circle_minor_arcs_decided_axis_separated(
    first: &CircularArc2,
    second: &CircularArc2,
    policy: &CurveContext,
) -> bool {
    if !matches!(
        crate::arc_bezier::classify_sweep_with_policy(first, policy),
        Ok(Classification::Decided(
            crate::arc_bezier::ArcSweepKind::Minor
        ))
    ) || !matches!(
        crate::arc_bezier::classify_sweep_with_policy(second, policy),
        Ok(Classification::Decided(
            crate::arc_bezier::ArcSweepKind::Minor
        ))
    ) {
        return false;
    }

    let strict_side = |first: &Real, second: &Real, center: &Real| {
        let first = compare_reals(first, center, policy)?;
        let second = compare_reals(second, center, policy)?;
        match (first, second) {
            (Ordering::Less, Ordering::Less) => Some((Ordering::Less, true)),
            (Ordering::Greater, Ordering::Greater) => Some((Ordering::Greater, true)),
            (Ordering::Less | Ordering::Equal, Ordering::Less | Ordering::Equal)
                if first == Ordering::Less || second == Ordering::Less =>
            {
                Some((Ordering::Less, false))
            }
            (Ordering::Greater | Ordering::Equal, Ordering::Greater | Ordering::Equal)
                if first == Ordering::Greater || second == Ordering::Greater =>
            {
                Some((Ordering::Greater, false))
            }
            _ => None,
        }
    };
    for (first_start, first_end, second_start, second_end, center) in [
        (
            first.start().x(),
            first.end().x(),
            second.start().x(),
            second.end().x(),
            first.center().x(),
        ),
        (
            first.start().y(),
            first.end().y(),
            second.start().y(),
            second.end().y(),
            first.center().y(),
        ),
    ] {
        if let (Some((first_side, first_strict)), Some((second_side, second_strict))) = (
            strict_side(first_start, first_end, center),
            strict_side(second_start, second_end, center),
        ) && first_side != second_side
            && (first_strict || second_strict)
        {
            return true;
        }
    }
    false
}

/// Returns the common endpoint's index, reusing a previous incidence on proved equality.
/// A point outside either sweep contributes no candidate.
fn insert_same_circle_candidate(
    candidates: &mut Vec<SameCircleArcCandidate>,
    a: &CircularArc2,
    b: &CircularArc2,
    point: &Point2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    match a.contains_sweep_point_with_policy(point, policy) {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    match b.contains_sweep_point_with_policy(point, policy) {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    for (index, existing) in candidates.iter().enumerate() {
        match is_zero(&existing.point.distance_squared(point), policy) {
            Some(true) => return Ok(Classification::Decided(Some(index))),
            Some(false) => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }

    let a_param = match a.sweep_fraction_for_incident_point(point, policy)? {
        Classification::Decided(param) => param,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let b_param = match b.sweep_fraction_for_incident_point(point, policy)? {
        Classification::Decided(param) => param,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    candidates.push(SameCircleArcCandidate {
        point: point.clone(),
        a_param,
        b_param,
    });
    Ok(Classification::Decided(Some(candidates.len() - 1)))
}

/// Orders common endpoints by their first-arc fractions. An unresolved comparison
/// leaves the subdivision undecided.
fn sort_same_circle_candidates(
    candidates: &mut [SameCircleArcCandidate],
    policy: &CurveContext,
) -> Option<UncertaintyReason> {
    for index in 1..candidates.len() {
        let mut cursor = index;
        while cursor > 0 {
            match compare_reals(
                &candidates[cursor - 1].a_param,
                &candidates[cursor].a_param,
                policy,
            ) {
                Some(Ordering::Greater) => candidates.swap(cursor - 1, cursor),
                Some(Ordering::Less | Ordering::Equal) => break,
                None => return Some(UncertaintyReason::Ordering),
            }
            cursor -= 1;
        }
    }

    None
}

/// Selects common intervals in increasing first-arc order. The seam flags record
/// proved coincidence of the corresponding operand's endpoints on the common image.
/// The first seam has both chart limits in `candidates`; the second is lifted to
/// one on the appropriate side of a returned interval.
fn same_circle_overlap_intervals(
    a: &CircularArc2,
    b: &CircularArc2,
    candidates: &[SameCircleArcCandidate],
    a_seam: bool,
    b_seam: bool,
    policy: &CurveContext,
) -> CurveResult<Option<ArcArcIntersection>> {
    let same_direction = a.is_clockwise() == b.is_clockwise();
    let mut first_overlap = None;
    for (index, adjacent) in candidates.windows(2).enumerate() {
        let start = &adjacent[0];
        let end = &adjacent[1];
        match compare_reals(&start.a_param, &end.a_param, policy) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal) => continue,
            Some(Ordering::Greater) | None => {
                return Ok(Some(ArcArcIntersection::Uncertain {
                    reason: UncertaintyReason::Ordering,
                }));
            }
        }
        let a_range = ParamRange::new(start.a_param.clone(), end.a_param.clone());
        let segment = if a_seam || b_seam {
            // A proper second arc excludes the gap from its exit back to its entry.
            // Endpoint sweep fractions were retained as exact zero and one at insertion.
            if !b_seam {
                let (entry, exit) = if same_direction {
                    (Real::zero(), Real::one())
                } else {
                    (Real::one(), Real::zero())
                };
                if start.b_param == exit || end.b_param == entry {
                    continue;
                }
            }
            if a_range.start() == &Real::zero() && a_range.end() == &Real::one() {
                a.clone()
            } else {
                match a.fragment_between_sweep_range(
                    start.point.clone(),
                    end.point.clone(),
                    &a_range,
                    policy,
                )? {
                    Classification::Decided(fragment) => fragment,
                    Classification::Uncertain(reason) => {
                        return Ok(Some(ArcArcIntersection::Uncertain { reason }));
                    }
                }
            }
        } else {
            let segment = CircularArc2::try_from_center(
                start.point.clone(),
                end.point.clone(),
                a.center().clone(),
                a.is_clockwise(),
            )?;
            let representative = match segment.representative_point_with_policy(policy)? {
                Classification::Decided(point) => point,
                Classification::Uncertain(reason) => {
                    return Ok(Some(ArcArcIntersection::Uncertain { reason }));
                }
            };
            match b.contains_sweep_point_with_policy(&representative, policy) {
                Classification::Decided(true) => segment,
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Some(ArcArcIntersection::Uncertain { reason }));
                }
            }
        };
        // The second circle stores its seam as zero. Arrival in its own direction
        // (or departure against it) uses the other end of the chart.
        let b_start = if b_seam && !same_direction && start.b_param == Real::zero() {
            Real::one()
        } else {
            start.b_param.clone()
        };
        let b_end = if b_seam && same_direction && end.b_param == Real::zero() {
            Real::one()
        } else {
            end.b_param.clone()
        };
        let part = ArcArcOverlap {
            segment,
            a_range,
            b_range: ParamRange::new(b_start, b_end),
        };
        if let Some((_, first)) = first_overlap {
            // Two connected circular sweeps have at most two overlap intervals,
            // including a split where either operand's unit chart wraps.
            return Ok(Some(ArcArcIntersection::TwoOverlaps(Box::new([
                first, part,
            ]))));
        }
        first_overlap = Some((index, part));
    }
    Ok(first_overlap.map(|(index, part)| {
        if !a_seam && !b_seam && candidates.len() == 3 {
            // The interval joins adjacent entries. The remaining entry is the
            // isolated common endpoint, before or after it in first-arc order.
            let isolated = if index == 0 {
                &candidates[2]
            } else {
                &candidates[0]
            };
            ArcArcIntersection::OverlapAndPoint {
                overlap: Box::new(part),
                point: isolated.endpoint_hit(),
            }
        } else if !a_seam && !b_seam && candidates.len() > 3 {
            ArcArcIntersection::Uncertain {
                reason: UncertaintyReason::Unsupported,
            }
        } else {
            ArcArcIntersection::Overlap {
                segment: part.segment,
                a_range: part.a_range,
                b_range: part.b_range,
            }
        }
    }))
}

/// Intersect arcs with distinct centers. Filter tangent and secant witnesses through
/// both sweeps. Edge preview may supply approximate candidates before the radical-axis
/// solve.
fn intersect_distinct_circle_arcs(
    a: &CircularArc2,
    b: &CircularArc2,
    center_delta: (Real, Real),
    center_distance_squared: Real,
    policy: &CurveContext,
) -> CurveResult<ArcArcIntersection> {
    if policy.is_edge_preview()
        && let Some(result) = intersect_distinct_circle_arcs_edge_preview(a, b, policy)?
    {
        return Ok(result);
    }

    match circle_relation_for_distinct_supports(
        a.center(),
        a.radius_squared_ref(),
        b.radius_squared_ref(),
        center_delta,
        center_distance_squared,
        policy,
    )? {
        CircleCircleRelation::Disjoint => Ok(ArcArcIntersection::None),
        CircleCircleRelation::Tangent { point } => {
            match arc_arc_hit_candidate(a, b, point, IntersectionKind::Tangent, policy)? {
                ArcArcCandidate::Hit(hit) => Ok(ArcArcIntersection::Point(hit)),
                ArcArcCandidate::Miss => Ok(ArcArcIntersection::None),
                ArcArcCandidate::Uncertain(reason) => Ok(ArcArcIntersection::Uncertain { reason }),
            }
        }
        CircleCircleRelation::Secant {
            first_point,
            second_point,
        } => arc_arc_two_candidates(a, b, first_point, second_point, policy),
        CircleCircleRelation::Uncertain { reason } => Ok(ArcArcIntersection::Uncertain { reason }),
        CircleCircleRelation::Coincident => Ok(ArcArcIntersection::Uncertain {
            reason: UncertaintyReason::Unsupported,
        }),
    }
}

/// Project onto the line of centers using the nonzero squared separation. The signed
/// squared height decides disjointness, tangency or two contacts, left then right of the
/// directed center line.
fn circle_relation_for_distinct_supports(
    first_center: &Point2,
    first_radius_squared: &Real,
    second_radius_squared: &Real,
    center_delta: (Real, Real),
    center_distance_squared: Real,
    policy: &CurveContext,
) -> CurveResult<CircleCircleRelation> {
    // Radical-axis circle intersection: project from `a.center` toward
    // `b.center`, then step perpendicular by the solved height. This is the
    // standard closed-form circle-circle construction
    // primitive-intersection catalogue; exact sign classification of
    // `height_squared` decides disjoint/tangent/two-point topology.
    let along_numerator = (first_radius_squared - second_radius_squared) + &center_distance_squared;
    let along_denominator = Real::from(2_i8) * &center_distance_squared;
    let along = (along_numerator / &along_denominator)?;
    let base = Point2::new(
        first_center.x() + (&center_delta.0 * &along),
        first_center.y() + (&center_delta.1 * &along),
    );
    let height_squared = first_radius_squared - ((&along * &along) * &center_distance_squared);

    match crate::classify::real_sign(&height_squared, policy) {
        Some(RealSign::Negative) => Ok(CircleCircleRelation::Disjoint),
        Some(RealSign::Zero) => Ok(CircleCircleRelation::Tangent { point: base }),
        Some(RealSign::Positive) => {
            let offset_scale = (height_squared / &center_distance_squared)?.sqrt()?;
            let offset_x = &center_delta.1 * &offset_scale;
            let offset_y = &center_delta.0 * &offset_scale;
            let first = Point2::new(base.x() - &offset_x, base.y() + &offset_y);
            let second = Point2::new(base.x() + offset_x, base.y() - offset_y);
            Ok(CircleCircleRelation::Secant {
                first_point: first,
                second_point: second,
            })
        }
        None => Ok(CircleCircleRelation::Uncertain {
            reason: UncertaintyReason::RealSign,
        }),
    }
}

/// Construct binary64 candidates for edge preview. Decline unusable circle data and
/// nearly coincident centers. Treat heights within the squared tolerance as tangencies
/// and propagate conversion failures.
fn intersect_distinct_circle_arcs_edge_preview(
    a: &CircularArc2,
    b: &CircularArc2,
    policy: &CurveContext,
) -> CurveResult<Option<ArcArcIntersection>> {
    let Some([ax, ay, bx, by, radius_a_squared, radius_b_squared]) = preview_circle_data(a, b)
    else {
        return Ok(None);
    };

    if radius_a_squared < 0.0 || radius_b_squared < 0.0 {
        return Ok(None);
    }

    let radius_a = radius_a_squared.sqrt();
    let radius_b = radius_b_squared.sqrt();
    let dx = bx - ax;
    let dy = by - ay;
    let center_distance_squared = dx.mul_add(dx, dy * dy);
    let tolerance = preview_length_tolerance([ax, ay, bx, by, radius_a, radius_b]);
    if center_distance_squared <= tolerance * tolerance {
        return Ok(None);
    }

    let along = (radius_a_squared - radius_b_squared + center_distance_squared)
        / (2.0 * center_distance_squared);
    let base_x = ax + dx * along;
    let base_y = ay + dy * along;
    let height_squared = radius_a_squared - along * along * center_distance_squared;
    let squared_tolerance = tolerance * tolerance;

    if height_squared < -squared_tolerance {
        return Ok(Some(ArcArcIntersection::None));
    }

    if height_squared.abs() <= squared_tolerance {
        let base = Point2::new(Real::try_from(base_x)?, Real::try_from(base_y)?);
        return Ok(Some(
            match arc_arc_hit_candidate(a, b, base, IntersectionKind::Tangent, policy)? {
                ArcArcCandidate::Hit(hit) => ArcArcIntersection::Point(hit),
                ArcArcCandidate::Miss => ArcArcIntersection::None,
                ArcArcCandidate::Uncertain(reason) => ArcArcIntersection::Uncertain { reason },
            },
        ));
    }

    let offset_scale = (height_squared / center_distance_squared).sqrt();
    let offset_x = dy * offset_scale;
    let offset_y = dx * offset_scale;
    let first = Point2::new(
        Real::try_from(base_x - offset_x)?,
        Real::try_from(base_y + offset_y)?,
    );
    let second = Point2::new(
        Real::try_from(base_x + offset_x)?,
        Real::try_from(base_y - offset_y)?,
    );

    arc_arc_two_candidates(a, b, first, second, policy).map(Some)
}

/// Extract both centers followed by both squared radii as lossy finite binary64 values.
/// Missing or nonfinite coordinates prevent preview.
fn preview_circle_data(a: &CircularArc2, b: &CircularArc2) -> Option<[f64; 6]> {
    let data = [
        a.center().x().to_f64_lossy()?,
        a.center().y().to_f64_lossy()?,
        b.center().x().to_f64_lossy()?,
        b.center().y().to_f64_lossy()?,
        a.radius_squared().to_f64_lossy()?,
        b.radius_squared().to_f64_lossy()?,
    ];

    data.iter().all(|value| value.is_finite()).then_some(data)
}

/// Scale the larger configured preview tolerance, or the default factor of 1e-12, by the
/// largest absolute center coordinate or radius with a unit floor.
fn preview_length_tolerance(values: [f64; 6]) -> f64 {
    let scale = values.into_iter().map(f64::abs).fold(1.0_f64, f64::max);
    crate::policy::preview_tolerance()
        .map(|tolerance| tolerance.absolute.max(tolerance.relative) * scale)
        .unwrap_or(1e-12 * scale)
}

/// Keep the construction order of secant witnesses that pass both sweeps. Either
/// unresolved candidate prevents a complete result.
fn arc_arc_two_candidates(
    a: &CircularArc2,
    b: &CircularArc2,
    first: Point2,
    second: Point2,
    policy: &CurveContext,
) -> CurveResult<ArcArcIntersection> {
    let first = arc_arc_hit_candidate(a, b, first, IntersectionKind::Crossing, policy)?;
    let second = arc_arc_hit_candidate(a, b, second, IntersectionKind::Crossing, policy)?;

    match (first, second) {
        (ArcArcCandidate::Hit(first), ArcArcCandidate::Hit(second)) => {
            Ok(ArcArcIntersection::TwoPoints { first, second })
        }
        (ArcArcCandidate::Hit(hit), ArcArcCandidate::Miss)
        | (ArcArcCandidate::Miss, ArcArcCandidate::Hit(hit)) => Ok(ArcArcIntersection::Point(hit)),
        (ArcArcCandidate::Miss, ArcArcCandidate::Miss) => Ok(ArcArcIntersection::None),
        (ArcArcCandidate::Uncertain(reason), _) | (_, ArcArcCandidate::Uncertain(reason)) => {
            Ok(ArcArcIntersection::Uncertain { reason })
        }
    }
}

/// Disposition of one supporting-circle contact after checking the finite arc sweeps.
#[allow(clippy::large_enum_variant)]
enum ArcArcCandidate {
    /// Both sweeps contain the point and both local fractions are available.
    Hit(
        /// Contact kind, position and both local sweep parameters.
        ArcArcIntersectionPoint,
    ),
    /// One sweep excludes the point.
    Miss,
    /// A sweep, endpoint or fraction could not be resolved.
    Uncertain(
        /// Reason the candidate cannot be accepted or excluded.
        UncertaintyReason,
    ),
}

/// Test arc sweeps in operand order, give endpoint incidence precedence over tangency or
/// crossing, and retain both angular parameters for later splitting.
fn arc_arc_hit_candidate(
    a: &CircularArc2,
    b: &CircularArc2,
    point: Point2,
    base_kind: IntersectionKind,
    policy: &CurveContext,
) -> CurveResult<ArcArcCandidate> {
    match a.contains_sweep_point_with_policy(&point, policy) {
        Classification::Decided(false) => return Ok(ArcArcCandidate::Miss),
        Classification::Decided(true) => {}
        Classification::Uncertain(reason) => return Ok(ArcArcCandidate::Uncertain(reason)),
    }
    match b.contains_sweep_point_with_policy(&point, policy) {
        Classification::Decided(false) => return Ok(ArcArcCandidate::Miss),
        Classification::Decided(true) => {}
        Classification::Uncertain(reason) => return Ok(ArcArcCandidate::Uncertain(reason)),
    }

    let Some(a_endpoint) = a.contains_endpoint(&point, policy) else {
        return Ok(ArcArcCandidate::Uncertain(UncertaintyReason::RealSign));
    };
    let Some(b_endpoint) = b.contains_endpoint(&point, policy) else {
        return Ok(ArcArcCandidate::Uncertain(UncertaintyReason::RealSign));
    };
    let kind = if a_endpoint || b_endpoint {
        IntersectionKind::Endpoint
    } else {
        base_kind
    };

    let a_param = match a.sweep_fraction_for_incident_point(&point, policy)? {
        Classification::Decided(param) => param,
        Classification::Uncertain(reason) => return Ok(ArcArcCandidate::Uncertain(reason)),
    };
    let b_param = match b.sweep_fraction_for_incident_point(&point, policy)? {
        Classification::Decided(param) => param,
        Classification::Uncertain(reason) => return Ok(ArcArcCandidate::Uncertain(reason)),
    };
    Ok(ArcArcCandidate::Hit(ArcArcIntersectionPoint {
        a_param,
        b_param,
        point,
        kind,
    }))
}

/// Disposition of a supporting line and circle contact on the bounded operands.
#[allow(clippy::large_enum_variant)]
enum LineArcCandidate {
    /// The line interval and arc sweep both admit the point.
    Hit(
        /// Contact kind and position with the two distinct parameter charts.
        LineArcIntersectionPoint,
    ),
    /// At least one of the two finite domains excludes the point.
    Miss,
    /// Membership or the evidence required for a finite hit is unresolved.
    Uncertain(
        /// First unresolved decision needed for this candidate.
        UncertaintyReason,
    ),
}

/// Try strict interval and sweep exclusions before using a permitted terminal decision.
/// Classify a boundary hit as an endpoint and retain the angular fraction alongside the
/// line parameter.
fn line_arc_hit_candidate(
    arc: &CircularArc2,
    point: Point2,
    line_param: Real,
    base_kind: IntersectionKind,
    policy: &CurveContext,
) -> CurveResult<LineArcCandidate> {
    // Membership needs both domains. Exhaust their certified exclusions
    // before consuming approximation for an otherwise unresolved endpoint.
    let strict = policy.strict_counterpart();
    let mut in_line_range = in_closed_unit_interval(&line_param, &strict);
    if in_line_range == Some(false) {
        return Ok(LineArcCandidate::Miss);
    }

    let mut in_arc_sweep = arc.contains_sweep_point_with_policy(&point, &strict);
    if in_arc_sweep == Classification::Decided(false) {
        return Ok(LineArcCandidate::Miss);
    }
    if policy.permits_approximate_512() {
        in_line_range = in_line_range.or_else(|| in_closed_unit_interval(&line_param, policy));
        if in_line_range == Some(false) {
            return Ok(LineArcCandidate::Miss);
        }
        if matches!(in_arc_sweep, Classification::Uncertain(_)) {
            in_arc_sweep = arc.contains_sweep_point_with_policy(&point, policy);
        }
    }
    match in_arc_sweep {
        Classification::Decided(false) => return Ok(LineArcCandidate::Miss),
        Classification::Decided(true) => {}
        Classification::Uncertain(reason) => {
            return Ok(LineArcCandidate::Uncertain(reason));
        }
    }
    if in_line_range.is_none() {
        return Ok(LineArcCandidate::Uncertain(UncertaintyReason::Ordering));
    }

    let Some(line_endpoint) = at_unit_interval_endpoint(&line_param, policy) else {
        return Ok(LineArcCandidate::Uncertain(UncertaintyReason::Ordering));
    };
    let Some(arc_endpoint) = arc.contains_endpoint(&point, policy) else {
        return Ok(LineArcCandidate::Uncertain(UncertaintyReason::RealSign));
    };
    let kind = if line_endpoint || arc_endpoint {
        IntersectionKind::Endpoint
    } else {
        base_kind
    };

    let arc_param = match arc.sweep_fraction_for_incident_point(&point, policy)? {
        Classification::Decided(param) => param,
        Classification::Uncertain(reason) => return Ok(LineArcCandidate::Uncertain(reason)),
    };
    Ok(LineArcCandidate::Hit(LineArcIntersectionPoint {
        arc_param,
        point,
        line_param,
        kind,
    }))
}

/// For edge preview, lift a finite floating interpolant when available. Otherwise
/// evaluate the line with the rational normal form of its parameter when that form
/// exists.
fn line_point_at_for_policy(
    line: &LineSeg2,
    line_param: &Real,
    policy: &CurveContext,
) -> CurveResult<Point2> {
    if policy.is_edge_preview()
        && let (Some(t), Some(start_x), Some(start_y), Some(end_x), Some(end_y)) = (
            line_param.to_f64_lossy(),
            line.start().x().to_f64_lossy(),
            line.start().y().to_f64_lossy(),
            line.end().x().to_f64_lossy(),
            line.end().y().to_f64_lossy(),
        )
    {
        // Edge-preview mode is intentionally approximate. Re-lifting the
        // interpolated point keeps line/arc sweep tests from depending on
        // unsimplified radical expressions in the preview expression. This is
        // a display-side finite-output choice, the category finite-output segment intersection isolates from
        // exact segment-intersection predicates in "Practical Segment
        // Intersection with Finite Precision Output".
        let x = start_x.mul_add(1.0 - t, end_x * t);
        let y = start_y.mul_add(1.0 - t, end_y * t);
        if x.is_finite() && y.is_finite() {
            return Ok(Point2::new(Real::try_from(x)?, Real::try_from(y)?));
        }
    }

    let parameter = line_param
        .exact_rational_normal_form()
        .map(Real::new)
        .unwrap_or_else(|| line_param.clone());
    line.point_at(parameter)
}

/// Exercise segment intersection, domain rejection and certified endpoint reuse alongside
/// exact reference kernels.
#[cfg(test)]
mod tests {
    use super::*;

    /// Disjoint boxes, an exact crossing and coincident supports all require a
    /// live work scope. A fresh query must still recover the unit-circle contacts.
    #[test]
    fn primitive_intersections_after_work_denial() {
        let p = Point2::from_values;
        let line = LineSeg2::try_new(p(-2, 0), p(2, 0)).unwrap();
        let vertical = LineSeg2::try_new(p(0, -1), p(0, 1)).unwrap();
        let far = LineSeg2::try_new(p(3, 0), p(4, 0)).unwrap();
        let arc = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
        let a = Segment2::Arc(arc.clone());
        let b = Segment2::Line(line.clone());
        crate::test_support::after_denial(|| {
            let blocked = |error: Option<crate::ExactCurveError>| {
                matches!(error, Some(crate::ExactCurveError::Blocked(b))
                    if b.reason() == crate::UncertaintyReason::BudgetExhausted)
            };
            assert_eq!(
                [
                    blocked(line.intersect_line(&far).err()),
                    blocked(line.intersect_line(&vertical).err()),
                    blocked(line.intersect_arc(&arc).err()),
                    blocked(line.supporting_line_circle_relation(&arc).err()),
                    blocked(arc.circle_relation(&arc).err()),
                    blocked(arc.intersect_arc(&arc).err()),
                    blocked(a.intersect_segment(&b).err()),
                ],
                [true; 7]
            );
        });
        assert!(line.intersect_line(&far).unwrap().is_none());
        assert!(matches!(line.intersect_line(&vertical).unwrap(),
            LineLineIntersection::Point { point, kind: IntersectionKind::Crossing, .. } if point == p(0,0)));
        assert!(
            line.supporting_line_circle_relation(&arc)
                .unwrap()
                .is_secant()
        );
        assert!(matches!(line.intersect_arc(&arc).unwrap(),
            LineArcIntersection::Point(hit) if hit.point == p(1,0) && hit.kind == IntersectionKind::Endpoint));
        assert_eq!(
            arc.circle_relation(&arc).unwrap(),
            CircleCircleRelation::Coincident
        );
        assert!(
            matches!(arc.intersect_arc(&arc).unwrap(), ArcArcIntersection::Overlap { segment, .. } if segment == arc)
        );
    }

    /// Keep a certified sweep exclusion independent of an unresolved line endpoint in
    /// both directions and under both policies.
    #[test]
    fn line_arc_domain_exclusion_does_not_consume_unneeded_ordering() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let endpoint_parameter = &sine * &sine + &cosine * &cosine;
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            endpoint_parameter.exact_rational_normal_form(),
            Some(hyperreal::Rational::one())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        let endpoint_parameter = Real::one() + crate::test_support::terminally_unresolved_zero();
        let arc = CircularArc2::try_from_center(
            Point2::from_values(1, 0),
            Point2::from_values(0, 1),
            Point2::from_values(0, 0),
            false,
        )
        .unwrap();
        let line =
            LineSeg2::try_new(Point2::from_values(-2, 0), Point2::from_values(-1, 0)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let (line, parameter) = if reversed {
                    (line.reversed(), Real::one() - &endpoint_parameter)
                } else {
                    (line.clone(), endpoint_parameter.clone())
                };
                assert_eq!(
                    in_closed_unit_interval(&parameter, &CurveContext::STRICT),
                    None
                );
                let result = crate::policy::resolve_certified_operation(&policy, |policy| {
                    line_arc_hit_candidate(
                        &arc,
                        line.point_at(parameter.clone()).unwrap(),
                        parameter,
                        IntersectionKind::Crossing,
                        policy,
                    )
                })
                .unwrap();
                assert_eq!(result.certainty, crate::CurveCertainty::Certified);
                assert!(matches!(result.value, LineArcCandidate::Miss));
            }
        }
    }

    /// Retain a known endpoint match even when equality with the opposite endpoint
    /// cannot be decided.
    #[test]
    fn arc_endpoint_membership_survives_an_unresolved_other_endpoint() {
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
        let first = Point2::new(Real::one(), unresolved_zero);
        let second = Point2::from_values(1, 0);
        assert_eq!(
            is_zero(&first.distance_squared(&second), &CurveContext::STRICT),
            None
        );
        let arc =
            CircularArc2::try_from_center(first, second, Point2::from_values(0, 0), false).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for endpoint in [arc.start(), arc.end()] {
                assert_eq!(
                    arc.contains_sweep_point_with_policy(endpoint, &policy),
                    Classification::Decided(true)
                );
            }
        }
    }

    /// Reinsert algebraic secant contacts as line endpoints and check the remaining
    /// secant and tangent cases against the original circle.
    #[test]
    fn line_arc_reentry_preserves_certified_algebraic_endpoints() {
        let center = Point2::from_values(0, 0);
        let circle = CircularArc2::try_from_center(
            Point2::from_values(1, 0),
            Point2::from_values(0, 1),
            center.clone(),
            false,
        )
        .unwrap();
        let outside = Point2::from_values(-2, 0);
        let support = LineSeg2::try_new(outside.clone(), Point2::from_values(2, 1)).unwrap();
        // The same contacts, independently evaluated from the line/circle
        // equations: t=(8 +/- sqrt(13))/17, P=(-2+4t,t).
        let root = Real::from(13).sqrt().unwrap();
        let endpoint = |sign: i8| {
            let radical = Real::from(sign) * &root;
            Point2::new(
                ((Real::from(-2) + Real::from(4) * &radical) / Real::from(17)).unwrap(),
                ((Real::from(8) + radical) / Real::from(17)).unwrap(),
            )
        };
        let (endpoint_first, endpoint_second) = (endpoint(-1), endpoint(1));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let LineCircleRelation::Secant {
                first_point: first,
                second_point: second,
                ..
            } = support
                .supporting_line_circle_relation_with_policy(&circle, &policy)
                .unwrap()
            else {
                panic!("the independent line crosses the unit circle twice");
            };
            for clockwise in [false, true] {
                // The supporting-circle result certifies both endpoint incidences.
                let arc = CircularArc2::new_with_certified_radius(
                    first.clone(),
                    second.clone(),
                    center.clone(),
                    Real::one(),
                    clockwise,
                    None,
                )
                .unwrap();
                for reversed in [false, true] {
                    let line = LineSeg2::try_new(outside.clone(), endpoint_first.clone()).unwrap();
                    let line = if reversed { line.reversed() } else { line };
                    let LineArcIntersection::Point(hit) =
                        line.intersect_arc_with_policy(&arc, &policy).unwrap()
                    else {
                        panic!("the trimmed line has exactly its retained endpoint contact");
                    };
                    assert_eq!(hit.point, endpoint_first);
                    assert_eq!(
                        hit.line_param,
                        if reversed { Real::zero() } else { Real::one() }
                    );
                    assert_eq!(hit.arc_param, Real::zero());
                    assert_eq!(hit.kind, IntersectionKind::Endpoint);

                    let line =
                        LineSeg2::try_new(endpoint_first.clone(), endpoint_second.clone()).unwrap();
                    let line = if reversed { line.reversed() } else { line };
                    let LineArcIntersection::TwoPoints {
                        first: start,
                        second: end,
                    } = line.intersect_arc_with_policy(&arc, &policy).unwrap()
                    else {
                        panic!("both certified chord endpoints must remain distinct contacts");
                    };
                    assert_eq!(start.point, *line.start());
                    assert_eq!(end.point, *line.end());
                    assert_eq!(start.line_param, Real::zero());
                    assert_eq!(end.line_param, Real::one());
                    assert_eq!(start.kind, IntersectionKind::Endpoint);
                    assert_eq!(end.kind, IntersectionKind::Endpoint);

                    let tangent =
                        endpoint_first.translated(-endpoint_first.y(), endpoint_first.x().clone());
                    let line = LineSeg2::try_new(endpoint_first.clone(), tangent).unwrap();
                    let line = if reversed { line.reversed() } else { line };
                    let LineCircleRelation::Tangent { point, line_param } = line
                        .supporting_line_circle_relation_with_policy(&arc, &policy)
                        .unwrap()
                    else {
                        panic!("the retained endpoint tangent has one contact");
                    };
                    assert_eq!(point, endpoint_first);
                    assert_eq!(
                        line_param,
                        if reversed { Real::one() } else { Real::zero() }
                    );
                }
            }
        }
    }

    /// Hide the positive residual `2^(-3000)` behind two equal expressions involving `√2`
    /// and `π` to exercise cancellation during sign decisions.
    fn exact_normal_positive() -> Real {
        let root_two = Real::from(2).sqrt().unwrap();
        let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
        let half = r!(1 / 2);
        let shared_offset = root_two.clone() * Real::from(3) + half;
        let contact = (((root_two.clone() * Real::from(4) - shared_offset.clone()) * Real::pi())
            * root_two_over_pi.clone()
            / Real::from(4))
        .unwrap();
        let domain = (((root_two * Real::from(2) - shared_offset) * Real::pi()) * root_two_over_pi
            / Real::from(4))
        .unwrap()
            + Real::one();
        contact - domain + Real::from(2).powi_i64(-3000).unwrap()
    }

    /// Recover the sole common point of opposed rays under operand exchange and reversal
    /// without expanding a hard zero determinant.
    #[test]
    fn shared_line_endpoints_do_not_require_a_zero_determinant() {
        let theta = (Real::pi() / Real::from(24)).unwrap();
        let run = Real::from(2) * (theta.clone() - theta.clone().sin());
        let rise = Real::from(2) * (Real::one() - theta.cos());
        let scale = r!(5 / 4);
        let center = Point2::new((Real::pi() / Real::from(4)).unwrap(), Real::zero());
        let first = LineSeg2::try_new(
            center.translated(&scale * &run, -(&scale * &rise)),
            center.clone(),
        )
        .unwrap();
        let second = LineSeg2::try_new(center.clone(), center.translated(-run, rise)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reverse_first in [false, true] {
                for reverse_second in [false, true] {
                    let a = if reverse_first {
                        first.reversed()
                    } else {
                        first.clone()
                    };
                    let b = if reverse_second {
                        second.reversed()
                    } else {
                        second.clone()
                    };
                    let a_parameter = if reverse_first {
                        Real::zero()
                    } else {
                        Real::one()
                    };
                    let b_parameter = if reverse_second {
                        Real::one()
                    } else {
                        Real::zero()
                    };
                    for (left, right, expected_a, expected_b) in [
                        (&a, &b, &a_parameter, &b_parameter),
                        (&b, &a, &b_parameter, &a_parameter),
                    ] {
                        let LineLineIntersection::Point {
                            point,
                            a_param,
                            b_param,
                            kind,
                        } = left.intersect_line_with_policy(right, &policy).unwrap()
                        else {
                            panic!("opposed finite rays intersect only at their shared endpoint");
                        };
                        assert_eq!(point, center);
                        assert_eq!(&a_param, expected_a);
                        assert_eq!(&b_param, expected_b);
                        assert_eq!(kind, IntersectionKind::Endpoint);
                    }
                }
            }
        }
    }

    /// Recover the exact crossing and midpoint parameters even with a nontrivial
    /// symbolic coordinate.
    #[test]
    fn line_intersection_reuses_a_certified_nonzero_determinant() {
        let extent = exact_normal_positive();
        let half = r!(1 / 2);
        let crossing_x = &extent * &half;
        let horizontal = LineSeg2::try_new(
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(extent, Real::zero()),
        )
        .unwrap();
        let vertical = LineSeg2::try_new(
            Point2::new(crossing_x.clone(), Real::from(-1)),
            Point2::new(crossing_x.clone(), Real::one()),
        )
        .unwrap();

        let LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } = horizontal
            .intersect_line_with_policy(&vertical, &CurveContext::STRICT)
            .unwrap()
        else {
            panic!("the certified crossing must construct");
        };
        assert_eq!(kind, IntersectionKind::Crossing);
        assert_eq!(
            compare_reals(point.x(), &crossing_x, &CurveContext::STRICT),
            Some(Ordering::Equal)
        );
        assert_eq!(point.y(), &Real::zero());
        assert_eq!(
            compare_reals(&a_param, &half, &CurveContext::STRICT),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(&b_param, &half, &CurveContext::STRICT),
            Some(Ordering::Equal)
        );
    }

    /// Cover both denominator signs, both endpoints and exterior sides, and decline a
    /// zero denominator.
    #[test]
    fn exact_rational_quotient_interval_handles_both_denominator_signs() {
        for (numerator, denominator, expected) in [
            (0, 2, ExactUnitIntervalLocation::Endpoint),
            (1, 2, ExactUnitIntervalLocation::Interior),
            (2, 2, ExactUnitIntervalLocation::Endpoint),
            (3, 2, ExactUnitIntervalLocation::Outside),
            (-1, 2, ExactUnitIntervalLocation::Outside),
            (0, -2, ExactUnitIntervalLocation::Endpoint),
            (-1, -2, ExactUnitIntervalLocation::Interior),
            (-2, -2, ExactUnitIntervalLocation::Endpoint),
            (-3, -2, ExactUnitIntervalLocation::Outside),
            (1, -2, ExactUnitIntervalLocation::Outside),
        ] {
            assert_eq!(
                exact_rational_quotient_unit_interval(
                    &Real::from(numerator),
                    &Real::from(denominator),
                ),
                Some(expected),
            );
        }
        assert_eq!(
            exact_rational_quotient_unit_interval(&Real::one(), &Real::zero()),
            None,
        );
    }

    /// Distinguish separation, oriented crossing and collinear fallback. Include
    /// rational thirds beyond exact binary64 coordinates.
    #[test]
    fn certified_support_separation_is_conservative() {
        let line = |start: (i32, i32), end: (i32, i32)| {
            LineSeg2::try_new(
                Point2::new(Real::from(start.0), Real::from(start.1)),
                Point2::new(Real::from(end.0), Real::from(end.1)),
            )
            .unwrap()
        };

        let diagonal = line((0, 0), (4, 4));
        let separated = line((0, 3), (1, 4));
        let crossing = line((0, 4), (4, 0));
        assert_eq!(
            certified_line_segment_support_relation(&diagonal, &separated),
            CertifiedLineSegmentSupportRelation::Separated,
        );
        assert_eq!(
            certified_line_segment_support_relation(&diagonal, &crossing),
            CertifiedLineSegmentSupportRelation::ProperCrossing(RealSign::Positive),
        );
        assert_eq!(
            certified_line_segment_support_relation(&diagonal, &line((1, 1), (5, 5))),
            CertifiedLineSegmentSupportRelation::Unknown,
        );

        let third = Real::new(hyperreal::Rational::fraction(1, 3).unwrap());
        let rational_diagonal = LineSeg2::try_new(
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(third.clone(), third.clone()),
        )
        .unwrap();
        let rational_crossing = LineSeg2::try_new(
            Point2::new(Real::zero(), third.clone()),
            Point2::new(third, Real::zero()),
        )
        .unwrap();
        assert_eq!(
            certified_line_segment_support_relation(&rational_diagonal, &rational_crossing),
            CertifiedLineSegmentSupportRelation::ProperCrossing(RealSign::Positive),
        );
    }

    /// Compare the box-certified dispatch with the ordinary kernel on separation,
    /// crossing, touching and overlap.
    #[test]
    fn certified_aabb_line_kernel_matches_public_fallback() {
        let point = |x, y| Point2::new(Real::from(x), Real::from(y));
        let line = |start, end| Segment2::Line(LineSeg2::try_new(start, end).unwrap());
        let policy = CurveContext::STRICT;

        for (first, second) in [
            (
                line(point(0, 0), point(4, 4)),
                line(point(0, 3), point(1, 4)),
            ),
            (
                line(point(0, 0), point(4, 4)),
                line(point(0, 4), point(4, 0)),
            ),
            (
                line(point(0, 0), point(4, 4)),
                line(point(4, 4), point(6, 2)),
            ),
            (
                line(point(0, 0), point(4, 4)),
                line(point(1, 1), point(5, 5)),
            ),
        ] {
            assert_eq!(
                first.intersect_segment_with_certified_aabb_overlap(&second, &policy),
                first.intersect_segment_with_policy(&second, &policy),
            );
        }
    }

    /// Require a proper crossing proof before comparing fused dyadic point and parameter
    /// construction with ordinary intersection.
    #[test]
    fn fused_proper_crossing_kernel_matches_public_exact_intersection() {
        let point =
            |x: f64, y: f64| Point2::new(Real::try_from(x).unwrap(), Real::try_from(y).unwrap());
        let line = |start, end| LineSeg2::try_new(start, end).unwrap();
        let policy = CurveContext::STRICT;
        for (first, second) in [
            (
                line(point(-7.25, -2.5), point(9.5, 6.75)),
                line(point(-3.0, 8.125), point(8.75, -5.5)),
            ),
            (
                line(point(-100.0, 0.125), point(72.0, 31.5)),
                line(point(-12.25, 68.0), point(18.0, -96.0)),
            ),
        ] {
            assert!(matches!(
                certified_line_segment_support_relation(&first, &second),
                CertifiedLineSegmentSupportRelation::ProperCrossing(_)
            ));
            assert_eq!(
                first.intersect_line_with_certified_exact_dyadic_proper_crossing(&second, &policy),
                first.intersect_line_with_policy(&second, &policy),
            );
        }
    }
}
