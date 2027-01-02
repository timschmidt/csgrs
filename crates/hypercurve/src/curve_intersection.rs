//! Exact curve intersections in the original parameter charts.
//!
//! A prepared pair keeps its dispatch and the certainty used to select it.
//! Reports distinguish paired visits, point preimages with a continuous
//! factor, shared arcs with parameter maps and incomplete span pairs.
//! Splitting requires complete evidence. A refused allocation or exhausted
//! budget withholds publication so the same inputs can be retried.

#[path = "curve_line_location.rs"]
mod curve_line_location;
#[path = "curve_point_components.rs"]
mod curve_point_components;
#[path = "curve_rational_location.rs"]
mod curve_rational_location;
#[path = "curve_rational_map_location.rs"]
mod curve_rational_map_location;
#[path = "curve_support_intersection.rs"]
mod curve_support_intersection;
#[path = "polynomial_curve_pair.rs"]
mod polynomial_curve_pair;
#[path = "polynomial_curve_rational.rs"]
mod polynomial_curve_rational;
#[path = "polynomial_curve_section.rs"]
mod polynomial_curve_section;

use once_cell::sync::OnceCell;
use std::borrow::Cow;

use hyperreal::Real;

use crate::classify::compare_reals;
use crate::intersect::{circle_relation_from_supports, oriented_param_range_overlap};
use crate::policy::{
    CurveCertainty, decided_after_work, resolve_certified_operation, resolve_certified_value,
};
use crate::rational_bezier::RationalQuadraticCircle2;
use crate::rational_bezier_general::{
    CircularPointParameters, RationalBezierIntersectionContext,
    RationalBezierOverlapParameterCorrespondence2,
};
use crate::{
    ArcArcIntersection, BezierParameter2, BezierParameterRange2, CircleCircleRelation,
    CircularArc2, Classification, Curve2, CurveContext, CurveError, CurveFamily2, CurveGeometry2,
    CurveOperation2, CurveOutcome, CurveParameter2, CurveParameterRange2, CurvePoint2, CurveResult,
    CurveSpanRange2, ExactCurveError, ExactCurveResult, LineArcIntersection,
    LineArcIntersectionPoint, LineArcOrder, LineLineIntersection, ParamRange, Point2,
    RationalBezier2, RationalBezierIntersectionContacts2, UncertaintyReason,
};

/// Exact location in a curve's retained span chart.
///
/// The local parameter keeps its selected-root or geometric authority. The
/// span chart maps it into the authored curve parameter only when requested.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveLocation2 {
    /// Index of the promoted span in the authored curve.
    span_index: usize,
    /// Oriented chart retained by this source span.
    span_range: CurveSpanRange2,
    /// Exact local parameter with its selection evidence.
    local_parameter: CurveParameter2,
}

/// Every exact preimage of one point on a curve.
#[derive(Clone, Debug, PartialEq)]
pub enum CurvePointLocations2 {
    /// The curve is constant at the point, so every parameter maps to it.
    EntireCurve,
    /// The complete ordered set of distinct parameter locations. A point
    /// visited more than once keeps one location per visit; a continuous
    /// spline seam is reported once.
    Locations(
        /// Discrete visits in parameter order with continuous seams deduplicated.
        Vec<CurveLocation2>,
    ),
    /// Complete preimages containing proper continuous components. Components
    /// retain source span charts and endpoint inclusion; adjacent charts need
    /// not be merged. Isolated visits remain explicit `Single` components.
    Components(
        /// Isolated cuts and interval components in the original span charts.
        Vec<CurveLocationComponent2>,
    ),
}

/// One connected parameter component in an original source span chart.
///
/// Open interval ends preserve original denominator exclusions. Different
/// one-sided source charts at a discontinuous knot remain distinct.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveLocationComponent2 {
    /// Index of the promoted span in the authored curve.
    span_index: usize,
    /// Oriented chart retained by this source span.
    span_range: CurveSpanRange2,
    /// Local closure of the component in traversal order.
    parameters: CurveParameterSet2,
    /// Membership of the first and last local bounds, respectively.
    endpoint_inclusion: [bool; 2],
}

/// One exact top-level curve contact with parameters on both operands.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveIntersectionContact2 {
    /// Where the first curve visits the common point.
    first: CurveLocation2,
    /// Paired visit on the second curve, including its local chart.
    second: CurveLocation2,
    /// Shared image retained independently of parameter materialization.
    point: CurvePoint2,
    /// True only when the available evidence proves a crossing. False also covers
    /// contacts without a transversality proof.
    certified_transverse: bool,
    /// Sign of the first traversal tangent crossed with the second when
    /// certified. Absence leaves the sign unknown.
    tangent_cross_sign: Option<hyperreal::RealSign>,
}

/// One connected closed set of parameters on a retained support chart.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveParameterSet2 {
    /// One exact parameter, retaining its selected-root or geometric authority.
    Single(
        /// The selected cut on this support.
        CurveParameter2,
    ),
    /// Every parameter in one nondegenerate closed range.
    Range(
        /// Closure in the support's local traversal order.
        CurveParameterRange2,
    ),
}

impl CurveParameterSet2 {
    /// Yield the single cut once or both bounds in stored order for splitting the
    /// source span.
    pub(crate) fn boundaries(&self) -> impl Iterator<Item = &CurveParameter2> {
        let (start, end) = match self {
            Self::Single(parameter) => (parameter, None),
            Self::Range(range) => (range.start(), Some(range.end())),
        };
        std::iter::once(start).chain(end)
    }
}

/// A complete Cartesian parameter component whose image is one exact point.
///
/// At least one operand contributes a range. This evidence distinguishes a
/// collapsed trace from an isolated contact or a positive-length image overlap.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveIntersectionParameterComponent2 {
    /// Promoted span contributing the first parameter set.
    first_span_index: usize,
    /// Promoted span contributing the second parameter set.
    second_span_index: usize,
    /// Every first coordinate of the Cartesian preimage on this span pair.
    first_parameters: CurveParameterSet2,
    /// Every second coordinate paired with each first coordinate.
    second_parameters: CurveParameterSet2,
    /// Common point of all pairs, including any constant spans.
    point: CurvePoint2,
}

impl CurveIntersectionParameterComponent2 {
    /// Returns the retained span index on the first curve.
    pub const fn first_span_index(&self) -> usize {
        self.first_span_index
    }

    /// Returns the retained span index on the second curve.
    pub const fn second_span_index(&self) -> usize {
        self.second_span_index
    }

    /// Returns the complete local parameter set on the first span.
    pub const fn first_parameters(&self) -> &CurveParameterSet2 {
        &self.first_parameters
    }

    /// Returns the complete local parameter set on the second span.
    pub const fn second_parameters(&self) -> &CurveParameterSet2 {
        &self.second_parameters
    }

    /// Returns the exact point shared by every pair in this component.
    pub const fn point(&self) -> &CurvePoint2 {
        &self.point
    }
}

/// Relative parameter orientation of a certified shared curve image.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveOverlapOrientation2 {
    /// Both parameter domains traverse the shared image in the same direction.
    Same,
    /// The second parameter domain traverses the shared image in reverse.
    Reversed,
}

/// Certified positive-length overlap between two retained curve spans.
///
/// The oriented ranges bound the overlap closure. Endpoint inclusion remains
/// explicit because a strict exact branch predicate can select an open end.
#[derive(Clone, Debug)]
pub struct CurveIntersectionOverlap2 {
    /// Zero-based span in the first operand.
    pub(crate) first_span_index: usize,
    /// Zero-based span in the second operand.
    pub(crate) second_span_index: usize,
    /// Local closure in first-span traversal order.
    pub(crate) first_range: CurveParameterRange2,
    /// Local closure with endpoints paired to those of the first range.
    pub(crate) second_range: CurveParameterRange2,
    /// Whether the two operand traversals agree on the common arc.
    pub(crate) orientation: CurveOverlapOrientation2,
    /// Membership of the paired start and end, in that order.
    pub(crate) endpoint_inclusion: [bool; 2],
    /// Original map used for lookup and further restriction.
    pub(crate) parameter_correspondence: CurveOverlapCorrespondence2,
}

carrier_traits!(CurveIntersectionOverlap2 {
    first_span_index,
    second_span_index,
    first_range,
    second_range,
    orientation,
    endpoint_inclusion,
    parameter_correspondence,
});

/// The complete support correspondence retains its original chart intervals.
/// Clipping an overlap changes its active domain, never the map's basis.
#[derive(Clone, Debug)]
pub(crate) struct RationalCurveOverlap2 {
    /// Native transport for the entire certified component.
    source: RationalBezierOverlapParameterCorrespondence2,
    /// First chart interval against which the map was derived.
    first_range: BezierParameterRange2,
    /// Corresponding second chart interval before any restriction.
    second_range: BezierParameterRange2,
}

impl RationalCurveOverlap2 {
    /// Bind the native correspondence to the ranges that define its coordinates.
    fn new(
        source: RationalBezierOverlapParameterCorrespondence2,
        overlap: &crate::RationalBezierIntersectionOverlap2,
    ) -> Self {
        Self {
            source,
            first_range: overlap.first_range().clone(),
            second_range: overlap.second_range().clone(),
        }
    }

    /// Intersect both active ranges through the original map. Return no ranges
    /// when no positive span survives and propagate undecided comparisons.
    pub(crate) fn clipped_ranges(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        self.source
            .clipped_ranges(&self.first_range, &self.second_range, first, second, policy)
    }
}

/// Circle overlap transport shared by open-curve and region operations.
/// Each case retains the kernel's original parameter and selected-field authority.
#[derive(Clone, Debug)]
pub(crate) enum CurveCircleOverlap2 {
    /// Both operands use selected circle halves.
    Pair(
        /// Common arc and the two angular frames.
        crate::bezier_offset::BezierAlgebraicCuspSemicirclePairOverlap2,
    ),
    /// A rational or analytic chart traces the circle.
    Mapped(
        /// Monotone visit with its ordinary source parameter.
        crate::bezier_offset::BezierAlgebraicCuspSemicircleMappedOverlap2,
    ),
    /// The companion parameter depends on a selected base root.
    Selected(
        /// Rational overlap preserving that joint selection.
        crate::bezier_offset::BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2,
    ),
}

impl CurveCircleOverlap2 {
    /// Observe the retained correspondence before a range or identity
    /// shortcut can discard the map and return only its scalar endpoints.
    fn consume_policy(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        match self {
            Self::Pair(source) => source.consume_policy(policy),
            Self::Mapped(source) => source.consume_policy(policy),
            Self::Selected(source) => source.consume_policy(policy),
        }
    }

    /// Compare increasing local directions independently of operand order.
    pub(crate) fn orientation(&self) -> CurveOverlapOrientation2 {
        match self {
            Self::Pair(source) => source.orientation(),
            Self::Mapped(source) => source.orientation(),
            Self::Selected(source) => source.orientation(),
        }
    }

    /// Recover the two native domains in their own chart conventions. Consult the
    /// orientation when pairing their boundaries.
    pub(crate) fn parameter_ranges(&self) -> (CurveParameterRange2, CurveParameterRange2) {
        match self {
            Self::Pair(source) => source.parameter_ranges(),
            Self::Mapped(source) => source.parameter_ranges(),
            Self::Selected(source) => source.parameter_ranges(),
        }
    }

    /// Transport an admitted cut forward from the first carrier or back from the
    /// second. The input must use the matching parameter family. A missing image
    /// and an undecided predicate are distinct outcomes.
    fn map_parameter(
        &self,
        parameter: &CurveParameter2,
        forward: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        match self {
            Self::Pair(source) => {
                decided!(source.consume_policy(policy)?, Ok);
                let parameter = parameter
                    .as_algebraic_cusp()
                    .ok_or(CurveError::InvalidCurveParameter)?;
                Ok(Classification::Decided(Some(
                    CurveParameter2::from_algebraic_cusp(source.map_parameter(parameter, forward)),
                )))
            }
            Self::Mapped(source) => source.map_parameter(parameter, forward, policy),
            Self::Selected(source) => source.map_parameter(parameter, forward, policy),
        }
    }

    /// Clip the common arc by both active domains, preserving corresponding
    /// endpoint pairs. Return no span for disjoint or singleton intersections.
    pub(crate) fn clipped_ranges(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        decided!(self.consume_policy(policy)?, Ok);
        // Both ranges pair corresponding endpoints; independently sorting the
        // second range would erase the map's orientation.
        let (first_overlap, second_overlap) = self.parameter_ranges();
        crate::bezier_split::clip_corresponding_parameter_ranges(
            &first_overlap,
            &second_overlap,
            first,
            second,
            policy,
            |parameter| self.map_parameter(parameter, true, policy),
            |parameter| self.map_parameter(parameter, false, policy),
        )
    }

    /// Replays the closed-set contact when `clipped_ranges` found no positive
    /// span. A monotone component can then meet the active domains only at an
    /// endpoint of the first clipped interval. Forward transport preserves the
    /// original selected parameters without constructing inverse cuts.
    pub(crate) fn singleton_contact(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<[CurveParameter2; 2]>>> {
        decided!(self.consume_policy(policy)?, Ok);
        use crate::bezier_split::CurveParameterDomain2;
        let (first_overlap, second_overlap) = self.parameter_ranges();
        for parameter in [
            first.start(),
            first.end(),
            first_overlap.start(),
            first_overlap.end(),
        ] {
            let contains = |range, parameter| {
                CurveParameterDomain2::new(range, None).contains_finite_parameter(parameter, policy)
            };
            let mut admitted = true;
            for range in [&first_overlap, first] {
                match contains(range, parameter)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        admitted = false;
                        break;
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if !admitted {
                continue;
            }
            let mapped = match self.map_parameter(parameter, true, policy)? {
                Classification::Decided(Some(mapped)) => mapped,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            for range in [&second_overlap, second] {
                match contains(range, &mapped)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        admitted = false;
                        break;
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if admitted {
                return Ok(Classification::Decided(Some([parameter.clone(), mapped])));
            }
        }
        Ok(Classification::Decided(None))
    }
}

/// Exact transport retained by a shared-image component. Each variant owns
/// the support evidence required to restrict the correspondence again.
#[derive(Clone, Debug)]
pub(crate) enum CurveOverlapCorrespondence2 {
    /// Transport within a rational overlap cell.
    Rational {
        /// Native map and its original basis intervals.
        source: RationalCurveOverlap2,
        /// True when the public first span uses the second native chart.
        swapped: bool,
    },
    /// Follow a component of the joint parameter equations.
    ParameterComponent {
        /// Selected component and its parameter transport.
        source: crate::bezier_offset::BezierParameterComponentOverlap2,
        /// True when operand order reverses the solver's axes.
        swapped: bool,
    },
    /// Relate coincident charts on a selected circle.
    Circle {
        /// Angular or companion chart owning the monotone visit.
        source: CurveCircleOverlap2,
        /// True when the native map starts on the public second operand.
        swapped: bool,
    },
    /// Relate a selected chord to a rational span on its line.
    ChordRational {
        /// Line incidence and source chart for this cell.
        source: triomphe::Arc<crate::bezier_offset::BezierAlgebraicChordRationalOverlap2>,
        /// True for transport from chord to rational span in public forward
        /// order.
        chord_first: bool,
    },
    /// Relate two selected polynomial branches.
    PolynomialPair(
        /// Shared branch correspondence for restriction and inversion.
        triomphe::Arc<polynomial_curve_pair::PolynomialPairCorrespondence2>,
    ),
    /// Relate a selected polynomial branch and a line segment.
    PolynomialChord(
        /// Section map including the chord coordinate.
        triomphe::Arc<polynomial_curve_section::PolynomialChordCorrespondence2>,
    ),
    /// Relate a selected polynomial branch and a rational chart.
    PolynomialRational(
        /// Source correspondence retaining the branch selection.
        triomphe::Arc<polynomial_curve_rational::PolynomialRationalCorrespondence2>,
    ),
    /// Transport between two collinear directed chords.
    Chords {
        /// First line segment with its selected endpoints.
        first: crate::BezierAlgebraicChord2,
        /// Second line segment with its selected endpoints.
        second: crate::BezierAlgebraicChord2,
        /// First interval defining the common segment.
        first_range: CurveParameterRange2,
        /// Second interval corresponding to the first.
        second_range: CurveParameterRange2,
    },
}

impl CurveOverlapCorrespondence2 {
    /// Allocate the immutable evidence for one overlap. A refused owner
    /// or cancellation during allocation blocks the operation on the
    /// ordered pair before this map can enter an intersection report.
    fn share_source<T>(
        source: T,
        operation: CurveOperation2,
        [first, second]: [CurveFamily2; 2],
    ) -> ExactCurveResult<triomphe::Arc<T>> {
        let blocked = |reason| ExactCurveError::blocked_pair(operation, first, second, reason);
        let source = crate::storage::share(source)
            .map_err(|_| blocked(UncertaintyReason::StorageUnavailable))?;
        match decided_after_work(source) {
            Classification::Decided(source) => Ok(source),
            Classification::Uncertain(reason) => Err(blocked(reason)),
        }
    }

    /// Share the exact source chart and selected chord interval for replay
    /// in either direction. Attribute any refusal to the caller's operation.
    pub(crate) fn chord_rational(
        source: crate::bezier_offset::BezierAlgebraicChordRationalOverlap2,
        chord_first: bool,
        operation: CurveOperation2,
        families: [CurveFamily2; 2],
    ) -> ExactCurveResult<Self> {
        Ok(Self::ChordRational {
            source: Self::share_source(source, operation, families)?,
            chord_first,
        })
    }

    /// Transports one exact parameter through the retained correspondence.
    /// Both curve intersection and family selection use this same authority.
    pub(crate) fn map_parameter(
        &self,
        parameter: &CurveParameter2,
        forward: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        match self {
            Self::Rational { source, swapped } => {
                if forward != *swapped {
                    source.source.map_first_to_second_region_parameter(
                        parameter,
                        &source.first_range,
                        &source.second_range,
                        policy,
                    )
                } else {
                    source.source.map_second_to_first_region_parameter(
                        parameter,
                        &source.first_range,
                        &source.second_range,
                        policy,
                    )
                }
            }
            Self::ParameterComponent { source, swapped } => source.map_curve_parameter(
                if forward != *swapped {
                    hypersolve::CurveResultantParameter::First
                } else {
                    hypersolve::CurveResultantParameter::Second
                },
                parameter,
                policy,
            ),
            Self::Circle { source, swapped } => {
                source.map_parameter(parameter, forward != *swapped, policy)
            }
            Self::ChordRational {
                source,
                chord_first,
            } => {
                if forward == *chord_first {
                    source.source_parameter_at_chord_parameter(
                        parameter
                            .as_algebraic_chord()
                            .ok_or(CurveError::InvalidCurveParameter)?,
                        policy,
                    )
                } else {
                    Ok(source
                        .chord_parameter_at_source_parameter(parameter, policy)?
                        .map(|parameter| parameter.map(CurveParameter2::from_algebraic_chord)))
                }
            }
            Self::Chords { first, second, .. } => {
                let target = if forward { second } else { first };
                let parameter = parameter
                    .as_algebraic_chord()
                    .ok_or(CurveError::InvalidCurveParameter)?;
                target
                    .parameter_at_certified_support_point(parameter.point().clone(), policy)
                    .map(|parameter| {
                        Classification::Decided(Some(CurveParameter2::from_algebraic_chord(
                            parameter,
                        )))
                    })
            }
            Self::PolynomialPair(source) => source.map_parameter(parameter, forward, policy),
            Self::PolynomialChord(source) => source.map_parameter(parameter, forward, policy),
            Self::PolynomialRational(source) => source.map_parameter(parameter, forward, policy),
        }
    }

    /// The caller has certified a common support and this affine parameter map.
    pub(crate) fn affine(first: &ParamRange, second: &ParamRange) -> Self {
        Self::Rational {
            source: RationalCurveOverlap2 {
                source: RationalBezierOverlapParameterCorrespondence2::RangeProjective {
                    second_to_first_scale: Real::one(),
                    reversed: false,
                },
                first_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(first.start().clone()),
                    BezierParameter2::Exact(first.end().clone()),
                ),
                second_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(second.start().clone()),
                    BezierParameter2::Exact(second.end().clone()),
                ),
            },
            swapped: false,
        }
    }

    /// Retains transport for a component already certified by a native kernel.
    /// Preserve a failed chart construction before storing the map.
    pub(crate) fn for_rational_ranges(
        first: &RationalBezier2,
        second: &RationalBezier2,
        first_range: &BezierParameterRange2,
        second_range: &BezierParameterRange2,
        orientation: CurveOverlapOrientation2,
        policy: &CurveContext,
    ) -> Classification<Self> {
        let overlap = crate::RationalBezierIntersectionOverlap2::from_certified_parameters(
            first_range.start().clone(),
            first_range.end().clone(),
            second_range.start().clone(),
            second_range.end().clone(),
            orientation,
            [true, true],
        );
        RationalBezierOverlapParameterCorrespondence2::for_overlap(first, second, &overlap, policy)
            .map(|map| Self::rational(map, &overlap))
    }

    /// Keep the native operand order and both original rational chart ranges.
    pub(crate) fn rational(
        source: RationalBezierOverlapParameterCorrespondence2,
        overlap: &crate::RationalBezierIntersectionOverlap2,
    ) -> Self {
        Self::Rational {
            source: RationalCurveOverlap2::new(source, overlap),
            swapped: false,
        }
    }

    /// Clip both active domains in the map's own operand order and restore the
    /// caller's order. Propagate any unresolved endpoint transport.
    pub(crate) fn clipped_ranges(
        &self,
        first_range: &CurveParameterRange2,
        second_range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        let swapped = match self {
            Self::Rational { swapped, .. }
            | Self::Circle { swapped, .. }
            | Self::ParameterComponent { swapped, .. } => *swapped,
            _ => false,
        };
        let (first_range, second_range) = if swapped {
            (second_range, first_range)
        } else {
            (first_range, second_range)
        };
        let ranges = match self {
            Self::Rational { source, .. } => {
                source.clipped_ranges(first_range, second_range, policy)
            }
            Self::ParameterComponent { source, .. } => {
                source.clipped_ranges(first_range, second_range, policy)
            }
            Self::Circle { source, .. } => source.clipped_ranges(first_range, second_range, policy),
            Self::ChordRational {
                source,
                chord_first,
            } => {
                let (chord_range, source_range) = if *chord_first {
                    (first_range, second_range)
                } else {
                    (second_range, first_range)
                };
                Ok(source
                    .clipped_ranges(chord_range, source_range, policy)?
                    .map(|ranges| {
                        ranges.map(|(chord, source)| {
                            if *chord_first {
                                (chord, source)
                            } else {
                                (source, chord)
                            }
                        })
                    }))
            }
            Self::Chords {
                first,
                second,
                first_range: first_overlap,
                second_range: second_overlap,
            } => {
                let map = |parameter: &CurveParameter2, chord: &crate::BezierAlgebraicChord2| {
                    let parameter = parameter
                        .as_algebraic_chord()
                        .ok_or(CurveError::InvalidCurveParameter)?;
                    chord
                        .parameter_at_certified_support_point(parameter.point().clone(), policy)
                        .map(|p| {
                            Classification::Decided(Some(CurveParameter2::from_algebraic_chord(p)))
                        })
                };
                crate::bezier_split::clip_corresponding_parameter_ranges(
                    first_overlap,
                    second_overlap,
                    first_range,
                    second_range,
                    policy,
                    |p| map(p, second),
                    |p| map(p, first),
                )
            }
            Self::PolynomialPair(source) => {
                source.clipped_ranges(first_range, second_range, policy)
            }
            Self::PolynomialChord(source) => {
                source.clipped_ranges(first_range, second_range, policy)
            }
            Self::PolynomialRational(source) => {
                source.clipped_ranges(first_range, second_range, policy)
            }
        }?;
        Ok(ranges.map(|ranges| {
            ranges.map(|(first, second)| {
                if swapped {
                    (second, first)
                } else {
                    (first, second)
                }
            })
        }))
    }
}

impl PartialEq for CurveIntersectionOverlap2 {
    /// Compare indices, oriented ranges, relative traversal and endpoint
    /// membership. This compares the reported component descriptors without
    /// testing the maps on interior parameters.
    fn eq(&self, other: &Self) -> bool {
        self.first_span_index == other.first_span_index
            && self.second_span_index == other.second_span_index
            && self.first_range == other.first_range
            && self.second_range == other.second_range
            && self.orientation == other.orientation
            && self.endpoint_inclusion == other.endpoint_inclusion
    }
}

/// Complete unpaired parameter projections for a curve intersection query.
///
/// Each root retains its exact scalar or algebraic authority in the original
/// operand chart. Projection alone does not prove incidence: replay must pair
/// roots, reject excluded poles and select the intended geometric branches.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CurveIntersectionCandidates2<Parameters = Vec<BezierParameter2>> {
    /// At least one projection has no root in the queried parameter domains.
    NoIntersection,
    /// Both projections contain every possible isolated contact parameter.
    Candidates {
        /// Ordered represented or algebraically isolated first-operand parameters.
        first_parameters: Parameters,
        /// Ordered represented or algebraically isolated second-operand parameters.
        second_parameters: Parameters,
    },
    /// Elimination requires shared-component or other degenerate replay.
    DegenerateResultant,
}

impl CurveIntersectionCandidates2 {
    /// Store both lists at their final lengths for a prepared pair. A
    /// vector can have spare capacity after clipping. Boxing it may need
    /// an infallible shrink, so allocate each fixed slice fallibly and
    /// discard the first if the second is refused.
    pub(crate) fn into_fixed_projections(
        self,
    ) -> Classification<CurveIntersectionCandidates2<triomphe::Arc<[BezierParameter2]>>> {
        decided!(decided_after_work(()));
        let projections = match self {
            Self::NoIntersection => CurveIntersectionCandidates2::NoIntersection,
            Self::DegenerateResultant => CurveIntersectionCandidates2::DegenerateResultant,
            Self::Candidates {
                first_parameters,
                second_parameters,
            } => CurveIntersectionCandidates2::Candidates {
                first_parameters: decided!(crate::storage::share_slice(first_parameters)),
                second_parameters: decided!(crate::storage::share_slice(second_parameters)),
            },
        };
        decided_after_work(projections)
    }
}

impl<Parameters> CurveIntersectionCandidates2<Parameters> {
    /// Exchange the two completed projection lists when the operands are reversed.
    pub(crate) fn swapped(mut self) -> Self {
        if let Self::Candidates {
            first_parameters,
            second_parameters,
        } = &mut self
        {
            std::mem::swap(first_parameters, second_parameters);
        }
        self
    }
}

/// Reason one promoted span pair did not produce complete contact topology.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CurveIntersectionPairBlockerKind2 {
    /// A required predicate remained undecided under the active policy.
    Uncertain(
        /// Decision, capability or resource that stopped this pair.
        UncertaintyReason,
    ),
    /// Candidate replay retained some contacts but not a complete pairing.
    IncompleteReplay,
    /// Elimination found a shared algebraic component requiring overlap ownership.
    SharedComponent,
}

impl CurveIntersectionPairBlockerKind2 {
    /// Project a span-pair failure into a classification that cannot carry the
    /// full pair evidence. An unresolved shared component requires boundary
    /// ownership, while incomplete candidate replay requires a predicate decision.
    pub const fn uncertainty_reason(&self) -> UncertaintyReason {
        match self {
            Self::Uncertain(reason) => *reason,
            Self::IncompleteReplay => UncertaintyReason::Predicate,
            Self::SharedComponent => UncertaintyReason::Boundary,
        }
    }
}

/// Blocker for one pair of promoted spans.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CurveIntersectionPairBlocker2 {
    /// Span in the first operand that contributed the incomplete pair.
    first_span_index: usize,
    /// Corresponding span in the second operand.
    second_span_index: usize,
    /// Retained reason the pair could not publish complete evidence.
    kind: CurveIntersectionPairBlockerKind2,
}

/// Evidence for the ordered pair, shared by all clones of the report.
/// Check [`Self::is_complete`] before using a missing visit to exclude
/// an intersection. A geometric blocker may coexist with proved visits.
/// Work or storage refusal during publication withholds the whole report.
///
/// Completeness describes coverage under the active predicate policy.
/// A [`crate::provisional`] evaluation can resolve every pair using a
/// terminal approximation. Its [`crate::Provisional`] carries that
/// qualification separately, including across thread transfers.
#[derive(Clone, Debug)]
pub struct CurveIntersectionResult2 {
    /// Shared report including any unresolved span pairs.
    data: triomphe::Arc<CurveIntersectionResultData>,
}

/// Clone-shared exact curve pieces for one complete curve pair.
#[derive(Clone, Debug)]
pub struct CurveIntersectionTopology2 {
    /// Shared report and both sequences of resulting curve pieces.
    data: triomphe::Arc<CurveIntersectionTopologyData>,
}

/// Store both splits with the complete evidence that determined their cuts.
#[derive(Debug)]
struct CurveIntersectionTopologyData {
    /// Report admitted only after checking for unresolved span pairs.
    result: CurveIntersectionResult2,
    /// Pieces of the first operand in traversal order.
    first: Vec<Curve2>,
    /// Pieces of the second operand in traversal order.
    second: Vec<Curve2>,
}

/// Intersection evidence in the original operand order. An empty set of hits
/// proves disjointness only for a complete report. A single strong owner
/// retains the vectors and their spare capacity until its last reader drops.
/// Empty vectors need no separate reference count or backing allocation.
#[derive(Debug)]
struct CurveIntersectionResultData {
    /// Number of promoted span pairs covered by this dispatch.
    span_pair_count: usize,
    /// Isolated visits and any retained overlap endpoint contacts.
    contacts: Vec<CurveIntersectionContact2>,
    /// Positive-length shared images with their parameter maps.
    overlaps: Vec<CurveIntersectionOverlap2>,
    /// Span pairs still missing a complete replay.
    blockers: Vec<CurveIntersectionPairBlocker2>,
    /// Cartesian parameter sets with one point image. Absence is exposed as an
    /// empty slice.
    parameter_components: Option<Vec<CurveIntersectionParameterComponent2>>,
}

/// Intersection dispatch and lazy evidence for two retained curves under one policy.
#[derive(Debug)]
pub(crate) struct CurveIntersectionContext {
    /// Qualification of the decisions that selected the dispatch and its geometric inputs.
    preparation_certainty: CurveCertainty,
    /// Operands, prepared dispatch, and any materialized result.
    data: CurveIntersectionContextData,
}

/// Common support and point computations reused while preparing several span pairs.
///
/// The caller owns the batch and mutates it exclusively. Completed entries
/// remain until drop, with no eviction or independent byte limit. Circular
/// lookups consume the recorded certainty before reuse and bypass the cache
/// in edge preview. A failed later reservation leaves earlier proofs usable.
#[derive(Debug, Default)]
pub(crate) struct CurveIntersectionBatchCache {
    /// Completed relations keyed by both ordered circle centers and squared radii.
    circular_support_relations: Vec<CircularSupportRelationCacheEntry>,
    /// Finite preimages keyed by retained curve data and point storage.
    circular_point_parameters: Vec<CircularPointParameterCacheEntry>,
    /// Lazy whole-unit self-contacts keyed by source parallel and requested policy.
    unit_parallel_self_intersections: Vec<triomphe::Arc<UnitParallelSelfIntersections>>,
}

/// Whole-unit discovery is reusable across finite restrictions, but never
/// supplies their admission proof. The batch owns this lazy, policy-local work.
#[derive(Debug)]
struct UnitParallelSelfIntersections {
    /// Exact parallel whose whole-unit result can be clipped to several retained spans.
    source: crate::BezierParallel2,
    /// All readers use the same predicate policy as the populating operation.
    policy: CurveContext,
    /// Whole-unit contact evidence and the certainty consumed to obtain it.
    result: IntersectionEvidenceCell<crate::BezierParallelPairIntersectionSet2>,
}

/// One policy-local publication slot. A failed work or storage reservation leaves it open.
pub(crate) type IntersectionEvidenceCell<T> = OnceCell<CurveOutcome<ExactCurveResult<T>>>;

/// Serialize cold evaluations and publish a stable outcome with its actual certainty.
/// Readers of a warm approximate outcome record the terminal in their own operation scope.
/// A cold read under a temporary restriction owns its report. Later reads can use the
/// full selected policy even when the restricted pass returned a partial success.
pub(crate) fn intersection_evidence<'a, T: Clone>(
    cell: &'a IntersectionEvidenceCell<T>,
    policy: &CurveContext,
    families: impl Fn() -> [CurveFamily2; 2],
    evaluate: impl FnOnce() -> ExactCurveResult<T>,
) -> ExactCurveResult<Cow<'a, T>> {
    let budget_error = || {
        let [first, second] = families();
        ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            first,
            second,
            UncertaintyReason::BudgetExhausted,
        )
    };
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(budget_error());
    }
    let discover = || {
        let outcome = resolve_certified_value(policy, |_| evaluate());
        if let Err(ExactCurveError::Blocked(blocker)) = &outcome.value
            && blocker.reason().is_resource_failure()
        {
            return Err(ExactCurveError::Blocked(*blocker));
        }
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(budget_error());
        }
        Ok(outcome)
    };
    let outcome = if let Some(warm) = cell.get() {
        warm
    } else if policy.has_bounded_exact_predicate_budget()
        || (policy.selects_approximate_512() && !policy.permits_approximate_512())
        || policy.is_edge_preview()
    {
        return discover()?.value.map(Cow::Owned);
    } else {
        cell.get_or_try_init(discover)?
    };
    if !policy.consume_certainty(outcome.certainty) {
        let [first, second] = families();
        return Err(ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            first,
            second,
            UncertaintyReason::Unsupported,
        ));
    }
    outcome
        .value
        .as_ref()
        .map(Cow::Borrowed)
        .map_err(Clone::clone)
}

impl UnitParallelSelfIntersections {
    /// Reuse whole-unit discoveries under this policy. Refused work can be retried by any reader.
    fn result(&self) -> ExactCurveResult<Cow<'_, crate::BezierParallelPairIntersectionSet2>> {
        let family = CurveFamily2::AnalyticParallel;
        intersection_evidence(
            &self.result,
            &self.policy,
            || [family; 2],
            || {
                curve_support_intersection::decided(
                    self.source.unit_self_intersections(&self.policy),
                    family,
                )
            },
        )
    }
}

/// Relation of two supporting circles, before any finite sweep clips the candidate points.
#[derive(Debug)]
struct CircularSupportRelationCacheEntry {
    /// Center and squared radius of the first support.
    first: RationalQuadraticCircle2,
    /// Center and squared radius of the second support in the original query order.
    second: RationalQuadraticCircle2,
    /// Completed relation and the weakest predicate consumed while classifying the supports.
    relation: CurveOutcome<CircleCircleRelation>,
}

/// Borrowed circle equation shared by certified arcs and retained rational circle charts.
#[derive(Clone, Copy)]
struct CircularSupportRef<'a> {
    /// Center in the plane of both operands.
    center: &'a Point2,
    /// Stored squared radius used directly by the relation predicate.
    radius_squared: &'a Real,
}

/// Finite-chart inverse for a point supplied by the support relation.
#[derive(Debug)]
struct CircularPointParameterCacheEntry {
    /// Rational curve whose local unit parameters were recovered.
    curve: RationalBezier2,
    /// Support point used for the inverse, including its shared scalar storage.
    point: Point2,
    /// Decided finite preimages of this point and the certainty of their endpoint tests.
    parameters: CurveOutcome<triomphe::Arc<[BezierParameter2]>>,
}

/// One chart's inverse images in the order supplied by the support
/// relation. The one or two slots live in the table itself.
#[derive(Debug)]
enum CircularParameterRow {
    /// Visits to the unique tangent point.
    Tangent(
        /// Every finite preimage of the single support point, or its uncertainty.
        CircularPointParameters,
    ),
    /// Visits to each of the two secant points in radical-axis order.
    Secant(
        /// Separate inverse images, including empty sets for points off the chart.
        [CircularPointParameters; 2],
    ),
}

impl CircularParameterRow {
    /// Borrow the completed row without allocating or cloning the visits.
    fn as_slice(&self) -> &[CircularPointParameters] {
        match self {
            Self::Tangent(entry) => std::slice::from_ref(entry),
            Self::Secant(entries) => entries,
        }
    }
}

impl CurveIntersectionBatchCache {
    /// Reuse whole-unit discovery for equal sources and policies.
    /// The entry can outlive its batch through a prepared context. A
    /// refused owner, missing slot or cancellation leaves the key absent.
    fn unit_parallel_self_intersections(
        &mut self,
        source: crate::BezierParallel2,
        policy: &CurveContext,
    ) -> Classification<triomphe::Arc<UnitParallelSelfIntersections>> {
        if let Some(cached) = self
            .unit_parallel_self_intersections
            .iter()
            .find(|cached| cached.source == source && cached.policy == *policy)
        {
            return crate::policy::decided_after_work(cached.clone());
        }
        let Ok(cached) = crate::storage::share(UnitParallelSelfIntersections {
            source,
            policy: *policy,
            result: OnceCell::new(),
        }) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        decided!(crate::storage::reserve_for_append(
            &mut self.unit_parallel_self_intersections,
            1
        ));
        decided!(crate::policy::decided_after_work(()));
        self.unit_parallel_self_intersections.push(cached.clone());
        Classification::Decided(cached)
    }

    /// Classify the ordered supporting circles before sweep clipping. Missing support evidence
    /// yields `None`. A terminal-dependent relation can only answer a terminal-permitting pass.
    /// Reserve the cache slot and recheck cancellation before publishing a
    /// completed relation. Both operand families identify a refused slot.
    fn circular_support_relation(
        &mut self,
        first_curve: &Curve2,
        second_curve: &Curve2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CircleCircleRelation>> {
        let (Some(first), Some(second)) = (
            retained_curve_circular_support(first_curve),
            retained_curve_circular_support(second_curve),
        ) else {
            return Ok(None);
        };
        let check_work = || pair_decision(first_curve, second_curve, Classification::Decided(()));
        if !policy.is_edge_preview()
            && let Some(entry) = self.circular_support_relations.iter().find(|entry| {
                entry.first.center == *first.center
                    && entry.first.radius_squared == *first.radius_squared
                    && entry.second.center == *second.center
                    && entry.second.radius_squared == *second.radius_squared
                    && policy.consume_certainty(entry.relation.certainty)
            })
        {
            check_work()?;
            return Ok(Some(entry.relation.value.clone()));
        }
        let relation = resolve_certified_operation(policy, |policy| {
            circle_relation_from_supports(
                first.center,
                first.radius_squared,
                second.center,
                second.radius_squared,
                policy,
            )
        })
        .map_err(|cause| native_pair_error(first_curve, second_curve, cause))?;
        check_work()?;
        if let CircleCircleRelation::Uncertain { reason } = relation.value
            && reason.is_resource_failure()
        {
            return pair_decision(first_curve, second_curve, Classification::Uncertain(reason));
        }
        if policy.is_edge_preview()
            || matches!(relation.value, CircleCircleRelation::Uncertain { .. })
        {
            return Ok(Some(relation.value));
        }
        pair_decision(
            first_curve,
            second_curve,
            crate::storage::reserve_for_append(&mut self.circular_support_relations, 1),
        )?;
        self.circular_support_relations
            .push(CircularSupportRelationCacheEntry {
                first: RationalQuadraticCircle2 {
                    center: first.center.clone(),
                    radius_squared: first.radius_squared.clone(),
                    tangent_contacts: None,
                },
                second: RationalQuadraticCircle2 {
                    center: second.center.clone(),
                    radius_squared: second.radius_squared.clone(),
                    tangent_contacts: None,
                },
                relation: relation.clone(),
            });
        Ok(Some(relation.value))
    }

    /// Recover finite preimages of a known support point. Cache decided inverses with their
    /// observed certainty. Both the curve data and the point must share the
    /// original storage. Failure to allocate the slice or its cache slot
    /// leaves no entry, so a fresh attempt can repeat the inverse.
    fn circular_point_parameters(
        &mut self,
        curve: &RationalBezier2,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<CircularPointParameters> {
        if !policy.is_edge_preview()
            && let Some(entry) = self.circular_point_parameters.iter().find(|entry| {
                entry.curve.shares_retained_data(curve)
                    && entry.point.shares_storage(point)
                    && policy.consume_certainty(entry.parameters.certainty)
            })
        {
            return Ok(crate::policy::classification_after_work(
                Classification::Decided(entry.parameters.value.clone()),
            ));
        }
        let outcome = resolve_certified_operation(policy, |p| {
            curve.retained_circle_point_parameters(point, p)
        })?;
        let visits = decided!(crate::policy::classification_after_work(outcome.value), Ok);
        let values = decided!(crate::storage::share_slice(visits), Ok);
        if !policy.is_edge_preview() {
            decided!(
                crate::storage::reserve_for_append(&mut self.circular_point_parameters, 1),
                Ok
            );
            decided!(crate::policy::decided_after_work(()), Ok);
            self.circular_point_parameters
                .push(CircularPointParameterCacheEntry {
                    curve: curve.clone(),
                    point: point.clone(),
                    parameters: CurveOutcome::new(values.clone(), outcome.certainty),
                });
        }
        Ok(Classification::Decided(values))
    }

    /// Build one row per chart only for isolated support points. Ordinary
    /// geometric uncertainty belongs to the point that needs it. A resource
    /// refusal aborts the table even if bounds could later skip that point.
    /// Suppress the terminal here. A pair may exclude the point using
    /// the other chart, or retry just its unresolved inverse locally.
    fn circular_parameter_table(
        &mut self,
        curves: &[RationalBezier2],
        relation: &CircleCircleRelation,
        policy: &CurveContext,
    ) -> CurveResult<Option<Vec<CircularParameterRow>>> {
        let (first, second) = match relation {
            CircleCircleRelation::Tangent { point } => (point, None),
            CircleCircleRelation::Secant {
                first_point,
                second_point,
            } => (first_point, Some(second_point)),
            CircleCircleRelation::Uncertain { reason } if reason.is_resource_failure() => {
                return Err(CurveError::Blocked { reason: *reason });
            }
            CircleCircleRelation::Coincident
            | CircleCircleRelation::Disjoint
            | CircleCircleRelation::Uncertain { .. } => return Ok(None),
        };
        let strict = policy.strict_counterpart();
        let mut table = crate::policy::require_projection(crate::storage::workspace(curves.len()))?;
        for curve in curves {
            let mut visit = |point| {
                let result = self.circular_point_parameters(curve, point, &strict)?;
                match result {
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        Err(CurveError::Blocked { reason })
                    }
                    _ => Ok(result),
                }
            };
            let first = visit(first)?;
            table.push(match second {
                None => CircularParameterRow::Tangent(first),
                Some(point) => CircularParameterRow::Secant([first, visit(point)?]),
            });
        }
        Ok(Some(table))
    }
}

/// Borrow circle data only when the native endpoint incidences or rational conic were certified.
fn retained_curve_circular_support(curve: &Curve2) -> Option<CircularSupportRef<'_>> {
    match curve.geometry() {
        Some(CurveGeometry2::CircularArc(curve))
            if curve.endpoints_on_stored_circle_are_certified() =>
        {
            Some(CircularSupportRef {
                center: curve.center(),
                radius_squared: curve.radius_squared_ref(),
            })
        }
        Some(CurveGeometry2::RationalQuadraticBezier(curve)) => curve
            .retained_circular_conic()
            .map(|support| CircularSupportRef {
                center: &support.center,
                radius_squared: &support.radius_squared,
            }),
        Some(CurveGeometry2::RationalBezier(curve)) => {
            curve
                .retained_circular_conic()
                .map(|support| CircularSupportRef {
                    center: &support.center,
                    radius_squared: &support.radius_squared,
                })
        }
        _ => None,
    }
}

/// Stored inputs and dispatch for replay in the same operand order.
#[derive(Debug)]
struct CurveIntersectionContextData {
    /// Original first operand, including its selected parameter domain.
    first: Curve2,
    /// Original second operand, used to attribute preimages and failures.
    second: Curve2,
    /// Predicate policy under which the pair was prepared.
    policy: CurveContext,
    /// Number of span pairs represented by this dispatch.
    span_pair_count: usize,
    /// Prepared support evidence or specialized pair evaluator.
    dispatch: CurveIntersectionDispatch,
    /// Evidence for this prepared pair, with its policy-local certainty receipt.
    result: IntersectionEvidenceCell<CurveIntersectionResult2>,
}

/// Work retained after preparing a pair under one predicate policy. Native
/// relations still need conversion into the operands' exact span charts.
#[derive(Debug)]
enum CurveIntersectionDispatch {
    /// Compute off-diagonal visits on a single support.
    SupportSelf(
        /// Optional shared unit-domain discovery for a parallel.
        Option<triomphe::Arc<UnitParallelSelfIntersections>>,
    ),
    /// Reuse an already assembled support report.
    SupportEvidence(
        /// Contacts, components, overlaps and any unresolved pairs.
        CurveIntersectionResult2,
    ),
    /// Evaluate promoted spans in Cartesian order.
    RationalPairs(
        /// First-span-major table including blocked entries.
        Vec<PreparedRationalPair>,
    ),
    /// Convert a native line relation to local cuts or an affine overlap.
    NativeLine(
        /// Relation of directed segments in caller order.
        LineLineIntersection,
    ),
    /// Replay line and arc hits in the original operand order.
    NativeLineArc {
        /// Record which operand supplied the affine line.
        order: LineArcOrder,
        /// Oriented sweep used to select spans for each contact.
        arc: CircularArc2,
        /// Native hit parameters or the reason the relation was undecided.
        relation: LineArcIntersection,
    },
    /// Recover every paired span visit to isolated circle intersections.
    NativeArcPoints {
        /// First oriented sweep used to locate the visits.
        first_arc: CircularArc2,
        /// Second oriented sweep used to locate the visits.
        second_arc: CircularArc2,
        /// Points admitted by both sweeps. An empty list proves disjoint arcs.
        points: Vec<Point2>,
    },
    /// Resolve overlap and endpoint ownership on a common supporting circle.
    NativeCoincidentArcs {
        /// First retained sweep on that circle.
        first_arc: CircularArc2,
        /// Second retained sweep, possibly traversed in reverse.
        second_arc: CircularArc2,
    },
}

/// Native circle result before lifting any contact into the original rational
/// charts. An unavailable solve declines this dispatch.
enum NativeArcIntersectionDispatch {
    /// The finite sweeps have at most two isolated intersections.
    Points {
        /// First sweep used for candidate admission.
        first_arc: CircularArc2,
        /// Second sweep used for candidate admission.
        second_arc: CircularArc2,
        /// Accepted points in support construction order, possibly empty.
        points: Vec<Point2>,
    },
    /// A common circle requires a separate finite overlap solve.
    Coincident {
        /// First oriented operand on the common circle.
        first_arc: CircularArc2,
        /// Second oriented operand on the common circle.
        second_arc: CircularArc2,
    },
}

/// One cell of the retained Cartesian table, indexed in first-span-major order.
#[derive(Debug)]
enum PreparedRationalPair {
    /// Two promoted spans with reusable exact candidate and contact computations.
    Rational(
        /// The span kernel may already have certified the pair disjoint.
        RationalBezierIntersectionContext,
    ),
    /// Positive-length overlap established by a shared injective source chart.
    RetainedLineageOverlap {
        /// Ascending bounds in the first span’s local chart.
        first_range: ParamRange,
        /// Second-span parameters corresponding to the first bounds in order.
        second_range: ParamRange,
        /// Relative traversal of the common image.
        orientation: CurveOverlapOrientation2,
    },
    /// Evidence for an undecided pair retains the indices of both spans.
    Blocked(
        /// The unresolved predicate or representation. Resource failures abort preparation.
        UncertaintyReason,
    ),
}

/// Attach the missing counterpart to a resource refusal. Preserve the
/// precise supports if a nested pair has already identified both.
fn attribute_pair_refusal(error: ExactCurveError, families: [CurveFamily2; 2]) -> ExactCurveError {
    match error {
        ExactCurveError::Blocked(blocker)
            if blocker.reason().is_resource_failure() && blocker.counterpart_family().is_none() =>
        {
            ExactCurveError::blocked_pair(
                blocker.operation(),
                families[0],
                families[1],
                blocker.reason(),
            )
        }
        error => error,
    }
}

/// Preserve validation errors on the governing curve. Attribute resource
/// refusal in the joint predicate to both original operands in call order.
fn native_pair_error(first: &Curve2, second: &Curve2, cause: CurveError) -> ExactCurveError {
    attribute_pair_refusal(
        ExactCurveError::invalid(CurveOperation2::Intersection, first.family(), cause),
        [first.family(), second.family()],
    )
}

/// Attribute a failed count, report owner or evidence reservation to the ordered operands.
fn span_pair_storage_error(families: [CurveFamily2; 2]) -> ExactCurveError {
    ExactCurveError::blocked_pair(
        CurveOperation2::Intersection,
        families[0],
        families[1],
        UncertaintyReason::StorageUnavailable,
    )
}

/// Allocate one known contact or overlap without reserving extra entries.
fn singleton_intersection_entry<T>(
    families: [CurveFamily2; 2],
    entry: T,
) -> ExactCurveResult<Vec<T>> {
    let mut values = Vec::new();
    append_intersection_entries(families, &mut values, [entry])?;
    Ok(values)
}

/// Grow a report before transferring a run of completed entries. Start
/// with exactly the required slots because an isolated hit can be large.
/// Double a full buffer on subsequent growth. The caller supplies an
/// exact count from an owned vector or a fixed array.
fn append_intersection_entries<T>(
    families: [CurveFamily2; 2],
    values: &mut Vec<T>,
    entries: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
) -> ExactCurveResult<()> {
    let entries = entries.into_iter();
    if entries.len() > values.capacity() - values.len() {
        let additional = entries.len().max(values.len());
        if let Classification::Uncertain(reason) =
            crate::storage::reserve(additional, |count| values.try_reserve_exact(count))
        {
            return Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                families[0],
                families[1],
                reason,
            ));
        }
    }
    values.extend(entries);
    Ok(())
}

/// Transfer all four evidence lists to one shared report. Recheck work
/// after creating the owner and before publishing any visits or blockers.
fn publish_intersection(
    families: [CurveFamily2; 2],
    span_pair_count: usize,
    contacts: Vec<CurveIntersectionContact2>,
    overlaps: Vec<CurveIntersectionOverlap2>,
    blockers: Vec<CurveIntersectionPairBlocker2>,
    parameter_components: Vec<CurveIntersectionParameterComponent2>,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let data = crate::storage::share(CurveIntersectionResultData {
        span_pair_count,
        contacts,
        overlaps,
        blockers,
        parameter_components: (!parameter_components.is_empty()).then_some(parameter_components),
    })
    .map_err(|_| span_pair_storage_error(families))?;
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            families[0],
            families[1],
            UncertaintyReason::BudgetExhausted,
        ));
    }
    Ok(CurveIntersectionResult2 { data })
}

/// Publish a fully decided section containing only isolated visits and
/// positive-length overlaps. Empty lists certify disjointness.
fn publish_complete_intersection(
    families: [CurveFamily2; 2],
    span_pair_count: usize,
    contacts: Vec<CurveIntersectionContact2>,
    overlaps: Vec<CurveIntersectionOverlap2>,
) -> ExactCurveResult<CurveIntersectionResult2> {
    publish_intersection(
        families,
        span_pair_count,
        contacts,
        overlaps,
        Vec::new(),
        Vec::new(),
    )
}

/// Counts the Cartesian product without losing high bits on narrow targets.
fn checked_span_pair_count(
    counts: [usize; 2],
    families: [CurveFamily2; 2],
) -> ExactCurveResult<usize> {
    counts[0]
        .checked_mul(counts[1])
        .ok_or_else(|| span_pair_storage_error(families))
}

/// Counts the promoted span pairs recorded by native dispatch, including pairs skipped by its kernel.
fn native_span_pair_count(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<usize> {
    checked_span_pair_count(
        [
            first
                .native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?
                .len(),
            second
                .native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?
                .len(),
        ],
        [first.family(), second.family()],
    )
}

/// Reserve the Cartesian table before solving its first pair. Check
/// work even for a zero factor. Size, storage and cancellation failures
/// retain the two operand families in their original order.
fn reserve_rational_pairs(
    counts: [usize; 2],
    families: [CurveFamily2; 2],
) -> ExactCurveResult<Vec<PreparedRationalPair>> {
    let blocked = |reason| {
        ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            families[0],
            families[1],
            reason,
        )
    };
    crate::storage::proof_slots(crate::policy::poll_work()).map_err(blocked)?;
    let count = checked_span_pair_count(counts, families)?;
    if count == 0 {
        return Ok(Vec::new());
    }
    crate::storage::proof_slots(crate::policy::classification_after_work(
        crate::storage::workspace(count),
    ))
    .map_err(blocked)
}

/// Build the row-major table with retained overlaps and geometric blockers.
/// A resource refusal withholds the table so a retry prepares fresh evidence.
fn prepare_rational_pairs(
    first_curve: &Curve2,
    second_curve: &Curve2,
    first_evaluators: &[RationalBezier2],
    second_evaluators: &[RationalBezier2],
    policy: &CurveContext,
    circle_relation: Option<&CircleCircleRelation>,
    batch_cache: Option<&mut CurveIntersectionBatchCache>,
) -> ExactCurveResult<Vec<PreparedRationalPair>> {
    pair_decision(first_curve, second_curve, Classification::Decided(()))?;
    let first_fragments =
        first_curve.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let second_fragments = second_curve
        .native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let (first_circle_parameters, second_circle_parameters) = match (circle_relation, batch_cache) {
        (Some(relation), Some(cache)) => {
            let mut table = |curves: &[RationalBezier2], family| {
                cache
                    .circular_parameter_table(curves, relation, policy)
                    .map_err(|cause| {
                        attribute_pair_refusal(
                            ExactCurveError::invalid(CurveOperation2::Intersection, family, cause),
                            [first_curve.family(), second_curve.family()],
                        )
                    })
            };
            (
                table(first_evaluators, first_curve.family())?,
                table(second_evaluators, second_curve.family())?,
            )
        }
        _ => (None, None),
    };
    let blocked = |reason: UncertaintyReason| {
        if reason.is_resource_failure() {
            Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                first_curve.family(),
                second_curve.family(),
                reason,
            ))
        } else {
            Ok(PreparedRationalPair::Blocked(reason))
        }
    };
    let shares_injective_lineage = first_curve.shares_certified_parameter_lineage(second_curve);
    let mut pairs = reserve_rational_pairs(
        [first_evaluators.len(), second_evaluators.len()],
        [first_curve.family(), second_curve.family()],
    )?;
    for (first_span_index, first) in first_evaluators.iter().enumerate() {
        for (second_span_index, second) in second_evaluators.iter().enumerate() {
            let retained_overlap = if shares_injective_lineage {
                let (first_start, first_end) = first_fragments[first_span_index].parameter_range();
                let (second_start, second_end) =
                    second_fragments[second_span_index].parameter_range();
                oriented_param_range_overlap(
                    &ParamRange::new(
                        first_curve.lineage_parameter_at(first_start)?,
                        first_curve.lineage_parameter_at(first_end)?,
                    ),
                    &ParamRange::new(
                        second_curve.lineage_parameter_at(second_start)?,
                        second_curve.lineage_parameter_at(second_end)?,
                    ),
                    policy,
                )
            } else {
                Classification::Decided(None)
            };
            let retained_overlap = match retained_overlap {
                Classification::Decided(overlap) => overlap,
                Classification::Uncertain(reason) => {
                    pairs.push(blocked(reason)?);
                    continue;
                }
            };
            if let Some(overlap) = retained_overlap {
                pairs.push(PreparedRationalPair::RetainedLineageOverlap {
                    first_range: overlap.first,
                    second_range: overlap.second,
                    orientation: if overlap.same_orientation {
                        CurveOverlapOrientation2::Same
                    } else {
                        CurveOverlapOrientation2::Reversed
                    },
                });
                continue;
            }
            let state = match RationalBezierIntersectionContext::try_new_with_circle_relation(
                first,
                second,
                policy,
                circle_relation,
                first_circle_parameters
                    .as_ref()
                    .map(|parameters| parameters[first_span_index].as_slice()),
                second_circle_parameters
                    .as_ref()
                    .map(|parameters| parameters[second_span_index].as_slice()),
            ) {
                Ok(intersection) => PreparedRationalPair::Rational(intersection),
                Err(ExactCurveError::Blocked(blocker)) => blocked(blocker.reason())?,
                Err(ExactCurveError::Invalid { cause, .. }) => {
                    return Err(ExactCurveError::invalid(
                        CurveOperation2::Intersection,
                        first_curve.family(),
                        cause,
                    ));
                }
            };
            pairs.push(state);
        }
    }
    pair_decision(first_curve, second_curve, Classification::Decided(pairs))
}

/// Attribute an unresolved pair decision to both operands. Check the
/// shared budget even on a shortcut that used no additional predicates.
pub(crate) fn pair_decision<T>(
    first: &Curve2,
    second: &Curve2,
    result: Classification<T>,
) -> ExactCurveResult<T> {
    match crate::policy::classification_after_work(result) {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            first.family(),
            second.family(),
            reason,
        )),
    }
}

/// Look for a promoted span proved constant under strict predicates. Such a span
/// needs the point-component solver. An ordinary decline permits further
/// dispatch.
fn has_native_point_image_span(curve: &Curve2, policy: &CurveContext) -> ExactCurveResult<bool> {
    let strict = policy.strict_counterpart();
    for fragment in
        curve.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?
    {
        let image =
            crate::policy::optional_specialization(fragment.native_curve().point_image(&strict));
        if ExactCurveError::decided_for(CurveOperation2::Intersection, curve.family(), image)?
            .is_some()
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Try to prove the complete intersection from a singleton common bounding box.
/// Pair every isolated preimage, merging duplicate seam visits. An unavailable
/// finite proof leaves the general solve responsible for the pair.
fn certified_singleton_aabb_intersection(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    pair_decision(first, second, Classification::Decided(()))?;
    let (Some(first_bounds), Some(second_bounds)) = (
        crate::error::optional_exact_proof(first.bounds())?,
        crate::error::optional_exact_proof(second.bounds())?,
    ) else {
        return Ok(None);
    };
    let Some(point) = pair_decision(
        first,
        second,
        crate::policy::optional_specialization(first_bounds.singleton_intersection(second_bounds)),
    )?
    else {
        return Ok(None);
    };
    // A singleton image intersection can have many parameter preimages.
    // Use the existing exact incidence authority for every authored span;
    // its injectivity certificate still admits the cheap endpoint case.
    // Point images use the common component publisher. An unresolved or
    // constant incidence never certifies a missing visit.
    let locations = |curve: &Curve2| -> ExactCurveResult<Option<Vec<CurveLocation2>>> {
        pair_decision(
            first,
            second,
            crate::policy::optional_specialization(curve.span_point_locations(
                &point,
                CurveOperation2::Intersection,
                policy,
            )?),
        )
    };
    let Some(first_locations) = locations(first)? else {
        return Ok(None);
    };
    let Some(second_locations) = locations(second)? else {
        return Ok(None);
    };
    let mut contacts = Vec::new();
    let point = CurvePoint2::from(point);
    for first_location in first_locations {
        for second_location in &second_locations {
            let contact = CurveIntersectionContact2 {
                first: first_location.clone(),
                second: second_location.clone(),
                point: point.clone(),
                certified_transverse: false,
                tangent_cross_sign: None,
            };
            match matching_contact_index(&contacts, &contact, policy) {
                Classification::Decided(None) => append_intersection_entries(
                    [first.family(), second.family()],
                    &mut contacts,
                    [contact],
                )?,
                Classification::Decided(Some(_)) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return pair_decision(first, second, Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => return Ok(None),
            }
        }
    }
    publish_complete_intersection(
        [first.family(), second.family()],
        native_span_pair_count(first, second, policy)?,
        contacts,
        Vec::new(),
    )
    .map(Some)
}

/// Use segment intersection only when both operands retain affine line charts.
/// Preserve invalid input errors from the line solver.
fn native_line_intersection(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<LineLineIntersection>> {
    let (Some(first_line), Some(second_line)) = (
        first.geometry().and_then(affine_line_image),
        second.geometry().and_then(affine_line_image),
    ) else {
        return Ok(None);
    };
    first_line
        .intersect_line_with_policy(second_line, policy)
        .map(Some)
        .map_err(|cause| native_pair_error(first, second, cause))
}

/// Borrow an authored line or the retained line of an exact quadratic degree
/// elevation. Collinearity alone cannot prove an affine parameterization.
fn affine_line_image(geometry: &CurveGeometry2) -> Option<&crate::LineSeg2> {
    match geometry {
        CurveGeometry2::Line(line) => Some(line),
        // A line promoted with `QuadraticBezier2::from_line_segment` is exact
        // degree elevation: its local parameter is still the affine segment
        // parameter. Retaining that fact lets the canonical arrangement use
        // the native line solver without restoring a second region engine.
        CurveGeometry2::QuadraticBezier(curve) => curve.retained_exact_line_image(),
        _ => None,
    }
}

/// Recognize a materializable circular arc opposite an affine segment in either
/// order. Reuse certified tangency when possible and otherwise solve the finite
/// line and arc.
fn native_line_arc_intersection(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<(LineArcOrder, CircularArc2, LineArcIntersection)>> {
    let (order, line, arc) = if let (Some(line), Some(arc)) = (
        first.geometry().and_then(affine_line_image),
        materialized_circular_arc(second, policy)?,
    ) {
        (LineArcOrder::LineThenArc, line, arc)
    } else if let (Some(arc), Some(line)) = (
        materialized_circular_arc(first, policy)?,
        second.geometry().and_then(affine_line_image),
    ) {
        (LineArcOrder::ArcThenLine, line, arc)
    } else {
        return Ok(None);
    };
    let arc_curve = match order {
        LineArcOrder::LineThenArc => second,
        LineArcOrder::ArcThenLine => first,
    };
    if let Some(relation) = retained_tangent_line_arc_contact(arc_curve, line, &arc) {
        return Ok(Some((order, arc, relation)));
    }
    line.intersect_arc_with_policy(&arc, policy)
        .map(|relation| Some((order, arc, relation)))
        .map_err(|cause| native_pair_error(first, second, cause))
}

/// Accept a stored tangent point only at an endpoint of both the matching segment
/// and the arc. Recover zero or one in each current traversal, including a
/// reversed segment.
fn retained_tangent_line_arc_contact(
    arc_curve: &Curve2,
    line: &crate::LineSeg2,
    arc: &CircularArc2,
) -> Option<LineArcIntersection> {
    let circle = arc_curve.geometry()?.retained_bezier_circle()?;
    let contacts = circle.tangent_contacts.as_deref()?;
    for contact in contacts {
        let crate::rational_bezier::RationalQuadraticCircleTangentContact2::Line {
            line: certified_line,
            point,
        } = contact
        else {
            continue;
        };
        let same_line = certified_line == line
            || (certified_line.start() == line.end() && certified_line.end() == line.start());
        if !same_line {
            continue;
        }
        let line_param = if point == line.start() {
            Real::zero()
        } else if point == line.end() {
            Real::one()
        } else {
            continue;
        };
        let arc_param = if point == arc.start() {
            Real::zero()
        } else if point == arc.end() {
            Real::one()
        } else {
            continue;
        };
        return Some(LineArcIntersection::Point(LineArcIntersectionPoint {
            point: point.clone(),
            line_param,
            arc_param,
            kind: crate::IntersectionKind::Endpoint,
        }));
    }
    None
}

/// Reuses exact scalar structure without requesting refinement or promotion.
/// This may inspect a shared expression graph; it is not a total-work bound.
fn native_contact_structural_sign(value: &Real) -> Option<hyperreal::RealSign> {
    value
        .immediate_sign()
        .or_else(|| value.structural_facts().sign)
}

/// Convert a native segment relation to span evidence. Partial overlaps include
/// their paired endpoints and full overlaps retain the affine map. Compute
/// tangent signs only from available structural facts.
fn build_native_line_evidence(
    first: &Curve2,
    second: &Curve2,
    relation: &LineLineIntersection,
    policy: &CurveContext,
    span_pair_count: usize,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let first_fragment =
        &first.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?[0];
    let second_fragment =
        &second.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?[0];
    // Keep exact direction facts available from retained scalar structure without
    // adding a refinement requirement to a completed native intersection.
    let tangent_cross_sign = first
        .geometry()
        .and_then(affine_line_image)
        .zip(second.geometry().and_then(affine_line_image))
        .and_then(|(first, second)| {
            let (ax, ay) = first.directed_support_delta();
            let (bx, by) = second.directed_support_delta();
            native_contact_structural_sign(&Real::diff_of_products(&ax, &by, &ay, &bx))
        });
    let contact =
        |first_parameter: Real, second_parameter: Real, point: Point2| CurveIntersectionContact2 {
            first: CurveLocation2 {
                span_index: 0,
                span_range: first_fragment.span_range().clone(),
                local_parameter: first_parameter.into(),
            },
            second: CurveLocation2 {
                span_index: 0,
                span_range: second_fragment.span_range().clone(),
                local_parameter: second_parameter.into(),
            },
            point: CurvePoint2::from(point),
            certified_transverse: matches!(
                tangent_cross_sign,
                Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative)
            ),
            tangent_cross_sign,
        };
    let (contacts, overlaps) = match relation {
        LineLineIntersection::None => (Vec::new(), Vec::new()),
        LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            ..
        } => (
            pair_decision(
                first,
                second,
                crate::storage::singleton(contact(a_param.clone(), b_param.clone(), point.clone())),
            )?,
            Vec::new(),
        ),
        LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } => {
            let orientation = match compare_reals(b_range.start(), b_range.end(), policy) {
                Some(std::cmp::Ordering::Less) => CurveOverlapOrientation2::Same,
                Some(std::cmp::Ordering::Greater) => CurveOverlapOrientation2::Reversed,
                Some(std::cmp::Ordering::Equal) => {
                    return Err(ExactCurveError::invalid(
                        CurveOperation2::Intersection,
                        first.family(),
                        CurveError::DegenerateOverlapRange,
                    ));
                }
                None => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Intersection,
                        first.family(),
                        UncertaintyReason::Ordering,
                    ));
                }
            };
            let full = line_overlap_covers_unit(a_range, b_range, orientation, policy);
            let contacts = if pair_decision(first, second, crate::policy::optional_predicate(full))?
                == Some(true)
            {
                Vec::new()
            } else {
                let mut endpoints = pair_decision(first, second, crate::storage::workspace(2))?;
                endpoints.extend([
                    contact(
                        a_range.start().clone(),
                        b_range.start().clone(),
                        segment.start().clone(),
                    ),
                    contact(
                        a_range.end().clone(),
                        b_range.end().clone(),
                        segment.end().clone(),
                    ),
                ]);
                endpoints
            };
            (
                contacts,
                pair_decision(
                    first,
                    second,
                    crate::storage::singleton(CurveIntersectionOverlap2 {
                        first_span_index: 0,
                        second_span_index: 0,
                        first_range: CurveParameterRange2::new_validated(
                            a_range.start().clone().into(),
                            a_range.end().clone().into(),
                        ),
                        second_range: CurveParameterRange2::new_validated(
                            b_range.start().clone().into(),
                            b_range.end().clone().into(),
                        ),
                        orientation,
                        endpoint_inclusion: [true, true],
                        parameter_correspondence: CurveOverlapCorrespondence2::affine(
                            a_range, b_range,
                        ),
                    }),
                )?,
            )
        }
        LineLineIntersection::Uncertain { reason } => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                first.family(),
                *reason,
            ));
        }
    };
    publish_complete_intersection(
        [first.family(), second.family()],
        span_pair_count,
        contacts,
        overlaps,
    )
}

/// Lift zero, one or two native hits into paired span locations. An uncertain
/// relation blocks publication of the report.
fn build_native_line_arc_evidence(
    first: &Curve2,
    second: &Curve2,
    order: LineArcOrder,
    arc: &CircularArc2,
    relation: &LineArcIntersection,
    policy: &CurveContext,
    span_pair_count: usize,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let mut contacts = Vec::new();
    match relation {
        LineArcIntersection::None => {}
        LineArcIntersection::Point(hit) => {
            append_native_line_arc_contact(&mut contacts, first, second, order, arc, hit, policy)?;
        }
        LineArcIntersection::TwoPoints {
            first: first_hit,
            second: second_hit,
        } => {
            append_native_line_arc_contact(
                &mut contacts,
                first,
                second,
                order,
                arc,
                first_hit,
                policy,
            )?;
            append_native_line_arc_contact(
                &mut contacts,
                first,
                second,
                order,
                arc,
                second_hit,
                policy,
            )?;
        }
        LineArcIntersection::Uncertain { reason } => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                first.family(),
                *reason,
            ));
        }
    }
    publish_complete_intersection(
        [first.family(), second.family()],
        span_pair_count,
        contacts,
        Vec::new(),
    )
}

/// Recover each arc visit and orient the tangent cross sign for the caller's line
/// and sweep order. Reject a native hit that supplies no new paired location.
fn append_native_line_arc_contact(
    contacts: &mut Vec<CurveIntersectionContact2>,
    first: &Curve2,
    second: &Curve2,
    order: LineArcOrder,
    arc: &CircularArc2,
    hit: &LineArcIntersectionPoint,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let (line, arc_curve) = match order {
        LineArcOrder::LineThenArc => (first, second),
        LineArcOrder::ArcThenLine => (second, first),
    };
    let line_fragment =
        &line.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?[0];
    let arc_fragments =
        arc_curve.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let arc_evaluators =
        arc_curve.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let arc_span_indices = arc_span_indices_for_point(arc_curve, arc, &hit.point, policy)?;
    // The CCW circle tangent is J(P-C), hence cross(L, J(P-C)) = dot(L, P-C).
    // Arc reversal and operand exchange each reverse this oriented sign.
    let tangent_cross_sign = line
        .geometry()
        .and_then(affine_line_image)
        .and_then(|line| {
            let (dx, dy) = line.directed_support_delta();
            // Native endpoint parameters already certify this point identity.
            // Retain it instead of expanding the intersection's radical point.
            let point = if hit.arc_param == Real::zero() {
                arc.start()
            } else if hit.arc_param == Real::one() {
                arc.end()
            } else {
                &hit.point
            };
            let (rx, ry) = point.delta_from(arc.center());
            let sign = native_contact_structural_sign(&(dx * rx + dy * ry))?;
            Some(
                if arc.is_clockwise() ^ matches!(order, LineArcOrder::ArcThenLine) {
                    match sign {
                        hyperreal::RealSign::Positive => hyperreal::RealSign::Negative,
                        hyperreal::RealSign::Negative => hyperreal::RealSign::Positive,
                        hyperreal::RealSign::Zero => hyperreal::RealSign::Zero,
                    }
                } else {
                    sign
                },
            )
        });
    let contact_count = contacts.len();
    for arc_span_index in arc_span_indices {
        let line_parameter = CurveLocation2 {
            span_index: 0,
            span_range: line_fragment.span_range().clone(),
            local_parameter: hit.line_param.clone().into(),
        };
        let arc_parameter = CurveLocation2 {
            span_index: arc_span_index,
            span_range: arc_fragments[arc_span_index].span_range().clone(),
            local_parameter: native_arc_span_parameter(
                arc_curve,
                &arc_evaluators[arc_span_index],
                &hit.point,
                policy,
            )?
            .into(),
        };
        let (first_parameter, second_parameter) = match order {
            LineArcOrder::LineThenArc => (line_parameter, arc_parameter),
            LineArcOrder::ArcThenLine => (arc_parameter, line_parameter),
        };
        let candidate = CurveIntersectionContact2 {
            first: first_parameter,
            second: second_parameter,
            point: CurvePoint2::from(hit.point.clone()),
            certified_transverse: matches!(
                tangent_cross_sign,
                Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative)
            ),
            tangent_cross_sign,
        };
        match matching_contact_index(contacts, &candidate, policy) {
            Classification::Decided(Some(_)) => {}
            Classification::Decided(None) => append_intersection_entries(
                [first.family(), second.family()],
                contacts,
                [candidate],
            )?,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    arc_curve.family(),
                    reason,
                ));
            }
        }
    }
    if contacts.len() == contact_count {
        return Err(ExactCurveError::blocked(
            CurveOperation2::Intersection,
            arc_curve.family(),
            UncertaintyReason::Predicate,
        ));
    }
    Ok(())
}

/// Test whether a shared segment covers both unit charts. The segment
/// follows the first line. The second chart can run backwards. A single
/// interior cut proves a partial overlap. If equality stays unresolved,
/// the caller keeps both endpoint contacts.
fn line_overlap_covers_unit(
    first: &ParamRange,
    second: &ParamRange,
    orientation: CurveOverlapOrientation2,
    policy: &CurveContext,
) -> Classification<bool> {
    let zero = Real::zero();
    let one = Real::one();
    let (lower, upper) = match orientation {
        CurveOverlapOrientation2::Same => (second.start(), second.end()),
        CurveOverlapOrientation2::Reversed => (second.end(), second.start()),
    };
    crate::classify::all_required(
        [
            (first.start(), &zero),
            (first.end(), &one),
            (lower, &zero),
            (upper, &one),
        ],
        policy,
        |(cut, bound), context| match compare_reals(cut, bound, context) {
            Some(order) => Classification::Decided(order.is_eq()),
            None => Classification::Uncertain(UncertaintyReason::Ordering),
        },
    )
}

/// Filter each full-circle contact through both finite sweeps. A strict
/// exclusion on either side avoids consuming a terminal on the other.
/// Preserve coincidence for span clipping. Ordinary uncertainty permits
/// rational dispatch. Work or storage refusal stops the pair.
fn native_arc_intersection(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
    batch_cache: Option<&mut CurveIntersectionBatchCache>,
) -> ExactCurveResult<Option<NativeArcIntersectionDispatch>> {
    let (Some(first_arc), Some(second_arc)) = (
        materialized_circular_arc(first, policy)?,
        materialized_circular_arc(second, policy)?,
    ) else {
        return Ok(None);
    };
    let relation = match batch_cache
        .map(|cache| cache.circular_support_relation(first, second, policy))
        .transpose()?
        .flatten()
    {
        Some(relation) => relation,
        None => first_arc
            .circle_relation_with_policy(&second_arc, policy)
            .map_err(|cause| native_pair_error(first, second, cause))?,
    };
    let candidates = match relation {
        CircleCircleRelation::Coincident => {
            return Ok(Some(NativeArcIntersectionDispatch::Coincident {
                first_arc,
                second_arc,
            }));
        }
        CircleCircleRelation::Disjoint => {
            return Ok(Some(NativeArcIntersectionDispatch::Points {
                first_arc,
                second_arc,
                points: Vec::new(),
            }));
        }
        CircleCircleRelation::Tangent { point } => [Some(point), None],
        CircleCircleRelation::Secant {
            first_point,
            second_point,
        } => [Some(first_point), Some(second_point)],
        CircleCircleRelation::Uncertain { reason } if reason.is_resource_failure() => {
            return Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                first.family(),
                second.family(),
                reason,
            ));
        }
        CircleCircleRelation::Uncertain { .. } => return Ok(None),
    };

    let mut points = Vec::new();
    for point in candidates.into_iter().flatten() {
        let admitted =
            crate::classify::all_required([&first_arc, &second_arc], policy, |arc, context| {
                arc.contains_sweep_point_with_policy(&point, context)
            });
        match pair_decision(first, second, crate::policy::optional_predicate(admitted))? {
            Some(true) => append_intersection_entries(
                [first.family(), second.family()],
                &mut points,
                [point],
            )?,
            Some(false) => {}
            None => return Ok(None),
        }
    }
    Ok(Some(NativeArcIntersectionDispatch::Points {
        first_arc,
        second_arc,
        points,
    }))
}

/// Clone an authored arc or reconstruct one from a retained circular conic. An
/// unavailable conic proof declines native dispatch.
fn materialized_circular_arc(
    curve: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CircularArc2>> {
    let arc = match curve.geometry() {
        Some(CurveGeometry2::CircularArc(arc)) => return Ok(Some(arc.clone())),
        Some(CurveGeometry2::RationalQuadraticBezier(conic))
            if conic.retained_circular_conic().is_some() =>
        {
            crate::arc_bezier::rational_quadratic_circular_arc(conic, policy)
        }
        Some(CurveGeometry2::RationalBezier(conic))
            if conic.retained_circular_conic().is_some() =>
        {
            crate::arc_bezier::rational_bezier_circular_arc(conic, policy)
        }
        _ => return Ok(None),
    }
    .map_err(|cause| {
        ExactCurveError::invalid(CurveOperation2::Intersection, curve.family(), cause)
    })?;
    ExactCurveError::decided_for(
        CurveOperation2::Intersection,
        curve.family(),
        crate::policy::optional_specialization(arc),
    )
}

/// Recover paired rational cuts for every admitted arc intersection, coalescing
/// continuous seam visits. A point without a new pair blocks the result.
/// A proved miss needs only the prepared span count and report owner.
fn build_native_arc_evidence(
    first: &Curve2,
    second: &Curve2,
    first_arc: &CircularArc2,
    second_arc: &CircularArc2,
    points: &[Point2],
    policy: &CurveContext,
    span_pair_count: usize,
) -> ExactCurveResult<CurveIntersectionResult2> {
    if points.is_empty() {
        return publish_complete_intersection(
            [first.family(), second.family()],
            span_pair_count,
            Vec::new(),
            Vec::new(),
        );
    }
    let first_fragments =
        first.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let second_fragments =
        second.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let first_evaluators =
        first.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let second_evaluators =
        second.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let mut contacts = Vec::new();
    for point in points {
        let first_span_indices = arc_span_indices_for_point(first, first_arc, point, policy)?;
        let second_span_indices = arc_span_indices_for_point(second, second_arc, point, policy)?;
        let contact_count = contacts.len();
        for &first_span_index in &first_span_indices {
            for &second_span_index in &second_span_indices {
                let candidate = CurveIntersectionContact2 {
                    first: CurveLocation2 {
                        span_index: first_span_index,
                        span_range: first_fragments[first_span_index].span_range().clone(),
                        local_parameter: native_arc_span_parameter(
                            first,
                            &first_evaluators[first_span_index],
                            point,
                            policy,
                        )?
                        .into(),
                    },
                    second: CurveLocation2 {
                        span_index: second_span_index,
                        span_range: second_fragments[second_span_index].span_range().clone(),
                        local_parameter: native_arc_span_parameter(
                            second,
                            &second_evaluators[second_span_index],
                            point,
                            policy,
                        )?
                        .into(),
                    },
                    point: CurvePoint2::from(point.clone()),
                    certified_transverse: false,
                    tangent_cross_sign: None,
                };
                match matching_contact_index(&contacts, &candidate, policy) {
                    Classification::Decided(Some(_)) => {}
                    Classification::Decided(None) => append_intersection_entries(
                        [first.family(), second.family()],
                        &mut contacts,
                        [candidate],
                    )?,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            first.family(),
                            reason,
                        ));
                    }
                }
            }
        }
        if contacts.len() == contact_count {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                first.family(),
                UncertaintyReason::Predicate,
            ));
        }
    }
    publish_complete_intersection(
        [first.family(), second.family()],
        span_pair_count,
        contacts,
        Vec::new(),
    )
}

/// Intersects coincident circular supports in native span pairs, then certifies the
/// endpoint locations and parameter correspondence in each rational chart. Errors or
/// unresolved relations propagate before publication of the complete report.
fn build_native_coincident_arc_evidence(
    first: &Curve2,
    second: &Curve2,
    first_arc: &CircularArc2,
    second_arc: &CircularArc2,
    policy: &CurveContext,
    span_pair_count: usize,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let first_fragments =
        first.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let second_fragments =
        second.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let first_evaluators =
        first.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let second_evaluators =
        second.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let mut contacts = Vec::new();
    let mut overlaps = Vec::new();

    for (first_span_index, first_fragment) in first_fragments.iter().enumerate() {
        let (first_start, first_end) = first_fragment.native_curve().endpoints();
        let first_span = if first_fragments.len() == 1 {
            first_arc.clone()
        } else {
            CircularArc2::new_with_certified_radius(
                first_start.clone(),
                first_end.clone(),
                first_arc.center().clone(),
                first_arc.radius_squared(),
                first_arc.is_clockwise(),
                None,
            )
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    first.family(),
                    cause,
                )
            })?
            .with_retained_circular_conic(first_arc.retained_circular_conic().cloned())
        };
        for (second_span_index, second_fragment) in second_fragments.iter().enumerate() {
            let (second_start, second_end) = second_fragment.native_curve().endpoints();
            let second_span = if second_fragments.len() == 1 {
                second_arc.clone()
            } else {
                CircularArc2::new_with_certified_radius(
                    second_start.clone(),
                    second_end.clone(),
                    first_arc.center().clone(),
                    first_arc.radius_squared(),
                    second_arc.is_clockwise(),
                    None,
                )
                .map_err(|cause| {
                    crate::ExactCurveError::invalid(
                        CurveOperation2::Intersection,
                        second.family(),
                        cause,
                    )
                })?
                .with_retained_circular_conic(second_arc.retained_circular_conic().cloned())
            };
            let relation = first_span
                .intersect_arc_with_policy(&second_span, policy)
                .map_err(|cause| native_pair_error(first, second, cause))?;
            let mut append_overlap = |segment: &CircularArc2| -> ExactCurveResult<()> {
                let first_range = native_arc_overlap_range(
                    first,
                    &first_evaluators[first_span_index],
                    segment,
                    policy,
                )?;
                let second_range = native_arc_overlap_range(
                    second,
                    &second_evaluators[second_span_index],
                    segment,
                    policy,
                )?;
                let orientation = match second_range
                    .start()
                    .cmp_by_interval_with_policy(second_range.end(), policy)
                    .map_err(|cause| native_arc_parameter_error(second, cause))?
                {
                    Classification::Decided(std::cmp::Ordering::Less) => {
                        CurveOverlapOrientation2::Same
                    }
                    Classification::Decided(std::cmp::Ordering::Greater) => {
                        CurveOverlapOrientation2::Reversed
                    }
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        return Err(native_arc_parameter_error(
                            second,
                            CurveError::DegenerateOverlapRange,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            second.family(),
                            reason,
                        ));
                    }
                };
                if !arc_overlap_covers_unit(
                    (first, &first_range),
                    (second, &second_range),
                    orientation,
                    policy,
                )? {
                    append_native_arc_span_contact(
                        &mut contacts,
                        first,
                        second,
                        first_span_index,
                        second_span_index,
                        segment.start(),
                        policy,
                    )?;
                    append_native_arc_span_contact(
                        &mut contacts,
                        first,
                        second,
                        first_span_index,
                        second_span_index,
                        segment.end(),
                        policy,
                    )?;
                }
                let correspondence = CurveOverlapCorrespondence2::for_rational_ranges(
                    &first_evaluators[first_span_index],
                    &second_evaluators[second_span_index],
                    &first_range,
                    &second_range,
                    orientation,
                    policy,
                );
                let correspondence = pair_decision(first, second, correspondence)?;
                append_intersection_entries(
                    [first.family(), second.family()],
                    &mut overlaps,
                    [CurveIntersectionOverlap2 {
                        first_span_index,
                        second_span_index,
                        first_range: CurveParameterRange2::from_bezier_range(first_range),
                        second_range: CurveParameterRange2::from_bezier_range(second_range),
                        orientation,
                        endpoint_inclusion: [true, true],
                        parameter_correspondence: correspondence,
                    }],
                )?;
                Ok(())
            };
            match relation {
                ArcArcIntersection::None => {}
                ArcArcIntersection::Point(hit) => append_native_arc_span_contact(
                    &mut contacts,
                    first,
                    second,
                    first_span_index,
                    second_span_index,
                    &hit.point,
                    policy,
                )?,
                ArcArcIntersection::TwoPoints {
                    first: first_hit,
                    second: second_hit,
                } => {
                    append_native_arc_span_contact(
                        &mut contacts,
                        first,
                        second,
                        first_span_index,
                        second_span_index,
                        &first_hit.point,
                        policy,
                    )?;
                    append_native_arc_span_contact(
                        &mut contacts,
                        first,
                        second,
                        first_span_index,
                        second_span_index,
                        &second_hit.point,
                        policy,
                    )?;
                }
                ArcArcIntersection::Overlap { segment, .. } => append_overlap(&segment)?,
                ArcArcIntersection::OverlapAndPoint { overlap, point } => {
                    append_overlap(&overlap.segment)?;
                    append_native_arc_span_contact(
                        &mut contacts,
                        first,
                        second,
                        first_span_index,
                        second_span_index,
                        &point.point,
                        policy,
                    )?;
                }
                ArcArcIntersection::TwoOverlaps(parts) => {
                    for part in parts.iter() {
                        append_overlap(&part.segment)?;
                    }
                }
                ArcArcIntersection::Uncertain { reason } => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Intersection,
                        first.family(),
                        reason,
                    ));
                }
            }
        }
    }

    publish_complete_intersection(
        [first.family(), second.family()],
        span_pair_count,
        contacts,
        overlaps,
    )
}

/// Convert a certified point on a coincident span pair to local cuts and append
/// it unless both authored parameters already occur together.
#[allow(clippy::too_many_arguments)]
fn append_native_arc_span_contact(
    contacts: &mut Vec<CurveIntersectionContact2>,
    first: &Curve2,
    second: &Curve2,
    first_span_index: usize,
    second_span_index: usize,
    point: &Point2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let first_fragments =
        first.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let second_fragments =
        second.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    let first_evaluators =
        first.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let second_evaluators =
        second.rational_evaluators_for_operation(policy, CurveOperation2::Intersection)?;
    let candidate = CurveIntersectionContact2 {
        first: CurveLocation2 {
            span_index: first_span_index,
            span_range: first_fragments[first_span_index].span_range().clone(),
            local_parameter: native_arc_span_parameter(
                first,
                &first_evaluators[first_span_index],
                point,
                policy,
            )?
            .into(),
        },
        second: CurveLocation2 {
            span_index: second_span_index,
            span_range: second_fragments[second_span_index].span_range().clone(),
            local_parameter: native_arc_span_parameter(
                second,
                &second_evaluators[second_span_index],
                point,
                policy,
            )?
            .into(),
        },
        point: CurvePoint2::from(point.clone()),
        certified_transverse: false,
        tangent_cross_sign: None,
    };
    match matching_contact_index(contacts, &candidate, policy) {
        Classification::Decided(Some(_)) => {}
        Classification::Decided(None) => {
            append_intersection_entries([first.family(), second.family()], contacts, [candidate])?
        }
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                first.family(),
                reason,
            ));
        }
    }
    Ok(())
}

/// Pull the oriented endpoints of a circular overlap into one rational span.
/// Propagate invalid range construction or an undecided order.
fn native_arc_overlap_range(
    curve: &Curve2,
    evaluator: &RationalBezier2,
    overlap: &CircularArc2,
    policy: &CurveContext,
) -> ExactCurveResult<BezierParameterRange2> {
    let start = native_arc_span_parameter(curve, evaluator, overlap.start(), policy)?;
    let end = native_arc_span_parameter(curve, evaluator, overlap.end(), policy)?;
    match BezierParameterRange2::try_new_with_policy(start, end, policy)
        .map_err(|cause| native_arc_parameter_error(curve, cause))?
    {
        Classification::Decided(range) => Ok(range),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Intersection,
            curve.family(),
            reason,
        )),
    }
}

/// Test the four cuts of a common arc in the original rational charts.
/// The shared arc follows the first sweep. One proved mismatch suffices
/// even when another chart has an undecided endpoint. Preserve the
/// originating curve on comparison errors and both operands on refusal.
fn arc_overlap_covers_unit(
    (first, a): (&Curve2, &BezierParameterRange2),
    (second, b): (&Curve2, &BezierParameterRange2),
    orientation: CurveOverlapOrientation2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let (lower, upper) = match orientation {
        CurveOverlapOrientation2::Same => (b.start(), b.end()),
        CurveOverlapOrientation2::Reversed => (b.end(), b.start()),
    };
    let full = crate::classify::all_required_results(
        [
            (first, a.start(), &zero),
            (first, a.end(), &one),
            (second, lower, &zero),
            (second, upper, &one),
        ],
        policy,
        |(curve, cut, bound), context| {
            cut.same_value(bound, context).map_err(|cause| {
                attribute_pair_refusal(
                    native_arc_parameter_error(curve, cause),
                    [first.family(), second.family()],
                )
            })
        },
    )?;
    pair_decision(first, second, full)
}

/// Find every promoted sweep containing a known point of the arc. The single-span
/// case needs no further test. Adjacent spans can both own a seam point.
/// A refused index list or cancellation withholds all visits.
fn arc_span_indices_for_point(
    curve: &Curve2,
    arc: &CircularArc2,
    point: &Point2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<usize>> {
    let fragments =
        curve.native_bezier_fragments_for_operation(policy, CurveOperation2::Intersection)?;
    if fragments.len() == 1 {
        return ExactCurveError::decided_for(
            CurveOperation2::Intersection,
            curve.family(),
            crate::policy::classification_after_work(crate::storage::singleton(0)),
        );
    }
    let mut indices = Vec::new();
    for (span_index, fragment) in fragments.iter().enumerate() {
        let (start, end) = fragment.native_curve().endpoints();
        let span = CircularArc2::new_with_certified_radius(
            start,
            end,
            arc.center().clone(),
            arc.radius_squared(),
            arc.is_clockwise(),
            None,
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(CurveOperation2::Intersection, curve.family(), cause)
        })?
        .with_retained_circular_conic(arc.retained_circular_conic().cloned());
        match span.contains_sweep_point_with_policy(point, policy) {
            Classification::Decided(true) => ExactCurveError::decided_for(
                CurveOperation2::Intersection,
                curve.family(),
                crate::policy::classification_after_work(crate::storage::push(
                    &mut indices,
                    span_index,
                )),
            )?,
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    curve.family(),
                    reason,
                ));
            }
        }
    }
    Ok(indices)
}

/// Invert a certified circular point in its rational span. A quadratic uses
/// endpoints or the positive square root of the homogeneous ratio `t²/(1-t)²`.
/// Other degrees require a unique retained visit. Missing or multiple visits
/// cannot supply a single cut.
fn native_arc_span_parameter(
    curve: &Curve2,
    span: &RationalBezier2,
    point: &Point2,
    policy: &CurveContext,
) -> ExactCurveResult<BezierParameter2> {
    if span.degree() != 2 {
        let mut parameters = match span
            .retained_circle_point_parameters(point, policy)
            .map_err(|cause| native_arc_parameter_error(curve, cause))?
        {
            Classification::Decided(parameters) => parameters,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    curve.family(),
                    reason,
                ));
            }
        };
        if parameters.len() == 1 {
            return Ok(parameters.pop().expect("one retained circle parameter"));
        }
        return Err(if parameters.is_empty() {
            native_arc_parameter_error(
                curve,
                CurveError::Topology(
                    "retained circular parameterization omitted a certified arc point".into(),
                ),
            )
        } else {
            ExactCurveError::blocked(
                CurveOperation2::Intersection,
                curve.family(),
                UncertaintyReason::Boundary,
            )
        });
    }
    if crate::classify::is_zero(&span.start().distance_squared(point), policy) == Some(true) {
        return Ok(BezierParameter2::Exact(Real::zero()));
    }
    if crate::classify::is_zero(&span.end().distance_squared(point), policy) == Some(true) {
        return Ok(BezierParameter2::Exact(Real::one()));
    }

    let controls = span.homogeneous_controls();
    let relative = |control: &crate::HomogeneousControl2| {
        (
            control.x() - point.x() * control.weight(),
            control.y() - point.y() * control.weight(),
        )
    };
    let p0 = relative(&controls[0]);
    let p1 = relative(&controls[1]);
    let p2 = relative(&controls[2]);
    let beta2_scaled = &p0.0 * &p1.1 - &p0.1 * &p1.0;
    let beta0_scaled = &p1.0 * &p2.1 - &p1.1 * &p2.0;
    let ratio_squared = (beta2_scaled / beta0_scaled)
        .map_err(|cause| native_arc_parameter_error(curve, cause.into()))?;
    let ratio = ratio_squared
        .sqrt()
        .map_err(|cause| native_arc_parameter_error(curve, cause.into()))?;
    let parameter = (&ratio / (Real::one() + &ratio))
        .map_err(|cause| native_arc_parameter_error(curve, cause.into()))?;
    Ok(BezierParameter2::Exact(parameter))
}

/// Attribute an inverse or chart failure to intersection on the supplied curve
/// family.
fn native_arc_parameter_error(curve: &Curve2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Intersection, curve.family(), cause)
}

impl Curve2 {
    /// Computes exact contact, overlap, parameter component and blocker
    /// evidence against another curve. A pole-free rational span constant
    /// at a point of a selected polynomial graph can contribute a whole
    /// range paired with one graph parameter. Inspect
    /// [`CurveIntersectionResult2::parameter_components`] for these visits.
    ///
    /// Rational multi-span dispatch reserves one entry
    /// per span pair, including pairs later rejected by certified bounds.
    /// An unrepresentable count or failed pair-table reservation returns
    /// a `StorageUnavailable` blocker identifying both families. A work or
    /// storage refusal while solving a support pair identifies the two
    /// participating supports in operand order and stops publication.
    /// This includes a refused bounding-box corner on a rational pair,
    /// a nonparallel line crossing or a shared slice of rational contacts.
    /// A finite sweep or a rational chart can exclude a circle
    /// contact without deciding the other inverse. A prepared native
    /// miss retains its span count without constructing inverse charts.
    /// A refused visit list blocks the entire report, including both
    /// visits at an internal seam.
    ///
    /// A refused span table for a polynomial section identifies both
    /// operands. A failure projecting an individual curve names that curve.
    /// Polynomial sections also reserve candidate and partition storage.
    /// A storage refusal while deciding the polynomial tangent cross
    /// sign blocks the query even when ambiguity could leave it unknown.
    /// Each shared polynomial overlap map retains its selected branch
    /// and the opposite chart. Failure to allocate even the last map of
    /// a retracing span withholds the entire report.
    /// The report takes ownership of the evidence vectors. Failure to grow
    /// the report lists or allocate their shared owner withholds all visits.
    /// Scalar arithmetic and other result storage can allocate separately.
    pub fn intersect_curve(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurveIntersectionResult2> {
        self.intersect_curve_with_policy(other, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::intersect_curve`] under an explicit predicate policy.
    pub(crate) fn intersect_curve_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveIntersectionResult2>> {
        resolve_certified_operation(policy, |attempt| self.intersect_curve_raw(other, attempt))
    }

    /// Computes exact off-diagonal self-contact, retracing, and blocker
    /// evidence immediately.
    ///
    /// Both sides of the result address this curve. Each unordered contact
    /// and retracing component is reported once; shared span joints are the
    /// identity, not contacts, while a closed seam joins distinct parameters
    /// and is reported. A refused parallel cache entry or report allocation
    /// returns a storage blocker before any partial set can escape.
    pub fn self_intersections(&self) -> crate::ExactCurveResult<CurveIntersectionResult2> {
        self.self_intersections_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::self_intersections`] under an explicit predicate policy.
    pub(crate) fn self_intersections_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveIntersectionResult2>> {
        resolve_certified_operation(policy, |attempt| {
            CurveIntersectionContext::new_self(
                self,
                attempt,
                &mut CurveIntersectionBatchCache::default(),
            )?
            .result()
        })
    }

    /// Prepare and materialize one pair in the caller's observation scope. The
    /// returned report can retain unresolved span pairs.
    pub(crate) fn intersect_curve_raw(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveIntersectionResult2> {
        CurveIntersectionContext::try_new(self, other, policy)?.result()
    }

    /// Computes exact split topology against another curve immediately and
    /// reports any consumed terminal decision once. Both ordered piece
    /// lists share one owner with the complete intersection report.
    /// Refused cut or result storage blocks arrangement. No partial
    /// split is returned. Curve construction can allocate separately.
    pub fn intersection_topology(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurveIntersectionTopology2> {
        self.intersection_topology_with_policy(other, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::intersection_topology`] under an explicit predicate policy.
    pub(crate) fn intersection_topology_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveIntersectionTopology2>> {
        resolve_certified_operation(policy, |attempt| {
            self.intersection_topology_raw(other, attempt)
        })
    }

    /// Require a complete pair report and split both operands under the caller's
    /// policy. An unresolved pair prevents publication of topology.
    pub(crate) fn intersection_topology_raw(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveIntersectionTopology2> {
        CurveIntersectionContext::try_new(self, other, policy)?.topology()
    }
}

/// Intersects two curves with identical native single-span Bezier geometry.
///
/// Equal exact definitions are the same point set in the same chart, so they
/// meet in the identity overlap of the whole domain and in the curve's own
/// off-diagonal self contacts. This is a positive certificate from shared
/// definition: it needs no implicitization, whose coefficients can be nested
/// surds (for example a conic cut at irrational parameters) that refinement
/// cannot decide. A quadratic, or a positive-weight rational quadratic, with a
/// nondegenerate control triangle is an injective conic arc and has no self
/// contacts; other geometries take their self-intersection query. Distinct
/// definitions decline and keep the general dispatch.
fn identical_native_bezier_intersection(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let (Some(geometry), Some(other)) = (first.geometry(), second.geometry()) else {
        return Ok(None);
    };
    let conic_controls = match geometry {
        CurveGeometry2::QuadraticBezier(curve) => Some(curve.control_points()),
        CurveGeometry2::RationalQuadraticBezier(curve) => curve
            .weights()
            .iter()
            .all(|weight| {
                crate::classify::real_sign(weight, &policy.strict_counterpart())
                    == Some(hyperreal::RealSign::Positive)
            })
            .then(|| curve.control_points()),
        CurveGeometry2::CubicBezier(_) | CurveGeometry2::RationalBezier(_) => None,
        CurveGeometry2::Line(_)
        | CurveGeometry2::CircularArc(_)
        | CurveGeometry2::PolynomialBSpline(_)
        | CurveGeometry2::Nurbs(_) => return Ok(None),
    };
    // A constant image meets itself in a whole parameter fiber, not an
    // overlap; its point-image dispatch owns that result.
    if geometry != other || has_native_point_image_span(first, policy)? {
        return Ok(None);
    }
    let injective_conic = conic_controls.is_some_and(|[start, control, end]| {
        let cross = (control.x() - start.x()) * (end.y() - start.y())
            - (control.y() - start.y()) * (end.x() - start.x());
        matches!(
            crate::classify::real_sign(&cross, &policy.strict_counterpart()),
            Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative)
        )
    });
    let (contacts, mut overlaps, blockers, parameter_components) = if injective_conic {
        (Vec::new(), Vec::new(), Vec::new(), Vec::new())
    } else {
        let own = CurveIntersectionContext::new_self(
            first,
            policy,
            &mut CurveIntersectionBatchCache::default(),
        )?
        .result()?;
        // Retracing self overlaps would need their correspondence transported
        // to both orders; leave those curves to the general dispatch.
        if !own.data.overlaps.is_empty() {
            return Ok(None);
        }
        // A self contact is unordered; a pair reports both ordered visits.
        let count =
            checked_span_pair_count([own.contacts().len(), 2], [first.family(), second.family()])?;
        let mut contacts = pair_decision(first, second, crate::storage::workspace(count))?;
        for contact in own.contacts() {
            let swapped = CurveIntersectionContact2 {
                first: contact.second.clone(),
                second: contact.first.clone(),
                point: contact.point.clone(),
                certified_transverse: contact.certified_transverse,
                tangent_cross_sign: contact.tangent_cross_sign.map(|sign| match sign {
                    hyperreal::RealSign::Positive => hyperreal::RealSign::Negative,
                    hyperreal::RealSign::Negative => hyperreal::RealSign::Positive,
                    hyperreal::RealSign::Zero => hyperreal::RealSign::Zero,
                }),
            };
            contacts.extend([contact.clone(), swapped]);
        }
        (
            contacts,
            Vec::new(),
            pair_decision(first, second, crate::storage::copy(own.blockers()))?,
            pair_decision(
                first,
                second,
                crate::storage::copy(own.parameter_components()),
            )?,
        )
    };
    let domain = ParamRange::new(Real::zero(), Real::one());
    append_intersection_entries(
        [first.family(), second.family()],
        &mut overlaps,
        [CurveIntersectionOverlap2 {
            first_span_index: 0,
            second_span_index: 0,
            first_range: CurveParameterRange2::from_bezier_range(
                BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
            ),
            second_range: CurveParameterRange2::from_bezier_range(
                BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
            ),
            orientation: crate::CurveOverlapOrientation2::Same,
            endpoint_inclusion: [true, true],
            parameter_correspondence: CurveOverlapCorrespondence2::affine(&domain, &domain),
        }],
    )?;
    publish_intersection(
        [first.family(), second.family()],
        1,
        contacts,
        overlaps,
        blockers,
        parameter_components,
    )
    .map(Some)
}

impl CurveIntersectionContext {
    /// Prepare a curve pair for repeated evidence or topology queries under the supplied policy.
    pub(crate) fn try_new(
        first: &Curve2,
        second: &Curve2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        Self::try_new_with_optional_batch_cache(first, second, policy, None)
    }

    /// Prepare a self query without running whole-unit discovery. A refused
    /// batch entry reports both sides of the self pair and permits retry.
    pub(crate) fn new_self(
        curve: &Curve2,
        policy: &CurveContext,
        batch_cache: &mut CurveIntersectionBatchCache,
    ) -> ExactCurveResult<Self> {
        pair_decision(curve, curve, Classification::Decided(()))?;
        let unit_parallel = curve.retained_fragment().and_then(|fragment| {
            match crate::curve_support::CurveSupport2::from_fragment(fragment) {
                crate::curve_support::CurveSupport2::Parallel(source) => {
                    Some(batch_cache.unit_parallel_self_intersections(source, policy))
                }
                _ => None,
            }
        });
        let unit_parallel = unit_parallel
            .map(|entry| pair_decision(curve, curve, entry))
            .transpose()?;
        Ok(Self {
            preparation_certainty: CurveCertainty::Certified,
            data: CurveIntersectionContextData {
                first: curve.clone(),
                second: curve.clone(),
                policy: *policy,
                span_pair_count: 1,
                dispatch: CurveIntersectionDispatch::SupportSelf(unit_parallel),
                result: OnceCell::new(),
            },
        })
    }

    /// Prepare a pair while sharing support classifications and known point preimages with the batch.
    pub(crate) fn try_new_with_batch_cache(
        first: &Curve2,
        second: &Curve2,
        policy: &CurveContext,
        batch_cache: &mut CurveIntersectionBatchCache,
    ) -> ExactCurveResult<Self> {
        Self::try_new_with_optional_batch_cache(first, second, policy, Some(batch_cache))
    }

    /// Observe the certainty of preparation separately from later contact materialization.
    fn try_new_with_optional_batch_cache(
        first: &Curve2,
        second: &Curve2,
        policy: &CurveContext,
        batch_cache: Option<&mut CurveIntersectionBatchCache>,
    ) -> ExactCurveResult<Self> {
        pair_decision(first, second, Classification::Decided(()))?;
        let prepared = resolve_certified_operation(policy, |p| {
            Self::prepare_pair(first, second, p, batch_cache)
        })?;
        pair_decision(first, second, Classification::Decided(()))?;
        Ok(Self {
            data: prepared.value,
            preparation_certainty: prepared.certainty,
        })
    }

    /// Select native, support or rational dispatch and retain the evidence required for replay.
    fn prepare_pair(
        first: &Curve2,
        second: &Curve2,
        policy: &CurveContext,
        mut batch_cache: Option<&mut CurveIntersectionBatchCache>,
    ) -> ExactCurveResult<CurveIntersectionContextData> {
        if first.geometry().is_none() || second.geometry().is_none() {
            let result =
                match polynomial_curve_section::polynomial_line_section(first, second, policy)? {
                    Some(result) => result,
                    None => match polynomial_curve_pair::intersect(first, second, policy)? {
                        Some(result) => result,
                        None => {
                            match polynomial_curve_rational::intersect(first, second, policy)? {
                                Some(result) => result,
                                None => curve_support_intersection::intersect(
                                    first, second, policy, None,
                                )?,
                            }
                        }
                    },
                };
            return Ok(CurveIntersectionContextData {
                first: first.clone(),
                second: second.clone(),
                policy: *policy,
                span_pair_count: result.span_pair_count(),
                dispatch: CurveIntersectionDispatch::SupportEvidence(result),
                result: OnceCell::new(),
            });
        }
        if let Some(result) = identical_native_bezier_intersection(first, second, policy)? {
            return Ok(CurveIntersectionContextData {
                first: first.clone(),
                second: second.clone(),
                policy: *policy,
                span_pair_count: result.span_pair_count(),
                dispatch: CurveIntersectionDispatch::SupportEvidence(result),
                result: OnceCell::new(),
            });
        }
        let (span_pair_count, dispatch) = match native_line_intersection(first, second, policy)? {
            Some(relation) => (1, CurveIntersectionDispatch::NativeLine(relation)),
            None => {
                if let Some((order, arc, relation)) =
                    native_line_arc_intersection(first, second, policy)?
                {
                    let span_pair_count = native_span_pair_count(first, second, policy)?;
                    (
                        span_pair_count,
                        CurveIntersectionDispatch::NativeLineArc {
                            order,
                            arc,
                            relation,
                        },
                    )
                } else {
                    match native_arc_intersection(
                        first,
                        second,
                        policy,
                        batch_cache.as_deref_mut(),
                    )? {
                        Some(native) => {
                            let span_pair_count = native_span_pair_count(first, second, policy)?;
                            let dispatch = match native {
                                NativeArcIntersectionDispatch::Points {
                                    first_arc,
                                    second_arc,
                                    points,
                                } => CurveIntersectionDispatch::NativeArcPoints {
                                    first_arc,
                                    second_arc,
                                    points,
                                },
                                NativeArcIntersectionDispatch::Coincident {
                                    first_arc,
                                    second_arc,
                                } => CurveIntersectionDispatch::NativeCoincidentArcs {
                                    first_arc,
                                    second_arc,
                                },
                            };
                            (span_pair_count, dispatch)
                        }
                        None => {
                            if has_native_point_image_span(first, policy)?
                                || has_native_point_image_span(second, policy)?
                            {
                                let result = curve_support_intersection::intersect(
                                    first, second, policy, None,
                                )?;
                                (
                                    result.span_pair_count(),
                                    CurveIntersectionDispatch::SupportEvidence(result),
                                )
                            } else if let Some(result) =
                                certified_singleton_aabb_intersection(first, second, policy)?
                            {
                                (
                                    result.span_pair_count(),
                                    CurveIntersectionDispatch::SupportEvidence(result),
                                )
                            } else {
                                let first_evaluators = first.rational_evaluators_for_operation(
                                    policy,
                                    CurveOperation2::Intersection,
                                )?;
                                let second_evaluators = second.rational_evaluators_for_operation(
                                    policy,
                                    CurveOperation2::Intersection,
                                )?;
                                let circle_relation = match batch_cache.as_deref_mut() {
                                    Some(cache) => {
                                        cache.circular_support_relation(first, second, policy)?
                                    }
                                    None => None,
                                };
                                let pairs = prepare_rational_pairs(
                                    first,
                                    second,
                                    first_evaluators,
                                    second_evaluators,
                                    policy,
                                    circle_relation.as_ref(),
                                    batch_cache,
                                )?;
                                (pairs.len(), CurveIntersectionDispatch::RationalPairs(pairs))
                            }
                        }
                    }
                }
            }
        };
        Ok(CurveIntersectionContextData {
            first: first.clone(),
            second: second.clone(),
            policy: *policy,
            span_pair_count,
            dispatch,
            result: OnceCell::new(),
        })
    }

    /// Share the retained pair report with the caller, propagating failures from discovery.
    pub(crate) fn result(&self) -> ExactCurveResult<CurveIntersectionResult2> {
        self.result_view().map(Cow::into_owned)
    }

    /// Check work before consuming the preparation receipt, even under
    /// temporary strict predicates. Borrow a published report when available.
    /// A refused work or storage request leaves this context retryable,
    /// including after whole-unit discovery.
    pub(crate) fn result_view(&self) -> ExactCurveResult<Cow<'_, CurveIntersectionResult2>> {
        pair_decision(
            &self.data.first,
            &self.data.second,
            crate::policy::poll_work(),
        )?;
        if !self
            .data
            .policy
            .consume_certainty(self.preparation_certainty)
        {
            return Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                self.data.first.family(),
                self.data.second.family(),
                UncertaintyReason::Unsupported,
            ));
        }
        intersection_evidence(
            &self.data.result,
            &self.data.policy,
            || [self.data.first.family(), self.data.second.family()],
            || {
                let result = self.build_evidence()?;
                for blocker in result.blockers() {
                    if let CurveIntersectionPairBlockerKind2::Uncertain(reason) = blocker.kind()
                        && reason.is_resource_failure()
                    {
                        return Err(ExactCurveError::blocked_pair(
                            CurveOperation2::Intersection,
                            self.data.first.family(),
                            self.data.second.family(),
                            *reason,
                        ));
                    }
                }
                Ok(result)
            },
        )
    }

    /// Split both curves at their retained incidence boundaries. An incomplete pair blocks arrangement.
    pub(crate) fn topology(&self) -> ExactCurveResult<CurveIntersectionTopology2> {
        self.build_topology()
    }

    /// Materialize the prepared native relation, support report or rational span pairs in original operand order.
    fn build_evidence(&self) -> ExactCurveResult<CurveIntersectionResult2> {
        if let CurveIntersectionDispatch::SupportSelf(unit_parallel) = &self.data.dispatch {
            return curve_support_intersection::self_intersections(
                &self.data.first,
                &self.data.policy,
                unit_parallel.as_deref(),
            );
        }
        if let CurveIntersectionDispatch::SupportEvidence(result) = &self.data.dispatch {
            return Ok(result.clone());
        }
        if let CurveIntersectionDispatch::NativeLine(relation) = &self.data.dispatch {
            return build_native_line_evidence(
                &self.data.first,
                &self.data.second,
                relation,
                &self.data.policy,
                self.data.span_pair_count,
            );
        }
        if let CurveIntersectionDispatch::NativeLineArc {
            order,
            arc,
            relation,
        } = &self.data.dispatch
        {
            return build_native_line_arc_evidence(
                &self.data.first,
                &self.data.second,
                *order,
                arc,
                relation,
                &self.data.policy,
                self.data.span_pair_count,
            );
        }
        if let CurveIntersectionDispatch::NativeArcPoints {
            first_arc,
            second_arc,
            points,
        } = &self.data.dispatch
        {
            return build_native_arc_evidence(
                &self.data.first,
                &self.data.second,
                first_arc,
                second_arc,
                points,
                &self.data.policy,
                self.data.span_pair_count,
            );
        }
        if let CurveIntersectionDispatch::NativeCoincidentArcs {
            first_arc,
            second_arc,
        } = &self.data.dispatch
        {
            return build_native_coincident_arc_evidence(
                &self.data.first,
                &self.data.second,
                first_arc,
                second_arc,
                &self.data.policy,
                self.data.span_pair_count,
            );
        }
        let CurveIntersectionDispatch::RationalPairs(pairs) = &self.data.dispatch else {
            unreachable!("native dispatch returned before common span replay")
        };
        curve_support_intersection::intersect(
            &self.data.first,
            &self.data.second,
            &self.data.policy,
            Some(pairs),
        )
    }

    /// Collect each operand’s contact parameters, overlap endpoints and point-preimage boundaries in its own
    /// span charts. Return the two split sequences with the intersection report after both splits succeed.
    fn build_topology(&self) -> ExactCurveResult<CurveIntersectionTopology2> {
        let result = self.result()?;
        if let Some(blocker) = result.blockers().first() {
            let reason = blocker.kind().uncertainty_reason();
            return Err(ExactCurveError::blocked(
                CurveOperation2::Arrangement,
                self.data.first.family(),
                reason,
            ));
        }
        let first_parameters = result
            .contacts()
            .iter()
            .map(|contact| {
                (
                    contact.first().span_index(),
                    contact.first().local_parameter().clone(),
                )
            })
            .chain(result.overlaps().iter().flat_map(|overlap| {
                [
                    (
                        overlap.first_span_index(),
                        overlap.first_range().start().clone(),
                    ),
                    (
                        overlap.first_span_index(),
                        overlap.first_range().end().clone(),
                    ),
                ]
            }));
        let first_parameters =
            first_parameters.chain(result.parameter_components().iter().flat_map(|component| {
                component
                    .first_parameters()
                    .boundaries()
                    .map(|parameter| (component.first_span_index(), parameter.clone()))
            }));
        let first = split_curve(&self.data.first, first_parameters, &self.data.policy)?;
        let second_parameters = result
            .contacts()
            .iter()
            .map(|contact| {
                (
                    contact.second().span_index(),
                    contact.second().local_parameter().clone(),
                )
            })
            .chain(result.overlaps().iter().flat_map(|overlap| {
                [
                    (
                        overlap.second_span_index(),
                        overlap.second_range().start().clone(),
                    ),
                    (
                        overlap.second_span_index(),
                        overlap.second_range().end().clone(),
                    ),
                ]
            }));
        let second_parameters =
            second_parameters.chain(result.parameter_components().iter().flat_map(|component| {
                component
                    .second_parameters()
                    .boundaries()
                    .map(|parameter| (component.second_span_index(), parameter.clone()))
            }));
        let second = split_curve(&self.data.second, second_parameters, &self.data.policy)?;
        let data = crate::storage::share(CurveIntersectionTopologyData {
            result,
            first,
            second,
        })
        .map_err(|_| {
            span_pair_storage_error([self.data.first.family(), self.data.second.family()])
                .with_operation(CurveOperation2::Arrangement)
        })?;
        pair_decision(
            &self.data.first,
            &self.data.second,
            Classification::Decided(CurveIntersectionTopology2 { data }),
        )
        .map_err(|error| error.with_operation(CurveOperation2::Arrangement))
    }
}

/// Attribute an unavailable point-preimage proof or result row to the source.
fn location_decision<T>(family: CurveFamily2, value: Classification<T>) -> ExactCurveResult<T> {
    ExactCurveError::decided_for(CurveOperation2::Intersection, family, value)
}

/// Reserve one span's complete preimage list before transferring its
/// selected parameters and endpoint flags to the source atlas.
fn append_preimages(
    family: CurveFamily2,
    components: &mut Vec<CurveLocationComponent2>,
    index: usize,
    chart: CurveSpanRange2,
    parameters: curve_rational_location::SpanPreimages,
) -> ExactCurveResult<()> {
    location_decision(
        family,
        crate::storage::reserve_for_append(components, parameters.len()),
    )?;
    components.extend(
        parameters
            .into_iter()
            .map(|(p, inclusion)| CurveLocationComponent2::new(index, chart.clone(), p, inclusion)),
    );
    Ok(())
}

impl Curve2 {
    /// Locates every exact parameter at which this curve passes through a point.
    ///
    /// Each span replays its exact incidence equations; roots remain
    /// represented values or certified isolators, and no parameter is
    /// rounded. Distinct visits of the same point are all reported.
    /// Selected polynomial graph branches and their invertible similarities
    /// recover the original source abscissa and validate the selected fiber,
    /// including closed algebraic trims and retained point inputs. Native
    /// rational and spline spans can reuse a certified zero-distance parallel
    /// contact on the same injective source within its unit chart. Other
    /// queries solve their original homogeneous equations over the retained
    /// selected field and check both coordinates, guards and active domains.
    /// Spline results retain authored knots and deduplicate shared seams.
    /// Partly constant spans and punctured constant domains retain continuous
    /// components and exact endpoint inclusion.
    /// General rational images require a separate inverse/preimage authority.
    /// Retained points on generated straight chords reuse the chord's exact
    /// incidence and finite-order proofs. Other retained-point queries without
    /// an applicable incidence authority report an unsupported blocker rather
    /// than an empty result. Refused location storage and cancellation
    /// withhold the complete list, including any earlier span results.
    pub fn point_locations(
        &self,
        point: &CurvePoint2,
    ) -> crate::ExactCurveResult<CurvePointLocations2> {
        self.point_locations_with_policy(point, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_locations`] under an explicit predicate policy.
    pub(crate) fn point_locations_with_policy(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurvePointLocations2>> {
        crate::curve::resolve_curve_operation(
            CurveOperation2::Intersection,
            Some(self.family()),
            policy,
            |attempt| self.point_locations_raw(point, attempt),
        )
    }

    /// Recover all point preimages through the appropriate branch or span charts.
    /// Preserve continuous components where supported and report a blocker when a
    /// complete inverse cannot be established.
    fn point_locations_raw(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePointLocations2> {
        if let Some(branch) = self.polynomial_branch() {
            return Ok(match branch.point_parameters(point, policy)? {
                None => CurvePointLocations2::EntireCurve,
                Some(parameters) => {
                    let mut visits = location_decision(
                        self.family(),
                        crate::storage::workspace(parameters.len()),
                    )?;
                    visits.extend(parameters.into_iter().map(|parameter| {
                        CurveLocation2::new(
                            0,
                            CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
                            parameter,
                        )
                    }));
                    CurvePointLocations2::Locations(visits)
                }
            });
        }
        let blocked =
            |reason| ExactCurveError::blocked(CurveOperation2::Intersection, self.family(), reason);
        let Some(point) = point.coordinates() else {
            if let Some(locations) =
                curve_line_location::selected_point_locations(self, point, policy)?
            {
                return Ok(locations);
            }
            let spans = self.source_spans(policy, CurveOperation2::Intersection)?;
            let mut components = Vec::new();
            let mut entire_spans = 0;
            for (span_index, span) in spans.iter().enumerate() {
                if let crate::curve_support::CurveSupport2::Bezier(source) =
                    crate::curve_support::CurveSupport2::from_fragment(&span.fragment)
                {
                    let source = RationalBezier2::try_from_subcurve(&source).map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            self.family(),
                            cause,
                        )
                    })?;
                    let range = if matches!(
                        span.fragment,
                        crate::BezierSplitFragment2::Materialized { .. }
                    ) {
                        crate::CurveParameterRange2::unit()
                    } else {
                        span.fragment.curve_region_parameter_range()
                    };
                    let parameters = curve_rational_location::parameters(
                        &source,
                        &range,
                        point,
                        self.family(),
                        policy,
                    )?;
                    let ordered = ExactCurveError::decided(
                        CurveOperation2::Intersection,
                        range.ordered_endpoints(policy).map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Intersection,
                                self.family(),
                                cause,
                            )
                        })?,
                    )?;
                    if parameters.len() == 1
                        && parameters[0].1 == [true, true]
                        && matches!(&parameters[0].0,CurveParameterSet2::Range(r) if r.start()==ordered[0] && r.end()==ordered[1])
                    {
                        entire_spans += 1;
                    }
                    append_preimages(
                        self.family(),
                        &mut components,
                        span_index,
                        span.chart(),
                        parameters,
                    )?;
                    continue;
                }
                let parameter =
                    match crate::curve_support::CurveSupport2::from_fragment(&span.fragment) {
                        crate::curve_support::CurveSupport2::Line(chord) => {
                            chord.point_parameter(point, policy).map(|parameter| {
                                parameter.map(|parameter| {
                                    parameter.map(CurveParameter2::from_algebraic_chord)
                                })
                            })
                        }
                        crate::curve_support::CurveSupport2::Circle(circle) => {
                            circle.point_parameter(point, policy)
                        }
                        _ => return Err(blocked(UncertaintyReason::Unsupported)),
                    };
                let parameter = ExactCurveError::decided(
                    CurveOperation2::Intersection,
                    parameter.map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            self.family(),
                            cause,
                        )
                    })?,
                )?;
                if let Some(parameter) = parameter {
                    let component = CurveLocationComponent2::new(
                        span_index,
                        span.chart(),
                        CurveParameterSet2::Single(parameter),
                        [true, true],
                    );
                    location_decision(
                        self.family(),
                        crate::storage::push(&mut components, component),
                    )?;
                }
            }
            if entire_spans == spans.len() {
                return Ok(CurvePointLocations2::EntireCurve);
            }
            return self.normalize_point_components(components, policy);
        };
        let spans = match self.span_point_locations(point, CurveOperation2::Intersection, policy)? {
            Classification::Decided(Some(locations)) => locations,
            Classification::Decided(None) => return Ok(CurvePointLocations2::EntireCurve),
            Classification::Uncertain(
                UncertaintyReason::Unsupported | UncertaintyReason::Boundary,
            ) => {
                return self
                    .identity_point_locations_raw(&CurvePoint2::from(point.clone()), policy);
            }
            Classification::Uncertain(reason) => return Err(blocked(reason)),
        };
        // A continuous spline seam is the end of one span and the start of
        // the next; both describe one authored parameter.
        let mut locations: Vec<CurveLocation2> =
            location_decision(self.family(), crate::storage::workspace(spans.len()))?;
        for location in spans {
            let parameter = location.parameter_with_policy(policy).map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Intersection, self.family(), cause)
            })?;
            let parameter = match parameter {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            };
            let mut duplicate = false;
            if let Some(previous_location) = locations.last() {
                let previous =
                    match previous_location
                        .parameter_with_policy(policy)
                        .map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Intersection,
                                self.family(),
                                cause,
                            )
                        })? {
                        Classification::Decided(parameter) => parameter,
                        Classification::Uncertain(reason) => return Err(blocked(reason)),
                    };
                duplicate = previous_location.span_index != location.span_index
                    && match previous.same_value(&parameter, policy).map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            self.family(),
                            cause,
                        )
                    })? {
                        Classification::Decided(same) => same,
                        Classification::Uncertain(reason) => return Err(blocked(reason)),
                    };
            }
            if !duplicate {
                locations.push(location);
            }
        }
        Ok(CurvePointLocations2::Locations(locations))
    }

    /// Returns per-span incidence locations, or `None` when every span is
    /// constant at the point. Authored spans replay their rational incidence
    /// equations; generated parallels, chords, and selected circles use their
    /// own exact incidence authorities on their retained source ranges.
    fn span_point_locations(
        &self,
        point: &Point2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Option<Vec<CurveLocation2>>>> {
        let invalid = |cause| ExactCurveError::invalid(operation, self.family(), cause);
        if self.geometry().is_some() {
            // Authored curves reuse their cached native spans and evaluators.
            let fragments = self.native_bezier_fragments_for_operation(policy, operation)?;
            let evaluators = self.rational_evaluators_for_operation(policy, operation)?;
            let mut locations = Vec::new();
            let mut constant_spans = 0;
            for (span_index, (fragment, evaluator)) in fragments.iter().zip(evaluators).enumerate()
            {
                match evaluator
                    .point_incidence_on_range(point, &CurveParameterRange2::unit(), policy)
                    .map_err(invalid)?
                {
                    Classification::Decided(crate::RationalBezierPointIncidence2::Parameters(
                        parameters,
                    )) => {
                        decided!(
                            crate::storage::reserve_for_append(&mut locations, parameters.len()),
                            Ok
                        );
                        locations.extend(parameters.into_iter().map(|parameter| CurveLocation2 {
                            span_index,
                            span_range: fragment.span_range().clone(),
                            local_parameter: parameter.into(),
                        }))
                    }
                    Classification::Decided(crate::RationalBezierPointIncidence2::EntireCurve) => {
                        constant_spans += 1;
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            return Ok(if constant_spans == 0 {
                Classification::Decided(Some(locations))
            } else if constant_spans == fragments.len() {
                Classification::Decided(None)
            } else {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            });
        }
        let spans = self.source_spans(policy, operation)?;
        let query = CurvePoint2::from(point.clone());
        let mut locations = Vec::new();
        let mut constant_spans = 0;
        for (span_index, span) in spans.iter().enumerate() {
            let chart = span.chart();
            let mut add = |parameter| {
                crate::storage::push(
                    &mut locations,
                    CurveLocation2::new(span_index, chart.clone(), parameter),
                )
            };
            match &span.fragment {
                crate::BezierSplitFragment2::Materialized { curve, .. } => {
                    let rational = RationalBezier2::try_from_subcurve(curve).map_err(invalid)?;
                    match rational
                        .point_incidence_on_range(point, &CurveParameterRange2::unit(), policy)
                        .map_err(invalid)?
                    {
                        Classification::Decided(
                            crate::RationalBezierPointIncidence2::Parameters(parameters),
                        ) => {
                            for p in parameters {
                                decided!(add(p.into()), Ok);
                            }
                        }
                        Classification::Decided(
                            crate::RationalBezierPointIncidence2::EntireCurve,
                        ) => {
                            constant_spans += 1;
                            continue;
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                fragment => {
                    let range = fragment.curve_region_parameter_range();
                    match crate::curve_support::CurveSupport2::from_fragment(fragment) {
                        crate::curve_support::CurveSupport2::Polynomial(branch) => {
                            if let Some(p) = branch.point_parameter(&query, policy)? {
                                decided!(add(p), Ok);
                            }
                        }
                        crate::curve_support::CurveSupport2::Bezier(curve) => {
                            let rational =
                                RationalBezier2::try_from_subcurve(&curve).map_err(invalid)?;
                            match rational
                                .point_incidence_on_range(point, &range, policy)
                                .map_err(invalid)?
                            {
                                Classification::Decided(
                                    crate::RationalBezierPointIncidence2::Parameters(parameters),
                                ) => {
                                    for p in parameters {
                                        decided!(add(p.into()), Ok);
                                    }
                                }
                                Classification::Decided(
                                    crate::RationalBezierPointIncidence2::EntireCurve,
                                ) => {
                                    constant_spans += 1;
                                    continue;
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        crate::curve_support::CurveSupport2::Parallel(parallel) => {
                            match parallel
                                .point_incidence(point, &range, policy)
                                .map_err(invalid)?
                            {
                                Classification::Decided(
                                    crate::BezierParallelIncidence2::Parameters(parameters),
                                ) => {
                                    for p in parameters {
                                        decided!(add(p.into()), Ok);
                                    }
                                }
                                Classification::Decided(
                                    crate::BezierParallelIncidence2::EntireCurve,
                                ) => {
                                    constant_spans += 1;
                                    continue;
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        crate::curve_support::CurveSupport2::Line(chord) => {
                            match chord.point_parameter(&query, policy).map_err(invalid)? {
                                Classification::Decided(parameter) => {
                                    if let Some(p) = parameter {
                                        decided!(add(CurveParameter2::from_algebraic_chord(p)), Ok);
                                    }
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        crate::curve_support::CurveSupport2::Circle(circle) => {
                            match circle.point_parameter(&query, policy).map_err(invalid)? {
                                Classification::Decided(parameter) => {
                                    if let Some(p) = parameter {
                                        decided!(add(p), Ok);
                                    }
                                }
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                    }
                }
            };
        }
        if constant_spans == 0 {
            Ok(Classification::Decided(Some(locations)))
        } else if constant_spans == spans.len() {
            Ok(Classification::Decided(None))
        } else {
            // A partly constant spline has a positive-dimensional preimage
            // on some spans only; it is not a finite location set.
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
    }
}

impl Curve2 {
    /// Transports a promoted span's local parameter to this curve's authored chart.
    ///
    /// Use the span index and local parameters returned by this curve's
    /// intersection overlaps or parameter components. Selected authorities are
    /// retained through the owning affine chart, including reversed restrictions
    /// and nonunit NURBS spans. This is a chart conversion, not an incidence or
    /// membership certificate. An invalid span index returns a typed error.
    /// A polynomial branch has one span in its original abscissa chart,
    /// including after restriction and supported image maps.
    pub fn parameter_from_span(
        &self,
        span_index: usize,
        local_parameter: &CurveParameter2,
    ) -> ExactCurveResult<CurveParameter2> {
        let chart = self.span_parameter_chart(span_index)?;
        CurveLocation2::new(span_index, chart, local_parameter.clone()).parameter()
    }

    /// Return the affine chart used by [`Self::parameter_from_span`] for this
    /// span index. Its endpoints are the public parameter images of local zero
    /// and one. A polynomial branch retains its abscissa as the identity chart
    /// even when its selected interval occupies only part of that chart.
    /// An invalid index or failure to promote the source propagates an error.
    pub fn span_parameter_chart(&self, span_index: usize) -> ExactCurveResult<CurveSpanRange2> {
        let invalid = || {
            ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                self.family(),
                CurveError::InvalidCurveParameter,
            )
        };
        if self.polynomial_branch().is_some() {
            return if span_index == 0 {
                Ok(CurveSpanRange2::from_endpoints(Real::zero(), Real::one()))
            } else {
                Err(invalid())
            };
        }
        let policy = crate::policy::principal_context();
        let spans = self.source_spans(&policy, CurveOperation2::Evaluation)?;
        Ok(spans.get(span_index).ok_or_else(invalid)?.chart())
    }
}

impl CurveLocation2 {
    /// Pair an established local parameter with its source chart.
    pub(crate) fn new(
        span_index: usize,
        span_range: CurveSpanRange2,
        local_parameter: CurveParameter2,
    ) -> Self {
        Self {
            span_index,
            span_range,
            local_parameter,
        }
    }

    /// Returns the promoted span index used by top-level dispatch.
    pub const fn span_index(&self) -> usize {
        self.span_index
    }

    /// Returns the promoted span's public parameter interval.
    pub const fn span_range(&self) -> &CurveSpanRange2 {
        &self.span_range
    }

    /// Returns the exact parameter in the retained support's local chart.
    pub const fn local_parameter(&self) -> &CurveParameter2 {
        &self.local_parameter
    }

    /// Returns the exact authored curve parameter without requiring a scalar
    /// payload or discarding selected-root evidence.
    ///
    /// Identity charts reuse the existing authority. Other affine charts are
    /// replayed only on demand, under certified parameter-transform predicates.
    /// Work denial also blocks a direct return from the identity chart.
    pub fn parameter(&self) -> crate::ExactCurveResult<CurveParameter2> {
        crate::curve::curve_operation_with_work(CurveOperation2::Evaluation, None, || {
            self.parameter_with_policy(&crate::policy::principal_context())
                .map_err(|cause| {
                    crate::ExactCurveError::invalid_unattributed(
                        crate::CurveOperation2::Evaluation,
                        cause,
                    )
                })
                .and_then(|value| {
                    crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
                })
        })
    }

    /// [`Self::parameter`] under an explicit predicate policy.
    pub(crate) fn parameter_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        let (start, end) = self.span_range.endpoints();
        if start == &Real::zero() && end == &Real::one() {
            return Ok(Classification::Decided(self.local_parameter.clone()));
        }
        if let Some(BezierParameter2::Exact(value)) = self.local_parameter.as_bezier_parameter()
            && let Some(at_end) = value.zero_or_one()
        {
            return Ok(Classification::Decided(
                if at_end { end } else { start }.clone().into(),
            ));
        }
        self.local_parameter
            .affine_image_unbounded(&(end - start), start, policy)
    }
}

impl CurveIntersectionContact2 {
    /// Returns parameter evidence on the first top-level curve.
    pub const fn first(&self) -> &CurveLocation2 {
        &self.first
    }

    /// Returns parameter evidence on the second top-level curve.
    pub const fn second(&self) -> &CurveLocation2 {
        &self.second
    }

    /// Returns exact affine point evidence retained by candidate replay.
    pub const fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Returns whether retained exact evidence certifies a transverse contact.
    /// A simple root of a square-free projection alone cannot prove this.
    /// False also covers a visit whose tangent relation remains unknown.
    pub const fn is_certified_transverse(&self) -> bool {
        self.certified_transverse
    }

    /// Returns the certified sign of the first traversal tangent crossed with the second.
    pub const fn tangent_cross_sign(&self) -> Option<hyperreal::RealSign> {
        self.tangent_cross_sign
    }
}

impl CurveIntersectionPairBlocker2 {
    /// Returns the promoted span index on the first curve.
    pub const fn first_span_index(&self) -> usize {
        self.first_span_index
    }

    /// Returns the promoted span index on the second curve.
    pub const fn second_span_index(&self) -> usize {
        self.second_span_index
    }

    /// Returns the retained blocker kind and exact replay evidence.
    pub const fn kind(&self) -> &CurveIntersectionPairBlockerKind2 {
        &self.kind
    }
}

impl CurveIntersectionOverlap2 {
    /// A paired cut or an unchanged restriction still relies on the
    /// original proof that the two circle charts coincide.
    fn consume_circle_policy(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        match &self.parameter_correspondence {
            CurveOverlapCorrespondence2::Circle { source, .. } => source.consume_policy(policy),
            _ => Ok(Classification::Decided(())),
        }
    }

    /// Map a first-span local parameter to the corresponding second-span parameter.
    /// Values outside this component, including excluded endpoints, return `None`.
    /// An undecided comparison or unavailable interior map propagates a typed error.
    pub fn second_parameter(
        &self,
        first: &CurveParameter2,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        self.paired_parameter(first, true)
    }

    /// Map a second-span local parameter back to the first span under the
    /// same bounds, endpoint inclusion and predicate policy as [`Self::second_parameter`].
    pub fn first_parameter(
        &self,
        second: &CurveParameter2,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        self.paired_parameter(second, false)
    }

    /// Check the active oriented bounds before consulting the original support map.
    fn paired_parameter(
        &self,
        parameter: &CurveParameter2,
        forward: bool,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let (source, target) = if forward {
            (&self.first_range, &self.second_range)
        } else {
            (&self.second_range, &self.first_range)
        };
        let op = CurveOperation2::Intersection;
        resolve_certified_operation(&crate::policy::principal_context(), |policy| {
            decided!(self.consume_circle_policy(policy)?, Ok);
            let start = decided!(parameter.cmp_by_refinement(source.start(), policy)?, Ok);
            if start == std::cmp::Ordering::Equal {
                return Ok(Classification::Decided(
                    self.includes_start().then(|| target.start().clone()),
                ));
            }
            let end = decided!(parameter.cmp_by_refinement(source.end(), policy)?, Ok);
            if end == std::cmp::Ordering::Equal {
                return Ok(Classification::Decided(
                    self.includes_end().then(|| target.end().clone()),
                ));
            }
            if start == end {
                return Ok(Classification::Decided(None));
            }
            Ok(
                match self
                    .parameter_correspondence
                    .map_parameter(parameter, forward, policy)?
                {
                    Classification::Decided(None) => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                    result => result,
                },
            )
        })
        .map_err(|cause| ExactCurveError::invalid_unattributed(op, cause))
        .and_then(|outcome| ExactCurveError::decided(op, outcome.into_value()))
    }

    /// Restricts this positive-length component to two closed local domains.
    ///
    /// Each endpoint pair must belong to the corresponding operand span. Either
    /// pair may descend. The result
    /// keeps this component's traversal, open endpoints and original transport
    /// evidence; wider limits never enlarge it. A singleton restriction has no
    /// positive-length component and returns `None`.
    pub fn restrict(
        &self,
        first: [CurveParameter2; 2],
        second: [CurveParameter2; 2],
    ) -> crate::ExactCurveResult<Option<Self>> {
        self.restrict_with_policy(first, second, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Subdivision,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Subdivision,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::restrict`] under an explicit predicate policy.
    pub(crate) fn restrict_with_policy(
        &self,
        first: [CurveParameter2; 2],
        second: [CurveParameter2; 2],
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Option<Self>>>> {
        let [first_start, first_end] = first;
        let [second_start, second_end] = second;
        let first = CurveParameterRange2::new_validated(first_start, first_end);
        let second = CurveParameterRange2::new_validated(second_start, second_end);
        resolve_certified_operation(policy, |attempt| {
            for range in [&first, &second] {
                match range.start().cmp_by_refinement(range.end(), attempt)? {
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            self.restrict_raw(&first, &second, attempt)
        })
    }

    /// Intersect the two active domains with the requested limits and retain the
    /// original traversal and open ends. Reuse unchanged bounds only after
    /// checking any retained circle proof. A singleton has no positive span.
    pub(crate) fn restrict_raw(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        decided!(self.consume_circle_policy(policy)?, Ok);
        let clip = |active, limit| {
            crate::bezier_split::intersect_parameter_ranges(active, limit, policy).map(|result| {
                result.map(|bounds| {
                    bounds.map(|[start, end]| CurveParameterRange2::new_validated(start, end))
                })
            })
        };
        let first = match clip(&self.first_range, first)? {
            Classification::Decided(Some(range)) => range,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let second = match clip(&self.second_range, second)? {
            Classification::Decided(Some(range)) => range,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let same_bounds = |a: &CurveParameterRange2, b: &CurveParameterRange2| {
            a == b || (a.start() == b.end() && a.end() == b.start())
        };
        if same_bounds(&first, &self.first_range) && same_bounds(&second, &self.second_range) {
            return Ok(Classification::Decided(Some(self.clone())));
        }
        let source = &self.parameter_correspondence;
        let (mut first, mut second) = match source.clipped_ranges(&first, &second, policy)? {
            Classification::Decided(Some(ranges)) => ranges,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let order = decided!(
            self.first_range
                .start()
                .cmp_by_refinement(self.first_range.end(), policy)?,
            Ok
        );
        let clipped_order = decided!(first.start().cmp_by_refinement(first.end(), policy)?, Ok);
        if order != clipped_order {
            first = CurveParameterRange2::new_validated(first.end().clone(), first.start().clone());
            second =
                CurveParameterRange2::new_validated(second.end().clone(), second.start().clone());
        }
        Ok(self.with_paired_ranges(first, second, policy)?.map(Some))
    }

    /// Publish subranges already paired by the caller, preserving the original
    /// map. A cut inherits exclusion exactly when it equals an excluded first
    /// bound. Even two closed ranges need a live work scope to reuse the proof.
    pub(crate) fn with_paired_ranges(
        &self,
        first_range: CurveParameterRange2,
        second_range: CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(decided_after_work(()), Ok);
        decided!(self.consume_circle_policy(policy)?, Ok);
        let mut endpoint_inclusion = [true, true];
        for (index, parameter) in [first_range.start(), first_range.end()]
            .into_iter()
            .enumerate()
        {
            for (boundary, included) in [
                (self.first_range.start(), self.includes_start()),
                (self.first_range.end(), self.includes_end()),
            ] {
                if included {
                    continue;
                }
                match parameter.cmp_by_refinement(boundary, policy)? {
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        endpoint_inclusion[index] = false
                    }
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        Ok(decided_after_work(Self {
            first_range,
            second_range,
            endpoint_inclusion,
            ..self.clone()
        }))
    }

    /// Returns the promoted span index on the first curve.
    pub const fn first_span_index(&self) -> usize {
        self.first_span_index
    }

    /// Returns the promoted span index on the second curve.
    pub const fn second_span_index(&self) -> usize {
        self.second_span_index
    }

    /// Returns the exact local closure bounds, following the first curve's traversal.
    pub const fn first_range(&self) -> &CurveParameterRange2 {
        &self.first_range
    }

    /// Returns the paired exact local closure bounds on the second span.
    ///
    /// The two ranges traverse corresponding points in the same order.
    pub const fn second_range(&self) -> &CurveParameterRange2 {
        &self.second_range
    }

    /// Returns relative traversal orientation on the shared image.
    pub const fn orientation(&self) -> CurveOverlapOrientation2 {
        self.orientation
    }

    /// Returns whether the paired starts of both oriented ranges belong to the overlap.
    pub const fn includes_start(&self) -> bool {
        self.endpoint_inclusion[0]
    }

    /// Returns whether the paired ends of both oriented ranges belong to the overlap.
    pub const fn includes_end(&self) -> bool {
        self.endpoint_inclusion[1]
    }
}

impl CurveIntersectionResult2 {
    /// Returns the number of promoted span pairs considered by exact dispatch.
    pub fn span_pair_count(&self) -> usize {
        self.data.span_pair_count
    }

    /// Returns resolved contacts in deterministic promoted-span order.
    pub fn contacts(&self) -> &[CurveIntersectionContact2] {
        &self.data.contacts
    }

    /// Returns all span pairs that still require exact topology work.
    pub fn blockers(&self) -> &[CurveIntersectionPairBlocker2] {
        &self.data.blockers
    }

    /// Returns the positive-length span overlaps resolved under the active policy.
    pub fn overlaps(&self) -> &[CurveIntersectionOverlap2] {
        &self.data.overlaps
    }

    /// Returns complete parameter components with a single point image.
    pub fn parameter_components(&self) -> &[CurveIntersectionParameterComponent2] {
        self.data.parameter_components.as_deref().unwrap_or(&[])
    }

    /// Returns true when no promoted span pair has an outstanding blocker.
    pub fn is_complete(&self) -> bool {
        self.data.blockers.is_empty()
    }

    /// Returns true for a complete report with no contacts, overlaps or point-image
    /// parameter components. False also covers incomplete reports.
    pub fn is_disjoint(&self) -> bool {
        self.is_complete()
            && self.data.contacts.is_empty()
            && self.data.overlaps.is_empty()
            && self.parameter_components().is_empty()
    }
}

impl CurveIntersectionTopology2 {
    /// Returns the complete contact result that generated this topology.
    pub fn result(&self) -> &CurveIntersectionResult2 {
        &self.data.result
    }

    /// Returns the first curve's exact pieces in traversal order.
    pub fn first(&self) -> &[Curve2] {
        &self.data.first
    }

    /// Returns the second curve's exact pieces in traversal order.
    pub fn second(&self) -> &[Curve2] {
        &self.data.second
    }
}

/// Lift local intersection cuts into the authored chart and split in traversal
/// order. A polynomial graph already uses its abscissa. Unknown spans are invalid
/// and undecided lifts block arrangement. Stream visits into a fallible
/// cut list and reserve the ordered output before transferring any piece.
pub(crate) fn split_curve(
    curve: &Curve2,
    parameters: impl Iterator<Item = (usize, CurveParameter2)>,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Curve2>> {
    let mut parameters = parameters.peekable();
    let family = curve.family();
    let operation = CurveOperation2::Arrangement;
    if parameters.peek().is_none() {
        return ExactCurveError::decided_for(
            operation,
            family,
            crate::storage::singleton(curve.clone()),
        );
    }
    // Selected polynomial branches already use the public abscissa.
    let spans = if curve.polynomial_branch().is_some() {
        None
    } else {
        Some(
            curve_support_intersection::spans(curve, policy)
                .map_err(|error| error.with_operation(operation))?,
        )
    };
    let invalid_span = || {
        ExactCurveError::invalid(
            operation,
            family,
            CurveError::Topology("an intersection cut references an unknown source span".into()),
        )
    };
    let mut cuts = ExactCurveError::decided_for(
        operation,
        family,
        crate::storage::workspace(parameters.size_hint().0),
    )?;
    for (span_index, local_parameter) in parameters {
        let parameter = if let Some(spans) = &spans {
            let span = spans.get(span_index).ok_or_else(invalid_span)?;
            let location = CurveLocation2 {
                span_index,
                span_range: span.chart.clone(),
                local_parameter,
            };
            ExactCurveError::decided_for(
                operation,
                family,
                location
                    .parameter_with_policy(policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
            )?
        } else if span_index == 0 {
            local_parameter
        } else {
            return Err(invalid_span());
        };
        ExactCurveError::decided_for(
            operation,
            family,
            crate::storage::push(&mut cuts, parameter),
        )?;
    }
    let pieces = curve
        .split_at_parameters(cuts, policy)
        .map_err(|error| error.with_operation(operation))?;
    let mut result =
        ExactCurveError::decided_for(operation, family, crate::storage::workspace(pieces.len()))?;
    result.extend(pieces.into_iter().map(|(_, curve)| curve));
    Ok(result)
}

/// Find the first contact with the same pair of authored parameters. Stop on an
/// unresolved comparison so a possible duplicate cannot become another visit.
fn matching_contact_index(
    contacts: &[CurveIntersectionContact2],
    candidate: &CurveIntersectionContact2,
    policy: &CurveContext,
) -> Classification<Option<usize>> {
    crate::policy::classify_with_work(|| {
        for (index, existing) in contacts.iter().enumerate() {
            match same_contact(existing, candidate, policy) {
                Classification::Decided(true) => return Classification::Decided(Some(index)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }
        Classification::Decided(None)
    })
}

/// Compare both visits independently. A proved difference on either operand
/// distinguishes the pair before a permitted terminal can decide the other
/// comparison. Work and storage refusals stop the search.
fn same_contact(
    first: &CurveIntersectionContact2,
    second: &CurveIntersectionContact2,
    policy: &CurveContext,
) -> Classification<bool> {
    crate::classify::all_required(
        [
            (&first.first, &second.first),
            (&first.second, &second.second),
        ],
        policy,
        |(a, b), context| same_curve_parameter(a, b, context),
    )
}

/// Compare local cuts within one chart. Across charts, first exclude strictly
/// separated increasing spans, then lift both cuts to the authored parameter to
/// recognize a shared seam. A refused comparison or lift blocks the search
/// even if the other operand could distinguish the contacts.
fn same_curve_parameter(
    first: &CurveLocation2,
    second: &CurveLocation2,
    policy: &CurveContext,
) -> Classification<bool> {
    if first == second {
        return Classification::Decided(true);
    }
    if first.span_index == second.span_index && first.span_range == second.span_range {
        return crate::policy::classify_resource_errors(
            first
                .local_parameter
                .same_value(&second.local_parameter, policy),
        )
        .unwrap_or(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let (first_start, first_end) = first.span_range.endpoints();
    let (second_start, second_end) = second.span_range.endpoints();
    if compare_reals(first_start, first_end, policy) == Some(std::cmp::Ordering::Less)
        && compare_reals(second_start, second_end, policy) == Some(std::cmp::Ordering::Less)
        && (matches!(
            compare_reals(first_end, second_start, policy),
            Some(std::cmp::Ordering::Less)
        ) || matches!(
            compare_reals(second_end, first_start, policy),
            Some(std::cmp::Ordering::Less)
        ))
    {
        return Classification::Decided(false);
    }
    let lift = |location: &CurveLocation2| {
        crate::policy::classify_resource_errors(location.parameter_with_policy(policy))
            .unwrap_or(Classification::Uncertain(UncertaintyReason::Ordering))
    };
    let first = lift(first);
    if let Classification::Uncertain(reason) = first
        && reason.is_resource_failure()
    {
        return Classification::Uncertain(reason);
    }
    let (first, second) = match first.zip(lift(second)) {
        Classification::Decided(pair) => pair,
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    };
    crate::policy::classify_resource_errors(first.same_value(&second, policy))
        .unwrap_or(Classification::Uncertain(UncertaintyReason::Ordering))
}

/// Native dispatch, retained intersection evidence and retries across work and
/// policy scopes.
#[cfg(test)]
mod native_dispatch_tests {
    use super::*;
    use crate::{CircularArc2, LineSeg2, QuadraticBezier2};

    /// Build an exact integer point for native line and circle fixtures.
    fn point(x: i8, y: i8) -> Point2 {
        Point2::from_values(x, y)
    }

    /// A denied table build cannot leave a sticky blocker in a prepared
    /// context. Retry the same homogeneous spans in opposite orientations.
    #[test]
    fn rational_pair_table_refuses_work_before_retaining_a_map() {
        let a = crate::test_support::weighted_cubic();
        let b = a.reversed().unwrap();
        let first = Curve2::try_from(a.clone()).unwrap();
        let second = Curve2::try_from(b.clone()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let prepare = || {
                prepare_rational_pairs(
                    &first,
                    &second,
                    std::slice::from_ref(&a),
                    std::slice::from_ref(&b),
                    &policy,
                    None,
                    None,
                )
            };
            crate::test_support::after_denial(|| {
                assert!(matches!(prepare(), Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted
                    && blocker.operation() == CurveOperation2::Intersection
                    && blocker.family() == Some(first.family())
                    && blocker.counterpart_family() == Some(second.family())));
            });
            let table = prepare().unwrap();
            let [PreparedRationalPair::Rational(context)] = &table[..] else {
                panic!("one rational pair")
            };
            let report = context.try_contacts().unwrap();
            let RationalBezierIntersectionContacts2::Overlap(overlap) = report.as_ref() else {
                panic!("one common image")
            };
            assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
        }
    }

    /// The native line solver can finish without requesting another
    /// refinement. A refused scope must still stop preparation itself.
    #[test]
    fn native_pair_preparation_denial_and_retry() {
        let a = Curve2::try_from(LineSeg2::try_new(point(-1, 0), point(1, 0)).unwrap()).unwrap();
        let b = Curve2::try_from(LineSeg2::try_new(point(0, -1), point(0, 1)).unwrap()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let prepare = || CurveIntersectionContext::try_new(&a, &b, &policy);
            crate::test_support::after_denial(|| {
                assert!(matches!(prepare(), Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted
                    && blocker.operation() == CurveOperation2::Intersection
                    && blocker.family() == Some(a.family())
                    && blocker.counterpart_family() == Some(b.family())));
            });
            let result = prepare().unwrap().result().unwrap();
            assert!(result.is_complete());
            let [contact] = result.contacts() else {
                panic!("one crossing at the origin")
            };
            assert_eq!(contact.point(), &CurvePoint2::from(point(0, 0)));
            assert!(contact.is_certified_transverse());
        }
    }

    /// The two closed boxes touch only at the origin. Exhaustion must
    /// not turn a denied bounds or incidence proof into a geometric miss.
    #[test]
    fn singleton_proof_denial_and_retry() {
        let a = Curve2::try_from(LineSeg2::try_new(point(-1, 0), point(0, 0)).unwrap()).unwrap();
        let b = Curve2::try_from(LineSeg2::try_new(point(0, 0), point(0, 1)).unwrap()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || certified_singleton_aabb_intersection(&a, &b, &policy);
            crate::test_support::after_denial(|| {
                assert!(matches!(query(), Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted));
            });
            let result = query().unwrap().expect("the two endpoints coincide");
            assert!(result.is_complete());
            let [contact] = result.contacts() else {
                panic!("one endpoint contact")
            };
            assert_eq!(contact.point(), &CurvePoint2::from(point(0, 0)));
            assert_eq!(
                contact.first().local_parameter().scalar(),
                Some(&Real::one())
            );
            assert_eq!(
                contact.second().local_parameter().scalar(),
                Some(&Real::zero())
            );
        }
    }

    /// An empty candidate table and a structural match both need permission
    /// to publish their decision. Neither outcome changes on a fresh retry.
    #[test]
    fn contact_search_denial_and_retry() {
        let location = CurveLocation2::new(
            0,
            CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
            Real::zero().into(),
        );
        let contact = CurveIntersectionContact2 {
            first: location.clone(),
            second: location,
            point: point(0, 0).into(),
            certified_transverse: false,
            tangent_cross_sign: None,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (table, expected) in [(&[][..], None), (std::slice::from_ref(&contact), Some(0))] {
                let query = || matching_contact_index(table, &contact, &policy);
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        query(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                });
                assert_eq!(query(), Classification::Decided(expected));
            }
        }
    }

    /// Refuse either uncut side after disjoint evidence is cached. The
    /// same context must return both original pieces on a fresh attempt.
    #[test]
    fn intersection_report_retries_disjoint_topology() {
        let first = Curve2::try_from(LineSeg2::try_new(point(0, 0), point(2, 0)).unwrap()).unwrap();
        let second =
            Curve2::try_from(LineSeg2::try_new(point(0, 1), point(2, 1)).unwrap()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let context = CurveIntersectionContext::try_new(&first, &second, &policy).unwrap();
            assert!(context.result().unwrap().is_disjoint());
            for skip in [0, 1] {
                let refused =
                    crate::storage::with_refused_workspace(1, skip, || context.topology());
                assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Arrangement && b.family() == Some(CurveFamily2::Line)
                    && b.reason() == UncertaintyReason::StorageUnavailable));
                let topology = context.topology().unwrap();
                assert!(topology.result().is_disjoint());
                assert_eq!(topology.first(), std::slice::from_ref(&first));
                assert_eq!(topology.second(), std::slice::from_ref(&second));
                let copy = topology.clone();
                assert_eq!(copy.first().as_ptr(), topology.first().as_ptr());
                assert_eq!(copy.second().as_ptr(), topology.second().as_ptr());
            }
        }
    }

    /// Two unit-weight diagonals cross once. Deny materialization after
    /// preparation, then check the same context cold, warm and cloned.
    #[test]
    fn intersection_report_retries_a_refused_crossing() {
        let diagonal = |y: i8| {
            Curve2::try_from(
                RationalBezier2::try_new(vec![point(0, y), point(2, 2 - y)], vec![Real::one(); 2])
                    .unwrap(),
            )
            .unwrap()
        };
        let (first, second) = (diagonal(0), diagonal(2));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let context = CurveIntersectionContext::try_new(&first, &second, &policy).unwrap();
            // One support table per side, then candidate and admitted visit.
            for skip in 0..4 {
                let refused = crate::storage::with_refused_workspace(1, skip, || context.result());
                assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == CurveOperation2::Intersection
                    && b.family() == Some(first.family())
                    && b.counterpart_family() == Some(second.family())));
                assert!(context.data.result.get().is_none());
            }
            let result = context.result().unwrap();
            assert!(result.is_complete());
            assert_eq!(result.span_pair_count(), 1);
            assert_eq!(result.contacts().len(), 1);
            assert_eq!(
                result.contacts()[0].point(),
                &CurvePoint2::from(point(1, 1))
            );
            assert_eq!(
                result.contacts().as_ptr(),
                result.clone().contacts().as_ptr()
            );
            assert_eq!(
                result.contacts().as_ptr(),
                context.result().unwrap().contacts().as_ptr()
            );
        }
    }

    /// Retry refused storage and cancellation on the same batch. Once
    /// admitted, the same discovery slot and context must also recover
    /// from denial of the first algebraic promotion.
    #[test]
    fn self_intersection_batch_retries_the_same_context_after_budget_denial() {
        let source = crate::CubicBezier2::new(point(0, 0), point(1, 4), point(3, -4), point(4, 0))
            .parallel_left((Real::one() / Real::from(2)).unwrap())
            .unwrap();
        let range = crate::BezierParameterRange2::try_new(
            crate::BezierParameter2::Exact(Real::zero()),
            crate::BezierParameter2::Exact((Real::one() / Real::from(16)).unwrap()),
        )
        .unwrap();
        let curve = Curve2::try_analytic_parallel(source, range).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut batch = CurveIntersectionBatchCache::default();
            let prepare = |batch: &mut CurveIntersectionBatchCache| {
                CurveIntersectionContext::new_self(&curve, &policy, batch)
            };
            let refused = crate::storage::with_refused_workspace(1, 0, || prepare(&mut batch));
            assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Intersection
                && b.family() == Some(curve.family()) && b.counterpart_family() == Some(curve.family())));
            assert!(batch.unit_parallel_self_intersections.is_empty());
            let token = crate::CancellationToken::new();
            let cancelled = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result =
                        crate::storage::interrupt_workspace(1, 0, Some(token.clone()), || {
                            prepare(&mut batch)
                        });
                    assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                        if b.reason() == UncertaintyReason::BudgetExhausted));
                },
            );
            assert_eq!(
                cancelled.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert!(batch.unit_parallel_self_intersections.is_empty());
            let context = prepare(&mut batch).unwrap();
            let budget = crate::WorkBudget {
                refinements: 4096,
                promotions: 0,
            };
            let denied = crate::evaluate_with_budget(policy.predicate_policy(), budget, || {
                assert!(
                    matches!(context.result(), Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::AlgebraicPromotion
            );
            let unit = &batch.unit_parallel_self_intersections[0];
            assert!(
                unit.result.get().is_none(),
                "batch cached a denied unit query"
            );
            assert!(
                context.data.result.get().is_none(),
                "context cached a denied pair query"
            );
            let result = context.result().unwrap();
            assert!(result.is_complete());
            assert!(result.contacts().is_empty());
            let whole = unit.result().unwrap();
            assert!(whole.is_complete());
            let [contact] = whole.contacts() else {
                panic!("expected one whole-unit contact");
            };
            assert!(matches!(
                contact.tangent_cross_sign(),
                Some(hyperreal::RealSign::Negative | hyperreal::RealSign::Positive)
            ));
            assert!(std::ptr::eq(
                context.result_view().unwrap().as_ref(),
                context.result_view().unwrap().as_ref()
            ));
        }
    }

    /// Storage refusal leaves the slot cold even outside a work scope. A later
    /// terminal-qualified result records the same certainty on cold and warm reads.
    #[test]
    fn intersection_cell_retries_storage_and_replays_terminal_certainty() {
        let cell = IntersectionEvidenceCell::new();
        let policy = CurveContext::APPROXIMATE_512;
        let families = [CurveFamily2::AnalyticParallel; 2];
        let blocker = ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            families[0],
            families[1],
            UncertaintyReason::StorageUnavailable,
        );
        assert_eq!(
            intersection_evidence(&cell, &policy, || families, || Err(blocker.clone())),
            Err(blocker)
        );
        assert!(cell.get().is_none());
        for warm in [false, true] {
            let observed = resolve_certified_value(&policy, |_| {
                intersection_evidence(
                    &cell,
                    &policy,
                    || families,
                    || {
                        assert!(!warm);
                        policy.observe_approximate_512();
                        Ok(7)
                    },
                )
            });
            assert_eq!(observed.certainty, CurveCertainty::Approximate512Consumed);
            assert_eq!(observed.value.as_deref(), Ok(&7));
        }
        let suppressed = policy.strict_predicate_pass(|| {
            intersection_evidence(
                &cell,
                &policy,
                || families,
                || panic!("the warm entry is already populated"),
            )
        });
        assert!(
            matches!(suppressed, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
        );
        let independent = resolve_certified_value(&policy, |_| 11);
        assert_eq!(independent.certainty, CurveCertainty::Certified);
    }

    /// A cold strict subpass cannot publish its unresolved sign as the answer
    /// for the enclosing approximate query. Only that later read consumes a terminal.
    #[test]
    fn intersection_cell_retries_after_a_temporarily_strict_read() {
        let policy = CurveContext::APPROXIMATE_512;
        let zero = crate::test_support::terminally_unresolved_zero();
        for bounded in [false, true] {
            let cell = IntersectionEvidenceCell::new();
            let read = || {
                intersection_evidence(
                    &cell,
                    &policy,
                    || [CurveFamily2::RationalBezier; 2],
                    || {
                        crate::classify::real_sign(&zero, &policy).ok_or_else(|| {
                            ExactCurveError::blocked(
                                CurveOperation2::Intersection,
                                CurveFamily2::RationalBezier,
                                UncertaintyReason::RealSign,
                            )
                        })
                    },
                )
                .map(|value| *value)
            };
            let first = if bounded {
                policy.bounded_exact_predicate_pass(read)
            } else {
                policy.strict_predicate_pass(read)
            };
            assert!(
                matches!(first, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::RealSign)
            );
            for _ in 0..2 {
                let report = resolve_certified_operation(&policy, |_| read()).unwrap();
                assert_eq!(report.value, hyperreal::RealSign::Zero);
                assert_eq!(report.certainty, CurveCertainty::Approximate512Consumed);
            }
        }
    }

    /// A bounded sign query may return a successful report with its sign still unknown.
    /// Preserve that report for its caller while allowing ordinary discovery to finish.
    /// A cached retry consumes its qualification within a fresh observation,
    /// leaving unrelated operations on the same thread under their original policy.
    #[test]
    fn bounded_intersection_cell_returns_partial_evidence_without_publishing_it() {
        let policy = CurveContext::APPROXIMATE_512;
        let cell = IntersectionEvidenceCell::new();
        let zero = crate::test_support::terminally_unresolved_zero();
        let read = || {
            intersection_evidence(
                &cell,
                &policy,
                || [CurveFamily2::RationalBezier; 2],
                || Ok(crate::classify::real_sign(&zero, &policy)),
            )
        };
        assert_eq!(*policy.bounded_exact_predicate_pass(read).unwrap(), None);
        assert!(cell.get().is_none());
        let observed = resolve_certified_operation(&policy, |_| read()).unwrap();
        assert_eq!(*observed.value, Some(hyperreal::RealSign::Zero));
        assert_eq!(observed.certainty, CurveCertainty::Approximate512Consumed);
        let token = crate::CancellationToken::new();
        token.cancel();
        let cancelled = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert!(
                    matches!(read(), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let prior = policy.retained_object_policy();
        let retry = crate::test_support::qualified_observation(read).unwrap();
        assert!(matches!(retry, std::borrow::Cow::Borrowed(_)));
        assert_eq!(*retry, Some(hyperreal::RealSign::Zero));
        assert_eq!(policy.retained_object_policy(), prior);
    }

    /// The ambiguous semicircle requires an approximate terminal. Each read of its
    /// prepared intersection reports that fact in a fresh operation scope.
    #[test]
    fn prepared_semicircle_replays_terminal_certainty_on_each_read() {
        let arc = Curve2::try_from(
            CircularArc2::try_from_center(
                point(3, 0),
                point(3, 2),
                Point2::new(
                    Real::from(3) + crate::test_support::terminally_unresolved_zero(),
                    Real::one(),
                ),
                false,
            )
            .unwrap(),
        )
        .unwrap();
        let line = Curve2::try_from(LineSeg2::try_new(point(2, 1), point(5, 1)).unwrap()).unwrap();
        let policy = CurveContext::APPROXIMATE_512;
        let prepared = resolve_certified_operation(&policy, |p| {
            CurveIntersectionContext::try_new(&arc, &line, p)
        })
        .unwrap();
        for _ in 0..2 {
            let read = resolve_certified_operation(&policy, |_| prepared.value.result()).unwrap();
            assert!(read.value.is_complete());
            assert_eq!(read.value.contacts().len(), 1);
            assert_eq!(read.certainty, CurveCertainty::Approximate512Consumed);
        }
        let independent = resolve_certified_operation(&policy, |_| {
            CurveIntersectionContext::try_new(&line, &line, &policy)
        })
        .unwrap();
        let read = resolve_certified_operation(&policy, |_| independent.value.result()).unwrap();
        assert_eq!(read.certainty, CurveCertainty::Certified);
    }

    /// Count overflow and an unaddressable element layout both retain the
    /// ordered families. An empty product requires no storage.
    #[test]
    fn span_pair_storage_checks_counts_and_element_layout() {
        let families = [CurveFamily2::RationalBezier, CurveFamily2::Nurbs];
        for counts in [[usize::MAX, 2], [usize::MAX, 1]] {
            assert!(matches!(reserve_rational_pairs(counts, families),
                Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::Intersection
                    && b.family() == Some(families[0]) && b.counterpart_family() == Some(families[1])
                    && b.reason() == UncertaintyReason::StorageUnavailable));
        }
        assert!(
            reserve_rational_pairs([usize::MAX, 0], families)
                .unwrap()
                .is_empty()
        );
        assert_eq!(
            checked_span_pair_count([usize::MAX, 1], families),
            Ok(usize::MAX)
        );
        assert!(reserve_rational_pairs([2, 3], families).unwrap().capacity() >= 6);
    }

    /// Check oriented line and circle tangent signs after reversing traversal or
    /// swapping operands. Structural proofs must survive a zero allowance for
    /// refinement and promotion.
    #[test]
    fn native_contacts_retain_exact_oriented_tangent_facts() {
        use hyperreal::RealSign;
        let policy = CurveContext::STRICT;
        for center in [
            point(0, 0),
            Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap()),
        ] {
            let point = |x: i8, y: i8| center.translated(Real::from(x), Real::from(y));
            let line = |a, b| LineSeg2::try_new(a, b).unwrap();
            let arc = CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false)
                .unwrap();
            let gap = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
            let near = center.translated(Real::one() - &gap, Real::zero());
            let outside = center.translated(Real::one() + &gap, Real::zero());
            let outside_line = Curve2::try_from(line(
                outside.translated(Real::zero(), Real::from(-1)),
                outside.translated(Real::zero(), Real::one()),
            ))
            .unwrap();
            let arc_curve = Curve2::try_from(arc.clone()).unwrap();
            let absent =
                CurveIntersectionContext::try_new(&outside_line, &arc_curve, &policy).unwrap();
            assert!(absent.result().unwrap().contacts().is_empty());
            let cases = [
                (
                    Curve2::try_from(line(point(-1, 0), point(0, 0))).unwrap(),
                    Curve2::try_from(line(point(0, 0), point(0, 1))).unwrap(),
                    RealSign::Positive,
                ),
                (
                    Curve2::try_from(line(point(-1, 0), point(0, 0))).unwrap(),
                    Curve2::try_from(line(point(0, 0), point(1, 0))).unwrap(),
                    RealSign::Zero,
                ),
                (
                    Curve2::try_from(
                        QuadraticBezier2::from_line_segment(line(point(0, 0), point(2, 0)))
                            .unwrap(),
                    )
                    .unwrap(),
                    Curve2::try_from(arc.clone()).unwrap(),
                    RealSign::Positive,
                ),
                (
                    Curve2::try_from(line(point(1, -1), point(1, 1))).unwrap(),
                    Curve2::try_from(arc.clone()).unwrap(),
                    RealSign::Zero,
                ),
                (
                    Curve2::try_from(line(
                        near.translated(Real::zero(), Real::from(-1)),
                        near.translated(Real::zero(), Real::one()),
                    ))
                    .unwrap(),
                    Curve2::try_from(arc).unwrap(),
                    RealSign::Positive,
                ),
            ];
            for (first, second, expected) in cases {
                for reversed in [false, true] {
                    let second = if reversed {
                        second.reversed().unwrap()
                    } else {
                        second.clone()
                    };
                    for swapped in [false, true] {
                        let (a, b) = if swapped {
                            (&second, &first)
                        } else {
                            (&first, &second)
                        };
                        let context = CurveIntersectionContext::try_new(a, b, &policy).unwrap();
                        assert!(matches!(
                            context.data.dispatch,
                            CurveIntersectionDispatch::NativeLine(_)
                                | CurveIntersectionDispatch::NativeLineArc { .. }
                        ));
                        let result = if matches!(
                            context.data.dispatch,
                            CurveIntersectionDispatch::NativeLine(_)
                        ) {
                            let attempt = crate::evaluate_with_budget(
                                policy.predicate_policy(),
                                crate::WorkBudget::ZERO,
                                || context.result(),
                            );
                            assert_eq!(attempt.usage.refinements, 0);
                            assert_eq!(attempt.usage.promotions, 0);
                            attempt.result.unwrap().certified().unwrap().unwrap()
                        } else {
                            context.result().unwrap()
                        };
                        assert!(result.is_complete() && result.overlaps().is_empty());
                        let [contact] = result.contacts() else {
                            panic!("one finite native contact");
                        };
                        let expected = if reversed ^ swapped {
                            match expected {
                                RealSign::Positive => RealSign::Negative,
                                RealSign::Negative => RealSign::Positive,
                                RealSign::Zero => RealSign::Zero,
                            }
                        } else {
                            expected
                        };
                        assert_eq!(contact.tangent_cross_sign(), Some(expected));
                        assert_eq!(
                            contact.is_certified_transverse(),
                            expected != RealSign::Zero
                        );
                    }
                }
            }
        }
    }

    /// Degree elevation must preserve native line dispatch and both midpoint
    /// parameters of the crossing.
    #[test]
    fn degree_elevated_affine_lines_keep_native_pair_dispatch() {
        let horizontal = Curve2::try_from(
            QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap(),
            )
            .unwrap(),
        )
        .unwrap();
        let vertical = Curve2::try_from(
            QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(point(2, -2), point(2, 2)).unwrap(),
            )
            .unwrap(),
        )
        .unwrap();
        let context =
            CurveIntersectionContext::try_new(&horizontal, &vertical, &CurveContext::STRICT)
                .unwrap();

        assert!(matches!(
            context.data.dispatch,
            CurveIntersectionDispatch::NativeLine(_)
        ));
        let result = context.result().unwrap();
        assert!(result.is_complete());
        assert_eq!(result.contacts().len(), 1);
        assert!(result.overlaps().is_empty());
        assert_eq!(
            result.contacts()[0]
                .first()
                .parameter_with_policy(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(r!(1 / 2).into())
        );
        assert_eq!(
            result.contacts()[0]
                .second()
                .parameter_with_policy(&CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(r!(1 / 2).into())
        );
    }

    /// Antipodal vertical radii give a certified support even when the center has a symbolic abscissa.
    fn upper_to_lower_semicircle(x: Real, radius: i32) -> Curve2 {
        Curve2::try_from(
            CircularArc2::try_from_center(
                Point2::new(x.clone(), Real::from(radius)),
                Point2::new(x.clone(), Real::from(-radius)),
                Point2::new(x, Real::zero()),
                false,
            )
            .unwrap(),
        )
        .unwrap()
    }

    /// A refused point at a crossing belongs to both operands. Retry
    /// the same segments and the semicircle in both dispatch orders.
    #[test]
    fn prepared_regression_line_families() {
        let line = Curve2::try_from(LineSeg2::try_new(point(-2, 0), point(2, 0)).unwrap()).unwrap();
        let vertical =
            Curve2::try_from(LineSeg2::try_new(point(0, -2), point(0, 2)).unwrap()).unwrap();
        let arc = upper_to_lower_semicircle(Real::zero(), 1);
        for other in [&vertical, &arc] {
            for (first, second) in [(&line, other), (other, &line)] {
                for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                    let query = || first.intersect_curve_with_policy(second, &policy);
                    let refusal = Point2::refuse_storage(0, query);
                    assert!(
                        matches!(&refusal, Err(ExactCurveError::Blocked(b))
                        if b.reason()  ==  UncertaintyReason::StorageUnavailable
                        && b.operation()  ==  CurveOperation2::Intersection
                        && b.family()  ==  Some(first.family())
                        && b.counterpart_family()  ==  Some(second.family())),
                        "{refusal:?}"
                    );
                    let report = query().unwrap().value;
                    assert!(report.is_complete());
                    assert_eq!(report.contacts().len(), 1);
                }
            }
        }
    }

    /// Tangency at (1,0) is outside the second sweep. An unresolved
    /// end of the first arc must not consume a terminal for that miss.
    #[test]
    fn prepared_regression_sweep_exclusion() {
        let a = CircularArc2::try_from_center(
            point(0, -1),
            Point2::new(
                Real::one(),
                crate::test_support::terminally_unresolved_zero(),
            ),
            point(0, 0),
            false,
        )
        .unwrap();
        let b =
            CircularArc2::try_from_center(point(3, 0), point(2, 1), point(2, 0), false).unwrap();
        let a = Curve2::try_from(a).unwrap();
        let b = Curve2::try_from(b).unwrap();
        for (first, second) in [(&a, &b), (&b, &a)] {
            let mut batch = CurveIntersectionBatchCache::default();
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for cache in [None, Some(&mut batch)] {
                    let result = resolve_certified_operation(&policy, |p| {
                        native_arc_intersection(first, second, p, cache)
                    })
                    .unwrap();
                    assert!(
                        matches!(result.value, Some(NativeArcIntersectionDispatch::Points { points, .. }) if points.is_empty())
                    );
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                }
            }
        }
    }

    /// A single native quadrant still needs an owned list of span
    /// indices. A failed reservation must leave the chart reusable.
    #[test]
    fn prepared_regression_single_span_storage() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        let curve = Curve2::try_from(arc.clone()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let locate = || arc_span_indices_for_point(&curve, &arc, arc.start(), &policy);
            assert_eq!(locate().unwrap(), [0]);
            crate::test_support::assert_storage_blocker(
                crate::storage::refuse_workspace_for::<usize, _>(1, locate),
                CurveOperation2::Intersection,
            );
            assert_eq!(locate().unwrap(), [0]);
        }
    }

    /// Both promoted quadrants own a shared seam. Refusal to retain
    /// the first visit cannot yield a partial cut list.
    #[test]
    fn prepared_regression_seam_storage() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap();
        let curve = Curve2::try_from(arc.clone()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let locate = || arc_span_indices_for_point(&curve, &arc, &point(0, 1), &policy);
            assert_eq!(locate().unwrap(), [0, 1]);
            crate::test_support::assert_storage_blocker(
                crate::storage::interrupt_growth::<usize, _>(0, None, locate),
                CurveOperation2::Intersection,
            );
            assert_eq!(locate().unwrap(), [0, 1]);
        }
    }

    /// Refusal of a tangent point belongs to the ordered support
    /// pair, including when the relation is computed for a batch.
    #[test]
    fn prepared_regression_contact_families() {
        let a = upper_to_lower_semicircle(Real::zero(), 1);
        let b = upper_to_lower_semicircle(Real::from(2), 1);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut batch = CurveIntersectionBatchCache::default();
            for cache in [None, Some(&mut batch)] {
                let err =
                    Point2::refuse_storage(0, || native_arc_intersection(&a, &b, &policy, cache));
                assert!(
                    matches!(err, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == CurveOperation2::Intersection && b.family() == Some(CurveFamily2::CircularArc)
                    && b.counterpart_family() == Some(CurveFamily2::CircularArc))
                );
            }
            assert!(batch.circular_support_relations.is_empty());
            assert!(
                matches!(native_arc_intersection(&a, &b, &policy, Some(&mut batch)).unwrap(),
                Some(NativeArcIntersectionDispatch::Points { points, .. }) if points.is_empty())
            );
            assert_eq!(batch.circular_support_relations.len(), 1);
        }
    }

    /// The nested pair excludes contact without resolving its symbolic
    /// center difference. Both prepared representations must allow strict
    /// replay of that negative proof, even after a provisional request.
    #[test]
    fn circle_regression_prepared_nested() {
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second =
            upper_to_lower_semicircle(crate::test_support::terminally_unresolved_zero(), 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let pair = resolve_certified_operation(&policy, |p| {
                CurveIntersectionContext::try_new(&first, &second, p)
            })
            .unwrap();
            assert_eq!(pair.certainty, CurveCertainty::Certified);
            let spans = |curve: &Curve2| {
                curve
                    .rational_evaluators_for_operation(&policy, CurveOperation2::Intersection)
                    .unwrap()[0]
                    .clone()
            };
            let a = spans(&first);
            let b = spans(&second);
            let rational = resolve_certified_operation(&policy, |p| {
                RationalBezierIntersectionContext::try_new(&a, &b, p)
            })
            .unwrap();
            assert_eq!(rational.certainty, CurveCertainty::Certified);
            policy.strict_predicate_pass(||{
                let view=pair.value.result_view().unwrap();
                assert!(view.is_complete() && view.contacts().is_empty());
                assert!(matches!(rational.value.try_contacts().unwrap().as_ref(),
                    crate::rational_bezier_general::RationalBezierIntersectionContacts2::NoIntersection));
            });
            for _ in 0..2 {
                let report = resolve_certified_operation(&policy, |_| pair.value.result()).unwrap();
                assert!(report.value.is_complete());
                assert!(report.value.contacts().is_empty());
                assert_eq!(report.certainty, CurveCertainty::Certified);
                let contacts =
                    resolve_certified_operation(&policy, |_| rational.value.try_contacts())
                        .unwrap();
                assert!(matches!(contacts.value.as_ref(),
                    crate::rational_bezier_general::RationalBezierIntersectionContacts2::NoIntersection));
                assert_eq!(contacts.certainty, CurveCertainty::Certified);
            }
        }
    }

    /// The unit circles touch at (1,0), outside the first left semicircle.
    /// Preparing the empty pair consumes a terminal tangency decision.
    #[test]
    fn prepared_disjoint_circles_keep_the_certainty_of_preparation() {
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second = upper_to_lower_semicircle(
            Real::from(2) + crate::test_support::terminally_unresolved_zero(),
            1,
        );
        let policy = CurveContext::APPROXIMATE_512;
        let prepared = resolve_certified_operation(&policy, |p| {
            CurveIntersectionContext::try_new(&first, &second, p)
        })
        .unwrap();
        assert_eq!(prepared.certainty, CurveCertainty::Approximate512Consumed);
        let suppressed = policy.strict_predicate_pass(|| prepared.value.result_view());
        assert!(
            matches!(suppressed, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
        );
        // Work denial precedes both strict rejection and replay of
        // the preparation receipt. No terminal is observed on refusal.
        crate::test_support::after_denial(|| {
            let read = || prepared.value.result_view();
            let refused = policy.strict_predicate_pass(read);
            assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted));
            let refused = resolve_certified_value(&policy, |_| read());
            assert!(matches!(refused.value, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted));
            assert_eq!(refused.certainty, CurveCertainty::Certified);
        });
        for _ in 0..2 {
            let report = resolve_certified_operation(&policy, |_| prepared.value.result()).unwrap();
            assert!(report.value.is_complete());
            assert!(report.value.contacts().is_empty());
            assert_eq!(report.certainty, CurveCertainty::Approximate512Consumed);
        }
    }

    /// The upper left quadrants have touching boxes at x = -1. Their
    /// supporting circles touch internally at (1,0), outside both spans.
    /// Every read must carry the terminal tangency decision.
    #[test]
    fn rational_contact_replay_preserves_prepared_circle_certainty() {
        let policy = CurveContext::APPROXIMATE_512;
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second = upper_to_lower_semicircle(
            Real::from(-1) + crate::test_support::terminally_unresolved_zero(),
            2,
        );
        let spans = |curve: &Curve2| {
            curve
                .rational_evaluators_for_operation(&policy, CurveOperation2::Intersection)
                .unwrap()[0]
                .clone()
        };
        let first = spans(&first);
        let second = spans(&second);
        let prepared = resolve_certified_operation(&policy, |p| {
            RationalBezierIntersectionContext::try_new(&first, &second, p)
        })
        .unwrap();
        assert_eq!(prepared.certainty, CurveCertainty::Approximate512Consumed);
        assert!(
            matches!(policy.strict_predicate_pass(|| prepared.value.try_contacts()), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
        );
        // Work denial precedes both strict rejection and replay of
        // the preparation receipt. No terminal is observed on refusal.
        crate::test_support::after_denial(|| {
            let read = || prepared.value.try_contacts();
            let refused = policy.strict_predicate_pass(read);
            assert!(matches!(refused, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted));
            let refused = resolve_certified_value(&policy, |_| read());
            assert!(matches!(refused.value, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted));
            assert_eq!(refused.certainty, CurveCertainty::Certified);
        });
        for _ in 0..2 {
            let report =
                resolve_certified_operation(&policy, |_| prepared.value.try_contacts()).unwrap();
            assert_eq!(report.certainty, CurveCertainty::Approximate512Consumed);
            assert!(matches!(
                report.value.as_ref(),
                crate::rational_bezier_general::RationalBezierIntersectionContacts2::NoIntersection
            ));
        }
    }

    /// Reconstruct a quarter-circle endpoint whose y coordinate requires a terminal
    /// equality. A strict inverse on the same point keeps its undecided endpoint test.
    #[test]
    fn circular_point_batch_preserves_endpoint_policy() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        let spans = arc
            .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value();
        let curve = RationalBezier2::try_from(spans.spans()[0].curve()).unwrap();
        let endpoint = Point2::new(
            Real::one(),
            crate::test_support::terminally_unresolved_zero(),
        );
        let mut batch = CurveIntersectionBatchCache::default();
        for policy in [
            CurveContext::STRICT,
            CurveContext::APPROXIMATE_512,
            CurveContext::APPROXIMATE_512,
            CurveContext::STRICT,
        ] {
            let read = resolve_certified_operation(&policy, |p| {
                batch.circular_point_parameters(&curve, &endpoint, p)
            })
            .unwrap();
            if policy == CurveContext::STRICT {
                assert!(
                    matches!(read.value, Classification::Uncertain(_)),
                    "{read:?}"
                );
            } else {
                let Classification::Decided(parameters) = read.value else {
                    panic!("expected the start endpoint")
                };
                assert_eq!(parameters.len(), 1);
                // Comparing the reconstructed coordinate can itself
                // consume the terminal. Keep this observation local.
                let compared = resolve_certified_operation(&policy, |attempt| {
                    parameters[0].cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(Real::zero()),
                        attempt,
                    )
                })
                .unwrap();
                assert_eq!(
                    compared.value,
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
                assert_eq!(compared.certainty, CurveCertainty::Approximate512Consumed);
                assert_eq!(read.certainty, CurveCertainty::Approximate512Consumed);
            }
        }
    }

    /// Cancellation at publication leaves both circular caches retryable, on cold and warm reads.
    #[test]
    fn cancelled_circular_batch_retries_relation_and_point_inverse() {
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second = upper_to_lower_semicircle(Real::zero(), 2);
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        let policy = CurveContext::STRICT;
        let spans = arc
            .rational_bezier_decomposition_with_policy(&policy)
            .unwrap()
            .into_value();
        let curve = RationalBezier2::try_from(spans.spans()[0].curve()).unwrap();
        let endpoint = curve.start();
        let mut batch = CurveIntersectionBatchCache::default();
        for warm in [false, true] {
            let token = crate::CancellationToken::new();
            let denied = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    token.cancel();
                    let relation = batch.circular_support_relation(&first, &second, &policy);
                    assert!(
                        matches!(relation, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted),
                        "warm={warm}: {relation:?}"
                    );
                    assert_eq!(
                        batch
                            .circular_point_parameters(&curve, endpoint, &policy)
                            .unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(batch.circular_support_relations.len(), usize::from(warm));
            assert_eq!(batch.circular_point_parameters.len(), usize::from(warm));
            assert!(matches!(
                batch
                    .circular_support_relation(&first, &second, &policy)
                    .unwrap(),
                Some(CircleCircleRelation::Disjoint)
            ));
            let Classification::Decided(preimages) = batch
                .circular_point_parameters(&curve, endpoint, &policy)
                .unwrap()
            else {
                panic!("expected the certified start endpoint")
            };
            assert_eq!(&*preimages, &[BezierParameter2::Exact(Real::zero())]);
        }
    }

    /// The two unit circles have the same center up to a trigonometric identity.
    /// A terminal answer must not certify a later strict query or a warm approximate read.
    #[test]
    fn circular_batch_preserves_the_policy_of_a_concentricity_decision() {
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second =
            upper_to_lower_semicircle(crate::test_support::terminally_unresolved_zero(), 1);
        let mut batch = CurveIntersectionBatchCache::default();
        for policy in [
            CurveContext::APPROXIMATE_512,
            CurveContext::APPROXIMATE_512,
            CurveContext::STRICT,
            CurveContext::APPROXIMATE_512,
        ] {
            let read = resolve_certified_operation(&policy, |p| {
                batch.circular_support_relation(&first, &second, p)
            })
            .unwrap();
            if policy == CurveContext::STRICT {
                assert!(
                    matches!(read.value, Some(CircleCircleRelation::Uncertain { .. })),
                    "{read:?}"
                );
            } else {
                assert!(
                    matches!(read.value, Some(CircleCircleRelation::Coincident)),
                    "{read:?}"
                );
                assert_eq!(read.certainty, CurveCertainty::Approximate512Consumed);
            }
        }
    }

    /// First unit quadrant translated along the horizontal axis, with
    /// its circular support and rational parameterization intact.
    fn translated_quarter(x: i8) -> RationalBezier2 {
        let arc = CircularArc2::try_from_center(point(x + 1, 0), point(x, 1), point(x, 0), false)
            .unwrap();
        let spans = arc.rational_bezier_decomposition().unwrap();
        RationalBezier2::try_from(spans.spans()[0].curve()).unwrap()
    }

    /// A pair of disjoint unit circles needs its span count but no
    /// inverse charts. Save the refusal for the first actual evaluation.
    #[test]
    fn prepared_regression_unneeded_evaluator() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = upper_to_lower_semicircle(Real::zero(), 1);
            let second = upper_to_lower_semicircle(Real::from(4), 1);
            let context = CurveIntersectionContext::try_new(&first, &second, &policy).unwrap();
            let evaluate =
                || first.rational_evaluators_for_operation(&policy, CurveOperation2::Evaluation);
            let refusal = crate::storage::refuse_workspace_for::<RationalBezier2, _>(2, || {
                let report = context.result().unwrap();
                assert!(report.is_disjoint());
                assert!(report.is_complete());
                assert_eq!(report.span_pair_count(), 4);
                evaluate()
            });
            crate::test_support::assert_storage_blocker(refusal, CurveOperation2::Evaluation);
            assert_eq!(evaluate().unwrap().len(), 2);
            let topology = context.topology().unwrap();
            assert_eq!(topology.first(), std::slice::from_ref(&first));
            assert_eq!(topology.second(), std::slice::from_ref(&second));
        }
    }

    /// A denied preparation must not return even an empty span table.
    /// A refused allocation retains both families in operand order.
    #[test]
    fn prepared_regression_table_refusal() {
        let families = [CurveFamily2::RationalBezier, CurveFamily2::Nurbs];
        let reserve = || reserve_rational_pairs([2, 3], families);
        crate::test_support::after_denial(|| {
            for counts in [[0, 3], [2, 3]] {
                assert!(
                    matches!(reserve_rational_pairs(counts, families), Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted && b.family() == Some(families[0])
                    && b.counterpart_family() == Some(families[1]))
                );
            }
        });
        // The empty product must leave the fault for an explicit request.
        crate::storage::refuse_workspace_for::<PreparedRationalPair, _>(0, || {
            assert!(reserve_rational_pairs([0, 3], families).unwrap().is_empty());
            assert!(matches!(
                crate::storage::workspace::<PreparedRationalPair>(0),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        });
        let failed = crate::storage::refuse_workspace_for::<PreparedRationalPair, _>(6, reserve);
        assert!(matches!(failed,
                Err(ExactCurveError::Blocked(b)) if b.family() == Some(families[0])
                && b.counterpart_family() == Some(families[1])
                && b.operation() == CurveOperation2::Intersection
                && b.reason() == UncertaintyReason::StorageUnavailable));
        let token = crate::CancellationToken::new();
        let denied = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = crate::storage::interrupt_workspace_for::<PreparedRationalPair, _>(
                    6,
                    0,
                    Some(token.clone()),
                    reserve,
                );
                assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted
                    && b.family() == Some(families[0])
                    && b.counterpart_family() == Some(families[1])));
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert!(reserve().unwrap().capacity() >= 6);
    }

    /// A precomputed tangent point equals the first endpoint through
    /// angle addition. The other chart's box already excludes it. A
    /// strict batch row may be inconclusive without using a terminal.
    #[test]
    fn prepared_regression_batch_exclusion() {
        let a = translated_quarter(0);
        let b = translated_quarter(2);
        let first = Curve2::try_from(a.clone()).unwrap();
        let second = Curve2::try_from(b.clone()).unwrap();
        let relation = CircleCircleRelation::Tangent {
            point: Point2::new(
                Real::one(),
                crate::test_support::terminally_unresolved_zero(),
            ),
        };
        let mut cache = CurveIntersectionBatchCache::default();
        for policy in [
            CurveContext::STRICT,
            CurveContext::APPROXIMATE_512,
            CurveContext::APPROXIMATE_512,
            CurveContext::STRICT,
        ] {
            for (first, second, a, b) in [(&first, &second, &a, &b), (&second, &first, &b, &a)] {
                let result = resolve_certified_operation(&policy, |p| {
                    prepare_rational_pairs(
                        first,
                        second,
                        std::slice::from_ref(a),
                        std::slice::from_ref(b),
                        p,
                        Some(&relation),
                        Some(&mut cache),
                    )
                })
                .unwrap();
                let [PreparedRationalPair::Rational(pair)] = result.value.as_slice() else {
                    panic!("expected a single prepared pair")
                };
                assert!(matches!(
                    pair.try_contacts().unwrap().as_ref(),
                    RationalBezierIntersectionContacts2::NoIntersection
                ));
                assert_eq!(result.certainty, CurveCertainty::Certified);
            }
        }
    }

    /// Two unit supports touch at (1,0). Only the second quadrant visits
    /// it. Disjoint chart bounds must not erase a refused inverse from
    /// the earlier table build, even when the solver needs neither row.
    #[test]
    fn circular_batch_refusal_precedes_disjoint_bounds() {
        let a = translated_quarter(2);
        let b = translated_quarter(0);
        let first = Curve2::try_from(a.clone()).unwrap();
        let second = Curve2::try_from(b.clone()).unwrap();
        let relation = CircleCircleRelation::Tangent { point: point(1, 0) };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let prepare = |batch: &mut CurveIntersectionBatchCache| {
                prepare_rational_pairs(
                    &first,
                    &second,
                    std::slice::from_ref(&a),
                    std::slice::from_ref(&b),
                    &policy,
                    Some(&relation),
                    Some(batch),
                )
            };
            let mut warm = CurveIntersectionBatchCache::default();
            prepare(&mut warm).unwrap();
            assert_eq!(warm.circular_point_parameters.len(), 2);
            // First table, its cache slot, second table, endpoint visit,
            // and the endpoint's immutable slice. The first miss has zero visits.
            for skip in 0..5 {
                let mut batch = CurveIntersectionBatchCache::default();
                let result =
                    crate::storage::with_refused_workspace(1, skip, || prepare(&mut batch));
                assert!(
                    matches!(result, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Intersection
                        && b.family() == Some(first.family()) && b.counterpart_family() == Some(second.family())
                        && b.reason() == UncertaintyReason::StorageUnavailable),
                    "reservation {skip}: {result:?}"
                );
                assert!(
                    !batch
                        .circular_point_parameters
                        .iter()
                        .any(|entry| entry.curve.shares_retained_data(&b))
                );
                for _ in 0..2 {
                    let pairs = prepare(&mut batch).unwrap();
                    let [PreparedRationalPair::Rational(context)] = pairs.as_slice() else {
                        panic!("one disjoint span pair");
                    };
                    assert_eq!(
                        context.try_contacts().unwrap().as_ref(),
                        &RationalBezierIntersectionContacts2::NoIntersection
                    );
                    assert_eq!(batch.circular_point_parameters.len(), 2);
                    assert!(
                        batch.circular_point_parameters[0]
                            .parameters
                            .value
                            .is_empty()
                    );
                    assert_eq!(
                        &*batch.circular_point_parameters[1].parameters.value,
                        &[BezierParameter2::Exact(Real::zero())]
                    );
                }
            }
        }
    }

    /// Cache only complete support decisions. Cancellation at the actual
    /// insertion must leave the batch cold, just like storage refusal.
    #[test]
    fn circular_batch_retries_support_publication() {
        let first = upper_to_lower_semicircle(Real::zero(), 1);
        let second = upper_to_lower_semicircle(Real::zero(), 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut batch = CurveIntersectionBatchCache::default();
            let query = |batch: &mut CurveIntersectionBatchCache| {
                batch.circular_support_relation(&first, &second, &policy)
            };
            assert!(
                matches!(crate::storage::with_refused_workspace(1, 0, || query(&mut batch)),
                Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Intersection && b.family() == Some(first.family())
                && b.counterpart_family() == Some(second.family()))
            );
            assert!(batch.circular_support_relations.is_empty());
            let token = crate::CancellationToken::new();
            let denied = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result =
                        crate::storage::interrupt_workspace(1, 0, Some(token.clone()), || {
                            query(&mut batch)
                        });
                    assert!(
                        matches!(result, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert!(batch.circular_support_relations.is_empty());
            for _ in 0..2 {
                assert!(matches!(
                    query(&mut batch).unwrap(),
                    Some(CircleCircleRelation::Disjoint)
                ));
                assert_eq!(batch.circular_support_relations.len(), 1);
            }
        }
    }

    /// A secant has a visit at (0,1) and another support point (1,0).
    /// Refusing the second inverse must leave the first reusable and must
    /// never install the incomplete row as a finished result.
    #[test]
    fn circular_batch_retries_second_secant_visit() {
        let arc =
            CircularArc2::try_from_center(point(1, 0), point(0, 1), point(0, 0), false).unwrap();
        let decomposition = arc.rational_bezier_decomposition().unwrap();
        let source = RationalBezier2::try_from(decomposition.spans()[0].curve()).unwrap();
        let relation = CircleCircleRelation::Secant {
            first_point: point(0, 1),
            second_point: point(1, 0),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // The table, first visit, shared slice and cache slot precede
            // the second visit and its shared slice.
            for skip in [4, 5] {
                let mut batch = CurveIntersectionBatchCache::default();
                let query = |batch: &mut CurveIntersectionBatchCache| {
                    batch.circular_parameter_table(
                        std::slice::from_ref(&source),
                        &relation,
                        &policy,
                    )
                };
                let result = crate::storage::with_refused_workspace(1, skip, || query(&mut batch));
                assert!(
                    matches!(
                        result,
                        Err(CurveError::Blocked {
                            reason: UncertaintyReason::StorageUnavailable
                        })
                    ),
                    "a refused second inverse returned a table: {result:?}"
                );
                assert_eq!(batch.circular_point_parameters.len(), 1);
                assert_eq!(
                    &*batch.circular_point_parameters[0].parameters.value,
                    &[BezierParameter2::Exact(Real::one())]
                );
                let table = query(&mut batch).unwrap().unwrap();
                assert_eq!(table.len(), 1);
                let row = table[0].as_slice();
                assert_eq!(row.len(), 2);
                for (entry, expected) in row.iter().zip([Real::one(), Real::zero()]) {
                    let Classification::Decided(visits) = entry else {
                        panic!("both visits decide")
                    };
                    assert_eq!(&**visits, &[BezierParameter2::Exact(expected)]);
                }
                assert_eq!(batch.circular_point_parameters.len(), 2);
                assert_eq!(
                    &*batch.circular_point_parameters[1].parameters.value,
                    &[BezierParameter2::Exact(Real::zero())]
                );
            }
        }
    }

    /// Require one cached support classification across multiple span pairs on
    /// the same two circles.
    #[test]
    fn batch_cache_reuses_one_circle_support_relation_across_spans() {
        let first =
            CircularArc2::try_from_center(point(2, 0), point(2, 0), point(0, 0), false).unwrap();
        let second =
            CircularArc2::try_from_center(point(3, 0), point(3, 0), point(1, 0), false).unwrap();
        let first = first
            .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value();
        let second = second
            .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value();
        let mut cache = CurveIntersectionBatchCache::default();
        for first_span in first.spans() {
            for second_span in second.spans() {
                let context = CurveIntersectionContext::try_new_with_batch_cache(
                    &Curve2::try_from(first_span.curve().clone()).unwrap(),
                    &Curve2::try_from(second_span.curve().clone()).unwrap(),
                    &CurveContext::STRICT,
                    &mut cache,
                )
                .unwrap();
                let result = context.result().unwrap();
                assert!(result.is_complete(), "{:?}", result.blockers());
            }
        }
        assert_eq!(cache.circular_support_relations.len(), 1);
    }
}

/// Distinguish isolated visits, constant span components and excluded parameters.
#[cfg(test)]
mod point_component_dispatch_tests {
    use super::*;
    use crate::{
        CubicBezier2, CurveCertainty, CurvePath2, LineSeg2, QuadraticBezier2,
        RationalQuadraticBezier2,
    };

    /// Use exact integer controls for collapsed and retraced spans.
    fn p(x: i32, y: i32) -> Point2 {
        Point2::from_values(x, y)
    }
    /// Require a decided geometric answer before checking the fixture.
    fn exact<T: std::fmt::Debug>(value: Classification<T>) -> T {
        match value {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => panic!("{reason:?}"),
        }
    }
    /// Reject any terminal decision in a fixture with an exact oracle.
    fn certified<T>(value: CurveOutcome<T>) -> T {
        assert_eq!(value.certainty, CurveCertainty::Certified);
        value.value
    }
    /// Require both a certified receipt and complete replay of all span pairs.
    fn query(first: &Curve2, second: &Curve2, policy: &CurveContext) -> CurveIntersectionResult2 {
        let result = certified(first.intersect_curve_with_policy(second, policy).unwrap());
        assert!(result.is_complete(), "{:?}", result.blockers());
        result
    }
    /// Generate constant polynomial and rational spans at the origin, including
    /// splines with nonunit authored charts.
    fn constants(policy: &CurveContext) -> Vec<Curve2> {
        vec![
            QuadraticBezier2::new(p(0, 0), p(0, 0), p(0, 0))
                .try_into()
                .unwrap(),
            CubicBezier2::new(p(0, 0), p(0, 0), p(0, 0), p(0, 0))
                .try_into()
                .unwrap(),
            RationalQuadraticBezier2::try_new(
                p(0, 0),
                p(0, 0),
                p(0, 0),
                1.into(),
                2.into(),
                3.into(),
            )
            .unwrap()
            .try_into()
            .unwrap(),
            RationalBezier2::try_new(vec![p(0, 0); 5], vec![Real::one(); 5])
                .unwrap()
                .try_into()
                .unwrap(),
            certified(
                Curve2::try_polynomial_bspline_with_policy(
                    1,
                    vec![p(0, 0); 3],
                    [2, 2, 3, 4, 4].into_iter().map(Real::from).collect(),
                    policy,
                )
                .unwrap(),
            ),
            certified(
                Curve2::try_nurbs_with_policy(
                    1,
                    vec![p(0, 0); 3],
                    vec![1.into(), 2.into(), 3.into()],
                    [2, 2, 3, 4, 4].into_iter().map(Real::from).collect(),
                    policy,
                )
                .unwrap(),
            ),
        ]
    }

    /// Verify Cartesian preimages for constant spans against lines and other
    /// constant spans and check their downstream topology.
    #[test]
    fn native_constant_images_retain_complete_parameter_fibers() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let crossing = Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(1, 0)).unwrap()).unwrap();
            let ending = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap()).unwrap();
            let excluded = Curve2::try_from(LineSeg2::try_new(p(-1, 1), p(1, 1)).unwrap()).unwrap();
            for constant in constants(&policy) {
                let count = certified(
                    constant
                        .native_bezier_fragments_with_policy(&policy)
                        .unwrap(),
                )
                .len();
                for constant in [
                    constant.clone(),
                    certified(constant.reversed_with_policy(&policy).unwrap()),
                ] {
                    for (other, parameter) in [(&crossing, r!(1 / 2)), (&ending, Real::zero())] {
                        for swapped in [false, true] {
                            let (a, b) = if swapped {
                                (other, &constant)
                            } else {
                                (&constant, other)
                            };
                            let result = query(a, b, &policy);
                            assert_eq!(result.parameter_components().len(), count);
                            assert!(result.contacts().is_empty() && result.overlaps().is_empty());
                            for (index, component) in
                                result.parameter_components().iter().enumerate()
                            {
                                let (free, fixed, span) = if swapped {
                                    (
                                        component.second_parameters(),
                                        component.first_parameters(),
                                        component.second_span_index(),
                                    )
                                } else {
                                    (
                                        component.first_parameters(),
                                        component.second_parameters(),
                                        component.first_span_index(),
                                    )
                                };
                                assert_eq!(span, index);
                                assert!(matches!(free, CurveParameterSet2::Range(_)));
                                let CurveParameterSet2::Single(fixed) = fixed else {
                                    panic!("one point on the nonconstant line")
                                };
                                assert_eq!(fixed.scalar(), Some(&parameter));
                                assert_eq!(
                                    certified(
                                        component
                                            .point()
                                            .coincides_with_with_policy(&p(0, 0).into(), &policy)
                                    ),
                                    Classification::Decided(true)
                                );
                            }
                        }
                    }
                    assert!(query(&constant, &excluded, &policy).is_disjoint());
                    let result = query(&constant, &constant, &policy);
                    assert_eq!(result.parameter_components().len(), count * count);
                    assert!(result.contacts().is_empty() && result.overlaps().is_empty());
                    assert!(
                        result
                            .parameter_components()
                            .iter()
                            .all(|component| matches!(
                                (component.first_parameters(), component.second_parameters()),
                                (CurveParameterSet2::Range(_), CurveParameterSet2::Range(_))
                            ))
                    );
                    let path = CurvePath2::try_new(vec![crossing.clone()]).unwrap();
                    let cutter = CurvePath2::try_new(vec![constant.clone()]).unwrap();
                    let topology = certified(
                        path.intersection_topology_with_policy(&cutter, &policy)
                            .unwrap(),
                    );
                    assert_eq!(topology.result().parameter_components().len(), count);
                    assert_eq!(topology.first()[0].curves().len(), 2);
                }
            }
        }
    }

    /// An endpoint shared with a retraced curve has two distinct source visits,
    /// including when the source is a spline.
    #[test]
    fn native_endpoint_shortcut_does_not_erase_retraced_or_spline_visits() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(0, 0)).unwrap()).unwrap();
            let sources = [
                (
                    Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(1, 0), p(0, 0))).unwrap(),
                    Real::one(),
                ),
                (
                    certified(
                        Curve2::try_polynomial_bspline_with_policy(
                            1,
                            vec![p(0, 0), p(1, 0), p(0, 0)],
                            [0, 0, 1, 2, 2].into_iter().map(Real::from).collect(),
                            &policy,
                        )
                        .unwrap(),
                    ),
                    Real::from(2),
                ),
            ];
            for (source, end) in sources {
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (&line, &source)
                    } else {
                        (&source, &line)
                    };
                    let result = query(a, b, &policy);
                    assert_eq!(result.contacts().len(), 2);
                    assert!(
                        result.overlaps().is_empty() && result.parameter_components().is_empty()
                    );
                    let parameters = result
                        .contacts()
                        .iter()
                        .map(|contact| {
                            let (source, line) = if swapped {
                                (contact.second(), contact.first())
                            } else {
                                (contact.first(), contact.second())
                            };
                            assert_eq!(line.local_parameter().scalar(), Some(&Real::one()));
                            exact(source.parameter_with_policy(&policy).unwrap())
                                .scalar()
                                .unwrap()
                                .clone()
                        })
                        .collect::<Vec<_>>();
                    assert!(parameters.iter().any(|p| p == &Real::zero()));
                    assert!(parameters.iter().any(|p| p == &end));
                    assert_eq!(
                        certified(
                            source
                                .start()
                                .coincides_with_with_policy(&source.end(), &policy)
                        ),
                        Classification::Decided(true)
                    );
                }
            }
        }
    }

    /// A homogeneous zero at the midpoint blocks the full constant span. Its
    /// finite initial quarter still contributes a point component.
    #[test]
    fn native_point_components_preserve_homogeneous_pole_domains() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    [-1, 0, 1]
                        .into_iter()
                        .map(|weight| {
                            crate::HomogeneousControl2::new(
                                Real::zero(),
                                Real::zero(),
                                Real::from(weight),
                            )
                        })
                        .collect(),
                    &policy,
                )
                .unwrap(),
            );
            let source = Curve2::try_from(source).unwrap();
            let line = Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(1, 0)).unwrap()).unwrap();
            let result = certified(source.intersect_curve_with_policy(&line, &policy).unwrap());
            assert!(!result.is_complete());
            assert!(result.parameter_components().is_empty());
            let finite = certified(
                source
                    .subcurve_with_policy(Real::zero().into(), r!(1 / 4).into(), &policy)
                    .unwrap(),
            );
            let result = query(&finite, &line, &policy);
            assert_eq!(result.parameter_components().len(), 1);
        }
    }
    /// Retain one cut per shared knot and distinguish repeated visits at
    /// different knots in both operand orders.
    #[test]
    fn singleton_incidence_merges_spline_seams_but_keeps_distinct_visits() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = Curve2::try_from(LineSeg2::try_new(p(-1, 0), p(0, 0)).unwrap()).unwrap();
            for count in [3, 5] {
                let controls = (0..count)
                    .map(|index| p(if index % 2 == 0 { 1 } else { 0 }, 0))
                    .collect::<Vec<_>>();
                let knots = std::iter::once(0)
                    .chain(0..count)
                    .chain(std::iter::once(count - 1))
                    .map(Real::from)
                    .collect();
                let source = certified(
                    Curve2::try_polynomial_bspline_with_policy(1, controls, knots, &policy)
                        .unwrap(),
                );
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (&line, &source)
                    } else {
                        (&source, &line)
                    };
                    let result = query(a, b, &policy);
                    assert_eq!(result.contacts().len(), (count / 2) as usize);
                    assert_eq!(result.span_pair_count(), (count - 1) as usize);
                    for visit in (1..count).step_by(2) {
                        assert_eq!(
                            result
                                .contacts()
                                .iter()
                                .filter(|contact| {
                                    let location = if swapped {
                                        contact.second()
                                    } else {
                                        contact.first()
                                    };
                                    exact(location.parameter_with_policy(&policy).unwrap()).scalar()
                                        == Some(&Real::from(visit))
                                })
                                .count(),
                            1
                        );
                    }
                }
            }
        }
    }
}

/// Exercise repeated restriction and paired lookup in the original line and
/// circular charts.
#[cfg(test)]
mod overlap_restriction_tests {
    use super::*;
    use crate::{CurveCertainty, LineSeg2};

    /// Require an exact decision with a certified receipt for every lifted point
    /// and range.
    fn exact<T: std::fmt::Debug>(value: CurveOutcome<Classification<T>>) -> T {
        assert_eq!(value.certainty, CurveCertainty::Certified);
        match value.value {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => panic!("{reason:?}"),
        }
    }

    /// Clip a native overlap, preserve open ends, and verify corresponding
    /// locations by incidence on each original span.
    fn check_native_restriction(first: &Curve2, second: &Curve2, policy: &CurveContext) {
        let result = first.intersect_curve_with_policy(second, policy).unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let result = result.value;
        assert!(result.is_complete());
        assert!(!result.overlaps().is_empty());
        let first_spans = first
            .native_bezier_fragments_with_policy(policy)
            .unwrap()
            .into_value();
        let second_spans = second
            .native_bezier_fragments_with_policy(policy)
            .unwrap()
            .into_value();
        for overlap in result.overlaps() {
            let mid = match overlap
                .first_range()
                .strict_interior_scalar(policy)
                .unwrap()
            {
                Classification::Decided(mid) => mid,
                Classification::Uncertain(reason) => panic!("{reason:?}"),
            };
            let limit = CurveParameterRange2::new_validated(
                overlap.first_range().start().clone(),
                mid.into(),
            );
            let mut open = overlap.clone();
            open.endpoint_inclusion = [false, false];
            let clipped = exact(
                open.restrict_with_policy(
                    [limit.start().clone(), limit.end().clone()],
                    [
                        overlap.second_range().start().clone(),
                        overlap.second_range().end().clone(),
                    ],
                    policy,
                )
                .unwrap(),
            )
            .unwrap();
            assert!(!clipped.includes_start());
            assert!(clipped.includes_end());
            assert!(
                clipped
                    .second_parameter(clipped.first_range().start())
                    .unwrap()
                    .is_none()
            );
            assert!(
                clipped
                    .first_parameter(clipped.second_range().start())
                    .unwrap()
                    .is_none()
            );
            assert_eq!(
                clipped
                    .second_parameter(clipped.first_range().end())
                    .unwrap()
                    .as_ref(),
                Some(clipped.second_range().end())
            );
            assert_eq!(
                clipped
                    .first_parameter(clipped.second_range().end())
                    .unwrap()
                    .as_ref(),
                Some(clipped.first_range().end())
            );
            let a = Curve2::try_from(
                first_spans[overlap.first_span_index()]
                    .native_curve()
                    .clone(),
            )
            .unwrap();
            let b = Curve2::try_from(
                second_spans[overlap.second_span_index()]
                    .native_curve()
                    .clone(),
            )
            .unwrap();
            for (a_parameter, b_parameter) in [
                (
                    clipped.first_range().start(),
                    clipped.second_range().start(),
                ),
                (clipped.first_range().end(), clipped.second_range().end()),
            ] {
                let a = a
                    .point_at_with_policy(a_parameter, policy)
                    .unwrap()
                    .into_value();
                let b = b
                    .point_at_with_policy(b_parameter, policy)
                    .unwrap()
                    .into_value();
                assert!(exact(a.coincides_with_with_policy(&b, policy)));
            }
            for _ in 0..8 {
                assert_eq!(
                    exact(
                        clipped
                            .restrict_with_policy(
                                [
                                    overlap.first_range().start().clone(),
                                    overlap.first_range().end().clone()
                                ],
                                [
                                    overlap.second_range().start().clone(),
                                    overlap.second_range().end().clone()
                                ],
                                policy
                            )
                            .unwrap()
                    )
                    .unwrap(),
                    clipped
                );
            }
            let singleton = std::array::from_fn(|_| clipped.first_range().end().clone());
            assert!(
                exact(
                    open.restrict_with_policy(
                        singleton,
                        [
                            overlap.second_range().start().clone(),
                            overlap.second_range().end().clone()
                        ],
                        policy
                    )
                    .unwrap()
                )
                .is_none()
            );
            let rest = CurveParameterRange2::new_validated(
                clipped.first_range().end().clone(),
                overlap.first_range().end().clone(),
            );
            assert!(
                exact(
                    clipped
                        .restrict_with_policy(
                            [rest.start().clone(), rest.end().clone()],
                            [
                                overlap.second_range().start().clone(),
                                overlap.second_range().end().clone()
                            ],
                            policy
                        )
                        .unwrap()
                )
                .is_none()
            );
            let reversed_limit =
                CurveParameterRange2::new_validated(limit.end().clone(), limit.start().clone());
            assert_eq!(
                exact(
                    open.restrict_with_policy(
                        [reversed_limit.start().clone(), reversed_limit.end().clone()],
                        [
                            overlap.second_range().start().clone(),
                            overlap.second_range().end().clone()
                        ],
                        policy
                    )
                    .unwrap()
                )
                .unwrap(),
                clipped
            );
        }
    }

    /// Require the original affine map to survive clipping with an excluded
    /// endpoint.
    #[test]
    fn native_line_overlap_restriction_retains_affine_transport_and_open_ends() {
        let first = Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(4, 0)).unwrap(),
        )
        .unwrap();
        let second = Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(6, 0), Point2::from_values(2, 0)).unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for second in [
                second.clone(),
                second.reversed_with_policy(&policy).unwrap().into_value(),
            ] {
                for (a, b) in [(&first, &second), (&second, &first)] {
                    check_native_restriction(a, b, &policy);
                }
            }
        }
    }

    /// Check that circle restriction retains the two distinct rational charts for
    /// the same arc.
    #[test]
    fn native_arc_overlap_restriction_retains_distinct_rational_charts() {
        let first = Curve2::try_from(
            CircularArc2::try_from_center(
                Point2::from_values(1, 0),
                Point2::from_values(0, 1),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap(),
        )
        .unwrap();
        let second = Curve2::try_from(
            CircularArc2::try_from_center(
                Point2::new(r!(3 / 5), r!(4 / 5)),
                Point2::from_values(-1, 0),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for second in [
                second.clone(),
                second.reversed_with_policy(&policy).unwrap().into_value(),
            ] {
                for (a, b) in [(&first, &second), (&second, &first)] {
                    check_native_restriction(a, b, &policy);
                }
            }
        }
    }
}

#[cfg(test)]
mod parameter_work_tests;
