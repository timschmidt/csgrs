//! Exact circular arc path carriers.
//!
//! Cardinal arcs use a certified positive radius, axis endpoints and traversal.
//! Explicit arcs store both authored endpoints and the decisions admitting them.
//! Sweep membership, clipped intersections and arrangements that report exact
//! geometry require certified endpoint evidence. Supporting-circle predicates
//! depend only on centers and radii.

use std::cmp::Ordering;

use hyperlimit::{
    Point2, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign, compare_reals,
    point2_equal,
};
use hyperreal::{Rational, Real, RealExactSetFacts, RealSign};

use crate::segment::{Axis, LinePathSegment};

/// Direction of traversal for a circular arc.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ArcDirection {
    /// Counter-clockwise traversal.
    Ccw,
    /// Clockwise traversal.
    Cw,
}

/// Cardinal point on a circle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CardinalPoint {
    /// Positive X direction from the center.
    East,
    /// Positive Y direction from the center.
    North,
    /// Negative X direction from the center.
    West,
    /// Negative Y direction from the center.
    South,
}

/// Directed sweep inferred from the chord comparison and structural cross sign.
/// Check [`ExplicitCircularArcFacts::has_certified_endpoints`] before treating
/// this as a geometric fact. Approximate admission can select a candidate full
/// turn even when the two endpoint coordinates differ.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcSweepClass {
    /// The chord comparison selected coincident endpoints and one full turn.
    FullCircle,
    /// The directed radial cross is positive.
    LessThanHalfTurn,
    /// The chord is classified as nonzero and the radial cross vanishes.
    HalfTurn,
    /// The directed radial cross is negative.
    GreaterThanHalfTurn,
    /// The retained facts did not certify the sweep class.
    Unknown,
}

/// Membership in the closed sweep after checking the supporting circle.
/// Either policy requires certified endpoint and chord evidence. An
/// unresolved sweep can still exclude a point proved off the circle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcPointClassification {
    /// The point is certified on the retained arc sweep.
    OnArc,
    /// The point is certified on the retained circle but outside this sweep.
    OnCircleOutsideSweep,
    /// The point is certified off the retained circle.
    OffCircle,
    /// Circle incidence or sweep membership could not be certified.
    Unknown,
}

/// Contact of a finite segment with the closed, directed arc.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineExplicitArcIntersectionClass {
    /// The segment and retained arc are certified disjoint.
    Disjoint,
    /// One double root survives clipping. The supporting line is tangent to the circle.
    Tangent,
    /// One simple root survives clipping by the segment endpoints and arc sweep.
    OneTransversePoint,
    /// The segment has coincident endpoints and its point belongs to the arc.
    PointOnArc,
    /// Both simple roots survive clipping.
    Secant,
    /// The current exact package cannot certify the relation.
    Unknown,
}

/// Intersection report for a finite line segment and explicit arc.
///
/// Witnesses satisfy both the closed segment bounds and the directed arc sweep.
/// For a single witness, the class records its support multiplicity or identifies a point segment.
#[derive(Clone, Debug, PartialEq)]
pub struct LineExplicitArcIntersectionReport {
    /// Certified relation class.
    pub class: LineExplicitArcIntersectionClass,
    /// Certified intersection points in construction order.
    pub points: Vec<Point2>,
}

/// Exact overlap class for two explicit circular arcs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcOverlapClass {
    /// The retained circles are certified different.
    DifferentCircle,
    /// The two retained arc sweeps are certified disjoint.
    Disjoint,
    /// The arcs share only retained endpoints.
    EndpointTouch,
    /// The arcs have a nonzero-length common sweep, but neither covers the other.
    Overlap,
    /// The first arc covers the second arc.
    FirstCoversSecond,
    /// The second arc covers the first arc.
    SecondCoversFirst,
    /// The retained arcs are certified equal.
    Equal,
    /// The current exact facts cannot decide the relation.
    Unknown,
}

/// Exact same-circle explicit-arc overlap report.
///
/// On a common supporting circle, compare the closed sweep images and retain
/// their shared authored endpoints in first-operand order. Proper arcs with
/// the same two endpoint images are equal or complementary according to
/// traversal. Either unresolved support identity or an undetermined endpoint
/// witness can leave the relation unknown.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcOverlapReport {
    /// Certified overlap relation.
    pub class: ExplicitArcOverlapClass,
    /// Endpoints shared exactly by the retained arcs.
    pub shared_endpoints: Vec<Point2>,
}

/// Relation of two supporting circles, independent of their trims.
/// The classifier compares squared center distance with the squared
/// sum and difference of the positive radii. Internal tangency requires
/// distinct circles even when the squared difference comparison ties.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitCircleRelationClass {
    /// Centers and radii are certified equal.
    SameCircle,
    /// The circles are certified externally disjoint.
    Separate,
    /// The circles touch at one external tangent point.
    ExternallyTangent,
    /// The circles cross at two points.
    Secant,
    /// One circle touches the other internally at one point.
    InternallyTangent,
    /// One circle is strictly inside the other.
    Contained,
    /// The current exact comparisons cannot decide the relation.
    Unknown,
}

/// Exact circle-level relation report for two explicit arcs.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitCircleRelationReport {
    /// Certified relation class.
    pub class: ExplicitCircleRelationClass,
    /// Exact squared distance between retained centers.
    pub center_distance_squared: Real,
    /// Exact `(r0 + r1)^2`.
    pub radius_sum_squared: Real,
    /// Exact `(r0 - r1)^2`.
    pub radius_difference_squared: Real,
    /// Exact tangent point for external/internal tangent circles when available.
    pub tangent_point: Option<Point2>,
}

/// Exact tangent relation between two retained explicit arcs.
///
/// This composes the retained circle-circle tangent predicate with
/// [`ExplicitCircularArc::classify_point`] on the exact tangent witness. It is
/// intentionally narrower than a full arc/arc intersection kernel: secants
/// still require algebraic witness construction, while tangent circles have an
/// affine witness on the center line. That mirrors Yap's predicate-first
/// exact-computation model and the circular-arc arrangement staging used by
/// CGAL, where topology is certified before witness materialization.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcTangentClass {
    /// The retained circles are tangent and the exact tangent point lies on both arc sweeps.
    TangentOnBoth,
    /// The retained circles are tangent, but the tangent point is outside at least one sweep.
    CircleTangentOutsideArcSweep,
    /// The retained circles are not externally or internally tangent.
    NotCircleTangent,
    /// The current exact comparisons cannot decide the relation.
    Unknown,
}

/// Exact arc-level tangent report for two explicit arcs.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcTangentReport {
    /// Certified arc-level tangent class.
    pub class: ExplicitArcTangentClass,
    /// Underlying retained circle relation.
    pub circle_relation: ExplicitCircleRelationClass,
    /// Exact affine tangent witness when the circle relation supplies one.
    pub tangent_point: Option<Point2>,
}

/// Exact point-intersection class for two explicit circular arcs.
///
/// Same-circle arcs are deliberately split out because their relation is
/// interval overlap, not isolated point intersection. For different circles,
/// the class is certified from the retained circle relation and exact
/// point-on-arc predicates. This follows Yap's exact-geometric-computation
/// boundary and the radical-axis witness stage used by exact circular-arc
/// arrangement kernels such as CGAL.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcIntersectionClass {
    /// The arcs lie on the same retained circle; use same-circle overlap instead.
    SameCircle,
    /// The supporting circles are separate or strictly nested.
    Disjoint,
    /// Exactly one retained intersection point lies on both arc sweeps.
    OnePoint,
    /// Two retained intersection points lie on both arc sweeps.
    TwoPoints,
    /// The retained circles intersect, but their witness points are outside the arc sweeps.
    CircleIntersectionsOutsideArcSweeps,
    /// The current exact package cannot certify the relation or witnesses.
    Unknown,
}

/// Exact point-intersection report for two explicit circular arcs.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcIntersectionReport {
    /// Certified point-intersection class.
    pub class: ExplicitArcIntersectionClass,
    /// Underlying retained circle relation.
    pub circle_relation: ExplicitCircleRelationClass,
    /// For distinct circles, isolated common points after clipping. On a common
    /// circle only shared authored endpoints are listed. An empty list on that
    /// path does not prove disjoint sweeps. Unknown reports publish no points.
    pub points: Vec<Point2>,
}

/// Exact arrangement class for two explicit circular arcs.
///
/// This is the public scheduling predicate for arc/arc arrangement. It does
/// not invent new topology; it dispatches to same-circle overlap or
/// different-circle point intersection and records which exact predicate path
/// certified the result. The scheduler chooses certified
/// topology, while later output kernels materialize regions or controller
/// moves only from the certified report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExplicitArcArrangementClass {
    /// Same retained circle with no common sweep points.
    SameCircleDisjoint,
    /// Same retained circle with endpoint-only contact.
    SameCircleEndpointTouch,
    /// Same retained circle with nonzero-length overlap.
    SameCircleOverlap,
    /// Same retained circle where the first arc covers the second.
    SameCircleFirstCoversSecond,
    /// Same retained circle where the second arc covers the first.
    SameCircleSecondCoversFirst,
    /// Same retained circle and equal retained arc sweep.
    SameCircleEqual,
    /// Different retained circles/arcs with no intersection points.
    DifferentCircleDisjoint,
    /// Different retained circles with one certified arc intersection point.
    DifferentCircleOnePoint,
    /// Different retained circles with two certified arc intersection points.
    DifferentCircleTwoPoints,
    /// Different retained circles intersect, but all circle witnesses are outside the arc sweeps.
    DifferentCircleOutsideArcSweeps,
    /// The current exact predicates cannot decide the arrangement.
    Unknown,
}

/// Exact arrangement report for two explicit circular arcs.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitArcArrangementReport {
    /// Certified arrangement class.
    pub class: ExplicitArcArrangementClass,
    /// Same-circle overlap report when the retained circles are equal.
    pub overlap: Option<ExplicitArcOverlapReport>,
    /// Point-intersection report when common support was not established
    /// or the list of shared endpoints could not be certified.
    pub intersection: Option<ExplicitArcIntersectionReport>,
}

/// Cached facts for a cardinal circular arc.
#[derive(Clone, Debug, PartialEq)]
pub struct CircularArcFacts {
    /// Exact-set facts across center coordinates and radius.
    pub exact: RealExactSetFacts,
    /// Squared radius as an exact scalar expression.
    pub radius_squared: Real,
    /// Number of quarter turns in the directed arc.
    pub quarter_turns: u8,
}

/// Cached facts for an explicit-endpoint circular arc.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitCircularArcFacts {
    /// Exact-set facts across center, endpoints, and radius.
    pub exact: RealExactSetFacts,
    /// Squared radius as an exact scalar expression.
    pub radius_squared: Real,
    /// Squared chord length from start to end.
    pub chord_length_squared: Real,
    /// Exact dot product of start and end radial vectors.
    pub radial_dot: Real,
    /// Exact cross product of start and end radial vectors.
    pub radial_cross: Real,
    /// Comparison of the squared start radius with the squared declared radius.
    pub start_incidence: PredicateOutcome<Ordering>,
    /// Comparison of the squared end radius with the squared declared radius.
    pub end_incidence: PredicateOutcome<Ordering>,
    /// Comparison of the squared chord with zero used to distinguish a full turn.
    pub chord_order: PredicateOutcome<Ordering>,
    /// Sweep selected from the chord decision and the structural radial cross sign.
    /// Membership and length can refine an unknown sign without modifying this snapshot.
    pub sweep_class: ExplicitArcSweepClass,
    /// Whether the chord comparison selected coincident endpoints under the construction policy.
    pub known_full_circle: bool,
}

impl ExplicitCircularArcFacts {
    /// Original start incidence, end incidence and chord order, in that order.
    /// A later recheck cannot replace a terminal construction decision.
    pub const fn endpoint_decisions(&self) -> [PredicateOutcome<Ordering>; 3] {
        [self.start_incidence, self.end_incidence, self.chord_order]
    }

    /// Return whether both circle equations and the endpoint coincidence decision
    /// have certified evidence. A terminal decision can select a candidate sweep.
    pub fn has_certified_endpoints(&self) -> bool {
        self.endpoint_decisions()
            .into_iter()
            .all(|outcome| matches!(outcome, PredicateOutcome::Decided { certainty, .. } if PredicatePolicy::STRICT.accepts(certainty)))
    }
}

/// Exact cardinal circular arc.
#[derive(Clone, Debug, PartialEq)]
pub struct CircularArc {
    /// Origin for cardinal endpoints and radial tangents.
    center: Point2,
    /// Certified positive radius.
    radius: Real,
    /// Axis direction of the departure point.
    start_cardinal: CardinalPoint,
    /// Axis direction of the arrival point.
    end_cardinal: CardinalPoint,
    /// Orientation used to count quarter turns and rotate tangents.
    direction: ArcDirection,
    /// Squared radius, directed turn count and source scalar inventory.
    facts: CircularArcFacts,
}

/// Directed circular candidate defined by a center, radius and two authored endpoints.
///
/// The scalar expressions are retained exactly. The endpoint and chord comparisons
/// in [`ExplicitCircularArcFacts`] record whether the sweep was certified or
/// selected with a policy-authorized approximation.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplicitCircularArc {
    /// Origin of the two retained radial vectors.
    center: Point2,
    /// Certified positive radius used in endpoint admission.
    radius: Real,
    /// Authored departure point checked against the supporting circle.
    start: Point2,
    /// Authored arrival point checked against the supporting circle.
    end: Point2,
    /// Orientation used to select the sweep between endpoints.
    direction: ArcDirection,
    /// Cached radial products, sweep decision and endpoint evidence.
    facts: ExplicitCircularArcFacts,
}

/// A directed midpoint requires certified endpoint and chord decisions.
/// A scalar failure during chord normalization retains the Hyperreal cause.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ArcMidpointError {
    /// A terminal decision cannot certify the selected circular path.
    Uncertified(
        /// Start incidence, end incidence and chord order at construction.
        Box<[PredicateOutcome<Ordering>; 3]>,
    ),
    /// Square root or division failed while normalizing a nonzero chord.
    Arithmetic(
        /// Scalar domain or resource failure.
        hyperreal::Problem,
    ),
}

impl std::fmt::Display for ArcMidpointError {
    /// Distinguish qualified input from a failure constructing the exact point.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Uncertified(_) => f.write_str("uncertified arc endpoint or chord decision"),
            Self::Arithmetic(source) => write!(f, "cannot normalize the arc chord: {source}"),
        }
    }
}

impl std::error::Error for ArcMidpointError {
    /// Expose the original scalar refusal when normalization was attempted.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Arithmetic(source) => Some(source),
            Self::Uncertified(_) => None,
        }
    }
}

/// Errors while constructing exact circular arcs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircularArcError {
    /// Radius has certified negative sign.
    NegativeRadius,
    /// Radius has certified zero sign.
    DegenerateRadius,
    /// The selected policy rejected the start incidence.
    StartPointOffCircle,
    /// The selected policy rejected the end incidence.
    EndPointOffCircle,
    /// The selected predicate policy could not certify a required construction decision.
    PredicateUnresolved,
}

impl std::fmt::Display for CircularArcError {
    /// Identify a disproved radius or endpoint requirement separately from
    /// a decision that did not resolve under the selected predicate policy.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NegativeRadius => "the arc radius is negative",
            Self::DegenerateRadius => "the arc radius is zero",
            Self::StartPointOffCircle => "the arc start is off the circle",
            Self::EndPointOffCircle => "the arc end is off the circle",
            Self::PredicateUnresolved => "an arc construction predicate is unresolved",
        })
    }
}

impl std::error::Error for CircularArcError {}

impl CircularArc {
    /// Require a certified positive radius. Identical cardinal directions describe a full turn.
    pub fn cardinal(
        center: Point2,
        radius: Real,
        start: CardinalPoint,
        end: CardinalPoint,
        direction: ArcDirection,
        policy: PredicatePolicy,
    ) -> Result<Self, CircularArcError> {
        let start_cardinal = start;
        let end_cardinal = end;
        match classify_real_sign(&radius, policy.certified_only()).value() {
            Some(Sign::Negative) => return Err(CircularArcError::NegativeRadius),
            Some(Sign::Zero) => return Err(CircularArcError::DegenerateRadius),
            Some(Sign::Positive) => {}
            None => return Err(CircularArcError::PredicateUnresolved),
        }
        let facts = CircularArcFacts {
            exact: Real::exact_set_facts([&center.x, &center.y, &radius]),
            radius_squared: radius.clone() * radius.clone(),
            quarter_turns: quarter_turns(start_cardinal, end_cardinal, direction),
        };
        Ok(Self {
            center,
            radius,
            start_cardinal,
            end_cardinal,
            direction,
            facts,
        })
    }

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact radius.
    pub const fn radius(&self) -> &Real {
        &self.radius
    }

    /// Return start cardinal point.
    pub const fn start_cardinal(&self) -> CardinalPoint {
        self.start_cardinal
    }

    /// Return end cardinal point.
    pub const fn end_cardinal(&self) -> CardinalPoint {
        self.end_cardinal
    }

    /// Return traversal direction.
    pub const fn direction(&self) -> ArcDirection {
        self.direction
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &CircularArcFacts {
        &self.facts
    }

    /// Return exact start point.
    pub fn start(&self) -> Point2 {
        cardinal_point(&self.center, &self.radius, self.start_cardinal)
    }

    /// Return exact end point.
    pub fn end(&self) -> Point2 {
        cardinal_point(&self.center, &self.radius, self.end_cardinal)
    }

    /// Return exact chord length squared.
    pub fn chord_length_squared(&self) -> Real {
        let start = self.start();
        let end = self.end();
        let dx = end.x - start.x;
        let dy = end.y - start.y;
        Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]])
    }

    /// Return the exact tangent vector at the start point.
    ///
    /// The vector is radius-scaled, not unit-normalized: for radial vector
    /// `(rx, ry)`, the CCW tangent is `(-ry, rx)` and the CW tangent is
    /// `(ry, -rx)`. Exact arrangement kernels such as CGAL's circular-arc
    /// traits use this radial/tangent structure for local ordering; exposing it
    /// directly also gives `hypersolve` tangent residuals a Yap-style exact
    /// object instead of a sampled finite-difference direction.
    pub fn start_tangent(&self) -> Point2 {
        tangent_from_radial(
            &(self.start().x - self.center.x.clone()),
            &(self.start().y - self.center.y.clone()),
            self.direction,
        )
    }

    /// Return the exact tangent vector at the end point.
    pub fn end_tangent(&self) -> Point2 {
        tangent_from_radial(
            &(self.end().x - self.center.x.clone()),
            &(self.end().y - self.center.y.clone()),
            self.direction,
        )
    }

    /// Return exact arc length for this cardinal arc.
    ///
    /// The value is `radius * pi * quarter_turns / 2`. It remains an exact
    /// `Real` expression because `pi` is represented symbolically by
    /// `hyperreal`, not rounded to a primitive float.
    pub fn exact_length(&self) -> Real {
        let factor = Real::new(Rational::fraction(i64::from(self.facts.quarter_turns), 2).unwrap());
        self.radius.clone() * Real::pi() * factor
    }
}

impl ExplicitCircularArc {
    /// Require a certified positive radius, then compare each squared endpoint
    /// radius with its square. Equal endpoints select one full turn. Under
    /// `APPROXIMATE_512` either incidence test and the squared chord
    /// comparison may use a terminal decision. The radius sign always needs proof.
    /// Inspect the retained receipts before consuming the sweep as exact.
    pub fn new(
        center: Point2,
        radius: Real,
        start: Point2,
        end: Point2,
        direction: ArcDirection,
        policy: PredicatePolicy,
    ) -> Result<Self, CircularArcError> {
        match classify_real_sign(&radius, policy.certified_only()).value() {
            Some(Sign::Negative) => return Err(CircularArcError::NegativeRadius),
            Some(Sign::Zero) => return Err(CircularArcError::DegenerateRadius),
            Some(Sign::Positive) => {}
            None => return Err(CircularArcError::PredicateUnresolved),
        }
        let radius_squared = radius.clone() * radius.clone();
        let start_incidence = compare_reals(
            &point_radius_squared(&center, &start),
            &radius_squared,
            policy,
        );
        match start_incidence.value() {
            Some(Ordering::Equal) => {}
            Some(_) => return Err(CircularArcError::StartPointOffCircle),
            None => return Err(CircularArcError::PredicateUnresolved),
        }
        let end_incidence = compare_reals(
            &point_radius_squared(&center, &end),
            &radius_squared,
            policy,
        );
        match end_incidence.value() {
            Some(Ordering::Equal) => {}
            Some(_) => return Err(CircularArcError::EndPointOffCircle),
            None => return Err(CircularArcError::PredicateUnresolved),
        }
        let chord_length_squared = point_distance_squared(&start, &end);
        let chord_order = compare_reals(&chord_length_squared, &Real::zero(), policy);
        let known_full_circle = match chord_order.value() {
            Some(Ordering::Equal) => true,
            Some(_) => false,
            None => return Err(CircularArcError::PredicateUnresolved),
        };
        let (radial_dot, radial_cross) = radial_dot_cross(&center, &start, &end);
        let sweep_class = if known_full_circle {
            ExplicitArcSweepClass::FullCircle
        } else {
            classify_explicit_sweep(radial_cross.structural_facts().sign, direction)
        };
        let facts = ExplicitCircularArcFacts {
            exact: Real::exact_set_facts([
                &center.x, &center.y, &radius, &start.x, &start.y, &end.x, &end.y,
            ]),
            radius_squared,
            chord_length_squared,
            start_incidence,
            end_incidence,
            chord_order,
            radial_dot,
            radial_cross,
            sweep_class,
            known_full_circle,
        };
        Ok(Self {
            center,
            radius,
            start,
            end,
            direction,
            facts,
        })
    }

    /// Return exact center.
    pub const fn center(&self) -> &Point2 {
        &self.center
    }

    /// Return exact radius.
    pub const fn radius(&self) -> &Real {
        &self.radius
    }

    /// Return exact start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Return exact end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Return traversal direction.
    pub const fn direction(&self) -> ArcDirection {
        self.direction
    }

    /// Return cached facts.
    pub const fn facts(&self) -> &ExplicitCircularArcFacts {
        &self.facts
    }

    /// Return exact chord length squared.
    pub fn chord_length_squared(&self) -> Real {
        self.facts.chord_length_squared.clone()
    }

    /// Return the exact tangent vector at the start point.
    ///
    /// This is the non-cardinal companion to [`CircularArc::start_tangent`].
    /// It rotates the retained radial vector exactly and does not evaluate a
    /// trigonometric angle or normalize by a square root.
    pub fn start_tangent(&self) -> Point2 {
        tangent_from_radial(
            &(self.start.x.clone() - self.center.x.clone()),
            &(self.start.y.clone() - self.center.y.clone()),
            self.direction,
        )
    }

    /// Return the exact tangent vector at the end point.
    pub fn end_tangent(&self) -> Point2 {
        tangent_from_radial(
            &(self.end.x.clone() - self.center.x.clone()),
            &(self.end.y.clone() - self.center.y.clone()),
            self.direction,
        )
    }

    /// Construct the point halfway along the directed sweep.
    ///
    /// A full turn reaches the antipode. A half turn rotates the starting
    /// radius by one directed quarter turn. For any other sweep of magnitude
    /// `0 < θ < 2π`, rotating `start - end` a quarter turn in the traversal
    /// direction gives the midpoint radial vector scaled by `2 sin(θ/2) > 0`.
    /// Normalize with the cached squared chord. This selects the correct
    /// branch even when the radial cross sign is structurally unknown.
    ///
    /// Return the original decisions if any endpoint or chord comparison
    /// was qualified. Propagate failures of the exact square root or division.
    pub fn midpoint(&self) -> Result<Point2, ArcMidpointError> {
        if !self.facts.has_certified_endpoints() {
            return Err(ArcMidpointError::Uncertified(Box::new(
                self.facts.endpoint_decisions(),
            )));
        }
        let center = &self.center;
        let radial = match self.facts.sweep_class {
            ExplicitArcSweepClass::FullCircle => return Ok(center.clone() + (center - &self.start)),
            ExplicitArcSweepClass::HalfTurn => self.start_tangent(),
            _ => {
                let chord = &self.start - &self.end;
                let normal = tangent_from_radial(&chord[0], &chord[1], self.direction);
                let length = self
                    .chord_length_squared()
                    .sqrt()
                    .map_err(ArcMidpointError::Arithmetic)?;
                let scale = (self.radius.clone() / length).map_err(ArcMidpointError::Arithmetic)?;
                Point2::new(normal.x * scale.clone(), normal.y * scale)
            }
        };
        Ok(Point2::new(
            center.x.clone() + radial.x,
            center.y.clone() + radial.y,
        ))
    }

    /// Resolve the turn of a certified arc on demand. Only a missing
    /// structural sign needs a predicate on the retained radial cross.
    /// The caller must first check the endpoint and chord decisions.
    /// Neither policy permits an approximate sign for sweep selection.
    pub(crate) fn resolved_sweep_class(&self, policy: PredicatePolicy) -> ExplicitArcSweepClass {
        if self.facts.sweep_class != ExplicitArcSweepClass::Unknown {
            return self.facts.sweep_class;
        }
        let sign = classify_real_sign(&self.facts.radial_cross, policy.certified_only())
            .value()
            .map(|sign| match sign {
                Sign::Positive => RealSign::Positive,
                Sign::Negative => RealSign::Negative,
                Sign::Zero => RealSign::Zero,
            });
        classify_explicit_sweep(sign, self.direction)
    }

    /// Return the exact arc length if the endpoints and chord were certified,
    /// strict sweep selection succeeds and the scalar expression is available.
    /// A missing structural sign triggers a certified radial cross test.
    ///
    /// Full circles and half turns have exact symbolic lengths `2*pi*r` and
    /// `pi*r`. Minor and major non-cardinal arcs use the retained radial dot
    /// product to build the analytic central angle `acos(dot / r^2)` or its
    /// complement `2*pi - acos(dot / r^2)`. If the arccosine exhausts
    /// refinement, try the same principal angle as `atan2(|cross|, dot)`.
    /// Both products use the retained radial vectors. Return `None` when
    /// the required division, angle or sweep decision remains unavailable.
    pub fn certified_sweep_length(&self) -> Option<Real> {
        if !self.facts.has_certified_endpoints() {
            return None;
        }
        match self.resolved_sweep_class(PredicatePolicy::STRICT) {
            ExplicitArcSweepClass::FullCircle => {
                Some(self.radius.clone() * Real::pi() * Real::from(2))
            }
            ExplicitArcSweepClass::HalfTurn => Some(self.radius.clone() * Real::pi()),
            ExplicitArcSweepClass::LessThanHalfTurn => {
                Some(self.radius.clone() * explicit_arc_minor_angle(self)?)
            }
            ExplicitArcSweepClass::GreaterThanHalfTurn => {
                let minor = explicit_arc_minor_angle(self)?;
                Some(self.radius.clone() * (Real::pi() * Real::from(2) - minor))
            }
            ExplicitArcSweepClass::Unknown => None,
        }
    }

    /// Classify a point against the closed sweep using only certified decisions.
    ///
    /// After circle incidence, refine a missing radial cross sign under
    /// the certified part of the supplied policy. An unresolved turn
    /// leaves membership unknown. For minor arcs the point must lie
    /// on or inside both directed half-planes. The cross products from
    /// start to point and point to end must be nonnegative after reversing
    /// their signs for clockwise traversal. For major arcs the complementary minor wedge is
    /// rejected instead. Half-turns use the directed start radial as the exact
    /// separating line. This gives later line/arc and arc/arc arrangement code
    /// a Yap-style predicate boundary before any export or flattening stage.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> ExplicitArcPointClassification {
        let policy = policy.certified_only();
        if !self.facts.has_certified_endpoints() {
            return ExplicitArcPointClassification::Unknown;
        }
        match compare_reals(
            &point_radius_squared(&self.center, point),
            &self.facts.radius_squared,
            policy,
        )
        .value()
        {
            Some(Ordering::Less | Ordering::Greater) => {
                return ExplicitArcPointClassification::OffCircle;
            }
            Some(Ordering::Equal) => {}
            None => return ExplicitArcPointClassification::Unknown,
        }

        match self.resolved_sweep_class(policy) {
            ExplicitArcSweepClass::FullCircle => ExplicitArcPointClassification::OnArc,
            ExplicitArcSweepClass::Unknown => ExplicitArcPointClassification::Unknown,
            ExplicitArcSweepClass::LessThanHalfTurn => {
                let Some(start_to_point) =
                    directed_cross_sign(&self.center, &self.start, point, self.direction, policy)
                else {
                    return ExplicitArcPointClassification::Unknown;
                };
                let Some(point_to_end) =
                    directed_cross_sign(&self.center, point, &self.end, self.direction, policy)
                else {
                    return ExplicitArcPointClassification::Unknown;
                };
                if is_nonnegative(start_to_point) && is_nonnegative(point_to_end) {
                    ExplicitArcPointClassification::OnArc
                } else {
                    ExplicitArcPointClassification::OnCircleOutsideSweep
                }
            }
            ExplicitArcSweepClass::HalfTurn => {
                let Some(start_to_point) =
                    directed_cross_sign(&self.center, &self.start, point, self.direction, policy)
                else {
                    return ExplicitArcPointClassification::Unknown;
                };
                if is_nonnegative(start_to_point) {
                    ExplicitArcPointClassification::OnArc
                } else {
                    ExplicitArcPointClassification::OnCircleOutsideSweep
                }
            }
            ExplicitArcSweepClass::GreaterThanHalfTurn => {
                let Some(end_to_point) =
                    directed_cross_sign(&self.center, &self.end, point, self.direction, policy)
                else {
                    return ExplicitArcPointClassification::Unknown;
                };
                let Some(point_to_start) =
                    directed_cross_sign(&self.center, point, &self.start, self.direction, policy)
                else {
                    return ExplicitArcPointClassification::Unknown;
                };
                if is_positive(end_to_point) && is_positive(point_to_start) {
                    ExplicitArcPointClassification::OnCircleOutsideSweep
                } else {
                    ExplicitArcPointClassification::OnArc
                }
            }
        }
    }

    /// Intersect this arc with a retained line segment.
    ///
    /// This predicate solves the exact line-circle equation
    /// `|segment.start + u*(segment.end-segment.start) - center|^2 = r^2`
    /// in the retained segment parameter `u`. Candidate roots are converted
    /// back into exact points and accepted only after exact closed-segment
    /// bounds and exact arc-sweep membership both replay successfully.
    ///
    /// Exact geometric topology is emitted only from replayable exact
    /// predicates, with undecidable signs
    /// and square-root failures reported as
    /// [`LineExplicitArcIntersectionClass::Unknown`]. The retained circular
    /// arc object/predicate split is the same model used by exact circular-arc
    /// arrangement kernels such as CGAL `Arrangement_on_surface_2`.
    pub fn intersect_segment(
        &self,
        segment: &LinePathSegment,
        policy: PredicatePolicy,
    ) -> LineExplicitArcIntersectionReport {
        let policy = policy.certified_only();
        if !self.facts.has_certified_endpoints() {
            return line_arc_unknown_report();
        }
        let dx = segment.end().x.clone() - segment.start().x.clone();
        let dy = segment.end().y.clone() - segment.start().y.clone();
        let sx = segment.start().x.clone() - self.center.x.clone();
        let sy = segment.start().y.clone() - self.center.y.clone();
        let a = dx.clone() * dx.clone() + dy.clone() * dy.clone();
        let b = Real::from(2) * (dx.clone() * sx.clone() + dy.clone() * sy.clone());
        let c = sx.clone() * sx + sy.clone() * sy - self.facts.radius_squared.clone();

        let Some(a_order) = compare_reals(&a, &Real::zero(), policy).value() else {
            return line_arc_unknown_report();
        };
        if a_order == Ordering::Equal {
            return self.intersect_point_segment(segment.start(), policy);
        }

        let discriminant = b.clone() * b.clone() - Real::from(4) * a.clone() * c;
        let Some(discriminant_order) = compare_reals(&discriminant, &Real::zero(), policy).value()
        else {
            return line_arc_unknown_report();
        };
        if discriminant_order == Ordering::Less {
            return line_arc_report(Vec::new(), discriminant_order);
        }

        let denominator = Real::from(2) * a;
        let mut parameters = Vec::new();
        if discriminant_order == Ordering::Equal {
            let Ok(parameter) = -b / denominator else {
                return line_arc_unknown_report();
            };
            parameters.push(parameter);
        } else {
            let Ok(root) = discriminant.sqrt() else {
                return line_arc_unknown_report();
            };
            let Ok(first) = (-b.clone() - root.clone()) / denominator.clone() else {
                return line_arc_unknown_report();
            };
            let Ok(second) = (-b + root) / denominator else {
                return line_arc_unknown_report();
            };
            parameters.push(first);
            parameters.push(second);
        }

        let mut accepted = Vec::new();
        for parameter in parameters {
            let candidate = point_on_segment_parameter(segment, &parameter);
            match point_inside_segment_bounds(&candidate, segment, policy) {
                Some(true) => {}
                Some(false) => continue,
                None => return line_arc_unknown_report(),
            }
            match self.classify_point(&candidate, policy) {
                ExplicitArcPointClassification::OnArc => {
                    push_unique_point(&mut accepted, candidate, policy);
                }
                ExplicitArcPointClassification::OnCircleOutsideSweep
                | ExplicitArcPointClassification::OffCircle => {}
                ExplicitArcPointClassification::Unknown => return line_arc_unknown_report(),
            }
        }
        line_arc_report(accepted, discriminant_order)
    }

    /// Classify the sole image of a collapsed segment without assigning it a support direction.
    fn intersect_point_segment(
        &self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> LineExplicitArcIntersectionReport {
        match self.classify_point(point, policy) {
            ExplicitArcPointClassification::OnArc => LineExplicitArcIntersectionReport {
                class: LineExplicitArcIntersectionClass::PointOnArc,
                points: vec![point.clone()],
            },
            ExplicitArcPointClassification::OffCircle
            | ExplicitArcPointClassification::OnCircleOutsideSweep => {
                LineExplicitArcIntersectionReport {
                    class: LineExplicitArcIntersectionClass::Disjoint,
                    points: Vec::new(),
                }
            }
            ExplicitArcPointClassification::Unknown => line_arc_unknown_report(),
        }
    }

    /// Intersect this arc with a certified axis-aligned line segment.
    ///
    /// The method solves the retained line/circle equation on the segment's
    /// fixed coordinate. Candidate roots are then accepted only when exact
    /// segment-bound comparisons and exact arc-sweep membership both certify
    /// them. A certified negative radicand gives an empty intersection. A point
    /// segment uses arc membership. An unavailable axis, unresolved comparison
    /// or failed square root gives [`LineExplicitArcIntersectionClass::Unknown`].
    pub fn intersect_axis_aligned_segment(
        &self,
        segment: &LinePathSegment,
        policy: PredicatePolicy,
    ) -> LineExplicitArcIntersectionReport {
        let policy = policy.certified_only();
        if !self.facts.has_certified_endpoints() {
            return line_arc_unknown_report();
        }
        let Some(axis) = segment.facts().axis_aligned else {
            return line_arc_unknown_report();
        };
        match segment
            .facts()
            .known_degenerate
            .or_else(|| point2_equal(segment.start(), segment.end(), policy).value())
        {
            Some(true) => return self.intersect_point_segment(segment.start(), policy),
            Some(false) => {}
            None => return line_arc_unknown_report(),
        }
        let fixed_delta = match axis {
            Axis::X => segment.start().y.clone() - self.center.y.clone(),
            Axis::Y => segment.start().x.clone() - self.center.x.clone(),
        };
        let radicand = self.facts.radius_squared.clone() - fixed_delta.clone() * fixed_delta;
        let Some(radicand_order) = compare_reals(&radicand, &Real::zero(), policy).value() else {
            return line_arc_unknown_report();
        };
        if radicand_order == Ordering::Less {
            return line_arc_report(Vec::new(), radicand_order);
        }

        let mut candidates = Vec::new();
        if radicand_order == Ordering::Equal {
            candidates.push(point_on_axis_line(
                axis,
                segment,
                &self.center,
                Real::zero(),
            ));
        } else {
            let Ok(root) = radicand.sqrt() else {
                return line_arc_unknown_report();
            };
            candidates.push(point_on_axis_line(
                axis,
                segment,
                &self.center,
                root.clone(),
            ));
            candidates.push(point_on_axis_line(axis, segment, &self.center, -root));
        }

        let mut accepted = Vec::new();
        for candidate in candidates {
            match point_inside_segment_bounds(&candidate, segment, policy) {
                Some(true) => {}
                Some(false) => continue,
                None => return line_arc_unknown_report(),
            }
            match self.classify_point(&candidate, policy) {
                ExplicitArcPointClassification::OnArc => {
                    push_unique_point(&mut accepted, candidate, policy);
                }
                ExplicitArcPointClassification::OnCircleOutsideSweep
                | ExplicitArcPointClassification::OffCircle => {}
                ExplicitArcPointClassification::Unknown => return line_arc_unknown_report(),
            }
        }
        line_arc_report(accepted, radicand_order)
    }

    /// Classify overlap with another explicit arc on the same retained circle.
    ///
    /// Full circles are handled directly. For finite sweeps, the predicate
    /// checks which retained endpoints lie on the other arc and which of those
    /// are strict interior points rather than shared endpoints. This gives
    /// arrangement code a cheap exact overlap classifier for common routing and
    /// toolpath cases while leaving general arc/arc algebra to a later kernel.
    pub fn classify_same_circle_overlap(
        &self,
        other: &ExplicitCircularArc,
        policy: PredicatePolicy,
    ) -> ExplicitArcOverlapReport {
        let policy = policy.certified_only();
        if !self.facts.has_certified_endpoints() || !other.facts.has_certified_endpoints() {
            return arc_overlap_unknown_report();
        }
        let Some(common_support) = same_circle(self, other, policy) else {
            return arc_overlap_unknown_report();
        };
        if !common_support {
            return ExplicitArcOverlapReport {
                class: ExplicitArcOverlapClass::DifferentCircle,
                shared_endpoints: Vec::new(),
            };
        }

        let Some(shared_endpoints) = shared_arc_endpoints(self, other, policy) else {
            return arc_overlap_unknown_report();
        };
        let class = match (self.facts.known_full_circle, other.facts.known_full_circle) {
            (true, true) => ExplicitArcOverlapClass::Equal,
            (true, false) => ExplicitArcOverlapClass::FirstCoversSecond,
            (false, true) => ExplicitArcOverlapClass::SecondCoversFirst,
            (false, false) => {
                let Some(class) =
                    proper_arc_overlap_class(self, other, shared_endpoints.len(), policy)
                else {
                    return arc_overlap_unknown_report();
                };
                class
            }
        };
        ExplicitArcOverlapReport {
            class,
            shared_endpoints,
        }
    }

    /// Classify this arc's retained circle against another retained circle.
    ///
    /// Only the centers and certified radii participate. A tangent result
    /// includes the center-line witness if the scalar divisions succeed.
    /// If coincidence and internal contact cannot be separated, the relation
    /// remains [`ExplicitCircleRelationClass::Unknown`] under either policy.
    /// Use [`Self::intersect_arc`] for secant witnesses and sweep clipping.
    pub fn classify_circle_relation(
        &self,
        other: &ExplicitCircularArc,
        policy: PredicatePolicy,
    ) -> ExplicitCircleRelationReport {
        let policy = policy.certified_only();
        let center_distance_squared = point_distance_squared(&self.center, &other.center);
        let radius_sum = self.radius.clone() + other.radius.clone();
        let radius_sum_squared = radius_sum.clone() * radius_sum;
        let radius_difference = self.radius.clone() - other.radius.clone();
        let radius_difference_squared = &radius_difference * &radius_difference;

        let class = classify_circle_relation_from_squares(
            &center_distance_squared,
            &radius_sum_squared,
            &radius_difference_squared,
            &radius_difference,
            same_circle(self, other, policy),
            policy,
        );
        ExplicitCircleRelationReport {
            class,
            center_distance_squared,
            radius_sum_squared,
            radius_difference_squared,
            tangent_point: circle_tangent_point(self, other, class),
        }
    }

    /// Classify whether a retained circle tangent is also an arc tangent.
    ///
    /// The method first certifies the circle-circle relation using squared
    /// distances. For internal/external tangent circles it then checks the
    /// exact tangent witness against both explicit arc sweeps. No angular
    /// parameterization, tolerance, or sampled fallback is used; undecided
    /// circle or sweep comparisons stay [`ExplicitArcTangentClass::Unknown`].
    pub fn classify_tangent_intersection(
        &self,
        other: &ExplicitCircularArc,
        policy: PredicatePolicy,
    ) -> ExplicitArcTangentReport {
        let circle_report = self.classify_circle_relation(other, policy);
        match circle_report.class {
            ExplicitCircleRelationClass::ExternallyTangent
            | ExplicitCircleRelationClass::InternallyTangent => {
                let Some(tangent_point) = circle_report.tangent_point.clone() else {
                    return ExplicitArcTangentReport {
                        class: ExplicitArcTangentClass::Unknown,
                        circle_relation: circle_report.class,
                        tangent_point: None,
                    };
                };
                let first = self.classify_point(&tangent_point, policy);
                let second = other.classify_point(&tangent_point, policy);
                let class = match (first, second) {
                    (
                        ExplicitArcPointClassification::OnArc,
                        ExplicitArcPointClassification::OnArc,
                    ) => ExplicitArcTangentClass::TangentOnBoth,
                    (ExplicitArcPointClassification::Unknown, _)
                    | (_, ExplicitArcPointClassification::Unknown) => {
                        ExplicitArcTangentClass::Unknown
                    }
                    _ => ExplicitArcTangentClass::CircleTangentOutsideArcSweep,
                };
                ExplicitArcTangentReport {
                    class,
                    circle_relation: circle_report.class,
                    tangent_point: Some(tangent_point),
                }
            }
            ExplicitCircleRelationClass::Unknown => ExplicitArcTangentReport {
                class: ExplicitArcTangentClass::Unknown,
                circle_relation: circle_report.class,
                tangent_point: circle_report.tangent_point,
            },
            _ => ExplicitArcTangentReport {
                class: ExplicitArcTangentClass::NotCircleTangent,
                circle_relation: circle_report.class,
                tangent_point: circle_report.tangent_point,
            },
        }
    }

    /// Intersect two explicit arcs as retained circle arcs.
    ///
    /// Same-circle arcs are reported as [`ExplicitArcIntersectionClass::SameCircle`]
    /// so callers can use [`Self::classify_same_circle_overlap`] for interval
    /// topology. For different circles, tangent witnesses come from the affine
    /// center-line construction and secant witnesses use the radical-axis
    /// formula:
    ///
    /// `p = c0 + ((r0^2 - r1^2 + d^2) / (2 d^2)) (c1 - c0)
    ///      +/- sqrt(4 d^2 r0^2 - (r0^2 - r1^2 + d^2)^2) / (2 d^2) R90(c1 - c0)`.
    ///
    /// This keeps the square root isolated in the perpendicular offset and
    /// avoids converting through approximate angles or normalized floating
    /// vectors. If the exact `Real` package cannot materialize or compare a
    /// witness, the result remains [`ExplicitArcIntersectionClass::Unknown`],
    /// preserving Yap's "decide exactly or say unknown" rule.
    pub fn intersect_arc(
        &self,
        other: &ExplicitCircularArc,
        policy: PredicatePolicy,
    ) -> ExplicitArcIntersectionReport {
        let policy = policy.certified_only();
        let circle_report = self.classify_circle_relation(other, policy);
        if !self.facts.has_certified_endpoints() || !other.facts.has_certified_endpoints() {
            return arc_intersection_unknown_report(circle_report.class);
        }
        match circle_report.class {
            ExplicitCircleRelationClass::SameCircle => {
                let Some(points) = shared_arc_endpoints(self, other, policy) else {
                    return arc_intersection_unknown_report(circle_report.class);
                };
                ExplicitArcIntersectionReport {
                    class: ExplicitArcIntersectionClass::SameCircle,
                    circle_relation: circle_report.class,
                    points,
                }
            }
            ExplicitCircleRelationClass::Separate | ExplicitCircleRelationClass::Contained => {
                ExplicitArcIntersectionReport {
                    class: ExplicitArcIntersectionClass::Disjoint,
                    circle_relation: circle_report.class,
                    points: Vec::new(),
                }
            }
            ExplicitCircleRelationClass::ExternallyTangent
            | ExplicitCircleRelationClass::InternallyTangent => {
                let Some(tangent_point) = circle_report.tangent_point else {
                    return arc_intersection_unknown_report(circle_report.class);
                };
                let Some(on_both) = point_on_both_arcs(self, other, &tangent_point, policy) else {
                    return arc_intersection_unknown_report(circle_report.class);
                };
                if on_both {
                    ExplicitArcIntersectionReport {
                        class: ExplicitArcIntersectionClass::OnePoint,
                        circle_relation: circle_report.class,
                        points: vec![tangent_point],
                    }
                } else {
                    ExplicitArcIntersectionReport {
                        class: ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps,
                        circle_relation: circle_report.class,
                        points: Vec::new(),
                    }
                }
            }
            ExplicitCircleRelationClass::Secant => {
                let Some(candidates) = circle_secant_points(self, other, policy) else {
                    return arc_intersection_unknown_report(circle_report.class);
                };
                let mut accepted = Vec::new();
                for candidate in candidates {
                    let Some(on_both) = point_on_both_arcs(self, other, &candidate, policy) else {
                        return arc_intersection_unknown_report(circle_report.class);
                    };
                    if on_both {
                        push_unique_point(&mut accepted, candidate, policy);
                    }
                }
                let class = match accepted.len() {
                    0 => ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps,
                    1 => ExplicitArcIntersectionClass::OnePoint,
                    2 => ExplicitArcIntersectionClass::TwoPoints,
                    _ => ExplicitArcIntersectionClass::Unknown,
                };
                ExplicitArcIntersectionReport {
                    class,
                    circle_relation: circle_report.class,
                    points: accepted,
                }
            }
            ExplicitCircleRelationClass::Unknown => {
                arc_intersection_unknown_report(circle_report.class)
            }
        }
    }

    /// Schedule exact arc/arc arrangement using retained predicate reports.
    ///
    /// Equal retained circles are classified by
    /// [`Self::classify_same_circle_overlap`]. Different circles are
    /// classified by [`Self::intersect_arc`], which handles disjoint,
    /// tangent, and secant point witnesses. The result retains the report used for classification. Common supports carry the overlap report. Other
    /// cases retain the point-intersection report, including unresolved queries.
    pub fn arrange_with(
        &self,
        other: &ExplicitCircularArc,
        policy: PredicatePolicy,
    ) -> ExplicitArcArrangementReport {
        let intersection = self.intersect_arc(other, policy);
        if intersection.class == ExplicitArcIntersectionClass::SameCircle {
            let overlap = self.classify_same_circle_overlap(other, policy);
            let class = match overlap.class {
                ExplicitArcOverlapClass::DifferentCircle => ExplicitArcArrangementClass::Unknown,
                ExplicitArcOverlapClass::Disjoint => {
                    ExplicitArcArrangementClass::SameCircleDisjoint
                }
                ExplicitArcOverlapClass::EndpointTouch => {
                    ExplicitArcArrangementClass::SameCircleEndpointTouch
                }
                ExplicitArcOverlapClass::Overlap => ExplicitArcArrangementClass::SameCircleOverlap,
                ExplicitArcOverlapClass::FirstCoversSecond => {
                    ExplicitArcArrangementClass::SameCircleFirstCoversSecond
                }
                ExplicitArcOverlapClass::SecondCoversFirst => {
                    ExplicitArcArrangementClass::SameCircleSecondCoversFirst
                }
                ExplicitArcOverlapClass::Equal => ExplicitArcArrangementClass::SameCircleEqual,
                ExplicitArcOverlapClass::Unknown => ExplicitArcArrangementClass::Unknown,
            };
            ExplicitArcArrangementReport {
                class,
                overlap: Some(overlap),
                intersection: None,
            }
        } else {
            let class = match intersection.class {
                ExplicitArcIntersectionClass::SameCircle => ExplicitArcArrangementClass::Unknown,
                ExplicitArcIntersectionClass::Disjoint => {
                    ExplicitArcArrangementClass::DifferentCircleDisjoint
                }
                ExplicitArcIntersectionClass::OnePoint => {
                    ExplicitArcArrangementClass::DifferentCircleOnePoint
                }
                ExplicitArcIntersectionClass::TwoPoints => {
                    ExplicitArcArrangementClass::DifferentCircleTwoPoints
                }
                ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps => {
                    ExplicitArcArrangementClass::DifferentCircleOutsideArcSweeps
                }
                ExplicitArcIntersectionClass::Unknown => ExplicitArcArrangementClass::Unknown,
            };
            ExplicitArcArrangementReport {
                class,
                overlap: None,
                intersection: Some(intersection),
            }
        }
    }
}

/// Rotate the radial displacement one quarter turn in the traversal direction, retaining its length.
fn tangent_from_radial(rx: &Real, ry: &Real, direction: ArcDirection) -> Point2 {
    match direction {
        ArcDirection::Ccw => Point2::new(-ry.clone(), rx.clone()),
        ArcDirection::Cw => Point2::new(ry.clone(), -rx.clone()),
    }
}

/// Translate the center by the signed radius along the selected coordinate axis.
fn cardinal_point(center: &Point2, radius: &Real, cardinal: CardinalPoint) -> Point2 {
    match cardinal {
        CardinalPoint::East => Point2::new(center.x.clone() + radius.clone(), center.y.clone()),
        CardinalPoint::North => Point2::new(center.x.clone(), center.y.clone() + radius.clone()),
        CardinalPoint::West => Point2::new(center.x.clone() - radius.clone(), center.y.clone()),
        CardinalPoint::South => Point2::new(center.x.clone(), center.y.clone() - radius.clone()),
    }
}

/// Evaluate the circle equation’s squared radial term at one Cartesian point.
fn point_radius_squared(center: &Point2, point: &Point2) -> Real {
    point_distance_squared(center, point)
}

/// Sum the squares of the two coordinate differences in one scalar product sum.
fn point_distance_squared(first: &Point2, second: &Point2) -> Real {
    let dx = second.x.clone() - first.x.clone();
    let dy = second.y.clone() - first.y.clone();
    Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]])
}

/// Recover a line/circle root from its signed displacement along the varying axis.
fn point_on_axis_line(
    axis: Axis,
    segment: &LinePathSegment,
    center: &Point2,
    signed_root: Real,
) -> Point2 {
    match axis {
        Axis::X => Point2::new(center.x.clone() + signed_root, segment.start().y.clone()),
        Axis::Y => Point2::new(segment.start().x.clone(), center.y.clone() + signed_root),
    }
}

/// Evaluate the affine segment chart before testing its closed bounds.
fn point_on_segment_parameter(segment: &LinePathSegment, parameter: &Real) -> Point2 {
    Point2::new(
        segment.start().x.clone()
            + parameter.clone() * (segment.end().x.clone() - segment.start().x.clone()),
        segment.start().y.clone()
            + parameter.clone() * (segment.end().y.clone() - segment.start().y.clone()),
    )
}

/// Test both closed coordinate ranges of a candidate already constructed on the supporting line.
fn point_inside_segment_bounds(
    point: &Point2,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    Some(
        real_between_closed(
            &point.x,
            &segment.bounds_min().x,
            &segment.bounds_max().x,
            policy,
        )? && real_between_closed(
            &point.y,
            &segment.bounds_min().y,
            &segment.bounds_max().y,
            policy,
        )?,
    )
}

/// Check an inclusive scalar interval, propagating an undecided bound comparison.
fn real_between_closed(
    value: &Real,
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower = compare_reals(value, min, policy).value()?;
    let upper = compare_reals(value, max, policy).value()?;
    Some(
        matches!(lower, Ordering::Equal | Ordering::Greater)
            && matches!(upper, Ordering::Equal | Ordering::Less),
    )
}

/// Drop a proven duplicate. Callers supply distinct simple roots or a
/// single repeated root, so unresolved equality alone never merges roots.
fn push_unique_point(points: &mut Vec<Point2>, candidate: Point2, policy: PredicatePolicy) {
    if points.iter().any(|point| {
        compare_reals(&point.x, &candidate.x, policy).value() == Some(Ordering::Equal)
            && compare_reals(&point.y, &candidate.y, policy).value() == Some(Ordering::Equal)
    }) {
        return;
    }
    points.push(candidate);
}

/// Compare the two center coordinates and radii in order, propagating an unresolved comparison.
fn same_circle(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Option<bool> {
    Some(
        same_real_with_policy(&first.center.x, &second.center.x, policy)?
            && same_real_with_policy(&first.center.y, &second.center.y, policy)?
            && same_real_with_policy(&first.radius, &second.radius, policy)?,
    )
}

/// Classify two proper arcs on one certified circle. Two common endpoints cut
/// the circle into complementary interiors. With fewer common endpoints,
/// containment requires both ends inside and no interior endpoint of the
/// containing arc inside the candidate.
fn proper_arc_overlap_class(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    shared_count: usize,
    policy: PredicatePolicy,
) -> Option<ExplicitArcOverlapClass> {
    use ExplicitArcOverlapClass as Class;
    if shared_count == 2 {
        let same_start = point2_equal(first.start(), second.start(), policy).value()?;
        return Some(if same_start == (first.direction == second.direction) {
            Class::Equal
        } else {
            Class::EndpointTouch
        });
    }
    let a_start = point_on_arc_bool(second, first.start(), policy)?;
    let a_end = point_on_arc_bool(second, first.end(), policy)?;
    let b_start = point_on_arc_bool(first, second.start(), policy)?;
    let b_end = point_on_arc_bool(first, second.end(), policy)?;
    // Each shared endpoint occurs once on either proper arc.
    let a_inside = usize::from(a_start) + usize::from(a_end) > shared_count;
    let b_inside = usize::from(b_start) + usize::from(b_end) > shared_count;
    Some(if b_start && b_end && !a_inside {
        Class::FirstCoversSecond
    } else if a_start && a_end && !b_inside {
        Class::SecondCoversFirst
    } else if a_inside || b_inside {
        Class::Overlap
    } else if shared_count != 0 {
        Class::EndpointTouch
    } else {
        Class::Disjoint
    })
}

/// Map a decided scalar ordering to equality and retain an undecided comparison as `None`.
fn same_real_with_policy(first: &Real, second: &Real, policy: PredicatePolicy) -> Option<bool> {
    Some(compare_reals(first, second, policy).value()? == Ordering::Equal)
}

/// Project the arc location to membership, retaining an unresolved circle or sweep decision.
fn point_on_arc_bool(
    arc: &ExplicitCircularArc,
    point: &Point2,
    policy: PredicatePolicy,
) -> Option<bool> {
    match arc.classify_point(point, policy) {
        ExplicitArcPointClassification::OnArc => Some(true),
        ExplicitArcPointClassification::OnCircleOutsideSweep
        | ExplicitArcPointClassification::OffCircle => Some(false),
        ExplicitArcPointClassification::Unknown => None,
    }
}

/// Require membership in both operand sweeps at a supporting-circle intersection.
fn point_on_both_arcs(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    point: &Point2,
    policy: PredicatePolicy,
) -> Option<bool> {
    Some(point_on_arc_bool(first, point, policy)? && point_on_arc_bool(second, point, policy)?)
}

/// Collect shared endpoint images in first-operand order. A full turn has one
/// endpoint image. Unknown equality with either end can prevent a complete list.
fn shared_arc_endpoints(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Option<Vec<Point2>> {
    let mut endpoints = Vec::new();
    for point in [first.start(), first.end()] {
        let at_start = point2_equal(point, second.start(), policy);
        if at_start.value() == Some(true)
            || at_start
                .or(point2_equal(point, second.end(), policy))
                .value()?
        {
            endpoints.push(point.clone());
        }
        if first.facts.known_full_circle {
            break;
        }
    }
    Some(endpoints)
}

/// Retain the supporting-circle classification when the arc point list cannot be certified.
fn arc_intersection_unknown_report(
    circle_relation: ExplicitCircleRelationClass,
) -> ExplicitArcIntersectionReport {
    ExplicitArcIntersectionReport {
        class: ExplicitArcIntersectionClass::Unknown,
        circle_relation,
        points: Vec::new(),
    }
}

/// Compute the radical-axis foot and its two perpendicular displacements. Unresolved signs or failed scalar operations return `None`.
fn circle_secant_points(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    policy: PredicatePolicy,
) -> Option<Vec<Point2>> {
    let dx = second.center.x.clone() - first.center.x.clone();
    let dy = second.center.y.clone() - first.center.y.clone();
    let distance_squared = Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]]);
    if compare_reals(&distance_squared, &Real::zero(), policy).value()? == Ordering::Equal {
        return None;
    }

    let numerator = first.facts.radius_squared.clone() - second.facts.radius_squared.clone()
        + distance_squared.clone();
    let denominator = Real::from(2) * distance_squared.clone();
    let base_scale = (numerator.clone() / denominator.clone()).ok()?;
    let base = Point2::new(
        first.center.x.clone() + dx.clone() * base_scale.clone(),
        first.center.y.clone() + dy.clone() * base_scale,
    );

    let radicand = Real::from(4) * distance_squared * first.facts.radius_squared.clone()
        - numerator.clone() * numerator;
    let radicand_order = compare_reals(&radicand, &Real::zero(), policy).value()?;
    if radicand_order == Ordering::Less {
        return None;
    }
    let root = if radicand_order == Ordering::Equal {
        Real::zero()
    } else {
        radicand.sqrt().ok()?
    };
    let offset_scale = (root / denominator).ok()?;
    let offset_x = -dy * offset_scale.clone();
    let offset_y = dx * offset_scale;
    let first_point = Point2::new(
        base.x.clone() + offset_x.clone(),
        base.y.clone() + offset_y.clone(),
    );
    let second_point = Point2::new(base.x - offset_x, base.y - offset_y);
    let mut points = Vec::new();
    push_unique_point(&mut points, first_point, policy);
    push_unique_point(&mut points, second_point, policy);
    Some(points)
}

/// Return an unresolved sweep relation with no asserted shared endpoints.
fn arc_overlap_unknown_report() -> ExplicitArcOverlapReport {
    ExplicitArcOverlapReport {
        class: ExplicitArcOverlapClass::Unknown,
        shared_endpoints: Vec::new(),
    }
}

/// Compare squared center distance against both tangency thresholds.
/// A tie at the lower threshold requires a second proof when support
/// identity is unresolved. Equal radii then imply a common center.
fn classify_circle_relation_from_squares(
    center_distance_squared: &Real,
    radius_sum_squared: &Real,
    radius_difference_squared: &Real,
    radius_difference: &Real,
    same_circle: Option<bool>,
    policy: PredicatePolicy,
) -> ExplicitCircleRelationClass {
    if same_circle == Some(true) {
        return ExplicitCircleRelationClass::SameCircle;
    }
    let Some(sum_ordering) =
        compare_reals(center_distance_squared, radius_sum_squared, policy).value()
    else {
        return ExplicitCircleRelationClass::Unknown;
    };
    match sum_ordering {
        Ordering::Greater => ExplicitCircleRelationClass::Separate,
        Ordering::Equal => ExplicitCircleRelationClass::ExternallyTangent,
        Ordering::Less => {
            let Some(diff_ordering) =
                compare_reals(center_distance_squared, radius_difference_squared, policy).value()
            else {
                return ExplicitCircleRelationClass::Unknown;
            };
            match diff_ordering {
                Ordering::Greater => ExplicitCircleRelationClass::Secant,
                Ordering::Equal if same_circle.is_none() => {
                    // d² = (r₀ - r₁)² includes d = 0. Try the unsquared
                    // difference first to avoid losing a tiny separation.
                    match compare_reals(radius_difference, &Real::zero(), policy)
                        .value()
                        .or_else(|| {
                            compare_reals(center_distance_squared, &Real::zero(), policy).value()
                        }) {
                        Some(Ordering::Equal) => ExplicitCircleRelationClass::SameCircle,
                        Some(_) => ExplicitCircleRelationClass::InternallyTangent,
                        None => ExplicitCircleRelationClass::Unknown,
                    }
                }
                Ordering::Equal => ExplicitCircleRelationClass::InternallyTangent,
                Ordering::Less => ExplicitCircleRelationClass::Contained,
            }
        }
    }
}

/// Select the signed center-line divisor for the internal or external tangency construction.
fn circle_tangent_point(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    class: ExplicitCircleRelationClass,
) -> Option<Point2> {
    match class {
        ExplicitCircleRelationClass::ExternallyTangent => {
            circle_affine_point(first, second, first.radius.clone() + second.radius.clone())
        }
        ExplicitCircleRelationClass::InternallyTangent => {
            let denominator = first.radius.clone() - second.radius.clone();
            circle_affine_point(first, second, denominator)
        }
        _ => None,
    }
}

/// Translate the first center by its radius times the center displacement divided by the selected divisor.
fn circle_affine_point(
    first: &ExplicitCircularArc,
    second: &ExplicitCircularArc,
    denominator: Real,
) -> Option<Point2> {
    let dx = second.center.x.clone() - first.center.x.clone();
    let dy = second.center.y.clone() - first.center.y.clone();
    Some(Point2::new(
        first.center.x.clone() + ((dx * first.radius.clone()) / denominator.clone()).ok()?,
        first.center.y.clone() + ((dy * first.radius.clone()) / denominator).ok()?,
    ))
}

/// Combine the retained witnesses with the discriminant or axis radicand sign.
/// A zero sign identifies a repeated support root even when a simple root from
/// another line could produce the same clipped point.
fn line_arc_report(points: Vec<Point2>, root_order: Ordering) -> LineExplicitArcIntersectionReport {
    let class = match points.len() {
        0 => LineExplicitArcIntersectionClass::Disjoint,
        1 if root_order == Ordering::Equal => LineExplicitArcIntersectionClass::Tangent,
        1 => LineExplicitArcIntersectionClass::OneTransversePoint,
        2 => LineExplicitArcIntersectionClass::Secant,
        _ => LineExplicitArcIntersectionClass::Unknown,
    };
    LineExplicitArcIntersectionReport { class, points }
}

/// Return an undecided intersection without a provisional witness list.
fn line_arc_unknown_report() -> LineExplicitArcIntersectionReport {
    LineExplicitArcIntersectionReport {
        class: LineExplicitArcIntersectionClass::Unknown,
        points: Vec::new(),
    }
}

/// Compute the dot product and signed determinant of the departure and arrival radial vectors.
fn radial_dot_cross(center: &Point2, start: &Point2, end: &Point2) -> (Real, Real) {
    let sx = start.x.clone() - center.x.clone();
    let sy = start.y.clone() - center.y.clone();
    let ex = end.x.clone() - center.x.clone();
    let ey = end.y.clone() - center.y.clone();
    let dot = sx.clone() * ex.clone() + sy.clone() * ey.clone();
    let cross = sx * ey - sy * ex;
    (dot, cross)
}

/// Use the normalized dot first. Near a half turn its distance from
/// −1 can be quadratic in the angular gap. If that domain check exhausts
/// refinement, the unsigned determinant and dot still select the same
/// principal angle in [0, π] without squaring the gap.
fn explicit_arc_minor_angle(arc: &ExplicitCircularArc) -> Option<Real> {
    let cosine = (arc.facts.radial_dot.clone() / arc.facts.radius_squared.clone()).ok()?;
    match cosine.acos() {
        Ok(angle) => Some(angle),
        Err(hyperreal::Problem::Exhausted) => arc
            .facts
            .radial_cross
            .abs()
            .try_atan2(arc.facts.radial_dot.clone())
            .ok(),
        Err(_) => None,
    }
}

/// Order two radial vectors by their determinant sign adjusted for traversal direction.
fn directed_cross_sign(
    center: &Point2,
    first: &Point2,
    second: &Point2,
    direction: ArcDirection,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    let first_x = first.x.clone() - center.x.clone();
    let first_y = first.y.clone() - center.y.clone();
    let second_x = second.x.clone() - center.x.clone();
    let second_y = second.y.clone() - center.y.clone();
    let ccw_cross = first_x * second_y - first_y * second_x;
    let directed = match direction {
        ArcDirection::Ccw => ccw_cross,
        ArcDirection::Cw => -ccw_cross,
    };
    compare_reals(&directed, &Real::zero(), policy).value()
}

/// Include equality when testing the boundary of a directed sweep.
fn is_nonnegative(ordering: Ordering) -> bool {
    matches!(ordering, Ordering::Equal | Ordering::Greater)
}

/// Exclude equality when testing the open complement of a major sweep.
fn is_positive(ordering: Ordering) -> bool {
    ordering == Ordering::Greater
}

/// Classify a nonzero chord from the structural or certified sign of
/// the radial determinant. Clockwise traversal reverses its orientation.
fn classify_explicit_sweep(
    sign: Option<RealSign>,
    direction: ArcDirection,
) -> ExplicitArcSweepClass {
    match (sign, direction) {
        (Some(RealSign::Zero), _) => ExplicitArcSweepClass::HalfTurn,
        (Some(RealSign::Positive), ArcDirection::Ccw)
        | (Some(RealSign::Negative), ArcDirection::Cw) => ExplicitArcSweepClass::LessThanHalfTurn,
        (Some(RealSign::Negative), ArcDirection::Ccw)
        | (Some(RealSign::Positive), ArcDirection::Cw) => {
            ExplicitArcSweepClass::GreaterThanHalfTurn
        }
        (None, _) => ExplicitArcSweepClass::Unknown,
    }
}

/// Count directed cardinal intervals modulo four, assigning four intervals to coincident ends.
fn quarter_turns(start: CardinalPoint, end: CardinalPoint, direction: ArcDirection) -> u8 {
    let start_index = cardinal_index(start);
    let end_index = cardinal_index(end);
    let turns = match direction {
        ArcDirection::Ccw => (end_index + 4 - start_index) % 4,
        ArcDirection::Cw => (start_index + 4 - end_index) % 4,
    };
    if turns == 0 { 4 } else { turns }
}

/// Number the four axis directions counterclockwise from east.
fn cardinal_index(cardinal: CardinalPoint) -> u8 {
    match cardinal {
        CardinalPoint::East => 0,
        CardinalPoint::North => 1,
        CardinalPoint::West => 2,
        CardinalPoint::South => 3,
    }
}
