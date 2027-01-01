//! Exact traversal-time and corner-feed replay over retained route metrics.
//!
//! Feed, time, limit and profile decisions must be certified under either
//! predicate policy. A successful call returns a report whose solver rows
//! can still contain violations or undecided residuals.
//!
//! This submodule keeps controller-style feed proposals in the path domain:
//! retained route geometry supplies exact length, while `hypersolve` replays
//! algebraic residuals and inequalities. Constructed candidates are not accepted until exact predicates
//! certify them. The specific four-phase S-curve profile is the standard
//! jerk-limited rest-to-rest `+j, -j, -j, +j` motion law used in CNC/robotics
//! time-parameterization literature, e.g. Erkorkmaz and Altintas, "High speed
//! CNC system design. Part I: jerk limited trajectory generation and quintic
//! spline interpolation" (2001), and the path-parameterization framing of
//! Bobrow, Dubowsky, and Gibson, "Time-Optimal Control of Robotic Manipulators
//! Along Specified Paths" (1985). Farouki's PH-curve work motivates carrying
//! feed laws as algebraic objects compatible with later exact curve-length
//! packages instead of as sampled controller traces.

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, certify_candidate,
    context_from_problem,
};

use crate::arc::ExplicitCircularArc;
use crate::ph::{CubicPythagoreanHodograph, QuinticPythagoreanHodograph};
use crate::segment::LinePathSegment;
use crate::solve::symmetric_jerk_limited_feed_time_equation;
use crate::tangent::{TangentJoinClass, TangentJoinReport, TangentSpan, classify_tangent_join};

use super::{
    AccelerationLimitedFeedTimeReport, ConstantFeedTimeReport, RouteCertificationError,
    acceleration_limited_feed_time_equation, classify_acceleration_limited_profile,
    route_axis_length,
};

/// Retained line, circular arc or polynomial PH span supplying a scalar path length.
///
/// This is a metric carrier, not a topology materializer. Lines contribute
/// exact Euclidean length, and explicit circular arcs contribute
/// [`ExplicitCircularArc::certified_sweep_length`]. That keeps Farouki's
/// curve-length and path-parameterization view compatible with Yap's exact
/// object/predicate boundary: no finite coordinate approximation participates,
/// and undecidable arc sweep lengths reject before any feed residual is replayed.
#[derive(Clone, Debug, PartialEq)]
pub enum FeedPathElement {
    /// Exact line path segment in any retained direction.
    Line(
        /// Segment whose endpoint displacement supplies the Euclidean length.
        LinePathSegment,
    ),
    /// Exact explicit circular arc with a certified symbolic sweep length.
    ExplicitArc(
        /// Circle and directed sweep used to obtain the symbolic arc length.
        ExplicitCircularArc,
    ),
    /// Exact cubic PH span with native polynomial arc length.
    CubicPh(
        /// Native cubic span carrying its integrated polynomial speed.
        CubicPythagoreanHodograph,
    ),
    /// Exact quintic PH span with native polynomial arc length.
    QuinticPh(
        /// Native quintic span carrying its integrated polynomial speed.
        QuinticPythagoreanHodograph,
    ),
}

/// Exact symmetric jerk-limited traversal time certification report.
///
/// The retained profile has four equal-duration jerk phases with signs
/// `+j, -j, -j, +j`, starting and ending at rest. Exact integration gives:
///
/// - path length: `L = j*T^3/32`
/// - peak feed: `v_peak = j*T^2/16`
/// - peak acceleration: `a_peak = j*T/4`
///
/// The report replays the length equality plus denominator-free peak-limit
/// inequalities through `hypersolve`. It does not certify lookahead blending,
/// segment-corner dynamics, cutter engagement, machine envelopes, or material
/// process constraints; those remain separate exact reports before CAM output.
#[derive(Clone, Debug)]
pub struct JerkLimitedFeedTimeReport {
    /// Exact retained route length.
    pub path_length: Real,
    /// Exact maximum allowed feed rate.
    pub max_feed_rate: Real,
    /// Exact maximum allowed acceleration.
    pub max_acceleration: Real,
    /// Exact jerk magnitude used by the replay profile.
    pub jerk: Real,
    /// Exact candidate traversal time.
    pub target_time: Real,
    /// Exact peak feed implied by `jerk` and `target_time`.
    pub peak_feed_rate: Real,
    /// Exact peak acceleration implied by `jerk` and `target_time`.
    pub peak_acceleration: Real,
    /// Exact solver replay report for length and peak-limit constraints.
    pub certification: CandidateCertificationReport,
}

/// Exact lookahead classification for one retained path join.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CornerLookaheadJoinClass {
    /// The join is G1-continuous, so this report only certifies the feed cap.
    StraightThrough,
    /// The join is a true corner and must respect the retained corner radius.
    RadiusLimitedCorner,
    /// The join reverses direction and requires a zero corner speed.
    ReversalStop,
}

impl CornerLookaheadJoinClass {
    /// Selects a speed constraint for a decided join. Invalid geometry and an
    /// undecided tangent have separate route errors.
    pub(super) fn from_tangent(class: TangentJoinClass) -> Result<Self, RouteCertificationError> {
        match class {
            TangentJoinClass::G1Continuous => Ok(Self::StraightThrough),
            TangentJoinClass::Corner => Ok(Self::RadiusLimitedCorner),
            TangentJoinClass::ReversedTangent => Ok(Self::ReversalStop),
            TangentJoinClass::DegenerateTangent | TangentJoinClass::EndpointMismatch => {
                Err(RouteCertificationError::UnsupportedRouteGeometry)
            }
            TangentJoinClass::Unknown => Err(RouteCertificationError::PredicateUnresolved),
        }
    }
}

/// Exact corner-speed replay report for one adjacent tangent-span join.
///
/// The report carries the tangent predicate result and a solver replay of the
/// process limit applied to the candidate junction feed. For corners, the
/// replay row is the squared-speed form of the centripetal bound `v^2 <= a*r`
/// for a caller-retained blend radius. This is the path-parameterization view
/// used by Bobrow, Dubowsky, and Gibson (1985): the geometric path is retained,
/// while dynamic limits are algebraic constraints on motion along that path.
/// Yap's exact-computation discipline is preserved by accepting no numeric
/// controller proposal until those inequalities are certified exactly.
#[derive(Clone, Debug)]
pub struct CornerLookaheadJoinReport {
    /// Zero-based adjacent-span join index.
    pub index: u64,
    /// Exact endpoint/tangent predicate report used to choose the limit class.
    pub tangent_join: TangentJoinReport,
    /// Lookahead class selected from the tangent predicate report.
    pub class: CornerLookaheadJoinClass,
    /// Exact candidate feed rate at the join.
    pub candidate_corner_feed: Real,
    /// Exact maximum feed-rate cap.
    pub max_feed_rate: Real,
    /// Exact maximum centripetal acceleration cap.
    pub max_acceleration: Real,
    /// Exact retained corner/blend radius used for true corners.
    pub corner_radius: Real,
    /// Exact replay report for the feed cap, corner bound, and reversal stop.
    pub certification: CandidateCertificationReport,
}

/// Exact lookahead replay report for a retained tangent-span chain.
#[derive(Clone, Debug)]
pub struct CornerLookaheadLimitReport {
    /// Per-adjacent-join reports in traversal order.
    pub joins: Vec<CornerLookaheadJoinReport>,
    /// Number of adjacent pairs at replay time, even if rows are later removed.
    pub(super) expected_joins: usize,
}

impl CornerLookaheadLimitReport {
    /// Require a complete replay of the original join count in order.
    /// Only a single-span schedule has a valid empty replay. Recompute
    /// after numeric edits because this check does not evaluate the geometry.
    pub fn all_satisfied(&self) -> bool {
        self.first_unsatisfied_join().is_none()
    }

    /// Locate the first missing, extra or misplaced join, inconsistent tangent class or
    /// incomplete proof of the feed cap and applicable corner constraint.
    pub fn first_unsatisfied_join(&self) -> Option<usize> {
        use ConstraintKind::{Equality, GreaterOrEqual};
        crate::solve::first_incomplete_row(&self.joins, self.expected_joins, |i, join| {
            let kinds: &[_] = match join.class {
                CornerLookaheadJoinClass::StraightThrough => &[GreaterOrEqual],
                CornerLookaheadJoinClass::RadiusLimitedCorner => &[GreaterOrEqual, GreaterOrEqual],
                CornerLookaheadJoinClass::ReversalStop => &[GreaterOrEqual, Equality],
            };
            join.index != i as u64
                || !join.tangent_join.has_matching_alignment()
                || CornerLookaheadJoinClass::from_tangent(join.tangent_join.class) != Ok(join.class)
                || !crate::solve::replay_satisfied(&join.certification, kinds)
        })
    }
}

/// Certify constant-feed traversal time for a retained mixed line/arc route.
///
/// This is the curved-segment counterpart of
/// [`super::certify_constant_feed_time`]. The route length is first replayed
/// from retained path objects: lines use exact Euclidean square-root lengths,
/// explicit arcs use certified symbolic sweep lengths, and PH spans use
/// their polynomial lengths. Positive feed and nonnegative time are required.
/// The feed residual remains
/// `length - feed * time = 0`, so invalid process parameters and unsupported
/// geometry are reported before solver replay.
///
/// The first invalid cap or negative time proved during input validation
/// takes precedence over an earlier missing sign under either policy.
pub fn certify_constant_feed_time_for_path(
    route: &[FeedPathElement],
    feed_rate: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<ConstantFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    validate_timing_inputs(&feed_rate, None, None, &target_time, policy)?;
    let path_length = route_path_length(route, policy)?;
    let mut problem = Problem::default();
    let time = problem.add_variable("time", target_time.clone());
    problem.add_constraint(crate::solve::constant_feed_time_equation(
        "constant feed time",
        path_length.clone(),
        feed_rate.clone(),
        time,
    ));
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    Ok(ConstantFeedTimeReport {
        path_length,
        feed_rate,
        target_time,
        certification: certify_candidate(&analysis, &context),
    })
}

/// Certify symmetric acceleration-limited traversal for a mixed line/arc route.
///
/// The profile classification is still the exact comparison
/// `acceleration * length` versus `max_feed^2`. Lines contribute Euclidean
/// length, circular arcs contribute certified sweeps and PH spans supply
/// polynomial lengths. An undecided comparison returns
/// [`RouteCertificationError::UnknownFeedProfile`].
///
/// The first invalid cap or negative time proved during input validation
/// takes precedence over an earlier missing sign under either policy.
pub fn certify_acceleration_limited_feed_time_for_path(
    route: &[FeedPathElement],
    max_feed_rate: Real,
    acceleration: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<AccelerationLimitedFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    validate_timing_inputs(
        &max_feed_rate,
        Some(&acceleration),
        None,
        &target_time,
        policy,
    )?;
    let path_length = route_path_length(route, policy)?;
    let profile =
        classify_acceleration_limited_profile(&path_length, &max_feed_rate, &acceleration, policy)
            .ok_or(RouteCertificationError::UnknownFeedProfile)?;
    let mut problem = Problem::default();
    let time = problem.add_variable("time", target_time.clone());
    problem.add_constraint(acceleration_limited_feed_time_equation(
        "acceleration limited feed time",
        path_length.clone(),
        max_feed_rate.clone(),
        acceleration.clone(),
        time,
        profile,
    )?);
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    Ok(AccelerationLimitedFeedTimeReport {
        path_length,
        max_feed_rate,
        acceleration,
        target_time,
        profile,
        certification: certify_candidate(&analysis, &context),
    })
}

/// Certify a symmetric four-phase jerk-limited feed profile for a mixed route.
///
/// The S-curve equations are identical to
/// [`certify_symmetric_jerk_limited_feed_time`], but retained explicit arcs may
/// contribute exact symbolic sweep length. This directly addresses curved
/// route feed replay without converting arcs to polylines.
///
/// The first invalid cap or negative time proved during input validation
/// takes precedence over an earlier missing sign under either policy.
pub fn certify_symmetric_jerk_limited_feed_time_for_path(
    route: &[FeedPathElement],
    max_feed_rate: Real,
    max_acceleration: Real,
    jerk: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<JerkLimitedFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    validate_timing_inputs(
        &max_feed_rate,
        Some(&max_acceleration),
        Some(&jerk),
        &target_time,
        policy,
    )?;

    let path_length = route_path_length(route, policy)?;
    build_jerk_limited_report(
        path_length,
        max_feed_rate,
        max_acceleration,
        jerk,
        target_time,
    )
}

/// Certify a symmetric four-phase jerk-limited feed traversal time.
///
/// The retained route is measured as exact axis-aligned length. The candidate
/// time is then certified against the jerk-limited S-curve residual
/// `j*T^3 - 32*L = 0`; peak feed and peak acceleration are checked as exact
/// inequality rows `16*v_max - j*T^2 >= 0` and `4*a_max - j*T >= 0`.
///
/// A report may therefore be returned with certified violations when the
/// supplied time or limits are inconsistent. Structural input failures, such as
/// negative limits or non-axis-aligned retained geometry, are returned as
/// [`RouteCertificationError`] values before building the replay problem.
///
/// The first invalid cap or negative time proved during input validation
/// takes precedence over an earlier missing sign under either policy.
pub fn certify_symmetric_jerk_limited_feed_time(
    route: &[LinePathSegment],
    max_feed_rate: Real,
    max_acceleration: Real,
    jerk: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<JerkLimitedFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    validate_timing_inputs(
        &max_feed_rate,
        Some(&max_acceleration),
        Some(&jerk),
        &target_time,
        policy,
    )?;

    let path_length = route_axis_length(route, policy)
        .ok_or(RouteCertificationError::UnsupportedRouteGeometry)?;
    build_jerk_limited_report(
        path_length,
        max_feed_rate,
        max_acceleration,
        jerk,
        target_time,
    )
}

/// Certify exact lookahead corner-speed limits for retained tangent spans.
///
/// This is a process-constraint report for a path chain, not a mesh or stock
/// boolean. Adjacent [`TangentSpan`] values are classified by exact endpoint
/// and tangent predicates. G1 joins replay only the global feed cap; true
/// corners additionally replay `a_max * r_corner - v_corner^2 >= 0`; reversed
/// tangents replay an exact stop row `v_corner = 0`. The constraints are kept
/// denominator-free and algebraic so `hypersolve` can audit the caller's
/// candidate speed under Yap's "construct then certify" model.
/// A refused join buffer returns [`RouteCertificationError::StorageUnavailable`]
/// before the first tangent comparison.
///
/// The chain must contain at least two spans. A single strictly positive
/// radius and one nonnegative candidate feed apply to every join. For
/// individual radii, including unblended stops of radius zero, use
/// [`super::certify_lookahead_feed_schedule`]. The caller supplies the
/// blend geometry that the radius describes.
///
/// A proved invalid cap or nonpositive radius rejects the request even
/// if the candidate feed sign is unknown.
///
/// On a right-angle turn, acceleration two and radius two allow a corner
/// feed of two. Feed three passes the global cap but violates the corner row.
///
/// ```
/// use hyperlimit::{Point2, PredicatePolicy};
/// use hyperpath::{LinePathSegment, TangentSpan, certify_corner_lookahead_limits};
///
/// let policy = PredicatePolicy::STRICT;
/// let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
/// let lines = [LinePathSegment::new(p(0, 0), p(1, 0), policy).unwrap(),
///              LinePathSegment::new(p(1, 0), p(1, 1), policy).unwrap()];
/// let spans = lines.each_ref().map(TangentSpan::from_line_segment);
/// let replay = |speed: i32| certify_corner_lookahead_limits(
///     &spans, speed.into(), 3.into(), 2.into(), 2.into(), policy,
/// );
/// assert!(replay(2)?.all_satisfied());
/// let excessive = replay(3)?;
/// assert_eq!(excessive.first_unsatisfied_join(), Some(0));
/// assert_eq!(excessive.joins[0].certification.certified_violation_rows, 1);
/// # Ok::<(), hyperpath::RouteCertificationError>(())
/// ```
pub fn certify_corner_lookahead_limits(
    spans: &[TangentSpan],
    candidate_corner_feed: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    corner_radius: Real,
    policy: PredicatePolicy,
) -> Result<CornerLookaheadLimitReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if spans.len() < 2 {
        return Err(RouteCertificationError::EmptyRoute);
    }
    let mut signs = MotionSigns::default();
    signs.check(require_nonnegative_feed(&candidate_corner_feed, policy))?;
    signs.check(require_positive_feed(&max_feed_rate, policy))?;
    signs.check(require_positive_acceleration(&max_acceleration, policy))?;
    signs.check(require_positive_corner_radius(&corner_radius, policy))?;
    signs.finish()?;

    let expected_joins = spans.len() - 1;
    let mut joins = super::report_buffer(expected_joins)?;
    for (index, pair) in spans.windows(2).enumerate() {
        let tangent_join = classify_tangent_join(
            &pair[0].end,
            &pair[0].end_tangent,
            &pair[1].start,
            &pair[1].start_tangent,
            policy,
        );
        let class = CornerLookaheadJoinClass::from_tangent(tangent_join.class)?;
        let certification = certify_corner_lookahead_join_candidate(
            class,
            candidate_corner_feed.clone(),
            max_feed_rate.clone(),
            max_acceleration.clone(),
            corner_radius.clone(),
        );
        joins.push(CornerLookaheadJoinReport {
            index: index as u64,
            tangent_join,
            class,
            candidate_corner_feed: candidate_corner_feed.clone(),
            max_feed_rate: max_feed_rate.clone(),
            max_acceleration: max_acceleration.clone(),
            corner_radius: corner_radius.clone(),
            certification,
        });
    }

    Ok(CornerLookaheadLimitReport {
        joins,
        expected_joins,
    })
}

/// Computes the peak feed and acceleration from the supplied duration, then
/// replays the rest-to-rest distance identity and both peak caps.
fn build_jerk_limited_report(
    path_length: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    jerk: Real,
    target_time: Real,
) -> Result<JerkLimitedFeedTimeReport, RouteCertificationError> {
    let peak_feed_rate = (jerk.clone() * target_time.clone() * target_time.clone()
        / Real::from(16))
    .map_err(|_| RouteCertificationError::UnsupportedDivision)?;
    let peak_acceleration = (jerk.clone() * target_time.clone() / Real::from(4))
        .map_err(|_| RouteCertificationError::UnsupportedDivision)?;

    let mut problem = Problem::default();
    let time = problem.add_variable("time", target_time.clone());
    problem.add_constraint(symmetric_jerk_limited_feed_time_equation(
        "symmetric jerk limited feed time",
        path_length.clone(),
        jerk.clone(),
        time,
    ));
    problem.add_constraint(peak_feed_limit_constraint(
        "symmetric jerk peak feed limit",
        max_feed_rate.clone(),
        jerk.clone(),
        time,
    ));
    problem.add_constraint(peak_acceleration_limit_constraint(
        "symmetric jerk peak acceleration limit",
        max_acceleration.clone(),
        jerk.clone(),
        time,
    ));
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);

    Ok(JerkLimitedFeedTimeReport {
        path_length,
        max_feed_rate,
        max_acceleration,
        jerk,
        target_time,
        peak_feed_rate,
        peak_acceleration,
        certification: certify_candidate(&analysis, &context),
    })
}

/// Checks the global cap and the class-specific centripetal or stop constraint
/// for one validated candidate feed.
fn certify_corner_lookahead_join_candidate(
    class: CornerLookaheadJoinClass,
    candidate_corner_feed: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    corner_radius: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let feed = problem.add_variable("corner_feed", candidate_corner_feed);
    problem.add_constraint(corner_feed_cap_constraint(
        "lookahead corner feed cap",
        max_feed_rate,
        feed,
    ));
    match class {
        CornerLookaheadJoinClass::StraightThrough => {}
        CornerLookaheadJoinClass::RadiusLimitedCorner => {
            problem.add_constraint(corner_centripetal_limit_constraint(
                "lookahead corner centripetal limit",
                max_acceleration,
                corner_radius,
                feed,
            ));
        }
        CornerLookaheadJoinClass::ReversalStop => {
            problem.add_constraint(Constraint::equality(
                "lookahead reversal stop",
                Expr::symbol(feed.into(), "corner_feed"),
            ));
        }
    }
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    certify_candidate(&analysis, &context)
}

/// Stop at the first unavailable metric. Preserve the route size hint so
/// long mixed walks use the same balanced addition as axial measurements.
fn route_path_length(
    route: &[FeedPathElement],
    policy: PredicatePolicy,
) -> Result<Real, RouteCertificationError> {
    Real::sum_results(route.iter().map(|element| element_length(element, policy)))
}

/// Uses Euclidean line length, a certified circular sweep, or the native PH length.
/// The retained object supplies its metric independently of the caller’s predicate policy.
pub(crate) fn element_length(
    element: &FeedPathElement,
    _policy: PredicatePolicy,
) -> Result<Real, RouteCertificationError> {
    match element {
        FeedPathElement::Line(segment) => segment
            .euclidean_length()
            .map_err(|_| RouteCertificationError::UnsupportedRouteGeometry),
        FeedPathElement::ExplicitArc(arc) => arc
            .certified_sweep_length()
            .ok_or(RouteCertificationError::UnsupportedRouteGeometry),
        FeedPathElement::CubicPh(curve) => Ok(curve.exact_length()),
        FeedPathElement::QuinticPh(curve) => Ok(curve.exact_length()),
    }
}

/// Enforces the four-phase peak-feed cap as 16 V − j T² ≥ 0.
fn peak_feed_limit_constraint(
    name: impl Into<String>,
    max_feed_rate: Real,
    jerk: Real,
    time: hypersolve::VariableId,
) -> Constraint {
    let time_expr = Expr::symbol(time.into(), "time");
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(Real::from(16) * max_feed_rate)
            - Expr::real(jerk) * time_expr.clone() * time_expr,
        weight: Real::one(),
        active: true,
    }
}

/// Enforces the four-phase peak-acceleration cap as 4 A − j T ≥ 0.
fn peak_acceleration_limit_constraint(
    name: impl Into<String>,
    max_acceleration: Real,
    jerk: Real,
    time: hypersolve::VariableId,
) -> Constraint {
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(Real::from(4) * max_acceleration)
            - Expr::real(jerk) * Expr::symbol(time.into(), "time"),
        weight: Real::one(),
        active: true,
    }
}

/// Bounds the supplied junction speed by the global maximum.
fn corner_feed_cap_constraint(
    name: impl Into<String>,
    max_feed_rate: Real,
    feed: hypersolve::VariableId,
) -> Constraint {
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(max_feed_rate) - Expr::symbol(feed.into(), "corner_feed"),
        weight: Real::one(),
        active: true,
    }
}

/// Checks the squared-speed budget a r − v² on a radius-limited join.
fn corner_centripetal_limit_constraint(
    name: impl Into<String>,
    max_acceleration: Real,
    corner_radius: Real,
    feed: hypersolve::VariableId,
) -> Constraint {
    let feed_expr = Expr::symbol(feed.into(), "corner_feed");
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(max_acceleration * corner_radius) - feed_expr.clone() * feed_expr,
        weight: Real::one(),
        active: true,
    }
}

/// Accumulate missing sign proofs while checking independent motion inputs.
/// A proved domain error stops the scan immediately. Finish the scan before
/// using any of the values in a construction or solver row.
#[derive(Default)]
pub(super) struct MotionSigns {
    /// At least one required scalar sign still lacks a certificate.
    pub(super) unresolved: bool,
}

impl MotionSigns {
    /// Defer only a missing sign. Propagate every other failure unchanged.
    pub(super) fn check(
        &mut self,
        result: Result<(), RouteCertificationError>,
    ) -> Result<(), RouteCertificationError> {
        match result {
            Err(RouteCertificationError::PredicateUnresolved) => {
                self.unresolved = true;
                Ok(())
            }
            other => other,
        }
    }

    /// Require positive feed, acceleration and jerk caps in that order.
    pub(super) fn check_caps(
        &mut self,
        [feed, acceleration, jerk]: [&Real; 3],
        policy: PredicatePolicy,
    ) -> Result<(), RouteCertificationError> {
        self.check(require_positive_feed(feed, policy))?;
        self.check(require_positive_acceleration(acceleration, policy))?;
        self.check(require_positive_jerk(jerk, policy))
    }

    /// Require every sign to be proved before accepting the input.
    pub(super) fn finish(self) -> Result<(), RouteCertificationError> {
        if self.unresolved {
            Err(RouteCertificationError::PredicateUnresolved)
        } else {
            Ok(())
        }
    }
}

/// Check the selected profile's caps before its nonnegative time.
/// Both route representations use the same sign order and diagnostics.
pub(super) fn validate_timing_inputs(
    feed: &Real,
    acceleration: Option<&Real>,
    jerk: Option<&Real>,
    time: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    let mut signs = MotionSigns::default();
    signs.check(require_positive_feed(feed, policy))?;
    if let Some(limit) = acceleration {
        signs.check(require_positive_acceleration(limit, policy))?;
    }
    if let Some(limit) = jerk {
        signs.check(require_positive_jerk(limit, policy))?;
    }
    signs.check(require_nonnegative_time(time, policy))?;
    signs.finish()
}

/// Accepts a certified zero or positive duration. A proved negative time and
/// an unresolved sign have distinct diagnostics.
fn require_nonnegative_time(
    time: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(time, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeTime),
        Some(Sign::Zero | Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Accepts both a certified stop and a positive feed. Reports a negative feed or undecided sign separately.
pub(crate) fn require_nonnegative_feed(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeFeedRate),
        Some(Sign::Zero | Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Requires a positive feed cap, distinguishing a zero cap from negative or undecided input.
pub(crate) fn require_positive_feed(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeFeedRate),
        Some(Sign::Zero) => Err(RouteCertificationError::ZeroFeedRate),
        Some(Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Requires a positive acceleration magnitude, preserving zero, negative and undecided diagnostics.
pub(crate) fn require_positive_acceleration(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeAcceleration),
        Some(Sign::Zero) => Err(RouteCertificationError::ZeroAcceleration),
        Some(Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Requires a positive jerk magnitude, preserving zero, negative and undecided diagnostics.
pub(crate) fn require_positive_jerk(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeJerk),
        Some(Sign::Zero) => Err(RouteCertificationError::ZeroJerk),
        Some(Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Validates the common positive radius supplied to the chain-wide corner check.
fn require_positive_corner_radius(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeCornerRadius),
        Some(Sign::Zero) => Err(RouteCertificationError::ZeroCornerRadius),
        Some(Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}
