//! Exact lookahead feed-schedule replay for retained path chains.
//!
//! This module certifies a controller-style lookahead proposal without turning
//! it into sampled motion. Retained path elements supply exact span lengths,
//! retained tangent spans supply exact join classes, and `hypersolve` replays
//! algebraic process constraints against the proposed speeds. That is the
//! object/predicate boundary advocated by Yap, "Towards Exact Geometric
//! Computation," *Computational Geometry* 7.1-2 (1997): a numeric proposal is
//! kept as a candidate until exact predicates certify the relevant decisions.
//!
//! The span transition rows use the standard path-parameterization identity
//! `v_1^2 - v_0^2 = 2*a*L`, applied as two inequalities to bound both
//! acceleration and deceleration over a retained path length. This is the
//! same squared-speed formulation underlying Bobrow, Dubowsky, and Gibson,
//! "Time-Optimal Control of Robotic Manipulators Along Specified Paths"
//! (1985), specialized here to scalar feed along an already chosen path.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, certify_candidate,
    context_from_problem,
};

use crate::tangent::{TangentSpan, classify_tangent_join};

use super::feed::{
    CornerLookaheadJoinClass, CornerLookaheadJoinReport, CornerLookaheadLimitReport,
    FeedPathElement, MotionSigns,
};
use super::jerk_schedule::{PlannedMonotonicJerkTransition, plan_monotonic_jerk_transition};
use super::{RouteCertificationError, report_buffer};
use crate::routing::feed::element_length;
use crate::routing::feed::require_nonnegative_feed;
use crate::routing::feed::require_positive_acceleration;
use crate::routing::feed::require_positive_feed;
use crate::routing::feed::require_positive_jerk;

/// Exact local lookahead speed proposal for a retained route.
///
/// `corner_feeds` and `corner_radii` are indexed by adjacent-span join, so
/// both vectors must have `route.len() - 1` entries. At a true corner, zero
/// radius explicitly denotes an unblended source corner and therefore
/// certifies only with zero corner feed. A positive radius supplies the value
/// for the centripetal bound. The caller must establish that the radius
/// describes the actual blend. Supply a nonnegative radius even at a G1
/// join, where the centripetal bound is inactive. A reversal requires a
/// stop regardless of radius. Entry and exit feeds apply at the endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct LookaheadFeedSchedule {
    /// Exact candidate feed at the route entry.
    pub entry_feed: Real,
    /// Exact candidate feed at each adjacent-span join.
    pub corner_feeds: Vec<Real>,
    /// Exact retained blend radius, or zero for an unblended exact stop.
    pub corner_radii: Vec<Real>,
    /// Exact candidate feed at the route exit.
    pub exit_feed: Real,
}

/// Caller-owned feed ceilings and retained blend radii for exact lookahead
/// planning.
///
/// These are limits, not requested speed nodes. The planner may lower any node
/// during its forward and reverse reachability passes. A caller that requires
/// a stop sets that node's limit to zero. A positive radius permits a true
/// corner to receive a positive geometric speed ceiling; it does not by itself
/// override a zero caller limit.
#[derive(Clone, Debug, PartialEq)]
pub struct LookaheadFeedPlanningLimits {
    /// Maximum permitted feed at the route entry.
    pub maximum_entry_feed: Real,
    /// Per-join caller-owned feed ceilings.
    pub maximum_corner_feeds: Vec<Real>,
    /// Per-join retained geometric blend radii.
    pub corner_radii: Vec<Real>,
    /// Maximum permitted feed at the route exit.
    pub maximum_exit_feed: Real,
}

/// Exact two-pass lookahead proposal and its independent replay.
///
/// `effective_node_feed_limits` contains the caller, global, and geometric
/// ceilings after exact tangent classification. `forward_node_feeds` records
/// the acceleration-reachable forward pass. `schedule` contains the final
/// reverse-pass result, `caller_limit_certifications` replays every caller
/// ceiling, and `certification` independently replays every global, corner,
/// reversal, and span constraint through Hypersolve.
#[derive(Clone, Debug)]
pub struct PlannedLookaheadFeedSchedule {
    /// Effective entry, join, and exit limits in node order.
    pub effective_node_feed_limits: Vec<Real>,
    /// Node feeds after the exact forward acceleration pass.
    pub forward_node_feeds: Vec<Real>,
    /// Final exact feed schedule after reverse deceleration propagation.
    pub schedule: LookaheadFeedSchedule,
    /// Independent Hypersolve replay of every caller-owned node ceiling.
    pub caller_limit_certifications: Vec<CandidateCertificationReport>,
    /// Independent exact corner and transition replay.
    pub certification: LookaheadFeedScheduleReport,
}

impl PlannedLookaheadFeedSchedule {
    /// Require both node vectors, a caller ceiling at every node and
    /// complete corner and span evidence for the retained schedule.
    pub fn all_satisfied(&self) -> bool {
        let nodes = self.caller_limit_certifications.len();
        self.effective_node_feed_limits.len() == nodes
            && self.forward_node_feeds.len() == nodes
            && self
                .certification
                .certifies_schedule(&self.schedule, &self.caller_limit_certifications)
    }
}

/// One exact positive-node component refined as a unit for jerk feasibility.
///
/// Components are maximal contiguous runs of certifiably positive speed
/// nodes in the acceleration-only schedule. Exact zero nodes separate them,
/// so scaling one component cannot create motion through a retained stop.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct JerkFeasibleNodeComponent {
    /// First positive node index, inclusive.
    pub first_node_index: u64,
    /// Last positive node index, inclusive.
    pub last_node_index: u64,
    /// Number of exact divisions by two applied uniformly to this component.
    pub uniform_halvings: u32,
}

/// Exact lookahead schedule after bounded component-local jerk refinement.
///
/// `acceleration_plan` retains the original forward/reverse proposal. The
/// final `schedule` can only lower its positive nodes by exact powers of two;
/// exact zero nodes never move. Caller and lookahead reports replay the final
/// nodes independently, while every span with at least one positive boundary
/// retains a fully certified two-phase monotonic transition.
#[derive(Clone, Debug)]
pub struct PlannedJerkFeasibleLookaheadSchedule {
    /// Original exact acceleration-only forward/reverse proposal.
    pub acceleration_plan: PlannedLookaheadFeedSchedule,
    /// Maximal positive components and their exact refinement counts.
    pub positive_node_components: Vec<JerkFeasibleNodeComponent>,
    /// Final exact feed schedule after component-local refinement.
    pub schedule: LookaheadFeedSchedule,
    /// Independent Hypersolve replay of every final caller-owned node ceiling.
    pub caller_limit_certifications: Vec<CandidateCertificationReport>,
    /// Independent exact corner and acceleration-transition replay of final nodes.
    pub lookahead_certification: LookaheadFeedScheduleReport,
    /// One entry per element. Two zero boundary feeds give `None`; traversal
    /// of such an element requires a separate rest-to-rest profile.
    pub span_transitions: Vec<Option<PlannedMonotonicJerkTransition>>,
    /// Original number of positive runs, including runs at route endpoints.
    expected_components: usize,
    /// Number of spans touching those runs before any report edits.
    expected_transitions: usize,
}

impl PlannedJerkFeasibleLookaheadSchedule {
    /// Require both plans to cover the same spans and a proved transition
    /// exactly where a retained positive component touches a span. Check
    /// the original counts of components and transitions. Rerun planning
    /// after edits to values or positions to establish their correspondence.
    /// A zero/zero element still needs a separate rest-to-rest profile.
    pub fn all_satisfied(&self) -> bool {
        let count = self.span_transitions.len();
        self.acceleration_plan.certification.spans.len() == count
            && self.lookahead_certification.spans.len() == count
            && self.acceleration_plan.all_satisfied()
            && self
                .lookahead_certification
                .certifies_schedule(&self.schedule, &self.caller_limit_certifications)
            && self.transitions_satisfied()
    }

    /// A run of positive nodes touches the span before its first node
    /// through the span after its last node, clipped to the route. These
    /// ranges cannot overlap because runs are separated by a stop.
    fn transitions_satisfied(&self) -> bool {
        let spans = &self.span_transitions;
        if self.positive_node_components.len() != self.expected_components {
            return false;
        }
        let mut next = 0;
        let mut covered = 0;
        for component in &self.positive_node_components {
            let (Ok(first), Ok(last)) = (
                usize::try_from(component.first_node_index),
                usize::try_from(component.last_node_index),
            ) else {
                return false;
            };
            let start = first.saturating_sub(1);
            if first > last || last > spans.len() || start < next {
                return false;
            }
            let end = (last + 1).min(spans.len());
            if spans[next..start].iter().any(Option::is_some)
                || !spans[start..end].iter().all(|span| {
                    span.as_ref()
                        .is_some_and(PlannedMonotonicJerkTransition::all_satisfied)
                })
            {
                return false;
            }
            covered += end - start;
            next = end;
        }
        covered == self.expected_transitions && spans[next..].iter().all(Option::is_none)
    }
}

/// Exact acceleration-feasibility replay for one retained path element.
///
/// The replay checks feed caps at both endpoints and the symmetric
/// squared-speed travel bound `|v_1^2 - v_0^2| <= 2*a_max*L`. No time step,
/// interpolation, or floating velocity sample is introduced.
#[derive(Clone, Debug)]
pub struct LookaheadSpanTransitionReport {
    /// Zero-based path-element index.
    pub index: u64,
    /// Exact retained path-element length.
    pub path_length: Real,
    /// Exact candidate feed at the element start.
    pub start_feed: Real,
    /// Exact candidate feed at the element end.
    pub end_feed: Real,
    /// Exact maximum feed-rate cap.
    pub max_feed_rate: Real,
    /// Exact maximum acceleration/deceleration magnitude.
    pub max_acceleration: Real,
    /// Exact replay report for cap and squared-speed travel rows.
    pub certification: CandidateCertificationReport,
}

/// Exact lookahead replay report for local corner and span constraints.
#[derive(Clone, Debug)]
pub struct LookaheadFeedScheduleReport {
    /// Per-join corner speed/radius certifications.
    pub corners: CornerLookaheadLimitReport,
    /// Per-span endpoint-speed transition certifications.
    pub spans: Vec<LookaheadSpanTransitionReport>,
}

impl LookaheadFeedScheduleReport {
    /// Require a nonempty span chain and one certified corner per adjacent pair.
    /// The corner replay retains the original pair count. Recompute after
    /// changing numeric values or the correspondence between spans and joins.
    pub fn all_satisfied(&self) -> bool {
        self.spans.len().checked_sub(1) == Some(self.corners.joins.len())
            && self.corners.all_satisfied()
            && self.first_unsatisfied_span().is_none()
    }

    /// Return the first missing, extra or out-of-order span or incomplete replay of its two
    /// feed caps and both directions of the squared-speed travel bound.
    pub fn first_unsatisfied_span(&self) -> Option<usize> {
        crate::solve::first_incomplete_row(
            &self.spans,
            self.corners.expected_joins + 1,
            |i, span| {
                span.index != i as u64
                    || !crate::solve::replay_satisfied(
                        &span.certification,
                        &[ConstraintKind::GreaterOrEqual; 4],
                    )
            },
        )
    }

    /// Check node counts, the caller ceiling rows and the stored replay.
    /// This checks schedule shape only. It cannot detect edits to feed or
    /// radius values that leave the counts intact.
    fn certifies_schedule(
        &self,
        schedule: &LookaheadFeedSchedule,
        limits: &[CandidateCertificationReport],
    ) -> bool {
        schedule.corner_feeds.len() == self.corners.joins.len()
            && schedule.corner_radii.len() == self.corners.joins.len()
            && limits.len() == self.spans.len() + 1
            && limits.iter().all(|limit| {
                crate::solve::replay_satisfied(limit, &[ConstraintKind::GreaterOrEqual])
            })
            && self.all_satisfied()
    }
}

/// Check the planning arrays and scalar domains without evaluating any
/// route metric or constructing a proposal.
fn validate_planning_inputs(
    route: &[FeedPathElement],
    spans: &[TangentSpan],
    limits: &LookaheadFeedPlanningLimits,
    max_feed_rate: &Real,
    max_acceleration: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    if route.is_empty() || spans.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    if route.len() != spans.len()
        || limits.maximum_corner_feeds.len() != route.len().saturating_sub(1)
        || limits.corner_radii.len() != route.len().saturating_sub(1)
    {
        return Err(RouteCertificationError::ScheduleShapeMismatch);
    }

    validate_node_inputs(
        [&limits.maximum_entry_feed, &limits.maximum_exit_feed],
        &limits.maximum_corner_feeds,
        &limits.corner_radii,
        max_feed_rate,
        max_acceleration,
        policy,
    )
}

/// Validate entry, exit, internal feeds, radii and global limits in order.
/// A later domain violation can reject a plan or replay whose earlier
/// speed sign could not be proved.
fn validate_node_inputs(
    endpoints: [&Real; 2],
    corners: &[Real],
    radii: &[Real],
    max_feed_rate: &Real,
    max_acceleration: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    let mut signs = MotionSigns::default();
    for feed in endpoints.into_iter().chain(corners) {
        signs.check(require_nonnegative_feed(feed, policy))?;
    }
    for radius in radii {
        signs.check(require_nonnegative_corner_radius(radius, policy))?;
    }
    signs.check(require_positive_feed(max_feed_rate, policy))?;
    signs.check(require_positive_acceleration(max_acceleration, policy))?;
    signs.finish()
}

/// Plan and certify an exact forward/reverse lookahead schedule.
///
/// The proposer uses the standard squared-speed reachability relation
/// `v_next^2 <= v_current^2 + 2*a_max*length`. The forward pass propagates
/// acceleration reachability and the reverse pass propagates deceleration
/// reachability. At each true corner, the effective node limit also includes
/// `v^2 <= a_max*radius`; exact G1 joins need no geometric corner reduction,
/// while a reversal is fixed at zero. Caller-owned node limits can impose
/// additional stops or process caps.
///
/// The caller must supply the tangent spans of the same route in the same
/// order. Every speed sign and effective minimum requires certified evidence
/// under either policy. A geometric cap proved no larger than both speed
/// caps settles the join without ordering those caps. A missing decision
/// needed for the forward or reverse pass returns `PredicateUnresolved`.
/// During input validation a proved invalid feed, radius or acceleration
/// takes precedence over a missing sign on an earlier input.
/// This function constructs a candidate and then invokes
/// [`certify_lookahead_feed_schedule`] as an independent replay. No sampled
/// time step, floating proposal, or firmware behavior participates.
pub fn plan_lookahead_feed_schedule(
    route: &[FeedPathElement],
    spans: &[TangentSpan],
    limits: &LookaheadFeedPlanningLimits,
    max_feed_rate: Real,
    max_acceleration: Real,
    policy: PredicatePolicy,
) -> Result<PlannedLookaheadFeedSchedule, RouteCertificationError> {
    let policy = policy.certified_only();
    validate_planning_inputs(
        route,
        spans,
        limits,
        &max_feed_rate,
        &max_acceleration,
        policy,
    )?;

    let mut path_lengths = report_buffer(route.len())?;
    for element in route {
        path_lengths.push(element_length(element, policy)?);
    }
    let mut effective_node_feed_limits = report_buffer(route.len() + 1)?;
    effective_node_feed_limits.push(minimum_real(
        limits.maximum_entry_feed.clone(),
        max_feed_rate.clone(),
        policy,
    )?);
    for (index, pair) in spans.windows(2).enumerate() {
        let class = lookahead_join_class(&pair[0], &pair[1], policy)?;
        let geometric_limit = match class {
            CornerLookaheadJoinClass::StraightThrough => max_feed_rate.clone(),
            CornerLookaheadJoinClass::RadiusLimitedCorner => (max_acceleration.clone()
                * &limits.corner_radii[index])
                .sqrt()
                .map_err(|_| RouteCertificationError::UnsupportedRadical)?,
            CornerLookaheadJoinClass::ReversalStop => Real::zero(),
        };
        let caller = &limits.maximum_corner_feeds[index];
        let effective = match minimum_real(caller.clone(), max_feed_rate.clone(), policy) {
            Ok(cap) => minimum_real(cap, geometric_limit, policy)?,
            // A reversal or a tighter radius can settle the minimum even
            // when the two looser ceilings cannot be ordered.
            Err(RouteCertificationError::PredicateUnresolved)
                if [caller, &max_feed_rate].into_iter().all(|cap| {
                    matches!(
                        compare_reals(&geometric_limit, cap, policy).value(),
                        Some(Ordering::Less | Ordering::Equal)
                    )
                }) =>
            {
                geometric_limit
            }
            Err(error) => return Err(error),
        };
        effective_node_feed_limits.push(effective);
    }
    effective_node_feed_limits.push(minimum_real(
        limits.maximum_exit_feed.clone(),
        max_feed_rate.clone(),
        policy,
    )?);

    let doubled_acceleration = Real::from(2) * &max_acceleration;
    let mut forward_node_feeds = copy_node_values(&effective_node_feed_limits)?;
    for edge in 0..route.len() {
        let reachable = (&forward_node_feeds[edge] * &forward_node_feeds[edge]
            + &doubled_acceleration * &path_lengths[edge])
            .sqrt()
            .map_err(|_| RouteCertificationError::UnsupportedRadical)?;
        forward_node_feeds[edge + 1] =
            minimum_real(forward_node_feeds[edge + 1].clone(), reachable, policy)?;
    }

    let mut selected_node_feeds = copy_node_values(&forward_node_feeds)?;
    for edge in (0..route.len()).rev() {
        let reachable = (&selected_node_feeds[edge + 1] * &selected_node_feeds[edge + 1]
            + &doubled_acceleration * &path_lengths[edge])
            .sqrt()
            .map_err(|_| RouteCertificationError::UnsupportedRadical)?;
        selected_node_feeds[edge] =
            minimum_real(selected_node_feeds[edge].clone(), reachable, policy)?;
    }

    let schedule = schedule_from_node_feeds(&selected_node_feeds, &limits.corner_radii)?;
    let caller_limit_certifications = certify_caller_node_limits(&selected_node_feeds, limits)?;
    let certification = certify_lookahead_feed_schedule(
        route,
        spans,
        &schedule,
        max_feed_rate,
        max_acceleration,
        policy,
    )?;
    if !caller_limit_certifications
        .iter()
        .all(CandidateCertificationReport::all_satisfied)
        || !certification.all_satisfied()
    {
        return Err(RouteCertificationError::LookaheadProposalUncertified);
    }

    Ok(PlannedLookaheadFeedSchedule {
        effective_node_feed_limits,
        forward_node_feeds,
        schedule,
        caller_limit_certifications,
        certification,
    })
}

/// Plan exact lookahead nodes and conservatively refine them until every
/// nonzero-boundary monotonic jerk transition certifies.
///
/// A proved nonpositive jerk cap rejects the request immediately. If its
/// sign is unknown, the route shape and planning inputs can still prove
/// rejection before any transition is built.
///
/// The acceleration-only forward/reverse result is partitioned into maximal
/// contiguous positive-node components separated by exact zero stops. For one
/// component at a time, the planner tries the exact two-phase monotonic
/// transition on every adjacent retained span. A `JerkProposalUncertified`
/// result triggers a retry for violated or undecided replay rows. Other
/// errors propagate immediately. On each retry every node in the component is
/// divided by two exactly and the complete component is replayed again.
/// Relative node feeds inside the component are therefore retained and no zero
/// node can become positive. The halving limit applies separately to each
/// component. It bounds retries, independently of the scalar cost of a replay.
/// After the final allowed attempt an uncertified component yields
/// [`RouteCertificationError::JerkRefinementBudgetExceeded`].
///
/// This conservative construction makes no optimality claim. A refused
/// node, component, phase or transition buffer returns `StorageUnavailable`
/// immediately. The halving budget applies only to failed jerk proposals.
/// Scalar and solver allocations have separate resource requirements.
#[allow(clippy::too_many_arguments)]
pub fn plan_jerk_feasible_lookahead_schedule(
    route: &[FeedPathElement],
    spans: &[TangentSpan],
    limits: &LookaheadFeedPlanningLimits,
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
    maximum_component_halvings: u32,
    policy: PredicatePolicy,
) -> Result<PlannedJerkFeasibleLookaheadSchedule, RouteCertificationError> {
    let policy = policy.certified_only();
    if let Err(error) = require_positive_jerk(&max_jerk, policy) {
        if error == RouteCertificationError::PredicateUnresolved {
            validate_planning_inputs(
                route,
                spans,
                limits,
                &max_feed_rate,
                &max_acceleration,
                policy,
            )?;
        }
        return Err(error);
    }
    let acceleration_plan = plan_lookahead_feed_schedule(
        route,
        spans,
        limits,
        max_feed_rate.clone(),
        max_acceleration.clone(),
        policy,
    )?;
    let mut selected_node_feeds = schedule_node_feeds(&acceleration_plan.schedule)?;
    let mut components = positive_node_components(&selected_node_feeds, policy)?;
    let mut expected_transitions = 0;
    for component in &mut components {
        let first_node = component.first_node_index as usize;
        let last_node = component.last_node_index as usize;
        let first_span = first_node.saturating_sub(1);
        let last_span = last_node.min(route.len().saturating_sub(1));
        // A stop separates runs, so their covered span ranges are disjoint.
        expected_transitions += last_span + 1 - first_span;
        loop {
            let mut component_certifies = true;
            for span_index in first_span..=last_span {
                match plan_span_monotonic_transition(
                    &route[span_index],
                    &selected_node_feeds[span_index],
                    &selected_node_feeds[span_index + 1],
                    max_feed_rate.clone(),
                    max_acceleration.clone(),
                    max_jerk.clone(),
                    policy,
                ) {
                    Ok(Some(_)) => {}
                    Ok(None) => {
                        return Err(RouteCertificationError::JerkProposalUncertified);
                    }
                    Err(RouteCertificationError::JerkProposalUncertified) => {
                        component_certifies = false;
                        break;
                    }
                    Err(error) => return Err(error),
                }
            }
            if component_certifies {
                break;
            }
            if component.uniform_halvings == maximum_component_halvings {
                return Err(RouteCertificationError::JerkRefinementBudgetExceeded);
            }
            for feed in &mut selected_node_feeds[first_node..=last_node] {
                *feed = (&*feed / Real::from(2))
                    .map_err(|_| RouteCertificationError::UnsupportedDivision)?;
            }
            component.uniform_halvings += 1;
        }
    }

    let schedule = schedule_from_node_feeds(&selected_node_feeds, &limits.corner_radii)?;
    let caller_limit_certifications = certify_caller_node_limits(&selected_node_feeds, limits)?;
    let lookahead_certification = certify_lookahead_feed_schedule(
        route,
        spans,
        &schedule,
        max_feed_rate.clone(),
        max_acceleration.clone(),
        policy,
    )?;
    let mut span_transitions = report_buffer(route.len())?;
    for (index, element) in route.iter().enumerate() {
        span_transitions.push(plan_span_monotonic_transition(
            element,
            &selected_node_feeds[index],
            &selected_node_feeds[index + 1],
            max_feed_rate.clone(),
            max_acceleration.clone(),
            max_jerk.clone(),
            policy,
        )?);
    }
    if !caller_limit_certifications
        .iter()
        .all(CandidateCertificationReport::all_satisfied)
        || !lookahead_certification.all_satisfied()
        || !span_transitions
            .iter()
            .flatten()
            .all(PlannedMonotonicJerkTransition::all_satisfied)
    {
        return Err(RouteCertificationError::JerkProposalUncertified);
    }

    Ok(PlannedJerkFeasibleLookaheadSchedule {
        acceleration_plan,
        expected_components: components.len(),
        expected_transitions,
        positive_node_components: components,
        schedule,
        caller_limit_certifications,
        lookahead_certification,
        span_transitions,
    })
}

/// Certify a local lookahead feed schedule for a retained mixed path.
///
/// The caller must supply corresponding route and tangent spans in traversal
/// order. Array shape is checked at entry. Refused join or span report
/// storage returns [`RouteCertificationError::StorageUnavailable`].
/// Signs and join classes must be
/// certified under either policy. For well-formed inputs, inspect the returned
/// [`LookaheadFeedScheduleReport::all_satisfied`] verdict. For each
/// internal join, exact tangent predicates select whether the proposed corner
/// feed is straight-through, radius-limited, or a required stop. For each path
/// element, exact length plus endpoint speeds replay the squared-speed
/// acceleration bound. An unknown entry or exit sign leaves the other
/// node feeds, radii and global limits available to prove rejection.
///
/// Erkorkmaz and Altintas, "High speed CNC system design.
/// Part I" (2001), discuss jerk-limited controller trajectories; this function
/// deliberately stays one layer lower by certifying the lookahead speed nodes
/// that such a trajectory generator would later consume.
pub fn certify_lookahead_feed_schedule(
    route: &[FeedPathElement],
    spans: &[TangentSpan],
    schedule: &LookaheadFeedSchedule,
    max_feed_rate: Real,
    max_acceleration: Real,
    policy: PredicatePolicy,
) -> Result<LookaheadFeedScheduleReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() || spans.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    if route.len() != spans.len()
        || schedule.corner_feeds.len() != route.len().saturating_sub(1)
        || schedule.corner_radii.len() != route.len().saturating_sub(1)
    {
        return Err(RouteCertificationError::ScheduleShapeMismatch);
    }

    validate_node_inputs(
        [&schedule.entry_feed, &schedule.exit_feed],
        &schedule.corner_feeds,
        &schedule.corner_radii,
        &max_feed_rate,
        &max_acceleration,
        policy,
    )?;

    let corners = certify_local_corner_limits(
        spans,
        &schedule.corner_feeds,
        &schedule.corner_radii,
        max_feed_rate.clone(),
        max_acceleration.clone(),
        policy,
    )?;

    let mut span_reports = report_buffer(route.len())?;
    for (index, element) in route.iter().enumerate() {
        let path_length = element_length(element, policy)?;
        let start_feed = if index == 0 {
            schedule.entry_feed.clone()
        } else {
            schedule.corner_feeds[index - 1].clone()
        };
        let end_feed = schedule
            .corner_feeds
            .get(index)
            .cloned()
            .unwrap_or_else(|| schedule.exit_feed.clone());
        let certification = certify_span_transition_candidate(
            path_length.clone(),
            start_feed.clone(),
            end_feed.clone(),
            max_feed_rate.clone(),
            max_acceleration.clone(),
        );
        span_reports.push(LookaheadSpanTransitionReport {
            index: index as u64,
            path_length,
            start_feed,
            end_feed,
            max_feed_rate: max_feed_rate.clone(),
            max_acceleration: max_acceleration.clone(),
            certification,
        });
    }

    Ok(LookaheadFeedScheduleReport {
        corners,
        spans: span_reports,
    })
}

/// Classifies each adjacent tangent pair and replays that join’s own radius and speed in traversal order.
fn certify_local_corner_limits(
    spans: &[TangentSpan],
    corner_feeds: &[Real],
    corner_radii: &[Real],
    max_feed_rate: Real,
    max_acceleration: Real,
    policy: PredicatePolicy,
) -> Result<CornerLookaheadLimitReport, RouteCertificationError> {
    let expected_joins = spans.len() - 1;
    let mut joins = report_buffer(expected_joins)?;
    for (index, pair) in spans.windows(2).enumerate() {
        let tangent_join = classify_tangent_join(
            &pair[0].end,
            &pair[0].end_tangent,
            &pair[1].start,
            &pair[1].start_tangent,
            policy,
        );
        let class = CornerLookaheadJoinClass::from_tangent(tangent_join.class)?;
        let certification = certify_corner_candidate(
            class,
            corner_feeds[index].clone(),
            max_feed_rate.clone(),
            max_acceleration.clone(),
            corner_radii[index].clone(),
        );
        joins.push(CornerLookaheadJoinReport {
            index: index as u64,
            tangent_join,
            class,
            candidate_corner_feed: corner_feeds[index].clone(),
            max_feed_rate: max_feed_rate.clone(),
            max_acceleration: max_acceleration.clone(),
            corner_radius: corner_radii[index].clone(),
            certification,
        });
    }
    Ok(CornerLookaheadLimitReport {
        joins,
        expected_joins,
    })
}

/// Replays the local speed cap and, where required, the centripetal inequality or exact zero-speed equality.
fn certify_corner_candidate(
    class: CornerLookaheadJoinClass,
    candidate_corner_feed: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    corner_radius: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let feed = problem.add_variable("corner_feed", candidate_corner_feed);
    problem.add_constraint(feed_cap_constraint(
        "lookahead local corner feed cap",
        max_feed_rate,
        feed,
        "corner_feed",
    ));
    match class {
        CornerLookaheadJoinClass::StraightThrough => {}
        CornerLookaheadJoinClass::RadiusLimitedCorner => {
            let feed_expr = Expr::symbol(feed.into(), "corner_feed");
            problem.add_constraint(Constraint {
                name: "lookahead local corner centripetal limit".to_string(),
                kind: ConstraintKind::GreaterOrEqual,
                residual: Expr::real(max_acceleration * corner_radius)
                    - feed_expr.clone() * feed_expr,
                weight: Real::one(),
                active: true,
            });
        }
        CornerLookaheadJoinClass::ReversalStop => {
            problem.add_constraint(Constraint::equality(
                "lookahead local reversal stop",
                Expr::symbol(feed.into(), "corner_feed"),
            ));
        }
    }
    certify_problem(problem)
}

/// Checks both endpoint caps and both signs of the squared-speed change against 2 a L.
fn certify_span_transition_candidate(
    path_length: Real,
    start_feed: Real,
    end_feed: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let start = problem.add_variable("start_feed", start_feed);
    let end = problem.add_variable("end_feed", end_feed);
    problem.add_constraint(feed_cap_constraint(
        "lookahead span start feed cap",
        max_feed_rate.clone(),
        start,
        "start_feed",
    ));
    problem.add_constraint(feed_cap_constraint(
        "lookahead span end feed cap",
        max_feed_rate,
        end,
        "end_feed",
    ));

    let start_expr = Expr::symbol(start.into(), "start_feed");
    let end_expr = Expr::symbol(end.into(), "end_feed");
    let travel_budget = Expr::real(Real::from(2) * max_acceleration * path_length);
    let start_sq = start_expr.clone() * start_expr;
    let end_sq = end_expr.clone() * end_expr;
    problem.add_constraint(Constraint {
        name: "lookahead span acceleration distance".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: travel_budget.clone() - (end_sq.clone() - start_sq.clone()),
        weight: Real::one(),
        active: true,
    });
    problem.add_constraint(Constraint {
        name: "lookahead span deceleration distance".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: travel_budget - (start_sq - end_sq),
        weight: Real::one(),
        active: true,
    });
    certify_problem(problem)
}

/// Copy speeds or radii in node order after reserving the full destination.
fn copy_node_values(values: &[Real]) -> Result<Vec<Real>, RouteCertificationError> {
    let mut result = report_buffer(values.len())?;
    result.extend_from_slice(values);
    Ok(result)
}

/// Collect entry, internal and exit feeds in route order for component refinement.
fn schedule_node_feeds(
    schedule: &LookaheadFeedSchedule,
) -> Result<Vec<Real>, RouteCertificationError> {
    let mut nodes = report_buffer(schedule.corner_feeds.len() + 2)?;
    nodes.push(schedule.entry_feed.clone());
    nodes.extend_from_slice(&schedule.corner_feeds);
    nodes.push(schedule.exit_feed.clone());
    Ok(nodes)
}

/// Split the validated node sequence into endpoints and one feed per radius.
fn schedule_from_node_feeds(
    node_feeds: &[Real],
    corner_radii: &[Real],
) -> Result<LookaheadFeedSchedule, RouteCertificationError> {
    let exit = node_feeds.len() - 1;
    Ok(LookaheadFeedSchedule {
        entry_feed: node_feeds[0].clone(),
        corner_feeds: copy_node_values(&node_feeds[1..exit])?,
        corner_radii: copy_node_values(corner_radii)?,
        exit_feed: node_feeds[exit].clone(),
    })
}

/// Record each inclusive run of positive feeds before refinement. Allocate
/// only as runs are found, so a schedule of stops needs no component storage.
fn positive_node_components(
    node_feeds: &[Real],
    policy: PredicatePolicy,
) -> Result<Vec<JerkFeasibleNodeComponent>, RouteCertificationError> {
    let mut components = Vec::new();
    let mut node_index = 0;
    while node_index < node_feeds.len() {
        if !feed_is_positive(&node_feeds[node_index], policy)? {
            node_index += 1;
            continue;
        }
        let first_node = node_index;
        while node_index + 1 < node_feeds.len()
            && feed_is_positive(&node_feeds[node_index + 1], policy)?
        {
            node_index += 1;
        }
        components
            .try_reserve(1)
            .map_err(|_| RouteCertificationError::StorageUnavailable {
                elements: components.len() + 1,
                element_bytes: std::mem::size_of::<JerkFeasibleNodeComponent>(),
            })?;
        components.push(JerkFeasibleNodeComponent {
            first_node_index: first_node as u64,
            last_node_index: node_index as u64,
            uniform_halvings: 0,
        });
        node_index += 1;
    }
    Ok(components)
}

/// Leaves zero/zero boundary nodes without a monotonic transition. Otherwise
/// plans and independently checks the two-phase traversal of this element.
#[allow(clippy::too_many_arguments)]
fn plan_span_monotonic_transition(
    element: &FeedPathElement,
    start_feed: &Real,
    end_feed: &Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
    policy: PredicatePolicy,
) -> Result<Option<PlannedMonotonicJerkTransition>, RouteCertificationError> {
    if !feed_is_positive(start_feed, policy)? && !feed_is_positive(end_feed, policy)? {
        return Ok(None);
    }
    plan_monotonic_jerk_transition(
        element,
        start_feed.clone(),
        end_feed.clone(),
        max_feed_rate,
        max_acceleration,
        max_jerk,
        policy,
    )
    .map(Some)
}

/// Distinguishes a certified stop from motion and returns a typed error for a negative or undecided feed.
fn feed_is_positive(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<bool, RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeFeedRate),
        Some(Sign::Zero) => Ok(false),
        Some(Sign::Positive) => Ok(true),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Pairs each selected node with the corresponding previously shape-checked caller ceiling.
fn certify_caller_node_limits(
    selected_node_feeds: &[Real],
    limits: &LookaheadFeedPlanningLimits,
) -> Result<Vec<CandidateCertificationReport>, RouteCertificationError> {
    let caller_node_limits = std::iter::once(&limits.maximum_entry_feed)
        .chain(limits.maximum_corner_feeds.iter())
        .chain(std::iter::once(&limits.maximum_exit_feed));
    let mut reports = report_buffer(selected_node_feeds.len())?;
    for (candidate, maximum) in selected_node_feeds.iter().zip(caller_node_limits) {
        reports.push(certify_node_limit_candidate(
            candidate.clone(),
            maximum.clone(),
        ));
    }
    Ok(reports)
}

/// Checks that the selected feed leaves nonnegative headroom under its caller ceiling.
fn certify_node_limit_candidate(
    candidate_feed: Real,
    maximum_feed: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let feed = problem.add_variable("planned_feed", candidate_feed);
    problem.add_constraint(feed_cap_constraint(
        "lookahead caller node feed cap",
        maximum_feed,
        feed,
        "planned_feed",
    ));
    certify_problem(problem)
}

/// Builds a nonnegative cap-minus-feed residual for the indicated solver variable.
fn feed_cap_constraint(
    name: impl Into<String>,
    max_feed_rate: Real,
    feed: hypersolve::VariableId,
    symbol_name: &'static str,
) -> Constraint {
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(max_feed_rate) - Expr::symbol(feed.into(), symbol_name),
        weight: Real::one(),
        active: true,
    }
}

/// Analyzes the active rows and replays their assigned variable values with Hypersolve’s default bounded configuration.
fn certify_problem(problem: Problem) -> CandidateCertificationReport {
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    certify_candidate(&analysis, &context)
}

/// Accepts zero as an explicit unblended radius and propagates negative or undecided signs.
fn require_nonnegative_corner_radius(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeCornerRadius),
        Some(Sign::Zero | Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// Converts a tangent decision at the common endpoint into the corresponding junction constraint.
fn lookahead_join_class(
    incoming: &TangentSpan,
    outgoing: &TangentSpan,
    policy: PredicatePolicy,
) -> Result<CornerLookaheadJoinClass, RouteCertificationError> {
    let tangent_join = classify_tangent_join(
        &incoming.end,
        &incoming.end_tangent,
        &outgoing.start,
        &outgoing.start_tangent,
        policy,
    );
    CornerLookaheadJoinClass::from_tangent(tangent_join.class)
}

/// Returns the lower feed after a certified comparison. Exact ties retain the left value.
fn minimum_real(
    left: Real,
    right: Real,
    policy: PredicatePolicy,
) -> Result<Real, RouteCertificationError> {
    match compare_reals(&left, &right, policy).value() {
        Some(Ordering::Less | Ordering::Equal) => Ok(left),
        Some(Ordering::Greater) => Ok(right),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}
