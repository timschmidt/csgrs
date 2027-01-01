//! Exact jerk-ramp feed-schedule replay for retained route spans.
//!
//! This module certifies per-span motion proposals whose acceleration varies
//! linearly from `a0` to `a1` over an exact time `T`. The retained route
//! supplies exact path length, while `hypersolve` replays the kinematic
//! equalities and process inequalities without sampled controller traces.
//! Inspect the complete report before using a proposal. A successful call
//! can return violated or undecided rows. The verdict checks the original
//! counts, retained indices, row kinds and statuses. It cannot authenticate
//! edited values or substituted records. Repeat replay after edits.
//!
//! A schedule buffer that exceeds the host layout gives
//! [`RouteCertificationError::ReportTooLarge`]. A refused reservation gives
//! [`RouteCertificationError::StorageUnavailable`]. These checks cover the
//! phase proposals and span, element, phase and continuity report arrays.
//! Allocations inside scalar operations and solver models are separate.
//!
//! The equations are the constant-jerk span identities used in jerk-limited
//! CNC trajectory generation, e.g. Erkorkmaz and Altintas, "High speed CNC
//! system design. Part I: jerk limited trajectory generation and quintic
//! spline interpolation" (2001). They are also a local path-parameterization
//! replay in the sense of Bobrow, Dubowsky, and Gibson, "Time-Optimal Control
//! of Robotic Manipulators Along Specified Paths" (1985): path geometry is
//! fixed first, then exact scalar motion constraints are certified over it.

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, certify_candidate,
    context_from_problem,
};

use super::feed::{FeedPathElement, MotionSigns};
use super::{RouteCertificationError, report_buffer};
use crate::routing::feed::element_length;
use crate::routing::feed::require_nonnegative_feed;
use crate::solve::{first_incomplete_row, replay_satisfied};

/// Exact constant-jerk proposal for one retained path span.
#[derive(Clone, Debug, PartialEq)]
pub struct JerkRampSpanProposal {
    /// Exact feed at the span start.
    pub start_feed: Real,
    /// Exact feed at the span end.
    pub end_feed: Real,
    /// Exact signed acceleration at the span start.
    pub start_acceleration: Real,
    /// Exact signed acceleration at the span end.
    pub end_acceleration: Real,
    /// Exact traversal time for the span.
    pub traversal_time: Real,
}

/// Exact replay report for one jerk-ramp span.
#[derive(Clone, Debug)]
pub struct JerkRampSpanReport {
    /// Zero-based retained route element index.
    pub index: u64,
    /// Exact retained path length for this span.
    pub path_length: Real,
    /// Exact span proposal replayed by `hypersolve`.
    pub proposal: JerkRampSpanProposal,
    /// Exact maximum feed-rate cap.
    pub max_feed_rate: Real,
    /// Exact maximum absolute acceleration cap.
    pub max_acceleration: Real,
    /// Exact maximum absolute jerk cap.
    pub max_jerk: Real,
    /// Endpoint and jerk bounds, integral identities and midpoint feed
    /// bounds, plus two whole-phase bounds unless an endpoint acceleration
    /// has a zero rational scale.
    pub certification: CandidateCertificationReport,
}

/// Exact report for a retained multi-span jerk-ramp schedule.
#[derive(Clone, Debug)]
pub struct JerkRampFeedScheduleReport {
    /// Per-route-element jerk-ramp certifications.
    pub spans: Vec<JerkRampSpanReport>,
    /// Number of route elements at replay time, independent of later changes to the list.
    expected_spans: usize,
}

/// Exact constant-jerk phase proposal inside one retained route element.
///
/// A multi-phase controller schedule splits one path element into exact scalar
/// phase lengths. Each phase then reuses [`JerkRampSpanProposal`] for the
/// constant-jerk kinematics, and the element-level report certifies that
/// adjacent phase endpoint states match and that phase lengths sum to the
/// retained route length.
#[derive(Clone, Debug, PartialEq)]
pub struct JerkRampPhaseProposal {
    /// Exact path length assigned to this phase.
    pub path_length: Real,
    /// Exact constant-jerk kinematic proposal for this phase.
    pub ramp: JerkRampSpanProposal,
}

/// Exact replay report for one constant-jerk phase.
#[derive(Clone, Debug)]
pub struct JerkRampPhaseReport {
    /// Zero-based phase index within the retained route element.
    pub index: u64,
    /// Exact phase proposal replayed by `hypersolve`.
    pub proposal: JerkRampPhaseProposal,
    /// Exact solver report for this phase's local kinematic rows.
    pub certification: CandidateCertificationReport,
}

/// Exact multi-phase replay report for one retained route element.
#[derive(Clone, Debug)]
pub struct JerkRampElementPhaseReport {
    /// Zero-based retained route element index.
    pub index: u64,
    /// Exact retained route element length.
    pub route_length: Real,
    /// Per-phase constant-jerk replay reports.
    pub phases: Vec<JerkRampPhaseReport>,
    /// Number of phases in this element at replay time, independent of later changes to the list.
    expected_phases: usize,
    /// Exact replay that phase lengths sum to [`Self::route_length`].
    pub length_certification: CandidateCertificationReport,
    /// Exact replay that adjacent phase feed and acceleration states match.
    pub continuity: Vec<CandidateCertificationReport>,
}

/// Exact retained multi-phase jerk schedule report.
#[derive(Clone, Debug)]
pub struct MultiPhaseJerkRampFeedScheduleReport {
    /// Per-route-element multi-phase certifications.
    pub elements: Vec<JerkRampElementPhaseReport>,
    /// Number of route elements at replay time, independent of later changes to the list.
    expected_elements: usize,
}

/// Conservative zero-acceleration-boundary transition and its independent
/// multi-phase replay.
///
/// The transition uses the complete retained element for a monotonic change
/// from one nonnegative feed to another. It consists of two equal-time
/// constant-jerk phases whose shared acceleration is signed. Both profile
/// endpoints have exactly zero acceleration and the feed never overshoots the
/// two requested boundary values.
#[derive(Clone, Debug)]
pub struct PlannedMonotonicJerkTransition {
    /// Exact two-phase proposal in traversal order.
    pub phases: Vec<JerkRampPhaseProposal>,
    /// Independent replay of requested boundaries and monotonic shared feed.
    pub construction_certification: CandidateCertificationReport,
    /// Independent Hypersolve replay of both phases, their sum, and continuity.
    pub certification: JerkRampElementPhaseReport,
}

impl PlannedMonotonicJerkTransition {
    /// Require both proposed phases, both phase replays and the seven
    /// boundary, shared-state and monotonicity checks for this transition.
    pub fn all_satisfied(&self) -> bool {
        use ConstraintKind::{Equality, GreaterOrEqual};
        self.phases.len() == 2
            && self.certification.phases.len() == 2
            && self.certification.index == 0
            && replay_satisfied(
                &self.construction_certification,
                &[
                    Equality,
                    Equality,
                    Equality,
                    Equality,
                    Equality,
                    GreaterOrEqual,
                    GreaterOrEqual,
                ],
            )
            && self.certification.all_satisfied()
    }
}

/// Require the five endpoint and jerk caps, two integral identities and
/// both midpoint bounds. The general quadratic replay adds two interior
/// bounds. Only a structural zero at an acceleration endpoint justifies
/// omitting them, as in the original constant-jerk model.
fn ramp_satisfied(report: &CandidateCertificationReport, ramp: &JerkRampSpanProposal) -> bool {
    use ConstraintKind::{Equality, GreaterOrEqual as Bound};
    /// Row kinds in the order built by `certify_jerk_ramp_span_candidate`.
    /// The first nine include both midpoint checks. Only the final two
    /// whole-phase bounds can be omitted when acceleration has one sign
    /// because its affine profile starts or ends at a structural zero.
    const ROWS: [ConstraintKind; 11] = [
        Bound, Bound, Bound, Bound, Bound, Equality, Equality, Bound, Bound, Bound, Bound,
    ];
    match report.rows.len() {
        9 => {
            // Planned ramps retain a rational zero at one end. A symbolic
            // value may also have a zero scale, so keep the general test.
            let ends = [&ramp.start_acceleration, &ramp.end_acceleration];
            replay_satisfied(report, &ROWS[..9])
                && (ends
                    .iter()
                    .any(|a| a.exact_rational_ref().is_some_and(|r| r.is_zero()))
                    || ends.iter().any(|a| a.definitely_zero()))
        }
        11 => replay_satisfied(report, &ROWS),
        _ => false,
    }
}

impl JerkRampFeedScheduleReport {
    /// Require proved kinematic rows for every original span, in order.
    /// Rerun replay after numeric edits. This check inspects retained evidence.
    pub fn all_satisfied(&self) -> bool {
        !self.spans.is_empty() && self.first_unsatisfied_span().is_none()
    }

    /// Locate the first missing, extra, misplaced or uncertified span.
    pub fn first_unsatisfied_span(&self) -> Option<usize> {
        first_incomplete_row(&self.spans, self.expected_spans, |i, span| {
            span.index != i as u64 || !ramp_satisfied(&span.certification, &span.proposal)
        })
    }
}

impl JerkRampElementPhaseReport {
    /// Require at least one phase, the length identity and a feed and
    /// acceleration equality for each adjacent pair of phases.
    pub fn all_satisfied(&self) -> bool {
        self.phases.len().checked_sub(1) == Some(self.continuity.len())
            && self.first_unsatisfied_phase().is_none()
            && replay_satisfied(&self.length_certification, &[ConstraintKind::Equality])
            && self
                .continuity
                .iter()
                .all(|pair| replay_satisfied(pair, &[ConstraintKind::Equality; 2]))
    }

    /// Locate the first missing, extra, misplaced or unproved phase. Length and continuity
    /// belong to the element and can fail even when this returns `None`.
    pub fn first_unsatisfied_phase(&self) -> Option<usize> {
        first_incomplete_row(&self.phases, self.expected_phases, |i, phase| {
            phase.index != i as u64 || !ramp_satisfied(&phase.certification, &phase.proposal.ramp)
        })
    }
}

impl MultiPhaseJerkRampFeedScheduleReport {
    /// Require the original number of ordered elements with proved phase chains.
    pub fn all_satisfied(&self) -> bool {
        !self.elements.is_empty() && self.first_unsatisfied_element().is_none()
    }

    /// Locate the first missing, extra, misplaced or uncertified element.
    pub fn first_unsatisfied_element(&self) -> Option<usize> {
        first_incomplete_row(&self.elements, self.expected_elements, |i, element| {
            element.index != i as u64 || !element.all_satisfied()
        })
    }
}

/// Plan and certify a monotonic jerk-limited transition over one retained
/// element.
///
/// Let `v0` and `v1` be nonnegative boundary feeds with `v0 + v1 > 0` and let
/// `L` be the exact retained element length. Each of the two phases has exact
/// duration
///
/// `T = L / (v0 + v1)`.
///
/// The first phase changes acceleration from zero to
/// `a = (v1 - v0) / T`; the second changes it back to zero. Their shared feed
/// is `(v0 + v1) / 2`, and their exact lengths are
/// `T*(5*v0 + v1)/6` and `L` minus that first length. This consumes the whole
/// span without a feed overshoot, works for acceleration, deceleration, and
/// equal positive feeds, and leaves zero acceleration for adjacent profiles.
///
/// A positive-length span with both boundary feeds zero requires an internal
/// peak and is deliberately rejected here; a rest-to-rest proposer owns that
/// separate policy. The returned proposal is released only if
/// [`certify_multi_phase_jerk_ramp_feed_schedule`] independently certifies its
/// phase kinematics, feed/acceleration/jerk limits, length sum, and continuity.
/// Both policies require certified signs. A proved invalid endpoint or cap
/// takes precedence over a missing sign on an earlier input.
pub fn plan_monotonic_jerk_transition(
    element: &FeedPathElement,
    start_feed: Real,
    end_feed: Real,
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
    policy: PredicatePolicy,
) -> Result<PlannedMonotonicJerkTransition, RouteCertificationError> {
    let policy = policy.certified_only();
    let mut signs = MotionSigns::default();
    signs.check(require_nonnegative_feed(&start_feed, policy))?;
    signs.check(require_nonnegative_feed(&end_feed, policy))?;
    signs.check_caps([&max_feed_rate, &max_acceleration, &max_jerk], policy)?;
    signs.finish()?;

    let path_length = element_length(element, policy)?;
    require_positive_length(&path_length, policy)?;
    let feed_sum = &start_feed + &end_feed;
    match classify_real_sign(&feed_sum, policy).value() {
        Some(Sign::Zero) => return Err(RouteCertificationError::ZeroBoundaryFeeds),
        Some(Sign::Positive) => {}
        Some(Sign::Negative) => return Err(RouteCertificationError::NegativeFeedRate),
        None => return Err(RouteCertificationError::PredicateUnresolved),
    }

    let phase_time =
        (&path_length / &feed_sum).map_err(|_| RouteCertificationError::UnsupportedDivision)?;
    let shared_feed =
        (&feed_sum / Real::from(2)).map_err(|_| RouteCertificationError::UnsupportedDivision)?;
    let shared_acceleration = ((&end_feed - &start_feed) / &phase_time)
        .map_err(|_| RouteCertificationError::UnsupportedDivision)?;
    let first_length = (&phase_time * (Real::from(5) * &start_feed + &end_feed) / Real::from(6))
        .map_err(|_| RouteCertificationError::UnsupportedDivision)?;
    let second_length = &path_length - &first_length;
    let mut phases = report_buffer(2)?;
    phases.extend([
        JerkRampPhaseProposal {
            path_length: first_length,
            ramp: JerkRampSpanProposal {
                start_feed: start_feed.clone(),
                end_feed: shared_feed.clone(),
                start_acceleration: Real::zero(),
                end_acceleration: shared_acceleration.clone(),
                traversal_time: phase_time.clone(),
            },
        },
        JerkRampPhaseProposal {
            path_length: second_length,
            ramp: JerkRampSpanProposal {
                start_feed: shared_feed,
                end_feed: end_feed.clone(),
                start_acceleration: shared_acceleration,
                end_acceleration: Real::zero(),
                traversal_time: phase_time,
            },
        },
    ]);
    let construction_certification =
        certify_monotonic_transition_construction(&phases, start_feed.clone(), end_feed.clone());
    let mut report = certify_multi_phase_jerk_ramp_feed_schedule(
        std::slice::from_ref(element),
        std::slice::from_ref(&phases),
        max_feed_rate,
        max_acceleration,
        max_jerk,
        policy,
    )?;
    if !construction_certification.all_satisfied() || !report.all_satisfied() {
        return Err(RouteCertificationError::JerkProposalUncertified);
    }
    let certification = report
        .elements
        .pop()
        .ok_or(RouteCertificationError::JerkProposalUncertified)?;

    Ok(PlannedMonotonicJerkTransition {
        phases,
        construction_certification,
        certification,
    })
}

/// Certify a retained per-span constant-jerk feed schedule.
///
/// Each route element is measured exactly, then paired with one
/// [`JerkRampSpanProposal`]. The replay checks endpoint feed caps, signed
/// acceleration caps, jerk cap `(j*T)^2 - (a1-a0)^2 >= 0`, the velocity
/// identity `2*(v1-v0) - (a0+a1)*T = 0`, and the denominator-free length
/// identity `6*L - 6*v0*T - (2*a0+a1)*T^2 = 0`. A midpoint feed cap is also
/// replayed from `v(T/2) = v0 + T*(3*a0+a1)/8`. If either endpoint
/// acceleration has a zero rational scale, affine acceleration cannot
/// change sign inside the span. The endpoint bounds then cover the
/// entire interval. Otherwise two additional rows use the quadratic
/// Bernstein coefficients of `v(t)` and `max_feed_rate − v(t)` to check
/// both bounds, including extrema away from the midpoint.
///
/// Input signs require certified decisions under either policy. For valid inputs,
/// inspect [`JerkRampFeedScheduleReport::all_satisfied`] for the replay verdict.
/// The report checks each element independently. A caller assembling elements
/// must also establish continuity at their joins. Both slices must have
/// the same nonzero length. Feeds must be nonnegative and durations and
/// caps strictly positive. After a missing sign, only the remaining input
/// signs are checked. A proved domain error in any later proposal takes
/// precedence over `PredicateUnresolved`. A refused span array gives
/// `StorageUnavailable`.
pub fn certify_jerk_ramp_feed_schedule(
    route: &[FeedPathElement],
    proposals: &[JerkRampSpanProposal],
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
    policy: PredicatePolicy,
) -> Result<JerkRampFeedScheduleReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    if route.len() != proposals.len() {
        return Err(RouteCertificationError::ScheduleShapeMismatch);
    }
    let mut signs = MotionSigns::default();
    signs.check_caps([&max_feed_rate, &max_acceleration, &max_jerk], policy)?;
    // With an unknown cap only the remaining input signs can decide rejection.
    let mut spans = if signs.unresolved {
        Vec::new()
    } else {
        report_buffer(route.len())?
    };
    for (index, (element, proposal)) in route.iter().zip(proposals).enumerate() {
        validate_proposal(proposal, policy, &mut signs)?;
        if signs.unresolved {
            continue;
        }
        let path_length = element_length(element, policy)?;
        let certification = certify_jerk_ramp_span_candidate(
            path_length.clone(),
            proposal,
            max_feed_rate.clone(),
            max_acceleration.clone(),
            max_jerk.clone(),
        );
        spans.push(JerkRampSpanReport {
            index: index as u64,
            path_length,
            proposal: proposal.clone(),
            max_feed_rate: max_feed_rate.clone(),
            max_acceleration: max_acceleration.clone(),
            max_jerk: max_jerk.clone(),
            certification,
        });
    }

    signs.finish()?;
    Ok(JerkRampFeedScheduleReport {
        spans,
        expected_spans: route.len(),
    })
}

/// Certify a retained multi-phase constant-jerk feed schedule.
///
/// This is the multi-phase counterpart of [`certify_jerk_ramp_feed_schedule`].
/// Supply a nonempty phase chain for each element of a nonempty route.
/// Phase lengths and times must be positive. The same feed, acceleration
/// and jerk caps apply to every phase. The solver checks the kinematic
/// rows, the sum of lengths for each element and agreement of feed and
/// signed acceleration at successive phase boundaries within that element.
/// Callers must check continuity between elements separately.
///
/// Check [`MultiPhaseJerkRampFeedScheduleReport::all_satisfied`] before using
/// the proposal. After a missing sign, validation checks the remaining
/// phase inputs across elements. It returns the first proved domain error
/// or `PredicateUnresolved` if none is found. A refused report array or length variable table gives `StorageUnavailable`
/// without a partial result. Each element needs one solver symbol per
/// phase. Exceeding the symbol index range gives `PhaseCountTooLarge`.
pub fn certify_multi_phase_jerk_ramp_feed_schedule(
    route: &[FeedPathElement],
    phases: &[Vec<JerkRampPhaseProposal>],
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
    policy: PredicatePolicy,
) -> Result<MultiPhaseJerkRampFeedScheduleReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    if route.len() != phases.len() || phases.iter().any(Vec::is_empty) {
        return Err(RouteCertificationError::ScheduleShapeMismatch);
    }
    let mut signs = MotionSigns::default();
    signs.check_caps([&max_feed_rate, &max_acceleration, &max_jerk], policy)?;
    // With an unknown cap only the remaining input signs can decide rejection.
    let mut elements = if signs.unresolved {
        Vec::new()
    } else {
        report_buffer(route.len())?
    };
    for (index, (element, element_phases)) in route.iter().zip(phases).enumerate() {
        if signs.unresolved {
            for phase in element_phases {
                validate_phase(phase, policy, &mut signs)?;
            }
            continue;
        }
        let route_length = element_length(element, policy)?;
        let length_problem = phase_length_problem(element_phases.len())?;
        let mut phase_reports = report_buffer(element_phases.len())?;
        for (phase_index, phase) in element_phases.iter().enumerate() {
            validate_phase(phase, policy, &mut signs)?;
            if signs.unresolved {
                continue;
            }
            let certification = certify_jerk_ramp_span_candidate(
                phase.path_length.clone(),
                &phase.ramp,
                max_feed_rate.clone(),
                max_acceleration.clone(),
                max_jerk.clone(),
            );
            phase_reports.push(JerkRampPhaseReport {
                index: phase_index as u64,
                proposal: phase.clone(),
                certification,
            });
        }
        if signs.unresolved {
            continue;
        }
        let length_certification =
            certify_phase_length_sum(length_problem, route_length.clone(), element_phases);
        let mut continuity = report_buffer(element_phases.len() - 1)?;
        continuity.extend(element_phases.windows(2).map(certify_phase_continuity));
        elements.push(JerkRampElementPhaseReport {
            index: index as u64,
            route_length,
            phases: phase_reports,
            expected_phases: element_phases.len(),
            length_certification,
            continuity,
        });
    }

    signs.finish()?;
    Ok(MultiPhaseJerkRampFeedScheduleReport {
        elements,
        expected_elements: route.len(),
    })
}

/// Builds the endpoint, integral, midpoint and whole-phase feed checks for one fixed proposal.
fn certify_jerk_ramp_span_candidate(
    path_length: Real,
    proposal: &JerkRampSpanProposal,
    max_feed_rate: Real,
    max_acceleration: Real,
    max_jerk: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let start_feed = problem.add_variable("start_feed", proposal.start_feed.clone());
    let end_feed = problem.add_variable("end_feed", proposal.end_feed.clone());
    let start_acceleration =
        problem.add_variable("start_acceleration", proposal.start_acceleration.clone());
    let end_acceleration =
        problem.add_variable("end_acceleration", proposal.end_acceleration.clone());
    let time = problem.add_variable("time", proposal.traversal_time.clone());

    problem.add_constraint(feed_cap_constraint(
        "jerk ramp start feed cap",
        max_feed_rate.clone(),
        start_feed,
        "start_feed",
    ));
    problem.add_constraint(feed_cap_constraint(
        "jerk ramp end feed cap",
        max_feed_rate.clone(),
        end_feed,
        "end_feed",
    ));
    problem.add_constraint(acceleration_cap_constraint(
        "jerk ramp start acceleration cap",
        max_acceleration.clone(),
        start_acceleration,
        "start_acceleration",
    ));
    problem.add_constraint(acceleration_cap_constraint(
        "jerk ramp end acceleration cap",
        max_acceleration.clone(),
        end_acceleration,
        "end_acceleration",
    ));
    problem.add_constraint(jerk_cap_constraint(
        "jerk ramp signed jerk cap",
        max_jerk,
        start_acceleration,
        end_acceleration,
        time,
    ));
    problem.add_constraint(velocity_identity_constraint(
        start_feed,
        end_feed,
        start_acceleration,
        end_acceleration,
        time,
    ));
    problem.add_constraint(length_identity_constraint(
        path_length,
        start_feed,
        start_acceleration,
        end_acceleration,
        time,
    ));
    problem.add_constraint(midpoint_feed_nonnegative_constraint(
        start_feed,
        start_acceleration,
        end_acceleration,
        time,
    ));
    problem.add_constraint(midpoint_feed_cap_constraint(
        max_feed_rate.clone(),
        start_feed,
        start_acceleration,
        end_acceleration,
        time,
    ));

    // With zero acceleration at either endpoint, affine acceleration has
    // one sign throughout the phase. The endpoint bounds already suffice.
    if !proposal.start_acceleration.definitely_zero()
        && !proposal.end_acceleration.definitely_zero()
    {
        let twice_middle_feed = Real::from(2) * &proposal.start_feed
            + &proposal.traversal_time * &proposal.start_acceleration;
        add_quadratic_feed_bound(
            &mut problem,
            "jerk ramp interior feed nonnegative",
            &proposal.start_feed,
            &proposal.end_feed,
            &twice_middle_feed,
        );
        add_quadratic_feed_bound(
            &mut problem,
            "jerk ramp interior feed cap",
            &(&max_feed_rate - &proposal.start_feed),
            &(&max_feed_rate - &proposal.end_feed),
            &(Real::from(2) * max_feed_rate - twice_middle_feed),
        );
    }
    certify_problem(&problem)
}

/// Completes the nonnegativity test for a quadratic in Bernstein form.
/// The existing endpoint guards establish A,C ≥ 0. For x=1−t/T and y=t/T,
/// the margin is A x² + M xy + C y², where M is twice the middle control.
/// If M ≥ 0 the control polygon proves the bound. Otherwise the minimum
/// can cross zero precisely when M² > 4AC, including when an endpoint is zero.
/// The negative part of M keeps the test exact even when its sign is unknown.
fn add_quadratic_feed_bound(
    problem: &mut Problem,
    name: &'static str,
    start_margin: &Real,
    end_margin: &Real,
    twice_middle: &Real,
) {
    // |M|−M is twice the negative part. This also handles an undecided
    // sign without division by a potentially zero acceleration change.
    let twice_negative = twice_middle.abs() - twice_middle;
    let residual = Real::from(16) * start_margin * end_margin - &twice_negative * &twice_negative;
    problem.add_constraint(Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(residual),
        weight: Real::one(),
        active: true,
    });
}

/// Admit a distinct solver symbol per phase before replaying the element.
/// Reserve the variable table once so its growth cannot abort a long sum.
fn phase_length_problem(phases: usize) -> Result<Problem, RouteCertificationError> {
    let mut problem = Problem::default();
    problem
        .check_variable_capacity(phases)
        .map_err(|_| RouteCertificationError::PhaseCountTooLarge { phases })?;
    problem.variables = report_buffer(phases)?;
    Ok(problem)
}

/// Sum the assigned lengths in traversal order against the measured element.
/// The caller reserves one variable for each phase. Preserve left association
/// so symbolic cancellation and solver replay see the original expression.
fn certify_phase_length_sum(
    mut problem: Problem,
    route_length: Real,
    phases: &[JerkRampPhaseProposal],
) -> CandidateCertificationReport {
    let mut sum = Expr::real(Real::zero());
    for (index, phase) in phases.iter().enumerate() {
        let name = format!("phase_{index}_length");
        let variable = problem.add_variable(name.clone(), phase.path_length.clone());
        sum = sum + Expr::symbol(variable.into(), name);
    }
    problem.add_constraint(Constraint::equality(
        "multi phase jerk length sum",
        sum - Expr::real(route_length),
    ));
    let report = certify_problem(&problem);
    // Solver evaluation is iterative, but dropping a boxed Expr is recursive.
    // Each right operand is a single symbol or the measured length. Release
    // the left operands one at a time, using constant call stack space.
    for row in problem.constraints {
        let mut residual = row.residual;
        while let Expr::Sub(left, _) | Expr::Add(left, _) = residual {
            residual = *left;
        }
    }
    report
}

/// Checks both feed and signed acceleration at the shared boundary of two consecutive phases.
fn certify_phase_continuity(pair: &[JerkRampPhaseProposal]) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let first_end_feed = problem.add_variable("first_end_feed", pair[0].ramp.end_feed.clone());
    let second_start_feed =
        problem.add_variable("second_start_feed", pair[1].ramp.start_feed.clone());
    let first_end_acceleration = problem.add_variable(
        "first_end_acceleration",
        pair[0].ramp.end_acceleration.clone(),
    );
    let second_start_acceleration = problem.add_variable(
        "second_start_acceleration",
        pair[1].ramp.start_acceleration.clone(),
    );
    problem.add_constraint(Constraint::equality(
        "multi phase jerk feed continuity",
        Expr::symbol(first_end_feed.into(), "first_end_feed")
            - Expr::symbol(second_start_feed.into(), "second_start_feed"),
    ));
    problem.add_constraint(Constraint::equality(
        "multi phase jerk acceleration continuity",
        Expr::symbol(first_end_acceleration.into(), "first_end_acceleration")
            - Expr::symbol(
                second_start_acceleration.into(),
                "second_start_acceleration",
            ),
    ));
    certify_problem(&problem)
}

/// Checks the requested boundary states, equal durations and the order of the shared feed for the two-phase planner.
fn certify_monotonic_transition_construction(
    phases: &[JerkRampPhaseProposal],
    requested_start_feed: Real,
    requested_end_feed: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let start_feed =
        problem.add_variable("transition_start_feed", phases[0].ramp.start_feed.clone());
    let shared_feed =
        problem.add_variable("transition_shared_feed", phases[0].ramp.end_feed.clone());
    let end_feed = problem.add_variable("transition_end_feed", phases[1].ramp.end_feed.clone());
    let start_acceleration = problem.add_variable(
        "transition_start_acceleration",
        phases[0].ramp.start_acceleration.clone(),
    );
    let end_acceleration = problem.add_variable(
        "transition_end_acceleration",
        phases[1].ramp.end_acceleration.clone(),
    );
    let first_time = problem.add_variable(
        "transition_first_time",
        phases[0].ramp.traversal_time.clone(),
    );
    let second_time = problem.add_variable(
        "transition_second_time",
        phases[1].ramp.traversal_time.clone(),
    );
    let start = Expr::symbol(start_feed.into(), "transition_start_feed");
    let shared = Expr::symbol(shared_feed.into(), "transition_shared_feed");
    let end = Expr::symbol(end_feed.into(), "transition_end_feed");
    let delta = end.clone() - start.clone();
    problem.add_constraint(Constraint::equality(
        "monotonic transition requested start feed",
        start.clone() - Expr::real(requested_start_feed),
    ));
    problem.add_constraint(Constraint::equality(
        "monotonic transition requested end feed",
        end.clone() - Expr::real(requested_end_feed),
    ));
    problem.add_constraint(Constraint::equality(
        "monotonic transition zero start acceleration",
        Expr::symbol(start_acceleration.into(), "transition_start_acceleration"),
    ));
    problem.add_constraint(Constraint::equality(
        "monotonic transition zero end acceleration",
        Expr::symbol(end_acceleration.into(), "transition_end_acceleration"),
    ));
    problem.add_constraint(Constraint::equality(
        "monotonic transition equal phase time",
        Expr::symbol(first_time.into(), "transition_first_time")
            - Expr::symbol(second_time.into(), "transition_second_time"),
    ));
    problem.add_constraint(Constraint {
        name: "monotonic transition shared feed after start".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: (shared.clone() - start.clone()) * delta.clone(),
        weight: Real::one(),
        active: true,
    });
    problem.add_constraint(Constraint {
        name: "monotonic transition shared feed before end".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: (end - shared) * delta,
        weight: Real::one(),
        active: true,
    });
    certify_problem(&problem)
}

/// Requires the endpoint feed to stay at or below the supplied positive cap.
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

/// Bounds the magnitude of signed endpoint acceleration by comparing squared values.
fn acceleration_cap_constraint(
    name: impl Into<String>,
    max_acceleration: Real,
    acceleration: hypersolve::VariableId,
    symbol_name: &'static str,
) -> Constraint {
    let acceleration_expr = Expr::symbol(acceleration.into(), symbol_name);
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(max_acceleration.clone() * max_acceleration)
            - acceleration_expr.clone() * acceleration_expr,
        weight: Real::one(),
        active: true,
    }
}

/// Bounds constant jerk without division by comparing the squared acceleration change with the squared time-scaled cap.
fn jerk_cap_constraint(
    name: impl Into<String>,
    max_jerk: Real,
    start_acceleration: hypersolve::VariableId,
    end_acceleration: hypersolve::VariableId,
    time: hypersolve::VariableId,
) -> Constraint {
    let time_expr = Expr::symbol(time.into(), "time");
    let jerk_budget = Expr::real(max_jerk) * time_expr.clone();
    let delta_acceleration = Expr::symbol(end_acceleration.into(), "end_acceleration")
        - Expr::symbol(start_acceleration.into(), "start_acceleration");
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: jerk_budget.clone() * jerk_budget
            - delta_acceleration.clone() * delta_acceleration,
        weight: Real::one(),
        active: true,
    }
}

/// Integrates affine acceleration over the traversal time and clears the factor of two.
fn velocity_identity_constraint(
    start_feed: hypersolve::VariableId,
    end_feed: hypersolve::VariableId,
    start_acceleration: hypersolve::VariableId,
    end_acceleration: hypersolve::VariableId,
    time: hypersolve::VariableId,
) -> Constraint {
    Constraint::equality(
        "jerk ramp velocity identity",
        Expr::real(Real::from(2))
            * (Expr::symbol(end_feed.into(), "end_feed")
                - Expr::symbol(start_feed.into(), "start_feed"))
            - (Expr::symbol(start_acceleration.into(), "start_acceleration")
                + Expr::symbol(end_acceleration.into(), "end_acceleration"))
                * Expr::symbol(time.into(), "time"),
    )
}

/// Integrates the quadratic feed over the traversal time and clears the factor of six.
fn length_identity_constraint(
    path_length: Real,
    start_feed: hypersolve::VariableId,
    start_acceleration: hypersolve::VariableId,
    end_acceleration: hypersolve::VariableId,
    time: hypersolve::VariableId,
) -> Constraint {
    let time_expr = Expr::symbol(time.into(), "time");
    Constraint::equality(
        "jerk ramp length identity",
        Expr::real(Real::from(6) * path_length)
            - Expr::real(Real::from(6))
                * Expr::symbol(start_feed.into(), "start_feed")
                * time_expr.clone()
            - (Expr::real(Real::from(2))
                * Expr::symbol(start_acceleration.into(), "start_acceleration")
                + Expr::symbol(end_acceleration.into(), "end_acceleration"))
                * time_expr.clone()
                * time_expr,
    )
}

/// Checks eight times the feed at half time against zero.
fn midpoint_feed_nonnegative_constraint(
    start_feed: hypersolve::VariableId,
    start_acceleration: hypersolve::VariableId,
    end_acceleration: hypersolve::VariableId,
    time: hypersolve::VariableId,
) -> Constraint {
    Constraint {
        name: "jerk ramp midpoint feed nonnegative".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(Real::from(8)) * Expr::symbol(start_feed.into(), "start_feed")
            + Expr::symbol(time.into(), "time")
                * (Expr::real(Real::from(3))
                    * Expr::symbol(start_acceleration.into(), "start_acceleration")
                    + Expr::symbol(end_acceleration.into(), "end_acceleration")),
        weight: Real::one(),
        active: true,
    }
}

/// Checks eight times the headroom under the feed cap at half time.
fn midpoint_feed_cap_constraint(
    max_feed_rate: Real,
    start_feed: hypersolve::VariableId,
    start_acceleration: hypersolve::VariableId,
    end_acceleration: hypersolve::VariableId,
    time: hypersolve::VariableId,
) -> Constraint {
    Constraint {
        name: "jerk ramp midpoint feed cap".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(Real::from(8) * max_feed_rate)
            - (Expr::real(Real::from(8)) * Expr::symbol(start_feed.into(), "start_feed")
                + Expr::symbol(time.into(), "time")
                    * (Expr::real(Real::from(3))
                        * Expr::symbol(start_acceleration.into(), "start_acceleration")
                        + Expr::symbol(end_acceleration.into(), "end_acceleration"))),
        weight: Real::one(),
        active: true,
    }
}

/// Record missing endpoint or duration signs and reject a proved negative
/// feed or nonpositive duration. Only a complete sign scan permits replay.
fn validate_proposal(
    proposal: &JerkRampSpanProposal,
    policy: PredicatePolicy,
    signs: &mut MotionSigns,
) -> Result<(), RouteCertificationError> {
    signs.check(require_nonnegative_feed(&proposal.start_feed, policy))?;
    signs.check(require_nonnegative_feed(&proposal.end_feed, policy))?;
    signs.check(
        match classify_real_sign(&proposal.traversal_time, policy).value() {
            Some(Sign::Negative) => Err(RouteCertificationError::NegativeTime),
            Some(Sign::Zero) => Err(RouteCertificationError::ZeroTime),
            Some(Sign::Positive) => Ok(()),
            None => Err(RouteCertificationError::PredicateUnresolved),
        },
    )
}

/// Reject a nonpositive phase length. An unknown length still permits
/// an independent rejection by either endpoint feed or by the duration.
fn validate_phase(
    phase: &JerkRampPhaseProposal,
    policy: PredicatePolicy,
    signs: &mut MotionSigns,
) -> Result<(), RouteCertificationError> {
    signs.check(require_positive_length(&phase.path_length, policy))?;
    validate_proposal(&phase.ramp, policy, signs)
}

/// Evaluates the active constraint rows at the supplied variable values with the default bounded solver replay.
fn certify_problem(problem: &Problem) -> CandidateCertificationReport {
    let analysis = problem.analyze();
    let context = context_from_problem(problem);
    certify_candidate(&analysis, &context)
}

/// Distinguishes a proved nonpositive length from an unresolved sign before planning a two-phase transition.
fn require_positive_length(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative | Sign::Zero) => Err(RouteCertificationError::UnsupportedRouteGeometry),
        Some(Sign::Positive) => Ok(()),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// The solver uses 32-bit variable identifiers. Check the first unaddressable
/// count on hosts that can express it without allocating the phase array.
#[test]
fn reject_phase_count_beyond_the_solver_handle_space() {
    if let Ok(phases) = usize::try_from(u64::from(u32::MAX) + 2) {
        assert_eq!(
            phase_length_problem(phases).unwrap_err(),
            RouteCertificationError::PhaseCountTooLarge { phases }
        );
    }
}
