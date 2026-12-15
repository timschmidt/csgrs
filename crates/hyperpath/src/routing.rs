//! Continuous routing parameters delegated to `hypersolve`.
//!
//! PCB autorouters can use graph search, maze routing, SAT, or network flow to
//! propose topology, but length tuning is a continuous parameter problem once a
//! topology is fixed. This module creates deliberately small `hypersolve`
//! problems for exact extra-length variables and exact rectangular detour
//! candidates. The resulting geometry still has to be checked by path
//! predicates before it can become a route, matching Yap's separation between
//! numeric proposals and certified geometric decisions. For the routing
//! background, see Yan, Ma, and Wong, "Advances in PCB Routing," *Journal of
//! Information Processing* 2014.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, SymbolId, VariableId,
    certify_candidate, context_from_problem,
};

use crate::offset::{LineOffsetError, OffsetSide, offset_axis_aligned_segment};
use crate::segment::{Axis, LinePathSegment};
use crate::solve::{constant_feed_time_equation, differential_pair_skew_equation};

mod axis_projection;
mod feed;
mod jerk_schedule;
mod lookahead;
mod orthogonal_keepout;

/// Provide absolute coordinate changes per unit of path distance.
///
pub use axis_projection::AffineSpanAxisProjection;
/// Bound velocity, acceleration and jerk along one machine coordinate.
///
pub use axis_projection::AxisMotionLimits;
/// Check every projected row before using the proposed scalar limits.
///
pub use axis_projection::AxisProjectedMotionLimitsReport;
/// Locate a span and machine axis attaining the selected bound.
///
pub use axis_projection::AxisProjectionBottleneck;
/// Compare one scaled path constraint with the corresponding machine limits.
///
pub use axis_projection::AxisProjectionRowReport;
/// Inspect which axis limits each path quantity and replay the selected bounds.
///
pub use axis_projection::PlannedAxisProjectedMotionLimits;
/// Verify supplied scalar limits across all span and axis combinations.
///
pub use axis_projection::certify_axis_projected_motion_limits;
/// Derive path limits from constant axis rates and check the proposed result.
///
pub use axis_projection::plan_axis_projected_motion_limits;
/// Choose between straight travel, radius-limited motion and a reversal stop.
///
pub use feed::CornerLookaheadJoinClass;
/// Check the proposed speed and applicable geometric limit at a particular junction.
///
pub use feed::CornerLookaheadJoinReport;
/// Inspect each join of the tangent chain for its own speed decision.
///
pub use feed::CornerLookaheadLimitReport;
/// Select the line, arc or PH span whose length enters the motion calculation.
///
pub use feed::FeedPathElement;
/// Compare peak feed and acceleration with the requested symmetric profile limits.
///
pub use feed::JerkLimitedFeedTimeReport;
/// Replay an acceleration-limited traversal against the combined length of the path
/// elements.
///
pub use feed::certify_acceleration_limited_feed_time_for_path;
/// Test the proposed time against constant feed and the sum of exact span lengths.
///
pub use feed::certify_constant_feed_time_for_path;
/// Apply the speed rule selected by each oriented tangent join.
///
pub use feed::certify_corner_lookahead_limits;
/// Check a proposed duration for a four-phase traversal over a supplied distance.
///
pub use feed::certify_symmetric_jerk_limited_feed_time;
/// Derive distance from retained spans before replaying the symmetric jerk profile.
///
pub use feed::certify_symmetric_jerk_limited_feed_time_for_path;
/// Check continuity and total phase distance within one route element.
///
pub use jerk_schedule::JerkRampElementPhaseReport;
/// Inspect kinematic evidence separately for each proposed span.
///
pub use jerk_schedule::JerkRampFeedScheduleReport;
/// Assign part of an element’s distance to a constant-jerk ramp.
///
pub use jerk_schedule::JerkRampPhaseProposal;
/// Associate a phase index and proposal with the solver’s decision.
///
pub use jerk_schedule::JerkRampPhaseReport;
/// Supply start and end feeds, accelerations and elapsed time for one ramp.
///
pub use jerk_schedule::JerkRampSpanProposal;
/// Compare scheduled travel with the actual span length and motion limits.
///
pub use jerk_schedule::JerkRampSpanReport;
/// Follow per-element phase partitions and their replay results.
///
pub use jerk_schedule::MultiPhaseJerkRampFeedScheduleReport;
/// Keep the proposed phases and both construction and replay evidence.
///
pub use jerk_schedule::PlannedMonotonicJerkTransition;
/// Check one constant-jerk ramp per retained path span.
///
pub use jerk_schedule::certify_jerk_ramp_feed_schedule;
/// Verify phase distances and transitions within a partitioned feed schedule.
///
pub use jerk_schedule::certify_multi_phase_jerk_ramp_feed_schedule;
/// Construct a transition with zero boundary acceleration and check its phases.
///
pub use jerk_schedule::plan_monotonic_jerk_transition;
/// Identify nodes reduced together and the number of common speed halvings.
///
pub use lookahead::JerkFeasibleNodeComponent;
/// Specify the entry, corner and exit ceilings and proposed blend radii.
///
pub use lookahead::LookaheadFeedPlanningLimits;
/// Associate boundary feeds with a sequence of corner speeds and radii.
///
pub use lookahead::LookaheadFeedSchedule;
/// Inspect corner limits separately from acceleration along each span.
///
pub use lookahead::LookaheadFeedScheduleReport;
/// Check whether one span admits the requested change between endpoint speeds.
///
pub use lookahead::LookaheadSpanTransitionReport;
/// Compare the acceleration plan with its refined speeds and jerk evidence.
///
pub use lookahead::PlannedJerkFeasibleLookaheadSchedule;
/// Follow effective ceilings and forward speeds into the final schedule and replay.
///
pub use lookahead::PlannedLookaheadFeedSchedule;
/// Test a supplied schedule against geometric joins and span lengths.
///
pub use lookahead::certify_lookahead_feed_schedule;
/// Refine positive speed components within a bounded search for jerk-feasible
/// transitions.
///
pub use lookahead::plan_jerk_feasible_lookahead_schedule;
/// Propagate speed constraints in both directions and replay the resulting proposal.
///
pub use lookahead::plan_lookahead_feed_schedule;
use orthogonal_keepout::{
    segment_intersects_orthogonal_keepout, validate_orthogonal_keepout_vertices,
};

/// Exact length-match solve model for one continuous extension parameter.
#[derive(Clone, Debug)]
pub struct LengthMatchProblem {
    /// Solver problem containing the extension variable.
    pub problem: Problem,
    /// Symbol used for the extra length variable.
    pub extra_length_symbol: SymbolId,
}

/// Model `current + extra - target = 0` with a nonnegative extension.
/// The lower bound guides proposals. An explicit second row makes the
/// same condition part of exact replay. The caller supplies the baseline
/// and target as scalars without a geometry or sign check on either.
pub fn length_match_problem(
    current: Real,
    target: Real,
    initial_extra: Real,
) -> LengthMatchProblem {
    let mut problem = Problem::default();
    let variable = problem.add_variable("extra_length", initial_extra);
    problem.variables[variable.0 as usize].lower = Some(Real::zero());
    let symbol = SymbolId(variable.0);
    let extra = Expr::symbol(symbol, "extra_length");
    let residual = Expr::real(current) + extra.clone() - Expr::real(target);
    problem.add_constraint(Constraint::equality("length match", residual));
    problem.add_constraint(Constraint {
        name: "nonnegative extension".into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: extra,
        weight: Real::one(),
        active: true,
    });
    LengthMatchProblem {
        problem,
        extra_length_symbol: symbol,
    }
}

/// Replay the model's active constraints at its current bindings with
/// Hypersolve's default bounded sign policy. Inspect the returned rows for
/// violations, undecided signs or evaluation failures. Public model edits
/// can change which claims are active.
pub fn certify_length_extension(model: &LengthMatchProblem) -> CandidateCertificationReport {
    let analysis = model.problem.analyze();
    let context = context_from_problem(&model.problem);
    certify_candidate(&analysis, &context)
}

/// Exact single-detour meander candidate.
#[derive(Clone, Debug, PartialEq)]
pub struct SingleDetourMeander {
    /// Source segment that was length-tuned.
    pub source: LinePathSegment,
    /// Exact extra length requested.
    pub extra_length: Real,
    /// Exact detour amplitude, equal to `extra_length / 2`.
    pub amplitude: Real,
    /// Path segments in traversal order.
    pub segments: Vec<LinePathSegment>,
}

/// Exact repeated rectangular-detour meander candidate.
///
/// This carrier keeps the bump count and amplitude as exact retained structure
/// instead of flattening the tuned route to an opaque polyline. Lee, "An
/// Algorithm for Path Connections and Its Applications" (1961), and Hightower,
/// "A Solution to Line-Routing Problems on the Continuous Plane" (1969), are
/// candidate-search precedents; this object stores the proposed continuous
/// tuning parameter so `hypersolve` can replay the exact length residual before
/// the path is accepted.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiDetourMeander {
    /// Source segment that was length-tuned.
    pub source: LinePathSegment,
    /// Exact extra length requested.
    pub extra_length: Real,
    /// Requested bump count. Zero extra length emits just the source.
    pub bump_count: u64,
    /// Exact detour amplitude, equal to `extra_length / (2 * bump_count)`.
    pub amplitude: Real,
    /// Path segments in traversal order.
    pub segments: Vec<LinePathSegment>,
}

/// Exact rectangular-detour meander with retained per-bump amplitudes.
///
/// This carrier is useful when an autorouter has already chosen uneven channel
/// excursions around obstacles. It keeps every amplitude exact and recomputes
/// the total extra length as `2 * sum(amplitudes)`, so `hypersolve` still
/// certifies the final length by residual replay instead of trusting the
/// proposal. This follows Yap's separation between constructed candidates and
/// certified decisions.
#[derive(Clone, Debug, PartialEq)]
pub struct NonUniformDetourMeander {
    /// Source segment that was length-tuned.
    pub source: LinePathSegment,
    /// Exact extra length contributed by all bumps.
    pub extra_length: Real,
    /// Exact per-bump amplitudes in traversal order.
    pub amplitudes: Vec<Real>,
    /// Path segments in traversal order.
    pub segments: Vec<LinePathSegment>,
}

/// Exact axis-aligned keepout used by meander side selection.
///
/// Both coordinate intervals are closed and may collapse to a point.
/// An axial leg fills its bounding box. A diagonal retained at zero
/// extension requires a segment test. Trace width is handled separately.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderObstacle {
    /// Exact minimum keepout corner.
    pub min: Point2,
    /// Exact maximum keepout corner.
    pub max: Point2,
}

/// Exact retained keepout shape used by meander placement.
///
/// This is still a routing-scheduler object, not a full copper or stock
/// boolean. Rectangular keepouts preserve the legacy [`MeanderObstacle`] model;
/// circular keepouts add exact disc predicates for vias, drills, round pads,
/// and machine exclusion zones without polygonal approximation. Orthogonal
/// polygon keepouts retain notched route blockages by exact vertex loops and
/// classify segment hits through rectilinear point-in-polygon and edge
/// intersection predicates. Lee/Hightower style search may propose these
/// candidates, but Yap's exact-computation boundary is preserved by rejecting
/// undecidable comparisons before a route is committed.
#[derive(Clone, Debug, PartialEq)]
pub enum MeanderKeepout {
    /// Axis-aligned rectangular keepout.
    Rectangular(
        /// Closed bounds checked at placement time, before side selection.
        MeanderObstacle,
    ),
    /// Circular/disc keepout with exact center and radius.
    Circular {
        /// Exact disc center.
        center: Point2,
        /// Exact nonnegative disc radius.
        radius: Real,
    },
    /// Simple orthogonal polygon keepout.
    OrthogonalPolygon {
        /// At least four vertices in either winding. Closure is implicit.
        /// Repeating the first vertex would introduce a zero-length edge.
        vertices: Vec<Point2>,
    },
}

/// Exact obstacle-aware rectangular-detour meander candidate.
///
/// The carrier records the side selected for each bump so an autorouter can
/// audit why a path alternated around keepouts. The emitted geometry remains a
/// candidate: length is certified through `hypersolve`, while final trace,
/// pad, via, and board-edge clearance remains in exact PCB predicates.
#[derive(Clone, Debug, PartialEq)]
pub struct ObstacleAwareDetourMeander {
    /// Repeated-detour geometry produced after side scheduling.
    pub meander: MultiDetourMeander,
    /// One side per positive bump in traversal order. Empty for zero extension.
    pub selected_sides: Vec<OffsetSide>,
    /// Obstacles considered during side selection.
    pub obstacles: Vec<MeanderObstacle>,
}

/// Exact rectangular-detour meander routed against generalized keepouts.
///
/// This is the retained-shape counterpart of [`ObstacleAwareDetourMeander`].
/// It records the exact keepout shapes used for side selection so downstream
/// route review can replay the rectangular, circular and polygon tests.
#[derive(Clone, Debug, PartialEq)]
pub struct KeepoutAwareDetourMeander {
    /// Repeated-detour geometry produced after side scheduling.
    pub meander: MultiDetourMeander,
    /// One side per positive bump in traversal order. Empty for zero extension.
    pub selected_sides: Vec<OffsetSide>,
    /// Keepouts considered during side selection.
    pub keepouts: Vec<MeanderKeepout>,
}

/// Exact caller-supplied meander placement candidate.
///
/// Unlike [`classify_meander_placement_slots`], this carrier does not require
/// equal source windows or a shared amplitude. It lets a router search stage
/// retain arbitrary axis-aligned windows and exact per-window amplitudes, then
/// ask the same Yap-style exact predicate boundary to classify which side is
/// blocked before path construction.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderPlacementCandidate {
    /// Exact source subsegment for the candidate bump.
    pub base: LinePathSegment,
    /// Exact detour amplitude for this candidate.
    pub amplitude: Real,
}

/// Exact placement decision for one rectangular meander bump window.
///
/// Earlier obstacle-aware construction selected a side per equal source split.
/// This report makes that placement stage explicit: each retained base window
/// records whether the preferred and opposite sides intersect keepouts and
/// which side, if any, remains available. It follows Yap's object/predicate
/// boundary by surfacing the exact routing decision instead of hiding it inside
/// a generated polyline.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderPlacementSlot {
    /// Zero-based candidate window index.
    pub index: u64,
    /// Exact source subsegment for this candidate bump.
    pub base: LinePathSegment,
    /// Exact detour amplitude considered for this slot.
    pub amplitude: Real,
    /// Preferred side requested by the caller.
    pub preferred_side: OffsetSide,
    /// Whether the preferred side is exactly blocked by retained obstacles.
    pub preferred_blocked: bool,
    /// Opposite side considered as fallback.
    pub opposite_side: OffsetSide,
    /// Whether the opposite side is exactly blocked by retained obstacles.
    pub opposite_blocked: bool,
    /// Selected side when at least one side is available.
    pub selected_side: Option<OffsetSide>,
}

/// Exact placement report for equal rectangular-detour candidates.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderPlacementReport {
    /// Source segment being scheduled.
    pub source: LinePathSegment,
    /// Exact detour amplitude considered for every slot.
    pub amplitude: Real,
    /// Obstacles considered during scheduling.
    pub obstacles: Vec<MeanderObstacle>,
    /// Per-window placement decisions.
    pub slots: Vec<MeanderPlacementSlot>,
}

/// Exact placement report for arbitrary caller-supplied meander candidates.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderCandidatePlacementReport {
    /// Obstacles considered during scheduling.
    pub obstacles: Vec<MeanderObstacle>,
    /// Per-candidate placement decisions.
    pub slots: Vec<MeanderPlacementSlot>,
}

/// Exact placement report for equal candidates against generalized keepouts.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderKeepoutPlacementReport {
    /// Source segment being scheduled.
    pub source: LinePathSegment,
    /// Exact detour amplitude considered for every slot.
    pub amplitude: Real,
    /// Keepouts considered during scheduling.
    pub keepouts: Vec<MeanderKeepout>,
    /// Per-window placement decisions.
    pub slots: Vec<MeanderPlacementSlot>,
}

/// Exact placement report for arbitrary candidates against generalized keepouts.
#[derive(Clone, Debug, PartialEq)]
pub struct MeanderKeepoutCandidatePlacementReport {
    /// Keepouts considered during scheduling.
    pub keepouts: Vec<MeanderKeepout>,
    /// Per-candidate placement decisions.
    pub slots: Vec<MeanderPlacementSlot>,
}

/// Exact differential-pair length-skew certification report.
///
/// The route geometry stays in `hyperpath`: this report only sums exact
/// axis-aligned segment lengths and replays the continuous skew residual
/// through `hypersolve`. That mirrors Yap's object/predicate split and the PCB
/// routing literature surveyed by Yan, Ma, and Wong: search proposes route
/// topology, while exact predicates and residual replay decide whether the
/// candidate can be trusted.
#[derive(Clone, Debug)]
pub struct DifferentialPairSkewReport {
    /// Exact total length of the positive/first route.
    pub first_length: Real,
    /// Exact total length of the negative/second route.
    pub second_length: Real,
    /// Exact retained skew, `first_length - second_length`.
    pub actual_skew: Real,
    /// Exact requested skew target.
    pub target_skew: Real,
    /// Exact solver replay report for `first_length - second_length - target = 0`.
    pub certification: CandidateCertificationReport,
}

/// Exact constant-feed time certification report.
///
/// This is the first `hyperpath` feed/speed bridge: retained path geometry
/// supplies an exact axis-aligned length, while `hypersolve` replays the
/// affine residual `path_length - feed_rate * time = 0`. Rich acceleration,
/// jerk, controller blending, and material-process policies remain separate
/// machine-domain models rather than hidden tolerances in path geometry.
#[derive(Clone, Debug)]
pub struct ConstantFeedTimeReport {
    /// Exact retained route length.
    pub path_length: Real,
    /// Exact feed rate supplied to the replay model.
    pub feed_rate: Real,
    /// Exact candidate traversal time.
    pub target_time: Real,
    /// Exact solver replay report for `path_length - feed_rate * time = 0`.
    pub certification: CandidateCertificationReport,
}

/// Exact acceleration-limited feed profile class.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AccelerationLimitedFeedProfileClass {
    /// The move is too short to reach the requested maximum feed rate.
    Triangular,
    /// The move reaches maximum feed rate for a positive-length cruise span.
    Trapezoidal,
    /// The move reaches maximum feed rate exactly at the accel/decel switch.
    Boundary,
    /// No profile equation has been selected. Traversal certification returns
    /// [`RouteCertificationError::UnknownFeedProfile`] for an undecided comparison.
    Unknown,
}

/// Exact acceleration-limited traversal time certification report.
///
/// This report models a symmetric rest-to-rest speed profile over retained
/// axis-aligned path geometry. It classifies the profile by the exact
/// comparison `acceleration * path_length` against `max_feed^2`; then it
/// replays a denominator-free residual through `hypersolve`. For a triangular
/// profile the residual is `a*t^2 - 4L = 0`; for a trapezoidal profile it is
/// `a*v*t - a*L - v^2 = 0`. Keeping the profile equation explicit separates
/// proposed process parameters from certified path facts. The rest-to-rest speed model is the
/// CAM/feed-rate counterpart of the hodograph-first view in Farouki,
/// *Pythagorean Hodograph Curves* (2008): speed laws are certified algebraic
/// objects, not sampled controller traces.
#[derive(Clone, Debug)]
pub struct AccelerationLimitedFeedTimeReport {
    /// Exact retained route length.
    pub path_length: Real,
    /// Exact maximum feed rate.
    pub max_feed_rate: Real,
    /// Exact positive acceleration limit.
    pub acceleration: Real,
    /// Exact candidate traversal time.
    pub target_time: Real,
    /// Certified profile class used to build the replay residual.
    pub profile: AccelerationLimitedFeedProfileClass,
    /// Exact solver replay report for the selected feed profile equation.
    pub certification: CandidateCertificationReport,
}

impl SingleDetourMeander {
    /// Sum axial lengths of the stored segments, including zero for an empty
    /// list. A missing axis or undecided order gives `UnsupportedSourceGeometry`.
    pub fn exact_axis_length(&self, policy: PredicatePolicy) -> Result<Real, MeanderError> {
        exact_axis_length(&self.segments, policy)
    }

    /// Replay the target against both the proposed nonnegative extension
    /// of the source and the current sum of segment lengths. A diagonal or
    /// unresolved axial length gives `UnsupportedSourceGeometry`. Inspect
    /// the three solver rows for proof. Connectivity, bump shape and
    /// clearance require separate checks after editing the public fields.
    pub fn certify_target_length(
        &self,
        target: Real,
        policy: PredicatePolicy,
    ) -> Result<CandidateCertificationReport, MeanderError> {
        certify_meander_length(
            &self.source,
            &self.segments,
            &self.extra_length,
            target,
            policy,
        )
    }
}

impl MultiDetourMeander {
    /// Sum axial lengths of the stored segments, including zero for an empty
    /// list. A missing axis or undecided order gives `UnsupportedSourceGeometry`.
    pub fn exact_axis_length(&self, policy: PredicatePolicy) -> Result<Real, MeanderError> {
        exact_axis_length(&self.segments, policy)
    }

    /// Replay the target against both the proposed nonnegative extension
    /// of the source and the current sum of segment lengths. A diagonal or
    /// unresolved axial length gives `UnsupportedSourceGeometry`. Inspect
    /// the three solver rows for proof. Connectivity, bump shape and
    /// clearance require separate checks after editing the public fields.
    pub fn certify_target_length(
        &self,
        target: Real,
        policy: PredicatePolicy,
    ) -> Result<CandidateCertificationReport, MeanderError> {
        certify_meander_length(
            &self.source,
            &self.segments,
            &self.extra_length,
            target,
            policy,
        )
    }
}

impl NonUniformDetourMeander {
    /// Sum axial lengths of the stored segments, including zero for an empty
    /// list. A missing axis or undecided order gives `UnsupportedSourceGeometry`.
    pub fn exact_axis_length(&self, policy: PredicatePolicy) -> Result<Real, MeanderError> {
        exact_axis_length(&self.segments, policy)
    }

    /// Replay the target against both the proposed nonnegative extension
    /// of the source and the current sum of segment lengths. A diagonal or
    /// unresolved axial length gives `UnsupportedSourceGeometry`. Inspect
    /// the three solver rows for proof. Connectivity, bump shape and
    /// clearance require separate checks after editing the public fields.
    pub fn certify_target_length(
        &self,
        target: Real,
        policy: PredicatePolicy,
    ) -> Result<CandidateCertificationReport, MeanderError> {
        certify_meander_length(
            &self.source,
            &self.segments,
            &self.extra_length,
            target,
            policy,
        )
    }
}

/// Keep proposal and measurement in separate rows so a stale segment list
/// cannot inherit a successful extension report. Both checks use the same target.
fn certify_meander_length(
    source: &LinePathSegment,
    segments: &[LinePathSegment],
    extra: &Real,
    target: Real,
    policy: PredicatePolicy,
) -> Result<CandidateCertificationReport, MeanderError> {
    let current = source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let measured = exact_axis_length(segments, policy)?;
    let mut model = length_match_problem(current, target.clone(), extra.clone());
    model.problem.add_constraint(Constraint::equality(
        "measured meander length",
        Expr::real(measured) - Expr::real(target),
    ));
    Ok(certify_length_extension(&model))
}

/// Errors while constructing an exact rectangular meander.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MeanderError {
    /// A source or measured leg lacked the certified axial length required here.
    UnsupportedSourceGeometry,
    /// Extra length has certified negative sign.
    NegativeExtraLength,
    /// One retained per-bump amplitude has certified negative sign.
    NegativeAmplitude,
    /// Requested zero detour bumps for a repeated meander.
    ZeroBumps,
    /// A bump index, element count or array byte layout exceeds the supported range.
    BumpCountTooLarge,
    /// The allocator declined a representable segment, candidate or placement buffer.
    StorageUnavailable {
        /// Requested number of entries.
        elements: usize,
        /// Size in bytes of one entry on this target.
        element_bytes: usize,
    },
    /// Exact division for a detour height or an axial subdivision failed.
    UnsupportedDivision,
    /// Offset construction failed.
    Offset(
        /// The offset layer's specific refusal, including a missing direction.
        LineOffsetError,
    ),
    /// At least one rectangular minimum was proved greater than its maximum.
    InvalidObstacleBounds,
    /// A circular keepout radius was proved negative.
    NegativeObstacleRadius,
    /// Orthogonal polygon keepout vertices were not a simple rectilinear loop.
    InvalidObstaclePolygon,
    /// Both bump sides are blocked, or the zero-extension source meets a keepout.
    ObstacleConflict,
    /// Obstacle order, polygon validity or intersection could not be certified.
    ObstacleDecisionUnknown,
    /// The selected predicate policy could not certify a scalar sign.
    PredicateUnresolved,
}

/// Errors while certifying exact route-level continuous parameters.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RouteCertificationError {
    /// At least one route had no retained path segments to measure.
    EmptyRoute,
    /// An axial length, mixed-path metric or required join classification was unavailable.
    UnsupportedRouteGeometry,
    /// Feed rate was proved negative.
    NegativeFeedRate,
    /// Feed rate was proved zero.
    ZeroFeedRate,
    /// Acceleration limit was proved negative.
    NegativeAcceleration,
    /// Acceleration limit was proved zero.
    ZeroAcceleration,
    /// Candidate traversal time was proved negative.
    NegativeTime,
    /// Candidate traversal time was proved zero where positive time is required.
    ZeroTime,
    /// Exact comparison could not choose the acceleration-limited profile.
    UnknownFeedProfile,
    /// Jerk limit was proved negative.
    NegativeJerk,
    /// Jerk limit was proved zero.
    ZeroJerk,
    /// Exact scalar division failed while deriving feed-profile facts.
    UnsupportedDivision,
    /// Corner radius was proved negative.
    NegativeCornerRadius,
    /// Corner radius was proved zero.
    ZeroCornerRadius,
    /// Lookahead schedule vectors do not match the retained route shape.
    ScheduleShapeMismatch,
    /// An exact square-root construction failed during lookahead planning.
    UnsupportedRadical,
    /// Independent replay rejected the internally generated lookahead proposal.
    LookaheadProposalUncertified,
    /// Both boundary feeds were zero for a transition that requires motion.
    ZeroBoundaryFeeds,
    /// Independent replay rejected an internally generated jerk proposal.
    JerkProposalUncertified,
    /// Exact power-of-two jerk refinement exhausted its caller-owned bound.
    JerkRefinementBudgetExceeded,
    /// No affine spans or no dense axis limits were supplied for projection.
    EmptyAxisProjection,
    /// An affine projection vector did not match the dense axis-limit count.
    AxisProjectionShapeMismatch,
    /// An absolute affine axis derivative was proved negative.
    NegativeAxisProjection,
    /// An affine span had no positive machine-axis derivative.
    DegenerateAxisProjection,
    /// Independent replay rejected internally selected affine axis limits.
    AxisProjectionProposalUncertified,
    /// The selected predicate policy could not certify a scalar sign.
    PredicateUnresolved,
}

/// Create a one-bump rectangular meander from an exact extra length.
///
/// Certified zero extra length retains the original segment. An unresolved sign
/// returns [`MeanderError::PredicateUnresolved`] under either policy.
/// For a positive extra length, this replaces one axis-aligned source segment by
/// three axis-aligned segments: connector, parallel offset run, connector. The
/// added path length is exactly `2 * amplitude`, so `amplitude = extra / 2`.
/// The topology is intentionally simple; clearance against other traces, pads,
/// and board edges must still be certified by the exact PCB predicates.
pub fn single_detour_meander(
    source: &LinePathSegment,
    extra_length: Real,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<SingleDetourMeander, MeanderError> {
    let policy = policy.certified_only();
    match classify_real_sign(&extra_length, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeExtraLength),
        Some(Sign::Zero) => {
            return Ok(SingleDetourMeander {
                source: source.clone(),
                extra_length,
                amplitude: Real::zero(),
                segments: vec![source.clone()],
            });
        }
        Some(Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }

    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let amplitude =
        (extra_length.clone() / Real::from(2)).map_err(|_| MeanderError::UnsupportedDivision)?;
    let offset = offset_axis_aligned_segment(source, amplitude.clone(), side, policy)
        .map_err(MeanderError::Offset)?;
    let first = line_segment_with_policy(
        source.start().clone(),
        offset.segment.start().clone(),
        policy,
    )?;
    let last =
        line_segment_with_policy(offset.segment.end().clone(), source.end().clone(), policy)?;
    Ok(SingleDetourMeander {
        source: source.clone(),
        extra_length,
        amplitude,
        segments: vec![first, offset.segment, last],
    })
}

/// Create a repeated rectangular meander with exact equal bump amplitudes.
///
/// The source is split into `bump_count` equal axis-aligned subsegments. Each
/// subsegment is replaced by connector, parallel offset run, and connector
/// pieces, adding exactly `2 * amplitude` of length per bump. The construction
/// is deliberately a candidate generator only: clearance, no-short, and
/// board-edge predicates must still certify the emitted swept geometry before a
/// router commits it, following Yap's exact-geometric-computation boundary.
pub fn multi_detour_meander(
    source: &LinePathSegment,
    extra_length: Real,
    bump_count: u64,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<MultiDetourMeander, MeanderError> {
    build_multi_detour_meander_with_side(source, extra_length, bump_count, policy, |_| side)
}

/// Create a repeated rectangular meander with exact alternating sides.
///
/// This is the first topology variant beyond same-side equal bumps. It still
/// uses equal amplitudes so the continuous parameter remains
/// `extra / (2 * bumps)`, but adjacent bumps alternate around the source
/// segment to reduce one-sided excursions. Lee/Hightower-style routing can
/// propose this topology, while exact path predicates must still certify
/// clearance before output, matching Yap's proposed-object/certified-decision
/// split.
pub fn alternating_detour_meander(
    source: &LinePathSegment,
    extra_length: Real,
    bump_count: u64,
    first_side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<MultiDetourMeander, MeanderError> {
    build_multi_detour_meander_with_side(source, extra_length, bump_count, policy, |index| {
        if index % 2 == 0 {
            first_side
        } else {
            opposite_side(first_side)
        }
    })
}

/// Create a rectangular meander with caller-supplied exact amplitudes.
///
/// The source is split into as many equal subsegments as there are amplitudes.
/// Each nonzero amplitude creates one rectangular detour of that exact height,
/// adding `2 * amplitude` to the path. This is a candidate-construction layer:
/// obstacle avoidance may choose the amplitudes, but exact length replay and
/// clearance predicates still decide whether the route can be accepted.
pub fn nonuniform_detour_meander(
    source: &LinePathSegment,
    amplitudes: Vec<Real>,
    side: OffsetSide,
    policy: PredicatePolicy,
) -> Result<NonUniformDetourMeander, MeanderError> {
    build_nonuniform_detour_meander_with_side(source, amplitudes, policy, |_| side)
}

/// Choose the preferred side of each equal bump when clear of every closed
/// rectangle, otherwise the opposite side. Both candidates are checked.
/// A zero extension checks the entire unchanged source, including a diagonal
/// or point, and records no side choices. Contact blocks even at an endpoint.
/// Reversed bounds fail before placement. Undecided comparisons return
/// [`MeanderError::ObstacleDecisionUnknown`] under either policy.
pub fn obstacle_aware_detour_meander(
    source: &LinePathSegment,
    extra_length: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    obstacles: Vec<MeanderObstacle>,
    policy: PredicatePolicy,
) -> Result<ObstacleAwareDetourMeander, MeanderError> {
    let policy = policy.certified_only();
    validate_obstacles(&obstacles, policy)?;
    if bump_count == 0 {
        return Err(MeanderError::ZeroBumps);
    }
    match classify_real_sign(&extra_length, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeExtraLength),
        Some(Sign::Zero) => {
            for obstacle in &obstacles {
                if segment_intersects_obstacle(source, obstacle, policy)? {
                    return Err(MeanderError::ObstacleConflict);
                }
            }
            let meander = MultiDetourMeander {
                source: source.clone(),
                extra_length,
                bump_count,
                amplitude: Real::zero(),
                segments: vec![source.clone()],
            };
            return Ok(ObstacleAwareDetourMeander {
                meander,
                selected_sides: Vec::new(),
                obstacles,
            });
        }
        Some(Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }

    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let divisor = Real::from(2) * Real::from(bump_count_i64);
    let amplitude =
        (extra_length.clone() / divisor).map_err(|_| MeanderError::UnsupportedDivision)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };

    let selected_sides = classify_meander_placement_slots_with_step(
        source,
        amplitude.clone(),
        bump_count,
        preferred_side,
        obstacles.clone(),
        step_x,
        step_y,
        policy,
    )?
    .slots
    .into_iter()
    .map(|slot| slot.selected_side.ok_or(MeanderError::ObstacleConflict))
    .collect::<Result<Vec<_>, _>>()?;

    let meander =
        build_multi_detour_meander_with_side(source, extra_length, bump_count, policy, |index| {
            selected_sides[index as usize]
        })?;
    Ok(ObstacleAwareDetourMeander {
        meander,
        selected_sides,
        obstacles,
    })
}

/// Place equal rectangular bumps around closed rectangles, discs and simple
/// orthogonal polygons. For positive extra length, classify both sides of
/// every axial window and prefer the requested clear side. Zero extension
/// checks the original segment once, including a diagonal or point, and
/// retains it with no side choices only when clear. Tangency counts as contact.
///
/// All keepouts are validated first. A blocked route returns
/// [`MeanderError::ObstacleConflict`]. An unresolved incidence returns
/// [`MeanderError::ObstacleDecisionUnknown`] under either policy.
/// This tests centerlines only. Copper width and board spacing need separate checks.
pub fn keepout_aware_detour_meander(
    source: &LinePathSegment,
    extra_length: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    keepouts: Vec<MeanderKeepout>,
    policy: PredicatePolicy,
) -> Result<KeepoutAwareDetourMeander, MeanderError> {
    let policy = policy.certified_only();
    validate_meander_keepouts(&keepouts, policy)?;
    if bump_count == 0 {
        return Err(MeanderError::ZeroBumps);
    }
    match classify_real_sign(&extra_length, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeExtraLength),
        Some(Sign::Zero) => {
            if segment_intersects_any_keepout(source, &keepouts, policy)? {
                return Err(MeanderError::ObstacleConflict);
            }
            let meander = MultiDetourMeander {
                source: source.clone(),
                extra_length,
                bump_count,
                amplitude: Real::zero(),
                segments: vec![source.clone()],
            };
            return Ok(KeepoutAwareDetourMeander {
                meander,
                selected_sides: Vec::new(),
                keepouts,
            });
        }
        Some(Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }

    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let divisor = Real::from(2) * Real::from(bump_count_i64);
    let amplitude =
        (extra_length.clone() / divisor).map_err(|_| MeanderError::UnsupportedDivision)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };

    let selected_sides = classify_meander_placement_slots_with_keepout_step(
        source,
        amplitude,
        bump_count,
        preferred_side,
        keepouts.clone(),
        step_x,
        step_y,
        policy,
    )?
    .slots
    .into_iter()
    .map(|slot| slot.selected_side.ok_or(MeanderError::ObstacleConflict))
    .collect::<Result<Vec<_>, _>>()?;

    let meander =
        build_multi_detour_meander_with_side(source, extra_length, bump_count, policy, |index| {
            selected_sides[index as usize]
        })?;
    Ok(KeepoutAwareDetourMeander {
        meander,
        selected_sides,
        keepouts,
    })
}

/// Classify equal meander placement windows against retained obstacles.
///
/// The function does not emit route geometry. It only splits the source into
/// exact equal windows and classifies both candidate sides for each window,
/// making obstacle-aware placement auditable before a meander topology is
/// committed.
pub fn classify_meander_placement_slots(
    source: &LinePathSegment,
    amplitude: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    obstacles: Vec<MeanderObstacle>,
    policy: PredicatePolicy,
) -> Result<MeanderPlacementReport, MeanderError> {
    let policy = policy.certified_only();
    validate_obstacles(&obstacles, policy)?;
    if bump_count == 0 {
        return Err(MeanderError::ZeroBumps);
    }
    match classify_real_sign(&amplitude, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeAmplitude),
        Some(Sign::Zero | Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }
    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };
    classify_meander_placement_slots_with_step(
        source,
        amplitude,
        bump_count,
        preferred_side,
        obstacles,
        step_x,
        step_y,
        policy,
    )
}

/// Classify arbitrary exact meander placement candidates against keepouts.
///
/// This is the general predicate stage behind equal-window placement. It does
/// not require a uniform pitch or amplitude: each caller-supplied candidate
/// keeps its own axis-aligned base window and exact bump amplitude. The
/// function follows Lee/Hightower routing as candidate generation only, then
/// applies Yap's exact decision boundary by rejecting unsupported geometry,
/// negative amplitudes and invalid keepouts. Both blocked sides still produce
/// a slot, with no selected side. The caller decides how to handle such slots.
pub fn classify_meander_candidate_slots(
    candidates: Vec<MeanderPlacementCandidate>,
    preferred_side: OffsetSide,
    obstacles: Vec<MeanderObstacle>,
    policy: PredicatePolicy,
) -> Result<MeanderCandidatePlacementReport, MeanderError> {
    let policy = policy.certified_only();
    validate_obstacles(&obstacles, policy)?;
    if candidates.is_empty() {
        return Err(MeanderError::ZeroBumps);
    }
    let slots = classify_meander_candidates(&candidates, preferred_side, &obstacles, policy)?;
    Ok(MeanderCandidatePlacementReport { obstacles, slots })
}

/// Classify equal meander placement windows against generalized keepouts.
///
/// Test closed rectangles by axial bounds, discs by squared distance and
/// simple rectilinear loops by containment and edge incidence. At zero
/// amplitude both choices cover the base. A blocked pair produces a slot
/// with no selected side. Invalid or undecided inputs fail the query.
pub fn classify_meander_placement_slots_with_keepouts(
    source: &LinePathSegment,
    amplitude: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    keepouts: Vec<MeanderKeepout>,
    policy: PredicatePolicy,
) -> Result<MeanderKeepoutPlacementReport, MeanderError> {
    let policy = policy.certified_only();
    validate_meander_keepouts(&keepouts, policy)?;
    if bump_count == 0 {
        return Err(MeanderError::ZeroBumps);
    }
    match classify_real_sign(&amplitude, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeAmplitude),
        Some(Sign::Zero | Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }
    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };
    classify_meander_placement_slots_with_keepout_step(
        source,
        amplitude,
        bump_count,
        preferred_side,
        keepouts,
        step_x,
        step_y,
        policy,
    )
}

/// Classify arbitrary exact meander placement candidates against keepouts.
///
/// This is the generalized retained-shape predicate layer behind
/// [`classify_meander_candidate_slots`]. It accepts the same exact candidate
/// windows and tests them against rectangles, discs and orthogonal polygons.
pub fn classify_meander_candidate_slots_with_keepouts(
    candidates: Vec<MeanderPlacementCandidate>,
    preferred_side: OffsetSide,
    keepouts: Vec<MeanderKeepout>,
    policy: PredicatePolicy,
) -> Result<MeanderKeepoutCandidatePlacementReport, MeanderError> {
    let policy = policy.certified_only();
    validate_meander_keepouts(&keepouts, policy)?;
    if candidates.is_empty() {
        return Err(MeanderError::ZeroBumps);
    }
    let slots =
        classify_meander_candidates_with_keepouts(&candidates, preferred_side, &keepouts, policy)?;
    Ok(MeanderKeepoutCandidatePlacementReport { keepouts, slots })
}

/// Certify exact differential-pair skew for retained axis-aligned routes.
///
/// The residual is `first_length - second_length - target_skew = 0`, built by
/// [`crate::differential_pair_skew_equation`] and replayed through the
/// normal exact candidate-certification path. This does not certify no-short,
/// clearance, pad/via transitions, impedance, or board-edge rules; those stay
/// in the dedicated exact PCB predicates before any route is accepted.
pub fn certify_differential_pair_skew(
    first_route: &[LinePathSegment],
    second_route: &[LinePathSegment],
    target_skew: Real,
    policy: PredicatePolicy,
) -> Result<DifferentialPairSkewReport, RouteCertificationError> {
    if first_route.is_empty() || second_route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    let first_length = route_axis_length(first_route, policy)
        .ok_or(RouteCertificationError::UnsupportedRouteGeometry)?;
    let second_length = route_axis_length(second_route, policy)
        .ok_or(RouteCertificationError::UnsupportedRouteGeometry)?;
    let actual_skew = first_length.clone() - second_length.clone();
    let mut problem = Problem::default();
    problem.add_constraint(differential_pair_skew_equation(
        "differential pair skew",
        Expr::real(first_length.clone()),
        Expr::real(second_length.clone()),
        target_skew.clone(),
    ));
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    Ok(DifferentialPairSkewReport {
        first_length,
        second_length,
        actual_skew,
        target_skew,
        certification: certify_candidate(&analysis, &context),
    })
}

/// Certify a constant-feed traversal time for retained axis-aligned geometry.
///
/// The route is measured exactly from retained segment structure, then replayed
/// through [`crate::constant_feed_time_equation`]. This follows Yap's
/// exact-geometric-computation boundary: path objects provide exact facts,
/// solver rows certify continuous parameters, and downstream CAM/export code
/// still owns process-specific feed, acceleration, and controller constraints.
pub fn certify_constant_feed_time(
    route: &[LinePathSegment],
    feed_rate: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<ConstantFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    feed::require_positive_feed(&feed_rate, policy)?;
    feed::require_nonnegative_time(&target_time, policy)?;
    let path_length = route_axis_length(route, policy)
        .ok_or(RouteCertificationError::UnsupportedRouteGeometry)?;
    let mut problem = Problem::default();
    let time = problem.add_variable("time", target_time.clone());
    problem.add_constraint(constant_feed_time_equation(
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

/// Certify a symmetric acceleration-limited feed traversal time.
///
/// The retained route is measured as exact axis-aligned length. The profile
/// starts and ends at rest and uses a single exact acceleration limit in both
/// directions. If `acceleration * path_length < max_feed_rate^2`, the move is
/// triangular and never cruises. If the comparison is greater, the move has a
/// trapezoidal cruise plateau. Equality is retained as an explicit boundary
/// class. This is process-parameter replay only: controller blending,
/// lookahead, jerk limits, cutter engagement, and material constraints remain
/// separate exact reports before any CAM output is accepted.
pub fn certify_acceleration_limited_feed_time(
    route: &[LinePathSegment],
    max_feed_rate: Real,
    acceleration: Real,
    target_time: Real,
    policy: PredicatePolicy,
) -> Result<AccelerationLimitedFeedTimeReport, RouteCertificationError> {
    let policy = policy.certified_only();
    if route.is_empty() {
        return Err(RouteCertificationError::EmptyRoute);
    }
    feed::require_positive_feed(&max_feed_rate, policy)?;
    feed::require_positive_acceleration(&acceleration, policy)?;
    feed::require_nonnegative_time(&target_time, policy)?;
    let path_length = route_axis_length(route, policy)
        .ok_or(RouteCertificationError::UnsupportedRouteGeometry)?;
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

/// Reserve an entire count-derived buffer before splitting the source segment.
/// Check host indexing and byte layout separately from allocator refusal.
fn meander_buffer<T>(
    bumps: impl TryInto<usize>,
    entries_per_bump: usize,
) -> Result<Vec<T>, MeanderError> {
    let bumps = bumps
        .try_into()
        .map_err(|_| MeanderError::BumpCountTooLarge)?;
    let elements = bumps
        .checked_mul(entries_per_bump)
        .ok_or(MeanderError::BumpCountTooLarge)?;
    std::alloc::Layout::array::<T>(elements).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let mut buffer = Vec::new();
    buffer
        .try_reserve_exact(elements)
        .map_err(|_| MeanderError::StorageUnavailable {
            elements,
            element_bytes: std::mem::size_of::<T>(),
        })?;
    Ok(buffer)
}

/// Build one source subdivision per supplied amplitude, omitting the excursion at certified zero.
fn build_nonuniform_detour_meander_with_side(
    source: &LinePathSegment,
    amplitudes: Vec<Real>,
    policy: PredicatePolicy,
    side_for_index: impl Fn(u64) -> OffsetSide,
) -> Result<NonUniformDetourMeander, MeanderError> {
    let policy = policy.certified_only();
    if amplitudes.is_empty() {
        return Err(MeanderError::ZeroBumps);
    }
    for amplitude in &amplitudes {
        match classify_real_sign(amplitude, policy).value() {
            Some(Sign::Negative) => return Err(MeanderError::NegativeAmplitude),
            Some(Sign::Zero | Sign::Positive) => {}
            None => return Err(MeanderError::PredicateUnresolved),
        }
    }
    let extra_length = amplitudes
        .iter()
        .cloned()
        .fold(Real::zero(), |sum, amplitude| {
            sum + amplitude * Real::from(2)
        });
    match classify_real_sign(&extra_length, policy).value() {
        Some(Sign::Zero) => {
            return Ok(NonUniformDetourMeander {
                source: source.clone(),
                extra_length,
                amplitudes,
                segments: vec![source.clone()],
            });
        }
        Some(Sign::Positive) => {}
        Some(Sign::Negative) | None => return Err(MeanderError::PredicateUnresolved),
    }

    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count =
        u64::try_from(amplitudes.len()).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };

    let mut segments = meander_buffer(amplitudes.len(), 3)?;
    for (index, amplitude) in amplitudes.iter().enumerate() {
        if classify_real_sign(amplitude, policy).value() == Some(Sign::Zero) {
            let index = u64::try_from(index).map_err(|_| MeanderError::BumpCountTooLarge)?;
            let start = meander_split_point(source.start(), &step_x, &step_y, index)?;
            let end = meander_split_point(source.start(), &step_x, &step_y, index + 1)?;
            segments.push(line_segment_with_policy(start, end, policy)?);
            continue;
        }
        let index = u64::try_from(index).map_err(|_| MeanderError::BumpCountTooLarge)?;
        let start = meander_split_point(source.start(), &step_x, &step_y, index)?;
        let end = meander_split_point(source.start(), &step_x, &step_y, index + 1)?;
        let base = line_segment_with_policy(start, end, policy)?;
        let offset =
            offset_axis_aligned_segment(&base, amplitude.clone(), side_for_index(index), policy)
                .map_err(MeanderError::Offset)?;
        segments.push(line_segment_with_policy(
            base.start().clone(),
            offset.segment.start().clone(),
            policy,
        )?);
        segments.push(offset.segment.clone());
        segments.push(line_segment_with_policy(
            offset.segment.end().clone(),
            base.end().clone(),
            policy,
        )?);
    }

    Ok(NonUniformDetourMeander {
        source: source.clone(),
        extra_length,
        amplitudes,
        segments,
    })
}

/// At zero extension retain the source without subdivision. Otherwise require
/// an axial segment, compute the common amplitude and emit three legs per
/// window. Reserve storage before querying the caller's side selection.
fn build_multi_detour_meander_with_side(
    source: &LinePathSegment,
    extra_length: Real,
    bump_count: u64,
    policy: PredicatePolicy,
    side_for_index: impl Fn(u64) -> OffsetSide,
) -> Result<MultiDetourMeander, MeanderError> {
    let policy = policy.certified_only();
    if bump_count == 0 {
        return Err(MeanderError::ZeroBumps);
    }
    match classify_real_sign(&extra_length, policy).value() {
        Some(Sign::Negative) => return Err(MeanderError::NegativeExtraLength),
        Some(Sign::Zero) => {
            return Ok(MultiDetourMeander {
                source: source.clone(),
                extra_length,
                bump_count,
                amplitude: Real::zero(),
                segments: vec![source.clone()],
            });
        }
        Some(Sign::Positive) => {}
        None => return Err(MeanderError::PredicateUnresolved),
    }

    source
        .axis_length(policy)
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let axis = source
        .facts()
        .axis_aligned
        .ok_or(MeanderError::UnsupportedSourceGeometry)?;
    let bump_count_i64 = i64::try_from(bump_count).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let divisor = Real::from(2) * Real::from(bump_count_i64);
    let amplitude =
        (extra_length.clone() / divisor).map_err(|_| MeanderError::UnsupportedDivision)?;
    let bump_divisor = Real::from(bump_count_i64);
    let step_x = match axis {
        Axis::X => ((source.end().x.clone() - source.start().x.clone()) / bump_divisor.clone())
            .map_err(|_| MeanderError::UnsupportedDivision)?,
        Axis::Y => Real::zero(),
    };
    let step_y = match axis {
        Axis::X => Real::zero(),
        Axis::Y => ((source.end().y.clone() - source.start().y.clone()) / bump_divisor)
            .map_err(|_| MeanderError::UnsupportedDivision)?,
    };

    let mut segments = meander_buffer(bump_count, 3)?;
    for index in 0..bump_count {
        let start = meander_split_point(source.start(), &step_x, &step_y, index)?;
        let end = meander_split_point(source.start(), &step_x, &step_y, index + 1)?;
        let base = line_segment_with_policy(start, end, policy)?;
        let offset =
            offset_axis_aligned_segment(&base, amplitude.clone(), side_for_index(index), policy)
                .map_err(MeanderError::Offset)?;
        segments.push(line_segment_with_policy(
            base.start().clone(),
            offset.segment.start().clone(),
            policy,
        )?);
        segments.push(offset.segment.clone());
        segments.push(line_segment_with_policy(
            offset.segment.end().clone(),
            base.end().clone(),
            policy,
        )?);
    }

    Ok(MultiDetourMeander {
        source: source.clone(),
        extra_length,
        bump_count,
        amplitude,
        segments,
    })
}

/// Reverse the local left/right normal choice without reversing the source.
fn opposite_side(side: OffsetSide) -> OffsetSide {
    match side {
        OffsetSide::Left => OffsetSide::Right,
        OffsetSide::Right => OffsetSide::Left,
    }
}

/// Split a validated axial source by the supplied step and classify each
/// window against closed rectangular bounds. Keep input order and obstacles.
#[allow(clippy::too_many_arguments)]
fn classify_meander_placement_slots_with_step(
    source: &LinePathSegment,
    amplitude: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    obstacles: Vec<MeanderObstacle>,
    step_x: Real,
    step_y: Real,
    policy: PredicatePolicy,
) -> Result<MeanderPlacementReport, MeanderError> {
    let mut candidates = meander_buffer(bump_count, 1)?;
    for index in 0..bump_count {
        let start = meander_split_point(source.start(), &step_x, &step_y, index)?;
        let end = meander_split_point(source.start(), &step_x, &step_y, index + 1)?;
        let base = line_segment_with_policy(start, end, policy)?;
        candidates.push(MeanderPlacementCandidate {
            base,
            amplitude: amplitude.clone(),
        });
    }
    let slots = classify_meander_candidates(&candidates, preferred_side, &obstacles, policy)?;
    Ok(MeanderPlacementReport {
        source: source.clone(),
        amplitude,
        obstacles,
        slots,
    })
}

/// Construct equal windows from the original start and a signed axial step.
/// Each retains the same amplitude and uses the full validated keepout set.
#[allow(clippy::too_many_arguments)]
fn classify_meander_placement_slots_with_keepout_step(
    source: &LinePathSegment,
    amplitude: Real,
    bump_count: u64,
    preferred_side: OffsetSide,
    keepouts: Vec<MeanderKeepout>,
    step_x: Real,
    step_y: Real,
    policy: PredicatePolicy,
) -> Result<MeanderKeepoutPlacementReport, MeanderError> {
    let mut candidates = meander_buffer(bump_count, 1)?;
    for index in 0..bump_count {
        let start = meander_split_point(source.start(), &step_x, &step_y, index)?;
        let end = meander_split_point(source.start(), &step_x, &step_y, index + 1)?;
        let base = line_segment_with_policy(start, end, policy)?;
        candidates.push(MeanderPlacementCandidate {
            base,
            amplitude: amplitude.clone(),
        });
    }
    let slots =
        classify_meander_candidates_with_keepouts(&candidates, preferred_side, &keepouts, policy)?;
    Ok(MeanderKeepoutPlacementReport {
        source: source.clone(),
        amplitude,
        keepouts,
        slots,
    })
}

/// Wrap rectangular obstacles in the shared shape vocabulary for the two-sided test.
fn classify_meander_candidates(
    candidates: &[MeanderPlacementCandidate],
    preferred_side: OffsetSide,
    obstacles: &[MeanderObstacle],
    policy: PredicatePolicy,
) -> Result<Vec<MeanderPlacementSlot>, MeanderError> {
    let keepouts = rectangular_keepouts(obstacles);
    classify_meander_candidates_with_keepouts(candidates, preferred_side, &keepouts, policy)
}

/// Require nonnegative amplitudes and axial bases. Evaluate both sides in
/// preference order even when the first is clear. A blocked pair records
/// no choice. Unknown predicates abort the report before publication.
fn classify_meander_candidates_with_keepouts(
    candidates: &[MeanderPlacementCandidate],
    preferred_side: OffsetSide,
    keepouts: &[MeanderKeepout],
    policy: PredicatePolicy,
) -> Result<Vec<MeanderPlacementSlot>, MeanderError> {
    let mut slots = meander_buffer(candidates.len(), 1)?;
    let opposite = opposite_side(preferred_side);
    for (index, candidate) in candidates.iter().enumerate() {
        match classify_real_sign(&candidate.amplitude, policy).value() {
            Some(Sign::Negative) => return Err(MeanderError::NegativeAmplitude),
            Some(Sign::Zero | Sign::Positive) => {}
            None => return Err(MeanderError::PredicateUnresolved),
        }
        candidate
            .base
            .axis_length(policy)
            .ok_or(MeanderError::UnsupportedSourceGeometry)?;
        candidate
            .base
            .facts()
            .axis_aligned
            .ok_or(MeanderError::UnsupportedSourceGeometry)?;
        let preferred_blocked = candidate_bump_blocked(
            &candidate.base,
            &candidate.amplitude,
            preferred_side,
            keepouts,
            policy,
        )?;
        let opposite_blocked = candidate_bump_blocked(
            &candidate.base,
            &candidate.amplitude,
            opposite,
            keepouts,
            policy,
        )?;
        let selected_side = if !preferred_blocked {
            Some(preferred_side)
        } else if !opposite_blocked {
            Some(opposite)
        } else {
            None
        };
        let index = u64::try_from(index).map_err(|_| MeanderError::BumpCountTooLarge)?;
        slots.push(MeanderPlacementSlot {
            index,
            base: candidate.base.clone(),
            amplitude: candidate.amplitude.clone(),
            preferred_side,
            preferred_blocked,
            opposite_side: opposite,
            opposite_blocked,
            selected_side,
        });
    }
    Ok(slots)
}

/// Check the outgoing connector, parallel leg and returning connector in
/// traversal order. Stop querying keepouts on the first contact or error.
fn candidate_bump_blocked(
    base: &LinePathSegment,
    amplitude: &Real,
    side: OffsetSide,
    keepouts: &[MeanderKeepout],
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    let offset = offset_axis_aligned_segment(base, amplitude.clone(), side, policy)
        .map_err(MeanderError::Offset)?;
    let offset_segment = offset.segment;
    let candidate_segments = [
        line_segment_with_policy(base.start().clone(), offset_segment.start().clone(), policy)?,
        offset_segment.clone(),
        line_segment_with_policy(offset_segment.end().clone(), base.end().clone(), policy)?,
    ];
    candidate_segments
        .iter()
        .try_fold(false, |blocked, segment| {
            if blocked {
                Ok(true)
            } else {
                segment_intersects_any_keepout(segment, keepouts, policy)
            }
        })
}

/// Copy each rectangle into a closed keepout without changing input order.
fn rectangular_keepouts(obstacles: &[MeanderObstacle]) -> Vec<MeanderKeepout> {
    obstacles
        .iter()
        .cloned()
        .map(MeanderKeepout::Rectangular)
        .collect()
}

/// Decide both coordinate orders. A proved reversal makes the rectangle
/// invalid even if the other order is unknown. Equal bounds are permitted.
fn validate_obstacles(
    obstacles: &[MeanderObstacle],
    policy: PredicatePolicy,
) -> Result<(), MeanderError> {
    for obstacle in obstacles {
        let ordered_x = compare_reals(&obstacle.min.x, &obstacle.max.x, policy).value();
        let ordered_y = compare_reals(&obstacle.min.y, &obstacle.max.y, policy).value();
        if ordered_x == Some(Ordering::Greater) || ordered_y == Some(Ordering::Greater) {
            return Err(MeanderError::InvalidObstacleBounds);
        }
        if ordered_x.is_none() || ordered_y.is_none() {
            return Err(MeanderError::ObstacleDecisionUnknown);
        }
    }
    Ok(())
}

/// Validate every shape before placement. A zero-radius disc is a point.
/// Polygon closure is implicit. Imported grid coordinates are rational.
/// Modeling callers pass a certified-only policy.
pub(crate) fn validate_meander_keepouts(
    keepouts: &[MeanderKeepout],
    policy: PredicatePolicy,
) -> Result<(), MeanderError> {
    for keepout in keepouts {
        match keepout {
            MeanderKeepout::Rectangular(obstacle) => {
                validate_obstacles(std::slice::from_ref(obstacle), policy)?;
            }
            MeanderKeepout::Circular { radius, .. } => {
                match classify_real_sign(radius, policy).value() {
                    Some(Sign::Negative) => return Err(MeanderError::NegativeObstacleRadius),
                    Some(Sign::Zero | Sign::Positive) => {}
                    None => return Err(MeanderError::PredicateUnresolved),
                }
            }
            MeanderKeepout::OrthogonalPolygon { vertices } => {
                validate_orthogonal_keepout_vertices(vertices, policy)?;
            }
        }
    }
    Ok(())
}

/// Scan admitted keepouts in order until contact or an undecided test. An empty list is clear.
fn segment_intersects_any_keepout(
    segment: &LinePathSegment,
    keepouts: &[MeanderKeepout],
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    keepouts.iter().try_fold(false, |blocked, keepout| {
        if blocked {
            Ok(true)
        } else {
            segment_intersects_keepout(segment, keepout, policy)
        }
    })
}

/// Dispatch closed centerline incidence to the predicate for the retained shape.
fn segment_intersects_keepout(
    segment: &LinePathSegment,
    keepout: &MeanderKeepout,
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    match keepout {
        MeanderKeepout::Rectangular(obstacle) => {
            segment_intersects_obstacle(segment, obstacle, policy)
        }
        MeanderKeepout::Circular { center, radius } => {
            segment_intersects_circular_keepout(segment, center, radius, policy)
        }
        MeanderKeepout::OrthogonalPolygon { vertices } => {
            segment_intersects_orthogonal_keepout(segment, vertices, policy)
        }
    }
}

/// Use strict separation of bounds for axial legs, including points. A
/// diagonal can miss a rectangle within its bounds, so test the actual
/// squared distance to the closed rectangle in that case.
fn segment_intersects_obstacle(
    segment: &LinePathSegment,
    obstacle: &MeanderObstacle,
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    if segment.facts().axis_aligned.is_none() {
        let bounds = (
            obstacle.min.x.clone(),
            obstacle.max.x.clone(),
            obstacle.min.y.clone(),
            obstacle.max.y.clone(),
        );
        let distance = crate::pcb::segment_rect_distance_squared(segment, bounds, policy)
            .ok_or(MeanderError::ObstacleDecisionUnknown)?;
        return compare_reals(&distance, &Real::zero(), policy)
            .value()
            .map(|order| order == Ordering::Equal)
            .ok_or(MeanderError::ObstacleDecisionUnknown);
    }
    let separated_left = strict_less_with_policy(&segment.bounds_max().x, &obstacle.min.x, policy)?;
    let separated_right =
        strict_less_with_policy(&obstacle.max.x, &segment.bounds_min().x, policy)?;
    let separated_below =
        strict_less_with_policy(&segment.bounds_max().y, &obstacle.min.y, policy)?;
    let separated_above =
        strict_less_with_policy(&obstacle.max.y, &segment.bounds_min().y, policy)?;
    Ok(!(separated_left || separated_right || separated_below || separated_above))
}

/// Compare squared distance with squared radius, counting tangency.
/// Clamp each component for an axial leg and project onto the finite
/// segment for a diagonal. An undecided projection cannot clear a route.
fn segment_intersects_circular_keepout(
    segment: &LinePathSegment,
    center: &Point2,
    radius: &Real,
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    let distance_squared = if segment.facts().axis_aligned.is_none() {
        crate::pcb_shared::point_segment_distance_squared(center, segment, policy)
            .ok_or(MeanderError::ObstacleDecisionUnknown)?
    } else {
        let dx = distance_to_interval(
            &center.x,
            &segment.bounds_min().x,
            &segment.bounds_max().x,
            policy,
        )?;
        let dy = distance_to_interval(
            &center.y,
            &segment.bounds_min().y,
            &segment.bounds_max().y,
            policy,
        )?;
        dx.clone() * dx + dy.clone() * dy
    };
    let radius_squared = radius.clone() * radius.clone();
    match compare_reals(&distance_squared, &radius_squared, policy).value() {
        Some(Ordering::Less | Ordering::Equal) => Ok(true),
        Some(Ordering::Greater) => Ok(false),
        None => Err(MeanderError::ObstacleDecisionUnknown),
    }
}

/// Measure distance to a closed ordered interval. Interior and boundary points contribute zero.
fn distance_to_interval(
    coordinate: &Real,
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> Result<Real, MeanderError> {
    match compare_reals(coordinate, min, policy).value() {
        Some(Ordering::Less) => return Ok(min.clone() - coordinate.clone()),
        Some(Ordering::Equal | Ordering::Greater) => {}
        None => return Err(MeanderError::ObstacleDecisionUnknown),
    }
    match compare_reals(max, coordinate, policy).value() {
        Some(Ordering::Less) => Ok(coordinate.clone() - max.clone()),
        Some(Ordering::Equal | Ordering::Greater) => Ok(Real::zero()),
        None => Err(MeanderError::ObstacleDecisionUnknown),
    }
}

/// Require a proved strict gap. Equality gives contact and undecided order propagates.
fn strict_less_with_policy(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Result<bool, MeanderError> {
    match hyperlimit::compare_reals(left, right, policy).value() {
        Some(std::cmp::Ordering::Less) => Ok(true),
        Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater) => Ok(false),
        None => Err(MeanderError::ObstacleDecisionUnknown),
    }
}

/// Sum the stored legs without evaluating continuity. Fail on the first unavailable axial length.
fn exact_axis_length(
    segments: &[LinePathSegment],
    policy: PredicatePolicy,
) -> Result<Real, MeanderError> {
    segments
        .iter()
        .map(|segment| {
            segment
                .axis_length(policy)
                .ok_or(MeanderError::UnsupportedSourceGeometry)
        })
        .try_fold(Real::zero(), |sum, length| {
            length.map(|length| sum + length)
        })
}

/// Sums certified axial lengths in traversal order, including degenerate point segments.
fn route_axis_length(segments: &[LinePathSegment], policy: PredicatePolicy) -> Option<Real> {
    segments
        .iter()
        .map(|segment| segment.axis_length(policy))
        .try_fold(Real::zero(), |sum, length| {
            length.map(|length| sum + length)
        })
}

/// Retain a generated leg, reporting unresolved endpoint bounds as a predicate failure.
fn line_segment_with_policy(
    start: Point2,
    end: Point2,
    policy: PredicatePolicy,
) -> Result<LinePathSegment, MeanderError> {
    LinePathSegment::new(start, end, policy).map_err(|_| MeanderError::PredicateUnresolved)
}

/// Selects triangular, boundary or cruising motion by comparing a L with V².
/// The calling certifiers require a proved comparison.
fn classify_acceleration_limited_profile(
    path_length: &Real,
    max_feed_rate: &Real,
    acceleration: &Real,
    policy: PredicatePolicy,
) -> Option<AccelerationLimitedFeedProfileClass> {
    let accel_distance_product = acceleration.clone() * path_length.clone();
    let feed_squared = max_feed_rate.clone() * max_feed_rate.clone();
    match compare_reals(&accel_distance_product, &feed_squared, policy).value()? {
        Ordering::Less => Some(AccelerationLimitedFeedProfileClass::Triangular),
        Ordering::Equal => Some(AccelerationLimitedFeedProfileClass::Boundary),
        Ordering::Greater => Some(AccelerationLimitedFeedProfileClass::Trapezoidal),
    }
}

/// Builds the selected denominator-free equation for a symmetric rest-to-rest
/// profile. An unclassified motion has no admissible residual.
fn acceleration_limited_feed_time_equation(
    name: impl Into<String>,
    path_length: Real,
    max_feed_rate: Real,
    acceleration: Real,
    time: VariableId,
    profile: AccelerationLimitedFeedProfileClass,
) -> Result<Constraint, RouteCertificationError> {
    let time_expr = Expr::symbol(time.into(), "time");
    Ok(match profile {
        AccelerationLimitedFeedProfileClass::Triangular => Constraint::equality(
            name,
            Expr::real(acceleration) * time_expr.clone() * time_expr
                - Expr::real(Real::from(4) * path_length),
        ),
        AccelerationLimitedFeedProfileClass::Boundary
        | AccelerationLimitedFeedProfileClass::Trapezoidal => Constraint::equality(
            name,
            Expr::real(acceleration.clone()) * Expr::real(max_feed_rate.clone()) * time_expr
                - Expr::real(acceleration * path_length)
                - Expr::real(max_feed_rate.clone() * max_feed_rate),
        ),
        AccelerationLimitedFeedProfileClass::Unknown => {
            return Err(RouteCertificationError::UnknownFeedProfile);
        }
    })
}

/// Evaluate start plus index times the signed step after checking that the index fits i64.
fn meander_split_point(
    start: &Point2,
    step_x: &Real,
    step_y: &Real,
    index: u64,
) -> Result<Point2, MeanderError> {
    let index = i64::try_from(index).map_err(|_| MeanderError::BumpCountTooLarge)?;
    let scale = Real::from(index);
    Ok(Point2::new(
        start.x.clone() + step_x.clone() * scale.clone(),
        start.y.clone() + step_y.clone() * scale,
    ))
}

/// Direct checks of the private motion-profile replay boundary.
#[cfg(test)]
mod feed_profile_tests {
    use super::*;

    /// An unknown branch supplies no valid equation, even when all scalar inputs are positive.
    #[test]
    fn an_unknown_acceleration_profile_cannot_certify_a_tautology() {
        let mut problem = Problem::default();
        let time = problem.add_variable("time", Real::one());
        assert!(matches!(
            acceleration_limited_feed_time_equation(
                "unclassified",
                Real::one(),
                Real::one(),
                Real::one(),
                time,
                AccelerationLimitedFeedProfileClass::Unknown,
            ),
            Err(RouteCertificationError::UnknownFeedProfile)
        ));
    }
}
