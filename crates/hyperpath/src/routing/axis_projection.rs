//! Exact dense-axis projection for affine path spans.
//!
//! For an affine span parameterized by scalar path distance `s`, each machine
//! coordinate has a constant derivative `dq_i/ds`. The scalar path limits are
//! therefore bounded by
//!
//! `|dq_i/ds| * v <= V_i`,
//! `|dq_i/ds| * a <= A_i`, and
//! `|dq_i/ds| * j <= J_i`.
//!
//! This module selects the exact route-wide minimum across any number of dense
//! axes and retained spans, then independently replays every inequality through
//! `hypersolve`. The affine qualification is intentional: curved geometry or a
//! nonlinear kinematic map also has higher-derivative terms and must not reuse
//! this projection without separately certifying them.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, Problem, certify_candidate,
    context_from_problem,
};

use super::RouteCertificationError;
use super::feed::{require_positive_acceleration, require_positive_feed, require_positive_jerk};

/// Exact positive dynamic limits for one dense machine axis.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisMotionLimits {
    /// Maximum absolute axis velocity.
    pub maximum_velocity: Real,
    /// Maximum absolute axis acceleration.
    pub maximum_acceleration: Real,
    /// Maximum absolute axis jerk.
    pub maximum_jerk: Real,
}

/// Constant absolute machine-coordinate derivatives for one affine path span.
///
/// Entry `i` is the exact nonnegative value `|dq_i/ds|` for dense axis `i`.
/// The vector length must equal the axis-limit count. At least one derivative
/// must be certified positive so the span represents machine motion.
#[derive(Clone, Debug, PartialEq)]
pub struct AffineSpanAxisProjection {
    /// Exact absolute `dq_i/ds` values in dense-axis order.
    pub absolute_axis_derivatives: Vec<Real>,
}

/// Dense span/axis location which exactly attains one selected scalar limit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AxisProjectionBottleneck {
    /// Zero-based affine-span index.
    pub span_index: u64,
    /// Zero-based dense-axis index.
    pub axis_index: u64,
}

/// Independent projection replay for one affine span and one dense axis.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisProjectionRowReport {
    /// Zero-based affine-span index.
    pub span_index: u64,
    /// Zero-based dense-axis index.
    pub axis_index: u64,
    /// Exact absolute `dq_i/ds` used by all three inequalities.
    pub absolute_axis_derivative: Real,
    /// Exact axis limits against which the scalar candidate was replayed.
    pub axis_limits: AxisMotionLimits,
    /// Hypersolve replay of velocity, acceleration, and jerk projection rows.
    pub certification: CandidateCertificationReport,
}

/// Independent replay of one proposed route-wide affine projection.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisProjectedMotionLimitsReport {
    /// Proposed maximum scalar path feed.
    pub maximum_path_feed: Real,
    /// Proposed maximum scalar path acceleration.
    pub maximum_path_acceleration: Real,
    /// Proposed maximum scalar path jerk.
    pub maximum_path_jerk: Real,
    /// One three-row replay for every affine span/axis pair, including zeros.
    pub rows: Vec<AxisProjectionRowReport>,
    /// Span and axis counts supplied to replay. A shorter rectangle is incomplete.
    dimensions: (usize, usize),
}

impl AxisProjectedMotionLimitsReport {
    /// Require three proved inequalities at each position of a nonempty
    /// span-major grid of the original dimensions. This checks the retained
    /// solver statuses. Replay against the source after any numeric edit.
    pub fn all_satisfied(&self) -> bool {
        self.certified_dimensions().is_some()
    }

    /// Validate the grid against its input dimensions before indexing bottlenecks.
    fn certified_dimensions(&self) -> Option<(u64, u64)> {
        let (height, width) = self.dimensions;
        if height == 0 || width == 0 || self.rows.len() != height.checked_mul(width)? {
            return None;
        }
        for (span, rows) in self.rows.chunks_exact(width).enumerate() {
            for (axis, row) in rows.iter().enumerate() {
                if row.span_index != span as u64
                    || row.axis_index != axis as u64
                    || !crate::solve::replay_satisfied(
                        &row.certification,
                        &[ConstraintKind::GreaterOrEqual; 3],
                    )
                {
                    return None;
                }
            }
        }
        Some((height as u64, width as u64))
    }
}

/// Exact route-wide affine projection and its independent certification.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannedAxisProjectedMotionLimits {
    /// Exact maximum scalar path feed.
    pub maximum_path_feed: Real,
    /// Exact maximum scalar path acceleration.
    pub maximum_path_acceleration: Real,
    /// Exact maximum scalar path jerk.
    pub maximum_path_jerk: Real,
    /// First exact row attaining the feed limit.
    pub feed_bottleneck: AxisProjectionBottleneck,
    /// First exact row attaining the acceleration limit.
    pub acceleration_bottleneck: AxisProjectionBottleneck,
    /// First exact row attaining the jerk limit.
    pub jerk_bottleneck: AxisProjectionBottleneck,
    /// Independent replay of every span/axis inequality.
    pub certification: AxisProjectedMotionLimitsReport,
    /// Exact equality replay at the three retained bottleneck rows.
    pub bottleneck_certification: CandidateCertificationReport,
}

impl PlannedAxisProjectedMotionLimits {
    /// Require a certified grid, three in-range locations and three proved equalities.
    /// Run the planner again to determine the minimizing locations after edits.
    pub fn all_satisfied(&self) -> bool {
        let Some((spans, axes)) = self.certification.certified_dimensions() else {
            return false;
        };
        [
            self.feed_bottleneck,
            self.acceleration_bottleneck,
            self.jerk_bottleneck,
        ]
        .iter()
        .all(|b| b.span_index < spans && b.axis_index < axes)
            && crate::solve::replay_satisfied(
                &self.bottleneck_certification,
                &[ConstraintKind::Equality; 3],
            )
    }
}

/// Select and certify exact route-wide limits for affine dense-axis spans.
///
/// Each positive derivative contributes `axis_limit / |dq_i/ds|` as a scalar
/// candidate. Certified zero derivatives contribute no limit. The exact
/// minimum is selected independently for velocity, acceleration, and jerk;
/// ties retain the first span/axis row for deterministic evidence.
/// A weaker pair of limits can remain unordered if a tighter limit is
/// proved against both. A tie for first place requires certified equality.
/// Each dimension retains one quotient per undecided comparison for a
/// second pass. Every quotient is compared at most twice.
///
/// Both inputs must be nonempty. Each span must have one nonnegative
/// derivative per axis and at least one moving axis. All axis limits must
/// be positive. A proved domain error takes precedence over a missing sign.
/// If an input sign or the first minimizing row cannot be proved, both
/// policies return `PredicateUnresolved`.
/// Unavailable division returns `UnsupportedDivision`; failure to certify
/// the selected proposal or its limiting equalities returns `AxisProjectionProposalUncertified`.
pub fn plan_axis_projected_motion_limits(
    projections: &[AffineSpanAxisProjection],
    axis_limits: &[AxisMotionLimits],
    policy: PredicatePolicy,
) -> Result<PlannedAxisProjectedMotionLimits, RouteCertificationError> {
    let policy = policy.certified_only();
    validate_projection_inputs(projections, axis_limits, None, policy)?;

    let mut feed = ProjectionMinimum::default();
    let mut acceleration = ProjectionMinimum::default();
    let mut jerk = ProjectionMinimum::default();
    for (span_index, projection) in projections.iter().enumerate() {
        for (axis_index, derivative) in projection.absolute_axis_derivatives.iter().enumerate() {
            if !is_positive_projection(derivative, policy)? {
                continue;
            }
            let location = AxisProjectionBottleneck {
                span_index: span_index as u64,
                axis_index: axis_index as u64,
            };
            let limits = &axis_limits[axis_index];
            feed.include(&limits.maximum_velocity, derivative, location, policy)?;
            acceleration.include(&limits.maximum_acceleration, derivative, location, policy)?;
            jerk.include(&limits.maximum_jerk, derivative, location, policy)?;
        }
    }

    let (maximum_path_feed, feed_bottleneck) = feed.finish(policy)?;
    let (maximum_path_acceleration, acceleration_bottleneck) = acceleration.finish(policy)?;
    let (maximum_path_jerk, jerk_bottleneck) = jerk.finish(policy)?;
    let certification = certify_axis_projected_motion_limits(
        projections,
        axis_limits,
        maximum_path_feed.clone(),
        maximum_path_acceleration.clone(),
        maximum_path_jerk.clone(),
        policy,
    )?;
    let bottleneck_certification = certify_bottlenecks(
        projections,
        axis_limits,
        &maximum_path_feed,
        &maximum_path_acceleration,
        &maximum_path_jerk,
        feed_bottleneck,
        acceleration_bottleneck,
        jerk_bottleneck,
    );
    if !certification.all_satisfied() || !bottleneck_certification.all_satisfied() {
        return Err(RouteCertificationError::AxisProjectionProposalUncertified);
    }

    Ok(PlannedAxisProjectedMotionLimits {
        maximum_path_feed,
        maximum_path_acceleration,
        maximum_path_jerk,
        feed_bottleneck,
        acceleration_bottleneck,
        jerk_bottleneck,
        certification,
        bottleneck_certification,
    })
}

/// Replay proposed scalar limits against every affine dense-axis inequality.
///
/// Positive scalar limits below the route-wide minima can pass. A well-formed
/// proposal returns its per-axis reports even when an inequality fails or
/// remains undecided. Check [`AxisProjectedMotionLimitsReport::all_satisfied`]
/// before consuming those limits. The planner separately certifies maximality.
/// Both policies require certified input signs. The residual replay uses
/// Hypersolve's default bounded certification configuration. Grid layout
/// overflow gives `ReportTooLarge`. A refused grid allocation gives
/// `StorageUnavailable` before any rows are published.
///
/// On an axis with derivative two and velocity limit six, feed three is
/// maximal. Feed two is also safe, while feed four gives a velocity violation.
///
/// ```
/// use hyperlimit::PredicatePolicy;
/// use hyperpath::{AffineSpanAxisProjection, AxisMotionLimits, certify_axis_projected_motion_limits};
///
/// let spans = [AffineSpanAxisProjection { absolute_axis_derivatives: vec![2.into()] }];
/// let axes = [AxisMotionLimits {
///     maximum_velocity: 6.into(), maximum_acceleration: 4.into(), maximum_jerk: 2.into(),
/// }];
/// let replay = |feed: i32| certify_axis_projected_motion_limits(
///     &spans, &axes, feed.into(), 1.into(), 1.into(), PredicatePolicy::STRICT,
/// );
/// assert!(replay(2)?.all_satisfied());
/// assert!(replay(3)?.all_satisfied());
/// let excessive = replay(4)?;
/// assert!(!excessive.all_satisfied());
/// assert_eq!(excessive.rows[0].certification.certified_violation_rows, 1);
/// # Ok::<(), hyperpath::RouteCertificationError>(())
/// ```
pub fn certify_axis_projected_motion_limits(
    projections: &[AffineSpanAxisProjection],
    axis_limits: &[AxisMotionLimits],
    maximum_path_feed: Real,
    maximum_path_acceleration: Real,
    maximum_path_jerk: Real,
    policy: PredicatePolicy,
) -> Result<AxisProjectedMotionLimitsReport, RouteCertificationError> {
    let policy = policy.certified_only();
    validate_projection_inputs(
        projections,
        axis_limits,
        Some([
            &maximum_path_feed,
            &maximum_path_acceleration,
            &maximum_path_jerk,
        ]),
        policy,
    )?;
    let count = projections
        .len()
        .checked_mul(axis_limits.len())
        .ok_or(RouteCertificationError::ReportTooLarge)?;
    let mut rows = super::report_buffer(count)?;
    for (span_index, projection) in projections.iter().enumerate() {
        for (axis_index, derivative) in projection.absolute_axis_derivatives.iter().enumerate() {
            rows.push(AxisProjectionRowReport {
                span_index: span_index as u64,
                axis_index: axis_index as u64,
                absolute_axis_derivative: derivative.clone(),
                axis_limits: axis_limits[axis_index].clone(),
                certification: certify_projection_row(
                    derivative.clone(),
                    &axis_limits[axis_index],
                    maximum_path_feed.clone(),
                    maximum_path_acceleration.clone(),
                    maximum_path_jerk.clone(),
                ),
            });
        }
    }
    Ok(AxisProjectedMotionLimitsReport {
        maximum_path_feed,
        maximum_path_acceleration,
        maximum_path_jerk,
        rows,
        dimensions: (projections.len(), axis_limits.len()),
    })
}

/// Check the complete domain in axis, span and optional proposal order.
/// Defer missing signs so a later domain violation can reject the input.
/// An unresolved derivative alone cannot prove a span stationary.
fn validate_projection_inputs(
    projections: &[AffineSpanAxisProjection],
    axis_limits: &[AxisMotionLimits],
    proposal: Option<[&Real; 3]>,
    policy: PredicatePolicy,
) -> Result<(), RouteCertificationError> {
    if projections.is_empty() || axis_limits.is_empty() {
        return Err(RouteCertificationError::EmptyAxisProjection);
    }
    let mut pending = false;
    for limits in axis_limits {
        check_caps(
            [
                &limits.maximum_velocity,
                &limits.maximum_acceleration,
                &limits.maximum_jerk,
            ],
            policy,
            &mut pending,
        )?;
    }
    for projection in projections {
        if projection.absolute_axis_derivatives.len() != axis_limits.len() {
            return Err(RouteCertificationError::AxisProjectionShapeMismatch);
        }
        let mut stationary = true;
        for derivative in &projection.absolute_axis_derivatives {
            match is_positive_projection(derivative, policy) {
                Ok(true) => stationary = false,
                Ok(false) => (),
                Err(RouteCertificationError::PredicateUnresolved) => {
                    pending = true;
                    stationary = false;
                }
                Err(error) => return Err(error),
            }
        }
        if stationary {
            return Err(RouteCertificationError::DegenerateAxisProjection);
        }
    }
    if let Some(caps) = proposal {
        check_caps(caps, policy, &mut pending)?;
    }
    if pending {
        Err(RouteCertificationError::PredicateUnresolved)
    } else {
        Ok(())
    }
}

/// Apply the routing sign checks to axis or scalar caps in the same order.
/// A zero or negative cap is decisive even after an unresolved sign.
fn check_caps(
    [feed, acceleration, jerk]: [&Real; 3],
    policy: PredicatePolicy,
    pending: &mut bool,
) -> Result<(), RouteCertificationError> {
    let mut check = |result| match result {
        Err(RouteCertificationError::PredicateUnresolved) => {
            *pending = true;
            Ok(())
        }
        other => other,
    };
    check(require_positive_feed(feed, policy))?;
    check(require_positive_acceleration(acceleration, policy))?;
    check(require_positive_jerk(jerk, policy))
}

/// Distinguishes a moving axis from a certified zero derivative and rejects negative or undecided inputs.
fn is_positive_projection(
    value: &Real,
    policy: PredicatePolicy,
) -> Result<bool, RouteCertificationError> {
    match classify_real_sign(value, policy).value() {
        Some(Sign::Negative) => Err(RouteCertificationError::NegativeAxisProjection),
        Some(Sign::Zero) => Ok(false),
        Some(Sign::Positive) => Ok(true),
        None => Err(RouteCertificationError::PredicateUnresolved),
    }
}

/// One scalar cap and the first row attaining it. A smaller leader covers
/// all earlier comparisons by transitivity, except for deferred candidates.
#[derive(Default)]
struct ProjectionMinimum {
    /// First minimum among rows covered so far, absent until an axis moves.
    leader: Option<(Real, AxisProjectionBottleneck)>,
    /// Exact quotients still requiring proof against the final leader.
    deferred: Vec<(Real, AxisProjectionBottleneck)>,
}

impl ProjectionMinimum {
    /// Visit a moving row in span-major order. Keep the earlier row on a tie.
    fn include(
        &mut self,
        limit: &Real,
        derivative: &Real,
        location: AxisProjectionBottleneck,
        policy: PredicatePolicy,
    ) -> Result<(), RouteCertificationError> {
        let candidate =
            (limit / derivative).map_err(|_| RouteCertificationError::UnsupportedDivision)?;
        let Some((selected, _)) = &self.leader else {
            self.leader = Some((candidate, location));
            return Ok(());
        };
        match compare_reals(&candidate, selected, policy).value() {
            Some(Ordering::Less) => self.leader = Some((candidate, location)),
            Some(Ordering::Equal | Ordering::Greater) => (),
            None => {
                self.deferred.try_reserve(1).map_err(|_| {
                    RouteCertificationError::StorageUnavailable {
                        elements: self.deferred.len() + 1,
                        element_bytes: std::mem::size_of::<(Real, AxisProjectionBottleneck)>(),
                    }
                })?;
                self.deferred.push((candidate, location));
            }
        }
        Ok(())
    }

    /// Prove every outstanding comparison. A deferred row may precede the
    /// current leader, so compare source positions on a certified tie.
    fn finish(
        self,
        policy: PredicatePolicy,
    ) -> Result<(Real, AxisProjectionBottleneck), RouteCertificationError> {
        let (mut selected, mut first) = self
            .leader
            .ok_or(RouteCertificationError::DegenerateAxisProjection)?;
        for (candidate, location) in self.deferred {
            match compare_reals(&candidate, &selected, policy).value() {
                Some(Ordering::Less) => (selected, first) = (candidate, location),
                Some(Ordering::Equal)
                    if (location.span_index, location.axis_index)
                        < (first.span_index, first.axis_index) =>
                {
                    (selected, first) = (candidate, location);
                }
                Some(Ordering::Equal | Ordering::Greater) => (),
                None => return Err(RouteCertificationError::PredicateUnresolved),
            }
        }
        Ok((selected, first))
    }
}

/// Replays the three independent upper bounds for one span and axis, including stationary axes.
fn certify_projection_row(
    derivative: Real,
    axis_limits: &AxisMotionLimits,
    maximum_path_feed: Real,
    maximum_path_acceleration: Real,
    maximum_path_jerk: Real,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let feed = problem.add_variable("path_feed", maximum_path_feed);
    let acceleration = problem.add_variable("path_acceleration", maximum_path_acceleration);
    let jerk = problem.add_variable("path_jerk", maximum_path_jerk);
    problem.add_constraint(projection_constraint(
        "affine axis velocity projection",
        axis_limits.maximum_velocity.clone(),
        derivative.clone(),
        feed,
        "path_feed",
    ));
    problem.add_constraint(projection_constraint(
        "affine axis acceleration projection",
        axis_limits.maximum_acceleration.clone(),
        derivative.clone(),
        acceleration,
        "path_acceleration",
    ));
    problem.add_constraint(projection_constraint(
        "affine axis jerk projection",
        axis_limits.maximum_jerk.clone(),
        derivative,
        jerk,
        "path_jerk",
    ));
    certify_problem(problem)
}

/// Replays one equality for each limiting quantity at the row selected for that quantity.
#[allow(clippy::too_many_arguments)]
fn certify_bottlenecks(
    projections: &[AffineSpanAxisProjection],
    axis_limits: &[AxisMotionLimits],
    maximum_path_feed: &Real,
    maximum_path_acceleration: &Real,
    maximum_path_jerk: &Real,
    feed_bottleneck: AxisProjectionBottleneck,
    acceleration_bottleneck: AxisProjectionBottleneck,
    jerk_bottleneck: AxisProjectionBottleneck,
) -> CandidateCertificationReport {
    let mut problem = Problem::default();
    let feed = problem.add_variable("path_feed", maximum_path_feed.clone());
    let acceleration = problem.add_variable("path_acceleration", maximum_path_acceleration.clone());
    let jerk = problem.add_variable("path_jerk", maximum_path_jerk.clone());
    add_bottleneck_equality(
        &mut problem,
        "affine feed bottleneck equality",
        projections,
        axis_limits,
        feed_bottleneck,
        feed,
        "path_feed",
        |limits| limits.maximum_velocity.clone(),
    );
    add_bottleneck_equality(
        &mut problem,
        "affine acceleration bottleneck equality",
        projections,
        axis_limits,
        acceleration_bottleneck,
        acceleration,
        "path_acceleration",
        |limits| limits.maximum_acceleration.clone(),
    );
    add_bottleneck_equality(
        &mut problem,
        "affine jerk bottleneck equality",
        projections,
        axis_limits,
        jerk_bottleneck,
        jerk,
        "path_jerk",
        |limits| limits.maximum_jerk.clone(),
    );
    certify_problem(problem)
}

/// Adds limit minus derivative times the scalar candidate at a previously validated span and axis index.
#[allow(clippy::too_many_arguments)]
fn add_bottleneck_equality(
    problem: &mut Problem,
    name: &'static str,
    projections: &[AffineSpanAxisProjection],
    axis_limits: &[AxisMotionLimits],
    location: AxisProjectionBottleneck,
    candidate: hypersolve::VariableId,
    symbol_name: &'static str,
    limit: impl FnOnce(&AxisMotionLimits) -> Real,
) {
    let span_index = location.span_index as usize;
    let axis_index = location.axis_index as usize;
    let derivative = projections[span_index].absolute_axis_derivatives[axis_index].clone();
    problem.add_constraint(Constraint::equality(
        name,
        Expr::real(limit(&axis_limits[axis_index]))
            - Expr::real(derivative) * Expr::symbol(candidate.into(), symbol_name),
    ));
}

/// Builds the active nonnegative residual for one affine projection onto a dense axis.
fn projection_constraint(
    name: &'static str,
    axis_limit: Real,
    derivative: Real,
    candidate: hypersolve::VariableId,
    symbol_name: &'static str,
) -> Constraint {
    Constraint {
        name: name.to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: Expr::real(axis_limit)
            - Expr::real(derivative) * Expr::symbol(candidate.into(), symbol_name),
        weight: Real::one(),
        active: true,
    }
}

/// Analyzes the constraints and evaluates the candidate using the default bounded solver replay.
fn certify_problem(problem: Problem) -> CandidateCertificationReport {
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    certify_candidate(&analysis, &context)
}
