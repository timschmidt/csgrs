//! Device stamps, exact transient companion equations and mixed-signal sessions.
//!
//! Linear solves replay the discrete equations. Their exact arithmetic does
//! not eliminate integration error. Adaptive runs compare full and half
//! steps. Diode runs check the true law at the proposed point within explicit
//! tolerances. Callers must inspect run status before using a final sample.

use crate::predicate::RealPredicateExt as _;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};

use hyperreal::{Real, RealSign};

#[cfg(feature = "behavior-async")]
use crate::AsyncBehaviorRuntime;
use crate::{
    BehaviorError, BehaviorRuntime, BranchId, Circuit, CircuitCertificationReport, CircuitEvent,
    CircuitEventAgenda, CircuitEventAgendaError, CircuitEventCounters, CircuitEventId,
    CircuitEventKind, CircuitEventLifecycleRecord, CircuitEventReplayReport, CircuitEventTarget,
    CircuitInstance, CircuitSimulationFingerprint, ComponentId, DeviceModel, DeviceModelKind,
    DiodeNewtonPolicy, DiodeNewtonSolveError, DiodeNewtonSolveReport, DiodeNewtonStatus,
    ExactBreakpointError, ExactBreakpointProvider, ExactBreakpointSchedule, LinearMnaSystem,
    LinearSolveReport, LinearStamp, LogicValue, MnaUnknown, NetId, SourceWaveform, SwitchState,
    TransientPolicy, earliest_exact_breakpoint_after, solve_shockley_diode_newton,
};

/// Device instance that could not be lowered into the requested linear model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DeviceLoweringIssue {
    /// Circuit/model structural validation must be fixed first.
    InvalidCircuit,
    /// A primitive requires more connected pins than the instance supplies.
    MissingPins {
        /// Instance component whose ordered bindings were incomplete.
        component: ComponentId,
        /// Two terminals for passive and independent devices, four for a VCCS.
        required: usize,
    },
    /// A required exact parameter was absent.
    MissingParameter {
        /// Instance component without a matching value.
        component: ComponentId,
        /// Required parameter name or accepted alternatives.
        parameter: String,
    },
    /// A passive device requires a positive coefficient whose sign could
    /// not be decided under the strict circuit policy.
    IndeterminateParameter {
        /// Component that cannot yet be stamped.
        component: ComponentId,
        /// Resistor, capacitor or inductor parameter selected for this stamp.
        parameter: String,
    },
    /// Resistance was proved nonpositive.
    InvalidResistance(
        /// Resistor whose supplied value is zero or negative.
        ComponentId,
    ),
    /// Computing conductance from a positive resistance failed.
    ResistanceReciprocal {
        /// Component omitted from the generated conductance stamps.
        component: ComponentId,
        /// Cause returned by the exact scalar division.
        error: hyperreal::Problem,
    },
    /// The model family is not linearized by this path.
    UnsupportedModel(
        /// Component omitted from the generated stamp list.
        ComponentId,
    ),
    /// Original component-only diagnostic retained for migration.
    #[deprecated(
        since = "0.3.0",
        note = "use Waveform for the component and evaluation cause"
    )]
    SourceEvaluation(
        /// Independent source with no admitted waveform value at this time.
        ComponentId,
    ),
    /// Evaluation failed after structural admission. No scalar fallback was used.
    Waveform {
        /// Independent source being sampled.
        component: ComponentId,
        /// Original timing or scalar failure.
        error: SourceWaveformEvaluationError,
    },
    /// At least one admission predicate remained undecided. The report
    /// retains all other structural issues from the same validation pass.
    UnresolvedCircuit(
        /// Full report, including the affected rail or stimulus.
        crate::CircuitValidationReport,
    ),
}

/// Replayable lowering result before matrix assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearDeviceLoweringReport {
    /// Exact stamps generated in circuit instance order.
    pub stamps: Vec<LinearStamp>,
    /// Instances that did not produce a complete linear representation.
    pub issues: Vec<DeviceLoweringIssue>,
    /// Explicit modeling decisions such as DC-open capacitors.
    pub notes: Vec<String>,
    /// Evaluated time-dependent independent-source values by component.
    pub source_values: BTreeMap<ComponentId, Real>,
}

impl LinearDeviceLoweringReport {
    /// True when every instance was either lowered or explicitly modeled by a complete DC rule.
    pub fn is_complete(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Failure to construct an executable linear MNA system from device models.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DeviceLoweringError {
    /// One or more instances could not be represented.
    Incomplete(
        /// Lowering issues collected before assembly stopped.
        Vec<DeviceLoweringIssue>,
    ),
    /// Generated stamps could not be assembled.
    Assembly(
        /// Original stamp or unknown validation failure.
        crate::CircuitError,
    ),
}

impl Display for DeviceLoweringError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Incomplete(issues) => write!(
                formatter,
                "{} device instance(s) could not be lowered",
                issues.len()
            ),
            Self::Assembly(error) => write!(formatter, "linear MNA assembly failed: {error}"),
        }
    }
}

impl std::error::Error for DeviceLoweringError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Assembly(error) => Some(error),
            _ => None,
        }
    }
}

/// Failure to evaluate a retained exact source waveform.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SourceWaveformEvaluationError {
    /// A piecewise-linear waveform contained no points.
    Empty,
    /// Piecewise-linear point times were not exactly and strictly increasing.
    NonIncreasingTimes,
    /// A timing parameter, knot order or query relative to a transition was undecided.
    IndeterminateTime,
    /// Original unqualified arithmetic failure retained for migration.
    #[deprecated(
        since = "0.3.0",
        note = "use Scalar for the underlying Hyperreal problem"
    )]
    Arithmetic,
    /// A checked scalar operation failed, including certification of the
    /// pulse cycle index. Floor exhaustion describes its decision schedule.
    /// A stopped pulse timing query carries [`hyperreal::Problem::Cancelled`].
    Scalar(
        /// Original cause, also available through the error source chain.
        hyperreal::Problem,
    ),
    /// A pulse train's exact timing contract is invalid.
    InvalidPulseTiming,
    /// A sine source's frequency, delay, or damping is invalid.
    InvalidSineTiming,
    /// An exponential source's delays or time constants are invalid.
    InvalidExponentialTiming,
}

impl Display for SourceWaveformEvaluationError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Empty => formatter.write_str("piecewise-linear source waveform is empty"),
            Self::NonIncreasingTimes => formatter
                .write_str("piecewise-linear source times must be exactly and strictly increasing"),
            Self::IndeterminateTime => {
                formatter.write_str("source waveform time ordering is indeterminate")
            }
            #[expect(deprecated, reason = "display the legacy error during its migration release")]
            Self::Arithmetic => formatter.write_str("exact source waveform interpolation failed"),
            Self::Scalar(error)=>write!(formatter,"source waveform arithmetic failed: {error}"),
            Self::InvalidPulseTiming => formatter.write_str(
                "pulse timing must be nonnegative, fit within a strictly positive period, and be exactly ordered",
            ),
            Self::InvalidSineTiming => formatter.write_str(
                "sine frequency, delay, and damping must be nonnegative and exactly classified",
            ),
            Self::InvalidExponentialTiming => formatter.write_str(
                "exponential delays must be nonnegative and ordered, with positive exact time constants",
            ),
        }
    }
}

impl std::error::Error for SourceWaveformEvaluationError {
    /// Keep scalar evaluation errors available for downcasting.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(cause) => Some(cause),
            _ => None,
        }
    }
}

impl SourceWaveform {
    /// Check the authored domain before structural admission, sampling or
    /// breakpoint lookup. Stop at the first violated or undecided condition.
    /// Neither amplitude nor the absolute time of a step is restricted.
    pub(crate) fn validate_timing(&self) -> Result<(), SourceWaveformEvaluationError> {
        use SourceWaveformEvaluationError as Error;
        let sign = |value: &Real| value.predicate_sign().ok_or(Error::IndeterminateTime);
        match self {
            Self::Constant(_) | Self::Step { .. } => {}
            Self::PiecewiseLinear { points } => {
                if points.is_empty() {
                    return Err(Error::Empty);
                }
                for pair in points.windows(2) {
                    if !pair[0]
                        .time
                        .predicate_lt(&pair[1].time)
                        .ok_or(Error::IndeterminateTime)?
                    {
                        return Err(Error::NonIncreasingTimes);
                    }
                }
            }
            Self::Pulse {
                delay,
                rise_time,
                high_time,
                fall_time,
                period,
                ..
            } => {
                let active_time = rise_time.clone() + high_time.clone() + fall_time.clone();
                if sign(delay)? == RealSign::Negative
                    || sign(rise_time)? == RealSign::Negative
                    || sign(high_time)? == RealSign::Negative
                    || sign(fall_time)? == RealSign::Negative
                    || sign(period)? != RealSign::Positive
                    || active_time
                        .predicate_cmp(period)
                        .ok_or(Error::IndeterminateTime)?
                        == Ordering::Greater
                {
                    return Err(Error::InvalidPulseTiming);
                }
            }
            Self::Sine {
                frequency,
                delay,
                damping,
                ..
            } => {
                if sign(frequency)? == RealSign::Negative
                    || sign(delay)? == RealSign::Negative
                    || sign(damping)? == RealSign::Negative
                {
                    return Err(Error::InvalidSineTiming);
                }
            }
            Self::Exponential {
                rise_delay,
                rise_time_constant,
                fall_delay,
                fall_time_constant,
                ..
            } => {
                if sign(rise_delay)? == RealSign::Negative
                    || sign(rise_time_constant)? != RealSign::Positive
                    || rise_delay
                        .predicate_cmp(fall_delay)
                        .ok_or(Error::IndeterminateTime)?
                        == Ordering::Greater
                    || sign(fall_time_constant)? != RealSign::Positive
                {
                    return Err(Error::InvalidExponentialTiming);
                }
            }
        }
        Ok(())
    }

    /// Admit timing once for either public query. Pulse arithmetic can
    /// simplify the cycle index to a rational or keep just one signal on
    /// a derived graph. Poll the original clocks around the entire query,
    /// including candidate comparisons and interpolation. A held stop
    /// also takes precedence over a failure inside the query.
    fn query_at<T>(
        &self,
        time: &Real,
        query: impl FnOnce(&Self, &Real) -> Result<T, SourceWaveformEvaluationError>,
    ) -> Result<T, SourceWaveformEvaluationError> {
        self.validate_timing()?;
        let Self::Pulse {
            delay,
            rise_time,
            high_time,
            fall_time,
            period,
            ..
        } = self
        else {
            return query(self, time);
        };
        let check = || {
            for clock in [time, delay, rise_time, high_time, fall_time, period] {
                if let Some(signal) = clock.abort_signal()
                    && clock.exact_rational_ref().is_none()
                    && signal.load(std::sync::atomic::Ordering::Relaxed)
                {
                    return Err(SourceWaveformEvaluationError::Scalar(
                        hyperreal::Problem::Cancelled,
                    ));
                }
            }
            Ok(())
        };
        check()?;
        let result = query(self, time);
        check()?;
        result
    }

    /// Evaluate with strict time comparisons. Steps take their new value at
    /// the edge. Piecewise-linear endpoints hold outside the knot range.
    /// Pulse phases use a certified floor. Before the sine delay the phase
    /// stays at its authored angle and damping has yet to start. Reject bad
    /// timing, unresolved ordering and failed arithmetic.
    ///
    /// After timing validation, a pulse checks the query time, delay, three
    /// durations and period before and after evaluation. A stop observed on
    /// any of these outside rational storage returns
    /// [`SourceWaveformEvaluationError::Scalar`] with [`hyperreal::Problem::Cancelled`],
    /// even when the cycle index simplifies exactly. Hold the flag until
    /// return and clear it before retrying. A brief stop request between
    /// checks can go unseen. These checks do not interrupt every nested operation.
    ///
    /// Exponential ramps retain the small difference from one using
    /// [`Real::expm1`] for rational elapsed fractions below one time constant.
    /// A sum of two ramps can still require refinement to determine its sign.
    pub fn value_at(&self, time: &Real) -> Result<Real, SourceWaveformEvaluationError> {
        self.query_at(time, Self::sample)
    }

    /// Sample after timing admission. Use half-open pulse phases so a
    /// zero-duration ramp needs no division and a new cycle owns its start.
    fn sample(&self, time: &Real) -> Result<Real, SourceWaveformEvaluationError> {
        match self {
            Self::Constant(value) => Ok(value.clone()),
            Self::Step {
                initial,
                final_value,
                at,
            } => match time.predicate_cmp(at) {
                Some(Ordering::Less) => Ok(initial.clone()),
                Some(Ordering::Equal | Ordering::Greater) => Ok(final_value.clone()),
                None => Err(SourceWaveformEvaluationError::IndeterminateTime),
            },
            Self::PiecewiseLinear { points } => {
                let first = &points[0]; // Timing admission requires a nonempty series.
                match time.predicate_cmp(&first.time) {
                    Some(Ordering::Less | Ordering::Equal) => return Ok(first.value.clone()),
                    Some(Ordering::Greater) => {}
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
                for pair in points.windows(2) {
                    let end = &pair[1];
                    match time.predicate_cmp(&end.time) {
                        Some(Ordering::Less) => {
                            let elapsed = time.clone() - pair[0].time.clone();
                            let duration = end.time.clone() - pair[0].time.clone();
                            let fraction = (elapsed / duration)
                                .map_err(SourceWaveformEvaluationError::Scalar)?;
                            return Ok(pair[0].value.clone()
                                + (end.value.clone() - pair[0].value.clone()) * fraction);
                        }
                        Some(Ordering::Equal) => return Ok(end.value.clone()),
                        Some(Ordering::Greater) => {}
                        None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                    }
                }
                Ok(points
                    .last()
                    .expect("nonempty waveform checked above")
                    .value
                    .clone())
            }
            Self::Pulse {
                low_value,
                high_value,
                delay,
                rise_time,
                high_time,
                fall_time,
                period,
            } => {
                let Some((_, phase)) = pulse_cycle_position(time, delay, period)? else {
                    return Ok(low_value.clone());
                };
                let rise_end = rise_time.clone();
                match phase.predicate_cmp(&rise_end) {
                    Some(Ordering::Less) => {
                        let fraction = (phase / rise_time.clone())
                            .map_err(SourceWaveformEvaluationError::Scalar)?;
                        return Ok(
                            low_value.clone() + (high_value.clone() - low_value.clone()) * fraction
                        );
                    }
                    Some(Ordering::Equal | Ordering::Greater) => {}
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
                let high_end = rise_end + high_time.clone();
                match phase.predicate_cmp(&high_end) {
                    Some(Ordering::Less) => return Ok(high_value.clone()),
                    Some(Ordering::Equal | Ordering::Greater) => {}
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
                let fall_end = high_end.clone() + fall_time.clone();
                match phase.predicate_cmp(&fall_end) {
                    Some(Ordering::Less) => {
                        let elapsed = phase - high_end;
                        let fraction = (elapsed / fall_time.clone())
                            .map_err(SourceWaveformEvaluationError::Scalar)?;
                        Ok(
                            high_value.clone()
                                + (low_value.clone() - high_value.clone()) * fraction,
                        )
                    }
                    Some(Ordering::Equal | Ordering::Greater) => Ok(low_value.clone()),
                    None => Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
            }
            Self::Sine {
                offset,
                amplitude,
                frequency,
                delay,
                damping,
                phase_degrees,
            } => {
                let elapsed = match time.predicate_cmp(delay) {
                    Some(Ordering::Less) => Real::zero(),
                    Some(Ordering::Equal | Ordering::Greater) => time.clone() - delay.clone(),
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                };
                let phase = (phase_degrees.clone() / Real::from(180))
                    .map_err(SourceWaveformEvaluationError::Scalar)?;
                let angle = Real::from(2) * frequency.clone() * elapsed.clone() + phase;
                let envelope = (-damping.clone() * elapsed)
                    .exp()
                    .map_err(SourceWaveformEvaluationError::Scalar)?;
                Ok(offset.clone() + amplitude.clone() * envelope * angle.sin_pi())
            }
            Self::Exponential {
                initial,
                pulsed,
                rise_delay,
                rise_time_constant,
                fall_delay,
                fall_time_constant,
            } => {
                match time.predicate_cmp(rise_delay) {
                    Some(Ordering::Less) => return Ok(initial.clone()),
                    Some(Ordering::Equal | Ordering::Greater) => {}
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
                let excursion = pulsed.clone() - initial.clone();
                let rise_elapsed = time.clone() - rise_delay.clone();
                let mut value = initial.clone()
                    + excursion.clone()
                        * exponential_transition(&rise_elapsed, rise_time_constant)?;
                match time.predicate_cmp(fall_delay) {
                    Some(Ordering::Less) => {}
                    Some(Ordering::Equal | Ordering::Greater) => {
                        let fall_elapsed = time.clone() - fall_delay.clone();
                        value -=
                            excursion * exponential_transition(&fall_elapsed, fall_time_constant)?;
                    }
                    None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                }
                Ok(value)
            }
        }
    }

    /// Returns the first retained waveform breakpoint strictly after `time`.
    ///
    /// Include steps, PWL knots, every pulse phase boundary, the sine
    /// delay and both exponential onsets. Constants have no breakpoint.
    /// Transient runners use this to avoid stepping across authored source
    /// events even when the caller proposes a larger timestep.
    /// Pulse timing signals follow [`Self::value_at`]. Cancellation is a
    /// scalar failure and cannot establish that no later breakpoint exists.
    pub fn next_breakpoint_after(
        &self,
        time: &Real,
    ) -> Result<Option<Real>, SourceWaveformEvaluationError> {
        self.query_at(time, Self::next_transition)
    }

    /// Search admitted event times in order. Skip coincident pulse
    /// boundaries at the query time and advance to the next cycle if needed.
    fn next_transition(&self, time: &Real) -> Result<Option<Real>, SourceWaveformEvaluationError> {
        match self {
            Self::Constant(_) => Ok(None),
            Self::Step { at, .. } => match time.predicate_cmp(at) {
                Some(Ordering::Less) => Ok(Some(at.clone())),
                Some(Ordering::Equal | Ordering::Greater) => Ok(None),
                None => Err(SourceWaveformEvaluationError::IndeterminateTime),
            },
            Self::PiecewiseLinear { points } => {
                for point in points {
                    match time.predicate_cmp(&point.time) {
                        Some(Ordering::Less) => return Ok(Some(point.time.clone())),
                        Some(Ordering::Equal | Ordering::Greater) => {}
                        None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                    }
                }
                Ok(None)
            }
            Self::Pulse {
                delay,
                rise_time,
                high_time,
                fall_time,
                period,
                ..
            } => {
                let Some((cycle_start, _)) = pulse_cycle_position(time, delay, period)? else {
                    return Ok(Some(delay.clone()));
                };
                let offsets = [
                    Real::zero(),
                    rise_time.clone(),
                    rise_time.clone() + high_time.clone(),
                    rise_time.clone() + high_time.clone() + fall_time.clone(),
                ];
                for offset in offsets {
                    let candidate = cycle_start.clone() + offset;
                    match time.predicate_cmp(&candidate) {
                        Some(Ordering::Less) => return Ok(Some(candidate)),
                        Some(Ordering::Equal | Ordering::Greater) => {}
                        None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                    }
                }
                Ok(Some(cycle_start + period.clone()))
            }
            Self::Sine { delay, .. } => match time.predicate_cmp(delay) {
                Some(Ordering::Less) => Ok(Some(delay.clone())),
                Some(Ordering::Equal | Ordering::Greater) => Ok(None),
                None => Err(SourceWaveformEvaluationError::IndeterminateTime),
            },
            Self::Exponential {
                rise_delay,
                fall_delay,
                ..
            } => {
                for breakpoint in [rise_delay, fall_delay] {
                    match time.predicate_cmp(breakpoint) {
                        Some(Ordering::Less) => return Ok(Some(breakpoint.clone())),
                        Some(Ordering::Equal | Ordering::Greater) => {}
                        None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
                    }
                }
                Ok(None)
            }
        }
    }
}

/// Before the delay return no phase. Otherwise use a certified cycle index
/// to recover the start and nonnegative phase without enumerating periods.
fn pulse_cycle_position(
    time: &Real,
    delay: &Real,
    period: &Real,
) -> Result<Option<(Real, Real)>, SourceWaveformEvaluationError> {
    match time.predicate_cmp(delay) {
        Some(Ordering::Less) => return Ok(None),
        Some(Ordering::Equal | Ordering::Greater) => {}
        None => return Err(SourceWaveformEvaluationError::IndeterminateTime),
    }
    let elapsed = time.clone() - delay.clone();
    let cycles = (elapsed.clone() / period.clone())
        .map_err(SourceWaveformEvaluationError::Scalar)?
        .floor_certified()
        .map_err(SourceWaveformEvaluationError::Scalar)?;
    let cycle_start = delay.clone() + period.clone() * Real::integer(cycles);
    let phase = time.clone() - cycle_start.clone();
    Ok(Some((cycle_start, phase)))
}

/// Evaluate one normalized rise as `1 - exp(-elapsed / time_constant)`
/// after timing admission. Relay division and exponential failures.
/// For an exact rational fraction below one time constant, preserve the
/// residual and its sign with expm1. From one time constant onward the
/// rise is at least 1 - 1/e. Keep the ordinary exponential there and for
/// symbolic inputs so rational multiples of logarithms can reduce exactly.
fn exponential_transition(
    elapsed: &Real,
    time_constant: &Real,
) -> Result<Real, SourceWaveformEvaluationError> {
    let exponent = (-elapsed.clone() / time_constant.clone())
        .map_err(SourceWaveformEvaluationError::Scalar)?;
    if let Some(ratio) = exponent.exact_rational_ref() {
        let (_, numerator, denominator) = ratio.ratio_parts();
        if numerator < denominator {
            return Ok(-exponent.expm1());
        }
    }
    let decay = exponent
        .exp()
        .map_err(SourceWaveformEvaluationError::Scalar)?;
    Ok(Real::one() - decay)
}

/// Exact capacitor/inductor state retained between transient steps.
#[derive(Clone, Debug, PartialEq)]
pub struct ReactiveState {
    /// Voltage from the model's first pin to its second pin.
    pub voltage: Real,
    /// Current flowing from the model's first pin to its second pin.
    pub current: Real,
}

impl Default for ReactiveState {
    /// Initialize both voltage and current to exact zero.
    fn default() -> Self {
        Self {
            voltage: Real::zero(),
            current: Real::zero(),
        }
    }
}

/// Component-addressed reactive history supplied to a transient step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TransientHistory {
    /// Capacitor and inductor state by stable component identity.
    pub reactive: BTreeMap<ComponentId, ReactiveState>,
}

/// One solved and exactly replayed transient companion step.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientStepReport {
    /// Exact time at which independent sources were evaluated.
    pub time: Real,
    /// Positive width used for this companion solve.
    pub timestep: Real,
    /// Complete generated stamp set for this step.
    pub stamps: Vec<LinearStamp>,
    /// Stable ordering corresponding to the solution candidate.
    pub unknowns: Vec<MnaUnknown>,
    /// Exact linear solution and residual replay.
    pub solution: LinearSolveReport,
    /// State to pass to the next step.
    pub next_history: TransientHistory,
    /// Evaluated time-dependent independent-source values by component.
    pub source_values: BTreeMap<ComponentId, Real>,
}

/// One converged mixed linear/reactive/diode transient endpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeTransientStepReport {
    /// Exact time at which independent sources were evaluated.
    pub time: Real,
    /// Positive width used for this companion solve.
    pub timestep: Real,
    /// Linear and reactive companion stamps supplied to Newton.
    pub linear_stamps: Vec<LinearStamp>,
    /// Bounded Newton proposal and true-law replay evidence.
    pub nonlinear: DiodeNewtonSolveReport,
    /// State to pass to the next reactive companion step.
    pub next_history: TransientHistory,
    /// Evaluated time-dependent independent-source values by component.
    pub source_values: BTreeMap<ComponentId, Real>,
}

/// Failure to form or converge one mixed diode transient endpoint.
#[derive(Clone, Debug, PartialEq)]
pub enum DiodeTransientStepError {
    /// Circuit graph validation failed.
    InvalidCircuit,
    /// A strictly positive timestep is required.
    InvalidTimestep,
    /// The strict sign check could not classify the step width.
    IndeterminateTimestep,
    /// The circuit selected a non-executable transient policy.
    UnsupportedPolicy(
        /// Authored policy outside trapezoidal and first-order backward Euler.
        TransientPolicy,
    ),
    /// Primitive linear model lowering was incomplete.
    Incomplete(
        /// Lowering issues collected before assembly stopped.
        Vec<DeviceLoweringIssue>,
    ),
    /// Reactive companion construction failed.
    Reactive(
        /// Original companion construction failure.
        TransientStepError,
    ),
    /// Diode extraction, proposal construction, or exact replay failed.
    Nonlinear(
        /// Underlying device or Newton failure.
        DiodeNewtonSolveError,
    ),
    /// The converged candidate omitted an expected non-ground node.
    MissingVoltage(
        /// Net whose potential is required by a reactive companion.
        NetId,
    ),
    /// Newton reached its explicit iteration bound without convergence.
    IterationLimit(
        /// Partial iteration and replay history, without an accepted endpoint.
        Box<DiodeNewtonSolveReport>,
    ),
}

impl Display for DiodeTransientStepError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidCircuit => formatter.write_str("invalid mixed diode transient circuit"),
            Self::IndeterminateTimestep => {
                formatter.write_str("transient timestep sign is indeterminate")
            }
            Self::InvalidTimestep => {
                formatter.write_str("mixed diode transient timestep must be positive")
            }
            Self::UnsupportedPolicy(policy) => {
                write!(formatter, "unsupported mixed transient policy {policy:?}")
            }
            Self::Incomplete(issues) => write!(
                formatter,
                "{} linear device(s) could not be lowered beside diodes",
                issues.len()
            ),
            Self::Reactive(error) => write!(formatter, "reactive companion failed: {error}"),
            Self::Nonlinear(error) => write!(formatter, "diode Newton failed: {error}"),
            Self::MissingVoltage(net) => write!(
                formatter,
                "diode solution omits voltage for {}",
                net.as_str()
            ),
            Self::IterationLimit(report) => write!(
                formatter,
                "diode Newton reached {} iterations without convergence",
                report.iterations.len()
            ),
        }
    }
}

impl std::error::Error for DiodeTransientStepError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Reactive(error) => Some(error),
            Self::Nonlinear(error) => Some(error),
            _ => None,
        }
    }
}

/// Failure to form or certify a transient companion step.
#[derive(Clone, Debug, PartialEq)]
pub enum TransientStepError {
    /// Circuit graph validation failed.
    InvalidCircuit,
    /// A strictly positive timestep is required.
    InvalidTimestep,
    /// The strict sign check could not classify the step width.
    IndeterminateTimestep,
    /// The circuit selected a non-executable transient policy.
    UnsupportedPolicy(
        /// Authored policy outside trapezoidal and first-order backward Euler.
        TransientPolicy,
    ),
    /// Primitive model lowering was incomplete.
    Incomplete(
        /// Lowering issues collected before assembly stopped.
        Vec<DeviceLoweringIssue>,
    ),
    /// A reactive value was absent or proved nonpositive.
    InvalidReactiveParameter {
        /// Capacitor or inductor that could not supply a positive coefficient.
        component: ComponentId,
        /// Capacitance or inductance key used for lookup.
        parameter: String,
    },
    /// Exact companion arithmetic could not be completed.
    Arithmetic,
    /// Generated MNA assembly or solve failed.
    Solve(
        /// Original construction, solve or work denial diagnostic.
        crate::CircuitError,
    ),
}

impl Display for TransientStepError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidCircuit => formatter.write_str("cannot step an invalid circuit"),
            Self::IndeterminateTimestep => {
                formatter.write_str("transient timestep sign is indeterminate")
            }
            Self::InvalidTimestep => formatter.write_str("transient timestep must be positive"),
            Self::UnsupportedPolicy(policy) => {
                write!(
                    formatter,
                    "unsupported executable transient policy: {policy:?}"
                )
            }
            Self::Incomplete(issues) => write!(
                formatter,
                "{} issue(s) prevented transient device lowering",
                issues.len()
            ),
            Self::InvalidReactiveParameter {
                component,
                parameter,
            } => write!(
                formatter,
                "component {} has invalid reactive parameter {parameter}",
                component.as_str()
            ),
            Self::Arithmetic => formatter.write_str("exact transient companion arithmetic failed"),
            Self::Solve(error) => write!(formatter, "transient MNA solve failed: {error}"),
        }
    }
}

impl std::error::Error for TransientStepError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Solve(error) => Some(error),
            _ => None,
        }
    }
}

/// Run-level timestep strategy over the exact companion-step kernel.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum TransientAdaptation {
    /// Reuse the authored timestep after each accepted step, including
    /// steps clipped by a breakpoint, session target or final time.
    Fixed,
    /// Compare one full step against two half steps and retain the refined state.
    StepDoubling {
        /// Strictly positive absolute tolerance for every compared state value.
        absolute_tolerance: Real,
        /// Nonnegative tolerance proportional to the larger compared magnitude.
        relative_tolerance: Real,
        /// Factor in `(0, 1)` applied after a rejected attempt.
        shrink_factor: Real,
        /// Factor greater than one applied when the exact error ratio is at most one quarter.
        growth_factor: Real,
    },
}

/// Bounded exact transient time-series policy.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct TransientRunPolicy {
    /// Exact first simulation time.
    pub start_time: Real,
    /// Exact terminal simulation time.
    pub stop_time: Real,
    /// First proposed timestep.
    pub initial_timestep: Real,
    /// Floor on adaptive proposals. A breakpoint, session target or final
    /// time can clip a step below this floor. Rejection cannot refine below it.
    pub minimum_timestep: Real,
    /// Largest proposed timestep.
    pub maximum_timestep: Real,
    /// Maximum accepted output samples.
    pub maximum_accepted_steps: usize,
    /// Maximum rejected adaptive attempts.
    pub maximum_rejected_steps: usize,
    /// Fixed or exact step-doubling control.
    pub adaptation: TransientAdaptation,
}

impl Default for TransientRunPolicy {
    /// Double or halve steps over [0, 1], starting at 1/100. Limit output
    /// to 100,000 samples and refinement to 10,000 rejections. Absolute
    /// and relative tolerances are 1/1,000,000 and 1/100 respectively.
    fn default() -> Self {
        let hundred = Real::from(100);
        let million = Real::from(1_000_000);
        Self {
            start_time: Real::zero(),
            stop_time: Real::one(),
            initial_timestep: (Real::one() / hundred.clone())
                .expect("default timestep divisor is nonzero"),
            minimum_timestep: (Real::one() / million.clone())
                .expect("default minimum timestep divisor is nonzero"),
            maximum_timestep: (Real::one() / Real::from(10))
                .expect("default maximum timestep divisor is nonzero"),
            maximum_accepted_steps: 100_000,
            maximum_rejected_steps: 10_000,
            adaptation: TransientAdaptation::StepDoubling {
                absolute_tolerance: (Real::one() / million)
                    .expect("default absolute-tolerance divisor is nonzero"),
                relative_tolerance: (Real::one() / hundred)
                    .expect("default relative-tolerance divisor is nonzero"),
                shrink_factor: (Real::one() / Real::from(2))
                    .expect("default shrink-factor divisor is nonzero"),
                growth_factor: Real::from(2),
            },
        }
    }
}

impl TransientRunPolicy {
    /// Require strictly increasing times, positive ordered step sizes and
    /// nonzero count limits. Also check tolerances and factors for adaptive
    /// runs. Validation requires strict proofs of the selected inequalities.
    pub fn validate(&self) -> Result<(), TransientRunError> {
        match run_policy_is_valid(self) {
            Some(true) => Ok(()),
            Some(false) => Err(TransientRunError::InvalidPolicy),
            None => Err(TransientRunError::IndeterminatePolicy),
        }
    }
}

/// Outcome of one attempted run-level timestep.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransientStepDecisionKind {
    /// The proposal became an output sample.
    Accepted,
    /// Step-doubling error exceeded the authored tolerance.
    Rejected,
}

/// Audited decision for one fixed or adaptive timestep attempt.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientStepDecision {
    /// Zero-based attempt index.
    pub attempt: usize,
    /// Exact time before the attempt.
    pub start_time: Real,
    /// Exact total attempted timestep.
    pub timestep: Real,
    /// Acceptance decision.
    pub kind: TransientStepDecisionKind,
    /// Maximum exact `absolute_error / authored_tolerance`; absent for fixed stepping.
    pub maximum_error_ratio: Option<Real>,
}

/// One accepted transient endpoint with stable unknown and reactive identities.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientSample {
    /// Exact endpoint time.
    pub time: Real,
    /// Exact elapsed time since the preceding accepted endpoint.
    pub timestep: Real,
    /// MNA unknown values after exact residual replay.
    pub unknowns: BTreeMap<MnaUnknown, Real>,
    /// Component-addressed capacitor/inductor state.
    pub reactive: BTreeMap<ComponentId, ReactiveState>,
    /// Evaluated independent-source values at this endpoint.
    pub source_values: BTreeMap<ComponentId, Real>,
}

/// Progress of an incremental session or terminal condition of a bounded run.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransientRunStatus {
    /// The session can still advance or has undelivered events at the stop time.
    /// Batch runs never return this status.
    InProgress,
    /// The requested stop time was reached exactly.
    Complete,
    /// The accepted-step bound stopped the run.
    AcceptedStepLimit,
    /// The rejected-attempt bound stopped adaptive refinement.
    RejectedStepLimit,
    /// Another rejected refinement would cross the minimum timestep.
    MinimumTimestep,
}

/// Complete or bounded partial transient time series and decision audit.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientRunReport {
    /// Run terminal condition.
    pub status: TransientRunStatus,
    /// Initial reactive state supplied by the caller.
    pub initial_history: TransientHistory,
    /// Accepted endpoint samples in increasing exact time order.
    pub samples: Vec<TransientSample>,
    /// Every accepted or rejected attempt.
    pub decisions: Vec<TransientStepDecision>,
    /// State at the final accepted endpoint.
    pub final_history: TransientHistory,
}

impl TransientRunReport {
    /// Return the ordered series over all accepted samples, or `None` if
    /// any lacks this unknown. An empty report gives an empty series.
    pub fn unknown_waveform(&self, unknown: &MnaUnknown) -> Option<Vec<(Real, Real)>> {
        self.samples
            .iter()
            .map(|sample| {
                sample
                    .unknowns
                    .get(unknown)
                    .cloned()
                    .map(|value| (sample.time.clone(), value))
            })
            .collect()
    }

    /// Extracts capacitor/inductor terminal voltage at accepted endpoints.
    pub fn reactive_voltage_waveform(&self, component: &ComponentId) -> Option<Vec<(Real, Real)>> {
        self.reactive_waveform(component, |state| state.voltage.clone())
    }

    /// Extracts capacitor/inductor terminal current at accepted endpoints.
    pub fn reactive_current_waveform(&self, component: &ComponentId) -> Option<Vec<(Real, Real)>> {
        self.reactive_waveform(component, |state| state.current.clone())
    }

    /// Return a series only when every sample contains the retained stimulus.
    /// A scalar parameter alone supplies no waveform entries.
    pub fn source_waveform(&self, component: &ComponentId) -> Option<Vec<(Real, Real)>> {
        self.samples
            .iter()
            .map(|sample| {
                sample
                    .source_values
                    .get(component)
                    .cloned()
                    .map(|value| (sample.time.clone(), value))
            })
            .collect()
    }

    /// Project one component at every sample. Missing history fails the entire series.
    fn reactive_waveform(
        &self,
        component: &ComponentId,
        value: impl Fn(&ReactiveState) -> Real,
    ) -> Option<Vec<(Real, Real)>> {
        self.samples
            .iter()
            .map(|sample| {
                sample
                    .reactive
                    .get(component)
                    .map(|state| (sample.time.clone(), value(state)))
            })
            .collect()
    }
}

/// Execution state of an incremental transient session.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransientSessionStatus {
    /// More analog time or pending events remain.
    Running,
    /// The exact stop time was reached and no event remains due there.
    /// Check the audit separately for failed callbacks and unsupported effects.
    Complete,
    /// A bounded transient policy stopped further progress.
    Bounded(
        /// Count limit or minimum timestep that stopped analog progress.
        TransientRunStatus,
    ),
}

/// Effect of delivering one typed circuit event.
#[derive(Clone, Debug, PartialEq)]
pub enum CircuitEventApplication {
    /// An independent-source waveform was replaced by an exact constant value.
    SourceOverride {
        /// Independent source whose retained waveform changed.
        component: ComponentId,
        /// New constant used by later solves.
        value: Real,
    },
    /// A switch state was retained for a behavioral or future topology adapter.
    SwitchState {
        /// Addressed component, recorded without checking its model.
        component: ComponentId,
        /// Last position reported by the event.
        state: SwitchState,
    },
    /// A digital value was retained at its stable target.
    LogicState {
        /// Destination used as the state table key.
        target: CircuitEventTarget,
        /// Most recent logic level at this destination.
        value: LogicValue,
    },
    /// Event was delivered and retained but has no built-in electrical effect.
    Observed,
    /// Payload and target combination could not be applied.
    Unsupported {
        /// Explanation of the missing component stimulus.
        detail: String,
    },
}

/// Result of one incremental session action.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientSessionStep {
    /// Accepted analog endpoint, absent for an event-only delta action.
    pub sample: Option<TransientSample>,
    /// Events delivered at the resulting exact session time.
    pub events: Vec<CircuitEvent>,
    /// Typed application result corresponding to each delivered event.
    pub applications: Vec<CircuitEventApplication>,
    /// Session status after the action.
    pub status: TransientSessionStatus,
}

/// Failure to create or advance an incremental session.
#[derive(Clone, Debug, PartialEq)]
pub enum TransientSessionError {
    /// Session policy or agenda clock is invalid.
    InvalidPolicy,
    /// Requested stepping limit precedes the current session time or exceeds its stop time.
    InvalidTargetTime,
    /// A required exact session-time comparison remained indeterminate.
    IndeterminateTargetTime,
    /// An adapter advanced or delivered through the agenda outside session stepping.
    AgendaOutOfSync,
    /// Exact transient execution failed.
    Run(
        /// Original analog run rejection.
        TransientRunError,
    ),
    /// Pending event time cannot be compared with session time.
    IndeterminateEventTime,
    /// Exact agenda clock advancement failed.
    Agenda(
        /// Agenda rule that prevented advancement.
        CircuitEventAgendaError,
    ),
    /// A runtime-only behavioral callback failed.
    Behavior(
        /// Callback or scheduling error from the selected runtime.
        BehaviorError,
    ),
    /// The active solver scope denied a session action or delivery.
    WorkDenied(
        /// First resource denial or cooperative cancellation observed by the scope.
        hypersolve::work_budget::BudgetExceeded,
    ),
    /// Same-time callback activity exceeded the explicit delta-cycle bound.
    DeltaCycleLimit,
}

impl Display for TransientSessionError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidPolicy => formatter.write_str("invalid transient session policy"),
            Self::InvalidTargetTime => formatter.write_str("invalid transient session target time"),
            Self::IndeterminateTargetTime => {
                formatter.write_str("transient session time ordering is indeterminate")
            }
            Self::AgendaOutOfSync => formatter
                .write_str("agenda clock or delivery count changed outside transient session"),
            Self::Run(error) => Display::fmt(error, formatter),
            Self::IndeterminateEventTime => {
                formatter.write_str("session event time is indeterminate")
            }
            Self::Agenda(error) => Display::fmt(error, formatter),
            Self::Behavior(error) => Display::fmt(error, formatter),
            Self::WorkDenied(error) => Display::fmt(error, formatter),
            Self::DeltaCycleLimit => formatter.write_str("session same-time delta-cycle limit"),
        }
    }
}

impl std::error::Error for TransientSessionError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            Self::Agenda(error) => Some(error),
            Self::Behavior(error) => Some(error),
            Self::Run(error) => Some(error),
            _ => None,
        }
    }
}

impl From<BehaviorError> for TransientSessionError {
    /// Preserve a failed callback as the session error source.
    fn from(value: BehaviorError) -> Self {
        Self::Behavior(value)
    }
}

impl From<CircuitEventAgendaError> for TransientSessionError {
    /// Preserve an agenda refusal while committing an endpoint.
    fn from(value: CircuitEventAgendaError) -> Self {
        Self::Agenda(value)
    }
}

/// Snapshot of analog steps, agenda replay and effects applied by this session.
/// Handler state, callback internals and externally supplied provenance are
/// outside replay. A public report can be edited and is unauthenticated.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientSessionAuditReport {
    /// Ordinary analog transient evidence.
    pub transient: TransientRunReport,
    /// Full event lifecycle, including cancellation and rescheduling.
    pub event_lifecycle: Vec<CircuitEventLifecycleRecord>,
    /// Aggregate agenda counters, including any earlier agenda history.
    pub event_counters: CircuitEventCounters,
    /// Independent replay of event lifecycle evidence.
    pub event_replay: CircuitEventReplayReport,
    /// Additional retained exact breakpoint schedules used by the session.
    pub breakpoint_schedules: Vec<ExactBreakpointSchedule>,
    /// Deliveries during this session, excluding any earlier agenda history.
    pub delivered_events: Vec<CircuitEvent>,
    /// Built-in application result for each delivered event.
    pub applications: Vec<CircuitEventApplication>,
    /// Last retained logic value at each typed target.
    pub logic_states: BTreeMap<CircuitEventTarget, LogicValue>,
    /// Last retained switch state by component.
    pub switch_states: BTreeMap<ComponentId, SwitchState>,
    /// First rejected callback and the dispatch that triggered it. Later
    /// failures still return to their callers. A selected mailbox event may
    /// predate the delivery that triggered cooperative dispatch.
    pub first_behavior_failure: Option<Box<(CircuitEventId, BehaviorError)>>,
    /// Fingerprint covering analog decisions and retained event evidence.
    pub fingerprint: CircuitSimulationFingerprint,
}

impl TransientSessionAuditReport {
    /// Check completion, application support, callback success and the recorded
    /// replay result. This summary trusts the report fields. It cannot prove
    /// callback logic, analog model fidelity or local truncation error.
    pub fn certification(&self) -> CircuitCertificationReport {
        let unsupported = self
            .applications
            .iter()
            .filter(|application| {
                matches!(application, CircuitEventApplication::Unsupported { .. })
            })
            .count();
        let complete = self.transient.status == TransientRunStatus::Complete
            && self.first_behavior_failure.is_none()
            && unsupported == 0
            && self.event_replay.is_valid();
        CircuitCertificationReport {
            status: if complete {
                "certified".into()
            } else {
                "blocked".into()
            },
            evidence: vec![
                format!("mixed-signal-fingerprint:{}", self.fingerprint.value),
                format!("accepted-analog-steps:{}", self.transient.samples.len()),
                format!("delivered-circuit-events:{}", self.event_counters.delivered),
                format!("event-replay-issues:{}", self.event_replay.issues.len()),
                format!("unsupported-event-applications:{unsupported}"),
                format!("callback-failed:{}", self.first_behavior_failure.is_some()),
            ],
        }
    }
}

/// Incremental linear transient simulation with exact event boundaries.
/// A solve evaluates existing waveforms at the endpoint before delivering
/// any phase there. Updated source values affect subsequent solves. The
/// session retains history without an independent byte or wall-clock limit.
#[derive(Clone, Debug, PartialEq)]
pub struct TransientSession {
    /// Private circuit copy reflecting delivered stimulus changes.
    circuit: Circuit,
    /// Validated bounds shared by all actions.
    policy: TransientRunPolicy,
    /// Authored initial conditions for report construction.
    initial_history: TransientHistory,
    /// Companion states at the last committed endpoint.
    history: TransientHistory,
    /// Time shared by the accepted history and live agenda.
    time: Real,
    /// Proposal before clipping to a target or breakpoint.
    next_timestep: Real,
    /// Pending deliveries and lifecycle evidence, including any pre-session history.
    agenda: CircuitEventAgenda,
    /// Deliveries made before construction are outside this session's applications.
    prior_deliveries: u64,
    /// Additional external time boundaries, queried on each attempted step.
    breakpoint_schedules: Vec<ExactBreakpointSchedule>,
    /// Accepted endpoints in order, excluding event-only actions.
    samples: Vec<TransientSample>,
    /// All committed attempts with session-wide indices.
    decisions: Vec<TransientStepDecision>,
    /// Session deliveries in execution order, including rejected callbacks.
    delivered_events: Vec<CircuitEvent>,
    /// One built-in effect for each delivery.
    applications: Vec<CircuitEventApplication>,
    /// Earliest failed dispatch prevents a later completion from masking it.
    first_behavior_failure: Option<Box<(CircuitEventId, BehaviorError)>>,
    /// Last digital transition per addressed target.
    logic_states: BTreeMap<CircuitEventTarget, LogicValue>,
    /// Recorded switch positions without topology changes.
    switch_states: BTreeMap<ComponentId, SwitchState>,
    /// A canceled final publication needs a fresh poll before completion.
    confirmation_pending: bool,
    /// Analog progress. Pending stop-time deliveries can defer public completion.
    status: TransientSessionStatus,
}

impl TransientSession {
    /// Clone the circuit and validate the policy and start clock. Circuit
    /// validation occurs at the first solve. Already delivered agenda events
    /// count toward lifecycle replay but are not applied again.
    pub fn new(
        circuit: &Circuit,
        policy: TransientRunPolicy,
        initial_history: TransientHistory,
        agenda: CircuitEventAgenda,
    ) -> Result<Self, TransientSessionError> {
        policy.validate().map_err(|error| match error {
            TransientRunError::InvalidPolicy => TransientSessionError::InvalidPolicy,
            other => TransientSessionError::Run(other),
        })?;
        match agenda.time().predicate_cmp(&policy.start_time) {
            Some(Ordering::Equal) => {}
            Some(Ordering::Less | Ordering::Greater) => {
                return Err(TransientSessionError::InvalidPolicy);
            }
            None => return Err(TransientSessionError::IndeterminateTargetTime),
        }
        Ok(Self {
            circuit: circuit.clone(),
            time: policy.start_time.clone(),
            next_timestep: policy.initial_timestep.clone(),
            policy,
            initial_history: initial_history.clone(),
            history: initial_history,
            prior_deliveries: agenda.counters().delivered,
            agenda,
            first_behavior_failure: None,
            confirmation_pending: false,
            breakpoint_schedules: Vec::new(),
            samples: Vec::new(),
            decisions: Vec::new(),
            delivered_events: Vec::new(),
            applications: Vec::new(),
            logic_states: BTreeMap::new(),
            switch_states: BTreeMap::new(),
            status: TransientSessionStatus::Running,
        })
    }

    /// Returns the exact current session time.
    pub fn time(&self) -> &Real {
        &self.time
    }

    /// Schedule, cancel or replace pending events. Leave delivery and clock
    /// advancement to the session. A change in clock or delivery count outside
    /// stepping prevents further progress and invalidates completion.
    pub fn agenda_mut(&mut self) -> &mut CircuitEventAgenda {
        &mut self.agenda
    }

    /// Adds a retained exact breakpoint schedule for an external trace,
    /// topology device, protection device, or coupled-domain adapter.
    pub fn add_breakpoint_schedule(&mut self, schedule: ExactBreakpointSchedule) {
        self.breakpoint_schedules.push(schedule);
    }

    /// Report completion only after draining events at the stop time. Authoring
    /// another such event reopens delivery. Events beyond the stop are retained.
    pub fn status(&self) -> TransientSessionStatus {
        if self.status == TransientSessionStatus::Complete
            && (self.confirmation_pending
                || self.check_agenda().is_err()
                || self.event_due() != Ok(false))
        {
            return TransientSessionStatus::Running;
        }
        self.status
    }

    /// Observe enclosing solver denial without charging a speculative work
    /// unit. An exhausted scope cannot start or publish an action.
    fn check_work() -> Result<(), TransientSessionError> {
        match hypersolve::work_budget::exhaustion() {
            Some(receipt) => Err(TransientSessionError::WorkDenied(receipt)),
            None => Ok(()),
        }
    }

    /// Guard against adapters moving the agenda independently, including a
    /// delivery that left its clock unchanged. Scheduling and cancellation are safe.
    fn check_agenda(&self) -> Result<(), TransientSessionError> {
        if self
            .agenda
            .counters()
            .delivered
            .checked_sub(self.prior_deliveries)
            .and_then(|count| usize::try_from(count).ok())
            != Some(self.delivered_events.len())
        {
            return Err(TransientSessionError::AgendaOutOfSync);
        }
        match self.agenda.time().predicate_cmp(&self.time) {
            Some(Ordering::Equal) => Ok(()),
            Some(_) => Err(TransientSessionError::AgendaOutOfSync),
            None => Err(TransientSessionError::IndeterminateEventTime),
        }
    }

    /// Decide whether the next event belongs to the current delta cycle.
    fn event_due(&self) -> Result<bool, TransientSessionError> {
        let Some(next) = self.agenda.peek() else {
            return Ok(false);
        };
        match next.time.predicate_cmp(&self.time) {
            Some(Ordering::Equal) => Ok(true),
            Some(Ordering::Greater) => Ok(false),
            Some(Ordering::Less) => Err(TransientSessionError::AgendaOutOfSync),
            None => Err(TransientSessionError::IndeterminateEventTime),
        }
    }

    /// Advance by one event-only action or one analog endpoint and its events.
    /// Return an empty step at a policy bound or after completion. Poll the
    /// enclosing solver scope before starting, committing an endpoint, delivering
    /// each event and returning. An interrupted action retains its committed
    /// prefix. No check can roll back user callback effects. If the final poll
    /// fails after all events at the stop, a fresh action confirms completion
    /// without repeating any callback or solve.
    pub fn step(&mut self) -> Result<TransientSessionStep, TransientSessionError> {
        self.step_to_limit(self.policy.stop_time.clone())
    }

    /// Advances one action and dispatches every resulting event to registered
    /// component-scoped callbacks. Causally emitted same-time events are
    /// drained in phase/sequence order within the same bounded delta cycle.
    /// A zero limit refuses the action. At a positive limit the next due
    /// event remains pending for retry. Accepted samples, deliveries, built-in
    /// effects and handler mutations survive errors. A failed callback is
    /// never dispatched again automatically and blocks audit certification.
    pub fn step_with_runtime(
        &mut self,
        runtime: &mut BehaviorRuntime,
        maximum_delta_events: usize,
    ) -> Result<TransientSessionStep, TransientSessionError> {
        self.step_to_limit_with_delivery(
            self.policy.stop_time.clone(),
            maximum_delta_events,
            |event, agenda| runtime.dispatch_if_registered(event, agenda).map(|_| ()),
        )
    }

    /// Advances one action through the optional cooperative asynchronous
    /// behavior adapter. The limit counts deliveries even if no task resumes.
    /// Retry and failure semantics match [`Self::step_with_runtime`].
    #[cfg(feature = "behavior-async")]
    pub fn step_with_async_runtime(
        &mut self,
        runtime: &mut AsyncBehaviorRuntime,
        maximum_delta_events: usize,
    ) -> Result<TransientSessionStep, TransientSessionError> {
        self.step_to_limit_with_delivery(
            self.policy.stop_time.clone(),
            maximum_delta_events,
            |event, agenda| runtime.dispatch(event, agenda).map(|_| ()),
        )
    }

    /// Performs at most `count` incremental actions.
    pub fn steps(
        &mut self,
        count: usize,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        let mut output = Vec::new();
        for _ in 0..count {
            if self.status() != TransientSessionStatus::Running {
                break;
            }
            output.push(self.step()?);
        }
        Ok(output)
    }

    /// Advance through due events and analog endpoints up to an inclusive
    /// target within the remaining interval or an earlier policy bound. An
    /// undecided time comparison is distinct from an out-of-range request.
    pub fn step_until(
        &mut self,
        target: Real,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        self.check_agenda()?;
        for (left, right) in [(&self.time, &target), (&target, &self.policy.stop_time)] {
            match left.predicate_cmp(right) {
                Some(Ordering::Greater) => return Err(TransientSessionError::InvalidTargetTime),
                Some(_) => {}
                None => return Err(TransientSessionError::IndeterminateTargetTime),
            }
        }
        let mut output = Vec::new();
        while self.status() == TransientSessionStatus::Running {
            match self.time.predicate_cmp(&target) {
                Some(Ordering::Equal) if !self.confirmation_pending && !self.event_due()? => break,
                Some(Ordering::Less | Ordering::Equal) => {
                    output.push(self.step_to_limit(target.clone())?)
                }
                Some(Ordering::Greater) => return Err(TransientSessionError::InvalidTargetTime),
                None => return Err(TransientSessionError::IndeterminateTargetTime),
            }
        }
        Ok(output)
    }

    /// Advances by an exact nonnegative duration.
    pub fn step_for(
        &mut self,
        duration: Real,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        let target = self.time.clone() + duration;
        self.step_until(target)
    }

    /// Step while running with queued events or an unconfirmed final poll. Stop
    /// time and policy bounds can leave future events pending.
    pub fn run_until_quiescent(
        &mut self,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        let mut output = Vec::new();
        while (self.confirmation_pending || !self.agenda.pending().is_empty())
            && self.status() == TransientSessionStatus::Running
        {
            output.push(self.step()?);
        }
        Ok(output)
    }

    /// Like [`Self::run_until_quiescent`] with a separate delivery cap per
    /// action. Callback work and storage have no aggregate bound here.
    pub fn run_until_quiescent_with_runtime(
        &mut self,
        runtime: &mut BehaviorRuntime,
        maximum_delta_events_per_step: usize,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        let mut output = Vec::new();
        while (self.confirmation_pending || !self.agenda.pending().is_empty())
            && self.status() == TransientSessionStatus::Running
        {
            output.push(self.step_with_runtime(runtime, maximum_delta_events_per_step)?);
        }
        Ok(output)
    }

    /// Apply the same stopping rules as [`Self::run_until_quiescent`] with
    /// a cooperative task registry and a fresh delivery cap per action.
    #[cfg(feature = "behavior-async")]
    pub fn run_until_quiescent_with_async_runtime(
        &mut self,
        runtime: &mut AsyncBehaviorRuntime,
        maximum_delta_events_per_step: usize,
    ) -> Result<Vec<TransientSessionStep>, TransientSessionError> {
        let mut output = Vec::new();
        while (self.confirmation_pending || !self.agenda.pending().is_empty())
            && self.status() == TransientSessionStatus::Running
        {
            output.push(self.step_with_async_runtime(runtime, maximum_delta_events_per_step)?);
        }
        Ok(output)
    }

    /// Copy accepted samples and decisions. A running session reports
    /// [`TransientRunStatus::InProgress`], even with no sample yet.
    pub fn report(&self) -> TransientRunReport {
        TransientRunReport {
            status: match self.status() {
                TransientSessionStatus::Complete => TransientRunStatus::Complete,
                TransientSessionStatus::Bounded(status) => status,
                TransientSessionStatus::Running => TransientRunStatus::InProgress,
            },
            initial_history: self.initial_history.clone(),
            samples: self.samples.clone(),
            decisions: self.decisions.clone(),
            final_history: self.history.clone(),
        }
    }

    /// Collect analog results and replay the event lifecycle. The diagnostic
    /// fingerprint includes scalar definitions without accelerator state.
    /// It is version-specific and does not authenticate the report.
    pub fn audit_report(&self) -> TransientSessionAuditReport {
        let transient = self.report();
        let agenda_fingerprint = self.agenda.fingerprint();
        let event_replay = self.agenda.verify_lifecycle();
        let mut canonical = format!(
            "transient={transient:-?};agenda={};breakpoints={:-?};events={:-?};applications={:-?};logic={:-?};switches={:-?}",
            agenda_fingerprint.value,
            self.breakpoint_schedules,
            self.delivered_events,
            self.applications,
            self.logic_states,
            self.switch_states,
        );
        if let Some(failure) = &self.first_behavior_failure {
            use std::fmt::Write;
            write!(canonical, ";first-behavior-failure={failure:-?}")
                .expect("writing to a String is infallible");
        }
        TransientSessionAuditReport {
            transient,
            first_behavior_failure: self.first_behavior_failure.clone(),
            event_lifecycle: self.agenda.lifecycle().to_vec(),
            event_counters: self.agenda.counters().clone(),
            event_replay,
            breakpoint_schedules: self.breakpoint_schedules.clone(),
            delivered_events: self.delivered_events.clone(),
            applications: self.applications.clone(),
            logic_states: self.logic_states.clone(),
            switch_states: self.switch_states.clone(),
            fingerprint: CircuitSimulationFingerprint {
                algorithm: "hypercircuit-session-fnv1a64-pair-v2".into(),
                value: crate::event_simulation::stable_fingerprint(canonical.as_bytes()),
            },
        }
    }

    /// Returns every event delivered by the session.
    pub fn delivered_events(&self) -> &[CircuitEvent] {
        &self.delivered_events
    }

    /// Returns every event application result.
    pub fn applications(&self) -> &[CircuitEventApplication] {
        &self.applications
    }

    /// Drain all current deliveries without an external callback.
    fn step_to_limit(
        &mut self,
        limit: Real,
    ) -> Result<TransientSessionStep, TransientSessionError> {
        self.step_to_limit_with_delivery(limit, usize::MAX, |_, _| Ok(()))
    }

    /// Commit at most one analog sample and drain the corresponding delta
    /// cycle. Check the cap before each delivery so the next event can be
    /// retried or canceled. A handler can change which event is next.
    fn step_to_limit_with_delivery(
        &mut self,
        limit: Real,
        event_limit: usize,
        mut dispatch: impl FnMut(&CircuitEvent, &mut CircuitEventAgenda) -> Result<(), BehaviorError>,
    ) -> Result<TransientSessionStep, TransientSessionError> {
        if event_limit == 0 {
            return Err(TransientSessionError::DeltaCycleLimit);
        }
        Self::check_work()?;
        self.check_agenda()?;
        let sample = if self.event_due()? || self.status != TransientSessionStatus::Running {
            None
        } else {
            self.advance_sample(limit)?
        };
        let mut events = Vec::new();
        let mut applications = Vec::new();
        while self.event_due()? {
            if events.len() == event_limit {
                return Err(TransientSessionError::DeltaCycleLimit);
            }
            Self::check_work()?;
            let event = self
                .agenda
                .deliver_next()
                .expect("due event is still at the front");
            let application = self.apply_event(&event);
            self.delivered_events.push(event.clone());
            self.applications.push(application.clone());
            if let Err(error) = dispatch(&event, &mut self.agenda) {
                self.first_behavior_failure
                    .get_or_insert_with(|| Box::new((event.id, error.clone())));
                return Err(error.into());
            }
            events.push(event);
            applications.push(application);
        }
        self.confirmation_pending = self.status == TransientSessionStatus::Complete;
        Self::check_work()?;
        self.confirmation_pending = false;
        Ok(TransientSessionStep {
            sample,
            events,
            applications,
            status: self.status,
        })
    }

    /// Run through one acceptance or a policy bound. Admit the endpoint
    /// to both clocks before publishing decisions, sample and history.
    fn advance_sample(
        &mut self,
        limit: Real,
    ) -> Result<Option<TransientSample>, TransientSessionError> {
        if self.samples.len() >= self.policy.maximum_accepted_steps {
            self.status = TransientSessionStatus::Bounded(TransientRunStatus::AcceptedStepLimit);
            return Ok(None);
        }
        // Every committed acceptance has exactly one sample.
        let rejected = self.decisions.len() - self.samples.len();
        if rejected >= self.policy.maximum_rejected_steps {
            self.status = TransientSessionStatus::Bounded(TransientRunStatus::RejectedStepLimit);
            return Ok(None);
        }

        let mut step_policy = self.policy.clone();
        step_policy.start_time = self.time.clone();
        step_policy.stop_time = limit;
        step_policy.initial_timestep = self.next_timestep.clone();
        step_policy.maximum_accepted_steps = 1;
        step_policy.maximum_rejected_steps = self.policy.maximum_rejected_steps - rejected;
        let mut providers =
            Vec::<&dyn ExactBreakpointProvider>::with_capacity(self.breakpoint_schedules.len() + 1);
        providers.push(&self.agenda);
        providers.extend(
            self.breakpoint_schedules
                .iter()
                .map(|schedule| schedule as &dyn ExactBreakpointProvider),
        );
        let (report, next_timestep) = self
            .circuit
            .run_with_proposal(&step_policy, self.history.clone(), &providers)
            .map_err(TransientSessionError::Run)?;
        let sample = report.samples.into_iter().next();
        if let Some(sample) = &sample {
            let status = match sample.time.predicate_cmp(&self.policy.stop_time) {
                Some(Ordering::Equal) => TransientSessionStatus::Complete,
                Some(Ordering::Less) => TransientSessionStatus::Running,
                Some(Ordering::Greater) => return Err(TransientSessionError::InvalidTargetTime),
                None => return Err(TransientSessionError::IndeterminateTargetTime),
            };
            Self::check_work()?;
            self.agenda.advance_time(sample.time.clone())?;
            self.time = sample.time.clone();
            self.next_timestep = next_timestep;
            self.history = report.final_history;
            self.samples.push(sample.clone());
            self.status = status;
        } else {
            Self::check_work()?;
            self.status = TransientSessionStatus::Bounded(report.status);
        }
        let decision_offset = self.decisions.len();
        self.decisions
            .extend(
                report
                    .decisions
                    .into_iter()
                    .enumerate()
                    .map(|(index, mut decision)| {
                        decision.attempt = decision_offset + index;
                        decision
                    }),
            );
        Ok(sample)
    }

    /// Record digital and switch values and update retained stimuli for later
    /// steps. A missing stimulus is unsupported. Other pairs are observation only.
    fn apply_event(&mut self, event: &CircuitEvent) -> CircuitEventApplication {
        match (&event.target, &event.kind) {
            (
                CircuitEventTarget::Component(component),
                CircuitEventKind::SourceOverride { value },
            ) => {
                let Some(stimulus) = self
                    .circuit
                    .source_stimuli
                    .iter_mut()
                    .find(|stimulus| stimulus.component == *component)
                else {
                    return CircuitEventApplication::Unsupported {
                        detail: format!(
                            "component {} has no retained source stimulus",
                            component.as_str()
                        ),
                    };
                };
                stimulus.waveform = SourceWaveform::Constant(value.clone());
                CircuitEventApplication::SourceOverride {
                    component: component.clone(),
                    value: value.clone(),
                }
            }
            (
                CircuitEventTarget::Component(component),
                CircuitEventKind::SwitchTransition { state },
            ) => {
                self.switch_states.insert(component.clone(), *state);
                CircuitEventApplication::SwitchState {
                    component: component.clone(),
                    state: *state,
                }
            }
            (target, CircuitEventKind::DigitalTransition { value }) => {
                self.logic_states.insert(target.clone(), *value);
                CircuitEventApplication::LogicState {
                    target: target.clone(),
                    value: *value,
                }
            }
            (
                CircuitEventTarget::Component(component),
                CircuitEventKind::TraceSample { value, .. },
            ) => {
                let Some(stimulus) = self
                    .circuit
                    .source_stimuli
                    .iter_mut()
                    .find(|stimulus| stimulus.component == *component)
                else {
                    return CircuitEventApplication::Unsupported {
                        detail: format!(
                            "component {} has no retained source stimulus",
                            component.as_str()
                        ),
                    };
                };
                stimulus.waveform = SourceWaveform::Constant(value.clone());
                CircuitEventApplication::SourceOverride {
                    component: component.clone(),
                    value: value.clone(),
                }
            }
            _ => CircuitEventApplication::Observed,
        }
    }
}

/// Compact convergence evidence for one accepted mixed diode endpoint.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeTransientStepEvidence {
    /// Exact accepted endpoint time.
    pub time: Real,
    /// Newton attempts required at this endpoint.
    pub iterations: usize,
    /// Largest true-law KCL residual.
    pub maximum_kcl_residual: Real,
    /// Largest ideal-source constraint residual.
    pub maximum_branch_residual: Real,
    /// True-law residuals satisfied the exact authored tolerances.
    pub replay_accepted: bool,
    /// Whether the true nonlinear equations happened to replay at exact zero.
    pub exact_zero: bool,
}

/// Fixed-step mixed linear/reactive/diode transient time series.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeTransientRunReport {
    /// Terminal condition.
    pub status: TransientRunStatus,
    /// Initial reactive state supplied by the caller.
    pub initial_history: TransientHistory,
    /// Accepted stable-identity endpoint samples.
    pub samples: Vec<TransientSample>,
    /// Newton and exact-replay evidence for each sample.
    pub nonlinear_steps: Vec<DiodeTransientStepEvidence>,
    /// State at the final accepted endpoint.
    pub final_history: TransientHistory,
}

impl DiodeTransientRunReport {
    /// Return the ordered series over all accepted samples, or `None` if
    /// any lacks this unknown. An empty report gives an empty series.
    pub fn unknown_waveform(&self, unknown: &MnaUnknown) -> Option<Vec<(Real, Real)>> {
        self.samples
            .iter()
            .map(|sample| {
                sample
                    .unknowns
                    .get(unknown)
                    .cloned()
                    .map(|value| (sample.time.clone(), value))
            })
            .collect()
    }
}

/// Run-level failure before a mixed diode report can be accepted.
#[derive(Clone, Debug, PartialEq)]
pub enum DiodeTransientRunError {
    /// Time bounds or fixed-step limits are invalid.
    InvalidPolicy,
    /// A required run-policy inequality could not be decided.
    IndeterminatePolicy,
    /// Step doubling is not yet supported for nonlinear endpoints.
    UnsupportedAdaptation,
    /// One endpoint failed or did not converge.
    Step(
        /// Failed nonlinear endpoint with its convergence evidence when available.
        Box<DiodeTransientStepError>,
    ),
    /// Exact time ordering could not be decided.
    IndeterminateTime,
    /// A retained source could not expose its next exact breakpoint.
    SourceBreakpoint {
        /// Stable source component identity.
        component: ComponentId,
        /// Exact waveform failure.
        error: SourceWaveformEvaluationError,
    },
    /// An external exact-breakpoint provider failed its ordering contract.
    Breakpoint(
        /// Provider label and explanation of the rejected boundary.
        ExactBreakpointError,
    ),
}

impl Display for DiodeTransientRunError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidPolicy => formatter.write_str("invalid mixed diode transient run policy"),
            Self::IndeterminatePolicy => {
                formatter.write_str("mixed diode transient policy ordering is indeterminate")
            }
            Self::UnsupportedAdaptation => {
                formatter.write_str("mixed diode transient run currently requires fixed steps")
            }
            Self::Step(error) => write!(formatter, "mixed diode transient step failed: {error}"),
            Self::IndeterminateTime => {
                formatter.write_str("mixed diode transient time ordering is indeterminate")
            }
            Self::SourceBreakpoint { component, error } => write!(
                formatter,
                "source {} breakpoint evaluation failed: {error}",
                component.as_str()
            ),
            Self::Breakpoint(error) => Display::fmt(error, formatter),
        }
    }
}

impl std::error::Error for DiodeTransientRunError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Step(error) => Some(error.as_ref()),
            Self::Breakpoint(error) => Some(error),
            Self::SourceBreakpoint { error, .. } => Some(error),
            _ => None,
        }
    }
}

/// Structural or executable failure before a bounded report can be returned.
#[derive(Clone, Debug, PartialEq)]
pub enum TransientRunError {
    /// Time bounds, step bounds, adaptation factors, or tolerances were invalid.
    InvalidPolicy,
    /// A required run-policy inequality could not be decided.
    IndeterminatePolicy,
    /// An endpoint, remaining interval or step width could not be ordered.
    IndeterminateTime,
    /// The exact companion-step kernel failed.
    Step(
        /// Rejected companion step, including the solver cause when present.
        TransientStepError,
    ),
    /// Step-doubling candidates did not expose the same stable state identities.
    IncompatibleStepState,
    /// Exact error ordering or ratio arithmetic was indeterminate.
    IndeterminateErrorEstimate,
    /// A retained source could not expose its next exact breakpoint.
    SourceBreakpoint {
        /// Stable source component identity.
        component: ComponentId,
        /// Exact waveform failure.
        error: SourceWaveformEvaluationError,
    },
    /// An external exact-breakpoint provider failed its ordering contract.
    Breakpoint(
        /// Provider label and explanation of the rejected boundary.
        ExactBreakpointError,
    ),
}

impl Display for TransientRunError {
    /// Describe the rejected operation and include any wrapped diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidPolicy => formatter.write_str("invalid transient run policy"),
            Self::IndeterminatePolicy => {
                formatter.write_str("transient policy ordering is indeterminate")
            }
            Self::IndeterminateTime => {
                formatter.write_str("transient time ordering is indeterminate")
            }
            Self::Step(error) => write!(formatter, "transient step failed: {error}"),
            Self::IncompatibleStepState => {
                formatter.write_str("step-doubling states have incompatible identities")
            }
            Self::IndeterminateErrorEstimate => {
                formatter.write_str("exact step-doubling error estimate was indeterminate")
            }
            Self::SourceBreakpoint { component, error } => write!(
                formatter,
                "source {} breakpoint evaluation failed: {error}",
                component.as_str()
            ),
            Self::Breakpoint(error) => Display::fmt(error, formatter),
        }
    }
}

impl std::error::Error for TransientRunError {
    /// Expose the original typed cause when a lower layer returned an error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Step(error) => Some(error),
            Self::Breakpoint(error) => Some(error),
            Self::SourceBreakpoint { error, .. } => Some(error),
            _ => None,
        }
    }
}

/// Linear relation `current = conductance * voltage + history_current`
/// for one reactive device over the proposed timestep.
#[derive(Clone)]
struct ReactiveCompanion {
    /// Stable key for retrieving and replacing this device's state.
    component: ComponentId,
    /// First terminal, absent for ground.
    pos: Option<NetId>,
    /// Second terminal, absent for ground.
    neg: Option<NetId>,
    /// Equivalent conductance for the selected discretization.
    conductance: Real,
    /// Oriented current contribution from the previous state.
    history_current: Real,
}

impl Circuit {
    /// Preserve a failed proof alongside concurrent validation issues. A
    /// wholly decided invalid graph keeps the original structural diagnostic.
    pub(crate) fn validate_for_lowering(&self) -> Result<(), DeviceLoweringIssue> {
        let report = self.validate();
        if report.is_valid() {
            Ok(())
        } else if report.has_unresolved() {
            Err(DeviceLoweringIssue::UnresolvedCircuit(report))
        } else {
            Err(DeviceLoweringIssue::InvalidCircuit)
        }
    }

    /// Lowers supported primitive models at DC time zero.
    pub fn lower_linear_devices(&self) -> LinearDeviceLoweringReport {
        self.lower_linear_devices_at(&Real::zero())
    }

    /// Lowers supported primitive models at an exact simulation time.
    ///
    /// A retained [`SourceWaveform`] overrides the scalar `current` or
    /// `voltage` parameter of its target independent source. Evaluated values
    /// remain in the report as replay evidence.
    pub fn lower_linear_devices_at(&self, time: &Real) -> LinearDeviceLoweringReport {
        if let Err(issue) = self.validate_for_lowering() {
            return LinearDeviceLoweringReport {
                stamps: Vec::new(),
                issues: vec![issue],
                notes: Vec::new(),
                source_values: BTreeMap::new(),
            };
        }
        let mut report = LinearDeviceLoweringReport {
            stamps: Vec::new(),
            issues: Vec::new(),
            notes: Vec::new(),
            source_values: BTreeMap::new(),
        };
        for instance in &self.instances {
            let model = self
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
                .expect("validated instance model must exist");
            lower_instance_at(self, instance, model, time, &mut report);
        }
        report
    }

    /// Builds a linear MNA system directly from supported retained device models.
    pub fn linear_mna_from_devices(&self) -> Result<LinearMnaSystem, DeviceLoweringError> {
        let lowered = self.lower_linear_devices();
        if !lowered.is_complete() {
            return Err(DeviceLoweringError::Incomplete(lowered.issues));
        }
        LinearMnaSystem::from_stamps(
            self.nets
                .iter()
                .filter(|net| !net.is_ground)
                .map(|net| net.id.clone())
                .collect(),
            &lowered.stamps,
        )
        .map_err(DeviceLoweringError::Assembly)
    }

    /// Executes one exact linear capacitor/inductor companion step.
    ///
    /// `Trapezoidal` and first-order `GearBdf` policies are executable. Missing
    /// component history means a zero-voltage, zero-current initial condition.
    /// Every accepted solution is replayed through the generated exact MNA
    /// equations before the next history is returned.
    pub fn transient_step(
        &self,
        timestep: Real,
        history: &TransientHistory,
    ) -> Result<TransientStepReport, TransientStepError> {
        self.transient_step_at(timestep.clone(), timestep, history)
    }

    /// Execute one exact transient step ending at `time`. The caller supplies
    /// history for `time - timestep`. No time stamp is stored in that history.
    ///
    /// The explicit endpoint is required for time-varying source evaluation.
    /// [`Circuit::transient_step`] remains the time-zero convenience path.
    pub fn transient_step_at(
        &self,
        time: Real,
        timestep: Real,
        history: &TransientHistory,
    ) -> Result<TransientStepReport, TransientStepError> {
        self.validate_for_lowering().map_err(|issue| match issue {
            DeviceLoweringIssue::InvalidCircuit => TransientStepError::InvalidCircuit,
            other => TransientStepError::Incomplete(vec![other]),
        })?;
        match timestep.predicate_sign() {
            Some(RealSign::Positive) => {}
            Some(_) => return Err(TransientStepError::InvalidTimestep),
            None => return Err(TransientStepError::IndeterminateTimestep),
        }
        if !matches!(
            self.transient_policy,
            TransientPolicy::Trapezoidal | TransientPolicy::GearBdf { order: 1 }
        ) {
            return Err(TransientStepError::UnsupportedPolicy(
                self.transient_policy.clone(),
            ));
        }

        let mut lowering = LinearDeviceLoweringReport {
            stamps: Vec::new(),
            issues: Vec::new(),
            notes: Vec::new(),
            source_values: BTreeMap::new(),
        };
        let mut reactive = Vec::new();
        for instance in &self.instances {
            let model = self
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
                .expect("validated instance model must exist");
            if matches!(
                model.kind,
                DeviceModelKind::Capacitor | DeviceModelKind::Inductor
            ) {
                reactive.push(self.reactive_companion(instance, model, &timestep, history)?);
            } else {
                lower_instance_at(self, instance, model, &time, &mut lowering);
            }
        }
        if !lowering.is_complete() {
            return Err(TransientStepError::Incomplete(lowering.issues));
        }
        lowering
            .stamps
            .extend(reactive.iter().map(|companion| LinearStamp::Companion {
                component: companion.component.clone(),
                pos: companion.pos.clone(),
                neg: companion.neg.clone(),
                conductance: companion.conductance.clone(),
                history_current: companion.history_current.clone(),
            }));
        let system = LinearMnaSystem::from_stamps(
            self.nets
                .iter()
                .filter(|net| !net.is_ground)
                .map(|net| net.id.clone())
                .collect(),
            &lowering.stamps,
        )
        .map_err(TransientStepError::Solve)?;
        let solution = system.solve_exact().map_err(TransientStepError::Solve)?;
        let mut next_history = TransientHistory::default();
        for companion in reactive {
            let voltage = terminal_voltage(&system, &solution, &companion.pos)
                - terminal_voltage(&system, &solution, &companion.neg);
            let current = companion.conductance * voltage.clone() + companion.history_current;
            next_history
                .reactive
                .insert(companion.component, ReactiveState { voltage, current });
        }
        Ok(TransientStepReport {
            time,
            timestep,
            stamps: lowering.stamps,
            unknowns: system.unknowns,
            solution,
            next_history,
            source_values: lowering.source_values,
        })
    }

    /// Executes one converged mixed linear/reactive/diode transient endpoint.
    ///
    /// Linear and companion stamps are exact. Diode Newton linearizations are
    /// explicitly lossy proposals, while every accepted endpoint replays the
    /// true retained Shockley law against exact authored tolerances.
    pub fn diode_transient_step_at(
        &self,
        time: Real,
        timestep: Real,
        history: &TransientHistory,
        newton: &DiodeNewtonPolicy,
        initial_voltages: &BTreeMap<NetId, Real>,
    ) -> Result<DiodeTransientStepReport, DiodeTransientStepError> {
        self.validate_for_lowering().map_err(|issue| match issue {
            DeviceLoweringIssue::InvalidCircuit => DiodeTransientStepError::InvalidCircuit,
            other => DiodeTransientStepError::Incomplete(vec![other]),
        })?;
        match timestep.predicate_sign() {
            Some(RealSign::Positive) => {}
            Some(_) => return Err(DiodeTransientStepError::InvalidTimestep),
            None => return Err(DiodeTransientStepError::IndeterminateTimestep),
        }
        if !matches!(
            self.transient_policy,
            TransientPolicy::Trapezoidal | TransientPolicy::GearBdf { order: 1 }
        ) {
            return Err(DiodeTransientStepError::UnsupportedPolicy(
                self.transient_policy.clone(),
            ));
        }

        let diodes = self
            .shockley_diodes()
            .map_err(DiodeTransientStepError::Nonlinear)?;
        let mut lowering = LinearDeviceLoweringReport {
            stamps: Vec::new(),
            issues: Vec::new(),
            notes: Vec::new(),
            source_values: BTreeMap::new(),
        };
        let mut reactive = Vec::new();
        for instance in &self.instances {
            let model = self
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
                .expect("validated instance model must exist");
            match model.kind {
                DeviceModelKind::Capacitor | DeviceModelKind::Inductor => {
                    reactive.push(
                        self.reactive_companion(instance, model, &timestep, history)
                            .map_err(DiodeTransientStepError::Reactive)?,
                    );
                }
                DeviceModelKind::Diode => {}
                _ => lower_instance_at(self, instance, model, &time, &mut lowering),
            }
        }
        if !lowering.is_complete() {
            return Err(DiodeTransientStepError::Incomplete(lowering.issues));
        }
        lowering
            .stamps
            .extend(reactive.iter().map(|companion| LinearStamp::Companion {
                component: companion.component.clone(),
                pos: companion.pos.clone(),
                neg: companion.neg.clone(),
                conductance: companion.conductance.clone(),
                history_current: companion.history_current.clone(),
            }));
        let nonlinear = solve_shockley_diode_newton(
            self.nets
                .iter()
                .filter(|net| !net.is_ground)
                .map(|net| net.id.clone())
                .collect(),
            &lowering.stamps,
            &diodes,
            newton,
            initial_voltages,
        )
        .map_err(DiodeTransientStepError::Nonlinear)?;
        if nonlinear.status != DiodeNewtonStatus::Converged {
            return Err(DiodeTransientStepError::IterationLimit(Box::new(nonlinear)));
        }
        if nonlinear.unknowns.len() != nonlinear.candidate.len() {
            return Err(DiodeTransientStepError::Nonlinear(
                DiodeNewtonSolveError::Mna(crate::CircuitError::CandidateLengthMismatch),
            ));
        }
        let values = nonlinear
            .unknowns
            .iter()
            .cloned()
            .zip(nonlinear.candidate.iter().cloned())
            .collect::<BTreeMap<_, _>>();
        let mut next_history = TransientHistory::default();
        for companion in reactive {
            let voltage = nonlinear_terminal_voltage(&values, &companion.pos)?
                - nonlinear_terminal_voltage(&values, &companion.neg)?;
            let current = companion.conductance * voltage.clone() + companion.history_current;
            next_history
                .reactive
                .insert(companion.component, ReactiveState { voltage, current });
        }
        Ok(DiodeTransientStepReport {
            time,
            timestep,
            linear_stamps: lowering.stamps,
            nonlinear,
            next_history,
            source_values: lowering.source_values,
        })
    }

    /// Run fixed steps, seeding each Newton solve with the previous accepted
    /// net voltages. A step error returns no partial series. The accepted-step
    /// limit instead returns a bounded report with its samples.
    pub fn diode_transient_run(
        &self,
        policy: &TransientRunPolicy,
        newton: &DiodeNewtonPolicy,
        initial_history: TransientHistory,
        initial_voltages: BTreeMap<NetId, Real>,
    ) -> Result<DiodeTransientRunReport, DiodeTransientRunError> {
        self.diode_transient_run_with_breakpoints(
            policy,
            newton,
            initial_history,
            initial_voltages,
            &[],
        )
    }

    /// Runs a bounded mixed diode time series while honoring generalized exact
    /// breakpoint providers for events, switches, protection, and trace input.
    pub fn diode_transient_run_with_breakpoints(
        &self,
        policy: &TransientRunPolicy,
        newton: &DiodeNewtonPolicy,
        initial_history: TransientHistory,
        initial_voltages: BTreeMap<NetId, Real>,
        breakpoint_providers: &[&dyn ExactBreakpointProvider],
    ) -> Result<DiodeTransientRunReport, DiodeTransientRunError> {
        match run_policy_is_valid(policy) {
            Some(true) => {}
            Some(false) => return Err(DiodeTransientRunError::InvalidPolicy),
            None => return Err(DiodeTransientRunError::IndeterminatePolicy),
        }
        if !matches!(policy.adaptation, TransientAdaptation::Fixed) {
            return Err(DiodeTransientRunError::UnsupportedAdaptation);
        }
        let mut time = policy.start_time.clone();
        let mut history = initial_history.clone();
        let mut guesses = initial_voltages;
        let mut samples = Vec::new();
        let mut nonlinear_steps = Vec::new();
        let status = loop {
            match time.predicate_cmp(&policy.stop_time) {
                Some(Ordering::Equal) => break TransientRunStatus::Complete,
                Some(Ordering::Less) => {}
                None => return Err(DiodeTransientRunError::IndeterminateTime),
                Some(Ordering::Greater) => return Err(DiodeTransientRunError::InvalidPolicy),
            }
            if samples.len() >= policy.maximum_accepted_steps {
                break TransientRunStatus::AcceptedStepLimit;
            }
            let remaining = policy.stop_time.clone() - time.clone();
            let proposed = exact_min(&policy.initial_timestep, &remaining)
                .ok_or(DiodeTransientRunError::IndeterminateTime)?;
            let timestep = self
                .event_limited_timestep(&time, &proposed, breakpoint_providers)
                .map_err(|error| match error {
                    TransientRunError::SourceBreakpoint { component, error } => {
                        DiodeTransientRunError::SourceBreakpoint { component, error }
                    }
                    TransientRunError::Breakpoint(error) => {
                        DiodeTransientRunError::Breakpoint(error)
                    }
                    _ => DiodeTransientRunError::IndeterminateTime,
                })?;
            let endpoint = time.clone() + timestep.clone();
            let step = self
                .diode_transient_step_at(
                    endpoint.clone(),
                    timestep.clone(),
                    &history,
                    newton,
                    &guesses,
                )
                .map_err(|error| DiodeTransientRunError::Step(Box::new(error)))?;
            let unknowns = step
                .nonlinear
                .unknowns
                .iter()
                .cloned()
                .zip(step.nonlinear.candidate.iter().cloned())
                .collect::<BTreeMap<_, _>>();
            guesses = unknowns
                .iter()
                .filter_map(|(unknown, value)| match unknown {
                    MnaUnknown::NetVoltage(net) => Some((net.clone(), value.clone())),
                    MnaUnknown::BranchCurrent(_) => None,
                })
                .collect();
            nonlinear_steps.push(DiodeTransientStepEvidence {
                time: endpoint.clone(),
                iterations: step.nonlinear.iterations.len(),
                maximum_kcl_residual: step.nonlinear.replay.maximum_kcl_residual.clone(),
                maximum_branch_residual: step.nonlinear.replay.maximum_branch_residual.clone(),
                replay_accepted: step.nonlinear.replay.accepted,
                exact_zero: step.nonlinear.replay.exact_zero,
            });
            history = step.next_history.clone();
            samples.push(TransientSample {
                time: endpoint.clone(),
                timestep,
                unknowns,
                reactive: history.reactive.clone(),
                source_values: step.source_values,
            });
            time = endpoint;
        };
        Ok(DiodeTransientRunReport {
            status,
            initial_history,
            samples,
            nonlinear_steps,
            final_history: history,
        })
    }

    /// Runs a complete or explicitly bounded exact transient time series.
    ///
    /// Adaptive runs use one full step only as an error proposal. An accepted
    /// endpoint always comes from the second of two exact half steps, each of
    /// which has passed the ordinary MNA residual replay.
    pub fn transient_run(
        &self,
        policy: &TransientRunPolicy,
        initial_history: TransientHistory,
    ) -> Result<TransientRunReport, TransientRunError> {
        self.transient_run_with_breakpoints(policy, initial_history, &[])
    }

    /// Clip proposals to the earliest strictly future source or external
    /// boundary. Providers supply times only. Use [`TransientSession`] for
    /// delivery and source updates. Rejections retain the previous history.
    /// Inspect the report status for count and minimum-step stops.
    pub fn transient_run_with_breakpoints(
        &self,
        policy: &TransientRunPolicy,
        initial_history: TransientHistory,
        breakpoint_providers: &[&dyn ExactBreakpointProvider],
    ) -> Result<TransientRunReport, TransientRunError> {
        self.run_with_proposal(policy, initial_history, breakpoint_providers)
            .map(|(report, _)| report)
    }

    /// Return the solver's next proposal alongside its evidence so sessions
    /// resume with the same controller as uninterrupted runs. Fixed steps keep
    /// the authored interval. Only boundary clipping may go below the minimum.
    fn run_with_proposal(
        &self,
        policy: &TransientRunPolicy,
        initial_history: TransientHistory,
        breakpoint_providers: &[&dyn ExactBreakpointProvider],
    ) -> Result<(TransientRunReport, Real), TransientRunError> {
        policy.validate()?;
        let mut time = policy.start_time.clone();
        let mut timestep = policy.initial_timestep.clone();
        let mut history = initial_history.clone();
        let mut samples = Vec::new();
        let mut decisions = Vec::new();
        let mut rejected_steps = 0_usize;
        let status = loop {
            match time.predicate_cmp(&policy.stop_time) {
                Some(Ordering::Equal) => break TransientRunStatus::Complete,
                Some(Ordering::Less) => {}
                Some(Ordering::Greater) => return Err(TransientRunError::InvalidPolicy),
                None => return Err(TransientRunError::IndeterminateTime),
            }
            if samples.len() >= policy.maximum_accepted_steps {
                break TransientRunStatus::AcceptedStepLimit;
            }
            let remaining = policy.stop_time.clone() - time.clone();
            let proposed =
                exact_min(&timestep, &remaining).ok_or(TransientRunError::IndeterminateTime)?;
            let attempted = self.event_limited_timestep(&time, &proposed, breakpoint_providers)?;
            let attempt = decisions.len();
            match &policy.adaptation {
                TransientAdaptation::Fixed => {
                    let endpoint = time.clone() + attempted.clone();
                    let step = self
                        .transient_step_at(endpoint, attempted.clone(), &history)
                        .map_err(TransientRunError::Step)?;
                    decisions.push(TransientStepDecision {
                        attempt,
                        start_time: time.clone(),
                        timestep: attempted.clone(),
                        kind: TransientStepDecisionKind::Accepted,
                        maximum_error_ratio: None,
                    });
                    time += attempted.clone();
                    history = step.next_history.clone();
                    samples.push(transient_sample(time.clone(), attempted, &step)?);
                }
                TransientAdaptation::StepDoubling {
                    absolute_tolerance,
                    relative_tolerance,
                    shrink_factor,
                    growth_factor,
                } => {
                    let endpoint = time.clone() + attempted.clone();
                    let coarse = self
                        .transient_step_at(endpoint.clone(), attempted.clone(), &history)
                        .map_err(TransientRunError::Step)?;
                    let half = (attempted.clone() / Real::from(2))
                        .map_err(|_| TransientRunError::InvalidPolicy)?;
                    let midpoint = time.clone() + half.clone();
                    let first_half = self
                        .transient_step_at(midpoint, half.clone(), &history)
                        .map_err(TransientRunError::Step)?;
                    let second_half = self
                        .transient_step_at(endpoint, half, &first_half.next_history)
                        .map_err(TransientRunError::Step)?;
                    let error_ratio = step_error_ratio(
                        &coarse,
                        &second_half,
                        absolute_tolerance,
                        relative_tolerance,
                    )?;
                    let accepted = match error_ratio.predicate_cmp(&Real::one()) {
                        Some(Ordering::Less | Ordering::Equal) => true,
                        Some(Ordering::Greater) => false,
                        None => return Err(TransientRunError::IndeterminateErrorEstimate),
                    };
                    decisions.push(TransientStepDecision {
                        attempt,
                        start_time: time.clone(),
                        timestep: attempted.clone(),
                        kind: if accepted {
                            TransientStepDecisionKind::Accepted
                        } else {
                            TransientStepDecisionKind::Rejected
                        },
                        maximum_error_ratio: Some(error_ratio.clone()),
                    });
                    if accepted {
                        time += attempted.clone();
                        history = second_half.next_history.clone();
                        samples.push(transient_sample(
                            time.clone(),
                            attempted.clone(),
                            &second_half,
                        )?);
                        let quarter =
                            (Real::one() / Real::from(4)).expect("quarter denominator is nonzero");
                        match error_ratio.predicate_cmp(&quarter) {
                            Some(Ordering::Less | Ordering::Equal) => {
                                let grown = attempted * growth_factor.clone();
                                timestep = exact_min(&grown, &policy.maximum_timestep)
                                    .ok_or(TransientRunError::IndeterminateErrorEstimate)?;
                            }
                            Some(Ordering::Greater) => timestep = attempted,
                            None => {
                                return Err(TransientRunError::IndeterminateErrorEstimate);
                            }
                        }
                        timestep = exact_max(&timestep, &policy.minimum_timestep)
                            .ok_or(TransientRunError::IndeterminateErrorEstimate)?;
                    } else {
                        rejected_steps += 1;
                        if rejected_steps >= policy.maximum_rejected_steps {
                            break TransientRunStatus::RejectedStepLimit;
                        }
                        let shrunk = attempted * shrink_factor.clone();
                        match shrunk.predicate_cmp(&policy.minimum_timestep) {
                            Some(Ordering::Less) => {
                                break TransientRunStatus::MinimumTimestep;
                            }
                            Some(Ordering::Equal | Ordering::Greater) => timestep = shrunk,
                            None => {
                                return Err(TransientRunError::IndeterminateErrorEstimate);
                            }
                        }
                    }
                }
            }
        };
        Ok((
            TransientRunReport {
                status,
                initial_history,
                samples,
                decisions,
                final_history: history,
            },
            timestep,
        ))
    }

    /// Bind the first two connected model pins and form a Norton equivalent.
    /// Missing history starts at zero. Reject missing or unproved positive values.
    fn reactive_companion(
        &self,
        instance: &CircuitInstance,
        model: &DeviceModel,
        timestep: &Real,
        history: &TransientHistory,
    ) -> Result<ReactiveCompanion, TransientStepError> {
        let pins = primitive_terminals(self, instance, model, 2);
        if pins.len() < 2 {
            return Err(TransientStepError::Incomplete(vec![
                DeviceLoweringIssue::MissingPins {
                    component: instance.component.clone(),
                    required: 2,
                },
            ]));
        }
        let state = history
            .reactive
            .get(&instance.component)
            .cloned()
            .unwrap_or_default();
        let parameter_name = match model.kind {
            DeviceModelKind::Capacitor => "capacitance",
            DeviceModelKind::Inductor => "inductance",
            _ => unreachable!(),
        };
        let Some(value) = parameter(instance, model, parameter_name) else {
            return Err(TransientStepError::InvalidReactiveParameter {
                component: instance.component.clone(),
                parameter: parameter_name.into(),
            });
        };
        match value.predicate_sign() {
            Some(RealSign::Positive) => {}
            Some(_) => {
                return Err(TransientStepError::InvalidReactiveParameter {
                    component: instance.component.clone(),
                    parameter: parameter_name.into(),
                });
            }
            None => {
                return Err(TransientStepError::Incomplete(vec![
                    DeviceLoweringIssue::IndeterminateParameter {
                        component: instance.component.clone(),
                        parameter: parameter_name.into(),
                    },
                ]));
            }
        }
        let (conductance, history_current) = match (&model.kind, &self.transient_policy) {
            (DeviceModelKind::Capacitor, TransientPolicy::GearBdf { order: 1 }) => {
                let conductance = (value.clone() / timestep.clone())
                    .map_err(|_| TransientStepError::Arithmetic)?;
                let history_current = -(conductance.clone() * state.voltage);
                (conductance, history_current)
            }
            (DeviceModelKind::Capacitor, TransientPolicy::Trapezoidal) => {
                let conductance = (Real::from(2) * value.clone() / timestep.clone())
                    .map_err(|_| TransientStepError::Arithmetic)?;
                let history_current = -(conductance.clone() * state.voltage) - state.current;
                (conductance, history_current)
            }
            (DeviceModelKind::Inductor, TransientPolicy::GearBdf { order: 1 }) => {
                let conductance = (timestep.clone() / value.clone())
                    .map_err(|_| TransientStepError::Arithmetic)?;
                (conductance, state.current)
            }
            (DeviceModelKind::Inductor, TransientPolicy::Trapezoidal) => {
                let conductance = (timestep.clone() / (Real::from(2) * value.clone()))
                    .map_err(|_| TransientStepError::Arithmetic)?;
                let history_current = state.current + conductance.clone() * state.voltage;
                (conductance, history_current)
            }
            _ => unreachable!(),
        };
        Ok(ReactiveCompanion {
            component: instance.component.clone(),
            pos: pins[0].clone(),
            neg: pins[1].clone(),
            conductance,
            history_current,
        })
    }

    /// Clip to the earliest source boundary and keep its component on failure.
    fn source_event_limited_timestep(
        &self,
        time: &Real,
        proposed: &Real,
    ) -> Result<Real, (ComponentId, SourceWaveformEvaluationError)> {
        let mut endpoint = time.clone() + proposed.clone();
        for stimulus in &self.source_stimuli {
            let breakpoint = stimulus
                .waveform
                .next_breakpoint_after(time)
                .map_err(|error| (stimulus.component.clone(), error))?;
            let Some(breakpoint) = breakpoint else {
                continue;
            };
            match breakpoint.predicate_cmp(&endpoint) {
                Some(Ordering::Less) => endpoint = breakpoint,
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => {
                    return Err((
                        stimulus.component.clone(),
                        SourceWaveformEvaluationError::IndeterminateTime,
                    ));
                }
            }
        }
        Ok(endpoint - time.clone())
    }

    /// Combine source and external limits. An unresolved comparison cannot
    /// authorize a step across a potential discontinuity.
    fn event_limited_timestep(
        &self,
        time: &Real,
        proposed: &Real,
        providers: &[&dyn ExactBreakpointProvider],
    ) -> Result<Real, TransientRunError> {
        let source_limited =
            self.source_event_limited_timestep(time, proposed)
                .map_err(|(component, error)| TransientRunError::SourceBreakpoint {
                    component,
                    error,
                })?;
        let mut endpoint = time.clone() + source_limited;
        if let Some(breakpoint) = earliest_exact_breakpoint_after(time, providers)
            .map_err(TransientRunError::Breakpoint)?
        {
            match breakpoint.predicate_cmp(&endpoint) {
                Some(Ordering::Less) => endpoint = breakpoint,
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => {
                    return Err(TransientRunError::Breakpoint(ExactBreakpointError {
                        provider: "combined-breakpoint-set".into(),
                        detail: "breakpoint cannot be ordered against proposed endpoint".into(),
                    }));
                }
            }
        }
        Ok(endpoint - time.clone())
    }
}

/// Ground has zero potential. Every other assembled terminal indexes a solved voltage.
fn terminal_voltage(
    system: &LinearMnaSystem,
    solution: &LinearSolveReport,
    terminal: &Option<NetId>,
) -> Real {
    let Some(net) = terminal else {
        return Real::zero();
    };
    system
        .unknowns
        .iter()
        .position(
            |unknown| matches!(unknown, MnaUnknown::NetVoltage(candidate) if candidate == net),
        )
        .map(|index| solution.candidate[index].clone())
        .expect("assembled non-ground terminal must have a voltage unknown")
}

/// Supply the reference potential only for ground. A missing non-ground
/// voltage stops the step before it can publish an invented history.
fn nonlinear_terminal_voltage(
    values: &BTreeMap<MnaUnknown, Real>,
    terminal: &Option<NetId>,
) -> Result<Real, DiodeTransientStepError> {
    let Some(net) = terminal else {
        return Ok(Real::zero());
    };
    values
        .get(&MnaUnknown::NetVoltage(net.clone()))
        .cloned()
        .ok_or_else(|| DiodeTransientStepError::MissingVoltage(net.clone()))
}

/// Check controls in declaration order, stopping at the first failing
/// condition. Return `None` only for an undecided strict predicate.
pub(crate) fn run_policy_is_valid(policy: &TransientRunPolicy) -> Option<bool> {
    if !policy.start_time.predicate_lt(&policy.stop_time)?
        || policy.initial_timestep.predicate_sign()? != RealSign::Positive
        || policy.minimum_timestep.predicate_sign()? != RealSign::Positive
        || policy.maximum_timestep.predicate_sign()? != RealSign::Positive
        || policy
            .minimum_timestep
            .predicate_cmp(&policy.initial_timestep)?
            == Ordering::Greater
        || policy
            .initial_timestep
            .predicate_cmp(&policy.maximum_timestep)?
            == Ordering::Greater
        || policy.maximum_accepted_steps == 0
        || policy.maximum_rejected_steps == 0
    {
        return Some(false);
    }
    if let TransientAdaptation::StepDoubling {
        absolute_tolerance,
        relative_tolerance,
        shrink_factor,
        growth_factor,
    } = &policy.adaptation
    {
        return Some(
            absolute_tolerance.predicate_sign()? == RealSign::Positive
                && relative_tolerance.predicate_sign()? != RealSign::Negative
                && shrink_factor.predicate_sign()? == RealSign::Positive
                && shrink_factor.predicate_lt(&Real::one())?
                && growth_factor.predicate_cmp(&Real::one())? == Ordering::Greater,
        );
    }
    Some(true)
}

/// Pair ordered unknowns and candidates only at equal length. Retain the
/// accepted history and source values alongside the endpoint.
fn transient_sample(
    time: Real,
    timestep: Real,
    step: &TransientStepReport,
) -> Result<TransientSample, TransientRunError> {
    if step.unknowns.len() != step.solution.candidate.len() {
        return Err(TransientRunError::IncompatibleStepState);
    }
    Ok(TransientSample {
        time,
        timestep,
        unknowns: step
            .unknowns
            .iter()
            .cloned()
            .zip(step.solution.candidate.iter().cloned())
            .collect(),
        reactive: step.next_history.reactive.clone(),
        source_values: step.source_values.clone(),
    })
}

/// Require matching unknowns, reactive keys and endpoint source values.
/// Take the largest normalized discrepancy over the candidate and both
/// reactive quantities. This is a local estimator without a global bound.
fn step_error_ratio(
    coarse: &TransientStepReport,
    refined: &TransientStepReport,
    absolute_tolerance: &Real,
    relative_tolerance: &Real,
) -> Result<Real, TransientRunError> {
    if coarse.unknowns != refined.unknowns
        || coarse.solution.candidate.len() != refined.solution.candidate.len()
        || coarse.source_values != refined.source_values
    {
        return Err(TransientRunError::IncompatibleStepState);
    }
    let coarse_components = coarse
        .next_history
        .reactive
        .keys()
        .cloned()
        .collect::<BTreeSet<_>>();
    let refined_components = refined
        .next_history
        .reactive
        .keys()
        .cloned()
        .collect::<BTreeSet<_>>();
    if coarse_components != refined_components {
        return Err(TransientRunError::IncompatibleStepState);
    }
    let mut maximum = Real::zero();
    for (coarse, refined) in coarse
        .solution
        .candidate
        .iter()
        .zip(&refined.solution.candidate)
    {
        update_error_ratio(
            &mut maximum,
            coarse,
            refined,
            absolute_tolerance,
            relative_tolerance,
        )?;
    }
    for component in coarse_components {
        let coarse = &coarse.next_history.reactive[&component];
        let refined = &refined.next_history.reactive[&component];
        for (coarse, refined) in [
            (&coarse.voltage, &refined.voltage),
            (&coarse.current, &refined.current),
        ] {
            update_error_ratio(
                &mut maximum,
                coarse,
                refined,
                absolute_tolerance,
                relative_tolerance,
            )?;
        }
    }
    Ok(maximum)
}

/// Accumulate `|refined - coarse| / (absolute + relative * max(|coarse|, |refined|))`.
/// An undecided maximum or failed division aborts the estimate.
fn update_error_ratio(
    maximum: &mut Real,
    coarse: &Real,
    refined: &Real,
    absolute_tolerance: &Real,
    relative_tolerance: &Real,
) -> Result<(), TransientRunError> {
    let error = real_abs(&(refined.clone() - coarse.clone()));
    let scale = exact_max(&real_abs(coarse), &real_abs(refined))
        .ok_or(TransientRunError::IndeterminateErrorEstimate)?;
    let tolerance = absolute_tolerance.clone() + relative_tolerance.clone() * scale;
    let ratio = (error / tolerance).map_err(|_| TransientRunError::IndeterminateErrorEstimate)?;
    match ratio.predicate_cmp(maximum) {
        Some(Ordering::Greater) => *maximum = ratio,
        Some(Ordering::Less | Ordering::Equal) => {}
        None => return Err(TransientRunError::IndeterminateErrorEstimate),
    }
    Ok(())
}

/// Choose the smaller value with left preference on a proved tie. Return
/// `None` when strict comparison cannot order the pair.
fn exact_min(first: &Real, second: &Real) -> Option<Real> {
    match first.predicate_cmp(second)? {
        Ordering::Less | Ordering::Equal => Some(first.clone()),
        Ordering::Greater => Some(second.clone()),
    }
}

/// Choose the larger value with left preference on a proved tie. Return
/// `None` when strict comparison cannot order the pair.
fn exact_max(first: &Real, second: &Real) -> Option<Real> {
    match first.predicate_cmp(second)? {
        Ordering::Less => Some(second.clone()),
        Ordering::Equal | Ordering::Greater => Some(first.clone()),
    }
}

/// Keep the absolute value as an exact scalar in the local error estimator.
fn real_abs(value: &Real) -> Real {
    value.abs()
}

/// Prefer a retained independent-source waveform to any scalar parameter.
/// Record its value or the affected component on evaluation failure.
fn lower_instance_at(
    circuit: &Circuit,
    instance: &CircuitInstance,
    model: &DeviceModel,
    time: &Real,
    report: &mut LinearDeviceLoweringReport,
) {
    let source_value = if matches!(
        model.kind,
        DeviceModelKind::CurrentSource | DeviceModelKind::VoltageSource
    ) {
        let Some(stimulus) = circuit
            .source_stimuli
            .iter()
            .find(|stimulus| stimulus.component == instance.component)
        else {
            lower_instance(circuit, instance, model, None, report);
            return;
        };
        match stimulus.waveform.value_at(time) {
            Ok(value) => {
                report
                    .source_values
                    .insert(instance.component.clone(), value.clone());
                Some(value)
            }
            Err(error) => {
                report.issues.push(DeviceLoweringIssue::Waveform {
                    component: instance.component.clone(),
                    error,
                });
                return;
            }
        }
    } else {
        None
    };
    lower_instance(circuit, instance, model, source_value.as_ref(), report);
}

/// Use the leading model pins in declaration order. Stamp supported linear primitives,
/// open capacitors and short inductors at DC. Direct conductance takes
/// precedence over resistance. Append issues for incomplete devices.
fn lower_instance(
    circuit: &Circuit,
    instance: &CircuitInstance,
    model: &DeviceModel,
    source_value: Option<&Real>,
    report: &mut LinearDeviceLoweringReport,
) {
    let required = match &model.kind {
        DeviceModelKind::ControlledSource => 4,
        DeviceModelKind::Resistor
        | DeviceModelKind::Capacitor
        | DeviceModelKind::Inductor
        | DeviceModelKind::CurrentSource
        | DeviceModelKind::VoltageSource => 2,
        DeviceModelKind::Diode
        | DeviceModelKind::Mosfet { .. }
        | DeviceModelKind::NonlinearPlaceholder
        | DeviceModelKind::Custom(_) => {
            report.issues.push(DeviceLoweringIssue::UnsupportedModel(
                instance.component.clone(),
            ));
            return;
        }
    };
    let pins = primitive_terminals(circuit, instance, model, required);
    if pins.len() < required {
        report.issues.push(DeviceLoweringIssue::MissingPins {
            component: instance.component.clone(),
            required,
        });
        return;
    }
    match &model.kind {
        DeviceModelKind::Resistor => {
            let conductance = if let Some(value) = parameter(instance, model, "conductance") {
                value.clone()
            } else if let Some(resistance) = parameter(instance, model, "resistance") {
                match resistance.predicate_sign() {
                    Some(RealSign::Positive) => {}
                    Some(_) => {
                        report.issues.push(DeviceLoweringIssue::InvalidResistance(
                            instance.component.clone(),
                        ));
                        return;
                    }
                    None => {
                        report
                            .issues
                            .push(DeviceLoweringIssue::IndeterminateParameter {
                                component: instance.component.clone(),
                                parameter: "resistance".into(),
                            });
                        return;
                    }
                }
                match Real::one() / resistance.clone() {
                    Ok(conductance) => conductance,
                    Err(error) => {
                        report
                            .issues
                            .push(DeviceLoweringIssue::ResistanceReciprocal {
                                component: instance.component.clone(),
                                error,
                            });
                        return;
                    }
                }
            } else {
                missing_parameter(report, instance, "resistance or conductance");
                return;
            };
            report.stamps.push(LinearStamp::Conductance {
                component: instance.component.clone(),
                part: instance.part.clone(),
                pos: pins[0].clone(),
                neg: pins[1].clone(),
                conductance,
            });
        }
        DeviceModelKind::CurrentSource => {
            let Some(current) = source_value.or_else(|| parameter(instance, model, "current"))
            else {
                missing_parameter(report, instance, "current");
                return;
            };
            report.stamps.push(LinearStamp::CurrentSource {
                component: instance.component.clone(),
                pos: pins[0].clone(),
                neg: pins[1].clone(),
                current: current.clone(),
            });
        }
        DeviceModelKind::VoltageSource => {
            let Some(voltage) = source_value.or_else(|| parameter(instance, model, "voltage"))
            else {
                missing_parameter(report, instance, "voltage");
                return;
            };
            report.stamps.push(LinearStamp::VoltageSource {
                component: instance.component.clone(),
                branch: branch(instance, "voltage"),
                pos: pins[0].clone(),
                neg: pins[1].clone(),
                voltage: voltage.clone(),
            });
        }
        DeviceModelKind::ControlledSource => {
            let Some(transconductance) = parameter(instance, model, "transconductance") else {
                missing_parameter(report, instance, "transconductance");
                return;
            };
            report.stamps.push(LinearStamp::Vccs {
                component: instance.component.clone(),
                pos: pins[0].clone(),
                neg: pins[1].clone(),
                ctrl_pos: pins[2].clone(),
                ctrl_neg: pins[3].clone(),
                transconductance: transconductance.clone(),
            });
        }
        DeviceModelKind::Capacitor => report.notes.push(format!(
            "{}: capacitor is open-circuit in static/DC lowering",
            instance.component.as_str()
        )),
        DeviceModelKind::Inductor => report.stamps.push(LinearStamp::VoltageSource {
            component: instance.component.clone(),
            branch: branch(instance, "inductor-dc-short"),
            pos: pins[0].clone(),
            neg: pins[1].clone(),
            voltage: Real::zero(),
        }),
        DeviceModelKind::Diode
        | DeviceModelKind::Mosfet { .. }
        | DeviceModelKind::NonlinearPlaceholder
        | DeviceModelKind::Custom(_) => unreachable!(),
    }
}

/// Resolve positional terminals in declared order after graph validation.
/// Stop at the first unbound slot, even for an optional pin. A later
/// auxiliary connection cannot stand in for the missing electrical role.
pub(crate) fn primitive_terminals(
    circuit: &Circuit,
    instance: &CircuitInstance,
    model: &DeviceModel,
    required: usize,
) -> Vec<Option<NetId>> {
    model
        .pins
        .iter()
        .take(required)
        .map_while(|pin| {
            instance
                .pins
                .iter()
                .find(|binding| binding.pin == pin.pin)
                .map(|binding| net_terminal(circuit, &binding.net))
        })
        .collect()
}

/// Look up the first instance override, then the first model default by exact name.
pub(crate) fn parameter<'a>(
    instance: &'a CircuitInstance,
    model: &'a DeviceModel,
    name: &str,
) -> Option<&'a Real> {
    instance
        .parameters
        .iter()
        .find(|parameter| parameter.name == name)
        .or_else(|| {
            model
                .parameters
                .iter()
                .find(|parameter| parameter.name == name)
        })
        .map(|parameter| &parameter.value)
}

/// Represent ground by absence. Unknown nets also yield absence here, so
/// callers must validate all bindings before lowering.
pub(crate) fn net_terminal(circuit: &Circuit, net: &NetId) -> Option<NetId> {
    circuit
        .nets
        .iter()
        .find(|candidate| candidate.id == *net)
        .filter(|candidate| !candidate.is_ground)
        .map(|candidate| candidate.id.clone())
}

/// Record the affected component and required key without inventing a value.
fn missing_parameter(
    report: &mut LinearDeviceLoweringReport,
    instance: &CircuitInstance,
    name: &str,
) {
    report.issues.push(DeviceLoweringIssue::MissingParameter {
        component: instance.component.clone(),
        parameter: name.to_owned(),
    });
}

/// Derive a nonempty branch identifier from the validated instance and stamp role.
fn branch(instance: &CircuitInstance, suffix: &str) -> BranchId {
    BranchId::new(format!("{}:{suffix}", instance.id.as_str()))
        .expect("branch generated from nonempty instance id is nonempty")
}

/// Only ground can supply zero without a corresponding Newton unknown.
#[test]
fn nonlinear_terminal_requires_a_voltage_for_every_non_ground_net() {
    let empty = BTreeMap::new();
    let net = NetId::new("OUT").unwrap();
    assert_eq!(nonlinear_terminal_voltage(&empty, &None), Ok(Real::zero()));
    assert_eq!(
        nonlinear_terminal_voltage(&empty, &Some(net.clone())),
        Err(DiodeTransientStepError::MissingVoltage(net.clone()))
    );
    let grounded = BTreeMap::from([(MnaUnknown::NetVoltage(net.clone()), Real::zero())]);
    assert_eq!(
        nonlinear_terminal_voltage(&grounded, &Some(net)),
        Ok(Real::zero())
    );
}

/// Stop after the entry check and before publication without racing a worker.
/// A cached answer and a refused comparison must both yield to the stop.
/// Rational storage still takes the exact shortcut and invalid timing wins
/// before any attempt to sample the pulse.
#[test]
fn pulse_timing_stop_during_query_prevents_publication() {
    use SourceWaveformEvaluationError::{IndeterminateTime, InvalidPulseTiming, Scalar};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

    let mut pulse = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::one(),
        delay: Real::from(4),
        rise_time: Real::zero(),
        high_time: Real::one(),
        fall_time: Real::zero(),
        period: Real::one(),
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut time = Real::pi();
    time.abort(stop.clone());
    for candidate in [Ok(Real::zero()), Err(IndeterminateTime)] {
        let result = pulse.query_at(&time, |_, _| {
            stop.store(true, Relaxed);
            candidate
        });
        assert_eq!(result, Err(Scalar(hyperreal::Problem::Cancelled)));
        stop.store(false, Relaxed);
        assert_eq!(pulse.value_at(&time), Ok(Real::zero()));
    }
    stop.store(true, Relaxed);
    let mut exact = Real::from(4);
    exact.abort(stop);
    assert_eq!(pulse.value_at(&exact), Ok(Real::one()));
    assert_eq!(pulse.next_breakpoint_after(&exact), Ok(Some(Real::from(5))));
    if let SourceWaveform::Pulse { period, .. } = &mut pulse {
        *period = Real::zero();
    }
    assert_eq!(pulse.value_at(&time), Err(InvalidPulseTiming));
    assert_eq!(pulse.next_breakpoint_after(&time), Err(InvalidPulseTiming));
}
