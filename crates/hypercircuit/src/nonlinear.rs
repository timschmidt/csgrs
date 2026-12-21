//! Nonlinear and event-device report surfaces.
//!
//! Nonlinear circuit devices need numeric Newton proposals in practical
//! simulators, but their model domains, monotonicity/slope facts, parameters,
//! and event decisions should be explicit before a solver is trusted. Diode
//! Newton linearization is therefore an explicit lossy proposal boundary:
//! every proposed linearization is converted to exact coefficients, solved to
//! an exact candidate, and replayed
//! through the retained Shockley law with exact authored tolerances. Retained
//! three-terminal MOSFETs use exact square-law derivatives and true-region
//! replay, so neither device family is accepted from a linear proposal alone.

mod piecewise;
/// Two-terminal current law spanning finitely many affine regions.
pub use piecewise::PiecewiseLinearDevice;
/// One closed voltage domain and its affine current coefficients.
pub use piecewise::PiecewiseLinearSegment;
/// Region admission, enumeration, solve and comparison failures.
pub use piecewise::PiecewiseLinearSolveError;
/// Accepted state with counts for alternatives and unclassified singular regions.
pub use piecewise::PiecewiseLinearSolveReport;
/// Enumerate bounded combinations and replay complete states against their domains.
pub use piecewise::solve_piecewise_linear;

use crate::predicate::RealPredicateExt as _;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::sync::Arc;

use hyperreal::{Real, RealSign};

use crate::{
    BranchId, Circuit, CircuitParameter, ComponentId, DeviceLoweringIssue, DeviceModelKind,
    LinearMnaSystem, LinearStamp, MnaUnknown, NetId,
};

/// Nonlinear equations actually replayed at a converged candidate.
/// Keep the original connections and model parameters in component order.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BiasLaws {
    /// Terminal orientation and Shockley scales for each junction.
    Diodes(
        /// Junctions sorted by unique component identity.
        Box<[ShockleyDiode]>,
    ),
    /// Named terminal roles and square-law coefficients for each transistor.
    Mosfets(
        /// Transistors sorted by unique component identity.
        Box<[crate::SquareLawMosfet]>,
    ),
}

/// Solver-owned evidence for promoting a public, editable report to AC.
/// Preserve the final state and equations independently of the audit fields.
/// No intermediate iteration history is copied into this record.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct NewtonAcceptance {
    /// Voltage and branch identities paired with the accepted values.
    pub(crate) unknowns: Vec<MnaUnknown>,
    /// Damped candidate that passed both convergence tests.
    pub(crate) candidate: Vec<Real>,
    /// Number of attempts ending with this accepted update.
    pub(crate) iterations: usize,
    /// True only for a certified zero residual in every equation.
    pub(crate) exact_zero: bool,
    /// Admitted KCL residual bound.
    pub(crate) current_tolerance: Real,
    /// Admitted branch residual and node update bound.
    pub(crate) voltage_tolerance: Real,
    /// Ordered linear equations before adding nonlinear currents.
    pub(crate) stamps: Vec<LinearStamp>,
    /// Nonlinear currents used in true-law replay.
    pub(crate) laws: BiasLaws,
}

/// Nonlinear device family.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum NonlinearDeviceKind {
    /// Diode model.
    Diode,
    /// Executable Shichman-Hodges MOSFET.
    Mosfet,
    /// Piecewise-linear source or device.
    PiecewiseLinear,
    /// Ideal or controlled switch.
    Switch,
    /// Protection device such as TVS, fuse, or clamp placeholder.
    Protection,
}

/// Event policy for switches and protection devices.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum EventPolicy {
    /// Event state is fixed by caller policy.
    Fixed,
    /// Event candidate must be replayed through exact residuals.
    ExactReplayRequired,
    /// Event comes from a lossy adapter proposal.
    LossyAdapterProposal,
}

/// Switch state exposed to the solver policy.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SwitchState {
    /// Switch is open.
    Open,
    /// Switch is closed.
    Closed,
    /// Switch state was proposed by an adapter and still needs replay.
    Proposed,
}

/// Nonlinear device report before Newton or event lowering.
#[derive(Clone, Debug, PartialEq)]
pub struct NonlinearDeviceReport {
    /// Component id.
    pub component: ComponentId,
    /// Device family.
    pub kind: NonlinearDeviceKind,
    /// Exact parameter provenance.
    pub parameters: Vec<CircuitParameter>,
    /// Human-readable domain assumptions.
    pub domains: Vec<String>,
    /// Human-readable monotonicity or slope facts.
    pub slope_facts: Vec<String>,
    /// Optional event policy.
    pub event_policy: Option<EventPolicy>,
    /// Optional switch state.
    pub switch_state: Option<SwitchState>,
    /// Piecewise-linear segments when available.
    pub segments: Vec<PiecewiseLinearSegment>,
}

impl NonlinearDeviceReport {
    /// Creates a diode model-domain report with exact parameter provenance.
    pub fn diode(component: ComponentId, parameters: Vec<CircuitParameter>) -> Self {
        Self {
            component,
            kind: NonlinearDeviceKind::Diode,
            parameters,
            domains: vec![
                "diode exponential model; Newton proposal requires residual replay".into(),
            ],
            slope_facts: vec![
                "Shockley current increases with voltage for positive saturation current and thermal voltage".into(),
            ],
            event_policy: None,
            switch_state: None,
            segments: Vec::new(),
        }
    }

    /// Describe the square-law MOSFET domain and retain the supplied parameters.
    pub fn mosfet(component: ComponentId, parameters: Vec<CircuitParameter>) -> Self {
        Self {
            component,
            kind: NonlinearDeviceKind::Mosfet,
            parameters,
            domains: vec![
                "three-terminal body-tied-source square-law cutoff/triode/saturation model".into(),
            ],
            slope_facts: vec![
                "exact gm/gds derivatives are replayed against the selected operating region"
                    .into(),
            ],
            event_policy: None,
            switch_state: None,
            segments: Vec::new(),
        }
    }

    /// Describe the supplied segments, in order. Enumeration validates their bounds.
    pub fn piecewise_linear(component: ComponentId, segments: Vec<PiecewiseLinearSegment>) -> Self {
        let slope_facts = segments
            .iter()
            .enumerate()
            .map(|(index, _)| format!("segment {index} has exact slope and intercept"))
            .collect();
        Self {
            component,
            kind: NonlinearDeviceKind::PiecewiseLinear,
            parameters: Vec::new(),
            domains: vec!["piecewise-linear domains are exact interval endpoints".into()],
            slope_facts,
            event_policy: None,
            switch_state: None,
            segments,
        }
    }

    /// Creates a switch/event report with visible policy.
    pub fn switch(component: ComponentId, event_policy: EventPolicy, state: SwitchState) -> Self {
        Self {
            component,
            kind: NonlinearDeviceKind::Switch,
            parameters: Vec::new(),
            domains: vec!["switch event state is policy-visible".into()],
            slope_facts: vec!["open/closed topology change is not hidden in tolerance".into()],
            event_policy: Some(event_policy),
            switch_state: Some(state),
            segments: Vec::new(),
        }
    }
}

/// Retained executable two-terminal Shockley diode law.
#[derive(Clone, Debug, PartialEq)]
pub struct ShockleyDiode {
    /// Stable component identity.
    pub component: ComponentId,
    /// Anode terminal; `None` means ground.
    pub anode: Option<NetId>,
    /// Cathode terminal; `None` means ground.
    pub cathode: Option<NetId>,
    /// Reverse saturation current, required to be strictly positive for execution.
    pub saturation_current: Real,
    /// Effective thermal voltage including emission factor, required positive for execution.
    pub thermal_voltage: Real,
}

impl ShockleyDiode {
    /// Imports the incremental Shockley conductance and affine intercept at one
    /// exact retained voltage.
    ///
    /// The exponential proposal crosses the explicit primitive-float boundary,
    /// while the returned dyadic coefficients are exact `Real` values suitable
    /// for exact DC Newton or complex small-signal MNA assembly.
    pub fn linearize_at(
        &self,
        voltage: &Real,
    ) -> Result<DiodeLinearizationEvidence, DiodeNewtonSolveError> {
        self.validate_parameters()?;
        let (conductance, current_intercept) = lossy_diode_linearization(self, voltage)?;
        Ok(DiodeLinearizationEvidence {
            component: self.component.clone(),
            voltage: voltage.clone(),
            conductance,
            current_intercept,
        })
    }

    /// Require certified positive current and thermal scales before forming a float proposal.
    fn validate_parameters(&self) -> Result<(), DiodeNewtonSolveError> {
        let invalid = || DiodeNewtonSolveError::InvalidDiode(self.component.clone());
        require_positive(&self.saturation_current, invalid)?;
        require_positive(&self.thermal_voltage, invalid)
    }
}

/// Bounded Newton proposal and exact replay policy.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeNewtonPolicy {
    /// Hard iteration bound.
    pub maximum_iterations: usize,
    /// Strictly positive exact node-voltage/branch-constraint tolerance.
    pub voltage_tolerance: Real,
    /// Strictly positive exact KCL residual tolerance.
    pub current_tolerance: Real,
    /// Exact update factor in `(0, 1]`.
    pub damping: Real,
}

impl Default for DiodeNewtonPolicy {
    /// Allow 64 full Newton steps with current and voltage tolerances of one billionth.
    fn default() -> Self {
        let billion = Real::from(1_000_000_000);
        Self {
            maximum_iterations: 64,
            voltage_tolerance: (Real::one() / billion.clone())
                .expect("default voltage tolerance divisor is nonzero"),
            current_tolerance: (Real::one() / billion)
                .expect("default current tolerance divisor is nonzero"),
            damping: Real::one(),
        }
    }
}

/// Signed residuals of the original device equations at the damped
/// candidate. Passing the tolerance checks permits nonzero currents.
/// Newton convergence additionally requires a small node-voltage update.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeResidualReplayReport {
    /// Net current leaving each non-ground node. A diode contributes
    /// positive current at its anode and negative at its cathode for
    /// positive junction voltage.
    pub kcl_residuals: BTreeMap<NetId, Real>,
    /// Ideal-source constraint residual by branch identity.
    pub branch_residuals: BTreeMap<BranchId, Real>,
    /// Largest absolute KCL residual.
    pub maximum_kcl_residual: Real,
    /// Largest absolute voltage-constraint residual.
    pub maximum_branch_residual: Real,
    /// Every residual satisfies its authored exact tolerance.
    pub accepted: bool,
    /// Every residual was certified exactly zero.
    pub exact_zero: bool,
}

/// Exact imported coefficients from one lossy diode linearization.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeLinearizationEvidence {
    /// Stable retained diode identity.
    pub component: ComponentId,
    /// Exact voltage whose lossy view seeded the proposal.
    pub voltage: Real,
    /// Exact imported dyadic small-signal conductance.
    pub conductance: Real,
    /// Exact imported dyadic current-source intercept.
    pub current_intercept: Real,
}

/// One lossy-linearization/exact-replay Newton attempt.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeNewtonIteration {
    /// Zero-based attempt index.
    pub iteration: usize,
    /// Exact voltage used to linearize each diode.
    pub linearization_voltages: BTreeMap<ComponentId, Real>,
    /// Reproducible exact coefficients imported from each lossy linearization.
    pub linearizations: Vec<DiodeLinearizationEvidence>,
    /// Damped exact candidate in stable MNA ordering.
    pub candidate: Vec<Real>,
    /// Largest exact node-voltage update.
    pub maximum_voltage_update: Real,
    /// True-law residual replay at `candidate`.
    pub replay: DiodeResidualReplayReport,
    /// Exact replay of the undamped linearized MNA solve.
    pub linear_proposal_replay_accepted: bool,
}

/// Terminal status of a bounded diode Newton solve.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DiodeNewtonStatus {
    /// Update and true-law residual criteria were exactly satisfied.
    Converged,
    /// The hard iteration bound ended before both criteria were satisfied.
    IterationLimit,
}

/// Diode Newton history, including every proposal and true-law replay.
/// Obtain reports from a solver. A converged report also retains shared
/// acceptance evidence proportional to the final state and input network.
/// Editing displayed fields cannot create new evidence for AC promotion.
#[derive(Clone, Debug, PartialEq)]
pub struct DiodeNewtonSolveReport {
    /// Terminal status.
    pub status: DiodeNewtonStatus,
    /// Stable MNA ordering for every recorded candidate.
    pub unknowns: Vec<MnaUnknown>,
    /// Final exact candidate.
    pub candidate: Vec<Real>,
    /// Every bounded Newton attempt.
    pub iterations: Vec<DiodeNewtonIteration>,
    /// True-law replay at the final candidate.
    pub replay: DiodeResidualReplayReport,
    /// This path used explicit primitive-float linearization proposals.
    pub used_lossy_linearization: bool,
    /// Issued only at convergence. AC promotion checks the editable final
    /// state against this shared evidence before consuming it.
    pub(crate) acceptance: Option<Arc<NewtonAcceptance>>,
}

impl DiodeNewtonSolveReport {
    /// Borrow the final candidate for a named node, including on iteration-limit reports.
    /// An absent node or missing candidate entry returns `None`.
    pub fn net_voltage(&self, net: &NetId) -> Option<&Real> {
        self.unknowns
            .iter()
            .position(|unknown| matches!(unknown, MnaUnknown::NetVoltage(id) if id == net))
            .and_then(|index| self.candidate.get(index))
    }
}

/// Structural, proposal, or exact-replay failure during diode Newton solving.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DiodeNewtonSolveError {
    /// Retained circuit structure is invalid.
    InvalidCircuit,
    /// No retained diode was available to solve.
    NoDiodes,
    /// The diode identity is duplicated, its two terminals are invalid, or a model scale is nonpositive.
    InvalidDiode(
        /// Identity of the offending diode.
        ComponentId,
    ),
    /// Graph admission was unresolved or linear devices could not be lowered beside the diode set.
    LinearLowering(
        /// All retained lowering diagnostics for the non-diode network.
        Vec<DeviceLoweringIssue>,
    ),
    /// Iteration count, tolerances, or damping are invalid.
    InvalidPolicy,
    /// An initial voltage names a net outside the solved non-ground set.
    UnknownInitialNet(
        /// Initial-voltage key absent from the solved non-ground nets.
        NetId,
    ),
    /// A lossy proposal overflowed or could not become an exact dyadic value.
    ProposalArithmetic,
    /// Exact Shockley-law construction failed.
    ExactLawArithmetic,
    /// A strict domain, sign, magnitude, or convergence comparison remained undecidable.
    IndeterminateComparison,
    /// Exact MNA assembly, solve, or residual replay failed.
    Mna(
        /// Original exact linear-system failure.
        crate::CircuitError,
    ),
}

impl Display for DiodeNewtonSolveError {
    /// Format the device, policy, lowering or arithmetic diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidCircuit => formatter.write_str("invalid circuit for diode Newton solve"),
            Self::NoDiodes => formatter.write_str("circuit contains no executable diode"),
            Self::InvalidDiode(component) => write!(
                formatter,
                "diode {} has invalid terminals or parameters",
                component.as_str()
            ),
            Self::LinearLowering(issues) => write!(
                formatter,
                "{} circuit admission or linear lowering issue(s)",
                issues.len()
            ),
            Self::InvalidPolicy => formatter.write_str("invalid diode Newton policy"),
            Self::UnknownInitialNet(net) => {
                write!(formatter, "unknown initial-voltage net {}", net.as_str())
            }
            Self::ProposalArithmetic => {
                formatter.write_str("diode Newton proposal arithmetic failed")
            }
            Self::ExactLawArithmetic => {
                formatter.write_str("exact Shockley-law construction failed")
            }
            Self::IndeterminateComparison => {
                formatter.write_str("nonlinear scalar comparison is indeterminate")
            }
            Self::Mna(error) => write!(formatter, "nonlinear MNA failed: {error}"),
        }
    }
}

impl std::error::Error for DiodeNewtonSolveError {
    /// Expose an original MNA assembly, solve or replay diagnostic.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Mna(cause) => Some(cause),
            _ => None,
        }
    }
}

/// Solves retained Shockley diodes using lossy Newton proposals and exact replay.
///
/// Primitive floats decide only the next linearization proposal. Each proposal
/// is imported as exact `Real` coefficients and the linearized MNA problem is
/// solved exactly; accepted convergence is decided by evaluating the true
/// exponential law and exact MNA residuals at the damped candidate.
/// For rational junction voltage divided by thermal voltage with
/// magnitude below one, replay uses [`Real::expm1`] to preserve tiny
/// signed currents. A sum of currents can still have an unresolved sign.
///
/// Omitted initial voltages and branch currents start at zero. Require
/// positive diode scales, iteration count and tolerances, and damping
/// in `(0, 1]`. Convergence checks the largest node update, KCL currents
/// and branch constraints. Inspect [`DiodeNewtonSolveReport::status`]
/// even on success. Reaching the iteration limit returns the history
/// without certifying convergence. Invalid inputs, failed proposals,
/// MNA errors and undecided comparisons return errors instead.
pub fn solve_shockley_diode_newton(
    nets: Vec<NetId>,
    linear_stamps: &[LinearStamp],
    diodes: &[ShockleyDiode],
    policy: &DiodeNewtonPolicy,
    initial_voltages: &BTreeMap<NetId, Real>,
) -> Result<DiodeNewtonSolveReport, DiodeNewtonSolveError> {
    validate_diode_policy(policy)?;
    if diodes.is_empty() {
        return Err(DiodeNewtonSolveError::NoDiodes);
    }
    let net_set = nets.iter().cloned().collect::<BTreeSet<_>>();
    if let Some(net) = initial_voltages.keys().find(|net| !net_set.contains(*net)) {
        return Err(DiodeNewtonSolveError::UnknownInitialNet(net.clone()));
    }
    let mut components = BTreeSet::new();
    for diode in diodes {
        diode.validate_parameters()?;
        if !components.insert(&diode.component)
            || diode
                .anode
                .as_ref()
                .is_some_and(|net| !net_set.contains(net))
            || diode
                .cathode
                .as_ref()
                .is_some_and(|net| !net_set.contains(net))
        {
            return Err(DiodeNewtonSolveError::InvalidDiode(diode.component.clone()));
        }
    }

    let mut previous = nets
        .iter()
        .map(|net| {
            (
                MnaUnknown::NetVoltage(net.clone()),
                initial_voltages
                    .get(net)
                    .cloned()
                    .unwrap_or_else(Real::zero),
            )
        })
        .collect::<BTreeMap<_, _>>();
    let mut iterations = Vec::new();
    loop {
        let iteration = iterations.len();
        let mut stamps = linear_stamps.to_vec();
        let mut linearization_voltages = BTreeMap::new();
        let mut linearizations = Vec::new();
        for diode in diodes {
            let voltage = diode_voltage_from_unknowns(diode, &previous)?;
            linearization_voltages.insert(diode.component.clone(), voltage.clone());
            let linearization = diode.linearize_at(&voltage)?;
            stamps.push(LinearStamp::Conductance {
                component: diode.component.clone(),
                part: None,
                pos: diode.anode.clone(),
                neg: diode.cathode.clone(),
                conductance: linearization.conductance.clone(),
            });
            stamps.push(LinearStamp::CurrentSource {
                component: diode.component.clone(),
                pos: diode.anode.clone(),
                neg: diode.cathode.clone(),
                current: linearization.current_intercept.clone(),
            });
            linearizations.push(linearization);
        }
        let system = LinearMnaSystem::from_stamps(nets.clone(), &stamps)
            .map_err(DiodeNewtonSolveError::Mna)?;
        let proposal = system.solve_exact().map_err(DiodeNewtonSolveError::Mna)?;
        let candidate = system
            .unknowns
            .iter()
            .zip(&proposal.candidate)
            .map(|(unknown, proposed)| {
                let old = previous.get(unknown).cloned().unwrap_or_else(Real::zero);
                old.clone() + policy.damping.clone() * (proposed.clone() - old)
            })
            .collect::<Vec<_>>();
        let mut maximum_voltage_update = Real::zero();
        for (unknown, candidate) in system.unknowns.iter().zip(&candidate) {
            if matches!(unknown, MnaUnknown::NetVoltage(_)) {
                let update = exact_abs(
                    &(candidate.clone()
                        - previous.get(unknown).cloned().unwrap_or_else(Real::zero)),
                )?;
                maximum_voltage_update = exact_max_result(maximum_voltage_update, update)?;
            }
        }
        let replay = replay_shockley_candidate(
            nets.clone(),
            linear_stamps,
            diodes,
            &system.unknowns,
            &candidate,
            policy,
        )?;
        let update_accepted = exact_le(&maximum_voltage_update, &policy.voltage_tolerance)?;
        iterations.push(DiodeNewtonIteration {
            iteration,
            linearization_voltages,
            linearizations,
            candidate: candidate.clone(),
            maximum_voltage_update,
            replay: replay.clone(),
            linear_proposal_replay_accepted: proposal.replay.accepted,
        });
        let converged = update_accepted && replay.accepted;
        if converged || iterations.len() == policy.maximum_iterations {
            let acceptance = converged.then(|| {
                let mut laws = diodes.to_vec();
                laws.sort_unstable_by(|a, b| a.component.cmp(&b.component));
                Arc::new(NewtonAcceptance {
                    unknowns: system.unknowns.clone(),
                    candidate: candidate.clone(),
                    iterations: iterations.len(),
                    exact_zero: replay.exact_zero,
                    current_tolerance: policy.current_tolerance.clone(),
                    voltage_tolerance: policy.voltage_tolerance.clone(),
                    stamps: linear_stamps.to_vec(),
                    laws: BiasLaws::Diodes(laws.into_boxed_slice()),
                })
            });
            return Ok(DiodeNewtonSolveReport {
                acceptance,
                status: if converged {
                    DiodeNewtonStatus::Converged
                } else {
                    DiodeNewtonStatus::IterationLimit
                },
                unknowns: system.unknowns,
                candidate,
                iterations,
                replay,
                used_lossy_linearization: true,
            });
        }
        previous = system.unknowns.into_iter().zip(candidate).collect();
    }
}

impl Circuit {
    /// Bind anode and cathode in declared model pin order, mapping ground to `None`.
    /// Each instance must bind exactly these two pins. Instance parameters override
    /// model values. Positivity is checked when the law is linearized or solved.
    pub fn shockley_diodes(&self) -> Result<Vec<ShockleyDiode>, DiodeNewtonSolveError> {
        self.validate_for_lowering().map_err(|issue| match issue {
            DeviceLoweringIssue::InvalidCircuit => DiodeNewtonSolveError::InvalidCircuit,
            issue => DiodeNewtonSolveError::LinearLowering(vec![issue]),
        })?;
        self.instances
            .iter()
            .filter_map(|instance| {
                let model = self
                    .device_models
                    .iter()
                    .find(|model| model.id == instance.model)
                    .expect("validated instance model must exist");
                (model.kind == DeviceModelKind::Diode).then_some((instance, model))
            })
            .map(|(instance, model)| {
                let invalid = || DiodeNewtonSolveError::InvalidDiode(instance.component.clone());
                let [anode, cathode, ..] = model.pins.as_slice() else {
                    return Err(invalid());
                };
                if instance.pins.len() != 2 {
                    return Err(invalid());
                }
                let terminal =
                    |pin: &crate::DevicePin| -> Result<Option<NetId>, DiodeNewtonSolveError> {
                        let binding = instance
                            .pins
                            .iter()
                            .find(|binding| binding.pin == pin.pin)
                            .ok_or_else(invalid)?;
                        let net = self
                            .nets
                            .iter()
                            .find(|net| net.id == binding.net)
                            .ok_or_else(invalid)?;
                        Ok((!net.is_ground).then(|| net.id.clone()))
                    };
                let saturation_current = diode_parameter(instance, model, "saturation_current");
                let thermal_voltage = diode_parameter(instance, model, "thermal_voltage");
                let (Some(saturation_current), Some(thermal_voltage)) =
                    (saturation_current, thermal_voltage)
                else {
                    return Err(DiodeNewtonSolveError::InvalidDiode(
                        instance.component.clone(),
                    ));
                };
                Ok(ShockleyDiode {
                    component: instance.component.clone(),
                    anode: terminal(anode)?,
                    cathode: terminal(cathode)?,
                    saturation_current,
                    thermal_voltage,
                })
            })
            .collect()
    }

    /// Extract diodes, lower the linear network with independent sources
    /// sampled at time zero, and call [`solve_shockley_diode_newton`].
    /// Reject a missing diode or any remaining lowering issue. Check
    /// the returned status before using the candidate as a DC bias.
    pub fn solve_diode_dc(
        &self,
        policy: &DiodeNewtonPolicy,
        initial_voltages: &BTreeMap<NetId, Real>,
    ) -> Result<DiodeNewtonSolveReport, DiodeNewtonSolveError> {
        let diodes = self.shockley_diodes()?;
        if diodes.is_empty() {
            return Err(DiodeNewtonSolveError::NoDiodes);
        }
        let diode_components = diodes
            .iter()
            .map(|diode| diode.component.clone())
            .collect::<BTreeSet<_>>();
        let mut lowering = self.lower_linear_devices();
        lowering.issues.retain(|issue| {
            !matches!(
                issue,
                DeviceLoweringIssue::UnsupportedModel(component)
                    if diode_components.contains(component)
            )
        });
        if !lowering.is_complete() {
            return Err(DiodeNewtonSolveError::LinearLowering(lowering.issues));
        }
        solve_shockley_diode_newton(
            self.nets
                .iter()
                .filter(|net| !net.is_ground)
                .map(|net| net.id.clone())
                .collect(),
            &lowering.stamps,
            &diodes,
            policy,
            initial_voltages,
        )
    }
}

/// Require a positive iteration count and tolerances and a damping factor in (0,1].
fn validate_diode_policy(policy: &DiodeNewtonPolicy) -> Result<(), DiodeNewtonSolveError> {
    if policy.maximum_iterations == 0 {
        return Err(DiodeNewtonSolveError::InvalidPolicy);
    }
    for value in [
        &policy.voltage_tolerance,
        &policy.current_tolerance,
        &policy.damping,
    ] {
        require_positive(value, || DiodeNewtonSolveError::InvalidPolicy)?;
    }
    if exact_le(&policy.damping, &Real::one())? {
        Ok(())
    } else {
        Err(DiodeNewtonSolveError::InvalidPolicy)
    }
}

/// Distinguish a proved domain violation from an undecided scalar sign.
fn require_positive(
    value: &Real,
    invalid: impl FnOnce() -> DiodeNewtonSolveError,
) -> Result<(), DiodeNewtonSolveError> {
    match value.predicate_sign() {
        Some(RealSign::Positive) => Ok(()),
        Some(_) => Err(invalid()),
        None => Err(DiodeNewtonSolveError::IndeterminateComparison),
    }
}

/// Form a binary64 Shockley tangent and import both finite coefficients as exact dyadics.
fn lossy_diode_linearization(
    diode: &ShockleyDiode,
    voltage: &Real,
) -> Result<(Real, Real), DiodeNewtonSolveError> {
    let voltage = voltage
        .to_f64_lossy()
        .ok_or(DiodeNewtonSolveError::ProposalArithmetic)?;
    let saturation = diode
        .saturation_current
        .to_f64_lossy()
        .ok_or(DiodeNewtonSolveError::ProposalArithmetic)?;
    let thermal = diode
        .thermal_voltage
        .to_f64_lossy()
        .ok_or(DiodeNewtonSolveError::ProposalArithmetic)?;
    let normalized = voltage / thermal;
    let conductance = saturation / thermal * normalized.exp();
    let current = saturation * normalized.exp_m1();
    let intercept = current - conductance * voltage;
    if !conductance.is_finite() || !intercept.is_finite() {
        return Err(DiodeNewtonSolveError::ProposalArithmetic);
    }
    Ok((
        Real::try_from(conductance).map_err(|_| DiodeNewtonSolveError::ProposalArithmetic)?,
        Real::try_from(intercept).map_err(|_| DiodeNewtonSolveError::ProposalArithmetic)?,
    ))
}

/// Stamp the true diode currents at the damped candidate, then compare KCL and branch residuals with their separate tolerances.
fn replay_shockley_candidate(
    nets: Vec<NetId>,
    linear_stamps: &[LinearStamp],
    diodes: &[ShockleyDiode],
    unknowns: &[MnaUnknown],
    candidate: &[Real],
    policy: &DiodeNewtonPolicy,
) -> Result<DiodeResidualReplayReport, DiodeNewtonSolveError> {
    let values = unknowns
        .iter()
        .cloned()
        .zip(candidate.iter().cloned())
        .collect::<BTreeMap<_, _>>();
    let mut stamps = linear_stamps.to_vec();
    for diode in diodes {
        stamps.push(LinearStamp::CurrentSource {
            component: diode.component.clone(),
            pos: diode.anode.clone(),
            neg: diode.cathode.clone(),
            current: exact_diode_current(diode, &diode_voltage_from_unknowns(diode, &values)?)?,
        });
    }
    let system = LinearMnaSystem::from_stamps(nets, &stamps).map_err(DiodeNewtonSolveError::Mna)?;
    if system.unknowns != unknowns {
        return Err(DiodeNewtonSolveError::Mna(
            crate::CircuitError::CandidateLengthMismatch,
        ));
    }
    let raw = system
        .replay_candidate(candidate)
        .map_err(DiodeNewtonSolveError::Mna)?;
    let mut kcl_residuals = BTreeMap::new();
    let mut branch_residuals = BTreeMap::new();
    let mut maximum_kcl_residual = Real::zero();
    let mut maximum_branch_residual = Real::zero();
    for (unknown, residual) in unknowns.iter().zip(&raw.residuals) {
        let absolute = exact_abs(residual)?;
        match unknown {
            MnaUnknown::NetVoltage(net) => {
                maximum_kcl_residual = exact_max_result(maximum_kcl_residual, absolute.clone())?;
                kcl_residuals.insert(net.clone(), residual.clone());
            }
            MnaUnknown::BranchCurrent(branch) => {
                maximum_branch_residual =
                    exact_max_result(maximum_branch_residual, absolute.clone())?;
                branch_residuals.insert(branch.clone(), residual.clone());
            }
        }
    }
    let accepted = exact_le(&maximum_kcl_residual, &policy.current_tolerance)?
        && exact_le(&maximum_branch_residual, &policy.voltage_tolerance)?;
    Ok(DiodeResidualReplayReport {
        kcl_residuals,
        branch_residuals,
        maximum_kcl_residual,
        maximum_branch_residual,
        accepted,
        exact_zero: raw.accepted,
    })
}

/// Select the stable expm1 path for source ramps and diode currents.
/// Comparing magnitudes in rational storage proves |x| < 1 without
/// reducing the fraction or refining a symbolic argument. Keep `exp`
/// for symbolic inputs so, for example, exp(ln(4)/2) stays exactly two.
pub(crate) fn small_rational_exponent(exponent: &Real) -> bool {
    exponent.exact_rational_ref().is_some_and(|ratio| {
        let (_, numerator, denominator) = ratio.ratio_parts();
        numerator < denominator
    })
}

/// Evaluate Is · (exp(V/Vt) − 1) with the retained scales. Preserve
/// small rational exponents with expm1. Report failed division or
/// exponential construction before stamping the candidate.
fn exact_diode_current(
    diode: &ShockleyDiode,
    voltage: &Real,
) -> Result<Real, DiodeNewtonSolveError> {
    let normalized = (voltage.clone() / diode.thermal_voltage.clone())
        .map_err(|_| DiodeNewtonSolveError::ExactLawArithmetic)?;
    let increment = if small_rational_exponent(&normalized) {
        normalized.expm1()
    } else {
        normalized
            .exp()
            .map_err(|_| DiodeNewtonSolveError::ExactLawArithmetic)?
            - Real::one()
    };
    Ok(diode.saturation_current.clone() * increment)
}

/// Read the exact anode-to-cathode voltage from a validated solver state.
fn diode_voltage_from_unknowns(
    diode: &ShockleyDiode,
    values: &BTreeMap<MnaUnknown, Real>,
) -> Result<Real, DiodeNewtonSolveError> {
    let terminal = |net: &Option<NetId>| match net {
        None => Ok(Real::zero()),
        Some(net) => values
            .get(&MnaUnknown::NetVoltage(net.clone()))
            .cloned()
            .ok_or(DiodeNewtonSolveError::Mna(crate::CircuitError::MissingNet)),
    };
    Ok(terminal(&diode.anode)? - terminal(&diode.cathode)?)
}

/// Resolve the first instance override, falling back to the first named model parameter.
fn diode_parameter(
    instance: &crate::CircuitInstance,
    model: &crate::DeviceModel,
    name: &str,
) -> Option<Real> {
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
        .map(|parameter| parameter.value.clone())
}

/// Choose the larger residual magnitude when strict comparison decides.
fn exact_max_result(current: Real, candidate: Real) -> Result<Real, DiodeNewtonSolveError> {
    match current.predicate_cmp(&candidate) {
        Some(Ordering::Less) => Ok(candidate),
        Some(Ordering::Equal | Ordering::Greater) => Ok(current),
        None => Err(DiodeNewtonSolveError::IndeterminateComparison),
    }
}

/// Test an inclusive exact tolerance and retain an undecided comparison.
fn exact_le(left: &Real, right: &Real) -> Result<bool, DiodeNewtonSolveError> {
    match left.predicate_cmp(right) {
        Some(Ordering::Less | Ordering::Equal) => Ok(true),
        Some(Ordering::Greater) => Ok(false),
        None => Err(DiodeNewtonSolveError::IndeterminateComparison),
    }
}

/// Form a magnitude only after a decided strict sign comparison.
fn exact_abs(value: &Real) -> Result<Real, DiodeNewtonSolveError> {
    match value.predicate_cmp(&Real::zero()) {
        Some(Ordering::Less) => Ok(-value.clone()),
        Some(Ordering::Equal | Ordering::Greater) => Ok(value.clone()),
        None => Err(DiodeNewtonSolveError::IndeterminateComparison),
    }
}

/// Unit boundaries use the ordinary exponential, smaller rational
/// voltages use expm1, and half logarithms retain their exact roots.
/// Check the thermal divisor and saturation scale independently.
#[test]
fn diode_replay_selects_the_increment_after_normalization() {
    let diode = ShockleyDiode {
        component: ComponentId::new("D").unwrap(),
        anode: None,
        cathode: None,
        saturation_current: Real::from(6),
        thermal_voltage: Real::from(2),
    };
    let log_four = Real::from(4).ln().unwrap();
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    for sign in [-1, 1] {
        let voltage = Real::from(sign);
        for v in [&voltage, &(&voltage * Real::from(2))] {
            let current = exact_diode_current(&diode, v).unwrap();
            assert_eq!(current.predicate_sign(), voltage.predicate_sign());
        }
        let expected = if sign > 0 { 6 } else { -3 };
        assert_eq!(
            exact_diode_current(&diode, &(&voltage * &log_four)),
            Ok(Real::from(expected))
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(trace.operation_count("real", "expm1"), 2);
        assert_eq!(trace.operation_count("real", "exp"), 4);
        assert_eq!(
            trace.path_count("real", "exp", "rational-exp-special-form"),
            2
        );
    }
}
