//! Exact discrete-event carriers and deterministic simulation agenda.
//!
//! This module retains scheduling intent and lifecycle evidence independently
//! from the analog solver. Events use exact [`Real`] timestamps and explicit
//! `(time, phase, sequence)` ordering; no tolerance or container iteration
//! order participates in execution.

use crate::predicate::{RealPredicateExt as _, try_sort_by};
use std::cmp::Ordering;
use std::collections::{BTreeMap, VecDeque};
use std::fmt::{Display, Formatter};

use crate::{
    BundleEndpointId, BundleMemberId, Circuit, CircuitEventId, CircuitId, CircuitLibrary,
    ComponentId, NetId, PortId, RandomDrawId, Real, SignalBundleLibrary, SourceWaveform,
    SubcircuitInstanceId, SwitchState,
};

/// Failure to obtain an exactly ordered simulation breakpoint.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExactBreakpointError {
    /// Stable provider identity.
    pub provider: String,
    /// Provider-specific failure detail.
    pub detail: String,
}

impl Display for ExactBreakpointError {
    /// Identify the provider and preserve its diagnostic text.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "breakpoint provider {} failed: {}",
            self.provider, self.detail
        )
    }
}

impl std::error::Error for ExactBreakpointError {}

/// Source of exact discontinuity or event times for transient integration.
pub trait ExactBreakpointProvider {
    /// Stable provider identity used in diagnostics and run evidence.
    fn breakpoint_provider_id(&self) -> String;

    /// Returns the first breakpoint strictly after `time`.
    fn next_breakpoint_after(&self, time: &Real) -> Result<Option<Real>, ExactBreakpointError>;
}

impl ExactBreakpointProvider for SourceWaveform {
    /// Use the shared source-waveform label for all independent sources.
    fn breakpoint_provider_id(&self) -> String {
        "source-waveform".into()
    }

    /// Delegate to the waveform and preserve its error message with the provider label.
    fn next_breakpoint_after(&self, time: &Real) -> Result<Option<Real>, ExactBreakpointError> {
        SourceWaveform::next_breakpoint_after(self, time).map_err(|error| ExactBreakpointError {
            provider: self.breakpoint_provider_id(),
            detail: error.to_string(),
        })
    }
}

/// Four-state digital value retained at mixed-signal boundaries.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LogicValue {
    /// Logic low.
    Low,
    /// Logic high.
    High,
    /// Unknown or conflicting value.
    Unknown,
    /// High-impedance value.
    HighImpedance,
}

/// Deterministic processing phase for simultaneous events.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum CircuitEventPhase {
    /// External stimuli and trace inputs are applied first.
    Stimulus,
    /// Topology-affecting switch and protection changes.
    Topology,
    /// Behavioral work after the analog endpoint has been solved.
    PostSolve,
    /// Threshold and state observations derived from the solved endpoint.
    Detection,
    /// Non-semantic probes and presentation notifications.
    Observation,
}

/// Stable typed address participating in a circuit event.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum CircuitEventTarget {
    /// Whole reusable circuit definition.
    Circuit(
        /// Definition to address in its own scope.
        CircuitId,
    ),
    /// One component in the active circuit scope.
    Component(
        /// Instance component key in the addressed circuit.
        ComponentId,
    ),
    /// One electrical net.
    Net(
        /// Net in the addressed circuit.
        NetId,
    ),
    /// One circuit boundary port.
    Port {
        /// Owning circuit definition.
        circuit: CircuitId,
        /// Boundary port.
        port: PortId,
    },
    /// One member of a directional signal-bundle endpoint.
    BundleMember {
        /// Owning circuit definition.
        circuit: CircuitId,
        /// Bundle endpoint.
        endpoint: BundleEndpointId,
        /// Named bundle member.
        member: BundleMemberId,
    },
    /// Hierarchical child scope.
    Hierarchy(
        /// Instance path from the root. The empty path selects the root itself.
        Vec<SubcircuitInstanceId>,
    ),
    /// Explicit external adapter endpoint.
    External(
        /// Adapter name supplied by the caller. Scheduling rejects blank names.
        String,
    ),
}

/// Serializable value available to typed behavioral events.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum CircuitEventValue {
    /// Exact numeric value.
    Real(
        /// Exact scalar without an implied physical unit.
        Real,
    ),
    /// Signed integer value.
    Integer(
        /// Signed 64-bit field supplied by the behavior.
        i64,
    ),
    /// Boolean value.
    Boolean(
        /// Two-state flag independent of four-state logic.
        bool,
    ),
    /// Four-state logic value.
    Logic(
        /// Logic level, including unknown and high impedance.
        LogicValue,
    ),
    /// Retained text value.
    Text(
        /// Verbatim string. Empty values are allowed.
        String,
    ),
}

/// Closed, serializable circuit-event payload family.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum CircuitEventKind {
    /// Digital value transition.
    DigitalTransition {
        /// Level assigned at the event time.
        value: LogicValue,
    },
    /// Exact independent-source override.
    SourceOverride {
        /// Exact replacement for the independent source value.
        value: Real,
    },
    /// Ideal/controlled switch state change.
    SwitchTransition {
        /// New switch state for the target component.
        state: SwitchState,
    },
    /// Protection device activation or release.
    ProtectionState {
        /// Whether protection is asserted after the transition.
        active: bool,
    },
    /// Timer expiration identified within its behavioral component.
    Timer {
        /// Nonblank timer name chosen by the behavior.
        key: String,
    },
    /// Retained external trace sample.
    TraceSample {
        /// Nonblank channel name retained for replay.
        channel: String,
        /// Exact value at the event time.
        value: Real,
    },
    /// Domain extension with a stable kind and typed fields.
    Behavioral {
        /// Stable behavior-defined kind.
        kind: String,
        /// Deterministically ordered typed fields.
        fields: BTreeMap<String, CircuitEventValue>,
    },
}

/// Auditable cause of a scheduled event.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum CircuitEventCause {
    /// Authored root stimulus or testbench action.
    Authored {
        /// Nonblank caller-supplied origin of the stimulus.
        provenance: String,
    },
    /// Event derived while handling an earlier event.
    Event(
        /// Parent ID supplied by the event handler.
        CircuitEventId,
    ),
    /// Event derived from an exact analog threshold observation.
    AnalogThreshold {
        /// Observed net.
        net: NetId,
        /// Exact threshold.
        threshold: Real,
        /// Whether the triggering transition was rising.
        rising: bool,
    },
    /// Event derived from a reproducible stochastic draw.
    RandomDraw(
        /// Sample ID from the originating stream.
        RandomDrawId,
    ),
    /// Replacement for an obsolete pending event. On directly authored
    /// requests this is a caller claim. Only linked lifecycle records
    /// establish an agenda replacement.
    RescheduledFrom(
        /// Identity of the event superseded by the scheduled replacement.
        CircuitEventId,
    ),
}

/// Proposed event before identity allocation. Scheduling checks retained
/// names, time and phase. Call the validation methods separately for
/// circuit identities and hierarchy paths.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitEventRequest {
    /// Exact absolute simulation time.
    pub time: Real,
    /// Explicit simultaneous-event phase.
    pub phase: CircuitEventPhase,
    /// Optional originating circuit identity.
    pub source: Option<CircuitEventTarget>,
    /// Required destination identity.
    pub target: CircuitEventTarget,
    /// Typed retained payload.
    pub kind: CircuitEventKind,
    /// Retained causal provenance.
    pub cause: CircuitEventCause,
}

/// Circuit- and hierarchy-aware validation problem for an event request.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitEventValidationIssue {
    /// A circuit-qualified address names another circuit.
    WrongCircuit(
        /// Definition referenced instead of the local circuit.
        CircuitId,
    ),
    /// A component address is absent.
    UnknownComponent(
        /// Component absent from the instance list.
        ComponentId,
    ),
    /// A net address is absent.
    UnknownNet(
        /// Net absent from the circuit.
        NetId,
    ),
    /// A boundary-port address is absent.
    UnknownPort(
        /// Missing port on the correct circuit.
        PortId,
    ),
    /// Bundle validation was requested without the corresponding contract library.
    MissingBundleLibrary,
    /// A bundle endpoint is absent from the addressed circuit.
    UnknownBundleEndpoint(
        /// Endpoint absent from the selected circuit in the supplied library.
        BundleEndpointId,
    ),
    /// A bundle endpoint does not expose the addressed member.
    UnknownBundleMember {
        /// Bundle endpoint.
        endpoint: BundleEndpointId,
        /// Requested member.
        member: BundleMemberId,
    },
    /// A hierarchy instance path cannot be followed from the library root.
    UnknownHierarchyPath(
        /// Entire path that failed to resolve from the library root.
        Vec<SubcircuitInstanceId>,
    ),
    /// A source override targets a component without retained source stimulus.
    UnknownSourceStimulus(
        /// Component missing a retained independent source.
        ComponentId,
    ),
}

impl CircuitEventRequest {
    /// Check local addresses on both endpoints, including bundle membership.
    /// Component source overrides additionally need a retained stimulus.
    /// This does not validate hierarchy paths, phase, or payload semantics.
    pub fn validate_against(
        &self,
        circuit: &Circuit,
        bundles: Option<&SignalBundleLibrary>,
    ) -> Vec<CircuitEventValidationIssue> {
        let mut issues = Vec::new();
        if let Some(source) = &self.source {
            validate_target(source, circuit, bundles, &mut issues);
        }
        validate_target(&self.target, circuit, bundles, &mut issues);
        if matches!(self.kind, CircuitEventKind::SourceOverride { .. })
            && let CircuitEventTarget::Component(component) = &self.target
            && !circuit
                .source_stimuli
                .iter()
                .any(|stimulus| stimulus.component == *component)
        {
            issues.push(CircuitEventValidationIssue::UnknownSourceStimulus(
                component.clone(),
            ));
        }
        issues
    }

    /// Follow each hierarchy endpoint from the library root through every
    /// referenced child definition. Other address types are ignored.
    pub fn validate_hierarchy(&self, library: &CircuitLibrary) -> Vec<CircuitEventValidationIssue> {
        let mut issues = Vec::new();
        for target in self.source.iter().chain(std::iter::once(&self.target)) {
            let CircuitEventTarget::Hierarchy(path) = target else {
                continue;
            };
            let mut circuit_id = &library.root;
            let mut valid = true;
            for instance_id in path {
                let Some(circuit) = library
                    .circuits
                    .iter()
                    .find(|circuit| &circuit.id == circuit_id)
                else {
                    valid = false;
                    break;
                };
                let Some(instance) = circuit
                    .subcircuits
                    .iter()
                    .find(|instance| &instance.id == instance_id)
                else {
                    valid = false;
                    break;
                };
                circuit_id = &instance.circuit;
            }
            if !valid
                || !library
                    .circuits
                    .iter()
                    .any(|circuit| &circuit.id == circuit_id)
            {
                issues.push(CircuitEventValidationIssue::UnknownHierarchyPath(
                    path.clone(),
                ));
            }
        }
        issues
    }
}

/// Collect unresolved local references for one endpoint. External
/// names and hierarchy paths have separate admission checks.
fn validate_target(
    target: &CircuitEventTarget,
    circuit: &Circuit,
    bundles: Option<&SignalBundleLibrary>,
    issues: &mut Vec<CircuitEventValidationIssue>,
) {
    match target {
        CircuitEventTarget::Circuit(id) if id != &circuit.id => {
            issues.push(CircuitEventValidationIssue::WrongCircuit(id.clone()));
        }
        CircuitEventTarget::Component(id)
            if !circuit
                .instances
                .iter()
                .any(|instance| &instance.component == id) =>
        {
            issues.push(CircuitEventValidationIssue::UnknownComponent(id.clone()));
        }
        CircuitEventTarget::Net(id) if !circuit.nets.iter().any(|net| &net.id == id) => {
            issues.push(CircuitEventValidationIssue::UnknownNet(id.clone()));
        }
        CircuitEventTarget::Port {
            circuit: owner,
            port,
        } => {
            if owner != &circuit.id {
                issues.push(CircuitEventValidationIssue::WrongCircuit(owner.clone()));
            } else if !circuit.ports.iter().any(|candidate| &candidate.id == port) {
                issues.push(CircuitEventValidationIssue::UnknownPort(port.clone()));
            }
        }
        CircuitEventTarget::BundleMember {
            circuit: owner,
            endpoint,
            member,
        } => {
            if owner != &circuit.id {
                issues.push(CircuitEventValidationIssue::WrongCircuit(owner.clone()));
            } else if let Some(bundles) = bundles {
                let Some(endpoint_contract) = bundles
                    .endpoints
                    .iter()
                    .find(|candidate| &candidate.circuit == owner && &candidate.id == endpoint)
                else {
                    issues.push(CircuitEventValidationIssue::UnknownBundleEndpoint(
                        endpoint.clone(),
                    ));
                    return;
                };
                if !endpoint_contract
                    .ports
                    .iter()
                    .any(|binding| &binding.member == member)
                {
                    issues.push(CircuitEventValidationIssue::UnknownBundleMember {
                        endpoint: endpoint.clone(),
                        member: member.clone(),
                    });
                }
            } else {
                issues.push(CircuitEventValidationIssue::MissingBundleLibrary);
            }
        }
        _ => {}
    }
}

/// One scheduled event with deterministic identity and sequence.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitEvent {
    /// Stable event identity.
    pub id: CircuitEventId,
    /// Exact absolute simulation time.
    pub time: Real,
    /// Explicit simultaneous-event phase.
    pub phase: CircuitEventPhase,
    /// Monotonic tie-break sequence.
    pub sequence: u64,
    /// Optional originating circuit identity.
    pub source: Option<CircuitEventTarget>,
    /// Required destination identity.
    pub target: CircuitEventTarget,
    /// Typed retained payload.
    pub kind: CircuitEventKind,
    /// Retained causal provenance.
    pub cause: CircuitEventCause,
}

impl CircuitEvent {
    /// Move a validated request into a scheduled event. The allocated
    /// ID also breaks ties within a single time and phase.
    fn from_request(id: CircuitEventId, request: CircuitEventRequest) -> Self {
        Self {
            id,
            time: request.time,
            phase: request.phase,
            sequence: id.get(),
            source: request.source,
            target: request.target,
            kind: request.kind,
            cause: request.cause,
        }
    }
}

/// Event lifecycle transition retained by the agenda.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircuitEventLifecycleAction {
    /// Event entered the pending agenda.
    Scheduled,
    /// Pending event was explicitly canceled.
    Canceled,
    /// Event was removed and replaced atomically.
    Rescheduled,
    /// Event was selected for delivery.
    Delivered,
}

/// Replayable event lifecycle evidence.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitEventLifecycleRecord {
    /// Event affected by this transition.
    pub event: CircuitEvent,
    /// Lifecycle action.
    pub action: CircuitEventLifecycleAction,
    /// Replacement ID on a reschedule, predecessor ID on the immediately
    /// following schedule, or absent for an unrelated action.
    pub related: Option<CircuitEventId>,
}

/// Aggregate deterministic agenda counters.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct CircuitEventCounters {
    /// Events successfully scheduled.
    pub scheduled: u64,
    /// Events explicitly canceled without replacement.
    pub canceled: u64,
    /// Atomic event replacements.
    pub rescheduled: u64,
    /// Events selected for delivery.
    pub delivered: u64,
    /// Events accepted through the preordered trace path.
    pub preordered: u64,
    /// Largest pending agenda size.
    pub maximum_pending: usize,
}

/// Lifecycle replay inconsistency.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitEventReplayIssue {
    /// A schedule reused a still-pending identity.
    DuplicateSchedule(
        /// Identity already pending when the schedule was encountered.
        CircuitEventId,
    ),
    /// A cancellation, reschedule, or delivery referenced no pending event.
    UnknownTransition(
        /// Event ID absent from the pending map at removal.
        CircuitEventId,
    ),
    /// Lifecycle evidence for an existing identity changed event content.
    EventContentMismatch(
        /// ID whose removal differs from its scheduled record.
        CircuitEventId,
    ),
    /// Reschedule evidence did not link the old and replacement identities.
    InvalidRescheduleRelation(
        /// Event ID at the broken forward or reverse link.
        CircuitEventId,
    ),
    /// A scheduled ID or sequence disagrees with its zero-based position.
    InvalidSequence(
        /// Event whose ID or tie breaker is inconsistent.
        CircuitEventId,
    ),
    /// The next identity differs from the number of successful schedules.
    NextIdentityMismatch,
    /// The clock precedes a delivery, skips pending work or has the wrong phase.
    ClockMismatch,
    /// A previously delivered event bypassed this earlier priority key.
    InvalidDeliveryOrder(
        /// Event that should already have left the queue.
        CircuitEventId,
    ),
    /// A bulk range is empty, out of bounds, overlapping or out of order,
    /// or refers to a transition other than a direct schedule.
    InvalidPreorderedBatch,
    /// A scheduled event could not have passed request admission.
    InvalidRequest {
        /// Identity of the rejected event.
        event: CircuitEventId,
        /// Text validation failure at the offending field.
        source: CircuitEventAgendaError,
    },
    /// An event, bulk range or clock comparison remained undecided.
    IndeterminateOrder,
    /// Replayed pending events differ from retained agenda state.
    PendingMismatch,
    /// Replayed lifecycle counters differ from retained counters.
    CounterMismatch,
}

/// Exact replay result for retained event lifecycle evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitEventReplayReport {
    /// Problems found during record replay and final snapshot checks.
    pub issues: Vec<CircuitEventReplayIssue>,
    /// Reconstructed pending events in execution order. If replay cannot
    /// order the pending events this is empty. Inspect `issues` first.
    pub pending: Vec<CircuitEvent>,
    /// Recounted transitions. An invalid bulk range leaves the preordered
    /// count at zero and adds a replay issue.
    pub counters: CircuitEventCounters,
}

impl CircuitEventReplayReport {
    /// True if the retained snapshot passed every replay consistency check.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Deterministic fingerprint of retained agenda state and evidence.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitSimulationFingerprint {
    /// Stable fingerprint algorithm identifier.
    pub algorithm: String,
    /// Lowercase hexadecimal fingerprint.
    pub value: String,
}

/// Exact-time scheduling failure.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitEventAgendaError {
    /// Event time cannot be ordered exactly.
    IndeterminateTime,
    /// Event was scheduled before the agenda clock.
    EventInPast,
    /// Advancing the agenda clock would skip a pending event.
    ClockWouldSkipEvent,
    /// A same-time event was scheduled into a phase that has already completed.
    PhaseInPast,
    /// Selected event identity is not pending.
    UnknownEvent(
        /// Identity requested for cancellation or replacement.
        CircuitEventId,
    ),
    /// Preordered requests were not in nondecreasing `(time, phase)` order.
    TraceOutOfOrder {
        /// Zero-based index of the request preceding its immediate predecessor in execution order.
        index: usize,
    },
    /// Event identity space was exhausted.
    IdentityExhausted,
    /// A retained agenda counter was exhausted.
    CounterExhausted,
    /// Retained agenda state violated an internal ordering invariant.
    InconsistentState,
    /// A required retained name or provenance string was blank.
    EmptyRetainedText {
        /// Field path or behavioral key category that failed the nonblank check.
        field: String,
    },
}

impl Display for CircuitEventAgendaError {
    /// Include the offending event, trace position or field when available.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::IndeterminateTime => formatter.write_str("circuit event time is indeterminate"),
            Self::EventInPast => formatter.write_str("cannot schedule a circuit event in the past"),
            Self::ClockWouldSkipEvent => {
                formatter.write_str("cannot advance agenda clock past a pending event")
            }
            Self::PhaseInPast => {
                formatter.write_str("cannot schedule into an already completed same-time phase")
            }
            Self::UnknownEvent(id) => write!(formatter, "unknown pending event {}", id.get()),
            Self::TraceOutOfOrder { index } => {
                write!(
                    formatter,
                    "preordered event trace is out of order at {index}"
                )
            }
            Self::IdentityExhausted => {
                formatter.write_str("circuit event identity space exhausted")
            }
            Self::CounterExhausted => formatter.write_str("circuit event counter exhausted"),
            Self::InconsistentState => formatter.write_str("circuit event agenda is inconsistent"),
            Self::EmptyRetainedText { field } => {
                write!(formatter, "circuit event field {field} must not be blank")
            }
        }
    }
}

impl std::error::Error for CircuitEventAgendaError {}

/// Exact deterministic pending-event agenda with retained lifecycle evidence.
/// The clock may start at any exact time. Events at one time use phase
/// and then allocation order. Successful cancellation and replacement
/// retain their full payloads. History grows with all transitions.
/// Interchange replays the history before exposing an executable agenda.
#[cfg_attr(feature = "interchange", derive(serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitEventAgenda {
    /// Clock after the last advance or delivery.
    now: Real,
    /// Most recently delivered phase at this clock, cleared by a forward advance.
    last_delivered_phase: Option<CircuitEventPhase>,
    /// First unused identity and sequence number.
    next_id: u64,
    /// Live events in strict time, phase and sequence order.
    pending: VecDeque<CircuitEvent>,
    /// Append-only schedule and removal evidence, including replaced events.
    lifecycle: Vec<CircuitEventLifecycleRecord>,
    /// Totals and high-water mark checked against the action history.
    counters: CircuitEventCounters,
    /// Disjoint half-open lifecycle ranges, one per nonempty trace admission.
    #[cfg_attr(feature = "interchange", serde(skip_serializing_if = "Vec::is_empty"))]
    preordered_batches: Vec<std::ops::Range<usize>>,
}

/// Decode into temporary storage so a forged queue cannot drive a session
/// before its lifecycle, clock, identity and ordering checks have run.
#[cfg(feature = "interchange")]
impl<'de> serde::Deserialize<'de> for CircuitEventAgenda {
    /// Reject the snapshot on the first reported replay issue. Histories containing
    /// bulk schedules need the retained ranges to reproduce the preordered tally.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        /// Untrusted agenda fields in serialization order.
        #[derive(serde::Deserialize)]
        #[serde(rename = "CircuitEventAgenda")]
        struct Retained {
            /// Proposed current clock.
            now: Real,
            /// Phase barrier claimed at that clock.
            #[serde(default)]
            last_delivered_phase: Option<CircuitEventPhase>,
            /// Next proposed identity.
            next_id: u64,
            /// Proposed queue in execution order.
            pending: VecDeque<CircuitEvent>,
            /// History to replay before exposing the queue.
            lifecycle: Vec<CircuitEventLifecycleRecord>,
            /// Claimed history totals.
            counters: CircuitEventCounters,
            /// Half-open record ranges for bulk admissions.
            #[serde(default)]
            preordered_batches: Vec<std::ops::Range<usize>>,
        }
        let raw = Retained::deserialize(deserializer)?;
        let agenda = Self {
            now: raw.now,
            last_delivered_phase: raw.last_delivered_phase,
            next_id: raw.next_id,
            pending: raw.pending,
            lifecycle: raw.lifecycle,
            counters: raw.counters,
            preordered_batches: raw.preordered_batches,
        };
        if let Some(issue) = agenda.verify_lifecycle().issues.first() {
            return Err(serde::de::Error::custom(format!(
                "invalid event agenda: {issue:?}"
            )));
        }
        Ok(agenda)
    }
}

/// An event removed or still pending after a delivery must follow the
/// delivered key, even when the later action cancels or replaces it.
fn check_after_delivery(
    event: &CircuitEvent,
    previous: &CircuitEvent,
    issues: &mut Vec<CircuitEventReplayIssue>,
) {
    match compare_event_order(event, previous) {
        Ok(Ordering::Greater) => {}
        Ok(_) => issues.push(CircuitEventReplayIssue::InvalidDeliveryOrder(event.id)),
        Err(_) => issues.push(CircuitEventReplayIssue::IndeterminateOrder),
    }
}

impl CircuitEventAgenda {
    /// Creates an empty agenda at an exact simulation time.
    pub fn new(now: Real) -> Self {
        Self {
            now,
            last_delivered_phase: None,
            next_id: 0,
            pending: VecDeque::new(),
            lifecycle: Vec::new(),
            counters: CircuitEventCounters::default(),
            preordered_batches: Vec::new(),
        }
    }

    /// Returns the exact agenda clock.
    pub fn time(&self) -> &Real {
        &self.now
    }

    /// Returns pending events in deterministic execution order.
    pub fn pending(&self) -> &VecDeque<CircuitEvent> {
        &self.pending
    }

    /// Returns retained lifecycle evidence in action order.
    pub fn lifecycle(&self) -> &[CircuitEventLifecycleRecord] {
        &self.lifecycle
    }

    /// Returns aggregate agenda counters.
    pub fn counters(&self) -> &CircuitEventCounters {
        &self.counters
    }

    /// Returns the next pending event without advancing the agenda.
    pub fn peek(&self) -> Option<&CircuitEvent> {
        self.pending.front()
    }

    /// Advances the exact agenda clock without delivering an event.
    ///
    /// Sessions use this after an analog-only endpoint. Advancing cannot move
    /// backward or skip a pending event.
    pub fn advance_time(&mut self, time: Real) -> Result<(), CircuitEventAgendaError> {
        match time.predicate_cmp(&self.now) {
            Some(Ordering::Less) => return Err(CircuitEventAgendaError::EventInPast),
            Some(Ordering::Equal) => return Ok(()),
            Some(Ordering::Greater) => {}
            None => return Err(CircuitEventAgendaError::IndeterminateTime),
        }
        if let Some(next) = self.pending.front() {
            match next.time.predicate_cmp(&time) {
                Some(Ordering::Less) => {
                    return Err(CircuitEventAgendaError::ClockWouldSkipEvent);
                }
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => return Err(CircuitEventAgendaError::IndeterminateTime),
            }
        }
        self.now = time;
        self.last_delivered_phase = None;
        Ok(())
    }

    /// Insert after all earlier keys, scanning the pending queue in order.
    /// Reject blank required text, an earlier time or completed phase,
    /// exhausted IDs or counters and undecided ordering before mutation.
    pub fn schedule(
        &mut self,
        request: CircuitEventRequest,
    ) -> Result<CircuitEventId, CircuitEventAgendaError> {
        validate_request(&request)?;
        self.validate_future_time(&request.time)?;
        self.validate_future_phase(&request.time, request.phase)?;
        let id = CircuitEventId::new(self.next_id);
        let next_id = self
            .next_id
            .checked_add(1)
            .ok_or(CircuitEventAgendaError::IdentityExhausted)?;
        let scheduled = self
            .counters
            .scheduled
            .checked_add(1)
            .ok_or(CircuitEventAgendaError::CounterExhausted)?;
        let event = CircuitEvent::from_request(id, request);
        let position = self.insertion_position(&event)?;
        self.pending.insert(position, event.clone());
        self.next_id = next_id;
        self.lifecycle.push(CircuitEventLifecycleRecord {
            event,
            action: CircuitEventLifecycleAction::Scheduled,
            related: None,
        });
        self.counters.scheduled = scheduled;
        self.counters.maximum_pending = self.counters.maximum_pending.max(self.pending.len());
        Ok(id)
    }

    /// Atomically appends a trace already sorted by exact time and phase.
    ///
    /// The agenda still validates ordering and merges the trace with existing
    /// pending events. It buffers the trace and a merged queue. A rejected
    /// comparison or request leaves the original queue and history intact.
    /// Each nonempty trace adds one record range for replay of bulk counts.
    pub fn schedule_preordered<I>(
        &mut self,
        requests: I,
    ) -> Result<Vec<CircuitEventId>, CircuitEventAgendaError>
    where
        I: IntoIterator<Item = CircuitEventRequest>,
    {
        let requests = requests.into_iter().collect::<Vec<_>>();
        for (index, request) in requests.iter().enumerate() {
            validate_request(request)?;
            self.validate_future_time(&request.time)?;
            self.validate_future_phase(&request.time, request.phase)?;
            if let Some(previous) = index.checked_sub(1).and_then(|i| requests.get(i))
                && compare_request_order(previous, request)? == Ordering::Greater
            {
                return Err(CircuitEventAgendaError::TraceOutOfOrder { index });
            }
        }
        let count = u64::try_from(requests.len())
            .map_err(|_| CircuitEventAgendaError::IdentityExhausted)?;
        let next_id = self
            .next_id
            .checked_add(count)
            .ok_or(CircuitEventAgendaError::IdentityExhausted)?;
        let scheduled = self
            .counters
            .scheduled
            .checked_add(count)
            .ok_or(CircuitEventAgendaError::CounterExhausted)?;
        let preordered = self
            .counters
            .preordered
            .checked_add(count)
            .ok_or(CircuitEventAgendaError::CounterExhausted)?;
        let mut ids = Vec::with_capacity(requests.len());
        let mut added = VecDeque::with_capacity(requests.len());
        for (offset, request) in requests.into_iter().enumerate() {
            let offset =
                u64::try_from(offset).map_err(|_| CircuitEventAgendaError::IdentityExhausted)?;
            let id = CircuitEventId::new(
                self.next_id
                    .checked_add(offset)
                    .ok_or(CircuitEventAgendaError::IdentityExhausted)?,
            );
            ids.push(id);
            added.push_back(CircuitEvent::from_request(id, request));
        }
        let lifecycle = added
            .iter()
            .cloned()
            .map(|event| CircuitEventLifecycleRecord {
                event,
                action: CircuitEventLifecycleAction::Scheduled,
                related: None,
            })
            .collect::<Vec<_>>();
        let mut existing = self.pending.clone();
        let mut merged = VecDeque::with_capacity(existing.len() + added.len());
        while let (Some(left), Some(right)) = (existing.front(), added.front()) {
            if compare_event_order(left, right)? != Ordering::Greater {
                merged.push_back(
                    existing
                        .pop_front()
                        .ok_or(CircuitEventAgendaError::InconsistentState)?,
                );
            } else {
                merged.push_back(
                    added
                        .pop_front()
                        .ok_or(CircuitEventAgendaError::InconsistentState)?,
                );
            }
        }
        merged.extend(existing);
        merged.extend(added);
        self.next_id = next_id;
        self.pending = merged;
        let start = self.lifecycle.len();
        self.lifecycle.extend(lifecycle);
        if count != 0 {
            self.preordered_batches.push(start..self.lifecycle.len());
        }
        self.counters.scheduled = scheduled;
        self.counters.preordered = preordered;
        self.counters.maximum_pending = self.counters.maximum_pending.max(self.pending.len());
        Ok(ids)
    }

    /// Cancels one pending event and retains the cancellation evidence.
    pub fn cancel(&mut self, id: CircuitEventId) -> Result<CircuitEvent, CircuitEventAgendaError> {
        let index = self
            .pending
            .iter()
            .position(|event| event.id == id)
            .ok_or(CircuitEventAgendaError::UnknownEvent(id))?;
        let canceled = self
            .counters
            .canceled
            .checked_add(1)
            .ok_or(CircuitEventAgendaError::CounterExhausted)?;
        let event = self
            .pending
            .remove(index)
            .ok_or(CircuitEventAgendaError::InconsistentState)?;
        self.lifecycle.push(CircuitEventLifecycleRecord {
            event: event.clone(),
            action: CircuitEventLifecycleAction::Canceled,
            related: None,
        });
        self.counters.canceled = canceled;
        Ok(event)
    }

    /// Validate a replacement on a private copy of the agenda, including
    /// its history. A successful replacement receives a fresh ID and a
    /// `RescheduledFrom` cause in place of the supplied request cause.
    pub fn reschedule(
        &mut self,
        id: CircuitEventId,
        mut replacement: CircuitEventRequest,
    ) -> Result<CircuitEventId, CircuitEventAgendaError> {
        if !self.pending.iter().any(|event| event.id == id) {
            return Err(CircuitEventAgendaError::UnknownEvent(id));
        }
        replacement.cause = CircuitEventCause::RescheduledFrom(id);
        let mut proposed = self.clone();
        let old = proposed.cancel(id)?;
        proposed.counters.canceled -= 1;
        let replacement_id = proposed.schedule(replacement)?;
        proposed.lifecycle.pop();
        proposed.lifecycle.pop();
        let replacement_event = proposed
            .pending
            .iter()
            .find(|event| event.id == replacement_id)
            .ok_or(CircuitEventAgendaError::UnknownEvent(replacement_id))?
            .clone();
        proposed.lifecycle.push(CircuitEventLifecycleRecord {
            event: old,
            action: CircuitEventLifecycleAction::Rescheduled,
            related: Some(replacement_id),
        });
        proposed.lifecycle.push(CircuitEventLifecycleRecord {
            event: replacement_event,
            action: CircuitEventLifecycleAction::Scheduled,
            related: Some(id),
        });
        proposed.counters.rescheduled = proposed
            .counters
            .rescheduled
            .checked_add(1)
            .ok_or(CircuitEventAgendaError::CounterExhausted)?;
        *self = proposed;
        Ok(replacement_id)
    }

    /// Remove the earliest event, advance the clock and set its phase as the
    /// lower bound for new same-time events. An empty queue returns `None`.
    pub fn deliver_next(&mut self) -> Option<CircuitEvent> {
        if self.pending.is_empty() {
            return None;
        }
        let event = self.pending.pop_front()?;
        if self.now.predicate_cmp(&event.time) != Some(Ordering::Equal) {
            self.last_delivered_phase = None;
        }
        self.now = event.time.clone();
        self.last_delivered_phase = Some(event.phase);
        self.lifecycle.push(CircuitEventLifecycleRecord {
            event: event.clone(),
            action: CircuitEventLifecycleAction::Delivered,
            related: None,
        });
        self.counters.delivered = self.counters.delivered.saturating_add(1);
        Some(event)
    }

    /// Produces a deterministic fingerprint of the clock, pending events,
    /// lifecycle evidence, bulk ranges and counters. This diagnostic uses
    /// scalar definitions and two seeded hashes. Repeated references can
    /// expand a shared expression many times. Use replay to check
    /// consistency and a separate authentication mechanism for untrusted data.
    pub fn fingerprint(&self) -> CircuitSimulationFingerprint {
        // Propagate Hyperreal's definition-only debug flag through every
        // event, including numeric payloads and threshold causes.
        let canonical = format!("{self:-?}");
        CircuitSimulationFingerprint {
            algorithm: "fnv1a64-pair-v2".into(),
            value: stable_fingerprint(canonical.as_bytes()),
        }
    }

    /// Replay schedules and removals in action order. Check the identity
    /// sequence, both replacement links, delivery priority, the final clock
    /// and phase, pending payloads, bulk ranges and all counters.
    ///
    /// Every event still pending at a delivery must eventually leave the
    /// queue or remain in the final snapshot. Checking each removal against
    /// the last delivery and the final queue against the clock detects a
    /// skipped predecessor without scanning the queue at every delivery.
    /// Clock advances between actions and the initial time are not logged.
    /// Authenticating the source of the log requires separate evidence.
    /// Replay uses linear scratch storage and O(n log n) key comparisons.
    pub fn verify_lifecycle(&self) -> CircuitEventReplayReport {
        use CircuitEventLifecycleAction as Action;
        use CircuitEventReplayIssue as Issue;
        let mut issues = Vec::new();
        let mut pending = BTreeMap::new();
        let mut replacement = None;
        let mut delivered: Option<&CircuitEvent> = None;
        let mut counters = CircuitEventCounters::default();
        for record in &self.lifecycle {
            let event = &record.event;
            let id = event.id;
            if let Some((old, new)) = replacement.take() {
                if record.action != Action::Scheduled
                    || id != new
                    || record.related != Some(old)
                    || event.cause != CircuitEventCause::RescheduledFrom(old)
                {
                    issues.push(Issue::InvalidRescheduleRelation(old));
                }
            } else if record.action == Action::Scheduled && record.related.is_some() {
                issues.push(Issue::InvalidRescheduleRelation(id));
            }
            if record.action == Action::Scheduled {
                if id.get() != counters.scheduled || event.sequence != id.get() {
                    issues.push(Issue::InvalidSequence(id));
                }
                if let Err(source) = validate_event_text(
                    event.source.as_ref(),
                    &event.target,
                    &event.kind,
                    &event.cause,
                ) {
                    issues.push(Issue::InvalidRequest { event: id, source });
                }
                if pending.insert(id, event).is_some() {
                    issues.push(Issue::DuplicateSchedule(id));
                }
                counters.scheduled += 1;
                counters.maximum_pending = counters.maximum_pending.max(pending.len());
                continue;
            }
            match pending.remove(&id) {
                None => issues.push(Issue::UnknownTransition(id)),
                Some(original) if original != event => issues.push(Issue::EventContentMismatch(id)),
                Some(_) => {}
            }
            if let Some(previous) = delivered {
                check_after_delivery(event, previous, &mut issues);
            }
            if record.action != Action::Rescheduled && record.related.is_some() {
                issues.push(Issue::InvalidRescheduleRelation(id));
            }
            match record.action {
                Action::Canceled => counters.canceled += 1,
                Action::Rescheduled => {
                    counters.rescheduled += 1;
                    match record.related {
                        Some(next) => replacement = Some((id, next)),
                        None => issues.push(Issue::InvalidRescheduleRelation(id)),
                    }
                }
                Action::Delivered => {
                    delivered = Some(event);
                    counters.delivered += 1;
                }
                Action::Scheduled => unreachable!("schedules were handled before removals"),
            }
        }
        if let Some((id, _)) = replacement {
            issues.push(Issue::InvalidRescheduleRelation(id));
        }
        if self.next_id != counters.scheduled {
            issues.push(Issue::NextIdentityMismatch);
        }
        match self.replay_preordered() {
            Ok(count) => counters.preordered = count,
            Err(issue) => issues.push(issue),
        }
        if counters != self.counters {
            issues.push(Issue::CounterMismatch);
        }
        match delivered.map(|event| (event, event.time.predicate_cmp(&self.now))) {
            Some((_, None)) => issues.push(Issue::IndeterminateOrder),
            Some((_, Some(Ordering::Greater))) => issues.push(Issue::ClockMismatch),
            Some((last, Some(Ordering::Equal))) => {
                if self.last_delivered_phase != Some(last.phase) {
                    issues.push(Issue::ClockMismatch);
                }
            }
            _ if self.last_delivered_phase.is_some() => issues.push(Issue::ClockMismatch),
            _ => {}
        }
        let mut replayed: Vec<_> = pending.into_values().collect();
        if try_sort_by(&mut replayed, |left, right| {
            compare_event_order(left, right).ok()
        })
        .is_none()
        {
            issues.push(Issue::IndeterminateOrder);
            replayed.clear();
        } else {
            if let Some(first) = replayed.first() {
                match first.time.predicate_cmp(&self.now) {
                    None => issues.push(Issue::IndeterminateOrder),
                    Some(Ordering::Less) => issues.push(Issue::ClockMismatch),
                    Some(Ordering::Equal) => {
                        if let Some(previous) = delivered {
                            check_after_delivery(first, previous, &mut issues);
                        }
                    }
                    Some(Ordering::Greater) => {}
                }
            }
            if !replayed.iter().copied().eq(self.pending.iter()) {
                issues.push(Issue::PendingMismatch);
            }
        }
        CircuitEventReplayReport {
            issues,
            pending: replayed.into_iter().cloned().collect(),
            counters,
        }
    }

    /// Recount bulk admissions from disjoint nonempty lifecycle ranges.
    /// Each range must contain only ordinary schedules in execution order.
    fn replay_preordered(&self) -> Result<u64, CircuitEventReplayIssue> {
        use CircuitEventReplayIssue as Issue;
        let mut end = 0;
        let mut count = 0;
        for range in &self.preordered_batches {
            if range.start < end || range.is_empty() {
                return Err(Issue::InvalidPreorderedBatch);
            }
            let batch = self
                .lifecycle
                .get(range.clone())
                .ok_or(Issue::InvalidPreorderedBatch)?;
            if batch.iter().any(|record| {
                record.action != CircuitEventLifecycleAction::Scheduled || record.related.is_some()
            }) {
                return Err(Issue::InvalidPreorderedBatch);
            }
            for pair in batch.windows(2) {
                if compare_event_order(&pair[0].event, &pair[1].event)
                    .map_err(|_| Issue::IndeterminateOrder)?
                    != Ordering::Less
                {
                    return Err(Issue::InvalidPreorderedBatch);
                }
            }
            end = range.end;
            count += batch.len() as u64;
        }
        Ok(count)
    }

    /// Allow the current time or a proved later instant. Preserve undecided order.
    fn validate_future_time(&self, time: &Real) -> Result<(), CircuitEventAgendaError> {
        match time.predicate_cmp(&self.now) {
            Some(Ordering::Less) => Err(CircuitEventAgendaError::EventInPast),
            Some(Ordering::Equal) => Ok(()),
            Some(Ordering::Greater) => Ok(()),
            None => Err(CircuitEventAgendaError::IndeterminateTime),
        }
    }

    /// Enforce the phase barrier on events admitted at the current instant.
    fn validate_future_phase(
        &self,
        time: &Real,
        phase: CircuitEventPhase,
    ) -> Result<(), CircuitEventAgendaError> {
        if time.predicate_cmp(&self.now) == Some(Ordering::Equal)
            && self
                .last_delivered_phase
                .is_some_and(|completed| phase < completed)
        {
            return Err(CircuitEventAgendaError::PhaseInPast);
        }
        Ok(())
    }

    /// Return the first strictly later pending key or the queue length.
    /// An undecided comparison aborts insertion.
    fn insertion_position(&self, event: &CircuitEvent) -> Result<usize, CircuitEventAgendaError> {
        for (index, existing) in self.pending.iter().enumerate() {
            if compare_event_order(event, existing)? == Ordering::Less {
                return Ok(index);
            }
        }
        Ok(self.pending.len())
    }
}

impl ExactBreakpointProvider for CircuitEventAgenda {
    /// Identify the agenda as a single provider across all targets.
    fn breakpoint_provider_id(&self) -> String {
        "circuit-event-agenda".into()
    }

    /// Scan the pending queue without delivery. Skip all phases at the query
    /// time and decline if a required time comparison remains open.
    fn next_breakpoint_after(&self, time: &Real) -> Result<Option<Real>, ExactBreakpointError> {
        for event in &self.pending {
            match time.predicate_cmp(&event.time) {
                Some(Ordering::Less) => return Ok(Some(event.time.clone())),
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => {
                    return Err(ExactBreakpointError {
                        provider: self.breakpoint_provider_id(),
                        detail: "event time cannot be ordered exactly".into(),
                    });
                }
            }
        }
        Ok(None)
    }
}

/// Query every provider until a failure or the end. Require candidates
/// strictly after `time` and retain the first representation on proved
/// ties. An empty provider list or no future candidates yields `Ok(None)`.
pub fn earliest_exact_breakpoint_after(
    time: &Real,
    providers: &[&dyn ExactBreakpointProvider],
) -> Result<Option<Real>, ExactBreakpointError> {
    let mut earliest: Option<Real> = None;
    for provider in providers {
        let Some(candidate) = provider.next_breakpoint_after(time)? else {
            continue;
        };
        match candidate.predicate_cmp(time) {
            Some(Ordering::Greater) => {}
            Some(Ordering::Less | Ordering::Equal) => {
                return Err(ExactBreakpointError {
                    provider: provider.breakpoint_provider_id(),
                    detail: "provider returned a breakpoint that is not strictly in the future"
                        .into(),
                });
            }
            None => {
                return Err(ExactBreakpointError {
                    provider: provider.breakpoint_provider_id(),
                    detail: "breakpoint time cannot be ordered exactly".into(),
                });
            }
        }
        match earliest.as_ref() {
            None => earliest = Some(candidate),
            Some(current) => match candidate.predicate_cmp(current) {
                Some(Ordering::Less) => earliest = Some(candidate),
                Some(Ordering::Equal | Ordering::Greater) => {}
                None => {
                    return Err(ExactBreakpointError {
                        provider: provider.breakpoint_provider_id(),
                        detail: "breakpoint candidates cannot be ordered exactly".into(),
                    });
                }
            },
        }
    }
    Ok(earliest)
}

/// Compare trace requests by time and then phase before allocating IDs.
fn compare_request_order(
    left: &CircuitEventRequest,
    right: &CircuitEventRequest,
) -> Result<Ordering, CircuitEventAgendaError> {
    match left.time.predicate_cmp(&right.time) {
        Some(Ordering::Equal) => Ok(left.phase.cmp(&right.phase)),
        Some(ordering) => Ok(ordering),
        None => Err(CircuitEventAgendaError::IndeterminateTime),
    }
}

/// Check required retained text independently of circuit address resolution.
fn validate_request(request: &CircuitEventRequest) -> Result<(), CircuitEventAgendaError> {
    validate_event_text(
        request.source.as_ref(),
        &request.target,
        &request.kind,
        &request.cause,
    )
}

/// Apply the same nonblank checks to incoming requests and retained schedules.
fn validate_event_text(
    source: Option<&CircuitEventTarget>,
    target: &CircuitEventTarget,
    kind: &CircuitEventKind,
    cause: &CircuitEventCause,
) -> Result<(), CircuitEventAgendaError> {
    /// Report the specific field whose trimmed value was empty.
    fn nonblank(value: &str, field: &'static str) -> Result<(), CircuitEventAgendaError> {
        if value.trim().is_empty() {
            Err(CircuitEventAgendaError::EmptyRetainedText {
                field: field.into(),
            })
        } else {
            Ok(())
        }
    }

    if let CircuitEventTarget::External(endpoint) = target {
        nonblank(endpoint, "target.external")?;
    }
    if let Some(CircuitEventTarget::External(endpoint)) = source {
        nonblank(endpoint, "source.external")?;
    }
    match kind {
        CircuitEventKind::Timer { key } => nonblank(key, "kind.timer.key")?,
        CircuitEventKind::TraceSample { channel, .. } => {
            nonblank(channel, "kind.trace_sample.channel")?
        }
        CircuitEventKind::Behavioral { kind, fields } => {
            nonblank(kind, "kind.behavioral.kind")?;
            for field in fields.keys() {
                nonblank(field, "kind.behavioral.field")?;
            }
        }
        _ => {}
    }
    if let CircuitEventCause::Authored { provenance } = cause {
        nonblank(provenance, "cause.authored.provenance")?;
    }
    Ok(())
}

/// Use phase and allocation sequence only for certified equal times.
fn compare_event_order(
    left: &CircuitEvent,
    right: &CircuitEvent,
) -> Result<Ordering, CircuitEventAgendaError> {
    match left.time.predicate_cmp(&right.time) {
        Some(Ordering::Equal) => Ok(left
            .phase
            .cmp(&right.phase)
            .then_with(|| left.sequence.cmp(&right.sequence))),
        Some(ordering) => Ok(ordering),
        None => Err(CircuitEventAgendaError::IndeterminateTime),
    }
}

/// Concatenate two independently seeded 64-bit wrapping hashes in hex.
/// The byte order and formatting of the input are chosen by the caller.
pub(crate) fn stable_fingerprint(bytes: &[u8]) -> String {
    /// XOR each byte into the state and multiply by the 64-bit FNV prime.
    fn fnv(bytes: &[u8], mut state: u64) -> u64 {
        for byte in bytes {
            state ^= u64::from(*byte);
            state = state.wrapping_mul(0x100_0000_01b3);
        }
        state
    }
    let first = fnv(bytes, 0xcbf2_9ce4_8422_2325);
    let second = fnv(bytes, 0x8422_2325_cbf2_9ce4);
    format!("{first:016x}{second:016x}")
}

/// One retained deterministic stochastic sample.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct StochasticSample {
    /// Stable draw identity.
    pub id: RandomDrawId,
    /// Caller-authored purpose or parameter identity.
    pub label: String,
    /// Generator algorithm identifier.
    pub algorithm: String,
    /// Initial stream seed.
    pub seed: u64,
    /// Raw generated bits.
    pub raw: u64,
    /// Exact unit-interval projection.
    pub value: Real,
}

/// Failure to draw from a reproducible stochastic stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StochasticStreamError {
    /// The stable draw-identity space was exhausted.
    IdentityExhausted,
    /// The exact unit-interval projection could not be represented.
    Projection,
    /// Retained stream state and draw evidence did not replay exactly.
    EvidenceMismatch,
}

impl Display for StochasticStreamError {
    /// Distinguish exhausted IDs, failed numeric projection and inconsistent evidence.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::IdentityExhausted => formatter.write_str("stochastic draw identity exhausted"),
            Self::Projection => formatter.write_str("stochastic exact projection failed"),
            Self::EvidenceMismatch => {
                formatter.write_str("stochastic retained evidence failed exact replay")
            }
        }
    }
}

impl std::error::Error for StochasticStreamError {}

/// Explicit reproducible pseudo-random stream with retained draw evidence.
/// Interchange verifies the complete retained sequence before another
/// draw is possible. Labels are caller input and have no independent
/// witness in the generator. This stream is not cryptographically secure.
#[cfg_attr(feature = "interchange", derive(serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct StochasticStream {
    /// Authored seed, including zero before the initial-state substitution.
    seed: u64,
    /// State after the last xor-shift step, before output multiplication.
    state: u64,
    /// First unused sample identity.
    draw_index: u64,
    /// Sample sequence retained for replay from the authored seed.
    samples: Vec<StochasticSample>,
}

/// Restore only streams whose stored continuation agrees with a fresh replay.
#[cfg(feature = "interchange")]
impl<'de> serde::Deserialize<'de> for StochasticStream {
    /// Verify every stored sample, the next identity and the continuation state.
    /// A failed replay becomes a decoder error before the stream is returned.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        /// Unverified state in the serialized field order.
        #[derive(serde::Deserialize)]
        #[serde(rename = "StochasticStream")]
        struct Retained {
            /// Initial seed for replay.
            seed: u64,
            /// Claimed continuation state.
            state: u64,
            /// Claimed next identity.
            draw_index: u64,
            /// Draws to reproduce in order.
            samples: Vec<StochasticSample>,
        }
        let raw = Retained::deserialize(deserializer)?;
        let stream = Self {
            seed: raw.seed,
            state: raw.state,
            draw_index: raw.draw_index,
            samples: raw.samples,
        };
        stream.verify().map_err(serde::de::Error::custom)?;
        Ok(stream)
    }
}

impl StochasticStream {
    /// Stable generator algorithm identifier.
    pub const ALGORITHM: &'static str = "xorshift64star-unit32-v1";

    /// Creates a deterministic stream. A zero seed is mapped to the documented
    /// nonzero initial state `0x9e37_79b9_7f4a_7c15` while retaining seed zero.
    pub fn new(seed: u64) -> Self {
        Self {
            seed,
            state: if seed == 0 {
                0x9e37_79b9_7f4a_7c15
            } else {
                seed
            },
            draw_index: 0,
            samples: Vec::new(),
        }
    }

    /// Returns retained samples in draw order.
    pub fn samples(&self) -> &[StochasticSample] {
        &self.samples
    }

    /// Recompute IDs, algorithm, seed, raw output, exact projection and
    /// continuation state in linear time with one temporary draw at a time.
    /// A matching label is not evidence of the sample's use by a consumer.
    pub fn verify(&self) -> Result<(), StochasticStreamError> {
        let mut state = Self::new(self.seed).state;
        for (index, retained) in self.samples.iter().enumerate() {
            let (next, raw, value) = Self::step(state)?;
            if retained.id.get() != index as u64
                || retained.algorithm != Self::ALGORITHM
                || retained.seed != self.seed
                || retained.raw != raw
                || retained.value != value
            {
                return Err(StochasticStreamError::EvidenceMismatch);
            }
            state = next;
        }
        if state != self.state || self.samples.len() as u64 != self.draw_index {
            return Err(StochasticStreamError::EvidenceMismatch);
        }
        Ok(())
    }

    /// Step the nonzero xorshift state. Multiply with wrapping arithmetic
    /// for the raw word, then divide its high 32 bits by exactly 2^32.
    fn step(mut state: u64) -> Result<(u64, u64, Real), StochasticStreamError> {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        let raw = state.wrapping_mul(0x2545_f491_4f6c_dd1d);
        let unit_bits = raw >> 32;
        let value = (Real::from(unit_bits) / Real::from(1_u64 << 32))
            .map_err(|_| StochasticStreamError::Projection)?;
        Ok((state, raw, value))
    }

    /// Draws one exact value in `[0, 1)` and retains its provenance.
    pub fn draw_unit(
        &mut self,
        label: impl Into<String>,
    ) -> Result<StochasticSample, StochasticStreamError> {
        let next_index = self
            .draw_index
            .checked_add(1)
            .ok_or(StochasticStreamError::IdentityExhausted)?;
        let (state, raw, value) = Self::step(self.state)?;
        let sample = StochasticSample {
            id: RandomDrawId::new(self.draw_index),
            label: label.into(),
            algorithm: Self::ALGORITHM.into(),
            seed: self.seed,
            raw,
            value,
        };
        self.state = state;
        self.draw_index = next_index;
        self.samples.push(sample.clone());
        Ok(sample)
    }
}

/// Named exact breakpoint sequence for traces, topology devices, protection
/// devices, and future coupled-domain adapters.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ExactBreakpointSchedule {
    /// Stable provider identity retained in diagnostics.
    pub provider: String,
    /// Exact times in strictly increasing order. Lookup rechecks all adjacent
    /// pairs because callers and decoders can provide an unvalidated list.
    pub times: Vec<Real>,
}

impl ExactBreakpointSchedule {
    /// Validates and constructs a reusable exact breakpoint schedule.
    pub fn new(
        provider: impl Into<String>,
        times: Vec<Real>,
    ) -> Result<Self, ExactBreakpointError> {
        let provider = provider.into();
        let schedule = Self { provider, times };
        schedule.validate()?;
        Ok(schedule)
    }

    /// Check the current public provider name and every adjacent pair.
    /// A refused comparison carries a separate diagnostic from an inversion.
    fn validate(&self) -> Result<(), ExactBreakpointError> {
        if self.provider.trim().is_empty() {
            return Err(ExactBreakpointError {
                provider: self.provider.clone(),
                detail: "provider identity must not be blank".into(),
            });
        }
        for (index, pair) in self.times.windows(2).enumerate() {
            let reason = match pair[0].predicate_cmp(&pair[1]) {
                Some(Ordering::Less) => continue,
                Some(_) => "breakpoint times must be strictly increasing",
                None => "breakpoint times cannot be ordered exactly",
            };
            return Err(ExactBreakpointError {
                provider: self.provider.clone(),
                detail: format!("{reason} at index {}", index + 1),
            });
        }
        Ok(())
    }
}

impl ExactBreakpointProvider for ExactBreakpointSchedule {
    /// Return the current provider name verbatim.
    fn breakpoint_provider_id(&self) -> String {
        self.provider.clone()
    }

    /// Recheck the public schedule before selecting a future instant. An empty
    /// schedule returns no candidate. Any needed undecided comparison is an error.
    fn next_breakpoint_after(&self, time: &Real) -> Result<Option<Real>, ExactBreakpointError> {
        self.validate()?;
        for candidate in &self.times {
            match candidate.predicate_cmp(time) {
                Some(Ordering::Greater) => return Ok(Some(candidate.clone())),
                Some(Ordering::Less | Ordering::Equal) => {}
                None => {
                    return Err(ExactBreakpointError {
                        provider: self.provider.clone(),
                        detail: "breakpoint time cannot be ordered exactly".into(),
                    });
                }
            }
        }
        Ok(None)
    }
}

/// Pin the two seeded diagnostic hashes independently of event formatting.
#[cfg(test)]
mod tests {
    use super::stable_fingerprint;

    /// Reference vectors use byte XOR followed by multiplication by
    /// 2^40 + 2^8 + 179 modulo 2^64. Include a zero and a high-bit byte.
    #[test]
    fn fingerprint_lanes_use_the_64_bit_multiplier() {
        assert_eq!(stable_fingerprint(b""), "cbf29ce48422232584222325cbf29ce4");
        assert_eq!(
            stable_fingerprint(b"hello"),
            "a430d84680aabd0bb488351e7eb8cbd4"
        );
        assert_eq!(
            stable_fingerprint(&[0, 255]),
            "0831c907b4ea2b60361cbbcb04c18ec9"
        );
    }
}
