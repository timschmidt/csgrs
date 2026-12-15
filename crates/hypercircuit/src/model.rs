//! Exact circuit-domain carriers before solver lowering.
//!
//! Modified Nodal Analysis is the linear equation boundary, but a circuit
//! crate also needs explicit identities for circuits, instances, devices,
//! pins, nets, states, stamps, policies, and certification. This module keeps
//! those facts in circuit-owned structures before any sparse or transient
//! adapter is selected. Primitive floats are not circuit truth, and numeric
//! engines produce proposals that need exact residual replay. Netlist topology,
//! device models, stamps, state, and transient policy remain separate concerns.
//! The crate README collects the supporting SPICE, MNA, and exact-computation
//! references.

use crate::predicate::RealPredicateExt as _;
use std::collections::{BTreeMap, BTreeSet};

use hyperreal::{Real, RealSign};

use crate::{
    AdapterKind, BranchId, BusId, BusSliceId, CircuitError, CircuitId, CircuitInstanceId,
    ComponentId, DeviceModelId, LinearMnaSystem, LinearStamp, NetId, PartRef, PinRef, PortId,
    SubcircuitInstance, SubcircuitInstanceId,
};

/// One electrical connection shared by every terminal bound to this identity.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Net {
    /// Circuit-local key for pin bindings, ports, bus members and stamps.
    pub id: NetId,
    /// Mark the reference potential. Device lowering omits it from the voltage unknowns.
    pub is_ground: bool,
}

/// Ordered collection of nets exposed as one declarative bus.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Bus {
    /// Circuit-local key used by named slices.
    pub id: BusId,
    /// Ordered member nets. Order is part of the authored interface.
    pub nets: Vec<NetId>,
}

/// Ordering applied when exposing a retained subset of a bus.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BusSliceOrder {
    /// Preserve source bus declaration order.
    Forward,
    /// Reverse the selected source bus members.
    Reverse,
}

/// Named retained subset of an ordered bus.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BusSlice {
    /// Stable slice identity in this circuit scope.
    pub id: BusSliceId,
    /// Source bus.
    pub bus: BusId,
    /// Zero-based first selected member in source order.
    pub offset: usize,
    /// Number of selected members.
    pub width: usize,
    /// Exposed member order.
    pub order: BusSliceOrder,
}

impl BusSlice {
    /// Copy the selected range in exposure order. Return `None` for a different
    /// bus ID, zero width, index overflow or an out-of-bounds range. The
    /// caller supplies the bus and is responsible for validating its nets.
    pub fn members(&self, bus: &Bus) -> Option<Vec<NetId>> {
        if self.bus != bus.id || self.width == 0 {
            return None;
        }
        let end = self.offset.checked_add(self.width)?;
        let mut members = bus.nets.get(self.offset..end)?.to_vec();
        if self.order == BusSliceOrder::Reverse {
            members.reverse();
        }
        Some(members)
    }
}

/// Electrical role of a named supply/reference rail.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RailKind {
    /// Positive or negative power distribution rail.
    Power,
    /// Circuit reference/ground rail.
    Ground,
    /// Analog or measurement reference that is not circuit ground.
    Reference,
    /// Bias rail used by analog circuitry.
    AnalogBias,
    /// Source-specific rail role.
    Custom(
        /// Caller-defined role label retained without interpreting its contents.
        String,
    ),
}

/// Exact voltage/current intent attached to one retained net.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct RailIntent {
    /// Declared net carrying the supply or reference.
    pub net: NetId,
    /// Nominal voltage relative to circuit ground/reference.
    pub nominal_voltage: Option<Real>,
    /// Optional current limit. Validation requires a proved positive sign.
    pub max_current: Option<Real>,
    /// Authored electrical role.
    pub kind: RailKind,
}

/// Electrical direction of a circuit boundary port.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PortDirection {
    /// Signal is driven into the circuit.
    Input,
    /// Signal is driven out of the circuit.
    Output,
    /// Signal may be driven in either direction.
    Bidirectional,
    /// Passive terminal with no asserted signal direction.
    Passive,
    /// Terminal that receives power from its peer.
    PowerInput,
    /// Power-producing terminal.
    PowerOutput,
    /// Reference or ground terminal.
    Ground,
}

impl PortDirection {
    /// Returns the direction presented by the opposite endpoint of a connection.
    ///
    /// Signal and power producers/consumers exchange direction. Symmetric
    /// electrical roles remain unchanged.
    pub const fn dual(self) -> Self {
        match self {
            Self::Input => Self::Output,
            Self::Output => Self::Input,
            Self::PowerInput => Self::PowerOutput,
            Self::PowerOutput => Self::PowerInput,
            Self::Bidirectional => Self::Bidirectional,
            Self::Passive => Self::Passive,
            Self::Ground => Self::Ground,
        }
    }

    /// True when `other` can occupy the opposite face of this direction.
    pub fn is_dual_to(self, other: Self) -> bool {
        self.dual() == other
    }
}

/// Logical value shape carried through a circuit boundary.
///
/// Electrical nets remain the authoritative topology. This type records
/// whether a boundary is interpreted as a continuous real signal, a digital
/// logic signal, or a packed bus without coupling every simulator to one
/// runtime representation.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
pub enum PortSignalType {
    /// Continuous scalar signal.
    #[default]
    Real,
    /// Digital scalar signal.
    Logic,
    /// Packed signal collection. `None` retains an intentionally open width.
    Bus {
        /// Optional bit count. Local compatibility compares widths literally.
        width: Option<u32>,
    },
}

impl PortSignalType {
    /// Reject only an explicitly zero bus width. Open widths remain valid.
    pub const fn is_valid(&self) -> bool {
        !matches!(self, Self::Bus { width: Some(0) })
    }
}

/// Explicit logical type declaration for one circuit boundary port.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitPortType {
    /// Existing boundary port.
    pub port: PortId,
    /// Logical signal shape exposed by that port.
    pub signal_type: PortSignalType,
}

/// Named circuit-boundary port tied to one retained net.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitPort {
    /// Stable port id.
    pub id: PortId,
    /// Net exposed through the port.
    pub net: NetId,
    /// Authored electrical direction.
    pub direction: PortDirection,
    /// Whether a parent may omit this port when instantiating the circuit.
    pub optional: bool,
}

/// Pin binding for a circuit instance.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PinBinding {
    /// External or package pin reference.
    pub pin: PinRef,
    /// Net connected to the pin.
    pub net: NetId,
}

/// Circuit instance record.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitInstance {
    /// Local instance key, also used by schematic and placement references.
    pub id: CircuitInstanceId,
    /// Identity for stamps, stimulus lookup and reactive history.
    pub component: ComponentId,
    /// Optional part-library reference.
    pub part: Option<PartRef>,
    /// Device model used by the instance.
    pub model: DeviceModelId,
    /// Pin-to-net bindings.
    pub pins: Vec<PinBinding>,
    /// Exact instance parameters, such as R/L/C/source values.
    pub parameters: Vec<CircuitParameter>,
}

/// Exact circuit parameter with provenance text.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitParameter {
    /// Exact lookup key used by the device model.
    pub name: String,
    /// Model coefficient before any module substitution.
    pub value: Real,
    /// Unit label.
    pub unit: String,
    /// Caller-provided provenance, without authentication.
    pub source: String,
}

/// Exact parameter target controlled by a reusable circuit-module parameter.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum CircuitModuleParameterTarget {
    /// One parameter retained directly on a child component instance.
    InstanceParameter {
        /// Local instance identity.
        instance: CircuitInstanceId,
        /// Existing instance-parameter name.
        parameter: String,
    },
    /// One parameter retained on a reusable device model.
    ModelParameter {
        /// Local device-model identity.
        model: DeviceModelId,
        /// Existing model-parameter name.
        parameter: String,
    },
    /// Forward the exact value into a nested subcircuit module parameter.
    SubcircuitParameter {
        /// Local nested subcircuit instance.
        instance: SubcircuitInstanceId,
        /// Parameter declared by that instance's child circuit.
        parameter: String,
    },
}

/// Declared exact interface parameter for a reusable circuit definition.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitModuleParameter {
    /// Stable name used by parent instances.
    pub name: String,
    /// Exact value used when a parent supplies no override.
    pub default: Real,
    /// Required unit shared by every target.
    pub unit: String,
    /// Default-value provenance.
    pub source: String,
    /// Explicit local parameters or nested interface parameters controlled.
    pub targets: Vec<CircuitModuleParameterTarget>,
}

/// Exact parent-authored override of one declared child-module parameter.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitModuleParameterOverride {
    /// Parameter name declared by the referenced child circuit.
    pub parameter: String,
    /// Exact replacement value.
    pub value: Real,
    /// Parent/editor/package provenance.
    pub source: String,
}

/// One exact point in a piecewise-linear independent-source waveform.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SourceWaveformPoint {
    /// Exact simulation time.
    pub time: Real,
    /// Exact source value at `time`.
    pub value: Real,
}

/// Declarative time dependence for an independent voltage or current source.
///
/// Piecewise-linear values are held constant before the first point and after
/// the last point. Adjacent points must have strictly increasing exact times.
/// Pulse trains repeat indefinitely after their delay and retain exact
/// rise/high/fall timing rather than expanding cycles into sampled points.
/// Analytic sine and exponential sources retain their authored parameters and
/// evaluate through hyperreal rather than sampled float tables.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum SourceWaveform {
    /// A retained constant source, useful when no scalar model parameter exists.
    Constant(
        /// Value at every time, without any scheduled transition.
        Real,
    ),
    /// An ideal discontinuous step: `initial` before `at`, then `final_value`.
    Step {
        /// Value strictly before the transition.
        initial: Real,
        /// Value at and after the transition.
        final_value: Real,
        /// Exact transition time.
        at: Real,
    },
    /// Linear interpolation between exact points with endpoint-value holding.
    PiecewiseLinear {
        /// Nonempty points in strictly increasing exact-time order.
        points: Vec<SourceWaveformPoint>,
    },
    /// A periodic SPICE-style pulse train with an implicit low interval.
    Pulse {
        /// Value before `delay` and outside the rise/high/fall interval.
        low_value: Real,
        /// Value at the top of the pulse.
        high_value: Real,
        /// Nonnegative time before the first pulse begins.
        delay: Real,
        /// Nonnegative linear rise duration. Zero produces an ideal edge.
        rise_time: Real,
        /// Nonnegative duration held at `high_value`.
        high_time: Real,
        /// Nonnegative linear fall duration. Zero produces an ideal edge.
        fall_time: Real,
        /// Strictly positive repetition period. It must be at least the sum of
        /// `rise_time`, `high_time`, and `fall_time`.
        period: Real,
    },
    /// A delayed, optionally damped SPICE-style sinusoid.
    Sine {
        /// Constant source offset.
        offset: Real,
        /// Peak sinusoidal excursion from `offset`.
        amplitude: Real,
        /// Nonnegative frequency in cycles per simulation-time unit.
        frequency: Real,
        /// Nonnegative time before oscillation and damping begin.
        delay: Real,
        /// Nonnegative exponential damping coefficient.
        damping: Real,
        /// Exact initial phase in degrees.
        phase_degrees: Real,
    },
    /// A SPICE-style exponential rise followed by an exponential return.
    Exponential {
        /// Value before `rise_delay`.
        initial: Real,
        /// Asymptotic value approached after `rise_delay`.
        pulsed: Real,
        /// Nonnegative rise onset.
        rise_delay: Real,
        /// Strictly positive rise time constant.
        rise_time_constant: Real,
        /// Fall onset, exactly no earlier than `rise_delay`.
        fall_delay: Real,
        /// Strictly positive fall time constant.
        fall_time_constant: Real,
    },
}

/// Component-addressed independent-source stimulus.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SourceStimulus {
    /// Stable component identity of a voltage or current source instance.
    pub component: ComponentId,
    /// Retained exact waveform.
    pub waveform: SourceWaveform,
}

/// MOSFET channel polarity.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MosfetPolarity {
    /// N-channel device with positive normalized gate/drain voltages.
    NChannel,
    /// P-channel device with negative physical gate/drain voltages.
    PChannel,
}

/// Device model family.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DeviceModelKind {
    /// Linear conductance or reciprocal of a positive resistance.
    Resistor,
    /// DC open circuit or a positive-capacitance transient companion.
    Capacitor,
    /// DC short or a positive-inductance transient companion.
    Inductor,
    /// Independent current source.
    CurrentSource,
    /// Independent voltage source.
    VoltageSource,
    /// Voltage-controlled current source with two output and two control pins.
    ControlledSource,
    /// Two-terminal Shockley diode.
    Diode,
    /// Three-terminal Shichman-Hodges MOSFET with the body tied to source.
    Mosfet {
        /// N-channel or P-channel law orientation.
        polarity: MosfetPolarity,
        /// Model pin serving as drain.
        drain: PinRef,
        /// Model pin serving as gate.
        gate: PinRef,
        /// Model pin serving as source and body reference.
        source: PinRef,
    },
    /// Explicit placeholder for nonlinear devices.
    NonlinearPlaceholder,
    /// Source-specific model kind.
    Custom(
        /// Caller-defined role label retained without interpreting its contents.
        String,
    ),
}

/// Electrical class of a modeled device pin for pre-layout ERC.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PinElectricalKind {
    /// High-impedance signal input.
    Input,
    /// Actively driven signal output.
    Output,
    /// Signal pin that can both drive and receive.
    Bidirectional,
    /// Passive terminal, such as a resistor lead.
    Passive,
    /// Supply input.
    PowerInput,
    /// Supply source or regulator output.
    PowerOutput,
    /// Open-collector or open-drain output.
    OpenCollector,
    /// Open-emitter or open-source output.
    OpenEmitter,
    /// Intentionally unconnected package terminal.
    NotConnected,
}

/// One named pin in a reusable device model.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DevicePin {
    /// Stable logical/package pin reference.
    pub pin: PinRef,
    /// Electrical class used by ERC.
    pub kind: PinElectricalKind,
    /// Whether an instance may omit this pin binding.
    pub optional: bool,
}

/// Device model definition.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceModel {
    /// Key selected by each instance of this reusable device.
    pub id: DeviceModelId,
    /// Model kind.
    pub kind: DeviceModelKind,
    /// Declared pin order, used for terminal orientation during lowering.
    pub pins: Vec<DevicePin>,
    /// Defaults consulted when a matching instance parameter is absent.
    pub parameters: Vec<CircuitParameter>,
}

/// Exact circuit state value.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitState {
    /// Caller-selected label for a reported scalar state.
    pub name: String,
    /// Scalar retained before any display conversion.
    pub value: Real,
    /// Unit label.
    pub unit: String,
}

/// Transient integration policy.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TransientPolicy {
    /// DC or static solve, no transient companion model.
    Static,
    /// Trapezoidal companion model.
    Trapezoidal,
    /// Retained Gear/BDF request. The native companion solver supports order one.
    GearBdf {
        /// Requested integration order. Other orders are retained for adapters.
        order: u8,
    },
    /// IDA-style DAE adapter boundary.
    IdaDaeAdapter,
}

/// Producer-specific summary. Inspect the underlying report for proof
/// scope, unresolved predicates and resource limits.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitCertificationReport {
    /// Producer's textual outcome, without an enforced vocabulary.
    pub status: String,
    /// Ordered diagnostic labels selected by the producer.
    pub evidence: Vec<String>,
}

/// Structural problem found while validating a declarative circuit graph.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitValidationIssue {
    /// Two nets share one stable id.
    DuplicateNet(
        /// Net key repeated in the local declaration list.
        NetId,
    ),
    /// More than one net was marked as the reference ground.
    MultipleGroundNets,
    /// Two buses share one stable id.
    DuplicateBus(
        /// Repeated bus identity.
        BusId,
    ),
    /// A bus has no member nets.
    EmptyBus(
        /// Bus requiring at least one member.
        BusId,
    ),
    /// A bus references a net absent from the circuit.
    UnknownBusNet {
        /// Bus containing the unresolved reference.
        bus: BusId,
        /// Missing member identity.
        net: NetId,
    },
    /// A bus contains the same member net more than once.
    DuplicateBusNet {
        /// Bus containing the repetition.
        bus: BusId,
        /// Member selected more than once.
        net: NetId,
    },
    /// Two named slices share one identity.
    DuplicateBusSlice(
        /// Repeated local slice name.
        BusSliceId,
    ),
    /// A slice references a bus absent from the circuit.
    UnknownBusSliceBus {
        /// Slice being resolved.
        slice: BusSliceId,
        /// Missing source bus identity.
        bus: BusId,
    },
    /// A slice is empty, overflows, or extends beyond its source bus.
    InvalidBusSliceRange(
        /// Slice whose selected range cannot be resolved.
        BusSliceId,
    ),
    /// More than one rail-intent record targets the same net.
    DuplicateRailIntent(
        /// Net with conflicting rail declarations.
        NetId,
    ),
    /// A rail-intent record references an absent net.
    UnknownRailNet(
        /// Missing net named by the rail.
        NetId,
    ),
    /// A ground rail and the net's ground marker disagree.
    GroundRailMismatch(
        /// Net whose ground marker and role disagree.
        NetId,
    ),
    /// Maximum rail current was proved nonpositive.
    InvalidRailCurrent(
        /// Net with a zero or negative current limit.
        NetId,
    ),
    /// Strict predicates could not establish the sign of the maximum current.
    IndeterminateRailCurrent(
        /// Net whose limit still needs a sign proof.
        NetId,
    ),
    /// Two boundary ports share one stable id.
    DuplicatePort(
        /// Repeated local boundary identifier.
        PortId,
    ),
    /// A boundary port references a net absent from the circuit.
    UnknownPortNet {
        /// Port exposing the missing net.
        port: PortId,
        /// Unresolved net identity.
        net: NetId,
    },
    /// A port-type declaration references no boundary port.
    UnknownPortTypeDeclaration(
        /// Absent port named by the type declaration.
        PortId,
    ),
    /// A boundary port has more than one type declaration.
    DuplicatePortTypeDeclaration(
        /// Port with multiple explicit signal types.
        PortId,
    ),
    /// A packed-bus declaration has an explicit zero width.
    InvalidPortSignalType(
        /// Port declaring a zero-width bus.
        PortId,
    ),
    /// Two boundary ports exposing one net declare incompatible logical types.
    IncompatiblePortSignalTypes {
        /// Net shared by the boundary ports.
        net: NetId,
        /// Signal type on the first port exposing the net.
        first: PortSignalType,
        /// Conflicting type on the later port.
        second: PortSignalType,
    },
    /// Two device models share one stable id.
    DuplicateDeviceModel(
        /// Repeated model identifier.
        DeviceModelId,
    ),
    /// A MOSFET's D/G/S roles are duplicated or absent from its model pins.
    InvalidMosfetTerminals(
        /// Model requiring three distinct declared terminals.
        DeviceModelId,
    ),
    /// A device model declares one pin more than once.
    DuplicateDeviceModelPin {
        /// Device declaring the repeated pin.
        model: DeviceModelId,
        /// Duplicated logical terminal.
        pin: PinRef,
    },
    /// Two instances share one stable instance id.
    DuplicateInstance(
        /// Repeated local instance name.
        CircuitInstanceId,
    ),
    /// Distinct instances or scopes share one component identity used by stamps.
    DuplicateComponent(
        /// Repeated key for simulation stamps and source lookup.
        ComponentId,
    ),
    /// Two child circuit instances share one identity in a circuit scope.
    DuplicateSubcircuitInstance(
        /// Repeated local child instance name.
        SubcircuitInstanceId,
    ),
    /// A child circuit binding references a parent net absent from the circuit.
    UnknownSubcircuitParentNet {
        /// Child whose binding escapes the parent scope.
        instance: SubcircuitInstanceId,
        /// Missing parent-side net.
        net: NetId,
    },
    /// A child circuit port is bound more than once.
    DuplicateSubcircuitPortBinding {
        /// Local child reference.
        instance: SubcircuitInstanceId,
        /// Child port bound more than once.
        port: PortId,
    },
    /// A simulation stamp references a net absent from its circuit scope.
    UnknownStampNet {
        /// Stamp owner.
        component: ComponentId,
        /// Explicit terminal absent from the local net list.
        net: NetId,
    },
    /// Two voltage-source stamps declare one branch-current identity.
    DuplicateStampBranch(
        /// Branch unknown introduced by more than one stamp.
        BranchId,
    ),
    /// An instance references a device model absent from the circuit.
    UnknownInstanceModel {
        /// Instance requiring the missing definition.
        instance: CircuitInstanceId,
        /// Requested model key.
        model: DeviceModelId,
    },
    /// An instance binds a pin absent from its device model.
    UnknownInstancePin {
        /// Instance with an extra binding.
        instance: CircuitInstanceId,
        /// Bound pin missing from its model.
        pin: PinRef,
    },
    /// An instance omits a required device-model pin.
    MissingRequiredInstancePin {
        /// Instance with an incomplete interface.
        instance: CircuitInstanceId,
        /// Required model terminal without a binding.
        pin: PinRef,
    },
    /// An instance binds one physical/logical pin more than once.
    DuplicateInstancePin {
        /// Instance containing the repeated binding.
        instance: CircuitInstanceId,
        /// Terminal assigned more than once.
        pin: PinRef,
    },
    /// An instance pin references a net absent from the circuit.
    UnknownInstanceNet {
        /// Instance containing the dangling binding.
        instance: CircuitInstanceId,
        /// Bound terminal.
        pin: PinRef,
        /// Missing net at that terminal.
        net: NetId,
    },
    /// More than one retained source stimulus targets the same component.
    DuplicateSourceStimulus(
        /// Component receiving multiple waveforms.
        ComponentId,
    ),
    /// A source stimulus targets no circuit instance.
    UnknownSourceStimulusComponent(
        /// Waveform target with no local instance.
        ComponentId,
    ),
    /// A source stimulus targets a device other than an independent source.
    InvalidSourceStimulusTarget(
        /// Target whose model cannot supply independent stimulus.
        ComponentId,
    ),
    /// A piecewise-linear source stimulus has no points.
    EmptySourceWaveform(
        /// Component missing its piecewise-linear knots.
        ComponentId,
    ),
    /// Piecewise-linear source times are not exactly and strictly increasing.
    NonIncreasingSourceWaveformTime(
        /// Source with a proved knot tie or reversal.
        ComponentId,
    ),
    /// A pulse source has negative timing, a nonpositive period,
    /// or active durations longer than its period.
    InvalidPulseSourceWaveform(
        /// Source whose durations or period violate the pulse contract.
        ComponentId,
    ),
    /// A sine source has negative frequency, delay, or damping.
    InvalidSineSourceWaveform(
        /// Source with a negative oscillation or envelope parameter.
        ComponentId,
    ),
    /// An exponential source has invalid delay ordering or nonpositive time constants.
    InvalidExponentialSourceWaveform(
        /// Source with invalid onsets or time constants.
        ComponentId,
    ),
    /// No decision was available for a waveform constraint.
    UnresolvedSourceTiming {
        /// Component addressed by the retained stimulus.
        component: ComponentId,
        /// Waveform diagnostic from the same check used by sampling and breakpoints.
        error: crate::SourceWaveformEvaluationError,
    },
    /// Two module-interface parameters share one name.
    DuplicateModuleParameter(
        /// Repeated name on this definition.
        String,
    ),
    /// A module parameter has blank metadata or no targets.
    InvalidModuleParameter(
        /// Authored name, possibly blank.
        String,
    ),
    /// A target occurs more than once, even within a single declaration.
    DuplicateModuleParameterTarget(
        /// Parameter destination selected more than once.
        CircuitModuleParameterTarget,
    ),
    /// A module parameter references an absent local object or parameter.
    UnknownModuleParameterTarget {
        /// Module interface requesting substitution.
        parameter: String,
        /// Missing local object or parameter.
        target: CircuitModuleParameterTarget,
    },
    /// A direct target's existing unit disagrees with its module interface.
    ModuleParameterUnitMismatch {
        /// Module parameter requesting substitution.
        parameter: String,
        /// Direct destination of the value.
        target: CircuitModuleParameterTarget,
        /// Unit required by the interface.
        expected: String,
        /// Unit found at the destination.
        actual: String,
    },
    /// One child instance overrides the same parameter more than once.
    DuplicateSubcircuitParameterOverride {
        /// Child receiving the overrides.
        instance: SubcircuitInstanceId,
        /// Child parameter supplied more than once.
        parameter: String,
    },
    /// A child parameter override has a blank name or provenance label.
    InvalidSubcircuitParameterOverride {
        /// Child with incomplete override metadata.
        instance: SubcircuitInstanceId,
        /// Authored parameter name, possibly blank.
        parameter: String,
    },
    /// Authored manual stamps could become stale after module parameter substitution.
    ModuleParametersWithManualStamps,
}

/// Replayable structural validation of a declarative circuit graph.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitValidationReport {
    /// Issues grouped by validation pass, in declaration order within each pass.
    pub issues: Vec<CircuitValidationIssue>,
}

impl CircuitValidationReport {
    /// Keep unresolved scalar proofs visible even alongside structural failures.
    pub(crate) fn has_unresolved(&self) -> bool {
        self.issues.iter().any(|issue| {
            matches!(
                issue,
                CircuitValidationIssue::IndeterminateRailCurrent(_)
                    | CircuitValidationIssue::UnresolvedSourceTiming { .. }
            )
        })
    }

    /// True when the checks found neither a violation nor an unresolved bound.
    /// This snapshot cannot validate later edits or guarantee a solvable system.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Exact MNA problem package.
#[derive(Clone, Debug, PartialEq)]
pub struct MnaProblem {
    /// Non-ground nets in voltage-unknown order. Stamps use `None` for ground.
    pub nets: Vec<NetId>,
    /// Exact linear stamps.
    pub stamps: Vec<LinearStamp>,
}

/// Circuit graph before solver lowering. Builders append in order without
/// checking uniqueness, references or numerical domains. Validate again
/// after public-field edits or deserialization. Manual stamps remain
/// independent of device bindings and generated stamps.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct Circuit {
    /// Local definition key used by hierarchical references.
    pub id: CircuitId,
    /// Declared connections in assembly order, including any ground.
    pub nets: Vec<Net>,
    /// Ordered named buses over retained nets.
    pub buses: Vec<Bus>,
    /// Named retained subsets of buses.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub bus_slices: Vec<BusSlice>,
    /// Supply/reference intent attached to retained nets.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub rails: Vec<RailIntent>,
    /// Named boundary ports for hierarchical composition.
    pub ports: Vec<CircuitPort>,
    /// Explicit non-default logical types for boundary ports.
    ///
    /// Undeclared ports are continuous [`PortSignalType::Real`] signals,
    /// preserving the meaning of designs authored before typed interfaces.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub port_types: Vec<CircuitPortType>,
    /// Exact public parameters for reusable circuit instantiation.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub module_parameters: Vec<CircuitModuleParameter>,
    /// Reusable local models addressed by instance model IDs.
    pub device_models: Vec<DeviceModel>,
    /// Local parts with ordered bindings and parameter overrides.
    pub instances: Vec<CircuitInstance>,
    /// Time-dependent intent for independent voltage and current sources.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub source_stimuli: Vec<SourceStimulus>,
    /// Reusable child-circuit instances in this circuit scope.
    pub subcircuits: Vec<SubcircuitInstance>,
    /// Manual equations consumed by [`Self::linear_mna_system`].
    pub stamps: Vec<LinearStamp>,
    /// Selected discretization or external solver boundary.
    pub transient_policy: TransientPolicy,
    /// Adapter family selected or proposed for this circuit.
    pub adapter_policy: AdapterKind,
}

impl Circuit {
    /// Index local net identities and check the single-reference convention.
    pub(crate) fn validate_nets(
        &self,
        issues: &mut Vec<CircuitValidationIssue>,
    ) -> BTreeSet<NetId> {
        let mut net_ids = BTreeSet::new();
        let mut ground_count = 0_usize;
        for net in &self.nets {
            if !net_ids.insert(net.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateNet(net.id.clone()));
            }
            ground_count += usize::from(net.is_ground);
        }
        if ground_count > 1 {
            issues.push(CircuitValidationIssue::MultipleGroundNets);
        }

        net_ids
    }

    /// Check boundary names, declared types and their underlying net references
    /// independently of device data and unfinished hierarchy edges.
    pub(crate) fn validate_ports(
        &self,
        net_ids: &BTreeSet<NetId>,
        issues: &mut Vec<CircuitValidationIssue>,
    ) {
        let mut port_ids = BTreeSet::new();
        for port in &self.ports {
            if !port_ids.insert(port.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicatePort(port.id.clone()));
            }
            if !net_ids.contains(&port.net) {
                issues.push(CircuitValidationIssue::UnknownPortNet {
                    port: port.id.clone(),
                    net: port.net.clone(),
                });
            }
        }
        let mut typed_ports = BTreeSet::new();
        for declaration in &self.port_types {
            if !port_ids.contains(&declaration.port) {
                issues.push(CircuitValidationIssue::UnknownPortTypeDeclaration(
                    declaration.port.clone(),
                ));
            }
            if !typed_ports.insert(declaration.port.clone()) {
                issues.push(CircuitValidationIssue::DuplicatePortTypeDeclaration(
                    declaration.port.clone(),
                ));
            }
            if !declaration.signal_type.is_valid() {
                issues.push(CircuitValidationIssue::InvalidPortSignalType(
                    declaration.port.clone(),
                ));
            }
        }
        self.check_port_types(|net| net, &mut BTreeMap::new(), issues);
    }

    /// Check every boundary against the first signal shape seen on the same
    /// mapped net. Hierarchy uses this before dropping internal child ports.
    pub(crate) fn check_port_types<'a>(
        &'a self,
        mapped: impl Fn(&'a NetId) -> &'a NetId,
        net_types: &mut BTreeMap<NetId, PortSignalType>,
        issues: &mut Vec<CircuitValidationIssue>,
    ) {
        for port in &self.ports {
            let net = mapped(&port.net);
            let signal_type = self.port_signal_type(&port.id);
            match net_types.get(net) {
                Some(first) if first != &signal_type => {
                    issues.push(CircuitValidationIssue::IncompatiblePortSignalTypes {
                        net: net.clone(),
                        first: first.clone(),
                        second: signal_type,
                    });
                }
                Some(_) => {}
                None => {
                    net_types.insert(net.clone(), signal_type);
                }
            }
        }
    }

    /// Creates an empty circuit with explicit transient and adapter policy.
    pub fn new(
        id: CircuitId,
        transient_policy: TransientPolicy,
        adapter_policy: AdapterKind,
    ) -> Self {
        Self {
            id,
            nets: Vec::new(),
            buses: Vec::new(),
            bus_slices: Vec::new(),
            rails: Vec::new(),
            ports: Vec::new(),
            port_types: Vec::new(),
            module_parameters: Vec::new(),
            device_models: Vec::new(),
            instances: Vec::new(),
            source_stimuli: Vec::new(),
            subcircuits: Vec::new(),
            stamps: Vec::new(),
            transient_policy,
            adapter_policy,
        }
    }

    /// Append a connection. Validation permits at most one marked ground.
    pub fn with_net(mut self, net: Net) -> Self {
        self.nets.push(net);
        self
    }

    /// Append a bus. Validation requires distinct declared nets and a nonempty list.
    pub fn with_bus(mut self, bus: Bus) -> Self {
        self.buses.push(bus);
        self
    }

    /// Store a slice by range and source ID, without copying member nets.
    pub fn with_bus_slice(mut self, slice: BusSlice) -> Self {
        self.bus_slices.push(slice);
        self
    }

    /// Append a rail record. Voltage is intent and does not stamp a voltage source.
    pub fn with_rail(mut self, rail: RailIntent) -> Self {
        self.rails.push(rail);
        self
    }

    /// Expose a net to parent circuits using a local port identity.
    pub fn with_port(mut self, port: CircuitPort) -> Self {
        self.ports.push(port);
        self
    }

    /// Append an explicit signal type. Two declarations for one port fail validation.
    pub fn with_port_type(mut self, port_type: CircuitPortType) -> Self {
        self.port_types.push(port_type);
        self
    }

    /// Returns one boundary port's logical type.
    ///
    /// Use the first explicit declaration. Return continuous real when
    /// none exists, even for an unknown port. Check membership separately.
    pub fn port_signal_type(&self, port: &PortId) -> PortSignalType {
        self.port_types
            .iter()
            .find(|candidate| &candidate.port == port)
            .map(|candidate| candidate.signal_type.clone())
            .unwrap_or_default()
    }

    /// Append a module parameter. Validation checks direct target units.
    /// Library validation checks forwarded parameters in child definitions.
    pub fn with_module_parameter(mut self, parameter: CircuitModuleParameter) -> Self {
        self.module_parameters.push(parameter);
        self
    }

    /// Append a reusable model without resolving instances or checking parameters.
    pub fn with_device_model(mut self, model: DeviceModel) -> Self {
        self.device_models.push(model);
        self
    }

    /// Append a local instance. Model and pin references are checked by [`Self::validate`].
    pub fn with_instance(mut self, instance: CircuitInstance) -> Self {
        self.instances.push(instance);
        self
    }

    /// Append a stimulus. A validated component accepts at most one such
    /// waveform and its values override the scalar source parameter.
    pub fn with_source_stimulus(mut self, stimulus: SourceStimulus) -> Self {
        self.source_stimuli.push(stimulus);
        self
    }

    /// Append a child reference. A circuit library must resolve its definition.
    pub fn with_subcircuit(mut self, instance: SubcircuitInstance) -> Self {
        self.subcircuits.push(instance);
        self
    }

    /// Connects an instance pin to a retained circuit net.
    ///
    /// Check the net first, then the first matching instance and any prior
    /// binding. On failure leave the circuit unchanged. The model need not
    /// exist yet. [`Self::validate`] checks pin declarations. This operation
    /// leaves manual stamps untouched, even if they now describe stale wiring.
    pub fn connect_pin(
        &mut self,
        instance: &CircuitInstanceId,
        pin: PinRef,
        net: &NetId,
    ) -> crate::CircuitResult<()> {
        if !self.nets.iter().any(|candidate| &candidate.id == net) {
            return Err(CircuitError::MissingConnectionNet);
        }
        let target = self
            .instances
            .iter_mut()
            .find(|candidate| &candidate.id == instance)
            .ok_or(CircuitError::MissingInstance)?;
        if target.pins.iter().any(|binding| binding.pin == pin) {
            return Err(CircuitError::DuplicatePinBinding);
        }
        target.pins.push(PinBinding {
            pin,
            net: net.clone(),
        });
        Ok(())
    }

    /// Check local IDs, connectivity, bus ranges, port shapes, model pins,
    /// rail limits, stimulus domains, parent bindings and manual stamp references.
    /// Unresolved scalar predicates block admission. Validation does not expand
    /// the hierarchy, solve equations or establish device parameter sufficiency.
    /// Working sets and issue lists grow with the input without a byte cap.
    pub fn validate(&self) -> CircuitValidationReport {
        let mut issues = Vec::new();
        let net_ids = self.validate_nets(&mut issues);

        let mut bus_ids = BTreeSet::new();
        for bus in &self.buses {
            if !bus_ids.insert(bus.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateBus(bus.id.clone()));
            }
            if bus.nets.is_empty() {
                issues.push(CircuitValidationIssue::EmptyBus(bus.id.clone()));
            }
            let mut members = BTreeSet::new();
            for net in &bus.nets {
                if !net_ids.contains(net) {
                    issues.push(CircuitValidationIssue::UnknownBusNet {
                        bus: bus.id.clone(),
                        net: net.clone(),
                    });
                }
                if !members.insert(net.clone()) {
                    issues.push(CircuitValidationIssue::DuplicateBusNet {
                        bus: bus.id.clone(),
                        net: net.clone(),
                    });
                }
            }
        }

        let buses = self
            .buses
            .iter()
            .map(|bus| (bus.id.clone(), bus))
            .collect::<std::collections::BTreeMap<_, _>>();
        let mut slice_ids = BTreeSet::new();
        for slice in &self.bus_slices {
            if !slice_ids.insert(slice.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateBusSlice(slice.id.clone()));
            }
            let Some(bus) = buses.get(&slice.bus) else {
                issues.push(CircuitValidationIssue::UnknownBusSliceBus {
                    slice: slice.id.clone(),
                    bus: slice.bus.clone(),
                });
                continue;
            };
            if slice.members(bus).is_none() {
                issues.push(CircuitValidationIssue::InvalidBusSliceRange(
                    slice.id.clone(),
                ));
            }
        }

        let ground_net = self
            .nets
            .iter()
            .find(|net| net.is_ground)
            .map(|net| &net.id);
        let mut rail_nets = BTreeSet::new();
        for rail in &self.rails {
            if !rail_nets.insert(rail.net.clone()) {
                issues.push(CircuitValidationIssue::DuplicateRailIntent(
                    rail.net.clone(),
                ));
            }
            if !net_ids.contains(&rail.net) {
                issues.push(CircuitValidationIssue::UnknownRailNet(rail.net.clone()));
            }
            let declares_ground = rail.kind == RailKind::Ground;
            let is_ground = ground_net == Some(&rail.net);
            if declares_ground != is_ground {
                issues.push(CircuitValidationIssue::GroundRailMismatch(rail.net.clone()));
            }
            if let Some(current) = &rail.max_current {
                match current.predicate_sign() {
                    Some(RealSign::Positive) => {}
                    Some(_) => {
                        issues.push(CircuitValidationIssue::InvalidRailCurrent(rail.net.clone()))
                    }
                    None => issues.push(CircuitValidationIssue::IndeterminateRailCurrent(
                        rail.net.clone(),
                    )),
                }
            }
        }

        self.validate_ports(&net_ids, &mut issues);

        let mut model_ids = BTreeSet::new();
        for model in &self.device_models {
            if !model_ids.insert(model.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateDeviceModel(
                    model.id.clone(),
                ));
            }
            let mut pins = BTreeSet::new();
            for pin in &model.pins {
                if !pins.insert(pin.pin.clone()) {
                    issues.push(CircuitValidationIssue::DuplicateDeviceModelPin {
                        model: model.id.clone(),
                        pin: pin.pin.clone(),
                    });
                }
            }
            let invalid_mosfet_terminals = match &model.kind {
                DeviceModelKind::Mosfet {
                    drain,
                    gate,
                    source,
                    ..
                } => {
                    drain == gate
                        || drain == source
                        || gate == source
                        || !pins.contains(drain)
                        || !pins.contains(gate)
                        || !pins.contains(source)
                }
                _ => false,
            };
            if invalid_mosfet_terminals {
                issues.push(CircuitValidationIssue::InvalidMosfetTerminals(
                    model.id.clone(),
                ));
            }
        }

        let mut instance_ids = BTreeSet::new();
        let mut component_ids = BTreeSet::new();
        for instance in &self.instances {
            if !instance_ids.insert(instance.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateInstance(
                    instance.id.clone(),
                ));
            }
            if !component_ids.insert(instance.component.clone()) {
                issues.push(CircuitValidationIssue::DuplicateComponent(
                    instance.component.clone(),
                ));
            }
            let model = self
                .device_models
                .iter()
                .find(|candidate| candidate.id == instance.model);
            if !model_ids.contains(&instance.model) {
                issues.push(CircuitValidationIssue::UnknownInstanceModel {
                    instance: instance.id.clone(),
                    model: instance.model.clone(),
                });
            }
            let mut pins = BTreeSet::new();
            for binding in &instance.pins {
                if !pins.insert(binding.pin.clone()) {
                    issues.push(CircuitValidationIssue::DuplicateInstancePin {
                        instance: instance.id.clone(),
                        pin: binding.pin.clone(),
                    });
                }
                if !net_ids.contains(&binding.net) {
                    issues.push(CircuitValidationIssue::UnknownInstanceNet {
                        instance: instance.id.clone(),
                        pin: binding.pin.clone(),
                        net: binding.net.clone(),
                    });
                }
                if model.is_some_and(|model| {
                    !model
                        .pins
                        .iter()
                        .any(|candidate| candidate.pin == binding.pin)
                }) {
                    issues.push(CircuitValidationIssue::UnknownInstancePin {
                        instance: instance.id.clone(),
                        pin: binding.pin.clone(),
                    });
                }
            }
            if let Some(model) = model {
                for pin in model.pins.iter().filter(|pin| !pin.optional) {
                    if !instance.pins.iter().any(|binding| binding.pin == pin.pin) {
                        issues.push(CircuitValidationIssue::MissingRequiredInstancePin {
                            instance: instance.id.clone(),
                            pin: pin.pin.clone(),
                        });
                    }
                }
            }
        }

        let mut stimulus_components = BTreeSet::new();
        for stimulus in &self.source_stimuli {
            if !stimulus_components.insert(stimulus.component.clone()) {
                issues.push(CircuitValidationIssue::DuplicateSourceStimulus(
                    stimulus.component.clone(),
                ));
            }
            if let Err(error) = stimulus.waveform.validate_timing() {
                use crate::SourceWaveformEvaluationError as Error;
                let component = stimulus.component.clone();
                issues.push(match error {
                    Error::Empty => CircuitValidationIssue::EmptySourceWaveform(component),
                    Error::NonIncreasingTimes => {
                        CircuitValidationIssue::NonIncreasingSourceWaveformTime(component)
                    }
                    Error::InvalidPulseTiming => {
                        CircuitValidationIssue::InvalidPulseSourceWaveform(component)
                    }
                    Error::InvalidSineTiming => {
                        CircuitValidationIssue::InvalidSineSourceWaveform(component)
                    }
                    Error::InvalidExponentialTiming => {
                        CircuitValidationIssue::InvalidExponentialSourceWaveform(component)
                    }
                    error => CircuitValidationIssue::UnresolvedSourceTiming { component, error },
                });
            }
            let Some(instance) = self
                .instances
                .iter()
                .find(|instance| instance.component == stimulus.component)
            else {
                issues.push(CircuitValidationIssue::UnknownSourceStimulusComponent(
                    stimulus.component.clone(),
                ));
                continue;
            };
            let Some(model) = self
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
            else {
                continue;
            };
            if !matches!(
                model.kind,
                DeviceModelKind::CurrentSource | DeviceModelKind::VoltageSource
            ) {
                issues.push(CircuitValidationIssue::InvalidSourceStimulusTarget(
                    stimulus.component.clone(),
                ));
            }
        }

        let mut subcircuit_ids = BTreeSet::new();
        for instance in &self.subcircuits {
            if !subcircuit_ids.insert(instance.id.clone()) {
                issues.push(CircuitValidationIssue::DuplicateSubcircuitInstance(
                    instance.id.clone(),
                ));
            }
            let mut ports = BTreeSet::new();
            for binding in &instance.ports {
                if !net_ids.contains(&binding.net) {
                    issues.push(CircuitValidationIssue::UnknownSubcircuitParentNet {
                        instance: instance.id.clone(),
                        net: binding.net.clone(),
                    });
                }
                if !ports.insert(binding.port.clone()) {
                    issues.push(CircuitValidationIssue::DuplicateSubcircuitPortBinding {
                        instance: instance.id.clone(),
                        port: binding.port.clone(),
                    });
                }
            }
            let mut overrides = BTreeSet::new();
            for parameter in &instance.parameter_overrides {
                if !overrides.insert(parameter.parameter.clone()) {
                    issues.push(
                        CircuitValidationIssue::DuplicateSubcircuitParameterOverride {
                            instance: instance.id.clone(),
                            parameter: parameter.parameter.clone(),
                        },
                    );
                }
                if parameter.parameter.trim().is_empty() || parameter.source.trim().is_empty() {
                    issues.push(CircuitValidationIssue::InvalidSubcircuitParameterOverride {
                        instance: instance.id.clone(),
                        parameter: parameter.parameter.clone(),
                    });
                }
            }
        }

        let mut module_parameter_names = BTreeSet::new();
        let mut module_parameter_targets = BTreeSet::new();
        for parameter in &self.module_parameters {
            if !module_parameter_names.insert(parameter.name.clone()) {
                issues.push(CircuitValidationIssue::DuplicateModuleParameter(
                    parameter.name.clone(),
                ));
            }
            if parameter.name.trim().is_empty()
                || parameter.unit.trim().is_empty()
                || parameter.source.trim().is_empty()
                || parameter.targets.is_empty()
            {
                issues.push(CircuitValidationIssue::InvalidModuleParameter(
                    parameter.name.clone(),
                ));
            }
            for target in &parameter.targets {
                if !module_parameter_targets.insert(target.clone()) {
                    issues.push(CircuitValidationIssue::DuplicateModuleParameterTarget(
                        target.clone(),
                    ));
                }
                let existing = match target {
                    CircuitModuleParameterTarget::InstanceParameter {
                        instance,
                        parameter,
                    } => self
                        .instances
                        .iter()
                        .find(|candidate| &candidate.id == instance)
                        .and_then(|instance| {
                            instance
                                .parameters
                                .iter()
                                .find(|candidate| candidate.name == *parameter)
                        }),
                    CircuitModuleParameterTarget::ModelParameter { model, parameter } => self
                        .device_models
                        .iter()
                        .find(|candidate| &candidate.id == model)
                        .and_then(|model| {
                            model
                                .parameters
                                .iter()
                                .find(|candidate| candidate.name == *parameter)
                        }),
                    CircuitModuleParameterTarget::SubcircuitParameter { instance, .. } => {
                        if self
                            .subcircuits
                            .iter()
                            .any(|candidate| &candidate.id == instance)
                        {
                            continue;
                        }
                        None
                    }
                };
                let Some(existing) = existing else {
                    issues.push(CircuitValidationIssue::UnknownModuleParameterTarget {
                        parameter: parameter.name.clone(),
                        target: target.clone(),
                    });
                    continue;
                };
                if existing.unit != parameter.unit {
                    issues.push(CircuitValidationIssue::ModuleParameterUnitMismatch {
                        parameter: parameter.name.clone(),
                        target: target.clone(),
                        expected: parameter.unit.clone(),
                        actual: existing.unit.clone(),
                    });
                }
            }
        }
        if !self.module_parameters.is_empty() && !self.stamps.is_empty() {
            issues.push(CircuitValidationIssue::ModuleParametersWithManualStamps);
        }

        let mut branches = BTreeSet::new();
        for stamp in &self.stamps {
            let (component, stamp_nets, branch) = match stamp {
                LinearStamp::Conductance {
                    component,
                    pos,
                    neg,
                    ..
                }
                | LinearStamp::CurrentSource {
                    component,
                    pos,
                    neg,
                    ..
                }
                | LinearStamp::Companion {
                    component,
                    pos,
                    neg,
                    ..
                } => (component, vec![pos, neg], None),
                LinearStamp::VoltageSource {
                    component,
                    branch,
                    pos,
                    neg,
                    ..
                } => (component, vec![pos, neg], Some(branch)),
                LinearStamp::Vccs {
                    component,
                    pos,
                    neg,
                    ctrl_pos,
                    ctrl_neg,
                    ..
                } => (component, vec![pos, neg, ctrl_pos, ctrl_neg], None),
            };
            for net in stamp_nets.into_iter().filter_map(Option::as_ref) {
                if !net_ids.contains(net) {
                    issues.push(CircuitValidationIssue::UnknownStampNet {
                        component: component.clone(),
                        net: net.clone(),
                    });
                }
            }
            if let Some(branch) = branch
                && !branches.insert(branch.clone())
            {
                issues.push(CircuitValidationIssue::DuplicateStampBranch(branch.clone()));
            }
        }

        CircuitValidationReport { issues }
    }

    /// Append a manual equation independently of the device model list.
    pub fn with_stamp(mut self, stamp: LinearStamp) -> Self {
        self.stamps.push(stamp);
        self
    }

    /// Assemble manual stamps with non-ground voltage unknowns in net order.
    /// Both `None` and the unique marked ground refer to zero volts. Reject
    /// multiple grounds, duplicate unknowns, ground names reused as voltage
    /// unknowns and missing terminals. Other graph validation is skipped.
    pub fn linear_mna_system(&self) -> crate::CircuitResult<LinearMnaSystem> {
        let mut ground = None;
        let mut nets = Vec::with_capacity(self.nets.len());
        for net in &self.nets {
            if net.is_ground {
                if ground.replace(&net.id).is_some() {
                    return Err(CircuitError::MultipleGroundNets);
                }
            } else {
                nets.push(net.id.clone());
            }
        }
        LinearMnaSystem::assemble(nets, &self.stamps, ground)
    }
}

impl MnaProblem {
    /// Clone the net order and assemble the supplied equations. Dense matrix
    /// storage grows quadratically in the number of voltage and branch
    /// unknowns. Duplicate unknowns or unknown terminals fail assembly.
    pub fn to_linear_system(&self) -> crate::CircuitResult<LinearMnaSystem> {
        LinearMnaSystem::from_stamps(self.nets.clone(), &self.stamps)
    }
}
