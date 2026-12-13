//! Named voltage terminals, interface groups and source-defined part aspects.
//! A terminal belongs to a variant. An interface stores terminal IDs in supplied
//! order. Graph lookup and electrical compatibility are handled by [`crate::PartGraph`].

use std::sync::Arc;

use hyperreal::Real;

use crate::{PartsError, PartsResult, PinFunction, SourceRef, TerminalId};

/// Aspect of a part, such as package, symbol, body, tool head, or material region.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PartAspect {
    /// Aspect handle.
    pub handle: String,
    /// Aspect kind.
    pub kind: AspectKind,
}

/// Part-aspect family.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AspectKind {
    /// EDA symbol aspect.
    Symbol,
    /// Footprint/package aspect.
    Package,
    /// Mechanical body aspect.
    Body,
    /// Electrical interface aspect.
    Electrical,
    /// Thermal interface aspect.
    Thermal,
    /// Tool/process aspect.
    Tool,
    /// Source-specific aspect.
    Custom(
        /// Source-specific aspect classification.
        String,
    ),
}

/// Electrical polarity class used by safe-connection queries.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ElectricalPolarity {
    /// Ground or common return.
    Ground,
    /// Positive or negative supply rail.
    Power,
    /// Signal terminal.
    Signal,
    /// Passive or mechanically constrained terminal.
    Passive,
    /// The supplied facts establish no general electrical connection class.
    Unknown,
}

/// Interface family for a group of terminals.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum InterfaceKind {
    /// PCB symbol/footprint electrical interface.
    Electrical,
    /// Mechanical mating interface.
    Mechanical,
    /// Fluidic interface.
    Fluid,
    /// Optical interface.
    Optical,
    /// Custom source-specific interface kind.
    Custom(
        /// Source-specific interface family.
        String,
    ),
}

/// Closed voltage interval for a terminal. Creating or editing the public
/// fields directly leaves the `min <= max` invariant to the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct VoltageEnvelope {
    /// Minimum supported voltage.
    pub min: Real,
    /// Maximum supported voltage.
    pub max: Real,
}

/// Classification supplied when the terminal was authored or imported.
#[derive(Clone, Debug, PartialEq)]
enum TerminalClass {
    /// An explicitly authored polarity.
    Polarity(
        /// Connection class supplied by the caller.
        ElectricalPolarity,
    ),
    /// An imported role with the package source that supplied or omitted it.
    PackagePin {
        /// Role as supplied, including a label or explicit unknown.
        function: PinFunction,
        /// One source shared by the pins of an imported package.
        source: Arc<SourceRef>,
    },
}

/// A named terminal on a variant.
#[derive(Clone, Debug, PartialEq)]
pub struct Terminal {
    /// Identifier used by the owning variant for terminal lookup.
    id: TerminalId,
    /// Display label supplied by the source.
    name: String,
    /// Classification used by the graph when deciding a terminal connection.
    class: TerminalClass,
    /// Closed power-rail bounds when supplied. Absence leaves power-to-power overlap unknown.
    voltage: Option<VoltageEnvelope>,
}

/// A grouped interface on a variant.
#[derive(Clone, Debug, PartialEq)]
pub struct Interface {
    /// Display label supplied by the source.
    name: String,
    /// Source classification of the grouped interface.
    kind: InterfaceKind,
    /// Source-ordered terminal references, including any duplicates.
    terminals: Vec<TerminalId>,
}

/// Port on an interface.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Port {
    /// Port handle.
    pub handle: String,
    /// Terminal ids exposed by this port.
    pub terminals: Vec<TerminalId>,
}

/// Semantic role of a terminal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TerminalRole {
    /// Package pin.
    Pin,
    /// PCB pad.
    Pad,
    /// Lead or wire.
    Lead,
    /// Mounting/mechanical terminal.
    Mounting,
    /// Thermal pad or sink.
    Thermal,
    /// Source-specific role.
    Custom(
        /// Source-specific role label.
        String,
    ),
}

/// Package pin metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pin {
    /// Pin terminal id.
    pub terminal: TerminalId,
    /// Pin number/name.
    pub name: String,
}

/// Footprint pad metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pad {
    /// Pad terminal id.
    pub terminal: TerminalId,
    /// Pad number/name.
    pub name: String,
}

/// Lead metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Lead {
    /// Lead terminal id.
    pub terminal: TerminalId,
    /// Lead description.
    pub description: String,
}

/// Mounting hole metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Hole {
    /// Hole handle.
    pub handle: String,
    /// Grid or drill descriptor.
    pub descriptor: String,
}

/// Mounting feature metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MountingFeature {
    /// Feature handle.
    pub handle: String,
    /// Feature descriptor.
    pub descriptor: String,
}

/// Material region handle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MaterialRegion {
    /// Region handle owned by a downstream crate or importer.
    pub handle: String,
    /// Material label or requirement.
    pub material: String,
}

/// Reference designator class.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ReferenceDesignatorClass {
    /// Resistor.
    R,
    /// Capacitor.
    C,
    /// Inductor.
    L,
    /// Diode.
    D,
    /// Integrated circuit.
    U,
    /// Connector.
    J,
    /// Mechanical part.
    M,
    /// Source-specific prefix.
    Custom(
        /// Literal designator prefix.
        String,
    ),
}

/// Construct a source-labelled aspect.
impl PartAspect {
    /// Pair the source handle, which may be empty, with its aspect classification.
    pub fn new(handle: impl Into<String>, kind: AspectKind) -> Self {
        Self {
            handle: handle.into(),
            kind,
        }
    }
}

/// Validate and compare exact terminal voltage intervals.
impl VoltageEnvelope {
    /// Construct a closed interval, including a singleton, when strict comparison
    /// proves `min <= max`. A reversed or unresolved ordering returns
    /// [`PartsError::InvalidVoltageEnvelope`].
    pub fn new(min: Real, max: Real) -> PartsResult<Self> {
        match crate::predicate::compare(&min, &max) {
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => Ok(Self { min, max }),
            Some(std::cmp::Ordering::Greater) | None => Err(PartsError::InvalidVoltageEnvelope),
        }
    }

    /// Compare the current endpoints under strict policy. A proved reversal yields
    /// `None`. Otherwise, a proved gap yields `Some(false)`, even when another
    /// comparison is unresolved. A proved intersection, including contact, yields
    /// `Some(true)`. An undecided intersection yields `None`.
    pub fn overlaps(&self, other: &Self) -> Option<bool> {
        crate::predicate::closed_intervals_overlap(&self.min, &self.max, &other.min, &other.max)
            .ok()
            .flatten()
    }
}

/// Construct and inspect the terminal data used by graph queries.
impl Terminal {
    /// Creates a terminal with optional voltage metadata.
    pub fn new(
        id: TerminalId,
        name: impl Into<String>,
        polarity: ElectricalPolarity,
        voltage: Option<VoltageEnvelope>,
    ) -> Self {
        Self {
            id,
            name: name.into(),
            class: TerminalClass::Polarity(polarity),
            voltage,
        }
    }

    /// Store the package source's role assertion and any validated voltage bounds.
    pub(crate) fn from_package_pin(
        id: TerminalId,
        name: String,
        function: PinFunction,
        source: Arc<SourceRef>,
        voltage: Option<VoltageEnvelope>,
    ) -> Self {
        Self {
            id,
            name,
            class: TerminalClass::PackagePin { function, source },
            voltage,
        }
    }

    /// Borrow the role and source supplied by package intake. An imported pin with an
    /// omitted function retains [`PinFunction::Unknown`]. A polarity-only terminal returns `None`.
    pub fn pin_function(&self) -> Option<(&PinFunction, &SourceRef)> {
        match &self.class {
            TerminalClass::PackagePin { function, source } => Some((function, source)),
            TerminalClass::Polarity(_) => None,
        }
    }

    /// Returns the terminal id.
    pub const fn id(&self) -> &TerminalId {
        &self.id
    }

    /// Returns the display name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Return the authored class or the general connection class justified by the
    /// package role. Differential pins have signal polarity and carry their pair label
    /// in [`Self::pin_function`]. Shield, thermal, custom, no-connect and unspecified
    /// roles supply no general polarity.
    pub const fn polarity(&self) -> ElectricalPolarity {
        match &self.class {
            TerminalClass::Polarity(polarity) => *polarity,
            TerminalClass::PackagePin { function, .. } => match function {
                PinFunction::Power => ElectricalPolarity::Power,
                PinFunction::Ground => ElectricalPolarity::Ground,
                PinFunction::Digital
                | PinFunction::Analog
                | PinFunction::Reset
                | PinFunction::Test
                | PinFunction::Differential(_) => ElectricalPolarity::Signal,
                PinFunction::NoConnect
                | PinFunction::Thermal
                | PinFunction::Shield
                | PinFunction::Custom(_)
                | PinFunction::Unknown => ElectricalPolarity::Unknown,
            },
        }
    }

    /// Returns the voltage envelope, if known.
    pub const fn voltage(&self) -> Option<&VoltageEnvelope> {
        self.voltage.as_ref()
    }
}

/// Store an interface and borrow its source-provided terminal group.
impl Interface {
    /// Store the supplied class and terminal IDs in order. Membership in a variant
    /// and uniqueness of terminal IDs are the caller’s responsibility.
    pub fn new(name: impl Into<String>, kind: InterfaceKind, terminals: Vec<TerminalId>) -> Self {
        Self {
            name: name.into(),
            kind,
            terminals,
        }
    }

    /// Returns the interface name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the interface kind.
    pub const fn kind(&self) -> &InterfaceKind {
        &self.kind
    }

    /// Returns terminal ids in this interface.
    pub fn terminals(&self) -> &[TerminalId] {
        &self.terminals
    }
}
