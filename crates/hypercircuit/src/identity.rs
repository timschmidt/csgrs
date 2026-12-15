//! Distinct names for circuit, schematic, board and package references, plus event and draw sequence numbers.
//! Text identities compare and order by their exact UTF-8 contents. Name uniqueness
//! and resolution in a particular design are checked by the consuming model.

use crate::{CircuitError, CircuitResult};

/// Admit all nonempty names, preserving whitespace, case and Unicode verbatim.
fn identity_text(text: String) -> CircuitResult<String> {
    if text.is_empty() {
        Err(CircuitError::EmptyIdentifier)
    } else {
        Ok(text)
    }
}

/// Encode a nonterminal name in a slash-delimited output identity. Escape
/// percent first so a literal escape sequence stays distinct from a delimiter.
/// Escape the final field too when paths have variable depth.
pub(crate) fn identity_segment(name: &str) -> std::borrow::Cow<'_, str> {
    if name.contains(['%', '/']) {
        name.replace('%', "%25").replace('/', "%2F").into()
    } else {
        name.into()
    }
}

#[cfg(feature = "interchange")]
/// Encode each UTF-8 byte as two lowercase hex digits for paths and editor keys.
pub(crate) fn hex_component(value: &str) -> String {
    let mut encoded = String::with_capacity(value.len() * 2);
    for byte in value.as_bytes() {
        use std::fmt::Write as _;
        write!(&mut encoded, "{byte:02x}").expect("writing to String cannot fail");
    }
    encoded
}

/// Read the string field of an identity newtype and apply its constructor's admission rule.
#[cfg(feature = "interchange")]
fn deserialize_identity_text<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<String, D::Error> {
    let text = <String as serde::Deserialize>::deserialize(deserializer)?;
    identity_text(text).map_err(serde::de::Error::custom)
}

/// Define a distinct reference type whose constructor and interchange reader admit the same names.
macro_rules! id_type {
    ($name:ident, $role:literal) => {
        #[doc = $role]
        #[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
        #[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
        pub struct $name(
            /// Verbatim nonempty text used for identity, ordering and interchange.
            #[cfg_attr(
                feature = "interchange",
                serde(deserialize_with = "deserialize_identity_text")
            )]
            String,
        );

        impl $name {
            /// Retain the exact name or return [`CircuitError::EmptyIdentifier`] for empty input.
            pub fn new(value: impl Into<String>) -> CircuitResult<Self> {
                identity_text(value.into()).map(Self)
            }

            /// Borrow the original name, including any whitespace or qualified path characters.
            pub fn as_str(&self) -> &str {
                &self.0
            }
        }
    };
}

id_type!(
    NetId,
    "Logical electrical net used by connectivity, simulation and PCB routing."
);
id_type!(
    BranchId,
    "Electrical branch referenced by circuit equations and branch observations."
);
id_type!(
    ComponentId,
    "Component identity shared by physical intent, stamps and simulation results."
);
id_type!(
    PartRef,
    "Part reference used in component selection and assembly records."
);
id_type!(
    CircuitId,
    "Circuit definition or root circuit named in a retained design."
);
id_type!(
    CircuitInstanceId,
    "Instance of a device model, referenced by bindings, placement and schematic symbols."
);
id_type!(
    PinRef,
    "Logical pin name used in a device model, an instance binding or a physical pad map."
);
id_type!(
    DeviceModelId,
    "Device model definition referenced by circuit instances."
);
id_type!(BusId, "Ordered group of electrical nets in a circuit.");
id_type!(BusSliceId, "Named selection of lanes within a bus.");
id_type!(
    SignalBundleId,
    "Named signal-bundle definition shared by typed endpoints."
);
id_type!(
    BundleMemberId,
    "Member of a signal bundle addressed by modports and endpoint mappings."
);
id_type!(
    ModportId,
    "Directional view of the members of a signal bundle."
);
id_type!(
    BundleEndpointId,
    "Endpoint binding a bundle and modport to the design."
);
id_type!(
    PortId,
    "Circuit port referenced by hierarchical bindings and schematic port placements."
);
id_type!(
    BoardId,
    "Physical board design referenced by layout, panel instances and exchange."
);
id_type!(
    LandPatternId,
    "Footprint definition selected by a component placement."
);
id_type!(
    LandPatternGraphicId,
    "Graphic primitive identified within a footprint."
);
id_type!(
    PadId,
    "Physical pad within a footprint, used by pin maps and terminal references."
);
id_type!(
    RouteId,
    "Authored or generated copper route referenced by tuning and routing evidence."
);
id_type!(
    ViaId,
    "Plated or unplated via feature named in a board layout."
);
id_type!(
    ZoneId,
    "Copper zone referenced by pour, stitching and fabrication evidence."
);
id_type!(
    KeepoutId,
    "Board keepout named in clearance and routing diagnostics."
);
id_type!(
    NetClassId,
    "Design-rule class that assigns electrical and physical routing constraints."
);
id_type!(
    ViaStyleId,
    "Named via construction selected by routing rules."
);
id_type!(
    DifferentialPairId,
    "Coupled positive and negative nets referenced by routing and tuning constraints."
);
id_type!(
    SubcircuitInstanceId,
    "Instance of a reusable circuit definition in a hierarchy."
);
id_type!(
    SchematicSymbolDefinitionId,
    "Reusable schematic symbol definition referenced by placed symbols."
);
id_type!(SchematicSymbolId, "Placed symbol in a schematic drawing.");
id_type!(
    SchematicWireId,
    "Wire in the schematic layout and its presentation data."
);
id_type!(
    SchematicLabelId,
    "Text label retained in a schematic layout."
);
id_type!(SchematicSheetId, "Sheet in a hierarchical schematic.");
id_type!(
    SchematicSheetPortId,
    "Port exposed by a named schematic sheet."
);
id_type!(
    SchematicSheetLinkId,
    "Link between schematic sheet interfaces."
);
id_type!(
    CircuitPackageName,
    "Package name used by manifests, dependencies and package resolution."
);
id_type!(
    AssemblyVariantId,
    "Assembly variant referenced by component population and selection rules."
);
id_type!(
    PlacementConstraintId,
    "Retained component placement constraint."
);
id_type!(
    DesignEditId,
    "Edit identity retained by the design change protocol."
);
id_type!(LayoutModuleId, "Reusable PCB module definition.");
id_type!(
    PlacementGroupId,
    "Named group of placements in the layout-module model."
);
id_type!(
    RouteConstraintRegionId,
    "Geometric region imposing routing or tuning constraints."
);
id_type!(
    RouteRuleRegionId,
    "Geometric region overriding routing rules."
);
id_type!(
    EscapePolicyId,
    "Terminal escape policy retained by a route handoff."
);
id_type!(
    LengthTuningPatternId,
    "Bounded length-tuning pattern for a routed net."
);
id_type!(
    PhaseTuningGroupId,
    "Group of length-tuning patterns certified and applied together."
);

/// Stable monotonically allocated identity of one scheduled circuit event.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct CircuitEventId(
    /// Unsigned agenda sequence number retained for lookup, cancellation and replay.
    u64,
);

impl CircuitEventId {
    /// Creates an event identity from its deterministic sequence number.
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Returns the deterministic sequence number.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Stable identity of one deterministic stochastic-stream draw.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct RandomDrawId(
    /// Unsigned draw index in the generating stochastic stream.
    u64,
);

impl RandomDrawId {
    /// Creates a draw identity from its deterministic sequence number.
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Returns the deterministic sequence number.
    pub const fn get(self) -> u64 {
        self.0
    }
}
