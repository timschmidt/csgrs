//! Retained design-for-test requirements and coverage claims.

use crate::identity::identity_segment;
use hyperlimit::PredicateOutcome;

use std::collections::BTreeSet;

use hyperlattice::Point2;

use crate::{
    BoardSide, CircuitId, CircuitInstanceId, CircuitLibrary, CoordinateFrame2, NetId, PinRef, Real,
    SourceSpan,
};

/// Stable semantic target of a test requirement or access point.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum TestTarget {
    /// A whole electrical net within one retained circuit definition.
    Net {
        /// Definition that owns the net.
        circuit: CircuitId,
        /// Local net name, including any hierarchical delimiters.
        net: NetId,
    },
    /// A specific pin binding on a circuit instance.
    Pin {
        /// Definition containing the instance.
        circuit: CircuitId,
        /// Instance whose pin bindings are searched.
        instance: CircuitInstanceId,
        /// Pin reference required on that instance.
        pin: PinRef,
    },
}

impl TestTarget {
    /// Qualify a net or instance pin for HyperDRC matching. Circuit and instance
    /// names encode percent as `%25` and slash as `%2F`. The final net or pin
    /// name consumes the remaining text verbatim, including any slashes.
    pub fn stable_id(&self) -> String {
        match self {
            Self::Net { circuit, net } => {
                format!(
                    "circuit:{}/net:{}",
                    identity_segment(circuit.as_str()),
                    net.as_str()
                )
            }
            Self::Pin {
                circuit,
                instance,
                pin,
            } => format!(
                "circuit:{}/instance:{}/pin:{}",
                identity_segment(circuit.as_str()),
                identity_segment(instance.as_str()),
                pin.as_str()
            ),
        }
    }
}

/// Definition-qualified component identity used by DFT programming and scan intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct TestDeviceTarget {
    /// Definition in which to resolve the device.
    pub circuit: CircuitId,
    /// Instance name local to that definition.
    pub instance: CircuitInstanceId,
}

/// Accepted evidence for one required electrical-test target.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TestCoverageMethod {
    /// Probe a physical location. An access claim must supply a position.
    PhysicalAccess,
    /// Use a named boundary-scan chain.
    BoundaryScan {
        /// Chain label compared literally with the claim.
        chain: String,
    },
    /// Exercise a named functional test.
    Functional {
        /// Procedure label compared literally with the claim.
        procedure: String,
    },
    /// Record an explicit exemption from testing.
    Waived {
        /// Rationale required to match the accepted waiver.
        reason: String,
    },
    /// Record why the target cannot be tested.
    Untestable {
        /// Limitation recorded for the target.
        reason: String,
    },
}

/// One release-gating test requirement.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct TestRequirement {
    /// Nonblank requirement name unique across the test plan.
    pub id: String,
    /// Electrical identity for which the plan requires coverage.
    pub target: TestTarget,
    /// Methods accepted by HyperDRC, including their payloads. An empty list accepts only
    /// physical access.
    pub accepted_methods: Vec<TestCoverageMethod>,
    /// Optional origin of the requirement, retained in readiness findings.
    pub source: Option<SourceSpan>,
}

/// Exact physical access or nonphysical coverage claim.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct TestAccess {
    /// Unique claim name reported when this access supplies coverage.
    pub id: String,
    /// Net or pin reached by the claimed method.
    pub target: TestTarget,
    /// Claim compared with the requirement’s accepted methods.
    pub method: TestCoverageMethod,
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::optional_point")
    )]
    /// Point in the declared frame, mandatory for a physical claim.
    pub position: Option<Point2>,
    /// Coordinate convention validated even for claims without a position.
    pub frame: CoordinateFrame2,
    /// Board face from which the contact is approached.
    pub side: BoardSide,
    /// Optional component label retained separately from the logical target.
    pub reference: Option<CircuitInstanceId>,
    /// Optional local contact label for the fixture operator.
    pub pad_or_pin: Option<String>,
    /// Probe diameter in the declared frame’s unit. Validation requires a provably positive value.
    pub probe_diameter: Option<Real>,
}

/// Ordered boundary-scan chain and covered targets.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryScanChain {
    /// Chain name carried into the generated scan claims.
    pub id: String,
    /// Devices in authored scan order, resolved within their respective circuits.
    pub devices: Vec<TestDeviceTarget>,
    /// Generate a scan claim for each of these nets or pins during DRC handoff.
    pub covered_targets: Vec<TestTarget>,
    /// Optional declared instruction-register length, retained without deriving it from the
    /// device list.
    pub instruction_register_length: Option<u32>,
}

/// Programming/debug interface required during manufacturing.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ProgrammingTarget {
    /// Unique identifier of the programming operation.
    pub id: String,
    /// Component to program or debug.
    pub device: TestDeviceTarget,
    /// Nonblank name of the required interface.
    pub interface: String,
    /// Nets or pins that must exist for this interface.
    pub signals: Vec<TestTarget>,
    /// Optional reference to programming data. Local validation does not load it.
    pub artifact: Option<String>,
}

/// Mechanical/electrical fixture constraint.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct FixtureConstraint {
    /// Unique name of the fixture rule.
    pub id: String,
    /// Requested lower bound on probe separation.
    pub minimum_probe_spacing: Option<Real>,
    /// Requested upper bound on applied probe force.
    pub maximum_probe_force: Option<Real>,
    /// Board faces listed as available to the fixture.
    pub allowed_sides: Vec<BoardSide>,
    /// Additional instructions retained for the operator.
    pub note: Option<String>,
}

/// Required power-domain state during test.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PowerDomainTestIntent {
    /// Domain name used by sequencing dependencies.
    pub id: String,
    /// Supply connection to resolve in the library.
    pub supply: TestTarget,
    /// Reference connection for the supply.
    pub return_target: TestTarget,
    /// Declared potential difference between the two targets.
    pub nominal_voltage: Real,
    /// Optional current ceiling requested for this domain.
    pub current_limit: Option<Real>,
    /// Other domain names to power first. Validation checks existence only.
    pub sequence_after: Vec<String>,
}

/// Complete retained DFT intent.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DesignForTestIntent {
    /// Coverage requirements passed to readiness checks.
    pub requirements: Vec<TestRequirement>,
    /// Authored coverage claims, including physical probe locations.
    pub access: Vec<TestAccess>,
    /// Ordered scan declarations that supply additional coverage claims.
    pub boundary_scan_chains: Vec<BoundaryScanChain>,
    /// Programming interfaces with their device and signal dependencies.
    pub programming_targets: Vec<ProgrammingTarget>,
    /// Retained fixture limits. Local validation checks their IDs only.
    pub fixture_constraints: Vec<FixtureConstraint>,
    /// Supply and return targets with the requested power sequence.
    pub power_domains: Vec<PowerDomainTestIntent>,
}

/// Structural validation failure in retained DFT intent.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TestIntentIssue {
    /// Another item already used this identifier in the same plan.
    DuplicateId(
        /// Repeated identifier.
        String,
    ),
    /// An item has an empty or whitespace-only identifier.
    EmptyId,
    /// The requirement has an invalid source span.
    InvalidSource(
        /// Requirement ID.
        String,
    ),
    /// The access frame has an empty name or inconsistent handedness.
    InvalidFrame(
        /// Access ID.
        String,
    ),
    /// The physical claim lacks a position.
    InvalidPhysicalAccess(
        /// Access ID.
        String,
    ),
    /// Strict ordering could not establish whether the declared diameter is positive.
    UndecidedProbeDiameter {
        /// Access whose probe requires a stronger sign decision.
        access: String,
        /// Requested refinement retained from Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage reached by the strict comparison.
        stage: hyperlimit::Escalation,
    },
    /// The diameter was proved nonpositive.
    InvalidProbeDiameter(
        /// Access ID.
        String,
    ),
    /// The programming interface name is blank.
    EmptyProgrammingInterface(
        /// Programming target ID.
        String,
    ),
    /// A declared net or pin binding could not be resolved.
    UnknownTarget {
        /// Identifier of the referring item.
        owner: String,
        /// Unresolved net or pin with its circuit identity.
        target: TestTarget,
    },
    /// A programming or scan device could not be resolved.
    UnknownDevice {
        /// Programming operation or chain naming this device.
        owner: String,
        /// Missing instance with the expected circuit identity.
        device: TestDeviceTarget,
    },
    /// A requested predecessor is absent from the power plan.
    UnknownPowerDependency {
        /// Domain whose sequence contains the reference.
        domain: String,
        /// Missing predecessor name.
        dependency: String,
    },
}

impl TestAccess {
    /// Report local frame, point and probe issues independently and in that order.
    /// Only physical claims require a position. A stated diameter must be positive.
    pub(crate) fn validation_issues(&self) -> impl Iterator<Item = TestIntentIssue> {
        let frame = self
            .frame
            .validate()
            .err()
            .map(|_| TestIntentIssue::InvalidFrame(self.id.clone()));
        let missing = (matches!(self.method, TestCoverageMethod::PhysicalAccess)
            && self.position.is_none())
        .then(|| TestIntentIssue::InvalidPhysicalAccess(self.id.clone()));
        let probe =
            self.probe_diameter.as_ref().and_then(|diameter| {
                match hyperlimit::compare_reals(diameter, &Real::zero(), crate::PREDICATE_POLICY) {
                    PredicateOutcome::Unknown { needed, stage } => {
                        Some(TestIntentIssue::UndecidedProbeDiameter {
                            access: self.id.clone(),
                            needed,
                            stage,
                        })
                    }
                    PredicateOutcome::Decided {
                        value: std::cmp::Ordering::Greater,
                        ..
                    } => None,
                    PredicateOutcome::Decided { .. } => {
                        Some(TestIntentIssue::InvalidProbeDiameter(self.id.clone()))
                    }
                }
            });
        [frame, missing, probe].into_iter().flatten()
    }

    /// Express a point from a validated frame in board-local positive axes using
    /// the given exact length multiplier. The directions already describe each
    /// axis relative to the board. View and angle conventions add no reflection.
    pub(crate) fn board_position(&self, scale: &Real) -> Option<[Real; 2]> {
        let point = self.position.as_ref()?;
        let axis = |value: &Real, direction| {
            let scaled = value * scale;
            match direction {
                crate::AxisDirection::Positive => scaled,
                crate::AxisDirection::Negative => -scaled,
            }
        };
        Some([
            axis(&point.x, self.frame.x_direction),
            axis(&point.y, self.frame.y_direction),
        ])
    }
}

impl DesignForTestIntent {
    /// Collect duplicate or blank IDs, bad source spans, invalid frames, missing
    /// physical positions, unproved positive diameters and blank interfaces.
    /// This local check establishes neither probe reachability nor fault coverage.
    pub fn validate(&self) -> Vec<TestIntentIssue> {
        let mut issues = Vec::new();
        let mut ids = BTreeSet::new();
        let all_ids = self
            .requirements
            .iter()
            .map(|item| item.id.as_str())
            .chain(self.access.iter().map(|item| item.id.as_str()))
            .chain(
                self.boundary_scan_chains
                    .iter()
                    .map(|item| item.id.as_str()),
            )
            .chain(self.programming_targets.iter().map(|item| item.id.as_str()))
            .chain(self.fixture_constraints.iter().map(|item| item.id.as_str()))
            .chain(self.power_domains.iter().map(|item| item.id.as_str()));
        for id in all_ids {
            if id.trim().is_empty() {
                issues.push(TestIntentIssue::EmptyId);
            } else if !ids.insert(id) {
                issues.push(TestIntentIssue::DuplicateId(id.into()));
            }
        }
        for requirement in &self.requirements {
            if requirement
                .source
                .as_ref()
                .is_some_and(|source| !source.is_valid())
            {
                issues.push(TestIntentIssue::InvalidSource(requirement.id.clone()));
            }
        }
        for access in &self.access {
            issues.extend(access.validation_issues());
        }
        for target in &self.programming_targets {
            if target.interface.trim().is_empty() {
                issues.push(TestIntentIssue::EmptyProgrammingInterface(
                    target.id.clone(),
                ));
            }
        }
        issues
    }

    /// Add library checks for nets, pin bindings and devices, then check power
    /// predecessor names. This leaves scan method labels, optional contact labels
    /// and sequencing cycles unchecked.
    pub fn validate_against(&self, library: &CircuitLibrary) -> Vec<TestIntentIssue> {
        let mut issues = self.validate();
        let targets = self
            .requirements
            .iter()
            .map(|item| (item.id.as_str(), &item.target))
            .chain(
                self.access
                    .iter()
                    .map(|item| (item.id.as_str(), &item.target)),
            )
            .chain(self.boundary_scan_chains.iter().flat_map(|item| {
                item.covered_targets
                    .iter()
                    .map(move |target| (item.id.as_str(), target))
            }))
            .chain(self.programming_targets.iter().flat_map(|item| {
                item.signals
                    .iter()
                    .map(move |target| (item.id.as_str(), target))
            }))
            .chain(self.power_domains.iter().flat_map(|item| {
                [
                    (item.id.as_str(), &item.supply),
                    (item.id.as_str(), &item.return_target),
                ]
            }));
        for (owner, target) in targets {
            if !target_exists(library, target) {
                issues.push(TestIntentIssue::UnknownTarget {
                    owner: owner.into(),
                    target: target.clone(),
                });
            }
        }
        for (owner, device) in self
            .boundary_scan_chains
            .iter()
            .flat_map(|item| {
                item.devices
                    .iter()
                    .map(move |device| (item.id.as_str(), device))
            })
            .chain(
                self.programming_targets
                    .iter()
                    .map(|item| (item.id.as_str(), &item.device)),
            )
        {
            if !library
                .circuits
                .iter()
                .find(|circuit| circuit.id == device.circuit)
                .is_some_and(|circuit| {
                    circuit
                        .instances
                        .iter()
                        .any(|instance| instance.id == device.instance)
                })
            {
                issues.push(TestIntentIssue::UnknownDevice {
                    owner: owner.into(),
                    device: device.clone(),
                });
            }
        }
        let power_ids = self
            .power_domains
            .iter()
            .map(|domain| domain.id.as_str())
            .collect::<BTreeSet<_>>();
        for domain in &self.power_domains {
            for dependency in &domain.sequence_after {
                if !power_ids.contains(dependency.as_str()) {
                    issues.push(TestIntentIssue::UnknownPowerDependency {
                        domain: domain.id.clone(),
                        dependency: dependency.clone(),
                    });
                }
            }
        }
        issues
    }
}

/// Find the exact net or instance pin binding within the named definition. A missing parent
/// also fails the lookup.
fn target_exists(library: &CircuitLibrary, target: &TestTarget) -> bool {
    match target {
        TestTarget::Net { circuit, net } => library
            .circuits
            .iter()
            .find(|candidate| &candidate.id == circuit)
            .is_some_and(|candidate| candidate.nets.iter().any(|item| &item.id == net)),
        TestTarget::Pin {
            circuit,
            instance,
            pin,
        } => library
            .circuits
            .iter()
            .find(|candidate| &candidate.id == circuit)
            .and_then(|candidate| candidate.instances.iter().find(|item| &item.id == instance))
            .is_some_and(|candidate| candidate.pins.iter().any(|item| &item.pin == pin)),
    }
}

/// Exercise local evidence checks independently of circuit-library resolution.
#[cfg(test)]
mod tests {
    use super::*;

    /// Isolate a missing physical position and a blank frame ID on the same probe. Restoring
    /// the native frame at the origin must clear the issues.
    #[test]
    fn physical_access_requires_an_exact_position_and_valid_frame() {
        let circuit = CircuitId::new("main").unwrap();
        let mut intent = DesignForTestIntent {
            access: vec![TestAccess {
                id: "TP1".into(),
                target: TestTarget::Net {
                    circuit,
                    net: NetId::new("VCC").unwrap(),
                },
                method: TestCoverageMethod::PhysicalAccess,
                position: None,
                frame: CoordinateFrame2::board_default(),
                side: BoardSide::Front,
                reference: None,
                pad_or_pin: None,
                probe_diameter: Some(Real::one()),
            }],
            ..DesignForTestIntent::default()
        };
        assert_eq!(
            intent.validate(),
            vec![TestIntentIssue::InvalidPhysicalAccess("TP1".into())]
        );
        intent.access[0].position = Some(Point2::origin());
        intent.access[0].frame.id.clear();
        assert_eq!(
            intent.validate(),
            vec![TestIntentIssue::InvalidFrame("TP1".into())]
        );
        intent.access[0].frame = CoordinateFrame2::board_default();
        assert!(intent.validate().is_empty());
    }

    /// Embedded field delimiters and literal percent escapes must remain distinct in
    /// qualified targets. Keep ordinary net and pin spellings stable.
    #[test]
    fn test_targets_retain_component_boundaries() {
        let pin = |instance: &str, pin: &str| {
            TestTarget::Pin {
                circuit: CircuitId::new("board").unwrap(),
                instance: CircuitInstanceId::new(instance).unwrap(),
                pin: PinRef::new(pin).unwrap(),
            }
            .stable_id()
        };
        assert_eq!(pin("U1", "A"), "circuit:board/instance:U1/pin:A");
        assert_eq!(
            pin("U1/pin:A", "B"),
            "circuit:board/instance:U1%2Fpin:A/pin:B"
        );
        assert_ne!(pin("U1/pin:A", "B"), pin("U1", "A/pin:B"));
        assert_ne!(pin("U1%2Fpin:A", "B"), pin("U1/pin:A", "B"));
        let net = |circuit: &str, net: &str| {
            TestTarget::Net {
                circuit: CircuitId::new(circuit).unwrap(),
                net: NetId::new(net).unwrap(),
            }
            .stable_id()
        };
        assert_eq!(net("board", "/CLK"), "circuit:board/net:/CLK");
        assert_ne!(net("board/net:A", "B"), net("board", "A/net:B"));
        assert_ne!(net("board%2Fnet:A", "B"), net("board/net:A", "B"));
    }
}
