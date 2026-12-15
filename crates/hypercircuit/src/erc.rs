//! Electrical-rule checking over retained device pins, ports, and nets.
//!
//! [`Circuit::electrical_rule_check`] checks a flat graph. For hierarchical
//! designs use [`CircuitLibrary::coppertrace_erc`] with the authored intent
//! or [`DesignIntent::default`] for local net visibility. A report describes
//! one snapshot. Recheck after editing either the graph or the intent.
//!
//! Signal inputs accept external inputs, bidirectional ports and local
//! signal, bidirectional, open-collector or open-emitter drivers. Two local
//! push-pull outputs, including power outputs, conflict on one net. Power
//! inputs need a marked reference, an external power input or a power-output
//! pin. These are connectivity rules. They cannot establish voltage levels,
//! current capacity, compatible timing or analog stability.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    Circuit, CircuitFlatteningReport, CircuitId, CircuitInstanceId, CircuitLibrary, DesignIntent,
    FunctionalRole, FunctionalRoleAssignment, FunctionalRoleTarget, NetId, NetKind, PartClass,
    PinElectricalKind, PinRef, PortDirection, PortId, QuantityDimension, SubcircuitInstanceId,
};

/// Stable endpoint evidence attached to an ERC finding.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ErcEndpoint {
    /// Circuit instance carrying the pin.
    pub instance: CircuitInstanceId,
    /// Logical/package pin.
    pub pin: PinRef,
    /// Declared electrical class.
    pub kind: PinElectricalKind,
}

/// Borrow endpoint identities during the net scan. Most valid connections
/// are never returned to the caller and need no owned copies.
struct ConnectedPin<'a> {
    /// Owner in the inspected flat circuit.
    instance: &'a CircuitInstanceId,
    /// Terminal named by a validated model binding.
    pin: &'a PinRef,
    /// Model class used for drive and load checks.
    kind: PinElectricalKind,
}

impl ConnectedPin<'_> {
    /// Detach one reported endpoint from the borrowed circuit.
    fn evidence(&self) -> ErcEndpoint {
        ErcEndpoint {
            instance: self.instance.clone(),
            pin: self.pin.clone(),
            kind: self.kind,
        }
    }
}

/// Electrical conflict or missing-source condition.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ErcIssue {
    /// Local validation found structural violations or unresolved numerical obligations.
    CircuitValidation(
        /// Every local issue in validation order, including failed proofs.
        crate::CircuitValidationReport,
    ),
    /// A local graph cannot supply the internal connections of this occurrence.
    UnexpandedSubcircuit(
        /// Child whose definition must be elaborated before release.
        SubcircuitInstanceId,
    ),
    /// A pin declared intentionally unconnected has a net binding.
    BoundNotConnectedPin(
        /// Bound terminal whose model requires isolation.
        ErcEndpoint,
    ),
    /// More than one actively driven output is tied to a net.
    MultiplePushPullDrivers {
        /// Net shared by the reported endpoints.
        net: NetId,
        /// Output and power-output pins in instance and binding order.
        drivers: Vec<ErcEndpoint>,
    },
    /// One or more signal inputs have no local or boundary driver.
    UndrivenInputs {
        /// Net shared by the reported endpoints.
        net: NetId,
        /// Affected loads in instance and binding order.
        inputs: Vec<ErcEndpoint>,
    },
    /// One or more power inputs have no power source or ground reference.
    UnpoweredInputs {
        /// Net shared by the reported endpoints.
        net: NetId,
        /// Affected loads in instance and binding order.
        inputs: Vec<ErcEndpoint>,
    },
    /// A boundary port declared as ground exposes a non-ground net.
    GroundPortOnSignal {
        /// Local port whose direction requires ground.
        port: PortId,
        /// Non-reference net exposed by the port.
        net: NetId,
    },
}

/// Stable identity for a configurable rule or a mandatory admission check.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ErcRuleId {
    /// Invalid or unresolved local graph. A rule deck cannot waive admission.
    CircuitValidation,
    /// The circuit still refers to a child definition outside this flat view.
    UnexpandedSubcircuit,
    /// Bound pin declared intentionally unconnected.
    BoundNotConnectedPin,
    /// Multiple active push-pull/power drivers.
    MultiplePushPullDrivers,
    /// Signal input without a retained driver.
    UndrivenInputs,
    /// Power input without a retained source/reference.
    UnpoweredInputs,
    /// Ground port attached to a signal net.
    GroundPortOnSignal,
}

/// Release significance assigned to one ERC rule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ErcSeverity {
    /// Suppress findings from this rule.
    Ignore,
    /// Retain informational evidence without blocking release.
    Info,
    /// Retain a review warning without blocking by default.
    Warning,
    /// Treat the finding as a release-blocking error.
    Error,
}

/// Per-rule ERC severity policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ErcRuleDeck {
    /// Requested overrides for configurable rules. See [`Self::severity`].
    pub severities: BTreeMap<ErcRuleId, ErcSeverity>,
    /// Severity applied to configurable rules without an override.
    pub default_severity: ErcSeverity,
}

impl Default for ErcRuleDeck {
    /// Treat every finding as blocking unless a configurable rule is overridden.
    fn default() -> Self {
        Self {
            severities: BTreeMap::new(),
            default_severity: ErcSeverity::Error,
        }
    }
}

impl ErcRuleDeck {
    /// Record a requested severity. Structural admission always has error
    /// severity, even for a deck loaded with an explicit override.
    pub fn with_severity(mut self, rule: ErcRuleId, severity: ErcSeverity) -> Self {
        self.severities.insert(rule, severity);
        self
    }

    /// Resolves the effective severity for one rule.
    pub fn severity(&self, rule: ErcRuleId) -> ErcSeverity {
        if matches!(
            rule,
            ErcRuleId::CircuitValidation | ErcRuleId::UnexpandedSubcircuit
        ) {
            return ErcSeverity::Error;
        }
        self.severities
            .get(&rule)
            .copied()
            .unwrap_or(self.default_severity)
    }
}

/// ERC issue paired with its stable rule and configured severity.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ErcFinding {
    /// Stable rule identity.
    pub rule: ErcRuleId,
    /// Effective policy severity.
    pub severity: ErcSeverity,
    /// Endpoint/net evidence.
    pub issue: ErcIssue,
}

/// Policy-evaluated ERC report suitable for release gates.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ConfiguredErcReport {
    /// Non-ignored findings in deterministic source order.
    pub findings: Vec<ErcFinding>,
}

impl ConfiguredErcReport {
    /// True when no finding has error severity.
    pub fn is_release_clean(&self) -> bool {
        !self
            .findings
            .iter()
            .any(|finding| finding.severity == ErcSeverity::Error)
    }
}

/// Deterministic electrical-rule-check report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ErcReport {
    /// Admission, bound no-connect pins, net findings and ground ports in pass order.
    pub issues: Vec<ErcIssue>,
}

/// Concrete source counted by CopperTrace's one-source supply-rail rule.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum SupplySource {
    /// Power-output pin on a flattened component.
    ComponentPin {
        /// Path-qualified component instance that supplies the rail.
        instance: CircuitInstanceId,
        /// Power-output pin on that instance.
        pin: PinRef,
    },
    /// Root input supplied by the surrounding system.
    BoundaryPort(
        /// Exposed power input at the root of the elaborated circuit.
        PortId,
    ),
    /// Regulator contract used when neither a physical pin nor a root port supplies the rail.
    FunctionalRole {
        /// Original role subject, including the local instance if selected.
        target: FunctionalRoleTarget,
        /// Path of the containing definition, empty at the root.
        path: Vec<SubcircuitInstanceId>,
        /// Regulator contract that supplies this output.
        role: FunctionalRole,
    },
}

/// CopperTrace-specific semantic ERC issue.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CopperTraceErcIssue {
    /// Retained intent failed validation before semantic ERC.
    InvalidDesignIntent(
        /// Invalid references, inconsistent metadata or unresolved global comparisons.
        Vec<crate::DesignIntentIssue>,
    ),
    /// Hierarchy/global-net elaboration failed.
    IntentHierarchy(
        /// Preserved failure from hierarchy validation or flattening.
        crate::IntentHierarchyError,
    ),
    /// An internal ground port resolves to a non-reference net after all joins.
    ChildGroundPortOnSignal {
        /// Original instance segments from root to the containing definition.
        path: Vec<SubcircuitInstanceId>,
        /// Local port whose direction requires ground.
        port: PortId,
        /// Non-reference net exposed by the port.
        net: NetId,
    },
    /// A named supply became the circuit reference through an alias or port connection.
    SupplyOnGround(
        /// Flat identity shared by the supply and the reference.
        NetId,
    ),
    /// A `power_supply` net has zero or multiple independent sources.
    PowerSupplySourceCount {
        /// Supply representative after all hierarchy connections.
        net: NetId,
        /// Distinct sources in stable identity order, empty for a missing source.
        sources: Vec<SupplySource>,
    },
    /// A seed functional role omitted one required interface binding.
    MissingRoleBinding {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Declaration that determines the required interface.
        role: FunctionalRole,
        /// Canonical name of the required terminal.
        binding: String,
    },
    /// More than one authored spelling claims the same required terminal.
    AmbiguousRoleBinding {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Canonical name of the required terminal.
        binding: String,
    },
    /// The required terminal names an optional pin with no connection.
    UnconnectedRolePin {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Canonical name of the required terminal.
        binding: String,
    },
    /// No net declaration or local ground marker establishes the required kind.
    MissingRoleNetKind {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Canonical name of the required terminal.
        binding: String,
        /// Electrical family required by this terminal.
        expected: RoleNetKind,
    },
    /// A nonlocal output has no occurrence or several distinct candidate nets.
    UnresolvedRoleOutput {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Original instance segments from root to the containing definition.
        path: Vec<SubcircuitInstanceId>,
        /// Definition whose local output is referenced.
        circuit: CircuitId,
        /// Output name before expansion into flat occurrences.
        net: NetId,
    },
    /// A role binding targets a net whose refined kind violates the contract.
    RoleBindingKindMismatch {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Declaration that determines the required interface.
        role: FunctionalRole,
        /// Canonical name of the required terminal.
        binding: String,
        /// Electrical family required by this terminal.
        expected: RoleNetKind,
        /// Declared net kind or an explicit ground marker.
        actual: NetKind,
    },
    /// A component role was assigned to an incompatible resolved part class.
    RolePartClassMismatch {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Declaration that determines the required interface.
        role: FunctionalRole,
        /// Required part class for this role.
        expected: PartClass,
        /// Classification retained on the resolved part.
        actual: PartClass,
    },
    /// The attribute has the right name but an incompatible physical dimension.
    CurrentSenseDimensionMismatch {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Canonical suitability attribute name.
        attribute: String,
        /// Physical dimension of the retained quantity.
        actual: QuantityDimension,
    },
    /// A current-sense resistor lacks a typed attribute needed for suitability review.
    MissingCurrentSenseAttribute {
        /// Authored subject of the role assignment.
        target: FunctionalRoleTarget,
        /// Canonical suitability attribute name.
        attribute: String,
    },
}

/// Net-kind family expected by one functional contract terminal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RoleNetKind {
    /// A declared net other than power supply or ground.
    Signal,
    /// An explicit [`NetKind::PowerSupply`] declaration.
    Supply,
    /// A ground declaration or a locally marked reference.
    Ground,
}

/// Combined ordinary and CopperTrace semantic ERC report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CopperTraceErcReport {
    /// Generic checks of the flat graph. Absent when validation or expansion failed.
    pub structural: Option<ErcReport>,
    /// CopperTrace net-scope, supply, and role-contract findings.
    pub issues: Vec<CopperTraceErcIssue>,
}

impl CopperTraceErcReport {
    /// True when hierarchy elaborated and both generic and semantic ERC passed.
    pub fn is_valid(&self) -> bool {
        self.structural.as_ref().is_some_and(ErcReport::is_valid) && self.issues.is_empty()
    }
}

impl ErcReport {
    /// True when flat admission succeeded and all electrical checks passed.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

impl Circuit {
    /// Checks driver/load compatibility using retained pin and boundary classes.
    ///
    /// Run local validation first. Invalid or unresolved graphs retain their
    /// diagnostics alongside best-effort checks of recognizable pins. A child
    /// occurrence blocks a flat check. Use [`CircuitLibrary::coppertrace_erc`]
    /// to include child definitions and global joins. This pass checks declared
    /// connectivity without simulating analog behavior or bounding heap use.
    pub fn electrical_rule_check(&self) -> ErcReport {
        let mut issues = Vec::new();
        let validation = self.validate();
        if !validation.is_valid() {
            issues.push(ErcIssue::CircuitValidation(validation));
        }
        issues.extend(self.unexpanded_issues());
        self.check_connections(issues)
    }

    /// Identify every child omitted when a consumer uses only the root circuit.
    pub(crate) fn unexpanded_issues(&self) -> impl Iterator<Item = ErcIssue> + '_ {
        self.subcircuits
            .iter()
            .map(|child| ErcIssue::UnexpandedSubcircuit(child.id.clone()))
    }

    /// Append pin and net findings to admission issues. Flattening has already
    /// validated its result, so the hierarchy path can reuse this pass directly.
    fn check_connections(&self, mut issues: Vec<ErcIssue>) -> ErcReport {
        let mut endpoints = BTreeMap::<&NetId, Vec<ConnectedPin<'_>>>::new();
        for instance in &self.instances {
            let Some(model) = self
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
            else {
                continue;
            };
            for binding in &instance.pins {
                let Some(pin) = model.pins.iter().find(|pin| pin.pin == binding.pin) else {
                    continue;
                };
                let endpoint = ConnectedPin {
                    instance: &instance.id,
                    pin: &binding.pin,
                    kind: pin.kind,
                };
                if pin.kind == PinElectricalKind::NotConnected {
                    issues.push(ErcIssue::BoundNotConnectedPin(endpoint.evidence()));
                }
                endpoints.entry(&binding.net).or_default().push(endpoint);
            }
        }

        for net in &self.nets {
            let connected = endpoints.get(&net.id).map(Vec::as_slice).unwrap_or(&[]);
            let push_pull = connected.iter().filter(|endpoint| {
                matches!(
                    endpoint.kind,
                    PinElectricalKind::Output | PinElectricalKind::PowerOutput
                )
            });
            if push_pull.clone().nth(1).is_some() {
                issues.push(ErcIssue::MultiplePushPullDrivers {
                    net: net.id.clone(),
                    drivers: push_pull.map(ConnectedPin::evidence).collect(),
                });
            }

            let signal_inputs = connected
                .iter()
                .filter(|endpoint| endpoint.kind == PinElectricalKind::Input);
            let boundary_signal_driver = self.ports.iter().any(|port| {
                port.net == net.id
                    && matches!(
                        port.direction,
                        PortDirection::Input | PortDirection::Bidirectional
                    )
            });
            let local_signal_driver = connected.iter().any(|endpoint| {
                matches!(
                    endpoint.kind,
                    PinElectricalKind::Output
                        | PinElectricalKind::Bidirectional
                        | PinElectricalKind::OpenCollector
                        | PinElectricalKind::OpenEmitter
                )
            });
            if signal_inputs.clone().next().is_some()
                && !boundary_signal_driver
                && !local_signal_driver
            {
                issues.push(ErcIssue::UndrivenInputs {
                    net: net.id.clone(),
                    inputs: signal_inputs.map(ConnectedPin::evidence).collect(),
                });
            }

            let power_inputs = connected
                .iter()
                .filter(|endpoint| endpoint.kind == PinElectricalKind::PowerInput);
            let boundary_power_source = self
                .ports
                .iter()
                .any(|port| port.net == net.id && port.direction == PortDirection::PowerInput);
            let local_power_source = connected
                .iter()
                .any(|endpoint| endpoint.kind == PinElectricalKind::PowerOutput);
            if power_inputs.clone().next().is_some()
                && !net.is_ground
                && !boundary_power_source
                && !local_power_source
            {
                issues.push(ErcIssue::UnpoweredInputs {
                    net: net.id.clone(),
                    inputs: power_inputs.map(ConnectedPin::evidence).collect(),
                });
            }
        }

        for port in &self.ports {
            if port.direction == PortDirection::Ground
                && self
                    .nets
                    .iter()
                    .find(|net| net.id == port.net)
                    .is_some_and(|net| !net.is_ground)
            {
                issues.push(ErcIssue::GroundPortOnSignal {
                    port: port.id.clone(),
                    net: port.net.clone(),
                });
            }
        }
        ErcReport { issues }
    }

    /// Runs ERC and applies a stable, configurable severity deck.
    pub fn electrical_rule_check_with(&self, deck: &ErcRuleDeck) -> ConfiguredErcReport {
        let findings = self
            .electrical_rule_check()
            .issues
            .into_iter()
            .filter_map(|issue| {
                let rule = issue.rule();
                let severity = deck.severity(rule);
                (severity != ErcSeverity::Ignore).then_some(ErcFinding {
                    rule,
                    severity,
                    issue,
                })
            })
            .collect();
        ConfiguredErcReport { findings }
    }
}

impl CircuitLibrary {
    /// Validate the full hierarchy and intent, then check the expanded graph.
    /// Hierarchy validation precedes intent diagnostics. Failed admission or
    /// cancelled expansion leaves no structural result.
    ///
    /// Each instantiated supply needs exactly one physical source. In the
    /// absence of physical sources, count buck or LDO contracts by target and
    /// occurrence. Contracts never replace the generic power-input check.
    /// Named terminals may use nets or connected pins. An unclassified terminal
    /// cannot prove a required kind. Part checks apply to available resolution
    /// evidence and do not resolve parts or verify their ratings.
    ///
    /// Storage grows with the expanded circuit, paths and diagnostics. There
    /// is no fixed expansion limit or total work guarantee.
    pub fn coppertrace_erc(&self, intent: &DesignIntent) -> CopperTraceErcReport {
        let flattening = match self.flatten_with_intent(intent) {
            Ok(report) => report,
            Err(crate::IntentHierarchyError::InvalidIntent(report)) => {
                return CopperTraceErcReport {
                    structural: None,
                    issues: vec![CopperTraceErcIssue::InvalidDesignIntent(report.issues)],
                };
            }
            Err(error) => {
                return CopperTraceErcReport {
                    structural: None,
                    issues: vec![CopperTraceErcIssue::IntentHierarchy(error)],
                };
            }
        };
        let structural = flattening.circuit.check_connections(Vec::new());
        let mut role_sources = BTreeMap::new();
        let definitions = self
            .circuits
            .iter()
            .map(|c| (&c.id, c))
            .collect::<BTreeMap<_, _>>();
        let mut issues = role_contract_issues(&definitions, &flattening, intent, &mut role_sources);
        issues.extend(role_part_issues(intent));

        // Flat validation permits at most one reference. Child boundaries
        // have already been removed, but their ground declarations still apply.
        let ground = flattening
            .circuit
            .nets
            .iter()
            .find(|net| net.is_ground)
            .map(|net| &net.id);
        for scope in &flattening.scopes {
            for port in &definitions[&scope.circuit].ports {
                let net = &scope.nets[&port.net];
                if port.direction == PortDirection::Ground && Some(net) != ground {
                    issues.push(CopperTraceErcIssue::ChildGroundPortOnSignal {
                        path: scope.path.clone(),
                        port: port.id.clone(),
                        net: net.clone(),
                    });
                }
            }
        }

        let supply_nets = intent
            .nets
            .iter()
            .filter(|net| net.kind == NetKind::PowerSupply)
            .flat_map(|net| occurrences(&flattening, &net.circuit).map(|(_, nets)| &nets[&net.net]))
            .collect::<BTreeSet<_>>();
        let mut physical_sources = BTreeMap::<NetId, Vec<SupplySource>>::new();
        for instance in &flattening.circuit.instances {
            let Some(model) = flattening
                .circuit
                .device_models
                .iter()
                .find(|model| model.id == instance.model)
            else {
                continue;
            };
            for binding in &instance.pins {
                if supply_nets.contains(&binding.net)
                    && model.pins.iter().any(|pin| {
                        pin.pin == binding.pin && pin.kind == PinElectricalKind::PowerOutput
                    })
                {
                    physical_sources
                        .entry(binding.net.clone())
                        .or_default()
                        .push(SupplySource::ComponentPin {
                            instance: instance.id.clone(),
                            pin: binding.pin.clone(),
                        });
                }
            }
        }
        for port in &flattening.circuit.ports {
            if port.direction == PortDirection::PowerInput && supply_nets.contains(&port.net) {
                physical_sources
                    .entry(port.net.clone())
                    .or_default()
                    .push(SupplySource::BoundaryPort(port.id.clone()));
            }
        }

        for net in supply_nets {
            if Some(net) == ground {
                issues.push(CopperTraceErcIssue::SupplyOnGround(net.clone()));
            }
            let physical = physical_sources.remove(net).unwrap_or_default();
            let mut sources = if physical.is_empty() {
                role_sources.remove(net).unwrap_or_default()
            } else {
                physical
            };
            if sources.len() != 1 {
                // Validation makes each pin, port and role occurrence unique.
                // Sort only reported conflicts and move the evidence into the report.
                sources.sort_unstable();
                issues.push(CopperTraceErcIssue::PowerSupplySourceCount {
                    net: net.clone(),
                    sources,
                });
            }
        }

        CopperTraceErcReport {
            structural: Some(structural),
            issues,
        }
    }
}

/// Yield only instantiated definitions, preserving raw paths and root alias mappings.
fn occurrences<'a>(
    flat: &'a CircuitFlatteningReport,
    circuit: &'a CircuitId,
) -> impl Iterator<Item = (&'a [SubcircuitInstanceId], &'a BTreeMap<NetId, NetId>)> {
    let root = (&flat.circuit.id == circuit).then_some(([].as_slice(), &flat.root_nets));
    root.into_iter().chain(
        flat.scopes
            .iter()
            .filter(move |scope| &scope.circuit == circuit)
            .map(|scope| (scope.path.as_slice(), &scope.nets)),
    )
}

/// Resolve an output relative to the role's containing occurrence. A named
/// child selects its own scope. Other cross-definition references need a
/// unique flat destination even when several occurrences share a global.
fn regulator_sources(
    flat: &CircuitFlatteningReport,
    assignment: &FunctionalRoleAssignment,
    circuit: &CircuitId,
    net: &NetId,
    sources: &mut BTreeMap<NetId, Vec<SupplySource>>,
    issues: &mut Vec<CopperTraceErcIssue>,
) {
    let owner = assignment.target.circuit();
    for (path, local) in occurrences(flat, owner) {
        let output = if circuit == owner {
            Some(&local[net])
        } else {
            let selected =
                if let FunctionalRoleTarget::Subcircuit { instance, .. } = &assignment.target {
                    occurrences(flat, circuit)
                        .find(|(child, _)| child.split_last() == Some((instance, path)))
                        .map(|(_, nets)| &nets[net])
                } else {
                    None
                };
            selected.or_else(|| {
                let mut candidates = occurrences(flat, circuit).map(|(_, nets)| &nets[net]);
                let first = candidates.next()?;
                candidates
                    .all(|candidate| candidate == first)
                    .then_some(first)
            })
        };
        if let Some(output) = output {
            sources
                .entry(output.clone())
                .or_default()
                .push(SupplySource::FunctionalRole {
                    target: assignment.target.clone(),
                    path: path.to_vec(),
                    role: assignment.role.clone(),
                });
        } else {
            issues.push(CopperTraceErcIssue::UnresolvedRoleOutput {
                target: assignment.target.clone(),
                path: path.to_vec(),
                circuit: circuit.clone(),
                net: net.clone(),
            });
        }
    }
}

/// Check each required terminal once, using the actual pin wiring for pin
/// bindings. Only an unambiguous, supply-typed output can contribute a source.
fn role_contract_issues(
    definitions: &BTreeMap<&CircuitId, &Circuit>,
    flat: &CircuitFlatteningReport,
    intent: &DesignIntent,
    role_sources: &mut BTreeMap<NetId, Vec<SupplySource>>,
) -> Vec<CopperTraceErcIssue> {
    if intent.roles.is_empty() {
        return Vec::new();
    }
    let kinds = intent
        .nets
        .iter()
        .map(|n| ((&n.circuit, &n.net), &n.kind))
        .collect::<BTreeMap<_, _>>();
    let mut issues = Vec::new();
    for assignment in &intent.roles {
        let target = &assignment.target;
        for &(required, expected) in required_role_bindings(&assignment.role) {
            let mut matches = assignment
                .bindings
                .iter()
                .filter(|binding| crate::intent::canonical_role_binding(&binding.name) == required);
            let Some(binding) = matches.next() else {
                issues.push(CopperTraceErcIssue::MissingRoleBinding {
                    target: target.clone(),
                    role: assignment.role.clone(),
                    binding: required.into(),
                });
                continue;
            };
            if matches.next().is_some() {
                issues.push(CopperTraceErcIssue::AmbiguousRoleBinding {
                    target: target.clone(),
                    binding: required.into(),
                });
                continue;
            }
            let circuit = binding.target.circuit();
            let definition = definitions[circuit];
            let Some(net) = binding.target.net_in(definition) else {
                issues.push(CopperTraceErcIssue::UnconnectedRolePin {
                    target: target.clone(),
                    binding: required.into(),
                });
                continue;
            };
            let actual = kinds.get(&(circuit, net)).copied().or_else(|| {
                definition
                    .nets
                    .iter()
                    .any(|candidate| &candidate.id == net && candidate.is_ground)
                    .then_some(&NetKind::Ground)
            });
            let Some(actual) = actual else {
                issues.push(CopperTraceErcIssue::MissingRoleNetKind {
                    target: target.clone(),
                    binding: required.into(),
                    expected,
                });
                continue;
            };
            let compatible = match expected {
                RoleNetKind::Signal => !matches!(actual, NetKind::PowerSupply | NetKind::Ground),
                RoleNetKind::Supply => actual == &NetKind::PowerSupply,
                RoleNetKind::Ground => actual == &NetKind::Ground,
            };
            if !compatible {
                issues.push(CopperTraceErcIssue::RoleBindingKindMismatch {
                    target: target.clone(),
                    role: assignment.role.clone(),
                    binding: required.into(),
                    expected,
                    actual: actual.clone(),
                });
            } else if required == "output"
                && matches!(
                    assignment.role,
                    FunctionalRole::BuckRegulator | FunctionalRole::LdoRegulator
                )
            {
                regulator_sources(flat, assignment, circuit, net, role_sources, &mut issues);
            }
        }
    }
    issues
}

/// Check the declared part class when resolution evidence is present. A
/// current-sense tolerance may be relative or an absolute resistance.
fn role_part_issues(intent: &DesignIntent) -> Vec<CopperTraceErcIssue> {
    let evidence = intent
        .resolved_parts
        .iter()
        .map(|part| ((&part.circuit, &part.instance), part))
        .collect::<BTreeMap<_, _>>();
    let mut issues = Vec::new();
    for assignment in &intent.roles {
        let FunctionalRoleTarget::Instance { circuit, instance } = &assignment.target else {
            continue;
        };
        let Some(part) = evidence.get(&(circuit, instance)).copied() else {
            continue;
        };
        let expected = match assignment.role {
            FunctionalRole::DecouplingCapacitor | FunctionalRole::BulkCapacitor => {
                Some(PartClass::Capacitor)
            }
            FunctionalRole::CurrentSenseResistor
            | FunctionalRole::PullupResistor
            | FunctionalRole::PulldownResistor
            | FunctionalRole::TerminationResistor => Some(PartClass::Resistor),
            _ => None,
        };
        if let Some(expected) = expected
            && part.class != expected
        {
            issues.push(CopperTraceErcIssue::RolePartClassMismatch {
                target: assignment.target.clone(),
                role: assignment.role.clone(),
                expected,
                actual: part.class.clone(),
            });
        }
        if assignment.role == FunctionalRole::CurrentSenseResistor {
            for attribute in ["resistance", "tolerance", "power-rating"] {
                let Some(value) = part.attributes.get(attribute) else {
                    issues.push(CopperTraceErcIssue::MissingCurrentSenseAttribute {
                        target: assignment.target.clone(),
                        attribute: attribute.into(),
                    });
                    continue;
                };
                let valid = match attribute {
                    "resistance" => value.dimension == QuantityDimension::Resistance,
                    "tolerance" => matches!(
                        value.dimension,
                        QuantityDimension::Dimensionless | QuantityDimension::Resistance
                    ),
                    _ => value.dimension == QuantityDimension::Power,
                };
                if !valid {
                    issues.push(CopperTraceErcIssue::CurrentSenseDimensionMismatch {
                        target: assignment.target.clone(),
                        attribute: attribute.into(),
                        actual: value.dimension.clone(),
                    });
                }
            }
        }
    }
    issues
}

/// Canonical ERC interface in diagnostic order. Physical placement roles
/// may additionally require anchors. Extensions have no built-in ERC contract.
fn required_role_bindings(role: &FunctionalRole) -> &'static [(&'static str, RoleNetKind)] {
    use RoleNetKind::{Ground, Signal, Supply};
    match role {
        FunctionalRole::LowpassFilter
        | FunctionalRole::HighpassFilter
        | FunctionalRole::BandpassFilter => {
            &[("input", Signal), ("output", Signal), ("reference", Ground)]
        }
        FunctionalRole::EmiFilter => &[("input", Signal), ("output", Signal)],
        FunctionalRole::BuckRegulator | FunctionalRole::LdoRegulator => {
            &[("input", Supply), ("output", Supply), ("reference", Ground)]
        }
        FunctionalRole::VoltageDivider => {
            &[("input", Signal), ("output", Signal), ("reference", Ground)]
        }
        FunctionalRole::CrystalOscillator => {
            &[("input", Signal), ("output", Signal), ("reference", Ground)]
        }
        FunctionalRole::OpAmpStage => {
            &[("input", Signal), ("output", Signal), ("reference", Ground)]
        }
        FunctionalRole::DecouplingCapacitor => &[
            ("supply", Supply),
            ("reference", Ground),
            ("target", Supply),
        ],
        FunctionalRole::BulkCapacitor => &[("supply", Supply), ("reference", Ground)],
        FunctionalRole::CurrentSenseResistor => &[("input", Supply), ("output", Supply)],
        FunctionalRole::PullupResistor => &[("signal", Signal), ("supply", Supply)],
        FunctionalRole::PulldownResistor => &[("signal", Signal), ("reference", Ground)],
        FunctionalRole::TerminationResistor => &[("signal", Signal), ("reference", Ground)],
        FunctionalRole::Extension { .. } => &[],
    }
}

impl ErcIssue {
    /// Stable rule identity for severity policy and report interchange.
    pub const fn rule(&self) -> ErcRuleId {
        match self {
            Self::CircuitValidation(_) => ErcRuleId::CircuitValidation,
            Self::UnexpandedSubcircuit(_) => ErcRuleId::UnexpandedSubcircuit,
            Self::BoundNotConnectedPin(_) => ErcRuleId::BoundNotConnectedPin,
            Self::MultiplePushPullDrivers { .. } => ErcRuleId::MultiplePushPullDrivers,
            Self::UndrivenInputs { .. } => ErcRuleId::UndrivenInputs,
            Self::UnpoweredInputs { .. } => ErcRuleId::UnpoweredInputs,
            Self::GroundPortOnSignal { .. } => ErcRuleId::GroundPortOnSignal,
        }
    }
}
