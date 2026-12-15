//! Reusable circuit hierarchy, validation, and deterministic flattening.

use crate::predicate::RealPredicateExt as _;

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    BranchId, Bus, BusId, BusSliceId, Circuit, CircuitId, CircuitInstanceId,
    CircuitModuleParameterOverride, CircuitModuleParameterTarget, CircuitParameter,
    CircuitValidationIssue, ComponentId, DesignIntent, DeviceModelId, LinearStamp, Net, NetId,
    NetScope, PinBinding, PortId, SubcircuitInstanceId,
};

/// Binding from one child-circuit boundary port to a net in its parent scope.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SubcircuitPortBinding {
    /// Port declared by the referenced child circuit.
    pub port: PortId,
    /// Net in the parent circuit receiving that port.
    pub net: NetId,
}

/// Reusable child circuit instantiated in one parent circuit scope.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct SubcircuitInstance {
    /// Stable identity within the parent circuit.
    pub id: SubcircuitInstanceId,
    /// Referenced circuit definition.
    pub circuit: CircuitId,
    /// Explicit child-port to parent-net bindings.
    pub ports: Vec<SubcircuitPortBinding>,
    /// Exact named overrides of parameters declared by the child definition.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub parameter_overrides: Vec<CircuitModuleParameterOverride>,
}

/// Library of reusable circuit definitions with one designated root.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitLibrary {
    /// Circuit definition to elaborate as the design root.
    pub root: CircuitId,
    /// Reusable definitions, including the root definition.
    pub circuits: Vec<Circuit>,
}

/// Stable local-to-flat identity map for one elaborated subcircuit scope.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FlattenedCircuitScope {
    /// Instance path from the root circuit to this scope.
    pub path: Vec<SubcircuitInstanceId>,
    /// Reusable circuit definition instantiated at this path.
    pub circuit: CircuitId,
    /// Local nets mapped to their parent, global or private flat identities.
    pub nets: BTreeMap<NetId, NetId>,
    /// Local component-instance ids mapped to path-qualified ids.
    pub instances: BTreeMap<CircuitInstanceId, CircuitInstanceId>,
}

/// Flattened circuit plus stable scope maps for layout and editor composition.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitFlatteningReport {
    /// Validated flat circuit.
    pub circuit: Circuit,
    /// Authored root IDs mapped to their retained flat representatives, including aliases.
    pub root_nets: BTreeMap<NetId, NetId>,
    /// Child scopes in deterministic preorder.
    pub scopes: Vec<FlattenedCircuitScope>,
}

/// Cross-definition problem found while validating a circuit library.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitLibraryValidationIssue {
    /// Two definitions share one stable circuit id.
    DuplicateCircuit(
        /// Referenced circuit definition.
        CircuitId,
    ),
    /// The designated root definition is absent.
    UnknownRoot(
        /// Referenced circuit definition.
        CircuitId,
    ),
    /// One or more strict proofs were refused. Keep concurrent structural issues.
    UnresolvedCircuit {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// All local diagnostics, including any unresolved scalar proofs.
        issues: Vec<CircuitValidationIssue>,
    },
    /// A definition has locally established violations.
    InvalidCircuit {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Local structural and numerical violations.
        issues: Vec<CircuitValidationIssue>,
    },
    /// A child instance references an absent circuit definition.
    UnknownChildCircuit {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Requested definition of the child.
        child: CircuitId,
    },
    /// A binding names a port absent from the child definition.
    UnknownChildPort {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Port of the selected child instance.
        port: PortId,
    },
    /// A required child port has no parent-net binding.
    MissingChildPort {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Port of the selected child instance.
        port: PortId,
    },
    /// Two ports exposing one child net were bound to different parent nets.
    ConflictingChildNetBindings {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Child-local net exposed through several ports.
        child_net: NetId,
    },
    /// A child instance overrides no declared parameter on its child definition.
    UnknownChildParameter {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Parameter requested on the child definition.
        parameter: String,
    },
    /// A parent module parameter forwards to no declared child parameter.
    UnknownForwardedParameter {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Public parameter on the forwarding definition.
        module_parameter: String,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Parameter requested on the child definition.
        parameter: String,
    },
    /// A forwarded parent/child parameter pair has incompatible units.
    ForwardedParameterUnitMismatch {
        /// Definition in which the local identity is resolved.
        circuit: CircuitId,
        /// Public parameter on the forwarding definition.
        module_parameter: String,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Parameter requested on the child definition.
        parameter: String,
        /// Unit of the forwarding parameter.
        parent_unit: String,
        /// Unit required by the selected child parameter.
        child_unit: String,
    },
    /// A child port and the other typed boundaries on its parent net disagree.
    PortSignalTypeMismatch {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Port of the selected child instance.
        port: PortId,
        /// First signal shape established on the parent net.
        expected: crate::PortSignalType,
        /// Conflicting shape exposed by the child.
        actual: crate::PortSignalType,
    },
    /// Circuit definitions contain a recursive instantiation cycle.
    RecursiveCycle(
        /// Active path from the repeated definition through its next occurrence.
        Vec<CircuitId>,
    ),
}

/// Deterministic result of validating all hierarchy references.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitLibraryValidationReport {
    /// Every local and cross-definition issue.
    pub issues: Vec<CircuitLibraryValidationIssue>,
}

impl CircuitLibraryValidationReport {
    /// True when definition checks pass. Joins can still fail during flattening.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Failure to elaborate a circuit hierarchy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum HierarchyError {
    /// A cancelled or exhausted solver scope prevented publication.
    WorkDenied(
        /// Circuit failure carrying the ambient work receipt.
        crate::CircuitError,
    ),
    /// Two rails share a flat net but strict equality was undecided.
    IndeterminateRailAgreement(
        /// Flattened net where the two claims meet.
        NetId,
    ),
    /// Library validation failed before elaboration.
    InvalidLibrary(
        /// Local and cross-definition issues in validation order.
        CircuitLibraryValidationReport,
    ),
    /// Mapped boundaries, owners or completed flat circuit failed validation.
    InvalidFlattenedCircuit(
        /// Local failures of the assembled graph or its mapped boundaries.
        Vec<CircuitValidationIssue>,
    ),
}

/// Failure to elaborate hierarchy while applying retained authored net scope.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum IntentHierarchyError {
    /// Ordinary hierarchy validation or flattening failed.
    Hierarchy(
        /// Underlying elaboration failure.
        HierarchyError,
    ),
    /// Authored intent has an invalid reference, inconsistent metadata or unresolved value.
    InvalidIntent(
        /// Retained reference, metadata and equality diagnostics.
        crate::DesignIntentValidationReport,
    ),
    /// A global child net was explicitly bound to a different/local parent net.
    ConflictingGlobalPortBinding {
        /// Definition containing the child instance.
        parent: CircuitId,
        /// Child instance name in its direct parent.
        instance: SubcircuitInstanceId,
        /// Port of the selected child instance.
        port: PortId,
        /// Global key required by the child net.
        global: String,
    },
}

impl std::fmt::Display for IntentHierarchyError {
    /// Summarize the failure for display while retaining typed details on the variant.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Hierarchy(error) => error.fmt(formatter),
            Self::InvalidIntent(report) => write!(
                formatter,
                "authored design intent has {} validation issue(s)",
                report.issues.len()
            ),
            Self::ConflictingGlobalPortBinding {
                parent,
                instance,
                port,
                global,
            } => write!(
                formatter,
                "circuit {} child {} port {} binds global net {global} to a different parent scope",
                parent.as_str(),
                instance.as_str(),
                port.as_str()
            ),
        }
    }
}

impl std::error::Error for IntentHierarchyError {
    /// Preserve the lower-level cause for callers traversing error chains.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Hierarchy(error) => Some(error),
            _ => None,
        }
    }
}

impl std::fmt::Display for HierarchyError {
    /// Summarize the failure for display while retaining typed details on the variant.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WorkDenied(error) => error.fmt(formatter),
            Self::IndeterminateRailAgreement(net) => write!(
                formatter,
                "cannot establish rail agreement on {}",
                net.as_str()
            ),
            Self::InvalidLibrary(report) => write!(
                formatter,
                "circuit hierarchy has {} validation issue(s)",
                report.issues.len()
            ),
            Self::InvalidFlattenedCircuit(issues) => write!(
                formatter,
                "flattened circuit has {} validation issue(s)",
                issues.len()
            ),
        }
    }
}

impl std::error::Error for HierarchyError {
    /// Expose a denied work receipt through the owning circuit error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            _ => None,
        }
    }
}

impl CircuitLibrary {
    /// Check every local graph, child interface, forwarded parameter and cycle.
    /// Unused definitions are checked too. Validation uses heap storage for
    /// active paths and issues and does not expand repeated instances.
    pub fn validate(&self) -> CircuitLibraryValidationReport {
        let mut issues = Vec::new();
        let mut definitions = BTreeMap::new();
        for circuit in &self.circuits {
            if definitions.insert(circuit.id.clone(), circuit).is_some() {
                issues.push(CircuitLibraryValidationIssue::DuplicateCircuit(
                    circuit.id.clone(),
                ));
            }
            let local = circuit.validate();
            if local.has_unresolved() {
                issues.push(CircuitLibraryValidationIssue::UnresolvedCircuit {
                    circuit: circuit.id.clone(),
                    issues: local.issues,
                });
            } else if !local.is_valid() {
                issues.push(CircuitLibraryValidationIssue::InvalidCircuit {
                    circuit: circuit.id.clone(),
                    issues: local.issues,
                });
            }
        }
        if !definitions.contains_key(&self.root) {
            issues.push(CircuitLibraryValidationIssue::UnknownRoot(
                self.root.clone(),
            ));
        }

        for parent in &self.circuits {
            let mut parent_net_types = BTreeMap::new();
            for port in &parent.ports {
                parent_net_types
                    .entry(port.net.clone())
                    .or_insert_with(|| parent.port_signal_type(&port.id));
            }
            for instance in &parent.subcircuits {
                let Some(child) = definitions.get(&instance.circuit).copied() else {
                    issues.push(CircuitLibraryValidationIssue::UnknownChildCircuit {
                        parent: parent.id.clone(),
                        instance: instance.id.clone(),
                        child: instance.circuit.clone(),
                    });
                    continue;
                };
                validate_bindings(
                    &parent.id,
                    &instance.id,
                    child,
                    &instance.ports,
                    &mut parent_net_types,
                    &mut issues,
                );
                let bound = instance
                    .ports
                    .iter()
                    .map(|binding| &binding.port)
                    .collect::<BTreeSet<_>>();
                for port in child.ports.iter().filter(|port| !port.optional) {
                    if !bound.contains(&port.id) {
                        issues.push(CircuitLibraryValidationIssue::MissingChildPort {
                            parent: parent.id.clone(),
                            instance: instance.id.clone(),
                            port: port.id.clone(),
                        });
                    }
                }
                for parameter in &instance.parameter_overrides {
                    if !child
                        .module_parameters
                        .iter()
                        .any(|candidate| candidate.name == parameter.parameter)
                    {
                        issues.push(CircuitLibraryValidationIssue::UnknownChildParameter {
                            parent: parent.id.clone(),
                            instance: instance.id.clone(),
                            parameter: parameter.parameter.clone(),
                        });
                    }
                }
            }
            for module_parameter in &parent.module_parameters {
                for target in &module_parameter.targets {
                    let CircuitModuleParameterTarget::SubcircuitParameter {
                        instance,
                        parameter,
                    } = target
                    else {
                        continue;
                    };
                    let Some(child_instance) = parent
                        .subcircuits
                        .iter()
                        .find(|candidate| candidate.id == *instance)
                    else {
                        // Local validation already recorded the missing target.
                        continue;
                    };
                    let Some(child) = definitions.get(&child_instance.circuit).copied() else {
                        continue;
                    };
                    let Some(child_parameter) = child
                        .module_parameters
                        .iter()
                        .find(|candidate| candidate.name == *parameter)
                    else {
                        issues.push(CircuitLibraryValidationIssue::UnknownForwardedParameter {
                            circuit: parent.id.clone(),
                            module_parameter: module_parameter.name.clone(),
                            instance: instance.clone(),
                            parameter: parameter.clone(),
                        });
                        continue;
                    };
                    if module_parameter.unit != child_parameter.unit {
                        issues.push(
                            CircuitLibraryValidationIssue::ForwardedParameterUnitMismatch {
                                circuit: parent.id.clone(),
                                module_parameter: module_parameter.name.clone(),
                                instance: instance.clone(),
                                parameter: parameter.clone(),
                                parent_unit: module_parameter.unit.clone(),
                                child_unit: child_parameter.unit.clone(),
                            },
                        );
                    }
                }
            }
        }

        find_cycles(&definitions, &mut issues);
        CircuitLibraryValidationReport { issues }
    }

    /// Apply defaults and overrides, then return the validated flat circuit.
    /// Shares the failure and expansion costs of [`Self::flatten_with_scopes`].
    pub fn flatten(&self) -> Result<Circuit, HierarchyError> {
        self.flatten_with_scopes().map(|report| report.circuit)
    }

    /// Materialize the root and every descendant in preorder. Preserve raw
    /// path segments in the maps and escape `%` and `/` in generated names.
    /// Conflicting wiring, unresolved rail proofs and denied work fail the
    /// entire operation. Heap use grows with expanded occurrences and full
    /// paths. No fixed bound limits depth or the number of instances.
    pub fn flatten_with_scopes(&self) -> Result<CircuitFlatteningReport, HierarchyError> {
        self.flatten_with_scopes_internal(None)
            .map_err(|error| match error {
                IntentHierarchyError::Hierarchy(error) => error,
                _ => unreachable!("ordinary hierarchy flattening supplies no authored intent"),
            })
    }

    /// Elaborates hierarchy while joining nets declared with one global key.
    ///
    /// Check intent for all definitions. The first root net in circuit order
    /// represents a global key, otherwise its first occurrence allocates a
    /// fresh identity. Unused definitions contribute no nets or ground flags.
    /// Consult [`CircuitFlatteningReport::root_nets`] and child maps for names.
    /// A conflicting explicit connection or an undecided proof stops the
    /// operation. Expansion costs match [`Self::flatten_with_scopes`].
    pub fn flatten_with_intent(
        &self,
        intent: &DesignIntent,
    ) -> Result<CircuitFlatteningReport, IntentHierarchyError> {
        self.flatten_with_scopes_internal(Some(intent))
    }

    /// Validate the entire library, then materialize only the root and its descendants.
    /// Work and heap storage scale with expanded occurrences and their full paths.
    /// Cancellation is checked between scopes. There is no hard expansion or byte cap.
    fn flatten_with_scopes_internal(
        &self,
        intent: Option<&DesignIntent>,
    ) -> Result<CircuitFlatteningReport, IntentHierarchyError> {
        check_expansion()?;
        let validation = self.validate();
        if !validation.is_valid() {
            return Err(IntentHierarchyError::Hierarchy(
                HierarchyError::InvalidLibrary(validation),
            ));
        }
        if let Some(intent) = intent {
            let report = intent.validate(self);
            if !report.is_valid() {
                return Err(IntentHierarchyError::InvalidIntent(report));
            }
        }
        let definitions = self
            .circuits
            .iter()
            .map(|circuit| (circuit.id.clone(), circuit))
            .collect::<BTreeMap<_, _>>();
        let root = definitions
            .get(&self.root)
            .expect("validated root circuit must exist");
        let mut flattened = instantiate_parameters(root, &[]);
        flattened.module_parameters.clear();
        let global_declarations = intent.map_or_else(BTreeMap::new, |intent| {
            intent
                .nets
                .iter()
                .filter_map(|net| match &net.scope {
                    NetScope::Local => None,
                    NetScope::Global(key) => {
                        Some(((net.circuit.clone(), net.net.clone()), key.clone()))
                    }
                })
                .collect::<BTreeMap<_, _>>()
        });
        validate_global_port_bindings(self, &definitions, &global_declarations)?;
        let mut nets = FlatNets {
            used: root.nets.iter().map(|net| net.id.clone()).collect(),
            declarations: global_declarations,
            ..Default::default()
        };
        let mut root_nets = BTreeMap::new();
        for net in &root.nets {
            let id = nets.resolve(&root.id, net, "", &mut flattened.nets);
            root_nets.insert(net.id.clone(), id);
        }
        if root_nets.iter().any(|(local, flat)| local != flat) {
            remap_root(&mut flattened, &root_nets).map_err(IntentHierarchyError::Hierarchy)?;
        }
        let scopes = expand_children(&root_nets, &definitions, &mut nets, &mut flattened)
            .map_err(IntentHierarchyError::Hierarchy)?;
        for net in &mut flattened.nets {
            net.is_ground = nets.grounded.contains(&net.id);
        }
        let report = flattened.validate();
        check_expansion()?;
        if report.is_valid() {
            Ok(CircuitFlatteningReport {
                circuit: flattened,
                root_nets,
                scopes,
            })
        } else {
            Err(IntentHierarchyError::Hierarchy(
                HierarchyError::InvalidFlattenedCircuit(report.issues),
            ))
        }
    }
}

/// Check known connections without demanding every required port yet.
/// Parent net types accumulate in sibling order during full validation.
pub(crate) fn validate_bindings<'a>(
    parent: &CircuitId,
    instance: &SubcircuitInstanceId,
    child: &Circuit,
    bindings: impl IntoIterator<Item = &'a SubcircuitPortBinding>,
    parent_net_types: &mut BTreeMap<NetId, crate::PortSignalType>,
    issues: &mut Vec<CircuitLibraryValidationIssue>,
) {
    let child_ports = child
        .ports
        .iter()
        .map(|port| (port.id.clone(), port))
        .collect::<BTreeMap<_, _>>();
    let mut child_net_bindings = BTreeMap::<NetId, NetId>::new();
    for binding in bindings {
        let Some(port) = child_ports.get(&binding.port) else {
            issues.push(CircuitLibraryValidationIssue::UnknownChildPort {
                parent: parent.clone(),
                instance: instance.clone(),
                port: binding.port.clone(),
            });
            continue;
        };
        if child_net_bindings
            .insert(port.net.clone(), binding.net.clone())
            .is_some_and(|previous| previous != binding.net)
        {
            issues.push(CircuitLibraryValidationIssue::ConflictingChildNetBindings {
                parent: parent.clone(),
                instance: instance.clone(),
                child_net: port.net.clone(),
            });
        }
        let child_type = child.port_signal_type(&port.id);
        match parent_net_types.get(&binding.net) {
            Some(expected) if expected != &child_type => {
                issues.push(CircuitLibraryValidationIssue::PortSignalTypeMismatch {
                    parent: parent.clone(),
                    instance: instance.clone(),
                    port: binding.port.clone(),
                    expected: expected.clone(),
                    actual: child_type,
                });
            }
            Some(_) => {}
            None => {
                parent_net_types.insert(binding.net.clone(), child_type);
            }
        }
    }
}

/// Report each distinct back edge with its closed path of circuit definitions.
fn find_cycles(
    definitions: &BTreeMap<CircuitId, &Circuit>,
    issues: &mut Vec<CircuitLibraryValidationIssue>,
) {
    let mut finished = BTreeSet::new();
    let mut active = BTreeMap::new();
    for root in definitions.keys() {
        if finished.contains(root) {
            continue;
        }
        let mut stack = vec![(root, definitions[root].subcircuits.iter())];
        active.insert(root, 0);
        while let Some((id, children)) = stack.last_mut() {
            let Some(edge) = children.next() else {
                active.remove(*id);
                finished.insert(*id);
                stack.pop();
                continue;
            };
            let next = &edge.circuit;
            if let Some(&start) = active.get(next) {
                let mut cycle = stack[start..]
                    .iter()
                    .map(|(id, _)| (*id).clone())
                    .collect::<Vec<_>>();
                cycle.push(next.clone());
                let issue = CircuitLibraryValidationIssue::RecursiveCycle(cycle);
                if !issues.contains(&issue) {
                    issues.push(issue);
                }
            } else if !finished.contains(next)
                && let Some(child) = definitions.get(next)
            {
                active.insert(next, stack.len());
                stack.push((next, child.subcircuits.iter()));
            }
        }
    }
}

/// Abort without publishing a partial result when the ambient work scope refuses.
fn check_expansion() -> Result<(), IntentHierarchyError> {
    crate::predicate::check_solver_work()
        .map_err(|error| IntentHierarchyError::Hierarchy(HierarchyError::WorkDenied(error)))
}

/// Identity state shared by all occurrences of a definition during one flattening.
#[derive(Default)]
struct FlatNets {
    /// Reserve authored root names even when one becomes an alias.
    used: BTreeSet<NetId>,
    /// Authored global keys indexed by definition and local name.
    declarations: BTreeMap<(CircuitId, NetId), String>,
    /// First encountered representative for each instantiated global.
    globals: BTreeMap<String, NetId>,
    /// Representatives with an explicit ground marker in any connected scope.
    grounded: BTreeSet<NetId>,
}

impl FlatNets {
    /// Preserve preferred spelling when free. A reserved prefix can itself
    /// occur in authored names, so probe until insertion succeeds.
    fn reserve(&mut self, preferred: NetId, kind: &str) -> NetId {
        if self.used.insert(preferred.clone()) {
            return preferred;
        }
        let stem = format!("@{kind}/{}", preferred.as_str());
        let mut id = NetId::new(stem.clone()).expect("nonempty prefix");
        let mut suffix = 0usize;
        while !self.used.insert(id.clone()) {
            suffix += 1;
            id = NetId::new(format!("{stem}/{suffix}")).expect("nonempty prefix");
        }
        id
    }

    /// Select an unbound net. Root order fixes aliases. Only a global key
    /// permits reusing an existing identity outside explicit port bindings.
    fn resolve(
        &mut self,
        circuit: &CircuitId,
        net: &Net,
        path: &str,
        output: &mut Vec<Net>,
    ) -> NetId {
        let key = self
            .declarations
            .get(&(circuit.clone(), net.id.clone()))
            .cloned();
        let id = if let Some(id) = key.as_ref().and_then(|key| self.globals.get(key)) {
            id.clone()
        } else {
            let id = if path.is_empty() {
                net.id.clone()
            } else {
                let id = if let Some(key) = &key {
                    self.reserve(
                        NetId::new(key.clone()).expect("validated global key"),
                        "global",
                    )
                } else {
                    self.reserve(namespaced_net(path, &net.id), "local")
                };
                output.push(Net {
                    id: id.clone(),
                    is_ground: net.is_ground,
                });
                id
            };
            if let Some(key) = key {
                self.globals.insert(key, id.clone());
            }
            id
        };
        if net.is_ground {
            self.grounded.insert(id.clone());
        }
        id
    }
}

/// Redirect every root terminal to the first declaration of its global
/// without changing root component or branch identities.
fn remap_root(root: &mut Circuit, nets: &BTreeMap<NetId, NetId>) -> Result<(), HierarchyError> {
    root.nets.retain(|net| nets[&net.id] == net.id);
    for port in &mut root.ports {
        port.net = nets[&port.net].clone();
    }
    for bus in &mut root.buses {
        for net in &mut bus.nets {
            *net = nets[net].clone();
        }
    }
    for instance in &mut root.instances {
        for pin in &mut instance.pins {
            pin.net = nets[&pin.net].clone();
        }
    }
    for stamp in &mut root.stamps {
        *stamp = remap_stamp(stamp, "", nets);
    }
    for rail in std::mem::take(&mut root.rails) {
        merge_rail(root, rail, nets)?;
    }
    Ok(())
}

/// Expand in preorder on an explicit stack. Parent scope indices remain
/// stable while the result grows and retain the original segment spellings.
fn expand_children(
    root_nets: &BTreeMap<NetId, NetId>,
    definitions: &BTreeMap<CircuitId, &Circuit>,
    nets: &mut FlatNets,
    output: &mut Circuit,
) -> Result<Vec<FlattenedCircuitScope>, HierarchyError> {
    let mut scopes = Vec::<FlattenedCircuitScope>::new();
    let root_owners = output
        .instances
        .iter()
        .map(|instance| &instance.component)
        .chain(output.stamps.iter().map(stamp_owner))
        .filter(|owner| owner.as_str().contains('/'))
        .cloned()
        .collect::<BTreeSet<_>>();
    let mut types = BTreeMap::new();
    let mut issues = Vec::new();
    output.check_port_types(|net| net, &mut types, &mut issues);
    let mut pending = std::mem::take(&mut output.subcircuits)
        .into_iter()
        .rev()
        .map(|instance| (None::<usize>, instance))
        .collect::<Vec<_>>();
    while let Some((parent, child_instance)) = pending.pop() {
        crate::predicate::check_solver_work().map_err(HierarchyError::WorkDenied)?;
        let (mut path_segments, parent_net_map) = match parent {
            Some(index) => (scopes[index].path.clone(), &scopes[index].nets),
            None => (Vec::new(), root_nets),
        };
        let child_definition = definitions
            .get(&child_instance.circuit)
            .expect("validated child circuit must exist");
        let instantiated_child =
            instantiate_parameters(child_definition, &child_instance.parameter_overrides);
        let child = &instantiated_child;
        path_segments.push(child_instance.id);
        let path = path_text(&path_segments);
        let mut child_net_map = BTreeMap::new();
        for binding in &child_instance.ports {
            let port = child
                .ports
                .iter()
                .find(|port| port.id == binding.port)
                .expect("validated child port must exist");
            child_net_map.insert(
                port.net.clone(),
                parent_net_map
                    .get(&binding.net)
                    .expect("validated parent net must exist")
                    .clone(),
            );
        }
        for net in &child.nets {
            if let Some(id) = child_net_map.get(&net.id) {
                if net.is_ground {
                    nets.grounded.insert(id.clone());
                }
            } else {
                let id = nets.resolve(&child.id, net, &path, &mut output.nets);
                child_net_map.insert(net.id.clone(), id);
            }
        }

        child.check_port_types(|net| &child_net_map[net], &mut types, &mut issues);
        if !issues.is_empty() {
            return Err(HierarchyError::InvalidFlattenedCircuit(issues));
        }

        let bus_map = child
            .buses
            .iter()
            .map(|bus| {
                let id = namespaced_bus(&path, &bus.id);
                output.buses.push(Bus {
                    id: id.clone(),
                    nets: bus
                        .nets
                        .iter()
                        .map(|net| {
                            child_net_map
                                .get(net)
                                .expect("validated child bus net must exist")
                                .clone()
                        })
                        .collect(),
                });
                (bus.id.clone(), id)
            })
            .collect::<BTreeMap<_, _>>();
        output
            .bus_slices
            .extend(child.bus_slices.iter().map(|slice| {
                let mut slice = slice.clone();
                slice.id = namespaced_bus_slice(&path, &slice.id);
                slice.bus = bus_map
                    .get(&slice.bus)
                    .expect("validated child bus slice must reference a bus")
                    .clone();
                slice
            }));
        for rail in &child.rails {
            merge_rail(output, rail.clone(), &child_net_map)?;
        }

        let model_map = child
            .device_models
            .iter()
            .map(|source| {
                let source_id = source.id.clone();
                let id = namespaced_model(&path, &source_id);
                let mut model = source.clone();
                model.id = id.clone();
                output.device_models.push(model);
                (source_id, id)
            })
            .collect::<BTreeMap<_, _>>();
        let mut instance_map = BTreeMap::new();
        for instance in &child.instances {
            let local_id = instance.id.clone();
            let mut instance = instance.clone();
            instance.id = namespaced_instance(&path, &instance.id);
            instance_map.insert(local_id, instance.id.clone());
            instance.component = namespaced_component(&path, &instance.component);
            check_owner(&root_owners, &instance.component)?;
            instance.model = model_map
                .get(&instance.model)
                .expect("validated child model must exist")
                .clone();
            instance.pins = instance
                .pins
                .into_iter()
                .map(|binding| PinBinding {
                    pin: binding.pin,
                    net: child_net_map
                        .get(&binding.net)
                        .expect("validated child net must exist")
                        .clone(),
                })
                .collect();
            output.instances.push(instance);
        }
        output
            .source_stimuli
            .extend(child.source_stimuli.iter().cloned().map(|mut stimulus| {
                stimulus.component = namespaced_component(&path, &stimulus.component);
                stimulus
            }));
        for stamp in &child.stamps {
            let mapped = remap_stamp(stamp, &path, &child_net_map);
            check_owner(&root_owners, stamp_owner(&mapped))?;
            output.stamps.push(mapped);
        }
        let index = scopes.len();
        scopes.push(FlattenedCircuitScope {
            path: path_segments,
            circuit: child.id.clone(),
            nets: child_net_map,
            instances: instance_map,
        });
        pending.extend(
            instantiated_child
                .subcircuits
                .into_iter()
                .rev()
                .map(|instance| (Some(index), instance)),
        );
    }
    Ok(scopes)
}

/// Multiple stamps may legitimately share a component within a scope.
/// Root spellings must never capture owners from a different scope.
fn check_owner(roots: &BTreeSet<ComponentId>, owner: &ComponentId) -> Result<(), HierarchyError> {
    if roots.contains(owner) {
        Err(HierarchyError::InvalidFlattenedCircuit(vec![
            CircuitValidationIssue::DuplicateComponent(owner.clone()),
        ]))
    } else {
        Ok(())
    }
}

/// Identify a manual stamp even if the author supplied no matching device instance.
fn stamp_owner(stamp: &LinearStamp) -> &ComponentId {
    match stamp {
        LinearStamp::Conductance { component, .. }
        | LinearStamp::CurrentSource { component, .. }
        | LinearStamp::VoltageSource { component, .. }
        | LinearStamp::Vccs { component, .. }
        | LinearStamp::Companion { component, .. } => component,
    }
}

/// Coalesce only proven agreements. Leave conflicting claims together for
/// the existing duplicate-rail diagnostic and preserve a refusal separately.
fn merge_rail(
    output: &mut Circuit,
    mut rail: crate::RailIntent,
    nets: &BTreeMap<NetId, NetId>,
) -> Result<(), HierarchyError> {
    rail.net = nets[&rail.net].clone();
    for existing in &output.rails {
        match rail_intents_equal(existing, &rail) {
            Some(true) => return Ok(()),
            Some(false) => {}
            None => return Err(HierarchyError::IndeterminateRailAgreement(rail.net)),
        }
    }
    output.rails.push(rail);
    Ok(())
}

/// Compare net and role first, then exact voltage and current in that order.
fn rail_intents_equal(first: &crate::RailIntent, second: &crate::RailIntent) -> Option<bool> {
    if first.net != second.net || first.kind != second.kind {
        return Some(false);
    }
    Some(
        optional_reals_equal(&first.nominal_voltage, &second.nominal_voltage)?
            && optional_reals_equal(&first.max_current, &second.max_current)?,
    )
}

/// Missing limits agree only with absence. A refused comparison stays undecided.
fn optional_reals_equal(first: &Option<crate::Real>, second: &Option<crate::Real>) -> Option<bool> {
    match (first, second) {
        (Some(first), Some(second)) => first.predicate_eq(second),
        (None, None) => Some(true),
        (Some(_), None) | (None, Some(_)) => Some(false),
    }
}

/// Reject explicit edges from a global child to a parent outside the same global.
fn validate_global_port_bindings(
    library: &CircuitLibrary,
    definitions: &BTreeMap<CircuitId, &Circuit>,
    globals: &BTreeMap<(CircuitId, NetId), String>,
) -> Result<(), IntentHierarchyError> {
    for parent in &library.circuits {
        for instance in &parent.subcircuits {
            let child = definitions
                .get(&instance.circuit)
                .expect("ordinary hierarchy validation resolved child");
            for binding in &instance.ports {
                let port = child
                    .ports
                    .iter()
                    .find(|port| port.id == binding.port)
                    .expect("ordinary hierarchy validation resolved child port");
                let Some(global) = globals.get(&(child.id.clone(), port.net.clone())) else {
                    continue;
                };
                if globals.get(&(parent.id.clone(), binding.net.clone())) != Some(global) {
                    return Err(IntentHierarchyError::ConflictingGlobalPortBinding {
                        parent: parent.id.clone(),
                        instance: instance.id.clone(),
                        port: binding.port.clone(),
                        global: global.clone(),
                    });
                }
            }
        }
    }
    Ok(())
}

/// Apply defaults and per-occurrence overrides on a copy before descending,
/// retaining the supplying source on each parameter assignment.
fn instantiate_parameters(
    definition: &Circuit,
    parameter_overrides: &[CircuitModuleParameterOverride],
) -> Circuit {
    let overrides = parameter_overrides
        .iter()
        .map(|override_| (override_.parameter.as_str(), override_))
        .collect::<BTreeMap<_, _>>();
    let mut circuit = definition.clone();
    for interface in &definition.module_parameters {
        let (value, source) = overrides
            .get(interface.name.as_str())
            .map(|override_| (override_.value.clone(), override_.source.clone()))
            .unwrap_or_else(|| (interface.default.clone(), interface.source.clone()));
        for target in &interface.targets {
            match target {
                CircuitModuleParameterTarget::InstanceParameter {
                    instance,
                    parameter,
                } => {
                    let target = circuit
                        .instances
                        .iter_mut()
                        .find(|candidate| candidate.id == *instance)
                        .and_then(|instance| {
                            instance
                                .parameters
                                .iter_mut()
                                .find(|candidate| candidate.name == *parameter)
                        })
                        .expect("validated module instance parameter target must exist");
                    assign_parameter(target, &value, &source);
                }
                CircuitModuleParameterTarget::ModelParameter { model, parameter } => {
                    let target = circuit
                        .device_models
                        .iter_mut()
                        .find(|candidate| candidate.id == *model)
                        .and_then(|model| {
                            model
                                .parameters
                                .iter_mut()
                                .find(|candidate| candidate.name == *parameter)
                        })
                        .expect("validated module model parameter target must exist");
                    assign_parameter(target, &value, &source);
                }
                CircuitModuleParameterTarget::SubcircuitParameter {
                    instance,
                    parameter,
                } => {
                    let child = circuit
                        .subcircuits
                        .iter_mut()
                        .find(|candidate| candidate.id == *instance)
                        .expect("validated nested module target must exist");
                    if let Some(override_) = child
                        .parameter_overrides
                        .iter_mut()
                        .find(|candidate| candidate.parameter == *parameter)
                    {
                        override_.value = value.clone();
                        override_.source = source.clone();
                    } else {
                        child
                            .parameter_overrides
                            .push(CircuitModuleParameterOverride {
                                parameter: parameter.clone(),
                                value: value.clone(),
                                source: source.clone(),
                            });
                    }
                }
            }
        }
    }
    circuit
}

/// Replace a validated target value and its provenance together, retaining units.
fn assign_parameter(parameter: &mut CircuitParameter, value: &hyperreal::Real, source: &str) {
    parameter.value = value.clone();
    parameter.source = source.to_owned();
}

/// Rewrite all terminals including control pins, keeping implicit ground,
/// exact values, part references and the original stamp variant.
fn remap_stamp(stamp: &LinearStamp, path: &str, nets: &BTreeMap<NetId, NetId>) -> LinearStamp {
    let net = |source: &Option<NetId>| {
        source.as_ref().map(|source| {
            nets.get(source)
                .expect("validated stamp net must exist")
                .clone()
        })
    };
    match stamp {
        LinearStamp::Conductance {
            component,
            part,
            pos,
            neg,
            conductance,
        } => LinearStamp::Conductance {
            component: namespaced_component(path, component),
            part: part.clone(),
            pos: net(pos),
            neg: net(neg),
            conductance: conductance.clone(),
        },
        LinearStamp::CurrentSource {
            component,
            pos,
            neg,
            current,
        } => LinearStamp::CurrentSource {
            component: namespaced_component(path, component),
            pos: net(pos),
            neg: net(neg),
            current: current.clone(),
        },
        LinearStamp::VoltageSource {
            component,
            branch,
            pos,
            neg,
            voltage,
        } => LinearStamp::VoltageSource {
            component: namespaced_component(path, component),
            branch: namespaced_branch(path, branch),
            pos: net(pos),
            neg: net(neg),
            voltage: voltage.clone(),
        },
        LinearStamp::Vccs {
            component,
            pos,
            neg,
            ctrl_pos,
            ctrl_neg,
            transconductance,
        } => LinearStamp::Vccs {
            component: namespaced_component(path, component),
            pos: net(pos),
            neg: net(neg),
            ctrl_pos: net(ctrl_pos),
            ctrl_neg: net(ctrl_neg),
            transconductance: transconductance.clone(),
        },
        LinearStamp::Companion {
            component,
            pos,
            neg,
            conductance,
            history_current,
        } => LinearStamp::Companion {
            component: namespaced_component(path, component),
            pos: net(pos),
            neg: net(neg),
            conductance: conductance.clone(),
            history_current: history_current.clone(),
        },
    }
}

/// Encode each authored segment independently so delimiters cannot create a new scope.
pub(crate) fn path_text(path: &[SubcircuitInstanceId]) -> String {
    path.iter()
        .map(|segment| crate::identity::identity_segment(segment.as_str()))
        .collect::<Vec<_>>()
        .join("/")
}

/// Append an escaped leaf to a variable-depth path shared by circuit and layout IDs.
pub(crate) fn qualified_name(path: &str, local: &str) -> String {
    format!("{path}/{}", crate::identity::identity_segment(local))
}

/// Form the preferred net name before collision checks.
fn namespaced_net(path: &str, id: &NetId) -> NetId {
    NetId::new(qualified_name(path, id.as_str())).expect("namespaced net id is nonempty")
}

/// Form the device model key reused by instance references.
fn namespaced_model(path: &str, id: &DeviceModelId) -> DeviceModelId {
    DeviceModelId::new(qualified_name(path, id.as_str())).expect("namespaced model id is nonempty")
}

/// Form the bus key reused by its slices.
fn namespaced_bus(path: &str, id: &BusId) -> BusId {
    BusId::new(qualified_name(path, id.as_str())).expect("namespaced bus id is nonempty")
}

/// Form the slice key without altering bit order.
fn namespaced_bus_slice(path: &str, id: &BusSliceId) -> BusSliceId {
    BusSliceId::new(qualified_name(path, id.as_str())).expect("namespaced bus-slice id is nonempty")
}

/// Form the instance key recorded in the scope map.
fn namespaced_instance(path: &str, id: &CircuitInstanceId) -> CircuitInstanceId {
    CircuitInstanceId::new(qualified_name(path, id.as_str()))
        .expect("namespaced instance id is nonempty")
}

/// Form the component key shared by instances, stimuli and stamps.
fn namespaced_component(path: &str, id: &ComponentId) -> ComponentId {
    if path.is_empty() {
        return id.clone();
    }
    ComponentId::new(qualified_name(path, id.as_str()))
        .expect("namespaced component id is nonempty")
}

/// Form the branch current identity of a voltage source.
fn namespaced_branch(path: &str, id: &BranchId) -> BranchId {
    if path.is_empty() {
        return id.clone();
    }
    BranchId::new(qualified_name(path, id.as_str())).expect("namespaced branch id is nonempty")
}
