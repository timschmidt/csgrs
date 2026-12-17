//! Recursive fluent hierarchy over retained circuit and layout-module carriers.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};

use crate::{
    CheckedDesign, Circuit, CircuitId, CircuitLibrary, CircuitLibraryValidationIssue,
    CircuitLibraryValidationReport, CircuitModuleParameterOverride, DesignSourceMap,
    HierarchyError, LayoutAssembly, LayoutCompositionError, LayoutCompositionReport, LayoutModule,
    LayoutModuleId, LayoutModuleInstance, LayoutTransform, NetHandle, PcbLayout, PortHandle,
    SchematicLayout, SubcircuitInstance, SubcircuitInstanceId, SubcircuitPortBinding,
};

/// Failure while building or compiling a checked recursive design hierarchy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ModuleBuildError {
    /// A stable module or instance identity could not be constructed.
    InvalidIdentifier,
    /// A direct child conflicts with another child or a retained subcircuit.
    DuplicateInstance(
        /// Conflicting child instance name.
        String,
    ),
    /// A parent-net handle belongs to another checked design.
    ForeignParentNet,
    /// A child-port handle belongs to another checked design.
    ForeignChildPort,
    /// A parent-net handle no longer addresses the parent circuit.
    UnknownParentNet(
        /// Net named by the stale parent handle.
        String,
    ),
    /// A child-port handle no longer addresses the child circuit.
    UnknownChildPort(
        /// Port named by the stale child handle.
        String,
    ),
    /// One child port was bound more than once.
    DuplicatePortBinding(
        /// Repeated child port name.
        String,
    ),
    /// A required child port has no parent binding.
    MissingRequiredPort(
        /// Required child port without a parent net.
        String,
    ),
    /// Two ports exposing one child net were bound to different parent nets.
    ConflictingChildNetBinding(
        /// Child net exposed by the incompatible port bindings.
        String,
    ),
    /// One circuit id was supplied with different retained definitions.
    ConflictingCircuitDefinition(
        /// Circuit identity with different logical or schematic definitions.
        CircuitId,
    ),
    /// One layout-module id was supplied with different retained definitions.
    ConflictingLayoutDefinition(
        /// Module identity with different retained layouts.
        LayoutModuleId,
    ),
    /// Circuit hierarchy validation or flattening failed.
    Hierarchy(
        /// Original circuit library or flattening diagnostic.
        HierarchyError,
    ),
    /// Layout-module composition failed.
    Layout(
        /// Original error from composing the flat board.
        LayoutCompositionError,
    ),
}

impl Display for ModuleBuildError {
    /// Describe a rejected binding, conflicting definition or nested compilation failure.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidIdentifier => formatter.write_str("module hierarchy identity is empty"),
            Self::DuplicateInstance(instance) => {
                write!(formatter, "duplicate direct child instance {instance}")
            }
            Self::ForeignParentNet => {
                formatter.write_str("parent net handle belongs to another design")
            }
            Self::ForeignChildPort => {
                formatter.write_str("child port handle belongs to another design")
            }
            Self::UnknownParentNet(net) => write!(formatter, "unknown parent net {net}"),
            Self::UnknownChildPort(port) => write!(formatter, "unknown child port {port}"),
            Self::DuplicatePortBinding(port) => {
                write!(formatter, "child port {port} is bound more than once")
            }
            Self::MissingRequiredPort(port) => {
                write!(formatter, "required child port {port} is unbound")
            }
            Self::ConflictingChildNetBinding(net) => {
                write!(formatter, "child net {net} has conflicting parent bindings")
            }
            Self::ConflictingCircuitDefinition(circuit) => write!(
                formatter,
                "circuit {} has conflicting reusable definitions",
                circuit.as_str()
            ),
            Self::ConflictingLayoutDefinition(module) => write!(
                formatter,
                "layout module {} has conflicting reusable definitions",
                module.as_str()
            ),
            Self::Hierarchy(error) => Display::fmt(error, formatter),
            Self::Layout(error) => Display::fmt(error, formatter),
        }
    }
}

impl std::error::Error for ModuleBuildError {
    /// Expose the original validation or composition error to diagnostic consumers.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Hierarchy(source) => Some(source),
            Self::Layout(source) => Some(source),
            _ => None,
        }
    }
}

/// One recursive child-module instantiation.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignModuleInstance {
    /// Stable identity within the direct parent scope.
    pub id: SubcircuitInstanceId,
    /// Reusable child implementation.
    pub module: Box<DesignModule>,
    /// Child-port to parent-net bindings.
    pub ports: Vec<SubcircuitPortBinding>,
    /// Exact child-local to parent-local layout transform.
    pub transform: LayoutTransform,
    /// Exact overrides of child module parameters.
    pub parameter_overrides: Vec<CircuitModuleParameterOverride>,
}

/// Checked reusable module with arbitrary nested child instances.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignModule {
    /// Stable physical-layout definition identity.
    pub id: LayoutModuleId,
    /// Checked local circuit, schematic, PCB intent, and provenance.
    pub design: CheckedDesign,
    /// Direct reusable children.
    pub instances: Vec<DesignModuleInstance>,
}

impl DesignModule {
    /// Wrap one checked design without revalidating later edits to its
    /// public records. An empty module identity fails here.
    pub fn new(id: impl Into<String>, design: CheckedDesign) -> Result<Self, ModuleBuildError> {
        Ok(Self {
            id: LayoutModuleId::new(id.into()).map_err(|_| ModuleBuildError::InvalidIdentifier)?,
            design,
            instances: Vec::new(),
        })
    }

    /// Bind typed child ports to parent nets with no parameter overrides.
    /// See [`Self::instantiate_with_overrides`] for checks after direct edits.
    pub fn instantiate<'a, I>(
        &mut self,
        id: impl Into<String>,
        child: DesignModule,
        bindings: I,
        transform: LayoutTransform,
    ) -> Result<SubcircuitInstanceId, ModuleBuildError>
    where
        I: IntoIterator<Item = (&'a PortHandle, &'a NetHandle)>,
    {
        self.instantiate_with_overrides(id, child, bindings, transform, Vec::new())
    }

    /// Require a free child key, including in the parent's retained circuit.
    /// Recheck both local net and port tables before using the current port
    /// mappings. [`ModuleBuildError::Hierarchy`] preserves the local issues.
    /// Check ownership, required port coverage and shared child nets before
    /// appending anything. Compilation checks cross-module signal shapes,
    /// elaborates parameters and applies the transform.
    pub fn instantiate_with_overrides<'a, I>(
        &mut self,
        id: impl Into<String>,
        child: DesignModule,
        bindings: I,
        transform: LayoutTransform,
        parameter_overrides: Vec<CircuitModuleParameterOverride>,
    ) -> Result<SubcircuitInstanceId, ModuleBuildError>
    where
        I: IntoIterator<Item = (&'a PortHandle, &'a NetHandle)>,
    {
        let id = SubcircuitInstanceId::new(id.into())
            .map_err(|_| ModuleBuildError::InvalidIdentifier)?;
        if self.instances.iter().any(|instance| instance.id == id)
            || self
                .design
                .circuit
                .subcircuits
                .iter()
                .any(|instance| instance.id == id)
        {
            return Err(ModuleBuildError::DuplicateInstance(id.as_str().into()));
        }
        let mut issues = Vec::new();
        let mut check_boundary = |circuit: &Circuit| {
            let mut local = Vec::new();
            let nets = circuit.validate_nets(&mut local);
            circuit.validate_ports(&nets, &mut local);
            if !local.is_empty() {
                issues.push(CircuitLibraryValidationIssue::InvalidCircuit {
                    circuit: circuit.id.clone(),
                    issues: local,
                });
            }
            nets
        };
        let parent_nets = check_boundary(&self.design.circuit);
        check_boundary(&child.design.circuit);
        if !issues.is_empty() {
            return Err(ModuleBuildError::Hierarchy(HierarchyError::InvalidLibrary(
                CircuitLibraryValidationReport { issues },
            )));
        }
        let mut ports = Vec::new();
        let mut bound_ports = BTreeSet::new();
        let mut child_net_bindings = BTreeMap::new();
        for (port, net) in bindings {
            if port.owner() != child.design.owner() {
                return Err(ModuleBuildError::ForeignChildPort);
            }
            if net.owner() != self.design.owner() {
                return Err(ModuleBuildError::ForeignParentNet);
            }
            let Some(child_port) = child
                .design
                .circuit
                .ports
                .iter()
                .find(|candidate| candidate.id == *port.id())
            else {
                return Err(ModuleBuildError::UnknownChildPort(
                    port.id().as_str().into(),
                ));
            };
            if !parent_nets.contains(net.id()) {
                return Err(ModuleBuildError::UnknownParentNet(net.id().as_str().into()));
            }
            if !bound_ports.insert(port.id().clone()) {
                return Err(ModuleBuildError::DuplicatePortBinding(
                    port.id().as_str().into(),
                ));
            }
            if child_net_bindings
                .insert(child_port.net.clone(), net.id().clone())
                .is_some_and(|previous| previous != *net.id())
            {
                return Err(ModuleBuildError::ConflictingChildNetBinding(
                    child_port.net.as_str().into(),
                ));
            }
            ports.push(SubcircuitPortBinding {
                port: port.id().clone(),
                net: net.id().clone(),
            });
        }
        for port in child
            .design
            .circuit
            .ports
            .iter()
            .filter(|port| !port.optional)
        {
            if !bound_ports.contains(&port.id) {
                return Err(ModuleBuildError::MissingRequiredPort(
                    port.id.as_str().into(),
                ));
            }
        }
        self.instances.push(DesignModuleInstance {
            id: id.clone(),
            module: Box::new(child),
            ports,
            transform,
            parameter_overrides,
        });
        Ok(id)
    }

    /// Collect compatible reusable definitions, compose child-to-root transforms
    /// and validate the flattened circuit and board. The root supplies the board
    /// outline and stackup. Recursive traversal has no configured depth limit.
    pub fn compile(&self) -> Result<CheckedProject, ModuleBuildError> {
        let mut circuits = BTreeMap::new();
        let mut layouts = BTreeMap::new();
        let mut schematics = BTreeMap::new();
        let mut sources = BTreeMap::new();
        collect_definitions(
            self,
            true,
            &mut circuits,
            &mut layouts,
            &mut schematics,
            &mut sources,
        )?;
        let library = CircuitLibrary {
            root: self.design.circuit.id.clone(),
            circuits: circuits.into_values().collect(),
        };
        let mut layout_instances = Vec::new();
        let mut source_overrides = BTreeMap::new();
        collect_layout_instances(
            self,
            &[],
            &LayoutTransform::default(),
            &mut layout_instances,
            &sources,
            &mut source_overrides,
        );
        let assembly = LayoutAssembly {
            board: self.design.layout.clone(),
            modules: layouts.into_values().collect(),
            instances: layout_instances,
        };
        let composed = assembly
            .compose(&library)
            .map_err(ModuleBuildError::Layout)?;
        Ok(CheckedProject {
            circuits: library,
            layouts: assembly,
            composed,
            schematics,
            sources,
            source_overrides,
        })
    }
}

/// Compiled retained hierarchy plus its validated flat routing/release view.
#[derive(Clone, Debug, PartialEq)]
pub struct CheckedProject {
    /// Reusable circuit definitions with one root.
    pub circuits: CircuitLibrary,
    /// Root board, reusable layout definitions, and hierarchy bindings.
    pub layouts: LayoutAssembly,
    /// Validated flattened circuit/layout pair used by routing and release.
    pub composed: LayoutCompositionReport,
    /// Per-definition schematic review models.
    pub schematics: BTreeMap<CircuitId, SchematicLayout>,
    /// First authoring history encountered for each circuit definition in depth-first declaration order.
    pub sources: BTreeMap<CircuitId, DesignSourceMap>,
    /// Full source maps at instance paths whose declarations differ from their definition's first history.
    pub source_overrides: BTreeMap<Vec<SubcircuitInstanceId>, DesignSourceMap>,
}

impl CheckedProject {
    /// Borrow the ordered authoring history for a compiled design module.
    /// An empty path selects the root. Unknown module paths return `None`.
    pub fn source_map_at(&self, path: &[SubcircuitInstanceId]) -> Option<&DesignSourceMap> {
        if path.is_empty() {
            return self.sources.get(&self.circuits.root);
        }
        let instance = self
            .layouts
            .instances
            .iter()
            .find(|instance| instance.hierarchy_path == path)?;
        let module = self
            .layouts
            .modules
            .iter()
            .find(|module| module.id == instance.module)?;
        self.source_overrides
            .get(path)
            .or_else(|| self.sources.get(&module.circuit))
    }
}

/// Collect the root and all children in declaration order. Circuit, schematic and
/// module geometry must agree on reuse. The first source map becomes the definition default.
fn collect_definitions(
    module: &DesignModule,
    is_root: bool,
    circuits: &mut BTreeMap<CircuitId, Circuit>,
    layouts: &mut BTreeMap<LayoutModuleId, LayoutModule>,
    schematics: &mut BTreeMap<CircuitId, SchematicLayout>,
    sources: &mut BTreeMap<CircuitId, DesignSourceMap>,
) -> Result<(), ModuleBuildError> {
    let mut circuit = module.design.circuit.clone();
    circuit
        .subcircuits
        .extend(module.instances.iter().map(|instance| SubcircuitInstance {
            id: instance.id.clone(),
            circuit: instance.module.design.circuit.id.clone(),
            ports: instance.ports.clone(),
            parameter_overrides: instance.parameter_overrides.clone(),
        }));
    if circuits
        .insert(circuit.id.clone(), circuit.clone())
        .is_some_and(|existing| existing != circuit)
    {
        return Err(ModuleBuildError::ConflictingCircuitDefinition(circuit.id));
    }
    if schematics
        .insert(
            module.design.circuit.id.clone(),
            module.design.schematic.clone(),
        )
        .is_some_and(|existing| existing != module.design.schematic)
    {
        return Err(ModuleBuildError::ConflictingCircuitDefinition(
            module.design.circuit.id.clone(),
        ));
    }
    sources
        .entry(module.design.circuit.id.clone())
        .or_insert_with(|| module.design.source_map.clone());
    if !is_root {
        let layout = module_layout(module);
        if layouts
            .insert(layout.id.clone(), layout.clone())
            .is_some_and(|existing| existing != layout)
        {
            return Err(ModuleBuildError::ConflictingLayoutDefinition(layout.id));
        }
    }
    for instance in &module.instances {
        collect_definitions(
            &instance.module,
            false,
            circuits,
            layouts,
            schematics,
            sources,
        )?;
    }
    Ok(())
}

/// Extract reusable child copper, components and constraints in local coordinates.
/// The root board supplies the substrate and stackup for assembly.
fn module_layout(module: &DesignModule) -> LayoutModule {
    let PcbLayout {
        land_patterns,
        placements,
        placement_constraints,
        routes,
        vias,
        zones,
        keepouts,
        rules,
        ..
    } = module.design.layout.clone();
    LayoutModule {
        id: module.id.clone(),
        circuit: module.design.circuit.id.clone(),
        land_patterns,
        placements,
        placement_constraints,
        placement_groups: Vec::new(),
        routes,
        vias,
        zones,
        keepouts,
        rules,
    }
}

/// Emit each child at its full instance path with its composed transform. Keep
/// a path-specific source history only where the per-definition default differs.
fn collect_layout_instances(
    module: &DesignModule,
    parent_path: &[SubcircuitInstanceId],
    parent_transform: &LayoutTransform,
    instances: &mut Vec<LayoutModuleInstance>,
    sources: &BTreeMap<CircuitId, DesignSourceMap>,
    source_overrides: &mut BTreeMap<Vec<SubcircuitInstanceId>, DesignSourceMap>,
) {
    for child in &module.instances {
        let mut path = parent_path.to_vec();
        path.push(child.id.clone());
        let transform = parent_transform.compose(&child.transform);
        instances.push(LayoutModuleInstance {
            hierarchy_path: path.clone(),
            module: child.module.id.clone(),
            transform: transform.clone(),
        });
        let design = &child.module.design;
        if sources[&design.circuit.id] != design.source_map {
            source_overrides.insert(path.clone(), design.source_map.clone());
        }
        collect_layout_instances(
            &child.module,
            &path,
            &transform,
            instances,
            sources,
            source_overrides,
        );
    }
}
