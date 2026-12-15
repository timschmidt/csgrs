//! Reusable hierarchical PCB layout modules over flattened circuit scopes.
//!
//! Modules retain circuit-local placements and copper intent. Composition uses
//! [`CircuitLibrary::flatten_with_scopes`] to remap electrical identities and
//! applies exact transforms before producing an ordinary validated
//! [`PcbLayout`]. Geometry remains owned by hyperpath/csgrs after this semantic
//! composition boundary.
//!
//! Bind each child by its complete path. The root board and the child
//! fragments share a stack ordered from front to back. A rear mounting
//! reflects both the local X axis and the order of the copper layers.
//! Pattern geometry stays local to its footprint. The composed placement
//! carries its final face so consumers apply that reflection only once.
//! Stitching grids and thermal relief are policies realized on the final
//! board. Composition does not transport previously generated copper.
//!
//! Structural validation does not establish clearance, routability,
//! containment or manufacturing readiness. Retain the assembly and
//! library to replay the local constraints and recover authored identities.

use crate::hierarchy::path_text;
use hyperlimit::{PredicateOutcome, Sign, classify_real_sign};

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};

use hyperlattice::Point2;
use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};
use hyperreal::Real;

use crate::{
    BoardSide, Circuit, CircuitId, CircuitInstanceId, CircuitLibrary, DifferentialPairId,
    EscapePolicyId, FlattenedCircuitScope, HierarchyError, KeepoutId, LandPattern, LandPatternId,
    LayoutModuleId, LayoutValidationIssue, LengthTuningPatternId, LengthTuningSide, NetClassId,
    NetId, PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement, PcbRoute, PcbRouteSegment, PcbVia,
    PhaseTuningGroupId, PlacementConstraint, PlacementGroupId, PlacementResolutionIssue,
    RouteConstraintRegionId, RouteDirection, RouteId, RouteRuleRegionId, SubcircuitInstanceId,
    ViaId, ViaStyleId, ZoneId,
};

/// Exact rigid/mirrored transform from module-local to parent-board space.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutTransform {
    /// Parent-space origin of the local coordinate system.
    #[cfg_attr(feature = "interchange", serde(with = "crate::interchange::point"))]
    pub position: Point2,
    /// Counter-clockwise parent-space rotation in exact degrees.
    pub rotation_degrees: Real,
    /// Front preserves local X. Back mirrors local X before rotation.
    pub side: BoardSide,
}

impl Default for LayoutTransform {
    /// Identity placement at the parent origin, front facing with no turn.
    fn default() -> Self {
        Self {
            position: Point2::new(Real::zero(), Real::zero()),
            rotation_degrees: Real::zero(),
            side: BoardSide::Front,
        }
    }
}

impl LayoutTransform {
    /// Reflect local X on the back, rotate counterclockwise, then translate.
    /// Retain real expressions for noncardinal angles. Construction alone
    /// cannot guarantee that later incidence or order tests will decide.
    pub fn transform_point(&self, point: &Point2) -> Point2 {
        let x = match self.side {
            BoardSide::Front => point.x.clone(),
            BoardSide::Back => -point.x.clone(),
        };
        let radians = self.rotation_degrees.clone().to_radians();
        let sin = radians.clone().sin();
        let cos = radians.cos();
        Point2::new(
            x.clone() * cos.clone() - point.y.clone() * sin.clone() + self.position.x.clone(),
            x * sin + point.y.clone() * cos + self.position.y.clone(),
        )
    }

    /// Apply the child-to-local transform first, then this local-to-parent transform.
    ///
    /// The result maps child coordinates directly into this transform's parent
    /// space, including exact back-side mirroring and rotation reversal.
    pub fn compose(&self, child: &Self) -> Self {
        let (rotation_degrees, side) =
            self.transform_orientation(&child.rotation_degrees, child.side);
        Self {
            position: self.transform_point(&child.position),
            rotation_degrees,
            side,
        }
    }

    /// Compose the child footprint's signed angle and mounted face in the parent board.
    fn transform_orientation(&self, rotation_degrees: &Real, side: BoardSide) -> (Real, BoardSide) {
        let reflected = self.side == BoardSide::Back;
        (
            crate::coordinates::compose_placement_angle(
                &self.rotation_degrees,
                reflected,
                rotation_degrees,
            ),
            side.after_reflection(reflected),
        )
    }
}

/// Apply one initial transform to a group of local footprints. Local
/// placement equations can then move individual members. Group transforms
/// leave routes, vias, zones and rule boundaries in module coordinates.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementGroup {
    /// Stable group identity within its layout module.
    pub id: PlacementGroupId,
    /// Local circuit instances transformed by the group.
    pub instances: Vec<CircuitInstanceId>,
    /// Group-local to module-local transform.
    pub transform: LayoutTransform,
}

/// Reusable PCB fragment bound to one reusable circuit definition.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutModule {
    /// Stable reusable layout identity.
    pub id: LayoutModuleId,
    /// Circuit definition whose local identities this module addresses.
    pub circuit: CircuitId,
    /// Module-local land patterns.
    pub land_patterns: Vec<LandPattern>,
    /// Module-local component placements.
    pub placements: Vec<PcbPlacement>,
    /// Resolve after placement groups and before board transforms.
    /// Only the resulting placements enter the flat board.
    #[cfg_attr(feature = "interchange", serde(default))]
    pub placement_constraints: Vec<PlacementConstraint>,
    /// Optional placement subassembly transforms.
    pub placement_groups: Vec<PlacementGroup>,
    /// Module-local routed copper.
    pub routes: Vec<PcbRoute>,
    /// Module-local vias.
    pub vias: Vec<PcbVia>,
    /// Rotate hatch axes with their zone. Regenerate stitching and
    /// thermal geometry from their policies in the final board frame.
    pub zones: Vec<crate::CopperZone>,
    /// Module-local keepouts. Front copper selections remain literal.
    /// A rear selection needs a stack position for every selected ID.
    pub keepouts: Vec<PcbKeepout>,
    /// Module-local rules remapped to flattened net identities.
    pub rules: PcbDesignRules,
}

/// Placement of one reusable layout module at a circuit hierarchy path.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutModuleInstance {
    /// Nonempty path from the root through instantiated children.
    /// The empty path has no child scope. Put root features on the board.
    pub hierarchy_path: Vec<SubcircuitInstanceId>,
    /// Reusable layout module to compose at that path.
    pub module: LayoutModuleId,
    /// Complete module-to-board transform, including ancestor transforms.
    /// The hierarchy path selects identities and adds no further placement.
    pub transform: LayoutTransform,
}

/// Root board plus reusable module definitions and their hierarchy bindings.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutAssembly {
    /// Board-owned outline, stackup, root placements/features, and global rules.
    pub board: PcbLayout,
    /// Reusable layout definitions.
    pub modules: Vec<LayoutModule>,
    /// Module instances bound to elaborated circuit scopes.
    pub instances: Vec<LayoutModuleInstance>,
}

/// Local module defect found before composition.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayoutModuleValidationIssue {
    /// Module circuit definition is absent from the circuit library.
    UnknownCircuit(
        /// Missing definition named by the module.
        CircuitId,
    ),
    /// Local layout intent is structurally invalid against its circuit definition.
    InvalidLocalLayout(
        /// Issues from the fragment using the parent outline and stackup.
        Vec<LayoutValidationIssue>,
    ),
    /// Two placement groups share one stable id.
    DuplicatePlacementGroup(
        /// Repeated local group ID.
        PlacementGroupId,
    ),
    /// A group references no local placement for an instance.
    UnknownGroupedPlacement {
        /// Group declaring this membership.
        group: PlacementGroupId,
        /// Local instance lacking a placement.
        instance: CircuitInstanceId,
    },
    /// A placement was listed twice, possibly within the same group.
    PlacementInMultipleGroups(
        /// Local component whose group membership is ambiguous.
        CircuitInstanceId,
    ),
    /// Structurally valid local placement predicates are not satisfied.
    UnsatisfiedPlacementConstraints(
        /// All issues reported by the local placement resolver.
        Vec<PlacementResolutionIssue>,
    ),
}

/// Failure to elaborate reusable PCB intent into one flat board.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayoutCompositionError {
    /// Circuit hierarchy could not be flattened.
    Hierarchy(
        /// Original circuit flattening error.
        HierarchyError,
    ),
    /// Two module definitions share one identity.
    DuplicateModule(
        /// Repeated layout definition key.
        LayoutModuleId,
    ),
    /// One module failed local validation.
    InvalidModule {
        /// Definition whose local contract failed.
        module: LayoutModuleId,
        /// Group, layout and placement diagnostics collected for this definition.
        issues: Vec<LayoutModuleValidationIssue>,
    },
    /// A module instance references an absent definition.
    UnknownModule(
        /// Missing layout definition requested by an instance.
        LayoutModuleId,
    ),
    /// No elaborated circuit scope exists at the authored hierarchy path.
    UnknownHierarchyPath(
        /// Authored path with no matching child occurrence.
        Vec<SubcircuitInstanceId>,
    ),
    /// The selected module belongs to another circuit definition.
    ModuleCircuitMismatch {
        /// Definition whose local contract failed.
        module: LayoutModuleId,
        /// Circuit required by the layout definition.
        expected: CircuitId,
        /// Circuit instantiated at the requested path.
        actual: CircuitId,
    },
    /// More than one layout module instance targets the same circuit scope.
    DuplicateHierarchyPath(
        /// Path already occupied by a preceding layout instance.
        Vec<SubcircuitInstanceId>,
    ),
    /// Legacy route failure. Composition now distinguishes line and arc causes.
    RouteTransform(
        /// Qualified route identity from an older diagnostic.
        RouteId,
    ),
    /// Strict endpoint ordering failed while rebuilding a transformed line.
    LineTransform {
        /// Qualified parent-board route.
        route: RouteId,
        /// Zero-based segment within this route.
        segment: usize,
        /// Original bound construction failure.
        source: hyperpath::LinePathSegmentError,
    },
    /// The transformed arc failed strict radius, incidence or chord checks.
    ArcTransform {
        /// Qualified parent-board route.
        route: RouteId,
        /// Zero-based segment within this route.
        segment: usize,
        /// Original arc failure, including unresolved predicates.
        source: hyperpath::CircularArcError,
    },
    /// A rear layer selection has no corresponding conductor in the parent stack.
    UnknownModuleLayer {
        /// Layout definition containing the reference.
        module: LayoutModuleId,
        /// Absent local conductor.
        layer: TraceLayer,
    },
    /// The reflected set of lands cannot be encoded as one inclusive span.
    DisconnectedLayerSpan {
        /// Layout definition containing the span.
        module: LayoutModuleId,
        /// First local conductor index.
        start: TraceLayer,
        /// Last local conductor index.
        end: TraceLayer,
    },
    /// The strict test for a supported orientation could not decide.
    UndecidedDirection {
        /// Qualified region or escape policy.
        constraint: String,
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last stage reached by the strict decision.
        stage: hyperlimit::Escalation,
    },
    /// A rotated direction set cannot be expressed by the four named
    /// unoriented axes and their complement.
    RoutingConstraintTransform(
        /// Qualified identifier of the affected region or escape policy.
        String,
    ),
    /// The fully composed flat PCB failed ordinary layout validation.
    InvalidComposedLayout(
        /// Flat issues, including collisions and conflicting net memberships.
        Vec<LayoutValidationIssue>,
    ),
}

impl Display for LayoutCompositionError {
    /// Summarize the failed scope, identity or geometric decision.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Hierarchy(error) => write!(formatter, "circuit hierarchy failed: {error}"),
            Self::DuplicateModule(module) => {
                write!(formatter, "duplicate layout module {}", module.as_str())
            }
            Self::InvalidModule { module, issues } => write!(
                formatter,
                "layout module {} has {} validation issue(s)",
                module.as_str(),
                issues.len()
            ),
            Self::UnknownModule(module) => {
                write!(formatter, "unknown layout module {}", module.as_str())
            }
            Self::UnknownHierarchyPath(path) => {
                write!(
                    formatter,
                    "unknown layout hierarchy path {}",
                    path_text(path)
                )
            }
            Self::ModuleCircuitMismatch {
                module,
                expected,
                actual,
            } => write!(
                formatter,
                "layout module {} belongs to {}, not {}",
                module.as_str(),
                expected.as_str(),
                actual.as_str()
            ),
            Self::DuplicateHierarchyPath(path) => {
                write!(
                    formatter,
                    "duplicate layout hierarchy path {}",
                    path_text(path)
                )
            }
            Self::RouteTransform(route) => {
                write!(formatter, "failed to transform route {}", route.as_str())
            }
            Self::LineTransform {
                route,
                segment,
                source,
            } => write!(
                formatter,
                "line {segment} on {} failed to transform ({source})",
                route.as_str()
            ),
            Self::ArcTransform {
                route,
                segment,
                source,
            } => write!(
                formatter,
                "arc {segment} on {} failed to transform ({source})",
                route.as_str()
            ),
            Self::UnknownModuleLayer { module, layer } => write!(
                formatter,
                "module {} references absent conductor {}",
                module.as_str(),
                layer.0
            ),
            Self::DisconnectedLayerSpan { module, start, end } => write!(
                formatter,
                "module {} span {}..={} has no contiguous rear mapping",
                module.as_str(),
                start.0,
                end.0
            ),
            Self::UndecidedDirection {
                constraint,
                needed,
                stage,
            } => write!(
                formatter,
                "direction for {constraint} unresolved at {stage:?} (needs {needed:?})"
            ),
            Self::RoutingConstraintTransform(constraint) => write!(
                formatter,
                "cannot represent routing direction set for {constraint} after transformation"
            ),
            Self::InvalidComposedLayout(issues) => write!(
                formatter,
                "composed layout has {} validation issue(s)",
                issues.len()
            ),
        }
    }
}

impl std::error::Error for LayoutCompositionError {
    /// Expose the original hierarchy or Hyperpath construction error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Hierarchy(source) => Some(source),
            Self::LineTransform { source, .. } => Some(source),
            Self::ArcTransform { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Evidence for one composed reusable module instance.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ComposedLayoutModule {
    /// Reusable module definition.
    pub module: LayoutModuleId,
    /// Bound circuit hierarchy path.
    pub hierarchy_path: Vec<SubcircuitInstanceId>,
    /// Number of namespaced placements emitted.
    pub placements: usize,
    /// Count of local constraints checked before the parent transform.
    pub placement_constraints: usize,
    /// Number of namespaced routes emitted.
    pub routes: usize,
    /// Number of namespaced vias emitted.
    pub vias: usize,
    /// Number of namespaced zones emitted.
    pub zones: usize,
    /// Number of namespaced keepouts emitted.
    pub keepouts: usize,
    /// Stable path-qualified placement-group identities retained as evidence.
    pub placement_groups: Vec<PlacementGroupId>,
}

/// Flat circuit/layout pair and deterministic module-composition evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutCompositionReport {
    /// Flattened circuit carrying the identities referenced by `layout`.
    pub circuit: Circuit,
    /// Structurally validated flat PCB. Each downstream operation still checks its own domain.
    pub layout: PcbLayout,
    /// One evidence record per authored module instance.
    pub modules: Vec<ComposedLayoutModule>,
}

impl LayoutAssembly {
    /// Flatten the circuit, validate every definition (even unused ones),
    /// then compose each binding in input order and validate the flat board.
    /// Each child scope accepts at most one module. The first failed phase
    /// returns a typed error and publishes no partial board.
    ///
    /// Local groups act before local constraint resolution. Root constraints
    /// stay on the board. Parent reflections reverse the stack, masks, arc
    /// traversal and tuning side. An unrepresentable span or direction set
    /// stops composition. Route reconstruction requires strict predicates.
    ///
    /// Storage scales with the expanded circuit, paths and copied features.
    /// There is no separate byte or total work limit for layout composition.
    pub fn compose(
        &self,
        circuits: &CircuitLibrary,
    ) -> Result<LayoutCompositionReport, LayoutCompositionError> {
        let flattened = circuits
            .flatten_with_scopes()
            .map_err(LayoutCompositionError::Hierarchy)?;
        let definitions = circuits
            .circuits
            .iter()
            .map(|circuit| (circuit.id.clone(), circuit))
            .collect::<BTreeMap<_, _>>();
        let mut modules = BTreeMap::new();
        for module in &self.modules {
            if modules.insert(module.id.clone(), module).is_some() {
                return Err(LayoutCompositionError::DuplicateModule(module.id.clone()));
            }
            let issues = validate_module(module, &self.board, &definitions);
            if let [LayoutModuleValidationIssue::InvalidLocalLayout(local)] = issues.as_slice()
                && let Some(layer) = local
                    .first()
                    .and_then(LayoutValidationIssue::unknown_feature_layer)
            {
                return Err(LayoutCompositionError::UnknownModuleLayer {
                    module: module.id.clone(),
                    layer,
                });
            }
            if !issues.is_empty() {
                return Err(LayoutCompositionError::InvalidModule {
                    module: module.id.clone(),
                    issues,
                });
            }
        }

        let scopes = flattened
            .scopes
            .iter()
            .map(|scope| (scope.path.clone(), scope))
            .collect::<BTreeMap<_, _>>();
        let mut claimed_paths = BTreeSet::new();
        let mut layout = self.board.clone();
        let reflected = std::cell::OnceCell::new();
        let mut evidence = Vec::new();
        for instance in &self.instances {
            if !claimed_paths.insert(instance.hierarchy_path.clone()) {
                return Err(LayoutCompositionError::DuplicateHierarchyPath(
                    instance.hierarchy_path.clone(),
                ));
            }
            let module = modules
                .get(&instance.module)
                .copied()
                .ok_or_else(|| LayoutCompositionError::UnknownModule(instance.module.clone()))?;
            let scope = scopes
                .get(&instance.hierarchy_path)
                .copied()
                .ok_or_else(|| {
                    LayoutCompositionError::UnknownHierarchyPath(instance.hierarchy_path.clone())
                })?;
            if module.circuit != scope.circuit {
                return Err(LayoutCompositionError::ModuleCircuitMismatch {
                    module: module.id.clone(),
                    expected: module.circuit.clone(),
                    actual: scope.circuit.clone(),
                });
            }
            let circuit = definitions
                .get(&module.circuit)
                .copied()
                .expect("validated module circuit must exist");
            let placements = resolved_module_placements(module, &self.board, circuit)?;
            let layers = ModuleLayers {
                module: &module.id,
                reflected: match instance.transform.side {
                    BoardSide::Front => None,
                    BoardSide::Back => Some(
                        reflected.get_or_init(|| self.board.stackup.reflected_layers().collect()),
                    ),
                },
            };
            compose_module(&mut layout, module, &placements, instance, scope, layers)?;
            evidence.push(ComposedLayoutModule {
                module: module.id.clone(),
                hierarchy_path: instance.hierarchy_path.clone(),
                placements: module.placements.len(),
                placement_constraints: module.placement_constraints.len(),
                routes: module.routes.len(),
                vias: module.vias.len(),
                zones: module.zones.len(),
                keepouts: module.keepouts.len(),
                placement_groups: module
                    .placement_groups
                    .iter()
                    .map(|group| {
                        namespaced_id::<PlacementGroupId>(
                            &path_text(&instance.hierarchy_path),
                            group.id.as_str(),
                        )
                    })
                    .collect(),
            });
        }
        let validation = layout.validate(&flattened.circuit);
        if !validation.is_valid() {
            return Err(LayoutCompositionError::InvalidComposedLayout(
                validation.issues,
            ));
        }
        Ok(LayoutCompositionReport {
            circuit: flattened.circuit,
            layout,
            modules: evidence,
        })
    }
}

/// Check group membership before applying it. If membership is invalid,
/// still check the ungrouped fragment for independent layout defects.
/// Resolve placement constraints only on a structurally valid candidate.
fn validate_module(
    module: &LayoutModule,
    board: &PcbLayout,
    definitions: &BTreeMap<CircuitId, &Circuit>,
) -> Vec<LayoutModuleValidationIssue> {
    let Some(circuit) = definitions.get(&module.circuit).copied() else {
        return vec![LayoutModuleValidationIssue::UnknownCircuit(
            module.circuit.clone(),
        )];
    };
    let mut issues = Vec::new();
    let placements = module
        .placements
        .iter()
        .map(|placement| placement.instance.clone())
        .collect::<BTreeSet<_>>();
    let mut groups = BTreeSet::new();
    let mut grouped = BTreeSet::new();
    for group in &module.placement_groups {
        if !groups.insert(group.id.clone()) {
            issues.push(LayoutModuleValidationIssue::DuplicatePlacementGroup(
                group.id.clone(),
            ));
        }
        for instance in &group.instances {
            if !placements.contains(instance) {
                issues.push(LayoutModuleValidationIssue::UnknownGroupedPlacement {
                    group: group.id.clone(),
                    instance: instance.clone(),
                });
            }
            if !grouped.insert(instance.clone()) {
                issues.push(LayoutModuleValidationIssue::PlacementInMultipleGroups(
                    instance.clone(),
                ));
            }
        }
    }
    let placements = if issues.is_empty() {
        grouped_module_placements(module)
    } else {
        module.placements.clone()
    };
    let candidate = module_layout(module, board, placements);
    let local = candidate.validate(circuit);
    if !local.is_valid() {
        issues.push(LayoutModuleValidationIssue::InvalidLocalLayout(
            local.issues,
        ));
    } else {
        let resolution = candidate.resolve_placement_constraints(circuit);
        if !resolution.issues.is_empty() {
            issues.push(
                LayoutModuleValidationIssue::UnsatisfiedPlacementConstraints(resolution.issues),
            );
        }
    }
    issues
}

/// Copy the board outline and stackup to establish the local validation domain.
/// Parent features and parent design rules do not participate in local validation.
fn module_layout(
    module: &LayoutModule,
    board: &PcbLayout,
    placements: Vec<PcbPlacement>,
) -> PcbLayout {
    PcbLayout {
        id: board.id.clone(),
        outline: board.outline.clone(),
        stackup: board.stackup.clone(),
        land_patterns: module.land_patterns.clone(),
        placements,
        placement_constraints: module.placement_constraints.clone(),
        routes: module.routes.clone(),
        vias: module.vias.clone(),
        zones: module.zones.clone(),
        keepouts: module.keepouts.clone(),
        rules: module.rules.clone(),
    }
}

/// Apply the unique group transform of each member and preserve placement order.
fn grouped_module_placements(module: &LayoutModule) -> Vec<PcbPlacement> {
    let group_by_instance = module
        .placement_groups
        .iter()
        .flat_map(|group| {
            group
                .instances
                .iter()
                .map(move |instance| (instance.clone(), &group.transform))
        })
        .collect::<BTreeMap<_, _>>();
    module
        .placements
        .iter()
        .map(|placement| {
            let mut placement = placement.clone();
            if let Some(group) = group_by_instance.get(&placement.instance) {
                placement.position = group.transform_point(&placement.position);
                (placement.rotation_degrees, placement.side) =
                    group.transform_orientation(&placement.rotation_degrees, placement.side);
            }
            placement
        })
        .collect()
}

/// Repeat the solve for this occurrence. Consume placements only after
/// checking this result, even though definition validation already succeeded.
fn resolved_module_placements(
    module: &LayoutModule,
    board: &PcbLayout,
    circuit: &Circuit,
) -> Result<Vec<PcbPlacement>, LayoutCompositionError> {
    let candidate = module_layout(module, board, grouped_module_placements(module));
    let resolution = candidate.resolve_placement_constraints(circuit);
    if !resolution.is_satisfied() {
        return Err(LayoutCompositionError::InvalidModule {
            module: module.id.clone(),
            issues: vec![
                LayoutModuleValidationIssue::UnsatisfiedPlacementConstraints(resolution.issues),
            ],
        });
    }
    Ok(resolution.placements)
}

/// Map module-local copper intent through the same physical stack order
/// used by footprint placement. All rear occurrences share one index.
struct ModuleLayers<'a> {
    /// Definition to identify when a mapping fails.
    module: &'a LayoutModuleId,
    /// Opposite stack positions, absent for the identity mounting.
    reflected: Option<&'a BTreeMap<TraceLayer, TraceLayer>>,
}

impl ModuleLayers<'_> {
    /// Keep front copper in its authored frame. Look up each rear layer
    /// by ID, including sparse or nonmonotone physical stacks.
    fn conductor(&self, layer: TraceLayer) -> Result<TraceLayer, LayoutCompositionError> {
        let Some(map) = self.reflected else {
            return Ok(layer);
        };
        map.get(&layer)
            .copied()
            .ok_or_else(|| LayoutCompositionError::UnknownModuleLayer {
                module: self.module.clone(),
                layer,
            })
    }

    /// Preserve selection order, including an explicitly empty copper keepout.
    fn selection(&self, layers: &mut [TraceLayer]) -> Result<(), LayoutCompositionError> {
        for layer in layers {
            *layer = self.conductor(*layer)?;
        }
        Ok(())
    }

    /// The validated stack permutation is injective. Its image is an inclusive
    /// span exactly when its extrema enclose as many IDs as there are lands.
    /// Inspect every land because physical order can differ from ID order.
    fn span(
        &self,
        start: &mut TraceLayer,
        end: &mut TraceLayer,
    ) -> Result<(), LayoutCompositionError> {
        if self.reflected.is_none() {
            return Ok(());
        }
        let mut low = self.conductor(*start)?;
        let mut high = low;
        for index in (start.0..=end.0).skip(1) {
            let layer = self.conductor(TraceLayer(index))?;
            low = low.min(layer);
            high = high.max(layer);
        }
        if high.0 - low.0 != end.0 - start.0 {
            return Err(LayoutCompositionError::DisconnectedLayerSpan {
                module: self.module.clone(),
                start: *start,
                end: *end,
            });
        }
        (*start, *end) = (low, high);
        Ok(())
    }

    /// Exchange surface treatments even when a middle conductor maps to itself.
    fn mask(&self, mask: &mut crate::ViaMaskIntent) {
        if self.reflected.is_some() {
            std::mem::swap(&mut mask.front, &mut mask.back);
        }
    }
}

/// Append one validated fragment to a private candidate. Use the electrical
/// scope for nets and instances, and path-qualified IDs for local PCB data.
/// Discard the entire candidate if any later transformation fails.
fn compose_module(
    output: &mut PcbLayout,
    module: &LayoutModule,
    local_placements: &[PcbPlacement],
    instance: &LayoutModuleInstance,
    scope: &FlattenedCircuitScope,
    layers: ModuleLayers<'_>,
) -> Result<(), LayoutCompositionError> {
    let prefix = path_text(&instance.hierarchy_path);
    let pattern_map = module
        .land_patterns
        .iter()
        .map(|pattern| {
            let id = namespaced_id::<LandPatternId>(&prefix, pattern.id.as_str());
            let mut pattern = pattern.clone();
            let source = pattern.id.clone();
            pattern.id = id.clone();
            output.land_patterns.push(pattern);
            (source, id)
        })
        .collect::<BTreeMap<_, _>>();
    for placement in local_placements {
        let mut placement = placement.clone();
        placement.position = instance.transform.transform_point(&placement.position);
        (placement.rotation_degrees, placement.side) = instance
            .transform
            .transform_orientation(&placement.rotation_degrees, placement.side);
        placement.instance = scope
            .instances
            .get(&placement.instance)
            .expect("validated module placement must map to flattened instance")
            .clone();
        placement.land_pattern = pattern_map
            .get(&placement.land_pattern)
            .expect("validated module pattern must exist")
            .clone();
        output.placements.push(placement);
    }
    for route in &module.routes {
        let mut route = route.clone();
        route.id = namespaced_id::<RouteId>(&prefix, route.id.as_str());
        route.net = remap_net(scope, &route.net);
        route.layer = layers.conductor(route.layer)?;
        route.segments = route
            .segments
            .iter()
            .enumerate()
            .map(|(index, segment)| {
                transform_segment(segment, &instance.transform, &route.id, index)
            })
            .collect::<Result<_, _>>()?;
        output.routes.push(route);
    }
    for via in &module.vias {
        let mut via = via.clone();
        via.id = namespaced_id::<ViaId>(&prefix, via.id.as_str());
        via.net = remap_net(scope, &via.net);
        via.center = instance.transform.transform_point(&via.center);
        layers.span(&mut via.start_layer, &mut via.end_layer)?;
        layers.mask(&mut via.mask);
        output.vias.push(via);
    }
    for zone in &module.zones {
        let mut zone = zone.clone();
        zone.id = namespaced_id::<ZoneId>(&prefix, zone.id.as_str());
        zone.net = remap_net(scope, &zone.net);
        zone.boundary = zone
            .boundary
            .iter()
            .map(|point| instance.transform.transform_point(point))
            .collect();
        zone.layer = layers.conductor(zone.layer)?;
        if let Some(grid) = &mut zone.stitching {
            layers.span(&mut grid.start_layer, &mut grid.end_layer)?;
            layers.mask(&mut grid.mask);
        }
        if let crate::CopperZoneFill::Hatched { angle_degrees, .. } = &mut zone.fill {
            *angle_degrees = crate::coordinates::compose_placement_angle(
                &instance.transform.rotation_degrees,
                instance.transform.side == BoardSide::Back,
                angle_degrees,
            );
        }
        output.zones.push(zone);
    }
    for keepout in &module.keepouts {
        let mut keepout = keepout.clone();
        keepout.id = namespaced_id::<KeepoutId>(&prefix, keepout.id.as_str());
        keepout.boundary = keepout
            .boundary
            .iter()
            .map(|point| instance.transform.transform_point(point))
            .collect();
        if let crate::KeepoutScope::Copper(selection) = &mut keepout.scope {
            layers.selection(selection)?;
        }
        output.keepouts.push(keepout);
    }
    for style in &module.rules.via_styles {
        let mut style = style.clone();
        style.id = namespaced_id::<ViaStyleId>(&prefix, style.id.as_str());
        for span in &mut style.allowed_spans {
            layers.span(&mut span.start_layer, &mut span.end_layer)?;
        }
        layers.mask(&mut style.mask);
        output.rules.via_styles.push(style);
    }
    for class in &module.rules.net_classes {
        let mut class = class.clone();
        class.id = namespaced_id::<NetClassId>(&prefix, class.id.as_str());
        class.parent = class
            .parent
            .as_ref()
            .map(|parent| namespaced_id::<NetClassId>(&prefix, parent.as_str()));
        class.nets = class.nets.iter().map(|net| remap_net(scope, net)).collect();
        class.preferred_via_style = class
            .preferred_via_style
            .as_ref()
            .map(|style| namespaced_id::<ViaStyleId>(&prefix, style.as_str()));
        output.rules.net_classes.push(class);
    }
    for pair in &module.rules.differential_pairs {
        let mut pair = pair.clone();
        pair.id = namespaced_id::<DifferentialPairId>(&prefix, pair.id.as_str());
        pair.positive = remap_net(scope, &pair.positive);
        pair.negative = remap_net(scope, &pair.negative);
        output.rules.differential_pairs.push(pair);
    }
    for region in &module.rules.route_constraint_regions {
        let mut region = region.clone();
        region.id = namespaced_id::<RouteConstraintRegionId>(&prefix, region.id.as_str());
        region.boundary = region
            .boundary
            .iter()
            .map(|point| instance.transform.transform_point(point))
            .collect();
        region.nets = region
            .nets
            .iter()
            .map(|net| remap_net(scope, net))
            .collect();
        layers.selection(&mut region.allowed_layers)?;
        region.allowed_directions = transform_directions(
            &region.allowed_directions,
            &instance.transform,
            region.id.as_str(),
        )?;
        output.rules.route_constraint_regions.push(region);
    }
    for region in &module.rules.route_rule_regions {
        let mut region = region.clone();
        region.id = namespaced_id::<RouteRuleRegionId>(&prefix, region.id.as_str());
        region.boundary = region
            .boundary
            .iter()
            .map(|point| instance.transform.transform_point(point))
            .collect();
        region.nets = region
            .nets
            .iter()
            .map(|net| remap_net(scope, net))
            .collect();
        output.rules.route_rule_regions.push(region);
    }
    for policy in &module.rules.escape_policies {
        let mut policy = policy.clone();
        policy.id = namespaced_id::<EscapePolicyId>(&prefix, policy.id.as_str());
        policy.instances = policy
            .instances
            .iter()
            .map(|local| {
                scope
                    .instances
                    .get(local)
                    .expect("validated escape-policy instance must map to flattened scope")
                    .clone()
            })
            .collect();
        policy.nets = policy
            .nets
            .iter()
            .map(|net| remap_net(scope, net))
            .collect();
        layers.selection(&mut policy.allowed_layers)?;
        policy.allowed_directions = transform_directions(
            &policy.allowed_directions,
            &instance.transform,
            policy.id.as_str(),
        )?;
        output.rules.escape_policies.push(policy);
    }
    for pattern in &module.rules.length_tuning_patterns {
        let mut pattern = pattern.clone();
        pattern.id = namespaced_id::<LengthTuningPatternId>(&prefix, pattern.id.as_str());
        pattern.net = remap_net(scope, &pattern.net);
        pattern.route = pattern
            .route
            .as_ref()
            .map(|route| namespaced_id::<RouteId>(&prefix, route.as_str()));
        pattern.region = pattern
            .region
            .iter()
            .map(|point| instance.transform.transform_point(point))
            .collect();
        if instance.transform.side == BoardSide::Back {
            pattern.side = match pattern.side {
                LengthTuningSide::Left => LengthTuningSide::Right,
                LengthTuningSide::Right => LengthTuningSide::Left,
            };
        }
        output.rules.length_tuning_patterns.push(pattern);
    }
    for group in &module.rules.phase_tuning_groups {
        let mut group = group.clone();
        group.id = namespaced_id::<PhaseTuningGroupId>(&prefix, group.id.as_str());
        group.patterns = group
            .patterns
            .iter()
            .map(|pattern| namespaced_id::<LengthTuningPatternId>(&prefix, pattern.as_str()))
            .collect();
        group.differential_pair = group
            .differential_pair
            .as_ref()
            .map(|pair| namespaced_id::<DifferentialPairId>(&prefix, pair.as_str()));
        output.rules.phase_tuning_groups.push(group);
    }
    Ok(())
}

/// Transform unoriented directions modulo a half turn. The four named
/// axes are spaced by 45 degrees. Their complement is preserved only by
/// permutations of those axes. The full set is invariant under any rotation.
/// Translation never enters the decision.
fn transform_directions(
    directions: &[RouteDirection],
    transform: &LayoutTransform,
    constraint: &str,
) -> Result<Vec<RouteDirection>, LayoutCompositionError> {
    use RouteDirection::{Arbitrary, DiagonalFalling, DiagonalRising, Horizontal, Vertical};
    // Local validation guarantees unique entries.
    if directions.len() == 5 {
        return Ok(vec![
            Horizontal,
            Vertical,
            DiagonalRising,
            DiagonalFalling,
            Arbitrary,
        ]);
    }
    let refused = |needed, stage| LayoutCompositionError::UndecidedDirection {
        constraint: constraint.into(),
        needed,
        stage,
    };
    let sign = |value: &Real| match classify_real_sign(value, crate::PREDICATE_POLICY) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(refused(needed, stage)),
    };
    let radians = transform.rotation_degrees.to_radians();
    let dx = radians.clone().cos();
    let dy = radians.sin();
    let x = sign(&dx)?;
    let y = sign(&dy)?;
    let turn = if y == Sign::Zero {
        0
    } else if x == Sign::Zero {
        2
    } else if crate::predicate::required_order(&(&dx * &dx), &(&dy * &dy))
        .map_err(|e| refused(e.needed, e.stage))?
        .is_eq()
    {
        if x == y { 1 } else { 3 }
    } else {
        return Err(LayoutCompositionError::RoutingConstraintTransform(
            constraint.to_owned(),
        ));
    };
    let mut transformed = Vec::with_capacity(directions.len());
    for direction in directions {
        let index = match direction {
            Horizontal => 0,
            DiagonalRising => 1,
            Vertical => 2,
            DiagonalFalling => 3,
            Arbitrary => {
                transformed.push(Arbitrary);
                continue;
            }
        };
        let offset = match transform.side {
            BoardSide::Front => index,
            BoardSide::Back => 4 - index,
        };
        transformed
            .push([Horizontal, DiagonalRising, Vertical, DiagonalFalling][(turn + offset) % 4]);
    }
    transformed.sort_unstable();
    Ok(transformed)
}

/// Rebuild ordered bounds and arc incidence under the strict circuit
/// policy. Reflection reverses arc sweep. Béziers retain all four points.
fn transform_segment(
    segment: &PcbRouteSegment,
    transform: &LayoutTransform,
    route: &RouteId,
    index: usize,
) -> Result<PcbRouteSegment, LayoutCompositionError> {
    Ok(match segment {
        PcbRouteSegment::Line(line) => PcbRouteSegment::Line(
            LinePathSegment::new(
                transform.transform_point(line.start()),
                transform.transform_point(line.end()),
                crate::PREDICATE_POLICY,
            )
            .map_err(|source| LayoutCompositionError::LineTransform {
                route: route.clone(),
                segment: index,
                source,
            })?,
        ),
        PcbRouteSegment::CircularArc(arc) => {
            let direction = match (transform.side, arc.direction()) {
                (BoardSide::Front, direction) => direction,
                (BoardSide::Back, ArcDirection::Ccw) => ArcDirection::Cw,
                (BoardSide::Back, ArcDirection::Cw) => ArcDirection::Ccw,
            };
            PcbRouteSegment::CircularArc(
                ExplicitCircularArc::new(
                    transform.transform_point(arc.center()),
                    arc.radius().clone(),
                    transform.transform_point(arc.start()),
                    transform.transform_point(arc.end()),
                    direction,
                    crate::PREDICATE_POLICY,
                )
                .map_err(|source| LayoutCompositionError::ArcTransform {
                    route: route.clone(),
                    segment: index,
                    source,
                })?,
            )
        }
        PcbRouteSegment::CubicBezier(bezier) => PcbRouteSegment::CubicBezier(CubicBezier::new(
            transform.transform_point(bezier.start()),
            transform.transform_point(bezier.control0()),
            transform.transform_point(bezier.control1()),
            transform.transform_point(bezier.end()),
        )),
    })
}

/// Resolve a validated local net through the complete child occurrence map.
/// A bound input can name a parent net shared by several occurrences.
fn remap_net(scope: &FlattenedCircuitScope, net: &NetId) -> NetId {
    scope
        .nets
        .get(net)
        .expect("validated module net must map to flattened scope")
        .clone()
}

/// Match circuit flattening's path encoding for layout-local references.
fn namespaced_id<T>(path: &str, local: &str) -> T
where
    T: StableId,
{
    T::from_text(crate::hierarchy::qualified_name(path, local))
}

/// Construct one of the PCB identity types that admit all nonempty names.
trait StableId {
    /// Accept a qualified, nonempty path and leaf.
    fn from_text(text: String) -> Self;
}

/// Delegate qualified names to each identity’s ordinary constructor.
macro_rules! stable_id {
    ($($identity:ty),+ $(,)?) => {
        $(
            impl StableId for $identity {
                /// Preserve the complete escaped spelling and its distinct identity type.
                fn from_text(text: String) -> Self {
                    <$identity>::new(text)
                        .expect("qualified nonempty stable ids remain nonempty")
                }
            }
        )+
    };
}

stable_id!(
    LandPatternId,
    RouteId,
    ViaId,
    ZoneId,
    KeepoutId,
    NetClassId,
    ViaStyleId,
    DifferentialPairId,
    PlacementGroupId,
    RouteConstraintRegionId,
    RouteRuleRegionId,
    EscapePolicyId,
    LengthTuningPatternId,
    PhaseTuningGroupId,
);
