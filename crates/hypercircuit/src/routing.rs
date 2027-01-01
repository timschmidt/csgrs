//! Board-level routing handoff to exact `hyperpath` route carriers.
//!
//! Hypercircuit owns terminal/net/layout meaning. Hyperpath owns proposed path
//! geometry and its certification. This module preserves that boundary in both
//! directions without making either crate infer the other's identities.

use crate::predicate::{RealPredicateExt as _, UndecidedOrder, required_order};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use hyperlattice::Point2;
use hyperpath::{
    MeanderKeepout, NetId as RoutingNetId, PcbTrace, PcbViaStack, SpecctraKeepoutRecord,
    SpecctraLayerAlias, SpecctraNetAlias, SpecctraRoute, SpecctraRouteRuleRecord, TraceLayer,
    ViaDrillIntent,
};

use crate::{
    Circuit, CircuitInstanceId, EscapePolicy, KeepoutId, KeepoutScope, LengthTuningPattern,
    NetClassId, NetId, PadId, PcbLayout, PcbRoute, PcbRouteSegment, PcbVia, PhaseTuningGroup,
    PinRef, Plating, Real, ResolvedNetClass, RouteConstraintRegion, RouteId, RouteRuleRegion,
    RoutingNetAliases, StackupLayerKind, ViaId, ViaStyle,
};

/// One exact placed pad terminal supplied to a board router.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingTerminal {
    /// Logical instance owning the terminal.
    pub instance: CircuitInstanceId,
    /// Logical pin bound to the terminal net.
    pub pin: PinRef,
    /// Physical land-pattern pad.
    pub pad: PadId,
    /// Circuit-owned logical net.
    pub net: NetId,
    /// Numeric alias consumed by hyperpath.
    pub routing_net: RoutingNetId,
    /// Exact board-space pad center.
    pub center: Point2,
    /// Physical conductor layers carrying this pad after side placement.
    pub layers: Vec<TraceLayer>,
}

/// Retained intent that cannot enter the current hyperpath routing carrier.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RoutingProblemOmission {
    /// The class lacks a clearance or supplies neither preferred nor minimum width.
    IncompleteNetClass(
        /// Class skipped when building the per-net rule list.
        NetClassId,
    ),
    /// The boundary lacks three vertices or some edge lacks certified axis alignment.
    NonOrthogonalKeepout(
        /// Keepout whose boundary could not be lowered.
        KeepoutId,
    ),
    /// Via-only keepout needs a typed via-placement carrier.
    ViaOnlyKeepout(
        /// Keepout that applies only to via placement.
        KeepoutId,
    ),
}

/// Exact board-level route problem assembled from retained circuit/layout intent.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingProblem {
    /// Stable logical-to-numeric mapping used for every route object.
    pub aliases: RoutingNetAliases,
    /// Human-readable aliases for route interchange and diagnostics.
    pub net_aliases: Vec<SpecctraNetAlias>,
    /// Physical conductor-layer aliases.
    pub layer_aliases: Vec<SpecctraLayerAlias>,
    /// Placed pad terminals requiring connectivity.
    pub terminals: Vec<RoutingTerminal>,
    /// Existing/fixed copper routes supplied as exact obstacles or seeds.
    pub existing: SpecctraRoute,
    /// Circuit-owned via semantics in authored order followed by the derived stitching sites.
    pub existing_vias: Vec<PcbVia>,
    /// Fully specified width and clearance rules. A preferred width is
    /// raised to the effective minimum when the minimum is greater.
    pub rules: Vec<SpecctraRouteRuleRecord>,
    /// Complete circuit-owned net classes, including named via-style selection.
    pub net_classes: Vec<ResolvedNetClass>,
    /// Named circuit-owned via constructions available to route adapters.
    pub via_styles: Vec<ViaStyle>,
    /// Route-search keepouts with a certified axis per edge. The handoff
    /// does not establish simplicity, nonzero area or distinct vertices.
    pub keepouts: Vec<SpecctraKeepoutRecord>,
    /// Circuit-owned polygonal routing constraints retained beside geometry carriers.
    pub route_constraint_regions: Vec<RouteConstraintRegion>,
    /// Circuit-owned regional width/clearance overrides retained for exact search.
    pub route_rule_regions: Vec<RouteRuleRegion>,
    /// Circuit-owned terminal escape policies retained beside geometry carriers.
    pub escape_policies: Vec<EscapePolicy>,
    /// Circuit-owned post-route length-tuning requests retained for proposal replay.
    pub length_tuning_patterns: Vec<LengthTuningPattern>,
    /// Circuit-owned atomic phase groups over retained length-tuning requests.
    pub phase_tuning_groups: Vec<PhaseTuningGroup>,
}

/// Routing problem plus an audit of policy not representable by hyperpath.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingProblemReport {
    /// Exact routable subset.
    pub problem: RoutingProblem,
    /// Explicit, source-addressable handoff losses.
    pub omissions: Vec<RoutingProblemOmission>,
    /// Deterministic zone-derived vias included in the fixed route inventory.
    pub stitching_realizations: Vec<crate::ZoneStitchingEvidence>,
}

/// Process intent missing from an otherwise representable route candidate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RoutingSolutionOmission {
    /// A newly proposed via has no router-carried mask opening/tenting intent.
    ViaMaskIntentUnavailable(
        /// Number of unmatched candidate vias assigned the default mask intent.
        usize,
    ),
}

/// A proposal mapped back to circuit-owned net identities.
/// Validate the resulting layout before treating its copper as accepted.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingSolution {
    /// Semantic copper routes. [`Self::from_hyperpath`] emits one per line,
    /// circular arc or cubic Bézier, grouped in that order.
    pub routes: Vec<PcbRoute>,
    /// Semantic vias with retained drill/plating intent.
    pub vias: Vec<PcbVia>,
    /// Process information unavailable when reconstructing the candidate.
    pub omissions: Vec<RoutingSolutionOmission>,
}

/// Terminal status of exact route-quality evaluation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RoutingQualityStatus {
    /// Every multi-terminal net supplied both a routed length and a terminal tree.
    /// This also covers a problem with no multi-terminal nets.
    Complete,
    /// At least one multi-terminal problem net has no routed geometry.
    Incomplete,
    /// Candidate geometry or exact ordering prevented a complete measurement.
    Unmeasurable,
}

/// Source-addressable reason exact route-quality evidence is incomplete.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RoutingQualityIssue {
    /// No candidate segment was supplied for a net with at least two terminals.
    MissingRoute(
        /// Net with no route records or only empty segment lists.
        NetId,
    ),
    /// The straight-segment metric stopped at a circular arc or cubic Bézier.
    UnsupportedCurvedRoute(
        /// First route on this net with an unsupported segment.
        RouteId,
    ),
    /// The straight-segment metric could not construct an exact length.
    SegmentLength {
        /// Candidate route containing the first failed measurement on this net.
        route: RouteId,
        /// Zero-based index in the route’s segment list.
        segment: usize,
        /// Scalar error retained after any exact norm recovery.
        source: hyperreal::Problem,
    },
    /// The terminal spanning tree could not be computed exactly.
    IndeterminateMetric(
        /// Net whose tree length is absent.
        NetId,
    ),
}

/// Exact benchmark evidence for one logical routed net.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingQualityNetEvidence {
    /// Logical net.
    pub net: NetId,
    /// Number of retained placed-pad terminals in the routing problem.
    pub terminals: usize,
    /// Number of semantic route objects in the candidate.
    pub routes: usize,
    /// Exact straight-segment centerline length, absent when unmeasurable or unrouted.
    pub routed_length: Option<Real>,
    /// Euclidean minimum spanning tree length on terminal centers alone.
    /// A network with additional junctions can be shorter.
    pub terminal_mst_length: Option<Real>,
    /// Routed length minus the terminal tree length. May be negative.
    pub excess_length: Option<Real>,
    /// Routed length divided by the tree length when both are available and the divisor is positive.
    pub stretch: Option<Real>,
    /// Candidate vias assigned to this net.
    pub vias: usize,
}

/// Aggregate exact route-quality evidence suitable for deterministic fixtures.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutingQualityReport {
    /// Terminal outcome.
    pub status: RoutingQualityStatus,
    /// Per-net evidence in stable logical-net order.
    pub nets: Vec<RoutingQualityNetEvidence>,
    /// Exact aggregate candidate centerline length when every net is measurable.
    pub routed_length: Option<Real>,
    /// Sum of the terminal tree lengths, absent if any tree is unavailable.
    pub terminal_mst_length: Option<Real>,
    /// Aggregate routed length minus aggregate tree length, possibly negative.
    pub excess_length: Option<Real>,
    /// Ratio of aggregate lengths when defined. Shared branches can give a ratio below one.
    pub stretch: Option<Real>,
    /// Total candidate via count over measured problem nets.
    pub vias: usize,
    /// Typed missing/unsupported/indeterminate evidence.
    pub issues: Vec<RoutingQualityIssue>,
}

impl RoutingQualityNetEvidence {
    /// Borrow the Euclidean minimum spanning tree length on this net's
    /// terminal centers. A route with additional junctions can be shorter.
    /// Coincident centers can give zero. An unresolved tree gives `None`,
    /// independently of whether the candidate has measurable segments.
    pub const fn terminal_mst_length(&self) -> Option<&Real> {
        self.terminal_mst_length.as_ref()
    }
}

impl RoutingQualityReport {
    /// Borrow the sum of the terminal tree lengths for all nets with
    /// at least two terminals. An empty sum is zero. If any tree was
    /// undecidable the sum is absent. This baseline neither measures
    /// connectivity nor bounds the length of routes with shared junctions.
    pub const fn terminal_mst_length(&self) -> Option<&Real> {
        self.terminal_mst_length.as_ref()
    }
}

/// Part of a proposed via that still needs an equality proof before reuse.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaMatchCheck {
    /// Both board coordinates of the via center must agree.
    Center,
    /// Full copper diameters must agree.
    LandDiameter,
    /// Full drill diameters must agree.
    DrillDiameter,
}

/// Structural failure at the circuit/layout/hyperpath boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RoutingAdapterError {
    /// Local land or drill geometry could not be admitted.
    PadGeometry(
        /// Pattern, pad and original geometry failure.
        Box<crate::PadGeometryIssue>,
    ),
    /// A board or routing rule dimension needs a proof or a fresh work scope.
    Dimension(
        /// Original source and predicate or solver refusal.
        crate::LayoutDimensionError,
    ),
    /// A retained route needs another proof or a fresh work scope.
    RouteGeometry(
        /// Original route identity and strict comparison or solver receipt.
        crate::RouteGeometryError,
    ),
    /// Stitching resources were denied before the complete via inventory was available.
    Stitching(
        /// Original grid limit or solver denial.
        crate::ZoneStitchingError,
    ),
    /// Circuit structure must validate before terminal lowering.
    InvalidCircuit,
    /// PCB structure must validate before terminal lowering.
    InvalidLayout,
    /// A terminal or fixed obstacle refers to a conductor outside the stack.
    UnknownPadLayer {
        /// Placed component owning the pad.
        instance: CircuitInstanceId,
        /// Physical pad in the local pattern.
        pad: PadId,
        /// Unresolved conductor ID before reflection.
        layer: TraceLayer,
    },
    /// A semantic object referenced a circuit net without a numeric alias.
    MissingNetAlias(
        /// Logical net that could not be encoded.
        NetId,
    ),
    /// The preferred and minimum widths could not be ordered for a routing rule.
    UndecidedWidth {
        /// Most-derived class supplying the effective width pair.
        class: crate::NetClassId,
        /// Refinement needed to choose an admissible width.
        needed: hyperlimit::RefinementNeed,
        /// Last strict comparison stage.
        stage: hyperlimit::Escalation,
    },
    /// Existing semantic route could not become exact swept geometry.
    InvalidExistingRoute(
        /// Source route whose conversion failed.
        RouteId,
        /// Failure to certify the common wire width.
        hyperpath::DimensionError,
    ),
    /// Existing semantic via could not become an exact hyperpath via.
    InvalidExistingVia(
        /// Authored or derived via whose conversion failed.
        ViaId,
        /// First rejected layer or dimension guard.
        hyperpath::ViaError,
    ),
    /// Candidate route used a numeric net not declared by this problem.
    UnknownCandidateNet(
        /// Unrecognized numeric alias in the candidate.
        RoutingNetId,
    ),
    /// Candidate via did not retain a drill diameter.
    MissingCandidateViaDrill(
        /// Zero-based candidate via index.
        usize,
    ),
    /// No mismatch was proved and the first available source may own the candidate.
    IndeterminateCandidateVia {
        /// Zero-based index in the candidate via list.
        candidate: usize,
        /// Existing via whose process intent might need to be reused.
        existing: ViaId,
        /// First unproved equality in center, land and drill order.
        check: ViaMatchCheck,
        /// Refinement or capability needed for that equality.
        needed: hyperlimit::RefinementNeed,
        /// Stage reached by the strict comparison.
        stage: hyperlimit::Escalation,
    },
    /// Two route or via records in the same family would share an identity.
    IdentityCollision(
        /// First repeated identifier in the source or combined collection.
        String,
    ),
}

impl std::fmt::Display for RoutingAdapterError {
    /// Preserve the offending identity or index and delegate stitching errors.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::PadGeometry(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::Dimension(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::RouteGeometry(issue) => std::fmt::Display::fmt(issue, formatter),
            Self::Stitching(error) => std::fmt::Display::fmt(error, formatter),
            Self::InvalidCircuit => formatter.write_str("circuit is invalid for routing"),
            Self::InvalidLayout => formatter.write_str("layout is invalid for routing"),
            Self::UnknownPadLayer {
                instance,
                pad,
                layer,
            } => write!(
                formatter,
                "pad {} on {} refers to unknown conductor {}",
                pad.as_str(),
                instance.as_str(),
                layer.0
            ),
            Self::MissingNetAlias(net) => {
                write!(
                    formatter,
                    "routing net alias is missing for {}",
                    net.as_str()
                )
            }
            Self::UndecidedWidth {
                class,
                needed,
                stage,
            } => write!(
                formatter,
                "cannot order widths for class {} at {stage:?}, needs {needed:?}",
                class.as_str()
            ),
            Self::InvalidExistingRoute(route, error) => {
                write!(formatter, "cannot lower route {}: {error}", route.as_str())
            }
            Self::InvalidExistingVia(via, error) => {
                write!(formatter, "cannot lower via {}: {error}", via.as_str())
            }
            Self::UnknownCandidateNet(net) => {
                write!(formatter, "candidate uses unknown routing net {}", net.0)
            }
            Self::MissingCandidateViaDrill(index) => {
                write!(formatter, "candidate via {index} has no drill diameter")
            }
            Self::IndeterminateCandidateVia {
                candidate,
                existing,
                check,
                needed,
                stage,
            } => {
                write!(
                    formatter,
                    "candidate via {candidate} may match {} on {check:?}, needs {needed:?} after {stage:?}",
                    existing.as_str()
                )
            }
            Self::IdentityCollision(identity) => {
                write!(formatter, "routed feature identity collides: {identity}")
            }
        }
    }
}

impl std::error::Error for RoutingAdapterError {
    /// Expose the pad, dimension, route or stitching failure that prevented publication.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::PadGeometry(issue) => Some(issue.as_ref()),
            Self::Dimension(issue) => Some(issue),
            Self::RouteGeometry(issue) => Some(issue),
            Self::Stitching(error) => Some(error),
            Self::InvalidExistingRoute(_, source) => Some(source),
            Self::InvalidExistingVia(_, source) => Some(source),
            _ => None,
        }
    }
}

impl RoutingProblemReport {
    /// Validate the circuit and board before lowering placed terminals,
    /// routes, authored vias and realized stitching vias. Rear terminals
    /// reflect across conductor positions. An unknown terminal layer, missing alias,
    /// failed copper conversion or denied stitching request stops the handoff.
    /// A first layout issue of [dimension](crate::LayoutDimensionError)
    /// or [route geometry](crate::RouteGeometryError)
    /// retains the source identity and cause through the adapter.
    /// When a complete rule has both widths, use the larger for each member.
    /// An undecided order stops emission with [`RoutingAdapterError::UndecidedWidth`].
    ///
    /// Check [`Self::omissions`] for incomplete class rules, via-only keepouts
    /// and boundaries without certified orthogonal edges. Component-only
    /// keepouts do not enter the routing problem. The full resolved classes
    /// remain available even when no per-net rule could be emitted.
    pub fn from_layout(circuit: &Circuit, layout: &PcbLayout) -> Result<Self, RoutingAdapterError> {
        if !circuit.validate().is_valid() {
            return Err(RoutingAdapterError::InvalidCircuit);
        }
        let validation = layout.validate(circuit);
        if !validation.is_valid() {
            if let Some(crate::LayoutValidationIssue::UnknownPadLayer {
                land_pattern,
                pad,
                layer,
            }) = validation.issues.first()
                && let Some(placement) = layout
                    .placements
                    .iter()
                    .find(|p| &p.land_pattern == land_pattern)
            {
                return Err(RoutingAdapterError::UnknownPadLayer {
                    instance: placement.instance.clone(),
                    pad: pad.clone(),
                    layer: *layer,
                });
            }
            return Err(match validation.issues.into_iter().next() {
                Some(crate::LayoutValidationIssue::PadGeometry(issue)) => {
                    RoutingAdapterError::PadGeometry(issue)
                }
                Some(crate::LayoutValidationIssue::RouteGeometry(issue)) => {
                    RoutingAdapterError::RouteGeometry(issue)
                }
                issue => issue.and_then(|i| i.dimension_error()).map_or(
                    RoutingAdapterError::InvalidLayout,
                    RoutingAdapterError::Dimension,
                ),
            });
        }

        let aliases = RoutingNetAliases::from_circuit(circuit)
            .map_err(|_| RoutingAdapterError::InvalidCircuit)?;
        let net_aliases = aliases
            .iter()
            .map(|(logical, numeric)| SpecctraNetAlias {
                net: numeric,
                name: logical.as_str().to_owned(),
            })
            .collect();
        let layer_aliases = layout
            .stackup
            .layers
            .iter()
            .filter_map(|layer| match layer.kind {
                StackupLayerKind::Conductor(index) => Some(SpecctraLayerAlias {
                    layer: index,
                    name: layer.name.clone(),
                }),
                _ => None,
            })
            .collect();

        let terminals = routing_terminals(circuit, layout, &aliases)?;
        let mut traces = Vec::<PcbTrace>::new();
        let mut arcs = Vec::new();
        let mut beziers = Vec::new();
        for route in &layout.routes {
            let net = aliases
                .get(&route.net)
                .ok_or_else(|| RoutingAdapterError::MissingNetAlias(route.net.clone()))?;
            let lowered = route.to_hyperpath(net).map_err(|error| {
                RoutingAdapterError::InvalidExistingRoute(route.id.clone(), error)
            })?;
            traces.extend(lowered.traces().iter().cloned());
            arcs.extend(lowered.arcs().iter().cloned());
            beziers.extend(lowered.beziers().iter().cloned());
        }
        let stitching = layout
            .realize_stitching_vias()
            .map_err(RoutingAdapterError::Stitching)?;
        let mut vias = Vec::<PcbViaStack>::new();
        for via in layout.vias.iter().chain(&stitching.vias) {
            let net = aliases
                .get(&via.net)
                .ok_or_else(|| RoutingAdapterError::MissingNetAlias(via.net.clone()))?;
            vias.push(
                via.to_hyperpath(net).map_err(|error| {
                    RoutingAdapterError::InvalidExistingVia(via.id.clone(), error)
                })?,
            );
        }

        let resolved_net_classes = layout
            .rules
            .resolve_net_classes()
            .expect("validated layout has resolvable net classes");
        let mut omissions = Vec::new();
        let mut rules = Vec::new();
        for class in &resolved_net_classes {
            let width = class
                .preferred_trace_width
                .as_ref()
                .or(class.min_trace_width.as_ref());
            let (Some(clearance), Some(width)) = (&class.min_clearance, width) else {
                omissions.push(RoutingProblemOmission::IncompleteNetClass(class.id.clone()));
                continue;
            };
            let width = if let (Some(preferred), Some(minimum)) =
                (&class.preferred_trace_width, &class.min_trace_width)
                && !class.nets.is_empty()
                && crate::predicate::required_order(preferred, minimum)
                    .map_err(|error| RoutingAdapterError::UndecidedWidth {
                        class: class.id.clone(),
                        needed: error.needed,
                        stage: error.stage,
                    })?
                    .is_lt()
            {
                minimum
            } else {
                width
            };
            for logical in &class.nets {
                let net = aliases
                    .get(logical)
                    .ok_or_else(|| RoutingAdapterError::MissingNetAlias(logical.clone()))?;
                rules.push(SpecctraRouteRuleRecord {
                    net: Some(net),
                    layer: None,
                    clearance: clearance.clone(),
                    width: width.clone(),
                });
            }
        }

        let mut keepouts = Vec::new();
        for keepout in &layout.keepouts {
            if keepout.scope.is_empty() {
                continue;
            }
            let layers = match &keepout.scope {
                KeepoutScope::All => vec![None],
                KeepoutScope::Copper(layers) => layers.iter().copied().map(Some).collect(),
                KeepoutScope::Vias => {
                    omissions.push(RoutingProblemOmission::ViaOnlyKeepout(keepout.id.clone()));
                    continue;
                }
                KeepoutScope::Components => continue,
            };
            if !is_orthogonal_loop(&keepout.boundary) {
                omissions.push(RoutingProblemOmission::NonOrthogonalKeepout(
                    keepout.id.clone(),
                ));
                continue;
            }
            keepouts.extend(layers.into_iter().map(|layer| SpecctraKeepoutRecord {
                layer,
                keepout: MeanderKeepout::OrthogonalPolygon {
                    vertices: keepout.boundary.clone(),
                },
            }));
        }

        Ok(Self {
            problem: RoutingProblem {
                aliases,
                net_aliases,
                layer_aliases,
                terminals,
                existing: SpecctraRoute::with_curves(traces, vias, arcs, beziers),
                existing_vias: layout.vias.iter().chain(&stitching.vias).cloned().collect(),
                rules,
                net_classes: resolved_net_classes,
                via_styles: layout.rules.via_styles.clone(),
                keepouts,
                route_constraint_regions: layout.rules.route_constraint_regions.clone(),
                route_rule_regions: layout.rules.route_rule_regions.clone(),
                escape_policies: layout.rules.escape_policies.clone(),
                length_tuning_patterns: layout.rules.length_tuning_patterns.clone(),
                phase_tuning_groups: layout.rules.phase_tuning_groups.clone(),
            },
            omissions,
            stitching_realizations: stitching.evidence,
        })
    }
}

/// Collect one family of routing identities in source order and stop at
/// the first duplicate. Borrow the strings until the handoff is complete.
fn unique_routing_ids<'a>(
    ids: impl Iterator<Item = &'a str>,
) -> Result<BTreeSet<&'a str>, RoutingAdapterError> {
    let mut reserved = BTreeSet::new();
    for id in ids {
        if !reserved.insert(id) {
            return Err(RoutingAdapterError::IdentityCollision(id.to_owned()));
        }
    }
    Ok(reserved)
}

/// Reserve the one-based candidate position as the stem. Different positions
/// have disjoint sets of numeric suffixes. At most one extra probe per
/// reserved source ID is needed across the entire candidate.
fn fresh_via_id(index: usize, reserved: &BTreeSet<&str>) -> ViaId {
    let mut name = format!("autoroute-via-{}", index + 1);
    if reserved.contains(name.as_str()) {
        let stem = name;
        let mut suffix = 1_usize;
        loop {
            name = format!("{stem}-{suffix}");
            if !reserved.contains(name.as_str()) {
                break;
            }
            suffix += 1;
        }
    }
    ViaId::new(name).expect("generated via id is non-empty")
}

/// Test geometry after net, layer span and plating agree. Keep the first
/// refusal only if no independent field proves the vias distinct.
fn via_geometry_matches(
    existing: &PcbVia,
    via: &PcbViaStack,
    drill: &Real,
) -> Result<bool, (ViaMatchCheck, UndecidedOrder)> {
    let mut unresolved = match crate::layout::points_equal(&existing.center, via.center()) {
        Ok(false) => return Ok(false),
        Ok(true) => None,
        Err(reason) => Some((ViaMatchCheck::Center, reason)),
    };
    for (check, left, right) in [
        (
            ViaMatchCheck::LandDiameter,
            &existing.land_diameter,
            via.land_diameter(),
        ),
        (
            ViaMatchCheck::DrillDiameter,
            &existing.drill_diameter,
            drill,
        ),
    ] {
        match required_order(left, right) {
            Ok(Ordering::Equal) => {}
            Ok(_) => return Ok(false),
            Err(reason) => {
                unresolved.get_or_insert((check, reason));
            }
        }
    }
    match unresolved {
        Some(reason) => Err(reason),
        None => Ok(true),
    }
}

impl RoutingSolution {
    /// Evaluates deterministic exact route-quality metrics against one retained problem.
    ///
    /// Compare summed straight centerline lengths with the Euclidean minimum
    /// spanning tree on each net’s placed terminal centers. Ignore nets with
    /// fewer than two terminals. A junction away from the terminals can
    /// shorten a connected route below this baseline. Read the sum with
    /// [`RoutingQualityReport::terminal_mst_length`]. The measurement does
    /// not check connectivity, clearance or design rules.
    ///
    /// A net with no segments has no routed length. Unsupported curves,
    /// failed segment lengths and undecided trees take precedence over
    /// missing routes in the status. A failed sum never returns a prefix.
    /// Absent operands propagate to totals. Stretch also requires a
    /// certified positive divisor and successful division.
    pub fn quality_report(&self, problem: &RoutingProblem) -> RoutingQualityReport {
        let mut terminals = BTreeMap::<NetId, Vec<&Point2>>::new();
        for terminal in &problem.terminals {
            terminals
                .entry(terminal.net.clone())
                .or_default()
                .push(&terminal.center);
        }
        let mut issues = Vec::new();
        let mut nets = Vec::new();
        for (net, points) in terminals
            .into_iter()
            .filter(|(_, terminals)| terminals.len() >= 2)
        {
            let routes = self
                .routes
                .iter()
                .filter(|route| route.net == net)
                .collect::<Vec<_>>();
            let tree_length = terminal_mst_length(&points);
            if tree_length.is_none() {
                issues.push(RoutingQualityIssue::IndeterminateMetric(net.clone()));
            }
            let routed_length = if routes.iter().all(|route| route.segments.is_empty()) {
                issues.push(RoutingQualityIssue::MissingRoute(net.clone()));
                None
            } else {
                straight_routes_length(&routes)
                    .map_err(|issue| issues.push(issue))
                    .ok()
            };
            let excess_length = routed_length
                .as_ref()
                .zip(tree_length.as_ref())
                .map(|(routed, tree)| routed.clone() - tree.clone());
            let stretch = exact_ratio(routed_length.as_ref(), tree_length.as_ref());
            nets.push(RoutingQualityNetEvidence {
                net: net.clone(),
                terminals: points.len(),
                routes: routes.len(),
                routed_length,
                terminal_mst_length: tree_length,
                excess_length,
                stretch,
                vias: self.vias.iter().filter(|via| via.net == net).count(),
            });
        }
        let routed_length = sum_optional(nets.iter().map(|net| net.routed_length.as_ref()));
        let tree_length = sum_optional(
            nets.iter()
                .map(RoutingQualityNetEvidence::terminal_mst_length),
        );
        let excess_length = routed_length
            .as_ref()
            .zip(tree_length.as_ref())
            .map(|(routed, tree)| routed.clone() - tree.clone());
        let stretch = exact_ratio(routed_length.as_ref(), tree_length.as_ref());
        let vias = nets.iter().map(|net| net.vias).sum();
        let status = if issues.iter().any(|issue| {
            matches!(
                issue,
                RoutingQualityIssue::UnsupportedCurvedRoute(_)
                    | RoutingQualityIssue::SegmentLength { .. }
                    | RoutingQualityIssue::IndeterminateMetric(_)
            )
        }) {
            RoutingQualityStatus::Unmeasurable
        } else if issues
            .iter()
            .any(|issue| matches!(issue, RoutingQualityIssue::MissingRoute(_)))
        {
            RoutingQualityStatus::Incomplete
        } else {
            RoutingQualityStatus::Complete
        };
        RoutingQualityReport {
            status,
            nets,
            routed_length,
            terminal_mst_length: tree_length,
            excess_length,
            stretch,
            vias,
            issues,
        }
    }

    /// Restore logical nets and exact segment geometry from a Hyperpath candidate.
    /// Each family receives fresh one-based route IDs in its own input order.
    /// Original mixed-route grouping and identifiers are unavailable.
    ///
    /// Reuse the first unused matching source via in problem order, preserving
    /// its identity and mask intent. A different center, land or drill rules
    /// out a source even when another comparison is undecided. If an earlier
    /// source could still match, stop before assigning a later source's mask.
    /// A new via receives the default mask and contributes to the omission count.
    /// For a nonempty via list, reserve all existing via IDs and reject duplicates.
    /// New IDs use the one-based candidate position with a numeric suffix if needed.
    /// Unknown aliases and missing drill diameters also abort conversion.
    /// Validate the replacement board separately.
    pub fn from_hyperpath(
        problem: &RoutingProblem,
        candidate: &SpecctraRoute,
    ) -> Result<Self, RoutingAdapterError> {
        let mut routes = Vec::with_capacity(
            candidate.traces().len() + candidate.arcs().len() + candidate.beziers().len(),
        );
        for (index, trace) in candidate.traces().iter().enumerate() {
            let net = problem
                .aliases
                .logical(trace.net())
                .cloned()
                .ok_or(RoutingAdapterError::UnknownCandidateNet(trace.net()))?;
            routes.push(PcbRoute {
                id: RouteId::new(format!("autoroute-{}", index + 1))
                    .expect("generated route id is non-empty"),
                net,
                layer: trace.layer(),
                width: trace.swept().width().clone(),
                segments: vec![trace.swept().centerline().clone().into()],
            });
        }
        for (index, arc) in candidate.arcs().iter().enumerate() {
            let net = problem
                .aliases
                .logical(arc.net)
                .cloned()
                .ok_or(RoutingAdapterError::UnknownCandidateNet(arc.net))?;
            routes.push(PcbRoute {
                id: RouteId::new(format!("autoroute-arc-{}", index + 1))
                    .expect("generated route id is non-empty"),
                net,
                layer: arc.layer,
                width: arc.width.value().clone(),
                segments: vec![arc.arc.clone().into()],
            });
        }
        for (index, bezier) in candidate.beziers().iter().enumerate() {
            let net = problem
                .aliases
                .logical(bezier.net)
                .cloned()
                .ok_or(RoutingAdapterError::UnknownCandidateNet(bezier.net))?;
            routes.push(PcbRoute {
                id: RouteId::new(format!("autoroute-bezier-{}", index + 1))
                    .expect("generated route id is non-empty"),
                net,
                layer: bezier.layer,
                width: bezier.width.value().clone(),
                segments: vec![bezier.bezier.clone().into()],
            });
        }

        let mut vias = Vec::with_capacity(candidate.vias().len());
        let reserved = if candidate.vias().is_empty() {
            BTreeSet::new()
        } else {
            unique_routing_ids(problem.existing_vias.iter().map(|via| via.id.as_str()))?
        };
        let mut retained_existing = BTreeSet::new();
        let mut unknown_via_mask_intent = 0;
        for (index, via) in candidate.vias().iter().enumerate() {
            let net = problem
                .aliases
                .logical(via.net())
                .cloned()
                .ok_or(RoutingAdapterError::UnknownCandidateNet(via.net()))?;
            let drill_diameter = via
                .drill_diameter()
                .cloned()
                .ok_or(RoutingAdapterError::MissingCandidateViaDrill(index))?;
            let mut matching_existing = None;
            for (existing_index, existing) in problem.existing_vias.iter().enumerate() {
                if retained_existing.contains(&existing_index)
                    || existing.net != net
                    || existing.start_layer != via.start_layer()
                    || existing.end_layer != via.end_layer()
                    || existing.plating != via_plating(via.drill_intent())
                {
                    continue;
                }
                if via_geometry_matches(existing, via, &drill_diameter).map_err(
                    |(check, UndecidedOrder { needed, stage })| {
                        RoutingAdapterError::IndeterminateCandidateVia {
                            candidate: index,
                            existing: existing.id.clone(),
                            check,
                            needed,
                            stage,
                        }
                    },
                )? {
                    matching_existing = Some((existing_index, existing));
                    break;
                }
            }
            if let Some((existing_index, existing)) = matching_existing {
                retained_existing.insert(existing_index);
                vias.push(existing.clone());
                continue;
            }
            unknown_via_mask_intent += 1;
            vias.push(PcbVia {
                id: fresh_via_id(index, &reserved),
                net,
                start_layer: via.start_layer(),
                end_layer: via.end_layer(),
                center: via.center().clone(),
                land_diameter: via.land_diameter().clone(),
                drill_diameter,
                plating: via_plating(via.drill_intent()),
                mask: crate::ViaMaskIntent::default(),
            });
        }

        let mut omissions = Vec::new();
        if unknown_via_mask_intent != 0 {
            omissions.push(RoutingSolutionOmission::ViaMaskIntentUnavailable(
                unknown_via_mask_intent,
            ));
        }
        Ok(Self {
            routes,
            vias,
            omissions,
        })
    }

    /// Returns a layout whose routed copper is replaced by this candidate.
    pub fn replace_in(&self, layout: &PcbLayout) -> PcbLayout {
        let mut result = layout.clone();
        result.routes.clone_from(&self.routes);
        result.vias.clone_from(&self.vias);
        result
    }

    /// Append to a copy only if the combined route IDs and combined via
    /// IDs are unique within their respective families. Check the layout
    /// before the proposal in each family. Validate physical rules separately.
    pub fn append_to(&self, layout: &PcbLayout) -> Result<PcbLayout, RoutingAdapterError> {
        unique_routing_ids(
            layout
                .routes
                .iter()
                .chain(&self.routes)
                .map(|r| r.id.as_str()),
        )?;
        unique_routing_ids(layout.vias.iter().chain(&self.vias).map(|v| v.id.as_str()))?;
        let mut result = layout.clone();
        result.routes.extend(self.routes.clone());
        result.vias.extend(self.vias.clone());
        Ok(result)
    }
}

/// Sum every segment independently. Stop at the first unsupported curve
/// or failed scalar operation and identify its source without publishing
/// the length accumulated so far.
fn straight_routes_length(routes: &[&PcbRoute]) -> Result<Real, RoutingQualityIssue> {
    let mut total = Real::zero();
    for route in routes {
        for (segment, item) in route.segments.iter().enumerate() {
            let PcbRouteSegment::Line(line) = item else {
                return Err(RoutingQualityIssue::UnsupportedCurvedRoute(
                    route.id.clone(),
                ));
            };
            total += euclidean_distance(line.end(), line.start()).map_err(|source| {
                RoutingQualityIssue::SegmentLength {
                    route: route.id.clone(),
                    segment,
                    source,
                }
            })?;
        }
    }
    Ok(total)
}

/// Run Prim’s algorithm on the complete Euclidean graph of terminal centers.
/// Keep the first minimum on ties. An undecided distance or ordering aborts
/// the tree. The scan takes quadratic work and linear storage in point count.
fn terminal_mst_length(points: &[&Point2]) -> Option<Real> {
    if points.is_empty() {
        return Some(Real::zero());
    }
    let mut visited = vec![false; points.len()];
    let mut best = vec![None; points.len()];
    best[0] = Some(Real::zero());
    let mut total = Real::zero();
    for _ in 0..points.len() {
        let mut selected = None;
        for (index, distance) in best.iter().enumerate() {
            if visited[index] {
                continue;
            }
            let Some(distance) = distance else {
                continue;
            };
            selected = match selected {
                Some((best_index, best_distance)) => {
                    if distance.predicate_cmp(best_distance)? == Ordering::Less {
                        Some((index, distance))
                    } else {
                        Some((best_index, best_distance))
                    }
                }
                None => Some((index, distance)),
            };
        }
        let (selected_index, selected_distance) = selected?;
        visited[selected_index] = true;
        total += selected_distance.clone();
        for index in 0..points.len() {
            if visited[index] {
                continue;
            }
            let distance = euclidean_distance(points[selected_index], points[index]).ok()?;
            let replace = match &best[index] {
                Some(current) => distance.predicate_cmp(current)? == Ordering::Less,
                None => true,
            };
            if replace {
                best[index] = Some(distance);
            }
        }
    }
    Some(total)
}

/// Measure the displacement from the second endpoint to the first
/// for a route segment or a terminal-tree edge.
fn euclidean_distance(first: &Point2, second: &Point2) -> Result<Real, hyperreal::Problem> {
    let dx = first.x.clone() - second.x.clone();
    let dy = first.y.clone() - second.y.clone();
    displacement_length(dx, dy)
}

/// Measure a planar displacement for search, pair evidence and route quality.
/// On exhausted sign refinement retry the two-component norm, which can
/// recover the unsquared rational values. Preserve any remaining scalar error.
pub(crate) fn displacement_length(dx: Real, dy: Real) -> Result<Real, hyperreal::Problem> {
    match (&dx * &dx + &dy * &dy).sqrt() {
        Err(hyperreal::Problem::Exhausted) => Real::hypot2(&dx, &dy),
        result => result,
    }
}

/// Sum available lengths from zero and stop on the first missing contribution.
fn sum_optional<'a>(mut values: impl Iterator<Item = Option<&'a Real>>) -> Option<Real> {
    values.try_fold(Real::zero(), |total, value| Some(total + value?.clone()))
}

/// Return a ratio only for two supplied values and a proven positive denominator.
fn exact_ratio(numerator: Option<&Real>, denominator: Option<&Real>) -> Option<Real> {
    let (Some(numerator), Some(denominator)) = (numerator, denominator) else {
        return None;
    };
    if denominator.predicate_cmp(&Real::zero()) != Some(Ordering::Greater) {
        return None;
    }
    (numerator.clone() / denominator.clone()).ok()
}

/// Carry all three drill states into layout semantics, including unspecified plating.
fn via_plating(intent: ViaDrillIntent) -> Plating {
    match intent {
        ViaDrillIntent::Plated => Plating::Plated,
        ViaDrillIntent::NonPlated => Plating::NonPlated,
        ViaDrillIntent::Unspecified => Plating::Unspecified,
    }
}

/// Resolve all local lands in authored order for a terminal or fixed pad.
/// Keep the instance, pad and missing source ID on failure.
pub(crate) fn placed_pad_layers(
    layout: &PcbLayout,
    placement: &crate::PcbPlacement,
    pad: &crate::LandPatternPad,
) -> Result<Vec<TraceLayer>, RoutingAdapterError> {
    pad.copper_layers
        .iter()
        .map(|&layer| {
            layout
                .stackup
                .placed_layer(layer, placement.side)
                .ok_or_else(|| RoutingAdapterError::UnknownPadLayer {
                    instance: placement.instance.clone(),
                    pad: pad.id.clone(),
                    layer,
                })
        })
        .collect()
}

/// Expand each validated pin binding into one terminal per mapped pad.
/// Missing aliases and unknown local conductors abort the entire handoff.
fn routing_terminals(
    circuit: &Circuit,
    layout: &PcbLayout,
    aliases: &RoutingNetAliases,
) -> Result<Vec<RoutingTerminal>, RoutingAdapterError> {
    let mut terminals = Vec::new();
    for placement in &layout.placements {
        let instance = circuit
            .instances
            .iter()
            .find(|instance| instance.id == placement.instance)
            .expect("validated placement instance exists");
        let pattern = layout
            .land_patterns
            .iter()
            .find(|pattern| pattern.id == placement.land_pattern)
            .expect("validated placement pattern exists");
        for binding in &instance.pins {
            let routing_net = aliases
                .get(&binding.net)
                .ok_or_else(|| RoutingAdapterError::MissingNetAlias(binding.net.clone()))?;
            for mapping in pattern
                .pin_map
                .iter()
                .filter(|mapping| mapping.pin == binding.pin)
            {
                let pad = pattern
                    .pads
                    .iter()
                    .find(|pad| pad.id == mapping.pad)
                    .expect("validated pin mapping pad exists");
                let layers = placed_pad_layers(layout, placement, pad)?;
                terminals.push(RoutingTerminal {
                    instance: instance.id.clone(),
                    pin: binding.pin.clone(),
                    pad: pad.id.clone(),
                    net: binding.net.clone(),
                    routing_net,
                    center: placement.transform_point(&pad.center),
                    layers,
                });
            }
        }
    }
    Ok(terminals)
}

/// Require at least three vertices and certified equality of one coordinate
/// across each edge, including closure. This test alone permits repeated
/// vertices and does not prove a simple polygon.
fn is_orthogonal_loop(vertices: &[Point2]) -> bool {
    vertices.len() >= 3
        && vertices
            .iter()
            .zip(vertices.iter().cycle().skip(1))
            .take(vertices.len())
            .all(|(start, end)| {
                start.x.predicate_eq(&end.x) == Some(true)
                    || start.y.predicate_eq(&end.y) == Some(true)
            })
}
