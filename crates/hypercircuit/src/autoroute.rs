//! Deterministic negotiated-congestion board routing.
//!
//! Hypercircuit owns net scheduling and rip-up decisions. Accepted geometry is
//! emitted through hyperpath's exact trace/via carriers before it can re-enter
//! semantic PCB layout state.

use crate::predicate::{RealPredicateExt as _, try_sort_by};
use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::fmt::{Display, Formatter};

use hypercurve::Classification;
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperlimit::{RingView, SegmentIntersection, classify_segment_intersection};
use hyperpath::{
    LinePathSegment, NetId as RoutingNetId, PcbTrace, PcbViaStack, SpecctraRoute, SweptLineSegment,
    TraceLayer, ViaDrillIntent,
};
use hyperreal::Real;

use crate::{
    BoardBoundaryGeometry, Circuit, DifferentialPair, DifferentialPairId, EscapePolicy,
    EscapePolicyId, KeepoutScope, NetId, PadShape, PcbLayout, PcbPlacement, PcbRouteSegment,
    PlacementPinAccessDirection, PlacementPinAccessIssue, PlacementPinAccessPolicy,
    PlacementPinAccessProbeEvidence, PlacementPinAccessReport, PlacementPinAccessStatus,
    PlacementPinAccessTerminalEvidence, Plating, RouteConstraintRegion, RouteConstraintRegionId,
    RouteDirection, RouteId, RouteRuleRegionId, RoutingAdapterError, RoutingProblemReport,
    RoutingSolution, RoutingTerminal, ViaId, ViaMaskIntent, ViaStyleId, ViaStyleSpan,
};

/// Deterministic coordinate construction for negotiated routing.
#[derive(Clone, Debug, PartialEq)]
pub enum NegotiatedGridMode {
    /// Uniform exact coordinates separated by `grid_pitch`.
    Uniform,
    /// Coarse global coverage plus fine exact coordinates around retained features.
    FeatureAligned {
        /// Positive multiplier applied to `grid_pitch` for global coverage.
        coarse_pitch_multiplier: usize,
        /// Fine-pitch coordinates inserted on each side of every feature.
        feature_halo_steps: usize,
    },
    /// Coarse global coverage plus fine-pitch nodes inside explicit regions.
    ///
    /// Region boundaries and every fine coordinate are retained exactly. Fine
    /// coordinate axes may appear in the grid inventory outside their region,
    /// but only coarse intersections and nodes inside a region are searchable.
    LocallyRefined {
        /// Positive multiplier applied to `grid_pitch` for global coverage.
        coarse_pitch_multiplier: usize,
        /// Exact axis-aligned regions receiving `grid_pitch` capacity.
        regions: Vec<NegotiatedGridRefinementRegion>,
    },
}

/// Exact axis-aligned region receiving locally refined routing capacity.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedGridRefinementRegion {
    /// Inclusive lower-left corner.
    pub min: Point2,
    /// Inclusive upper-right corner.
    pub max: Point2,
}

/// Planar edge topology available to negotiated routing.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NegotiatedPlanarTopology {
    /// Adjacent horizontal and vertical grid edges only.
    Orthogonal,
    /// Orthogonal edges plus exact 45-degree diagonals between equal-span cells.
    Octilinear,
    /// Bounded visibility edges between active planar nodes at any exact angle.
    AnyAngle {
        /// Nearest active planar candidates considered from one search node.
        maximum_neighbors_per_node: usize,
    },
}

/// Bounded deterministic policy for negotiated grid routing.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRoutePolicy {
    /// Exact board-space grid pitch.
    pub grid_pitch: Real,
    /// Uniform, feature-aligned or locally refined coordinate construction.
    pub grid_mode: NegotiatedGridMode,
    /// Orthogonal, octilinear or bounded any-angle planar motion.
    pub planar_topology: NegotiatedPlanarTopology,
    /// Empty selects every net with at least two placed terminals.
    pub nets: Vec<NetId>,
    /// Maximum complete rip-up/reroute passes.
    pub maximum_iterations: usize,
    /// Maximum states admitted to the target or neighbor checks for one
    /// connection. A differential pair shares one allowance. Stale queue
    /// entries and the first state refused at the limit do not consume it.
    ///
    /// This also limits distinct coordinates per axis, halo steps,
    /// region count and visibility fanout. The layered grid may contain
    /// up to sixteen times this many nodes. A single move may span more
    /// pitch intervals than the expansion allowance. Queue costs saturate
    /// at `u64::MAX`. These limits do not bound total memory or work.
    pub maximum_expansions_per_connection: usize,
    /// Added cost for changing planar orientation class. All arbitrary slopes share a class.
    pub bend_penalty: u64,
    /// Base cost for one adjacent-layer transition.
    pub via_penalty: u64,
    /// Cost multiplier for resources already used during the current pass.
    pub present_congestion_penalty: u64,
    /// Persistent cost added to every conflicted resource after a pass.
    pub history_increment: u64,
    /// Width used when a selected net has no complete net-class rule.
    pub default_trace_width: Real,
    /// Clearance used when a selected net has no complete net-class rule.
    pub default_clearance: Real,
    /// Land diameter for generated adjacent-layer transitions.
    pub via_land_diameter: Real,
    /// Drill diameter for generated adjacent-layer transitions.
    pub via_drill_diameter: Real,
    /// Surface mask policy for generated vias.
    pub via_mask: ViaMaskIntent,
}

impl Default for NegotiatedRoutePolicy {
    /// Use unit pitch, width and land with a half-unit drill and no added clearance. Search
    /// orthogonal edges for all eligible nets, allowing 32 passes and 100,000 expansions per
    /// connection.
    fn default() -> Self {
        Self {
            grid_pitch: Real::one(),
            grid_mode: NegotiatedGridMode::Uniform,
            planar_topology: NegotiatedPlanarTopology::Orthogonal,
            nets: Vec::new(),
            maximum_iterations: 32,
            maximum_expansions_per_connection: 100_000,
            bend_penalty: 2,
            via_penalty: 8,
            present_congestion_penalty: 8,
            history_increment: 2,
            default_trace_width: Real::one(),
            default_clearance: Real::zero(),
            via_land_diameter: Real::one(),
            via_drill_diameter: (Real::one() / Real::from(2))
                .expect("default via drill divisor is nonzero"),
            via_mask: ViaMaskIntent::default(),
        }
    }
}

/// A failure in problem preparation, exact decisions or output construction.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum NegotiatedRouterError {
    /// Circuit/layout routing handoff failed structural validation.
    InvalidProblem(
        /// Original handoff diagnostic.
        RoutingAdapterError,
    ),
    /// The full width of a straight wire failed admission.
    WireWidth(
        /// Original sweep diameter failure.
        hyperpath::DimensionError,
    ),
    /// A via failed its layer or diameter checks.
    Via(
        /// Original construction failure with the affected via component.
        hyperpath::ViaError,
    ),
    /// A positive bound or physical dimension was invalid.
    InvalidPolicy,
    /// A required grid, clearance, measurement or emission decision remained open.
    IndeterminatePredicate,
    /// A distinct axis, layered node count or refinement index exceeded its limit.
    GridTooLarge,
    /// The exact board-boundary query carrier could not be constructed.
    InvalidBoardBoundary(
        /// Original PCB boundary failure.
        crate::BoardBoundaryGeometryError,
    ),
    /// A selected net is absent or has fewer than two placed terminals.
    UnroutableSelectedNet(
        /// Logical net that could not enter the search.
        NetId,
    ),
    /// A retained non-selected route contains geometry the grid obstacle model cannot certify.
    UnsupportedFixedRoute(
        /// First retained route with unsupported geometry.
        RouteId,
    ),
    /// Explicit selection included only one member of a retained differential pair.
    IncompleteSelectedDifferentialPair(
        /// Pair whose selection is incomplete.
        DifferentialPairId,
    ),
    /// Pair terminals cannot be represented as one constant-spacing translated route.
    UnsupportedDifferentialPair(
        /// Pair whose required geometry or evidence could not be produced.
        DifferentialPairId,
    ),
    /// One selected net belongs to more than one retained differential pair.
    OverlappingDifferentialPairNet(
        /// Net assigned to conflicting selected pairs.
        NetId,
    ),
}

impl Display for NegotiatedRouterError {
    /// Describe the rejected input or unavailable decision and include the affected identity
    /// when the variant carries one.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidProblem(error) => {
                write!(formatter, "invalid PCB routing problem: {error:?}")
            }
            Self::WireWidth(error) => write!(formatter, "wire width: {error}"),
            Self::Via(error) => write!(formatter, "via construction: {error}"),
            Self::InvalidPolicy => formatter.write_str("invalid negotiated routing policy"),
            Self::IndeterminatePredicate => {
                formatter.write_str("an exact negotiated-routing predicate remained indeterminate")
            }
            Self::GridTooLarge => {
                formatter.write_str("routing grid exceeds the configured search bound")
            }
            Self::InvalidBoardBoundary(error) => {
                write!(formatter, "invalid exact board boundary: {error}")
            }
            Self::UnroutableSelectedNet(net) => {
                write!(
                    formatter,
                    "selected net {} has fewer than two terminals",
                    net.as_str()
                )
            }
            Self::UnsupportedFixedRoute(route) => write!(
                formatter,
                "fixed route {} contains unsupported curved geometry",
                route.as_str()
            ),
            Self::IncompleteSelectedDifferentialPair(pair) => write!(
                formatter,
                "selected nets include only one member of differential pair {}",
                pair.as_str()
            ),
            Self::UnsupportedDifferentialPair(pair) => write!(
                formatter,
                "differential pair {} does not have compatible constant-spacing terminals",
                pair.as_str()
            ),
            Self::OverlappingDifferentialPairNet(net) => write!(
                formatter,
                "net {} belongs to more than one selected differential pair",
                net.as_str()
            ),
        }
    }
}

impl std::error::Error for NegotiatedRouterError {
    /// Expose the routing handoff, boundary or emitted geometry failure.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidBoardBoundary(source) => Some(source),
            Self::WireWidth(source) => Some(source),
            Self::Via(source) => Some(source),
            Self::InvalidProblem(source) => Some(source),
            _ => None,
        }
    }
}

/// Why a selected net could not produce a complete tree in one pass.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum NegotiatedRouteFailure {
    /// A placed terminal did not lie exactly on the authored routing grid.
    OffGridTerminal {
        /// Logical owner of the failed connection.
        net: NetId,
        /// Zero-based position among this net’s terminals in handoff order.
        terminal: usize,
    },
    /// No legal path connected this terminal to the growing net tree.
    NoPath {
        /// Logical owner of the failed connection.
        net: NetId,
        /// Zero-based position among this net’s terminals in handoff order.
        terminal: usize,
    },
    /// The per-connection expansion bound was reached.
    ExpansionLimit {
        /// Logical owner of the failed connection.
        net: NetId,
        /// Zero-based position among this net’s terminals in handoff order.
        terminal: usize,
    },
    /// Exact containment, clearance, or ordering could not be decided.
    Indeterminate {
        /// Logical owner of the failed connection.
        net: NetId,
        /// Zero-based position among this net’s terminals in handoff order.
        terminal: usize,
    },
    /// No joint path connected both members of a retained differential pair.
    DifferentialPairNoPath(
        /// Pair with no feasible joint path in this search.
        DifferentialPairId,
    ),
    /// The joint differential-pair expansion bound was reached.
    DifferentialPairExpansionLimit(
        /// Pair whose joint allowance ran out.
        DifferentialPairId,
    ),
    /// Exact pair spacing, containment, clearance, or ordering was indeterminate.
    DifferentialPairIndeterminate(
        /// Pair affected by the unresolved decision.
        DifferentialPairId,
    ),
}

/// Evidence from one complete rip-up/reroute pass.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteIteration {
    /// Zero-based pass index.
    pub iteration: usize,
    /// States admitted across all searches in this pass, including target
    /// checks. Exclude stale entries and states denied by the expansion limit.
    pub expanded_states: usize,
    /// Grid resources occupied by more than one net after the pass.
    pub conflicted_resources: usize,
    /// Nets that did not build a complete terminal tree.
    pub failed_nets: usize,
}

/// One exact routed grid node retained for solver replay or visualization.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRouteNodeState {
    /// Exact board-space coordinate.
    pub center: Point2,
    /// Physical conductor layer.
    pub layer: TraceLayer,
}

/// Successful provisional paths for one logical net during one routing pass.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRouteNetState {
    /// Logical net.
    pub net: NetId,
    /// Exact node sequences for each terminal-tree connection.
    pub paths: Vec<Vec<NegotiatedRouteNodeState>>,
}

/// Exact geometry of one over-subscribed negotiated-routing resource.
#[derive(Clone, Debug, PartialEq)]
pub enum NegotiatedRouteConflictGeometry {
    /// Multiple nets claim one planar grid node.
    Node {
        /// Position of the shared intersection.
        center: Point2,
        /// Conductor carrying the shared node.
        layer: TraceLayer,
    },
    /// An edge shared by nets or charged to both sides of a clearance violation.
    Segment {
        /// First endpoint in canonical grid order.
        start: Point2,
        /// Second endpoint in canonical grid order.
        end: Point2,
        /// Conductor carrying the conflict.
        layer: TraceLayer,
    },
    /// Opposing diagonal edges cross inside one exact grid cell.
    DiagonalCell {
        /// Componentwise minimum of the diagonal endpoints.
        lower_left: Point2,
        /// Componentwise maximum of the diagonal endpoints.
        upper_right: Point2,
        /// Conductor carrying the conflict.
        layer: TraceLayer,
    },
    /// Multiple nets claim one adjacent-layer transition.
    Via {
        /// Shared center of the proposed lands.
        center: Point2,
        /// Smaller conductor identifier.
        start_layer: TraceLayer,
        /// Larger conductor identifier.
        end_layer: TraceLayer,
    },
}

/// Source-addressable conflict retained from one provisional routing pass.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRouteConflictState {
    /// Exact claimed resource geometry.
    pub geometry: NegotiatedRouteConflictGeometry,
    /// Conflicting logical nets in stable identity order.
    pub nets: Vec<NetId>,
}

/// Replayable exact state after one complete rip-up/reroute pass.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRouteIterationState {
    /// Zero-based pass index.
    pub iteration: usize,
    /// Every successfully constructed provisional net path.
    pub nets: Vec<NegotiatedRouteNetState>,
    /// Every resource claimed by more than one logical net.
    pub conflicts: Vec<NegotiatedRouteConflictState>,
    /// Typed connections that could not be constructed in this pass.
    pub failures: Vec<NegotiatedRouteFailure>,
}

/// Audited coordinate inventory used by one negotiated routing run.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedGridEvidence {
    /// Caller-selected coordinate construction.
    pub mode: NegotiatedGridMode,
    /// Final exact X-coordinate count.
    pub x_coordinates: usize,
    /// Final exact Y-coordinate count.
    pub y_coordinates: usize,
    /// Conductor-layer count.
    pub conductor_layers: usize,
    /// X coordinates added by retained feature alignment and fine halos.
    pub injected_x_coordinates: usize,
    /// Y coordinates added by retained feature alignment and fine halos.
    pub injected_y_coordinates: usize,
    /// Searchable planar nodes after local activation is applied.
    pub active_planar_nodes: usize,
    /// Searchable planar nodes added beyond the coarse global mesh.
    pub refined_planar_nodes: usize,
}

/// Deterministic work accounting for one negotiated-routing run.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteWorkEvidence {
    /// Searchable grid nodes across every exact coordinate and conductor layer.
    pub grid_nodes: usize,
    /// Configured complete rip-up/reroute pass bound.
    pub iteration_budget: usize,
    /// Complete passes actually executed.
    pub iterations_executed: usize,
    /// Configured expansion bound for one terminal connection.
    pub expansion_budget_per_connection: usize,
    /// Saturating sum of admitted states across all passes, including failed searches.
    pub expanded_states_total: usize,
    /// Largest per-pass expansion count.
    pub peak_expanded_states_per_iteration: usize,
    /// Final-pass connections that reached their expansion bound.
    pub expansion_limit_failures: usize,
    /// Whether the run ended by consuming its complete pass budget.
    pub iteration_budget_exhausted: bool,
}

/// Exact post-route evidence for one atomically routed differential pair.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedDifferentialPairNeckdownEvidence {
    /// Exact trace width emitted through both terminal fanouts.
    pub trace_width: Real,
    /// Retained reduced edge-to-edge terminal spacing.
    pub spacing: Real,
    /// Exact symmetric centerline transition length for each member.
    pub transition_length: Real,
    /// Planar grid edges in the two source-side fanout legs.
    pub source_planar_edges: usize,
    /// Planar grid edges in the two target-side fanout legs.
    pub target_planar_edges: usize,
}

/// Exact post-route evidence for one atomically routed differential pair.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedDifferentialPairEvidence {
    /// Retained pair identity.
    pub pair: DifferentialPairId,
    /// Exact center-to-center separation implied by widths and authored edge gap.
    pub center_spacing: Real,
    /// Positive-member planar centerline length.
    pub positive_length: Real,
    /// Negative-member planar centerline length.
    pub negative_length: Real,
    /// Absolute planar length difference.
    pub skew: Real,
    /// Synchronized vias emitted for each member.
    pub paired_vias: usize,
    /// Bounded terminal neck-down use, when terminal spacing required it.
    pub neckdown: Option<NegotiatedDifferentialPairNeckdownEvidence>,
}

/// Audited use of one retained polygonal route-constraint region.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteConstraintEvidence {
    /// Retained region identity.
    pub region: RouteConstraintRegionId,
    /// Accepted planar grid edges governed by this region.
    pub constrained_planar_edges: usize,
    /// Accepted adjacent-layer transitions governed by this region.
    pub constrained_vias: usize,
}

/// Exact-predicate use evidence for one regional width/clearance rule.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteRuleRegionEvidence {
    /// Retained regional-rule identity.
    pub region: RouteRuleRegionId,
    /// Accepted planar edges touching the governed region.
    pub constrained_planar_edges: usize,
    /// Accepted adjacent-layer transitions touching the governed region.
    pub constrained_vias: usize,
    /// Governed planar edges receiving the regional width floor.
    pub width_override_edges: usize,
    /// Governed planar/via edges receiving the regional clearance floor.
    pub clearance_override_edges: usize,
}

/// Audited use of one retained terminal-local escape policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedEscapePolicyEvidence {
    /// Retained escape-policy identity.
    pub policy: EscapePolicyId,
    /// Accepted planar grid edges inside governed escape envelopes.
    pub constrained_planar_edges: usize,
    /// Accepted adjacent-layer transitions inside governed escape envelopes.
    pub constrained_vias: usize,
}

/// Generated-via construction evidence for one routed logical net.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedViaStyleEvidence {
    /// Routed logical net.
    pub net: NetId,
    /// Selected named construction, or `None` for class/policy fallback dimensions.
    pub style: Option<ViaStyleId>,
    /// Number of generated transitions using this construction.
    pub generated_vias: usize,
    /// Exact emitted copper land diameter.
    pub land_diameter: Real,
    /// Exact emitted finished drill diameter.
    pub drill_diameter: Real,
    /// Emitted drill plating intent.
    pub plating: Plating,
    /// Emitted front/back mask intent.
    pub mask: ViaMaskIntent,
}

/// Terminal status of a negotiated routing run.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NegotiatedRouteStatus {
    /// Every selected net was routed without shared resources.
    Complete,
    /// The iteration bound ended with congestion or unrouted nets.
    IterationLimit,
}

/// Audited negotiated route result.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedRouteReport {
    /// Final run status.
    pub status: NegotiatedRouteStatus,
    /// Exact caller policy retained for deterministic replay.
    pub policy: NegotiatedRoutePolicy,
    /// Selected logical nets in deterministic order.
    pub selected_nets: Vec<NetId>,
    /// Differential-pair constraints routed atomically.
    pub routed_differential_pairs: Vec<DifferentialPairId>,
    /// Exact spacing, length, skew, and synchronized-via evidence for routed pairs.
    pub differential_pair_evidence: Vec<NegotiatedDifferentialPairEvidence>,
    /// Exact-predicate use counts for retained polygonal route constraints.
    pub route_constraint_evidence: Vec<NegotiatedRouteConstraintEvidence>,
    /// Exact-predicate use counts for retained regional width/clearance rules.
    pub route_rule_region_evidence: Vec<NegotiatedRouteRuleRegionEvidence>,
    /// Exact-distance use counts for retained package escape policies.
    pub escape_policy_evidence: Vec<NegotiatedEscapePolicyEvidence>,
    /// Per-net named/fallback via construction and generated-use evidence.
    pub via_style_evidence: Vec<NegotiatedViaStyleEvidence>,
    /// Per-pass congestion and search evidence.
    pub iterations: Vec<NegotiatedRouteIteration>,
    /// Exact replay/visualization state retained after every routing pass.
    pub iteration_states: Vec<NegotiatedRouteIterationState>,
    /// Exact coordinate inventory used by every search pass.
    pub grid: NegotiatedGridEvidence,
    /// Aggregate deterministic search-work and budget evidence.
    pub work: NegotiatedRouteWorkEvidence,
    /// Failures from the final pass.
    pub failures: Vec<NegotiatedRouteFailure>,
    /// Conflict-free hyperpath route when complete.
    pub route: Option<SpecctraRoute>,
    /// Conflict-free semantic mapping when complete.
    pub solution: Option<RoutingSolution>,
}

impl NegotiatedRouteReport {
    /// Replaces only selected-net routes/vias, preserving unrelated authored copper.
    pub fn apply_to(&self, layout: &PcbLayout) -> Option<PcbLayout> {
        let solution = self.solution.as_ref()?;
        let selected = self.selected_nets.iter().collect::<BTreeSet<_>>();
        let mut result = layout.clone();
        result.routes.retain(|route| !selected.contains(&route.net));
        result.vias.retain(|via| !selected.contains(&via.net));
        result.routes.extend(solution.routes.clone());
        result.vias.extend(solution.vias.clone());
        Some(result)
    }
}

/// Bounded policy for automatically synthesizing sparse routing capacity.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedAdaptiveRoutePolicy {
    /// Electrical, physical, congestion, and work policy used by every round.
    ///
    /// `grid_mode` is retained but replaced by the audited coarse/refined mode
    /// selected for each adaptive round.
    pub route_policy: NegotiatedRoutePolicy,
    /// Coarse global pitch as a positive multiple of `route_policy.grid_pitch`.
    pub coarse_pitch_multiplier: usize,
    /// Fine-pitch steps added around each conflict or failed-net envelope.
    pub refinement_padding_steps: usize,
    /// Maximum refined reruns after the initial coarse pass.
    pub maximum_refinement_rounds: usize,
    /// Maximum merged exact refinement regions admitted to a rerun.
    pub maximum_regions: usize,
}

impl Default for NegotiatedAdaptiveRoutePolicy {
    /// Start with four-pitch spacing, pad hotspots by two pitches and allow four reruns with
    /// at most 32 merged rectangles.
    fn default() -> Self {
        Self {
            route_policy: NegotiatedRoutePolicy::default(),
            coarse_pitch_multiplier: 4,
            refinement_padding_steps: 2,
            maximum_refinement_rounds: 4,
            maximum_regions: 32,
        }
    }
}

/// Terminal status of bounded automatic routing-capacity refinement.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NegotiatedAdaptiveRouteStatus {
    /// A coarse or refined round completed without conflicts or failures.
    Complete,
    /// The configured number of refined reruns was consumed.
    RefinementLimit,
    /// The next exact refinement set exceeded the caller's region bound.
    RegionLimit,
    /// The last incomplete round produced no new exact refinement capacity.
    NoProgress,
}

/// One fully replayable adaptive-routing round and its proposed next mesh.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedAdaptiveRouteRound {
    /// Zero-based adaptive round; round zero is the coarse pass.
    pub round: usize,
    /// Complete ordinary negotiated-routing evidence for this mesh.
    pub report: NegotiatedRouteReport,
    /// Merged exact regions proposed after this round, including a refused set.
    pub proposed_regions: Vec<NegotiatedGridRefinementRegion>,
}

/// Audited result of bounded automatic local-capacity synthesis.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiatedAdaptiveRouteReport {
    /// Why adaptation terminated.
    pub status: NegotiatedAdaptiveRouteStatus,
    /// Exact caller policy retained for replay.
    pub policy: NegotiatedAdaptiveRoutePolicy,
    /// Every coarse/refined routing run in deterministic order.
    pub rounds: Vec<NegotiatedAdaptiveRouteRound>,
    /// Final merged local-capacity regions.
    pub refinement_regions: Vec<NegotiatedGridRefinementRegion>,
}

impl NegotiatedAdaptiveRouteReport {
    /// Last ordinary negotiated-routing report.
    pub fn final_report(&self) -> &NegotiatedRouteReport {
        &self
            .rounds
            .last()
            .expect("adaptive routing always executes its coarse round")
            .report
    }

    /// Applies the complete final solution while preserving unrelated copper.
    pub fn apply_to(&self, layout: &PcbLayout) -> Option<PcbLayout> {
        self.final_report().apply_to(layout)
    }
}

impl PcbLayout {
    /// Routes on a coarse mesh, synthesizing bounded exact local capacity from
    /// retained conflicts and failed-net envelopes until routing completes or
    /// an adaptive bound is reached.
    pub fn adaptive_negotiated_autoroute(
        &self,
        circuit: &Circuit,
        policy: NegotiatedAdaptiveRoutePolicy,
    ) -> Result<NegotiatedAdaptiveRouteReport, NegotiatedRouterError> {
        if policy.coarse_pitch_multiplier == 0
            || policy.refinement_padding_steps == 0
            || policy.maximum_regions == 0
        {
            return Err(NegotiatedRouterError::InvalidPolicy);
        }
        let mut validated_route_policy = policy.route_policy.clone();
        validated_route_policy.grid_mode = NegotiatedGridMode::FeatureAligned {
            coarse_pitch_multiplier: policy.coarse_pitch_multiplier,
            feature_halo_steps: 0,
        };
        validate_policy(&validated_route_policy)?;
        let handoff = RoutingProblemReport::from_layout(circuit, self)
            .map_err(NegotiatedRouterError::InvalidProblem)?;
        let boundary = crate::layout::certified_boundary(
            self.outline.boundary_geometry(PredicatePolicy::STRICT),
        )
        .map_err(NegotiatedRouterError::InvalidBoardBoundary)?;
        let (board_min, board_max) = boundary
            .exterior_bounds()
            .map_err(NegotiatedRouterError::InvalidBoardBoundary)?;
        let coarse_pitch = policy.route_policy.grid_pitch.clone()
            * Real::from(policy.coarse_pitch_multiplier as u128);
        let coarse_xs = grid_axis(
            board_min.x.clone(),
            board_max.x.clone(),
            &coarse_pitch,
            policy.route_policy.maximum_expansions_per_connection,
        )?;
        let coarse_ys = grid_axis(
            board_min.y.clone(),
            board_max.y.clone(),
            &coarse_pitch,
            policy.route_policy.maximum_expansions_per_connection,
        )?;
        let mut regions = Vec::<NegotiatedGridRefinementRegion>::new();
        let mut rounds = Vec::<NegotiatedAdaptiveRouteRound>::new();
        for round in 0..=policy.maximum_refinement_rounds {
            let mut round_policy = policy.route_policy.clone();
            round_policy.grid_mode = if round == 0 {
                NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: policy.coarse_pitch_multiplier,
                    feature_halo_steps: 0,
                }
            } else {
                NegotiatedGridMode::LocallyRefined {
                    coarse_pitch_multiplier: policy.coarse_pitch_multiplier,
                    regions: regions.clone(),
                }
            };
            let report = self.negotiated_autoroute(circuit, round_policy)?;
            if report.status == NegotiatedRouteStatus::Complete {
                rounds.push(NegotiatedAdaptiveRouteRound {
                    round,
                    report,
                    proposed_regions: Vec::new(),
                });
                return Ok(NegotiatedAdaptiveRouteReport {
                    status: NegotiatedAdaptiveRouteStatus::Complete,
                    policy,
                    rounds,
                    refinement_regions: regions,
                });
            }
            let proposed = synthesize_refinement_regions(
                self, &handoff, &report, &regions, &board_min, &board_max, &coarse_xs, &coarse_ys,
                &policy,
            )?;
            let no_progress = refinement_region_slices_equal(&proposed, &regions)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            let region_limit = proposed.len() > policy.maximum_regions;
            rounds.push(NegotiatedAdaptiveRouteRound {
                round,
                report,
                proposed_regions: proposed.clone(),
            });
            if region_limit {
                return Ok(NegotiatedAdaptiveRouteReport {
                    status: NegotiatedAdaptiveRouteStatus::RegionLimit,
                    policy,
                    rounds,
                    refinement_regions: regions,
                });
            }
            if no_progress {
                return Ok(NegotiatedAdaptiveRouteReport {
                    status: NegotiatedAdaptiveRouteStatus::NoProgress,
                    policy,
                    rounds,
                    refinement_regions: regions,
                });
            }
            if round == policy.maximum_refinement_rounds {
                return Ok(NegotiatedAdaptiveRouteReport {
                    status: NegotiatedAdaptiveRouteStatus::RefinementLimit,
                    policy,
                    rounds,
                    refinement_regions: regions,
                });
            }
            regions = proposed;
        }
        unreachable!("inclusive bounded loop always returns")
    }

    /// Route selected placed-terminal nets with deterministic negotiated congestion.
    ///
    /// Search pairs first, then individual nets. Retain provisional paths,
    /// conflicts and failures after every pass. Only a pass without failures
    /// or conflicts can publish geometry. Inspect the report status even
    /// on success. The resulting proposal still requires board-level checks.
    ///
    /// Return an error for rejected inputs, unbuildable grids, failed exact
    /// setup or output decisions and unsupported fixed or paired geometry.
    /// A failed search instead records a per-pass failure for the net or pair.
    pub fn negotiated_autoroute(
        &self,
        circuit: &Circuit,
        policy: NegotiatedRoutePolicy,
    ) -> Result<NegotiatedRouteReport, NegotiatedRouterError> {
        let handoff = RoutingProblemReport::from_layout(circuit, self)
            .map_err(NegotiatedRouterError::InvalidProblem)?;
        validate_policy(&policy)?;
        let grid = Grid::new(self, &handoff, &policy)?;
        let mut selected = if policy.nets.is_empty() {
            handoff
                .problem
                .terminals
                .iter()
                .fold(BTreeMap::<NetId, usize>::new(), |mut counts, terminal| {
                    *counts.entry(terminal.net.clone()).or_default() += 1;
                    counts
                })
                .into_iter()
                .filter_map(|(net, count)| (count >= 2).then_some(net))
                .collect::<Vec<_>>()
        } else {
            let mut nets = policy.nets.clone();
            nets.sort();
            nets.dedup();
            nets
        };
        selected.sort();
        for net in &selected {
            if handoff
                .problem
                .terminals
                .iter()
                .filter(|terminal| &terminal.net == net)
                .count()
                < 2
            {
                return Err(NegotiatedRouterError::UnroutableSelectedNet(net.clone()));
            }
        }
        let selected_set = selected.iter().collect::<BTreeSet<_>>();
        let mut selected_pairs = Vec::<&DifferentialPair>::new();
        let mut paired_nets = BTreeSet::<NetId>::new();
        for pair in &self.rules.differential_pairs {
            let positive = selected_set.contains(&pair.positive);
            let negative = selected_set.contains(&pair.negative);
            match (positive, negative) {
                (true, true) => {
                    selected_pairs.push(pair);
                    if !paired_nets.insert(pair.positive.clone()) {
                        return Err(NegotiatedRouterError::OverlappingDifferentialPairNet(
                            pair.positive.clone(),
                        ));
                    }
                    if !paired_nets.insert(pair.negative.clone()) {
                        return Err(NegotiatedRouterError::OverlappingDifferentialPairNet(
                            pair.negative.clone(),
                        ));
                    }
                }
                (true, false) | (false, true) => {
                    return Err(NegotiatedRouterError::IncompleteSelectedDifferentialPair(
                        pair.id.clone(),
                    ));
                }
                (false, false) => {}
            }
        }
        selected_pairs.sort_by(|left, right| left.id.cmp(&right.id));
        let selected_pair_ids = selected_pairs
            .iter()
            .map(|pair| pair.id.clone())
            .collect::<Vec<_>>();
        validate_selected_spacing(self, &handoff, &selected, &grid, &policy)?;
        let pair_problems = selected_pairs
            .iter()
            .map(|pair| prepare_differential_pair(self, &handoff, &grid, pair, &policy))
            .collect::<Result<Vec<_>, _>>()?;
        let fixed = FixedObstacles::from_layout(self, &handoff, &selected, &policy)?;

        let mut history = BTreeMap::<Resource, u64>::new();
        let mut iteration_evidence = Vec::new();
        let mut iteration_states = Vec::new();
        let mut final_failures = Vec::new();
        for iteration in 0..policy.maximum_iterations {
            let mut occupancy = BTreeMap::<Resource, BTreeSet<NetId>>::new();
            let mut routes = BTreeMap::new();
            let mut failures = Vec::new();
            let mut expanded_states = 0;
            let router = RouterContext {
                layout: self,
                handoff: &handoff,
                grid: &grid,
                policy: &policy,
                history: &history,
                fixed: &fixed,
            };
            for problem in &pair_problems {
                match route_differential_pair(&router, problem, &occupancy, &mut expanded_states) {
                    Ok((positive, negative)) => {
                        for resource in &positive.resources {
                            occupancy
                                .entry(*resource)
                                .or_default()
                                .insert(problem.pair.positive.clone());
                        }
                        for resource in &negative.resources {
                            occupancy
                                .entry(*resource)
                                .or_default()
                                .insert(problem.pair.negative.clone());
                        }
                        routes.insert(problem.pair.positive.clone(), positive);
                        routes.insert(problem.pair.negative.clone(), negative);
                    }
                    Err(failure) => failures.push(failure),
                }
            }
            for net in selected.iter().filter(|net| !paired_nets.contains(*net)) {
                match route_net(&router, net, &occupancy, &mut expanded_states) {
                    Ok(route) => {
                        for resource in &route.resources {
                            occupancy.entry(*resource).or_default().insert(net.clone());
                        }
                        routes.insert(net.clone(), route);
                    }
                    Err(failure) => failures.push(failure),
                }
            }
            account_inter_route_clearance(self, &handoff, &grid, &policy, &routes, &mut occupancy)?;
            let conflicts = occupancy
                .iter()
                .filter_map(|(resource, users)| (users.len() > 1).then_some(*resource))
                .collect::<Vec<_>>();
            iteration_evidence.push(NegotiatedRouteIteration {
                iteration,
                expanded_states,
                conflicted_resources: conflicts.len(),
                failed_nets: failures.iter().map(failed_net_count).sum(),
            });
            iteration_states.push(retain_iteration_state(
                iteration, &routes, &occupancy, &grid, &failures,
            ));
            final_failures = failures;
            if conflicts.is_empty() && final_failures.is_empty() {
                let differential_pair_evidence = pair_problems
                    .iter()
                    .map(|problem| differential_pair_evidence(problem, &routes, &grid))
                    .collect::<Result<Vec<_>, _>>()?;
                let route_constraint_evidence = route_constraint_evidence(self, &grid, &routes)?;
                let route_rule_region_evidence = route_rule_region_evidence(self, &grid, &routes)?;
                let escape_policy_evidence =
                    escape_policy_evidence(self, &handoff, &grid, &routes)?;
                let route = lower_routes(self, &handoff, &grid, &routes, &policy)?;
                let mut solution = RoutingSolution::from_hyperpath(&handoff.problem, &route)
                    .map_err(NegotiatedRouterError::InvalidProblem)?;
                stabilize_solution_ids(self, &mut solution, &policy);
                solution.omissions.retain(|omission| {
                    !matches!(
                        omission,
                        crate::RoutingSolutionOmission::ViaMaskIntentUnavailable(_)
                    )
                });
                let via_style_evidence = via_style_evidence(self, &selected, &solution, &policy);
                let work = route_work_evidence(
                    &policy,
                    &grid,
                    &iteration_evidence,
                    &final_failures,
                    false,
                );
                return Ok(NegotiatedRouteReport {
                    status: NegotiatedRouteStatus::Complete,
                    policy: policy.clone(),
                    selected_nets: selected,
                    routed_differential_pairs: selected_pair_ids,
                    differential_pair_evidence,
                    route_constraint_evidence,
                    route_rule_region_evidence,
                    escape_policy_evidence,
                    via_style_evidence,
                    iterations: iteration_evidence,
                    iteration_states,
                    grid: grid.evidence(&policy.grid_mode),
                    work,
                    failures: Vec::new(),
                    route: Some(route),
                    solution: Some(solution),
                });
            }
            for resource in conflicts {
                *history.entry(resource).or_default() = history
                    .get(&resource)
                    .copied()
                    .unwrap_or_default()
                    .saturating_add(policy.history_increment);
            }
        }
        let work = route_work_evidence(&policy, &grid, &iteration_evidence, &final_failures, true);
        Ok(NegotiatedRouteReport {
            status: NegotiatedRouteStatus::IterationLimit,
            policy: policy.clone(),
            selected_nets: selected,
            routed_differential_pairs: selected_pair_ids,
            differential_pair_evidence: Vec::new(),
            route_constraint_evidence: Vec::new(),
            route_rule_region_evidence: Vec::new(),
            escape_policy_evidence: Vec::new(),
            via_style_evidence: Vec::new(),
            iterations: iteration_evidence,
            iteration_states,
            grid: grid.evidence(&policy.grid_mode),
            work,
            failures: final_failures,
            route: None,
            solution: None,
        })
    }
}

/// Probe four cardinal directions on every terminal layer with existing copper fixed. Stop at
/// a rejected policy, handoff, board or obstacle inventory. Individual probes retain
/// undecided geometry. A clear probe is only local access evidence.
pub(crate) fn placement_pin_access_report(
    layout: &PcbLayout,
    circuit: &Circuit,
    policy: &PlacementPinAccessPolicy,
) -> PlacementPinAccessReport {
    let mut report = PlacementPinAccessReport {
        policy: policy.clone(),
        terminals: Vec::new(),
        issues: Vec::new(),
    };
    for (field, value, allow_zero) in [
        ("probe_distance", &policy.probe_distance, false),
        ("minimum_trace_width", &policy.minimum_trace_width, false),
        ("minimum_clearance", &policy.minimum_clearance, true),
    ] {
        let issue = match crate::predicate::required_order(value, &Real::zero()) {
            Ok(Ordering::Greater) => continue,
            Ok(Ordering::Equal) if allow_zero => continue,
            Ok(_) => PlacementPinAccessIssue::InvalidPolicy,
            Err(error) => PlacementPinAccessIssue::UndecidedPolicy {
                field,
                needed: error.needed,
                stage: error.stage,
            },
        };
        report.issues.push(issue);
        return report;
    }
    let handoff = match RoutingProblemReport::from_layout(circuit, layout) {
        Ok(handoff) => handoff,
        Err(RoutingAdapterError::Stitching(source)) => {
            report
                .issues
                .push(PlacementPinAccessIssue::Stitching(source));
            return report;
        }
        Err(_) => {
            report.issues.push(PlacementPinAccessIssue::InvalidProblem);
            return report;
        }
    };
    let boundary = match crate::layout::certified_boundary(
        layout.outline.boundary_geometry(PredicatePolicy::STRICT),
    ) {
        Ok(boundary) => boundary,
        Err(error) => {
            report
                .issues
                .push(PlacementPinAccessIssue::InvalidBoardBoundary(error));
            return report;
        }
    };
    let route_policy = NegotiatedRoutePolicy {
        default_trace_width: policy.minimum_trace_width.clone(),
        default_clearance: policy.minimum_clearance.clone(),
        ..NegotiatedRoutePolicy::default()
    };
    let fixed = match FixedObstacles::from_layout(layout, &handoff, &[], &route_policy) {
        Ok(fixed) => fixed,
        Err(NegotiatedRouterError::UnsupportedFixedRoute(route)) => {
            report
                .issues
                .push(PlacementPinAccessIssue::UnsupportedFixedRoute(route));
            return report;
        }
        Err(_) => {
            report.issues.push(PlacementPinAccessIssue::InvalidProblem);
            return report;
        }
    };
    let directions = [
        PlacementPinAccessDirection::NegativeX,
        PlacementPinAccessDirection::PositiveX,
        PlacementPinAccessDirection::NegativeY,
        PlacementPinAccessDirection::PositiveY,
    ];
    for terminal in &handoff.problem.terminals {
        let mut evidence = PlacementPinAccessTerminalEvidence {
            instance: terminal.instance.clone(),
            pin: terminal.pin.clone(),
            pad: terminal.pad.clone(),
            net: terminal.net.clone(),
            center: terminal.center.clone(),
            probes: Vec::new(),
        };
        for layer in &terminal.layers {
            for direction in directions {
                let end = pin_access_probe_end(&terminal.center, direction, &policy.probe_distance);
                let status = pin_access_probe_status(
                    layout,
                    &handoff,
                    &boundary,
                    &fixed,
                    &route_policy,
                    terminal,
                    *layer,
                    direction,
                    &end,
                    policy,
                );
                evidence.probes.push(PlacementPinAccessProbeEvidence {
                    layer: *layer,
                    direction,
                    status,
                });
            }
        }
        report.terminals.push(evidence);
    }
    report
}

/// Translate the center by the requested distance along one signed board axis.
fn pin_access_probe_end(
    start: &Point2,
    direction: PlacementPinAccessDirection,
    distance: &Real,
) -> Point2 {
    match direction {
        PlacementPinAccessDirection::NegativeX => {
            Point2::new(start.x.clone() - distance.clone(), start.y.clone())
        }
        PlacementPinAccessDirection::PositiveX => {
            Point2::new(start.x.clone() + distance.clone(), start.y.clone())
        }
        PlacementPinAccessDirection::NegativeY => {
            Point2::new(start.x.clone(), start.y.clone() - distance.clone())
        }
        PlacementPinAccessDirection::PositiveY => {
            Point2::new(start.x.clone(), start.y.clone() + distance.clone())
        }
    }
}

/// Apply the stricter rule and probe dimensions, then test the swept trace against board
/// material, regional and terminal restrictions and fixed copper. A refused comparison leaves
/// this probe indeterminate.
#[allow(clippy::too_many_arguments)]
fn pin_access_probe_status(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    boundary: &BoardBoundaryGeometry,
    fixed: &FixedObstacles,
    route_policy: &NegotiatedRoutePolicy,
    terminal: &RoutingTerminal,
    layer: TraceLayer,
    direction: PlacementPinAccessDirection,
    end: &Point2,
    policy: &PlacementPinAccessPolicy,
) -> PlacementPinAccessStatus {
    let start = &terminal.center;
    let route_direction = match direction {
        PlacementPinAccessDirection::NegativeX | PlacementPinAccessDirection::PositiveX => {
            RouteDirection::Horizontal
        }
        PlacementPinAccessDirection::NegativeY | PlacementPinAccessDirection::PositiveY => {
            RouteDirection::Vertical
        }
    };
    let Some((rule_width, rule_clearance)) =
        edge_net_rule(layout, handoff, &terminal.net, route_policy, start, end)
    else {
        return PlacementPinAccessStatus::Indeterminate;
    };
    let Some(width) = exact_max(&rule_width, &policy.minimum_trace_width) else {
        return PlacementPinAccessStatus::Indeterminate;
    };
    let Some(clearance) = exact_max(&rule_clearance, &policy.minimum_clearance) else {
        return PlacementPinAccessStatus::Indeterminate;
    };
    let Ok(half_width) = width / Real::from(2) else {
        return PlacementPinAccessStatus::Indeterminate;
    };
    let expanded = half_width.clone() + clearance.clone();
    let Some(physical) = segment_is_legal(layout, boundary, start, end, &expanded, layer) else {
        return PlacementPinAccessStatus::Indeterminate;
    };
    if !physical {
        return PlacementPinAccessStatus::Blocked;
    }
    for region in &layout.rules.route_constraint_regions {
        if !constraint_selects_net(&region.nets, &terminal.net) {
            continue;
        }
        let Some(touches) = edge_touches_region(start, end, &region.boundary) else {
            return PlacementPinAccessStatus::Indeterminate;
        };
        if touches
            && (!region.allowed_layers.contains(&layer)
                || !region.allowed_directions.contains(&route_direction))
        {
            return PlacementPinAccessStatus::Blocked;
        }
    }
    for escape in &layout.rules.escape_policies {
        if escape.instances.contains(&terminal.instance)
            && constraint_selects_net(&escape.nets, &terminal.net)
            && (!escape.allowed_layers.contains(&layer)
                || !escape.allowed_directions.contains(&route_direction))
        {
            return PlacementPinAccessStatus::Blocked;
        }
    }
    match segment_clear_of_fixed(
        start,
        end,
        ClearanceSubject {
            physical_radius: &half_width,
            clearance: &clearance,
            net: &terminal.net,
            paired_net: None,
        },
        layer,
        fixed,
    ) {
        Some(true) => PlacementPinAccessStatus::Accessible,
        Some(false) => PlacementPinAccessStatus::Blocked,
        None => PlacementPinAccessStatus::Indeterminate,
    }
}

/// Sum admitted states across passes and count limit failures in the
/// final pass. One joint refusal accounts for two failed nets.
fn route_work_evidence(
    policy: &NegotiatedRoutePolicy,
    grid: &Grid,
    iterations: &[NegotiatedRouteIteration],
    failures: &[NegotiatedRouteFailure],
    iteration_budget_exhausted: bool,
) -> NegotiatedRouteWorkEvidence {
    NegotiatedRouteWorkEvidence {
        grid_nodes: grid.planar_node_count().saturating_mul(grid.layers.len()),
        iteration_budget: policy.maximum_iterations,
        iterations_executed: iterations.len(),
        expansion_budget_per_connection: policy.maximum_expansions_per_connection,
        expanded_states_total: iterations.iter().fold(0_usize, |total, iteration| {
            total.saturating_add(iteration.expanded_states)
        }),
        peak_expanded_states_per_iteration: iterations
            .iter()
            .map(|iteration| iteration.expanded_states)
            .max()
            .unwrap_or_default(),
        expansion_limit_failures: failures
            .iter()
            .filter(|failure| {
                matches!(
                    failure,
                    NegotiatedRouteFailure::ExpansionLimit { .. }
                        | NegotiatedRouteFailure::DifferentialPairExpansionLimit(_)
                )
            })
            .count(),
        iteration_budget_exhausted,
    }
}

/// Count a failed joint search once for each member in the pass summary.
fn failed_net_count(failure: &NegotiatedRouteFailure) -> usize {
    match failure {
        NegotiatedRouteFailure::DifferentialPairNoPath(_)
        | NegotiatedRouteFailure::DifferentialPairExpansionLimit(_)
        | NegotiatedRouteFailure::DifferentialPairIndeterminate(_) => 2,
        _ => 1,
    }
}

/// Copy provisional paths, shared resources and failures into board coordinates for
/// deterministic replay, even on a failed pass.
fn retain_iteration_state(
    iteration: usize,
    routes: &BTreeMap<NetId, NetRoute>,
    occupancy: &BTreeMap<Resource, BTreeSet<NetId>>,
    grid: &Grid,
    failures: &[NegotiatedRouteFailure],
) -> NegotiatedRouteIterationState {
    let nets = routes
        .iter()
        .map(|(net, route)| NegotiatedRouteNetState {
            net: net.clone(),
            paths: route
                .paths
                .iter()
                .map(|path| {
                    path.iter()
                        .map(|node| NegotiatedRouteNodeState {
                            center: grid.point(*node),
                            layer: grid.layers[node.layer],
                        })
                        .collect()
                })
                .collect(),
        })
        .collect();
    let conflicts = occupancy
        .iter()
        .filter(|(_, nets)| nets.len() > 1)
        .map(|(resource, nets)| NegotiatedRouteConflictState {
            geometry: match resource {
                Resource::Node(node) => NegotiatedRouteConflictGeometry::Node {
                    center: grid.point(*node),
                    layer: grid.layers[node.layer],
                },
                Resource::Edge(first, second) => NegotiatedRouteConflictGeometry::Segment {
                    start: grid.point(*first),
                    end: grid.point(*second),
                    layer: grid.layers[first.layer],
                },
                Resource::DiagonalCell(lower_left, upper_right) => {
                    NegotiatedRouteConflictGeometry::DiagonalCell {
                        lower_left: grid.point(*lower_left),
                        upper_right: grid.point(*upper_right),
                        layer: grid.layers[lower_left.layer],
                    }
                }
                Resource::Via(first, second) => {
                    let first_layer = grid.layers[first.layer];
                    let second_layer = grid.layers[second.layer];
                    let (start_layer, end_layer) = if first_layer <= second_layer {
                        (first_layer, second_layer)
                    } else {
                        (second_layer, first_layer)
                    };
                    NegotiatedRouteConflictGeometry::Via {
                        center: grid.point(*first),
                        start_layer,
                        end_layer,
                    }
                }
            },
            nets: nets.iter().cloned().collect(),
        })
        .collect();
    NegotiatedRouteIterationState {
        iteration,
        nets,
        conflicts,
        failures: failures.to_vec(),
    }
}

/// Address one intersection in the grid that owns the search. Derived order breaks queue ties
/// by X, Y and then layer index.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
struct Node {
    /// Index into the increasing abscissas.
    x: usize,
    /// Index into the increasing ordinates.
    y: usize,
    /// Position in the stackup’s conductor sequence.
    layer: usize,
}

/// Key shared occupancy and historical congestion by geometric resource.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
enum Resource {
    /// A claimed intersection on one conductor.
    Node(
        /// Occupied position and layer.
        Node,
    ),
    /// A planar edge with endpoints in canonical node order.
    Edge(
        /// First ordered endpoint.
        Node,
        /// Second ordered endpoint.
        Node,
    ),
    /// A square shared by crossing diagonals, indexed by opposite corners.
    DiagonalCell(
        /// Lower-left corner.
        Node,
        /// Upper-right corner.
        Node,
    ),
    /// A layer transition with endpoints in canonical node order.
    Via(
        /// Earlier conductor position.
        Node,
        /// Later conductor position.
        Node,
    ),
}

/// Orientation class used by bend costs, direction rules and span merging. Reversal keeps the
/// class. Arbitrary slopes also need a collinearity test before merging.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
enum Direction {
    /// Motion along one row.
    Horizontal,
    /// Motion along one column.
    Vertical,
    /// Equal absolute displacements with equal signs.
    DiagonalRising,
    /// Equal absolute displacements with opposite signs.
    DiagonalFalling,
    /// Oblique planar motion with unequal absolute displacements.
    Arbitrary,
    /// Movement between conductor layers.
    Via,
}

/// Distinguish arrivals at the same node when their next bend costs can differ.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct SearchState {
    /// Intersection reached by the partial path.
    node: Node,
    /// Incoming class, absent at a tree seed.
    direction: Option<Direction>,
}

/// Simultaneous positions of a translated pair on a common conductor.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct PairNodes {
    /// Reference node used to enumerate moves.
    positive: Node,
    /// Node located at the prepared translation from the reference.
    negative: Node,
}

/// Joint queue key for synchronized motion and bend charging.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
struct PairSearchState {
    /// Member positions after the previous transition.
    nodes: PairNodes,
    /// Shared incoming class, absent at a prepared source.
    direction: Option<Direction>,
}

/// Exact board coordinates and layer access for one routing run. A searchable node may still
/// violate a physical obstacle or rule.
#[derive(Clone, Debug)]
struct Grid {
    /// Sorted distinct board X coordinates.
    xs: Vec<Real>,
    /// Sorted distinct board Y coordinates.
    ys: Vec<Real>,
    /// Conductor identifiers in stackup order, omitting dielectrics.
    layers: Vec<TraceLayer>,
    /// Exact board material consulted during clearance checks.
    boundary: BoardBoundaryGeometry,
    /// Distinct abscissas added to the base pitch sequence.
    injected_x_coordinates: usize,
    /// Distinct ordinates added to the base pitch sequence.
    injected_y_coordinates: usize,
    /// Searchable index pairs for local refinement. Absence admits the full axis product.
    active_planar_nodes: Option<BTreeSet<(usize, usize)>>,
    /// Reference count for local additions. Outside local mode this equals the complete
    /// planar count.
    coarse_planar_nodes: usize,
}

impl Grid {
    /// Build axes over the strict exterior enclosure. Inject translated pair coordinates in
    /// feature mode. Local meshes admit coarse intersections and points inside refinement
    /// boxes. Reject oversized axes or layered node counts.
    fn new(
        layout: &PcbLayout,
        handoff: &RoutingProblemReport,
        policy: &NegotiatedRoutePolicy,
    ) -> Result<Self, NegotiatedRouterError> {
        let boundary = crate::layout::certified_boundary(
            layout.outline.boundary_geometry(PredicatePolicy::STRICT),
        )
        .map_err(NegotiatedRouterError::InvalidBoardBoundary)?;
        let (min, max) = boundary
            .exterior_bounds()
            .map_err(NegotiatedRouterError::InvalidBoardBoundary)?;
        let (
            (mut xs, mut injected_x_coordinates),
            (mut ys, mut injected_y_coordinates),
            local_refinement,
        ) = match &policy.grid_mode {
            NegotiatedGridMode::Uniform => (
                (
                    grid_axis(
                        min.x.clone(),
                        max.x.clone(),
                        &policy.grid_pitch,
                        policy.maximum_expansions_per_connection,
                    )?,
                    0,
                ),
                (
                    grid_axis(
                        min.y.clone(),
                        max.y.clone(),
                        &policy.grid_pitch,
                        policy.maximum_expansions_per_connection,
                    )?,
                    0,
                ),
                None,
            ),
            NegotiatedGridMode::FeatureAligned {
                coarse_pitch_multiplier,
                feature_halo_steps,
            } => {
                let coarse_pitch =
                    policy.grid_pitch.clone() * Real::from(*coarse_pitch_multiplier as u128);
                let x_features = routing_feature_coordinates(layout, handoff, Axis::X);
                let y_features = routing_feature_coordinates(layout, handoff, Axis::Y);
                (
                    adaptive_grid_axis(
                        min.x.clone(),
                        max.x.clone(),
                        &coarse_pitch,
                        &policy.grid_pitch,
                        &x_features,
                        *feature_halo_steps,
                        policy.maximum_expansions_per_connection,
                    )?,
                    adaptive_grid_axis(
                        min.y.clone(),
                        max.y.clone(),
                        &coarse_pitch,
                        &policy.grid_pitch,
                        &y_features,
                        *feature_halo_steps,
                        policy.maximum_expansions_per_connection,
                    )?,
                    None,
                )
            }
            NegotiatedGridMode::LocallyRefined {
                coarse_pitch_multiplier,
                regions,
            } => {
                let coarse_pitch =
                    policy.grid_pitch.clone() * Real::from(*coarse_pitch_multiplier as u128);
                let coarse_xs = grid_axis(
                    min.x.clone(),
                    max.x.clone(),
                    &coarse_pitch,
                    policy.maximum_expansions_per_connection,
                )?;
                let coarse_ys = grid_axis(
                    min.y.clone(),
                    max.y.clone(),
                    &coarse_pitch,
                    policy.maximum_expansions_per_connection,
                )?;
                let mut local_xs = coarse_xs.clone();
                let mut local_ys = coarse_ys.clone();
                for region in regions {
                    validate_refinement_region(region, &min, &max, &coarse_xs, &coarse_ys)?;
                    local_xs.extend(refinement_grid_axis(
                        region.min.x.clone(),
                        region.max.x.clone(),
                        &policy.grid_pitch,
                        policy.maximum_expansions_per_connection,
                    )?);
                    local_ys.extend(refinement_grid_axis(
                        region.min.y.clone(),
                        region.max.y.clone(),
                        &policy.grid_pitch,
                        policy.maximum_expansions_per_connection,
                    )?);
                    compact_axis_batch(&mut local_xs, policy.maximum_expansions_per_connection)?;
                    compact_axis_batch(&mut local_ys, policy.maximum_expansions_per_connection)?;
                }
                sort_dedup_coordinates(&mut local_xs)?;
                sort_dedup_coordinates(&mut local_ys)?;
                if local_xs.len() > policy.maximum_expansions_per_connection
                    || local_ys.len() > policy.maximum_expansions_per_connection
                {
                    return Err(NegotiatedRouterError::GridTooLarge);
                }
                for region in regions {
                    validate_refined_axis_spacing(
                        &local_xs,
                        &region.min.x,
                        &region.max.x,
                        &policy.grid_pitch,
                    )?;
                    validate_refined_axis_spacing(
                        &local_ys,
                        &region.min.y,
                        &region.max.y,
                        &policy.grid_pitch,
                    )?;
                }
                let injected_x = local_xs.len().saturating_sub(coarse_xs.len());
                let injected_y = local_ys.len().saturating_sub(coarse_ys.len());
                (
                    (local_xs, injected_x),
                    (local_ys, injected_y),
                    Some((coarse_xs, coarse_ys, regions)),
                )
            }
        };
        if matches!(&policy.grid_mode, NegotiatedGridMode::FeatureAligned { .. }) {
            for geometry in differential_pair_grid_geometry(layout, handoff, policy)? {
                for point in geometry.endpoint_points {
                    if coordinate_is_in_bounds(&point.x, &min.x, &max.x)?
                        && numeric_position(&xs, &point.x)
                            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                            .is_none()
                    {
                        xs.push(point.x);
                        injected_x_coordinates = injected_x_coordinates.saturating_add(1);
                    }
                    if coordinate_is_in_bounds(&point.y, &min.y, &max.y)?
                        && numeric_position(&ys, &point.y)
                            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                            .is_none()
                    {
                        ys.push(point.y);
                        injected_y_coordinates = injected_y_coordinates.saturating_add(1);
                    }
                }
                sort_dedup_coordinates(&mut xs)?;
                sort_dedup_coordinates(&mut ys)?;
                if xs.len() > policy.maximum_expansions_per_connection
                    || ys.len() > policy.maximum_expansions_per_connection
                {
                    return Err(NegotiatedRouterError::GridTooLarge);
                }
                injected_x_coordinates =
                    injected_x_coordinates.saturating_add(close_axis_translation(
                        &mut xs,
                        &geometry.translation.x,
                        &min.x,
                        &max.x,
                        policy.maximum_expansions_per_connection,
                    )?);
                injected_y_coordinates =
                    injected_y_coordinates.saturating_add(close_axis_translation(
                        &mut ys,
                        &geometry.translation.y,
                        &min.y,
                        &max.y,
                        policy.maximum_expansions_per_connection,
                    )?);
            }
        }
        let layers = layout
            .stackup
            .layers
            .iter()
            .filter_map(|layer| match layer.kind {
                crate::StackupLayerKind::Conductor(layer) => Some(layer),
                _ => None,
            })
            .collect::<Vec<_>>();
        // Enforce the layered node cap before allocating a full local mask.
        let planar_limit = policy
            .maximum_expansions_per_connection
            .saturating_mul(16)
            .checked_div(layers.len())
            .ok_or(NegotiatedRouterError::InvalidPolicy)?;
        let bounded_count = |x: usize, y: usize| {
            x.checked_mul(y)
                .filter(|count| *count <= planar_limit)
                .ok_or(NegotiatedRouterError::GridTooLarge)
        };
        let (active_planar_nodes, coarse_planar_nodes) =
            if let Some((coarse_xs, coarse_ys, regions)) = local_refinement {
                let coarse_count = bounded_count(coarse_xs.len(), coarse_ys.len())?;
                let mut active = BTreeSet::new();
                for (x, x_coordinate) in xs.iter().enumerate() {
                    for (y, y_coordinate) in ys.iter().enumerate() {
                        let coarse = numeric_position(&coarse_xs, x_coordinate)
                            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                            .is_some()
                            && numeric_position(&coarse_ys, y_coordinate)
                                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                                .is_some();
                        let mut refined = false;
                        for region in regions {
                            if coordinate_is_in_bounds(x_coordinate, &region.min.x, &region.max.x)?
                                && coordinate_is_in_bounds(
                                    y_coordinate,
                                    &region.min.y,
                                    &region.max.y,
                                )?
                            {
                                refined = true;
                                break;
                            }
                        }
                        if coarse || refined {
                            if active.len() == planar_limit {
                                return Err(NegotiatedRouterError::GridTooLarge);
                            }
                            active.insert((x, y));
                        }
                    }
                }
                (Some(active), coarse_count)
            } else {
                (None, bounded_count(xs.len(), ys.len())?)
            };
        Ok(Self {
            xs,
            ys,
            layers,
            boundary,
            injected_x_coordinates,
            injected_y_coordinates,
            active_planar_nodes,
            coarse_planar_nodes,
        })
    }

    /// Report final axis sizes, injected coordinates and active intersections for the mode
    /// used to construct this grid.
    fn evidence(&self, mode: &NegotiatedGridMode) -> NegotiatedGridEvidence {
        NegotiatedGridEvidence {
            mode: mode.clone(),
            x_coordinates: self.xs.len(),
            y_coordinates: self.ys.len(),
            conductor_layers: self.layers.len(),
            injected_x_coordinates: self.injected_x_coordinates,
            injected_y_coordinates: self.injected_y_coordinates,
            active_planar_nodes: self.planar_node_count(),
            refined_planar_nodes: self
                .planar_node_count()
                .saturating_sub(self.coarse_planar_nodes),
        }
    }

    /// Test planar membership for an in-range node. Every layer shares the same active mask.
    fn is_active(&self, node: Node) -> bool {
        self.active_planar_nodes
            .as_ref()
            .is_none_or(|active| active.contains(&(node.x, node.y)))
    }

    /// Count searchable intersections before multiplying by conductor count.
    fn planar_node_count(&self) -> usize {
        self.active_planar_nodes.as_ref().map_or_else(
            || self.xs.len().saturating_mul(self.ys.len()),
            BTreeSet::len,
        )
    }

    /// Recover an in-range node’s board position independently of its layer.
    fn point(&self, node: Node) -> Point2 {
        Point2::new(self.xs[node.x].clone(), self.ys[node.y].clone())
    }

    /// Charge a planar edge or heuristic displacement in whole pitch
    /// units, rounding up. Like combined queue costs, a certified count
    /// beyond u64 saturates. An undecided length or ceiling stops search.
    fn euclidean_units(
        &self,
        first: Node,
        second: Node,
        policy: &NegotiatedRoutePolicy,
    ) -> Option<u64> {
        let dx = self.xs[first.x].clone() - self.xs[second.x].clone();
        let dy = self.ys[first.y].clone() - self.ys[second.y].clone();
        let span = crate::routing::displacement_length(dx, dy).ok()?;
        match span_units(
            &span,
            &policy.grid_pitch,
            policy.maximum_expansions_per_connection,
        ) {
            Ok(count) => Some(count),
            Err(NegotiatedRouterError::GridTooLarge) => Some(u64::MAX),
            Err(_) => None,
        }
    }

    /// Locate a terminal on active intersections of its accessible conductors. The outer
    /// absence denotes undecided coordinate order and the inner absence denotes no usable
    /// node.
    fn terminal_nodes(&self, point: &Point2, layers: &[TraceLayer]) -> Option<Option<Vec<Node>>> {
        let Some(x) = numeric_position(&self.xs, &point.x)? else {
            return Some(None);
        };
        let Some(y) = numeric_position(&self.ys, &point.y)? else {
            return Some(None);
        };
        let nodes = layers
            .iter()
            .filter_map(|layer| {
                self.layers
                    .iter()
                    .position(|candidate| candidate == layer)
                    .map(|layer| Node { x, y, layer })
                    .filter(|node| self.is_active(*node))
            })
            .collect::<Vec<_>>();
        Some((!nodes.is_empty()).then_some(nodes))
    }
}

/// Scan even unsorted injections for certified equality. An exact hit suffices despite
/// earlier unknowns. Prove absence only after excluding every coordinate.
fn numeric_position(values: &[Real], target: &Real) -> Option<Option<usize>> {
    let mut indeterminate = false;
    for (index, value) in values.iter().enumerate() {
        match value.predicate_cmp(target) {
            Some(Ordering::Equal) => return Some(Some(index)),
            Some(Ordering::Less | Ordering::Greater) => {}
            None => indeterminate = true,
        }
    }
    if indeterminate { None } else { Some(None) }
}

/// Provisional tree with one path per attachment and distinct occupancy keys for congestion
/// accounting.
#[derive(Clone, Debug, Default)]
struct NetRoute {
    /// Traversal-ordered nodes including layer transitions.
    paths: Vec<Vec<Node>>,
    /// Union of occupied nodes, edges, diagonal cells and vias.
    resources: BTreeSet<Resource>,
    /// Reduced widths for retained differential escape edges.
    width_overrides: BTreeMap<Resource, Real>,
}

/// Immutable inputs shared by all searches in one negotiation pass.
struct RouterContext<'a> {
    /// Board geometry, rules, pad patterns and placements.
    layout: &'a PcbLayout,
    /// Validated terminals, aliases and resolved electrical rules.
    handoff: &'a RoutingProblemReport,
    /// Coordinate and conductor index space for this pass.
    grid: &'a Grid,
    /// Search limits, costs, topology and dimensional defaults.
    policy: &'a NegotiatedRoutePolicy,
    /// Accumulated penalties from earlier conflicted passes.
    history: &'a BTreeMap<Resource, u64>,
    /// Copper and pads that the pass must route around.
    fixed: &'a FixedObstacles,
}

/// Electrical and physical context for testing one member’s transitions.
struct SearchContext<'a> {
    /// Shared pass inputs and accumulated history.
    router: &'a RouterContext<'a>,
    /// Logical owner of the proposed path.
    net: &'a NetId,
    /// Zero-based target within this net’s terminal sequence.
    terminal_index: usize,
    /// Radius used to check via land clearance.
    via_half_land: &'a Real,
    /// Effective via dimensions and permitted spans.
    via_style: &'a ResolvedViaStyle,
    /// Synchronized partner, when testing a differential move.
    paired_net: Option<&'a NetId>,
    /// Resources claimed earlier in this pass by successful searches.
    occupancy: &'a BTreeMap<Resource, BTreeSet<NetId>>,
}

/// Exact translated search problem after matching terminal order and preparing layer-specific
/// fanouts at both ends.
#[derive(Clone, Debug)]
struct PreparedDifferentialPair {
    /// Authored pair identity, spacing, skew and optional neckdown.
    pair: DifferentialPair,
    /// Displacement from positive to negative on the joint portion.
    translation: Point2,
    /// Joint starts indexed by usable conductor.
    sources: BTreeSet<PairNodes>,
    /// Candidate joint ends used in the heuristic and target checks.
    targets: Vec<PairNodes>,
    /// Paths from the original pads into each possible joint start.
    source_escapes: BTreeMap<PairNodes, DifferentialPairEscape>,
    /// Paths from each possible joint end to its destination pads.
    target_escapes: BTreeMap<PairNodes, DifferentialPairEscape>,
    /// Per-member outward displacement for a neckdown, absent for nominal spacing.
    neckdown_transition_length: Option<Real>,
    /// Half the maximum positive trace width used to set nominal spacing.
    positive_half_width: Real,
    /// Half the maximum negative trace width used to set nominal spacing.
    negative_half_width: Real,
    /// Positive via land radius used for separation and edge tests.
    positive_via_half_land: Real,
    /// Negative via land radius used for separation and edge tests.
    negative_via_half_land: Real,
    /// Resolved positive transition style and layer restrictions.
    positive_via_style: ResolvedViaStyle,
    /// Resolved negative transition style and layer restrictions.
    negative_via_style: ResolvedViaStyle,
}

/// Same-layer access paths linking both terminal centers and the joint translation. Nominal
/// spacing needs only a single node per member.
#[derive(Clone, Debug)]
struct DifferentialPairEscape {
    /// Positive path in final traversal order.
    positive: Vec<Node>,
    /// Negative path in final traversal order.
    negative: Vec<Node>,
}

/// Via manufacturing intent after applying net class preferences and policy defaults.
#[derive(Clone, Debug, PartialEq)]
struct ResolvedViaStyle {
    /// Named style supplying the dimensions, if any.
    id: Option<ViaStyleId>,
    /// Outer diameter for obstacle and spacing checks.
    land_diameter: Real,
    /// Diameter of the round drilled opening.
    drill_diameter: Real,
    /// Plating used for the emitted drill intent.
    plating: Plating,
    /// Surface opening intent restored on the semantic via.
    mask: ViaMaskIntent,
    /// Allowed conductor pairs, empty for unrestricted spans.
    allowed_spans: Vec<ViaStyleSpan>,
}

impl ResolvedViaStyle {
    /// Normalize endpoint order before consulting a nonempty span list.
    fn allows(&self, first: TraceLayer, second: TraceLayer) -> bool {
        if self.allowed_spans.is_empty() {
            return true;
        }
        let (start_layer, end_layer) = if first <= second {
            (first, second)
        } else {
            (second, first)
        };
        self.allowed_spans
            .iter()
            .any(|span| span.start_layer == start_layer && span.end_layer == end_layer)
    }

    /// Halve the land diameter exactly for circular clearance tests.
    fn half_land(&self) -> Result<Real, NegotiatedRouterError> {
        (self.land_diameter.clone() / Real::from(2))
            .map_err(|_| NegotiatedRouterError::InvalidPolicy)
    }
}

/// Straight trace on a net excluded from rerouting, modeled as a capsule.
#[derive(Clone, Debug)]
struct FixedLine {
    /// Owner used to exclude same-net obstacles.
    net: NetId,
    /// Conductor occupied by the capsule.
    layer: TraceLayer,
    /// First centerline endpoint.
    start: Point2,
    /// Second centerline endpoint.
    end: Point2,
    /// Half of the retained trace width.
    radius: Real,
    /// Owner’s base clearance for pairwise separation.
    clearance: Real,
}

/// Circular obstacle from a retained via or a derived stitching via.
#[derive(Clone, Debug)]
struct FixedDisc {
    /// Electrical owner of the land.
    net: NetId,
    /// Conductors in the inclusive via span.
    layers: Vec<TraceLayer>,
    /// Shared center in board coordinates.
    center: Point2,
    /// Half of the land diameter.
    radius: Real,
    /// Clearance resolved for the via’s net.
    clearance: Real,
}

/// Placed pad kept in local coordinates so noncircular outlines and rotations survive
/// clearance tests.
#[derive(Clone, Debug)]
struct FixedPad {
    /// Mapped electrical owner. An unmapped pad remains an obstacle.
    net: Option<NetId>,
    /// Accessible copper layers after placement.
    layers: Vec<TraceLayer>,
    /// Board transform including placement side.
    placement: PcbPlacement,
    /// Pad center relative to the land pattern.
    center: Point2,
    /// Additional pad rotation within the pattern.
    rotation_degrees: Real,
    /// Authored pad outline in its own frame.
    shape: PadShape,
    /// Mapped net’s base clearance, zero for an unmapped pad.
    clearance: Real,
}

/// Obstacles fixed for the entire search, independent of pass occupancy.
#[derive(Clone, Debug, Default)]
struct FixedObstacles {
    /// Capsules from retained planar routes.
    lines: Vec<FixedLine>,
    /// Lands from retained and stitching vias.
    discs: Vec<FixedDisc>,
    /// All placed pads with resolvable land patterns.
    pads: Vec<FixedPad>,
}

/// Dimensions and ownership of a candidate centerline or via tested against fixed obstacles.
struct ClearanceSubject<'a> {
    /// Trace half-width or land radius before clearance.
    physical_radius: &'a Real,
    /// Candidate separation rule combined with the obstacle’s own rule.
    clearance: &'a Real,
    /// Electrical owner of the candidate.
    net: &'a NetId,
    /// Synchronized partner also excluded from fixed-copper comparisons.
    paired_net: Option<&'a NetId>,
}

impl FixedObstacles {
    /// Exclude selected authored routes and vias, retain derived stitching and resolve all
    /// placed pad layers. A curved fixed trace rejects the inventory with its route identity.
    fn from_layout(
        layout: &PcbLayout,
        handoff: &RoutingProblemReport,
        selected: &[NetId],
        policy: &NegotiatedRoutePolicy,
    ) -> Result<Self, NegotiatedRouterError> {
        let selected = selected.iter().collect::<BTreeSet<_>>();
        let mut result = Self::default();
        for route in &layout.routes {
            if selected.contains(&route.net) {
                continue;
            }
            let radius = (route.width.clone() / Real::from(2))
                .expect("validated route width has a nonzero divisor");
            let (_, clearance) = net_rule(handoff, &route.net, policy);
            for segment in &route.segments {
                let PcbRouteSegment::Line(segment) = segment else {
                    return Err(NegotiatedRouterError::UnsupportedFixedRoute(
                        route.id.clone(),
                    ));
                };
                result.lines.push(FixedLine {
                    net: route.net.clone(),
                    layer: route.layer,
                    start: segment.start().clone(),
                    end: segment.end().clone(),
                    radius: radius.clone(),
                    clearance: clearance.clone(),
                });
            }
        }
        // The routing handoff retains all authored vias first, then the realized stitching grid.
        let derived = handoff.problem.existing_vias.iter().skip(layout.vias.len());
        for via in layout
            .vias
            .iter()
            .filter(|via| !selected.contains(&via.net))
            .chain(derived)
        {
            let (_, clearance) = net_rule(handoff, &via.net, policy);
            result.discs.push(FixedDisc {
                net: via.net.clone(),
                layers: layout
                    .stackup
                    .layers
                    .iter()
                    .filter_map(|layer| match layer.kind {
                        crate::StackupLayerKind::Conductor(layer)
                            if layer >= via.start_layer && layer <= via.end_layer =>
                        {
                            Some(layer)
                        }
                        _ => None,
                    })
                    .collect(),
                center: via.center.clone(),
                radius: (via.land_diameter.clone() / Real::from(2))
                    .expect("validated via land has a nonzero divisor"),
                clearance,
            });
        }
        for placement in &layout.placements {
            let Some(pattern) = layout
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)
            else {
                continue;
            };
            for pad in &pattern.pads {
                let terminal = handoff.problem.terminals.iter().find(|terminal| {
                    terminal.instance == placement.instance && terminal.pad == pad.id
                });
                let net = terminal.map(|terminal| terminal.net.clone());
                let clearance = net
                    .as_ref()
                    .map_or_else(Real::zero, |net| net_rule(handoff, net, policy).1);
                let layers = match terminal {
                    Some(terminal) => terminal.layers.clone(),
                    None => crate::routing::placed_pad_layers(layout, placement, pad)
                        .map_err(NegotiatedRouterError::InvalidProblem)?,
                };
                result.pads.push(FixedPad {
                    net,
                    layers,
                    placement: placement.clone(),
                    center: pad.center.clone(),
                    rotation_degrees: pad.rotation_degrees.clone(),
                    shape: pad.shape.clone(),
                    clearance,
                });
            }
        }
        Ok(result)
    }
}

/// Take exact magnitude for coordinate spans, offsets and skew.
fn real_abs(value: &Real) -> Real {
    value.abs()
}

/// Check physical signs and drill fit, positive search limits and mode-specific bounds.
/// Preserve unknown order separately from a proven invalid dimension.
fn validate_policy(policy: &NegotiatedRoutePolicy) -> Result<(), NegotiatedRouterError> {
    let positive = |value: &Real| {
        value
            .predicate_gt(&Real::zero())
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)
    };
    if !positive(&policy.grid_pitch)?
        || matches!(
            &policy.grid_mode,
            NegotiatedGridMode::FeatureAligned {
                coarse_pitch_multiplier: 0,
                ..
            }
        )
        || matches!(
            &policy.grid_mode,
            NegotiatedGridMode::FeatureAligned {
                feature_halo_steps,
                ..
            } if *feature_halo_steps > policy.maximum_expansions_per_connection
        )
        || matches!(
            &policy.grid_mode,
            NegotiatedGridMode::LocallyRefined {
                coarse_pitch_multiplier: 0,
                ..
            }
        )
        || matches!(
            &policy.grid_mode,
            NegotiatedGridMode::LocallyRefined { regions, .. }
                if regions.is_empty()
                    || regions.len() > policy.maximum_expansions_per_connection
        )
        || matches!(
            policy.planar_topology,
            NegotiatedPlanarTopology::AnyAngle {
                maximum_neighbors_per_node: 0
            }
        )
        || matches!(
            policy.planar_topology,
            NegotiatedPlanarTopology::AnyAngle {
                maximum_neighbors_per_node
            } if maximum_neighbors_per_node > policy.maximum_expansions_per_connection
        )
        || policy.maximum_iterations == 0
        || policy.maximum_expansions_per_connection == 0
        || !positive(&policy.default_trace_width)?
        || !policy
            .default_clearance
            .predicate_ge(&Real::zero())
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        || !positive(&policy.via_land_diameter)?
        || !positive(&policy.via_drill_diameter)?
        || !policy
            .via_drill_diameter
            .predicate_le(&policy.via_land_diameter)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
    {
        return Err(NegotiatedRouterError::InvalidPolicy);
    }
    Ok(())
}

/// Compare pitch against every ordered pair of selected trace and via envelopes, including
/// self pairs and regional maxima. Octilinear motion also needs sufficient perpendicular
/// spacing.
fn validate_selected_spacing(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    selected: &[NetId],
    grid: &Grid,
    policy: &NegotiatedRoutePolicy,
) -> Result<(), NegotiatedRouterError> {
    let octilinear_spacing = if policy.planar_topology == NegotiatedPlanarTopology::Octilinear {
        minimum_octilinear_track_spacing(grid)?
    } else {
        None
    };
    for first in selected {
        let (first_width, first_clearance) = maximum_net_rule(layout, handoff, first, policy)?;
        let first_via = resolved_via_style(layout, first, policy).half_land()?;
        let first_half =
            (first_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
        for second in selected {
            let (second_width, second_clearance) =
                maximum_net_rule(layout, handoff, second, policy)?;
            let second_via = resolved_via_style(layout, second, policy).half_land()?;
            let second_half =
                (second_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
            let clearance = exact_max(&first_clearance, &second_clearance)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            let requirements = [
                first_half.clone() + second_half + clearance.clone(),
                first_via.clone() + second_via.clone() + clearance.clone(),
                first_half.clone() + second_via + clearance,
            ];
            for required in &requirements {
                if policy
                    .grid_pitch
                    .predicate_lt(required)
                    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                {
                    return Err(NegotiatedRouterError::InvalidPolicy);
                }
                if let Some(available) = &octilinear_spacing
                    && available
                        .predicate_lt(required)
                        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                {
                    return Err(NegotiatedRouterError::InvalidPolicy);
                }
            }
        }
    }
    Ok(())
}

/// Minimize horizontal span divided by √2 over active 45-degree neighbors. No available
/// diagonal leaves the extra spacing requirement absent.
fn minimum_octilinear_track_spacing(grid: &Grid) -> Result<Option<Real>, NegotiatedRouterError> {
    let root_two = Real::from(2)
        .sqrt()
        .map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
    let mut minimum = None::<Real>;
    for x in 0..grid.xs.len() {
        for y in 0..grid.ys.len() {
            let node = Node { x, y, layer: 0 };
            if !grid.is_active(node) {
                continue;
            }
            for (x_forward, y_forward) in [(true, true), (true, false)] {
                let Some(neighbor) = active_diagonal_neighbor(grid, node, x_forward, y_forward)
                    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                else {
                    continue;
                };
                let span = real_abs(&(grid.xs[neighbor.x].clone() - grid.xs[node.x].clone()));
                let spacing =
                    (span / root_two.clone()).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
                minimum = Some(match minimum {
                    Some(current) => match current.predicate_cmp(&spacing) {
                        Some(Ordering::Less | Ordering::Equal) => current,
                        Some(Ordering::Greater) => spacing,
                        None => return Err(NegotiatedRouterError::IndeterminatePredicate),
                    },
                    None => spacing,
                });
            }
        }
    }
    Ok(minimum)
}

/// Select the greater scalar, preferring the first on certified equality. Propagate undecided
/// order.
fn exact_max(first: &Real, second: &Real) -> Option<Real> {
    match first.predicate_cmp(second)? {
        Ordering::Less => Some(second.clone()),
        Ordering::Equal | Ordering::Greater => Some(first.clone()),
    }
}

/// Select the lesser scalar, preferring the first on certified equality. Propagate undecided
/// order.
fn exact_min(first: &Real, second: &Real) -> Option<Real> {
    match first.predicate_cmp(second)? {
        Ordering::Greater => Some(second.clone()),
        Ordering::Equal | Ordering::Less => Some(first.clone()),
    }
}

/// Compare paired rectangle corners in order, preserving any uncertainty needed to decide
/// whether refinement has stalled.
fn refinement_region_slices_equal(
    first: &[NegotiatedGridRefinementRegion],
    second: &[NegotiatedGridRefinementRegion],
) -> Option<bool> {
    if first.len() != second.len() {
        return Some(false);
    }
    first
        .iter()
        .zip(second)
        .try_fold(true, |equal, (first, second)| {
            if !equal {
                return Some(false);
            }
            Some(points_equal(&first.min, &second.min)? && points_equal(&first.max, &second.max)?)
        })
}

/// Match two terminals per member directly or in reverse order. Require constant translation,
/// supported fanout lengths, common layer access and sufficient via separation before joint
/// search.
fn prepare_differential_pair(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    grid: &Grid,
    pair: &DifferentialPair,
    policy: &NegotiatedRoutePolicy,
) -> Result<PreparedDifferentialPair, NegotiatedRouterError> {
    let positive = handoff
        .problem
        .terminals
        .iter()
        .filter(|terminal| terminal.net == pair.positive)
        .collect::<Vec<_>>();
    let negative = handoff
        .problem
        .terminals
        .iter()
        .filter(|terminal| terminal.net == pair.negative)
        .collect::<Vec<_>>();
    if positive.len() != 2 || negative.len() != 2 {
        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            pair.id.clone(),
        ));
    }

    let direct = point_deltas_equal(
        &point_delta(&positive[0].center, &negative[0].center),
        &point_delta(&positive[1].center, &negative[1].center),
    )
    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let reversed = point_deltas_equal(
        &point_delta(&positive[0].center, &negative[1].center),
        &point_delta(&positive[1].center, &negative[0].center),
    )
    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let negative_order = if direct {
        [0, 1]
    } else if reversed {
        [1, 0]
    } else {
        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            pair.id.clone(),
        ));
    };

    let (positive_width, positive_clearance) =
        maximum_net_rule(layout, handoff, &pair.positive, policy)?;
    let (negative_width, negative_clearance) =
        maximum_net_rule(layout, handoff, &pair.negative, policy)?;
    let positive_half_width =
        (positive_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
    let negative_half_width =
        (negative_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
    let positive_via_style = resolved_via_style(layout, &pair.positive, policy);
    let negative_via_style = resolved_via_style(layout, &pair.negative, policy);
    let positive_via_half_land = positive_via_style.half_land()?;
    let negative_via_half_land = negative_via_style.half_land()?;
    let required_trace_separation =
        positive_half_width.clone() + negative_half_width.clone() + pair.spacing.clone();
    let trace_separation_squared =
        required_trace_separation.clone() * required_trace_separation.clone();
    let start_separation =
        point_distance_squared(&positive[0].center, &negative[negative_order[0]].center);
    let end_separation =
        point_distance_squared(&positive[1].center, &negative[negative_order[1]].center);
    let terminal_translation =
        point_delta(&positive[0].center, &negative[negative_order[0]].center);
    let (translation, neckdown_transition_length, positive_pair_points, negative_pair_points) =
        if start_separation
            .predicate_eq(&trace_separation_squared)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            && end_separation
                .predicate_eq(&trace_separation_squared)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        {
            (
                Point2::new(terminal_translation.0, terminal_translation.1),
                None,
                positive
                    .iter()
                    .map(|terminal| terminal.center.clone())
                    .collect::<Vec<_>>(),
                negative
                    .iter()
                    .map(|terminal| terminal.center.clone())
                    .collect::<Vec<_>>(),
            )
        } else {
            let neckdown = pair.neckdown.as_ref().ok_or_else(|| {
                NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone())
            })?;
            let neckdown_separation = neckdown.trace_width.clone() + neckdown.spacing.clone();
            let neckdown_squared = neckdown_separation.clone() * neckdown_separation.clone();
            let start_matches = start_separation
                .predicate_eq(&neckdown_squared)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            let end_matches = end_separation
                .predicate_eq(&neckdown_squared)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            if !start_matches || !end_matches {
                return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                    pair.id.clone(),
                ));
            }
            if !neckdown_separation
                .predicate_lt(&required_trace_separation)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            {
                return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                    pair.id.clone(),
                ));
            }
            let transition_length = ((required_trace_separation.clone() - neckdown_separation)
                / Real::from(2))
            .map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
            if !transition_length
                .predicate_le(&neckdown.maximum_transition_length)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            {
                return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                    pair.id.clone(),
                ));
            }
            let mut positive_points = Vec::with_capacity(2);
            let mut negative_points = negative
                .iter()
                .map(|terminal| terminal.center.clone())
                .collect::<Vec<_>>();
            let mut translation = None;
            for index in 0..2 {
                let (positive_point, negative_point, endpoint_translation) = expanded_pair_centers(
                    &pair.id,
                    &positive[index].center,
                    &negative[negative_order[index]].center,
                    &required_trace_separation,
                    &transition_length,
                )?;
                if let Some(candidate) = translation.as_ref() {
                    match points_equal(candidate, &endpoint_translation) {
                        Some(true) => {}
                        Some(false) => {
                            return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                                pair.id.clone(),
                            ));
                        }
                        None => return Err(NegotiatedRouterError::IndeterminatePredicate),
                    }
                }
                translation = Some(endpoint_translation);
                positive_points.push(positive_point);
                negative_points[negative_order[index]] = negative_point;
            }
            (
                translation.expect("two differential-pair endpoints produce a translation"),
                Some(transition_length),
                positive_points,
                negative_points,
            )
        };

    let positive_nodes = positive
        .iter()
        .map(|terminal| grid.terminal_nodes(&terminal.center, &terminal.layers))
        .collect::<Option<Vec<_>>>()
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let negative_nodes = negative
        .iter()
        .map(|terminal| grid.terminal_nodes(&terminal.center, &terminal.layers))
        .collect::<Option<Vec<_>>>()
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let positive_pair_nodes = positive
        .iter()
        .zip(&positive_pair_points)
        .map(|(terminal, point)| grid.terminal_nodes(point, &terminal.layers))
        .collect::<Option<Vec<_>>>()
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let negative_pair_nodes = negative
        .iter()
        .zip(&negative_pair_points)
        .map(|(terminal, point)| grid.terminal_nodes(point, &terminal.layers))
        .collect::<Option<Vec<_>>>()
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let source_escapes = pair_endpoint_escapes(
        grid,
        &positive_nodes[0],
        &negative_nodes[negative_order[0]],
        &positive_pair_nodes[0],
        &negative_pair_nodes[negative_order[0]],
        false,
    )
    .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let target_escapes = pair_endpoint_escapes(
        grid,
        &positive_nodes[1],
        &negative_nodes[negative_order[1]],
        &positive_pair_nodes[1],
        &negative_pair_nodes[negative_order[1]],
        true,
    )
    .ok_or_else(|| NegotiatedRouterError::UnsupportedDifferentialPair(pair.id.clone()))?;
    let sources = source_escapes.keys().copied().collect::<BTreeSet<_>>();
    let targets = target_escapes.keys().copied().collect::<Vec<_>>();
    if sources.is_empty() || targets.is_empty() {
        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            pair.id.clone(),
        ));
    }

    let pair_clearance = exact_max(&positive_clearance, &negative_clearance)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let required_via_separation =
        positive_via_half_land.clone() + negative_via_half_land.clone() + pair_clearance;
    let required_via_squared = required_via_separation.clone() * required_via_separation;
    if trace_separation_squared
        .predicate_lt(&required_via_squared)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
    {
        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            pair.id.clone(),
        ));
    }

    Ok(PreparedDifferentialPair {
        pair: pair.clone(),
        translation,
        sources,
        targets,
        source_escapes,
        target_escapes,
        neckdown_transition_length,
        positive_half_width,
        negative_half_width,
        positive_via_half_land,
        negative_via_half_land,
        positive_via_style,
        negative_via_style,
    })
}

/// Subtract positive coordinates from negative coordinates to obtain the signed pairing
/// displacement.
fn point_delta(positive: &Point2, negative: &Point2) -> (Real, Real) {
    (
        negative.x.clone() - positive.x.clone(),
        negative.y.clone() - positive.y.clone(),
    )
}

/// Certify translation equality component by component, testing X first.
fn point_deltas_equal(first: &(Real, Real), second: &(Real, Real)) -> Option<bool> {
    Some(first.0.predicate_eq(&second.0)? && first.1.predicate_eq(&second.1)?)
}

/// Decide board position equality with strict predicates, short-circuiting on a distinct X
/// coordinate.
fn points_equal(first: &Point2, second: &Point2) -> Option<bool> {
    Some(first.x.predicate_eq(&second.x)? && first.y.predicate_eq(&second.y)?)
}

/// Move axis-aligned terminals apart symmetrically and retain the signed nominal translation.
/// Reject a coincident or oblique displacement by pair identity. Keep an
/// undecided direction separate from these unsupported geometries.
fn expanded_pair_centers(
    pair: &DifferentialPairId,
    positive: &Point2,
    negative: &Point2,
    separation: &Real,
    transition: &Real,
) -> Result<(Point2, Point2, Point2), NegotiatedRouterError> {
    let (x, y) = point_delta(positive, negative);
    let zero = Real::zero();
    let mut positive = positive.clone();
    let mut negative = negative.clone();
    let translation = match (
        x.predicate_cmp(&zero)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?,
        y.predicate_cmp(&zero)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?,
    ) {
        (Ordering::Greater, Ordering::Equal) => {
            positive.x -= transition.clone();
            negative.x += transition.clone();
            Point2::new(separation.clone(), zero)
        }
        (Ordering::Less, Ordering::Equal) => {
            positive.x += transition.clone();
            negative.x -= transition.clone();
            Point2::new(-separation.clone(), zero)
        }
        (Ordering::Equal, Ordering::Greater) => {
            positive.y -= transition.clone();
            negative.y += transition.clone();
            Point2::new(zero, separation.clone())
        }
        (Ordering::Equal, Ordering::Less) => {
            positive.y += transition.clone();
            negative.y -= transition.clone();
            Point2::new(zero, -separation.clone())
        }
        _ => {
            return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                pair.clone(),
            ));
        }
    };
    Ok((positive, negative, translation))
}

/// Enumerate all positive and negative access combinations on a shared conductor.
fn common_layer_pairs(positive: &[Node], negative: &[Node]) -> BTreeSet<PairNodes> {
    positive
        .iter()
        .flat_map(|positive| {
            negative.iter().filter_map(move |negative| {
                (positive.layer == negative.layer).then_some(PairNodes {
                    positive: *positive,
                    negative: *negative,
                })
            })
        })
        .collect()
}

/// Connect original and expanded centers on each shared layer. Reverse destination escapes
/// for concatenation. Missing access or a nonaxial escape rejects preparation.
fn pair_endpoint_escapes(
    grid: &Grid,
    original_positive: &[Node],
    original_negative: &[Node],
    paired_positive: &[Node],
    paired_negative: &[Node],
    reverse: bool,
) -> Option<BTreeMap<PairNodes, DifferentialPairEscape>> {
    let mut result = BTreeMap::new();
    for pair in common_layer_pairs(paired_positive, paired_negative) {
        let positive = original_positive
            .iter()
            .find(|node| node.layer == pair.positive.layer)?;
        let negative = original_negative
            .iter()
            .find(|node| node.layer == pair.negative.layer)?;
        let mut positive_path = axis_node_path(grid, *positive, pair.positive)?;
        let mut negative_path = axis_node_path(grid, *negative, pair.negative)?;
        if reverse {
            positive_path.reverse();
            negative_path.reverse();
        }
        result.insert(
            pair,
            DifferentialPairEscape {
                positive: positive_path,
                negative: negative_path,
            },
        );
    }
    Some(result)
}

/// Walk active indices inclusively along a row or column on one layer, preserving endpoint
/// order. Decline a diagonal or layer change.
fn axis_node_path(grid: &Grid, first: Node, last: Node) -> Option<Vec<Node>> {
    if first.layer != last.layer || (first.x != last.x && first.y != last.y) {
        return None;
    }
    if first.x == last.x {
        let ys = if first.y <= last.y {
            (first.y..=last.y).collect::<Vec<_>>()
        } else {
            (last.y..=first.y).rev().collect::<Vec<_>>()
        };
        return Some(
            ys.into_iter()
                .map(|y| Node { y, ..first })
                .filter(|node| grid.is_active(*node))
                .collect::<Vec<_>>(),
        );
    }
    let xs = if first.x <= last.x {
        (first.x..=last.x).collect::<Vec<_>>()
    } else {
        (last.x..=first.x).rev().collect::<Vec<_>>()
    };
    Some(
        xs.into_iter()
            .map(|x| Node { x, ..first })
            .filter(|node| grid.is_active(*node))
            .collect::<Vec<_>>(),
    )
}

/// Step from the lower bound by positive pitch, including the upper bound only on an exact
/// hit. Stop at the axis cap or an undecided comparison.
fn grid_axis(
    min: Real,
    max: Real,
    pitch: &Real,
    cap: usize,
) -> Result<Vec<Real>, NegotiatedRouterError> {
    let mut values = Vec::new();
    let mut value = min;
    loop {
        match value.predicate_cmp(&max) {
            Some(Ordering::Greater) => break,
            Some(Ordering::Less | Ordering::Equal) => values.push(value.clone()),
            None => return Err(NegotiatedRouterError::IndeterminatePredicate),
        }
        if values.len() > cap {
            return Err(NegotiatedRouterError::GridTooLarge);
        }
        value += pitch.clone();
    }
    Ok(values)
}

/// Rectangular envelope of a conflict or failed net before adding refinement padding.
#[derive(Clone)]
struct RefinementBounds {
    /// Componentwise minimum of the contributing positions.
    min: Point2,
    /// Componentwise maximum of the contributing positions.
    max: Point2,
}

/// Preserve existing regions, pad the last pass’s conflicts and failed terminal sets, then
/// merge overlapping proposals. A joint failure contributes both nets.
#[allow(clippy::too_many_arguments)]
fn synthesize_refinement_regions(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    report: &NegotiatedRouteReport,
    existing: &[NegotiatedGridRefinementRegion],
    board_min: &Point2,
    board_max: &Point2,
    coarse_xs: &[Real],
    coarse_ys: &[Real],
    policy: &NegotiatedAdaptiveRoutePolicy,
) -> Result<Vec<NegotiatedGridRefinementRegion>, NegotiatedRouterError> {
    let mut bounds = Vec::<RefinementBounds>::new();
    if let Some(state) = report.iteration_states.last() {
        for conflict in &state.conflicts {
            bounds.push(match &conflict.geometry {
                NegotiatedRouteConflictGeometry::Node { center, .. }
                | NegotiatedRouteConflictGeometry::Via { center, .. } => RefinementBounds {
                    min: center.clone(),
                    max: center.clone(),
                },
                NegotiatedRouteConflictGeometry::Segment { start, end, .. } => {
                    bounds_from_points([start, end])?
                }
                NegotiatedRouteConflictGeometry::DiagonalCell {
                    lower_left,
                    upper_right,
                    ..
                } => RefinementBounds {
                    min: lower_left.clone(),
                    max: upper_right.clone(),
                },
            });
        }
    }
    let mut failed_nets = BTreeSet::<NetId>::new();
    for failure in &report.failures {
        match failure {
            NegotiatedRouteFailure::OffGridTerminal { net, .. }
            | NegotiatedRouteFailure::NoPath { net, .. }
            | NegotiatedRouteFailure::ExpansionLimit { net, .. }
            | NegotiatedRouteFailure::Indeterminate { net, .. } => {
                failed_nets.insert(net.clone());
            }
            NegotiatedRouteFailure::DifferentialPairNoPath(pair)
            | NegotiatedRouteFailure::DifferentialPairExpansionLimit(pair)
            | NegotiatedRouteFailure::DifferentialPairIndeterminate(pair) => {
                if let Some(pair) = layout
                    .rules
                    .differential_pairs
                    .iter()
                    .find(|candidate| &candidate.id == pair)
                {
                    failed_nets.insert(pair.positive.clone());
                    failed_nets.insert(pair.negative.clone());
                }
            }
        }
    }
    for net in failed_nets {
        let points = handoff
            .problem
            .terminals
            .iter()
            .filter(|terminal| terminal.net == net)
            .map(|terminal| &terminal.center)
            .collect::<Vec<_>>();
        if !points.is_empty() {
            bounds.push(bounds_from_points(points)?);
        }
    }
    let mut regions = existing.to_vec();
    for bounds in bounds {
        if let Some(region) = refinement_region_from_bounds(
            &bounds,
            board_min,
            board_max,
            coarse_xs,
            coarse_ys,
            &policy.route_policy.grid_pitch,
            policy.refinement_padding_steps,
            policy.route_policy.maximum_expansions_per_connection,
        )? {
            regions.push(region);
        }
    }
    merge_refinement_regions(regions)
}

/// Enclose a nonempty sequence of conflict endpoints or terminal centers. Stored coordinates
/// still require strict comparisons to determine each extremum.
fn bounds_from_points<'a>(
    points: impl IntoIterator<Item = &'a Point2>,
) -> Result<RefinementBounds, NegotiatedRouterError> {
    let mut points = points.into_iter();
    let first = points
        .next()
        .expect("routing hotspot bounds always contain a point");
    points.try_fold(
        RefinementBounds {
            min: first.clone(),
            max: first.clone(),
        },
        |mut bounds, point| {
            bounds.min.x = exact_min(&bounds.min.x, &point.x)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            bounds.min.y = exact_min(&bounds.min.y, &point.y)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            bounds.max.x = exact_max(&bounds.max.x, &point.x)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            bounds.max.y = exact_max(&bounds.max.y, &point.y)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            Ok(bounds)
        },
    )
}

/// Clip padded bounds to the board, snap outward to fine pitch and include a coarse
/// coordinate on each axis. Omit collapsed or overshooting boxes. Propagate refused
/// decisions.
#[allow(clippy::too_many_arguments)]
fn refinement_region_from_bounds(
    bounds: &RefinementBounds,
    board_min: &Point2,
    board_max: &Point2,
    coarse_xs: &[Real],
    coarse_ys: &[Real],
    pitch: &Real,
    padding_steps: usize,
    cap: usize,
) -> Result<Option<NegotiatedGridRefinementRegion>, NegotiatedRouterError> {
    let padding = pitch.clone() * Real::from(padding_steps as u128);
    let raw_min_x = exact_max(&board_min.x, &(bounds.min.x.clone() - padding.clone()))
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let raw_max_x = exact_min(&board_max.x, &(bounds.max.x.clone() + padding.clone()))
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let raw_min_y = exact_max(&board_min.y, &(bounds.min.y.clone() - padding.clone()))
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let raw_max_y = exact_min(&board_max.y, &(bounds.max.y.clone() + padding))
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let mut min_x = snap_down_to_pitch(&raw_min_x, &board_min.x, pitch, cap)?;
    let mut max_x = snap_up_to_pitch(&raw_max_x, &board_min.x, pitch, cap)?;
    let mut min_y = snap_down_to_pitch(&raw_min_y, &board_min.y, pitch, cap)?;
    let mut max_y = snap_up_to_pitch(&raw_max_y, &board_min.y, pitch, cap)?;
    let max_x_in_bounds = max_x
        .predicate_le(&board_max.x)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let max_y_in_bounds = max_y
        .predicate_le(&board_max.y)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    if !max_x_in_bounds || !max_y_in_bounds {
        return Ok(None);
    }
    include_coarse_coordinate(&mut min_x, &mut max_x, coarse_xs)?;
    include_coarse_coordinate(&mut min_y, &mut max_y, coarse_ys)?;
    let x_ordered = min_x
        .predicate_lt(&max_x)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let y_ordered = min_y
        .predicate_lt(&max_y)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    if !x_ordered || !y_ordered {
        return Ok(None);
    }
    Ok(Some(NegotiatedGridRefinementRegion {
        min: Point2::new(min_x, min_y),
        max: Point2::new(max_x, max_y),
    }))
}

/// Snap a coordinate at or above the origin down to a pitch multiple. Subtract one pitch only
/// when the ceiling candidate strictly overshoots.
fn snap_down_to_pitch(
    value: &Real,
    base: &Real,
    pitch: &Real,
    cap: usize,
) -> Result<Real, NegotiatedRouterError> {
    let distance = value.clone() - base.clone();
    let units = span_units(&distance, pitch, cap)?;
    let mut candidate = base.clone() + pitch.clone() * Real::from(units as u128);
    if candidate
        .predicate_cmp(value)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        == Ordering::Greater
    {
        candidate -= pitch.clone();
    }
    Ok(candidate)
}

/// Snap a coordinate at or above the origin up to the next lattice position, preserving an
/// exact hit.
fn snap_up_to_pitch(
    value: &Real,
    base: &Real,
    pitch: &Real,
    cap: usize,
) -> Result<Real, NegotiatedRouterError> {
    let distance = value.clone() - base.clone();
    let units = span_units(&distance, pitch, cap)?;
    Ok(base.clone() + pitch.clone() * Real::from(units as u128))
}

/// Widen an isolated interval to include the closest coarse coordinate. Ties retain the first
/// candidate. Unknown distances block the proposal.
fn include_coarse_coordinate(
    min: &mut Real,
    max: &mut Real,
    coarse: &[Real],
) -> Result<(), NegotiatedRouterError> {
    if any_coordinate_in_bounds(coarse, min, max)? {
        return Ok(());
    }
    let first = coarse.first().ok_or(NegotiatedRouterError::InvalidPolicy)?;
    let mut nearest = (*first).clone();
    let mut nearest_distance = exact_min(
        &real_abs(&(nearest.clone() - min.clone())),
        &real_abs(&(nearest.clone() - max.clone())),
    )
    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    for candidate in &coarse[1..] {
        let distance = exact_min(
            &real_abs(&((*candidate).clone() - min.clone())),
            &real_abs(&((*candidate).clone() - max.clone())),
        )
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        if distance
            .predicate_cmp(&nearest_distance)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            == Ordering::Less
        {
            nearest = (*candidate).clone();
            nearest_distance = distance;
        }
    }
    *min = exact_min(min, &nearest).ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    *max = exact_max(max, &nearest).ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    Ok(())
}

/// Replace touching or overlapping boxes by their bounding rectangles until no earlier box
/// intersects the growing candidate. The result can add area between the inputs.
fn merge_refinement_regions(
    mut regions: Vec<NegotiatedGridRefinementRegion>,
) -> Result<Vec<NegotiatedGridRefinementRegion>, NegotiatedRouterError> {
    sort_refinement_regions(&mut regions)?;
    let mut merged = Vec::<NegotiatedGridRefinementRegion>::new();
    for mut candidate in regions {
        loop {
            let mut overlapping = None;
            for (index, region) in merged.iter().enumerate() {
                match refinement_regions_overlap(region, &candidate) {
                    Some(true) => {
                        overlapping = Some(index);
                        break;
                    }
                    Some(false) => {}
                    None => return Err(NegotiatedRouterError::IndeterminatePredicate),
                }
            }
            let Some(index) = overlapping else {
                break;
            };
            let region = merged.remove(index);
            candidate.min.x = exact_min(&candidate.min.x, &region.min.x)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            candidate.min.y = exact_min(&candidate.min.y, &region.min.y)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            candidate.max.x = exact_max(&candidate.max.x, &region.max.x)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            candidate.max.y = exact_max(&candidate.max.y, &region.max.y)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        }
        merged.push(candidate);
    }
    sort_refinement_regions(&mut merged)?;
    Ok(merged)
}

/// Order proposals by minimum X then minimum Y for deterministic merging. Reject the order if
/// either required comparison is undecided.
fn sort_refinement_regions(
    regions: &mut [NegotiatedGridRefinementRegion],
) -> Result<(), NegotiatedRouterError> {
    try_sort_by(regions, |first, second| {
        match first.min.x.predicate_cmp(&second.min.x)? {
            Ordering::Equal => first.min.y.predicate_cmp(&second.min.y),
            order => Some(order),
        }
    })
    .ok_or(NegotiatedRouterError::IndeterminatePredicate)
}

/// Check closed projections on both axes. Contact along an edge or at a corner counts as
/// overlap.
fn refinement_regions_overlap(
    first: &NegotiatedGridRefinementRegion,
    second: &NegotiatedGridRefinementRegion,
) -> Option<bool> {
    Some(
        first.min.x.predicate_le(&second.max.x)?
            && second.min.x.predicate_le(&first.max.x)?
            && first.min.y.predicate_le(&second.max.y)?
            && second.min.y.predicate_le(&first.max.y)?,
    )
}

/// Require the pitch sequence to reach the specified upper side exactly. A residual partial
/// interval is invalid.
fn refinement_grid_axis(
    min: Real,
    max: Real,
    pitch: &Real,
    cap: usize,
) -> Result<Vec<Real>, NegotiatedRouterError> {
    let values = grid_axis(min, max.clone(), pitch, cap)?;
    match values.last().and_then(|value| value.predicate_eq(&max)) {
        Some(true) => {}
        Some(false) => return Err(NegotiatedRouterError::InvalidPolicy),
        None => return Err(NegotiatedRouterError::IndeterminatePredicate),
    }
    Ok(values)
}

/// Check positive extent, containment in the exterior enclosure and at least one coarse
/// intersection in the closed box.
fn validate_refinement_region(
    region: &NegotiatedGridRefinementRegion,
    board_min: &Point2,
    board_max: &Point2,
    coarse_xs: &[Real],
    coarse_ys: &[Real],
) -> Result<(), NegotiatedRouterError> {
    let ordered = region
        .min
        .x
        .predicate_lt(&region.max.x)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        && region
            .min
            .y
            .predicate_lt(&region.max.y)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let in_bounds = coordinate_is_in_bounds(&region.min.x, &board_min.x, &board_max.x)?
        && coordinate_is_in_bounds(&region.max.x, &board_min.x, &board_max.x)?
        && coordinate_is_in_bounds(&region.min.y, &board_min.y, &board_max.y)?
        && coordinate_is_in_bounds(&region.max.y, &board_min.y, &board_max.y)?;
    let intersects_coarse_mesh = any_coordinate_in_bounds(coarse_xs, &region.min.x, &region.max.x)?
        && any_coordinate_in_bounds(coarse_ys, &region.min.y, &region.max.y)?;
    if !ordered || !in_bounds || !intersects_coarse_mesh {
        return Err(NegotiatedRouterError::InvalidPolicy);
    }
    Ok(())
}

/// Reject sub-pitch gaps between consecutive coordinates inside a refined interval, including
/// coordinates supplied by other regions.
fn validate_refined_axis_spacing(
    values: &[Real],
    min: &Real,
    max: &Real,
    pitch: &Real,
) -> Result<(), NegotiatedRouterError> {
    let mut local = Vec::new();
    for value in values {
        if coordinate_is_in_bounds(value, min, max)? {
            local.push(value);
        }
    }
    for pair in local.windows(2) {
        let spacing = pair[1].clone() - pair[0].clone();
        match spacing.predicate_lt(pitch) {
            Some(true) => return Err(NegotiatedRouterError::InvalidPolicy),
            Some(false) => {}
            None => return Err(NegotiatedRouterError::IndeterminatePredicate),
        }
    }
    Ok(())
}

/// Look for one coordinate in the closed interval, propagating a refused bound check before
/// the first hit.
fn any_coordinate_in_bounds(
    values: &[Real],
    min: &Real,
    max: &Real,
) -> Result<bool, NegotiatedRouterError> {
    for value in values {
        if coordinate_is_in_bounds(value, min, max)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Select a board coordinate when constructing or walking one grid axis.
#[derive(Clone, Copy)]
enum Axis {
    /// Abscissa, varying along a row.
    X,
    /// Ordinate, varying along a column.
    Y,
}

/// Retain the selected exact coordinate for feature insertion.
fn axis_coordinate(point: &Point2, axis: Axis) -> Real {
    match axis {
        Axis::X => point.x.clone(),
        Axis::Y => point.y.clone(),
    }
}

/// Gather terminal, placement and pad positions, contour and route endpoints, vias, and the
/// vertices of zones, keepouts and routing regions. Repeated coordinates are expected.
fn routing_feature_coordinates(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    axis: Axis,
) -> Vec<Real> {
    let mut values = handoff
        .problem
        .terminals
        .iter()
        .map(|terminal| axis_coordinate(&terminal.center, axis))
        .collect::<Vec<_>>();
    for placement in &layout.placements {
        values.push(axis_coordinate(&placement.position, axis));
        if let Some(pattern) = layout
            .land_patterns
            .iter()
            .find(|pattern| pattern.id == placement.land_pattern)
        {
            values.extend(
                pattern
                    .pads
                    .iter()
                    .map(|pad| axis_coordinate(&placement.transform_point(&pad.center), axis)),
            );
        }
    }
    for contour in std::iter::once(&layout.outline.exterior).chain(&layout.outline.cutouts) {
        for segment in contour.segments() {
            values.push(axis_coordinate(segment.start(), axis));
            values.push(axis_coordinate(segment.end(), axis));
        }
    }
    for route in &layout.routes {
        for segment in &route.segments {
            values.push(axis_coordinate(segment.start(), axis));
            values.push(axis_coordinate(segment.end(), axis));
        }
    }
    values.extend(
        layout
            .vias
            .iter()
            .map(|via| axis_coordinate(&via.center, axis)),
    );
    for boundary in layout
        .zones
        .iter()
        .map(|zone| &zone.boundary)
        .chain(layout.keepouts.iter().map(|keepout| &keepout.boundary))
        .chain(
            layout
                .rules
                .route_rule_regions
                .iter()
                .map(|region| &region.boundary),
        )
        .chain(
            layout
                .rules
                .route_constraint_regions
                .iter()
                .map(|region| &region.boundary),
        )
    {
        values.extend(boundary.iter().map(|point| axis_coordinate(point, axis)));
    }
    values
}

/// Bound intermediate batches of halo and refinement coordinates.
/// Only distinct coordinates consume the axis allowance, including when
/// a feature is repeated as a placement, terminal and pad center.
fn compact_axis_batch(values: &mut Vec<Real>, cap: usize) -> Result<(), NegotiatedRouterError> {
    if values.len() > cap.saturating_mul(4) {
        sort_dedup_coordinates(values)?;
        if values.len() > cap {
            return Err(NegotiatedRouterError::GridTooLarge);
        }
    }
    Ok(())
}

/// Augment the coarse sequence with both limits, in-range features and clipped fine-pitch
/// halos. Report the distinct additions after strict ordering.
fn adaptive_grid_axis(
    min: Real,
    max: Real,
    coarse_pitch: &Real,
    fine_pitch: &Real,
    features: &[Real],
    halo_steps: usize,
    cap: usize,
) -> Result<(Vec<Real>, usize), NegotiatedRouterError> {
    let mut values = grid_axis(min.clone(), max.clone(), coarse_pitch, cap)?;
    let base_len = values.len();
    values.push(min.clone());
    values.push(max.clone());
    for feature in features {
        if !coordinate_is_in_bounds(feature, &min, &max)? {
            continue;
        }
        values.push(feature.clone());
        compact_axis_batch(&mut values, cap)?;
        let mut offset = Real::zero();
        for _ in 0..halo_steps {
            offset += fine_pitch.clone();
            let before = feature.clone() - offset.clone();
            if coordinate_is_in_bounds(&before, &min, &max)? {
                values.push(before);
            }
            let after = feature.clone() + offset.clone();
            if coordinate_is_in_bounds(&after, &min, &max)? {
                values.push(after);
            }
            compact_axis_batch(&mut values, cap)?;
        }
    }
    sort_dedup_coordinates(&mut values)?;
    if values.len() > cap {
        return Err(NegotiatedRouterError::GridTooLarge);
    }
    let injected = values.len().saturating_sub(base_len);
    Ok((values, injected))
}

/// Extra coordinates for a translated pair in feature-aligned mode. This proposal precedes
/// full pair admission.
struct DifferentialPairGridGeometry {
    /// Signed displacement on the nominal pair path.
    translation: Point2,
    /// Expanded centers at both ends when neckdown is needed.
    endpoint_points: Vec<Point2>,
}

/// Propose translations for two-terminal matches at nominal or reduced spacing. Skip
/// unmatched geometries and retain undecided comparisons. The later pair preparation enforces
/// transition lengths and access.
fn differential_pair_grid_geometry(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    policy: &NegotiatedRoutePolicy,
) -> Result<Vec<DifferentialPairGridGeometry>, NegotiatedRouterError> {
    let mut geometries = Vec::new();
    for pair in &layout.rules.differential_pairs {
        let positive = handoff
            .problem
            .terminals
            .iter()
            .filter(|terminal| terminal.net == pair.positive)
            .collect::<Vec<_>>();
        let negative = handoff
            .problem
            .terminals
            .iter()
            .filter(|terminal| terminal.net == pair.negative)
            .collect::<Vec<_>>();
        if positive.len() != 2 || negative.len() != 2 {
            continue;
        }
        let direct = point_deltas_equal(
            &point_delta(&positive[0].center, &negative[0].center),
            &point_delta(&positive[1].center, &negative[1].center),
        )
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        let negative_index = if direct {
            0
        } else {
            match point_deltas_equal(
                &point_delta(&positive[0].center, &negative[1].center),
                &point_delta(&positive[1].center, &negative[0].center),
            ) {
                Some(true) => 1,
                Some(false) => continue,
                None => return Err(NegotiatedRouterError::IndeterminatePredicate),
            }
        };
        let negative_order = [negative_index, 1 - negative_index];
        let (positive_width, _) = maximum_net_rule(layout, handoff, &pair.positive, policy)?;
        let (negative_width, _) = maximum_net_rule(layout, handoff, &pair.negative, policy)?;
        let positive_half_width =
            (positive_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
        let negative_half_width =
            (negative_width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
        let nominal =
            positive_half_width.clone() + negative_half_width.clone() + pair.spacing.clone();
        let nominal_squared = nominal.clone() * nominal.clone();
        let start_squared =
            point_distance_squared(&positive[0].center, &negative[negative_order[0]].center);
        let end_squared =
            point_distance_squared(&positive[1].center, &negative[negative_order[1]].center);
        if start_squared
            .predicate_eq(&nominal_squared)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            && end_squared
                .predicate_eq(&nominal_squared)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        {
            let (x, y) = point_delta(&positive[0].center, &negative[negative_order[0]].center);
            geometries.push(DifferentialPairGridGeometry {
                translation: Point2::new(x, y),
                endpoint_points: Vec::new(),
            });
            continue;
        }
        let Some(neckdown) = &pair.neckdown else {
            continue;
        };
        let reduced = neckdown.trace_width.clone() + neckdown.spacing.clone();
        let reduced_squared = reduced.clone() * reduced.clone();
        let start_matches = start_squared
            .predicate_eq(&reduced_squared)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        let end_matches = end_squared
            .predicate_eq(&reduced_squared)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        if !start_matches || !end_matches {
            continue;
        }
        if !reduced
            .predicate_lt(&nominal)
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        {
            continue;
        }
        let transition = ((nominal.clone() - reduced) / Real::from(2))
            .map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
        let mut endpoint_points = Vec::with_capacity(4);
        let mut translation = None;
        for index in 0..2 {
            let (positive_point, negative_point, endpoint_translation) = expanded_pair_centers(
                &pair.id,
                &positive[index].center,
                &negative[negative_order[index]].center,
                &nominal,
                &transition,
            )?;
            if let Some(candidate) = translation.as_ref() {
                match points_equal(candidate, &endpoint_translation) {
                    Some(true) => {}
                    Some(false) => {
                        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                            pair.id.clone(),
                        ));
                    }
                    None => return Err(NegotiatedRouterError::IndeterminatePredicate),
                }
            }
            translation = Some(endpoint_translation);
            endpoint_points.push(positive_point);
            endpoint_points.push(negative_point);
        }
        if let Some(translation) = translation {
            geometries.push(DifferentialPairGridGeometry {
                translation,
                endpoint_points,
            });
        }
    }
    Ok(geometries)
}

/// Add one translated copy of the current axis, restricted to board bounds. Return the
/// distinct increase after sorting. This is one pass per pair.
fn close_axis_translation(
    values: &mut Vec<Real>,
    translation: &Real,
    min: &Real,
    max: &Real,
    cap: usize,
) -> Result<usize, NegotiatedRouterError> {
    let original_len = values.len();
    let translated = values
        .iter()
        .map(|value| value.clone() + translation.clone())
        .collect::<Vec<_>>();
    for value in translated {
        if coordinate_is_in_bounds(&value, min, max)? {
            values.push(value);
        }
    }
    sort_dedup_coordinates(values)?;
    if values.len() > cap {
        return Err(NegotiatedRouterError::GridTooLarge);
    }
    Ok(values.len().saturating_sub(original_len))
}

/// Check both inclusive limits using strict comparisons. An unresolved bound cannot establish
/// that a feature is outside.
fn coordinate_is_in_bounds(
    value: &Real,
    min: &Real,
    max: &Real,
) -> Result<bool, NegotiatedRouterError> {
    let after_min = value
        .predicate_cmp(min)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        != Ordering::Less;
    let before_max = value
        .predicate_cmp(max)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        != Ordering::Greater;
    Ok(after_min && before_max)
}

/// Sort by numerical value and coalesce certified equals, preserving the first
/// representation. Refuse the axis if sorting or comparison against the last
/// retained representative is undecided. Discard the working axis on error.
fn sort_dedup_coordinates(values: &mut Vec<Real>) -> Result<(), NegotiatedRouterError> {
    try_sort_by(values, Real::predicate_cmp)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    let mut keep = 1;
    for index in 1..values.len() {
        if values[index]
            .predicate_ne(&values[keep - 1])
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        {
            values.swap(keep, index);
            keep += 1;
        }
    }
    values.truncate(keep);
    Ok(())
}

/// Count whole pitch steps needed to cover a nonnegative span. The
/// search allowance bounds incremental additions only. Beyond it, certify
/// the ceiling of the quotient directly. A long edge can cross many pitch
/// intervals in a single expansion. A count outside u64 cannot be encoded.
fn span_units(span: &Real, pitch: &Real, cap: usize) -> Result<u64, NegotiatedRouterError> {
    let mut covered = Real::zero();
    let mut units = 0_u64;
    while covered
        .predicate_cmp(span)
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
        == Ordering::Less
    {
        if units as u128 >= cap as u128 {
            let count = (span / pitch)
                .and_then(|ratio| ratio.ceil_certified())
                .map_err(|_| NegotiatedRouterError::IndeterminatePredicate)?;
            return u64::try_from(count).map_err(|_| NegotiatedRouterError::GridTooLarge);
        }
        covered += pitch.clone();
        units += 1;
    }
    Ok(units)
}

/// Resolve the selected net’s terminal access nodes and extend its tree
/// one connection at a time. Each extension gets a fresh state allowance.
/// Preserve the pass count even when the tree cannot be completed.
fn route_net(
    router: &RouterContext<'_>,
    net: &NetId,
    occupancy: &BTreeMap<Resource, BTreeSet<NetId>>,
    expanded_total: &mut usize,
) -> Result<NetRoute, NegotiatedRouteFailure> {
    let terminals = router
        .handoff
        .problem
        .terminals
        .iter()
        .filter(|terminal| &terminal.net == net)
        .collect::<Vec<_>>();
    let mut terminal_nodes = Vec::new();
    for (index, terminal) in terminals.iter().enumerate() {
        terminal_nodes.push(
            match router
                .grid
                .terminal_nodes(&terminal.center, &terminal.layers)
            {
                Some(Some(nodes)) => nodes,
                Some(None) => {
                    return Err(NegotiatedRouteFailure::OffGridTerminal {
                        net: net.clone(),
                        terminal: index,
                    });
                }
                None => {
                    return Err(NegotiatedRouteFailure::Indeterminate {
                        net: net.clone(),
                        terminal: index,
                    });
                }
            },
        );
    }
    let via_style = resolved_via_style(router.layout, net, router.policy);
    let via_half_land = via_style
        .half_land()
        .expect("validated via style has a positive land");
    let mut route = NetRoute::default();
    let mut tree = terminal_nodes[0].iter().copied().collect::<BTreeSet<_>>();
    for (terminal_index, targets) in terminal_nodes.iter().enumerate().skip(1) {
        let search = SearchContext {
            router,
            net,
            terminal_index,
            occupancy,
            via_half_land: &via_half_land,
            via_style: &via_style,
            paired_net: None,
        };
        let path = search.search_connection(&tree, targets, expanded_total)?;
        for pair in path.windows(2) {
            route.resources.extend(
                transition_resources(router.grid, pair[0], pair[1]).ok_or_else(|| {
                    NegotiatedRouteFailure::Indeterminate {
                        net: net.clone(),
                        terminal: terminal_index,
                    }
                })?,
            );
        }
        for node in &path {
            route.resources.insert(Resource::Node(*node));
            tree.insert(*node);
        }
        if path.is_empty() {
            return Err(NegotiatedRouteFailure::NoPath {
                net: net.clone(),
                terminal: terminal_index,
            });
        }
        route.paths.push(path);
    }
    Ok(route)
}

/// Search translated node pairs together, checking both escapes and
/// obstacles before accepting a shared path. Charge one expansion per
/// admitted pair and return neither route on failure.
fn route_differential_pair(
    router: &RouterContext<'_>,
    problem: &PreparedDifferentialPair,
    occupancy: &BTreeMap<Resource, BTreeSet<NetId>>,
    expanded_total: &mut usize,
) -> Result<(NetRoute, NetRoute), NegotiatedRouteFailure> {
    let positive_search = SearchContext {
        router,
        net: &problem.pair.positive,
        terminal_index: 1,
        via_half_land: &problem.positive_via_half_land,
        via_style: &problem.positive_via_style,
        paired_net: Some(&problem.pair.negative),
        occupancy,
    };
    let negative_search = SearchContext {
        router,
        net: &problem.pair.negative,
        terminal_index: 1,
        via_half_land: &problem.negative_via_half_land,
        via_style: &problem.negative_via_style,
        paired_net: Some(&problem.pair.positive),
        occupancy,
    };
    let target_set = problem.targets.iter().copied().collect::<BTreeSet<_>>();
    let mut queue = BinaryHeap::<Reverse<(u64, u64, PairSearchState)>>::new();
    let mut distance = BTreeMap::<PairSearchState, u64>::new();
    let mut previous = BTreeMap::<PairSearchState, PairSearchState>::new();
    for source in &problem.sources {
        let escape = problem
            .source_escapes
            .get(source)
            .expect("prepared pair sources have escape geometry");
        match differential_pair_escape_is_legal(
            &positive_search,
            &negative_search,
            escape,
            problem
                .neckdown_transition_length
                .as_ref()
                .and(problem.pair.neckdown.as_ref())
                .map(|neckdown| &neckdown.trace_width),
        ) {
            Some(true) => {}
            Some(false) => continue,
            None => {
                return Err(NegotiatedRouteFailure::DifferentialPairIndeterminate(
                    problem.pair.id.clone(),
                ));
            }
        }
        let state = PairSearchState {
            nodes: *source,
            direction: None,
        };
        distance.insert(state, 0);
        let estimate = pair_heuristic(*source, &problem.targets, router.grid, router.policy)
            .ok_or_else(|| {
                NegotiatedRouteFailure::DifferentialPairIndeterminate(problem.pair.id.clone())
            })?;
        queue.push(Reverse((estimate, 0, state)));
    }
    let mut expanded = 0;
    while let Some(Reverse((_, cost, state))) = queue.pop() {
        if distance.get(&state).copied() != Some(cost) {
            continue;
        }
        if expanded >= router.policy.maximum_expansions_per_connection {
            return Err(NegotiatedRouteFailure::DifferentialPairExpansionLimit(
                problem.pair.id.clone(),
            ));
        }
        expanded += 1;
        *expanded_total = expanded_total.saturating_add(1);
        if target_set.contains(&state.nodes) {
            let target_escape = problem
                .target_escapes
                .get(&state.nodes)
                .expect("prepared pair targets have escape geometry");
            match differential_pair_escape_is_legal(
                &positive_search,
                &negative_search,
                target_escape,
                problem
                    .neckdown_transition_length
                    .as_ref()
                    .and(problem.pair.neckdown.as_ref())
                    .map(|neckdown| &neckdown.trace_width),
            ) {
                Some(true) => {}
                Some(false) => continue,
                None => {
                    return Err(NegotiatedRouteFailure::DifferentialPairIndeterminate(
                        problem.pair.id.clone(),
                    ));
                }
            }
            let mut path = vec![state.nodes];
            let mut cursor = state;
            while let Some(parent) = previous.get(&cursor).copied() {
                path.push(parent.nodes);
                cursor = parent;
            }
            path.reverse();
            path.dedup();
            let source_escape = problem
                .source_escapes
                .get(&path[0])
                .expect("accepted pair path starts at a prepared source");
            let mut positive = source_escape.positive.clone();
            positive.extend(path.iter().skip(1).map(|nodes| nodes.positive));
            positive.extend(target_escape.positive.iter().skip(1).copied());
            positive.dedup();
            let mut negative = source_escape.negative.clone();
            negative.extend(path.iter().skip(1).map(|nodes| nodes.negative));
            negative.extend(target_escape.negative.iter().skip(1).copied());
            negative.dedup();
            let mut positive_route =
                net_route_from_path(router.grid, positive).ok_or_else(|| {
                    NegotiatedRouteFailure::DifferentialPairIndeterminate(problem.pair.id.clone())
                })?;
            let mut negative_route =
                net_route_from_path(router.grid, negative).ok_or_else(|| {
                    NegotiatedRouteFailure::DifferentialPairIndeterminate(problem.pair.id.clone())
                })?;
            if problem.neckdown_transition_length.is_some() {
                let width = &problem
                    .pair
                    .neckdown
                    .as_ref()
                    .expect("used neckdown retains its policy")
                    .trace_width;
                retain_escape_width(
                    &mut positive_route,
                    [&source_escape.positive, &target_escape.positive],
                    width,
                );
                retain_escape_width(
                    &mut negative_route,
                    [&source_escape.negative, &target_escape.negative],
                    width,
                );
            }
            return Ok((positive_route, negative_route));
        }
        let neighbors = pair_neighbors(
            router.grid,
            state.nodes,
            &problem.translation,
            router.policy.planar_topology,
        )
        .ok_or_else(|| {
            NegotiatedRouteFailure::DifferentialPairIndeterminate(problem.pair.id.clone())
        })?;
        for (next, direction) in neighbors {
            let Some(positive_legal) =
                positive_search.edge_is_legal(state.nodes.positive, next.positive, direction)
            else {
                return Err(NegotiatedRouteFailure::DifferentialPairIndeterminate(
                    problem.pair.id.clone(),
                ));
            };
            let Some(negative_legal) =
                negative_search.edge_is_legal(state.nodes.negative, next.negative, direction)
            else {
                return Err(NegotiatedRouteFailure::DifferentialPairIndeterminate(
                    problem.pair.id.clone(),
                ));
            };
            if !positive_legal || !negative_legal {
                continue;
            }
            let mut step = if direction == Direction::Via {
                router.policy.via_penalty.saturating_mul(2)
            } else {
                router
                    .grid
                    .euclidean_units(state.nodes.positive, next.positive, router.policy)
                    .and_then(|positive| {
                        router
                            .grid
                            .euclidean_units(state.nodes.negative, next.negative, router.policy)
                            .map(|negative| positive.saturating_add(negative))
                    })
                    .ok_or_else(|| {
                        NegotiatedRouteFailure::DifferentialPairIndeterminate(
                            problem.pair.id.clone(),
                        )
                    })?
            };
            if state.direction.is_some_and(|old| old != direction)
                && direction != Direction::Via
                && state.direction != Some(Direction::Via)
            {
                step = step.saturating_add(router.policy.bend_penalty);
            }
            step = step
                .saturating_add(
                    transition_congestion(
                        router,
                        occupancy,
                        &problem.pair.positive,
                        state.nodes.positive,
                        next.positive,
                    )
                    .ok_or_else(|| {
                        NegotiatedRouteFailure::DifferentialPairIndeterminate(
                            problem.pair.id.clone(),
                        )
                    })?,
                )
                .saturating_add(
                    transition_congestion(
                        router,
                        occupancy,
                        &problem.pair.negative,
                        state.nodes.negative,
                        next.negative,
                    )
                    .ok_or_else(|| {
                        NegotiatedRouteFailure::DifferentialPairIndeterminate(
                            problem.pair.id.clone(),
                        )
                    })?,
                );
            let next_state = PairSearchState {
                nodes: next,
                direction: Some(direction),
            };
            let next_cost = cost.saturating_add(step);
            if distance
                .get(&next_state)
                .is_none_or(|known| next_cost < *known)
            {
                distance.insert(next_state, next_cost);
                previous.insert(next_state, state);
                let estimate = pair_heuristic(next, &problem.targets, router.grid, router.policy)
                    .ok_or_else(|| {
                    NegotiatedRouteFailure::DifferentialPairIndeterminate(problem.pair.id.clone())
                })?;
                queue.push(Reverse((
                    next_cost.saturating_add(estimate),
                    next_cost,
                    next_state,
                )));
            }
        }
    }
    Err(NegotiatedRouteFailure::DifferentialPairNoPath(
        problem.pair.id.clone(),
    ))
}

/// Check every escape edge for both members at its optional reduced width. A single blocked
/// edge rules out this endpoint and uncertainty stops the pair search.
fn differential_pair_escape_is_legal(
    positive_search: &SearchContext<'_>,
    negative_search: &SearchContext<'_>,
    escape: &DifferentialPairEscape,
    width: Option<&Real>,
) -> Option<bool> {
    for (search, path) in [
        (positive_search, &escape.positive),
        (negative_search, &escape.negative),
    ] {
        for edge in path.windows(2) {
            let direction = direction_between(search.router.grid, edge[0], edge[1])?;
            if !search.edge_is_legal_with_width(edge[0], edge[1], direction, width)? {
                return Some(false);
            }
        }
    }
    Some(true)
}

/// Attach the reduced trace width to each escape resource so emission can split it from the
/// nominal path.
fn retain_escape_width<'a>(
    route: &mut NetRoute,
    paths: impl IntoIterator<Item = &'a Vec<Node>>,
    width: &Real,
) {
    for path in paths {
        for edge in path.windows(2) {
            route
                .width_overrides
                .insert(resource(edge[0], edge[1]), width.clone());
        }
    }
}

/// Convert a member’s ordered path to occupancy keys including the nodes and all diagonal
/// crossing resources. Decline undecided transitions.
fn net_route_from_path(grid: &Grid, path: Vec<Node>) -> Option<NetRoute> {
    let mut resources = path
        .iter()
        .copied()
        .map(Resource::Node)
        .collect::<BTreeSet<_>>();
    for pair in path.windows(2) {
        resources.extend(transition_resources(grid, pair[0], pair[1])?);
    }
    Some(NetRoute {
        paths: vec![path],
        resources,
        width_overrides: BTreeMap::new(),
    })
}

/// Compare measured planar lengths against the optional skew limit, require equal counts of
/// distinct via resources and retain the prepared escape dimensions and edge counts.
fn differential_pair_evidence(
    problem: &PreparedDifferentialPair,
    routes: &BTreeMap<NetId, NetRoute>,
    grid: &Grid,
) -> Result<NegotiatedDifferentialPairEvidence, NegotiatedRouterError> {
    let positive = routes.get(&problem.pair.positive).ok_or_else(|| {
        NegotiatedRouterError::UnsupportedDifferentialPair(problem.pair.id.clone())
    })?;
    let negative = routes.get(&problem.pair.negative).ok_or_else(|| {
        NegotiatedRouterError::UnsupportedDifferentialPair(problem.pair.id.clone())
    })?;
    let positive_length = net_route_planar_length(positive, grid)?;
    let negative_length = net_route_planar_length(negative, grid)?;
    let skew = real_abs(&(positive_length.clone() - negative_length.clone()));
    if let Some(maximum) = &problem.pair.max_skew {
        match skew.predicate_le(maximum) {
            Some(true) => {}
            Some(false) => {
                return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
                    problem.pair.id.clone(),
                ));
            }
            None => return Err(NegotiatedRouterError::IndeterminatePredicate),
        }
    }
    let positive_vias = positive
        .resources
        .iter()
        .filter(|resource| matches!(resource, Resource::Via(_, _)))
        .count();
    let negative_vias = negative
        .resources
        .iter()
        .filter(|resource| matches!(resource, Resource::Via(_, _)))
        .count();
    if positive_vias != negative_vias {
        return Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            problem.pair.id.clone(),
        ));
    }
    Ok(NegotiatedDifferentialPairEvidence {
        pair: problem.pair.id.clone(),
        center_spacing: problem.positive_half_width.clone()
            + problem.negative_half_width.clone()
            + problem.pair.spacing.clone(),
        positive_length,
        negative_length,
        skew,
        paired_vias: positive_vias,
        neckdown: problem.neckdown_transition_length.as_ref().map(|length| {
            let source = problem
                .source_escapes
                .values()
                .next()
                .expect("prepared pair has source escape geometry");
            let target = problem
                .target_escapes
                .values()
                .next()
                .expect("prepared pair has target escape geometry");
            NegotiatedDifferentialPairNeckdownEvidence {
                trace_width: problem
                    .pair
                    .neckdown
                    .as_ref()
                    .expect("used neckdown retains its policy")
                    .trace_width
                    .clone(),
                spacing: problem
                    .pair
                    .neckdown
                    .as_ref()
                    .expect("used neckdown retains its policy")
                    .spacing
                    .clone(),
                transition_length: length.clone(),
                source_planar_edges: source
                    .positive
                    .len()
                    .saturating_sub(1)
                    .saturating_add(source.negative.len().saturating_sub(1)),
                target_planar_edges: target
                    .positive
                    .len()
                    .saturating_sub(1)
                    .saturating_add(target.negative.len().saturating_sub(1)),
            }
        }),
    })
}

/// Sum all same-layer segments, including neckdown escapes. A layer
/// transition contributes no planar length. Withhold pair evidence if
/// a norm remains undecided, even when the other member is measurable.
fn net_route_planar_length(route: &NetRoute, grid: &Grid) -> Result<Real, NegotiatedRouterError> {
    route
        .paths
        .iter()
        .flat_map(|path| path.windows(2))
        .filter(|pair| pair[0].layer == pair[1].layer)
        .try_fold(Real::zero(), |length, pair| {
            let start = grid.point(pair[0]);
            let end = grid.point(pair[1]);
            let dx = end.x - start.x;
            let dy = end.y - start.y;
            let step = crate::routing::displacement_length(dx, dy)
                .map_err(|_| NegotiatedRouterError::IndeterminatePredicate)?;
            Ok(length + step)
        })
}

/// Report accepted transitions touching each authored route region in declaration order.
fn route_constraint_evidence(
    layout: &PcbLayout,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
) -> Result<Vec<NegotiatedRouteConstraintEvidence>, NegotiatedRouterError> {
    layout
        .rules
        .route_constraint_regions
        .iter()
        .map(|region| route_region_use(region, grid, routes))
        .collect()
}

/// Count matching edges and vias per rule region. A supplied width floor counts every
/// matching planar edge even when the base width already meets it. Clearance also counts
/// vias.
fn route_rule_region_evidence(
    layout: &PcbLayout,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
) -> Result<Vec<NegotiatedRouteRuleRegionEvidence>, NegotiatedRouterError> {
    layout
        .rules
        .route_rule_regions
        .iter()
        .map(|region| {
            let mut planar = 0_usize;
            let mut vias = 0_usize;
            for (net, route) in routes {
                if !constraint_selects_net(&region.nets, net) {
                    continue;
                }
                for pair in route.paths.iter().flat_map(|path| path.windows(2)) {
                    if !edge_touches_region(
                        &grid.point(pair[0]),
                        &grid.point(pair[1]),
                        &region.boundary,
                    )
                    .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
                    {
                        continue;
                    }
                    if pair[0].layer == pair[1].layer {
                        planar = planar.saturating_add(1);
                    } else {
                        vias = vias.saturating_add(1);
                    }
                }
            }
            Ok(NegotiatedRouteRuleRegionEvidence {
                region: region.id.clone(),
                constrained_planar_edges: planar,
                constrained_vias: vias,
                width_override_edges: region.min_trace_width.as_ref().map_or(0, |_| planar),
                clearance_override_edges: region
                    .min_clearance
                    .as_ref()
                    .map_or(0, |_| planar.saturating_add(vias)),
            })
        })
        .collect()
}

/// Count planar and interlayer transitions touching this polygon on selected nets, including
/// boundary contact.
fn route_region_use(
    region: &RouteConstraintRegion,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
) -> Result<NegotiatedRouteConstraintEvidence, NegotiatedRouterError> {
    let mut planar = 0_usize;
    let mut vias = 0_usize;
    for (net, route) in routes {
        if !constraint_selects_net(&region.nets, net) {
            continue;
        }
        for pair in route.paths.iter().flat_map(|path| path.windows(2)) {
            if edge_touches_region(&grid.point(pair[0]), &grid.point(pair[1]), &region.boundary)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?
            {
                if pair[0].layer == pair[1].layer {
                    planar = planar.saturating_add(1);
                } else {
                    vias = vias.saturating_add(1);
                }
            }
        }
    }
    Ok(NegotiatedRouteConstraintEvidence {
        region: region.id.clone(),
        constrained_planar_edges: planar,
        constrained_vias: vias,
    })
}

/// Produce one usage record per authored escape policy, including unused policies.
fn escape_policy_evidence(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
) -> Result<Vec<NegotiatedEscapePolicyEvidence>, NegotiatedRouterError> {
    layout
        .rules
        .escape_policies
        .iter()
        .map(|policy| escape_policy_use(policy, handoff, grid, routes))
        .collect()
}

/// Count an edge once when it meets at least one selected terminal’s closed Manhattan
/// neighborhood. Separate planar and via totals.
fn escape_policy_use(
    policy: &EscapePolicy,
    handoff: &RoutingProblemReport,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
) -> Result<NegotiatedEscapePolicyEvidence, NegotiatedRouterError> {
    let mut planar = 0_usize;
    let mut vias = 0_usize;
    for (net, route) in routes {
        if !constraint_selects_net(&policy.nets, net) {
            continue;
        }
        let terminals = handoff
            .problem
            .terminals
            .iter()
            .filter(|terminal| {
                &terminal.net == net && policy.instances.contains(&terminal.instance)
            })
            .collect::<Vec<_>>();
        for pair in route.paths.iter().flat_map(|path| path.windows(2)) {
            let start = grid.point(pair[0]);
            let end = grid.point(pair[1]);
            let applies = terminals.iter().try_fold(false, |applies, terminal| {
                let inside = segment_touches_manhattan_ball(
                    &terminal.center,
                    &start,
                    &end,
                    &policy.max_distance,
                )
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
                Ok::<_, NegotiatedRouterError>(applies || inside)
            })?;
            if applies {
                if pair[0].layer == pair[1].layer {
                    planar = planar.saturating_add(1);
                } else {
                    vias = vias.saturating_add(1);
                }
            }
        }
    }
    Ok(NegotiatedEscapePolicyEvidence {
        policy: policy.id.clone(),
        constrained_planar_edges: planar,
        constrained_vias: vias,
    })
}

/// Same-layer segment retained for pairwise clearance checking after provisional routing.
struct RoutedPlanarEdge {
    /// Logical owner used to distinguish interfering nets.
    net: NetId,
    /// Start node of the claimed edge.
    first: Node,
    /// End node of the claimed edge.
    second: Node,
    /// Board coordinates of the start.
    start: Point2,
    /// Board coordinates of the end.
    end: Point2,
    /// Physical copper layer shared by both endpoints.
    layer: TraceLayer,
    /// Effective radius after applying any escape override.
    half_width: Real,
    /// Regional or base separation required by this owner.
    clearance: Real,
}

/// Compare provisional planar segments on the same layer across unrelated nets. Charge both
/// edge resources to both nets on a strict spacing violation. This pass skips vias and
/// members of a retained pair.
fn account_inter_route_clearance(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    grid: &Grid,
    policy: &NegotiatedRoutePolicy,
    routes: &BTreeMap<NetId, NetRoute>,
    occupancy: &mut BTreeMap<Resource, BTreeSet<NetId>>,
) -> Result<(), NegotiatedRouterError> {
    let mut edges = Vec::<RoutedPlanarEdge>::new();
    for (net, route) in routes {
        for pair in route.paths.iter().flat_map(|path| path.windows(2)) {
            if pair[0].layer != pair[1].layer {
                continue;
            }
            let start = grid.point(pair[0]);
            let end = grid.point(pair[1]);
            let (rule_width, clearance) = edge_net_rule(layout, handoff, net, policy, &start, &end)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            let width = route
                .width_overrides
                .get(&resource(pair[0], pair[1]))
                .cloned()
                .unwrap_or(rule_width);
            let half_width =
                (width / Real::from(2)).map_err(|_| NegotiatedRouterError::InvalidPolicy)?;
            edges.push(RoutedPlanarEdge {
                net: net.clone(),
                first: pair[0],
                second: pair[1],
                start,
                end,
                layer: grid.layers[pair[0].layer],
                half_width,
                clearance,
            });
        }
    }
    for first_index in 0..edges.len() {
        for second_index in first_index + 1..edges.len() {
            let first = &edges[first_index];
            let second = &edges[second_index];
            if first.net == second.net
                || first.layer != second.layer
                || retained_differential_pair(layout, &first.net, &second.net)
            {
                continue;
            }
            let clearance = exact_max(&first.clearance, &second.clearance)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            let required = first.half_width.clone() + second.half_width.clone() + clearance;
            let distance_squared = segment_segment_distance_squared(
                &first.start,
                &first.end,
                &second.start,
                &second.end,
            )
            .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
            match distance_squared.predicate_lt(&(required.clone() * required)) {
                Some(true) => {}
                Some(false) => continue,
                None => return Err(NegotiatedRouterError::IndeterminatePredicate),
            }
            for edge in [first, second] {
                let users = occupancy
                    .entry(resource(edge.first, edge.second))
                    .or_default();
                users.insert(first.net.clone());
                users.insert(second.net.clone());
            }
        }
    }
    Ok(())
}

/// Recognize either ordering of two nets belonging to one authored differential pair.
fn retained_differential_pair(layout: &PcbLayout, first: &NetId, second: &NetId) -> bool {
    layout.rules.differential_pairs.iter().any(|pair| {
        (&pair.positive == first && &pair.negative == second)
            || (&pair.positive == second && &pair.negative == first)
    })
}

/// Sum other owners’ present penalties and historical costs for transition resources and the
/// arrival node. Saturate each addition and reject unknown diagonal occupancy.
fn transition_congestion(
    router: &RouterContext<'_>,
    occupancy: &BTreeMap<Resource, BTreeSet<NetId>>,
    net: &NetId,
    first: Node,
    second: Node,
) -> Option<u64> {
    Some(
        transition_resources(router.grid, first, second)?
            .into_iter()
            .chain([Resource::Node(second)])
            .fold(0_u64, |cost, resource| {
                let present = occupancy.get(&resource).map_or(0, |users| {
                    users.iter().filter(|user| *user != net).count() as u64
                });
                cost.saturating_add(
                    present.saturating_mul(router.policy.present_congestion_penalty),
                )
                .saturating_add(router.history.get(&resource).copied().unwrap_or_default())
            }),
    )
}

impl SearchContext<'_> {
    /// Grow a path from any tree node to a terminal access node. Discard
    /// superseded costs before charging the connection. The last admitted
    /// state can still reach the target and return the reconstructed path.
    fn search_connection(
        &self,
        sources: &BTreeSet<Node>,
        targets: &[Node],
        expanded_total: &mut usize,
    ) -> Result<Vec<Node>, NegotiatedRouteFailure> {
        let target_set = targets.iter().copied().collect::<BTreeSet<_>>();
        let mut queue = BinaryHeap::<Reverse<(u64, u64, SearchState)>>::new();
        let mut distance = BTreeMap::<SearchState, u64>::new();
        let mut previous = BTreeMap::<SearchState, SearchState>::new();
        for source in sources {
            let state = SearchState {
                node: *source,
                direction: None,
            };
            distance.insert(state, 0);
            let estimate = heuristic(*source, targets, self.router.grid, self.router.policy)
                .ok_or_else(|| NegotiatedRouteFailure::Indeterminate {
                    net: self.net.clone(),
                    terminal: self.terminal_index,
                })?;
            queue.push(Reverse((estimate, 0, state)));
        }
        let mut expanded = 0;
        while let Some(Reverse((_, cost, state))) = queue.pop() {
            if distance.get(&state).copied() != Some(cost) {
                continue;
            }
            if expanded >= self.router.policy.maximum_expansions_per_connection {
                return Err(NegotiatedRouteFailure::ExpansionLimit {
                    net: self.net.clone(),
                    terminal: self.terminal_index,
                });
            }
            expanded += 1;
            *expanded_total = expanded_total.saturating_add(1);
            if target_set.contains(&state.node) {
                let mut path = vec![state.node];
                let mut cursor = state;
                while let Some(parent) = previous.get(&cursor).copied() {
                    path.push(parent.node);
                    cursor = parent;
                }
                path.reverse();
                path.dedup();
                return Ok(path);
            }
            let neighbors = neighbors(
                self.router.grid,
                state.node,
                self.router.policy.planar_topology,
            )
            .ok_or_else(|| NegotiatedRouteFailure::Indeterminate {
                net: self.net.clone(),
                terminal: self.terminal_index,
            })?;
            for (next, direction) in neighbors {
                let Some(legal) = self.edge_is_legal(state.node, next, direction) else {
                    return Err(NegotiatedRouteFailure::Indeterminate {
                        net: self.net.clone(),
                        terminal: self.terminal_index,
                    });
                };
                if !legal {
                    continue;
                }
                let mut step = if direction == Direction::Via {
                    self.router.policy.via_penalty
                } else {
                    self.router
                        .grid
                        .euclidean_units(state.node, next, self.router.policy)
                        .ok_or_else(|| NegotiatedRouteFailure::Indeterminate {
                            net: self.net.clone(),
                            terminal: self.terminal_index,
                        })?
                };
                if state.direction.is_some_and(|old| old != direction)
                    && direction != Direction::Via
                    && state.direction != Some(Direction::Via)
                {
                    step = step.saturating_add(self.router.policy.bend_penalty);
                }
                step = step.saturating_add(
                    transition_congestion(self.router, self.occupancy, self.net, state.node, next)
                        .ok_or_else(|| NegotiatedRouteFailure::Indeterminate {
                            net: self.net.clone(),
                            terminal: self.terminal_index,
                        })?,
                );
                let next_state = SearchState {
                    node: next,
                    direction: Some(direction),
                };
                let next_cost = cost.saturating_add(step);
                if distance
                    .get(&next_state)
                    .is_none_or(|known| next_cost < *known)
                {
                    distance.insert(next_state, next_cost);
                    previous.insert(next_state, state);
                    let estimate = heuristic(next, targets, self.router.grid, self.router.policy)
                        .ok_or_else(|| NegotiatedRouteFailure::Indeterminate {
                        net: self.net.clone(),
                        terminal: self.terminal_index,
                    })?;
                    queue.push(Reverse((
                        next_cost.saturating_add(estimate),
                        next_cost,
                        next_state,
                    )));
                }
            }
        }
        Err(NegotiatedRouteFailure::NoPath {
            net: self.net.clone(),
            terminal: self.terminal_index,
        })
    }

    /// Apply the normal regional width and via rules to a candidate move.
    fn edge_is_legal(&self, first: Node, second: Node, direction: Direction) -> Option<bool> {
        self.edge_is_legal_with_width(first, second, direction, None)
    }

    /// Apply regional rules and an optional escape width, then test authored constraints,
    /// board material, keepouts and fixed copper. A via must also use an allowed span.
    /// Missing evidence leaves the move undecided.
    fn edge_is_legal_with_width(
        &self,
        first: Node,
        second: Node,
        direction: Direction,
        width_override: Option<&Real>,
    ) -> Option<bool> {
        let start = self.router.grid.point(first);
        let end = self.router.grid.point(second);
        let (mut width, clearance) = edge_net_rule(
            self.router.layout,
            self.router.handoff,
            self.net,
            self.router.policy,
            &start,
            &end,
        )?;
        if let Some(width_override) = width_override {
            width.clone_from(width_override);
        }
        let trace_half_width = (width / Real::from(2)).ok()?;
        if !authored_constraints_allow_edge(
            self.router.layout,
            &self.router.handoff.problem.terminals,
            self.router.grid,
            self.net,
            first,
            second,
            direction,
        )? {
            return Some(false);
        }
        if direction == Direction::Via {
            let expanded = self.via_half_land.clone() + clearance.clone();
            let first_layer = self.router.grid.layers[first.layer];
            let second_layer = self.router.grid.layers[second.layer];
            if !via_is_legal(
                self.router.layout,
                &self.router.grid.boundary,
                &start,
                &expanded,
                [first_layer, second_layer],
            )? {
                return Some(false);
            }
            if !self.via_style.allows(first_layer, second_layer) {
                return Some(false);
            }
            return point_clear_of_fixed(
                &start,
                ClearanceSubject {
                    physical_radius: self.via_half_land,
                    clearance: &clearance,
                    net: self.net,
                    paired_net: self.paired_net,
                },
                &[first_layer, second_layer],
                self.router.fixed,
            );
        }
        let layer = self.router.grid.layers[first.layer];
        let expanded = trace_half_width.clone() + clearance.clone();
        if !segment_is_legal(
            self.router.layout,
            &self.router.grid.boundary,
            &start,
            &end,
            &expanded,
            layer,
        )? {
            return Some(false);
        }
        segment_clear_of_fixed(
            &start,
            &end,
            ClearanceSubject {
                physical_radius: &trace_half_width,
                clearance: &clearance,
                net: self.net,
                paired_net: self.paired_net,
            },
            layer,
            self.router.fixed,
        )
    }
}

/// Require every touched route region and applicable terminal escape policy to admit the
/// transition. Use closed Manhattan neighborhoods for escape distance.
fn authored_constraints_allow_edge(
    layout: &PcbLayout,
    terminals: &[RoutingTerminal],
    grid: &Grid,
    net: &NetId,
    first: Node,
    second: Node,
    direction: Direction,
) -> Option<bool> {
    let start = grid.point(first);
    let end = grid.point(second);
    for region in &layout.rules.route_constraint_regions {
        if !constraint_selects_net(&region.nets, net)
            || !edge_touches_region(&start, &end, &region.boundary)?
        {
            continue;
        }
        if !constraint_allows_transition(
            &region.allowed_layers,
            &region.allowed_directions,
            region.allow_vias,
            grid,
            first,
            second,
            direction,
        ) {
            return Some(false);
        }
    }
    for policy in &layout.rules.escape_policies {
        if !constraint_selects_net(&policy.nets, net) {
            continue;
        }
        let applies = terminals
            .iter()
            .filter(|terminal| {
                &terminal.net == net && policy.instances.contains(&terminal.instance)
            })
            .try_fold(false, |applies, terminal| {
                Some(
                    applies
                        || segment_touches_manhattan_ball(
                            &terminal.center,
                            &start,
                            &end,
                            &policy.max_distance,
                        )?,
                )
            })?;
        if applies
            && !constraint_allows_transition(
                &policy.allowed_layers,
                &policy.allowed_directions,
                policy.allow_vias,
                grid,
                first,
                second,
                direction,
            )
        {
            return Some(false);
        }
    }
    Some(true)
}

/// An empty filter selects every net. Otherwise require explicit membership.
pub(crate) fn constraint_selects_net(selected: &[NetId], net: &NetId) -> bool {
    selected.is_empty() || selected.contains(net)
}

/// Require both conductor layers and via permission for an interlayer step. A planar step
/// needs its layer and orientation class.
fn constraint_allows_transition(
    layers: &[TraceLayer],
    directions: &[RouteDirection],
    allow_vias: bool,
    grid: &Grid,
    first: Node,
    second: Node,
    direction: Direction,
) -> bool {
    if direction == Direction::Via {
        allow_vias
            && layers.contains(&grid.layers[first.layer])
            && layers.contains(&grid.layers[second.layer])
    } else {
        layers.contains(&grid.layers[first.layer])
            && directions.contains(&route_direction(direction))
    }
}

/// Convert a planar search orientation to its rule vocabulary. Callers handle vias
/// separately.
fn route_direction(direction: Direction) -> RouteDirection {
    match direction {
        Direction::Horizontal => RouteDirection::Horizontal,
        Direction::Vertical => RouteDirection::Vertical,
        Direction::DiagonalRising => RouteDirection::DiagonalRising,
        Direction::DiagonalFalling => RouteDirection::DiagonalFalling,
        Direction::Arbitrary => RouteDirection::Arbitrary,
        Direction::Via => unreachable!("via direction has no planar route direction"),
    }
}

/// Test endpoint membership followed by intersections with every polygon side. Interior,
/// boundary and crossing contact all activate a rule.
pub(crate) fn edge_touches_region(
    start: &Point2,
    end: &Point2,
    boundary: &[Point2],
) -> Option<bool> {
    let view = RingView::direct(boundary);
    if view
        .contains_even_odd(start, crate::PREDICATE_POLICY)
        .value()?
        || view
            .contains_even_odd(end, crate::PREDICATE_POLICY)
            .value()?
    {
        return Some(true);
    }
    for index in 0..boundary.len() {
        if classify_segment_intersection(
            start,
            end,
            &boundary[index],
            &boundary[(index + 1) % boundary.len()],
            crate::PREDICATE_POLICY,
        )
        .value()?
        .intersects()
        {
            return Some(true);
        }
    }
    Some(false)
}

/// Minimize Manhattan distance along the segment at its endpoints and at in-range coordinate
/// crossings. Between these breakpoints the distance is affine. Include exact contact with
/// the positive radius. If a parameter cannot be ordered against an endpoint,
/// test the closed diamond directly before declaring the segment clear.
fn segment_touches_manhattan_ball(
    point: &Point2,
    start: &Point2,
    end: &Point2,
    radius: &Real,
) -> Option<bool> {
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    let mut unresolved_crossing = false;
    let mut parameters = vec![Real::zero(), Real::one()];
    for (origin, coordinate, delta) in [(&start.x, &point.x, &dx), (&start.y, &point.y, &dy)] {
        if delta.predicate_cmp(&Real::zero())? == Ordering::Equal {
            continue;
        }
        let parameter = ((coordinate.clone() - origin.clone()) / delta.clone()).ok()?;
        match parameter
            .predicate_ge(&Real::zero())
            .and_then(|after_start| {
                if after_start {
                    parameter.predicate_le(&Real::one())
                } else {
                    Some(false)
                }
            }) {
            Some(true) => parameters.push(parameter),
            Some(false) => {}
            None => unresolved_crossing = true,
        }
    }
    let touches = parameters
        .into_iter()
        .try_fold(false, |touches, parameter| {
            if touches {
                return Some(true);
            }
            let candidate = Point2::new(
                start.x.clone() + dx.clone() * parameter.clone(),
                start.y.clone() + dy.clone() * parameter,
            );
            let distance = real_abs(&(candidate.x - point.x.clone()))
                + real_abs(&(candidate.y - point.y.clone()));
            Some(distance.predicate_cmp(radius)? != Ordering::Greater)
        });
    if unresolved_crossing && touches != Some(true) {
        return edge_touches_region(
            start,
            end,
            &[
                Point2::new(&point.x + radius, point.y.clone()),
                Point2::new(point.x.clone(), &point.y + radius),
                Point2::new(&point.x - radius, point.y.clone()),
                Point2::new(point.x.clone(), &point.y - radius),
            ],
        );
    }
    touches
}

/// Enumerate active planar moves in deterministic order for the chosen topology, then add
/// available adjacent layers. Legality checks follow enumeration.
fn neighbors(
    grid: &Grid,
    node: Node,
    topology: NegotiatedPlanarTopology,
) -> Option<Vec<(Node, Direction)>> {
    let mut result = Vec::with_capacity(10);
    if let NegotiatedPlanarTopology::AnyAngle {
        maximum_neighbors_per_node,
    } = topology
    {
        result.extend(visibility_neighbors(
            grid,
            node,
            maximum_neighbors_per_node,
        )?);
    } else {
        for (axis, forward, direction) in [
            (Axis::X, false, Direction::Horizontal),
            (Axis::X, true, Direction::Horizontal),
            (Axis::Y, false, Direction::Vertical),
            (Axis::Y, true, Direction::Vertical),
        ] {
            if let Some(next) = active_axis_neighbor(grid, node, axis, forward) {
                result.push((next, direction));
            }
        }
        if topology == NegotiatedPlanarTopology::Octilinear {
            for (x_forward, y_forward, direction) in [
                (false, false, Direction::DiagonalRising),
                (true, true, Direction::DiagonalRising),
                (false, true, Direction::DiagonalFalling),
                (true, false, Direction::DiagonalFalling),
            ] {
                if let Some(next) = active_diagonal_neighbor(grid, node, x_forward, y_forward)? {
                    result.push((next, direction));
                }
            }
        }
    }
    if node.layer > 0 {
        result.push((
            Node {
                layer: node.layer - 1,
                ..node
            },
            Direction::Via,
        ));
    }
    if node.layer + 1 < grid.layers.len() {
        result.push((
            Node {
                layer: node.layer + 1,
                ..node
            },
            Direction::Via,
        ));
    }
    Some(result)
}

/// Choose positive moves and locate each translated negative endpoint. Permit layer changes
/// only in lockstep. An undecided translation blocks the neighbor list.
fn pair_neighbors(
    grid: &Grid,
    nodes: PairNodes,
    translation: &Point2,
    topology: NegotiatedPlanarTopology,
) -> Option<Vec<(PairNodes, Direction)>> {
    let mut result = Vec::with_capacity(10);
    if let NegotiatedPlanarTopology::AnyAngle {
        maximum_neighbors_per_node,
    } = topology
    {
        result.extend(pair_visibility_neighbors(
            grid,
            nodes,
            translation,
            maximum_neighbors_per_node,
        )?);
    } else {
        for (axis, forward, direction) in [
            (Axis::X, false, Direction::Horizontal),
            (Axis::X, true, Direction::Horizontal),
            (Axis::Y, false, Direction::Vertical),
            (Axis::Y, true, Direction::Vertical),
        ] {
            if let Some(positive) = active_axis_neighbor(grid, nodes.positive, axis, forward)
                && let Some(negative) = translated_node(grid, positive, translation)?
            {
                result.push((PairNodes { positive, negative }, direction));
            }
        }
        if topology == NegotiatedPlanarTopology::Octilinear {
            for (x_forward, y_forward, direction) in [
                (false, false, Direction::DiagonalRising),
                (true, true, Direction::DiagonalRising),
                (false, true, Direction::DiagonalFalling),
                (true, false, Direction::DiagonalFalling),
            ] {
                if let Some(positive) =
                    active_diagonal_neighbor(grid, nodes.positive, x_forward, y_forward)?
                    && let Some(negative) = translated_node(grid, positive, translation)?
                {
                    result.push((PairNodes { positive, negative }, direction));
                }
            }
        }
    }
    if nodes.positive.layer > 0 && nodes.negative.layer > 0 {
        result.push((
            PairNodes {
                positive: Node {
                    layer: nodes.positive.layer - 1,
                    ..nodes.positive
                },
                negative: Node {
                    layer: nodes.negative.layer - 1,
                    ..nodes.negative
                },
            },
            Direction::Via,
        ));
    }
    if nodes.positive.layer + 1 < grid.layers.len() && nodes.negative.layer + 1 < grid.layers.len()
    {
        result.push((
            PairNodes {
                positive: Node {
                    layer: nodes.positive.layer + 1,
                    ..nodes.positive
                },
                negative: Node {
                    layer: nodes.negative.layer + 1,
                    ..nodes.negative
                },
            },
            Direction::Via,
        ));
    }
    Some(result)
}

/// Rank visibility moves by exact squared distance. Use node order
/// only for a proved tie. The cap limits returned moves, so even a
/// single requested move needs an ordered candidate list.
fn ranked_visibility_moves<N: Ord>(
    mut candidates: Vec<(Real, N, Option<Direction>)>,
    cap: usize,
) -> Option<Vec<(N, Direction)>> {
    try_sort_by(&mut candidates, |first, second| {
        Some(
            first
                .0
                .predicate_cmp(&second.0)?
                .then_with(|| first.1.cmp(&second.1)),
        )
    })?;
    candidates
        .into_iter()
        .take(cap)
        .map(|(_, node, direction)| Some((node, direction?)))
        .collect()
}

/// Rank other active intersections on this layer by squared distance then node order. Limit
/// the list before physical checks and require a direction for each retained move.
fn visibility_neighbors(grid: &Grid, node: Node, cap: usize) -> Option<Vec<(Node, Direction)>> {
    let mut candidates = Vec::<(Real, Node, Option<Direction>)>::new();
    for x in 0..grid.xs.len() {
        for y in 0..grid.ys.len() {
            let candidate = Node { x, y, ..node };
            if candidate == node || !grid.is_active(candidate) {
                continue;
            }
            let dx = grid.xs[x].clone() - grid.xs[node.x].clone();
            let dy = grid.ys[y].clone() - grid.ys[node.y].clone();
            let distance_squared = dx.clone() * dx + dy.clone() * dy;
            candidates.push((
                distance_squared,
                candidate,
                direction_between(grid, node, candidate),
            ));
        }
    }
    ranked_visibility_moves(candidates, cap)
}

/// Rank only positive destinations with active translated partners, breaking distance ties by
/// the ordered node pair. Apply the cap before obstacle checks.
fn pair_visibility_neighbors(
    grid: &Grid,
    nodes: PairNodes,
    translation: &Point2,
    cap: usize,
) -> Option<Vec<(PairNodes, Direction)>> {
    let mut candidates = Vec::<(Real, PairNodes, Option<Direction>)>::new();
    for x in 0..grid.xs.len() {
        for y in 0..grid.ys.len() {
            let positive = Node {
                x,
                y,
                ..nodes.positive
            };
            if positive == nodes.positive || !grid.is_active(positive) {
                continue;
            }
            let Some(negative) = translated_node(grid, positive, translation)? else {
                continue;
            };
            let dx = grid.xs[x].clone() - grid.xs[nodes.positive.x].clone();
            let dy = grid.ys[y].clone() - grid.ys[nodes.positive.y].clone();
            let distance_squared = dx.clone() * dx + dy.clone() * dy;
            candidates.push((
                distance_squared,
                PairNodes { positive, negative },
                direction_between(grid, nodes.positive, positive),
            ));
        }
    }
    ranked_visibility_moves(candidates, cap)
}

/// Walk one row or column to its first active neighbor in the requested direction. Skip
/// inactive intersections in a locally refined mesh.
fn active_axis_neighbor(grid: &Grid, node: Node, axis: Axis, forward: bool) -> Option<Node> {
    let length = match axis {
        Axis::X => grid.xs.len(),
        Axis::Y => grid.ys.len(),
    };
    let mut index = match axis {
        Axis::X => node.x,
        Axis::Y => node.y,
    };
    loop {
        index = if forward {
            index.checked_add(1).filter(|index| *index < length)?
        } else {
            index.checked_sub(1)?
        };
        let candidate = match axis {
            Axis::X => Node { x: index, ..node },
            Axis::Y => Node { y: index, ..node },
        };
        if grid.is_active(candidate) {
            return Some(candidate);
        }
    }
}

/// Find the nearest active point with equal absolute displacements in a specified quadrant.
/// Distinguish no qualifying point from a failed comparison.
fn active_diagonal_neighbor(
    grid: &Grid,
    node: Node,
    x_forward: bool,
    y_forward: bool,
) -> Option<Option<Node>> {
    let x_indices = directional_indices(node.x, grid.xs.len(), x_forward);
    let y_indices = directional_indices(node.y, grid.ys.len(), y_forward);
    let mut best = None::<(Real, Node)>;
    for x in x_indices {
        let dx = real_abs(&(grid.xs[x].clone() - grid.xs[node.x].clone()));
        for y in &y_indices {
            let dy = real_abs(&(grid.ys[*y].clone() - grid.ys[node.y].clone()));
            match dx.predicate_cmp(&dy)? {
                Ordering::Equal => {}
                Ordering::Less | Ordering::Greater => continue,
            }
            let candidate = Node { x, y: *y, ..node };
            if !grid.is_active(candidate) {
                continue;
            }
            let nearer = match best.as_ref() {
                None => true,
                Some((span, _)) => dx.predicate_lt(span)?,
            };
            if nearer {
                best = Some((dx.clone(), candidate));
            }
        }
    }
    Some(best.map(|(_, node)| node))
}

/// List indices strictly beyond the current one, nearest first, without stepping outside the
/// axis.
fn directional_indices(start: usize, length: usize, forward: bool) -> Vec<usize> {
    if forward {
        (start.saturating_add(1)..length).collect()
    } else {
        (0..start).rev().collect()
    }
}

/// Add the signed pair translation and look up the resulting active point on the same layer.
/// Preserve unknown order separately from an absent partner.
fn translated_node(grid: &Grid, positive: Node, translation: &Point2) -> Option<Option<Node>> {
    let point = grid.point(positive);
    let translated_x = point.x + translation.x.clone();
    let translated_y = point.y + translation.y.clone();
    let Some(x) = numeric_position(&grid.xs, &translated_x)? else {
        return Some(None);
    };
    let Some(y) = numeric_position(&grid.ys, &translated_y)? else {
        return Some(None);
    };
    let node = Node {
        x,
        y,
        layer: positive.layer,
    };
    Some(grid.is_active(node).then_some(node))
}

/// Normalize endpoints by node order to share the same planar or via resource in either
/// traversal direction.
fn resource(first: Node, second: Node) -> Resource {
    let (first, second) = if first <= second {
        (first, second)
    } else {
        (second, first)
    };
    if first.layer != second.layer {
        Resource::Via(first, second)
    } else {
        Resource::Edge(first, second)
    }
}

/// Key crossing diagonals by the componentwise extreme corners of their shared square on one
/// layer.
fn diagonal_cell(first: Node, second: Node) -> Resource {
    let lower_left = Node {
        x: first.x.min(second.x),
        y: first.y.min(second.y),
        layer: first.layer,
    };
    let upper_right = Node {
        x: first.x.max(second.x),
        y: first.y.max(second.y),
        layer: first.layer,
    };
    Resource::DiagonalCell(lower_left, upper_right)
}

/// Walk a certified diagonal in increasing X. Include matching grid intersections between the
/// endpoints even when a point is inactive for search.
fn diagonal_breakpoints(grid: &Grid, first: Node, second: Node) -> Option<Vec<Node>> {
    let (left, right) = if first.x <= second.x {
        (first, second)
    } else {
        (second, first)
    };
    let rising = left.y < right.y;
    let mut points = Vec::new();
    for x in left.x..=right.x {
        let offset = grid.xs[x].clone() - grid.xs[left.x].clone();
        let y_coordinate = if rising {
            grid.ys[left.y].clone() + offset
        } else {
            grid.ys[left.y].clone() - offset
        };
        let Some(y) = numeric_position(&grid.ys, &y_coordinate)? else {
            continue;
        };
        let node = Node {
            x,
            y,
            layer: first.layer,
        };
        if y >= first.y.min(second.y) && y <= first.y.max(second.y) {
            points.push(node);
        }
    }
    Some(points)
}

/// Always claim the edge or via. Exact diagonals also claim intermediate nodes and each
/// square between consecutive breakpoints so opposite slopes can conflict.
fn transition_resources(grid: &Grid, first: Node, second: Node) -> Option<Vec<Resource>> {
    let mut resources = vec![resource(first, second)];
    let exact_diagonal =
        if first.layer == second.layer && first.x != second.x && first.y != second.y {
            real_abs(&(grid.xs[first.x].clone() - grid.xs[second.x].clone())).predicate_eq(
                &real_abs(&(grid.ys[first.y].clone() - grid.ys[second.y].clone())),
            )?
        } else {
            false
        };
    if exact_diagonal {
        let points = diagonal_breakpoints(grid, first, second)?;
        resources.extend(
            points
                .iter()
                .skip(1)
                .take(points.len().saturating_sub(2))
                .copied()
                .map(Resource::Node),
        );
        resources.extend(
            points
                .windows(2)
                .map(|pair| diagonal_cell(pair[0], pair[1])),
        );
    }
    Some(resources)
}

/// Minimize the direct pitch count plus adjacent-layer penalties over terminal accesses.
/// Costs saturate at u64::MAX. An undecided distance blocks the estimate.
fn heuristic(
    node: Node,
    targets: &[Node],
    grid: &Grid,
    policy: &NegotiatedRoutePolicy,
) -> Option<u64> {
    targets
        .iter()
        .map(|target| {
            Some(grid.euclidean_units(node, *target, policy)?.saturating_add(
                (node.layer.abs_diff(target.layer) as u64).saturating_mul(policy.via_penalty),
            ))
        })
        .collect::<Option<Vec<_>>>()?
        .into_iter()
        .min()
}

/// Minimize the sum of both direct pitch counts and both layer penalties over paired targets.
/// Propagate missing distance decisions.
fn pair_heuristic(
    nodes: PairNodes,
    targets: &[PairNodes],
    grid: &Grid,
    policy: &NegotiatedRoutePolicy,
) -> Option<u64> {
    targets
        .iter()
        .map(|target| {
            Some(
                grid.euclidean_units(nodes.positive, target.positive, policy)?
                    .saturating_add(grid.euclidean_units(
                        nodes.negative,
                        target.negative,
                        policy,
                    )?)
                    .saturating_add(
                        (nodes.positive.layer.abs_diff(target.positive.layer) as u64)
                            .saturating_mul(policy.via_penalty)
                            .saturating_mul(2),
                    ),
            )
        })
        .collect::<Option<Vec<_>>>()?
        .into_iter()
        .min()
}

/// Require the expanded via disc inside the board and clear of all-feature and via
/// exclusions, plus copper exclusions anywhere in the inclusive conductor span.
fn via_is_legal(
    layout: &PcbLayout,
    boundary: &BoardBoundaryGeometry,
    point: &Point2,
    radius: &Real,
    conductors: [TraceLayer; 2],
) -> Option<bool> {
    match boundary
        .contains_disc(point, radius.clone(), PredicatePolicy::STRICT)
        .certified()?
        .ok()?
    {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Some(false),
        Classification::Uncertain(_) => return None,
    }
    for keepout in &layout.keepouts {
        let applies = keepout.scope.applies_to_via(conductors[0], conductors[1]);
        if applies && !circle_disjoint_from_polygon(&keepout.boundary, point, radius)? {
            return Some(false);
        }
    }
    Some(true)
}

/// Require the swept centerline inside board material and outside applicable keepout
/// polygons, including the case where the entire centerline lies inside a keepout.
fn segment_is_legal(
    layout: &PcbLayout,
    boundary: &BoardBoundaryGeometry,
    start: &Point2,
    end: &Point2,
    radius: &Real,
    layer: TraceLayer,
) -> Option<bool> {
    match boundary
        .contains_segment(start, end, radius.clone(), PredicatePolicy::STRICT)
        .certified()?
        .ok()?
    {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Some(false),
        Classification::Uncertain(_) => return None,
    }
    for keepout in &layout.keepouts {
        let applies = matches!(keepout.scope, KeepoutScope::All)
            || matches!(&keepout.scope, KeepoutScope::Copper(layers) if layers.contains(&layer));
        if applies && !capsule_disjoint_from_polygon(start, end, &keepout.boundary, radius)? {
            return Some(false);
        }
    }
    Some(true)
}

/// Check a proposed land against fixed copper sharing any tested layer. Skip its owner and
/// synchronized partner. Combine the two clearances by maximum and admit exact spacing
/// equality.
fn point_clear_of_fixed(
    point: &Point2,
    subject: ClearanceSubject<'_>,
    layers: &[TraceLayer],
    fixed: &FixedObstacles,
) -> Option<bool> {
    for line in &fixed.lines {
        if &line.net == subject.net
            || subject.paired_net.is_some_and(|paired| paired == &line.net)
            || !layers.contains(&line.layer)
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &line.clearance)?;
        let required = subject.physical_radius.clone() + line.radius.clone() + pair_clearance;
        if point_segment_distance_squared(point, &line.start, &line.end)?
            .predicate_cmp(&(required.clone() * required))?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    for disc in &fixed.discs {
        if &disc.net == subject.net
            || subject.paired_net.is_some_and(|paired| paired == &disc.net)
            || !disc.layers.iter().any(|layer| layers.contains(layer))
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &disc.clearance)?;
        let required = subject.physical_radius.clone() + disc.radius.clone() + pair_clearance;
        if point_distance_squared(point, &disc.center)
            .predicate_cmp(&(required.clone() * required))?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    for pad in &fixed.pads {
        if pad.net.as_ref() == Some(subject.net)
            || subject
                .paired_net
                .is_some_and(|paired| pad.net.as_ref() == Some(paired))
            || !pad.layers.iter().any(|layer| layers.contains(layer))
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &pad.clearance)?;
        let required = subject.physical_radius.clone() + pair_clearance;
        if !point_clear_of_pad(point, pad, &required)? {
            return Some(false);
        }
    }
    Some(true)
}

/// Test a planar capsule against unrelated fixed lines, lands and placed pads on its layer.
/// Require the larger of each pair of clearance rules.
fn segment_clear_of_fixed(
    start: &Point2,
    end: &Point2,
    subject: ClearanceSubject<'_>,
    layer: TraceLayer,
    fixed: &FixedObstacles,
) -> Option<bool> {
    for line in &fixed.lines {
        if &line.net == subject.net
            || subject.paired_net.is_some_and(|paired| paired == &line.net)
            || line.layer != layer
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &line.clearance)?;
        let required = subject.physical_radius.clone() + line.radius.clone() + pair_clearance;
        if segment_segment_distance_squared(start, end, &line.start, &line.end)?
            .predicate_cmp(&(required.clone() * required))?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    for disc in &fixed.discs {
        if &disc.net == subject.net
            || subject.paired_net.is_some_and(|paired| paired == &disc.net)
            || !disc.layers.contains(&layer)
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &disc.clearance)?;
        let required = subject.physical_radius.clone() + disc.radius.clone() + pair_clearance;
        if point_segment_distance_squared(&disc.center, start, end)?
            .predicate_cmp(&(required.clone() * required))?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    for pad in &fixed.pads {
        if pad.net.as_ref() == Some(subject.net)
            || subject
                .paired_net
                .is_some_and(|paired| pad.net.as_ref() == Some(paired))
            || !pad.layers.contains(&layer)
        {
            continue;
        }
        let pair_clearance = exact_max(subject.clearance, &pad.clearance)?;
        let required = subject.physical_radius.clone() + pair_clearance;
        if !segment_clear_of_pad(start, end, pad, &required)? {
            return Some(false);
        }
    }
    Some(true)
}

/// Test a disc in pad coordinates. Rounded boxes and obrounds reduce to a smaller axis-
/// aligned core plus an added radius. Polygon pads retain their full ring.
fn point_clear_of_pad(point: &Point2, pad: &FixedPad, radius: &Real) -> Option<bool> {
    let point = point_in_pad_coordinates(point, pad);
    match &pad.shape {
        PadShape::Circle { diameter } => {
            let pad_radius = (diameter.clone() / Real::from(2)).ok()?;
            let required = radius.clone() + pad_radius;
            Some(
                point_distance_squared(&point, &Point2::new(Real::zero(), Real::zero()))
                    .predicate_cmp(&(required.clone() * required))?
                    != Ordering::Less,
            )
        }
        PadShape::Rectangle { width, height } => {
            point_clear_of_axis_rectangle(&point, &half_real(width)?, &half_real(height)?, radius)
        }
        PadShape::RoundedRectangle {
            width,
            height,
            corner_radius,
        } => {
            let half_width = half_real(width)? - corner_radius.clone();
            let half_height = half_real(height)? - corner_radius.clone();
            let required = radius.clone() + corner_radius.clone();
            point_clear_of_axis_rectangle(&point, &half_width, &half_height, &required)
        }
        PadShape::Obround { width, height } => {
            let min_dimension = exact_min(width, height)?;
            let corner_radius = half_real(&min_dimension)?;
            let half_width = half_real(width)? - corner_radius.clone();
            let half_height = half_real(height)? - corner_radius.clone();
            let required = radius.clone() + corner_radius;
            point_clear_of_axis_rectangle(&point, &half_width, &half_height, &required)
        }
        PadShape::Polygon { vertices } => circle_disjoint_from_polygon(vertices, &point, radius),
    }
}

/// Apply the fixed pad’s placement, local outline and rotation to a candidate trace clearance
/// check.
fn segment_clear_of_pad(
    start: &Point2,
    end: &Point2,
    pad: &FixedPad,
    radius: &Real,
) -> Option<bool> {
    segment_clear_of_placed_pad(
        start,
        end,
        &pad.placement,
        &pad.center,
        &pad.rotation_degrees,
        &pad.shape,
        radius,
    )
}

/// Transform both endpoints into the pad frame. Compare against the exact circle, rectangular
/// core with optional rounding, or polygon. Return absence on a declined geometric decision.
pub(crate) fn segment_clear_of_placed_pad(
    start: &Point2,
    end: &Point2,
    placement: &PcbPlacement,
    pad_center: &Point2,
    pad_rotation_degrees: &Real,
    shape: &PadShape,
    radius: &Real,
) -> Option<bool> {
    let start = point_in_placed_pad_coordinates(start, placement, pad_center, pad_rotation_degrees);
    let end = point_in_placed_pad_coordinates(end, placement, pad_center, pad_rotation_degrees);
    match shape {
        PadShape::Circle { diameter } => {
            let pad_radius = (diameter.clone() / Real::from(2)).ok()?;
            let required = radius.clone() + pad_radius;
            Some(
                point_segment_distance_squared(
                    &Point2::new(Real::zero(), Real::zero()),
                    &start,
                    &end,
                )?
                .predicate_cmp(&(required.clone() * required))?
                    != Ordering::Less,
            )
        }
        PadShape::Rectangle { width, height } => segment_clear_of_axis_rectangle(
            &start,
            &end,
            &half_real(width)?,
            &half_real(height)?,
            radius,
        ),
        PadShape::RoundedRectangle {
            width,
            height,
            corner_radius,
        } => {
            let half_width = half_real(width)? - corner_radius.clone();
            let half_height = half_real(height)? - corner_radius.clone();
            let required = radius.clone() + corner_radius.clone();
            segment_clear_of_axis_rectangle(&start, &end, &half_width, &half_height, &required)
        }
        PadShape::Obround { width, height } => {
            let min_dimension = exact_min(width, height)?;
            let corner_radius = half_real(&min_dimension)?;
            let half_width = half_real(width)? - corner_radius.clone();
            let half_height = half_real(height)? - corner_radius.clone();
            let required = radius.clone() + corner_radius;
            segment_clear_of_axis_rectangle(&start, &end, &half_width, &half_height, &required)
        }
        PadShape::Polygon { vertices } => {
            capsule_disjoint_from_polygon(&start, &end, vertices, radius)
        }
    }
}

/// Express a board point in the fixed pad’s own unrotated shape frame.
fn point_in_pad_coordinates(point: &Point2, pad: &FixedPad) -> Point2 {
    point_in_placed_pad_coordinates(point, &pad.placement, &pad.center, &pad.rotation_degrees)
}

/// Undo placement, subtract the land-pattern center and undo the independent pad rotation,
/// retaining exact sine and cosine expressions.
fn point_in_placed_pad_coordinates(
    point: &Point2,
    placement: &PcbPlacement,
    pad_center: &Point2,
    pad_rotation_degrees: &Real,
) -> Point2 {
    let point = placement.inverse_transform_point(point);
    let x = point.x - pad_center.x.clone();
    let y = point.y - pad_center.y.clone();
    let pad_radians = pad_rotation_degrees.clone().to_radians();
    let pad_sin = pad_radians.clone().sin();
    let pad_cos = pad_radians.cos();
    Point2::new(
        x.clone() * pad_cos.clone() + y.clone() * pad_sin.clone(),
        -x * pad_sin + y * pad_cos,
    )
}

/// Divide a pad dimension by two, preserving arithmetic failure as an unavailable extent.
fn half_real(value: &Real) -> Option<Real> {
    (value.clone() / Real::from(2)).ok()
}

/// Compute the squared distance to the closed rectangular core from the two positive
/// coordinate excesses and compare with the required squared radius.
fn point_clear_of_axis_rectangle(
    point: &Point2,
    half_width: &Real,
    half_height: &Real,
    radius: &Real,
) -> Option<bool> {
    let dx = positive_part(&(real_abs(&point.x) - half_width.clone()))?;
    let dy = positive_part(&(real_abs(&point.y) - half_height.clone()))?;
    let distance_squared = dx.clone() * dx + dy.clone() * dy;
    Some(distance_squared.predicate_cmp(&(radius.clone() * radius.clone()))? != Ordering::Less)
}

/// Clamp a decided negative excess to zero. An unresolved sign leaves the distance
/// unavailable.
fn positive_part(value: &Real) -> Option<Real> {
    match value.predicate_cmp(&Real::zero())? {
        Ordering::Greater => Some(value.clone()),
        Ordering::Equal | Ordering::Less => Some(Real::zero()),
    }
}

/// Test a capsule against a nonnegative rectangular core. When rounding collapses one or both
/// dimensions, use the remaining axis segment or center point.
fn segment_clear_of_axis_rectangle(
    start: &Point2,
    end: &Point2,
    half_width: &Real,
    half_height: &Real,
    radius: &Real,
) -> Option<bool> {
    let width_positive = half_width.predicate_cmp(&Real::zero())? == Ordering::Greater;
    let height_positive = half_height.predicate_cmp(&Real::zero())? == Ordering::Greater;
    match (width_positive, height_positive) {
        (true, true) => capsule_disjoint_from_polygon(
            start,
            end,
            &[
                Point2::new(-half_width.clone(), -half_height.clone()),
                Point2::new(half_width.clone(), -half_height.clone()),
                Point2::new(half_width.clone(), half_height.clone()),
                Point2::new(-half_width.clone(), half_height.clone()),
            ],
            radius,
        ),
        (true, false) => {
            let required = radius.clone() * radius.clone();
            Some(
                segment_segment_distance_squared(
                    start,
                    end,
                    &Point2::new(-half_width.clone(), Real::zero()),
                    &Point2::new(half_width.clone(), Real::zero()),
                )?
                .predicate_cmp(&required)?
                    != Ordering::Less,
            )
        }
        (false, true) => {
            let required = radius.clone() * radius.clone();
            Some(
                segment_segment_distance_squared(
                    start,
                    end,
                    &Point2::new(Real::zero(), -half_height.clone()),
                    &Point2::new(Real::zero(), half_height.clone()),
                )?
                .predicate_cmp(&required)?
                    != Ordering::Less,
            )
        }
        (false, false) => {
            let required = radius.clone() * radius.clone();
            Some(
                point_segment_distance_squared(
                    &Point2::new(Real::zero(), Real::zero()),
                    start,
                    end,
                )?
                .predicate_cmp(&required)?
                    != Ordering::Less,
            )
        }
    }
}

/// Require a polygon with at least three vertices and both centerline endpoints strictly
/// outside. Then check crossing and minimum boundary separation.
fn capsule_disjoint_from_polygon(
    start: &Point2,
    end: &Point2,
    points: &[Point2],
    radius: &Real,
) -> Option<bool> {
    let view = RingView::direct(points);
    if points.len() < 3
        || view
            .contains_even_odd(start, crate::PREDICATE_POLICY)
            .value()?
        || view
            .contains_even_odd(end, crate::PREDICATE_POLICY)
            .value()?
    {
        return Some(false);
    }
    segment_clear_of_ring(start, end, points, radius)
}

/// Check only ring edges, including the closing side. Any centerline intersection fails.
/// Otherwise allow distances equal to the required radius. Callers must check containment
/// separately.
fn segment_clear_of_ring(
    start: &Point2,
    end: &Point2,
    ring: &[Point2],
    radius: &Real,
) -> Option<bool> {
    let required = radius.clone() * radius.clone();
    for index in 0..ring.len() {
        let a = &ring[index];
        let b = &ring[(index + 1) % ring.len()];
        if classify_segment_intersection(start, end, a, b, crate::PREDICATE_POLICY).value()?
            != SegmentIntersection::Disjoint
        {
            return Some(false);
        }
        if segment_segment_distance_squared(start, end, a, b)?.predicate_cmp(&required)?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    Some(true)
}

/// Sum the squared coordinate differences without taking a square root.
fn point_distance_squared(first: &Point2, second: &Point2) -> Real {
    let dx = first.x.clone() - second.x.clone();
    let dy = first.y.clone() - second.y.clone();
    dx.clone() * dx + dy.clone() * dy
}

/// Return zero on certified intersection. For disjoint segments minimize the four endpoint-
/// to-segment squared distances, propagating any missing comparison.
pub(crate) fn segment_segment_distance_squared(
    a: &Point2,
    b: &Point2,
    c: &Point2,
    d: &Point2,
) -> Option<Real> {
    if classify_segment_intersection(a, b, c, d, crate::PREDICATE_POLICY).value()?
        != SegmentIntersection::Disjoint
    {
        return Some(Real::zero());
    }
    [
        point_segment_distance_squared(a, c, d)?,
        point_segment_distance_squared(b, c, d)?,
        point_segment_distance_squared(c, a, b)?,
        point_segment_distance_squared(d, a, b)?,
    ]
    .into_iter()
    .try_fold(None, |best: Option<Real>, value| match best {
        Some(best) => Some(Some(if value.predicate_cmp(&best)? == Ordering::Less {
            value
        } else {
            best
        })),
        None => Some(Some(value)),
    })?
}

/// Project onto a segment of certified positive squared length. Clamp outside projections to
/// their nearest endpoint and use squared cross product over squared length in the interior.
pub(crate) fn point_segment_distance_squared(
    point: &Point2,
    start: &Point2,
    end: &Point2,
) -> Option<Real> {
    let dx = end.x.clone() - start.x.clone();
    let dy = end.y.clone() - start.y.clone();
    let length_squared = dx.clone() * dx.clone() + dy.clone() * dy.clone();
    if length_squared.predicate_cmp(&Real::zero())? != Ordering::Greater {
        return None;
    }
    let px = point.x.clone() - start.x.clone();
    let py = point.y.clone() - start.y.clone();
    let projection = px.clone() * dx.clone() + py.clone() * dy.clone();
    if projection.predicate_cmp(&Real::zero())? != Ordering::Greater {
        return Some(px.clone() * px + py.clone() * py);
    }
    if projection.predicate_cmp(&length_squared)? != Ordering::Less {
        let ex = point.x.clone() - end.x.clone();
        let ey = point.y.clone() - end.y.clone();
        return Some(ex.clone() * ex + ey.clone() * ey);
    }
    let cross = px * dy - py * dx;
    (cross.clone() * cross / length_squared).ok()
}

/// Require the center strictly outside the even-odd polygon and enough separation from each
/// closed side.
fn circle_disjoint_from_polygon(points: &[Point2], center: &Point2, radius: &Real) -> Option<bool> {
    if RingView::direct(points)
        .contains_even_odd(center, crate::PREDICATE_POLICY)
        .value()?
    {
        return Some(false);
    }
    polygon_edges_clear(points, center, radius)
}

/// Compare squared center-to-edge distances against the squared radius. Exact tangency passes
/// and undecided distances propagate.
fn polygon_edges_clear(points: &[Point2], center: &Point2, radius: &Real) -> Option<bool> {
    let required = radius.clone() * radius.clone();
    for index in 0..points.len() {
        if point_segment_distance_squared(
            center,
            &points[index],
            &points[(index + 1) % points.len()],
        )?
        .predicate_cmp(&required)?
            == Ordering::Less
        {
            return Some(false);
        }
    }
    Some(true)
}

/// Use a resolved net rule when present, otherwise return both policy defaults.
fn net_rule(
    handoff: &RoutingProblemReport,
    net: &NetId,
    policy: &NegotiatedRoutePolicy,
) -> (Real, Real) {
    let Some(alias) = handoff.problem.aliases.get(net) else {
        return (
            policy.default_trace_width.clone(),
            policy.default_clearance.clone(),
        );
    };
    handoff
        .problem
        .rules
        .iter()
        .find(|rule| rule.net == Some(alias))
        .map_or_else(
            || {
                (
                    policy.default_trace_width.clone(),
                    policy.default_clearance.clone(),
                )
            },
            |rule| (rule.width.clone(), rule.clearance.clone()),
        )
}

/// Raise base width and clearance to the largest applicable regional values, regardless of
/// which edges a future route uses. Preserve unknown order.
fn maximum_net_rule(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    net: &NetId,
    policy: &NegotiatedRoutePolicy,
) -> Result<(Real, Real), NegotiatedRouterError> {
    let (mut width, mut clearance) = net_rule(handoff, net, policy);
    for region in &layout.rules.route_rule_regions {
        if !constraint_selects_net(&region.nets, net) {
            continue;
        }
        if let Some(regional) = &region.min_trace_width {
            width =
                exact_max(&width, regional).ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        }
        if let Some(regional) = &region.min_clearance {
            clearance = exact_max(&clearance, regional)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
        }
    }
    Ok((width, clearance))
}

/// Raise base dimensions only for selected regions touched by this centerline. An undecided
/// contact or maximum prevents resolving the edge rule.
fn edge_net_rule(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    net: &NetId,
    policy: &NegotiatedRoutePolicy,
    start: &Point2,
    end: &Point2,
) -> Option<(Real, Real)> {
    let (mut width, mut clearance) = net_rule(handoff, net, policy);
    for region in &layout.rules.route_rule_regions {
        if !constraint_selects_net(&region.nets, net)
            || !edge_touches_region(start, end, &region.boundary)?
        {
            continue;
        }
        if let Some(regional) = &region.min_trace_width {
            width = exact_max(&width, regional)?;
        }
        if let Some(regional) = &region.min_clearance {
            clearance = exact_max(&clearance, regional)?;
        }
    }
    Some((width, clearance))
}

/// Resolve validated inheritance, preferring a named style over paired diameter preferences.
/// Otherwise use policy dimensions. Unnamed styles use plated holes and the policy mask.
fn resolved_via_style(
    layout: &PcbLayout,
    net: &NetId,
    policy: &NegotiatedRoutePolicy,
) -> ResolvedViaStyle {
    let resolved = layout
        .rules
        .resolve_net_classes()
        .expect("validated layout has resolvable net classes");
    if let Some(class) = resolved.iter().find(|class| class.nets.contains(net)) {
        if let Some(style_id) = &class.preferred_via_style
            && let Some(style) = layout
                .rules
                .via_styles
                .iter()
                .find(|style| style.id == *style_id)
        {
            return ResolvedViaStyle {
                id: Some(style.id.clone()),
                land_diameter: style.land_diameter.clone(),
                drill_diameter: style.drill_diameter.clone(),
                plating: style.plating,
                mask: style.mask.clone(),
                allowed_spans: style.allowed_spans.clone(),
            };
        }
        if let (Some(land_diameter), Some(drill_diameter)) = (
            &class.preferred_via_land_diameter,
            &class.preferred_via_drill_diameter,
        ) {
            return ResolvedViaStyle {
                id: None,
                land_diameter: land_diameter.clone(),
                drill_diameter: drill_diameter.clone(),
                plating: Plating::Plated,
                mask: policy.via_mask.clone(),
                allowed_spans: Vec::new(),
            };
        }
    }
    ResolvedViaStyle {
        id: None,
        land_diameter: policy.via_land_diameter.clone(),
        drill_diameter: policy.via_drill_diameter.clone(),
        plating: Plating::Plated,
        mask: policy.via_mask.clone(),
        allowed_spans: Vec::new(),
    }
}

/// Preserve the three plating intents when lowering drill data, including unspecified
/// plating.
fn via_drill_intent(plating: Plating) -> ViaDrillIntent {
    match plating {
        Plating::Plated => ViaDrillIntent::Plated,
        Plating::NonPlated => ViaDrillIntent::NonPlated,
        Plating::Unspecified => ViaDrillIntent::Unspecified,
    }
}

/// Split paths at layer changes, emit planar runs and deduplicate vias by alias and ordered
/// transition endpoints. Reject a missing alias or failed geometry before returning a route.
fn lower_routes(
    layout: &PcbLayout,
    handoff: &RoutingProblemReport,
    grid: &Grid,
    routes: &BTreeMap<NetId, NetRoute>,
    policy: &NegotiatedRoutePolicy,
) -> Result<SpecctraRoute, NegotiatedRouterError> {
    let mut traces = Vec::new();
    let mut vias = Vec::new();
    let mut emitted_vias = BTreeSet::new();
    let emission = PlanarEmissionContext {
        layout,
        handoff,
        grid,
        policy,
    };
    for (net, route) in routes {
        let via_style = resolved_via_style(layout, net, policy);
        let alias = handoff
            .problem
            .aliases
            .get(net)
            .ok_or_else(|| NegotiatedRouterError::UnroutableSelectedNet(net.clone()))?;
        for path in &route.paths {
            let mut planar_start = 0;
            for index in 1..path.len() {
                if path[index - 1].layer != path[index].layer {
                    emit_planar_spans(
                        &mut traces,
                        &emission,
                        net,
                        alias,
                        &path[planar_start..index],
                        &route.width_overrides,
                    )?;
                    let first_layer = grid.layers[path[index - 1].layer];
                    let second_layer = grid.layers[path[index].layer];
                    let (start_layer, end_layer) = if first_layer <= second_layer {
                        (first_layer, second_layer)
                    } else {
                        (second_layer, first_layer)
                    };
                    let (first, second) = if path[index - 1] <= path[index] {
                        (path[index - 1], path[index])
                    } else {
                        (path[index], path[index - 1])
                    };
                    if emitted_vias.insert((alias, first, second)) {
                        vias.push(
                            PcbViaStack::with_drill_intent(
                                alias,
                                start_layer,
                                end_layer,
                                grid.point(path[index]),
                                via_style.land_diameter.clone(),
                                via_style.drill_diameter.clone(),
                                via_drill_intent(via_style.plating),
                                crate::PREDICATE_POLICY,
                            )
                            .map_err(NegotiatedRouterError::Via)?,
                        );
                    }
                    planar_start = index;
                }
            }
            emit_planar_spans(
                &mut traces,
                &emission,
                net,
                alias,
                &path[planar_start..],
                &route.width_overrides,
            )?;
        }
    }
    Ok(SpecctraRoute::with_vias(traces, vias))
}

/// Inputs for converting one layer’s path into Hyperpath traces with local widths.
struct PlanarEmissionContext<'a> {
    /// Source rules consulted at each edge.
    layout: &'a PcbLayout,
    /// Resolved base rules for logical net identities.
    handoff: &'a RoutingProblemReport,
    /// Node coordinates and physical layer identifiers.
    grid: &'a Grid,
    /// Fallback dimensions for nets without resolved rules.
    policy: &'a NegotiatedRoutePolicy,
}

/// Split a same-layer path at changes of width, direction or unproved straight continuation.
/// Emit one exact swept segment per retained run and refuse missing direction or width
/// decisions.
fn emit_planar_spans(
    output: &mut Vec<PcbTrace>,
    context: &PlanarEmissionContext<'_>,
    logical_net: &NetId,
    routing_net: RoutingNetId,
    nodes: &[Node],
    width_overrides: &BTreeMap<Resource, Real>,
) -> Result<(), NegotiatedRouterError> {
    if nodes.len() < 2 {
        return Ok(());
    }
    let mut start = 0;
    let mut width = planar_edge_width(context, logical_net, nodes[0], nodes[1], width_overrides)?;
    let mut direction = direction_between(context.grid, nodes[0], nodes[1])
        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?;
    for index in 2..=nodes.len() {
        let (next_width, next_direction) = if index == nodes.len() {
            (None, None)
        } else {
            let next_width = planar_edge_width(
                context,
                logical_net,
                nodes[index - 1],
                nodes[index],
                width_overrides,
            )?;
            (
                Some(next_width),
                Some(
                    direction_between(context.grid, nodes[index - 1], nodes[index])
                        .ok_or(NegotiatedRouterError::IndeterminatePredicate)?,
                ),
            )
        };
        let continues_straight = index < nodes.len()
            && next_direction == Some(direction)
            && nodes_continue_straight(
                context.grid,
                nodes[index - 2],
                nodes[index - 1],
                nodes[index],
            );
        let width_changes = match next_width.as_ref() {
            Some(next_width) => next_width
                .predicate_ne(&width)
                .ok_or(NegotiatedRouterError::IndeterminatePredicate)?,
            None => true,
        };
        if width_changes || !continues_straight {
            let segment = LinePathSegment::new(
                context.grid.point(nodes[start]),
                context.grid.point(nodes[index - 1]),
                crate::PREDICATE_POLICY,
            )
            .map_err(|_| NegotiatedRouterError::IndeterminatePredicate)?;
            let swept = SweptLineSegment::new(segment, width.clone(), crate::PREDICATE_POLICY)
                .map_err(NegotiatedRouterError::WireWidth)?;
            output.push(PcbTrace::new(
                routing_net,
                context.grid.layers[nodes[start].layer],
                swept,
                crate::PREDICATE_POLICY,
            ));
            start = index - 1;
            if let (Some(next_width), Some(next_direction)) = (next_width, next_direction) {
                width = next_width;
                direction = next_direction;
            }
        }
    }
    Ok(())
}

/// Merge consecutive displacements only after proving zero determinant and positive dot
/// product. An undecided test keeps the intermediate vertex.
fn nodes_continue_straight(grid: &Grid, first: Node, middle: Node, last: Node) -> bool {
    let first_dx = grid.xs[middle.x].clone() - grid.xs[first.x].clone();
    let first_dy = grid.ys[middle.y].clone() - grid.ys[first.y].clone();
    let second_dx = grid.xs[last.x].clone() - grid.xs[middle.x].clone();
    let second_dy = grid.ys[last.y].clone() - grid.ys[middle.y].clone();
    (first_dx.clone() * second_dy.clone() - first_dy.clone() * second_dx.clone())
        .predicate_cmp(&Real::zero())
        == Some(Ordering::Equal)
        && (first_dx * second_dx + first_dy * second_dy).predicate_gt(&Real::zero()) == Some(true)
}

/// Prefer a retained escape width. Otherwise resolve the regional width at the edge’s
/// endpoints and intervening segment.
fn planar_edge_width(
    context: &PlanarEmissionContext<'_>,
    logical_net: &NetId,
    first: Node,
    second: Node,
    width_overrides: &BTreeMap<Resource, Real>,
) -> Result<Real, NegotiatedRouterError> {
    if let Some(width) = width_overrides.get(&resource(first, second)) {
        return Ok(width.clone());
    }
    let start = context.grid.point(first);
    let end = context.grid.point(second);
    edge_net_rule(
        context.layout,
        context.handoff,
        logical_net,
        context.policy,
        &start,
        &end,
    )
    .map(|(width, _)| width)
    .ok_or(NegotiatedRouterError::IndeterminatePredicate)
}

/// Classify an edge between distinct nodes using layer, axis and exact absolute displacement.
/// An unknown 45-degree comparison cannot authorize an arbitrary-angle move.
fn direction_between(grid: &Grid, first: Node, second: Node) -> Option<Direction> {
    Some(if first.layer != second.layer {
        Direction::Via
    } else if first.x != second.x && first.y != second.y {
        let dx = grid.xs[second.x].clone() - grid.xs[first.x].clone();
        let dy = grid.ys[second.y].clone() - grid.ys[first.y].clone();
        match real_abs(&dx).predicate_cmp(&real_abs(&dy))? {
            Ordering::Equal if (first.x < second.x) == (first.y < second.y) => {
                Direction::DiagonalRising
            }
            Ordering::Equal => Direction::DiagonalFalling,
            Ordering::Less | Ordering::Greater => Direction::Arbitrary,
        }
    } else if first.x != second.x {
        Direction::Horizontal
    } else {
        Direction::Vertical
    })
}

/// Number routes and vias independently within each net and restore each resolved via’s
/// physical dimensions, plating and mask.
fn stabilize_solution_ids(
    layout: &PcbLayout,
    solution: &mut RoutingSolution,
    policy: &NegotiatedRoutePolicy,
) {
    let mut route_counts = BTreeMap::<NetId, usize>::new();
    for route in &mut solution.routes {
        let count = route_counts.entry(route.net.clone()).or_default();
        route.id = RouteId::new(format!("negotiated-{}-{}", route.net.as_str(), *count))
            .expect("generated route id is nonempty");
        *count += 1;
    }
    let mut via_counts = BTreeMap::<NetId, usize>::new();
    for via in &mut solution.vias {
        let style = resolved_via_style(layout, &via.net, policy);
        let count = via_counts.entry(via.net.clone()).or_default();
        via.id = ViaId::new(format!("negotiated-{}-via-{}", via.net.as_str(), *count))
            .expect("generated via id is nonempty");
        via.land_diameter.clone_from(&style.land_diameter);
        via.drill_diameter.clone_from(&style.drill_diameter);
        via.plating = style.plating;
        via.mask = style.mask;
        *count += 1;
    }
}

/// Record resolved via manufacturing intent and count emitted semantic vias for each selected
/// net, including nets without transitions.
fn via_style_evidence(
    layout: &PcbLayout,
    selected: &[NetId],
    solution: &RoutingSolution,
    policy: &NegotiatedRoutePolicy,
) -> Vec<NegotiatedViaStyleEvidence> {
    selected
        .iter()
        .map(|net| {
            let style = resolved_via_style(layout, net, policy);
            NegotiatedViaStyleEvidence {
                net: net.clone(),
                style: style.id,
                generated_vias: solution.vias.iter().filter(|via| via.net == *net).count(),
                land_diameter: style.land_diameter,
                drill_diameter: style.drill_diameter,
                plating: style.plating,
                mask: style.mask,
            }
        })
        .collect()
}

/// Exact comparisons used in adaptive mesh synthesis.
#[cfg(test)]
mod grid_tests {
    use super::*;

    /// A strict comparison against this sine addition identity cannot
    /// currently prove the cancellation.
    fn unresolved_zero() -> Real {
        (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin()
    }

    /// Terminal positions can be retained before the router has proved
    /// their order. Building the failure envelope must remain fallible.
    #[test]
    fn unresolved_extent_does_not_panic() {
        let first = Point2::new(Real::zero(), Real::one());
        let second = Point2::new(unresolved_zero(), Real::one());
        assert!(matches!(
            bounds_from_points([&first, &second]),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        ));
    }

    /// A padded edge lies exactly on a pitch boundary. Failure to prove
    /// that fact cannot justify skipping the proposed refinement.
    #[test]
    fn unresolved_pitch_boundary_is_not_no_progress() {
        let point = Point2::new(Real::from(3) + unresolved_zero(), Real::from(3));
        let coarse = [Real::zero(), Real::from(4), Real::from(8)];
        assert_eq!(
            refinement_region_from_bounds(
                &RefinementBounds {
                    min: point.clone(),
                    max: point
                },
                &Point2::new(Real::zero(), Real::zero()),
                &Point2::new(Real::from(8), Real::from(8)),
                &coarse,
                &coarse,
                &Real::one(),
                1,
                16,
            ),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
    }

    /// Supply four active intersections on a single rectangular layer.
    /// The second coordinate on each axis controls the diagonal displacement.
    fn diagonal_grid(x: Real, y: Real) -> Grid {
        let p = |x: i32, y: i32| Point2::new(x.into(), y.into());
        let outline = crate::BoardOutline {
            exterior: vec![p(0, 0), p(4, 0), p(4, 4), p(0, 4)].try_into().unwrap(),
            cutouts: Vec::new(),
        };
        Grid {
            xs: vec![Real::one(), x],
            ys: vec![Real::one(), y],
            layers: vec![TraceLayer(0)],
            boundary: crate::layout::certified_boundary(
                outline.boundary_geometry(PredicatePolicy::STRICT),
            )
            .unwrap(),
            injected_x_coordinates: 0,
            injected_y_coordinates: 0,
            active_planar_nodes: None,
            coarse_planar_nodes: 4,
        }
    }

    /// A hidden rational diagonal has a certified positive length. Pair
    /// evidence and both search cost estimates must accept the same segment.
    #[test]
    fn recover_unsquared_grid_displacements() {
        let angle = Real::new(hyperreal::Rational::fraction(1, 10_000).unwrap()).to_radians();
        let (s, c) = (angle.clone().sin(), angle.cos());
        let step = Real::from(2).powi_i64(-1500).unwrap();
        let high = &s * &s + &c * &c + step.clone();
        let first = Node {
            x: 0,
            y: 0,
            layer: 0,
        };
        let last = Node {
            x: 1,
            y: 1,
            layer: 0,
        };
        let route = NetRoute {
            paths: vec![vec![first, last]],
            ..NetRoute::default()
        };
        let grid = diagonal_grid(high.clone(), high.clone());
        let policy = NegotiatedRoutePolicy::default();
        let length = net_route_planar_length(&route, &grid);
        assert_eq!(length, Ok(step.clone() * Real::from(2).sqrt().unwrap()));
        assert_eq!(grid.euclidean_units(first, last, &policy), Some(1));
        let unresolved = diagonal_grid(high, Real::one() + Real::pi() * step);
        assert_eq!(unresolved.euclidean_units(first, last, &policy), None);
        assert_eq!(
            net_route_planar_length(&route, &unresolved),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
    }

    /// An undecided 45-degree comparison must not authorize an arbitrary
    /// direction. A genuine unequal span remains an arbitrary direction.
    #[test]
    fn unresolved_diagonal_is_not_a_visibility_direction() {
        let mut grid = diagonal_grid(Real::from(2), Real::from(2) + unresolved_zero());
        // Exclude axial candidates so ranking cannot independently reject a tie.
        grid.active_planar_nodes = Some(BTreeSet::from([(0, 0), (1, 1)]));
        let first = Node {
            x: 0,
            y: 0,
            layer: 0,
        };
        assert!(visibility_neighbors(&grid, first, 3).is_none());
        let last = Node {
            x: 1,
            y: 1,
            layer: 0,
        };
        assert_eq!(direction_between(&grid, first, last), None);
        grid.ys[1] = Real::from(3);
        assert_eq!(
            visibility_neighbors(&grid, first, 3),
            Some(vec![(last, Direction::Arbitrary)])
        );
    }

    /// A refused comparison after an initial inversion must leave the
    /// original coordinate representations and multiplicities available.
    #[test]
    fn refused_axis_order_preserves_input() {
        let mut values = vec![Real::from(2), Real::one(), Real::one() + unresolved_zero()];
        let before = values.clone();
        assert_eq!(
            sort_dedup_coordinates(&mut values),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
        assert_eq!(values, before);
        values[2] = Real::one();
        sort_dedup_coordinates(&mut values).unwrap();
        assert_eq!(values, [Real::one(), Real::from(2)]);
    }

    /// A lower Y cannot break an unproved X tie. A proved tie allows
    /// exactly that secondary key, retaining source order on equal minima.
    #[test]
    fn refused_region_order_preserves_input() {
        let region = |x, y: i64, far: i64| NegotiatedGridRefinementRegion {
            min: Point2::new(x, Real::from(y)),
            max: Point2::new(Real::from(far), Real::from(5)),
        };
        let mut values = [
            region(Real::one(), 2, 4),
            region(Real::one() + unresolved_zero(), 1, 5),
            region(Real::one(), 2, 6),
        ];
        let before = values.clone();
        assert_eq!(
            sort_refinement_regions(&mut values),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
        assert_eq!(values, before);
        values[1].min.x = Real::one();
        let mut expected = values.clone();
        expected.swap(0, 1);
        sort_refinement_regions(&mut values).unwrap();
        assert_eq!(values, expected);
    }

    /// The cap cannot resolve a tie in squared distance. Require an
    /// ordering before selecting one of the equal-length axis steps.
    #[test]
    fn refused_visibility_order_blocks_single_and_translated_steps() {
        let mut grid = diagonal_grid(Real::from(2), Real::from(2) + unresolved_zero());
        let start = Node {
            x: 0,
            y: 0,
            layer: 0,
        };
        let up = Node { y: 1, ..start };
        grid.xs.extend([Real::from(5), Real::from(6)]);
        let pair = |positive: Node| PairNodes {
            positive,
            negative: Node {
                x: positive.x + 2,
                ..positive
            },
        };
        let translation = Point2::new(Real::from(4), Real::zero());
        assert!(visibility_neighbors(&grid, start, 1).is_none());
        assert!(pair_visibility_neighbors(&grid, pair(start), &translation, 1).is_none());
        grid.ys[1] = Real::from(2);
        assert_eq!(
            visibility_neighbors(&grid, start, 1),
            Some(vec![(up, Direction::Vertical)])
        );
        assert_eq!(
            pair_visibility_neighbors(&grid, pair(start), &translation, 1),
            Some(vec![(pair(up), Direction::Vertical)])
        );
    }

    /// Snap both ends of a far-away interval on the same fine lattice,
    /// even when the origin is farther away than the state allowance.
    #[test]
    fn snap_far_edges_without_rounding_or_clipping() {
        let value = (Real::from(201) / Real::from(2)).unwrap();
        let base = Real::from(2);
        let pitch = Real::from(3);
        assert_eq!(
            snap_down_to_pitch(&value, &base, &pitch, 4).unwrap(),
            Real::from(98)
        );
        assert_eq!(
            snap_up_to_pitch(&value, &base, &pitch, 4).unwrap(),
            Real::from(101)
        );
    }

    /// A unit abscissa lies inside a long horizontal edge in either
    /// traversal. Its parameter can be too close to zero or one to
    /// separate at fixed precision even with a strict interior hit.
    #[test]
    fn escape_neighborhood_keeps_near_endpoint_crossings() {
        let origin = Point2::new(Real::zero(), Real::zero());
        let scale = Real::from(2).powi_i64(10_000).unwrap();
        let far = Point2::new((Real::pi() + Real::one()) * scale, Real::zero());
        let radius = (Real::one() / Real::from(2)).unwrap();
        for (start, end) in [(&origin, &far), (&far, &origin)] {
            for (y, expected) in [
                (Real::zero(), true),
                (radius.clone(), true),
                (Real::one(), false),
            ] {
                let center = Point2::new(Real::one(), y);
                assert_eq!(
                    segment_touches_manhattan_ball(&center, start, end, &radius),
                    Some(expected)
                );
            }
        }
    }

    /// Pair preparation must distinguish an unknown axis from a proved
    /// oblique displacement before committing to a neckdown.
    #[test]
    fn pair_expansion_preserves_unresolved_axis() {
        let pair = DifferentialPairId::new("dp").unwrap();
        let expand = |x| {
            expanded_pair_centers(
                &pair,
                &Point2::new(Real::zero(), Real::zero()),
                &Point2::new(x, Real::from(2)),
                &Real::from(4),
                &Real::one(),
            )
        };
        assert_eq!(
            expand(unresolved_zero()),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
        assert_eq!(
            expand(Real::one()),
            Err(NegotiatedRouterError::UnsupportedDifferentialPair(pair))
        );
    }

    /// Oversized pitch counts can saturate a queue key, but cannot
    /// silently clip a geometric refinement coordinate.
    #[test]
    fn cost_saturation_does_not_move_refinement_boundaries() {
        let grid = diagonal_grid(Real::from(2), Real::from(2));
        let first = Node {
            x: 0,
            y: 0,
            layer: 0,
        };
        let next = Node { x: 1, ..first };
        let policy = NegotiatedRoutePolicy {
            grid_pitch: Real::from(2).powi_i64(-64).unwrap(),
            maximum_expansions_per_connection: 8,
            ..NegotiatedRoutePolicy::default()
        };
        assert_eq!(grid.euclidean_units(first, next, &policy), Some(u64::MAX));
        assert_eq!(
            snap_up_to_pitch(&Real::one(), &Real::zero(), &policy.grid_pitch, 8),
            Err(NegotiatedRouterError::GridTooLarge)
        );
    }
}
