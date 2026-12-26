//! Deterministic placement proposals from retained PCB constraints.
//!
//! The solver uses conservative axis-aligned bounds around transformed
//! courtyard, body, or pad envelopes. It produces provisional placements.
//! `HyperDrcHandoff` remains the release authority for exact component
//! overlap and board-readiness certification when the `drc` feature is enabled.

use crate::predicate::{RealPredicateExt as _, UndecidedOrder, required_order};
use std::{
    cmp::Ordering,
    collections::{BTreeMap, BTreeSet},
};

use crate::{
    BoardBoundaryGeometry, BoardSide, Circuit, CircuitInstanceId, LandPattern,
    LandPatternGraphicPrimitive, LayerRole, NetId, PadId, PadShape, PcbLayout, PcbPlacement,
    PinRef, PlacementConstraintKind, PlacementResolutionIssue, Real, RouteId,
};
use hypercurve::Classification;
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperpath::TraceLayer;

/// Conservative source used to bound one package during placement search.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlacementEnvelopeSource {
    /// One or more retained courtyard graphics.
    Courtyard,
    /// The retained package-body outline.
    Body,
    /// Copper-pad extents used because no courtyard or body exists.
    Pads,
}

/// Exact physical probe used to score cardinal fanout access at every placed pad.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementPinAccessPolicy {
    /// Exact centerline length tested outward from every pad center.
    pub probe_distance: Real,
    /// Minimum trace width tested, combined with retained net/regional rules by exact maximum.
    pub minimum_trace_width: Real,
    /// Minimum clearance tested, combined with retained net/regional rules by exact maximum.
    pub minimum_clearance: Real,
}

/// One cardinal planar fanout direction.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum PlacementPinAccessDirection {
    /// Decreasing board X.
    NegativeX,
    /// Increasing board X.
    PositiveX,
    /// Decreasing board Y.
    NegativeY,
    /// Increasing board Y.
    PositiveY,
}

/// Exact-predicate result for one layer-local cardinal access probe.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlacementPinAccessStatus {
    /// The complete trace envelope is legal.
    Accessible,
    /// A retained physical or authored-policy constraint blocks the probe.
    Blocked,
    /// Exact geometry could not decide the probe.
    Indeterminate,
}

/// Source-addressable result for one layer-local cardinal access probe.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PlacementPinAccessProbeEvidence {
    /// Physical conductor layer tested.
    pub layer: TraceLayer,
    /// Cardinal direction tested.
    pub direction: PlacementPinAccessDirection,
    /// Exact-predicate outcome.
    pub status: PlacementPinAccessStatus,
}

/// Complete access evidence for one logical/physical placed terminal.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementPinAccessTerminalEvidence {
    /// Logical instance owning the terminal.
    pub instance: CircuitInstanceId,
    /// Logical pin bound to the terminal net.
    pub pin: PinRef,
    /// Physical pad carrying the terminal.
    pub pad: PadId,
    /// Logical net whose route rules govern the probe.
    pub net: NetId,
    /// Exact board-space pad center.
    pub center: Point2,
    /// Deterministically ordered layer/direction outcomes.
    pub probes: Vec<PlacementPinAccessProbeEvidence>,
}

/// Structural reason a pin-access audit could not evaluate every terminal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PlacementPinAccessIssue {
    /// The fixed via inventory could not be produced within its resource allowance.
    Stitching(
        /// Grid limit or original solver denial.
        crate::ZoneStitchingError,
    ),
    /// Probe distance, width, or clearance was structurally invalid.
    InvalidPolicy,
    /// A required strict dimension comparison failed before probing terminals.
    UndecidedPolicy {
        /// Policy field whose sign is unresolved.
        field: &'static str,
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage.
        stage: hyperlimit::Escalation,
    },
    /// Circuit or layout routing handoff was invalid.
    InvalidProblem,
    /// The exact board-boundary carrier could not be built.
    InvalidBoardBoundary(
        /// Original PCB boundary failure.
        crate::BoardBoundaryGeometryError,
    ),
    /// Existing curved copper cannot enter the current fixed-obstacle model.
    UnsupportedFixedRoute(
        /// Route whose curve prevents a complete obstacle audit.
        RouteId,
    ),
}

/// Aggregate exact pin-access cost used by placement ranking.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct PlacementPinAccessScore {
    /// Terminals with neither accessible nor indeterminate probes, including empty lists.
    pub fully_blocked_terminals: usize,
    /// Decided blocked layer/direction probes.
    pub blocked_probes: usize,
    /// Decided accessible layer/direction probes.
    pub accessible_probes: usize,
    /// Probes whose exact predicates were indeterminate.
    pub indeterminate_probes: usize,
    /// Whether setup succeeded. Individual probes can still be indeterminate.
    pub evaluation_complete: bool,
}

/// Detailed exact access audit over every mapped placed terminal.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementPinAccessReport {
    /// Retained audit policy.
    pub policy: PlacementPinAccessPolicy,
    /// Source-addressable terminal evidence.
    pub terminals: Vec<PlacementPinAccessTerminalEvidence>,
    /// Structural setup failures.
    pub issues: Vec<PlacementPinAccessIssue>,
}

impl PlacementPinAccessReport {
    /// Count probe outcomes and terminals without a possible exit. Check both
    /// setup completion and the indeterminate count before ranking candidates.
    pub fn score(&self) -> PlacementPinAccessScore {
        let mut score = PlacementPinAccessScore {
            evaluation_complete: self.issues.is_empty(),
            ..PlacementPinAccessScore::default()
        };
        for terminal in &self.terminals {
            let mut accessible = 0_usize;
            let mut indeterminate = 0_usize;
            for probe in &terminal.probes {
                match probe.status {
                    PlacementPinAccessStatus::Accessible => {
                        accessible += 1;
                        score.accessible_probes += 1;
                    }
                    PlacementPinAccessStatus::Blocked => score.blocked_probes += 1,
                    PlacementPinAccessStatus::Indeterminate => {
                        indeterminate += 1;
                        score.indeterminate_probes += 1;
                    }
                }
            }
            if accessible == 0 && indeterminate == 0 {
                score.fully_blocked_terminals += 1;
            }
        }
        score
    }
}

/// Search policy for deterministic component placement.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementSolvePolicy {
    /// Exact spacing between candidate origins.
    pub grid_pitch: Real,
    /// Exact conservative clearance between same-side placement envelopes.
    pub clearance: Real,
    /// Limit on placements tested per component, counting the original.
    /// Also bounds the prefix of distinct orientations retained for the grid.
    /// Inspecting input lists, arithmetic and storage have no total bound here.
    pub max_candidates_per_component: usize,
    /// Reconsider legal authored origins instead of only repairing collisions.
    ///
    /// When false, a legal authored origin is preserved. When true, every
    /// bounded candidate participates in the connectivity/displacement score.
    pub optimize_legal_authored_positions: bool,
    /// Prefer candidates whose logical-net routing boxes overlap less.
    ///
    /// The score estimates congestion. Detailed routing must establish feasibility.
    pub minimize_routing_congestion: bool,
    /// Optional exact Manhattan radius inside which same-side origins
    /// accumulate local density pressure.
    ///
    /// `None` disables density scoring. The radius uses the layout's authored
    /// length unit and must be strictly positive when present.
    pub density_radius: Option<Real>,
    /// Optional cardinal pad-access feedback for the original and scored alternatives.
    pub pin_access: Option<PlacementPinAccessPolicy>,
}

impl Default for PlacementSolvePolicy {
    /// Use a unit grid, zero extra clearance and up to 100,000 candidates
    /// per component. Preserve legal placements and disable optional scores.
    fn default() -> Self {
        Self {
            grid_pitch: Real::one(),
            clearance: Real::zero(),
            max_candidates_per_component: 100_000,
            optimize_legal_authored_positions: false,
            minimize_routing_congestion: false,
            density_radius: None,
            pin_access: None,
        }
    }
}

/// Exact lexicographic cost retained for one placement proposal.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementCandidateScore {
    /// Exact global cardinal pad-access cost after applying this candidate.
    pub pin_access: PlacementPinAccessScore,
    /// Exact overlap pressure between distinct logical-net routing boxes.
    pub routing_congestion: Real,
    /// Exact same-side origin pressure inside the authored density radius.
    pub density_pressure: Real,
    /// Sum of Manhattan pad-to-pad distances for shared logical nets.
    pub connectivity_length: Real,
    /// Squared origin displacement from the authored/resolved position.
    pub displacement_squared: Real,
    /// Number of authored rotation/side attributes changed.
    pub orientation_changes: u8,
}

/// One deterministic movement accepted by the placement solver.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementMove {
    /// Logical instance moved.
    pub instance: CircuitInstanceId,
    /// Authored/resolved origin before collision search.
    pub from: Point2,
    /// Accepted origin after the checks against the current blockers.
    pub to: Point2,
    /// Authored/resolved exact rotation.
    pub from_rotation_degrees: Real,
    /// Accepted exact rotation.
    pub to_rotation_degrees: Real,
    /// Authored/resolved physical side.
    pub from_side: BoardSide,
    /// Accepted physical side.
    pub to_side: BoardSide,
    /// Envelope source used during search.
    pub envelope_source: PlacementEnvelopeSource,
    /// Total candidates tested for this component, including any after the winner.
    pub candidates_tested: usize,
    /// Cost at the authored/resolved origin, even when it was geometrically illegal.
    pub authored_score: PlacementCandidateScore,
    /// Cost of the accepted candidate.
    pub accepted_score: PlacementCandidateScore,
}

/// Explicit limitation or failure produced during placement search.
#[derive(Clone, Debug, PartialEq)]
pub enum PlacementSolveIssue {
    /// Structural validation of the board against the circuit failed.
    InvalidLayout,
    /// The exact board-boundary query carrier could not be constructed.
    InvalidBoardBoundary(
        /// Original PCB boundary failure.
        crate::BoardBoundaryGeometryError,
    ),
    /// The search pitch must be structurally positive.
    NonPositiveGridPitch,
    /// Clearance must be structurally non-negative.
    NegativeClearance,
    /// At least one candidate must be permitted.
    ZeroCandidateLimit,
    /// An enabled density radius must be structurally positive.
    NonPositiveDensityRadius,
    /// An enabled pin-access probe distance must be structurally positive.
    NonPositivePinAccessProbeDistance,
    /// An enabled pin-access trace width must be structurally positive.
    NonPositivePinAccessTraceWidth,
    /// An enabled pin-access clearance must be structurally non-negative.
    NegativePinAccessClearance,
    /// A required exact policy sign could not be decided.
    IndeterminatePolicy(
        /// Field path relative to the solve policy, including any pin access prefix.
        String,
    ),
    /// Structural pin-access audit setup failed.
    PinAccess(
        /// Original issue from the final board-wide audit.
        PlacementPinAccessIssue,
    ),
    /// One final terminal retained exact-predicate uncertainty.
    IndeterminatePinAccess {
        /// Logical instance owning the terminal.
        instance: CircuitInstanceId,
        /// Logical pin bound to the terminal net.
        pin: PinRef,
        /// Physical pad carrying the terminal.
        pad: PadId,
        /// Number of indeterminate layer/direction probes.
        probes: usize,
    },
    /// Existing exact placement constraints could not be resolved.
    ConstraintResolution(
        /// Unresolved equation, violated restriction or refused comparison.
        PlacementResolutionIssue,
    ),
    /// Strict comparisons could not establish the local or transformed envelope.
    IndeterminateEnvelope(
        /// Component whose bounds are unavailable for collision checks.
        CircuitInstanceId,
    ),
    /// The selected pad has too few polygon vertices or inadmissible dimensions.
    InvalidPadEnvelope {
        /// Component using the pad fallback.
        instance: CircuitInstanceId,
        /// Pad whose dimensions preclude a conservative bound.
        pad: PadId,
    },
    /// No courtyard, body, or pad envelope was available.
    MissingEnvelope(
        /// Component with no usable geometry in its footprint.
        CircuitInstanceId,
    ),
    /// A fixed/relative placement envelope extends outside the board bounds.
    LockedOutsideBoard(
        /// Locked component whose authored orientation failed containment.
        CircuitInstanceId,
    ),
    /// Two fixed/relative same-side envelopes collide.
    LockedCollision {
        /// Earlier locked component occupying the disputed space.
        first: CircuitInstanceId,
        /// Component colliding at its authored orientation.
        second: CircuitInstanceId,
    },
    /// No legal candidate was found within the bounded deterministic search.
    NoCandidate {
        /// Component without an accepted proposal.
        instance: CircuitInstanceId,
        /// Tried placements including the original, up to the policy limit.
        candidates_tested: usize,
    },
    /// A candidate could not be classified against an authored restriction.
    UndecidedConstraint {
        /// Component being tried, which may be either distance anchor.
        instance: CircuitInstanceId,
        /// Authored rule requiring the comparison.
        constraint: crate::PlacementConstraintId,
        /// Arithmetic refinement needed by the strict predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage.
        stage: hyperlimit::Escalation,
    },
    /// No separating axis was proved and a same-side clearance test was undecided.
    UndecidedClearance {
        /// Candidate whose package envelope was tested.
        instance: CircuitInstanceId,
        /// Other package participating in the comparison.
        other: CircuitInstanceId,
        /// Refinement needed to establish separation or collision.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage.
        stage: hyperlimit::Escalation,
    },
    /// The board query rejected the candidate box or failed during classification.
    BoardQueryFailed {
        /// Component whose transformed box was queried.
        instance: CircuitInstanceId,
        /// Original rejection or geometry failure.
        source: crate::BoardBoundaryGeometryError,
    },
    /// A board containment or grid extent comparison was undecided.
    IndeterminateBoardContainment {
        /// Component whose trial could not be classified against the board.
        instance: CircuitInstanceId,
        /// Grid ordering refusal or the reason returned by the board query.
        reason: hypercurve::UncertaintyReason,
    },
    /// A candidate orientation or exact score could not be established or ranked.
    IndeterminateCandidateScore(
        /// Component whose orientation, cost or relative ranking was undecided.
        CircuitInstanceId,
    ),
}

/// Provisional placement with accepted changes and search diagnostics.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementSolveReport {
    /// Placements in authored order after exact constraints and collision search.
    pub placements: Vec<PcbPlacement>,
    /// Accepted moves, including changes of orientation alone. Locked origins
    /// are processed first, then movable ones, each in authored order.
    pub moves: Vec<PlacementMove>,
    /// Policy, constraint, envelope, or search failures.
    pub issues: Vec<PlacementSolveIssue>,
    /// Final source-addressable pin-access evidence when requested.
    pub pin_access: Option<PlacementPinAccessReport>,
}

impl PlacementSolveReport {
    /// True when every placement received a bounded collision-free proposal.
    pub fn is_solved(&self) -> bool {
        self.issues.is_empty()
    }

    /// Copy the proposals onto a clone of the input board. This replaces all
    /// placements even if issues remain. Check [`Self::is_solved`] and use
    /// the same source layout before relying on the result.
    pub fn apply_to(&self, source: &PcbLayout) -> PcbLayout {
        let mut solved = source.clone();
        solved.placements.clone_from(&self.placements);
        solved
    }
}

/// Axis-aligned closed coordinate ranges in one footprint or board frame.
#[derive(Clone, Debug)]
struct Bounds {
    /// Leftmost included coordinate.
    min_x: Real,
    /// Lowest included coordinate.
    min_y: Real,
    /// Rightmost included coordinate.
    max_x: Real,
    /// Highest included coordinate.
    max_y: Real,
}

impl Bounds {
    /// Enclose all points. Empty input or an undecided extremum returns `None`.
    fn from_points(points: impl IntoIterator<Item = Point2>) -> Option<Self> {
        let mut points = points.into_iter();
        let first = points.next()?;
        let mut bounds = Self {
            min_x: first.x.clone(),
            min_y: first.y.clone(),
            max_x: first.x,
            max_y: first.y,
        };
        for point in points {
            match point.x.predicate_cmp(&bounds.min_x) {
                Some(Ordering::Less) => bounds.min_x = point.x.clone(),
                Some(_) => {}
                None => return None,
            }
            match point.y.predicate_cmp(&bounds.min_y) {
                Some(Ordering::Less) => bounds.min_y = point.y.clone(),
                Some(_) => {}
                None => return None,
            }
            match point.x.predicate_cmp(&bounds.max_x) {
                Some(Ordering::Greater) => bounds.max_x = point.x.clone(),
                Some(_) => {}
                None => return None,
            }
            match point.y.predicate_cmp(&bounds.max_y) {
                Some(Ordering::Greater) => bounds.max_y = point.y,
                Some(_) => {}
                None => return None,
            }
        }
        Some(bounds)
    }

    /// Extend each limit to include the other box. Discard the result on
    /// `None` because an undecided comparison can leave a partial update.
    fn include(&mut self, other: &Self) -> Option<()> {
        match other.min_x.predicate_cmp(&self.min_x) {
            Some(Ordering::Less) => self.min_x.clone_from(&other.min_x),
            Some(_) => {}
            None => return None,
        }
        match other.min_y.predicate_cmp(&self.min_y) {
            Some(Ordering::Less) => self.min_y.clone_from(&other.min_y),
            Some(_) => {}
            None => return None,
        }
        match other.max_x.predicate_cmp(&self.max_x) {
            Some(Ordering::Greater) => self.max_x.clone_from(&other.max_x),
            Some(_) => {}
            None => return None,
        }
        match other.max_y.predicate_cmp(&self.max_y) {
            Some(Ordering::Greater) => self.max_y.clone_from(&other.max_y),
            Some(_) => {}
            None => return None,
        }
        Some(())
    }

    /// Move all four sides outward by the same supplied half-stroke width.
    fn expanded(&self, amount: &Real) -> Self {
        Self {
            min_x: self.min_x.clone() - amount.clone(),
            min_y: self.min_y.clone() - amount.clone(),
            max_x: self.max_x.clone() + amount.clone(),
            max_y: self.max_y.clone() + amount.clone(),
        }
    }

    /// A gap at least as wide as the clearance along either axis separates
    /// the boxes. Keep the first refusal only if no direction proves a gap.
    fn collides(&self, other: &Self, clearance: &Real) -> Result<bool, UndecidedOrder> {
        crate::layout::orders_hold(
            [
                (&(&self.max_x + clearance), &other.min_x),
                (&(&other.max_x + clearance), &self.min_x),
                (&(&self.max_y + clearance), &other.min_y),
                (&(&other.max_y + clearance), &self.min_y),
            ],
            Ordering::is_gt,
        )
    }
}

impl PcbLayout {
    /// Resolve origin equations and search for same-side clearance using
    /// rectangular envelopes. Fixed and relative participants keep their
    /// origins but can change orientation. Process them first, then try each
    /// remaining original placement before a row-major grid. The exterior
    /// bounds delimit the grid. The full boundary including cutouts tests
    /// each candidate box. Optional scoring can move a legal placement.
    /// Distances to peers use the latest accepted face, angle and origin.
    /// Each component retains its first geometric trial failure and reports
    /// unresolved ranking separately. Later proposals remain provisional.
    ///
    /// A structural route refusal keeps its cause and stops the search before any move.
    /// The search is greedy and keeps the earlier candidate on tied costs.
    /// A missing candidate within the limit does not prove infeasibility.
    /// Check [`PlacementSolveReport::issues`] even if some moves succeeded.
    /// Recheck physical geometry and clearance through HyperDRC before release.
    pub fn solve_placement(
        &self,
        circuit: &Circuit,
        policy: &PlacementSolvePolicy,
    ) -> PlacementSolveReport {
        let mut report = PlacementSolveReport {
            placements: self.placements.clone(),
            moves: Vec::new(),
            issues: Vec::new(),
            pin_access: None,
        };
        let validation = self.validate(circuit);
        if !validation.is_valid() {
            for issue in validation.into_placement_issues() {
                match issue {
                    PlacementResolutionIssue::InvalidLayout => {
                        report.issues.push(PlacementSolveIssue::InvalidLayout)
                    }
                    PlacementResolutionIssue::PadGeometry(problem) => {
                        // Preserve each affected instance for proved envelope defects.
                        // Keep unresolved, drill and unplaced failures in their original form.
                        let before = report.issues.len();
                        if matches!(
                            problem.error,
                            crate::PadGeometryError::NonPositive(
                                crate::PadDimension::Width
                                    | crate::PadDimension::Height
                                    | crate::PadDimension::Diameter
                            ) | crate::PadGeometryError::CornerRadius
                                | crate::PadGeometryError::TooFewVertices
                        ) {
                            for placement in &self.placements {
                                if placement.land_pattern == problem.land_pattern {
                                    report.issues.push(PlacementSolveIssue::InvalidPadEnvelope {
                                        instance: placement.instance.clone(),
                                        pad: problem.pad.clone(),
                                    });
                                }
                            }
                        }
                        if before == report.issues.len() {
                            report
                                .issues
                                .push(PlacementSolveIssue::ConstraintResolution(
                                    PlacementResolutionIssue::PadGeometry(problem),
                                ));
                        }
                    }
                    other => report
                        .issues
                        .push(PlacementSolveIssue::ConstraintResolution(other)),
                }
            }
            return report;
        }
        match policy.grid_pitch.predicate_sign() {
            Some(hyperreal::RealSign::Positive) => {}
            Some(_) => report
                .issues
                .push(PlacementSolveIssue::NonPositiveGridPitch),
            None => report.issues.push(PlacementSolveIssue::IndeterminatePolicy(
                "grid_pitch".into(),
            )),
        }
        match policy.clearance.predicate_sign() {
            Some(hyperreal::RealSign::Zero | hyperreal::RealSign::Positive) => {}
            Some(hyperreal::RealSign::Negative) => {
                report.issues.push(PlacementSolveIssue::NegativeClearance);
            }
            None => report
                .issues
                .push(PlacementSolveIssue::IndeterminatePolicy("clearance".into())),
        }
        if policy.max_candidates_per_component == 0 {
            report.issues.push(PlacementSolveIssue::ZeroCandidateLimit);
        }
        if let Some(radius) = &policy.density_radius {
            match radius.predicate_sign() {
                Some(hyperreal::RealSign::Positive) => {}
                Some(_) => report
                    .issues
                    .push(PlacementSolveIssue::NonPositiveDensityRadius),
                None => report.issues.push(PlacementSolveIssue::IndeterminatePolicy(
                    "density_radius".into(),
                )),
            }
        }
        if let Some(pin_access) = &policy.pin_access {
            match pin_access.probe_distance.predicate_sign() {
                Some(hyperreal::RealSign::Positive) => {}
                Some(_) => report
                    .issues
                    .push(PlacementSolveIssue::NonPositivePinAccessProbeDistance),
                None => report.issues.push(PlacementSolveIssue::IndeterminatePolicy(
                    "pin_access.probe_distance".into(),
                )),
            }
            match pin_access.minimum_trace_width.predicate_sign() {
                Some(hyperreal::RealSign::Positive) => {}
                Some(_) => report
                    .issues
                    .push(PlacementSolveIssue::NonPositivePinAccessTraceWidth),
                None => report.issues.push(PlacementSolveIssue::IndeterminatePolicy(
                    "pin_access.minimum_trace_width".into(),
                )),
            }
            match pin_access.minimum_clearance.predicate_sign() {
                Some(hyperreal::RealSign::Zero | hyperreal::RealSign::Positive) => {}
                Some(hyperreal::RealSign::Negative) => report
                    .issues
                    .push(PlacementSolveIssue::NegativePinAccessClearance),
                None => report.issues.push(PlacementSolveIssue::IndeterminatePolicy(
                    "pin_access.minimum_clearance".into(),
                )),
            }
        }
        if !report.issues.is_empty() {
            return report;
        }

        let resolved = self.resolve_placement_constraints(circuit);
        let hard_constraint_issues = resolved
            .issues
            .iter()
            .filter(|issue| {
                matches!(
                    issue,
                    PlacementResolutionIssue::InvalidLayout
                        | PlacementResolutionIssue::PadGeometry(_)
                        | PlacementResolutionIssue::Dimension(_)
                        | PlacementResolutionIssue::RouteGeometry(_)
                        | PlacementResolutionIssue::RelativeCycle(_)
                )
            })
            .cloned()
            .collect::<Vec<_>>();
        if !hard_constraint_issues.is_empty() {
            report.placements = resolved.placements;
            report.issues.extend(
                hard_constraint_issues
                    .into_iter()
                    .map(PlacementSolveIssue::ConstraintResolution),
            );
            return report;
        }
        report.placements = resolved.placements;

        let (board_boundary, (board_min, board_max)) = match crate::layout::certified_boundary(
            self.outline.boundary_geometry(PredicatePolicy::STRICT),
        )
        .and_then(|boundary| {
            let bounds = boundary.exterior_bounds()?;
            Ok((boundary, bounds))
        }) {
            Ok(pair) => pair,
            Err(error) => {
                report
                    .issues
                    .push(PlacementSolveIssue::InvalidBoardBoundary(error));
                return report;
            }
        };
        let board_bounds = Bounds {
            min_x: board_min.x,
            min_y: board_min.y,
            max_x: board_max.x,
            max_y: board_max.y,
        };
        let patterns = self
            .land_patterns
            .iter()
            .map(|pattern| (&pattern.id, pattern))
            .collect::<BTreeMap<_, _>>();
        let mut local_envelopes = BTreeMap::new();
        for placement in &report.placements {
            let Some(pattern) = patterns.get(&placement.land_pattern) else {
                continue;
            };
            match local_envelope(pattern, &placement.instance) {
                Ok(envelope) => {
                    local_envelopes.insert(placement.instance.clone(), envelope);
                }
                Err(issue) => report.issues.push(issue),
            }
        }

        let mut locked = BTreeSet::new();
        for constraint in &self.placement_constraints {
            match &constraint.kind {
                PlacementConstraintKind::Fixed { instance, .. } => {
                    locked.insert(instance.clone());
                }
                PlacementConstraintKind::Relative {
                    instance, anchor, ..
                } => {
                    locked.insert(instance.clone());
                    locked.insert(anchor.clone());
                }
                PlacementConstraintKind::AlignX { .. }
                | PlacementConstraintKind::AlignY { .. }
                | PlacementConstraintKind::Within { .. }
                | PlacementConstraintKind::WithinDistance { .. }
                | PlacementConstraintKind::AllowedRotations { .. }
                | PlacementConstraintKind::AllowedSides { .. } => {}
            }
        }

        // Only the transforms change. Look up the latest complete placement
        // by its stable slot, including earlier changes of angle or face.
        let indices = self
            .placements
            .iter()
            .enumerate()
            .map(|(index, p)| (&p.instance, index))
            .collect::<BTreeMap<_, _>>();
        let mut occupied = Vec::<(CircuitInstanceId, BoardSide, Bounds)>::new();
        for index in 0..report.placements.len() {
            if !locked.contains(&report.placements[index].instance) {
                continue;
            }
            let authored = report.placements[index].clone();
            let instance = authored.instance.clone();
            let Some((local, source)) = local_envelopes.get(&instance) else {
                continue;
            };
            let Some(authored_score) = candidate_score(
                self,
                circuit,
                &authored,
                &authored,
                &report.placements,
                policy,
            ) else {
                report
                    .issues
                    .push(PlacementSolveIssue::IndeterminateCandidateScore(
                        instance.clone(),
                    ));
                continue;
            };
            let sides = allowed_sides(self, &instance, authored.side);
            let alternatives = orientation_choices(self, &authored, &sides, true).map(|result| {
                result.map(|(rotation, side)| PcbPlacement {
                    rotation_degrees: rotation.clone(),
                    side,
                    ..authored.clone()
                })
            });
            let candidates = std::iter::once(Ok(authored.clone())).chain(alternatives);
            let mut accepted: Option<(PcbPlacement, Bounds, PlacementCandidateScore)> = None;
            let mut tested = 0_usize;
            let mut geometry_issue = None;
            let mut indeterminate_score = false;
            for candidate in candidates.take(policy.max_candidates_per_component) {
                let Ok(candidate) = candidate else {
                    indeterminate_score = true;
                    break;
                };
                tested += 1;
                let Some(same_as_authored) = placements_equal(&candidate, &authored) else {
                    indeterminate_score = true;
                    continue;
                };
                let Some(bounds) = transformed_bounds(local, &candidate) else {
                    geometry_issue.get_or_insert_with(|| {
                        PlacementSolveIssue::IndeterminateEnvelope(instance.clone())
                    });
                    continue;
                };
                match candidate_allowed(
                    self,
                    &board_boundary,
                    &candidate,
                    |id| indices.get(id).map(|&i| &report.placements[i]),
                    &bounds,
                    &occupied,
                    &policy.clearance,
                ) {
                    Ok(true) => {
                        let Some(score) = candidate_score(
                            self,
                            circuit,
                            &candidate,
                            &authored,
                            &report.placements,
                            policy,
                        ) else {
                            indeterminate_score = true;
                            continue;
                        };
                        if same_as_authored && !policy.optimize_legal_authored_positions {
                            accepted = Some((candidate, bounds, score));
                            break;
                        }
                        match &accepted {
                            None => accepted = Some((candidate, bounds, score)),
                            Some((_, _, best_score)) => {
                                match compare_candidate_scores(&score, best_score) {
                                    Some(Ordering::Less) => {
                                        accepted = Some((candidate, bounds, score));
                                    }
                                    Some(Ordering::Equal | Ordering::Greater) => {}
                                    None => indeterminate_score = true,
                                }
                            }
                        }
                    }
                    Ok(false) => {}
                    Err(issue) => {
                        geometry_issue.get_or_insert(issue);
                    }
                }
            }
            report.issues.extend(geometry_issue);
            if indeterminate_score {
                report
                    .issues
                    .push(PlacementSolveIssue::IndeterminateCandidateScore(
                        instance.clone(),
                    ));
            }
            let Some((candidate, bounds, accepted_score)) = accepted else {
                let Some(authored_bounds) = transformed_bounds(local, &authored) else {
                    report
                        .issues
                        .push(PlacementSolveIssue::IndeterminateEnvelope(instance.clone()));
                    continue;
                };
                if envelope_inside_board(&authored_bounds, &board_boundary, &instance) == Ok(false)
                {
                    report
                        .issues
                        .push(PlacementSolveIssue::LockedOutsideBoard(instance));
                } else if let Some((other, _, _)) = occupied.iter().find(|(_, side, bounds)| {
                    *side == authored.side
                        && authored_bounds.collides(bounds, &policy.clearance) == Ok(true)
                }) {
                    report.issues.push(PlacementSolveIssue::LockedCollision {
                        first: other.clone(),
                        second: instance,
                    });
                } else {
                    report.issues.push(PlacementSolveIssue::NoCandidate {
                        instance,
                        candidates_tested: tested,
                    });
                }
                continue;
            };
            if placements_equal(&candidate, &authored) == Some(false) {
                report.moves.push(PlacementMove {
                    instance: instance.clone(),
                    from: authored.position,
                    to: candidate.position.clone(),
                    from_rotation_degrees: authored.rotation_degrees,
                    to_rotation_degrees: candidate.rotation_degrees.clone(),
                    from_side: authored.side,
                    to_side: candidate.side,
                    envelope_source: *source,
                    candidates_tested: tested,
                    authored_score,
                    accepted_score,
                });
            }
            occupied.push((instance, candidate.side, bounds));
            report.placements[index] = candidate;
        }

        'placements: for index in 0..report.placements.len() {
            if locked.contains(&report.placements[index].instance) {
                continue;
            }
            let instance = report.placements[index].instance.clone();
            let authored = report.placements[index].clone();
            let Some((local, source)) = local_envelopes.get(&instance) else {
                continue;
            };
            let mut tested = 0_usize;
            let mut accepted: Option<(PcbPlacement, Bounds, PlacementCandidateScore)> = None;
            let mut geometry_issue = None;
            let mut indeterminate_score = false;

            let Some(authored_bounds) = transformed_bounds(local, &authored) else {
                report
                    .issues
                    .push(PlacementSolveIssue::IndeterminateEnvelope(instance.clone()));
                continue;
            };
            let mut blockers = occupied.clone();
            for future in report.placements.iter().skip(index + 1) {
                let Some((future_local, _)) = local_envelopes.get(&future.instance) else {
                    continue;
                };
                let Some(future_bounds) = transformed_bounds(future_local, future) else {
                    report
                        .issues
                        .push(PlacementSolveIssue::IndeterminateEnvelope(
                            future.instance.clone(),
                        ));
                    continue 'placements;
                };
                if future.side != authored.side
                    || authored_bounds.collides(&future_bounds, &policy.clearance) != Ok(true)
                {
                    blockers.push((future.instance.clone(), future.side, future_bounds));
                }
            }
            let Some(authored_score) = candidate_score(
                self,
                circuit,
                &authored,
                &authored,
                &report.placements,
                policy,
            ) else {
                report
                    .issues
                    .push(PlacementSolveIssue::IndeterminateCandidateScore(
                        instance.clone(),
                    ));
                continue;
            };
            tested += 1;
            match candidate_allowed(
                self,
                &board_boundary,
                &authored,
                |id| indices.get(id).map(|&i| &report.placements[i]),
                &authored_bounds,
                &blockers,
                &policy.clearance,
            ) {
                Ok(true) => {
                    accepted = Some((authored.clone(), authored_bounds, authored_score.clone()));
                    if !policy.optimize_legal_authored_positions {
                        report.placements[index] = authored.clone();
                        occupied.push((instance, authored.side, accepted.unwrap().1));
                        continue;
                    }
                }
                Ok(false) => {}
                Err(issue) => {
                    geometry_issue.get_or_insert(issue);
                }
            }

            let sides = allowed_sides(self, &instance, authored.side);
            // Cache only the orientations reached at the first grid point.
            // Later points reuse them in the same order, even when that
            // first point coincided with the already tested original.
            let mut alternatives = orientation_choices(self, &authored, &sides, false).peekable();
            let mut choices = Vec::new();
            let mut y = board_bounds.min_y.clone();
            'rows: while tested < policy.max_candidates_per_component
                && (!choices.is_empty() || alternatives.peek().is_some())
            {
                match y.predicate_le(&board_bounds.max_y) {
                    Some(true) => {}
                    Some(_) => break,
                    None => {
                        geometry_issue.get_or_insert_with(|| {
                            PlacementSolveIssue::IndeterminateBoardContainment {
                                instance: instance.clone(),
                                reason: hypercurve::UncertaintyReason::Ordering,
                            }
                        });
                        break;
                    }
                }
                let mut x = board_bounds.min_x.clone();
                while tested < policy.max_candidates_per_component {
                    match x.predicate_le(&board_bounds.max_x) {
                        Some(true) => {}
                        Some(_) => break,
                        None => {
                            geometry_issue.get_or_insert_with(|| {
                                PlacementSolveIssue::IndeterminateBoardContainment {
                                    instance: instance.clone(),
                                    reason: hypercurve::UncertaintyReason::Ordering,
                                }
                            });
                            break 'rows;
                        }
                    }
                    let position = Point2::new(x.clone(), y.clone());
                    x += policy.grid_pitch.clone();
                    for index in 0.. {
                        if tested >= policy.max_candidates_per_component {
                            break 'rows;
                        }
                        if index == choices.len() {
                            let Some(choice) = alternatives.next() else {
                                break;
                            };
                            choices.push(choice);
                        }
                        let Ok((rotation, side)) = choices[index] else {
                            indeterminate_score = true;
                            break 'rows;
                        };
                        let mut candidate = authored.clone();
                        candidate.position.clone_from(&position);
                        candidate.rotation_degrees.clone_from(rotation);
                        candidate.side = side;
                        match placements_equal(&candidate, &authored) {
                            Some(true) => continue,
                            Some(false) => {}
                            None => {
                                indeterminate_score = true;
                                continue;
                            }
                        }
                        tested += 1;
                        let Some(bounds) = transformed_bounds(local, &candidate) else {
                            geometry_issue.get_or_insert_with(|| {
                                PlacementSolveIssue::IndeterminateEnvelope(instance.clone())
                            });
                            continue;
                        };
                        match candidate_allowed(
                            self,
                            &board_boundary,
                            &candidate,
                            |id| indices.get(id).map(|&i| &report.placements[i]),
                            &bounds,
                            &blockers,
                            &policy.clearance,
                        ) {
                            Ok(true) => {
                                let Some(score) = candidate_score(
                                    self,
                                    circuit,
                                    &candidate,
                                    &authored,
                                    &report.placements,
                                    policy,
                                ) else {
                                    indeterminate_score = true;
                                    continue;
                                };
                                match &accepted {
                                    None => accepted = Some((candidate, bounds, score)),
                                    Some((_, _, best_score)) => {
                                        match compare_candidate_scores(&score, best_score) {
                                            Some(Ordering::Less) => {
                                                accepted = Some((candidate, bounds, score));
                                            }
                                            Some(Ordering::Equal | Ordering::Greater) => {}
                                            None => indeterminate_score = true,
                                        }
                                    }
                                }
                            }
                            Ok(false) => {}
                            Err(issue) => {
                                geometry_issue.get_or_insert(issue);
                            }
                        }
                    }
                }
                if tested >= policy.max_candidates_per_component {
                    break;
                }
                y += policy.grid_pitch.clone();
            }

            report.issues.extend(geometry_issue);
            if indeterminate_score {
                report
                    .issues
                    .push(PlacementSolveIssue::IndeterminateCandidateScore(
                        instance.clone(),
                    ));
            }
            let Some((position, bounds, accepted_score)) = accepted else {
                report.issues.push(PlacementSolveIssue::NoCandidate {
                    instance,
                    candidates_tested: tested,
                });
                continue;
            };
            if placements_equal(&position, &authored) == Some(false) {
                report.moves.push(PlacementMove {
                    instance: instance.clone(),
                    from: authored.position.clone(),
                    to: position.position.clone(),
                    from_rotation_degrees: authored.rotation_degrees.clone(),
                    to_rotation_degrees: position.rotation_degrees.clone(),
                    from_side: authored.side,
                    to_side: position.side,
                    envelope_source: *source,
                    candidates_tested: tested,
                    authored_score,
                    accepted_score,
                });
            }
            occupied.push((instance, position.side, bounds));
            report.placements[index] = position;
        }
        let certified = report.apply_to(self).resolve_placement_constraints(circuit);
        report.issues.extend(
            certified
                .issues
                .into_iter()
                .map(PlacementSolveIssue::ConstraintResolution),
        );
        if let Some(policy) = &policy.pin_access {
            let solved = report.apply_to(self);
            let pin_access = solved.placement_pin_access(circuit, policy);
            report.issues.extend(
                pin_access
                    .issues
                    .iter()
                    .cloned()
                    .map(PlacementSolveIssue::PinAccess),
            );
            report
                .issues
                .extend(pin_access.terminals.iter().filter_map(|terminal| {
                    let probes = terminal
                        .probes
                        .iter()
                        .filter(|probe| probe.status == PlacementPinAccessStatus::Indeterminate)
                        .count();
                    (probes != 0).then(|| PlacementSolveIssue::IndeterminatePinAccess {
                        instance: terminal.instance.clone(),
                        pin: terminal.pin.clone(),
                        pad: terminal.pad.clone(),
                        probes,
                    })
                }));
            report.pin_access = Some(pin_access);
        }
        report
    }

    /// Probe mapped terminals in cardinal directions. Distance and width must
    /// be positive and clearance nonnegative. Inspect setup issues before
    /// reading probe evidence. A successful probe covers just its local span.
    pub fn placement_pin_access(
        &self,
        circuit: &Circuit,
        policy: &PlacementPinAccessPolicy,
    ) -> PlacementPinAccessReport {
        crate::autoroute::placement_pin_access_report(self, circuit, policy)
    }
}

/// Test same-side separation, board containment and the restrictions that
/// involve this candidate. Read each peer's complete current transform from
/// the search report. Alignment uses the first other origin as a target,
/// with the full group checked again on the final proposal.
fn candidate_allowed<'a>(
    layout: &PcbLayout,
    board_boundary: &BoardBoundaryGeometry,
    candidate: &'a PcbPlacement,
    peer: impl Fn(&CircuitInstanceId) -> Option<&'a PcbPlacement>,
    bounds: &Bounds,
    occupied: &[(CircuitInstanceId, BoardSide, Bounds)],
    clearance: &Real,
) -> Result<bool, PlacementSolveIssue> {
    let instance = &candidate.instance;
    for (other_id, other_side, other) in occupied {
        if *other_side == candidate.side
            && bounds.collides(other, clearance).map_err(|error| {
                PlacementSolveIssue::UndecidedClearance {
                    instance: instance.clone(),
                    other: other_id.clone(),
                    needed: error.needed,
                    stage: error.stage,
                }
            })?
        {
            return Ok(false);
        }
    }
    if !envelope_inside_board(bounds, board_boundary, instance)? {
        return Ok(false);
    }
    let lookup = |id: &CircuitInstanceId| {
        if id == instance {
            Some(candidate)
        } else {
            peer(id)
        }
    };
    for constraint in &layout.placement_constraints {
        let decision = match &constraint.kind {
            PlacementConstraintKind::Within {
                instance: constrained,
                min,
                max,
            } if constrained == instance => {
                crate::layout::placement_in_region(&candidate.position, min, max)
            }
            PlacementConstraintKind::WithinDistance {
                subject,
                anchor,
                maximum,
            } if subject.instance() == instance || anchor.instance() == instance => {
                crate::layout::placement_within_distance(layout, lookup, subject, anchor, maximum)
                    .ok_or(PlacementSolveIssue::InvalidLayout)?
            }
            PlacementConstraintKind::AlignX { instances }
            | PlacementConstraintKind::AlignY { instances }
                if instances.contains(instance) =>
            {
                let Some(peer) = instances.iter().find(|id| *id != instance) else {
                    continue;
                };
                let target = &lookup(peer)
                    .ok_or(PlacementSolveIssue::InvalidLayout)?
                    .position;
                if matches!(constraint.kind, PlacementConstraintKind::AlignX { .. }) {
                    required_order(&candidate.position.x, &target.x)
                } else {
                    required_order(&candidate.position.y, &target.y)
                }
                .map(Ordering::is_eq)
            }
            PlacementConstraintKind::AllowedRotations {
                instance: constrained,
                rotations_degrees,
            } if constrained == instance => {
                real_slice_contains(rotations_degrees, &candidate.rotation_degrees)
            }
            PlacementConstraintKind::AllowedSides {
                instance: constrained,
                sides,
            } if constrained == instance => Ok(sides.contains(&candidate.side)),
            _ => continue,
        };
        if !decision.map_err(|error| PlacementSolveIssue::UndecidedConstraint {
            instance: instance.clone(),
            constraint: constraint.id.clone(),
            needed: error.needed,
            stage: error.stage,
        })? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Compare identities and face before coordinates and literal angle.
/// Stop at the first difference or unresolved scalar comparison.
fn placements_equal(first: &PcbPlacement, second: &PcbPlacement) -> Option<bool> {
    if first.instance != second.instance
        || first.land_pattern != second.land_pattern
        || first.side != second.side
    {
        return Some(false);
    }
    Some(
        first.position.x.predicate_eq(&second.position.x)?
            && first.position.y.predicate_eq(&second.position.y)?
            && first
                .rotation_degrees
                .predicate_eq(&second.rotation_degrees)?,
    )
}

/// Score against all other placements. Sum Manhattan distances over each
/// shared-net pad pair involving the candidate. Missing geometric comparisons
/// return `None`. Pin-access uncertainty stays in its own score.
fn candidate_score(
    layout: &PcbLayout,
    circuit: &Circuit,
    candidate: &PcbPlacement,
    authored: &PcbPlacement,
    placements: &[PcbPlacement],
    policy: &PlacementSolvePolicy,
) -> Option<PlacementCandidateScore> {
    let endpoints = electrical_endpoints(layout, circuit, candidate, &candidate.position);
    let mut connectivity_length = Real::zero();
    for other in placements {
        if other.instance == candidate.instance {
            continue;
        }
        for (other_net, other_point) in
            electrical_endpoints(layout, circuit, other, &other.position)
        {
            for (net, point) in &endpoints {
                if net == &other_net {
                    connectivity_length += (point.x.clone() - other_point.x.clone()).abs()
                        + (point.y.clone() - other_point.y.clone()).abs();
                }
            }
        }
    }
    let dx = candidate.position.x.clone() - authored.position.x.clone();
    let dy = candidate.position.y.clone() - authored.position.y.clone();
    let orientation_changed = candidate
        .rotation_degrees
        .predicate_ne(&authored.rotation_degrees)?;
    Some(PlacementCandidateScore {
        pin_access: candidate_pin_access_score(layout, circuit, candidate, placements, policy),
        routing_congestion: if policy.minimize_routing_congestion {
            routing_congestion(layout, circuit, candidate, placements)?
        } else {
            Real::zero()
        },
        density_pressure: policy
            .density_radius
            .as_ref()
            .map_or(Some(Real::zero()), |radius| {
                density_pressure(candidate, placements, radius)
            })?,
        connectivity_length,
        displacement_squared: dx.clone() * dx + dy.clone() * dy,
        orientation_changes: u8::from(orientation_changed)
            + u8::from(candidate.side != authored.side),
    })
}

/// Substitute the candidate in a copy and rescore all terminals. Disabled
/// feedback yields a complete zero score without running the audit.
fn candidate_pin_access_score(
    layout: &PcbLayout,
    circuit: &Circuit,
    candidate: &PcbPlacement,
    placements: &[PcbPlacement],
    policy: &PlacementSolvePolicy,
) -> PlacementPinAccessScore {
    let Some(policy) = &policy.pin_access else {
        return PlacementPinAccessScore {
            evaluation_complete: true,
            ..PlacementPinAccessScore::default()
        };
    };
    let mut candidate_layout = layout.clone();
    candidate_layout.placements = placements.to_vec();
    if let Some(placement) = candidate_layout
        .placements
        .iter_mut()
        .find(|placement| placement.instance == candidate.instance)
    {
        placement.clone_from(candidate);
    }
    candidate_layout
        .placement_pin_access(circuit, policy)
        .score()
}

/// Sum the positive parts of radius minus Manhattan origin distance for
/// same-side neighbors. Return `None` if a radius comparison is undecided.
fn density_pressure(
    candidate: &PcbPlacement,
    placements: &[PcbPlacement],
    radius: &Real,
) -> Option<Real> {
    placements
        .iter()
        .filter(|other| other.instance != candidate.instance && other.side == candidate.side)
        .try_fold(Real::zero(), |pressure, other| {
            let distance = (candidate.position.x.clone() - other.position.x.clone()).abs()
                + (candidate.position.y.clone() - other.position.y.clone()).abs();
            if distance.predicate_lt(radius)? {
                Some(pressure + radius.clone() - distance)
            } else {
                Some(pressure)
            }
        })
}

/// Bound each net with at least two endpoints after substitution. For each
/// intersecting pair of closed boxes add one plus the X and Y overlap lengths.
/// An undecided extremum or overlap prevents scoring.
fn routing_congestion(
    layout: &PcbLayout,
    circuit: &Circuit,
    candidate: &PcbPlacement,
    placements: &[PcbPlacement],
) -> Option<Real> {
    let mut endpoints = BTreeMap::<crate::NetId, Vec<Point2>>::new();
    for placement in placements {
        let effective = if placement.instance == candidate.instance {
            candidate
        } else {
            placement
        };
        for (net, point) in electrical_endpoints(layout, circuit, effective, &effective.position) {
            endpoints.entry(net).or_default().push(point);
        }
    }
    let boxes = endpoints
        .into_values()
        .filter(|points| points.len() >= 2)
        .map(Bounds::from_points)
        .collect::<Option<Vec<_>>>()?;
    let mut pressure = Real::zero();
    for (index, first) in boxes.iter().enumerate() {
        for second in boxes.iter().skip(index + 1) {
            let Some(overlap_x) =
                interval_overlap(&first.min_x, &first.max_x, &second.min_x, &second.max_x)?
            else {
                continue;
            };
            let Some(overlap_y) =
                interval_overlap(&first.min_y, &first.max_y, &second.min_y, &second.max_y)?
            else {
                continue;
            };
            pressure += overlap_x + overlap_y + Real::one();
        }
    }
    Some(pressure)
}

/// Return the length of the closed intersection, including zero for contact.
/// `Some(None)` means disjoint and outer `None` means an undecided order.
fn interval_overlap(
    first_min: &Real,
    first_max: &Real,
    second_min: &Real,
    second_max: &Real,
) -> Option<Option<Real>> {
    let low = match first_min.predicate_cmp(second_min)? {
        Ordering::Greater | Ordering::Equal => first_min,
        Ordering::Less => second_min,
    };
    let high = match first_max.predicate_cmp(second_max)? {
        Ordering::Less | Ordering::Equal => first_max,
        Ordering::Greater => second_max,
    };
    Some(low.predicate_le(high)?.then(|| high.clone() - low.clone()))
}

/// Collect one transformed pad center per bound mapping at the supplied
/// origin. Unavailable instances or patterns yield no points. Skip individual
/// mappings without a binding or physical pad.
fn electrical_endpoints(
    layout: &PcbLayout,
    circuit: &Circuit,
    placement: &PcbPlacement,
    position: &Point2,
) -> Vec<(crate::NetId, Point2)> {
    let Some(instance) = circuit
        .instances
        .iter()
        .find(|instance| instance.id == placement.instance)
    else {
        return Vec::new();
    };
    let Some(pattern) = layout
        .land_patterns
        .iter()
        .find(|pattern| pattern.id == placement.land_pattern)
    else {
        return Vec::new();
    };
    let mut transformed = placement.clone();
    transformed.position.clone_from(position);
    pattern
        .pin_map
        .iter()
        .filter_map(|mapping| {
            let binding = instance
                .pins
                .iter()
                .find(|binding| binding.pin == mapping.pin)?;
            let pad = pattern.pads.iter().find(|pad| pad.id == mapping.pad)?;
            Some((
                binding.net.clone(),
                transformed.transform_point(&pad.center),
            ))
        })
        .collect()
}

/// Prefer fewer blocked terminals, then blocked probes, congestion, density,
/// connectivity length, squared displacement and orientation changes in order.
/// Incomplete access, undecided probes or a required unresolved order stop ranking.
fn compare_candidate_scores(
    candidate: &PlacementCandidateScore,
    current: &PlacementCandidateScore,
) -> Option<Ordering> {
    if !candidate.pin_access.evaluation_complete
        || !current.pin_access.evaluation_complete
        || candidate.pin_access.indeterminate_probes != 0
        || current.pin_access.indeterminate_probes != 0
    {
        return None;
    }
    match candidate
        .pin_access
        .fully_blocked_terminals
        .cmp(&current.pin_access.fully_blocked_terminals)
    {
        Ordering::Equal => {}
        ordering => return Some(ordering),
    }
    match candidate
        .pin_access
        .blocked_probes
        .cmp(&current.pin_access.blocked_probes)
    {
        Ordering::Equal => {}
        ordering => return Some(ordering),
    }
    match candidate
        .routing_congestion
        .predicate_cmp(&current.routing_congestion)?
    {
        Ordering::Equal => {}
        ordering => return Some(ordering),
    }
    match candidate
        .density_pressure
        .predicate_cmp(&current.density_pressure)?
    {
        Ordering::Equal => {}
        ordering => return Some(ordering),
    }
    match candidate
        .connectivity_length
        .predicate_cmp(&current.connectivity_length)?
    {
        Ordering::Equal => candidate
            .displacement_squared
            .predicate_cmp(&current.displacement_squared)
            .map(|ordering| {
                if ordering == Ordering::Equal {
                    candidate
                        .orientation_changes
                        .cmp(&current.orientation_changes)
                } else {
                    ordering
                }
            }),
        ordering => Some(ordering),
    }
}

/// Test the full transformed box, preserving invalid input and query errors
/// separately from a strict containment predicate that did not decide.
fn envelope_inside_board(
    bounds: &Bounds,
    boundary: &BoardBoundaryGeometry,
    instance: &CircuitInstanceId,
) -> Result<bool, PlacementSolveIssue> {
    match crate::layout::certified_boundary(boundary.contains_axis_aligned_box(
        &Point2::new(bounds.min_x.clone(), bounds.min_y.clone()),
        &Point2::new(bounds.max_x.clone(), bounds.max_y.clone()),
        PredicatePolicy::STRICT,
    )) {
        Ok(Classification::Decided(decision)) => Ok(decision),
        Ok(Classification::Uncertain(reason)) => {
            Err(PlacementSolveIssue::IndeterminateBoardContainment {
                instance: instance.clone(),
                reason,
            })
        }
        Err(source) => Err(PlacementSolveIssue::BoardQueryFailed {
            instance: instance.clone(),
            source,
        }),
    }
}

/// Enumerate the allowed face and angle combinations with the original
/// values first when admitted. Locked components have already tried the
/// entire original transform. Deduplicate other literal angles in source
/// order, stopping on an undecided intersection or equality. Each caller
/// limits the prefix it needs before constructing candidate placements.
fn orientation_choices<'a>(
    layout: &'a PcbLayout,
    authored: &'a PcbPlacement,
    sides: &'a [BoardSide],
    locked: bool,
) -> impl Iterator<Item = Result<(&'a Real, BoardSide), UndecidedOrder>> + 'a {
    let constraints = layout
        .placement_constraints
        .iter()
        .filter_map(|constraint| match &constraint.kind {
            PlacementConstraintKind::AllowedRotations {
                instance,
                rotations_degrees,
            } if *instance == authored.instance => Some(rotations_degrees.as_slice()),
            _ => None,
        })
        .collect::<Vec<_>>();
    let first = constraints.first().copied().unwrap_or_default();
    let mut retained = Vec::new();
    let mut stopped = sides.is_empty();
    let mut rotations = std::iter::once((true, &authored.rotation_degrees))
        .chain(first.iter().map(|angle| (false, angle)));
    let angles = std::iter::from_fn(move || {
        if stopped {
            return None;
        }
        for (original, angle) in rotations.by_ref() {
            let include = (|| {
                if real_slice_contains(&retained, angle)? {
                    return Ok(false);
                }
                // Each entry of the first list establishes its own membership.
                for list in constraints.iter().skip(usize::from(!original)) {
                    if !real_slice_contains(list, angle)? {
                        return Ok(false);
                    }
                }
                Ok(true)
            })();
            match include {
                Ok(false) => continue,
                Ok(true) => {
                    retained.push(angle.clone());
                    return Some(Ok((original, angle)));
                }
                Err(error) => {
                    stopped = true;
                    return Some(Err(error));
                }
            }
        }
        None
    });
    angles.flat_map(move |choice| {
        sides
            .iter()
            .enumerate()
            .filter_map(move |(index, &side)| match choice {
                Ok((true, _)) if locked && side == authored.side => None,
                Ok((_, angle)) => Some(Ok((angle, side))),
                Err(error) if index == 0 => Some(Err(error)),
                Err(_) => None,
            })
    })
}

/// Find a certified equal angle. An unresolved comparison prevents a
/// negative answer unless another value establishes membership.
pub(crate) fn real_slice_contains(
    values: &[Real],
    target: &Real,
) -> Result<bool, crate::predicate::UndecidedOrder> {
    crate::layout::orders_hold(values.iter().map(|value| (value, target)), Ordering::is_ne)
        .map(|absent| !absent)
}

/// Intersect face restrictions, original first when allowed, then distinct
/// faces in first-list order. With no restrictions keep just the original.
fn allowed_sides(
    layout: &PcbLayout,
    instance: &CircuitInstanceId,
    authored: BoardSide,
) -> Vec<BoardSide> {
    let constraints = layout
        .placement_constraints
        .iter()
        .filter_map(|constraint| match &constraint.kind {
            PlacementConstraintKind::AllowedSides {
                instance: constrained,
                sides,
            } if constrained == instance => Some(sides),
            _ => None,
        })
        .collect::<Vec<_>>();
    let Some(first) = constraints.first() else {
        return vec![authored];
    };
    let mut sides = Vec::new();
    if first.contains(&authored)
        && constraints
            .iter()
            .all(|constraint| constraint.contains(&authored))
    {
        sides.push(authored);
    }
    for side in *first {
        if !sides.contains(side)
            && constraints
                .iter()
                .all(|constraint| constraint.contains(side))
        {
            sides.push(*side);
        }
    }
    sides
}

/// Transform the four local corners and enclose them in board axes.
/// An undecided extremum prevents construction.
fn transformed_bounds(local: &Bounds, placement: &PcbPlacement) -> Option<Bounds> {
    Bounds::from_points(
        [
            Point2::new(local.min_x.clone(), local.min_y.clone()),
            Point2::new(local.min_x.clone(), local.max_y.clone()),
            Point2::new(local.max_x.clone(), local.min_y.clone()),
            Point2::new(local.max_x.clone(), local.max_y.clone()),
        ]
        .iter()
        .map(|point| placement.transform_point(point)),
    )
}

/// Bound non-text courtyard geometry expanded by the greatest half-stroke.
/// Only absent geometry permits fallback to the body, then to all pad boxes.
/// Reject undecided extrema so no smaller substitute can hide a collision.
fn local_envelope(
    pattern: &LandPattern,
    instance: &CircuitInstanceId,
) -> Result<(Bounds, PlacementEnvelopeSource), PlacementSolveIssue> {
    let undecided = || PlacementSolveIssue::IndeterminateEnvelope(instance.clone());
    let mut courtyard: Option<Bounds> = None;
    let mut stroke_expansion = Real::zero();
    for graphic in &pattern.graphics {
        if graphic.layer != LayerRole::Courtyard {
            continue;
        }
        let bounds = match &graphic.primitive {
            LandPatternGraphicPrimitive::Line { start, end } => {
                Some(Bounds::from_points([start.clone(), end.clone()]).ok_or_else(undecided)?)
            }
            LandPatternGraphicPrimitive::Circle { center, radius } => Some(Bounds {
                min_x: center.x.clone() - radius.clone(),
                min_y: center.y.clone() - radius.clone(),
                max_x: center.x.clone() + radius.clone(),
                max_y: center.y.clone() + radius.clone(),
            }),
            LandPatternGraphicPrimitive::Polygon { vertices, .. } => {
                Some(Bounds::from_points(vertices.iter().cloned()).ok_or_else(undecided)?)
            }
            LandPatternGraphicPrimitive::Text { .. } => None,
        };
        if let Some(bounds) = bounds {
            match &mut courtyard {
                Some(combined) => combined.include(&bounds).ok_or_else(undecided)?,
                None => courtyard = Some(bounds),
            }
        }
        if let Some(width) = &graphic.stroke_width {
            let half = (width.clone() / Real::from(2)).expect("two is nonzero");
            match half.predicate_cmp(&stroke_expansion) {
                Some(Ordering::Greater) => stroke_expansion = half,
                Some(Ordering::Equal | Ordering::Less) => {}
                None => return Err(undecided()),
            }
        }
    }
    if let Some(courtyard) = courtyard {
        return Ok((
            courtyard.expanded(&stroke_expansion),
            PlacementEnvelopeSource::Courtyard,
        ));
    }
    if let Some(body) = &pattern.body {
        let bounds = Bounds::from_points(body.outline.iter().cloned()).ok_or_else(undecided)?;
        return Ok((bounds, PlacementEnvelopeSource::Body));
    }

    let mut pads: Option<Bounds> = None;
    for pad in &pattern.pads {
        let bounds = pad_bounds(pad, instance)?;
        match &mut pads {
            Some(combined) => combined.include(&bounds).ok_or_else(undecided)?,
            None => pads = Some(bounds),
        }
    }
    pads.map(|bounds| (bounds, PlacementEnvelopeSource::Pads))
        .ok_or_else(|| PlacementSolveIssue::MissingEnvelope(instance.clone()))
}

/// Bound a structurally validated pad. Rotate polygon vertices or the
/// corners of a rectangular enclosure. Circles need no rotation. Ordering
/// the transformed extrema may still fail after local dimensions passed.
fn pad_bounds(
    pad: &crate::LandPatternPad,
    instance: &CircuitInstanceId,
) -> Result<Bounds, PlacementSolveIssue> {
    let undecided = || PlacementSolveIssue::IndeterminateEnvelope(instance.clone());
    let points = match &pad.shape {
        PadShape::Circle { diameter } => {
            let half = (diameter.clone() / Real::from(2)).expect("two is nonzero");
            return Ok(Bounds {
                min_x: pad.center.x.clone() - half.clone(),
                min_y: pad.center.y.clone() - half.clone(),
                max_x: pad.center.x.clone() + half.clone(),
                max_y: pad.center.y.clone() + half,
            });
        }
        PadShape::Rectangle { width, height }
        | PadShape::RoundedRectangle { width, height, .. }
        | PadShape::Obround { width, height } => {
            let half_width = (width.clone() / Real::from(2)).expect("two is nonzero");
            let half_height = (height.clone() / Real::from(2)).expect("two is nonzero");
            vec![
                Point2::new(-half_width.clone(), -half_height.clone()),
                Point2::new(half_width.clone(), -half_height.clone()),
                Point2::new(half_width.clone(), half_height.clone()),
                Point2::new(-half_width, half_height),
            ]
        }
        PadShape::Polygon { vertices } => vertices.clone(),
    };
    let radians = pad.rotation_degrees.clone().to_radians();
    let sin = radians.clone().sin();
    let cos = radians.cos();
    Bounds::from_points(points.into_iter().map(|point| {
        Point2::new(
            point.x.clone() * cos.clone() - point.y.clone() * sin.clone() + pad.center.x.clone(),
            point.x * sin.clone() + point.y * cos.clone() + pad.center.y.clone(),
        )
    }))
    .ok_or_else(undecided)
}
