//! Exact retained route-constraint realization.
//!
//! Negotiated search consumes region and escape policy directly. This module
//! realizes bounded length-tuning intent after a route proposal has stable
//! semantic identities. Generated tuning spans must respect the closed
//! routing regions. Proposals still require checks for terminal escape,
//! sizing, clearance and release readiness.

use crate::predicate::RealPredicateExt as _;
use std::cmp::Ordering;
use std::collections::BTreeSet;

use hypercurve::Classification;
#[cfg(feature = "geometry")]
use hypercurve::{CurveRegion2, RegionPointLocation};
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperlimit::{
    PointSegmentLocation, RingPointLocation, SegmentIntersection, classify_point_ring_even_odd,
    classify_point_segment, classify_segment_intersection,
};
use hyperpath::LinePathSegment;
use hyperreal::Real;

use crate::autoroute::{
    constraint_selects_net, edge_touches_region, point_segment_distance_squared,
    segment_clear_of_placed_pad, segment_segment_distance_squared,
};
use crate::{
    Circuit, CircuitInstanceId, DifferentialPairId, KeepoutId, KeepoutScope, LayoutDimensionError,
    LengthTuningPattern, LengthTuningPatternId, LengthTuningSide, NetId, PadId, PcbLayout,
    PcbRoute, PcbRouteSegment, PhaseTuningGroup, PhaseTuningGroupId, RouteId, ViaId, ZoneId,
};
#[cfg(feature = "geometry")]
use crate::{MaterializationOptions, MaterializedCopperIdentity, ZoneMaterializationEvidence};

/// Terminal outcome of one bounded exact tuning request.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LengthTuningStatus {
    /// A serpentine proposal was generated.
    Applied,
    /// Existing orthogonal route length already meets the authored target.
    AlreadySatisfied,
    /// The retained request could not be realized without changing its contract.
    Rejected,
}

/// Audited reason an exact tuning request was rejected.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LengthTuningIssue {
    /// Admission stopped before this dimension could be certified.
    Dimension(
        /// Source, required predicate and original refusal.
        LayoutDimensionError,
    ),
    /// The request is ambiguous, its explicit route is missing or ambiguous,
    /// the route belongs to another net, or a pattern constraint failed.
    InvalidPattern,
    /// No retained request has the selected stable identity.
    UnknownPattern(
        /// Request key missing from the retained design rules.
        LengthTuningPatternId,
    ),
    /// A selected-net span is curved, diagonal or lacks proof of axis alignment.
    UnsupportedNetGeometry,
    /// Existing route length is already above the accepted target interval.
    TargetBelowCurrent,
    /// No bounded cycle count can meet the exact target interval.
    UnreachableTarget,
    /// No selected orthogonal route span has enough forward capacity.
    NoEligibleSpan,
    /// Exact region containment could not be decided.
    IndeterminateRegion,
    /// Exact length or capacity ordering could not be decided.
    IndeterminateOrdering,
    /// A generated edge touched a region excluding its layer or direction.
    RouteConstraintViolation {
        /// Source span's route.
        route: RouteId,
        /// Rule whose closed boundary or interior the replacement touched.
        region: crate::RouteConstraintRegionId,
    },
    /// A forbidden layer or direction required an unresolved region test.
    IndeterminateRouteConstraint {
        /// Source span's route.
        route: RouteId,
        /// Rule whose contact could not be decided.
        region: crate::RouteConstraintRegionId,
    },
    /// Every geometrically eligible serpentine leaves the authored tuning region.
    OutsideRegion,
}

/// Exact evidence and optional replacement route for one tuning request.
#[derive(Clone, Debug, PartialEq)]
pub struct LengthTuningReport {
    /// Retained request identity.
    pub pattern: LengthTuningPatternId,
    /// Terminal outcome.
    pub status: LengthTuningStatus,
    /// Exact selected-net length before realization, when supported.
    pub original_length: Option<Real>,
    /// Exact selected-net length after realization, when available.
    pub realized_length: Option<Real>,
    /// Exact authored target.
    pub target_length: Option<Real>,
    /// Number of generated serpentine cycles.
    pub cycles: usize,
    /// Stable route selected for replacement.
    pub route: Option<RouteId>,
    /// Index of the replaced source segment.
    pub segment_index: Option<usize>,
    /// Rejected-contract evidence.
    pub issues: Vec<LengthTuningIssue>,
    /// Proposed replacement for exactly one semantic route.
    pub tuned_route: Option<PcbRoute>,
}

impl LengthTuningReport {
    /// Replace the matching route in a clone of the original board. Returns
    /// `None` without a replacement or a matching ID. The caller must supply
    /// the same source board because the ID alone cannot verify its geometry.
    pub fn apply_to(&self, layout: &PcbLayout) -> Option<PcbLayout> {
        let tuned = self.tuned_route.as_ref()?;
        let mut result = layout.clone();
        let route = result
            .routes
            .iter_mut()
            .find(|route| route.id == tuned.id)?;
        route.clone_from(tuned);
        Some(result)
    }
}

/// Terminal outcome of one atomic multi-pattern phase-tuning request.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PhaseTuningStatus {
    /// At least one member changed and the configured group checks passed.
    Applied,
    /// Every member already met its target and no route changed.
    AlreadySatisfied,
    /// No member change may be applied because the group contract failed.
    Rejected,
}

/// Zone geometry used while certifying an atomic phase-tuning proposal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PhaseTuningZoneCollisionMode {
    /// Conservatively treat every authored foreign-zone boundary as copper.
    AuthoredBoundary,
    /// Repour the candidate layout and inspect the final materialized zone profile.
    RealizedFill,
}

/// Certified outcome for one tuned-route/realized-zone pair.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PhaseTuningRealizedZoneStatus {
    /// The fill is empty or the configured zone clearance suffices.
    Clear,
    /// An exact point classification proved copper inside the extra clearance band.
    Collision,
    /// Neither the materialization contract nor exact probes could certify the pair.
    Indeterminate,
}

/// Source-addressable realized-fill clearance evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningRealizedZoneEvidence {
    /// Tuned semantic route.
    pub route: RouteId,
    /// Foreign semantic copper zone.
    pub zone: ZoneId,
    /// Exact clearance required outside the already widened route copper.
    pub required_clearance: Real,
    /// Whether the materialized zone profile is empty.
    pub realized_fill_empty: bool,
    /// Number of islands retained by zone materialization.
    pub retained_islands: usize,
    /// Exact geometry outcome.
    pub status: PhaseTuningRealizedZoneStatus,
}

/// Foreign routed object involved in a phase-tuning clearance finding.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PhaseTuningObstacle {
    /// Another retained route.
    Route(
        /// Foreign centerline whose swept copper must clear the tuned route.
        RouteId,
    ),
    /// A retained via land spanning the tuned route layer.
    Via(
        /// Via whose land occupies the tested conductor.
        ViaId,
    ),
    /// A conservatively enveloped placed pad land.
    Pad {
        /// Placed logical instance.
        instance: CircuitInstanceId,
        /// Land-pattern pad identity.
        pad: PadId,
    },
    /// A retained foreign-net copper-zone source boundary.
    Zone(
        /// Foreign fill whose authored or realized profile is being checked.
        ZoneId,
    ),
    /// An all-copper or layer-scoped copper keepout.
    Keepout(
        /// Copper exclusion active on the tested layer.
        KeepoutId,
    ),
}

/// Audited reason an atomic phase-tuning request was rejected.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PhaseTuningIssue {
    /// Admission stopped before this dimension could be certified.
    Dimension(
        /// Source, required predicate and original refusal.
        LayoutDimensionError,
    ),
    /// Via obstacles could not be realized within the available resources.
    Stitching(
        /// Original grid or solver denial.
        crate::ZoneStitchingError,
    ),
    /// No retained group has the selected stable identity.
    UnknownGroup(
        /// Group key absent from the board rules.
        PhaseTuningGroupId,
    ),
    /// Structural validation, membership, dimensions or length checks failed.
    InvalidContract,
    /// One member's ordinary bounded tuning request was rejected.
    MemberRejected(
        /// Failed pattern. Inspect the attempted member reports for its issue.
        LengthTuningPatternId,
    ),
    /// Exact clearance against a curved foreign route is not implemented.
    UnsupportedCollisionGeometry(
        /// Route for which the line-based clearance check could not proceed.
        RouteId,
    ),
    /// Generated copper violates the retained edge-clearance contract.
    ClearanceViolation {
        /// Generated/tuned route.
        route: RouteId,
        /// Foreign routed object.
        obstacle: PhaseTuningObstacle,
    },
    /// Exact clearance classification could not be decided.
    IndeterminateClearance {
        /// Generated/tuned route.
        route: RouteId,
        /// Retained obstacle whose relationship was indeterminate.
        obstacle: PhaseTuningObstacle,
    },
    /// Final member centerline lengths exceed the retained group skew.
    SkewExceeded,
    /// The final member centerline skew could not be ordered against its limit.
    IndeterminateSkew,
    /// A differential-pair group no longer has one constant translated route shape.
    DifferentialCouplingLost,
    /// Constant-spacing differential coupling could not be decided.
    IndeterminateDifferentialCoupling,
    /// Candidate-layout zone materialization could not be certified.
    RealizedZoneMaterialization(
        /// Materialization diagnostic or description of the missing evidence.
        String,
    ),
}

/// Exact all-or-nothing evidence for one retained phase-tuning group.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningReport {
    /// Retained group identity.
    pub group: PhaseTuningGroupId,
    /// Terminal outcome.
    pub status: PhaseTuningStatus,
    /// Attempted members in retained order, including a rejected length request.
    pub members: Vec<LengthTuningReport>,
    /// Exact member-net lengths before realization.
    pub original_lengths: Vec<(crate::NetId, Real)>,
    /// Exact member-net lengths after realization, when every member is supported.
    pub realized_lengths: Vec<(crate::NetId, Real)>,
    /// Maximum minus minimum realized member length.
    pub realized_skew: Option<Real>,
    /// Rejected-contract evidence.
    pub issues: Vec<PhaseTuningIssue>,
    /// Conservative authored boundary or candidate-repoured zone geometry.
    pub zone_collision_mode: PhaseTuningZoneCollisionMode,
    /// Source-addressable evidence emitted by realized-fill mode.
    pub realized_zone_evidence: Vec<PhaseTuningRealizedZoneEvidence>,
    /// Complete route replacements, applied only as one atomic set.
    pub tuned_routes: Vec<PcbRoute>,
}

impl PhaseTuningReport {
    /// Replace the group routes by ID on a clone of the original board.
    /// Rejection or an absent route yields `None`. Use the same source
    /// geometry and policy because this step does not rerun certification.
    pub fn apply_to(&self, layout: &PcbLayout) -> Option<PcbLayout> {
        if self.status == PhaseTuningStatus::Rejected {
            return None;
        }
        let mut result = layout.clone();
        for tuned in &self.tuned_routes {
            let route = result
                .routes
                .iter_mut()
                .find(|route| route.id == tuned.id)?;
            route.clone_from(tuned);
        }
        Some(result)
    }
}

/// Deterministic bounded policy for synthesizing one atomic tuning assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningSynthesisPolicy {
    /// Stable identity for the proposed phase group and generated member prefix.
    pub group: PhaseTuningGroupId,
    /// Distinct logical nets to length-match in retained order.
    pub nets: Vec<NetId>,
    /// Exact target length; `None` selects the longest current member.
    pub target_length: Option<Real>,
    /// Accepted exact absolute deviation from the target.
    pub tolerance: Real,
    /// Exact perpendicular excursion for each generated cycle.
    pub amplitude: Real,
    /// Positive forward run per half cycle. A complete cycle advances two pitches.
    pub pitch: Real,
    /// Nonzero limit on cycles generated for one member.
    pub maximum_cycles: usize,
    /// Exact padding added around each synthesized serpentine region.
    pub region_margin: Real,
    /// Maximum exact centerline-length skew across all members.
    pub maximum_skew: Real,
    /// Minimum exact edge clearance to foreign retained copper and keepouts.
    pub minimum_clearance: Real,
    /// Optional differential pair whose coupling must survive realization.
    pub differential_pair: Option<DifferentialPairId>,
    /// Nonzero limit on assemblies attempted, including rejected candidates.
    pub maximum_candidate_assemblies: usize,
}

impl PhaseTuningSynthesisPolicy {
    /// Collect the requested nets in order, default to the longest length
    /// and zero tolerance, margin, skew and additional clearance. Synthesis
    /// checks the inputs and tries up to 256 complete assemblies by default.
    pub fn new(
        group: PhaseTuningGroupId,
        nets: impl IntoIterator<Item = NetId>,
        amplitude: Real,
        pitch: Real,
        maximum_cycles: usize,
    ) -> Self {
        Self {
            group,
            nets: nets.into_iter().collect(),
            target_length: None,
            tolerance: Real::zero(),
            amplitude,
            pitch,
            maximum_cycles,
            region_margin: Real::zero(),
            maximum_skew: Real::zero(),
            minimum_clearance: Real::zero(),
            differential_pair: None,
            maximum_candidate_assemblies: 256,
        }
    }
}

/// Terminal outcome of automatic phase-tuning intent synthesis.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PhaseTuningSynthesisStatus {
    /// Generated intent changed at least one route and passed atomic certification.
    Certified,
    /// Generated intent proved that every member already meets the contract.
    AlreadySatisfied,
    /// No candidate assembly could be certified within the retained policy.
    Rejected,
}

/// Audited reason automatic tuning-intent synthesis was rejected.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PhaseTuningSynthesisIssue {
    /// Admission stopped before this dimension could be certified.
    Dimension(
        /// Source, required predicate and original refusal.
        LayoutDimensionError,
    ),
    /// A resource denial during fixed-via realization stopped the candidate search.
    Stitching(
        /// The original grid limit or solver denial.
        crate::ZoneStitchingError,
    ),
    /// Bounds, exact dimensions, identities, or member selection are invalid.
    InvalidPolicy,
    /// Generated group or member identity already exists.
    DuplicateIdentity,
    /// A selected net is absent from retained routes.
    UnknownNet(
        /// Selected net without an authored route.
        NetId,
    ),
    /// A selected net lacks a proved orthogonal decomposition.
    UnsupportedNetGeometry(
        /// Member whose complete orthogonal length could not be established.
        NetId,
    ),
    /// The selected exact target is below one member's current length.
    TargetBelowCurrent(
        /// Net already longer than the target plus tolerance.
        NetId,
    ),
    /// No bounded cycle count can meet one member's exact target interval.
    UnreachableTarget(
        /// Net for which no allowed excursion count fits the tolerance.
        NetId,
    ),
    /// No orthogonal span can carry one member's required cycles.
    NoEligibleSpan(
        /// Net without an admitted tuning span or bounding region.
        NetId,
    ),
    /// Exact generated-copper containment against the board could not be decided.
    IndeterminateBoardBoundary(
        /// Net whose candidate envelope could not be certified inside the board.
        NetId,
    ),
    /// Exact retained-length or capacity ordering could not be decided.
    IndeterminateOrdering(
        /// Member requiring an unresolved length or span comparison.
        NetId,
    ),
    /// Every generated assembly failed atomic phase/clearance certification.
    NoCertifiedAssembly,
    /// Candidate certification stopped at the caller's hard assembly bound.
    CandidateLimitReached,
}

/// Audited generated tuning intent and its exact atomic realization proof.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTuningSynthesisReport {
    /// Requested stable group identity.
    pub group_id: PhaseTuningGroupId,
    /// Terminal synthesis outcome.
    pub status: PhaseTuningSynthesisStatus,
    /// Exact selected or inferred common target.
    pub target_length: Option<Real>,
    /// Product of candidate counts, saturating at `usize::MAX`.
    pub candidate_assemblies_available: usize,
    /// Complete candidate assemblies passed to atomic certification.
    pub candidate_assemblies_considered: usize,
    /// Certified generated member intent in retained net order.
    pub patterns: Vec<LengthTuningPattern>,
    /// Certified generated atomic group.
    pub group: Option<PhaseTuningGroup>,
    /// Existing exact realization evidence for the certified assembly.
    pub realization: Option<PhaseTuningReport>,
    /// Rejected-policy or bounded-search evidence.
    pub issues: Vec<PhaseTuningSynthesisIssue>,
}

impl PhaseTuningSynthesisReport {
    /// Append generated intent to a clone and validate it without replacing
    /// copper. Return `None` for rejection, a missing group or validation issues.
    pub fn apply_intent_to(&self, circuit: &Circuit, layout: &PcbLayout) -> Option<PcbLayout> {
        if self.status == PhaseTuningSynthesisStatus::Rejected {
            return None;
        }
        let group = self.group.as_ref()?;
        let mut result = layout.clone();
        result
            .rules
            .length_tuning_patterns
            .extend(self.patterns.clone());
        result.rules.phase_tuning_groups.push(group.clone());
        result.validate(circuit).is_valid().then_some(result)
    }

    /// Apply just the retained group replacements to the original layout,
    /// returning `None` when no applicable realization is available.
    pub fn apply_tuned_to(&self, layout: &PcbLayout) -> Option<PcbLayout> {
        self.realization.as_ref()?.apply_to(layout)
    }
}

impl PcbLayout {
    /// Try candidate combinations in net order, varying the last member
    /// fastest. Return the first successful group realization. The assembly
    /// limit bounds certification attempts, excluding per-net generation,
    /// geometry work and candidate storage. Policy comparisons and a first
    /// layout dimension refusal retain their source. A refused dimension
    /// during candidate validation stops the search with no published group.
    pub fn synthesize_phase_tuning(
        &self,
        circuit: &Circuit,
        policy: PhaseTuningSynthesisPolicy,
    ) -> PhaseTuningSynthesisReport {
        let rejected = |issue| rejected_synthesis(policy.group.clone(), None, 0, 0, issue);
        let unique_nets = policy.nets.iter().collect::<BTreeSet<_>>();
        if policy.nets.len() < 2 || unique_nets.len() != policy.nets.len() {
            return rejected(PhaseTuningSynthesisIssue::InvalidPolicy);
        }
        match policy.check_dimensions() {
            Ok(true) => {}
            Ok(false) => return rejected(PhaseTuningSynthesisIssue::InvalidPolicy),
            Err(error) => return rejected(PhaseTuningSynthesisIssue::Dimension(error)),
        }
        if let Some(issue) = self.validate(circuit).issues.first() {
            return rejected(issue.dimension_error().map_or(
                PhaseTuningSynthesisIssue::InvalidPolicy,
                PhaseTuningSynthesisIssue::Dimension,
            ));
        }
        if self
            .rules
            .phase_tuning_groups
            .iter()
            .any(|group| group.id == policy.group)
        {
            return rejected(PhaseTuningSynthesisIssue::DuplicateIdentity);
        }
        if let Some(pair_id) = &policy.differential_pair {
            let Some(pair) = self
                .rules
                .differential_pairs
                .iter()
                .find(|pair| &pair.id == pair_id)
            else {
                return rejected(PhaseTuningSynthesisIssue::InvalidPolicy);
            };
            if policy.nets.len() != 2
                || !unique_nets.contains(&pair.positive)
                || !unique_nets.contains(&pair.negative)
            {
                return rejected(PhaseTuningSynthesisIssue::InvalidPolicy);
            }
        }

        let mut lengths = Vec::with_capacity(policy.nets.len());
        for net in &policy.nets {
            if !self.routes.iter().any(|route| &route.net == net) {
                return rejected(PhaseTuningSynthesisIssue::UnknownNet(net.clone()));
            }
            let Some(length) = net_orthogonal_length_for_net(self, net) else {
                return rejected(PhaseTuningSynthesisIssue::UnsupportedNetGeometry(
                    net.clone(),
                ));
            };
            lengths.push((net.clone(), length));
        }
        let target = match &policy.target_length {
            Some(target) => target.clone(),
            None => {
                let mut maximum = lengths[0].1.clone();
                for (net, length) in lengths.iter().skip(1) {
                    match length.predicate_cmp(&maximum) {
                        Some(Ordering::Greater) => maximum.clone_from(length),
                        Some(_) => {}
                        None => {
                            return rejected(PhaseTuningSynthesisIssue::IndeterminateOrdering(
                                net.clone(),
                            ));
                        }
                    }
                }
                maximum
            }
        };
        for (net, length) in &lengths {
            match length.predicate_gt(&(target.clone() + policy.tolerance.clone())) {
                Some(true) => {
                    return rejected_synthesis(
                        policy.group.clone(),
                        Some(target),
                        0,
                        0,
                        PhaseTuningSynthesisIssue::TargetBelowCurrent(net.clone()),
                    );
                }
                Some(false) => {}
                None => {
                    return rejected(PhaseTuningSynthesisIssue::IndeterminateOrdering(
                        net.clone(),
                    ));
                }
            }
        }

        let mut candidate_sets = Vec::with_capacity(policy.nets.len());
        for (net, length) in &lengths {
            let id =
                LengthTuningPatternId::new(format!("{}-{}", policy.group.as_str(), net.as_str()))
                    .expect("generated synthesis identity is nonempty");
            if self
                .rules
                .length_tuning_patterns
                .iter()
                .any(|pattern| pattern.id == id)
            {
                return rejected_synthesis(
                    policy.group.clone(),
                    Some(target),
                    0,
                    0,
                    PhaseTuningSynthesisIssue::DuplicateIdentity,
                );
            }
            let candidates =
                match tuning_synthesis_candidates(self, net, id, length, &target, &policy) {
                    Ok(candidates) => candidates,
                    Err(issue) => {
                        return rejected_synthesis(policy.group.clone(), Some(target), 0, 0, issue);
                    }
                };
            candidate_sets.push(candidates);
        }
        let available = candidate_sets.iter().fold(1_usize, |product, candidates| {
            product.saturating_mul(candidates.len())
        });
        let group = PhaseTuningGroup {
            id: policy.group.clone(),
            patterns: candidate_sets
                .iter()
                .map(|candidates| candidates[0].id.clone())
                .collect(),
            differential_pair: policy.differential_pair.clone(),
            maximum_skew: policy.maximum_skew.clone(),
            minimum_clearance: policy.minimum_clearance.clone(),
        };
        let mut indices = vec![0_usize; candidate_sets.len()];
        let mut considered = 0_usize;
        loop {
            if considered == policy.maximum_candidate_assemblies {
                return rejected_synthesis(
                    policy.group,
                    Some(target),
                    available,
                    considered,
                    PhaseTuningSynthesisIssue::CandidateLimitReached,
                );
            }
            considered = considered.saturating_add(1);
            let patterns = candidate_sets
                .iter()
                .zip(&indices)
                .map(|(candidates, index)| candidates[*index].clone())
                .collect::<Vec<_>>();
            let mut candidate_layout = self.clone();
            candidate_layout
                .rules
                .length_tuning_patterns
                .extend(patterns.clone());
            candidate_layout
                .rules
                .phase_tuning_groups
                .push(group.clone());
            let realization = candidate_layout.realize_phase_tuning(circuit, &group.id);
            if realization.status != PhaseTuningStatus::Rejected {
                return PhaseTuningSynthesisReport {
                    group_id: group.id.clone(),
                    status: if realization.status == PhaseTuningStatus::Applied {
                        PhaseTuningSynthesisStatus::Certified
                    } else {
                        PhaseTuningSynthesisStatus::AlreadySatisfied
                    },
                    target_length: Some(target),
                    candidate_assemblies_available: available,
                    candidate_assemblies_considered: considered,
                    patterns,
                    group: Some(group),
                    realization: Some(realization),
                    issues: Vec::new(),
                };
            }

            let failure = match realization.issues.first() {
                Some(PhaseTuningIssue::Stitching(error)) => {
                    Some(PhaseTuningSynthesisIssue::Stitching(error.clone()))
                }
                Some(PhaseTuningIssue::Dimension(error)) => {
                    Some(PhaseTuningSynthesisIssue::Dimension(error.clone()))
                }
                _ => None,
            };
            if let Some(issue) = failure {
                return rejected_synthesis(
                    policy.group,
                    Some(target),
                    available,
                    considered,
                    issue,
                );
            }

            let mut cursor = indices.len();
            while cursor > 0 {
                cursor -= 1;
                indices[cursor] = indices[cursor].saturating_add(1);
                if indices[cursor] < candidate_sets[cursor].len() {
                    break;
                }
                indices[cursor] = 0;
            }
            if cursor == 0 && indices[0] == 0 {
                return rejected_synthesis(
                    policy.group,
                    Some(target),
                    available,
                    considered,
                    PhaseTuningSynthesisIssue::NoCertifiedAssembly,
                );
            }
        }
    }

    /// Search orthogonal spans of the selected net in route and segment order.
    /// A span must fit the cycle count and tuning polygon. Every generated
    /// edge must obey the layer and direction of each touched routing region,
    /// including boundary contact. A rejected span leaves later spans eligible.
    ///
    /// Check the pattern identity, explicit route binding and dimensions
    /// even if the current length is within tolerance. In that case no
    /// excursion needs a containment check. The replacement must have a
    /// unique route key. This operation lacks circuit pin bindings and
    /// leaves escape, width and clearance checks to the caller.
    pub fn realize_length_tuning(&self, pattern: &LengthTuningPatternId) -> LengthTuningReport {
        let mut matches = self
            .rules
            .length_tuning_patterns
            .iter()
            .filter(|candidate| &candidate.id == pattern);
        let Some(pattern_value) = matches.next() else {
            return rejected(
                pattern.clone(),
                None,
                None,
                LengthTuningIssue::UnknownPattern(pattern.clone()),
            );
        };
        let invalid = || {
            rejected(
                pattern.clone(),
                None,
                None,
                LengthTuningIssue::InvalidPattern,
            )
        };
        if matches.next().is_some() {
            return invalid();
        }
        if let Some(id) = &pattern_value.route {
            let mut routes = self.routes.iter().filter(|r| &r.id == id);
            if routes.next().is_none_or(|r| r.net != pattern_value.net) || routes.next().is_some() {
                return invalid();
            }
        }
        match pattern_value.check_dimensions() {
            Ok(true) => {}
            Ok(false) => return invalid(),
            Err(error) => {
                return rejected(
                    pattern.clone(),
                    None,
                    Some(pattern_value.target_length.clone()),
                    LengthTuningIssue::Dimension(error),
                );
            }
        }
        let report = self.realize_admitted_pattern(pattern_value);
        if pattern_value.route.is_none()
            && let Some(id) = &report.route
            && self.routes.iter().filter(|r| &r.id == id).nth(1).is_some()
        {
            return invalid();
        }
        report
    }

    /// Search one admitted pattern. A phase group validates the entire board
    /// once before replacing any routes, preserving identities and net bindings.
    fn realize_admitted_pattern(&self, pattern_value: &LengthTuningPattern) -> LengthTuningReport {
        let pattern = &pattern_value.id;
        let target = Some(pattern_value.target_length.clone());
        let Some(original_length) = net_orthogonal_length(self, pattern_value) else {
            return rejected(
                pattern.clone(),
                None,
                target,
                LengthTuningIssue::UnsupportedNetGeometry,
            );
        };
        let deviation = real_abs(&(original_length.clone() - pattern_value.target_length.clone()));
        match deviation.predicate_le(&pattern_value.tolerance) {
            None => {
                return rejected(
                    pattern.clone(),
                    Some(original_length),
                    target,
                    LengthTuningIssue::IndeterminateOrdering,
                );
            }
            Some(true) => {
                return LengthTuningReport {
                    pattern: pattern.clone(),
                    status: LengthTuningStatus::AlreadySatisfied,
                    original_length: Some(original_length.clone()),
                    realized_length: Some(original_length),
                    target_length: target,
                    cycles: 0,
                    route: None,
                    segment_index: None,
                    issues: Vec::new(),
                    tuned_route: None,
                };
            }
            Some(false) => {}
        }
        match original_length
            .predicate_gt(&(pattern_value.target_length.clone() + pattern_value.tolerance.clone()))
        {
            None => {
                return rejected(
                    pattern.clone(),
                    Some(original_length),
                    target,
                    LengthTuningIssue::IndeterminateOrdering,
                );
            }
            Some(true) => {
                return rejected(
                    pattern.clone(),
                    Some(original_length),
                    target,
                    LengthTuningIssue::TargetBelowCurrent,
                );
            }
            Some(false) => {}
        }
        let cycles = match matching_cycle_count(&original_length, pattern_value) {
            Ok(Some(cycles)) => cycles,
            Ok(None) => {
                return rejected(
                    pattern.clone(),
                    Some(original_length),
                    target,
                    LengthTuningIssue::UnreachableTarget,
                );
            }
            Err(()) => {
                return rejected(
                    pattern.clone(),
                    Some(original_length),
                    target,
                    LengthTuningIssue::IndeterminateOrdering,
                );
            }
        };

        let mut undecided = None;
        let mut blocked = None;
        let mut had_capacity = false;
        let selected_routes = self
            .routes
            .iter()
            .filter(|route| {
                route.net == pattern_value.net
                    && pattern_value
                        .route
                        .as_ref()
                        .is_none_or(|selected| &route.id == selected)
            })
            .collect::<Vec<_>>();
        for source in selected_routes {
            for (segment_index, segment) in source.segments.iter().enumerate() {
                let PcbRouteSegment::Line(line) = segment else {
                    continue;
                };
                let Some(span) = orthogonal_line_length(line.start(), line.end()) else {
                    continue;
                };
                let required_forward =
                    pattern_value.pitch.clone() * Real::from(cycles.saturating_mul(2) as u128);
                match span.predicate_lt(&required_forward) {
                    Some(true) => continue,
                    Some(false) => {}
                    None => {
                        undecided.get_or_insert(LengthTuningIssue::IndeterminateOrdering);
                        continue;
                    }
                }
                had_capacity = true;
                let Some(points) = tuning_points(line.start(), line.end(), cycles, pattern_value)
                else {
                    undecided.get_or_insert(LengthTuningIssue::IndeterminateOrdering);
                    continue;
                };
                match polyline_inside_region(&points, &pattern_value.region) {
                    Some(true) => {
                        let replacements = match tuning_segments(self, source, &points) {
                            Ok(segments) => segments,
                            Err(issue @ LengthTuningIssue::RouteConstraintViolation { .. }) => {
                                blocked.get_or_insert(issue);
                                continue;
                            }
                            Err(issue) => {
                                undecided.get_or_insert(issue);
                                continue;
                            }
                        };
                        let mut tuned = source.clone();
                        tuned
                            .segments
                            .splice(segment_index..=segment_index, replacements);
                        let added = pattern_value.amplitude.clone()
                            * Real::from(cycles.saturating_mul(2) as u128);
                        let realized = original_length.clone() + added;
                        return LengthTuningReport {
                            pattern: pattern.clone(),
                            status: LengthTuningStatus::Applied,
                            original_length: Some(original_length),
                            realized_length: Some(realized),
                            target_length: target,
                            cycles,
                            route: Some(source.id.clone()),
                            segment_index: Some(segment_index),
                            issues: Vec::new(),
                            tuned_route: Some(tuned),
                        };
                    }
                    Some(false) => {}
                    None => {
                        undecided.get_or_insert(LengthTuningIssue::IndeterminateRegion);
                    }
                }
            }
        }
        rejected(
            pattern.clone(),
            Some(original_length),
            target,
            undecided.or(blocked).unwrap_or(if had_capacity {
                LengthTuningIssue::OutsideRegion
            } else {
                LengthTuningIssue::NoEligibleSpan
            }),
        )
    }

    /// Realizes and certifies every member of one phase group atomically.
    ///
    /// A first layout dimension refusal or an unresolved comparison of group
    /// limits is reported before attempting any member.
    /// Member patterns are evaluated in retained group order against a private
    /// working layout. No group replacement is available if one member fails,
    /// final skew exceeds the group contract, or generated line geometry
    /// violates clearance to foreign retained copper or copper keepouts.
    /// Use the group report for application. Individual attempts in
    /// `members` describe intermediate boards and are diagnostic only.
    pub fn realize_phase_tuning(
        &self,
        circuit: &Circuit,
        group: &PhaseTuningGroupId,
    ) -> PhaseTuningReport {
        let Some(group_value) = self
            .rules
            .phase_tuning_groups
            .iter()
            .find(|candidate| &candidate.id == group)
        else {
            return rejected_phase(
                group.clone(),
                Vec::new(),
                Vec::new(),
                PhaseTuningIssue::UnknownGroup(group.clone()),
            );
        };
        if let Some(issue) = self.validate(circuit).issues.first() {
            return rejected_phase(
                group.clone(),
                Vec::new(),
                Vec::new(),
                issue.dimension_error().map_or(
                    PhaseTuningIssue::InvalidContract,
                    PhaseTuningIssue::Dimension,
                ),
            );
        }
        let unique = group_value.patterns.iter().collect::<BTreeSet<_>>();
        let patterns = group_value
            .patterns
            .iter()
            .filter_map(|id| {
                self.rules
                    .length_tuning_patterns
                    .iter()
                    .find(|pattern| &pattern.id == id)
            })
            .collect::<Vec<_>>();
        let unique_nets = patterns
            .iter()
            .map(|pattern| &pattern.net)
            .collect::<BTreeSet<_>>();
        if group_value.patterns.len() < 2
            || unique.len() != group_value.patterns.len()
            || patterns.len() != group_value.patterns.len()
            || unique_nets.len() != patterns.len()
        {
            return rejected_phase(
                group.clone(),
                Vec::new(),
                Vec::new(),
                PhaseTuningIssue::InvalidContract,
            );
        }
        match group_value.check_limits() {
            Ok(true) => {}
            Ok(false) => {
                return rejected_phase(
                    group.clone(),
                    Vec::new(),
                    Vec::new(),
                    PhaseTuningIssue::InvalidContract,
                );
            }
            Err(error) => {
                return rejected_phase(
                    group.clone(),
                    Vec::new(),
                    Vec::new(),
                    PhaseTuningIssue::Dimension(error),
                );
            }
        }
        let Some(original_lengths) = phase_lengths(self, &patterns) else {
            return rejected_phase(
                group.clone(),
                Vec::new(),
                Vec::new(),
                PhaseTuningIssue::InvalidContract,
            );
        };

        let mut working = self.clone();
        let mut members = Vec::with_capacity(group_value.patterns.len());
        let mut tuned_ids = BTreeSet::new();
        for member in &patterns {
            let pattern = &member.id;
            let report = working.realize_admitted_pattern(member);
            if report.status == LengthTuningStatus::Rejected {
                members.push(report);
                return rejected_phase(
                    group.clone(),
                    members,
                    original_lengths,
                    PhaseTuningIssue::MemberRejected(pattern.clone()),
                );
            }
            if let Some(route) = report.tuned_route.as_ref() {
                tuned_ids.insert(route.id.clone());
                let Some(next) = report.apply_to(&working) else {
                    return rejected_phase(
                        group.clone(),
                        members,
                        original_lengths,
                        PhaseTuningIssue::MemberRejected(pattern.clone()),
                    );
                };
                working = next;
            }
            members.push(report);
        }

        if let Some(issue) = phase_tuning_collision(
            circuit,
            &working,
            &tuned_ids,
            &group_value.minimum_clearance,
        ) {
            return rejected_phase(group.clone(), members, original_lengths, issue);
        }
        let Some(realized_lengths) = phase_lengths(&working, &patterns) else {
            return rejected_phase(
                group.clone(),
                members,
                original_lengths,
                PhaseTuningIssue::InvalidContract,
            );
        };
        if let Some(pair_id) = &group_value.differential_pair {
            let Some(pair) = self
                .rules
                .differential_pairs
                .iter()
                .find(|pair| &pair.id == pair_id)
            else {
                return rejected_phase(
                    group.clone(),
                    members,
                    original_lengths,
                    PhaseTuningIssue::InvalidContract,
                );
            };
            match differential_routes_remain_coupled(&working, &patterns, pair) {
                Some(true) => {}
                Some(false) => {
                    return rejected_phase(
                        group.clone(),
                        members,
                        original_lengths,
                        PhaseTuningIssue::DifferentialCouplingLost,
                    );
                }
                None => {
                    return rejected_phase(
                        group.clone(),
                        members,
                        original_lengths,
                        PhaseTuningIssue::IndeterminateDifferentialCoupling,
                    );
                }
            }
        }
        let Some(realized_skew) = length_skew(&realized_lengths) else {
            return rejected_phase(
                group.clone(),
                members,
                original_lengths,
                PhaseTuningIssue::InvalidContract,
            );
        };
        match realized_skew.predicate_le(&group_value.maximum_skew) {
            Some(true) => {}
            Some(false) => {
                return rejected_phase(
                    group.clone(),
                    members,
                    original_lengths,
                    PhaseTuningIssue::SkewExceeded,
                );
            }
            None => {
                return rejected_phase(
                    group.clone(),
                    members,
                    original_lengths,
                    PhaseTuningIssue::IndeterminateSkew,
                );
            }
        }
        let tuned_routes = working
            .routes
            .iter()
            .filter(|route| tuned_ids.contains(&route.id))
            .cloned()
            .collect::<Vec<_>>();
        let status = if tuned_routes.is_empty() {
            PhaseTuningStatus::AlreadySatisfied
        } else {
            PhaseTuningStatus::Applied
        };
        PhaseTuningReport {
            group: group.clone(),
            status,
            members,
            original_lengths,
            realized_lengths,
            realized_skew: Some(realized_skew),
            issues: Vec::new(),
            zone_collision_mode: PhaseTuningZoneCollisionMode::AuthoredBoundary,
            realized_zone_evidence: Vec::new(),
            tuned_routes,
        }
    }

    /// Tunes one atomic group and certifies foreign zones after candidate repour.
    ///
    /// This geometry-enabled path retains all ordinary route/via/pad/keepout
    /// checks and materializes the candidate routes with the original zones.
    /// Successful repour certifies every requirement no greater than the zone's
    /// own clearance. Exact point classification can prove intrusion into any
    /// additional required band; relationships it cannot prove are rejected as
    /// indeterminate after hatch, thermal, keepout, and island processing.
    #[cfg(feature = "geometry")]
    pub fn realize_phase_tuning_with_realized_zones(
        &self,
        circuit: &Circuit,
        group: &PhaseTuningGroupId,
        context: &crate::MaterializationContext,
        options: MaterializationOptions,
    ) -> PhaseTuningReport {
        let stitching = match self.realize_stitching_vias() {
            Ok(report) => report,
            Err(error) => {
                let mut report = rejected_phase(
                    group.clone(),
                    Vec::new(),
                    Vec::new(),
                    PhaseTuningIssue::Stitching(error),
                );
                report.zone_collision_mode = PhaseTuningZoneCollisionMode::RealizedFill;
                return report;
            }
        };
        let mut without_zones = self.clone();
        without_zones.vias.extend(stitching.vias);
        without_zones.zones.clear();
        let mut report = without_zones.realize_phase_tuning(circuit, group);
        report.zone_collision_mode = PhaseTuningZoneCollisionMode::RealizedFill;
        if report.status == PhaseTuningStatus::Rejected || report.tuned_routes.is_empty() {
            return report;
        }
        let Some(group_value) = self
            .rules
            .phase_tuning_groups
            .iter()
            .find(|candidate| &candidate.id == group)
        else {
            return reject_realized_phase(report, PhaseTuningIssue::UnknownGroup(group.clone()));
        };
        let Some(candidate) = report.apply_to(self) else {
            return reject_realized_phase(report, PhaseTuningIssue::InvalidContract);
        };
        let materialized = match candidate.materialize(circuit, context, options.clone()) {
            Ok(materialized) => materialized,
            Err(crate::GeometryMaterializationError::Stitching(error)) => {
                return reject_realized_phase(report, PhaseTuningIssue::Stitching(error));
            }
            Err(error) => {
                return reject_realized_phase(
                    report,
                    PhaseTuningIssue::RealizedZoneMaterialization(error.to_string()),
                );
            }
        };
        let mut evidence = Vec::new();
        if let Some(issue) = realized_zone_collision(
            &candidate,
            &materialized,
            &report.tuned_routes,
            &group_value.minimum_clearance,
            &mut evidence,
        ) {
            report.realized_zone_evidence = evidence;
            return reject_realized_phase(report, issue);
        }
        report.realized_zone_evidence = evidence;
        report
    }
}

#[cfg(feature = "geometry")]
/// Keep the attempted member and zone evidence while withdrawing all
/// group replacements and final length claims after a repour failure.
fn reject_realized_phase(
    mut report: PhaseTuningReport,
    issue: PhaseTuningIssue,
) -> PhaseTuningReport {
    report.status = PhaseTuningStatus::Rejected;
    report.realized_lengths.clear();
    report.realized_skew = None;
    report.issues = vec![issue];
    report.tuned_routes.clear();
    report
}

#[cfg(feature = "geometry")]
/// Check changed routes against foreign realized fills on their layer.
/// Require materialized identities and island evidence. Record each pair
/// through the first failure. Empty fills and sufficient declared clearance
/// pass directly. Larger clearance requests require additional evidence.
fn realized_zone_collision(
    layout: &PcbLayout,
    materialized: &crate::PcbMaterializationReport,
    tuned_routes: &[PcbRoute],
    minimum_clearance: &Real,
    evidence: &mut Vec<PhaseTuningRealizedZoneEvidence>,
) -> Option<PhaseTuningIssue> {
    for route in tuned_routes {
        let route_feature_exists = materialized
            .copper_features
            .iter()
            .any(|feature| feature.identity == MaterializedCopperIdentity::Route(route.id.clone()));
        if !route_feature_exists {
            return Some(PhaseTuningIssue::RealizedZoneMaterialization(format!(
                "materialized route {} is missing",
                route.id.as_str()
            )));
        }
        for zone in &layout.zones {
            if zone.net == route.net || zone.layer != route.layer {
                continue;
            }
            let zone_feature = materialized.copper_features.iter().find(|feature| {
                feature.identity == MaterializedCopperIdentity::Zone(zone.id.clone())
            });
            let Some(zone_feature) = zone_feature else {
                return Some(PhaseTuningIssue::RealizedZoneMaterialization(format!(
                    "materialized zone {} is missing",
                    zone.id.as_str()
                )));
            };
            let retained_islands = materialized
                .zone_realizations
                .iter()
                .find(|realization| realization.source == format!("zone:{}", zone.id.as_str()))
                .map(|realization: &ZoneMaterializationEvidence| realization.retained_islands);
            let Some(retained_islands) = retained_islands else {
                return Some(PhaseTuningIssue::RealizedZoneMaterialization(format!(
                    "zone realization evidence {} is missing",
                    zone.id.as_str()
                )));
            };
            let Some(required_clearance) = maximum_real(minimum_clearance, &zone.clearance) else {
                evidence.push(PhaseTuningRealizedZoneEvidence {
                    route: route.id.clone(),
                    zone: zone.id.clone(),
                    required_clearance: minimum_clearance.clone(),
                    realized_fill_empty: zone_feature.profile.is_empty(),
                    retained_islands,
                    status: PhaseTuningRealizedZoneStatus::Indeterminate,
                });
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: route.id.clone(),
                    obstacle: PhaseTuningObstacle::Zone(zone.id.clone()),
                });
            };
            let fill_empty = zone_feature.profile.is_empty();
            let clearance_is_sufficient = required_clearance
                .predicate_cmp(&zone.clearance)
                .is_some_and(|ordering| ordering != Ordering::Greater);
            let status = if fill_empty || clearance_is_sufficient {
                PhaseTuningRealizedZoneStatus::Clear
            } else {
                match realized_zone_intrusion_probe(
                    route,
                    &zone_feature.profile,
                    &zone.clearance,
                    &required_clearance,
                ) {
                    Some(true) => PhaseTuningRealizedZoneStatus::Collision,
                    Some(false) | None => PhaseTuningRealizedZoneStatus::Indeterminate,
                }
            };
            evidence.push(PhaseTuningRealizedZoneEvidence {
                route: route.id.clone(),
                zone: zone.id.clone(),
                required_clearance,
                realized_fill_empty: fill_empty,
                retained_islands,
                status,
            });
            match status {
                PhaseTuningRealizedZoneStatus::Clear => {}
                PhaseTuningRealizedZoneStatus::Collision => {
                    return Some(PhaseTuningIssue::ClearanceViolation {
                        route: route.id.clone(),
                        obstacle: PhaseTuningObstacle::Zone(zone.id.clone()),
                    });
                }
                PhaseTuningRealizedZoneStatus::Indeterminate => {
                    return Some(PhaseTuningIssue::IndeterminateClearance {
                        route: route.id.clone(),
                        obstacle: PhaseTuningObstacle::Zone(zone.id.clone()),
                    });
                }
            }
        }
    }
    None
}

#[cfg(feature = "geometry")]
/// Try both normal offsets at each quarter point of an orthogonal span.
/// Contact inside the additional clearance band proves intrusion. A miss
/// does not prove clearance. An unsupported or undecided probe returns `None`.
fn realized_zone_intrusion_probe(
    route: &PcbRoute,
    zone: &CurveRegion2,
    realized_clearance: &Real,
    required_clearance: &Real,
) -> Option<bool> {
    let route_half_width = (route.width.clone() / Real::from(2)).ok()?;
    let clearance_probe =
        ((realized_clearance.clone() + required_clearance.clone()) / Real::from(2)).ok()?;
    let normal_distance = route_half_width + clearance_probe;
    for segment in &route.segments {
        let PcbRouteSegment::Line(line) = segment else {
            return None;
        };
        let horizontal = line.start().y.predicate_eq(&line.end().y)?;
        let vertical = line.start().x.predicate_eq(&line.end().x)?;
        if !horizontal && !vertical {
            return None;
        }
        for numerator in [Real::one(), Real::from(2), Real::from(3)] {
            let fraction = (numerator / Real::from(4)).ok()?;
            let center = Point2::new(
                line.start().x.clone()
                    + (line.end().x.clone() - line.start().x.clone()) * fraction.clone(),
                line.start().y.clone() + (line.end().y.clone() - line.start().y.clone()) * fraction,
            );
            let probes = if horizontal {
                [
                    Point2::new(center.x.clone(), center.y.clone() - normal_distance.clone()),
                    Point2::new(center.x, center.y + normal_distance.clone()),
                ]
            } else {
                [
                    Point2::new(center.x.clone() - normal_distance.clone(), center.y.clone()),
                    Point2::new(center.x + normal_distance.clone(), center.y),
                ]
            };
            for probe in probes {
                let probe = hypercurve::Point2::new(probe.x, probe.y);
                match zone
                    .classify_point(&hypercurve::CurvePoint2::from(probe))
                    .ok()?
                {
                    RegionPointLocation::Inside | RegionPointLocation::Boundary => {
                        return Some(true);
                    }
                    RegionPointLocation::Outside => {}
                }
            }
        }
    }
    Some(false)
}

/// Keep diagnostic member attempts and known original lengths. A rejected
/// group supplies no atomic replacements, realized lengths or final skew.
fn rejected_phase(
    group: PhaseTuningGroupId,
    members: Vec<LengthTuningReport>,
    original_lengths: Vec<(crate::NetId, Real)>,
    issue: PhaseTuningIssue,
) -> PhaseTuningReport {
    PhaseTuningReport {
        group,
        status: PhaseTuningStatus::Rejected,
        members,
        original_lengths,
        realized_lengths: Vec::new(),
        realized_skew: None,
        issues: vec![issue],
        zone_collision_mode: PhaseTuningZoneCollisionMode::AuthoredBoundary,
        realized_zone_evidence: Vec::new(),
        tuned_routes: Vec::new(),
    }
}

/// Collect whole-net orthogonal lengths in pattern order. One unsupported
/// member prevents a group total from being reported.
fn phase_lengths(
    layout: &PcbLayout,
    patterns: &[&LengthTuningPattern],
) -> Option<Vec<(crate::NetId, Real)>> {
    patterns
        .iter()
        .map(|pattern| Some((pattern.net.clone(), net_orthogonal_length(layout, pattern)?)))
        .collect()
}

/// Subtract the least member length from the greatest. An empty group or
/// undecided extremum has no certified skew.
fn length_skew(lengths: &[(crate::NetId, Real)]) -> Option<Real> {
    let mut values = lengths.iter().map(|(_, length)| length);
    let first = values.next()?.clone();
    let (minimum, maximum) =
        values.try_fold((first.clone(), first), |(minimum, maximum), value| {
            Some((
                if value.predicate_cmp(&minimum)? == Ordering::Less {
                    value.clone()
                } else {
                    minimum
                },
                if value.predicate_cmp(&maximum)? == Ordering::Greater {
                    value.clone()
                } else {
                    maximum
                },
            ))
        })?;
    Some(maximum - minimum)
}

/// Check that the two explicitly selected routes are nonempty, same-layer
/// line chains related by one translation of the specified center spacing.
/// Compare both endpoints of corresponding spans. A refused equality gives
/// `None`. This correspondence alone does not certify edge clearance.
fn differential_routes_remain_coupled(
    layout: &PcbLayout,
    patterns: &[&LengthTuningPattern],
    pair: &crate::DifferentialPair,
) -> Option<bool> {
    let route_for_net = |net: &crate::NetId| {
        let pattern = patterns.iter().find(|pattern| &pattern.net == net)?;
        let route_id = pattern.route.as_ref()?;
        layout.routes.iter().find(|route| &route.id == route_id)
    };
    let (Some(positive), Some(negative)) =
        (route_for_net(&pair.positive), route_for_net(&pair.negative))
    else {
        return Some(false);
    };
    if positive.layer != negative.layer
        || positive.segments.len() != negative.segments.len()
        || positive.segments.is_empty()
    {
        return Some(false);
    }
    let center_spacing = pair.spacing.clone()
        + match ((positive.width.clone() + negative.width.clone()) / Real::from(2)).ok() {
            Some(half_widths) => half_widths,
            None => return Some(false),
        };
    let first_positive = positive.segments[0].start();
    let first_negative = negative.segments[0].start();
    let translation = Point2::new(
        first_negative.x.clone() - first_positive.x.clone(),
        first_negative.y.clone() - first_positive.y.clone(),
    );
    let translation_squared = translation.x.clone() * translation.x.clone()
        + translation.y.clone() * translation.y.clone();
    if !translation_squared.predicate_eq(&(center_spacing.clone() * center_spacing))? {
        return Some(false);
    }
    positive.segments.iter().zip(&negative.segments).try_fold(
        true,
        |coupled, (positive, negative)| {
            if !coupled
                || !matches!(
                    (positive, negative),
                    (PcbRouteSegment::Line(_), PcbRouteSegment::Line(_))
                )
            {
                return Some(false);
            }
            Some(
                (negative.start().x.clone() - positive.start().x.clone())
                    .predicate_eq(&translation.x)?
                    && (negative.start().y.clone() - positive.start().y.clone())
                        .predicate_eq(&translation.y)?
                    && (negative.end().x.clone() - positive.end().x.clone())
                        .predicate_eq(&translation.x)?
                    && (negative.end().y.clone() - positive.end().y.clone())
                        .predicate_eq(&translation.y)?,
            )
        },
    )
}

/// Check each changed route against same-layer foreign copper and active
/// keepouts using group clearance. Include authored and realized stitching
/// vias. Stop at the first failure. Only straight route segments participate.
fn phase_tuning_collision(
    circuit: &Circuit,
    layout: &PcbLayout,
    tuned_ids: &BTreeSet<RouteId>,
    minimum_clearance: &Real,
) -> Option<PhaseTuningIssue> {
    let stitching = match layout.realize_stitching_vias() {
        Ok(report) => report,
        Err(error) => return Some(PhaseTuningIssue::Stitching(error)),
    };
    for tuned in layout
        .routes
        .iter()
        .filter(|route| tuned_ids.contains(&route.id))
    {
        for other in &layout.routes {
            if other.id == tuned.id || other.net == tuned.net || other.layer != tuned.layer {
                continue;
            }
            let Some(half_widths) =
                ((tuned.width.clone() + other.width.clone()) / Real::from(2)).ok()
            else {
                return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                    tuned.id.clone(),
                ));
            };
            let required = half_widths + minimum_clearance.clone();
            let required_squared = required.clone() * required;
            for tuned_segment in &tuned.segments {
                let PcbRouteSegment::Line(tuned_line) = tuned_segment else {
                    return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                        tuned.id.clone(),
                    ));
                };
                for other_segment in &other.segments {
                    let PcbRouteSegment::Line(other_line) = other_segment else {
                        return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                            other.id.clone(),
                        ));
                    };
                    let Some(distance) = segment_segment_distance_squared(
                        tuned_line.start(),
                        tuned_line.end(),
                        other_line.start(),
                        other_line.end(),
                    ) else {
                        return Some(PhaseTuningIssue::IndeterminateClearance {
                            route: tuned.id.clone(),
                            obstacle: PhaseTuningObstacle::Route(other.id.clone()),
                        });
                    };
                    let Some(ordering) = distance.predicate_cmp(&required_squared) else {
                        return Some(PhaseTuningIssue::IndeterminateClearance {
                            route: tuned.id.clone(),
                            obstacle: PhaseTuningObstacle::Route(other.id.clone()),
                        });
                    };
                    if ordering == Ordering::Less {
                        return Some(PhaseTuningIssue::ClearanceViolation {
                            route: tuned.id.clone(),
                            obstacle: PhaseTuningObstacle::Route(other.id.clone()),
                        });
                    }
                }
            }
        }
        for via in layout.vias.iter().chain(&stitching.vias) {
            if via.net == tuned.net || tuned.layer < via.start_layer || tuned.layer > via.end_layer
            {
                continue;
            }
            let Some(half_widths) =
                ((tuned.width.clone() + via.land_diameter.clone()) / Real::from(2)).ok()
            else {
                return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                    tuned.id.clone(),
                ));
            };
            let required = half_widths + minimum_clearance.clone();
            let required_squared = required.clone() * required;
            for segment in &tuned.segments {
                let PcbRouteSegment::Line(line) = segment else {
                    return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                        tuned.id.clone(),
                    ));
                };
                let Some(distance) =
                    point_segment_distance_squared(&via.center, line.start(), line.end())
                else {
                    return Some(PhaseTuningIssue::IndeterminateClearance {
                        route: tuned.id.clone(),
                        obstacle: PhaseTuningObstacle::Via(via.id.clone()),
                    });
                };
                let Some(ordering) = distance.predicate_cmp(&required_squared) else {
                    return Some(PhaseTuningIssue::IndeterminateClearance {
                        route: tuned.id.clone(),
                        obstacle: PhaseTuningObstacle::Via(via.id.clone()),
                    });
                };
                if ordering == Ordering::Less {
                    return Some(PhaseTuningIssue::ClearanceViolation {
                        route: tuned.id.clone(),
                        obstacle: PhaseTuningObstacle::Via(via.id.clone()),
                    });
                }
            }
        }
        let Some(tuned_half_width) = (tuned.width.clone() / Real::from(2)).ok() else {
            return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                tuned.id.clone(),
            ));
        };
        for placement in &layout.placements {
            let Some(instance) = circuit
                .instances
                .iter()
                .find(|instance| instance.id == placement.instance)
            else {
                continue;
            };
            let Some(pattern) = layout
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)
            else {
                continue;
            };
            for pad in &pattern.pads {
                match pad.visible_on_layer(&layout.stackup, placement.side, Some(tuned.layer)) {
                    Some(true) => {}
                    Some(false) => continue,
                    None => return Some(PhaseTuningIssue::InvalidContract),
                }
                let pad_net = pattern
                    .pin_map
                    .iter()
                    .filter(|mapping| mapping.pad == pad.id)
                    .find_map(|mapping| {
                        instance
                            .pins
                            .iter()
                            .find(|binding| binding.pin == mapping.pin)
                            .map(|binding| &binding.net)
                    });
                if pad_net.is_some_and(|net| net == &tuned.net) {
                    continue;
                }
                let obstacle = PhaseTuningObstacle::Pad {
                    instance: placement.instance.clone(),
                    pad: pad.id.clone(),
                };
                let required = tuned_half_width.clone() + minimum_clearance.clone();
                if let Some(issue) =
                    route_pad_collision_issue(tuned, placement, pad, &required, obstacle)
                {
                    return Some(issue);
                }
            }
        }
        for zone in &layout.zones {
            if zone.net == tuned.net || zone.layer != tuned.layer {
                continue;
            }
            let Some(clearance) = maximum_real(minimum_clearance, &zone.clearance) else {
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: tuned.id.clone(),
                    obstacle: PhaseTuningObstacle::Zone(zone.id.clone()),
                });
            };
            let required = tuned_half_width.clone() + clearance;
            if let Some(issue) = route_polygon_collision_issue(
                tuned,
                &zone.boundary,
                &required,
                PhaseTuningObstacle::Zone(zone.id.clone()),
            ) {
                return Some(issue);
            }
        }
        for keepout in &layout.keepouts {
            let applies = matches!(keepout.scope, KeepoutScope::All)
                || matches!(
                    &keepout.scope,
                    KeepoutScope::Copper(layers) if layers.contains(&tuned.layer)
                );
            if !applies {
                continue;
            }
            let required = tuned_half_width.clone() + minimum_clearance.clone();
            if let Some(issue) = route_polygon_collision_issue(
                tuned,
                &keepout.boundary,
                &required,
                PhaseTuningObstacle::Keepout(keepout.id.clone()),
            ) {
                return Some(issue);
            }
        }
    }
    None
}

/// Check each line against the placed pad with the required radial expansion.
/// Distinguish a proved obstruction from an undecided predicate.
fn route_pad_collision_issue(
    route: &PcbRoute,
    placement: &crate::PcbPlacement,
    pad: &crate::LandPatternPad,
    required: &Real,
    obstacle: PhaseTuningObstacle,
) -> Option<PhaseTuningIssue> {
    for segment in &route.segments {
        let PcbRouteSegment::Line(line) = segment else {
            return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                route.id.clone(),
            ));
        };
        match segment_clear_of_placed_pad(
            line.start(),
            line.end(),
            placement,
            &pad.center,
            &pad.rotation_degrees,
            &pad.shape,
            required,
        ) {
            Some(true) => {}
            Some(false) => {
                return Some(PhaseTuningIssue::ClearanceViolation {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            }
            None => {
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            }
        }
    }
    None
}

/// Require both endpoints outside the obstacle and at least the requested
/// centerline distance to every closed polygon side. Report the first failure.
fn route_polygon_collision_issue(
    route: &PcbRoute,
    boundary: &[Point2],
    required: &Real,
    obstacle: PhaseTuningObstacle,
) -> Option<PhaseTuningIssue> {
    let required_squared = required.clone() * required.clone();
    for segment in &route.segments {
        let PcbRouteSegment::Line(line) = segment else {
            return Some(PhaseTuningIssue::UnsupportedCollisionGeometry(
                route.id.clone(),
            ));
        };
        for endpoint in [line.start(), line.end()] {
            let Some(location) =
                classify_point_ring_even_odd(boundary, endpoint, crate::PREDICATE_POLICY).value()
            else {
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            };
            if location != RingPointLocation::Outside {
                return Some(PhaseTuningIssue::ClearanceViolation {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            }
        }
        for index in 0..boundary.len() {
            let Some(distance) = segment_segment_distance_squared(
                line.start(),
                line.end(),
                &boundary[index],
                &boundary[(index + 1) % boundary.len()],
            ) else {
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            };
            let Some(ordering) = distance.predicate_cmp(&required_squared) else {
                return Some(PhaseTuningIssue::IndeterminateClearance {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            };
            if ordering == Ordering::Less {
                return Some(PhaseTuningIssue::ClearanceViolation {
                    route: route.id.clone(),
                    obstacle: obstacle.clone(),
                });
            }
        }
    }
    None
}

/// Choose the larger required clearance, keeping the first on equality.
/// Return `None` when the comparison is undecided.
fn maximum_real(first: &Real, second: &Real) -> Option<Real> {
    match first.predicate_cmp(second)? {
        Ordering::Less => Some(second.clone()),
        Ordering::Equal | Ordering::Greater => Some(first.clone()),
    }
}

/// Retain the known target and search counts but emit no group, member
/// patterns or realization for an unsuccessful search.
fn rejected_synthesis(
    group_id: PhaseTuningGroupId,
    target_length: Option<Real>,
    candidate_assemblies_available: usize,
    candidate_assemblies_considered: usize,
    issue: PhaseTuningSynthesisIssue,
) -> PhaseTuningSynthesisReport {
    PhaseTuningSynthesisReport {
        group_id,
        status: PhaseTuningSynthesisStatus::Rejected,
        target_length,
        candidate_assemblies_available,
        candidate_assemblies_considered,
        patterns: Vec::new(),
        group: None,
        realization: None,
        issues: vec![issue],
    }
}

/// For a satisfied member bound its first segment. Otherwise enumerate both
/// sides of every sufficiently long orthogonal span for the first matching
/// cycle count. Test board containment with half the route width before
/// retaining a candidate region. Atomic checks take place later.
fn tuning_synthesis_candidates(
    layout: &PcbLayout,
    net: &NetId,
    id: LengthTuningPatternId,
    original_length: &Real,
    target_length: &Real,
    policy: &PhaseTuningSynthesisPolicy,
) -> Result<Vec<LengthTuningPattern>, PhaseTuningSynthesisIssue> {
    match real_abs(&(original_length.clone() - target_length.clone()))
        .predicate_le(&policy.tolerance)
    {
        None => {
            return Err(PhaseTuningSynthesisIssue::IndeterminateOrdering(
                net.clone(),
            ));
        }
        Some(true) => {
            let route = layout
                .routes
                .iter()
                .find(|route| &route.net == net)
                .ok_or_else(|| PhaseTuningSynthesisIssue::UnknownNet(net.clone()))?;
            let points = route
                .segments
                .first()
                .map(|segment| vec![segment.start().clone(), segment.end().clone()])
                .ok_or_else(|| PhaseTuningSynthesisIssue::UnknownNet(net.clone()))?;
            return Ok(vec![LengthTuningPattern {
                id,
                net: net.clone(),
                route: Some(route.id.clone()),
                region: synthesis_region(
                    &points,
                    &(policy.amplitude.clone() + policy.region_margin.clone()),
                )
                .ok_or_else(|| PhaseTuningSynthesisIssue::NoEligibleSpan(net.clone()))?,
                target_length: target_length.clone(),
                tolerance: policy.tolerance.clone(),
                amplitude: policy.amplitude.clone(),
                pitch: policy.pitch.clone(),
                maximum_cycles: policy.maximum_cycles,
                side: LengthTuningSide::Left,
            }]);
        }
        Some(false) => {}
    }
    let mut cycles = None;
    for candidate in 1..=policy.maximum_cycles {
        let added = policy.amplitude.clone() * Real::from(candidate.saturating_mul(2) as u128);
        match real_abs(&(original_length.clone() + added - target_length.clone()))
            .predicate_le(&policy.tolerance)
        {
            Some(true) => {
                cycles = Some(candidate);
                break;
            }
            Some(false) => {}
            None => {
                return Err(PhaseTuningSynthesisIssue::IndeterminateOrdering(
                    net.clone(),
                ));
            }
        }
    }
    let Some(cycles) = cycles else {
        return Err(PhaseTuningSynthesisIssue::UnreachableTarget(net.clone()));
    };
    let required_forward = policy.pitch.clone() * Real::from(cycles.saturating_mul(2) as u128);
    let mut candidates = Vec::new();
    let boundary = layout
        .outline
        .boundary_geometry(PredicatePolicy::STRICT)
        .map_err(|_| PhaseTuningSynthesisIssue::IndeterminateBoardBoundary(net.clone()))?;
    let mut indeterminate_boundary = false;
    for route in layout.routes.iter().filter(|route| &route.net == net) {
        let route_radius = (route.width.clone() / Real::from(2))
            .map_err(|_| PhaseTuningSynthesisIssue::NoEligibleSpan(net.clone()))?;
        for segment in &route.segments {
            let PcbRouteSegment::Line(line) = segment else {
                continue;
            };
            let Some(span) = orthogonal_line_length(line.start(), line.end()) else {
                continue;
            };
            match span.predicate_lt(&required_forward) {
                Some(true) => continue,
                Some(false) => {}
                None => {
                    return Err(PhaseTuningSynthesisIssue::IndeterminateOrdering(
                        net.clone(),
                    ));
                }
            }
            for side in [LengthTuningSide::Left, LengthTuningSide::Right] {
                let draft = LengthTuningPattern {
                    id: id.clone(),
                    net: net.clone(),
                    route: Some(route.id.clone()),
                    region: Vec::new(),
                    target_length: target_length.clone(),
                    tolerance: policy.tolerance.clone(),
                    amplitude: policy.amplitude.clone(),
                    pitch: policy.pitch.clone(),
                    maximum_cycles: policy.maximum_cycles,
                    side,
                };
                let Some(points) = tuning_points(line.start(), line.end(), cycles, &draft) else {
                    continue;
                };
                let inside_board = points.windows(2).try_fold(true, |inside, pair| {
                    if !inside {
                        return Some(false);
                    }
                    match boundary
                        .contains_segment(
                            &pair[0],
                            &pair[1],
                            route_radius.clone(),
                            PredicatePolicy::STRICT,
                        )
                        .ok()?
                    {
                        Classification::Decided(decision) => Some(decision),
                        Classification::Uncertain(_) => None,
                    }
                });
                match inside_board {
                    Some(true) => {}
                    Some(false) => continue,
                    None => {
                        indeterminate_boundary = true;
                        continue;
                    }
                }
                let Some(region) = synthesis_region(&points, &policy.region_margin) else {
                    continue;
                };
                candidates.push(LengthTuningPattern { region, ..draft });
            }
        }
    }
    if candidates.is_empty() {
        Err(if indeterminate_boundary {
            PhaseTuningSynthesisIssue::IndeterminateBoardBoundary(net.clone())
        } else {
            PhaseTuningSynthesisIssue::NoEligibleSpan(net.clone())
        })
    } else {
        Ok(candidates)
    }
}

/// Enclose every proposed vertex in an axis-aligned rectangle padded by
/// `margin`. Missing points, undecided limits or a collapsed axis return `None`.
fn synthesis_region(points: &[Point2], margin: &Real) -> Option<Vec<Point2>> {
    let first = points.first()?;
    let mut min_x = first.x.clone();
    let mut max_x = first.x.clone();
    let mut min_y = first.y.clone();
    let mut max_y = first.y.clone();
    for point in &points[1..] {
        if point.x.predicate_cmp(&min_x)? == Ordering::Less {
            min_x = point.x.clone();
        }
        if point.x.predicate_cmp(&max_x)? == Ordering::Greater {
            max_x = point.x.clone();
        }
        if point.y.predicate_cmp(&min_y)? == Ordering::Less {
            min_y = point.y.clone();
        }
        if point.y.predicate_cmp(&max_y)? == Ordering::Greater {
            max_y = point.y.clone();
        }
    }
    min_x -= margin.clone();
    max_x += margin.clone();
    min_y -= margin.clone();
    max_y += margin.clone();
    if min_x.predicate_eq(&max_x)? || min_y.predicate_eq(&max_y)? {
        return None;
    }
    Some(vec![
        Point2::new(min_x.clone(), min_y.clone()),
        Point2::new(max_x.clone(), min_y),
        Point2::new(max_x, max_y.clone()),
        Point2::new(min_x, max_y),
    ])
}

/// Construct each nonzero orthogonal leg only after checking every relevant
/// routing region. A permitted layer and direction need no contact predicate.
/// Otherwise require proof that the closed segment misses the region.
fn tuning_segments(
    layout: &PcbLayout,
    source: &PcbRoute,
    points: &[Point2],
) -> Result<Vec<PcbRouteSegment>, LengthTuningIssue> {
    let mut segments = Vec::new();
    for pair in points.windows(2) {
        let start = &pair[0];
        let end = &pair[1];
        let direction = match (start.x.predicate_eq(&end.x), start.y.predicate_eq(&end.y)) {
            (Some(true), Some(true)) => continue,
            (Some(true), Some(false)) => crate::RouteDirection::Vertical,
            (Some(false), Some(true)) => crate::RouteDirection::Horizontal,
            (Some(false), Some(false)) => return Err(LengthTuningIssue::UnsupportedNetGeometry),
            _ => return Err(LengthTuningIssue::IndeterminateOrdering),
        };
        for region in &layout.rules.route_constraint_regions {
            if !constraint_selects_net(&region.nets, &source.net)
                || (region.allowed_layers.contains(&source.layer)
                    && region.allowed_directions.contains(&direction))
            {
                continue;
            }
            match edge_touches_region(start, end, &region.boundary) {
                Some(false) => {}
                Some(true) => {
                    return Err(LengthTuningIssue::RouteConstraintViolation {
                        route: source.id.clone(),
                        region: region.id.clone(),
                    });
                }
                None => {
                    return Err(LengthTuningIssue::IndeterminateRouteConstraint {
                        route: source.id.clone(),
                        region: region.id.clone(),
                    });
                }
            }
        }
        let line = LinePathSegment::new(start.clone(), end.clone(), crate::PREDICATE_POLICY)
            .map_err(|_| LengthTuningIssue::IndeterminateOrdering)?;
        segments.push(PcbRouteSegment::Line(line));
    }
    Ok(segments)
}

/// Keep known lengths and the reason for declining a pattern, without
/// publishing a replacement or claiming a completed cycle.
fn rejected(
    pattern: LengthTuningPatternId,
    original_length: Option<Real>,
    target_length: Option<Real>,
    issue: LengthTuningIssue,
) -> LengthTuningReport {
    LengthTuningReport {
        pattern,
        status: LengthTuningStatus::Rejected,
        original_length,
        realized_length: None,
        target_length,
        cycles: 0,
        route: None,
        segment_index: None,
        issues: vec![issue],
        tuned_route: None,
    }
}

/// Return the first positive cycle count meeting the absolute tolerance,
/// `Ok(None)` when the bound is exhausted, or an error on refused ordering.
fn matching_cycle_count(
    original_length: &Real,
    pattern: &LengthTuningPattern,
) -> Result<Option<usize>, ()> {
    for cycles in 1..=pattern.maximum_cycles {
        let added = pattern.amplitude.clone() * Real::from(cycles.saturating_mul(2) as u128);
        match real_abs(&(original_length.clone() + added - pattern.target_length.clone()))
            .predicate_le(&pattern.tolerance)
        {
            Some(true) => return Ok(Some(cycles)),
            Some(false) => {}
            None => return Err(()),
        }
    }
    Ok(None)
}

/// Measure every route of the pattern net. Its optional route selector
/// restricts where to insert cycles, independent of this total.
fn net_orthogonal_length(layout: &PcbLayout, pattern: &LengthTuningPattern) -> Option<Real> {
    net_orthogonal_length_for_net(layout, &pattern.net)
}

/// Sum axis lengths over all matching centerlines, excluding via depth.
/// No matching routes sum to zero. A curve or unproved axis returns `None`.
fn net_orthogonal_length_for_net(layout: &PcbLayout, net: &NetId) -> Option<Real> {
    layout
        .routes
        .iter()
        .filter(|route| &route.net == net)
        .try_fold(Real::zero(), |total, route| {
            route
                .segments
                .iter()
                .try_fold(total, |route_total, segment| {
                    let PcbRouteSegment::Line(line) = segment else {
                        return None;
                    };
                    Some(route_total + orthogonal_line_length(line.start(), line.end())?)
                })
        })
}

/// Use the absolute change on the varying axis when either coordinate is
/// proved equal. Otherwise return `None`, including for undecided alignment.
fn orthogonal_line_length(start: &Point2, end: &Point2) -> Option<Real> {
    match (start.x.predicate_cmp(&end.x), start.y.predicate_cmp(&end.y)) {
        (Some(Ordering::Equal), _) => Some(real_abs(&(end.y.clone() - start.y.clone()))),
        (_, Some(Ordering::Equal)) => Some(real_abs(&(end.x.clone() - start.x.clone()))),
        _ => None,
    }
}

/// Follow the directed orthogonal span from its start, advancing twice by
/// one pitch and making one perpendicular excursion and return per cycle.
/// Append any remaining straight run. Require a decided direction and end.
fn tuning_points(
    start: &Point2,
    end: &Point2,
    cycles: usize,
    pattern: &LengthTuningPattern,
) -> Option<Vec<Point2>> {
    let (forward_x, forward_y) = if start.y.predicate_cmp(&end.y) == Some(Ordering::Equal) {
        (
            direction_sign(&(end.x.clone() - start.x.clone()))?,
            Real::zero(),
        )
    } else if start.x.predicate_cmp(&end.x) == Some(Ordering::Equal) {
        (
            Real::zero(),
            direction_sign(&(end.y.clone() - start.y.clone()))?,
        )
    } else {
        return None;
    };
    let side = match pattern.side {
        LengthTuningSide::Left => Real::one(),
        LengthTuningSide::Right => -Real::one(),
    };
    let perpendicular_x = -forward_y.clone() * side.clone();
    let perpendicular_y = forward_x.clone() * side;
    let mut cursor = start.clone();
    let mut points = vec![cursor.clone()];
    for _ in 0..cycles {
        cursor = Point2::new(
            cursor.x.clone() + forward_x.clone() * pattern.pitch.clone(),
            cursor.y.clone() + forward_y.clone() * pattern.pitch.clone(),
        );
        points.push(cursor.clone());
        cursor = Point2::new(
            cursor.x.clone() + perpendicular_x.clone() * pattern.amplitude.clone(),
            cursor.y.clone() + perpendicular_y.clone() * pattern.amplitude.clone(),
        );
        points.push(cursor.clone());
        cursor = Point2::new(
            cursor.x.clone() + forward_x.clone() * pattern.pitch.clone(),
            cursor.y.clone() + forward_y.clone() * pattern.pitch.clone(),
        );
        points.push(cursor.clone());
        cursor = Point2::new(
            cursor.x.clone() - perpendicular_x.clone() * pattern.amplitude.clone(),
            cursor.y.clone() - perpendicular_y.clone() * pattern.amplitude.clone(),
        );
        points.push(cursor.clone());
    }
    if cursor.x.predicate_ne(&end.x)? || cursor.y.predicate_ne(&end.y)? {
        points.push(end.clone());
    }
    Some(points)
}

/// Return an exact unit step along a proved nonzero displacement.
/// Zero and unresolved signs give no direction.
fn direction_sign(value: &Real) -> Option<Real> {
    match value.predicate_cmp(&Real::zero())? {
        Ordering::Less => Some(-Real::one()),
        Ordering::Greater => Some(Real::one()),
        Ordering::Equal => None,
    }
}

/// Check the entire centerline in the closed tuning polygon. Once proper
/// crossings are excluded, every change of membership in the interior
/// of a leg occurs at a polygon vertex. Split at those vertices, including
/// overlap endpoints. Each open interval then has constant membership, so
/// one exact midpoint decides it. An unresolved predicate returns `None`.
fn polyline_inside_region(points: &[Point2], region: &[Point2]) -> Option<bool> {
    let inside = |point: &Point2| {
        classify_point_ring_even_odd(region, point, crate::PREDICATE_POLICY)
            .value()
            .map(|location| location != RingPointLocation::Outside)
    };
    for point in points {
        if !inside(point)? {
            return Some(false);
        }
    }
    let mut cuts = Vec::new();
    for segment in points.windows(2) {
        cuts.clear();
        for (index, vertex) in region.iter().enumerate() {
            match classify_segment_intersection(
                &segment[0],
                &segment[1],
                vertex,
                &region[(index + 1) % region.len()],
                crate::PREDICATE_POLICY,
            )
            .value()?
            {
                SegmentIntersection::Proper => return Some(false),
                SegmentIntersection::Disjoint => continue,
                _ => {}
            }
            if cuts.is_empty() {
                cuts.extend([&segment[0], &segment[1]]);
            }
            // An edge can touch at its far endpoint. Its successor processes
            // that vertex. Only strict interior contacts add a cut.
            for i in 1..cuts.len() {
                match classify_point_segment(cuts[i - 1], cuts[i], vertex, crate::PREDICATE_POLICY)
                    .value()?
                {
                    PointSegmentLocation::OnSegment => {
                        cuts.insert(i, vertex);
                        break;
                    }
                    PointSegmentLocation::OnEndpoint => break,
                    _ => {}
                }
            }
        }
        for ends in cuts.windows(2) {
            let midpoint = Point2::new(
                ((&ends[0].x + &ends[1].x) / Real::from(2)).ok()?,
                ((&ends[0].y + &ends[1].y) / Real::from(2)).ok()?,
            );
            if !inside(&midpoint)? {
                return Some(false);
            }
        }
    }
    Some(true)
}

/// Retain the exact magnitude of a signed coordinate change or deviation.
fn real_abs(value: &Real) -> Real {
    value.abs()
}
