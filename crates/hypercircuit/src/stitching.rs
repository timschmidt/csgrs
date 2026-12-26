//! Deterministic realization of retained copper-zone stitching-via intent.

use crate::predicate::RealPredicateExt as _;
use hypersolve::work_budget::{self, BudgetExceeded};
use std::cmp::Ordering;

use hypercurve::{Classification, UncertaintyReason};
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperlimit::{RingPointLocation, classify_point_ring_even_odd};
use hyperpath::TraceLayer;
use hyperreal::{Real, RealSign};

use crate::{
    BoardBoundaryGeometry, BoardBoundaryGeometryError, CopperZone, CopperZoneStitchingPolicy,
    PcbKeepout, PcbLayout, PcbVia, Plating, StackupLayerKind, ViaId, ViaMaskDisposition, ZoneId,
};

impl CopperZoneStitchingPolicy {
    /// Check grid pitch, copper and drill sizes, clearance, layer span, cap and
    /// open-mask diameter in layout-validation order. An unresolved scalar
    /// comparison prevents grid traversal under the strict circuit policy.
    pub(crate) fn admits(
        &self,
        zone: TraceLayer,
        has_conductor: impl Fn(TraceLayer) -> bool,
    ) -> Option<bool> {
        let required_pitch =
            self.land_diameter.clone() + &self.edge_clearance + &self.edge_clearance;
        if self.pitch.predicate_sign()? != RealSign::Positive
            || self.edge_clearance.predicate_sign()? == RealSign::Negative
            || self.land_diameter.predicate_sign()? != RealSign::Positive
            || self.drill_diameter.predicate_sign()? != RealSign::Positive
            || self.drill_diameter.predicate_cmp(&self.land_diameter)? == Ordering::Greater
            || self.pitch.predicate_cmp(&required_pitch)? == Ordering::Less
            || self.start_layer > zone
            || zone > self.end_layer
            || self.start_layer >= self.end_layer
            || !crate::layout::conductor_span_present(
                self.start_layer,
                self.end_layer,
                has_conductor,
            )
            || self.maximum_vias == 0
        {
            return Some(false);
        }
        for mask in [&self.mask.front, &self.mask.back] {
            if let ViaMaskDisposition::Open { margin } = mask
                && (self.land_diameter.clone() + margin + margin).predicate_sign()?
                    != RealSign::Positive
            {
                return Some(false);
            }
        }
        Some(true)
    }
}

/// A resource denial that discards every generated via and all partial traversal evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ZoneStitchingError {
    /// The next center would exceed this zone's configured candidate count.
    CandidateLimit {
        /// Authored zone whose traversal requested another site.
        zone: ZoneId,
        /// Number of sites already examined, equal to the configured limit.
        limit: usize,
    },
    /// A shared solver scope denied work or observed cancellation.
    WorkDenied(
        /// Original resource, usage and denied request.
        BudgetExceeded,
    ),
}

impl std::fmt::Display for ZoneStitchingError {
    /// Describe the exhausted candidate limit or preserve the solver's resource diagnostic.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::CandidateLimit { zone, limit } => write!(
                f,
                "zone {} needs another stitching candidate after {limit} sites",
                zone.as_str()
            ),
            Self::WorkDenied(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for ZoneStitchingError {
    /// Expose the original solver denial when one stopped the grid.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(source) => Some(source),
            Self::CandidateLimit { .. } => None,
        }
    }
}

/// Poll the ambient scope without charging an algebraic promotion or refinement for a grid site.
fn check_stitching_work() -> Result<(), ZoneStitchingError> {
    work_budget::consume(work_budget::WorkKind::Cancellation, 0)
        .map_err(ZoneStitchingError::WorkDenied)
}

/// Why grid admission or traversal stopped before the next center could be tested.
#[cfg_attr(feature = "geometry", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ZoneStitchingStop {
    /// The authored zone has fewer than three vertices.
    InvalidZoneBoundary,
    /// The zone's copper layer is absent from the board stackup.
    MissingZoneLayer,
    /// A dimension, spacing, layer span, output cap or mask aperture failed validation.
    InvalidPolicy,
    /// Strict arithmetic could not decide a policy precondition.
    UndecidedPolicy,
    /// A vertex extremum or row/column extent had no strict ordering.
    UndecidedGridExtent,
    /// The shared board exterior or cutouts failed admission.
    BoardConstruction,
}

/// First board failure observed in source-zone and grid traversal order.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ZoneStitchingBoardFailure {
    /// The common substrate could not be built before testing grid points.
    Construction(
        /// Original board construction context and kernel cause.
        BoardBoundaryGeometryError,
    ),
    /// Hypercurve rejected a board clearance query.
    Query {
        /// Zone whose grid supplied the center.
        zone: ZoneId,
        /// Zero-based row and column of the failed candidate.
        grid: [usize; 2],
        /// Original board query and kernel failure.
        source: BoardBoundaryGeometryError,
    },
    /// Strict containment of this clearance disc could not be decided.
    Undecided {
        /// Zone whose grid supplied the center.
        zone: ZoneId,
        /// Zero-based row and column of the undecided candidate.
        grid: [usize; 2],
        /// Reason returned by the substrate classifier.
        reason: UncertaintyReason,
    },
}

/// Candidate rejection counts retained for one zone stitching realization.
#[cfg_attr(feature = "geometry", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ZoneStitchingRejectionCounts {
    /// Land did not fit inside the authored zone boundary.
    pub outside_zone: usize,
    /// The clearance disc extended beyond the substrate or into a cutout.
    pub board_or_cutout: usize,
    /// A via, all-feature or overlapping copper-layer keepout rejected the land.
    pub keepout: usize,
    /// The generated land conflicted with an authored or earlier generated via.
    pub via_collision: usize,
    /// A generated identity collided with an authored or earlier generated via identity.
    pub id_collision: usize,
    /// Examined candidates with a failed or undecided containment or distance test.
    /// Historical reports can also include unresolved grid bounds in this count.
    pub indeterminate: usize,
}

/// Deterministic realization evidence for one retained zone policy.
#[cfg_attr(feature = "geometry", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ZoneStitchingEvidence {
    /// Stable source zone.
    pub zone: String,
    /// Grid candidates examined in row-major order.
    pub candidates: usize,
    /// Plated vias accepted from those candidates.
    pub accepted: usize,
    /// Candidate rejection accounting.
    pub rejected: ZoneStitchingRejectionCounts,
    /// Admission or grid-extent failure. Older manifests omit this field.
    #[cfg_attr(
        feature = "geometry",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub stop: Option<ZoneStitchingStop>,
    /// The authored maximum-via bound stopped further search.
    pub truncated: bool,
}

impl ZoneStitchingEvidence {
    /// Whether setup succeeded and the search finished with all candidates classified and named.
    pub fn is_complete(&self) -> bool {
        self.stop.is_none()
            && self.rejected.indeterminate == 0
            && self.rejected.id_collision == 0
            && !self.truncated
    }
}

/// Generated vias and per-zone accounting, including partial runs.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ZoneStitchingReport {
    /// Derived plated vias in source-zone, row-major order. [`PcbLayout::resolved_vias`] prepends the authored vias.
    pub vias: Vec<PcbVia>,
    /// First board construction, query or predicate failure in the live realization.
    /// Setup stops identify each affected zone. Failed or undecided board queries
    /// count toward the candidate rejection total for their zone.
    pub first_board_failure: Option<ZoneStitchingBoardFailure>,
    /// One evidence record per zone carrying stitching intent.
    pub evidence: Vec<ZoneStitchingEvidence>,
}

impl ZoneStitchingReport {
    /// Require every zone to finish grid traversal with decided candidates and unique via IDs.
    pub fn is_complete(&self) -> bool {
        self.evidence.iter().all(ZoneStitchingEvidence::is_complete)
    }
}

impl PcbLayout {
    /// Realize the square grid for each stitched zone using strict board and
    /// clearance decisions. A failed precondition leaves that zone empty.
    /// Candidate failures can leave a partial grid. Inspect the evidence
    /// before using those vias as a completed realization.
    ///
    /// The maximum-via count bounds accepted output. The optional per-zone
    /// candidate limit counts each examined center. A resource denial, including
    /// cancellation from an enclosing solver scope, discards the entire report.
    ///
    /// Test the land radius plus edge clearance against via and all-feature
    /// exclusions and copper exclusions on any connected layer. Exact
    /// clearance equality passes. An undecided distance leaves a partial grid.
    ///
    /// Grid origins are derived from each zone's exact lower bound plus the
    /// authored land-radius/edge inset. Candidate order and ids are therefore
    /// stable under unrelated board edits.
    pub fn realize_stitching_vias(&self) -> Result<ZoneStitchingReport, ZoneStitchingError> {
        check_stitching_work()?;
        let mut report = ZoneStitchingReport::default();
        let board_boundary = std::cell::OnceCell::new();
        for zone in &self.zones {
            check_stitching_work()?;
            let Some(policy) = &zone.stitching else {
                continue;
            };
            let mut evidence = ZoneStitchingEvidence {
                zone: zone.id.as_str().into(),
                candidates: 0,
                accepted: 0,
                rejected: ZoneStitchingRejectionCounts::default(),
                truncated: false,
                stop: None,
            };
            let has_conductor = |id| {
                self.stackup.layers.iter().any(
                    |layer| matches!(layer.kind, StackupLayerKind::Conductor(index) if index == id),
                )
            };
            evidence.stop = if zone.boundary.len() < 3 {
                Some(ZoneStitchingStop::InvalidZoneBoundary)
            } else if !has_conductor(zone.layer) {
                Some(ZoneStitchingStop::MissingZoneLayer)
            } else {
                match policy.admits(zone.layer, has_conductor) {
                    Some(true) => None,
                    Some(false) => Some(ZoneStitchingStop::InvalidPolicy),
                    None => Some(ZoneStitchingStop::UndecidedPolicy),
                }
            };
            if evidence.stop.is_some() {
                report.evidence.push(evidence);
                continue;
            }
            let board_boundary = match board_boundary.get_or_init(|| {
                crate::layout::certified_boundary(
                    self.outline.boundary_geometry(PredicatePolicy::STRICT),
                )
            }) {
                Ok(board) => board,
                Err(source) => {
                    report.first_board_failure.get_or_insert_with(|| {
                        ZoneStitchingBoardFailure::Construction(source.clone())
                    });
                    evidence.stop = Some(ZoneStitchingStop::BoardConstruction);
                    report.evidence.push(evidence);
                    continue;
                }
            };
            let Some((min, max)) = polygon_bounds(&zone.boundary) else {
                evidence.stop = Some(ZoneStitchingStop::UndecidedGridExtent);
                report.evidence.push(evidence);
                continue;
            };
            let half_land = (policy.land_diameter.clone() / Real::from(2))
                .expect("division by nonzero exact integer");
            let inset = half_land.clone() + policy.edge_clearance.clone();
            let max_x = max.x - inset.clone();
            let max_y = max.y - inset.clone();
            let mut y = min.y + inset.clone();
            let mut row = 0_usize;
            let keepouts = self.keepouts.iter().filter(|keepout| {
                keepout
                    .scope
                    .applies_to_via(policy.start_layer, policy.end_layer)
            });
            'rows: loop {
                check_stitching_work()?;
                match y.predicate_cmp(&max_y) {
                    Some(Ordering::Greater) => break,
                    Some(Ordering::Less | Ordering::Equal) => {}
                    None => {
                        evidence.stop = Some(ZoneStitchingStop::UndecidedGridExtent);
                        break;
                    }
                }
                let mut x = min.x.clone() + inset.clone();
                let mut column = 0_usize;
                loop {
                    check_stitching_work()?;
                    match x.predicate_cmp(&max_x) {
                        // The first column is identical on every row.
                        Some(Ordering::Greater) if column == 0 => break 'rows,
                        Some(Ordering::Greater) => break,
                        Some(Ordering::Less | Ordering::Equal) => {}
                        None => {
                            evidence.stop = Some(ZoneStitchingStop::UndecidedGridExtent);
                            break 'rows;
                        }
                    }
                    if evidence.accepted == policy.maximum_vias {
                        evidence.truncated = true;
                        break 'rows;
                    }
                    if policy.maximum_candidates == Some(evidence.candidates) {
                        check_stitching_work()?;
                        return Err(ZoneStitchingError::CandidateLimit {
                            zone: zone.id.clone(),
                            limit: evidence.candidates,
                        });
                    }
                    evidence.candidates += 1;
                    let center = Point2::new(x.clone(), y.clone());
                    match candidate_status(
                        keepouts.clone(),
                        board_boundary,
                        zone,
                        &center,
                        &inset,
                        &half_land,
                        self.vias.iter().chain(&report.vias),
                    ) {
                        CandidateStatus::Accept => {
                            let id =
                                ViaId::new(format!("{}-stitch-{row}-{column}", zone.id.as_str()))
                                    .expect("generated stitching via id is nonempty");
                            if self.vias.iter().chain(&report.vias).any(|via| via.id == id) {
                                evidence.rejected.id_collision += 1;
                            } else {
                                let via = PcbVia {
                                    id,
                                    net: zone.net.clone(),
                                    start_layer: policy.start_layer,
                                    end_layer: policy.end_layer,
                                    center,
                                    land_diameter: policy.land_diameter.clone(),
                                    drill_diameter: policy.drill_diameter.clone(),
                                    plating: Plating::Plated,
                                    mask: policy.mask.clone(),
                                };
                                report.vias.push(via);
                                evidence.accepted += 1;
                            }
                        }
                        CandidateStatus::OutsideZone => evidence.rejected.outside_zone += 1,
                        CandidateStatus::BoardOrCutout => {
                            evidence.rejected.board_or_cutout += 1;
                        }
                        CandidateStatus::Keepout => evidence.rejected.keepout += 1,
                        CandidateStatus::ViaCollision => evidence.rejected.via_collision += 1,
                        CandidateStatus::BoardError(source) => {
                            report.first_board_failure.get_or_insert_with(|| {
                                ZoneStitchingBoardFailure::Query {
                                    zone: zone.id.clone(),
                                    grid: [row, column],
                                    source,
                                }
                            });
                            evidence.rejected.indeterminate += 1;
                        }
                        CandidateStatus::BoardUndecided(reason) => {
                            report.first_board_failure.get_or_insert_with(|| {
                                ZoneStitchingBoardFailure::Undecided {
                                    zone: zone.id.clone(),
                                    grid: [row, column],
                                    reason,
                                }
                            });
                            evidence.rejected.indeterminate += 1;
                        }
                        CandidateStatus::Indeterminate => evidence.rejected.indeterminate += 1,
                    }
                    x += policy.pitch.clone();
                    column += 1;
                }
                y += policy.pitch.clone();
                row += 1;
            }
            report.evidence.push(evidence);
        }
        check_stitching_work()?;
        Ok(report)
    }

    /// Returns authored vias followed by deterministic zone-derived vias.
    pub fn resolved_vias(&self) -> Result<ZoneStitchingReport, ZoneStitchingError> {
        let mut report = self.realize_stitching_vias()?;
        let mut vias = self.vias.clone();
        vias.append(&mut report.vias);
        report.vias = vias;
        check_stitching_work()?;
        Ok(report)
    }
}

/// First decisive rejection, board failure or acceptance of one row-major grid point.
enum CandidateStatus {
    /// The candidate can be emitted after checking its generated identity.
    Accept,
    /// The clearance disc did not fit strictly inside the zone at its center.
    OutsideZone,
    /// The substrate rejected the clearance disc.
    BoardOrCutout,
    /// The disc touched a forbidden interior or violated keepout clearance.
    Keepout,
    /// A prior via land was too close to this center.
    ViaCollision,
    /// A zone, keepout or via predicate lacked a strict decision.
    Indeterminate,
    /// The board operation failed during a candidate test.
    BoardError(
        /// Original board error.
        BoardBoundaryGeometryError,
    ),
    /// Board membership retained a specific unresolved condition.
    BoardUndecided(
        /// Reason the clearance decision could not complete.
        UncertaintyReason,
    ),
}

/// Check the zone, board, applicable keepouts and prior lands in that order.
/// The boundary radius includes the edge clearance once.
fn candidate_status<'a, 'b>(
    keepouts: impl Iterator<Item = &'a PcbKeepout>,
    board_boundary: &BoardBoundaryGeometry,
    zone: &CopperZone,
    center: &Point2,
    boundary_radius: &Real,
    land_radius: &Real,
    prior_vias: impl Iterator<Item = &'b PcbVia>,
) -> CandidateStatus {
    match circle_within_polygon(&zone.boundary, center, boundary_radius) {
        Some(true) => {}
        Some(false) => return CandidateStatus::OutsideZone,
        None => return CandidateStatus::Indeterminate,
    }
    match crate::layout::certified_boundary(board_boundary.contains_disc(
        center,
        boundary_radius.clone(),
        PredicatePolicy::STRICT,
    )) {
        Ok(Classification::Decided(true)) => {}
        Ok(Classification::Decided(false)) => return CandidateStatus::BoardOrCutout,
        Ok(Classification::Uncertain(reason)) => return CandidateStatus::BoardUndecided(reason),
        Err(source) => return CandidateStatus::BoardError(source),
    }
    for keepout in keepouts {
        if work_budget::exhaustion().is_some() {
            return CandidateStatus::Indeterminate;
        }
        match circle_disjoint_from_polygon(&keepout.boundary, center, boundary_radius) {
            Some(true) => {}
            Some(false) => return CandidateStatus::Keepout,
            None => return CandidateStatus::Indeterminate,
        }
    }
    let edge_clearance = boundary_radius.clone() - land_radius.clone();
    for via in prior_vias {
        if work_budget::exhaustion().is_some() {
            return CandidateStatus::Indeterminate;
        }
        let other_radius =
            (via.land_diameter.clone() / Real::from(2)).expect("division by nonzero exact integer");
        let required = land_radius.clone() + other_radius + edge_clearance.clone();
        let dx = center.x.clone() - via.center.x.clone();
        let dy = center.y.clone() - via.center.y.clone();
        match (dx.clone() * dx + dy.clone() * dy).predicate_cmp(&(required.clone() * required)) {
            Some(Ordering::Less) => return CandidateStatus::ViaCollision,
            Some(Ordering::Equal | Ordering::Greater) => {}
            None => return CandidateStatus::Indeterminate,
        }
    }
    CandidateStatus::Accept
}

/// Find exact vertex extrema. Empty input or an undecided coordinate order supplies no grid bounds.
fn polygon_bounds(points: &[Point2]) -> Option<(Point2, Point2)> {
    let first = points.first()?.clone();
    let mut min = first.clone();
    let mut max = first;
    for point in points.iter().skip(1) {
        if work_budget::exhaustion().is_some() {
            return None;
        }
        if point.x.predicate_cmp(&min.x)? == Ordering::Less {
            min.x = point.x.clone();
        }
        if point.y.predicate_cmp(&min.y)? == Ordering::Less {
            min.y = point.y.clone();
        }
        if point.x.predicate_cmp(&max.x)? == Ordering::Greater {
            max.x = point.x.clone();
        }
        if point.y.predicate_cmp(&max.y)? == Ordering::Greater {
            max.y = point.y.clone();
        }
    }
    Some((min, max))
}

/// Require strict interior center membership under even-odd fill and radius clearance from every closing edge.
fn circle_within_polygon(points: &[Point2], center: &Point2, radius: &Real) -> Option<bool> {
    if classify_point_ring_even_odd(points, center, crate::PREDICATE_POLICY).value()?
        != RingPointLocation::Inside
    {
        return Some(false);
    }
    polygon_edges_clear(points, center, radius)
}

/// Require strict exterior center membership under even-odd fill and clearance from every segment.
fn circle_disjoint_from_polygon(points: &[Point2], center: &Point2, radius: &Real) -> Option<bool> {
    if classify_point_ring_even_odd(points, center, crate::PREDICATE_POLICY).value()?
        != RingPointLocation::Outside
    {
        return Some(false);
    }
    polygon_edges_clear(points, center, radius)
}

/// Include the closing segment and accept equality at the required squared distance. An undecided edge leaves clearance unresolved.
fn polygon_edges_clear(points: &[Point2], center: &Point2, radius: &Real) -> Option<bool> {
    let required_squared = radius.clone() * radius.clone();
    for index in 0..points.len() {
        if work_budget::exhaustion().is_some() {
            return None;
        }
        let distance = point_segment_distance_squared(
            center,
            &points[index],
            &points[(index + 1) % points.len()],
        )?;
        if distance.predicate_cmp(&required_squared)? == Ordering::Less {
            return Some(false);
        }
    }
    Some(true)
}

/// Clamp the perpendicular projection to a finite segment. A degenerate edge, undecided comparison or failed division supplies no distance.
fn point_segment_distance_squared(point: &Point2, start: &Point2, end: &Point2) -> Option<Real> {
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
