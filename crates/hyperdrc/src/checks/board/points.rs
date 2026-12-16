//! Board checks over authored feature centers under STRICT.
//!
//! An empty layer selection includes every parsed layer. A center can
//! differ from the center of its copper bounds. Only connector selection
//! needs the copper shape here. Name hints and proximity do not establish
//! electrical connectivity. All distances are in millimeters.
//!
//! A proved neighbor suffices even after an undecided alternative.
//! Otherwise a required comparison or marker failure produces blocking
//! uncertainty alongside independent findings. Shared work exhaustion
//! rejects the complete board review.

use super::{
    looks_chassis_net, looks_connector_edge_rate_net, looks_ground_net, looks_high_current_net,
    looks_high_speed_net, selected_copper_features,
};
use crate::checks::distance::region_boundary_distance;
use crate::checks::spatial::NativePointSpatialIndex;
use crate::checks::{geometry_uncertainty_violation, measurements, review_board, review_finding};
use crate::geometry::SourceGridFacts;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};
use std::collections::{BTreeMap, BTreeSet};

/// Select ground evidence independently of the subject's name hints.
#[derive(Clone, Copy)]
pub(super) enum GroundScope {
    /// Any kind of ground copper on the subject layer.
    SameLayer,
    /// A ground via on any selected layer.
    Vias,
}

/// Bind original features to the indices in a conservative point search.
pub(super) struct GroundSearch<'a> {
    /// Selected ground features in board order.
    ground: Vec<&'a CopperFeature>,
    /// Outward enclosures schedule candidates even outside finite report range.
    index: NativePointSpatialIndex,
    /// The native limit used to build and verify this search.
    radius: &'a Scalar,
    /// The required feature kind or layer relationship.
    scope: GroundScope,
}

impl<'a> GroundSearch<'a> {
    /// Filter by ground name and kind before enclosing coordinates.
    pub(super) fn new(
        features: &[&'a CopperFeature],
        radius: &'a Scalar,
        scope: GroundScope,
    ) -> Self {
        let ground = features
            .iter()
            .copied()
            .filter(|f| {
                (matches!(scope, GroundScope::SameLayer) || f.kind == CopperKind::Via)
                    && f.net.as_deref().is_some_and(looks_ground_net)
            })
            .collect::<Vec<_>>();
        let index = NativePointSpatialIndex::new(ground.iter().map(|f| &f.location), radius);
        Self {
            ground,
            index,
            radius,
            scope,
        }
    }

    /// Require a closed native distance match after any layer filter.
    /// A negative radius matches nothing. An unresolved candidate can
    /// block absence but cannot invalidate a separate proved match.
    pub(super) fn covers(&self, feature: &CopperFeature) -> Result<bool, PcbGeometryUncertainty> {
        measurements::any_match(self.index.candidates_near(&feature.location), |i| {
            let ground = self.ground[i];
            if matches!(self.scope, GroundScope::SameLayer) && ground.layer != feature.layer {
                return Ok(false);
            }
            measurements::points_within_radius(&feature.location, &ground.location, self.radius)
        })
    }
}

/// Warn for connector, fast signal or RF copper whose native boundary
/// gap to the outline is at most `edge_distance` and whose anchor lacks
/// a same-layer ground anchor within `ground_search_radius`. Any copper
/// kind can qualify. Missing outlines and empty boundaries supply no
/// edge candidates. A failed edge test blocks that feature even when
/// ground is nearby. Shared work denial blocks all selected layers.
///
/// An empty layer list selects all layers. Distances are in millimeters.
/// A negative search limit admits no neighbor.
pub fn connector_return_path_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_distance: &Scalar,
    ground_search_radius: &Scalar,
) -> Vec<Violation> {
    GroundRule::Connector(edge_distance).review(board, selected_layers, ground_search_radius)
}

/// Warn for an inferred high-current pad or via without same-layer
/// ground copper centered within `ground_search_radius`. The closed
/// radius compares anchors only. A refused search or marker blocks its
/// subject, while shared denial blocks the board. Inspect capacitor
/// placement and loop area separately.
///
/// An empty layer list selects all layers. Distances are in millimeters.
/// A negative search limit admits no neighbor.
pub fn decoupling_proximity_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    ground_search_radius: &Scalar,
) -> Vec<Violation> {
    GroundRule::Power.review(board, selected_layers, ground_search_radius)
}

/// Warn for each inferred chassis or shield feature without a ground via
/// centered within `stitching_distance` on any selected layer. Equality
/// counts. Failed comparisons and markers leave uncertainty alongside
/// independent warnings. Shared denial blocks the complete review.
///
/// An empty layer list selects all layers. Distances are in millimeters.
/// A negative search limit admits no neighbor.
pub fn chassis_stitching_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    stitching_distance: &Scalar,
) -> Vec<Violation> {
    chassis_stitching_readiness_with_grid(
        board,
        selected_layers,
        stitching_distance,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [chassis stitching](chassis_stitching_readiness) to the
/// retained centers. Source-grid metadata is accepted for compatibility.
/// No coordinate lifting or rounding precedes the comparison.
pub fn chassis_stitching_readiness_with_grid(
    board: &BoardModel,
    selected_layers: &[String],
    stitching_distance: &Scalar,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    GroundRule::Chassis.review(board, selected_layers, stitching_distance)
}

/// Warn for each inferred high-speed via without a ground via centered
/// within `stitching_distance` on any selected layer. Equality counts.
/// Treat each selected via occurrence as a possible transition. A failed
/// marker or unresolved search blocks that occurrence. Shared denial
/// blocks the board.
///
/// An empty layer list selects all layers. Distances are in millimeters.
/// A negative search limit admits no neighbor.
pub fn return_path_readiness(
    board: &BoardModel,
    stitching_distance: &Scalar,
    selected_layers: &[String],
) -> Vec<Violation> {
    GroundRule::Transition.review(board, selected_layers, stitching_distance)
}

/// Subject selection and report wording for each missing-ground check.
#[derive(Clone, Copy)]
enum GroundRule<'a> {
    /// Screen exposed connector and signal features.
    Connector(
        /// Inclusive upper bound on the native boundary gap to the outline.
        &'a Scalar,
    ),
    /// Power pads and vias use any nearby ground on the same layer.
    Power,
    /// Shield and chassis nets require ground vias.
    Chassis,
    /// Inferred high-speed via transitions require ground vias.
    Transition,
}

impl GroundRule<'_> {
    /// Select by kind and net before requesting geometry or report coordinates.
    fn selects(self, kind: CopperKind, net: &str) -> bool {
        match self {
            Self::Connector(_) => looks_connector_edge_rate_net(net),
            Self::Power => {
                matches!(kind, CopperKind::Via | CopperKind::Pad) && looks_high_current_net(net)
            }
            Self::Chassis => looks_chassis_net(net),
            Self::Transition => kind == CopperKind::Via && looks_high_speed_net(net),
        }
    }

    /// Share a point index across subjects. Preserve source order and
    /// board attribution for each failed predicate or required projection.
    fn review(self, board: &BoardModel, layers: &[String], radius: &Scalar) -> Vec<Violation> {
        let (check, scope) = match self {
            Self::Connector(_) => ("connector-return-path-readiness", GroundScope::SameLayer),
            Self::Power => ("decoupling-proximity-readiness", GroundScope::SameLayer),
            Self::Chassis => ("chassis-stitching-readiness", GroundScope::Vias),
            Self::Transition => ("return-path-readiness", GroundScope::Vias),
        };
        review_board(board, check, |findings| {
            if matches!(self, Self::Connector(_)) && board.board_outline.is_none() {
                return Ok(());
            }
            let features = selected_copper_features(board, layers);
            let search = GroundSearch::new(&features, radius, scope);
            let mut candidates = 0;
            let mut matched = 0;
            for feature in features {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let Some(net) = feature
                    .net
                    .as_deref()
                    .filter(|net| self.selects(feature.kind, net))
                else {
                    continue;
                };
                candidates += 1;
                review_finding(board, check, findings, || {
                    let gap = if let Self::Connector(limit) = self {
                        let outline = board
                            .board_outline
                            .as_ref()
                            .expect("connector review requires an outline");
                        let Some(gap) = region_boundary_distance(&feature.region, outline)? else {
                            return Ok(None);
                        };
                        if crate::scalar::try_compare(&gap, limit)?.is_gt() {
                            return Ok(None);
                        }
                        Some(gap)
                    } else {
                        None
                    };
                    if search.covers(feature)? {
                        matched += 1;
                        return Ok(None);
                    }
                    let message = match self {
                        Self::Connector(_) => format!(
                            "likely connector edge-rate net {net:?} is {:.6} from board edge without parsed same-layer ground return copper within {:.6}",
                            gap.expect("connector passed the boundary test")
                                .fixed_decimal(),
                            radius.fixed_decimal(),
                        ),
                        Self::Power => format!(
                            "likely power feature on net {net:?} has no parsed same-layer ground copper within {:.6}; review decoupling capacitor loop area and return proximity",
                            radius.fixed_decimal(),
                        ),
                        Self::Chassis => format!(
                            "likely chassis or shield net {net} has no parsed ground stitching via within {radius:.6}; review shield bonding and EMC stitching intent"
                        ),
                        Self::Transition => format!(
                            "via on likely high-speed net {net:?} has no parsed ground stitching via within {radius:.6}"
                        ),
                    };
                    Ok(Some(Violation::new(
                        check,
                        Severity::Warning,
                        vec![feature.layer.clone()],
                        None,
                        Vec::new(),
                        vec![measurements::report_point(&feature.location)?],
                        Some(message),
                    )))
                });
            }
            log::trace!(
                "{check}: source={} candidates={candidates} ground_features={} ground_buckets={} matched={matched} radius={:.6} violations={}",
                board.source,
                search.ground.len(),
                search.index.bucket_count(),
                radius.fixed_decimal(),
                findings.len()
            );
            Ok(())
        })
    }
}

/// Review inferred high-current nets with at least two selected via
/// occurrences. Require a distinct same-net center on any selected layer
/// within `maximum_isolated_pitch`. Coincident layer copies cannot
/// satisfy each other but retain separate markers when isolated.
///
/// Report nets and their layer names in lexical order, with markers in
/// board order. Report the first local failure per net alongside any
/// proved isolated centers. Shared exhaustion rejects the whole review.
///
/// An empty layer list selects all layers. Distances are in millimeters.
/// A negative search limit admits no neighbor.
pub fn power_via_array_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    maximum_isolated_pitch: &Scalar,
) -> Vec<Violation> {
    /// Identify both isolation warnings and failed searches.
    const CHECK: &str = "power-via-array-readiness";
    review_board(board, CHECK, |findings| {
        let mut nets: BTreeMap<&str, ViaArrayUse<'_>> = BTreeMap::new();
        for feature in selected_copper_features(board, selected_layers) {
            let Some(net) = feature.net.as_deref() else {
                continue;
            };
            if feature.kind != CopperKind::Via || !looks_high_current_net(net) {
                continue;
            }
            let usage = nets.entry(net).or_default();
            usage.layers.insert(&feature.layer);
            usage.locations.push(&feature.location);
        }
        let mut indexed_nets = 0;
        let mut spatial_buckets = 0;
        let mut candidate_count = 0;
        for (net, usage) in nets {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if usage.locations.len() < 2 {
                continue;
            }
            let index = NativePointSpatialIndex::new(
                usage.locations.iter().copied(),
                maximum_isolated_pitch,
            );
            indexed_nets += 1;
            spatial_buckets += index.bucket_count();
            let mut isolated = Vec::new();
            let mut failed = false;
            for (i, location) in usage.locations.iter().enumerate() {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let candidates = index.candidates_near(location);
                candidate_count += candidates.len();
                match usage.isolated_marker(i, candidates, maximum_isolated_pitch) {
                    Ok(Some(point)) => isolated.push(point),
                    Ok(None) => {}
                    Err(error) if !failed => {
                        failed = true;
                        findings.push(
                            geometry_uncertainty_violation(
                                CHECK,
                                vec![board.source.clone()],
                                error,
                            )
                            .with_subjects(vec![
                                crate::FindingSubject {
                                    kind: "net".into(),
                                    id: net.into(),
                                    source: None,
                                },
                            ]),
                        );
                    }
                    Err(_) => {}
                }
            }
            if isolated.is_empty() {
                continue;
            }
            let message = format!(
                "likely high-current net {net} has isolated vias without a distinct same-net via center within {maximum_isolated_pitch:.6}"
            );
            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                usage.layers.into_iter().map(str::to_owned).collect(),
                None,
                Vec::new(),
                isolated,
                Some(message),
            ));
        }
        log::trace!(
            "power-via array readiness: source={} indexed_nets={} spatial_buckets={} candidate_count={} maximum_isolated_pitch={maximum_isolated_pitch:.6} violations={}",
            board.source,
            indexed_nets,
            spatial_buckets,
            candidate_count,
            findings.len()
        );
        Ok(())
    })
}

/// Selected via occurrences of one high-current net.
#[derive(Default)]
struct ViaArrayUse<'a> {
    /// Unique selected layer labels for the grouped warning.
    layers: BTreeSet<&'a str>,
    /// Original centers in board order, including repeated coordinates.
    locations: Vec<&'a [Scalar; 2]>,
}

impl ViaArrayUse<'_> {
    /// Prove a positive gap no greater than the pitch to any candidate
    /// before clearing the via. Only proved isolation needs a marker.
    fn isolated_marker(
        &self,
        i: usize,
        candidates: Vec<usize>,
        pitch: &Scalar,
    ) -> Result<Option<[f64; 2]>, PcbGeometryUncertainty> {
        let center = self.locations[i];
        let matched = measurements::any_match(candidates, |j| {
            if i == j || !measurements::points_within_radius(center, self.locations[j], pitch)? {
                return Ok(false);
            }
            Ok(!measurements::points_within_radius(
                center,
                self.locations[j],
                &Scalar::zero(),
            )?)
        })?;
        if matched {
            Ok(None)
        } else {
            measurements::report_point(center).map(Some)
        }
    }
}
