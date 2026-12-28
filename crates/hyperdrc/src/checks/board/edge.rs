//! Review copper outside a permitted board region under STRICT.
//!
//! An empty layer list selects all features in board order. Missing
//! outlines skip the review. Each signed clearance in millimeters
//! shrinks the allowed region when positive and expands it when negative.
//! The area cutoff in square millimeters applies to each connected
//! component separately. Only reportable warnings require finite markers
//! and polygons. Local failures retain independent findings. A failed
//! common offset or exhausted shared work scope blocks the board.

use super::points::{GroundScope, GroundSearch};
use super::{
    components_above, looks_edge_intent_net, looks_high_speed_net, looks_high_voltage_net,
    looks_rf_or_antenna_net, report_components, selected_copper_features,
};
use crate::Scalar;
use crate::checks::outline::{
    axis_aligned_outline_rect_with_grid, feature_bounds_inside_rect_margin_with_grid,
    feature_bounds_inside_rect_with_grid,
};
use crate::checks::spatial::native_radius_upper;
use crate::checks::{
    boundaries_within_for_check, difference_for_check, geometry_result_for_check, offset_for_check,
    record_result, review_board, review_finding,
};
use crate::geometry::SourceGridFacts;
use crate::kicad::{BoardModel, CopperFeature};
use crate::report::{Severity, Violation};

/// Warn for selected copper extending outside the outline. Only
/// regularized components strictly above `min_area` count. Mere contact
/// with the edge supplies no area. Use square millimeters for `min_area`.
///
/// An empty layer list selects all layers. A missing outline skips
/// review. A failed measurement or marker blocks its feature. Shared
/// work denial blocks the board.
pub fn board_edge_exposure(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    board_edge_exposure_with_grid(
        board,
        selected_layers,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`board_edge_exposure`] with grid metadata for the
/// native rectangle shortcut. Missing bounds or an inconclusive test
/// keep the feature eligible for native subtraction.
pub fn board_edge_exposure_with_grid(
    board: &BoardModel,
    selected_layers: &[String],
    min_area: &Scalar,
    grid: SourceGridFacts,
) -> Vec<Violation> {
    EdgeRule::Exposure.review(board, selected_layers, min_area, grid)
}

/// Review inferred high-speed copper outside the board inset by
/// `edge_clearance`. Require a component strictly above `min_area`.
/// Contact with the inset alone produces no warning.
///
/// Distances are in millimeters and areas in square millimeters.
/// A positive inset shrinks the allowed region and a negative one expands it.
/// An empty layer list selects all layers. A missing outline skips
/// review. A failed measurement or marker blocks its feature. A failed
/// inset or shared work denial blocks the board.
pub fn high_speed_edge_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    high_speed_edge_readiness_with_grid(
        board,
        selected_layers,
        edge_clearance,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`high_speed_edge_readiness`] with grid metadata for the
/// native rectangle shortcut. Missing bounds or an inconclusive test
/// keep the feature eligible for native subtraction.
pub fn high_speed_edge_readiness_with_grid(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
    grid: SourceGridFacts,
) -> Vec<Violation> {
    EdgeRule::HighSpeed(edge_clearance).review(board, selected_layers, min_area, grid)
}

/// Review copper outside the inset except inferred high-speed,
/// high-voltage, edge-contact and chassis nets. Include unassigned
/// features. If no component strictly exceeds `min_area`, a boundary
/// gap at most `edge_clearance` still warrants a marker.
///
/// Distances are in millimeters and areas in square millimeters.
/// A positive inset shrinks the allowed region and a negative one expands it.
/// An empty layer list selects all layers. A missing outline skips
/// review. A failed measurement or marker blocks its feature. A failed
/// inset or shared work denial blocks the board.
pub fn edge_copper_pullback_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    edge_copper_pullback_readiness_with_grid(
        board,
        selected_layers,
        edge_clearance,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`edge_copper_pullback_readiness`] with grid metadata for the
/// native rectangle shortcut. Missing bounds or an inconclusive test
/// keep the feature eligible for native subtraction.
pub fn edge_copper_pullback_readiness_with_grid(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
    grid: SourceGridFacts,
) -> Vec<Violation> {
    EdgeRule::Pullback(edge_clearance).review(board, selected_layers, min_area, grid)
}

/// Warn when inferred high-speed or RF copper near the edge lacks a
/// ground via centered within `stitching_distance` on any selected layer.
/// Require an intrusion component strictly above `min_area` or a boundary
/// gap at most `edge_clearance`. A proved stitch needs no drawing.
///
/// Distances are in millimeters and areas in square millimeters.
/// A positive inset shrinks the allowed region and a negative one expands it.
/// An empty layer list selects all layers. A missing outline skips
/// review. A failed measurement or marker blocks its feature. A failed
/// inset or shared work denial blocks the board.
pub fn edge_stitching_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    stitching_distance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    edge_stitching_readiness_with_grid(
        board,
        selected_layers,
        edge_clearance,
        stitching_distance,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`edge_stitching_readiness`] with grid metadata for the
/// native rectangle shortcut. Missing bounds or an inconclusive test
/// keep the feature eligible for native subtraction.
pub fn edge_stitching_readiness_with_grid(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    stitching_distance: &Scalar,
    min_area: &Scalar,
    grid: SourceGridFacts,
) -> Vec<Violation> {
    EdgeRule::Stitching(edge_clearance, stitching_distance).review(
        board,
        selected_layers,
        min_area,
        grid,
    )
}

/// Report inferred high-voltage copper outside the outline inset by
/// `edge_clearance`. Require a component strictly above `min_area`.
/// This screen measures planar intrusion. Verify creepage separately.
///
/// Distances are in millimeters and areas in square millimeters.
/// A positive inset shrinks the allowed region and a negative one expands it.
/// An empty layer list selects all layers. A missing outline skips
/// review. A failed measurement or marker blocks its feature. A failed
/// inset or shared work denial blocks the board.
pub fn high_voltage_edge_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    EdgeRule::HighVoltage(edge_clearance).review(
        board,
        selected_layers,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Select each rule's subjects and required evidence.
#[derive(Clone, Copy)]
enum EdgeRule<'a> {
    /// Compare every feature with the original outline.
    Exposure,
    /// Measure only excess material on fast signals.
    HighSpeed(
        /// Signed inset in millimeters.
        &'a Scalar,
    ),
    /// Measure only excess material on inferred high-voltage nets.
    HighVoltage(
        /// Signed inset in millimeters.
        &'a Scalar,
    ),
    /// Include close boundaries even without qualifying excess area.
    Pullback(
        /// Signed inset and inclusive gap limit in millimeters.
        &'a Scalar,
    ),
    /// Include close boundaries and require absence of a nearby ground via.
    Stitching(
        /// Signed inset and inclusive gap limit in millimeters.
        &'a Scalar,
        /// Inclusive center search radius in millimeters.
        &'a Scalar,
    ),
}

impl EdgeRule<'_> {
    /// Apply the name heuristic before asking for feature geometry.
    fn selects(self, net: Option<&str>) -> bool {
        match self {
            Self::Exposure => true,
            Self::HighSpeed(_) => net.is_some_and(looks_high_speed_net),
            Self::HighVoltage(_) => net.is_some_and(looks_high_voltage_net),
            Self::Pullback(_) => !net.is_some_and(|net| {
                looks_high_speed_net(net)
                    || looks_high_voltage_net(net)
                    || looks_edge_intent_net(net)
            }),
            Self::Stitching(..) => {
                net.is_some_and(|net| looks_high_speed_net(net) || looks_rf_or_antenna_net(net))
            }
        }
    }

    /// Format a confirmed hit. Only rules requiring assigned nets consult the name.
    fn message(self, feature: &CopperFeature) -> String {
        let net = || {
            feature
                .net
                .as_deref()
                .expect("the selected rule requires a named net")
        };
        match self {
            Self::Exposure => format!(
                "parsed {:?} copper extends outside the board outline; confirm edge plating, castellations, or copper pullback intent",
                feature.kind
            ),
            Self::HighSpeed(limit) => format!(
                "likely high-speed net {} crosses or lies outside the inset of {limit:.6}; review EMC and return path",
                net()
            ),
            Self::HighVoltage(limit) => format!(
                "likely high-voltage net {} crosses or lies outside the inset of {limit:.6}; review creepage, clearance and slots",
                net()
            ),
            Self::Pullback(limit) => format!(
                "check {limit:.6} board-edge pullback on copper without inferred edge intent"
            ),
            Self::Stitching(_, radius) => format!(
                "check edge stitching on likely high-speed or RF net {} with no ground via within {radius:.6}",
                net()
            ),
        }
    }

    /// Build the allowed region once. The rectangular shortcut requires
    /// strict separation for inset rules so a closed gap tie survives.
    /// Filter components and check any ground witness before projecting.
    fn review(
        self,
        board: &BoardModel,
        selected_layers: &[String],
        min_area: &Scalar,
        grid: SourceGridFacts,
    ) -> Vec<Violation> {
        /// Label the common outline in reports and inset failures.
        const OUTLINE: &str = "KiCad Edge.Cuts";
        let (check, clearance) = match self {
            Self::Exposure => ("board-edge-exposure", None),
            Self::HighSpeed(d) => ("high-speed-edge-readiness", Some(d)),
            Self::HighVoltage(d) => ("high-voltage-edge-readiness", Some(d)),
            Self::Pullback(d) => ("edge-copper-pullback-readiness", Some(d)),
            Self::Stitching(d, _) => ("edge-stitching-readiness", Some(d)),
        };
        review_board(board, check, |findings| {
            let Some(outline) = &board.board_outline else {
                return Ok(());
            };
            let rect = axis_aligned_outline_rect_with_grid(outline, grid);
            let margin = clearance.map(native_radius_upper);
            let inset;
            let allowed = if let Some(d) = clearance {
                let Some(region) = record_result(
                    findings,
                    offset_for_check(outline, -d, check, vec![OUTLINE.into()]),
                ) else {
                    return Ok(());
                };
                inset = region;
                &inset
            } else {
                outline
            };
            let features = selected_copper_features(board, selected_layers);
            let stitches = match self {
                Self::Stitching(_, radius) => {
                    Some(GroundSearch::new(&features, radius, GroundScope::Vias)?)
                }
                _ => None,
            };
            let mut skipped = 0;
            let mut differences = 0;
            let mut stitched = 0;
            for feature in features {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                if !self.selects(feature.net.as_deref()) {
                    continue;
                }
                if rect.as_ref().is_some_and(|rect| match margin {
                    Some(d) => feature_bounds_inside_rect_margin_with_grid(feature, rect, d, grid),
                    None => feature_bounds_inside_rect_with_grid(feature, rect, grid),
                }) {
                    skipped += 1;
                    continue;
                }
                differences += 1;
                let layers = vec![feature.layer.clone(), OUTLINE.into()];
                let Some(intrusion) = record_result(
                    findings,
                    difference_for_check(&feature.region, allowed, check, layers.clone()),
                ) else {
                    continue;
                };
                let Some(parts) = geometry_result_for_check(
                    components_above(&intrusion, &feature.layer, min_area),
                    check,
                    &[&board.source],
                    findings,
                ) else {
                    continue;
                };
                if parts.is_empty() {
                    let (Self::Pullback(limit) | Self::Stitching(limit, _)) = self else {
                        continue;
                    };
                    if boundaries_within_for_check(
                        &feature.region,
                        outline,
                        limit,
                        check,
                        &[&feature.layer],
                        findings,
                    ) != Some(true)
                    {
                        continue;
                    }
                }
                review_finding(board, check, findings, || {
                    if let Some(search) = &stitches
                        && search.covers(feature)?
                    {
                        stitched += 1;
                        return Ok(None);
                    }
                    let shapes = report_components(parts, &feature.layer)?;
                    Ok(Some(Violation::new(
                        check,
                        Severity::Warning,
                        layers,
                        None,
                        shapes,
                        vec![feature.try_location_f64()?],
                        Some(self.message(feature)),
                    )))
                });
            }
            log::trace!(
                "{check}: source={} selected_layers={} outline_fast_path={} skipped_rect_inside={skipped} exact_difference_checks={differences} stitched_features={stitched} violations={}",
                board.source,
                selected_layers.len(),
                rect.is_some(),
                findings.len()
            );
            Ok(())
        })
    }
}
