//! Mechanical board-feature readiness checks.
//!
//! These checks interpret the KiCad board model in millimeters and square
//! millimeters. Native geometry determines eligibility and contact. Finite
//! report coordinates locate a finding and can themselves fail to project.
//! Treat `geometry-uncertainty` as blocking even alongside valid warnings.
//!
//! Parsed mounting-hole and panel geometry may omit hardware
//! stackups, fixtures, plating notes, and chassis bonds. Treat suspect findings
//! as prompts for mechanical drawing and fabrication-note verification.

use super::board::selected_copper_features;
use super::difference_for_check;
use super::drill::keepout::DiskReview;
use super::outline::{axis_aligned_outline_rect, feature_bounds_inside_rect};
use super::spatial::DrillSpatialIndex;
use super::spatial::native_radius_upper;
use crate::Scalar;
use crate::geometry::Rect;
use crate::kicad::{BoardModel, CopperFeature, DrillFeature};
use crate::report::{Severity, Violation};

pub(super) mod bonding;
/// Screen mounting intent using drill plating, net labels and native anchor distances.
pub use bonding::{mounting_hole_grounding_readiness, mounting_hole_plating_intent_readiness};

/// Screen non-plated holes with diameter at least one and at least
/// `keepout` against selected non-ground, non-chassis copper. First
/// expand the hole radius by `keepout` and report components above
/// `min_area`. If none qualify, warn with markers when boundary distance
/// to that disk is at most another `keepout`. A failed eligibility,
/// geometry or marker query produces uncertainty for the affected input.
pub fn mounting_hole_copper_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    let holes = board
        .drills
        .iter()
        .filter(|d| !d.plated)
        .collect::<Vec<_>>();
    let copper = selected_copper_features(board, selected_layers)
        .into_iter()
        .filter(|f| !f.net.as_deref().is_some_and(looks_ground_or_chassis_net))
        .collect::<Vec<_>>();
    DiskReview::Mounting.review(board, &holes, &copper, keepout, min_area)
}

/// Review non-plated board drills whose diameter is at least 1 mm and
/// at least `edge_clearance`. Without an outline there is no review.
///
/// Add the signed clearance to the drill radius. A resulting radius of
/// zero gives empty material.
/// A negative radius or an undecided required comparison produces uncertainty.
/// A proved rectangular containment, including tangency, needs no subtraction.
/// Otherwise subtract the native board, including its cutouts, and report
/// outside components with area strictly above `min_area` in square millimeters.
/// Only a warning requires finite polygons and a center marker. A local failure
/// leaves independent holes in board order. Shared work denial blocks the batch.
pub fn mounting_hole_edge_clearance_readiness(
    board: &BoardModel,
    edge_clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Label the screw or washer keepout review for likely mounting holes,
    /// including uncertainty about hole eligibility.
    const CHECK: &str = "mounting-hole-edge-clearance-readiness";
    let Some(outline) = &board.board_outline else {
        return Vec::new();
    };
    super::review_board(board, CHECK, |findings| {
        let rect = axis_aligned_outline_rect(outline);
        let mut skipped = 0_usize;
        let mut differences = 0_usize;
        for drill in board.drills.iter().filter(|drill| !drill.plated) {
            super::review_finding(board, CHECK, findings, || {
                if !bonding::mounting_hole_eligible(drill, edge_clearance)? {
                    return Ok(None);
                }
                let radius = super::drill::drill_radius_with_clearance(drill, edge_clearance)?;
                if rect.as_ref().is_some_and(|bounds| {
                    super::drill::drill_keepout_inside_rect(drill, bounds, &radius)
                }) {
                    skipped += 1;
                    return Ok(None);
                }

                let disk =
                    super::drill::drill_keepout_region(drill, radius, "mounting-hole keepout")?;
                differences += 1;
                let outside = super::difference_for_review(&disk, outline)?;
                let shapes = super::board::component_shapes_above(
                    outside.exact_component_regions()?,
                    &board.source,
                    min_area,
                )?;
                if shapes.is_empty() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![board.source.clone()],
                    None,
                    shapes,
                    vec![drill.try_location_f64()?],
                    Some(format!(
                        "likely mounting-hole screw or washer keepout {edge_clearance:#.6} extends beyond the board outline; review enclosure, clamp, or edge-clearance intent",
                        edge_clearance = edge_clearance.diagnostic_decimal(-256),
                    )),
                )))
            });
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
        }
        log::trace!(
            "mounting-hole edge clearance readiness: source={} outline_fast_path={} skipped_rect_inside={} exact_difference_checks={} violations={} edge_clearance={edge_clearance:#.6} min_area={min_area:#.9}",
            board.source,
            rect.is_some(),
            skipped,
            differences,
            findings.len(),
            edge_clearance = edge_clearance.diagnostic_decimal(-256),
            min_area = min_area.diagnostic_decimal(-256),
        );
        Ok(())
    })
}

/// Screen plated and non-plated board holes for clustered hardware.
/// Include diameters at least a quarter of the requested spacing,
/// clamped to [1, 3.2] in board units. An empty selection produces
/// no finding. A single eligible hole always prompts review. For two or
/// more records warn only if the maximum native center distance falls
/// strictly below the limit. Coincident records have no distinct pair.
/// Report only the winning pair in deterministic hull order. A failed
/// decision or required marker produces uncertainty for the board.
pub fn mounting_hole_distribution_readiness(
    board: &BoardModel,
    minimum_spacing: &Scalar,
) -> Vec<Violation> {
    /// Identify a lone fastener, insufficient maximum spread or a failure to
    /// determine the distribution of likely hardware holes.
    const CHECK: &str = "mounting-hole-distribution-readiness";
    crate::checks::run_geometry_check(CHECK, &[&board.source], || {
        crate::operations::evaluate(CHECK, Some(&board.source), || {
            let holes = likely_hardware_holes(board, minimum_spacing)?;
            let (locations, message) = match holes.as_slice() {
                [] => return Ok(Vec::new()),
                [only] => (
                    vec![only.try_location_f64()?],
                    "only one likely mounting hole was parsed; review enclosure support, board retention, or intentional single-fastener design".to_string(),
                ),
                _ => {
                    let spread = super::spread::maximum_point_spread(
                        holes.iter().map(|hole| &hole.location),
                    )?;
                    log::trace!(
                        "mounting-hole distribution readiness: source={} holes={} hull_points={} caliper_steps={} maximum_spacing={:#.6} minimum_spacing={:#.6}",
                        board.source, holes.len(), spread.hull_points, spread.caliper_steps,
                        spread.distance.diagnostic_decimal(-256), minimum_spacing.diagnostic_decimal(-256),
                    );
                    if crate::scalar::try_compare(&spread.distance, minimum_spacing)?.is_ge() {
                        return Ok(Vec::new());
                    }
                    let markers = spread.endpoints.iter().flatten()
                        .map(super::measurements::report_point)
                        .collect::<Result<Vec<_>, _>>()?;
                    (markers, format!(
                        "likely mounting holes span only {maximum_spacing:#.6}, below review spacing {minimum_spacing:#.6}; review enclosure support and board retention distribution",
                        maximum_spacing = spread.distance.diagnostic_decimal(-256),
                        minimum_spacing = minimum_spacing.diagnostic_decimal(-256),
                    ))
                }
            };
            Ok(vec![Violation::new(
                CHECK,
                Severity::Warning,
                vec![board.source.clone()],
                None,
                Vec::new(),
                locations,
                Some(message),
            )])
        })
    })
}

/// Include both plating states at diameters at least the requested edge
/// spacing clamped to [1, 3.2] mm. The shared index schedules unordered
/// pairs. Warn when native center distance minus both radii is strictly
/// below the original spacing. A negative gap indicates overlap. A failed
/// required comparison or marker makes the board result uncertain.
pub fn mounting_hole_spacing_readiness(
    board: &BoardModel,
    minimum_edge_spacing: &Scalar,
) -> Vec<Violation> {
    crate::checks::run_geometry_check("mounting-hole-spacing-readiness", &[&board.source], || {
        crate::operations::evaluate(
            "mounting-hole-spacing-readiness",
            Some(&board.source),
            || {
                let holes = likely_hardware_holes(
                    board,
                    &(minimum_edge_spacing * crate::scalar::scalar("4")),
                )?;
                let indexed_holes = holes
                    .iter()
                    .map(|drill| (*drill).clone())
                    .collect::<Vec<_>>();
                let hole_index = DrillSpatialIndex::new(&indexed_holes, minimum_edge_spacing)?;
                log::trace!(
                    "mounting-hole spacing readiness: source={} holes={} spatial_buckets={} minimum_edge_spacing={minimum_edge_spacing:#.6}",
                    board.source,
                    holes.len(),
                    hole_index.bucket_count(),
                    minimum_edge_spacing = minimum_edge_spacing.diagnostic_decimal(-256),
                );
                let mut violations = Vec::new();
                let mut candidate_count = 0_usize;
                let mut exact_pair_count = 0_usize;

                for left_index in 0..holes.len() {
                    let left = holes[left_index];
                    for right_index in hole_index
                        .later_candidates_within_spacing(left_index, minimum_edge_spacing)?
                    {
                        candidate_count += 1;
                        let right = holes[right_index];
                        let edge_spacing = super::measurements::drill_edge_gap(left, right)?;
                        exact_pair_count += 1;
                        if crate::scalar::try_compare(&edge_spacing, minimum_edge_spacing)?.is_ge()
                        {
                            continue;
                        }

                        violations.push(Violation::new(
                "mounting-hole-spacing-readiness",
                Severity::Warning,
                vec![board.source.clone()],
                None,
                Vec::new(),
                vec![
                    super::measurements::report_point(&left.location)?,
                    super::measurements::report_point(&right.location)?,
                ],
                Some(format!(
                    "likely mounting-hole edge spacing {edge_spacing:#.6} is below review spacing {minimum_edge_spacing:#.6}; review screw head, washer, standoff, and drill breakout spacing",
                    edge_spacing = edge_spacing.diagnostic_decimal(-256),
                    minimum_edge_spacing = minimum_edge_spacing.diagnostic_decimal(-256),
                )),
            ));
                    }
                }

                log::trace!(
                    "mounting-hole spacing readiness: source={} candidate_pairs={} exact_pairs={} violations={}",
                    board.source,
                    candidate_count,
                    exact_pair_count,
                    violations.len()
                );
                debug_assert!(exact_pair_count <= candidate_count);

                Ok(violations)
            },
        )
    })
}

/// Check each panel or rout profile against the native board boundary.
/// Missing panel data gives no finding. Supplied panel data without an
/// outline produces one registration warning.
///
/// A boundary gap at or below `edge_distance` passes. A negative distance
/// never matches. For a profile beyond the limit, require native area
/// strictly above `min_area` before requesting any report coordinates.
/// Keep repeated profiles and local failures in source order. Enumeration
/// failure or shared work denial blocks the whole review.
pub fn panel_feature_outline_readiness(
    board: &BoardModel,
    edge_distance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Group missing-outline and distant-profile warnings with any uncertainty
    /// in the panel proximity check.
    const CHECK: &str = "panel-feature-outline-readiness";
    /// Supply the same source label when building the profile region for distance
    /// queries and extracting its report shapes.
    const PANEL: &str = "KiCad panel feature";
    let Some(panel_features) = &board.panel_features else {
        return Vec::new();
    };
    let Some(outline) = &board.board_outline else {
        return vec![Violation::new(
            CHECK,
            Severity::Warning,
            vec![board.source.clone()],
            None,
            Vec::new(),
            Vec::new(),
            Some(
                "KiCad panel or rout graphics were parsed, but no Edge.Cuts outline is available for edge proximity review"
                    .to_string(),
            ),
        )];
    };

    super::review_board(board, CHECK, |findings| {
        let profiles = panel_features.native_profiles()?;
        if profiles.is_empty() {
            return Ok(());
        }
        let boundary = super::distance::PreparedRegionBoundary::new(outline)?;
        let mut exact_boundary_count = 0_usize;
        for profile in &profiles {
            super::review_finding(board, CHECK, findings, || {
                let feature = super::distance::PreparedRegionBoundary::new(&profile.region(PANEL))?;
                exact_boundary_count += 1;
                if feature.within(&boundary, edge_distance)? {
                    return Ok(None);
                }
                let shapes = profile.shapes_above(PANEL, min_area)?;
                if shapes.is_empty() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![board.source.clone()],
                    None,
                    shapes,
                    Vec::new(),
                    Some(format!(
                        "parsed panel/rout feature is more than {edge_distance:#.6} from the board outline; review tab-route, V-score, rail, or mechanical-layer intent",
                        edge_distance = edge_distance.diagnostic_decimal(-256),
                    )),
                )))
            });
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
        }

        log::trace!(
            "panel-feature outline readiness: source={} features={} exact_boundary_checks={} violations={} edge_distance={edge_distance:#.6} min_area={min_area:#.9}",
            board.source,
            profiles.len(),
            exact_boundary_count,
            findings.len(),
            edge_distance = edge_distance.diagnostic_decimal(-256),
            min_area = min_area.diagnostic_decimal(-256),
        );
        Ok(())
    })
}

/// Review selected copper for material outside the board or a nearby
/// edge-plating net. No outline gives no findings. An empty layer filter
/// includes all copper. A rectangular outline can exclude proven interior
/// features before the native boundary and difference queries.
///
/// Report outside components of area strictly above `min_area` on any net.
/// Without such a component, only a matching net label and a boundary gap
/// at most `edge_distance` trigger a warning. A warning with confirmed proximity
/// requires a finite anchor marker. Local refusals stay visible alongside independent
/// findings. Shared work denial blocks the entire review.
pub fn edge_plating_intent_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    edge_distance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Identify copper beyond the outline and nearby plating candidates by net
    /// name, retaining the rule on failed geometric queries.
    const CHECK: &str = "edge-plating-intent-readiness";
    let Some(outline) = &board.board_outline else {
        return Vec::new();
    };
    super::review_board(board, CHECK, |findings| {
        let outline_rect = axis_aligned_outline_rect(outline);
        let broad_phase_edge_distance = native_radius_upper(edge_distance);
        let mut exact_boundary_count = 0_usize;
        let mut skipped_interior_count = 0_usize;
        let copper = selected_copper_features(board, selected_layers);
        for feature in &copper {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let boundary_candidate = if let Some(rect) = &outline_rect {
                feature_near_rect_outline(feature, rect, broad_phase_edge_distance)
            } else {
                true
            };
            let reaches_outline = boundary_candidate
                && super::boundaries_within_for_check(
                    &feature.region,
                    outline,
                    edge_distance,
                    CHECK,
                    &[&feature.layer],
                    findings,
                ) == Some(true);
            exact_boundary_count += usize::from(boundary_candidate);

            if !reaches_outline
                && outline_rect
                    .as_ref()
                    .is_some_and(|rect| feature_bounds_inside_rect(feature, rect))
            {
                skipped_interior_count += 1;
                continue;
            }

            let Some(outside) = super::record_result(
                findings,
                difference_for_check(
                    &feature.region,
                    outline,
                    CHECK,
                    vec![feature.layer.clone(), "KiCad Edge.Cuts".into()],
                ),
            ) else {
                continue;
            };
            let Some(shapes) = super::geometry_result_for_check(
                outside.exact_component_regions().and_then(|parts| {
                    super::board::component_shapes_above(parts, &feature.layer, min_area)
                }),
                CHECK,
                &[&feature.layer, "KiCad Edge.Cuts"],
                findings,
            ) else {
                continue;
            };
            if shapes.is_empty()
                && !(reaches_outline && looks_edge_plating_net(feature.net.as_deref()))
            {
                continue;
            }
            let locations = if reaches_outline {
                let Some(marker) = super::geometry_result_for_check(
                    feature.try_location_f64(),
                    CHECK,
                    &[&feature.layer],
                    findings,
                ) else {
                    continue;
                };
                vec![marker]
            } else {
                Vec::new()
            };

            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                vec![feature.layer.clone()],
                None,
                shapes,
                locations,
                Some(format!(
                    "{:?} copper on net {:?} reaches or crosses the board outline; review edge-plating, castellation, bevel, or copper-pullback fabrication intent",
                    feature.kind, feature.net
                )),
            ));
        }
        log::trace!(
            "edge-plating intent readiness: source={} copper={} outline_fast_path={} skipped_interior={} exact_boundary_checks={} violations={}",
            board.source,
            copper.len(),
            outline_rect.is_some(),
            skipped_interior_count,
            exact_boundary_count,
            findings.len()
        );
        Ok(())
    })
}

/// Review plated holes whose centers lie within one drill radius plus
/// `minimum_edge_spacing` of a material or cutout edge. Without an outline
/// there are no candidates. The same spacing sets the strict warning
/// threshold for the signed edge gap of each indexed pair. A failed native
/// query or required marker makes the board result uncertain.
pub fn castellation_pitch_readiness(
    board: &BoardModel,
    minimum_edge_spacing: &Scalar,
) -> Vec<Violation> {
    crate::checks::run_geometry_check("castellation-pitch-readiness", &[&board.source], || {
        crate::operations::evaluate("castellation-pitch-readiness", Some(&board.source), || {
            let mut violations = Vec::new();
            let holes = plated_edge_holes(board, minimum_edge_spacing)?;
            let indexed_holes = holes
                .iter()
                .map(|drill| (*drill).clone())
                .collect::<Vec<_>>();
            let hole_index = DrillSpatialIndex::new(&indexed_holes, minimum_edge_spacing)?;
            log::trace!(
                "castellation pitch readiness: source={} edge_holes={} spatial_buckets={} minimum_edge_spacing={minimum_edge_spacing:#.6}",
                board.source,
                holes.len(),
                hole_index.bucket_count(),
                minimum_edge_spacing = minimum_edge_spacing.diagnostic_decimal(-256),
            );
            let mut candidate_count = 0_usize;
            let mut exact_pair_count = 0_usize;

            for left_index in 0..holes.len() {
                let left = holes[left_index];
                for right_index in
                    hole_index.later_candidates_within_spacing(left_index, minimum_edge_spacing)?
                {
                    candidate_count += 1;
                    let right = holes[right_index];
                    let edge_spacing = super::measurements::drill_edge_gap(left, right)?;
                    exact_pair_count += 1;
                    if crate::scalar::try_compare(&edge_spacing, minimum_edge_spacing)?.is_ge() {
                        continue;
                    }

                    violations.push(Violation::new(
                "castellation-pitch-readiness",
                Severity::Warning,
                vec![board.source.clone()],
                None,
                Vec::new(),
                vec![
                    super::measurements::report_point(&left.location)?,
                    super::measurements::report_point(&right.location)?,
                ],
                Some(format!(
                    "plated edge-hole spacing {edge_spacing:#.6} is below castellation review spacing {minimum_edge_spacing:#.6}; review half-hole pitch, breakout, and routed-edge plating capability",
                    edge_spacing = edge_spacing.diagnostic_decimal(-256),
                    minimum_edge_spacing = minimum_edge_spacing.diagnostic_decimal(-256),
                )),
            ));
                }
            }

            log::trace!(
                "castellation pitch readiness: source={} candidate_pairs={} exact_pairs={} violations={}",
                board.source,
                candidate_count,
                exact_pair_count,
                violations.len()
            );
            debug_assert!(exact_pair_count <= candidate_count);

            Ok(violations)
        })
    })
}

/// Preserve board order and both plating states. Clamp the diameter
/// cutoff with checked comparisons and retain equality at either limit.
fn likely_hardware_holes<'a>(
    board: &'a BoardModel,
    spacing_hint: &Scalar,
) -> Result<Vec<&'a DrillFeature>, crate::PcbGeometryUncertainty> {
    let quarter = spacing_hint * crate::scalar::scalar("0.25");
    let one = Scalar::one();
    let maximum = crate::scalar::scalar("3.2");
    let minimum = if crate::scalar::try_compare(&quarter, &one)?.is_lt() {
        one
    } else if crate::scalar::try_compare(&quarter, &maximum)?.is_gt() {
        maximum
    } else {
        quarter
    };
    let mut holes = Vec::new();
    for drill in &board.drills {
        if crate::scalar::try_compare(&drill.diameter, &minimum)?.is_ge() {
            holes.push(drill);
        }
    }
    Ok(holes)
}

/// Keep plated drills in source order using an inclusive center distance
/// to the prepared native boundary. A negative search radius matches
/// nothing. Reject invalid diameters and propagate undecided membership.
fn plated_edge_holes<'a>(
    board: &'a BoardModel,
    edge_distance: &Scalar,
) -> Result<Vec<&'a DrillFeature>, crate::PcbGeometryUncertainty> {
    let Some(outline) = &board.board_outline else {
        return Ok(Vec::new());
    };
    let boundary = super::distance::PreparedRegionBoundary::new(outline)?;
    let mut holes = Vec::new();
    for drill in board.drills.iter().filter(|drill| drill.plated) {
        let radius = super::measurements::drill_radius(&drill.diameter)?;
        // The native circular drill proxy reaches the outline when its center
        // is within radius + edge_distance of the authoritative boundary.
        if boundary.point_within(&drill.location, &(radius + edge_distance))? {
            holes.push(drill);
        }
    }
    log::trace!(
        "plated edge-hole classification: source={} drills={} edge_holes={} edge_distance={edge_distance:#.6}",
        board.source,
        board.drills.len(),
        holes.len(),
        edge_distance = edge_distance.diagnostic_decimal(-256),
    );
    Ok(holes)
}

/// Retain possible boundary contacts with a rectangular outline.
/// A certified upper distance bounds each axis independently. Outside
/// a corner, avoid rejecting a pair by a rounded Euclidean norm.
fn feature_near_rect_outline(
    feature: &CopperFeature,
    rect: &Rect<f64>,
    edge_distance: f64,
) -> bool {
    let Some(bounds) = feature.region.conservative_bounds() else {
        return true;
    };
    let min = rect.min();
    let max = rect.max();
    let feature_min = bounds.min();
    let feature_max = bounds.max();

    if feature_max.x < min.x
        || feature_min.x > max.x
        || feature_max.y < min.y
        || feature_min.y > max.y
    {
        return min.x - feature_max.x <= edge_distance
            && feature_min.x - max.x <= edge_distance
            && min.y - feature_max.y <= edge_distance
            && feature_min.y - max.y <= edge_distance;
    }

    let inside_gap = (feature_min.x - min.x)
        .min(max.x - feature_max.x)
        .min(feature_min.y - min.y)
        .min(max.y - feature_max.y);

    // IPC-2221B treats board-edge copper and plated-edge intent as mechanical
    // release data. For rectangular outlines this AABB-vs-edge classifier is a
    // conservative broad phase: it may report
    // a feature near the edge, but it avoids expensive CSG distance checks for
    // ordinary interior copper and still lets the existing difference geometry
    // catch actual outline crossings.
    inside_gap <= edge_distance
}

/// Recognize ASCII case-insensitive ground, earth, chassis and shield
/// fragments or the entire label `0v`. This heuristic cannot prove bonding.
fn looks_ground_or_chassis_net(net: &str) -> bool {
    let normalized = net.to_ascii_lowercase();
    normalized.contains("gnd")
        || normalized.contains("ground")
        || normalized.contains("earth")
        || normalized.contains("chassis")
        || normalized.contains("shield")
        || normalized == "0v"
}

/// Match castellation and edge-plating fragments ignoring ASCII case.
/// An absent name cannot trigger a proximity-only warning.
fn looks_edge_plating_net(net: Option<&str>) -> bool {
    let Some(net) = net else {
        return false;
    };
    let normalized = net.to_ascii_lowercase();
    normalized.contains("castell")
        || normalized.contains("edge_plate")
        || normalized.contains("edge-plate")
        || normalized.contains("edgeplating")
        || normalized.contains("edge_plating")
        || normalized.contains("plated_edge")
        || normalized.contains("plated-edge")
}

#[cfg(test)]
/// Exercise hardware selection, native edge decisions, report failures
/// and the work limits on large sparse boards.
mod tests {
    use crate::LayerMetadata;
    use crate::geometry::{circle_polygon, polygons_to_profile};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
    use crate::scalar::scalar;
    use crate::test_support::PerformanceTimer;

    use super::{
        castellation_pitch_readiness, edge_plating_intent_readiness,
        mounting_hole_copper_keepout_readiness, mounting_hole_distribution_readiness,
        mounting_hole_edge_clearance_readiness, mounting_hole_grounding_readiness,
        mounting_hole_plating_intent_readiness, mounting_hole_spacing_readiness,
        panel_feature_outline_readiness,
    };

    /// Locate the large unbonded hole while excluding the small drill.
    #[test]
    fn mounting_hole_grounding_readiness_reports_unreferenced_large_npth() {
        let board = board_with(
            vec![],
            vec![npth([10.0, 10.0], 3.2), npth([20.0, 10.0], 0.4)],
        );

        let violations = mounting_hole_grounding_readiness(&board, &[], &scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "mounting-hole-grounding-readiness");
        assert_eq!(violations[0].locations, vec![[10.0, 10.0]]);
    }

    /// Accept a nearby chassis anchor for the non-plated mounting hole.
    #[test]
    fn mounting_hole_grounding_readiness_accepts_nearby_chassis_copper() {
        let board = board_with(
            vec![copper("CHASSIS", CopperKind::Pad, [11.0, 10.0], 0.4)],
            vec![npth([10.0, 10.0], 3.2)],
        );

        assert!(mounting_hole_grounding_readiness(&board, &[], &scalar("1.0")).is_empty());
    }

    /// Bound the search for a lone mounting hole among 2,000 distant ground features.
    #[test]
    fn mounting_hole_grounding_readiness_culls_sparse_ground_fields() {
        let copper = (0..2_000)
            .map(|index| {
                copper(
                    "GND",
                    CopperKind::Zone,
                    [100.0 + (index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.2,
                )
            })
            .collect::<Vec<_>>();
        let board = board_with(copper, vec![npth([-10.0, -10.0], 3.2)]);

        let started = PerformanceTimer::now();
        let violations = mounting_hole_grounding_readiness(&board, &[], &scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole grounding should cull distant ground/chassis copper by grid bucket"
        );
    }

    /// Report the signal intrusion and exclude the closer ground feature.
    #[test]
    fn mounting_hole_copper_keepout_reports_non_ground_copper_intrusion() {
        let board = board_with(
            vec![
                copper("SIG", CopperKind::Segment, [11.4, 10.0], 0.4),
                copper("GND", CopperKind::Zone, [8.8, 10.0], 0.4),
            ],
            vec![npth([10.0, 10.0], 2.0)],
        );

        let violations =
            mounting_hole_copper_keepout_readiness(&board, &[], &scalar("0.5"), &scalar("0.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "mounting-hole-copper-keepout-readiness"
        );
        assert_eq!(violations[0].layers, vec!["F.Cu"]);
    }

    /// Exclude back-layer copper when the selection is front-only.
    #[test]
    fn mounting_hole_copper_keepout_respects_selected_layers() {
        let board = board_with(
            vec![CopperFeature {
                layer: "B.Cu".to_string(),
                net: Some("SIG".to_string()),
                kind: CopperKind::Pad,
                region: polygons_to_profile(
                    vec![circle_polygon([10.8, 10.0], 0.4, 32)],
                    Some(LayerMetadata {
                        name: "B.Cu pad".to_string(),
                    }),
                ),
                location: [crate::scalar::scalar("10.8"), crate::scalar::scalar("10")],
            }],
            vec![npth([10.0, 10.0], 2.0)],
        );

        assert!(
            mounting_hole_copper_keepout_readiness(
                &board,
                &["F.Cu".to_string()],
                &scalar("0.5"),
                &crate::scalar::scalar("0.0"),
            )
            .is_empty()
        );
    }

    /// Retain one local intrusion among 2,000 distant pads within the time limit.
    #[test]
    fn mounting_hole_copper_keepout_culls_sparse_copper_fields() {
        let mut copper_features = (0..2_000)
            .map(|index| {
                copper(
                    &format!("SIG{index}"),
                    CopperKind::Pad,
                    [100.0 + (index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.2,
                )
            })
            .collect::<Vec<_>>();
        copper_features.push(copper("SIG_NEAR", CopperKind::Pad, [-8.8, -10.0], 0.2));
        let board = board_with(copper_features, vec![npth([-10.0, -10.0], 2.0)]);

        let started = PerformanceTimer::now();
        let violations = mounting_hole_copper_keepout_readiness(
            &board,
            &[],
            &scalar("0.5"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole copper keepout should cull distant copper by grid bucket"
        );
    }

    /// A failed tangent comparison cannot prove that the disk extends outside.
    #[test]
    fn mounting_edge_unresolved_tangency_is_uncertain() {
        let mut hole = npth([1., 5.], 2.);
        hole.location[0] =
            &hole.location[0] + crate::test_support::terminal_zero(crate::Scalar::zero());
        let mut board = board_with(vec![], vec![hole]);
        board.board_outline = Some(outline());
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &0.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "geometry-uncertainty");
        assert_eq!(hits[0].layers, [board.source]);
    }

    /// For a unit disk centered on the left edge, only half the disk lies outside.
    #[test]
    fn mounting_edge_rectangle_uses_native_area() {
        let mut board = board_with(vec![], vec![npth([0., 5.], 2.)]);
        board.board_outline = Some(outline());
        assert!(mounting_hole_edge_clearance_readiness(&board, &0.into(), &2.into()).is_empty());
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &1.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "mounting-hole-edge-clearance-readiness");
        assert_eq!(hits[0].locations, [[0., 5.]]);
        assert_eq!(hits[0].polygons.len(), 1);
        assert!(hits[0].polygons[0].exterior.iter().all(|p| p[0] <= 0.));
    }

    /// A negative expanded radius is invalid, even for a center inside the board.
    #[test]
    fn mounting_edge_negative_radius_cannot_pass_rectangular_containment() {
        let mut board = board_with(vec![], vec![npth([5., 5.], 2.)]);
        board.board_outline = Some(outline());
        let hits = mounting_hole_edge_clearance_readiness(&board, &(-2).into(), &0.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "geometry-uncertainty");
        assert!(
            hits[0]
                .message
                .as_deref()
                .unwrap()
                .contains("negative keepout radius")
        );
    }

    /// A collapsed disk has no material even if its center lies off the board.
    #[test]
    fn mounting_edge_zero_radius_is_empty() {
        let mut board = board_with(vec![], vec![npth([-3., 5.], 2.)]);
        board.board_outline = Some(outline());
        assert!(mounting_hole_edge_clearance_readiness(&board, &(-1).into(), &0.into()).is_empty());
    }

    /// A local eligibility refusal must preserve both independent outside disks.
    #[test]
    fn mounting_edge_keeps_valid_neighbors() {
        let mut unknown = npth([5., 5.], 1.);
        unknown.diameter =
            &unknown.diameter + crate::test_support::terminal_zero(crate::Scalar::zero());
        let mut board = board_with(
            vec![],
            vec![npth([-2., 5.], 2.), unknown, npth([12., 5.], 2.)],
        );
        board.board_outline = Some(outline());
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &0.into());
        assert_eq!(hits.len(), 3);
        assert_eq!(hits[0].check, "mounting-hole-edge-clearance-readiness");
        assert_eq!(hits[0].locations, [[-2., 5.]]);
        assert_eq!(hits[1].check, "geometry-uncertainty");
        assert_eq!(hits[2].check, hits[0].check);
        assert_eq!(hits[2].locations, [[12., 5.]]);
    }

    /// A closed-disk tangency is allowed, and denied work cannot poison a retry.
    #[test]
    fn mounting_edge_tangency_retries_after_denial() {
        let mut board = board_with(vec![], vec![npth([1., 5.], 2.)]);
        board.board_outline = Some(outline());
        let run = || mounting_hole_edge_clearance_readiness(&board, &0.into(), &0.into());
        assert!(run().is_empty());
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                let hits = run();
                assert_eq!(hits.len(), 1);
                assert_eq!(hits[0].check, "geometry-uncertainty");
                assert!(
                    hits[0]
                        .message
                        .as_deref()
                        .unwrap()
                        .contains("budget exhausted")
                );
            },
        );
        assert!(denied.result.is_err());
        assert!(run().is_empty());
    }

    /// A unit disk too far away to plot still has area below four.
    /// Request a display only if its native area requires a warning.
    #[test]
    fn mounting_edge_filters_area_before_projection() {
        let mut hole = npth([0., 0.], 2.);
        hole.location[0] = scalar("1e400");
        let mut board = board_with(vec![], vec![hole]);
        board.board_outline = Some(outline());
        assert!(mounting_hole_edge_clearance_readiness(&board, &0.into(), &4.into()).is_empty());
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &3.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "geometry-uncertainty");
    }

    /// Apply native area before drawing. Only the middle source exceeds
    /// the display range, and the two nearby warnings must keep their order.
    #[test]
    fn panel_outline_preserves_independent_profiles() {
        use crate::geometry::{circle_region, regions_to_profile};
        let mut board = board_with(vec![], vec![]);
        board.board_outline = Some(outline());
        let disk =
            |x| crate::PcbRegion::new(circle_region(&[x, 5.into()], &1.into()).unwrap(), None);
        let parts = regions_to_profile(
            &[&disk(3.into()), &disk(scalar("1e400")), &disk(7.into())],
            None,
        )
        .unwrap();
        board.panel_features = Some(parts);
        assert!(panel_feature_outline_readiness(&board, &0.into(), &4.into()).is_empty());
        let hits = panel_feature_outline_readiness(&board, &0.into(), &3.into());
        assert_eq!(hits.len(), 3);
        assert_eq!(hits[0].check, "panel-feature-outline-readiness");
        assert_eq!(hits[1].check, "geometry-uncertainty");
        assert_eq!(hits[1].layers, [board.source]);
        assert_eq!(hits[2].check, hits[0].check);
        assert!(hits[0].polygons[0].exterior.iter().all(|p| p[0] <= 4.));
        assert!(hits[2].polygons[0].exterior.iter().all(|p| p[0] >= 6.));
    }

    /// A missing marker in one edge contact must not erase the other two.
    #[test]
    fn edge_plating_preserves_neighbors_of_unreportable_anchor() {
        let pad = |y| copper("EDGE_PLATING", CopperKind::Pad, [0.5, y], 0.25);
        let mut board = board_with(vec![pad(2.), pad(5.), pad(8.)], vec![]);
        board.board_outline = Some(outline());
        board.copper[1].location[0] = scalar("1e400");
        let hits = edge_plating_intent_readiness(&board, &[], &scalar("0.25"), &0.into());
        assert_eq!(hits.len(), 3);
        assert_eq!(hits[0].check, "edge-plating-intent-readiness");
        assert_eq!(hits[0].locations, [[0.5, 2.]]);
        assert_eq!(hits[1].check, "geometry-uncertainty");
        assert_eq!(hits[1].layers, ["F.Cu"]);
        assert_eq!(hits[2].check, hits[0].check);
        assert_eq!(hits[2].locations, [[0.5, 8.]]);
    }

    /// A remote unit disk lies outside the board but has area less than four.
    /// The outside material needs a finite view only below its area.
    #[test]
    fn edge_plating_filters_area_before_projection() {
        let mut pad = copper("SIG", CopperKind::Pad, [0., 0.], 1.);
        pad.location[0] = scalar("1e400");
        let native = crate::geometry::circle_region(&pad.location, &1.into()).unwrap();
        pad.region = crate::PcbRegion::new(native, None);
        let mut board = board_with(vec![pad], vec![]);
        board.board_outline = Some(outline());
        assert!(edge_plating_intent_readiness(&board, &[], &0.into(), &4.into()).is_empty());
        let hits = edge_plating_intent_readiness(&board, &[], &0.into(), &3.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "geometry-uncertainty");
    }

    /// An invalid outline cannot certify containment or yield a successful empty difference.
    /// Keep the board and check in the error, then retry with the valid rectangle.
    #[test]
    fn mounting_edge_preserves_outline_failure() {
        let mut board = board_with(vec![], vec![npth([5., 5.], 2.)]);
        board.board_outline =
            Some(outline().with_exact_construction_error("invalid outline fixture"));
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &0.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "geometry-uncertainty");
        assert_eq!(hits[0].layers, [board.source.as_str()]);
        let message = hits[0].message.as_deref().unwrap();
        assert!(message.contains("mounting-hole-edge-clearance-readiness"));
        assert!(message.contains("invalid outline fixture"));
        board.board_outline = Some(outline());
        assert!(mounting_hole_edge_clearance_readiness(&board, &0.into(), &0.into()).is_empty());
    }

    /// A square cutout inside the disk is the entire outside component.
    /// Reject equality at its exact unit area and report all four corners below it.
    #[test]
    fn mounting_edge_checks_cutout_material_and_strict_area() {
        let mut board = board_with(vec![], vec![npth([5., 5.], 2.)]);
        let cut = polygons_to_profile(
            vec![crate::geometry::rect_polygon([5., 5.], [1., 1.], 0.)],
            None,
        );
        board.board_outline =
            Some(super::difference_for_check(&outline(), &cut, "fixture", vec![]).unwrap());
        assert!(mounting_hole_edge_clearance_readiness(&board, &0.into(), &1.into()).is_empty());
        let hits = mounting_hole_edge_clearance_readiness(&board, &0.into(), &scalar("0.999"));
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].check, "mounting-hole-edge-clearance-readiness");
        assert_eq!(hits[0].locations, [[5., 5.]]);
        assert_eq!(hits[0].polygons.len(), 1);
        let ring = &hits[0].polygons[0].exterior;
        assert_eq!(ring.len(), 5);
        assert_eq!(ring.first(), ring.last());
        for x in [4.5, 5.5] {
            for y in [4.5, 5.5] {
                assert!(ring.contains(&[x, y]));
            }
        }
    }

    /// Retain duplicate profiles and a marker-only proximity hit across
    /// shared denial. Equality at the panel gap limit suppresses both warnings.
    #[test]
    fn panel_and_plating_review_retry_with_warm_geometry() {
        let pad = copper("CASTELLATED", CopperKind::Pad, [0.5, 5.], 0.25);
        let mut board = board_with(vec![pad], vec![]);
        board.board_outline = Some(outline());
        let panel = crate::geometry::rect_polygon([5., 5.], [2., 2.], 0.);
        board.panel_features = Some(polygons_to_profile(vec![panel.clone(), panel], None));
        let panel = || panel_feature_outline_readiness(&board, &3.into(), &0.into());
        let edge = || edge_plating_intent_readiness(&board, &[], &scalar("0.25"), &1.into());
        let verify = || {
            assert!(panel_feature_outline_readiness(&board, &4.into(), &0.into()).is_empty());
            let panels = panel();
            assert_eq!(panels.len(), 2);
            for hit in panels {
                assert_eq!(hit.check, "panel-feature-outline-readiness");
                assert_eq!(hit.polygons.len(), 1);
            }
            let hits = edge();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].check, "edge-plating-intent-readiness");
            assert_eq!(hits[0].locations, [[0.5, 5.]]);
            assert!(hits[0].polygons.is_empty());
        };
        verify();
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for hits in [panel(), edge()] {
                    assert_eq!(hits.len(), 1);
                    assert_eq!(hits[0].check, "geometry-uncertainty");
                    assert_eq!(hits[0].layers, [board.source.clone()]);
                    assert!(
                        hits[0]
                            .message
                            .as_deref()
                            .unwrap()
                            .contains("budget exhausted")
                    );
                }
            },
        );
        assert!(denied.result.is_err());
        verify();
    }

    /// Report the circular cap outside the left edge of the square board.
    #[test]
    fn mounting_hole_edge_clearance_reports_keepout_beyond_outline() {
        let mut board = board_with(vec![], vec![npth([1.0, 5.0], 2.0)]);
        board.board_outline = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon([5.0, 5.0], [10.0, 10.0], 0.0)],
            Some(LayerMetadata {
                name: "outline".to_string(),
            }),
        ));

        let violations =
            mounting_hole_edge_clearance_readiness(&board, &scalar("0.5"), &scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "mounting-hole-edge-clearance-readiness"
        );
    }

    /// Separate absent outline data from a proved interior disk.
    #[test]
    fn mounting_hole_edge_clearance_allows_inset_or_missing_outline() {
        let mut board = board_with(vec![], vec![npth([5.0, 5.0], 2.0)]);
        assert!(
            mounting_hole_edge_clearance_readiness(&board, &scalar("0.5"), &scalar("1.0e-9"))
                .is_empty()
        );

        board.board_outline = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon([5.0, 5.0], [10.0, 10.0], 0.0)],
            Some(LayerMetadata {
                name: "outline".to_string(),
            }),
        ));
        assert!(
            mounting_hole_edge_clearance_readiness(&board, &scalar("0.5"), &scalar("1.0e-9"))
                .is_empty()
        );
    }

    /// Require the single escaping disk among 2,000 contained disks within the time limit.
    #[test]
    fn mounting_hole_edge_clearance_culls_sparse_rectangular_outline_holes() {
        let mut drills = (0..2_000)
            .map(|index| {
                npth(
                    [
                        5.0 + (index % 50) as f64 * 0.05,
                        5.0 + (index / 50) as f64 * 0.05,
                    ],
                    2.0,
                )
            })
            .collect::<Vec<_>>();
        drills.push(npth([1.0, 5.0], 2.0));
        let mut board = board_with(vec![], drills);
        board.board_outline = Some(outline());

        let started = PerformanceTimer::now();
        let violations =
            mounting_hole_edge_clearance_readiness(&board, &scalar("0.5"), &scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole edge clearance should skip CSG for clear rectangular-outline holes"
        );
    }

    /// Flag a large mounting-net hole with neither a ground net nor nearby bonding copper.
    #[test]
    fn mounting_hole_plating_intent_reports_unbonded_large_plated_hole() {
        let board = board_with(vec![], vec![pth([10.0, 10.0], 3.2, Some("MOUNT"))]);

        let violations = mounting_hole_plating_intent_readiness(&board, &[], &scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "mounting-hole-plating-intent-readiness"
        );
    }

    /// Accept either a ground drill label or a nearby chassis anchor.
    #[test]
    fn mounting_hole_plating_intent_accepts_ground_net_or_nearby_bonding_copper() {
        let ground_net = board_with(vec![], vec![pth([10.0, 10.0], 3.2, Some("GND"))]);
        assert!(
            mounting_hole_plating_intent_readiness(&ground_net, &[], &scalar("1.0")).is_empty()
        );

        let nearby_chassis = board_with(
            vec![copper("CHASSIS", CopperKind::Pad, [11.0, 10.0], 0.4)],
            vec![pth([10.0, 10.0], 3.2, Some("MOUNT"))],
        );
        assert!(
            mounting_hole_plating_intent_readiness(&nearby_chassis, &[], &scalar("1.0")).is_empty()
        );
    }

    /// Bound the search for a plated mount among 2,000 distant ground zones.
    #[test]
    fn mounting_hole_plating_intent_culls_sparse_ground_fields() {
        let copper = (0..2_000)
            .map(|index| {
                copper(
                    "GND",
                    CopperKind::Zone,
                    [100.0 + (index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.2,
                )
            })
            .collect::<Vec<_>>();
        let board = board_with(copper, vec![pth([-10.0, -10.0], 3.2, Some("MOUNT"))]);

        let started = PerformanceTimer::now();
        let violations = mounting_hole_plating_intent_readiness(&board, &[], &scalar("1.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole plating intent should cull distant ground/chassis copper by grid bucket"
        );
    }

    /// Check both the lone support warning and the ordered pair of clustered anchors.
    #[test]
    fn mounting_hole_distribution_reports_single_or_clustered_holes() {
        let single = board_with(vec![], vec![npth([10.0, 10.0], 3.2)]);
        let single_violations = mounting_hole_distribution_readiness(&single, &scalar("8.0"));
        assert_eq!(single_violations.len(), 1);
        assert_eq!(
            single_violations[0].check,
            "mounting-hole-distribution-readiness"
        );

        let clustered = board_with(
            vec![],
            vec![npth([10.0, 10.0], 3.2), pth([12.0, 10.0], 3.2, Some("GND"))],
        );
        let clustered_violations = mounting_hole_distribution_readiness(&clustered, &scalar("8.0"));
        assert_eq!(clustered_violations.len(), 1);
        assert_eq!(
            clustered_violations[0].check,
            "mounting-hole-distribution-readiness"
        );
        assert_eq!(
            clustered_violations[0].locations,
            vec![[10.0, 10.0], [12.0, 10.0]]
        );
    }

    /// Exclude small drills and accept two supports spanning more than the limit.
    #[test]
    fn mounting_hole_distribution_accepts_absent_or_well_spaced_holes() {
        let absent = board_with(vec![], vec![npth([0.0, 0.0], 0.5)]);
        assert!(mounting_hole_distribution_readiness(&absent, &scalar("8.0")).is_empty());

        let spaced = board_with(
            vec![],
            vec![npth([0.0, 0.0], 3.2), pth([20.0, 0.0], 3.2, Some("GND"))],
        );
        assert!(mounting_hole_distribution_readiness(&spaced, &scalar("8.0")).is_empty());
    }

    /// Bound the hull search on 2,000 supports that fit inside the required span.
    #[test]
    fn mounting_hole_distribution_culls_sparse_clustered_hole_fields() {
        let drills = (0..2_000)
            .map(|index| {
                npth(
                    [
                        10.0 + (index % 50) as f64 * 0.01,
                        10.0 + (index / 50) as f64 * 0.01,
                    ],
                    3.2,
                )
            })
            .collect::<Vec<_>>();
        let board = board_with(vec![], drills);

        let started = PerformanceTimer::now();
        let violations = mounting_hole_distribution_readiness(&board, &scalar("8.0"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole distribution should compute clustered span by hull/calipers, not all pairs"
        );
    }

    /// Report the small positive gap between plated and unplated hardware.
    #[test]
    fn mounting_hole_spacing_reports_tight_hardware_holes() {
        let board = board_with(
            vec![],
            vec![npth([0.0, 0.0], 3.0), pth([3.4, 0.0], 3.0, Some("GND"))],
        );

        let violations = mounting_hole_spacing_readiness(&board, &scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "mounting-hole-spacing-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [3.4, 0.0]]);
    }

    /// Exclude the tiny drill even though it lies near an eligible hole.
    #[test]
    fn mounting_hole_spacing_accepts_distant_or_tiny_holes() {
        let board = board_with(
            vec![],
            vec![
                npth([0.0, 0.0], 3.0),
                pth([5.0, 0.0], 3.0, Some("GND")),
                npth([1.0, 1.0], 0.4),
            ],
        );

        assert!(mounting_hole_spacing_readiness(&board, &scalar("0.5")).is_empty());
    }

    /// Recover one close pair among 2,000 widely separated supports within the time limit.
    #[test]
    fn mounting_hole_spacing_culls_large_sparse_hole_fields() {
        let mut drills = (0..2_000)
            .map(|index| npth([20.0 + index as f64 * 4.0, 20.0], 3.0))
            .collect::<Vec<_>>();
        drills.push(npth([0.0, 0.0], 3.0));
        drills.push(pth([3.4, 0.0], 3.0, Some("GND")));
        let board = board_with(vec![], drills);

        let started = PerformanceTimer::now();
        let violations = mounting_hole_spacing_readiness(&board, &scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "mounting-hole spacing should index sparse hardware holes before exact spacing review"
        );
    }

    /// Distinguish missing outline evidence from a feature far inside the board.
    #[test]
    fn panel_feature_outline_readiness_reports_missing_outline_or_interior_feature() {
        let mut missing_outline = board_with(vec![], vec![]);
        missing_outline.panel_features = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon([5.0, 5.0], [1.0, 1.0], 0.0)],
            Some(LayerMetadata {
                name: "panel".to_string(),
            }),
        ));
        let missing = panel_feature_outline_readiness(
            &missing_outline,
            &scalar("0.5"),
            &crate::scalar::scalar("1.0e-9"),
        );
        assert_eq!(missing.len(), 1);
        assert_eq!(missing[0].check, "panel-feature-outline-readiness");

        let mut interior = board_with(vec![], vec![]);
        interior.board_outline = Some(outline());
        interior.panel_features = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon([5.0, 5.0], [1.0, 1.0], 0.0)],
            Some(LayerMetadata {
                name: "panel".to_string(),
            }),
        ));
        let interior_violations =
            panel_feature_outline_readiness(&interior, &scalar("0.5"), &scalar("1.0e-9"));
        assert_eq!(interior_violations.len(), 1);
        assert_eq!(
            interior_violations[0].check,
            "panel-feature-outline-readiness"
        );
    }

    /// Allow both absent graphics and a strip touching the left edge.
    #[test]
    fn panel_feature_outline_readiness_accepts_edge_adjacent_or_absent_features() {
        let absent = board_with(vec![], vec![]);
        assert!(
            panel_feature_outline_readiness(&absent, &scalar("0.5"), &scalar("1.0e-9")).is_empty()
        );

        let mut near_edge = board_with(vec![], vec![]);
        near_edge.board_outline = Some(outline());
        near_edge.panel_features = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon([0.1, 5.0], [0.2, 2.0], 0.0)],
            Some(LayerMetadata {
                name: "panel".to_string(),
            }),
        ));
        assert!(
            panel_feature_outline_readiness(&near_edge, &scalar("0.5"), &scalar("1.0e-9"))
                .is_empty()
        );
    }

    /// Find the isolated central graphic among 1,000 near-corner profiles within the time limit.
    #[test]
    fn panel_feature_outline_readiness_handles_sparse_panel_artwork() {
        let mut board = board_with(vec![], vec![]);
        board.board_outline = Some(outline());
        board.panel_features = Some(polygons_to_profile(
            (0..1_000)
                .map(|index| {
                    crate::geometry::rect_polygon(
                        [
                            0.10 + (index % 50) as f64 * 0.001,
                            0.10 + (index / 50) as f64 * 0.001,
                        ],
                        [0.05, 0.05],
                        0.0,
                    )
                })
                .chain([crate::geometry::rect_polygon([5.0, 5.0], [0.5, 0.5], 0.0)])
                .collect(),
            Some(LayerMetadata {
                name: "panel".to_string(),
            }),
        ));

        let started = PerformanceTimer::now();
        let violations = panel_feature_outline_readiness(&board, &scalar("0.5"), &scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "panel-feature outline review should keep sparse decorative panel artwork bounded"
        );
    }

    /// Exercise proximity on an edge-labeled net and outside material on a signal net.
    #[test]
    fn edge_plating_intent_readiness_reports_edge_intent_or_crossing_copper() {
        let mut edge_intent = board_with(
            vec![copper("EDGE_PLATING", CopperKind::Pad, [0.25, 5.0], 0.2)],
            vec![],
        );
        edge_intent.board_outline = Some(outline());
        let intent_violations =
            edge_plating_intent_readiness(&edge_intent, &[], &scalar("0.5"), &scalar("1.0e-9"));
        assert_eq!(intent_violations.len(), 1);
        assert_eq!(intent_violations[0].check, "edge-plating-intent-readiness");

        let mut crossing = board_with(
            vec![copper("SIG", CopperKind::Segment, [-0.1, 5.0], 0.4)],
            vec![],
        );
        crossing.board_outline = Some(outline());
        let crossing_violations =
            edge_plating_intent_readiness(&crossing, &[], &scalar("0.5"), &scalar("1.0e-9"));
        assert_eq!(crossing_violations.len(), 1);
        assert_eq!(
            crossing_violations[0].check,
            "edge-plating-intent-readiness"
        );
    }

    /// Ignore an interior signal and a back-layer contact excluded by the layer filter.
    #[test]
    fn edge_plating_intent_readiness_accepts_interior_or_selected_out_copper() {
        let mut interior = board_with(
            vec![copper("SIG", CopperKind::Segment, [5.0, 5.0], 0.4)],
            vec![],
        );
        interior.board_outline = Some(outline());
        assert!(
            edge_plating_intent_readiness(&interior, &[], &scalar("0.5"), &scalar("1.0e-9"))
                .is_empty()
        );

        let mut back_layer = board_with(
            vec![CopperFeature {
                layer: "B.Cu".to_string(),
                net: Some("EDGE_PLATING".to_string()),
                kind: CopperKind::Pad,
                region: polygons_to_profile(
                    vec![circle_polygon([0.25, 5.0], 0.2, 32)],
                    Some(LayerMetadata {
                        name: "B.Cu copper".to_string(),
                    }),
                ),
                location: [crate::scalar::scalar("0.25"), crate::scalar::scalar("5")],
            }],
            vec![],
        );
        back_layer.board_outline = Some(outline());
        assert!(
            edge_plating_intent_readiness(
                &back_layer,
                &["F.Cu".to_string()],
                &scalar("0.5"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Locate one edge contact among 2,000 interior segments within the time limit.
    #[test]
    fn edge_plating_intent_readiness_culls_sparse_rectangular_outline_fields() {
        let mut copper_features = (0..2_000)
            .map(|index| {
                copper(
                    &format!("SIG{index}"),
                    CopperKind::Segment,
                    [
                        2.0 + (index % 50) as f64 * 0.1,
                        2.0 + (index / 50) as f64 * 0.1,
                    ],
                    0.02,
                )
            })
            .collect::<Vec<_>>();
        copper_features.push(copper("EDGE_PLATING", CopperKind::Pad, [0.25, 5.0], 0.2));
        let mut board = board_with(copper_features, vec![]);
        board.board_outline = Some(outline());

        let started = PerformanceTimer::now();
        let violations =
            edge_plating_intent_readiness(&board, &[], &scalar("0.5"), &scalar("1.0e-9"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "edge-plating intent should use the rectangular outline fast path for sparse interior copper"
        );
    }

    /// Retain both markers when a plated pair at the left edge has too little clearance.
    #[test]
    fn castellation_pitch_readiness_reports_tight_edge_plated_holes() {
        let mut board = board_with(
            vec![],
            vec![
                pth([0.0, 3.0], 0.6, Some("CAST")),
                pth([0.0, 3.7], 0.6, Some("CAST")),
            ],
        );
        board.board_outline = Some(outline());

        let violations = castellation_pitch_readiness(&board, &scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "castellation-pitch-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 3.0], [0.0, 3.7]]);
    }

    /// Exclude the interior plated hole and accept the separated edge pair.
    #[test]
    fn castellation_pitch_readiness_accepts_distant_or_interior_plated_holes() {
        let mut board = board_with(
            vec![],
            vec![
                pth([0.0, 2.0], 0.6, Some("CAST")),
                pth([0.0, 4.0], 0.6, Some("CAST")),
                pth([5.0, 5.0], 0.6, Some("VIA")),
            ],
        );
        board.board_outline = Some(outline());

        assert!(castellation_pitch_readiness(&board, &scalar("0.5")).is_empty());
    }

    /// Find one tight pair on a tall board with 2,000 other plated holes within the time limit.
    #[test]
    fn castellation_pitch_readiness_culls_sparse_edge_hole_fields() {
        let mut drills = (0..2_000)
            .map(|index| pth([0.0, 20.0 + index as f64 * 4.0], 0.6, Some("CAST")))
            .collect::<Vec<_>>();
        drills.push(pth([0.0, 3.0], 0.6, Some("CAST")));
        drills.push(pth([0.0, 3.7], 0.6, Some("CAST")));
        let mut board = board_with(vec![], drills);
        board.board_outline = Some(polygons_to_profile(
            vec![crate::geometry::rect_polygon(
                [5.0, 4_000.0],
                [10.0, 8_100.0],
                0.0,
            )],
            Some(LayerMetadata {
                name: "large outline".to_string(),
            }),
        ));

        let started = PerformanceTimer::now();
        let violations = castellation_pitch_readiness(&board, &scalar("0.5"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "castellation pitch should index sparse edge holes before exact spacing review"
        );
    }

    /// Retain input order and leave the outline and panel graphics absent.
    fn board_with(copper: Vec<CopperFeature>, drills: Vec<DrillFeature>) -> BoardModel {
        BoardModel {
            source: "board.kicad_pcb".to_string(),
            copper,
            drills,
            board_outline: None,
            panel_features: None,
        }
    }

    /// Make a netless unplated hole from the exact binary fixture values.
    fn npth(location: [f64; 2], diameter: f64) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: None,
            plated: false,
        }
    }

    /// Give a plated hole an optional net for bonding and castellation checks.
    fn pth(location: [f64; 2], diameter: f64, net: Option<&str>) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: net.map(str::to_string),
            plated: true,
        }
    }

    /// Use the closed square from (0, 0) to (10, 10) without cutouts.
    fn outline() -> crate::PcbRegion {
        polygons_to_profile(
            vec![crate::geometry::rect_polygon([5.0, 5.0], [10.0, 10.0], 0.0)],
            Some(LayerMetadata {
                name: "outline".to_string(),
            }),
        )
    }

    /// Center a native front-layer disk and its anchor at the supplied point.
    /// The 32-segment ring is for reporting.
    fn copper(net: &str, kind: CopperKind, location: [f64; 2], radius: f64) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind,
            region: polygons_to_profile(
                vec![circle_polygon(location, radius, 32)],
                Some(LayerMetadata {
                    name: "F.Cu copper".to_string(),
                }),
            ),
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
        }
    }
}
