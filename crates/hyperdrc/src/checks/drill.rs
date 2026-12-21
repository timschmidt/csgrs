//! Drill, hole, slot, and castellation readiness checks.
//!
//! KiCad and Excellon records supply native centers and circular drill
//! diameters. These proxies do not capture the swept area of a slot.
//! IPC-D-356 contributes comparison points with optional diameters.
//! Native predicates use STRICT and the shared geometry work budget.
//! Candidate counts and total runtime have no separate bound here.
//! A failed required query produces a blocking uncertainty finding.

use crate::geometry::{Rect, SourceGridFacts, multipolygon_to_shapes_scalar};
use crate::ipc356::Ipc356Point;
use crate::kicad::{BoardModel, CopperFeature, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{LayerMetadata, PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

use super::outline::axis_aligned_outline_rect_with_grid;
use super::spatial::{DrillSpatialIndex, NativePointSpatialIndex, NativeRegionSpatialIndex};
use super::{
    difference_for_check, geometry_result_for_check, intersection_for_check, measurements,
    union_for_check,
};

pub(super) mod keepout;
mod plating;
/// Compare plated and mechanical hole intent against nearby copper anchors.
pub use plating::plating_intent;

/// Estimate the nominal ring of each plated drill from its nearest
/// matching copper anchor. Subtract the drill radius from `sqrt(area/π)`.
/// This is an area proxy. It cannot establish containment or the minimum
/// land width of an eccentric, rectangular or custom pad. An empty layer
/// selection admits all layers. A drill with no matching copper is skipped.
/// Report a strict shortfall as an error. Failed selection, measurement
/// or reporting produces geometry uncertainty for the affected drill.
pub fn annular_ring(
    board: &BoardModel,
    minimum_ring: &Scalar,
    selected_layers: &[String],
) -> Vec<Violation> {
    review_rings(board, minimum_ring, None, selected_layers)
}

/// Use the same proxy and selection as [`annular_ring`]. Warn only
/// when the nominal margin passes and subtracting the registration
/// tolerance makes it strictly smaller than the minimum. Preserve
/// failures in required comparisons, including equality at either limit.
pub fn annular_ring_tolerance(
    board: &BoardModel,
    minimum_ring: &Scalar,
    registration_tolerance: &Scalar,
    selected_layers: &[String],
) -> Vec<Violation> {
    review_rings(
        board,
        minimum_ring,
        Some(registration_tolerance),
        selected_layers,
    )
}

/// Share selection and measurement, keeping the nominal and registration
/// checks distinct. A failed anchor comparison belongs to the board.
/// Once selected, attach any failure to the corresponding copper layer.
fn review_rings(
    board: &BoardModel,
    minimum_ring: &Scalar,
    tolerance: Option<&Scalar>,
    selected_layers: &[String],
) -> Vec<Violation> {
    let check = if tolerance.is_some() {
        "annular-ring-tolerance"
    } else {
        "annular-ring-readiness"
    };
    let selected = selected_copper_features(board, selected_layers);
    let mut violations = Vec::new();
    for drill in board.drills.iter().filter(|d| d.plated) {
        let Some(Some(nearest)) = geometry_result_for_check(
            nearest_matching_copper(&selected, drill),
            check,
            &[&board.source],
            &mut violations,
        ) else {
            continue;
        };
        let result = (|| {
            let ring = equivalent_radius_scalar(&nearest.region)?
                - measurements::drill_radius(&drill.diameter)?;
            let short = crate::scalar::try_compare(&ring, minimum_ring)?.is_lt();
            let (severity, message) = if let Some(tolerance) = tolerance {
                if short {
                    return Ok(None);
                }
                let worst_case_ring = &ring - tolerance;
                if crate::scalar::try_compare(&worst_case_ring, minimum_ring)?.is_ge() {
                    return Ok(None);
                }
                (
                    Severity::Warning,
                    format!(
                        "nominal annular ring {ring:.6} passes minimum {minimum_ring:.6}, but worst-case ring {worst_case_ring:.6} after registration tolerance {tolerance:.6} does not"
                    ),
                )
            } else {
                if !short {
                    return Ok(None);
                }
                (
                    Severity::Error,
                    format!("annular ring {ring:.6} is below minimum {minimum_ring:.6}"),
                )
            };
            Ok(Some(Violation::new(
                check,
                severity,
                vec![nearest.layer.clone()],
                None,
                Vec::new(),
                vec![drill.try_location_f64()?],
                Some(message),
            )))
        })();
        if let Some(Some(finding)) =
            geometry_result_for_check(result, check, &[&nearest.layer], &mut violations)
        {
            violations.push(finding);
        }
    }
    violations
}

/// Review each drill independently, retaining failures at their original
/// positions. A successful `None` means this rule needs no finding.
pub(super) fn review_drills(
    drills: &[DrillFeature],
    check: &str,
    source: &str,
    mut review: impl FnMut(&DrillFeature) -> Result<Option<Violation>, PcbGeometryUncertainty>,
) -> Vec<Violation> {
    let mut findings = Vec::new();
    for drill in drills {
        match geometry_result_for_check(review(drill), check, &[source], &mut findings) {
            Some(Some(finding)) => findings.push(finding),
            None if hypersolve::work_budget::exhaustion().is_some() => break,
            _ => {}
        }
    }
    findings
}

/// Warn on a non-plated drill with positive diameter strictly below
/// the route width. This is a cutter capability screen using the
/// circular drill record. Slot length and tool path are unavailable.
/// Failed comparisons and required report coordinates stay uncertain.
pub fn routed_slot_readiness(board: &BoardModel, minimum_route_width: &Scalar) -> Vec<Violation> {
    /// Identify the non-plated drill diameter screen for cutter width.
    /// The drill record alone cannot establish a slot path.
    const CHECK: &str = "routed-slot-readiness";
    review_drills(&board.drills, CHECK, &board.source, |drill| {
        if drill.plated
            || crate::scalar::try_compare(&drill.diameter, &Scalar::zero())?.is_le()
            || crate::scalar::try_compare(&drill.diameter, minimum_route_width)?.is_ge()
        {
            return Ok(None);
        }
        Ok(Some(Violation::new(
            CHECK,
            Severity::Warning,
            vec!["KiCad NPTH drills".to_string()],
            None,
            Vec::new(),
            vec![drill.try_location_f64()?],
            Some(format!(
                "non-plated mechanical drill diameter {:.6} is below minimum route width {minimum_route_width:.6}; review routed slot or cutter capability",
                drill.diameter
            )),
        )))
    })
}

/// Intersect circular drill keepouts with selected native copper.
/// The radius is half the diameter plus clearance. A plated drill is
/// exempt from its own known net. An empty layer list selects all copper.
/// See [`drill_to_copper_clearance_with_grid`] for reporting and failures.
pub fn drill_to_copper_clearance(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    drill_to_copper_clearance_with_grid(
        board,
        extra_drills,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
        clearance,
        selected_layers,
        min_area,
    )
}

/// Review board drills followed by sidecar drills in source order.
/// The sidecar grid is advisory. Native point and region enclosures
/// schedule candidates even when the grid or a finite bound is unavailable.
/// Circular drill records cannot describe a routed slot's full extent.
///
/// Report each nonexempt intersection with a component strictly above
/// `min_area`. Tangency alone has no regularized area. Drill coordinates
/// are projected only for reports. Invalid radii, failed operations and
/// unrepresentable findings produce uncertainty without erasing other pairs.
pub fn drill_to_copper_clearance_with_grid(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    _extra_drill_grid: SourceGridFacts,
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Associate board and sidecar drill keepout errors and failed intersections
    /// with the same copper clearance rule.
    const CHECK: &str = "drill-to-copper-clearance";
    let features = selected_copper_features(board, selected_layers);
    if features.is_empty() {
        return Vec::new();
    }
    let index = NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), clearance);
    let mut violations = Vec::new();
    let mut candidate_pairs = 0_usize;
    let mut exact_intersections = 0_usize;
    for drill in board.drills.iter().chain(extra_drills) {
        let Some(radius) = geometry_result_for_check(
            drill_radius_with_clearance(drill, clearance),
            CHECK,
            &[&board.source],
            &mut violations,
        ) else {
            continue;
        };
        let candidates = index.candidates_near_point(&drill.location, &radius);
        candidate_pairs += candidates.len();
        let mut selected = candidates
            .into_iter()
            .map(|i| features[i])
            .filter(|copper| !(drill.plated && drill.net.is_some() && drill.net == copper.net))
            .peekable();
        if selected.peek().is_none() {
            continue;
        }
        let Some(keepout) = geometry_result_for_check(
            drill_keepout_region(drill, radius, "drill keepout"),
            CHECK,
            &[&board.source],
            &mut violations,
        ) else {
            continue;
        };
        for copper in selected {
            exact_intersections += 1;
            let overlap = match intersection_for_check(
                &keepout,
                &copper.region,
                CHECK,
                vec![copper.layer.clone()],
            ) {
                Ok(region) => region,
                Err(finding) => {
                    violations.push(*finding);
                    continue;
                }
            };
            let result = drill_finding_geometry(&overlap, drill, min_area);
            if let Some(Some((shapes, location))) =
                geometry_result_for_check(result, CHECK, &[&copper.layer], &mut violations)
            {
                violations.push(Violation::new(
                    CHECK,
                    Severity::Error,
                    vec![copper.layer.clone()],
                    None,
                    shapes,
                    vec![location],
                    Some(format!(
                        "drill keepout with clearance {clearance} intersects copper"
                    )),
                ));
            }
        }
    }
    log::trace!(
        "drill-to-copper clearance: source={} drills={} copper_features={} spatial_buckets={} candidate_pairs={} exact_intersections={} clearance={clearance:.6} violations={}",
        board.source,
        board.drills.len() + extra_drills.len(),
        features.len(),
        index.bucket_count(),
        candidate_pairs,
        exact_intersections,
        violations.len()
    );
    violations
}

/// Report circular drill pairs whose signed edge gap is strictly below
/// `clearance`. The gap is the center distance minus both radii. Overlap
/// gives a negative gap and equality with the threshold passes.
///
/// Number board drills first, then extra drills. Findings follow increasing
/// index pairs `(i, j)` with `i < j`, including pairs within either input.
/// The grid can skip separated pairs. Missing enclosures keep candidates
/// for the native gap check, which runs at most once per pair.
///
/// Invalid diameters, failed comparisons and unprojectable finding markers
/// produce uncertainty for the affected pairs. Shared solver budget
/// exhaustion replaces the check's results with one uncertainty finding.
pub fn drill_spacing(
    board_drills: &[DrillFeature],
    extra_drills: &[DrillFeature],
    clearance: &Scalar,
) -> Vec<Violation> {
    crate::checks::run_geometry_check("drill-spacing", &["drills"], || {
        crate::operations::evaluate("drill-spacing", None, || {
            let mut drills = board_drills.to_vec();
            drills.extend_from_slice(extra_drills);
            let drill_index = DrillSpatialIndex::new(&drills, clearance);
            let mut violations = Vec::new();
            let mut candidate_pairs = 0_usize;
            for (left_index, left) in drills.iter().enumerate() {
                for right_index in
                    drill_index.later_candidates_within_spacing(left_index, clearance)
                {
                    candidate_pairs += 1;
                    let right = &drills[right_index];
                    let result = (|| {
                        let edge_gap = measurements::drill_edge_gap(left, right)?;
                        if crate::scalar::try_compare(&edge_gap, clearance)?.is_ge() {
                            return Ok(None);
                        }
                        Ok(Some(Violation::new(
                            "drill-spacing",
                            Severity::Error,
                            vec!["drills".to_string()],
                            None,
                            Vec::new(),
                            vec![
                                measurements::report_point(&left.location)?,
                                measurements::report_point(&right.location)?,
                            ],
                            Some(format!(
                                "drill edge spacing {edge_gap:.6} is below clearance {clearance:.6}"
                            )),
                        )))
                    })();
                    if let Some(Some(finding)) = geometry_result_for_check(
                        result,
                        "drill-spacing",
                        &["drills"],
                        &mut violations,
                    ) {
                        violations.push(finding);
                    }
                    if hypersolve::work_budget::exhaustion().is_some() {
                        // The enclosing evaluation reports the shared denial.
                        return Ok(violations);
                    }
                }
            }
            log::trace!(
                "drill spacing: drills={} spatial_buckets={} candidate_pairs={} clearance={clearance:.6} violations={}",
                drills.len(),
                drill_index.bucket_count(),
                candidate_pairs,
                violations.len()
            );
            Ok(violations)
        })
    })
}

/// Report circular keepout material outside the board after applying
/// clearance. Board drills precede sidecar drills. Touching the outline
/// from inside has no outside area. See [`board_outline_drill_clearance_with_grid`].
pub fn board_outline_drill_clearance(
    drill_source: &str,
    outline_name: &str,
    outline: &PcbRegion,
    board_drills: &[DrillFeature],
    extra_drills: &[DrillFeature],
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    board_outline_drill_clearance_with_grid(
        drill_source,
        outline_name,
        outline,
        board_drills,
        extra_drills,
        clearance,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Use the supplied grid only to recognize a lossless rectangular
/// outline. Skip a disk only on certified containment. Otherwise
/// subtract the native board, including any holes. Report components
/// strictly above `min_area`. Invalid disks and failed geometry or
/// report queries remain uncertainty alongside independent findings.
#[allow(clippy::too_many_arguments)] // Preserve the public check API's named input channels.
pub fn board_outline_drill_clearance_with_grid(
    drill_source: &str,
    outline_name: &str,
    outline: &PcbRegion,
    board_drills: &[DrillFeature],
    extra_drills: &[DrillFeature],
    clearance: &Scalar,
    min_area: &Scalar,
    grid: SourceGridFacts,
) -> Vec<Violation> {
    /// Label drill keepout material beyond the outline or inside cutouts and
    /// failures to establish containment.
    const CHECK: &str = "board-outline-drill-clearance";
    let layers = [drill_source, outline_name];
    let mut findings = Vec::new();
    let rect = axis_aligned_outline_rect_with_grid(outline, grid);
    let mut skipped = 0_usize;
    let mut differences = 0_usize;
    for drill in board_drills.iter().chain(extra_drills) {
        let Some(radius) = geometry_result_for_check(
            drill_radius_with_clearance(drill, clearance),
            CHECK,
            &layers,
            &mut findings,
        ) else {
            continue;
        };
        if rect
            .as_ref()
            .is_some_and(|rect| drill_keepout_inside_rect(drill, rect, &radius))
        {
            skipped += 1;
            continue;
        }
        let Some(disk) = geometry_result_for_check(
            drill_keepout_region(drill, radius, "drill edge keepout"),
            CHECK,
            &layers,
            &mut findings,
        ) else {
            continue;
        };
        differences += 1;
        if let Some((shapes, location)) = outside_drill_geometry(
            &disk,
            outline,
            drill,
            min_area,
            CHECK,
            layers,
            &mut findings,
        ) {
            findings.push(Violation::new(
                CHECK,
                Severity::Error,
                vec![drill_source.to_owned(), outline_name.to_owned()],
                None,
                shapes,
                vec![location],
                Some(format!(
                    "drill edge is within board outline clearance {clearance}"
                )),
            ));
        }
    }
    log::trace!(
        "board-outline drill clearance: drill_source={drill_source} outline={outline_name} drills={} outline_fast_path={} skipped_rect_inside={skipped} exact_difference_checks={differences} violations={} clearance={clearance:.6} min_area={min_area:.9}",
        board_drills.len() + extra_drills.len(),
        rect.is_some(),
        findings.len()
    );
    findings
}

/// Reportable components and their finite drill-center marker.
type DrillGeometry = (Vec<crate::report::ViolationPolygon>, [f64; 2]);

/// Apply the native area threshold and project a center only when a
/// component survives. A required projection failure rejects the finding.
fn drill_finding_geometry(
    region: &PcbRegion,
    drill: &DrillFeature,
    min_area: &Scalar,
) -> Result<Option<DrillGeometry>, PcbGeometryUncertainty> {
    let shapes = multipolygon_to_shapes_scalar(&region.try_to_multipolygon()?, min_area)?;
    if shapes.is_empty() {
        return Ok(None);
    }
    Ok(Some((shapes, drill.try_location_f64()?)))
}

/// Subtract the native board from one disk and record Boolean and
/// reporting failures on the same sources as the requested review.
fn outside_drill_geometry(
    disk: &PcbRegion,
    outline: &PcbRegion,
    drill: &DrillFeature,
    min_area: &Scalar,
    check: &str,
    layers: [&str; 2],
    findings: &mut Vec<Violation>,
) -> Option<DrillGeometry> {
    let outside = match difference_for_check(disk, outline, check, layers.map(str::to_owned).into())
    {
        Ok(region) => region,
        Err(uncertainty) => {
            findings.push(*uncertainty);
            return None;
        }
    };
    geometry_result_for_check(
        drill_finding_geometry(&outside, drill, min_area),
        check,
        &layers,
        findings,
    )
    .flatten()
}

/// Warn when a plated drill has material outside the retained board
/// above `min_area`. A fully external hole can also qualify. Without
/// an outline there is no review. Failures stay visible per hole.
pub fn castellation_intent(board: &BoardModel, min_area: &Scalar) -> Vec<Violation> {
    review_castellations(board, None, min_area)
}

/// Apply the outside-area test of [`castellation_intent`] only to
/// plated holes strictly smaller than `minimum_diameter`. A failed
/// diameter comparison produces uncertainty without a diameter warning.
pub fn castellation_hole_readiness(
    board: &BoardModel,
    minimum_diameter: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_castellations(board, Some(minimum_diameter), min_area)
}

/// Keep the intent and minimum-size rules on the same exact disks.
/// Consume a diameter threshold only for the minimum-size rule.
fn review_castellations(
    board: &BoardModel,
    minimum: Option<&Scalar>,
    min_area: &Scalar,
) -> Vec<Violation> {
    let Some(outline) = &board.board_outline else {
        return vec![];
    };
    let check = if minimum.is_some() {
        "castellation-hole-readiness"
    } else {
        "castellation-intent"
    };
    let layers = [board.source.as_str(), "KiCad Edge.Cuts"];
    let mut plated = 0_usize;
    let mut differences = 0_usize;
    let mut findings = Vec::new();
    for drill in board.drills.iter().filter(|d| d.plated) {
        plated += 1;
        let disk = (|| {
            if let Some(limit) = minimum
                && crate::scalar::try_compare(&drill.diameter, limit)?.is_ge()
            {
                return Ok(None);
            }
            let radius = measurements::drill_radius(&drill.diameter)?;
            drill_keepout_region(drill, radius, "plated drill hole").map(Some)
        })();
        let Some(Some(disk)) = geometry_result_for_check(disk, check, &layers, &mut findings)
        else {
            continue;
        };
        differences += 1;
        let Some((shapes, location)) = outside_drill_geometry(
            &disk,
            outline,
            drill,
            min_area,
            check,
            layers,
            &mut findings,
        ) else {
            continue;
        };
        let message = match minimum {
            Some(limit) => format!(
                "plated drill crossing the board outline has diameter {:.6} below minimum castellation diameter {limit:.6}",
                drill.diameter
            ),
            None => "plated drill hole crosses the board outline; confirm castellation or plated-edge intent".to_owned(),
        };
        findings.push(Violation::new(
            check,
            Severity::Warning,
            layers.map(str::to_owned).into(),
            None,
            shapes,
            vec![location],
            Some(message),
        ));
    }
    log::trace!(
        "castellation review: check={check} source={} plated_holes={plated} exact_difference_checks={differences} violations={}",
        board.source,
        findings.len()
    );
    findings
}

/// Warn when board thickness divided by a positive diameter exceeds
/// the maximum. A nonpositive diameter has a dedicated warning. Failure
/// to certify the sign, ratio, comparison or marker yields uncertainty.
pub fn drill_aspect_ratio(
    source: &str,
    drills: &[DrillFeature],
    board_thickness: &Scalar,
    max_aspect_ratio: &Scalar,
) -> Vec<Violation> {
    /// Tie undefined and excessive thickness-to-diameter ratios and failed
    /// measurements to the same drill review.
    const CHECK: &str = "drill-aspect-ratio";
    review_drills(drills, CHECK, source, |drill| {
        let message = if crate::scalar::try_compare(&drill.diameter, &Scalar::zero())?.is_le() {
            "drill diameter is not positive, so aspect ratio is undefined".to_owned()
        } else {
            let aspect_ratio = crate::scalar::try_divide(board_thickness, &drill.diameter)?;
            if crate::scalar::try_compare(&aspect_ratio, max_aspect_ratio)?.is_le() {
                return Ok(None);
            }
            format!(
                "drill aspect ratio {aspect_ratio:.3} exceeds maximum {max_aspect_ratio:.3} for board thickness {board_thickness:.3}"
            )
        };
        Ok(Some(Violation::new(
            CHECK,
            Severity::Warning,
            vec![source.to_owned()],
            None,
            Vec::new(),
            vec![drill.try_location_f64()?],
            Some(message),
        )))
    })
}

/// Compare KiCad with Excellon, then Excellon with IPC-D-356. Include
/// centers at the tolerance limit. Warn only when two positive diameters
/// differ by strictly more than that tolerance. Skip IPC records without
/// diameters. Preserve required comparison or marker failures for each
/// source pair. Shared budget exhaustion rejects the whole review.
pub fn drill_table_consistency(
    board_drills: &[DrillFeature],
    extra_drills: &[DrillFeature],
    ipc356_points: &[Ipc356Point],
    tolerance: &Scalar,
) -> Vec<Violation> {
    crate::checks::run_geometry_check(
        "drill-table-consistency",
        &["KiCad drills", "Excellon drills", "IPC-D-356 drills"],
        || {
            crate::operations::evaluate("drill-table-consistency", None, || {
                let extra_index = NativePointSpatialIndex::new(
                    extra_drills.iter().map(|drill| &drill.location),
                    tolerance,
                );
                // Keep every source index, including points without finite report coordinates.
                let ipc_index = NativePointSpatialIndex::new(
                    ipc356_points.iter().map(|point| &point.location),
                    tolerance,
                );
                let mut violations = Vec::new();
                let mut candidate_pairs = 0_usize;
                let mut review_pair = |sources: [&str; 2],
                                       left: &DrillFeature,
                                       center: &[Scalar; 2],
                                       diameter: &Scalar| {
                    let result = drill_table_violation(sources, left, center, diameter, tolerance);
                    if let Some(Some(finding)) = geometry_result_for_check(
                        result,
                        "drill-table-consistency",
                        &sources,
                        &mut violations,
                    ) {
                        violations.push(finding);
                    }
                };
                for board_drill in board_drills {
                    for index in extra_index.candidates_near(&board_drill.location) {
                        candidate_pairs += 1;
                        let other = &extra_drills[index];
                        review_pair(
                            ["KiCad drills", "Excellon drills"],
                            board_drill,
                            &other.location,
                            &other.diameter,
                        );
                        if hypersolve::work_budget::exhaustion().is_some() {
                            return Ok(violations);
                        }
                    }
                }
                for extra_drill in extra_drills {
                    for index in ipc_index.candidates_near(&extra_drill.location) {
                        candidate_pairs += 1;
                        let point = &ipc356_points[index];
                        let Some(diameter) = &point.diameter else {
                            continue;
                        };
                        review_pair(
                            ["Excellon drills", "IPC-D-356 drills"],
                            extra_drill,
                            &point.location,
                            diameter,
                        );
                        if hypersolve::work_budget::exhaustion().is_some() {
                            return Ok(violations);
                        }
                    }
                }
                log::trace!(
                    "drill table consistency: board_drills={} extra_drills={} ipc356_points={} extra_drill_buckets={} ipc356_buckets={} candidate_pairs={} tolerance={tolerance:.6} violations={}",
                    board_drills.len(),
                    extra_drills.len(),
                    ipc356_points.len(),
                    extra_index.bucket_count(),
                    ipc_index.bucket_count(),
                    candidate_pairs,
                    violations.len()
                );
                Ok(violations)
            })
        },
    )
}

/// Union circular holes in source order with the supplied layer label.
/// Empty input and zero diameters contribute no material. Return the
/// first construction or Boolean failure under `requested_check` without
/// publishing a partial union. No report coordinates are required.
pub fn drills_to_region(
    drills: &[DrillFeature],
    name: &str,
    requested_check: &str,
) -> Result<PcbRegion, Box<Violation>> {
    let layers = vec![name.to_string()];
    let metadata = Some(LayerMetadata {
        name: name.to_string(),
    });
    let mut combined: Option<PcbRegion> = None;
    for drill in drills {
        let radius = crate::scalar::half(&drill.diameter);
        let circle = super::required_geometry_for_check(
            drill_keepout_region(drill, radius, name),
            requested_check,
            layers.clone(),
        )?;
        combined = Some(match combined {
            None => circle,
            Some(current) => union_for_check(&current, &circle, requested_check, layers.clone())?,
        });
    }
    Ok(combined.unwrap_or_else(|| PcbRegion::new(hypercurve::CurveRegion2::empty(), metadata)))
}

/// Measure all eligible native anchors. A known drill net restricts
/// matches. Keep the first certified minimum and propagate any failed
/// distance or comparison. No eligible feature gives `Ok(None)`.
fn nearest_matching_copper<'a>(
    features: &[&'a CopperFeature],
    drill: &DrillFeature,
) -> Result<Option<&'a CopperFeature>, PcbGeometryUncertainty> {
    let candidates = features
        .iter()
        .copied()
        .filter(|f| drill.net.is_none() || f.net == drill.net)
        .map(|f| {
            measurements::point_distance(&f.location, &drill.location)
                .map(|distance| Some((f, distance)))
        });
    Ok(super::distance::minimum_metric(candidates)?.map(|(feature, _)| feature))
}

/// Preserve board order and include all layers when no filter was supplied.
fn selected_copper_features<'a>(
    board: &'a BoardModel,
    selected_layers: &[String],
) -> Vec<&'a CopperFeature> {
    board
        .copper
        .iter()
        .filter(|feature| selected_layers.is_empty() || selected_layers.contains(&feature.layer))
        .collect()
}

/// Match native area to a disk and propagate missing integrals, division
/// failures and uncertified square roots. Empty area yields radius zero.
fn equivalent_radius_scalar(region: &PcbRegion) -> Result<Scalar, PcbGeometryUncertainty> {
    let area = region.try_area()?;
    let squared = crate::scalar::try_divide(&area, &Scalar::pi())?;
    squared
        .sqrt()
        .map_err(|error| region.geometry_uncertainty("equivalent-area-radius", error))
}

/// Two positive diameters conflict only above the absolute tolerance.
/// Stop on the first certified exclusion or required comparison failure.
fn diameters_conflict(
    left: &Scalar,
    right: &Scalar,
    tolerance: &Scalar,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    Ok(crate::scalar::try_compare(left, &Scalar::zero())?.is_gt()
        && crate::scalar::try_compare(right, &Scalar::zero())?.is_gt()
        && crate::scalar::try_compare(&(left - right).abs(), tolerance)?.is_gt())
}

/// Test the two records before projecting either center. A certified
/// exclusion returns no warning. Propagate a required marker or order
/// failure to the caller for attribution to this source pair.
fn drill_table_violation(
    sources: [&str; 2],
    left: &DrillFeature,
    center: &[Scalar; 2],
    diameter: &Scalar,
    tolerance: &Scalar,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    if !measurements::points_within_radius(&left.location, center, tolerance)?
        || !diameters_conflict(&left.diameter, diameter, tolerance)?
    {
        return Ok(None);
    }
    let [left_source, right_source] = sources;
    let left_diameter = &left.diameter;
    Ok(Some(Violation::new(
        "drill-table-consistency",
        Severity::Warning,
        sources.map(str::to_owned).into(),
        None,
        Vec::new(),
        vec![
            measurements::report_point(&left.location)?,
            measurements::report_point(center)?,
        ],
        Some(format!(
            "{left_source} diameter {left_diameter:.6} conflicts with {right_source} diameter {diameter:.6}"
        )),
    )))
}

/// Validate the diameter before adding the signed clearance. Reject
/// negative or undecided resulting radii before spatial scheduling.
pub(super) fn drill_radius_with_clearance(
    drill: &DrillFeature,
    clearance: &Scalar,
) -> Result<Scalar, PcbGeometryUncertainty> {
    let radius = measurements::drill_radius(&drill.diameter)? + clearance;
    if crate::scalar::try_compare(&radius, &Scalar::zero())?.is_lt() {
        return Err(crate::operations::failure(
            "drill-keepout",
            None,
            "negative keepout radius",
        ));
    }
    Ok(radius)
}

/// Construct a labeled native disk. A zero radius gives empty material.
/// Propagate any failure before attaching the diagnostic layer.
pub(super) fn drill_keepout_region(
    drill: &DrillFeature,
    radius: Scalar,
    name: &str,
) -> Result<PcbRegion, crate::PcbGeometryUncertainty> {
    let profile = crate::geometry::circle_region(&drill.location, &radius)?;
    Ok(PcbRegion::new(
        profile,
        Some(LayerMetadata {
            name: name.to_string(),
        }),
    ))
}

/// Prove containment of the closed disk using its validated native
/// radius and all four exact extrema of the recognized rectangle.
/// Any missing bound or comparison sends the drill to difference.
pub(super) fn drill_keepout_inside_rect(
    drill: &DrillFeature,
    rect: &Rect<f64>,
    radius: &Scalar,
) -> bool {
    let (Ok(min_x), Ok(min_y), Ok(max_x), Ok(max_y)) = (
        Scalar::try_from(rect.min().x),
        Scalar::try_from(rect.min().y),
        Scalar::try_from(rect.max().x),
        Scalar::try_from(rect.max().y),
    ) else {
        return false;
    };

    crate::scalar::ge(&(&drill.location[0] - radius), &min_x)
        && crate::scalar::le(&(&drill.location[0] + radius), &max_x)
        && crate::scalar::ge(&(&drill.location[1] - radius), &min_y)
        && crate::scalar::le(&(&drill.location[1] + radius), &max_y)
}

/// Drill fixtures for exact clearance, matching and sparse scheduling.
#[cfg(test)]
mod tests {
    use super::{
        board_outline_drill_clearance, board_outline_drill_clearance_with_grid,
        drill_table_consistency, drill_to_copper_clearance, drill_to_copper_clearance_with_grid,
    };
    use crate::LayerMetadata;
    use crate::geometry::{
        SourceGridFacts, SourceUnit, line_polygon, polygons_to_profile, rect_polygon,
    };
    use crate::ipc356::Ipc356Point;
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};

    /// A plated drill still intersects a segment assigned to another net.
    #[test]
    fn drill_to_copper_clearance_reports_other_net_copper() {
        let mut board = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.20)]);
        board.drills = vec![drill(Some("GND"), [0.0, 0.0], 0.40, true)];

        let violations = drill_to_copper_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-to-copper-clearance");
    }

    /// Retaining a sidecar grid must leave the non-plated overlap visible.
    #[test]
    fn drill_to_copper_clearance_accepts_retained_excellon_grid_for_broad_phase() {
        let board = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.20)]);
        let extra_drills = vec![drill(None, [0.0, 0.0], 0.40, false)];
        let grid = SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000);

        let violations = drill_to_copper_clearance_with_grid(
            &board,
            &extra_drills,
            grid,
            &crate::scalar::scalar("0.20"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-to-copper-clearance");
    }

    /// Exercise the known-net exemption and the independent layer filter.
    #[test]
    fn drill_to_copper_clearance_allows_same_net_plated_and_selected_out_copper() {
        let mut same_net = board_with_copper(vec![segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.20)]);
        same_net.drills = vec![drill(Some("SIG"), [0.0, 0.0], 0.40, true)];
        assert!(
            drill_to_copper_clearance(
                &same_net,
                &[],
                &crate::scalar::scalar("0.20"),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );

        let mut selected_out = board_with_copper(vec![segment_on_layer(
            "B.Cu",
            "SIG",
            [-1.0, 0.0],
            [1.0, 0.0],
            0.20,
        )]);
        selected_out.drills = vec![drill(None, [0.0, 0.0], 0.40, false)];
        assert!(
            drill_to_copper_clearance(
                &selected_out,
                &[],
                &crate::scalar::scalar("0.20"),
                &["F.Cu".to_string()],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Recover the lone nearby trace among 900 distant pads within the time limit.
    #[test]
    fn drill_to_copper_clearance_culls_large_sparse_feature_sets() {
        let mut copper = Vec::new();
        for index in 0..900 {
            copper.push(pad(
                &format!("N{index}"),
                [20.0 + index as f64 * 2.0, 20.0],
                [0.4, 0.4],
            ));
        }
        copper.push(segment("SIG", [-1.0, 0.0], [1.0, 0.0], 0.20));
        let mut board = board_with_copper(copper);
        board.drills = vec![drill(None, [0.0, 0.0], 0.40, false)];

        let started = std::time::Instant::now();
        let violations = drill_to_copper_clearance(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "drill-to-copper clearance should cull sparse copper before exact CSG"
        );
    }

    /// Only the first pair has edge gap 0.15 below the 0.20 rule.
    #[test]
    fn drill_spacing_reports_close_holes_and_allows_distant_holes() {
        let drills = vec![
            drill(None, [0.0, 0.0], 0.40, true),
            drill(None, [0.55, 0.0], 0.40, true),
            drill(None, [3.0, 0.0], 0.40, true),
        ];

        let violations = super::drill_spacing(&drills, &[], &crate::scalar::scalar("0.20"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "drill-spacing");
    }

    /// Require one close pair despite 2,000 distant holes and bound review time.
    #[test]
    fn drill_spacing_culls_large_sparse_drill_fields() {
        let mut drills = (0..2_000)
            .map(|index| drill(None, [10.0 + index as f64 * 2.0, 10.0], 0.30, true))
            .collect::<Vec<_>>();
        drills.push(drill(None, [0.0, 0.0], 0.40, true));
        drills.push(drill(None, [0.55, 0.0], 0.40, true));

        let started = std::time::Instant::now();
        let violations = super::drill_spacing(&drills, &[], &crate::scalar::scalar("0.20"));

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "drill spacing should cull sparse drill fields before exact edge-gap review"
        );
    }

    /// Check the sparse edge exception and time the review of 2,000 inset holes.
    #[test]
    fn board_outline_drill_clearance_skips_rectangular_interior_drill_fields() {
        let outline = region(vec![rect_polygon([50.0, 50.0], [100.0, 100.0], 0.0)]);
        let mut drills = (0..2_000)
            .map(|index| {
                drill(
                    None,
                    [
                        5.0 + (index % 50) as f64 * 1.5,
                        5.0 + (index / 50) as f64 * 1.5,
                    ],
                    0.30,
                    false,
                )
            })
            .collect::<Vec<_>>();
        drills.push(drill(None, [0.35, 50.0], 0.30, false));

        let started = std::time::Instant::now();
        let violations = board_outline_drill_clearance(
            "KiCad drills",
            "KiCad Edge.Cuts",
            &outline,
            &drills,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "board-outline drill clearance should skip inset drills on rectangular outlines before exact CSG"
        );
    }

    /// Only the sidecar center at X = 0.35 crosses the clearance band.
    #[test]
    fn board_outline_drill_clearance_accepts_retained_excellon_grid_for_rect_fast_path() {
        let outline = region(vec![rect_polygon([50.0, 50.0], [100.0, 100.0], 0.0)]);
        let drills = vec![
            drill(None, [50.0, 50.0], 0.30, false),
            drill(None, [0.35, 50.0], 0.30, false),
        ];
        let grid = SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000);

        let violations = board_outline_drill_clearance_with_grid(
            "Excellon drills",
            "Gerber profile",
            &outline,
            &[],
            &drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
            grid,
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "board-outline-drill-clearance");
        assert_eq!(violations[0].locations, vec![[0.35, 50.0]]);
    }

    /// Require both comparisons through the intermediate Excellon hit.
    #[test]
    fn drill_table_consistency_reports_nearby_cross_source_conflicts() {
        let board_drills = vec![drill(None, [0.0, 0.0], 0.40, true)];
        let extra_drills = vec![drill(None, [0.05, 0.0], 0.60, true)];
        let ipc_points = vec![ipc_point([0.06, 0.0], Some(0.80))];

        let violations = drill_table_consistency(
            &board_drills,
            &extra_drills,
            &ipc_points,
            &crate::scalar::scalar("0.10"),
        );

        assert_eq!(violations.len(), 2);
        assert!(
            violations
                .iter()
                .all(|violation| violation.check == "drill-table-consistency")
        );
    }

    /// Keep both conflicts while bounding the review time with 4,000 distant records.
    #[test]
    fn drill_table_consistency_culls_large_sparse_sidecars() {
        let board_drills = vec![drill(None, [0.0, 0.0], 0.40, true)];
        let mut extra_drills = (0..2_000)
            .map(|index| drill(None, [20.0 + index as f64 * 2.0, 20.0], 0.60, true))
            .collect::<Vec<_>>();
        extra_drills.push(drill(None, [0.05, 0.0], 0.60, true));
        let mut ipc_points = (0..2_000)
            .map(|index| ipc_point([40.0 + index as f64 * 2.0, 40.0], Some(0.80)))
            .collect::<Vec<_>>();
        ipc_points.push(ipc_point([0.06, 0.0], Some(0.80)));

        let started = std::time::Instant::now();
        let violations = drill_table_consistency(
            &board_drills,
            &extra_drills,
            &ipc_points,
            &crate::scalar::scalar("0.10"),
        );

        assert_eq!(violations.len(), 2);
        assert!(
            started.elapsed() < std::time::Duration::from_secs(2),
            "drill-table consistency should index sparse sidecar records before exact diameter review"
        );
    }

    /// Supply only the authored copper in an otherwise empty test board.
    fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Aggregate native test polygons under a common outline label.
    fn region(polygons: Vec<crate::geometry::Polygon<f64>>) -> crate::PcbRegion {
        polygons_to_profile(
            polygons,
            Some(LayerMetadata {
                name: "outline".to_string(),
            }),
        )
    }

    /// Place a round-ended segment on front copper.
    fn segment(net: &str, start: [f64; 2], end: [f64; 2], width: f64) -> CopperFeature {
        segment_on_layer("F.Cu", net, start, end, width)
    }

    /// Use the segment midpoint as its anchor and retain the native stroke.
    fn segment_on_layer(
        layer: &str,
        net: &str,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Segment,
            location: [
                crate::geometry::exact_real((start[0] + end[0]) / 2.0),
                crate::geometry::exact_real((start[1] + end[1]) / 2.0),
            ],
            region: polygons_to_profile(
                vec![line_polygon(start, end, width).expect("test segment should be valid")],
                Some(LayerMetadata {
                    name: "segment".to_string(),
                }),
            ),
        }
    }

    /// Place an axis-aligned rectangular pad with the supplied front-layer net.
    fn pad(net: &str, location: [f64; 2], size: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Pad,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(location, size, 0.0)],
                Some(LayerMetadata {
                    name: "pad".to_string(),
                }),
            ),
        }
    }

    /// Lift finite coordinates and diameter exactly and attach optional plating evidence.
    fn drill(net: Option<&str>, location: [f64; 2], diameter: f64, plated: bool) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: net.map(str::to_string),
            plated,
        }
    }

    /// Create a sidecar test point with just a net, center and optional diameter.
    fn ipc_point(location: [f64; 2], diameter: Option<f64>) -> Ipc356Point {
        Ipc356Point {
            net: "SIG".to_string(),
            reference: None,
            pin: None,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: diameter.map(crate::geometry::exact_real),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }
    }
}
