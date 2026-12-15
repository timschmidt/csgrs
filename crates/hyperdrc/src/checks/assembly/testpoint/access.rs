//! Native fixture diameter, side, outline and circular probe-spacing checks.

use super::{normalize_net, probe};
use crate::checks::spatial::{NativeCircleSpatialIndex, NativePointSpatialIndex};
use crate::checks::{
    distance::point_region_boundary_within, geometry_result_for_check, measurements, review_board,
    review_finding,
};
use crate::ipc356::{Ipc356AccessSide, Ipc356FeatureType, Ipc356Point, Ipc356Soldermask};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};

/// Attribute both probe and pair failures to the fixture access check.
const CHECK: &str = "testpoint-accessibility-readiness";

/// Review metadata, native probe diameters, side parity, outline clearance and
/// pair spacing. Required failures stay typed under STRICT and the shared work
/// budget. Missing diameters are explicit metadata findings, never zero-sized
/// circles. Side and outline screens use the larger of the minimum and
/// declared diameters, falling back to the minimum when absent. A probe
/// outside or touching the outline or at the edge limit prompts review.
/// Pair spacing uses declared diameters only, across sides and nets, and
/// warns strictly below the required gap. A failed comparison leaves
/// independent metadata, edge and pair findings intact. Missing spatial
/// bounds can require a quadratic pair scan.
pub fn testpoint_accessibility_readiness(
    board: &BoardModel,
    points: &[Ipc356Point],
    minimum_diameter: &Scalar,
    minimum_spacing: &Scalar,
    edge_clearance: &Scalar,
) -> Vec<Violation> {
    review_board(board, CHECK, |violations| {
        let features = board
            .copper
            .iter()
            .filter(|f| matches!(f.kind, CopperKind::Pad | CopperKind::Via))
            .filter(|f| copper_side(&f.layer).is_some())
            .collect::<Vec<_>>();
        let index =
            NativePointSpatialIndex::new(features.iter().map(|f| &f.location), minimum_spacing);
        // Retain one slot per record so a rejected diameter cannot shift pair indices.
        let mut declared = Vec::with_capacity(points.len());
        let minimum = if points.is_empty() {
            None
        } else {
            geometry_result_for_check(
                probe::radius(minimum_diameter),
                CHECK,
                &[&board.source],
                violations,
            )
        };
        for point in points {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(());
            }
            let metadata = metadata_findings(point, violations);
            geometry_result_for_check(metadata, CHECK, &[&board.source], violations);
            let radius = point.diameter.as_ref().and_then(|diameter| {
                if diameter == minimum_diameter {
                    return minimum.clone();
                }
                geometry_result_for_check(
                    probe::radius(diameter),
                    CHECK,
                    &[&board.source],
                    violations,
                )
            });
            declared.push(radius);
            let radius = declared.last().and_then(Option::as_ref);
            if point.diameter.is_some() && radius.is_none() {
                continue;
            }
            // Keep the declared radius for pair spacing, but test a shared
            // radius only once for outline and side membership.
            let radius = radius.filter(|_| point.diameter.as_ref() != Some(minimum_diameter));
            if let Some(minimum) = &minimum {
                review_finding(board, CHECK, violations, || {
                    side_parity(point, minimum_spacing, &features, &index, minimum, radius)
                });
            }
            review_finding(board, CHECK, violations, || {
                let message = match &point.diameter {
                    Some(diameter) => {
                        if minimum.is_none() || !crate::scalar::try_compare(diameter, minimum_diameter)?.is_lt() {
                            return Ok(None);
                        }
                        format!("IPC-D-356 testpoint diameter {:.6} is below minimum probe diameter {:.6}", diameter.fixed_decimal(), minimum_diameter.fixed_decimal())
                    }
                    None => "IPC-D-356 testpoint has no parsed probe diameter; review fixture probe access".into(),
                };
                finding(point, message).map(Some)
            });
            if let (Some(outline), Some(minimum)) = (&board.board_outline, &minimum) {
                review_finding(board, CHECK, violations, || {
                    let inside = outline
                        .classify_xy(point.location[0].clone(), point.location[1].clone())?
                        == hypercurve::RegionPointLocation::Inside;
                    let radii = std::iter::once(minimum).chain(radius);
                    if inside
                        && !measurements::any_match(radii, |radius| {
                            point_region_boundary_within(
                                &point.location,
                                outline,
                                &(radius + edge_clearance),
                            )
                        })?
                    {
                        return Ok(None);
                    }
                    finding(point, format!("IPC-D-356 testpoint probe is below fixture edge clearance {:.6} at the board edge", edge_clearance.fixed_decimal())).map(Some)
                });
            }
        }
        spacing_findings(board, points, &declared, minimum_spacing, violations);
        Ok(())
    })
}

/// Attach the original net name and require a finite probe marker.
fn finding(point: &Ipc356Point, message: String) -> Result<Violation, PcbGeometryUncertainty> {
    Ok(Violation::new(
        CHECK,
        Severity::Warning,
        vec![format!("net:{}", point.net)],
        None,
        Vec::new(),
        vec![measurements::report_point(&point.location)?],
        Some(message),
    ))
}

/// Check mask and side flags independently of probe geometry. Every
/// message needs the same marker, so a projection failure blocks them all.
fn metadata_findings(
    point: &Ipc356Point,
    findings: &mut Vec<Violation>,
) -> Result<(), PcbGeometryUncertainty> {
    let mask_message = match point.soldermask {
        Some(Ipc356Soldermask::Covered) => Some(
            "IPC-D-356 testpoint is marked soldermask-covered; review probe opening or test access",
        ),
        Some(Ipc356Soldermask::Unknown) => {
            Some("IPC-D-356 testpoint has unknown soldermask access; review exposed probe opening")
        }
        None if matches!(
            point.feature_type,
            None | Some(Ipc356FeatureType::Smd | Ipc356FeatureType::ThroughHole)
        ) =>
        {
            Some("IPC-D-356 testpoint has no soldermask access flag; review exposed probe opening")
        }
        _ => None,
    };
    if let Some(message) = mask_message {
        findings.push(finding(point, message.into())?);
    }
    if point.access_side.is_none() {
        findings.push(finding(
            point,
            "IPC-D-356 testpoint has no parsed access side; review top/bottom fixture access"
                .into(),
        )?);
    }
    if matches!(point.access_side, Some(Ipc356AccessSide::Both))
        && matches!(point.feature_type, Some(Ipc356FeatureType::Smd))
    {
        findings.push(finding(point, "IPC-D-356 SMD testpoint is marked accessible from both sides; review fixture side intent".into())?);
    }
    Ok(())
}

/// For a single requested side, warn only on a proved opposite-side
/// pad or via and a proved absence on the requested side. Search by
/// normalized net and native anchor within the effective radius plus
/// the larger of the requested spacing and a quarter unit.
fn side_parity(
    point: &Ipc356Point,
    minimum_spacing: &Scalar,
    features: &[&CopperFeature],
    index: &NativePointSpatialIndex,
    minimum_radius: &Scalar,
    declared_radius: Option<&Scalar>,
) -> Result<Option<Violation>, PcbGeometryUncertainty> {
    let expected = match point.access_side {
        Some(side @ (Ipc356AccessSide::Top | Ipc356AccessSide::Bottom)) => side,
        _ => return Ok(None),
    };
    let quarter = crate::scalar::scalar("0.25");
    // max(diameter, minimum)/2 + max(spacing, 0.25) has up to four
    // alternatives. Membership needs no ordering between either pair.
    let radii = std::iter::once(minimum_radius)
        .chain(declared_radius)
        .flat_map(|radius| [radius + minimum_spacing, radius + &quarter])
        .collect::<Vec<_>>();
    let mut candidates = radii
        .iter()
        .flat_map(|radius| index.candidates_near_with_radius(&point.location, radius))
        .collect::<Vec<_>>();
    candidates.sort_unstable();
    candidates.dedup();
    let net = normalize_net(&point.net);
    let (same, opposite): (Vec<_>, Vec<_>) = candidates
        .into_iter()
        .filter(|&other| {
            features[other]
                .net
                .as_deref()
                .is_some_and(|name| normalize_net(name) == net)
        })
        .partition(|&other| copper_side(&features[other].layer) == Some(expected));
    if opposite.is_empty() {
        return Ok(None);
    }
    let matches = |candidates| {
        measurements::any_match(candidates, |other: usize| {
            measurements::any_match(&radii, |radius| {
                measurements::points_within_radius(
                    &point.location,
                    &features[other].location,
                    radius,
                )
            })
        })
    };
    let expected_match = matches(same);
    if matches!(expected_match, Ok(true)) {
        return Ok(None);
    }
    let opposite_match = matches(opposite);
    if matches!(opposite_match, Ok(false)) {
        return Ok(None);
    }
    // A mismatch requires certified opposite-side evidence and certified
    // absence on the requested side; either unresolved obligation stays typed.
    expected_match?;
    opposite_match?;
    let (expected, observed) = if expected == Ipc356AccessSide::Top {
        ("top", "bottom")
    } else {
        ("bottom", "top")
    };
    Ok(Some(finding(
        point,
        format!(
            "IPC-D-356 testpoint access side is {expected}, but nearby same-net KiCad pad/via copper is only on {observed}; review fixture side and exported testpoint side"
        ),
    )?))
}

/// Map canonical outer layers and name fragments to probe sides.
/// Front hints take precedence in mixed names. Other layers do not vote.
fn copper_side(layer: &str) -> Option<Ipc356AccessSide> {
    let normalized = layer.to_ascii_lowercase();
    if normalized == "f.cu"
        || ["front", "top", "primary"]
            .iter()
            .any(|word| normalized.contains(word))
    {
        Some(Ipc356AccessSide::Top)
    } else if normalized == "b.cu"
        || ["back", "bottom", "secondary"]
            .iter()
            .any(|word| normalized.contains(word))
    {
        Some(Ipc356AccessSide::Bottom)
    } else {
        None
    }
}

/// Compare each later candidate once with its supplied radius. The
/// aligned radius list excludes missing and already rejected diameters.
/// Emit signed edge gaps in source order, including negative overlaps.
fn spacing_findings(
    board: &BoardModel,
    points: &[Ipc356Point],
    declared: &[Option<Scalar>],
    minimum_spacing: &Scalar,
    findings: &mut Vec<Violation>,
) {
    let index = NativeCircleSpatialIndex::new(
        points.iter().map(|p| (&p.location, p.diameter.as_ref())),
        minimum_spacing,
    );
    let start = findings.len();
    let mut candidate_count = 0;
    let mut exact_count = 0;
    for (left_index, left) in points.iter().enumerate() {
        if hypersolve::work_budget::exhaustion().is_some() {
            return;
        }
        let Some(left_radius) = &declared[left_index] else {
            continue;
        };
        let candidates = index.later_candidates_within_spacing(left_index, minimum_spacing);
        candidate_count += candidates.len();
        for right_index in candidates {
            let right = &points[right_index];
            if hypersolve::work_budget::exhaustion().is_some() {
                return;
            }
            let Some(right_radius) = &declared[right_index] else {
                continue;
            };
            exact_count += 1;
            review_finding(board, CHECK, findings, || {
                let combined_radius = left_radius + right_radius;
                if !measurements::points_closer_than_radius(
                    &left.location,
                    &right.location,
                    &(&combined_radius + minimum_spacing),
                )? {
                    return Ok(None);
                }
                let gap = measurements::point_distance(&left.location, &right.location)?
                    - combined_radius;
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![format!("net:{}", left.net), format!("net:{}", right.net)],
                    None,
                    Vec::new(),
                    vec![
                        measurements::report_point(&left.location)?,
                        measurements::report_point(&right.location)?,
                    ],
                    Some(format!(
                        "IPC-D-356 testpoint spacing {:.6} is below fixture probe spacing {:.6}",
                        gap.fixed_decimal(),
                        minimum_spacing.fixed_decimal()
                    )),
                )))
            });
        }
    }
    log::trace!(
        "testpoint spacing: points={} buckets={} candidates={} exact_checks={} findings={}",
        points.len(),
        index.bucket_count(),
        candidate_count,
        exact_count,
        findings.len() - start
    );
    debug_assert!(exact_count <= candidate_count);
}
