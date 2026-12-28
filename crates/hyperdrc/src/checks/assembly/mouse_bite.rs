//! Native diameter and center-spacing decisions for mouse-bite drill rows.

use crate::checks::{
    geometry_result_for_check, measurements, review_board, review_finding,
    spatial::NativePointSpatialIndex,
};
use crate::kicad::{BoardModel, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};

/// Review each nonplated board and sidecar drill at or below the
/// maximum diameter. Warn for a diameter below the minimum and, separately,
/// for isolation or a pitch shortfall. Two close drills can each warn.
/// Unresolved eligibility cannot prove presence or absence. Keep independent
/// warnings, collapsing consecutive identical board-level failures. A
/// shared budget denial rejects the review. Dense rows may need all pairs.
///
/// Certified native enclosures schedule candidates. Diameter eligibility,
/// closed maximum pitch and strict minimum pitch use checked predicates.
/// A valid row needs a certified neighbor and no unresolved too-close candidate;
/// it does not need to order equally distant neighbors. A certified too-close
/// pair proves a spacing finding even if another candidate is unresolved.
/// Prefer the nearest certified bad pair when its order can be proved, keeping
/// the first certified bad pair when only that optional ordering is unavailable.
pub fn mouse_bite_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    minimum_diameter: &Scalar,
    maximum_diameter: &Scalar,
    minimum_spacing: &Scalar,
    maximum_spacing: &Scalar,
) -> Vec<Violation> {
    /// Group drill diameter, isolation and pitch findings under the mouse-bite rule,
    /// including uncertainty about which holes qualify.
    const CHECK: &str = "mouse-bite-readiness";
    review_board(board, CHECK, |violations| {
        // Diagnostic decimals need absolute output precision, not a proof
        // of a nonzero leading digit in a possibly cancelled native value.
        let minimum_diameter_text = minimum_diameter.fixed_decimal();
        let maximum_diameter_text = maximum_diameter.fixed_decimal();
        let minimum_spacing_text = minimum_spacing.fixed_decimal();
        let maximum_spacing_text = maximum_spacing.fixed_decimal();
        let mut candidates = Vec::new();
        for drill in board.drills.iter().chain(extra_drills) {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(());
            }
            if drill.plated {
                continue;
            }
            let order = geometry_result_for_check(
                crate::scalar::try_compare(&drill.diameter, maximum_diameter),
                CHECK,
                &[&board.source],
                violations,
            );
            if !order.is_some_and(|order| order.is_gt()) {
                candidates.push(Candidate {
                    drill,
                    eligible: order.is_some(),
                });
            }
        }
        let index = NativePointSpatialIndex::new(
            candidates.iter().map(|c| &c.drill.location),
            maximum_spacing,
        )?;
        for candidate in &candidates {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(());
            }
            if !candidate.eligible {
                continue;
            }
            let drill = candidate.drill;
            review_finding(board, CHECK, violations, || {
                if crate::scalar::try_compare(&drill.diameter, minimum_diameter)?.is_ge() {
                    return Ok(None);
                }
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec!["mouse-bites".into()],
                    None,
                    Vec::new(),
                    vec![measurements::report_point(&drill.location)?],
                    Some(format!(
                        "likely mouse-bite drill diameter {:.6} is below minimum {minimum_diameter_text:.6}",
                        drill.diameter.fixed_decimal()
                    )),
                )))
            });
        }
        let mut neighbor_hits = 0;
        for (left_index, candidate) in candidates.iter().enumerate() {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if !candidate.eligible {
                continue;
            }
            let left = candidate.drill;
            let mut nearby = index.candidates_near(&left.location)?;
            nearby.retain(|&other| other != left_index);
            neighbor_hits += nearby.len();
            review_finding(board, CHECK, violations, || {
                match inspect_neighbors(
                    left,
                    &candidates,
                    nearby,
                    minimum_spacing,
                    maximum_spacing,
                )? {
                    Neighbors::Valid | Neighbors::Possible => Ok(None),
                    Neighbors::Missing => {
                        let message = format!(
                            "likely mouse-bite drill has no neighboring mouse-bite center within maximum expected spacing {maximum_spacing_text:.6}"
                        );
                        Ok(Some(Violation::new(
                            CHECK,
                            Severity::Warning,
                            vec!["mouse-bites".into()],
                            None,
                            Vec::new(),
                            vec![measurements::report_point(&left.location)?],
                            Some(message),
                        )))
                    }
                    Neighbors::TooClose { right, distance } => {
                        let message = format!(
                            "likely mouse-bite drill center spacing {:.6} is outside expected range {minimum_spacing_text:.6}..{maximum_spacing_text:.6}",
                            distance.fixed_decimal()
                        );
                        Ok(Some(Violation::new(
                            CHECK,
                            Severity::Warning,
                            vec!["mouse-bites".into()],
                            None,
                            Vec::new(),
                            vec![
                                measurements::report_point(&left.location)?,
                                measurements::report_point(&candidates[right].drill.location)?,
                            ],
                            Some(message),
                        )))
                    }
                }
            });
        }
        // Both directions of the same unresolved pair can yield the
        // same unlocated receipt. Keep distinct messages and every warning.
        violations.dedup_by(|a, b| {
            a.check() == "geometry-uncertainty"
                && a.check() == b.check()
                && a.message() == b.message()
        });
        log::trace!(
            "mouse-bite readiness: source={} candidates={} point_buckets={} neighbor_hits={} minimum_diameter={minimum_diameter_text:.6} maximum_diameter={maximum_diameter_text:.6} minimum_spacing={minimum_spacing_text:.6} maximum_spacing={maximum_spacing_text:.6} violations={}",
            board.source,
            candidates.len(),
            index.bucket_count(),
            neighbor_hits,
            violations.len()
        );
        Ok(())
    })
}

/// A possible drill stays indexed until it can be excluded geometrically.
struct Candidate<'a> {
    /// Original board or sidecar record, including its native center.
    drill: &'a DrillFeature,
    /// False when diameter eligibility already produced an uncertainty.
    eligible: bool,
}

/// Evidence available for one eligible drill after inspecting nearby records.
enum Neighbors {
    /// A neighbor is certified and no eligible pair remains too close or unresolved.
    Valid,
    /// A drill of unknown eligibility could affect the pitch verdict.
    Possible,
    /// Every other possible record lies beyond the inclusive maximum.
    Missing,
    /// One certified violating pair is sufficient even without a unique minimum.
    TooClose {
        /// Index in the retained board and sidecar candidate list.
        right: usize,
        /// Euclidean center separation for the selected pair.
        distance: Scalar,
    },
}

/// Search the closed maximum-radius disk for another eligible center.
/// Strict shortfalls take precedence over unresolved alternatives.
/// Without a proved neighbor, require every possible record to be
/// excluded before claiming isolation. An undecided diameter already
/// has its own receipt and cannot supply a positive witness.
fn inspect_neighbors(
    left: &DrillFeature,
    candidates: &[Candidate<'_>],
    nearby: Vec<usize>,
    minimum: &Scalar,
    maximum: &Scalar,
) -> Result<Neighbors, PcbGeometryUncertainty> {
    let mut has_neighbor = false;
    let mut possible = false;
    let mut membership_uncertainty = None;
    let mut spacing_uncertainty = None;
    let mut too_close: Option<(usize, Scalar)> = None;
    for right in nearby {
        let point = &candidates[right].drill.location;
        let within = measurements::points_within_radius(&left.location, point, maximum);
        if !candidates[right].eligible {
            possible |= !matches!(within, Ok(false));
            continue;
        }
        match within {
            Ok(false) => continue,
            Err(error) => {
                // An unresolved membership cannot prevent a valid alternative
                // when this candidate is independently proved not too close.
                if !matches!(
                    measurements::points_closer_than_radius(&left.location, point, minimum),
                    Ok(false)
                ) {
                    spacing_uncertainty.get_or_insert_with(|| error.clone());
                }
                membership_uncertainty.get_or_insert(error);
                continue;
            }
            Ok(true) => {
                has_neighbor = true;
            }
        }
        match measurements::points_closer_than_radius(&left.location, point, minimum) {
            Ok(false) => {}
            Err(error) => {
                spacing_uncertainty.get_or_insert(error);
            }
            Ok(true) => {
                let distance = measurements::point_distance(&left.location, point)?;
                // This ordering selects an optional marker pair. A previously
                // certified too-close pair already proves the finding; an
                // unresolved preference cannot erase that proof. The outer
                // operation still rejects shared-budget exhaustion.
                if too_close.as_ref().is_none_or(|(_, best)| {
                    matches!(
                        crate::scalar::try_compare(&distance, best),
                        Ok(std::cmp::Ordering::Less)
                    )
                }) {
                    too_close = Some((right, distance));
                }
            }
        }
    }
    if let Some((right, distance)) = too_close {
        return Ok(Neighbors::TooClose { right, distance });
    }
    if let Some(error) = if has_neighbor {
        spacing_uncertainty
    } else {
        membership_uncertainty
    } {
        return Err(error);
    }
    Ok(if possible {
        Neighbors::Possible
    } else if has_neighbor {
        Neighbors::Valid
    } else {
        Neighbors::Missing
    })
}
