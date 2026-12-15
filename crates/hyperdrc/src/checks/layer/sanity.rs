//! Layer report validation and native feature gates.
//!
//! Whole-layer ring checks inspect the finite artwork supplied for review.
//! Feature checks select individual profiles by native measurements before
//! asking for any display geometry. All run under STRICT. A failed shared
//! work budget blocks publication even after a successful cached query.

use super::contours::display_contacts;
use super::short_span;
use crate::checks::{geometry_result_for_check, review_layers};
use crate::geometry::{LineString, MultiPolygon, Polygon, multipolygon_to_shapes_scalar};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::scalar::try_compare;
use crate::{PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

/// Shared identifier used for general, feature and duplicate findings.
pub(super) const SANITY: &str = "layer-sanity";

/// Inspect the displayed rings and compare the regularized native area
/// in square millimeters against an optional inclusive maximum.
///
/// This inspection needs a finite report. Nonfinite input and crossings
/// within a report ring are errors. So are retraces and nonadjacent
/// touches. A failed display ring query leaves other diagnostics visible.
/// The display screen does not establish
/// the simplicity of the original curves. Empty material and a missing
/// display rectangle are separate warnings. An area above the maximum
/// reports the source profiles, which may overlap or repeat.
///
/// A failed construction or report blocks this inspection. Failed area
/// queries leave independent contour diagnostics visible and cannot
/// establish emptiness. A shared budget failure replaces the entire batch.
pub fn layer_sanity(
    layer_name: &str,
    region: &PcbRegion,
    max_layer_area: Option<&Scalar>,
) -> Vec<Violation> {
    let layers = [layer_name];
    review_layers(SANITY, &layers, |findings| {
        let report = region.try_to_multipolygon()?;
        let diagnostic = |severity, message: &str, locations, shapes| {
            Violation::new(
                SANITY,
                severity,
                vec![layer_name.to_owned()],
                None,
                shapes,
                locations,
                Some(message.to_owned()),
            )
        };
        if region.had_non_finite_input() || multipolygon_has_non_finite_coordinates(&report) {
            findings.push(diagnostic(
                Severity::Error,
                "layer contains non-finite coordinates that cannot be validated geometrically",
                Vec::new(),
                Vec::new(),
            ));
        }
        let intersections = display_contacts(&report, layer_name, findings);
        if !intersections.is_empty() {
            findings.push(diagnostic(
                Severity::Error,
                "layer contains self-intersecting contours",
                intersections,
                Vec::new(),
            ));
        }
        if let Some(area) = geometry_result_for_check(region.try_area(), SANITY, &layers, findings)
        {
            if geometry_result_for_check(
                try_compare(&area, &Scalar::zero()),
                SANITY,
                &layers,
                findings,
            )
            .is_some_and(|order| order.is_le())
            {
                findings.push(diagnostic(
                    Severity::Warning,
                    "layer parsed to empty polygon geometry",
                    Vec::new(),
                    Vec::new(),
                ));
            }
            if let Some(maximum) = max_layer_area
                && geometry_result_for_check(try_compare(&area, maximum), SANITY, &layers, findings)
                    .is_some_and(|order| order.is_gt())
                && let Some(shapes) = geometry_result_for_check(
                    multipolygon_to_shapes_scalar(&report, &Scalar::zero()),
                    SANITY,
                    &layers,
                    findings,
                )
            {
                findings.push(diagnostic(
                    Severity::Warning,
                    &format!(
                        "layer area {:#.9} exceeds maximum expected area {:#.9}",
                        area.diagnostic_decimal(-256),
                        maximum.diagnostic_decimal(-256)
                    ),
                    Vec::new(),
                    shapes,
                ));
            }
        }
        if report.bounding_rect().is_none() {
            findings.push(diagnostic(
                Severity::Warning,
                "layer has no finite bounding rectangle",
                Vec::new(),
                Vec::new(),
            ));
        }
        Ok(())
    })
}

/// Group positive-area profiles at or below `min_area` in square
/// millimeters. A nonpositive limit disables this review after source
/// validation. Repeated flashes remain separate. Generated components
/// retain their holes. This screening rule makes no fabrication claim.
///
/// Only qualifying profiles require finite report shapes. Keep up to
/// eight available box centers in source order. A local measurement or
/// report failure accompanies other findings as geometry uncertainty
/// with the original zero-based profile position.
pub fn tiny_layer_feature_readiness(
    layer_name: &str,
    region: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    feature_review(
        layer_name,
        region,
        min_area,
        |profile| {
            let area = profile.area(layer_name)?;
            Ok(try_compare(&area, &Scalar::zero())?.is_gt()
                && try_compare(&area, min_area)?.is_le())
        },
        || {
            format!(
                "layer contains polygon islands at or below reportable feature area {min_area:#.9}; review for tiny aperture flashes, fractured slivers, or stale artifacts",
                min_area = min_area.diagnostic_decimal(-256)
            )
        },
    )
}

/// Group profiles above `min_area` whose shorter native axis extent
/// is positive and strictly below `min_width` in millimeters. A
/// nonpositive width disables the review after source validation.
/// The bounding box can miss a narrow diagonal or a local neck.
///
/// As in [`tiny_layer_feature_readiness`], shape area in the report
/// measures display rings. Native integrals decide eligibility and
/// local failures do not suppress independent findings.
pub fn skinny_layer_feature_readiness(
    layer_name: &str,
    region: &PcbRegion,
    min_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    feature_review(
        layer_name,
        region,
        min_width,
        |profile| {
            if !try_compare(&profile.area(layer_name)?, min_area)?.is_gt() {
                return Ok(false);
            }
            let Some(bounds) = profile.bounds(layer_name)? else {
                return Ok(false);
            };
            let span = short_span(bounds)?;
            Ok(try_compare(&span, &Scalar::zero())?.is_gt()
                && try_compare(&span, min_width)?.is_lt())
        },
        || {
            format!(
                "layer contains polygon islands whose minimum bounding dimension is below feature width {min_width:#.6}; review for hairline fragments, slivers, or overdrawn route artifacts",
                min_width = min_width.diagnostic_decimal(-256),
            )
        },
    )
}

/// Apply a feature predicate before requesting each display ring. Both
/// selectors require positive material. Borrow retained rings and reuse
/// the native decision. Each selected profile must pass the same finite
/// shape check as a full report.
fn feature_review(
    name: &str,
    region: &PcbRegion,
    limit: &Scalar,
    selected: impl Fn(NativeProfile<'_>) -> Result<bool, PcbGeometryUncertainty>,
    message: impl FnOnce() -> String,
) -> Vec<Violation> {
    let layers = [name];
    review_layers(SANITY, &layers, |findings| {
        if try_compare(limit, &Scalar::zero())?.is_le() {
            return region.ensure_exact_geometry(SANITY);
        }
        let mut shapes = Vec::new();
        let mut locations = Vec::new();
        let profiles = region.native_profiles()?;
        for (index, &profile) in profiles.iter().enumerate() {
            let subjects = || vec![subject("profile", index)];
            if source_result(selected(profile), &layers, subjects, findings) != Some(true) {
                continue;
            }
            let generated;
            let polygons = match profile {
                NativeProfile::Retained(polygon) => std::slice::from_ref(polygon),
                NativeProfile::Component(_) => {
                    let Some(report) =
                        source_result(profile.report(name), &layers, subjects, findings)
                    else {
                        continue;
                    };
                    generated = report;
                    generated.0.as_slice()
                }
            };
            for polygon in polygons {
                if let Some(shape) = source_result(
                    crate::geometry::finite_shape(polygon),
                    &layers,
                    subjects,
                    findings,
                ) {
                    if locations.len() < 8
                        && let Some(point) = polygon_report_marker(polygon)
                    {
                        locations.push(point);
                    }
                    shapes.push(shape);
                }
            }
        }
        log::trace!(
            "layer feature readiness: layer={name} profiles={} shapes={}",
            profiles.len(),
            shapes.len()
        );
        if !shapes.is_empty() {
            findings.push(Violation::new(
                SANITY,
                Severity::Warning,
                vec![name.to_owned()],
                None,
                shapes,
                locations,
                Some(message()),
            ));
        }
        Ok(())
    })
}

/// Identify a layer or a zero-based position when no textual span is available.
pub(super) fn subject(kind: &str, id: impl ToString) -> crate::FindingSubject {
    crate::FindingSubject {
        kind: kind.to_owned(),
        id: id.to_string(),
        source: None,
    }
}

/// Attribute a local refusal to the source that failed. The surrounding
/// review keeps the complete layer list, so the subject distinguishes
/// otherwise identical failures without changing the requested scope.
pub(super) fn source_result<T>(
    result: Result<T, PcbGeometryUncertainty>,
    layers: &[&str],
    subjects: impl FnOnce() -> Vec<crate::FindingSubject>,
    findings: &mut Vec<Violation>,
) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(error) => {
            let finding = crate::checks::geometry_uncertainty_violation(
                SANITY,
                layers.iter().map(|s| (*s).to_owned()).collect(),
                error,
            );
            findings.push(finding.with_subjects(subjects()));
            None
        }
    }
}

/// Optional finite box midpoint for a validated report profile. Halving
/// first avoids overflow when both extrema are large and of the same sign.
/// The fallback ring box has no authority over geometric decisions.
fn polygon_report_marker(polygon: &Polygon<f64>) -> Option<[f64; 2]> {
    polygon
        .bounding_rect()
        .map(|bounds| {
            [
                bounds.min().x / 2.0 + bounds.max().x / 2.0,
                bounds.min().y / 2.0 + bounds.max().y / 2.0,
            ]
        })
        .filter(|point| point.iter().all(|v| v.is_finite()))
}

/// Preserve the original display anchor for duplicate warnings. A
/// failed optional projection omits only the marker. The enclosing
/// STRICT review still checks shared budget exhaustion.
pub(super) fn profile_marker(profile: NativeProfile<'_>, name: &str) -> Option<[f64; 2]> {
    match profile {
        NativeProfile::Retained(polygon) => polygon_report_marker(polygon),
        NativeProfile::Component(_) => profile
            .report(name)
            .ok()?
            .0
            .iter()
            .find_map(polygon_report_marker),
    }
}

/// Inspect every displayed exterior and hole for invalid coordinates.
fn multipolygon_has_non_finite_coordinates(multipolygon: &MultiPolygon<f64>) -> bool {
    for polygon in &multipolygon.0 {
        if !ring_has_finite_coordinates(polygon.exterior()) {
            return true;
        }

        for hole in polygon.interiors() {
            if !ring_has_finite_coordinates(hole) {
                return true;
            }
        }
    }

    false
}

/// Require finite values on both axes at every supplied vertex.
fn ring_has_finite_coordinates(ring: &LineString<f64>) -> bool {
    ring.0
        .iter()
        .all(|coord| coord.x.is_finite() && coord.y.is_finite())
}
