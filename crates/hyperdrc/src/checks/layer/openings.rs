//! Opening dimensions and relief on retained process and copper profiles.
//!
//! Iterate authored profiles, including repeats, in source order. Generated
//! geometry supplies native material components. Only a finding requires a
//! finite report. A local measurement failure leaves independent findings
//! intact. An invalid source, failed enumeration or shared work denial
//! blocks the review.

use crate::checks::{
    combine_regions, difference_for_check, geometry_result_for_check, intersection_for_check,
    offset_for_check, record_result, review_layers, spatial::NativeRegionSpatialIndex,
};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::scalar::{try_compare, try_divide};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Return the short axis span only for profiles above the area threshold.
/// A missing box means no material. Unavailable required measurements fail.
fn dimension(
    profile: NativeProfile<'_>,
    name: &str,
    min_area: &Scalar,
) -> Result<Option<Scalar>, PcbGeometryUncertainty> {
    if try_compare(&profile.area(name)?, min_area)?.is_le() {
        return Ok(None);
    }
    profile.bounds(name)?.map(super::short_span).transpose()
}

/// Report each undersized profile once at its original index.
fn minimum(
    check: &str,
    kind: &str,
    name: &str,
    region: &PcbRegion,
    limit: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_layers(check, &[name], |findings| {
        for (i, part) in region.native_profiles()?.into_iter().enumerate() {
            let query = || {
                let Some(span) = dimension(part, name, min_area)? else {
                    return Ok(None);
                };
                if try_compare(&span, limit)?.is_ge() {
                    return Ok(None);
                }
                let shapes = multipolygon_to_shapes_scalar(&part.report(name)?, min_area)?;
                Ok(Some(Violation::new(
                    check,
                    Severity::Warning,
                    vec![name.into()],
                    Some(i),
                    shapes,
                    Vec::new(),
                    Some(format!(
                        "{kind} minimum dimension {span:#.6} is below {limit:#.6}",
                        span = span.diagnostic_decimal(-256),
                        limit = limit.diagnostic_decimal(-256)
                    )),
                )))
            };
            if let Some(Some(hit)) = geometry_result_for_check(query(), check, &[name], findings) {
                findings.push(hit);
            }
        }
        Ok(())
    })
}

/// Warn when the shorter axis-aligned span of a paste aperture is
/// strictly below `min_width`. Only native area above `min_area` qualifies.
/// This box can overstate a local or rotated width. A refused measurement
/// or report affects that profile. Shared exhaustion blocks the review.
pub fn minimum_paste_aperture(
    paste_name: &str,
    paste: &PcbRegion,
    min_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    minimum(
        "minimum-paste-aperture",
        "paste aperture",
        paste_name,
        paste,
        min_width,
        min_area,
    )
}

/// Warn when a mask opening above `min_area` has a shorter axis-aligned
/// span strictly below `min_opening`. The box includes the exterior and
/// ignores internal necks. Failed measurements and required reports yield
/// uncertainty without suppressing other openings. Shared denial blocks all.
pub fn minimum_mask_opening(
    mask_name: &str,
    mask: &PcbRegion,
    min_opening: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    minimum(
        "minimum-mask-opening",
        "solder mask opening",
        mask_name,
        mask,
        min_opening,
        min_area,
    )
}

/// One registration rule on a copper profile and a paired process layer.
enum PadRule<'a> {
    /// Inclusive ratio range for the full union of qualifying openings.
    Ratio {
        /// Lower bound on opening area divided by copper area.
        low: &'a Scalar,
        /// Upper bound, which may exceed one for deliberately oversize openings.
        high: &'a Scalar,
        /// Distinguish paste and mask labels and public layer order.
        paste: bool,
    },
    /// Require the mask to include a round dilation of each copper pad.
    Relief(
        /// Minimum positive radial allowance.
        &'a Scalar,
    ),
}

/// Subtract the union of nearby mask openings from the required
/// registration allowance. Preserve the entire pad offset when none meet it.
fn missing_relief(
    island: &PcbRegion,
    nearby: impl ExactSizeIterator<Item = PcbRegion>,
    distance: &Scalar,
    check: &str,
    layers: [&str; 2],
) -> Result<PcbRegion, Box<Violation>> {
    let labels = || layers.map(str::to_owned).into();
    let required = offset_for_check(island, distance.clone(), check, labels())?;
    if nearby.len() == 0 {
        return Ok(required);
    }
    let mask = crate::checks::required_geometry_for_check(
        super::joined_profiles(nearby, layers[1]),
        check,
        labels(),
    )?;
    difference_for_check(&required, &mask, check, labels())
}

/// Measure the full openings selected by a pad. Clipping is only an
/// eligibility test. Stop at a failed intersection because the numerator
/// would otherwise represent a different set of apertures.
fn opening_area(
    island: &PcbRegion,
    nearby: impl Iterator<Item = PcbRegion>,
    minimum: &Scalar,
    check: &str,
    layers: [&str; 2],
    findings: &mut Vec<Violation>,
) -> Option<Scalar> {
    let mut selected = Vec::new();
    for aperture in nearby {
        let overlap = record_result(
            findings,
            intersection_for_check(island, &aperture, check, layers.map(str::to_owned).into()),
        )?;
        if geometry_result_for_check(
            crate::checks::overlap_above(&overlap, minimum),
            check,
            &layers,
            findings,
        )? {
            selected.push(aperture);
        }
    }
    geometry_result_for_check(
        combine_regions(selected).and_then(|union| union.try_area()),
        check,
        &layers,
        findings,
    )
}

/// Return a diagnostic only outside the inclusive ratio range. Format
/// values only after the necessary comparisons have succeeded.
fn ratio_message(
    openings: &Scalar,
    pad: &Scalar,
    low: &Scalar,
    high: &Scalar,
    paste: bool,
) -> Result<Option<String>, PcbGeometryUncertainty> {
    let ratio = try_divide(openings, pad)?;
    if try_compare(&ratio, low)?.is_ge() && try_compare(&ratio, high)?.is_le() {
        return Ok(None);
    }
    let ratio = ratio.diagnostic_decimal(-256);
    let low = low.diagnostic_decimal(-256);
    let high = high.diagnostic_decimal(-256);
    Ok(Some(if paste {
        format!(
            "paste-to-copper area ratio {ratio:#.3} is outside configured range {low:#.3}..{high:#.3}"
        )
    } else {
        format!(
            "solder-mask opening-to-copper area ratio {ratio:#.3} is outside configured range {low:#.3}..{high:#.3}; review NSMD/SMD pad definition and BGA mask opening growth"
        )
    }))
}

impl PadRule<'_> {
    /// Validate both layers and select nearby openings in source order.
    /// Each ratio requires every qualifying intersection on that pad.
    /// Each relief report measures the missing material after subtraction.
    fn review(
        &self,
        (copper_name, copper): (&str, &PcbRegion),
        (name, openings): (&str, &PcbRegion),
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let zero = Scalar::zero();
        let (check, layers, radius) = match self {
            Self::Ratio { paste: true, .. } => ("paste-aperture-ratio", [name, copper_name], &zero),
            Self::Ratio { paste: false, .. } => (
                "solder-mask-opening-ratio-readiness",
                [copper_name, name],
                &zero,
            ),
            Self::Relief(distance) => (
                "solder-mask-annular-ring-readiness",
                [copper_name, name],
                *distance,
            ),
        };
        let labels = || layers.map(str::to_owned).into();
        review_layers(check, &layers, |findings| {
            if matches!(self, Self::Relief(_)) && try_compare(radius, &zero)?.is_le() {
                return Ok(());
            }
            let parts = openings.native_profiles()?;
            let index = NativeRegionSpatialIndex::from_profiles(&parts, name, radius)?;
            let pads = copper.native_profiles()?;
            let mut scheduled = 0usize;
            for (i, pad) in pads.into_iter().enumerate() {
                let eligible = pad
                    .area(copper_name)
                    .and_then(|area| Ok(try_compare(&area, min_area)?.is_gt().then_some(area)));
                let Some(Some(area)) =
                    geometry_result_for_check(eligible, check, &layers, findings)
                else {
                    continue;
                };
                let island = pad.region(copper_name);
                // A negative cutoff can admit a retained zero-radius circle.
                // It has no material to measure, expand or use as a divisor.
                if !matches!(
                    geometry_result_for_check(island.try_is_empty(), check, &layers, findings),
                    Some(false)
                ) {
                    continue;
                }
                let candidates = index.candidates_near_by_axis(&island, radius)?;
                scheduled += candidates.len();
                let nearby = candidates.into_iter().map(|j| parts[j].region(name));
                let (shapes, message) = match self {
                    Self::Ratio { low, high, paste } => {
                        let Some(opening) =
                            opening_area(&island, nearby, min_area, check, layers, findings)
                        else {
                            continue;
                        };
                        let Some(Some(message)) = geometry_result_for_check(
                            ratio_message(&opening, &area, low, high, *paste),
                            check,
                            &layers,
                            findings,
                        ) else {
                            continue;
                        };
                        let report = pad
                            .report(copper_name)
                            .and_then(|view| multipolygon_to_shapes_scalar(&view, min_area));
                        let Some(shapes) =
                            geometry_result_for_check(report, check, &layers, findings)
                        else {
                            continue;
                        };
                        (shapes, message)
                    }
                    Self::Relief(distance) => {
                        let Some(missing) = record_result(
                            findings,
                            missing_relief(&island, nearby, distance, check, layers),
                        ) else {
                            continue;
                        };
                        let mut shapes = Vec::new();
                        super::append_material_shapes(
                            &missing,
                            copper_name,
                            min_area,
                            check,
                            &layers,
                            findings,
                            &mut shapes,
                        )?;
                        if shapes.is_empty() {
                            continue;
                        }
                        (
                            shapes,
                            format!(
                                "solder mask opening does not cover copper expanded by minimum mask annular ring {radius:.6}; review mask registration and opening growth"
                            ),
                        )
                    }
                };
                findings.push(Violation::new(
                    check,
                    Severity::Warning,
                    labels(),
                    Some(i),
                    shapes,
                    Vec::new(),
                    Some(message),
                ));
            }
            log::trace!(
                "{check}: copper={copper_name} process={name} openings={} buckets={} candidates={scheduled} findings={}",
                parts.len(),
                index.bucket_count(),
                findings.len()
            );
            Ok(())
        })
    }
}

/// Warn on a nonempty copper profile whose paste ratio falls outside the inclusive
/// `min_ratio` to `max_ratio` range. Require copper and each nonempty
/// intersection to exceed `min_area`. Divide the union area of the full
/// qualifying apertures by copper area, so overhang counts and duplicates
/// count once. Required failures affect that profile. Shared denial blocks all.
pub fn paste_aperture_ratio(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper: &PcbRegion,
    min_ratio: &Scalar,
    max_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PadRule::Ratio {
        low: min_ratio,
        high: max_ratio,
        paste: true,
    }
    .review((copper_name, copper), (paste_name, paste), min_area)
}

/// Review mask definition by comparing opening area with copper area.
///
/// For each nonempty copper profile above `min_area`, select openings with a nonempty
/// intersection above that same threshold. Divide their full union area,
/// including growth beyond the pad, by the copper area. Warn outside the
/// inclusive ratio limits. The ratio cannot determine the intended pad
/// definition. A failed decision or report yields uncertainty on that pad.
/// Shared work denial rejects the review.
pub fn solder_mask_opening_ratio_readiness(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask_openings: &PcbRegion,
    min_ratio: &Scalar,
    max_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PadRule::Ratio {
        low: min_ratio,
        high: max_ratio,
        paste: false,
    }
    .review((copper_name, copper), (mask_name, mask_openings), min_area)
}

/// Warn where mask openings fail to cover a round dilation of a copper
/// profile by `min_mask_annular_ring`. A nonpositive ring disables this
/// registration check. Both the pad and each reported missing component
/// must exceed `min_area`. A failed offset or subtraction affects that
/// pad. Shared work denial rejects the whole review.
pub fn solder_mask_annular_ring_readiness(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask_openings: &PcbRegion,
    min_mask_annular_ring: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PadRule::Relief(min_mask_annular_ring).review(
        (copper_name, copper),
        (mask_name, mask_openings),
        min_area,
    )
}

/// Subtract the round reconstruction from the original material. The
/// supplied signed radius controls the erosion then dilation. Negative
/// radii reverse that order. Stop at the first failed geometry operation.
pub(super) fn opening_loss(
    island: &PcbRegion,
    radius: &Scalar,
    check: &str,
    name: &str,
) -> Result<PcbRegion, Box<Violation>> {
    let names = || vec![name.to_owned()];
    let eroded = offset_for_check(island, -radius.clone(), check, names())?;
    let reconstructed = offset_for_check(&eroded, radius.clone(), check, names())?;
    difference_for_check(island, &reconstructed, check, names())
}

/// Warn about material lost by a round opening of the supplied mask.
///
/// Erode then dilate by half `min_width`. A negative width reverses the
/// two operations. Group residual components above `min_area`. If that
/// review is clear, also check individual profiles above the area gate for
/// positive axis spans below `min_width`. This heuristic can flag corners
/// and depends on the supplied mask polarity. A failed opening or shared
/// denial blocks review. Independent report failures remain explicit.
pub fn solder_mask_sliver(
    mask_name: &str,
    mask: &PcbRegion,
    min_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Group opening loss and the fallback profile width screen under one mask
    /// rule, including failures in either step.
    const CHECK: &str = "solder-mask-sliver";
    review_layers(CHECK, &[mask_name], |findings| {
        let names = || vec![mask_name.to_owned()];
        let radius = crate::scalar::half(min_width);
        let Some(lost) = record_result(findings, opening_loss(mask, &radius, CHECK, mask_name))
        else {
            return Ok(());
        };
        let mut shapes = Vec::new();
        super::append_material_shapes(
            &lost,
            mask_name,
            min_area,
            CHECK,
            &[mask_name],
            findings,
            &mut shapes,
        )?;
        let fallback = shapes.is_empty() && findings.is_empty();
        if fallback {
            shapes = narrow_profiles(mask, mask_name, min_width, min_area, findings)?;
        }
        if !shapes.is_empty() {
            let message = if fallback {
                format!("solder mask geometry is below configured width {min_width}")
            } else {
                format!("solder mask geometry is removed by opening with width {min_width}")
            };
            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                names(),
                None,
                shapes,
                Vec::new(),
                Some(message),
            ));
        }
        Ok(())
    })
}

/// If the opening produced no reportable remnants, also look for
/// individual profiles whose positive axis span is below the limit.
fn narrow_profiles(
    mask: &PcbRegion,
    name: &str,
    width: &Scalar,
    min_area: &Scalar,
    findings: &mut Vec<Violation>,
) -> Result<Vec<crate::report::ViolationPolygon>, PcbGeometryUncertainty> {
    let mut shapes = Vec::new();
    for part in mask.native_profiles()? {
        let query = || {
            let Some(span) = dimension(part, name, min_area)? else {
                return Ok(Vec::new());
            };
            if try_compare(&span, &Scalar::zero())?.is_le() || try_compare(&span, width)?.is_ge() {
                return Ok(Vec::new());
            }
            multipolygon_to_shapes_scalar(&part.report(name)?, min_area)
        };
        if let Some(profile) =
            geometry_result_for_check(query(), "solder-mask-sliver", &[name], findings)
        {
            shapes.extend(profile);
        }
    }
    Ok(shapes)
}
