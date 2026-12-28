//! Directed paste spacing and unordered pairs of mask openings.
//!
//! Source indices include repeated authored profiles. Missing finite
//! enclosures retain candidates. Only native offsets and regularized
//! intersections can establish a conflict. Shared work denial rejects
//! the batch. A failed pair or aperture leaves independent results intact.

use crate::checks::{
    geometry_result_for_check, intersection_for_check, offset_for_check, record_result,
    review_layers, spatial::NativeRegionSpatialIndex,
};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::{PcbRegion, Scalar};

/// Source profiles and their successful signed round offsets for one rule.
struct Spacing<'a> {
    /// Rule identifier used on both findings and failures.
    check: &'a str,
    /// Process layer label.
    name: &'a str,
    /// Signed offset of each aperture, half the pair spacing.
    expansion: Scalar,
    /// Native sources in report order.
    parts: Vec<NativeProfile<'a>>,
    /// Outward profile enclosures for candidate queries.
    index: NativeRegionSpatialIndex,
    /// Successful expansions only, indexed like the sources.
    expanded: Vec<std::cell::OnceCell<PcbRegion>>,
}

impl<'a> Spacing<'a> {
    /// Validate all sources even for a layer too small to form a pair.
    fn new(
        check: &'a str,
        name: &'a str,
        layer: &'a PcbRegion,
        spacing: &Scalar,
        expansion: Scalar,
    ) -> Result<Self, crate::PcbGeometryUncertainty> {
        let parts = layer.native_profiles()?;
        let index = NativeRegionSpatialIndex::from_profiles(&parts, name, spacing)?;
        let expanded = (0..parts.len())
            .map(|_| std::cell::OnceCell::new())
            .collect();
        Ok(Self {
            check,
            name,
            expansion,
            parts,
            index,
            expanded,
        })
    }

    /// Offset a participant on demand. Failures are recorded by the caller.
    fn offset(&self, i: usize) -> Result<&PcbRegion, Box<Violation>> {
        let cached = &self.expanded[i];
        if cached.get().is_none() {
            let region = offset_for_check(
                &self.parts[i].region(self.name),
                self.expansion.clone(),
                self.check,
                vec![self.name.into()],
            )?;
            let _ = cached.set(region);
        }
        Ok(cached
            .get()
            .expect("successful expansion initialized the cell"))
    }

    /// Omit only pairs with a certified axis gap, including coordinates
    /// too large for the finite grid. Keep indeterminate bounds eligible.
    fn possible(&self, i: usize, j: usize, spacing: &Scalar) -> bool {
        let bounds = |k: usize| self.parts[k].bounds(self.name).ok().flatten();
        match (bounds(i), bounds(j)) {
            (Some(a), Some(b)) => super::bounds_within_clearance(&a, &b, spacing),
            _ => true,
        }
    }

    /// Intersect the two cached offsets for an unordered mask pair.
    fn pair(&self, i: usize, j: usize) -> Result<PcbRegion, Box<Violation>> {
        intersection_for_check(
            self.offset(i)?,
            self.offset(j)?,
            self.check,
            vec![self.name.into()],
        )
    }

    /// Compare one paste aperture with the union of all other apertures.
    /// A singleton neighbor can reuse its offset. For erosion, a disk
    /// surviving in the source lies wholly inside it, so only neighbors
    /// meeting that source can contribute. Join them before erosion.
    fn paste(
        &self,
        i: usize,
        mut nearby: Vec<usize>,
        spacing: &Scalar,
        findings: &mut Vec<Violation>,
    ) -> Option<PcbRegion> {
        nearby.retain(|&j| self.possible(i, j, spacing));
        if nearby.is_empty() {
            return None;
        }
        if let [j] = nearby.as_slice() {
            return record_result(findings, self.pair(i, *j));
        }
        let regions = nearby.into_iter().map(|j| self.parts[j].region(self.name));
        let union = geometry_result_for_check(
            super::joined_profiles(regions, self.name),
            self.check,
            &[self.name],
            findings,
        )?;
        let aperture = record_result(findings, self.offset(i))?;
        let rest = record_result(
            findings,
            offset_for_check(
                &union,
                self.expansion.clone(),
                self.check,
                vec![self.name.into()],
            ),
        )?;
        record_result(
            findings,
            intersection_for_check(aperture, &rest, self.check, vec![self.name.into()]),
        )
    }

    /// Group reportable material of one directed comparison or mask pair.
    fn report(
        &self,
        i: usize,
        overlap: &PcbRegion,
        min_area: &Scalar,
        severity: Severity,
        message: &str,
        findings: &mut Vec<Violation>,
    ) -> Result<(), crate::PcbGeometryUncertainty> {
        let mut shapes = Vec::new();
        super::append_material_shapes(
            overlap,
            self.name,
            min_area,
            self.check,
            &[self.name],
            findings,
            &mut shapes,
        )?;
        if !shapes.is_empty() {
            findings.push(Violation::new(
                self.check,
                severity,
                vec![self.name.into()],
                Some(i),
                shapes,
                Vec::new(),
                Some(message.into()),
            ));
        }
        Ok(())
    }
}

/// Warn once per paste aperture that conflicts with the other apertures.
///
/// Offset the aperture and the union of its neighbors by half the signed
/// spacing, with round corners. Negative spacing erodes each operand.
/// Only intersection components above `min_area` qualify. A close pair
/// can yield two warnings. Pure tangency leaves no material. A failed
/// query affects the current comparison. Shared denial blocks all.
pub fn paste_aperture_spacing(
    paste_name: &str,
    paste: &PcbRegion,
    min_spacing: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Identify conflicts between one paste aperture and its neighbors, including
    /// failed offset or intersection queries.
    const CHECK: &str = "paste-aperture-spacing";
    review_layers(CHECK, &[paste_name], |findings| {
        let review = Spacing::new(
            CHECK,
            paste_name,
            paste,
            min_spacing,
            crate::scalar::half(min_spacing),
        )?;
        let message = format!("paste apertures are closer than minimum spacing {min_spacing}");
        for neighborhood in review.index.neighborhoods(min_spacing) {
            let (i, nearby) = neighborhood?;
            let Some(overlap) = review.paste(i, nearby, min_spacing, findings) else {
                continue;
            };
            review.report(i, &overlap, min_area, Severity::Warning, &message, findings)?;
        }
        log::trace!(
            "{CHECK}: layer={paste_name} profiles={} buckets={} findings={}",
            review.parts.len(),
            review.index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Report one mask finding per unordered pair. Keepout applies the
/// entire configured amount on each side and raises an error.
fn mask_pairs(
    name: &str,
    layer: &PcbRegion,
    limit: &Scalar,
    min_area: &Scalar,
    keepout: bool,
) -> Vec<Violation> {
    let (check, severity, spacing, expansion, message) = if keepout {
        (
            "mask-island-keepout",
            Severity::Error,
            limit * Scalar::from(2),
            limit.clone(),
            format!("island keepout intersects neighboring mask geometry after {limit} offset"),
        )
    } else {
        (
            "solder-mask-opening-spacing",
            Severity::Warning,
            limit.clone(),
            crate::scalar::half(limit),
            format!("solder mask openings are closer than minimum bridge width {limit}"),
        )
    };
    review_layers(check, &[name], |findings| {
        let review = Spacing::new(check, name, layer, &spacing, expansion)?;
        for neighborhood in review.index.neighborhoods(&spacing) {
            let (i, nearby) = neighborhood?;
            for j in nearby {
                if j <= i || !review.possible(i, j, &spacing) {
                    continue;
                }
                let Some(overlap) = record_result(findings, review.pair(i, j)) else {
                    continue;
                };
                review.report(i, &overlap, min_area, severity, &message, findings)?;
            }
        }
        log::trace!(
            "{check}: layer={name} profiles={} buckets={} findings={}",
            review.parts.len(),
            review.index.bucket_count(),
            findings.len()
        );
        Ok(())
    })
}

/// Warn once per pair of mask openings whose round offsets by half
/// `min_spacing` overlap in a component above `min_area`. The finding
/// identifies the earlier opening. Negative spacing erodes both openings.
/// Tangency alone is clear. Failed pairs produce uncertainty alongside
/// independent results unless shared work is denied.
pub fn solder_mask_opening_spacing(
    mask_name: &str,
    mask: &PcbRegion,
    min_spacing: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    mask_pairs(mask_name, mask, min_spacing, min_area, false)
}

/// Report an error for each mask pair whose round offsets overlap in
/// a component above `min_area`. Apply the full signed `keepout` to both
/// profiles, eroding for negative values. Report the earlier index.
/// A failed pair leaves independent findings intact unless shared work
/// is denied.
pub fn mask_island_keepout(
    layer_name: &str,
    region: &PcbRegion,
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    mask_pairs(layer_name, region, keepout, min_area, true)
}
