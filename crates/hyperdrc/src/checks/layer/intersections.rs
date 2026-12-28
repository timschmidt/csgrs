//! Native intersections of paired process layers.
//!
//! Intersect each regularized subject component with the union of
//! relevant blockers. Removing material cannot connect distinct subject
//! components. Measure each result component before requesting a finite
//! report. Local failures accompany independent findings. Invalid input,
//! incomplete enumeration and shared work denial block the whole review.

use super::LayerPair;
use crate::checks::{
    difference_for_check, intersection_for_check, offset_for_check, record_result,
    required_geometry_for_check, review_layers, spatial::NativeRegionSpatialIndex,
};
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation};
use crate::{PcbRegion, Scalar};

/// Which part of the paired layer can produce a finding.
enum Blocker<'a> {
    /// Unchanged process material.
    Material,
    /// Signed round offset of the entire local union.
    Offset(
        /// Grow by a positive distance or erode by the magnitude of a negative one.
        &'a Scalar,
    ),
    /// Outward offset with all original openings removed.
    OuterBand(
        /// Radial width outside the openings. A nonpositive width leaves no band.
        &'a Scalar,
    ),
}

impl LayerPair<'_> {
    /// Build one blocker for this subject. Select before offsetting so
    /// internal seams disappear and the band excludes every opening.
    fn blocked(
        &self,
        subject: &PcbRegion,
        nearby: impl Iterator<Item = PcbRegion>,
        mode: &Blocker<'_>,
    ) -> Result<PcbRegion, Box<Violation>> {
        let local = required_geometry_for_check(
            super::joined_profiles(nearby, self.layers[1]),
            self.check,
            self.names(),
        )?;
        let blocker = match mode {
            Blocker::Material => local,
            Blocker::Offset(distance) => {
                offset_for_check(&local, (*distance).clone(), self.check, self.names())?
            }
            Blocker::OuterBand(distance) => {
                let expanded =
                    offset_for_check(&local, (*distance).clone(), self.check, self.names())?;
                difference_for_check(&expanded, &local, self.check, self.names())?
            }
        };
        intersection_for_check(subject, &blocker, self.check, self.names())
    }

    /// A disk centered on the subject can meet a blocker anywhere
    /// within the absolute offset distance, including for erosion.
    /// Outside that neighborhood no profile can affect membership.
    /// Unknown boxes remain candidates. A nonpositive outer band is
    /// empty after both sources have been validated.
    fn intersections(
        self,
        subject: &PcbRegion,
        cover: &PcbRegion,
        mode: Blocker<'_>,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let layers = self.layers;
        review_layers(self.check, &layers, |findings| {
            let subjects = subject.exact_component_regions()?;
            let blockers = cover.native_profiles()?;
            let zero = Scalar::zero();
            let radius = match mode {
                Blocker::Material => zero,
                Blocker::Offset(d) if crate::scalar::try_compare(d, &zero)?.is_lt() => -d.clone(),
                Blocker::OuterBand(d) if !crate::scalar::try_compare(d, &zero)?.is_gt() => {
                    return Ok(());
                }
                Blocker::Offset(d) | Blocker::OuterBand(d) => d.clone(),
            };
            let index = NativeRegionSpatialIndex::from_profiles(&blockers, layers[1], &radius)?;
            let mut shapes = Vec::new();
            let mut count = 0;
            for part in subjects {
                let current = NativeProfile::Component(part).region(layers[0]);
                let candidates = index.candidates_near_by_axis(&current, &radius)?;
                if candidates.is_empty() {
                    continue;
                }
                count += candidates.len();
                let nearby = candidates
                    .into_iter()
                    .map(|i| blockers[i].region(layers[1]));
                let Some(overlap) = record_result(findings, self.blocked(&current, nearby, &mode))
                else {
                    continue;
                };
                super::append_material_shapes(
                    &overlap,
                    layers[0],
                    min_area,
                    self.check,
                    &layers,
                    findings,
                    &mut shapes,
                )?;
            }
            log::trace!(
                "{}: components={} blockers={} buckets={} candidates={count}",
                self.check,
                subjects.len(),
                blockers.len(),
                index.bucket_count()
            );
            self.report(shapes, findings);
            Ok(())
        })
    }
}

/// Warn where covered copper meets the outer band of the mask openings.
///
/// Expand the union of openings by `clearance` with round corners, then
/// remove all original openings. Nonpositive clearance gives no band.
/// Group intersections strictly above `min_area` per material component.
/// A failed component leaves independent findings intact unless shared
/// work is denied.
pub fn solder_mask_overlap_clearance(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "solder-mask-overlap-clearance",
        severity: Severity::Warning,
        layers: [copper_name, mask_name],
        message: format!("covered copper is within mask opening clearance {clearance}"),
    }
    .intersections(copper, mask, Blocker::OuterBand(clearance), min_area)
}

/// Warn where copper intersects the supplied mask openings.
///
/// Count repeated copper once. Group common material components of
/// native area strictly above `min_area`. Boundary contact is clear.
/// Local failures preserve independent findings. Shared denial blocks all.
pub fn exposed_copper(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask_openings: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "exposed-copper",
        severity: Severity::Warning,
        layers: [copper_name, mask_name],
        message: "copper intersects solder mask openings".into(),
    }
    .intersections(copper, mask_openings, Blocker::Material, min_area)
}

/// Warn where legend material overlaps the supplied blocker layer.
///
/// The caller selects the blockers, which may include panel features.
/// Group regularized overlap components strictly above `min_area`.
/// Pure contact is clear. Failed measurements or reports remain explicit
/// beside independent findings unless shared work is denied.
pub fn silkscreen_overlap(
    silk_name: &str,
    silk: &PcbRegion,
    blocker_name: &str,
    blocker: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "silkscreen-overlap",
        severity: Severity::Warning,
        layers: [silk_name, blocker_name],
        message: "silkscreen overlaps copper or exposed-pad geometry".into(),
    }
    .intersections(silk, blocker, Blocker::Material, min_area)
}

/// Warn where legend material intersects the round offset of the blockers.
///
/// Positive `clearance` grows the blocker union and negative clearance
/// erodes it. Zero uses the original blockers. Group overlap components
/// with native area strictly above `min_area`. A failed local operation
/// preserves independent findings. Shared work denial blocks the review.
pub fn silkscreen_clearance(
    silk_name: &str,
    silk: &PcbRegion,
    blocker_name: &str,
    blocker: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "silkscreen-clearance",
        severity: Severity::Warning,
        layers: [silk_name, blocker_name],
        message: format!("silkscreen is within clearance {clearance} of blocker geometry"),
    }
    .intersections(silk, blocker, Blocker::Offset(clearance), min_area)
}
