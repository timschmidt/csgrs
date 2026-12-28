//! Material coverage of paste, mask openings, copper and board outlines.
//!
//! Subtract the cover from each regularized subject component. Distinct
//! components cannot become connected by removing material, so their
//! residual components can be measured and reported independently.
//! Native holes stay with their exterior. Coordinates enter the finite
//! report only after the strict native area test.
//!
//! Feature inputs are consumed once. Component, cover, erosion input
//! and index input vectors reject reservation failures before subtraction.
//! Grid construction, candidate lists and the grouped residual shapes
//! also reject reservation failure. Component owners, metadata, ring
//! drawings and diagnostics allocate separately. There is no memory cap
//! for the complete check.

use super::LayerPair;
use crate::checks::{
    difference_for_check, is_empty_for_check, offset_for_check, record_result, review_layers,
    spatial::NativeRegionSpatialIndex,
};
use crate::geometry::regions_to_profile;
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// A cover component and its optional successful round offset for this run.
struct Cover {
    /// Original component position for stable ties in the in-place sort.
    ordinal: usize,
    /// Native material with the source layer metadata.
    source: PcbRegion,
    /// Reuse one outward enclosure for scheduling and indexing.
    bounds: Option<crate::geometry::Rect<f64>>,
    /// Populated only when a surviving subject needs this nonzero offset.
    offset: Option<PcbRegion>,
}

/// Schedule small land patterns ahead of planes. Missing boxes use the
/// infinity key and remain candidates. Equal area keys retain source order
/// without an auxiliary sort buffer. Area never decides coverage.
fn covers_by_size<'a>(
    sources: impl IntoIterator<Item = &'a PcbRegion>,
) -> Result<Vec<Cover>, PcbGeometryUncertainty> {
    let mut covers = Vec::new();
    for source in sources {
        let parts = source.exact_component_regions()?;
        covers.try_reserve(parts.len()).map_err(|error| {
            crate::operations::reservation_failure(
                "coverage-components",
                source.metadata().as_ref().map(|m| m.name.as_str()),
                parts.len(),
                error,
            )
        })?;
        for part in parts {
            let source = PcbRegion::new_shared(part.clone(), source.metadata().clone());
            covers.push(Cover {
                ordinal: covers.len(),
                bounds: source.conservative_bounds(),
                source,
                offset: None,
            });
        }
    }
    let area = |cover: &Cover| {
        cover
            .bounds
            .map_or(f64::INFINITY, |b| b.width() * b.height())
    };
    covers.sort_unstable_by(|a, b| {
        area(a)
            .total_cmp(&area(b))
            .then_with(|| a.ordinal.cmp(&b.ordinal))
    });
    Ok(covers)
}

/// Erosion needs the union when at least two features are present.
/// Keep the singleton path on its native component owners. For a larger
/// input retain only borrowed references until aggregation completes.
fn erosion_covers<'a>(
    sources: impl IntoIterator<Item = &'a PcbRegion>,
) -> Result<Vec<Cover>, PcbGeometryUncertainty> {
    let mut sources = sources.into_iter();
    let Some(first) = sources.next() else {
        return Ok(Vec::new());
    };
    let Some(second) = sources.next() else {
        return covers_by_size([first]);
    };
    let mut inputs = Vec::new();
    for source in [first, second].into_iter().chain(sources) {
        inputs.try_reserve(1).map_err(|error| {
            crate::operations::reservation_failure("coverage-erosion-inputs", None, 1, error)
        })?;
        inputs.push(source);
    }
    let union = regions_to_profile(&inputs, None)?;
    covers_by_size([&union])
}

impl LayerPair<'_> {
    /// Stop at the first proof of complete coverage. An unresolved offset
    /// or difference blocks this subject, leaving other components eligible.
    fn subtract(
        &self,
        mut remainder: PcbRegion,
        covers: &mut [Cover],
        candidates: Vec<usize>,
        margin: Option<&Scalar>,
    ) -> Result<Option<PcbRegion>, Box<Violation>> {
        for i in candidates {
            let cover = &mut covers[i];
            let region = if let Some(distance) = margin {
                if cover.offset.is_none() {
                    cover.offset = Some(offset_for_check(
                        &cover.source,
                        distance.clone(),
                        self.check,
                        self.names(),
                    )?);
                }
                cover.offset.as_ref().expect("successful offset cached")
            } else {
                &cover.source
            };
            remainder = difference_for_check(&remainder, region, self.check, self.names())?;
            if is_empty_for_check(&remainder, self.check, self.names())? {
                return Ok(None);
            }
        }
        Ok(Some(remainder))
    }

    /// Validate all inputs before pruning. Dilation distributes over unions.
    /// For erosion, join adjacent or overlapping lands first, then shrink
    /// each material component. Its original box still encloses the result.
    /// Shared work denial invalidates the batch even on a warm cache.
    fn uncovered<'a>(
        self,
        (subject_name, subject): (&str, &PcbRegion),
        sources: impl IntoIterator<Item = &'a PcbRegion>,
        margin: &Scalar,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let labels = self.layers;
        review_layers(self.check, &labels, |findings| {
            let subjects = subject.exact_component_regions()?;
            let zero = Scalar::zero();
            let direction = crate::scalar::try_compare(margin, &zero)?;
            let mut covers = if direction.is_lt() {
                erosion_covers(sources)?
            } else {
                covers_by_size(sources)?
            };
            let radius = if direction.is_gt() { margin } else { &zero };
            let mut bounds =
                crate::operations::buffer(covers.len(), "coverage-index-inputs", None)?;
            bounds.extend(covers.iter().map(|c| c.bounds));
            let index = NativeRegionSpatialIndex::from_enclosures(bounds, radius)?;
            let layer = subject
                .metadata()
                .as_ref()
                .map_or(subject_name, |m| m.name.as_str());
            let mut shapes = Vec::new();
            for component in subjects {
                let current = PcbRegion::new_shared(component.clone(), subject.metadata().clone());
                let candidates = index.candidates_near_by_axis(&current, radius)?;
                let result = self.subtract(
                    current,
                    &mut covers,
                    candidates,
                    (!direction.is_eq()).then_some(margin),
                );
                let Some(Some(remainder)) = record_result(findings, result) else {
                    continue;
                };
                super::append_material_shapes(
                    &remainder,
                    layer,
                    min_area,
                    self.check,
                    &self.layers,
                    findings,
                    &mut shapes,
                )?;
            }
            self.report(shapes, findings);
            Ok(())
        })
    }
}

/// Warn where paste lies outside the round offset of copper.
///
/// Positive `tolerance` expands copper, zero leaves it unchanged and
/// negative values erode it. Group residual components with native area
/// strictly above `min_area` in one warning. A failed decision or required
/// report adds geometry uncertainty. Shared exhaustion blocks all results.
pub fn paste_overhang(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper: &PcbRegion,
    tolerance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    paste_overhang_from_features(
        paste_name,
        paste,
        copper_name,
        [copper],
        tolerance,
        min_area,
    )
}

/// Apply [`paste_overhang`] to the union of retained copper features.
///
/// Supply all lands, routes, vias and zones on the paired layer. The
/// feature list defines the copper. An empty list leaves every paste
/// component uncovered. Positive offsets are computed on demand.
/// Erosion uses the union to avoid gaps at interior seams.
///
/// The iterator lends regions in source order. The check consumes it
/// once, stopping on failure. Reservation failure while preparing the
/// cover produces a blocking geometry uncertainty.
pub fn paste_overhang_from_features<'a>(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper_features: impl IntoIterator<Item = &'a PcbRegion>,
    tolerance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "paste-aperture-overhang",
        layers: [paste_name, copper_name],
        severity: Severity::Warning,
        message: format!("paste extends outside copper expanded by tolerance {tolerance}"),
    }
    .uncovered((paste_name, paste), copper_features, tolerance, min_area)
}

/// Warn where mask openings exceed the round offset of copper.
///
/// `max_expansion` grows copper when positive and erodes it when negative.
/// Zero checks the original material. Group residual components with native
/// area strictly above `min_area` in one warning. Failed decisions and
/// required reports yield geometry uncertainty. Shared denial blocks the batch.
pub fn solder_mask_expansion(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask_openings: &PcbRegion,
    max_expansion: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    solder_mask_expansion_from_features(
        copper_name,
        [copper],
        mask_name,
        mask_openings,
        max_expansion,
        min_area,
    )
}

/// Apply [`solder_mask_expansion`] to retained copper features.
///
/// Pass every feature on the copper layer. The union of those features
/// defines the copper. An empty list leaves every opening uncovered.
/// Outward offsets are computed on demand. Inward offsets require
/// joining the features first.
///
/// The iterator lends regions in source order. The check consumes it
/// once, stopping on failure. Reservation failure while preparing the
/// cover produces a blocking geometry uncertainty.
pub fn solder_mask_expansion_from_features<'a>(
    copper_name: &str,
    copper_features: impl IntoIterator<Item = &'a PcbRegion>,
    mask_name: &str,
    mask_openings: &PcbRegion,
    max_expansion: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "solder-mask-expansion",
        layers: [copper_name, mask_name],
        severity: Severity::Warning,
        message: format!("solder mask opening exceeds copper expansion {max_expansion}"),
    }
    .uncovered(
        (mask_name, mask_openings),
        copper_features,
        max_expansion,
        min_area,
    )
}

/// Warn where the copper layer extends beyond the combined paste apertures.
///
/// Group uncovered material components with native area strictly above
/// `min_area` in one finding. Independent geometry failures remain visible
/// alongside it. Shared work denial invalidates the whole batch.
pub fn paste_aperture_coverage(
    paste_name: &str,
    paste: &PcbRegion,
    copper_name: &str,
    copper: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "paste-aperture-coverage",
        layers: [paste_name, copper_name],
        severity: Severity::Warning,
        message: "copper is not covered by a paste aperture".into(),
    }
    .uncovered((copper_name, copper), [paste], &Scalar::zero(), min_area)
}

/// Warn where paste extends beyond the paired solder-mask openings.
///
/// Group uncovered material components with native area strictly above
/// `min_area` in one finding. Independent geometry failures remain visible
/// alongside it. Shared work denial invalidates the whole batch.
pub fn paste_mask_alignment(
    paste_name: &str,
    paste: &PcbRegion,
    mask_name: &str,
    mask: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "paste-mask-alignment",
        layers: [paste_name, mask_name],
        severity: Severity::Warning,
        message: "paste aperture extends outside the paired solder mask opening".into(),
    }
    .uncovered((paste_name, paste), [mask], &Scalar::zero(), min_area)
}

/// Report an error where the mask openings leave copper covered by mask.
///
/// Group uncovered material components with native area strictly above
/// `min_area` in one finding. Independent geometry failures remain visible
/// alongside it. Shared work denial invalidates the whole batch.
pub fn solder_mask_opening_coverage(
    copper_name: &str,
    copper: &PcbRegion,
    mask_name: &str,
    mask_openings: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "solder-mask-opening-coverage",
        layers: [copper_name, mask_name],
        severity: Severity::Error,
        message: "copper is not covered by a solder mask opening".into(),
    }
    .uncovered(
        (copper_name, copper),
        [mask_openings],
        &Scalar::zero(),
        min_area,
    )
}

/// Report an error for copper outside the permitted board material.
///
/// Positive `clearance` erodes the filled board with a round offset.
/// Zero uses the board itself and negative values expand it. Holes in
/// the resulting board count as outside. Group residual components
/// with native area strictly above `min_area`.
/// Failed measurements or required projections remain explicit alongside
/// independent findings. Shared work denial blocks the review.
pub fn board_edge_clearance(
    copper_name: &str,
    copper: &PcbRegion,
    board_name: &str,
    board: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "copper-to-board-edge-clearance",
        layers: [copper_name, board_name],
        severity: Severity::Error,
        message: format!("copper falls outside the board outline eroded by clearance {clearance}"),
    }
    .uncovered(
        (copper_name, copper),
        [board],
        &-clearance.clone(),
        min_area,
    )
}

/// Warn about silkscreen outside the permitted board material.
///
/// Positive `clearance` erodes the filled board with a round offset.
/// Zero uses the board itself and negative values expand it. Holes in
/// the resulting board count as outside. Group residual components
/// with native area strictly above `min_area`.
/// Failed measurements or required projections remain explicit alongside
/// independent findings. Shared work denial blocks the review.
pub fn silkscreen_board_edge_clearance(
    silk_name: &str,
    silk: &PcbRegion,
    board_name: &str,
    board: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "silkscreen-to-board-edge-clearance",
        layers: [silk_name, board_name],
        severity: Severity::Warning,
        message: format!(
            "silkscreen falls outside the board outline eroded by clearance {clearance}"
        ),
    }
    .uncovered((silk_name, silk), [board], &-clearance.clone(), min_area)
}

/// Warn about solder mask openings outside the permitted board material.
///
/// Positive `clearance` erodes the filled board with a round offset.
/// Zero uses the board itself and negative values expand it. Holes in
/// the resulting board count as outside. Group residual components
/// with native area strictly above `min_area`.
/// Failed measurements or required projections remain explicit alongside
/// independent findings. Shared work denial blocks the review.
pub fn solder_mask_board_edge_clearance(
    mask_name: &str,
    mask: &PcbRegion,
    board_name: &str,
    board: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    LayerPair {
        check: "solder-mask-to-board-edge-clearance",
        layers: [mask_name, board_name],
        severity: Severity::Warning,
        message: format!(
            "solder mask opening falls outside the board outline eroded by clearance {clearance}"
        ),
    }
    .uncovered((mask_name, mask), [board], &-clearance.clone(), min_area)
}
