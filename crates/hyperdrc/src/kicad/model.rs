//! Source features used by board-level design checks. Copper retains its layer,
//! net, anchor and native region until a check requests an aggregate layer.

use std::collections::BTreeMap;

use crate::geometry::regions_to_profile;
use crate::{LayerMetadata, PcbGeometryUncertainty, PcbRegion, Scalar};

#[derive(Clone, Debug)]
/// Board input for design checks, including individual copper features and drill hits.
/// Optional profiles carry the imported outline and panel graphics when available.
pub struct BoardModel {
    /// Board filename or caller-supplied label used in findings and geometry diagnostics.
    pub source: String,
    /// Layer-specific copper features in input order. A multilayer pad or via may contribute several entries.
    pub copper: Vec<CopperFeature>,
    /// Individual holes in board coordinates, including holes without an associated net.
    pub drills: Vec<DrillFeature>,
    /// Profile assembled from imported board-edge graphics when present.
    pub board_outline: Option<PcbRegion>,
    /// Profile assembled from recognized panel graphics when present.
    pub panel_features: Option<PcbRegion>,
}

#[derive(Clone, Debug)]
/// One source feature on one copper layer, with the region consumed by native checks.
pub struct CopperFeature {
    /// Layer identifier used for filtering and grouping, for example `F.Cu`.
    pub layer: String,
    /// Electrical net name when known to the importer or fixture.
    pub net: Option<String>,
    /// Source category used to select applicable design rules.
    pub kind: CopperKind,
    /// Filled footprint on this layer. Checked operations propagate retained construction failures.
    pub region: PcbRegion,
    /// Representative XY anchor in millimeters used for locating and reporting this feature.
    pub location: [Scalar; 2],
}

impl CopperFeature {
    /// Project an exact feature anchor for finite report, polygon, or spatial-index adapters.
    pub(crate) fn location_f64_compatibility(&self) -> Option<[f64; 2]> {
        Some([
            self.location[0]
                .to_f64_lossy()
                .filter(|coordinate| coordinate.is_finite())?,
            self.location[1]
                .to_f64_lossy()
                .filter(|coordinate| coordinate.is_finite())?,
        ])
    }

    /// Project the anchor for finite output after checking source geometry and the shared work budget.
    pub(crate) fn try_location_f64(&self) -> Result<[f64; 2], PcbGeometryUncertainty> {
        crate::operations::evaluate("copper-feature-location", Some(&self.layer), || {
            self.region
                .ensure_exact_geometry("copper-feature-location")?;
            self.location_f64_compatibility().ok_or_else(|| {
                crate::operations::failure(
                    "copper-feature-location",
                    Some(&self.layer),
                    "exact feature anchor has no finite report location",
                )
            })
        })
    }
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Ord, PartialOrd)]
/// Source role of a copper feature, independent of its boundary representation.
pub enum CopperKind {
    /// Footprint land on the specified layer.
    Pad,
    /// Copper land of a layer transition. Its bore is recorded separately.
    Via,
    /// Routed track copper on one layer.
    Segment,
    /// Copper contributed by a board zone.
    Zone,
    /// Source-addressable copper artwork that is neither a pad, route, via, nor zone.
    Artwork,
}

#[derive(Clone, Debug)]
/// A hole represented by a single center and diameter in millimeters.
/// This record carries neither a routed slot path nor a drill span.
pub struct DrillFeature {
    /// Hole center in board XY coordinates, in millimeters.
    pub location: [Scalar; 2],
    /// Nominal hole diameter in millimeters as supplied by the source.
    pub diameter: Scalar,
    /// Electrical net name when known to the importer or fixture.
    pub net: Option<String>,
    /// Whether the source or importer treats this hole as plated. Excellon imports with unknown plating use false.
    pub plated: bool,
}

impl DrillFeature {
    /// Round each center coordinate to binary64 for compatibility consumers, returning `None` on failed or nonfinite conversion.
    pub(crate) fn location_f64_compatibility(&self) -> Option<[f64; 2]> {
        Some([
            self.location[0]
                .to_f64_lossy()
                .filter(|coordinate| coordinate.is_finite())?,
            self.location[1]
                .to_f64_lossy()
                .filter(|coordinate| coordinate.is_finite())?,
        ])
    }

    /// Project an exact drill center for finite report, polygon, or spatial-index adapters.
    pub(crate) fn try_location_f64(&self) -> Result<[f64; 2], PcbGeometryUncertainty> {
        crate::operations::evaluate("drill-location", None, || {
            self.location_f64_compatibility().ok_or_else(|| {
                crate::operations::failure(
                    "drill-location",
                    None,
                    "exact drill center has no finite report location",
                )
            })
        })
    }

    /// Project a diameter for the test-only rectangular keepout comparison.
    /// Return `None` on failed or nonfinite conversion without checking the sign.
    #[cfg(test)]
    pub(crate) fn diameter_f64_compatibility(&self) -> Option<f64> {
        self.diameter
            .to_f64_lossy()
            .filter(|diameter| diameter.is_finite())
    }
}

impl BoardModel {
    /// Aggregate matching layers under STRICT, retaining geometry failures. An empty selection
    /// includes every layer present in the feature list. Unmatched names contribute no results.
    /// Finite report projection is a separate, fallible operation.
    /// Layer names are returned in lexical order. Authored feature order within
    /// each layer is retained. Selection order does not reorder the result.
    /// The native union can reuse a covering feature or a repeated owner.
    /// Every selected input must have admissible topology, including empty
    /// material. Reports retain repeated occurrences even when covered.
    pub fn copper_layers(
        &self,
        selected_layers: &[String],
    ) -> Result<Vec<(String, PcbRegion)>, PcbGeometryUncertainty> {
        crate::operations::evaluate("copper-layers", Some(&self.source), || {
            let mut by_layer: BTreeMap<String, Vec<&PcbRegion>> = BTreeMap::new();

            for feature in &self.copper {
                if !selected_layers.is_empty() && !selected_layers.contains(&feature.layer) {
                    continue;
                }
                by_layer
                    .entry(feature.layer.clone())
                    .or_default()
                    .push(&feature.region);
            }

            by_layer
                .into_iter()
                .map(|(layer, regions)| {
                    let region = regions_to_profile(
                        &regions,
                        Some(LayerMetadata {
                            name: format!("KiCad {layer}"),
                        }),
                    )?;
                    Ok((layer, region))
                })
                .collect()
        })
    }

    /// Union all copper in board XY under STRICT, across layers and nets.
    /// No copper yields an empty region. Validate all sources before
    /// applying identity or containment proofs. Inherited approximate
    /// topology and failed native queries needed for the union propagate
    /// as uncertainty. Report projection remains a separate operation.
    pub fn all_copper(&self) -> Result<PcbRegion, PcbGeometryUncertainty> {
        crate::operations::evaluate("all-copper", Some(&self.source), || {
            let regions = self
                .copper
                .iter()
                .map(|feature| &feature.region)
                .collect::<Vec<_>>();
            regions_to_profile(
                &regions,
                Some(LayerMetadata {
                    name: "KiCad copper".to_string(),
                }),
            )
        })
    }
}
