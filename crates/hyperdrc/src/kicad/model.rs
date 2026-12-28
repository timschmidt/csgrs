//! Source features used by board-level design checks. Copper retains its layer,
//! net, anchor and native region until a check requests an aggregate layer.
//! Required markers use checked nearest-even binary64 rounding. Rounded
//! coordinates can coincide and cannot decide native distance or contact.

use std::collections::HashMap;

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
    /// Check source construction before rounding the anchor to a finite
    /// nearest-even report marker. A denied operation or failed coordinate
    /// blocks the marker. This cannot establish membership in the region.
    pub(crate) fn try_location_f64(&self) -> Result<[f64; 2], PcbGeometryUncertainty> {
        let operation = "copper-feature-location";
        let source = Some(self.layer.as_str());
        crate::operations::evaluate(operation, source, || {
            self.region.ensure_exact_geometry(operation)?;
            crate::projection::report_coordinates(&self.location, operation, source)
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
    /// Round the native center to a finite nearest-even report marker.
    /// Propagate work denial and coordinate failures. Diameter and plating
    /// play no role in locating the marker. Keep the native center for checks.
    pub(crate) fn try_location_f64(&self) -> Result<[f64; 2], PcbGeometryUncertainty> {
        let operation = "drill-location";
        crate::operations::evaluate(operation, None, || {
            crate::projection::report_coordinates(&self.location, operation, None)
        })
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
    /// A failed reservation for a feature, layer or report-source list
    /// blocks the entire result. Names and native geometry allocate separately.
    pub fn copper_layers(
        &self,
        selected_layers: &[String],
    ) -> Result<Vec<(String, PcbRegion)>, PcbGeometryUncertainty> {
        crate::operations::evaluate("copper-layers", Some(&self.source), || {
            let mut by_layer: HashMap<&str, Vec<&PcbRegion>> = HashMap::new();

            for feature in &self.copper {
                if !selected_layers.is_empty() && !selected_layers.contains(&feature.layer) {
                    continue;
                }
                let refused = |error| {
                    crate::operations::reservation_failure(
                        "copper-layers",
                        Some(&feature.layer),
                        1,
                        error,
                    )
                };
                let inputs = if let Some(inputs) = by_layer.get_mut(feature.layer.as_str()) {
                    inputs
                } else {
                    by_layer.try_reserve(1).map_err(refused)?;
                    by_layer.entry(&feature.layer).or_default()
                };
                inputs.try_reserve(1).map_err(refused)?;
                inputs.push(&feature.region);
            }

            // Restore lexical order before evaluating any geometry, including
            // the first source failure. Each key occurs exactly once.
            let mut ordered =
                crate::operations::buffer(by_layer.len(), "copper-layers", Some(&self.source))?;
            ordered.extend(by_layer);
            ordered.sort_unstable_by_key(|(name, _)| *name);
            let mut layers =
                crate::operations::buffer(ordered.len(), "copper-layers", Some(&self.source))?;
            for (layer, regions) in ordered {
                let region = regions_to_profile(
                    &regions,
                    Some(LayerMetadata {
                        name: format!("KiCad {layer}"),
                    }),
                )?;
                layers.push((layer.to_owned(), region));
            }
            Ok(layers)
        })
    }

    /// Union all copper in board XY under STRICT, across layers and nets.
    /// No copper yields an empty region. Validate all sources before
    /// applying identity or containment proofs. Inherited approximate
    /// topology and failed native queries needed for the union propagate
    /// as uncertainty. Failed reservations for input and report-source
    /// lists also block publication. Report projection remains separate.
    pub fn all_copper(&self) -> Result<PcbRegion, PcbGeometryUncertainty> {
        crate::operations::evaluate("all-copper", Some(&self.source), || {
            let mut regions =
                crate::operations::buffer(self.copper.len(), "all-copper", Some(&self.source))?;
            regions.extend(self.copper.iter().map(|feature| &feature.region));
            regions_to_profile(
                &regions,
                Some(LayerMetadata {
                    name: "KiCad copper".to_string(),
                }),
            )
        })
    }
}
