//! Native copper spacing, layer registration and panel clearances.
//!
//! Use closed distance limits in millimeters and a strict report polygon
//! cutoff in square millimeters. Candidate boxes are outward enclosures.
//! An unknown enclosure keeps the pair eligible, possibly requiring a
//! full scan. Local uncertainty leaves other findings available. Shared
//! work exhaustion invalidates the entire board review.

use super::selected_copper_features;
use crate::checks::distance::region_boundaries_within;
use crate::checks::drill::drills_to_region;
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{
    geometry_result_for_check, intersection_for_check, record_result, review_board,
};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::report::{Severity, Violation, ViolationPolygon};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use std::collections::BTreeSet;

/// Proof of a clearance hit and the report geometry it requires.
enum Hit {
    /// At least one connected intersection component exceeds the area cutoff.
    Overlap(
        /// Finite report rings of every qualifying component, in native order.
        Vec<ViolationPolygon>,
    ),
    /// Filtered material contact or a closed boundary gap needs source markers.
    Markers,
}

/// A board rule's identity and exact thresholds. The area gate selects
/// evidence independently of the distance limit.
struct Clearance<'a> {
    /// Public finding identifier, also used to attribute uncertainty.
    check: &'static str,
    /// Inclusive gap in millimeters. A negative limit disables marker hits.
    limit: &'a Scalar,
    /// Report only components with native filled area strictly above this value.
    min_area: &'a Scalar,
}

impl Clearance<'_> {
    /// Intersect once and record failures against the participating layers.
    /// A clear pair produces no output. A failed pair contributes a blocking
    /// finding instead of a partial list of polygons.
    fn review_pair(
        &self,
        left: &PcbRegion,
        right: &PcbRegion,
        layers: &[&str],
        findings: &mut Vec<Violation>,
    ) -> Option<Hit> {
        let overlap = record_result(
            findings,
            intersection_for_check(
                left,
                right,
                self.check,
                layers.iter().map(|name| (*name).to_owned()).collect(),
            ),
        )?;
        geometry_result_for_check(
            self.evidence(left, right, &overlap, layers[0]),
            self.check,
            layers,
            findings,
        )
        .flatten()
    }

    /// Decide component area before projecting any rings. With no qualifying
    /// polygon, nonempty material has distance zero even under strict containment.
    /// Only disjoint interiors require a separate boundary-distance test.
    fn evidence(
        &self,
        left: &PcbRegion,
        right: &PcbRegion,
        overlap: &PcbRegion,
        layer: &str,
    ) -> Result<Option<Hit>, PcbGeometryUncertainty> {
        let components = overlap.exact_component_regions()?;
        if components.is_empty() {
            return Ok(region_boundaries_within(left, right, self.limit)?.then_some(Hit::Markers));
        }
        let shapes = super::component_shapes_above(components, layer, self.min_area)?;
        if !shapes.is_empty() {
            return Ok(Some(Hit::Overlap(shapes)));
        }
        Ok(crate::scalar::try_compare(self.limit, &Scalar::zero())?
            .is_ge()
            .then_some(Hit::Markers))
    }
}

/// Review different-net copper on the same selected layer. An empty
/// layer filter includes all layers. Skip equal names and pairs of unnamed
/// features. For a named and an unassigned feature, check the named source
/// first in either input order. The conservative error does not establish
/// electrical isolation.
///
/// A material overlap or boundary gap at most `clearance` qualifies for
/// nonnegative limits. Components strictly above `min_area` supply polygons.
/// Otherwise a hit requires both feature markers. Negative limits allow
/// only qualifying polygons. A failed query or marker blocks that pair.
/// Shared work exhaustion blocks the board.
pub fn net_spacing(
    board: &BoardModel,
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    review_copper(
        board,
        selected_layers,
        CopperRule::Spacing,
        clearance,
        min_area,
    )
}

/// Warn about copper on different layers regardless of net. Visit each
/// pair once, ordering its layers and markers by layer name.
///
/// At nonnegative `tolerance`, report material overlap or a boundary gap
/// at most the tolerance. Components strictly above `min_area` supply
/// polygons. Other hits need both source markers. Negative limits allow
/// only qualifying polygons. A local refusal blocks its pair. Shared work
/// exhaustion blocks the board.
pub fn registration_tolerance(
    board: &BoardModel,
    tolerance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_copper(board, &[], CopperRule::Registration, tolerance, min_area)
}

/// Warn on pads or segments with different inferred gold-contact nets
/// on the same selected layer. An empty selection admits every layer.
/// Names containing GOLD, FINGER or EDGE in any ASCII case qualify.
///
/// For a nonnegative `minimum_spacing` in millimeters, material overlap
/// or a boundary gap at most the limit is a hit. Always require both
/// markers in source order. Include only overlap components with native
/// area strictly above `min_area` in square millimeters. Negative spacing
/// permits only hits with qualifying polygons. Local failures block the
/// affected pair. Shared exhaustion blocks the whole review.
pub fn gold_finger_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_spacing: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_copper(
        board,
        selected_layers,
        CopperRule::Fingers,
        minimum_spacing,
        min_area,
    )
}

/// Selection, ordering and severity for a copper-to-copper finding.
#[derive(Clone, Copy)]
enum CopperRule {
    /// Same-layer different-net errors in named source order.
    Spacing,
    /// Same-layer contact warnings requiring both markers even with polygons.
    Fingers,
    /// Cross-layer warnings in layer order within each source pair.
    Registration,
}

/// Schedule native copper boxes once. Keep the original source indexes so
/// an earlier unnamed neighbor is still visited from a later named feature.
fn review_copper(
    board: &BoardModel,
    selected_layers: &[String],
    rule: CopperRule,
    limit: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    let (check, severity) = match rule {
        CopperRule::Spacing => ("different-net-spacing", Severity::Error),
        CopperRule::Fingers => ("gold-finger-spacing-readiness", Severity::Warning),
        CopperRule::Registration => ("layer-registration-tolerance", Severity::Warning),
    };
    let clearance = Clearance {
        check,
        limit,
        min_area,
    };
    review_board(board, check, |findings| {
        let mut features = selected_copper_features(board, selected_layers);
        if matches!(rule, CopperRule::Fingers) {
            features.retain(|f| {
                matches!(f.kind, CopperKind::Pad | CopperKind::Segment)
                    && f.net.as_deref().is_some_and(super::looks_gold_finger_net)
            });
        }
        let index = NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), limit)?;
        let mut exact_pairs = 0usize;
        let initiates = |i: usize| match rule {
            CopperRule::Spacing => features[i].net.is_some(),
            CopperRule::Registration | CopperRule::Fingers => true,
        };
        for neighborhood in index.neighborhoods_where(limit, initiates) {
            let (i, neighbors) = neighborhood?;
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let left = features[i];
            for j in neighbors {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                let right = features[j];
                let (a, b) = match rule {
                    CopperRule::Spacing | CopperRule::Fingers => {
                        if left.layer != right.layer
                            || left.net == right.net
                            || (j < i && right.net.is_some())
                        {
                            continue;
                        }
                        (left, right)
                    }
                    CopperRule::Registration => {
                        if j < i || left.layer == right.layer {
                            continue;
                        }
                        if left.layer < right.layer {
                            (left, right)
                        } else {
                            (right, left)
                        }
                    }
                };
                exact_pairs += 1;
                let names = [a.layer.as_str(), b.layer.as_str()];
                let layers = match rule {
                    CopperRule::Spacing | CopperRule::Fingers => &names[..1],
                    CopperRule::Registration => &names[..],
                };
                let Some(hit) = clearance.review_pair(&a.region, &b.region, layers, findings)
                else {
                    continue;
                };
                let locations =
                    if matches!(hit, Hit::Markers) || matches!(rule, CopperRule::Fingers) {
                        let markers = a
                            .try_location_f64()
                            .and_then(|first| Ok(vec![first, b.try_location_f64()?]));
                        let Some(locations) =
                            geometry_result_for_check(markers, check, layers, findings)
                        else {
                            continue;
                        };
                        locations
                    } else {
                        Vec::new()
                    };
                let shapes = match hit {
                    Hit::Overlap(shapes) => shapes,
                    Hit::Markers => Vec::new(),
                };
                let message = match rule {
                    CopperRule::Spacing => {
                        format!("net {:?} is within {limit} of net {:?}", a.net, b.net)
                    }
                    CopperRule::Fingers => format!(
                        "likely gold-finger nets {:?} and {:?} are within finger spacing {limit:.6}; review contact pitch, plating, mask opening, and bevel tolerances",
                        a.net, b.net
                    ),
                    CopperRule::Registration => format!(
                        "features on paired layers are within registration tolerance {limit}"
                    ),
                };
                findings.push(Violation::new(
                    check,
                    severity,
                    layers.iter().map(|s| (*s).to_owned()).collect(),
                    None,
                    shapes,
                    locations,
                    Some(message),
                ));
            }
        }
        log::trace!(
            "{check}: source={} features={} buckets={} exact_pairs={exact_pairs} limit={limit:.6} selected_layers={} violations={}",
            board.source,
            features.len(),
            index.bucket_count(),
            selected_layers.len(),
            findings.len()
        );
        Ok(())
    })
}

/// Review all copper against panel graphics, the union of supplied drills
/// and the union of non-plated board drills, in that order. Supplied drills
/// participate regardless of their plating flag. Each group with proved
/// hits contributes one warning listing only the affected layers.
///
/// For a nonnegative `clearance`, material overlap or a boundary gap at
/// most the limit qualifies. Components strictly above `min_area` supply
/// polygons. Other hits require a finite copper marker. Negative limits
/// allow only qualifying polygons. Failed unions or profile enumeration
/// block their source group. Failed pairs contribute separate uncertainty
/// alongside independent hits. Shared exhaustion blocks the entire review.
pub fn panelization_clearance(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Shared identifier for artwork, hole construction and pair diagnostics.
    const CHECK: &str = "panelization-clearance";
    review_board(board, CHECK, |findings| {
        let npth = board
            .drills
            .iter()
            .filter(|d| !d.plated)
            .cloned()
            .collect::<Vec<_>>();
        if board.panel_features.is_none() && extra_drills.is_empty() && npth.is_empty() {
            return Ok(());
        }
        let panel = PanelReview {
            rule: Clearance {
                check: CHECK,
                limit: clearance,
                min_area,
            },
            copper: &board.copper,
            index: NativeRegionSpatialIndex::new(
                board.copper.iter().map(|f| &f.region),
                clearance,
            )?,
        };
        if let Some(graphics) = &board.panel_features {
            panel.review_group(graphics, "KiCad panel features", findings)?;
        }
        for (drills, label) in [
            (extra_drills, "Excellon panel drills"),
            (npth.as_slice(), "KiCad NPTH panel drills"),
        ] {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if !drills.is_empty()
                && let Some(blocker) =
                    record_result(findings, drills_to_region(drills, label, CHECK))
            {
                panel.review_group(&blocker, label, findings)?;
            }
        }
        Ok(())
    })
}

/// Reuse one outward copper index across the panel and drill sources.
struct PanelReview<'a> {
    /// Contact threshold and report area cutoff common to every source.
    rule: Clearance<'a>,
    /// Original board order, also used within each blocker profile.
    copper: &'a [CopperFeature],
    /// Candidate positions in `copper`. Missing bounds never prove separation.
    index: NativeRegionSpatialIndex,
}

impl PanelReview<'_> {
    /// Preserve authored profile multiplicity and generated component order
    /// without projecting blockers. Include a layer only after its polygon
    /// or required marker is available. Do not borrow another pair's marker.
    fn review_group(
        &self,
        blocker: &PcbRegion,
        label: &str,
        findings: &mut Vec<Violation>,
    ) -> Result<(), crate::PcbGeometryUncertainty> {
        let check = self.rule.check;
        let Some(profiles) =
            geometry_result_for_check(blocker.native_profiles(), check, &[label], findings)
        else {
            return Ok(());
        };
        let mut shapes = Vec::new();
        let mut locations = Vec::new();
        let mut layers = BTreeSet::new();
        let mut exact_pairs = 0usize;
        let limit = self.rule.limit;
        for profile in &profiles {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(());
            }
            let piece = profile.region(label);
            for i in self.index.candidates_near_by_axis(&piece, limit)? {
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Ok(());
                }
                exact_pairs += 1;
                let copper = &self.copper[i];
                let layer = copper.layer.as_str();
                match self
                    .rule
                    .review_pair(&piece, &copper.region, &[layer], findings)
                {
                    None => continue,
                    Some(Hit::Overlap(polygons)) => shapes.extend(polygons),
                    Some(Hit::Markers) => {
                        let Some(marker) = geometry_result_for_check(
                            copper.try_location_f64(),
                            check,
                            &[layer],
                            findings,
                        ) else {
                            continue;
                        };
                        locations.push(marker);
                    }
                }
                layers.insert(layer);
            }
        }
        log::trace!(
            "{check}: blocker={label} profiles={} copper={} buckets={} exact_pairs={exact_pairs} polygons={} markers={} clearance={limit:.6}",
            profiles.len(),
            self.copper.len(),
            self.index.bucket_count(),
            shapes.len(),
            locations.len()
        );
        if !layers.is_empty() {
            findings.push(Violation::new(
                check,
                Severity::Warning,
                layers.into_iter().map(str::to_owned).collect(),
                None,
                shapes,
                locations,
                Some(format!("copper is within panel feature clearance {limit}")),
            ));
        }
        Ok(())
    }
}
