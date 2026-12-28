//! Inferred pair coverage and same-layer boundary separation.
//!
//! Selection uses exact layer names. An empty selection includes all layers.
//! A shared work denial rejects a whole review, including earlier warnings.

use super::{report_feature_group, selected_copper_features};
use crate::checks::differential::differential_pair_key;
use crate::checks::distance::{
    compare_metrics, minimum_metric, region_boundaries_within, region_boundary_distance,
};
use crate::checks::measurements::any_match;
use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{geometry_result_for_check, review_board};
use crate::constraint_policy::DifferentialRole;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};
use std::collections::{BTreeMap, BTreeSet};

/// Retain source order within each polarity, including repeated via entries.
/// No diagnostic coordinate is needed to group the copper.
#[derive(Default)]
struct Sides<'a> {
    /// Features assigned to the positive conductor by name.
    positive: Vec<&'a CopperFeature>,
    /// Features assigned to the negative conductor by name.
    negative: Vec<&'a CopperFeature>,
}

/// Group recognized names across selected layers or separately per layer.
/// An optional kind restricts both membership and counts before grouping.
fn inferred_pairs<'a, K: Ord>(
    board: &'a BoardModel,
    selected_layers: &[String],
    kind: Option<CopperKind>,
    key: impl Fn(String, &'a str) -> K,
) -> BTreeMap<K, Sides<'a>> {
    let mut pairs = BTreeMap::<K, Sides<'a>>::new();
    for feature in selected_copper_features(board, selected_layers) {
        if kind.is_some_and(|kind| feature.kind != kind) {
            continue;
        }
        let Some((name, side)) = feature.net.as_deref().and_then(differential_pair_key) else {
            continue;
        };
        let entry = pairs.entry(key(name, &feature.layer)).or_default();
        match side {
            DifferentialRole::Positive => entry.positive.push(feature),
            DifferentialRole::Negative => entry.negative.push(feature),
        }
    }
    pairs
}

/// Which source entries contribute to the layer sets and how to compare them.
#[derive(Clone, Copy)]
enum Coverage {
    /// Every selected feature contributes. Only layer membership matters.
    Copper,
    /// Count selected via entries as well as comparing their layer sets.
    Vias,
}

/// Check the presence and layer sets of inferred differential conductors.
///
/// All selected copper kinds contribute, regardless of shape. An empty
/// selection includes all layers. Names use the suffixes in
/// [the differential checks](crate::checks::differential). Warn once per
/// missing mate or unequal layer set. Equal sets do not prove coupling.
/// Invalid geometry or a required marker failure blocks that pair. Shared
/// exhaustion blocks the entire review.
pub fn differential_pair_readiness(
    board: &BoardModel,
    selected_layers: &[String],
) -> Vec<Violation> {
    review_coverage(board, selected_layers, Coverage::Copper)
}

/// Compare via entry counts and layer sets for each inferred pair.
///
/// Count each selected `Via` feature, including repeated centers. An empty
/// selection includes all layers. A count difference takes precedence over
/// a layer mismatch. Equal totals and equal layer sets suffice even when the
/// counts on an individual layer differ. No transition matching is implied.
/// A failed source or required marker blocks its pair. Shared exhaustion
/// blocks the entire review.
pub fn differential_pair_via_symmetry_readiness(
    board: &BoardModel,
    selected_layers: &[String],
) -> Vec<Violation> {
    review_coverage(board, selected_layers, Coverage::Vias)
}

/// Compare names and layers before requesting markers. Validate geometry
/// even on a balanced pair, where no finite report coordinates are needed.
fn review_coverage(
    board: &BoardModel,
    selected_layers: &[String],
    coverage: Coverage,
) -> Vec<Violation> {
    let (check, kind) = match coverage {
        Coverage::Copper => ("differential-pair-readiness", None),
        Coverage::Vias => (
            "differential-pair-via-symmetry-readiness",
            Some(CopperKind::Via),
        ),
    };
    review_board(board, check, |findings| {
        let pairs = inferred_pairs(board, selected_layers, kind, |name, _| name);
        let pair_count = pairs.len();
        let mut inferred_features = 0;
        for (pair, sides) in pairs {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let positive = sides.positive.len();
            let negative = sides.negative.len();
            inferred_features += positive + negative;
            let mut layers = sides
                .positive
                .iter()
                .map(|f| f.layer.as_str())
                .collect::<BTreeSet<_>>();
            let other = sides
                .negative
                .iter()
                .map(|f| f.layer.as_str())
                .collect::<BTreeSet<_>>();
            let message = match coverage {
                Coverage::Copper if positive == 0 || negative == 0 => {
                    let missing = if positive == 0 {
                        "positive"
                    } else {
                        "negative"
                    };
                    Some(format!(
                        "likely differential pair {pair} is missing its {missing} side on selected copper layers"
                    ))
                }
                Coverage::Copper if layers != other => Some(format!(
                    "likely differential pair {pair} has positive and negative sides on different selected copper layers"
                )),
                Coverage::Vias if positive != negative => Some(format!(
                    "differential pair {pair} has asymmetric via symmetry (uneven via count {positive}:{negative})"
                )),
                Coverage::Vias if layers != other => Some(format!(
                    "differential pair {pair} has asymmetric via symmetry (mismatched via layers)"
                )),
                _ => None,
            };
            let features = sides.positive.into_iter().chain(sides.negative);
            if message.is_some() {
                layers.extend(other);
            }
            report_feature_group(features, layers, check, message, findings);
        }
        log::trace!(
            "{check}: source={} inferred_features={inferred_features} inferred_pairs={pair_count} selected_layers={} violations={}",
            board.source,
            selected_layers.len(),
            findings.len()
        );
        Ok(())
    })
}

/// Report distance and marker uncertainty under the same check as the warning.
const SPACING: &str = "differential-pair-spacing-readiness";

/// Report one loose pair per selected layer with both inferred sides.
///
/// All copper kinds participate. An empty layer list selects every layer.
/// One native boundary gap at or below `maximum_pair_gap` in millimeters
/// suffices for that layer. This does not constrain the entire route or
/// measure filled overlap. If no close match is found, compare the exact
/// nearest gap against the limit before warning. Empty boundaries supply
/// no gap. A negative limit rejects every measured gap.
///
/// A required distance, order or marker failure blocks only that pair on
/// that layer unless shared work is exhausted. The fallback can inspect
/// every opposite-side combination.
pub fn differential_pair_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    maximum_pair_gap: &Scalar,
) -> Vec<Violation> {
    review_board(board, SPACING, |findings| {
        let pairs = inferred_pairs(board, selected_layers, None, |name, layer| (name, layer));
        let mut inferred_features = 0;
        let mut counts = GapQueries::default();
        let layer_groups = pairs.len();
        for ((pair, layer), sides) in pairs {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            inferred_features += sides.positive.len() + sides.negative.len();
            if sides.positive.is_empty() || sides.negative.is_empty() {
                continue;
            }
            if let Some(Some(warning)) = geometry_result_for_check(
                sides.spacing_finding(&pair, layer, maximum_pair_gap, &mut counts),
                SPACING,
                &[layer],
                findings,
            ) {
                findings.push(warning);
            }
        }
        log::trace!(
            "{SPACING}: source={} inferred_features={inferred_features} pair_layers={layer_groups} candidate_pairs={} exact_pairs={} selected_layers={} threshold={maximum_pair_gap:.6} violations={}",
            board.source,
            counts.candidates,
            counts.exact,
            selected_layers.len(),
            findings.len()
        );
        Ok(())
    })
}

/// Trace the work needed to establish a close witness or a nearest gap.
#[derive(Default)]
struct GapQueries {
    /// Candidate comparisons attempted after spatial filtering.
    candidates: usize,
    /// Threshold tests plus distances attempted during the fallback.
    exact: usize,
}

impl Sides<'_> {
    /// Search one layer for a close pair. A proved match resolves the
    /// existential test even after a failed candidate. Otherwise a refusal
    /// blocks the result. Break ties in positive then negative source order.
    fn spacing_finding(
        &self,
        pair: &str,
        layer: &str,
        limit: &Scalar,
        counts: &mut GapQueries,
    ) -> Result<Option<Violation>, PcbGeometryUncertainty> {
        let index = NativeRegionSpatialIndex::new(self.negative.iter().map(|f| &f.region), limit)?;
        if crate::checks::spatial::with_candidate_pairs(
            self.positive.len(),
            |i| index.candidates_near_by_axis(&self.positive[i].region, limit),
            |pairs| {
                any_match(pairs, |(i, j)| {
                    counts.candidates += 1;
                    counts.exact += 1;
                    region_boundaries_within(
                        &self.positive[i].region,
                        &self.negative[j].region,
                        limit,
                    )
                })
            },
        )? {
            return Ok(None);
        }
        let closest = minimum_metric(
            self.positive
                .iter()
                .flat_map(|positive| {
                    self.negative
                        .iter()
                        .map(move |negative| (*positive, *negative))
                })
                .map(|(positive, negative)| {
                    counts.exact += 1;
                    region_boundary_distance(&positive.region, &negative.region)
                        .map(|gap| gap.map(|gap| ((positive, negative), gap)))
                }),
        )?;
        let Some(((positive, negative), gap)) = closest else {
            return Ok(None);
        };
        if !compare_metrics(&gap, limit)?.is_gt() {
            return Ok(None);
        }
        Ok(Some(Violation::new(
            SPACING,
            Severity::Warning,
            vec![layer.to_owned()],
            None,
            Vec::new(),
            vec![positive.try_location_f64()?, negative.try_location_f64()?],
            Some(format!(
                "likely differential pair {pair} has nearest parsed pair-side spacing {gap:.6} above review threshold {limit:.6}"
            )),
        )))
    }
}
