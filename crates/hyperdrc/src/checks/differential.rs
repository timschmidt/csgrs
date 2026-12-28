//! Differential-pair readiness checks.
//!
//! Inferred pairs share a nonempty name after trimming whitespace, folding
//! ASCII case and removing one suffix. Recognize `D+` and `D-` directly.
//! The `DP`/`DM` and `P`/`N` forms need a preceding `_`, `-` or `.`.
//! Strip those separators, slashes and spaces from both ends of the base.
//! Thus `/usb.dp` and `USB_D-` share the key `USB`. No schematic or
//! configured pair assignment participates in this naming heuristic.
//! Select layers by exact name or pass an empty list for all layers.
//! Native measurements describe the retained copper. Pair membership and
//! electrical suitability remain heuristics. Required geometric refusals,
//! including exhausted shared work budgets, produce geometry uncertainty.
//! The width, length and spacing checks retain independent findings.
//!
//! Reliability note: inferred pair names and polygon distances are suspect for
//! release-blocking decisions. Verify findings against schematic constraints,
//! field-solver results, stackup impedance targets, and the fabricator rule set.

use std::collections::{BTreeMap, BTreeSet};

use super::board::selected_copper_features;
use super::spatial::NativeRegionSpatialIndex;
use super::{geometry_result_for_check, geometry_uncertainty_violation};
use crate::scalar::try_compare;

mod vias;
use crate::constraint_policy::DifferentialRole as DifferentialSide;
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, Scalar};
/// Check the closed-radius match between inferred opposite-side via centers.
pub use vias::differential_pair_via_proximity_readiness;
/// Check inferred transitions for a nearby ground-via center on the selected layers.
pub use vias::differential_pair_via_return_readiness;

/// Warn about shortfalls in individual segment widths and excessive
/// differences between the two side minima. Equality at either limit passes.
///
/// Width is the shorter axis-aligned envelope span in millimeters. Rotated
/// or locally narrow traces can appear wide. An isolated side can trigger a
/// segment warning. Comparing minima requires complete measurements on both
/// sides. A failed threshold comparison does not invalidate a measured width.
/// See the module documentation for selection and uncertainty handling.
pub fn differential_pair_width_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_segment_width: &Scalar,
    maximum_side_width_delta: &Scalar,
) -> Vec<Violation> {
    /// Attribute individual widths and pair balance to the same check.
    const CHECK: &str = "differential-pair-width-readiness";
    let mut pairs = BTreeMap::<String, PairMetrics<Vec<Scalar>>>::new();
    let mut violations = Vec::new();
    for (feature, net, pair, side) in inferred_segments(board, selected_layers) {
        let usage = pairs.entry(pair.clone()).or_default();
        let Some(estimated_width) = usage.measure(
            feature,
            super::minimum_bounding_dimension(&feature.region),
            CHECK,
            &mut violations,
        ) else {
            continue;
        };
        let side_use = usage.side_mut(side);
        side_use.features.push(feature);
        side_use.value.push(estimated_width.clone());
        let result = try_compare(&estimated_width, minimum_segment_width).and_then(|order| {
            if order.is_lt() {
                feature.try_location_f64().map(Some)
            } else {
                Ok(None)
            }
        });
        if let Some(Some(location)) =
            geometry_result_for_check(result, CHECK, &[&feature.layer], &mut violations)
        {
            violations.push(Violation::new(
                CHECK, Severity::Warning, vec![feature.layer.clone()], None, Vec::new(), vec![location],
                Some(format!(
                    "likely differential pair {pair} segment on net {net} has approximate width {estimated_width:.6}, below review threshold {minimum_segment_width:.6}; review impedance, neck-down, and fabricator trace-width rules"
                )),
            ));
        }
    }
    log::trace!(
        "differential pair width readiness: source={} inferred_pairs={} selected_layers={} min_width={:.6} max_delta={:.6}",
        board.source,
        pairs.len(),
        selected_layers.len(),
        minimum_segment_width,
        maximum_side_width_delta
    );
    for (pair, usage) in pairs {
        violations.extend(usage.review(CHECK, maximum_side_width_delta, minimum_width, |delta| {
            format!("likely differential pair {pair} has approximate side-width delta {delta:.6}, above balance threshold {maximum_side_width_delta:.6}; review width matching, neck-downs, and impedance constraints")
        }));
    }
    violations
}

/// Warn for each inferred segment whose positive envelope width is strictly
/// below the minimum and whose positive length proxy exceeds the limit.
/// Both limits are in millimeters. The opposite side need not be present.
/// The longest material endpoint chord, or longer envelope span without
/// a line/arc view, can differ from the routed length. An unresolved
/// required measurement, comparison or anchor is reported on its layer.
pub fn differential_pair_neckdown_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_segment_width: &Scalar,
    maximum_neckdown_length: &Scalar,
) -> Vec<Violation> {
    /// Attribute required measurements and long narrow segments to this rule.
    const CHECK: &str = "differential-pair-neckdown-readiness";
    let mut candidate_count = 0usize;
    let mut violations = Vec::new();
    for (feature, net, pair, _) in inferred_segments(board, selected_layers) {
        let result = (|| {
            let Some(width) = super::minimum_bounding_dimension(&feature.region)? else {
                return Ok(None);
            };
            let Some(length) = super::measurements::segment_length_proxy(&feature.region)? else {
                return Ok(None);
            };
            if try_compare(&width, &Scalar::zero())?.is_le()
                || try_compare(&length, &Scalar::zero())?.is_le()
                || try_compare(&width, minimum_segment_width)?.is_ge()
            {
                return Ok(None);
            }
            candidate_count += 1;
            if try_compare(&length, maximum_neckdown_length)?.is_le() {
                return Ok(None);
            }
            Ok(Some((width, length, feature.try_location_f64()?)))
        })();
        let Some(Some((estimated_width, estimated_length, location))) =
            geometry_result_for_check(result, CHECK, &[&feature.layer], &mut violations)
        else {
            continue;
        };
        violations.push(Violation::new(
            CHECK, Severity::Warning, vec![feature.layer.clone()], None, Vec::new(), vec![location],
            Some(format!(
                "likely differential pair {pair} segment on net {net} has approximate neck-down width {estimated_width:.6} and length {estimated_length:.6}, above allowed neck-down length {maximum_neckdown_length:.6}; review impedance discontinuity and escape routing"
            )),
        ));
    }
    log::trace!(
        "differential pair neckdown readiness: source={} narrow_candidates={} selected_layers={} min_width={:.6} max_length={:.6}",
        board.source,
        candidate_count,
        selected_layers.len(),
        minimum_segment_width,
        maximum_neckdown_length
    );
    violations
}

/// Warn when the absolute difference of inferred side totals exceeds
/// `maximum_pair_skew` in millimeters. Both sides need a positive length.
/// Sum each selected segment's longest material endpoint chord, falling
/// back to its longer axis-aligned span without a line/arc view. This omits
/// via delay, connectivity and arc length. A refused measurement blocks the
/// affected pair's total while leaving independent pairs eligible.
pub fn differential_pair_skew_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    maximum_pair_skew: &Scalar,
) -> Vec<Violation> {
    /// Group side-total refusals and skew findings under the requested rule.
    const CHECK: &str = "differential-pair-skew-readiness";
    let mut violations = Vec::new();
    let mut pairs = BTreeMap::<String, PairMetrics<Option<Scalar>>>::new();
    for (feature, _, pair, side) in inferred_segments(board, selected_layers) {
        let usage = pairs.entry(pair).or_default();
        let Some(length) = usage.measure(
            feature,
            super::measurements::segment_length_proxy(&feature.region),
            CHECK,
            &mut violations,
        ) else {
            continue;
        };
        let side_use = usage.side_mut(side);
        side_use.features.push(feature);
        *side_use.value.get_or_insert_with(Scalar::zero) += &length;
    }
    log::trace!(
        "differential pair skew readiness: source={} inferred_pairs={} selected_layers={} threshold={:.6}",
        board.source,
        pairs.len(),
        selected_layers.len(),
        maximum_pair_skew
    );
    for (pair, usage) in pairs {
        violations.extend(usage.review(CHECK, maximum_pair_skew, Ok, |skew| {
            format!("likely differential pair {pair} has approximate parsed segment-length skew {skew:.6}, above review threshold {maximum_pair_skew:.6}; review length matching, meanders, and explicit pair constraints")
        }));
    }
    violations
}

/// Report at most one warning per layer and unordered pair of inferred
/// names when non-via boundaries are at or below the specified gap in
/// millimeters. Either side suffices. This measures boundary separation,
/// which can be positive for nested filled regions.
///
/// The spatial index schedules native candidates and retains unbounded
/// search windows for exact review. A missing enclosure can require scanning
/// all features. Failed sources, distances, comparisons and required report
/// coordinates produce uncertainty on the affected layer.
pub fn differential_pair_to_pair_spacing_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    minimum_pair_to_pair_gap: &Scalar,
) -> Vec<Violation> {
    /// Keep distance failures and proximity findings under the same request.
    const CHECK: &str = "differential-pair-to-pair-spacing-readiness";
    crate::checks::run_geometry_check(CHECK, &[&board.source], || {
        let mut features = Vec::new();
        let mut violations = Vec::new();
        for feature in selected_copper_features(board, selected_layers) {
            if feature.kind == CopperKind::Via {
                continue;
            }
            let Some((pair, _)) = feature.net.as_deref().and_then(differential_pair_key) else {
                continue;
            };
            if geometry_result_for_check(
                feature.region.try_is_empty(),
                CHECK,
                &[&feature.layer],
                &mut violations,
            ) == Some(false)
            {
                features.push((feature, pair));
            }
        }
        let index = NativeRegionSpatialIndex::new(
            features.iter().map(|(feature, _)| &feature.region),
            minimum_pair_to_pair_gap,
        )?;
        log::trace!(
            "differential pair-to-pair spacing readiness: source={} features={} buckets={} selected_layers={} threshold={:.6}",
            board.source,
            features.len(),
            index.bucket_count(),
            selected_layers.len(),
            minimum_pair_to_pair_gap
        );
        let mut seen_pairs = BTreeSet::new();
        let mut candidate_pairs = 0_usize;
        let mut exact_pairs = 0_usize;
        for (left_index, (left, left_pair)) in features.iter().enumerate() {
            for right_index in index.later_candidates_near(left_index, minimum_pair_to_pair_gap)? {
                let (right, right_pair) = &features[right_index];
                if left.layer != right.layer {
                    continue;
                }
                candidate_pairs += 1;
                if left_pair == right_pair {
                    continue;
                }
                exact_pairs += 1;
                let Some(gap) = super::boundary_distance_for_check(
                    &left.region,
                    &right.region,
                    CHECK,
                    &[&left.layer],
                    &mut violations,
                ) else {
                    continue;
                };
                if super::metric_cmp_for_check(
                    &gap,
                    minimum_pair_to_pair_gap,
                    CHECK,
                    &[&left.layer],
                    &mut violations,
                )
                .is_none_or(|order| order.is_gt())
                {
                    continue;
                }
                let (first_pair, second_pair) = if left_pair < right_pair {
                    (left_pair, right_pair)
                } else {
                    (right_pair, left_pair)
                };
                let key = (&left.layer, first_pair, second_pair);
                if seen_pairs.contains(&key) {
                    continue;
                }
                let locations = left
                    .try_location_f64()
                    .and_then(|a| right.try_location_f64().map(|b| vec![a, b]));
                let Some(locations) =
                    geometry_result_for_check(locations, CHECK, &[&left.layer], &mut violations)
                else {
                    continue;
                };
                seen_pairs.insert(key);
                violations.push(Violation::new(
                CHECK, Severity::Warning, vec![left.layer.clone()], None, Vec::new(), locations,
                Some(format!(
                    "likely differential pairs {first_pair} and {second_pair} have pair-to-pair copper spacing {gap:.6} on {}, at or below review threshold {minimum_pair_to_pair_gap:.6}; review crosstalk, impedance, and routing constraints",
                    left.layer
                )),
            ));
            }
        }
        log::trace!(
            "differential pair-to-pair spacing readiness: source={} candidate_pairs={} exact_pairs={} violations={}",
            board.source,
            candidate_pairs,
            exact_pairs,
            violations.len()
        );
        Ok(violations)
    })
}

/// Keep both side measurements and the evidence needed for a potential warning.
#[derive(Default)]
struct PairMetrics<'a, T> {
    /// Contributions from nets with a positive suffix.
    positive: SideMetrics<'a, T>,
    /// Contributions from nets with a negative suffix.
    negative: SideMetrics<'a, T>,
    /// A failed contribution prevents comparison of partial sides.
    incomplete: bool,
}

/// A width list or an accumulated length with its contributing segment anchors.
#[derive(Default)]
struct SideMetrics<'a, T> {
    /// Borrowed in board order. Defer finite projection until publication.
    features: Vec<&'a CopperFeature>,
    /// Positive widths for minimum selection or the sum of positive lengths.
    value: T,
}

impl<'a, T> PairMetrics<'a, T> {
    /// Select the accumulator matching the inferred net suffix.
    fn side_mut(&mut self, side: DifferentialSide) -> &mut SideMetrics<'a, T> {
        match side {
            DifferentialSide::Positive => &mut self.positive,
            DifferentialSide::Negative => &mut self.negative,
        }
    }

    /// Admit positive measurements only. Distinguish an empty span from a
    /// failure, which blocks the aggregate and produces a layer diagnostic.
    fn measure(
        &mut self,
        feature: &CopperFeature,
        measurement: Result<Option<Scalar>, PcbGeometryUncertainty>,
        check: &str,
        violations: &mut Vec<Violation>,
    ) -> Option<Scalar> {
        let result = measurement.and_then(|value| {
            let Some(value) = value else { return Ok(None) };
            Ok(try_compare(&value, &Scalar::zero())?
                .is_gt()
                .then_some(value))
        });
        match geometry_result_for_check(result, check, &[&feature.layer], violations) {
            Some(value) => value,
            None => {
                self.incomplete = true;
                None
            }
        }
    }

    /// Compare complete sides and emit a single warning or refusal. Project
    /// positive anchors before negative anchors, keeping board order within each side.
    fn review(
        self,
        check: &str,
        limit: &Scalar,
        measure: impl Fn(T) -> Result<Option<Scalar>, PcbGeometryUncertainty>,
        message: impl FnOnce(Scalar) -> String,
    ) -> Option<Violation> {
        if self.incomplete || self.positive.features.is_empty() || self.negative.features.is_empty()
        {
            return None;
        }
        let features = || self.positive.features.iter().chain(&self.negative.features);
        let layers = || {
            features()
                .map(|f| &f.layer)
                .collect::<BTreeSet<_>>()
                .into_iter()
                .cloned()
                .collect()
        };
        let result = (|| {
            let Some(positive) = measure(self.positive.value)? else {
                return Ok(None);
            };
            let Some(negative) = measure(self.negative.value)? else {
                return Ok(None);
            };
            let delta = (positive - negative).abs();
            if try_compare(&delta, limit)?.is_le() {
                return Ok(None);
            }
            let locations = features()
                .map(|f| f.try_location_f64())
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Some(Violation::new(
                check,
                Severity::Warning,
                layers(),
                None,
                Vec::new(),
                locations,
                Some(message(delta)),
            )))
        })();
        result.unwrap_or_else(|err| Some(geometry_uncertainty_violation(check, layers(), err)))
    }
}

/// Take the least admitted positive width without guessing an order on refusal.
fn minimum_width(widths: Vec<Scalar>) -> Result<Option<Scalar>, PcbGeometryUncertainty> {
    super::distance::minimum_metric(widths.into_iter().map(|width| Ok(Some(((), width)))))
        .map(|minimum| minimum.map(|(_, width)| width))
}

/// Visit selected, named segments with recognized pair suffixes in board order.
fn inferred_segments<'a>(
    board: &'a BoardModel,
    selected_layers: &[String],
) -> impl Iterator<Item = (&'a CopperFeature, &'a str, String, DifferentialSide)> {
    selected_copper_features(board, selected_layers)
        .into_iter()
        .filter_map(|feature| {
            if feature.kind != CopperKind::Segment {
                return None;
            }
            let net = feature.net.as_deref()?;
            let (pair, side) = differential_pair_key(net)?;
            Some((feature, net, pair, side))
        })
}

/// Fold ASCII case and trim conventional separators. Reject an empty base
/// after removing a DP/DM, D+/D- or P/N suffix recognized below.
pub(super) fn differential_pair_key(net: &str) -> Option<(String, DifferentialSide)> {
    let normalized = net.trim().to_ascii_uppercase();
    let patterns = [
        ("_DP", DifferentialSide::Positive),
        ("-DP", DifferentialSide::Positive),
        (".DP", DifferentialSide::Positive),
        ("_DM", DifferentialSide::Negative),
        ("-DM", DifferentialSide::Negative),
        (".DM", DifferentialSide::Negative),
        ("D+", DifferentialSide::Positive),
        ("D-", DifferentialSide::Negative),
        ("_P", DifferentialSide::Positive),
        ("-P", DifferentialSide::Positive),
        (".P", DifferentialSide::Positive),
        ("_N", DifferentialSide::Negative),
        ("-N", DifferentialSide::Negative),
        (".N", DifferentialSide::Negative),
    ];

    for (suffix, side) in patterns {
        let Some(base) = normalized.strip_suffix(suffix) else {
            continue;
        };
        let base = base
            .trim_end_matches(['_', '-', '.', '/', ' '])
            .trim_start_matches(['_', '-', '.', '/', ' ']);
        if !base.is_empty() {
            return Some((base.to_string(), side));
        }
    }

    None
}

/// Accept conventional ground names and shield or chassis substrings without netlist validation.
fn looks_ground_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    normalized == "GND"
        || normalized == "GROUND"
        || normalized.starts_with("GND_")
        || normalized.starts_with("GND-")
        || normalized.contains("AGND")
        || normalized.contains("DGND")
        || normalized.contains("PGND")
        || normalized.contains("SHIELD")
        || normalized.contains("CHASSIS")
}

#[cfg(test)]
/// Exercise inferred net names, metric boundaries, typed refusals and spatial scheduling.
mod tests {
    use std::time::Instant;

    use super::{
        differential_pair_neckdown_readiness, differential_pair_skew_readiness,
        differential_pair_to_pair_spacing_readiness, differential_pair_via_proximity_readiness,
        differential_pair_via_return_readiness, differential_pair_width_readiness,
    };
    use crate::LayerMetadata;
    use crate::geometry::{circle_polygon, line_polygon, polygons_to_profile};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind};

    /// Exercise every suffix, preserve non-ASCII base letters and reject
    /// bare polarity tokens or names left empty after trimming separators.
    #[test]
    fn inferred_pair_suffixes_share_one_grammar() {
        use crate::constraint_policy::DifferentialRole::{Negative, Positive};
        for (role, suffixes) in [
            (Positive, ["_dp", "-DP", ".Dp", "d+", "_p", "-P", ".P"]),
            (Negative, ["_dm", "-DM", ".Dm", "d-", "_n", "-N", ".N"]),
        ] {
            for suffix in suffixes {
                let net = format!(" /-._éTx/ {suffix} ");
                assert_eq!(
                    super::differential_pair_key(&net),
                    Some(("éTX".to_string(), role))
                );
            }
        }
        for net in ["", "USBP", "USB/DM", "P", "D+", "_dm", "./_-N", "USB_D+_X"] {
            assert_eq!(super::differential_pair_key(net), None, "{net}");
        }
    }

    /// Use binary-exact rectangles with a unit width delta and two units of skew.
    fn unequal_pair() -> BoardModel {
        board_with_copper(vec![
            segment("USB_DP", [0., 0.], [4., 0.], 1., "F.Cu"),
            segment("USB_DM", [0., 4.], [2., 4.], 2., "B.Cu"),
        ])
    }

    /// An undecided equality must neither hide a narrow segment nor diagnose excess.
    #[test]
    fn inferred_thresholds_require_proof_even_inside_preview() {
        use crate::{Check, CheckExecutionStatus, CheckRunDisposition, ReadinessRunner, Scalar};
        let board = unequal_pair();
        let unknown = crate::test_support::terminal_zero(Scalar::zero());
        let one = &unknown + Scalar::one();
        let verify = || {
            for (check, mut findings, layers) in [
                (
                    Check::DifferentialPairWidthReadiness,
                    differential_pair_width_readiness(&board, &[], &one, &1.into()),
                    vec!["F.Cu"],
                ),
                (
                    Check::DifferentialPairWidthReadiness,
                    differential_pair_width_readiness(&board, &[], &1.into(), &one),
                    vec!["B.Cu", "F.Cu"],
                ),
                (
                    Check::DifferentialPairNeckdownReadiness,
                    differential_pair_neckdown_readiness(&board, &[], &one, &3.into()),
                    vec!["F.Cu"],
                ),
                (
                    Check::DifferentialPairNeckdownReadiness,
                    differential_pair_neckdown_readiness(
                        &board,
                        &[],
                        &2.into(),
                        &(&unknown + Scalar::from(4)),
                    ),
                    vec!["F.Cu"],
                ),
                (
                    Check::DifferentialPairSkewReadiness,
                    differential_pair_skew_readiness(&board, &[], &(&unknown + Scalar::from(2))),
                    vec!["B.Cu", "F.Cu"],
                ),
            ] {
                let mut sink = Vec::new();
                let coverage = ReadinessRunner::new([check])
                    .run(&mut sink, |_, output| {
                        output.append(&mut findings);
                        Ok::<_, std::convert::Infallible>(CheckRunDisposition::Executed)
                    })
                    .unwrap();
                assert_eq!(
                    coverage.checks[0].status,
                    CheckExecutionStatus::Uncertain,
                    "{check:?}"
                );
                assert_eq!(coverage.blocking_count(), 1);
                assert_eq!(sink.len(), 1);
                assert_eq!(sink[0].check, "geometry-uncertainty");
                assert_eq!(sink[0].layers, layers);
            }
            assert!(
                differential_pair_width_readiness(&board, &[], &1.into(), &1.into()).is_empty()
            );
            assert!(
                differential_pair_neckdown_readiness(&board, &[], &2.into(), &4.into()).is_empty()
            );
            assert!(differential_pair_skew_readiness(&board, &[], &2.into()).is_empty());
        };
        verify();
        hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
            .unwrap()
            .evaluate(verify);
    }

    /// Refuse an undecided side minimum in either order and retain the exact minimum on retry.
    #[test]
    fn minimum_width_requires_order_between_positive_candidates() {
        let width =
            crate::Scalar::one() + crate::test_support::terminal_zero(crate::Scalar::zero());
        for widths in [vec![1.into(), width.clone()], vec![width, 1.into()]] {
            assert!(super::minimum_width(widths).is_err());
        }
        assert!(super::minimum_width(vec![]).unwrap().is_none());
        let minimum = super::minimum_width(vec![2.into(), 1.into(), 1.into()])
            .unwrap()
            .unwrap();
        assert!(crate::scalar::eq(&minimum, &crate::Scalar::one()));
    }

    /// A warmed width or length cannot bypass a denied budget or poison a later retry.
    #[test]
    fn warm_pair_measurements_require_work_and_retry() {
        let board = unequal_pair();
        let review = || {
            [
                differential_pair_width_readiness(&board, &[], &1.into(), &1.into()),
                differential_pair_neckdown_readiness(&board, &[], &2.into(), &4.into()),
                differential_pair_skew_readiness(&board, &[], &2.into()),
            ]
        };
        assert!(review().iter().all(Vec::is_empty));
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for findings in review() {
                    assert_eq!(findings.len(), 2);
                    for (finding, layer) in findings.iter().zip(["F.Cu", "B.Cu"]) {
                        assert_eq!(finding.check, "geometry-uncertainty");
                        assert_eq!(finding.layers, [layer]);
                        assert!(finding.message.as_ref().unwrap().contains("budget"));
                    }
                }
            },
        );
        assert!(denied.result.is_err());
        assert!(review().iter().all(Vec::is_empty));
    }

    /// An unreadable segment invalidates its pair's minimum and sum, leaving other pairs usable.
    #[test]
    fn incomplete_pair_cannot_publish_partial_width_or_skew() {
        let mut board = unequal_pair();
        let mut bad = board.copper[1].clone();
        bad.region = bad.region.with_exact_construction_error("missing segment");
        board.copper.push(bad);
        board
            .copper
            .push(segment("CLK_P", [0., 8.], [4., 8.], 1., "F.Cu"));
        board
            .copper
            .push(segment("CLK_N", [0., 12.], [2., 12.], 2., "F.Cu"));
        for findings in [
            differential_pair_width_readiness(&board, &[], &1.into(), &0.into()),
            differential_pair_skew_readiness(&board, &[], &1.into()),
        ] {
            assert_eq!(findings.len(), 2);
            assert_eq!(findings[0].check, "geometry-uncertainty");
            assert_eq!(findings[0].layers, ["B.Cu"]);
            assert!(findings[1].message.as_ref().unwrap().contains("CLK"));
            assert_eq!(findings[1].locations, [[2., 8.], [1., 12.]]);
        }
    }

    /// Delay projection until a finding needs it and keep later evidence after refusal.
    #[test]
    fn pair_anchor_failure_is_local_to_required_output() {
        let mut board = unequal_pair();
        board.copper[0].location[0] = crate::scalar::scalar("1e400");
        assert!(differential_pair_skew_readiness(&board, &[], &2.into()).is_empty());
        assert!(differential_pair_width_readiness(&board, &[], &1.into(), &1.into()).is_empty());
        for findings in [
            differential_pair_width_readiness(&board, &[], &3.into(), &1.into()),
            differential_pair_neckdown_readiness(&board, &[], &3.into(), &1.into()),
        ] {
            assert_eq!(findings.len(), 2);
            assert_eq!(findings[0].check, "geometry-uncertainty");
            assert_eq!(findings[0].layers, ["F.Cu"]);
            assert_eq!(findings[1].locations, [[1., 4.]]);
        }
    }

    /// Keep the exact gap decision even when no finite search radius exists.
    #[test]
    fn pair_spacing_accepts_unprojectable_thresholds_and_closed_contact() {
        let board = board_with_copper(vec![
            segment("USB_DP", [0., 0.], [4., 0.], 1., "F.Cu"),
            segment("CLK_N", [0., 2.], [4., 2.], 1., "F.Cu"),
        ]);
        for limit in [crate::scalar::scalar("1e400"), 1.into()] {
            let findings = differential_pair_to_pair_spacing_readiness(&board, &[], &limit);
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].locations, [[2., 0.], [2., 2.]]);
            assert!(
                findings[0]
                    .message
                    .as_ref()
                    .unwrap()
                    .contains("at or below")
            );
        }
        assert!(
            differential_pair_to_pair_spacing_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.999999999999999999")
            )
            .is_empty()
        );
    }

    /// A lone positive trace can trigger the combined width and length rule.
    #[test]
    fn differential_pair_neckdown_reports_long_narrow_segment() {
        let board = board_with_copper(vec![segment(
            "USB_DP",
            [0.0, 0.0],
            [3.0, 0.0],
            0.05,
            "F.Cu",
        )]);

        let violations = differential_pair_neckdown_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &crate::scalar::scalar("1.0"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-neckdown-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("neck-down"))
        );
    }

    /// Separate width, length, net inference and selection exclusions.
    #[test]
    fn differential_pair_neckdown_allows_wide_short_unpaired_or_selected_out_segments() {
        let wide = board_with_copper(vec![segment(
            "USB_DP",
            [0.0, 0.0],
            [3.0, 0.0],
            0.10,
            "F.Cu",
        )]);
        assert!(
            differential_pair_neckdown_readiness(
                &wide,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("1.0")
            )
            .is_empty()
        );

        let short = board_with_copper(vec![segment(
            "USB_DP",
            [0.0, 0.0],
            [0.5, 0.0],
            0.05,
            "F.Cu",
        )]);
        assert!(
            differential_pair_neckdown_readiness(
                &short,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("1.0")
            )
            .is_empty()
        );

        let unpaired =
            board_with_copper(vec![segment("GPIO", [0.0, 0.0], [3.0, 0.0], 0.05, "F.Cu")]);
        assert!(
            differential_pair_neckdown_readiness(
                &unpaired,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("1.0")
            )
            .is_empty()
        );

        let selected = vec!["B.Cu".to_string()];
        assert!(
            differential_pair_neckdown_readiness(
                &wide,
                &selected,
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("1.0")
            )
            .is_empty()
        );
    }

    /// Exercise 800 individually named wide segments without neck-down findings.
    #[test]
    fn differential_pair_neckdown_culls_large_wide_pair_sets() {
        let mut copper = Vec::new();
        for index in 0..800 {
            let y = index as f64 * 0.4;
            copper.push(segment(
                &format!("PAIR{index}_DP"),
                [0.0, y],
                [2.0, y],
                0.10,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);

        let violations = differential_pair_neckdown_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &crate::scalar::scalar("1.0"),
        );

        assert!(
            violations.is_empty(),
            "wide inferred pair neckdown checks should stay linear in pair count"
        );
    }

    /// Two distant USB vias require one warning in each direction.
    #[test]
    fn differential_pair_via_proximity_reports_unpaired_layer_change_vias() {
        let board = board_with_copper(vec![
            via("USB_DP", [0.0, 0.0], 0.30, "F.Cu"),
            via("USB_DM", [2.0, 0.0], 0.30, "F.Cu"),
        ]);

        let violations =
            differential_pair_via_proximity_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 2);
        assert!(
            violations
                .iter()
                .all(|violation| violation.check == "differential-pair-via-proximity-readiness")
        );
    }

    /// Only selected vias on populated opposite sides require a nearby match.
    #[test]
    fn differential_pair_via_proximity_allows_nearby_missing_nonvia_or_selected_out_vias() {
        let nearby = board_with_copper(vec![
            via("USB_DP", [0.0, 0.0], 0.30, "F.Cu"),
            via("USB_DM", [0.2, 0.0], 0.30, "F.Cu"),
        ]);
        assert!(
            differential_pair_via_proximity_readiness(&nearby, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );

        let missing = board_with_copper(vec![via("USB_DP", [0.0, 0.0], 0.30, "F.Cu")]);
        assert!(
            differential_pair_via_proximity_readiness(
                &missing,
                &[],
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );

        let nonvia = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [1.0, 0.0], 0.10, "F.Cu"),
            via("USB_DM", [2.0, 0.0], 0.30, "F.Cu"),
        ]);
        assert!(
            differential_pair_via_proximity_readiness(&nonvia, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );

        let selected = vec!["B.Cu".to_string()];
        assert!(
            differential_pair_via_proximity_readiness(
                &nearby,
                &selected,
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );
    }

    /// Check the proximity rule on 600 independent matched transitions.
    #[test]
    fn differential_pair_via_proximity_culls_large_matched_via_sets() {
        let mut copper = Vec::new();
        for index in 0..600 {
            let x = index as f64 * 0.4;
            copper.push(via(&format!("PAIR{index}_DP"), [x, 0.0], 0.20, "F.Cu"));
            copper.push(via(
                &format!("PAIR{index}_DM"),
                [x + 0.1, 0.0],
                0.20,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);

        let violations =
            differential_pair_via_proximity_readiness(&board, &[], &crate::scalar::scalar("0.20"));

        assert!(
            violations.is_empty(),
            "matched inferred pair via proximity checks should stay linear in pair count"
        );
    }

    /// Require indexed lookup for 1,000 positive and 1,000 negative vias in one pair.
    #[test]
    fn differential_pair_via_proximity_culls_many_vias_within_one_pair() {
        let mut copper = Vec::new();
        for index in 0..1_000 {
            let x = index as f64 * 0.25;
            copper.push(via("DDR_DQS_DP", [x, 0.0], 0.20, "F.Cu"));
            copper.push(via("DDR_DQS_DM", [x + 0.05, 0.0], 0.20, "F.Cu"));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations =
            differential_pair_via_proximity_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert!(violations.is_empty());
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "opposite-side via lookup should be indexed for dense pair escape fields"
        );
    }

    /// A distant ground via leaves both USB transitions without local stitching.
    #[test]
    fn differential_pair_via_return_reports_missing_ground_stitching() {
        let board = board_with_copper(vec![
            via("USB_DP", [0.0, 0.0], 0.30, "F.Cu"),
            via("USB_DM", [0.2, 0.0], 0.30, "F.Cu"),
            via("GND", [2.0, 0.0], 0.30, "F.Cu"),
        ]);

        let violations =
            differential_pair_via_return_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 2);
        assert!(
            violations
                .iter()
                .all(|violation| violation.check == "differential-pair-via-return-readiness")
        );
    }

    /// Accept a shared stitch and skip pairs without both selected via sides.
    #[test]
    fn differential_pair_via_return_allows_stitched_missing_unpaired_or_selected_out_vias() {
        let stitched = board_with_copper(vec![
            via("USB_DP", [0.0, 0.0], 0.30, "F.Cu"),
            via("USB_DM", [0.2, 0.0], 0.30, "F.Cu"),
            via("GND", [0.1, 0.0], 0.30, "F.Cu"),
        ]);
        assert!(
            differential_pair_via_return_readiness(&stitched, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );

        let missing_side = board_with_copper(vec![
            via("USB_DP", [0.0, 0.0], 0.30, "F.Cu"),
            via("GND", [0.1, 0.0], 0.30, "F.Cu"),
        ]);
        assert!(
            differential_pair_via_return_readiness(
                &missing_side,
                &[],
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );

        let selected = vec!["B.Cu".to_string()];
        assert!(
            differential_pair_via_return_readiness(
                &stitched,
                &selected,
                &crate::scalar::scalar("0.50")
            )
            .is_empty()
        );
    }

    /// Exercise 600 independent pairs sharing the ground-via search index.
    #[test]
    fn differential_pair_via_return_culls_large_stitched_sets() {
        let mut copper = Vec::new();
        for index in 0..600 {
            let x = index as f64 * 0.4;
            copper.push(via(&format!("PAIR{index}_DP"), [x, 0.0], 0.20, "F.Cu"));
            copper.push(via(
                &format!("PAIR{index}_DM"),
                [x + 0.1, 0.0],
                0.20,
                "F.Cu",
            ));
            copper.push(via("GND", [x + 0.05, 0.0], 0.20, "F.Cu"));
        }
        let board = board_with_copper(copper);

        let violations =
            differential_pair_via_return_readiness(&board, &[], &crate::scalar::scalar("0.20"));

        assert!(
            violations.is_empty(),
            "stitched inferred pair via return checks should stay linear in pair count"
        );
    }

    /// Reject remote ground candidates while retaining two missing-stitch warnings.
    #[test]
    fn differential_pair_via_return_culls_remote_ground_via_fields() {
        let mut copper = vec![
            via("USB_DP", [0.0, 0.0], 0.20, "F.Cu"),
            via("USB_DM", [0.05, 0.0], 0.20, "F.Cu"),
        ];
        for index in 0..2_000 {
            copper.push(via(
                "GND",
                [100.0 + index as f64 * 0.25, 10.0],
                0.20,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);
        let start = Instant::now();

        let violations =
            differential_pair_via_return_readiness(&board, &[], &crate::scalar::scalar("0.20"));

        assert_eq!(violations.len(), 2);
        assert!(
            start.elapsed().as_secs_f64() < 2.0,
            "ground-stitch lookup should be indexed for sparse ground via fields"
        );
    }

    /// Separate a narrow trace from the extra imbalance just above a decimal limit.
    #[test]
    fn differential_pair_width_reports_narrow_pair_segment() {
        let board = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [2.0, 0.0], 0.05, "F.Cu"),
            segment("USB_DM", [0.0, 0.3], [2.0, 0.3], 0.10, "F.Cu"),
        ]);

        let violations = differential_pair_width_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &crate::scalar::scalar("0.05"),
        );

        // Binary64 0.10 minus binary64 0.05 is 3602879701896397 / 2^56,
        // strictly above the decimal 1/20. The coarser display hides it.
        assert_eq!(violations.len(), 2);
        assert_eq!(violations[1].check, "differential-pair-width-readiness");
        assert!(
            violations[1]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("side-width delta"))
        );
        assert_eq!(violations[0].check, "differential-pair-width-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("below review threshold"))
        );

        // Equality at the actual side difference leaves only the shortfall.
        let width_difference = crate::scalar::scalar("3602879701896397/72057594037927936");
        let violations = differential_pair_width_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &width_difference,
        );
        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-width-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("below review threshold"))
        );
    }

    /// Detect unequal side minima even when both segments meet the width floor.
    #[test]
    fn differential_pair_width_reports_pair_side_imbalance() {
        let board = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [2.0, 0.0], 0.20, "F.Cu"),
            segment("USB_DM", [0.0, 0.3], [2.0, 0.3], 0.10, "F.Cu"),
        ]);

        let violations = differential_pair_width_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &crate::scalar::scalar("0.04"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("side-width delta"))
        );
    }

    /// Keep compliant or isolated sides clean and ignore pads and excluded layers.
    #[test]
    fn differential_pair_width_allows_balanced_missing_unsegmented_or_selected_out_pairs() {
        let balanced = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [2.0, 0.0], 0.10, "F.Cu"),
            segment("USB_DM", [0.0, 0.3], [2.0, 0.3], 0.11, "F.Cu"),
        ]);
        assert!(
            differential_pair_width_readiness(
                &balanced,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("0.04")
            )
            .is_empty()
        );

        let missing = board_with_copper(vec![segment(
            "USB_DP",
            [0.0, 0.0],
            [2.0, 0.0],
            0.10,
            "F.Cu",
        )]);
        assert!(
            differential_pair_width_readiness(
                &missing,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("0.04")
            )
            .is_empty()
        );

        let mut pad_feature = segment("USB_DP", [0.0, 0.0], [2.0, 0.0], 0.05, "F.Cu");
        pad_feature.kind = CopperKind::Pad;
        let unsegmented = board_with_copper(vec![pad_feature]);
        assert!(
            differential_pair_width_readiness(
                &unsegmented,
                &[],
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("0.04")
            )
            .is_empty()
        );

        let selected = vec!["B.Cu".to_string()];
        assert!(
            differential_pair_width_readiness(
                &balanced,
                &selected,
                &crate::scalar::scalar("0.08"),
                &crate::scalar::scalar("0.04")
            )
            .is_empty()
        );
    }

    /// Exercise 600 balanced width comparisons with no segment shortfalls.
    #[test]
    fn differential_pair_width_culls_large_balanced_pair_sets() {
        let mut copper = Vec::new();
        for index in 0..600 {
            let y = index as f64 * 0.4;
            copper.push(segment(
                &format!("PAIR{index}_DP"),
                [0.0, y],
                [2.0, y],
                0.10,
                "F.Cu",
            ));
            copper.push(segment(
                &format!("PAIR{index}_DM"),
                [0.0, y + 0.2],
                [2.0, y + 0.2],
                0.10,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);

        let violations = differential_pair_width_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.08"),
            &crate::scalar::scalar("0.02"),
        );

        assert!(
            violations.is_empty(),
            "balanced inferred pair width checks should stay linear in pair count"
        );
    }

    /// Two additional units of positive-side length exceed the half-unit allowance.
    #[test]
    fn differential_pair_skew_reports_mismatched_segment_lengths() {
        let board = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [4.0, 0.0], 0.10, "F.Cu"),
            segment("USB_DM", [0.0, 0.3], [2.0, 0.3], 0.10, "F.Cu"),
        ]);

        let violations =
            differential_pair_skew_readiness(&board, &[], &crate::scalar::scalar("0.50"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "differential-pair-skew-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("USB") && message.contains("skew"))
        );
    }

    /// Accept a small skew and skip missing or excluded sides.
    #[test]
    fn differential_pair_skew_allows_balanced_missing_unsegmented_or_selected_out_pairs() {
        let balanced = board_with_copper(vec![
            segment("USB_DP", [0.0, 0.0], [2.0, 0.0], 0.10, "F.Cu"),
            segment("USB_DM", [0.0, 0.3], [2.1, 0.3], 0.10, "F.Cu"),
        ]);
        assert!(
            differential_pair_skew_readiness(&balanced, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );

        let missing = board_with_copper(vec![segment(
            "USB_DP",
            [0.0, 0.0],
            [4.0, 0.0],
            0.10,
            "F.Cu",
        )]);
        assert!(
            differential_pair_skew_readiness(&missing, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );

        let selected = vec!["B.Cu".to_string()];
        assert!(
            differential_pair_skew_readiness(&balanced, &selected, &crate::scalar::scalar("0.50"))
                .is_empty()
        );
    }

    /// A long pad cannot add routed length to an otherwise balanced pair.
    #[test]
    fn differential_pair_skew_culls_non_segment_geometry() {
        let mut pad_feature = segment("USB_DP", [0.0, 0.0], [4.0, 0.0], 0.10, "F.Cu");
        pad_feature.kind = CopperKind::Pad;
        let board = board_with_copper(vec![
            pad_feature,
            segment("USB_DM", [0.0, 0.3], [0.5, 0.3], 0.10, "F.Cu"),
        ]);

        assert!(
            differential_pair_skew_readiness(&board, &[], &crate::scalar::scalar("0.50"))
                .is_empty()
        );
    }

    /// Accumulate 600 matching side totals without a skew warning.
    #[test]
    fn differential_pair_skew_culls_large_balanced_pair_sets() {
        let mut copper = Vec::new();
        for index in 0..600 {
            let y = index as f64 * 0.4;
            copper.push(segment(
                &format!("PAIR{index}_DP"),
                [0.0, y],
                [2.0, y],
                0.10,
                "F.Cu",
            ));
            copper.push(segment(
                &format!("PAIR{index}_DM"),
                [0.0, y + 0.2],
                [2.0, y + 0.2],
                0.10,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);

        let violations =
            differential_pair_skew_readiness(&board, &[], &crate::scalar::scalar("0.10"));

        assert!(
            violations.is_empty(),
            "balanced inferred pair skew checks should stay linear in pair count"
        );
    }

    /// Collapse neighboring segments to one same-layer warning for two pair names.
    #[test]
    fn differential_pair_to_pair_spacing_reports_crowded_pairs() {
        let board = board_with_copper(vec![
            segment("USB1_DP", [0.0, 0.00], [2.0, 0.00], 0.10, "F.Cu"),
            segment("USB1_DM", [0.0, 0.20], [2.0, 0.20], 0.10, "F.Cu"),
            segment("USB2_DP", [0.0, 0.42], [2.0, 0.42], 0.10, "F.Cu"),
            segment("USB2_DM", [0.0, 0.62], [2.0, 0.62], 0.10, "F.Cu"),
        ]);

        let violations = differential_pair_to_pair_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "differential-pair-to-pair-spacing-readiness"
        );
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("USB1") && message.contains("USB2"))
        );
    }

    /// Exclude same-pair, distant, unnamed-pair and cross-layer candidates.
    #[test]
    fn differential_pair_to_pair_spacing_allows_same_pair_distant_unpaired_or_other_layer() {
        let board = board_with_copper(vec![
            segment("USB1_DP", [0.0, 0.00], [2.0, 0.00], 0.10, "F.Cu"),
            segment("USB1_DM", [0.0, 0.20], [2.0, 0.20], 0.10, "F.Cu"),
            segment("USB2_DP", [0.0, 2.00], [2.0, 2.00], 0.10, "F.Cu"),
            segment("USB2_DM", [0.0, 2.20], [2.0, 2.20], 0.10, "F.Cu"),
            segment("GPIO", [0.0, 0.35], [2.0, 0.35], 0.10, "F.Cu"),
            segment("USB3_DP", [0.0, 0.38], [2.0, 0.38], 0.10, "B.Cu"),
        ]);

        assert!(
            differential_pair_to_pair_spacing_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
    }

    /// Restrict pair spacing to selected copper before searching for neighbors.
    #[test]
    fn differential_pair_to_pair_spacing_respects_selected_layers() {
        let board = board_with_copper(vec![
            segment("USB1_DP", [0.0, 0.00], [2.0, 0.00], 0.10, "F.Cu"),
            segment("USB2_DP", [0.0, 0.20], [2.0, 0.20], 0.10, "F.Cu"),
        ]);

        let selected = vec!["B.Cu".to_string()];

        assert!(
            differential_pair_to_pair_spacing_readiness(
                &board,
                &selected,
                &crate::scalar::scalar("0.30")
            )
            .is_empty()
        );
    }

    /// Keep the 800-segment sparse search within its two-second gate.
    #[test]
    fn differential_pair_to_pair_spacing_culls_large_sparse_pair_fields() {
        let mut copper = Vec::new();
        for index in 0..800 {
            let x = index as f64 * 2.0;
            copper.push(segment(
                &format!("PAIR{index}_DP"),
                [x, 0.0],
                [x + 0.5, 0.0],
                0.10,
                "F.Cu",
            ));
        }
        let board = board_with_copper(copper);

        let started = std::time::Instant::now();
        let violations = differential_pair_to_pair_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.20"),
        );
        let elapsed = started.elapsed();

        assert!(
            violations.is_empty(),
            "pair-to-pair checks should cull distant pair features by bounds"
        );
        assert!(
            elapsed < std::time::Duration::from_secs(2),
            "sparse pair-to-pair field should stay in the spatial-index fast path, took {elapsed:?}"
        );
    }

    /// Preserve input order on a copper-only board without an outline.
    fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper,
            drills: Vec::new(),
            board_outline: None,
            panel_features: None,
        }
    }

    /// Build a nondegenerate binary64 stroke fixture with midpoint report anchor.
    fn segment(
        net: &str,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
        layer: &str,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Segment,
            location: [
                crate::geometry::exact_real((start[0] + end[0]) / 2.0),
                crate::geometry::exact_real((start[1] + end[1]) / 2.0),
            ],
            region: polygons_to_profile(
                vec![line_polygon(start, end, width).expect("test segment should be valid")],
                Some(LayerMetadata {
                    name: layer.to_string(),
                }),
            ),
        }
    }

    /// Give a via an exact binary64 center and a 32-sided circular display proxy.
    fn via(net: &str, location: [f64; 2], diameter: f64, layer: &str) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Via,
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            region: polygons_to_profile(
                vec![circle_polygon(location, diameter / 2.0, 32)],
                Some(LayerMetadata {
                    name: layer.to_string(),
                }),
            ),
        }
    }
}
