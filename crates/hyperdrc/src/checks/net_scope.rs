//! Net-class selector and region-scope helpers.
//!
//! Net classes combine name/pattern selectors with optional rectangular
//! geometry windows. Keeping those selector semantics out of the constraint
//! predicates lets the checks stay focused on electrical/manufacturing policy.

use crate::Scalar;
use crate::constraint_policy::{NetClassConfig, NetClassRegionConfig};
use crate::kicad::CopperFeature;
use crate::report::{Severity, Violation};

/// Return all matching class indexes in declaration order, including
/// overlapping classes. Unnamed features match none. Propagate unresolved
/// scope decisions instead of publishing a partial list.
pub(super) fn matching_class_indexes_for_feature(
    net_classes: &[NetClassConfig],
    feature: &CopperFeature,
) -> Result<Vec<usize>, crate::PcbGeometryUncertainty> {
    class_memberships(net_classes, feature)
        .filter_map(|(index, selection)| selection.map(|hit| hit.then_some(index)).transpose())
        .collect()
}

/// Evaluate the windows of each name-matched class in declaration order.
/// Keep the class index on refusal so independent classes can still be
/// checked. A consumer aggregating across matches must invalidate every
/// result that depends on an undecided membership.
pub(super) fn class_memberships<'a>(
    net_classes: &'a [NetClassConfig],
    feature: &'a CopperFeature,
) -> impl Iterator<Item = (usize, Result<bool, crate::PcbGeometryUncertainty>)> + 'a {
    feature.net.as_deref().into_iter().flat_map(move |net| {
        net_classes
            .iter()
            .enumerate()
            .filter(move |(_, class)| class_matches_net(class, net))
            .map(move |(index, class)| (index, class_matches_feature_region(class, feature)))
    })
}

/// Visit all windows, including those without matching features. Missing or
/// inverted bounds generate configuration warnings. An undecided comparison
/// produces a geometry uncertainty and leaves other windows eligible.
pub(super) fn net_class_region_diagnostics(net_classes: &[NetClassConfig]) -> Vec<Violation> {
    let mut violations = Vec::new();
    let mut invalid_regions = 0_usize;
    for class in net_classes {
        for (index, region) in class.regions.iter().enumerate() {
            let Some(bounds) = crate::checks::geometry_result_for_check(
                region_bounds(region),
                "net-constraint-readiness",
                &["net-class:config"],
                &mut violations,
            ) else {
                continue;
            };
            if bounds.is_none() {
                invalid_regions += 1;
                violations.push(Violation::new(
                    "net-constraint-readiness",
                    Severity::Warning,
                    vec!["net-class:config".to_string()],
                    None,
                    Vec::new(),
                    Vec::new(),
                    Some(format!(
                        "net class {} region {} is invalid; min_x/min_y/max_x/max_y must be finite and ordered",
                        class_label(class),
                        region_label(region, index)
                    )),
                ));
            }
        }
    }

    if invalid_regions > 0 {
        log::trace!(
            "net-class region scoping diagnostics: classes={} invalid_regions={} violations={}",
            net_classes.len(),
            invalid_regions,
            violations.len()
        );
    }
    violations
}

/// Match any literal or pattern selector case-sensitively. Empty lists select no net.
pub(super) fn class_matches_net(class: &NetClassConfig, net: &str) -> bool {
    class.nets.iter().any(|candidate| candidate == net)
        || class
            .net_patterns
            .iter()
            .any(|pattern| matches_pattern(pattern, net))
}

/// Treat only the first asterisk as a separator. Prefix and suffix tests are
/// independent and can overlap. With no asterisk the entire name must match.
fn matches_pattern(pattern: &str, net: &str) -> bool {
    match pattern.split_once('*') {
        Some((prefix, suffix)) => net.starts_with(prefix) && net.ends_with(suffix),
        None => pattern == net,
    }
}

/// An unscoped class needs no geometry. Otherwise test closed windows against
/// the feature anchor. A later hit resolves earlier containment uncertainty.
/// A bound-order or retained-source failure propagates immediately.
fn class_matches_feature_region(
    class: &NetClassConfig,
    feature: &CopperFeature,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    if class.regions.is_empty() {
        return Ok(true);
    }

    // This is an orthogonal range query over parsed feature anchors. A linear
    // scan is appropriate because rule decks usually contain only a handful of
    // class regions; this is not a k-d-tree index.
    let mut uncertainty = None;
    for region in &class.regions {
        let Some(bounds) = region_bounds(region)? else {
            continue;
        };
        if !region.layers.is_empty()
            && !region
                .layers
                .iter()
                .any(|layer| layer.trim() == feature.layer)
        {
            continue;
        }
        feature.region.ensure_exact_geometry("net-class-region")?;
        match bounds.contains(&feature.location) {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(error) => uncertainty = Some(error),
        }
    }
    uncertainty.map_or(Ok(false), Err)
}

/// Trim the class name for diagnostics and substitute `unnamed` for blank input.
fn class_label(class: &NetClassConfig) -> &str {
    if class.name.trim().is_empty() {
        "unnamed"
    } else {
        class.name.trim()
    }
}

/// Show a trimmed window name or its zero-based index when blank.
fn region_label(region: &NetClassRegionConfig, index: usize) -> String {
    if region.name.trim().is_empty() {
        format!("#{index}")
    } else {
        region.name.trim().to_string()
    }
}

#[derive(Clone, Debug)]
/// Closed rectangular anchor window in native board coordinates.
struct RegionBounds {
    /// Lower X limit, inclusive.
    min_x: Scalar,
    /// Lower Y limit, inclusive.
    min_y: Scalar,
    /// Upper X limit, inclusive.
    max_x: Scalar,
    /// Upper Y limit, inclusive.
    max_y: Scalar,
}

impl RegionBounds {
    /// A single strict exclusion proves absence even after an undecided
    /// inequality. Require all four comparisons to certify membership.
    fn contains(&self, point: &[Scalar; 2]) -> Result<bool, crate::PcbGeometryUncertainty> {
        let mut uncertainty = None;
        for (lower, value, upper) in [
            (&self.min_x, &point[0], &self.max_x),
            (&self.min_y, &point[1], &self.max_y),
        ] {
            for (left, right) in [(lower, value), (value, upper)] {
                match crate::scalar::try_compare(left, right) {
                    Ok(std::cmp::Ordering::Greater) => return Ok(false),
                    Ok(_) => {}
                    Err(error) => uncertainty = Some(error),
                }
            }
        }
        uncertainty.map_or(Ok(true), Err)
    }
}

/// Require four ordered coordinates. Equal limits admit a line or point window.
/// Incomplete or inverted windows return `None`. Unresolved order is an error.
fn region_bounds(
    region: &NetClassRegionConfig,
) -> Result<Option<RegionBounds>, crate::PcbGeometryUncertainty> {
    let (Some(min_x), Some(min_y), Some(max_x), Some(max_y)) =
        (&region.min_x, &region.min_y, &region.max_x, &region.max_y)
    else {
        return Ok(None);
    };
    let bounds = RegionBounds {
        min_x: min_x.clone(),
        min_y: min_y.clone(),
        max_x: max_x.clone(),
        max_y: max_y.clone(),
    };
    Ok(
        (!crate::scalar::try_compare(&bounds.min_x, &bounds.max_x)?.is_gt()
            && !crate::scalar::try_compare(&bounds.min_y, &bounds.max_y)?.is_gt())
        .then_some(bounds),
    )
}

#[cfg(test)]
/// Verify selector composition, source precision and budget recovery.
mod tests {
    use super::*;
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::kicad::CopperKind;

    /// The matcher uses independent case-sensitive tests on the first asterisk's two sides.
    #[test]
    fn pattern_selectors_preserve_literal_suffixes_and_overlapping_ends() {
        assert!(matches_pattern("USB*B", "USB"));
        assert!(matches_pattern("USB*", "USB"));
        assert!(matches_pattern("*", "SIG"));
        assert!(matches_pattern("A*B*C", "AB*C"));
        assert!(!matches_pattern("A*B*C", "ABC"));
        assert!(!matches_pattern("USB*", "usb_dp"));
        assert!(!matches_pattern("USB", "USB_DP"));
    }

    /// A separate exclusion or a later match can settle an unresolved comparison.
    #[test]
    fn independent_window_evidence_resolves_uncertain_edges() {
        let zero = crate::test_support::terminal_zero(Scalar::zero());
        let mut f = feature("F.Cu", "SIG", [0., 0.]);
        f.location[0] = zero;
        let window = NetClassRegionConfig {
            min_x: Some(Scalar::zero()),
            max_x: Some(Scalar::one()),
            min_y: Some(Scalar::zero()),
            max_y: Some(Scalar::zero()),
            ..Default::default()
        };
        let mut class = NetClassConfig {
            nets: vec!["SIG".into()],
            regions: vec![window.clone()],
            ..Default::default()
        };
        assert!(class_matches_feature_region(&class, &f).is_err());
        f.location[1] = Scalar::one();
        assert!(!class_matches_feature_region(&class, &f).unwrap());
        f.location[1] = Scalar::zero();
        class.regions.push(NetClassRegionConfig {
            min_x: Some(Scalar::from(-1)),
            ..window
        });
        assert!(class_matches_feature_region(&class, &f).unwrap());
    }

    /// Combine literal names with rectangle and layer selectors, keeping both matches.
    #[test]
    fn feature_matches_unscoped_or_in_region_class_only() {
        let classes = vec![
            NetClassConfig {
                name: "all sig".to_string(),
                nets: vec!["SIG".to_string()],
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "front-end sig".to_string(),
                nets: vec!["SIG".to_string()],
                regions: vec![NetClassRegionConfig {
                    name: "front-end".to_string(),
                    min_x: Some(crate::scalar::scalar("0.0")),
                    min_y: Some(crate::scalar::scalar("0.0")),
                    max_x: Some(crate::scalar::scalar("2.0")),
                    max_y: Some(crate::scalar::scalar("2.0")),
                    layers: vec!["F.Cu".to_string()],
                }],
                ..NetClassConfig::default()
            },
        ];
        let inside = feature("F.Cu", "SIG", [1.0, 1.0]);
        let outside = feature("F.Cu", "SIG", [3.0, 1.0]);
        let wrong_layer = feature("B.Cu", "SIG", [1.0, 1.0]);

        assert_eq!(
            matching_class_indexes_for_feature(&classes, &inside).unwrap(),
            vec![0, 1]
        );
        assert_eq!(
            matching_class_indexes_for_feature(&classes, &outside).unwrap(),
            vec![0]
        );
        assert_eq!(
            matching_class_indexes_for_feature(&classes, &wrong_layer).unwrap(),
            vec![0]
        );
    }

    /// Reject reversed X limits even when the name and Y coordinate match.
    #[test]
    fn invalid_regions_are_diagnostics_and_do_not_match() {
        let classes = vec![NetClassConfig {
            name: "bad region".to_string(),
            nets: vec!["SIG".to_string()],
            regions: vec![NetClassRegionConfig {
                min_x: Some(crate::scalar::scalar("2.0")),
                min_y: Some(crate::scalar::scalar("0.0")),
                max_x: Some(crate::scalar::scalar("1.0")),
                max_y: Some(crate::scalar::scalar("2.0")),
                ..NetClassRegionConfig::default()
            }],
            ..NetClassConfig::default()
        }];
        let feature = feature("F.Cu", "SIG", [1.0, 1.0]);

        assert!(
            matching_class_indexes_for_feature(&classes, &feature)
                .unwrap()
                .is_empty()
        );
        assert_eq!(net_class_region_diagnostics(&classes).len(), 1);
    }

    /// Separate center, boundary and exterior points at subnormal and huge scales.
    #[test]
    fn native_windows_distinguish_exact_anchors_beyond_float_resolution() {
        for center in ["0.10000000000000000000001", "1e-400", "1e400"] {
            let center = crate::scalar::scalar(center);
            let radius = crate::scalar::scalar("1e-401");
            let classes = vec![NetClassConfig {
                nets: vec!["SIG".into()],
                regions: vec![NetClassRegionConfig {
                    min_x: Some(&center - &radius),
                    max_x: Some(&center + &radius),
                    min_y: Some(Scalar::from(-1)),
                    max_y: Some(Scalar::one()),
                    ..NetClassRegionConfig::default()
                }],
                ..NetClassConfig::default()
            }];
            let mut feature = feature("F.Cu", "SIG", [0.0, 0.0]);
            for (offset, expected) in [
                (Scalar::zero(), vec![0]),
                (radius.clone(), vec![0]),
                (Scalar::from(2) * &radius, vec![]),
            ] {
                feature.location = [&center + offset, Scalar::zero()];
                feature.region = crate::PcbRegion::new(
                    crate::geometry::rectangle_region(
                        &feature.location,
                        &[Scalar::one(), Scalar::one()],
                        &Scalar::zero(),
                    )
                    .unwrap(),
                    None,
                );
                assert_eq!(
                    matching_class_indexes_for_feature(&classes, &feature).unwrap(),
                    expected
                );
            }
        }
    }

    /// Reject a denied window comparison, then retry at the included lower corner.
    #[test]
    fn exhausted_window_queries_do_not_become_a_non_match() {
        let classes = vec![NetClassConfig {
            nets: vec!["SIG".into()],
            regions: vec![NetClassRegionConfig {
                min_x: Some(Scalar::zero()),
                max_x: Some(Scalar::one()),
                min_y: Some(Scalar::zero()),
                max_y: Some(Scalar::one()),
                ..NetClassRegionConfig::default()
            }],
            ..NetClassConfig::default()
        }];
        let feature = feature("F.Cu", "SIG", [0.0, 0.0]);
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                assert!(matching_class_indexes_for_feature(&classes, &feature).is_err());
                assert_eq!(
                    net_class_region_diagnostics(&classes)[0].check(),
                    "geometry-uncertainty"
                );
            },
        );
        assert!(denied.result.is_err());
        assert_eq!(
            matching_class_indexes_for_feature(&classes, &feature).unwrap(),
            vec![0]
        );
    }

    /// Build a small segment fixture with the supplied anchor and exact layer name.
    fn feature(layer: &str, net: &str, location: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Segment,
            region: polygons_to_profile(vec![rect_polygon(location, [0.2, 0.2], 0.0)], None),
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
        }
    }
}
