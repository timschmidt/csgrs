//! Net-class policy expansion helpers.
//!
//! The checks operate on flat `NetClassConfig` records, but rule decks benefit
//! from named base classes for repeated electrical and manufacturing policy.
//! Check implementations consume resolved policy without knowing how JSON
//! inheritance is represented.

use std::collections::BTreeMap;

use crate::constraint_policy::NetClassConfig;
use crate::report::{Severity, Violation};

/// Resolved net-class policy plus non-fatal configuration diagnostics.
#[derive(Debug, Default)]
pub(super) struct NetClassResolution {
    /// Net classes after parent constraint fields have been applied.
    pub(super) classes: Vec<NetClassConfig>,
    /// Non-fatal rule-deck diagnostics found while resolving inheritance.
    pub(super) violations: Vec<Violation>,
}

/// Resolve `extends` relationships into flat net-class records.
///
/// Keep declaration order and local selectors. Trim case-sensitive class and
/// parent names, ignore blanks and resolve duplicates to the last declaration.
/// Explicit values (including `false`) win, then the first available parent
/// default in `extends` order. Warn about duplicate names, missing parents,
/// conflicting defaults and each cyclic group. Ignore every edge within a
/// cyclic group while retaining external defaults for its individual members.
pub(super) fn resolve_net_classes(net_classes: &[NetClassConfig]) -> NetClassResolution {
    let mut name_to_index = BTreeMap::<&str, usize>::new();
    let mut violations = Vec::new();
    let mut duplicate_names = 0_usize;
    for (index, class) in net_classes.iter().enumerate() {
        let name = class.name.trim();
        if name.is_empty() {
            continue;
        }
        if name_to_index.insert(name, index).is_some() {
            duplicate_names += 1;
            violations.push(net_class_violation(format!(
                "net class {name} is declared more than once; inheritance uses the last declaration"
            )));
        }
    }

    let mut classes = net_classes.to_vec();
    let mut missing_parent_count = 0;
    let mut cycle_count = 0;
    let mut precedence_conflict_count = 0;
    let extended = net_classes
        .iter()
        .filter(|class| !class.extends.is_empty())
        .count();
    if extended != 0 {
        let mut parents = vec![Vec::new(); net_classes.len()];
        for (index, class) in net_classes.iter().enumerate() {
            for name in class
                .extends
                .iter()
                .map(|name| name.trim())
                .filter(|name| !name.is_empty())
            {
                if let Some(&parent) = name_to_index.get(name) {
                    parents[index].push(parent);
                } else {
                    missing_parent_count += 1;
                    violations.push(net_class_violation(format!(
                        "net class {} extends missing parent {name}",
                        class_label(class)
                    )));
                }
            }
        }
        visit_parent_groups(&parents, |members, groups| {
            if members.len() > 1 || parents[members[0]].contains(&members[0]) {
                let mut names = members
                    .iter()
                    .map(|&i| class_label(&net_classes[i]))
                    .collect::<Vec<_>>();
                names.sort_unstable();
                cycle_count += 1;
                violations.push(net_class_violation(format!(
                    "net class inheritance cycle detected among {}",
                    names.join(", ")
                )));
            }
            for &index in members {
                for &parent in &parents[index] {
                    if groups[index] == groups[parent] {
                        continue;
                    }
                    let [child, base] = classes
                        .get_disjoint_mut([index, parent])
                        .expect("external parent is a distinct declaration");
                    precedence_conflict_count += report_precedence_conflicts(
                        &net_classes[index],
                        child,
                        base,
                        &mut violations,
                    );
                    inherit_unset_constraints(child, base);
                }
            }
        });
    }
    log::trace!(
        "net-class inheritance resolution: classes={} named={} extended={} duplicate_names={} missing_parents={} cycles={} precedence_conflicts={} violations={}",
        net_classes.len(),
        name_to_index.len(),
        extended,
        duplicate_names,
        missing_parent_count,
        cycle_count,
        precedence_conflict_count,
        violations.len()
    );
    NetClassResolution {
        classes,
        violations,
    }
}

/// Visit each strongly connected component after all of its external parents.
/// Tarjan's active suffix holds discovered classes without a final group.
/// The explicit DFS stack stores the next parent slot per frame, so a deep
/// rule deck uses linear heap space and constant call stack. The callback
/// receives the member indices and a group label for each resolved index.
fn visit_parent_groups(parents: &[Vec<usize>], mut visit: impl FnMut(&[usize], &[usize])) {
    let mut discovery = vec![usize::MAX; parents.len()];
    let mut low = vec![0; parents.len()];
    let mut groups = vec![usize::MAX; parents.len()];
    let mut active = Vec::new();
    let mut frames = Vec::new();
    let mut next = 0;
    for root in 0..parents.len() {
        if discovery[root] != usize::MAX {
            continue;
        }
        frames.push((root, 0));
        while let Some((node, slot)) = frames.last_mut() {
            let node = *node;
            if *slot == 0 {
                discovery[node] = next;
                low[node] = next;
                next += 1;
                active.push(node);
            }
            if let Some(&parent) = parents[node].get(*slot) {
                *slot += 1;
                if discovery[parent] == usize::MAX {
                    frames.push((parent, 0));
                } else if groups[parent] == usize::MAX {
                    low[node] = low[node].min(discovery[parent]);
                }
                continue;
            }
            frames.pop();
            if low[node] == discovery[node] {
                let start = active
                    .iter()
                    .rposition(|&i| i == node)
                    .expect("component root is active");
                for &member in &active[start..] {
                    groups[member] = node;
                }
                visit(&active[start..], &groups);
                active.truncate(start);
            }
            if let Some(&(child, _)) = frames.last() {
                low[child] = low[child].min(low[node]);
            }
        }
    }
}

/// Count and warn on differing parent defaults for fields the child left
/// unset. Field equality here compares policy values, without proving
/// mathematical inequality of distinct scalar expressions.
fn report_precedence_conflicts(
    original_child: &NetClassConfig,
    current_child: &NetClassConfig,
    parent: &NetClassConfig,
    violations: &mut Vec<Violation>,
) -> usize {
    let mut count = 0_usize;
    let child_label = class_label(original_child);
    let parent_label = class_label(parent);

    /// Retain the earlier default and identify the later source of disagreement.
    macro_rules! conflict {
        ($field:ident) => {
            if original_child.$field.is_none() {
                let current_value = &current_child.$field;
                let parent_value = &parent.$field;
                if current_value.is_some()
                    && parent_value.is_some()
                    && current_value != parent_value
                {
                    count += 1;
                    violations.push(precedence_conflict_violation(
                        &child_label,
                        &parent_label,
                        stringify!($field),
                        &format!("{:?}", current_value),
                        &format!("{:?}", parent_value),
                    ));
                }
            }
        };
    }

    conflict!(min_width);
    conflict!(min_clearance);
    conflict!(max_layer_count);
    conflict!(min_via_count);
    conflict!(min_current_width);
    conflict!(min_voltage_clearance);
    conflict!(requires_reference_plane);
    conflict!(requires_impedance_control);
    conflict!(target_impedance_ohms);
    conflict!(impedance_tolerance_ohms);
    conflict!(differential_pair);
    conflict!(differential_role);
    conflict!(min_pair_spacing);
    conflict!(max_pair_spacing);
    conflict!(max_length);
    conflict!(max_pair_skew);
    conflict!(max_via_count);
    conflict!(preferred_via_land_diameter);
    conflict!(preferred_via_drill_diameter);
    conflict!(preferred_via_style);

    count
}

/// Apply only missing constraint values. Keep identity, parent list and copper selectors local.
fn inherit_unset_constraints(child: &mut NetClassConfig, parent: &NetClassConfig) {
    child.min_width = child.min_width.clone().or_else(|| parent.min_width.clone());
    child.min_clearance = child
        .min_clearance
        .clone()
        .or_else(|| parent.min_clearance.clone());
    child.max_layer_count = child.max_layer_count.or(parent.max_layer_count);
    child.min_via_count = child.min_via_count.or(parent.min_via_count);
    child.min_current_width = child
        .min_current_width
        .clone()
        .or_else(|| parent.min_current_width.clone());
    child.min_voltage_clearance = child
        .min_voltage_clearance
        .clone()
        .or_else(|| parent.min_voltage_clearance.clone());
    child.requires_reference_plane = child
        .requires_reference_plane
        .or(parent.requires_reference_plane);
    child.requires_impedance_control = child
        .requires_impedance_control
        .or(parent.requires_impedance_control);
    child.target_impedance_ohms = child
        .target_impedance_ohms
        .clone()
        .or_else(|| parent.target_impedance_ohms.clone());
    child.impedance_tolerance_ohms = child
        .impedance_tolerance_ohms
        .clone()
        .or_else(|| parent.impedance_tolerance_ohms.clone());
    child.differential_pair = child
        .differential_pair
        .clone()
        .or_else(|| parent.differential_pair.clone());
    child.differential_role = child.differential_role.or(parent.differential_role);
    child.min_pair_spacing = child
        .min_pair_spacing
        .clone()
        .or_else(|| parent.min_pair_spacing.clone());
    child.max_pair_spacing = child
        .max_pair_spacing
        .clone()
        .or_else(|| parent.max_pair_spacing.clone());
    child.max_length = child
        .max_length
        .clone()
        .or_else(|| parent.max_length.clone());
    child.max_pair_skew = child
        .max_pair_skew
        .clone()
        .or_else(|| parent.max_pair_skew.clone());
    child.max_via_count = child.max_via_count.or(parent.max_via_count);
    child.preferred_via_land_diameter = child
        .preferred_via_land_diameter
        .clone()
        .or_else(|| parent.preferred_via_land_diameter.clone());
    child.preferred_via_drill_diameter = child
        .preferred_via_drill_diameter
        .clone()
        .or_else(|| parent.preferred_via_drill_diameter.clone());
    child.preferred_via_style = child
        .preferred_via_style
        .clone()
        .or_else(|| parent.preferred_via_style.clone());
}

/// Include both candidate values and the losing parent in a configuration warning.
fn precedence_conflict_violation(
    child: &str,
    parent: &str,
    field: &str,
    kept: &str,
    parent_value: &str,
) -> Violation {
    net_class_violation(format!(
        "net class {child} has conflicting inherited {field}; keeping earlier value {kept} instead of parent {parent} value {parent_value}"
    ))
}

/// Mark inheritance diagnostics as configuration warnings without physical locations.
fn net_class_violation(message: String) -> Violation {
    Violation::new(
        "net-constraint-readiness",
        Severity::Warning,
        vec!["net-class:config".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(message),
    )
}

/// Use the trimmed declaration name, falling back to `unnamed` for blank labels.
fn class_label(class: &NetClassConfig) -> String {
    if class.name.trim().is_empty() {
        "unnamed".to_string()
    } else {
        class.name.trim().to_string()
    }
}

/// Regression decks for policy expansion, precedence and invalid parent graphs.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint_policy::NetClassRegionConfig;

    /// Keep explicit overrides and local selectors while filling unset constraints.
    #[test]
    fn child_inherits_unset_constraint_fields_without_parent_selectors() {
        let classes = vec![
            NetClassConfig {
                name: "base".to_string(),
                nets: vec!["SHOULD_NOT_MATCH".to_string()],
                regions: vec![NetClassRegionConfig {
                    name: "parent-region".to_string(),
                    min_x: Some(crate::scalar::scalar("0.0")),
                    min_y: Some(crate::scalar::scalar("0.0")),
                    max_x: Some(crate::scalar::scalar("1.0")),
                    max_y: Some(crate::scalar::scalar("1.0")),
                    ..NetClassRegionConfig::default()
                }],
                min_width: Some(crate::scalar::scalar("0.25")),
                min_clearance: Some(crate::scalar::scalar("0.40")),
                requires_reference_plane: Some(true),
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "child".to_string(),
                extends: vec!["base".to_string()],
                nets: vec!["SIG".to_string()],
                min_width: Some(crate::scalar::scalar("0.30")),
                ..NetClassConfig::default()
            },
        ];

        let resolution = resolve_net_classes(&classes);

        assert!(resolution.violations.is_empty());
        assert_eq!(resolution.classes[1].nets, vec!["SIG"]);
        assert!(resolution.classes[1].regions.is_empty());
        assert_eq!(
            resolution.classes[1].min_width,
            Some(crate::scalar::scalar("0.30"))
        );
        assert_eq!(
            resolution.classes[1].min_clearance,
            Some(crate::scalar::scalar("0.40"))
        );
        assert_eq!(resolution.classes[1].requires_reference_plane, Some(true));
    }

    /// Cross edges to an active sibling merge cycles. A self-loop on a
    /// dependent class is separate and cannot suppress its external parent.
    #[test]
    fn overlapping_cycles_keep_external_children() {
        let deck = [
            ("root", vec!["left", "right"]),
            ("left", vec!["root"]),
            ("right", vec!["left"]),
            ("child", vec!["child", "right"]),
        ]
        .map(|(name, parents)| NetClassConfig {
            name: name.into(),
            extends: parents.into_iter().map(String::from).collect(),
            max_layer_count: (name == "right").then_some(3),
            ..Default::default()
        });
        let resolved = resolve_net_classes(&deck);
        assert_eq!(resolved.violations.len(), 2);
        assert_eq!(
            resolved
                .classes
                .iter()
                .map(|class| class.max_layer_count)
                .collect::<Vec<_>>(),
            [None, None, Some(3), Some(3)]
        );
    }

    /// Bound call stack use even when the first declaration depends on the last.
    #[test]
    fn deep_inheritance_reaches_the_last_default() {
        let classes = (0..4096)
            .map(|i| NetClassConfig {
                name: i.to_string(),
                extends: if i == 4095 {
                    vec![]
                } else {
                    vec![(i + 1).to_string()]
                },
                max_layer_count: (i == 4095).then_some(4),
                ..Default::default()
            })
            .collect::<Vec<_>>();
        let resolved = resolve_net_classes(&classes);
        assert!(resolved.violations.is_empty());
        assert!(
            resolved
                .classes
                .iter()
                .all(|c| c.max_layer_count == Some(4))
        );
    }

    /// Cyclic edges contribute no defaults, even when a member has a valid base.
    #[test]
    fn cycle_members_keep_only_external_defaults_in_either_order() {
        let a = NetClassConfig {
            name: "a".into(),
            extends: vec!["b".into(), "base".into()],
            requires_reference_plane: Some(false),
            ..Default::default()
        };
        let b = NetClassConfig {
            name: "b".into(),
            extends: vec!["a".into()],
            max_layer_count: Some(3),
            ..Default::default()
        };
        let base = NetClassConfig {
            name: "base".into(),
            requires_reference_plane: Some(true),
            min_via_count: Some(2),
            ..Default::default()
        };
        for deck in [
            [a.clone(), b.clone(), base.clone()],
            [b.clone(), a.clone(), base],
        ] {
            let result = resolve_net_classes(&deck);
            assert_eq!(result.violations.len(), 1);
            for class in result.classes {
                match class.name.as_str() {
                    "a" => {
                        assert_eq!(class.min_via_count, Some(2));
                        assert_eq!(class.requires_reference_plane, Some(false));
                        assert_eq!(class.max_layer_count, None);
                    }
                    "b" => {
                        assert_eq!(class.max_layer_count, b.max_layer_count);
                        assert_eq!(class.min_via_count, None);
                        assert_eq!(class.requires_reference_plane, None);
                    }
                    _ => {}
                }
            }
        }
    }

    /// Report both a missing parent and a cycle in one deck.
    #[test]
    fn missing_parent_and_cycles_are_nonfatal_warnings() {
        let classes = vec![
            NetClassConfig {
                name: "a".to_string(),
                extends: vec!["b".to_string(), "missing".to_string()],
                min_width: Some(crate::scalar::scalar("0.2")),
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "b".to_string(),
                extends: vec!["a".to_string()],
                min_clearance: Some(crate::scalar::scalar("0.3")),
                ..NetClassConfig::default()
            },
        ];

        let resolution = resolve_net_classes(&classes);
        let messages = resolution
            .violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert!(
            messages
                .iter()
                .any(|message| message.contains("missing parent"))
        );
        assert!(
            messages
                .iter()
                .any(|message| message.contains("inheritance cycle"))
        );
    }

    /// Report inherited conflicts but suppress them for explicit child choices.
    #[test]
    fn conflicting_parent_defaults_are_reported_with_first_parent_precedence() {
        let classes = vec![
            NetClassConfig {
                name: "slow".to_string(),
                min_width: Some(crate::scalar::scalar("0.20")),
                min_clearance: Some(crate::scalar::scalar("0.30")),
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "fast".to_string(),
                min_width: Some(crate::scalar::scalar("0.25")),
                min_clearance: Some(crate::scalar::scalar("0.30")),
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "child".to_string(),
                extends: vec!["slow".to_string(), "fast".to_string()],
                nets: vec!["SIG".to_string()],
                ..NetClassConfig::default()
            },
            NetClassConfig {
                name: "explicit-child".to_string(),
                extends: vec!["slow".to_string(), "fast".to_string()],
                nets: vec!["EXPLICIT".to_string()],
                min_width: Some(crate::scalar::scalar("0.30")),
                ..NetClassConfig::default()
            },
        ];

        let resolution = resolve_net_classes(&classes);
        let messages = resolution
            .violations
            .iter()
            .filter_map(|violation| violation.message.as_deref())
            .collect::<Vec<_>>();

        assert_eq!(
            resolution.classes[2].min_width,
            Some(crate::scalar::scalar("0.20"))
        );
        assert_eq!(
            resolution.classes[3].min_width,
            Some(crate::scalar::scalar("0.30"))
        );
        assert_eq!(
            messages
                .iter()
                .filter(|message| message.contains("conflicting inherited min_width"))
                .count(),
            1
        );
    }
}
