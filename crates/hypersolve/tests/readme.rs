//! Compare the published guide with the runnable example and the package manifest.

/// Guide under test, embedded so the same checks run on filesystem-free targets.
const README: &str = include_str!("../README.md");
/// Source of the example between the README quick-start markers.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the trimmed Rust code block with the checked-in example body.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let start = "<!-- quickstart:start -->\n```rust\n";
    let end = "\n```\n<!-- quickstart:end -->";
    let block = README
        .split_once(start)
        .expect("README must contain the quick-start start marker")
        .1
        .split_once(end)
        .expect("README must contain the quick-start end marker")
        .0;
    assert_eq!(block.trim(), QUICKSTART.trim());
}

/// Require the published version and guide sections expected by readers.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(README.contains(env!("CARGO_PKG_VERSION")));
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Guarantees and boundaries",
        "## Feature flags",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(README.contains(heading), "missing {heading}");
    }
}

/// Every opt-in feature has one row naming the other local features it enables
/// directly. Dependency-crate features and weak forwarding are outside that column.
#[test]
fn feature_guide_matches_the_manifest() {
    use std::collections::{BTreeMap, BTreeSet};

    let manifest: toml::Table = include_str!("../Cargo.toml").parse().unwrap();
    let features = manifest["features"].as_table().unwrap();
    assert!(
        features["default"].as_array().unwrap().is_empty(),
        "the feature guide describes an opt-in configuration"
    );
    let mut declared = BTreeMap::new();
    for (name, entries) in features
        .iter()
        .filter(|(name, _)| name.as_str() != "default")
    {
        let local: BTreeSet<_> = entries
            .as_array()
            .unwrap()
            .iter()
            .map(|value| value.as_str().unwrap())
            .filter(|key| features.contains_key(*key))
            .collect();
        declared.insert(name.as_str(), local);
    }
    let section = README
        .split_once("## Feature flags\n")
        .unwrap()
        .1
        .split("\n## ")
        .next()
        .unwrap();
    let mut documented = BTreeMap::new();
    for row in section.lines().filter(|line| line.starts_with("| `")) {
        let cells: Vec<_> = row.trim_matches('|').split('|').map(str::trim).collect();
        assert_eq!(cells.len(), 3, "unexpected feature row {row}");
        let name = cells[0].trim_matches('`');
        let local = cells[1]
            .split(',')
            .map(|s| s.trim().trim_matches('`'))
            .filter(|s| *s != "—")
            .collect::<BTreeSet<_>>();
        assert!(!cells[2].is_empty(), "missing purpose for {name}");
        assert!(
            documented.insert(name, local).is_none(),
            "duplicate row for {name}"
        );
    }
    assert_eq!(documented, declared);
}

/// Check the guide's above-word-size receipt against a real denial on the current target.
#[test]
fn coefficient_growth_example_keeps_both_counts() {
    use hypersolve::work_budget::{observe_coefficient_bits, with_coefficient_bit_limit};
    let limit = 1_u64 << 32;
    let denial = with_coefficient_bit_limit(limit, || observe_coefficient_bits(limit + 1))
        .result
        .unwrap_err();
    assert_eq!((denial.limit(), denial.requested()), (limit, limit + 1));
    assert!(README.contains(&format!("`{denial}`")));
}
