//! Keep the published quick start and release metadata in sync with this crate.

/// Published user guide, embedded verbatim at compile time.
const README: &str = include_str!("../README.md");
/// Runnable source used as the reference for the fenced example.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Check the marked Rust block against the example, ignoring outer whitespace.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let start = "<!-- quickstart:start -->\n```rust\n";
    let end = "\n```\n<!-- quickstart:end -->";
    let body = README
        .split_once(start)
        .expect("README quick-start start marker")
        .1
        .split_once(end)
        .expect("README quick-start end marker")
        .0;
    assert_eq!(body.trim(), QUICKSTART.trim());
}

/// Require the shipped version and user-guide headings, and keep two retired headings out.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(README.contains(&format!("hypercircuit {}", env!("CARGO_PKG_VERSION"))));
    for heading in [
        "## What HyperCircuit is for",
        "## Primary types",
        "## Quick start",
        "## Useful API",
        "## Features",
        "## Guarantees and boundaries",
        "## References",
        "## Acknowledgements",
        "## License",
    ] {
        assert!(README.contains(heading), "missing {heading}");
    }
    assert!(!README.contains("\n## Current Status"));
    assert!(!README.contains("\n## Precision and performance"));
}

/// The portable release-path validator owns Unicode normalization. Keep this
/// dependency optional and activate it with the interchange feature that uses it.
#[cfg(feature = "interchange")]
#[test]
fn release_path_normalization_is_an_interchange_dependency() {
    let manifest: toml::Table = include_str!("../Cargo.toml").parse().unwrap();
    assert_eq!(
        manifest["dependencies"]["unicode-normalization"]
            .get("optional")
            .and_then(toml::Value::as_bool),
        Some(true)
    );
    assert!(
        manifest["features"]["interchange"]
            .as_array()
            .unwrap()
            .iter()
            .any(|feature| feature.as_str() == Some("dep:unicode-normalization"))
    );
}

/// Workspace commands must select this package even when run from the
/// csgrs root. The CLI and example differ in their required features.
#[test]
fn readme_help_commands_select_the_right_package() {
    for command in [
        "cargo run -p hypercircuit --features drc,interchange --bin hypercircuit -- --help",
        "cargo run -p hypercircuit --features interchange --example semantic_edit -- --help",
    ] {
        assert!(
            README.lines().any(|line| line == command),
            "missing {command}"
        );
    }
}

/// Match all named features in both directions, including features
/// without a dedicated example or a module of the same name.
#[cfg(feature = "interchange")]
#[test]
fn readme_feature_table_matches_the_manifest() {
    let manifest: toml::Table = include_str!("../Cargo.toml").parse().unwrap();
    let mut features: Vec<_> = manifest["features"]
        .as_table()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    let mut rows: Vec<_> = README
        .split_once("## Features\n")
        .unwrap()
        .1
        .split_once("\n## ")
        .unwrap()
        .0
        .lines()
        .skip_while(|line| !line.starts_with("|---"))
        .skip(1)
        .take_while(|line| line.starts_with('|'))
        .map(|line| line.split('|').nth(1).unwrap().trim().trim_matches('`'))
        .collect();
    features.sort_unstable();
    rows.sort_unstable();
    assert_eq!(rows, features);
}

/// Check the feature sets of the examples listed in the guide. Cargo
/// discovers additional examples without a manifest entry by default.
#[cfg(feature = "interchange")]
#[test]
fn readme_examples_name_their_required_features() {
    use std::collections::BTreeSet;

    let manifest: toml::Table = include_str!("../Cargo.toml").parse().unwrap();
    let examples = manifest["example"].as_array().unwrap();
    let table = README
        .split_once("## Examples\n")
        .unwrap()
        .1
        .split_once("|---|---|\n")
        .unwrap()
        .1;
    let mut seen = BTreeSet::new();
    for row in table.lines().take_while(|line| line.starts_with('|')) {
        let (features, names) = row.trim_matches('|').split_once('|').unwrap();
        let listed: BTreeSet<_> = features
            .trim()
            .trim_matches('`')
            .split(',')
            .filter(|f| *f != "default")
            .collect();
        for name in names.trim().split(", ").map(|v| v.trim_matches('`')) {
            assert!(seen.insert(name), "duplicate example {name}");
            let required: BTreeSet<_> = examples
                .iter()
                .find(|item| item["name"].as_str() == Some(name))
                .and_then(|item| item.get("required-features"))
                .and_then(toml::Value::as_array)
                .into_iter()
                .flatten()
                .map(|v| v.as_str().unwrap())
                .collect();
            assert_eq!(listed, required, "{name}");
        }
    }
    for name in [
        "basic",
        "semantic_edit",
        "advanced_routing",
        "easyduino_nano",
    ] {
        assert!(seen.contains(name), "unlisted command example {name}");
    }
}

/// The published matrix must follow both ends of the migration window.
/// The numeric comparison uses the exact terminal tree, which can exceed
/// the length of a connected route with a shared junction.
#[cfg(feature = "interchange")]
#[test]
fn capability_matrix_tracks_schema_and_terminal_tree_contracts() {
    use hypercircuit::{SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION, SEMANTIC_SCHEMA_VERSION};

    let matrix = include_str!("../CAPABILITY_MATRIX.md");
    let row = |workflow: &str| {
        let prefix = format!("| {workflow} |");
        let mut rows = matrix.lines().filter(|line| line.starts_with(&prefix));
        let found = rows.next().unwrap_or_else(|| panic!("missing {workflow}"));
        assert!(rows.next().is_none(), "duplicate {workflow}");
        found
    };
    let migration = format!(
        "v{SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION}–v{} inputs to v{SEMANTIC_SCHEMA_VERSION}",
        SEMANTIC_SCHEMA_VERSION - 1,
    );
    assert!(
        row("JSON/editor interchange").contains(&migration),
        "expected {migration}"
    );
    let quality = row("Routing and router handoff");
    assert!(quality.contains("`terminal_mst_length()`"));
    assert!(!quality.contains("spanning-tree lower bound"));
    let geometry = row("`csgrs` materialization");
    assert!(geometry.contains("binary64 stroke for the whole route"));
    assert!(!geometry.contains("round-cap sampling"));
}
