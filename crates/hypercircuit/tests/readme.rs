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
