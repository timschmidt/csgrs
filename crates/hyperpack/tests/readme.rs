//! Keep the published quick start and release metadata in sync with the crate.

/// Packaged documentation containing the marked example block.
const README: &str = include_str!("../README.md");
/// Source that Cargo compiles as the basic example.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Require the marked Rust block to match the runnable source after trimming outer whitespace.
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

/// Check the package version and user-facing sections are present.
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

/// The guide must distinguish missing inventory from failed replay, and
/// point readers to the actual solver witness and admission diagnostics.
#[test]
fn guide_distinguishes_partial_replay_from_a_complete_search() {
    let release = include_str!("../CHANGELOG.md")
        .split("\n## [")
        .nth(1)
        .unwrap();
    assert!(release.starts_with(env!("CARGO_PKG_VERSION")));
    for name in ["PackError::UndecidedSign", "ExactSearchReport3::placements"] {
        assert!(release.contains(name), "missing release note for {name}");
        assert!(README.contains(name), "missing usage guidance for {name}");
    }
    assert!(!release.contains("Nonpositive or uncertified dimensions"));
    for name in [
        "unplaced_items",
        "duplicate_placements",
        "blocked_pair_count()",
        "area_complete",
    ] {
        assert!(README.contains(name), "missing evidence field {name}");
    }
}
