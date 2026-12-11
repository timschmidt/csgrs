//! Keep the published quick start, package version and navigation in sync with this crate.

/// Complete package README, including the marked quick-start example.
const README: &str = include_str!("../README.md");
/// Standalone executable source compared with the example in the README.
const QUICKSTART: &str = include_str!("../examples/exact_box.rs");

/// Require the marked Rust block to match the runnable source, ignoring outer whitespace.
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

/// Check the declared release, Cargo dependency example and named section headings.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    let version = env!("CARGO_PKG_VERSION");
    let declaration = format!("This README describes `hypervoxel` version `{version}`.");
    let dependency = format!("hypervoxel = \"{version}\"");
    for required in [&declaration, &dependency] {
        assert!(
            README.lines().any(|line| line == required),
            "missing {required}"
        );
    }
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Guarantees and boundaries",
        "## Feature flags",
        "## References",
        "## Acknowledgements and provenance",
        "## License and contributing",
    ] {
        assert!(
            README.lines().any(|line| line == heading),
            "missing {heading}"
        );
    }
}
