//! Check the crate’s published quick start and metadata against the source checkout.

/// Published crate guide embedded at compile time.
const README: &str = include_str!("../README.md");
/// Source of the example used in the README.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Extract the marked Rust block and compare its trimmed text with the runnable example.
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

/// Require the package version and the documented guide sections.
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
