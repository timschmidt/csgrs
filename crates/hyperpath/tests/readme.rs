//! Keep the published quick start and release headings in sync with the crate.

/// Markdown distributed with the crate.
const README: &str = include_str!("../README.md");
/// Complete runnable source expected between the two quick-start markers.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the marked Rust block with the example, ignoring surrounding whitespace.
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

/// Require the manifest version and each release-guide heading in the distributed Markdown.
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
