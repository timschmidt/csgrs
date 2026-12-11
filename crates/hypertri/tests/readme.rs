//! Keep the package guide’s quick start, version and navigation aligned with the shipped crate.

/// Packaged guide embedded at test compilation.
const README: &str = include_str!("../README.md");
/// Runnable source used as the reference for the marked README code block.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the delimited Rust block to the example, ignoring surrounding whitespace.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let marker = "<!-- quickstart:start -->\n```rust\n";
    let start = README
        .find(marker)
        .expect("README quick-start opening marker")
        + marker.len();
    let end_marker = "\n```\n<!-- quickstart:end -->";
    let end = README[start..]
        .find(end_marker)
        .map(|offset| start + offset)
        .expect("README quick-start closing marker");

    assert_eq!(README[start..end].trim(), QUICKSTART.trim());
}

/// Require the package version text and each of the expected section headings.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(
        README.contains(env!("CARGO_PKG_VERSION")),
        "README must show the current package version"
    );
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Features",
        "## Guarantees and boundaries",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(
            README.contains(heading),
            "missing README section: {heading}"
        );
    }
}
