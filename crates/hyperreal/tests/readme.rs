//! Keep the published quick start and release line in sync with the crate being tested.

/// Package README bytes embedded when the test harness is compiled.
const README: &str = include_str!("../README.md");
/// Source of the executable example shown between the README markers.
const QUICKSTART: &str = include_str!("../examples/readme_quickstart.rs");

/// Compare the marked Rust block with the example after trimming its outer whitespace.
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

/// Require the manifest version in the release declaration and full lines for the navigation headings.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    let version = env!("CARGO_PKG_VERSION");
    let declaration = format!("Version `{version}` is the release this README describes.");
    assert!(
        README.lines().any(|line| line == declaration),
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
            README.lines().any(|line| line == heading),
            "missing README section: {heading}"
        );
    }
}
