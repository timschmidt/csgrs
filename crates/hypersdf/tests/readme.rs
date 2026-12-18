//! Compare the published quick start, release declarations and guide headings with their sources.

/// Crate guide as published with the package.
const README: &str = include_str!("../README.md");
/// Complete example source, including its Rustdoc.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the marked Rust block and executable source, ignoring outer whitespace.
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

/// Verify the release statement, installation line and required Markdown headings.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    let version = env!("CARGO_PKG_VERSION");
    let name = env!("CARGO_PKG_NAME");
    let declaration = format!("This README describes crate version `{version}`.");
    let installation = format!("Add {name} {version} to a project with `cargo add {name}`;");
    assert_eq!(
        README
            .lines()
            .filter(|line| line.starts_with("This README describes crate version"))
            .collect::<Vec<_>>(),
        [declaration.as_str()]
    );
    let intro = README.split_once("## Install\n").unwrap().1.trim_start();
    assert!(intro.starts_with(&installation));
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Precision and guarantees",
        "## Feature flags",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(
            README.lines().any(|line| line == heading),
            "missing {heading}"
        );
    }
}

/// Each optional API or instrumentation switch has a row in the feature guide.
#[test]
fn readme_explains_the_optional_builds() {
    let features = README
        .split_once("## Feature flags\n")
        .unwrap()
        .1
        .split("\n## ")
        .next()
        .unwrap();
    for name in ["dispatch-trace", "enclosure-program", "hypervoxel-adapter"] {
        let prefix = format!("| `{name}` | no |");
        assert_eq!(
            features
                .lines()
                .filter(|line| line.starts_with(&prefix))
                .count(),
            1,
            "{name}"
        );
    }
}
