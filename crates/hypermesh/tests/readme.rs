//! Check the published Hypermesh quick start and the package information around it.

/// Guide distributed with the crate.
const README: &str = include_str!("../README.md");
/// Example body as stored on disk, including its final newline.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Return the Rust source between the release consumer's quick-start markers.
/// Include the newline before the closing fence so the comparison covers every byte.
fn quickstart_source(readme: &str) -> &str {
    let (_, marked) = readme
        .split_once("<!-- quickstart:start -->")
        .expect("README quick-start opening marker");
    let body = marked
        .strip_prefix("\n```rust\n")
        .or_else(|| marked.strip_prefix("\r\n```rust\r\n"))
        .expect("Rust fence after the opening marker");
    let (fenced, _) = body
        .split_once("<!-- quickstart:end -->")
        .expect("README quick-start closing marker");
    let source = fenced
        .strip_suffix("```\n")
        .or_else(|| fenced.strip_suffix("```\r\n"))
        .expect("closing fence before the end marker");
    assert!(
        source.is_empty() || source.ends_with('\n'),
        "closing fence must start on its own line"
    );
    source
}

/// Require the exact code a consumer copies to match the runnable Cargo example.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    assert_eq!(quickstart_source(README), QUICKSTART);
}

/// Cover whitespace at both ends of a source block, including an extra blank line.
#[test]
fn quickstart_preserves_boundary_whitespace() {
    let guide =
        "<!-- quickstart:start -->\n```rust\n\n fn main() {} \n\n```\n<!-- quickstart:end -->";
    let expected = "\n fn main() {} \n\n";
    assert_eq!(quickstart_source(guide), expected);
    assert_eq!(
        quickstart_source(&guide.replace('\n', "\r\n")),
        expected.replace('\n', "\r\n")
    );
}

/// Bind both published version claims and the minimum compiler to Cargo's
/// package metadata. Match navigation headings as whole lines.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    let version = env!("CARGO_PKG_VERSION");
    let release_line = format!("This README describes crate version `{version}`.");
    assert!(README.lines().any(|line| line == release_line));
    assert!(README.contains(&format!(
        "Add hypermesh {version} with `cargo add hypermesh`."
    )));
    assert!(README.contains(&format!(
        "The minimum compiler is Rust {}.",
        env!("CARGO_PKG_RUST_VERSION")
    )));
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Features",
        "## Optional benchmark fixture",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(
            README.lines().any(|line| line == heading),
            "missing README section: {heading}"
        );
    }
    assert!(README.contains("YEAHRIGHT_BENCH=1"));
}
