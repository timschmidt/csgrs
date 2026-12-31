//! Keep the published quick start, release metadata and feature table in sync
//! with the example and manifest used by this checkout.

use std::collections::BTreeMap;

/// Published guide, embedded so these checks also run on filesystem-free targets.
const README: &str = include_str!("../README.md");
/// Complete example source, including the documentation shown in the guide.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the entire fenced example with the runnable source, including
/// its final newline. The closing fence begins just after that newline.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let start = "<!-- quickstart:start -->\n```rust\n";
    let end = "```\n<!-- quickstart:end -->";
    let block = README
        .split_once(start)
        .expect("README must contain the quick-start start marker")
        .1
        .split_once(end)
        .expect("README must contain the quick-start end marker")
        .0;

    assert!(block.ends_with('\n'), "closing fence must start a new line");
    assert_eq!(block, QUICKSTART);
}

/// Require the package version and the sections covering use, limits and attribution.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(README.contains(&format!("crate version `{}`", env!("CARGO_PKG_VERSION"))));
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Precision, guarantees, and boundaries",
        "## Feature flags",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(README.contains(heading), "missing {heading}");
    }
}

/// Commands presented for a workspace checkout must select Hypercurve. Cargo
/// otherwise checks the root package or runs an example with the same name.
#[test]
fn workspace_commands_select_hypercurve() {
    for block in README.split("\n```sh\n").skip(1) {
        for line in block.split_once("\n```").unwrap().0.lines() {
            let words: Vec<_> = line.split_ascii_whitespace().collect();
            if matches!(words.as_slice(), ["cargo", "check" | "test" | "run", ..]) {
                assert!(
                    words
                        .windows(2)
                        .any(|pair| pair == ["-p", env!("CARGO_PKG_NAME")]),
                    "missing package selection in {line}"
                );
            }
        }
    }
}

/// Every selectable feature appears once, with its manifest default and a purpose.
#[test]
fn readme_feature_table_matches_the_manifest() {
    let manifest: toml::Table = include_str!("../Cargo.toml").parse().unwrap();
    let features = manifest["features"].as_table().unwrap();
    let defaults = features["default"].as_array().unwrap();
    let declared: BTreeMap<_, _> = features
        .keys()
        .filter(|name| name.as_str() != "default")
        .map(|name| {
            (
                name.as_str(),
                defaults.iter().any(|v| v.as_str() == Some(name)),
            )
        })
        .collect();
    let section = README.split_once("## Feature flags\n").unwrap().1;
    let mut documented = BTreeMap::new();
    for row in section
        .split("\n## ")
        .next()
        .unwrap()
        .lines()
        .filter(|s| s.starts_with("| `"))
    {
        let cells: Vec<_> = row.trim_matches('|').split('|').map(str::trim).collect();
        assert_eq!(cells.len(), 3, "{row}");
        let name = cells[0]
            .strip_prefix('`')
            .and_then(|s| s.strip_suffix('`'))
            .unwrap();
        assert!(matches!(cells[1], "yes" | "no"), "{row}");
        assert!(!cells[2].is_empty(), "{row}");
        assert!(
            documented.insert(name, cells[1] == "yes").is_none(),
            "duplicate feature {name}"
        );
    }
    assert_eq!(documented, declared);
}
