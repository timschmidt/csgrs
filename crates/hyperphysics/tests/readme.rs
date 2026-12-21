//! Check the published quick start and the expected README sections.

/// Packaged README text with the marked example block.
const README: &str = include_str!("../README.md");
/// Runnable example source used as the expected block contents.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

#[test]
/// Require exact agreement after trimming the ends of the marked code block.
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
    // Only Hyperphysics is installed in the example project.
    assert!(block.contains("use hyperphysics::{"));
    for dependency in ["hyperreal::", "hyperlattice::"] {
        assert!(
            !block.contains(dependency),
            "unexpected direct import of {dependency}"
        );
    }
}

#[test]
/// Check for the build version and each required documentation heading.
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

/// Keep the opt-in flow configuration, velocity-first mechanics and
/// single-snapshot totals visible alongside the collision limits.
#[test]
fn guide_tracks_the_physical_computation_boundaries() {
    let features = README
        .split_once("## Feature flags")
        .unwrap()
        .1
        .split_once("## Validation")
        .unwrap()
        .0;
    for feature in ["certified-flow", "dispatch-trace"] {
        assert!(
            features
                .lines()
                .any(|line| line.starts_with(&format!("| `{feature}` | no |"))),
            "missing feature {feature}"
        );
    }
    for name in [
        "FluidParticleTotals3",
        "particle_totals",
        "symplectic_euler_replay",
        "GjkWorkDenied",
    ] {
        assert!(README.contains(name), "missing guide entry for {name}");
        assert!(
            include_str!("../CHANGELOG.md").contains(name),
            "missing migration for {name}"
        );
    }
    let audit = include_str!("../PERFORMANCE.md");
    let gjk = audit
        .split_once("### Gilbert, Johnson, and Keerthi")
        .unwrap()
        .1
        .split_once("\n### ")
        .unwrap()
        .0;
    assert!(gjk.contains("gjk_query_3d_with_config"));
    assert!(gjk.contains("IterationLimit"));
    let prose = gjk.split_whitespace().collect::<Vec<_>>().join(" ");
    assert!(!prose.contains("simplex iteration is deferred"));
}
