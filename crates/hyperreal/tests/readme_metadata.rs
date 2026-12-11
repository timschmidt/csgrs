//! Check public version, dependency and benchmark catalog claims against shipped metadata.

/// Match the version displayed in the README to the package compiled for this test.
#[test]
fn readme_version_matches_crate_version() {
    let readme = include_str!("../README.md");
    let expected = format!("Version `{}`", env!("CARGO_PKG_VERSION"));
    assert!(
        readme.contains(&expected),
        "README.md should mention the current crate version as {expected}"
    );
}

/// Keep the named GMP binding in the development dependency table, outside the
/// ordinary direct dependencies used by consumers.
#[test]
fn gmp_binding_remains_a_development_only_dependency() {
    let manifest: toml::Table = include_str!("../Cargo.toml")
        .parse()
        .expect("Cargo.toml is valid TOML");
    let release_dependencies = manifest["dependencies"]
        .as_table()
        .expect("manifest has a normal dependency table");
    let dev_dependencies = manifest["dev-dependencies"]
        .as_table()
        .expect("manifest has a development dependency table");

    assert!(
        !release_dependencies.contains_key("rug"),
        "the GMP binding must not enter Hyperreal's release dependency graph"
    );
    assert!(
        dev_dependencies.contains_key("rug"),
        "competitive GMP benchmarks require rug as a development dependency"
    );
}

/// The dynamic workload has a group description. Its measurements are individual
/// Criterion rows in the results table, and a fabricated aggregate cannot supply
/// an estimate for the group.
#[test]
fn promoted_catalog_points_to_individual_criterion_results() {
    let catalog = include_str!("../benchmarks.md");
    let (_, group) = catalog
        .split_once("### `promoted_library_slow_offenders_approx`\n")
        .unwrap();
    let (group, _) = group.split_once("\n### ").unwrap();
    assert!(!group.contains("promoted_100_structural_slow_offenders_p96"));
    assert!(group.contains("(#all-criterion-results)"));
    assert!(catalog.contains("### All Criterion results\n"));
}
