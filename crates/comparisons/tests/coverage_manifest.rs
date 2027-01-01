//! Check that the maintained operation, package and benchmark inventories agree with the comparison report.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use exactcore_hyper_comparison::COMPARABLE_OPERATION_IDS;

/// Column order of the operation manifest, including qualification status and evidence paths.
const COMPARISON_HEADER: [&str; 9] = [
    "id",
    "status",
    "exactcore_api",
    "hyper_api",
    "hyper_crates",
    "oracle_symbols",
    "tests",
    "benchmarks",
    "notes",
];

/// Column order of the package inventory, including its comparison disposition.
const CRATE_HEADER: [&str; 5] = ["crate", "status", "direct_surface", "suite", "notes"];

/// Locate the standalone harness independently of the test process working directory.
fn project_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

/// Require the declared header, column count and nonblank fields on each nonblank manifest row.
fn read_tsv(path: &Path, expected_header: &[&str]) -> Vec<Vec<String>> {
    let source = fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("could not read {}: {error}", path.display()));
    let mut lines = source.lines().filter(|line| !line.trim().is_empty());
    let header = lines.next().expect("TSV must have a header");
    let actual_header = header.split('\t').collect::<Vec<_>>();
    assert_eq!(
        actual_header,
        expected_header,
        "header in {}",
        path.display()
    );

    lines
        .enumerate()
        .map(|(index, line)| {
            let fields = line.split('\t').map(str::to_owned).collect::<Vec<_>>();
            assert_eq!(
                fields.len(),
                expected_header.len(),
                "{}:{} must have {} tab-separated fields",
                path.display(),
                index + 2,
                expected_header.len()
            );
            assert!(
                fields.iter().all(|field| !field.trim().is_empty()),
                "{}:{} has an empty field",
                path.display(),
                index + 2
            );
            fields
        })
        .collect()
}

/// Read the name in the package section of a sibling Cargo manifest using the repository’s literal-name convention.
fn cargo_package_name(manifest: &Path) -> String {
    let source = fs::read_to_string(manifest)
        .unwrap_or_else(|error| panic!("could not read {}: {error}", manifest.display()));
    let mut in_package = false;
    for line in source.lines() {
        let line = line.trim();
        if line == "[package]" {
            in_package = true;
            continue;
        }
        if in_package && line.starts_with('[') {
            break;
        }
        if in_package && line.starts_with("name") {
            let (_, value) = line
                .split_once('=')
                .unwrap_or_else(|| panic!("malformed package name in {}", manifest.display()));
            return value.trim().trim_matches('"').to_owned();
        }
    }
    panic!("no [package] name in {}", manifest.display());
}

/// Collect package names from immediate hyper-prefixed sibling directories with manifests.
fn sibling_hyper_packages() -> BTreeSet<String> {
    let root = project_root();
    let workspace = root
        .parent()
        .expect("comparison project must have a parent");
    fs::read_dir(workspace)
        .expect("read workspace")
        .map(|entry| entry.expect("read sibling package directory entry"))
        .filter(|entry| entry.file_name().to_string_lossy().starts_with("hyper"))
        .map(|entry| entry.path().join("Cargo.toml"))
        .filter(|manifest| manifest.is_file())
        .map(|manifest| cargo_package_name(&manifest))
        .filter(|name| name.starts_with("hyper"))
        .collect()
}

/// Split a manifest path list and omit the dash used for an absent suite.
fn listed_paths(field: &str) -> impl Iterator<Item = &str> {
    field.split(';').map(str::trim).filter(|path| *path != "-")
}

/// Concatenate top-level Rust files in a test or benchmark directory for textual wrapper discovery.
fn source_tree(directory: &Path) -> String {
    let mut source = String::new();
    for entry in fs::read_dir(directory)
        .unwrap_or_else(|error| panic!("could not read {}: {error}", directory.display()))
    {
        let path = entry.expect("directory entry").path();
        if path.extension().and_then(|extension| extension.to_str()) == Some("rs") {
            source.push_str(
                &fs::read_to_string(&path)
                    .unwrap_or_else(|error| panic!("could not read {}: {error}", path.display())),
            );
            source.push('\n');
        }
    }
    source
}

/// Collect distinct C identifier tokens with the native bridge prefix from the header.
fn c_oracle_symbols(header: &str) -> BTreeSet<String> {
    header
        .split(|character: char| !(character.is_ascii_alphanumeric() || character == '_'))
        .filter(|word| word.starts_with("ec_") && word.len() > 3)
        .map(str::to_owned)
        .collect()
}

/// Collect the literal IDs registered outside the shared relation table.
fn benchmark_operation_ids(source: &str) -> BTreeSet<String> {
    /// Literal ID prefixes for scalar, algebraic, geometric and curve benchmark groups.
    const PREFIXES: [&str; 14] = [
        "rational.",
        "real.",
        "complex.",
        "vector2.",
        "vector3.",
        "vector4.",
        "matrix3.",
        "matrix4.",
        "geometry2.",
        "geometry3.",
        "polynomial.",
        "bivariate.",
        "triangulation.",
        "curve.",
    ];
    /// Feature-specific benchmark ID prefixes for mesh and path operations.
    const EXTRA_PREFIXES: [&str; 2] = ["mesh.", "path."];

    let mut ids = BTreeSet::new();
    for literal in source.split('"').skip(1).step_by(2) {
        if PREFIXES
            .iter()
            .chain(EXTRA_PREFIXES.iter())
            .any(|prefix| literal.starts_with(prefix))
            && !literal.contains('{')
        {
            ids.insert(literal.to_owned());
        }
    }
    ids
}

/// Require the four timing targets and their shared relation, vector and matrix tables to cover
/// the memory catalog exactly. Check that the target registers the table.
#[test]
fn retained_benchmarks_and_memory_catalog_have_identical_operation_ids() {
    let root = project_root();
    let benchmark_source = [
        "benches/comparable.rs",
        "benches/curves.rs",
        "benches/meshes.rs",
        "benches/paths.rs",
    ]
    .into_iter()
    .map(|path| fs::read_to_string(root.join(path)).expect("read benchmark source"))
    .collect::<Vec<_>>()
    .join("\n");
    assert!(benchmark_source.contains("for &query in RELATION_BENCHMARKS"));
    let mut benchmark_ids = benchmark_operation_ids(&benchmark_source);
    for query in exactcore_hyper_comparison::RELATION_BENCHMARKS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate relation {}",
            query.id()
        );
    }
    assert!(benchmark_source.contains("for query in VECTOR_PROJECTIONS"));
    for query in exactcore_hyper_comparison::vector_benchmark::VECTOR_PROJECTIONS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate vector projection {}",
            query.id()
        );
    }
    assert!(benchmark_source.contains("for query in LINEAR_PROJECTIONS"));
    for query in exactcore_hyper_comparison::linear_benchmark::LINEAR_PROJECTIONS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate linear projection {}",
            query.id()
        );
    }
    assert!(benchmark_source.contains("for query in COMPLEX_BENCHMARKS"));
    for query in exactcore_hyper_comparison::complex_benchmark::COMPLEX_BENCHMARKS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate Cartesian case {}",
            query.id()
        );
    }
    assert!(benchmark_source.contains("for query in RATIONAL_BENCHMARKS"));
    for query in exactcore_hyper_comparison::rational_benchmark::RATIONAL_BENCHMARKS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate rational case {}",
            query.id()
        );
    }
    assert!(benchmark_source.contains("for query in REAL_BENCHMARKS"));
    for query in exactcore_hyper_comparison::real_benchmark::REAL_BENCHMARKS {
        assert!(
            benchmark_ids.insert(query.id().to_owned()),
            "duplicate real case {}",
            query.id()
        );
    }
    let memory_ids = COMPARABLE_OPERATION_IDS
        .iter()
        .map(|id| (*id).to_owned())
        .collect::<BTreeSet<_>>();
    assert_eq!(
        memory_ids, benchmark_ids,
        "the memory sweep must cover every concrete retained benchmark operation"
    );
}

/// Compare the crate inventory with sibling manifests and require suite paths or an explicit disposition.
#[test]
fn every_hyper_crate_has_an_explicit_audit_disposition() {
    let root = project_root();
    let rows = read_tsv(&root.join("coverage/hyper-crates.tsv"), &CRATE_HEADER);
    let mut audited = BTreeMap::new();
    let valid_statuses = [
        "compared",
        "blocked",
        "comparison-pending",
        "no-direct-counterpart",
    ];

    for row in rows {
        let name = &row[0];
        let status = &row[1];
        assert!(
            valid_statuses.contains(&status.as_str()),
            "unknown audit status {status} for {name}"
        );
        assert!(
            audited.insert(name.clone(), status.clone()).is_none(),
            "duplicate crate-audit row for {name}"
        );

        if status == "compared" {
            let paths = listed_paths(&row[3]).collect::<Vec<_>>();
            assert!(
                paths.iter().any(|path| path.starts_with("tests/")),
                "compared crate {name} must name a test"
            );
            assert!(
                paths.iter().any(|path| path.starts_with("benches/")),
                "compared crate {name} must name a benchmark"
            );
            for path in paths {
                assert!(root.join(path).is_file(), "missing suite file {path}");
            }
        } else {
            assert_eq!(row[3], "-", "non-compared crate {name} has a suite");
            assert_ne!(row[4], "-", "non-compared crate {name} needs a reason");
        }
    }

    let discovered = sibling_hyper_packages();
    let listed = audited.keys().cloned().collect::<BTreeSet<_>>();
    assert_eq!(
        listed, discovered,
        "the crate audit must exactly match sibling hyper* Cargo packages"
    );
    assert_eq!(
        audited.get("hyperbrep").map(String::as_str),
        Some("comparison-pending")
    );
}

/// Find the named test in a suite or an indented unit-test module.
/// Only adjacent attributes and documentation belong to this function.
fn has_active_regression(source: &str, witness: &str) -> bool {
    let Some((before, _)) = source.split_once(&format!("fn {witness}()")) else {
        return false;
    };
    let attributes = before
        .trim_end_matches([' ', '\t'])
        .lines()
        .rev()
        .map(str::trim)
        .take_while(|line| line.starts_with("#[") || line.starts_with("///"))
        .collect::<Vec<_>>();
    attributes.contains(&"#[test]") && !attributes.iter().any(|line| line.starts_with("#[ignore"))
}

/// Indentation must preserve the test attribute and any ignore reason.
/// A test attribute on a different function cannot qualify a helper.
#[test]
fn nested_regression_attributes_stay_attached() {
    for indent in ["", "    ", "\t"] {
        let case = format!("#[test]\n{indent}/// Example.\n{indent}fn witness() {{}}");
        assert!(has_active_regression(&case, "witness"));
        assert!(!has_active_regression(
            &format!("#[ignore = \"known failure\"]\n{indent}{case}"),
            "witness"
        ));
        assert!(!has_active_regression(
            &format!("{case}\n{indent}fn helper() {{}}"),
            "helper"
        ));
    }
}

/// Check unique operation IDs, declared owners, suite paths and the status of preserved regression cases.
#[test]
fn every_comparable_row_names_tests_benchmarks_and_known_crates() {
    let root = project_root();
    let comparison_rows = read_tsv(
        &root.join("coverage/comparable-api.tsv"),
        &COMPARISON_HEADER,
    );
    let crate_rows = read_tsv(&root.join("coverage/hyper-crates.tsv"), &CRATE_HEADER);
    let known_crates = crate_rows
        .iter()
        .map(|row| row[0].as_str())
        .collect::<BTreeSet<_>>();
    let mut compared_crates = BTreeSet::new();
    let mut identifiers = BTreeSet::new();
    let valid_statuses = ["matched", "adapted", "divergent", "blocked"];

    for row in &comparison_rows {
        let identifier = &row[0];
        let status = &row[1];
        assert!(
            identifiers.insert(identifier.clone()),
            "duplicate comparable API id {identifier}"
        );
        assert!(
            valid_statuses.contains(&status.as_str()),
            "unknown comparison status {status} for {identifier}"
        );

        for crate_name in row[4].split(';') {
            assert!(
                known_crates.contains(crate_name),
                "comparison {identifier} names unknown crate {crate_name}"
            );
            compared_crates.insert(crate_name);
        }

        if status == "blocked" {
            assert_eq!(row[5], "-", "blocked row {identifier} invokes an oracle");
            assert_eq!(row[6], "-", "blocked row {identifier} names a test");
            assert_eq!(row[7], "-", "blocked row {identifier} names a benchmark");
            assert!(
                row[8].to_ascii_lowercase().contains("not executed"),
                "blocked row {identifier} must explain why it is not executed"
            );
            continue;
        }

        assert_ne!(row[5], "-", "comparison {identifier} lacks an oracle");
        assert_ne!(row[6], "-", "comparison {identifier} lacks a test");
        assert_ne!(row[7], "-", "comparison {identifier} lacks a benchmark");
        for path in listed_paths(&row[6]).chain(listed_paths(&row[7])) {
            assert!(
                root.join(path).is_file(),
                "comparison {identifier} names missing source {path}"
            );
        }
        // These active regressions check the distinct outcomes directly.
        let active_witness = match identifier.as_str() {
            "polynomial-binary" | "polynomial-gcd" => {
                Some("trailing_zeros_preserve_polynomial_reduction")
            }
            "real-unary" => Some("arccosine_half_angle_avoids_recursion"),
            "rational-unary" => Some("negative_reciprocal_needs_normalization"),
            "path-contained-segment" => {
                Some("disk_penetration_preserves_distinct_segment_boundary_contacts")
            }
            "segment-relations-3d" => Some("singleton_spatial_segment_reports_excess_dimension"),
            "segment-relations-2d" => Some("singleton_segment_contact_has_zero_dimension"),
            "matrix-adjugate-inverse" => Some("pivoted_observations_cannot_decide_singularity"),
            _ => None,
        };
        if let Some(witness) = active_witness {
            assert_eq!(status, "divergent");
            assert!(row[8].contains(witness));
            assert!(
                listed_paths(&row[6]).any(|path| {
                    let source = fs::read_to_string(root.join(path)).expect("read path regression");
                    has_active_regression(&source, witness)
                }),
                "missing active regression {witness} for {identifier}"
            );
        } else if status == "divergent" {
            assert!(
                row[8].to_ascii_lowercase().contains("ignored"),
                "divergence {identifier} must point to an ignored regression"
            );
            assert!(
                listed_paths(&row[6]).any(|path| {
                    fs::read_to_string(root.join(path))
                        .expect("read divergence test")
                        .contains("#[ignore")
                }),
                "divergence {identifier} has no ignored test in its named sources"
            );
        }
    }

    let expected_compared = crate_rows
        .iter()
        .filter(|row| row[1] == "compared")
        .map(|row| row[0].as_str())
        .collect::<BTreeSet<_>>();
    assert_eq!(
        compared_crates, expected_compared,
        "each compared crate must own at least one comparable API row"
    );

    assert!(
        comparison_rows
            .iter()
            .any(|row| row[0] == "polynomial-root-count" && row[1] == "matched"),
        "the independently checked three-root cubic must be recorded in the manifest"
    );

    for family in ["complex-norm", "vector-dot", "vector-norm"] {
        assert!(
            comparison_rows
                .iter()
                .any(|row| row[0] == family && row[1] == "adapted"),
            "{family} uses arithmetic composed in the adapter"
        );
    }

    let expected_divergences = [
        "rational-unary",
        "real-unary",
        "matrix-determinant",
        "matrix-adjugate-inverse",
        "line-relations-2d",
        "segment-relations-2d",
        "circle-line-segment-2d",
        "segment-relations-3d",
        "plane-relations-3d",
        "triangle-relations-3d",
        "polynomial-binary",
        "polynomial-gcd",
        "polynomial-resultant",
        "constant-resultant",
        "polynomial-discriminant",
        "curve-degenerate-line",
        "mesh-convex-triangles",
        "path-contained-segment",
    ];
    for identifier in expected_divergences {
        assert!(
            comparison_rows
                .iter()
                .any(|row| row[0] == identifier && row[1] == "divergent"),
            "known divergence {identifier} disappeared from the manifest"
        );
    }
}

/// Compare the C header with manifest symbols and look for the corresponding wrapper names in suite sources.
#[test]
fn every_native_oracle_entry_point_is_mapped_tested_and_benchmarked() {
    let root = project_root();
    let header = fs::read_to_string(root.join("cpp/exactcore_oracle.h"))
        .expect("read exactCore oracle header");
    let declared = c_oracle_symbols(&header);
    let rows = read_tsv(
        &root.join("coverage/comparable-api.tsv"),
        &COMPARISON_HEADER,
    );
    let mapped = rows
        .iter()
        .flat_map(|row| row[5].split(';'))
        .filter(|symbol| *symbol != "-")
        .map(str::to_owned)
        .collect::<BTreeSet<_>>();
    assert_eq!(
        mapped, declared,
        "oracle header and comparable API manifest must cover the same symbols"
    );

    let tests = source_tree(&root.join("tests"));
    let mut benches = source_tree(&root.join("benches"));
    for (marker, source, hyper) in [
        (
            "for &query in RELATION_BENCHMARKS {",
            "relation_benchmark",
            "query.hyper_runner(POLICY)",
        ),
        (
            "for query in LINEAR_PROJECTIONS {",
            "linear_benchmark",
            "query.hyper_runner()",
        ),
        (
            "for query in COMPLEX_BENCHMARKS {",
            "complex_benchmark",
            "query.hyper_runner()",
        ),
        (
            "for query in RATIONAL_BENCHMARKS {",
            "rational_benchmark",
            "query.hyper_runner()",
        ),
        (
            "for query in REAL_BENCHMARKS {",
            "real_benchmark",
            "query.hyper_runner()",
        ),
        (
            "for query in VECTOR_PROJECTIONS {",
            "vector_benchmark",
            "query.hyper_runner()",
        ),
    ] {
        let (_, tail) = benches.split_once(marker).expect("table registration");
        let (registration, _) = tail.split_once("\n    }").expect("end of benchmark loop");
        for call in ["pair(", "query.id()", "query.oracle()", hyper] {
            assert!(registration.contains(call), "{marker} missing {call}");
        }
        let helpers = fs::read_to_string(root.join(format!("src/{source}.rs"))).unwrap();
        let (production, _) = helpers
            .split_once("#[cfg(test)]")
            .expect("fixture regression tests");
        benches.push_str(production);
    }
    // Only credit calls in the production helper after checking that both
    // groups actually invoke the shared Criterion registration.
    let comparable = fs::read_to_string(root.join("benches/comparable.rs")).unwrap();
    let mut registrations = BTreeSet::new();
    for group in comparable.split("for id in [").skip(1) {
        let (ids, rest) = group.split_once("] {").unwrap();
        if rest.trim_start().starts_with("distance(criterion, id);") {
            for id in benchmark_operation_ids(ids) {
                assert!(exactcore_hyper_comparison::DistanceBenchmark::from_id(&id).is_some());
                assert!(registrations.insert(id));
            }
        }
    }
    assert_eq!(registrations.len(), 6);
    let (_, distance) = comparable.split_once("fn distance(").unwrap();
    let (body, _) = distance.split_once("\n}").unwrap();
    assert!(body.contains("DistanceBenchmark::from_id(id)"));
    assert!(body.contains("pair(criterion, id, || query.oracle(), query.hyper_runner())"));
    let distances = fs::read_to_string(root.join("src/distance_benchmark.rs")).unwrap();
    let (production, _) = distances.split_once("#[cfg(test)]").unwrap();
    benches.push_str(production);
    assert!(benches.contains("query.oracle_runner(),"));
    benches.push_str(&fs::read_to_string(root.join("src/triangle_benchmark.rs")).unwrap());
    assert!(benches.contains("planar_benchmark::native_delaunay,"));
    let planar = fs::read_to_string(root.join("src/planar_benchmark.rs")).unwrap();
    let (_, native) = planar.split_once("pub fn native_delaunay()").unwrap();
    let (body, _) = native.split_once("\n}").unwrap();
    assert!(body.contains("crate::empty_circle_triples(&SITES)"));
    benches.push_str(body);
    for symbol in declared {
        let wrappers: &[&str] = match symbol.as_str() {
            "ec_expr_unary_projection" => &["real::unary_projection"],
            "ec_expr_binary_projection" => &["real::binary_projection"],
            "ec_expr_power_projection" => &["real::power_projection"],
            "ec_expr_constant_projection" => &["real::constant_projection"],
            "ec_expr_sign_unary" => &["real::sign"],
            "ec_expr_round" => &["real::round"],
            "ec_rational_binary" => &["rational::binary"],
            "ec_rational_unary" => &["rational::unary"],
            "ec_rational_compare" => &["rational::compare"],
            "ec_rational_parts" => &["rational::parts"],
            "ec_complex_binary" => &["complex::binary"],
            "ec_complex_norm_squared" => &["complex::norm_squared"],
            "ec_polynomial_eval" => &["polynomial::eval"],
            "ec_polynomial_binary_eval" => &["polynomial::binary_eval"],
            "ec_polynomial_derivative_eval" => &["polynomial::derivative_eval"],
            "ec_polynomial_resultant" => &["polynomial::resultant"],
            "ec_polynomial_discriminant" => &["polynomial::discriminant_proxy"],
            "ec_polynomial_gcd_degree" => &["polynomial::gcd_degree"],
            "ec_polynomial_square_free_degree" => &["polynomial::square_free_degree"],
            "ec_polynomial_root_count" => &["polynomial::root_count"],
            "ec_polynomial_root_count_interval" => &["polynomial::root_count_interval"],
            "ec_polynomial_root_interval_projections" => &["polynomial::root_interval_projections"],
            "ec_bivariate_eval" => &["polynomial::bivariate_eval"],
            "ec_bivariate_resultant" => &["polynomial::bivariate_resultant_eval"],
            "ec_triangle3_relation" => &[
                "triangles::coplanar",
                "triangles::reports_containment",
                "triangles::on_edge",
                "triangles::reports_interior",
                "triangles::reports_segment_hit",
                "triangles::reports_line_hit",
                "triangles::reports_triangle_hit",
            ],
            "ec_line3_relation" => &[
                "line3_contains",
                "line3_parallel",
                "line3_skew",
                "line3_reported_dimension",
                "line3_coincident",
            ],
            "ec_segment3_relation" => &[
                "segment3_contains",
                "segment3_reported_dimension",
                "segment3_coincident",
                "segment3_coplanar",
            ],
            "ec_plane3_relation" => &[
                "plane3_contains_point",
                "plane3_side",
                "plane3_contains_line",
                "plane3_line_reported_dimension",
                "plane3_contains_segment",
                "plane3_segment_reported_dimension",
                "plane3_parallel",
                "plane3_reported_dimension",
            ],
            "ec_line2_relation" => &[
                "line2_orientation",
                "line2_contains",
                "line2_parallel",
                "line2_reported_dimension",
                "line2_coincident",
                "line2_vertical",
                "line2_horizontal",
            ],
            "ec_segment2_relation" => &[
                "segment2_contains",
                "segment2_reported_dimension",
                "segment2_coincident",
                "segment2_parallel",
            ],
            _ => &[symbol.strip_prefix("ec_").expect("ec_ prefix")],
        };
        for wrapper in wrappers {
            let call = format!("{wrapper}(");
            assert!(
                tests.contains(&call),
                "native oracle {symbol} has no differential-test call through {wrapper}"
            );
            assert!(
                benches.contains(&call),
                "native oracle {symbol} has no paired benchmark call through {wrapper}"
            );
        }
    }
}

/// Require that each published operation, crate disposition and headline status count agrees with its manifest.
#[test]
fn exhaustive_report_mentions_every_manifest_row_and_crate() {
    let root = project_root();
    let report = fs::read_to_string(root.join("COMPARISON_REPORT.md"))
        .expect("read exhaustive comparison report");
    let comparison_rows = read_tsv(
        &root.join("coverage/comparable-api.tsv"),
        &COMPARISON_HEADER,
    );
    let crate_rows = read_tsv(&root.join("coverage/hyper-crates.tsv"), &CRATE_HEADER);

    for row in &comparison_rows {
        let identifier = &row[0];
        let status = &row[1];
        let table_prefix = format!("| `{identifier}` | {status} |");
        assert!(
            report.lines().any(|line| line.starts_with(&table_prefix)),
            "report lacks the {status} comparison row {identifier}"
        );
    }

    for row in &crate_rows {
        let name = &row[0];
        let status = &row[1];
        let displayed_status = status.replace('-', " ");
        let table_prefix = format!("| `{name}` |");
        let line = report
            .lines()
            .find(|line| line.starts_with(&table_prefix))
            .unwrap_or_else(|| panic!("report lacks the crate disposition for {name}"));
        assert!(
            line.contains(&displayed_status),
            "report crate row for {name} does not preserve status {status}"
        );
    }

    let status_counts = comparison_rows
        .iter()
        .fold(BTreeMap::new(), |mut counts, row| {
            *counts.entry(row[1].as_str()).or_insert(0usize) += 1;
            counts
        });
    for (status, label) in [
        ("matched", "Direct matches"),
        ("adapted", "Adapted/convention matches"),
        ("divergent", "Known divergences"),
        ("blocked", "Unsafe blocked family"),
    ] {
        let count = status_counts.get(status).copied().unwrap_or(0);
        let prefix = format!("| {label} | {count} ");
        assert!(
            report.lines().any(|line| line.starts_with(&prefix)),
            "headline for {status} must report {count} families"
        );
    }
}

/// Count the two documented C surfaces from their headers. The
/// fixture type and references to oracle calls are not constructors.
#[test]
fn report_counts_the_declared_oracle_and_fixture_calls() {
    let root = project_root();
    let oracle = fs::read_to_string(root.join("cpp/exactcore_oracle.h")).unwrap();
    let fixtures = fs::read_to_string(root.join("cpp/exactcore_bench.h")).unwrap();
    let report = fs::read_to_string(root.join("COMPARISON_REPORT.md")).unwrap();
    let queries = c_oracle_symbols(&oracle).len();
    let calls = c_oracle_symbols(&fixtures)
        .into_iter()
        .filter(|s| s.starts_with("ec_benchmark_") && s != "ec_benchmark_fixture")
        .count();
    let row = format!(
        "| Native exactCore C ABI entry points | {} ({queries} oracle + {calls} benchmark-fixture) |",
        queries + calls
    );
    assert!(report.lines().any(|line| line == row), "missing {row}");
}

/// Ensure archived measurements cannot be replayed under different contracts.
/// Invoke the new retained checks twice to catch state changes between calls.
#[test]
fn checked_workloads_replace_archived_ids() {
    for (archive, current) in [
        ("real.sign", "real.sin_sign"),
        ("vector2.wedge", "vector2.wedge_projection"),
        ("geometry2.orientation", "geometry2.orientation.checked"),
        ("geometry2.area", "geometry2.determinant_projection"),
        ("geometry2.incircle", "geometry2.incircle.checked"),
        ("geometry3.orientation", "geometry3.orientation.checked"),
        ("geometry3.volume", "geometry3.determinant_projection"),
        ("vector2.dot", "vector2.dot_projection"),
        ("vector2.norm", "vector2.norm_projection"),
        ("vector3.dot", "vector3.dot_projection"),
        ("vector3.norm", "vector3.norm_projection"),
        ("vector4.dot", "vector4.dot_projection"),
        ("vector4.norm", "vector4.norm_projection"),
        ("vector2.add", "vector2.add_projection"),
        ("vector2.subtract", "vector2.subtract_projection"),
        ("vector3.add", "vector3.add_projection"),
        ("vector3.subtract", "vector3.subtract_projection"),
        ("vector3.cross", "vector3.cross_projection"),
        ("vector4.add", "vector4.add_projection"),
        ("vector4.subtract", "vector4.subtract_projection"),
        ("matrix3.add", "matrix3.add_projection"),
        ("matrix3.subtract", "matrix3.subtract_projection"),
        ("matrix3.multiply", "matrix3.multiply_projection"),
        ("matrix3.transpose", "matrix3.transpose_projection"),
        ("matrix3.determinant", "matrix3.determinant_projection"),
        ("matrix4.add", "matrix4.add_projection"),
        ("matrix4.subtract", "matrix4.subtract_projection"),
        ("matrix4.multiply", "matrix4.multiply_projection"),
        ("matrix4.transpose", "matrix4.transpose_projection"),
        ("matrix4.determinant", "matrix4.determinant_projection"),
        ("matrix3.inverse", "matrix3.inverse_products"),
        ("matrix4.inverse", "matrix4.inverse_products"),
        ("polynomial.evaluate", "polynomial.horner_at_7"),
        ("polynomial.binary_0", "polynomial.sum_at_7"),
        ("polynomial.binary_1", "polynomial.difference_at_7"),
        ("polynomial.binary_2", "polynomial.product_at_7"),
        ("polynomial.binary_3", "polynomial.monic_remainder_at_7"),
        ("polynomial.binary_4", "polynomial.composition_at_7"),
        ("polynomial.derivative", "polynomial.second_derivative_at_7"),
        ("polynomial.resultant", "polynomial.shared_factor_resultant"),
        ("polynomial.gcd", "polynomial.gcd_degree"),
        ("polynomial.square_free", "polynomial.square_free_degree"),
        ("bivariate.evaluate", "bivariate.difference_at_3_7"),
        ("bivariate.resultant", "bivariate.eliminate_second_at_7"),
        ("polynomial.discriminant", "polynomial.cubic_discriminant"),
        ("polynomial.root_count", "polynomial.sturm_total"),
        (
            "polynomial.root_count_interval",
            "polynomial.sturm_closed_1_2",
        ),
        ("polynomial.root_isolation", "polynomial.isolate_cubic"),
    ] {
        assert!(!COMPARABLE_OPERATION_IDS.contains(&archive));
        assert!(exactcore_hyper_comparison::PreparedBenchmark::new(archive).is_err());
        exactcore_hyper_comparison::PreparedBenchmark::new(current)
            .unwrap()
            .run_iterations(2)
            .unwrap_or_else(|error| panic!("failed repeated fixture {current}: {error}"));
        #[cfg(feature = "memory-profile")]
        {
            assert!(exactcore_hyper_comparison::HyperMemoryOperation::new(archive).is_err());
            exactcore_hyper_comparison::HyperMemoryOperation::new(current)
                .unwrap()
                .run_iterations(2);
        }
    }
}

/// Retired probes did not check results or used different setup boundaries.
/// Reusing a name would mix distinct contracts in one measurement directory.
#[test]
fn checked_fixtures_replace_the_unchecked_runs() {
    let mut count = 0;
    for &id in COMPARABLE_OPERATION_IDS {
        if let Some(archive) = id.strip_suffix(".checked") {
            count += 1;
            assert!(!COMPARABLE_OPERATION_IDS.contains(&archive));
            assert!(exactcore_hyper_comparison::PreparedBenchmark::new(archive).is_err());
            exactcore_hyper_comparison::PreparedBenchmark::new(id)
                .unwrap()
                .run_iterations(2)
                .unwrap();
            #[cfg(feature = "memory-profile")]
            {
                assert!(exactcore_hyper_comparison::HyperMemoryOperation::new(archive).is_err());
                exactcore_hyper_comparison::HyperMemoryOperation::new(id)
                    .unwrap()
                    .run_iterations(2);
            }
        }
    }
    assert!(COMPARABLE_OPERATION_IDS.contains(&"triangulation.delaunay_complex.checked"));
    for id in [
        "geometry2.orientation.checked",
        "geometry2.incircle.checked",
        "geometry3.orientation.checked",
        "geometry2.line_point_distance.checked",
        "geometry2.segment_point_distance.checked",
        "geometry3.point_distance.checked",
        "geometry3.line_point_distance.checked",
        "geometry3.segment_point_distance.checked",
        "geometry3.plane_point_distance.checked",
    ] {
        assert!(COMPARABLE_OPERATION_IDS.contains(&id));
    }
    for id in [
        "complex.add.checked",
        "complex.subtract.checked",
        "complex.multiply.checked",
        "complex.divide.checked",
        "complex.norm_squared.checked",
    ] {
        assert!(COMPARABLE_OPERATION_IDS.contains(&id));
    }
    for id in [
        "rational.add.checked",
        "rational.subtract.checked",
        "rational.multiply.checked",
        "rational.divide.checked",
        "rational.negate.checked",
        "rational.absolute.checked",
        "rational.reciprocal.checked",
        "rational.compare.checked",
        "rational.parts.checked",
    ] {
        assert!(COMPARABLE_OPERATION_IDS.contains(&id));
    }
    for query in exactcore_hyper_comparison::real_benchmark::REAL_BENCHMARKS {
        assert!(COMPARABLE_OPERATION_IDS.contains(&query.id()));
        assert_eq!(
            query.id().ends_with(".checked"),
            query.id() != "real.sin_sign"
        );
    }
    assert_eq!(count, 79);
}

/// Cross-check the August suite rows, historical counterexamples and headline.
/// Later regressions and reclassifications belong outside those fixed totals.
#[test]
fn august_suite_inventory_reconciles_with_the_headline() {
    let report = fs::read_to_string(project_root().join("COMPARISON_REPORT.md")).unwrap();
    let (_, inventory) = report
        .split_once("## August test evidence inventory")
        .unwrap();
    let (rows, total) = inventory.split_once("| **Total** |").unwrap();
    let mut passed = 0usize;
    let mut ignored = 0usize;
    let mut suites = BTreeSet::new();
    for row in rows.lines().filter(|row| row.starts_with("| ")).skip(1) {
        let mut cells = row.split('|').skip(1).map(str::trim);
        assert!(suites.insert(cells.next().unwrap()));
        passed += cells.next().unwrap().parse::<usize>().unwrap();
        ignored += cells.next().unwrap().parse::<usize>().unwrap();
    }
    assert_eq!((suites.len(), passed, ignored), (11, 70, 19));
    assert!(total.starts_with(&format!(
        " **{passed}** | **{ignored}** | {} named tests,",
        passed + ignored
    )));
    for (label, count) in [
        ("Passing tests in the August validation", passed),
        ("Ignored counterexample tests", ignored),
    ] {
        let prefix = format!("| {label} | ");
        let values: Vec<_> = report
            .lines()
            .filter_map(|line| line.strip_prefix(&prefix))
            .map(|value| {
                value
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .parse::<usize>()
                    .unwrap()
            })
            .collect();
        assert_eq!(values, [count], "{label}");
    }
    let cases: Vec<_> = report
        .lines()
        .filter(|line| line.starts_with("| `tests/") && line.contains(".rs` | `"))
        .collect();
    assert_eq!(cases.len(), ignored);
    assert!(
        cases
            .iter()
            .any(|line| line.contains("`exactcore_sturm_counts_three_simple_integer_roots`"))
    );
}

/// A call in another suite cannot justify credit for a particular file.
/// Each metric and determinant has one direct Rust wrapper named after the C
/// entry point. Check those calls in every listed test and benchmark
/// source. This textual check does not establish runtime correctness.
#[test]
fn metrics_and_determinants_are_called_in_each_credited_source() {
    let root = project_root();
    let mut metrics = c_oracle_symbols(&fs::read_to_string(root.join("src/metrics.rs")).unwrap());
    assert!(!metrics.is_empty());
    let determinants =
        c_oracle_symbols(&fs::read_to_string(root.join("src/determinants.rs")).unwrap());
    assert_eq!(determinants.len(), 5);
    metrics.extend(determinants);
    let rows = read_tsv(
        &root.join("coverage/comparable-api.tsv"),
        &COMPARISON_HEADER,
    );
    for row in rows {
        for symbol in row[5].split(';').filter(|name| metrics.contains(*name)) {
            let call = format!("{}(", symbol.strip_prefix("ec_").unwrap());
            for path in listed_paths(&row[6]).chain(listed_paths(&row[7])) {
                let source = fs::read_to_string(root.join(path)).unwrap();
                assert!(
                    source.contains(&call),
                    "{} credits {path} with {symbol}",
                    row[0]
                );
            }
        }
    }
}
