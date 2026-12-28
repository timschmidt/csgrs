//! Pin the six native boards to their KiCad sources and check materialization under
//! the declared geometry policies. Routine readiness snapshots omit zone pouring.

#![cfg(all(feature = "drc", feature = "interchange"))]

#[path = "../benches/easyduino_full_pipeline/selection.rs"]
mod selection;

#[path = "../examples/easyduino_native/mod.rs"]
mod easyduino_native;

use std::collections::BTreeMap;
use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use hypercircuit::{
    BoardId, CircuitId, DrcReadinessPolicy, HyperDrcHandoff, KiCadImportOmission,
    KiCadImportOptions, KiCadImportReport, MaterializationOptions, MaterializedCopperIdentity,
    Real, SemanticDocument,
};
use serde::Deserialize;
use sha2::{Digest, Sha256};

/// Upstream identity, license digest and per-board expectations read from the pinned manifest.
#[derive(Debug, Deserialize)]
struct EasyduinoManifest {
    /// URL identifying the upstream hardware repository.
    repository: String,
    /// Full upstream Git revision selected for all six projects.
    commit: String,
    /// Expected SPDX identifier of the retained upstream license.
    license: String,
    /// SHA-256 of the unmodified license file.
    license_sha256: String,
    /// One inventory record for each pinned board.
    boards: Vec<BoardSpec>,
}

/// Independent file digests, semantic counts and expected feature-level readiness totals for one board.
#[derive(Clone, Debug, Deserialize)]
struct BoardSpec {
    /// Fixture directory, JSON basename and example suffix for this board.
    slug: String,
    /// Human-readable upstream board name.
    title: String,
    /// Original project path inside the pinned upstream revision.
    upstream_path: String,
    /// SHA-256 of the KiCad board file.
    pcb_sha256: String,
    /// SHA-256 of the matching KiCad project settings.
    project_sha256: String,
    /// SHA-256 of the checked-in native JSON bytes.
    native_sha256: String,
    /// Current import writer digest when its scalar spelling differs from the historical fixture.
    regenerated_sha256: Option<String>,
    /// Number of nets retained by the circuit.
    nets: usize,
    /// Number of circuit instances retained after import.
    instances: usize,
    /// Number of distinct retained land-pattern definitions.
    land_patterns: usize,
    /// Total pad definitions summed over land patterns.
    pads: usize,
    /// Number of component placements on the PCB.
    placements: usize,
    /// Number of authored route records.
    routes: usize,
    /// Number of authored via records.
    vias: usize,
    /// Number of zone definitions retained before the fast fixture clears them.
    zones: usize,
    /// Number of entries in the physical stackup, including dielectric layers.
    stackup_layers: usize,
    /// Number of net-class rules in the imported board.
    net_classes: usize,
    /// Expected default-readiness violation count in the zone-free run.
    fast_drc_findings: usize,
    /// Expected number of omissions recorded while constructing the feature-level DRC handoff.
    fast_drc_handoff_omissions: usize,
}

/// Locate tracked Easyduino data relative to this crate, independent of the test working
/// directory.
fn fixture_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/easyduino")
}

/// Load the pinned TOML expectations, failing the fixture on missing or malformed data.
fn manifest() -> EasyduinoManifest {
    toml::from_str(
        &fs::read_to_string(fixture_root().join("manifest.toml"))
            .expect("read Easyduino fixture manifest"),
    )
    .expect("decode Easyduino fixture manifest")
}

/// Find the required board record by its fixture slug.
fn spec(slug: &str) -> BoardSpec {
    manifest()
        .boards
        .into_iter()
        .find(|board| board.slug == slug)
        .unwrap_or_else(|| panic!("Easyduino manifest is missing {slug}"))
}

/// Hash the file bytes as lowercase hexadecimal for comparison with the external manifest.
fn sha256(path: &Path) -> String {
    format!(
        "{:x}",
        Sha256::digest(
            fs::read(path)
                .unwrap_or_else(|error| { panic!("read {} for hashing: {error}", path.display()) })
        )
    )
}

/// Import the pinned board and project with matching circuit and board IDs and 0.035 mm copper.
fn import(board: &BoardSpec) -> KiCadImportReport {
    let source = fixture_root().join("upstream").join(&board.slug);
    KiCadImportReport::from_project_paths(
        &source.join("board.kicad_pcb"),
        &source.join("board.kicad_pro"),
        None,
        KiCadImportOptions::new(
            CircuitId::new(format!("easyduino-{}", board.slug)).unwrap(),
            BoardId::new(format!("easyduino-{}", board.slug)).unwrap(),
            (Real::from(35) / Real::from(1_000)).unwrap(),
        ),
    )
    .unwrap_or_else(|error| panic!("import Easyduino {}: {error}", board.slug))
}

/// Decode and validate the checked-in semantic document for one board.
fn native(board: &BoardSpec) -> SemanticDocument {
    let path = fixture_root()
        .join("native")
        .join(format!("{}.hypercircuit.json", board.slug));
    SemanticDocument::from_json(
        &fs::read_to_string(&path)
            .unwrap_or_else(|error| panic!("read {}: {error}", path.display())),
    )
    .unwrap_or_else(|error| panic!("decode native Easyduino {}: {error}", board.slug))
}

/// Check native electrical and physical inventories against the manifest, counting pads by
/// definition.
fn assert_counts(board: &BoardSpec, document: &SemanticDocument) {
    let layout = document.pcb.as_ref().expect("Easyduino fixture has a PCB");
    assert_eq!(
        document.circuit.nets.len(),
        board.nets,
        "{} nets",
        board.slug
    );
    assert_eq!(
        document.circuit.instances.len(),
        board.instances,
        "{} instances",
        board.slug
    );
    assert_eq!(
        layout.land_patterns.len(),
        board.land_patterns,
        "{} land patterns",
        board.slug
    );
    assert_eq!(
        layout
            .land_patterns
            .iter()
            .map(|pattern| pattern.pads.len())
            .sum::<usize>(),
        board.pads,
        "{} pads",
        board.slug
    );
    assert_eq!(
        layout.placements.len(),
        board.placements,
        "{} placements",
        board.slug
    );
    assert_eq!(layout.routes.len(), board.routes, "{} routes", board.slug);
    assert_eq!(layout.vias.len(), board.vias, "{} vias", board.slug);
    assert_eq!(layout.zones.len(), board.zones, "{} zones", board.slug);
    assert_eq!(
        layout.stackup.layers.len(),
        board.stackup_layers,
        "{} stackup layers",
        board.slug
    );
    assert_eq!(
        layout.rules.net_classes.len(),
        board.net_classes,
        "{} net classes",
        board.slug
    );
}

/// Match both fixture directories, all six example entry points, upstream revision and license
/// digest.
#[test]
fn manifest_pins_the_complete_easyduino_repository_inventory() {
    let manifest = manifest();
    assert_eq!(manifest.repository, "https://github.com/Hanqaqa/Easyduino");
    assert_eq!(manifest.commit, "53b14b66d64f25c55f88971c1c1b51656126bd30");
    assert_eq!(manifest.license, "CERN-OHL-P-2.0");
    assert_eq!(manifest.boards.len(), 6);
    assert_eq!(
        sha256(&fixture_root().join("UPSTREAM_LICENSE.txt")),
        manifest.license_sha256
    );

    let expected = manifest
        .boards
        .iter()
        .map(|board| board.slug.clone())
        .collect::<BTreeSet<_>>();
    assert_eq!(
        expected,
        BTreeSet::from([
            "nano".into(),
            "uno".into(),
            "esp32".into(),
            "esp32s3".into(),
            "rp2040".into(),
            "stm32f103".into(),
        ])
    );

    let upstream = fs::read_dir(fixture_root().join("upstream"))
        .unwrap()
        .map(|entry| entry.unwrap().file_name().to_string_lossy().into_owned())
        .collect::<BTreeSet<_>>();
    assert_eq!(upstream, expected);
    let native = fs::read_dir(fixture_root().join("native"))
        .unwrap()
        .map(|entry| {
            entry
                .unwrap()
                .file_name()
                .to_string_lossy()
                .trim_end_matches(".hypercircuit.json")
                .to_owned()
        })
        .collect::<BTreeSet<_>>();
    assert_eq!(native, expected);

    for board in &manifest.boards {
        assert!(!board.title.is_empty());
        assert!(!board.upstream_path.is_empty());
        assert!(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("examples")
                .join(format!("easyduino_{}.rs", board.slug))
                .is_file(),
            "native example is missing for {}",
            board.slug
        );
    }
}

/// Catch stale release evidence without pouring zones. Both runs use the same
/// default check plan and policy. Their outcomes and findings may differ.
/// Compare totals within the release since a finding can use a different
/// name from the check that emitted it.
#[test]
fn ordinary_release_tracks_the_default_check_plan_and_accounts_for_every_finding() {
    let root = fixture_root();
    let releases: Vec<serde_json::Value> =
        serde_json::from_slice(&fs::read(root.join("ordinary-release.json")).unwrap()).unwrap();
    let boards = manifest().boards;
    assert_eq!(releases.len(), boards.len());
    for (release, board) in releases.iter().zip(boards) {
        let slug = board.slug;
        assert_eq!(release["board"], slug);
        let path = root.join("fast-drc").join(format!("{slug}.json"));
        let fast: serde_json::Value = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
        assert_eq!(
            release["capability_profile"], fast["capability_profile"],
            "{slug}"
        );
        assert_eq!(
            release["coverage"]["registry_version"], fast["coverage"]["registry_version"],
            "{slug}"
        );
        let checks = release["coverage"]["checks"].as_array().unwrap();
        let expected = fast["coverage"]["checks"].as_array().unwrap();
        assert_eq!(checks.len(), expected.len(), "{slug}");
        for (actual, planned) in checks.iter().zip(expected) {
            for key in [
                "check",
                "check_version",
                "tool",
                "tool_version",
                "policy_digest",
            ] {
                assert_eq!(
                    actual.get(key).unwrap(),
                    &planned[key],
                    "{slug} {} {key}",
                    planned["check"]
                );
            }
        }
        let reported = release["finding_counts"]
            .as_object()
            .unwrap()
            .values()
            .map(|count| count.as_u64().unwrap())
            .sum::<u64>();
        let accounted = checks
            .iter()
            .map(|check| check["finding_count"].as_u64().unwrap())
            .sum::<u64>();
        assert_eq!(reported, accounted, "{slug} ordinary release findings");
    }
}

/// Check file hashes, circuit and layout validity, named copper connectivity, and complete
/// native document equality.
#[test]
fn pinned_kicad_projects_import_to_exact_native_semantic_fixtures() {
    for board in manifest().boards {
        let source = fixture_root().join("upstream").join(&board.slug);
        let native_path = fixture_root()
            .join("native")
            .join(format!("{}.hypercircuit.json", board.slug));
        assert_eq!(sha256(&source.join("board.kicad_pcb")), board.pcb_sha256);
        assert_eq!(
            sha256(&source.join("board.kicad_pro")),
            board.project_sha256
        );
        assert_eq!(sha256(&native_path), board.native_sha256);

        let imported = import(&board);
        assert!(
            imported.circuit.validate().is_valid(),
            "{} imported circuit",
            board.slug
        );
        assert!(
            imported.layout.validate(&imported.circuit).is_valid(),
            "{} imported layout",
            board.slug
        );
        assert!(!imported.numeric_imports.is_empty());
        assert!(
            !imported
                .omissions
                .iter()
                .any(|omission| matches!(omission, KiCadImportOmission::UnconnectedCopper { .. })),
            "{} lost named KiCad copper connectivity: {:?}",
            board.slug,
            imported.omissions
        );

        let imported_document = SemanticDocument::new(imported.circuit, None)
            .unwrap()
            .with_pcb(imported.layout)
            .unwrap();
        let generated = imported_document.to_json_pretty().unwrap();
        assert_eq!(
            format!("{:x}", Sha256::digest(generated.as_bytes())),
            board
                .regenerated_sha256
                .as_ref()
                .unwrap_or(&board.native_sha256)
                .as_str(),
            "{} fresh import serialization",
            board.slug
        );
        let native_document = native(&board);
        assert_counts(&board, &native_document);
        assert_eq!(
            native_document, imported_document,
            "{} native fixture diverged from its pinned KiCad import",
            board.slug
        );
    }
}

/// Clear zones in a working layout and disable aggregate layer images. Compare the source-level
/// readiness report, coverage and finding identities with the board snapshot. Setting
/// `UPDATE_HYPERCIRCUIT_EASYDUINO_SNAPSHOTS` writes the snapshot before the final count check.
fn run_fast_hyperdrc(slug: &str) {
    let board = spec(slug);
    let document = native(&board);
    let mut layout = document.pcb.as_ref().unwrap().clone();
    assert_eq!(layout.zones.len(), board.zones);

    // Authored zones are parity-tested above. The explicit full benchmark
    // retains and re-pours them; routine DRC covers every independently
    // authored pad, route, via, drill, placement, rule, and stackup fact.
    layout.zones.clear();
    let materialized = layout
        .materialize(
            &document.circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions {
                aggregate_layer_images: false,
                ..MaterializationOptions::default()
            },
        )
        .unwrap_or_else(|error| panic!("materialize Easyduino {slug}: {error}"));
    assert!(!materialized.layer_images_aggregated);
    assert!(materialized.copper_layers.is_empty());
    assert!(materialized.process_layers.is_empty());
    assert!(materialized.copper_features.len() >= board.routes + board.vias);

    // Board centers computed from the source (at ...) tokens by hand.
    // Check every land of a through pad, including its inner layers.
    let centers: &[(&str, &str, &str, &str, usize)] = match slug {
        "nano" => &[
            ("J2", "6", "179.26", "101.04", 1),
            ("A1", "30", "179.07", "106.1225", 4),
        ],
        "uno" => &[("A1", "32", "125.01", "62.98", 4)],
        "esp32" => &[("C7", "1", "154.4", "98.5275", 1)],
        "esp32s3" => &[("D3", "1", "144.15", "113.415", 1)],
        "stm32f103" => &[("D1", "1", "141.986", "116.561", 1)],
        "rp2040" => &[("C10", "1", "140.475", "98.555", 1)],
        _ => panic!("missing pad anchor for {slug}"),
    };
    for &(reference, number, x, y, lands) in centers {
        let expected = hyperlattice::Point2::new(x.parse().unwrap(), y.parse().unwrap());
        let mut layers = Vec::new();
        for feature in &materialized.copper_features {
            if let MaterializedCopperIdentity::Pad { instance, pad, .. } = &feature.identity
                && instance.as_str() == reference
                && pad.as_str() == number
            {
                assert_eq!(feature.anchor, expected, "{slug} {reference}.{number}");
                layers.push(feature.layer.0);
            }
        }
        layers.sort_unstable();
        assert_eq!(layers.len(), lands, "{slug} {reference}.{number}");
        if lands == 4 {
            assert_eq!(layers, [0, 1, 2, 3]);
        }
    }

    // These single-face lands name B.Cu explicitly in the pinned boards.
    // Their board ID is 3. Check individual pads before comparing DRC totals.
    let rear_pads: &[(&str, &[&str])] = match slug {
        "nano" => &[("J2", &["1", "2", "3", "4", "5", "6"])],
        "rp2040" => &[("TP5", &["1"]), ("TP6", &["1"]), ("TP7", &["1"])],
        _ => &[],
    };
    for &(reference, pads) in rear_pads {
        let mut lands = materialized
            .copper_features
            .iter()
            .filter_map(|feature| match &feature.identity {
                MaterializedCopperIdentity::Pad { instance, pad, .. }
                    if instance.as_str() == reference =>
                {
                    Some((pad.as_str(), feature.layer.0))
                }
                _ => None,
            })
            .collect::<Vec<_>>();
        lands.sort_unstable();
        assert_eq!(
            lands,
            pads.iter().map(|&id| (id, 3)).collect::<Vec<_>>(),
            "{slug} {reference} lands"
        );
    }

    let mut expected = Vec::new();
    for route in &layout.routes {
        expected.push(("route", route.id.as_str(), route.layer.0, Some(&route.net)));
    }
    for via in &layout.vias {
        for layer in via.start_layer.0..=via.end_layer.0 {
            expected.push(("via", via.id.as_str(), layer, Some(&via.net)));
        }
    }
    let mut observed = Vec::new();
    for feature in &materialized.copper_features {
        let (kind, id) = match &feature.identity {
            MaterializedCopperIdentity::Route(id) => ("route", id.as_str()),
            MaterializedCopperIdentity::Via(id) => ("via", id.as_str()),
            MaterializedCopperIdentity::Zone(_) => panic!("{slug} retained a zone in the fast run"),
            MaterializedCopperIdentity::Pad { .. } | MaterializedCopperIdentity::Artwork { .. } => {
                continue;
            }
        };
        observed.push((kind, id, feature.layer.0, feature.net.as_ref()));
    }
    expected.sort_unstable();
    observed.sort_unstable();
    assert_eq!(observed, expected, "{slug} route and via copper ownership");

    let handoff = HyperDrcHandoff::from_materialization(&layout, &materialized);
    assert_eq!(
        handoff.omissions.len(),
        board.fast_drc_handoff_omissions,
        "{slug} HyperDRC handoff omissions"
    );
    let readiness = handoff
        .run_readiness(&DrcReadinessPolicy::default())
        .unwrap();
    let finding_count = readiness.violations.len();
    let mut finding_counts = BTreeMap::<String, usize>::new();
    let violations = readiness
        .violations
        .iter()
        .map(|violation| {
            *finding_counts
                .entry(violation.check().to_owned())
                .or_default() += 1;
            serde_json::json!({
                "check": violation.check(),
                "severity": violation.severity(),
                "evidence_id": violation.evidence_id(),
                "subjects": violation.subjects(),
            })
        })
        .collect::<Vec<_>>();
    let snapshot = serde_json::json!({
        "board": slug,
        "capability_profile": {
            "id": readiness.capability_profile_id,
            "revision": readiness.capability_profile_revision,
            "digest": readiness.capability_profile_digest,
        },
        "handoff_omissions": handoff.omissions.iter().map(|value| format!("{value:?}")).collect::<Vec<_>>(),
        "coverage": readiness.coverage,
        "finding_counts": finding_counts,
        "violations": violations,
    });
    let mut snapshot_bytes = serde_json::to_vec_pretty(&snapshot).unwrap();
    snapshot_bytes.push(b'\n');
    let snapshot_path = fixture_root().join("fast-drc").join(format!("{slug}.json"));
    if std::env::var_os("UPDATE_HYPERCIRCUIT_EASYDUINO_SNAPSHOTS").is_some() {
        fs::create_dir_all(snapshot_path.parent().unwrap()).unwrap();
        fs::write(&snapshot_path, &snapshot_bytes).unwrap();
    } else {
        assert_eq!(
            snapshot_bytes,
            fs::read(&snapshot_path).unwrap_or_else(|error| panic!(
                "read {}: {error}; regenerate with UPDATE_HYPERCIRCUIT_EASYDUINO_SNAPSHOTS=1",
                snapshot_path.display()
            )),
            "{slug} HyperDRC coverage/finding snapshot changed"
        );
    }
    assert_eq!(
        finding_count, board.fast_drc_findings,
        "{slug} HyperDRC findings"
    );
}

/// Materialize the placed Nano with zones and aggregate images under both policies. Check
/// certainty, copper set equality and process-layer correspondence.
#[test]
fn nano_full_fidelity_aggregate_obeys_the_selected_predicate_policy() {
    let board = spec("nano");
    let document = native(&board);
    let mut layout = document.pcb.as_ref().unwrap().clone();
    let placement = layout.resolve_placement_constraints(&document.circuit);
    assert!(placement.is_satisfied());
    layout.placements = placement.placements;
    let strict = layout
        .materialize(
            &document.circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .expect("full-fidelity Nano materialization must complete");
    // The pinned Nano routes occupy F.Cu, both inner layers, and B.Cu.
    assert_eq!(
        strict
            .copper_layers
            .iter()
            .map(|layer| layer.layer.0)
            .collect::<Vec<_>>(),
        [0, 1, 2, 3],
    );
    // Regularized aggregation no longer needs the symbolic ordering that once
    // blocked this board, so every strict copper aggregate completes.
    assert!(
        strict
            .copper_layers
            .iter()
            .all(|layer| layer.blocker.is_none() && layer.copper.is_some()),
        "strict aggregation must complete without an approximate decision"
    );
    assert_eq!(
        strict.predicate_certainty,
        csgrs::GeometryCertainty::Certified
    );

    let materialized = layout
        .materialize(
            &document.circuit,
            &hypercircuit::MaterializationContext::APPROXIMATE_512,
            MaterializationOptions::default(),
        )
        .expect("policy-authorized Nano materialization must complete");
    // Permission to approximate is not consumption: nothing needed it.
    assert_eq!(
        materialized.predicate_certainty,
        csgrs::GeometryCertainty::Certified
    );
    assert!(materialized.layer_images_aggregated);
    for (strict_layer, approximate_layer) in
        strict.copper_layers.iter().zip(&materialized.copper_layers)
    {
        let (Some(strict_copper), Some(approximate_copper)) =
            (&strict_layer.copper, &approximate_layer.copper)
        else {
            panic!("both policies must aggregate {:?}", strict_layer.layer);
        };
        assert!(
            strict_copper
                .boolean_region(approximate_copper, hypercurve::BooleanOp::Xor)
                .unwrap()
                .is_empty(),
            "both policies must aggregate the same copper on {:?}",
            strict_layer.layer
        );
    }
    assert_eq!(strict.copper_layers.len(), materialized.copper_layers.len());
    for (strict_layer, approximate_layer) in
        strict.copper_layers.iter().zip(&materialized.copper_layers)
    {
        assert_eq!(strict_layer.layer, approximate_layer.layer);
        assert_eq!(
            strict_layer.source_feature_count,
            approximate_layer.source_feature_count
        );
        assert_eq!(
            approximate_layer.copper.is_none(),
            approximate_layer.blocker.is_some(),
            "a copper aggregate must contain geometry or retain its blocker"
        );
    }
    assert_eq!(
        strict.process_layers.len(),
        materialized.process_layers.len()
    );
    for (strict_layer, approximate_layer) in strict
        .process_layers
        .iter()
        .zip(&materialized.process_layers)
    {
        assert_eq!(strict_layer.role, approximate_layer.role);
        assert_eq!(
            strict_layer.source_feature_count,
            approximate_layer.source_feature_count
        );
        assert_eq!(
            approximate_layer.image.is_none(),
            approximate_layer.blocker.is_some(),
            "a process aggregate must contain geometry or retain its blocker"
        );
    }
}

/// Register one fast snapshot comparison per board so a failure names the affected fixture.
macro_rules! easyduino_hyperdrc_test {
    ($name:ident, $slug:literal) => {
        #[doc = concat!("Compare feature-level DRC coverage and finding identities for Easyduino ", $slug, ".")]
        #[test]
        fn $name() {
            run_fast_hyperdrc($slug);
        }
    };
}

easyduino_hyperdrc_test!(nano_runs_end_to_end_through_hyperdrc, "nano");
easyduino_hyperdrc_test!(uno_runs_end_to_end_through_hyperdrc, "uno");
easyduino_hyperdrc_test!(esp32_runs_end_to_end_through_hyperdrc, "esp32");
easyduino_hyperdrc_test!(esp32s3_runs_end_to_end_through_hyperdrc, "esp32s3");
easyduino_hyperdrc_test!(rp2040_runs_end_to_end_through_hyperdrc, "rp2040");
easyduino_hyperdrc_test!(stm32f103_runs_end_to_end_through_hyperdrc, "stm32f103");

/// A valid circuit-only document has no physical layout to materialize.
/// The shared example runner must propagate the missing-PCB diagnostic.
#[test]
fn native_example_reports_missing_pcb() {
    let circuit = hypercircuit::Circuit::new(
        CircuitId::new("boardless").unwrap(),
        hypercircuit::TransientPolicy::Static,
        hypercircuit::AdapterKind::Dc,
    );
    let json = SemanticDocument::new(circuit, None)
        .unwrap()
        .to_json_pretty()
        .unwrap();
    let error = easyduino_native::run("boardless", &json).unwrap_err();
    assert!(matches!(
        error.downcast_ref::<hypercircuit::ReleaseError>(),
        Some(hypercircuit::ReleaseError::MissingPcb)
    ));
}

/// A profile can run the registry, one named check, or explicitly zero checks.
/// Misspelled selectors and checks on a different stage must fail before work starts.
#[test]
fn benchmark_selection_names_the_work_it_will_run() {
    use hyperdrc::Check;
    use selection::Stage;
    assert_eq!(Stage::select(None, None).unwrap(), Stage::Release);
    for (name, expected) in [
        ("release", Stage::Release),
        ("materialize", Stage::Materialize),
        ("cam", Stage::Cam),
    ] {
        assert_eq!(Stage::select(Some(name), None).unwrap(), expected);
        assert!(Stage::select(Some(name), Some("none")).is_err());
    }
    assert_eq!(
        Stage::select(Some("profile"), None).unwrap(),
        Stage::Profile(hyperdrc::default_checks())
    );
    assert_eq!(
        Stage::select(Some("profile"), Some("none")).unwrap(),
        Stage::Profile(&[])
    );
    assert_eq!(
        Stage::select(Some("profile"), Some("copper-overlap")).unwrap(),
        Stage::Profile(&[Check::CopperOverlap])
    );
    assert!(Stage::select(Some("profile"), Some("copper-overlpa")).is_err());
    assert!(Stage::select(Some("proifle"), None).is_err());
    assert!(Stage::select(None, Some("none")).is_err());
}
