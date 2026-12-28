//! Run the shipped command against retained native designs and a manifest-selected provider.

#![cfg(all(feature = "drc", feature = "interchange"))]

use std::fs;
use std::path::Path;
use std::process::{Command, Output};

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, Circuit, CircuitId, DifferentialPair, DifferentialPairId,
    Net, NetClass, NetClassId, NetId, PcbDesignRules, PcbLayout, PcbRoute, PcbStackup, Real,
    RouteId, SemanticDocument, TransientPolicy,
};
use hyperlattice::Point2;
use hyperpath::{LinePathSegment, TraceLayer};

/// Build a static empty circuit and one-layer rectangular PCB with no release findings.
fn project_fixture() -> SemanticDocument {
    let circuit = Circuit::new(
        CircuitId::new("cli-fixture").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    );
    let pcb = PcbLayout {
        id: BoardId::new("cli-fixture").unwrap(),
        outline: BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        stackup: PcbStackup::single_layer(Real::one(), None),
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(pcb)
        .unwrap()
}

/// Route a single 50-ohm target over a two-layer stack requiring external FR4 material evidence.
fn controlled_impedance_project_fixture() -> SemanticDocument {
    let signal = NetId::new("RF").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("controlled-cli-fixture").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: signal.clone(),
        is_ground: false,
    });
    let exact_ratio =
        |numerator, denominator| (Real::from(numerator) / Real::from(denominator)).unwrap();
    let mut pcb = PcbLayout::new(
        BoardId::new("controlled-cli-fixture").unwrap(),
        BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::two_layer(
            exact_ratio(35, 1_000),
            exact_ratio(18, 100),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        ),
    );
    pcb.routes.push(PcbRoute {
        id: RouteId::new("rf-route").unwrap(),
        net: signal.clone(),
        layer: TraceLayer(0),
        width: exact_ratio(32, 100),
        segments: vec![
            LinePathSegment::new(
                Point2::new(Real::one(), Real::from(5)),
                Point2::new(Real::from(19), Real::from(5)),
                hyperlimit::PredicatePolicy::STRICT,
            )
            .expect("exact route endpoints are strictly orderable")
            .into(),
        ],
    });
    pcb.rules.net_classes.push(NetClass {
        id: NetClassId::new("controlled-rf").unwrap(),
        parent: None,
        nets: vec![signal],
        min_trace_width: None,
        preferred_trace_width: None,
        min_clearance: None,
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: None,
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: Some(Real::from(50)),
        impedance_tolerance_ohms: Some(Real::from(10)),
        requires_reference_plane: false,
    });
    SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(pcb)
        .unwrap()
}

/// Route two parallel traces with a 90-ohm differential target and a 5-ohm tolerance.
fn differential_impedance_project_fixture() -> SemanticDocument {
    let positive = NetId::new("USB_D+").unwrap();
    let negative = NetId::new("USB_D-").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("differential-cli-fixture").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: positive.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: negative.clone(),
        is_ground: false,
    });
    let exact_ratio =
        |numerator, denominator| (Real::from(numerator) / Real::from(denominator)).unwrap();
    let mut pcb = PcbLayout::new(
        BoardId::new("differential-cli-fixture").unwrap(),
        BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::two_layer(
            exact_ratio(35, 1_000),
            exact_ratio(18, 100),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        ),
    );
    for (id, net, y) in [
        ("usb-positive", positive.clone(), exact_ratio(4, 1)),
        ("usb-negative", negative.clone(), exact_ratio(45, 10)),
    ] {
        pcb.routes.push(PcbRoute {
            id: RouteId::new(id).unwrap(),
            net,
            layer: TraceLayer(0),
            width: exact_ratio(32, 100),
            segments: vec![
                LinePathSegment::new(
                    Point2::new(Real::one(), y.clone()),
                    Point2::new(Real::from(19), y),
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .expect("exact route endpoints are strictly orderable")
                .into(),
            ],
        });
    }
    pcb.rules.differential_pairs.push(DifferentialPair {
        id: DifferentialPairId::new("usb-data").unwrap(),
        positive,
        negative,
        spacing: exact_ratio(18, 100),
        max_skew: Some(exact_ratio(1, 10)),
        target_impedance_ohms: Some(Real::from(90)),
        impedance_tolerance_ohms: Some(Real::from(5)),
        neckdown: None,
    });
    SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(pcb)
        .unwrap()
}

/// Launch the compiled CLI in the given directory and capture stdout, stderr and status.
fn invoke_in(directory: &Path, arguments: &[&Path]) -> Output {
    let mut command = Command::new(env!("CARGO_BIN_EXE_hypercircuit"));
    command.current_dir(directory);
    for argument in arguments {
        command.arg(argument);
    }
    command.output().unwrap()
}

/// Include both captured streams in the assertion when a command exits unsuccessfully.
fn assert_success(output: &Output) {
    assert!(
        output.status.success(),
        "status {:?}\nstdout:\n{}\nstderr:\n{}",
        output.status.code(),
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
}

/// An existing design in the subcommand position must never start a build.
/// Argument errors leave both the release destination and the design alone.
#[test]
fn release_requires_an_explicit_subcommand() {
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path();
    let design = root.join("board.json");
    let json = project_fixture().to_json_pretty().unwrap();
    fs::write(&design, &json).unwrap();
    let destination = root.join("artifacts");
    let release = Path::new("release");
    let result = invoke_in(root, &[release, &design, &destination]);
    assert_eq!(result.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&result.stderr).contains("unknown release subcommand"));
    assert!(!destination.exists());
    assert_eq!(fs::read_to_string(&design).unwrap(), json);

    let missing = invoke_in(root, &[release]);
    assert_eq!(missing.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&missing.stderr).contains("release subcommand required"));
    let help = invoke_in(root, &[Path::new("--help")]);
    assert_success(&help);
    let usage = String::from_utf8(help.stdout).unwrap();
    assert!(usage.contains("hypercircuit release build "));
    assert!(!usage.contains("hypercircuit release <"));
}

/// A retired spelling must not replace a file supplied as snapshot output.
#[test]
fn only_snapshot_writes_the_semantic_document() {
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path();
    let design = root.join("board.json");
    let output = root.join("snapshot.json");
    fs::write(&design, project_fixture().to_json_pretty().unwrap()).unwrap();
    fs::write(&output, "preserve").unwrap();
    let result = invoke_in(
        root,
        &[Path::new("ir"), &design, Path::new("--out"), &output],
    );
    assert_eq!(result.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&result.stderr).contains("unknown command"));
    assert_eq!(fs::read_to_string(&output).unwrap(), "preserve");
    assert_success(&invoke_in(
        root,
        &[Path::new("snapshot"), &design, Path::new("--out"), &output],
    ));
    assert_eq!(
        SemanticDocument::from_json(&fs::read_to_string(&output).unwrap()).unwrap(),
        project_fixture()
    );
}

/// Check direct and project input, export files, verify the release directory and ZIP, and compare their cores after signing.
#[test]
fn retained_project_cli_checks_exports_and_releases_one_document() {
    let fixture = tempfile::tempdir().unwrap();
    let directory = fixture.path();
    let document = directory.join("design.json");
    fs::write(
        &document,
        project_fixture().to_json_pretty().unwrap().as_bytes(),
    )
    .unwrap();
    fs::write(
        directory.join("hypercircuit.toml"),
        r#"schema = "org.hypercircuit.project"
version = 1

[project]
name = "cli-project"
version = "0.1.0"
default-design = "main"

[designs.main]
provider = "command"
command = ["cat", "design.json"]
"#,
    )
    .unwrap();
    let nested = directory.join("nested");
    fs::create_dir(&nested).unwrap();

    let check = invoke_in(directory, &[Path::new("check"), &document]);
    assert_success(&check);
    assert!(String::from_utf8_lossy(&check.stdout).contains("0 release blocker(s)"));

    let project_check = invoke_in(&nested, &[Path::new("check")]);
    assert_success(&project_check);
    assert!(String::from_utf8_lossy(&project_check.stdout).contains("0 release blocker(s)"));

    let named_snapshot = directory.join("named-snapshot.json");
    assert_success(&invoke_in(
        directory,
        &[
            Path::new("snapshot"),
            Path::new("main"),
            Path::new("--out"),
            &named_snapshot,
        ],
    ));
    assert_eq!(
        SemanticDocument::from_json(&fs::read_to_string(&named_snapshot).unwrap()).unwrap(),
        project_fixture()
    );

    let snapshot = directory.join("snapshot.json");
    assert_success(&invoke_in(
        directory,
        &[Path::new("snapshot"), Path::new("--out"), &snapshot],
    ));
    assert_eq!(
        fs::read(&named_snapshot).unwrap(),
        fs::read(&snapshot).unwrap()
    );

    let bom = directory.join("provider-bom.csv");
    assert_success(&invoke_in(
        directory,
        &[Path::new("bom"), Path::new("--out"), &bom],
    ));
    assert_eq!(
        fs::read_to_string(&bom).unwrap(),
        "quantity,references,part,model,land_pattern\n"
    );

    let board = directory.join("review.kicad_pcb");
    let kicad = invoke_in(
        directory,
        &[Path::new("export-kicad"), Path::new("main"), &board],
    );
    assert_success(&kicad);
    assert!(fs::read_to_string(&board).unwrap().contains("(kicad_pcb"));

    let preview = directory.join("review.svg");
    assert_success(&invoke_in(
        directory,
        &[Path::new("export-svg"), Path::new("main"), &preview],
    ));
    assert!(fs::read_to_string(&preview).unwrap().contains("<svg"));

    let release_directory = directory.join("release");
    let release = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("build"),
            Path::new("main"),
            &release_directory,
        ],
    );
    assert_success(&release);
    assert!(release_directory.join("assembly/bom.csv").is_file());
    assert!(
        release_directory
            .join("assembly/pick-and-place.csv")
            .is_file()
    );
    assert!(release_directory.join("assembly/dnp.csv").is_file());
    assert!(
        release_directory
            .join("manufacturing-release.json")
            .is_file()
    );
    assert!(
        fs::read_dir(release_directory.join("fabrication"))
            .unwrap()
            .filter_map(Result::ok)
            .any(|entry| entry
                .file_name()
                .to_string_lossy()
                .ends_with("-manifest.json"))
    );
    let verify = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("verify"),
            &release_directory,
        ],
    );
    assert_success(&verify);
    assert!(String::from_utf8_lossy(&verify.stdout).contains("verified sha256:"));
    let compare = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("compare"),
            &release_directory,
            &release_directory,
        ],
    );
    assert_success(&compare);
    assert!(String::from_utf8_lossy(&compare.stdout).contains("identical releases"));
    let inspect = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("inspect"),
            &release_directory,
        ],
    );
    assert_success(&inspect);
    assert!(
        String::from_utf8_lossy(&inspect.stdout).contains("hypercircuit.manufacturing-release")
    );
    let inspected: hypercircuit::ManufacturingReleaseManifest =
        serde_json::from_slice(&inspect.stdout).unwrap();
    let on_disk =
        fs::read(release_directory.join(hypercircuit::MANUFACTURING_RELEASE_MANIFEST_PATH))
            .unwrap();
    assert_eq!(inspected, serde_json::from_slice(&on_disk).unwrap());
    assert_eq!(inspected.core.digest().unwrap(), inspected.core_digest);
    let release_zip = directory.join("release.zip");
    assert_success(&invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("build"),
            Path::new("main"),
            &release_zip,
        ],
    ));
    assert!(release_zip.is_file());
    assert_success(&invoke_in(
        directory,
        &[Path::new("release"), Path::new("verify"), &release_zip],
    ));
    let signing_seed = directory.join("release-signing-seed.hex");
    fs::write(&signing_seed, "07".repeat(32)).unwrap();
    let sign = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("sign"),
            &release_zip,
            Path::new("--key-id"),
            Path::new("test-release-key"),
            Path::new("--seed-file"),
            &signing_seed,
        ],
    );
    assert_success(&sign);
    assert!(String::from_utf8_lossy(&sign.stdout).contains("signed sha256:"));
    assert_success(&invoke_in(
        directory,
        &[Path::new("release"), Path::new("verify"), &release_zip],
    ));
    let archive_compare = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("compare"),
            &release_directory,
            &release_zip,
        ],
    );
    assert_success(&archive_compare);
    assert!(String::from_utf8_lossy(&archive_compare.stdout).contains("identical release cores"));
}

/// A release with missing material evidence is readable but not ready.
/// Exercise the CLI's extension rule, distinguish verification from
/// inspection, and compare both transports of the same blocked design.
#[test]
fn blocked_release_transport_preserves_readiness() {
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path();
    let design = root.join("controlled.json");
    fs::write(
        &design,
        controlled_impedance_project_fixture()
            .to_json_pretty()
            .unwrap(),
    )
    .unwrap();
    let archive = root.join("board.ZiP");
    let folder = root.join(".zip");
    let release = Path::new("release");
    for path in [&archive, &folder] {
        let built = invoke_in(root, &[release, Path::new("build"), &design, path]);
        assert_eq!(built.status.code(), Some(2), "{built:?}");
        assert!(String::from_utf8_lossy(&built.stdout).contains("DrcHandoffOmissions(2)"));
        let verified = invoke_in(root, &[release, Path::new("verify"), path]);
        assert_eq!(verified.status.code(), Some(2), "{verified:?}");
        assert!(String::from_utf8_lossy(&verified.stdout).contains("release blockers retained"));
        let inspect = invoke_in(root, &[release, Path::new("inspect"), path]);
        assert_success(&inspect);
        let manifest: hypercircuit::ManufacturingReleaseManifest =
            serde_json::from_slice(&inspect.stdout).unwrap();
        assert!(!manifest.core.release_clean);
        assert!(!manifest.core.release_blockers.is_empty());
    }
    assert!(archive.is_file());
    assert!(folder.is_dir());
    let compared = invoke_in(root, &[release, Path::new("compare"), &archive, &folder]);
    assert_success(&compared);
    assert!(String::from_utf8_lossy(&compared.stdout).contains("identical releases"));
    let missing = invoke_in(
        root,
        &[release, Path::new("verify"), &root.join("absent.zip")],
    );
    assert_eq!(missing.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&missing.stderr).contains("release verification failed"));
}

/// Check single-ended and differential targets, DRC blockers for mismatches and the
/// original scalar diagnostic for a malformed material value in the project manifest.
#[test]
fn project_cli_uses_manifest_material_evidence_for_controlled_impedance_release() {
    let fixture = tempfile::tempdir().unwrap();
    let directory = fixture.path();
    let document = directory.join("controlled.json");
    fs::write(
        &document,
        controlled_impedance_project_fixture()
            .to_json_pretty()
            .unwrap()
            .as_bytes(),
    )
    .unwrap();
    fs::write(
        directory.join("hypercircuit.toml"),
        r#"schema = "org.hypercircuit.project"
version = 1

[project]
name = "controlled-project"
version = "0.1.0"
default-design = "main"

[designs.main]
provider = "command"
command = ["cat", "controlled.json"]

[[pcb-materials]]
handle = "hyperphysics:FR4"
relative-permittivity = "21/5"
loss-tangent = "0.018"
source-authority = "laminate-manufacturer"
source-locator = "datasheet/revision-a"
source-freshness = "2026-06"
condition = "1 MHz nominal"
"#,
    )
    .unwrap();

    let direct_check = invoke_in(directory, &[Path::new("check"), &document]);
    assert_eq!(direct_check.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&direct_check.stdout).contains("DrcHandoffOmissions(2)"));

    let project_check = invoke_in(directory, &[Path::new("check")]);
    assert_success(&project_check);
    assert!(String::from_utf8_lossy(&project_check.stdout).contains("0 release blocker(s)"));

    let release_directory = directory.join("controlled-release");
    let release = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("build"),
            Path::new("main"),
            &release_directory,
        ],
    );
    assert_success(&release);
    assert!(String::from_utf8_lossy(&release.stdout).contains("0 release blocker(s)"));
    assert!(release_directory.join("assembly/bom.csv").is_file());

    let mut mismatched = controlled_impedance_project_fixture();
    mismatched.pcb.as_mut().unwrap().routes[0].width = (Real::from(8) / Real::from(100)).unwrap();
    fs::write(&document, mismatched.to_json_pretty().unwrap().as_bytes()).unwrap();
    let mismatch_check = invoke_in(directory, &[Path::new("check")]);
    assert_eq!(mismatch_check.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&mismatch_check.stdout).contains("DrcErrors(1)"));

    fs::write(
        &document,
        differential_impedance_project_fixture()
            .to_json_pretty()
            .unwrap()
            .as_bytes(),
    )
    .unwrap();
    let direct_differential_check = invoke_in(directory, &[Path::new("check"), &document]);
    assert_eq!(direct_differential_check.status.code(), Some(2));
    let direct_differential_stdout = String::from_utf8_lossy(&direct_differential_check.stdout);
    assert!(
        direct_differential_stdout.contains("DrcHandoffOmissions(2)"),
        "{direct_differential_stdout}"
    );
    let project_differential_check = invoke_in(directory, &[Path::new("check")]);
    assert_success(&project_differential_check);
    assert!(
        String::from_utf8_lossy(&project_differential_check.stdout)
            .contains("0 release blocker(s)")
    );
    let differential_release_directory = directory.join("differential-release");
    let differential_release = invoke_in(
        directory,
        &[
            Path::new("release"),
            Path::new("build"),
            Path::new("main"),
            &differential_release_directory,
        ],
    );
    assert_success(&differential_release);
    assert!(String::from_utf8_lossy(&differential_release.stdout).contains("0 release blocker(s)"));

    let mut mismatched = differential_impedance_project_fixture();
    mismatched.pcb.as_mut().unwrap().rules.differential_pairs[0].target_impedance_ohms =
        Some(Real::from(110));
    mismatched.pcb.as_mut().unwrap().rules.differential_pairs[0].impedance_tolerance_ohms =
        Some(Real::from(2));
    fs::write(&document, mismatched.to_json_pretty().unwrap().as_bytes()).unwrap();
    let mismatch_check = invoke_in(directory, &[Path::new("check")]);
    assert_eq!(mismatch_check.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&mismatch_check.stdout).contains("DrcErrors(1)"));

    let manifest = directory.join("hypercircuit.toml");
    let invalid = fs::read_to_string(&manifest)
        .unwrap()
        .replace("21/5", "1/0");
    fs::write(manifest, invalid).unwrap();
    let failed = invoke_in(directory, &[Path::new("check")]);
    assert_eq!(failed.status.code(), Some(1));
    let diagnostic = String::from_utf8(failed.stderr).unwrap();
    for evidence in [
        "hyperphysics:FR4",
        "relative-permittivity",
        "1/0",
        "DivideByZero",
    ] {
        assert!(diagnostic.contains(evidence), "{diagnostic}");
    }
}

/// A power declaration without a source must block both CLI modes after native replay.
#[test]
fn check_retains_semantic_supply_failures_with_and_without_a_board() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("rail.json");
    let mut design = project_fixture();
    let net = NetId::new("VCC").unwrap();
    design.circuit.nets.push(Net {
        id: net.clone(),
        is_ground: false,
    });
    design.design_intent.nets.push(hypercircuit::NetIntent {
        circuit: design.circuit.id.clone(),
        net,
        kind: hypercircuit::NetKind::PowerSupply,
        scope: hypercircuit::NetScope::Local,
        net_class: None,
        nominal_value: None,
    });
    let mut statuses = Vec::new();
    for has_board in [true, false] {
        if !has_board {
            design.pcb = None;
        }
        fs::write(&path, design.to_json_pretty().unwrap()).unwrap();
        let result = invoke_in(dir.path(), &[Path::new("check"), &path]);
        statuses.push((
            result.status.code(),
            String::from_utf8_lossy(&result.stdout).to_string(),
        ));
    }
    assert!(
        statuses.iter().all(|(code, _)| *code == Some(2)),
        "{statuses:?}"
    );
    assert!(statuses[0].1.contains("ElectricalRules(1)"));
    assert!(statuses[1].1.contains("ERC reported 1 issue(s)"));
}

/// An undriven child must reach the circuit-only check even when the root has no pins.
#[test]
fn check_elaborates_child_endpoints_without_a_board() {
    use hypercircuit::{
        CircuitInstance, CircuitInstanceId, ComponentId, DeviceModel, DeviceModelId,
        DeviceModelKind, DevicePin, PinBinding, PinElectricalKind, PinRef, SubcircuitInstance,
        SubcircuitInstanceId,
    };
    let mut doc = project_fixture();
    doc.pcb = None;
    let net = NetId::new("n").unwrap();
    let pin = PinRef::new("1").unwrap();
    let model = DeviceModelId::new("load").unwrap();
    let child = Circuit::new(
        CircuitId::new("child").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Custom("load".into()),
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind: PinElectricalKind::Input,
            optional: false,
        }],
        parameters: vec![],
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("load").unwrap(),
        model,
        component: ComponentId::new("load").unwrap(),
        part: None,
        pins: vec![PinBinding { pin, net }],
        parameters: vec![],
    });
    doc.circuit.subcircuits.push(SubcircuitInstance {
        id: SubcircuitInstanceId::new("u").unwrap(),
        circuit: child.id.clone(),
        ports: vec![],
        parameter_overrides: vec![],
    });
    doc.circuit_definitions.push(child);
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("hierarchy.json");
    for (kind, code) in [
        (PinElectricalKind::Input, 2),
        (PinElectricalKind::Passive, 0),
    ] {
        doc.circuit_definitions[0].device_models[0].pins[0].kind = kind;
        fs::write(&path, doc.to_json_pretty().unwrap()).unwrap();
        let result = invoke_in(dir.path(), &[Path::new("check"), &path]);
        assert_eq!(result.status.code(), Some(code), "{result:?}");
    }
}
