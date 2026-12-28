//! Exercise the checked-design, hierarchical and native-document release entry points.

#![cfg(feature = "drc")]

use hypercircuit::{
    BoardOutline, CheckedProject, Design, DesignModule, DeviceModelKind, DrcHandoffOmission,
    Footprint, LandPatternBody, LandPatternPad, LayoutTransform, MaterializationOptions, NetClass,
    NetClassId, PCB_LOSS_TANGENT_PROPERTY, PCB_RELATIVE_PERMITTIVITY_PROPERTY, PadId, PadShape,
    Part, PcbMaterialPropertyIssue, PcbMaterialPropertyLibrary, PlacementRule, Plating,
    PortDirection, Real, ReleaseBlocker, ReleaseOptions, Route, Via, ViaMaskIntent, parts, pin,
};
#[cfg(feature = "interchange")]
use hypercircuit::{
    BoardSide, BoundaryScanChain, CircuitInstanceId, CoordinateFrame2, DesignForTestIntent,
    DesignIntent, Ed25519ReleaseSigner, FunctionalBinding, FunctionalBindingTarget, FunctionalRole,
    FunctionalRoleAssignment, FunctionalRoleTarget, MANUFACTURING_RELEASE_JSON_SCHEMA_PATH,
    MANUFACTURING_RELEASE_MANIFEST_PATH, MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH,
    ManufacturingReleaseBundle, ManufacturingReleaseDifference, ManufacturingReleaseOptions, NetId,
    NetIntent, NetKind, NetScope, PanelBoardInstance, PanelDefinition, PinRef,
    ReleaseArchiveLimits, ReleaseSignatureVerifier, ReleaseSigner, RigidTransform2,
    SemanticDocument, SemanticOrigin, SemanticTarget, SignatureEnvelope, SourcePosition,
    SourceSpan, TestAccess, TestCoverageMethod, TestRequirement, TestTarget,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;
use hyperphysics::{
    MaterialAssertion, MaterialPropertyGraph, MaterialPropertyKind, MaterialState, PropertyValue,
    SourceSpec,
};

/// Construct a board-space fixture point from exact integer coordinates.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Use a six-by-eight rectangular package envelope with height three and standoff one fifth.
fn body() -> LandPatternBody {
    LandPatternBody {
        outline: vec![point(-3, -4), point(3, -4), point(3, 4), point(-3, 4)],
        height: Real::from(3),
        standoff: (Real::one() / Real::from(5)).unwrap(),
    }
}

/// Attribute exact relative permittivity 4.2 and loss tangent 0.018 to the test laminate source.
fn fr4_properties() -> MaterialPropertyGraph {
    let mut graph = MaterialPropertyGraph::default();
    for (property, value) in [
        (
            PCB_RELATIVE_PERMITTIVITY_PROPERTY,
            (Real::from(42) / Real::from(10)).unwrap(),
        ),
        (
            PCB_LOSS_TANGENT_PROPERTY,
            (Real::from(18) / Real::from(1_000)).unwrap(),
        ),
    ] {
        graph.push(MaterialAssertion {
            kind: MaterialPropertyKind::Custom(property.into()),
            value: PropertyValue::exact_scalar(value),
            unit: "1".into(),
            state: MaterialState::Cured,
            condition: Some("datasheet nominal test condition".into()),
            source: SourceSpec::new("laminate-datasheet", "revision-a"),
        });
    }
    graph
}

/// Place two square front-copper pads above and below the package origin.
fn two_pad_body() -> Footprint {
    let pad = |id: &str, y: i64| LandPatternPad {
        id: PadId::new(id).unwrap(),
        center: point(0, y),
        rotation_degrees: Real::zero(),
        copper_layers: vec![TraceLayer(0)],
        shape: PadShape::Rectangle {
            width: Real::from(2),
            height: Real::from(2),
        },
        drill: None,
        plating: Plating::Unspecified,
        solder_mask_margin: None,
        paste_margin: None,
    };
    Footprint::new()
        .pad(pad("1", -2))
        .pad(pad("2", 2))
        .body(body())
}

/// Place two narrow rectangular pads on opposite sides of the package origin along the horizontal axis.
fn narrow_horizontal_two_pad_body() -> Footprint {
    let pad = |id: &str, x: i64| LandPatternPad {
        id: PadId::new(id).unwrap(),
        center: point(x, 0),
        rotation_degrees: Real::zero(),
        copper_layers: vec![TraceLayer(0)],
        shape: PadShape::Rectangle {
            width: Real::one(),
            height: Real::from(2),
        },
        drill: None,
        plating: Plating::Unspecified,
        solder_mask_margin: None,
        paste_margin: None,
    };
    Footprint::new()
        .pad(pad("1", -1))
        .pad(pad("2", 1))
        .body(body())
}

/// Build the routed five-volt source and resistor with a fixed source, relative load and tented supply via.
fn fluent_release_design() -> hypercircuit::CheckedDesign {
    let mut design = Design::new(
        "fluent-release",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        hypercircuit::PcbStackup::two_layer(
            (Real::from(35) / Real::from(1_000)).unwrap(),
            (Real::from(153) / Real::from(100)).unwrap(),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        ),
    )
    .unwrap();
    let supply = design.signal("VCC").unwrap();
    let ground = design.ground("GND").unwrap();
    let source = design
        .add(
            Part::new("V1", "voltage source")
                .model_kind(DeviceModelKind::VoltageSource)
                .part_ref("parts:voltage-source")
                .pin(pin("pos").power_output().pad("1"))
                .pin(pin("neg").power_output().pad("2"))
                .parameter("voltage", Real::from(5), "V")
                .footprint(two_pad_body())
                .at(point(5, 5)),
        )
        .unwrap();
    let load = design
        .add(
            parts::resistor("R1", Real::from(1_000))
                .part_ref("parts:resistor")
                .footprint(two_pad_body())
                .at(point(25, 5)),
        )
        .unwrap();
    design
        .connect(
            &supply,
            [source.pin("pos").unwrap(), load.pin("1").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &ground,
            [source.pin("neg").unwrap(), load.pin("2").unwrap()],
        )
        .unwrap();
    design
        .constrain(PlacementRule::fixed("source-origin", &source, point(5, 5)))
        .unwrap();
    design
        .constrain(PlacementRule::relative(
            "load-after-source",
            &load,
            &source,
            point(20, 0),
        ))
        .unwrap();
    design
        .route(
            &supply,
            Route::new("supply-route", TraceLayer(0), Real::one())
                .line(point(5, 3), point(25, 3))
                .unwrap(),
        )
        .unwrap();
    design
        .route(
            &ground,
            Route::new("ground-route", TraceLayer(0), Real::one())
                .line(point(5, 7), point(5, 10))
                .unwrap()
                .line(point(5, 10), point(25, 10))
                .unwrap()
                .line(point(25, 10), point(25, 7))
                .unwrap(),
        )
        .unwrap();
    design
        .via(
            &supply,
            Via::new(
                "supply-via",
                TraceLayer(0),
                TraceLayer(1),
                point(15, 3),
                Real::from(3),
                Real::one(),
            )
            .mask(ViaMaskIntent::tented()),
        )
        .unwrap();
    design.finish().unwrap()
}

/// Build the narrow-pad fixture whose route offsets used to leave a geometry-uncertainty finding.
fn offset_uncertain_release_design() -> hypercircuit::CheckedDesign {
    let mut design = Design::new(
        "offset-uncertain-release",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        hypercircuit::PcbStackup::two_layer(
            (Real::from(35) / Real::from(1_000)).unwrap(),
            (Real::from(153) / Real::from(100)).unwrap(),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        ),
    )
    .unwrap();
    let supply = design.signal("VCC").unwrap();
    let ground = design.ground("GND").unwrap();
    let source = design
        .add(
            Part::new("V1", "voltage source")
                .model_kind(DeviceModelKind::VoltageSource)
                .part_ref("parts:voltage-source")
                .pin(pin("pos").power_output().pad("1"))
                .pin(pin("neg").power_output().pad("2"))
                .parameter("voltage", Real::from(5), "V")
                .footprint(narrow_horizontal_two_pad_body())
                .at(point(5, 6)),
        )
        .unwrap();
    let load = design
        .add(
            parts::resistor("R1", Real::from(1_000))
                .part_ref("parts:resistor")
                .footprint(narrow_horizontal_two_pad_body())
                .at(point(22, 6)),
        )
        .unwrap();
    design
        .connect(
            &supply,
            [source.pin("pos").unwrap(), load.pin("1").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &ground,
            [source.pin("neg").unwrap(), load.pin("2").unwrap()],
        )
        .unwrap();
    design
        .route(
            &supply,
            Route::new("supply-route", TraceLayer(0), Real::one())
                .line(point(4, 6), point(4, 3))
                .unwrap()
                .line(point(4, 3), point(21, 3))
                .unwrap()
                .line(point(21, 3), point(21, 6))
                .unwrap(),
        )
        .unwrap();
    design
        .route(
            &ground,
            Route::new("ground-route", TraceLayer(0), Real::one())
                .line(point(6, 6), point(6, 10))
                .unwrap()
                .line(point(6, 10), point(23, 10))
                .unwrap()
                .line(point(23, 10), point(23, 6))
                .unwrap(),
        )
        .unwrap();
    design
        .via(
            &supply,
            Via::new(
                "supply-via",
                TraceLayer(0),
                TraceLayer(1),
                point(12, 3),
                Real::from(2),
                Real::one(),
            )
            .mask(ViaMaskIntent::tented()),
        )
        .unwrap();
    design.finish().unwrap()
}

/// Instantiate a resistor module in the source board and compile its translated placement and port bindings.
fn hierarchical_release_project() -> CheckedProject {
    let stackup = || {
        hypercircuit::PcbStackup::two_layer(
            (Real::from(35) / Real::from(1_000)).unwrap(),
            (Real::from(153) / Real::from(100)).unwrap(),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        )
    };
    let mut load_design = Design::new(
        "load-circuit",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        stackup(),
    )
    .unwrap();
    let load_input = load_design.signal("IN").unwrap();
    let load_ground = load_design.ground("GND").unwrap();
    let load_input_port = load_design
        .port("input", &load_input, PortDirection::Input, false)
        .unwrap();
    let load_ground_port = load_design
        .port("ground", &load_ground, PortDirection::Ground, false)
        .unwrap();
    let load = load_design
        .add(
            parts::resistor("R1", Real::from(1_000))
                .part_ref("parts:resistor")
                .footprint(two_pad_body())
                .at(point(5, 5)),
        )
        .unwrap();
    load_design
        .connect(&load_input, [load.pin("1").unwrap()])
        .unwrap();
    load_design
        .connect(&load_ground, [load.pin("2").unwrap()])
        .unwrap();
    load_design
        .constrain(PlacementRule::fixed("load-origin", &load, point(5, 5)))
        .unwrap();
    let load_module = DesignModule::new("load-layout", load_design.finish().unwrap()).unwrap();

    let mut root_design = Design::new(
        "hierarchical-release",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        stackup(),
    )
    .unwrap();
    let supply = root_design.signal("VCC").unwrap();
    let ground = root_design.ground("GND").unwrap();
    let source = root_design
        .add(
            Part::new("V1", "voltage source")
                .model_kind(DeviceModelKind::VoltageSource)
                .part_ref("parts:voltage-source")
                .pin(pin("pos").power_output().pad("1"))
                .pin(pin("neg").power_output().pad("2"))
                .parameter("voltage", Real::from(5), "V")
                .footprint(two_pad_body())
                .at(point(5, 5)),
        )
        .unwrap();
    root_design
        .connect(&supply, [source.pin("pos").unwrap()])
        .unwrap();
    root_design
        .connect(&ground, [source.pin("neg").unwrap()])
        .unwrap();
    root_design
        .constrain(PlacementRule::fixed("source-origin", &source, point(5, 5)))
        .unwrap();
    let mut root =
        DesignModule::new("hierarchical-release-layout", root_design.finish().unwrap()).unwrap();
    root.instantiate(
        "load",
        load_module,
        [(&load_input_port, &supply), (&load_ground_port, &ground)],
        LayoutTransform {
            position: point(15, 0),
            ..LayoutTransform::default()
        },
    )
    .unwrap();
    root.compile().unwrap()
}

/// Check five-volt DC replay, resolved placement, fabrication, CAM and assembly on the same design.
#[test]
fn checked_fluent_design_reports_cohesive_release_evidence() {
    let checked = fluent_release_design();
    let dc = checked
        .circuit
        .linear_mna_from_devices()
        .unwrap()
        .solve_exact()
        .unwrap();
    assert!(dc.replay.accepted);
    assert_eq!(dc.candidate[0], Real::from(5));

    let report = checked
        .release_report(ReleaseOptions {
            materialization: MaterializationOptions::default(),
            ..ReleaseOptions::default()
        })
        .unwrap();

    assert!(report.placement.is_satisfied());
    assert_eq!(report.resolved_layout.placements[1].position, point(25, 5));
    assert!(report.erc.is_valid());
    assert!(report.drc.is_release_clean());
    assert!(report.fabrication_integrity.is_empty());
    assert!(report.cam_round_trip.is_release_clean());
    assert!(report.assembly_round_trip.is_release_clean());
    assert_eq!(report.assembly.pick_and_place.len(), 2);
    assert!(report.is_release_clean(), "{:?}", report.release_blockers());
}

/// A subset can be inspected in isolation. It cannot stand in for all
/// selections in the native release report, even if all retained checks pass.
#[test]
fn release_requires_the_complete_readiness_plan() {
    let checked = fluent_release_design();
    let mut report = checked.release_report(ReleaseOptions::default()).unwrap();
    assert!(report.is_release_clean());
    let last = report.drc.coverage.checks.pop().unwrap();
    assert_eq!(last.finding_count, 0);
    assert!(report.drc.is_release_clean());
    assert!(matches!(
        report.release_blockers().as_slice(),
        [ReleaseBlocker::DrcEvidence(_)]
    ));
    assert!(!report.is_release_clean());
    report.drc.coverage.checks.push(last);
    assert!(report.is_release_clean());
}

/// Identical rail names in different definitions cannot share local DRC connections or pads.
#[cfg(feature = "interchange")]
#[test]
fn physical_role_handoff_resolves_only_the_board_circuit() {
    let checked = fluent_release_design();
    let report = checked.release_report(ReleaseOptions::default()).unwrap();
    let local = checked.circuit.id.clone();
    let foreign = hypercircuit::CircuitId::new("other").unwrap();
    let rail = |name: &str, circuit| FunctionalBinding {
        name: name.into(),
        target: FunctionalBindingTarget::Net {
            circuit,
            net: NetId::new("VCC").unwrap(),
        },
    };
    let intent = DesignIntent {
        roles: vec![FunctionalRoleAssignment {
            target: FunctionalRoleTarget::Circuit(local.clone()),
            role: FunctionalRole::BuckRegulator,
            bindings: vec![rail("vin", local), rail("vout", foreign)],
            parameters: Default::default(),
        }],
        ..DesignIntent::default()
    };
    let handoff = hypercircuit::HyperDrcHandoff::from_materialization_with_intent(
        &report.resolved_layout,
        &report.materialization,
        &checked.circuit,
        &intent,
    );
    let [input, output] = handoff.authored_roles[0].endpoints.as_slice() else {
        panic!("expected both authored terminals");
    };
    assert_eq!(input.name, "input");
    assert_eq!(input.net.as_deref(), Some("VCC"));
    assert!(!input.locations.is_empty());
    assert_eq!(output.name, "output");
    assert_eq!(output.net, None);
    assert!(output.locations.is_empty());
    assert!(output.subject.is_some());
}

/// Follow authored power-net and termination-role spans into the handoff and failed role check.
#[cfg(feature = "interchange")]
#[test]
fn semantic_release_preserves_authored_intent_and_source_spans_in_drc_handoff() {
    let checked = fluent_release_design();
    let circuit_id = checked.circuit.id.clone();
    let net = NetId::new("VCC").unwrap();
    let target = SemanticTarget::Net {
        circuit: circuit_id.clone(),
        net: net.clone(),
    };
    let source = SourceSpan::new(
        "board.copper",
        SourcePosition::new(10, 2, 5),
        SourcePosition::new(24, 2, 19),
    );
    let role_source = SourceSpan::new(
        "board.copper",
        SourcePosition::new(30, 4, 1),
        SourcePosition::new(54, 4, 25),
    );
    let resistor = CircuitInstanceId::new("R1").unwrap();
    let intent = DesignIntent {
        origins: vec![
            SemanticOrigin {
                target,
                span: source.clone(),
                label: Some("power VCC".into()),
            },
            SemanticOrigin {
                target: SemanticTarget::Instance {
                    circuit: circuit_id.clone(),
                    instance: resistor.clone(),
                },
                span: role_source.clone(),
                label: Some("@termination".into()),
            },
        ],
        nets: vec![NetIntent {
            circuit: circuit_id.clone(),
            net,
            kind: NetKind::PowerSupply,
            scope: NetScope::Local,
            net_class: None,
            nominal_value: None,
        }],
        roles: vec![FunctionalRoleAssignment {
            target: FunctionalRoleTarget::Instance {
                circuit: circuit_id.clone(),
                instance: resistor.clone(),
            },
            role: FunctionalRole::TerminationResistor,
            bindings: vec![FunctionalBinding {
                name: "component".into(),
                target: FunctionalBindingTarget::Pin {
                    circuit: circuit_id,
                    instance: resistor,
                    pin: PinRef::new("1").unwrap(),
                },
            }],
            parameters: Default::default(),
        }],
        ..DesignIntent::default()
    };
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap()
        .with_design_intent(intent)
        .unwrap();

    let report = document.release_report(ReleaseOptions::default()).unwrap();

    assert!(report.semantic_erc.iter().any(|issue| matches!(
        issue,
        hypercircuit::CopperTraceErcIssue::MissingRoleBinding { binding, .. }
            if binding == "signal"
    )));
    assert!(
        report
            .release_blockers()
            .contains(&hypercircuit::ReleaseBlocker::ElectricalRules(
                report.erc.issues.len() + report.semantic_erc.len()
            ))
    );

    let authored = report
        .drc_handoff
        .authored_nets
        .iter()
        .find(|authored| authored.net == "VCC")
        .expect("ordinary semantic release must carry authored net intent");
    assert_eq!(
        authored.kind,
        hyperdrc::authoring_intent::AuthoredNetKind::PowerSupply
    );
    let handed_off_source = authored
        .subject
        .source
        .as_ref()
        .expect("ordinary semantic release must carry the source span");
    assert_eq!(handed_off_source.uri, source.uri);
    assert_eq!(handed_off_source.start.byte, source.start.byte);
    assert_eq!(handed_off_source.end.byte, source.end.byte);
    let role_finding = report
        .drc
        .violations
        .iter()
        .find(|violation| violation.check() == "authored-functional-role-readiness")
        .expect("intentionally incomplete authored role must fail ordinary release DRC");
    assert!(role_finding.subjects().iter().any(|subject| {
        subject.source.as_ref().is_some_and(|span| {
            span.uri == role_source.uri && span.start.byte == role_source.start.byte
        })
    }));
    assert!(report.drc.coverage.checks.iter().any(|record| {
        record.check == "authored-functional-role-readiness"
            && record.status == hyperdrc::CheckExecutionStatus::Failed
    }));
    assert_eq!(report.drc.capability_profile_id, "generic-prototype");
    let profile = hyperdrc::opinionated_prototype_profile();
    assert_eq!(report.drc.capability_profile_revision, profile.revision);
    assert_eq!(
        report.drc.capability_profile_digest,
        profile.digest().unwrap()
    );
    assert!(report.drc.capability_profile_digest.starts_with("sha256:"));
    assert!(report.drc.coverage.checks.iter().all(|record| {
        record.policy_digest.as_deref() == Some(report.drc.capability_profile_digest.as_str())
    }));
    assert!(role_finding.evidence_id().starts_with("sha256:"));
}

/// A broken digest in a publicly editable release core must fail verification and inspection.
#[cfg(feature = "interchange")]
#[test]
fn malformed_release_digest_survives_the_bundle_boundary() {
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let mut bundle = document
        .build_manufacturing_release(
            ManufacturingReleaseOptions::for_document(&document),
            ReleaseOptions::default(),
        )
        .unwrap();
    use hypercircuit::{ArtifactCatalogError, ManufacturingReleaseError};
    let original = bundle.manifest.core.assembly_digest.clone();
    bundle.manifest.core.assembly_digest.value.clear();
    let error = bundle.verify().unwrap_err();
    assert!(matches!(error, ManufacturingReleaseError::ManifestJson(_)));
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .is::<serde_json::Error>()
    );
    assert!(matches!(
        bundle.manifest_json_pretty(),
        Err(ManufacturingReleaseError::ManifestJson(_))
    ));
    bundle.manifest.core.assembly_digest = original;
    bundle.verify().unwrap();

    let entry = &mut bundle.manifest.core.artifacts.artifacts[0];
    let path = entry.path.as_str().to_owned();
    entry.digest.value.clear();
    assert!(matches!(
        bundle.verify(),
        Err(ManufacturingReleaseError::Catalog(ArtifactCatalogError::InvalidDigest(name))) if name == path
    ));
}

/// Check repeatable bundle bytes, the pinned ZIP, catalog ordering, integrity failures and signature policies.
#[cfg(feature = "interchange")]
#[test]
fn default_manufacturing_release_is_unsigned_deterministic_and_self_verifying() {
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let options = ManufacturingReleaseOptions::for_document(&document);

    let left = document
        .build_manufacturing_release(options.clone(), ReleaseOptions::default())
        .unwrap();
    let right = document
        .build_manufacturing_release(options, ReleaseOptions::default())
        .unwrap();

    left.verify().unwrap();
    let mut reordered = left.clone();
    reordered.manifest.core.artifacts.artifacts.swap(0, 1);
    assert!(matches!(
        reordered.verify(),
        Err(hypercircuit::ManufacturingReleaseError::Catalog(
            hypercircuit::ArtifactCatalogError::OutOfOrderPath(_)
        ))
    ));
    assert!(left.manifest.signatures.is_empty());
    assert_eq!(left.manifest.core_digest, right.manifest.core_digest);
    assert_eq!(left.files, right.files);
    assert_eq!(
        left.compare(&right),
        ManufacturingReleaseDifference::Identical
    );
    assert!(left.files.contains_key("manufacturing-release.json"));
    assert!(
        left.files
            .contains_key(MANUFACTURING_RELEASE_JSON_SCHEMA_PATH)
    );
    assert_eq!(
        hypercircuit::manufacturing_release_json_schema()["properties"]["core"]["properties"]["version"]
            ["const"],
        1
    );
    assert!(left.files.contains_key("evidence/hyperdrc.json"));
    assert!(
        left.files
            .contains_key(MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)
    );
    assert!(left.files.contains_key("assembly/assembly-v2.json"));
    assert!(left.files.contains_key("assembly/assembly-v2.schema.json"));
    assert!(
        left.files
            .contains_key("assembly/pick-and-place.csv.dialect.json")
    );

    let zip = left.zip_bytes().unwrap();
    assert_eq!(zip, right.zip_bytes().unwrap());
    let golden_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/manufacturing-release/release-board-v1.zip");
    if std::env::var_os("UPDATE_HYPERCIRCUIT_GOLDEN").is_some() {
        std::fs::create_dir_all(golden_path.parent().unwrap()).unwrap();
        std::fs::write(&golden_path, &zip).unwrap();
    } else {
        assert_eq!(
            zip,
            std::fs::read(&golden_path).unwrap_or_else(|error| panic!(
                "cannot read golden release {}: {error}; run with UPDATE_HYPERCIRCUIT_GOLDEN=1",
                golden_path.display()
            ))
        );
    }
    let reparsed = ManufacturingReleaseBundle::from_zip_bytes_with_limits(
        &zip,
        ReleaseArchiveLimits::default(),
    )
    .unwrap();
    assert_eq!(reparsed.manifest.core_digest, left.manifest.core_digest);
    assert!(
        ManufacturingReleaseBundle::from_zip_bytes_with_limits(
            &zip,
            ReleaseArchiveLimits {
                maximum_file_bytes: 8,
                ..ReleaseArchiveLimits::default()
            },
        )
        .is_err()
    );
    let mut malicious = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    let zip_options = zip::write::SimpleFileOptions::default();
    malicious.start_file("../escape", zip_options).unwrap();
    std::io::Write::write_all(&mut malicious, b"bad").unwrap();
    let malicious = malicious.finish().unwrap().into_inner();
    assert!(ManufacturingReleaseBundle::from_zip_bytes(&malicious).is_err());
    let mut signed = left.clone();
    signed
        .sign_with(&Ed25519ReleaseSigner::from_seed("release-test", &[7; 32]).unwrap())
        .unwrap();
    signed.verify().unwrap();
    assert_eq!(signed.manifest.core_digest, left.manifest.core_digest);
    assert_eq!(signed.manifest.signatures.len(), 1);
    assert_eq!(
        left.compare(&signed),
        ManufacturingReleaseDifference::SignatureOnly
    );
    signed.manifest.signatures[0]
        .signature
        .replace_range(0..2, "00");
    signed.files.insert(
        MANUFACTURING_RELEASE_MANIFEST_PATH.into(),
        serde_json::to_vec_pretty(&signed.manifest).unwrap(),
    );
    assert!(signed.verify().is_err());

    let mut corrupted = left.clone();
    corrupted
        .files
        .get_mut("assembly/bom.csv")
        .unwrap()
        .push(b'!');
    assert!(corrupted.verify().is_err());

    let mut missing_manifest = left.clone();
    missing_manifest
        .files
        .remove(MANUFACTURING_RELEASE_MANIFEST_PATH);
    assert!(missing_manifest.verify().is_err());

    /// Test signer emitting a fixed token for the external verification path.
    struct ExternalSigner;
    impl ReleaseSigner for ExternalSigner {
        /// Identify the fixture-only signing scheme.
        fn algorithm(&self) -> &str {
            "fixture-hsm"
        }

        /// Name the external test key.
        fn key_id(&self) -> &str {
            "external-key"
        }

        /// Leave key lookup to the external verifier.
        fn public_key(&self) -> Option<Vec<u8>> {
            None
        }

        /// Emit the fixed three-byte fixture token.
        fn sign(&self, _payload: &[u8]) -> Result<Vec<u8>, String> {
            Ok(vec![1, 2, 3])
        }
    }
    /// Test verifier recognizing the fixture key, signature and release payload prefix.
    struct ExternalVerifier;
    impl ReleaseSignatureVerifier for ExternalVerifier {
        /// Accept the fixture envelope only with the expected payload domain prefix.
        fn verify(&self, envelope: &SignatureEnvelope, payload: &[u8]) -> Result<(), String> {
            if envelope.algorithm == "fixture-hsm"
                && envelope.key_id == "external-key"
                && envelope.signature == "010203"
                && payload.starts_with(b"hypercircuit.manufacturing-release-signature.v1\0")
            {
                Ok(())
            } else {
                Err("fixture signature mismatch".into())
            }
        }
    }
    let mut externally_signed = left;
    externally_signed.sign_with(&ExternalSigner).unwrap();
    let externally_signed_zip = externally_signed.zip_bytes().unwrap();
    assert!(ManufacturingReleaseBundle::from_zip_bytes(&externally_signed_zip).is_err());
    ManufacturingReleaseBundle::from_zip_bytes_with_signature_verifier(
        &externally_signed_zip,
        &ExternalVerifier,
    )
    .unwrap();
}

/// Check panel geometry, transformed test access and the child identifier in canonical assembly output.
#[cfg(feature = "interchange")]
#[test]
fn panel_release_expands_components_and_test_access_without_losing_child_identity() {
    let checked = fluent_release_design();
    let mut document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let pcb = document.pcb.as_ref().unwrap();
    let panel = PanelDefinition {
        id: "panel-a".into(),
        frame: CoordinateFrame2::panel_default(),
        outline: BoardOutline::rectangle(Real::from(200), Real::from(200))
            .expect("integer rectangle coordinates are strictly orderable"),
        thickness: Real::from(2),
        minimum_web: Real::one(),
        minimum_rail: Real::from(3),
        children: vec![PanelBoardInstance {
            id: "unit-1".into(),
            board: pcb.id.clone(),
            outline: pcb.outline.clone(),
            transform: RigidTransform2::new([Real::from(50), Real::from(50)], 1, true).unwrap(),
        }],
        rails: Vec::new(),
        keepouts: Vec::new(),
        tooling_holes: Vec::new(),
        fiducials: Vec::new(),
        separation: Vec::new(),
        coupons: Vec::new(),
        markings: Vec::new(),
        edge_requirements: Vec::new(),
    };
    let test_target = TestTarget::Net {
        circuit: document.circuit.id.clone(),
        net: NetId::new("VCC").unwrap(),
    };
    document = document
        .with_test_intent(DesignForTestIntent {
            access: vec![TestAccess {
                id: "TP1".into(),
                target: test_target,
                method: TestCoverageMethod::PhysicalAccess,
                position: Some(point(10, 10)),
                frame: CoordinateFrame2::board_default(),
                side: BoardSide::Front,
                reference: None,
                pad_or_pin: None,
                probe_diameter: Some(Real::one()),
            }],
            ..DesignForTestIntent::default()
        })
        .unwrap()
        .with_panel(panel)
        .unwrap();

    let bundle = document
        .build_manufacturing_release(
            ManufacturingReleaseOptions::for_document(&document),
            ReleaseOptions::default(),
        )
        .unwrap();
    bundle.verify().unwrap();
    assert!(bundle.files.contains_key("panel/panel.json"));
    assert!(bundle.files.contains_key("panel/panel.svg"));
    assert!(bundle.files.contains_key("test/panel-test-access.json"));
    let assembly: serde_json::Value =
        serde_json::from_slice(&bundle.files["assembly/assembly-v2.json"]).unwrap();
    assert_eq!(assembly["panel"], "panel-a");
    assert_eq!(assembly["components"][0]["panel_child"], "unit-1");
    let data: hypercircuit::AssemblyDataV2 =
        serde_json::from_slice(&bundle.files["assembly/assembly-v2.json"]).unwrap();
    let resistor = data
        .components
        .iter()
        .find(|row| row.reference.as_str() == "R1")
        .unwrap();
    assert_eq!(resistor.centroid, Some([45.into(), 25.into()]));
    assert_eq!(resistor.rotation_degrees, Some(90.into()));
    assert_eq!(resistor.side, Some(BoardSide::Back));
    let access: Vec<hypercircuit::PanelTestAccess> =
        serde_json::from_slice(&bundle.files["test/panel-test-access.json"]).unwrap();
    assert_eq!(access[0].access.position, Some(point(40, 40)));
    assert_eq!(access[0].access.side, BoardSide::Back);
    let report = document.release_report(ReleaseOptions::default()).unwrap();
    let mut invalid = document.clone();
    invalid.panel.as_mut().unwrap().children[0]
        .transform
        .translation[0] = Real::from(300);
    let error = ManufacturingReleaseBundle::from_report(
        &invalid,
        &report,
        ManufacturingReleaseOptions::for_document(&invalid),
    )
    .unwrap_err();
    let semantic = std::error::Error::source(&error).unwrap();
    let panel_issue = semantic
        .source()
        .and_then(|source| source.downcast_ref::<hypercircuit::PanelIssue>());
    assert_eq!(
        panel_issue,
        Some(&hypercircuit::PanelIssue::ChildOutsidePanel(
            "unit-1".into()
        ))
    );
    let mut invalid_drawing = document.clone();
    invalid_drawing.panel.as_mut().unwrap().children[0].id = "unit\u{1}".into();
    let error = ManufacturingReleaseBundle::from_report(
        &invalid_drawing,
        &report,
        ManufacturingReleaseOptions::for_document(&invalid_drawing),
    )
    .unwrap_err();
    assert_eq!(
        std::error::Error::source(&error)
            .and_then(|source| source.downcast_ref::<hypercircuit::PanelIssue>()),
        Some(&hypercircuit::PanelIssue::InvalidDrawingId(
            "unit\u{1}".into()
        ))
    );
    document.pcb = None;
    for panel in [document.panel.take(), None] {
        document.panel = panel;
        let error = ManufacturingReleaseBundle::from_report(
            &document,
            &report,
            ManufacturingReleaseOptions::for_document(&document),
        )
        .unwrap_err();
        assert!(matches!(
            error,
            hypercircuit::ManufacturingReleaseError::Release(
                hypercircuit::ReleaseError::MissingPcb
            )
        ));
    }
}

/// Require source-attributed missing physical access, then satisfy that net using a named boundary-scan chain.
#[cfg(feature = "interchange")]
#[test]
fn ordinary_release_runs_native_dft_requirements_with_source_evidence() {
    let checked = fluent_release_design();
    let circuit_id = checked.circuit.id.clone();
    let source = SourceSpan::new(
        "board.copper",
        SourcePosition::new(100, 10, 1),
        SourcePosition::new(126, 10, 27),
    );
    let mut document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    document.test_intent.requirements.push(TestRequirement {
        id: "probe-vcc".into(),
        target: TestTarget::Net {
            circuit: circuit_id,
            net: NetId::new("VCC").unwrap(),
        },
        accepted_methods: vec![TestCoverageMethod::PhysicalAccess],
        source: Some(source.clone()),
    });

    let report = document.release_report(ReleaseOptions::default()).unwrap();
    let finding = report
        .drc
        .violations
        .iter()
        .find(|finding| finding.check() == "testpoint-coverage-readiness")
        .expect("missing required physical access must be release-visible");
    assert!(finding.subjects().iter().any(|subject| {
        subject
            .source
            .as_ref()
            .is_some_and(|span| span.uri == source.uri && span.start.byte == source.start.byte)
    }));
    assert!(report.drc.coverage.checks.iter().any(|record| {
        record.check == "testpoint-coverage-readiness"
            && record.status == hyperdrc::CheckExecutionStatus::Failed
    }));

    document.test_intent.requirements[0].accepted_methods =
        vec![TestCoverageMethod::BoundaryScan {
            chain: "chain-a".into(),
        }];
    document
        .test_intent
        .boundary_scan_chains
        .push(BoundaryScanChain {
            id: "chain-a".into(),
            devices: Vec::new(),
            covered_targets: vec![document.test_intent.requirements[0].target.clone()],
            instruction_register_length: None,
        });
    let covered = document.release_report(ReleaseOptions::default()).unwrap();
    assert!(matches!(
        covered.drc.test_coverage.records[0].status,
        hyperdrc::NativeTestCoverageStatus::BoundaryScan { ref chain } if chain == "chain-a"
    ));
}

/// A missing package envelope leaves a finished report with handoff and DRC blockers.
#[test]
fn release_rule_failures_remain_inspectable_reports() {
    let mut checked = fluent_release_design();
    checked.layout.land_patterns[0].body = None;

    let report = checked.release_report(ReleaseOptions::default()).unwrap();

    assert!(report.drc_handoff.omissions.iter().any(|omission| {
        matches!(omission, DrcHandoffOmission::MissingComponentEnvelope(instance) if instance == "V1")
    }));
    assert!(!report.is_release_clean());
    assert!(report.release_blockers().iter().any(
        |blocker| matches!(blocker, ReleaseBlocker::DrcHandoffOmissions(count) if *count == 1)
    ));
    assert!(
        report
            .release_blockers()
            .iter()
            .any(|blocker| matches!(blocker, ReleaseBlocker::DrcErrors(count) if *count >= 1))
    );
}

/// Replace two unresolved dielectric properties with attributed laminate data and retain the impedance violation.
#[test]
fn release_resolves_controlled_impedance_materials_through_hyperphysics() {
    let mut checked = fluent_release_design();
    checked.layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("controlled-supply").unwrap(),
        parent: None,
        nets: vec![hypercircuit::NetId::new("VCC").unwrap()],
        min_trace_width: None,
        preferred_trace_width: None,
        min_clearance: None,
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: None,
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: Some(Real::from(50)),
        impedance_tolerance_ohms: Some(Real::from(5)),
        requires_reference_plane: true,
    });

    let unresolved = checked.release_report(ReleaseOptions::default()).unwrap();
    assert_eq!(
        unresolved
            .drc_handoff
            .omissions
            .iter()
            .filter(|omission| matches!(
                omission,
                DrcHandoffOmission::UnresolvedDielectricProperty {
                    issue: PcbMaterialPropertyIssue::Unknown,
                    ..
                }
            ))
            .count(),
        2
    );
    assert!(unresolved.release_blockers().iter().any(|blocker| matches!(
        blocker,
        ReleaseBlocker::DrcHandoffOmissions(count) if *count == 2
    )));

    let resolved = checked
        .release_report(ReleaseOptions {
            pcb_materials: PcbMaterialPropertyLibrary::default()
                .with_material("hyperphysics:FR4", fr4_properties()),
            ..ReleaseOptions::default()
        })
        .unwrap();
    assert!(resolved.drc_handoff.omissions.is_empty());
    assert_eq!(
        resolved.drc_handoff.stackup.material_dielectric_constant,
        Some((Real::from(42) / Real::from(10)).unwrap())
    );
    assert_eq!(resolved.drc_handoff.dielectric_material_evidence.len(), 1);
    assert_eq!(
        resolved.drc_handoff.dielectric_material_evidence[0].relative_permittivity_sources[0]
            .authority,
        "laminate-datasheet"
    );
    assert!(resolved.drc.violations.iter().any(|violation| {
        violation.check() == "net-impedance-target-readiness"
            && violation.severity() == hyperdrc::Severity::Error
            && violation.message().is_some_and(|message| {
                message.contains("estimated outer microstrip impedance")
                    && message.contains("outside target")
            })
    }));
    assert!(
        !resolved
            .release_blockers()
            .iter()
            .any(|blocker| matches!(blocker, ReleaseBlocker::DrcHandoffOmissions(_)))
    );
    assert!(
        resolved
            .release_blockers()
            .iter()
            .any(|blocker| matches!(blocker, ReleaseBlocker::DrcErrors(count) if *count >= 1))
    );
}

/// Require the narrow-pad fixture to complete release with no geometry-uncertainty finding.
#[test]
fn centered_pad_materialization_avoids_spurious_offset_uncertainty() {
    let report = offset_uncertain_release_design()
        .release_report(ReleaseOptions::default())
        .unwrap();

    assert!(
        !report
            .drc
            .violations
            .iter()
            .any(|violation| violation.check() == "geometry-uncertainty")
    );
    assert!(report.is_release_clean(), "{:?}", report.release_blockers());
}

/// Check the composed DC replay and the translated child resistor in placement and copper reports.
#[test]
fn checked_hierarchy_reports_release_from_its_path_qualified_flat_view() {
    let project = hierarchical_release_project();
    let simulation = project
        .composed
        .circuit
        .linear_mna_from_devices()
        .unwrap()
        .solve_exact()
        .unwrap();
    assert!(simulation.replay.accepted);

    let report = project.release_report(ReleaseOptions::default()).unwrap();

    assert!(
        report
            .resolved_layout
            .placements
            .iter()
            .any(|placement| placement.instance.as_str() == "load/R1"
                && placement.position == point(20, 5))
    );
    assert!(
        report
            .materialization
            .copper_features
            .iter()
            .any(|feature| feature.source.contains("load/R1"))
    );
    assert!(report.is_release_clean(), "{:?}", report.release_blockers());
    assert_eq!(project.sources.len(), 2);
    assert_eq!(project.schematics.len(), 2);
}

/// A manufacturing caller can recover the exact failure in a geometry or fabrication
/// stage through the standard error chain, including after a typed catalog refusal.
#[cfg(feature = "interchange")]
#[test]
fn manufacturing_release_preserves_typed_stage_errors() {
    use hypercircuit::{
        ArtifactCatalogError, FabricationPackageError, GeometryMaterializationError,
        ManufacturingReleaseError, ReleaseError,
    };
    use std::error::Error;
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    for options in [
        MaterializationOptions {
            route_arc_chord_error: 0.0,
            ..Default::default()
        },
        MaterializationOptions {
            aggregate_layer_images: false,
            ..Default::default()
        },
    ] {
        let invalid_tolerance = options.route_arc_chord_error == 0.0;
        let error = document
            .build_manufacturing_release(
                ManufacturingReleaseOptions::for_document(&document),
                ReleaseOptions {
                    materialization: options,
                    ..Default::default()
                },
            )
            .unwrap_err();
        let release = error
            .source()
            .unwrap()
            .downcast_ref::<ReleaseError>()
            .unwrap();
        let stage = release.source().unwrap();
        if invalid_tolerance {
            assert_eq!(
                stage.downcast_ref(),
                Some(&GeometryMaterializationError::InvalidSourceModel)
            );
        } else {
            assert!(matches!(
                stage.downcast_ref::<FabricationPackageError>(),
                Some(FabricationPackageError::LayerImagesNotAggregated)
            ));
        }
    }
    let cause = ArtifactCatalogError::DuplicatePath("assembly/bom.csv".into());
    let error = ManufacturingReleaseError::from(cause.clone());
    assert_eq!(error.source().unwrap().downcast_ref(), Some(&cause));
    assert!(ReleaseError::MissingPcb.source().is_none());
}

/// A caller can supply a finding that cannot be encoded. Preserve the
/// serializer's diagnostic and allow a retry with a finite marker.
#[cfg(feature = "interchange")]
#[test]
fn bundle_rejects_nonfinite_drc_geometry() {
    use hyperdrc::{CheckExecutionStatus, Severity, Violation};
    use std::error::Error;

    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let mut report = document.release_report(ReleaseOptions::default()).unwrap();
    let record = report
        .drc
        .coverage
        .checks
        .iter_mut()
        .find(|row| row.status == CheckExecutionStatus::Passed)
        .unwrap();
    let name = record.check.clone();
    record.status = CheckExecutionStatus::Failed;
    record.finding_count = 1;
    let index = report
        .drc
        .coverage
        .checks
        .iter()
        .take_while(|row| row.check != name)
        .map(|row| row.finding_count)
        .sum();
    let marker = |x| {
        Violation::new(
            &name,
            Severity::Warning,
            vec![],
            None,
            vec![],
            vec![[x, 0.0]],
            None,
        )
    };
    let build = |report: &hypercircuit::ReleaseReport| {
        ManufacturingReleaseBundle::from_report(
            &document,
            report,
            ManufacturingReleaseOptions::for_document(&document),
        )
    };
    report.drc.violations.insert(index, marker(f64::NAN));
    let error = build(&report).unwrap_err();
    assert!(matches!(
        error,
        hypercircuit::ManufacturingReleaseError::DrcEvidenceJson(_)
    ));
    let source = error
        .source()
        .unwrap()
        .downcast_ref::<serde_json::Error>()
        .unwrap();
    assert_eq!(source.to_string(), "nonfinite report coordinate");
    report.drc.violations[index] = marker(1.0);
    assert!(matches!(
        report.release_blockers().as_slice(),
        [ReleaseBlocker::DrcEvidence(_)]
    ));
    assert!(matches!(
        build(&report),
        Err(hypercircuit::ManufacturingReleaseError::Evidence(_))
    ));
    let context = hyperdrc::EvidenceContext {
        release_digest: None,
        policy_digest: Some(report.drc.capability_profile_digest.clone()),
    };
    report.drc.violations[index].bind_evidence_context(&context);
    assert!(report.is_release_clean());
    assert!(build(&report).unwrap().manifest.core.release_clean);

    // The JSON tree decoder previously shifted this coordinate one ULP.
    report.drc.violations[index] = marker(1_000_000_000.000_002_5).with_evidence_context(&context);
    let bundle = build(&report).unwrap();
    ManufacturingReleaseBundle::from_zip_bytes(&bundle.zip_bytes().unwrap()).unwrap();
}

/// Matching malformed metadata across the report and every check cannot
/// establish a usable profile identity on bundle replay.
#[cfg(feature = "interchange")]
#[test]
fn bundle_rejects_malformed_profile_identity() {
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let mut report = document.release_report(ReleaseOptions::default()).unwrap();
    let build = |report: &hypercircuit::ReleaseReport| {
        ManufacturingReleaseBundle::from_report(
            &document,
            report,
            ManufacturingReleaseOptions::for_document(&document),
        )
    };
    let id = std::mem::take(&mut report.drc.capability_profile_id);
    assert!(matches!(
        report.release_blockers().as_slice(),
        [ReleaseBlocker::DrcEvidence(_)]
    ));
    assert!(matches!(
        build(&report),
        Err(hypercircuit::ManufacturingReleaseError::Evidence(_))
    ));
    report.drc.capability_profile_id = id;
    let revision = std::mem::replace(&mut report.drc.capability_profile_revision, " ".into());
    assert!(matches!(
        report.release_blockers().as_slice(),
        [ReleaseBlocker::DrcEvidence(_)]
    ));
    assert!(matches!(
        build(&report),
        Err(hypercircuit::ManufacturingReleaseError::Evidence(_))
    ));
    report.drc.capability_profile_revision = revision;
    let original = report.drc.capability_profile_digest.clone();
    for digest in [
        "sha256:bad".to_owned(),
        original.to_uppercase(),
        format!("sha256:{}", "A".repeat(64)),
        original.replace("sha256:", "opaque:"),
    ] {
        report.drc.capability_profile_digest.clone_from(&digest);
        for record in &mut report.drc.coverage.checks {
            record.policy_digest = Some(digest.clone());
        }
        assert!(matches!(
            report.release_blockers().as_slice(),
            [ReleaseBlocker::DrcEvidence(_)]
        ));
        assert!(
            matches!(
                build(&report),
                Err(hypercircuit::ManufacturingReleaseError::Evidence(_))
            ),
            "{digest}"
        );
    }
    for record in &mut report.drc.coverage.checks {
        record.policy_digest = Some(original.clone());
    }
    report.drc.capability_profile_digest = original;
    assert!(report.is_release_clean());
    build(&report).unwrap().verify().unwrap();
}

#[cfg(feature = "interchange")]
/// Profile failure must reach the bundle caller through both stage wrappers.
#[test]
fn manufacturing_release_rejects_invalid_capability_before_packaging() {
    use hypercircuit::{DrcReadinessError, ManufacturingReleaseError, ReleaseError};
    use hyperdrc::CapabilityProfileError;
    use std::error::Error;
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let mut options = ReleaseOptions::default();
    options.drc.capability_profile.id.clear();
    let result = document.build_manufacturing_release(
        ManufacturingReleaseOptions::for_document(&document),
        options,
    );
    let error = result.unwrap_err();
    assert!(matches!(
        error,
        ManufacturingReleaseError::Release(ReleaseError::Readiness(DrcReadinessError::Profile(
            CapabilityProfileError::Blank("id")
        )))
    ));
    let release = error
        .source()
        .unwrap()
        .downcast_ref::<ReleaseError>()
        .unwrap();
    let readiness = release
        .source()
        .unwrap()
        .downcast_ref::<DrcReadinessError>()
        .unwrap();
    assert_eq!(
        readiness.source().unwrap().downcast_ref(),
        Some(&CapabilityProfileError::Blank("id"))
    );
}

/// A caller can edit the public retained manifest after generating a report.
/// Matching old bytes and stored issue lists cannot validate the edited report.
#[cfg(feature = "interchange")]
#[test]
fn fabrication_report_requires_current_manifest() {
    let checked = fluent_release_design();
    let document = SemanticDocument::new(checked.circuit, Some(checked.schematic))
        .unwrap()
        .with_pcb(checked.layout)
        .unwrap();
    let mut report = document.release_report(ReleaseOptions::default()).unwrap();
    let build = |report: &hypercircuit::ReleaseReport| {
        ManufacturingReleaseBundle::from_report(
            &document,
            report,
            ManufacturingReleaseOptions::for_document(&document),
        )
    };
    report.fabrication.manifest.version = u32::MAX;
    assert!(matches!(
        build(&report),
        Err(
            hypercircuit::ManufacturingReleaseError::FabricationManifest(
                hypercircuit::FabricationManifestError::UnsupportedVersion(u32::MAX)
            )
        )
    ));
    report.fabrication.manifest.version = hypercircuit::FABRICATION_MANIFEST_VERSION;
    report.fabrication.represented_drills += 1;
    assert!(
        matches!(build(&report), Err(hypercircuit::ManufacturingReleaseError::Evidence(detail))
        if detail.contains("fabrication integrity"))
    );
    report.fabrication.represented_drills -= 1;
    build(&report).unwrap().verify().unwrap();
}
