//! Exercise KiCad schematic presentation, connectivity and sheet identity against an authored circuit.

use std::collections::BTreeMap;
use std::process::Command;

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitInstance, CircuitInstanceId, CircuitPort, ComponentId,
    DeviceModel, DeviceModelId, DeviceModelKind, DevicePin, KiCadSchematicBookExportOptions,
    KiCadSchematicBookImportReport, KiCadSchematicExportError, KiCadSchematicExportOmission,
    KiCadSchematicExportOptions, KiCadSchematicImportOmission, KiCadSchematicImportReport, Net,
    NetId, PinBinding, PinElectricalKind, PinRef, PortDirection, PortId, Real,
    SchematicAutoLayoutPolicy, SchematicEndpoint, SchematicGraphic, SchematicGraphicFill,
    SchematicLayout, SchematicPoint, SchematicSheet, SchematicSheetId, SchematicSheetLink,
    SchematicSheetLinkId, SchematicSheetPort, SchematicSheetPortId, SchematicSymbolId,
    SchematicWire, SchematicWireId, TransientPolicy,
};

/// Scope KiCad's temporary IPC directory and user settings to the current test.
fn kicad_cli(directory: &std::path::Path) -> Command {
    let mut command = Command::new("kicad-cli");
    command
        .env("TMPDIR", directory)
        .env("XDG_CONFIG_HOME", directory.join("config"));
    command
}

/// Make a required pin with the electrical role used by the fixture model.
fn pin(name: &str, kind: PinElectricalKind) -> DevicePin {
    DevicePin {
        pin: PinRef::new(name).unwrap(),
        kind,
        optional: false,
    }
}

/// Attach named model pins to existing nets in the source circuit.
fn instance(id: &str, model: &str, bindings: &[(&str, &NetId)]) -> CircuitInstance {
    CircuitInstance {
        id: CircuitInstanceId::new(id).unwrap(),
        component: ComponentId::new(id).unwrap(),
        part: None,
        model: DeviceModelId::new(model).unwrap(),
        pins: bindings
            .iter()
            .map(|(pin, net)| PinBinding {
                pin: PinRef::new(*pin).unwrap(),
                net: (*net).clone(),
            })
            .collect(),
        parameters: Vec::new(),
    }
}

/// Make a grounded three-net divider with two public ports and reusable resistor instances.
fn divider() -> Circuit {
    let ground = NetId::new("GND").unwrap();
    let supply = NetId::new("VCC").unwrap();
    let output = NetId::new("OUT").unwrap();
    Circuit::new(
        CircuitId::new("kicad-schematic-divider").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: supply.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_port(CircuitPort {
        id: PortId::new("VIN").unwrap(),
        net: supply.clone(),
        direction: PortDirection::Input,
        optional: false,
    })
    .with_port(CircuitPort {
        id: PortId::new("VOUT").unwrap(),
        net: output.clone(),
        direction: PortDirection::Output,
        optional: false,
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("voltage-source").unwrap(),
        kind: DeviceModelKind::VoltageSource,
        pins: vec![
            pin("pos", PinElectricalKind::PowerOutput),
            pin("neg", PinElectricalKind::PowerOutput),
        ],
        parameters: Vec::new(),
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("resistor").unwrap(),
        kind: DeviceModelKind::Resistor,
        pins: vec![
            pin("1", PinElectricalKind::Passive),
            pin("2", PinElectricalKind::Passive),
        ],
        parameters: Vec::new(),
    })
    .with_instance(instance(
        "V1",
        "voltage-source",
        &[("pos", &supply), ("neg", &ground)],
    ))
    .with_instance(instance(
        "R1",
        "resistor",
        &[("1", &supply), ("2", &output)],
    ))
    .with_instance(instance(
        "R2",
        "resistor",
        &[("1", &output), ("2", &ground)],
    ))
}

/// Place the two resistors on linked sheets and validate both sides of their shared OUT net.
fn hierarchical_divider() -> (Circuit, SchematicLayout) {
    let circuit = divider();
    let generated = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    let root_symbol = generated
        .symbols
        .iter()
        .find(|symbol| symbol.instance.as_str() == "R1")
        .unwrap()
        .clone();
    let child_symbol = generated
        .symbols
        .iter()
        .find(|symbol| symbol.instance.as_str() == "R2")
        .unwrap()
        .clone();
    let output = NetId::new("OUT").unwrap();
    let root = SchematicSheetId::new("root").unwrap();
    let child = SchematicSheetId::new("load").unwrap();
    let root_port = SchematicSheetPortId::new("root-out").unwrap();
    let child_port = SchematicSheetPortId::new("load-in").unwrap();
    let root_wire = SchematicWireId::new("root-out-wire").unwrap();
    let child_wire = SchematicWireId::new("load-in-wire").unwrap();
    let layout = SchematicLayout {
        symbol_definitions: generated.symbol_definitions.clone(),
        symbols: vec![root_symbol.clone(), child_symbol.clone()],
        wires: vec![
            SchematicWire {
                id: root_wire.clone(),
                net: output.clone(),
                from: SchematicEndpoint::Pin {
                    symbol: root_symbol.id.clone(),
                    pin: PinRef::new("2").unwrap(),
                },
                waypoints: Vec::new(),
                to: SchematicEndpoint::SheetPort(root_port.clone()),
            },
            SchematicWire {
                id: child_wire.clone(),
                net: output.clone(),
                from: SchematicEndpoint::SheetPort(child_port.clone()),
                waypoints: Vec::new(),
                to: SchematicEndpoint::Pin {
                    symbol: child_symbol.id.clone(),
                    pin: PinRef::new("1").unwrap(),
                },
            },
        ],
        sheets: vec![
            SchematicSheet {
                id: root.clone(),
                title: "Divider".into(),
                parent: None,
                symbols: vec![root_symbol.id],
                ports: Vec::new(),
                wires: vec![root_wire],
                labels: Vec::new(),
            },
            SchematicSheet {
                id: child.clone(),
                title: "Load".into(),
                parent: Some(root.clone()),
                symbols: vec![child_symbol.id],
                ports: Vec::new(),
                wires: vec![child_wire],
                labels: Vec::new(),
            },
        ],
        sheet_ports: vec![
            SchematicSheetPort {
                id: root_port.clone(),
                sheet: root,
                net: output.clone(),
                name: "OUT".into(),
                position: SchematicPoint::new(Real::from(90), Real::from(20)),
            },
            SchematicSheetPort {
                id: child_port.clone(),
                sheet: child,
                net: output,
                name: "OUT".into(),
                position: SchematicPoint::new(Real::from(70), Real::from(20)),
            },
        ],
        sheet_links: vec![SchematicSheetLink {
            id: SchematicSheetLinkId::new("divider-to-load").unwrap(),
            parent_port: root_port,
            child_port,
        }],
        ..SchematicLayout::default()
    };
    assert!(layout.validate(&circuit).is_valid());
    (circuit, layout)
}

/// Round-trip two units of one symbol definition and their complete graphic data, then render the drawing.
#[test]
fn reusable_multipart_library_and_exact_graphics_round_trip_once() {
    let circuit = divider();
    let generated = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    let mut first = generated
        .symbols
        .iter()
        .find(|symbol| symbol.instance.as_str() == "R1")
        .unwrap()
        .clone();
    first.id = SchematicSymbolId::new("R1:A").unwrap();
    first.position = SchematicPoint::new(Real::from(20), Real::from(20));
    let mut second = first.clone();
    second.id = SchematicSymbolId::new("R1:B").unwrap();
    second.unit = 2;
    second.position = SchematicPoint::new(Real::from(50), Real::from(20));

    let mut definition = generated
        .symbol_definition(&first.definition)
        .unwrap()
        .clone();
    let mut unit_a = definition.units[0].clone();
    let mut unit_b = unit_a.clone();
    unit_a.pins.truncate(1);
    unit_b.unit = 2;
    unit_b.pins.remove(0);
    unit_a.graphics = vec![
        SchematicGraphic::Rectangle {
            start: SchematicPoint::new(Real::from(-5), Real::from(-4)),
            end: SchematicPoint::new(Real::from(5), Real::from(4)),
            stroke_width: Real::one(),
            fill: SchematicGraphicFill::Background,
        },
        SchematicGraphic::Line {
            from: SchematicPoint::new(Real::from(-3), Real::zero()),
            to: SchematicPoint::new(Real::from(3), Real::zero()),
            stroke_width: Real::one(),
        },
        SchematicGraphic::Circle {
            center: SchematicPoint::new(Real::zero(), Real::zero()),
            radius: Real::from(2),
            stroke_width: Real::one(),
            fill: SchematicGraphicFill::None,
        },
    ];
    unit_b.graphics = vec![
        SchematicGraphic::Arc {
            start: SchematicPoint::new(Real::from(-2), Real::zero()),
            mid: SchematicPoint::new(Real::zero(), Real::from(-2)),
            end: SchematicPoint::new(Real::from(2), Real::zero()),
            stroke_width: Real::one(),
        },
        SchematicGraphic::Polyline {
            points: vec![
                SchematicPoint::new(Real::from(-3), Real::from(2)),
                SchematicPoint::new(Real::zero(), Real::from(-2)),
                SchematicPoint::new(Real::from(3), Real::from(2)),
            ],
            closed: true,
            stroke_width: Real::one(),
            fill: SchematicGraphicFill::Foreground,
        },
        SchematicGraphic::Text {
            position: SchematicPoint::new(Real::zero(), Real::from(3)),
            text: "B".into(),
            size: Real::from(2),
            quarter_turns: 0,
        },
        SchematicGraphic::Text {
            position: SchematicPoint::new(Real::from(3), Real::from(3)),
            text: "(".into(),
            size: Real::one(),
            quarter_turns: 0,
        },
    ];
    definition.units = vec![unit_a, unit_b];
    let layout = SchematicLayout {
        symbol_definitions: vec![definition],
        symbols: vec![first, second],
        ..SchematicLayout::default()
    };
    assert!(layout.validate(&circuit).is_valid());

    let exported = layout
        .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
        .unwrap();
    assert_eq!(exported.symbols.len(), 2);
    assert_eq!(
        exported.symbols[0].library_id,
        exported.symbols[1].library_id
    );
    let imported = KiCadSchematicImportReport::from_str(&exported.schematic, &circuit).unwrap();
    assert_eq!(
        imported.layout.symbol_definitions,
        layout.symbol_definitions
    );
    assert_eq!(imported.layout.symbols, layout.symbols);

    let svg = layout
        .to_svg(&circuit, hypercircuit::SchematicSvgOptions::default())
        .unwrap()
        .svg;
    assert!(svg.contains("<polygon"));
    assert!(svg.contains("<path"));
    assert!(svg.contains(">B</text>"));

    let temporary = tempfile::tempdir().unwrap();
    let directory = temporary.path();
    if kicad_cli(directory).arg("version").output().is_ok() {
        let output = directory.join("svg");
        std::fs::create_dir_all(&output).unwrap();
        let schematic = directory.join("multipart.kicad_sch");
        std::fs::write(&schematic, exported.schematic).unwrap();
        let result = kicad_cli(directory)
            .args(["sch", "export", "svg", "--exclude-drawing-sheet"])
            .arg("--output")
            .arg(&output)
            .arg(&schematic)
            .output()
            .unwrap();
        assert!(
            result.status.success(),
            "KiCad CLI rejected reusable multipart graphics:\n{}",
            String::from_utf8_lossy(&result.stderr)
        );
    }
}

/// Check recovered symbols, ports and drawing counts, including the receipt for regenerated wire identities.
#[test]
fn native_schematic_round_trip_reconstructs_presentation_against_circuit_truth() {
    let circuit = divider();
    let generated = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap();
    let exported = generated
        .layout
        .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
        .unwrap();

    assert!(exported.schematic.starts_with("(kicad_sch"));
    assert!(exported.schematic.contains("(generator \"hypercircuit\")"));
    assert!(exported.schematic.contains("\"HyperCircuit Symbol\""));
    assert_eq!(exported.symbols.len(), generated.layout.symbols.len());
    assert!(!exported.numeric_projections.is_empty());
    let imported = KiCadSchematicImportReport::from_str(&exported.schematic, &circuit).unwrap();
    assert!(imported.layout.validate(&circuit).is_valid());
    assert_eq!(imported.layout.symbols, generated.layout.symbols);
    assert_eq!(imported.layout.ports, generated.layout.ports);
    assert_eq!(imported.layout.wires.len(), generated.layout.wires.len());
    assert_eq!(imported.layout.labels.len(), generated.layout.labels.len());
    assert!(
        imported
            .omissions
            .contains(&KiCadSchematicImportOmission::GeneratedWireIdentities {
                count: generated.layout.wires.len(),
            })
    );
}

/// Split a two-bend ground wire into three native segments and recover one validated ground connection.
#[test]
fn bent_wires_split_into_native_segments_and_rejoin_as_valid_connectivity() {
    let circuit = divider();
    let mut layout = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    let ground_wire = layout
        .wires
        .iter_mut()
        .find(|wire| wire.net.as_str() == "GND")
        .unwrap();
    ground_wire.waypoints = vec![
        SchematicPoint::new(Real::from(20), Real::from(40)),
        SchematicPoint::new(Real::from(100), Real::from(40)),
    ];
    let ground_wire_id = ground_wire.id.clone();
    assert!(layout.validate(&circuit).is_valid());

    let exported = layout
        .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
        .unwrap();
    let projection = exported
        .wires
        .iter()
        .find(|projection| projection.wire == ground_wire_id)
        .unwrap();
    assert_eq!(projection.native_uuids.len(), 3);
    assert_eq!(exported.generated_connectivity_labels, 2);

    let imported = KiCadSchematicImportReport::from_str(&exported.schematic, &circuit).unwrap();
    assert!(imported.layout.validate(&circuit).is_valid());
    assert_eq!(imported.layout.labels.len(), layout.labels.len());
    assert_eq!(imported.layout.wires.len(), layout.wires.len());
    assert_eq!(
        imported
            .layout
            .wires
            .iter()
            .filter(|wire| wire.net.as_str() == "GND")
            .count(),
        1
    );
}

/// Edit a native symbol position and recover the exact decimal ratios on the same circuit instance.
#[test]
fn native_symbol_position_edits_reimport_without_changing_circuit_topology() {
    let circuit = divider();
    let generated = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap();
    let symbol = generated.layout.symbols[0].clone();
    let layout = SchematicLayout {
        symbol_definitions: generated
            .layout
            .symbol_definitions
            .iter()
            .filter(|definition| definition.id == symbol.definition)
            .cloned()
            .collect(),
        symbols: vec![symbol.clone()],
        ..SchematicLayout::default()
    };
    let exported = layout
        .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
        .unwrap();
    let library_id = exported.symbols[0].library_id.clone();
    let original = format!(
        "(lib_id \"{}\")\n    (at {:.6} {:.6} 0)",
        library_id,
        symbol.position.x.to_f64_lossy().unwrap(),
        symbol.position.y.to_f64_lossy().unwrap()
    );
    let edited = exported.schematic.replacen(
        &original,
        &format!(
            "(lib_id \"{}\")\n    (at 42.500000 19.250000 0)",
            library_id
        ),
        1,
    );
    assert_ne!(edited, exported.schematic);

    let imported = KiCadSchematicImportReport::from_str(&edited, &circuit).unwrap();
    assert_eq!(
        imported.layout.symbols[0].position,
        SchematicPoint::new(
            (Real::from(85) / Real::from(2)).unwrap(),
            (Real::from(77) / Real::from(4)).unwrap(),
        )
    );
    assert_eq!(circuit.instances.len(), 3);
    assert_eq!(imported.layout.symbols[0].instance, symbol.instance);
}

/// Check the friendly-label projection receipt and the single-file rejection of sheet hierarchy.
#[test]
fn label_projection_and_hierarchy_boundary_are_typed() {
    let circuit = divider();
    let mut layout = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    layout.labels[0].text = "friendly supply".into();
    let exported = layout
        .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
        .unwrap();
    assert!(exported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadSchematicExportOmission::LabelTextProjected { authored, .. }
            if authored == "friendly supply"
    )));

    layout.sheets.push(SchematicSheet {
        id: SchematicSheetId::new("root").unwrap(),
        title: "Root".into(),
        parent: None,
        symbols: layout
            .symbols
            .iter()
            .map(|symbol| symbol.id.clone())
            .collect(),
        ports: layout
            .ports
            .iter()
            .map(|placement| placement.port.clone())
            .collect(),
        wires: layout.wires.iter().map(|wire| wire.id.clone()).collect(),
        labels: layout.labels.iter().map(|label| label.id.clone()).collect(),
    });
    assert_eq!(
        layout.export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default()),
        Err(KiCadSchematicExportError::HierarchyRequiresMultiFileExport)
    );
}

/// When KiCad CLI is available, render five increasingly complete schematics and check for SVG output.
#[test]
fn installed_kicad_cli_can_render_the_generated_native_file() {
    let temporary = tempfile::tempdir().unwrap();
    let directory = temporary.path();
    let available = kicad_cli(directory).arg("version").output();
    if available.is_err() {
        return;
    }
    let circuit = divider();
    let layout = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    let output = directory.join("svg");
    std::fs::create_dir_all(&output).unwrap();
    let stages = [
        ("empty", SchematicLayout::default()),
        (
            "symbols",
            SchematicLayout {
                symbol_definitions: layout.symbol_definitions.clone(),
                symbols: layout.symbols.clone(),
                ..SchematicLayout::default()
            },
        ),
        (
            "ports",
            SchematicLayout {
                symbol_definitions: layout.symbol_definitions.clone(),
                symbols: layout.symbols.clone(),
                ports: layout.ports.clone(),
                ..SchematicLayout::default()
            },
        ),
        (
            "labels",
            SchematicLayout {
                symbol_definitions: layout.symbol_definitions.clone(),
                symbols: layout.symbols.clone(),
                ports: layout.ports.clone(),
                labels: layout.labels.clone(),
                ..SchematicLayout::default()
            },
        ),
        ("complete", layout),
    ];
    for (stage, layout) in stages {
        let exported = layout
            .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
            .unwrap();
        let schematic = directory.join(format!("{stage}.kicad_sch"));
        std::fs::write(&schematic, exported.schematic).unwrap();
        let result = kicad_cli(directory)
            .args(["sch", "export", "svg", "--exclude-drawing-sheet"])
            .arg("--output")
            .arg(&output)
            .arg(&schematic)
            .output()
            .unwrap();
        assert!(
            result.status.success(),
            "KiCad CLI rejected {stage} generated schematic:\nstdout:\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&result.stdout),
            String::from_utf8_lossy(&result.stderr)
        );
    }
    assert!(std::fs::read_dir(&output).unwrap().any(|entry| {
        entry
            .unwrap()
            .path()
            .extension()
            .is_some_and(|ext| ext == "svg")
    }));
}

/// Check the two-sheet book against circuit truth and, when available, render both sheets with KiCad CLI.
#[test]
fn installed_kicad_cli_can_follow_the_generated_native_hierarchy() {
    let (circuit, layout) = hierarchical_divider();
    let exported = layout
        .export_kicad_schematic_book(
            &circuit,
            KiCadSchematicBookExportOptions {
                root_filename: "divider.kicad_sch".into(),
                ..KiCadSchematicBookExportOptions::default()
            },
        )
        .unwrap();
    assert_eq!(exported.files.len(), 2);
    assert!(exported.files[0].schematic.contains("(sheet"));
    assert!(
        exported.files[0]
            .schematic
            .contains("\"HyperCircuit Link 1\"")
    );
    assert!(
        exported.files[1]
            .schematic
            .contains("(hierarchical_label \"OUT\"")
    );
    let package = exported
        .files
        .iter()
        .map(|file| (file.projection.filename.clone(), file.schematic.clone()))
        .collect::<BTreeMap<_, _>>();
    let imported =
        KiCadSchematicBookImportReport::from_files(&exported.root_filename, &package, &circuit)
            .unwrap();
    assert!(imported.layout.validate(&circuit).is_valid());
    assert_eq!(imported.files.len(), 2);
    assert_eq!(imported.layout.sheet_ports, layout.sheet_ports);
    assert_eq!(imported.layout.sheet_links, layout.sheet_links);
    assert_eq!(imported.layout.symbols, layout.symbols);
    assert_eq!(
        imported
            .layout
            .sheets
            .iter()
            .map(|sheet| {
                (
                    sheet.id.as_str().to_owned(),
                    sheet
                        .parent
                        .as_ref()
                        .map(|parent| parent.as_str().to_owned()),
                    sheet.symbols.len(),
                    sheet.wires.len(),
                )
            })
            .collect::<Vec<_>>(),
        vec![
            ("root".into(), None, 1, 1),
            ("load".into(), Some("root".into()), 1, 1),
        ]
    );

    let temporary = tempfile::tempdir().unwrap();
    let directory = temporary.path();
    let available = kicad_cli(directory).arg("version").output();
    if available.is_err() {
        return;
    }
    let output = directory.join("svg");
    std::fs::create_dir_all(&output).unwrap();
    for file in &exported.files {
        std::fs::write(directory.join(&file.projection.filename), &file.schematic).unwrap();
    }
    assert_divider_net(directory, &directory.join(&exported.root_filename));
    let result = kicad_cli(directory)
        .args(["sch", "export", "svg", "--exclude-drawing-sheet"])
        .arg("--output")
        .arg(&output)
        .arg(directory.join(&exported.root_filename))
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "KiCad CLI rejected generated hierarchy:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&result.stdout),
        String::from_utf8_lossy(&result.stderr)
    );
    assert_eq!(
        std::fs::read_dir(&output)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|entry| entry.path().extension().is_some_and(|ext| ext == "svg"))
            .count(),
        2
    );
}

/// Recover a three-sheet hierarchy, its projected port name and typed failure for a missing leaf file.
#[test]
fn nested_book_round_trip_restores_link_identity_and_reports_missing_files() {
    let (circuit, mut layout) = hierarchical_divider();
    let load = SchematicSheetId::new("load").unwrap();
    let leaf = SchematicSheetId::new("sensor").unwrap();
    let parent_port = SchematicSheetPortId::new("load-out").unwrap();
    let child_port = SchematicSheetPortId::new("sensor-in").unwrap();
    layout.sheets.push(SchematicSheet {
        id: leaf.clone(),
        title: "Sensor".into(),
        parent: Some(load.clone()),
        symbols: Vec::new(),
        ports: Vec::new(),
        wires: Vec::new(),
        labels: Vec::new(),
    });
    layout.sheet_ports.push(SchematicSheetPort {
        id: parent_port.clone(),
        sheet: load,
        net: NetId::new("OUT").unwrap(),
        name: "LOAD_OUT".into(),
        position: SchematicPoint::new(Real::from(120), Real::from(30)),
    });
    layout.sheet_ports.push(SchematicSheetPort {
        id: child_port.clone(),
        sheet: leaf,
        net: NetId::new("OUT").unwrap(),
        name: "OUT".into(),
        position: SchematicPoint::new(Real::from(20), Real::from(30)),
    });
    layout.sheet_links.push(SchematicSheetLink {
        id: SchematicSheetLinkId::new("load-to-sensor").unwrap(),
        parent_port,
        child_port,
    });
    assert!(layout.validate(&circuit).is_valid());

    let exported = layout
        .export_kicad_schematic_book(
            &circuit,
            KiCadSchematicBookExportOptions {
                root_filename: "nested.kicad_sch".into(),
                ..KiCadSchematicBookExportOptions::default()
            },
        )
        .unwrap();
    assert_eq!(exported.files.len(), 3);
    assert_eq!(
        exported.files[2]
            .projection
            .instance_path
            .matches('/')
            .count(),
        3
    );
    assert!(exported.files[1].omissions.iter().any(|omission| matches!(
        omission,
        KiCadSchematicExportOmission::SheetPortNameProjected {
            parent_name,
            emitted,
            ..
        } if parent_name == "LOAD_OUT" && emitted == "OUT"
    )));
    let mut package = exported
        .files
        .iter()
        .map(|file| (file.projection.filename.clone(), file.schematic.clone()))
        .collect::<BTreeMap<_, _>>();
    let imported =
        KiCadSchematicBookImportReport::from_files(&exported.root_filename, &package, &circuit)
            .unwrap();
    assert!(imported.layout.validate(&circuit).is_valid());
    assert_eq!(imported.layout.sheets.len(), 3);
    assert_eq!(imported.layout.sheet_ports, layout.sheet_ports);
    assert_eq!(imported.layout.sheet_links, layout.sheet_links);

    let missing = exported.files[2].projection.filename.clone();
    package.remove(&missing);
    assert_eq!(
        KiCadSchematicBookImportReport::from_files(&exported.root_filename, &package, &circuit,),
        Err(hypercircuit::KiCadSchematicImportError::MissingBookFile(
            missing
        ))
    );
}

/// Reject a board passed to schematic import and an out-of-range export precision.
#[test]
fn non_schematic_roots_are_rejected_without_mutating_circuit_truth() {
    let circuit = divider();
    let original = circuit.clone();
    assert!(KiCadSchematicImportReport::from_str("(kicad_pcb)", &circuit).is_err());
    assert_eq!(circuit, original);

    let empty = SchematicLayout::default();
    assert_eq!(
        empty.export_kicad_schematic(
            &circuit,
            KiCadSchematicExportOptions {
                decimal_places: 13,
                project_name: "invalid".into(),
            }
        ),
        Err(KiCadSchematicExportError::InvalidOptions)
    );
}

/// Exporting a half or negative quarter turn must not overflow an i8
/// degree count. Check the file orientation recovered by the importer.
#[test]
fn signed_symbol_turns_survive_degree_conversion() {
    let circuit = divider();
    let mut layout = circuit
        .auto_schematic(SchematicAutoLayoutPolicy::default())
        .unwrap()
        .layout;
    layout.wires.clear();
    for turns in [2, -1, i8::MAX, i8::MIN] {
        layout.symbols[0].quarter_turns = turns;
        let exported = layout
            .export_kicad_schematic(&circuit, KiCadSchematicExportOptions::default())
            .unwrap();
        let imported = KiCadSchematicImportReport::from_str(&exported.schematic, &circuit).unwrap();
        assert_eq!(
            imported.layout.symbols[0].quarter_turns,
            turns.rem_euclid(4)
        );
    }
}

/// Place the shared OUT net on asymmetric pins so reflection or a reversed
/// quarter turn disconnects the wire in an independent KiCad netlist.
fn asymmetric_divider(turns: i8) -> (Circuit, SchematicLayout) {
    use hypercircuit::SchematicPinSide;
    let (circuit, book) = hierarchical_divider();
    let mut layout = SchematicLayout {
        symbol_definitions: book.symbol_definitions,
        symbols: book.symbols,
        wires: vec![SchematicWire {
            id: SchematicWireId::new("link").unwrap(),
            net: NetId::new("OUT").unwrap(),
            from: book.wires[0].from.clone(),
            to: book.wires[1].to.clone(),
            waypoints: vec![],
        }],
        ..SchematicLayout::default()
    };
    let definition = layout.symbols[0].definition.clone();
    layout.symbol_definitions.retain(|d| d.id == definition);
    let unit = &mut layout.symbol_definitions[0].units[0];
    unit.body_width = Real::from(10);
    unit.body_height = Real::from(4);
    for pin in &mut unit.pins {
        let top = pin.pin.as_str() == "1";
        pin.position = if top {
            SchematicPoint::new(Real::from(-4), Real::from(-7))
        } else {
            SchematicPoint::new(Real::from(4), Real::from(7))
        };
        pin.side = if top {
            SchematicPinSide::Top
        } else {
            SchematicPinSide::Bottom
        };
    }
    unit.graphics = vec![SchematicGraphic::Line {
        from: SchematicPoint::new(Real::from(-4), Real::from(-2)),
        to: SchematicPoint::new(Real::from(4), Real::from(2)),
        stroke_width: Real::one(),
    }];
    for (i, symbol) in layout.symbols.iter_mut().enumerate() {
        symbol.position =
            SchematicPoint::new(Real::from(if i == 0 { 40 } else { 100 }), Real::from(60));
        symbol.quarter_turns = turns;
    }
    assert!(layout.validate(&circuit).is_valid());
    (circuit, layout)
}

/// A successful drawing render alone cannot detect an open circuit. Ask
/// KiCad which pins actually share one net for each cardinal placement.
#[test]
fn installed_kicad_connects_the_transformed_pins() {
    let temporary = tempfile::tempdir().unwrap();
    let directory = temporary.path();
    if kicad_cli(directory).arg("version").output().is_err() {
        return;
    }
    for turns in 0..4 {
        let (circuit, layout) = asymmetric_divider(turns);
        let file = layout
            .export_kicad_schematic(&circuit, Default::default())
            .unwrap();
        let path = directory.join(format!("asymmetric-{turns}.kicad_sch"));
        std::fs::write(&path, file.schematic).unwrap();
        assert_divider_net(directory, &path);
    }
}

/// The only multi-pin net must contain precisely the expected pair,
/// independent of the order in which the XML exporter lists attributes.
fn assert_divider_net(directory: &std::path::Path, path: &std::path::Path) {
    let netlist = path.with_extension("xml");
    let result = kicad_cli(directory)
        .args([
            "sch", "export", "netlist", "--format", "kicadxml", "--output",
        ])
        .arg(&netlist)
        .arg(path)
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let xml = std::fs::read_to_string(&netlist).unwrap();
    let mut groups = xml
        .split("<net ")
        .skip(1)
        .map(|net| {
            net.split("<node ")
                .skip(1)
                .map(|node| node.split('>').next().unwrap())
                .collect::<Vec<_>>()
        })
        .filter(|nodes| nodes.len() > 1);
    let nodes = groups.next().expect("KiCad reports an open divider");
    assert_eq!(nodes.len(), 2);
    assert!(groups.next().is_none());
    for (reference, pin) in [("U1", "2"), ("U2", "1")] {
        assert!(
            nodes
                .iter()
                .any(|n| n.contains(&format!(r#"ref="{reference}""#))
                    && n.contains(&format!(r#"pin="{pin}""#))),
            "{nodes:?}"
        );
    }
}

/// KiCad embeds Y-up definitions and counterclockwise placements in a
/// Y-down page. Verify library geometry independently of the inverse map.
#[test]
fn library_and_page_frames_are_distinct() {
    let (circuit, layout) = asymmetric_divider(1);
    let file = layout
        .export_kicad_schematic(&circuit, Default::default())
        .unwrap();
    for token in [
        "(at -4.000000 7.000000 270)",
        "(at 4.000000 -7.000000 90)",
        "(xy -4.000000 2.000000)",
        "(xy 4.000000 -2.000000)",
        "(at 40.000000 60.000000 270)",
        "(xy 33.000000 64.000000)",
        "(xy 107.000000 56.000000)",
    ] {
        assert!(file.schematic.contains(token), "{token}");
    }
    let replay = KiCadSchematicImportReport::from_str(&file.schematic, &circuit).unwrap();
    assert_eq!(replay.layout.symbol_definitions, layout.symbol_definitions);
    assert_eq!(replay.layout.symbols, layout.symbols);
    assert_eq!(replay.layout.wires[0].from, layout.wires[0].from);
    assert_eq!(replay.layout.wires[0].to, layout.wires[0].to);
}

/// Round once on exact decimals and preserve a pin when rounding its
/// placement and offset separately disagrees with rounding the sum.
#[test]
fn wire_meets_the_projected_pin_at_decimal_ties() {
    let (circuit, mut layout) = asymmetric_divider(0);
    layout.symbols[0].position.x = "40.015".parse().unwrap();
    let pin = layout.symbol_definitions[0].units[0]
        .pins
        .iter_mut()
        .find(|p| p.pin.as_str() == "2")
        .unwrap();
    pin.position.x = "4.015".parse().unwrap();
    let report = layout
        .export_kicad_schematic(
            &circuit,
            KiCadSchematicExportOptions {
                decimal_places: 2,
                ..Default::default()
            },
        )
        .unwrap();
    assert!(report.schematic.contains("(at 40.02 60.00 0)"));
    assert!(report.schematic.contains("(xy 44.04 67.00)"));
    let replay = KiCadSchematicImportReport::from_str(&report.schematic, &circuit).unwrap();
    assert_eq!(replay.layout.wires[0].from, layout.wires[0].from);
}

/// A nonzero segment with identical projected endpoints cannot be
/// represented at the requested precision.
#[test]
fn refuse_collapsed_native_segment() {
    let (circuit, mut layout) = asymmetric_divider(0);
    layout.wires[0].waypoints = vec![SchematicPoint::new(
        "44.0000001".parse().unwrap(),
        Real::from(67),
    )];
    assert!(
        layout
            .export_kicad_schematic(&circuit, Default::default())
            .is_err()
    );
    assert!(
        layout
            .export_kicad_schematic(
                &circuit,
                KiCadSchematicExportOptions {
                    decimal_places: 7,
                    ..Default::default()
                }
            )
            .is_ok()
    );
}

/// A caller-chosen root name must not overwrite a generated child
/// when files are collected into a package.
#[test]
fn refuse_duplicate_book_basename() {
    let (circuit, layout) = hierarchical_divider();
    let files = layout
        .export_kicad_schematic_book(&circuit, Default::default())
        .unwrap()
        .files;
    let root_filename = files[1].projection.filename.clone();
    assert!(
        layout
            .export_kicad_schematic_book(
                &circuit,
                KiCadSchematicBookExportOptions {
                    root_filename,
                    ..Default::default()
                }
            )
            .is_err()
    );
}

/// Native references are global to the project. Each side of this
/// divider represents a different resistor.
#[test]
fn hierarchy_uses_distinct_instance_references() {
    let (circuit, layout) = hierarchical_divider();
    let files = layout
        .export_kicad_schematic_book(&circuit, Default::default())
        .unwrap()
        .files;
    assert!(files[0].schematic.contains(r#"(reference "U1")"#));
    assert!(files[1].schematic.contains(r#"(reference "U2")"#));
}

/// A changed sheet pin name breaks the native connection even if
/// the old hidden identities still match.
#[test]
fn book_import_checks_visible_pin_names() {
    let (circuit, layout) = hierarchical_divider();
    let report = layout
        .export_kicad_schematic_book(&circuit, Default::default())
        .unwrap();
    let mut files: BTreeMap<_, _> = report
        .files
        .into_iter()
        .map(|f| (f.projection.filename, f.schematic))
        .collect();
    let root = files.get_mut(&report.root_filename).unwrap();
    let changed = root.replacen(r#"(pin "OUT" passive"#, r#"(pin "BROKEN" passive"#, 1);
    assert_ne!(&changed, root);
    *root = changed;
    assert!(
        KiCadSchematicBookImportReport::from_files(&report.root_filename, &files, &circuit)
            .is_err()
    );
}

/// Reflection cannot be expressed by quarter turns alone.
#[test]
fn mirrored_placement_is_not_silently_imported() {
    let (circuit, layout) = asymmetric_divider(0);
    let report = layout
        .export_kicad_schematic(&circuit, Default::default())
        .unwrap();
    let changed = report
        .schematic
        .replacen("    (unit 1)", "    (mirror x)\n    (unit 1)", 1);
    assert_ne!(changed, report.schematic);
    assert!(KiCadSchematicImportReport::from_str(&changed, &circuit).is_err());
}

/// Two coincident endpoints carrying different circuit nets cannot
/// resolve a wire by picking the first placement in source order.
#[test]
fn reject_conflicting_endpoint_evidence() {
    let (circuit, mut layout) = asymmetric_divider(0);
    layout.ports.push(hypercircuit::SchematicPortPlacement {
        port: PortId::new("VIN").unwrap(),
        position: SchematicPoint::new(Real::from(44), Real::from(67)),
    });
    let report = layout
        .export_kicad_schematic(&circuit, Default::default())
        .unwrap();
    assert!(KiCadSchematicImportReport::from_str(&report.schematic, &circuit).is_err());
}

/// Only exact degree-two contacts join. Keep reversed chains, branch
/// points, cycles and adjacent but distinct decimal endpoints separate.
#[test]
fn native_junctions_use_exact_coordinates_and_valence() {
    let circuit = divider();
    let parse = |pairs: &[(&str, &str)]| {
        let mut source = String::from("(kicad_sch (lib_symbols)");
        for (index, (a, b)) in pairs.iter().enumerate() {
            source.push_str(&format!("(wire (pts (xy {a} 0) (xy {b} 0)) (uuid w{index}))(label OUT (at {a} 0) (uuid l{index}))"));
        }
        source.push(')');
        KiCadSchematicImportReport::from_str(&source, &circuit)
            .unwrap()
            .layout
            .wires
    };
    let chain = parse(&[("1.0", "2"), ("1", "0"), ("3", "2.000")]);
    assert_eq!(chain.len(), 1);
    assert_eq!(chain[0].id.as_str(), "kicad-wire-w0");
    assert_eq!(chain[0].waypoints.len(), 2);
    assert_eq!(parse(&[("0", "1"), ("1", "2"), ("1", "3")]).len(), 3);
    assert_eq!(parse(&[("0", "1"), ("1", "2"), ("2", "0")]).len(), 1);
    assert_eq!(
        parse(&[("0", "1"), ("1.00000000000000000001", "2")]).len(),
        2
    );
}

/// Load the unmodified one-turn file emitted on revision 073006107,
/// report its historical frame and upgrade it without moving either pin.
#[test]
fn legacy_library_frame_is_reported_and_upgraded() {
    let source = include_str!("fixtures/legacy-divider.kicad_sch");
    let (circuit, layout) = asymmetric_divider(1);
    let report = KiCadSchematicImportReport::from_str(source, &circuit).unwrap();
    assert!(
        report
            .omissions
            .contains(&KiCadSchematicImportOmission::LegacyDrawingFrame {
                definition: layout.symbols[0].definition.clone()
            })
    );
    assert_eq!(report.layout.symbols, layout.symbols);
    assert_eq!(report.layout.symbol_definitions, layout.symbol_definitions);
    let file = report
        .layout
        .export_kicad_schematic(&circuit, Default::default())
        .unwrap();
    assert!(file.schematic.contains("(at -4.000000 7.000000 270)"));
    let replay = KiCadSchematicImportReport::from_str(&file.schematic, &circuit).unwrap();
    assert!(
        !replay
            .omissions
            .iter()
            .any(|o| matches!(o, KiCadSchematicImportOmission::LegacyDrawingFrame { .. }))
    );
    assert_eq!(replay.layout.wires[0].to, layout.wires[0].to);
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Preserve the owning page and typed scalar failure on an unresolved
/// placement. No partial package may escape.
#[test]
fn book_projection_preserves_the_scalar_cause() {
    let (circuit, mut layout) = hierarchical_divider();
    layout.symbols[0].position.x = symbolic::symbolic_zero();
    let error = layout
        .export_kicad_schematic_book(&circuit, Default::default())
        .unwrap_err();
    let KiCadSchematicExportError::Sheet { sheet, source } = &error else {
        panic!("{error:?}")
    };
    assert_eq!(sheet, &layout.sheets[0].id);
    assert!(matches!(
        **source,
        KiCadSchematicExportError::Projection {
            source: hyperreal::Problem::UnknownZero,
            ..
        }
    ));
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .source()
            .unwrap()
            .is::<hyperreal::Problem>()
    );
}

/// The pin anchor rounds to the body edge, but that cannot justify
/// treating a strict refusal about the original lead length as zero.
#[test]
fn unresolved_pin_lead_is_not_clamped_to_zero() {
    let (circuit, mut layout) = asymmetric_divider(0);
    layout.symbol_definitions[0].units[0].pins[0].position.y =
        symbolic::symbolic_zero() - Real::from(2);
    let error = layout
        .export_kicad_schematic(&circuit, Default::default())
        .unwrap_err();
    assert!(
        matches!(error,KiCadSchematicExportError::UndecidedGeometry{field,..} if field.ends_with(".length"))
    );
}

/// A hierarchy can share a child file only with a representation for
/// repeated placements. The current sheet carrier has one parent.
#[test]
fn book_rejects_repeated_child_and_flat_import() {
    let (circuit, layout) = hierarchical_divider();
    let report = layout
        .export_kicad_schematic_book(&circuit, Default::default())
        .unwrap();
    let mut files: BTreeMap<_, _> = report
        .files
        .into_iter()
        .map(|f| (f.projection.filename, f.schematic))
        .collect();
    let root = files.get_mut(&report.root_filename).unwrap();
    assert!(KiCadSchematicImportReport::from_str(root, &circuit).is_err());
    let start = root.find("  (sheet\n").unwrap();
    let end = root.find("  (sheet_instances").unwrap();
    let duplicate = root[start..end].to_owned();
    root.insert_str(end, &duplicate);
    assert!(
        matches!(KiCadSchematicBookImportReport::from_files(&report.root_filename,&files,&circuit),Err(hypercircuit::KiCadSchematicImportError::InvalidBookMetadata(detail)) if detail.contains("repeated Sheetfile"))
    );
}
