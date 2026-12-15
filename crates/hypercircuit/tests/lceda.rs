//! Check LCEDA Pro archive records, edited placement and schematic replay.
//! Reimport relies on the original circuit and definitions for connectivity.

#![cfg(feature = "lceda")]

use std::collections::BTreeMap;
use std::str::FromStr;

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, BoardSide, Circuit, CircuitId, CircuitInstance,
    CircuitInstanceId, ComponentId, CopperZone, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, DrillShape, KeepoutId, KeepoutScope, LCEDA_PRO_EXPORT_VERSION, LandPattern,
    LandPatternId, LandPatternPad, LcedaExportError, LcedaExportOmission, LcedaImportError,
    LcedaImportOmission, LcedaProExportOptions, LcedaProExportReport, LcedaProImportReport,
    LcedaSchematicImportReport, LcedaSourceLengthUnit, Net, NetId, PadId, PadPinMap, PadShape,
    PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement, PcbRoute, PcbStackup, PcbVia, PinBinding,
    PinElectricalKind, PinRef, Plating, Real, RouteId, SchematicEndpoint, SchematicLabel,
    SchematicLabelId, SchematicLayout, SchematicPinPlacement, SchematicPinSide, SchematicPoint,
    SchematicSymbol, SchematicSymbolDefinition, SchematicSymbolDefinitionId, SchematicSymbolId,
    SchematicSymbolUnit, SchematicWire, SchematicWireId, StackupLayer, StackupLayerKind,
    TransientPolicy, ViaId, ZoneId,
};
use hyperlattice::Point2;
use hyperpath::{LinePathSegment, TraceLayer};

/// Build an integer board coordinate in source millimeters.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Link a rotated single-pin symbol to a slotted footprint on a two-layer
/// board. A second net supplies the forbidden connectivity edit.
fn fixture() -> (Circuit, SchematicLayout, PcbLayout) {
    let signal = NetId::new("SIGNAL").unwrap();
    let other = NetId::new("OTHER_").unwrap();
    let model = DeviceModelId::new("resistor").unwrap();
    let instance = CircuitInstanceId::new("R1").unwrap();
    let pin = PinRef::new("1").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("LCEDA demo").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: signal.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: other,
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Resistor,
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind: PinElectricalKind::Passive,
            optional: false,
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: instance.clone(),
        component: ComponentId::new("R1").unwrap(),
        part: None,
        model,
        pins: vec![PinBinding {
            pin: pin.clone(),
            net: signal.clone(),
        }],
        parameters: Vec::new(),
    });
    let symbol_definition = SchematicSymbolDefinitionId::new("resistor-symbol").unwrap();
    let symbol = SchematicSymbolId::new("R1:A").unwrap();
    let schematic = SchematicLayout {
        symbol_definitions: vec![SchematicSymbolDefinition {
            id: symbol_definition.clone(),
            model: DeviceModelId::new("resistor").unwrap(),
            name: "resistor".into(),
            units: vec![SchematicSymbolUnit {
                unit: 1,
                body_width: Real::from(20),
                body_height: Real::from(12),
                pins: vec![SchematicPinPlacement {
                    pin: pin.clone(),
                    position: SchematicPoint::new(Real::from(-3), Real::from(-4)),
                    side: SchematicPinSide::Left,
                }],
                graphics: Vec::new(),
            }],
        }],
        symbols: vec![SchematicSymbol {
            id: symbol.clone(),
            instance: instance.clone(),
            definition: symbol_definition,
            unit: 1,
            position: SchematicPoint::new(Real::from(3), Real::from(4)),
            quarter_turns: 1,
        }],
        wires: vec![SchematicWire {
            id: SchematicWireId::new("signal-wire").unwrap(),
            net: signal.clone(),
            from: SchematicEndpoint::Pin {
                symbol,
                pin: pin.clone(),
            },
            waypoints: vec![SchematicPoint::new(Real::from(10), Real::zero())],
            to: SchematicEndpoint::Junction(SchematicPoint::new(Real::from(10), Real::from(10))),
        }],
        labels: vec![SchematicLabel {
            id: SchematicLabelId::new("signal-label").unwrap(),
            net: signal.clone(),
            position: SchematicPoint::new(Real::from(6), Real::from(7)),
            text: "SIGNAL".into(),
        }],
        ..SchematicLayout::default()
    };
    let front = TraceLayer(0);
    let back = TraceLayer(1);
    let pattern = LandPatternId::new("R_0603").unwrap();
    let layout = PcbLayout {
        id: BoardId::new("main-board").unwrap(),
        outline: BoardOutline {
            exterior: vec![point(0, 0), point(30, 0), point(30, 20), point(0, 20)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: vec![
                vec![point(20, 10), point(22, 10), point(22, 12), point(20, 12)]
                    .try_into()
                    .expect("integer polygon coordinates are strictly orderable"),
            ],
        },
        stackup: PcbStackup {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(front),
                    thickness: Real::from(1),
                    material: Some("copper".into()),
                },
                StackupLayer {
                    name: "Core".into(),
                    kind: StackupLayerKind::Dielectric,
                    thickness: Real::from(2),
                    material: Some("FR4".into()),
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(back),
                    thickness: Real::from(1),
                    material: Some("copper".into()),
                },
            ],
        },
        land_patterns: vec![LandPattern {
            id: pattern.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: point(0, 0),
                rotation_degrees: Real::from(30),
                copper_layers: vec![front, back],
                shape: PadShape::Obround {
                    width: Real::from(2),
                    height: Real::from(3),
                },
                drill: Some(DrillShape::Slot {
                    start: point(0, -1),
                    end: point(0, 1),
                    width: Real::from(1),
                }),
                plating: Plating::Plated,
                solder_mask_margin: Some(Real::zero()),
                paste_margin: None,
            }],
            pin_map: vec![PadPinMap {
                pin,
                pad: PadId::new("1").unwrap(),
            }],
            graphics: Vec::new(),
            body: None,
            models: Vec::new(),
        }],
        placements: vec![PcbPlacement {
            instance,
            land_pattern: pattern,
            position: point(5, 5),
            rotation_degrees: Real::zero(),
            side: BoardSide::Front,
        }],
        placement_constraints: Vec::new(),
        routes: vec![PcbRoute {
            id: RouteId::new("signal-route").unwrap(),
            net: signal.clone(),
            layer: front,
            width: Real::from(1),
            segments: vec![
                LinePathSegment::new(
                    point(5, 5),
                    point(15, 8),
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .expect("integer line endpoints are strictly orderable")
                .into(),
            ],
        }],
        vias: vec![PcbVia {
            id: ViaId::new("signal-via").unwrap(),
            net: signal.clone(),
            start_layer: front,
            end_layer: back,
            center: point(15, 8),
            land_diameter: Real::from(2),
            drill_diameter: Real::from(1),
            plating: Plating::Plated,
            mask: hypercircuit::ViaMaskIntent::default(),
        }],
        zones: vec![CopperZone {
            id: ZoneId::new("signal-zone").unwrap(),
            net: signal,
            layer: back,
            boundary: vec![point(14, 7), point(19, 7), point(19, 12), point(14, 12)],
            clearance: Real::zero(),
            fill: hypercircuit::CopperZoneFill::Solid,
            connection: hypercircuit::CopperZoneConnection::Solid,
            islands: hypercircuit::CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
        }],
        keepouts: vec![PcbKeepout {
            id: KeepoutId::new("mounting").unwrap(),
            boundary: vec![point(24, 14), point(28, 14), point(28, 18), point(24, 18)],
            scope: KeepoutScope::Copper(vec![front, back]),
        }],
        rules: PcbDesignRules::default(),
    };
    (circuit, schematic, layout)
}

/// Compare repeated exports byte for byte, parse both halves of every
/// record and check mil conversion, extension data and declared losses.
#[test]
fn exports_deterministic_parseable_pro_archive_with_authored_pcb_records() {
    let (circuit, schematic, layout) = fixture();
    assert!(circuit.validate().is_valid());
    assert!(schematic.validate(&circuit).is_valid());
    assert!(layout.validate(&circuit).is_valid());

    let first = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let second = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();

    assert_eq!(first.archive, second.archive);
    assert_eq!(first.version, LCEDA_PRO_EXPORT_VERSION);
    assert_eq!(first.version, 6);
    // Component R1 and pad 1 keep their original keys. The colon in
    // schematic symbol R1:A selects the escaped UTF-8 representation.
    for key in ["pcb_R1", "pad_1", "c__52313a41"] {
        assert!(first.record_stream.contains(&format!(r#""id":"{key}""#)));
    }
    assert!(first.archive.starts_with(b"PK\x03\x04"));
    let files = stored_zip_files(&first.archive);
    assert_eq!(files["project2.json"], first.project_json.as_bytes());
    assert_eq!(files["LCEDA_demo.epru"], first.record_stream.as_bytes());
    assert!(files.contains_key("IMAGE/"));
    serde_json::from_str::<serde_json::Value>(&first.project_json).unwrap();
    for line in first.record_stream.lines() {
        let (header, body) = line.split_once("||").unwrap();
        serde_json::from_str::<serde_json::Value>(header).unwrap();
        serde_json::from_str::<serde_json::Value>(body.strip_suffix('|').unwrap()).unwrap();
    }
    for doc_type in [
        "FOOTPRINT",
        "SYMBOL",
        "DEVICE",
        "SCH",
        "SCH_PAGE",
        "PCB",
        "CONFIG",
        "FONT",
    ] {
        assert!(
            first
                .record_stream
                .contains(&format!("\"docType\":\"{doc_type}\""))
        );
    }
    for record_type in ["PAD_NET", "TRACK", "VIA", "COPPERAREA"] {
        assert!(
            first
                .record_stream
                .contains(&format!("\"type\":\"{record_type}\""))
        );
    }
    assert!(first.record_stream.contains("\"hypercircuitFill\""));
    assert!(first.record_stream.contains("\"hypercircuitConnection\""));
    assert!(first.record_stream.contains("\"hypercircuitIslands\""));
    assert!(first.record_stream.contains("\"hypercircuitVia\""));
    assert!(first.record_stream.contains("\"hypercircuitZone\""));
    assert!(first.record_stream.contains("\"hypercircuitLabel\""));
    assert!(first.record_stream.contains("\"relativeAngle\":30"));
    assert!(first.numeric_projections.iter().any(|projection| {
        projection.emitted_unit == "mil" && projection.emitted == "39.370079"
    }));
    assert!(
        first
            .omissions
            .contains(&LcedaExportOmission::DetailedStackup)
    );
    assert!(
        first
            .omissions
            .contains(&LcedaExportOmission::EditorConformanceReview)
    );
    assert!(first.omissions.contains(&LcedaExportOmission::Keepouts(1)));
    assert!(first.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::ZonePolicyExtension { zone } if zone == "signal-zone"
    )));
    assert!(first.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::RoutedSlotApproximation { land_pattern, pad }
            if land_pattern == "R_0603" && pad == "1"
    )));
}

/// Even a circuit-only export must reject zero fractional digits.
#[test]
fn rejects_zero_precision() {
    let (circuit, _, _) = fixture();
    let error = LcedaProExportReport::from_design(
        &circuit,
        None,
        None,
        LcedaProExportOptions {
            decimal_places: 0,
            ..LcedaProExportOptions::millimeters()
        },
    )
    .unwrap_err();
    assert_eq!(error, LcedaExportError::InvalidOptions);
}

/// Replay the exact value of an edited mil token and require a stable
/// second import. Reject rewiring, missing PCB records, duplicate contour
/// indices and invalid archive framing.
#[test]
fn supported_pcb_subset_imports_editor_changes_and_reexports_stably() {
    let (circuit, schematic, layout) = fixture();
    let exported = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let imported = LcedaProImportReport::from_archive(
        &circuit,
        &layout,
        &exported.archive,
        LcedaSourceLengthUnit::Millimeter,
    )
    .unwrap();
    assert!(imported.layout.validate(&circuit).is_valid());
    assert_eq!(imported.placements, 1);
    assert_eq!(imported.route_segments, 1);
    assert_eq!(imported.vias, 1);
    assert_eq!(imported.zones, 1);
    assert_eq!(imported.outline_segments, 8);
    assert!(!imported.numeric_imports.is_empty());
    assert!(
        imported
            .omissions
            .contains(&LcedaImportOmission::BaselineCircuitTruth)
    );
    assert!(
        imported
            .omissions
            .contains(&LcedaImportOmission::BaselinePhysicalDefinitions)
    );
    let connectivity_edit = replace_archive_token(
        exported.archive.clone(),
        b"\"locked\":false,\"netName\":\"SIGNAL\",\"startX\"",
        b"\"locked\":false,\"netName\":\"OTHER_\",\"startX\"",
    );
    assert!(matches!(
        LcedaProImportReport::from_archive(
            &circuit,
            &layout,
            &connectivity_edit,
            LcedaSourceLengthUnit::Millimeter,
        ),
        Err(LcedaImportError::InvalidField(field)) if field == "route.signal-route.net"
    ));
    let missing_pcb = replace_archive_token(
        exported.archive.clone(),
        b"\"docType\":\"PCB\"",
        b"\"docType\":\"PCX\"",
    );
    assert_eq!(
        LcedaProImportReport::from_archive(
            &circuit,
            &layout,
            &missing_pcb,
            LcedaSourceLengthUnit::Millimeter,
        ),
        Err(LcedaImportError::InvalidResult)
    );
    let duplicate_outline = replace_archive_token(
        exported.archive.clone(),
        b"\"hypercircuitContour\":\"board.exterior\",\"hypercircuitSegment\":1",
        b"\"hypercircuitContour\":\"board.exterior\",\"hypercircuitSegment\":0",
    );
    assert!(matches!(
        LcedaProImportReport::from_archive(
            &circuit,
            &layout,
            &duplicate_outline,
            LcedaSourceLengthUnit::Millimeter,
        ),
        Err(LcedaImportError::InvalidField(field)) if field == "outline.board.exterior[0]"
    ));

    let edited_archive = replace_archive_token(
        exported.archive.clone(),
        b"\"x\":196.850394",
        b"\"x\":236.220472",
    );
    let edited = LcedaProImportReport::from_archive(
        &circuit,
        &layout,
        &edited_archive,
        LcedaSourceLengthUnit::Millimeter,
    )
    .unwrap();
    assert_eq!(
        edited.layout.placements[0].position.x,
        (Real::from_str("236.220472").unwrap() * Real::from(127) / Real::from(5000)).unwrap()
    );
    assert_ne!(
        edited.layout.placements[0].position.x,
        layout.placements[0].position.x
    );

    let reexported = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&edited.layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert!(reexported.record_stream.contains("\"x\":236.220472"));
    let replay = LcedaProImportReport::from_archive(
        &circuit,
        &layout,
        &reexported.archive,
        LcedaSourceLengthUnit::Millimeter,
    )
    .unwrap();
    assert_eq!(replay.layout, edited.layout);
    assert_eq!(
        LcedaProImportReport::from_archive(
            &circuit,
            &layout,
            b"not a zip",
            LcedaSourceLengthUnit::Millimeter,
        ),
        Err(LcedaImportError::InvalidArchive)
    );
}

/// Move the symbol and wire bend, edit the label and replay those
/// changes. Preserve the anchored pin and net, reject a changed net
/// and require the schematic page.
#[test]
fn supported_schematic_presentation_imports_editor_changes_without_connectivity_changes() {
    let (circuit, schematic, layout) = fixture();
    let exported = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let imported =
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &exported.archive).unwrap();
    assert_eq!(imported.schematic, schematic);
    assert_eq!(imported.symbols, 1);
    assert_eq!(imported.wires, 1);
    assert_eq!(imported.labels, 1);
    assert!(!imported.numeric_imports.is_empty());
    assert!(
        imported
            .omissions
            .contains(&LcedaImportOmission::BaselineSchematicTopology)
    );
    assert!(imported.omissions.iter().any(|omission| matches!(
        omission,
        LcedaImportOmission::AnchoredWireEndpointPreserved { wire, endpoint }
            if wire == "signal-wire" && *endpoint == "from"
    )));
    let connectivity_edit = replace_archive_token(
        exported.archive.clone(),
        b"\"net\":\"SIGNAL\",\"text\":\"SIGNAL\"",
        b"\"net\":\"OTHER_\",\"text\":\"SIGNAL\"",
    );
    assert!(matches!(
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &connectivity_edit),
        Err(LcedaImportError::InvalidField(field)) if field == "label.signal-label.net"
    ));
    let missing_page = replace_archive_token(
        exported.archive.clone(),
        b"\"docType\":\"SCH_PAGE\"",
        b"\"docType\":\"SCH_PAGX\"",
    );
    assert_eq!(
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &missing_page),
        Err(LcedaImportError::InvalidResult)
    );

    let edited_archive = replace_archive_token(exported.archive.clone(), b"\"x\":3", b"\"x\":4");
    let edited_archive =
        replace_archive_token(edited_archive, b"\"rotation\":90", b"\"rotation\": 0");
    let edited_archive = replace_archive_token(
        edited_archive,
        b"\"text\":\"SIGNAL\"",
        b"\"text\":\"EDITED\"",
    );
    let edited_archive = replace_archive_token(
        edited_archive,
        b"\"endX\":10,\"endY\":0",
        b"\"endX\":11,\"endY\":0",
    );
    let edited_archive = replace_archive_token(
        edited_archive,
        b"\"startX\":10,\"startY\":0",
        b"\"startX\":11,\"startY\":0",
    );
    let edited =
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &edited_archive).unwrap();
    assert_eq!(edited.schematic.symbols[0].position.x, Real::from(4));
    assert_eq!(edited.schematic.symbols[0].quarter_turns, 0);
    assert_eq!(edited.schematic.labels[0].text, "EDITED");
    assert_eq!(
        edited.schematic.wires[0].waypoints,
        vec![SchematicPoint::new(Real::from(11), Real::zero())]
    );
    assert_eq!(edited.schematic.wires[0].net, schematic.wires[0].net);
    assert_eq!(edited.schematic.wires[0].from, schematic.wires[0].from);
    assert!(edited.schematic.validate(&circuit).is_valid());

    let reexported = LcedaProExportReport::from_design(
        &circuit,
        Some(&edited.schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let replay =
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &reexported.archive)
            .unwrap();
    assert_eq!(replay.schematic, edited.schematic);
}

/// Extract uncompressed members from the fixture's local headers. Check
/// their bytes against a directory-based reader that verifies each CRC.
/// Assumes the exporter's fixed-size headers and valid UTF-8 names.
fn stored_zip_files(bytes: &[u8]) -> BTreeMap<String, Vec<u8>> {
    let mut files = BTreeMap::new();
    let mut offset = 0;
    while bytes.get(offset..offset + 4) == Some(&0x0403_4b50_u32.to_le_bytes()) {
        let size = u32::from_le_bytes(bytes[offset + 18..offset + 22].try_into().unwrap()) as usize;
        let name_len =
            u16::from_le_bytes(bytes[offset + 26..offset + 28].try_into().unwrap()) as usize;
        let extra_len =
            u16::from_le_bytes(bytes[offset + 28..offset + 30].try_into().unwrap()) as usize;
        let name_start = offset + 30;
        let content_start = name_start + name_len + extra_len;
        let name = String::from_utf8(bytes[name_start..name_start + name_len].to_vec()).unwrap();
        files.insert(name, bytes[content_start..content_start + size].to_vec());
        offset = content_start + size;
    }
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    assert_eq!(archive.len(), files.len());
    for i in 0..archive.len() {
        let mut member = archive.by_index(i).unwrap();
        let mut contents = Vec::new();
        std::io::Read::read_to_end(&mut member, &mut contents).unwrap();
        assert_eq!(contents, files[member.name()]);
    }
    files
}

/// Replace a unique, equal-length token inside a single stored member.
/// Keep offsets fixed and update both checksum copies so the intended
/// document edit reaches the importer in a valid archive.
fn replace_archive_token(mut bytes: Vec<u8>, source: &[u8], replacement: &[u8]) -> Vec<u8> {
    assert_eq!(source.len(), replacement.len());
    let matches = bytes
        .windows(source.len())
        .enumerate()
        .filter_map(|(index, value)| (value == source).then_some(index))
        .collect::<Vec<_>>();
    assert_eq!(matches.len(), 1);
    let edited = matches[0];
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(&bytes)).unwrap();
    for i in 0..archive.len() {
        let member = archive.by_index(i).unwrap();
        let start = usize::try_from(member.data_start()).unwrap();
        let end = start + usize::try_from(member.size()).unwrap();
        if edited >= start && edited + source.len() <= end {
            assert_eq!(member.compression(), zip::CompressionMethod::Stored);
            let local = usize::try_from(member.header_start()).unwrap() + 14;
            let central = usize::try_from(member.central_header_start()).unwrap() + 16;
            drop(member);
            drop(archive);
            bytes[edited..edited + source.len()].copy_from_slice(replacement);
            let crc = test_crc32(&bytes[start..end]).to_le_bytes();
            bytes[local..local + 4].copy_from_slice(&crc);
            bytes[central..central + 4].copy_from_slice(&crc);
            stored_zip_files(&bytes);
            return bytes;
        }
    }
    panic!("edited token was not inside a stored ZIP member");
}

/// Compute the reflected ZIP CRC-32 over one uncompressed member.
fn test_crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xffff_ffff_u32;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320_u32 & (0_u32.wrapping_sub(crc & 1)));
        }
    }
    !crc
}

/// Exercise both baseline importers with the same well-formed local
/// records. No edits may escape a missing or contradictory directory.
#[test]
fn both_importers_require_a_complete_consistent_archive() {
    let (circuit, schematic, layout) = fixture();
    let exported = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let bytes = &exported.archive;
    let end = bytes.len() - 22;
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let directory = zip.by_index(0).unwrap().central_header_start() as usize;
    let member = zip.by_name("LCEDA_demo.epru").unwrap();
    let local = member.header_start() as usize;
    let central = member.central_header_start() as usize;
    let check = |data: &[u8]| {
        let pcb = LcedaProImportReport::from_archive(
            &circuit,
            &layout,
            data,
            LcedaSourceLengthUnit::Millimeter,
        )
        .map(|_| ());
        let drawing =
            LcedaSchematicImportReport::from_archive(&circuit, &schematic, data).map(|_| ());
        (pcb, drawing)
    };
    let invalid = (
        Err(LcedaImportError::InvalidArchive),
        Err(LcedaImportError::InvalidArchive),
    );
    assert_eq!(check(bytes), (Ok(()), Ok(())));
    for cut in [directory, central, end, bytes.len() - 1] {
        assert_eq!(check(&bytes[..cut]), invalid, "cut at {cut}");
    }
    // Local stored lengths, directory flags, method, CRC, lengths,
    // disk, offset and name, then end-record disk, counts and bounds.
    for offset in [
        local + 22,
        central + 8,
        central + 10,
        central + 16,
        central + 20,
        central + 24,
        central + 34,
        central + 42,
        central + 46,
        end + 4,
        end + 6,
        end + 8,
        end + 10,
        end + 12,
        end + 16,
        end + 20,
    ] {
        let mut changed = bytes.clone();
        changed[offset] ^= 1;
        assert_eq!(check(&changed), invalid, "changed byte {offset}");
    }
    let mut commented = bytes.clone();
    commented.extend_from_slice(b"ok");
    assert_eq!(check(&commented), invalid);
    commented[end + 20] = 2;
    assert_eq!(check(&commented), (Ok(()), Ok(())));
    // Directory entries may be permuted independently of the local records.
    let mut reordered = bytes.clone();
    reordered[directory..end].rotate_left(central - directory);
    assert_eq!(check(&reordered), (Ok(()), Ok(())));
}

/// Select record bodies for independent checks of exported editor fields.
fn bodies(report: &LcedaProExportReport, kind: &str) -> Vec<serde_json::Value> {
    report
        .record_stream
        .lines()
        .filter_map(|line| {
            let (head, body) = line.split_once("||").unwrap();
            let header: serde_json::Value = serde_json::from_str(head).unwrap();
            (header["type"] == kind)
                .then(|| serde_json::from_str(body.strip_suffix('|').unwrap()).unwrap())
        })
        .collect()
}

/// Rotate the local pin (-3,-4) around the symbol center (3,4) before
/// joining the wire. Baseline replay alone cannot detect a detached wire.
#[test]
fn wire_uses_placed_pin_for_each_quarter_turn() {
    let (circuit, mut schematic, _) = fixture();
    for (turns, x, y) in [
        (1, 7, 1),
        (2, 6, 8),
        (-1, -1, 7),
        (i8::MIN, 0, 0),
        (i8::MAX, -1, 7),
    ] {
        schematic.symbols[0].quarter_turns = turns;
        let report = LcedaProExportReport::from_design(
            &circuit,
            Some(&schematic),
            None,
            LcedaProExportOptions::millimeters(),
        )
        .unwrap();
        let lines = bodies(&report, "LINE");
        assert_eq!(lines[0]["startX"], x);
        assert_eq!(lines[0]["startY"], y);
        assert_eq!(lines[0]["endX"], 10);
        assert_eq!(lines[0]["endY"], 0);
        let replay =
            LcedaSchematicImportReport::from_archive(&circuit, &schematic, &report.archive)
                .unwrap();
        assert_eq!(replay.schematic, schematic);
    }
}

/// Nonconsecutive IDs identify conductors by stack position even when
/// the rear ID is zero. Each component mounts the same local definition.
#[test]
fn local_copper_uses_the_pcb_stack_for_pads_and_artwork() {
    use hypercircuit::{
        LandPatternGraphic, LandPatternGraphicId, LandPatternGraphicPrimitive, LayerRole,
    };
    let (circuit, _, mut board) = fixture();
    board.routes.clear();
    board.vias.clear();
    board.zones.clear();
    board.keepouts.clear();
    let mut inner = board.stackup.layers[0].clone();
    inner.name = "In1.Cu".into();
    inner.kind = StackupLayerKind::Conductor(TraceLayer(41));
    board.stackup.layers[0].kind = StackupLayerKind::Conductor(TraceLayer(7));
    board.stackup.layers[2].kind = StackupLayerKind::Conductor(TraceLayer(0));
    board.stackup.layers.insert(1, inner);
    let pattern = &mut board.land_patterns[0];
    pattern.pads[0].drill = None;
    pattern.graphics.push(LandPatternGraphic {
        id: LandPatternGraphicId::new("mark").unwrap(),
        layer: LayerRole::Copper(TraceLayer(7)),
        stroke_width: Some(Real::one()),
        primitive: LandPatternGraphicPrimitive::Circle {
            center: point(1, 2),
            radius: Real::one(),
        },
    });
    for (layer, id) in [(7, 1), (41, 21), (0, 2)] {
        board.land_patterns[0].pads[0].copper_layers = vec![TraceLayer(layer)];
        board.land_patterns[0].graphics[0].layer = LayerRole::Copper(TraceLayer(layer));
        for side in [BoardSide::Front, BoardSide::Back] {
            board.placements[0].side = side;
            let report = LcedaProExportReport::from_design(
                &circuit,
                None,
                Some(&board),
                LcedaProExportOptions::millimeters(),
            )
            .unwrap();
            assert_eq!(bodies(&report, "PAD")[0]["layerId"], id);
            assert_eq!(bodies(&report, "CIRCLE")[0]["layerId"], id);
            assert_eq!(
                bodies(&report, "COMPONENT")[0]["layerId"],
                if side == BoardSide::Front { 1 } else { 2 }
            );
            let replay = LcedaProImportReport::from_archive(
                &circuit,
                &board,
                &report.archive,
                LcedaSourceLengthUnit::Millimeter,
            )
            .unwrap();
            assert_eq!(replay.layout.land_patterns, board.land_patterns);
        }
    }
    for (pad, artwork) in [(vec![7, 42], 7), (vec![0], 42)] {
        board.land_patterns[0].pads[0].copper_layers = pad.into_iter().map(TraceLayer).collect();
        board.land_patterns[0].graphics[0].layer = LayerRole::Copper(TraceLayer(artwork));
        assert_eq!(
            LcedaProExportReport::from_design(
                &circuit,
                None,
                Some(&board),
                LcedaProExportOptions::millimeters()
            ),
            Err(LcedaExportError::UnknownConductor(TraceLayer(42)))
        );
    }
}

/// Preserve the selected lands in an extension even when a drilled
/// pad needs the editor's generic multilayer representation.
#[test]
fn drilled_subset_is_explicit_in_the_footprint_and_loss_report() {
    let (circuit, _, mut board) = fixture();
    for ids in [vec![], vec![1], vec![0, 1]] {
        let layers: Vec<_> = ids.iter().copied().map(TraceLayer).collect();
        board.land_patterns[0].pads[0].copper_layers = layers.clone();
        let report = LcedaProExportReport::from_design(
            &circuit,
            None,
            Some(&board),
            LcedaProExportOptions::millimeters(),
        )
        .unwrap();
        let pads = bodies(&report, "PAD");
        assert_eq!(pads[0]["layerId"], 12);
        assert_eq!(pads[0]["hypercircuitLayers"], serde_json::json!(ids));
        assert_eq!(
            report
                .omissions
                .contains(&LcedaExportOmission::PadCopperSelection {
                    land_pattern: "R_0603".into(),
                    pad: "1".into(),
                    layers,
                }),
            ids.len() != 2
        );
    }
}

/// Two board records for a single route cannot disagree about width.
/// Check both via ends, tracks and zones against the native conductor IDs.
#[test]
fn inconsistent_route_attributes_are_rejected() {
    let (circuit, _, mut board) = fixture();
    board.routes[0].segments.push(
        LinePathSegment::new(
            point(15, 8),
            point(16, 9),
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
    );
    let report = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&board),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let read = |bytes: &[u8]| {
        LcedaProImportReport::from_archive(
            &circuit,
            &board,
            bytes,
            LcedaSourceLengthUnit::Millimeter,
        )
    };
    assert_eq!(read(&report.archive).unwrap().route_segments, 2);
    for (old, new, field) in [
        (
            r#""hypercircuitSegment":1,"layerId":1,"locked":false,"netName""#,
            r#""hypercircuitSegment":1,"layerId":2,"locked":false,"netName""#,
            "layerId",
        ),
        (
            r#""startX":590.551181,"startY":314.96063,"width":39.370079"#,
            r#""startX":590.551181,"startY":314.96063,"width":49.370079"#,
            "route.signal-route.segment[1]",
        ),
        (r#""startLayer":1"#, r#""startLayer":2"#, "startLayer"),
        (r#""endLayer":2"#, r#""endLayer":1"#, "endLayer"),
        (
            r#""hypercircuitZone":"signal-zone","layerId":2"#,
            r#""hypercircuitZone":"signal-zone","layerId":1"#,
            "layerId",
        ),
    ] {
        let changed = replace_archive_token(report.archive.clone(), old.as_bytes(), new.as_bytes());
        assert_eq!(
            read(&changed).unwrap_err(),
            LcedaImportError::InvalidField(field.into()),
            "{old}"
        );
    }
}

/// Pack a single edited stream independently of the HyperCircuit writer.
fn packed_stream(stream: &str) -> Vec<u8> {
    use std::io::Write;
    let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    zip.start_file(
        "editor.epru",
        zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Stored),
    )
    .unwrap();
    zip.write_all(stream.as_bytes()).unwrap();
    zip.finish().unwrap().into_inner()
}

/// A JSON number and a quoted decimal with more digits than binary64
/// can retain must denote the same exact coordinate. Reject duplicate keys.
#[test]
fn editor_digits_survive_board_and_schematic_import() {
    let (circuit, schematic, board) = fixture();
    let report = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        Some(&board),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let digits = "3.000000000000000000001";
    let exact = Real::from_str(digits).unwrap();
    for value in [digits.to_owned(), format!("\"{digits}\"")] {
        let stream = report
            .record_stream
            .replace(r#""x":3,"y":4"#, &format!(r#""x":{value},"y":4"#))
            .replace(
                r#""x":196.850394,"y":196.850394"#,
                &format!(r#""x":{value},"y":196.850394"#),
            )
            .replace(
                r#""points":[[551.181102,"#,
                &format!(r#""points":[[{value},"#),
            );
        let bytes = packed_stream(&stream);
        let drawing =
            LcedaSchematicImportReport::from_archive(&circuit, &schematic, &bytes).unwrap();
        assert_eq!(drawing.schematic.symbols[0].position.x, exact);
        assert!(
            drawing
                .numeric_imports
                .iter()
                .any(|entry| entry.source == digits)
        );
        let pcb = LcedaProImportReport::from_archive(
            &circuit,
            &board,
            &bytes,
            LcedaSourceLengthUnit::Mil,
        )
        .unwrap();
        assert_eq!(pcb.layout.placements[0].position.x, exact);
        assert_eq!(pcb.layout.zones[0].boundary[0].x, exact);
        assert_eq!(
            pcb.numeric_imports
                .iter()
                .filter(|entry| entry.source == digits)
                .count(),
            2
        );
    }
    let bytes = packed_stream(
        &report
            .record_stream
            .replace(r#""x":3,"y":4"#, r#""\u0078":2,"x":3,"y":4"#),
    );
    assert!(matches!(
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &bytes),
        Err(LcedaImportError::InvalidRecord(_))
    ));
}

/// Header punctuation inside a quoted ID is not a record boundary.
#[test]
fn wire_id_can_contain_the_record_separator() {
    let (circuit, mut schematic, _) = fixture();
    schematic.wires[0].id = SchematicWireId::new("A||B").unwrap();
    let report = LcedaProExportReport::from_design(
        &circuit,
        Some(&schematic),
        None,
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert_eq!(
        LcedaSchematicImportReport::from_archive(&circuit, &schematic, &report.archive)
            .unwrap()
            .schematic,
        schematic
    );
}

/// A finite identity that the strict predicate does not resolve.
#[path = "support/symbolic.rs"]
mod symbolic;

/// Failure to order a vertex must not be described as a non-finite coordinate.
#[test]
fn polygon_extrema_retain_the_refused_comparison() {
    let (circuit, _, mut board) = fixture();
    let mut last = point(0, 1);
    last.x = symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::classify_real_sign(
        &(last.x.clone() - Real::zero()),
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("expected unresolved order")
    };
    board.land_patterns[0].pads[0].shape = PadShape::Polygon {
        vertices: vec![point(0, 0), point(1, 0), last],
    };
    assert_eq!(
        LcedaProExportReport::from_design(
            &circuit,
            None,
            Some(&board),
            LcedaProExportOptions::millimeters()
        ),
        Err(LcedaExportError::UndecidedExtent {
            field: "footprint.R_0603.pad.1.vertices[2].x".into(),
            needed,
            stage,
        })
    );
}

/// Compare the literal JSON number in the ZIP with the independent
/// nearest-even result, the receipt and the scalar restored from it.
#[test]
fn schematic_coordinates_round_once_and_replay_the_reported_digits() {
    let (circuit, mut drawing, _) = fixture();
    for (input, places, expected) in [
        ("2.675", 2, "2.68"),
        ("-2.665", 2, "-2.66"),
        ("-0.005", 2, "0"),
        ("0.000000000000001", 15, "0.000000000000001"),
        ("9007199254740993", 6, "9007199254740993"),
        (
            "1234567890123456.000000000000001",
            15,
            "1234567890123456.000000000000001",
        ),
    ] {
        drawing.labels[0].position.x = input.parse().unwrap();
        let export = LcedaProExportReport::from_design(
            &circuit,
            Some(&drawing),
            None,
            LcedaProExportOptions {
                decimal_places: places,
                ..LcedaProExportOptions::millimeters()
            },
        )
        .unwrap();
        let receipt = export
            .numeric_projections
            .iter()
            .find(|p| p.field == "schematic.page-1.label.signal-label.x")
            .unwrap();
        assert_eq!(receipt.emitted, expected, "{input}");
        let files = stored_zip_files(&export.archive);
        let stream = std::str::from_utf8(&files["LCEDA_demo.epru"]).unwrap();
        let line = stream
            .lines()
            .find(|line| line.contains(r#""type":"NETLABEL""#))
            .unwrap();
        assert!(line.contains(&format!(r#""x":{expected},"#)), "{line}");
        let restored =
            LcedaSchematicImportReport::from_archive(&circuit, &drawing, &export.archive).unwrap();
        assert_eq!(
            restored.schematic.labels[0].position.x,
            expected.parse::<Real>().unwrap()
        );
        assert!(
            restored
                .numeric_imports
                .iter()
                .any(|n| n.field == "label.signal-label.position.x" && n.source == expected)
        );
    }
}

/// Preserve nested JSON numbers in pad dimensions, physical points
/// and policy extensions. Square inches require two factors of 1000.
#[test]
fn nested_physical_projections_remain_unquoted_and_exactly_scaled() {
    let (circuit, _, mut board) = fixture();
    let small: Real = "0.000000000000000001".parse().unwrap();
    board.land_patterns[0].pads[0].shape = PadShape::RoundedRectangle {
        width: Real::from(2),
        height: Real::from(3),
        corner_radius: small.clone(),
    };
    let zone = &mut board.zones[0];
    zone.boundary[0].x = "0.014000000000000001".parse().unwrap();
    zone.fill = hypercircuit::CopperZoneFill::Hatched {
        line_width: small.clone(),
        gap: Real::one(),
        angle_degrees: Real::from(30),
    };
    zone.connection = hypercircuit::CopperZoneConnection::ThermalRelief {
        air_gap: small,
        spoke_width: Real::one(),
        spoke_count: 4,
    };
    zone.islands = hypercircuit::CopperZoneIslandPolicy::remove_unconnected()
        .with_minimum_area("0.000000000000000000001".parse().unwrap());
    let export = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&board),
        LcedaProExportOptions {
            source_length_unit: LcedaSourceLengthUnit::Inch,
            decimal_places: 15,
        },
    )
    .unwrap();
    for name in ["radius", "lineWidth", "airGap", "minimumArea"] {
        assert!(
            export
                .record_stream
                .contains(&format!(r#""{name}":0.000000000000001"#)),
            "{name}"
        );
    }
    assert!(
        export
            .record_stream
            .contains(r#""points":[[14.000000000000001,7000]"#)
    );
    let area = export
        .numeric_projections
        .iter()
        .find(|p| p.emitted_unit == "mil^2")
        .unwrap();
    assert_eq!(area.emitted, "0.000000000000001");
    let replay = LcedaProImportReport::from_archive(
        &circuit,
        &board,
        &export.archive,
        LcedaSourceLengthUnit::Inch,
    )
    .unwrap();
    assert_eq!(replay.layout.zones[0].boundary, board.zones[0].boundary);
}

/// Keep the full exact integer even when its binary64 projection would overflow.
#[test]
fn integer_beyond_binary64_is_an_editor_number() {
    let (circuit, mut drawing, _) = fixture();
    drawing.labels[0].position.y = "1e400".parse().unwrap();
    let export = LcedaProExportReport::from_design(
        &circuit,
        Some(&drawing),
        None,
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let digits = format!("1{}", "0".repeat(400));
    assert!(export.record_stream.contains(&format!("\"y\":{digits}}}|")));
    let replay =
        LcedaSchematicImportReport::from_archive(&circuit, &drawing, &export.archive).unwrap();
    assert_eq!(replay.schematic, drawing);
}

/// Check each level of quoting in embedded net and pad IDs. Component
/// and pad references must still select distinct records after escaping.
#[test]
fn editor_keys_preserve_punctuation_and_distinct_pad_names() {
    let (mut circuit, _, mut board) = fixture();
    let net = NetId::new("a\"\\b||x").unwrap();
    circuit.nets.push(Net {
        id: net.clone(),
        is_ground: false,
    });
    let pattern = &mut board.land_patterns[0];
    let pad = PadId::new("a\"\\b").unwrap();
    pattern.pads[0].id = pad.clone();
    pattern.pin_map[0].pad = pad.clone();
    let mut second = pattern.pads[0].clone();
    second.id = PadId::new("a__b").unwrap();
    second.center = point(2, 3);
    pattern.pads.push(second);
    let export = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&board),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let headers = export
        .record_stream
        .lines()
        .map(|line| {
            serde_json::Deserializer::from_str(line)
                .into_iter::<serde_json::Value>()
                .next()
                .unwrap()
                .unwrap()
        })
        .collect::<Vec<_>>();
    let ids = |kind: &str| {
        headers
            .iter()
            .filter(|h| h["type"] == kind)
            .map(|h| h["id"].as_str().unwrap())
            .collect::<Vec<_>>()
    };
    let pads = ids("PAD");
    assert_eq!(pads.len(), 2);
    assert_ne!(pads[0], pads[1]);
    assert_eq!(pads, ["pad__61225c62", "pad__615f5f62"]);
    let binding: Vec<String> = serde_json::from_str(ids("PAD_NET")[0]).unwrap();
    assert_eq!(
        binding,
        ["PAD_NET", ids("COMPONENT")[0], pad.as_str(), pads[0]]
    );
    let nets = ids("NET")
        .into_iter()
        .map(|s| serde_json::from_str::<Vec<String>>(s).unwrap())
        .collect::<Vec<_>>();
    assert!(nets.contains(&vec!["NET".to_owned(), net.as_str().to_owned()]));
}

/// A noneditable nested dimension must not prevent replay of supported
/// edits merely because an ordinary JSON float cannot hold it.
#[test]
fn large_nested_decimal_preserves_the_baseline_and_detects_duplicate_fields() {
    let (circuit, _, mut board) = fixture();
    board.land_patterns[0].pads[0].shape = PadShape::Circle {
        diameter: "1e400".parse().unwrap(),
    };
    let export = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&board),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    let read = |bytes: &[u8]| {
        LcedaProImportReport::from_archive(
            &circuit,
            &board,
            bytes,
            LcedaSourceLengthUnit::Millimeter,
        )
    };
    assert_eq!(
        read(&export.archive).unwrap().layout.land_patterns,
        board.land_patterns
    );
    let duplicate = export
        .record_stream
        .replace(r#""defaultPad":{"#, r#""defaultPad":{"height":1,"#);
    assert!(matches!(
        read(&packed_stream(&duplicate)),
        Err(LcedaImportError::InvalidRecord(_))
    ));
}

/// Refuse an undecided sign or half-unit boundary without publishing
/// an archive and preserve the original Hyperreal reason on both paths.
#[test]
fn uncertain_rounding_returns_its_source_and_allows_retry() {
    let (circuit, mut drawing, _) = fixture();
    let render = |drawing: &SchematicLayout| {
        LcedaProExportReport::from_design(
            &circuit,
            Some(drawing),
            None,
            LcedaProExportOptions::millimeters(),
        )
    };
    for (value, reason) in [
        (symbolic::symbolic_zero(), hyperreal::Problem::UnknownZero),
        (
            symbolic::symbolic_zero() + Real::from_str("1.2345665").unwrap(),
            hyperreal::Problem::Exhausted,
        ),
    ] {
        drawing.labels[0].position.y = value;
        let error = render(&drawing).unwrap_err();
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<hyperreal::Problem>(),
            Some(&reason)
        );
        assert_eq!(
            error,
            LcedaExportError::DecimalProjection {
                field: "schematic.page-1.label.signal-label.y".into(),
                source: reason
            }
        );
    }
    drawing.labels[0].position.y = Real::from_str("1.2345665").unwrap();
    assert!(
        render(&drawing)
            .unwrap()
            .record_stream
            .contains(r#""y":1.234566}"#)
    );
}
