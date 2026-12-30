//! Exercise aggregate PCB images, manufacturing files, versioned manifests
//! and the evidence retained when a production input is missing or invalid.

#![cfg(feature = "geometry")]

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, BoardSide, Circuit, CircuitId, CircuitInstance,
    CircuitInstanceId, ComponentId, CopperFeatureKind, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, DrillHit, DrillShape, FabricationExportOptions, FabricationFileKind,
    FabricationIntegrityIssue, FabricationLengthUnit, FabricationManifest, FabricationPackage,
    FabricationPackageError, LandPattern, LandPatternGraphic, LandPatternGraphicId,
    LandPatternGraphicPrimitive, LandPatternId, LandPatternPad, LayerRole, MaterializationOptions,
    Net, NetId, PadId, PadPinMap, PadShape, PcbDesignRules, PcbLayout, PcbPlacement, PcbStackup,
    PcbVia, PinBinding, PinElectricalKind, PinRef, Plating, ProcessLayerRole,
    ProcessMaterializationOmission, ProductionTextPolicy, Real, StackupLayer, StackupLayerKind,
    TransientPolicy, ViaId, ZoneMaterializationEvidence,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Construct an exact integer point in the fixture’s source length unit.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Decode the embedded lowercase hex pairs for the production text tests.
/// The face supplies an outline for `A` and leaves `B` unavailable.
fn demo_font() -> Vec<u8> {
    /// Compact ttf-parser demo fixture containing one outlined `A` glyph.
    const HEX: &str = "000100000007004000020030636d617000090076000001000000002c676c7966f1cb6698000001340000005c68656164f235ddf80000007c0000003668686561066100ca000000b400000024686d74780474006a000000f8000000086c6f6361002e00140000012c000000066d6178700005000b000000d8000000200001000000010000f59c29445f0f3cf5000203e800000000b492f40000000000dc2fa65c00060000025802bc000000030002000000000000000100000400fe70000002580006ffff0258000100000000000000000000000000000002000100000002000b00020000000000000000000000000000000000000000000002580064021c000600000001000000030000000c00040020000000040004000100000041ffff00000041ffffffc000010000000000000014002e0000000200640000025802bc00030007000033112111252111216401f4fe3401a4fe5c02bcfd4428026c000200060000021d02900002000a00001333030113331323272307adc463fef8da60dd593eef42010b0140fdb50290fd70c8c800";
    HEX.as_bytes()
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&[high, low]| {
            let digit = |byte: u8| match byte {
                b'0'..=b'9' => byte - b'0',
                b'a'..=b'f' => byte - b'a' + 10,
                _ => unreachable!("static lowercase hexadecimal"),
            };
            digit(high) * 16 + digit(low)
        })
        .collect()
}

/// Build a two-layer via, a separate routed slot and synthetic zone evidence.
fn via_board() -> (Circuit, PcbLayout, hypercircuit::PcbMaterializationReport) {
    let signal = NetId::new("SIGNAL").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("fab").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: signal.clone(),
        is_ground: false,
    });
    let front = TraceLayer(0);
    let back = TraceLayer(1);
    let layout = PcbLayout {
        id: BoardId::new("fab").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(20, 0), p(20, 10), p(0, 10)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(front),
                    thickness: Real::from(1),
                    material: None,
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(back),
                    thickness: Real::from(1),
                    material: None,
                },
            ],
        },
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: vec![PcbVia {
            id: ViaId::new("V1").unwrap(),
            net: signal,
            start_layer: front,
            end_layer: back,
            center: p(10, 5),
            land_diameter: Real::from(4),
            drill_diameter: Real::from(2),
            plating: Plating::Plated,
            mask: hypercircuit::ViaMaskIntent {
                front: hypercircuit::ViaMaskDisposition::Open {
                    margin: Real::one(),
                },
                back: hypercircuit::ViaMaskDisposition::Tented,
            },
        }],
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };

    let mut materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    materialized.drills.push(DrillHit {
        source: "mounting-slot".into(),
        center: p(5, 5),
        shape: DrillShape::Slot {
            start: p(4, 5),
            end: p(6, 5),
            width: Real::one(),
        },
        plating: Plating::NonPlated,
    });
    materialized
        .zone_realizations
        .push(ZoneMaterializationEvidence {
            source: "zone:ground".into(),
            priority: 3,
            fill: "hatched".into(),
            connection: "thermal-relief".into(),
            clearance: "1/5".into(),
            cleared_foreign_features: 2,
            treated_same_net_lands: 4,
            thermal_bounding_box_projections: 4,
            applied_keepouts: 1,
            initial_islands: 3,
            retained_islands: 2,
            pruned_unconnected_islands: 1,
            pruned_below_area_islands: 0,
        });
    (circuit, layout, materialized)
}

/// Require aggregated copper before exporting a via with an open front
/// mask, a tented back and a separate nonplated slot. Check file roles,
/// synthetic zone metadata, manifest schema checks and corruption detection.
/// With DRC enabled, reparse the package and challenge the drill count,
/// missing manifest and altered connectivity.
#[test]
fn certified_layer_images_emit_x2_copper_and_plated_excellon_files() {
    let (circuit, layout, materialized) = via_board();
    let feature_only = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions {
                aggregate_layer_images: false,
                ..MaterializationOptions::default()
            },
        )
        .unwrap();
    assert!(!feature_only.layer_images_aggregated);
    assert!(matches!(
        FabricationPackage::from_materialization(&layout, &feature_only),
        Err(FabricationPackageError::LayerImagesNotAggregated)
    ));
    let package = FabricationPackage::from_materialization(&layout, &materialized).unwrap();
    assert_eq!(package.represented_copper_features, 2);
    assert_eq!(package.represented_process_features, 1);
    assert_eq!(package.represented_drills, 2);
    assert_eq!(
        package.files.len(),
        9,
        "{:?}",
        package
            .files
            .iter()
            .map(|file| (&file.name, file.kind))
            .collect::<Vec<_>>()
    );
    assert!(
        package
            .files
            .iter()
            .filter(|file| {
                file.kind == FabricationFileKind::GerberX2
                    && file
                        .bytes
                        .windows(b"TF.FileFunction,Copper".len())
                        .any(|window| window == b"TF.FileFunction,Copper")
            })
            .count()
            == 2
    );
    assert!(package.files.iter().any(|file| {
        file.kind == FabricationFileKind::Excellon && file.bytes.starts_with(b"M48\n")
    }));
    let gerber_job = package
        .files
        .iter()
        .find(|file| file.kind == FabricationFileKind::GerberJob)
        .unwrap();
    let gerber_job: serde_json::Value = serde_json::from_slice(&gerber_job.bytes).unwrap();
    assert_eq!(gerber_job["GeneralSpecs"]["LayerNumber"], 2);
    assert_eq!(gerber_job["GeneralSpecs"]["BoardThickness"], 2.0);
    assert_eq!(
        gerber_job["GeneralSpecs"]["Size"],
        serde_json::json!({"X":20.0, "Y":10.0})
    );
    assert_eq!(
        gerber_job["Header"]["GenerationSoftware"]["Application"],
        "hypercircuit"
    );
    assert!(package.files.iter().any(|file| {
        file.kind == FabricationFileKind::Ipc356
            && std::str::from_utf8(&file.bytes)
                .unwrap()
                .contains("327 /SIGNAL VIA V1 X10.000000Y5.000000 FEATURE=VIA")
    }));
    assert!(package.files.iter().any(|file| {
        file.name.ends_with("NPTH.drl")
            && file
                .bytes
                .windows(b"M15\nG01".len())
                .any(|window| window == b"M15\nG01")
    }));
    assert!(package.files.iter().any(|file| {
        file.name.ends_with("Profile.gbr")
            && file
                .bytes
                .windows(b"TF.FileFunction,Profile,NP".len())
                .any(|window| window == b"TF.FileFunction,Profile,NP")
    }));
    assert!(package.files.iter().any(|file| {
        file.name.ends_with("F_Mask.gbr")
            && file
                .bytes
                .windows(b"TF.FileFunction,Soldermask,Top".len())
                .any(|window| window == b"TF.FileFunction,Soldermask,Top")
    }));
    assert!(!package.production_omissions.iter().any(|omission| {
        matches!(
            omission,
            ProcessMaterializationOmission::ViaMaskIntentUnavailable { .. }
        )
    }));
    assert_eq!(package.manifest.files.len(), 8);
    assert_eq!(
        package.manifest.gerber_layer_format_revision,
        hypercircuit::GERBER_LAYER_FORMAT_REVISION
    );
    assert_eq!(
        package.manifest.gerber_job_format_revision,
        hypercircuit::GERBER_JOB_FORMAT_REVISION
    );
    assert_eq!(
        package.manifest.gerber_job_schema_revision,
        hypercircuit::GERBER_JOB_SCHEMA_REVISION
    );
    assert_eq!(package.manifest.represented_test_points, 1);
    assert_eq!(package.manifest.test_points.len(), 1);
    assert!(
        package
            .manifest
            .files
            .iter()
            .all(|file| file.sha256.len() == 64)
    );
    assert!(package.verify_integrity().is_empty());
    assert!(package.files.iter().any(|file| {
        file.kind == FabricationFileKind::Manifest
            && file
                .bytes
                .starts_with(b"{\n  \"schema\": \"hypercircuit.fabrication-manifest\"")
    }));
    let manifest_file = package
        .files
        .iter()
        .find(|file| file.kind == FabricationFileKind::Manifest)
        .unwrap();
    let decoded = FabricationManifest::from_json(&manifest_file.bytes).unwrap();
    assert_eq!(decoded, package.manifest);
    assert_eq!(decoded.zone_realizations, materialized.zone_realizations);
    assert!(decoded.verify_files(&package.files).is_empty());
    let mut legacy_value = serde_json::to_value(&decoded).unwrap();
    let legacy = legacy_value.as_object_mut().unwrap();
    legacy.insert("version".into(), serde_json::json!(7));
    legacy.remove("represented_test_points");
    legacy.remove("test_points");
    legacy.remove("connectivity_omissions");
    assert!(
        matches!(FabricationManifest::from_json(&serde_json::to_vec(&legacy_value).unwrap()),
        Err(hypercircuit::FabricationManifestError::Json(message)) if message.contains("represented_test_points"))
    );

    #[cfg(feature = "drc")]
    {
        let audit = package.audit_cam_round_trip();
        assert!(
            audit.is_release_clean(),
            "CAM re-import issues: {:?}",
            audit.issues
        );
        assert_eq!(audit.manifest.as_ref(), Some(&package.manifest));
        assert_eq!(audit.gerbers.len(), 4);
        assert!(
            audit
                .gerbers
                .iter()
                .all(|evidence| evidence.geometry_nonempty
                    && !evidence.file_function.is_empty()
                    && evidence.coordinate_operations > 0
                    && evidence.aperture_definitions > 0)
        );
        assert_eq!(
            audit
                .excellons
                .iter()
                .map(|evidence| evidence.round_hits)
                .sum::<usize>(),
            1
        );
        assert_eq!(audit.ipc356.as_ref().unwrap().points, 1);
        assert_eq!(audit.ipc356.as_ref().unwrap().named_net_records, 1);
        assert_eq!(
            audit
                .excellons
                .iter()
                .map(|evidence| evidence.routed_slots)
                .sum::<usize>(),
            1
        );
        assert!(
            audit
                .excellons
                .iter()
                .any(|evidence| evidence.plated && evidence.round_hits == 1)
        );
        assert!(
            audit
                .excellons
                .iter()
                .any(|evidence| !evidence.plated && evidence.routed_slots == 1)
        );

        let mut files_with_wrong_drill_total = package.files.clone();
        let manifest_file = files_with_wrong_drill_total
            .iter_mut()
            .find(|file| file.kind == FabricationFileKind::Manifest)
            .unwrap();
        let mut altered_manifest = FabricationManifest::from_json(&manifest_file.bytes).unwrap();
        altered_manifest.represented_drills += 1;
        manifest_file.bytes = serde_json::to_vec_pretty(&altered_manifest).unwrap();
        manifest_file.bytes.push(b'\n');
        let altered_audit =
            hypercircuit::FabricationCamRoundTripReport::from_files(&files_with_wrong_drill_total);
        assert!(altered_audit.issues.iter().any(|issue| matches!(
            issue,
            hypercircuit::FabricationCamRoundTripIssue::DrillCount {
                expected: 3,
                parsed: 2
            }
        )));

        let files_without_manifest = package
            .files
            .iter()
            .filter(|file| file.kind != FabricationFileKind::Manifest)
            .cloned()
            .collect::<Vec<_>>();
        let missing_manifest_audit =
            hypercircuit::FabricationCamRoundTripReport::from_files(&files_without_manifest);
        assert_eq!(
            missing_manifest_audit.issues,
            vec![hypercircuit::FabricationCamRoundTripIssue::Integrity(
                FabricationIntegrityIssue::MissingManifest
            )]
        );

        let mut damaged_connectivity = package.files.clone();
        damaged_connectivity
            .iter_mut()
            .find(|file| file.kind == FabricationFileKind::Ipc356)
            .unwrap()
            .bytes = b"327 /OTHER VIA V1 X10.000000Y5.000000 FEATURE=VIA\n".to_vec();
        let connectivity_audit =
            hypercircuit::FabricationCamRoundTripReport::from_files(&damaged_connectivity);
        assert!(connectivity_audit.issues.iter().any(|issue| matches!(
            issue,
            hypercircuit::FabricationCamRoundTripIssue::Ipc356 { .. }
        )));
    }

    let mut damaged = package.clone();
    damaged
        .files
        .iter_mut()
        .find(|file| file.kind == FabricationFileKind::Excellon)
        .unwrap()
        .bytes
        .push(b'!');
    assert!(damaged.verify_integrity().iter().any(|issue| matches!(
        issue,
        FabricationIntegrityIssue::DigestMismatch(_)
            | FabricationIntegrityIssue::ByteLengthMismatch(_)
    )));
}

/// Place a front-local pad and artwork on the rear and export inch input
/// in millimeters. Distinguish omitted text from an invalid font or missing
/// glyph, then retry with a valid face under both predicate policies.
#[test]
fn pad_and_artwork_intent_emit_unit_aware_mask_paste_and_legend_images() {
    let signal = NetId::new("SIGNAL").unwrap();
    let model = DeviceModelId::new("resistor").unwrap();
    let instance = CircuitInstanceId::new("R1").unwrap();
    let pin = PinRef::new("1").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("process").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: signal.clone(),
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
            net: signal,
        }],
        parameters: Vec::new(),
    });
    let front = TraceLayer(0);
    let back = TraceLayer(1);
    let pattern = LandPatternId::new("R_0603").unwrap();
    let layout = PcbLayout {
        id: BoardId::new("process").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(1, 0), p(1, 1), p(0, 1)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(front),
                    thickness: Real::one(),
                    material: None,
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(back),
                    thickness: Real::one(),
                    material: None,
                },
            ],
        },
        land_patterns: vec![LandPattern {
            id: pattern.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: Point2::new(Real::zero(), Real::zero()),
                rotation_degrees: Real::zero(),
                copper_layers: vec![front],
                shape: PadShape::Rectangle {
                    width: Real::one(),
                    height: Real::one(),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: Some(
                    (Real::one() / Real::from(10)).expect("nonzero denominator"),
                ),
                paste_margin: Some((-Real::one() / Real::from(10)).expect("nonzero denominator")),
            }],
            pin_map: vec![PadPinMap {
                pin,
                pad: PadId::new("1").unwrap(),
            }],
            graphics: vec![
                LandPatternGraphic {
                    id: LandPatternGraphicId::new("pin-one-mark").unwrap(),
                    layer: LayerRole::FrontSilkscreen,
                    stroke_width: None,
                    primitive: LandPatternGraphicPrimitive::Polygon {
                        vertices: vec![p(-1, -1), p(1, -1), p(0, 1)],
                        filled: true,
                    },
                },
                LandPatternGraphic {
                    id: LandPatternGraphicId::new("reference-text").unwrap(),
                    layer: LayerRole::FrontSilkscreen,
                    stroke_width: None,
                    primitive: LandPatternGraphicPrimitive::Text {
                        text: "A".into(),
                        position: p(-3, 0),
                        height: Real::from(2),
                        rotation_degrees: Real::zero(),
                    },
                },
                LandPatternGraphic {
                    id: LandPatternGraphicId::new("copper-heat-spreader").unwrap(),
                    layer: LayerRole::Copper(front),
                    stroke_width: None,
                    primitive: LandPatternGraphicPrimitive::Polygon {
                        vertices: vec![p(-1, 0), p(1, 0), p(1, 1), p(-1, 1)],
                        filled: true,
                    },
                },
            ],
            body: None,
            models: Vec::new(),
        }],
        placements: vec![PcbPlacement {
            instance,
            land_pattern: pattern,
            position: Point2::new(
                (Real::one() / Real::from(2)).expect("nonzero denominator"),
                (Real::one() / Real::from(2)).expect("nonzero denominator"),
            ),
            rotation_degrees: Real::zero(),
            side: BoardSide::Back,
        }],
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };

    let unresolved_text = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    assert!(
        unresolved_text
            .process_omissions
            .iter()
            .any(|omission| matches!(
                omission,
                ProcessMaterializationOmission::TextArtwork { source }
                    if source.ends_with(":reference-text")
            ))
    );

    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions {
                production_text: Some(ProductionTextPolicy {
                    font_name: "ttf-parser-demo".into(),
                    font_data: demo_font(),
                }),
                ..MaterializationOptions::default()
            },
        )
        .unwrap();
    assert!(
        materialized
            .copper_features
            .iter()
            .any(|feature| feature.kind == CopperFeatureKind::Artwork && feature.net.is_none())
    );
    assert_eq!(materialized.copper_features.len(), 2);
    assert!(
        materialized
            .copper_features
            .iter()
            .all(|feature| feature.layer == back)
    );
    assert_eq!(materialized.process_features.len(), 4);
    assert!(materialized.process_layers.iter().any(|image| {
        image.role == ProcessLayerRole::BackSolderMask && image.source_feature_count == 1
    }));
    assert!(materialized.process_layers.iter().any(|image| {
        image.role == ProcessLayerRole::BackPaste && image.source_feature_count == 1
    }));
    assert!(materialized.process_layers.iter().any(|image| {
        image.role == ProcessLayerRole::BackSilkscreen && image.source_feature_count == 2
    }));
    let mut stale = layout.clone();
    stale.land_patterns[0].pin_map[0].pad = PadId::new("removed").unwrap();
    assert!(matches!(
        FabricationPackage::from_materialization(&stale, &materialized),
        Err(FabricationPackageError::Gerber(detail)) if detail.contains("missing pad removed")
    ));
    let text_evidence = materialized.production_text.as_ref().unwrap();
    assert_eq!(text_evidence.font_name, "ttf-parser-demo");
    assert_eq!(text_evidence.sha256.len(), 64);
    assert!(!materialized.process_omissions.iter().any(|omission| {
        matches!(
            omission,
            ProcessMaterializationOmission::TextArtwork { .. }
                | ProcessMaterializationOmission::TextFontRejected { .. }
        )
    }));
    assert!(
        materialized
            .process_omissions
            .contains(&ProcessMaterializationOmission::SilkscreenNotClippedToMask)
    );

    let package = FabricationPackage::from_materialization_with_options(
        &layout,
        &materialized,
        FabricationExportOptions {
            source_length_unit: FabricationLengthUnit::Inch,
            ..FabricationExportOptions::default()
        },
    )
    .unwrap();
    let job = package
        .files
        .iter()
        .find(|file| file.kind == FabricationFileKind::GerberJob)
        .unwrap();
    let value: serde_json::Value = serde_json::from_slice(&job.bytes).unwrap();
    assert_eq!(
        value["GeneralSpecs"]["Size"],
        serde_json::json!({"X":25.4, "Y":25.4})
    );
    assert_eq!(value["GeneralSpecs"]["BoardThickness"], 50.8);
    assert_eq!(value["MaterialStackup"][0]["Thickness"], 25.4);
    assert_eq!(package.represented_process_features, 4);
    assert!(package.files.iter().any(|file| {
        file.kind == FabricationFileKind::GerberX3
            && std::str::from_utf8(&file.bytes)
                .unwrap()
                .contains("TF.FileFunction,Component,L2,Bot")
            && std::str::from_utf8(&file.bytes)
                .unwrap()
                .contains("TO.P,R1,1")
    }));
    assert_eq!(
        package.manifest.production_text,
        materialized.production_text
    );
    for function in ["Soldermask,Bot", "Paste,Bot", "Legend,Bot"] {
        assert!(package.files.iter().any(|file| {
            file.kind == FabricationFileKind::GerberX2
                && file
                    .bytes
                    .windows(function.len())
                    .any(|window| window == function.as_bytes())
        }));
    }
    let profile = package
        .files
        .iter()
        .find(|file| file.name.ends_with("Profile.gbr"))
        .unwrap();
    assert!(
        profile
            .bytes
            .windows(b"X0025400000Y0000000000D01*".len())
            .any(|window| window == b"X0025400000Y0000000000D01*")
    );
    assert_eq!(
        package.manifest.source_length_unit,
        FabricationLengthUnit::Inch
    );
    assert_eq!(
        package.manifest.output_length_unit,
        FabricationLengthUnit::Millimeter
    );
    assert_eq!(package.manifest.represented_process_features, 4);
    assert_eq!(package.production_omissions.len(), 1);
    assert!(package.verify_integrity().is_empty());

    // A selected but invalid font is a typed failure, so there is no partial
    // successful materialization available for the fabrication exporter.
    use csgrs::errors::ValidationError;
    use std::error::Error;
    for context in [
        hypercircuit::MaterializationContext::STRICT,
        hypercircuit::MaterializationContext::APPROXIMATE_512,
        hypercircuit::MaterializationContext::STRICT,
    ] {
        let error = layout
            .materialize(
                &circuit,
                &context,
                MaterializationOptions {
                    production_text: Some(ProductionTextPolicy {
                        font_name: "invalid-font".into(),
                        font_data: b"not a font".to_vec(),
                    }),
                    ..MaterializationOptions::default()
                },
            )
            .unwrap_err();
        assert!(matches!(
            &error,
            hypercircuit::GeometryMaterializationError::Construction(ValidationError::FontFace(_))
        ));
        assert!(matches!(
            error.source().unwrap().downcast_ref::<ValidationError>(),
            Some(ValidationError::FontFace(_))
        ));

        let mut missing_glyph = layout.clone();
        let mut changed_text = 0;
        for graphic in &mut missing_glyph.land_patterns[0].graphics {
            if let LandPatternGraphicPrimitive::Text { text, .. } = &mut graphic.primitive {
                // The valid A prefix must not escape as complete AB artwork.
                *text = "AB".to_owned();
                changed_text += 1;
            }
        }
        assert_eq!(changed_text, 1);
        let error = missing_glyph
            .materialize(
                &circuit,
                &context,
                MaterializationOptions {
                    production_text: Some(ProductionTextPolicy {
                        font_name: "ttf-parser-demo".into(),
                        font_data: demo_font(),
                    }),
                    ..MaterializationOptions::default()
                },
            )
            .unwrap_err();
        assert!(matches!(
            &error,
            hypercircuit::GeometryMaterializationError::Construction(
                ValidationError::MissingFontGlyph { character: 'B' }
            )
        ));
        assert!(matches!(
            error.source().unwrap().downcast_ref::<ValidationError>(),
            Some(ValidationError::MissingFontGlyph { character: 'B' })
        ));

        let valid = layout
            .materialize(
                &circuit,
                &context,
                MaterializationOptions {
                    production_text: Some(ProductionTextPolicy {
                        font_name: "ttf-parser-demo".into(),
                        font_data: demo_font(),
                    }),
                    ..MaterializationOptions::default()
                },
            )
            .unwrap();
        assert_eq!(valid.predicate_policy, context.predicate_policy());
        assert_eq!(
            valid.predicate_certainty,
            csgrs::GeometryCertainty::Certified
        );
        assert_eq!(
            valid.process_features.len(),
            materialized.process_features.len()
        );
        assert_eq!(valid.production_text, materialized.production_text);
        assert!(!valid.process_omissions.iter().any(|omission| matches!(
            omission,
            ProcessMaterializationOmission::TextArtwork { .. }
                | ProcessMaterializationOmission::TextFontRejected { .. }
        )));
    }
}

/// Produce an intact reference inventory with one connected via.
fn via_package() -> FabricationPackage {
    let (_, layout, report) = via_board();
    FabricationPackage::from_materialization(&layout, &report).unwrap()
}

/// The version applies to every claim, including the Gerber format revisions.
/// Changing the tag cannot upgrade earlier manufacturing evidence.
#[test]
fn fabrication_rejects_unsupported_manifest_versions() {
    let mut value = serde_json::to_value(via_package().manifest).unwrap();
    for version in (0..hypercircuit::FABRICATION_MANIFEST_VERSION)
        .chain([hypercircuit::FABRICATION_MANIFEST_VERSION + 1, u32::MAX])
    {
        value["version"] = version.into();
        assert_eq!(
            FabricationManifest::from_json(&serde_json::to_vec(&value).unwrap()).unwrap_err(),
            hypercircuit::FabricationManifestError::UnsupportedVersion(version)
        );
    }
}

/// Missing connectivity, test-point or format evidence cannot default to an
/// empty record even when the current payload contains no affected features.
#[test]
fn fabrication_requires_explicit_manifest_evidence() {
    let manifest = via_package().manifest;
    for field in [
        "gerber_layer_format_revision",
        "gerber_job_format_revision",
        "gerber_job_schema_revision",
        "represented_test_points",
        "test_points",
        "connectivity_omissions",
    ] {
        let mut value = serde_json::to_value(&manifest).unwrap();
        value.as_object_mut().unwrap().remove(field).unwrap();
        assert!(
            matches!(FabricationManifest::from_json(&serde_json::to_vec(&value).unwrap()),
            Err(hypercircuit::FabricationManifestError::Json(message)) if message.contains(field))
        );
    }
}

/// A second copy must not be hidden by the first matching digest.
#[test]
fn duplicate_payload_is_ambiguous() {
    let mut package = via_package();
    let mut extra = package.files[0].clone();
    extra.bytes.clear();
    package.files.push(extra);
    assert!(
        package
            .verify_integrity()
            .contains(&FabricationIntegrityIssue::DuplicateFile(
                package.files[0].name.clone()
            ))
    );
    #[cfg(feature = "drc")]
    assert!(!package.audit_cam_round_trip().is_release_clean());
}

/// A repeated manifest row cannot account for the same payload twice.
#[test]
fn repeated_inventory_entry_is_ambiguous() {
    let mut package = via_package();
    package
        .manifest
        .files
        .push(package.manifest.files[0].clone());
    assert_eq!(
        package.manifest.verify_files(&package.files),
        [FabricationIntegrityIssue::DuplicateEntry(
            package.manifest.files[0].name.clone()
        )]
    );
}

/// Even a byte-identical manifest at another path breaks single-manifest replay.
#[test]
fn package_requires_one_manifest() {
    let mut package = via_package();
    let mut extra = package
        .files
        .iter()
        .find(|f| f.kind == FabricationFileKind::Manifest)
        .unwrap()
        .clone();
    extra.name = "other.json".into();
    package.files.push(extra);
    assert_eq!(
        package.verify_integrity(),
        [FabricationIntegrityIssue::DuplicateManifest]
    );
}

/// The package's convenience totals must agree with the canonical bytes.
#[test]
fn package_totals_follow_manifest() {
    let mut package = via_package();
    package.represented_drills += 1;
    assert_eq!(
        package.verify_integrity(),
        [FabricationIntegrityIssue::PackageSummaryMismatch]
    );
}

/// Exercise both separator folding and the reserved board profile path.
#[test]
fn conductor_names_cannot_overwrite_other_files() {
    let (_, mut layout, report) = via_board();
    for name in ["F_Cu", "Profile", "F_Mask"] {
        layout.stackup.layers[1].name = name.into();
        assert!(
            matches!(FabricationPackage::from_materialization(&layout, &report),
                Err(FabricationPackageError::DuplicateFile(path)) if path == format!("fab-{name}.gbr")),
            "{name}"
        );
    }
}

/// Supply an explicit table allocation failure, including in inconsistent
/// reports that still contain a profile. No consumer may publish it.
fn refused_image() -> hypercircuit::LayerImageError {
    hypercircuit::LayerImageError::Composition(Box::new(
        hypercurve::CurveError::StorageUnavailable.into(),
    ))
}

/// Removing an image must invalidate its source count even when aggregation was requested.
#[test]
fn every_source_needs_its_layer_image() {
    let (_, layout, report) = via_board();
    for change in 0..6 {
        let mut broken = report.clone();
        match change {
            0 => broken.copper_layers.clear(),
            1 => broken.process_layers.clear(),
            2 => broken.copper_layers.push(report.copper_layers[0].clone()),
            3 => broken.process_layers[0].source_feature_count += 1,
            4 => broken.copper_layers[0].blocker = Some(refused_image()),
            _ => broken.process_layers[0].blocker = Some(refused_image()),
        }
        let error = FabricationPackage::from_materialization(&layout, &broken).unwrap_err();
        match change {
            4 => assert!(matches!(
                error,
                FabricationPackageError::BlockedCopperLayer { layer: 0, blocker }
                    if blocker == refused_image()
            )),
            5 => assert!(matches!(
                error,
                FabricationPackageError::BlockedProcessLayer {
                    role: ProcessLayerRole::FrontSolderMask, blocker
                } if blocker == refused_image()
            )),
            _ => assert!(
                matches!(error, FabricationPackageError::LayerInventory(_)),
                "{change}"
            ),
        }
    }
}

/// A rounded magnitude of ten thousand needs an eleventh digit.
#[test]
fn drill_coordinates_fit_declared_four_six_format() {
    let (_, layout, mut report) = via_board();
    report.drills[0].center.x = "-9999.999999".parse().unwrap();
    let package = FabricationPackage::from_materialization(&layout, &report).unwrap();
    assert!(package.files.iter().any(|f| {
        f.kind == FabricationFileKind::Excellon
            && std::str::from_utf8(&f.bytes)
                .unwrap()
                .contains("X-9999999999Y0005000000")
    }));
    for x in ["9999.9999995", "-10000"] {
        report.drills[0].center.x = x.parse().unwrap();
        assert!(
            matches!(
                FabricationPackage::from_materialization(&layout, &report),
                Err(FabricationPackageError::InvalidDimension(_))
            ),
            "{x}"
        );
    }
}

/// A positive diameter below half a grid step cannot produce a usable tool.
#[test]
fn drill_tool_must_survive_projection() {
    let (_, layout, mut report) = via_board();
    report.drills[0].shape = DrillShape::Round {
        diameter: "0.0000004".parse().unwrap(),
    };
    assert!(matches!(
        FabricationPackage::from_materialization(&layout, &report),
        Err(FabricationPackageError::InvalidDimension(_))
    ));
}

/// Check exact decimal ties on the shared drill and electrical-test grid.
#[test]
fn projected_via_uses_one_rounding_rule() {
    let (_, layout, mut report) = via_board();
    let point = Point2::new("1.0000005".parse().unwrap(), "-1.0000015".parse().unwrap());
    report.drills[0].center = point.clone();
    for feature in &mut report.copper_features {
        feature.anchor = point.clone();
    }
    let package = FabricationPackage::from_materialization(&layout, &report).unwrap();
    let drill = package
        .files
        .iter()
        .find(|f| f.name.ends_with("-PTH.drl"))
        .unwrap();
    assert!(
        std::str::from_utf8(&drill.bytes)
            .unwrap()
            .contains("X0001000000Y-0001000002\n")
    );
    let point = &package.manifest.test_points[0];
    assert_eq!((&*point.x_mm, &*point.y_mm), ("1.000000", "-1.000002"));
}

/// Refresh only the packaged bytes, even for a deliberately unsupported header.
fn rewrite_manifest(package: &mut FabricationPackage) {
    let manifest = package
        .files
        .iter_mut()
        .find(|f| f.kind == FabricationFileKind::Manifest)
        .unwrap();
    manifest.bytes = serde_json::to_vec_pretty(&package.manifest).unwrap();
    manifest.bytes.push(b'\n');
}

/// Restore the canonical envelope after a deliberate semantic edit.
#[cfg(feature = "drc")]
fn repack(package: &mut FabricationPackage) {
    rewrite_manifest(package);
    assert!(package.verify_integrity().is_empty());
}

/// Make a deliberate payload change pass the byte and digest checks.
/// The caller must still repack the updated manifest before CAM replay.
#[cfg(feature = "drc")]
fn refresh_payload(file: &hypercircuit::FabricationFile, manifest: &mut FabricationManifest) {
    use sha2::{Digest, Sha256};
    let entry = manifest
        .files
        .iter_mut()
        .find(|row| row.name == file.name)
        .unwrap();
    entry.byte_len = file.bytes.len() as u64;
    entry.sha256 = format!("{:x}", Sha256::digest(&file.bytes));
}

/// A supported manifest and a parsed metadata row do not prove geometry
/// admission. Retain the failing file and physical line after resealing.
#[cfg(feature = "drc")]
#[test]
fn replay_rejects_unusable_gerber_templates_after_repacking() {
    use hypercircuit::FabricationCamRoundTripIssue::GerberGeometry;

    let original = via_package();
    let clean = original.audit_cam_round_trip();
    assert!(clean.is_release_clean());
    let tiny = format!("%ADD999C,0.{}1*%", "0".repeat(324));
    for (record, reason) in [
        ("%ADD999MISSING*%", "aperture macro used before definition"),
        (&tiny, "nonzero aperture parameter rounds to zero"),
        ("%ADD2147483648C,1*%", "invalid aperture number"),
    ] {
        let mut package = original.clone();
        let layer = package
            .files
            .iter_mut()
            .find(|file| file.kind == FabricationFileKind::GerberX2)
            .unwrap();
        let name = layer.name.clone();
        let before = clean.gerbers.iter().find(|row| row.file == name).unwrap();
        let source = std::str::from_utf8(&layer.bytes).unwrap();
        let (prefix, end) = source.rsplit_once("M02*").unwrap();
        let line = prefix.bytes().filter(|&b| b == b'\n').count() + 1;
        layer.bytes = format!("{prefix}{record}\nM02*{end}").into_bytes();
        refresh_payload(layer, &mut package.manifest);
        repack(&mut package);

        let audit = package.audit_cam_round_trip();
        let after = audit.gerbers.iter().find(|row| row.file == name).unwrap();
        assert_eq!(after.aperture_definitions, before.aperture_definitions + 1);
        assert_eq!(after.coordinate_operations, before.coordinate_operations);
        assert!(!after.geometry_nonempty, "{record}");
        assert!(!audit.is_release_clean());
        assert!(
            matches!(audit.issues.as_slice(), [GerberGeometry {file,detail}]
            if file == &name && detail.contains(&format!("line {line}: {reason}"))),
            "{record} {:?}",
            audit.issues
        );
    }
}

/// The scalar count cannot replace the missing per-point identities.
#[cfg(feature = "drc")]
#[test]
fn replay_requires_the_test_point_table() {
    let mut package = via_package();
    package.manifest.test_points.clear();
    repack(&mut package);
    let audit = package.audit_cam_round_trip();
    assert!(!audit.is_release_clean());
    assert!(audit.issues.contains(
        &hypercircuit::FabricationCamRoundTripIssue::TestPointInventory {
            declared: package.manifest.represented_test_points,
            rows: 0,
            netlists: 1
        }
    ));
}

/// Removing all files and clearing counts cannot turn a manifest into a board.
#[cfg(feature = "drc")]
#[test]
fn replay_requires_a_profile_and_job() {
    let mut package = via_package();
    package
        .files
        .retain(|f| f.kind == FabricationFileKind::Manifest);
    package.manifest.files.clear();
    package.manifest.test_points.clear();
    package.manifest.represented_test_points = 0;
    package.manifest.represented_drills = 0;
    package.represented_drills = 0;
    package.manifest.represented_copper_features = 0;
    package.represented_copper_features = 0;
    package.manifest.represented_process_features = 0;
    package.represented_process_features = 0;
    repack(&mut package);
    let audit = package.audit_cam_round_trip();
    assert!(!audit.is_release_clean());
    assert!(audit.issues.contains(
        &hypercircuit::FabricationCamRoundTripIssue::ProfileInventory {
            jobs: 0,
            profiles: 0
        }
    ));
}

/// A valid digest cannot repair repeated paths, incorrect file metadata,
/// malformed dimensions or an inconsistent material stack.
#[cfg(feature = "drc")]
#[test]
fn job_rows_must_match_each_file_once() {
    for change in 0..17 {
        let mut package = via_package();
        let job = package
            .files
            .iter_mut()
            .find(|f| f.kind == FabricationFileKind::GerberJob)
            .unwrap();
        let mut value: serde_json::Value = serde_json::from_slice(&job.bytes).unwrap();
        let rows = value["FilesAttributes"].as_array_mut().unwrap();
        match change {
            0 => rows.push(rows[0].clone()),
            1 => rows.push(serde_json::json!({})),
            2 => rows[0]["FileFormat"] = "Excellon".into(),
            3 => rows[0]["FileFunction"] = "Profile,NP".into(),
            4 => rows[0]["FilePolarity"] = "Negative".into(),
            5 => value["GeneralSpecs"]["ProjectId"]["Name"] = "another-board".into(),
            6 => value["GeneralSpecs"]["BoardThickness"] = 0.into(),
            7 => value["GeneralSpecs"]["Size"]["X"] = (-1).into(),
            8 => value["GeneralSpecs"]["Size"]["Y"] = "ten".into(),
            9 => value["MaterialStackup"][1]["Thickness"] = 0.into(),
            10 => {
                value["MaterialStackup"][0]
                    .as_object_mut()
                    .unwrap()
                    .remove("Thickness")
                    .unwrap();
            }
            11 => value["GeneralSpecs"]["LayerNumber"] = 3.into(),
            12 => value["GeneralSpecs"]["BoardThickness"] = 4.into(),
            13 => value["MaterialStackup"] = serde_json::Value::Null,
            14 => value["GeneralSpecs"]["Size"] = serde_json::Value::Null,
            15 => value["GeneralSpecs"]["Size"] = serde_json::json!([20, 10]),
            _ => value["MaterialStackup"][0] = serde_json::json!(["Copper", 1, null]),
        }
        job.bytes = serde_json::to_vec(&value).unwrap();
        refresh_payload(job, &mut package.manifest);
        repack(&mut package);
        assert!(
            package
                .audit_cam_round_trip()
                .issues
                .iter()
                .any(|issue| matches!(
                    issue,
                    hypercircuit::FabricationCamRoundTripIssue::GerberJob { .. }
                )),
            "{change}"
        );
    }
}

/// Distinct slot endpoints can round to the same coordinate pair.
#[test]
fn routed_slot_needs_nonzero_projected_length() {
    let (_, layout, mut report) = via_board();
    let DrillShape::Slot { start, end, .. } = &mut report.drills[1].shape else {
        panic!("expected slot")
    };
    end.x = start.x.clone() + "0.0000003".parse::<Real>().unwrap();
    assert!(matches!(
        FabricationPackage::from_materialization(&layout, &report),
        Err(FabricationPackageError::InvalidDimension(detail)) if detail.contains("collapsed slot")
    ));
}

/// The CAM unit is fixed even for designs authored in inches.
#[cfg(feature = "drc")]
#[test]
fn replay_rejects_conflicting_output_units() {
    let mut package = via_package();
    package.manifest.output_length_unit = FabricationLengthUnit::Inch;
    repack(&mut package);
    assert!(
        package
            .audit_cam_round_trip()
            .issues
            .iter()
            .any(|issue| matches!(
                issue,
                hypercircuit::FabricationCamRoundTripIssue::OutputUnit(FabricationLengthUnit::Inch)
            ))
    );
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Preserve an undecided coordinate as a scalar error and allow an exact retry.
#[test]
fn drill_projection_retains_the_scalar_cause() {
    use std::error::Error as _;

    let (_, layout, mut report) = via_board();
    let original = report.drills[0].center.x.clone();
    report.drills[0].center.x = symbolic::symbolic_zero();
    let error = FabricationPackage::from_materialization(&layout, &report).unwrap_err();
    assert!(matches!(
        &error,
        FabricationPackageError::Projection { field, .. } if field == &report.drills[0].source
    ));
    assert!(matches!(
        error.source().unwrap().downcast_ref::<hyperreal::Problem>(),
        Some(hyperreal::Problem::UnknownZero)
    ));
    report.drills[0].center.x = original;
    let retry = FabricationPackage::from_materialization(&layout, &report).unwrap();
    assert!(retry.verify_integrity().is_empty());
}

/// Add an asymmetric core and a front mask to the via fixture for stack-order checks.
fn review_stack() -> (PcbLayout, hypercircuit::PcbMaterializationReport) {
    let (_, mut layout, mut report) = via_board();
    layout.stackup.layers.insert(
        1,
        StackupLayer {
            name: "Core".into(),
            kind: StackupLayerKind::Dielectric,
            thickness: Real::from(3),
            material: None,
        },
    );
    layout.stackup.layers.insert(
        0,
        StackupLayer {
            name: "F.Mask".into(),
            kind: StackupLayerKind::SolderMask,
            thickness: Real::one(),
            material: None,
        },
    );
    report.drills.clear();
    (layout, report)
}

/// The front face meets the component plane at total thickness. The back face starts at zero.
#[test]
fn layer_elevations_follow_the_mounting_faces() {
    let (layout, report) = review_stack();
    let assembly = report.stackup_3d(&layout);
    assert_eq!(assembly.total_thickness, Real::from(6));
    assert_eq!(assembly.layers.len(), 4, "{:?}", assembly.omissions);
    for (layer, (name, z)) in
        assembly
            .layers
            .iter()
            .zip([("F.Mask", 5), ("F.Cu", 4), ("Core", 1), ("B.Cu", 0)])
    {
        assert_eq!(layer.metadata.name, name);
        let lower = Real::from(z);
        let upper = Real::from(z + if name == "Core" { 3 } else { 1 });
        assert_eq!(layer.metadata.z_start, lower);
        let positions = &layer.solid.geometry().positions;
        assert!(
            positions
                .iter()
                .all(|point| point.z == lower || point.z == upper)
        );
        assert!(positions.iter().any(|point| point.z == lower));
        assert!(positions.iter().any(|point| point.z == upper));
    }
}

/// A populated but unavailable aggregate must survive as an omission in the scene.
#[test]
fn missing_images_do_not_imply_bare_copper_or_unbroken_mask() {
    use hypercircuit::Pcb3dAssemblyOmission as Omission;
    let (layout, report) = review_stack();
    for change in 0..6 {
        let mut changed = report.clone();
        match change {
            0 | 1 => {
                changed.layer_images_aggregated = change == 1;
                changed.copper_layers.clear();
                changed.process_layers.clear();
            }
            2 => {
                changed.copper_layers[0].source_feature_count += 1;
                changed.process_layers[0].source_feature_count += 1;
            }
            3 => {
                changed.copper_layers.push(report.copper_layers[0].clone());
                changed
                    .process_layers
                    .push(report.process_layers[0].clone());
            }
            4 => {
                changed.copper_layers[0].copper = None;
                changed.process_layers[0].image = None;
            }
            _ => {
                changed.copper_layers[0].blocker = Some(refused_image());
                changed.process_layers[0].blocker = Some(refused_image());
            }
        }
        changed.predicate_certainty = csgrs::GeometryCertainty::Approximate512Consumed;
        changed.predicate_policy = hyperlimit::PredicatePolicy::APPROXIMATE_512;
        let assembly = changed.stackup_3d(&layout);
        assert!(
            assembly
                .omissions
                .iter()
                .any(|item| matches!(item, Omission::BlockedCopperLayer { layer: 0, .. })),
            "{change}"
        );
        assert!(
            assembly.omissions.iter().any(
                |item| matches!(item, Omission::SolderMaskImageBlocked { layer, .. } if layer == "F.Mask")
            ),
            "{change}"
        );
        assert!(
            !assembly
                .layers
                .iter()
                .any(|layer| matches!(layer.metadata.name.as_str(), "F.Mask" | "F.Cu"))
        );
        assert_eq!(assembly.total_thickness, Real::from(6));
        let scene = assembly.to_gltf("partial").unwrap();
        assert_eq!(scene.assembly_omissions, assembly.omissions);
        assert_eq!(scene.predicate_policy, changed.predicate_policy);
        assert_eq!(scene.predicate_certainty, changed.predicate_certainty);
    }
}

/// A stale layout may refer to a pattern absent from the current library.
#[test]
fn review_reports_a_missing_pattern_without_panicking() {
    let (mut layout, report) = review_stack();
    layout.placements.push(PcbPlacement {
        instance: CircuitInstanceId::new("R1").unwrap(),
        land_pattern: LandPatternId::new("missing").unwrap(),
        position: p(1, 1),
        rotation_degrees: Real::zero(),
        side: BoardSide::Front,
    });
    let assembly = report.stackup_3d(&layout);
    assert!(assembly.omissions.iter().any(|issue| matches!(
        issue,
        hypercircuit::Pcb3dAssemblyOmission::MissingLandPattern { instance, land_pattern }
            if instance.as_str() == "R1" && land_pattern.as_str() == "missing"
    )));
    assert!(assembly.component_bodies.is_empty());
}

/// A rectangular pour is clipped by the board before spokes are restored.
/// The east spoke must leave no copper inside a cutout through its interior.
#[test]
fn thermal_restore_respects_board_cutouts() {
    for (top, zone_top) in [(10, 9), (14, 13)] {
        let (circuit, mut layout, _) = via_board();
        layout.outline.exterior = vec![p(0, 0), p(20, 0), p(20, top), p(0, top)]
            .try_into()
            .unwrap();
        layout.outline.cutouts.push(
            vec![p(11, 4), p(13, 4), p(13, 6), p(11, 6)]
                .try_into()
                .unwrap(),
        );
        layout.zones.push(hypercircuit::CopperZone {
            id: hypercircuit::ZoneId::new("pour").unwrap(),
            net: layout.vias[0].net.clone(),
            layer: TraceLayer(0),
            boundary: vec![p(1, 1), p(19, 1), p(19, zone_top), p(1, zone_top)],
            clearance: Real::one(),
            fill: hypercircuit::CopperZoneFill::Solid,
            connection: hypercircuit::CopperZoneConnection::ThermalRelief {
                air_gap: Real::one(),
                spoke_width: Real::one(),
                spoke_count: 4,
            },
            islands: hypercircuit::CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
        });
        let cutout = csgrs::curve::translated(
            &csgrs::curve::square(Real::from(2), csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            Real::from(11),
            Real::from(4),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
        for context in [
            hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationContext::APPROXIMATE_512,
        ] {
            let report = layout
                .materialize(&circuit, &context, MaterializationOptions::default())
                .unwrap();
            let zone = report
                .copper_features
                .iter()
                .find(|f| f.kind == CopperFeatureKind::Zone)
                .unwrap();
            assert!(
                zone.profile
                    .boolean_region(&cutout, hypercurve::BooleanOp::Intersection)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(
                report.predicate_certainty,
                csgrs::GeometryCertainty::Certified
            );
        }
    }
}

#[cfg(feature = "drc")]
/// Exercise the native DRC handoff with a materialized via and a single front opening.
mod readiness {
    use super::*;
    use hypercircuit::{DrcReadinessPolicy, HyperDrcHandoff};
    use hyperdrc::{Check, CheckExecutionStatus};

    /// Profile identity, process limits and enforcement apply even when
    /// no selected check would otherwise emit a finding on this board.
    #[test]
    fn invalid_profile_cannot_produce_a_clean_run() {
        use hypercircuit::DrcReadinessError;
        use hyperdrc::CapabilityProfileError;
        let (_, layout, report) = via_board();
        let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
        for fault in [
            "id",
            "revision",
            "source",
            "notice",
            "schema",
            "version",
            "dam",
            "enforcement",
            "empty",
            "blank",
            "unresolved",
        ] {
            let mut policy = DrcReadinessPolicy::default();
            let profile = &mut policy.capability_profile;
            match fault {
                "id" => profile.id.clear(),
                "revision" => profile.revision.clear(),
                "source" => profile.source.clear(),
                "notice" => profile.notice = " ".into(),
                "schema" => profile.schema.clear(),
                "version" => profile.schema_version = 0,
                "dam" => profile.imaging.minimum_mask_dam = Some(Real::zero()),
                "enforcement" => profile.enforcement.clear(),
                "empty" => profile
                    .enforcement
                    .get_mut("imaging.minimum_mask_dam")
                    .unwrap()
                    .clear(),
                "blank" => profile
                    .enforcement
                    .get_mut("imaging.minimum_mask_dam")
                    .unwrap()
                    .push(" ".into()),
                _ => {
                    let left = (Real::e() * Real::pi()).ln().unwrap();
                    let right = Real::e().ln().unwrap() + Real::pi().ln().unwrap();
                    profile.imaging.minimum_mask_dam = Some(right - left);
                }
            }
            let cause = profile.validate().unwrap_err();
            match fault {
                "id" | "revision" | "source" | "notice" => {
                    assert_eq!(cause, CapabilityProfileError::Blank(fault))
                }
                "schema" | "version" => {
                    assert_eq!(cause, CapabilityProfileError::UnsupportedSchema)
                }
                "dam" => assert_eq!(
                    cause,
                    CapabilityProfileError::NonPositive("imaging.minimum_mask_dam")
                ),
                "unresolved" => assert!(matches!(
                    cause,
                    CapabilityProfileError::Undecided {
                        field: "imaging.minimum_mask_dam",
                        ..
                    }
                )),
                _ => assert!(matches!(cause, CapabilityProfileError::Enforcement(_))),
            }
            let expected = DrcReadinessError::Profile(cause);
            assert_eq!(
                handoff
                    .run_readiness_selected(&policy, [Check::SolderMaskOpeningSpacing])
                    .unwrap_err(),
                expected
            );
            assert_eq!(
                handoff.run_readiness_selected(&policy, []).unwrap_err(),
                expected
            );
            assert_eq!(handoff.run_readiness(&policy).unwrap_err(), expected);
        }
        assert!(
            handoff
                .run_readiness_selected(
                    &DrcReadinessPolicy::default(),
                    [Check::SolderMaskOpeningSpacing]
                )
                .unwrap()
                .is_release_clean()
        );
    }

    /// A requested opening check needs a unique, complete union even without a finding.
    #[test]
    fn missing_mask_cannot_pass() {
        let (circuit, layout, valid) = via_board();
        let policy = DrcReadinessPolicy::default();
        let run = |report: &hypercircuit::PcbMaterializationReport| {
            HyperDrcHandoff::from_materialization(&layout, report)
                .run_readiness_selected(&policy, [Check::MinimumMaskOpening])
                .unwrap()
        };
        assert_eq!(valid.process_features.len(), 1);
        assert!(run(&valid).is_release_clean());
        for fault in [
            "disabled",
            "missing",
            "blocked",
            "absent",
            "count",
            "duplicate",
            "contradiction",
        ] {
            let mut report = valid.clone();
            match fault {
                "disabled" => {
                    report = layout
                        .materialize(
                            &circuit,
                            &hypercircuit::MaterializationContext::STRICT,
                            MaterializationOptions {
                                aggregate_layer_images: false,
                                ..Default::default()
                            },
                        )
                        .unwrap()
                }
                "missing" => report.process_layers.clear(),
                "blocked" => {
                    report.process_layers[0].image = None;
                    report.process_layers[0].blocker = Some(refused_image());
                }
                "absent" => report.process_layers[0].image = None,
                "count" => report.process_layers[0].source_feature_count += 1,
                "duplicate" => report.process_layers.push(valid.process_layers[0].clone()),
                _ => report.process_layers[0].blocker = Some(refused_image()),
            }
            let outcome = run(&report);
            assert!(!outcome.is_release_clean(), "{fault}");
            let record = &outcome.coverage.checks[0];
            assert_eq!(record.status, CheckExecutionStatus::Uncertain, "{fault}");
            assert!(
                record.reason.as_deref().unwrap().contains("F.Mask"),
                "{fault}"
            );
            assert!(outcome.violations.is_empty());
        }
    }

    /// A missing face cannot suppress an independent undersized opening on the other face.
    #[test]
    fn partial_mask_preserves_findings() {
        let (circuit, mut layout, _) = via_board();
        layout.vias[0].mask.back = hypercircuit::ViaMaskDisposition::Open {
            margin: Real::one(),
        };
        let mut report = layout
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                MaterializationOptions::default(),
            )
            .unwrap();
        report
            .process_layers
            .retain(|i| i.role == ProcessLayerRole::BackSolderMask);
        let policy = DrcReadinessPolicy {
            minimum_mask_opening: Real::from(7),
            ..Default::default()
        };
        let outcome = HyperDrcHandoff::from_materialization(&layout, &report)
            .run_readiness_selected(&policy, [Check::MinimumMaskOpening])
            .unwrap();
        assert_eq!(outcome.violations.len(), 1);
        assert_eq!(outcome.violations[0].layers(), ["B.Mask"]);
        assert_eq!(outcome.coverage.checks[0].finding_count, 1);
        assert_eq!(outcome.coverage.blocking_count(), 1);
        assert!(!outcome.is_release_clean());
    }

    /// Corrupt copper aggregates cannot support mask expansion. The opening itself
    /// remains available, so its minimum size is still decidable.
    #[test]
    fn copper_evidence_is_check_specific() {
        let (_, layout, valid) = via_board();
        for fault in ["count", "duplicate", "contradiction"] {
            let mut report = valid.clone();
            let front = report
                .copper_layers
                .iter_mut()
                .find(|i| i.layer == TraceLayer(0))
                .unwrap();
            match fault {
                "count" => front.source_feature_count += 1,
                "duplicate" => {
                    let duplicate = front.clone();
                    report.copper_layers.push(duplicate);
                }
                _ => front.blocker = Some(refused_image()),
            }
            let result = HyperDrcHandoff::from_materialization(&layout, &report)
                .run_readiness_selected(
                    &DrcReadinessPolicy::default(),
                    [Check::MinimumMaskOpening, Check::SolderMaskExpansion],
                )
                .unwrap();
            assert_eq!(
                result.coverage.checks[0].status,
                CheckExecutionStatus::Passed
            );
            assert_eq!(
                result.coverage.checks[1].status,
                CheckExecutionStatus::Uncertain,
                "{fault}"
            );
            assert!(result.violations.is_empty());
        }
    }
}

/// Matching pretty JSON and payloads cannot authorize a different family
/// or revision. Check the retained record even without a manifest file.
#[test]
fn fabrication_integrity_requires_supported_headers() {
    let original = via_package();
    let payloads: Vec<_> = original
        .files
        .iter()
        .filter(|file| file.kind != FabricationFileKind::Manifest)
        .cloned()
        .collect();
    assert!(original.manifest.verify_files(&payloads).is_empty());
    for (family, version) in [
        (
            "another-board-format",
            hypercircuit::FABRICATION_MANIFEST_VERSION,
        ),
        ("", u32::MAX),
        (hypercircuit::FABRICATION_MANIFEST_SCHEMA, 0),
        (hypercircuit::FABRICATION_MANIFEST_SCHEMA, u32::MAX),
    ] {
        let mut package = original.clone();
        package.manifest.schema = family.into();
        package.manifest.version = version;
        rewrite_manifest(&mut package);
        let file = package
            .files
            .iter()
            .find(|file| file.kind == FabricationFileKind::Manifest)
            .unwrap();
        let expected = if family != hypercircuit::FABRICATION_MANIFEST_SCHEMA {
            hypercircuit::FabricationManifestError::UnsupportedSchema(family.into())
        } else {
            hypercircuit::FabricationManifestError::UnsupportedVersion(version)
        };
        assert_eq!(
            FabricationManifest::from_json(&file.bytes),
            Err(expected.clone())
        );
        let issue = FabricationIntegrityIssue::Manifest(expected);
        assert_eq!(package.verify_integrity(), std::slice::from_ref(&issue));
        assert_eq!(
            package.manifest.verify_files(&payloads),
            std::slice::from_ref(&issue)
        );
        #[cfg(feature = "drc")]
        {
            let audit = package.audit_cam_round_trip();
            assert_eq!(
                audit.issues,
                [hypercircuit::FabricationCamRoundTripIssue::Integrity(
                    issue.clone()
                )]
            );
            assert!(
                audit.manifest.is_none()
                    && audit.gerbers.is_empty()
                    && audit.excellons.is_empty()
                    && audit.ipc356.is_none()
            );
        }
        package
            .files
            .iter_mut()
            .find(|f| f.kind != FabricationFileKind::Manifest)
            .unwrap()
            .bytes
            .push(0);
        let issues = package.verify_integrity();
        assert!(issues.contains(&issue));
        assert!(
            issues
                .iter()
                .any(|i| matches!(i, FabricationIntegrityIssue::ByteLengthMismatch(_)))
        );
        assert!(
            issues
                .iter()
                .any(|i| matches!(i, FabricationIntegrityIssue::DigestMismatch(_)))
        );
    }
}

/// A missing manifest is distinct from conflicting bytes, and a duplicate
/// file contributes just one integrity issue during CAM replay.
#[cfg(feature = "drc")]
#[test]
fn fabrication_manifest_multiplicity_has_one_diagnosis() {
    let mut package = via_package();
    let copy = package
        .files
        .iter()
        .find(|file| file.kind == FabricationFileKind::Manifest)
        .unwrap()
        .clone();
    package.files.push(copy);
    use hypercircuit::FabricationCamRoundTripIssue::Integrity;
    assert_eq!(
        package.audit_cam_round_trip().issues,
        [Integrity(FabricationIntegrityIssue::DuplicateManifest)]
    );
    let first = package
        .files
        .iter_mut()
        .find(|f| f.kind == FabricationFileKind::Manifest)
        .unwrap();
    first.bytes = b"{".to_vec();
    let error = FabricationManifest::from_json(&first.bytes).unwrap_err();
    assert!(matches!(
        error,
        hypercircuit::FabricationManifestError::Json(_)
    ));
    assert_eq!(
        package.audit_cam_round_trip().issues,
        [
            Integrity(FabricationIntegrityIssue::DuplicateManifest),
            Integrity(FabricationIntegrityIssue::Manifest(error)),
        ]
    );
    package.files.pop();
    assert_eq!(
        package.verify_integrity(),
        [FabricationIntegrityIssue::ManifestBytesMismatch]
    );
    rewrite_manifest(&mut package);
    let first = package
        .files
        .iter_mut()
        .find(|f| f.kind == FabricationFileKind::Manifest)
        .unwrap();
    assert_eq!(first.bytes.pop(), Some(b'\n'));
    assert_eq!(
        package.verify_integrity(),
        [FabricationIntegrityIssue::ManifestBytesMismatch]
    );
    assert_eq!(
        package.audit_cam_round_trip().issues,
        [Integrity(FabricationIntegrityIssue::ManifestBytesMismatch)]
    );
    package
        .files
        .retain(|f| f.kind != FabricationFileKind::Manifest);
    assert_eq!(
        package.verify_integrity(),
        [FabricationIntegrityIssue::MissingManifest]
    );
    assert_eq!(
        package.audit_cam_round_trip().issues,
        [Integrity(FabricationIntegrityIssue::MissingManifest)]
    );
}

/// A strictly positive copper thickness can underflow in binary64
/// even when the total is ordinary. Do not write zero or drop the layer.
#[test]
fn job_rejects_underflowing_layer() {
    let (circuit, mut layout, _) = via_board();
    layout.stackup.layers[0].thickness = "1e-400".parse().unwrap();
    assert!(layout.validate(&circuit).is_valid());
    let report = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    assert!(matches!(
        FabricationPackage::from_materialization(&layout, &report).unwrap_err(),
        FabricationPackageError::InvalidDimension(field)
            if field == "MaterialStackup[0].Thickness"
    ));
}

/// Individual millimetre values can fit while the exact total overflows.
#[test]
fn job_reports_total_overflow_at_the_dimension() {
    let (circuit, mut layout, _) = via_board();
    for layer in &mut layout.stackup.layers {
        layer.thickness = "1e308".parse().unwrap();
    }
    assert!(layout.validate(&circuit).is_valid());
    let report = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    let err = FabricationPackage::from_materialization(&layout, &report).unwrap_err();
    assert!(matches!(
        err,
        FabricationPackageError::Projection { field, source: hyperreal::Problem::OutOfRange }
            if field == "GeneralSpecs.BoardThickness"
    ));
}

/// Nonzero vertices can round successfully while an equal-X comparison
/// still needs a proof. The exterior is linear so omitting Size is wrong.
#[test]
fn job_refuses_undecided_linear_extrema() {
    let (_, mut layout, report) = via_board();
    let x = Real::from(20) + symbolic::symbolic_zero();
    let end = Point2::new(x, Real::from(10));
    assert_eq!(
        hypercircuit::BoardContour::polygon(vec![p(0, 0), p(20, 0), end.clone(), p(0, 10)])
            .unwrap_err(),
        hyperpath::LinePathSegmentError::PredicateUnresolved
    );
    // Separate the equal extrema so every edge has a decidable X difference.
    layout.outline.exterior = vec![p(0, 0), p(20, 0), p(19, 5), end, p(0, 10)]
        .try_into()
        .unwrap();
    let error = FabricationPackage::from_materialization(&layout, &report)
        .expect_err("silently omitted Size");
    assert!(
        matches!(
            error,
            FabricationPackageError::UndecidedJobExtent {
                field: "GeneralSpecs.Size.X",
                vertex: 3,
                ..
            }
        ),
        "{error:?}"
    );
}

/// The exact total rounds to 0.3 although adding the rounded layers
/// gives its successor. Positive subnormals must survive independently.
#[cfg(feature = "drc")]
#[test]
fn job_rounds_each_source_once() {
    let (circuit, mut layout, _) = via_board();
    for (first, second, total) in [
        ("0.1", "0.2", 0.3),
        ("5e-324", "1", 1.0),
        ("1", "1.7976931348623157e308", f64::MAX),
    ] {
        layout.stackup.layers[0].thickness = first.parse().unwrap();
        layout.stackup.layers[1].thickness = second.parse().unwrap();
        let report = layout
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                MaterializationOptions::default(),
            )
            .unwrap();
        let package = FabricationPackage::from_materialization(&layout, &report).unwrap();
        let job = package
            .files
            .iter()
            .find(|file| file.kind == FabricationFileKind::GerberJob)
            .unwrap();
        let value: serde_json::Value = serde_json::from_slice(&job.bytes).unwrap();
        assert_eq!(
            value["GeneralSpecs"]["BoardThickness"].as_f64(),
            Some(total)
        );
        assert_eq!(
            value["MaterialStackup"][0]["Thickness"].as_f64(),
            Some(first.parse().unwrap())
        );
        let audit = package.audit_cam_round_trip();
        assert!(audit.is_release_clean(), "{:?}", audit.issues);
    }
}

/// Retain the instance and native failure in a partial review and in
/// the glTF report, including when the supplied body has changed.
#[test]
fn profile_diagnostic_survives_review() {
    let (mut layout, report) = review_stack();
    let id = LandPatternId::new("body").unwrap();
    layout.land_patterns.push(LandPattern {
        id: id.clone(),
        pads: Vec::new(),
        pin_map: Vec::new(),
        graphics: Vec::new(),
        models: Vec::new(),
        body: Some(hypercircuit::LandPatternBody {
            outline: vec![p(0, 0), p(2, 0), p(2, 0), p(0, 2)],
            height: Real::one(),
            standoff: Real::zero(),
        }),
    });
    layout.placements.push(PcbPlacement {
        instance: CircuitInstanceId::new("R1").unwrap(),
        land_pattern: id,
        position: p(1, 1),
        rotation_degrees: Real::zero(),
        side: BoardSide::Front,
    });
    let assembly = report.stackup_3d(&layout);
    assert!(assembly.component_bodies.is_empty());
    assert!(assembly.omissions.iter().any(|issue| matches!(
        issue,
        hypercircuit::Pcb3dAssemblyOmission::ComponentBodyProfileFailed {
            instance,
            source: csgrs::errors::CurveOperationError::Native(hypercurve::CurveError::ZeroLengthLine),
        } if instance.as_str() == "R1"
    )));
    assert_eq!(
        assembly.to_gltf("partial").unwrap().assembly_omissions,
        assembly.omissions
    );
}

/// A repeated interior point passes the layout's zone cardinality check.
/// Copper generation must return the feature id and native edge failure
/// before clipping the polygon or publishing a layer image.
#[test]
fn profile_diagnostic_survives_zone_materialization() {
    use hypercircuit::{
        CopperZone, CopperZoneConnection, CopperZoneFill, CopperZoneIslandPolicy,
        GeometryMaterializationError, MaterializationContext, ZoneId,
    };
    let (circuit, mut layout, _) = via_board();
    layout.vias.clear();
    layout.zones.push(CopperZone {
        id: ZoneId::new("shield").unwrap(),
        net: NetId::new("SIGNAL").unwrap(),
        layer: TraceLayer(0),
        boundary: vec![p(1, 1), p(3, 1), p(3, 1), p(1, 3)],
        clearance: Real::zero(),
        fill: CopperZoneFill::Solid,
        connection: CopperZoneConnection::Solid,
        islands: CopperZoneIslandPolicy::retain_all(),
        stitching: None,
        priority: 0,
    });
    for context in [
        MaterializationContext::STRICT,
        MaterializationContext::APPROXIMATE_512,
    ] {
        let error = layout
            .materialize(&circuit, &context, MaterializationOptions::default())
            .unwrap_err();
        assert_eq!(
            error,
            GeometryMaterializationError::Profile {
                feature: "zone:shield".into(),
                source: csgrs::errors::CurveOperationError::Native(
                    hypercurve::CurveError::ZeroLengthLine
                ),
            }
        );
    }
}

/// A zero-length slot omits just its cutter and preserves the native
/// reason for review instead of classifying the board as invalid.
#[test]
fn line_stroke_slot_review() {
    let (layout, mut report) = review_stack();
    report.drills.push(DrillHit {
        source: "collapsed".into(),
        center: p(2, 2),
        shape: DrillShape::Slot {
            start: p(2, 2),
            end: p(2, 2),
            width: Real::one(),
        },
        plating: Plating::NonPlated,
    });
    let assembly = report.stackup_3d(&layout);
    let failure = assembly.omissions.iter().find_map(|issue| match issue {
        hypercircuit::Pcb3dAssemblyOmission::DrillProfileFailed { source, cause }
            if source == "collapsed" =>
        {
            Some(cause.as_ref())
        }
        _ => None,
    });
    assert_eq!(
        failure,
        Some(&hypercircuit::GeometryMaterializationError::Profile {
            feature: "collapsed".into(),
            source: csgrs::errors::CurveOperationError::Native(
                hypercurve::CurveError::ZeroLengthLine
            ),
        })
    );
    assert!(!assembly.subtractions.iter().any(|cut| matches!(
        &cut.kind,
        hypercircuit::Pcb3dSubtractionKind::Drill { source, .. } if source == "collapsed"
    )));
    assert_eq!(
        assembly.to_gltf("partial").unwrap().assembly_omissions,
        assembly.omissions
    );
}

/// The layer aggregate and its single source both cover `[0,20] × [0,10]`.
/// Only the aggregate writes its right edge as 20 plus a symbolic zero.
/// A left tangent hole remains unresolved even on the simple source.
/// It must not poison a later replay at the right edge, nor reappear as
/// an unrecorded cut. Include a previously successful center cut and
/// compare planar receipts independently of extrusion.
#[test]
fn drill_cut_replay_skips_omitted_tools() {
    use hypercircuit::{Pcb3dAssemblyOmission, Pcb3dSubtractionKind};
    let (_, mut layout, mut report) = via_board();
    layout.stackup.layers.truncate(1);
    report.copper_features.retain(|f| f.layer == TraceLayer(0));
    report.copper_layers.retain(|f| f.layer == TraceLayer(0));
    assert_eq!(report.copper_features.len(), 1);
    report.copper_features[0].profile = report.substrate.clone();
    let zero = symbolic::symbolic_zero();
    report.copper_layers[0].copper = Some(
        csgrs::curve::rectangle(
            Real::from(20) + zero.clone(),
            Real::from(10),
            csgrs::GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap(),
    );
    let left = DrillHit {
        source: "left".into(),
        center: Point2::new(4.into(), Real::one() + zero),
        shape: DrillShape::Round { diameter: 2.into() },
        plating: Plating::NonPlated,
    };
    for (x, with_center) in [(20, false), (19, false), (20, true)] {
        let right = DrillHit {
            source: "right".into(),
            center: p(x, 5),
            shape: DrillShape::Round { diameter: 2.into() },
            plating: Plating::NonPlated,
        };
        report.drills = vec![right];
        if with_center {
            report.drills.insert(
                0,
                DrillHit {
                    source: "middle".into(),
                    center: p(10, 5),
                    shape: DrillShape::Round { diameter: 2.into() },
                    plating: Plating::NonPlated,
                },
            );
        }
        let control = report.stackup_3d(&layout);
        let prior = usize::from(with_center);
        assert_eq!(control.subtractions.len(), prior + 1);
        if with_center {
            assert!(matches!(
                &control.subtractions[0].kind,
                Pcb3dSubtractionKind::Drill { source, .. } if source == "middle"
            ));
        }
        assert!(matches!(
            &control.subtractions[prior].kind,
            Pcb3dSubtractionKind::Drill { source, .. } if source == "right"
        ));
        report.drills.insert(prior, left.clone());
        let assembly = report.stackup_3d(&layout);
        assert_eq!(
            assembly.subtractions, control.subtractions,
            "{:?}",
            assembly.omissions
        );
        assert_eq!(
            assembly
                .omissions
                .iter()
                .filter(|issue| matches!(
                    issue,
                    Pcb3dAssemblyOmission::DrillSubtractionFailed { .. }
                ))
                .count(),
            1
        );
        let Pcb3dAssemblyOmission::DrillSubtractionFailed {
            source,
            layer,
            cause,
            replay: Some(replay),
        } = &assembly.omissions[0]
        else {
            panic!("{:?}", assembly.omissions)
        };
        assert_eq!(source, "left");
        assert_eq!(layer, "F.Cu");
        let hypercircuit::DrillCutError::SectorDifference {
            whole,
            index,
            source: hypercurve::ExactCurveError::Blocked(second),
        } = cause.as_ref()
        else {
            panic!("{cause:?}")
        };
        assert_eq!(*index, 2);
        for blocker in [whole, second] {
            assert_eq!(blocker.operation(), hypercurve::CurveOperation2::Boolean);
            assert_eq!(blocker.family(), Some(hypercurve::CurveFamily2::Line));
            assert_eq!(
                blocker.counterpart_family(),
                Some(hypercurve::CurveFamily2::RationalQuadraticBezier)
            );
            assert_eq!(blocker.reason(), hypercurve::UncertaintyReason::RealSign);
        }
        let hypercircuit::GeometryMaterializationError::DrillCut {
            feature,
            drill,
            source: replayed,
        } = replay.as_ref()
        else {
            panic!("{replay:?}")
        };
        assert_eq!(feature, "via:V1");
        assert_eq!(drill, source);
        assert_eq!(replayed, cause);
        assert!(
            std::error::Error::source(cause.as_ref())
                .unwrap()
                .is::<hypercurve::ExactCurveError>()
        );
        if x == 19 {
            // A tangent opening yields a nonmanifold extrusion. Keep the
            // successful planar receipt and report the extrusion separately.
            assert!(assembly.layers.is_empty());
            assert!(assembly.omissions.iter().any(|issue| matches!(
                issue,
                Pcb3dAssemblyOmission::LayerExtrusionFailed { layer, .. } if layer == "F.Cu"
            )));
            continue;
        }
        assert_eq!(assembly.layers.len(), 1);
        let mesh = assembly.layers[0].solid.geometry();
        let half = (Real::one() / Real::from(2)).unwrap();
        for (x, y, expected) in [
            (Real::from(4), 1, true),
            (Real::from(10), 5, !with_center),
            (Real::from(18), 5, true),
            (Real::from(19) + &half, 5, false),
        ] {
            let query = hyperlattice::Point3::new(x, Real::from(y), half.clone());
            assert_eq!(
                csgrs::solid::contains_point(mesh, &query).unwrap(),
                expected
            );
        }
        let scene = assembly.to_gltf("copper").unwrap();
        assert_eq!(scene.assembly_omissions, assembly.omissions);
        assert_eq!(scene.gltf, control.to_gltf("copper").unwrap().gltf);
    }
}

/// Preserve the exact comparison request on a threshold equal to the
/// component area. Equality itself retains the disconnected square.
#[test]
fn zone_operations_area_threshold_keeps_the_predicate_receipt() {
    use hypercircuit::{
        CopperZone, CopperZoneConnection, CopperZoneFill, CopperZoneIslandPolicy,
        GeometryMaterializationError, MaterializationContext, ZoneId,
    };
    let (circuit, mut layout, _) = via_board();
    layout.vias.clear();
    layout.zones.push(CopperZone {
        id: ZoneId::new("foil").unwrap(),
        net: NetId::new("SIGNAL").unwrap(),
        layer: TraceLayer(0),
        boundary: vec![p(1, 1), p(3, 1), p(3, 3), p(1, 3)],
        clearance: Real::zero(),
        fill: CopperZoneFill::Solid,
        connection: CopperZoneConnection::Solid,
        islands: CopperZoneIslandPolicy::remove_unconnected()
            .with_minimum_area(Real::from(4) + symbolic::symbolic_zero()),
        stitching: None,
        priority: 0,
    });
    let lower = |layout: &PcbLayout, context| {
        layout.materialize(&circuit, &context, MaterializationOptions::default())
    };
    let error = lower(&layout, MaterializationContext::STRICT).unwrap_err();
    let GeometryMaterializationError::UndecidedIslandArea {
        zone,
        component,
        refinement,
    } = &error
    else {
        panic!("{error:?}")
    };
    assert_eq!(zone, "zone:foil");
    assert_eq!(*component, 0);
    assert_eq!(
        refinement.needed,
        hyperlimit::RefinementNeed::RealRefinement
    );
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<hyperlimit::PredicateRefinement>(),
        Some(refinement)
    );
    let approximate = lower(&layout, MaterializationContext::APPROXIMATE_512).unwrap();
    assert_eq!(
        approximate.predicate_certainty,
        csgrs::GeometryCertainty::Approximate512Consumed
    );
    layout.zones[0].islands.minimum_area = Some(4.into());
    let equal = lower(&layout, MaterializationContext::STRICT).unwrap();
    assert_eq!(
        equal.predicate_certainty,
        csgrs::GeometryCertainty::Certified
    );
    for report in [&approximate, &equal] {
        assert_eq!(report.zone_realizations[0].retained_islands, 1);
        assert_eq!(report.zone_realizations[0].pruned_below_area_islands, 0);
        assert_eq!(
            csgrs::curve::classify_xy(
                report.copper_layers[0].copper.as_ref().unwrap(),
                2,
                2,
                csgrs::GeometryContext::STRICT
            )
            .unwrap()
            .value,
            csgrs::curve::RegionPointLocation::Inside
        );
    }
    layout.zones[0].islands.minimum_area = Some(5.into());
    let pruned = lower(&layout, MaterializationContext::STRICT).unwrap();
    assert_eq!(pruned.zone_realizations[0].pruned_below_area_islands, 1);
    assert!(pruned.copper_layers[0].copper.as_ref().unwrap().is_empty());
    assert!(pruned.copper_layers[0].blocker.is_none());
}

/// All consumers must reject a populated profile carrying a storage
/// refusal. A missing union without a diagnostic remains distinguishable.
#[test]
fn zone_operations_layer_failure_reaches_consumers() {
    use hypercircuit::{LayerImageError, Pcb3dAssemblyOmission};
    use std::error::Error;
    for reason in [refused_image(), LayerImageError::MissingUnion] {
        let (layout, mut report) = review_stack();
        let missing = reason == LayerImageError::MissingUnion;
        if missing {
            report.copper_layers[0].copper = None;
            report.process_layers[0].image = None;
        } else {
            report.copper_layers[0].blocker = Some(reason.clone());
            report.process_layers[0].blocker = Some(reason.clone());
        }
        let review = report.stackup_3d(&layout);
        assert!(
            review
                .omissions
                .contains(&Pcb3dAssemblyOmission::BlockedCopperLayer {
                    layer: 0,
                    blocker: reason.clone()
                })
        );
        assert!(
            review
                .omissions
                .contains(&Pcb3dAssemblyOmission::SolderMaskImageBlocked {
                    layer: "F.Mask".into(),
                    blocker: reason.clone()
                })
        );
        #[cfg(feature = "drc")]
        {
            use hypercircuit::{DrcHandoffOmission, HyperDrcHandoff};
            let handoff = HyperDrcHandoff::from_materialization(&layout, &report);
            assert!(
                handoff
                    .omissions
                    .contains(&DrcHandoffOmission::BlockedLayerUnion {
                        layer: 0,
                        blocker: reason.clone()
                    })
            );
            assert!(
                handoff
                    .omissions
                    .contains(&DrcHandoffOmission::BlockedProcessLayer {
                        role: ProcessLayerRole::FrontSolderMask,
                        blocker: reason.clone()
                    })
            );
        }
        let error = FabricationPackage::from_materialization(&layout, &report).unwrap_err();
        assert_eq!(
            error.source().unwrap().downcast_ref::<LayerImageError>(),
            Some(&reason)
        );
        if missing {
            assert!(reason.source().is_none());
        } else {
            let cause = error.source().unwrap().source().unwrap().source().unwrap();
            assert_eq!(
                cause.downcast_ref::<hypercurve::CurveError>(),
                Some(&hypercurve::CurveError::StorageUnavailable)
            );
        }
        assert!(matches!(
            error,
            FabricationPackageError::BlockedCopperLayer { layer: 0, blocker } if blocker == reason
        ));
    }
}

/// A layer whose coordinates exceed Gerber 4.6 must abort the package.
/// Keep the original I/O error available through the fabrication stage
/// for both the copper and process image paths.
#[test]
fn gerber_grid_layer_failure_keeps_the_writer_error() {
    use std::error::Error;
    for copper in [true, false] {
        let (_, layout, mut report) = via_board();
        let image = csgrs::curve::rectangle(10000, 1, csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        if copper {
            report.copper_layers[0].copper = Some(image);
        } else {
            report.process_layers[0].image = Some(image);
        }
        let error = FabricationPackage::from_materialization(&layout, &report).unwrap_err();
        match &error {
            FabricationPackageError::CopperExport { layer, .. } if copper => {
                assert_eq!(*layer, report.copper_layers[0].layer.0);
            }
            FabricationPackageError::ProcessExport { role, .. } if !copper => {
                assert_eq!(*role, report.process_layers[0].role);
            }
            _ => panic!("unexpected stage {error:?}"),
        }
        assert!(
            matches!(
                error.source().unwrap().downcast_ref::<csgrs::io::IoError>(),
                Some(csgrs::io::IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "x",
                    ..
                })
            ),
            "{error:?}"
        );
    }
}
