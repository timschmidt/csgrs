//! Validate native semantic JSON replay, source identities and the supported schema migrations.

#![cfg(feature = "interchange")]

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, BundleMemberId, Circuit, CircuitEventCause,
    CircuitEventKind, CircuitEventPhase, CircuitEventRequest, CircuitEventTarget, CircuitId,
    CircuitInstance, CircuitInstanceId, CircuitLibrary, ComponentId, DesignIntent, DeviceModel,
    DeviceModelId, DeviceModelKind, DevicePin, DifferentialPair, DifferentialPairId,
    DifferentialPairNeckdown, DimensionedValue, FunctionalBinding, FunctionalBindingTarget,
    FunctionalRole, FunctionalRoleAssignment, FunctionalRoleTarget, LandPattern, LandPatternId,
    LandPatternPad, Net, NetId, NetIntent, NetKind, NetScope, PadId, PadShape, PcbDesignRules,
    PcbLayout, PcbStackup, PinBinding, PinElectricalKind, PinRef, Plating, QuantityDimension, Real,
    SEMANTIC_SCHEMA_VERSION, SchematicBlockPlacement, SchematicBlockSize, SchematicCanvasSettings,
    SchematicConnectionStyle, SchematicEndpoint, SchematicLayout, SchematicPinPlacement,
    SchematicPinSide, SchematicPoint, SchematicPresentation, SchematicSymbol,
    SchematicSymbolDefinition, SchematicSymbolDefinitionId, SchematicSymbolId, SchematicSymbolUnit,
    SchematicWire, SchematicWireId, SchematicWireMetadata, SchematicWireStyle, SemanticDocument,
    SemanticInterchangeError, SemanticMigrationStep, SemanticOrigin, SemanticTarget, SignalBundle,
    SignalBundleId, SignalBundleLibrary, SourcePosition, SourceSpan, SourceStimulus,
    SourceWaveform, StackupLayer, StackupLayerKind, SubcircuitInstance, SubcircuitInstanceId,
    TransientPolicy, TransientRunPolicy,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Construct the shared one-net circuit, junction wire and front-layer board with a rectangular footprint pad.
fn fixture() -> SemanticDocument {
    let net = NetId::new("signal").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("json-round-trip").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net.clone(),
        is_ground: false,
    });
    let schematic = SchematicLayout {
        wires: vec![SchematicWire {
            id: SchematicWireId::new("w1").unwrap(),
            net,
            from: SchematicEndpoint::Junction(SchematicPoint::new(Real::from(1), Real::from(2))),
            waypoints: vec![SchematicPoint::new(Real::from(3), Real::from(5))],
            to: SchematicEndpoint::Junction(SchematicPoint::new(Real::from(8), Real::from(13))),
        }],
        ..SchematicLayout::default()
    };
    let point = |x, y| Point2::new(Real::from(x), Real::from(y));
    let pcb = PcbLayout {
        id: BoardId::new("main-board").unwrap(),
        outline: BoardOutline {
            exterior: vec![point(0, 0), point(40, 0), point(40, 30), point(0, 30)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(0)),
                thickness: Real::from(1),
                material: Some("copper".into()),
            }],
        },
        land_patterns: vec![LandPattern {
            id: LandPatternId::new("rotated-pad").unwrap(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: point(5, 5),
                rotation_degrees: Real::zero(),
                copper_layers: vec![TraceLayer(0)],
                shape: PadShape::Rectangle {
                    width: Real::from(2),
                    height: Real::one(),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: None,
                paste_margin: None,
            }],
            pin_map: Vec::new(),
            graphics: Vec::new(),
            body: None,
            models: Vec::new(),
        }],
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    SemanticDocument::new(circuit, Some(schematic))
        .unwrap()
        .with_pcb(pcb)
        .unwrap()
}

/// Round-trip a stimulus-phase behavioral event with its circuit target and authored provenance.
#[test]
fn exact_authored_event_trace_round_trips_and_validates() {
    let document = fixture()
        .with_event_trace(vec![CircuitEventRequest {
            time: Real::one(),
            phase: CircuitEventPhase::Stimulus,
            source: Some(CircuitEventTarget::External("testbench".into())),
            target: CircuitEventTarget::Circuit(CircuitId::new("json-round-trip").unwrap()),
            kind: CircuitEventKind::Behavioral {
                kind: "start".into(),
                fields: Default::default(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "interchange-test".into(),
            },
        }])
        .unwrap();
    let restored = SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
    assert_eq!(restored.event_trace, document.event_trace);
    assert_eq!(restored.version, SEMANTIC_SCHEMA_VERSION);
}

/// Check the schema discriminator and exact circuit, schematic, PCB and board ID after JSON replay.
#[test]
fn versioned_semantic_json_round_trips_exact_values() {
    let document = fixture();
    let json = document.to_json_pretty().unwrap();
    assert!(json.contains("org.hypercircuit.semantic"));
    let decoded = SemanticDocument::from_json(&json).unwrap();
    assert_eq!(decoded, document);
    assert_eq!(decoded.pcb.unwrap().id.as_str(), "main-board");
}

/// Preserve a source span, scoped analog-net intent and a dimensioned filter cutoff with its output binding.
#[test]
fn authored_coppertrace_intent_round_trips_with_source_ranges_and_contracts() {
    let circuit = CircuitId::new("json-round-trip").unwrap();
    let net = NetId::new("signal").unwrap();
    let document = fixture()
        .with_design_intent(DesignIntent {
            origins: vec![SemanticOrigin {
                target: SemanticTarget::Net {
                    circuit: circuit.clone(),
                    net: net.clone(),
                },
                span: SourceSpan::new(
                    "filter.trace",
                    SourcePosition::new(4, 1, 5),
                    SourcePosition::new(21, 1, 22),
                ),
                label: Some("net declaration".into()),
            }],
            nets: vec![NetIntent {
                circuit: circuit.clone(),
                net: net.clone(),
                kind: NetKind::AnalogSignal,
                scope: NetScope::Local,
                net_class: None,
                nominal_value: None,
            }],
            roles: vec![FunctionalRoleAssignment {
                target: FunctionalRoleTarget::Circuit(circuit.clone()),
                role: FunctionalRole::LowpassFilter,
                bindings: vec![FunctionalBinding {
                    name: "output".into(),
                    target: FunctionalBindingTarget::Net { circuit, net },
                }],
                parameters: std::collections::BTreeMap::from([(
                    "cutoff".into(),
                    DimensionedValue::new(Real::from(1000), QuantityDimension::Frequency, "Hz"),
                )]),
            }],
            resolved_parts: Vec::new(),
        })
        .unwrap();

    let restored = SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
    assert_eq!(restored.design_intent, document.design_intent);
}

/// Migrate an absent design-intent field from version 28 and require the ordered migration receipt.
#[test]
fn version_twenty_eight_defaults_authored_design_intent() {
    let document = fixture();
    let mut value = serde_json::to_value(&document).unwrap();
    value["version"] = serde_json::Value::from(28);
    value.as_object_mut().unwrap().remove("design_intent");

    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    assert_eq!(migrated, document);
}

/// Round-trip a reusable child circuit, hierarchical event target, transient run policy and presentation metadata.
#[test]
fn native_hierarchy_simulation_and_wire_presentation_round_trip_together() {
    let mut document = fixture();
    let child = Circuit::new(
        CircuitId::new("reusable-child").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    );
    document.circuit = document.circuit.with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("child").unwrap(),
        circuit: child.id.clone(),
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let library = CircuitLibrary {
        root: document.circuit.id.clone(),
        circuits: vec![document.circuit.clone(), child],
    };
    let presentation = SchematicPresentation {
        canvas: SchematicCanvasSettings {
            connection_style: SchematicConnectionStyle::Orthogonal,
            grid_spacing: Some(Real::from(10)),
            snap_to_grid: true,
            show_grid: true,
            paper_size: Some("A3".into()),
            ..SchematicCanvasSettings::default()
        },
        wires: vec![SchematicWireMetadata {
            wire: SchematicWireId::new("w1").unwrap(),
            name: Some("command".into()),
            color: Some("#3366ff".into()),
            width: Some(Real::one()),
            style: SchematicWireStyle::Dashed,
            logging: true,
            manual_route: true,
            show_name: true,
        }],
        blocks: vec![SchematicBlockPlacement {
            instance: SubcircuitInstanceId::new("child").unwrap(),
            position: SchematicPoint::new(Real::from(20), Real::from(30)),
            size: Some(SchematicBlockSize {
                width: Real::from(12),
                height: Real::from(8),
            }),
            icon: Some("control".into()),
            color: Some("#445566".into()),
            mask: true,
            symbol: Some("controller".into()),
            modal: true,
            show_port_names: true,
        }],
    };
    let document = document
        .with_circuit_library(library)
        .unwrap()
        .with_event_trace(vec![CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::Stimulus,
            source: None,
            target: CircuitEventTarget::Hierarchy(vec![
                SubcircuitInstanceId::new("child").unwrap(),
            ]),
            kind: CircuitEventKind::Behavioral {
                kind: "initialize".into(),
                fields: Default::default(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "native-parity".into(),
            },
        }])
        .unwrap()
        .with_transient_run(TransientRunPolicy::default())
        .unwrap()
        .with_schematic_presentation(presentation)
        .unwrap();
    let restored = SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();

    assert_eq!(restored, document);
    assert_eq!(restored.circuit_library().circuits.len(), 2);
    assert!(restored.transient_run.is_some());
    assert!(restored.schematic_presentation.wires[0].logging);
    assert!(restored.schematic_presentation.blocks[0].show_port_names);
}

/// Require seven structural findings for invalid canvas dimensions, unresolved drawing references and malformed metadata.
#[test]
fn invalid_canvas_and_wire_presentation_is_rejected_at_interchange_boundary() {
    let presentation = SchematicPresentation {
        canvas: SchematicCanvasSettings {
            grid_spacing: Some(Real::zero()),
            ..SchematicCanvasSettings::default()
        },
        wires: vec![SchematicWireMetadata {
            wire: SchematicWireId::new("absent").unwrap(),
            name: Some(String::new()),
            color: None,
            width: Some(Real::zero()),
            style: SchematicWireStyle::Solid,
            logging: false,
            manual_route: false,
            show_name: false,
        }],
        blocks: vec![SchematicBlockPlacement {
            instance: SubcircuitInstanceId::new("absent").unwrap(),
            position: SchematicPoint::new(Real::zero(), Real::zero()),
            size: Some(SchematicBlockSize {
                width: Real::zero(),
                height: Real::one(),
            }),
            icon: Some(String::new()),
            color: None,
            mask: false,
            symbol: None,
            modal: false,
            show_port_names: false,
        }],
    };
    use hypercircuit::SchematicPresentationIssue as Issue;
    let wire = presentation.wires[0].wire.clone();
    let block = presentation.blocks[0].instance.clone();
    assert_eq!(
        fixture()
            .with_schematic_presentation(presentation)
            .unwrap_err(),
        SemanticInterchangeError::InvalidSchematicPresentation {
            issues: vec![
                Issue::InvalidGridSpacing,
                Issue::UnknownWire(wire.clone()),
                Issue::InvalidWireName(wire.clone()),
                Issue::InvalidWireWidth(wire),
                Issue::UnknownBlock(block.clone()),
                Issue::InvalidBlockSize(block.clone()),
                Issue::InvalidBlockMetadata(block)
            ]
        }
    );
}

/// Promote a legacy member name to a real-valued bundle member and verify the subsequent migration steps.
#[test]
fn version_twenty_seven_promotes_legacy_bundle_member_names_to_real_types() {
    let document = fixture()
        .with_signal_bundles(SignalBundleLibrary::new().with_bundle(SignalBundle::new(
            SignalBundleId::new("Status").unwrap(),
            vec![BundleMemberId::new("ready").unwrap()],
        )))
        .unwrap();
    let mut value = serde_json::to_value(&document).unwrap();
    value["version"] = serde_json::Value::from(27);
    value["signal_bundles"]["bundles"][0]["members"] = serde_json::json!(["ready"]);
    value.as_object_mut().unwrap().remove("circuit_definitions");
    value.as_object_mut().unwrap().remove("transient_run");
    value
        .as_object_mut()
        .unwrap()
        .remove("schematic_presentation");
    value.as_object_mut().unwrap().remove("design_intent");

    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    assert_eq!(
        migrated.signal_bundles.bundles[0].members[0].signal_type,
        hypercircuit::PortSignalType::Real
    );
}

/// Reject serialization of a document whose version exceeds the supported schema.
#[test]
fn unknown_schema_versions_are_rejected() {
    let mut document = fixture();
    document.version += 1;
    assert!(matches!(
        document.to_json_pretty(),
        Err(SemanticInterchangeError::UnsupportedSchema { .. })
    ));
}

/// Rebuild a version-eight polygon and missing fields, then check every migration step and equality to the current document.
#[test]
fn version_eight_json_migrates_through_each_additive_schema_boundary() {
    let document = fixture();
    let mut value = serde_json::to_value(&document).unwrap();
    let legacy_exterior = value["pcb"]["outline"]["exterior"]
        .as_array()
        .unwrap()
        .iter()
        .map(|segment| segment["start"].clone())
        .collect();
    value["pcb"]["outline"]["exterior"] = serde_json::Value::Array(legacy_exterior);
    value["version"] = serde_json::Value::from(8);
    value["circuit"]
        .as_object_mut()
        .unwrap()
        .remove("module_parameters");
    value.as_object_mut().unwrap().remove("design_intent");
    let rules = value["pcb"]["rules"].as_object_mut().unwrap();
    rules.remove("route_constraint_regions");
    rules.remove("route_rule_regions");
    rules.remove("escape_policies");
    rules.remove("length_tuning_patterns");
    rules.remove("via_styles");
    value["pcb"]["land_patterns"][0]["pads"][0]
        .as_object_mut()
        .unwrap()
        .remove("rotation_degrees");
    let json = serde_json::to_string(&value).unwrap();

    let (migrated, report) = SemanticDocument::from_json_migrating(&json).unwrap();
    assert_eq!(report.from_version, 8);
    assert_eq!(report.to_version, SEMANTIC_SCHEMA_VERSION);
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::ModuleParameters,
            SemanticMigrationStep::AdvancedRoutingIntent,
            SemanticMigrationStep::DiodeModels,
            SemanticMigrationStep::ViaStyles,
            SemanticMigrationStep::NetClassInheritance,
            SemanticMigrationStep::RegionalRouteRules,
            SemanticMigrationStep::MixedCurveBoardContours,
            SemanticMigrationStep::PeriodicSourceWaveforms,
            SemanticMigrationStep::AnalyticSourceWaveforms,
            SemanticMigrationStep::MosfetModels,
            SemanticMigrationStep::PreferredTraceWidths,
            SemanticMigrationStep::ReusableSchematicSymbols,
            SemanticMigrationStep::ExternalPcb3dModels,
            SemanticMigrationStep::IndependentPcb3dModels,
            SemanticMigrationStep::PadLocalRotations,
            SemanticMigrationStep::DifferentialPairImpedance,
            SemanticMigrationStep::PhaseTuningGroups,
            SemanticMigrationStep::DifferentialPairNeckdown,
            SemanticMigrationStep::MixedSignalWorkflow,
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    assert_eq!(migrated, document);
    assert_eq!(SemanticDocument::from_json(&json).unwrap(), document);
}

/// Reject versions on both sides of the migration window and retain the offending version in the diagnostic.
#[test]
fn versions_outside_the_migration_window_are_rejected() {
    for version in [7, SEMANTIC_SCHEMA_VERSION + 1] {
        let mut value = serde_json::to_value(fixture()).unwrap();
        value["version"] = serde_json::Value::from(version);
        let error =
            SemanticDocument::from_json(&serde_json::to_string(&value).unwrap()).unwrap_err();
        assert!(matches!(
            error,
            SemanticInterchangeError::UnsupportedSchema {
                version: rejected,
                ..
            } if rejected == version
        ));
    }
}

/// Preserve absent impedance targets when migrating a differential pair from version 23.
#[test]
fn version_twenty_three_defaults_new_differential_impedance_intent() {
    let mut document = fixture();
    let negative = NetId::new("signal-negative").unwrap();
    document.circuit.nets.push(Net {
        id: negative.clone(),
        is_ground: false,
    });
    document
        .pcb
        .as_mut()
        .unwrap()
        .rules
        .differential_pairs
        .push(DifferentialPair {
            id: DifferentialPairId::new("legacy-pair").unwrap(),
            positive: NetId::new("signal").unwrap(),
            negative,
            spacing: Real::one(),
            max_skew: None,
            target_impedance_ohms: None,
            impedance_tolerance_ohms: None,
            neckdown: None,
        });
    let mut value = serde_json::to_value(&document).unwrap();
    value["version"] = serde_json::Value::from(23);
    let pair = value["pcb"]["rules"]["differential_pairs"][0]
        .as_object_mut()
        .unwrap();
    pair.remove("target_impedance_ohms");
    pair.remove("impedance_tolerance_ohms");

    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::DifferentialPairImpedance,
            SemanticMigrationStep::PhaseTuningGroups,
            SemanticMigrationStep::DifferentialPairNeckdown,
            SemanticMigrationStep::MixedSignalWorkflow,
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    let pair = &migrated.pcb.unwrap().rules.differential_pairs[0];
    assert_eq!(pair.target_impedance_ohms, None);
    assert_eq!(pair.impedance_tolerance_ohms, None);
}

/// Default absent phase-tuning groups to an empty list while retaining the ordered migration receipt.
#[test]
fn version_twenty_four_defaults_new_phase_tuning_groups() {
    let document = fixture();
    let mut value = serde_json::to_value(&document).unwrap();
    value["version"] = serde_json::Value::from(24);
    value["pcb"]["rules"]
        .as_object_mut()
        .unwrap()
        .remove("phase_tuning_groups");

    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::PhaseTuningGroups,
            SemanticMigrationStep::DifferentialPairNeckdown,
            SemanticMigrationStep::MixedSignalWorkflow,
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    assert!(migrated.pcb.unwrap().rules.phase_tuning_groups.is_empty());
}

/// Round-trip an explicit neckdown and verify that the version-25 spelling migrates to an absent neckdown.
#[test]
fn version_twenty_five_defaults_new_differential_pair_neckdown() {
    let mut document = fixture();
    let negative = NetId::new("signal-negative").unwrap();
    document.circuit.nets.push(Net {
        id: negative.clone(),
        is_ground: false,
    });
    document
        .pcb
        .as_mut()
        .unwrap()
        .rules
        .differential_pairs
        .push(DifferentialPair {
            id: DifferentialPairId::new("neckdown-pair").unwrap(),
            positive: NetId::new("signal").unwrap(),
            negative,
            spacing: Real::from(2),
            max_skew: None,
            target_impedance_ohms: None,
            impedance_tolerance_ohms: None,
            neckdown: Some(DifferentialPairNeckdown {
                trace_width: (Real::one() / Real::from(2)).unwrap(),
                spacing: Real::one(),
                maximum_transition_length: Real::from(3),
            }),
        });
    assert_eq!(
        SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap(),
        document
    );
    let mut value = serde_json::to_value(&document).unwrap();
    value["version"] = serde_json::Value::from(25);
    value["pcb"]["rules"]["differential_pairs"][0]
        .as_object_mut()
        .unwrap()
        .remove("neckdown");
    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::DifferentialPairNeckdown,
            SemanticMigrationStep::MixedSignalWorkflow,
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    assert!(
        migrated.pcb.unwrap().rules.differential_pairs[0]
            .neckdown
            .is_none()
    );
}

/// Promote embedded version-19 symbol geometry into a reusable definition referenced by the surviving symbol.
#[test]
fn version_nineteen_promotes_embedded_symbol_geometry_into_a_library() {
    let value = version_nineteen_symbol();
    let (migrated, report) =
        SemanticDocument::from_json_migrating(&serde_json::to_string(&value).unwrap()).unwrap();
    assert_eq!(
        report.steps,
        vec![
            SemanticMigrationStep::ReusableSchematicSymbols,
            SemanticMigrationStep::ExternalPcb3dModels,
            SemanticMigrationStep::IndependentPcb3dModels,
            SemanticMigrationStep::PadLocalRotations,
            SemanticMigrationStep::DifferentialPairImpedance,
            SemanticMigrationStep::PhaseTuningGroups,
            SemanticMigrationStep::DifferentialPairNeckdown,
            SemanticMigrationStep::MixedSignalWorkflow,
            SemanticMigrationStep::NativeInterfaceParity,
            SemanticMigrationStep::AuthoredDesignIntent,
            SemanticMigrationStep::ManufacturingIntent,
        ]
    );
    let schematic = migrated.schematic.unwrap();
    assert_eq!(schematic.symbol_definitions.len(), 1);
    assert_eq!(
        schematic.symbols[0].definition,
        schematic.symbol_definitions[0].id
    );
    assert_eq!(schematic.symbol_definitions[0].units[0].pins.len(), 1);
}

/// Reject a decoded wire whose net is absent from the circuit.
#[test]
fn decoded_schematic_must_agree_with_decoded_circuit() {
    let document = fixture();
    let mut value = serde_json::to_value(document).unwrap();
    value["schematic"]["wires"][0]["net"] = serde_json::Value::String("absent".into());
    let json = serde_json::to_string(&value).unwrap();
    assert_eq!(
        SemanticDocument::from_json(&json).unwrap_err(),
        SemanticInterchangeError::InvalidSchematic {
            issues: vec![hypercircuit::SchematicValidationIssue::UnknownWireNet {
                wire: SchematicWireId::new("w1").unwrap(),
                net: NetId::new("absent").unwrap(),
            }]
        }
    );
}

/// Reject an empty decoded board exterior during PCB structure validation.
#[test]
fn decoded_pcb_must_pass_structural_validation() {
    let document = fixture();
    let mut value = serde_json::to_value(document).unwrap();
    value["pcb"]["outline"]["exterior"] = serde_json::Value::Array(Vec::new());
    let json = serde_json::to_string(&value).unwrap();
    assert!(matches!(
        SemanticDocument::from_json(&json),
        Err(SemanticInterchangeError::InvalidPcb { .. })
    ));
}

/// Replay a full pulse-source document and the rational fields of standalone sine and exponential waveforms.
#[test]
fn exact_source_stimuli_round_trip_through_semantic_json() {
    let ground = NetId::new("GND").unwrap();
    let output = NetId::new("OUT").unwrap();
    let model = DeviceModelId::new("current-source").unwrap();
    let component = ComponentId::new("I1").unwrap();
    let pins = ["+", "-"]
        .into_iter()
        .map(|name| DevicePin {
            pin: PinRef::new(name).unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        })
        .collect::<Vec<_>>();
    let circuit = Circuit::new(
        CircuitId::new("stimulus-round-trip").unwrap(),
        TransientPolicy::Trapezoidal,
        AdapterKind::TransientDae,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::CurrentSource,
        pins,
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("I1").unwrap(),
        component: component.clone(),
        part: None,
        model,
        pins: vec![
            PinBinding {
                pin: PinRef::new("+").unwrap(),
                net: output,
            },
            PinBinding {
                pin: PinRef::new("-").unwrap(),
                net: ground,
            },
        ],
        parameters: Vec::new(),
    })
    .with_source_stimulus(SourceStimulus {
        component,
        waveform: SourceWaveform::Pulse {
            low_value: Real::zero(),
            high_value: (Real::from(2) / Real::from(7)).unwrap(),
            delay: (Real::one() / Real::from(3)).unwrap(),
            rise_time: (Real::one() / Real::from(11)).unwrap(),
            high_time: (Real::one() / Real::from(5)).unwrap(),
            fall_time: (Real::one() / Real::from(13)).unwrap(),
            period: Real::one(),
        },
    });
    let document = SemanticDocument::new(circuit, None).unwrap();
    let json = document.to_json_pretty().unwrap();
    assert!(json.contains("\"source_stimuli\""));
    assert_eq!(SemanticDocument::from_json(&json).unwrap(), document);

    for waveform in [
        SourceWaveform::Sine {
            offset: Real::one(),
            amplitude: (Real::from(2) / Real::from(7)).unwrap(),
            frequency: (Real::one() / Real::from(11)).unwrap(),
            delay: (Real::one() / Real::from(13)).unwrap(),
            damping: (Real::one() / Real::from(17)).unwrap(),
            phase_degrees: Real::from(30),
        },
        SourceWaveform::Exponential {
            initial: Real::zero(),
            pulsed: Real::one(),
            rise_delay: (Real::one() / Real::from(3)).unwrap(),
            rise_time_constant: (Real::one() / Real::from(5)).unwrap(),
            fall_delay: (Real::from(2) / Real::from(3)).unwrap(),
            fall_time_constant: (Real::one() / Real::from(7)).unwrap(),
        },
    ] {
        let json = serde_json::to_string(&waveform).unwrap();
        assert_eq!(
            serde_json::from_str::<SourceWaveform>(&json).unwrap(),
            waveform
        );
    }
}

/// Preserve nonempty text even as a map key, and leave unsigned event/draw sequence numbers unrestricted.
#[test]
fn identity_replay_preserves_key_spelling_and_full_width_sequence_numbers() {
    use std::collections::BTreeMap;
    assert!(serde_json::from_str::<BTreeMap<NetId, u8>>(r#"{"":1}"#).is_err());
    let keys = BTreeMap::from([
        (NetId::new(" A ").unwrap(), 1),
        (NetId::new("A").unwrap(), 2),
    ]);
    let json = serde_json::to_string(&keys).unwrap();
    assert_eq!(
        serde_json::from_str::<BTreeMap<NetId, u8>>(&json).unwrap(),
        keys
    );
    for sequence in [0, u64::MAX] {
        let mut doc = fixture();
        doc.design_revision = hypercircuit::DesignRevision::new(sequence);
        let history = hypercircuit::DesignHistory::new(doc).unwrap();
        let loaded =
            hypercircuit::DesignHistory::from_json(&history.to_json_pretty().unwrap()).unwrap();
        assert_eq!(loaded.document().design_revision.value(), sequence);
        let event: hypercircuit::CircuitEventId =
            serde_json::from_value(serde_json::json!(sequence)).unwrap();
        let draw: hypercircuit::RandomDrawId =
            serde_json::from_value(serde_json::json!(sequence)).unwrap();
        assert_eq!(event.get(), sequence);
        assert_eq!(draw.get(), sequence);
    }
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Keep the first occurrence from being overwritten, including escaped names in nested maps.
#[test]
fn guard_duplicate_fields_are_rejected_before_migration() {
    let json = serde_json::to_string(&fixture()).unwrap();
    for duplicate in [
        json.replacen(r#""version":"#, r#""version":7,"version":"#, 1),
        json.replacen(
            r#""is_ground":"#,
            r#""is_gr\u006fund":true,"is_ground":"#,
            1,
        ),
        json.replacen(r#""x":"#, r#""x":null,"x":"#, 1),
    ] {
        assert_ne!(json, duplicate);
        assert!(matches!(SemanticDocument::from_json_migrating(&duplicate),
            Err(SemanticInterchangeError::Json(message)) if message.contains("duplicate")));
    }
}

/// Editor history must not discard a repeated document field before decoding the inner document.
#[test]
fn guard_history_rejects_duplicate_circuit_fields() {
    let history = hypercircuit::DesignHistory::new(fixture()).unwrap();
    let json = serde_json::to_string(&history).unwrap();
    let duplicate = json.replacen(r#""circuit":"#, r#""circuit":null,"circuit":"#, 1);
    assert_ne!(duplicate, json);
    assert!(matches!(hypercircuit::DesignHistory::from_json(&duplicate),
        Err(hypercircuit::DesignHistoryError::Json(message)) if message.contains("duplicate")));
}

/// Exact line and point records must not silently ignore arc controls or a third coordinate.
#[test]
fn guard_curve_payload_must_match_the_selected_family() {
    let mut wire = serde_json::to_value(fixture()).unwrap();
    wire["pcb"]["outline"]["exterior"][0]["radius"] = serde_json::json!(1);
    assert!(SemanticDocument::from_json(&wire.to_string()).is_err());
    let mut wire = serde_json::to_value(fixture()).unwrap();
    wire["pcb"]["outline"]["exterior"][0]["start"]["z"] = serde_json::json!(1);
    assert!(SemanticDocument::from_json(&wire.to_string()).is_err());
}

/// One failed strict proof and a proved invalid bound must remain distinguishable.
#[test]
fn guard_transient_ambiguity_is_not_a_proved_invalid_policy() {
    let reject = |stop_time| {
        fixture()
            .with_transient_run(TransientRunPolicy {
                stop_time,
                ..Default::default()
            })
            .unwrap_err()
    };
    assert_eq!(
        reject(Real::zero()),
        SemanticInterchangeError::InvalidTransientRun
    );
    assert_eq!(
        reject(symbolic::symbolic_zero()),
        SemanticInterchangeError::IndeterminateTransientRun
    );
}

/// Repeated nets lose their identity if errors carry only a count.
#[test]
fn guard_circuit_validation_retains_the_offending_net() {
    let reject = |name| {
        let mut doc = fixture();
        let net = Net {
            id: NetId::new(name).unwrap(),
            is_ground: false,
        };
        doc.circuit.nets.extend([net.clone(), net]);
        doc.to_json_pretty().unwrap_err()
    };
    for name in ["A", "B"] {
        assert_eq!(
            reject(name),
            SemanticInterchangeError::InvalidCircuit {
                issues: vec![hypercircuit::CircuitValidationIssue::DuplicateNet(
                    NetId::new(name).unwrap()
                )]
            }
        );
    }
}

/// Keep both the local event address and the exact reason why scheduling was rejected.
#[test]
fn guard_event_admission_retains_address_and_scheduling_failures() {
    use std::error::Error;
    let event = CircuitEventRequest {
        time: Real::zero(),
        phase: CircuitEventPhase::Stimulus,
        source: None,
        target: CircuitEventTarget::Net(NetId::new("missing").unwrap()),
        kind: CircuitEventKind::Behavioral {
            kind: " ".into(),
            fields: Default::default(),
        },
        cause: CircuitEventCause::Authored {
            provenance: "bench".into(),
        },
    };
    let error = fixture().with_event_trace(vec![event]).unwrap_err();
    let agenda = hypercircuit::CircuitEventAgendaError::EmptyRetainedText {
        field: "kind.behavioral.kind".into(),
    };
    assert_eq!(error.source().unwrap().downcast_ref(), Some(&agenda));
    assert_eq!(
        error,
        SemanticInterchangeError::InvalidEventTrace {
            issues: vec![(
                0,
                hypercircuit::CircuitEventValidationIssue::UnknownNet(
                    NetId::new("missing").unwrap()
                )
            )],
            agenda: Some(agenda)
        }
    );
}

/// An old history still needs to retain the semantic reason an embedded board failed.
#[test]
fn guard_old_history_preserves_nested_validation() {
    let mut wire =
        serde_json::to_value(hypercircuit::DesignHistory::new(fixture()).unwrap()).unwrap();
    wire["version"] = serde_json::json!(14);
    wire["document"]["pcb"]["outline"]["exterior"] = serde_json::json!([]);
    use std::error::Error;
    let error = hypercircuit::DesignHistory::from_json(&wire.to_string()).unwrap_err();
    let expected = SemanticInterchangeError::InvalidPcb {
        issues: vec![hypercircuit::LayoutValidationIssue::InvalidBoardContour],
    };
    assert_eq!(error.source().unwrap().downcast_ref(), Some(&expected));
    assert_eq!(
        error,
        hypercircuit::DesignHistoryError::InvalidDocument(expected)
    );
}

/// Legacy inputs can have all symbol keys and still have an ill-typed identity.
#[test]
fn guard_malformed_history_symbol_is_a_decode_error() {
    let mut wire =
        serde_json::to_value(hypercircuit::DesignHistory::new(fixture()).unwrap()).unwrap();
    wire["version"] = serde_json::json!(14);
    wire["undo"] = serde_json::json!([{"forward":{"edits":[{"InsertSchematicSymbol":{"symbol":{
        "id": 5, "instance":"absent", "unit":1, "position":{}, "quarter_turns":0,
        "body_width":0, "body_height":0, "pins":[]
    }}}]}}]);
    assert!(matches!(
        hypercircuit::DesignHistory::from_json(&wire.to_string()),
        Err(hypercircuit::DesignHistoryError::Json(_))
    ));
}

/// Recover the pre-library representation of a one-pin schematic symbol.
fn version_nineteen_symbol() -> serde_json::Value {
    let net = NetId::new("signal").unwrap();
    let model = DeviceModelId::new("buffer").unwrap();
    let pin = PinRef::new("A").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("legacy-symbol").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Custom("buffer".into()),
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind: PinElectricalKind::Input,
            optional: false,
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("U1").unwrap(),
        component: ComponentId::new("U1").unwrap(),
        part: None,
        model: model.clone(),
        pins: vec![PinBinding {
            pin: pin.clone(),
            net,
        }],
        parameters: Vec::new(),
    });
    let definition = SchematicSymbolDefinitionId::new("buffer-symbol").unwrap();
    let document = SemanticDocument::new(
        circuit,
        Some(SchematicLayout {
            symbol_definitions: vec![SchematicSymbolDefinition {
                id: definition.clone(),
                model,
                name: "Buffer".into(),
                units: vec![SchematicSymbolUnit {
                    unit: 1,
                    body_width: Real::from(10),
                    body_height: Real::from(8),
                    pins: vec![SchematicPinPlacement {
                        pin,
                        position: SchematicPoint::new(Real::from(-6), Real::zero()),
                        side: SchematicPinSide::Left,
                    }],
                    graphics: Vec::new(),
                }],
            }],
            symbols: vec![SchematicSymbol {
                id: SchematicSymbolId::new("U1:A").unwrap(),
                instance: CircuitInstanceId::new("U1").unwrap(),
                definition,
                unit: 1,
                position: SchematicPoint::new(Real::zero(), Real::zero()),
                quarter_turns: 0,
            }],
            ..SchematicLayout::default()
        }),
    )
    .unwrap();
    let mut value = serde_json::to_value(document).unwrap();
    let unit = value["schematic"]["symbol_definitions"][0]["units"][0].clone();
    let symbol = value["schematic"]["symbols"][0].as_object_mut().unwrap();
    symbol.remove("definition");
    symbol.insert("body_width".into(), unit["body_width"].clone());
    symbol.insert("body_height".into(), unit["body_height"].clone());
    symbol.insert("pins".into(), unit["pins"].clone());
    value["schematic"]
        .as_object_mut()
        .unwrap()
        .remove("symbol_definitions");
    value["version"] = serde_json::Value::from(19);

    value
}

/// The implicit first unit must apply to the placement as well as to its new definition.
#[test]
fn guard_legacy_unit_defaults_on_both_sides() {
    let mut wire = version_nineteen_symbol();
    wire["schematic"]["symbols"][0]
        .as_object_mut()
        .unwrap()
        .remove("unit");
    let document = SemanticDocument::from_json(&wire.to_string()).unwrap();
    let schematic = document.schematic.unwrap();
    assert_eq!(schematic.symbols[0].unit, 1);
    assert_eq!(schematic.symbol_definitions[0].units[0].unit, 1);
}

/// An explicit reference cannot be overwritten by an inferred symbol definition.
#[test]
fn guard_legacy_symbol_cannot_override_selected_definition() {
    let mut wire = version_nineteen_symbol();
    wire["schematic"]["symbols"][0]["definition"] = serde_json::json!("other");
    assert!(SemanticDocument::from_json(&wire.to_string()).is_err());
}

/// A second source of model intent cannot erase a retained legacy handle.
#[test]
fn guard_model_migration_cannot_discard_a_handle() {
    let mut wire = serde_json::to_value(fixture()).unwrap();
    wire["version"] = serde_json::json!(20);
    let outline: Vec<_> = wire["pcb"]["outline"]["exterior"]
        .as_array()
        .unwrap()
        .iter()
        .map(|edge| edge["start"].clone())
        .collect();
    let pattern = &mut wire["pcb"]["land_patterns"][0];
    pattern["body"] = serde_json::json!({
        "outline": outline, "height": Real::one(), "standoff": Real::one(),
        "model_handle": "models/part.STP"
    });
    assert!(SemanticDocument::from_json(&wire.to_string()).is_err());
    wire["pcb"]["land_patterns"][0]
        .as_object_mut()
        .unwrap()
        .remove("models");
    let loaded = SemanticDocument::from_json(&wire.to_string()).unwrap();
    let model = &loaded.pcb.as_ref().unwrap().land_patterns[0].models[0];
    assert_eq!(model.uri, "models/part.STP");
    assert_eq!(model.format, hypercircuit::Pcb3dModelFormat::Step);
    assert_eq!(model.transform.offset_z, Real::one());
    assert_eq!(model.transform.scale_y, Real::one());
}

/// An extension map can legally use every old symbol field as an unrelated event key.
#[test]
fn guard_history_does_not_infer_symbols_from_event_fields() {
    let fields = [
        "id",
        "instance",
        "unit",
        "position",
        "quarter_turns",
        "body_width",
        "body_height",
        "pins",
    ]
    .into_iter()
    .map(|key| (key.into(), hypercircuit::CircuitEventValue::Integer(-1)))
    .collect();
    let document = fixture()
        .with_event_trace(vec![CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::Stimulus,
            source: None,
            target: CircuitEventTarget::External("sink".into()),
            kind: CircuitEventKind::Behavioral {
                kind: "draw".into(),
                fields,
            },
            cause: CircuitEventCause::Authored {
                provenance: "scope".into(),
            },
        }])
        .unwrap();
    let mut wire =
        serde_json::to_value(hypercircuit::DesignHistory::new(document.clone()).unwrap()).unwrap();
    wire["version"] = serde_json::json!(14);
    assert_eq!(
        hypercircuit::DesignHistory::from_json(&wire.to_string())
            .unwrap()
            .into_document(),
        document
    );
}

/// Earlier and later states of one symbol can have different embedded drawings.
/// Check the selected definition after each inverse, save, reload and forward replay.
#[test]
fn guard_history_keeps_both_drawings_across_undo_and_redo() {
    use hypercircuit::{DesignEdit, DesignEditBatch, DesignEditId, DesignHistory};
    let legacy = version_nineteen_symbol();
    let document = SemanticDocument::from_json(&legacy.to_string()).unwrap();
    let symbol = document.schematic.as_ref().unwrap().symbols[0].clone();
    let mut history = DesignHistory::new(document).unwrap();
    history
        .commit(DesignEditBatch {
            id: DesignEditId::new("resize").unwrap(),
            expected_revision: Default::default(),
            editor: "designer".into(),
            edits: vec![DesignEdit::SetSchematicSymbolDefinition {
                symbol: Box::new(symbol),
            }],
        })
        .unwrap();
    let mut wire = serde_json::to_value(history).unwrap();
    wire["version"] = serde_json::json!(14);
    let symbol = &legacy["schematic"]["symbols"][0];
    let mut earlier = symbol.clone();
    earlier["body_width"] = serde_json::json!(Real::from(7));
    wire["document"]["schematic"] = legacy["schematic"].clone();
    wire["document"]["version"] = serde_json::json!(19);
    wire["undo"][0]["forward"]["edits"][0]["SetSchematicSymbolDefinition"]["symbol"] =
        symbol.clone();
    wire["undo"][0]["inverse"]["edits"][0]["SetSchematicSymbolDefinition"]["symbol"] = earlier;
    let width = |h: &DesignHistory| {
        let drawing = h.document().schematic.as_ref().unwrap();
        let chosen = &drawing.symbols[0].definition;
        drawing
            .symbol_definitions
            .iter()
            .find(|d| &d.id == chosen)
            .unwrap()
            .units[0]
            .body_width
            .clone()
    };
    let mut history = DesignHistory::from_json(&wire.to_string()).unwrap();
    assert_eq!(width(&history), Real::from(10));
    history.undo().unwrap();
    assert_eq!(width(&history), Real::from(7));
    let mut restored = DesignHistory::from_json(&history.to_json_pretty().unwrap()).unwrap();
    restored.redo().unwrap();
    assert_eq!(width(&restored), Real::from(10));
}

/// The native wire has no certainty field. Refuse a terminal incidence
/// decision before its circle could be mistaken for a strictly replayable arc.
#[test]
fn guard_qualified_arc_evidence_cannot_vanish_on_write() {
    use hypercircuit::{BoardContour, PcbRoute, RouteId};
    use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment};
    let mut document = fixture();
    let start = Point2::new(Real::from(5), Real::zero());
    let end = Point2::new(symbolic::symbolic_zero(), Real::from(5));
    let arc = ExplicitCircularArc::new(
        Point2::new(Real::zero(), Real::zero()),
        Real::from(5),
        start.clone(),
        end.clone(),
        ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let facts = arc.facts();
    assert!(!facts.has_certified_endpoints());
    let original = [
        facts.start_incidence,
        facts.end_incidence,
        facts.chord_order,
    ];
    let check = |doc: &SemanticDocument, location: &str| {
        let error = SemanticInterchangeError::UncertifiedArc {
            path: location.into(),
            receipts: Box::new(original),
        };
        assert_eq!(doc.validate(), Err(error.clone()));
        assert_eq!(doc.to_json_pretty(), Err(error));
        assert!(
            serde_json::to_string(doc)
                .unwrap_err()
                .to_string()
                .contains("uncertified circular arc")
        );
    };
    let route = PcbRoute {
        id: RouteId::new("qualified").unwrap(),
        net: NetId::new("signal").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![arc.clone().into()],
    };
    document.pcb.as_mut().unwrap().routes.push(route);
    check(&document, "/pcb/routes/0/segments/0");
    document.pcb.as_mut().unwrap().routes.clear();
    let close = LinePathSegment::new(end, start, hyperlimit::PredicatePolicy::STRICT).unwrap();
    let contour = BoardContour::from_segments(vec![arc.into(), close.into()]);
    assert!(contour.is_valid());
    document
        .pcb
        .as_mut()
        .unwrap()
        .outline
        .cutouts
        .push(contour.clone());
    check(&document, "/pcb/outline/cutouts/0/0");
    document.pcb.as_mut().unwrap().outline = BoardOutline {
        exterior: contour,
        cutouts: vec![],
    };
    check(&document, "/pcb/outline/exterior/0");
}

/// A certified arc built under either policy has one replayable native shape.
/// Inspect the selected sweep and controls separately from deterministic bytes.
#[test]
fn certified_mixed_spans_share_the_same_route_and_contour_encoding() {
    use hypercircuit::{BoardContour, PcbRoute, PcbRouteSegment, RouteId};
    use hyperlimit::PredicatePolicy;
    use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment};
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    let p = |x, y| Point2::new(Real::from(x), Real::from(y));
    for direction in [ArcDirection::Cw, ArcDirection::Ccw] {
        let mut previous = None;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let arc = ExplicitCircularArc::new(
                p(10, 10),
                5.into(),
                p(15, 10),
                p(10, 15),
                direction,
                policy,
            )
            .unwrap();
            let cubic = CubicBezier::new(p(10, 15), p(9, 14), p(8, 13), p(10, 10));
            let line = LinePathSegment::new(p(10, 10), p(15, 10), policy).unwrap();
            let mut doc = fixture();
            let pcb = doc.pcb.as_mut().unwrap();
            pcb.outline.exterior = BoardContour::from_segments(vec![
                arc.clone().into(),
                cubic.clone().into(),
                line.clone().into(),
            ]);
            pcb.routes.push(PcbRoute {
                id: RouteId::new("loop").unwrap(),
                net: NetId::new("signal").unwrap(),
                layer: TraceLayer(0),
                width: Real::one(),
                segments: vec![arc.into(), cubic.into(), line.into()],
            });
            let bytes = doc.to_json_pretty().unwrap();
            if let Some(original) = previous.replace(bytes.clone()) {
                assert_eq!(bytes, original);
            }
            let mut tree: serde_json::Value = serde_json::from_str(&bytes).unwrap();
            assert_eq!(
                tree["pcb"]["outline"]["exterior"],
                tree["pcb"]["routes"][0]["segments"]
            );
            let decoded = SemanticDocument::from_json(&bytes).unwrap();
            assert_eq!(decoded.to_json_pretty().unwrap(), bytes);
            let route = &decoded.pcb.as_ref().unwrap().routes[0];
            let [
                PcbRouteSegment::CircularArc(a),
                PcbRouteSegment::CubicBezier(b),
                PcbRouteSegment::Line(l),
            ] = route.segments.as_slice()
            else {
                panic!("primitive family or traversal order changed");
            };
            assert_eq!(a.direction(), direction);
            assert_eq!(a.center(), &p(10, 10));
            assert_eq!(a.radius(), &Real::from(5));
            assert!(a.facts().has_certified_endpoints());
            assert_eq!(a.end(), b.start());
            assert_eq!(b.control0(), &p(9, 14));
            assert_eq!(b.control1(), &p(8, 13));
            assert_eq!(b.end(), l.start());
            assert_eq!(l.end(), a.start());
            tree["pcb"]["routes"][0]["segments"][0]["radius"] = serde_json::json!(Real::from(4));
            assert!(matches!(SemanticDocument::from_json(&tree.to_string()),
                Err(SemanticInterchangeError::Json(message)) if message.contains("StartPointOffCircle")));
        }
    }
    #[cfg(feature = "dispatch-trace")]
    {
        // The original route and contour codecs used the same strict sign
        // path for both sweeps, both policies and the rejected radius.
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            48
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}
