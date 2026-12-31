//! Exercise typed design edits through retained circuit, schematic and board consumers.

#![cfg(feature = "layout")]

use std::collections::BTreeMap;

use hypercircuit::{
    AuthoringAction, AuthoringTarget, BoardOutline, BoardSide, BusSliceOrder,
    CircuitValidationIssue, Design, DesignBuildError, DesignValidationIssue, DifferentialPairRule,
    DiodeNewtonPolicy, DiodeNewtonStatus, Footprint, Keepout, KeepoutScope, KiCadExportOptions,
    KiCadSchematicExportOptions, KiCadSchematicImportReport, LengthTuningRule, MnaUnknown,
    MosfetNewtonPolicy, MosfetNewtonStatus, NetClassRule, NetHandle, NetId, PartDefinition,
    PartInstance, PartSymbolUnit, PcbStackup, PhaseTuningGroupRule, PhaseTuningStatus,
    PlacementAnchor, PlacementConstraint, PlacementConstraintId, PlacementConstraintKind,
    PlacementResolutionIssue, PlacementRule, PortDirection, PortSignalType, RailKind, Real, Route,
    RoutingProblemReport, SchematicPinSide, SchematicPoint, SchematicSvgOptions, SourceWaveform,
    SourceWaveformPoint, Symbol, SymbolPin, SymbolUnitPlacement, TransientAdaptation,
    TransientPolicy, TransientRunPolicy, TransientRunStatus, Via, ViaMaskIntent, ViaStyleRule,
    Zone, parts, pin,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Lift integral board coordinates without a floating-point conversion.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Share one model, symbol and footprint while lowering each resistor’s own conductance.
#[test]
fn reusable_part_definition_lowers_library_records_once_for_many_instances() {
    let mut design = Design::new(
        "reusable-parts",
        BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let common = design.ground("GND").unwrap();
    let symbol_unit = PartSymbolUnit::new(1, Real::from(6), Real::from(3))
        .pin(SymbolPin::new(
            "1",
            SchematicPoint::new(Real::from(-4), Real::zero()),
            SchematicPinSide::Left,
        ))
        .pin(SymbolPin::new(
            "2",
            SchematicPoint::new(Real::from(4), Real::zero()),
            SchematicPinSide::Right,
        ))
        .rectangular_body(Real::one())
        .unwrap();
    let resistor = design
        .define_part(
            PartDefinition::new("resistor-0603", "0603 resistor")
                .model_kind(hypercircuit::DeviceModelKind::Resistor)
                .part_ref("hyperparts:resistor-0603")
                .pin(pin("1").pad("1"))
                .pin(pin("2").pad("2"))
                .symbol_name("R")
                .symbol_unit(symbol_unit)
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    Real::from(2),
                    vec![TraceLayer(0)],
                )),
        )
        .unwrap();
    let first = design
        .instantiate(
            &resistor,
            PartInstance::new("R1")
                .parameter("resistance", Real::from(1_000), "ohm")
                .symbol(SymbolUnitPlacement::new(
                    1,
                    SchematicPoint::new(Real::from(4), Real::from(3)),
                ))
                .at(point(5, 5)),
        )
        .unwrap();
    let second = design
        .instantiate(
            &resistor,
            PartInstance::new("R2")
                .parameter("resistance", Real::from(2_000), "ohm")
                .symbol(SymbolUnitPlacement::new(
                    1,
                    SchematicPoint::new(Real::from(14), Real::from(3)),
                ))
                .at(point(12, 5)),
        )
        .unwrap();
    design
        .connect(
            &common,
            [
                first.pin("1").unwrap(),
                first.pin("2").unwrap(),
                second.pin("1").unwrap(),
                second.pin("2").unwrap(),
            ],
        )
        .unwrap();

    assert_eq!(resistor.model_id().as_str(), "resistor-0603.model");
    assert_eq!(
        resistor
            .symbol_definition_id()
            .expect("symbol definition")
            .as_str(),
        "resistor-0603.symbol"
    );
    assert_eq!(
        resistor.land_pattern_id().expect("land pattern").as_str(),
        "resistor-0603.footprint"
    );
    let checked = design.finish().unwrap();
    assert_eq!(checked.circuit.device_models.len(), 1);
    assert_eq!(checked.circuit.instances.len(), 2);
    assert!(
        checked
            .circuit
            .instances
            .iter()
            .all(|instance| instance.model.as_str() == "resistor-0603.model")
    );
    assert_eq!(checked.schematic.symbol_definitions.len(), 1);
    assert_eq!(checked.schematic.symbols.len(), 2);
    assert_eq!(checked.layout.land_patterns.len(), 1);
    assert_eq!(checked.layout.placements.len(), 2);
    let kicad = checked
        .schematic
        .export_kicad_schematic(&checked.circuit, KiCadSchematicExportOptions::default())
        .unwrap();
    assert_eq!(kicad.symbols.len(), 2);
    assert_eq!(kicad.symbols[0].library_id, kicad.symbols[1].library_id);
    let imported =
        KiCadSchematicImportReport::from_str(&kicad.schematic, &checked.circuit).unwrap();
    assert_eq!(
        imported.layout.symbol_definitions,
        checked.schematic.symbol_definitions
    );
    #[cfg(feature = "interchange")]
    {
        let document = hypercircuit::SemanticDocument::new(
            checked.circuit.clone(),
            Some(checked.schematic.clone()),
        )
        .unwrap()
        .with_pcb(checked.layout.clone())
        .unwrap();
        let json = document.to_json_pretty().unwrap();
        assert_eq!(
            hypercircuit::SemanticDocument::from_json(&json).unwrap(),
            document
        );
    }
    let lowered = checked.circuit.lower_linear_devices();
    assert!(lowered.issues.is_empty());
    assert_eq!(
        lowered.stamps.len(),
        2,
        "instance parameters override one shared executable model"
    );
    for (stamp, resistance) in lowered.stamps.iter().zip([1_000, 2_000]) {
        let hypercircuit::LinearStamp::Conductance { conductance, .. } = stamp else {
            panic!("expected resistor conductance");
        };
        assert_eq!(conductance.clone() * Real::from(resistance), Real::one());
    }
}

/// Follow a five-volt design through simulation, schematic rendering, copper and KiCad export.
#[test]
fn fluent_design_lowers_to_checked_simulation_and_layout_intent() {
    let mut design = Design::new(
        "fluent-divider",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::two_layer(
            (Real::from(35) / Real::from(1_000)).unwrap(),
            (Real::from(153) / Real::from(100)).unwrap(),
            Some("hyperphysics:copper".into()),
            Some("hyperphysics:FR4".into()),
        ),
    )
    .unwrap();
    let supply = design
        .rail(
            "VCC",
            Some(Real::from(5)),
            Some(Real::one()),
            RailKind::Power,
        )
        .unwrap();
    let ground = design.ground("GND").unwrap();
    let source = design
        .add(
            parts::voltage_source("V1", Real::from(5)).symbol(
                Symbol::new(
                    SchematicPoint::new(Real::from(2), Real::from(2)),
                    Real::from(4),
                    Real::from(3),
                )
                .pin(SymbolPin::new(
                    "pos",
                    SchematicPoint::new(Real::from(2), Real::zero()),
                    SchematicPinSide::Right,
                ))
                .pin(SymbolPin::new(
                    "neg",
                    SchematicPoint::new(Real::from(-2), Real::zero()),
                    SchematicPinSide::Left,
                )),
            ),
        )
        .unwrap();
    let resistor = design
        .add(
            parts::resistor("R1", Real::from(1_000))
                .symbol(Symbol::two_pin_horizontal(
                    SchematicPoint::new(Real::from(10), Real::from(2)),
                    Real::from(2),
                    Real::from(3),
                    Real::from(2),
                ))
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    Real::from(2),
                    vec![TraceLayer(0)],
                ))
                .at(point(10, 6)),
        )
        .unwrap();
    design
        .connect(
            &supply,
            [source.pin("pos").unwrap(), resistor.pin("1").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &ground,
            [source.pin("neg").unwrap(), resistor.pin("2").unwrap()],
        )
        .unwrap();

    let checked = design.finish().unwrap();
    assert_eq!(checked.circuit.nets.len(), 2);
    assert_eq!(checked.circuit.instances.len(), 2);
    assert_eq!(checked.schematic.symbols.len(), 2);
    assert_eq!(checked.schematic.wires.len(), 2);
    assert!(checked.schematic.validate(&checked.circuit).is_valid());
    assert!(
        checked
            .schematic
            .to_svg(&checked.circuit, SchematicSvgOptions::default())
            .unwrap()
            .svg
            .contains("R1")
    );
    assert_eq!(checked.layout.land_patterns.len(), 1);
    assert_eq!(checked.layout.placements.len(), 1);
    assert_eq!(checked.layout.land_patterns[0].pin_map.len(), 2);
    assert!(checked.source_map.traces.iter().any(|trace| {
        trace.action == AuthoringAction::Connect
            && matches!(
                &trace.target,
                AuthoringTarget::Connection { instance, pin }
                    if instance.as_str() == "R1" && pin.as_str() == "1"
            )
    }));
    let lowering = checked.circuit.lower_linear_devices();
    assert!(lowering.issues.is_empty());
    assert_eq!(lowering.stamps.len(), 2);
    let routing = RoutingProblemReport::from_layout(&checked.circuit, &checked.layout).unwrap();
    assert!(routing.omissions.is_empty());
    let kicad = checked
        .layout
        .export_kicad(&checked.circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(kicad.board.contains("(property \"Reference\" \"R1\")"));
}

/// Reject a duplicate pin batch without partial wiring and diagnose missing physical declarations.
#[test]
fn connection_batches_are_atomic_and_part_physical_requirements_fail_early() {
    let mut design = Design::new(
        "authoring-errors",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let signal = design.signal("SIGNAL").unwrap();
    let resistor = design.add(parts::resistor("R1", Real::from(100))).unwrap();
    let pin = resistor.pin("1").unwrap();
    assert!(matches!(
        design.connect(&signal, [pin.clone(), pin]),
        Err(DesignBuildError::DuplicateConnection { .. })
    ));
    assert!(design.circuit().instances[0].pins.is_empty());

    let missing_placement = parts::resistor("R2", Real::from(100)).footprint(
        Footprint::two_pad_smd(Real::one(), Real::one(), Real::one(), vec![TraceLayer(0)]),
    );
    assert!(matches!(
        design.add(missing_placement),
        Err(DesignBuildError::MissingPlacement(instance)) if instance == "R2"
    ));
    assert_eq!(design.circuit().instances.len(), 1);
    assert!(
        design
            .circuit()
            .device_models
            .iter()
            .all(|model| model.id.as_str() != "R2.model")
    );

    let incomplete_symbol = parts::resistor("R3", Real::from(100)).symbol(
        Symbol::new(
            SchematicPoint::new(Real::zero(), Real::zero()),
            Real::from(3),
            Real::from(2),
        )
        .pin(SymbolPin::new(
            "1",
            SchematicPoint::new(Real::from(-2), Real::zero()),
            SchematicPinSide::Left,
        )),
    );
    assert!(matches!(
        design.add(incomplete_symbol),
        Err(DesignBuildError::MissingSymbolPin { instance, pin })
            if instance == "R3" && pin == "2"
    ));
    assert!(
        design
            .schematic()
            .symbols
            .iter()
            .all(|symbol| symbol.instance.as_str() != "R3")
    );
}

/// Reject handles from an independent design even when local names agree.
#[test]
fn typed_handles_cannot_cross_design_boundaries() {
    let mut left = Design::new(
        "left",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let mut right = Design::new(
        "left",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let left_net = left.signal("SIGNAL").unwrap();
    let right_net = right.signal("SIGNAL").unwrap();
    let left_resistor = left.add(parts::resistor("R1", Real::from(100))).unwrap();
    let right_resistor = right.add(parts::resistor("R1", Real::from(100))).unwrap();

    assert_eq!(
        left.connect(&right_net, [left_resistor.pin("1").unwrap()]),
        Err(DesignBuildError::ForeignHandle)
    );
    assert_eq!(
        left.connect(&left_net, [right_resistor.pin("1").unwrap()]),
        Err(DesignBuildError::ForeignHandle)
    );
    assert!(left.circuit().instances[0].pins.is_empty());
}

/// Attribute missing connections to the original declaration and subsequent direct edits.
#[test]
fn structural_diagnostics_point_back_to_part_and_escape_hatch_call_sites() {
    let mut design = Design::new(
        "source-aware",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let signal = design.signal("SIGNAL").unwrap();
    let declaration_line = line!() + 1;
    let resistor = design.add(parts::resistor("R1", Real::from(100))).unwrap();
    design
        .connect(&signal, [resistor.pin("1").unwrap()])
        .unwrap();

    let report = design.check();
    let missing_pin = report
        .diagnostics
        .iter()
        .find(|diagnostic| {
            matches!(
                &diagnostic.issue,
                DesignValidationIssue::Circuit(
                    CircuitValidationIssue::MissingRequiredInstancePin { instance, pin }
                ) if instance.as_str() == "R1" && pin.as_str() == "2"
            )
        })
        .expect("unconnected required pin must be diagnosed");
    assert!(missing_pin.sources.iter().any(|source| {
        source.file.ends_with("tests/authoring.rs") && source.line == declaration_line
    }));

    let mutation_line = line!() + 1;
    design.circuit_mut().instances[0].pins.clear();
    let report = design.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Circuit(
                CircuitValidationIssue::MissingRequiredInstancePin { instance, .. }
            ) if instance.as_str() == "R1"
        ) && diagnostic.sources.iter().any(|source| {
            source.file.ends_with("tests/authoring.rs") && source.line == mutation_line
        })
    }));
}

#[cfg(feature = "interchange")]
/// Round-trip declaration locations as JSON independently of the circuit document.
#[test]
fn authoring_source_map_round_trips_independently_of_semantic_ir() {
    let design = Design::new(
        "source-map-json",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let json = serde_json::to_string(design.source_map()).unwrap();
    let decoded: hypercircuit::DesignSourceMap = serde_json::from_str(&json).unwrap();
    assert_eq!(&decoded, design.source_map());
}

/// Chain visible pins across successive edits and locate the edit that invalidated the symbol.
#[test]
fn incremental_connections_chain_visible_symbols_and_report_schematic_mutations() {
    let mut design = Design::new(
        "incremental-schematic",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let signal = design.signal("SIGNAL").unwrap();
    let ground = design.ground("GND").unwrap();
    let mut resistors = Vec::new();
    for index in 0..3 {
        resistors.push(
            design
                .add(
                    parts::resistor(format!("R{}", index + 1), Real::from(100)).symbol(
                        Symbol::two_pin_horizontal(
                            SchematicPoint::new(Real::from(index * 6), Real::zero()),
                            Real::from(2),
                            Real::from(3),
                            Real::from(2),
                        ),
                    ),
                )
                .unwrap(),
        );
    }
    for resistor in &resistors {
        design
            .connect(&signal, [resistor.pin("1").unwrap()])
            .unwrap();
    }
    design
        .connect(
            &ground,
            resistors.iter().map(|resistor| resistor.pin("2").unwrap()),
        )
        .unwrap();
    assert_eq!(design.schematic().wires.len(), 4);
    assert!(design.check().is_valid());

    let mutation_line = line!() + 1;
    design.schematic_mut().symbol_definitions[0].units[0].body_width = Real::zero();
    let report = design.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Schematic(
                hypercircuit::SchematicValidationIssue::InvalidSymbolUnitBody { .. }
            )
        ) && diagnostic.sources.iter().any(|source| {
            source.file.ends_with("tests/authoring.rs") && source.line == mutation_line
        })
    }));
}

/// Check retained diode replay and the exact transistor operating point after fluent lowering.
#[test]
fn fluent_nonlinear_parts_extract_and_execute_retained_device_laws() {
    let mut diode_design = Design::new(
        "fluent-diode",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let supply = diode_design.signal("SUPPLY").unwrap();
    let output = diode_design.signal("OUT").unwrap();
    let ground = diode_design.ground("GND").unwrap();
    let voltage = diode_design
        .add(parts::voltage_source("V1", Real::one()))
        .unwrap();
    let resistor = diode_design
        .add(parts::resistor("R1", Real::one()))
        .unwrap();
    let diode = diode_design
        .add(parts::diode(
            "D1",
            (Real::one() / Real::from(10)).unwrap(),
            (Real::one() / Real::from(2)).unwrap(),
        ))
        .unwrap();
    diode_design
        .connect(
            &supply,
            [voltage.pin("pos").unwrap(), resistor.pin("1").unwrap()],
        )
        .unwrap();
    diode_design
        .connect(
            &output,
            [resistor.pin("2").unwrap(), diode.pin("A").unwrap()],
        )
        .unwrap();
    diode_design
        .connect(
            &ground,
            [voltage.pin("neg").unwrap(), diode.pin("K").unwrap()],
        )
        .unwrap();
    let diode_circuit = diode_design.finish().unwrap().circuit;
    assert_eq!(diode_circuit.shockley_diodes().unwrap().len(), 1);
    let diode_report = diode_circuit
        .solve_diode_dc(&DiodeNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    assert_eq!(diode_report.status, DiodeNewtonStatus::Converged);
    assert!(diode_report.replay.accepted);

    let mut mosfet_design = Design::new(
        "fluent-mosfet",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let vdd = mosfet_design.signal("VDD").unwrap();
    let gate = mosfet_design.signal("GATE").unwrap();
    let drain = mosfet_design.signal("DRAIN").unwrap();
    let ground = mosfet_design.ground("GND").unwrap();
    let supply = mosfet_design
        .add(parts::voltage_source("VDD1", Real::from(5)))
        .unwrap();
    let gate_source = mosfet_design
        .add(parts::voltage_source("VG1", Real::from(2)))
        .unwrap();
    let load = mosfet_design
        .add(parts::resistor("R1", Real::one()))
        .unwrap();
    let transistor = mosfet_design
        .add(parts::nmos("M1", Real::one(), Real::one()))
        .unwrap();
    mosfet_design
        .connect(&vdd, [supply.pin("pos").unwrap(), load.pin("1").unwrap()])
        .unwrap();
    mosfet_design
        .connect(
            &gate,
            [
                gate_source.pin("pos").unwrap(),
                transistor.pin("G").unwrap(),
            ],
        )
        .unwrap();
    mosfet_design
        .connect(
            &drain,
            [load.pin("2").unwrap(), transistor.pin("D").unwrap()],
        )
        .unwrap();
    mosfet_design
        .connect(
            &ground,
            [
                supply.pin("neg").unwrap(),
                gate_source.pin("neg").unwrap(),
                transistor.pin("S").unwrap(),
            ],
        )
        .unwrap();
    let mosfet_circuit = mosfet_design.finish().unwrap().circuit;
    assert_eq!(mosfet_circuit.square_law_mosfets().unwrap().len(), 1);
    let mosfet_report = mosfet_circuit
        .solve_mosfet_dc(&MosfetNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    assert_eq!(mosfet_report.status, MosfetNewtonStatus::Converged);
    assert!(mosfet_report.replay.exact_zero);
    assert_eq!(
        mosfet_report
            .net_voltage(&NetId::new("DRAIN").unwrap())
            .unwrap(),
        &(Real::from(9) / Real::from(2)).unwrap()
    );
}

/// Check piecewise-linear samples at unequal steps and attribute malformed source timing.
#[test]
fn fluent_source_waveforms_drive_exact_transient_runs_and_reject_misuse() {
    let mut design = Design::new(
        "fluent-transient",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap()
    .transient_policy(TransientPolicy::GearBdf { order: 1 })
    .adapter_policy(hypercircuit::AdapterKind::TransientDae);
    let output = design.signal("OUT").unwrap();
    let ground = design.ground("GND").unwrap();
    let source = design
        .add(
            parts::current_source("S1", Real::one()).waveform(SourceWaveform::PiecewiseLinear {
                points: vec![
                    SourceWaveformPoint {
                        time: Real::zero(),
                        value: Real::zero(),
                    },
                    SourceWaveformPoint {
                        time: Real::from(2),
                        value: Real::from(2),
                    },
                    SourceWaveformPoint {
                        time: Real::from(3),
                        value: Real::from(2),
                    },
                ],
            }),
        )
        .unwrap();
    let capacitor = design.add(parts::capacitor("C1", Real::one())).unwrap();
    design
        .connect(
            &ground,
            [source.pin("pos").unwrap(), capacitor.pin("2").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &output,
            [source.pin("neg").unwrap(), capacitor.pin("1").unwrap()],
        )
        .unwrap();
    assert!(matches!(
        design.stimulus(&source, SourceWaveform::Constant(Real::one())),
        Err(DesignBuildError::DuplicateStimulus(instance)) if instance == "S1"
    ));
    assert!(matches!(
        design.stimulus(
            &capacitor,
            SourceWaveform::Constant(Real::one())
        ),
        Err(DesignBuildError::InvalidStimulusTarget(instance)) if instance == "C1"
    ));
    assert_eq!(design.circuit().source_stimuli.len(), 1);

    let checked = design.finish().unwrap();
    let report = checked
        .circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(3),
                initial_timestep: Real::one(),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 3,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert_eq!(
        report
            .source_waveform(&hypercircuit::ComponentId::new("S1").unwrap())
            .unwrap()
            .iter()
            .map(|(_, value)| value.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(2), Real::from(2)]
    );
    assert_eq!(
        report
            .unknown_waveform(&MnaUnknown::NetVoltage(output.id().clone()))
            .unwrap()
            .iter()
            .map(|(_, value)| value.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(3), Real::from(5)]
    );

    let mut invalid = Design::new(
        "invalid-stimulus",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let source = invalid
        .add(parts::voltage_source("V1", Real::zero()))
        .unwrap();
    let invalid_waveform = SourceWaveform::PiecewiseLinear { points: Vec::new() };
    let source_line = line!() + 1;
    invalid.stimulus(&source, invalid_waveform).unwrap();
    let report = invalid.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Circuit(
                CircuitValidationIssue::EmptySourceWaveform(component)
            ) if component.as_str() == "V1"
        ) && diagnostic
            .sources
            .iter()
            .any(|source| source.file.ends_with("tests/authoring.rs") && source.line == source_line)
    }));

    let rejected =
        parts::resistor("R1", Real::one()).waveform(SourceWaveform::Constant(Real::one()));
    assert!(matches!(
        invalid.add(rejected),
        Err(DesignBuildError::InvalidStimulusTarget(instance)) if instance == "R1"
    ));
    assert!(
        invalid
            .circuit()
            .instances
            .iter()
            .all(|instance| instance.id.as_str() != "R1")
    );
}

/// Resolve a reversed slice in port order and reject duplicate, foreign and stale references.
#[test]
fn typed_buses_slices_and_ports_preserve_order_and_scope() {
    let mut design = Design::new(
        "fluent-interface",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let d0 = design.signal("D0").unwrap();
    let d1 = design.signal("D1").unwrap();
    let d2 = design.signal("D2").unwrap();
    let d3 = design.signal("D3").unwrap();
    let bus_line = line!() + 1;
    let data = design.bus("DATA", [&d0, &d1, &d2, &d3]).unwrap();
    let middle = design
        .bus_slice("MIDDLE", &data, 1, 2, BusSliceOrder::Reverse)
        .unwrap();
    let input = design
        .typed_port(
            "DATA_IN",
            &d0,
            PortDirection::Input,
            false,
            PortSignalType::Bus { width: Some(4) },
        )
        .unwrap();
    assert_eq!(
        data.members()
            .iter()
            .map(|net| net.id().as_str())
            .collect::<Vec<_>>(),
        vec!["D0", "D1", "D2", "D3"]
    );
    assert_eq!(
        middle
            .members()
            .iter()
            .map(|net| net.id().as_str())
            .collect::<Vec<_>>(),
        vec!["D2", "D1"]
    );
    assert_eq!(input.net().id(), d0.id());
    assert_eq!(
        design
            .circuit()
            .port_signal_type(&hypercircuit::PortId::new("DATA_IN").unwrap()),
        PortSignalType::Bus { width: Some(4) }
    );
    assert!(matches!(
        design.bus("DATA", [&d0]),
        Err(DesignBuildError::DuplicateBus(bus)) if bus == "DATA"
    ));
    assert!(matches!(
        design.bus("EMPTY", std::iter::empty()),
        Err(DesignBuildError::EmptyBus(bus)) if bus == "EMPTY"
    ));
    assert!(matches!(
        design.bus_slice("BAD", &data, 4, 1, BusSliceOrder::Forward),
        Err(DesignBuildError::InvalidBusSlice(slice)) if slice == "BAD"
    ));
    assert_eq!(design.circuit().buses.len(), 1);
    assert_eq!(design.circuit().bus_slices.len(), 1);
    assert_eq!(design.circuit().ports.len(), 1);
    assert!(design.check().is_valid());

    design.circuit_mut().buses[0].nets.clear();
    let report = design.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Circuit(CircuitValidationIssue::EmptyBus(bus))
                if bus.as_str() == "DATA"
        ) && diagnostic
            .sources
            .iter()
            .any(|source| source.file.ends_with("tests/authoring.rs") && source.line == bus_line)
    }));

    let mut other = Design::new(
        "fluent-interface",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let foreign = other.signal("D0").unwrap();
    assert_eq!(
        design.bus("FOREIGN", [&foreign]),
        Err(DesignBuildError::ForeignHandle)
    );
    assert_eq!(
        design.port("FOREIGN", &foreign, PortDirection::Input, false),
        Err(DesignBuildError::ForeignHandle)
    );
}

/// Exercise copper declarations, atomic geometry rejection and attribution of a later width edit.
#[test]
fn fluent_routing_vias_zones_and_keepouts_lower_atomically_with_sources() {
    let mut design = Design::new(
        "fluent-copper",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::two_layer(
            Real::one(),
            Real::one(),
            Some("copper".into()),
            Some("dielectric".into()),
        ),
    )
    .unwrap();
    let signal = design.signal("SIGNAL").unwrap();
    let route_line = line!() + 4;
    let route = design
        .route(
            &signal,
            Route::new("signal-route", TraceLayer(0), Real::one())
                .line(point(1, 2), point(8, 2))
                .unwrap(),
        )
        .unwrap();
    let via = design
        .via(
            &signal,
            Via::new(
                "signal-via",
                TraceLayer(0),
                TraceLayer(1),
                point(8, 2),
                Real::from(2),
                Real::one(),
            )
            .mask(ViaMaskIntent::tented()),
        )
        .unwrap();
    let zone = design
        .zone(
            &signal,
            Zone::solid(
                "signal-zone",
                TraceLayer(1),
                vec![point(1, 1), point(10, 1), point(10, 5), point(1, 5)],
            )
            .clearance(Real::one())
            .priority(2),
        )
        .unwrap();
    let keepout = design
        .keepout(Keepout::new(
            "connector-clearance",
            vec![point(12, 1), point(18, 1), point(18, 5), point(12, 5)],
            KeepoutScope::Components,
        ))
        .unwrap();
    assert!(route.belongs_to(&design));
    assert!(via.belongs_to(&design));
    assert!(zone.belongs_to(&design));
    assert!(keepout.belongs_to(&design));
    assert_eq!(route.id().as_str(), "signal-route");
    assert_eq!(via.id().as_str(), "signal-via");
    assert_eq!(zone.id().as_str(), "signal-zone");
    assert_eq!(keepout.id().as_str(), "connector-clearance");

    assert!(matches!(
        design.route(
            &signal,
            Route::new("signal-route", TraceLayer(0), Real::one())
                .line(point(1, 3), point(8, 3))
                .unwrap()
        ),
        Err(DesignBuildError::DuplicateRoute(route)) if route == "signal-route"
    ));
    assert!(matches!(
        design.route(
            &signal,
            Route::new("broken", TraceLayer(0), Real::one())
                .line(point(1, 2), point(3, 2))
                .unwrap()
                .line(point(4, 2), point(8, 2))
                .unwrap()
        ),
        Err(DesignBuildError::InvalidRoute(route)) if route == "broken"
    ));
    assert!(matches!(
        design.route(
            &signal,
            Route::new("missing-layer", TraceLayer(2), Real::one())
                .line(point(1, 2), point(8, 2))
                .unwrap()
        ),
        Err(DesignBuildError::InvalidRoute(route)) if route == "missing-layer"
    ));
    assert!(matches!(
        design.via(
            &signal,
            Via::new(
                "broken",
                TraceLayer(0),
                TraceLayer(1),
                point(8, 2),
                Real::one(),
                Real::from(2),
            )
        ),
        Err(DesignBuildError::InvalidVia(via)) if via == "broken"
    ));
    assert!(matches!(
        design.via(
            &signal,
            Via::new(
                "missing-layer",
                TraceLayer(0),
                TraceLayer(2),
                point(8, 2),
                Real::from(2),
                Real::one(),
            )
        ),
        Err(DesignBuildError::InvalidVia(via)) if via == "missing-layer"
    ));
    assert!(matches!(
        design.zone(
            &signal,
            Zone::solid(
                "broken",
                TraceLayer(0),
                vec![point(0, 0), point(1, 0)]
            )
        ),
        Err(DesignBuildError::InvalidZone(zone)) if zone == "broken"
    ));
    assert!(matches!(
        design.zone(
            &signal,
            Zone::solid(
                "missing-layer",
                TraceLayer(2),
                vec![point(1, 1), point(10, 1), point(10, 5), point(1, 5)]
            )
        ),
        Err(DesignBuildError::InvalidZone(zone)) if zone == "missing-layer"
    ));
    assert!(matches!(
        design.keepout(Keepout::new(
            "broken",
            vec![point(0, 0), point(1, 0)],
            KeepoutScope::All,
        )),
        Err(DesignBuildError::InvalidKeepout(keepout)) if keepout == "broken"
    ));
    assert_eq!(design.layout().routes.len(), 1);
    assert_eq!(design.layout().vias.len(), 1);
    assert_eq!(design.layout().zones.len(), 1);
    assert_eq!(design.layout().keepouts.len(), 1);

    let mut other = Design::new(
        "fluent-copper",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let foreign = other.signal("SIGNAL").unwrap();
    assert_eq!(
        design.route(
            &foreign,
            Route::new("foreign", TraceLayer(0), Real::one())
                .line(point(1, 2), point(8, 2))
                .unwrap()
        ),
        Err(DesignBuildError::ForeignHandle)
    );
    assert_eq!(design.layout().routes.len(), 1);

    design.layout_mut().routes[0].width = Real::zero();
    let report = design.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Layout(
                hypercircuit::LayoutValidationIssue::NonPositiveRouteWidth(route)
            ) if route.as_str() == "signal-route"
        ) && diagnostic
            .sources
            .iter()
            .any(|source| source.file.ends_with("tests/authoring.rs") && source.line == route_line)
    }));
    design.layout_mut().routes[0].width = Real::one();

    let checked = design.finish().unwrap();
    assert_eq!(checked.layout.routes[0].net.as_str(), "SIGNAL");
    assert_eq!(checked.layout.vias[0].net.as_str(), "SIGNAL");
    assert_eq!(checked.layout.zones[0].net.as_str(), "SIGNAL");
    assert!(checked.source_map.traces.iter().any(|trace| {
        trace.action == AuthoringAction::Declare
            && matches!(
                &trace.target,
                AuthoringTarget::Route(route) if route.as_str() == "signal-route"
            )
    }));
    #[cfg(feature = "interchange")]
    {
        let encoded = serde_json::to_string(&checked.source_map).unwrap();
        let decoded: hypercircuit::DesignSourceMap = serde_json::from_str(&encoded).unwrap();
        assert_eq!(decoded, checked.source_map);
    }
}

/// Resolve placement constraints against physical anchors and reject conflicting declarations.
#[test]
fn typed_placement_rules_cover_every_retained_constraint_family_atomically() {
    let mut design = Design::new(
        "fluent-placement-rules",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let common = design.ground("GND").unwrap();
    let footprint =
        || Footprint::two_pad_smd(Real::one(), Real::one(), Real::from(2), vec![TraceLayer(0)]);
    let first = design
        .add(
            parts::resistor("R1", Real::from(1_000))
                .footprint(footprint())
                .at(point(1, 1)),
        )
        .unwrap();
    let second = design
        .add(
            parts::resistor("R2", Real::from(1_000))
                .footprint(footprint())
                .at(point(4, 4)),
        )
        .unwrap();
    design
        .connect(
            &common,
            [
                first.pin("1").unwrap(),
                first.pin("2").unwrap(),
                second.pin("1").unwrap(),
                second.pin("2").unwrap(),
            ],
        )
        .unwrap();

    let fixed = design
        .constrain(PlacementRule::fixed("r1-fixed", &first, point(2, 2)))
        .unwrap();
    design
        .constrain(PlacementRule::relative(
            "r2-relative",
            &second,
            &first,
            point(0, 0),
        ))
        .unwrap();
    design
        .constrain(PlacementRule::align_x("same-x", [&first, &second]))
        .unwrap();
    design
        .constrain(PlacementRule::align_y("same-y", [&first, &second]))
        .unwrap();
    design
        .constrain(PlacementRule::within(
            "r1-region",
            &first,
            point(0, 0),
            point(10, 10),
        ))
        .unwrap();
    design
        .constrain(PlacementRule::pin_within_distance(
            "pin-proximity",
            &first.pin("1").unwrap(),
            &second.pin("1").unwrap(),
            Real::one(),
        ))
        .unwrap();
    design
        .constrain(PlacementRule::pad_within_distance(
            "pad-proximity",
            &first,
            "1",
            &second,
            "1",
            Real::one(),
        ))
        .unwrap();
    design
        .constrain(PlacementRule::allowed_rotations(
            "r1-rotation",
            &first,
            vec![Real::zero()],
        ))
        .unwrap();
    design
        .constrain(PlacementRule::allowed_sides(
            "r1-side",
            &first,
            vec![BoardSide::Front],
        ))
        .unwrap();
    assert!(fixed.belongs_to(&design));
    assert_eq!(fixed.id().as_str(), "r1-fixed");
    assert_eq!(design.layout().placement_constraints.len(), 9);
    let resolved = design
        .layout()
        .resolve_placement_constraints(design.circuit());
    assert!(resolved.is_satisfied());
    assert!(
        resolved
            .placements
            .iter()
            .all(|placement| placement.position == point(2, 2))
    );

    let mut physically_unsatisfied = design.layout().clone();
    physically_unsatisfied
        .placement_constraints
        .push(PlacementConstraint {
            id: PlacementConstraintId::new("cross-pin-proximity").unwrap(),
            kind: PlacementConstraintKind::WithinDistance {
                subject: PlacementAnchor::Pin {
                    instance: first.id().clone(),
                    pin: first.pin("1").unwrap().pin().clone(),
                },
                anchor: PlacementAnchor::Pin {
                    instance: second.id().clone(),
                    pin: second.pin("2").unwrap().pin().clone(),
                },
                maximum: Real::one(),
            },
        });
    assert!(matches!(
        physically_unsatisfied
            .resolve_placement_constraints(design.circuit())
            .issues
            .as_slice(),
        [PlacementResolutionIssue::OutsideDistance(constraint)]
            if constraint.as_str() == "cross-pin-proximity"
    ));

    assert!(matches!(
        design.constrain(PlacementRule::within(
            "r1-region",
            &first,
            point(0, 0),
            point(10, 10),
        )),
        Err(DesignBuildError::DuplicatePlacementConstraint(constraint))
            if constraint == "r1-region"
    ));
    assert!(matches!(
        design.constrain(PlacementRule::align_x("invalid-arity", [&first])),
        Err(DesignBuildError::InvalidPlacementConstraint(constraint))
            if constraint == "invalid-arity"
    ));
    assert!(matches!(
        design.constrain(PlacementRule::fixed(
            "second-driver",
            &second,
            point(3, 3)
        )),
        Err(DesignBuildError::InvalidPlacementConstraint(constraint))
            if constraint == "second-driver"
    ));
    assert_eq!(design.layout().placement_constraints.len(), 9);

    let mut other = Design::new(
        "fluent-placement-rules",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let foreign = other
        .add(
            parts::resistor("R1", Real::one())
                .footprint(footprint())
                .at(point(1, 1)),
        )
        .unwrap();
    assert_eq!(
        design.constrain(PlacementRule::fixed("foreign", &foreign, point(1, 1))),
        Err(DesignBuildError::ForeignHandle)
    );

    let checked = design.finish().unwrap();
    assert!(checked.source_map.traces.iter().any(|trace| {
        matches!(
            &trace.target,
            AuthoringTarget::PlacementConstraint(constraint)
                if constraint.as_str() == "r1-fixed"
        ) && trace.source.file.ends_with("tests/authoring.rs")
    }));
}

/// Check inherited routing rules, neckdowns, via spans and pair declarations before commit.
#[test]
fn typed_routing_policy_builders_retain_inheritance_vias_and_pairs_atomically() {
    let mut design = Design::new(
        "fluent-routing-policy",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::two_layer(
            Real::one(),
            Real::one(),
            Some("copper".into()),
            Some("dielectric".into()),
        ),
    )
    .unwrap();
    let positive = design.signal("USB_D+").unwrap();
    let negative = design.signal("USB_D-").unwrap();
    let _ground = design.ground("GND").unwrap();

    let style = design
        .via_style(
            ViaStyleRule::new("through", Real::from(2), Real::one())
                .mask(ViaMaskIntent::tented())
                .span(TraceLayer(0), TraceLayer(1)),
        )
        .unwrap();
    let base = design
        .net_class(
            NetClassRule::new("controlled", std::iter::empty::<&NetHandle>())
                .min_trace_width(Real::one())
                .preferred_trace_width(Real::from(2))
                .min_clearance(Real::one())
                .preferred_via_geometry(Real::from(2), Real::one())
                .preferred_via_style(&style)
                .max_length(Real::from(100))
                .max_via_count(2)
                .reference_plane(),
        )
        .unwrap();
    let signals = design
        .net_class(NetClassRule::new("usb", [&positive, &negative]).parent(&base))
        .unwrap();
    let pair = design
        .differential_pair(
            DifferentialPairRule::new("usb-data", &positive, &negative, Real::one())
                .max_skew(Real::one())
                .impedance(Real::from(90), Real::from(10))
                .neckdown(
                    (Real::one() / Real::from(2)).unwrap(),
                    (Real::one() / Real::from(2)).unwrap(),
                    Real::from(2),
                ),
        )
        .unwrap();
    assert!(style.belongs_to(&design));
    assert!(base.belongs_to(&design));
    assert!(signals.belongs_to(&design));
    assert!(pair.belongs_to(&design));
    assert_eq!(style.id().as_str(), "through");
    assert_eq!(signals.id().as_str(), "usb");
    assert_eq!(pair.id().as_str(), "usb-data");
    assert_eq!(
        design.layout().rules.differential_pairs[0].target_impedance_ohms,
        Some(Real::from(90))
    );
    assert_eq!(
        design.layout().rules.differential_pairs[0]
            .neckdown
            .as_ref()
            .unwrap()
            .maximum_transition_length,
        Real::from(2)
    );
    assert_eq!(
        design.layout().rules.differential_pairs[0]
            .neckdown
            .as_ref()
            .unwrap()
            .trace_width,
        (Real::one() / Real::from(2)).unwrap()
    );

    let resolved = design.layout().rules.resolve_net_classes().unwrap();
    let usb = resolved
        .iter()
        .find(|class| class.id.as_str() == "usb")
        .unwrap();
    assert_eq!(usb.lineage.len(), 2);
    assert_eq!(usb.min_trace_width, Some(Real::one()));
    assert_eq!(
        usb.preferred_via_style.as_ref().unwrap().as_str(),
        "through"
    );
    assert_eq!(usb.target_impedance_ohms, None);
    assert_eq!(usb.impedance_tolerance_ohms, None);
    assert!(usb.requires_reference_plane);

    assert!(matches!(
        design.via_style(ViaStyleRule::new(
            "through",
            Real::from(2),
            Real::one()
        )),
        Err(DesignBuildError::DuplicateViaStyle(style)) if style == "through"
    ));
    assert!(matches!(
        design.via_style(
            ViaStyleRule::new("missing-layer", Real::from(2), Real::one())
                .span(TraceLayer(0), TraceLayer(2))
        ),
        Err(DesignBuildError::InvalidViaStyle(style)) if style == "missing-layer"
    ));
    assert!(matches!(
        design.net_class(NetClassRule::new("duplicate-net", [&positive, &positive])),
        Err(DesignBuildError::InvalidNetClass(class)) if class == "duplicate-net"
    ));
    assert!(matches!(
        design.differential_pair(DifferentialPairRule::new(
            "same-net",
            &positive,
            &positive,
            Real::one(),
        )),
        Err(DesignBuildError::InvalidDifferentialPair(pair)) if pair == "same-net"
    ));
    assert!(matches!(
        design.differential_pair(
            DifferentialPairRule::new("invalid-neckdown", &positive, &negative, Real::one())
                .neckdown(Real::one(), Real::one(), Real::one())
        ),
        Err(DesignBuildError::InvalidDifferentialPair(pair)) if pair == "invalid-neckdown"
    ));
    assert_eq!(design.layout().rules.via_styles.len(), 1);
    assert_eq!(design.layout().rules.net_classes.len(), 2);
    assert_eq!(design.layout().rules.differential_pairs.len(), 1);

    let mut other = Design::new(
        "fluent-routing-policy",
        BoardOutline::rectangle(Real::from(20), Real::from(12))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let foreign = other.signal("USB_D+").unwrap();
    assert_eq!(
        design.net_class(NetClassRule::new("foreign", [&foreign])),
        Err(DesignBuildError::ForeignHandle)
    );

    design.layout_mut().rules.net_classes[1].min_trace_width = Some(Real::zero());
    let report = design.check();
    assert!(report.diagnostics.iter().any(|diagnostic| {
        matches!(
            &diagnostic.issue,
            DesignValidationIssue::Layout(
                hypercircuit::LayoutValidationIssue::InvalidNetClassConstraint(class)
            ) if class.as_str() == "usb"
        ) && diagnostic
            .sources
            .iter()
            .any(|source| source.file.ends_with("tests/authoring.rs"))
    }));
    design.layout_mut().rules.net_classes[1].min_trace_width = None;

    let checked = design.finish().unwrap();
    assert!(checked.source_map.traces.iter().any(|trace| {
        matches!(
            &trace.target,
            AuthoringTarget::DifferentialPair(pair) if pair.as_str() == "usb-data"
        )
    }));
}

/// Apply both tuning patterns as one group and verify zero realized skew.
#[test]
fn typed_phase_tuning_builders_retain_and_realize_one_atomic_pair() {
    let mut design = Design::new(
        "fluent-phase-tuning",
        BoardOutline::rectangle(Real::from(12), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let positive = design.signal("D+").unwrap();
    let negative = design.signal("D-").unwrap();
    let pair = design
        .differential_pair(
            DifferentialPairRule::new("data", &positive, &negative, Real::one())
                .max_skew(Real::one()),
        )
        .unwrap();
    let positive_route = design
        .route(
            &positive,
            Route::new("data-p", TraceLayer(0), Real::one())
                .line(point(2, 4), point(8, 4))
                .unwrap(),
        )
        .unwrap();
    let negative_route = design
        .route(
            &negative,
            Route::new("data-n", TraceLayer(0), Real::one())
                .line(point(2, 6), point(8, 6))
                .unwrap(),
        )
        .unwrap();
    let positive_tuning = design
        .length_tuning(
            LengthTuningRule::new(
                "data-p-tuning",
                &positive,
                vec![point(1, 3), point(9, 3), point(9, 6), point(1, 6)],
                Real::from(10),
                Real::one(),
                Real::one(),
                2,
            )
            .route(&positive_route),
        )
        .unwrap();
    let negative_tuning = design
        .length_tuning(
            LengthTuningRule::new(
                "data-n-tuning",
                &negative,
                vec![point(1, 5), point(9, 5), point(9, 8), point(1, 8)],
                Real::from(10),
                Real::one(),
                Real::one(),
                2,
            )
            .route(&negative_route),
        )
        .unwrap();
    let group = design
        .phase_tuning_group(
            PhaseTuningGroupRule::new(
                "data-phase",
                [positive_tuning.clone(), negative_tuning.clone()],
            )
            .differential_pair(&pair),
        )
        .unwrap();

    assert!(positive_tuning.belongs_to(&design));
    assert!(group.belongs_to(&design));
    let report = design
        .layout()
        .realize_phase_tuning(design.circuit(), group.id());
    assert_eq!(report.status, PhaseTuningStatus::Applied);
    assert_eq!(report.tuned_routes.len(), 2);
    assert_eq!(report.realized_skew, Some(Real::zero()));
    assert!(design.source_map().traces.iter().any(|trace| {
        matches!(
            &trace.target,
            AuthoringTarget::PhaseTuningGroup(id) if id.as_str() == "data-phase"
        )
    }));
    assert!(design.finish().is_ok());
}

/// Remove the source model through the public editor after creating handles.
fn edited_model_design() -> (Design, hypercircuit::InstanceHandle, NetHandle) {
    let mut design = Design::new(
        "removed-model",
        BoardOutline::rectangle(Real::from(10), Real::from(10)).unwrap(),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let net = design.signal("OUT").unwrap();
    let source = design
        .add(parts::voltage_source("V1", Real::zero()))
        .unwrap();
    design.circuit_mut().device_models.clear();
    (design, source, net)
}

/// Looking up a waveform target must fail before recording a new stimulus.
#[test]
fn waveform_guard_removed_stimulus_model_is_a_typed_error() {
    let (mut design, source, _) = edited_model_design();
    let before = design.circuit().clone();
    let sources = design.source_map().clone();
    let schematic = design.schematic().clone();
    let result = design.stimulus(&source, SourceWaveform::Constant(Real::one()));
    assert_eq!(
        result,
        Err(DesignBuildError::MissingDeviceModel {
            instance: source.id().clone(),
            model: before.instances[0].model.clone()
        })
    );
    assert_eq!(design.circuit(), &before);
    assert_eq!(design.source_map(), &sources);
    assert_eq!(design.schematic(), &schematic);
}

/// A stale pin must not panic or leave a partially connected net.
#[test]
fn waveform_guard_removed_connection_model_is_a_typed_error() {
    let (mut design, source, net) = edited_model_design();
    let other = design.add(parts::resistor("R1", Real::one())).unwrap();
    let before = design.circuit().clone();
    let sources = design.source_map().clone();
    let schematic = design.schematic().clone();
    let result = design.connect(&net, [other.pin("1").unwrap(), source.pin("pos").unwrap()]);
    assert_eq!(
        result,
        Err(DesignBuildError::MissingDeviceModel {
            instance: source.id().clone(),
            model: before.instances[0].model.clone()
        })
    );
    assert_eq!(design.circuit(), &before);
    assert_eq!(design.source_map(), &sources);
    assert_eq!(design.schematic(), &schematic);
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Attribute both unresolved inputs to their own calls, even when the
/// source also has dangling pins and the circuit has other diagnostics.
#[test]
fn waveform_guard_preserves_declaration_sites_for_undecided_inputs() {
    let mut design = Design::new(
        "source-span",
        BoardOutline::rectangle(Real::from(10), Real::from(10)).unwrap(),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let source = design
        .add(parts::voltage_source("V1", Real::zero()))
        .unwrap();
    let timing = SourceWaveform::Sine {
        frequency: symbolic::symbolic_zero(),
        delay: Real::zero(),
        damping: Real::zero(),
        phase_degrees: Real::zero(),
        offset: Real::zero(),
        amplitude: Real::one(),
    };
    let source_line = line!() + 1;
    design.stimulus(&source, timing).unwrap();
    let limit = Some(symbolic::symbolic_zero());
    let rail_line = line!() + 1;
    design.rail("VCC", None, limit, RailKind::Power).unwrap();
    let report = design.check();
    for (issue, line) in [
        (
            CircuitValidationIssue::IndeterminateRailCurrent(NetId::new("VCC").unwrap()),
            rail_line,
        ),
        (
            CircuitValidationIssue::UnresolvedSourceTiming {
                component: hypercircuit::ComponentId::new("V1").unwrap(),
                error: hypercircuit::SourceWaveformEvaluationError::IndeterminateTime,
            },
            source_line,
        ),
    ] {
        let target = DesignValidationIssue::Circuit(issue);
        let diagnostic = report
            .diagnostics
            .iter()
            .find(|d| d.issue == target)
            .unwrap();
        assert!(
            diagnostic
                .sources
                .iter()
                .any(|loc| loc.file.ends_with("tests/authoring.rs") && loc.line == line)
        );
    }
}

/// Preserve native causes when a fluent call delegates to a lower layer.
#[test]
fn waveform_guard_exposes_wrapped_build_errors() {
    use std::error::Error;
    let cause = hypercircuit::CircuitError::MissingInstance;
    assert_eq!(
        DesignBuildError::from(cause.clone())
            .source()
            .and_then(|e| e.downcast_ref()),
        Some(&cause)
    );
    #[cfg(feature = "interchange")]
    {
        let cause = hypercircuit::PackageResolutionError::InvalidDigest;
        assert_eq!(
            DesignBuildError::from(cause.clone())
                .source()
                .and_then(|e| e.downcast_ref()),
            Some(&cause)
        );
    }
}

/// Supply one copper layer and no circuit, pattern or placement records.
fn admission_design() -> Design {
    Design::new(
        "admission",
        BoardOutline::rectangle(Real::from(10), Real::from(10)).unwrap(),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap()
}

/// A stackup error must keep the location of the edit which also renamed the board.
#[test]
fn admission_renamed_roots_keep_diagnostic_sites() {
    let mut design = admission_design();
    let board = line!() + 1;
    let layout = design.layout_mut();
    layout.id = hypercircuit::BoardId::new("changed").unwrap();
    layout.stackup.layers.clear();
    let logical = line!() + 1;
    let circuit = design.circuit_mut();
    circuit.id = hypercircuit::CircuitId::new("changed").unwrap();
    for name in ["A", "B"] {
        circuit.nets.push(hypercircuit::Net {
            id: NetId::new(name).unwrap(),
            is_ground: true,
        });
    }
    let report = design.check();
    for (issue, line) in [
        (
            DesignValidationIssue::Layout(
                hypercircuit::LayoutValidationIssue::MissingCopperStackup,
            ),
            board,
        ),
        (
            DesignValidationIssue::Circuit(CircuitValidationIssue::MultipleGroundNets),
            logical,
        ),
    ] {
        let diagnostic = report
            .diagnostics
            .iter()
            .find(|d| d.issue == issue)
            .unwrap();
        assert_eq!(
            diagnostic
                .sources
                .iter()
                .map(|s| s.line)
                .collect::<Vec<_>>(),
            [line]
        );
    }
}

/// A selected missing layer must stop the entire keepout declaration.
#[test]
fn admission_keepout_checks_all_layers() {
    let mut design = admission_design();
    let boundary = vec![point(0, 0), point(0, 2), point(2, 0)];
    let before = design.source_map().clone();
    assert!(matches!(design.keepout(Keepout::new(
        "restricted", boundary.clone(), KeepoutScope::Copper(vec![TraceLayer(0), TraceLayer(7)])
    )), Err(DesignBuildError::InvalidKeepout(name)) if name=="restricted"));
    assert_eq!(*design.source_map(), before);
    assert!(design.layout().keepouts.is_empty());
    design
        .keepout(Keepout::new(
            "restricted",
            boundary,
            KeepoutScope::Copper(vec![]),
        ))
        .unwrap();
    design.finish().unwrap();
}

/// A footprint with zero land width cannot pass validation before placement.
#[test]
fn admission_zero_width_footprint_cannot_finish() {
    let mut design = admission_design();
    design
        .define_part(
            PartDefinition::new("bad", "empty lands").footprint(Footprint::two_pad_smd(
                Real::one(),
                Real::zero(),
                Real::one(),
                vec![TraceLayer(0)],
            )),
        )
        .unwrap();
    assert!(!design.check().is_valid());
    assert!(matches!(
        design.finish(),
        Err(DesignBuildError::InvalidDesign(_))
    ));
}

/// Every selected pad layer must exist even when the first is valid.
#[test]
fn admission_unknown_pad_layer_cannot_finish() {
    let mut design = admission_design();
    design
        .define_part(PartDefinition::new("bad", "missing conductor").footprint(
            Footprint::two_pad_smd(
                Real::one(),
                Real::one(),
                Real::one(),
                vec![TraceLayer(0), TraceLayer(7)],
            ),
        ))
        .unwrap();
    let check = design.check();
    assert_eq!(check.layout.issues.len(), 2);
    for (issue, pad) in check
        .layout
        .issues
        .iter()
        .zip(&design.layout().land_patterns[0].pads)
    {
        assert!(
            matches!(issue, hypercircuit::LayoutValidationIssue::UnknownPadLayer {
            pad: id, layer: TraceLayer(7), ..
        } if id==&pad.id)
        );
    }
}

/// A shared model and a generated model cannot claim the same identity.
#[test]
fn admission_inline_model_collision_is_atomic() {
    let mut design = admission_design();
    design
        .define_part(PartDefinition::new("R1", "shared"))
        .unwrap();
    let before = design.source_map().clone();
    assert!(
        matches!(design.add(parts::resistor("R1",Real::one())), Err(DesignBuildError::DuplicatePartDefinition(name)) if name=="R1")
    );
    assert_eq!(*design.source_map(), before);
    assert!(design.circuit().instances.is_empty());
    assert_eq!(design.circuit().device_models.len(), 1);
}

/// A field comparison may be undecided even for two provably positive diameters.
#[test]
fn admission_class_preserves_refusal() {
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let before = design.source_map().clone();
    let error = design
        .net_class(
            NetClassRule::new("uncertain", [&net])
                .preferred_via_geometry(Real::one(), Real::one() + symbolic::symbolic_zero()),
        )
        .unwrap_err();
    assert!(matches!(error,DesignBuildError::UndecidedLayout(
        hypercircuit::LayoutValidationIssue::UndecidedViaDimensions { class, needed, stage }
    ) if class.as_str()=="uncertain" && (needed,stage)==admission_refusal(Real::one()+symbolic::symbolic_zero(),Real::one())));
    assert_eq!(*design.source_map(), before);
    assert!(design.layout().rules.net_classes.is_empty());
}

/// A missing proof of a region bound must not be classified as a reversed bound.
#[test]
fn admission_region_preserves_refusal() {
    let mut design = admission_design();
    let part = design
        .add(
            parts::resistor("R1", Real::one())
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    Real::one(),
                    vec![TraceLayer(0)],
                ))
                .at(point(2, 2)),
        )
        .unwrap();
    let before = design.source_map().clone();
    let error = design
        .constrain(PlacementRule::within(
            "uncertain",
            &part,
            Point2::new(symbolic::symbolic_zero(), Real::zero()),
            point(0, 1),
        ))
        .unwrap_err();
    assert!(matches!(error,DesignBuildError::UndecidedLayout(
        hypercircuit::LayoutValidationIssue::UndecidedPlacementConstraint { constraint, needed, stage }
    ) if constraint.as_str()=="uncertain" && (needed,stage)==admission_refusal(symbolic::symbolic_zero(),Real::zero())));
    assert_eq!(*design.source_map(), before);
    assert!(design.layout().placement_constraints.is_empty());
}

/// A line whose endpoint order is unresolved has no certified bounding box.
#[test]
fn admission_line_preserves_refusal() {
    use std::error::Error;
    let error = Route::new("line", TraceLayer(0), Real::one())
        .line(
            point(0, 0),
            Point2::new(symbolic::symbolic_zero(), Real::one()),
        )
        .unwrap_err();
    assert_eq!(
        error
            .source()
            .and_then(|source| source.downcast_ref::<hyperpath::LinePathSegmentError>()),
        Some(&hyperpath::LinePathSegmentError::PredicateUnresolved)
    );
}

/// Reusable definitions must have a usable export name before generating suffixed IDs.
#[test]
fn admission_blank_definition_does_not_reserve_identifiers() {
    let mut design = admission_design();
    let before = design.source_map().clone();
    for name in ["", "  "] {
        assert!(matches!(
            design.define_part(PartDefinition::new(name, "test")),
            Err(DesignBuildError::InvalidIdentifier)
        ));
    }
    assert_eq!(*design.source_map(), before);
    assert!(design.circuit().device_models.is_empty());
}

/// A portable footprint is validated without a board stack but still needs positive lands.
#[cfg(feature = "interchange")]
#[test]
fn admission_portable_definition_checks_pad_geometry() {
    let mut design = admission_design();
    let handle = design
        .define_part(
            PartDefinition::new("bad", "bad width").footprint(Footprint::two_pad_smd(
                Real::one(),
                -Real::one(),
                Real::one(),
                vec![TraceLayer(0)],
            )),
        )
        .unwrap();
    let error = design.export_part(&handle).unwrap_err();
    assert!(matches!(
        error,
        DesignBuildError::Package(hypercircuit::PackageResolutionError::PadGeometry {
            error: hypercircuit::PadGeometryError::NonPositive(hypercircuit::PadDimension::Width),
            ..
        })
    ));
}

/// Establish the independent strict receipt used to check the builder boundary.
fn admission_refusal(
    left: Real,
    right: Real,
) -> (hyperlimit::RefinementNeed, hyperlimit::Escalation) {
    match hyperlimit::compare_reals(&left, &right, hyperlimit::PredicatePolicy::STRICT) {
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => (needed, stage),
        _ => panic!("fixture must require a proof"),
    }
}

/// A generated symbol, symbol definition or footprint can collide independently of the model.
#[test]
fn admission_inline_physical_collisions_are_atomic() {
    let part = |name: &str| {
        parts::resistor(name, Real::from(1000))
            .symbol(Symbol::two_pin_horizontal(
                SchematicPoint::new(Real::from(2), Real::from(2)),
                Real::from(2),
                Real::from(3),
                Real::from(2),
            ))
            .footprint(Footprint::two_pad_smd(
                Real::one(),
                Real::one(),
                Real::from(2),
                vec![TraceLayer(0)],
            ))
            .at(point(5, 5))
    };
    for key in ["R1:A", "R1.model:symbol", "R1.footprint"] {
        let mut design = admission_design();
        design.add(part("R0")).unwrap();
        match key {
            "R1:A" => {
                design.schematic_mut().symbols[0].id =
                    hypercircuit::SchematicSymbolId::new(key).unwrap()
            }
            "R1.model:symbol" => {
                design.schematic_mut().symbol_definitions[0].id =
                    hypercircuit::SchematicSymbolDefinitionId::new(key).unwrap()
            }
            _ => {
                design.layout_mut().land_patterns[0].id =
                    hypercircuit::LandPatternId::new(key).unwrap()
            }
        }
        let sources = design.source_map().clone();
        let circuit = design.circuit().clone();
        let schematic = design.schematic().clone();
        let layout = design.layout().clone();
        assert!(
            matches!(
                design.add(part("R1")),
                Err(DesignBuildError::DuplicatePartDefinition(name)) if name == "R1"
            ),
            "collision on {key}"
        );
        assert_eq!(design.source_map(), &sources);
        assert_eq!(design.circuit(), &circuit);
        assert_eq!(design.schematic(), &schematic);
        assert_eq!(design.layout(), &layout);
    }
}

/// Define a shared two-pad package with one placeable symbol.
fn reusable_pair(design: &mut Design) -> hypercircuit::PartDefinitionHandle {
    design
        .define_part(
            PartDefinition::new("pair", "two terminals")
                .pin(pin("1"))
                .pin(pin("2"))
                .symbol_unit(
                    PartSymbolUnit::new(1, 2.into(), 2.into())
                        .pin(SymbolPin::new(
                            "1",
                            SchematicPoint::new((-1).into(), 0.into()),
                            SchematicPinSide::Left,
                        ))
                        .pin(SymbolPin::new(
                            "2",
                            SchematicPoint::new(1.into(), 0.into()),
                            SchematicPinSide::Right,
                        )),
                )
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    2.into(),
                    vec![TraceLayer(0)],
                )),
        )
        .unwrap()
}

/// Request all three retained records from the reusable definition.
fn pair_instance(name: &str) -> PartInstance {
    PartInstance::new(name)
        .symbol(SymbolUnitPlacement::new(
            1,
            SchematicPoint::new(3.into(), 3.into()),
        ))
        .at(point(5, 5))
}

/// A failed instance must leave even the per-pin and placement traces untouched.
fn rejected_pair(
    design: &mut Design,
    pair: &hypercircuit::PartDefinitionHandle,
    expected: DesignBuildError,
) {
    rejected_edit(design, expected, |d| {
        d.instantiate(pair, pair_instance("Y"))
    });
}

/// Compare every retained carrier and the full trace after a failed edit.
fn rejected_edit<T: std::fmt::Debug + PartialEq>(
    design: &mut Design,
    expected: DesignBuildError,
    apply: impl FnOnce(&mut Design) -> Result<T, DesignBuildError>,
) {
    let circuit = design.circuit().clone();
    let layout = design.layout().clone();
    let schematic = design.schematic().clone();
    let sources = design.source_map().clone();
    assert_eq!(apply(design), Err(expected));
    assert_eq!(design.circuit(), &circuit);
    assert_eq!(design.layout(), &layout);
    assert_eq!(design.schematic(), &schematic);
    assert_eq!(design.source_map(), &sources);
}

/// Removal through the board escape hatch invalidates the placement reference.
#[test]
fn admission_reusable_missing_pattern() {
    let mut design = admission_design();
    let pair = reusable_pair(&mut design);
    let pattern = design.layout_mut().land_patterns.pop().unwrap();
    rejected_pair(&mut design, &pair, DesignBuildError::ForeignHandle);
    design.layout_mut().land_patterns.push(pattern);
    design.instantiate(&pair, pair_instance("Y")).unwrap();
    assert_eq!(
        design.layout().placements[0].land_pattern,
        *pair.land_pattern_id().unwrap()
    );
}

/// The live model must still contain exactly the terminals in the shared handle.
#[test]
fn admission_reusable_changed_pins() {
    let mut design = admission_design();
    let pair = reusable_pair(&mut design);
    let removed = design.circuit_mut().device_models[0].pins.pop().unwrap();
    rejected_pair(&mut design, &pair, DesignBuildError::ForeignHandle);
    design.circuit_mut().device_models[0]
        .pins
        .insert(0, removed);
    let instance = design.instantiate(&pair, pair_instance("Y")).unwrap();
    assert!(instance.pin("2").is_ok());
}

/// A directly renamed symbol can occupy an otherwise free generated key.
#[test]
fn admission_reusable_collision() {
    let mut design = admission_design();
    let pair = reusable_pair(&mut design);
    design.instantiate(&pair, pair_instance("X")).unwrap();
    design.schematic_mut().symbols[0].id = hypercircuit::SchematicSymbolId::new("Y:1").unwrap();
    rejected_pair(
        &mut design,
        &pair,
        DesignBuildError::DuplicateSymbolPlacement {
            instance: "Y".into(),
            unit: 1,
        },
    );
}

/// No record may be chosen by insertion order when an escape hatch duplicates a key.
#[test]
fn admission_reusable_ambiguous_definitions() {
    for target in ["model", "symbol", "pattern", "wrong model"] {
        let mut design = admission_design();
        let pair = reusable_pair(&mut design);
        match target {
            "model" => {
                let models = &mut design.circuit_mut().device_models;
                models.push(models[0].clone());
            }
            "symbol" => {
                let symbols = &mut design.schematic_mut().symbol_definitions;
                symbols.push(symbols[0].clone());
            }
            "pattern" => {
                let patterns = &mut design.layout_mut().land_patterns;
                patterns.push(patterns[0].clone());
            }
            _ => {
                design.schematic_mut().symbol_definitions[0].model =
                    hypercircuit::DeviceModelId::new("other").unwrap()
            }
        }
        rejected_pair(&mut design, &pair, DesignBuildError::ForeignHandle);
        #[cfg(feature = "interchange")]
        assert_eq!(
            design.export_part(&pair).unwrap_err(),
            DesignBuildError::ForeignHandle
        );
    }
}

/// Preserve a missing route proof across the builder, direct board edits,
/// source lookup and both consumers that require validated copper.
fn refused_path(
    width: Real,
    tail: Vec<hypercircuit::PcbRouteSegment>,
    check: hypercircuit::RouteCheck,
    refusal: (hyperlimit::RefinementNeed, hyperlimit::Escalation),
) {
    use hypercircuit::{LayoutValidationIssue, RouteGeometryError, RoutingAdapterError};
    use std::error::Error;
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let before = design.source_map().clone();
    let mut route = Route::new("path", TraceLayer(0), width.clone())
        .line(point(1, 1), point(3, 1))
        .unwrap();
    for piece in &tail {
        route = route.segment(piece.clone());
    }
    let error = design.route(&net, route).unwrap_err();
    let id = hypercircuit::RouteId::new("path").unwrap();
    let cause = RouteGeometryError::Undecided {
        route: id.clone(),
        check,
        needed: refusal.0,
        stage: refusal.1,
    };
    let issue = LayoutValidationIssue::RouteGeometry(cause.clone());
    assert_eq!(error, DesignBuildError::UndecidedLayout(issue.clone()));
    assert_eq!(
        error.source().unwrap().downcast_ref::<RouteGeometryError>(),
        Some(&cause)
    );
    assert_eq!(design.source_map(), &before);
    assert!(design.layout().routes.is_empty());

    let declaration = line!() + 1;
    let straight = Route::new("path", TraceLayer(0), Real::one())
        .line(point(1, 1), point(3, 1))
        .unwrap();
    design.route(&net, straight).unwrap();
    let edit = line!() + 1;
    let path = &mut design.layout_mut().routes[0];
    path.width = width;
    path.segments.extend(tail);
    let report = design.check();
    assert_eq!(report.layout.issues, std::slice::from_ref(&issue));
    let diagnostic = report
        .diagnostics
        .iter()
        .find(|d| d.issue == DesignValidationIssue::Layout(issue.clone()))
        .unwrap();
    for line in [declaration, edit] {
        assert!(
            diagnostic
                .sources
                .iter()
                .any(|site| site.line == line && site.file.ends_with("tests/authoring.rs"))
        );
    }
    let placement = hypercircuit::PlacementResolutionIssue::RouteGeometry(cause.clone());
    assert_eq!(
        design
            .layout()
            .resolve_placement_constraints(design.circuit())
            .issues,
        std::slice::from_ref(&placement)
    );
    let solved = design
        .layout()
        .solve_placement(design.circuit(), &Default::default());
    assert_eq!(
        solved.issues,
        [hypercircuit::PlacementSolveIssue::ConstraintResolution(
            placement
        )]
    );
    assert!(solved.moves.is_empty());
    assert_eq!(solved.placements, design.layout().placements);
    assert_eq!(
        RoutingProblemReport::from_layout(design.circuit(), design.layout()).unwrap_err(),
        RoutingAdapterError::RouteGeometry(cause.clone())
    );
    #[cfg(feature = "geometry")]
    for context in [
        hypercircuit::MaterializationContext::STRICT,
        hypercircuit::MaterializationContext::APPROXIMATE_512,
    ] {
        assert_eq!(
            design
                .layout()
                .materialize(design.circuit(), &context, Default::default())
                .unwrap_err(),
            hypercircuit::GeometryMaterializationError::RouteGeometry(cause.clone())
        );
    }
}

/// Strict refusal on a sine identity must remain distinct from a proved zero or negative.
#[test]
fn admission_route_unresolved_sign() {
    let width = symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::classify_real_sign(&width, hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected an unresolved sign")
    };
    refused_path(
        width,
        vec![],
        hypercircuit::RouteCheck::PositiveWidth,
        (needed, stage),
    );
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    for width in [Real::zero(), -Real::one()] {
        let invalid = Route::new("path", TraceLayer(0), width)
            .line(point(1, 1), point(3, 1))
            .unwrap();
        assert_eq!(
            design.route(&net, invalid),
            Err(DesignBuildError::InvalidRoute("path".into()))
        );
    }
}

/// A positive width can still need another proof against the bend diameter.
#[test]
fn admission_route_unresolved_bend() {
    use hyperpath::{ArcDirection, ExplicitCircularArc};
    let width = Real::from(2) + symbolic::symbolic_zero();
    let refusal = admission_refusal(width.clone(), 2.into());
    let arc = ExplicitCircularArc::new(
        point(3, 2),
        Real::one(),
        point(3, 1),
        point(4, 2),
        ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    refused_path(
        width,
        vec![arc.into()],
        hypercircuit::RouteCheck::ArcWidth { segment: 1 },
        refusal,
    );
}

/// Equal x coordinates leave an unresolved y comparison as the junction refusal.
#[test]
fn admission_route_unresolved_junction() {
    let y = Real::one() + symbolic::symbolic_zero();
    let refusal = admission_refusal(Real::one(), y.clone());
    let cubic = hyperpath::CubicBezier::new(
        Point2::new(3.into(), y),
        point(4, 1),
        point(5, 2),
        point(6, 2),
    );
    refused_path(
        Real::one(),
        vec![cubic.into()],
        hypercircuit::RouteCheck::Junction { preceding: 0 },
        refusal,
    );
}

/// Cancellation cannot publish a rational path. A denied refinement must also
/// reach validation with its original receipt. Both scopes allow a fresh retry.
#[test]
fn admission_route_stopped() {
    use hypercircuit::{CircuitError, LayoutValidationIssue, RouteGeometryError};
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
    };
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let route = Route::new("path", TraceLayer(0), Real::one())
        .line(point(1, 1), point(3, 1))
        .unwrap();
    let before = design.source_map().clone();
    let token = CancellationToken::new();
    let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let error = design.route(&net, route.clone()).unwrap_err();
        assert!(
            matches!(error, DesignBuildError::Circuit(CircuitError::WorkDenied(e)) if e.kind()==WorkKind::Cancellation)
        );
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(design.layout().routes.is_empty());
    assert_eq!(&before, design.source_map());
    let handle = design.route(&net, route).unwrap();
    let denied = with_budget(WorkBudget::ZERO, || {
        let error = consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert!(design.layout().validate(design.circuit()).issues.contains(
            &LayoutValidationIssue::RouteGeometry(RouteGeometryError::WorkDenied {
                route: handle.id().clone(),
                error
            })
        ));
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert!(design.layout().validate(design.circuit()).is_valid());
    RoutingProblemReport::from_layout(design.circuit(), design.layout()).unwrap();
}
/// Direct edits can leave a generated component or physical placement key
/// occupied even when the new circuit instance ID itself is free.
#[test]
fn admission_reusable_instance_keys() {
    for physical in [false, true] {
        let mut design = admission_design();
        let pair = reusable_pair(&mut design);
        design.instantiate(&pair, pair_instance("X")).unwrap();
        if physical {
            design.layout_mut().placements[0].instance =
                hypercircuit::CircuitInstanceId::new("Y").unwrap();
        } else {
            design.circuit_mut().instances[0].component =
                hypercircuit::ComponentId::new("Y").unwrap();
        }
        rejected_pair(
            &mut design,
            &pair,
            DesignBuildError::DuplicateInstance("Y".into()),
        );
    }
}

/// Inline parts use the same generated component key as reusable instances.
#[test]
fn admission_inline_instance_keys() {
    let mut design = admission_design();
    design.add(parts::resistor("X", Real::one())).unwrap();
    design.circuit_mut().instances[0].component = hypercircuit::ComponentId::new("Y").unwrap();
    let sources = design.source_map().clone();
    assert_eq!(
        design.add(parts::resistor("Y", Real::one())),
        Err(DesignBuildError::DuplicateInstance("Y".into()))
    );
    assert_eq!(design.source_map(), &sources);
    assert_eq!(design.circuit().instances.len(), 1);
    assert_eq!(design.circuit().device_models.len(), 1);
}

/// A circuit edit can invalidate references in both retained consumers.
/// Keep the earlier declarations across a rename and exclude unrelated edits
/// from a purely graphical error.
#[test]
fn admission_circuit_edit_sites_cross_into_board_and_drawing() {
    use hypercircuit::{LayoutValidationIssue, SchematicValidationIssue};
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let route_site = line!() + 1;
    let route = Route::new("path", TraceLayer(0), Real::one())
        .line(point(1, 1), point(2, 1))
        .unwrap();
    design.route(&net, route).unwrap();
    let definition_site = line!() + 1;
    let part = PartDefinition::new("pair", "two terminals");
    design
        .define_part(part.symbol_unit(PartSymbolUnit::new(1, 2.into(), 2.into())))
        .unwrap();
    let edit = line!() + 1;
    let circuit = design.circuit_mut();
    circuit.id = hypercircuit::CircuitId::new("renamed").unwrap();
    circuit.device_models.clear();
    circuit.nets.clear();
    let drawing = line!() + 1;
    design.schematic_mut().symbol_definitions[0].name.clear();
    let report = design.check();
    let mut seen = [false; 3];
    for diagnostic in &report.diagnostics {
        let has = |line| {
            diagnostic
                .sources
                .iter()
                .any(|site| site.line == line && site.file.ends_with("tests/authoring.rs"))
        };
        match diagnostic.issue {
            DesignValidationIssue::Schematic(
                SchematicValidationIssue::UnknownSymbolDefinitionModel { .. },
            ) => {
                assert!(has(definition_site) && has(edit) && has(drawing));
                seen[0] = true;
            }
            DesignValidationIssue::Schematic(
                SchematicValidationIssue::InvalidSymbolDefinitionName(_),
            ) => {
                assert!(has(definition_site) && has(drawing) && !has(edit));
                seen[1] = true;
            }
            DesignValidationIssue::Layout(LayoutValidationIssue::UnknownRouteNet { .. }) => {
                assert!(has(route_site) && has(edit) && !has(drawing));
                seen[2] = true;
            }
            _ => {}
        }
    }
    assert_eq!(seen, [true; 3]);
}

/// Slicing follows a valid reorder while the bus handle retains the original order.
#[test]
fn live_bus_lookup_requires_one_source() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let bus = design.bus("AB", [&a, &b]).unwrap();
    let take = |d: &mut Design| d.bus_slice("head", &bus, 0, 1, BusSliceOrder::Forward);
    let buses = &mut design.circuit_mut().buses;
    buses.push(buses[0].clone());
    buses[0].nets.reverse();
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, take);
    design.circuit_mut().buses.pop();
    assert_eq!(
        take(&mut design).unwrap().members(),
        std::slice::from_ref(&b)
    );
    assert_eq!(bus.members(), [a, b]);
}

/// A removed signal cannot be returned to the caller as a live slice member.
#[test]
fn live_slice_cannot_publish_dangling_or_repeated_members() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let bus = design.bus("AB", [&a, &b]).unwrap();
    let take = |d: &mut Design| d.bus_slice("both", &bus, 0, 2, BusSliceOrder::Reverse);
    let signal = design.circuit_mut().nets.pop().unwrap();
    rejected_edit(
        &mut design,
        hypercircuit::CircuitError::MissingConnectionNet.into(),
        take,
    );
    design.circuit_mut().nets.push(signal);
    design.circuit_mut().buses[0].nets[1] = a.id().clone();
    rejected_edit(
        &mut design,
        DesignBuildError::DuplicateBusNet {
            bus: "AB".into(),
            net: "A".into(),
        },
        take,
    );
    design.circuit_mut().buses[0].nets[1] = b.id().clone();
    assert_eq!(take(&mut design).unwrap().members(), [b, a]);
}

/// All logical and copper declarations share the same net lookup after edits.
#[test]
fn live_net_lookup_is_unique_across_consumers() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let bus = design.bus("AB", [&a, &b]).unwrap();
    let r = design.add(parts::resistor("R", Real::one())).unwrap();
    let nets = &mut design.circuit_mut().nets;
    nets.push(nets[0].clone());
    let err = DesignBuildError::ForeignHandle;
    rejected_edit(&mut design, err.clone(), |d| d.bus("second", [&b, &a]));
    rejected_edit(&mut design, err.clone(), |d| {
        d.bus_slice("first", &bus, 0, 1, BusSliceOrder::Forward)
    });
    rejected_edit(&mut design, err.clone(), |d| {
        d.port("p", &a, PortDirection::Input, false)
    });
    rejected_edit(&mut design, err.clone(), |d| {
        d.connect(&a, [r.pin("1").unwrap()])
    });
    rejected_edit(&mut design, err.clone(), |d| {
        d.net_class(NetClassRule::new("n", [&a]))
    });
    rejected_edit(&mut design, err.clone(), |d| {
        d.differential_pair(DifferentialPairRule::new("pair", &a, &b, Real::one()))
    });
    rejected_edit(&mut design, err.clone(), |d| {
        d.length_tuning(live_tuning("t", &a))
    });
    rejected_edit(&mut design, err.clone(), |d| d.route(&a, live_route()));
    rejected_edit(&mut design, err.clone(), |d| {
        d.via(
            &a,
            Via::new(
                "v",
                TraceLayer(0),
                TraceLayer(1),
                point(3, 3),
                2.into(),
                1.into(),
            ),
        )
    });
    rejected_edit(&mut design, err, |d| {
        d.zone(
            &a,
            Zone::solid(
                "z",
                TraceLayer(0),
                vec![point(0, 0), point(2, 0), point(2, 2)],
            ),
        )
    });
    design.circuit_mut().nets.pop();
    design.connect(&a, [r.pin("1").unwrap()]).unwrap();
    assert_eq!(design.circuit().instances[0].pins[0].net, *a.id());
}

/// The last pin in a batch can be ambiguous even when the first one resolves.
#[test]
fn live_pin_binding_rejects_duplicate_instances_models_and_pins() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let first = design.add(parts::resistor("R", Real::one())).unwrap();
    let source = design
        .add(parts::voltage_source("V", Real::zero()))
        .unwrap();
    let bind =
        |d: &mut Design| d.connect(&a, [first.pin("1").unwrap(), source.pin("pos").unwrap()]);
    let drive = |d: &mut Design| d.stimulus(&source, SourceWaveform::Constant(Real::one()));
    let instances = &mut design.circuit_mut().instances;
    instances.push(instances[1].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, bind);
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, drive);
    design.circuit_mut().instances.pop();
    let models = &mut design.circuit_mut().device_models;
    models.push(models[1].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, bind);
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, drive);
    design.circuit_mut().device_models.pop();
    let pins = &mut design.circuit_mut().device_models[1].pins;
    pins.push(
        pins.iter()
            .find(|p| p.pin.as_str() == "pos")
            .unwrap()
            .clone(),
    );
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, bind);
    design.circuit_mut().device_models[1].pins.pop();
    let original = design.circuit().instances[0].component.clone();
    design.circuit_mut().instances[0].component = design.circuit().instances[1].component.clone();
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, drive);
    design.circuit_mut().instances[0].component = original;
    bind(&mut design).unwrap();
    drive(&mut design).unwrap();
}

/// The placement table alone cannot prove that the circuit handle is still live.
#[test]
fn live_placement_rule_requires_a_unique_placed_instance() {
    let mut design = admission_design();
    let pair = reusable_pair(&mut design);
    let part = design.instantiate(&pair, pair_instance("P")).unwrap();
    let fixed = |d: &mut Design| d.constrain(PlacementRule::fixed("place", &part, point(3, 4)));
    let instance = design.circuit_mut().instances.pop().unwrap();
    rejected_edit(
        &mut design,
        hypercircuit::CircuitError::MissingInstance.into(),
        fixed,
    );
    design.circuit_mut().instances.push(instance);
    let placements = &mut design.layout_mut().placements;
    placements.push(placements[0].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, fixed);
    design.layout_mut().placements.pop();
    fixed(&mut design).unwrap();
}

/// Place a two-pad resistor with both pins bound. Its pad centers
/// are at (3,4) and (5,4) before any local edits.
fn distance_design() -> (Design, hypercircuit::InstanceHandle) {
    let mut design = admission_design();
    let net = design.signal("A").unwrap();
    let part = design
        .add(
            parts::resistor("R", Real::one())
                .footprint(Footprint::two_pad_smd(
                    1.into(),
                    1.into(),
                    2.into(),
                    vec![TraceLayer(0)],
                ))
                .at(point(4, 4)),
        )
        .unwrap();
    let first = part.pin("1").unwrap();
    let second = part.pin("2").unwrap();
    design.connect(&net, [first, second]).unwrap();
    (design, part)
}

/// A pin binding and pad mapping survive direct removal of the model pin.
/// Both placement anchors must still resolve against the current declarations.
#[test]
fn live_distance_anchors_require_the_declared_pins() {
    let (mut design, part) = distance_design();
    let first = part.pin("1").unwrap();
    let second = part.pin("2").unwrap();
    let constrain = |d: &mut Design| {
        d.constrain(PlacementRule::pin_within_distance(
            "reach",
            &first,
            &second,
            4.into(),
        ))
    };
    let pins = &mut design.circuit_mut().device_models[0].pins;
    let index = pins.iter().position(|p| p.pin == *second.pin()).unwrap();
    let gone = pins.remove(index);
    rejected_edit(
        &mut design,
        DesignBuildError::UnknownPin {
            instance: "R".into(),
            pin: "2".into(),
        },
        constrain,
    );
    design.circuit_mut().device_models[0]
        .pins
        .insert(index, gone);
    constrain(&mut design).unwrap();
}

/// Missing pads, repeated pin mappings and ambiguous physical identities
/// must not create either a rule or a trace. A repaired board can retry.
#[test]
fn live_distance_anchors_require_complete_footprints() {
    let (mut design, part) = distance_design();
    let first = part.pin("1").unwrap();
    let second = part.pin("2").unwrap();
    let pins = |d: &mut Design| {
        d.constrain(PlacementRule::pin_within_distance(
            "pins",
            &first,
            &second,
            2.into(),
        ))
    };
    let pads = |d: &mut Design| {
        d.constrain(PlacementRule::pad_within_distance(
            "pads",
            &part,
            "1",
            &part,
            "2",
            2.into(),
        ))
    };
    let reject_pins = |d: &mut Design| {
        rejected_edit(
            d,
            DesignBuildError::InvalidPlacementConstraint("pins".into()),
            pins,
        )
    };
    let reject_both = |d: &mut Design| {
        reject_pins(d);
        rejected_edit(
            d,
            DesignBuildError::InvalidPlacementConstraint("pads".into()),
            pads,
        );
    };
    let patterns = &mut design.layout_mut().land_patterns;
    patterns.push(patterns[0].clone());
    reject_both(&mut design);
    design.layout_mut().land_patterns.pop();
    let physical = &mut design.layout_mut().land_patterns[0].pads;
    physical.push(physical[0].clone());
    reject_both(&mut design);
    design.layout_mut().land_patterns[0].pads.pop();
    let removed = design.layout_mut().land_patterns[0].pads.remove(0);
    reject_both(&mut design);
    design.layout_mut().land_patterns[0].pads.insert(0, removed);
    let maps = &mut design.layout_mut().land_patterns[0].pin_map;
    maps.push(maps[0].clone());
    reject_pins(&mut design);
    design.layout_mut().land_patterns[0].pin_map.pop();
    let bindings = &mut design.circuit_mut().instances[0].pins;
    bindings.push(bindings[0].clone());
    reject_pins(&mut design);
    design.circuit_mut().instances[0].pins.pop();
    pins(&mut design).unwrap();
    pads(&mut design).unwrap();
    assert!(
        design
            .layout()
            .resolve_placement_constraints(design.circuit())
            .is_satisfied()
    );
    assert!(design.finish().is_ok());
}

/// Pin one uses centers at x=3 and x=1. Its mean is three units from
/// pin two at x=5. Dropping the missing center would wrongly accept two.
#[test]
fn live_distance_uses_every_mapped_pad() {
    let (mut design, part) = distance_design();
    let first = part.pin("1").unwrap();
    let second = part.pin("2").unwrap();
    let constraint =
        |id, limit: i64| PlacementRule::pin_within_distance(id, &second, &first, limit.into());
    let pattern = &mut design.layout_mut().land_patterns[0];
    let mut mapping = pattern
        .pin_map
        .iter()
        .find(|m| &m.pin == first.pin())
        .unwrap()
        .clone();
    mapping.pad = hypercircuit::PadId::new("3").unwrap();
    let mut extra = pattern.pads[0].clone();
    extra.id = mapping.pad.clone();
    extra.center = point(-3, 0);
    pattern.pin_map.push(mapping);
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidPlacementConstraint("at-limit".into()),
        |d| d.constrain(constraint("at-limit", 3)),
    );
    design.layout_mut().land_patterns[0].pads.push(extra);
    design.constrain(constraint("at-limit", 3)).unwrap();
    let good = design
        .layout()
        .resolve_placement_constraints(design.circuit());
    assert!(good.is_satisfied(), "{good:?}");
    design.constrain(constraint("too-short", 2)).unwrap();
    let measured = design
        .layout()
        .resolve_placement_constraints(design.circuit());
    assert_eq!(
        measured.issues,
        [PlacementResolutionIssue::OutsideDistance(
            PlacementConstraintId::new("too-short").unwrap()
        )]
    );
    design.layout_mut().land_patterns[0].pads.pop();
    let issues = design.check().layout.issues;
    for id in ["at-limit", "too-short"] {
        assert!(issues.contains(
            &hypercircuit::LayoutValidationIssue::InvalidPlacementConstraint(
                PlacementConstraintId::new(id).unwrap()
            )
        ));
    }
    let blocked = design
        .layout()
        .resolve_placement_constraints(design.circuit());
    assert_eq!(blocked.issues, [PlacementResolutionIssue::InvalidLayout]);
    assert_eq!(blocked.placements, design.layout().placements);
}

/// A design-scoped rule ID can be ambiguous even for its original owner.
#[test]
fn live_class_requires_one_parent_and_style() {
    let mut design = admission_design();
    let style = design
        .via_style(ViaStyleRule::new("v", 2.into(), 1.into()))
        .unwrap();
    let parent = design
        .net_class(NetClassRule::new("base", []).preferred_via_style(&style))
        .unwrap();
    let child = |d: &mut Design| d.net_class(NetClassRule::new("derived", []).parent(&parent));
    let classes = &mut design.layout_mut().rules.net_classes;
    classes.push(classes[0].clone());
    assert!(parent.belongs_to(&design));
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, child);
    design.layout_mut().rules.net_classes.pop();
    let styles = &mut design.layout_mut().rules.via_styles;
    styles.push(styles[0].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, |d| {
        d.net_class(NetClassRule::new("direct", []).preferred_via_style(&style))
    });
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, child);
    design.layout_mut().rules.via_styles.pop();
    let removed = design.layout_mut().rules.via_styles.pop().unwrap();
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, child);
    design.layout_mut().rules.via_styles.push(removed);
    child(&mut design).unwrap();
}

/// A broken chain must neither validate its descendant nor suppress a separate via check.
#[test]
fn live_class_validation_survives_a_broken_inheritance_graph() {
    let mut design = admission_design();
    let net = design.signal("held").unwrap();
    let root = design.net_class(NetClassRule::new("base", [])).unwrap();
    let mid = design
        .net_class(NetClassRule::new("mid", [&net]).parent(&root))
        .unwrap();
    let removed = design.layout_mut().rules.net_classes.remove(0);
    let leaf = |d: &mut Design| d.net_class(NetClassRule::new("leaf", []).parent(&mid));
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidNetClass("conflict".into()),
        |d| d.net_class(NetClassRule::new("conflict", [&net])),
    );
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, leaf);
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidNetClass("bad".into()),
        |d| d.net_class(NetClassRule::new("bad", []).preferred_via_geometry(1.into(), 2.into())),
    );
    let (needed, stage) = admission_refusal(Real::one() + symbolic::symbolic_zero(), Real::one());
    rejected_edit(
        &mut design,
        DesignBuildError::UndecidedLayout(
            hypercircuit::LayoutValidationIssue::UndecidedViaDimensions {
                class: hypercircuit::NetClassId::new("unknown").unwrap(),
                needed,
                stage,
            },
        ),
        |d| {
            d.net_class(
                NetClassRule::new("unknown", [])
                    .preferred_via_geometry(Real::one(), Real::one() + symbolic::symbolic_zero()),
            )
        },
    );
    design
        .net_class(NetClassRule::new("independent", []))
        .unwrap();
    design.layout_mut().rules.net_classes.insert(0, removed);
    design.layout_mut().rules.net_classes[0].parent = Some(mid.id().clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, leaf);
    design.layout_mut().rules.net_classes[0].parent = None;
    leaf(&mut design).unwrap();
    assert!(design.layout().rules.resolve_net_classes().is_ok());
}

/// A routed segment on the sole conductor for tuning handle tests.
fn live_route() -> Route {
    Route::new("track", TraceLayer(0), Real::one())
        .line(point(2, 4), point(8, 4))
        .unwrap()
}

/// Provide enough room and positive dimensions for a structurally valid pattern.
fn live_tuning(name: &str, net: &NetHandle) -> LengthTuningRule {
    LengthTuningRule::new(
        name,
        net,
        vec![point(1, 3), point(9, 3), point(9, 6), point(1, 6)],
        10.into(),
        1.into(),
        1.into(),
        2,
    )
}

/// Named route, pair and pattern keys must each resolve without a first-match choice.
#[test]
fn live_tuning_rejects_ambiguous_targets() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let route = design.route(&a, live_route()).unwrap();
    let routes = &mut design.layout_mut().routes;
    routes.push(routes[0].clone());
    let tune = |d: &mut Design| d.length_tuning(live_tuning("a", &a).route(&route));
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, tune);
    design.layout_mut().routes.pop();
    let positive = tune(&mut design).unwrap();
    let negative = design.length_tuning(live_tuning("b", &b)).unwrap();
    let pair = design
        .differential_pair(DifferentialPairRule::new("pair", &a, &b, Real::one()))
        .unwrap();
    let group = |d: &mut Design| {
        d.phase_tuning_group(
            PhaseTuningGroupRule::new("group", [positive.clone(), negative.clone()])
                .differential_pair(&pair),
        )
    };
    let patterns = &mut design.layout_mut().rules.length_tuning_patterns;
    patterns.push(patterns[0].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, group);
    design.layout_mut().rules.length_tuning_patterns.pop();
    let pairs = &mut design.layout_mut().rules.differential_pairs;
    pairs.push(pairs[0].clone());
    rejected_edit(&mut design, DesignBuildError::ForeignHandle, group);
    design.layout_mut().rules.differential_pairs.pop();
    let gone = design.layout_mut().routes.pop().unwrap();
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidPhaseTuningGroup("group".into()),
        group,
    );
    design.layout_mut().routes.push(gone);
    design.layout_mut().routes[0].net = b.id().clone();
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidPhaseTuningGroup("group".into()),
        group,
    );
    design.layout_mut().routes[0].net = a.id().clone();
    group(&mut design).unwrap();
    assert!(design.check().is_valid());
}

#[path = "authoring/dimensions.rs"]
mod dimensions;

#[path = "authoring/schematic_sources.rs"]
mod schematic_sources;
