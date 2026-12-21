//! Wall-clock workloads for graph queries, exact intervals, handoff construction and EDA import.

use std::hint::black_box;
use std::time::Instant;

use hyperparts::{
    AssertionValue, AutorouterOutputRecord, Capability, CapabilityEnvelope, CapabilityInput,
    CapabilityOutput, CapabilityStatus, CircuitJsonSourceRecord, ConnectionDecision,
    EdaAuthoringBundle, EdaExactField, EdaFabricationReadiness, EdaFootprintString, EdaModelStatus,
    EdaPackageMetadata, EdaPackagePin, EdaRouteStatus, ElectricalCompatibilityReport,
    ElectricalFactStatus, ElectricalPolarity, ElectronicPackage, FabricationOutputRecord,
    GeneratedModelReference, MaterialRequirement, PartConstraint, PartFamily, PartGraph, PartId,
    PartQuery, PartQueryEvidence, PhysicalFactStatus, PhysicalPropertyHandle, PhysicsHandoffReport,
    PinFunction, Pinout, Process, ProcessKind, Real, Terminal, TerminalId, ToolPart, VariantId,
    VoltageEnvelope, VoltageRange, import_eda_authoring_bundle,
};

/// Construct a nonempty part ID for a benchmark fixture.
fn id(value: &str) -> PartId {
    PartId::new(value).unwrap()
}

/// Construct a variant key for the synthetic board.
fn variant(value: &str) -> VariantId {
    VariantId::new(value).unwrap()
}

/// Construct a terminal lookup key, including calls made inside timed loops.
fn terminal(value: &str) -> TerminalId {
    TerminalId::new(value).unwrap()
}

/// Build the reusable EDA source fixture cloned on every measured import.
fn eda_bundle() -> EdaAuthoringBundle {
    EdaAuthoringBundle {
        source: hyperparts::SourceRef::new("bench", "tscircuit-authoring").unwrap(),
        part: id("eda:bench-board"),
        variant: variant("A"),
        display_name: "Bench EDA Board".into(),
        circuit_records: vec![
            CircuitJsonSourceRecord {
                id: "R1".into(),
                kind: "resistor".into(),
                reference: Some("R1".into()),
                nets: vec!["VCC".into(), "OUT".into()],
                exact_fields: vec![EdaExactField {
                    field: "resistance".into(),
                    value: Some("10000".into()),
                    unit: Some("ohm".into()),
                }],
            },
            CircuitJsonSourceRecord {
                id: "C1".into(),
                kind: "capacitor".into(),
                reference: Some("C1".into()),
                nets: vec!["VCC".into(), "GND".into()],
                exact_fields: vec![EdaExactField {
                    field: "capacitance".into(),
                    value: Some("100".into()),
                    unit: Some("nF".into()),
                }],
            },
        ],
        footprint: Some(EdaFootprintString {
            handle: "footprint:soic8".into(),
            expression: "soic:pins=8,pitch=1.27mm,width=3.9mm".into(),
        }),
        model_references: vec![GeneratedModelReference {
            handle: "model:soic8-step".into(),
            owner: "hypercad".into(),
            format: "step".into(),
            uri: None,
            units: Some("mm".into()),
            status: EdaModelStatus::Exact,
        }],
        package: Some(EdaPackageMetadata {
            name: "SOIC-8".into(),
            handle: "package:soic8".into(),
            terminal_count: Some(2),
            pins: vec![
                EdaPackagePin {
                    terminal: "vcc".into(),
                    name: "VCC".into(),
                    function: PinFunction::Power,
                    voltage_min: Some("3".into()),
                    voltage_max: Some("5".into()),
                },
                EdaPackagePin {
                    terminal: "gnd".into(),
                    name: "GND".into(),
                    function: PinFunction::Ground,
                    voltage_min: Some("0".into()),
                    voltage_max: Some("0".into()),
                },
            ],
        }),
        routes: vec![AutorouterOutputRecord {
            route_id: "route:vcc".into(),
            net: "VCC".into(),
            geometry_handle: Some("trace:vcc/exact".into()),
            units: Some("mm".into()),
            exact_grid: Some("0.05".into()),
            status: EdaRouteStatus::Exact,
        }],
        fabrication: vec![FabricationOutputRecord {
            artifact_id: "fab:gerbers".into(),
            format: "gerber-x2".into(),
            process: ProcessKind::Pcb,
            readiness: EdaFabricationReadiness::Ready,
            notes: Vec::new(),
        }],
    }
}

/// Time fixed iteration counts and print per-loop durations and checked result totals.
fn main() {
    let part = id("bench-board");
    let rev = variant("A");
    let mut family = PartFamily::new(part.clone(), "Bench Board");
    let mut part_variant = hyperparts::PartVariant::new(rev.clone(), None);
    part_variant.add_terminal(Terminal::new(
        terminal("a"),
        "A",
        ElectricalPolarity::Power,
        Some(VoltageEnvelope::new(Real::from(5), Real::from(5)).unwrap()),
    ));
    part_variant.add_terminal(Terminal::new(
        terminal("b"),
        "B",
        ElectricalPolarity::Power,
        Some(VoltageEnvelope::new(Real::from(5), Real::from(5)).unwrap()),
    ));
    family.insert_variant(part_variant);
    let mut graph = PartGraph::default();
    graph.insert_family(family);

    let iterations = 100_000_u32;
    let runs = iterations as usize;
    let started = Instant::now();
    let mut safe = 0_usize;
    for _ in 0..iterations {
        let result = black_box(&graph)
            .safe_connection((&part, &rev, &terminal("a")), (&part, &rev, &terminal("b")))
            .unwrap();
        if result.value == ConnectionDecision::Safe {
            safe += 1;
        }
    }
    let elapsed = started.elapsed();
    assert_eq!(safe, runs);
    println!(
        "safe_connection_query: {iterations} iterations in {elapsed:?} ({:?}/iter), safe={safe}",
        elapsed / iterations
    );

    let expected = AssertionValue::ExactInterval {
        min: Box::new(Real::from(1)),
        max: Box::new(Real::from(10)),
    };
    let expected_bytes = format!("{expected:?}").len();
    let started = Instant::now();
    let mut debug_bytes = 0_usize;
    for _ in 0..iterations {
        let value = AssertionValue::interval(Real::from(1), Real::from(10)).unwrap();
        assert_eq!(value, expected);
        debug_bytes += black_box(format!("{value:?}")).len();
    }
    let elapsed = started.elapsed();
    assert_eq!(debug_bytes, expected_bytes * runs);
    println!(
        "assertion_interval_validation: {iterations} iterations in {elapsed:?} ({:?}/iter), debug_bytes={debug_bytes}",
        elapsed / iterations
    );

    let source = hyperparts::SourceRef::new("bench", "physics").unwrap();
    let started = Instant::now();
    let mut certified = 0_usize;
    for _ in 0..iterations {
        let handle = PhysicalPropertyHandle::new(
            "hyperphysics",
            "material:bench/density",
            "density",
            Some("kg/m^3".into()),
            PhysicalFactStatus::Certified,
        )
        .unwrap();
        let report = PhysicsHandoffReport {
            part: part.clone(),
            handles: vec![handle],
            requirements: vec![MaterialRequirement {
                key: "density".into(),
                value: AssertionValue::exact_scalar(Real::from(1000)),
                units: Some("kg/m^3".into()),
                conditions: Vec::new(),
                status: PhysicalFactStatus::Certified,
            }],
            environments: Vec::new(),
            thermal_paths: Vec::new(),
            mechanical_load_paths: Vec::new(),
            mass_property_needs: Vec::new(),
            status: PhysicalFactStatus::Certified,
            evidence: PartQueryEvidence::from_fact(source.clone(), "bench physical handoff"),
            unknowns: Vec::new(),
        };
        certified += usize::from(black_box(&report).is_certified_ready());
    }
    let elapsed = started.elapsed();
    assert_eq!(certified, runs);
    println!(
        "physics_handoff_construction: {iterations} iterations in {elapsed:?} ({:?}/iter), certified={certified}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut without_internal_detail = 0_usize;
    for _ in 0..iterations {
        let report = ElectricalCompatibilityReport {
            part: part.clone(),
            package: Some(ElectronicPackage {
                name: "SOT-23".into(),
                handle: "package:sot-23".into(),
                terminal_count: Some(3),
                status: ElectricalFactStatus::Certified,
            }),
            pinout: vec![Pinout {
                terminal: terminal("vcc"),
                name: "VCC".into(),
                function: PinFunction::Power,
                voltage: Some(VoltageRange::new(Real::from(3), Real::from(5)).unwrap()),
                current: None,
                status: ElectricalFactStatus::Certified,
            }],
            pin_maps: Vec::new(),
            die_ports: Vec::new(),
            die_nets: Vec::new(),
            power_intent: None,
            absolute_maximum_ratings: Vec::new(),
            recommended_operating_conditions: Vec::new(),
            status: ElectricalFactStatus::Unknown,
            evidence: PartQueryEvidence::from_fact(source.clone(), "bench electrical handoff"),
            unknowns: vec!["internal die detail unavailable".into()],
        };
        without_internal_detail += usize::from(!black_box(&report).has_internal_detail());
    }
    let elapsed = started.elapsed();
    assert_eq!(without_internal_detail, runs);
    println!(
        "electrical_handoff_construction: {iterations} iterations in {elapsed:?} ({:?}/iter), without_internal_detail={without_internal_detail}",
        elapsed / iterations
    );

    let mut capability_graph = PartGraph::default();
    capability_graph.add_capability(Capability {
        tool: ToolPart {
            handle: "tool:bench-router".into(),
            part: None,
            name: "Bench router".into(),
        },
        process: Process {
            handle: "process:profile-cut".into(),
            kind: ProcessKind::Subtractive,
            name: "Profile cut".into(),
        },
        inputs: vec![CapabilityInput {
            role: "stock".into(),
            handle: "stock:panel".into(),
            quantity: AssertionValue::exact_scalar(Real::from(1)),
        }],
        outputs: vec![CapabilityOutput {
            role: "part".into(),
            handle: "part:panel".into(),
            quantity: AssertionValue::exact_scalar(Real::from(1)),
        }],
        envelope: CapabilityEnvelope {
            materials: vec!["plywood".into()],
            conditions: Vec::new(),
            safety_limits: Vec::new(),
            status: CapabilityStatus::NeedsReview,
        },
        tolerances: Vec::new(),
        fixtures: Vec::new(),
        consumables: Vec::new(),
        calibration: None,
        evidence: PartQueryEvidence::from_fact(source, "bench capability"),
        status: CapabilityStatus::NeedsReview,
    });
    let started = Instant::now();
    let mut declarations = 0_usize;
    for _ in 0..iterations {
        let matches = black_box(&capability_graph).capabilities_for_target("part:panel");
        assert_eq!(matches.len(), 1);
        assert_eq!(matches[0].status, CapabilityStatus::NeedsReview);
        declarations += matches.len();
    }
    let elapsed = started.elapsed();
    assert_eq!(declarations, runs);
    println!(
        "capability_target_query: {iterations} iterations in {elapsed:?} ({:?}/iter), declarations={declarations}",
        elapsed / iterations
    );

    for index in 0..256 {
        capability_graph.insert_family(PartFamily::new(
            id(&format!("bench-family-{index:03}")),
            format!("Bench Family {index:03}"),
        ));
    }
    let capability_part_query = PartQuery {
        constraints: vec![PartConstraint::HasCapabilityTarget("part:panel".into())],
    };
    let query_iterations = 1_000_u32;
    for (index, candidate) in capability_graph
        .query_parts(&capability_part_query)
        .candidates
        .iter()
        .enumerate()
    {
        assert_eq!(candidate.value, id(&format!("bench-family-{index:03}")));
        assert_eq!(candidate.rank, 3);
        assert_eq!(
            candidate.evidence.status,
            hyperparts::QueryMatchStatus::ExactMatch
        );
    }
    let started = Instant::now();
    let mut matched_families = 0_usize;
    for _ in 0..query_iterations {
        let result = black_box(&capability_graph).query_parts(black_box(&capability_part_query));
        assert_eq!(result.candidates.len(), 256);
        matched_families += result.candidates.len();
    }
    let elapsed = started.elapsed();
    assert_eq!(matched_families, 256 * query_iterations as usize);
    println!(
        "capability_constrained_part_query: {query_iterations} iterations in {elapsed:?} ({:?}/iter), matched_families={matched_families}",
        elapsed / query_iterations
    );

    let part_query = PartQuery {
        constraints: vec![PartConstraint::FamilyNameContains("Bench".into())],
    };
    let started = Instant::now();
    let mut named_families = 0_usize;
    for _ in 0..iterations {
        let result = black_box(&graph).query_parts(black_box(&part_query));
        assert_eq!(result.candidates.len(), 1);
        assert_eq!(result.candidates[0].value, part);
        named_families += result.candidates.len();
    }
    let elapsed = started.elapsed();
    assert_eq!(named_families, runs);
    println!(
        "part_query: {iterations} iterations in {elapsed:?} ({:?}/iter), named_families={named_families}",
        elapsed / iterations
    );

    let eda = eda_bundle();
    assert!(import_eda_authoring_bundle(eda.clone()).is_exact_ready());
    let started = Instant::now();
    let mut parsed_assertions = 0_usize;
    for _ in 0..iterations {
        let result = import_eda_authoring_bundle(black_box(eda.clone()));
        assert_eq!(result.status, hyperparts::EdaIntakeStatus::Accepted);
        assert_eq!(result.import_report.parsed_assertions.len(), 19);
        assert_eq!(result.geometry_handoffs.len(), 1);
        assert_eq!(result.circuit_handoffs.len(), 2);
        assert_eq!(result.route_handoffs.len(), 1);
        assert_eq!(result.drc_handoffs.len(), 1);
        parsed_assertions += result.import_report.parsed_assertions.len();
    }
    let elapsed = started.elapsed();
    assert_eq!(parsed_assertions, 19 * runs);
    println!(
        "eda_authoring_intake_import: {iterations} iterations in {elapsed:?} ({:?}/iter), parsed_assertions={parsed_assertions}",
        elapsed / iterations
    );
}
