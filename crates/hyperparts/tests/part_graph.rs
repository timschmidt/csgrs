//! Public graph, provenance, electrical decision and EDA handoff regression fixtures.
use hyperparts::{
    AbsoluteMaximumRating, AspectKind, Assertion, AssertionCondition, AssertionConfidence,
    AssertionValue, AutorouterOutputRecord, CalibrationState, Capability, CapabilityEnvelope,
    CapabilityInput, CapabilityOutput, CapabilityStatus, CircuitJsonSourceRecord,
    CompatibilityClass, CompatibilityKind, CompatibilityRelation, ComplianceClaim,
    ConnectionDecision, ConsumableRequirement, EdaAuthoringBundle, EdaExactField,
    EdaFabricationReadiness, EdaFootprintString, EdaHandoffStatus, EdaIntakeStatus, EdaModelStatus,
    EdaPackageMetadata, EdaPackagePin, EdaRouteStatus, ElectricalCompatibilityReport,
    ElectricalFactStatus, ElectricalPolarity, ElectronicPackage, FabricationOutputRecord,
    FixtureRequirement, GeneralPartAssertion, GeneratedModelReference, GeometryHandle,
    GeometryHandoffReport, GeometryStatus, GridFeature, GridSystem, ImportIssue, ImportIssueKind,
    ImportReport, ImportTargetKind, InteractionKind, Interface, InterfaceKind,
    ManufacturerPartNumber, ManufacturingRoute, MassPropertyNeed, MaterialRequirement,
    MechanicalLoadPath, MountingFeature, MountingPattern, Operation, PartAspect, PartAssertion,
    PartConstraint, PartFamily, PartGraph, PartId, PartKnowledgeReport, PartQuery,
    PartQueryEvidence, PhysicalFactStatus, PhysicalPropertyHandle, PhysicsHandoffReport,
    PinFunction, PinMap, Pinout, PowerDomain, PowerIntent, Process, ProcessCapability, ProcessKind,
    ProcurementOffer, Real, RecommendedOperatingCondition, ReferenceDesignatorClass, Relationship,
    RelationshipKind, SafeConnectionReport, ShapeSource, SourceRef, SourceRevision, SupplierSku,
    SupplyRail, Terminal, TerminalId, TerminalRole, ThermalPath, ToleranceEnvelope, ToolCapability,
    ToolPart, VariantId, VoltageEnvelope, VoltageRange, import_eda_authoring_bundle,
};
use proptest::prelude::*;

/// Name the fixture library as the authority for synthetic records.
fn source() -> SourceRef {
    SourceRef::new("fixture", "library").unwrap()
}

/// Build a nonempty fixture family identifier.
fn part(id: &str) -> PartId {
    PartId::new(id).unwrap()
}

/// Build a nonempty fixture variant identifier.
fn variant(id: &str) -> VariantId {
    VariantId::new(id).unwrap()
}

/// Build a nonempty fixture terminal identifier.
fn terminal(id: &str) -> TerminalId {
    TerminalId::new(id).unwrap()
}

/// Construct an ordered closed envelope from integral fixture endpoints.
fn voltage(min: i32, max: i32) -> VoltageEnvelope {
    VoltageEnvelope::new(Real::from(min), Real::from(max)).unwrap()
}

/// Preserve three compatibility links and their source fact when mapping a resistor symbol through package and device.
#[test]
fn kicad_style_symbol_footprint_package_device_mapping_keeps_evidence() {
    let mut graph = PartGraph::default();
    let resistor_symbol = part("kicad:symbol:R");
    let resistor_footprint = part("kicad:footprint:R_0603");
    let package = part("package:0603");
    let device = part("device:rc0603fr");

    for id in [&resistor_symbol, &resistor_footprint, &package, &device] {
        graph.insert_family(PartFamily::new(id.clone(), id.as_str()));
    }

    let evidence = PartQueryEvidence::from_fact(source(), "symbol-footprint-package-device");
    graph.add_compatibility(CompatibilityRelation {
        left: resistor_symbol.clone(),
        right: resistor_footprint.clone(),
        kind: CompatibilityKind::SymbolFootprint,
        evidence: evidence.clone(),
    });
    graph.add_compatibility(CompatibilityRelation {
        left: resistor_footprint,
        right: package.clone(),
        kind: CompatibilityKind::FootprintPackage,
        evidence: evidence.clone(),
    });
    graph.add_compatibility(CompatibilityRelation {
        left: package,
        right: device,
        kind: CompatibilityKind::PackageDevice,
        evidence,
    });

    assert_eq!(graph.compatibility().len(), 3);
    assert_eq!(
        graph.compatibility()[0].evidence.facts,
        vec!["symbol-footprint-package-device"]
    );
}

/// Check signal evidence, power-to-ground exclusion and disjoint rail rejection.
#[test]
fn safe_connection_uses_polarity_and_exact_voltage_envelopes() {
    let mut graph = PartGraph::default();
    let board = part("board");
    let rev = variant("A");
    let mut family = PartFamily::new(board.clone(), "Board");
    let mut board_variant = hyperparts::PartVariant::new(rev.clone(), None);
    board_variant.add_terminal(Terminal::new(
        terminal("5v"),
        "5V",
        ElectricalPolarity::Power,
        Some(voltage(5, 5)),
    ));
    board_variant.add_terminal(Terminal::new(
        terminal("3v3"),
        "3V3",
        ElectricalPolarity::Power,
        Some(voltage(3, 3)),
    ));
    board_variant.add_terminal(Terminal::new(
        terminal("gnd"),
        "GND",
        ElectricalPolarity::Ground,
        None,
    ));
    board_variant.add_terminal(Terminal::new(
        terminal("sda"),
        "SDA",
        ElectricalPolarity::Signal,
        None,
    ));
    board_variant.add_terminal(Terminal::new(
        terminal("scl"),
        "SCL",
        ElectricalPolarity::Signal,
        None,
    ));
    assert!(
        board_variant
            .terminal(&terminal("sda"))
            .unwrap()
            .pin_function()
            .is_none()
    );
    board_variant.add_interface(Interface::new(
        "i2c",
        InterfaceKind::Electrical,
        vec![terminal("sda"), terminal("scl")],
    ));
    family.insert_variant(board_variant);
    graph.insert_family(family);

    let safe_signal = graph
        .safe_connection(
            (&board, &rev, &terminal("sda")),
            (&board, &rev, &terminal("scl")),
        )
        .unwrap();
    assert_eq!(safe_signal.value, ConnectionDecision::Safe);
    assert!(!safe_signal.evidence.facts.is_empty());

    let unsafe_power_ground = graph
        .safe_connection(
            (&board, &rev, &terminal("5v")),
            (&board, &rev, &terminal("gnd")),
        )
        .unwrap();
    assert_eq!(unsafe_power_ground.value, ConnectionDecision::Unsafe);

    let mismatched_rails = graph
        .safe_connection(
            (&board, &rev, &terminal("5v")),
            (&board, &rev, &terminal("3v3")),
        )
        .unwrap();
    assert_eq!(mismatched_rails.value, ConnectionDecision::Unsafe);
}

/// Editing either public endpoint after construction invalidates its original ordering proof.
#[test]
fn reversed_public_voltage_bounds_have_no_overlap_verdict() {
    let mut envelope = voltage(3, 5);
    envelope.min = Real::from(6);
    let mut range = VoltageRange::new(Real::from(3), Real::from(5)).unwrap();
    range.max = Real::from(2);
    for (min, max) in [(0, 10), (7, 8)] {
        let other = voltage(min, max);
        let rating = VoltageRange::new(Real::from(min), Real::from(max)).unwrap();
        assert_eq!(envelope.overlaps(&other), None);
        assert_eq!(other.overlaps(&envelope), None);
        assert_eq!(range.overlaps(&rating), None);
        assert_eq!(rating.overlaps(&range), None);
    }
}

/// Reject a reversed rail inside a valid supply range even when both cross-bound tests pass.
#[test]
fn reversed_public_voltage_bounds_return_a_graph_error() {
    let board = part("board");
    let rev = variant("A");
    let bad = terminal("bad");
    let supply = terminal("supply");
    let mut record = hyperparts::PartVariant::new(rev.clone(), None);
    for (id, envelope) in [
        (
            &bad,
            VoltageEnvelope {
                min: Real::from(5),
                max: Real::from(3),
            },
        ),
        (&supply, voltage(0, 10)),
    ] {
        record.add_terminal(Terminal::new(
            id.clone(),
            id.as_str(),
            ElectricalPolarity::Power,
            Some(envelope),
        ));
    }
    let mut family = PartFamily::new(board.clone(), "Board");
    family.insert_variant(record);
    let mut graph = PartGraph::default();
    graph.insert_family(family);
    for (left, right) in [(&bad, &supply), (&supply, &bad)] {
        assert_eq!(
            graph.safe_connection((&board, &rev, left), (&board, &rev, right)),
            Err(hyperparts::PartsError::InvalidVoltageEnvelope),
        );
    }
}

/// Retain an unknown shape assertion alongside import and tool records.
#[test]
fn unknown_import_fields_stay_explicit() {
    let mut variant = hyperparts::PartVariant::new(variant("gridbeam-1in"), None);
    variant.add_assertion(PartAssertion::ShapeHandle(Assertion::unknown(source())));
    variant.add_process(ProcessCapability {
        kind: ProcessKind::Subtractive,
        statement: "drilled bolting grid".into(),
    });

    assert!(matches!(
        &variant.assertions()[0],
        PartAssertion::ShapeHandle(assertion) if assertion.value().is_none()
    ));

    let mut graph = PartGraph::default();
    graph.add_tool(ToolCapability {
        tool: "manual-drill".into(),
        capability: ProcessCapability {
            kind: ProcessKind::Inspection,
            statement: "hole spacing check".into(),
        },
    });
    graph.add_import_report(ImportReport {
        source: source(),
        target: ImportTargetKind::KiCad,
        imported_family_count: 1,
        imported_variant_count: 1,
        unknown_field_count: 1,
        parsed_assertions: Vec::new(),
        rejected_fields: Vec::new(),
        lossy_conversions: Vec::new(),
        stale_sources: Vec::new(),
        unresolved_references: Vec::new(),
        license_notes: Vec::new(),
        review_requirements: Vec::new(),
        warnings: vec!["shape handle omitted by fixture".into()],
    });
    assert_eq!(graph.import_reports()[0].unknown_field_count, 1);
    assert_eq!(graph.tools().len(), 1);
}

/// Retrieve authored process statements through their owning variant, in insertion order.
#[test]
fn variant_processes_survive_graph_insertion() {
    let family_id = part("panel");
    let variant_id = variant("A");
    let mut record = hyperparts::PartVariant::new(variant_id.clone(), None);
    let processes = [
        ProcessCapability {
            kind: ProcessKind::Subtractive,
            statement: "drill the panel".into(),
        },
        ProcessCapability {
            kind: ProcessKind::Inspection,
            statement: "check hole spacing".into(),
        },
    ];
    assert!(record.processes().is_empty());
    for process in &processes {
        record.add_process(process.clone());
    }
    let mut family = PartFamily::new(family_id.clone(), "Panel");
    family.insert_variant(record);
    let mut graph = PartGraph::default();
    graph.insert_family(family);
    let stored = graph
        .family(&family_id)
        .unwrap()
        .variant(&variant_id)
        .unwrap();
    assert_eq!(stored.processes(), processes);
    assert!(graph.capabilities().is_empty());
}

/// Inspect structured qualification categories and counts in an authored NopSCADlib report.
#[test]
fn importer_reports_keep_rejected_lossy_stale_and_review_fields_structured() {
    let report = ImportReport {
        source: source(),
        target: ImportTargetKind::NopScadLib,
        imported_family_count: 2,
        imported_variant_count: 3,
        unknown_field_count: 4,
        parsed_assertions: vec![ImportIssue {
            field: "vitamins/resistors".into(),
            kind: ImportIssueKind::Parsed,
            detail: "parsed resistor family table".into(),
        }],
        rejected_fields: vec![ImportIssue {
            field: "module/rendered_preview".into(),
            kind: ImportIssueKind::Rejected,
            detail: "preview is display-only geometry".into(),
        }],
        lossy_conversions: vec![ImportIssue {
            field: "stl/body".into(),
            kind: ImportIssueKind::LossyConversion,
            detail: "mesh retained as lossy artifact".into(),
        }],
        stale_sources: vec![ImportIssue {
            field: "distributor/stock".into(),
            kind: ImportIssueKind::StaleSource,
            detail: "snapshot older than review policy".into(),
        }],
        unresolved_references: vec![ImportIssue {
            field: "footprint:missing".into(),
            kind: ImportIssueKind::UnresolvedReference,
            detail: "footprint library not available".into(),
        }],
        license_notes: vec![ImportIssue {
            field: "source/license".into(),
            kind: ImportIssueKind::LicenseNote,
            detail: "manual review required before redistribution".into(),
        }],
        review_requirements: vec![ImportIssue {
            field: "pin-map".into(),
            kind: ImportIssueKind::ReviewRequired,
            detail: "source omitted package orientation".into(),
        }],
        warnings: vec!["adapter kept all uncertain fields explicit".into()],
    };

    assert_eq!(report.target, ImportTargetKind::NopScadLib);
    assert_eq!(
        report.lossy_conversions[0].kind,
        ImportIssueKind::LossyConversion
    );
    assert_eq!(report.review_requirements.len(), 1);
    assert_eq!(report.unknown_field_count, 4);
}

/// Reject reversed bounds and retain a reviewed interval with its condition, source and revision.
#[test]
fn general_assertions_preserve_ranges_conditions_confidence_and_revision() {
    let src = source();
    let value = AssertionValue::interval(Real::from(5), Real::from(10)).unwrap();
    let assertion = PartAssertion::General(Box::new(GeneralPartAssertion {
        key: "operating-temperature".into(),
        value: value.clone(),
        unit: Some("degC".into()),
        conditions: vec![AssertionCondition {
            label: "airflow".into(),
            value: AssertionValue::Text("still-air".into()),
        }],
        confidence: AssertionConfidence::Reviewed,
        source: src.clone(),
        revision: Some(SourceRevision::new("rev-a", Some("2026-05-18".into())).unwrap()),
    }));

    assert_eq!(
        AssertionValue::interval(Real::from(10), Real::from(5)),
        Err(hyperparts::PartsError::InvalidAssertionRange)
    );
    match assertion {
        PartAssertion::General(general) => {
            assert_eq!(general.value, value);
            assert_eq!(general.conditions.len(), 1);
            assert_eq!(general.confidence, AssertionConfidence::Reviewed);
            assert_eq!(general.source, src);
            assert_eq!(general.revision.unwrap().revision, "rev-a");
        }
        _ => panic!("expected general assertion"),
    }
}

/// Retain exact offered quantity and dated compliance evidence for an unknown claim.
#[test]
fn procurement_compliance_and_knowledge_reports_keep_unknowns_visible() {
    let offer = ProcurementOffer {
        sku: SupplierSku::new("DIGI-123").unwrap(),
        mpn: Some(ManufacturerPartNumber::new("MFG-456").unwrap()),
        quantity: AssertionValue::exact_scalar(Real::from(100)),
        unit_price: AssertionValue::Lossy("0.0123 USD from distributor snapshot".into()),
        currency: Some("USD".into()),
        source: source(),
    };
    let compliance = ComplianceClaim {
        scheme: "RoHS".into(),
        value: AssertionValue::Unknown,
        source: source(),
        revision: Some(SourceRevision::new("2011/65/EU", Some("2022-10-01".into())).unwrap()),
    };
    let report = PartKnowledgeReport {
        status: "needs-review".into(),
        evidence: vec!["supplier snapshot imported".into()],
        unknowns: vec!["RoHS source table omitted value".into()],
        conflicts: Vec::new(),
    };

    assert_eq!(
        offer.quantity,
        AssertionValue::exact_scalar(Real::from(100))
    );
    assert_eq!(compliance.value, AssertionValue::Unknown);
    assert_eq!(
        compliance.revision.unwrap().date.as_deref(),
        Some("2022-10-01")
    );
    assert_eq!(report.unknowns.len(), 1);
}

/// Represent a fastened beam, its part aspect and a described mounting feature.
#[test]
fn aspects_relationships_and_feature_roles_are_part_graph_facts() {
    let mut graph = PartGraph::default();
    let beam = part("gridbeam:beam");
    let bolt = part("gridbeam:bolt");
    let mut family = PartFamily::new(beam.clone(), "Gridbeam");
    let mut beam_variant = hyperparts::PartVariant::new(variant("1x4"), None);
    beam_variant.add_aspect(PartAspect::new("gridbeam:beam/body", AspectKind::Body));
    beam_variant.add_terminal(Terminal::new(
        terminal("hole-a"),
        "Hole A",
        ElectricalPolarity::Passive,
        None,
    ));
    family.insert_variant(beam_variant);
    graph.insert_family(family);
    graph.insert_family(PartFamily::new(bolt, "Bolt"));

    graph.add_relationship(Relationship {
        left: "gridbeam:beam/hole-a".into(),
        right: "gridbeam:bolt/thread".into(),
        kind: RelationshipKind::Fastens,
        compatibility: CompatibilityClass::Certified,
        interaction: InteractionKind::Mechanical,
        evidence: PartQueryEvidence::from_fact(source(), "gridbeam hole accepts bolt"),
    });

    let feature = MountingFeature {
        handle: "gridbeam:beam/hole-a".into(),
        descriptor: "1in grid hole".into(),
    };

    assert_eq!(graph.relationships().len(), 1);
    assert_eq!(graph.relationships()[0].kind, RelationshipKind::Fastens);
    assert_eq!(
        graph
            .family(&beam)
            .unwrap()
            .variant(&variant("1x4"))
            .unwrap()
            .aspects()
            .len(),
        1
    );
    assert_eq!(feature.descriptor, "1in grid hole");
    assert_eq!(TerminalRole::Mounting, TerminalRole::Mounting);
    assert_eq!(ReferenceDesignatorClass::J, ReferenceDesignatorClass::J);
}

/// Check owning handle and declared status on exact and missing geometry reports.
#[test]
fn geometry_handoff_reports_do_not_claim_ownership_or_certainty() {
    let grid = GridSystem {
        name: "gridbeam".into(),
        spacing: "1in".into(),
    };
    let pattern = MountingPattern {
        handle: "gridbeam:beam/pattern".into(),
        features: vec![GridFeature {
            handle: "gridbeam:beam/hole-a".into(),
            grid,
        }],
    };
    let report = GeometryHandoffReport {
        part: part("gridbeam:beam"),
        source: ShapeSource::Grid,
        geometry: Some(GeometryHandle {
            owner: "hypercurve".into(),
            handle: "profile:gridbeam-hole".into(),
            units: Some("inch".into()),
        }),
        status: GeometryStatus::Exact,
        evidence: PartQueryEvidence::from_fact(source(), "grid spacing imported from fixture"),
    };

    assert_eq!(pattern.features.len(), 1);
    assert_eq!(report.geometry.as_ref().unwrap().owner, "hypercurve");
    assert_eq!(report.status, GeometryStatus::Exact);

    let missing = GeometryHandoffReport {
        part: part("ic:closed"),
        source: ShapeSource::ModelArtifact,
        geometry: None,
        status: GeometryStatus::Missing,
        evidence: PartQueryEvidence::from_fact(source(), "datasheet did not include STEP model"),
    };
    assert_eq!(missing.status, GeometryStatus::Missing);
}

/// Reject an empty property identifier and retain an unresolved thermal handoff.
#[test]
fn physics_handoff_requires_explicit_status_and_keeps_unknowns_visible() {
    let density = PhysicalPropertyHandle::new(
        "hyperphysics",
        "material:al6061/density",
        "density",
        Some("kg/m^3".into()),
        PhysicalFactStatus::Certified,
    )
    .unwrap();
    let conductivity = MaterialRequirement {
        key: "thermal-conductivity".into(),
        value: AssertionValue::interval(Real::from(160), Real::from(170)).unwrap(),
        units: Some("W/(m*K)".into()),
        conditions: vec![AssertionCondition {
            label: "temperature".into(),
            value: AssertionValue::exact_scalar(Real::from(293)),
        }],
        status: PhysicalFactStatus::Conditional,
    };
    let report = PhysicsHandoffReport {
        part: part("heatsink:al6061"),
        handles: vec![density.clone()],
        requirements: vec![conductivity],
        environments: Vec::new(),
        thermal_paths: vec![ThermalPath {
            from: "package:top".into(),
            to: "heatsink:base".into(),
            property: Some(density),
            value: AssertionValue::Unknown,
            status: PhysicalFactStatus::Unknown,
        }],
        mechanical_load_paths: vec![MechanicalLoadPath {
            from: "bracket:slot".into(),
            to: "frame:rail".into(),
            direction: "normal".into(),
            load: AssertionValue::Lossy("datasheet says hand-tight".into()),
            status: PhysicalFactStatus::Lossy,
        }],
        mass_property_needs: vec![MassPropertyNeed {
            target: "heatsink:body".into(),
            material: None,
            outputs: vec!["mass".into(), "center_of_mass".into()],
            status: PhysicalFactStatus::Unknown,
        }],
        status: PhysicalFactStatus::Conditional,
        evidence: PartQueryEvidence::from_fact(source(), "thermal path imported from fixture"),
        unknowns: vec!["contact resistance omitted".into()],
    };

    assert_eq!(
        PhysicalPropertyHandle::new(
            "",
            "material:al6061/density",
            "density",
            Some("kg/m^3".into()),
            PhysicalFactStatus::Certified,
        ),
        Err(hyperparts::PartsError::EmptyIdentifier)
    );
    assert!(!report.is_certified_ready());
    assert_eq!(report.thermal_paths[0].value, AssertionValue::Unknown);
    assert_eq!(
        report.mechanical_load_paths[0].status,
        PhysicalFactStatus::Lossy
    );
}

/// Build a reviewed density requirement and mass request for a PCB coupon.
fn reviewed_density_report() -> PhysicsHandoffReport {
    let density = PhysicalPropertyHandle::new(
        "hyperphysics",
        "material:fr4/density",
        "density",
        Some("kg/m^3".into()),
        PhysicalFactStatus::Exact,
    )
    .unwrap();
    PhysicsHandoffReport {
        part: part("pcb:coupon"),
        handles: vec![density.clone()],
        requirements: vec![MaterialRequirement {
            key: "density".into(),
            value: AssertionValue::exact_scalar(Real::from(1850)),
            units: Some("kg/m^3".into()),
            conditions: Vec::new(),
            status: PhysicalFactStatus::Certified,
        }],
        environments: Vec::new(),
        thermal_paths: Vec::new(),
        mechanical_load_paths: Vec::new(),
        mass_property_needs: vec![MassPropertyNeed {
            target: "pcb:coupon/body".into(),
            material: Some(density),
            outputs: vec!["mass".into()],
            status: PhysicalFactStatus::Certified,
        }],
        status: PhysicalFactStatus::Certified,
        evidence: PartQueryEvidence::from_fact(source(), "density reviewed from material card"),
        unknowns: Vec::new(),
    }
}

/// A certified record still needs a nonempty identity for each supplied property handle.
#[test]
fn physics_readiness_rechecks_property_handle_identity() {
    let mut report = reviewed_density_report();
    let handle = report.handles[0].clone();
    report.handles[0].owner.clear();
    assert!(!report.is_certified_ready());

    report.handles.clear();
    report.mass_property_needs[0]
        .material
        .as_mut()
        .unwrap()
        .property
        .clear();
    assert!(!report.is_certified_ready());
    report.mass_property_needs[0].material = None;

    let mut edited = handle.clone();
    edited.handle.clear();
    report.thermal_paths.push(ThermalPath {
        from: "package".into(),
        to: "board".into(),
        property: Some(edited),
        value: AssertionValue::exact_scalar(Real::one()),
        status: PhysicalFactStatus::Exact,
    });
    assert!(!report.is_certified_ready());
    report.thermal_paths[0].property = Some(handle);
    assert!(report.is_certified_ready());
}

/// A zero by the sine addition formula whose strict scalar sign currently requires refinement.
fn unresolved_sine_sum_identity() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// A reversed requirement or an unresolved condition cannot supply an exact closed interval.
#[test]
fn physics_readiness_rechecks_current_interval_order() {
    let mut report = reviewed_density_report();
    let interval = AssertionValue::interval(Real::from(-1), Real::one()).unwrap();
    report.requirements[0].value = interval;
    assert!(report.is_certified_ready());
    let AssertionValue::ExactInterval { min, .. } = &mut report.requirements[0].value else {
        unreachable!()
    };
    **min = Real::from(2);
    assert!(!report.is_certified_ready());

    report.requirements[0].value = AssertionValue::Text("specified by supplier".into());
    let zero = unresolved_sine_sum_identity();
    assert_eq!(
        AssertionValue::interval(zero.clone(), Real::zero()),
        Err(hyperparts::PartsError::UndecidedIntervalOrder {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        })
    );
    report.requirements[0].conditions.push(AssertionCondition {
        label: "temperature".into(),
        value: AssertionValue::ExactInterval {
            min: Box::new(zero),
            max: Box::new(Real::zero()),
        },
    });
    assert!(!report.is_certified_ready());
    report.requirements[0].conditions[0].value =
        AssertionValue::interval(Real::zero(), Real::zero()).unwrap();
    assert!(report.is_certified_ready());
}

/// Accept the populated physics handoff with certified requirements.
#[test]
fn exact_physics_report_is_ready_only_when_requirements_are_certified() {
    let mut report = reviewed_density_report();

    assert!(report.is_certified_ready());

    let known = AssertionValue::exact_scalar(Real::one());
    report.mass_property_needs[0]
        .material
        .as_mut()
        .unwrap()
        .status = PhysicalFactStatus::Lossy;
    assert!(!report.is_certified_ready());
    report.mass_property_needs[0]
        .material
        .as_mut()
        .unwrap()
        .status = PhysicalFactStatus::Exact;
    report.environments.push(hyperparts::EnvironmentalEnvelope {
        temperature: known.clone(),
        humidity: known.clone(),
        pressure: known.clone(),
        conditions: Vec::new(),
        status: PhysicalFactStatus::Conditional,
    });
    assert!(!report.is_certified_ready());
    report.environments[0].status = PhysicalFactStatus::Certified;
    report.thermal_paths.push(ThermalPath {
        from: "top".into(),
        to: "base".into(),
        property: None,
        value: AssertionValue::Unknown,
        status: PhysicalFactStatus::Certified,
    });
    assert!(!report.is_certified_ready());
    report.thermal_paths[0].value = known.clone();
    report.mechanical_load_paths.push(MechanicalLoadPath {
        from: "base".into(),
        to: "frame".into(),
        direction: "normal".into(),
        load: known.clone(),
        status: PhysicalFactStatus::Unknown,
    });
    assert!(!report.is_certified_ready());
    report.mechanical_load_paths[0].status = PhysicalFactStatus::Exact;
    assert!(report.is_certified_ready());
    report.environments[0].conditions.push(AssertionCondition {
        label: "ambient".into(),
        value: known.clone(),
    });
    let fields: [fn(&mut PhysicsHandoffReport) -> &mut AssertionValue; 6] = [
        |r| &mut r.environments[0].temperature,
        |r| &mut r.environments[0].humidity,
        |r| &mut r.environments[0].pressure,
        |r| &mut r.environments[0].conditions[0].value,
        |r| &mut r.thermal_paths[0].value,
        |r| &mut r.mechanical_load_paths[0].load,
    ];
    for field in fields {
        *field(&mut report) = AssertionValue::ExactInterval {
            min: Box::new(Real::one()),
            max: Box::new(Real::zero()),
        };
        assert!(!report.is_certified_ready());
        *field(&mut report) = known.clone();
        assert!(report.is_certified_ready());
    }
    report.requirements[0].conditions.push(AssertionCondition {
        label: "temperature".into(),
        value: AssertionValue::Lossy("rounded".into()),
    });
    assert!(!report.is_certified_ready());
}

/// Preserve unknown die internals despite a known pinout and reject reversed voltage ratings.
#[test]
fn electronics_report_keeps_closed_ic_internal_structure_unknown() {
    let vcc = terminal("vcc");
    let gnd = terminal("gnd");
    let rail = VoltageRange::new(Real::from(3), Real::from(5)).unwrap();
    let report = ElectricalCompatibilityReport {
        part: part("ic:closed-opamp"),
        package: Some(ElectronicPackage {
            name: "SOIC-8".into(),
            handle: "package:soic-8".into(),
            terminal_count: Some(8),
            status: ElectricalFactStatus::Certified,
        }),
        pinout: vec![
            Pinout {
                terminal: vcc.clone(),
                name: "VCC".into(),
                function: PinFunction::Power,
                voltage: Some(rail.clone()),
                current: None,
                status: ElectricalFactStatus::Certified,
            },
            Pinout {
                terminal: gnd.clone(),
                name: "GND".into(),
                function: PinFunction::Ground,
                voltage: Some(VoltageRange::new(Real::from(0), Real::from(0)).unwrap()),
                current: None,
                status: ElectricalFactStatus::Certified,
            },
        ],
        pin_maps: vec![PinMap {
            package_terminal: vcc.clone(),
            internal: AssertionValue::Unknown,
            status: ElectricalFactStatus::Unknown,
        }],
        die_ports: Vec::new(),
        die_nets: Vec::new(),
        power_intent: Some(PowerIntent {
            domains: vec![PowerDomain {
                name: "analog".into(),
                rails: vec![SupplyRail {
                    name: "VCC".into(),
                    voltage: rail,
                    terminals: vec![vcc],
                    status: ElectricalFactStatus::Certified,
                }],
                grounds: Vec::new(),
                status: ElectricalFactStatus::Certified,
            }],
            requirements: vec!["decouple close to package".into()],
            status: ElectricalFactStatus::Conditional,
        }),
        absolute_maximum_ratings: vec![AbsoluteMaximumRating {
            key: "supply-voltage".into(),
            value: AssertionValue::interval(Real::from(-1), Real::from(7)).unwrap(),
            units: Some("V".into()),
            conditions: Vec::new(),
            status: ElectricalFactStatus::Certified,
        }],
        recommended_operating_conditions: vec![RecommendedOperatingCondition {
            key: "supply-voltage".into(),
            value: AssertionValue::interval(Real::from(3), Real::from(5)).unwrap(),
            units: Some("V".into()),
            conditions: Vec::new(),
            status: ElectricalFactStatus::Certified,
        }],
        status: ElectricalFactStatus::Unknown,
        evidence: PartQueryEvidence::from_fact(source(), "datasheet has pinout but no die nets"),
        unknowns: vec!["internal die routing unavailable".into()],
    };

    assert!(!report.has_internal_detail());
    assert_eq!(
        VoltageRange::new(Real::from(5), Real::from(3)),
        Err(hyperparts::PartsError::InvalidVoltageEnvelope)
    );
    assert_eq!(report.pin_maps[0].internal, AssertionValue::Unknown);
}

/// Retain a source-declared unknown connection and its reason in an adapter report.
#[test]
fn safe_connection_report_preserves_unknown_reason() {
    let report = SafeConnectionReport {
        left: terminal("shield"),
        right: terminal("chassis"),
        decision: ConnectionDecision::Unknown,
        evidence: PartQueryEvidence::from_fact(source(), "connector shell source incomplete"),
        unknowns: vec!["datasheet omits chassis bonding rule".into()],
    };

    assert_eq!(report.decision, ConnectionDecision::Unknown);
    assert_eq!(report.unknowns.len(), 1);
}

/// Query a drilling capability by tool and target, including an absent target and route qualifications.
#[test]
fn typed_capabilities_are_queryable_from_tool_and_target() {
    let mut graph = PartGraph::default();
    let capability = Capability {
        tool: ToolPart {
            handle: "tool:drill-press".into(),
            part: Some(part("tool:drill-press")),
            name: "Drill press".into(),
        },
        process: Process {
            handle: "process:drill-grid-hole".into(),
            kind: ProcessKind::Subtractive,
            name: "Drill grid hole".into(),
        },
        inputs: vec![CapabilityInput {
            role: "stock".into(),
            handle: "gridbeam:blank".into(),
            quantity: AssertionValue::exact_scalar(Real::from(1)),
        }],
        outputs: vec![CapabilityOutput {
            role: "feature".into(),
            handle: "gridbeam:hole".into(),
            quantity: AssertionValue::exact_scalar(Real::from(1)),
        }],
        envelope: CapabilityEnvelope {
            materials: vec!["wood".into(), "aluminum".into()],
            conditions: vec![AssertionCondition {
                label: "spindle-speed".into(),
                value: AssertionValue::interval(Real::from(500), Real::from(2500)).unwrap(),
            }],
            safety_limits: vec![AssertionCondition {
                label: "clamp-required".into(),
                value: AssertionValue::Text("true".into()),
            }],
            status: CapabilityStatus::Conditional,
        },
        tolerances: vec![ToleranceEnvelope {
            target: "gridbeam:hole-spacing".into(),
            tolerance: AssertionValue::interval(Real::from(0), Real::from(1)).unwrap(),
            units: Some("mm".into()),
            conditions: Vec::new(),
            status: CapabilityStatus::Certified,
        }],
        fixtures: vec![FixtureRequirement {
            fixture: "fixture:grid-jig".into(),
            setup: AssertionValue::Text("clamped".into()),
            status: CapabilityStatus::Certified,
        }],
        consumables: vec![ConsumableRequirement {
            consumable: "bit:6mm".into(),
            quantity: AssertionValue::exact_scalar(Real::from(1)),
            units: Some("count".into()),
            status: CapabilityStatus::Certified,
        }],
        calibration: Some(CalibrationState {
            label: "runout".into(),
            value: AssertionValue::interval(Real::from(0), Real::from(1)).unwrap(),
            status: CapabilityStatus::NeedsReview,
        }),
        evidence: PartQueryEvidence::from_fact(source(), "grid jig fixture claim"),
        status: CapabilityStatus::Conditional,
    };
    let mut stock_claim = capability.clone();
    stock_claim.outputs.clear();
    stock_claim.status = CapabilityStatus::NeedsReview;
    stock_claim.evidence = PartQueryEvidence::from_fact(
        SourceRef::new("catalog", "stock-table").unwrap(),
        "stock listed",
    );
    graph.add_capability(stock_claim.clone());
    graph.add_capability(capability.clone());
    graph.add_manufacturing_route(ManufacturingRoute {
        handle: "route:gridbeam-hole".into(),
        target: "gridbeam:hole".into(),
        operations: vec![Operation {
            handle: "op:drill".into(),
            process: capability.process.handle.clone(),
            target: "gridbeam:hole".into(),
        }],
        capabilities: vec![capability],
        unknowns: vec!["operator feed-rate omitted".into()],
        evidence: PartQueryEvidence::from_fact(source(), "manual drill route"),
        status: CapabilityStatus::NeedsReview,
    });
    graph.insert_family(PartFamily::new(part("gridbeam:beam"), "Gridbeam"));
    graph.insert_family(PartFamily::new(part("gridbeam:angle"), "Grid angle"));
    assert_eq!(graph.capabilities_for_tool("tool:drill-press").len(), 2);
    assert_eq!(graph.capabilities_for_target("gridbeam:hole").len(), 1);
    assert!(graph.has_capability_target("gridbeam:hole"));
    assert!(!graph.has_capability_target("gridbeam:missing"));
    let result = graph.query_parts(&PartQuery {
        constraints: vec![
            PartConstraint::HasCapabilityTarget("gridbeam:hole".into()),
            PartConstraint::FamilyNameContains("Grid".into()),
            PartConstraint::HasCapabilityTarget("gridbeam:blank".into()),
        ],
    });
    assert_eq!(result.candidates.len(), 2);
    let stock_note =
        "gridbeam:blank declared by tool:drill-press using process:drill-grid-hole (NeedsReview)";
    for (candidate, id) in result
        .candidates
        .iter()
        .zip(["gridbeam:angle", "gridbeam:beam"])
    {
        assert_eq!(candidate.value, part(id));
        assert_eq!(candidate.rank, 16);
        assert_eq!(
            candidate.evidence.status,
            hyperparts::QueryMatchStatus::ExactMatch
        );
        assert!(
            candidate
                .evidence
                .notes
                .iter()
                .any(|note| note == stock_note)
        );
        assert_eq!(
            candidate.evidence.evidence.sources,
            [source(), stock_claim.evidence.sources[0].clone()]
        );
        assert_eq!(
            candidate.evidence.evidence.facts,
            ["grid jig fixture claim", "stock listed"]
        );
    }
    assert!(
        graph
            .query_parts(&PartQuery {
                constraints: vec![PartConstraint::HasCapabilityTarget(
                    "gridbeam:missing".into(),
                )],
            })
            .candidates
            .is_empty()
    );
    assert_eq!(graph.manufacturing_routes()[0].unknowns.len(), 1);
    assert_eq!(
        graph.capabilities()[1].fixtures[0].status,
        CapabilityStatus::Certified
    );
}

/// Match a board against typed constraints and surface an unsupported custom constraint as unknown.
#[test]
fn part_queries_return_ranked_candidates_and_unknowns() {
    let mut graph = PartGraph::default();
    let board = part("part:bench-board");
    let mut family = PartFamily::new(board.clone(), "Bench Board");
    let mut rev_a = hyperparts::PartVariant::new(variant("A"), None);
    rev_a.add_interface(Interface::new(
        "i2c",
        InterfaceKind::Electrical,
        vec![terminal("sda"), terminal("scl")],
    ));
    rev_a.add_assertion(PartAssertion::ShapeHandle(Assertion::known(
        "hypercurve:board-outline".to_string(),
        source(),
    )));
    family.insert_variant(rev_a);
    graph.insert_family(family);

    let result = graph.query_parts(&PartQuery {
        constraints: vec![
            PartConstraint::FamilyNameContains("Bench".into()),
            PartConstraint::HasInterface,
            PartConstraint::HasGeometry,
        ],
    });
    assert_eq!(result.candidates.len(), 1);
    assert_eq!(result.candidates[0].value, board);
    assert!(result.candidates[0].rank > 0);
    assert!(result.unknowns.is_empty());

    let custom = graph.query_parts(&PartQuery {
        constraints: vec![PartConstraint::Custom("adapter-only".into())],
    });
    assert_eq!(custom.candidates.len(), 0);
    assert_eq!(custom.unknowns[0].field, "adapter-only");
}

/// A fully attributed board with one record for each downstream owner.
fn exact_board_bundle() -> EdaAuthoringBundle {
    let board = part("eda:bench-board");
    let rev = variant("A");
    EdaAuthoringBundle {
        source: source(),
        part: board,
        variant: rev,
        display_name: "Bench Board".into(),
        circuit_records: vec![CircuitJsonSourceRecord {
            id: "R1".into(),
            kind: "resistor".into(),
            reference: Some("R1".into()),
            nets: vec!["VCC".into(), "OUT".into()],
            exact_fields: vec![EdaExactField {
                field: "resistance".into(),
                value: Some("10000".into()),
                unit: Some("ohm".into()),
            }],
        }],
        footprint: Some(EdaFootprintString {
            handle: "footprint:soic8".into(),
            expression: "soic:pins=8,pitch=1.27mm,width=3.9mm,leadform=gullwing".into(),
        }),
        model_references: vec![GeneratedModelReference {
            handle: "model:soic8-step".into(),
            owner: "hypercad".into(),
            format: "step".into(),
            uri: Some("pkg://bench/soic8.step".into()),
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
            notes: vec!["fixture generated release files".into()],
        }],
    }
}

/// Inspect the graph and all four handoffs from an exact board intake, including subsequent geometry qualification.
#[test]
fn eda_authoring_intake_splits_exact_part_circuit_route_and_drc_handoffs() {
    let bundle = exact_board_bundle();
    let board = bundle.part.clone();
    let rev = bundle.variant.clone();
    let mut result = import_eda_authoring_bundle(bundle);

    assert_eq!(result.status, EdaIntakeStatus::Accepted);
    assert!(result.is_exact_ready());
    assert_eq!(result.import_report.unknown_field_count, 0);
    assert!(result.import_report.rejected_fields.is_empty());
    assert_eq!(result.circuit_handoffs[0].owner, "hypercircuit");
    assert_eq!(result.circuit_handoffs[0].status, EdaHandoffStatus::Exact);
    assert_eq!(
        result.circuit_handoffs[0].exact_parameters[0].value.clone(),
        Real::from(10000)
    );
    assert_eq!(result.route_handoffs[0].owner, "hyperpath");
    assert_eq!(result.route_handoffs[0].status, EdaHandoffStatus::Exact);
    assert_eq!(result.drc_handoffs[0].owner, "hyperdrc");
    assert_eq!(result.drc_handoffs[0].status, EdaHandoffStatus::Certified);
    assert_eq!(result.geometry_handoffs[0].status, GeometryStatus::Exact);

    let imported = result.graph.family(&board).unwrap().variant(&rev).unwrap();
    assert_eq!(
        imported.terminal(&terminal("vcc")).unwrap().polarity(),
        ElectricalPolarity::Power
    );
    assert!(imported.assertions().iter().any(|assertion| {
        matches!(
            assertion,
            PartAssertion::General(general)
                if general.key == "eda.circuit.R1.resistance"
                    && general.value == AssertionValue::exact_scalar(Real::from(10000))
        )
    }));
    assert!(matches!(
        result.graph.import_reports()[0].target,
        ImportTargetKind::Custom(ref target) if target == "tscircuit-authoring"
    ));

    assert!(
        result.geometry_handoffs[0]
            .evidence
            .facts
            .iter()
            .any(|fact| fact.contains("pkg://bench/soic8.step"))
    );
    assert!(
        result.drc_handoffs[0]
            .evidence
            .facts
            .iter()
            .any(|fact| fact == "fixture generated release files")
    );

    // A consumer can update this public handoff after intake.
    result.geometry_handoffs[0].status = GeometryStatus::Certified;
    assert!(result.is_exact_ready());
    result.geometry_handoffs[0].status = GeometryStatus::DisplayOnly;
    assert!(!result.is_exact_ready());
    result.geometry_handoffs[0].status = GeometryStatus::Exact;
    result.geometry_handoffs[0].geometry = None;
    assert!(!result.is_exact_ready());
}

/// Only strictly positive spacings can supply the routing grid, even for a certified source.
#[test]
fn route_grid_rejections_travel_with_the_affected_handoff() {
    for status in [EdaRouteStatus::Exact, EdaRouteStatus::Certified] {
        for grid in ["0", "-1/3", "invalid"] {
            let mut bundle = exact_board_bundle();
            let mut bad = bundle.routes[0].clone();
            bad.route_id = "bad".into();
            bad.exact_grid = Some(grid.into());
            bad.status = status;
            bundle.routes.push(bad);
            let result = import_eda_authoring_bundle(bundle);
            assert_eq!(result.status, EdaIntakeStatus::NeedsReview, "{grid}");
            assert!(!result.is_exact_ready());
            assert_eq!(result.route_handoffs[0].status, EdaHandoffStatus::Exact);
            let handoff = &result.route_handoffs[1];
            assert_eq!(handoff.status, EdaHandoffStatus::NeedsReview);
            assert!(handoff.exact_grid.is_none());
            let issue = result
                .import_report
                .rejected_fields
                .iter()
                .find(|i| i.field == "routes/bad/exact_grid")
                .unwrap();
            assert!(
                handoff
                    .evidence
                    .facts
                    .iter()
                    .any(|fact| fact.contains(&issue.field) && fact.contains(&issue.detail))
            );
        }
    }
}

/// A missing route or missing model namespace cannot publish a usable geometry reference.
#[test]
fn unavailable_route_and_model_references_remain_unresolved() {
    let mut bundle = exact_board_bundle();
    bundle.routes[0].status = EdaRouteStatus::Missing;
    bundle.model_references[0].owner = " ".into();
    let result = import_eda_authoring_bundle(bundle.clone());
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    assert!(!result.is_exact_ready());
    let route = &result.route_handoffs[0];
    assert_eq!(route.status, EdaHandoffStatus::Unknown);
    assert!(route.geometry.is_none());
    assert!(!route.unknowns.is_empty());
    assert!(
        route
            .evidence
            .facts
            .iter()
            .any(|fact| fact.contains("trace:vcc/exact"))
    );
    let model = &result.geometry_handoffs[0];
    assert!(model.geometry.is_none());
    let variant = result
        .graph
        .family(&bundle.part)
        .unwrap()
        .variant(&bundle.variant)
        .unwrap();
    assert!(!variant.assertions().iter().any(|a| matches!(a, PartAssertion::ShapeHandle(h) if h.value() == Some(&bundle.model_references[0].handle))));
    for field in ["routes/route:vcc", "models/model:soic8-step/owner"] {
        assert!(
            result
                .import_report
                .unresolved_references
                .iter()
                .any(|i| i.field == field)
        );
    }
}

/// Re-evaluate each required handoff fact after an independent edit to an accepted result.
#[test]
fn handoff_readiness_rechecks_current_records() {
    let accepted = import_eda_authoring_bundle(exact_board_bundle());
    assert!(accepted.is_exact_ready());
    let check = |field, edit: fn(&mut hyperparts::EdaAuthoringImportResult)| {
        let mut changed = accepted.clone();
        edit(&mut changed);
        assert!(!changed.is_exact_ready(), "{field}");
    };
    check("route grid absent", |r| {
        r.route_handoffs[0].exact_grid = None
    });
    check("route grid zero", |r| {
        r.route_handoffs[0].exact_grid = Some(Real::zero())
    });
    check("route address", |r| {
        r.route_handoffs[0]
            .geometry
            .as_mut()
            .unwrap()
            .handle
            .clear()
    });
    check("route qualification", |r| {
        r.route_handoffs[0]
            .unknowns
            .push("geometry unavailable".into())
    });
    check("circuit parameters", |r| {
        r.circuit_handoffs[0].exact_parameters.clear()
    });
    check("circuit nets", |r| r.circuit_handoffs[0].nets.clear());
    check("circuit qualification", |r| {
        r.circuit_handoffs[0].unknowns.push("missing field".into())
    });
    check("fabrication readiness", |r| {
        r.drc_handoffs[0].readiness = EdaFabricationReadiness::Failed
    });
    check("fabrication qualification", |r| {
        r.drc_handoffs[0].unknowns.push("missing inspection".into())
    });
    check("model owner", |r| {
        r.geometry_handoffs[0]
            .geometry
            .as_mut()
            .unwrap()
            .owner
            .clear()
    });
    check("missing source", |r| {
        r.route_handoffs[0].evidence.sources.clear()
    });
    check("audit evidence removed", |r| {
        r.import_report.parsed_assertions.clear()
    });
    check("audit unknown", |r| r.import_report.unknown_field_count = 1);
}

/// A malformed fraction and division by zero must remain distinguishable after import.
#[test]
fn eda_numeric_failures_retain_the_scalar_cause() {
    let mut bundle = exact_board_bundle();
    bundle.circuit_records[0].exact_fields[0].value = Some("3/b".into());
    bundle.routes[0].exact_grid = Some("3/0".into());
    bundle.package.as_mut().unwrap().pins[0].voltage_min = Some("x".into());
    bundle.footprint.as_mut().unwrap().expression = "soic:pitch=1..3mm".into();
    let result = import_eda_authoring_bundle(bundle);
    let rejected = &result.import_report.rejected_fields;
    let issue = |field| rejected.iter().find(|i| i.field == field).unwrap();
    for (field, cause) in [
        ("circuit/R1/resistance", hyperreal::Problem::BadFraction),
        (
            "routes/route:vcc/exact_grid",
            hyperreal::Problem::DivideByZero,
        ),
        (
            "package/pins/vcc/voltage_min",
            hyperreal::Problem::BadInteger,
        ),
        ("footprint/pitch", hyperreal::Problem::BadDecimal),
    ] {
        assert_eq!(issue(field).kind, ImportIssueKind::Numeric(cause));
    }
    assert_eq!(rejected.len(), 4);
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    assert!(!result.is_exact_ready());
    assert_eq!(result.import_report.unknown_field_count, 0);
    assert_eq!(result.graph.import_reports()[0].rejected_fields, *rejected);
    let residual = &result.circuit_handoffs[0];
    let path = &result.route_handoffs[0];
    assert!(residual.exact_parameters.is_empty());
    assert!(path.exact_grid.is_none());
    assert_eq!(residual.status, EdaHandoffStatus::NeedsReview);
    assert_eq!(path.status, EdaHandoffStatus::NeedsReview);
    for (issue, evidence, cause) in [
        (
            issue("circuit/R1/resistance"),
            &residual.evidence,
            "BadFraction",
        ),
        (
            issue("routes/route:vcc/exact_grid"),
            &path.evidence,
            "DivideByZero",
        ),
    ] {
        assert!(
            evidence
                .facts
                .iter()
                .any(|fact| fact.contains(&issue.field) && fact.contains(cause))
        );
    }
}

/// A refusal to expand a scientific literal as a rational can still yield an exact residual.
#[test]
fn eda_numeric_import_accepts_lazy_scientific_parameters() {
    let text = "-1e-100000000000000000000";
    assert_eq!(
        text.parse::<hyperreal::Rational>(),
        Err(hyperreal::Problem::Exhausted)
    );
    let mut bundle = exact_board_bundle();
    bundle.circuit_records[0].exact_fields[0].value = Some(text.into());
    let result = import_eda_authoring_bundle(bundle);
    assert!(result.is_exact_ready());
    let parameters = &result.circuit_handoffs[0].exact_parameters;
    assert_eq!(parameters.len(), 1);
    assert_eq!(parameters[0].field, "resistance");
    assert!(parameters[0].value.exact_rational_ref().is_none());
    assert_eq!(
        parameters[0].value.structural_facts().sign,
        Some(hyperreal::RealSign::Negative)
    );
}

/// A tiny positive grid remains exact. Omission leaves the original route geometry classification inspectable.
#[test]
fn positive_and_omitted_route_grids_preserve_geometry_evidence() {
    let mut bundle = exact_board_bundle();
    bundle.routes[0].exact_grid = Some("1e-400".into());
    let result = import_eda_authoring_bundle(bundle.clone());
    assert!(result.is_exact_ready());
    let ratio = format!("1/1{}", "0".repeat(400));
    assert_eq!(
        result.route_handoffs[0].exact_grid,
        Some(ratio.parse().unwrap())
    );
    for (status, expected) in [
        (EdaRouteStatus::Exact, EdaHandoffStatus::Unknown),
        (EdaRouteStatus::Certified, EdaHandoffStatus::Certified),
    ] {
        bundle.routes[0].status = status;
        bundle.routes[0].exact_grid = None;
        let result = import_eda_authoring_bundle(bundle.clone());
        let route = &result.route_handoffs[0];
        assert_eq!(result.status, EdaIntakeStatus::AcceptedWithUnknowns);
        assert!(!result.is_exact_ready());
        assert_eq!(route.status, expected);
        assert!(route.exact_grid.is_none());
        assert!(route.geometry.is_some());
        assert!(
            route
                .unknowns
                .iter()
                .any(|field| field.contains("exact_grid"))
        );
    }
}

/// Unnamed circuit parameters and blank net entries qualify only their own residual record.
#[test]
fn residual_handoff_requires_named_fields_and_nets() {
    let mut bundle = exact_board_bundle();
    let mut bad = bundle.circuit_records[0].clone();
    bad.id = "partial".into();
    bad.exact_fields[0].field.clear();
    bad.nets.push(" ".into());
    bundle.circuit_records.push(bad);
    let result = import_eda_authoring_bundle(bundle);
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    assert!(!result.is_exact_ready());
    let partial = &result.circuit_handoffs[1];
    assert!(partial.exact_parameters.is_empty());
    assert!(
        partial
            .unknowns
            .iter()
            .any(|u| u.contains("partial/nets[2]"))
    );
    assert!(
        partial
            .evidence
            .facts
            .iter()
            .any(|f| f.contains("parameter name is empty"))
    );
    assert_eq!(result.circuit_handoffs[0].status, EdaHandoffStatus::Exact);
}

/// Scientific notation belongs to the exact coefficient, while a unit beginning with e can remain literal.
#[test]
fn footprint_scientific_coefficients_retain_value_and_unit() {
    let mut bundle = exact_board_bundle();
    let footprint = bundle.footprint.as_mut().unwrap();
    footprint.expression = "qfn:pitch=1e-3mm,offset=-2.5E+2µm,energy=3eV,literal=4 e2".into();
    let result = import_eda_authoring_bundle(bundle.clone());
    assert!(result.is_exact_ready());
    let variant = result
        .graph
        .family(&bundle.part)
        .unwrap()
        .variant(&bundle.variant)
        .unwrap();
    for (key, value, unit) in [
        ("pitch", "1/1000", "mm"),
        ("offset", "-250", "µm"),
        ("energy", "3", "eV"),
        ("literal", "4", "e2"),
    ] {
        let key = format!("eda.footprint.footprint:soic8.{key}");
        let expected = AssertionValue::exact_scalar(value.parse().unwrap());
        assert!(
            variant.assertions().iter().any(|a| matches!(
                a, PartAssertion::General(fact) if fact.key == key && fact.value == expected
                    && fact.unit.as_deref() == Some(unit) && fact.source == bundle.source
            )),
            "{key}"
        );
    }
    for malformed in ["1e+mm", "1e2e-3mm", "1e2.5mm"] {
        bundle.footprint.as_mut().unwrap().expression = format!("qfn:pitch={malformed}");
        let bad = import_eda_authoring_bundle(bundle.clone());
        assert_eq!(bad.status, EdaIntakeStatus::NeedsReview, "{malformed}");
        assert!(
            bad.import_report
                .rejected_fields
                .iter()
                .any(|issue| issue.field == "footprint/pitch")
        );
    }
}

/// Preserve per-owner qualifications and field-specific diagnostics on a defective board bundle.
#[test]
fn eda_authoring_intake_reports_lossy_rejected_unknown_and_unresolved_inputs() {
    let board = part("eda:bad-board");
    let result = import_eda_authoring_bundle(EdaAuthoringBundle {
        source: source(),
        part: board.clone(),
        variant: variant("A"),
        display_name: "".into(),
        circuit_records: vec![CircuitJsonSourceRecord {
            id: "Rbad".into(),
            kind: "resistor".into(),
            reference: Some("R?".into()),
            nets: Vec::new(),
            exact_fields: vec![
                EdaExactField {
                    field: "resistance".into(),
                    value: Some("NaN".into()),
                    unit: Some("ohm".into()),
                },
                EdaExactField {
                    field: "tolerance".into(),
                    value: None,
                    unit: Some("%".into()),
                },
            ],
        }],
        footprint: Some(EdaFootprintString {
            handle: "footprint:bad-qfn".into(),
            expression: "qfn:pins=abc,pitch=1.2.3mm".into(),
        }),
        model_references: vec![GeneratedModelReference {
            handle: "model:preview-stl".into(),
            owner: "browser-preview".into(),
            format: "stl".into(),
            uri: None,
            units: Some("mm".into()),
            status: EdaModelStatus::LossyPreview,
        }],
        package: Some(EdaPackageMetadata {
            name: "QFN".into(),
            handle: "package:qfn".into(),
            terminal_count: Some(4),
            pins: vec![
                EdaPackagePin {
                    terminal: "".into(),
                    name: "bad".into(),
                    function: PinFunction::Unknown,
                    voltage_min: None,
                    voltage_max: None,
                },
                EdaPackagePin {
                    terminal: "io".into(),
                    name: "IO".into(),
                    function: PinFunction::Digital,
                    voltage_min: Some("0".into()),
                    voltage_max: None,
                },
            ],
        }),
        routes: vec![AutorouterOutputRecord {
            route_id: "route:missing".into(),
            net: "IO".into(),
            geometry_handle: None,
            units: Some("mm".into()),
            exact_grid: None,
            status: EdaRouteStatus::Missing,
        }],
        fabrication: vec![FabricationOutputRecord {
            artifact_id: "fab:failed".into(),
            format: "gerber-x2".into(),
            process: ProcessKind::Pcb,
            readiness: EdaFabricationReadiness::Failed,
            notes: Vec::new(),
        }],
    });

    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    assert!(!result.is_exact_ready());
    assert!(result.import_report.unknown_field_count >= 2);
    assert!(!result.import_report.rejected_fields.is_empty());
    assert!(!result.import_report.lossy_conversions.is_empty());
    assert!(!result.import_report.unresolved_references.is_empty());
    assert_eq!(result.circuit_handoffs[0].status, EdaHandoffStatus::Unknown);
    assert_eq!(result.route_handoffs[0].status, EdaHandoffStatus::Unknown);
    assert_eq!(result.drc_handoffs[0].status, EdaHandoffStatus::Rejected);
    assert_eq!(
        result.geometry_handoffs[0].status,
        GeometryStatus::LossyMesh
    );

    let query = result.graph.query_parts(&PartQuery {
        constraints: vec![PartConstraint::HasGeometry],
    });
    assert!(query.candidates.is_empty());
    assert!(
        result
            .import_report
            .rejected_fields
            .iter()
            .any(|issue| issue.field == "footprint/pitch")
    );
    assert!(
        result
            .import_report
            .review_requirements
            .iter()
            .any(|issue| issue.field.contains("display_name"))
    );
}

proptest! {
    /// Compare generated empty and nonempty part IDs against their construction contract.
    #[test]
    fn empty_ids_are_rejected(id in "\\PC*") {
        if id.is_empty() {
            prop_assert!(PartId::new(id).is_err());
        } else {
            prop_assert!(PartId::new(id).is_ok());
        }
    }

    /// Reject a property handle when any generated identity component is empty.
    #[test]
    fn physics_handles_reject_empty_identity_fields(owner in "\\PC*", handle in "\\PC*", property in "\\PC*") {
        let result = PhysicalPropertyHandle::new(
            owner.clone(),
            handle.clone(),
            property.clone(),
            None,
            PhysicalFactStatus::Exact,
        );
        if owner.is_empty() || handle.is_empty() || property.is_empty() {
            prop_assert_eq!(result, Err(hyperparts::PartsError::EmptyIdentifier));
        } else {
            prop_assert!(result.is_ok());
        }
    }

    /// Compare the imported exact value for a generated three-place decimal with its parsed source value.
    #[test]
    fn eda_intake_keeps_decimal_circuit_parameters_exact(whole in 0_i32..10_000, frac in 0_u32..1_000) {
        let decimal = format!("{whole}.{frac:03}");
        let result = import_eda_authoring_bundle(EdaAuthoringBundle {
            source: source(),
            part: part("eda:prop-board"),
            variant: variant("A"),
            display_name: "Property Board".into(),
            circuit_records: vec![CircuitJsonSourceRecord {
                id: "Cprop".into(),
                kind: "capacitor".into(),
                reference: Some("Cprop".into()),
                nets: vec!["A".into(), "B".into()],
                exact_fields: vec![EdaExactField {
                    field: "capacitance".into(),
                    value: Some(decimal.clone()),
                    unit: Some("nF".into()),
                }],
            }],
            footprint: None,
            model_references: Vec::new(),
            package: None,
            routes: Vec::new(),
            fabrication: Vec::new(),
        });

        prop_assert_eq!(result.status, EdaIntakeStatus::Accepted);
        prop_assert_eq!(
            result.circuit_handoffs[0].exact_parameters[0].value.clone(),
            decimal.parse::<Real>().unwrap()
        );
        prop_assert!(result.import_report.rejected_fields.is_empty());
        prop_assert!(result.import_report.lossy_conversions.is_empty());
    }
}

/// Import one partially parsed circuit beside an independent complete record.
/// Each handoff must carry its own certainty when lifted out of the bundle.
#[test]
fn rejected_field_qualifies_only_its_circuit_handoff() {
    let exact = CircuitJsonSourceRecord {
        id: "R2".into(),
        kind: "resistor".into(),
        reference: None,
        nets: vec!["N".into()],
        exact_fields: vec![EdaExactField {
            field: "resistance".into(),
            value: Some("7/3".into()),
            unit: Some("ohm".into()),
        }],
    };
    let mut partial = exact.clone();
    partial.id = "R1".into();
    partial.exact_fields.push(EdaExactField {
        field: "tolerance".into(),
        value: Some("2__5".into()),
        unit: None,
    });
    let result = import_eda_authoring_bundle(EdaAuthoringBundle {
        source: source(),
        part: part("board"),
        variant: variant("A"),
        display_name: "Board".into(),
        circuit_records: vec![partial, exact],
        footprint: None,
        model_references: Vec::new(),
        package: None,
        routes: Vec::new(),
        fabrication: Vec::new(),
    });
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    assert!(!result.is_exact_ready());
    assert_eq!(result.import_report.rejected_fields.len(), 1);
    let issue = &result.import_report.rejected_fields[0];
    assert_eq!(issue.field, "circuit/R1/tolerance");
    assert_eq!(issue.kind, ImportIssueKind::Rejected);
    let partial = &result.circuit_handoffs[0];
    assert_eq!(partial.status, EdaHandoffStatus::NeedsReview);
    assert!(
        partial
            .evidence
            .facts
            .iter()
            .any(|f| f.contains(&issue.field))
    );
    assert_eq!(partial.exact_parameters.len(), 1);
    assert_eq!(
        partial.exact_parameters[0].value,
        "7/3".parse::<Real>().unwrap()
    );
    assert_eq!(result.circuit_handoffs[1].status, EdaHandoffStatus::Exact);
}

/// One package pin with optional source bounds and an independently declared count.
fn package_bundle(
    count: Option<usize>,
    min: Option<&str>,
    max: Option<&str>,
) -> EdaAuthoringBundle {
    EdaAuthoringBundle {
        source: source(),
        part: part("board"),
        variant: variant("A"),
        display_name: "Board".into(),
        circuit_records: Vec::new(),
        footprint: None,
        model_references: Vec::new(),
        package: Some(EdaPackageMetadata {
            name: "package".into(),
            handle: "package:one".into(),
            terminal_count: count,
            pins: vec![EdaPackagePin {
                terminal: "vcc".into(),
                name: "VCC".into(),
                function: PinFunction::Power,
                voltage_min: min.map(str::to_owned),
                voltage_max: max.map(str::to_owned),
            }],
        }),
        routes: Vec::new(),
        fabrication: Vec::new(),
    }
}

/// At a common decimal scale 9 < 10. A wider significand 9 + 10^-350
/// is also below 10, but can exceed the structural proof's coefficient budget.
/// Preserve the parsed endpoints and the predicate receipt on either route.
#[test]
fn pin_interval_preserves_certified_order_or_review_evidence() {
    let wide = format!(" 9{}1e-2000351 ", "0".repeat(349));
    for (lower, must_decide) in [(" 9e-2000001 ", true), (wide.as_str(), false)] {
        let bundle = package_bundle(Some(1), Some(lower), Some("1e-2000000"));
        let result = import_eda_authoring_bundle(bundle.clone());
        let report = &result.import_report;
        assert!(report.rejected_fields.is_empty());
        assert_eq!(report.unknown_field_count, 0);
        for bound in ["voltage_min", "voltage_max"] {
            assert!(
                report
                    .parsed_assertions
                    .iter()
                    .any(|i| i.field == format!("package/pins/vcc/{bound}"))
            );
        }
        let variant = result
            .graph
            .family(&bundle.part)
            .unwrap()
            .variant(&bundle.variant)
            .unwrap();
        let pin = variant.terminal(&terminal("vcc")).unwrap();
        match hyperlimit::compare_reals(
            &lower.trim().parse().unwrap(),
            &"1e-2000000".parse().unwrap(),
            hyperlimit::PredicatePolicy::STRICT,
        ) {
            hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
                assert!(!must_decide);
                assert!(pin.voltage().is_none());
                assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
                assert!(!result.is_exact_ready());
                assert_eq!(report.review_requirements.len(), 1);
                let issue = &report.review_requirements[0];
                assert_eq!(issue.field, "package/pins/vcc");
                assert_eq!(
                    issue.kind,
                    ImportIssueKind::VoltageInterval {
                        endpoints: Box::new([lower.into(), "1e-2000000".into()]),
                        error: hyperparts::PartsError::UndecidedIntervalOrder { needed, stage },
                    }
                );
                assert_eq!(
                    result.graph.import_reports()[0].review_requirements,
                    report.review_requirements
                );
            }
            hyperlimit::PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                assert_eq!(value, std::cmp::Ordering::Less);
                assert_eq!(certainty, hyperlimit::Certainty::Exact);
                assert!(report.review_requirements.is_empty());
                assert!(pin.voltage().is_some());
                assert_eq!(result.status, EdaIntakeStatus::Accepted);
            }
        }
    }

    let reversed = import_eda_authoring_bundle(package_bundle(Some(1), Some("4"), Some("3")));
    assert!(reversed.import_report.review_requirements.is_empty());
    assert_eq!(
        reversed.import_report.rejected_fields[0].kind,
        ImportIssueKind::VoltageInterval {
            endpoints: Box::new(["4".into(), "3".into()]),
            error: hyperparts::PartsError::InvalidVoltageEnvelope,
        }
    );
}

/// An unresolved trigonometric identity gives the same strict diagnostic in each constructor.
#[test]
fn unresolved_interval_order_is_distinct_from_reversal() {
    let zero = unresolved_sine_sum_identity();
    let expected = hyperparts::PartsError::UndecidedIntervalOrder {
        needed: hyperlimit::RefinementNeed::RealRefinement,
        stage: hyperlimit::Escalation::Undecided,
    };
    assert_eq!(
        VoltageEnvelope::new(zero.clone(), Real::zero()).unwrap_err(),
        expected
    );
    assert_eq!(
        VoltageRange::new(zero.clone(), Real::zero()).unwrap_err(),
        expected
    );
    assert_eq!(
        AssertionValue::interval(zero, Real::zero()).unwrap_err(),
        expected
    );
}

/// An absent peer endpoint leaves a pin unrated while the supplied endpoint still receives its own diagnostic.
#[test]
fn lone_voltage_bound_keeps_its_numeric_diagnostic() {
    for (min, max, field) in [
        (Some("1/0"), None, "voltage_min"),
        (None, Some("1/0"), "voltage_max"),
    ] {
        let bundle = package_bundle(Some(1), min, max);
        let result = import_eda_authoring_bundle(bundle.clone());
        assert!(
            result
                .import_report
                .rejected_fields
                .iter()
                .any(|issue| issue.field == format!("package/pins/vcc/{field}")
                    && issue.kind == ImportIssueKind::Numeric(hyperreal::Problem::DivideByZero))
        );
        assert!(
            result
                .import_report
                .review_requirements
                .iter()
                .any(|i| i.field == "package/pins/vcc")
        );
        let pin = result
            .graph
            .family(&bundle.part)
            .unwrap()
            .variant(&bundle.variant)
            .unwrap()
            .terminal(&terminal("vcc"))
            .unwrap();
        assert!(pin.voltage().is_none());
        assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    }
    let result = import_eda_authoring_bundle(package_bundle(Some(1), None, Some("3/2")));
    assert!(result.import_report.rejected_fields.is_empty());
    assert!(
        result
            .import_report
            .parsed_assertions
            .iter()
            .any(|i| i.field == "package/pins/vcc/voltage_max")
    );
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
}

/// Import a source role opposite an ordinary digital signal and classify both connection directions.
#[test]
fn package_pin_roles_survive_connection_queries() {
    for (function, expected) in [
        (PinFunction::NoConnect, ConnectionDecision::Unsafe),
        (PinFunction::Thermal, ConnectionDecision::Unknown),
        (PinFunction::Shield, ConnectionDecision::Unknown),
        (
            PinFunction::Custom("factory strap".into()),
            ConnectionDecision::Unknown,
        ),
        (
            PinFunction::Differential("USB D+".into()),
            ConnectionDecision::Unknown,
        ),
        (PinFunction::Unknown, ConnectionDecision::Unknown),
        (PinFunction::Analog, ConnectionDecision::Safe),
    ] {
        let mut bundle = package_bundle(Some(2), None, None);
        let package = bundle.package.as_mut().unwrap();
        package.pins[0].function = function.clone();
        package.pins.push(EdaPackagePin {
            terminal: "sig".into(),
            name: "signal".into(),
            function: PinFunction::Digital,
            voltage_min: None,
            voltage_max: None,
        });
        let result = import_eda_authoring_bundle(bundle.clone());
        let role = terminal("vcc");
        let signal = terminal("sig");
        let stored = result
            .graph
            .family(&bundle.part)
            .unwrap()
            .variant(&bundle.variant)
            .unwrap()
            .terminal(&role)
            .unwrap();
        assert_eq!(stored.pin_function(), Some((&function, &bundle.source)));
        if matches!(function, PinFunction::Differential(_)) {
            assert_eq!(stored.polarity(), ElectricalPolarity::Signal);
        }
        for (left, right) in [(&role, &signal), (&signal, &role)] {
            let decision = result
                .graph
                .safe_connection(
                    (&bundle.part, &bundle.variant, left),
                    (&bundle.part, &bundle.variant, right),
                )
                .unwrap();
            assert_eq!(decision.value, expected, "{function:?}");
            assert_eq!(
                decision.evidence.sources,
                [bundle.source.clone(), bundle.source.clone()]
            );
            let side = if left == &role { "left" } else { "right" };
            let fact = format!("{side} terminal vcc function={function:?}");
            assert!(decision.evidence.facts.contains(&fact));
        }
        if function == PinFunction::Unknown {
            assert_eq!(result.status, EdaIntakeStatus::AcceptedWithUnknowns);
            assert!(
                result
                    .import_report
                    .review_requirements
                    .iter()
                    .any(|issue| issue.field == "package/pins/vcc/function")
            );
        }
    }
}

/// Duplicated identities cannot select a pin by row order or satisfy the package count.
#[test]
fn package_pin_duplicates_remain_ambiguous_in_either_order() {
    for (reverse, declared) in [(false, 3), (true, 3), (false, 1)] {
        let mut bundle = package_bundle(Some(declared), None, None);
        let package = bundle.package.as_mut().unwrap();
        let mut duplicate = package.pins[0].clone();
        duplicate.function = PinFunction::Ground;
        package.pins.push(duplicate);
        let mut unique = package.pins[0].clone();
        unique.terminal = "VCC".into();
        package.pins.push(unique);
        if reverse {
            package.pins.reverse();
        }
        let result = import_eda_authoring_bundle(bundle.clone());
        assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
        assert!(!result.is_exact_ready());
        let variant = result
            .graph
            .family(&bundle.part)
            .unwrap()
            .variant(&bundle.variant)
            .unwrap();
        assert!(variant.terminal(&terminal("vcc")).is_none());
        assert_eq!(variant.interfaces()[0].terminals(), &[terminal("VCC")]);
        assert_eq!(
            variant.terminal(&terminal("VCC")).unwrap().polarity(),
            ElectricalPolarity::Power
        );
        assert_eq!(result.import_report.rejected_fields.len(), 2);
        assert!(
            result
                .import_report
                .rejected_fields
                .iter()
                .all(|issue| issue.detail.contains("vcc"))
        );
        assert_ne!(
            result.import_report.rejected_fields[0].field,
            result.import_report.rejected_fields[1].field
        );
        let report = variant
            .assertions()
            .iter()
            .find_map(|assertion| match assertion {
                PartAssertion::General(fact) if fact.key == "eda.package.electrical_report" => {
                    Some(&fact.value)
                }
                _ => None,
            });
        assert_eq!(
            report,
            Some(&AssertionValue::Text("package:package:one:Unknown".into()))
        );
    }
}

/// Only defects in the package itself qualify its electrical summary.
#[test]
fn package_status_uses_local_pin_evidence() {
    for (min, expected) in [("3", "Certified"), ("6", "Unknown")] {
        let mut bundle = package_bundle(Some(1), Some(min), Some("5"));
        bundle.footprint = Some(EdaFootprintString {
            handle: "footprint".into(),
            expression: "qfn:malformed".into(),
        });
        let result = import_eda_authoring_bundle(bundle.clone());
        assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
        let variant = result
            .graph
            .family(&bundle.part)
            .unwrap()
            .variant(&bundle.variant)
            .unwrap();
        let summary = AssertionValue::Text(format!("package:package:one:{expected}"));
        assert!(variant.assertions().iter().any(|assertion| matches!(
            assertion, PartAssertion::General(fact) if fact.key == "eda.package.electrical_report"
                && fact.value == summary && fact.source == bundle.source
        )));
    }
}

/// A blank pin bound is an unknown source value. A separate review reason must
/// still determine the bundle's overall status.
#[test]
fn blank_pin_bound_and_independent_review_survive_intake() {
    let mut bundle = package_bundle(Some(1), Some(" "), Some("5"));
    let result = import_eda_authoring_bundle(bundle.clone());
    assert_eq!(result.status, EdaIntakeStatus::AcceptedWithUnknowns);
    assert_eq!(result.import_report.unknown_field_count, 1);
    let variant = result
        .graph
        .family(&bundle.part)
        .unwrap()
        .variant(&bundle.variant)
        .unwrap();
    assert!(
        variant
            .terminal(&terminal("vcc"))
            .unwrap()
            .voltage()
            .is_none()
    );
    bundle.display_name.clear();
    let reviewed = import_eda_authoring_bundle(bundle);
    assert_eq!(reviewed.status, EdaIntakeStatus::NeedsReview);
    assert_eq!(reviewed.import_report.review_requirements.len(), 2);
}

/// The declared count stays an unsigned exact source fact even when the actual
/// pin inventory contradicts it. This includes the upper half of 64-bit usize.
#[test]
fn declared_package_count_preserves_the_full_unsigned_value() {
    let bundle = package_bundle(Some(usize::MAX), None, None);
    let result = import_eda_authoring_bundle(bundle.clone());
    let variant = result
        .graph
        .family(&bundle.part)
        .unwrap()
        .variant(&bundle.variant)
        .unwrap();
    assert_eq!(result.status, EdaIntakeStatus::NeedsReview);
    let expected = AssertionValue::exact_scalar(usize::MAX.to_string().parse::<Real>().unwrap());
    assert!(
        variant
            .assertions()
            .iter()
            .any(|a| matches!(a, PartAssertion::General(g)
        if g.key == "eda.package.terminal_count" && g.value == expected))
    );
}

/// A known shape handle is discoverable with its source. A family whose source
/// explicitly omitted the handle cannot become an exact geometry match.
#[test]
fn geometry_query_requires_a_known_handle() {
    let mut graph = PartGraph::default();
    for (id, shape) in [
        ("unknown", Assertion::unknown(source())),
        ("blank", Assertion::known(" ".into(), source())),
        ("known", Assertion::known("body:board".into(), source())),
    ] {
        let mut rev = hyperparts::PartVariant::new(variant("A"), None);
        rev.add_assertion(PartAssertion::ShapeHandle(shape));
        let mut family = PartFamily::new(part(id), id);
        family.insert_variant(rev);
        graph.insert_family(family);
    }
    let result = graph.query_parts(&PartQuery {
        constraints: vec![PartConstraint::HasGeometry],
    });
    assert_eq!(result.candidates.len(), 1);
    let unknown_fields: Vec<_> = result.unknowns.iter().map(|u| u.field.as_str()).collect();
    assert_eq!(unknown_fields, ["blank/geometry", "unknown/geometry"]);
    let candidate = &result.candidates[0];
    assert_eq!(candidate.value, part("known"));
    assert_eq!(candidate.evidence.evidence.sources, vec![source()]);
    assert!(
        candidate
            .evidence
            .evidence
            .facts
            .iter()
            .any(|f| f.contains("body:board"))
    );
}

/// A repeated ten-point match can exceed i32 before a constraint vector fills a 64-bit address space.
#[test]
fn query_rank_covers_repeated_constraints() {
    let mut graph = PartGraph::default();
    graph.insert_family(PartFamily::new(part("part:b"), "Board"));
    graph.insert_family(PartFamily::new(part("part:a"), "Board"));
    let constraint = PartConstraint::FamilyNameContains("Board".into());
    let matches = graph.query_parts(&PartQuery {
        constraints: vec![constraint.clone()],
    });
    let score = matches.candidates[0].rank;
    assert_eq!(score, 10);
    let repeated = graph.query_parts(&PartQuery {
        constraints: vec![constraint; 3],
    });
    assert_eq!(repeated.candidates.len(), 2);
    for (entry, name) in repeated.candidates.iter().zip(["part:a", "part:b"]) {
        assert_eq!(entry.value, part(name));
        assert_eq!(entry.rank, 30);
        assert_eq!(entry.evidence.notes.len(), 3);
    }

    // Bound the score for every possible input vector without allocating its evidence.
    let capacity = isize::MAX as usize / size_of::<PartConstraint>();
    assert_eq!(
        score
            .checked_mul(capacity.try_into().unwrap())
            .map(|n| n as i128),
        Some(10 * capacity as i128),
    );
    if capacity >= 214_748_365 {
        let prefix = score * 214_748_364;
        assert_eq!((prefix + score) as i128, 2_147_483_650);
    }
}
