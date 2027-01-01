//! Exercise layout validation, exact placement and assembly, routing handoff and KiCad interchange.

#![cfg(feature = "layout")]

use hypercircuit::{
    AdapterKind, AssemblyOutputs, BoardId, BoardOutline, BoardSide, Circuit, CircuitId,
    CircuitInstance, CircuitInstanceId, ComponentId, CoordinateFrame2, CopperZone, DeviceModel,
    DeviceModelId, DeviceModelKind, DevicePin, DrillShape, KeepoutId, KeepoutScope,
    KiCadExportError, KiCadExportOmission, KiCadExportOptions, KiCadImportError,
    KiCadImportOmission, KiCadImportOptions, KiCadImportReport, LandPattern, LandPatternGraphic,
    LandPatternGraphicId, LandPatternGraphicPrimitive, LandPatternId, LandPatternPad, LayerRole,
    LayoutValidationIssue, Net, NetClass, NetClassId, NetId, PadId, PadPinMap, PadShape,
    PanelBoardInstance, PanelDefinition, PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement,
    PcbRoute, PcbStackup, PcbVia, PinBinding, PinElectricalKind, PinRef, Plating, Real,
    RigidTransform2, RouteId, RoutingNetAliases, RoutingProblemReport, RoutingSolution,
    RoutingSolutionOmission, StackupLayer, StackupLayerKind, TransientPolicy, ViaId, ZoneId,
};
use hyperlattice::Point2;
use hyperpath::{LinePathSegment, PcbViaStack, SpecctraRoute, TraceLayer, ViaDrillIntent};

/// Construct an exact board point from integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Check a front and mirrored back footprint against independent cardinal images, then invert both.
#[test]
fn placement_inverse_transform_exactly_replays_front_and_back_side_semantics() {
    let local = p(2, 3);
    let mut placement = PcbPlacement {
        instance: CircuitInstanceId::new("U1").unwrap(),
        land_pattern: LandPatternId::new("test").unwrap(),
        position: p(10, 10),
        rotation_degrees: Real::from(90),
        side: BoardSide::Front,
    };
    let front = placement.transform_point(&local);
    assert_eq!(front, p(7, 12));
    assert_eq!(placement.inverse_transform_point(&front), local);

    placement.side = BoardSide::Back;
    let back = placement.transform_point(&local);
    assert_eq!(back, p(7, 8));
    assert_eq!(placement.inverse_transform_point(&back), local);
}

/// Make a two-conductor board with one placed resistor, two connected traces, a via, zone and keepout.
fn fixture() -> (Circuit, PcbLayout) {
    let ground = NetId::new("GND").unwrap();
    let signal = NetId::new("SIGNAL").unwrap();
    let model = DeviceModelId::new("resistor").unwrap();
    let instance = CircuitInstanceId::new("R1").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("board").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground,
        is_ground: true,
    })
    .with_net(Net {
        id: signal.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Resistor,
        pins: vec![DevicePin {
            pin: PinRef::new("1").unwrap(),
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
            pin: PinRef::new("1").unwrap(),
            net: signal.clone(),
        }],
        parameters: Vec::new(),
    });

    let front = TraceLayer(0);
    let back = TraceLayer(1);
    let footprint = LandPatternId::new("R_0603").unwrap();
    let layout = PcbLayout {
        id: BoardId::new("board").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(30, 0), p(30, 20), p(0, 20)]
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
                    material: Some("hyperphysics:copper".into()),
                },
                StackupLayer {
                    name: "Core".into(),
                    kind: StackupLayerKind::Dielectric,
                    thickness: Real::from(2),
                    material: Some("hyperphysics:FR4".into()),
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(back),
                    thickness: Real::from(1),
                    material: Some("hyperphysics:copper".into()),
                },
            ],
        },
        land_patterns: vec![LandPattern {
            id: footprint.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: p(0, 0),
                rotation_degrees: Real::from(30),
                copper_layers: vec![front],
                shape: PadShape::Rectangle {
                    width: Real::from(2),
                    height: Real::from(1),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: None,
                paste_margin: None,
            }],
            pin_map: vec![PadPinMap {
                pin: PinRef::new("1").unwrap(),
                pad: PadId::new("1").unwrap(),
            }],
            graphics: vec![
                LandPatternGraphic {
                    id: LandPatternGraphicId::new("silk-reference-line").unwrap(),
                    layer: LayerRole::FrontSilkscreen,
                    stroke_width: Some((Real::one() / Real::from(5)).unwrap()),
                    primitive: LandPatternGraphicPrimitive::Line {
                        start: p(-2, -1),
                        end: p(2, -1),
                    },
                },
                LandPatternGraphic {
                    id: LandPatternGraphicId::new("courtyard").unwrap(),
                    layer: LayerRole::Courtyard,
                    stroke_width: Some((Real::one() / Real::from(20)).unwrap()),
                    primitive: LandPatternGraphicPrimitive::Polygon {
                        vertices: vec![p(-3, -2), p(3, -2), p(3, 2), p(-3, 2)],
                        filled: false,
                    },
                },
            ],
            body: None,
            models: Vec::new(),
        }],
        placements: vec![PcbPlacement {
            instance,
            land_pattern: footprint,
            position: p(5, 5),
            rotation_degrees: Real::zero(),
            side: BoardSide::Front,
        }],
        placement_constraints: Vec::new(),
        routes: vec![PcbRoute {
            id: RouteId::new("signal-1").unwrap(),
            net: signal.clone(),
            layer: front,
            width: Real::from(1),
            segments: vec![
                LinePathSegment::new(p(5, 5), p(10, 5), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable")
                    .into(),
                LinePathSegment::new(p(10, 5), p(15, 8), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable")
                    .into(),
            ],
        }],
        vias: vec![PcbVia {
            id: ViaId::new("signal-via").unwrap(),
            net: signal.clone(),
            start_layer: front,
            end_layer: back,
            center: p(15, 8),
            land_diameter: Real::from(2),
            drill_diameter: Real::from(1),
            plating: Plating::Plated,
            mask: hypercircuit::ViaMaskIntent::tented(),
        }],
        zones: vec![CopperZone {
            id: ZoneId::new("signal-zone").unwrap(),
            net: signal,
            layer: back,
            boundary: vec![p(14, 7), p(20, 7), p(20, 12), p(14, 12)],
            clearance: Real::zero(),
            fill: hypercircuit::CopperZoneFill::Solid,
            connection: hypercircuit::CopperZoneConnection::Solid,
            islands: hypercircuit::CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
        }],
        keepouts: vec![PcbKeepout {
            id: KeepoutId::new("mounting-hole").unwrap(),
            boundary: vec![p(24, 14), p(28, 14), p(28, 18), p(24, 18)],
            scope: KeepoutScope::Copper(vec![front, back]),
        }],
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// Validate the fixture and lower its two straight traces and through via to the routing carrier.
#[test]
fn representative_board_validates_and_lowers_routes_to_hyperpath() {
    let (circuit, layout) = fixture();
    assert!(circuit.validate().is_valid());
    assert!(layout.validate(&circuit).is_valid());

    let aliases = RoutingNetAliases::from_circuit(&circuit).unwrap();
    let route_alias = aliases.get(&layout.routes[0].net).unwrap();
    let lowered_route = layout.routes[0].to_hyperpath(route_alias).unwrap();
    assert_eq!(lowered_route.traces().len(), 2);
    assert!(lowered_route.arcs().is_empty());
    assert!(layout.vias[0].to_hyperpath(route_alias).is_ok());
}

/// Preserve the failed dimension through layout lowering and routing error sources.
#[test]
fn route_and_via_lowering_retain_the_constructor_failure() {
    use hypercircuit::{NegotiatedRouterError, RoutingAdapterError, TscircuitRoutingError};
    use hyperpath::{DimensionError, ViaError};
    use std::error::Error;

    let (_, mut layout) = fixture();
    let alias = hyperpath::NetId(1);
    let route = &mut layout.routes[0];
    route.width = Real::from(-1);
    let width = route.to_hyperpath(alias).unwrap_err();
    assert_eq!(width, DimensionError::Negative);
    let via = &mut layout.vias[0];
    via.drill_diameter = Real::from(-1);
    let hole = via.to_hyperpath(alias).unwrap_err();
    assert_eq!(hole, ViaError::Drill(DimensionError::Negative));

    let route_error = RoutingAdapterError::InvalidExistingRoute(route.id.clone(), width);
    let via_error = RoutingAdapterError::InvalidExistingVia(via.id.clone(), hole);
    for error in [
        &route_error as &dyn Error,
        &NegotiatedRouterError::WireWidth(width),
        &TscircuitRoutingError::WireWidth(width),
    ] {
        assert_eq!(
            error.source().unwrap().downcast_ref::<DimensionError>(),
            Some(&width)
        );
    }
    for error in [
        &via_error as &dyn Error,
        &NegotiatedRouterError::Via(hole),
        &TscircuitRoutingError::Via(hole),
    ] {
        let source = error.source().unwrap();
        assert_eq!(source.downcast_ref::<ViaError>(), Some(&hole));
        assert_eq!(
            source.source().unwrap().downcast_ref::<DimensionError>(),
            Some(&DimensionError::Negative)
        );
    }
}

/// Check the owning footprint and model index on a blank model URI and collapsed Z scale.
#[test]
fn invalid_package_model_reports_its_independent_record() {
    let (circuit, mut layout) = fixture();
    layout.land_patterns[0]
        .models
        .push(hypercircuit::Pcb3dModelReference {
            uri: " ".into(),
            format: hypercircuit::Pcb3dModelFormat::WavefrontObj,
            transform: hypercircuit::Pcb3dModelTransform {
                scale_z: Real::zero(),
                ..Default::default()
            },
        });

    assert!(layout.validate(&circuit).issues.contains(
        &LayoutValidationIssue::InvalidPcb3dModelReference {
            land_pattern: layout.land_patterns[0].id.clone(),
            model_index: 0,
        }
    ));
}

/// Replay accepted traces and vias, retaining their net, width and plating, into a valid PCB.
#[test]
fn board_routing_problem_round_trips_accepted_hyperpath_candidates() {
    let (circuit, layout) = fixture();
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();

    assert!(handoff.omissions.is_empty());
    assert_eq!(handoff.problem.terminals.len(), 1);
    assert_eq!(handoff.problem.terminals[0].center, p(5, 5));
    assert_eq!(handoff.problem.existing.traces().len(), 2);
    assert_eq!(handoff.problem.existing.vias().len(), 1);
    assert_eq!(handoff.problem.keepouts.len(), 2);

    let accepted = SpecctraRoute::with_vias(
        handoff.problem.existing.traces().to_vec(),
        handoff.problem.existing.vias().to_vec(),
    );
    let solution = RoutingSolution::from_hyperpath(&handoff.problem, &accepted).unwrap();
    assert_eq!(solution.routes.len(), 2);
    assert_eq!(solution.routes[0].net, layout.routes[0].net);
    assert_eq!(solution.routes[0].width, layout.routes[0].width);
    assert_eq!(solution.vias.len(), 1);
    assert_eq!(solution.vias[0].id, layout.vias[0].id);
    assert_eq!(solution.vias[0].plating, Plating::Plated);
    assert_eq!(solution.vias[0].mask, layout.vias[0].mask);
    assert!(solution.omissions.is_empty());

    let rerouted = solution.replace_in(&layout);
    assert!(rerouted.validate(&circuit).is_valid());
}

/// Require a new via to carry default mask intent and an explicit process-data omission.
#[test]
fn newly_routed_vias_report_missing_process_intent() {
    let (circuit, layout) = fixture();
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let routing_net = handoff.problem.aliases.get(&layout.vias[0].net).unwrap();
    let proposed = PcbViaStack::with_drill_intent(
        routing_net,
        TraceLayer(0),
        TraceLayer(1),
        p(25, 5),
        Real::from(2),
        Real::one(),
        ViaDrillIntent::Plated,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    let candidate = SpecctraRoute::with_vias(Vec::new(), vec![proposed]);
    let solution = RoutingSolution::from_hyperpath(&handoff.problem, &candidate).unwrap();

    assert_eq!(solution.vias.len(), 1);
    assert_eq!(
        solution.vias[0].mask,
        hypercircuit::ViaMaskIntent::default()
    );
    assert!(
        solution
            .omissions
            .contains(&RoutingSolutionOmission::ViaMaskIntentUnavailable(1))
    );
}

/// Reject a negative opening margin large enough to eliminate the via opening.
#[test]
fn via_mask_opening_must_retain_positive_geometry() {
    let (circuit, mut layout) = fixture();
    layout.vias[0].mask.front = hypercircuit::ViaMaskDisposition::Open {
        margin: -Real::from(2),
    };

    assert!(layout.validate(&circuit).issues.iter().any(|issue| {
        matches!(issue, LayoutValidationIssue::InvalidVia(id) if id == &layout.vias[0].id)
    }));
}

/// Check the fitted BOM, exact placement, CSV replay, schema and two child-qualified assembly copies.
#[test]
fn assembly_views_derive_bom_and_pick_and_place_from_retained_identities() {
    let (circuit, layout) = fixture();
    let assembly = AssemblyOutputs::from_design(&circuit, &layout).unwrap();

    assert_eq!(assembly.bom.len(), 1);
    assert_eq!(assembly.bom[0].quantity, 1);
    assert_eq!(assembly.pick_and_place.len(), 1);
    assert!(assembly.unplaced_instances.is_empty());
    assert!(assembly.bom_csv().contains("R1"));
    assert!(assembly.pick_and_place_csv().contains("front"));
    let audit = assembly.audit_csv_round_trip();
    assert!(
        audit.is_release_clean(),
        "assembly CSV issues: {:?}",
        audit.issues
    );
    assert_eq!(audit.bom, assembly.bom);
    assert_eq!(audit.pick_and_place, assembly.pick_and_place);
    assert!(audit.dnp.is_empty());

    let transform = RigidTransform2::new([Real::from(100), Real::from(50)], 1, false).unwrap();
    let canonical = assembly.canonical_v2(
        "release-1",
        CoordinateFrame2::board_default(),
        Some("panel-1".into()),
        Some(&transform),
    );
    assert_eq!(canonical.version, 2);
    assert_eq!(canonical.components[0].stable_component_id, "component:R1");
    let original = &assembly.pick_and_place[0].position;
    assert_eq!(
        canonical.components[0].centroid,
        Some(transform.apply([original.x.clone(), original.y.clone()]))
    );
    let dialect = AssemblyOutputs::csv_dialect(hypercircuit::AssemblyCsvDocument::PickAndPlace);
    assert_eq!(dialect.columns.last().map(String::as_str), Some("side"));
    assert_eq!(
        dialect.row_schema["$id"],
        "urn:hypercircuit:assembly-csv-row:pick-and-place:1"
    );
    assert_eq!(
        AssemblyOutputs::canonical_v2_json_schema()["properties"]["version"]["const"],
        2
    );

    let panel = PanelDefinition {
        id: "panel-1".into(),
        frame: CoordinateFrame2::panel_default(),
        outline: BoardOutline::rectangle(Real::from(100), Real::from(50))
            .expect("integer rectangle coordinates are strictly orderable"),
        thickness: Real::from(2),
        minimum_web: Real::one(),
        minimum_rail: Real::from(3),
        children: vec![
            PanelBoardInstance {
                id: "unit-a".into(),
                board: layout.id.clone(),
                outline: layout.outline.clone(),
                transform: RigidTransform2::new([Real::from(10), Real::from(10)], 0, false)
                    .unwrap(),
            },
            PanelBoardInstance {
                id: "unit-b".into(),
                board: layout.id.clone(),
                outline: layout.outline.clone(),
                transform: RigidTransform2::new([Real::from(80), Real::from(10)], 2, true).unwrap(),
            },
        ],
        rails: Vec::new(),
        keepouts: Vec::new(),
        tooling_holes: Vec::new(),
        fiducials: Vec::new(),
        separation: Vec::new(),
        coupons: Vec::new(),
        markings: Vec::new(),
        edge_requirements: Vec::new(),
    };
    let panelized = assembly
        .canonical_v2_for_panel("release-1", &panel, &layout.id)
        .unwrap();
    assert_eq!(panelized.components.len(), 2);
    assert_eq!(
        panelized.components[0].panel_child.as_deref(),
        Some("unit-a")
    );
    assert_eq!(
        panelized.components[1].panel_child.as_deref(),
        Some("unit-b")
    );
    assert_ne!(
        panelized.components[0].centroid,
        panelized.components[1].centroid
    );
}

/// A child rotation and local-X reflection transport the footprint's angle and mounting face.
#[test]
fn cardinal_panel_placement_composes_component_orientation() {
    let (circuit, layout) = fixture();
    let mut assembly = AssemblyOutputs::from_design(&circuit, &layout).unwrap();
    assembly.pick_and_place[0].position = p(2, 3);
    assembly.pick_and_place[0].rotation_degrees = Real::from(37);
    for (mirrored, origin, rotation) in [(false, [17, 12], 127), (true, [17, 8], 53)] {
        for (side, reflected_side) in [
            (BoardSide::Front, BoardSide::Back),
            (BoardSide::Back, BoardSide::Front),
        ] {
            assembly.pick_and_place[0].side = side;
            let transform = RigidTransform2::new([20.into(), 10.into()], 1, mirrored).unwrap();
            let canonical = assembly.canonical_v2(
                "release",
                CoordinateFrame2::panel_default(),
                None,
                Some(&transform),
            );
            let component = &canonical.components[0];
            assert_eq!(component.centroid, Some(origin.map(Real::from)));
            assert_eq!(component.rotation_degrees, Some(Real::from(rotation)));
            assert_eq!(
                component.side,
                Some(if mirrored { reflected_side } else { side })
            );
        }
    }
}

/// CSV must recover the complete ordered names even when they contain the BOM list separator.
#[test]
fn assembly_bom_preserves_whitespace_in_reference_names() {
    let (circuit, layout) = fixture();
    let mut output = AssemblyOutputs::from_design(&circuit, &layout).unwrap();
    output.bom[0].references = [" A", "A B", "C\tD", "Q,\"X\"", "U\n1", "\tjson:[]"]
        .map(|name| CircuitInstanceId::new(name).unwrap())
        .into();
    output.bom[0].quantity = output.bom[0].references.len();
    output.bom[0].references.sort();
    let footprint = &output.pick_and_place[0];
    output.pick_and_place = output.bom[0]
        .references
        .iter()
        .map(|reference| hypercircuit::PickAndPlaceRow {
            reference: reference.clone(),
            ..footprint.clone()
        })
        .collect();
    let report = output.audit_csv_round_trip();
    assert_eq!(report.issues, []);
    assert_eq!(report.bom, output.bom);
    assert_eq!(report.pick_and_place, output.pick_and_place);
    let malformed = "quantity,references,part,model,land_pattern\n1,\tjson:{},,resistor,R_0603\n";
    let report =
        output.audit_csv_documents(malformed, &output.pick_and_place_csv(), &output.dnp_csv());
    assert!(
        matches!(&report.issues[0], hypercircuit::AssemblyRoundTripIssue::InvalidField { line: 2, field, .. } if field == "references")
    );
}

/// An improper fraction in any of the three placement columns reimports with its exact sign.
#[test]
fn assembly_csv_preserves_signed_improper_fractions() {
    let (circuit, layout) = fixture();
    let mut output = AssemblyOutputs::from_design(&circuit, &layout).unwrap();
    output.pick_and_place[0].position =
        Point2::new("5/3".parse().unwrap(), "-9/4".parse().unwrap());
    output.pick_and_place[0].rotation_degrees = "-361/2".parse().unwrap();
    let report = output.audit_csv_round_trip();
    assert_eq!(report.issues, []);
    assert_eq!(report.pick_and_place, output.pick_and_place);
    assert!(output.pick_and_place_csv().contains(",5/3,-9/4,-361/2,"));
    let legacy = output
        .pick_and_place_csv()
        .replace("5/3,-9/4,-361/2", "1 2/3,-2 1/4,-180 1/2");
    assert_eq!(
        output.audit_csv_documents(&output.bom_csv(), &legacy, &output.dnp_csv()),
        report
    );
}

/// An unresolved sine identity and a parsed zero cannot support a proved coordinate mismatch.
#[test]
fn assembly_csv_preserves_an_undecided_scalar_comparison() {
    let (circuit, layout) = fixture();
    let mut expected = AssemblyOutputs::from_design(&circuit, &layout).unwrap();
    expected.pick_and_place[0].position.x = Real::zero();
    let wire = expected.pick_and_place_csv();
    expected.pick_and_place[0].position.x = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let report = expected.audit_csv_documents(&expected.bom_csv(), &wire, &expected.dnp_csv());
    assert!(!report.is_release_clean());
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::compare_reals(
        &expected.pick_and_place[0].position.x,
        &Real::zero(),
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("the strict comparison must remain undecided on this witness")
    };
    assert_eq!(
        report.issues,
        [hypercircuit::AssemblyRoundTripIssue::UndecidedPlacement {
            reference: CircuitInstanceId::new("R1").unwrap(),
            field: hypercircuit::AssemblyCsvField::PositionX,
            needed,
            stage,
        }]
    );
}

/// Round-trip an escaped part handle, then inspect field, quantity, syntax, line and unplaced errors.
#[test]
fn assembly_csv_reimport_reports_typed_tampering_and_handles_quoted_parts() {
    let (mut circuit, layout) = fixture();
    circuit.instances[0].part =
        Some(hypercircuit::PartRef::new("parts:resistor,\"precision\"").unwrap());
    let assembly = AssemblyOutputs::from_design(&circuit, &layout).unwrap();
    assert!(assembly.audit_csv_round_trip().is_release_clean());

    let altered_placement = assembly.pick_and_place_csv().replace(",front\n", ",back\n");
    let side_audit =
        assembly.audit_csv_documents(&assembly.bom_csv(), &altered_placement, &assembly.dnp_csv());
    assert!(side_audit.issues.iter().any(|issue| matches!(
        issue,
        hypercircuit::AssemblyRoundTripIssue::FieldMismatch {
            document: hypercircuit::AssemblyCsvDocument::PickAndPlace,
            reference: Some(reference),
            field: hypercircuit::AssemblyCsvField::Side,
            ..
        } if reference.as_str() == "R1"
    )));

    let altered_bom = assembly.bom_csv().replacen("1,R1,", "2,R1,", 1);
    let quantity_audit = assembly.audit_csv_documents(
        &altered_bom,
        &assembly.pick_and_place_csv(),
        &assembly.dnp_csv(),
    );
    assert!(quantity_audit.issues.iter().any(|issue| matches!(
        issue,
        hypercircuit::AssemblyRoundTripIssue::BomQuantity {
            declared: 2,
            references: 1,
            ..
        }
    )));

    let syntax_audit = assembly.audit_csv_documents(
        "quantity,references,part,model,land_pattern\n1,R1,\"unterminated\n",
        &assembly.pick_and_place_csv(),
        &assembly.dnp_csv(),
    );
    assert!(syntax_audit.issues.iter().any(|issue| matches!(
        issue,
        hypercircuit::AssemblyRoundTripIssue::CsvSyntax {
            document: hypercircuit::AssemblyCsvDocument::Bom,
            ..
        }
    )));

    for newline in ["\r", "\n", "\r\n"] {
        let malformed = format!(
            "quantity,references,part,model,land_pattern\n1,R1,\"line{newline}break\"x,M,P\n"
        );
        let audit = assembly.audit_csv_documents(
            &malformed,
            &assembly.pick_and_place_csv(),
            &assembly.dnp_csv(),
        );
        assert!(matches!(
            &audit.issues[0],
            hypercircuit::AssemblyRoundTripIssue::CsvSyntax { line: 3, .. }
        ));
    }

    let mut unplaced_layout = layout;
    unplaced_layout.placements.clear();
    let unplaced = AssemblyOutputs::from_design(&circuit, &unplaced_layout).unwrap();
    assert!(unplaced.audit_csv_round_trip().issues.iter().any(|issue| {
        matches!(
            issue,
            hypercircuit::AssemblyRoundTripIssue::UnplacedInstance(reference)
                if reference.as_str() == "R1"
        )
    }));
}

/// Distinguish duplicate pin mapping from a placed pin with no pad mapping.
#[test]
fn placed_instances_require_complete_nonduplicated_pin_to_pad_mappings() {
    let (circuit, mut layout) = fixture();
    let duplicate_mapping = layout.land_patterns[0].pin_map[0].clone();
    layout.land_patterns[0].pin_map.push(duplicate_mapping);
    let duplicate = layout.validate(&circuit);
    assert!(
        duplicate
            .issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::DuplicatePinPadMapping { .. }))
    );

    layout.land_patterns[0].pin_map.clear();
    let missing = layout.validate(&circuit);
    assert!(
        missing
            .issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::MissingPlacedPinPad { .. }))
    );
}

/// Inspect review text, projection receipts and omissions for keepouts and via masks.
#[test]
fn kicad_review_board_exports_all_retained_copper_feature_families() {
    let (circuit, layout) = fixture();
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();

    assert!(export.board.starts_with("(kicad_pcb"));
    assert!(export.board.contains("(footprint \"R_0603\""));
    assert!(export.board.contains("(segment "));
    assert!(export.board.contains("(via "));
    assert!(export.board.contains("(zone "));
    assert!(export.board.contains("(fp_line "));
    assert!(export.board.contains("(fp_poly "));
    assert!(!export.numeric_projections.is_empty());
    assert!(export.omissions.contains(&KiCadExportOmission::Keepouts(1)));
    assert!(export.omissions.iter().any(|omission| matches!(
        omission,
        KiCadExportOmission::ViaMaskIntent { via } if via == "signal-via"
    )));
}

/// Replay a rotated slotted pad, stackup and explicit omissions across a trace-width edit.
#[test]
fn kicad_semantic_round_trip_can_be_edited_and_reexported() {
    let (circuit, mut layout) = fixture();
    layout.land_patterns[0].pads[0].shape = PadShape::Rectangle {
        width: Real::from(4),
        height: Real::from(2),
    };
    layout.land_patterns[0].pads[0].copper_layers = vec![TraceLayer(0), TraceLayer(1)];
    layout.land_patterns[0].pads[0].drill = Some(DrillShape::Slot {
        start: p(-1, 0),
        end: p(1, 0),
        width: Real::one(),
    });
    layout.land_patterns[0].pads[0].plating = Plating::Plated;
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(export.board.contains("(drill oval 3 1)"));
    let options = || {
        KiCadImportOptions::new(
            CircuitId::new("imported-board").unwrap(),
            BoardId::new("imported-board").unwrap(),
            Real::one(),
        )
    };
    let mut imported = KiCadImportReport::from_str(&export.board, options()).unwrap();
    assert!(imported.circuit.validate().is_valid());
    assert!(imported.layout.validate(&imported.circuit).is_valid());
    assert_eq!(imported.layout.land_patterns.len(), 1);
    assert_eq!(
        imported.layout.land_patterns[0].pads[0].rotation_degrees,
        Real::from(30)
    );
    assert_eq!(
        imported.layout.land_patterns[0].pads[0].drill,
        Some(DrillShape::Slot {
            start: p(-1, 0),
            end: p(1, 0),
            width: Real::one(),
        })
    );
    assert_eq!(imported.layout.placements.len(), 1);
    assert_eq!(imported.layout.routes.len(), 2);
    assert_eq!(imported.layout.vias.len(), 1);
    assert_eq!(imported.layout.zones.len(), 1);
    assert!(!imported.numeric_imports.is_empty());
    assert!(!imported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadImportOmission::AssumedConductorThickness { .. }
            | KiCadImportOmission::DetailedStackup
    )));
    assert_eq!(imported.layout.stackup.layers.len(), 3);
    assert_eq!(imported.layout.stackup.layers[1].thickness, Real::from(2));
    assert_eq!(
        imported.layout.stackup.layers[1].material.as_deref(),
        Some("hyperphysics:FR4")
    );
    assert!(imported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadImportOmission::ViaMaskIntentUnavailable { count: 1 }
    )));
    assert!(
        imported
            .omissions
            .iter()
            .any(|omission| matches!(omission, KiCadImportOmission::ZonePolicyDefaulted { .. }))
    );
    assert!(
        imported
            .omissions
            .iter()
            .any(|omission| matches!(omission, KiCadImportOmission::FootprintGraphics { .. }))
    );

    let edited_width = (Real::from(3) / Real::from(2)).unwrap();
    imported.layout.routes[0].width = edited_width.clone();
    let edited = imported
        .layout
        .export_kicad(&imported.circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(edited.board.contains("(width 1.5)"));

    let reimported = KiCadImportReport::from_str(&edited.board, options()).unwrap();
    assert_eq!(
        reimported.layout.land_patterns[0].pads[0].rotation_degrees,
        Real::from(30)
    );
    assert_eq!(
        reimported.layout.land_patterns[0].pads[0].drill,
        Some(DrillShape::Slot {
            start: p(-1, 0),
            end: p(1, 0),
            width: Real::one(),
        })
    );
    assert!(
        reimported
            .layout
            .routes
            .iter()
            .any(|route| route.width == edited_width)
    );
}

/// Require a round-drill projection and named omission for a diagonal routed slot.
#[test]
fn kicad_projects_non_native_routed_slots_to_valid_round_drills() {
    let (circuit, mut layout) = fixture();
    layout.land_patterns[0].pads[0].drill = Some(DrillShape::Slot {
        start: p(-1, -1),
        end: p(1, 1),
        width: Real::one(),
    });
    layout.land_patterns[0].pads[0].plating = Plating::Plated;

    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();

    assert!(export.board.contains("(drill 1)"));
    assert!(export.omissions.iter().any(|omission| matches!(
        omission,
        KiCadExportOmission::RoutedSlotProjectedToRound { land_pattern, pad }
            if land_pattern == "R_0603" && pad == "1"
    )));
}

/// Recover native stackup and class minima from board, project and rule companions across two exports.
#[test]
fn kicad_stackup_and_custom_rule_companion_round_trip_exact_policy() {
    let (circuit, mut layout) = fixture();
    let signal = NetId::new("SIGNAL").unwrap();
    layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("power").unwrap(),
        parent: None,
        nets: vec![signal],
        min_trace_width: Some((Real::from(3) / Real::from(5)).unwrap()),
        preferred_trace_width: Some((Real::from(4) / Real::from(5)).unwrap()),
        min_clearance: Some((Real::one() / Real::from(4)).unwrap()),
        preferred_via_land_diameter: Some((Real::from(6) / Real::from(5)).unwrap()),
        preferred_via_drill_diameter: Some((Real::from(3) / Real::from(5)).unwrap()),
        preferred_via_style: None,
        max_length: Some(Real::from(40)),
        max_via_count: Some(3),
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        requires_reference_plane: false,
    });
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(export.board.contains("(setup"));
    assert!(export.board.contains("(stackup"));
    assert!(
        export
            .board
            .contains("(layer \"F.Cu\" (type \"copper\") (thickness 1)")
    );
    assert!(export.board.contains(
        "(layer \"dielectric 1\" (type \"core\") (thickness 2) (material \"hyperphysics:FR4\"))"
    ));
    let design_rules = export.design_rules.as_deref().unwrap();
    assert!(design_rules.starts_with("(version 1)"));
    assert!(design_rules.contains("(rule \"hypercircuit.netclass.power\""));
    assert!(design_rules.contains("(condition \"A.NetName == 'SIGNAL'\")"));
    assert!(design_rules.contains("(constraint track_width (min 0.6mm))"));
    assert!(design_rules.contains("(constraint clearance (min 0.25mm))"));
    assert!(design_rules.contains("(constraint length (max 40mm))"));
    assert!(design_rules.contains("(constraint via_count (max 3))"));
    assert_eq!(export.design_rule_projections.len(), 1);
    let project = export.project.as_deref().unwrap();
    let project_json: serde_json::Value = serde_json::from_str(project).unwrap();
    assert_eq!(
        project_json["net_settings"]["classes"][0]["track_width"],
        serde_json::json!(0.8)
    );
    assert_eq!(
        project_json["net_settings"]["classes"][0]["clearance"],
        serde_json::json!(0.25)
    );
    assert_eq!(
        project_json["net_settings"]["classes"][0]["via_diameter"],
        serde_json::json!(1.2)
    );
    assert_eq!(
        project_json["net_settings"]["classes"][0]["via_drill"],
        serde_json::json!(0.6)
    );
    assert_eq!(
        project_json["net_settings"]["netclass_assignments"]["SIGNAL"],
        serde_json::json!(["power"])
    );
    assert_eq!(export.project_net_class_projections.len(), 1);
    assert!(
        export
            .omissions
            .iter()
            .all(|omission| !matches!(omission, KiCadExportOmission::AdvancedDesignRules { .. }))
    );

    let options = KiCadImportOptions::new(
        CircuitId::new("stackup-rule-import").unwrap(),
        BoardId::new("stackup-rule-import").unwrap(),
        Real::from(99),
    );
    let imported = KiCadImportReport::from_str_with_companions(
        &export.board,
        Some(project),
        Some(design_rules),
        options,
    )
    .unwrap();
    assert!(!imported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadImportOmission::AssumedConductorThickness { .. }
            | KiCadImportOmission::DetailedStackup
            | KiCadImportOmission::BoardRules
            | KiCadImportOmission::ProjectNetClasses
            | KiCadImportOmission::UnsupportedDesignRule { .. }
    )));
    assert_eq!(imported.layout.stackup.layers.len(), 3);
    assert_eq!(imported.layout.stackup.layers[0].thickness, Real::one());
    assert_eq!(imported.layout.stackup.layers[1].thickness, Real::from(2));
    assert_eq!(imported.layout.stackup.layers[2].thickness, Real::one());
    assert_eq!(imported.layout.rules.net_classes, layout.rules.net_classes);

    let reexport = imported
        .layout
        .export_kicad(&imported.circuit, KiCadExportOptions::default())
        .unwrap();
    let reimported = KiCadImportReport::from_str_with_companions(
        &reexport.board,
        reexport.project.as_deref(),
        reexport.design_rules.as_deref(),
        KiCadImportOptions::new(
            CircuitId::new("stackup-rule-reimport").unwrap(),
            BoardId::new("stackup-rule-reimport").unwrap(),
            Real::from(101),
        ),
    )
    .unwrap();
    assert_eq!(
        reimported.layout.stackup.layers,
        imported.layout.stackup.layers
    );
    assert_eq!(
        reimported.layout.rules.net_classes,
        imported.layout.rules.net_classes
    );
}

/// Check emitted inherited minima, preferred values and the signal-integrity omission.
#[test]
fn kicad_custom_rules_report_flattened_and_nonrepresentable_class_policy() {
    let (circuit, mut layout) = fixture();
    layout.rules.net_classes.extend([
        NetClass {
            id: NetClassId::new("base").unwrap(),
            parent: None,
            nets: Vec::new(),
            min_trace_width: Some((Real::one() / Real::from(2)).unwrap()),
            preferred_trace_width: None,
            min_clearance: None,
            preferred_via_land_diameter: None,
            preferred_via_drill_diameter: None,
            preferred_via_style: None,
            max_length: None,
            max_via_count: None,
            target_impedance_ohms: None,
            impedance_tolerance_ohms: None,
            requires_reference_plane: false,
        },
        NetClass {
            id: NetClassId::new("controlled").unwrap(),
            parent: Some(NetClassId::new("base").unwrap()),
            nets: vec![NetId::new("SIGNAL").unwrap()],
            min_trace_width: None,
            preferred_trace_width: Some((Real::from(3) / Real::from(4)).unwrap()),
            min_clearance: Some((Real::one() / Real::from(5)).unwrap()),
            preferred_via_land_diameter: Some(Real::one()),
            preferred_via_drill_diameter: Some((Real::one() / Real::from(2)).unwrap()),
            preferred_via_style: None,
            max_length: None,
            max_via_count: None,
            target_impedance_ohms: Some(Real::from(50)),
            impedance_tolerance_ohms: Some(Real::from(5)),
            requires_reference_plane: true,
        },
    ]);
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    let rules = export.design_rules.as_deref().unwrap();
    assert!(rules.contains("(constraint track_width (min 0.5mm))"));
    assert!(rules.contains("(constraint clearance (min 0.2mm))"));
    assert!(export.omissions.iter().any(|omission| matches!(
        omission,
        KiCadExportOmission::NetClassInheritanceLowered { net_class }
            if net_class == "controlled"
    )));
    let project: serde_json::Value =
        serde_json::from_str(export.project.as_deref().unwrap()).unwrap();
    assert_eq!(
        project["net_settings"]["classes"][1]["track_width"],
        serde_json::json!(0.75)
    );
    assert_eq!(
        project["net_settings"]["classes"][1]["via_diameter"],
        serde_json::json!(1)
    );
    assert_eq!(
        project["net_settings"]["classes"][1]["via_drill"],
        serde_json::json!(0.5)
    );
    assert!(export.omissions.iter().any(|omission| matches!(
        omission,
        KiCadExportOmission::NetClassSignalIntegrityPolicy { net_class }
            if net_class == "controlled"
    )));
    assert!(export.design_rule_projections[0].flattened_inheritance);
}

/// Recover preferred project values and report unsupported composite assignments and wildcard patterns.
#[test]
fn kicad_project_import_keeps_native_defaults_and_reports_composite_patterns() {
    let (circuit, mut layout) = fixture();
    layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("power").unwrap(),
        parent: None,
        nets: vec![NetId::new("SIGNAL").unwrap()],
        min_trace_width: Some((Real::from(3) / Real::from(5)).unwrap()),
        preferred_trace_width: Some((Real::from(4) / Real::from(5)).unwrap()),
        min_clearance: Some((Real::one() / Real::from(4)).unwrap()),
        preferred_via_land_diameter: Some((Real::from(6) / Real::from(5)).unwrap()),
        preferred_via_drill_diameter: Some((Real::from(3) / Real::from(5)).unwrap()),
        preferred_via_style: None,
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        requires_reference_plane: false,
    });
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    let mut project: serde_json::Value =
        serde_json::from_str(export.project.as_deref().unwrap()).unwrap();
    project["net_settings"]["classes"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"name": "backup", "priority": 1}));
    project["net_settings"]["netclass_assignments"]["SIGNAL"] =
        serde_json::json!(["backup", "power"]);
    project["net_settings"]["netclass_patterns"] =
        serde_json::json!([{"pattern": "G*", "netclass": "backup"}]);
    let project = serde_json::to_string(&project).unwrap();
    let imported = KiCadImportReport::from_str_with_companions(
        &export.board,
        Some(&project),
        None,
        KiCadImportOptions::new(
            CircuitId::new("project-policy-import").unwrap(),
            BoardId::new("project-policy-import").unwrap(),
            Real::from(99),
        ),
    )
    .unwrap();
    let power = imported
        .layout
        .rules
        .net_classes
        .iter()
        .find(|class| class.id.as_str() == "power")
        .unwrap();
    assert_eq!(power.min_trace_width, None);
    assert_eq!(
        power.preferred_trace_width,
        Some((Real::from(4) / Real::from(5)).unwrap())
    );
    assert_eq!(
        power.preferred_via_land_diameter,
        Some((Real::from(6) / Real::from(5)).unwrap())
    );
    assert!(imported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadImportOmission::CompositeProjectNetClassAssignment {
            net,
            net_classes
        } if net == "SIGNAL" && net_classes == &vec!["power".to_owned(), "backup".to_owned()]
    )));
    assert!(imported.omissions.iter().any(|omission| matches!(
        omission,
        KiCadImportOmission::UnsupportedProjectNetClassPattern {
            pattern,
            net_class
        } if pattern == "G*" && net_class == "backup"
    )));
}

/// Import companion data with a single rectangular perimeter and two independently named nets.
fn import_project(
    project: &str,
    rules: Option<&str>,
) -> Result<KiCadImportReport, hypercircuit::KiCadImportError> {
    KiCadImportReport::from_str_with_companions(
        r#"(kicad_pcb (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
            (net 1 "probe") (net 2 "track_width")
            (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts")))"#,
        Some(project),
        rules,
        KiCadImportOptions::new(
            CircuitId::new("demo").unwrap(),
            BoardId::new("pcb").unwrap(),
            Real::one(),
        ),
    )
}

/// Retain every decimal digit and the original token even beyond the binary64 exponent range.
#[test]
fn kicad_project_dimensions_preserve_exact_tokens() {
    for version in 3..=5 {
        let project = r#"{"net_settings":{"meta":{"version":VERSION},"classes":[
            {"name":"A","track_width":0.1234567890123456789010,"clearance":1.2300E-003,
             "via_diameter":9007199254740993.00,"via_drill":0.01000}],
             "netclass_assignments":{"track_width":["A"]}}}"#
            .replace("VERSION", &version.to_string());
        let report = import_project(&project, None).unwrap();
        let class = &report.layout.rules.net_classes[0];
        assert_eq!(class.nets, [NetId::new("track_width").unwrap()]);
        for (field, value, token, exact) in [
            (
                "preferred_trace_width",
                &class.preferred_trace_width,
                "0.1234567890123456789010",
                "123456789012345678901/1000000000000000000000",
            ),
            (
                "min_clearance",
                &class.min_clearance,
                "1.2300E-003",
                "123/100000",
            ),
            (
                "preferred_via_land_diameter",
                &class.preferred_via_land_diameter,
                "9007199254740993.00",
                "9007199254740993",
            ),
            (
                "preferred_via_drill_diameter",
                &class.preferred_via_drill_diameter,
                "0.01000",
                "1/100",
            ),
        ] {
            let receipt = report
                .numeric_imports
                .iter()
                .find(|r| r.field == format!("net_class.A.{field}"))
                .unwrap();
            assert_eq!(receipt.source, token);
            assert_eq!(receipt.exact, exact);
            assert_eq!(value.as_ref().unwrap(), &exact.parse::<Real>().unwrap());
        }
    }
    let report = import_project(
        r#"{"net_settings":{"meta":{"version":5},"classes":[
        {"name":"Default","track_width":1e400,"clearance":1e-400}]}}"#,
        None,
    )
    .unwrap();
    let class = &report.layout.rules.net_classes[0];
    let power = format!("1{}", "0".repeat(400)).parse::<Real>().unwrap();
    assert_eq!(class.min_clearance.as_ref().unwrap() * &power, Real::one());
    assert_eq!(class.preferred_trace_width.as_ref().unwrap(), &power);
}

/// Reject repeated decoded keys throughout a project and refuse to coerce quoted dimensions.
#[test]
fn kicad_project_rejects_ambiguous_or_non_numeric_fields() {
    use hypercircuit::KiCadImportError;
    for (extra, key) in [
        (r#""track_width":1,"\u0074rack_width":2"#, "track_width"),
        (r#""other":[{"a":1,"a":1}]"#, "a"),
        (r#""name":"second""#, "name"),
    ] {
        let project = format!(
            r#"{{"net_settings":{{"meta":{{"version":5}},"classes":[{{"name":"A",{extra}}}]}}}}"#
        );
        assert!(
            matches!(import_project(&project,None),Err(KiCadImportError::Parse(message)) if message.contains("duplicate JSON key") && message.contains(key)),
            "{extra}"
        );
    }
    for token in [r#""1.0""#, "true", "null", "[]", "{}"] {
        let project = format!(
            r#"{{"net_settings":{{"meta":{{"version":5}},"classes":[{{"name":"A","track_width":{token}}}]}}}}"#
        );
        assert_eq!(
            import_project(&project, None).unwrap_err(),
            KiCadImportError::InvalidNumber {
                field: "net_class.A.preferred_trace_width".into(),
                token: token.into()
            }
        );
    }
}

/// Check authored rationals against literal nearest-even outputs and the actual JSON bytes.
#[test]
fn kicad_project_writes_the_audited_decimal_and_reimports_it() {
    let mut design = import_project(
        r#"{"net_settings":{"meta":{"version":4},"classes":[{"name":"Default"}]}}"#,
        None,
    )
    .unwrap();
    for (rational, decimal_places, expected) in [
        (
            "123456789012345678901/1000000000000000000000",
            22,
            "0.123456789012345678901",
        ),
        ("2675/1000", 2, "2.68"),
        ("1/100000000", 9, "0.00000001"),
        ("9007199254740993", 2, "9007199254740993"),
    ] {
        let class = &mut design.layout.rules.net_classes[0];
        let authored = rational.parse::<Real>().unwrap();
        class.preferred_trace_width = Some(authored.clone());
        class.min_clearance = Some(authored.clone());
        let export = design
            .layout
            .export_kicad(&design.circuit, KiCadExportOptions { decimal_places })
            .unwrap();
        let project = export.project.as_deref().unwrap();
        for key in ["track_width", "clearance"] {
            let receipt = export
                .numeric_projections
                .iter()
                .find(|r| r.field == format!("project.net_class.Default.{key}"))
                .unwrap();
            assert_eq!(receipt.source, authored.to_string());
            assert_eq!(receipt.emitted, expected);
            assert!(
                project
                    .lines()
                    .any(|line| line.trim().trim_end_matches(',')
                        == format!(r#""{key}": {expected}"#)),
                "{project}"
            );
        }
        let rules = export.design_rules.as_deref().unwrap();
        assert!(rules.contains(&format!("(constraint clearance (min {expected}mm))")));
        let replay = import_project(project, Some(rules)).unwrap();
        let replayed = &replay.layout.rules.net_classes[0];
        assert_eq!(
            replayed.preferred_trace_width,
            Some(expected.parse().unwrap())
        );
        assert_eq!(replayed.min_clearance, Some(expected.parse().unwrap()));
    }
}

/// A rule with the same class name but different membership cannot constrain the project's nets.
#[test]
fn kicad_project_never_retargets_custom_constraints() {
    let rules = r#"(version 1) (rule "hypercircuit.netclass.A"
        (condition "A.NetName == 'track_width'") (constraint clearance (min 1mm)))"#;
    let report = import_project(
        r#"{"net_settings":{"meta":{"version":5},"classes":[{"name":"A","clearance":0.25}],
        "netclass_assignments":{"probe":["A"]}}}"#,
        Some(rules),
    )
    .unwrap();
    assert_eq!(
        report.layout.rules.net_classes[0].nets,
        [NetId::new("probe").unwrap()]
    );
    assert_eq!(
        report.layout.rules.net_classes[0].min_clearance,
        Some("1/4".parse().unwrap())
    );
    assert!(report.omissions.iter().any(|loss| matches!(loss,KiCadImportOmission::UnsupportedDesignRule { rule } if rule=="hypercircuit.netclass.A")));
}

/// An excessive formatting request must not panic, publish partial files or prevent retry.
#[test]
fn kicad_export_preserves_checked_rounding_failures() {
    let (circuit, layout) = fixture();
    let err = layout
        .export_kicad(
            &circuit,
            KiCadExportOptions {
                decimal_places: usize::MAX,
            },
        )
        .unwrap_err();
    assert_eq!(
        err,
        KiCadExportError::DecimalProjection {
            field: "stackup.finished_thickness".into(),
            source: hyperreal::Problem::Exhausted,
        }
    );
    assert_eq!(
        std::error::Error::source(&err)
            .unwrap()
            .downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::Exhausted)
    );
    assert!(
        layout
            .export_kicad(&circuit, KiCadExportOptions::default())
            .is_ok()
    );
}

/// A different member order is immaterial. Keep the same explicit net set and apply its bounds.
#[test]
fn kicad_rule_membership_is_independent_of_project_key_order() {
    let rules = r#"(version 1) (rule "hypercircuit.netclass.A"
        (condition "A.NetName == 'track_width' || A.NetName == 'probe'")
        (constraint clearance (min 1mm)))"#;
    let report = import_project(
        r#"{"net_settings":{"meta":{"version":5},"classes":[{"name":"A","clearance":0.25}],
        "netclass_assignments":{"probe":["A"],"track_width":["A"]}}}"#,
        Some(rules),
    )
    .unwrap();
    let class = &report.layout.rules.net_classes[0];
    assert_eq!(
        class.nets,
        [
            NetId::new("probe").unwrap(),
            NetId::new("track_width").unwrap()
        ]
    );
    assert_eq!(class.min_clearance, Some(Real::one()));
    assert!(
        !report
            .omissions
            .iter()
            .any(|loss| matches!(loss, KiCadImportOmission::UnsupportedDesignRule { .. }))
    );
}

/// Add the specified declarations and features to one valid rectangular board.
fn import_nets(items: &str) -> Result<KiCadImportReport, hypercircuit::KiCadImportError> {
    read_net_board(&format!(
        r#"(kicad_pcb (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
        {items} (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts")))"#
    ))
}

/// Use the same identities and thickness for an original board and its projection.
fn read_net_board(source: &str) -> Result<KiCadImportReport, hypercircuit::KiCadImportError> {
    KiCadImportReport::from_str(
        source,
        KiCadImportOptions::new(
            CircuitId::new("demo").unwrap(),
            BoardId::new("pcb").unwrap(),
            Real::one(),
        ),
    )
}

/// Minimized from the routed segment of hyperdrc's rule-export board.
fn net_segment(reference: &str) -> String {
    format!(r#"(segment (start 10 10) (end 20 10) (width 0.1) (layer "F.Cu") {reference})"#)
}

/// Place two physical pads carrying the same logical number at distinct centers.
fn shared_pin(left: &str, right: &str) -> String {
    format!(
        r#"(footprint "R" (property "Reference" "R1") (at 10 10)
          (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") {left})
          (pad "1" smd rect (at 3 0) (size 1 1) (layers "F.Cu") {right}))"#
    )
}

/// Neither declaration order may choose a route's net when a code has two names.
#[test]
fn kicad_net_declarations_must_agree_in_both_orders() {
    for names in [("probe", "other"), ("other", "probe")] {
        let items = format!(
            r#"(net 1 "{}") (net 1 "{}") {}"#,
            names.0,
            names.1,
            net_segment("(net 1)")
        );
        assert!(matches!(import_nets(&items),
            Err(KiCadImportError::ConflictingNet {field, first:Some(first),second:Some(second)})
                if field=="net[1]" && (first.as_str(),second.as_str())==names));
    }
}

/// Inline names and zone labels cannot contradict the numbered declaration.
#[test]
fn kicad_net_references_must_agree_with_the_board() {
    for feature in [
        net_segment(r#"(net 1 "other")"#),
        r#"(via (at 1 1) (size 2) (drill 1) (layers "F.Cu" "B.Cu") (net 1 "other"))"#.into(),
        r#"(zone (net 1) (net_name "other") (layer "F.Cu")
            (polygon (pts (xy 1 1) (xy 3 1) (xy 3 3))))"#
            .into(),
        shared_pin("(net 1)", r#"(net 1 "other")"#),
    ] {
        let items = format!(r#"(net 1 "probe") {feature}"#);
        assert!(matches!(import_nets(&items),
            Err(KiCadImportError::ConflictingNet {first:Some(first),second:Some(second),..})
                if first.as_str()=="probe" && second.as_str()=="other"));
    }
}

/// A logical pin cannot be partly unconnected or bound to two different nets.
#[test]
fn kicad_net_shared_pin_rejects_different_bindings() {
    for other in [r#"(net 2 "other")"#, "", "(net 0)"] {
        for pads in [shared_pin("(net 1)", other), shared_pin(other, "(net 1)")] {
            let items = format!(r#"(net 1 "probe") (net 2 "other") {pads}"#);
            let Err(KiCadImportError::ConflictingNet {
                field,
                first,
                second,
            }) = import_nets(&items)
            else {
                panic!("expected an explicit conflict on the shared pin");
            };
            assert_eq!(field, "footprint[0].pad[1].pin[1]");
            let mut names = [
                first.as_ref().map(NetId::as_str),
                second.as_ref().map(NetId::as_str),
            ];
            names.sort();
            let expected = other.contains("other").then_some("other");
            assert_eq!(names, [expected, Some("probe")]);
        }
    }
}

/// A quoted number names its own net even when the same digits are a board code.
#[test]
fn kicad_net_numeric_names_survive_board_replay() {
    let mut items = String::from(r#"(net 0 "") (net 1 "probe") (net 1 "probe")"#);
    for reference in [
        "(net 1)",
        r#"(net "1")"#,
        r#"(net "0")"#,
        r#"(net "GND")"#,
        "(net 0)",
    ] {
        items.push_str(&net_segment(reference));
    }
    let first = import_nets(&items).unwrap();
    assert!(
        first
            .omissions
            .contains(&KiCadImportOmission::UnconnectedCopper {
                feature: "segment[4]".into()
            })
    );
    let board = first
        .layout
        .export_kicad(&first.circuit, KiCadExportOptions::default())
        .unwrap()
        .board;
    for report in [first, read_net_board(&board).unwrap()] {
        let names = report
            .layout
            .routes
            .iter()
            .map(|route| route.net.as_str())
            .collect::<Vec<_>>();
        assert_eq!(names, ["probe", "1", "0", "GND"]);
        assert_eq!(report.circuit.nets.len(), 4);
    }
}

/// Both connected and unconnected duplicate pads must remain one pin after export.
#[test]
fn kicad_net_shared_pin_survives_board_replay() {
    for (left, right, connected) in [
        (r#"(net 1 "probe")"#, r#"(net "probe")"#, true),
        ("", r#"(net 0 "")"#, false),
    ] {
        let first =
            import_nets(&format!(r#"(net 1 "probe") {}"#, shared_pin(left, right))).unwrap();
        let export = first
            .layout
            .export_kicad(&first.circuit, KiCadExportOptions::default())
            .unwrap();
        assert_eq!(export.board.matches(r#"(pad "1" "#).count(), 2);
        assert!(
            export
                .omissions
                .contains(&KiCadExportOmission::PadIdentifier {
                    land_pattern: "R".into(),
                    pad: "1#1".into(),
                    pin: "1".into()
                })
        );
        for report in [first, read_net_board(&export.board).unwrap()] {
            let pattern = &report.layout.land_patterns[0];
            assert_eq!(pattern.pads.len(), 2);
            assert_ne!(pattern.pads[0].id, pattern.pads[1].id);
            assert_eq!(pattern.pin_map.len(), 2);
            assert!(
                pattern
                    .pin_map
                    .iter()
                    .all(|mapping| mapping.pin.as_str() == "1")
            );
            assert_eq!(report.circuit.device_models[0].pins.len(), 1);
            let bindings = &report.circuit.instances[0].pins;
            assert_eq!(bindings.len(), usize::from(connected));
            if connected {
                assert_eq!(bindings[0].pin.as_str(), "1");
                assert_eq!(bindings[0].net.as_str(), "probe");
            }
        }
    }
}

/// A dangling or ambiguous reference cannot silently drop or retarget copper.
#[test]
fn kicad_net_unresolved_and_malformed_references_fail() {
    assert!(matches!(
        import_nets(&net_segment("(net 7)")),
        Err(KiCadImportError::UnknownNetCode(7))
    ));
    for reference in [
        "(net -1)",
        r#"(net 1 "")"#,
        "(net 1) (net 2)",
        r#"(net 0 "probe")"#,
        "(net 2147483648)",
        r#"(net 1 "probe" "other")"#,
    ] {
        let items = format!(
            r#"(net 1 "probe") (net 2 "other") {}"#,
            net_segment(reference)
        );
        assert!(matches!(
            import_nets(&items),
            Err(KiCadImportError::Parse(_))
        ));
    }
}

/// Distinct numbered nets cannot silently merge into one logical identity.
#[test]
fn kicad_net_name_cannot_join_different_codes() {
    assert!(matches!(import_nets(r#"(net 1 "probe") (net 2 "probe")"#),
        Err(KiCadImportError::ConflictingNetCodes { net,first:1,second:2 }) if net.as_str()=="probe"));
}

/// A pad number can already contain the suffix normally used for repeated pads.
#[test]
fn kicad_net_generated_pad_ids_do_not_alias_authored_numbers() {
    let pads = shared_pin("", "").replace(
        "(at 10 10)",
        r#"(at 10 10)
        (pad "1#2" smd rect (at 0 3) (size 1 1) (layers "F.Cu"))"#,
    );
    let report = import_nets(&pads).unwrap();
    let pattern = &report.layout.land_patterns[0];
    assert_eq!(pattern.pads.len(), 3);
    assert_eq!(pattern.pads[0].id.as_str(), "1#2");
    assert_ne!(pattern.pads[2].id, pattern.pads[0].id);
    assert_eq!(pattern.pin_map[2].pin.as_str(), "1");
}

/// A pad shared between two pins cannot be represented by taking one mapping.
#[test]
fn kicad_net_pad_with_two_logical_numbers_refuses_export() {
    let (mut circuit, mut layout) = fixture();
    let pin = PinRef::new("2").unwrap();
    circuit.device_models[0].pins.push(DevicePin {
        pin: pin.clone(),
        kind: PinElectricalKind::Passive,
        optional: true,
    });
    layout.land_patterns[0].pin_map.push(PadPinMap {
        pin,
        pad: PadId::new("1").unwrap(),
    });
    assert!(layout.validate(&circuit).is_valid());
    assert!(circuit.validate().is_valid());
    assert!(
        matches!(layout.export_kicad(&circuit,KiCadExportOptions::default()),
        Err(hypercircuit::KiCadExportError::AmbiguousPad {land_pattern,pad})
        if land_pattern=="R_0603" && pad=="1")
    );
}

/// An inline name binds earlier code-only references independently of feature order.
#[test]
fn kicad_net_inline_names_can_resolve_forward_references() {
    let code = net_segment("(net 9)");
    let named = net_segment(r#"(net 9 "named")"#);
    for source in [format!("{code}{named}"), format!("{named}{code}")] {
        let report = import_nets(&source).unwrap();
        assert_eq!(report.circuit.nets.len(), 1);
        assert_eq!(report.layout.routes.len(), 2);
        assert!(
            report
                .layout
                .routes
                .iter()
                .all(|route| route.net.as_str() == "named")
        );
    }
}

/// An unmapped pad cannot inherit a different pad's logical connection by number.
#[test]
fn kicad_net_unmapped_pad_cannot_take_a_logical_number() {
    let (circuit, mut layout) = fixture();
    let pattern = &mut layout.land_patterns[0];
    let mut extra = pattern.pads[0].clone();
    extra.id = PadId::new("P").unwrap();
    extra.center = p(2, 0);
    pattern.pin_map[0].pad = extra.id.clone();
    pattern.pads.push(extra);
    assert!(layout.validate(&circuit).is_valid());
    assert!(
        matches!(layout.export_kicad(&circuit,KiCadExportOptions::default()),
        Err(hypercircuit::KiCadExportError::AmbiguousPad {land_pattern,pad})
        if land_pattern=="R_0603" && pad=="1")
    );
}

/// Exercise the writer's legacy copper slots with distinct internal names in stack order.
fn kicad_stack(conductors: u16) -> (Circuit, PcbLayout) {
    let (circuit, mut layout) = fixture();
    for position in 1..conductors - 1 {
        layout.stackup.layers.insert(
            usize::from(position),
            StackupLayer {
                name: format!("In{position}.Cu"),
                kind: StackupLayerKind::Conductor(TraceLayer(position + 1)),
                thickness: Real::one(),
                material: None,
            },
        );
    }
    (circuit, layout)
}

/// The last representable interior conductor owns slot 30 exactly once.
#[test]
fn kicad_layer_capacity_is_checked_before_publication() {
    let (circuit, layout) = kicad_stack(32);
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert_eq!(
        export
            .board
            .lines()
            .filter(|l| l.ends_with(" signal)"))
            .count(),
        32
    );
    for slot in 1..31 {
        assert!(
            export
                .board
                .contains(&format!(r#"({slot} "In{slot}.Cu" signal)"#))
        );
    }
    assert!(export.board.contains(r#"(31 "B.Cu" signal)"#));
    let imported = read_net_board(&export.board).unwrap();
    assert_eq!(imported.layout.zones[0].layer, TraceLayer(31));
    let (circuit, layout) = kicad_stack(33);
    assert!(layout.validate(&circuit).is_valid());
    assert_eq!(
        layout
            .export_kicad(&circuit, KiCadExportOptions::default())
            .unwrap_err(),
        KiCadExportError::TooManyConductors(33)
    );
}

/// Unknown pad and artwork layers cannot acquire a front copper connection.
#[test]
fn kicad_layer_unknown_references_cannot_select_front() {
    for feature in ["surface", "through", "artwork"] {
        let (circuit, mut layout) = fixture();
        let pattern = &mut layout.land_patterns[0];
        if feature == "artwork" {
            pattern.graphics[0].layer = LayerRole::Copper(TraceLayer(7));
        } else {
            pattern.pads[0].copper_layers = vec![TraceLayer(7)];
            if feature == "through" {
                pattern.pads[0].drill = Some(DrillShape::Round {
                    diameter: Real::one(),
                });
                pattern.pads[0].plating = Plating::Plated;
            }
        }
        assert_eq!(
            layout
                .export_kicad(&circuit, KiCadExportOptions::default())
                .unwrap_err(),
            KiCadExportError::UnknownCopperLayer(TraceLayer(7))
        );
    }
}

/// A plated drill through a board does not imply a copper land on every layer.
#[test]
fn kicad_layer_drilled_pad_retains_its_selected_lands() {
    let (circuit, mut layout) = kicad_stack(4);
    let pad = &mut layout.land_patterns[0].pads[0];
    pad.copper_layers = vec![TraceLayer(0), TraceLayer(1)];
    pad.drill = Some(DrillShape::Round {
        diameter: Real::one(),
    });
    pad.plating = Plating::Plated;
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    let imported = read_net_board(&export.board).unwrap();
    assert_eq!(
        imported.layout.land_patterns[0].pads[0].copper_layers,
        [TraceLayer(0), TraceLayer(3)]
    );
}

/// Distinguish the outer pair, internal copper and the complete stack in board input.
#[test]
fn kicad_layer_masks_select_declared_conductors() {
    for (mask, expected) in [
        (r#""F&B.Cu""#, vec![0, 3]),
        (r#""*In.Cu""#, vec![1, 2]),
        (r#""*.Cu""#, vec![0, 1, 2, 3]),
        (r#""In1.Cu" "F&B.Cu" "B.Cu""#, vec![0, 1, 3]),
    ] {
        let board = format!(
            r#"(kicad_pcb (layers (0 "F.Cu" signal) (4 "In1.Cu" signal)
            (6 "In2.Cu" signal) (2 "B.Cu" signal))
            (footprint "P" (at 1 1) (pad "1" smd rect (at 0 0) (size 1 1) (layers {mask} "F.Mask")))
            (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")))"#
        );
        let report = read_net_board(&board).unwrap();
        assert_eq!(
            report.layout.land_patterns[0].pads[0].copper_layers,
            expected.into_iter().map(TraceLayer).collect::<Vec<_>>()
        );
    }
}

/// Ambiguous layer declarations cannot reassign a feature by source order.
#[test]
fn kicad_layer_declarations_are_unambiguous() {
    for entry in [
        r#"(2 "F.Cu" signal)"#,
        r#"(0 "B.Cu" signal)"#,
        r#"(2 "*.Cu" signal)"#,
    ] {
        let board = format!(
            r#"(kicad_pcb (layers (0 "F.Cu" signal) {entry})
          (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts")))"#
        );
        assert!(matches!(
            read_net_board(&board),
            Err(KiCadImportError::Parse(_))
        ));
    }
}

/// Stackup and feature references must use the same canonical names after lowering.
#[test]
fn kicad_layer_custom_names_are_reported_and_replayable() {
    let (circuit, mut layout) = fixture();
    layout.stackup.layers[0].name = "signal top".into();
    layout.stackup.layers[2].name = "signal bottom".into();
    let export = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    for (layer, emitted) in [("signal top", "F.Cu"), ("signal bottom", "B.Cu")] {
        assert!(
            export
                .omissions
                .contains(&KiCadExportOmission::StackupLayerNameLowered {
                    layer: layer.into(),
                    emitted: emitted.into()
                })
        );
    }
    let imported = read_net_board(&export.board).unwrap();
    assert_eq!(imported.layout.routes[0].layer, TraceLayer(0));
    assert_eq!(imported.layout.zones[0].layer, TraceLayer(1));
    assert_eq!(imported.layout.stackup.layers[2].name, "B.Cu");
}

/// Class intent which cannot enter a custom rule must still appear in the report.
#[test]
fn kicad_layer_unemitted_class_keeps_policy_evidence() {
    let (circuit, mut layout) = fixture();
    let via = hypercircuit::ViaStyleId::new("drilled").unwrap();
    layout.rules.via_styles.push(hypercircuit::ViaStyle {
        id: via.clone(),
        land_diameter: Real::from(2),
        drill_diameter: Real::one(),
        plating: Plating::Plated,
        mask: Default::default(),
        allowed_spans: Vec::new(),
    });
    let base = NetClass {
        id: NetClassId::new("base").unwrap(),
        parent: None,
        nets: Vec::new(),
        min_trace_width: None,
        preferred_trace_width: None,
        min_clearance: None,
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: Some(via),
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: Some(Real::from(50)),
        impedance_tolerance_ohms: None,
        requires_reference_plane: true,
    };
    let derived = NetClass {
        id: NetClassId::new("derived").unwrap(),
        parent: Some(base.id.clone()),
        nets: vec![NetId::new("SIGNAL").unwrap()],
        preferred_via_style: None,
        target_impedance_ohms: None,
        requires_reference_plane: false,
        ..base.clone()
    };
    layout.rules.net_classes = vec![base, derived];
    let report = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(report.design_rules.is_none());
    assert!(report.design_rule_projections.is_empty());
    assert!(report.project.is_some());
    assert!(
        report
            .omissions
            .contains(&KiCadExportOmission::NetClassInheritanceLowered {
                net_class: "derived".into()
            })
    );
    for class in ["base", "derived"] {
        assert!(
            report
                .omissions
                .contains(&KiCadExportOmission::NetClassSignalIntegrityPolicy {
                    net_class: class.into()
                })
        );
        assert!(
            report
                .omissions
                .contains(&KiCadExportOmission::NetClassViaStylePreference {
                    net_class: class.into(),
                    via_style: "drilled".into()
                })
        );
    }
}

/// Validation findings must remain distinguishable from an invalid formatting request.
#[test]
fn kicad_layer_export_separates_precision_and_validation_failures() {
    let (mut circuit, mut layout) = fixture();
    let precision = layout
        .export_kicad(&circuit, KiCadExportOptions { decimal_places: 0 })
        .unwrap_err();
    layout.routes[0].layer = TraceLayer(7);
    let physical = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap_err();
    circuit.nets.push(circuit.nets[0].clone());
    let logical = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap_err();
    assert_eq!(precision, KiCadExportError::ZeroDecimalPlaces);
    assert_eq!(
        physical,
        KiCadExportError::InvalidLayout(vec![LayoutValidationIssue::UnknownRouteLayer {
            route: layout.routes[0].id.clone(),
            layer: TraceLayer(7),
        }])
    );
    assert_eq!(
        logical,
        KiCadExportError::InvalidCircuit(vec![
            hypercircuit::CircuitValidationIssue::DuplicateNet(circuit.nets[0].id.clone()),
            hypercircuit::CircuitValidationIssue::MultipleGroundNets,
        ])
    );
}

/// Place a front land and inner artwork on a board ordered 0, 2, 7, 1.
fn rear_board() -> (Circuit, PcbLayout) {
    let (circuit, mut layout) = kicad_stack(4);
    layout.stackup.layers[2].kind = StackupLayerKind::Conductor(TraceLayer(7));
    layout.placements[0].side = BoardSide::Back;
    layout.land_patterns[0].graphics[0].layer = LayerRole::Copper(TraceLayer(2));
    (circuit, layout)
}

/// Mirror by position across the intervening dielectric and preserve the local layer list.
#[test]
fn rear_layer_terminals_follow_physical_positions() {
    let (circuit, mut layout) = rear_board();
    for (local, expected) in [(0, 1), (1, 0), (2, 7), (7, 2)] {
        layout.land_patterns[0].pads[0].copper_layers = vec![TraceLayer(local)];
        for side in [BoardSide::Back, BoardSide::Front] {
            layout.placements[0].side = side;
            let report = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
            assert_eq!(
                report.problem.terminals[0].layers,
                [TraceLayer(if side == BoardSide::Back {
                    expected
                } else {
                    local
                })]
            );
        }
    }
}

/// Require physical layer names in the file and the inverse mapping in the reusable pattern.
#[test]
fn rear_layer_kicad_replays_local_pad_and_places_artwork() {
    for count in [2, 4] {
        let (circuit, mut layout) = kicad_stack(count);
        layout.placements[0].side = BoardSide::Back;
        if count == 4 {
            layout.land_patterns[0].graphics[0].layer = LayerRole::Copper(TraceLayer(2));
        }
        let board = layout
            .export_kicad(&circuit, KiCadExportOptions::default())
            .unwrap()
            .board;
        assert!(board.lines().any(|line| line.trim().starts_with("(pad ") && line.contains(r#"(layers "B.Cu")"#)));
        if count == 4 {
            assert!(
                board
                    .lines()
                    .any(|line| line.trim().starts_with("(fp_line ")
                        && line.contains(r#"(layer "In2.Cu")"#))
            );
        }
        let imported = read_net_board(&board).unwrap();
        assert_eq!(
            imported.layout.land_patterns[0].pads[0].copper_layers,
            [TraceLayer(0)]
        );
        let next = RoutingProblemReport::from_layout(&imported.circuit, &imported.layout).unwrap();
        assert_eq!(next.problem.terminals[0].layers, [TraceLayer(count - 1)]);
    }
}

/// A footprint authored on the back shares its front-local pattern with an equivalent front copy.
#[test]
fn rear_layer_import_converts_board_names_before_pattern_reuse() {
    let report = read_net_board(
        r#"(kicad_pcb (layers (0 "F.Cu" signal) (4 "In1.Cu" signal)
          (6 "In2.Cu" signal) (2 "B.Cu" signal))
        (footprint "P" (property "Reference" "P1") (at 1 1) (layer "B.Cu")
          (pad "1" smd rect (at 0 0) (size 1 1) (layers "In2.Cu" "B.Cu")))
        (footprint "P" (property "Reference" "P2") (at 3 1) (layer "F.Cu")
          (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "In1.Cu")))
        (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts")))"#,
    )
    .unwrap();
    assert_eq!(report.layout.land_patterns.len(), 1);
    assert_eq!(
        report.layout.land_patterns[0].pads[0].copper_layers,
        [TraceLayer(0), TraceLayer(1)]
    );
    assert_eq!(report.layout.placements[0].side, BoardSide::Back);
    assert_eq!(report.layout.placements[1].side, BoardSide::Front);
}

/// Check the displayed land itself, independent of the always-visible footprint origin.
#[test]
fn rear_layer_svg_filters_physical_lands() {
    let (circuit, layout) = rear_board();
    for layer in [0, 2, 7, 1] {
        let image = layout
            .to_svg(
                &circuit,
                hypercircuit::PcbSvgOptions {
                    layer: Some(TraceLayer(layer)),
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(image.svg.contains(r#"data-pad="1""#), layer == 1);
    }
}

/// A missing reference cannot be reflected into an existing conductor.
#[test]
fn rear_layer_missing_pad_is_rejected() {
    let (circuit, mut layout) = rear_board();
    layout.land_patterns[0].pads[0].copper_layers = vec![TraceLayer(8)];
    for side in [BoardSide::Back, BoardSide::Front] {
        layout.placements[0].side = side;
        assert_eq!(
            RoutingProblemReport::from_layout(&circuit, &layout).unwrap_err(),
            hypercircuit::RoutingAdapterError::UnknownPadLayer {
                instance: layout.placements[0].instance.clone(),
                pad: layout.land_patterns[0].pads[0].id.clone(),
                layer: TraceLayer(8),
            }
        );
        assert_eq!(
            layout.to_svg(&circuit, Default::default()).unwrap_err(),
            hypercircuit::PcbSvgError::InvalidLayout
        );
        assert_eq!(
            layout
                .export_kicad(&circuit, KiCadExportOptions::default())
                .unwrap_err(),
            KiCadExportError::UnknownCopperLayer(TraceLayer(8))
        );
    }
}

/// Physical layer selection also determines the process side of the mask opening.
#[cfg(feature = "geometry")]
#[test]
fn rear_layer_materialization_preserves_pad_and_artwork_ownership() {
    use hypercircuit::{
        MaterializationContext, MaterializationOptions, MaterializedCopperIdentity,
        ProcessLayerRole,
    };
    let (circuit, mut layout) = rear_board();
    layout.routes.clear();
    layout.zones.clear();
    layout.vias.clear();
    layout.land_patterns[0].pads[0].rotation_degrees = Real::zero();
    for context in [
        &MaterializationContext::STRICT,
        &MaterializationContext::APPROXIMATE_512,
    ] {
        let result = layout
            .materialize(
                &circuit,
                context,
                MaterializationOptions {
                    aggregate_layer_images: false,
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(result.copper_features.len(), 2);
        for feature in result.copper_features {
            match feature.identity {
                MaterializedCopperIdentity::Pad { .. } => assert_eq!(feature.layer, TraceLayer(1)),
                MaterializedCopperIdentity::Artwork { .. } => {
                    assert_eq!(feature.layer, TraceLayer(7))
                }
                other => panic!("unexpected copper {other:?}"),
            }
        }
        assert!(
            result
                .process_features
                .iter()
                .any(|f| f.role == ProcessLayerRole::BackSolderMask)
        );
        assert!(
            result
                .process_features
                .iter()
                .all(|f| f.role != ProcessLayerRole::FrontSolderMask)
        );
    }
}

/// A single conductor with an arbitrary identifier reflects to itself.
#[test]
fn rear_layer_single_conductor_is_fixed() {
    let (circuit, mut layout) = fixture();
    layout.stackup = PcbStackup::single_layer(Real::one(), None);
    let only = TraceLayer(u16::MAX);
    layout.stackup.layers[0].kind = StackupLayerKind::Conductor(only);
    layout.land_patterns[0].pads[0].copper_layers = vec![only];
    layout.placements[0].side = BoardSide::Back;
    layout.routes.clear();
    layout.zones.clear();
    layout.keepouts.clear();
    layout.vias.clear();
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(handoff.problem.terminals[0].layers, [only]);
}

/// Neither pad nor artwork copper may escape the declared layers in a successful report.
#[cfg(feature = "geometry")]
#[test]
fn rear_layer_unknown_features_stop_materialization() {
    for artwork in [false, true] {
        let (circuit, mut layout) = rear_board();
        layout.land_patterns[0].pads[0].rotation_degrees = Real::zero();
        if artwork {
            layout.land_patterns[0].graphics[0].layer = LayerRole::Copper(TraceLayer(8));
        } else {
            layout.land_patterns[0].pads[0]
                .copper_layers
                .push(TraceLayer(8));
        }
        assert!(matches!(
            layout.materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                hypercircuit::MaterializationOptions::default()
            ),
            Err(hypercircuit::GeometryMaterializationError::InvalidSourceModel)
        ));
    }
}

/// The board file stores side-adjusted offsets and absolute pad angles.
/// Check raw coordinates before replaying them into routing terminals.
#[test]
fn kicad_frame_places_offset_pads_on_both_faces() {
    for (side, angle, local_x, pad_angle, center) in [
        (BoardSide::Front, 0, 2, -30, p(7, 6)),
        (BoardSide::Back, 0, -2, 30, p(3, 6)),
        (BoardSide::Front, 90, 2, -120, p(4, 7)),
        (BoardSide::Back, 90, -2, -60, p(4, 3)),
    ] {
        let (circuit, mut layout) = fixture();
        layout.placements[0].side = side;
        layout.placements[0].rotation_degrees = Real::from(angle);
        layout.land_patterns[0].pads[0].center = p(2, 1);
        let export = layout.export_kicad(&circuit, Default::default()).unwrap();
        assert!(export.board.contains(&format!("(at 5 5 {})", -angle)));
        assert!(export.board.contains(&format!(
            r#"(pad "1" smd rect (at {local_x} 1 {pad_angle})"#
        )));
        assert!(export.numeric_projections.iter().any(
            |item| item.field.ends_with(".pad.1.rotation")
                && item.source == "30"
                && item.emitted == pad_angle.to_string()
        ));
        let imported = read_net_board(&export.board).unwrap();
        assert_eq!(
            imported.layout.placements[0].rotation_degrees,
            Real::from(angle)
        );
        let pad = &imported.layout.land_patterns[0].pads[0];
        assert_eq!(pad.center, p(2, 1));
        assert_eq!(pad.rotation_degrees, Real::from(30));
        let routed =
            RoutingProblemReport::from_layout(&imported.circuit, &imported.layout).unwrap();
        assert_eq!(routed.problem.terminals[0].center, center);
    }
}

/// A missing pad angle means zero in board coordinates. Fractional angles
/// remain exact and opposite-side instances recover the same authored pad.
#[test]
fn kicad_frame_recovers_reusable_pattern_before_interning() {
    let board = read_net_board(
        r#"(kicad_pcb (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
        (footprint "R" (layer "F.Cu") (at 3 3 22.5) (property "Reference" "R1")
          (pad "1" smd rect (at 1 2) (size 2 1) (layers "F.Cu")))
        (footprint "R" (layer "B.Cu") (at 5 5 10.25) (property "Reference" "R2")
          (pad "1" smd rect (at -1 2 32.75) (size 2 1) (layers "B.Cu")))
        (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts")))"#,
    )
    .unwrap();
    assert_eq!(board.layout.land_patterns.len(), 1);
    let pad = &board.layout.land_patterns[0].pads[0];
    assert_eq!(pad.center, p(1, 2));
    assert_eq!(pad.rotation_degrees, "22.5".parse::<Real>().unwrap());
    assert_eq!(
        board.layout.placements[1].rotation_degrees,
        "-10.25".parse::<Real>().unwrap()
    );
    assert!(
        board
            .numeric_imports
            .iter()
            .any(|r| r.source == "32.75" && r.field.ends_with(".rotation_degrees"))
    );
}

/// Reflect local geometry once, including vertices inside a rotated custom pad.
#[test]
fn kicad_frame_rear_artwork_and_custom_pad_use_local_axes() {
    let (circuit, mut layout) = fixture();
    layout.placements[0].side = BoardSide::Back;
    layout.placements[0].rotation_degrees = Real::from(90);
    let pattern = &mut layout.land_patterns[0];
    pattern.pads[0].shape = PadShape::Polygon {
        vertices: vec![p(-1, -1), p(3, -1), p(0, 1)],
    };
    for (name, primitive) in [
        (
            "dot",
            LandPatternGraphicPrimitive::Circle {
                center: p(2, 1),
                radius: Real::one(),
            },
        ),
        (
            "label",
            LandPatternGraphicPrimitive::Text {
                text: "ABC".into(),
                position: p(2, 1),
                height: Real::one(),
                rotation_degrees: Real::from(15),
            },
        ),
    ] {
        pattern.graphics.push(LandPatternGraphic {
            id: LandPatternGraphicId::new(name).unwrap(),
            layer: LayerRole::FrontSilkscreen,
            stroke_width: Some(Real::one()),
            primitive,
        });
    }
    let board = layout
        .export_kicad(&circuit, Default::default())
        .unwrap()
        .board;
    assert!(board.contains("(fp_line (start 2 -1) (end -2 -1)"));
    assert!(board.contains("(fp_poly (pts (xy 3 -2) (xy -3 -2)"));
    assert!(board.contains("(gr_poly (pts (xy 1 -1) (xy -3 -1) (xy 0 1)"));
    assert!(board.contains("(fp_circle (center -2 1) (end -1 1)"));
    assert!(board.contains(r#"(fp_text user "ABC" (at -2 1 -75)"#));
    assert!(board.contains("(justify mirror)"));
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Check pad geometry before placement, without treating signed process margins
/// or an intentionally empty conductor selection as land dimensions.
#[test]
fn admission_pad_geometry_and_drills() {
    use hypercircuit::{PadDimension, PadGeometryError};
    let (circuit, mut layout) = fixture();
    let pattern = &mut layout.land_patterns[0];
    let key = pattern.id.clone();
    let pad = &mut pattern.pads[0];
    let id = pad.id.clone();
    pad.copper_layers.clear();
    pad.solder_mask_margin = Some(-Real::one());
    pad.paste_margin = Some(-Real::one());
    let rounded = |radius| PadShape::RoundedRectangle {
        width: Real::from(2),
        height: Real::from(6),
        corner_radius: radius,
    };
    for radius in [Real::zero(), Real::one()] {
        layout.land_patterns[0].pads[0].shape = rounded(radius);
        assert!(layout.validate(&circuit).is_valid());
    }
    for (shape, drill, expected) in [
        (
            PadShape::Circle {
                diameter: Real::zero(),
            },
            None,
            PadGeometryError::NonPositive(PadDimension::Diameter),
        ),
        (
            PadShape::Rectangle {
                width: Real::one(),
                height: -Real::one(),
            },
            None,
            PadGeometryError::NonPositive(PadDimension::Height),
        ),
        (
            PadShape::Obround {
                width: Real::zero(),
                height: Real::one(),
            },
            None,
            PadGeometryError::NonPositive(PadDimension::Width),
        ),
        (rounded(Real::from(2)), None, PadGeometryError::CornerRadius),
        (rounded(-Real::one()), None, PadGeometryError::CornerRadius),
        (
            PadShape::Polygon {
                vertices: vec![p(0, 0), p(1, 0)],
            },
            None,
            PadGeometryError::TooFewVertices,
        ),
        (
            rounded(Real::one()),
            Some(DrillShape::Round {
                diameter: Real::zero(),
            }),
            PadGeometryError::NonPositive(PadDimension::DrillDiameter),
        ),
        (
            rounded(Real::one()),
            Some(DrillShape::Slot {
                start: p(0, 0),
                end: p(0, 2),
                width: -Real::one(),
            }),
            PadGeometryError::NonPositive(PadDimension::SlotWidth),
        ),
    ] {
        let pad = &mut layout.land_patterns[0].pads[0];
        pad.shape = shape;
        pad.drill = drill;
        let problem = hypercircuit::PadGeometryIssue {
            land_pattern: key.clone(),
            pad: id.clone(),
            error: expected,
        };
        assert_eq!(
            layout.validate(&circuit).issues,
            [LayoutValidationIssue::PadGeometry(Box::new(problem))]
        );
    }
}

/// The radius is positive but its comparison to half the width is unresolved.
/// Exercise the original receipt at each consumer before any output is published.
#[test]
fn admission_symbolic_radius_stops_consumers() {
    use hypercircuit::{
        PadDimension, PadGeometryError, PlacementResolutionIssue, PlacementSolveIssue,
        PlacementSolvePolicy,
    };
    let (circuit, mut layout) = fixture();
    let pattern = &mut layout.land_patterns[0];
    let pad = &mut pattern.pads[0];
    let radius = Real::one() + symbolic::symbolic_zero();
    let width = Real::from(2);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::compare_reals(
        &(&radius + &radius),
        &width,
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("radius fixture must need more proof")
    };
    pad.shape = PadShape::RoundedRectangle {
        width,
        height: Real::from(4),
        corner_radius: radius,
    };
    let issue = Box::new(hypercircuit::PadGeometryIssue {
        land_pattern: pattern.id.clone(),
        pad: pad.id.clone(),
        error: PadGeometryError::Undecided {
            field: PadDimension::CornerRadius,
            needed,
            stage,
        },
    });
    assert_eq!(
        layout.validate(&circuit).issues,
        [LayoutValidationIssue::PadGeometry(issue.clone())]
    );
    assert_eq!(
        layout.resolve_placement_constraints(&circuit).issues,
        [PlacementResolutionIssue::PadGeometry(issue.clone())]
    );
    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert_eq!(
        report.issues,
        [PlacementSolveIssue::ConstraintResolution(
            PlacementResolutionIssue::PadGeometry(issue.clone())
        )]
    );
    assert_eq!(report.placements, layout.placements);
    assert!(report.moves.is_empty());
    assert_eq!(
        RoutingProblemReport::from_layout(&circuit, &layout).unwrap_err(),
        hypercircuit::RoutingAdapterError::PadGeometry(issue.clone())
    );
    #[cfg(feature = "geometry")]
    for context in [
        hypercircuit::MaterializationContext::STRICT,
        hypercircuit::MaterializationContext::APPROXIMATE_512,
    ] {
        assert_eq!(
            layout
                .materialize(&circuit, &context, Default::default())
                .unwrap_err(),
            hypercircuit::GeometryMaterializationError::PadGeometry(issue.clone())
        );
    }
}

/// Cancellation must be observable even for ordinary integer dimensions and a
/// fresh attempt on the same model must still succeed.
#[test]
fn admission_pad_cancellation_is_retryable() {
    use hypersolve::work_budget::{self, CancellationToken, WorkBudget, WorkKind};
    let (circuit, layout) = fixture();
    let token = CancellationToken::new();
    token.cancel();
    let outcome = work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert!(layout.validate(&circuit).issues.iter().any(|issue| matches!(issue,
            LayoutValidationIssue::PadGeometry(problem) if matches!(problem.error,
                hypercircuit::PadGeometryError::WorkDenied(error) if error.kind()==WorkKind::Cancellation))));
    });
    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(layout.validate(&circuit).is_valid());
}

/// Report each missing source conductor even after an earlier selection matched.
#[test]
fn admission_pattern_artwork_and_keepout_layers() {
    let (circuit, mut layout) = fixture();
    let layer = TraceLayer(19);
    let pattern = &mut layout.land_patterns[0];
    pattern.pads[0].copper_layers.push(layer);
    pattern.graphics[0].layer = LayerRole::Copper(layer);
    layout.keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(0), layer]);
    let expected = [
        LayoutValidationIssue::UnknownPadLayer {
            land_pattern: pattern.id.clone(),
            pad: pattern.pads[0].id.clone(),
            layer,
        },
        LayoutValidationIssue::UnknownGraphicLayer {
            land_pattern: pattern.id.clone(),
            graphic: pattern.graphics[0].id.clone(),
            layer,
        },
        LayoutValidationIssue::UnknownKeepoutLayer {
            keepout: layout.keepouts[0].id.clone(),
            layer,
        },
    ];
    assert_eq!(layout.validate(&circuit).issues, expected);
}

/// Check an error at finite precision only after independent source admission.
/// A retry with eleven places must emit the original nonzero decimal.
fn check_kicad_dimension(circuit: &Circuit, layout: &PcbLayout, field: &str) {
    assert!(layout.validate(circuit).is_valid(), "{field}");
    let error = layout
        .export_kicad(circuit, KiCadExportOptions::default())
        .err()
        .unwrap_or_else(|| panic!("published zero for {field}"));
    assert_eq!(
        error,
        KiCadExportError::DegenerateDimension(field.to_owned())
    );
    let report = layout
        .export_kicad(circuit, KiCadExportOptions { decimal_places: 11 })
        .unwrap();
    assert!(
        report
            .numeric_projections
            .iter()
            .any(|p| p.field == field && p.emitted != "0")
    );
}

/// A width of a quarter or half of one output unit would make the exported
/// segment inadmissible. The next tenth of a unit above the tie rounds up.
#[test]
fn kicad_dimension_route_width_survives_reimport_or_fails_before_publication() {
    let mut board = import_nets(&format!(r#"(net 1 "probe") {}"#, net_segment("(net 1)"))).unwrap();
    for token in ["0.00000000025", "0.0000000005"] {
        let width: Real = token.parse().unwrap();
        board.layout.routes[0].width = width.clone();
        check_kicad_dimension(&board.circuit, &board.layout, "route.kicad-segment-0.width");
        let retry = board
            .layout
            .export_kicad(&board.circuit, KiCadExportOptions { decimal_places: 11 })
            .unwrap();
        assert_eq!(
            read_net_board(&retry.board).unwrap().layout.routes[0].width,
            width
        );
    }
    board.layout.routes[0].width = "0.0000000006".parse().unwrap();
    let report = board
        .layout
        .export_kicad(&board.circuit, KiCadExportOptions::default())
        .unwrap();
    assert_eq!(
        read_net_board(&report.board).unwrap().layout.routes[0].width,
        "0.000000001".parse::<Real>().unwrap()
    );
}

/// Each independently valid board has one required size that vanishes.
/// Model scales may be negative. Zero coordinates, clearance, hatch gap
/// and thermal air gap remain valid at the same precision.
#[test]
fn kicad_dimension_distinguishes_required_sizes_from_allowed_zero() {
    use hypercircuit::{
        CopperZoneConnection, CopperZoneFill, Pcb3dModelFormat, Pcb3dModelReference,
        Pcb3dModelTransform,
    };
    let (circuit, mut board) = fixture();
    let small: Real = "0.0000000005".parse().unwrap();
    board.zones[0].fill = CopperZoneFill::Hatched {
        line_width: Real::one(),
        gap: Real::zero(),
        angle_degrees: Real::zero(),
    };
    board.zones[0].connection = CopperZoneConnection::ThermalRelief {
        air_gap: Real::zero(),
        spoke_width: Real::one(),
        spoke_count: 4,
    };
    board
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    let mut layout = board.clone();
    layout.stackup.layers[1].thickness = small.clone();
    check_kicad_dimension(&circuit, &layout, "stackup.layer[1].thickness");
    let mut layout = board.clone();
    layout.land_patterns[0].pads[0].shape = PadShape::Circle {
        diameter: small.clone(),
    };
    check_kicad_dimension(&circuit, &layout, "land_pattern.R_0603.pad.1.width");
    let mut layout = board.clone();
    layout.land_patterns[0].pads[0].drill = Some(DrillShape::Round {
        diameter: small.clone(),
    });
    check_kicad_dimension(&circuit, &layout, "land_pattern.R_0603.pad.1.drill");
    let mut layout = board.clone();
    layout.land_patterns[0].graphics[0].stroke_width = Some(small.clone());
    check_kicad_dimension(
        &circuit,
        &layout,
        "land_pattern.R_0603.graphic.silk-reference-line.stroke_width",
    );
    let mut layout = board.clone();
    layout.land_patterns[0].models.push(Pcb3dModelReference {
        uri: "body.obj".into(),
        format: Pcb3dModelFormat::WavefrontObj,
        transform: Pcb3dModelTransform {
            scale_z: -small.clone(),
            ..Default::default()
        },
    });
    check_kicad_dimension(&circuit, &layout, "land_pattern.R_0603.models[0].scale_z");
    let mut layout = board.clone();
    layout.vias[0].drill_diameter = small.clone();
    check_kicad_dimension(&circuit, &layout, "via.signal-via.drill_diameter");
    layout.vias[0].land_diameter = small.clone();
    check_kicad_dimension(&circuit, &layout, "via.signal-via.land_diameter");
    let mut layout = board.clone();
    if let CopperZoneFill::Hatched { line_width, .. } = &mut layout.zones[0].fill {
        *line_width = small.clone();
    }
    check_kicad_dimension(&circuit, &layout, "zone.signal-zone.hatch.line_width");
    if let CopperZoneConnection::ThermalRelief { spoke_width, .. } = &mut board.zones[0].connection
    {
        *spoke_width = small;
    }
    check_kicad_dimension(&circuit, &board, "zone.signal-zone.thermal.spoke_width");
}

/// Apply the same nonzero requirement to a custom rule and a project-only
/// preference. Neither companion may silently change a positive constraint.
#[test]
fn kicad_dimension_checks_both_companions() {
    let mut design = import_project(
        r#"{"net_settings":{"meta":{"version":4},"classes":[{"name":"Default"}]}}"#,
        None,
    )
    .unwrap();
    let small: Real = "0.0000000005".parse().unwrap();
    design.layout.rules.net_classes[0].preferred_trace_width = Some(small.clone());
    check_kicad_dimension(
        &design.circuit,
        &design.layout,
        "project.net_class.Default.track_width",
    );
    design.layout.rules.net_classes[0].min_clearance = Some(small);
    check_kicad_dimension(
        &design.circuit,
        &design.layout,
        "net_class.Default.min_clearance",
    );
}

/// The same tie must fail for a written circular track. A cubic is
/// already omitted by this exporter, so its unused projected width
/// remains an audit record and does not suppress the omission.
#[test]
fn kicad_dimension_applies_to_written_segments_only() {
    let mut board = import_nets(
        r#"(net 1 "probe") (arc (start 5 10) (mid 10 5) (end 15 10) (width 0.1) (layer "F.Cu") (net 1))"#,
    ).unwrap();
    board.layout.routes[0].width = "0.0000000005".parse().unwrap();
    check_kicad_dimension(&board.circuit, &board.layout, "route.kicad-arc-0.width");
    board.layout.routes[0].segments =
        vec![hyperpath::CubicBezier::new(p(5, 10), p(7, 5), p(13, 5), p(15, 10)).into()];
    let report = board
        .layout
        .export_kicad(&board.circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(
        report
            .omissions
            .contains(&KiCadExportOmission::CubicRouteBezier {
                route: "kicad-arc-0".into(),
                segment: 0,
            })
    );
    assert!(
        report
            .numeric_projections
            .iter()
            .any(|p| p.field == "route.kicad-arc-0.width" && p.emitted == "0")
    );
    assert!(
        read_net_board(&report.board)
            .unwrap()
            .layout
            .routes
            .is_empty()
    );
}

#[path = "support/route_handoff.rs"]
mod route_handoff;
