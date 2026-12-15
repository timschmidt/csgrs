//! Check circuit-owned wire endpoints, hierarchical sheet boundaries and drawing output.

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitInstance, CircuitInstanceId, ComponentId, DeviceModel,
    DeviceModelId, DeviceModelKind, DevicePin, Net, NetId, PinBinding, PinElectricalKind, PinRef,
    Real, SchematicEndpoint, SchematicGraphic, SchematicGraphicFill, SchematicLabel,
    SchematicLabelId, SchematicLayout, SchematicPinPlacement, SchematicPinSide, SchematicPoint,
    SchematicSheet, SchematicSheetId, SchematicSheetLink, SchematicSheetLinkId, SchematicSheetPort,
    SchematicSheetPortId, SchematicSvgOptions, SchematicSymbol, SchematicSymbolDefinition,
    SchematicSymbolDefinitionId, SchematicSymbolId, SchematicSymbolUnit, SchematicValidationIssue,
    SchematicWire, SchematicWireId, TransientPolicy,
};

/// Build an exact page point from integer drawing units.
fn point(x: i64, y: i64) -> SchematicPoint {
    SchematicPoint::new(Real::from(x), Real::from(y))
}

/// Connect opposing driver and receiver pins through one bend. The spare net
/// provides a conflicting binding.
fn fixture() -> (Circuit, SchematicLayout, NetId) {
    let signal = NetId::new("SIGNAL").unwrap();
    let other = NetId::new("OTHER").unwrap();
    let output_model = DeviceModelId::new("driver").unwrap();
    let input_model = DeviceModelId::new("receiver").unwrap();
    let pin = PinRef::new("1").unwrap();
    let model = |id: DeviceModelId, kind| DeviceModel {
        id,
        kind: DeviceModelKind::Custom("logic".into()),
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind,
            optional: false,
        }],
        parameters: Vec::new(),
    };
    let instance = |id: &str, model: DeviceModelId| CircuitInstance {
        id: CircuitInstanceId::new(id).unwrap(),
        component: ComponentId::new(id).unwrap(),
        part: None,
        model,
        pins: vec![PinBinding {
            pin: pin.clone(),
            net: signal.clone(),
        }],
        parameters: Vec::new(),
    };
    let circuit = Circuit::new(
        CircuitId::new("schematic").unwrap(),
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
    .with_device_model(model(output_model.clone(), PinElectricalKind::Output))
    .with_device_model(model(input_model.clone(), PinElectricalKind::Input))
    .with_instance(instance("U1", output_model))
    .with_instance(instance("U2", input_model));

    let pin_placement = |side| SchematicPinPlacement {
        pin: pin.clone(),
        position: match side {
            SchematicPinSide::Right => point(10, 0),
            _ => point(-10, 0),
        },
        side,
    };
    let left = SchematicSymbolId::new("U1:A").unwrap();
    let right = SchematicSymbolId::new("U2:A").unwrap();
    let left_definition = SchematicSymbolDefinitionId::new("driver-symbol").unwrap();
    let right_definition = SchematicSymbolDefinitionId::new("receiver-symbol").unwrap();
    let definition = |id, model, side| SchematicSymbolDefinition {
        id,
        model,
        name: "logic".into(),
        units: vec![SchematicSymbolUnit {
            unit: 1,
            body_width: Real::from(20),
            body_height: Real::from(14),
            pins: vec![pin_placement(side)],
            graphics: vec![SchematicGraphic::Rectangle {
                start: point(-10, -7),
                end: point(10, 7),
                stroke_width: Real::one(),
                fill: SchematicGraphicFill::Background,
            }],
        }],
    };
    let layout = SchematicLayout {
        symbol_definitions: vec![
            definition(
                left_definition.clone(),
                DeviceModelId::new("driver").unwrap(),
                SchematicPinSide::Right,
            ),
            definition(
                right_definition.clone(),
                DeviceModelId::new("receiver").unwrap(),
                SchematicPinSide::Left,
            ),
        ],
        symbols: vec![
            SchematicSymbol {
                id: left.clone(),
                instance: CircuitInstanceId::new("U1").unwrap(),
                definition: left_definition,
                unit: 1,
                position: point(0, 0),
                quarter_turns: 0,
            },
            SchematicSymbol {
                id: right.clone(),
                instance: CircuitInstanceId::new("U2").unwrap(),
                definition: right_definition,
                unit: 1,
                position: point(50, 0),
                quarter_turns: 0,
            },
        ],
        ports: Vec::new(),
        wires: vec![SchematicWire {
            id: SchematicWireId::new("signal-wire").unwrap(),
            net: signal.clone(),
            from: SchematicEndpoint::Pin {
                symbol: left,
                pin: pin.clone(),
            },
            waypoints: vec![point(25, 0)],
            to: SchematicEndpoint::Pin { symbol: right, pin },
        }],
        labels: vec![SchematicLabel {
            id: SchematicLabelId::new("signal-label").unwrap(),
            net: signal.clone(),
            position: point(25, -3),
            text: "SIGNAL".into(),
        }],
        sheets: Vec::new(),
        sheet_ports: Vec::new(),
        sheet_links: Vec::new(),
    };
    (circuit, layout, signal)
}

/// Split the original wire across parent and child pages linked by ports on the
/// same net.
fn hierarchical_fixture() -> (Circuit, SchematicLayout) {
    let (circuit, mut layout, signal) = fixture();
    let root = SchematicSheetId::new("root").unwrap();
    let child = SchematicSheetId::new("receiver-sheet").unwrap();
    let root_port = SchematicSheetPortId::new("root-signal").unwrap();
    let child_port = SchematicSheetPortId::new("receiver-signal").unwrap();
    let original = layout.wires.remove(0);
    let root_wire = SchematicWireId::new("root-signal-wire").unwrap();
    let child_wire = SchematicWireId::new("receiver-signal-wire").unwrap();
    layout.wires = vec![
        SchematicWire {
            id: root_wire.clone(),
            net: signal.clone(),
            from: original.from,
            waypoints: Vec::new(),
            to: SchematicEndpoint::SheetPort(root_port.clone()),
        },
        SchematicWire {
            id: child_wire.clone(),
            net: signal.clone(),
            from: SchematicEndpoint::SheetPort(child_port.clone()),
            waypoints: Vec::new(),
            to: original.to,
        },
    ];
    layout.sheets = vec![
        SchematicSheet {
            id: root.clone(),
            title: "Driver".into(),
            parent: None,
            symbols: vec![SchematicSymbolId::new("U1:A").unwrap()],
            ports: Vec::new(),
            wires: vec![root_wire],
            labels: vec![SchematicLabelId::new("signal-label").unwrap()],
        },
        SchematicSheet {
            id: child.clone(),
            title: "Receiver".into(),
            parent: Some(root.clone()),
            symbols: vec![SchematicSymbolId::new("U2:A").unwrap()],
            ports: Vec::new(),
            wires: vec![child_wire],
            labels: Vec::new(),
        },
    ];
    layout.sheet_ports = vec![
        SchematicSheetPort {
            id: root_port.clone(),
            sheet: root,
            net: signal.clone(),
            name: "SIGNAL".into(),
            position: point(20, 0),
        },
        SchematicSheetPort {
            id: child_port.clone(),
            sheet: child,
            net: signal,
            name: "SIGNAL".into(),
            position: point(30, 0),
        },
    ];
    layout.sheet_links = vec![SchematicSheetLink {
        id: SchematicSheetLinkId::new("driver-to-receiver").unwrap(),
        parent_port: root_port,
        child_port,
    }];
    (circuit, layout)
}

/// Validate the pin bindings, then require a wire, reference text and projection
/// receipts in the rendered view.
#[test]
fn schematic_validates_typed_endpoints_and_renders_audited_svg() {
    let (circuit, layout, _) = fixture();
    assert!(layout.validate(&circuit).is_valid());

    let svg = layout
        .to_svg(&circuit, SchematicSvgOptions::default())
        .unwrap();
    assert!(svg.svg.starts_with("<svg"));
    assert!(svg.svg.contains("<polyline"));
    assert!(svg.svg.contains("U1"));
    assert!(!svg.projections.is_empty());
}

/// Changing just the wire net must report disagreement with its pinned endpoints.
#[test]
fn schematic_rejects_wire_net_that_disagrees_with_pin_bindings() {
    let (circuit, mut layout, _) = fixture();
    layout.wires[0].net = NetId::new("OTHER").unwrap();
    let report = layout.validate(&circuit);
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        SchematicValidationIssue::WireEndpointNetMismatch { .. }
    )));
}

/// Render both sides of the sheet link and replay the native document when
/// interchange is enabled.
#[test]
fn hierarchical_schematic_validates_renders_pages_and_round_trips() {
    let (circuit, layout) = hierarchical_fixture();
    assert!(layout.validate(&circuit).is_valid());

    let book = layout
        .to_svg_book(&circuit, SchematicSvgOptions::default())
        .unwrap();
    assert_eq!(book.pages.len(), 2);
    assert_eq!(book.pages[0].title, "Driver");
    assert_eq!(book.pages[1].title, "Receiver");
    assert!(book.pages.iter().all(|page| {
        page.report.svg.contains("data-sheet-port") && !page.report.projections.is_empty()
    }));

    #[cfg(feature = "interchange")]
    {
        let document = hypercircuit::SemanticDocument::new(circuit, Some(layout)).unwrap();
        let restored =
            hypercircuit::SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
        assert_eq!(restored, document);
    }
}

/// Require both hierarchy and net diagnostics when a parent cycle accompanies a
/// broken sheet link.
#[test]
fn hierarchical_schematic_rejects_cycles_and_boundary_net_disagreement() {
    let (circuit, mut layout) = hierarchical_fixture();
    layout.sheet_ports[1].net = NetId::new("OTHER").unwrap();
    layout.sheets[0].parent = Some(SchematicSheetId::new("receiver-sheet").unwrap());
    let report = layout.validate(&circuit);

    assert!(
        report
            .issues
            .iter()
            .any(|issue| matches!(issue, SchematicValidationIssue::SheetHierarchyCycle(_)))
    );
    assert!(
        report
            .issues
            .iter()
            .any(|issue| matches!(issue, SchematicValidationIssue::SheetLinkNetMismatch(_)))
    );
}

/// Combine signed turns without overflowing their storage type and
/// render the actual angle for each orientation.
#[test]
fn rotated_text_composes_all_signed_turns() {
    let (circuit, mut layout, _) = fixture();
    for (symbol, text, angle) in [(0, 2, 180), (0, -1, 270), (127, 127, 180), (-128, -127, 90)] {
        layout.symbols[0].quarter_turns = symbol;
        layout.symbol_definitions[0].units[0].graphics = vec![SchematicGraphic::Text {
            position: point(2, 1),
            text: "label".into(),
            size: Real::one(),
            quarter_turns: text,
        }];
        let svg = layout
            .to_svg(&circuit, SchematicSvgOptions::default())
            .unwrap()
            .svg;
        assert!(svg.contains(&format!("transform=\"rotate({angle} ")));
    }
}

/// An optional pin can be drawn unconnected. Attaching a wire requires
/// a circuit binding even when the model does not require the pin.
#[test]
fn drawn_wire_requires_a_bound_pin() {
    let (mut circuit, mut layout, _) = fixture();
    circuit.device_models[0].pins[0].optional = true;
    circuit.instances[0].pins.clear();
    assert!(circuit.validate().is_valid());
    assert_eq!(
        layout.validate(&circuit).issues,
        [SchematicValidationIssue::UnboundWirePin {
            wire: layout.wires[0].id.clone(),
            symbol: layout.symbols[0].id.clone(),
            pin: PinRef::new("1").unwrap()
        }]
    );
    #[cfg(feature = "interchange")]
    assert!(hypercircuit::SemanticDocument::new(circuit.clone(), Some(layout.clone())).is_err());
    assert_eq!(
        layout.to_svg(&circuit, Default::default()),
        Err(hypercircuit::SchematicSvgError::InvalidLayout)
    );
    assert!(matches!(
        layout.export_kicad_schematic(&circuit, Default::default()),
        Err(hypercircuit::KiCadSchematicExportError::InvalidDesign)
    ));
    layout.wires.clear();
    assert!(layout.validate(&circuit).is_valid());
}

/// Decimal ties round once on the exact input. Retain digits beyond
/// binary64 precision in the text coordinate and its matching receipt.
#[test]
fn svg_uses_the_audited_decimal_tokens() {
    let (circuit, mut layout, _) = fixture();
    layout.labels[0].position = SchematicPoint::new(
        "9007199254740993.125".parse().unwrap(),
        "-1.015".parse().unwrap(),
    );
    let report = layout
        .to_svg(
            &circuit,
            SchematicSvgOptions {
                decimal_places: 2,
                ..Default::default()
            },
        )
        .unwrap();
    for (axis, expected) in [("x", "9007199254740993.12"), ("y", "-1.02")] {
        let field = format!("label.signal-label.{axis}");
        assert_eq!(
            report
                .projections
                .iter()
                .find(|p| p.field == field)
                .unwrap()
                .emitted,
            expected
        );
    }
    assert!(
        report
            .svg
            .contains(r#"<text x="9007199254740993.12" y="-1.02""#)
    );
}

/// On the radius-five circle, the point at the left selects the long
/// path between the right and bottom extrema in the Y-down frame.
#[test]
fn svg_keeps_the_major_arc_through_the_selected_point() {
    let (circuit, mut layout, _) = fixture();
    for (start, mid, end, flags) in [
        (point(5, 0), point(-5, 0), point(0, 5), "1 0"),
        (point(5, 0), point(-3, 4), point(0, 5), "1 0"),
        (point(0, 5), point(-5, 0), point(5, 0), "1 1"),
        (point(5, 0), point(3, 4), point(0, 5), "0 1"),
        (point(5, 0), point(0, -5), point(-5, 0), "0 0"),
    ] {
        layout.symbol_definitions[0].units[0].graphics = vec![SchematicGraphic::Arc {
            start,
            mid,
            end,
            stroke_width: Real::one(),
        }];
        let report = layout.to_svg(&circuit, Default::default()).unwrap();
        assert_eq!(report.svg.matches(" A ").count(), 1);
        assert!(
            report
                .svg
                .contains(&format!(" A 5.000000 5.000000 0 {flags} "))
        );
    }
}

/// An exact noncollinear triple can collapse to one chord at the
/// requested precision. Never publish a path containing an invalid radius.
#[test]
fn svg_refuses_an_arc_flattened_by_decimal_projection() {
    let (circuit, mut layout, _) = fixture();
    layout.symbol_definitions[0].units[0].graphics = vec![SchematicGraphic::Arc {
        start: point(-1, 0),
        mid: SchematicPoint::new(Real::zero(), "0.0000001".parse().unwrap()),
        end: point(1, 0),
        stroke_width: Real::one(),
    }];
    assert!(layout.validate(&circuit).is_valid());
    assert_eq!(
        layout.to_svg(&circuit, Default::default()),
        Err(hypercircuit::SchematicSvgError::DegenerateProjection(
            "symbol.U1:A.graphics[0]".into()
        ))
    );
    assert!(
        layout
            .to_svg(
                &circuit,
                SchematicSvgOptions {
                    decimal_places: 7,
                    ..Default::default()
                }
            )
            .is_ok()
    );
}

/// Oversized precision must fail before entering the formatter.
#[test]
fn svg_checks_precision_before_formatting() {
    let (circuit, layout, _) = fixture();
    let error = layout
        .to_svg(
            &circuit,
            SchematicSvgOptions {
                decimal_places: usize::MAX,
                ..Default::default()
            },
        )
        .unwrap_err();
    assert!(matches!(
        error,
        hypercircuit::SchematicSvgError::Projection {
            source: hyperreal::Problem::Exhausted,
            ..
        }
    ));
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .is::<hyperreal::Problem>()
    );
}

/// Finite source coordinates can span more than the display frame supports.
#[test]
fn svg_checks_derived_view_box() {
    let (circuit, mut layout, _) = fixture();
    layout.labels[0].position.x = "1e308".parse().unwrap();
    layout.wires[0].waypoints[0].x = "-1e308".parse().unwrap();
    assert_eq!(
        layout.to_svg(&circuit, Default::default()),
        Err(hypercircuit::SchematicSvgError::NonFinite("viewBox".into()))
    );
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Distinguish a refused comparison from a proved nonpositive dimension
/// or a proved pair of coincident points.
#[test]
fn schematic_keeps_strict_refusals_separate_from_invalid_geometry() {
    use hypercircuit::{SchematicPresentation, SchematicPresentationIssue};
    let (circuit, mut layout, _) = fixture();
    let mut presentation = SchematicPresentation::default();
    presentation.canvas.grid_spacing = Some(symbolic::symbolic_zero());
    let issues = presentation.validate(&circuit, Some(&layout));
    assert!(!issues.contains(&SchematicPresentationIssue::InvalidGridSpacing));
    assert!(
        matches!(issues.as_slice(),[SchematicPresentationIssue::UndecidedDimension{field,..}] if field=="canvas.grid_spacing")
    );
    let unit = &mut layout.symbol_definitions[0].units[0];
    unit.body_height = symbolic::symbolic_zero();
    unit.graphics = vec![SchematicGraphic::Line {
        from: point(0, 0),
        to: SchematicPoint::new(symbolic::symbolic_zero(), Real::zero()),
        stroke_width: Real::one(),
    }];
    let issues = layout.validate(&circuit).issues;
    assert!(!issues.iter().any(|issue| matches!(
        issue,
        SchematicValidationIssue::InvalidSymbolGraphic { .. }
            | SchematicValidationIssue::InvalidSymbolUnitBody { .. }
    )));
    assert!(matches!(
        issues.as_slice(),
        [
            SchematicValidationIssue::UndecidedSymbolGeometry { graphic: None, .. },
            SchematicValidationIssue::UndecidedSymbolGeometry {
                graphic: Some(0),
                ..
            }
        ]
    ));
    let unit = &mut layout.symbol_definitions[0].units[0];
    unit.body_height = Real::one();
    if let SchematicGraphic::Line { to, .. } = &mut unit.graphics[0] {
        to.y = Real::one();
    }
    assert!(layout.validate(&circuit).is_valid());
}

/// Reject a positive stroke lost to rounding. Retrying at finer precision
/// must preserve the width and the original drawing.
#[test]
fn svg_refuses_a_zero_width_projection() {
    let (circuit, mut layout, _) = fixture();
    layout.symbol_definitions[0].units[0].graphics = vec![SchematicGraphic::Circle {
        center: point(0, 0),
        radius: Real::one(),
        stroke_width: "0.0000001".parse().unwrap(),
        fill: SchematicGraphicFill::None,
    }];
    assert_eq!(
        layout.to_svg(&circuit, Default::default()),
        Err(hypercircuit::SchematicSvgError::DegenerateProjection(
            "symbol.U1:A.graphics[0].stroke_width".into()
        ))
    );
    assert!(
        layout
            .to_svg(
                &circuit,
                SchematicSvgOptions {
                    decimal_places: 7,
                    ..Default::default()
                }
            )
            .unwrap()
            .svg
            .contains(r#"stroke-width="0.0000001""#)
    );
}
