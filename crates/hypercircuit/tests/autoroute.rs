//! Routing proposals, negotiated search, quality measurements and interchange
//! on exact board fixtures with explicit geometric and resource constraints.

#![cfg(feature = "layout")]

#[path = "support/symbolic.rs"]
mod symbolic;

use std::cmp::Ordering;

use hypercircuit::{
    AdapterKind, BoardContour, BoardId, BoardOutline, BoardSide, Circuit, CircuitId,
    CircuitInstance, CircuitInstanceId, ComponentId, CopperZone, DeviceModel, DeviceModelId,
    DeviceModelKind, DevicePin, DifferentialPair, DifferentialPairId, DifferentialPairNeckdown,
    EscapePolicy, EscapePolicyId, KeepoutId, KeepoutScope, LandPattern, LandPatternId,
    LandPatternPad, LayoutValidationIssue, LengthTuningPattern, LengthTuningPatternId,
    LengthTuningSide, LengthTuningStatus, NegotiatedAdaptiveRoutePolicy,
    NegotiatedAdaptiveRouteStatus, NegotiatedGridMode, NegotiatedGridRefinementRegion,
    NegotiatedPlanarTopology, NegotiatedRouteConflictGeometry, NegotiatedRouteFailure,
    NegotiatedRouteHtmlOptions, NegotiatedRoutePolicy, NegotiatedRouteStatus,
    NegotiatedRouteSvgError, NegotiatedRouteSvgOptions, NegotiatedRouterError, Net, NetClass,
    NetClassId, NetId, PadId, PadPinMap, PadShape, PcbDesignRules, PcbKeepout, PcbLayout,
    PcbPlacement, PcbRoute, PcbRouteSegment, PcbStackup, PhaseTuningGroup, PhaseTuningGroupId,
    PhaseTuningIssue, PhaseTuningObstacle, PhaseTuningStatus, PhaseTuningSynthesisIssue,
    PhaseTuningSynthesisPolicy, PhaseTuningSynthesisStatus, PinBinding, PinElectricalKind, PinRef,
    Plating, Real, RouteConstraintRegion, RouteConstraintRegionId, RouteDirection, RouteId,
    RouteRuleRegion, RouteRuleRegionId, RoutingProblemReport, RoutingQualityIssue,
    RoutingQualityStatus, RoutingSolution, StackupLayer, StackupLayerKind, TransientPolicy,
    TscircuitRoutingError, TscircuitRoutingExportOptions, TscircuitRoutingImportOptions,
    TscircuitRoutingImportReport, TscircuitRoutingOmission, ViaMaskIntent, ViaStyle, ViaStyleId,
    ViaStyleSpan, ZoneId,
};
use hyperlattice::Point2;
use hyperlimit::compare_reals;
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment, TraceLayer};

/// Require a certified ordering for the fixture’s exact quality comparisons.
fn real_order(left: &Real, right: &Real) -> Ordering {
    compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .expect("test comparison must be decided by the centralized predicate policy")
}
use serde_json::json;

/// Place a terminal or route vertex on the integer board grid.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Place two pairs of terminals on crossing diameters of a radius-three
/// circle. The optional back conductor allows a second routing layer.
fn fixture(two_layers: bool) -> (Circuit, PcbLayout) {
    let net_a = NetId::new("A").unwrap();
    let net_b = NetId::new("B").unwrap();
    let model_id = DeviceModelId::new("terminal").unwrap();
    let pin = PinRef::new("1").unwrap();
    let mut circuit = Circuit::new(
        CircuitId::new("negotiated-router").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net_a.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: net_b.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model_id.clone(),
        kind: DeviceModelKind::Resistor,
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind: PinElectricalKind::Passive,
            optional: false,
        }],
        parameters: Vec::new(),
    });
    let instances = [
        ("A0", net_a.clone(), p(2, 5)),
        ("A1", net_a, p(8, 5)),
        ("B0", net_b.clone(), p(5, 2)),
        ("B1", net_b, p(5, 8)),
    ];
    for (name, net, _) in &instances {
        circuit = circuit.with_instance(CircuitInstance {
            id: CircuitInstanceId::new(*name).unwrap(),
            component: ComponentId::new(*name).unwrap(),
            part: None,
            model: model_id.clone(),
            pins: vec![PinBinding {
                pin: pin.clone(),
                net: net.clone(),
            }],
            parameters: Vec::new(),
        });
    }
    let front = TraceLayer(0);
    let footprint = LandPatternId::new("terminal-pad").unwrap();
    let mut layers = vec![StackupLayer {
        name: "F.Cu".into(),
        kind: StackupLayerKind::Conductor(front),
        thickness: Real::one(),
        material: None,
    }];
    if two_layers {
        layers.push(StackupLayer {
            name: "B.Cu".into(),
            kind: StackupLayerKind::Conductor(TraceLayer(1)),
            thickness: Real::one(),
            material: None,
        });
    }
    let layout = PcbLayout {
        id: BoardId::new("negotiated-router").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(10, 0), p(10, 10), p(0, 10)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup { layers },
        land_patterns: vec![LandPattern {
            id: footprint.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: p(0, 0),
                rotation_degrees: Real::zero(),
                copper_layers: vec![front],
                shape: PadShape::Circle {
                    diameter: Real::one(),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: None,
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
        placements: instances
            .iter()
            .map(|(name, _, position)| PcbPlacement {
                instance: CircuitInstanceId::new(*name).unwrap(),
                land_pattern: footprint.clone(),
                position: position.clone(),
                rotation_degrees: Real::zero(),
                side: BoardSide::Front,
            })
            .collect(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// A routing handoff reports the failing board feature and its original path error.
#[test]
fn tscircuit_boundary_failure_retains_the_empty_cutout_cause() {
    let (circuit, mut layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    layout
        .outline
        .cutouts
        .push(hypercircuit::BoardContour::default());
    let error = handoff
        .export_tscircuit_simple_route_json(&layout, TscircuitRoutingExportOptions::default())
        .unwrap_err();
    assert!(matches!(error, TscircuitRoutingError::BoardBoundary(
        hypercircuit::BoardBoundaryGeometryError::Exact {
            ref context, source: hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::EmptyCurvePath, ..
            },
        }
    ) if context == "board cutout 0"));
}

/// Require an explicit width when the board omits it. Audit the four boxed pads and numeric
/// projections, then import a front/back/front path as three traces and two plated vias and
/// validate the appended candidate.
#[test]
fn tscircuit_simple_route_json_round_trips_external_wire_and_via_candidates() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(
        handoff
            .export_tscircuit_simple_route_json(&layout, TscircuitRoutingExportOptions::default()),
        Err(TscircuitRoutingError::MissingMinimumTraceWidth)
    );
    let exported = handoff
        .export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..TscircuitRoutingExportOptions::default()
            },
        )
        .unwrap();
    let mut protocol: serde_json::Value = serde_json::from_str(&exported.json).unwrap();
    assert_eq!(protocol["layerCount"], 2);
    assert_eq!(protocol["minTraceWidth"].as_f64(), Some(1.0));
    assert_eq!(protocol["connections"].as_array().unwrap().len(), 2);
    assert_eq!(protocol["obstacles"].as_array().unwrap().len(), 4);
    assert!(!exported.projections.is_empty());
    assert_eq!(
        exported
            .omissions
            .iter()
            .filter(|omission| matches!(omission, TscircuitRoutingOmission::PadShapeBoxed { .. }))
            .count(),
        4
    );

    protocol["traces"] = json!([
        {
            "type": "pcb_trace",
            "pcb_trace_id": "A",
            "route": [
                {"route_type": "wire", "x": 2, "y": 5, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 5, "y": 5, "width": 1, "layer": "F.Cu"},
                {"route_type": "via", "x": 5, "y": 5, "from_layer": "F.Cu", "to_layer": "B.Cu"},
                {"route_type": "wire", "x": 5, "y": 5, "width": 1, "layer": "B.Cu"},
                {"route_type": "wire", "x": 7, "y": 5, "width": 1, "layer": "B.Cu"},
                {"route_type": "via", "x": 7, "y": 5, "from_layer": "B.Cu", "to_layer": "F.Cu"},
                {"route_type": "wire", "x": 7, "y": 5, "width": 1, "layer": "F.Cu"},
                {"route_type": "wire", "x": 8, "y": 5, "width": 1, "layer": "F.Cu"}
            ]
        }
    ]);
    let imported = TscircuitRoutingImportReport::from_str(
        &handoff.problem,
        &serde_json::to_string(&protocol).unwrap(),
        TscircuitRoutingImportOptions {
            via_land_diameter: Real::one(),
            via_drill_diameter: (Real::one() / Real::from(2)).unwrap(),
            via_plating: Plating::Plated,
        },
    )
    .unwrap();

    assert_eq!(imported.solution.routes.len(), 3);
    assert_eq!(imported.solution.vias.len(), 2);
    assert!(
        imported
            .solution
            .routes
            .iter()
            .all(|route| route.net.as_str() == "A")
    );
    assert!(
        imported
            .solution
            .vias
            .iter()
            .all(|via| via.net.as_str() == "A" && via.plating == Plating::Plated)
    );
    assert!(!imported.numeric_imports.is_empty());
    let routed = imported.solution.append_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
}

/// Supply one straight segment for each fixture net. Net A carries
/// the metric under test and net B supplies an independent length of six.
fn metric_candidate(line: LinePathSegment) -> RoutingSolution {
    let control =
        LinePathSegment::new(p(5, 2), p(5, 8), hyperlimit::PredicatePolicy::STRICT).unwrap();
    RoutingSolution {
        routes: [("A", line), ("B", control)]
            .into_iter()
            .map(|(id, segment)| PcbRoute {
                id: RouteId::new(id).unwrap(),
                net: NetId::new(id).unwrap(),
                layer: TraceLayer(0),
                width: Real::one(),
                segments: vec![segment.into()],
            })
            .collect(),
        vias: Vec::new(),
        omissions: Vec::new(),
    }
}

/// Hide the rational displacement 2⁻¹⁵⁰⁰ in a unit-circle relation.
/// Each coordinate order is certified before squaring shrinks the signal.
fn small_metric_line(irrational_y: bool) -> LinePathSegment {
    let angle = Real::new(hyperreal::Rational::fraction(1, 10_000).unwrap()).to_radians();
    let (s, c) = (angle.clone().sin(), angle.cos());
    let unit = &s * &s + &c * &c;
    let step = Real::from(2).powi_i64(-1500).unwrap();
    let x = unit + step.clone();
    let y = if irrational_y {
        Real::one() + step * Real::pi()
    } else {
        x.clone()
    };
    LinePathSegment::new(
        p(1, 1),
        Point2::new(x, y),
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap()
}

/// Supply a valid two-layer via policy for exact protocol import tests.
fn import_options() -> TscircuitRoutingImportOptions {
    TscircuitRoutingImportOptions {
        via_land_diameter: Real::one(),
        via_drill_diameter: (Real::one() / Real::from(2)).unwrap(),
        via_plating: Plating::Plated,
    }
}

/// A difference below binary64 resolution still defines a nonempty wire.
/// Preserve the spelling of the mantissa, exponent and width.
#[test]
fn tscircuit_retains_source_decimal_and_short_segment() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let source = r#"{"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
        {"route_type":"wire","x":1,"y":-0.0,"width":0.1000,"layer":"F.Cu"},
        {"route_type":"wire","x":1.000000000000000001,"y":0E+1,"width":1.00e-1,"layer":"F.Cu"}
    ]}]}"#;
    let imported =
        TscircuitRoutingImportReport::from_str(&handoff.problem, source, import_options()).unwrap();
    assert_eq!(imported.solution.routes.len(), 1);
    let wire = &imported.solution.routes[0];
    assert_eq!(
        wire.segments[0].end().x.clone() - Real::one(),
        "1e-18".parse::<Real>().unwrap()
    );
    assert_eq!(wire.width, (Real::one() / Real::from(10)).unwrap());
    assert_eq!(
        imported
            .numeric_imports
            .iter()
            .map(|i| i.source.as_str())
            .collect::<Vec<_>>(),
        [
            "1",
            "-0.0",
            "0.1000",
            "1.000000000000000001",
            "0E+1",
            "1.00e-1"
        ]
    );
    let quoted = source.replace("1.00e-1", "\"1.00e-1\"");
    assert!(
        matches!(TscircuitRoutingImportReport::from_str(&handoff.problem, &quoted, import_options()),
        Err(TscircuitRoutingError::InvalidField(path)) if path == "traces[0].route[1].width")
    );
}

/// Each via must start on the previous feature’s exact endpoint and layer,
/// including a previous via with no intervening wire.
#[test]
fn tscircuit_checks_consecutive_via_continuity() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let vias = |x, layer| {
        let source = json!({"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
            {"route_type":"via","x":2,"y":3,"from_layer":"F.Cu","to_layer":"B.Cu"},
            {"route_type":"via","x":x,"y":3,"from_layer":layer,"to_layer":"F.Cu"}
        ]}]});
        TscircuitRoutingImportReport::from_str(
            &handoff.problem,
            &source.to_string(),
            import_options(),
        )
    };
    assert_eq!(vias(2, "B.Cu").unwrap().solution.vias.len(), 2);
    for result in [vias(3, "B.Cu"), vias(2, "F.Cu")] {
        assert!(
            matches!(result, Err(TscircuitRoutingError::InvalidRoute(ref field)) if field.contains("route[1]"))
        );
    }
}

/// Export one positive fallback on the rule-free layout. This isolates
/// scalar conversion from choosing between competing width rules.
fn tscircuit_minimum(
    width: Real,
    decimal_places: usize,
) -> Result<hypercircuit::TscircuitSimpleRouteJsonReport, TscircuitRoutingError> {
    let (circuit, layout) = fixture(true);
    RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(width),
                decimal_places,
            },
        )
}

/// Read the original emitted token. Parsing through a generic JSON number
/// here can repeat the same single-ULP error as the old emitter.
#[test]
fn tscircuit_fixed_token_survives_export_and_exact_import() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    for (input, places, expected) in [
        ("10.000000000000005", 15, "10.000000000000005"),
        ("123.456", 15, "123.456000000000003"),
        ("0.125", 2, "0.12"),
        ("0.375", 2, "0.38"),
        (
            "2.5000000000000002220446049250313080847263336181640625",
            0,
            "2",
        ),
        (
            "2.5000000000000002220446049250313080847263336181640626",
            0,
            "3",
        ),
    ] {
        let report = tscircuit_minimum(input.parse().unwrap(), places).unwrap();
        let raw: std::collections::BTreeMap<&str, &serde_json::value::RawValue> =
            serde_json::from_str(&report.json).unwrap();
        let token = raw["minTraceWidth"].get();
        assert_eq!(token, expected, "{input}");
        let receipt = report
            .projections
            .iter()
            .find(|p| p.field == "minTraceWidth")
            .unwrap();
        assert_eq!(receipt.emitted, token);
        assert_eq!(
            receipt.binary64_bits,
            input.parse::<f64>().unwrap().to_bits()
        );
        assert_eq!(
            receipt.source_display,
            input.parse::<Real>().unwrap().to_string()
        );
        let response = r#"{"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
            {"route_type":"wire","x":2,"y":5,"width":WIDTH,"layer":"F.Cu"},
            {"route_type":"wire","x":8,"y":5,"width":WIDTH,"layer":"F.Cu"}
        ]}]}"#
            .replace("WIDTH", token);
        let imported =
            TscircuitRoutingImportReport::from_str(&handoff.problem, &response, import_options())
                .unwrap();
        assert_eq!(
            imported.solution.routes[0].width,
            expected.parse::<Real>().unwrap()
        );
        let record = imported.numeric_imports.last().unwrap();
        assert_eq!(record.source, token);
        assert_eq!(
            record.value_display,
            imported.solution.routes[0].width.to_string()
        );
    }
}

/// A bounded exact conversion can distinguish overflow from a positive
/// width that rounds to zero. Preserve the native cause on overflow.
#[test]
fn tscircuit_extreme_widths_retain_the_failure() {
    use std::error::Error;
    let error = tscircuit_minimum("1e400".parse().unwrap(), 15).unwrap_err();
    assert_eq!(
        error,
        TscircuitRoutingError::Scalar {
            field: "minTraceWidth".into(),
            source: hyperreal::Problem::OutOfRange,
        }
    );
    assert_eq!(
        error.source().unwrap().downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::OutOfRange)
    );
    assert_eq!(
        tscircuit_minimum("1e-400".parse().unwrap(), 15).unwrap_err(),
        TscircuitRoutingError::CollapsedDimension("minTraceWidth".into())
    );
    assert_eq!(
        tscircuit_minimum(Real::one(), 16).unwrap_err(),
        TscircuitRoutingError::InvalidOptions
    );
}

/// An opaque zero must never become a successful coordinate simply
/// because a cached approximate view maps it to zero.
#[test]
fn tscircuit_unresolved_terminal_does_not_become_zero() {
    let (circuit, mut layout) = fixture(true);
    let value = symbolic::symbolic_zero();
    let _ = value.to_f64_lossy();
    layout.placements[0].position.x = value;
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let result = handoff.export_tscircuit_simple_route_json(
        &layout,
        TscircuitRoutingExportOptions {
            fallback_min_trace_width: Some(Real::one()),
            ..Default::default()
        },
    );
    assert_eq!(
        result.as_ref().err(),
        Some(&TscircuitRoutingError::Scalar {
            field: "connections.A.A0.1.x".into(),
            source: hyperreal::Problem::UnknownZero,
        })
    );
}

/// A warm display approximation cannot discharge a cancelled request.
/// The same handoff must work after the caller releases the stop flag.
#[test]
fn tscircuit_cancelled_projection_is_retryable() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let (circuit, mut layout) = fixture(true);
    let stop = Arc::new(AtomicBool::new(false));
    let mut x = Real::pi();
    x.abort(stop.clone());
    let _ = x.to_f64_lossy();
    layout.placements[0].position.x = x;
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let export = || {
        handoff.export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..Default::default()
            },
        )
    };
    stop.store(true, Ordering::Relaxed);
    assert_eq!(
        export().unwrap_err(),
        TscircuitRoutingError::Scalar {
            field: "connections.A.A0.1.x".into(),
            source: hyperreal::Problem::Cancelled,
        }
    );
    stop.store(false, Ordering::Relaxed);
    let result = export().unwrap();
    let x = result
        .projections
        .iter()
        .find(|p| p.field == "connections.A.A0.1.x")
        .unwrap();
    assert_eq!(x.binary64_bits, std::f64::consts::PI.to_bits());
    assert_eq!(x.emitted, "3.141593");
    assert_eq!(result, export().unwrap());
}

/// A public handoff can be edited after validation. A missing pad layer
/// must not turn a two-terminal net into a one-point connection.
#[test]
fn tscircuit_rejects_a_terminal_without_a_conductor() {
    let (circuit, layout) = fixture(true);
    let mut handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    handoff.problem.terminals[0].layers.clear();
    assert!(matches!(
        handoff.export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..Default::default()
            },
        ),
        Err(TscircuitRoutingError::InvalidGeometry(message)) if message.contains("A0:1")
    ));
}

/// Matching a returned via against an authored one must preserve the
/// candidate index when equality of the two centers remains undecided.
#[test]
fn tscircuit_preserves_candidate_via_failure() {
    use std::error::Error;
    let (circuit, layout) = fixture(true);
    let mut handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let options = import_options();
    handoff.problem.existing_vias.push(hypercircuit::PcbVia {
        id: hypercircuit::ViaId::new("authored").unwrap(),
        net: NetId::new("A").unwrap(),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(1),
        center: Point2::new(symbolic::symbolic_zero(), Real::one()),
        land_diameter: options.via_land_diameter.clone(),
        drill_diameter: options.via_drill_diameter.clone(),
        plating: options.via_plating,
        mask: ViaMaskIntent::tented(),
    });
    let source = r#"{"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
        {"route_type":"via","x":0,"y":1,"from_layer":"F.Cu","to_layer":"B.Cu"}
    ]}]}"#;
    let error =
        TscircuitRoutingImportReport::from_str(&handoff.problem, source, options).unwrap_err();
    assert_eq!(
        error
            .source()
            .and_then(|e| e.downcast_ref::<hypercircuit::RoutingAdapterError>()),
        Some(
            &hypercircuit::RoutingAdapterError::IndeterminateCandidateVia {
                candidate: 0,
                existing: hypercircuit::ViaId::new("authored").unwrap(),
                check: hypercircuit::ViaMatchCheck::Center,
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided,
            }
        ),
        "{error}"
    );
}

/// A decoded key may occur only once on a consumed record. Unknown
/// metadata can contain a number outside binary64 without affecting a wire.
#[test]
fn tscircuit_rejects_conflicting_decoded_keys() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let source = r#"{"meta":1e400,"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
        {"route_type":"wire","x":2,"y":5,"width":1,"layer":"F.Cu"},
        {"route_type":"wire","x":8,"y":5,"width":1,"layer":"F.Cu"}
    ]}]}"#;
    let import =
        |s: &str| TscircuitRoutingImportReport::from_str(&handoff.problem, s, import_options());
    assert_eq!(import(source).unwrap().solution.routes.len(), 1);
    for (key, duplicate) in [
        (r#""traces":"#, r#""tr\u0061ces":[],"traces":"#),
        (
            r#""pcb_trace_id":"#,
            r#""pcb_trace_id":"B","pcb_trace_id":"#,
        ),
        (r#""x":8"#, r#""\u0078":0,"x":8"#),
        (r#""width":1"#, r#""width":0,"width":1"#),
    ] {
        assert!(import(&source.replace(key, duplicate)).is_err(), "{key}");
    }
}

/// Even a positive minimum can disappear at the selected output precision.
#[test]
fn tscircuit_refuses_collapsed_positive_dimensions() {
    let (circuit, layout) = fixture(true);
    let export = |layout: &PcbLayout, width| {
        let handoff = RoutingProblemReport::from_layout(&circuit, layout).unwrap();
        handoff.export_tscircuit_simple_route_json(
            layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(width),
                decimal_places: 2,
            },
        )
    };
    let tiny = (Real::one() / Real::from(1000)).unwrap();
    assert_eq!(
        export(&layout, tiny.clone()).unwrap_err(),
        TscircuitRoutingError::CollapsedDimension("minTraceWidth".into())
    );
    let mut tiny_pad = layout.clone();
    tiny_pad.land_patterns[0].pads[0].shape = PadShape::Circle { diameter: tiny };
    assert!(
        matches!(export(&tiny_pad, Real::one()), Err(TscircuitRoutingError::CollapsedDimension(field)) if field.ends_with(".width"))
    );
    let ok = export(&layout, Real::one()).unwrap();
    let document: serde_json::Value = serde_json::from_str(&ok.json).unwrap();
    let minimum = ok
        .projections
        .iter()
        .find(|p| p.field == "minTraceWidth")
        .unwrap();
    assert_eq!(minimum.emitted, document["minTraceWidth"].to_string());
}

/// A changed layout can lose a footprint after the handoff was constructed.
#[test]
fn tscircuit_missing_pattern_is_an_export_error() {
    let (circuit, mut layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    layout.land_patterns.clear();
    let result = handoff.export_tscircuit_simple_route_json(
        &layout,
        TscircuitRoutingExportOptions {
            fallback_min_trace_width: Some(Real::one()),
            ..Default::default()
        },
    );
    assert!(matches!(
        result,
        Err(TscircuitRoutingError::InvalidGeometry(_))
    ));
}

/// A crossing four-corner walk loses area information when boxed.
#[test]
fn tscircuit_crossed_corners_record_boxing() {
    let (circuit, mut layout) = fixture(false);
    let id = KeepoutId::new("crossed").unwrap();
    layout.keepouts.push(PcbKeepout {
        id: id.clone(),
        scope: KeepoutScope::All,
        boundary: vec![p(1, 1), p(3, 3), p(3, 1), p(1, 3)],
    });
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let result = handoff
        .export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..Default::default()
            },
        )
        .unwrap();
    assert!(
        result
            .omissions
            .contains(&TscircuitRoutingOmission::KeepoutBoxed(id))
    );
}

/// Squaring the two legs can exhaust refinement. The rational witness has
/// an exact 45-degree direction even though both components underflow.
#[test]
fn tscircuit_direction_precedes_numeric_projection() {
    let (circuit, mut layout) = fixture(false);
    layout.routes = metric_candidate(small_metric_line(false)).routes;
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let projection = handoff
        .export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..Default::default()
            },
        )
        .unwrap();
    let direction = projection
        .projections
        .iter()
        .find(|p| p.field == "obstacle.route.A[0].ccwRotationDegrees")
        .unwrap();
    assert_eq!(direction.emitted.parse::<f64>().unwrap(), 45.0);
}

/// Duplicate conductor names and missing intermediate conductors cannot
/// determine the lands of a returned via.
#[test]
fn tscircuit_requires_unambiguous_conductor_spans() {
    let (circuit, layout) = fixture(true);
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let source = r#"{"traces":[{"type":"pcb_trace","pcb_trace_id":"A","route":[
        {"route_type":"via","x":2,"y":3,"from_layer":"F.Cu","to_layer":"B.Cu"}
    ]}]}"#;
    let import =
        |problem| TscircuitRoutingImportReport::from_str(problem, source, import_options());
    let mut sparse = handoff.problem.clone();
    sparse.layer_aliases[1].layer = TraceLayer(2);
    assert!(import(&sparse).is_err());
    let mut duplicate = handoff.clone();
    let mut inner = duplicate.problem.layer_aliases[0].clone();
    inner.layer = TraceLayer(2);
    duplicate.problem.layer_aliases.push(inner);
    assert!(import(&duplicate.problem).is_err());
    assert!(
        duplicate
            .export_tscircuit_simple_route_json(
                &layout,
                TscircuitRoutingExportOptions {
                    fallback_min_trace_width: Some(Real::one()),
                    ..Default::default()
                }
            )
            .is_err()
    );
    assert_eq!(import(&handoff.problem).unwrap().solution.vias.len(), 1);
}

/// Treat a narrow but nonempty board that disappears during projection as a
/// precision failure. Increasing precision restores the two distinct bounds.
#[test]
fn tscircuit_requires_distinct_emitted_bounds() {
    let (circuit, mut layout) = fixture(false);
    layout.placements.clear();
    layout.outline = BoardOutline::rectangle("0.001".parse().unwrap(), Real::one()).unwrap();
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let export = |decimal_places| {
        handoff.export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                decimal_places,
            },
        )
    };
    assert_eq!(
        export(2).unwrap_err(),
        TscircuitRoutingError::CollapsedDimension("bounds.width".into())
    );
    let doc: serde_json::Value = serde_json::from_str(&export(3).unwrap().json).unwrap();
    assert_eq!(doc["bounds"]["maxX"].as_f64(), Some(0.001));
}

/// Keep a strict order refusal separate from a proved zero and from the
/// original exhausted scalar norm on the route lacking rational recovery.
#[test]
fn tscircuit_preserves_measurement_and_order_failures() {
    use std::error::Error;
    let (circuit, mut layout) = fixture(false);
    let export = |layout: &PcbLayout, width| {
        let handoff = RoutingProblemReport::from_layout(&circuit, layout).unwrap();
        handoff.export_tscircuit_simple_route_json(
            layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(width),
                ..Default::default()
            },
        )
    };
    let width = symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        compare_reals(&width, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("fixture requires an unresolved order")
    };
    assert_eq!(
        export(&layout, width).unwrap_err(),
        TscircuitRoutingError::Undecided {
            field: "fallback_min_trace_width".into(),
            needed,
            stage
        }
    );
    assert_eq!(
        export(&layout, Real::zero()).unwrap_err(),
        TscircuitRoutingError::InvalidOptions
    );
    layout.routes = metric_candidate(small_metric_line(true)).routes;
    let error = export(&layout, Real::one()).unwrap_err();
    assert_eq!(
        error,
        TscircuitRoutingError::Scalar {
            field: "obstacle.route.A[0].length".into(),
            source: hyperreal::Problem::Exhausted
        }
    );
    assert_eq!(
        error.source().unwrap().downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::Exhausted)
    );
}

/// Recover both rational legs before reporting the exact diagonal
/// length. A complete status must include the sum and each net’s length.
#[test]
fn route_quality_recovers_a_small_rational_diagonal() {
    let (circuit, layout) = fixture(false);
    let problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let solution = metric_candidate(small_metric_line(false));
    let report = solution.quality_report(&problem);
    let step = Real::from(2).powi_i64(-1500).unwrap();
    let length = step * Real::from(2).sqrt().unwrap();
    assert_eq!(report.status, RoutingQualityStatus::Complete);
    assert_eq!(report.nets[0].routed_length, Some(length.clone()));
    assert_eq!(report.routed_length, Some(length + Real::from(6)));
    assert!(report.issues.is_empty());

    let mut short_tree = problem.clone();
    let line = &solution.routes[0].segments[0];
    let mut ends = [line.start().clone(), line.end().clone()].into_iter();
    for terminal in &mut short_tree.terminals {
        if terminal.net == solution.routes[0].net {
            terminal.center = ends.next().unwrap();
        }
    }
    assert!(ends.next().is_none());
    let measured = solution.quality_report(&short_tree);
    assert_eq!(measured.status, RoutingQualityStatus::Complete);
    assert_eq!(
        measured.nets[0].terminal_mst_length(),
        report.nets[0].routed_length.as_ref()
    );
}

/// A second leg involving π prevents the rational recovery. Preserve
/// the unaffected net and terminal tree but withhold all dependent totals.
#[test]
fn route_quality_cannot_publish_a_missing_length_as_complete() {
    let (circuit, layout) = fixture(false);
    let problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let mut solution = metric_candidate(small_metric_line(true));
    solution.routes[0].segments.insert(
        0,
        LinePathSegment::new(p(0, 1), p(1, 1), hyperlimit::PredicatePolicy::STRICT)
            .unwrap()
            .into(),
    );
    let report = solution.quality_report(&problem);
    assert_eq!(report.status, RoutingQualityStatus::Unmeasurable);
    assert!(report.nets[0].routed_length.is_none());
    assert_eq!(report.nets[1].routed_length, Some(Real::from(6)));
    assert_eq!(report.terminal_mst_length(), Some(&Real::from(12)));
    assert!(report.routed_length.is_none());
    assert!(report.excess_length.is_none());
    assert!(report.stretch.is_none());
    assert_eq!(
        report.issues,
        vec![RoutingQualityIssue::SegmentLength {
            route: RouteId::new("A").unwrap(),
            segment: 1,
            source: hyperreal::Problem::Exhausted
        }]
    );
    solution.routes.pop();
    let partial = solution.quality_report(&problem);
    assert_eq!(partial.status, RoutingQualityStatus::Unmeasurable);
    assert_eq!(partial.issues[0], report.issues[0]);
    assert_eq!(
        partial.issues[1],
        RoutingQualityIssue::MissingRoute(NetId::new("B").unwrap())
    );
}

/// A public candidate can contain a route record with no segments.
/// Its net lacks routed geometry even though it has an identifier.
#[test]
fn route_quality_requires_geometry_for_each_multi_terminal_net() {
    let (circuit, layout) = fixture(false);
    let problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let mut solution = metric_candidate(
        LinePathSegment::new(p(2, 5), p(8, 5), hyperlimit::PredicatePolicy::STRICT).unwrap(),
    );
    solution.routes[0].segments.clear();
    let report = solution.quality_report(&problem);
    assert_eq!(report.status, RoutingQualityStatus::Incomplete);
    assert_eq!(report.nets[0].routes, 1);
    assert_eq!(
        report.issues,
        vec![RoutingQualityIssue::MissingRoute(NetId::new("A").unwrap())]
    );
    assert!(report.routed_length.is_none());
}

/// Four same-net terminals form a square with side √18. Three such sides
/// cost more than four spokes of length three meeting at a shared junction.
#[test]
fn route_quality_can_be_shorter_than_the_terminal_spanning_tree() {
    let (mut circuit, layout) = fixture(false);
    let net = NetId::new("A").unwrap();
    for instance in &mut circuit.instances {
        instance.pins[0].net = net.clone();
    }
    let problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    assert_eq!(problem.terminals.len(), 4);
    let routes = problem
        .terminals
        .iter()
        .map(|t| PcbRoute {
            id: RouteId::new(t.instance.as_str()).unwrap(),
            net: net.clone(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![
                LinePathSegment::new(
                    t.center.clone(),
                    p(5, 5),
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .unwrap()
                .into(),
            ],
        })
        .collect();
    let candidate = RoutingSolution {
        routes,
        vias: Vec::new(),
        omissions: Vec::new(),
    };
    #[cfg(feature = "dispatch-trace")]
    let recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    let quality = candidate.quality_report(&problem);
    #[cfg(feature = "dispatch-trace")]
    {
        drop(recording);
        // A process-wide rational reduction cache changes the total between
        // isolated and grouped runs. Pin the geometric operations themselves.
        let snapshot = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(snapshot.operation_count("real", "sqrt"), 10);
        assert_eq!(snapshot.operation_count("real", "certified_cmp_until"), 8);
        assert_eq!(snapshot.operation_count("real", "div"), 2);
        let trace = snapshot.correlation_summary();
        assert_eq!(trace.sign_or_zero_query_events, 50);
        assert_eq!(trace.approximation_events, 0);
        assert_eq!(trace.unknown_fact_events, 0);
    }
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert_eq!(quality.routed_length, Some(Real::from(12)));
    let tree = Real::from(3) * Real::from(18).sqrt().unwrap();
    assert_eq!(quality.nets.len(), 1);
    assert_eq!(
        quality.nets[0].terminal_mst_length(),
        quality.terminal_mst_length()
    );
    {
        assert!(std::ptr::eq(
            quality.terminal_mst_length().unwrap(),
            quality.terminal_mst_length.as_ref().unwrap()
        ));
        assert!(std::ptr::eq(
            quality.nets[0].terminal_mst_length().unwrap(),
            quality.nets[0].terminal_mst_length.as_ref().unwrap()
        ));
    }
    assert_eq!(
        real_order(quality.terminal_mst_length().unwrap(), &tree),
        Ordering::Equal
    );
    assert_eq!(
        real_order(quality.excess_length.as_ref().unwrap(), &Real::zero()),
        Ordering::Less
    );
    assert_eq!(
        real_order(quality.stretch.as_ref().unwrap(), &Real::one()),
        Ordering::Less
    );
}

/// Compare direct, missing and diagonal candidate segments. A complete
/// measurement does not certify connectivity of the displaced endpoint.
#[test]
fn exact_route_quality_report_measures_stretch_and_typed_incompleteness() {
    let (circuit, layout) = fixture(false);
    let problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let direct = RoutingSolution {
        routes: vec![
            PcbRoute {
                id: RouteId::new("quality-a").unwrap(),
                net: NetId::new("A").unwrap(),
                layer: TraceLayer(0),
                width: Real::one(),
                segments: vec![PcbRouteSegment::Line(
                    LinePathSegment::new(p(2, 5), p(8, 5), hyperlimit::PredicatePolicy::STRICT)
                        .expect("integer line endpoints are strictly orderable"),
                )],
            },
            PcbRoute {
                id: RouteId::new("quality-b").unwrap(),
                net: NetId::new("B").unwrap(),
                layer: TraceLayer(0),
                width: Real::one(),
                segments: vec![PcbRouteSegment::Line(
                    LinePathSegment::new(p(5, 2), p(5, 8), hyperlimit::PredicatePolicy::STRICT)
                        .expect("integer line endpoints are strictly orderable"),
                )],
            },
        ],
        vias: Vec::new(),
        omissions: Vec::new(),
    };
    let quality = direct.quality_report(&problem.problem);
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert_eq!(quality.nets.len(), 2);
    assert_eq!(quality.routed_length, Some(Real::from(12)));
    assert_eq!(quality.terminal_mst_length(), Some(&Real::from(12)));
    assert_eq!(quality.excess_length, Some(Real::zero()));
    assert_eq!(quality.stretch, Some(Real::one()));
    assert_eq!(quality.vias, 0);
    assert!(quality.issues.is_empty());

    let incomplete = RoutingSolution {
        routes: vec![direct.routes[0].clone()],
        vias: Vec::new(),
        omissions: Vec::new(),
    }
    .quality_report(&problem.problem);
    assert_eq!(incomplete.status, RoutingQualityStatus::Incomplete);
    assert_eq!(
        incomplete.issues,
        vec![RoutingQualityIssue::MissingRoute(NetId::new("B").unwrap())]
    );

    let diagonal = RoutingSolution {
        routes: vec![
            direct.routes[0].clone(),
            PcbRoute {
                id: RouteId::new("quality-diagonal").unwrap(),
                net: NetId::new("B").unwrap(),
                layer: TraceLayer(0),
                width: Real::one(),
                segments: vec![PcbRouteSegment::Line(
                    LinePathSegment::new(p(5, 2), p(6, 8), hyperlimit::PredicatePolicy::STRICT)
                        .expect("integer line endpoints are strictly orderable"),
                )],
            },
        ],
        vias: Vec::new(),
        omissions: Vec::new(),
    }
    .quality_report(&problem.problem);
    assert_eq!(diagonal.status, RoutingQualityStatus::Complete);
    assert_eq!(
        diagonal.routed_length,
        Some(Real::from(6) + Real::from(37).sqrt().unwrap())
    );
    assert!(diagonal.issues.is_empty());
}

/// Let the first pass overbook a crossing, then use congestion history to resolve it. Check
/// the work totals, deterministic replay, SVG and HTML diagnostics, and the applied traces
/// and tented vias.
#[test]
fn negotiated_router_rips_up_conflicts_and_emits_hyperpath_geometry() {
    let (circuit, layout) = fixture(true);
    let policy = NegotiatedRoutePolicy {
        maximum_iterations: 24,
        present_congestion_penalty: 0,
        history_increment: 12,
        via_penalty: 4,
        via_land_diameter: Real::one(),
        via_drill_diameter: Real::one(),
        via_mask: ViaMaskIntent::tented(),
        ..NegotiatedRoutePolicy::default()
    };
    let report = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    assert!(report.iterations.len() > 1);
    assert!(report.iterations[0].conflicted_resources > 0);
    assert_eq!(report.iterations.len(), report.iteration_states.len());
    assert_eq!(report.policy, policy);
    assert_eq!(
        report.work.grid_nodes,
        report.grid.x_coordinates * report.grid.y_coordinates * report.grid.conductor_layers
    );
    assert_eq!(report.work.iteration_budget, 24);
    assert_eq!(report.work.iterations_executed, report.iterations.len());
    assert_eq!(
        report.work.expanded_states_total,
        report
            .iterations
            .iter()
            .map(|iteration| iteration.expanded_states)
            .sum::<usize>()
    );
    assert_eq!(
        report.work.peak_expanded_states_per_iteration,
        report
            .iterations
            .iter()
            .map(|iteration| iteration.expanded_states)
            .max()
            .unwrap()
    );
    assert!(!report.work.iteration_budget_exhausted);
    assert_eq!(report.work.expansion_limit_failures, 0);
    assert_eq!(
        report.iteration_states[0].conflicts.len(),
        report.iterations[0].conflicted_resources
    );
    assert!(
        report.iteration_states[0]
            .conflicts
            .iter()
            .all(|conflict| conflict.nets.len() > 1)
    );
    let final_state = report.iteration_states.last().unwrap();
    assert!(final_state.conflicts.is_empty());
    assert!(final_state.failures.is_empty());
    assert_eq!(final_state.nets.len(), 2);
    let first_svg = report
        .iteration_svg(
            &layout,
            NegotiatedRouteSvgOptions {
                iteration: 0,
                ..NegotiatedRouteSvgOptions::default()
            },
        )
        .unwrap();
    assert_eq!(first_svg.iteration, 0);
    assert_eq!(first_svg.status, NegotiatedRouteStatus::Complete);
    assert!(first_svg.rendered_edges > 0);
    assert!(first_svg.rendered_conflicts > 0);
    assert_eq!(
        first_svg.rendered_conflicts,
        report.iteration_states[0].conflicts.len()
    );
    assert_eq!(first_svg.failures, 0);
    assert!(!first_svg.projections.is_empty());
    assert!(first_svg.svg.contains("data-iteration=\"0\""));
    assert!(first_svg.svg.contains("data-net=\"A\""));
    assert!(first_svg.svg.contains("data-conflict="));
    let final_svg = report
        .iteration_svg(
            &layout,
            NegotiatedRouteSvgOptions {
                iteration: final_state.iteration,
                layer: Some(TraceLayer(0)),
                ..NegotiatedRouteSvgOptions::default()
            },
        )
        .unwrap();
    assert!(final_svg.rendered_edges > 0);
    assert_eq!(final_svg.rendered_conflicts, 0);
    assert_eq!(final_svg.failures, 0);
    assert_eq!(
        report.iteration_svg(
            &layout,
            NegotiatedRouteSvgOptions {
                iteration: usize::MAX,
                ..NegotiatedRouteSvgOptions::default()
            }
        ),
        Err(NegotiatedRouteSvgError::UnknownIteration(usize::MAX))
    );
    for decimal_places in [0, usize::from(u16::MAX) + 1, usize::MAX] {
        let expected = NegotiatedRouteSvgError::Pcb(hypercircuit::PcbSvgError::InvalidPrecision(
            decimal_places,
        ));
        assert_eq!(
            report
                .iteration_svg(
                    &layout,
                    NegotiatedRouteSvgOptions {
                        decimal_places,
                        ..Default::default()
                    }
                )
                .unwrap_err(),
            expected
        );
        assert_eq!(
            report
                .replay_html(
                    &layout,
                    NegotiatedRouteHtmlOptions {
                        decimal_places,
                        ..Default::default()
                    }
                )
                .unwrap_err(),
            expected
        );
    }
    let html = report
        .replay_html(
            &layout,
            NegotiatedRouteHtmlOptions {
                title: "A&B <routing> replay".into(),
                ..NegotiatedRouteHtmlOptions::default()
            },
        )
        .unwrap();
    assert_eq!(html.status, NegotiatedRouteStatus::Complete);
    assert_eq!(html.rendered_iterations, report.iteration_states.len());
    assert!(html.rendered_edges >= first_svg.rendered_edges);
    assert!(html.rendered_conflicts >= first_svg.rendered_conflicts);
    assert_eq!(html.failures, 0);
    assert!(html.projections.len() >= first_svg.projections.len());
    assert!(html.html.starts_with("<!doctype html>"));
    assert!(
        html.html
            .contains("<title>A&amp;B &lt;routing&gt; replay</title>")
    );
    assert!(html.html.contains("id=\"pass\""));
    assert!(html.html.contains("data-conflicts=\""));
    assert!(html.html.contains("ArrowRight"));
    // A replay is ordered by the retained states, even when two entries
    // share a pass label. The second state has no visible paths or conflicts.
    let mut repeated = report.clone();
    repeated.iteration_states.truncate(2);
    let second = &mut repeated.iteration_states[1];
    second.iteration = 0;
    second.nets.clear();
    second.conflicts.clear();
    let replay = repeated.replay_html(&layout, Default::default()).unwrap();
    assert_eq!(replay.rendered_iterations, 2);
    assert_eq!(replay.rendered_edges, first_svg.rendered_edges);
    assert_eq!(replay.rendered_conflicts, first_svg.rendered_conflicts);
    assert_eq!(
        repeated.iteration_svg(&layout, Default::default()).unwrap(),
        first_svg
    );
    // A later retained pass must still be checked even when its label
    // repeats. A failed pass cannot leave a partial HTML artifact.
    let mut overflow = repeated.iteration_states[0].conflicts[0].clone();
    overflow.geometry = hypercircuit::NegotiatedRouteConflictGeometry::DiagonalCell {
        lower_left: Point2::new("-1e308".parse().unwrap(), Real::zero()),
        upper_right: Point2::new("1e308".parse().unwrap(), Real::one()),
        layer: TraceLayer(0),
    };
    repeated.iteration_states[1].conflicts.push(overflow);
    assert_eq!(
        repeated
            .replay_html(&layout, Default::default())
            .unwrap_err(),
        NegotiatedRouteSvgError::Pcb(hypercircuit::PcbSvgError::NonFinite(
            "diagonal-cell.width".into()
        ))
    );
    let mut empty = report.clone();
    empty.iteration_states.clear();
    assert_eq!(
        empty.replay_html(&layout, NegotiatedRouteHtmlOptions::default()),
        Err(NegotiatedRouteSvgError::EmptyReport)
    );
    let replay = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(replay.iteration_states, report.iteration_states);
    assert_eq!(replay.work, report.work);
    assert_eq!(
        replay
            .iteration_svg(&layout, NegotiatedRouteSvgOptions::default())
            .unwrap(),
        first_svg
    );
    assert_eq!(
        replay
            .replay_html(
                &layout,
                NegotiatedRouteHtmlOptions {
                    title: "A&B <routing> replay".into(),
                    ..NegotiatedRouteHtmlOptions::default()
                }
            )
            .unwrap(),
        html
    );
    let route = report.route.as_ref().unwrap();
    assert!(!route.traces().is_empty());
    assert!(!route.vias().is_empty());
    let problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let quality = report
        .solution
        .as_ref()
        .unwrap()
        .quality_report(&problem.problem);
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert_eq!(quality.terminal_mst_length(), Some(&Real::from(12)));
    assert!(
        real_order(
            quality.routed_length.as_ref().unwrap(),
            quality.terminal_mst_length().unwrap()
        )
        .is_ge()
    );
    assert_eq!(quality.vias, route.vias().len());
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    assert!(routed.routes.iter().all(|route| {
        route.id.as_str().starts_with("negotiated-")
            && route
                .segments
                .windows(2)
                .all(|pair| pair[0].end() == pair[1].start())
    }));
    assert!(
        routed
            .vias
            .iter()
            .all(|via| via.mask == ViaMaskIntent::tented())
    );
}

/// Place A at half-grid abscissas 3/2 and 17/2. The uniform grid refuses a terminal.
/// Inserting feature coordinates and a one-step halo must recover a seven-unit connection.
#[test]
fn feature_aligned_grid_routes_exact_off_lattice_terminals_and_audits_injection() {
    let (circuit, mut layout) = fixture(true);
    layout.placements[0].position.x = (Real::from(3) / Real::from(2)).unwrap();
    layout.placements[1].position.x = (Real::from(17) / Real::from(2)).unwrap();
    let selected = vec![NetId::new("A").unwrap()];

    let uniform = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: selected.clone(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(uniform.status, NegotiatedRouteStatus::IterationLimit);
    assert!(matches!(
        uniform.failures.as_slice(),
        [NegotiatedRouteFailure::OffGridTerminal { net, .. }] if net.as_str() == "A"
    ));

    let adaptive = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 1,
                },
                nets: selected,
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(
        adaptive.status,
        NegotiatedRouteStatus::Complete,
        "{adaptive:?}"
    );
    assert_eq!(
        adaptive.grid.mode,
        NegotiatedGridMode::FeatureAligned {
            coarse_pitch_multiplier: 4,
            feature_halo_steps: 1,
        }
    );
    assert!(adaptive.grid.injected_x_coordinates > 0);
    assert!(adaptive.grid.injected_y_coordinates > 0);
    let problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let quality = adaptive
        .solution
        .as_ref()
        .unwrap()
        .quality_report(&problem.problem);
    let net = quality
        .nets
        .iter()
        .find(|net| net.net.as_str() == "A")
        .unwrap();
    assert_eq!(net.terminal_mst_length(), Some(&Real::from(7)));
    assert!(matches!(
        real_order(
            net.routed_length.as_ref().unwrap(),
            net.terminal_mst_length().unwrap(),
        ),
        Ordering::Equal | Ordering::Greater
    ));
}

/// Route A on a board with a semicircular cap. Require completion and emitted geometry for
/// the curved boundary fixture.
#[test]
fn negotiated_router_uses_exact_arc_board_clearance() {
    let (circuit, mut layout) = fixture(false);
    layout.outline.exterior = BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(10, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(10, 0), p(10, 10), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        ExplicitCircularArc::new(
            p(5, 10),
            Real::from(5),
            p(10, 10),
            p(0, 10),
            ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        LinePathSegment::new(p(0, 10), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ]);
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    assert!(
        report
            .route
            .as_ref()
            .is_some_and(|route| !route.traces().is_empty())
    );
}

/// Refine only the channel between the two rows. Both traces must fit on 59 active nodes.
/// Compare with the 169-node uniform mesh and reject empty or misplaced refinement regions.
#[test]
fn locally_refined_grid_adds_dense_channel_capacity_without_a_global_fine_mesh() {
    let (circuit, mut layout) = fixture(false);
    layout.outline.exterior = vec![p(0, 0), p(12, 0), p(12, 12), p(0, 12)]
        .try_into()
        .expect("integer polygon coordinates are strictly orderable");
    for (instance, position) in [
        ("A0", p(2, 4)),
        ("A1", p(10, 4)),
        ("B0", p(2, 6)),
        ("B1", p(10, 6)),
    ] {
        layout
            .placements
            .iter_mut()
            .find(|placement| placement.instance.as_str() == instance)
            .unwrap()
            .position = position;
    }

    let uniform = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(uniform.status, NegotiatedRouteStatus::Complete);
    assert_eq!(uniform.grid.active_planar_nodes, 169);
    assert_eq!(uniform.grid.refined_planar_nodes, 0);

    let region = NegotiatedGridRefinementRegion {
        min: p(2, 3),
        max: p(10, 7),
    };
    let policy = NegotiatedRoutePolicy {
        grid_mode: NegotiatedGridMode::LocallyRefined {
            coarse_pitch_multiplier: 4,
            regions: vec![region.clone()],
        },
        via_land_diameter: Real::one(),
        via_drill_diameter: Real::one(),
        ..NegotiatedRoutePolicy::default()
    };
    let report = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(report.grid.mode, policy.grid_mode);
    assert_eq!(report.grid.x_coordinates, 11);
    assert_eq!(report.grid.y_coordinates, 8);
    assert_eq!(report.grid.injected_x_coordinates, 7);
    assert_eq!(report.grid.injected_y_coordinates, 4);
    assert_eq!(report.grid.active_planar_nodes, 59);
    assert_eq!(report.grid.refined_planar_nodes, 43);
    assert_eq!(report.work.grid_nodes, 59);
    assert!(report.work.grid_nodes < uniform.work.grid_nodes);
    assert_eq!(report.solution.as_ref().unwrap().routes.len(), 2);
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    #[cfg(feature = "geometry")]
    routed
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        )
        .unwrap();

    assert_eq!(
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::LocallyRefined {
                    coarse_pitch_multiplier: 4,
                    regions: Vec::new(),
                },
                ..NegotiatedRoutePolicy::default()
            },
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
    assert_eq!(
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::LocallyRefined {
                    coarse_pitch_multiplier: 4,
                    regions: vec![NegotiatedGridRefinementRegion {
                        min: p(1, 1),
                        max: p(3, 3),
                    }],
                },
                ..NegotiatedRoutePolicy::default()
            },
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
}

/// Derive a local strip from a failed coarse pass and replay its 71-node solution. A zero
/// refinement allowance retains the proposal, and zero padding is invalid.
#[test]
fn adaptive_router_synthesizes_exact_capacity_after_a_coarse_channel_failure() {
    let (circuit, mut layout) = fixture(false);
    layout.outline.exterior = vec![p(0, 0), p(12, 0), p(12, 12), p(0, 12)]
        .try_into()
        .expect("integer polygon coordinates are strictly orderable");
    for (instance, position) in [
        ("A0", p(2, 6)),
        ("A1", p(10, 6)),
        ("B0", p(4, 6)),
        ("B1", p(8, 6)),
    ] {
        layout
            .placements
            .iter_mut()
            .find(|placement| placement.instance.as_str() == instance)
            .unwrap()
            .position = position;
    }
    let policy = NegotiatedAdaptiveRoutePolicy {
        route_policy: NegotiatedRoutePolicy {
            maximum_iterations: 2,
            present_congestion_penalty: 0,
            history_increment: 1,
            via_land_diameter: Real::one(),
            via_drill_diameter: Real::one(),
            ..NegotiatedRoutePolicy::default()
        },
        coarse_pitch_multiplier: 6,
        refinement_padding_steps: 2,
        maximum_refinement_rounds: 2,
        maximum_regions: 4,
    };
    let report = layout
        .adaptive_negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(report.status, NegotiatedAdaptiveRouteStatus::Complete);
    assert_eq!(report.policy, policy);
    assert_eq!(report.rounds.len(), 2);
    assert_eq!(
        report.rounds[0].report.status,
        NegotiatedRouteStatus::IterationLimit
    );
    assert_eq!(
        report.rounds[0].report.grid.mode,
        NegotiatedGridMode::FeatureAligned {
            coarse_pitch_multiplier: 6,
            feature_halo_steps: 0,
        }
    );
    let synthesized = NegotiatedGridRefinementRegion {
        min: p(0, 4),
        max: p(12, 8),
    };
    assert_eq!(report.rounds[0].proposed_regions, vec![synthesized.clone()]);
    assert_eq!(report.refinement_regions, vec![synthesized.clone()]);
    assert_eq!(
        report.rounds[1].report.grid.mode,
        NegotiatedGridMode::LocallyRefined {
            coarse_pitch_multiplier: 6,
            regions: vec![synthesized],
        }
    );
    assert_eq!(
        report.final_report().status,
        NegotiatedRouteStatus::Complete
    );
    assert_eq!(report.final_report().grid.active_planar_nodes, 71);
    assert!(report.rounds[1].proposed_regions.is_empty());
    assert_eq!(
        report,
        layout
            .adaptive_negotiated_autoroute(&circuit, policy.clone())
            .unwrap()
    );
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    #[cfg(feature = "geometry")]
    routed
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        )
        .unwrap();

    let limited = layout
        .adaptive_negotiated_autoroute(
            &circuit,
            NegotiatedAdaptiveRoutePolicy {
                maximum_refinement_rounds: 0,
                ..policy.clone()
            },
        )
        .unwrap();
    assert_eq!(
        limited.status,
        NegotiatedAdaptiveRouteStatus::RefinementLimit
    );
    assert_eq!(limited.rounds.len(), 1);
    assert!(limited.refinement_regions.is_empty());
    assert!(!limited.rounds[0].proposed_regions.is_empty());
    assert_eq!(
        layout.adaptive_negotiated_autoroute(
            &circuit,
            NegotiatedAdaptiveRoutePolicy {
                refinement_padding_steps: 0,
                ..policy
            },
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
}

/// Force opposite diagonals across the same sparse cell. Even with distinct endpoints they
/// must contend for one crossing resource.
#[test]
fn sparse_octilinear_crossings_share_one_generalized_diagonal_cell() {
    let (circuit, mut layout) = fixture(false);
    layout.outline.exterior = vec![p(0, 0), p(12, 0), p(12, 12), p(0, 12)]
        .try_into()
        .expect("integer polygon coordinates are strictly orderable");
    for (instance, position) in [
        ("A0", p(4, 4)),
        ("A1", p(8, 8)),
        ("B0", p(4, 8)),
        ("B1", p(8, 4)),
    ] {
        layout
            .placements
            .iter_mut()
            .find(|placement| placement.instance.as_str() == instance)
            .unwrap()
            .position = position;
    }
    layout.rules.route_constraint_regions = vec![
        RouteConstraintRegion {
            id: RouteConstraintRegionId::new("rising-only").unwrap(),
            nets: vec![NetId::new("A").unwrap()],
            boundary: vec![p(0, 0), p(12, 0), p(12, 12), p(0, 12)],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::DiagonalRising],
            allow_vias: false,
        },
        RouteConstraintRegion {
            id: RouteConstraintRegionId::new("falling-only").unwrap(),
            nets: vec![NetId::new("B").unwrap()],
            boundary: vec![p(0, 0), p(12, 0), p(12, 12), p(0, 12)],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::DiagonalFalling],
            allow_vias: false,
        },
    ];
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_pitch: Real::from(2),
                grid_mode: NegotiatedGridMode::LocallyRefined {
                    coarse_pitch_multiplier: 2,
                    regions: vec![NegotiatedGridRefinementRegion {
                        min: p(4, 8),
                        max: p(8, 12),
                    }],
                },
                planar_topology: NegotiatedPlanarTopology::Octilinear,
                maximum_iterations: 1,
                present_congestion_penalty: 0,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::IterationLimit);
    assert_eq!(report.grid.active_planar_nodes, 21);
    assert_eq!(report.grid.refined_planar_nodes, 5);
    assert!(report.iteration_states[0].conflicts.iter().any(|conflict| {
        matches!(
            &conflict.geometry,
            NegotiatedRouteConflictGeometry::DiagonalCell {
                lower_left,
                upper_right,
                layer: TraceLayer(0),
            } if lower_left == &p(4, 4) && upper_right == &p(8, 8)
        )
    }));
}

/// Bound the visibility neighborhood, expose the crossing conflict and then route A alone.
/// The displacement (6, 3) has length √45. Reject a zero neighbor limit.
#[test]
fn bounded_any_angle_visibility_routes_and_accounts_for_exact_crossing_clearance() {
    let (circuit, mut layout) = fixture(false);
    for (instance, position) in [
        ("A0", p(2, 2)),
        ("A1", p(8, 5)),
        ("B0", p(2, 5)),
        ("B1", p(8, 2)),
    ] {
        layout
            .placements
            .iter_mut()
            .find(|placement| placement.instance.as_str() == instance)
            .unwrap()
            .position = position;
    }
    layout.rules.route_constraint_regions = vec![
        RouteConstraintRegion {
            id: RouteConstraintRegionId::new("a-any-angle").unwrap(),
            nets: vec![NetId::new("A").unwrap()],
            boundary: vec![p(0, 0), p(10, 0), p(10, 10), p(0, 10)],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::Arbitrary],
            allow_vias: false,
        },
        RouteConstraintRegion {
            id: RouteConstraintRegionId::new("b-any-angle").unwrap(),
            nets: vec![NetId::new("B").unwrap()],
            boundary: vec![p(0, 0), p(10, 0), p(10, 10), p(0, 10)],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::Arbitrary],
            allow_vias: false,
        },
    ];
    let topology = NegotiatedPlanarTopology::AnyAngle {
        maximum_neighbors_per_node: 128,
    };
    let crossing = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                planar_topology: topology,
                maximum_iterations: 1,
                present_congestion_penalty: 0,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(crossing.status, NegotiatedRouteStatus::IterationLimit);
    assert_eq!(crossing.iteration_states[0].conflicts.len(), 2);
    assert!(
        crossing.iteration_states[0]
            .conflicts
            .iter()
            .all(|conflict| {
                matches!(
                    conflict.geometry,
                    NegotiatedRouteConflictGeometry::Segment { .. }
                ) && conflict.nets == vec![NetId::new("A").unwrap(), NetId::new("B").unwrap()]
            })
    );

    let complete = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                planar_topology: topology,
                nets: vec![NetId::new("A").unwrap()],
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(complete.status, NegotiatedRouteStatus::Complete);
    let solution = complete.solution.as_ref().unwrap();
    assert_eq!(solution.routes.len(), 1);
    assert!(matches!(
        solution.routes[0].segments.as_slice(),
        [PcbRouteSegment::Line(line)]
            if line.start() == &p(2, 2) && line.end() == &p(8, 5)
    ));
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    problem
        .problem
        .terminals
        .retain(|terminal| terminal.net.as_str() == "A");
    let quality = solution.quality_report(&problem.problem);
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert_eq!(quality.routed_length, Some(Real::from(45).sqrt().unwrap()));
    let routed = complete.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    #[cfg(feature = "geometry")]
    routed
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        )
        .unwrap();

    assert_eq!(
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                planar_topology: NegotiatedPlanarTopology::AnyAngle {
                    maximum_neighbors_per_node: 0,
                },
                ..NegotiatedRoutePolicy::default()
            },
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
}

/// Reject insufficient pitch and retain the diagonal conflict in the SVG. Routing only A
/// should take three rising steps with total length 6√2.
#[test]
fn octilinear_router_accounts_for_crossing_diagonal_cells_and_reports_exact_quality() {
    let (circuit, mut layout) = fixture(true);
    for placement in &mut layout.placements {
        placement.position = match placement.instance.as_str() {
            "A0" => p(2, 2),
            "A1" => p(8, 8),
            "B0" => p(2, 8),
            "B1" => p(8, 2),
            _ => unreachable!("fixture has four terminal placements"),
        };
    }
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: RouteConstraintRegionId::new("a-rising-diagonal").unwrap(),
            boundary: vec![p(1, 1), p(9, 1), p(9, 9), p(1, 9)],
            nets: vec![NetId::new("A").unwrap()],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::DiagonalRising],
            allow_vias: false,
        });
    assert_eq!(
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                planar_topology: NegotiatedPlanarTopology::Octilinear,
                ..NegotiatedRoutePolicy::default()
            }
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
    let crossing_policy = NegotiatedRoutePolicy {
        grid_pitch: Real::from(2),
        planar_topology: NegotiatedPlanarTopology::Octilinear,
        maximum_iterations: 1,
        present_congestion_penalty: 0,
        history_increment: 12,
        via_penalty: 4,
        ..NegotiatedRoutePolicy::default()
    };
    let crossing = layout
        .negotiated_autoroute(&circuit, crossing_policy.clone())
        .unwrap();
    assert_eq!(crossing.status, NegotiatedRouteStatus::IterationLimit);
    assert_eq!(crossing.policy, crossing_policy);
    assert!(
        crossing.iteration_states[0]
            .conflicts
            .iter()
            .any(|conflict| {
                matches!(
                    conflict.geometry,
                    NegotiatedRouteConflictGeometry::DiagonalCell { .. }
                )
            })
    );
    let crossing_svg = crossing
        .iteration_svg(
            &layout,
            NegotiatedRouteSvgOptions {
                layer: Some(TraceLayer(0)),
                ..NegotiatedRouteSvgOptions::default()
            },
        )
        .unwrap();
    assert!(crossing_svg.svg.contains("data-conflict=\"diagonal-cell\""));
    let policy = NegotiatedRoutePolicy {
        nets: vec![NetId::new("A").unwrap()],
        maximum_iterations: 8,
        ..crossing_policy
    };
    let report = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    assert_eq!(report.policy, policy);
    assert_eq!(report.route_constraint_evidence.len(), 1);
    assert_eq!(
        report.route_constraint_evidence[0].constrained_planar_edges,
        3
    );
    let solution = report.solution.as_ref().unwrap();
    assert!(solution.routes.iter().any(|route| {
        route.segments.iter().any(|segment| {
            let PcbRouteSegment::Line(line) = segment else {
                return false;
            };
            let dx = line.end().x.clone() - line.start().x.clone();
            let dy = line.end().y.clone() - line.start().y.clone();
            real_order(&(dx.clone() * dx.clone()), &(dy.clone() * dy.clone())) == Ordering::Equal
                && real_order(&dx, &Real::zero()) != Ordering::Equal
        })
    }));
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    problem
        .problem
        .terminals
        .retain(|terminal| terminal.net.as_str() == "A");
    let quality = solution.quality_report(&problem.problem);
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert!(quality.issues.is_empty());
    assert!(quality.terminal_mst_length().is_some());
    assert_eq!(
        quality.routed_length,
        Some(Real::from(6) * Real::from(2).sqrt().unwrap())
    );
    assert!(
        real_order(
            quality.routed_length.as_ref().unwrap(),
            quality.terminal_mst_length().unwrap()
        )
        .is_ge()
    );
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    #[cfg(feature = "geometry")]
    routed
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        )
        .unwrap();
}

/// Exhaust two passes at a single-layer crossing. The conflict must remain visible and no
/// partial solution may be applied.
#[test]
fn insufficient_single_layer_capacity_remains_an_audited_iteration_limit() {
    let (circuit, layout) = fixture(false);
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                maximum_iterations: 2,
                present_congestion_penalty: 0,
                history_increment: 1,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::IterationLimit);
    assert_eq!(report.iterations.len(), 2);
    assert_eq!(report.work.iteration_budget, 2);
    assert_eq!(report.work.iterations_executed, 2);
    assert!(report.work.iteration_budget_exhausted);
    assert!(report.solution.is_none());
}

/// Stop A at sixteen admitted states behind a front-layer barrier. Preserve the single
/// failure in the work report and both renderers without inventing a conflict.
#[test]
fn per_connection_expansion_budget_is_retained_and_audited() {
    let (circuit, mut layout) = fixture(true);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("bounded-search-barrier").unwrap(),
        boundary: vec![p(4, 0), p(6, 0), p(6, 10), p(4, 10)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                maximum_iterations: 1,
                maximum_expansions_per_connection: 16,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::IterationLimit);
    assert!(matches!(
        report.failures.as_slice(),
        [NegotiatedRouteFailure::ExpansionLimit { net, .. }] if net.as_str() == "A"
    ));
    assert_eq!(report.work.expansion_budget_per_connection, 16);
    assert_eq!(report.iterations[0].expanded_states, 16);
    assert_eq!(report.work.expanded_states_total, 16);
    assert_eq!(report.work.peak_expanded_states_per_iteration, 16);
    assert_eq!(report.work.expansion_limit_failures, 1);
    assert!(report.work.iteration_budget_exhausted);
    let svg = report
        .iteration_svg(&layout, NegotiatedRouteSvgOptions::default())
        .unwrap();
    assert_eq!(svg.failures, 1);
    assert_eq!(svg.rendered_conflicts, 0);
    assert!(svg.svg.contains("data-failure-index=\"0\""));
    assert!(svg.svg.contains("ExpansionLimit"));
    let html = report
        .replay_html(&layout, NegotiatedRouteHtmlOptions::default())
        .unwrap();
    assert_eq!(html.rendered_iterations, 1);
    assert_eq!(html.failures, 1);
    assert!(html.html.contains("data-failures=\"1\""));
}

/// Replay the direct and feature-aligned connections. Require identical work and iteration
/// snapshots within their respective 128- and 256-state bounds.
#[test]
fn negotiated_router_fixture_corpus_has_reproducible_work_bounds() {
    let (direct_circuit, direct_layout) = fixture(false);
    let mut cases = vec![(
        "direct-single-layer",
        direct_circuit,
        direct_layout,
        NegotiatedRoutePolicy {
            nets: vec![NetId::new("A").unwrap()],
            ..NegotiatedRoutePolicy::default()
        },
        128_usize,
    )];
    let (adaptive_circuit, mut adaptive_layout) = fixture(false);
    adaptive_layout.placements[0].position.x = (Real::from(3) / Real::from(2)).unwrap();
    adaptive_layout.placements[1].position.x = (Real::from(17) / Real::from(2)).unwrap();
    cases.push((
        "feature-aligned-off-lattice",
        adaptive_circuit,
        adaptive_layout,
        NegotiatedRoutePolicy {
            grid_mode: NegotiatedGridMode::FeatureAligned {
                coarse_pitch_multiplier: 4,
                feature_halo_steps: 1,
            },
            nets: vec![NetId::new("A").unwrap()],
            ..NegotiatedRoutePolicy::default()
        },
        256,
    ));
    for (name, circuit, layout, policy, expansion_bound) in cases {
        let first = layout
            .negotiated_autoroute(&circuit, policy.clone())
            .unwrap();
        let replay = layout.negotiated_autoroute(&circuit, policy).unwrap();
        assert_eq!(first.status, NegotiatedRouteStatus::Complete, "{name}");
        assert!(
            first.work.expanded_states_total <= expansion_bound,
            "{name}: {:?}",
            first.work
        );
        assert_eq!(replay.work, first.work, "{name}");
        assert_eq!(replay.iteration_states, first.iteration_states, "{name}");
    }
}

/// Replay a successful single connection with exactly its observed
/// state count. One fewer state must prevent publication of the path.
fn check_last_expansion(
    circuit: &Circuit,
    layout: &PcbLayout,
    report: &hypercircuit::NegotiatedRouteReport,
) {
    assert_eq!(report.iterations.len(), 1);
    let used = report.work.expanded_states_total;
    let run = |limit| {
        layout
            .negotiated_autoroute(
                circuit,
                NegotiatedRoutePolicy {
                    maximum_iterations: 1,
                    maximum_expansions_per_connection: limit,
                    ..report.policy.clone()
                },
            )
            .unwrap()
    };
    let exact = run(used);
    assert_eq!(exact.status, NegotiatedRouteStatus::Complete);
    assert_eq!(exact.work.expanded_states_total, used);
    assert_eq!(exact.solution, report.solution);
    let short = run(used - 1);
    assert_eq!(short.status, NegotiatedRouteStatus::IterationLimit);
    assert_eq!(short.work.expansion_limit_failures, 1);
    assert_eq!(short.work.expanded_states_total, used - 1);
    assert!(short.solution.is_none());
}

/// Block the front layer across the board. A must use a via and retain a back-layer trace
/// after application.
#[test]
fn layer_scoped_copper_keepout_forces_a_back_layer_escape() {
    let (circuit, mut layout) = fixture(true);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("front-barrier").unwrap(),
        boundary: vec![p(4, 0), p(6, 0), p(6, 10), p(4, 10)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    check_last_expansion(&circuit, &layout, &report);
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.vias.iter().any(|via| via.net.as_str() == "A"));
    assert!(
        routed
            .routes
            .iter()
            .any(|route| route.net.as_str() == "A" && route.layer == TraceLayer(1))
    );
}

/// Raise the width and clearance inside a region. Check the recorded use of the overrides
/// and the transition between unit and double-width traces.
#[test]
fn regional_width_and_clearance_change_search_envelopes_and_split_output() {
    let (circuit, mut layout) = fixture(true);
    layout.placements[0].position = p(3, 6);
    layout.placements[1].position = p(9, 6);
    let region = RouteRuleRegionId::new("connector-neckdown").unwrap();
    layout.rules.route_rule_regions.push(RouteRuleRegion {
        id: region.clone(),
        boundary: vec![p(0, 0), p(5, 0), p(5, 10), p(0, 10)],
        nets: vec![NetId::new("A").unwrap()],
        min_trace_width: Some(Real::from(2)),
        min_clearance: Some(Real::one()),
    });
    assert!(layout.validate(&circuit).is_valid());
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(handoff.problem.route_rule_regions[0].id, region);
    #[cfg(feature = "interchange")]
    {
        let document = hypercircuit::SemanticDocument::new(circuit.clone(), None)
            .unwrap()
            .with_pcb(layout.clone())
            .unwrap();
        assert_eq!(
            hypercircuit::SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap(),
            document
        );
    }

    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                grid_pitch: Real::from(3),
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(report.route_rule_region_evidence.len(), 1);
    let evidence = &report.route_rule_region_evidence[0];
    assert_eq!(evidence.region, region);
    assert!(evidence.constrained_planar_edges > 0);
    assert_eq!(
        evidence.width_override_edges,
        evidence.constrained_planar_edges
    );
    assert_eq!(
        evidence.clearance_override_edges,
        evidence.constrained_planar_edges + evidence.constrained_vias
    );
    let routed = report.apply_to(&layout).unwrap();
    let widths = routed
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "A")
        .map(|route| route.width.clone())
        .collect::<Vec<_>>();
    assert!(widths.contains(&Real::from(2)));
    assert!(widths.contains(&Real::one()));
    assert!(routed.validate(&circuit).is_valid());
}

/// Combine an invalid region with an unknown net. Validation must retain both causes and
/// the router must refuse the problem before search.
#[test]
fn invalid_regional_route_rules_fail_before_routing() {
    let (circuit, mut layout) = fixture(true);
    layout.rules.route_rule_regions.push(RouteRuleRegion {
        id: RouteRuleRegionId::new("invalid").unwrap(),
        boundary: vec![p(0, 0), p(1, 0)],
        nets: vec![NetId::new("absent").unwrap()],
        min_trace_width: Some(Real::zero()),
        min_clearance: None,
    });
    let validation = layout.validate(&circuit);
    assert!(validation.issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::UnknownRouteRuleRegionNet { .. }
    )));
    assert!(
        validation
            .issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidRouteRuleRegion(_)))
    );
    assert!(matches!(
        layout.negotiated_autoroute(&circuit, NegotiatedRoutePolicy::default()),
        Err(NegotiatedRouterError::InvalidProblem(_))
    ));
}

/// Inherit a plated via style through a net class. Its drill, land and mask must override
/// policy defaults at the barrier and agree with the applied layout. Check the enabled
/// fabrication and rule handoffs.
#[test]
fn named_via_style_drives_search_emission_and_use_evidence() {
    let (circuit, mut layout) = fixture(true);
    let net = NetId::new("A").unwrap();
    let style = ViaStyleId::new("laser-via").unwrap();
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("front-barrier").unwrap(),
        boundary: vec![p(4, 0), p(6, 0), p(6, 10), p(4, 10)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    layout.rules.via_styles.push(ViaStyle {
        id: style.clone(),
        land_diameter: Real::one(),
        drill_diameter: (Real::one() / Real::from(2)).unwrap(),
        plating: Plating::Plated,
        mask: ViaMaskIntent::open(Real::zero()),
        allowed_spans: vec![ViaStyleSpan {
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(1),
        }],
    });
    let base_class = NetClassId::new("manufacturing-base").unwrap();
    layout.rules.net_classes.push(NetClass {
        id: base_class.clone(),
        parent: None,
        nets: Vec::new(),
        min_trace_width: Some(Real::one()),
        preferred_trace_width: None,
        min_clearance: None,
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: Some(style.clone()),
        max_length: Some(Real::from(20)),
        max_via_count: Some(4),
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        requires_reference_plane: true,
    });
    layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("styled-a").unwrap(),
        parent: Some(base_class.clone()),
        nets: vec![net.clone()],
        min_trace_width: None,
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
    });
    assert!(layout.validate(&circuit).is_valid());
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(handoff.problem.via_styles[0].id, style);
    let resolved = handoff
        .problem
        .net_classes
        .iter()
        .find(|class| class.id.as_str() == "styled-a")
        .unwrap();
    assert_eq!(
        resolved.lineage,
        vec![base_class, NetClassId::new("styled-a").unwrap()]
    );
    assert_eq!(resolved.preferred_via_style.as_ref(), Some(&style));
    assert_eq!(resolved.min_trace_width, Some(Real::one()));
    assert_eq!(resolved.max_via_count, Some(4));
    assert!(resolved.requires_reference_plane);
    #[cfg(feature = "interchange")]
    {
        let document = hypercircuit::SemanticDocument::new(circuit.clone(), None)
            .unwrap()
            .with_pcb(layout.clone())
            .unwrap();
        let decoded =
            hypercircuit::SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
        assert_eq!(decoded, document);
    }

    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![net.clone()],
                via_land_diameter: Real::from(3),
                via_drill_diameter: Real::from(2),
                via_mask: ViaMaskIntent::tented(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(report.via_style_evidence.len(), 1);
    let evidence = &report.via_style_evidence[0];
    assert_eq!(evidence.net, net);
    assert_eq!(evidence.style.as_ref(), Some(&style));
    assert!(evidence.generated_vias > 0);
    assert_eq!(evidence.land_diameter, Real::one());
    assert_eq!(
        evidence.drill_diameter,
        (Real::one() / Real::from(2)).unwrap()
    );
    assert_eq!(evidence.mask, ViaMaskIntent::open(Real::zero()));
    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.vias.iter().all(|via| {
        via.land_diameter == Real::one()
            && via.drill_diameter == (Real::one() / Real::from(2)).unwrap()
            && via.mask == ViaMaskIntent::open(Real::zero())
    }));
    #[cfg(feature = "geometry")]
    {
        let materialized = routed
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                hypercircuit::MaterializationOptions::default(),
            )
            .unwrap();
        assert!(materialized.drills.iter().all(|drill| {
            drill.plating == Plating::Plated
                && drill.shape
                    == hypercircuit::DrillShape::Round {
                        diameter: (Real::one() / Real::from(2)).unwrap(),
                    }
        }));
        assert!(
            materialized.process_features.iter().any(|feature| {
                feature.kind == hypercircuit::ProcessFeatureKind::ViaMaskOpening
            })
        );
        #[cfg(feature = "drc")]
        {
            let drc = hypercircuit::HyperDrcHandoff::from_materialization(&routed, &materialized);
            let class = drc
                .net_classes
                .iter()
                .find(|class| class.name == "styled-a")
                .unwrap();
            assert_eq!(class.min_width, Some(Real::one()));
            assert_eq!(class.max_via_count, Some(4));
            assert_eq!(class.requires_reference_plane, Some(true));
        }
    }
}

/// Report an invalid same-layer via span and an absent class style separately, preserving
/// the two requested identities.
#[test]
fn invalid_or_unknown_via_styles_fail_structural_validation() {
    let (circuit, mut layout) = fixture(true);
    layout.rules.via_styles.push(ViaStyle {
        id: ViaStyleId::new("invalid-span").unwrap(),
        land_diameter: Real::one(),
        drill_diameter: Real::one(),
        plating: Plating::Plated,
        mask: ViaMaskIntent::tented(),
        allowed_spans: vec![ViaStyleSpan {
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(0),
        }],
    });
    layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("unknown-style").unwrap(),
        parent: None,
        nets: vec![NetId::new("A").unwrap()],
        min_trace_width: None,
        preferred_trace_width: None,
        min_clearance: None,
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: Some(ViaStyleId::new("absent").unwrap()),
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        requires_reference_plane: false,
    });
    let report = layout.validate(&circuit);
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::InvalidViaStyle(style) if style.as_str() == "invalid-span"
    )));
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::UnknownNetClassViaStyle { style, .. }
            if style.as_str() == "absent"
    )));
}

/// Build an empty policy to isolate one inheritance or routing condition.
fn make_class(id: &str, parent: Option<&str>, nets: Vec<NetId>) -> NetClass {
    NetClass {
        id: NetClassId::new(id).unwrap(),
        parent: parent.map(|parent| NetClassId::new(parent).unwrap()),
        nets,
        min_trace_width: None,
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
    }
}

/// Isolate three ambiguous or invalid class assignments. Check the diagnostics for an
/// absent parent, a two-class cycle and two direct owners of net A.
#[test]
fn net_class_inheritance_rejects_missing_parents_cycles_and_ambiguous_nets() {
    let (circuit, mut missing) = fixture(true);
    missing
        .rules
        .net_classes
        .push(make_class("derived", Some("absent"), Vec::new()));
    assert!(missing.validate(&circuit).issues.iter().any(|issue| {
        matches!(
            issue,
            LayoutValidationIssue::UnknownNetClassParent { class, parent }
                if class.as_str() == "derived" && parent.as_str() == "absent"
        )
    }));

    let (_, mut cyclic) = fixture(true);
    cyclic
        .rules
        .net_classes
        .push(make_class("first", Some("second"), Vec::new()));
    cyclic
        .rules
        .net_classes
        .push(make_class("second", Some("first"), Vec::new()));
    assert!(
        cyclic
            .validate(&circuit)
            .issues
            .iter()
            .any(|issue| { matches!(issue, LayoutValidationIssue::NetClassInheritanceCycle(_)) })
    );

    let (_, mut ambiguous) = fixture(true);
    ambiguous.rules.net_classes.extend([
        make_class("first", None, vec![NetId::new("A").unwrap()]),
        make_class("second", None, vec![NetId::new("A").unwrap()]),
    ]);
    assert!(ambiguous.validate(&circuit).issues.iter().any(|issue| {
        matches!(
            issue,
            LayoutValidationIssue::NetInMultipleClasses(net) if net.as_str() == "A"
        )
    }));
}

/// Combine horizontal front-layer escape with a horizontal back-layer channel. Count
/// constrained edges and verify that A changes layers before entering the channel.
#[test]
fn route_regions_and_escape_policies_are_enforced_with_use_evidence() {
    let (circuit, mut layout) = fixture(true);
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: RouteConstraintRegionId::new("back-channel").unwrap(),
            boundary: vec![p(5, 0), p(7, 0), p(7, 10), p(5, 10)],
            nets: vec![NetId::new("A").unwrap()],
            allowed_layers: vec![TraceLayer(1)],
            allowed_directions: vec![RouteDirection::Horizontal],
            allow_vias: false,
        });
    layout.rules.escape_policies.push(EscapePolicy {
        id: EscapePolicyId::new("a0-horizontal-fanout").unwrap(),
        instances: vec![CircuitInstanceId::new("A0").unwrap()],
        nets: vec![NetId::new("A").unwrap()],
        max_distance: Real::one(),
        allowed_layers: vec![TraceLayer(0)],
        allowed_directions: vec![RouteDirection::Horizontal],
        allow_vias: false,
    });
    assert!(layout.validate(&circuit).is_valid());
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(handoff.problem.route_constraint_regions.len(), 1);
    assert_eq!(handoff.problem.escape_policies.len(), 1);

    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(report.route_constraint_evidence.len(), 1);
    assert!(report.route_constraint_evidence[0].constrained_planar_edges > 0);
    assert_eq!(report.route_constraint_evidence[0].constrained_vias, 0);
    assert_eq!(report.escape_policy_evidence.len(), 1);
    assert!(report.escape_policy_evidence[0].constrained_planar_edges > 0);
    assert_eq!(report.escape_policy_evidence[0].constrained_vias, 0);

    let routed = report.apply_to(&layout).unwrap();
    assert!(routed.validate(&circuit).is_valid());
    assert!(
        routed
            .routes
            .iter()
            .any(|route| route.net.as_str() == "A" && route.layer == TraceLayer(1))
    );
    assert!(
        routed
            .vias
            .iter()
            .any(|via| via.net.as_str() == "A" && via.center.x == Real::from(4))
    );
}

/// Extend a six-unit trace to ten with two left-hand cycles. Check the nine emitted
/// segments and require replay to recognize the satisfied target.
#[test]
fn exact_length_tuning_inserts_a_bounded_serpentine_and_replays_idempotently() {
    let (circuit, mut layout) = fixture(true);
    let route_id = RouteId::new("a-authored").unwrap();
    layout.routes.push(PcbRoute {
        id: route_id.clone(),
        net: NetId::new("A").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![PcbRouteSegment::Line(
            LinePathSegment::new(p(2, 5), p(8, 5), hyperlimit::PredicatePolicy::STRICT)
                .expect("integer line endpoints are strictly orderable"),
        )],
    });
    let pattern = LengthTuningPatternId::new("a-serpentine").unwrap();
    layout
        .rules
        .length_tuning_patterns
        .push(LengthTuningPattern {
            id: pattern.clone(),
            net: NetId::new("A").unwrap(),
            route: Some(route_id.clone()),
            region: vec![p(1, 4), p(9, 4), p(9, 8), p(1, 8)],
            target_length: Real::from(10),
            tolerance: Real::zero(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 3,
            side: LengthTuningSide::Left,
        });
    assert!(layout.validate(&circuit).is_valid());

    let report = layout.realize_length_tuning(&pattern);
    assert_eq!(report.status, LengthTuningStatus::Applied);
    assert_eq!(report.original_length, Some(Real::from(6)));
    assert_eq!(report.realized_length, Some(Real::from(10)));
    assert_eq!(report.cycles, 2);
    assert_eq!(report.route, Some(route_id));
    let tuned = report.apply_to(&layout).unwrap();
    assert!(tuned.validate(&circuit).is_valid());
    let tuned_route = tuned
        .routes
        .iter()
        .find(|route| route.id.as_str() == "a-authored")
        .unwrap();
    assert_eq!(tuned_route.segments.len(), 9);
    assert!(
        tuned_route
            .segments
            .iter()
            .any(|segment| segment.start().y == Real::from(6))
    );
    let replay = tuned.realize_length_tuning(&pattern);
    assert_eq!(replay.status, LengthTuningStatus::AlreadySatisfied);
    assert_eq!(replay.realized_length, Some(Real::from(10)));
}

/// Append both six-unit centerlines and request two left-hand cycles
/// per route. The shared group requires length ten and zero skew.
fn install_differential_phase_tuning(layout: &mut PcbLayout) -> PhaseTuningGroupId {
    let positive_route = RouteId::new("a-phase-route").unwrap();
    let negative_route = RouteId::new("b-phase-route").unwrap();
    layout.routes.extend([
        PcbRoute {
            id: positive_route.clone(),
            net: NetId::new("A").unwrap(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![PcbRouteSegment::Line(
                LinePathSegment::new(p(2, 4), p(8, 4), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable"),
            )],
        },
        PcbRoute {
            id: negative_route.clone(),
            net: NetId::new("B").unwrap(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![PcbRouteSegment::Line(
                LinePathSegment::new(p(2, 6), p(8, 6), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable"),
            )],
        },
    ]);
    let positive_pattern = LengthTuningPatternId::new("a-phase-pattern").unwrap();
    let negative_pattern = LengthTuningPatternId::new("b-phase-pattern").unwrap();
    layout.rules.length_tuning_patterns.extend([
        LengthTuningPattern {
            id: positive_pattern.clone(),
            net: NetId::new("A").unwrap(),
            route: Some(positive_route),
            region: vec![p(1, 3), p(9, 3), p(9, 6), p(1, 6)],
            target_length: Real::from(10),
            tolerance: Real::zero(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 2,
            side: LengthTuningSide::Left,
        },
        LengthTuningPattern {
            id: negative_pattern.clone(),
            net: NetId::new("B").unwrap(),
            route: Some(negative_route),
            region: vec![p(1, 5), p(9, 5), p(9, 8), p(1, 8)],
            target_length: Real::from(10),
            tolerance: Real::zero(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 2,
            side: LengthTuningSide::Left,
        },
    ]);
    let group = PhaseTuningGroupId::new("usb-data-phase").unwrap();
    layout.rules.phase_tuning_groups.push(PhaseTuningGroup {
        id: group.clone(),
        patterns: vec![positive_pattern, negative_pattern],
        differential_pair: Some(DifferentialPairId::new("usb-data").unwrap()),
        maximum_skew: Real::zero(),
        minimum_clearance: Real::zero(),
    });
    group
}

/// Keep both patterns through the routing handoff. Apply both changes
/// together, check the two-unit translation and require an idle replay.
#[test]
fn differential_phase_group_tunes_both_routes_atomically_and_replays() {
    let (circuit, mut layout) = differential_fixture();
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(
        handoff.problem.phase_tuning_groups,
        layout.rules.phase_tuning_groups
    );

    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Applied);
    assert_eq!(report.members.len(), 2);
    assert_eq!(report.tuned_routes.len(), 2);
    assert_eq!(report.realized_lengths.len(), 2);
    assert_eq!(report.realized_skew, Some(Real::zero()));
    assert!(
        report
            .realized_lengths
            .iter()
            .all(|(_, length)| length == &Real::from(10))
    );

    let tuned = report.apply_to(&layout).unwrap();
    assert!(tuned.validate(&circuit).is_valid());
    let positive = tuned
        .routes
        .iter()
        .find(|route| route.id.as_str() == "a-phase-route")
        .unwrap();
    let negative = tuned
        .routes
        .iter()
        .find(|route| route.id.as_str() == "b-phase-route")
        .unwrap();
    assert_eq!(positive.segments.len(), negative.segments.len());
    assert!(
        positive
            .segments
            .iter()
            .zip(&negative.segments)
            .all(|(positive, negative)| {
                positive.start().x == negative.start().x
                    && positive.end().x == negative.end().x
                    && negative.start().y.clone() - positive.start().y.clone() == Real::from(2)
                    && negative.end().y.clone() - positive.end().y.clone() == Real::from(2)
            })
    );

    let replay = tuned.realize_phase_tuning(&circuit, &group);
    assert_eq!(replay.status, PhaseTuningStatus::AlreadySatisfied);
    assert!(replay.tuned_routes.is_empty());
    assert_eq!(replay.realized_skew, Some(Real::zero()));
}

/// Synthesize two ten-unit patterns and replay the certified zero-skew realization. Check
/// the satisfied case and refuse duplicate intent identities.
#[test]
fn phase_tuning_synthesis_generates_and_certifies_exact_pair_intent() {
    let (circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    layout.rules.length_tuning_patterns.clear();
    layout.rules.phase_tuning_groups.clear();
    let policy = PhaseTuningSynthesisPolicy {
        target_length: Some(Real::from(10)),
        differential_pair: Some(DifferentialPairId::new("usb-data").unwrap()),
        ..PhaseTuningSynthesisPolicy::new(
            PhaseTuningGroupId::new("synthesized-phase").unwrap(),
            [NetId::new("A").unwrap(), NetId::new("B").unwrap()],
            Real::one(),
            Real::one(),
            2,
        )
    };

    let report = layout.synthesize_phase_tuning(&circuit, policy.clone());
    assert_eq!(report.status, PhaseTuningSynthesisStatus::Certified);
    assert_eq!(report.target_length, Some(Real::from(10)));
    assert_eq!(report.patterns.len(), 2);
    assert!(report.patterns.iter().all(|pattern| {
        pattern.region.len() == 4
            && pattern.route.is_some()
            && pattern.target_length == Real::from(10)
    }));
    assert!(report.group.is_some());
    assert!(report.candidate_assemblies_available >= 4);
    assert!(report.candidate_assemblies_considered > 0);
    assert!(report.issues.is_empty());
    let realization = report.realization.as_ref().unwrap();
    assert_eq!(realization.status, PhaseTuningStatus::Applied);
    assert_eq!(realization.realized_skew, Some(Real::zero()));
    assert_eq!(realization.tuned_routes.len(), 2);

    let intent = report.apply_intent_to(&circuit, &layout).unwrap();
    assert!(intent.validate(&circuit).is_valid());
    let replay = intent.realize_phase_tuning(
        &circuit,
        &PhaseTuningGroupId::new("synthesized-phase").unwrap(),
    );
    assert_eq!(replay, *realization);
    let tuned = report.apply_tuned_to(&layout).unwrap();
    assert!(tuned.validate(&circuit).is_valid());
    assert_eq!(
        layout.synthesize_phase_tuning(&circuit, policy.clone()),
        report
    );
    let satisfied = tuned.synthesize_phase_tuning(&circuit, policy.clone());
    assert_eq!(
        satisfied.status,
        PhaseTuningSynthesisStatus::AlreadySatisfied
    );
    let duplicate = intent.synthesize_phase_tuning(&circuit, policy);
    assert_eq!(duplicate.status, PhaseTuningSynthesisStatus::Rejected);
    assert_eq!(
        duplicate.issues,
        vec![PhaseTuningSynthesisIssue::DuplicateIdentity]
    );
}

/// Obstruct the first candidate and cap certification at one assembly. Retain the limit and
/// candidate counts without publishing patterns, intent or a tuned layout.
#[test]
fn phase_tuning_synthesis_retains_its_candidate_certification_bound() {
    let (mut circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    layout.rules.length_tuning_patterns.clear();
    layout.rules.phase_tuning_groups.clear();
    circuit = circuit.with_net(Net {
        id: NetId::new("C").unwrap(),
        is_ground: false,
    });
    layout.routes.push(PcbRoute {
        id: RouteId::new("synthesis-obstacle").unwrap(),
        net: NetId::new("C").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![PcbRouteSegment::Line(
            LinePathSegment::new(p(3, 5), p(7, 5), hyperlimit::PredicatePolicy::STRICT)
                .expect("integer line endpoints are strictly orderable"),
        )],
    });
    let report = layout.synthesize_phase_tuning(
        &circuit,
        PhaseTuningSynthesisPolicy {
            target_length: Some(Real::from(10)),
            differential_pair: Some(DifferentialPairId::new("usb-data").unwrap()),
            maximum_candidate_assemblies: 1,
            ..PhaseTuningSynthesisPolicy::new(
                PhaseTuningGroupId::new("bounded-phase").unwrap(),
                [NetId::new("A").unwrap(), NetId::new("B").unwrap()],
                Real::one(),
                Real::one(),
                2,
            )
        },
    );
    assert_eq!(report.status, PhaseTuningSynthesisStatus::Rejected);
    assert_eq!(report.candidate_assemblies_considered, 1);
    assert!(report.candidate_assemblies_available > 1);
    assert_eq!(
        report.issues,
        vec![PhaseTuningSynthesisIssue::CandidateLimitReached]
    );
    assert!(report.patterns.is_empty());
    assert!(report.group.is_none());
    assert!(report.realization.is_none());
    assert!(report.apply_intent_to(&circuit, &layout).is_none());
    assert!(report.apply_tuned_to(&layout).is_none());
}

/// Put foreign copper in the tuning path. Identify the conflicting route and withhold the
/// entire pair even when one member could be tuned.
#[test]
fn phase_group_collision_rejects_every_member_without_partial_application() {
    let (mut circuit, mut layout) = differential_fixture();
    circuit = circuit.with_net(Net {
        id: NetId::new("C").unwrap(),
        is_ground: false,
    });
    let group = install_differential_phase_tuning(&mut layout);
    layout.routes.push(PcbRoute {
        id: RouteId::new("fixed-c-obstacle").unwrap(),
        net: NetId::new("C").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![PcbRouteSegment::Line(
            LinePathSegment::new(p(3, 5), p(4, 5), hyperlimit::PredicatePolicy::STRICT)
                .expect("integer line endpoints are strictly orderable"),
        )],
    });
    assert!(layout.validate(&circuit).is_valid());

    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert!(report.tuned_routes.is_empty());
    assert!(report.apply_to(&layout).is_none());
    assert_eq!(
        report.issues,
        vec![PhaseTuningIssue::ClearanceViolation {
            route: RouteId::new("a-phase-route").unwrap(),
            obstacle: PhaseTuningObstacle::Route(RouteId::new("fixed-c-obstacle").unwrap()),
        }]
    );
    assert_eq!(
        layout
            .routes
            .iter()
            .find(|route| route.id.as_str() == "a-phase-route")
            .unwrap()
            .segments
            .len(),
        1
    );
}

/// Place a foreign pad at (3, 5). Preserve its instance and pad identity in the group
/// refusal and leave no applicable layout.
#[test]
fn phase_group_rejects_a_foreign_placed_pad_envelope_atomically() {
    let (mut circuit, mut layout) = differential_fixture();
    let foreign = NetId::new("C").unwrap();
    circuit = circuit
        .with_net(Net {
            id: foreign.clone(),
            is_ground: false,
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("C0").unwrap(),
            component: ComponentId::new("C0").unwrap(),
            part: None,
            model: DeviceModelId::new("terminal").unwrap(),
            pins: vec![PinBinding {
                pin: PinRef::new("1").unwrap(),
                net: foreign,
            }],
            parameters: Vec::new(),
        });
    layout.placements.push(PcbPlacement {
        instance: CircuitInstanceId::new("C0").unwrap(),
        land_pattern: LandPatternId::new("terminal-pad").unwrap(),
        position: p(3, 5),
        rotation_degrees: Real::zero(),
        side: BoardSide::Front,
    });
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());

    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert_eq!(
        report.zone_collision_mode,
        hypercircuit::PhaseTuningZoneCollisionMode::AuthoredBoundary
    );
    assert!(report.realized_zone_evidence.is_empty());
    assert!(report.apply_to(&layout).is_none());
    assert_eq!(
        report.issues,
        vec![PhaseTuningIssue::ClearanceViolation {
            route: RouteId::new("a-phase-route").unwrap(),
            obstacle: PhaseTuningObstacle::Pad {
                instance: CircuitInstanceId::new("C0").unwrap(),
                pad: PadId::new("1").unwrap(),
            },
        }]
    );
}

/// Rotate a long rectangular pad through a quarter turn. The horizontal pad permits tuning
/// and the upright pad must be named in the clearance failure.
#[test]
fn phase_tuning_uses_exact_rotated_non_circular_pad_envelopes() {
    let (mut circuit, mut layout) = differential_fixture();
    let foreign = NetId::new("C").unwrap();
    circuit = circuit
        .with_net(Net {
            id: foreign.clone(),
            is_ground: false,
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("C0").unwrap(),
            component: ComponentId::new("C0").unwrap(),
            part: None,
            model: DeviceModelId::new("terminal").unwrap(),
            pins: vec![PinBinding {
                pin: PinRef::new("1").unwrap(),
                net: foreign,
            }],
            parameters: Vec::new(),
        });
    let mut foreign_pattern = layout.land_patterns[0].clone();
    foreign_pattern.id = LandPatternId::new("wide-terminal").unwrap();
    foreign_pattern.pads[0].shape = PadShape::Rectangle {
        width: Real::from(6),
        height: Real::one(),
    };
    layout.land_patterns.push(foreign_pattern);
    layout.placements.push(PcbPlacement {
        instance: CircuitInstanceId::new("C0").unwrap(),
        land_pattern: LandPatternId::new("wide-terminal").unwrap(),
        position: p(5, 1),
        rotation_degrees: Real::zero(),
        side: BoardSide::Front,
    });
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());

    let clear = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(clear.status, PhaseTuningStatus::Applied, "{clear:?}");

    layout
        .land_patterns
        .iter_mut()
        .find(|pattern| pattern.id.as_str() == "wide-terminal")
        .unwrap()
        .pads[0]
        .rotation_degrees = Real::from(90);
    let blocked = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(blocked.status, PhaseTuningStatus::Rejected);
    assert!(blocked.issues.iter().any(|issue| matches!(
        issue,
        PhaseTuningIssue::ClearanceViolation {
            obstacle: PhaseTuningObstacle::Pad { instance, .. },
            ..
        } if instance.as_str() == "C0"
    )));
}

/// Reject a foreign zone by its boundary. With realized fill enabled, check both clearances
/// after repouring and retain collision evidence for the stricter case.
#[test]
fn phase_group_rejects_a_foreign_copper_zone_atomically() {
    let (mut circuit, mut layout) = differential_fixture();
    let foreign = NetId::new("C").unwrap();
    circuit = circuit.with_net(Net {
        id: foreign.clone(),
        is_ground: false,
    });
    layout.zones.push(CopperZone::solid(
        ZoneId::new("foreign-zone").unwrap(),
        foreign,
        TraceLayer(0),
        vec![p(3, 5), p(4, 5), p(4, 6), p(3, 6)],
    ));
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());

    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert!(report.apply_to(&layout).is_none());
    assert_eq!(
        report.issues,
        vec![PhaseTuningIssue::ClearanceViolation {
            route: RouteId::new("a-phase-route").unwrap(),
            obstacle: PhaseTuningObstacle::Zone(ZoneId::new("foreign-zone").unwrap()),
        }]
    );

    #[cfg(feature = "geometry")]
    {
        let repoured = layout.realize_phase_tuning_with_realized_zones(
            &circuit,
            &group,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        );
        assert_eq!(repoured.status, PhaseTuningStatus::Applied, "{repoured:#?}");
        assert_eq!(
            repoured.zone_collision_mode,
            hypercircuit::PhaseTuningZoneCollisionMode::RealizedFill
        );
        assert_eq!(repoured.realized_zone_evidence.len(), 2);
        assert!(repoured.realized_zone_evidence.iter().all(|evidence| {
            evidence.zone.as_str() == "foreign-zone"
                && evidence.required_clearance == Real::zero()
                && evidence.status == hypercircuit::PhaseTuningRealizedZoneStatus::Clear
        }));
        let tuned = repoured.apply_to(&layout).unwrap();
        assert!(tuned.validate(&circuit).is_valid());
        tuned
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                hypercircuit::MaterializationOptions::default(),
            )
            .unwrap();

        let mut stricter = layout.clone();
        let stricter_group = stricter
            .rules
            .phase_tuning_groups
            .iter_mut()
            .find(|candidate| candidate.id == group)
            .unwrap();
        stricter_group.minimum_clearance = Real::one();
        stricter_group.differential_pair = None;
        stricter
            .routes
            .iter_mut()
            .find(|route| route.id.as_str() == "b-phase-route")
            .unwrap()
            .layer = TraceLayer(1);
        for placement in stricter
            .placements
            .iter_mut()
            .filter(|placement| placement.instance.as_str().starts_with('B'))
        {
            placement.position.y = Real::from(9);
        }
        let blocked = stricter.realize_phase_tuning_with_realized_zones(
            &circuit,
            &group,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        );
        assert_eq!(blocked.status, PhaseTuningStatus::Rejected);
        assert!(blocked.apply_to(&stricter).is_none());
        assert_eq!(
            blocked.issues,
            vec![PhaseTuningIssue::ClearanceViolation {
                route: RouteId::new("a-phase-route").unwrap(),
                obstacle: PhaseTuningObstacle::Zone(ZoneId::new("foreign-zone").unwrap()),
            }]
        );
        assert_eq!(
            blocked.realized_zone_evidence.last().unwrap().status,
            hypercircuit::PhaseTuningRealizedZoneStatus::Collision
        );
    }
}

/// Place a front-layer copper keepout across one tuning path. Identify the keepout and
/// refuse the group as a whole.
#[test]
fn phase_group_rejects_a_copper_keepout_atomically() {
    let (circuit, mut layout) = differential_fixture();
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("phase-keepout").unwrap(),
        boundary: vec![p(3, 5), p(4, 5), p(4, 6), p(3, 6)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());

    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert!(report.apply_to(&layout).is_none());
    assert_eq!(
        report.issues,
        vec![PhaseTuningIssue::ClearanceViolation {
            route: RouteId::new("a-phase-route").unwrap(),
            obstacle: PhaseTuningObstacle::Keepout(KeepoutId::new("phase-keepout").unwrap()),
        }]
    );
}

/// Accumulate invalid references and malformed bounds across route regions, escape
/// policies, length patterns and phase groups in a single validation pass.
#[test]
fn advanced_routing_intent_rejects_unknown_targets_and_invalid_bounds() {
    let (circuit, mut layout) = fixture(true);
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: RouteConstraintRegionId::new("invalid-region").unwrap(),
            boundary: vec![p(1, 1), p(2, 1)],
            nets: vec![NetId::new("absent").unwrap()],
            allowed_layers: Vec::new(),
            allowed_directions: Vec::new(),
            allow_vias: false,
        });
    layout.rules.escape_policies.push(EscapePolicy {
        id: EscapePolicyId::new("invalid-escape").unwrap(),
        instances: vec![CircuitInstanceId::new("absent").unwrap()],
        nets: vec![NetId::new("A").unwrap()],
        max_distance: Real::zero(),
        allowed_layers: vec![TraceLayer(0)],
        allowed_directions: vec![RouteDirection::Horizontal],
        allow_vias: false,
    });
    layout
        .rules
        .length_tuning_patterns
        .push(LengthTuningPattern {
            id: LengthTuningPatternId::new("invalid-tune").unwrap(),
            net: NetId::new("A").unwrap(),
            route: Some(RouteId::new("absent").unwrap()),
            region: vec![p(0, 0), p(1, 0), p(1, 1), p(0, 1)],
            target_length: Real::zero(),
            tolerance: -Real::one(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 0,
            side: LengthTuningSide::Left,
        });
    layout.rules.phase_tuning_groups.push(PhaseTuningGroup {
        id: PhaseTuningGroupId::new("invalid-phase").unwrap(),
        patterns: vec![
            LengthTuningPatternId::new("invalid-tune").unwrap(),
            LengthTuningPatternId::new("invalid-tune").unwrap(),
        ],
        differential_pair: Some(DifferentialPairId::new("absent-pair").unwrap()),
        maximum_skew: -Real::one(),
        minimum_clearance: Real::zero(),
    });

    let issues = layout.validate(&circuit).issues;
    assert!(issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::UnknownRouteConstraintRegionNet { .. }
    )));
    assert!(issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::InvalidRouteConstraintRegion(_)
    )));
    assert!(issues.iter().any(|issue| matches!(
        issue,
        LayoutValidationIssue::UnknownEscapePolicyInstance { .. }
    )));
    assert!(
        issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidEscapePolicy(_)))
    );
    assert!(
        issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidLengthTuningTarget(_)))
    );
    assert!(
        issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidLengthTuningPattern(_)))
    );
    assert!(
        issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidPhaseTuningTarget(_)))
    );
    assert!(
        issues
            .iter()
            .any(|issue| matches!(issue, LayoutValidationIssue::InvalidPhaseTuningGroup(_)))
    );
}

#[cfg(feature = "interchange")]
/// Round-trip a constrained region, a 3/2 escape distance and a right-hand tuning pattern
/// with 1/3 tolerance through semantic JSON.
#[test]
fn advanced_routing_intent_round_trips_exactly() {
    let (circuit, mut layout) = fixture(true);
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: RouteConstraintRegionId::new("region").unwrap(),
            boundary: vec![p(3, 3), p(7, 3), p(7, 7), p(3, 7)],
            nets: vec![NetId::new("A").unwrap()],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::Horizontal],
            allow_vias: false,
        });
    layout.rules.escape_policies.push(EscapePolicy {
        id: EscapePolicyId::new("escape").unwrap(),
        instances: vec![CircuitInstanceId::new("A0").unwrap()],
        nets: vec![NetId::new("A").unwrap()],
        max_distance: (Real::from(3) / Real::from(2)).unwrap(),
        allowed_layers: vec![TraceLayer(0)],
        allowed_directions: vec![RouteDirection::Horizontal],
        allow_vias: false,
    });
    layout
        .rules
        .length_tuning_patterns
        .push(LengthTuningPattern {
            id: LengthTuningPatternId::new("tune").unwrap(),
            net: NetId::new("A").unwrap(),
            route: None,
            region: vec![p(1, 4), p(9, 4), p(9, 8), p(1, 8)],
            target_length: Real::from(10),
            tolerance: (Real::one() / Real::from(3)).unwrap(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 4,
            side: LengthTuningSide::Right,
        });
    let document = hypercircuit::SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(layout)
        .unwrap();
    let json = document.to_json_pretty().unwrap();
    let decoded = hypercircuit::SemanticDocument::from_json(&json).unwrap();
    assert_eq!(decoded, document);
}

#[cfg(feature = "interchange")]
/// Round-trip both authored paths, tuning patterns and their differential group through one
/// semantic document and compare the decoded model.
#[test]
fn phase_tuning_group_round_trips_exactly() {
    let (circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    let document = hypercircuit::SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(layout)
        .unwrap();
    let json = document.to_json_pretty().unwrap();
    let decoded = hypercircuit::SemanticDocument::from_json(&json).unwrap();
    assert_eq!(decoded, document);
}

/// Route only A across a fixed B trace. Applying the solution must retain B’s identity and
/// give A a via and a back-layer escape.
#[test]
fn nonselected_copper_is_preserved_and_treated_as_a_fixed_obstacle() {
    let (circuit, mut layout) = fixture(true);
    layout.routes.push(PcbRoute {
        id: RouteId::new("fixed-b-barrier").unwrap(),
        net: NetId::new("B").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![PcbRouteSegment::Line(
            LinePathSegment::new(p(5, 1), p(5, 9), hyperlimit::PredicatePolicy::STRICT)
                .expect("integer line endpoints are strictly orderable"),
        )],
    });
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    let routed = report.apply_to(&layout).unwrap();
    assert!(
        routed
            .routes
            .iter()
            .any(|route| route.id.as_str() == "fixed-b-barrier")
    );
    assert!(routed.vias.iter().any(|via| via.net.as_str() == "A"));
    assert!(
        routed
            .routes
            .iter()
            .any(|route| route.net.as_str() == "A" && route.layer == TraceLayer(1))
    );
}

/// Test four six-by-one pad outlines. Each permits a straight six-unit route until a
/// quarter turn blocks the single-layer channel.
#[test]
fn exact_non_circular_pad_envelopes_open_real_channels_and_honor_pad_rotation() {
    let (circuit, mut layout) = fixture(false);
    let half = (Real::one() / Real::from(2)).unwrap();
    let shapes = vec![
        PadShape::Rectangle {
            width: Real::from(6),
            height: Real::one(),
        },
        PadShape::RoundedRectangle {
            width: Real::from(6),
            height: Real::one(),
            corner_radius: half.clone(),
        },
        PadShape::Obround {
            width: Real::from(6),
            height: Real::one(),
        },
        PadShape::Polygon {
            vertices: vec![
                Point2::new(Real::from(-3), -half.clone()),
                Point2::new(Real::from(3), -half.clone()),
                Point2::new(Real::from(3), half.clone()),
                Point2::new(Real::from(-3), half),
            ],
        },
    ];
    let policy = NegotiatedRoutePolicy {
        nets: vec![NetId::new("A").unwrap()],
        ..NegotiatedRoutePolicy::default()
    };
    for shape in shapes {
        layout.land_patterns[0].pads[0].shape = shape.clone();
        layout.land_patterns[0].pads[0].rotation_degrees = Real::zero();
        let report = layout
            .negotiated_autoroute(&circuit, policy.clone())
            .unwrap();
        assert_eq!(
            report.status,
            NegotiatedRouteStatus::Complete,
            "{shape:?}: {report:?}"
        );
        let problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
        let quality = report
            .solution
            .as_ref()
            .unwrap()
            .quality_report(&problem.problem);
        let net = quality
            .nets
            .iter()
            .find(|net| net.net.as_str() == "A")
            .unwrap();
        assert_eq!(net.routed_length, Some(Real::from(6)), "{shape:?}");
        assert_eq!(net.excess_length, Some(Real::zero()), "{shape:?}");

        layout.land_patterns[0].pads[0].rotation_degrees = Real::from(90);
        let blocked = layout
            .negotiated_autoroute(&circuit, policy.clone())
            .unwrap();
        assert_eq!(
            blocked.status,
            NegotiatedRouteStatus::IterationLimit,
            "{shape:?}: {blocked:?}"
        );
        assert!(blocked.failures.iter().any(
            |failure| matches!(failure, NegotiatedRouteFailure::NoPath { net, .. } if net.as_str() == "A")
        ));
    }
}

/// Add an unmapped pad beside a terminal. The terminal tree remains six units long while
/// the physical detour must make the routed trace longer.
#[test]
fn electrically_unmapped_placed_pads_remain_physical_routing_obstacles() {
    let (circuit, mut layout) = fixture(false);
    let mut unconnected = layout.land_patterns[0].pads[0].clone();
    unconnected.id = PadId::new("NC").unwrap();
    unconnected.center = p(1, 0);
    layout.land_patterns[0].pads.push(unconnected);
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    let problem = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let quality = report
        .solution
        .as_ref()
        .unwrap()
        .quality_report(&problem.problem);
    let net = quality
        .nets
        .iter()
        .find(|net| net.net.as_str() == "A")
        .unwrap();
    assert_eq!(net.terminal_mst_length(), Some(&Real::from(6)));
    assert_eq!(
        real_order(
            net.routed_length.as_ref().unwrap(),
            net.terminal_mst_length().unwrap(),
        ),
        Ordering::Greater,
        "{net:?}",
    );
}

/// Give B a unit clearance requirement. Reject the default grid pitch when it cannot
/// accommodate the pairwise separation.
#[test]
fn grid_pitch_must_cover_the_stricter_pairwise_net_clearance() {
    let (circuit, mut layout) = fixture(true);
    layout.rules.net_classes.push(NetClass {
        id: NetClassId::new("wide-clearance").unwrap(),
        parent: None,
        nets: vec![NetId::new("B").unwrap()],
        min_trace_width: Some(Real::one()),
        preferred_trace_width: None,
        min_clearance: Some(Real::one()),
        preferred_via_land_diameter: None,
        preferred_via_drill_diameter: None,
        preferred_via_style: None,
        max_length: None,
        max_via_count: None,
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        requires_reference_plane: false,
    });
    let result = layout.negotiated_autoroute(
        &circuit,
        NegotiatedRoutePolicy {
            via_land_diameter: Real::one(),
            via_drill_diameter: Real::one(),
            ..NegotiatedRoutePolicy::default()
        },
    );
    assert_eq!(result, Err(NegotiatedRouterError::InvalidPolicy));
}

/// Align the two terminal pairs on parallel rows two units apart.
/// The pair rule requests a unit gap and permits one unit of skew.
fn differential_fixture() -> (Circuit, PcbLayout) {
    let (circuit, mut layout) = fixture(true);
    for (placement, position) in
        layout
            .placements
            .iter_mut()
            .zip([p(2, 4), p(8, 4), p(2, 6), p(8, 6)])
    {
        placement.position = position;
    }
    layout.rules.differential_pairs.push(DifferentialPair {
        id: DifferentialPairId::new("usb-data").unwrap(),
        positive: NetId::new("A").unwrap(),
        negative: NetId::new("B").unwrap(),
        spacing: Real::one(),
        max_skew: Some(Real::one()),
        target_impedance_ohms: None,
        impedance_tolerance_ohms: None,
        neckdown: None,
    });
    (circuit, layout)
}

/// Block the front layer for both rows so the joint search must
/// consider a change of layer before it can reach the far terminals.
fn blocked_pair_fixture() -> (Circuit, PcbLayout) {
    let (circuit, mut layout) = differential_fixture();
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("front-pair-barrier").unwrap(),
        boundary: vec![p(4, 0), p(6, 0), p(6, 10), p(4, 10)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    (circuit, layout)
}

/// A joint search has one expansion allowance for both translated traces.
/// A front-layer barrier consumes it before the pair can cross. Count only
/// admitted states and leave both members unapplied.
#[test]
fn differential_pair_expansion_budget_counts_only_admitted_states() {
    let (circuit, layout) = blocked_pair_fixture();
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                maximum_iterations: 1,
                maximum_expansions_per_connection: 16,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::IterationLimit);
    assert!(report.solution.is_none());
    assert_eq!(
        report.failures,
        [NegotiatedRouteFailure::DifferentialPairExpansionLimit(
            DifferentialPairId::new("usb-data").unwrap(),
        )]
    );
    assert_eq!(report.iterations[0].failed_nets, 2);
    assert_eq!(report.work.expansion_limit_failures, 1);
    assert_eq!(report.iterations[0].expanded_states, 16);
    assert_eq!(report.work.expanded_states_total, 16);
    assert_eq!(report.work.peak_expanded_states_per_iteration, 16);
}

/// Cross a front-layer barrier as one differential pair. Match each trace endpoint and via
/// span under the two-unit translation and follow the pair into enabled materialization and
/// rule checks.
#[test]
fn differential_pair_routes_atomically_with_translated_traces_and_vias() {
    let (circuit, layout) = blocked_pair_fixture();
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(
        report.routed_differential_pairs,
        vec![DifferentialPairId::new("usb-data").unwrap()]
    );
    assert_eq!(report.differential_pair_evidence.len(), 1);
    let evidence = &report.differential_pair_evidence[0];
    assert_eq!(evidence.center_spacing, Real::from(2));
    assert_eq!(evidence.skew, Real::zero());
    assert!(evidence.paired_vias > 0);
    check_last_expansion(&circuit, &layout, &report);
    let routed = report.apply_to(&layout).unwrap();
    let positive_routes = routed
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "A")
        .collect::<Vec<_>>();
    let negative_routes = routed
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "B")
        .collect::<Vec<_>>();
    assert_eq!(positive_routes.len(), negative_routes.len());
    assert!(!positive_routes.is_empty());
    for (positive, negative) in positive_routes.iter().zip(&negative_routes) {
        assert_eq!(positive.layer, negative.layer);
        assert_eq!(positive.segments.len(), 1);
        assert_eq!(negative.segments.len(), 1);
        let positive = &positive.segments[0];
        let negative = &negative.segments[0];
        assert_eq!(positive.start().x, negative.start().x);
        assert_eq!(
            negative.start().y.clone() - positive.start().y.clone(),
            Real::from(2)
        );
        assert_eq!(positive.end().x, negative.end().x);
        assert_eq!(
            negative.end().y.clone() - positive.end().y.clone(),
            Real::from(2)
        );
    }
    let positive_vias = routed
        .vias
        .iter()
        .filter(|via| via.net.as_str() == "A")
        .collect::<Vec<_>>();
    let negative_vias = routed
        .vias
        .iter()
        .filter(|via| via.net.as_str() == "B")
        .collect::<Vec<_>>();
    assert_eq!(positive_vias.len(), negative_vias.len());
    assert!(!positive_vias.is_empty());
    for (positive, negative) in positive_vias.iter().zip(&negative_vias) {
        assert_eq!(positive.start_layer, negative.start_layer);
        assert_eq!(positive.end_layer, negative.end_layer);
        assert_eq!(positive.center.x, negative.center.x);
        assert_eq!(
            negative.center.y.clone() - positive.center.y.clone(),
            Real::from(2)
        );
    }

    #[cfg(feature = "geometry")]
    {
        let materialized = routed
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                hypercircuit::MaterializationOptions::default(),
            )
            .unwrap();
        for net in ["A", "B"] {
            assert!(materialized.copper_features.iter().any(|feature| {
                feature.kind == hypercircuit::CopperFeatureKind::Route
                    && feature
                        .net
                        .as_ref()
                        .is_some_and(|value| value.as_str() == net)
            }));
            assert!(materialized.copper_features.iter().any(|feature| {
                feature.kind == hypercircuit::CopperFeatureKind::Via
                    && feature
                        .net
                        .as_ref()
                        .is_some_and(|value| value.as_str() == net)
            }));
        }

        #[cfg(feature = "drc")]
        {
            let handoff =
                hypercircuit::HyperDrcHandoff::from_materialization(&routed, &materialized);
            assert!(handoff.net_classes.iter().any(|class| {
                class.differential_pair.as_deref() == Some("usb-data")
                    && class.differential_role
                        == Some(hyperdrc::constraint_policy::DifferentialRole::Positive)
            }));
            assert!(handoff.net_classes.iter().any(|class| {
                class.differential_pair.as_deref() == Some("usb-data")
                    && class.differential_role
                        == Some(hyperdrc::constraint_policy::DifferentialRole::Negative)
            }));
        }
    }
}

/// Fit half-width escapes past a tight obstacle, widening the center spacing to four
/// without skew. Reject incompatible widths and insufficient transition length.
#[test]
fn differential_pair_neckdown_fans_out_tight_terminals_before_joint_routing() {
    let (circuit, mut layout) = differential_fixture();
    let pair = &mut layout.rules.differential_pairs[0];
    pair.spacing = Real::from(3);
    pair.neckdown = Some(DifferentialPairNeckdown {
        trace_width: (Real::one() / Real::from(2)).unwrap(),
        spacing: (Real::from(3) / Real::from(2)).unwrap(),
        maximum_transition_length: Real::one(),
    });
    let exact_point = |x_numerator, x_denominator, y_numerator, y_denominator| {
        Point2::new(
            (Real::from(x_numerator) / Real::from(x_denominator)).unwrap(),
            (Real::from(y_numerator) / Real::from(y_denominator)).unwrap(),
        )
    };
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("neckdown-width-channel").unwrap(),
        boundary: vec![
            exact_point(23, 10, 71, 20),
            exact_point(24, 10, 71, 20),
            exact_point(24, 10, 15, 4),
            exact_point(23, 10, 15, 4),
        ],
        scope: KeepoutScope::Copper(vec![TraceLayer(0), TraceLayer(1)]),
    });
    let mut too_wide = layout.clone();
    let too_wide_neckdown = too_wide.rules.differential_pairs[0]
        .neckdown
        .as_mut()
        .unwrap();
    too_wide_neckdown.trace_width = Real::one();
    too_wide_neckdown.spacing = Real::one();
    let too_wide_report = too_wide
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 0,
                },
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(
        too_wide_report.status,
        NegotiatedRouteStatus::IterationLimit
    );
    assert!(too_wide_report.failures.iter().any(|failure| {
        matches!(
            failure,
            NegotiatedRouteFailure::DifferentialPairNoPath(pair)
                if pair.as_str() == "usb-data"
        )
    }));
    let mut too_broad = layout.clone();
    let too_broad_neckdown = too_broad.rules.differential_pairs[0]
        .neckdown
        .as_mut()
        .unwrap();
    too_broad_neckdown.trace_width = Real::from(3);
    too_broad_neckdown.spacing = Real::from(2);
    assert_eq!(
        too_broad.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 0,
                },
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        ),
        Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            DifferentialPairId::new("usb-data").unwrap()
        ))
    );
    let mut too_short = layout.clone();
    too_short.rules.differential_pairs[0]
        .neckdown
        .as_mut()
        .unwrap()
        .maximum_transition_length = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(
        too_short.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 0,
                },
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        ),
        Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            DifferentialPairId::new("usb-data").unwrap()
        ))
    );
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 0,
                },
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    let evidence = &report.differential_pair_evidence[0];
    assert_eq!(evidence.center_spacing, Real::from(4));
    assert_eq!(evidence.skew, Real::zero());
    let neckdown = evidence.neckdown.as_ref().unwrap();
    assert_eq!(neckdown.trace_width, (Real::one() / Real::from(2)).unwrap());
    assert_eq!(neckdown.spacing, (Real::from(3) / Real::from(2)).unwrap());
    assert_eq!(neckdown.transition_length, Real::one());
    assert_eq!(neckdown.source_planar_edges, 4);
    assert_eq!(neckdown.target_planar_edges, 4);

    let routed = report.apply_to(&layout).unwrap();
    for (net, terminal_y, expanded_y) in [("A", 4, 3), ("B", 6, 7)] {
        assert!(
            routed
                .routes
                .iter()
                .filter(|route| route.net.as_str() == net)
                .any(|route| route.segments.iter().any(|segment| {
                    route.width == (Real::one() / Real::from(2)).unwrap()
                        && segment.start().x == Real::from(2)
                        && segment.end().x == Real::from(2)
                        && [segment.start().y.clone(), segment.end().y.clone()]
                            .contains(&Real::from(terminal_y))
                        && [segment.start().y.clone(), segment.end().y.clone()]
                            .contains(&Real::from(expanded_y))
                }))
        );
    }
}

/// Inject half-grid terminal coordinates into both rows. Check zero skew and the two-unit
/// translation at both ends of every paired segment.
#[test]
fn feature_aligned_grid_preserves_exact_differential_pair_translation() {
    let (circuit, mut layout) = differential_fixture();
    let start = (Real::from(3) / Real::from(2)).unwrap();
    let end = (Real::from(17) / Real::from(2)).unwrap();
    layout.placements[0].position.x = start.clone();
    layout.placements[1].position.x = end.clone();
    layout.placements[2].position.x = start;
    layout.placements[3].position.x = end;
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 1,
                },
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete, "{report:?}");
    assert_eq!(report.differential_pair_evidence.len(), 1);
    assert_eq!(
        report.differential_pair_evidence[0].center_spacing,
        Real::from(2)
    );
    assert_eq!(report.differential_pair_evidence[0].skew, Real::zero());
    let routed = report.apply_to(&layout).unwrap();
    let positive = routed
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "A")
        .collect::<Vec<_>>();
    let negative = routed
        .routes
        .iter()
        .filter(|route| route.net.as_str() == "B")
        .collect::<Vec<_>>();
    assert_eq!(positive.len(), negative.len());
    for (positive, negative) in positive.iter().zip(negative) {
        assert_eq!(positive.segments.len(), negative.segments.len());
        for (positive, negative) in positive.segments.iter().zip(&negative.segments) {
            assert_eq!(positive.start().x, negative.start().x);
            assert_eq!(positive.end().x, negative.end().x);
            assert_eq!(
                negative.start().y.clone() - positive.start().y.clone(),
                Real::from(2)
            );
            assert_eq!(
                negative.end().y.clone() - positive.end().y.clone(),
                Real::from(2)
            );
        }
    }
}

/// Displace just the final negative terminal. Refuse the named pair when one translation
/// can no longer describe both ends.
#[test]
fn incompatible_differential_pair_terminal_translation_is_refused() {
    let (circuit, mut layout) = differential_fixture();
    layout.placements[3].position = p(8, 7);
    let result = layout.negotiated_autoroute(
        &circuit,
        NegotiatedRoutePolicy {
            via_land_diameter: Real::one(),
            via_drill_diameter: Real::one(),
            ..NegotiatedRoutePolicy::default()
        },
    );
    assert_eq!(
        result,
        Err(NegotiatedRouterError::UnsupportedDifferentialPair(
            DifferentialPairId::new("usb-data").unwrap()
        ))
    );
}

#[cfg(feature = "geometry")]
/// Follow generated trace and via identities through strict materialization and, when
/// enabled, the copper metadata supplied to design-rule checks.
#[test]
fn accepted_autoroute_materializes_with_source_identity() {
    let (circuit, layout) = fixture(true);
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                maximum_iterations: 24,
                present_congestion_penalty: 0,
                history_increment: 12,
                via_penalty: 4,
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    let routed = report.apply_to(&layout).unwrap();
    let materialized = routed
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            hypercircuit::MaterializationOptions::default(),
        )
        .unwrap();
    assert!(materialized.copper_features.iter().any(|feature| {
        feature.kind == hypercircuit::CopperFeatureKind::Route
            && feature.source.starts_with("route:negotiated-")
    }));
    assert!(materialized.copper_features.iter().any(|feature| {
        feature.kind == hypercircuit::CopperFeatureKind::Via
            && feature.source.starts_with("via:negotiated-")
    }));

    #[cfg(feature = "drc")]
    {
        let handoff = hypercircuit::HyperDrcHandoff::from_materialization(&routed, &materialized);
        assert!(handoff.board.copper.iter().any(|feature| {
            feature.kind == hyperdrc::kicad::CopperKind::Segment
                && feature
                    .region
                    .metadata()
                    .as_ref()
                    .is_some_and(|metadata| metadata.name.starts_with("route:negotiated-"))
        }));
        assert!(handoff.board.copper.iter().any(|feature| {
            feature.kind == hyperdrc::kicad::CopperKind::Via
                && feature
                    .region
                    .metadata()
                    .as_ref()
                    .is_some_and(|metadata| metadata.name.starts_with("via:negotiated-"))
        }));
    }
}

/// A denied stitching inventory applies to every candidate phase assembly.
/// Preserve its receipt after the first attempted assembly and publish no patterns.
#[test]
fn phase_synthesis_stops_on_stitching_denial() {
    let (circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    layout.rules.phase_tuning_groups.clear();
    layout.rules.length_tuning_patterns.clear();
    let zone = hypercircuit::ZoneId::new("stitched").unwrap();
    layout.zones.push(hypercircuit::CopperZone {
        id: zone.clone(),
        net: NetId::new("A").unwrap(),
        layer: TraceLayer(0),
        boundary: vec![p(1, 1), p(9, 1), p(9, 9), p(1, 9)],
        clearance: Real::zero(),
        fill: hypercircuit::CopperZoneFill::Solid,
        connection: hypercircuit::CopperZoneConnection::Solid,
        islands: hypercircuit::CopperZoneIslandPolicy::retain_all(),
        stitching: Some(hypercircuit::CopperZoneStitchingPolicy {
            pitch: 2.into(),
            edge_clearance: Real::zero(),
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(1),
            land_diameter: 2.into(),
            drill_diameter: Real::one(),
            mask: hypercircuit::ViaMaskIntent::tented(),
            maximum_vias: 10,
            maximum_candidates: Some(0),
        }),
        priority: 0,
    });
    let report = layout.synthesize_phase_tuning(
        &circuit,
        PhaseTuningSynthesisPolicy {
            target_length: Some(Real::from(10)),
            differential_pair: Some(DifferentialPairId::new("usb-data").unwrap()),
            ..PhaseTuningSynthesisPolicy::new(
                PhaseTuningGroupId::new("synthesis").unwrap(),
                [NetId::new("A").unwrap(), NetId::new("B").unwrap()],
                Real::one(),
                Real::one(),
                2,
            )
        },
    );
    assert_eq!(
        report.issues,
        [PhaseTuningSynthesisIssue::Stitching(
            hypercircuit::ZoneStitchingError::CandidateLimit { zone, limit: 0 }
        )]
    );
    assert_eq!(report.status, PhaseTuningSynthesisStatus::Rejected);
    assert_eq!(report.candidate_assemblies_considered, 1);
    assert!(report.candidate_assemblies_available > 1);
    assert!(report.patterns.is_empty());
}

/// Routing only A needs eleven distinct coordinates per axis. The same
/// features occur as terminals, placements and pad centers, and contour
/// endpoints occur twice. Repetition must not consume mesh capacity.
#[test]
fn grid_capacity_counts_distinct_feature_coordinates() {
    let (circuit, layout) = fixture(false);
    let run = |limit| {
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                grid_mode: NegotiatedGridMode::FeatureAligned {
                    coarse_pitch_multiplier: 4,
                    feature_halo_steps: 1,
                },
                maximum_expansions_per_connection: limit,
                maximum_iterations: 1,
                ..NegotiatedRoutePolicy::default()
            },
        )
    };
    let report = run(11).unwrap();
    assert_eq!(report.status, NegotiatedRouteStatus::Complete);
    assert_eq!(report.grid.x_coordinates, 11);
    assert_eq!(report.grid.y_coordinates, 11);
    assert_eq!(report.grid.injected_x_coordinates, 8);
    assert_eq!(report.grid.injected_y_coordinates, 8);
    assert_eq!(report.work.grid_nodes, 121);
    assert!(report.work.expanded_states_total <= 11);
    assert_eq!(run(10), Err(NegotiatedRouterError::GridTooLarge));
}

/// Two 48-pitch edges connect A across a sparse board. The geometric
/// cost exceeds the state allowance even though the search fits.
#[test]
fn grid_cost_in_pitches_is_independent_of_expansion_count() {
    let (circuit, mut layout) = fixture(false);
    layout.outline.exterior = vec![p(0, 0), p(100, 0), p(100, 10), p(0, 10)]
        .try_into()
        .unwrap();
    layout.placements[1].position = p(98, 5);
    layout.placements[2].position = p(50, 2);
    layout.placements[3].position = p(50, 8);
    let policy = NegotiatedRoutePolicy {
        nets: vec![NetId::new("A").unwrap()],
        grid_mode: NegotiatedGridMode::FeatureAligned {
            coarse_pitch_multiplier: 50,
            feature_halo_steps: 0,
        },
        maximum_expansions_per_connection: 16,
        maximum_iterations: 1,
        ..NegotiatedRoutePolicy::default()
    };
    let report = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(
        report.status,
        NegotiatedRouteStatus::Complete,
        "{:?}",
        report.failures
    );
    assert_eq!(report.work.expanded_states_total, 3);
    let replay = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                maximum_expansions_per_connection: 128,
                ..policy
            },
        )
        .unwrap();
    assert_eq!(report.solution, replay.solution);
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    problem
        .terminals
        .retain(|terminal| terminal.net.as_str() == "A");
    let quality = report.solution.as_ref().unwrap().quality_report(&problem);
    assert_eq!(quality.status, RoutingQualityStatus::Complete);
    assert_eq!(quality.routed_length, Some(Real::from(96)));
    assert!(
        report
            .apply_to(&layout)
            .unwrap()
            .validate(&circuit)
            .is_valid()
    );
}

/// The sine addition formula vanishes mathematically. A strict comparison
/// that cannot prove that fact must leave the policy decision open.
#[test]
fn grid_initialization_distinguishes_unknown_order_from_invalid_policy() {
    let (circuit, layout) = fixture(false);
    let zero = symbolic::symbolic_zero();
    assert!(
        compare_reals(&zero, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
            .value()
            .is_none()
    );
    for policy in [
        NegotiatedRoutePolicy {
            default_clearance: zero.clone(),
            ..NegotiatedRoutePolicy::default()
        },
        NegotiatedRoutePolicy {
            grid_pitch: Real::from(10) + zero.clone(),
            ..NegotiatedRoutePolicy::default()
        },
        NegotiatedRoutePolicy {
            default_trace_width: Real::one() + zero.clone(),
            ..NegotiatedRoutePolicy::default()
        },
        NegotiatedRoutePolicy {
            grid_mode: NegotiatedGridMode::LocallyRefined {
                coarse_pitch_multiplier: 2,
                regions: vec![NegotiatedGridRefinementRegion {
                    min: Point2::new(zero, Real::zero()),
                    max: p(4, 4),
                }],
            },
            ..NegotiatedRoutePolicy::default()
        },
    ] {
        assert_eq!(
            layout.negotiated_autoroute(&circuit, policy),
            Err(NegotiatedRouterError::IndeterminatePredicate)
        );
    }
    assert_eq!(
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                default_clearance: -Real::one(),
                ..NegotiatedRoutePolicy::default()
            }
        ),
        Err(NegotiatedRouterError::InvalidPolicy)
    );
}

/// An entire trace and its short access probes fit strictly inside the
/// prohibited polygon without ever meeting its boundary.
#[test]
fn grid_rejects_copper_enclosed_by_a_keepout() {
    let (circuit, mut layout) = fixture(false);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("enclosing").unwrap(),
        boundary: vec![p(0, 1), p(10, 1), p(10, 9), p(0, 9)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    let report = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                maximum_iterations: 1,
                nets: vec![NetId::new("A").unwrap()],
                ..NegotiatedRoutePolicy::default()
            },
        )
        .unwrap();
    assert!(
        matches!(report.failures.as_slice(), [NegotiatedRouteFailure::NoPath { net, .. }] if net.as_str()=="A")
    );
    assert!(report.solution.is_none());
    let probes = layout.placement_pin_access(
        &circuit,
        &hypercircuit::PlacementPinAccessPolicy {
            probe_distance: Real::one(),
            minimum_trace_width: Real::one(),
            minimum_clearance: Real::zero(),
        },
    );
    assert!(probes.issues.is_empty());
    assert_eq!(probes.terminals.len(), 4);
    for terminal in probes.terminals {
        assert_eq!(terminal.probes.len(), 4);
        assert!(
            terminal
                .probes
                .iter()
                .all(|probe| probe.status == hypercircuit::PlacementPinAccessStatus::Blocked)
        );
    }
}

/// A back-layer exclusion ending at x = 5/4 misses a unit trace from
/// x = 2 but cuts into its diameter-two via land. The front barrier
/// leaves no other column where the trace can change layers.
#[test]
fn grid_checks_via_lands_on_both_conductors() {
    let (circuit, mut layout) = fixture(true);
    layout.placements[0].position = p(2, 4);
    layout.placements[1].position = p(8, 4);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("front-wall").unwrap(),
        boundary: vec![p(3, 0), p(7, 0), p(7, 10), p(3, 10)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    let policy = NegotiatedRoutePolicy {
        maximum_iterations: 1,
        nets: vec![NetId::new("A").unwrap()],
        via_land_diameter: Real::from(2),
        grid_pitch: Real::from(2),
        ..NegotiatedRoutePolicy::default()
    };
    let clear = layout
        .negotiated_autoroute(&circuit, policy.clone())
        .unwrap();
    assert_eq!(clear.status, NegotiatedRouteStatus::Complete);
    let x = (Real::from(5) / Real::from(4)).unwrap();
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("back-strip").unwrap(),
        boundary: vec![
            p(0, 0),
            Point2::new(x.clone(), Real::zero()),
            Point2::new(x, Real::from(10)),
            p(0, 10),
        ],
        scope: KeepoutScope::Copper(vec![TraceLayer(1)]),
    });
    let blocked = layout.negotiated_autoroute(&circuit, policy).unwrap();
    assert!(matches!(
        blocked.failures.as_slice(),
        [NegotiatedRouteFailure::NoPath { .. }]
    ));
    assert!(blocked.solution.is_none());
}

/// Each eleven-coordinate axis fits a limit of 15, but 242 layered
/// nodes exceed the 240 permitted. One additional state admits the mask.
#[test]
fn grid_limits_count_active_nodes_on_every_conductor() {
    let (circuit, layout) = fixture(true);
    let run = |cap| {
        layout.negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![NetId::new("A").unwrap()],
                grid_mode: NegotiatedGridMode::LocallyRefined {
                    coarse_pitch_multiplier: 5,
                    regions: vec![
                        NegotiatedGridRefinementRegion {
                            min: p(0, 0),
                            max: p(10, 10)
                        };
                        5
                    ],
                },
                maximum_expansions_per_connection: cap,
                maximum_iterations: 1,
                ..NegotiatedRoutePolicy::default()
            },
        )
    };
    assert_eq!(run(15), Err(NegotiatedRouterError::GridTooLarge));
    let admitted = run(16).unwrap();
    assert_eq!(admitted.status, NegotiatedRouteStatus::Complete);
    assert_eq!(admitted.grid.active_planar_nodes, 121);
    assert_eq!(admitted.work.grid_nodes, 242);
}

/// A keepout selecting no copper must neither box an irrelevant polygon nor emit
/// a protocol obstacle. A named layer at the same site must still be exported.
#[test]
fn handoff_empty_copper_selection_adds_no_routing_obstacle() {
    let (circuit, mut layout) = fixture(true);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("unused").unwrap(),
        boundary: vec![p(1, 4), p(3, 4), p(2, 6)],
        scope: KeepoutScope::Copper(vec![]),
    });
    let export = |layout: &PcbLayout| {
        let routing = RoutingProblemReport::from_layout(&circuit, layout).unwrap();
        let exported = routing
            .export_tscircuit_simple_route_json(
                layout,
                TscircuitRoutingExportOptions {
                    fallback_min_trace_width: Some(Real::one()),
                    ..Default::default()
                },
            )
            .unwrap();
        let json: serde_json::Value = serde_json::from_str(&exported.json).unwrap();
        (
            routing,
            exported,
            json["obstacles"].as_array().unwrap().len(),
        )
    };
    let (routing, projected, count) = export(&layout);
    assert_eq!(count, 4);
    assert!(routing.problem.keepouts.is_empty());
    assert!(routing.omissions.is_empty());
    assert!(
        !projected
            .omissions
            .iter()
            .any(|issue| matches!(issue, TscircuitRoutingOmission::KeepoutBoxed(_)))
    );
    layout.keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(0)]);
    let (routing, projected, count) = export(&layout);
    assert_eq!(count, 5);
    assert!(!routing.omissions.is_empty());
    assert!(
        projected
            .omissions
            .iter()
            .any(|issue| matches!(issue, TscircuitRoutingOmission::KeepoutBoxed(_)))
    );
}

/// Check copper and component policies independently on a rectangle enclosing
/// the front pad and component body of A0 alone.
#[cfg(feature = "drc")]
#[test]
fn handoff_keepout_covers_exactly_the_selected_features() {
    use hypercircuit::{
        HyperDrcHandoff, LandPatternBody, MaterializationContext, MaterializationOptions,
    };
    use hyperdrc::authoring_intent::{authored_component_readiness, authored_keepout_readiness};
    let (circuit, mut layout) = fixture(true);
    layout.land_patterns[0].body = Some(LandPatternBody {
        outline: vec![p(-1, -1), p(1, -1), p(1, 1), p(-1, 1)],
        height: Real::one(),
        standoff: Real::zero(),
    });
    let report = layout
        .materialize(
            &circuit,
            &MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    for (scope, copper, components) in [
        (KeepoutScope::Copper(vec![]), 0, 0),
        (KeepoutScope::Copper(vec![TraceLayer(1)]), 0, 0),
        (KeepoutScope::Copper(vec![TraceLayer(0)]), 1, 0),
        (KeepoutScope::Components, 0, 1),
        (KeepoutScope::All, 1, 1),
        (KeepoutScope::Vias, 0, 0),
    ] {
        layout.keepouts = vec![PcbKeepout {
            id: KeepoutId::new("A0-area").unwrap(),
            boundary: vec![p(1, 4), p(3, 4), p(3, 6), p(1, 6)],
            scope: scope.clone(),
        }];
        let drc = HyperDrcHandoff::from_materialization(&layout, &report);
        assert!(drc.omissions.is_empty(), "{:?}", drc.omissions);
        let copper_findings =
            authored_keepout_readiness(&drc.board, &drc.authored_keepouts, &Real::zero());
        let body_findings = authored_component_readiness(
            &drc.expected_component_sources,
            &drc.authored_components,
            &drc.authored_keepouts,
            &Real::zero(),
        );
        assert_eq!(copper_findings.len(), copper, "{scope:?}");
        assert_eq!(body_findings.len(), components, "{scope:?}");
        for finding in copper_findings.iter().chain(&body_findings) {
            assert!(finding.layers().iter().any(|key| key == "keepout:A0-area"));
        }
    }
}

/// Resolve a cycle through many forward references without recursion.
/// After cutting it, every lineage must run from the base to its own class.
#[cfg(not(target_family = "wasm"))]
#[test]
fn deep_net_class_resolution_uses_bounded_stack() {
    let mut rules = PcbDesignRules::default();
    let n = 256;
    for i in 0..n {
        rules.net_classes.push(make_class(
            &i.to_string(),
            Some(&((i + 1) % n).to_string()),
            Vec::new(),
        ));
    }
    rules.net_classes[n - 1].requires_reference_plane = true;
    std::thread::Builder::new()
        .stack_size(256 * 1024)
        .spawn(move || {
            assert_eq!(
                rules.resolve_net_classes().unwrap_err(),
                hypercircuit::NetClassResolutionError::InheritanceCycle(
                    NetClassId::new("0").unwrap()
                )
            );
            rules.net_classes[n - 1].parent = None;
            let resolved = rules.resolve_net_classes().unwrap();
            assert_eq!(resolved.len(), n);
            for (index, class) in resolved.iter().enumerate() {
                assert_eq!(class.id, rules.net_classes[index].id);
                assert!(class.requires_reference_plane);
                assert!(
                    class
                        .lineage
                        .iter()
                        .eq(rules.net_classes[index..].iter().rev().map(|c| &c.id))
                );
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

/// A child preference cannot relax the minimum width inherited from a base.
#[test]
fn effective_net_class_respects_inherited_minimum() {
    let (circuit, mut layout) = fixture(true);
    let mut base = make_class("base", None, vec![]);
    base.min_trace_width = Some(Real::from(2));
    base.min_clearance = Some(Real::one());
    let mut child = make_class("child", Some("base"), vec![NetId::new("A").unwrap()]);
    child.preferred_trace_width = Some(Real::one());
    layout.rules.net_classes = vec![child, base];
    let handoff = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(handoff.problem.rules.len(), 1);
    assert_eq!(handoff.problem.rules[0].width, Real::from(2));
    assert_eq!(
        handoff.problem.net_classes[0].preferred_trace_width,
        Some(Real::one())
    );
}

/// A preference pair assembled across two classes must still make a valid via.
#[test]
fn effective_net_class_rejects_oversized_inherited_drill() {
    let (circuit, mut layout) = fixture(true);
    let mut base = make_class("base", None, vec![]);
    base.preferred_via_drill_diameter = Some(Real::from(2));
    let mut child = make_class("child", Some("base"), vec![NetId::new("A").unwrap()]);
    child.preferred_via_land_diameter = Some(Real::one());
    let id = child.id.clone();
    layout.rules.net_classes = vec![child, base];
    assert_eq!(
        layout.validate(&circuit).issues,
        [LayoutValidationIssue::InvalidNetClassConstraint(id)]
    );
    assert!(RoutingProblemReport::from_layout(&circuit, &layout).is_err());
    layout.rules.net_classes[0].preferred_via_land_diameter = Some(Real::from(2));
    assert!(layout.validate(&circuit).is_valid());
}

/// Positive dimensions may have an undecided order. Preserve the strict
/// receipt when choosing a width or checking whether the drill fits.
#[test]
fn effective_net_class_requires_a_decided_order() {
    let (circuit, mut layout) = fixture(true);
    let mut class = make_class("uncertain", None, vec![NetId::new("A").unwrap()]);
    let id = class.id.clone();
    let width = Real::one() + symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        compare_reals(&width, &Real::one(), hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected unresolved dimensions")
    };
    class.min_trace_width = Some(Real::one());
    class.preferred_trace_width = Some(width.clone());
    class.min_clearance = Some(Real::one());
    layout.rules.net_classes = vec![class];
    assert!(layout.validate(&circuit).is_valid());
    assert!(
        matches!(RoutingProblemReport::from_layout(&circuit,&layout),Err(hypercircuit::RoutingAdapterError::UndecidedWidth {class,needed:n,stage:s}) if class == id && n==needed && s==stage)
    );
    let class = &mut layout.rules.net_classes[0];
    class.preferred_trace_width = None;
    class.preferred_via_land_diameter = Some(Real::one());
    class.preferred_via_drill_diameter = Some(width);
    assert_eq!(
        layout.validate(&circuit).issues,
        [LayoutValidationIssue::UndecidedViaDimensions {
            class: id,
            needed,
            stage
        }]
    );
}

/// Preserve the original advanced routing case. The back channel admits
/// the six-unit solution, but the first detour would turn on its boundary.
#[test]
fn tuning_preserves_the_negotiated_channel() {
    let (mut circuit, mut layout) = fixture(true);
    circuit.instances.truncate(2);
    layout.placements.truncate(2);
    let net = NetId::new("A").unwrap();
    let region = RouteConstraintRegionId::new("back-only-channel").unwrap();
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: region.clone(),
            boundary: vec![p(5, 0), p(7, 0), p(7, 10), p(5, 10)],
            nets: vec![net.clone()],
            allowed_layers: vec![TraceLayer(1)],
            allowed_directions: vec![RouteDirection::Horizontal],
            allow_vias: false,
        });
    layout.rules.escape_policies.push(EscapePolicy {
        id: EscapePolicyId::new("source-fanout").unwrap(),
        instances: vec![layout.placements[0].instance.clone()],
        nets: vec![net.clone()],
        max_distance: Real::one(),
        allowed_layers: vec![TraceLayer(0)],
        allowed_directions: vec![RouteDirection::Horizontal],
        allow_vias: false,
    });
    let pattern = LengthTuningPatternId::new("data-length").unwrap();
    layout
        .rules
        .length_tuning_patterns
        .push(LengthTuningPattern {
            id: pattern.clone(),
            net: net.clone(),
            route: None,
            region: vec![p(3, 4), p(9, 4), p(9, 8), p(3, 8)],
            target_length: Real::from(10),
            tolerance: Real::zero(),
            amplitude: Real::one(),
            pitch: Real::one(),
            maximum_cycles: 2,
            side: LengthTuningSide::Left,
        });
    let negotiated = layout
        .negotiated_autoroute(
            &circuit,
            NegotiatedRoutePolicy {
                nets: vec![net],
                via_land_diameter: Real::one(),
                via_drill_diameter: Real::one(),
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(negotiated.status, NegotiatedRouteStatus::Complete);
    let mut routed = negotiated.apply_to(&layout).unwrap();
    let back = &routed.routes[1];
    assert_eq!(back.layer, TraceLayer(1));
    assert_eq!(back.segments[0].start(), &p(4, 5));
    assert_eq!(back.segments[0].end(), &p(8, 5));
    let result = routed.realize_length_tuning(&pattern);
    assert_eq!(result.original_length, Some(Real::from(6)));
    assert_eq!(result.status, LengthTuningStatus::Rejected);
    assert_eq!(
        result.issues,
        [hypercircuit::LengthTuningIssue::RouteConstraintViolation {
            route: back.id.clone(),
            region: region.clone()
        }]
    );
    assert!(result.apply_to(&routed).is_none());
    let x = Real::from(5) + symbolic::symbolic_zero();
    routed.rules.route_constraint_regions[0].boundary = vec![
        Point2::new(x.clone(), Real::from(6)),
        p(6, 6),
        p(6, 7),
        Point2::new(x, Real::from(7)),
    ];
    let uncertain = routed.realize_length_tuning(&pattern);
    assert_eq!(
        uncertain.issues,
        [
            hypercircuit::LengthTuningIssue::IndeterminateRouteConstraint {
                route: back.id.clone(),
                region
            }
        ]
    );
    assert!(uncertain.apply_to(&routed).is_none());
    // Moving the channel away from the detour permits the original cycles.
    routed.rules.route_constraint_regions[0].boundary = vec![p(5, 1), p(7, 1), p(7, 3), p(5, 3)];
    let retry = routed.realize_length_tuning(&pattern);
    assert_eq!(retry.status, LengthTuningStatus::Applied);
    assert_eq!(retry.realized_length, Some(Real::from(10)));
}

/// One forbidden turn on the boundary of a closed region rejects the whole
/// phase group. Verify net filtering, layer restrictions and a legal retry.
#[test]
fn tuning_region_contact_blocks_phase_publication() {
    let (circuit, mut layout) = differential_fixture();
    let group = install_differential_phase_tuning(&mut layout);
    let region = RouteConstraintRegionId::new("closed").unwrap();
    layout
        .rules
        .route_constraint_regions
        .push(RouteConstraintRegion {
            id: region.clone(),
            boundary: vec![p(2, 7), p(3, 7), p(3, 8), p(2, 8)],
            nets: vec![NetId::new("A").unwrap()],
            allowed_layers: vec![TraceLayer(0)],
            allowed_directions: vec![RouteDirection::Horizontal],
            allow_vias: false,
        });
    assert!(layout.validate(&circuit).is_valid());
    assert_eq!(
        layout.realize_phase_tuning(&circuit, &group).status,
        PhaseTuningStatus::Applied
    );
    layout.rules.route_constraint_regions[0].nets.clear();
    let blocked = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(blocked.status, PhaseTuningStatus::Rejected);
    assert!(blocked.tuned_routes.is_empty());
    assert!(blocked.apply_to(&layout).is_none());
    assert_eq!(blocked.members.len(), 2);
    assert_eq!(
        blocked.members[1].issues,
        [hypercircuit::LengthTuningIssue::RouteConstraintViolation {
            route: layout.routes[1].id.clone(),
            region: region.clone()
        }]
    );
    let pattern = &layout.rules.length_tuning_patterns[1].id;
    layout.rules.route_constraint_regions[0]
        .allowed_directions
        .push(RouteDirection::Vertical);
    layout.rules.route_constraint_regions[0].allowed_layers = vec![TraceLayer(1)];
    let wrong_layer = layout.realize_length_tuning(pattern);
    assert_eq!(wrong_layer.status, LengthTuningStatus::Rejected);
    assert_eq!(
        wrong_layer.issues,
        [hypercircuit::LengthTuningIssue::RouteConstraintViolation {
            route: layout.routes[1].id.clone(),
            region
        }]
    );
    layout.rules.route_constraint_regions[0].allowed_layers = vec![TraceLayer(0)];
    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Applied);
    assert_eq!(report.tuned_routes.len(), 2);
}

/// All vertices of the proposed linework are inside the polygon or on its
/// boundary. The first horizontal leg still leaves through a notch between
/// two polygon vertices, even though its own midpoint remains on the edge.
#[test]
fn tuning_region_checks_open_intervals_between_contacts() {
    let (circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    let q = |n| Point2::new((Real::from(n) / Real::from(8)).unwrap(), Real::from(4));
    let pattern = &mut layout.rules.length_tuning_patterns[0];
    let id = pattern.id.clone();
    // From x=2 to x=3 the boundary goes above y=4 on (17/8,19/8).
    pattern.region = vec![
        p(1, 3),
        p(2, 3),
        p(2, 4),
        q(17),
        Point2::new((Real::from(9) / Real::from(4)).unwrap(), Real::from(5)),
        q(19),
        p(3, 4),
        p(3, 3),
        p(9, 3),
        p(9, 6),
        p(1, 6),
    ];
    assert!(layout.validate(&circuit).is_valid());
    for _ in 0..2 {
        let blocked = layout.realize_length_tuning(&id);
        assert_eq!(blocked.status, LengthTuningStatus::Rejected);
        assert_eq!(
            blocked.issues,
            [hypercircuit::LengthTuningIssue::OutsideRegion]
        );
        assert!(blocked.apply_to(&layout).is_none());
        layout.rules.length_tuning_patterns[0].region.reverse();
    }
    // Flatten the notch, retaining all collinear contact vertices.
    layout.rules.length_tuning_patterns[0].region[4] = q(18);
    let retry = layout.realize_length_tuning(&id);
    assert_eq!(retry.status, LengthTuningStatus::Applied);
    assert_eq!(retry.realized_length, Some(Real::from(10)));
}

/// Insert an inner pair whose IDs sort after both outer layers.
fn rear_layer_stack(layout: &mut PcbLayout) {
    for (name, index) in [("In2.Cu", 7), ("In1.Cu", 2)] {
        layout.stackup.layers.insert(
            1,
            StackupLayer {
                name: name.into(),
                kind: StackupLayerKind::Conductor(TraceLayer(index)),
                thickness: Real::one(),
                material: None,
            },
        );
    }
}

/// Use the same physical layer for a routed endpoint and its obstacle, including unbound lands.
#[test]
fn rear_layer_simple_route_obstacles_follow_stack_order() {
    let (circuit, mut layout) = fixture(true);
    rear_layer_stack(&mut layout);
    layout.placements[0].side = BoardSide::Back;
    let mut unbound = layout.land_patterns[0].pads[0].clone();
    unbound.id = PadId::new("NC").unwrap();
    unbound.copper_layers = vec![TraceLayer(2)];
    layout.land_patterns[0].pads.push(unbound);
    let report = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    let export = report
        .export_tscircuit_simple_route_json(
            &layout,
            TscircuitRoutingExportOptions {
                fallback_min_trace_width: Some(Real::one()),
                ..Default::default()
            },
        )
        .unwrap();
    let json: serde_json::Value = serde_json::from_str(&export.json).unwrap();
    assert_eq!(json["obstacles"][0]["layers"], json!(["B.Cu"]));
    assert_eq!(json["obstacles"][1]["layers"], json!(["In2.Cu"]));
    assert_eq!(json["obstacles"][2]["layers"], json!(["F.Cu"]));
    assert_eq!(
        json["connections"][0]["pointsToConnect"][0]["layer"],
        "B.Cu"
    );
}

/// A rear footprint's local back pad occupies front copper and must block the phase group.
#[test]
fn rear_layer_tuning_checks_the_mirrored_foreign_pad() {
    let (circuit, mut layout) = differential_fixture();
    rear_layer_stack(&mut layout);
    let mut pattern = layout.land_patterns[0].clone();
    pattern.id = LandPatternId::new("with-obstacle").unwrap();
    let mut unbound = pattern.pads[0].clone();
    unbound.id = PadId::new("NC").unwrap();
    unbound.center = p(-1, 1);
    unbound.copper_layers = vec![TraceLayer(1)];
    pattern.pads[0].copper_layers = vec![TraceLayer(1)];
    pattern.pads.push(unbound);
    layout.placements[0].side = BoardSide::Back;
    layout.placements[0].land_pattern = pattern.id.clone();
    layout.land_patterns.push(pattern);
    let group = install_differential_phase_tuning(&mut layout);
    assert!(layout.validate(&circuit).is_valid());
    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(
        report.issues,
        vec![PhaseTuningIssue::ClearanceViolation {
            route: RouteId::new("a-phase-route").unwrap(),
            obstacle: PhaseTuningObstacle::Pad {
                instance: CircuitInstanceId::new("A0").unwrap(),
                pad: PadId::new("NC").unwrap()
            },
        }]
    );
    assert!(report.apply_to(&layout).is_none());
}

/// Even unbound lands participate in the router's obstacle inventory.
#[test]
fn rear_layer_unmapped_obstacle_retains_missing_layer_error() {
    let (circuit, mut layout) = fixture(true);
    let mut fixed = layout.land_patterns[0].pads[0].clone();
    fixed.id = PadId::new("NC").unwrap();
    fixed.copper_layers = vec![TraceLayer(8)];
    layout.land_patterns[0].pads.push(fixed);
    layout.placements[0].side = BoardSide::Back;
    let error = layout
        .negotiated_autoroute(&circuit, NegotiatedRoutePolicy::default())
        .unwrap_err();
    assert_eq!(
        error,
        NegotiatedRouterError::InvalidProblem(hypercircuit::RoutingAdapterError::UnknownPadLayer {
            instance: CircuitInstanceId::new("A0").unwrap(),
            pad: PadId::new("NC").unwrap(),
            layer: TraceLayer(8)
        })
    );
}

/// Require the same failure and net at each public tuning entry point.
/// The other member may never publish an independent replacement.
fn assert_cycle_refusal(
    circuit: &Circuit,
    layout: &PcbLayout,
    group: &PhaseTuningGroupId,
    error: hypercircuit::TuningSearchError,
) {
    let pattern = &layout.rules.length_tuning_patterns[0];
    let standalone = layout.realize_length_tuning(&pattern.id);
    assert_eq!(standalone.status, LengthTuningStatus::Rejected);
    assert_eq!(
        standalone.issues,
        [hypercircuit::LengthTuningIssue::Search(error)]
    );
    assert!(standalone.apply_to(layout).is_none());
    let phase = layout.realize_phase_tuning(circuit, group);
    assert_eq!(phase.status, PhaseTuningStatus::Rejected);
    assert_eq!(
        phase.issues,
        [PhaseTuningIssue::MemberRejected(pattern.id.clone())]
    );
    assert_eq!(phase.members, [standalone]);
    assert!(phase.apply_to(layout).is_none());
    let mut policy = PhaseTuningSynthesisPolicy::new(
        PhaseTuningGroupId::new("auto").unwrap(),
        layout.routes.iter().map(|r| r.net.clone()),
        pattern.amplitude.clone(),
        pattern.pitch.clone(),
        pattern.maximum_cycles,
    );
    policy.target_length = Some(pattern.target_length.clone());
    policy.tolerance = pattern.tolerance.clone();
    let auto = layout.synthesize_phase_tuning(circuit, policy);
    assert_eq!(auto.status, PhaseTuningSynthesisStatus::Rejected);
    assert_eq!(
        auto.issues,
        [PhaseTuningSynthesisIssue::Search {
            net: Some(pattern.net.clone()),
            error
        }]
    );
    assert_eq!(auto.candidate_assemblies_considered, 0);
    assert!(auto.patterns.is_empty() && auto.group.is_none() && auto.realization.is_none());
}

/// A symbolic equality at the second count or the exact span limit
/// requires the original strict comparison evidence, including the step.
#[test]
fn cycle_search_reports_undecided_deviation_and_capacity() {
    use hypercircuit::{TuningComparison, TuningSearchError};
    let (circuit, mut layout) = differential_fixture();
    let group = install_differential_phase_tuning(&mut layout);
    let unknown = |a: &Real, b: &Real, comparison| {
        let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
            compare_reals(a, b, hyperlimit::PredicatePolicy::STRICT)
        else {
            panic!("fixture must require more evidence")
        };
        TuningSearchError::Undecided {
            comparison,
            needed,
            stage,
        }
    };
    let target = Real::from(10) + symbolic::symbolic_zero();
    layout.rules.length_tuning_patterns[0].target_length = target.clone();
    assert_cycle_refusal(
        &circuit,
        &layout,
        &group,
        unknown(
            &(Real::from(10) - target).abs(),
            &Real::zero(),
            TuningComparison::CycleDeviation(2),
        ),
    );
    let pattern = &mut layout.rules.length_tuning_patterns[0];
    pattern.target_length = Real::from(12);
    pattern.maximum_cycles = 3;
    pattern.pitch = Real::one() + symbolic::symbolic_zero();
    let required = pattern.pitch.clone() * Real::from(6);
    assert_cycle_refusal(
        &circuit,
        &layout,
        &group,
        unknown(&6.into(), &required, TuningComparison::SpanCapacity(3)),
    );
}

/// Distinguish an out-of-range count, insufficient run and impossible
/// storage without visiting or allocating a native maximum of excursions.
#[test]
fn cycle_search_full_width_limits_and_retry() {
    let (circuit, mut layout) = differential_fixture();
    let group = install_differential_phase_tuning(&mut layout);
    let n = Real::from(usize::MAX as u128);
    let target = Real::from(6) + n.clone() + n.clone();
    let pattern = &mut layout.rules.length_tuning_patterns[0];
    let id = pattern.id.clone();
    pattern.maximum_cycles = usize::MAX;
    pattern.target_length = target.clone() + Real::from(2);
    assert_eq!(
        layout.realize_length_tuning(&id).issues,
        [hypercircuit::LengthTuningIssue::UnreachableTarget]
    );
    layout.rules.length_tuning_patterns[0].target_length = target;
    assert_eq!(
        layout.realize_length_tuning(&id).issues,
        [hypercircuit::LengthTuningIssue::NoEligibleSpan]
    );
    layout.rules.length_tuning_patterns[0].pitch = (Real::one() / n).unwrap();
    assert_cycle_refusal(
        &circuit,
        &layout,
        &group,
        hypercircuit::TuningSearchError::Storage { cycles: usize::MAX },
    );
    let pattern = &mut layout.rules.length_tuning_patterns[0];
    pattern.pitch = Real::one();
    pattern.target_length = 10.into();
    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Applied);
    for member in &report.members {
        assert_eq!(member.cycles, 2);
        assert_eq!(member.realized_length, Some(10.into()));
    }
    let tuned = report.apply_to(&layout).unwrap();
    assert_eq!(
        tuned.realize_phase_tuning(&circuit, &group).status,
        PhaseTuningStatus::AlreadySatisfied
    );
}

/// Individually acceptable lengths can still lack a certified order for
/// computing group skew. Withhold the group and retain the failed extremum.
#[test]
fn cycle_search_keeps_group_extremum_receipt() {
    let (circuit, mut layout) = differential_fixture();
    let group = install_differential_phase_tuning(&mut layout);
    layout.rules.phase_tuning_groups[0].differential_pair = None;
    for pattern in &mut layout.rules.length_tuning_patterns {
        pattern.target_length = 6.into();
        pattern.tolerance = Real::one();
    }
    let end = Real::from(8) + symbolic::symbolic_zero();
    layout.routes[1].segments[0] = PcbRouteSegment::Line(
        LinePathSegment::new(
            p(2, 6),
            Point2::new(end.clone(), 6.into()),
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap(),
    );
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = compare_reals(
        &(end - Real::from(2)),
        &6.into(),
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("fixture must require more evidence")
    };
    let report = layout.realize_phase_tuning(&circuit, &group);
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert_eq!(
        report.issues,
        [PhaseTuningIssue::Search(
            hypercircuit::TuningSearchError::Undecided {
                comparison: hypercircuit::TuningComparison::MinimumLength,
                needed,
                stage
            }
        )]
    );
    assert_eq!(report.members.len(), 2);
    assert!(
        report
            .members
            .iter()
            .all(|member| member.status == LengthTuningStatus::AlreadySatisfied)
    );
    assert!(report.realized_skew.is_none() && report.apply_to(&layout).is_none());
}

/// An undecided capacity on the first route leaves the second eligible.
/// Verify the replacement identity and preserve the skipped source.
#[test]
fn cycle_search_can_certify_a_later_span() {
    let (_, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    let pattern = &mut layout.rules.length_tuning_patterns[0];
    let id = pattern.id.clone();
    pattern.route = None;
    pattern.target_length = 14.into();
    pattern.tolerance = (Real::one() / Real::from(4)).unwrap();
    let selected = layout.routes[0].id.clone();
    let mut first = layout.routes[0].clone();
    first.id = RouteId::new("first").unwrap();
    let x = Real::from(6) + symbolic::symbolic_zero();
    assert!(matches!(
        compare_reals(
            &(x.clone() - Real::from(2)),
            &4.into(),
            hyperlimit::PredicatePolicy::STRICT
        ),
        hyperlimit::PredicateOutcome::Unknown { .. }
    ));
    first.segments[0] = PcbRouteSegment::Line(
        LinePathSegment::new(
            p(2, 3),
            Point2::new(x, 3.into()),
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap(),
    );
    layout.routes.insert(0, first.clone());
    let report = layout.realize_length_tuning(&id);
    assert_eq!(report.status, LengthTuningStatus::Applied);
    assert_eq!(report.route, Some(selected));
    assert_eq!(report.cycles, 2);
    let tuned = report.apply_to(&layout).unwrap();
    assert_eq!(tuned.routes[0], first);
    assert_eq!(tuned.routes[1].segments.len(), 9);
    assert_eq!(
        tuned.realize_length_tuning(&id).status,
        LengthTuningStatus::AlreadySatisfied
    );
}

/// Measurement is defined for coincident terminals even though their
/// zero tree length cannot be the denominator of a stretch ratio.
#[test]
fn route_quality_distinguishes_zero_terminal_tree_from_an_unmeasurable_tree() {
    let (circuit, layout) = fixture(false);
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let solution = metric_candidate(
        LinePathSegment::new(p(2, 5), p(8, 5), hyperlimit::PredicatePolicy::STRICT).unwrap(),
    );
    for terminal in &mut problem.terminals {
        terminal.center = p(5, 5);
    }
    let coincident = solution.quality_report(&problem);
    assert_eq!(coincident.status, RoutingQualityStatus::Complete);
    assert_eq!(coincident.terminal_mst_length(), Some(&Real::zero()));
    assert_eq!(coincident.stretch, None);
    assert_eq!(coincident.excess_length, coincident.routed_length);
    for net in &coincident.nets {
        assert_eq!(net.terminal_mst_length(), Some(&Real::zero()));
        assert_eq!(net.stretch, None);
    }

    let tiny = small_metric_line(true);
    let mut ends = [tiny.start().clone(), tiny.end().clone()].into_iter();
    for terminal in &mut problem.terminals {
        if terminal.net == solution.routes[0].net {
            terminal.center = ends.next().unwrap();
        }
    }
    assert!(ends.next().is_none());
    let undecided = solution.quality_report(&problem);
    assert_eq!(undecided.status, RoutingQualityStatus::Unmeasurable);
    assert_eq!(undecided.terminal_mst_length(), None);
    assert_eq!(undecided.nets[0].terminal_mst_length(), None);
    assert_eq!(undecided.nets[1].terminal_mst_length(), Some(&Real::zero()));
    assert_eq!(undecided.routed_length, coincident.routed_length);
    assert_eq!(undecided.excess_length, None);
    assert_eq!(undecided.stretch, None);
    assert_eq!(
        undecided.issues,
        vec![RoutingQualityIssue::IndeterminateMetric(
            solution.routes[0].net.clone()
        )]
    );
}

/// A symbolic zero hides collinearity from strict region admission. Keep
/// the failed region admission and the affected member without publishing intent.
#[test]
fn phase_tuning_retains_board_admission_failure() {
    let (circuit, mut layout) = differential_fixture();
    install_differential_phase_tuning(&mut layout);
    layout.rules.length_tuning_patterns.clear();
    layout.rules.phase_tuning_groups.clear();
    layout.outline.cutouts.push(
        BoardContour::polygon(vec![
            p(2, 2),
            p(3, 3),
            Point2::new(4.into(), Real::from(4) + symbolic::symbolic_zero()),
        ])
        .unwrap(),
    );
    assert!(layout.validate(&circuit).is_valid());
    let source = layout
        .outline
        .boundary_geometry(hyperlimit::PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap_err();
    let policy = PhaseTuningSynthesisPolicy {
        target_length: Some(Real::from(10)),
        ..PhaseTuningSynthesisPolicy::new(
            PhaseTuningGroupId::new("bad-cutout").unwrap(),
            [NetId::new("A").unwrap(), NetId::new("B").unwrap()],
            Real::one(),
            Real::one(),
            2,
        )
    };
    let report = layout.synthesize_phase_tuning(&circuit, policy);
    assert_eq!(report.status, PhaseTuningSynthesisStatus::Rejected);
    assert!(report.group.is_none() && report.patterns.is_empty() && report.realization.is_none());
    assert_eq!(report.candidate_assemblies_considered, 0);
    assert!(source.is_policy_blocked(), "{source:?}");
    assert_eq!(
        report.issues,
        [PhaseTuningSynthesisIssue::BoardBoundary {
            net: NetId::new("A").unwrap(),
            source,
        }]
    );
}
