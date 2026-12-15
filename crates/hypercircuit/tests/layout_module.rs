//! Hierarchical layout placement, reflection, rule qualification and native replay.

#![cfg(feature = "layout")]

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, BoardSide, Circuit, CircuitId, CircuitInstance,
    CircuitInstanceId, CircuitLibrary, CircuitPort, ComponentId, CopperZone, DeviceModel,
    DeviceModelId, DeviceModelKind, EscapePolicy, EscapePolicyId, KeepoutId, KeepoutScope,
    LandPattern, LandPatternId, LayoutAssembly, LayoutCompositionError, LayoutModule,
    LayoutModuleId, LayoutModuleInstance, LayoutModuleValidationIssue, LayoutTransform,
    LengthTuningPattern, LengthTuningPatternId, LengthTuningSide, Net, NetClass, NetClassId, NetId,
    PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement, PcbRoute, PcbRouteSegment, PcbStackup,
    PcbVia, PlacementConstraint, PlacementConstraintId, PlacementConstraintKind, PlacementGroup,
    PlacementGroupId, Plating, PortDirection, PortId, Real, RouteConstraintRegion,
    RouteConstraintRegionId, RouteDirection, RouteId, RouteRuleRegion, RouteRuleRegionId,
    StackupLayer, StackupLayerKind, SubcircuitInstance, SubcircuitInstanceId,
    SubcircuitPortBinding, TransientPolicy, ViaId, ViaMaskIntent, ViaStyle, ViaStyleId, ZoneId,
};
use hyperlattice::Point2;
use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};

/// Build an integer point in the local or parent frame.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Define a child with one exported input, a local net and two named part instances.
fn child_circuit() -> Circuit {
    let input = NetId::new("IN").unwrap();
    let local = NetId::new("LOCAL").unwrap();
    let model = DeviceModelId::new("module-part").unwrap();
    Circuit::new(
        CircuitId::new("sensor-module").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: input.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: local,
        is_ground: false,
    })
    .with_port(CircuitPort {
        id: PortId::new("input").unwrap(),
        net: input,
        direction: PortDirection::Input,
        optional: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Custom("module-part".into()),
        pins: Vec::new(),
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("U1").unwrap(),
        component: ComponentId::new("U1").unwrap(),
        part: None,
        model: model.clone(),
        pins: Vec::new(),
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("U2").unwrap(),
        component: ComponentId::new("U2").unwrap(),
        part: None,
        model,
        pins: Vec::new(),
        parameters: Vec::new(),
    })
}

/// Bind two copies of the sensor module to the same bus in the root circuit.
fn hierarchy() -> CircuitLibrary {
    let bus = NetId::new("BUS").unwrap();
    let child = |id: &str| SubcircuitInstance {
        id: SubcircuitInstanceId::new(id).unwrap(),
        circuit: CircuitId::new("sensor-module").unwrap(),
        ports: vec![SubcircuitPortBinding {
            port: PortId::new("input").unwrap(),
            net: bus.clone(),
        }],
        parameter_overrides: Vec::new(),
    };
    let root = Circuit::new(
        CircuitId::new("hierarchical-board").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: bus.clone(),
        is_ground: false,
    })
    .with_subcircuit(child("sensor-a"))
    .with_subcircuit(child("sensor-b"));
    CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child_circuit()],
    }
}

/// Make the empty single-copper-layer parent that receives both module placements.
fn board() -> PcbLayout {
    PcbLayout {
        id: BoardId::new("module-board").unwrap(),
        outline: BoardOutline {
            exterior: vec![point(0, -5), point(30, -5), point(30, 10), point(0, 10)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(0)),
                thickness: Real::one(),
                material: Some("copper".into()),
            }],
        },
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    }
}

/// Define grouped placements, line, arc and Bézier routing, via, zone, keepout and local rule references.
fn module() -> LayoutModule {
    let local = NetId::new("LOCAL").unwrap();
    let pattern = LandPatternId::new("MODULE_PATTERN").unwrap();
    let arc = ExplicitCircularArc::new(
        point(2, 1),
        Real::one(),
        point(2, 0),
        point(3, 1),
        ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    LayoutModule {
        id: LayoutModuleId::new("sensor-layout").unwrap(),
        circuit: CircuitId::new("sensor-module").unwrap(),
        land_patterns: vec![LandPattern {
            id: pattern.clone(),
            pads: Vec::new(),
            pin_map: Vec::new(),
            graphics: Vec::new(),
            body: None,
            models: Vec::new(),
        }],
        placements: vec![
            PcbPlacement {
                instance: CircuitInstanceId::new("U1").unwrap(),
                land_pattern: pattern.clone(),
                position: point(1, 1),
                rotation_degrees: Real::zero(),
                side: BoardSide::Front,
            },
            PcbPlacement {
                instance: CircuitInstanceId::new("U2").unwrap(),
                land_pattern: pattern,
                position: point(2, 1),
                rotation_degrees: Real::zero(),
                side: BoardSide::Front,
            },
        ],
        placement_constraints: Vec::new(),
        placement_groups: vec![PlacementGroup {
            id: PlacementGroupId::new("analog-front-end").unwrap(),
            instances: vec![
                CircuitInstanceId::new("U1").unwrap(),
                CircuitInstanceId::new("U2").unwrap(),
            ],
            transform: LayoutTransform {
                position: point(2, 0),
                ..LayoutTransform::default()
            },
        }],
        routes: vec![PcbRoute {
            id: RouteId::new("local-route").unwrap(),
            net: local.clone(),
            layer: TraceLayer(0),
            width: Real::one(),
            segments: vec![
                PcbRouteSegment::Line(
                    LinePathSegment::new(
                        point(0, 0),
                        point(2, 0),
                        hyperlimit::PredicatePolicy::STRICT,
                    )
                    .expect("integer line endpoints are strictly orderable"),
                ),
                PcbRouteSegment::CircularArc(arc),
                PcbRouteSegment::CubicBezier(CubicBezier::new(
                    point(3, 1),
                    point(3, 2),
                    point(4, 1),
                    point(4, 0),
                )),
            ],
        }],
        vias: vec![PcbVia {
            id: ViaId::new("local-via").unwrap(),
            net: local.clone(),
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(0),
            center: point(4, 0),
            land_diameter: Real::one(),
            drill_diameter: (Real::one() / Real::from(2)).unwrap(),
            plating: Plating::Plated,
            mask: ViaMaskIntent::tented(),
        }],
        zones: vec![CopperZone::solid(
            ZoneId::new("local-zone").unwrap(),
            local.clone(),
            TraceLayer(0),
            vec![point(0, -1), point(5, -1), point(5, 3), point(0, 3)],
        )],
        keepouts: vec![PcbKeepout {
            id: KeepoutId::new("local-keepout").unwrap(),
            boundary: vec![point(1, 0), point(2, 0), point(2, 2), point(1, 2)],
            scope: KeepoutScope::Components,
        }],
        rules: PcbDesignRules {
            net_classes: vec![
                NetClass {
                    id: NetClassId::new("local-base").unwrap(),
                    parent: None,
                    nets: Vec::new(),
                    min_trace_width: Some(Real::one()),
                    preferred_trace_width: None,
                    min_clearance: Some(Real::one()),
                    preferred_via_land_diameter: Some(Real::one()),
                    preferred_via_drill_diameter: Some((Real::one() / Real::from(2)).unwrap()),
                    preferred_via_style: Some(ViaStyleId::new("local-via").unwrap()),
                    max_length: None,
                    max_via_count: Some(2),
                    target_impedance_ohms: None,
                    impedance_tolerance_ohms: None,
                    requires_reference_plane: false,
                },
                NetClass {
                    id: NetClassId::new("local-class").unwrap(),
                    parent: Some(NetClassId::new("local-base").unwrap()),
                    nets: vec![local],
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
                },
            ],
            via_styles: vec![ViaStyle {
                id: ViaStyleId::new("local-via").unwrap(),
                land_diameter: Real::one(),
                drill_diameter: (Real::one() / Real::from(2)).unwrap(),
                plating: Plating::Plated,
                mask: ViaMaskIntent::tented(),
                allowed_spans: Vec::new(),
            }],
            differential_pairs: Vec::new(),
            route_constraint_regions: vec![RouteConstraintRegion {
                id: RouteConstraintRegionId::new("local-channel").unwrap(),
                boundary: vec![point(0, -1), point(5, -1), point(5, 1), point(0, 1)],
                nets: vec![NetId::new("LOCAL").unwrap()],
                allowed_layers: vec![TraceLayer(0)],
                allowed_directions: vec![
                    RouteDirection::Horizontal,
                    RouteDirection::DiagonalRising,
                    RouteDirection::Arbitrary,
                ],
                allow_vias: false,
            }],
            route_rule_regions: vec![RouteRuleRegion {
                id: RouteRuleRegionId::new("local-width").unwrap(),
                boundary: vec![point(0, -1), point(3, -1), point(3, 2), point(0, 2)],
                nets: vec![NetId::new("LOCAL").unwrap()],
                min_trace_width: Some(Real::from(2)),
                min_clearance: None,
            }],
            escape_policies: vec![EscapePolicy {
                id: EscapePolicyId::new("u1-fanout").unwrap(),
                instances: vec![CircuitInstanceId::new("U1").unwrap()],
                nets: vec![NetId::new("LOCAL").unwrap()],
                max_distance: Real::one(),
                allowed_layers: vec![TraceLayer(0)],
                allowed_directions: vec![
                    RouteDirection::Horizontal,
                    RouteDirection::DiagonalFalling,
                    RouteDirection::Arbitrary,
                ],
                allow_vias: false,
            }],
            length_tuning_patterns: vec![LengthTuningPattern {
                id: LengthTuningPatternId::new("local-tuning").unwrap(),
                net: NetId::new("LOCAL").unwrap(),
                route: Some(RouteId::new("local-route").unwrap()),
                region: vec![point(0, -1), point(5, -1), point(5, 3), point(0, 3)],
                target_length: Real::from(12),
                tolerance: Real::zero(),
                amplitude: Real::one(),
                pitch: Real::one(),
                maximum_cycles: 2,
                side: LengthTuningSide::Left,
            }],
            phase_tuning_groups: Vec::new(),
        },
    }
}

/// Place one reflected copy at (20, 0) and a second copy at the origin.
fn assembly() -> LayoutAssembly {
    LayoutAssembly {
        board: board(),
        modules: vec![module()],
        instances: vec![
            LayoutModuleInstance {
                hierarchy_path: vec![SubcircuitInstanceId::new("sensor-a").unwrap()],
                module: LayoutModuleId::new("sensor-layout").unwrap(),
                transform: LayoutTransform {
                    position: point(20, 0),
                    rotation_degrees: Real::zero(),
                    side: BoardSide::Back,
                },
            },
            LayoutModuleInstance {
                hierarchy_path: vec![SubcircuitInstanceId::new("sensor-b").unwrap()],
                module: LayoutModuleId::new("sensor-layout").unwrap(),
                transform: LayoutTransform::default(),
            },
        ],
    }
}

/// Check qualified identities, rule inheritance, reflection, arc direction and route lowering.
/// The geometry-feature witness materializes the retained line portion with zones removed.
#[test]
fn reusable_layout_modules_compose_to_flat_hyperpath_ready_intent() {
    let report = assembly().compose(&hierarchy()).unwrap();
    assert_eq!(report.modules.len(), 2);
    assert_eq!(
        report.modules[0].placement_groups[0].as_str(),
        "sensor-a/analog-front-end"
    );
    assert_eq!(report.layout.land_patterns.len(), 2);
    assert_eq!(report.layout.placements.len(), 4);
    assert_eq!(report.layout.routes.len(), 2);
    assert_eq!(report.layout.vias.len(), 2);
    assert_eq!(report.layout.zones.len(), 2);
    assert_eq!(report.layout.keepouts.len(), 2);
    assert_eq!(report.layout.rules.net_classes.len(), 4);
    assert_eq!(report.layout.rules.via_styles.len(), 2);
    assert_eq!(report.layout.rules.route_constraint_regions.len(), 2);
    assert_eq!(report.layout.rules.route_rule_regions.len(), 2);
    assert_eq!(report.layout.rules.escape_policies.len(), 2);
    assert_eq!(report.layout.rules.length_tuning_patterns.len(), 2);
    assert!(report.layout.validate(&report.circuit).is_valid());
    assert_eq!(
        report.layout.rules.via_styles[0].id.as_str(),
        "sensor-a/local-via"
    );
    let class = report
        .layout
        .rules
        .net_classes
        .iter()
        .find(|class| class.id.as_str() == "sensor-a/local-class")
        .unwrap();
    assert_eq!(
        class.parent.as_ref().unwrap().as_str(),
        "sensor-a/local-base"
    );
    let resolved = report.layout.rules.resolve_net_classes().unwrap();
    let class = resolved
        .iter()
        .find(|class| class.id.as_str() == "sensor-a/local-class")
        .unwrap();
    assert_eq!(
        class.preferred_via_style.as_ref().unwrap().as_str(),
        "sensor-a/local-via"
    );
    assert_eq!(class.max_via_count, Some(2));

    let first = &report.layout.placements[0];
    assert_eq!(first.instance.as_str(), "sensor-a/U1");
    assert_eq!(first.land_pattern.as_str(), "sensor-a/MODULE_PATTERN");
    assert_eq!(first.position, point(17, 1));
    assert_eq!(first.side, BoardSide::Back);
    assert_eq!(report.layout.placements[1].position, point(16, 1));
    assert_eq!(report.layout.placements[2].position, point(3, 1));

    let route = &report.layout.routes[0];
    assert_eq!(route.id.as_str(), "sensor-a/local-route");
    assert_eq!(route.net.as_str(), "sensor-a/LOCAL");
    assert_eq!(route.segments[0].start(), &point(20, 0));
    assert_eq!(route.segments[0].end(), &point(18, 0));
    let PcbRouteSegment::CircularArc(arc) = &route.segments[1] else {
        panic!("second segment must remain a circular arc");
    };
    assert_eq!(arc.direction(), ArcDirection::Cw);
    assert_eq!(route.segments[2].end(), &point(16, 0));
    assert!(route.to_hyperpath(hyperpath::NetId(1)).is_ok());
    let region = &report.layout.rules.route_constraint_regions[0];
    assert_eq!(region.id.as_str(), "sensor-a/local-channel");
    assert_eq!(region.nets[0].as_str(), "sensor-a/LOCAL");
    assert_eq!(
        region.allowed_directions,
        vec![
            RouteDirection::Horizontal,
            RouteDirection::DiagonalFalling,
            RouteDirection::Arbitrary,
        ]
    );
    let rule_region = &report.layout.rules.route_rule_regions[0];
    assert_eq!(rule_region.id.as_str(), "sensor-a/local-width");
    assert_eq!(rule_region.nets[0].as_str(), "sensor-a/LOCAL");
    assert_eq!(rule_region.boundary[0], point(20, -1));
    let escape = &report.layout.rules.escape_policies[0];
    assert_eq!(escape.id.as_str(), "sensor-a/u1-fanout");
    assert_eq!(escape.instances[0].as_str(), "sensor-a/U1");
    assert_eq!(
        escape.allowed_directions,
        vec![
            RouteDirection::Horizontal,
            RouteDirection::DiagonalRising,
            RouteDirection::Arbitrary,
        ]
    );
    let tuning = &report.layout.rules.length_tuning_patterns[0];
    assert_eq!(tuning.id.as_str(), "sensor-a/local-tuning");
    assert_eq!(
        tuning.route.as_ref().unwrap().as_str(),
        "sensor-a/local-route"
    );
    assert_eq!(tuning.side, LengthTuningSide::Right);

    #[cfg(feature = "geometry")]
    {
        let mut materialization_fixture = report.layout.clone();
        for route in &mut materialization_fixture.routes {
            route.segments.truncate(1);
        }
        materialization_fixture.zones.clear();
        let materialized = materialization_fixture
            .materialize(
                &report.circuit,
                &hypercircuit::MaterializationContext::STRICT,
                hypercircuit::MaterializationOptions::default(),
            )
            .unwrap();
        assert!(materialized.copper_features.iter().any(|feature| {
            feature.source == "route:sensor-a/local-route"
                && feature
                    .net
                    .as_ref()
                    .is_some_and(|net| net.as_str() == "sensor-a/LOCAL")
        }));
    }
}

/// Require typed rejections for an unknown grouped placement, side conflict and duplicate or missing hierarchy path.
#[test]
fn module_validation_and_scope_binding_fail_before_partial_composition() {
    let circuits = hierarchy();
    let mut invalid_group = assembly();
    invalid_group.modules[0].placement_groups[0]
        .instances
        .push(CircuitInstanceId::new("missing").unwrap());
    assert!(matches!(
        invalid_group.compose(&circuits),
        Err(LayoutCompositionError::InvalidModule { issues, .. })
            if issues.iter().any(|issue| matches!(
                issue,
                LayoutModuleValidationIssue::UnknownGroupedPlacement { .. }
            ))
    ));

    let mut unsatisfied_constraint = assembly();
    unsatisfied_constraint.modules[0]
        .placement_constraints
        .push(PlacementConstraint {
            id: PlacementConstraintId::new("back-only").unwrap(),
            kind: PlacementConstraintKind::AllowedSides {
                instance: CircuitInstanceId::new("U1").unwrap(),
                sides: vec![BoardSide::Back],
            },
        });
    assert!(matches!(
        unsatisfied_constraint.compose(&circuits),
        Err(LayoutCompositionError::InvalidModule { issues, .. })
            if issues.iter().any(|issue| matches!(
                issue,
                LayoutModuleValidationIssue::UnsatisfiedPlacementConstraints(_)
            ))
    ));

    let mut duplicate = assembly();
    duplicate.instances[1].hierarchy_path = vec![SubcircuitInstanceId::new("sensor-a").unwrap()];
    assert!(matches!(
        duplicate.compose(&circuits),
        Err(LayoutCompositionError::DuplicateHierarchyPath(_))
    ));

    let mut missing = assembly();
    missing.instances[0].hierarchy_path = vec![SubcircuitInstanceId::new("absent").unwrap()];
    assert!(matches!(
        missing.compose(&circuits),
        Err(LayoutCompositionError::UnknownHierarchyPath(_))
    ));
}

#[cfg(feature = "interchange")]
/// Re-import the complete native layout assembly and compose both hierarchical children.
#[test]
fn reusable_layout_assembly_round_trips_before_composition() {
    let assembly = assembly();
    let json = serde_json::to_string_pretty(&assembly).unwrap();
    let decoded = serde_json::from_str::<LayoutAssembly>(&json).unwrap();
    assert_eq!(decoded, assembly);
    assert!(decoded.compose(&hierarchy()).is_ok());
}

/// Require electrical and layout paths to use the same unambiguous escaped segments.
#[test]
fn escaped_module_path_binds_the_original_instance() {
    let mut library = hierarchy();
    let id = SubcircuitInstanceId::new("sensor/%2F").unwrap();
    library.circuits[0].subcircuits[0].id = id.clone();
    let mut design = assembly();
    design.instances[0].hierarchy_path = vec![id];
    let report = design.compose(&library).unwrap();
    assert!(report.layout.validate(&report.circuit).is_valid());
    assert_eq!(
        report.modules[0].placement_groups[0].as_str(),
        "sensor%2F%252F/analog-front-end"
    );
    assert!(
        report.circuit.instances[0]
            .id
            .as_str()
            .starts_with("sensor%2F%252F/")
    );
}

/// Use the fixture's front conductor plus the supplied board order.
/// The local span 0..=1 reaches the first two layers in the ordinary case.
fn multilayer(indices: &[u16]) -> LayoutAssembly {
    let mut design = assembly();
    let layers = &mut design.board.stackup.layers;
    for &id in indices {
        layers.push(StackupLayer {
            name: format!("copper-{id}"),
            kind: StackupLayerKind::Conductor(TraceLayer(id)),
            thickness: Real::one(),
            material: None,
        });
    }
    let m = &mut design.modules[0];
    let mask = ViaMaskIntent {
        front: hypercircuit::ViaMaskDisposition::Open {
            margin: Real::one(),
        },
        back: hypercircuit::ViaMaskDisposition::Tented,
    };
    m.vias[0].end_layer = TraceLayer(1);
    m.vias[0].mask = mask.clone();
    m.rules.via_styles[0].mask = mask.clone();
    m.rules.via_styles[0]
        .allowed_spans
        .push(hypercircuit::ViaStyleSpan {
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(1),
        });
    m.zones[0].stitching = Some(hypercircuit::CopperZoneStitchingPolicy {
        pitch: Real::from(2),
        edge_clearance: Real::zero(),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(1),
        land_diameter: Real::one(),
        drill_diameter: (Real::one() / Real::from(2)).unwrap(),
        mask,
        maximum_vias: 4,
        maximum_candidates: None,
    });
    m.keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(0), TraceLayer(1)]);
    design
}

/// In a four-conductor stack a rear module must put its local front
/// copper on layer 3 and its blind via on 2..=3, with the mask reversed.
#[test]
fn reflected_copper_and_policies_follow_the_mounted_face() {
    let design = multilayer(&[1, 2, 3]);
    let report = design.compose(&hierarchy()).unwrap();
    let layout = &report.layout;
    for (index, outer, start, end) in [
        (0, TraceLayer(3), TraceLayer(2), TraceLayer(3)),
        (1, TraceLayer(0), TraceLayer(0), TraceLayer(1)),
    ] {
        assert_eq!(layout.routes[index].layer, outer);
        assert_eq!(layout.zones[index].layer, outer);
        let via = &layout.vias[index];
        let grid = layout.zones[index].stitching.as_ref().unwrap();
        let style = &layout.rules.via_styles[index];
        let span = &style.allowed_spans[0];
        let mut mask = design.modules[0].vias[0].mask.clone();
        if index == 0 {
            std::mem::swap(&mut mask.front, &mut mask.back);
        }
        for (first, last, actual) in [
            (via.start_layer, via.end_layer, &via.mask),
            (grid.start_layer, grid.end_layer, &grid.mask),
            (span.start_layer, span.end_layer, &style.mask),
        ] {
            assert_eq!((first, last), (start, end));
            assert_eq!(actual, &mask);
        }
        assert_eq!(
            layout.rules.route_constraint_regions[index].allowed_layers,
            [outer]
        );
        assert_eq!(layout.rules.escape_policies[index].allowed_layers, [outer]);
        let other = if index == 0 { start } else { end };
        assert_eq!(
            layout.keepouts[index].scope,
            KeepoutScope::Copper(vec![outer, other])
        );
        let copper = layout.routes[index]
            .to_hyperpath(hyperpath::NetId(1))
            .unwrap();
        assert_eq!(copper.traces()[0].layer(), outer);
    }
}

/// Reflection on [0, 1, 7] sends the two lands to 7 and 1.
/// An ordinary inclusive span cannot preserve this selection.
#[test]
fn disconnected_reflected_via_span_cannot_be_published() {
    let design = multilayer(&[1, 7]);
    assert_eq!(
        design.compose(&hierarchy()).unwrap_err(),
        LayoutCompositionError::DisconnectedLayerSpan {
            module: design.modules[0].id.clone(),
            start: TraceLayer(0),
            end: TraceLayer(1)
        }
    );
}

/// Hatch axes rotate with their polygon. Mirroring local X reverses
/// the stripe angle before adding the parent rotation.
#[test]
fn hatched_zone_retains_the_transformed_stripe_direction() {
    let mut design = assembly();
    design.modules[0].zones[0].fill = hypercircuit::CopperZoneFill::Hatched {
        line_width: Real::one(),
        gap: Real::one(),
        angle_degrees: Real::from(20),
    };
    for instance in &mut design.instances {
        instance.transform.rotation_degrees = Real::from(90);
    }
    let report = design.compose(&hierarchy()).unwrap();
    for (zone, expected) in report.layout.zones.iter().zip([70, 110]) {
        let hypercircuit::CopperZoneFill::Hatched { angle_degrees, .. } = &zone.fill else {
            panic!("missing hatch")
        };
        assert_eq!(*angle_degrees, Real::from(expected));
    }
}

/// An arbitrary-only selection excludes all four named axes. A 30°
/// rotation changes which axes are excluded, so retaining it is wrong.
#[test]
fn arbitrary_direction_is_a_complement_not_a_wildcard() {
    let mut design = assembly();
    let m = &mut design.modules[0];
    m.routes.clear();
    m.rules.length_tuning_patterns.clear();
    m.rules.escape_policies.clear();
    m.rules.route_constraint_regions[0].allowed_directions = vec![RouteDirection::Arbitrary];
    design.instances[0].transform.rotation_degrees = Real::from(30);
    assert!(
        matches!(design.compose(&hierarchy()),Err(LayoutCompositionError::RoutingConstraintTransform(key)) if key=="sensor-a/local-channel")
    );
}

/// Share the undecidable trigonometric identity used by other circuit predicates.
#[path = "support/symbolic.rs"]
mod symbolic;

/// Refusal to order the rotated line endpoints retains the route and segment.
/// Removing the route exposes the independent direction predicate and its receipt.
#[test]
fn transform_failures_keep_the_original_decision_and_allow_retry() {
    use hyperlimit::{PredicateOutcome, PredicatePolicy, classify_real_sign};
    let mut design = assembly();
    let angle = symbolic::symbolic_zero();
    design.instances[0].transform.rotation_degrees = angle.clone();
    let error = design.compose(&hierarchy()).unwrap_err();
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<hyperpath::LinePathSegmentError>(),
        Some(&hyperpath::LinePathSegmentError::PredicateUnresolved)
    );
    assert_eq!(
        error,
        LayoutCompositionError::LineTransform {
            route: RouteId::new("sensor-a/local-route").unwrap(),
            segment: 0,
            source: hyperpath::LinePathSegmentError::PredicateUnresolved
        }
    );
    design.modules[0].routes.clear();
    design.modules[0].rules.length_tuning_patterns.clear();
    let PredicateOutcome::Unknown { needed, stage } =
        classify_real_sign(&angle.to_radians().sin(), PredicatePolicy::STRICT)
    else {
        panic!("expected an undecided sine")
    };
    assert_eq!(
        design.compose(&hierarchy()).unwrap_err(),
        LayoutCompositionError::UndecidedDirection {
            constraint: "sensor-a/local-channel".into(),
            needed,
            stage
        }
    );
    design.instances[0].transform.rotation_degrees = Real::from(45);
    let report = design.compose(&hierarchy()).unwrap();
    assert_eq!(
        report.layout.rules.route_constraint_regions[0].allowed_directions,
        [
            RouteDirection::Horizontal,
            RouteDirection::DiagonalRising,
            RouteDirection::Arbitrary
        ]
    );
    assert_eq!(
        report.layout.rules.escape_policies[0].allowed_directions,
        [
            RouteDirection::Vertical,
            RouteDirection::DiagonalRising,
            RouteDirection::Arbitrary
        ]
    );
}

/// A qualified full turn may require a terminal incidence decision.
/// Strict reconstruction must preserve the underlying refusal.
#[test]
fn transformed_arc_cannot_promote_qualified_endpoint_evidence() {
    let zero = (Real::pi() * Real::e()).ln().unwrap()
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let arc = ExplicitCircularArc::new(
        point(0, 0),
        Real::from(5),
        point(3, 4),
        Point2::new(Real::from(3) + zero, Real::from(4)),
        ArcDirection::Cw,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert!(!arc.facts().has_certified_endpoints());
    let mut design = assembly();
    design.modules[0].routes[0].segments = vec![PcbRouteSegment::CircularArc(arc)];
    let error = design.compose(&hierarchy()).unwrap_err();
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<hyperpath::CircularArcError>(),
        Some(&hyperpath::CircularArcError::PredicateUnresolved)
    );
    assert_eq!(
        error,
        LayoutCompositionError::ArcTransform {
            route: RouteId::new("sensor-a/local-route").unwrap(),
            segment: 0,
            source: hyperpath::CircularArcError::PredicateUnresolved
        }
    );
}

/// A complete set of directions stays complete at every angle.
/// A sparse mid-stack conductor remains fixed under reflection.
#[test]
fn unrestricted_directions_and_sparse_layers_are_preserved() {
    use RouteDirection::*;
    let mut design = multilayer(&[1, 7]);
    let m = &mut design.modules[0];
    m.vias.clear();
    m.rules.via_styles[0].allowed_spans.clear();
    m.zones[0].stitching = None;
    m.rules.length_tuning_patterns.clear();
    m.routes.clear();
    let all = vec![
        Horizontal,
        Vertical,
        DiagonalRising,
        DiagonalFalling,
        Arbitrary,
    ];
    m.rules.route_constraint_regions[0].allowed_directions = all.clone();
    m.rules.escape_policies[0].allowed_directions = all.clone();
    design.instances[0].transform.rotation_degrees = Real::from(30);
    let flat = design.compose(&hierarchy()).unwrap().layout;
    assert_eq!(
        flat.rules.route_constraint_regions[0].allowed_directions,
        all
    );
    assert_eq!(flat.rules.escape_policies[0].allowed_directions, all);
    assert_eq!(flat.zones[0].layer, TraceLayer(7));
    assert_eq!(
        flat.keepouts[0].scope,
        KeepoutScope::Copper(vec![TraceLayer(7), TraceLayer(1)])
    );
    design.modules[0].keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(4)]);
    assert_eq!(
        design.compose(&hierarchy()).unwrap_err(),
        LayoutCompositionError::UnknownModuleLayer {
            module: design.modules[0].id.clone(),
            layer: TraceLayer(4)
        }
    );
}

/// A reflected interval can have different extreme IDs from its mapped
/// endpoints. Check all lands and reimport the original local intent.
#[cfg(feature = "interchange")]
#[test]
fn replay_permuted_stack_reflects_interior_lands() {
    let mut design = multilayer(&[1, 2, 4, 3, 5]);
    let m = &mut design.modules[0];
    m.vias[0].end_layer = TraceLayer(2);
    m.rules.via_styles[0].allowed_spans[0].end_layer = TraceLayer(2);
    m.zones[0].stitching.as_mut().unwrap().end_layer = TraceLayer(2);
    let decoded: LayoutAssembly =
        serde_json::from_str(&serde_json::to_string(&design).unwrap()).unwrap();
    let report = decoded.compose(&hierarchy()).unwrap();
    let via = &report.layout.vias[0];
    assert_eq!(
        (via.start_layer, via.end_layer),
        (TraceLayer(3), TraceLayer(5))
    );
    let doc = hypercircuit::SemanticDocument::new(report.circuit, None)
        .unwrap()
        .with_pcb(report.layout)
        .unwrap();
    assert_eq!(
        hypercircuit::SemanticDocument::from_json(&doc.to_json_pretty().unwrap()).unwrap(),
        doc
    );
}
