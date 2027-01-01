//! Check record order, exact model geometry and canonical serialization.

use super::*;

/// Round-trip two wires with different denominators and signed coordinates, then check
/// that import preserves trace order and identifiers.
#[test]
fn specctra_grid_route_text_round_trips_canonical_records() {
    let records = vec![
        SpecctraGridTraceRecord {
            net: NetId(7),
            layer: TraceLayer(3),
            start_x: 0,
            start_y: 10,
            end_x: 50,
            end_y: 10,
            width: 6,
            grid_denominator: 10,
        },
        SpecctraGridTraceRecord {
            net: NetId(8),
            layer: TraceLayer(4),
            start_x: -2,
            start_y: 3,
            end_x: 9,
            end_y: -11,
            width: 1,
            grid_denominator: 100,
        },
    ];

    let text = serialize_specctra_grid_trace_records(&records);
    let parsed = parse_specctra_grid_trace_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed, records);
    assert_eq!(route.traces().len(), 2);
    assert_eq!(route.traces()[0].net(), NetId(7));
    assert_eq!(route.traces()[1].layer(), TraceLayer(4));
    let second = route.traces()[1].swept();
    assert_eq!(second.centerline().start(), &pq(-2, 100, 3, 100));
    assert_eq!(second.centerline().end(), &pq(9, 100, -11, 100));
    assert_eq!(second.width(), &rq(1, 100));
}

/// A plated via at the wire endpoint keeps its layer span and intent when parsed and
/// imported beside the trace.
#[test]
fn specctra_grid_route_text_round_trips_vias_and_wires() {
    let wire = SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    };
    let via = SpecctraGridViaRecord {
        net: NetId(7),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 50,
        y: 10,
        land_diameter: 12,
        drill_diameter: 6,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: vec![wire],
        vias: vec![via],
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(parsed.vias, vec![via]);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.vias().len(), 1);
    assert_eq!(route.vias()[0].start_layer(), TraceLayer(0));
    assert_eq!(route.vias()[0].end_layer(), TraceLayer(3));
    assert_eq!(route.vias()[0].drill_intent(), ViaDrillIntent::Plated);
}

/// An east-to-north quarter turn on a half-unit grid must import as an arc of radius
/// five and width two with no straight trace.
#[test]
fn specctra_grid_arc_wire_round_trips_and_retains_exact_arc() {
    let arc = SpecctraGridArcWireRecord {
        net: NetId(9),
        layer: TraceLayer(2),
        center_x: 0,
        center_y: 0,
        start_x: 10,
        start_y: 0,
        end_x: 0,
        end_y: 10,
        radius: 10,
        direction: ArcDirection::Ccw,
        width: 4,
        grid_denominator: 2,
    };
    let text = serialize_specctra_grid_arc_wire_records(&[arc]);
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let exact = specctra_grid_arc_wire_record(arc, PredicatePolicy::STRICT).unwrap();
    let imported = import_specctra_arc_wire_record(&exact, PredicatePolicy::STRICT).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.arcs, vec![arc]);
    assert!(parsed.traces.is_empty());
    assert_eq!(exact.net, NetId(9));
    assert_eq!(exact.layer, TraceLayer(2));
    assert_eq!(exact.width, r(2));
    assert_eq!(exact.arc.center(), &p(0, 0));
    assert_eq!(exact.arc.radius(), &r(5));
    assert_eq!(exact.arc.start(), &p(5, 0));
    assert_eq!(exact.arc.end(), &p(0, 5));
    assert_eq!(
        imported.arc.facts().sweep_class,
        ExplicitArcSweepClass::LessThanHalfTurn
    );
    assert_eq!(route.arcs().len(), 1);
    assert_eq!(route.arcs()[0].width.value(), &r(2));
    assert!(route.traces().is_empty());
}

/// Keep a wire and its following arc separate through serialization and import. Verify
/// the center in model coordinates.
#[test]
fn specctra_grid_route_text_round_trips_mixed_arc_records() {
    let wire = SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    };
    let arc = SpecctraGridArcWireRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        center_x: 50,
        center_y: 20,
        start_x: 50,
        start_y: 10,
        end_x: 60,
        end_y: 20,
        radius: 10,
        direction: ArcDirection::Ccw,
        width: 6,
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: vec![wire],
        vias: Vec::new(),
        arcs: vec![arc],
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(parsed.arcs, vec![arc]);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.arcs().len(), 1);
    assert_eq!(route.arcs()[0].arc.center(), &p(5, 2));
    let wire = route.traces()[0].swept();
    assert_eq!(wire.centerline().end(), route.arcs()[0].arc.start());
    assert_eq!(route.arcs()[0].arc.end(), &p(6, 2));
    assert_eq!(wire.width(), &rq(3, 5));
    assert_eq!(route.arcs()[0].width.value(), wire.width());
}

/// Round-trip a scoped box, an unscoped disk and a concave orthogonal polygon. Check the
/// exact geometry after grid conversion and the dedicated serializer.
#[test]
fn specctra_grid_route_text_round_trips_retained_keepouts() {
    let rect = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(2)),
        shape: SpecctraGridKeepoutShape::Rect {
            min_x: -10,
            min_y: 0,
            max_x: 20,
            max_y: 30,
        },
        grid_denominator: 10,
    };
    let circle = SpecctraGridKeepoutRecord {
        layer: None,
        shape: SpecctraGridKeepoutShape::Circle {
            x: 25,
            y: 30,
            radius: 5,
        },
        grid_denominator: 10,
    };
    let polygon = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Polygon {
            vertices: vec![(0, 0), (60, 0), (60, 20), (20, 20), (20, 60), (0, 60)],
        },
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: Vec::new(),
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: vec![rect.clone(), circle.clone(), polygon.clone()],
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();

    assert_eq!(
        parsed.keepouts,
        vec![rect.clone(), circle.clone(), polygon.clone()]
    );
    let exact_rect = specctra_grid_keepout_record(rect.clone(), PredicatePolicy::STRICT).unwrap();
    let exact_circle =
        specctra_grid_keepout_record(circle.clone(), PredicatePolicy::STRICT).unwrap();
    let exact_polygon =
        specctra_grid_keepout_record(polygon.clone(), PredicatePolicy::STRICT).unwrap();
    assert_eq!(exact_rect.layer, Some(TraceLayer(2)));
    assert_eq!(
        exact_rect.keepout,
        MeanderKeepout::Rectangular(MeanderObstacle {
            min: pq(-10, 10, 0, 10),
            max: pq(20, 10, 30, 10),
        })
    );
    assert_eq!(
        exact_circle.keepout,
        MeanderKeepout::Circular {
            center: pq(25, 10, 30, 10),
            radius: rq(5, 10),
        }
    );
    assert_eq!(exact_polygon.layer, Some(TraceLayer(1)));
    assert_eq!(
        exact_polygon.keepout,
        MeanderKeepout::OrthogonalPolygon {
            vertices: vec![
                pq(0, 10, 0, 10),
                pq(60, 10, 0, 10),
                pq(60, 10, 20, 10),
                pq(20, 10, 20, 10),
                pq(20, 10, 60, 10),
                pq(0, 10, 60, 10),
            ],
        }
    );
    assert_eq!(
        import_specctra_keepout_record(&exact_circle),
        exact_circle.keepout
    );
    assert_eq!(
        import_specctra_keepout_record(&exact_polygon),
        exact_polygon.keepout
    );
    assert_eq!(
        serialize_specctra_grid_keepout_records(&[rect, circle, polygon]),
        text
    );
}

/// Retain a net-and-layer rule and a global rule in order. Convert their width and
/// clearance using each rule's own denominator.
#[test]
fn specctra_grid_route_text_round_trips_retained_route_rules() {
    let scoped = SpecctraGridRouteRuleRecord {
        net: Some(NetId(7)),
        layer: Some(TraceLayer(3)),
        clearance: 6,
        width: 8,
        grid_denominator: 10,
    };
    let global = SpecctraGridRouteRuleRecord {
        net: None,
        layer: None,
        clearance: 4,
        width: 5,
        grid_denominator: 20,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: Vec::new(),
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: vec![scoped, global],
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();

    assert_eq!(parsed.rules, vec![scoped, global]);
    let exact_scoped = specctra_grid_route_rule_record(scoped).unwrap();
    let exact_global = specctra_grid_route_rule_record(global).unwrap();
    assert_eq!(exact_scoped.net, Some(NetId(7)));
    assert_eq!(exact_scoped.layer, Some(TraceLayer(3)));
    assert_eq!(exact_scoped.clearance, rq(6, 10));
    assert_eq!(exact_scoped.width, rq(8, 10));
    assert_eq!(exact_global.net, None);
    assert_eq!(exact_global.layer, None);
    assert_eq!(exact_global.clearance, rq(4, 20));
    assert_eq!(exact_global.width, rq(5, 20));
    assert_eq!(
        serialize_specctra_grid_route_rule_records(&[scoped, global]),
        text
    );
}
