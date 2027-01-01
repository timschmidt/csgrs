//! Grid records, exact lifts and scoped rule audits.

use super::{Cases, p, r, rq};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, MeanderKeepout, NetId, SpecctraGridArcWireRecord, SpecctraGridKeepoutRecord,
    SpecctraGridKeepoutShape, SpecctraGridTraceRecord, SpecctraGridViaRecord, SpecctraLayerAlias,
    SpecctraNetAlias, TraceLayer, ViaDrillIntent, import_specctra_trace_record,
    import_specctra_via_record, parse_specctra_grid_route_records,
    parse_specctra_grid_trace_records, serialize_specctra_grid_arc_wire_records,
    serialize_specctra_grid_keepout_records, serialize_specctra_grid_route_records,
    serialize_specctra_grid_trace_records, serialize_specctra_grid_via_records,
    specctra_grid_arc_wire_record, specctra_grid_keepout_record, specctra_grid_trace_record,
    specctra_grid_via_record,
};

/// Parse single and batched records, including a quoted session envelope.
/// Verify the effects of grid scaling and the active width and spacing rules.
pub(super) fn register(c: &mut impl Cases) {
    let route_record = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    c.fallible(
        "specctra_trace_record_exact_import",
        || import_specctra_trace_record(&route_record, PredicatePolicy::STRICT),
        |v| assert_eq!(v.swept().width(), &rq(4, 5)),
    );

    let via_record = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(3),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 1000,
        y: 0,
        land_diameter: 24,
        drill_diameter: 10,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    })
    .unwrap();
    c.fallible(
        "specctra_via_record_exact_import",
        || import_specctra_via_record(&via_record, PredicatePolicy::STRICT),
        |v| assert_eq!(v.drill_diameter(), Some(&r(1))),
    );

    let route_text = serialize_specctra_grid_trace_records(&[SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    }]);
    c.fallible(
        "specctra_grid_route_text_parse",
        || parse_specctra_grid_trace_records(&route_text),
        |v| {
            assert_eq!(v.len(), 1);
            assert_eq!(v[0].end_x, 1000);
            assert_eq!(v[0].grid_denominator, 10)
        },
    );

    let route_batch = (0..256)
        .map(|index| SpecctraGridTraceRecord {
            net: NetId(index % 16),
            layer: TraceLayer((index % 4) as u16),
            start_x: i64::from(index) * 10,
            start_y: i64::from(index % 8) * 10,
            end_x: i64::from(index + 1) * 10,
            end_y: i64::from(index % 8) * 10,
            width: 8,
            grid_denominator: 10,
        })
        .collect::<Vec<_>>();
    let route_batch_text = serialize_specctra_grid_trace_records(&route_batch);
    c.fallible(
        "specctra_grid_route_text_parse_256",
        || parse_specctra_grid_trace_records(&route_batch_text),
        |v| assert_eq!(*v, route_batch),
    );

    let via_record_text = SpecctraGridViaRecord {
        net: NetId(3),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 1000,
        y: 0,
        land_diameter: 24,
        drill_diameter: 10,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    };
    let via_text = serialize_specctra_grid_via_records(&[via_record_text]);
    c.fallible(
        "specctra_grid_via_text_parse",
        || parse_specctra_grid_route_records(&via_text),
        |v| assert_eq!(v.vias, [via_record_text]),
    );

    let arc_record_text = SpecctraGridArcWireRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        center_x: 1000,
        center_y: 500,
        start_x: 1000,
        start_y: 0,
        end_x: 1500,
        end_y: 500,
        radius: 500,
        direction: ArcDirection::Ccw,
        width: 8,
        grid_denominator: 10,
    };
    let arc_text = serialize_specctra_grid_arc_wire_records(&[arc_record_text]);
    c.fallible(
        "specctra_grid_arc_wire_text_parse",
        || parse_specctra_grid_route_records(&arc_text),
        |v| assert_eq!(v.arcs, [arc_record_text]),
    );
    c.fallible(
        "specctra_grid_arc_wire_exact_lift",
        || specctra_grid_arc_wire_record(arc_record_text, PredicatePolicy::STRICT),
        |v| {
            assert_eq!(v.arc.radius(), &r(50));
            assert_eq!(v.width, rq(4, 5))
        },
    );

    let mixed_records = hyperpath::SpecctraGridRouteRecords {
        net_aliases: vec![SpecctraNetAlias {
            net: NetId(3),
            name: "CLK_P".to_owned(),
        }],
        layer_aliases: vec![SpecctraLayerAlias {
            layer: TraceLayer(1),
            name: "F_Cu".to_owned(),
        }],
        traces: vec![SpecctraGridTraceRecord {
            net: NetId(3),
            layer: TraceLayer(1),
            start_x: 0,
            start_y: 0,
            end_x: 1000,
            end_y: 0,
            width: 8,
            grid_denominator: 10,
        }],
        vias: vec![via_record_text],
        arcs: vec![arc_record_text],
        keepouts: vec![SpecctraGridKeepoutRecord {
            layer: Some(TraceLayer(1)),
            shape: SpecctraGridKeepoutShape::Polygon {
                vertices: vec![
                    (400, 100),
                    (700, 100),
                    (700, 200),
                    (550, 200),
                    (550, 350),
                    (400, 350),
                ],
            },
            grid_denominator: 10,
        }],
        rules: vec![hyperpath::SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        }],
    };
    let mixed_text = serialize_specctra_grid_route_records(&mixed_records);
    c.fallible(
        "specctra_grid_mixed_route_text_parse",
        || parse_specctra_grid_route_records(&mixed_text),
        |v| assert_eq!(v, &mixed_records),
    );

    let keepout_text = serialize_specctra_grid_keepout_records(&[SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Rect {
            min_x: -100,
            min_y: -50,
            max_x: 100,
            max_y: 50,
        },
        grid_denominator: 10,
    }]);
    c.fallible(
        "specctra_grid_keepout_text_parse",
        || parse_specctra_grid_route_records(&keepout_text),
        |v| {
            assert_eq!(v.keepouts.len(), 1);
            assert!(matches!(
                v.keepouts[0].shape,
                SpecctraGridKeepoutShape::Rect {
                    min_x: -100,
                    min_y: -50,
                    max_x: 100,
                    max_y: 50
                }
            ))
        },
    );

    let exact_keepout = SpecctraGridKeepoutRecord {
        layer: None,
        shape: SpecctraGridKeepoutShape::Circle {
            x: 100,
            y: 200,
            radius: 50,
        },
        grid_denominator: 10,
    };
    c.fallible("specctra_grid_keepout_exact_lift", || specctra_grid_keepout_record(exact_keepout.clone(), PredicatePolicy::STRICT), |v| { assert!(matches!(&v.keepout, MeanderKeepout::Circular {center,radius} if *center==p(10,20) && *radius==r(5))) });

    let route_rule_text = hyperpath::serialize_specctra_grid_route_rule_records(&[
        hyperpath::SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        },
    ]);
    c.fallible(
        "specctra_grid_route_rule_text_parse",
        || parse_specctra_grid_route_records(&route_rule_text),
        |v| {
            assert_eq!(v.rules.len(), 1);
            assert_eq!(v.rules[0].clearance, 6);
            assert_eq!(v.rules[0].width, 8)
        },
    );

    let route_rule_record = hyperpath::SpecctraGridRouteRuleRecord {
        net: Some(NetId(3)),
        layer: Some(TraceLayer(1)),
        clearance: 6,
        width: 8,
        grid_denominator: 10,
    };
    c.fallible(
        "specctra_grid_route_rule_exact_lift",
        || hyperpath::specctra_grid_route_rule_record(route_rule_record),
        |v| {
            assert_eq!(v.clearance, rq(3, 5));
            assert_eq!(v.width, rq(4, 5))
        },
    );

    let audited_trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let audited_rule = hyperpath::specctra_grid_route_rule_record(route_rule_record).unwrap();
    c.fallible(
        "specctra_route_rule_width_audit",
        || {
            hyperpath::audit_specctra_route_rule_widths(
                std::slice::from_ref(&audited_trace),
                &[],
                std::slice::from_ref(&audited_rule),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.items().len(), 1);
            assert!(v.all_widths_certified())
        },
    );

    let audited_second_trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(4),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 100,
        end_x: 1000,
        end_y: 100,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let audited_clearance_rule =
        hyperpath::specctra_grid_route_rule_record(hyperpath::SpecctraGridRouteRuleRecord {
            net: None,
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        })
        .unwrap();
    c.fallible(
        "specctra_trace_rule_clearance_audit",
        || {
            hyperpath::audit_specctra_trace_rule_clearances(
                &[audited_trace.clone(), audited_second_trace.clone()],
                std::slice::from_ref(&audited_clearance_rule),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.pairs().len(), 1);
            assert!(v.all_clearances_certified())
        },
    );

    let exact_polygon_keepout = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Polygon {
            vertices: vec![(0, 0), (60, 0), (60, 20), (20, 20), (20, 60), (0, 60)],
        },
        grid_denominator: 10,
    };
    c.fallible("specctra_grid_polygon_keepout_exact_lift", || {
            specctra_grid_keepout_record(exact_polygon_keepout.clone(), PredicatePolicy::STRICT)
        }, |v| { assert!(matches!(&v.keepout, MeanderKeepout::OrthogonalPolygon {vertices} if vertices.len()==6 && vertices[3]==p(2,2))) });

    let envelope_path_text = concat!(
        "(session \"bench board\"",
        " (metadata (ignored yes))",
        " (routes",
        "  (net 3 \"CLK P\")",
        "  (layer 1 \"F.Cu signal\")",
        "  (wire (net 3) (path 1 8 0 0 1000 0 1000 500 1500 500) (grid 10))",
        "  (via (net 3) (layers 0 3) (at 1000 0) (land 24) (drill 10) (intent plated) (grid 10))))",
    );
    c.fallible(
        "specctra_envelope_path_route_text_parse",
        || parse_specctra_grid_route_records(envelope_path_text),
        |v| {
            assert_eq!(v.traces.len(), 3);
            assert_eq!(v.vias, [via_record_text]);
            assert_eq!(v.net_aliases[0].name, "CLK P");
            assert_eq!(v.layer_aliases[0].name, "F.Cu signal")
        },
    );
}
