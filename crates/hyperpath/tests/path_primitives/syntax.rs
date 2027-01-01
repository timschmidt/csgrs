//! Check alias tables, session envelopes, path expansion and malformed records.

use super::*;

/// Preserve net and layer names beside the integer wire record. Import must retain the
/// numeric net even with an alias.
#[test]
fn specctra_grid_route_text_round_trips_net_aliases() {
    let alias = SpecctraNetAlias {
        net: NetId(7),
        name: "USB_DP".to_owned(),
    };
    let layer_alias = SpecctraLayerAlias {
        layer: TraceLayer(3),
        name: "F_Cu".to_owned(),
    };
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
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: vec![alias.clone()],
        layer_aliases: vec![layer_alias.clone()],
        traces: vec![wire],
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.net_aliases, vec![alias]);
    assert_eq!(parsed.layer_aliases, vec![layer_alias]);
    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(route.traces()[0].net(), NetId(7));
}

/// Read quoted aliases and a nonplated via under nested session metadata. Ignore
/// comments and unrelated placement data and reparse the retained records.
#[test]
fn specctra_grid_route_text_parses_quoted_aliases_comments_and_envelopes() {
    let input = r#"
        (session "demo board"
          ; unrelated DSN/SES metadata must not affect retained route objects
          (placement (component U1 (at 10 20)))
          (autoroute
            (routes
              (net 7 "USB DP")
              (layer 3 "F.Cu signal")
              (wire (net 7) (layer 3) (start 0 10) (end 50 10) (width 6) (grid 10))
              (via (net 7) (layers 0 3) (at 50 10) (land 12) (drill 6)
                   (intent nonplated) (grid 10)))))"#;

    let parsed = parse_specctra_grid_route_records(input).unwrap();
    let route = import_specctra_text_route(input, PredicatePolicy::STRICT).unwrap();
    let serialized = serialize_specctra_grid_route_records(&parsed);
    let reparsed = parse_specctra_grid_route_records(&serialized).unwrap();

    assert_eq!(
        parsed.net_aliases,
        vec![SpecctraNetAlias {
            net: NetId(7),
            name: "USB DP".to_owned()
        }]
    );
    assert_eq!(
        parsed.layer_aliases,
        vec![SpecctraLayerAlias {
            layer: TraceLayer(3),
            name: "F.Cu signal".to_owned()
        }]
    );
    assert_eq!(parsed.traces.len(), 1);
    assert_eq!(parsed.vias.len(), 1);
    assert!(parsed.arcs.is_empty());
    assert_eq!(parsed.vias[0].drill_intent, ViaDrillIntent::NonPlated);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.vias().len(), 1);
    assert!(route.arcs().is_empty());
    assert_eq!(reparsed, parsed);
}

/// Lower four path vertices into three directed wires sharing net, layer, width and
/// grid. Confirm a physical width of two after import.
#[test]
fn specctra_path_wire_lowers_to_exact_consecutive_segments() {
    let text = "(pcb \"board\" (library ignored) (routes \
        (wire (net 3) (path 2 8 0 0 10 0 10 10 -5 10) (grid 4))))";
    let parsed = parse_specctra_grid_route_records(text).unwrap();
    let route = import_specctra_text_route(text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        parsed.traces,
        vec![
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 0,
                start_y: 0,
                end_x: 10,
                end_y: 0,
                width: 8,
                grid_denominator: 4,
            },
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 10,
                start_y: 0,
                end_x: 10,
                end_y: 10,
                width: 8,
                grid_denominator: 4,
            },
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 10,
                start_y: 10,
                end_x: -5,
                end_y: 10,
                width: 8,
                grid_denominator: 4,
            },
        ]
    );
    assert_eq!(route.traces().len(), 3);
    let points = [p(0, 0), pq(5, 2, 0, 1), pq(5, 2, 5, 2), pq(-5, 4, 5, 2)];
    for (wire, ends) in route.traces().iter().zip(points.windows(2)) {
        assert_eq!(wire.net(), NetId(3));
        assert_eq!(wire.layer(), TraceLayer(2));
        assert_eq!(wire.swept().width(), &r(2));
        assert_eq!(wire.swept().centerline().start(), &ends[0]);
        assert_eq!(wire.swept().centerline().end(), &ends[1]);
    }
    let canonical = serialize_specctra_grid_route_records(&parsed);
    assert_eq!(
        parse_specctra_grid_route_records(&canonical).unwrap(),
        parsed
    );
    assert_eq!(route.traces()[0].swept().width(), &r(2));
}

/// Exercise malformed records, invalid grids, alias collisions, rejected geometry and
/// negative rule values. Omitted drill intent remains unspecified and an unknown token
/// fails.
#[test]
fn specctra_grid_route_text_rejects_malformed_and_invalid_routes() {
    assert_eq!(
        parse_specctra_grid_trace_records("(routes (wire (net 1)))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_trace_records(
            "(routes (wire (net 1) (layer 0) (start 0 0) (end 1 0) (width 1) (grid 0)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (wire (net 1) (layer 0) (start 0 0) (end 1 0) (width -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Width(hyperpath::DimensionError::Negative)
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (via (net 1) (layers 2 0) (at 0 0) (land 10) (drill 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Via(hyperpath::ViaError::ReversedLayerSpan)
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill -4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Via(hyperpath::ViaError::Drill(
            hyperpath::DimensionError::Negative
        ))
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill 4) (grid 1)))"
        )
        .unwrap()
        .vias[0]
            .drill_intent,
        ViaDrillIntent::Unspecified
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill 4) (intent mystery) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidDrillIntent
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 A) (net 1 B))").unwrap_err(),
        SpecctraParseError::InvalidNetAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 A) (net 2 A))").unwrap_err(),
        SpecctraParseError::InvalidNetAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (layer 1 F_Cu) (layer 1 B_Cu))").unwrap_err(),
        SpecctraParseError::InvalidLayerAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (layer 1 F_Cu) (layer 2 F_Cu))").unwrap_err(),
        SpecctraParseError::InvalidLayerAlias
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (rect 10 0 0 10) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutBounds
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (circle 0 0 -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRadius
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius -1) (direction ccw) (width 1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRadius
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 2 0) (end 0 1) (radius 1) (direction ccw) (width 1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidArcGeometry
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius 1) (direction diagonal) (width 1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidArcGeometry
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius 1) (direction ccw) (width -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Width(hyperpath::DimensionError::Negative)
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (keepout (circle 0 0 1) (grid 0)))")
            .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (polygon 0 0 4 2 4 4 0 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutPolygon
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (polygon 0 0 4 0 4 4 2 4 2 -1 1 -1 1 4 0 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutPolygon
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (keepout (polygon 0 0 1 0 1) (grid 1)))")
            .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (rule (net 1) (clearance -1) (width 1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRuleValue(hyperpath::SpecctraRuleField::Clearance)
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (rule (net 1) (clearance 1) (width -1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRuleValue(hyperpath::SpecctraRuleField::Width)
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (rule (clearance 1) (width 1) (grid 0)))")
            .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (rule (clearance 1) (grid 1)))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 \"unterminated))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (wire (net 1) (path 0 1 0 0 1) (grid 1)))")
            .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (wire (net 1) (path 0 1 0 0 1 1) (layer 0) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(session \"empty\" (library ignored))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
}
