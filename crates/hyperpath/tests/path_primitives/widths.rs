//! Check rule specificity, retained indices and diameter findings.

use super::*;

/// The trace selects the joint net and layer rule while the arc on another layer uses
/// the net rule. Check the chosen indices and effective limits.
#[test]
fn specctra_route_rule_audit_selects_scoped_width_rules_for_traces_and_arcs() {
    let trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 0,
        end_x: 10,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let arc = specctra_grid_arc_wire_record(
        SpecctraGridArcWireRecord {
            net: NetId(7),
            layer: TraceLayer(4),
            center_x: 0,
            center_y: 0,
            start_x: 10,
            start_y: 0,
            end_x: 0,
            end_y: 10,
            radius: 10,
            direction: ArcDirection::Ccw,
            width: 9,
            grid_denominator: 10,
        },
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rules = [
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: None,
            clearance: 2,
            width: 4,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: Some(TraceLayer(3)),
            clearance: 3,
            width: 6,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(7)),
            layer: None,
            clearance: 4,
            width: 7,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(7)),
            layer: Some(TraceLayer(3)),
            clearance: 5,
            width: 8,
            grid_denominator: 10,
        },
    ]
    .into_iter()
    .map(specctra_grid_route_rule_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();
    let report = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        std::slice::from_ref(&arc),
        &rules,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.all_widths_certified());
    assert_eq!(report.first_width_violation(), None);
    assert_eq!(report.items().len(), 2);
    assert_eq!(
        report.items()[0].item_kind,
        SpecctraRouteRuleItemKind::Trace
    );
    assert_eq!(
        report.items()[0].selected_scope,
        Some(SpecctraRouteRuleScopeClass::NetLayer)
    );
    assert_eq!(report.items()[0].selected_rule_indices, vec![3]);
    assert_eq!(report.items()[0].effective_width, Some(rq(8, 10)));
    assert_eq!(report.items()[0].effective_clearance, Some(rq(5, 10)));
    assert_eq!(
        report.items()[0].width_status,
        SpecctraRouteRuleWidthStatus::Certified
    );
    assert_eq!(report.items()[1].item_kind, SpecctraRouteRuleItemKind::Arc);
    assert_eq!(
        report.items()[1].selected_scope,
        Some(SpecctraRouteRuleScopeClass::Net)
    );
    assert_eq!(report.items()[1].selected_rule_indices, vec![2]);
    assert_eq!(report.items()[1].effective_width, Some(rq(7, 10)));
    assert_eq!(report.items()[0].item_index, 0);
    assert_eq!(report.items()[1].item_index, 0);
    assert_eq!(report.items()[1].width, rq(9, 10));
    assert_eq!(report.items()[1].effective_clearance, Some(rq(4, 10)));
}

/// Distinguish a ruled trace below minimum width from an unruled trace and reject a
/// negative rule value before issuing an audit.
#[test]
fn specctra_route_rule_audit_reports_width_violations_unruled_items_and_bad_inputs() {
    let trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(9),
        layer: TraceLayer(2),
        start_x: 0,
        start_y: 0,
        end_x: 10,
        end_y: 0,
        width: 4,
        grid_denominator: 10,
    })
    .unwrap();
    let matching_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(9)),
        layer: Some(TraceLayer(2)),
        clearance: 3,
        width: 6,
        grid_denominator: 10,
    })
    .unwrap();
    let unmatching_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(1)),
        layer: Some(TraceLayer(2)),
        clearance: 1,
        width: 1,
        grid_denominator: 10,
    })
    .unwrap();

    let violation = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        &[],
        std::slice::from_ref(&matching_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(!violation.all_widths_certified());
    assert_eq!(
        violation.items()[0].width_status,
        SpecctraRouteRuleWidthStatus::Violation
    );
    assert_eq!(violation.first_width_violation().unwrap().item_index, 0);

    let unruled = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        &[],
        std::slice::from_ref(&unmatching_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(unruled.has_unruled_item());
    assert_eq!(
        unruled.items()[0].width_status,
        SpecctraRouteRuleWidthStatus::NoApplicableRule
    );

    let bad_rule = hyperpath::SpecctraRouteRuleRecord {
        net: None,
        layer: None,
        clearance: r(0),
        width: r(-1),
    };
    assert_eq!(
        audit_specctra_route_rule_widths(&[trace], &[], &[bad_rule], PredicatePolicy::STRICT)
            .unwrap_err(),
        SpecctraRouteRuleAuditError::NegativeRuleValue {
            rule_index: 0,
            field: hyperpath::SpecctraRuleField::Width
        }
    );
}
