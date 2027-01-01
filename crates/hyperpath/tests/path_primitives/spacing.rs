//! Check straight-wire clearance decisions and their geometric evidence.

use super::*;

/// Each of three trace pairs inherits clearance five. Only the pair with centerline gap
/// ten clears it. Locate the first failing pair.
#[test]
fn specctra_trace_rule_clearance_audit_replays_pairwise_retained_clearances() {
    let traces = [
        SpecctraGridTraceRecord {
            net: NetId(1),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 0,
            end_x: 20,
            end_y: 0,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridTraceRecord {
            net: NetId(2),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 10,
            end_x: 20,
            end_y: 10,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridTraceRecord {
            net: NetId(3),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 4,
            end_x: 20,
            end_y: 4,
            width: 2,
            grid_denominator: 1,
        },
    ]
    .into_iter()
    .map(specctra_grid_trace_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();
    let rules = [
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: None,
            clearance: 1,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(1)),
            layer: Some(TraceLayer(0)),
            clearance: 5,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(2)),
            layer: Some(TraceLayer(0)),
            clearance: 4,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(0)),
            clearance: 5,
            width: 2,
            grid_denominator: 1,
        },
    ]
    .into_iter()
    .map(specctra_grid_route_rule_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();

    let report =
        audit_specctra_trace_rule_clearances(&traces, &rules, PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.widths().items().len(), 3);
    assert_eq!(report.pairs().len(), 3);
    assert!(report.widths().all_widths_certified());
    assert_eq!(report.first_clearance_violation(), Some(&report.pairs()[1]));
    for (pair, (i, j, gap)) in report
        .pairs()
        .iter()
        .zip([(0, 1, 10), (0, 2, 4), (1, 2, 6)])
    {
        assert_eq!((pair.first_index, pair.second_index), (i, j));
        assert_eq!(
            pair.clearance_report.as_ref().unwrap().axis_gap,
            Some(r(gap))
        );
    }
    assert!(!report.all_clearances_certified());
    assert_eq!(report.pairs()[0].first_index, 0);
    assert_eq!(report.pairs()[0].second_index, 1);
    assert_eq!(report.pairs()[0].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs()[0].status,
        SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
    );
    assert_eq!(
        report.pairs()[0]
            .clearance_report
            .as_ref()
            .unwrap()
            .axis_gap,
        Some(r(10))
    );
    assert_eq!(report.pairs()[1].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs()[1].status,
        SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
    );
    assert_eq!(report.first_clearance_violation().unwrap().second_index, 2);
    assert_eq!(report.pairs()[2].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs()[2].status,
        SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
    );
}

/// A rule on another net leaves no applicable clearance report. A ruled same-net pair is
/// exempt, and invalid trace width still fails validation.
#[test]
fn specctra_trace_rule_clearance_audit_reports_unruled_same_net_and_bad_inputs() {
    let first = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 20,
        end_y: 0,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let second = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(2),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 10,
        end_x: 20,
        end_y: 10,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let wrong_net_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(9)),
        layer: Some(TraceLayer(0)),
        clearance: 1,
        width: 1,
        grid_denominator: 1,
    })
    .unwrap();
    let unruled = audit_specctra_trace_rule_clearances(
        &[first.clone(), second.clone()],
        std::slice::from_ref(&wrong_net_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(unruled.has_unruled_pair());
    assert_eq!(
        unruled.pairs()[0].status,
        SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule
    );
    assert_eq!(unruled.pairs()[0].clearance_report, None);

    let same_net_second = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 1,
        end_x: 20,
        end_y: 1,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let global_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: None,
        layer: None,
        clearance: 8,
        width: 1,
        grid_denominator: 1,
    })
    .unwrap();
    let same_net = audit_specctra_trace_rule_clearances(
        &[first.clone(), same_net_second],
        std::slice::from_ref(&global_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(same_net.all_clearances_certified());
    assert_eq!(
        same_net.pairs()[0].status,
        SpecctraRouteRuleTraceClearanceStatus::NotApplicable
    );

    let negative_width = SpecctraTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start: p(0, 0),
        end: p(1, 0),
        width: r(-1),
    };
    assert_eq!(
        audit_specctra_trace_rule_clearances(
            &[negative_width],
            std::slice::from_ref(&global_rule),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        SpecctraRouteRuleAuditError::RouteWidth {
            item_kind: SpecctraRouteRuleItemKind::Trace,
            item_index: 0,
            error: hyperpath::DimensionError::Negative
        }
    );
}
