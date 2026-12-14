//! Check source labels, certified arc admission and copper contact through route interchange.

use hyperlimit::{Point2, PredicatePolicy, SegmentIntersection};
use hyperpath::{
    ArcDirection, ClearanceStatus, ExplicitCircularArc, NetId, SpecctraArcWireRecord,
    SpecctraGridRouteRecords, SpecctraImportError, SpecctraLayerAlias, SpecctraNetAlias,
    SpecctraParseError, SpecctraRoute, SpecctraRouteRuleRecord,
    SpecctraRouteRuleTraceClearanceStatus, SpecctraTraceRecord, TraceLayer,
    audit_specctra_trace_rule_clearances, import_specctra_arc_wire_record,
    parse_specctra_grid_route_records, serialize_specctra_grid_route_records,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Try the terminal policy first to expose approximate evidence reused by a strict caller.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT];

/// Construct an exact integer point in the route coordinate frame.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Canonical quoting must round-trip each nonempty source label verbatim, including
/// when the entire label is one parenthesis. Metadata may contain the same characters.
#[test]
fn parenthesized_labels_survive_canonical_and_enveloped_replay() {
    for name in ["(", ")", "F.Cu (signal)", "终点 (a); \"b\"\\c\n\t"] {
        let expected = SpecctraGridRouteRecords {
            net_aliases: vec![SpecctraNetAlias {
                net: NetId(71),
                name: name.into(),
            }],
            layer_aliases: vec![SpecctraLayerAlias {
                layer: TraceLayer(5),
                name: name.into(),
            }],
            ..Default::default()
        };
        let canonical = serialize_specctra_grid_route_records(&expected);
        for input in [
            canonical.clone(),
            format!(r#"(session ")" (metadata "(") {canonical})"#),
        ] {
            let parsed = parse_specctra_grid_route_records(&input).unwrap();
            assert_eq!(parsed, expected);
            assert_eq!(serialize_specctra_grid_route_records(&parsed), canonical);
        }
    }
}

/// A quoted parenthesis is an atom even where the grammar requires a delimiter.
#[test]
fn list_delimiters_must_be_structural() {
    for input in [
        r#""(" routes (net 1 CLOCK))"#,
        r#"(routes (net 1 CLOCK) ")""#,
    ] {
        assert_eq!(
            parse_specctra_grid_route_records(input),
            Err(SpecctraParseError::InvalidSyntax)
        );
    }
    assert_eq!(
        parse_specctra_grid_route_records(r#"(routes (net 1 ""))"#),
        Err(SpecctraParseError::InvalidNetAlias)
    );
}

/// The permissive policy cannot certify an unqualified arc width hidden below its
/// resolution. Direct and batch import must retain the same typed domain outcome.
#[test]
fn arc_import_requires_a_certified_width_sign() {
    let arc = ExplicitCircularArc::new(
        point(0, 0),
        Real::one(),
        point(1, 0),
        point(0, 1),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    for policy in POLICIES {
        for (width, error) in [
            (
                -hidden_positive(),
                Some(SpecctraImportError::PredicateUnresolved),
            ),
            (Real::from(-1), Some(SpecctraImportError::NegativeWidth)),
            (Real::zero(), None),
        ] {
            let record = SpecctraArcWireRecord {
                net: NetId(1),
                layer: TraceLayer(0),
                arc: arc.clone(),
                width,
            };
            let direct = import_specctra_arc_wire_record(&record, policy);
            let batch = SpecctraRoute::from_trace_via_and_arc_records(
                &[],
                &[],
                std::slice::from_ref(&record),
                policy,
            );
            if let Some(error) = error {
                assert_eq!(direct.unwrap_err(), error);
                assert_eq!(batch.unwrap_err(), error);
            } else {
                assert_eq!(direct.unwrap().width, Real::zero());
                assert_eq!(batch.unwrap().arcs()[0].arc, arc);
            }
        }
    }
}

/// Parallel traces have radii one and two. Classify closed copper contact first
/// and preserve the distinct witness that the centerlines themselves are disjoint.
#[test]
fn route_audit_distinguishes_touching_copper_from_positive_spacing() {
    use SpecctraRouteRuleTraceClearanceStatus::{
        CertifiedClear, ClearanceViolation, NoShortViolation,
    };
    for policy in POLICIES {
        for (gap, clearance, expected) in [
            (2, 0, NoShortViolation),
            (3, 0, NoShortViolation),
            (3, 2, NoShortViolation),
            (4, 2, ClearanceViolation),
            (5, 2, CertifiedClear),
        ] {
            let traces = [(1, 0, 2), (2, gap, 4)].map(|(net, y, width)| SpecctraTraceRecord {
                net: NetId(net),
                layer: TraceLayer(0),
                start: point(0, y),
                end: point(10, y),
                width: Real::from(width),
            });
            let rule = SpecctraRouteRuleRecord {
                net: None,
                layer: None,
                clearance: Real::from(clearance),
                width: Real::zero(),
            };
            let audit = audit_specctra_trace_rule_clearances(&traces, &[rule], policy).unwrap();
            let pair = &audit.pairs[0];
            assert_eq!(pair.status, expected);
            let witness = pair.clearance_report.as_ref().unwrap();
            assert_eq!(
                witness.centerline_intersection,
                Some(SegmentIntersection::Disjoint)
            );
            assert_eq!(witness.axis_gap, Some(Real::from(gap)));
            assert_eq!(audit.all_clearances_certified(), expected == CertifiedClear);
            assert_eq!(
                witness.status == ClearanceStatus::NoShortViolation,
                expected == NoShortViolation
            );
        }
    }
}

/// Two parallel 3–4–5 diagonals are five units apart. Rotation does not change
/// disk-swept contact or spacing, and this construction has no axial gap witness.
#[test]
fn diagonal_trace_pairs_use_euclidean_spacing() {
    use SpecctraRouteRuleTraceClearanceStatus::{
        CertifiedClear, ClearanceViolation, NoShortViolation,
    };
    for policy in POLICIES {
        for (w, clearance, expected) in [
            (5, 0, NoShortViolation),
            (4, 2, ClearanceViolation),
            (4, 1, CertifiedClear),
        ] {
            let traces = [
                (1, point(0, 0), point(6, 8)),
                (2, point(-4, 3), point(2, 11)),
            ]
            .map(|(net, start, end)| SpecctraTraceRecord {
                net: NetId(net),
                layer: TraceLayer(0),
                start,
                end,
                width: Real::from(w),
            });
            let rule = SpecctraRouteRuleRecord {
                net: None,
                layer: None,
                clearance: Real::from(clearance),
                width: Real::zero(),
            };
            let audit = audit_specctra_trace_rule_clearances(&traces, &[rule], policy).unwrap();
            assert_eq!(audit.pairs[0].status, expected);
            let evidence = audit.pairs[0].clearance_report.as_ref().unwrap();
            assert!(evidence.axis_gap.is_none());
            assert_eq!(
                evidence.centerline_intersection,
                Some(SegmentIntersection::Disjoint)
            );
        }
    }
}

/// All canonical writers emit the same explicit empty route group. That group
/// also carries meaning inside an envelope whose other lists contain only metadata.
#[test]
fn canonical_empty_routes_are_valid_input() {
    use hyperpath::{
        import_specctra_text_route, serialize_specctra_grid_arc_wire_records,
        serialize_specctra_grid_keepout_records, serialize_specctra_grid_route_rule_records,
        serialize_specctra_grid_trace_records, serialize_specctra_grid_via_records,
    };
    let empty = SpecctraGridRouteRecords::default();
    for text in [
        serialize_specctra_grid_route_records(&empty),
        serialize_specctra_grid_trace_records(&[]),
        serialize_specctra_grid_via_records(&[]),
        serialize_specctra_grid_arc_wire_records(&[]),
        serialize_specctra_grid_keepout_records(&[]),
        serialize_specctra_grid_route_rule_records(&[]),
    ] {
        assert_eq!(text, "(routes)");
        for input in [text.clone(), format!("(session board (wiring {text}))")] {
            assert_eq!(parse_specctra_grid_route_records(&input), Ok(empty.clone()));
            for policy in POLICIES {
                assert_eq!(
                    import_specctra_text_route(&input, policy),
                    Ok(SpecctraRoute::default())
                );
            }
        }
    }
    for invalid in [
        "",
        "(session board (wiring metadata))",
        "(routes",
        "(routes) tail",
    ] {
        assert_eq!(
            parse_specctra_grid_route_records(invalid),
            Err(SpecctraParseError::InvalidSyntax)
        );
    }
}

/// The centerlines are proved disjoint but the positive copper gap is below
/// sign resolution. A zero spacing rule still requires proof of no contact.
#[test]
fn unresolved_copper_contact_stays_unknown_under_both_policies() {
    let separation = Real::from(3) + hidden_positive();
    for policy in POLICIES {
        let traces = [(1, Real::zero(), 2), (2, separation.clone(), 4)].map(|(id, y, width)| {
            SpecctraTraceRecord {
                net: NetId(id),
                layer: TraceLayer(0),
                start: Point2::new(Real::zero(), y.clone()),
                end: Point2::new(Real::from(10), y),
                width: Real::from(width),
            }
        });
        let rule = SpecctraRouteRuleRecord {
            net: None,
            layer: None,
            width: Real::zero(),
            clearance: Real::zero(),
        };
        let audit = audit_specctra_trace_rule_clearances(&traces, &[rule], policy).unwrap();
        let pair = &audit.pairs[0];
        assert_eq!(pair.status, SpecctraRouteRuleTraceClearanceStatus::Unknown);
        assert_eq!(
            pair.clearance_report
                .as_ref()
                .unwrap()
                .centerline_intersection,
            Some(SegmentIntersection::Disjoint)
        );
        assert!(!audit.all_clearances_certified());
    }
}

/// The closest features are the two round end caps, separated by (3, 4).
/// Check both traversal directions and a zero-length centerline as well.
#[test]
fn route_end_caps_use_both_coordinate_gaps() {
    for policy in POLICIES {
        for a in [point(0, 0), point(-10, 0)] {
            for (first_start, first_end) in [(a.clone(), point(0, 0)), (point(0, 0), a.clone())] {
                let first = SpecctraTraceRecord {
                    net: NetId(1),
                    layer: TraceLayer(0),
                    start: first_start,
                    end: first_end,
                    width: Real::from(4),
                };
                let second = SpecctraTraceRecord {
                    net: NetId(2),
                    layer: TraceLayer(0),
                    start: point(3, 4),
                    end: point(3, 10),
                    width: Real::from(6),
                };
                for traces in [[first.clone(), second.clone()], [second, first]] {
                    let rule = SpecctraRouteRuleRecord {
                        net: None,
                        layer: None,
                        width: Real::zero(),
                        clearance: Real::one(),
                    };
                    let audit =
                        audit_specctra_trace_rule_clearances(&traces, &[rule], policy).unwrap();
                    let pair = &audit.pairs[0];
                    assert_eq!(
                        pair.status,
                        SpecctraRouteRuleTraceClearanceStatus::NoShortViolation
                    );
                    let witness = pair.clearance_report.as_ref().unwrap();
                    assert_eq!(
                        witness.centerline_intersection,
                        Some(SegmentIntersection::Disjoint)
                    );
                    assert!(witness.axis_gap.is_none());
                }
            }
        }
    }
}

/// Names from separate route lists share one namespace. Their canonical text
/// survives unrelated named metadata at different depths.
#[test]
fn envelope_groups_preserve_order_and_check_aliases_across_lists() {
    let input = r#"(session "demo" (outer (routes (net 1 "(A)")) (inner (routes (net 2 "B )") (layer 1 "(A)")))))"#;
    let records = parse_specctra_grid_route_records(input).unwrap();
    assert_eq!(
        records
            .net_aliases
            .iter()
            .map(|a| (a.net, a.name.as_str()))
            .collect::<Vec<_>>(),
        [(NetId(1), "(A)"), (NetId(2), "B )")]
    );
    assert_eq!(records.layer_aliases[0].name, "(A)");
    assert_eq!(
        parse_specctra_grid_route_records(&input.replace("B )", "(A)")),
        Err(SpecctraParseError::InvalidNetAlias)
    );
}

/// Empty and anonymous lists in envelope metadata do not change the route records
/// that follow them. Scan through several nesting levels without merging labels twice.
#[test]
fn metadata_lists_can_be_empty_or_contain_other_lists() {
    let document = r#"(session board (metadata () ((placement U1))) ((routes (net 2 "R(A)"))))"#;
    let parsed = parse_specctra_grid_route_records(document).unwrap();
    assert_eq!(
        parsed.net_aliases,
        [SpecctraNetAlias {
            net: NetId(2),
            name: "R(A)".into()
        }]
    );
}
