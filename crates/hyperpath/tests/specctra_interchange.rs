//! Check source labels, certified arc admission and copper contact through route interchange.

use hyperlimit::{Point2, PredicatePolicy, SegmentIntersection};
use hyperpath::{
    ArcDirection, ClearanceStatus, ExplicitCircularArc, NetId, SpecctraArcWireRecord,
    SpecctraGridRouteRecords, SpecctraImportError, SpecctraLayerAlias, SpecctraNetAlias,
    SpecctraParseError, SpecctraRoute, SpecctraRouteRuleRecord,
    SpecctraRouteRuleTraceClearanceStatus, SpecctraRuleField, SpecctraTraceRecord, TraceLayer,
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
                Some(SpecctraImportError::Width(
                    hyperpath::DimensionError::Unresolved {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided,
                    },
                )),
            ),
            (
                Real::from(-1),
                Some(SpecctraImportError::Width(
                    hyperpath::DimensionError::Negative,
                )),
            ),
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
                let SpecctraImportError::Width(cause) = error else {
                    panic!("expected a diameter error")
                };
                let mut valid = record.clone();
                valid.width = Real::one();
                assert_eq!(
                    hyperpath::audit_specctra_route_rule_widths(&[], &[valid, record], &[], policy),
                    Err(hyperpath::SpecctraRouteRuleAuditError::RouteWidth {
                        item_kind: hyperpath::SpecctraRouteRuleItemKind::Arc,
                        item_index: 1,
                        error: cause
                    })
                );
                assert_eq!(direct.unwrap_err(), error);
                assert_eq!(batch.unwrap_err(), error);
            } else {
                assert_eq!(direct.unwrap().width.value(), &Real::zero());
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
            let pair = &audit.pairs()[0];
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
            assert_eq!(audit.pairs()[0].status, expected);
            let evidence = audit.pairs()[0].clearance_report.as_ref().unwrap();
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
        let pair = &audit.pairs()[0];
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
                    let pair = &audit.pairs()[0];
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

/// The land and drill are independent input dimensions, including on the text path.
#[test]
fn via_import_identifies_the_rejected_dimension() {
    use hyperpath::{
        SpecctraViaRecord, ViaDrillIntent, import_specctra_text_route, import_specctra_via_record,
    };
    for policy in POLICIES {
        let reject = |land_diameter, drill_diameter| {
            let record = SpecctraViaRecord {
                net: NetId(1),
                start_layer: TraceLayer(0),
                end_layer: TraceLayer(1),
                center: point(4, 3),
                land_diameter,
                drill_diameter,
                drill_intent: ViaDrillIntent::Plated,
            };
            let error = import_specctra_via_record(&record, policy).unwrap_err();
            assert_eq!(
                SpecctraRoute::from_trace_via_and_arc_records(&[], &[record], &[], policy)
                    .unwrap_err(),
                error
            );
            error
        };
        let text_error = |land, drill| {
            let text = format!(
                "(routes (via (net 1) (layers 0 1) (at 4 3) (land {land}) (drill {drill}) (grid 1)))"
            );
            import_specctra_text_route(&text, policy).unwrap_err()
        };
        let land = reject(Real::from(-1), Real::one());
        let drill = reject(Real::one(), Real::from(-1));
        assert_eq!(text_error(-1, 1), SpecctraParseError::from(land));
        assert_eq!(text_error(1, -1), SpecctraParseError::from(drill));
        assert_eq!(
            land,
            SpecctraImportError::Via(hyperpath::ViaError::Land(
                hyperpath::DimensionError::Negative
            ))
        );
        assert_eq!(
            drill,
            SpecctraImportError::Via(hyperpath::ViaError::Drill(
                hyperpath::DimensionError::Negative
            ))
        );
        assert_ne!(
            reject(-hidden_positive(), Real::one()),
            reject(Real::one(), -hidden_positive())
        );
    }
}

/// Two close lower bounds can be unordered even though a third dominates both.
/// Retain all equally scoped sources and check the resulting copper gap exactly.
#[test]
fn dominated_rule_ties_do_not_hide_a_certified_maximum() {
    use hyperpath::{SpecctraRouteRuleAuditError, audit_specctra_route_rule_widths};
    let traces = [(1, 0), (2, 4)].map(|(net, y)| SpecctraTraceRecord {
        net: NetId(net),
        layer: TraceLayer(0),
        start: point(0, y),
        end: point(10, y),
        width: Real::from(2),
    });
    let arc = SpecctraArcWireRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        width: Real::from(2),
        arc: ExplicitCircularArc::new(
            point(0, 0),
            Real::one(),
            point(1, 0),
            point(0, 1),
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap(),
    };
    for policy in POLICIES {
        for by_width in [true, false] {
            let candidates =
                [Real::one(), Real::one() + hidden_positive(), Real::from(2)].map(|v| {
                    SpecctraRouteRuleRecord {
                        net: None,
                        layer: Some(TraceLayer(0)),
                        width: if by_width { v.clone() } else { Real::from(2) },
                        clearance: if by_width { Real::from(2) } else { v },
                    }
                });
            assert_eq!(
                audit_specctra_route_rule_widths(&traces, &[], &candidates[..2], policy)
                    .unwrap_err(),
                SpecctraRouteRuleAuditError::RuleOrderUnresolved {
                    field: if by_width {
                        SpecctraRuleField::Width
                    } else {
                        SpecctraRuleField::Clearance
                    },
                    leader: 0,
                    candidate: 1,
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }
            );
            for order in [
                [0, 1, 2],
                [0, 2, 1],
                [1, 0, 2],
                [1, 2, 0],
                [2, 0, 1],
                [2, 1, 0],
            ] {
                let mut rules = order.map(|i| candidates[i].clone()).to_vec();
                rules.insert(
                    1,
                    SpecctraRouteRuleRecord {
                        net: None,
                        layer: None,
                        width: Real::from(99),
                        clearance: Real::from(99),
                    },
                );
                let widths = audit_specctra_route_rule_widths(
                    &traces,
                    std::slice::from_ref(&arc),
                    &rules,
                    policy,
                )
                .unwrap();
                assert_eq!(widths.items().len(), 3);
                for item in widths.items() {
                    assert_eq!(item.selected_rule_indices, [0, 2, 3]);
                    assert_eq!(item.effective_width, Some(Real::from(2)));
                    assert_eq!(item.effective_clearance, Some(Real::from(2)));
                    assert_eq!(
                        item.width_status,
                        hyperpath::SpecctraRouteRuleWidthStatus::Certified
                    );
                }
                let report = audit_specctra_trace_rule_clearances(&traces, &rules, policy).unwrap();
                assert_eq!(report.pairs()[0].required_clearance, Some(Real::from(2)));
                assert_eq!(
                    report.pairs()[0].status,
                    SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
                );
            }
        }
    }
}

/// Pin ordinary rational construction, process validation and two orderable rules.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_via_and_rule_dispatch() {
    use hyperpath::{
        ViaFabricationAcceptance, ViaFabricationPolicy, audit_specctra_route_rule_widths,
        certify_via_fabrication_policy, import_specctra_text_route, import_specctra_trace_record,
    };
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        let input = "(routes (via (net 1) (layers 0 1) (at 4 3) (land 3) (drill 1) (intent plated) (grid 1)))";
        let limits = ViaFabricationPolicy::through_only(2, Real::one(), Real::one(), Real::one());
        let trace = SpecctraTraceRecord {
            net: NetId(1),
            layer: TraceLayer(0),
            start: hyperlimit::Point2::new(Real::zero(), Real::zero()),
            end: hyperlimit::Point2::new(Real::one(), Real::zero()),
            width: Real::from(2),
        };
        let rules = [1, 2].map(|n| SpecctraRouteRuleRecord {
            net: None,
            layer: None,
            width: Real::from(n),
            clearance: Real::from(n),
        });
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            let route = import_specctra_text_route(input, policy).unwrap();
            let report = certify_via_fabrication_policy(&route.vias()[0], &limits, policy).unwrap();
            assert_eq!(report.acceptance, ViaFabricationAcceptance::Accepted);
            import_specctra_trace_record(&trace, policy).unwrap();
            let audit = audit_specctra_route_rule_widths(&[trace], &[], &rules, policy).unwrap();
            assert_eq!(audit.items()[0].effective_width, Some(Real::from(2)));
        });
        let counted = dispatch_trace::take_trace();
        assert_eq!(
            counted.path_count("hyperlimit", "compare_reals", "exact-rational"),
            10
        );
        assert_eq!(
            counted.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            11
        );
        assert_eq!(
            counted.operation_count("hyperlimit", "approximate_real_sign"),
            0
        );
    }
}

/// The same admitted scalar can drive a straight sweep, an arc and a cubic.
/// Neither terminal policy nor a warm approximate zero can forge a width.
#[test]
fn admitted_width_survives_every_route_family() {
    use hyperpath::{
        CubicBezier, DimensionError, LinePathSegment, PcbTrace, SpecctraRouteArc,
        SpecctraRouteBezier, WireWidth,
    };
    let tiny = -hidden_positive();
    assert_eq!(
        hyperlimit::classify_real_sign(&tiny, PredicatePolicy::APPROXIMATE_512).value(),
        Some(hyperlimit::Sign::Zero)
    );
    for policy in POLICIES {
        assert_eq!(
            WireWidth::new(tiny.clone(), policy),
            Err(DimensionError::Unresolved {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            })
        );
        assert_eq!(
            WireWidth::new(-Real::one(), policy),
            Err(DimensionError::Negative)
        );
        let net = NetId(3);
        let layer = TraceLayer(2);
        let line = LinePathSegment::new(point(0, 0), point(1, 0), policy).unwrap();
        let arc = ExplicitCircularArc::new(
            point(1, 1),
            Real::one(),
            point(1, 0),
            point(2, 1),
            ArcDirection::Ccw,
            policy,
        )
        .unwrap();
        let bezier = CubicBezier::new(point(2, 1), point(2, 2), point(3, 2), point(4, 2));
        for value in [Real::zero(), Real::from(2).sqrt().unwrap()] {
            let width = WireWidth::new(value.clone(), policy).unwrap();
            let trace = PcbTrace::new(net, layer, width.clone().sweep(line.clone()), policy);
            let route = SpecctraRoute::with_curves(
                vec![trace],
                vec![],
                vec![SpecctraRouteArc {
                    net,
                    layer,
                    arc: arc.clone(),
                    width: width.clone(),
                }],
                vec![SpecctraRouteBezier {
                    net,
                    layer,
                    bezier: bezier.clone(),
                    width,
                }],
            );
            assert_eq!(route.traces()[0].swept().width(), &value);
            assert_eq!(route.arcs()[0].width.value(), &value);
            assert_eq!(route.beziers()[0].width.value(), &value);
            assert_eq!(route.beziers()[0].bezier, bezier);
            assert_eq!(route.arcs()[0].arc, arc);
        }
    }
}

/// Once admitted, a wire width can supply many sweeps without repeating the scalar proof.
#[cfg(feature = "dispatch-trace")]
#[test]
fn repeated_sweeps_reuse_the_width_proof() {
    use hyperpath::{LinePathSegment, WireWidth};
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        let line = LinePathSegment::new(point(1, 1), point(3, 4), policy).unwrap();
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            let width = WireWidth::new(Real::one(), policy).unwrap();
            for _ in 0..128 {
                assert_eq!(width.clone().sweep(line.clone()).width(), width.value());
            }
        });
        let counts = dispatch_trace::take_trace();
        assert_eq!(
            counts.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            1
        );
        assert_eq!(
            counts.operation_count("hyperlimit", "approximate_real_sign"),
            0
        );
    }
}

/// A negative minimum disproves admissibility even after an undecided sign.
/// Check original indices on unmatched rules and on the empty route.
#[test]
fn rule_sign_location() {
    use hyperpath::{SpecctraRouteRuleAuditError, audit_specctra_route_rule_widths};
    let rule = |width, clearance| SpecctraRouteRuleRecord {
        net: Some(NetId(3)),
        layer: None,
        width,
        clearance,
    };
    for policy in POLICIES {
        for field in [SpecctraRuleField::Width, SpecctraRuleField::Clearance] {
            let mut rules = vec![
                rule(Real::zero(), Real::zero()),
                match field {
                    SpecctraRuleField::Width => rule(hidden_positive(), Real::one()),
                    SpecctraRuleField::Clearance => rule(Real::one(), hidden_positive()),
                },
            ];
            assert_eq!(
                audit_specctra_route_rule_widths(&[], &[], &rules, policy),
                Err(SpecctraRouteRuleAuditError::RuleSignUnresolved {
                    rule_index: 1,
                    field,
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            );
            rules.push(rule(hidden_positive(), -Real::one()));
            assert_eq!(
                audit_specctra_trace_rule_clearances(&[], &rules, policy),
                Err(SpecctraRouteRuleAuditError::NegativeRuleValue {
                    rule_index: 2,
                    field: SpecctraRuleField::Clearance,
                })
            );
        }
    }
}

/// Width admission must locate the original wire. Endpoint order is a
/// separate requirement of spacing, even for an unruled pair.
#[test]
fn route_width_location() {
    use hyperpath::{
        DimensionError, SpecctraRouteRuleAuditError, SpecctraRouteRuleItemKind,
        audit_specctra_route_rule_widths,
    };
    for policy in POLICIES {
        for index in 0..2 {
            let mut traces = [0, 1].map(|y| SpecctraTraceRecord {
                net: NetId(1),
                layer: TraceLayer(0),
                start: point(0, y),
                end: point(1, y),
                width: Real::one(),
            });
            for (value, error) in [
                (-Real::one(), DimensionError::Negative),
                (
                    hidden_positive(),
                    DimensionError::Unresolved {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided,
                    },
                ),
            ] {
                traces[index].width = value;
                assert_eq!(
                    audit_specctra_route_rule_widths(&traces, &[], &[], policy),
                    Err(SpecctraRouteRuleAuditError::RouteWidth {
                        item_kind: SpecctraRouteRuleItemKind::Trace,
                        item_index: index,
                        error
                    })
                );
            }
            traces[index].width = Real::one();
            traces[index].end.x = hidden_positive();
            assert!(
                audit_specctra_route_rule_widths(&traces, &[], &[], policy)
                    .unwrap()
                    .has_unruled_item()
            );
            assert_eq!(
                audit_specctra_trace_rule_clearances(&traces, &[], policy),
                Err(SpecctraRouteRuleAuditError::InvalidTrace {
                    index,
                    error: SpecctraImportError::PredicateUnresolved
                })
            );
        }
    }
}

/// The two sources of an unresolved maximum need not be consecutive.
/// Include a larger bound at lower specificity and replace the first leader.
#[test]
fn rule_order_location() {
    use hyperpath::{SpecctraRouteRuleAuditError, audit_specctra_route_rule_widths};
    let trace = SpecctraTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start: point(0, 0),
        end: point(1, 0),
        width: Real::one(),
    };
    for policy in POLICIES {
        for candidate in [2, 3] {
            let mut rules = [0, 1, 0, 0].map(|value| SpecctraRouteRuleRecord {
                net: Some(NetId(1)),
                layer: None,
                width: Real::from(value),
                clearance: Real::one(),
            });
            rules[candidate].width = Real::one() + hidden_positive();
            rules[5 - candidate].net = None;
            rules[5 - candidate].width = Real::from(5);
            assert_eq!(
                audit_specctra_route_rule_widths(std::slice::from_ref(&trace), &[], &rules, policy),
                Err(SpecctraRouteRuleAuditError::RuleOrderUnresolved {
                    field: SpecctraRuleField::Width,
                    leader: 1,
                    candidate,
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            );
        }
    }
}

/// A proved negative diameter invalidates the audit after an unknown
/// earlier diameter, unmatched rule sign or selected rule maximum.
#[test]
fn later_negative_diameter_rejects_an_incomplete_audit() {
    use hyperpath::{
        DimensionError, SpecctraRouteRuleAuditError as Error, SpecctraRouteRuleItemKind as Kind,
        audit_specctra_route_rule_widths,
    };
    let trace = |width| SpecctraTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start: point(0, 0),
        end: point(1, 0),
        width,
    };
    let arc = SpecctraArcWireRecord {
        net: NetId(2),
        layer: TraceLayer(0),
        width: (-1).into(),
        arc: ExplicitCircularArc::new(
            point(0, 0),
            Real::one(),
            point(1, 0),
            point(0, 1),
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap(),
    };
    let rule = |net, width| SpecctraRouteRuleRecord {
        net,
        layer: None,
        width,
        clearance: Real::one(),
    };
    let negative = |item_kind, item_index| Error::RouteWidth {
        item_kind,
        item_index,
        error: DimensionError::Negative,
    };
    for policy in POLICIES {
        let unknown = trace(hidden_positive());
        let bad = trace((-1).into());
        let bad_arc = std::slice::from_ref(&arc);
        let errors = [
            audit_specctra_trace_rule_clearances(&[unknown.clone(), bad.clone()], &[], policy)
                .unwrap_err(),
            audit_specctra_route_rule_widths(&[unknown], bad_arc, &[], policy).unwrap_err(),
            audit_specctra_route_rule_widths(
                &[bad],
                bad_arc,
                &[rule(Some(NetId(9)), hidden_positive())],
                policy,
            )
            .unwrap_err(),
            audit_specctra_route_rule_widths(
                &[trace(1.into())],
                bad_arc,
                &[
                    rule(None, 1.into()),
                    rule(None, Real::one() + hidden_positive()),
                ],
                policy,
            )
            .unwrap_err(),
        ];
        assert_eq!(
            errors,
            [
                negative(Kind::Trace, 1),
                negative(Kind::Arc, 0),
                negative(Kind::Trace, 0),
                negative(Kind::Arc, 0)
            ]
        );
    }
}

/// Inject allocation failure only on the calling test thread.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Refuse each fixed audit buffer separately, then retry the same unruled wires.
#[test]
fn refused_audit_storage() {
    use hyperpath::{SpecctraRouteRuleItemAudit, audit_specctra_route_rule_widths};
    let traces = vec![
        SpecctraTraceRecord {
            net: NetId(1),
            layer: TraceLayer(0),
            start: point(0, 0),
            end: point(1, 0),
            width: Real::one()
        };
        17
    ];
    use hyperpath::{
        PcbTrace, SpecctraRouteRuleAuditError::StorageUnavailable,
        SpecctraRouteRuleTraceClearancePairAudit,
    };
    use std::alloc::Layout;
    let run = || audit_specctra_route_rule_widths(&traces, &[], &[], PredicatePolicy::STRICT);
    let layout = Layout::array::<SpecctraRouteRuleItemAudit>(traces.len()).unwrap();
    assert_eq!(
        test_allocation::refuse(Some(layout), 0, run),
        Err(StorageUnavailable {
            elements: 17,
            element_bytes: size_of::<SpecctraRouteRuleItemAudit>()
        })
    );
    assert!(run().unwrap().has_unruled_item());

    let spacing = || audit_specctra_trace_rule_clearances(&traces, &[], PredicatePolicy::STRICT);
    for (layout, elements) in [
        (Layout::array::<PcbTrace>(17).unwrap(), 17),
        (
            Layout::array::<SpecctraRouteRuleTraceClearancePairAudit>(136).unwrap(),
            136,
        ),
    ] {
        assert_eq!(
            test_allocation::refuse(Some(layout), 0, spacing),
            Err(StorageUnavailable {
                elements,
                element_bytes: layout.size() / elements
            })
        );
    }
    let report = spacing().unwrap();
    assert!(report.widths().has_unruled_item());
    assert!(report.has_unruled_pair());
    assert_eq!(report.widths().items().len(), 17);
    assert_eq!(report.pairs().len(), 136);
    let mut pairs = report.pairs().iter();
    for first in 0..17 {
        for second in first + 1..17 {
            let row = pairs.next().unwrap();
            assert_eq!((row.first_index, row.second_index), (first, second));
            assert_eq!(
                row.status,
                SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule
            );
        }
    }
}

/// With fewer than two wires, spacing passes vacuously. A lone unruled
/// diameter still prevents certification of all widths.
#[test]
fn empty_pair_set_preserves_width_findings() {
    let wire = SpecctraTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start: point(0, 0),
        end: point(10, 0),
        width: Real::one(),
    };
    for policy in POLICIES {
        for traces in [&[][..], std::slice::from_ref(&wire)] {
            let report = audit_specctra_trace_rule_clearances(traces, &[], policy).unwrap();
            assert!(report.pairs().is_empty());
            assert!(report.all_clearances_certified());
            assert_eq!(report.widths().items().len(), traces.len());
            assert_eq!(report.widths().all_widths_certified(), traces.is_empty());
            assert_eq!(report.widths().has_unruled_item(), !traces.is_empty());
        }
    }
}

/// Verify the predicate counts for two parallel ruled traces, including
/// width admission and lowering, under both terminal policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_pair_dispatch() {
    use hyperreal::dispatch_trace;
    let traces = [0, 1].map(|n| SpecctraTraceRecord {
        net: NetId(n),
        layer: TraceLayer(0),
        start: point(0, 3 * i64::from(n)),
        end: point(10, 3 * i64::from(n)),
        width: Real::from(n + 1),
    });
    let rules = [SpecctraRouteRuleRecord {
        net: None,
        layer: None,
        width: Real::one(),
        clearance: Real::zero(),
    }];
    for policy in POLICIES {
        dispatch_trace::reset();
        let report = dispatch_trace::with_recording(|| {
            audit_specctra_trace_rule_clearances(&traces, &rules, policy)
        })
        .unwrap();
        let trace = dispatch_trace::take_trace();
        assert!(report.widths().all_widths_certified());
        assert!(report.all_clearances_certified());
        assert_eq!(
            trace.operation_count("hyperlimit", "resolve_real_sign_direct"),
            9
        );
        assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 19);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}
