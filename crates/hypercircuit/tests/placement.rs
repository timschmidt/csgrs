//! Placement constraints, bounded search and downstream routing and release
//! checks on exact board fixtures, including undecidable comparisons.

#![cfg(feature = "layout")]

use std::cmp::Ordering;

use hypercircuit::{
    AdapterKind, BoardContour, BoardId, BoardOutline, BoardSide, Circuit, CircuitId,
    CircuitInstance, CircuitInstanceId, ComponentId, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, EscapePolicy, EscapePolicyId, KeepoutId, KeepoutScope, LandPattern, LandPatternBody,
    LandPatternId, LandPatternPad, NegotiatedRoutePolicy, NegotiatedRouteStatus, Net, NetId, PadId,
    PadPinMap, PadShape, PcbDesignRules, PcbKeepout, PcbLayout, PcbPlacement, PcbRoute,
    PcbRouteSegment, PcbStackup, PinBinding, PinElectricalKind, PinRef, PlacementConstraint,
    PlacementConstraintId, PlacementConstraintKind, PlacementPinAccessIssue,
    PlacementPinAccessPolicy, PlacementPinAccessStatus, PlacementSolveIssue, PlacementSolvePolicy,
    Plating, Real, RouteDirection, RouteId, StackupLayer, StackupLayerKind, TransientPolicy,
};
use hyperlattice::Point2;
use hyperlimit::compare_reals;
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment, TraceLayer};

/// Require a strict decision before comparing the scores of two candidates.
fn real_order(left: &Real, right: &Real) -> Ordering {
    compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .expect("test comparison must be decided by the centralized predicate policy")
}

/// Construct an exact board point from integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Place three single-pad packages with the first two initially coincident.
fn fixture() -> (Circuit, PcbLayout) {
    let model = DeviceModelId::new("mechanical-package").unwrap();
    let first = CircuitInstanceId::new("U1").unwrap();
    let second = CircuitInstanceId::new("U2").unwrap();
    let third = CircuitInstanceId::new("U3").unwrap();
    let signal = NetId::new("SIGNAL").unwrap();
    let unrelated = NetId::new("UNRELATED").unwrap();
    let pin = PinRef::new("1").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("placement").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: signal.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: unrelated.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Custom("mechanical".into()),
        pins: vec![DevicePin {
            pin: pin.clone(),
            kind: PinElectricalKind::Passive,
            optional: false,
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: first.clone(),
        component: ComponentId::new("U1").unwrap(),
        part: None,
        model: model.clone(),
        pins: vec![PinBinding {
            pin: pin.clone(),
            net: unrelated,
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: second.clone(),
        component: ComponentId::new("U2").unwrap(),
        part: None,
        model: model.clone(),
        pins: vec![PinBinding {
            pin: pin.clone(),
            net: signal.clone(),
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: third.clone(),
        component: ComponentId::new("U3").unwrap(),
        part: None,
        model,
        pins: vec![PinBinding { pin, net: signal }],
        parameters: Vec::new(),
    });
    let pattern = LandPatternId::new("package").unwrap();
    let placement = |instance, position| PcbPlacement {
        instance,
        land_pattern: pattern.clone(),
        position,
        rotation_degrees: Real::zero(),
        side: BoardSide::Front,
    };
    let layout = PcbLayout {
        id: BoardId::new("placement").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(20, 0), p(20, 20), p(0, 20)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(0)),
                thickness: Real::one(),
                material: None,
            }],
        },
        land_patterns: vec![LandPattern {
            id: pattern.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: p(0, 0),
                rotation_degrees: Real::zero(),
                copper_layers: vec![TraceLayer(0)],
                shape: PadShape::Circle {
                    diameter: Real::one(),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: None,
                paste_margin: None,
            }],
            pin_map: vec![PadPinMap {
                pin: PinRef::new("1").unwrap(),
                pad: PadId::new("1").unwrap(),
            }],
            graphics: Vec::new(),
            body: Some(LandPatternBody {
                outline: vec![p(-1, -1), p(1, -1), p(1, 1), p(-1, 1)],
                height: Real::one(),
                standoff: Real::zero(),
            }),
            models: Vec::new(),
        }],
        placements: vec![
            placement(first, p(5, 5)),
            placement(second, p(5, 5)),
            placement(third, p(15, 5)),
        ],
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// Move U2 to the expected lower-cost position and apply the report to the board.
#[test]
fn deterministic_search_moves_only_the_colliding_unconstrained_package() {
    let (circuit, layout) = fixture();
    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());

    assert!(report.is_solved(), "{:?}", report.issues);
    assert_eq!(report.moves.len(), 1, "{:#?}", report.moves);
    assert_eq!(report.moves[0].instance.as_str(), "U2");
    assert_eq!(report.placements[0].position, p(5, 5));
    assert_eq!(report.placements[1].position, p(13, 5));
    assert_eq!(
        real_order(
            &report.moves[0].accepted_score.connectivity_length,
            &report.moves[0].authored_score.connectivity_length,
        ),
        Ordering::Less
    );

    let applied = report.apply_to(&layout);
    assert_eq!(applied.placements, report.placements);
}

/// Use a curved board boundary to test enclosure during placement search.
#[test]
fn placement_search_uses_exact_arc_board_envelopes() {
    let (circuit, mut layout) = fixture();
    layout.outline.exterior = BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(20, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(20, 0), p(20, 20), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        ExplicitCircularArc::new(
            p(10, 20),
            Real::from(10),
            p(20, 20),
            p(0, 20),
            ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        LinePathSegment::new(p(0, 20), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ]);
    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(report.is_solved(), "{:?}", report.issues);
    assert_eq!(report.moves.len(), 1);
}

/// Keep both fixed origins and diagnose their collision.
#[test]
fn fixed_collisions_are_reported_without_breaking_constraints() {
    let (circuit, mut layout) = fixture();
    layout.placement_constraints = layout
        .placements
        .iter()
        .enumerate()
        .map(|(index, placement)| PlacementConstraint {
            id: PlacementConstraintId::new(format!("fixed-{index}")).unwrap(),
            kind: PlacementConstraintKind::Fixed {
                instance: placement.instance.clone(),
                position: p(5, 5),
            },
        })
        .collect();

    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(report.moves.is_empty());
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        PlacementSolveIssue::LockedCollision { first, second }
            if first.as_str() == "U1" && second.as_str() == "U2"
    )));
    assert_eq!(report.placements[0].position, p(5, 5));
    assert_eq!(report.placements[1].position, p(5, 5));
}

/// Fit the whole package envelope within the permitted material near a cutout.
#[test]
fn regional_search_keeps_the_package_envelope_out_of_board_cutouts() {
    let (circuit, mut layout) = fixture();
    layout.outline.cutouts = vec![
        vec![p(10, 3), p(13, 3), p(13, 7), p(10, 7)]
            .try_into()
            .expect("integer polygon coordinates are strictly orderable"),
    ];
    layout.placement_constraints = vec![PlacementConstraint {
        id: PlacementConstraintId::new("u2-region").unwrap(),
        kind: PlacementConstraintKind::Within {
            instance: CircuitInstanceId::new("U2").unwrap(),
            min: p(9, 1),
            max: p(16, 9),
        },
    }];

    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(report.is_solved(), "{:?}", report.issues);
    let center = &report.placements[1].position;
    assert!(matches!(
        real_order(&p(9, 1).x, &center.x),
        Ordering::Less | Ordering::Equal
    ));
    assert!(matches!(
        real_order(&center.x, &p(16, 9).x),
        Ordering::Less | Ordering::Equal
    ));
    assert!(matches!(
        real_order(&p(9, 1).y, &center.y),
        Ordering::Less | Ordering::Equal
    ));
    assert!(matches!(
        real_order(&center.y, &p(16, 9).y),
        Ordering::Less | Ordering::Equal
    ));

    // The retained body spans one unit around its origin. It must be separated
    // from the cutout rectangle, including its boundary.
    assert!(
        real_order(&(center.x.clone() + Real::one()), &Real::from(10)) == Ordering::Less
            || real_order(&(center.x.clone() - Real::one()), &Real::from(13)) == Ordering::Greater
            || real_order(&(center.y.clone() + Real::one()), &Real::from(3)) == Ordering::Less
            || real_order(&(center.y.clone() - Real::one()), &Real::from(7)) == Ordering::Greater,
        "accepted envelope overlaps the cutout at {center:?}"
    );
}

/// Keep a legal position by default and move it closer to its net on request.
#[test]
fn optional_optimization_improves_a_legal_authored_connectivity_cost() {
    let (circuit, mut layout) = fixture();
    layout.placements[1].position = p(9, 5);
    let preserved = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(preserved.is_solved());
    assert_eq!(preserved.placements[1].position, p(9, 5));

    let policy = PlacementSolvePolicy {
        optimize_legal_authored_positions: true,
        ..PlacementSolvePolicy::default()
    };
    let optimized = layout.solve_placement(&circuit, &policy);
    assert!(optimized.is_solved(), "{:?}", optimized.issues);
    let movement = optimized
        .moves
        .iter()
        .find(|movement| movement.instance.as_str() == "U2")
        .unwrap();
    assert_eq!(movement.to, p(13, 5));
    assert_eq!(
        real_order(
            &movement.accepted_score.connectivity_length,
            &movement.authored_score.connectivity_length,
        ),
        Ordering::Less
    );
}

/// Reduce congestion and local density, then route the accepted placement.
#[test]
fn routability_aware_optimization_reduces_exact_net_box_congestion() {
    let (mut circuit, mut layout) = fixture();
    let unrelated = NetId::new("UNRELATED").unwrap();
    circuit.instances[1].pins[0].net = unrelated;

    let mut fourth = circuit.instances[2].clone();
    fourth.id = CircuitInstanceId::new("U4").unwrap();
    fourth.component = ComponentId::new("U4").unwrap();
    circuit.instances.push(fourth);

    layout.placements[0].position = p(4, 4);
    layout.placements[1].position = p(12, 12);
    layout.placements[2].position = p(8, 8);
    let mut fourth_placement = layout.placements[2].clone();
    fourth_placement.instance = CircuitInstanceId::new("U4").unwrap();
    fourth_placement.position = p(16, 16);
    layout.placements.push(fourth_placement);
    layout.placement_constraints = [0_usize, 2, 3]
        .into_iter()
        .map(|index| PlacementConstraint {
            id: PlacementConstraintId::new(format!("locked-{index}")).unwrap(),
            kind: PlacementConstraintKind::Fixed {
                instance: layout.placements[index].instance.clone(),
                position: layout.placements[index].position.clone(),
            },
        })
        .collect();

    let policy = PlacementSolvePolicy {
        optimize_legal_authored_positions: true,
        minimize_routing_congestion: true,
        density_radius: Some(Real::from(20)),
        ..PlacementSolvePolicy::default()
    };
    let report = layout.solve_placement(&circuit, &policy);
    assert!(report.is_solved(), "{:?}", report.issues);
    let movement = report
        .moves
        .iter()
        .find(|movement| movement.instance.as_str() == "U2")
        .unwrap();
    assert_eq!(
        real_order(
            &movement.accepted_score.routing_congestion,
            &movement.authored_score.routing_congestion,
        ),
        Ordering::Less,
        "{movement:#?}",
    );
    assert_eq!(
        real_order(
            &movement.accepted_score.density_pressure,
            &movement.authored_score.density_pressure,
        ),
        Ordering::Less,
        "{movement:#?}",
    );
    let solved = report.apply_to(&layout);
    let routed = solved
        .negotiated_autoroute(&circuit, NegotiatedRoutePolicy::default())
        .unwrap();
    assert_eq!(routed.status, NegotiatedRouteStatus::Complete);
    assert!(routed.solution.is_some());

    let invalid = PlacementSolvePolicy {
        density_radius: Some(Real::zero()),
        ..PlacementSolvePolicy::default()
    };
    assert!(matches!(
        layout.solve_placement(&circuit, &invalid).issues.as_slice(),
        [PlacementSolveIssue::NonPositiveDensityRadius]
    ));
}

/// Use probe scores to escape a board edge with blocked approaches.
#[test]
fn exact_pin_access_feedback_moves_a_terminal_out_of_a_board_edge_trap() {
    let (circuit, mut layout) = fixture();
    layout.placements.truncate(1);
    layout.placements[0].position = p(2, 2);
    let policy = PlacementSolvePolicy {
        optimize_legal_authored_positions: true,
        pin_access: Some(PlacementPinAccessPolicy {
            probe_distance: Real::from(2),
            minimum_trace_width: Real::one(),
            minimum_clearance: Real::zero(),
        }),
        ..PlacementSolvePolicy::default()
    };

    let report = layout.solve_placement(&circuit, &policy);
    assert!(report.is_solved(), "{:?}", report.issues);
    let movement = report
        .moves
        .iter()
        .find(|movement| movement.instance.as_str() == "U1")
        .unwrap();
    assert_eq!(movement.from, p(2, 2));
    assert_eq!(movement.to, p(3, 3));
    assert_eq!(movement.authored_score.pin_access.blocked_probes, 2);
    assert_eq!(movement.accepted_score.pin_access.blocked_probes, 0);
    assert_eq!(movement.authored_score.pin_access.accessible_probes, 2);
    assert_eq!(movement.accepted_score.pin_access.accessible_probes, 4);

    let evidence = report.pin_access.as_ref().unwrap();
    assert!(evidence.issues.is_empty());
    assert_eq!(evidence.terminals.len(), 1);
    assert_eq!(evidence.terminals[0].instance.as_str(), "U1");
    assert_eq!(evidence.terminals[0].pin.as_str(), "1");
    assert_eq!(evidence.terminals[0].pad.as_str(), "1");
    assert!(
        evidence.terminals[0]
            .probes
            .iter()
            .all(|probe| probe.status == PlacementPinAccessStatus::Accessible)
    );
    assert_eq!(evidence.score(), movement.accepted_score.pin_access);

    let invalid = layout.placement_pin_access(
        &circuit,
        &PlacementPinAccessPolicy {
            probe_distance: Real::zero(),
            minimum_trace_width: Real::one(),
            minimum_clearance: Real::zero(),
        },
    );
    assert_eq!(invalid.issues, vec![PlacementPinAccessIssue::InvalidPolicy]);
    let invalid_solve = PlacementSolvePolicy {
        pin_access: Some(PlacementPinAccessPolicy {
            probe_distance: Real::one(),
            minimum_trace_width: Real::zero(),
            minimum_clearance: Real::zero(),
        }),
        ..PlacementSolvePolicy::default()
    };
    assert!(matches!(
        layout
            .solve_placement(&circuit, &invalid_solve)
            .issues
            .as_slice(),
        [PlacementSolveIssue::NonPositivePinAccessTraceWidth]
    ));
}

/// Count blocked probes and refuse a fixed curve the obstacle model cannot represent.
#[test]
fn pin_access_audit_observes_escape_policy_keepouts_and_foreign_pads() {
    let (circuit, mut layout) = fixture();
    layout.placements.truncate(2);
    layout.placements[0].position = p(5, 5);
    layout.placements[1].position = p(7, 5);
    layout.keepouts.push(PcbKeepout {
        id: KeepoutId::new("left-escape-blocker").unwrap(),
        boundary: vec![p(3, 4), p(4, 4), p(4, 6), p(3, 6)],
        scope: KeepoutScope::Copper(vec![TraceLayer(0)]),
    });
    layout.rules.escape_policies.push(EscapePolicy {
        id: EscapePolicyId::new("horizontal-only").unwrap(),
        instances: vec![CircuitInstanceId::new("U1").unwrap()],
        nets: Vec::new(),
        max_distance: Real::from(2),
        allowed_layers: vec![TraceLayer(0)],
        allowed_directions: vec![RouteDirection::Horizontal],
        allow_vias: false,
    });

    let report = layout.placement_pin_access(
        &circuit,
        &PlacementPinAccessPolicy {
            probe_distance: Real::from(2),
            minimum_trace_width: Real::one(),
            minimum_clearance: Real::zero(),
        },
    );
    assert!(report.issues.is_empty());
    let terminal = report
        .terminals
        .iter()
        .find(|terminal| terminal.instance.as_str() == "U1")
        .unwrap();
    assert_eq!(terminal.probes.len(), 4);
    assert!(
        terminal
            .probes
            .iter()
            .all(|probe| probe.status == PlacementPinAccessStatus::Blocked)
    );
    let score = report.score();
    assert!(score.evaluation_complete);
    assert_eq!(score.fully_blocked_terminals, 1);
    assert_eq!(score.blocked_probes, 5);
    assert_eq!(score.accessible_probes, 3);
    assert_eq!(score.indeterminate_probes, 0);

    let curve = RouteId::new("fixed-curve").unwrap();
    layout.routes.push(PcbRoute {
        id: curve.clone(),
        net: NetId::new("UNRELATED").unwrap(),
        layer: TraceLayer(0),
        width: Real::one(),
        segments: vec![PcbRouteSegment::CircularArc(
            ExplicitCircularArc::new(
                p(10, 10),
                Real::from(2),
                p(12, 10),
                p(10, 12),
                ArcDirection::Ccw,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .unwrap(),
        )],
    });
    let access_policy = PlacementPinAccessPolicy {
        probe_distance: Real::from(2),
        minimum_trace_width: Real::one(),
        minimum_clearance: Real::zero(),
    };
    let incomplete = layout.placement_pin_access(&circuit, &access_policy);
    assert_eq!(
        incomplete.issues,
        vec![PlacementPinAccessIssue::UnsupportedFixedRoute(
            curve.clone()
        )]
    );
    let solve = layout.solve_placement(
        &circuit,
        &PlacementSolvePolicy {
            pin_access: Some(access_policy),
            ..PlacementSolvePolicy::default()
        },
    );
    assert!(!solve.is_solved());
    assert!(solve.issues.contains(&PlacementSolveIssue::PinAccess(
        PlacementPinAccessIssue::UnsupportedFixedRoute(curve)
    )));
}

/// Change face and orientation at a fixed origin and retain both choices in the audit.
#[test]
fn retained_rotation_and_side_choices_are_searched_and_audited() {
    let (circuit, mut layout) = fixture();
    layout.placements.truncate(1);
    layout.outline.exterior = vec![p(0, 0), p(4, 0), p(4, 10), p(0, 10)]
        .try_into()
        .expect("integer polygon coordinates are strictly orderable");
    layout.placements[0].position = p(2, 5);
    layout.land_patterns[0].body.as_mut().unwrap().outline =
        vec![p(-2, -1), p(2, -1), p(2, 1), p(-2, 1)];
    let instance = layout.placements[0].instance.clone();
    layout.placement_constraints = vec![
        PlacementConstraint {
            id: PlacementConstraintId::new("u1-rotation").unwrap(),
            kind: PlacementConstraintKind::AllowedRotations {
                instance: instance.clone(),
                rotations_degrees: vec![Real::zero(), Real::from(90)],
            },
        },
        PlacementConstraint {
            id: PlacementConstraintId::new("u1-side").unwrap(),
            kind: PlacementConstraintKind::AllowedSides {
                instance: instance.clone(),
                sides: vec![BoardSide::Back],
            },
        },
        PlacementConstraint {
            id: PlacementConstraintId::new("u1-fixed").unwrap(),
            kind: PlacementConstraintKind::Fixed {
                instance,
                position: p(2, 5),
            },
        },
    ];

    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(report.is_solved(), "{:?}", report.issues);
    assert_eq!(report.placements[0].position, p(2, 5));
    assert_eq!(report.placements[0].rotation_degrees, Real::from(90));
    assert_eq!(report.placements[0].side, BoardSide::Back);
    assert_eq!(report.moves.len(), 1);
    assert_eq!(report.moves[0].from_rotation_degrees, Real::zero());
    assert_eq!(report.moves[0].to_rotation_degrees, Real::from(90));
    assert_eq!(report.moves[0].from_side, BoardSide::Front);
    assert_eq!(report.moves[0].to_side, BoardSide::Back);
    assert_eq!(report.moves[0].accepted_score.orientation_changes, 2);

    #[cfg(feature = "interchange")]
    {
        let json = serde_json::to_string(&layout.placement_constraints).unwrap();
        assert!(json.contains("AllowedRotations"));
        assert!(json.contains("AllowedSides"));
        let decoded: Vec<PlacementConstraint> = serde_json::from_str(&json).unwrap();
        assert_eq!(decoded, layout.placement_constraints);
    }
}

/// Materialize the solved board and check the component overlap rule in HyperDRC.
#[cfg(feature = "drc")]
#[test]
fn solved_placement_is_clean_under_hyperdrc_component_readiness() {
    use hypercircuit::{DrcReadinessPolicy, HyperDrcHandoff, MaterializationOptions};

    let (circuit, layout) = fixture();
    let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    let solved = report.apply_to(&layout);
    let materialized = solved
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    let readiness = HyperDrcHandoff::from_materialization(&solved, &materialized)
        .run_readiness(&DrcReadinessPolicy::default())
        .unwrap();

    assert!(
        readiness
            .violations
            .iter()
            .all(|violation| violation.check() != "authored-component-overlap"),
        "{:?}",
        readiness.violations
    );
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Carry the first strict refusal through the public placement and release
/// reports. Each of these predicates is on its equality boundary.
#[test]
fn placement_refusal_is_not_a_proved_violation() {
    use hypercircuit::{PlacementAnchor, PlacementResolutionIssue as Issue};
    let (circuit, mut layout) = fixture();
    let zero = symbolic::symbolic_zero();
    let first = layout.placements[0].instance.clone();
    let second = layout.placements[1].instance.clone();
    layout.placements[0].position = Point2::new(zero.clone(), zero.clone());
    layout.placements[1].position = p(0, 0);
    layout.placements[2].position = p(1, 0);
    let id = PlacementConstraintId::new("boundary").unwrap();
    for kind in [
        PlacementConstraintKind::AlignX {
            instances: vec![first.clone(), second.clone()],
        },
        PlacementConstraintKind::AlignY {
            instances: vec![first.clone(), second.clone()],
        },
        PlacementConstraintKind::Within {
            instance: first.clone(),
            min: p(0, 0),
            max: p(2, 2),
        },
        PlacementConstraintKind::WithinDistance {
            subject: PlacementAnchor::Instance(first.clone()),
            anchor: PlacementAnchor::Instance(layout.placements[2].instance.clone()),
            maximum: Real::one(),
        },
        PlacementConstraintKind::AllowedRotations {
            instance: first.clone(),
            rotations_degrees: vec![zero.clone()],
        },
    ] {
        layout.placement_constraints = vec![PlacementConstraint {
            id: id.clone(),
            kind,
        }];
        assert!(layout.validate(&circuit).is_valid());
        let r = layout.resolve_placement_constraints(&circuit);
        assert!(!r.is_satisfied());
        assert!(
            matches!(&r.issues[..], [Issue::Undecided{constraint,..}] if constraint == &id),
            "{:?}",
            r.issues
        );
        #[cfg(all(feature = "drc", feature = "interchange"))]
        {
            let document = hypercircuit::SemanticDocument::new(circuit.clone(), None)
                .unwrap()
                .with_pcb(layout.clone())
                .unwrap();
            assert!(
                matches!(document.release_report(hypercircuit::ReleaseOptions::default()),Err(hypercircuit::ReleaseError::UnsatisfiedPlacement(report)) if report.issues == r.issues)
            );
        }
    }
}

/// Structural validation and placement resolution must agree on the
/// constraint and the precise refusal for an undecided bound.
#[test]
fn placement_refuses_unproved_constraint_domains() {
    use hypercircuit::{LayoutValidationIssue, PlacementAnchor, PlacementResolutionIssue};
    let (circuit, mut layout) = fixture();
    let zero = symbolic::symbolic_zero();
    let instance = layout.placements[0].instance.clone();
    let constraint = PlacementConstraintId::new("domain").unwrap();
    for kind in [
        PlacementConstraintKind::Within {
            instance: instance.clone(),
            min: Point2::new(zero.clone(), Real::zero()),
            max: p(0, 1),
        },
        PlacementConstraintKind::WithinDistance {
            subject: PlacementAnchor::Instance(instance),
            anchor: PlacementAnchor::Instance(layout.placements[1].instance.clone()),
            maximum: zero,
        },
    ] {
        layout.placement_constraints = vec![PlacementConstraint {
            id: constraint.clone(),
            kind,
        }];
        let validation = layout.validate(&circuit);
        let [
            LayoutValidationIssue::UndecidedPlacementConstraint {
                constraint: id,
                needed,
                stage,
            },
        ] = validation.issues.as_slice()
        else {
            panic!("{:?}", validation.issues)
        };
        assert_eq!(id, &constraint);
        let report = layout.resolve_placement_constraints(&circuit);
        assert_eq!(report.placements, layout.placements);
        assert_eq!(
            report.issues,
            [PlacementResolutionIssue::Undecided {
                constraint: constraint.clone(),
                needed: *needed,
                stage: *stage
            }]
        );
        let solve = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
        assert_eq!(
            solve.issues,
            [PlacementSolveIssue::ConstraintResolution(
                report.issues[0].clone()
            )]
        );
    }
}

/// Unknown comparisons cannot hide a subsequent decisive mismatch or a
/// certified angle. A violated region bound suffices even if X is undecided.
#[test]
fn placement_mixed_proofs_follow_the_constraint_quantifier() {
    use hypercircuit::PlacementResolutionIssue as Issue;
    let (circuit, mut layout) = fixture();
    let zero = symbolic::symbolic_zero();
    layout.placements[1].position = Point2::new(Real::from(5) + &zero, Real::from(10));
    let first = layout.placements[0].instance.clone();
    let ids = layout
        .placements
        .iter()
        .map(|p| p.instance.clone())
        .collect();
    let make = |id, kind| PlacementConstraint {
        id: PlacementConstraintId::new(id).unwrap(),
        kind,
    };
    layout.placement_constraints = vec![
        make("x", PlacementConstraintKind::AlignX { instances: ids }),
        make(
            "region",
            PlacementConstraintKind::Within {
                instance: layout.placements[1].instance.clone(),
                min: p(5, 0),
                max: p(10, 9),
            },
        ),
        make(
            "angle",
            PlacementConstraintKind::AllowedRotations {
                instance: first,
                rotations_degrees: vec![zero, Real::zero()],
            },
        ),
    ];
    let report = layout.resolve_placement_constraints(&circuit);
    assert_eq!(
        report.issues,
        [
            Issue::MisalignedX(layout.placement_constraints[0].id.clone()),
            Issue::OutsideRegion(layout.placement_constraints[1].id.clone())
        ]
    );
}

/// A driver cycle supplies no anchor to its dependent. Keep authored positions
/// for all three, report the cycle once and avoid invented geometric violations.
#[test]
fn placement_cycle_cannot_supply_synthetic_anchors() {
    use hypercircuit::PlacementResolutionIssue as Issue;
    let (circuit, mut layout) = fixture();
    let ids = layout
        .placements
        .iter()
        .map(|p| p.instance.clone())
        .collect::<Vec<_>>();
    for (child, parent) in [(0, 1), (1, 0), (2, 0)] {
        layout.placement_constraints.push(PlacementConstraint {
            id: PlacementConstraintId::new(format!("d{child}")).unwrap(),
            kind: PlacementConstraintKind::Relative {
                instance: ids[child].clone(),
                anchor: ids[parent].clone(),
                offset: p(20, 1),
            },
        });
    }
    layout.placement_constraints.push(PlacementConstraint {
        id: PlacementConstraintId::new("region").unwrap(),
        kind: PlacementConstraintKind::Within {
            instance: ids[2].clone(),
            min: p(0, 0),
            max: p(1, 1),
        },
    });
    let report = layout.resolve_placement_constraints(&circuit);
    assert_eq!(report.issues, [Issue::RelativeCycle(ids[0].clone())]);
    assert_eq!(report.placements, layout.placements);
    layout.placement_constraints[0].kind = PlacementConstraintKind::Fixed {
        instance: ids[0].clone(),
        position: p(-20, 0),
    };
    let retry = layout.resolve_placement_constraints(&circuit);
    assert!(retry.is_satisfied());
    assert_eq!(retry.placements[2].position, p(0, 1));
}

/// The direct terminal audit must distinguish an unresolved dimension
/// from a provably invalid probe policy.
#[test]
fn placement_refuses_undecided_probe_dimensions() {
    let (circuit, layout) = fixture();
    let z = symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        compare_reals(&z, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected unresolved zero")
    };
    for (field, distance, width, clearance) in [
        ("probe_distance", z.clone(), Real::one(), Real::zero()),
        ("minimum_trace_width", Real::one(), z.clone(), Real::zero()),
        ("minimum_clearance", Real::one(), Real::one(), z),
    ] {
        let policy = PlacementPinAccessPolicy {
            probe_distance: distance,
            minimum_trace_width: width,
            minimum_clearance: clearance,
        };
        let report = layout.placement_pin_access(&circuit, &policy);
        assert!(!report.score().evaluation_complete);
        assert!(report.terminals.is_empty());
        assert_eq!(
            report.issues,
            [PlacementPinAccessIssue::UndecidedPolicy {
                field,
                needed,
                stage
            }]
        );
    }
}

/// Follow a long dependency chain on a bounded stack. Lexical instance
/// order puts the unfixed leaf first and the fixed root last.
#[cfg(not(target_family = "wasm"))]
#[test]
fn placement_deep_driver_chain_uses_bounded_stack() {
    let (mut circuit, mut layout) = fixture();
    let n = 1024;
    let id = |i| CircuitInstanceId::new(format!("I{i:04}")).unwrap();
    let mut instance = circuit.instances[0].clone();
    let mut placement = layout.placements[0].clone();
    circuit.instances.clear();
    layout.placements.clear();
    for i in 0..n {
        instance.id = id(i);
        instance.component = ComponentId::new(format!("C{i}")).unwrap();
        placement.instance = id(i);
        circuit.instances.push(instance.clone());
        layout.placements.push(placement.clone());
        let kind = if i + 1 == n {
            PlacementConstraintKind::Fixed {
                instance: id(i),
                position: p(0, 0),
            }
        } else {
            PlacementConstraintKind::Relative {
                instance: id(i),
                anchor: id(i + 1),
                offset: p(1, -1),
            }
        };
        layout.placement_constraints.push(PlacementConstraint {
            id: PlacementConstraintId::new(format!("D{i}")).unwrap(),
            kind,
        });
    }
    std::thread::Builder::new()
        .stack_size(256 * 1024)
        .spawn(move || {
            let report = layout.resolve_placement_constraints(&circuit);
            assert!(report.is_satisfied(), "{:?}", report.issues);
            for (i, placement) in report.placements.iter().enumerate() {
                let offset = (n - 1) as i64 - i as i64;
                assert_eq!(placement.position, p(offset, -offset));
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

/// Empty pad polygons and nonpositive extents cannot support placement
/// bounds. Reject the affected instances without panicking or moving them.
#[test]
fn placement_rejects_malformed_pad_envelopes() {
    let (circuit, mut layout) = fixture();
    layout.land_patterns[0].body = None;
    for shape in [
        PadShape::Polygon { vertices: vec![] },
        PadShape::Polygon {
            vertices: vec![p(0, 0), p(1, 0)],
        },
        PadShape::Circle {
            diameter: Real::from(-1),
        },
        PadShape::Rectangle {
            width: Real::one(),
            height: Real::zero(),
        },
        PadShape::RoundedRectangle {
            width: Real::one(),
            height: Real::one(),
            corner_radius: Real::one(),
        },
    ] {
        layout.land_patterns[0].pads[0].shape = shape;
        let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
        assert_eq!(
            report.issues,
            layout
                .placements
                .iter()
                .map(|p| PlacementSolveIssue::InvalidPadEnvelope {
                    instance: p.instance.clone(),
                    pad: layout.land_patterns[0].pads[0].id.clone()
                })
                .collect::<Vec<_>>()
        );
        assert!(report.moves.is_empty());
    }
}

/// Unordered extrema prevent conservative bounds. Keep the preferred
/// envelope authoritative even when smaller fallback geometry is available.
#[test]
fn placement_refuses_unordered_envelopes() {
    use hypercircuit::{
        LandPatternGraphic, LandPatternGraphicId, LandPatternGraphicPrimitive, LayerRole,
    };
    let (circuit, mut layout) = fixture();
    let mut vertices = vec![p(0, 0), p(0, 2), p(3, 1)];
    vertices[1].x = symbolic::symbolic_zero();
    layout.land_patterns[0].graphics.push(LandPatternGraphic {
        id: LandPatternGraphicId::new("court").unwrap(),
        layer: LayerRole::Courtyard,
        stroke_width: None,
        primitive: LandPatternGraphicPrimitive::Polygon {
            vertices: vertices.clone(),
            filled: false,
        },
    });
    for source in 0..3 {
        if source == 1 {
            layout.land_patterns[0].graphics.clear();
            layout.land_patterns[0].body.as_mut().unwrap().outline = vertices.clone();
        } else if source == 2 {
            layout.land_patterns[0].body = None;
            layout.land_patterns[0].pads[0].shape = PadShape::Polygon {
                vertices: vertices.clone(),
            };
        }
        let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
        assert_eq!(
            report.issues,
            layout
                .placements
                .iter()
                .map(|p| PlacementSolveIssue::IndeterminateEnvelope(p.instance.clone()))
                .collect::<Vec<_>>(),
            "source {source}"
        );
        assert!(report.moves.is_empty());
    }
}

/// With no common mounting side or angle, the grid cannot add a candidate.
/// Its symbolic pitch must never introduce a spurious board comparison error.
#[test]
fn placement_empty_orientation_intersection_skips_grid() {
    let (circuit, mut layout) = fixture();
    layout.placements[1].position = p(10, 5);
    let instance = layout.placements[0].instance.clone();
    let policy = PlacementSolvePolicy {
        grid_pitch: Real::from(20) + symbolic::symbolic_zero(),
        max_candidates_per_component: 2,
        ..Default::default()
    };
    for by_side in [true, false] {
        layout.placement_constraints = [BoardSide::Front, BoardSide::Back]
            .into_iter()
            .enumerate()
            .map(|(i, side)| PlacementConstraint {
                id: PlacementConstraintId::new(format!("choice{i}")).unwrap(),
                kind: if by_side {
                    PlacementConstraintKind::AllowedSides {
                        instance: instance.clone(),
                        sides: vec![side],
                    }
                } else {
                    PlacementConstraintKind::AllowedRotations {
                        instance: instance.clone(),
                        rotations_degrees: vec![Real::from(i as i64)],
                    }
                },
            })
            .collect();
        let report = layout.solve_placement(&circuit, &policy);
        assert!(!report.is_solved());
        assert!(report.issues.contains(&PlacementSolveIssue::NoCandidate {
            instance: instance.clone(),
            candidates_tested: 1
        }));
        assert!(
            !report
                .issues
                .iter().any(|issue| matches!(issue, PlacementSolveIssue::IndeterminateBoardContainment { instance: affected, .. } if affected == &instance))
        );
    }
}

/// A previously accepted flip or half-turn moves the off-center pad
/// from (10,5) to (8,5). The peer at (5,5) then has pad center (6,5),
/// exactly two units away. Check locked, movable and grid trials.
#[test]
fn placement_distance_uses_the_accepted_peer_transform() {
    use hypercircuit::PlacementAnchor;
    for flip in [true, false] {
        for (lock_second, require_grid) in [(true, false), (false, false), (false, true)] {
            let (circuit, mut layout) = fixture();
            layout.placements[0].position = p(9, 5);
            layout.land_patterns[0].pads[0].center = p(1, 0);
            let first = layout.placements[0].instance.clone();
            let second = layout.placements[1].instance.clone();
            let rule = |id, kind| PlacementConstraint {
                id: PlacementConstraintId::new(id).unwrap(),
                kind,
            };
            let orientation = if flip {
                PlacementConstraintKind::AllowedSides {
                    instance: first.clone(),
                    sides: vec![BoardSide::Back],
                }
            } else {
                PlacementConstraintKind::AllowedRotations {
                    instance: first.clone(),
                    rotations_degrees: vec![Real::from(180)],
                }
            };
            let peer = if flip {
                PlacementAnchor::Pad {
                    instance: first.clone(),
                    pad: PadId::new("1").unwrap(),
                }
            } else {
                PlacementAnchor::Pin {
                    instance: first.clone(),
                    pin: PinRef::new("1").unwrap(),
                }
            };
            let subject = PlacementAnchor::Pin {
                instance: second.clone(),
                pin: PinRef::new("1").unwrap(),
            };
            layout.placement_constraints = vec![
                rule(
                    "fixed",
                    PlacementConstraintKind::Fixed {
                        instance: first,
                        position: p(9, 5),
                    },
                ),
                rule("orientation", orientation),
                rule(
                    "gap",
                    PlacementConstraintKind::WithinDistance {
                        subject,
                        anchor: peer,
                        maximum: Real::from(2),
                    },
                ),
            ];
            if lock_second {
                layout.placement_constraints.push(rule(
                    "fixed-peer",
                    PlacementConstraintKind::Fixed {
                        instance: second.clone(),
                        position: p(5, 5),
                    },
                ));
            }
            if require_grid {
                // The peer must move from (5,5) to (6,5). This is still
                // inside the limit only with the accepted first orientation.
                layout.placement_constraints.push(rule(
                    "grid",
                    PlacementConstraintKind::Within {
                        instance: second,
                        min: p(6, 5),
                        max: p(6, 5),
                    },
                ));
            }
            let report = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
            assert!(
                report.is_solved(),
                "{flip} {lock_second} {require_grid}: {:?}",
                report.issues
            );
            assert_eq!(report.placements[0].transform_point(&p(1, 0)), p(8, 5));
            assert_eq!(
                report.placements[1].position,
                if require_grid { p(6, 5) } else { p(5, 5) }
            );
            assert_eq!(report.moves.len(), if require_grid { 2 } else { 1 });
            let applied = report.apply_to(&layout);
            assert!(
                applied
                    .resolve_placement_constraints(&circuit)
                    .is_satisfied()
            );
        }
    }
}

/// A locked origin may already satisfy the first listed angle. A later
/// undecidable duplicate must not invalidate a completed original trial.
#[test]
fn placement_stops_before_unused_locked_angles() {
    let (circuit, mut layout) = fixture();
    layout.placements[1].position = p(10, 5);
    let instance = layout.placements[0].instance.clone();
    layout.placement_constraints = vec![
        PlacementConstraint {
            id: PlacementConstraintId::new("locked").unwrap(),
            kind: PlacementConstraintKind::Fixed {
                instance: instance.clone(),
                position: p(5, 5),
            },
        },
        PlacementConstraint {
            id: PlacementConstraintId::new("angles").unwrap(),
            kind: PlacementConstraintKind::AllowedRotations {
                instance,
                rotations_degrees: vec![Real::zero(), symbolic::symbolic_zero()],
            },
        },
    ];
    for (optimize, limit) in [(false, 100), (true, 1)] {
        let policy = PlacementSolvePolicy {
            optimize_legal_authored_positions: optimize,
            max_candidates_per_component: limit,
            ..Default::default()
        };
        let report = layout.solve_placement(&circuit, &policy);
        assert!(report.is_solved(), "{:?}", report.issues);
        assert!(report.moves.is_empty());
    }
}

/// The only available grid trial is the origin. Comparing either next
/// coordinate to 20 would require an irrelevant symbolic decision.
#[test]
fn placement_does_not_probe_past_the_candidate_limit() {
    let (circuit, mut layout) = fixture();
    layout.placements[1].position = p(10, 5);
    let policy = PlacementSolvePolicy {
        optimize_legal_authored_positions: true,
        grid_pitch: Real::from(20) + symbolic::symbolic_zero(),
        max_candidates_per_component: 2,
        ..Default::default()
    };
    let report = layout.solve_placement(&circuit, &policy);
    assert!(report.is_solved(), "{:?}", report.issues);
    assert!(report.moves.is_empty());
}

/// A refused origin test is a constraint decision. Board containment of
/// every rectangular envelope in this fixture is independently decidable.
#[test]
fn placement_attributes_a_refused_candidate_to_its_constraint() {
    let (circuit, mut layout) = fixture();
    layout.placements[1].position = p(10, 5);
    let instance = layout.placements[0].instance.clone();
    let id = PlacementConstraintId::new("bound").unwrap();
    layout.placement_constraints = vec![PlacementConstraint {
        id: id.clone(),
        kind: PlacementConstraintKind::Within {
            instance: instance.clone(),
            min: Point2::new(Real::from(5) + symbolic::symbolic_zero(), Real::zero()),
            max: p(15, 10),
        },
    }];
    let report = layout.solve_placement(
        &circuit,
        &PlacementSolvePolicy {
            max_candidates_per_component: 1,
            ..Default::default()
        },
    );
    assert!(!report.is_solved());
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = compare_reals(
        &(Real::from(5) + symbolic::symbolic_zero()),
        &Real::from(5),
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("expected an undecided minimum")
    };
    assert_eq!(
        report.issues[0],
        PlacementSolveIssue::UndecidedConstraint {
            instance,
            constraint: id,
            needed,
            stage
        }
    );
    assert!(report.issues.iter().all(|issue| !matches!(
        issue,
        PlacementSolveIssue::IndeterminateBoardContainment { .. }
    )));
}

/// Clearance equality on X is undecided. Separation on Y is nevertheless
/// sufficient, while aligned boxes require the original arithmetic decision.
#[test]
fn placement_uses_any_proved_separating_axis() {
    let (circuit, mut layout) = fixture();
    let policy = PlacementSolvePolicy {
        clearance: Real::one() + symbolic::symbolic_zero(),
        max_candidates_per_component: 1,
        ..Default::default()
    };
    layout.placements[1].position = p(8, 13);
    let clear = layout.solve_placement(&circuit, &policy);
    assert!(clear.is_solved(), "{:?}", clear.issues);
    assert!(clear.moves.is_empty());
    layout.placements[1].position = p(8, 5);
    let refused = layout.solve_placement(&circuit, &policy);
    assert!(!refused.is_solved());
    assert!(
        matches!(&refused.issues[0],PlacementSolveIssue::UndecidedClearance{instance,other,..} if instance.as_str()=="U1" && other.as_str()=="U2")
    );
    assert!(!refused.issues.iter().any(|issue| matches!(
        issue,
        PlacementSolveIssue::IndeterminateBoardContainment { .. }
    )));
}

/// A collinear body has zero box height. The board query rejects the
/// input with an explicit geometry error before classifying containment.
#[test]
fn placement_keeps_invalid_box_errors() {
    let (circuit, mut layout) = fixture();
    layout.land_patterns[0].body.as_mut().unwrap().outline = vec![p(-1, 0), p(0, 0), p(1, 0)];
    let report = layout.solve_placement(
        &circuit,
        &PlacementSolvePolicy {
            max_candidates_per_component: 1,
            ..Default::default()
        },
    );
    assert!(!report.is_solved());
    for placement in &layout.placements {
        assert!(
            report
                .issues
                .contains(&PlacementSolveIssue::BoardQueryFailed {
                    instance: placement.instance.clone(),
                    source: hypercircuit::BoardBoundaryGeometryError::InvalidBox
                })
        );
    }
    assert!(!report.issues.iter().any(|issue| matches!(
        issue,
        PlacementSolveIssue::IndeterminateBoardContainment { .. }
    )));
}

/// The left side of U1's box is symbolically zero. A missing point-location
/// proof must reach placement with the same cause as the direct query.
#[test]
fn placement_retains_board_query_uncertainty() {
    let (circuit, mut layout) = fixture();
    let zero = symbolic::symbolic_zero();
    layout.placements[0].position.x = Real::one() + zero.clone();
    let instance = layout.placements[0].instance.clone();
    let policy = hyperlimit::PredicatePolicy::STRICT;
    let boundary = layout
        .outline
        .boundary_geometry(policy)
        .certified()
        .unwrap()
        .unwrap();
    let lower = Point2::new(zero.clone(), 4.into());
    let upper = Point2::new(Real::from(2) + zero, 6.into());
    let direct = boundary
        .contains_axis_aligned_box(&lower, &upper, policy)
        .certified()
        .unwrap()
        .unwrap();
    let hypercurve::Classification::Uncertain(reason) = direct else {
        panic!("strict left edge must be undecided, got {direct:?}");
    };
    let report = layout.solve_placement(
        &circuit,
        &PlacementSolvePolicy {
            max_candidates_per_component: 1,
            ..Default::default()
        },
    );
    assert!(!report.is_solved());
    assert!(
        report
            .issues
            .contains(&PlacementSolveIssue::IndeterminateBoardContainment { instance, reason }),
        "{:?}",
        report.issues
    );
}
