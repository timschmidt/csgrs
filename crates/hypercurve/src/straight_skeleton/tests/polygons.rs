//! Terminal ridges, split provenance and simultaneous contacts on line contours.

use super::*;

/// Pin the square's equal-time collapse to its center and inspect the resulting graph.
#[test]
fn square_collapses_to_one_exact_center_event() {
    let evidence = contour(&[(0, 0), (2, 0), (2, 2), (0, 2)])
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.event_count(), 1);
    assert_eq!(evidence.simultaneous_event_count(), 1);
    let skeleton = evidence.skeleton().unwrap();
    assert_eq!(skeleton.nodes().len(), 5);
    assert_eq!(skeleton.arcs().len(), 4);
    let center = skeleton.nodes().last().unwrap();
    assert_eq!(center.point(), &Point2::new(r(1), r(1)));
    assert_eq!(center.time(), &r(1));
}

/// The four-by-two rectangle leaves a ridge between its two time-one terminal nodes.
#[test]
fn rectangle_retains_the_terminal_ridge() {
    let evidence = contour(&[(0, 0), (4, 0), (4, 2), (0, 2)])
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    let skeleton = evidence.skeleton().unwrap();
    assert_eq!(skeleton.nodes().len(), 6);
    assert_eq!(skeleton.arcs().len(), 5);
    assert!(
        skeleton
            .arcs()
            .iter()
            .any(|arc| arc.kind() == &StraightSkeletonArcKind2::TerminalRidge)
    );
    let mut ridges = skeleton
        .arcs()
        .iter()
        .filter(|arc| arc.kind() == &StraightSkeletonArcKind2::TerminalRidge);
    let ridge = ridges.next().unwrap();
    assert!(ridges.next().is_none());
    let endpoints = [ridge.start_node(), ridge.end_node()].map(|index| &skeleton.nodes()[index]);
    for x in [1, 3] {
        assert!(
            endpoints
                .iter()
                .any(|node| node.point() == &Point2::from_values(x, 1) && node.time() == &r(1))
        );
    }
    assert_eq!(skeleton.maximum_time(), &r(1));
}

/// Reverse the two-unit square and check that the final node still lies at (1, 1).
#[test]
fn clockwise_square_has_the_same_exact_collapse() {
    let evidence = contour(&[(0, 0), (0, 2), (2, 2), (2, 0)])
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    let skeleton = evidence.skeleton().unwrap();
    assert_eq!(
        skeleton.nodes().last().unwrap().point(),
        &Point2::new(r(1), r(1))
    );
}

/// Subdivide a square side in both orientations. The graph has five nodes while its evidence
/// counts all five authored edges.
#[test]
fn codirected_collinear_source_edges_are_normalized_exactly() {
    for points in [
        &[(0, 0), (1, 0), (2, 0), (2, 2), (0, 2)][..],
        &[(0, 2), (2, 2), (2, 0), (1, 0), (0, 0)][..],
    ] {
        let evidence = contour(points)
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
        assert_eq!(evidence.source_edge_count(), 5);
        assert_eq!(evidence.skeleton().unwrap().nodes().len(), 5);
    }
}

/// Check the L's vertex event at (1/2, 1/2), time 1/2, where two terminal ridges meet.
#[test]
fn non_general_position_l_shape_materializes_terminal_vertex_event() {
    let evidence = contour(&[(0, 0), (3, 0), (3, 1), (1, 1), (1, 3), (0, 3)])
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.vertex_event_count(), 1);
    let skeleton = evidence.skeleton().unwrap();
    let two = r(2);
    let half = (r(1) / two).unwrap();
    let event = skeleton
        .nodes()
        .iter()
        .find(|node| matches!(node.kind(), StraightSkeletonNodeKind2::VertexEvent { .. }))
        .unwrap();
    assert_eq!(event.point(), &Point2::new(half.clone(), half.clone()));
    assert_eq!(event.time(), &half);
    assert_eq!(
        skeleton
            .arcs()
            .iter()
            .filter(|arc| arc.kind() == &StraightSkeletonArcKind2::TerminalRidge)
            .count(),
        2
    );
}

/// Locate the moving reflex junction on source edge zero at (87/4, 7/4), time 7/4, then check
/// its source indices and graph connectivity references.
#[test]
fn general_position_concave_polygon_materializes_exact_split_topology() {
    let source = contour(&[
        (0, 0),
        (30, 0),
        (30, 24),
        (20, 24),
        (20, 7),
        (17, 11),
        (17, 24),
        (0, 24),
    ]);
    let global_contacts = source
        .straight_skeleton_global_contact_events_with_policy(&CurveContext::STRICT)
        .unwrap();
    let Classification::Decided(global_contacts) = global_contacts else {
        panic!("line split candidates must be decided: {global_contacts:?}");
    };
    assert!(global_contacts.iter().any(|event| matches!(
        event.kind(),
        StraightSkeletonGlobalContactKind2::Split {
            left_source_edge: 3,
            right_source_edge: 4,
            hit_source_edge: 0,
            ..
        }
    )));
    let evidence = source
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.split_event_count(), 1);
    let skeleton = evidence.skeleton().unwrap();
    let four = r(4);
    let split_time = (r(7) / &four).unwrap();
    let split_x = (r(87) / four).unwrap();
    assert!(skeleton.nodes().iter().any(|node| {
        node.point() == &Point2::new(split_x.clone(), split_time.clone())
            && node.time() == &split_time
            && matches!(
                node.kind(),
                StraightSkeletonNodeKind2::SplitEvent {
                    left_source_edge: 3,
                    right_source_edge: 4,
                    hit_source_edge: 0,
                }
            )
    }));
    assert!(skeleton.arcs().iter().all(|arc| {
        arc.start_node() < skeleton.nodes().len()
            && arc.end_node() < skeleton.nodes().len()
            && arc.start_node() != arc.end_node()
    }));
}

/// The lower-left 3–4–5 chamfer vanishes at time six. The polygon query
/// still reports the original reflex corner hitting the bottom edge at time seven.
#[test]
fn line_contact_query_reports_split_after_an_earlier_edge_collapse() {
    let source = contour(&[
        (3, 0),
        (120, 0),
        (120, 96),
        (80, 96),
        (80, 28),
        (68, 44),
        (68, 96),
        (0, 96),
        (0, 4),
    ]);
    let evidence = source.straight_skeleton().unwrap();
    let graph = evidence.skeleton().unwrap();
    assert!(graph.nodes().iter().any(|node| node.time() == &r(6)
        && node.point() == &Point2::from_values(6, 6)
        && matches!(node.kind(), StraightSkeletonNodeKind2::EdgeEvent { collapsed_source_edges }
                if collapsed_source_edges == &[8])));
    let contacts = source.straight_skeleton_global_contact_events().unwrap();
    let [split] = contacts.as_slice() else {
        panic!("expected one split: {contacts:?}")
    };
    assert_eq!(split.time(), &r(7));
    assert_eq!(split.point(), &Point2::from_values(87, 7));
    assert_eq!(
        split.kind(),
        &StraightSkeletonGlobalContactKind2::Split {
            source_vertex: 4,
            left_source_edge: 3,
            right_source_edge: 4,
            hit_source_edge: 0,
        }
    );
    workspaces::growing::<StraightSkeletonGlobalContactEvent2, _>(|| {
        source.straight_skeleton_global_contact_events()
    });
}

/// A terminal vertex contact can share a node with an already recorded line split.
/// Reading the graph must preserve that split and its original support indices.
#[test]
fn line_contact_query_retains_a_split_in_a_shared_event_node() {
    let source = contour(&[
        (0, 0),
        (30, 0),
        (30, 24),
        (20, 24),
        (20, 7),
        (17, 11),
        (17, 24),
        (0, 24),
    ]);
    let mut graph = source.straight_skeleton().unwrap().into_skeleton().unwrap();
    let time = (r(7) / r(4)).unwrap();
    let point = Point2::new((r(87) / r(4)).unwrap(), time.clone());
    let expected = StraightSkeletonGlobalContactEvent2 {
        time: time.clone(),
        point: point.clone(),
        kind: StraightSkeletonGlobalContactKind2::Split {
            source_vertex: 4,
            left_source_edge: 3,
            right_source_edge: 4,
            hit_source_edge: 0,
        },
    };
    assert_eq!(
        graph.line_split_contacts().unwrap(),
        std::slice::from_ref(&expected)
    );
    let index = terminal_vertex_node(
        &mut graph.nodes,
        point,
        &time,
        vec![0, 3, 4],
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert!(matches!(
        graph.nodes[index].kind(),
        StraightSkeletonNodeKind2::EventCluster { .. }
    ));
    assert_eq!(skeleton_split_event_count(&graph), 1);
    assert_eq!(graph.line_split_contacts().unwrap(), [expected]);
}

/// Reverse the concave split fixture and require a completed graph with one split event.
#[test]
fn clockwise_general_position_concave_polygon_completes() {
    let evidence = contour(&[
        (0, 24),
        (17, 24),
        (17, 11),
        (20, 7),
        (20, 24),
        (30, 24),
        (30, 0),
        (0, 0),
    ])
    .straight_skeleton_with_policy(&CurveContext::STRICT)
    .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.split_event_count(), 1);
    assert!(evidence.skeleton().is_some());
}

/// Check completion on polygons with simultaneous contacts and require every arc to reference
/// two distinct graph nodes.
#[test]
fn non_general_position_line_fixtures_complete_exactly() {
    let fixtures: &[(&str, &[(i32, i32)])] = &[
        (
            "u",
            &[
                (0, 0),
                (6, 0),
                (6, 6),
                (4, 6),
                (4, 2),
                (2, 2),
                (2, 6),
                (0, 6),
            ],
        ),
        (
            "t",
            &[
                (0, 0),
                (6, 0),
                (6, 2),
                (4, 2),
                (4, 6),
                (2, 6),
                (2, 2),
                (0, 2),
            ],
        ),
        (
            "cross",
            &[
                (2, 0),
                (4, 0),
                (4, 2),
                (6, 2),
                (6, 4),
                (4, 4),
                (4, 6),
                (2, 6),
                (2, 4),
                (0, 4),
                (0, 2),
                (2, 2),
            ],
        ),
        (
            "asymmetric_u",
            &[
                (0, 0),
                (9, 0),
                (9, 7),
                (6, 7),
                (6, 2),
                (2, 2),
                (2, 5),
                (0, 5),
            ],
        ),
    ];
    for (name, points) in fixtures {
        let evidence = contour(points)
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{name}: {:?}",
            evidence.blocker()
        );
        let skeleton = evidence.skeleton().unwrap();
        assert!(skeleton.arcs().iter().all(|arc| {
            arc.start_node() < skeleton.nodes().len()
                && arc.end_node() < skeleton.nodes().len()
                && arc.start_node() != arc.end_node()
        }));
    }
}

/// Pin the bridge's time-one terminal ridge and the two vertex transitions across the completed
/// time groups.
#[test]
fn nonterminal_bridge_collapse_splits_into_two_live_cycles() {
    let evidence = contour(&[
        (0, 0),
        (4, 0),
        (4, 1),
        (8, 1),
        (8, 0),
        (12, 0),
        (12, 4),
        (8, 4),
        (8, 3),
        (4, 3),
        (4, 4),
        (0, 4),
    ])
    .straight_skeleton_with_policy(&CurveContext::STRICT)
    .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.vertex_event_count(), 2);
    assert_eq!(evidence.event_count(), 2);
    let skeleton = evidence.skeleton().unwrap();
    assert!(skeleton.arcs().iter().any(|arc| {
        arc.kind() == &StraightSkeletonArcKind2::TerminalRidge
            && skeleton.nodes()[arc.start_node()].time() == &r(1)
            && skeleton.nodes()[arc.end_node()].time() == &r(1)
    }));
}

/// Reverse the bridge fixture and require both vertex transitions to survive orientation
/// reversal.
#[test]
fn clockwise_nonterminal_bridge_collapse_completes() {
    let evidence = contour(&[
        (0, 4),
        (4, 4),
        (4, 3),
        (8, 3),
        (8, 4),
        (12, 4),
        (12, 0),
        (8, 0),
        (8, 1),
        (4, 1),
        (4, 0),
        (0, 0),
    ])
    .straight_skeleton_with_policy(&CurveContext::STRICT)
    .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.vertex_event_count(), 2);
}

/// Require eight incident source edges at the shared vertex event at (6, 7), time one.
#[test]
fn same_point_nonterminal_multi_vertex_event_splits_four_live_cycles() {
    let evidence = contour(&[
        (4, 0),
        (8, 0),
        (8, 4),
        (7, 4),
        (7, 6),
        (9, 6),
        (9, 5),
        (13, 5),
        (13, 9),
        (9, 9),
        (9, 8),
        (7, 8),
        (7, 10),
        (8, 10),
        (8, 14),
        (4, 14),
        (4, 10),
        (5, 10),
        (5, 8),
        (3, 8),
        (3, 9),
        (-1, 9),
        (-1, 5),
        (3, 5),
        (3, 6),
        (5, 6),
        (5, 4),
        (4, 4),
    ])
    .straight_skeleton_with_policy(&CurveContext::STRICT)
    .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(evidence.vertex_event_count(), 5);
    assert_eq!(evidence.event_count(), 2);
    let center = evidence
        .skeleton()
        .unwrap()
        .nodes()
        .iter()
        .find(|node| node.point() == &Point2::new(r(6), r(7)) && node.time() == &r(1))
        .unwrap();
    assert!(matches!(
        center.kind(),
        StraightSkeletonNodeKind2::VertexEvent {
            incident_source_edges,
            ..
        } if incident_source_edges.len() == 8
    ));
}
