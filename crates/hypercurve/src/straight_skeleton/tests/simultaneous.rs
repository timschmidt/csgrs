//! Merge time groups and shared nodes without losing incidence or transitions.

use super::*;
use std::collections::BTreeMap;

/// Opposite ends of a six-by-two rectangle collapse at time one. A second
/// candidate with an undecided time, a different time, or a stale cycle
/// position must retain the corresponding cause of failure.
#[test]
fn rectangle_edge_collapse_group_preserves_time_and_topology_evidence() {
    let source = contour(&[(0, 0), (6, 0), (6, 2), (0, 2)]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let provisional = policy == CurveContext::APPROXIMATE_512;
        for (second_time, second_position, blocker, consumed_terminal) in [
            (
                r(1) + crate::test_support::terminally_unresolved_zero(),
                3,
                (!provisional).then_some(StraightSkeletonBlocker2::UncertainEventOrdering),
                provisional,
            ),
            (
                r(1),
                4,
                Some(StraightSkeletonBlocker2::InvalidSplitTopology),
                false,
            ),
            (
                r(2),
                3,
                Some(StraightSkeletonBlocker2::DegenerateSimultaneousEvents),
                false,
            ),
            (r(1), 3, None, false),
        ] {
            let (records, mut nodes, mut cycle) =
                initial_shape_preserving_state(&source, RealSign::Positive);
            let candidates = [
                EdgeEventCandidate2 {
                    active_index: 1,
                    time: r(1),
                    point: Point2::new(r(5), r(1)),
                },
                EdgeEventCandidate2 {
                    active_index: second_position,
                    time: second_time,
                    point: Point2::new(r(1), r(1)),
                },
            ];
            let mut arcs = Vec::new();
            let receipt = crate::evaluate_under(policy.predicate_policy(), || {
                apply_shape_preserving_edge_collapses(
                    &mut nodes,
                    &mut arcs,
                    &records,
                    &mut cycle,
                    &candidates,
                    RealSign::Positive,
                    &policy,
                )
                .unwrap()
            });
            assert_eq!(!receipt.is_certified(), consumed_terminal);
            let result = receipt.into_unverified();
            match blocker {
                Some(expected) => assert_eq!(result.unwrap_err(), expected),
                None => {
                    let advance = result.unwrap();
                    assert_eq!(advance.time, r(1));
                    assert_eq!(advance.collapsed_supports, [1, 3]);
                    assert_eq!(advance.event_nodes.len(), 2);
                    for (node, candidate) in advance.event_nodes.iter().zip(candidates) {
                        assert_eq!(nodes[*node].point, candidate.point);
                        assert_eq!(
                            nodes[*node].kind,
                            StraightSkeletonNodeKind2::EdgeEvent {
                                collapsed_source_edges: vec![candidate.active_index],
                            }
                        );
                    }
                }
            }
        }
    }
}

/// A new junction across the cycle seam needs the same collapse node for each
/// removed support. Missing incidence and conflicting nodes have distinct blockers.
#[test]
fn surviving_pair_requires_a_complete_collapse_chain() {
    let cycle = ActiveShapePreservingCycle2 {
        supports: vec![2, 3, 4, 5],
        junctions: Vec::from([7, 8, 9, 10].map(Junction::at)),
    };
    let propagate = |(left, right), collapses: BTreeMap<usize, usize>| {
        let events = cycle
            .supports
            .iter()
            .map(|id| collapses.get(id).copied())
            .collect::<Vec<_>>();
        let position = |id| {
            cycle
                .supports
                .iter()
                .position(|s| *s == id)
                .unwrap_or(usize::MAX)
        };
        cycle
            .bridge(position(left), position(right), &events)
            .map(|j| j.start)
    };
    assert_eq!(propagate((2, 3), BTreeMap::new()), Ok(8));
    assert_eq!(propagate((4, 3), BTreeMap::from([(5, 9), (2, 9)])), Ok(9));
    assert_eq!(
        propagate((4, 3), BTreeMap::from([(5, 9), (2, 10)])),
        Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)
    );
    for pair in [(4, 3), (7, 3), (4, 7)] {
        assert_eq!(
            propagate(pair, BTreeMap::from([(5, 9)])),
            Err(StraightSkeletonBlocker2::InvalidSplitTopology)
        );
    }
    assert_eq!(
        propagate(
            (4, 7),
            cycle.supports.iter().map(|&support| (support, 9)).collect()
        ),
        Err(StraightSkeletonBlocker2::InvalidSplitTopology)
    );
}

/// Require a splice and an independent collapse at one space-time point to retain both
/// transitions in the same node.
#[test]
fn coincident_independent_splice_and_edge_collapse_share_one_graph_node() {
    let fifth = r(5);
    let records = vec![
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(0), r(0)),
                signed_radius: r(1),
            },
            provenance: StraightSkeletonSupportProvenance2::SpliceArc {
                splice_node: 0,
                left_source_edge: 0,
                right_source_edge: 1,
            },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(5), r(0)),
                signed_radius: r(8),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 2 },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Line {
                normal_x: r(1),
                normal_y: r(0),
                constant: r(-1),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 3 },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Line {
                normal_x: r(0),
                normal_y: r(1),
                constant: r(-7),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 4 },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Line {
                normal_x: -(r(3) / &fifth).unwrap(),
                normal_y: -(r(4) / fifth).unwrap(),
                constant: (r(-53) / r(5)).unwrap(),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 5 },
        },
    ];
    let mut records = records;
    let mut nodes = vec![
        StraightSkeletonNode2 {
            point: Point2::new(r(0), r(0)),
            time: r(1),
            kind: StraightSkeletonNodeKind2::SpliceEvent {
                source_vertex: 1,
                left_source_edge: 0,
                right_source_edge: 1,
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new((r(9) / r(5)).unwrap(), (r(12) / r(5)).unwrap()),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(10), r(10)),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(3), r(-3)),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(15), r(-3)),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(-10), r(-10)),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
    ];
    let cycle = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2, 3, 4],
        junctions: Vec::from([5, 1, 2, 3, 4].map(Junction::at)),
    };
    let topology = vec![RecordedTopologyEvent2::Splice(RecordedSpliceEvent2 {
        left_support: 0,
        right_support: 1,
        time: r(7),
        point: Point2::new(r(6), r(0)),
    })];
    let collapsing = vec![EdgeEventCandidate2 {
        active_index: 3,
        time: r(7),
        point: Point2::new(r(6), r(0)),
    }];
    // The splice must not survive as a partial success when the tied
    // collapse cannot be saved, assigned to a child or queued there.
    let run = || {
        apply_independent_shape_preserving_events(
            &mut nodes.clone(),
            &mut Vec::new(),
            &mut records.clone(),
            cycle.trial_copy().unwrap(),
            &topology,
            &collapsing,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
    };
    for attempt in [
        storage::refuse_workspace_for::<StableShapePreservingEdgeEvent2, _>(1, run),
        storage::refuse_workspace_for::<Vec<EdgeEventCandidate2>, _>(1, run),
        storage::interrupt_growth::<EdgeEventCandidate2, _>(0, None, run),
    ] {
        assert!(matches!(
            attempt,
            Err(crate::CurveError::StorageUnavailable)
        ));
    }
    let mut arcs = Vec::new();
    let cycles = apply_independent_shape_preserving_events(
        &mut nodes,
        &mut arcs,
        &mut records,
        cycle,
        &topology,
        &collapsing,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(cycles.len(), 1);
    assert_eq!(cycles[0].supports.len(), 5);
    assert!(!cycles[0].supports.contains(&3));
    let clustered = nodes
        .iter()
        .filter(|node| node.point() == &Point2::new(r(6), r(0)) && node.time() == &r(7))
        .collect::<Vec<_>>();
    assert_eq!(clustered.len(), 1);
    let StraightSkeletonNodeKind2::EventCluster { events } = clustered[0].kind() else {
        panic!("coincident events must share an explicit cluster node");
    };
    assert!(
        events
            .iter()
            .any(|event| matches!(event, StraightSkeletonNodeKind2::SupportSpliceEvent { .. }))
    );
    assert!(events.iter().any(|event| {
        event
            == &StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![4],
            }
    }));
    assert_eq!(arcs.len(), 3);
}

/// Apply two splices at different positions in one time group and check their shared support
/// survives in the cycle.
#[test]
fn distinct_same_time_splices_can_share_a_surviving_support() {
    let mut records = vec![
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(0), r(0)),
                signed_radius: r(1),
            },
            provenance: StraightSkeletonSupportProvenance2::SpliceArc {
                splice_node: 0,
                left_source_edge: 0,
                right_source_edge: 1,
            },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(5), r(0)),
                signed_radius: r(8),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 2 },
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(10), r(0)),
                signed_radius: r(1),
            },
            provenance: StraightSkeletonSupportProvenance2::SpliceArc {
                splice_node: 1,
                left_source_edge: 3,
                right_source_edge: 4,
            },
        },
    ];
    let mut nodes = vec![
        StraightSkeletonNode2 {
            point: Point2::new(r(0), r(0)),
            time: r(1),
            kind: StraightSkeletonNodeKind2::SpliceEvent {
                source_vertex: 1,
                left_source_edge: 0,
                right_source_edge: 1,
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(10), r(0)),
            time: r(1),
            kind: StraightSkeletonNodeKind2::SpliceEvent {
                source_vertex: 4,
                left_source_edge: 3,
                right_source_edge: 4,
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new((r(9) / r(5)).unwrap(), (r(12) / r(5)).unwrap()),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new((r(41) / r(5)).unwrap(), (r(12) / r(5)).unwrap()),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new(r(5), r(-10)),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
    ];
    let cycle = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2],
        junctions: Vec::from([4, 2, 3].map(Junction::at)),
    };
    let topology = vec![
        RecordedTopologyEvent2::Splice(RecordedSpliceEvent2 {
            left_support: 0,
            right_support: 1,
            time: r(7),
            point: Point2::new(r(6), r(0)),
        }),
        RecordedTopologyEvent2::Splice(RecordedSpliceEvent2 {
            left_support: 1,
            right_support: 2,
            time: r(7),
            point: Point2::new(r(4), r(0)),
        }),
    ];
    let mut arcs = Vec::new();
    let cycles = apply_independent_shape_preserving_events(
        &mut nodes,
        &mut arcs,
        &mut records,
        cycle,
        &topology,
        &[],
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(cycles.len(), 1);
    assert_eq!(cycles[0].supports.len(), 5);
    assert_eq!(arcs.len(), 2);
    assert_eq!(
        nodes
            .iter()
            .filter(|node| matches!(
                node.kind(),
                StraightSkeletonNodeKind2::SupportSpliceEvent { .. }
            ))
            .count(),
        2
    );
}

/// Check the moving square's finite endpoints before all four supports vanish together at time
/// one.
#[test]
fn recorded_support_scheduler_groups_the_exact_next_event() {
    let geometries = [
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(1),
            constant: r(0),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(-1),
            normal_y: r(0),
            constant: r(-2),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(-1),
            constant: r(-2),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(1),
            normal_y: r(0),
            constant: r(0),
        },
    ];
    let records = geometries
        .into_iter()
        .enumerate()
        .map(|(source_edge, geometry)| ShapePreservingSupportRecord2 {
            geometry,
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
        })
        .collect::<Vec<_>>();
    let mut nodes = [
        Point2::new(r(0), r(0)),
        Point2::new(r(2), r(0)),
        Point2::new(r(2), r(2)),
        Point2::new(r(0), r(2)),
    ]
    .into_iter()
    .enumerate()
    .map(|(source_vertex, point)| StraightSkeletonNode2 {
        point,
        time: Real::zero(),
        kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
    })
    .collect::<Vec<_>>();
    let mut arcs = Vec::new();
    let mut active = source_cycle(4).unwrap();
    let half = (r(1) / r(2)).unwrap();
    let endpoints = active_shape_preserving_edge_endpoints_at_time(
        &active,
        &records,
        &nodes,
        0,
        &half,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap()
    .unwrap();
    assert_eq!(endpoints.0, Point2::new(half.clone(), half.clone()));
    assert_eq!(endpoints.1, Point2::new(r(2) - &half, half.clone()));
    assert!(
        active_shape_preserving_edge_contains_point_at_time(
            &active,
            &records,
            &nodes,
            0,
            &Point2::new(r(1), half.clone()),
            &half,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap()
    );
    assert!(
        !active_shape_preserving_edge_contains_point_at_time(
            &active,
            &records,
            &nodes,
            0,
            &Point2::new(r(3), half.clone()),
            &half,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap()
    );
    let advance = advance_shape_preserving_cycle_to_next_edge_event(
        &mut nodes,
        &mut arcs,
        &records,
        &mut active,
        &Real::zero(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(advance.time, r(1));
    assert_eq!(advance.collapsed_supports, vec![0, 1, 2, 3]);
    assert_eq!(advance.event_nodes.len(), 1);
    assert!(active.supports.is_empty());
    assert!(active.junctions.is_empty());
    assert_eq!(
        nodes[advance.event_nodes[0]].point(),
        &Point2::new(r(1), r(1))
    );
    assert_eq!(arcs.len(), 4);
}

/// A terminal vertex retains its incident supports when one of its recorded collapses
/// is reclassified as a bubble, including when another transition records that collapse.
#[test]
fn bubble_reclassification_preserves_shared_vertex_incidence() {
    let mut nodes = vec![StraightSkeletonNode2 {
        point: Point2::from_values(2, 3),
        time: r(1),
        kind: StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![2, 4],
        },
    }];
    terminal_vertex_node(
        &mut nodes,
        Point2::from_values(2, 3),
        &r(1),
        vec![1, 2, 4],
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    let kind = &mut nodes[0].kind;
    assert!(node_kind_contains_source_collapse(kind, 4));
    merge_straight_skeleton_node_kind(
        kind,
        StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![4, 7],
        },
    )
    .unwrap()
    .unwrap();
    let before = kind.clone();
    assert!(!replace_source_collapse_with_bubble(kind, 1).unwrap());
    assert_eq!(*kind, before);
    assert!(replace_source_collapse_with_bubble(kind, 4).unwrap());
    let StraightSkeletonNodeKind2::EventCluster { events } = kind else {
        panic!("vertex contact and bubble share one node")
    };
    assert_eq!(events.len(), 3);
    assert!(events.contains(&StraightSkeletonNodeKind2::VertexEvent {
        incident_source_edges: vec![1, 2, 4],
        collapsed_source_edges: vec![2]
    }));
    assert!(events.contains(&StraightSkeletonNodeKind2::EdgeEvent {
        collapsed_source_edges: vec![7]
    }));
    assert!(events.contains(&StraightSkeletonNodeKind2::BubbleEvent { source_edge: 4 }));
    assert!(!node_kind_contains_source_collapse(kind, 4));
    assert!(!replace_source_collapse_with_bubble(kind, 4).unwrap());
}

/// A two-line child may end in a ridge only at simultaneous points of its
/// opposed live supports. Exercise invalid records and unresolved predicates
/// at the general scheduler's completion boundary.
#[test]
fn terminal_line_child_requires_live_ridge_incidence() {
    let hidden = crate::test_support::terminally_unresolved_zero();
    let time = r(2);
    use StraightSkeletonBlocker2::{
        InvalidSplitTopology, UncertainEventOrdering, UncertainWavefrontRelation,
    };
    for (nx, c, node_time, end_x, expected) in [
        (-1, r(-4), time.clone(), r(2), None),
        (-1, r(-5), time.clone(), r(2), Some(InvalidSplitTopology)),
        (1, r(0), time.clone(), r(2), Some(InvalidSplitTopology)),
        (-1, r(-4), r(1), r(2), Some(InvalidSplitTopology)),
        (-1, r(-4), time.clone(), r(3), Some(InvalidSplitTopology)),
        (
            -1,
            r(-4) + &hidden,
            time.clone(),
            r(2),
            Some(UncertainWavefrontRelation),
        ),
        (
            -1,
            r(-4),
            &time + &hidden,
            r(2),
            Some(UncertainEventOrdering),
        ),
        (
            -1,
            r(-4),
            time.clone(),
            r(2) + &hidden,
            Some(UncertainWavefrontRelation),
        ),
    ] {
        let mut records = [(1, r(0)), (nx, c)]
            .into_iter()
            .enumerate()
            .map(
                |(source_edge, (x, constant))| ShapePreservingSupportRecord2 {
                    geometry: ShapePreservingSupport2::Line {
                        normal_x: r(x),
                        normal_y: r(0),
                        constant,
                    },
                    provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
                },
            )
            .collect();
        let mut nodes = [
            (Point2::new(r(2), r(1)), time.clone()),
            (Point2::new(end_x, r(4)), node_time),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (point, time))| StraightSkeletonNode2 {
            point,
            time,
            kind: StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![2 + i],
            },
        })
        .collect();
        let cycle = ActiveShapePreservingCycle2 {
            supports: vec![0, 1],
            junctions: Vec::from([1, 0].map(Junction::at)),
        };
        let mut arcs = Vec::new();
        let result = complete_shape_preserving_edge_cycles(
            &mut nodes,
            &mut arcs,
            &mut records,
            &mut vec![cycle],
            &time,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap();
        if let Some(blocker) = expected {
            assert_eq!(result.unwrap_err(), blocker);
            assert!(arcs.is_empty());
        } else {
            assert_eq!(result.unwrap().maximum_time, time);
            let [ridge] = arcs.as_slice() else {
                panic!("expected one terminal ridge")
            };
            assert_eq!(ridge.kind(), &StraightSkeletonArcKind2::TerminalRidge);
            assert_eq!((ridge.start_node(), ridge.end_node()), (0, 1));
        }
    }
}
