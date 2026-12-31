//! Contact identity, uncertainty and provenance regressions for graph assembly.

use super::*;

/// Both collapse reports name the same space-time point by the unit-circle identity.
/// Their distinct source edges must appear exactly once on a single graph node.
#[test]
fn event_node_identity_merges_equivalent_coordinates_and_times() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let unit = &sine * &sine + &cosine * &cosine;
    assert_ne!(unit, Real::one());
    for recorded in [false, true] {
        let mut nodes = Vec::new();
        let mut group = Vec::new();
        for (value, edge) in [(Real::one(), 7), (unit.clone(), 2), (unit.clone(), 7)] {
            let point = Point2::new(value.clone(), Real::zero());
            if recorded {
                let kind = StraightSkeletonNodeKind2::EdgeEvent {
                    collapsed_source_edges: vec![edge],
                };
                recorded_shape_preserving_event_node(
                    &mut nodes,
                    point,
                    value,
                    kind,
                    &CurveContext::STRICT,
                )
                .unwrap()
                .unwrap();
            } else {
                event_node(
                    &mut nodes,
                    &mut group,
                    point,
                    value,
                    edge,
                    &CurveContext::STRICT,
                )
                .unwrap()
                .unwrap();
            }
        }
        assert_eq!(nodes.len(), 1, "recorded = {recorded}");
        assert_eq!(
            nodes[0].kind,
            StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![2, 7]
            }
        );
    }
}

/// An uncertain point or time cannot publish a duplicate. A proved separation
/// in the other component, however, permits two distinct nodes.
#[test]
fn event_node_identity_preserves_uncertainty_and_independent_separation() {
    let policy = &CurveContext::STRICT;
    let hidden_zero = crate::test_support::terminally_unresolved_zero();
    let origin = Point2::from_values(0, 0);
    let hidden_point = Point2::new(hidden_zero.clone(), Real::zero());
    let mut nodes = Vec::new();
    let mut group = Vec::new();
    event_node(
        &mut nodes,
        &mut group,
        origin.clone(),
        Real::zero(),
        0,
        policy,
    )
    .unwrap()
    .unwrap();
    for (point, time, expected) in [
        (
            origin.clone(),
            hidden_zero.clone(),
            StraightSkeletonBlocker2::UncertainEventOrdering,
        ),
        (
            hidden_point.clone(),
            Real::zero(),
            StraightSkeletonBlocker2::UncertainWavefrontRelation,
        ),
    ] {
        let kind = StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![1],
        };
        assert_eq!(
            recorded_shape_preserving_event_node(
                &mut nodes,
                point.clone(),
                time.clone(),
                kind,
                policy
            )
            .unwrap()
            .unwrap_err(),
            expected
        );
        assert_eq!(
            event_node(&mut nodes, &mut group, point, time, 1, policy)
                .unwrap()
                .unwrap_err(),
            expected
        );
        assert_eq!(group, [0]);
        assert_eq!(nodes.len(), 1);
        assert_eq!(
            nodes[0].kind,
            StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![0]
            }
        );
    }
    assert_eq!(
        contains_event_point([&hidden_point], &origin, policy),
        Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)
    );
    assert_eq!(
        contains_event_point([&hidden_point, &origin], &origin, policy),
        Ok(true)
    );
    for (point, time) in [
        (hidden_point, Real::one()),
        (Point2::from_values(0, 1), hidden_zero),
        (origin.clone(), "1e-200".parse().unwrap()),
        (
            Point2::new("1e-200".parse().unwrap(), Real::zero()),
            Real::zero(),
        ),
    ] {
        assert_eq!(
            find_event_node(&nodes, 0..1, &point, &time, policy).unwrap(),
            None
        );
    }
}

/// Successive terminal cycles share a contact. Its vertex incidence accumulates,
/// and an earlier collapsed edge and splice remain part of the node history.
#[test]
fn terminal_vertex_preserves_incidence_and_other_transitions() {
    let point = Point2::from_values(2, 1);
    let time = Real::from(3);
    let policy = &CurveContext::STRICT;
    let mut nodes = Vec::new();
    let edge = StraightSkeletonNodeKind2::EdgeEvent {
        collapsed_source_edges: vec![6],
    };
    recorded_shape_preserving_event_node(&mut nodes, point.clone(), time.clone(), edge, policy)
        .unwrap()
        .unwrap();
    for incident in [vec![1, 3], vec![2, 3]] {
        assert_eq!(
            terminal_vertex_node(&mut nodes, point.clone(), &time, incident, policy)
                .unwrap()
                .unwrap(),
            0
        );
    }
    let vertex = StraightSkeletonNodeKind2::VertexEvent {
        incident_source_edges: vec![1, 2, 3],
        collapsed_source_edges: vec![6],
    };
    assert_eq!(nodes[0].kind, vertex);
    let splice = StraightSkeletonNodeKind2::SpliceEvent {
        source_vertex: 5,
        left_source_edge: 4,
        right_source_edge: 5,
    };
    let mut nodes = Vec::new();
    recorded_shape_preserving_event_node(
        &mut nodes,
        point.clone(),
        time.clone(),
        splice.clone(),
        policy,
    )
    .unwrap()
    .unwrap();
    terminal_vertex_node(&mut nodes, point.clone(), &time, vec![2, 3], policy)
        .unwrap()
        .unwrap();
    terminal_vertex_node(&mut nodes, point, &time, vec![1, 3], policy)
        .unwrap()
        .unwrap();
    let StraightSkeletonNodeKind2::EventCluster { events } = &nodes[0].kind else {
        panic!("expected both transitions")
    };
    assert_eq!(events.len(), 2);
    assert!(events.contains(&splice));
    assert!(events.contains(&StraightSkeletonNodeKind2::VertexEvent {
        incident_source_edges: vec![1, 2, 3],
        collapsed_source_edges: Vec::new()
    }));
}

/// Refuse the first sorted collapse list before the graph takes ownership.
#[test]
fn refused_collapse_list() {
    let point = Point2::from_values(1, 1);
    let mut nodes = Vec::new();
    let mut group = Vec::new();
    let run = || {
        event_node(
            &mut nodes,
            &mut group,
            point,
            Real::one(),
            7,
            &CurveContext::STRICT,
        )
    };
    let result = crate::bezier_offset::refuse_matching_row::<usize, _>(1, 0, run);
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    assert!(nodes.is_empty() && group.is_empty());
}

/// Refusing the node or its group entry must leave both rows empty.
#[test]
fn refused_group_entry() {
    let point = Point2::from_values(1, 1);
    let mut nodes = Vec::new();
    let mut group = Vec::new();
    let run = || {
        event_node(
            &mut nodes,
            &mut group,
            point,
            Real::one(),
            7,
            &CurveContext::STRICT,
        )
    };
    let result = crate::bezier_offset::refuse_matching_row::<usize, _>(4, 0, run);
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    assert!(nodes.is_empty() && group.is_empty());
}

/// A rejected new node cannot replace an existing transition.
#[test]
fn refused_graph_node() {
    let point = Point2::from_values(1, 1);
    let mut nodes = Vec::new();
    let run = || {
        recorded_shape_preserving_event_node(
            &mut nodes,
            point,
            Real::one(),
            StraightSkeletonNodeKind2::BubbleEvent { source_edge: 2 },
            &CurveContext::STRICT,
        )
    };
    let result = crate::bezier_offset::refuse_matching_row::<StraightSkeletonNode2, _>(4, 0, run);
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    assert!(nodes.is_empty());
}

/// Keep the original bubble when the independent splice cannot be stored.
#[test]
fn refused_event_cluster() {
    let mut kind = StraightSkeletonNodeKind2::BubbleEvent { source_edge: 2 };
    let before = kind.clone();
    let run = || {
        merge_straight_skeleton_node_kind(
            &mut kind,
            StraightSkeletonNodeKind2::SpliceEvent {
                source_vertex: 4,
                left_source_edge: 3,
                right_source_edge: 4,
            },
        )
    };
    let result =
        crate::bezier_offset::refuse_matching_row::<StraightSkeletonNodeKind2, _>(4, 0, run);
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    assert_eq!(kind, before);
}

/// A generated terminal pair needs both complete parent histories.
#[test]
fn refused_pair_history() {
    let point = Point2::from_values(0, 0);
    let record = ShapePreservingSupportRecord2 {
        geometry: ShapePreservingSupport2::Circle {
            center: point,
            signed_radius: Real::one(),
        },
        provenance: StraightSkeletonSupportProvenance2::SpliceArc {
            splice_node: 3,
            left_source_edge: 1,
            right_source_edge: 2,
        },
    };
    let other = ShapePreservingSupportRecord2 {
        geometry: ShapePreservingSupport2::Circle {
            center: Point2::from_values(2, 0),
            signed_radius: Real::one(),
        },
        provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 0 },
    };
    let run = || terminal_pair_blocker(&record, &other);
    let result = crate::bezier_offset::refuse_matching_row::<
        [StraightSkeletonSupportProvenance2; 2],
        _,
    >(1, 0, run);
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    let StraightSkeletonBlocker2::GeneratedTerminalPairRequired { supports } = run().unwrap()
    else {
        panic!("missing generated support pair")
    };
    assert_eq!(*supports, [record.provenance, other.provenance]);
}

/// A refused nested box must not lose the previous collapse. A retry
/// preserves incoming-first history order and deduplicates the shared source.
#[test]
fn nested_history_refusal_keeps_the_existing_cluster() {
    use StraightSkeletonNodeKind2 as Kind;
    use StraightSkeletonSupportProvenance2 as Support;
    let source = Support::SourceEdge { source_edge: 3 };
    let generated = Support::SupportSpliceArc {
        splice_node: 7,
        left: Box::new(Support::SpliceArc {
            splice_node: 5,
            left_source_edge: 1,
            right_source_edge: 2,
        }),
        right: Box::new(source.clone()),
    };
    let added = Kind::SupportEvent {
        collapsed_supports: vec![generated.clone(), source.clone()],
    };
    let bubble = Kind::BubbleEvent { source_edge: 0 };
    let mut existing = Kind::EventCluster {
        events: vec![
            bubble.clone(),
            Kind::EdgeEvent {
                collapsed_source_edges: vec![3, 4],
            },
        ],
    };
    let before = existing.clone();
    for skip in 0..2 {
        let incoming = added.clone();
        let result = crate::bezier_offset::refuse_matching_row::<Support, _>(1, skip, || {
            merge_straight_skeleton_node_kind(&mut existing, incoming)
        });
        assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
        assert_eq!(existing, before);
    }
    merge_straight_skeleton_node_kind(&mut existing, added)
        .unwrap()
        .unwrap();
    assert_eq!(
        existing,
        Kind::EventCluster {
            events: vec![
                bubble,
                Kind::SupportEvent {
                    collapsed_supports: vec![
                        generated,
                        source,
                        Support::SourceEdge { source_edge: 4 }
                    ]
                }
            ]
        }
    );
    let node = StraightSkeletonNode2 {
        point: Point2::from_values(2, 3),
        time: Real::one(),
        kind: existing,
    };
    assert!(matches!(
        storage::refuse_box_for::<Support, _>(|| node.trial_copy()),
        Err(crate::CurveError::StorageUnavailable)
    ));
    assert_eq!(node.trial_copy().unwrap(), node);
}

/// Collision records accumulate distinct source indices in sorted order.
/// A growth failure after the first insertion must leave a reusable node.
#[test]
fn refused_second_collapse_preserves_the_first() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut nodes = Vec::new();
        let mut group = Vec::new();
        let point = Point2::from_values(1, 1);
        let insert = |nodes: &mut Vec<_>, group: &mut Vec<_>, edge| {
            event_node(nodes, group, point.clone(), Real::one(), edge, &policy)
        };
        assert_eq!(insert(&mut nodes, &mut group, 7).unwrap().unwrap(), 0);
        let before = nodes.clone();
        let denied =
            storage::interrupt_growth::<usize, _>(0, None, || insert(&mut nodes, &mut group, 2));
        assert!(matches!(denied, Err(crate::CurveError::StorageUnavailable)));
        assert_eq!(nodes, before);
        assert_eq!(group, [0]);
        for edge in [7, 2, 2] {
            assert_eq!(insert(&mut nodes, &mut group, edge).unwrap().unwrap(), 0);
        }
        assert_eq!(group, [0]);
        assert_eq!(
            nodes[0].kind,
            StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![2, 7]
            }
        );
    }
}
