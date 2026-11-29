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
            .unwrap_err(),
            expected
        );
        assert_eq!(
            event_node(&mut nodes, &mut group, point, time, 1, policy).unwrap_err(),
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
        .unwrap();
    for incident in [vec![1, 3], vec![2, 3]] {
        assert_eq!(
            terminal_vertex_node(&mut nodes, point.clone(), &time, incident, policy).unwrap(),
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
    .unwrap();
    terminal_vertex_node(&mut nodes, point.clone(), &time, vec![2, 3], policy).unwrap();
    terminal_vertex_node(&mut nodes, point, &time, vec![1, 3], policy).unwrap();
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
