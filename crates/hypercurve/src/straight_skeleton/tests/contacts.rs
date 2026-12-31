//! Split and squeeze scheduling on finite edges, including caps born after time zero.

use super::*;

/// Follow a mixed contour's split candidate onto its finite moving edge and check its
/// materialization in the skeleton.
#[test]
fn mixed_arc_polygon_split_is_validated_on_the_finite_evolved_edge() {
    let points = [
        Point2::new(r(0), r(0)),
        Point2::new(r(30), r(0)),
        Point2::new(r(30), r(24)),
        Point2::new(r(20), r(24)),
        Point2::new(r(20), r(7)),
        Point2::new(r(17), r(11)),
        Point2::new(r(17), r(24)),
        Point2::new(r(4), r(24)),
        Point2::new(r(0), r(20)),
    ];
    let mut segments = (0..7)
        .map(|index| {
            Segment2::Line(
                LineSeg2::try_new(points[index].clone(), points[index + 1].clone()).unwrap(),
            )
        })
        .collect::<Vec<_>>();
    segments.push(Segment2::Arc(
        CircularArc2::try_from_center(
            points[7].clone(),
            points[8].clone(),
            Point2::new(r(4), r(20)),
            false,
        )
        .unwrap(),
    ));
    segments.push(Segment2::Line(
        LineSeg2::try_new(points[8].clone(), points[0].clone()).unwrap(),
    ));
    let source = Contour2::try_new(segments).unwrap();
    let contacts = source
        .straight_skeleton_global_contact_events_with_policy(&CurveContext::STRICT)
        .unwrap();
    let Classification::Decided(contacts) = contacts else {
        panic!("mixed split queue must be decided: {contacts:?}");
    };
    assert!(
        matches!(
            contacts
                .first()
                .map(StraightSkeletonGlobalContactEvent2::kind),
            Some(StraightSkeletonGlobalContactKind2::Split { .. })
        ),
        "{contacts:?}"
    );
    let split = contacts
        .iter()
        .find(|event| {
            event.kind()
                == &StraightSkeletonGlobalContactKind2::Split {
                    source_vertex: 4,
                    left_source_edge: 3,
                    right_source_edge: 4,
                    hit_source_edge: 0,
                }
        })
        .expect("the reflex vertex must hit the finite bottom edge");
    assert_eq!(split.time(), &(r(7) / r(4)).unwrap());
    assert_eq!(
        split.point(),
        &Point2::new((r(87) / r(4)).unwrap(), (r(7) / r(4)).unwrap())
    );
    let (mut records, mut nodes, active) =
        initial_shape_preserving_state(&source, RealSign::Positive);
    let mut arcs = Vec::new();
    let (event_node, cycles) = materialize_shape_preserving_split_transition(
        &mut nodes,
        &mut arcs,
        &records,
        &active,
        split,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(event_node, 9);
    assert_eq!(cycles[0].supports, vec![4, 5, 6, 7, 8, 0]);
    assert_eq!(cycles[1].supports, vec![0, 1, 2, 3]);
    assert_eq!(cycles[0].junction((0, 4)).unwrap().start, event_node);
    assert_eq!(cycles[1].junction((3, 0)).unwrap().start, event_node);
    assert_eq!(arcs.len(), 1);
    assert_eq!(arcs[0].start_node(), 4);
    assert_eq!(arcs[0].end_node(), event_node);
    let mut cycles = Vec::from(cycles);
    let completion = complete_shape_preserving_edge_cycles(
        &mut nodes,
        &mut arcs,
        &mut records,
        &mut cycles,
        split.time(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap();
    let completion = completion.unwrap();
    assert!(!completion.events.is_empty());
    assert_eq!(completion.maximum_time, (r(17) / r(2)).unwrap());
    assert!(completion.events.iter().any(|(time, _)| time == &r(4)));
    let (mut scheduled_records, mut scheduled_nodes, active) =
        initial_shape_preserving_state(&source, RealSign::Positive);
    let mut scheduled_arcs = Vec::new();
    let mut scheduled_cycles = vec![active];
    let scheduled = complete_shape_preserving_edge_cycles(
        &mut scheduled_nodes,
        &mut scheduled_arcs,
        &mut scheduled_records,
        &mut scheduled_cycles,
        &Real::zero(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap();
    let scheduled = scheduled.expect("the split and both child cycles must complete");
    assert_eq!(scheduled.maximum_time, completion.maximum_time);
    // Terminal line pairs remain in the returned cycles after emitting
    // their ridge. Compare with explicit split materialization, including
    // both children and the complete graph, through the last event.
    assert_eq!(scheduled_cycles.len(), 2);
    assert_eq!(cycles.len(), 2);
    for (from_start, from_split) in scheduled_cycles.iter().zip(&cycles) {
        assert_eq!(from_start.supports, from_split.supports);
        assert_eq!(from_start.junctions, from_split.junctions);
    }
    assert_eq!(scheduled_nodes, nodes);
    assert_eq!(scheduled_arcs, arcs);
    assert!(scheduled_nodes.iter().any(|node| matches!(
        node.kind(),
        StraightSkeletonNodeKind2::SplitEvent {
            left_source_edge: 3,
            right_source_edge: 4,
            hit_source_edge: 0,
        }
    )));
    let evidence = source
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.stage(),
        StraightSkeletonStage2::Complete,
        "{evidence:?}"
    );
    assert!(evidence.split_event_count() >= 1);
    assert!(evidence.skeleton().is_some());
}

/// Exercise a notch whose moving circular boundary touches a nonadjacent line interior and
/// require the scheduler to materialize the squeeze.
#[test]
fn nonadjacent_line_and_arc_interiors_schedule_an_exact_squeeze() {
    let lower_left = Point2::new(r(0), r(0));
    let lower_right = Point2::new(r(30), r(0));
    let upper_right = Point2::new(r(30), r(10));
    let notch_right = Point2::new(r(16), r(10));
    let notch_left = Point2::new(r(14), r(10));
    let upper_left = Point2::new(r(0), r(10));
    let source = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(lower_left.clone(), lower_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(lower_right, upper_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_right, notch_right.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(
                notch_right,
                notch_left.clone(),
                Point2::new(r(15), r(10)),
                true,
            )
            .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(notch_left, upper_left.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_left, lower_left).unwrap()),
    ])
    .unwrap();
    assert_eq!(
        source
            .has_self_contacts_with_policy(&CurveContext::STRICT)
            .unwrap(),
        Classification::Decided(false)
    );
    let contacts = source
        .straight_skeleton_global_contact_events_with_policy(&CurveContext::STRICT)
        .unwrap();
    let Classification::Decided(contacts) = contacts else {
        panic!("squeeze queue must be decided: {contacts:?}");
    };
    let squeeze = contacts
        .iter()
        .find(|event| {
            event.kind()
                == &StraightSkeletonGlobalContactKind2::Squeeze {
                    first_source_edge: 0,
                    second_source_edge: 3,
                }
        })
        .expect("bottom line and expanding notch must squeeze");
    assert_eq!(squeeze.time(), &(r(9) / r(2)).unwrap());
    assert_eq!(squeeze.point(), &Point2::new(r(15), (r(9) / r(2)).unwrap()));
    let (records, mut nodes, active) = initial_shape_preserving_state(&source, RealSign::Positive);
    let (event_node, cycles) = materialize_shape_preserving_squeeze_transition(
        &mut nodes,
        &records,
        &active,
        squeeze,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(event_node, 6);
    assert_eq!(cycles[0].supports, vec![0, 1, 2, 3]);
    assert_eq!(cycles[1].supports, vec![3, 4, 5, 0]);
    assert_eq!(cycles[0].junction((3, 0)).unwrap().start, event_node);
    assert_eq!(cycles[1].junction((0, 3)).unwrap().start, event_node);
    let forward_branch = cycles[0].junction((3, 0)).unwrap().branch.unwrap();
    let reverse_branch = cycles[1].junction((0, 3)).unwrap().branch.unwrap();
    assert_ne!(forward_branch, RealSign::Zero);
    assert_ne!(reverse_branch, RealSign::Zero);
    assert_ne!(forward_branch, reverse_branch);
    assert_eq!(
        nodes[event_node].kind(),
        &StraightSkeletonNodeKind2::SqueezeEvent {
            first: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 0 },
            second: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 3 },
        }
    );
    let (mut records, mut scheduled_nodes, active) =
        initial_shape_preserving_state(&source, RealSign::Positive);
    let mut scheduled_arcs = Vec::new();
    let mut scheduled_cycles = vec![active];
    let scheduled = complete_shape_preserving_edge_cycles(
        &mut scheduled_nodes,
        &mut scheduled_arcs,
        &mut records,
        &mut scheduled_cycles,
        &Real::zero(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap();
    assert!(scheduled.is_ok(), "{scheduled:?}");
    assert!(
        scheduled_nodes
            .iter()
            .any(|node| matches!(node.kind(), StraightSkeletonNodeKind2::SqueezeEvent { .. }))
    );
    let evidence = source
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.stage(),
        StraightSkeletonStage2::Complete,
        "{evidence:?}"
    );
    workspaces::squeeze(&source);
}

/// Two slits end at x = ±3. Their semicircular caps grow from zero radius
/// at time one and first touch in their interiors at the origin at time four.
#[test]
fn opposite_splice_caps_schedule_a_squeeze_from_their_birth() {
    let p = Point2::from_values;
    let snapshot = [
        (-9, -8),
        (9, -8),
        (9, -1),
        (3, -1),
        (3, 1),
        (9, 1),
        (9, 8),
        (-9, 8),
        (-9, 1),
        (-3, 1),
        (-3, -1),
        (-9, -1),
    ];
    let at_birth = [
        (-10, -9),
        (10, -9),
        (10, 0),
        (3, 0),
        (3, 0),
        (10, 0),
        (10, 9),
        (-10, 9),
        (-10, 0),
        (-3, 0),
        (-3, 0),
        (-10, 0),
    ];
    let mut segments = Vec::new();
    for (i, &(x, y)) in snapshot.iter().enumerate() {
        let (u, v) = snapshot[(i + 1) % snapshot.len()];
        segments.push(if matches!(i, 3 | 9) {
            Segment2::Arc(CircularArc2::try_from_center(p(x, y), p(u, v), p(x, 0), true).unwrap())
        } else {
            Segment2::Line(LineSeg2::try_new(p(x, y), p(u, v)).unwrap())
        });
    }
    let (mut records, mut nodes, mut cycle) =
        initial_shape_preserving_state(&Contour2::try_new(segments).unwrap(), RealSign::Positive);
    // Recover absolute support equations from the nondegenerate time-two snapshot.
    for (i, record) in records.iter_mut().enumerate() {
        match &mut record.geometry {
            ShapePreservingSupport2::Line { constant, .. } => *constant = &*constant - r(2),
            ShapePreservingSupport2::Circle { signed_radius, .. } => {
                *signed_radius = &*signed_radius + r(2);
                record.provenance = StraightSkeletonSupportProvenance2::SpliceArc {
                    splice_node: i,
                    left_source_edge: i - 1,
                    right_source_edge: i + 1,
                };
                nodes[i].kind = StraightSkeletonNodeKind2::SpliceEvent {
                    source_vertex: i,
                    left_source_edge: i - 1,
                    right_source_edge: i + 1,
                };
                cycle.junctions[i + 1] = Junction::at(i);
            }
        }
        let (x, y) = at_birth[i];
        nodes[i].point = p(x, y);
        nodes[i].time = r(1);
    }
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (current, bound) in [(1, 3), (1, 4), (2, 4), (4, 4)] {
            let events = next_shape_preserving_cycle_squeeze_before_or_at(
                &cycle,
                &records,
                &nodes,
                &r(current),
                &r(bound),
                RealSign::Positive,
                &policy,
            )
            .unwrap()
            .unwrap();
            if current < 4 && bound == 4 {
                assert_eq!(events.len(), 1);
                let event = &events[0];
                assert_eq!((event.first_support, event.second_support), (3, 9));
                assert_eq!(event.time, r(4));
                assert_eq!(event.point, p(0, 0));
                let mut graph = nodes.clone();
                let (node, children) = materialize_recorded_shape_preserving_squeeze_transition(
                    &mut graph,
                    &records,
                    &cycle,
                    event,
                    RealSign::Positive,
                    &policy,
                )
                .unwrap()
                .unwrap();
                assert_eq!(
                    graph[node].kind,
                    StraightSkeletonNodeKind2::SqueezeEvent {
                        first: records[3].provenance.clone(),
                        second: records[9].provenance.clone(),
                    }
                );
                // At time six both radii are five. The two branches reach
                // the 3–4–5 intersections on opposite sides of the center line.
                for (child, pair, y) in [(&children[0], (9, 3), 4), (&children[1], (3, 9), -4)] {
                    assert_eq!(child.junction(pair).unwrap().start, node);
                    let point = tracked_support_pair_point_at_time(
                        &records[pair.0].geometry,
                        &records[pair.1].geometry,
                        &graph[node].point,
                        &graph[node].time,
                        &r(6),
                        RealSign::Positive,
                        child.junction(pair).unwrap().branch,
                        &policy,
                    )
                    .unwrap()
                    .unwrap();
                    assert_eq!(point, Some(p(0, y)));
                }
            } else {
                assert!(events.is_empty());
            }
        }
    }
}

/// In this live child the reflex corner (t,t) hits the lower semicircle centered
/// at (3,5) at time three. Its radius is t − 1 following a splice at time one.
#[test]
fn split_candidates_use_the_generated_circles_birth_time() {
    let p = Point2::from_values;
    let positions = [
        (-6, 2),
        (2, 2),
        (2, -4),
        (10, -4),
        (10, 10),
        (4, 10),
        (4, 5),
        (2, 5),
        (2, 10),
        (-6, 10),
    ];
    let edges = positions
        .iter()
        .zip(positions.iter().cycle().skip(1))
        .enumerate()
        .map(|(i, (&(x, y), &(u, v)))| {
            if i == 6 {
                Segment2::Arc(
                    CircularArc2::try_from_center(p(x, y), p(u, v), p(3, 5), true).unwrap(),
                )
            } else {
                Segment2::Line(LineSeg2::try_new(p(x, y), p(u, v)).unwrap())
            }
        })
        .collect();
    let snapshot = Contour2::try_new(edges).unwrap();
    let (mut records, mut nodes, mut active) =
        initial_shape_preserving_state(&snapshot, RealSign::Positive);
    let splice_node = nodes.len();
    let provenance = StraightSkeletonSupportProvenance2::SpliceArc {
        splice_node,
        left_source_edge: 5,
        right_source_edge: 7,
    };
    // The snapshot gives live geometry at time two. Restore the absolute
    // intercepts before asking for events in (2, 3].
    for record in &mut records {
        match &mut record.geometry {
            ShapePreservingSupport2::Line { constant, .. } => *constant = &*constant - r(2),
            ShapePreservingSupport2::Circle { signed_radius, .. } => {
                *signed_radius = &*signed_radius + r(2);
                record.provenance = provenance.clone();
            }
        }
    }
    for right in 0..nodes.len() {
        let left = (right + nodes.len() - 1) % nodes.len();
        if right == 6 || left == 6 {
            active.junctions[right] = Junction::at(splice_node);
        } else {
            let intersections = support_pair_points_at_time(
                &records[left].geometry,
                &records[right].geometry,
                RealSign::Positive,
                &r(0),
                &CurveContext::STRICT,
            )
            .unwrap()
            .unwrap();
            let [start] = intersections.as_slice() else {
                panic!("one original line intersection")
            };
            nodes[right].point = start.clone();
        }
    }
    nodes.push(StraightSkeletonNode2 {
        point: p(3, 5),
        time: r(1),
        kind: StraightSkeletonNodeKind2::SpliceEvent {
            source_vertex: 7,
            left_source_edge: 5,
            right_source_edge: 7,
        },
    });
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let splits = next_shape_preserving_cycle_split_before_or_at(
            &active,
            &records,
            &nodes,
            &r(2),
            &r(3),
            RealSign::Positive,
            &policy,
        )
        .unwrap()
        .unwrap();
        let [split] = splits.as_slice() else {
            panic!("expected one strict interior hit: {splits:?}")
        };
        assert_eq!(
            (split.left_support, split.right_support, split.hit_support),
            (0, 1, 6)
        );
        assert_eq!((&split.time, &split.point), (&r(3), &p(3, 3)));
        let mut split_nodes = nodes.clone();
        let (node, children) = materialize_recorded_shape_preserving_split_transition(
            &mut split_nodes,
            &mut Vec::new(),
            &records,
            &active,
            split,
            RealSign::Positive,
            &policy,
        )
        .unwrap()
        .unwrap();
        assert!(
            matches!(split_nodes[node].kind(), StraightSkeletonNodeKind2::SupportSplitEvent {hit, ..} if hit == &provenance)
        );
        assert!(children.iter().all(|child| child.supports.contains(&6)));
    }
}

/// A simultaneous event discharges the apex obligation only for the circle
/// whose two endpoints meet at its center. Preserve unresolved geometry and time.
#[test]
fn scheduled_cap_apex_requires_its_own_space_time_witness() {
    use StraightSkeletonBlocker2::*;
    let center = Point2::from_values(1, 4);
    let time = r(2);
    let hidden = crate::test_support::terminally_unresolved_zero();
    let candidate = |index, point, time| EdgeEventCandidate2 {
        active_index: index,
        point,
        time,
    };
    let check = |events: &[EdgeEventCandidate2], next: &Real| {
        check_scheduled_circle_apex(
            events,
            1,
            7,
            &center,
            &time,
            RealSign::Positive,
            &r(0),
            next,
            &CurveContext::STRICT,
        )
    };
    let missing = Err(CircularRadiusCollapseRequired { source_edge: 7 });
    assert_eq!(check(&[], &r(1)), Ok(()));
    assert_eq!(check(&[], &r(3)), missing);
    for event in [
        candidate(0, center.clone(), time.clone()),
        candidate(1, Point2::from_values(1, 3), time.clone()),
        candidate(1, center.clone(), r(1)),
    ] {
        assert_eq!(check(&[event], &time), missing);
    }
    let uncertain = candidate(1, Point2::new(r(1) + &hidden, r(4)), time.clone());
    assert_eq!(
        check(std::slice::from_ref(&uncertain), &time),
        Err(UncertainWavefrontRelation)
    );
    assert_eq!(
        check(&[candidate(1, center.clone(), &time + &hidden)], &time),
        Err(UncertainEventOrdering)
    );
    assert_eq!(
        check(
            &[uncertain, candidate(1, center.clone(), time.clone())],
            &time
        ),
        Ok(())
    );
}
