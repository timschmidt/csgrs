//! Terminal positions, selected conic branches and source indices of circular wavefronts,
//! including smooth single covers, repeated traversals and line–circle junctions.

use hypercurve::{
    CircularArc2, Contour2, Curve2, CurvePath2, LineSeg2, Point2, Segment2,
    StraightSkeletonArcGeometry2, StraightSkeletonArcKind2, StraightSkeletonBlocker2,
    StraightSkeletonLocalArcEventKind2, StraightSkeletonNodeKind2, StraightSkeletonTrajectoryKind2,
    provisional,
};
use hyperreal::Real;

/// The semicircular cap of a rectangle meets each vertical side smoothly.
/// Both junctions advance on y = 3 with unit horizontal speed.
#[test]
fn smooth_cap_junctions_expose_linear_trajectories() {
    let corner = Point2::from_values;
    let line = |a, b| Segment2::Line(LineSeg2::try_new(a, b).unwrap());
    let contour = Contour2::try_new(vec![
        line(corner(2, 0), corner(2, 3)),
        Segment2::Arc(
            CircularArc2::try_from_center(corner(2, 3), corner(-2, 3), corner(0, 3), false)
                .unwrap(),
        ),
        line(corner(-2, 3), corner(-2, 0)),
        line(corner(-2, 0), corner(2, 0)),
    ])
    .unwrap();
    let paths = contour.straight_skeleton_vertex_trajectories().unwrap();
    for (index, x) in [(1, 1), (2, -1)] {
        assert_eq!(paths[index].kind(), StraightSkeletonTrajectoryKind2::Linear);
        assert_eq!(
            paths[index].affine_time().unwrap().evaluate(&corner(x, 3)),
            Real::one()
        );
    }
}

/// The chord y=3 cuts a radius-five circle into caps of heights two and eight.
/// Moving chord and arc meet at the midpoint of each cap's normal diameter.
#[test]
fn chord_and_arc_predict_the_contact_of_both_junctions() {
    let a = Point2::from_values(4, 3);
    let b = Point2::from_values(-4, 3);
    for (clockwise, time, y) in [(false, 1, 4), (true, 4, -1)] {
        let arc = Segment2::Arc(
            CircularArc2::try_from_center(
                a.clone(),
                b.clone(),
                Point2::from_values(0, 0),
                clockwise,
            )
            .unwrap(),
        );
        let chord = Segment2::Line(LineSeg2::try_new(b.clone(), a.clone()).unwrap());
        for edges in [
            vec![arc.clone(), chord.clone()],
            vec![chord.reversed().unwrap(), arc.reversed().unwrap()],
        ] {
            let contour = Contour2::try_new(edges).unwrap();
            let query = || {
                let events = contour.straight_skeleton_local_arc_events().unwrap();
                let [event] = events.as_slice() else {
                    panic!("one circular edge");
                };
                assert!(matches!(
                    contour.segments()[event.source_edge()],
                    Segment2::Arc(_)
                ));
                assert_eq!(event.kind(), StraightSkeletonLocalArcEventKind2::Vanish);
                assert_eq!(event.time(), &Real::from(time));
                assert_eq!(event.point(), &Point2::from_values(0, y));
                assert!(
                    contour
                        .straight_skeleton_global_contact_events()
                        .unwrap()
                        .is_empty()
                );
                let graph = contour
                    .straight_skeleton()
                    .unwrap()
                    .into_skeleton()
                    .unwrap();
                assert_eq!(graph.maximum_time(), event.time());
                assert_eq!(graph.nodes()[2].point(), event.point());
            };
            query();
            provisional(query).certified().unwrap();
        }
    }
}

/// Two radius-five circles six units apart meet at (3, ±4). The disk
/// intersection disappears at (3, 0) when both radii reach three. Removing
/// the right disk from the left leaves a crescent that disappears at (−2, 0)
/// when the live radii reach two and eight. The union still has two disks
/// after the neck closes and cannot end at that tangency.
#[test]
fn two_arc_skeleton_selects_the_terminal_side_of_each_circle() {
    let upper = Point2::from_values(3, 4);
    let lower = Point2::from_values(3, -4);
    for (first_ccw_from_lower, second_clockwise, expected) in [
        (true, false, Some((2, 3))),
        (false, true, Some((3, -2))),
        (false, false, None),
    ] {
        let (a, b) = if first_ccw_from_lower {
            (&lower, &upper)
        } else {
            (&upper, &lower)
        };
        let arcs = [
            Segment2::Arc(
                CircularArc2::try_from_center(
                    a.clone(),
                    b.clone(),
                    Point2::from_values(0, 0),
                    false,
                )
                .unwrap(),
            ),
            Segment2::Arc(
                CircularArc2::try_from_center(
                    b.clone(),
                    a.clone(),
                    Point2::from_values(6, 0),
                    second_clockwise,
                )
                .unwrap(),
            ),
        ];
        for segments in [
            arcs.to_vec(),
            arcs.iter()
                .rev()
                .map(|segment| segment.reversed().unwrap())
                .collect(),
        ] {
            let contour = Contour2::try_new(segments).unwrap();
            let evidence = contour.straight_skeleton().unwrap();
            let path = CurvePath2::try_new(
                contour
                    .segments()
                    .iter()
                    .map(|segment| {
                        let Segment2::Arc(arc) = segment else {
                            unreachable!()
                        };
                        Curve2::try_from(arc.clone()).unwrap()
                    })
                    .collect(),
            )
            .unwrap();
            assert_eq!(path.straight_skeleton().unwrap(), evidence);
            assert_eq!(
                provisional(|| contour.straight_skeleton())
                    .certified()
                    .unwrap()
                    .unwrap(),
                evidence
            );
            let (time, x, kind) = match expected {
                Some((time, x)) => (time, x, StraightSkeletonLocalArcEventKind2::Vanish),
                None => (2, 3, StraightSkeletonLocalArcEventKind2::Bubble),
            };
            let local = contour.straight_skeleton_local_arc_events().unwrap();
            assert_eq!(local.len(), 2);
            for (source, event) in local.iter().enumerate() {
                assert_eq!(event.source_edge(), source);
                assert_eq!(event.time(), &Real::from(time));
                assert_eq!(event.point(), &Point2::from_values(x, 0));
                assert_eq!(event.kind(), kind);
            }
            assert!(
                contour
                    .straight_skeleton_global_contact_events()
                    .unwrap()
                    .is_empty()
            );
            let Some((time, x)) = expected else {
                assert!(evidence.skeleton().is_none());
                assert_eq!(
                    evidence.blocker(),
                    Some(&StraightSkeletonBlocker2::CurvedTerminalPairRequired {
                        first_source_edge: 0,
                        second_source_edge: 1
                    })
                );
                continue;
            };
            let graph = evidence
                .skeleton()
                .expect("both finite arcs vanish at the contact");
            let terminal = &graph.nodes()[2];
            assert_eq!(graph.nodes().len(), 3);
            assert_eq!(graph.arcs().len(), 2);
            assert_eq!(graph.maximum_time(), &Real::from(time));
            assert_eq!(terminal.time(), &Real::from(time));
            assert_eq!(terminal.point(), &Point2::from_values(x, 0));
            assert_eq!(
                terminal.kind(),
                &StraightSkeletonNodeKind2::EdgeEvent {
                    collapsed_source_edges: vec![0, 1]
                }
            );
            assert_eq!(
                (evidence.event_count(), evidence.simultaneous_event_count()),
                (1, 1)
            );
            for index in 0..2 {
                let arc = graph
                    .arcs()
                    .iter()
                    .find(|arc| arc.start_node() == index)
                    .unwrap();
                assert_eq!(arc.end_node(), 2);
                assert_eq!(
                    arc.kind(),
                    &StraightSkeletonArcKind2::VertexBisector {
                        left_source_edge: 1 - index,
                        right_source_edge: index,
                    }
                );
                match arc.geometry() {
                    StraightSkeletonArcGeometry2::LineSegment => assert_eq!(time, 2),
                    StraightSkeletonArcGeometry2::ConicBranch(branch) => {
                        assert_eq!(time, 3);
                        assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Elliptic);
                        assert_eq!(branch.equation().evaluate(terminal.point()), Real::zero());
                        assert_eq!(
                            branch.affine_time().unwrap().evaluate(terminal.point()),
                            Real::from(time)
                        );
                    }
                }
            }
        }
    }
}

/// Circles centered four units apart with radii three and five meet at
/// (0, ±3). The shrinking lens closes at (1, 0) at time two. At time
/// one its radii are two and four, placing the junctions at (1/2, ±√15/2).
#[test]
fn unequal_lens_retains_both_timed_hyperbolic_branches() {
    let lower = Point2::from_values(0, -3);
    let upper = Point2::from_values(0, 3);
    let source = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(
                lower.clone(),
                upper.clone(),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap(),
        ),
        Segment2::Arc(
            CircularArc2::try_from_center(upper, lower, Point2::from_values(4, 0), false).unwrap(),
        ),
    ])
    .unwrap();
    let graph = source.straight_skeleton().unwrap().into_skeleton().unwrap();
    assert_eq!(graph.maximum_time(), &Real::from(2));
    assert_eq!(graph.nodes().len(), 3);
    assert_eq!(graph.arcs().len(), 2);
    let half = (Real::one() / Real::from(2)).unwrap();
    let height = Real::from(15).sqrt().unwrap() * &half;
    for (index, y) in [-&height, height].into_iter().enumerate() {
        let arc = graph
            .arcs()
            .iter()
            .find(|arc| arc.start_node() == index)
            .unwrap();
        let StraightSkeletonArcGeometry2::ConicBranch(branch) = arc.geometry() else {
            panic!("unequal lens needs a hyperbola");
        };
        let start = &graph.nodes()[arc.start_node()];
        assert_eq!(start.point(), source.segments()[index].start());
        assert_eq!(start.time(), &Real::zero());
        assert_eq!(
            start.kind(),
            &StraightSkeletonNodeKind2::SourceVertex {
                source_vertex: index
            }
        );
        assert_eq!(
            arc.kind(),
            &StraightSkeletonArcKind2::VertexBisector {
                left_source_edge: 1 - index,
                right_source_edge: index,
            }
        );
        let terminal = &graph.nodes()[arc.end_node()];
        assert_eq!(terminal.point(), &Point2::from_values(1, 0));
        assert_eq!(terminal.time(), &Real::from(2));
        let interior = Point2::new(half.clone(), y);
        let clock = branch.affine_time().unwrap();
        assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Hyperbolic);
        for (point, time) in [
            (source.segments()[index].start(), 0),
            (&interior, 1),
            (terminal.point(), 2),
        ] {
            assert_eq!(branch.equation().evaluate(point), Real::zero());
            assert_eq!(clock.evaluate(point), Real::from(time));
        }
    }
}

/// A width-four strip disappears at time two. Each semicircular cap reaches
/// its center and the flat end, when present, reaches y = 2. Equal endpoint
/// positions give one four-edge contact instead of a positive-length ridge.
#[test]
fn shrinking_caps_finish_at_the_certified_terminal_ridge() {
    let p = Point2::from_values;
    let line = |a, b| Segment2::Line(LineSeg2::try_new(a, b).unwrap());
    let cap =
        |a, b, center| Segment2::Arc(CircularArc2::try_from_center(a, b, center, false).unwrap());
    for (height, round_bottom) in [(3, false), (2, false), (3, true)] {
        let edges = [
            line(p(2, 0), p(2, height)),
            cap(p(2, height), p(-2, height), p(0, height)),
            line(p(-2, height), p(-2, 0)),
            if round_bottom {
                cap(p(-2, 0), p(2, 0), p(0, 0))
            } else {
                line(p(-2, 0), p(2, 0))
            },
        ];
        for segments in [
            edges.to_vec(),
            edges
                .iter()
                .rev()
                .map(|segment| segment.reversed().unwrap())
                .collect(),
        ] {
            let contour = Contour2::try_new(segments).unwrap();
            let evidence = contour.straight_skeleton().unwrap();
            assert_eq!(evidence.blocker(), None);
            assert_eq!(
                provisional(|| contour.straight_skeleton())
                    .certified()
                    .unwrap()
                    .unwrap(),
                evidence
            );
            let graph = evidence.skeleton().unwrap();
            assert_eq!(graph.maximum_time(), &Real::from(2));
            assert_eq!(
                (evidence.event_count(), evidence.simultaneous_event_count()),
                (1, 1)
            );
            let bottom_y = if round_bottom { 0 } else { 2 };
            let has_ridge = height != bottom_y;
            assert_eq!(graph.arcs().len(), 4 + usize::from(has_ridge));
            assert_eq!(graph.nodes().len(), 5 + usize::from(has_ridge));
            for (index, segment) in contour.segments().iter().enumerate() {
                let point = segment.start();
                let trace = graph
                    .arcs()
                    .iter()
                    .find(|arc| arc.start_node() == index)
                    .unwrap();
                assert_eq!(
                    trace.kind(),
                    &StraightSkeletonArcKind2::VertexBisector {
                        left_source_edge: (index + 3) % 4,
                        right_source_edge: index,
                    }
                );
                assert_eq!(trace.geometry(), &StraightSkeletonArcGeometry2::LineSegment);
                let terminal = &graph.nodes()[trace.end_node()];
                assert_eq!(
                    terminal.point(),
                    &p(
                        0,
                        if point.y() == &Real::zero() {
                            bottom_y
                        } else {
                            height
                        }
                    )
                );
                assert_eq!(terminal.time(), &Real::from(2));
                let StraightSkeletonNodeKind2::EdgeEvent {
                    collapsed_source_edges,
                } = terminal.kind()
                else {
                    panic!("expected a source-edge collapse")
                };
                if !has_ridge {
                    assert_eq!(collapsed_source_edges, &[0, 1, 2, 3]);
                } else if segment.start().y() == segment.end().y() {
                    assert_eq!(collapsed_source_edges, &[index]);
                }
            }
            if has_ridge {
                let ridge = graph
                    .arcs()
                    .iter()
                    .find(|arc| arc.kind() == &StraightSkeletonArcKind2::TerminalRidge)
                    .unwrap();
                let ends = [ridge.start_node(), ridge.end_node()].map(|i| graph.nodes()[i].point());
                assert!(ends.contains(&&p(0, bottom_y)) && ends.contains(&&p(0, height)));
            }
        }
    }
}

/// A smooth circle has no skeleton branches, including after an angular restriction.
/// Traversing it twice must be rejected even when the second lap uses different junctions.
#[test]
fn smooth_circle_cover_is_independent_of_arc_subdivision() {
    let center = Point2::from_values(2, -3);
    let point = |x: i64, y: i64| Point2::from_values(x + 2, y - 3);
    let arc =
        |start, end| CircularArc2::try_from_center(start, end, center.clone(), false).unwrap();
    let a = point(5, 0);
    let b = point(3, 4);
    let c = point(-4, 3);
    let d = point(-3, -4);
    let first = arc(a.clone(), b.clone());
    let third = (Real::one() / Real::from(3)).unwrap();
    let (one, two) = first.split_at_sweep_fraction(&third).unwrap();
    let lap = vec![
        one,
        two,
        arc(b.clone(), c.clone()),
        arc(c.clone(), d.clone()),
        arc(d.clone(), a.clone()),
    ];
    let mut double = lap.clone();
    double.extend([arc(a.clone(), d.clone()), arc(d.clone(), a.clone())]);
    // The transition from d to b passes through a strictly inside its sweep.
    let interior_return = [
        a.clone(),
        c.clone(),
        d.clone(),
        b.clone(),
        point(-5, 0),
        a.clone(),
    ]
    .windows(2)
    .map(|w| arc(w[0].clone(), w[1].clone()))
    .collect();
    let full = arc(a.clone(), a.clone());
    for (arcs, simple) in [
        (lap, true),
        (double, false),
        (interior_return, false),
        (vec![arc(a.clone(), c.clone()), arc(c, a)], true),
        (vec![full.clone()], true),
        (vec![full.clone(), full], false),
    ] {
        let segments: Vec<_> = arcs.into_iter().map(Segment2::Arc).collect();
        for ring in [
            segments.clone(),
            segments
                .iter()
                .rev()
                .map(|segment| segment.reversed().unwrap())
                .collect(),
        ] {
            let contour = Contour2::try_new(ring).unwrap();
            let evidence = contour.straight_skeleton().unwrap();
            let path = CurvePath2::try_new(
                contour
                    .segments()
                    .iter()
                    .map(|segment| {
                        let Segment2::Arc(arc) = segment else {
                            unreachable!()
                        };
                        Curve2::try_from(arc.clone()).unwrap()
                    })
                    .collect(),
            )
            .unwrap();
            assert_eq!(path.straight_skeleton().unwrap(), evidence);
            assert_eq!(
                provisional(|| contour.straight_skeleton())
                    .certified()
                    .unwrap()
                    .unwrap(),
                evidence
            );
            assert_eq!(evidence.source_edge_count(), segments.len());
            if simple {
                let graph = evidence
                    .skeleton()
                    .unwrap_or_else(|| panic!("single cover blocked: {:?}", evidence.blocker()));
                assert_eq!(graph.source_edge_count(), segments.len());
                assert!(graph.nodes().is_empty() && graph.arcs().is_empty());
                assert_eq!(graph.maximum_time(), &Real::from(5));
                let local = contour.straight_skeleton_local_arc_events().unwrap();
                assert_eq!(local.len(), segments.len());
                assert!(
                    contour
                        .straight_skeleton_global_contact_events()
                        .unwrap()
                        .is_empty()
                );
                for (index, event) in local.iter().enumerate() {
                    assert_eq!(event.kind(), StraightSkeletonLocalArcEventKind2::Vanish);
                    assert_eq!(event.source_edge(), index);
                    assert_eq!(event.time(), &Real::from(5));
                    assert_eq!(event.point(), &center);
                }
                assert_eq!(evidence.event_count(), 1);
                assert_eq!(
                    evidence.simultaneous_event_count(),
                    usize::from(segments.len() > 1)
                );
            } else {
                assert_eq!(
                    evidence.blocker(),
                    Some(&StraightSkeletonBlocker2::SelfContact)
                );
                assert!(evidence.skeleton().is_none());
                assert_eq!(evidence.event_count(), 0);
                for result in [
                    contour.straight_skeleton_local_arc_events().map(|_| ()),
                    contour
                        .straight_skeleton_global_contact_events()
                        .map(|_| ()),
                ] {
                    assert!(matches!(
                        result,
                        Err(hypercurve::ExactCurveError::Invalid {
                            operation: hypercurve::CurveOperation2::StraightSkeleton,
                            cause: hypercurve::CurveError::Topology(_),
                            ..
                        })
                    ));
                }
            }
        }
    }
}
