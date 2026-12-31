//! Linear and conic traces, their clocks, and the choice of a junction after tangency.

use super::*;

/// A straight seam moves along the common normal only when both unit-speed
/// supports coincide. Strict comparison can also leave their separation open.
#[test]
fn parallel_line_trajectory_preserves_undecided_separation() {
    let line = |constant| ShapePreservingSupport2::Line {
        normal_x: Real::one(),
        normal_y: Real::zero(),
        constant,
    };
    let first = line(Real::zero());
    for (offset, reason) in [
        (Real::zero(), None),
        (Real::one(), Some(crate::UncertaintyReason::Unsupported)),
        (
            crate::test_support::terminally_unresolved_zero(),
            Some(crate::UncertaintyReason::RealSign),
        ),
    ] {
        let trajectory = shape_preserving_vertex_trajectory(
            0,
            1,
            0,
            Point2::new(r(0), r(2)),
            &r(0),
            &first,
            &line(offset),
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap();
        match (trajectory, reason) {
            (Classification::Decided(path), None) => {
                assert_eq!(path.kind(), StraightSkeletonTrajectoryKind2::Linear);
                assert_eq!(
                    path.affine_time()
                        .unwrap()
                        .evaluate(&Point2::new(r(3), r(2))),
                    r(3)
                );
            }
            (Classification::Uncertain(actual), Some(expected)) => assert_eq!(actual, expected),
            (actual, expected) => {
                panic!("unexpected trajectory {actual:?} for reason {expected:?}")
            }
        }
    }
}

/// At both ends of a chord, the initial point must satisfy its parabolic bisector and have
/// affine wavefront time zero.
#[test]
fn mixed_line_arc_vertices_have_exact_parabolic_trajectories() {
    let left = Point2::new(r(-1), r(0));
    let right = Point2::new(r(1), r(0));
    let source = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(
                left.clone(),
                right.clone(),
                Point2::new(r(0), r(0)),
                false,
            )
            .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(right, left).unwrap()),
    ])
    .unwrap();
    let Classification::Decided(trajectories) = source
        .straight_skeleton_vertex_trajectories_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("mixed line/arc trajectories must be decided");
    };
    assert_eq!(trajectories.len(), 2);
    for trajectory in trajectories {
        assert_eq!(
            trajectory.kind(),
            StraightSkeletonTrajectoryKind2::Parabolic
        );
        let StraightSkeletonTrajectoryGeometry2::Conic(conic) = trajectory.geometry() else {
            panic!("line/circle vertex must retain a conic");
        };
        assert_eq!(
            real_sign(&conic.evaluate(trajectory.start()), &CurveContext::STRICT),
            Some(RealSign::Zero)
        );
        assert_eq!(
            trajectory
                .affine_time()
                .unwrap()
                .evaluate(trajectory.start()),
            r(0)
        );
    }
}

/// Trace both ends of a unit semicircle's chord to the shared event at (0, −1/2), time 1/2, in
/// both contour orientations.
#[test]
fn circular_segment_materializes_exact_parabolic_terminal_branches() {
    for clockwise in [false, true] {
        let left = Point2::new(r(-1), r(0));
        let right = Point2::new(r(1), r(0));
        let (arc_start, arc_end) = if clockwise {
            (right.clone(), left.clone())
        } else {
            (left.clone(), right.clone())
        };
        let source = Contour2::try_new(vec![
            Segment2::Arc(
                CircularArc2::try_from_center(
                    arc_start,
                    arc_end,
                    Point2::new(r(0), r(0)),
                    clockwise,
                )
                .unwrap(),
            ),
            Segment2::Line(
                LineSeg2::try_new(
                    if clockwise {
                        left.clone()
                    } else {
                        right.clone()
                    },
                    if clockwise { right } else { left },
                )
                .unwrap(),
            ),
        ])
        .unwrap();
        let evidence = source
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{evidence:?}"
        );
        assert_eq!(evidence.event_count(), 1);
        assert_eq!(evidence.simultaneous_event_count(), 1);
        let skeleton = evidence.skeleton().unwrap();
        let half = (r(1) / r(2)).unwrap();
        assert_eq!(skeleton.maximum_time(), &half);
        assert_eq!(skeleton.nodes().len(), 3);
        assert_eq!(skeleton.arcs().len(), 2);
        let terminal = &skeleton.nodes()[2];
        assert_eq!(terminal.point(), &Point2::new(r(0), -half.clone()));
        assert_eq!(terminal.time(), &half);
        assert!(matches!(
            terminal.kind(),
            StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges
            } if collapsed_source_edges == &[0, 1]
        ));
        for arc in skeleton.arcs() {
            let StraightSkeletonArcGeometry2::ConicBranch(branch) = arc.geometry() else {
                panic!("circular-segment skeleton branch must retain its timed conic");
            };
            let affine_time = branch
                .affine_time()
                .expect("circular-segment branch must retain affine time");
            assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Parabolic);
            assert_eq!(
                real_sign(
                    &branch.equation().evaluate(terminal.point()),
                    &CurveContext::STRICT
                ),
                Some(RealSign::Zero)
            );
            assert_eq!(affine_time.evaluate(terminal.point()), half);
        }
    }
}

/// A line sliding along the shrinking circle's bottom and two internally
/// tangent circles each trace a line. Check the implicit carrier and its
/// clock at the initial junction and again after one unit of inward travel.
#[test]
fn persistent_tangencies_trace_timed_lines() {
    let origin = Point2::new(r(0), r(0));
    let circle = |x, y, radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(x), r(y)),
        signed_radius: r(radius),
    };
    let line = ShapePreservingSupport2::Line {
        normal_x: r(0),
        normal_y: r(1),
        constant: r(0),
    };
    for (first, second, start, later) in [
        (line, circle(0, 3, 3), origin, Point2::new(r(0), r(1))),
        (
            circle(0, 0, 2),
            circle(1, 0, 1),
            Point2::new(r(2), r(0)),
            Point2::new(r(1), r(0)),
        ),
    ] {
        for (left, right) in [(&first, &second), (&second, &first)] {
            let Classification::Decided(trajectory) = shape_preserving_vertex_trajectory(
                0,
                0,
                1,
                start.clone(),
                &r(0),
                left,
                right,
                RealSign::Positive,
                &CurveContext::STRICT,
            )
            .unwrap() else {
                panic!("persistent tangency must have a trajectory");
            };
            assert_eq!(trajectory.kind(), StraightSkeletonTrajectoryKind2::Linear);
            let StraightSkeletonTrajectoryGeometry2::Line { x, y, constant } =
                trajectory.geometry()
            else {
                panic!("persistent tangency must retain its supporting line");
            };
            assert_ne!(x * x + y * y, r(0));
            for (point, time) in [(&start, 0), (&later, 1)] {
                assert_eq!(x * point.x() + y * point.y() + constant, r(0));
                assert_eq!(trajectory.affine_time().unwrap().evaluate(point), r(time));
            }
        }
    }
}

/// Distinct signed radius intercepts at one center can agree in magnitude
/// for a single instant. The entire circle at that time supplies no moving junction.
#[test]
fn isolated_concentric_coincidence_has_no_vertex_trajectory() {
    let circle = |radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(radius),
    };
    let outcome = shape_preserving_vertex_trajectory(
        0,
        0,
        1,
        Point2::new(r(1), r(0)),
        &r(2),
        &circle(3),
        &circle(1),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap();
    assert!(matches!(
        outcome,
        Classification::Uncertain(crate::UncertaintyReason::Unsupported)
    ));
}

/// At a generated seam the selected point lies on the circle at the node's
/// event time. A circle born at time two has radius three at time five.
#[test]
fn generated_cocircular_seam_uses_its_live_radius_and_start_time() {
    let circle = ShapePreservingSupport2::Circle {
        center: Point2::from_values(-1, 2),
        signed_radius: r(2),
    };
    let trajectory = |start: Point2, time: i32| {
        shape_preserving_vertex_trajectory(
            0,
            0,
            1,
            start,
            &r(time),
            &circle,
            &circle,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap()
    };
    let Classification::Decided(path) = trajectory(Point2::from_values(2, 2), 5) else {
        panic!("the expanding radius selects a direction");
    };
    let time = path.affine_time().unwrap();
    assert_eq!(time.evaluate(path.start()), r(5));
    assert_eq!(time.evaluate(&Point2::from_values(3, 2)), r(6));
    assert!(matches!(
        trajectory(Point2::from_values(-1, 2), 2),
        Classification::Uncertain(crate::UncertaintyReason::Boundary)
    ));
}

/// Opposite signs, equal signed radii with distinct centers, and unequal
/// positive radii select elliptic, linear and hyperbolic supports respectively.
#[test]
fn circle_support_pairs_classify_exact_conic_families() {
    let policy = CurveContext::STRICT;
    let root_two = r(2).sqrt().unwrap();
    let opposite = shape_preserving_vertex_trajectory(
        0,
        0,
        1,
        Point2::new(r(0), r(1)),
        &Real::zero(),
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(-1), r(0)),
            signed_radius: root_two.clone(),
        },
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(1), r(0)),
            signed_radius: -root_two.clone(),
        },
        RealSign::Positive,
        &policy,
    )
    .unwrap();
    let Classification::Decided(opposite) = opposite else {
        panic!("opposite circle trajectory must be decided");
    };
    assert_eq!(opposite.kind(), StraightSkeletonTrajectoryKind2::Elliptic);
    let StraightSkeletonTrajectoryGeometry2::Conic(conic) = opposite.geometry() else {
        panic!("opposite circles must retain a conic");
    };
    assert_eq!(
        real_sign(&conic.evaluate(opposite.start()), &policy),
        Some(RealSign::Zero)
    );

    let equal = shape_preserving_vertex_trajectory(
        0,
        0,
        1,
        Point2::new(r(0), r(1)),
        &Real::zero(),
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(-1), r(0)),
            signed_radius: root_two.clone(),
        },
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(1), r(0)),
            signed_radius: root_two,
        },
        RealSign::Positive,
        &policy,
    )
    .unwrap();
    let Classification::Decided(equal) = equal else {
        panic!("equal circle trajectory must be decided");
    };
    assert_eq!(equal.kind(), StraightSkeletonTrajectoryKind2::Linear);
    assert!(equal.affine_time().is_none());
    let StraightSkeletonTrajectoryGeometry2::Line { x, y, constant } = equal.geometry() else {
        panic!("equal radii at distinct centers must trace their perpendicular bisector");
    };
    assert_ne!(x, &Real::zero());
    assert_eq!(y, &Real::zero());
    assert_eq!(constant, &Real::zero());

    let unequal = shape_preserving_vertex_trajectory(
        0,
        0,
        1,
        Point2::new(r(0), r(3)),
        &Real::zero(),
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(0), r(0)),
            signed_radius: r(3),
        },
        &ShapePreservingSupport2::Circle {
            center: Point2::new(r(4), r(0)),
            signed_radius: r(5),
        },
        RealSign::Positive,
        &policy,
    )
    .unwrap();
    let Classification::Decided(unequal) = unequal else {
        panic!("unequal circle trajectory must be decided");
    };
    assert_eq!(unequal.kind(), StraightSkeletonTrajectoryKind2::Hyperbolic);
}

/// Evaluate selected intersections of moving support pairs against rational coordinates and the
/// exact roots of 15 and 7.
#[test]
fn tracked_support_pairs_evaluate_exact_points_during_local_evolution() {
    let policy = CurveContext::STRICT;
    let horizontal = ShapePreservingSupport2::Line {
        normal_x: r(0),
        normal_y: r(1),
        constant: r(0),
    };
    let vertical = ShapePreservingSupport2::Line {
        normal_x: r(-1),
        normal_y: r(0),
        constant: r(-10),
    };
    let Ok(Some(line_point)) = tracked_support_pair_point_at_time(
        &horizontal,
        &vertical,
        &Point2::new(r(10), r(0)),
        &Real::zero(),
        &r(2),
        RealSign::Positive,
        None,
        &policy,
    )
    .unwrap() else {
        panic!("line pair must retain its unique moving intersection");
    };
    assert_eq!(line_point, Point2::new(r(8), r(2)));

    let circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(5),
    };
    let Ok(Some(line_circle_point)) = tracked_support_pair_point_at_time(
        &horizontal,
        &circle,
        &Point2::new(r(5), r(0)),
        &Real::zero(),
        &r(1),
        RealSign::Positive,
        None,
        &policy,
    )
    .unwrap() else {
        panic!("line/circle pair must retain the selected parabola branch");
    };
    assert_eq!(line_circle_point.x(), &r(15).sqrt().unwrap());
    assert_eq!(line_circle_point.y(), &r(1));

    let second_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(6), r(0)),
        signed_radius: r(5),
    };
    let Ok(Some(circle_circle_point)) = tracked_support_pair_point_at_time(
        &circle,
        &second_circle,
        &Point2::new(r(3), r(4)),
        &Real::zero(),
        &r(1),
        RealSign::Positive,
        None,
        &policy,
    )
    .unwrap() else {
        panic!("circle pair must retain the selected conic branch");
    };
    assert_eq!(circle_circle_point.x(), &r(3));
    assert_eq!(circle_circle_point.y(), &r(7).sqrt().unwrap());
}

/// Two radius-three disks touch at time zero. Expansion by two produces
/// exactly (0,4) and (0,-4); the touching start is common to both branches.
#[test]
fn tangent_start_needs_a_branch_for_two_departing_vertices() {
    let circle = |x| ShapePreservingSupport2::Circle {
        center: Point2::new(r(x), r(0)),
        signed_radius: r(-3),
    };
    let point = |hint| {
        tracked_support_pair_point_at_time(
            &circle(-3),
            &circle(3),
            &Point2::new(r(0), r(0)),
            &r(0),
            &r(2),
            RealSign::Positive,
            hint,
            &CurveContext::STRICT,
        )
        .unwrap()
    };
    assert_eq!(
        point(None),
        Err(StraightSkeletonBlocker2::AmbiguousWavefrontBranch)
    );
    let upper = point(Some(RealSign::Positive)).unwrap().unwrap();
    let lower = point(Some(RealSign::Negative)).unwrap().unwrap();
    assert_eq!(upper, Point2::new(r(0), r(4)));
    assert_eq!(lower, Point2::new(r(0), r(-4)));
}

/// At the birth instant the two antiparallel carriers coincide along a line.
/// A request for forward evolution at that instant has no advancing vertex.
#[test]
fn newborn_coincident_pair_has_no_forward_event_at_its_start_time() {
    let line = |normal, constant| ShapePreservingSupport2::Line {
        normal_x: r(normal),
        normal_y: r(0),
        constant: r(constant),
    };
    assert_eq!(
        tracked_support_pair_point_at_time(
            &line(1, 0),
            &line(-1, -4),
            &Point2::new(r(2), r(3)),
            &r(2),
            &r(2),
            RealSign::Positive,
            None,
            &CurveContext::STRICT
        )
        .unwrap(),
        Ok(None)
    );
}

/// On identical moving supports the recorded junction selects one normal or
/// radial trajectory, even though the full carrier has infinitely many points.
#[test]
fn persistent_seam_tracks_the_start_and_excludes_other_carrier_points() {
    let line = ShapePreservingSupport2::Line {
        normal_x: r(1),
        normal_y: r(0),
        constant: r(2),
    };
    let circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(4), r(5)),
        signed_radius: r(7),
    };
    for (support, start, expected, other) in [
        (
            line,
            Point2::new(r(3), r(6)),
            Point2::new(r(5), r(6)),
            Point2::new(r(5), r(7)),
        ),
        (
            circle,
            Point2::new(r(4), r(11)),
            Point2::new(r(4), r(9)),
            Point2::new(r(8), r(5)),
        ),
    ] {
        let matches = |point| {
            tracked_support_pair_branch_matches(
                &support,
                &support,
                &start,
                &r(1),
                point,
                &r(3),
                RealSign::Positive,
                None,
                &CurveContext::STRICT,
            )
        };
        assert_eq!(matches(&other).unwrap(), Ok(false));
        assert_eq!(matches(&expected).unwrap(), Ok(true));
        assert_eq!(
            tracked_support_pair_point_at_time(
                &support,
                &support,
                &start,
                &r(1),
                &r(3),
                RealSign::Positive,
                None,
                &CurveContext::STRICT
            )
            .unwrap(),
            Ok(Some(expected))
        );
    }
}
