//! Finite moving sweeps, smooth covers, vanishing arcs and detached disks.

use super::*;

/// Check the sector's common collapse point and time against its straight bisector and both
/// timed parabolic branches.
#[test]
fn circular_sector_materializes_exact_three_support_vanish_event() {
    for clockwise in [false, true] {
        let origin = Point2::new(r(0), r(0));
        let right = Point2::new(r(1), r(0));
        let top = Point2::new(r(0), r(1));
        let (arc_start, arc_end, first_line_end, second_line_end) = if clockwise {
            (top.clone(), right.clone(), origin.clone(), top.clone())
        } else {
            (right.clone(), top.clone(), origin.clone(), right.clone())
        };
        let source = Contour2::try_new(vec![
            Segment2::Arc(
                CircularArc2::try_from_center(
                    arc_start,
                    arc_end.clone(),
                    origin.clone(),
                    clockwise,
                )
                .unwrap(),
            ),
            Segment2::Line(LineSeg2::try_new(arc_end, first_line_end.clone()).unwrap()),
            Segment2::Line(LineSeg2::try_new(first_line_end, second_line_end).unwrap()),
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
        let event_time = ((-r(2) + r(8).sqrt().unwrap()) / r(2)).unwrap();
        assert_eq!(skeleton.maximum_time(), &event_time);
        assert_eq!(skeleton.nodes().len(), 4);
        assert_eq!(skeleton.arcs().len(), 3);
        let terminal = &skeleton.nodes()[3];
        assert_eq!(terminal.point().x(), &event_time);
        assert_eq!(terminal.point().y(), &event_time);
        assert_eq!(terminal.time(), skeleton.maximum_time());
        let mut line_count = 0;
        let mut conic_count = 0;
        for arc in skeleton.arcs() {
            match arc.geometry() {
                StraightSkeletonArcGeometry2::LineSegment => line_count += 1,
                StraightSkeletonArcGeometry2::ConicBranch(branch) => {
                    let affine_time = branch
                        .affine_time()
                        .expect("sector parabola must retain its affine time coordinate");
                    conic_count += 1;
                    assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Parabolic);
                    let source_node = &skeleton.nodes()[arc.start_node()];
                    assert_eq!(
                        real_sign(
                            &branch.equation().evaluate(source_node.point()),
                            &CurveContext::STRICT
                        ),
                        Some(RealSign::Zero)
                    );
                    assert_eq!(affine_time.evaluate(source_node.point()), r(0));
                    assert_eq!(affine_time.evaluate(terminal.point()), event_time);
                }
            }
        }
        assert_eq!(line_count, 1);
        assert_eq!(conic_count, 2);
    }
}

/// Distinguish a sector vanish from a bubble. The two sides of the
/// bubble predict distinct, simultaneous splices after its local event.
#[test]
fn local_arc_queue_distinguishes_vanish_and_bubble_candidates() {
    let origin = Point2::new(r(0), r(0));
    let right = Point2::new(r(1), r(0));
    let top = Point2::new(r(0), r(1));
    let sector = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(right.clone(), top.clone(), origin.clone(), false)
                .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(top, origin.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(origin, right).unwrap()),
    ])
    .unwrap();
    let Classification::Decided(events) = sector
        .straight_skeleton_local_arc_events_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("sector local event must be decided");
    };
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].kind(), StraightSkeletonLocalArcEventKind2::Vanish);

    let left = Point2::new(r(-1), r(0));
    let right = Point2::new(r(1), r(0));
    let upper_left = Point2::new(r(-20), r(2));
    let upper_right = Point2::new(r(20), r(2));
    let bubble_source = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(upper_left.clone(), left.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(left, right.clone(), Point2::new(r(0), r(0)), false)
                .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(right, upper_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_right, upper_left).unwrap()),
    ])
    .unwrap();
    let bubble_events = bubble_source
        .straight_skeleton_local_arc_events_with_policy(&CurveContext::STRICT)
        .unwrap();
    let Classification::Decided(events) = bubble_events else {
        panic!("bubble local event must be decided: {bubble_events:?}");
    };
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].kind(), StraightSkeletonLocalArcEventKind2::Bubble);
    let Classification::Decided(splices) = bubble_source
        .straight_skeleton_splice_events_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("bubble fixture splice candidates must be decided");
    };
    assert_eq!(splices.len(), 2);
    assert!(
        splices
            .iter()
            .all(|event| [1, 2].contains(&event.source_vertex()))
    );
    // The inward side normals are (±2,19)/√365. At tangency the
    // translated line is 1 − t from the origin, so 2t = 1 + 2/√365.
    let norm = r(365).sqrt().unwrap();
    let time = ((r(1) + (r(2) / &norm).unwrap()) / r(2)).unwrap();
    let scale = ((r(1) - &time) / norm).unwrap();
    assert_eq!(
        compare_reals(events[0].time(), &time, &CurveContext::STRICT),
        Some(Ordering::Less)
    );
    for (event, vertex, x) in [(&splices[0], 1, 2), (&splices[1], 2, -2)] {
        assert_eq!(event.source_vertex(), vertex);
        assert_eq!(event.left_source_edge(), vertex - 1);
        assert_eq!(event.right_source_edge(), vertex);
        assert_eq!(
            compare_reals(event.time(), &time, &CurveContext::STRICT),
            Some(Ordering::Equal)
        );
        let contact = Point2::new(r(x) * &scale, r(19) * &scale);
        assert_eq!(
            crate::segment::points_equal(event.point(), &contact, &CurveContext::STRICT),
            Some(true)
        );
    }
    let evidence = bubble_source
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.stage(),
        StraightSkeletonStage2::Complete,
        "{evidence:?}"
    );
    assert!(evidence.event_count() >= 3);
    let skeleton = evidence.skeleton().unwrap();
    assert!(skeleton.nodes().len() > bubble_source.segments().len());
    assert!(matches!(
        compare_reals(skeleton.maximum_time(), &r(1), &CurveContext::STRICT),
        Some(Ordering::Equal | Ordering::Greater)
    ));
    let bubble_node = skeleton
        .nodes()
        .iter()
        .position(|node| node.kind() == &StraightSkeletonNodeKind2::BubbleEvent { source_edge: 1 })
        .expect("bubble must materialize its local edge event");
    assert_eq!(
        skeleton
            .arcs()
            .iter()
            .filter(|arc| arc.end_node() == bubble_node)
            .count(),
        2
    );

    let left = Point2::new(r(-1), r(0));
    let right = Point2::new(r(1), r(0));
    let upper_left = Point2::new(r(-20), r(2));
    let upper_right = Point2::new(r(20), r(2));
    let clockwise = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(left.clone(), upper_left.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_left, upper_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_right, right.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(right, left, Point2::new(r(0), r(0)), true).unwrap(),
        ),
    ])
    .unwrap();
    let evidence = clockwise
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.stage(),
        StraightSkeletonStage2::Complete,
        "{evidence:?}"
    );
    assert!(
        evidence.skeleton().unwrap().nodes().iter().any(|node| {
            node.kind() == &StraightSkeletonNodeKind2::BubbleEvent { source_edge: 3 }
        })
    );
    workspaces::sector(&sector);
}

/// The side lines meet the shrinking radius-three circle on the symmetry axis at
/// t = 51/25. Its detached disk disappears at t = 3. Vary the remaining boundary
/// so that zero, one, or three original edges vanish at that time.
#[test]
fn detached_disk_collapse_counts_each_wavefront_time_once() {
    // On the axis the sides meet at y = (13t - 15)/12. The top of the
    // shrinking disk is at y = 3 - t and a horizontal top moves to y = h - t.
    let triangle = &[(15, 5), (-15, 5)][..];
    let clipped = &[(15, 5), (15, 10), (-27, 10)][..];
    let tall = &[(27, 10), (-27, 10)][..];
    for (corners, groups, simultaneous, last_time, contact) in [
        (triangle, 2, 1, r(3), Some((0, 2))),
        (clipped, 3, 2, (r(27) / r(5)).unwrap(), Some((12, 7))),
        (tall, 3, 1, (r(27) / r(5)).unwrap(), None),
    ] {
        let left = Point2::from_values(-3, 0);
        let right = Point2::from_values(3, 0);
        let mut segments = vec![Segment2::Arc(
            CircularArc2::try_from_center(
                left.clone(),
                right.clone(),
                Point2::from_values(0, 0),
                false,
            )
            .unwrap(),
        )];
        let mut start = right;
        for end in corners
            .iter()
            .map(|&(x, y)| Point2::from_values(x, y))
            .chain([left])
        {
            segments.push(Segment2::Line(
                LineSeg2::try_new(start, end.clone()).unwrap(),
            ));
            start = end;
        }
        let reversed = segments
            .iter()
            .rev()
            .map(|segment| segment.reversed().unwrap())
            .collect();
        for edges in [segments, reversed] {
            let contour = Contour2::try_new(edges).unwrap();
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let evidence = contour.straight_skeleton_with_policy(&policy).unwrap();
                assert_eq!(evidence.blocker(), None);
                let graph = evidence.skeleton().unwrap();
                assert_eq!(graph.maximum_time(), &last_time);
                let bubble = graph
                    .nodes()
                    .iter()
                    .find(|node| {
                        matches!(node.kind(), StraightSkeletonNodeKind2::BubbleEvent { .. })
                    })
                    .unwrap();
                assert_eq!(bubble.time(), &(r(51) / r(25)).unwrap());
                assert_eq!(bubble.point(), &Point2::new(r(0), (r(24) / r(25)).unwrap()));
                let mut at_disk_collapse = graph.nodes().iter().filter(|node| node.time() == &r(3));
                assert_eq!(
                    at_disk_collapse.next().map(|node| node.point().clone()),
                    contact.map(|(x, y)| Point2::from_values(x, y))
                );
                assert!(at_disk_collapse.next().is_none());
                assert_eq!(evidence.event_count(), groups);
                assert_eq!(evidence.simultaneous_event_count(), simultaneous);
            }
        }
    }
}

/// Require the local event queue to discard a cone intersection outside the moving arc's
/// selected sheet.
#[test]
fn local_arc_queue_rejects_an_extraneous_cone_sheet_root() {
    let left = Point2::new(r(-1), r(0));
    let right = Point2::new(r(1), r(0));
    let upper_left = Point2::new(r(-3), r(1));
    let upper_right = Point2::new(r(3), r(2));
    let contour = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(upper_left.clone(), left.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(left, right.clone(), Point2::new(r(0), r(0)), false)
                .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(right, upper_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(upper_right, upper_left).unwrap()),
    ])
    .unwrap();
    let Classification::Decided(events) = contour
        .straight_skeleton_local_arc_events_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("branch validation must be decided");
    };
    assert!(events.is_empty());
}

/// Require two successive event times on a four-edge mixed contour and check the resulting six
/// nodes and five arcs.
#[test]
fn convex_mixed_wavefront_processes_successive_native_vanish_events() {
    for clockwise in [false, true] {
        let right = Point2::new(r(2), r(0));
        let top = Point2::new(r(0), r(2));
        let left = Point2::new(r(-1), r(0));
        let bottom = Point2::new(r(0), r(-1));
        let points = if clockwise {
            vec![top.clone(), right.clone(), bottom, left, top.clone()]
        } else {
            vec![right.clone(), top.clone(), left, bottom, right.clone()]
        };
        let mut segments = vec![Segment2::Arc(
            CircularArc2::try_from_center(
                points[0].clone(),
                points[1].clone(),
                Point2::new(r(0), r(0)),
                clockwise,
            )
            .unwrap(),
        )];
        segments.extend((1..4).map(|index| {
            Segment2::Line(
                LineSeg2::try_new(points[index].clone(), points[index + 1].clone()).unwrap(),
            )
        }));
        let source = Contour2::try_new(segments).unwrap();
        let evidence = source
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{evidence:?}"
        );
        assert_eq!(evidence.event_count(), 2);
        let skeleton = evidence.skeleton().unwrap();
        assert_eq!(skeleton.source_edge_count(), 4);
        assert_eq!(skeleton.nodes().len(), 6);
        assert_eq!(skeleton.arcs().len(), 5);
        assert!(
            skeleton
                .arcs()
                .iter()
                .filter(|arc| matches!(
                    arc.geometry(),
                    StraightSkeletonArcGeometry2::ConicBranch(_)
                ))
                .count()
                >= 2
        );
    }
}

/// Two connected semicircles about the origin share the unit radius. The
/// second stores the independently provable value sin²(e) + cos²(e).
#[test]
fn smooth_disk_recognition_reuses_proved_endpoint_incidence() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let squared = &sine * &sine + &cosine * &cosine;
    assert_ne!(squared, r(1));
    let right = Point2::new(r(1), r(0));
    let left = Point2::new(r(-1), r(0));
    let center = Point2::new(r(0), r(0));
    let contour = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(right.clone(), left.clone(), center.clone(), false)
                .unwrap(),
        ),
        Segment2::Arc(
            CircularArc2::new_unchecked_with_radius(left, right, center, squared, false, None)
                .unwrap(),
        ),
    ])
    .unwrap();
    let evidence = contour.straight_skeleton().unwrap();
    let graph = evidence
        .skeleton()
        .expect("the two smooth arcs cover the unit circle once");
    assert!(graph.nodes().is_empty() && graph.arcs().is_empty());
    assert_eq!(graph.maximum_time(), &r(1));
    assert_eq!(graph.source_edge_count(), 2);
}

/// A unit circle assembled from smooth arcs in either orientation expires at time one with an
/// empty graph.
#[test]
fn cocircular_smooth_contour_has_exact_empty_shape_preserving_skeleton() {
    for clockwise in [false, true] {
        let right = Point2::new(r(1), r(0));
        let left = Point2::new(r(-1), r(0));
        let center = Point2::new(r(0), r(0));
        let (first_start, first_end) = if clockwise {
            (left.clone(), right.clone())
        } else {
            (right.clone(), left.clone())
        };
        let source = Contour2::try_new(vec![
            Segment2::Arc(
                CircularArc2::try_from_center(
                    first_start.clone(),
                    first_end.clone(),
                    center.clone(),
                    clockwise,
                )
                .unwrap(),
            ),
            Segment2::Arc(
                CircularArc2::try_from_center(first_end, first_start, center.clone(), clockwise)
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
        let skeleton = evidence.skeleton().unwrap();
        assert!(skeleton.nodes().is_empty());
        assert!(skeleton.arcs().is_empty());
        assert_eq!(skeleton.maximum_time(), &r(1));
    }
}

/// Test membership on the moving arc between tracked endpoints, including a point on the circle
/// outside that sweep.
#[test]
fn active_circular_edge_validation_uses_its_finite_evolved_sweep() {
    let origin = Point2::new(r(0), r(0));
    let right = Point2::new(r(1), r(0));
    let top = Point2::new(r(0), r(1));
    let source = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(right.clone(), top.clone(), origin.clone(), false)
                .unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(top, origin.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(origin, right).unwrap()),
    ])
    .unwrap();
    let records = source
        .segments()
        .iter()
        .enumerate()
        .map(|(source_edge, segment)| ShapePreservingSupportRecord2 {
            geometry: shape_preserving_support(segment, RealSign::Positive).unwrap(),
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
        })
        .collect::<Vec<_>>();
    let nodes = source
        .segments()
        .iter()
        .enumerate()
        .map(|(source_vertex, segment)| StraightSkeletonNode2 {
            point: segment.start().clone(),
            time: Real::zero(),
            kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
        })
        .collect::<Vec<_>>();
    let active = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2],
        pair_start: BTreeMap::from([((2, 0), 0), ((0, 1), 1), ((1, 2), 2)]),
        pair_branch: BTreeMap::new(),
    };
    let time = (r(1) / r(4)).unwrap();
    let radial = ((r(3) * r(2).sqrt().unwrap()) / r(8)).unwrap();
    let inside = Point2::new(radial.clone(), radial);
    let query = || {
        active_shape_preserving_edge_contains_point_at_time(
            &active,
            &records,
            &nodes,
            0,
            &inside,
            &time,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
    };
    assert!(matches!(
        crate::storage::interrupt_owner::<crate::segment::CircularArcRetainedFacts2, _>(
            0, None, query
        ),
        Err(crate::CurveError::StorageUnavailable)
    ));
    assert!(query().unwrap().unwrap());
    assert!(
        !active_shape_preserving_edge_contains_point_at_time(
            &active,
            &records,
            &nodes,
            0,
            &Point2::new(-(r(3) / r(4)).unwrap(), r(0)),
            &time,
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap()
    );
}

/// The radius-two circle shrinks between x = t and x = 2 − t. At time
/// one the two tracked endpoints coincide at (1, 0). Rewriting the left
/// line constant using the unit-circle identity must preserve the collapse.
#[test]
fn circular_edge_collapse_preserves_geometric_endpoint_identity() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let equivalent_zero = &sine * &sine + &cosine * &cosine - r(1);
    assert_ne!(equivalent_zero, r(0));
    let p = Point2::from_values;
    let source = Contour2::try_new(vec![
        Segment2::Arc(CircularArc2::try_from_center(p(2, 0), p(0, 2), p(0, 0), false).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(0, 2), p(0, -5)).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(0, -5), p(2, -5)).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(2, -5), p(2, 0)).unwrap()),
    ])
    .unwrap();
    let (mut records, nodes, active) = initial_shape_preserving_state(&source, RealSign::Positive);
    for offset in [r(0), equivalent_zero] {
        let ShapePreservingSupport2::Line { constant, .. } = &mut records[1].geometry else {
            panic!("the left side is a line")
        };
        *constant = offset;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let before = Real::one() - (Real::one() / Real::from(1_u64 << 40)).unwrap();
            let radius = r(2) - &before;
            for (x, included) in [(radius.clone(), true), (-radius, false)] {
                assert_eq!(
                    active_shape_preserving_edge_contains_point_at_time(
                        &active,
                        &records,
                        &nodes,
                        0,
                        &Point2::new(x, r(0)),
                        &before,
                        RealSign::Positive,
                        &policy,
                    )
                    .unwrap(),
                    Ok(included)
                );
            }
            let expected = Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents);
            let closed = active_shape_preserving_edge_contains_point_at_time(
                &active,
                &records,
                &nodes,
                0,
                &p(1, 0),
                &r(1),
                RealSign::Positive,
                &policy,
            )
            .unwrap();
            assert_eq!(closed, expected);
            let interior = active_shape_preserving_edge_strictly_contains_point_at_time(
                &active,
                &records,
                &nodes,
                0,
                &p(-1, 0),
                &r(1),
                RealSign::Positive,
                &policy,
            )
            .unwrap();
            assert_eq!(interior, expected);
        }
    }
}

/// An original circle reaching its apex needs a collapse. A recorded center
/// on a nonzero circle is invalid incidence. Either differs from an open
/// radius sign when classifying a junction at the current event time.
#[test]
fn circular_edge_turn_preserves_radius_and_incidence_evidence() {
    let source = contour(&[(0, 0), (1, 0), (0, 1)]);
    let (mut records, mut nodes, active) =
        initial_shape_preserving_state(&source, RealSign::Positive);
    records[2].geometry = ShapePreservingSupport2::Line {
        normal_x: r(0),
        normal_y: r(1),
        constant: r(-1),
    };
    nodes[0].time = r(1);
    for (radius, x, expected) in [
        (
            r(1),
            0,
            Err(StraightSkeletonBlocker2::CircularRadiusCollapseRequired { source_edge: 17 }),
        ),
        (r(3), 0, Err(StraightSkeletonBlocker2::InvalidSplitTopology)),
        (
            r(1) + crate::test_support::terminally_unresolved_zero(),
            0,
            Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
        ),
        (r(3), 2, Ok(false)),
        (r(-1), 2, Ok(true)),
    ] {
        records[0] = source_support(
            17,
            ShapePreservingSupport2::Circle {
                center: Point2::from_values(0, 0),
                signed_radius: radius,
            },
        );
        nodes[0].point = Point2::from_values(x, 0);
        assert_eq!(
            active_shape_preserving_vertex_is_reflex(
                &active,
                &records,
                &nodes,
                0,
                &r(1),
                RealSign::Positive,
                &CurveContext::STRICT,
            )
            .unwrap(),
            expected
        );
    }
}
