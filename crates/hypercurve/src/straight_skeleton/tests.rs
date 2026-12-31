mod workspaces;

use super::*;
use crate::arc_bezier::rational_bezier_circular_arc;
use crate::{
    CircularArc2, CubicBezier2, Curve2, CurveGeometry2, CurvePath2, LineSeg2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Segment2,
};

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

/// Lift a signed fixture coordinate or time into an exact scalar.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Join consecutive integer vertices by exact line segments and close the ring back to its
/// first vertex.
fn contour(points: &[(i32, i32)]) -> Contour2 {
    let points = points
        .iter()
        .map(|(x, y)| Point2::new(r(*x), r(*y)))
        .collect::<Vec<_>>();
    let segments = (0..points.len())
        .map(|index| {
            Segment2::Line(
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .unwrap(),
            )
        })
        .collect();
    Contour2::try_new(segments).unwrap()
}

/// Attach the authored index used in circle-lifetime diagnostics.
fn source_support(
    source_edge: usize,
    geometry: ShapePreservingSupport2,
) -> ShapePreservingSupportRecord2 {
    ShapePreservingSupportRecord2 {
        geometry,
        provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
    }
}

/// Assign each source edge its initial moving support and each junction a time-zero node. Seed
/// the live cycle with those source indices and no branch selections.
fn initial_shape_preserving_state(
    contour: &Contour2,
    orientation: RealSign,
) -> (
    Vec<ShapePreservingSupportRecord2>,
    Vec<StraightSkeletonNode2>,
    ActiveShapePreservingCycle2,
) {
    let records = contour
        .segments()
        .iter()
        .enumerate()
        .map(|(source_edge, segment)| {
            source_support(
                source_edge,
                shape_preserving_support(segment, orientation).unwrap(),
            )
        })
        .collect::<Vec<_>>();
    let nodes = contour
        .segments()
        .iter()
        .enumerate()
        .map(|(source_vertex, segment)| StraightSkeletonNode2 {
            point: segment.start().clone(),
            time: Real::zero(),
            kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
        })
        .collect::<Vec<_>>();
    let count = records.len();
    let active = ActiveShapePreservingCycle2 {
        supports: (0..count).collect(),
        pair_start: (0..count)
            .map(|right| (((right + count - 1) % count, right), right))
            .collect(),
        pair_branch: BTreeMap::new(),
    };
    (records, nodes, active)
}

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

/// Exercise family admission through closed paths, checking the completed graph for supported
/// reductions and the recorded curve index and family for blockers.
#[test]
fn curve_path_dispatch_preserves_native_families_and_evidence_capabilities() {
    for family in [CurveFamily2::Line, CurveFamily2::CircularArc] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::NativeExact
        );
    }
    for family in [
        CurveFamily2::QuadraticBezier,
        CurveFamily2::CubicBezier,
        CurveFamily2::PolynomialBSpline,
        CurveFamily2::AnalyticParallel,
    ] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::CertifiedLineImage
        );
    }
    for family in [
        CurveFamily2::RationalQuadraticBezier,
        CurveFamily2::RationalBezier,
        CurveFamily2::Nurbs,
    ] {
        assert_eq!(
            family.straight_skeleton_support(),
            StraightSkeletonCurveFamilySupport2::CertifiedLineOrCircularArc
        );
    }
    let square = contour(&[(0, 0), (4, 0), (4, 4), (0, 4)]);
    let path = CurvePath2::try_new(
        square
            .segments()
            .iter()
            .map(|segment| match segment {
                Segment2::Line(line) => Curve2::try_from(line.clone()).unwrap(),
                Segment2::Arc(arc) => Curve2::try_from(arc.clone()).unwrap(),
            })
            .collect(),
    )
    .unwrap();
    let evidence = path
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);

    let line_start = Point2::new(r(0), r(0));
    let line_end = Point2::new(r(4), r(0));
    let line_controls = vec![
        line_start.clone(),
        Point2::new(r(2), r(0)),
        line_end.clone(),
    ];
    for line_image_edge in [
        Curve2::try_from(QuadraticBezier2::new(
            line_start.clone(),
            Point2::new(r(2), r(0)),
            line_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(CubicBezier2::new(
            line_start.clone(),
            Point2::new(r(1), r(0)),
            Point2::new(r(3), r(0)),
            line_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                line_start.clone(),
                Point2::new(r(2), r(0)),
                line_end.clone(),
                r(1),
                r(2),
                r(1),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    line_start.clone(),
                    Point2::new(r(1), r(0)),
                    Point2::new(r(3), r(0)),
                    line_end.clone(),
                ],
                vec![r(1), r(2), r(3), r(1)],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_polynomial_bspline_with_policy(
            2,
            line_controls.clone(),
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value(),
        Curve2::try_nurbs_with_policy(
            2,
            line_controls,
            vec![r(1), r(2), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value(),
    ] {
        let family = line_image_edge.family();
        let path = CurvePath2::try_new(vec![
            line_image_edge,
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(4), r(0)), Point2::new(r(4), r(4))).unwrap(),
            )
            .unwrap(),
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(4), r(4)), Point2::new(r(0), r(4))).unwrap(),
            )
            .unwrap(),
            Curve2::try_from(
                LineSeg2::try_new(Point2::new(r(0), r(4)), Point2::new(r(0), r(0))).unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        let evidence = path
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{family:?}: {evidence:?}"
        );
    }

    let right = Point2::new(r(1), r(0));
    let top = Point2::new(r(0), r(1));
    let center = Point2::new(r(0), r(0));
    let arc =
        CircularArc2::try_from_center(right.clone(), top.clone(), center.clone(), false).unwrap();
    let rational_arc = arc
        .rational_bezier_decomposition_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value()
        .spans()[0]
        .curve()
        .clone();
    let rational_arc_controls = rational_arc
        .control_points()
        .into_iter()
        .cloned()
        .collect::<Vec<_>>();
    let rational_arc_weights = rational_arc
        .weights()
        .into_iter()
        .cloned()
        .collect::<Vec<_>>();
    let general_rational_arc =
        RationalBezier2::try_new(rational_arc_controls.clone(), rational_arc_weights.clone())
            .unwrap();
    let elevated_rational_arc = general_rational_arc.elevated_to_degree(4).unwrap();
    let nurbs_arc = Curve2::try_nurbs_with_policy(
        2,
        rational_arc_controls.clone(),
        rational_arc_weights.clone(),
        vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    for curve in [
        Curve2::try_from(rational_arc).unwrap(),
        Curve2::try_from(general_rational_arc).unwrap(),
        Curve2::try_from(elevated_rational_arc).unwrap(),
        nurbs_arc,
    ] {
        let family = curve.family();
        let degree = match curve.geometry() {
            Some(CurveGeometry2::RationalQuadraticBezier(_)) => 2,
            Some(CurveGeometry2::RationalBezier(curve)) => curve.degree(),
            Some(CurveGeometry2::Nurbs(curve)) => curve.degree(),
            _ => unreachable!(),
        };
        let rational_sector = CurvePath2::try_new(vec![
            curve,
            Curve2::try_from(LineSeg2::try_new(top.clone(), center.clone()).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(center.clone(), right.clone()).unwrap()).unwrap(),
        ])
        .unwrap();
        let evidence = rational_sector
            .straight_skeleton_with_policy(&CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            evidence.stage(),
            StraightSkeletonStage2::Complete,
            "{family:?} degree {degree}: {evidence:?}"
        );
    }
    let noncircular_rational = RationalBezier2::try_new(
        vec![
            Point2::new(r(0), r(0)),
            Point2::new(r(1), r(1)),
            Point2::new(r(2), r(0)),
        ],
        vec![r(1), r(1), r(1)],
    )
    .unwrap();
    assert_eq!(
        rational_bezier_circular_arc(&noncircular_rational, &CurveContext::STRICT).unwrap(),
        Classification::Decided(None)
    );

    let first = Point2::new(r(0), r(0));
    let second = Point2::new(r(2), r(0));
    let unsupported = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            first.clone(),
            Point2::new(r(1), r(1)),
            second.clone(),
        ))
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            second,
            Point2::new(r(1), r(-1)),
            first,
        ))
        .unwrap(),
    ])
    .unwrap();
    let evidence = unsupported
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.blocker(),
        Some(&StraightSkeletonBlocker2::UnsupportedCurveFamily {
            curve_index: 0,
            family: CurveFamily2::QuadraticBezier,
        })
    );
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

/// The endpoints of the two semicircles lie on the unit circle. Every skeleton
/// entry point must validate the stored radius before making a wavefront claim.
#[test]
fn skeleton_queries_validate_stored_circle_incidence() {
    for radius_squared in [
        r(4),
        r(1) + crate::test_support::terminally_unresolved_zero(),
    ] {
        let arc = |a, b| {
            Segment2::Arc(
                CircularArc2::new_unchecked_with_radius(
                    Point2::new(r(a), r(0)),
                    Point2::new(r(b), r(0)),
                    Point2::new(r(0), r(0)),
                    radius_squared.clone(),
                    false,
                    None,
                )
                .unwrap(),
            )
        };
        let source = Contour2::try_new(vec![arc(1, -1), arc(-1, 1)]).unwrap();
        let errors = [
            source.straight_skeleton_vertex_trajectories().unwrap_err(),
            source.straight_skeleton_splice_events().unwrap_err(),
            source.straight_skeleton_local_arc_events().unwrap_err(),
            source
                .straight_skeleton_global_contact_events()
                .unwrap_err(),
        ];
        if radius_squared == r(4) {
            for error in errors
                .into_iter()
                .chain([source.straight_skeleton().unwrap_err()])
            {
                assert!(matches!(
                    error,
                    crate::ExactCurveError::Invalid {
                        operation: crate::CurveOperation2::StraightSkeleton,
                        cause: crate::CurveError::RadiusMismatch,
                        ..
                    }
                ));
            }
        } else {
            for error in errors {
                let crate::ExactCurveError::Blocked(blocker) = error else {
                    panic!("unresolved circle incidence must retain a blocker")
                };
                assert_eq!(blocker.reason(), crate::UncertaintyReason::RealSign);
            }
            let evidence = source.straight_skeleton().unwrap();
            assert_eq!(evidence.stage(), StraightSkeletonStage2::InputValidation);
            assert!(evidence.skeleton().is_none());
            assert_eq!(
                evidence.blocker(),
                Some(&StraightSkeletonBlocker2::UncertainCurveFamilyReduction {
                    curve_index: 0,
                    family: CurveFamily2::CircularArc,
                    reason: crate::UncertaintyReason::RealSign,
                })
            );
        }
    }
}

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

/// Exercise both ways an arc's endpoints meet, including the splice and global-contact evidence
/// on the bubble fixture.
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

/// A new junction across the cycle seam needs the same collapse node for each
/// removed support. Missing incidence and conflicting nodes have distinct blockers.
#[test]
fn surviving_pair_requires_a_complete_collapse_chain() {
    let cycle = [2, 3, 4, 5];
    let starts = BTreeMap::from([((2, 3), 8)]);
    let propagate = |pair, collapses| propagated_pair_start_node(&cycle, pair, &starts, &collapses);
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
            cycle.into_iter().map(|support| (support, 9)).collect()
        ),
        Err(StraightSkeletonBlocker2::InvalidSplitTopology)
    );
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

/// Track the reflex line–arc join through its splice at time 1/2 and verify its generated
/// support in the completed topology.
#[test]
fn reflex_line_arc_fixture_has_an_exact_first_splice() {
    let p = Point2::new(r(3), r(0));
    let a = Point2::new(r(1), r(0));
    let b = Point2::new(r(0), r(1));
    let q = Point2::new(r(-4), r(0));
    let lower_left = Point2::new(r(-4), r(-3));
    let lower_right = Point2::new(r(3), r(-3));
    let source = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(p.clone(), a.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(a, b.clone(), Point2::new(r(0), r(0)), false).unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(b, q.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(q, lower_left.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(lower_left, lower_right.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(lower_right, p).unwrap()),
    ])
    .unwrap();
    assert_eq!(
        real_sign(
            &source.signed_area().unwrap().unwrap(),
            &CurveContext::STRICT
        ),
        Some(RealSign::Positive)
    );
    assert_eq!(
        source
            .has_self_contacts_with_policy(&CurveContext::STRICT)
            .unwrap(),
        Classification::Decided(false)
    );
    let Classification::Decided(splices) = source
        .straight_skeleton_splice_events_with_policy(&CurveContext::STRICT)
        .unwrap()
    else {
        panic!("splice fixture must be decided");
    };
    assert_eq!(splices.len(), 1, "{splices:?}");
    assert_eq!(splices[0].source_vertex(), 1);
    assert_eq!(splices[0].left_source_edge(), 0);
    assert_eq!(splices[0].right_source_edge(), 1);
    assert_eq!(splices[0].time(), &(r(1) / r(2)).unwrap());
    assert_eq!(
        splices[0].point(),
        &Point2::new(r(0), -(r(1) / r(2)).unwrap())
    );
    let (mut records, mut nodes, active) =
        initial_shape_preserving_state(&source, RealSign::Positive);
    let mut arcs = Vec::new();
    let mut cycles = vec![active];
    let completion = complete_shape_preserving_edge_cycles(
        &mut nodes,
        &mut arcs,
        &mut records,
        &mut cycles,
        &Real::zero(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert!(cycles.iter().all(|cycle| cycle.supports.is_empty()));
    assert_eq!(completion.events.len(), 7);
    assert!(nodes.iter().any(|node| matches!(
        node.kind(),
        StraightSkeletonNodeKind2::SpliceEvent {
            source_vertex: 1,
            left_source_edge: 0,
            right_source_edge: 1,
        }
    )));
    assert!(records.iter().any(|record| matches!(
        record.provenance,
        StraightSkeletonSupportProvenance2::SpliceArc {
            left_source_edge: 0,
            right_source_edge: 1,
            ..
        }
    )));
    assert!(nodes.iter().any(|node| matches!(
        node.kind(),
        StraightSkeletonNodeKind2::SqueezeEvent {
            first: StraightSkeletonSupportProvenance2::SpliceArc {
                left_source_edge: 0,
                right_source_edge: 1,
                ..
            },
            second: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 2 },
        }
    )));
    assert!(nodes.iter().any(|node| matches!(
        node.kind(),
        StraightSkeletonNodeKind2::SupportEvent { collapsed_supports }
            if collapsed_supports.len() == 3
    )));
    let overlap_node = nodes
        .iter()
        .position(|node| {
            node.time() == &(r(3) / r(2)).unwrap()
                && node.kind()
                    == &StraightSkeletonNodeKind2::EdgeEvent {
                        collapsed_source_edges: vec![0],
                    }
        })
        .expect("coincident anti-parallel overlap must terminate exactly");
    assert!(arcs.iter().any(|arc| arc.end_node() == overlap_node
        && arc.kind() == &StraightSkeletonArcKind2::TerminalRidge));
    let evidence = source
        .straight_skeleton_with_policy(&CurveContext::STRICT)
        .unwrap();
    assert_eq!(
        evidence.stage(),
        StraightSkeletonStage2::Complete,
        "{evidence:?}"
    );
    assert!(evidence.skeleton().is_some());
    workspaces::splice(&source);
}

/// Inspect both orientations of a splice. Verify its zero radius at birth, subsequent expansion
/// and replacement of the old pair in the active cycle.
#[test]
fn splice_topology_inserts_an_exact_expanding_semicircle_support() {
    for orientation in [RealSign::Positive, RealSign::Negative] {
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
        let mut records = geometries
            .into_iter()
            .enumerate()
            .map(|(source_edge, geometry)| ShapePreservingSupportRecord2 {
                geometry,
                provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
            })
            .collect::<Vec<_>>();
        let mut active = ActiveShapePreservingCycle2 {
            supports: vec![0, 1, 2, 3],
            pair_start: BTreeMap::from([((3, 0), 0), ((0, 1), 1), ((1, 2), 2), ((2, 3), 3)]),
            pair_branch: BTreeMap::new(),
        };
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
        let event = StraightSkeletonSpliceEvent2 {
            source_vertex: 0,
            left_source_edge: 3,
            right_source_edge: 0,
            time: r(2),
            point: Point2::new(r(2), r(2)),
        };
        let (splice_node, generated) = materialize_splice_topology_transition(
            &mut nodes,
            &mut arcs,
            &mut records,
            &mut active,
            &event,
            orientation,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap();
        assert_eq!(splice_node, 4);
        assert_eq!(generated, 4);
        assert_eq!(active.supports, vec![4, 0, 1, 2, 3]);
        assert!(!active.pair_start.contains_key(&(3, 0)));
        assert_eq!(active.pair_start[&(3, 4)], 4);
        assert_eq!(active.pair_start[&(4, 0)], 4);
        assert_eq!(
            records[generated].provenance,
            StraightSkeletonSupportProvenance2::SpliceArc {
                splice_node: 4,
                left_source_edge: 3,
                right_source_edge: 0,
            }
        );
        let ShapePreservingSupport2::Circle {
            center,
            signed_radius,
        } = &records[generated].geometry
        else {
            panic!("splice support must be circular");
        };
        assert_eq!(center, event.point());
        let orientation_scalar = if orientation == RealSign::Positive {
            r(1)
        } else {
            r(-1)
        };
        assert_eq!(signed_radius - &orientation_scalar * event.time(), r(0));
        let later_radius = signed_radius - &orientation_scalar * r(3);
        assert_eq!(later_radius, -orientation_scalar);
        assert_eq!(
            nodes[splice_node].kind(),
            &StraightSkeletonNodeKind2::SpliceEvent {
                source_vertex: 0,
                left_source_edge: 3,
                right_source_edge: 0,
            }
        );
        assert_eq!(arcs.len(), 1);
        assert_eq!(
            arcs[0].kind(),
            &StraightSkeletonArcKind2::VertexBisector {
                left_source_edge: 3,
                right_source_edge: 0,
            }
        );

        let left_end = nodes.len();
        nodes.push(StraightSkeletonNode2 {
            point: Point2::new(r(3), r(2)),
            time: r(3),
            kind: StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![3],
            },
        });
        add_recorded_shape_preserving_arc(
            &mut arcs,
            &nodes,
            splice_node,
            left_end,
            (3, generated),
            &records,
            orientation,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap();
        let right_end = nodes.len();
        nodes.push(StraightSkeletonNode2 {
            point: Point2::new(r(2), r(3)),
            time: r(3),
            kind: StraightSkeletonNodeKind2::EdgeEvent {
                collapsed_source_edges: vec![0],
            },
        });
        add_recorded_shape_preserving_arc(
            &mut arcs,
            &nodes,
            splice_node,
            right_end,
            (generated, 0),
            &records,
            orientation,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap();
        assert_eq!(arcs.len(), 3);
        assert!(arcs[1..].iter().all(|arc| matches!(
            arc.kind(),
            StraightSkeletonArcKind2::GeneratedVertexBisector(_)
        )));
    }
}

/// Use a previously generated support as input to the time-seven splice and check its retained
/// incidence in the new graph.
#[test]
fn generated_support_can_schedule_and_materialize_a_later_splice() {
    let prior_provenance = StraightSkeletonSupportProvenance2::SpliceArc {
        splice_node: 0,
        left_source_edge: 0,
        right_source_edge: 1,
    };
    let mut records = vec![
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(0), r(0)),
                signed_radius: r(1),
            },
            provenance: prior_provenance.clone(),
        },
        ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::new(r(5), r(0)),
                signed_radius: r(8),
            },
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 2 },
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
            point: Point2::new((r(9) / r(5)).unwrap(), (r(12) / r(5)).unwrap()),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
        StraightSkeletonNode2 {
            point: Point2::new((r(9) / r(5)).unwrap(), -(r(12) / r(5)).unwrap()),
            time: r(4),
            kind: StraightSkeletonNodeKind2::SupportEvent {
                collapsed_supports: Vec::new(),
            },
        },
    ];
    let mut active = ActiveShapePreservingCycle2 {
        supports: vec![0, 1],
        pair_start: BTreeMap::from([((0, 1), 1), ((1, 0), 2)]),
        pair_branch: BTreeMap::new(),
    };
    // The upper branch of (0,1) here is reflex. Reversing both branch
    // selections on the same carriers gives a crescent whose two arcs vanish.
    for vanishing in [false, true] {
        let mut cycle = active.clone();
        if vanishing {
            cycle.pair_start = BTreeMap::from([((0, 1), 2), ((1, 0), 1)]);
        }
        let mut result_nodes = nodes.clone();
        let mut result_arcs = Vec::new();
        let result = complete_shape_preserving_edge_cycles(
            &mut result_nodes,
            &mut result_arcs,
            &mut records.clone(),
            &mut vec![cycle],
            &r(4),
            RealSign::Positive,
            &CurveContext::STRICT,
        )
        .unwrap();
        if vanishing {
            let completion = result.unwrap();
            assert_eq!(completion.maximum_time, r(7));
            assert_eq!(result_arcs.len(), 2);
            let terminal = result_nodes.last().unwrap();
            assert_eq!(terminal.point(), &Point2::new(r(6), r(0)));
            assert_eq!(
                terminal.kind(),
                &StraightSkeletonNodeKind2::SupportEvent {
                    collapsed_supports: vec![
                        records[1].provenance.clone(),
                        prior_provenance.clone()
                    ],
                }
            );
        } else {
            assert_eq!(
                result.unwrap_err(),
                StraightSkeletonBlocker2::GeneratedTerminalPairRequired {
                    supports: Box::new([prior_provenance.clone(), records[1].provenance.clone()])
                }
            );
        }
    }
    let event = next_shape_preserving_cycle_splice_before_or_at(
        &active,
        &records,
        &nodes,
        &r(4),
        &r(8),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap()
    .into_iter()
    .next()
    .expect("the generated/source reflex branch must reach its exact tangency");
    assert_eq!(event.time, r(7));
    assert!(event.left_support == 0 || event.right_support == 0);

    let left = records[event.left_support].provenance.clone();
    let right = records[event.right_support].provenance.clone();
    let mut arcs = Vec::new();
    let (event_node, generated) = materialize_recorded_splice_topology_transition(
        &mut nodes,
        &mut arcs,
        &mut records,
        &mut active,
        &event,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(
        nodes[event_node].kind(),
        &StraightSkeletonNodeKind2::SupportSpliceEvent {
            left: left.clone(),
            right: right.clone(),
        }
    );
    assert_eq!(
        records[generated].provenance,
        StraightSkeletonSupportProvenance2::SupportSpliceArc {
            splice_node: event_node,
            left: Box::new(left),
            right: Box::new(right),
        }
    );
    assert!(active.supports.contains(&generated));
    assert_eq!(arcs.len(), 1);
    assert!(matches!(
        arcs[0].kind(),
        StraightSkeletonArcKind2::GeneratedVertexBisector(_)
    ));
    // At t = 4 the two live radii have lengths 3 and 4. Their sum stays
    // seven until t = 7, even though both time-zero intercepts are positive.
    let StraightSkeletonArcGeometry2::ConicBranch(branch) = arcs[0].geometry() else {
        panic!("the two foci define a nondegenerate ellipse");
    };
    assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Elliptic);
    let contact = Point2::new(r(6), r(0));
    assert_eq!(nodes[event_node].point(), &contact);
    assert_eq!(branch.equation().evaluate(&contact), r(0));
    assert_eq!(branch.affine_time().unwrap().evaluate(&contact), r(7));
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
        pair_start: BTreeMap::from([
            ((4, 0), 5),
            ((0, 1), 1),
            ((1, 2), 2),
            ((2, 3), 3),
            ((3, 4), 4),
        ]),
        pair_branch: BTreeMap::new(),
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
        pair_start: BTreeMap::from([((2, 0), 4), ((0, 1), 2), ((1, 2), 3)]),
        pair_branch: BTreeMap::new(),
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

/// Carry generated support identity into global contact and split topology when the scheduler
/// divides a live cycle.
#[test]
fn generated_support_global_topology_retains_exact_provenance() {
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
    let mut records = geometries
        .into_iter()
        .enumerate()
        .map(|(source_edge, geometry)| ShapePreservingSupportRecord2 {
            geometry,
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
        })
        .collect::<Vec<_>>();
    let mut active = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2, 3],
        pair_start: BTreeMap::from([((3, 0), 0), ((0, 1), 1), ((1, 2), 2), ((2, 3), 3)]),
        pair_branch: BTreeMap::new(),
    };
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
    let splice = StraightSkeletonSpliceEvent2 {
        source_vertex: 0,
        left_source_edge: 3,
        right_source_edge: 0,
        time: r(2),
        point: Point2::new(r(2), r(2)),
    };
    let (splice_node, generated) = materialize_splice_topology_transition(
        &mut nodes,
        &mut arcs,
        &mut records,
        &mut active,
        &splice,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    let generated_provenance = StraightSkeletonSupportProvenance2::SpliceArc {
        splice_node,
        left_source_edge: 3,
        right_source_edge: 0,
    };

    let mut split_nodes = nodes.clone();
    let mut split_arcs = arcs.clone();
    let split = RecordedSplitEvent2 {
        left_support: 0,
        right_support: 1,
        hit_support: generated,
        time: r(3),
        point: Point2::new(r(1), r(1)),
    };
    let (split_node, split_cycles) = materialize_recorded_shape_preserving_split_transition(
        &mut split_nodes,
        &mut split_arcs,
        &records,
        &active,
        &split,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(
        split_nodes[split_node].kind(),
        &StraightSkeletonNodeKind2::SupportSplitEvent {
            left: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 0 },
            right: StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 1 },
            hit: generated_provenance.clone(),
        }
    );
    assert!(
        split_cycles
            .iter()
            .all(|cycle| cycle.supports.contains(&generated))
    );
}

/// Follow a splice-generated support through the subsequent collapse at (2, 4), time four, and
/// check the new pair's starting node.
#[test]
fn generated_splice_support_survives_and_materializes_a_later_edge_collapse() {
    let geometries = [
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(1),
            constant: r(0),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(-1),
            normal_y: r(0),
            constant: r(-6),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(-1),
            constant: r(-10),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(1),
            normal_y: r(0),
            constant: r(0),
        },
    ];
    let mut records = geometries
        .into_iter()
        .enumerate()
        .map(|(source_edge, geometry)| ShapePreservingSupportRecord2 {
            geometry,
            provenance: StraightSkeletonSupportProvenance2::SourceEdge { source_edge },
        })
        .collect::<Vec<_>>();
    let source_points = [
        Point2::new(r(0), r(0)),
        Point2::new(r(6), r(0)),
        Point2::new(r(6), r(10)),
        Point2::new(r(0), r(10)),
    ];
    let mut nodes = source_points
        .into_iter()
        .enumerate()
        .map(|(source_vertex, point)| StraightSkeletonNode2 {
            point,
            time: Real::zero(),
            kind: StraightSkeletonNodeKind2::SourceVertex { source_vertex },
        })
        .collect::<Vec<_>>();
    let mut arcs = Vec::new();
    let mut active = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2, 3],
        pair_start: BTreeMap::from([((3, 0), 0), ((0, 1), 1), ((1, 2), 2), ((2, 3), 3)]),
        pair_branch: BTreeMap::new(),
    };
    let splice = StraightSkeletonSpliceEvent2 {
        source_vertex: 0,
        left_source_edge: 3,
        right_source_edge: 0,
        time: r(2),
        point: Point2::new(r(2), r(2)),
    };
    let (splice_node, generated) = materialize_splice_topology_transition(
        &mut nodes,
        &mut arcs,
        &mut records,
        &mut active,
        &splice,
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    let bottom_position = active
        .supports
        .iter()
        .position(|support| *support == 0)
        .unwrap();
    let candidate = shape_preserving_edge_event_candidate(
        &active,
        &records,
        &nodes,
        bottom_position,
        splice.time(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap()
    .unwrap();
    assert_eq!(candidate.time, r(4));
    assert_eq!(candidate.point, Point2::new(r(2), r(4)));

    let advance = apply_shape_preserving_edge_collapses(
        &mut nodes,
        &mut arcs,
        &records,
        &mut active,
        &[candidate],
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap()
    .unwrap();
    assert_eq!(advance.time, r(4));
    assert_eq!(advance.collapsed_supports, vec![0]);
    assert_eq!(advance.event_nodes.len(), 1);
    let event_node = advance.event_nodes[0];
    assert_eq!(
        nodes[event_node].kind(),
        &StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![0],
        }
    );
    assert_eq!(active.supports, vec![generated, 1, 2, 3]);
    assert_eq!(active.pair_start[&(generated, 1)], event_node);
    assert_eq!(arcs.len(), 3);
    assert!(arcs.iter().any(|arc| {
        arc.start_node() == splice_node
            && arc.end_node() == event_node
            && matches!(
                arc.kind(),
                StraightSkeletonArcKind2::GeneratedVertexBisector(_)
            )
    }));
    assert!(matches!(
        arcs.iter()
            .find(|arc| arc.start_node() == splice_node && arc.end_node() == event_node)
            .unwrap()
            .geometry(),
        StraightSkeletonArcGeometry2::LineSegment
    ));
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
    let mut active = ActiveShapePreservingCycle2 {
        supports: vec![0, 1, 2, 3],
        pair_start: BTreeMap::from([((3, 0), 0), ((0, 1), 1), ((1, 2), 2), ((2, 3), 3)]),
        pair_branch: BTreeMap::new(),
    };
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
    assert!(active.pair_start.is_empty());
    assert_eq!(
        nodes[advance.event_nodes[0]].point(),
        &Point2::new(r(1), r(1))
    );
    assert_eq!(arcs.len(), 4);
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

/// Check the three-support solver against exact contact times and points for mixed triples and
/// triples of circles.
#[test]
fn exact_three_support_solver_handles_two_and_three_circle_events() {
    let policy = CurveContext::STRICT;
    let first_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(-2), r(0)),
        signed_radius: r(3),
    };
    let second_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(-3)),
        signed_radius: r(4),
    };
    let line = ShapePreservingSupport2::Line {
        normal_x: r(1),
        normal_y: r(0),
        constant: r(-1),
    };
    let third_circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(2), r(0)),
        signed_radius: r(3),
    };
    for supports in [
        vec![first_circle.clone(), second_circle.clone(), line],
        vec![first_circle, second_circle, third_circle],
    ] {
        let Ok(events) =
            three_support_events(&supports, RealSign::Positive, &Real::zero(), &policy).unwrap()
        else {
            panic!("support triple must have one certified future event");
        };
        assert!(!events.is_empty());
        assert_eq!(events[0], (r(1), Point2::new(r(0), r(0))));
    }
    let parallel_lines = vec![
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(-1),
            constant: r(0),
        },
        ShapePreservingSupport2::Circle {
            center: Point2::new(r(0), r(0)),
            signed_radius: r(4),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(1),
            constant: r(-3),
        },
    ];
    let events = three_support_events(&parallel_lines, RealSign::Positive, &Real::zero(), &policy)
        .unwrap()
        .unwrap();
    let time = (r(3) / r(2)).unwrap();
    assert_eq!(
        events,
        vec![
            (time.clone(), Point2::new(r(2), -(r(3) / r(2)).unwrap()),),
            (time, Point2::new(r(-2), -(r(3) / r(2)).unwrap())),
        ]
    );
}

/// Check exact terminal contacts for line–circle and circle–circle pairs, including the
/// time-one contact at the origin.
#[test]
fn exact_curved_pair_solver_handles_line_and_circle_tangencies() {
    let policy = CurveContext::STRICT;
    let line = ShapePreservingSupport2::Line {
        normal_x: r(0),
        normal_y: r(-1),
        constant: r(0),
    };
    let circle = ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(1),
    };
    let Ok(Some((time, point))) = shape_preserving_pair_terminal_event(
        0,
        1,
        &line,
        &circle,
        RealSign::Positive,
        &Real::zero(),
        &policy,
    )
    .unwrap() else {
        panic!("line/circle pair must reach exact tangency");
    };
    let half = (r(1) / r(2)).unwrap();
    assert_eq!(time, half);
    assert_eq!(point, Point2::new(r(0), -half));

    for orientation in [RealSign::Positive, RealSign::Negative] {
        let signed_radius = if orientation == RealSign::Positive {
            r(2)
        } else {
            r(-2)
        };
        let first = ShapePreservingSupport2::Circle {
            center: Point2::new(r(-1), r(0)),
            signed_radius: signed_radius.clone(),
        };
        let second = ShapePreservingSupport2::Circle {
            center: Point2::new(r(1), r(0)),
            signed_radius,
        };
        let Ok(Some((time, point))) = shape_preserving_pair_terminal_event(
            0,
            1,
            &first,
            &second,
            orientation,
            &Real::zero(),
            &policy,
        )
        .unwrap() else {
            panic!("circle pair must reach exact external tangency");
        };
        assert_eq!(time, r(1));
        assert_eq!(point, Point2::new(r(0), r(0)));
        let tangencies = support_pair_future_tangencies(
            &source_support(0, first),
            &source_support(1, second),
            orientation,
            &Real::zero(),
            &policy,
        )
        .unwrap()
        .unwrap();
        assert_eq!(tangencies, vec![(r(1), Point2::new(r(0), r(0)))]);
    }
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
    .unwrap();
    assert!(matches!(
        graph.nodes[index].kind(),
        StraightSkeletonNodeKind2::EventCluster { .. }
    ));
    assert_eq!(skeleton_split_event_count(&graph), 1);
    assert_eq!(graph.line_split_contacts().unwrap(), [expected]);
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
    .unwrap();
    let kind = &mut nodes[0].kind;
    assert!(node_kind_contains_source_collapse(kind, 4));
    merge_straight_skeleton_node_kind(
        kind,
        StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![4, 7],
        },
    )
    .unwrap();
    let before = kind.clone();
    assert!(!replace_source_collapse_with_bubble(kind, 1));
    assert_eq!(*kind, before);
    assert!(replace_source_collapse_with_bubble(kind, 4));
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
    assert!(!replace_source_collapse_with_bubble(kind, 4));
}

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
    assert_eq!(cycles[0].pair_start[&(0, 4)], event_node);
    assert_eq!(cycles[1].pair_start[&(3, 0)], event_node);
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
    let _scheduled = complete_shape_preserving_edge_cycles(
        &mut scheduled_nodes,
        &mut scheduled_arcs,
        &mut scheduled_records,
        &mut scheduled_cycles,
        &Real::zero(),
        RealSign::Positive,
        &CurveContext::STRICT,
    )
    .unwrap();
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
    assert_eq!(cycles[0].pair_start[&(3, 0)], event_node);
    assert_eq!(cycles[1].pair_start[&(0, 3)], event_node);
    let forward_branch = cycles[0].pair_branch[&(3, 0)];
    let reverse_branch = cycles[1].pair_branch[&(0, 3)];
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

/// A stationary coordinate whose separation is undecided cannot rule out a
/// collision. The same holds when the relative velocity is undecided.
#[test]
fn unresolved_collision_coordinate_cannot_exclude_contact() {
    let hidden = crate::test_support::terminally_unresolved_zero();
    for (origin, velocity) in [(hidden.clone(), Real::zero()), (Real::one(), hidden)] {
        assert!(matches!(
            solve_collision_coordinate(&origin, &velocity, &CurveContext::STRICT).unwrap(),
            CollisionCoordinate::Uncertain
        ));
    }
}

/// Concentric circles and circles whose center separation cannot be signed
/// need different scheduling diagnostics even if the exact centers coincide.
#[test]
fn circle_tangencies_preserve_undecided_center_separation() {
    let circle = |x| ShapePreservingSupport2::Circle {
        center: Point2::new(x, Real::zero()),
        signed_radius: Real::from(2),
    };
    for (x, expected) in [
        (
            Real::zero(),
            StraightSkeletonBlocker2::DegenerateSimultaneousEvents,
        ),
        (
            crate::test_support::terminally_unresolved_zero(),
            StraightSkeletonBlocker2::UncertainWavefrontRelation,
        ),
    ] {
        let first = circle(Real::zero());
        let second = circle(x);
        let terminal = shape_preserving_pair_terminal_event(
            0,
            1,
            &first,
            &second,
            RealSign::Positive,
            &Real::zero(),
            &CurveContext::STRICT,
        )
        .unwrap();
        assert_eq!(terminal.unwrap_err(), expected);
        let tangencies = support_pair_future_tangencies(
            &source_support(0, first),
            &source_support(1, second),
            RealSign::Positive,
            &Real::zero(),
            &CurveContext::STRICT,
        )
        .unwrap();
        assert_eq!(tangencies.unwrap_err(), expected);
    }
}

/// Reversing traversal changes both signed radii and their rates. Two
/// generated caps still meet at time four. The same zero-radius intercept
/// on an authored support requires a collapse, even in the second argument.
#[test]
fn circle_pair_at_apex_preserves_authored_and_nested_splice_provenance() {
    let source = StraightSkeletonSupportProvenance2::SourceEdge { source_edge: 17 };
    let splice = StraightSkeletonSupportProvenance2::SpliceArc {
        splice_node: 8,
        left_source_edge: 2,
        right_source_edge: 3,
    };
    let nested = StraightSkeletonSupportProvenance2::SupportSpliceArc {
        splice_node: 12,
        left: Box::new(source.clone()),
        right: Box::new(splice.clone()),
    };
    for (orientation, intercept) in [(RealSign::Positive, 1), (RealSign::Negative, -1)] {
        let cap = |x, provenance| ShapePreservingSupportRecord2 {
            geometry: ShapePreservingSupport2::Circle {
                center: Point2::from_values(x, 0),
                signed_radius: r(intercept),
            },
            provenance,
        };
        let left = cap(-3, splice.clone());
        for origin in [&source, &nested] {
            let right = cap(3, origin.clone());
            for (a, b) in [(&left, &right), (&right, &left)] {
                let result =
                    support_pair_future_tangencies(a, b, orientation, &r(1), &CurveContext::STRICT)
                        .unwrap();
                if origin == &source {
                    assert_eq!(
                        result.unwrap_err(),
                        StraightSkeletonBlocker2::CircularRadiusCollapseRequired {
                            source_edge: 17
                        }
                    );
                } else {
                    assert_eq!(result.unwrap(), [(r(4), Point2::from_values(0, 0))]);
                }
            }
        }
    }
}

/// Axis-aligned moving carriers have independently known contacts in every input order.
/// Times on the current wavefront are excluded even for a simultaneous pair of points.
#[test]
fn parallel_spatial_constraints_preserve_future_contacts_in_every_order() {
    let line = |x, y, c| ShapePreservingSupport2::Line {
        normal_x: r(x),
        normal_y: r(y),
        constant: r(c),
    };
    let circle = |x, radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(x), r(0)),
        signed_radius: r(radius),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (supports, orientation, time, points) in [
            (
                [line(1, 0, 0), line(-1, 0, -4), line(0, 1, 0)],
                RealSign::Positive,
                2,
                vec![(2, 2)],
            ),
            (
                [line(1, 0, 0), circle(1, 5), circle(4, 6)],
                RealSign::Positive,
                1,
                vec![(1, -4), (1, 4)],
            ),
            (
                [line(1, 0, 0), circle(3, 3), circle(-2, 4)],
                RealSign::Positive,
                1,
                vec![(1, 0)],
            ),
            (
                [circle(0, 5), circle(3, 5), circle(-3, 5)],
                RealSign::Positive,
                1,
                vec![],
            ),
            (
                [circle(0, -5), circle(3, -6), circle(-3, -6)],
                RealSign::Negative,
                1,
                vec![(0, -4), (0, 4)],
            ),
            (
                [circle(0, 5), circle(0, -3), circle(3, 6)],
                RealSign::Positive,
                1,
                vec![(0, -4), (0, 4)],
            ),
            (
                [line(0, 1, 0), line(0, 1, 1), line(0, -1, -4)],
                RealSign::Positive,
                2,
                vec![],
            ),
            (
                [circle(0, 5), circle(0, 3), circle(0, 7)],
                RealSign::Positive,
                4,
                vec![],
            ),
        ] {
            for order in [
                [0, 1, 2],
                [0, 2, 1],
                [1, 0, 2],
                [1, 2, 0],
                [2, 0, 1],
                [2, 1, 0],
            ] {
                let triple = order.map(|i| supports[i].clone());
                for current in [0, time, time + 1] {
                    let events = three_support_events(&triple, orientation, &r(current), &policy)
                        .unwrap()
                        .unwrap_or_else(|e| panic!("{triple:?} at {current}: {e:?}"));
                    assert_eq!(events.len(), if current < time { points.len() } else { 0 });
                    if current < time {
                        for &(x, y) in &points {
                            assert!(events.contains(&(r(time), Point2::new(r(x), r(y)))));
                        }
                    }
                }
            }
        }
    }
}

/// At time two the opposed lines coincide along their whole length, and the
/// concentric circles share a full circumference. Only future contacts block.
#[test]
fn nonisolated_parallel_contacts_expire_at_the_current_wavefront() {
    let line = |nx, c| ShapePreservingSupport2::Line {
        normal_x: r(nx),
        normal_y: r(0),
        constant: r(c),
    };
    let circle = |radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius: r(radius),
    };
    for supports in [
        [line(1, 0), line(-1, -4), line(1, 0)],
        [circle(3), circle(1), circle(3)],
    ] {
        for current in [0, 2, 3] {
            let events = three_support_events(
                &supports,
                RealSign::Positive,
                &r(current),
                &CurveContext::STRICT,
            )
            .unwrap();
            if current < 2 {
                assert_eq!(
                    events.unwrap_err(),
                    StraightSkeletonBlocker2::DegenerateSimultaneousEvents
                );
            } else {
                assert!(events.unwrap().is_empty());
            }
        }
    }
}

/// The lines x = t and x = 4 - t can meet only at time two, as can concentric
/// carriers with squared radii (1 - t)² and (3 - t)². An undecidable third
/// carrier leaves future contact open before two. At or after two every
/// permutation must exclude a common future event.
#[test]
fn an_expired_pair_excludes_uncertain_parallel_triple_contacts() {
    let line = |nx, constant| ShapePreservingSupport2::Line {
        normal_x: r(nx),
        normal_y: r(0),
        constant,
    };
    let hidden = crate::test_support::terminally_unresolved_zero();
    let pivot = line(1, r(0));
    let opposite = line(-1, r(-4));
    let circle = |signed_radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(0), r(0)),
        signed_radius,
    };
    // From the indicated carrier both pair equations have unique times.
    // The other pivots leave one pair's coincidence undecided.
    for (supports, two_unique_times_from) in [
        (
            [pivot.clone(), opposite.clone(), line(1, hidden.clone())],
            1,
        ),
        ([pivot, opposite, line(-1, r(-4) + &hidden)], 0),
        ([circle(r(1)), circle(r(3)), circle(r(1) + hidden)], 1),
    ] {
        for order in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let triple = order.map(|i| supports[i].clone());
            for current in [0, 2, 3] {
                let events = three_support_events(
                    &triple,
                    RealSign::Positive,
                    &r(current),
                    &CurveContext::STRICT,
                )
                .unwrap();
                if current < 2 {
                    let expected = if order[0] == two_unique_times_from {
                        StraightSkeletonBlocker2::UncertainEventOrdering
                    } else {
                        StraightSkeletonBlocker2::UncertainWavefrontRelation
                    };
                    assert_eq!(events.unwrap_err(), expected, "{triple:?}");
                } else {
                    assert!(
                        events
                            .unwrap_or_else(|blocker| panic!(
                                "{triple:?} at {current}: {blocker:?}"
                            ))
                            .is_empty()
                    );
                }
            }
        }
    }
}

/// A fixed-time contact with unresolved separation from the current time
/// cannot be published or certified as a historical event.
#[test]
fn parallel_support_contact_preserves_uncertain_time_order() {
    let line = |x, y, c| ShapePreservingSupport2::Line {
        normal_x: r(x),
        normal_y: r(y),
        constant: r(c),
    };
    let supports = [line(1, 0, 0), line(-1, 0, -4), line(0, 1, 0)];
    let current_time = r(2) + crate::test_support::terminally_unresolved_zero();
    let result = three_support_events(
        &supports,
        RealSign::Positive,
        &current_time,
        &CurveContext::STRICT,
    )
    .unwrap();
    assert_eq!(
        result.unwrap_err(),
        StraightSkeletonBlocker2::UncertainEventOrdering
    );
}

/// Two representations of the same moving line give the same future tangency.
/// The shared circle has radius 4 - t, so its rightmost point meets x = t at t = 2.
#[test]
fn equivalent_moving_lines_keep_the_circle_tangency() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let constant = &sine * &sine + &cosine * &cosine - r(1);
    assert_ne!(constant, r(0));
    let line = |constant| ShapePreservingSupport2::Line {
        normal_x: r(1),
        normal_y: r(0),
        constant,
    };
    let supports = [
        line(r(0)),
        line(constant),
        ShapePreservingSupport2::Circle {
            center: Point2::new(r(0), r(0)),
            signed_radius: r(4),
        },
    ];
    let events = three_support_events(&supports, RealSign::Positive, &r(0), &CurveContext::STRICT)
        .unwrap()
        .unwrap();
    assert_eq!(events, [(r(2), Point2::new(r(2), r(0)))]);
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

/// Parallel lines and concentric circles can be disjoint or share a whole
/// support. Two zero-radius circles instead share just their center.
#[test]
fn fixed_time_pairs_distinguish_disjoint_coincident_and_collapsed_supports() {
    let line = |normal, constant| ShapePreservingSupport2::Line {
        normal_x: r(normal),
        normal_y: r(0),
        constant: r(constant),
    };
    let circle = |radius| ShapePreservingSupport2::Circle {
        center: Point2::new(r(2), r(3)),
        signed_radius: r(radius),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let at = |first, second, time| {
            support_pair_points_at_time(&first, &second, RealSign::Positive, &r(time), &policy)
                .unwrap()
        };
        assert!(at(line(1, 0), line(-1, -4), 1).unwrap().is_empty());
        for (first, second) in [
            (line(1, 0), line(-1, -4)),
            (line(1, 0), line(1, 0)),
            (circle(3), circle(1)),
        ] {
            assert_eq!(
                at(first, second, 2),
                Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)
            );
        }
        assert!(at(circle(3), circle(1), 1).unwrap().is_empty());
        assert_eq!(
            at(circle(2), circle(2), 2).unwrap(),
            vec![Point2::new(r(2), r(3))]
        );
    }
}

/// A circle with an undecided lifetime cannot be dropped from the event window.
#[test]
fn circle_lifetime_requires_a_decided_future_time() {
    let policy = &CurveContext::STRICT;
    let hidden = crate::test_support::terminally_unresolved_zero();
    assert_eq!(
        positive_collapse_time(&hidden, policy),
        Classification::Uncertain(crate::UncertaintyReason::RealSign)
    );
    for time in [r(-1), r(0)] {
        assert_eq!(
            positive_collapse_time(&time, policy),
            Classification::Decided(None)
        );
    }
    let time = r(2);
    assert_eq!(
        positive_collapse_time(&time, policy),
        Classification::Decided(Some(&time))
    );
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
            pair_start: BTreeMap::from([((0, 1), 0), ((1, 0), 1)]),
            pair_branch: BTreeMap::new(),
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
                cycle.pair_start.insert((i, i + 1), i);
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
                    assert_eq!(child.pair_start[&pair], node);
                    let point = tracked_support_pair_point_at_time(
                        &records[pair.0].geometry,
                        &records[pair.1].geometry,
                        &graph[node].point,
                        &graph[node].time,
                        &r(6),
                        RealSign::Positive,
                        child.pair_branch.get(&pair).copied(),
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
            active.pair_start.insert((left, right), splice_node);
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
