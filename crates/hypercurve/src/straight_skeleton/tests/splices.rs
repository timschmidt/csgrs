//! Splice transitions and the later use of generated supports in the graph.

use super::*;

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

/// Supply an artificial splice and split directly to the transition
/// routines. Check the lineage of the hit support in both children.
/// The fixture bypasses the geometric eligibility tests in the scheduler.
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
