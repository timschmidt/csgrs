//! Check contact witnesses after clipping and their effect on local
//! branch order, closed face walks and containment at shared vertices.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ArcDirection, ExplicitCircularArc, LineArcArrangementEventClass as Event,
    LineExplicitArcIntersectionClass as Contact, LinePathSegment,
    arrange_line_segments_with_explicit_arcs,
};

/// Construct exact Cartesian coordinates for the unit and 3–4–5 circle fixtures.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Select the counterclockwise radius-five sweep from the east pole to the supplied endpoint.
fn sweep(end: Point2) -> ExplicitCircularArc {
    ExplicitCircularArc::new(
        p(0, 0),
        5.into(),
        p(5, 0),
        end,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap()
}

/// At the east pole the horizontal line is transverse. Clipping its other root cannot make it tangent.
#[test]
fn segment_clipping_preserves_transverse_contact() {
    let arc = sweep(p(5, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (start, end) in [(p(0, 0), p(5, 0)), (p(5, 0), p(0, 0))] {
            let segment = LinePathSegment::new(start, end, policy).unwrap();
            for hit in [
                arc.intersect_segment(&segment, policy),
                arc.intersect_axis_aligned_segment(&segment, policy),
            ] {
                assert_eq!(hit.points, vec![p(5, 0)]);
                assert_eq!(hit.class, Contact::OneTransversePoint);
            }
            let mixed = arrange_line_segments_with_explicit_arcs(
                std::slice::from_ref(&segment),
                std::slice::from_ref(&arc),
                policy,
            )
            .unwrap();
            assert_eq!(mixed.events[0].points, vec![p(5, 0)]);
            assert_eq!(mixed.events[0].class, Event::OneTransversePoint);
        }
    }
}

/// Both ends of this diameter extend beyond the circle. Only the first quadrant survives the arc trim.
#[test]
fn arc_clipping_preserves_transverse_contact() {
    let quadrant = sweep(p(0, 5));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let diameter = LinePathSegment::new(p(-6, -8), p(6, 8), policy).unwrap();
        let hit = quadrant.intersect_segment(&diameter, policy);
        assert_eq!(hit.points, vec![p(3, 4)]);
        assert_eq!(hit.class, Contact::OneTransversePoint);
        let tangent = LinePathSegment::new(p(-1, 7), p(7, 1), policy).unwrap();
        let tangent_hit = quadrant.intersect_segment(&tangent, policy);
        assert_eq!(tangent_hit.class, Contact::Tangent);
        assert_eq!(tangent_hit.points, hit.points);
    }
}

/// A collapsed segment contributes its unique point when on the sweep and has no tangent direction.
#[test]
fn point_segments_have_consistent_membership_on_both_intersection_paths() {
    let quadrant = sweep(p(0, 5));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (point, on_arc) in [
            (p(3, 4), true),
            (p(0, 5), true),
            (p(0, -5), false),
            (p(0, 0), false),
        ] {
            let segment = LinePathSegment::new(point.clone(), point.clone(), policy).unwrap();
            let hit = quadrant.intersect_segment(&segment, policy);
            let axis_hit = quadrant.intersect_axis_aligned_segment(&segment, policy);
            assert_eq!(hit, axis_hit);
            if on_arc {
                assert_eq!(hit.points, vec![point]);
                assert_eq!(hit.class, Contact::PointOnArc);
            } else {
                assert_eq!(hit.class, Contact::Disjoint);
                assert!(hit.points.is_empty());
            }
            assert_eq!(
                arrange_line_segments_with_explicit_arcs(
                    &[segment],
                    std::slice::from_ref(&quadrant),
                    policy
                )
                .unwrap_err(),
                hyperpath::LineArrangementError::DegenerateSegment { segment: 0 }
            );
        }
    }
}

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Reversing the second copy preserves its own traversal. Both schedulers
/// orient the common interval along the first input and retain both sources.
#[test]
fn reversed_identical_lines_retain_both_traversals() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let lines = [
            LinePathSegment::new(p(3, 4), p(0, 0), policy).unwrap(),
            LinePathSegment::new(p(0, 0), p(3, 4), policy).unwrap(),
        ];
        let report = hyperpath::arrange_line_segments(&lines, policy).unwrap();
        let mixed = arrange_line_segments_with_explicit_arcs(&lines, &[], policy).unwrap();
        assert_eq!(report.events.len(), 1);
        let event = &report.events[0];
        assert_eq!((event.first, event.second), (0, 1));
        assert_eq!(event.class, hyperlimit::SegmentIntersection::Identical);
        assert_eq!(event.point, None);
        assert_eq!(event.overlap.as_ref(), Some(&lines[0]));
        assert_eq!(report.cell_graph.edges.len(), 1);
        assert_eq!(report.cell_graph.edges[0].fragments, [0, 1]);
        assert_eq!(report.fragments.len(), 2);
        for (fragment, line) in report.fragments.iter().zip(&lines) {
            assert_eq!(&fragment.segment, line);
        }
        assert_eq!(mixed.line_pair_events, report.events);
        assert_eq!(mixed.line_fragments, report.fragments);
    }
}

/// Both schedulers must return the refinement request before merging
/// horizontal segments separated by exactly 2^-2048 into a single edge.
#[test]
fn qualified_coordinate_equality_cannot_merge_distinct_line_fragments() {
    let h = hidden_positive();
    let upper = LinePathSegment::new(
        Point2::new(0.into(), h.clone()),
        Point2::new(2.into(), h),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let lower = LinePathSegment::new(p(0, 0), p(2, 0), PredicatePolicy::STRICT).unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let lines = [lower.clone(), upper.clone()];
        let refinement = hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        };
        let expected = hyperpath::LineArrangementError::UndecidableLinePair {
            first: 0,
            second: 1,
            refinement,
        };
        let actual = hyperpath::arrange_line_segments(&lines, policy).unwrap_err();
        assert_eq!(actual, expected);
        assert_eq!(
            std::error::Error::source(&actual)
                .unwrap()
                .downcast_ref::<hyperlimit::PredicateRefinement>(),
            Some(&refinement)
        );
        assert_eq!(
            arrange_line_segments_with_explicit_arcs(&lines, &[], policy).unwrap_err(),
            expected
        );
    }
}

/// The two diameters meet at the center as well as crossing the boundary. Each of four interior faces spans one quadrant.
#[test]
fn mixed_circle_and_diameters_split_all_three_sources() {
    use hyperpath::CurveArrangementCellFaceClass;
    use hyperreal::Real;
    let circle = sweep(p(5, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let lines = [
            LinePathSegment::new(p(-6, 0), p(6, 0), policy).unwrap(),
            LinePathSegment::new(p(0, -6), p(0, 6), policy).unwrap(),
        ];
        let report =
            arrange_line_segments_with_explicit_arcs(&lines, std::slice::from_ref(&circle), policy)
                .unwrap();
        for cuts in &report.line_breakpoints {
            assert!(cuts.iter().any(|cut| cut.point == p(0, 0)));
            assert_eq!(cuts.len(), 5);
        }
        assert_eq!(report.events.len(), 2);
        assert_eq!(report.line_pair_events.len(), 1);
        assert_eq!(report.line_pair_events[0].point, Some(p(0, 0)));
        assert!(report.arc_pair_events.is_empty());
        assert_eq!(report.line_fragments.len(), 8);
        assert_eq!(report.arc_fragments.len(), 4);
        let downstream = hyperpath::arrange_line_segments_with_mixed_curves(
            &lines,
            std::slice::from_ref(&circle),
            &[],
            &[],
            &[],
            policy,
        )
        .unwrap();
        assert_eq!(downstream.line_pair_events, report.line_pair_events);
        assert_eq!(downstream.arc_pair_events, report.arc_pair_events);
        assert_eq!(downstream.arc_events, report.events);
        assert_eq!(downstream.line_fragments.len(), 8);
        assert_eq!(downstream.cell_graph, report.cell_graph);
        let graph = &report.cell_graph;
        let center = graph.vertices.iter().find(|v| v.point == p(0, 0)).unwrap();
        assert_eq!(center.outgoing_half_edges.len(), 4);
        let bounded: Vec<_> = graph
            .faces
            .iter()
            .filter(|f| f.class == CurveArrangementCellFaceClass::Bounded)
            .collect();
        assert_eq!(bounded.len(), 4);
        for face in bounded {
            assert_eq!(face.half_edges.len(), 3);
            assert_eq!(
                face.signed_area_twice,
                (Real::from(25) * Real::pi() / Real::from(2)).unwrap()
            );
        }
    }
}

/// Two radius-five circles six units apart have two common points, including with no line operands.
#[test]
fn mixed_arrangement_replays_arc_arc_points_on_both_sources() {
    let policy = PredicatePolicy::STRICT;
    let circles = [
        sweep(p(5, 0)),
        ExplicitCircularArc::new(
            p(6, 0),
            5.into(),
            p(11, 0),
            p(11, 0),
            ArcDirection::Ccw,
            policy,
        )
        .unwrap(),
    ];
    let report = arrange_line_segments_with_explicit_arcs(&[], &circles, policy).unwrap();
    for cuts in &report.arc_breakpoints {
        assert_eq!(cuts.len(), 3);
        for y in [-4, 4] {
            assert!(cuts.iter().any(|cut| cut.point == p(3, y)));
        }
    }
    assert_eq!(report.arc_pair_events.len(), 1);
    assert_eq!(
        report.arc_pair_events[0].class,
        hyperpath::ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert!(report.line_pair_events.is_empty());
    assert_eq!(report.arc_fragments.len(), 6);
    assert!(report.events.is_empty());
}

/// A segment just outside a full circle may be impossible to distinguish from a tangent.
/// A completed graph must establish whether to split the circle before publishing any face.
#[test]
fn unresolved_contact_prevents_face_publication() {
    use hyperreal::Real;
    let circle = sweep(p(5, 0));
    let y = Real::from(5) + hidden_positive();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let line = LinePathSegment::new(
            Point2::new((-8).into(), y.clone()),
            Point2::new(8.into(), y.clone()),
            policy,
        )
        .unwrap();
        assert_eq!(
            circle.intersect_segment(&line, policy).class,
            Contact::Unknown
        );
        assert_eq!(
            arrange_line_segments_with_explicit_arcs(
                &[line],
                std::slice::from_ref(&circle),
                policy
            )
            .unwrap_err(),
            hyperpath::LineArrangementError::UndecidableLineArc { line: 0, arc: 0 }
        );
    }
}

/// A nearly tangent second circle keeps its source indices in the arc-only and mixed entry points.
#[test]
fn unresolved_circle_pair_has_the_same_source_indices_with_or_without_lines() {
    use hyperreal::Real;
    let center = Real::from(10) + hidden_positive();
    let pole = Point2::new(center.clone(), 5.into());
    let circles = [
        sweep(p(5, 0)),
        ExplicitCircularArc::new(
            Point2::new(center, 0.into()),
            5.into(),
            pole.clone(),
            pole,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap(),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            hyperpath::arrange_explicit_arcs(&circles, policy).unwrap_err(),
            hyperpath::ExplicitArcArrangementError::UndecidableArcPair {
                first: 0,
                second: 1
            }
        );
        assert_eq!(
            arrange_line_segments_with_explicit_arcs(&[], &circles, policy).unwrap_err(),
            hyperpath::LineArrangementError::UndecidableArcPair {
                first: 0,
                second: 1
            }
        );
    }
}

/// Place a side-two square so its first counterclockwise edge has midpoint
/// ordinate y. The interior representative then probes a vertex of another loop.
fn probe_square(x: i32, y: i32, policy: PredicatePolicy) -> Vec<LinePathSegment> {
    [
        p(x + 1, y - 1),
        p(x + 1, y + 1),
        p(x - 1, y + 1),
        p(x - 1, y - 1),
        p(x + 1, y - 1),
    ]
    .windows(2)
    .map(|ab| LinePathSegment::new(ab[0].clone(), ab[1].clone(), policy).unwrap())
    .collect()
}

/// Verify the exact witness before checking containment so that a change in
/// witness selection cannot silently remove coverage of the shared ordinate.
fn check_probe(graph: &hyperpath::CurveArrangementCellGraph, y: i32, inside: bool) {
    use hyperpath::CurveArrangementLoopRoleClass as Role;
    let role = graph
        .loop_roles
        .iter()
        .find(|r| graph.faces[r.face].signed_area_twice == hyperreal::Real::from(8))
        .unwrap();
    assert_eq!(
        role.representative.as_ref().unwrap().y,
        hyperreal::Real::from(y)
    );
    assert_eq!(role.blocker, None);
    assert_eq!(role.class, if inside { Role::Hole } else { Role::Material });
    assert_eq!(role.containment_depth, Some(usize::from(inside)));
    assert_eq!(role.containers.len(), usize::from(inside));
}

/// A ray through the ends of the upper semicircle leaves the enclosing
/// loop once from the origin and twice from the disjoint square on its left.
#[test]
fn line_arc_vertex_counts_each_crossing_once() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for x in [0, -11] {
            let mut lines = probe_square(x, 0, policy);
            lines.push(LinePathSegment::new(p(-5, 0), p(0, -5), policy).unwrap());
            lines.push(LinePathSegment::new(p(0, -5), p(5, 0), policy).unwrap());
            for (d, turn) in [(1, ArcDirection::Ccw), (-1, ArcDirection::Cw)] {
                let arc = ExplicitCircularArc::new(
                    p(0, 0),
                    5.into(),
                    p(d * 5, 0),
                    p(-d * 5, 0),
                    turn,
                    policy,
                )
                .unwrap();
                let report =
                    arrange_line_segments_with_explicit_arcs(&lines, &[arc], policy).unwrap();
                check_probe(&report.cell_graph, 0, x == 0);
            }
        }
    }
}

/// The upper and lower poles of a vertical diameter are both extrema.
/// The incident line and semicircle must give even parity at each pole.
#[test]
fn horizontal_arc_endpoint_and_diameter_do_not_enclose_a_disjoint_square() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for y in [5, -5] {
            let mut lines = probe_square(-11, y, policy);
            lines.push(LinePathSegment::new(p(0, 5), p(0, -5), policy).unwrap());
            let arc = ExplicitCircularArc::new(
                p(0, 0),
                5.into(),
                p(0, -5),
                p(0, 5),
                ArcDirection::Ccw,
                policy,
            )
            .unwrap();
            let report = arrange_line_segments_with_explicit_arcs(&lines, &[arc], policy).unwrap();
            check_probe(&report.cell_graph, y, false);
        }
    }
}

/// Replace the semicircle by polynomial and rational arches. All meet
/// the same rising line above the same nested square, including the
/// asymmetric cubic whose ordinate requires represented-root replay.
#[test]
fn line_bezier_vertex_uses_the_same_side_as_a_line_arc_vertex() {
    use hyperpath::{
        CubicBezier, QuadraticBezier, RationalQuadraticBezier,
        arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_quadratic_beziers,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut lines = probe_square(0, 0, policy);
        lines.push(LinePathSegment::new(p(-5, 0), p(0, -5), policy).unwrap());
        lines.push(LinePathSegment::new(p(0, -5), p(5, 0), policy).unwrap());
        for d in [1, -1] {
            let a = p(d * 5, 0);
            let b = p(-d * 5, 0);
            let q = QuadraticBezier::new(a.clone(), p(0, 10), b.clone());
            check_probe(
                &arrange_line_segments_with_quadratic_beziers(&lines, &[q], policy)
                    .unwrap()
                    .cell_graph,
                0,
                true,
            );
            let w = RationalQuadraticBezier::new(a.clone(), p(0, 10), b.clone(), 2.into(), policy)
                .unwrap();
            check_probe(
                &arrange_line_segments_with_rational_quadratic_beziers(&lines, &[w], policy)
                    .unwrap()
                    .cell_graph,
                0,
                true,
            );
            for h in [8, 7] {
                let c = CubicBezier::new(a.clone(), p(d * 3, 8), p(-d * 3, h), b.clone());
                check_probe(
                    &arrange_line_segments_with_cubic_beziers(&lines, &[c], policy)
                        .unwrap()
                        .cell_graph,
                    0,
                    true,
                );
            }
        }
    }
}

/// Two externally tangent circles have two bounded disks and a single
/// exterior walk, independent of seam, traversal and insertion order.
#[test]
fn tangent_circles_keep_both_disks() {
    use hyperpath::{CurveArrangementCellFaceClass as Face, CurveArrangementLoopRoleClass as Role};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for seam in [0, 10] {
            for left in [ArcDirection::Ccw, ArcDirection::Cw] {
                for right in [ArcDirection::Ccw, ArcDirection::Cw] {
                    let mut arcs = [(-1, left), (1, right)].map(|(d, turn)| {
                        ExplicitCircularArc::new(
                            p(5 * d, 0),
                            5.into(),
                            p(seam * d, 0),
                            p(seam * d, 0),
                            turn,
                            policy,
                        )
                        .unwrap()
                    });
                    for _ in 0..2 {
                        let graph = hyperpath::arrange_explicit_arcs(&arcs, policy)
                            .unwrap()
                            .cell_graph;
                        assert_eq!(graph.faces.len(), 3);
                        assert_eq!(
                            graph
                                .faces
                                .iter()
                                .filter(|f| f.class == Face::Bounded)
                                .count(),
                            2
                        );
                        assert_eq!(
                            graph
                                .loop_roles
                                .iter()
                                .filter(
                                    |r| r.class == Role::Material && r.containment_depth == Some(0)
                                )
                                .count(),
                            2
                        );
                        for face in &graph.faces {
                            let count = if seam == 0 { 1 } else { 2 };
                            let k = if face.class == Face::Bounded {
                                50
                            } else {
                                -100
                            };
                            assert_eq!(
                                face.signed_area_twice,
                                hyperreal::Real::from(k) * hyperreal::Real::pi()
                            );
                            assert_eq!(
                                face.half_edges.len(),
                                if face.class == Face::Bounded {
                                    count
                                } else {
                                    2 * count
                                }
                            );
                        }
                        arcs.reverse();
                    }
                }
            }
        }
    }
}

/// Internal tangency gives two different curvature magnitudes with
/// matching signs. The crescent accounts for the outer disk less the inner one.
#[test]
fn tangent_circles_order_same_side_departures_by_radius() {
    use hyperreal::Real;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for turn in [ArcDirection::Ccw, ArcDirection::Cw] {
            let mut arcs = [(0, 5), (3, 2)].map(|(x, r): (i32, i32)| {
                ExplicitCircularArc::new(p(x, 0), r.into(), p(5, 0), p(5, 0), turn, policy).unwrap()
            });
            for _ in 0..2 {
                let relation = arcs[0].classify_circle_relation(&arcs[1], policy);
                assert_eq!(
                    relation.class,
                    hyperpath::ExplicitCircleRelationClass::InternallyTangent
                );
                assert_eq!(relation.tangent_point, Some(p(5, 0)));
                let graph = hyperpath::arrange_explicit_arcs(&arcs, policy)
                    .unwrap()
                    .cell_graph;
                assert_eq!(graph.faces.len(), 3);
                for k in [-50, 42, 8] {
                    assert!(
                        graph
                            .faces
                            .iter()
                            .any(|face| face.signed_area_twice == Real::from(k) * Real::pi()),
                        "{k}"
                    );
                }
                arcs.reverse();
            }
        }
    }
}

/// Both halves of a tangent segment belong to the exterior, even when
/// the contact coincides with the seam of a clockwise disk.
#[test]
fn tangent_segment_stays_outside_the_disk() {
    use hyperpath::{CurveArrangementCellEdgeKind as Edge, CurveArrangementCellFaceClass as Face};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for y in [5, -5] {
            for d in [1, -1] {
                for turn in [ArcDirection::Ccw, ArcDirection::Cw] {
                    let line = LinePathSegment::new(p(-10 * d, y), p(10 * d, y), policy).unwrap();
                    let arc =
                        ExplicitCircularArc::new(p(0, 0), 5.into(), p(0, y), p(0, y), turn, policy)
                            .unwrap();
                    let graph = arrange_line_segments_with_explicit_arcs(&[line], &[arc], policy)
                        .unwrap()
                        .cell_graph;
                    assert_eq!(graph.faces.len(), 2);
                    for face in &graph.faces {
                        let lines = face
                            .half_edges
                            .iter()
                            .filter(|&&h| graph.edges[graph.half_edges[h].edge].kind == Edge::Line)
                            .count();
                        assert_eq!(lines, if face.class == Face::Bounded { 0 } else { 4 });
                    }
                }
            }
        }
    }
}

/// Equal squared distances alone cannot separate concentric equal circles
/// from internal contact. Here both centers coincide by the sine addition law.
#[test]
fn unresolved_common_support_cannot_prove_internal_tangency() {
    use hyperpath::{ExplicitArcTangentClass, ExplicitCircleRelationClass};
    use hyperreal::Real;
    let zero = hidden_positive() - Real::from(2).powi_i64(-2048).unwrap();
    let radius = Real::one() + zero;
    let x = Real::one() - radius.clone();
    let full = |x: Real, r: Real| {
        let top = Point2::new(x.clone(), r.clone());
        ExplicitCircularArc::new(
            Point2::new(x, Real::zero()),
            r,
            top.clone(),
            top,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap()
    };
    let a = full(Real::zero(), Real::one());
    let b = full(x, radius);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (a, b) in [(&a, &b), (&b, &a)] {
            let report = a.classify_circle_relation(b, policy);
            assert_eq!(report.class, ExplicitCircleRelationClass::Unknown);
            assert!(report.tangent_point.is_none());
            assert_eq!(
                a.classify_tangent_intersection(b, policy).class,
                ExplicitArcTangentClass::Unknown
            );
            let hit = a.intersect_arc(b, policy);
            assert_eq!(hit.class, hyperpath::ExplicitArcIntersectionClass::Unknown);
            assert_eq!(hit.circle_relation, ExplicitCircleRelationClass::Unknown);
            assert!(hit.points.is_empty());
            assert_eq!(
                a.arrange_with(b, policy).class,
                hyperpath::ExplicitArcArrangementClass::Unknown
            );
        }
    }
}

/// The radius-five rays have cross product 4√7 − 3√18 < 0 since
/// 112 < 162. The short clockwise sweep stays in the first quadrant.
/// Its complement contains the west pole. Both include both endpoints.
#[test]
fn algebraic_sweep_incidence_survives_missing_structural_sign() {
    use hyperpath::{ExplicitArcPointClassification as Location, ExplicitArcSweepClass};
    use hyperreal::Real;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let arcs = [ArcDirection::Cw, ArcDirection::Ccw].map(|direction| {
            ExplicitCircularArc::new(
                p(0, 0),
                5.into(),
                Point2::new(
                    Real::from(7).sqrt().unwrap(),
                    Real::from(18).sqrt().unwrap(),
                ),
                p(3, 4),
                direction,
                policy,
            )
            .unwrap()
        });
        for arc in &arcs {
            assert!(arc.facts().has_certified_endpoints());
            assert_eq!(arc.facts().sweep_class, ExplicitArcSweepClass::Unknown);
            assert_eq!(arc.classify_point(arc.start(), policy), Location::OnArc);
            assert_eq!(arc.classify_point(arc.end(), policy), Location::OnArc);
            assert_eq!(arc.classify_point(&p(0, 0), policy), Location::OffCircle);
            assert_eq!(
                arc.classify_point(&p(-5, 0), policy),
                if arc.direction() == ArcDirection::Cw {
                    Location::OnCircleOutsideSweep
                } else {
                    Location::OnArc
                }
            );
            assert!(arc.certified_sweep_length().is_some());
        }
        let report = hyperpath::arrange_explicit_arcs(&arcs, policy).unwrap();
        assert_eq!(report.fragments.len(), 2);
        assert_eq!(report.cell_graph.vertices.len(), 2);
        assert_eq!(report.cell_graph.edges.len(), 2);
        assert_eq!(report.cell_graph.faces.len(), 2);
        assert!(report.cell_graph.unresolved_walks.is_empty());
        for face in &report.cell_graph.faces {
            assert_eq!(face.half_edges.len(), 2);
        }
        assert_eq!(report.events[0].points.len(), 2);
        assert_eq!(report.events[0].points[0], *arcs[0].start());
        assert_eq!(report.events[0].points[1], *arcs[0].end());
        let replay = report
            .fragments
            .into_iter()
            .map(|f| f.arc)
            .collect::<Vec<_>>();
        let mixed = arrange_line_segments_with_explicit_arcs(&[], &replay, policy).unwrap();
        assert_eq!(mixed.cell_graph, report.cell_graph);
    }
}

/// Positive square roots select the first-quadrant unit radial
/// for a squared abscissa strictly between zero and one.
fn first_quadrant_unit(x2: hyperreal::Real) -> Point2 {
    Point2::new(
        x2.clone().sqrt().unwrap(),
        (hyperreal::Real::one() - x2).sqrt().unwrap(),
    )
}

/// Moving a first-quadrant unit radial to larger x² decreases its angle.
/// Negating it puts the new ray just short of a counterclockwise half turn.
/// The angular gap is first order in 2⁻²⁰⁴⁸ while the cosine gap is quadratic.
#[test]
fn nearly_antipodal_lengths_straddle_pi() {
    use hyperpath::{ExplicitArcPointClassification as Location, ExplicitArcSweepClass};
    use hyperreal::Real;
    use std::cmp::Ordering;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (direction, order, west) in [
            (ArcDirection::Ccw, Ordering::Less, Location::OnArc),
            (
                ArcDirection::Cw,
                Ordering::Greater,
                Location::OnCircleOutsideSweep,
            ),
        ] {
            let x2: Real = "0.500001".parse().unwrap();
            let near = first_quadrant_unit(x2.clone() + Real::from(2).powi_i64(-2048).unwrap());
            let arc = ExplicitCircularArc::new(
                p(0, 0),
                1.into(),
                first_quadrant_unit(x2),
                Point2::new(-near.x, -near.y),
                direction,
                policy,
            )
            .unwrap();
            assert!(arc.facts().has_certified_endpoints());
            assert_eq!(arc.facts().sweep_class, ExplicitArcSweepClass::Unknown);
            let length = arc.certified_sweep_length().unwrap();
            assert_eq!(
                hyperlimit::compare_reals(&length, &Real::pi(), policy.certified_only()).value(),
                Some(order)
            );
            assert_eq!(arc.classify_point(&p(0, 0), policy), Location::OffCircle);
            assert_eq!(arc.classify_point(&p(-1, 0), policy), west);
            assert_eq!(arc.classify_point(arc.start(), policy), Location::OnArc);
            assert_eq!(arc.classify_point(arc.end(), policy), Location::OnArc);
        }
    }
}

/// Two unit disks centered 20 apart have depth zero. Splitting the
/// first at nearly opposite radials must still permit a strict witness.
/// The center is available even when neither bisector can be replayed.
#[test]
fn near_half_turns_keep_disjoint_disk_witnesses() {
    use hyperpath::CurveArrangementLoopRoleClass as Role;
    use hyperreal::Real;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let x2: Real = "0.500001".parse().unwrap();
        let start = first_quadrant_unit(x2.clone());
        let near = first_quadrant_unit(x2 + Real::from(2).powi_i64(-2048).unwrap());
        let end = Point2::new(-near.x, -near.y);
        let [short, long] = [ArcDirection::Ccw, ArcDirection::Cw].map(|direction| {
            ExplicitCircularArc::new(
                p(0, 0),
                1.into(),
                start.clone(),
                end.clone(),
                direction,
                policy,
            )
            .unwrap()
        });
        let remote = ExplicitCircularArc::new(
            p(20, 0),
            1.into(),
            p(21, 0),
            p(21, 0),
            ArcDirection::Ccw,
            policy,
        )
        .unwrap();
        for arcs in [
            [long.clone(), short.clone(), remote.clone()],
            [remote, short, long],
        ] {
            let report = hyperpath::arrange_explicit_arcs(&arcs, policy).unwrap();
            let graph = report.cell_graph;
            assert_eq!(graph.edges.len(), 3);
            assert_eq!(graph.faces.len(), 4);
            assert!(graph.unresolved_walks.is_empty());
            let mut disks = 0;
            for role in &graph.loop_roles {
                if role.class == Role::Exterior {
                    continue;
                }
                assert_eq!(role.class, Role::Material, "{role:?}");
                assert_eq!(role.containment_depth, Some(0));
                assert!(role.containers.is_empty());
                assert_eq!(role.blocker, None);
                let witness = role.representative.as_ref().unwrap();
                let half = &graph.half_edges[graph.faces[role.face].half_edges[0]];
                let fragment = &report.fragments[graph.edges[half.edge].fragments[0]];
                let center = if graph.faces[role.face].half_edges.len() == 2 {
                    0
                } else {
                    20
                };
                assert_eq!(fragment.arc.center(), &p(center, 0));
                let x = &witness.x - Real::from(center);
                let r2 = &x * &x + &witness.y * &witness.y;
                assert_eq!(
                    hyperlimit::compare_reals(&r2, &Real::one(), policy.certified_only()).value(),
                    Some(std::cmp::Ordering::Less)
                );
                disks += 1;
            }
            assert_eq!(disks, 2);
        }
    }
}
