//! Coplanar contacts, coincident lines, reversal and subdivision of neighboring faces.

use super::super::tests::{p, triangle};
use super::super::{
    FaceWork, add_source_boundary, corefine_face, propagate_retained_source_edge_points,
    sorted_edge,
};
use super::*;
use crate::{MeshCertainty, MeshContext, Real};

/// A clip through an authored corner must retain one copy, its source
/// vertex identity and the correct outgoing support on each interval.
#[test]
fn coplanar_clip_through_corner_preserves_incidence() {
    let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
    let decisions = DecisionContext::new(&strict);
    let left = triangle([p(0, 2, 0), p(-2, -1, 0), p(2, -1, 0)], 0, 0, [0, 1, 2]);
    let right = triangle([p(0, -8, 0), p(0, 8, 0), p(-8, 0, 0)], 1, 0, [3, 4, 5]);
    for (a, b) in [(&left, &right), (&right, &left)] {
        let result = coplanar_overlay(&decisions, 0, a, b).unwrap();
        let overlay = &result.vertices;
        assert_eq!(overlay.len(), 3);
        for expected in [p(0, 2, 0), p(-2, -1, 0), p(0, -1, 0)] {
            assert_eq!(overlay.iter().filter(|v| v.point == expected).count(), 1);
        }
        for (i, start) in overlay.iter().enumerate() {
            let end = &overlay[(i + 1) % 3].point;
            let expected = if start.point.x == Real::zero() && end.x == Real::zero() {
                ConstructionEdgeIdentity::Source {
                    mesh: 1,
                    endpoints: [3, 4],
                }
            } else if start.point.y == Real::from(-1) && end.y == Real::from(-1) {
                ConstructionEdgeIdentity::Source {
                    mesh: 0,
                    endpoints: [1, 2],
                }
            } else {
                ConstructionEdgeIdentity::Source {
                    mesh: 0,
                    endpoints: [0, 1],
                }
            };
            assert_eq!(start.outgoing, expected);
        }
        let corner = overlay.iter().position(|v| v.point == p(0, 2, 0)).unwrap();
        let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
        let point = result
            .insert_vertex(&decisions, &mut arena, corner)
            .unwrap();
        assert!(arena.source_edge_points.contains(&(1, [3, 4], point)));
        if std::ptr::eq(a, &left) {
            assert!(arena.identities(point).any(|id| *id
                == ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                    mesh: 0,
                    vertex: 0
                })));
        }
    }
    assert_eq!(decisions.certainty(), MeshCertainty::Certified);
}

/// A triangle tangent to or sharing part of a longer source edge must
/// schedule its surviving corners on that edge for the neighboring face.
#[test]
fn one_sided_overlay_preserves_source_edge_contacts() {
    let outer = triangle([p(0, -6, 0), p(0, 6, 0), p(-6, 0, 0)], 1, 0, [3, 4, 5]);
    let neighbor = triangle([p(0, -6, 0), p(0, 6, 0), p(0, 0, 3)], 1, 1, [3, 4, 6]);
    for (points, contacts) in [
        ([p(0, 0, 0), p(-2, 1, 0), p(-2, -1, 0)], vec![p(0, 0, 0)]),
        (
            [p(0, -2, 0), p(0, 2, 0), p(-2, 0, 0)],
            vec![p(0, -2, 0), p(0, 2, 0)],
        ),
    ] {
        let inner = triangle(points.clone(), 0, 0, [0, 1, 2]);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let decisions = DecisionContext::new(&MeshContext::new(policy));
            for (a, b) in [(&inner, &outer), (&outer, &inner)] {
                let overlay = coplanar_overlay(&decisions, 0, a, b).unwrap();
                assert_eq!(overlay.vertices.len(), 3);
                let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
                let boundary = add_source_boundary(&decisions, &neighbor, &mut arena).unwrap();
                for (i, v) in overlay.vertices.iter().enumerate() {
                    let point = overlay.insert_vertex(&decisions, &mut arena, i).unwrap();
                    let source = points.iter().position(|p| p == &v.point).unwrap() as u32;
                    assert_eq!(
                        arena.source_edge_points.contains(&(1, [3, 4], point)),
                        contacts.contains(&v.point)
                    );
                    assert!(arena.identities(point).any(|id| id
                        == &ArrangementPointIdentity::Construction(
                            ConstructionVertexIdentity::Source {
                                mesh: 0,
                                vertex: source
                            }
                        )));
                }
                let mut work = [FaceWork {
                    boundary,
                    ..FaceWork::default()
                }];
                propagate_retained_source_edge_points(
                    std::slice::from_ref(&neighbor),
                    &mut arena,
                    &mut work,
                )
                .unwrap();
                let ids: Vec<_> = contacts
                    .iter()
                    .map(|q| arena.points.iter().position(|p| p == q).unwrap() as u32)
                    .collect();
                assert_eq!(work[0].contacts.len(), ids.len());
                assert!(ids.iter().all(|id| work[0].contacts.contains(id)));
                let result =
                    corefine_face(&decisions, 0, &neighbor, &work[0], &mut arena, None).unwrap();
                let chain: Vec<_> = std::iter::once(boundary[0])
                    .chain(ids)
                    .chain([boundary[1]])
                    .collect();
                assert_eq!(result.triangles.len(), chain.len() - 1);
                for pair in chain.windows(2) {
                    let edge = sorted_edge([pair[0], pair[1]]);
                    assert!(result.constraints.contains(&edge));
                    assert!(result.triangles.iter().any(|t| t.contains(&pair[0])
                        && t.contains(&pair[1])
                        && t.contains(&boundary[2])));
                }
                assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            }
        }
    }
}

/// When two tangent cuts meet at the same corner, both original vertex
/// identities must resolve to one point even if neither cut replaces a side.
#[test]
fn contained_triangles_retain_both_names_at_a_shared_tip() {
    let outer = triangle([p(0, 0, 0), p(8, 0, 0), p(0, 8, 0)], 1, 0, [10, 11, 12]);
    let inner = triangle([p(0, 0, 0), p(3, 1, 0), p(1, 3, 0)], 0, 0, [0, 1, 2]);
    let inverted_inner = inner.inverted();
    let inverted_outer = outer.inverted();
    for (a, b) in [
        (&inner, &outer),
        (&outer, &inner),
        (&inverted_inner, &inverted_outer),
        (&inverted_outer, &inner),
    ] {
        let decisions =
            DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
        let overlay = coplanar_overlay(&decisions, 0, a, b).unwrap();
        let tip = overlay
            .vertices
            .iter()
            .position(|v| v.point == p(0, 0, 0))
            .unwrap();
        let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
        let point = overlay.insert_vertex(&decisions, &mut arena, tip).unwrap();
        for (mesh, vertex) in [(0, 0), (1, 10)] {
            assert_eq!(
                arena.retained_point(&ArrangementPointIdentity::Construction(
                    ConstructionVertexIdentity::Source { mesh, vertex }
                )),
                Some(point)
            );
        }
    }
}

/// A shared irrational translation preserves incidence. Moving the inner
/// tip a positive dyadic distance off the line removes its membership.
#[test]
fn translated_tangent_distinguishes_contact_from_a_positive_gap() {
    let x = Real::from(2).sqrt().unwrap();
    let pt = |offset: Real, y: i64| Point3::new(&x + offset, y.into(), 0.into());
    let outer = triangle(
        [pt(0.into(), -6), pt(0.into(), 6), pt((-6).into(), 0)],
        1,
        0,
        [3, 4, 5],
    );
    let gap = (Real::one() / Real::from(1_u64 << 48)).unwrap();
    for (dx, expected) in [(Real::zero(), true), (-gap, false)] {
        let inner = triangle(
            [pt(dx, 0), pt((-2).into(), 1), pt((-2).into(), -1)],
            0,
            0,
            [0, 1, 2],
        );
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let decisions = DecisionContext::new(&MeshContext::new(policy));
            for (left, right) in [(&inner, &outer), (&outer, &inner)] {
                let overlay = coplanar_overlay(&decisions, 0, left, right).unwrap();
                let mut arena = ArrangementPointArena::with_capacity(6).unwrap();
                let boundary = add_source_boundary(&decisions, &inner, &mut arena).unwrap();
                let mut hits = Vec::new();
                for i in 0..overlay.vertices.len() {
                    hits.push(overlay.insert_vertex(&decisions, &mut arena, i).unwrap());
                }
                hits.sort_unstable();
                assert_eq!(hits, boundary);
                assert_eq!(
                    arena.source_edge_points.contains(&(1, [3, 4], boundary[0])),
                    expected
                );
                assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            }
        }
    }
}

/// Coincident triangles in opposite traversals can name all three boundary
/// intervals twice. Each pair of authored vertex names must stay local to one corner.
#[test]
fn coincident_cycles_keep_distinct_corners_at_every_start_index() {
    let points = [p(-3, -1, 0), p(3, -1, 0), p(0, 4, 0)];
    let left = triangle(points.clone(), 0, 0, [0, 1, 2]);
    for start in 0..3 {
        let order = [start, (start + 2) % 3, (start + 1) % 3];
        let right = triangle(order.map(|i| points[i].clone()), 1, 0, order.map(|i| i + 3));
        for (a, b) in [(&left, &right), (&right, &left)] {
            let decisions =
                DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
            let overlay = coplanar_overlay(&decisions, 0, a, b).unwrap();
            assert_eq!(overlay.vertices.len(), 3);
            let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
            let mut ids = Vec::new();
            for (index, v) in overlay.vertices.iter().enumerate() {
                let i = points.iter().position(|p| p == &v.point).unwrap() as u32;
                let point = overlay
                    .insert_vertex(&decisions, &mut arena, index)
                    .unwrap();
                ids.push(point);
                for (mesh, vertex) in [(0, i), (1, i + 3)] {
                    let name = ArrangementPointIdentity::Construction(
                        ConstructionVertexIdentity::Source { mesh, vertex },
                    );
                    assert_eq!(arena.retained_point(&name), Some(point));
                }
            }
            ids.sort_unstable();
            assert_eq!(ids, [0, 1, 2]);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }
}

/// An unresolved zero at the tangent tip cannot certify incidence under strict
/// policy. A terminal decision qualifies the successful overlay and its insertion.
#[test]
fn one_sided_contact_retains_terminal_certainty() {
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    let inner = triangle(
        [
            Point3::new(zero, 0.into(), 0.into()),
            p(-2, 1, 0),
            p(-2, -1, 0),
        ],
        0,
        0,
        [0, 1, 2],
    );
    let outer = triangle([p(0, -6, 0), p(0, 6, 0), p(-6, 0, 0)], 1, 0, [3, 4, 5]);
    let strict = DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
    assert!(matches!(
        coplanar_overlay(&strict, 0, &inner, &outer),
        Err(HypermeshError::PredicateUndecided { .. })
    ));
    let approximate = DecisionContext::new(&MeshContext::new(
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ));
    let overlay = coplanar_overlay(&approximate, 0, &inner, &outer).unwrap();
    assert_eq!(
        approximate.certainty(),
        MeshCertainty::Approximate512Consumed
    );
    let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
    let boundary = add_source_boundary(&approximate, &inner, &mut arena).unwrap();
    for i in 0..overlay.vertices.len() {
        overlay.insert_vertex(&approximate, &mut arena, i).unwrap();
    }
    assert!(arena.source_edge_points.contains(&(1, [3, 4], boundary[0])));
    assert!(matches!(
        coplanar_overlay(&strict, 0, &inner, &outer),
        Err(HypermeshError::PredicateUndecided { .. })
    ));
}

/// A native refusal must be distinguishable from geometric and count failures.
fn assert_refusal<T>(result: HypermeshResult<T>, expected: &str) {
    let Err(error) = result else {
        panic!("expected refusal at {expected}")
    };
    assert!(
        matches!(&error, HypermeshError::ReservationFailed { operation, .. } if *operation == expected),
        "{error}"
    );
    assert!(
        std::error::Error::source(&error)
            .unwrap()
            .is::<std::collections::TryReserveError>()
    );
}

/// Refuse each checked table for a cut through an authored vertex, including
/// materialization. Reusing the source polygons must reconstruct the complete
/// exact triangle and its construction names after a refusal.
#[test]
fn refused_overlay_tables_preserve_cause_and_retry() {
    use crate::test_allocation::refuse;
    use std::alloc::Layout;
    let ctx = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
    let left = triangle([p(0, 2, 0), p(-2, -1, 0), p(2, -1, 0)], 0, 0, [0, 1, 2]);
    let right = triangle([p(0, -8, 0), p(0, 8, 0), p(-8, 0, 0)], 1, 0, [3, 4, 5]);
    let support = pairwise_support_identity(0).unwrap().unwrap();
    assert_refusal(
        refuse(None, 0, || IdentifiedPolygon::from_source(&left)),
        "coplanar overlay edge identities",
    );
    for (layout, stage) in [
        (None, "coplanar overlay classifications"),
        (
            Some(Layout::array::<Plane>(3).unwrap()),
            "coplanar overlay edge planes",
        ),
        (
            Some(Layout::array::<ConstructionEdgeIdentity>(3).unwrap()),
            "coplanar overlay edge identities",
        ),
    ] {
        let source = IdentifiedPolygon::from_source(&left).unwrap();
        let edge = right.known_edge_identities().unwrap().get(0).unwrap();
        let decisions = DecisionContext::new(&ctx);
        assert_refusal(
            refuse(layout, 0, || {
                source.clip_negative(&decisions, &right.edge_planes()[0], edge, support)
            }),
            stage,
        );
    }
    let layout = Some(Layout::array::<OverlayVertex>(3).unwrap());
    assert_refusal(
        refuse(layout, 0, || {
            coplanar_overlay(&DecisionContext::new(&ctx), 0, &left, &right)
        }),
        "coplanar overlay vertices",
    );
    let decisions = DecisionContext::new(&ctx);
    let recovered = coplanar_overlay(&decisions, 0, &left, &right).unwrap();
    assert_eq!(recovered.vertices.len(), 3);
    assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    for expected in [p(0, 2, 0), p(-2, -1, 0), p(0, -1, 0)] {
        assert!(recovered.vertices.iter().any(|v| v.point == expected));
    }
    let tip = recovered
        .vertices
        .iter()
        .position(|v| v.point == p(0, 2, 0))
        .unwrap();
    let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
    let id = recovered
        .insert_vertex(&decisions, &mut arena, tip)
        .unwrap();
    assert!(arena.source_edge_points.contains(&(1, [3, 4], id)));
}
