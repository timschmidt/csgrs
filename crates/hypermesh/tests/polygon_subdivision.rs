//! Straight-through authored corners, their exact clipped images and degenerate cycles.

#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use hypermesh::clip::{ClipSide, clip_polygon};
use hypermesh::error::PolygonInputError;
use hypermesh::{
    ConvexPolygon, MeshCertainty, MeshContext, Plane, Point3, PredicatePolicy, convex_quad,
    convex_triangle,
};

/// Require each retained or reconstructed corner exactly once, with a finite
/// projective representative, including after the authored cycle is released.
fn assert_finite_corners(ctx: &MeshContext, polygon: &ConvexPolygon, expected: &[Point3]) {
    assert_eq!(polygon.vertex_count(), expected.len());
    let mut remaining = expected.to_vec();
    for edge in 0..polygon.vertex_count() {
        let end = polygon.vertex_point(ctx, edge).unwrap();
        assert_eq!(end.certainty, MeshCertainty::Certified);
        let index = remaining
            .iter()
            .position(|point| {
                [
                    (&point.x, &end.value.x),
                    (&point.y, &end.value.y),
                    (&point.z, &end.value.z),
                ]
                .into_iter()
                .all(|(left, right)| {
                    hyperlimit::compare_reals(left, right, PredicatePolicy::STRICT).value()
                        == Some(std::cmp::Ordering::Equal)
                })
            })
            .expect("expected exact corner");
        remaining.swap_remove(index);
        let membership = polygon.contains_point(ctx, &polygon.vertex(edge)).unwrap();
        assert_eq!(
            (membership.value, membership.certainty),
            (true, MeshCertainty::Certified)
        );
    }
    assert!(remaining.is_empty());
}

/// The originally reported diagonal corner and a first-triple collinearity
/// both survive every cyclic start and reversal with their authored indices.
#[test]
fn straight_corner_retains_authored_endpoint_in_all_orderings() {
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        for points in [
            [p(0, 0), p(3, 0), p(2, 1), p(1, 2)],
            [p(0, 0), p(2, 0), p(4, 0), p(0, 4)],
        ] {
            for step in [1, 3] {
                for first in 0..4 {
                    let corners = [0, 1, 2, 3].map(|i| &points[(first + i * step) % 4]);
                    let [a, b, c, d] = corners;
                    let polygon = convex_quad(&ctx, a, b, c, d, 2, 5).unwrap();
                    assert_eq!(polygon.certainty, MeshCertainty::Certified);
                    for (cycle, traversal) in [
                        (polygon.value.clone(), corners),
                        (polygon.value.inverted(), [d, c, b, a]),
                    ] {
                        for edge in 0..4 {
                            assert_eq!(
                                &cycle.vertex_point(&ctx, edge).unwrap().value,
                                traversal[(edge + 1) % 4]
                            );
                        }
                        assert_finite_corners(&ctx, &cycle, &points);
                    }
                }
            }
        }
    }
}

/// Clip across each side of the straight corner, reverse the fragment, then
/// split exactly at the selected point so both closed pieces contain it.
#[test]
fn repeated_clipping_transports_a_straight_corner() {
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), (x + 2 * y).into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let points = [p(0, 4), p(0, 0), p(2, 0), p(4, 0)];
        for start in 0..4 {
            let [a, b, c, d] = [0, 1, 2, 3].map(|i| &points[(start + i) % 4]);
            let polygon = convex_quad(&ctx, a, b, c, d, 2, 5).unwrap().value;
            for cycle in [polygon.clone(), polygon.inverted()] {
                let cut = |poly: &ConvexPolygon, x: i64| {
                    let split =
                        clip_polygon(&ctx, poly, &Plane::axis_aligned(0, x.into())).unwrap();
                    assert_eq!(
                        (split.value.side, split.certainty),
                        (ClipSide::Both, MeshCertainty::Certified)
                    );
                    split.value
                };
                let first = cut(&cycle, 1);
                assert_finite_corners(&ctx, &first.left, &[p(0, 0), p(1, 0), p(1, 3), p(0, 4)]);
                for half in [first.right.clone(), first.right.inverted()] {
                    assert_finite_corners(&ctx, &half, &[p(1, 0), p(2, 0), p(4, 0), p(1, 3)]);
                    let second = cut(&half, 3);
                    assert_finite_corners(
                        &ctx,
                        &second.left,
                        &[p(1, 0), p(2, 0), p(3, 0), p(3, 1), p(1, 3)],
                    );
                    assert_finite_corners(&ctx, &second.right, &[p(3, 0), p(4, 0), p(3, 1)]);
                    let third = cut(&second.left, 2);
                    assert_finite_corners(&ctx, &third.left, &[p(1, 0), p(2, 0), p(2, 2), p(1, 3)]);
                    assert_finite_corners(
                        &ctx,
                        &third.right,
                        &[p(2, 0), p(3, 0), p(3, 1), p(2, 2)],
                    );
                }
            }
        }
    }
}

/// A collapsed triangle, collinear quad, or repeated corner cannot enclose
/// an authored face. A backtracking collinear edge also violates convex order.
#[test]
fn collapsed_authored_cycles_are_rejected() {
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let rejected = |reason| hypermesh::HypermeshError::InvalidPolygon {
            reason,
            certainty: MeshCertainty::Certified,
        };
        assert_eq!(
            convex_triangle(&ctx, &p(0, 0), &p(1, 0), &p(2, 0), 0, 0).unwrap_err(),
            rejected(PolygonInputError::Degenerate)
        );
        for (points, reason) in [
            (
                [p(0, 0), p(1, 0), p(2, 0), p(3, 0)],
                PolygonInputError::Degenerate,
            ),
            (
                [p(0, 0), p(0, 0), p(1, 0), p(0, 1)],
                PolygonInputError::Degenerate,
            ),
            (
                [p(0, 0), p(4, 0), p(2, 0), p(0, 4)],
                PolygonInputError::NonConvex,
            ),
        ] {
            for first in 0..4 {
                let [a, b, c, d] = [0, 1, 2, 3].map(|i| &points[(first + i) % 4]);
                assert_eq!(
                    convex_quad(&ctx, a, b, c, d, 0, 0).unwrap_err(),
                    rejected(reason)
                );
            }
        }
    }
}

/// A fallible request outside an empty or nonempty cycle retains the bad index and size.
#[test]
fn affine_endpoint_out_of_range_is_typed() {
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let quad = convex_quad(&ctx, &p(0, 0), &p(1, 0), &p(2, 0), &p(0, 2), 0, 0)
        .unwrap()
        .value;
    for polygon in [ConvexPolygon::empty(), quad] {
        let vertex_count = polygon.vertex_count();
        for index in [vertex_count, usize::MAX] {
            assert_eq!(
                polygon.vertex_point(&ctx, index).unwrap_err(),
                hypermesh::HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count
                }
            );
        }
    }
}

/// A genuine algebraic selection survives an ordered box cut and a later
/// polygon contact with the exact selected location as its only common point.
#[test]
fn box_clipped_algebraic_corner_remains_a_contact_operand() {
    use hypermesh::{Aabb, PairwiseIntersection, Real, intersect_polygons};
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let root = Real::from(2).sqrt().unwrap();
    let chosen = Point3::new(root.clone(), 0.into(), 0.into());
    let bounds = Aabb::new(p(1, 0), p(3, 3));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let input = convex_quad(&ctx, &p(0, 0), &chosen, &p(4, 0), &p(0, 4), 0, 0).unwrap();
        let piece = hypermesh::clip::clip_polygon_to_aabb(&ctx, &input.value, &bounds).unwrap();
        assert_eq!(input.certainty, MeshCertainty::Certified);
        assert_eq!(piece.certainty, MeshCertainty::Certified);
        let other = convex_triangle(&ctx, &chosen, &p(1, -1), &p(2, -1), 0, 1).unwrap();
        for cycle in [&piece.value, &piece.value.inverted()] {
            assert_finite_corners(
                &ctx,
                cycle,
                &[p(1, 0), chosen.clone(), p(3, 0), p(3, 1), p(1, 3)],
            );
            assert!(
                (0..cycle.vertex_count())
                    .any(|edge| cycle.vertex_point(&ctx, edge).unwrap().value == chosen)
            );
            for (left, right) in [(cycle, &other.value), (&other.value, cycle)] {
                let contact = intersect_polygons(&ctx, left, right, 17).unwrap();
                assert_eq!(contact.certainty, MeshCertainty::Certified);
                let PairwiseIntersection::CoplanarPoint(contact) = contact.value else {
                    panic!("expected only the selected point")
                };
                assert_eq!(
                    (contact.point, contact.other_polygon_idx),
                    (chosen.clone(), 17)
                );
            }
        }
    }
}

/// An unresolved rank decision must be visible both on strict refusal and
/// when the terminal policy classifies all three vertices as collinear.
#[test]
fn unresolved_triangle_rank_carries_the_policy_outcome() {
    let zero = test_uncertainty::terminal_zero(hypermesh::Real::zero());
    let triangle = |policy| {
        convex_triangle(
            &MeshContext::new(policy),
            &Point3::origin(),
            &Point3::new(1.into(), 0.into(), 0.into()),
            &Point3::new(2.into(), zero.clone(), 0.into()),
            0,
            0,
        )
    };
    assert!(matches!(
        triangle(PredicatePolicy::STRICT),
        Err(hypermesh::HypermeshError::PredicateUndecided { .. })
    ));
    assert_eq!(
        triangle(PredicatePolicy::APPROXIMATE_512).unwrap_err(),
        hypermesh::HypermeshError::InvalidPolygon {
            reason: PolygonInputError::Degenerate,
            certainty: MeshCertainty::Approximate512Consumed,
        }
    );
}

/// A cut one dyadic step to either side must retain the authored point only
/// on its own side and keep it distinct from the newly selected intersection.
#[test]
fn near_corner_cuts_keep_distinct_points() {
    use hypermesh::Real;
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let selected = p(2, 0);
    let step = Real::from(2).powi_i64(-80).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let polygon = convex_quad(&ctx, &p(0, 0), &selected, &p(4, 0), &p(0, 4), 0, 0)
            .unwrap()
            .value;
        for (offset, selected_left) in [(-step.clone(), false), (step.clone(), true)] {
            let x = Real::from(2) + offset;
            let bottom = Point3::new(x.clone(), 0.into(), 0.into());
            let top = Point3::new(x.clone(), Real::from(4) - &x, 0.into());
            let cut = clip_polygon(&ctx, &polygon, &Plane::axis_aligned(0, x)).unwrap();
            assert_eq!(cut.certainty, MeshCertainty::Certified);
            let mut left = vec![p(0, 0), p(0, 4), bottom.clone(), top.clone()];
            let mut right = vec![bottom, top, p(4, 0)];
            if selected_left {
                left.push(selected.clone())
            } else {
                right.push(selected.clone())
            };
            assert_finite_corners(&ctx, &cut.value.left, &left);
            assert_finite_corners(&ctx, &cut.value.right, &right);
        }
    }
}

/// Twice the signed area of a cyclic integer fixture, with no kernel calls.
fn signed_area(vertices: &[(i32, i32)]) -> i32 {
    vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .map(|(&(x, y), &(u, v))| x * v - y * u)
        .sum()
}

/// For four distinct planar points, the convex hull uses either three or
/// four corners. Its area is the maximum over all triangles and the three
/// undirected four-point tours. Only a noncollapsed convex boundary attains
/// that area in the input order, including a corner subdividing one side.
#[test]
fn grid_quad_admission_matches_independent_hull_area() {
    let grid: Vec<_> = (0..3).flat_map(|x| (0..3).map(move |y| (x, y))).collect();
    let lifts: Vec<_> = grid
        .iter()
        .map(|&(x, y)| Point3::new(x.into(), y.into(), (2 * x - y).into()))
        .collect();
    let ctx = MeshContext::new(PredicatePolicy::STRICT);
    for (i, &a) in grid.iter().enumerate() {
        for (j, &b) in grid.iter().enumerate() {
            for (k, &c) in grid.iter().enumerate() {
                for (l, &d) in grid.iter().enumerate() {
                    let distinct = i != j && i != k && i != l && j != k && j != l && k != l;
                    let area = signed_area(&[a, b, c, d]).abs();
                    let valid = distinct
                        && area > 0
                        && [
                            signed_area(&[a, b, d, c]),
                            signed_area(&[a, c, b, d]),
                            signed_area(&[a, b, c]),
                            signed_area(&[a, b, d]),
                            signed_area(&[a, c, d]),
                            signed_area(&[b, c, d]),
                        ]
                        .into_iter()
                        .all(|other| other.abs() <= area);
                    let result =
                        convex_quad(&ctx, &lifts[i], &lifts[j], &lifts[k], &lifts[l], 0, 0);
                    if valid {
                        let polygon = result.unwrap();
                        assert_eq!(polygon.certainty, MeshCertainty::Certified);
                        for (edge, end) in [j, k, l, i].into_iter().enumerate() {
                            assert_eq!(
                                polygon.value.vertex_point(&ctx, edge).unwrap().value,
                                lifts[end]
                            );
                        }
                    } else {
                        assert!(
                            matches!(
                                result,
                                Err(hypermesh::HypermeshError::InvalidPolygon {
                                    certainty: MeshCertainty::Certified,
                                    ..
                                })
                            ),
                            "accepted invalid grid quad {:?}",
                            [a, b, c, d]
                        );
                    }
                }
            }
        }
    }
}
