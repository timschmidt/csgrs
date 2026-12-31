//! Polygon broad-phase regressions for bounds ownership and query certainty.
#[path = "../src/test_uncertainty.rs"]
mod test_uncertainty;

use hypermesh::clip::{ClipSide, clip_polygon};
use hypermesh::{
    ApproxBounds, ConvexPolygon, ExactBvh, MeshCertainty, MeshContext, Point3, PredicatePolicy,
    Real, convex_triangle,
};
use hypermesh::{Plane, convex_quad};
use test_uncertainty::terminal_zero;

/// Certified triangle parallel to the yz plane, including at a symbolic x coordinate.
fn triangle(x: Real) -> ConvexPolygon {
    let pt = |y: i64, z: i64| Point3::new(x.clone(), y.into(), z.into());
    convex_triangle(
        &MeshContext::new(PredicatePolicy::STRICT),
        &pt(0, 0),
        &pt(1, 0),
        &pt(0, 1),
        0,
        0,
    )
    .unwrap()
    .value
}

/// Closed axis-aligned cube with common scalar lower and upper endpoints.
fn cube(lo: i64, hi: i64) -> ApproxBounds {
    let p = |n: i64| Point3::new(n.into(), n.into(), n.into());
    ApproxBounds::new(p(lo), p(hi))
}

/// Replacing a polygon's public bounds hint cannot move its geometry.
#[test]
fn replaced_hint_cannot_hide_or_introduce_a_polygon() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let mut polygon = triangle(0.into());
    polygon.approx_bounds = Some(Box::new(cube(9, 10)));
    let tree = ExactBvh::build(&strict, &[polygon]).unwrap().value;
    for (bounds, expected) in [(cube(-2, 2), vec![0]), (cube(9, 10), vec![])] {
        let mut hits = Vec::new();
        let outcome = tree
            .query_bounds(&strict, &bounds, |i| hits.push(i))
            .unwrap();
        assert_eq!(hits, expected);
        assert_eq!(outcome.certainty, MeshCertainty::Certified);
    }
}

/// Node extrema need a terminal comparison along x. Under strict policy the
/// two primitive boxes can independently be proved inside the query cube.
#[test]
fn union_extrema_replay_only_under_an_admissible_policy() {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let polygons = [
        triangle(Real::zero()),
        triangle(terminal_zero(Real::zero())),
    ];
    let built = ExactBvh::build(&approx, &polygons).unwrap();
    assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
    for (policy, certainty) in [
        (approx, MeshCertainty::Approximate512Consumed),
        (strict, MeshCertainty::Certified),
    ] {
        let mut hits = Vec::new();
        let outcome = built
            .value
            .query_bounds(&policy, &cube(-2, 2), |i| hits.push(i))
            .unwrap();
        assert_eq!(hits, [0, 1]);
        assert_eq!(outcome.certainty, certainty);
    }
}

/// A triangle with an unresolved comparison between two x coordinates, and
/// a certified zero x coordinate that can witness projection overlap.
fn qualified_triangle() -> ConvexPolygon {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let t = convex_triangle(
        &approx,
        &Point3::new(terminal_zero(Real::zero()), 0.into(), 0.into()),
        &Point3::new(0.into(), 1.into(), 0.into()),
        &Point3::new(0.into(), 0.into(), 1.into()),
        0,
        0,
    )
    .unwrap();
    assert_eq!(t.certainty, MeshCertainty::Approximate512Consumed);
    t.value
}

/// Check primitive and node receipts independently in both operand positions.
/// Strict overlap can use a vertex that is on the plane even if a different
/// vertex has unresolved order relative to that plane.
#[test]
fn strict_pairs_and_queries_can_use_independent_projection_witnesses() {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let polygon = qualified_triangle();
    for polygon in [polygon.clone(), polygon.inverted()] {
        let tree = ExactBvh::build(&approx, &[polygon]).unwrap();
        assert_eq!(
            tree.value.certainty(),
            MeshCertainty::Approximate512Consumed
        );
        assert_eq!(tree.certainty, tree.value.certainty());
        let reference = ExactBvh::build(&strict, &[triangle(0.into())])
            .unwrap()
            .value;
        for (context, expected) in [
            (strict, MeshCertainty::Certified),
            (approx, MeshCertainty::Approximate512Consumed),
        ] {
            for (left, right) in [
                (&tree.value, &reference),
                (&reference, &tree.value),
                (&tree.value, &tree.value),
            ] {
                let mut pairs = Vec::new();
                let outcome = left
                    .intersect_pairs(&context, right, |i, j| pairs.push((i, j)))
                    .unwrap();
                assert_eq!(pairs, [(0, 0)]);
                assert_eq!(outcome.certainty, expected);
            }
            for (query, hits) in [(cube(0, 0), vec![0]), (cube(8, 9), vec![])] {
                let mut indices = Vec::new();
                let result = tree
                    .value
                    .query_bounds(&context, &query, |i| indices.push(i))
                    .unwrap();
                assert_eq!(indices, hits);
                assert_eq!(result.certainty, expected);
            }
        }
        assert_eq!(
            tree.value
                .intersect_pairs(&approx, &ExactBvh::default(), |_, _| panic!())
                .unwrap()
                .certainty,
            MeshCertainty::Certified
        );
    }
}

/// An empty polygon still lacks bounds if a caller attaches an arbitrary hint.
#[test]
fn empty_extent_is_a_typed_failure() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let mut empty = ConvexPolygon::empty();
    empty.approx_bounds = Some(Box::new(cube(1, 2)));
    assert!(matches!(
        ExactBvh::build(&strict, &[empty]),
        Err(hypermesh::HypermeshError::EmptyInput)
    ));
    assert!(matches!(
        ApproxBounds::for_points(&strict, &[]),
        Err(hypermesh::HypermeshError::EmptyInput)
    ));
}

/// Public bounds support arbitrary input counts. Compare the pairwise scan
/// on odd and even lengths with independent signed-integer extrema.
#[test]
fn selected_extrema_match_integer_coordinates_for_each_prefix() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let coordinates: Vec<_> = (0i64..17)
        .map(|i| [(5 * i) % 9 - 4, (3 * i) % 13 - 6, 4 - i])
        .collect();
    let points: Vec<_> = coordinates
        .iter()
        .map(|&[x, y, z]| Point3::new(x.into(), y.into(), z.into()))
        .collect();
    let refs: Vec<_> = points.iter().collect();
    for n in 1..=points.len() {
        let axis = |i: usize| coordinates[..n].iter().map(move |p| p[i]);
        let min = |i| Real::from(axis(i).min().unwrap());
        let max = |i| Real::from(axis(i).max().unwrap());
        let result = ApproxBounds::for_points(&strict, &refs[..n]).unwrap();
        assert_eq!(
            result.value,
            ApproxBounds::new(
                Point3::new(min(0), min(1), min(2)),
                Point3::new(max(0), max(1), max(2))
            )
        );
        assert_eq!(result.certainty, MeshCertainty::Certified);
    }
}

/// A later disjoint axis settles an overlap despite unresolved x comparisons.
/// Without a separating axis or an x witness, the strict result stays undecided.
#[test]
fn undecided_projection_can_be_superseded_by_disjointness() {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let tree = ExactBvh::build(&approx, &[qualified_triangle()])
        .unwrap()
        .value;
    let x = -terminal_zero(Real::zero());
    let query = |y: i64| {
        ApproxBounds::new(
            Point3::new(x.clone(), y.into(), 0.into()),
            Point3::new(x.clone(), y.into(), 1.into()),
        )
    };
    let separated = tree
        .query_bounds(&strict, &query(5), |_| panic!("separated box"))
        .unwrap();
    assert_eq!(separated.certainty, MeshCertainty::Certified);
    assert!(matches!(
        tree.query_bounds(&strict, &query(0), |_| panic!("undecided box")),
        Err(hypermesh::HypermeshError::PredicateUndecided { .. })
    ));
    let mut hits = Vec::new();
    let replay = tree
        .query_bounds(&approx, &query(0), |i| hits.push(i))
        .unwrap();
    assert_eq!(hits, [0]);
    assert_eq!(replay.certainty, MeshCertainty::Approximate512Consumed);
}

/// A pair query uses the right tree and only the left primitive boxes.
#[test]
fn unused_left_node_order_does_not_qualify_pair_results() {
    let approx = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let polys = [
        triangle(Real::zero()),
        triangle(terminal_zero(Real::zero())),
    ];
    let built = ExactBvh::build(&approx, &polys).unwrap().value;
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let wide = convex_triangle(&strict, &p(-2, -2), &p(2, -2), &p(0, 2), 0, 0)
        .unwrap()
        .value;
    let right = ExactBvh::build(&strict, &[wide]).unwrap().value;
    for (a, b, expected, certainty) in [
        (
            &built,
            &right,
            vec![(0, 0), (1, 0)],
            MeshCertainty::Certified,
        ),
        (
            &right,
            &built,
            vec![(0, 0), (0, 1)],
            MeshCertainty::Approximate512Consumed,
        ),
    ] {
        let mut pairs = Vec::new();
        let result = a
            .intersect_pairs(&approx, b, |i, j| pairs.push((i, j)))
            .unwrap();
        assert_eq!(pairs, expected);
        assert_eq!(result.certainty, certainty);
    }
}

/// The fourth quad vertex can supply an extremum in either traversal direction.
#[test]
fn reversed_quad_extrema_survive_hint_edits_and_removal() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let quad = hypermesh::convex_quad(&strict, &p(0, -2), &p(3, 0), &p(0, 4), &p(-5, 0), 0, 0)
        .unwrap()
        .value;
    let expected = ApproxBounds::new(p(-5, -2), p(3, 4));
    for mut polygon in [quad.clone(), quad.inverted()] {
        for hint in [Some(Box::new(cube(9, 10))), None] {
            polygon.approx_bounds = hint;
            let tree = ExactBvh::build(&strict, std::slice::from_ref(&polygon))
                .unwrap()
                .value;
            assert_eq!(tree.primitives()[0].bounds, expected);
            assert_eq!(tree.certainty(), MeshCertainty::Certified);
        }
    }
}

/// Splitting a square removes the opposite half from each fragment's box.
#[test]
fn clipped_boxes_follow_new_edge_cycles() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let quad = convex_quad(&strict, &p(-2, -2), &p(2, -2), &p(2, 2), &p(-2, 2), 0, 0)
        .unwrap()
        .value;
    let clipped = clip_polygon(&strict, &quad, &Plane::axis_aligned(0, 0.into())).unwrap();
    assert_eq!(clipped.certainty, MeshCertainty::Certified);
    assert_eq!(clipped.value.side, ClipSide::Both);
    let fragments = [clipped.value.left, clipped.value.right];
    let tree = ExactBvh::build(&strict, &fragments).unwrap().value;
    assert_eq!(
        tree.primitives()[0].bounds,
        ApproxBounds::new(p(-2, -2), p(0, 2))
    );
    assert_eq!(
        tree.primitives()[1].bounds,
        ApproxBounds::new(p(0, -2), p(2, 2))
    );
    assert!(fragments.iter().all(|poly| poly.approx_bounds.is_none()));
    for (x, expected) in [(-1, vec![0]), (0, vec![0, 1]), (1, vec![1])] {
        let mut hits = Vec::new();
        let probe = ApproxBounds::new(p(x, 0), p(x, 0));
        assert_eq!(
            tree.query_bounds(&strict, &probe, |i| hits.push(i))
                .unwrap()
                .certainty,
            MeshCertainty::Certified
        );
        assert_eq!(hits, expected);
    }
}

/// Record the existing pairwise extrema schedule for both small polygons
/// and longer slices, including a final unpaired vertex.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_extrema_dispatch_counts() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let p = |i: i64| Point3::new(i.into(), (-i).into(), 0.into());
    let points: Vec<_> = (0..7).map(p).collect();
    let refs: Vec<_> = points.iter().collect();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (n, count) in [(1, 0), (2, 3), (3, 9), (4, 12), (5, 18), (6, 21), (7, 27)] {
            reset();
            let box_result =
                with_recording(|| ApproxBounds::for_points(&MeshContext::new(policy), &refs[..n]))
                    .unwrap();
            assert_eq!(box_result.certainty, MeshCertainty::Certified);
            let trace = take_trace();
            assert_eq!(
                trace.path_count("hypermesh", "compare-real", "exact-rational"),
                count
            );
            assert_eq!(
                trace.path_count("hypermesh", "compare-real", "hyperlimit"),
                0
            );
        }
    }
}

/// Clipping through an existing corner retains that corner once on both sides.
#[test]
fn split_at_corner_has_two_triangular_cycles() {
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygon = hypermesh::convex_triangle(&strict, &p(0, 2), &p(-2, -1), &p(2, -1), 0, 0)
        .unwrap()
        .value;
    for polygon in [polygon.clone(), polygon.inverted()] {
        let clipped = clip_polygon(&strict, &polygon, &Plane::axis_aligned(0, 0.into())).unwrap();
        assert_eq!(clipped.value.side, ClipSide::Both);
        for (fragment, outer) in [(clipped.value.left, -2), (clipped.value.right, 2)] {
            let vertices = fragment.vertices(&strict).unwrap().value;
            assert_eq!(vertices.len(), 3);
            for expected in [p(0, 2), p(0, -1), p(outer, -1)] {
                assert!(vertices.contains(&expected));
            }
            assert!(ExactBvh::build(&strict, &[fragment]).is_ok());
        }
    }
}

/// An inverted final axis must be diagnosed before clipping, pruning or publishing hits.
#[test]
fn inverted_query_bounds_are_invalid_even_when_geometry_is_empty_or_disjoint() {
    use hypermesh::{Aabb, HypermeshError, bvh::bounds_overlap, clip::clip_polygon_to_aabb};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let expected = HypermeshError::InvertedBounds {
            axis: 2,
            certainty: MeshCertainty::Certified,
        };
        let outer = cube(-4, 4);
        let mut raw = cube(0, 1);
        raw.min.z = 2.into();
        let box3 = Aabb::new(raw.min.clone(), raw.max.clone());
        for (left, right) in [(&outer, &raw), (&raw, &outer)] {
            assert_eq!(bounds_overlap(&context, left, right).unwrap_err(), expected);
        }
        for tree in [
            ExactBvh::default(),
            ExactBvh::build(&context, &[triangle(3.into())])
                .unwrap()
                .value,
        ] {
            assert_eq!(
                tree.query_bounds(&context, &raw, |_| panic!("invalid query published a hit"))
                    .unwrap_err(),
                expected
            );
        }
        assert_eq!(
            box3.contains_point(&context, &outer.max).unwrap_err(),
            expected
        );
        assert_eq!(box3.longest_axis(&context).unwrap_err(), expected);
        for polygon in [ConvexPolygon::empty(), triangle(3.into())] {
            assert_eq!(
                clip_polygon_to_aabb(&context, &polygon, &box3).unwrap_err(),
                expected
            );
        }
        raw.min.z = raw.max.z.clone();
        assert!(bounds_overlap(&context, &outer, &raw).unwrap().value);
        let face = Aabb::new(raw.min.clone(), raw.max.clone());
        assert!(face.contains_point(&context, &raw.max).unwrap().value);
        assert_eq!(face.longest_axis(&context).unwrap().value, 0);
    }
}

/// A proved inversion in another operand or a later axis resolves input invalidity.
#[test]
fn invalid_bounds_supersede_an_undecided_order() {
    use hypermesh::{HypermeshError, bvh::bounds_overlap};
    let context = MeshContext::new(PredicatePolicy::STRICT);
    let mut unresolved = cube(0, 0);
    unresolved.min.x = terminal_zero(Real::zero());
    let mut invalid = cube(0, 0);
    invalid.min.y = 1.into();
    let expected = HypermeshError::InvertedBounds {
        axis: 1,
        certainty: MeshCertainty::Certified,
    };
    assert_eq!(
        bounds_overlap(&context, &unresolved, &invalid).unwrap_err(),
        expected
    );
    unresolved.min.y = 1.into();
    assert_eq!(
        bounds_overlap(&context, &unresolved, &cube(3, 4)).unwrap_err(),
        expected
    );
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    assert_eq!(
        bounds_overlap(&approximate, &unresolved, &invalid).unwrap_err(),
        HypermeshError::InvertedBounds {
            axis: 1,
            certainty: MeshCertainty::Approximate512Consumed
        }
    );
}

/// An empty tree still consumes the order decision for a symbolic collapsed interval.
#[test]
fn empty_tree_preserves_query_order_certainty() {
    let mut raw = cube(0, 0);
    raw.min.z = terminal_zero(Real::zero());
    let tree = ExactBvh::default();
    let query =
        |policy| tree.query_bounds(&MeshContext::new(policy), &raw, |_| panic!("empty tree"));
    assert!(matches!(
        query(PredicatePolicy::STRICT),
        Err(hypermesh::HypermeshError::PredicateUndecided { .. })
    ));
    assert_eq!(
        query(PredicatePolicy::APPROXIMATE_512).unwrap().certainty,
        MeshCertainty::Approximate512Consumed
    );
}

/// The projective vertex at i is the end of authored edge i in both traversals.
#[test]
fn reversing_authored_cycles_preserves_edge_endpoint_indexing() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let pt = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
        let points = [pt(-3, -1), pt(2, -1), pt(2, 4), pt(-3, 4)];
        let quad = convex_quad(
            &context, &points[0], &points[1], &points[2], &points[3], 0, 0,
        )
        .unwrap()
        .value;
        for polygon in [triangle(2.into()), quad] {
            for cycle in [&polygon, &polygon.inverted()] {
                let ordered = cycle.vertices(&context).unwrap().value;
                for i in 0..ordered.len() {
                    let end = cycle.vertex_point(&context, i).unwrap();
                    assert_eq!(end.value, ordered[(i + 1) % ordered.len()]);
                    assert_eq!(end.certainty, MeshCertainty::Certified);
                }
            }
        }
    }
}

/// A displacement normal to the supporting plane cannot become a planar vertex.
/// Every cyclic start and traversal describes the same noncoplanar point set.
#[test]
fn skew_quad_cannot_publish_conflicting_affine_and_plane_vertices() {
    let p = |x: i64, y: i64, z: i64| Point3::new(x.into(), y.into(), z.into());
    let points = [p(0, 0, 0), p(2, 0, 0), p(2, 2, 0), p(0, 2, 1)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        for step in [1, 3] {
            for first in 0..4 {
                let [a, b, c, d] = [0, 1, 2, 3].map(|i| &points[(first + i * step) % 4]);
                assert_eq!(
                    convex_quad(&context, a, b, c, d, 4, 7).unwrap_err(),
                    hypermesh::HypermeshError::InvalidPolygon {
                        reason: hypermesh::error::PolygonInputError::NonCoplanar,
                        certainty: MeshCertainty::Certified,
                    }
                );
            }
        }
    }
}

/// The fourth corner can require a policy decision even with rational base points.
/// A tiny rational displacement is still off-plane under either policy.
#[test]
fn quad_support_incidence_preserves_uncertainty_and_small_separations() {
    let quad = |policy, z| {
        let pt = |x: i64, y: i64| Point3::new(x.into(), y.into(), Real::zero());
        convex_quad(
            &MeshContext::new(policy),
            &pt(0, 0),
            &pt(2, 0),
            &pt(2, 2),
            &Point3::new(0.into(), 2.into(), z),
            0,
            0,
        )
    };
    let zero = terminal_zero(Real::zero());
    assert!(matches!(
        quad(PredicatePolicy::STRICT, zero.clone()),
        Err(hypermesh::HypermeshError::PredicateUndecided { .. })
    ));
    assert_eq!(
        quad(PredicatePolicy::APPROXIMATE_512, zero)
            .unwrap()
            .certainty,
        MeshCertainty::Approximate512Consumed
    );
    // Incidence can consume the terminal before a later turn rejects the quad.
    let context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let reflex = Point3::new(3.into(), 1.into(), terminal_zero(Real::zero()));
    assert_eq!(
        convex_quad(&context, &p(0, 0), &p(4, 0), &p(4, 4), &reflex, 0, 0).unwrap_err(),
        hypermesh::HypermeshError::InvalidPolygon {
            reason: hypermesh::error::PolygonInputError::NonConvex,
            certainty: MeshCertainty::Approximate512Consumed,
        }
    );
    let separation = Real::from(2).powi_i64(-80).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for z in [separation.clone(), -separation.clone()] {
            assert_eq!(
                quad(policy, z).unwrap_err(),
                hypermesh::HypermeshError::InvalidPolygon {
                    reason: hypermesh::error::PolygonInputError::NonCoplanar,
                    certainty: MeshCertainty::Certified
                }
            );
        }
        assert_eq!(
            quad(policy, Real::zero()).unwrap().certainty,
            MeshCertainty::Certified
        );
    }
}

/// On the tilted support z=x+2y, both halves of two successive cuts have
/// independently known corners. The signed cofactor weight must be positive
/// for the raw projective splitter in either boundary traversal.
#[test]
fn clipped_tilted_quad_retains_finite_oriented_vertices() {
    let p = |x: i64, y: i64| Point3::new(x.into(), y.into(), (x + 2 * y).into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        let quad = convex_quad(&ctx, &p(0, 0), &p(4, 0), &p(4, 4), &p(0, 4), 0, 0).unwrap();
        assert_eq!(quad.certainty, MeshCertainty::Certified);
        for cycle in [&quad.value, &quad.value.inverted()] {
            let halves = clip_polygon(&ctx, cycle, &Plane::axis_aligned(0, 2.into())).unwrap();
            assert_eq!(
                (halves.value.side, halves.certainty),
                (ClipSide::Both, MeshCertainty::Certified)
            );
            for (half, x0, x1) in [(halves.value.left, 0, 2), (halves.value.right, 2, 4)] {
                let quarters =
                    clip_polygon(&ctx, &half, &Plane::axis_aligned(1, 2.into())).unwrap();
                assert_eq!(
                    (quarters.value.side, quarters.certainty),
                    (ClipSide::Both, MeshCertainty::Certified)
                );
                for (piece, y0, y1) in [(quarters.value.left, 0, 2), (quarters.value.right, 2, 4)] {
                    assert_eq!(piece.vertex_count(), 4);
                    let mut corners = vec![p(x0, y0), p(x0, y1), p(x1, y0), p(x1, y1)];
                    for i in 0..4 {
                        assert!(
                            piece.vertex(i).w.exact_rational_ref().unwrap()
                                > &hyperreal::Rational::zero()
                        );
                        let end = piece.vertex_point(&ctx, i).unwrap();
                        assert_eq!(end.certainty, MeshCertainty::Certified);
                        let index = corners.iter().position(|p| *p == end.value).unwrap();
                        corners.swap_remove(index);
                    }
                    assert!(corners.is_empty());
                }
            }
        }
    }
}

/// Reversing the boundary or moving its start cannot turn a reflex corner
/// or a crossed quadrilateral into a convex cycle.
#[test]
fn authored_quad_rejects_reflex_and_crossed_boundaries() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ctx = MeshContext::new(policy);
        for xy in [
            [(0, 0), (4, 0), (1, 1), (0, 4)],
            [(0, 0), (4, 4), (0, 4), (4, 0)],
        ] {
            let points = xy.map(|(x, y)| Point3::new(x.into(), y.into(), (x + 2 * y).into()));
            for step in [1, 3] {
                for first in 0..4 {
                    let [a, b, c, d] = [0, 1, 2, 3].map(|i| &points[(first + i * step) % 4]);
                    assert_eq!(
                        convex_quad(&ctx, a, b, c, d, 0, 0).unwrap_err(),
                        hypermesh::HypermeshError::InvalidPolygon {
                            reason: hypermesh::error::PolygonInputError::NonConvex,
                            certainty: MeshCertainty::Certified,
                        }
                    );
                }
            }
        }
    }
}

/// Two equal x coordinates can have different representations. A terminal
/// tie with zero while building a node must not hide the second triangle
/// from a query at its exact x coordinate.
#[test]
fn terminal_node_must_not_hide_an_entire_triangle() {
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    for sign in [-1, 1] {
        let delta = Real::from(sign) * Real::from(2).powi_i64(-2100).unwrap();
        let hidden = terminal_zero(Real::zero()) + &delta;
        let sources = [triangle(0.into()), triangle(hidden)];
        let built = ExactBvh::build(&approximate, &sources).unwrap();
        assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
        let other = ExactBvh::build(&strict, &[triangle(delta)]).unwrap().value;
        let query = &other.primitives()[0].bounds;
        let mut hits = Vec::new();
        let result = built
            .value
            .query_bounds(&approximate, query, |i| hits.push(i))
            .unwrap();
        assert_eq!(hits, [1]);
        assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
        for (a, b, pair) in [
            (&built.value, &other, (1, 0)),
            (&other, &built.value, (0, 1)),
        ] {
            let mut pairs = Vec::new();
            let answer = a
                .intersect_pairs(&approximate, b, |i, j| pairs.push((i, j)))
                .unwrap();
            assert_eq!(pairs, [pair]);
            assert_eq!(answer.certainty, MeshCertainty::Approximate512Consumed);
        }
    }
}

/// The third vertex reaches x = δ. The other two lie on x = 0.
/// Testing the selected zero-width box alone misses the contact at δ.
#[test]
fn terminal_primitive_must_not_hide_a_contact() {
    let approximate = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let delta = Real::from(2).powi_i64(-2100).unwrap();
    let points = [
        Point3::origin(),
        Point3::new(0.into(), 1.into(), 0.into()),
        Point3::new(terminal_zero(Real::zero()) + &delta, 0.into(), 1.into()),
    ];
    let polygon = convex_triangle(&approximate, &points[0], &points[1], &points[2], 0, 0)
        .unwrap()
        .value;
    for source in [polygon.clone(), polygon.inverted()] {
        let built = ExactBvh::build(&approximate, &[source]).unwrap();
        assert_eq!(built.certainty, MeshCertainty::Approximate512Consumed);
        let other = ExactBvh::build(&strict, &[triangle(delta.clone())])
            .unwrap()
            .value;
        let mut hits = Vec::new();
        let result = built
            .value
            .query_bounds(&approximate, &other.primitives()[0].bounds, |i| {
                hits.push(i)
            })
            .unwrap();
        assert_eq!(hits, [0]);
        assert_eq!(result.certainty, MeshCertainty::Approximate512Consumed);
        for (a, b) in [(&built.value, &other), (&other, &built.value)] {
            let mut pairs = Vec::new();
            let answer = a
                .intersect_pairs(&approximate, b, |i, j| pairs.push((i, j)))
                .unwrap();
            assert_eq!(pairs, [(0, 0)]);
            assert_eq!(answer.certainty, MeshCertainty::Approximate512Consumed);
        }
    }
}
