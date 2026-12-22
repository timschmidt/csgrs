//! Exact integer fixtures for constraint corridors with repeated sites.
//! The small cases pin every greedy face. Larger cases preserve the
//! original point order and constraints, including the traversal that
//! exposed each failure. A lattice index encodes x + 9y.

use super::*;

/// A walk 0–7–3–7–0 doubles back along a straight line. Erasing
/// vertex 7 first loses the protected edge 7–3 before the tip is
/// reached. Require all nine greedily selected faces independently
/// of constraint order, traversal and policy.
#[test]
fn nested_collinear_spike_preserves_both_endpoints() {
    let points = [
        p(0, 0),
        p(2, 3),
        p(8, 7),
        p(4, 4),
        p(7, 8),
        p(8, 5),
        p(0, 6),
        p(3, 3),
    ];
    let expected = [
        [0, 1, 6],
        [0, 1, 7],
        [0, 5, 7],
        [1, 3, 6],
        [1, 3, 7],
        [2, 4, 6],
        [2, 5, 6],
        [3, 5, 6],
        [3, 5, 7],
    ];
    check_corridor_faces(points, (7, 3), (6, 5), expected);
}

/// Site 0 occurs twice in 6–0–4–2–0–6. Pruning only its first
/// occurrence spans 6–4 across 0, losing one face despite retaining
/// the protected edge 4–2 and all eight sites.
#[test]
fn repeated_collinear_site_keeps_each_incidence() {
    check_corridor_faces(
        [
            p(1, 2),
            p(8, 8),
            p(3, 5),
            p(3, 6),
            p(4, 5),
            p(2, 5),
            p(0, 1),
            p(6, 6),
        ],
        (4, 2),
        (7, 5),
        [
            [0, 2, 4],
            [0, 2, 5],
            [0, 4, 7],
            [0, 5, 6],
            [0, 6, 7],
            [1, 3, 5],
            [1, 5, 7],
            [2, 4, 7],
            [2, 5, 7],
        ],
    );
}

/// Check the complete greedy face set and oriented topology with
/// either constraint first and both endpoint orders under each policy.
fn check_corridor_faces(
    points: [Point2; 8],
    (a, b): (usize, usize),
    (c, d): (usize, usize),
    expected: [Triangle; 9],
) {
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let context = TriangulationContext::new(policy);
        for protected in [Constraint::new(a, b), Constraint::new(b, a)] {
            for target in [Constraint::new(c, d), Constraint::new(d, c)] {
                for edges in [[protected, target], [target, protected]] {
                    let result = crate::cdt::constrained_triangulation_convex_hull(
                        &context, &points, &edges,
                    )
                    .unwrap();
                    assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
                    let mut triangles = result.value;
                    crate::cdt_validate::validate_constrained_convex_hull_topology(
                        &PredicateEvaluator::new(&context),
                        &points,
                        &edges,
                        &triangles,
                    )
                    .unwrap();
                    for t in &mut triangles {
                        t.sort_unstable();
                    }
                    triangles.sort_unstable();
                    assert_eq!(triangles, expected);
                }
            }
        }
    }
}

/// Keep all 64 sites of the seeded lattice failure in source order.
/// Row-major indices encode x + 9y. Segment 41–39 must preserve
/// 42–24 in a nested backtrack through 5–42–24–42–5.
#[test]
fn lattice_corridor_preserves_all_eighteen_constraints() {
    let sites = [
        42, 22, 62, 76, 0, 20, 56, 7, 3, 72, 60, 74, 61, 38, 29, 77, 24, 8, 18, 71, 47, 44, 69, 21,
        40, 78, 28, 79, 15, 45, 67, 33, 63, 36, 32, 13, 52, 27, 23, 53, 2, 54, 30, 64, 41, 50, 31,
        10, 73, 5, 35, 14, 57, 55, 75, 68, 65, 59, 11, 37, 12, 46, 16, 70,
    ];
    let edges = [
        (19, 2),
        (62, 0),
        (49, 7),
        (38, 16),
        (48, 41),
        (21, 0),
        (42, 24),
        (55, 10),
        (53, 43),
        (35, 18),
        (37, 5),
        (57, 43),
        (30, 10),
        (28, 7),
        (41, 39),
        (49, 24),
        (19, 11),
        (39, 33),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    check_lattice_corridor(sites, &edges, 25, (42, 24));
}

/// Preserve the 25 constraints of the original 64-site failure.
/// Recovering 60–59 used to remove one visit to site 6 from the
/// boundary around 36–21, leaving 23 replacement faces for 24 slots.
#[test]
fn lattice_corridor_keeps_the_face_at_a_repeated_site() {
    let sites = [
        78, 22, 20, 52, 14, 21, 19, 62, 42, 61, 7, 2, 6, 12, 77, 63, 72, 75, 67, 80, 11, 48, 55, 1,
        28, 29, 46, 25, 79, 65, 54, 18, 44, 58, 57, 30, 49, 10, 53, 3, 56, 68, 17, 36, 41, 39, 8,
        76, 5, 27, 47, 50, 59, 9, 51, 40, 15, 13, 66, 60, 64, 23, 31, 70,
    ];
    let edges = [
        (17, 15),
        (24, 6),
        (13, 12),
        (36, 21),
        (20, 11),
        (60, 59),
        (46, 27),
        (56, 19),
        (27, 19),
        (52, 33),
        (55, 54),
        (19, 3),
        (43, 35),
        (55, 51),
        (14, 0),
        (57, 13),
        (19, 12),
        (59, 50),
        (59, 29),
        (62, 3),
        (39, 11),
        (43, 34),
        (57, 21),
        (54, 19),
        (29, 17),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    check_lattice_corridor(sites, &edges, 24, (36, 21));
}

/// Recover 15 lattice constraints and preserve all protected edges.
#[test]
fn lattice_corridor_with_25_sites_and_15_constraints() {
    let sites = [
        8, 80, 79, 24, 61, 74, 40, 73, 77, 62, 35, 53, 52, 59, 1, 20, 42, 25, 31, 37, 2, 47, 15,
        58, 49,
    ];
    let edges = [
        (16, 18),
        (6, 11),
        (11, 20),
        (17, 22),
        (4, 8),
        (23, 24),
        (1, 4),
        (2, 8),
        (7, 13),
        (12, 13),
        (1, 9),
        (19, 24),
        (12, 19),
        (6, 20),
        (0, 20),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    check_lattice_corridor(sites, &edges, 12, (16, 18));
}

/// Recover 21 lattice constraints and preserve all protected edges.
#[test]
fn lattice_corridor_with_42_sites_and_21_constraints() {
    let sites = [
        2, 53, 70, 43, 6, 18, 3, 21, 31, 61, 4, 71, 74, 28, 12, 77, 66, 47, 41, 8, 16, 17, 38, 76,
        69, 72, 24, 60, 78, 45, 50, 37, 22, 39, 23, 49, 20, 51, 46, 27, 80, 40,
    ];
    let edges = [
        (27, 18),
        (28, 15),
        (38, 22),
        (27, 10),
        (36, 7),
        (38, 17),
        (29, 28),
        (10, 6),
        (29, 15),
        (26, 10),
        (39, 22),
        (11, 1),
        (21, 4),
        (40, 9),
        (22, 17),
        (27, 14),
        (34, 26),
        (4, 1),
        (34, 27),
        (26, 11),
        (24, 0),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    check_lattice_corridor(sites, &edges, 17, (27, 18));
}

/// Recover 21 lattice constraints and preserve the triangle count.
#[test]
fn lattice_corridor_with_64_sites_and_21_constraints() {
    let sites = [
        16, 32, 27, 43, 68, 80, 64, 12, 5, 4, 9, 30, 57, 33, 55, 51, 2, 47, 18, 28, 25, 56, 7, 14,
        73, 45, 20, 53, 31, 79, 1, 74, 24, 63, 6, 72, 21, 50, 62, 65, 71, 75, 11, 29, 41, 39, 35,
        17, 3, 61, 54, 49, 60, 66, 78, 38, 67, 23, 13, 59, 0, 44, 26, 15,
    ];
    let edges = [
        (13, 8),
        (39, 24),
        (55, 43),
        (29, 5),
        (40, 9),
        (59, 40),
        (58, 9),
        (20, 0),
        (25, 6),
        (58, 1),
        (9, 2),
        (19, 17),
        (56, 37),
        (18, 16),
        (58, 40),
        (40, 3),
        (56, 53),
        (49, 11),
        (31, 11),
        (38, 22),
        (54, 41),
    ]
    .map(|(a, b)| Constraint::new(a, b));
    check_lattice_corridor(sites, &edges, 28, (13, 8));
}

/// Decode row-major lattice sites and check Euler's count, including
/// collinear hull sites, both owners of the interior chord, and the
/// same certified topology after reversing the constraint sequence.
fn check_lattice_corridor<const N: usize>(
    sites: [i64; N],
    edges: &[Constraint],
    hull_sites: usize,
    (a, b): (usize, usize),
) {
    let points = sites.map(|i| p(i % 9, i / 9));
    let reversed: Vec<_> = edges
        .iter()
        .rev()
        .map(|e| Constraint::new(e.to, e.from))
        .collect();
    let mut canonical = None;
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let context = TriangulationContext::new(policy);
        for constraints in [edges, &reversed] {
            let result =
                crate::cdt::constrained_triangulation_convex_hull(&context, &points, constraints)
                    .unwrap();
            assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
            let mut faces = result.value;
            assert_eq!(faces.len(), 2 * N - 2 - hull_sites);
            for edge in edges {
                assert!(triangulation_has_edge(
                    &faces,
                    EdgeKey::new(edge.from, edge.to)
                ));
            }
            assert_eq!(
                faces
                    .iter()
                    .filter(|face| face.contains(&a) && face.contains(&b))
                    .count(),
                2
            );
            crate::cdt_validate::validate_constrained_convex_hull_topology(
                &PredicateEvaluator::new(&context),
                &points,
                edges,
                &faces,
            )
            .unwrap();
            for face in &mut faces {
                face.sort_unstable();
            }
            faces.sort_unstable();
            assert_eq!(canonical.get_or_insert_with(|| faces.clone()), &faces);
        }
    }
}
