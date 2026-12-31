//! Check operation-local receipts on decided, unresolved and terminal predicates.
#![cfg(any(feature = "earcut", feature = "cdt", feature = "nd"))]

#[path = "../src/test_uncertainty.rs"]
/// Shared scalar fixture for a mathematically zero expression unresolved under strict policy.
mod test_uncertainty;

#[cfg(any(feature = "earcut", feature = "cdt"))]
use hypertri::Point2;
use hypertri::{Error, PredicatePolicy, Real, TriangulationCertainty, TriangulationContext};

/// Require a certified decision for every consumed predicate.
const STRICT: TriangulationContext = TriangulationContext::new(PredicatePolicy::STRICT);
/// Permit a 512-bit terminal decision and check its receipt when consumed.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Pair the rational three with an equivalent expression that needs the terminal equality path.
fn terminal_equality() -> (Real, Real) {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    (
        Real::from(3)
            + test_uncertainty::terminal_zero(
                (&sine * &sine + &cosine * &cosine + Real::from(2)) - Real::from(3),
            ),
        Real::from(3),
    )
}

#[cfg(feature = "earcut")]
#[test]
/// Approximate closure equality in ear clipping must qualify the triangle buffer.
fn earcut_reports_terminal_policy_consumption() {
    let (left, right) = terminal_equality();
    let vertices = vec![
        Point2::new(left.clone(), Real::zero()),
        Point2::new(&left + &Real::one(), Real::zero()),
        Point2::new(&left + &Real::one(), Real::one()),
        Point2::new(left, Real::one()),
        Point2::new(right, Real::zero()),
    ];

    assert!(matches!(
        hypertri::earcut(&STRICT, &vertices, &[]),
        Err(Error::PredicateUndecided { .. })
    ));
    let outcome = hypertri::earcut(&APPROX, &vertices, &[]).unwrap();
    assert_eq!(outcome.value.len(), 6);
    assert_eq!(
        outcome.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

/// Only the closing-point equality needs the approximate terminal. The subsequent
/// all-rational constrained hull and face selection must keep that qualification.
#[cfg(all(feature = "runtime-select", feature = "cdt"))]
#[test]
fn runtime_cdt_preserves_the_ring_opening_receipt() {
    let (symbolic, rational) = terminal_equality();
    let points = [
        Point2::new(rational, Real::zero()),
        Point2::new(Real::from(4), Real::zero()),
        Point2::new(Real::from(3), Real::one()),
        Point2::new(symbolic, Real::zero()),
    ];
    let options = hypertri::TriangulationOptions {
        algorithm: hypertri::PolygonTriangulationAlgorithm::ConstrainedDelaunay,
        ..Default::default()
    };
    assert!(matches!(
        hypertri::runtime::triangulate_polygon_points(&STRICT, &points, &[], options),
        Err(Error::PredicateUndecided {
            predicate: "point2_equal",
            refinement: Some(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided,
            })
        })
    ));
    let result =
        hypertri::runtime::triangulate_polygon_points(&APPROX, &points, &[], options).unwrap();
    let mut indices = result.value;
    indices.sort_unstable();
    assert_eq!(indices, [0, 1, 2]);
    assert_eq!(
        result.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

#[cfg(feature = "cdt")]
#[test]
/// Approximate collinearity qualifies even an empty planar triangulation.
fn delaunay_reports_terminal_policy_consumption() {
    let (left, right) = terminal_equality();
    let points = vec![
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::one()),
        Point2::new(left, right),
    ];

    assert!(matches!(
        hypertri::cdt::delaunay(&STRICT, &points),
        Err(Error::PredicateUndecided { .. })
    ));
    let outcome = hypertri::cdt::delaunay(&APPROX, &points).unwrap();
    assert!(outcome.value.triangles().is_empty());
    assert_eq!(
        outcome.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

/// Three sites lie on y = x and the fourth needs a terminal equality.
/// A four-site empty result must retain that decision in each schedule.
#[cfg(feature = "cdt")]
#[test]
fn collinear_quad_keeps_terminal_certainty() {
    let (left, right) = terminal_equality();
    let points = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::one()),
        Point2::new(Real::from(2), Real::from(2)),
        Point2::new(left, right),
    ];
    for build in [hypertri::cdt::delaunay, hypertri::cdt::delaunay_spatial] {
        assert!(matches!(
            build(&STRICT, &points),
            Err(Error::PredicateUndecided { .. })
        ));
        let outcome = build(&APPROX, &points).unwrap();
        assert_eq!(outcome.value.points(), points);
        assert!(outcome.value.triangles().is_empty());
        assert_eq!(
            outcome.certainty,
            TriangulationCertainty::Approximate512Consumed
        );
    }
}

#[cfg(feature = "cdt")]
#[test]
/// Check the qualification of a successful topology-only PSLG construction.
fn constrained_topology_reports_terminal_policy_consumption() {
    let (left, right) = terminal_equality();
    let points = vec![
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::one(), Real::one()),
        Point2::new(left, right),
        Point2::new(Real::zero(), Real::one()),
    ];

    assert!(matches!(
        hypertri::cdt::constrained_triangulation_convex_hull(&STRICT, &points, &[]),
        Err(Error::PredicateUndecided { .. })
    ));
    let outcome =
        hypertri::cdt::constrained_triangulation_convex_hull(&APPROX, &points, &[]).unwrap();
    assert_eq!(outcome.value.len(), 2);
    assert_eq!(
        outcome.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

#[cfg(feature = "nd")]
#[test]
/// Retain the terminal decision for a degenerate two-dimensional oracle input.
fn nd_oracle_reports_terminal_policy_consumption() {
    let (left, right) = terminal_equality();
    let points = vec![
        hypertri::PointD::new(vec![Real::zero(), Real::zero()]),
        hypertri::PointD::new(vec![Real::one(), Real::one()]),
        hypertri::PointD::new(vec![left, right]),
    ];

    assert!(matches!(
        hypertri::nd::delaunay_complex(&STRICT, &points),
        Err(Error::PredicateUndecided { .. })
    ));
    let outcome = hypertri::nd::delaunay_complex(&APPROX, &points).unwrap();
    assert!(outcome.value.cells().is_empty());
    assert_eq!(
        outcome.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

/// A non-dyadic base and a height beyond i128 require the certified
/// rational orientation filter. The exact triangle survives stop and retry.
#[cfg(feature = "cdt")]
#[test]
fn hull_with_attached_signal() {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    let stop = Arc::new(AtomicBool::new(false));
    let mut third = Real::from(hyperreal::Rational::fraction(1, 3).unwrap());
    third.abort(stop.clone());
    let triangle = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(third, Real::zero()),
        Point2::new(Real::zero(), Real::from(u128::MAX)),
    ];
    for (cancelled, context) in [(false, STRICT), (true, APPROX), (false, STRICT)] {
        stop.store(cancelled, Ordering::Relaxed);
        let hull =
            hypertri::cdt::constrained_triangulation_convex_hull(&context, &triangle, &[]).unwrap();
        assert_eq!(hull.value, [[0, 1, 2]]);
        assert_eq!(hull.certainty, TriangulationCertainty::Certified);
    }
}

#[test]
/// Integer triangle fixtures remain certified under either policy in the compiled algorithms.
fn exact_rational_work_stays_certified_under_both_policies() {
    let contexts = [STRICT, APPROX];
    for context in contexts {
        #[cfg(feature = "earcut")]
        {
            let triangle = [
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
                Point2::new(Real::zero(), Real::one()),
            ];
            assert_eq!(
                hypertri::earcut(&context, &triangle, &[])
                    .unwrap()
                    .certainty,
                TriangulationCertainty::Certified
            );
        }

        #[cfg(feature = "cdt")]
        {
            let triangle = [
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
                Point2::new(Real::zero(), Real::one()),
            ];
            assert_eq!(
                hypertri::cdt::delaunay(&context, &triangle)
                    .unwrap()
                    .certainty,
                TriangulationCertainty::Certified
            );
            assert_eq!(
                hypertri::cdt::constrained_triangulation_convex_hull(&context, &triangle, &[])
                    .unwrap()
                    .certainty,
                TriangulationCertainty::Certified
            );
        }

        #[cfg(feature = "nd")]
        {
            let triangle = [
                hypertri::PointD::new(vec![Real::zero(), Real::zero()]),
                hypertri::PointD::new(vec![Real::one(), Real::zero()]),
                hypertri::PointD::new(vec![Real::zero(), Real::one()]),
            ];
            assert_eq!(
                hypertri::nd::delaunay_complex(&context, &triangle)
                    .unwrap()
                    .certainty,
                TriangulationCertainty::Certified
            );
        }
    }
}

/// The four sites lie on a circle of radius five. Only the circle test needs
/// the terminal approximation for the symbolic abscissa equal to three.
#[cfg(all(feature = "cdt", feature = "earcut"))]
#[test]
fn closed_polygon_legalization_carries_its_circle_receipt() {
    let (three, _) = terminal_equality();
    let points = [
        Point2::new(Real::from(5), Real::zero()),
        Point2::new(three, Real::from(4)),
        Point2::new(Real::from(-4), Real::from(3)),
        Point2::new(Real::from(-3), Real::from(-4)),
    ];
    let ring = [0, 1, 2, 3].map(|i| hypertri::Constraint::new(i, (i + 1) % 4));
    let strict = hypertri::cdt::constrained_delaunay(&STRICT, &points, &ring);
    assert!(
        matches!(
            strict,
            Err(Error::PredicateUndecided {
                predicate: "incircle2",
                refinement: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided,
                })
            })
        ),
        "{strict:?}"
    );
    let outcome = hypertri::cdt::constrained_delaunay(&APPROX, &points, &ring).unwrap();
    assert_eq!(outcome.value.triangles().len(), 2);
    assert_eq!(
        outcome.certainty,
        TriangulationCertainty::Approximate512Consumed
    );
}

/// Return to strict policy after a terminal comparison on the same sites.
/// No qualified equality may become a certificate on the second strict run.
#[cfg(feature = "cdt")]
const ORDER_POLICIES: [(&TriangulationContext, TriangulationCertainty); 3] = [
    (&STRICT, TriangulationCertainty::Certified),
    (&APPROX, TriangulationCertainty::Approximate512Consumed),
    (&STRICT, TriangulationCertainty::Certified),
];

/// Separate holes can have the same leftmost x coordinate without
/// touching. A scheduling tie should not prevent strict triangulation.
#[cfg(feature = "cdt")]
#[test]
fn symbolic_hole_order() {
    use std::collections::BTreeSet;
    let sites = [
        [-11, -12],
        [17, -12],
        [17, 19],
        [-11, 19],
        [3, -7],
        [5, -3],
        [9, -6],
        [3, 4],
        [6, 11],
        [11, 5],
    ];
    let mut points = sites.map(|[x, y]| Point2::new(Real::from(x), Real::from(y)));
    points[4].x = terminal_equality().0;
    let next = [1, 2, 3, 0, 5, 6, 4, 8, 9, 7];
    let mut constraints = next
        .into_iter()
        .enumerate()
        .map(|(i, j)| hypertri::Constraint::new(i, j))
        .collect::<Vec<_>>();
    for _ in 0..2 {
        for (context, expected) in ORDER_POLICIES {
            let result =
                hypertri::cdt::constrained_delaunay(context, &points, &constraints).unwrap();
            assert_eq!(result.certainty, expected);
            let mesh = result.value;
            assert_eq!(mesh.constraints(), constraints);
            assert_eq!(mesh.constraint_edges().len(), constraints.len());
            for edge in &constraints {
                assert!(
                    mesh.constraint_edges()
                        .iter()
                        .any(|e| e == edge || (e.from == edge.to && e.to == edge.from))
                );
            }
            let holes = cfg!(feature = "earcut");
            assert_eq!(mesh.triangles().len(), if holes { 12 } else { 14 });
            // The sine identity gives the integer coordinates above. A positive
            // tiling cancels every directed edge except the oriented boundary.
            let mut edges = BTreeSet::new();
            for &[a, b, c] in mesh.triangles() {
                let [x, y] = sites[a];
                let [u, v] = sites[b];
                let [s, t] = sites[c];
                assert!((u - x) * (t - y) > (v - y) * (s - x));
                for pair in [(a, b), (b, c), (c, a)] {
                    assert!(edges.insert(pair));
                }
            }
            for (i, j) in next
                .into_iter()
                .enumerate()
                .take(if holes { 10 } else { 4 })
            {
                assert!(edges.remove(&(i, j)));
            }
            assert!(edges.iter().all(|&(a, b)| edges.contains(&(b, a))));
            mesh.validate_unconstrained_edges_are_delaunay(&STRICT)
                .unwrap();
        }
        constraints[4..].rotate_left(3);
    }
}

/// A constraint whose x order cannot be proved is still ordered by
/// the strictly increasing y coordinates of its incident sites.
#[cfg(feature = "cdt")]
#[test]
fn symbolic_segment_order() {
    let (x, three) = terminal_equality();
    let points = [
        Point2::new(x, Real::from(5)),
        Point2::new(three, Real::zero()),
        Point2::new(Real::from(9), Real::from(2)),
    ];
    for constraint in [
        hypertri::Constraint::new(0, 1),
        hypertri::Constraint::new(1, 0),
    ] {
        for (context, expected) in ORDER_POLICIES {
            let result =
                hypertri::cdt::constrained_delaunay(context, &points, &[constraint]).unwrap();
            assert_eq!(result.certainty, expected);
            let mesh = result.value;
            assert_eq!(mesh.constraints(), [constraint]);
            assert_eq!(mesh.constraint_edges(), [hypertri::Constraint::new(1, 0)]);
            assert_eq!(mesh.triangles().len(), 1);
            assert!(matches!(
                mesh.triangles()[0],
                [0, 1, 2] | [1, 2, 0] | [2, 0, 1]
            ));
            assert_eq!(
                mesh.validate_unconstrained_edges_are_delaunay(&STRICT)
                    .unwrap()
                    .certainty,
                TriangulationCertainty::Certified
            );
        }
    }
}

/// An exact midpoint splits a segment into two consecutive protected edges.
#[cfg(feature = "cdt")]
#[test]
fn symbolic_midpoint_order() {
    let (x, three) = terminal_equality();
    let midpoint = (&x + &three) / Real::from(2);
    let points = [
        Point2::new(x, Real::from(6)),
        Point2::new(three, Real::zero()),
        Point2::new(Real::from(9), Real::from(2)),
        Point2::new(midpoint.unwrap(), Real::from(3)),
    ];
    let original = [hypertri::Constraint::new(0, 1)];
    let result = hypertri::cdt::constrained_delaunay(&STRICT, &points, &original).unwrap();
    assert_eq!(result.certainty, TriangulationCertainty::Certified);
    let mesh = result.value;
    assert_eq!(mesh.constraints(), original);
    assert_eq!(mesh.triangles().len(), 2);
    assert_eq!(
        mesh.constraint_edges(),
        [
            hypertri::Constraint::new(1, 3),
            hypertri::Constraint::new(3, 0)
        ]
    );
    mesh.validate_unconstrained_edges_are_delaunay(&STRICT)
        .unwrap();
}
