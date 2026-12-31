//! Optional insertion decisions on exact sites. The sine addition
//! identity contributes zero to one coordinate. Strict predicates
//! cannot in general prove that identity by expanding the determinant.

use super::*;
use crate::TriangulationCertainty::{Approximate512Consumed, Certified};
use hyperlimit::PredicatePolicy;

/// Both schedules must preserve the input sites and return exactly the
/// positively oriented triples whose open disks contain no other site.
/// Repeat after a permissive construction to check receipt isolation.
fn check_spatial_sites(points: &[Point2], expected: &[Triangle]) {
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let context = TriangulationContext::new(policy);
        for build in [delaunay, delaunay_spatial] {
            let result = build(&context, points).unwrap();
            if policy == PredicatePolicy::STRICT {
                assert_eq!(result.certainty, Certified);
            }
            let mesh = result.value;
            assert_eq!(mesh.points(), points);
            let mut faces = mesh.triangles().to_vec();
            for face in &mut faces {
                assert_eq!(
                    hyperlimit::orient2(
                        &points[face[0]],
                        &points[face[1]],
                        &points[face[2]],
                        PredicatePolicy::STRICT
                    )
                    .value(),
                    Some(hyperlimit::Sign::Positive)
                );
                face.sort_unstable();
            }
            faces.sort_unstable();
            assert_eq!(faces, expected);
            let checked = mesh.validate(&context).unwrap();
            if policy == PredicatePolicy::STRICT {
                assert_eq!(checked.certainty, Certified);
            }
        }
    }
}

/// Two interior x coordinates agree. Their relative order affects
/// median selection alone. The qualified comparison stays visible.
#[test]
fn spatial_round_without_a_median_comparison() {
    let mut points = [p(0, 0), p(10, 1), p(4, 8), p(4, 2), p(-1, 6)];
    points[3].x = Real::from(4) + crate::test_uncertainty::terminal_zero(Real::zero());
    check_spatial_sites(&points, &[[0, 1, 3], [0, 3, 4], [1, 2, 3], [2, 3, 4]]);
    assert_eq!(
        delaunay_spatial(&APPROX, &points).unwrap().certainty,
        Approximate512Consumed
    );
}

/// Two sites can both lie on the left support even when the
/// operation cannot decide which one minimizes x.
#[test]
fn spatial_extremum_needs_only_an_enclosure() {
    let mut points = [p(0, 0), p(10, 1), p(4, 8), p(0, 7), p(6, 3)];
    points[3].x = crate::test_uncertainty::terminal_zero(Real::zero());
    check_spatial_sites(&points, &[[0, 1, 4], [0, 3, 4], [1, 2, 4], [2, 3, 4]]);
}

/// The exact bounding box is square. Enclosing it needs no proof
/// of which of the two spans is longer.
#[test]
fn spatial_seed_without_a_span_comparison() {
    let mut points = [p(0, 0), p(10, 1), p(4, 10), p(5, 3), p(1, 8)];
    points[2].y = Real::from(10) + crate::test_uncertainty::terminal_zero(Real::zero());
    check_spatial_sites(&points, &[[0, 1, 3], [0, 3, 4], [1, 2, 3], [2, 3, 4]]);
}

/// A walk can meet an undecidable turn on the diagonal extension.
/// The disk tests still decide the cavity. Mesh validation needs
/// only the strict separation witnessed by other sides.
#[test]
fn spatial_location_without_an_extension_turn() {
    let mut points = [p(0, 1), p(11, 0), p(1, 12), p(2, 2), p(3, 3), p(4, 4)];
    points[3].x = Real::from(2) + crate::test_uncertainty::terminal_zero(Real::zero());
    check_spatial_sites(
        &points,
        &[
            [0, 1, 3],
            [0, 2, 4],
            [0, 3, 4],
            [1, 2, 5],
            [1, 3, 4],
            [1, 4, 5],
            [2, 4, 5],
        ],
    );
}

/// Only the first of two hash rounds has an unresolved pivot comparison.
/// Restore its full caller order and keep the second round spatial.
#[test]
fn unresolved_pivot_preserves_round_membership() {
    let strict = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&strict);
    let mut points = (0..48).map(|i| p((17 * i) % 53, i)).collect::<Vec<_>>();
    let (mut first, mut second): (Vec<_>, Vec<_>) =
        (0..points.len()).partition(|&i| splitmix64(i as u64) & 1 == 0);
    let pivot = first[first.len() / 2];
    let candidate = first[first.len() - 2];
    points[candidate].x = &points[pivot].x + crate::test_uncertainty::terminal_zero(Real::zero());
    let mut partial = first.clone();
    assert!(matches!(
        spatial_median_order(&evaluator, &points, &mut partial, false),
        Err(Error::PredicateUndecided { .. })
    ));
    assert_ne!(first, partial);
    spatial_median_order(&evaluator, &points, &mut second, false).unwrap();
    assert!(!second.is_sorted());
    first.extend(second);
    assert_eq!(brio_insertion_order(&evaluator, &points).unwrap(), first);
}

/// The last face starts with an edge on x = 4. Query 5 lies below
/// that edge, strictly inside face 0–1–3. The topology-only caller
/// must classify the containing face before committing its split.
#[test]
fn topology_scan_finds_an_independent_interior_witness() {
    let strict = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&strict);
    let mut points = [p(0, 0), p(10, 1), p(4, 8), p(4, 2), p(-1, 6), p(4, 1)];
    points[5].x = Real::from(4) + crate::test_uncertainty::terminal_zero(Real::zero());
    let mut faces = vec![[1, 2, 3], [0, 1, 3], [0, 3, 4], [3, 2, 4]];
    assert!(matches!(
        evaluator.orient2(&points[3], &points[2], &points[5]),
        Err(Error::PredicateUndecided { .. })
    ));
    insert_topology_point(&evaluator, &points, &mut faces, 5, &mut None).unwrap();
    assert_eq!(
        faces,
        [
            [1, 2, 3],
            [0, 1, 5],
            [0, 3, 4],
            [3, 2, 4],
            [1, 3, 5],
            [3, 0, 5]
        ]
    );
    assert_eq!(evaluator.finish(()).certainty, Certified);
    let record = ConstrainedTriangulation::from_parts(points.to_vec(), vec![], faces);
    assert_eq!(record.validate(&strict).unwrap().certainty, Certified);
}

/// A disputed in-circle sign on the first four cocircular sites
/// still blocks strict insertion after a permissive attempt.
#[test]
fn independent_location_does_not_decide_a_cocircular_cavity() {
    let mut points = [p(0, 0), p(4, 0), p(4, 4), p(0, 4), p(10, 2)];
    points[3].y = Real::from(4) + crate::test_uncertainty::terminal_zero(Real::zero());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = delaunay(&TriangulationContext::new(policy), &points);
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(
                    result,
                    Err(Error::PredicateUndecided {
                        predicate: "incircle2",
                        ..
                    })
                ),
                "{result:?}"
            );
        } else {
            assert_eq!(result.unwrap().certainty, Approximate512Consumed);
        }
    }
}

/// An interrupted computable coordinate supplies no enclosing interval.
/// Preserve the original comparison error, then retry on the same sites.
#[test]
fn interrupted_extremum_does_not_supply_a_seed() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let strict = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&strict);
    let stop = Arc::new(AtomicBool::new(true));
    let mut points = [p(0, 0), p(10, 1), p(4, 8), p(0, 7), p(6, 3)];
    points[3].x = crate::test_uncertainty::terminal_zero(Real::zero());
    points[3].x.abort(stop.clone());
    assert!(Bounds::enclose(&points).is_none());
    let error = Bounds::from_points(&evaluator, &points).unwrap_err();
    assert!(error.is_deferrable_predicate());
    assert_eq!(
        super_triangle(&evaluator, &points, &Real::from(64)).unwrap_err(),
        error
    );
    stop.store(false, Ordering::Relaxed);
    let seed = super_triangle(&evaluator, &points, &Real::from(64)).unwrap();
    for point in &points {
        assert_eq!(
            evaluator
                .classify_point_triangle(&seed[0], &seed[1], &seed[2], point)
                .unwrap(),
            TriangleLocation::Inside
        );
    }
    assert_eq!(evaluator.finish(()).certainty, Certified);
}
