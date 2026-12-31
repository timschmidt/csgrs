//! Constraint recovery with a symbolic zero on an otherwise integral
//! diagonal. Only strict turns, protected edges and incidence may
//! justify a certified choice when collinearity is undecided.

use super::*;
use crate::TriangulationCertainty;
use hyperlimit::PredicatePolicy;

/// The diagonal sites are exactly (2,2), (3,3) and (4,4).
/// The sine addition identity is outside the strict normal form.
/// The chain has two faces per link, plus one face at each hull
/// edge. Check all seven triples in both constraint directions.
fn check_symbolic_corridor(a: usize, b: usize) {
    let mut points = [p(0, 1), p(11, 0), p(1, 12), p(2, 2), p(3, 3), p(4, 4)];
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    let expected = [
        [0, 1, 3],
        [0, 2, 5],
        [0, 3, 4],
        [0, 4, 5],
        [1, 2, 5],
        [1, 3, 4],
        [1, 4, 5],
    ];
    for site in 3..=5 {
        let x = points[site].x.clone();
        points[site].x = &x + &zero;
        for (from, to) in [(a, b), (b, a)] {
            let edge = Constraint::new(from, to);
            for policy in [
                PredicatePolicy::STRICT,
                PredicatePolicy::APPROXIMATE_512,
                PredicatePolicy::STRICT,
            ] {
                let context = TriangulationContext::new(policy);
                let result =
                    crate::cdt::constrained_triangulation_convex_hull(&context, &points, &[edge])
                        .unwrap();
                assert_eq!(
                    result.certainty,
                    if policy == PredicatePolicy::STRICT {
                        TriangulationCertainty::Certified
                    } else {
                        TriangulationCertainty::Approximate512Consumed
                    }
                );
                let mut faces = result.value;
                assert_eq!(
                    faces
                        .iter()
                        .filter(|t| t.contains(&a) && t.contains(&b))
                        .count(),
                    2
                );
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
            }
        }
        points[site].x = x;
    }
}

/// A turn on an extension is unnecessary when the second line
/// independently excludes a proper crossing.
#[test]
fn symbolic_corridor_separation() {
    check_symbolic_corridor(3, 4);
}

/// Recover the chord through a corridor with a straight boundary.
/// Each retained vertex can participate in proved positive faces.
#[test]
fn symbolic_corridor_clipping() {
    check_symbolic_corridor(0, 5);
}

/// The same undecided endpoint turn can be irrelevant outside the
/// target but essential when the other segment straddles its line.
#[test]
fn symbolic_corridor_requires_a_separation_witness() {
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    let points = [
        p(0, 0),
        p(2, 2),
        Point2::new(Real::from(3) + &zero, 3.into()),
        p(1, 0),
        Point2::new(Real::one() + &zero, 1.into()),
    ];
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&context);
    let crossing = |i| {
        edge_proper_crossing_sides(
            &evaluator,
            &points,
            EdgeKey::new(i, 3),
            Constraint::new(0, 1),
            None,
        )
    };
    assert_eq!(crossing(2), Ok(None));
    assert!(matches!(
        crossing(4),
        Err(Error::PredicateUndecided {
            predicate: "orient2",
            ..
        })
    ));
}

/// A missing proof of the last face is still a refusal. A collinear
/// triple cannot be promoted to a triangle by skipping its turn.
#[test]
fn final_turn_is_required() {
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&context);
    let points = [
        p(0, 0),
        Point2::new(
            Real::one() + crate::test_uncertainty::terminal_zero(Real::zero()),
            1.into(),
        ),
        p(2, 2),
    ];
    let mut triangles = Vec::new();
    assert!(matches!(
        triangulate_cavity_side(
            &evaluator,
            &points,
            vec![0, 1, 2],
            Sign::Positive,
            &[],
            &mut triangles
        ),
        Err(Error::PredicateUndecided {
            predicate: "orient2",
            ..
        })
    ));
    assert!(triangles.is_empty());
}

/// A storage refusal takes precedence over a previously deferred mathematical decision.
#[test]
fn candidate_storage_refusal_stops_search() {
    use hyperlimit::{Escalation, PredicateOutcome, RefinementNeed};
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let evaluator = PredicateEvaluator::new(&context);
    let error = |need| {
        evaluator.decide(
            PredicateOutcome::<()>::unknown(need, Escalation::Undecided),
            "turn",
        )
    };
    let mut saved = None;
    assert_eq!(
        candidate_decision(error(RefinementNeed::RealRefinement), &mut saved),
        Ok(None)
    );
    assert_eq!(
        candidate_decision(error(RefinementNeed::StorageUnavailable), &mut saved),
        Err(error(RefinementNeed::StorageUnavailable).unwrap_err())
    );
    assert_eq!(saved, error(RefinementNeed::RealRefinement).err());
}
