//! Distinguish conjunctions with independent counterexamples from required ties.
use super::*;
use crate::TriangulationCertainty::{Approximate512Consumed, Certified};

/// Require certified signs even after warming the same expressions with a permissive policy.
const STRICT: TriangulationContext = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);

/// Preserve the failing predicate and its requested next stage when no witness exists.
fn unresolved(predicate: &'static str) -> Error {
    Error::PredicateUndecided {
        predicate,
        refinement: Some(PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        }),
    }
}

/// The last coordinate distinguishes the sites even when the first comparison stalls.
#[test]
fn distinct_sites_survive_rebuild_and_validation() {
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    let sites = [
        p(&[0, 0]),
        PointD::new(vec![zero.clone(), Real::from(3)]),
        p(&[4, 1]),
    ];
    for context in [STRICT, APPROX, STRICT] {
        let built = delaunay_complex(&context, &sites).unwrap();
        assert_eq!(built.certainty, Certified);
        assert_eq!(built.value.cells(), &[Simplex::new(vec![0, 1, 2])]);
        assert_eq!(built.value.validate(&context).unwrap().certainty, Certified);
        let base = delaunay_complex(&context, &[sites[0].clone(), sites[2].clone()]).unwrap();
        let inserted = base
            .value
            .insert_point_oracle(&context, sites[1].clone())
            .unwrap();
        assert_eq!(inserted.certainty, Certified);
        assert_eq!(inserted.value.result().cells(), built.value.cells());
        assert_eq!(
            inserted
                .value
                .result()
                .validate(&context)
                .unwrap()
                .certainty,
            Certified
        );
    }
    let duplicate = [p(&[0, 0]), PointD::new(vec![zero, Real::zero()])];
    for context in [STRICT, APPROX, STRICT] {
        let error = delaunay_complex(&context, &duplicate).unwrap_err();
        assert_eq!(
            error,
            if context == STRICT {
                unresolved("D-dimensional point equality")
            } else {
                Error::InvalidInput {
                    reason: "duplicate D-dimensional points are not supported",
                }
            }
        );
    }
}

/// The four corners lie on x² + y² = 25. The last site has squared norm two.
fn diamond() -> Vec<PointD> {
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    vec![
        p(&[-5, 0]),
        p(&[0, 5]),
        p(&[5, 0]),
        PointD::new(vec![Real::from(3), Real::from(-4) + zero]),
        p(&[1, 1]),
    ]
}

/// A boundary tie is essential only when no other query proves the sphere occupied.
#[test]
fn occupied_spheres_do_not_need_boundary_ties() {
    let sites = diamond();
    let raw = DelaunayComplex::from_parts(2, sites.clone(), vec![Simplex::new(vec![0, 1, 2])]);
    let star =
        [[0, 1, 4], [0, 3, 4], [1, 2, 4], [2, 3, 4]].map(|indices| Simplex::new(indices.to_vec()));
    for context in [STRICT, APPROX, STRICT] {
        assert_eq!(
            raw.validate(&context).unwrap_err(),
            Error::InvalidInput {
                reason: "D-dimensional simplex violates empty-sphere legality"
            }
        );
        let built = delaunay_complex(&context, &sites).unwrap();
        assert_eq!(built.certainty, Certified);
        assert_eq!(built.value.cells(), &star);
        assert_eq!(built.value.validate(&context).unwrap().certainty, Certified);
        let tied = delaunay_complex(&context, &sites[..4]);
        if context == STRICT {
            assert_eq!(tied.unwrap_err(), unresolved("D-dimensional in-sphere"));
        } else {
            let tied = tied.unwrap();
            assert_eq!(tied.certainty, Approximate512Consumed);
            assert_eq!(tied.value.cells().len(), 4);
        }
    }
}

/// Either diagonal through the four corners leaves the fifth site strictly inside.
#[test]
fn blocked_flip_preserves_its_circuit() {
    let raw = DelaunayComplex::from_parts(
        2,
        diamond(),
        vec![Simplex::new(vec![0, 1, 2]), Simplex::new(vec![0, 2, 3])],
    );
    let flip = BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
    for context in [STRICT, APPROX, STRICT] {
        let report = raw.validate_bistellar_flip(&context, &flip);
        assert!(report.value.blocks_delaunay(), "{report:?}");
        assert_eq!(report.certainty, Certified);
        assert_eq!(report.value.reason(), None);
        assert_eq!(report.value.removed_cells().len(), 2);
        assert_eq!(report.value.inserted_cells().len(), 2);
        assert_eq!(
            raw.flip_oracle(&context, &flip).unwrap_err(),
            Error::InvalidInput {
                reason: "D-dimensional flip is blocked by an occupied replacement sphere"
            }
        );
    }
}

/// The upper replacement circle is centred at the origin with radius five.
/// The site (3,-4) is on it but strictly inside the lower circle with
/// centre (0,-15/4) and radius 25/4. Only the latter sign is needed.
#[test]
fn one_blocked_replacement_suffices() {
    let zero = crate::test_uncertainty::terminal_zero(Real::zero());
    let sites = vec![
        p(&[0, -10]),
        p(&[-5, 0]),
        p(&[0, 5]),
        p(&[5, 0]),
        PointD::new(vec![Real::from(3), Real::from(-4) + zero]),
    ];
    let raw = DelaunayComplex::from_parts(
        2,
        sites,
        vec![Simplex::new(vec![0, 1, 2]), Simplex::new(vec![0, 2, 3])],
    );
    let flip = BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
    for context in [STRICT, APPROX, STRICT] {
        let report = raw.validate_bistellar_flip(&context, &flip);
        assert!(report.value.blocks_delaunay(), "{report:?}");
        assert_eq!(report.certainty, Certified);
    }
}

/// A rational square has four independent triples and four boundary queries.
/// Neither policy needs a retry, a scalar comparison or a second validation.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_ties_visit_each_determinant_once() {
    use hyperreal::dispatch_trace;
    let sites = [p(&[0, 0]), p(&[2, 0]), p(&[2, 2]), p(&[0, 2])];
    for context in [STRICT, APPROX] {
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| delaunay_complex(&context, &sites)).unwrap();
        let trace = dispatch_trace::take_trace();
        assert_eq!(result.certainty, Certified);
        assert_eq!(result.value.cells().len(), 4);
        assert_eq!(trace.operation_count("hyperlimit", "orient_d"), 4);
        assert_eq!(trace.operation_count("hyperlimit", "insphere_d"), 4);
        assert_eq!(trace.layer_count("hyperlimit"), 8);
    }
}
