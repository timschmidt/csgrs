//! Check simplex shape, orientation parity and lifted signs under both policies.
//!
//! The rational witnesses require Exact/Structural decisions, including at
//! degeneracy. The symbolic examples exercise both large determinant schedules.
//! These are finite controls and impose no general dimension or memory bound.

use hyperlimit::{
    Certainty, Escalation, PredicateOutcome, PredicatePolicy, Sign, affine_independent_d,
    error::SimplexError, insphere_d, orient_d,
};
use hyperreal::{Rational, Real};

/// Exact decisions and qualified-terminal permission must agree on these inputs.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// Convert an integer coordinate slice to an exact Real point vector.
fn p(values: &[i64]) -> Vec<Real> {
    values.iter().copied().map(Real::from).collect()
}

/// Construct an exact rational fixture scalar, panicking for an invalid denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Full success receipt for the structural witnesses in this file.
fn exact<T>(value: T) -> Result<PredicateOutcome<T>, SimplexError> {
    Ok(PredicateOutcome::decided(
        value,
        Certainty::Exact,
        Escalation::Structural,
    ))
}

/// The ordered standard basis gives positive orientation, including in 3D
/// where the fixed orient3 predicate anchors at the opposite end.
#[test]
fn orient_d_decides_exact_3d_and_4d_simplex_signs() {
    let tetra = vec![p(&[0, 0, 0]), p(&[1, 0, 0]), p(&[0, 1, 0]), p(&[0, 0, 1])];
    let simplex4 = vec![
        p(&[0, 0, 0, 0]),
        p(&[1, 0, 0, 0]),
        p(&[0, 1, 0, 0]),
        p(&[0, 0, 1, 0]),
        p(&[0, 0, 0, 1]),
    ];
    for policy in POLICIES {
        assert_eq!(orient_d(&tetra, policy), exact(Sign::Positive));
        assert_eq!(orient_d(&simplex4, policy), exact(Sign::Positive));
    }
}

/// Collinear points are valid determinant inputs even without a unique sphere.
/// The planar lifts of three distinct collinear sites span a plane, so the
/// fourth lifted row can give a nonzero determinant off the original line.
#[test]
fn affine_independence_reports_zero_for_dependent_simplex() {
    let dependent = vec![p(&[0, 0, 0]), p(&[1, 0, 0]), p(&[2, 0, 0]), p(&[3, 0, 0])];
    let line = [p(&[0, 0]), p(&[1, 0]), p(&[2, 0])];
    for policy in POLICIES {
        assert_eq!(affine_independent_d(&dependent, policy), exact(false));
        assert_eq!(orient_d(&line, policy), exact(Sign::Zero));
        assert_eq!(
            insphere_d(&line, &p(&[0, 1]), policy),
            exact(Sign::Positive)
        );
    }
}

/// A point strictly inside the unit square lies inside its circumcircle.
/// The missing corner completes the same circle.
#[test]
fn insphere_d_decides_exact_inside_and_boundary_cases() {
    let simplex = vec![p(&[0, 0]), p(&[1, 0]), p(&[0, 1])];
    for policy in POLICIES {
        assert_eq!(
            insphere_d(&simplex, &[q(1, 4), q(1, 4)], policy),
            exact(Sign::Positive)
        );
        assert_eq!(insphere_d(&simplex, &p(&[1, 1]), policy), exact(Sign::Zero));
    }
}

/// Validate shape in order, even when the query also has the wrong width.
#[test]
fn invalid_nd_predicate_arity_and_width_are_domain_errors() {
    use SimplexError::*;
    let short = vec![p(&[0, 0]), p(&[1, 0])];
    let cases = [
        (vec![], Empty),
        (vec![vec![]], ZeroDimension),
        (
            short.clone(),
            VertexCount {
                expected: 3,
                actual: 2,
            },
        ),
        (
            vec![p(&[0]), p(&[1]), p(&[2])],
            VertexCount {
                expected: 2,
                actual: 3,
            },
        ),
        (
            vec![p(&[0, 0]), p(&[1]), vec![]],
            VertexDimension {
                vertex: 1,
                expected: 2,
                actual: 1,
            },
        ),
    ];
    for policy in POLICIES {
        for (points, error) in &cases {
            assert_eq!(orient_d(points, policy), Err(*error));
            assert_eq!(affine_independent_d(points, policy), Err(*error));
            assert_eq!(insphere_d(points, &[], policy), Err(*error));
        }
        assert_eq!(
            hyperlimit::orient_d(&short, policy),
            Err(VertexCount {
                expected: 3,
                actual: 2
            })
        );
        assert_eq!(
            insphere_d(&[p(&[0]), p(&[1])], &[], policy),
            Err(QueryDimension {
                expected: 1,
                actual: 0
            })
        );
    }
}

/// For the origin and twice each basis vector the sphere has center
/// (1,...,1) and squared radius d. Swapping vertices reverses both signs.
#[test]
fn simplex_inside_sign_alternates_with_dimension() {
    for d in 1..=8 {
        let mut points = vec![vec![Real::zero(); d]; d + 1];
        for i in 0..d {
            points[i + 1][i] = Real::from(2);
        }
        for orientation in [Sign::Positive, Sign::Negative] {
            let inside = if d % 2 == 0 {
                orientation
            } else {
                orientation.reversed()
            };
            for policy in POLICIES {
                assert_eq!(orient_d(&points, policy), exact(orientation));
                assert_eq!(affine_independent_d(&points, policy), exact(true));
                assert_eq!(
                    insphere_d(&points, &vec![Real::one(); d], policy),
                    exact(inside)
                );
                assert_eq!(
                    insphere_d(&points, &vec![Real::from(2); d], policy),
                    exact(Sign::Zero)
                );
                assert_eq!(
                    insphere_d(&points, &vec![Real::from(3); d], policy),
                    exact(inside.reversed())
                );
            }
            points.swap(0, 1);
        }
    }
}

/// The sparse diagonal simplex has positive volume and (1,...,1) inside
/// its sphere since each coordinate lies strictly between zero and its intercept.
/// Filling off-diagonal entries with ones yields I + 11ᵀ plus a positive
/// diagonal correction π−2, hence a positive definite edge matrix. Full
/// cofactor expansion of this dense input requires factorial work.
#[test]
fn symbolic_nd_order_seventeen_handles_sparse_and_dense_inputs() {
    let mut points = vec![vec![Real::zero(); 17]; 18];
    for i in 0..17 {
        points[i + 1][i] = Real::from(2);
    }
    points[1][0] = Real::pi();
    for policy in POLICIES {
        assert_eq!(orient_d(&points, policy), exact(Sign::Positive));
        assert_eq!(
            insphere_d(&points, &vec![Real::one(); 17], policy),
            exact(Sign::Negative)
        );
    }
    for row in &mut points[1..] {
        for entry in row {
            if entry.definitely_zero() {
                *entry = Real::one();
            }
        }
    }
    for policy in POLICIES {
        assert_eq!(orient_d(&points, policy), exact(Sign::Positive));
    }
}

/// Validation emits no scalar decision. Independence reuses one orientation
/// call and the sphere test takes its own rational path.
#[cfg(feature = "dispatch-trace")]
#[test]
fn simplex_rational_dispatch_counts() {
    use hyperreal::dispatch_trace as trace;
    let simplex = [p(&[0, 0]), p(&[1, 0]), p(&[0, 1])];
    for policy in POLICIES {
        trace::reset();
        trace::with_recording(|| {
            assert_eq!(orient_d(&[], policy), Err(SimplexError::Empty));
            assert_eq!(orient_d(&simplex, policy), exact(Sign::Positive));
            assert_eq!(affine_independent_d(&simplex, policy), exact(true));
            assert_eq!(insphere_d(&simplex, &simplex[0], policy), exact(Sign::Zero));
        });
        let counts = trace::take_trace();
        assert_eq!(counts.dispatch.len(), 2, "{:?}", counts.dispatch);
        assert_eq!(
            counts.path_count("hyperlimit", "orient_d", "exact-rational-bareiss"),
            2
        );
        assert_eq!(
            counts.path_count("hyperlimit", "insphere_d", "exact-rational-bareiss"),
            1
        );
    }
}
