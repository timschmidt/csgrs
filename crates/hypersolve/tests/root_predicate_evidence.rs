//! Policy transitions and source replay for unqualified algebraic root evidence.
use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootRepresentation, DenseTensorPolynomial, IsolatedRootInterval,
    IsolatedRootRefinementStatus, RootIsolationConfig, SturmError, UnivariateSturmPoint,
    UnivariateSturmSequence, polynomial_has_one_distinct_root_in_open_interval,
    refine_isolated_univariate_polynomial_interval, represented_root_sign, sign_at_selected_tuple,
};
use std::cmp::Ordering;

include!("support/hidden_positive.rs");

/// With ε = 2⁻²⁰⁴⁸, the Bernstein filter can leave an interior control
/// unresolved. The quadratic equals 2(x − 1/2)² + 1/2 + εx on `[0, 1]`.
/// The cubic has opposite endpoint signs and derivative 15(x − 2/5)² + 3/5 + ε.
#[test]
fn open_root_count_survives_an_unresolved_bernstein_control() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (polynomial, expected) in [
            (
                vec![1.into(), Real::from(-2) + hidden_positive(), 2.into()],
                false,
            ),
            (
                vec![
                    (-1).into(),
                    Real::from(3) + hidden_positive(),
                    (-6).into(),
                    5.into(),
                ],
                true,
            ),
        ] {
            assert_eq!(
                polynomial_has_one_distinct_root_in_open_interval(
                    &polynomial,
                    &Real::zero(),
                    &Real::one(),
                    policy
                ),
                Some(expected)
            );
        }
    }
}

/// For x(1 + (−2 + ε)x + ax²), ε = 2⁻²⁰⁴⁸ and a = 2 leave only the endpoint root
/// at zero, while a = −1 adds one interior root because the quadratic
/// decreases from 1 to −2 + ε. Reflection exchanges the owned Sturm endpoint.
#[test]
fn sturm_fallback_excludes_the_open_endpoint_in_both_orientations() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (a, interior) in [(2, false), (-1, true)] {
            for reflected in [false, true] {
                let direction = if reflected { -1 } else { 1 };
                let polynomial = [
                    Real::zero(),
                    Real::from(direction),
                    Real::from(-2) + hidden_positive(),
                    Real::from(a * direction),
                ];
                let (lower, upper) = if reflected { (-1, 0) } else { (0, 1) };
                let (lower, upper) = (Real::from(lower), Real::from(upper));
                assert_eq!(
                    polynomial_has_one_distinct_root_in_open_interval(
                        &polynomial,
                        &lower,
                        &upper,
                        policy
                    ),
                    Some(interior)
                );
                let sturm =
                    UnivariateSturmSequence::from_coefficients(&polynomial, policy).unwrap();
                assert_eq!(
                    sturm.root_count(&lower, &upper, policy),
                    Ok(usize::from(interior) + usize::from(reflected))
                );
            }
        }
    }
}

/// On (2⁻²⁰⁴⁸, 1), (2x − 1)²(1 − x + 3x²) owns only 1/2. The cofactor
/// is positive by its negative discriminant. Square-free reduction exposes
/// a near-zero Bernstein control, while its endpoint Sturm variations decide.
#[test]
fn unresolved_square_free_control_preserves_the_repeated_interior_root() {
    let polynomial = [1, -5, 11, -16, 12].map(Real::from);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                &polynomial,
                &hidden_positive(),
                &Real::one(),
                policy,
            ),
            Some(true)
        );
    }
}

/// The minimum of (2x − 1)²(x + 1) on the unit interval is zero.
/// Shifting up removes the double root and shifting down splits it in two.
/// A failed control or remainder sign must preserve that distinction.
#[test]
fn unresolved_sturm_sign_never_turns_nearby_roots_into_a_double_root() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let unique = |constant| {
            polynomial_has_one_distinct_root_in_open_interval(
                &[constant, Real::from(-3), Real::zero(), Real::from(4)],
                &Real::zero(),
                &Real::one(),
                policy,
            )
        };
        assert_eq!(unique(Real::one()), Some(true));
        for shift in [hidden_positive(), -hidden_positive()] {
            assert!(matches!(unique(Real::one() + shift), Some(false) | None));
        }
    }
}

/// For P(x)=x the variations at a negative point and at one differ by one.
/// A terminal rounded zero at the negative point would move the root to an excluded endpoint.
#[test]
fn sturm_endpoints_keep_a_tiny_negative_point_distinct_from_zero() {
    let polynomial = [Real::zero(), Real::one()];
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let sturm = UnivariateSturmSequence::from_coefficients(&polynomial, policy).unwrap();
        let lower = -hidden_positive();
        assert!(matches!(
            sturm.evaluate_at(&lower, policy),
            Err(SturmError::Undecided) | Ok(UnivariateSturmPoint::NonRoot(1))
        ));
        assert!(matches!(
            sturm.root_count(&lower, &Real::one(), policy),
            Err(SturmError::Undecided) | Ok(1)
        ));
        assert!(matches!(
            polynomial_has_one_distinct_root_in_open_interval(
                &polynomial,
                &lower,
                &Real::one(),
                policy
            ),
            None | Some(true)
        ));
        assert_eq!(
            sturm.evaluate_at(&Real::zero(), policy),
            Ok(UnivariateSturmPoint::Root)
        );
        assert_eq!(sturm.root_count(&Real::zero(), &Real::one(), policy), Ok(0));
    }
}

/// The point zero is inside the box, but P(0) = 2^-2048 excludes it as an exact witness.
#[test]
fn refinement_declines_the_rounded_root_of_a_linear_polynomial() {
    let interval = IsolatedRootInterval {
        lower: Real::from(-1),
        upper: Real::one(),
        exact_root: Some(Real::zero()),
        distinct_root_count: 1,
    };
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let report = refine_isolated_univariate_polynomial_interval(
            &[hidden_positive(), Real::one()],
            &interval,
            RootIsolationConfig {
                policy,
                ..Default::default()
            },
        );
        assert!(matches!(
            report.status,
            IsolatedRootRefinementStatus::Undecided
                | IsolatedRootRefinementStatus::NonUnitIsolation
        ));
        assert!(report.refined_interval.is_none());
    }
}

/// The represented point itself is exact even when its sign needs more precision.
#[test]
fn represented_point_sign_never_publishes_a_rounded_zero() {
    let root = AlgebraicRootRepresentation::from_exact_value(&hidden_positive()).unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert!(matches!(
            represented_root_sign(&root, policy),
            None | Some(Ordering::Greater)
        ));
    }
}

/// Replacing the equation or the point after construction invalidates the sign evidence.
#[test]
fn tuple_substitution_replays_the_current_point() {
    let polynomial =
        DenseTensorPolynomial::from_axis_polynomial(1, 0, &[Real::zero(), Real::one()]).unwrap();
    let source = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let evaluate = |root: &AlgebraicRootRepresentation| {
        sign_at_selected_tuple(&polynomial, std::slice::from_ref(root)).unwrap()
    };
    assert_eq!(evaluate(&source), Some(Ordering::Greater));
    let mut stale = source.clone();
    stale.polynomial_coefficients[0] = Real::one();
    assert_eq!(evaluate(&stale), None);
    stale = source;
    stale.interval.exact_root = Some(Real::from(-1));
    assert_eq!(evaluate(&stale), None);
}

/// Both literal zero and a canceled variable vanish at every point of the interval.
/// Neither admits a finite variation upper bound, multiplicity or root census.
#[test]
fn a_zero_equation_has_no_finite_root_count() {
    use hypersolve::{
        BernsteinSubdivisionConfig, Expr, Problem, SymbolId,
        count_bernstein_univariate_polynomial_interval_expr,
        count_descartes_univariate_polynomial_expr, isolate_univariate_polynomial_expr,
        subdivide_bernstein_univariate_polynomial_interval_expr,
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(SymbolId::from(problem.add_variable("x", Real::zero())));
    for zero in [Expr::int(0), Expr::Sub(Box::new(x.clone()), Box::new(x))] {
        let index = problem.constraints.len();
        problem.add_constraint(hypersolve::Constraint::equality("zero row", zero.clone()));
        let policy = PredicatePolicy::STRICT;
        let isolation = isolate_univariate_polynomial_expr(index, &zero, &problem, policy);
        assert_eq!(
            isolation.status,
            hypersolve::RootIsolationStatus::IdenticallyZero
        );
        assert_eq!(isolation.degree, None);
        assert!(isolation.intervals.is_empty());
        assert!(isolation.multiplicity.is_none());
        let represented = hypersolve::represent_univariate_algebraic_roots_from_reports(
            &problem.analyze(),
            &[isolation],
            policy,
        );
        assert_eq!(represented.len(), 1);
        assert_eq!(
            represented[0].status,
            hypersolve::AlgebraicRootRepresentationStatus::IdenticallyZero
        );
        assert!(represented[0].roots.is_empty());
        let counts = count_descartes_univariate_polynomial_expr(index, &zero, &problem, policy);
        assert_eq!(
            counts.status,
            hypersolve::DescartesRootCountStatus::IdenticallyZero
        );
        assert_eq!(
            (
                counts.positive_variations,
                counts.negative_variations,
                counts.zero_root_multiplicity
            ),
            (None, None, None)
        );
        let bound = count_bernstein_univariate_polynomial_interval_expr(
            index,
            &zero,
            &problem,
            Real::zero(),
            Real::one(),
            policy,
        );
        assert_eq!(
            bound.status,
            hypersolve::BernsteinRootCountStatus::IdenticallyZero
        );
        assert_eq!(
            (
                bound.root_at_lower,
                bound.root_at_upper,
                bound.variation_bound
            ),
            (Some(true), Some(true), None)
        );
        let subdivision = subdivide_bernstein_univariate_polynomial_interval_expr(
            index,
            &zero,
            &problem,
            Real::zero(),
            Real::one(),
            BernsteinSubdivisionConfig::default(),
        );
        assert_eq!(
            subdivision.status,
            hypersolve::BernsteinSubdivisionStatus::IdenticallyZero
        );
        assert!(subdivision.intervals.is_empty());
    }
}

/// A nonzero constant excludes every root. When its sign is hidden, neither
/// the constant shortcut nor degree trimming can publish a rounded zero.
#[test]
fn constant_rows_retain_their_zero_decision() {
    use hypersolve::{
        BernsteinRootCountStatus, Expr, Problem, RootIsolationStatus,
        count_bernstein_univariate_polynomial_interval_expr, isolate_univariate_polynomial_expr,
    };
    let problem = Problem::default();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        for (value, known) in [(Real::pi(), true), (hidden_positive(), false)] {
            let expr = Expr::real(value);
            let isolation = isolate_univariate_polynomial_expr(0, &expr, &problem, policy);
            let count = count_bernstein_univariate_polynomial_interval_expr(
                0,
                &expr,
                &problem,
                Real::zero(),
                Real::one(),
                policy,
            );
            if known || count.status == BernsteinRootCountStatus::Counted {
                assert_eq!(isolation.status, RootIsolationStatus::NoRealRoots);
                assert_eq!(count.status, BernsteinRootCountStatus::Counted);
                assert_eq!(
                    (
                        count.root_at_lower,
                        count.root_at_upper,
                        count.variation_bound
                    ),
                    (Some(false), Some(false), Some(0))
                );
            } else {
                assert_eq!(isolation.status, RootIsolationStatus::Undecided);
                assert_eq!(count.status, BernsteinRootCountStatus::Undecided);
                assert_eq!(
                    (
                        count.root_at_lower,
                        count.root_at_upper,
                        count.variation_bound
                    ),
                    (None, None, None)
                );
            }
        }
    }
}

/// A tiny nonzero leading coefficient keeps the square-free part linear.
/// Its normalization may require a decision beyond the chosen precision.
#[test]
fn square_free_degree_requires_certified_leading_zeros() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let reduce = |lead| hypersolve::square_free_part(vec![Real::one(), lead], policy);
        assert_eq!(reduce(Real::one()).unwrap().len(), 2);
        match reduce(hidden_positive()) {
            Ok(square_free) => assert_eq!(square_free.len(), 2),
            Err(error) => assert_eq!(error, hypersolve::root_isolation::SturmError::Undecided),
        }
    }
}
