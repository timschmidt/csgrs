//! A polynomial equality can lose roots through the nonzero base guard
//! on an integer power of zero. Check each univariate root consumer.

#[path = "support/represented_roots.rs"]
mod represented_roots;

use hypersolve::{
    AlgebraicRootRepresentationStatus, BernsteinRootCountStatus, BernsteinSubdivisionConfig,
    BernsteinSubdivisionStatus, Constraint, DescartesRootCountStatus, Expr, PredicatePolicy,
    Problem, RootIsolationStatus, count_bernstein_univariate_polynomial_interval_expr,
    count_descartes_univariate_polynomial_expr, isolate_univariate_polynomial_expr,
    represent_univariate_algebraic_roots_from_reports,
    subdivide_bernstein_univariate_polynomial_interval_expr,
};
use represented_roots::{assert_selects, int, ints};

/// A nonzero factor never restores the excluded binding. Both
/// occurrences of the factor x must be removed from x²(x−2).
#[test]
fn guard_excludes_the_complete_repeated_factor() {
    let mut p = Problem::default();
    let id = p.add_variable("x", int(0)).into();
    let x = Expr::anonymous_symbol(id);
    let ordinary = x.clone().powi(2) * (x.clone() - Expr::int(2));
    let guarded = ordinary.clone() * x.powi(0);
    assert!(guarded.eval_real(&[(id, int(0))].into()).is_err());
    assert_eq!(guarded.eval_real(&[(id, int(2))].into()).unwrap(), int(0));
    p.add_constraint(Constraint::equality("guarded", guarded.clone()));
    let analysis = p.analyze();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let isolate = |e| isolate_univariate_polynomial_expr(0, e, &p, policy);
        let stale = isolate(&ordinary);
        assert_eq!(stale.intervals.len(), 2);
        let replay =
            |rows: &[_]| represent_univariate_algebraic_roots_from_reports(&analysis, rows, policy);
        let fresh = isolate(&guarded);
        assert_eq!(fresh.status, RootIsolationStatus::Isolated);
        assert_eq!(fresh.degree, Some(1));
        assert_eq!(fresh.intervals.len(), 1);
        let roots = replay(&[fresh]);
        assert_eq!(
            roots[0].status,
            AlgebraicRootRepresentationStatus::Represented
        );
        assert_eq!(roots[0].roots.len(), 1);
        assert_selects(&roots[0].roots[0], &int(2));
        let rejected = replay(&[stale]);
        assert_eq!(
            rejected[0].status,
            AlgebraicRootRepresentationStatus::InvalidEvidence
        );
        assert!(rejected[0].roots.is_empty());

        let signs = count_descartes_univariate_polynomial_expr(0, &guarded, &p, policy);
        assert_eq!(signs.status, DescartesRootCountStatus::Counted);
        assert_eq!(signs.zero_root_multiplicity, Some(0));
        assert_eq!(signs.positive_variations, Some(1));
        assert_eq!(signs.negative_variations, Some(0));
        let bound = count_bernstein_univariate_polynomial_interval_expr(
            0,
            &guarded,
            &p,
            int(0),
            int(2),
            policy,
        );
        assert_eq!(bound.status, BernsteinRootCountStatus::Counted);
        assert_eq!(bound.bernstein_coefficients, ints(&[-2, 0]));
        assert_eq!(bound.root_at_lower, Some(false));
        assert_eq!(bound.root_at_upper, Some(true));
        let partition = subdivide_bernstein_univariate_polynomial_interval_expr(
            0,
            &guarded,
            &p,
            int(0),
            int(4),
            BernsteinSubdivisionConfig {
                policy,
                max_depth: 0,
            },
        );
        assert_eq!(partition.status, BernsteinSubdivisionStatus::Completed);
        assert_eq!(partition.intervals.len(), 1);
        assert_eq!(partition.intervals[0].variation_bound, Some(1));
    }
}

/// x⁰−1 vanishes off zero. A polynomial with a missing point cannot
/// certify the entire real line. A nowhere-zero base needs no exclusion.
#[test]
fn guarded_identities_keep_their_domains() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", int(0)).into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let isolate = |base: Expr| {
            isolate_univariate_polynomial_expr(0, &(base.powi(0) - Expr::int(1)), &p, policy)
        };
        for base in [
            Expr::zero(),
            x.clone(),
            x.clone() - x.clone(),
            x.clone().powi(2) - Expr::int(2),
        ] {
            let report = isolate(base);
            assert_eq!(report.status, RootIsolationStatus::UnsupportedCoefficient);
            assert!(report.intervals.is_empty());
        }
        for base in [Expr::int(-2), x.clone().powi(2) + Expr::int(1)] {
            assert_eq!(isolate(base).status, RootIsolationStatus::IdenticallyZero);
        }
    }
}

/// The final dense row for degree i64::MAX cannot fit in the address
/// space on either supported word size. Reject it before expansion.
#[test]
fn unaddressable_dense_degree() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", int(0)).into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for exponent in [i64::MAX - 1, i64::MAX] {
            let equation = x.clone().powi(exponent);
            let report = isolate_univariate_polynomial_expr(0, &equation, &p, policy);
            assert_eq!(report.status, RootIsolationStatus::StorageUnavailable);
            assert!(report.intervals.is_empty());
            let signs = count_descartes_univariate_polynomial_expr(0, &equation, &p, policy);
            assert_eq!(signs.status, DescartesRootCountStatus::StorageUnavailable);
            assert_eq!(signs.positive_variations, None);
            let bound = count_bernstein_univariate_polynomial_interval_expr(
                0,
                &equation,
                &p,
                int(-1),
                int(1),
                policy,
            );
            assert_eq!(bound.status, BernsteinRootCountStatus::StorageUnavailable);
            assert!(bound.bernstein_coefficients.is_empty());
        }
        assert_eq!(
            isolate_univariate_polynomial_expr(0, &x, &p, policy).status,
            RootIsolationStatus::Isolated
        );
    }
}

/// Extreme exponents on zero and units still have one coefficient.
/// Recover the sign through an interval restriction of x + cⁿ.
#[test]
fn bounded_constant_power_at_integer_limits() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", int(0)).into());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (base, exponent, expected) in [
            (-1, i64::MAX, -1),
            (-1, i64::MAX - 1, 1),
            (1, i64::MAX, 1),
            (0, i64::MAX, 0),
        ] {
            let equation = x.clone() + Expr::int(base).powi(exponent);
            let bound = count_bernstein_univariate_polynomial_interval_expr(
                0,
                &equation,
                &p,
                int(0),
                int(1),
                policy,
            );
            assert_eq!(bound.status, BernsteinRootCountStatus::Counted);
            assert_eq!(
                bound.bernstein_coefficients,
                ints(&[expected, expected + 1])
            );
        }
    }
}

/// (x·x⁰)−1 still vanishes at one. Removing x before the subtraction
/// would give a false identity. A guard inside another guard must
/// exclude its own roots even when the outer base simplifies to one.
#[test]
fn exclude_only_after_assembling_the_residual() {
    let mut p = Problem::default();
    let x = Expr::anonymous_symbol(p.add_variable("x", int(0)).into());
    let zero_guard = x.clone().powi(0);
    let one = x.clone() * zero_guard.clone() - Expr::int(1);
    let nested = (x.clone().powi(2) - Expr::int(2)).powi(0).powi(0);
    let only_exclusions =
        x.clone() * zero_guard * nested * (x.clone().powi(2) - Expr::int(2)).powi(3);
    let surviving = (x - Expr::int(1)).powi(2) * only_exclusions.clone();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let isolate = |e| isolate_univariate_polynomial_expr(0, e, &p, policy);
        let excluded = isolate(&only_exclusions);
        assert_eq!(excluded.status, RootIsolationStatus::NoRealRoots);
        assert_eq!(excluded.degree, Some(0));
        assert!(excluded.intervals.is_empty());
        let single = isolate(&one);
        assert_eq!(single.status, RootIsolationStatus::Isolated);
        assert_eq!(single.degree, Some(1));
        let report = isolate(&surviving);
        assert_eq!(report.status, RootIsolationStatus::MultipleRoot);
        assert_eq!(report.degree, Some(2));
        assert_eq!(report.intervals, single.intervals);
        let controls = count_bernstein_univariate_polynomial_interval_expr(
            0,
            &surviving,
            &p,
            int(0),
            int(2),
            policy,
        );
        assert_eq!(controls.bernstein_coefficients, ints(&[1, -1, 1]));
    }
}

/// Compare the retained census to independently planted roots for all
/// combinations of one exclusion and two possibly equal linear factors.
#[test]
fn guarded_factor_grid() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for guard in -2..=2 {
            for a in -2..=2 {
                for b in -2..=2 {
                    let mut problem = Problem::default();
                    let x = Expr::anonymous_symbol(problem.add_variable("x", int(0)).into());
                    let factor = |v| x.clone() - Expr::int(v);
                    let equation = factor(guard).powi(0) * factor(a) * factor(b);
                    problem.add_constraint(Constraint::equality("guarded", equation.clone()));
                    let report = isolate_univariate_polynomial_expr(0, &equation, &problem, policy);
                    let mut expected: Vec<_> = [a, b].into_iter().filter(|v| *v != guard).collect();
                    assert_eq!(report.degree, Some(expected.len()));
                    expected.sort_unstable();
                    expected.dedup();
                    assert_eq!(report.intervals.len(), expected.len());
                    if expected.is_empty() {
                        assert_eq!(report.status, RootIsolationStatus::NoRealRoots);
                    } else {
                        let replay = represent_univariate_algebraic_roots_from_reports(
                            &problem.analyze(),
                            &[report],
                            policy,
                        );
                        assert_eq!(
                            replay[0].status,
                            AlgebraicRootRepresentationStatus::Represented
                        );
                        assert_eq!(replay[0].roots.len(), expected.len());
                        for (root, v) in replay[0].roots.iter().zip(expected) {
                            assert_selects(root, &int(v));
                        }
                    }
                }
            }
        }
    }
}
