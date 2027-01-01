//! Interrupt selected fiber counts at the modular proof and the shared Sturm cache.
//! Each case checks the inner report independently of the enclosing work receipt.

use super::{PredicatePolicy, Real, cancel_row, ints, refuse_row, sqrt2};

/// The leading y⁷ terms in y⁷ ± α survive every sample. With
/// α² = 2 their resultant has degree bound 14 in the generator.
/// Refusing the fifteen interpolation points must leave the count open.
#[test]
fn integer_fiber_modular_extension_storage() {
    use hypersolve::{
        AlgebraicFiberRootCountStatus as Status, BivariatePolynomial, CurveResultantParameter,
        count_bivariate_common_fiber_roots_at_algebraic_parameter,
    };
    let power = ints(&[0, 0, 0, 0, 0, 0, 0, 1]);
    let first = BivariatePolynomial::new(vec![power.clone(), ints(&[-1])]);
    let second = BivariatePolynomial::new(vec![power, ints(&[1])]);
    let root = sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::from(2),
                policy,
            )
        };
        for failed in [
            refuse_row::<(u64, u64), _>(15, count),
            refuse_row::<u64, _>(15, count),
        ] {
            assert_eq!(failed.status, Status::StorageUnavailable);
            assert_eq!(failed.distinct_root_count, None);
            assert_eq!(failed.sturm_sequence_length, 0);
            assert_eq!(
                failed.message,
                Some("could not reserve storage for fiber root counting")
            );
        }
        cancel_row::<(u64, u64)>(15, || {
            let stopped = count();
            assert_eq!(stopped.status, Status::BudgetExhausted);
            assert_eq!(stopped.distinct_root_count, None);
            assert_eq!(stopped.sturm_sequence_length, 0);
        });
        let retry = count();
        assert_eq!(retry.status, Status::Counted);
        assert_eq!(retry.distinct_root_count, Some(0));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let replay = dispatch_trace::with_recording(count);
            let paths = dispatch_trace::take_trace();
            assert_eq!(retry, replay);
            assert_eq!(
                paths.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                0
            );
            assert_eq!(
                paths.path_count("hyperlimit", "compare_reals", "exact-rational"),
                5
            );
            assert_eq!(paths.correlation_summary().approximation_events, 0);
        }
        assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
    }
}

/// N disjoint intervals require 2N distinct Sturm evaluations. The
/// positive root of y²−2 occurs only in (1,2), the first interval.
/// Refuse report storage, then the initial and enlarged boundary cache.
#[test]
fn fiber_batch_storage() {
    use hypersolve::{
        AlgebraicFiberRootCountReport, AlgebraicFiberRootCountStatus, BivariatePolynomial,
        CurveResultantParameter, count_bivariate_fiber_roots_at_algebraic_parameter_intervals,
    };
    /// Disjoint cells force a cache miss after ten pairs of distinct endpoints.
    const N: usize = 19;
    let equation = BivariatePolynomial::new(vec![ints(&[-2, 0, 1])]);
    let base = sqrt2();
    let endpoints: [(Real, Real); N] = std::array::from_fn(|i| {
        let lower = 2 * i as i64 + 1;
        (Real::from(lower), Real::from(lower + 1))
    });
    let intervals = endpoints.each_ref().map(|(lower, upper)| (lower, upper));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let count = || {
            count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                &equation,
                CurveResultantParameter::First,
                &base,
                &intervals,
                policy,
            )
        };
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            let reports = count().unwrap();
            assert_eq!(reports.len(), N);
            assert!(reports.iter().all(|report| report.status
                == AlgebraicFiberRootCountStatus::BudgetExhausted
                && report.distinct_root_count.is_none()));
            let empty = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                &equation,
                CurveResultantParameter::First,
                &base,
                &[],
                policy,
            )
            .unwrap();
            assert!(empty.is_empty());
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        /// The cache borrows its endpoint. A missing variation marks a root.
        type Boundary<'a> = (&'a Real, Option<usize>);
        assert!(refuse_row::<AlgebraicFiberRootCountReport, _>(N, count).is_err());
        assert!(refuse_row::<Boundary, _>(N + 1, count).is_err());
        // Twenty slots hold the first ten complete cells. Cancellation
        // during growth leaves those proofs intact and stops the suffix.
        cancel_row::<Boundary>(2 * (N + 1), || {
            let stopped = count().unwrap();
            assert_eq!(stopped.len(), N);
            for (index, report) in stopped.iter().enumerate() {
                if index < N.div_ceil(2) {
                    assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                    assert_eq!(report.distinct_root_count, Some(usize::from(index == 0)));
                } else {
                    assert_eq!(
                        report.status,
                        AlgebraicFiberRootCountStatus::BudgetExhausted
                    );
                    assert_eq!(report.distinct_root_count, None);
                }
            }
        });
        let interrupted = refuse_row::<Boundary, _>(2 * (N + 1), count).unwrap();
        assert_eq!(interrupted.len(), N);
        for (index, report) in interrupted.iter().enumerate() {
            if index == N.div_ceil(2) {
                assert_eq!(
                    report.status,
                    AlgebraicFiberRootCountStatus::StorageUnavailable
                );
                assert_eq!(report.distinct_root_count, None);
            } else {
                assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                assert_eq!(report.distinct_root_count, Some(usize::from(index == 0)));
            }
        }
        let reports = count().unwrap();
        assert_eq!(reports.len(), N);
        for (index, report) in reports.iter().enumerate() {
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(usize::from(index == 0)));
            assert_eq!(report.certainty, hypersolve::PredicateCertainty::Exact);
        }
    }
}
