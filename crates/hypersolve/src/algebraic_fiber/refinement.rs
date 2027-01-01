//! Reusable singleton refinement after specialization at a selected algebraic parameter.

use super::*;

/// Reusable exact refinement authority for roots of one selected algebraic
/// fiber. The retained field, coefficient signs, inverses, and any required
/// Sturm sequence survive subsequent requests and can serve different roots
/// of the same fiber. Until a chain is built, each request first tries
/// division-free Bernstein subdivision.
pub struct AlgebraicFiberRootRefiner {
    /// Owns the selected base root, its refined interval and reusable coefficient proofs.
    field: LocalAlgebraicField,
    /// Ascending powers of the remaining fiber coordinate, trimmed after specialization.
    polynomial: Vec<LocalFieldElement>,
    /// Signed remainder chain built on demand when Bernstein isolation cannot separate the selection.
    sequence: Option<Vec<Vec<LocalFieldElement>>>,
}

impl std::fmt::Debug for AlgebraicFiberRootRefiner {
    /// Show the specialized degree and prepared chain length without traversing coefficient payloads.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("AlgebraicFiberRootRefiner")
            .field("fiber_degree", &self.polynomial.len().saturating_sub(1))
            .field(
                "sturm_sequence_length",
                &self.sequence.as_ref().map(Vec::len),
            )
            .finish()
    }
}

impl AlgebraicFiberRootRefiner {
    /// Admits a selected coefficient field and specializes the fiber once.
    /// Uses only certified predicate stages. Admission can fail on invalid evidence,
    /// unresolved arithmetic, unavailable storage or a denied work budget.
    /// A constant fiber can be specialized here. Refinement still requires
    /// a unique selected root.
    pub fn try_new(
        polynomial: &BivariatePolynomial,
        retained_parameter: CurveResultantParameter,
        retained_root: &AlgebraicRootRepresentation,
        policy: PredicatePolicy,
    ) -> Result<Self, AlgebraicFiberRootIsolationReport> {
        let mut field = LocalAlgebraicField::new(retained_root, policy)
            .map_err(|error| fiber_root_isolation_error_report(error, Certainty::Exact))?;
        let polynomial = local_fiber_polynomial(polynomial, retained_parameter, &mut field)
            .map_err(|error| {
                fiber_root_isolation_error_report_with_progress(error, 0, 0, &field)
            })?;
        check_work().map_err(|denial| {
            fiber_root_isolation_error_report_with_progress(denial.into(), 0, 0, &field)
        })?;
        Ok(Self {
            field,
            polynomial,
            sequence: None,
        })
    }

    /// Requests `steps` additional dyadic refinements after certifying singleton
    /// ownership, stopping at an exact point witness if found. Nondegenerate
    /// input bounds must not be roots of this fiber. An explicit witness must
    /// satisfy the specialized equation and equal both bounds. A caller's root-count field
    /// alone is not a proof; ownership is replayed against the retained fiber.
    /// Failure publishes no interval. Checked copies, chain construction
    /// and the final interval reservation can return `StorageUnavailable`.
    /// Cancellation and denied work return `BudgetExhausted`. The retained
    /// field can serve a later retry. Fiber subdivisions count this call,
    /// while retained-root refinement steps accumulate across calls.
    ///
    /// With a zero step request the refiner still replays ownership. For example,
    /// with the base `α = 2` the equation `u² = α` has one root in `(1, 2)`
    /// and two in `(-2, 2)`. Each new interval must identify its own root even
    /// when both calls use the same refiner.
    ///
    /// ```
    /// use std::cmp::Ordering;
    /// use hyperreal::Real;
    /// use hypersolve::{AlgebraicFiberRootIsolationStatus, AlgebraicFiberRootRefiner,
    ///     AlgebraicRootRepresentation, BivariatePolynomial, CurveResultantParameter,
    ///     IsolatedRootInterval, PredicatePolicy};
    ///
    /// let base = AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap();
    /// let fiber = BivariatePolynomial::new(vec![
    ///     vec![Real::zero(), Real::zero(), Real::one()],
    ///     vec![-Real::one()],
    /// ]);
    /// let mut refiner = AlgebraicFiberRootRefiner::try_new(
    ///     &fiber, CurveResultantParameter::First, &base, PredicatePolicy::STRICT,
    /// ).unwrap();
    /// let select = |lower: i32| IsolatedRootInterval {
    ///     lower: lower.into(), upper: 2.into(), exact_root: None, distinct_root_count: 1,
    /// };
    /// let positive = refiner.refine(&select(1), 4);
    /// assert_eq!(positive.status, AlgebraicFiberRootIsolationStatus::Isolated);
    /// let refined = &positive.intervals[0];
    /// let two = Real::from(2);
    /// let lower_square = &refined.lower * &refined.lower;
    /// let upper_square = &refined.upper * &refined.upper;
    /// assert_eq!(lower_square.certified_cmp_until(&two, -64).ordering(), Some(Ordering::Less));
    /// assert_eq!(upper_square.certified_cmp_until(&two, -64).ordering(), Some(Ordering::Greater));
    /// let ambiguous = refiner.refine(&select(-2), 0);
    /// assert_eq!(ambiguous.status, AlgebraicFiberRootIsolationStatus::InvalidEvidence);
    /// assert!(ambiguous.intervals.is_empty());
    /// ```
    pub fn refine(
        &mut self,
        root: &IsolatedRootInterval,
        steps: usize,
    ) -> AlgebraicFiberRootIsolationReport {
        let mut subdivisions = 0;
        let result = check_work().map_err(LocalFieldError::from).and_then(|()| {
            let interval = self.refine_interval(root, steps, &mut subdivisions)?;
            let intervals = array_row([interval])?;
            check_work()?;
            Ok(intervals)
        });
        let sequence_length = self.sequence.as_ref().map_or(0, Vec::len);
        match result {
            Ok(intervals) => AlgebraicFiberRootIsolationReport {
                status: AlgebraicFiberRootIsolationStatus::Isolated,
                intervals,
                sturm_sequence_length: sequence_length,
                subdivision_steps: subdivisions,
                retained_refinement_steps: self.field.refinement_steps,
                certainty: self.field.certainty,
                message: None,
            },
            Err(error) => fiber_root_isolation_error_report_with_progress(
                error,
                sequence_length,
                subdivisions,
                &self.field,
            ),
        }
    }
}

impl AlgebraicFiberRootRefiner {
    /// Replay a collapsed witness or prove one interior root with Bernstein or cached Sturm variations. Charge each Sturm bisection to the enclosing budget.
    fn refine_interval(
        &mut self,
        root: &IsolatedRootInterval,
        steps: usize,
        subdivisions: &mut usize,
    ) -> Result<IsolatedRootInterval, LocalFieldError> {
        if root.distinct_root_count != 1 {
            return Err(LocalFieldError::InvalidEvidence);
        }
        if local_polynomial_is_zero(&self.polynomial, &mut self.field)? {
            return Err(LocalFieldError::InvalidEvidence);
        }
        if let Some(exact) = &root.exact_root {
            if self.field.compare(&root.lower, exact)? != Ordering::Equal
                || self.field.compare(&root.upper, exact)? != Ordering::Equal
                || local_polynomial_sign_at(&self.polynomial, exact, &mut self.field)?
                    != Ordering::Equal
            {
                return Err(LocalFieldError::InvalidEvidence);
            }
            return Ok(root.clone());
        }
        if self.field.compare(&root.lower, &root.upper)? != Ordering::Less {
            return Err(LocalFieldError::InvalidInterval);
        }
        for endpoint in [&root.lower, &root.upper] {
            if local_polynomial_sign_at(&self.polynomial, endpoint, &mut self.field)?
                == Ordering::Equal
            {
                return Err(LocalFieldError::InvalidEvidence);
            }
        }
        if self.sequence.is_none() {
            if let Some(mut intervals) = isolate_local_polynomial_roots_bernstein(
                &self.polynomial,
                &root.lower,
                &root.upper,
                AlgebraicFiberRootIsolationConfig {
                    max_subdivision_depth: steps.saturating_add(256),
                    refinement_steps: steps,
                },
                &mut self.field,
                subdivisions,
            )? {
                if intervals.len() != 1 {
                    return Err(LocalFieldError::InvalidEvidence);
                }
                return Ok(intervals.pop().expect("one certified fiber root"));
            }
            check_work()?;
            let sequence =
                local_sturm_sequence(copy_local_polynomial(&self.polynomial)?, &mut self.field)?;
            check_work()?;
            self.sequence = Some(sequence);
        }
        let sequence = self.sequence.as_ref().expect("a prepared Sturm sequence");
        let mut lower = root.lower.clone();
        let mut upper = root.upper.clone();
        let mut lower_variations =
            local_sturm_boundary_variations(sequence, &lower, &mut self.field)?
                .ok_or(LocalFieldError::InvalidEvidence)?;
        let mut upper_variations =
            local_sturm_boundary_variations(sequence, &upper, &mut self.field)?
                .ok_or(LocalFieldError::InvalidEvidence)?;
        if lower_variations.checked_sub(upper_variations) != Some(1) {
            return Err(LocalFieldError::InvalidEvidence);
        }
        for _ in 0..steps {
            crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                .map_err(|_| LocalFieldError::BudgetExhausted)?;
            let midpoint =
                ((&lower + &upper) / Real::from(2_u8)).map_err(|_| LocalFieldError::Undecided)?;
            *subdivisions = subdivisions.saturating_add(1);
            if local_polynomial_sign_at(&self.polynomial, &midpoint, &mut self.field)?
                == Ordering::Equal
            {
                return Ok(IsolatedRootInterval {
                    lower: midpoint.clone(),
                    upper: midpoint.clone(),
                    exact_root: Some(midpoint),
                    distinct_root_count: 1,
                });
            }
            let variations = local_sturm_boundary_variations(sequence, &midpoint, &mut self.field)?
                .ok_or(LocalFieldError::Undecided)?;
            match (
                lower_variations.checked_sub(variations),
                variations.checked_sub(upper_variations),
            ) {
                (Some(1), Some(0)) => {
                    upper = midpoint;
                    upper_variations = variations;
                }
                (Some(0), Some(1)) => {
                    lower = midpoint;
                    lower_variations = variations;
                }
                _ => return Err(LocalFieldError::Undecided),
            }
        }
        Ok(IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        })
    }
}

/// Admission, cache reuse and retry witnesses over simple and repeated fibers.
#[cfg(test)]
mod tests {
    use super::super::tests::represented_root;
    use super::*;

    /// Build an unverified unit-count claim over integer bounds to exercise the admission check.
    fn interval(lower: i64, upper: i64) -> IsolatedRootInterval {
        IsolatedRootInterval {
            lower: Real::from(lower),
            upper: Real::from(upper),
            exact_root: None,
            distinct_root_count: 1,
        }
    }

    /// Exhaust simple and repeated-root refinements on both axes, then compare a retry with fresh isolation.
    #[test]
    fn selected_fiber_refinement_retries_after_shared_budget_exhaustion() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};

        for coefficients in [
            vec![vec![0, 0, 1], vec![-1]],
            vec![vec![0, 0, 0, 0, 1], vec![0, 0, -2], vec![1]],
        ] {
            let coefficients: Vec<Vec<Real>> = coefficients
                .into_iter()
                .map(|row| row.into_iter().map(Real::from).collect())
                .collect();
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let alpha = represented_root(
                    vec![Real::from(-2), Real::zero(), Real::one()],
                    Real::one(),
                    Real::from(2),
                    policy,
                );
                for axis in [
                    CurveResultantParameter::First,
                    CurveResultantParameter::Second,
                ] {
                    let polynomial = BivariatePolynomial::new(match axis {
                        CurveResultantParameter::First => coefficients.clone(),
                        CurveResultantParameter::Second => (0..coefficients[0].len())
                            .map(|i| {
                                coefficients
                                    .iter()
                                    .map(|row| row.get(i).cloned().unwrap_or_else(Real::zero))
                                    .collect()
                            })
                            .collect(),
                    });
                    let fresh = || {
                        AlgebraicFiberRootRefiner::try_new(&polynomial, axis, &alpha, policy)
                            .unwrap()
                    };
                    let source = interval(1, 2);
                    let expected = fresh().refine(&source, 4);
                    assert_eq!(expected.status, AlgebraicFiberRootIsolationStatus::Isolated);
                    let mut refiner = fresh();
                    for limit in [0, 1] {
                        let failed = with_budget(
                            WorkBudget {
                                refinements: limit,
                                promotions: 0,
                            },
                            || {
                                let report = refiner.refine(&source, 4);
                                assert_eq!(
                                    report.status,
                                    AlgebraicFiberRootIsolationStatus::BudgetExhausted
                                );
                                assert!(report.intervals.is_empty());
                                report
                            },
                        );
                        assert_eq!(failed.result.unwrap_err().kind(), WorkKind::RootRefinement);
                        assert_eq!(failed.usage.refinements, limit);
                    }
                    let retry = with_budget(
                        WorkBudget {
                            refinements: 2048,
                            promotions: 0,
                        },
                        || refiner.refine(&source, 4),
                    );
                    let report = retry.result.unwrap();
                    assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
                    assert_eq!(report.certainty, Certainty::Exact);
                    assert_eq!(report.intervals, expected.intervals);
                }
            }
        }
    }

    /// Select both double roots of (u²−α)² with one cached chain and reject empty or ambiguous intervals.
    #[test]
    fn repeated_root_refinement_reuses_one_sequence_across_roots_and_requests() {
        // (u^2-alpha)^2 has two repeated roots, one on either side of zero.
        let coefficients = vec![
            vec![
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
            ],
            vec![Real::zero(), Real::zero(), Real::from(-2)],
            vec![Real::one()],
        ];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let alpha = represented_root(
                vec![Real::from(-2), Real::zero(), Real::one()],
                Real::one(),
                Real::from(2),
                policy,
            );
            for axis in [
                CurveResultantParameter::First,
                CurveResultantParameter::Second,
            ] {
                let polynomial = BivariatePolynomial::new(match axis {
                    CurveResultantParameter::First => coefficients.clone(),
                    CurveResultantParameter::Second => (0..5)
                        .map(|i| {
                            coefficients
                                .iter()
                                .map(|row| row.get(i).cloned().unwrap_or_else(Real::zero))
                                .collect()
                        })
                        .collect(),
                });
                let mut refiner =
                    AlgebraicFiberRootRefiner::try_new(&polynomial, axis, &alpha, policy).unwrap();
                let mut sequence_identity = None;
                for source in [interval(1, 2), interval(-2, -1), interval(1, 2)] {
                    let first = refiner.refine(&source, 4);
                    assert_eq!(first.status, AlgebraicFiberRootIsolationStatus::Isolated);
                    assert_eq!(first.certainty, Certainty::Exact);
                    let pointer = refiner.sequence.as_ref().unwrap().as_ptr();
                    if let Some(previous) = sequence_identity {
                        assert_eq!(previous, pointer);
                    }
                    sequence_identity = Some(pointer);
                    let second = refiner.refine(&first.intervals[0], 8);
                    assert_eq!(second.status, AlgebraicFiberRootIsolationStatus::Isolated);
                    assert_eq!(second.certainty, Certainty::Exact);
                    let refined = &second.intervals[0];
                    assert!(
                        crate::test_support::real_order(&refined.lower, &first.intervals[0].lower)
                            .is_ge()
                    );
                    assert!(
                        crate::test_support::real_order(&refined.upper, &first.intervals[0].upper)
                            .is_le()
                    );
                    assert!(
                        crate::test_support::real_order(
                            &(&refined.upper - &refined.lower),
                            &(&first.intervals[0].upper - &first.intervals[0].lower)
                        )
                        .is_lt()
                    );
                    let replay = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
                        &polynomial,
                        axis,
                        &alpha,
                        &refined.lower,
                        &refined.upper,
                        PredicatePolicy::STRICT,
                    );
                    assert_eq!(replay.distinct_root_count, Some(1));
                    assert_eq!(pointer, refiner.sequence.as_ref().unwrap().as_ptr());
                }
                for forged in [interval(-2, 2), interval(2, 3)] {
                    assert_eq!(
                        refiner.refine(&forged, 3).status,
                        AlgebraicFiberRootIsolationStatus::InvalidEvidence
                    );
                }
            }
        }
    }

    /// Refine the positive fourth root of two with Bernstein over an irrational base coefficient.
    #[test]
    fn simple_refinement_preserves_exact_base_coefficients_without_sturm() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let alpha = represented_root(
                vec![-Real::from(2).sqrt().unwrap(), Real::zero(), Real::one()],
                Real::one(),
                Real::from(2),
                policy,
            );
            let polynomial = BivariatePolynomial::new(vec![
                vec![Real::zero(), Real::one()],
                vec![Real::from(-1)],
            ]);
            let mut refiner = AlgebraicFiberRootRefiner::try_new(
                &polynomial,
                CurveResultantParameter::First,
                &alpha,
                policy,
            )
            .unwrap();
            let refined = refiner.refine(&interval(1, 2), 12);
            assert_eq!(refined.status, AlgebraicFiberRootIsolationStatus::Isolated);
            assert_eq!(refined.certainty, Certainty::Exact);
            assert_eq!(refined.sturm_sequence_length, 0);
            assert!(refiner.sequence.is_none());
        }
    }

    /// Exercise exact singleton replay, root-bearing boundaries, a vanishing fiber and a stale base polynomial.
    #[test]
    fn refiner_replays_point_witnesses_and_rejects_stale_or_ambiguous_ownership() {
        let policy = PredicatePolicy::STRICT;
        let alpha = represented_root(
            vec![Real::from(-2), Real::zero(), Real::one()],
            Real::one(),
            Real::from(2),
            policy,
        );
        let polynomial = BivariatePolynomial::new(vec![vec![Real::from(-1), Real::one()]]);
        let mut refiner = AlgebraicFiberRootRefiner::try_new(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            policy,
        )
        .unwrap();
        let witness = IsolatedRootInterval {
            lower: Real::one(),
            upper: Real::one(),
            exact_root: Some(Real::one()),
            distinct_root_count: 1,
        };
        assert_eq!(
            refiner.refine(&witness, 16).intervals,
            vec![witness.clone()]
        );
        for invalid in [
            interval(1, 2),
            interval(0, 1),
            interval(2, 3),
            IsolatedRootInterval {
                lower: Real::zero(),
                ..witness.clone()
            },
        ] {
            assert_eq!(
                refiner.refine(&invalid, 4).status,
                AlgebraicFiberRootIsolationStatus::InvalidEvidence
            );
        }
        let mut zero = AlgebraicFiberRootRefiner::try_new(
            &BivariatePolynomial::new(vec![vec![Real::zero()]]),
            CurveResultantParameter::First,
            &alpha,
            policy,
        )
        .unwrap();
        assert_eq!(
            zero.refine(&witness, 0).status,
            AlgebraicFiberRootIsolationStatus::InvalidEvidence
        );
        let mut stale = alpha;
        stale.polynomial_coefficients[2] = Real::zero();
        let error = AlgebraicFiberRootRefiner::try_new(
            &polynomial,
            CurveResultantParameter::First,
            &stale,
            policy,
        )
        .unwrap_err();
        assert_eq!(
            error.status,
            AlgebraicFiberRootIsolationStatus::InvalidEvidence
        );
    }
}
