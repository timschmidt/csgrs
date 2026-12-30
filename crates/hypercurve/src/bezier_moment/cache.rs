//! Reciprocal primitives shared within one exact area or moment query.
//! Cache insertion and power growth use checked reservations. These
//! checks cover the tables and exclude scalar payloads and arithmetic.

use super::{integer_power, integrate_inverse_quadratic};
use crate::policy::check_curve_work;
use crate::storage::{self, require_slots};
use crate::{CurveContext, CurveError, CurveResult, Real};

/// Reuse unit-interval integrals when several boundary contributions have
/// the same quadratic denominator. Keys compare the three coefficients in
/// ascending power order. The caller supplies a consistent discriminant and
/// predicate context throughout the cache's lifetime.
#[derive(Default)]
pub(crate) struct RationalQuadraticAreaIntegralCache {
    /// One successfully reduced integral of `1/Q` per stored denominator.
    inverse_quadratic_integrals: Vec<([Real; 3], Real)>,
    /// For each requested denominator, slot `k − 1` holds the integral of
    /// `1/Q^k`. The first slot reuses the base integral.
    inverse_quadratic_power_integrals: Vec<([Real; 3], Vec<Real>)>,
}

impl RationalQuadraticAreaIntegralCache {
    /// Look up or integrate the reciprocal of `Q(t) = c + bt + at²` on
    /// `[0,1]`. The caller excludes poles and supplies `delta = 4ac − b²`.
    /// An unavailable reduction returns `None` without adding an entry.
    /// A refused insertion leaves earlier denominators intact.
    pub(super) fn inverse_quadratic_integral(
        &mut self,
        denominator: &[Real; 3],
        delta: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        check_curve_work()?;
        if let Some((_, integral)) = self
            .inverse_quadratic_integrals
            .iter()
            .find(|(cached_denominator, _)| cached_denominator == denominator)
        {
            return Ok(Some(integral.clone()));
        }
        let Some(integral) =
            integrate_inverse_quadratic(&denominator[2], &denominator[1], delta, policy)?
        else {
            return Ok(None);
        };
        check_curve_work()?;
        require_slots(storage::reserve_for_append(
            &mut self.inverse_quadratic_integrals,
            1,
        ))?;
        check_curve_work()?;
        self.inverse_quadratic_integrals
            .push((denominator.clone(), integral.clone()));
        Ok(Some(integral))
    }

    /// Extend the sequence for an irreducible quadratic with `delta = 4ac − b² > 0`
    /// through the requested positive power. Each step uses the preceding integral
    /// and the two endpoint values. Zero power or an unrepresentable exponent is
    /// invalid. An unavailable base integral yields `None` and arithmetic errors
    /// propagate without appending the failed step. A refused table or
    /// extension returns a storage error. Completed lower powers remain
    /// valid for retry. Poll shared work before and after each new term.
    pub(super) fn inverse_quadratic_power_integral(
        &mut self,
        denominator: &[Real; 3],
        delta: &Real,
        power: usize,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        // The largest recurrence multiplier 2k − 3 must fit i32.
        // Check before growing a sequence, even on a 32-bit host.
        if power == 0 || power > (i32::MAX as usize + 3) / 2 {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        check_curve_work()?;
        let index = if let Some(index) = self
            .inverse_quadratic_power_integrals
            .iter()
            .position(|(cached_denominator, _)| cached_denominator == denominator)
        {
            index
        } else {
            let Some(first) = self.inverse_quadratic_integral(denominator, delta, policy)? else {
                return Ok(None);
            };
            let mut sequence = require_slots(storage::workspace(power))?;
            sequence.push(first);
            require_slots(storage::reserve_for_append(
                &mut self.inverse_quadratic_power_integrals,
                1,
            ))?;
            check_curve_work()?;
            self.inverse_quadratic_power_integrals
                .push((denominator.clone(), sequence));
            self.inverse_quadratic_power_integrals.len() - 1
        };
        let (_, integrals) = &mut self.inverse_quadratic_power_integrals[index];
        let additional = power.saturating_sub(integrals.len());
        require_slots(storage::reserve_for_append(integrals, additional))?;
        while integrals.len() < power {
            check_curve_work()?;
            let current_power = integrals.len() + 1;
            let previous = integrals[current_power - 2].clone();
            let exponent = 1_i32
                .checked_sub(
                    i32::try_from(current_power)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                )
                .ok_or(CurveError::InvalidBezierPolynomial)?;
            let q0 = denominator[0].clone();
            let q1 = &denominator[0] + &denominator[1] + &denominator[2];
            let endpoint = ((Real::from(2_i8) * &denominator[2] + &denominator[1])
                * integer_power(&q1, exponent)?
                - &denominator[1] * integer_power(&q0, exponent)?)
                / &(Real::from(
                    i32::try_from(current_power - 1)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                ) * delta);
            let recurrence = (Real::from(2_i8)
                * &denominator[2]
                * Real::from(
                    i32::try_from(2 * current_power - 3)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                )
                * previous)
                / &(Real::from(
                    i32::try_from(current_power - 1)
                        .map_err(|_| CurveError::InvalidBezierPolynomial)?,
                ) * delta);
            let integral = endpoint? + recurrence?;
            check_curve_work()?;
            integrals.push(integral);
        }
        Ok(Some(integrals[power - 1].clone()))
    }

    /// Count stored base integrals. Reusing a denominator or extending its power
    /// sequence leaves this count unchanged.
    #[cfg(test)]
    pub(crate) fn retained_integral_count(&self) -> usize {
        self.inverse_quadratic_integrals.len()
    }
}

#[cfg(test)]
/// Base and recurrence storage failures, exact integrals and retry.
mod tests {
    use super::*;
    use crate::storage::{interrupt_growth, refuse_workspace_for};

    /// The integral of 1/(1+t)² is 1/2. No base entry survives a refused
    /// insertion. A retry on the same cache must complete exactly once.
    #[test]
    fn reciprocal_storage() {
        let mut cache = RationalQuadraticAreaIntegralCache::default();
        let q = [r!(1), r!(2), r!(1)];
        let compute = |cache: &mut RationalQuadraticAreaIntegralCache| {
            cache.inverse_quadratic_integral(&q, &r!(0), &CurveContext::STRICT)
        };
        assert_eq!(
            interrupt_growth::<([Real; 3], Real), _>(0, None, || compute(&mut cache)),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(cache.retained_integral_count(), 0);
        assert_eq!(compute(&mut cache), Ok(Some(r!(1 / 2))));
        assert_eq!(cache.retained_integral_count(), 1);
    }

    /// For Q = 1+t², I₁ = π/4 and I₂ = 1/4 + π/8. Refuse publication
    /// and extension separately. Retain the completed lower powers on failure.
    #[test]
    fn reciprocal_power_storage() {
        let mut cache = RationalQuadraticAreaIntegralCache::default();
        let q = [r!(1), r!(0), r!(1)];
        let compute = |cache: &mut RationalQuadraticAreaIntegralCache, k| {
            cache.inverse_quadratic_power_integral(&q, &r!(4), k, &CurveContext::STRICT)
        };
        assert_eq!(
            refuse_workspace_for::<Real, _>(1, || compute(&mut cache, 1)),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(cache.retained_integral_count(), 1);
        assert!(cache.inverse_quadratic_power_integrals.is_empty());
        assert_eq!(
            interrupt_growth::<([Real; 3], Vec<Real>), _>(0, None, || compute(&mut cache, 1)),
            Err(CurveError::StorageUnavailable)
        );
        assert!(cache.inverse_quadratic_power_integrals.is_empty());
        let first = compute(&mut cache, 1).unwrap().unwrap();
        assert_eq!(first, Real::pi() * r!(1 / 4));
        assert_eq!(
            interrupt_growth::<Real, _>(0, None, || compute(&mut cache, 2)),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(cache.inverse_quadratic_power_integrals[0].1.len(), 1);
        assert_eq!(compute(&mut cache, 1), Ok(Some(first)));
        assert_eq!(
            compute(&mut cache, 2),
            Ok(Some(r!(1 / 4) + Real::pi() * r!(1 / 8)))
        );
    }

    /// Reject an invalid exponent before any term is computed. Interrupt
    /// base publication and subsequent growth on the same cache. Only
    /// fully evaluated terms can be reused after cancellation.
    #[test]
    fn interrupted_recurrence() {
        let mut cache = RationalQuadraticAreaIntegralCache::default();
        let q = [r!(1), r!(0), r!(1)];
        let compute = |cache: &mut RationalQuadraticAreaIntegralCache, k| {
            cache.inverse_quadratic_power_integral(&q, &r!(4), k, &CurveContext::STRICT)
        };
        for k in [0, (i32::MAX as usize + 3) / 2 + 1, usize::MAX] {
            assert_eq!(
                compute(&mut cache, k),
                Err(CurveError::InvalidBezierPolynomial)
            );
        }
        let cancelled = CurveError::UncertainFiniteCurveProjection {
            reason: crate::UncertaintyReason::BudgetExhausted,
        };
        for power in [1, 2] {
            let token = crate::CancellationToken::new();
            let observed = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let request = || compute(&mut cache, power);
                    let attempt = if power == 1 {
                        interrupt_growth::<([Real; 3], Real), _>(0, Some(token.clone()), request)
                    } else {
                        interrupt_growth::<Real, _>(0, Some(token.clone()), request)
                    };
                    assert_eq!(attempt, Err(cancelled.clone()));
                },
            );
            assert_eq!(
                observed.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(cache.retained_integral_count(), power - 1);
            if power == 2 {
                assert_eq!(cache.inverse_quadratic_power_integrals[0].1.len(), 1);
            }
            let actual = compute(&mut cache, power).unwrap().unwrap();
            let expected = if power == 1 {
                Real::pi() * r!(1 / 4)
            } else {
                r!(1 / 4) + Real::pi() * r!(1 / 8)
            };
            assert_eq!(
                actual.certified_eq_until(&expected, -128).as_bool(),
                Some(true)
            );
        }
    }
}
