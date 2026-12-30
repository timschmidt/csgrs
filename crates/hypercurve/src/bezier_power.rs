//! Ascending power rows shared by Bézier integrals and parallel equations.
//! Each combination retains explicit high zeros. Row reservations cover
//! coefficient slots. The exact scalars can allocate separately.

use crate::bezier_algebraic_image::quotient;
use crate::storage::{require_slots, workspace};
use crate::{CurveResult, Real};

/// Read a power coefficient, supplying zero beyond the stored degree.
pub(crate) fn coefficient(coefficients: &[Real], degree: usize) -> Real {
    coefficients.get(degree).cloned().unwrap_or_else(Real::zero)
}

/// Scale each coefficient in place in ascending order, preserving the full stored
/// length even for a zero scale.
pub(crate) fn polynomial_scaled(mut coefficients: Vec<Real>, scale: &Real) -> Vec<Real> {
    for entry in &mut coefficients {
        *entry = &*entry * scale;
    }
    coefficients
}

/// Scale an immutable row without touching its source. Reserve all
/// coefficient slots before multiplying, including the padded high zeros.
pub(crate) fn scaled_copy(coefficients: &[Real], scale: &Real) -> CurveResult<Vec<Real>> {
    let mut result = require_slots(workspace(coefficients.len()))?;
    result.extend(coefficients.iter().map(|value| value * scale));
    Ok(result)
}

/// Reserve the longer length before adding or subtracting in power order.
/// Supply each missing coefficient separately to preserve scalar dispatch.
fn combine(
    first: &[Real],
    second: &[Real],
    op: impl Fn(Real, Real) -> Real,
) -> CurveResult<Vec<Real>> {
    let len = first.len().max(second.len());
    let mut result = require_slots(workspace(len))?;
    result
        .extend((0..len).map(|degree| op(coefficient(first, degree), coefficient(second, degree))));
    Ok(result)
}

/// Add two ascending rows. Refusal discards the sum, including when
/// the expected leading coefficients cancel.
pub(crate) fn polynomial_sum(first: &[Real], second: &[Real]) -> CurveResult<Vec<Real>> {
    combine(first, second, |a, b| a + b)
}

/// Subtract the second row from the first with zero extension on
/// either side. A refused row gives no partial difference.
pub(crate) fn polynomial_difference(first: &[Real], second: &[Real]) -> CurveResult<Vec<Real>> {
    combine(first, second, |a, b| a - b)
}

/// Form x²+y² without trimming or testing signs. The coordinates can
/// have unequal degrees. A refused square or sum stops the construction.
pub(crate) fn squared_norm(x: &[Real], y: &[Real]) -> CurveResult<Vec<Real>> {
    polynomial_sum(
        &require_slots(quotient::product(x, x))?,
        &require_slots(quotient::product(y, y))?,
    )
}

/// Clear the denominator in D^n P(N/D) with n the stored degree of P.
/// Preserve the supplied width and power order for recursive field
/// reduction. Even a zero leading coefficient retains its D factor.
/// The caller still excludes poles and selects the correct root.
/// An empty P gives the constant zero. Each term requires both powers,
/// their product and an updated sum. Check work between terms and
/// before publishing. Refusal discards all progress.
pub(crate) fn projective_pullback(
    coefficients: &[Real],
    numerator: &[Real; 2],
    denominator: &[Real; 2],
) -> CurveResult<Vec<Real>> {
    use hypersolve::bivariate_arithmetic::{polynomial_add_scaled, polynomial_power};
    crate::policy::curve_result_with_work(|| {
        let mut sum = require_slots(crate::storage::singleton(Real::zero()))?;
        for (power, coefficient) in coefficients.iter().enumerate() {
            crate::policy::check_curve_work()?;
            let term = require_slots(quotient::product(
                &polynomial_power(numerator, power)?,
                &polynomial_power(denominator, coefficients.len() - 1 - power)?,
            ))?;
            sum = polynomial_add_scaled(&sum, &term, coefficient)?;
        }
        Ok(sum)
    })
}

#[cfg(test)]
mod tests {
    //! Check asymmetric padding and denominator factors independently of root selection.
    use super::*;
    use crate::CurveError;
    use crate::storage::{interrupt_workspace_for, refuse_workspace_for};

    /// A missing high term on either side contributes zero. A cancellation
    /// keeps the supplied cubic width even if all coefficients vanish.
    #[test]
    fn squared_norm_storage() {
        let x = [r!(2)];
        let y = [r!(1), r!(-1)];
        for (x, y) in [(&x[..], &y[..]), (&y[..], &x[..])] {
            let query = || squared_norm(x, y);
            for (len, skip) in [(1, 0), (3, 0), (3, 1)] {
                assert_eq!(
                    interrupt_workspace_for::<Real, _>(len, skip, None, query),
                    Err(CurveError::StorageUnavailable)
                );
            }
            assert_eq!(query().unwrap(), [r!(5), r!(-2), r!(1)]);
        }
        let p = [r!(1), r!(2), r!(3), r!(0)];
        assert_eq!(
            polynomial_difference(&p, &p).unwrap(),
            [0, 0, 0, 0].map(Real::from)
        );
    }

    /// With N = 1+2t and D = t−1, clearing u²−1 gives 3t²+6t.
    /// A padded cubic adds a factor D, including its zero at the pole.
    /// Neither result authorizes evaluating the original ratio at t = 1.
    #[test]
    fn projective_pullback_storage() {
        let n = [r!(1), r!(2)];
        let d = [r!(-1), r!(1)];
        let p = [r!(-1), r!(0), r!(1), r!(0)];
        let query = || projective_pullback(&p[..3], &n, &d);
        assert_eq!(
            refuse_workspace_for::<Real, _>(1, query),
            Err(CurveError::StorageUnavailable)
        );
        for skip in 0..3 {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(3, skip, None, query),
                Err(CurveError::StorageUnavailable)
            );
        }
        crate::test_support::after_denial(|| {
            for coefficients in [&p[..3], &p[..0]] {
                assert_eq!(
                    projective_pullback(coefficients, &n, &d),
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: crate::UncertaintyReason::BudgetExhausted
                    })
                );
            }
        });
        let image = query().unwrap();
        assert_eq!(image, [0, 6, 3].map(Real::from));
        assert_eq!(Real::eval_poly(&image, &Real::one()), r!(9));
        let padded = projective_pullback(&p, &n, &d).unwrap();
        assert_eq!(padded, [0, -6, 3, 3].map(Real::from));
        assert_eq!(Real::eval_poly(&padded, &Real::one()), r!(0));
        assert_eq!(projective_pullback(&[], &n, &d).unwrap(), [r!(0)]);
    }
}
