//! Cusp equations on the source chart of an oriented parallel.
//! The caller checks the original denominator and source regularity.
//! A refused coefficient row returns a storage error before root selection.

use super::*;
use hypersolve::bivariate_arithmetic::polynomial_product_difference;

/// Form S = Hₓ² + Hᵧ² for the tangent numerator H. For rational sources
/// this equals squared speed times W⁴ where W is nonzero.
pub(in crate::bezier_offset) fn parallel_speed_squared_polynomial(
    differential: &BezierParallelDifferential2,
) -> CurveResult<Vec<Real>> {
    squared_norm(&differential.tangent_x, &differential.tangent_y)
}

/// Form K = d W² (H′ₓ Hᵧ − H′ᵧ Hₓ) in source order. Polynomial sources
/// omit W². Keep the distance sign and all high zeros when scaling.
pub(in crate::bezier_offset) fn parallel_signed_curvature_polynomial(
    differential: &BezierParallelDifferential2,
    weight: Option<&[Real]>,
    distance: &Real,
) -> CurveResult<Vec<Real>> {
    let cross = polynomial_product_difference(
        &differential.tangent_derivative_x,
        &differential.tangent_y,
        &differential.tangent_derivative_y,
        &differential.tangent_x,
    )
    .ok_or(CurveError::StorageUnavailable)?;
    let weighted = match weight {
        Some(w) => require_slots(quotient::product(
            &require_slots(quotient::product(w, w))?,
            &cross,
        ))?,
        None => cross,
    };
    Ok(polynomial_scaled(weighted, distance))
}

/// Compute K² − S³ in this order. On a regular span a root represents
/// a cusp only when K is negative. The opposite sign selects the other
/// normal sheet. Keep a zero row for callers testing complete collapse.
pub(in crate::bezier_offset) fn parallel_cusp_residual(
    curvature: &[Real],
    speed_squared: &[Real],
) -> CurveResult<Vec<Real>> {
    polynomial_difference(
        &require_slots(quotient::product(curvature, curvature))?,
        &polynomial_power(speed_squared, 3)?,
    )
}

/// Solves polynomial-quadratic parallel cusps in the canonical scalar tower.
///
/// A quadratic source has affine tangent, quadratic speed squared `S(t)`, and
/// constant signed curvature term `K=d(P'' x P')`.  On a regular source the
/// selected cusp equation is `K + S(t)^(3/2)=0`.  It has no solution for
/// nonnegative `K`; for negative `K` it reduces exactly to the quadratic
/// `S(t)-cuberoot(K^2)=0`.  Solving that equation directly avoids retaining the
/// degree-six polynomial introduced by squaring.  The linear/quadratic formula
/// is itself the exact construction certificate; it does not ask a generic
/// scalar equality predicate to rediscover cancellation in nested radicals.
/// An unresolved coefficient or discriminant sign declines this shortcut.
/// The caller admits candidate parameters to its selected range.
/// A refused copy or root row stops the shortcut with a storage error.
pub(in crate::bezier_offset) fn exact_quadratic_parallel_cusp_candidates(
    speed_squared: &[Real],
    signed_curvature_term: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<Real>>> {
    let curvature =
        polynomial_trim_structural_zeros(require_slots(storage::copy(signed_curvature_term))?);
    let [curvature] = curvature.as_slice() else {
        return Ok(None);
    };
    match real_sign(curvature, policy) {
        Some(RealSign::Positive | RealSign::Zero) => return Ok(Some(Vec::new())),
        Some(RealSign::Negative) => {}
        None => return Ok(None),
    }
    let target_speed_squared = (curvature * curvature).root_n(3)?;
    let mut equation = require_slots(storage::copy(speed_squared))?;
    if equation.is_empty() {
        // The zero polynomial cannot equal the positive target.
        return Ok(Some(Vec::new()));
    }
    equation[0] = &equation[0] - target_speed_squared;
    let equation = polynomial_trim_structural_zeros(equation);
    let candidates = match equation.as_slice() {
        [constant] => match real_sign(constant, policy) {
            Some(RealSign::Positive | RealSign::Negative) => Vec::new(),
            Some(RealSign::Zero) | None => return Ok(None),
        },
        [constant, linear] => match real_sign(linear, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {
                require_slots(storage::singleton(((-constant.clone()) / linear)?))?
            }
            Some(RealSign::Zero) | None => return Ok(None),
        },
        [constant, linear, quadratic] => {
            match real_sign(quadratic, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {}
                Some(RealSign::Zero) | None => return Ok(None),
            }
            let discriminant = linear * linear - Real::from(4_i8) * quadratic * constant;
            match real_sign(&discriminant, policy) {
                Some(RealSign::Negative) => Vec::new(),
                Some(RealSign::Zero) => require_slots(storage::singleton(
                    ((-linear.clone()) / (Real::from(2_i8) * quadratic))?,
                ))?,
                Some(RealSign::Positive) => {
                    let denominator = Real::from(2_i8) * quadratic;
                    let vertex = ((-linear.clone()) / &denominator)?;
                    let delta = (discriminant / (&denominator * &denominator))?.sqrt()?;
                    let mut roots = require_slots(storage::workspace(2))?;
                    roots.extend([&vertex - &delta, vertex + delta]);
                    roots
                }
                None => return Ok(None),
            }
        }
        _ => return Ok(None),
    };
    // These represented values carry the selected unsquared cusp identity.
    // The consuming range owns admission; pointwise derivative replay needs
    // the identity without discovering roots on an unrelated interval.
    Ok(Some(candidates))
}
