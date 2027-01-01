//! Replace a selected root with a proved linear or quadratic witness.
//! Numerical screening can skip a proposal. Only exact replay admits it.

use super::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    IsolatedRootInterval, PredicatePolicy, Real, compare_reals, copy_row,
    validate_algebraic_root_representation,
};
use crate::classification::{UncertaintyReason, check_arithmetic_work};
use crate::integer_interpolation::reserved_row;

/// Retains an exact scalar witness for a selected linear or quadratic root,
/// or an exactly proved low-degree factor of a higher-degree polynomial.
///
/// Low-degree roots come directly from the coefficients, independent of the
/// isolating interval's width. A higher-degree source with a retained rational
/// point can use it directly after strict replay. Otherwise approximation proposes
/// a rational linear or quadratic factor. Exact incidence or monic division
/// and STRICT interval validation prove it. A floating screen may miss a
/// factor, so absence of a witness cannot establish irreducibility.
/// Quadratic proposals use both zero and the polynomial
/// root mean as their center, retaining translated factors without expansion.
/// A validated genuinely rational witness retains its monic linear equation
/// so later quotient reduction can eliminate that selected source entirely.
///
/// Direct candidates and proposal centers need at most two slots. No
/// candidate list is allocated. This optional optimization returns `None`
/// when the evidence, search or storage is unavailable or work stops.
/// No conclusion about the root follows from absence. Retry with the
/// original source in a fresh work scope. The caller supplies the
/// isolation proof for an interval-only source. Checked rows cover the
/// floating screen, modular and exact division and output equation.
/// Scalar arithmetic and validation can allocate separately.
pub fn compact_algebraic_root_low_degree_witness(
    root: &AlgebraicRootRepresentation,
) -> Option<AlgebraicRootRepresentation> {
    selected_root_compaction(root).ok().flatten()
}

/// Distinguish refused proof storage from an absent witness. Callers
/// building a shared source table need that distinction to avoid using
/// an unplanned fallback equation. Propagate cancellation even if a
/// witness was just certified or no candidate passed the screen.
pub(crate) fn selected_root_compaction(
    root: &AlgebraicRootRepresentation,
) -> Result<Option<AlgebraicRootRepresentation>, UncertaintyReason> {
    check_arithmetic_work()?;
    let selected = propose_witness(root);
    check_arithmetic_work()?;
    selected
}

/// Try direct witnesses before searching for a rational or quadratic
/// factor. Validate the source once, on demand, before accepting a point.
fn propose_witness(
    root: &AlgebraicRootRepresentation,
) -> Result<Option<AlgebraicRootRepresentation>, UncertaintyReason> {
    if !root.is_valid() || root.polynomial_coefficients.len() < 2 {
        return Ok(None);
    }
    // Candidate selection relies on a STRICT isolating interval. Prove it
    // only once a proposed witness exists: for high-degree roots without a
    // low-degree factor that validation dominates, and no proposal is used
    // before it succeeds.
    let strictly_valid = std::cell::OnceCell::new();
    let strictly_valid = || {
        *strictly_valid.get_or_init(|| {
            validate_algebraic_root_representation(root, PredicatePolicy::STRICT).status
                == AlgebraicRootValidationStatus::Valid
        })
    };
    if root.polynomial_coefficients.len() > 3
        && let Some(point) = root
            .exact_point_witness()
            .filter(|point| point.exact_rational_ref().is_some())
    {
        if !strictly_valid() {
            return Ok(None);
        }
        let factor = [-point, Real::one()];
        return compact_selected_root_from_candidates(root, &factor, [point.clone()]);
    }
    let direct = (|| match root.polynomial_coefficients.as_slice() {
        [constant, linear] => Some(((-constant / linear).ok()?, None)),
        [constant, linear, quadratic] => {
            let center = (-linear / (Real::from(2) * quadratic)).ok()?;
            let radius = (&center * &center - (constant / quadratic).ok()?)
                .sqrt()
                .ok()?;
            Some((&center - &radius, Some(center + radius)))
        }
        _ => None,
    })();
    if let Some((first, second)) = direct {
        if !strictly_valid() {
            return Ok(None);
        }
        return compact_selected_root_from_candidates(
            root,
            &root.polynomial_coefficients,
            std::iter::once(first).chain(second),
        );
    }
    let Some(lower) = root.interval.lower.to_f64_lossy() else {
        return Ok(None);
    };
    let Some(upper) = root.interval.upper.to_f64_lossy() else {
        return Ok(None);
    };
    if !lower.is_finite() || !upper.is_finite() {
        return Ok(None);
    }
    let build_screen = || {
        coefficient_images(&root.polynomial_coefficients, |coefficient| {
            coefficient.to_f64_lossy().filter(|value| value.is_finite())
        })
    };
    let mut screen = build_screen()?;
    if let Some(witness) = exact_bounded_denominator_root_in_interval(
        &root.polynomial_coefficients,
        &root.interval,
        64,
        lower,
        upper,
        screen.as_deref(),
    )? {
        // The rational proof can finish without keeping a degree-sized
        // screen live alongside the source replay and output equation.
        drop(screen);
        let factor = [-witness.clone(), Real::one()];
        if !strictly_valid() {
            return Ok(None);
        }
        if let Some(compact) = compact_selected_root_from_candidates(root, &factor, [witness])? {
            return Ok(Some(compact));
        }
        // A rational candidate can be an excluded lower endpoint.
        // The selected root may still lie on a quadratic factor.
        screen = build_screen()?;
    }
    let midpoint = lower / 2.0 + upper / 2.0;
    // The mean of the polynomial's roots is a cheap second origin. This
    // makes the existing pure-quadratic proposal work for translated even
    // eliminants too, without enumerating arbitrary pairs of coefficients.
    // A proposal never supplies evidence: exact division and selected-root
    // validation below still prove the factor and its owned branch.
    let degree = root.polynomial_coefficients.len() - 1;
    let leading = &root.polynomial_coefficients[degree];
    let next = &root.polynomial_coefficients[degree - 1];
    let mean = if leading.exact_rational_ref().is_some()
        && next.exact_rational_ref().is_some()
        && let Ok(center) = -next / (Real::from(degree as u128) * leading)
        && center
            .exact_rational_ref()
            .is_some_and(|value| !value.is_zero())
    {
        Some(center)
    } else {
        None
    };
    for center in std::iter::once(Real::zero()).chain(mean) {
        let Some(center_approximation) = center.to_f64_lossy().filter(|value| value.is_finite())
        else {
            continue;
        };
        let displaced = midpoint - center_approximation;
        let square = displaced * displaced;
        for denominator in 1_i64..=64 {
            check_arithmetic_work()?;
            let numerator = (square * denominator as f64).round();
            if !numerator.is_finite() || numerator < 0.0 || numerator > i64::MAX as f64 {
                continue;
            }
            let Ok(rational) = hyperreal::Rational::fraction(numerator as i64, denominator as u64)
            else {
                return Ok(None);
            };
            let radius_squared = Real::new(rational);
            let factor = [
                &center * &center - &radius_squared,
                Real::from(-2) * &center,
                Real::one(),
            ];
            if let Some(images) = &screen {
                let root_offset = (numerator / denominator as f64).sqrt();
                if polynomial_clearly_nonzero_at(images, center_approximation + root_offset)
                    && polynomial_clearly_nonzero_at(images, center_approximation - root_offset)
                {
                    continue;
                }
            }
            if modular_divisibility_excluded(&root.polynomial_coefficients, &factor)?
                || !exact_polynomial_divides(&root.polynomial_coefficients, &factor)?
            {
                continue;
            }
            if !strictly_valid() {
                return Ok(None);
            }
            let Ok(radius) = radius_squared.sqrt() else {
                return Ok(None);
            };
            if let Some(compact) = compact_selected_root_from_candidates(
                root,
                &factor,
                [&center - &radius, &center + radius],
            )? {
                return Ok(Some(compact));
            }
        }
    }
    Ok(None)
}

/// Require one distinct candidate in the owned `(lower, upper]` interval.
/// A stored point or two coincident bounds select a singleton instead.
/// Unresolved ordering or two different owned candidates declines the shortcut.
fn owned_candidate(
    source: &AlgebraicRootRepresentation,
    candidates: impl IntoIterator<Item = Real>,
) -> Option<Real> {
    let lower = source
        .exact_point_witness()
        .unwrap_or(&source.interval.lower);
    let upper = source
        .exact_point_witness()
        .unwrap_or(&source.interval.upper);
    let singleton =
        compare_reals(lower, upper, PredicatePolicy::STRICT).value()? == std::cmp::Ordering::Equal;
    let mut selected = None;
    for witness in candidates {
        let lower_order = compare_reals(lower, &witness, PredicatePolicy::STRICT).value()?;
        if lower_order == std::cmp::Ordering::Greater
            || (lower_order == std::cmp::Ordering::Equal && !singleton)
            || compare_reals(&witness, upper, PredicatePolicy::STRICT).value()?
                == std::cmp::Ordering::Greater
        {
            continue;
        }
        if let Some(previous) = &selected
            && compare_reals(previous, &witness, PredicatePolicy::STRICT).value()?
                != std::cmp::Ordering::Equal
        {
            return None;
        }
        selected = Some(witness);
    }
    selected
}

/// Replay the selected point against the supplied source equation or
/// proved factor. Keep its source identifiers even when a rational
/// point permits replacing the equation with a monic linear one.
fn compact_selected_root_from_candidates(
    source: &AlgebraicRootRepresentation,
    polynomial: &[Real],
    candidates: impl IntoIterator<Item = Real>,
) -> Result<Option<AlgebraicRootRepresentation>, UncertaintyReason> {
    let Some(witness) = owned_candidate(source, candidates) else {
        return Ok(None);
    };
    let polynomial_coefficients = copy_row(polynomial)?;
    let mut compact = AlgebraicRootRepresentation {
        constraint_index: source.constraint_index,
        symbol: source.symbol,
        interval_index: source.interval_index,
        polynomial_coefficients,
        interval: IsolatedRootInterval {
            lower: witness.clone(),
            upper: witness.clone(),
            exact_root: Some(witness),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    compact.validation = validate_algebraic_root_representation(&compact, PredicatePolicy::STRICT);
    if !compact.is_valid() {
        return Ok(None);
    }
    if let Some(witness) = compact
        .exact_point_witness()
        .filter(|value| value.exact_rational_ref().is_some())
        .cloned()
    {
        // STRICT validation above proves the original equation at the
        // selected point. Its rational payload gives a smaller defining
        // equation without making future operations rediscover that root.
        // Every candidate equation already has at least two coefficients.
        compact.polynomial_coefficients.clear();
        compact
            .polynomial_coefficients
            .extend([-witness, Real::one()]);
    }
    Ok(Some(compact))
}

/// Proves that a monic `factor` does not divide `polynomial` over the
/// rationals, using their reductions modulo the prime `2^61 - 1`.
///
/// When every coefficient is a rational whose reduced denominator is prime to
/// the modulus, division by a monic factor keeps each quotient coefficient
/// integral at the modulus, so exact divisibility over the rationals implies
/// divisibility of the reductions. A nonzero reduced remainder is therefore
/// an exact non-divisibility proof. Returns `false` when that implication is
/// unavailable or the reductions divide. Only exact division can then decide.
/// A refused residue row or stopped work interrupts the proof.
pub(super) fn modular_divisibility_excluded(
    polynomial: &[Real],
    factor: &[Real],
) -> Result<bool, UncertaintyReason> {
    /// Mersenne prime defining the field used to disprove rational divisibility.
    const MODULUS: u64 = (1 << 61) - 1;
    /// Reduce a widened product without overflowing either residue.
    fn multiply(left: u64, right: u64) -> u64 {
        ((u128::from(left) * u128::from(right)) % u128::from(MODULUS)) as u64
    }
    /// Invert a nonzero residue by Fermat’s little theorem.
    fn inverse(value: u64) -> u64 {
        let (mut base, mut exponent, mut result) = (value, MODULUS - 2, 1_u64);
        while exponent > 0 {
            if exponent & 1 == 1 {
                result = multiply(result, base);
            }
            base = multiply(base, base);
            exponent >>= 1;
        }
        result
    }
    /// Map an explicit rational into the prime field if its denominator is a unit.
    fn reduce(value: &Real) -> Option<u64> {
        let rational = value.exact_rational_ref()?;
        let modulus = num::BigUint::from(MODULUS);
        let denominator = num::ToPrimitive::to_u64(&(rational.denominator() % &modulus))?;
        if denominator == 0 {
            return None;
        }
        let numerator = num::ToPrimitive::to_u64(&(rational.numerator() % &modulus))?;
        let numerator = if rational.is_negative() {
            (MODULUS - numerator) % MODULUS
        } else {
            numerator
        };
        Some(multiply(numerator, inverse(denominator)))
    }
    if polynomial.len() < factor.len() || factor.last() != Some(&Real::one()) {
        return Ok(false);
    }
    let Some(mut remainder) = coefficient_images(polynomial, reduce)? else {
        return Ok(false);
    };
    let Some(factor) = coefficient_images(factor, reduce)? else {
        return Ok(false);
    };
    let factor_degree = factor.len() - 1;
    for degree in (factor_degree..remainder.len()).rev() {
        check_arithmetic_work()?;
        let coefficient = remainder[degree];
        for (factor_index, factor_coefficient) in factor.iter().enumerate() {
            let index = degree - factor_degree + factor_index;
            remainder[index] =
                (remainder[index] + MODULUS - multiply(coefficient, *factor_coefficient)) % MODULUS;
        }
    }
    Ok(remainder[..factor_degree]
        .iter()
        .any(|coefficient| *coefficient != 0))
}

/// Divide by a monic proposed factor and require each remainder coefficient
/// below its degree to be an explicit rational zero. A stopped proof
/// cannot accept a factor. A refused dividend is a storage error.
pub(super) fn exact_polynomial_divides(
    polynomial: &[Real],
    factor: &[Real],
) -> Result<bool, UncertaintyReason> {
    if polynomial.len() < factor.len() || factor.last() != Some(&Real::one()) {
        return Ok(false);
    }
    let factor_degree = factor.len() - 1;
    let mut remainder = copy_row(polynomial)?;
    for degree in (factor_degree..remainder.len()).rev() {
        check_arithmetic_work()?;
        let coefficient = remainder[degree].clone();
        for (factor_degree_index, factor_coefficient) in factor.iter().enumerate() {
            let index = degree - factor_degree + factor_degree_index;
            remainder[index] = remainder[index].clone() - &coefficient * factor_coefficient;
        }
    }
    Ok(remainder[..factor_degree].iter().all(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(|coefficient| coefficient.is_zero())
    }))
}

/// Screen optional candidates using finite binary64 Horner values for both
/// the polynomial and its absolute coefficient scale. A residual larger than
/// 1e-9 times that scale skips the candidate. Neither outcome certifies a
/// sign or root. Acceptance still requires exact replay, and skipping a
/// proposal leaves the original algebraic carrier available.
fn polynomial_clearly_nonzero_at(coefficients: &[f64], x: f64) -> bool {
    let (mut value, mut scale) = (0.0_f64, 0.0_f64);
    for coefficient in coefficients.iter().rev() {
        value = value * x + coefficient;
        scale = scale * x.abs() + coefficient.abs();
    }
    value.is_finite() && scale.is_finite() && value.abs() > 1e-9 * scale
}

/// Reserve a complete screen before converting coefficients. A missing
/// image disables this filter. Refused storage and cancellation stop
/// compaction. The same rule applies to binary64 and residue images.
fn coefficient_images<T>(
    coefficients: &[Real],
    convert: impl Fn(&Real) -> Option<T>,
) -> Result<Option<Vec<T>>, UncertaintyReason> {
    let mut images = reserved_row(coefficients.len())?;
    for coefficient in coefficients {
        check_arithmetic_work()?;
        let Some(value) = convert(coefficient) else {
            return Ok(None);
        };
        images.push(value);
    }
    Ok(Some(images))
}

/// Propose rationals near the floating midpoint up to the denominator cap.
/// Check containment in the closed bounds and exact polynomial incidence.
/// The caller supplies finite binary64 endpoint images and checks the
/// final half-open ownership. A stopped search propagates the work denial.
fn exact_bounded_denominator_root_in_interval(
    polynomial_coefficients: &[Real],
    interval: &IsolatedRootInterval,
    max_denominator: i64,
    lower: f64,
    upper: f64,
    screen: Option<&[f64]>,
) -> Result<Option<Real>, UncertaintyReason> {
    let midpoint = lower / 2.0 + upper / 2.0;
    for denominator in 1..=max_denominator {
        check_arithmetic_work()?;
        let numerator = (midpoint * denominator as f64).round();
        if !numerator.is_finite() || numerator < i64::MIN as f64 || numerator > i64::MAX as f64 {
            continue;
        }
        let Ok(rational) = hyperreal::Rational::fraction(numerator as i64, denominator as u64)
        else {
            return Ok(None);
        };
        let candidate = Real::new(rational);
        if candidate
            .to_f64_lossy()
            .is_none_or(|candidate| candidate < lower || candidate > upper)
        {
            continue;
        }
        if let Some(images) = screen
            && candidate
                .to_f64_lossy()
                .is_some_and(|candidate| polynomial_clearly_nonzero_at(images, candidate))
        {
            continue;
        }
        if !matches!(
            compare_reals(&interval.lower, &candidate, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) || !matches!(
            compare_reals(&candidate, &interval.upper, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            continue;
        }
        let value = polynomial_coefficients
            .iter()
            .rev()
            .fold(Real::zero(), |value, coefficient| {
                value * &candidate + coefficient
            });
        if value
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
        {
            return Ok(Some(candidate));
        }
    }
    Ok(None)
}
