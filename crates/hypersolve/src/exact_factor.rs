//! Exact rational roots, bivariate square roots, bilinear factorizations and
//! constraint resultants for parameter polynomials.
//!
//! Coefficients use ascending powers. Bivariate rows index powers of
//! the first variable and entries within a row index the second. Lifts
//! add an outer axis whose coefficients are these bivariate grids.
//! Unless stated otherwise a failed search or undecided strict sign
//! leaves the proposed identity open. Proposal counts bound only the
//! indicated search loops. The three direct factor searches observe
//! the enclosing work scope without charging a promotion. Cancellation
//! or an earlier work denial precludes both a factor and a search miss.
//! Exact scalar operations and ordinary vector
//! allocations have no module-wide work or memory budget.

use hyperreal::{Real, RealSign};
use num::{BigInt, BigUint, Integer, One, Signed, ToPrimitive};
use std::collections::TryReserveError;

use crate::bivariate_arithmetic::*;
use crate::curve_resultant::{
    BivariatePolynomial, divide_bivariate_for_proof, divide_polynomial_for_proof, zero_grid,
};
use crate::curve_resultant::{PolynomialProofError, factor_row};
use crate::integer_interpolation::reserved_row;
use crate::real_interval::strict_real_sign;
use crate::root_isolation::{copy_row, gcd_for_proof};
use crate::work_budget::check_work;

/// Poll before touching the coefficients and after the final proof step.
/// A recorded denial takes precedence even if the proposal was declined
/// or a scratch reservation failed before the next poll.
fn checked_factor<T>(
    propose: impl FnOnce() -> Result<Option<T>, PolynomialProofError>,
) -> Result<Option<T>, PolynomialProofError> {
    check_work()?;
    let result = propose();
    check_work()?;
    result
}

/// Search for a nonzero rational root using divisors of the primitive integer
/// coefficients. Supply ascending powers with a nonzero constant and leading
/// coefficient. Each of those two magnitudes must be at most one billion after
/// clearing denominators and content. Try coprime ratios in ascending
/// numerator then denominator order, positive before negative. Test each
/// against the original polynomial. `Ok(None)` also covers a coefficient
/// without a stored rational value or an input outside these limits.
///
/// A refused rational, integer or divisor table gives
/// [`PolynomialProofError::StorageUnavailable`]. Poll the enclosing
/// work scope between stages, during trial division and between ratio
/// pairs. This does not bound one evaluation or an integer operation.
pub fn exact_rational_polynomial_root(
    polynomial: &[Real],
) -> Result<Option<Real>, PolynomialProofError> {
    checked_factor(|| {
        /// Largest primitive constant or leading magnitude admitted to trial divisor enumeration.
        const MAX_RATIONAL_ROOT_FACTOR: u64 = 1_000_000_000;

        if polynomial.len() < 2 {
            return Ok(None);
        }
        let mut coefficients = reserved_row(polynomial.len())?;
        for term in polynomial {
            let Some(value) = term.exact_rational() else {
                return Ok(None);
            };
            coefficients.push(value);
        }
        check_work()?;
        let common_denominator = coefficients
            .iter()
            .fold(BigUint::one(), |common, coefficient| {
                common.lcm(coefficient.denominator())
            });
        check_work()?;
        let mut integer_coefficients = reserved_row(coefficients.len())?;
        integer_coefficients.extend(coefficients.iter().map(|coefficient| {
            let scale = &common_denominator / coefficient.denominator();
            let magnitude = BigInt::from(coefficient.numerator().clone()) * BigInt::from(scale);
            if coefficient.is_negative() {
                -magnitude
            } else {
                magnitude
            }
        }));
        check_work()?;
        let content = integer_coefficients
            .iter()
            .fold(BigInt::from(0_i8), |content, coefficient| {
                content.gcd(coefficient)
            })
            .abs();
        if content != BigInt::from(0_i8) && content != BigInt::from(1_i8) {
            for coefficient in &mut integer_coefficients {
                *coefficient /= &content;
            }
        }
        let (Some(constant), Some(leading)) = (
            integer_coefficients[0].abs().to_u64(),
            integer_coefficients[polynomial.len() - 1].abs().to_u64(),
        ) else {
            return Ok(None);
        };
        if constant == 0
            || leading == 0
            || constant > MAX_RATIONAL_ROOT_FACTOR
            || leading > MAX_RATIONAL_ROOT_FACTOR
        {
            return Ok(None);
        }
        check_work()?;
        let numerators = positive_divisors(constant)?;
        let denominators = positive_divisors(leading)?;
        for numerator in numerators {
            for factor_denominator in &denominators {
                check_work()?;
                if numerator.gcd(factor_denominator) != 1 {
                    continue;
                }
                let Ok(numerator) = i64::try_from(numerator) else {
                    return Ok(None);
                };
                for signed_numerator in [numerator, -numerator] {
                    let Ok(ratio) =
                        hyperreal::Rational::fraction(signed_numerator, *factor_denominator)
                    else {
                        return Ok(None);
                    };
                    let candidate = Real::new(ratio);
                    if Real::eval_poly(polynomial, &candidate).definitely_zero() {
                        return Ok(Some(candidate));
                    }
                }
            }
        }
        Ok(None)
    })
}

/// Exact support of a nonzero bivariate polynomial: its degree in each
/// parameter, then the powers and coefficient of its lexicographically
/// leading term `(first_degree, second_degree, first, second, coefficient)`.
pub type BivariateNonzeroMetadata = (usize, usize, usize, usize, Real);

/// Returns the exact support of a bivariate polynomial: `Some(None)` when it
/// is exactly zero, and `None` when a coefficient sign is undecided.
#[cold]
#[inline(never)]
pub fn bivariate_exact_nonzero_metadata(
    polynomial: &BivariatePolynomial,
) -> Option<Option<BivariateNonzeroMetadata>> {
    let mut first_degree = 0;
    let mut second_degree = 0;
    let mut leading = None;
    for (first, row) in polynomial.coefficients.iter().enumerate() {
        for (second, coefficient) in row.iter().enumerate() {
            match strict_real_sign(coefficient)? {
                RealSign::Zero => {}
                RealSign::Negative | RealSign::Positive => {
                    first_degree = first_degree.max(first);
                    second_degree = second_degree.max(second);
                    if leading.as_ref().is_none_or(|(old_first, old_second, _)| {
                        (first, second) > (*old_first, *old_second)
                    }) {
                        leading = Some((first, second, coefficient.clone()));
                    }
                }
            }
        }
    }
    Some(leading.map(|(first, second, coefficient)| {
        (first_degree, second_degree, first, second, coefficient)
    }))
}

/// Subtract the square of the new term and twice its product with the
/// previous root from the residual, then commit the term. The caller
/// supplies rectangular grids large enough for every product. A failed
/// slot or sign check may leave the scratch residual partly updated.
#[cold]
#[inline(never)]
fn bivariate_square_root_add_term(
    residual: &mut BivariatePolynomial,
    root: &mut BivariatePolynomial,
    first: usize,
    second: usize,
    coefficient: Real,
) -> Option<()> {
    if strict_real_sign(root.coefficients.get(first)?.get(second)?)? != RealSign::Zero {
        return None;
    }
    let twice = Real::from(2_i8);
    for (old_first, row) in root.coefficients.iter().enumerate() {
        for (old_second, old_coefficient) in row.iter().enumerate() {
            if strict_real_sign(old_coefficient)? == RealSign::Zero {
                continue;
            }
            residual.coefficients[old_first + first][old_second + second] -=
                &twice * old_coefficient * &coefficient;
        }
    }
    residual.coefficients[first.checked_mul(2)?][second.checked_mul(2)?] -=
        &coefficient * &coefficient;
    root.coefficients[first][second] = coefficient;
    Some(())
}

/// Recover a polynomial square root with positive leading coefficient,
/// returning the constant zero polynomial for zero input.
///
/// Each step cancels the leading residual term. Success requires the
/// entire residual to vanish under strict sign checks. Odd degrees,
/// failed scalar operations and unresolved signs give `Ok(None)`. This is
/// a sufficient square test. A refused residual or root grid returns
/// [`PolynomialProofError::StorageUnavailable`], including for zero.
/// Check shared work before and after the search and between recovered
/// terms. A single support scan still visits the entire stored grid.
#[cold]
#[inline(never)]
pub fn bivariate_exact_square_root(
    polynomial: &BivariatePolynomial,
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    checked_factor(|| {
        let Some(metadata) = bivariate_exact_nonzero_metadata(polynomial) else {
            return Ok(None);
        };
        let Some((first_degree, second_degree, leading_first, leading_second, leading_square)) =
            metadata
        else {
            return Ok(Some(BivariatePolynomial::new(independent_zero_grid(1, 1)?)));
        };
        if !first_degree.is_multiple_of(2)
            || !second_degree.is_multiple_of(2)
            || !leading_first.is_multiple_of(2)
            || !leading_second.is_multiple_of(2)
        {
            return Ok(None);
        }
        check_work()?;
        let root_first_count = first_degree / 2 + 1;
        let root_second_count = second_degree / 2 + 1;
        let mut residual =
            BivariatePolynomial::new(independent_zero_grid(first_degree + 1, second_degree + 1)?);
        for (target, source) in residual
            .coefficients
            .iter_mut()
            .zip(&polynomial.coefficients)
        {
            for (target, source) in target.iter_mut().zip(source) {
                *target = source.clone();
            }
        }
        check_work()?;
        let root =
            BivariatePolynomial::new(independent_zero_grid(root_first_count, root_second_count)?);
        Ok(cancel_square_terms(
            residual,
            root,
            leading_first,
            leading_second,
            leading_square,
        ))
    })
}

/// Cancel the square from its leading term down in the preallocated
/// grids. Each new term consumes a distinct root slot. Reject an
/// unproved scalar operation, a repeated slot or any nonzero remainder.
/// A stopped iteration also exits here. The enclosing `checked_factor`
/// reads the recorded denial before interpreting the optional result.
fn cancel_square_terms(
    mut residual: BivariatePolynomial,
    mut root: BivariatePolynomial,
    leading_first: usize,
    leading_second: usize,
    leading_square: Real,
) -> Option<BivariatePolynomial> {
    let root_first_count = root.coefficients.len();
    let root_second_count = root.coefficients[0].len();
    let leading = leading_square.clone().sqrt().ok()?;
    if strict_real_sign(&(&leading * &leading - leading_square))? != RealSign::Zero {
        return None;
    }
    let root_leading_first = leading_first / 2;
    let root_leading_second = leading_second / 2;
    bivariate_square_root_add_term(
        &mut residual,
        &mut root,
        root_leading_first,
        root_leading_second,
        leading.clone(),
    )?;
    let twice_leading = Real::from(2_i8) * &leading;
    for _ in 1..root_first_count.checked_mul(root_second_count)? {
        check_work().ok()?;
        let Some((_, _, residual_first, residual_second, residual_coefficient)) =
            bivariate_exact_nonzero_metadata(&residual)?
        else {
            return Some(root);
        };
        let next_first = residual_first.checked_sub(root_leading_first)?;
        let next_second = residual_second.checked_sub(root_leading_second)?;
        if next_first >= root_first_count || next_second >= root_second_count {
            return None;
        }
        let coefficient = (residual_coefficient / &twice_leading).ok()?;
        bivariate_square_root_add_term(
            &mut residual,
            &mut root,
            next_first,
            next_second,
            coefficient,
        )?;
    }
    bivariate_exact_nonzero_metadata(&residual)?
        .is_none()
        .then_some(root)
}

/// Evaluate each row at `second`, then combine the results by Horner
/// evaluation at `first`. Empty rows and an empty grid contribute zero.
/// The result is an exact scalar expression without a sign decision.
#[cold]
#[inline(never)]
pub fn bivariate_evaluate_exact(
    polynomial: &BivariatePolynomial,
    first: &Real,
    second: &Real,
) -> Real {
    polynomial
        .coefficients
        .iter()
        .rev()
        .fold(Real::zero(), |value, row| {
            value * first + Real::eval_poly(row, second)
        })
}

/// Exact specializations can reject, but never assert, a global repeated
/// cubic factor. A genuine repeated factor makes the discriminant relation
/// vanish identically at every probe. Multiple cheap probes avoid constructing
/// the full bivariate invariants when one accidental specialization vanishes.
#[cold]
#[inline(never)]
pub fn cubic_specialization_rejects_repeated_factor(
    coefficients: [&BivariatePolynomial; 4],
) -> bool {
    [(1_i8, 2_i8), (0, 0), (0, 1), (1, 0), (-1, 2)]
        .into_iter()
        .any(|(first, second)| {
            let first = Real::from(first);
            let second = Real::from(second);
            let [constant, linear, quadratic, cubic] = coefficients
                .map(|coefficient| bivariate_evaluate_exact(coefficient, &first, &second));
            let cubic_square = &cubic * &cubic;
            let delta_zero = &quadratic * &quadratic - Real::from(3_i8) * &cubic * &linear;
            let delta_one = Real::from(2_i8) * &quadratic * &quadratic * &quadratic
                - Real::from(9_i8) * &cubic * &quadratic * &linear
                + Real::from(27_i8) * &cubic_square * &constant;
            let discriminant_relation = &delta_one * &delta_one
                - Real::from(4_i8) * &delta_zero * &delta_zero * &delta_zero;
            matches!(
                strict_real_sign(&discriminant_relation),
                Some(RealSign::Negative | RealSign::Positive)
            )
        })
}

/// A bounded rational-root search on one univariate specialization.
#[derive(Default)]
struct RationalRootSearch {
    /// Roots removed by exact division, in discovery order with multiplicity.
    roots: Vec<Real>,
    /// Remaining factor after removing those roots. An empty search supplies no exclusion evidence.
    residual: Vec<Real>,
}

/// Divide out each rational root found, retaining multiplicity and the undivided
/// residual. The search can stop with rational roots still in that residual.
/// A refused row discards all previously removed roots.
#[cold]
#[inline(never)]
fn exact_rational_univariate_roots(
    mut polynomial: Vec<Real>,
) -> Result<Option<RationalRootSearch>, PolynomialProofError> {
    let mut roots = reserved_row(polynomial.len().saturating_sub(1))?;
    loop {
        while polynomial.len() > 1 {
            match strict_real_sign(&polynomial[polynomial.len() - 1]) {
                Some(RealSign::Zero) => {
                    polynomial.pop();
                }
                Some(_) => break,
                None => return Ok(None),
            }
        }
        if polynomial.len() <= 1 {
            break;
        }
        let root = match strict_real_sign(&polynomial[0]) {
            None => return Ok(None),
            Some(RealSign::Zero) => Real::zero(),
            Some(_) => {
                let Some(root) = exact_rational_polynomial_root(&polynomial)? else {
                    break;
                };
                root
            }
        };
        let factor = [-root.clone(), Real::one()];
        let length = polynomial.len();
        let Some(quotient) = factor_row(divide_polynomial_for_proof(polynomial, &factor))? else {
            return Ok(None);
        };
        if quotient.len() >= length {
            return Ok(None);
        }
        roots.push(root);
        polynomial = quotient;
    }
    Ok((!roots.is_empty()).then_some(RationalRootSearch {
        roots,
        residual: polynomial,
    }))
}

/// Return the determinant after deleting column `omitted` from a 3×4
/// matrix. The column index must be in 0..4. The caller applies the
/// alternating sign when constructing the right null vector.
fn three_by_three_minor(rows: &[[Real; 4]; 3], omitted: usize) -> Real {
    let [first, second, third] = match omitted {
        0 => [1, 2, 3],
        1 => [0, 2, 3],
        2 => [0, 1, 3],
        3 => [0, 1, 2],
        _ => unreachable!("one column is omitted from a three-by-four matrix"),
    };
    &rows[0][first] * (&rows[1][second] * &rows[2][third] - &rows[1][third] * &rows[2][second])
        - &rows[0][second] * (&rows[1][first] * &rows[2][third] - &rows[1][third] * &rows[2][first])
        + &rows[0][third]
            * (&rows[1][first] * &rows[2][second] - &rows[1][second] * &rows[2][first])
}

/// Trim trailing coefficients certified zero under the strict policy. An
/// undecided trailing coefficient in a multi-entry row stops trimming with
/// `None`. A remaining row is dropped only when every entry is certified zero.
pub fn bivariate_trim_exact(mut polynomial: BivariatePolynomial) -> Option<BivariatePolynomial> {
    for row in &mut polynomial.coefficients {
        while row.len() > 1 && strict_real_sign(row.last()?)? == RealSign::Zero {
            row.pop();
        }
    }
    while polynomial.coefficients.len() > 1
        && polynomial
            .coefficients
            .last()?
            .iter()
            .all(|coefficient| strict_real_sign(coefficient) == Some(RealSign::Zero))
    {
        polynomial.coefficients.pop();
    }
    Some(polynomial)
}

/// Reconstructs the bilinear factor `u0+u1*y+x*(v0+v1*y)` from three exact
/// specialized roots. Signed maximal minors give the one-dimensional nullspace;
/// the caller must check the proposed factor by exact bivariate division.
/// If no minor is proved nonzero, three provably equal roots still give
/// the factor `x - roots[0]`. Otherwise a missing pivot, failed division
/// or unproved dependence on x can prevent reconstruction. A refused
/// proposal grid gives [`PolynomialProofError::StorageUnavailable`].
/// Poll shared work before the minors and before returning any outcome.
pub fn bivariate_bilinear_factor_from_roots(
    samples: [&Real; 3],
    roots: [&Real; 3],
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    checked_factor(|| {
        let rows: [[Real; 4]; 3] = std::array::from_fn(|index| {
            [
                Real::one(),
                samples[index].clone(),
                roots[index].clone(),
                roots[index] * samples[index],
            ]
        });
        let coefficients: [Real; 4] = std::array::from_fn(|column| {
            let minor = three_by_three_minor(&rows, column);
            if column.is_multiple_of(2) {
                minor
            } else {
                -minor
            }
        });
        let pivot = coefficients.iter().find(|coefficient| {
            matches!(
                strict_real_sign(coefficient),
                Some(RealSign::Negative | RealSign::Positive)
            )
        });
        let mut grid = reserved_row(2)?;
        let Some(pivot) = pivot else {
            let repeated = roots[1..]
                .iter()
                .all(|root| strict_real_sign(&(*root - roots[0])) == Some(RealSign::Zero));
            if !repeated {
                return Ok(None);
            }
            grid.push(copy_row(&[-roots[0].clone(), Real::zero()])?);
            grid.push(copy_row(&[Real::one(), Real::zero()])?);
            return Ok(bivariate_trim_exact(BivariatePolynomial::new(grid)));
        };
        let mut constant = reserved_row(2)?;
        let mut linear = reserved_row(2)?;
        for (index, coefficient) in coefficients.iter().enumerate() {
            let Ok(value) = coefficient / pivot else {
                return Ok(None);
            };
            if index < 2 {
                constant.push(value);
            } else {
                linear.push(value);
            }
        }
        // Check x dependence before restoring the constant row.
        grid.push(linear);
        let mut factor = BivariatePolynomial::new(grid);
        if !matches!(bivariate_exact_nonzero_metadata(&factor), Some(Some(_))) {
            return Ok(None);
        }
        factor.coefficients.insert(0, constant);
        Ok(bivariate_trim_exact(factor))
    })
}

/// Reject a proposed linear factor only when its defined root differs from
/// every recovered root and the undivided fiber residual is nonzero there.
fn bivariate_bilinear_factor_matches_roots_at_sample(
    factor: &BivariatePolynomial,
    sample: &Real,
    fiber: &RationalRootSearch,
) -> bool {
    if fiber.roots.is_empty() {
        return true;
    }
    let constant = Real::eval_poly(&factor.coefficients[0], sample);
    let linear = Real::eval_poly(&factor.coefficients[1], sample);
    match strict_real_sign(&linear) {
        Some(RealSign::Zero) | None => true,
        Some(RealSign::Negative | RealSign::Positive) => {
            let Some(root) = (-constant / linear).ok() else {
                return true;
            };
            let mut undecidable = false;
            for candidate in &fiber.roots {
                match strict_real_sign(&(&root - candidate)) {
                    Some(RealSign::Zero) => return true,
                    Some(RealSign::Negative | RealSign::Positive) => {}
                    None => undecidable = true,
                }
            }
            undecidable
                || (fiber.residual.len() > 1
                    && !matches!(
                        strict_real_sign(&Real::eval_poly(&fiber.residual, &root)),
                        Some(RealSign::Negative | RealSign::Positive)
                    ))
        }
    }
}

/// Find a nonconstant common divisor of the nonzero coefficient rows
/// in the second variable. Return `Ok(None)` for zero input, constant
/// content or a declined exact GCD. A refused row stops the search.
fn bivariate_second_parameter_content(
    polynomial: &BivariatePolynomial,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    let mut content: Option<Vec<Real>> = None;
    for row in &polynomial.coefficients {
        let mut fiber = copy_row(row)?;
        while fiber
            .last()
            .is_some_and(|coefficient| strict_real_sign(coefficient) == Some(RealSign::Zero))
        {
            fiber.pop();
        }
        if fiber.is_empty() {
            continue;
        }
        content = Some(match content {
            None => fiber,
            Some(previous) => {
                let Some(gcd) = factor_row(gcd_for_proof(
                    previous,
                    fiber,
                    hyperlimit::PredicatePolicy::STRICT,
                ))?
                else {
                    return Ok(None);
                };
                gcd
            }
        });
        if content.as_ref().is_none_or(|content| content.len() <= 1) {
            return Ok(None);
        }
    }
    Ok(content.filter(|content| content.len() > 1))
}

/// For a factor independent of the second variable, attach one linear
/// factor at a time from rational roots of the quotient's row content.
/// Return only products that divide the original polynomial exactly.
/// Missing content, roots or proofs can leave the list empty.
/// A failed reservation discards even the earlier verified products.
fn bivariate_attach_second_parameter_content(
    polynomial: &BivariatePolynomial,
    factor: &BivariatePolynomial,
    quotient: &BivariatePolynomial,
) -> Result<Vec<(BivariatePolynomial, BivariatePolynomial)>, PolynomialProofError> {
    if factor.coefficients.iter().any(|row| {
        row.get(1)
            .is_some_and(|coefficient| strict_real_sign(coefficient) != Some(RealSign::Zero))
    }) {
        return Ok(Vec::new());
    }
    let Some(content) = bivariate_second_parameter_content(quotient)? else {
        return Ok(Vec::new());
    };
    let Some(search) = exact_rational_univariate_roots(content)? else {
        return Ok(Vec::new());
    };
    let mut attached = reserved_row(search.roots.len())?;
    for root in search.roots {
        let mut grid = reserved_row(1)?;
        grid.push(copy_row(&[-root, Real::one()])?);
        let product = try_bivariate_multiply(factor, &BivariatePolynomial::new(grid))
            .ok_or(PolynomialProofError::StorageUnavailable)?;
        let Some(expanded) = bivariate_trim_exact(product) else {
            continue;
        };
        if let Some(quotient) = divide_bivariate_for_proof(polynomial, &expanded)? {
            attached.push((expanded, quotient));
        }
    }
    Ok(attached)
}

/// Recovers up to `maximum_factorizations` distinct bilinear divisors visible
/// through four bounded exact rational specializations, inspecting at most
/// `maximum_proposals` root triples. Four choose three sample triples tolerate
/// one degree drop without making a sampled value part of the proof. An unused
/// fourth specialization rejects a proposal only when its removed roots and
/// undivided residual both exclude the proposed root. Exact division verifies
/// the surviving factors. An empty result does not prove irreducibility.
///
/// The proposal and output limits bound this enumeration only. Either
/// limit permits a shorter list. A refused coefficient row, factor table
/// or shared work request discards the entire list. Scalar allocations
/// have a separate cost.
#[cold]
#[inline(never)]
pub fn bivariate_bilinear_factorizations_bounded(
    polynomial: &BivariatePolynomial,
    maximum_factorizations: usize,
    maximum_proposals: usize,
) -> Result<Vec<(BivariatePolynomial, BivariatePolynomial)>, PolynomialProofError> {
    check_work()?;
    if maximum_factorizations == 0 || maximum_proposals == 0 {
        return Ok(Vec::new());
    }
    /// Each triple proposes a factor and leaves one independent fiber for rejection.
    const SAMPLE_TRIPLES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]];
    let samples = [
        Real::zero(),
        Real::one(),
        Real::from(-1_i8),
        Real::from(2_i8),
    ];
    let mut fibers: [RationalRootSearch; 4] = Default::default();
    for (fiber, sample) in fibers.iter_mut().zip(&samples) {
        let row = bivariate_specialize_second(polynomial, sample)?;
        *fiber = exact_rational_univariate_roots(row)?.unwrap_or_default();
        check_work()?;
    }
    let mut factorizations = reserved_row(maximum_factorizations.min(3))?;
    let mut proposals = 0_usize;
    'triples: for [first, second, third] in SAMPLE_TRIPLES {
        for first_root in &fibers[first].roots {
            for second_root in &fibers[second].roots {
                for third_root in &fibers[third].roots {
                    check_work()?;
                    if proposals >= maximum_proposals {
                        break 'triples;
                    }
                    proposals += 1;
                    let Some(factor) = bivariate_bilinear_factor_from_roots(
                        [&samples[first], &samples[second], &samples[third]],
                        [first_root, second_root, third_root],
                    )?
                    else {
                        continue;
                    };
                    if factorizations
                        .iter()
                        .any(|(existing, _)| existing == &factor)
                    {
                        continue;
                    }
                    if (0..samples.len()).any(|index| {
                        ![first, second, third].contains(&index)
                            && !bivariate_bilinear_factor_matches_roots_at_sample(
                                &factor,
                                &samples[index],
                                &fibers[index],
                            )
                    }) {
                        continue;
                    }
                    let Some(quotient) = divide_bivariate_for_proof(polynomial, &factor)? else {
                        continue;
                    };
                    for expanded in
                        bivariate_attach_second_parameter_content(polynomial, &factor, &quotient)?
                    {
                        if !factorizations
                            .iter()
                            .any(|(existing, _)| existing == &expanded.0)
                        {
                            factorizations.try_reserve(1)?;
                            factorizations.push(expanded);
                            if factorizations.len() == maximum_factorizations {
                                break 'triples;
                            }
                        }
                    }
                    factorizations.try_reserve(1)?;
                    factorizations.push((factor, quotient));
                    if factorizations.len() == maximum_factorizations {
                        break 'triples;
                    }
                }
            }
        }
    }
    check_work()?;
    Ok(factorizations)
}

/// Read the coefficients of 1, y, x and xy, padding absent entries with zero.
/// Any stored terms outside these powers must have certified zero coefficients.
fn bivariate_bilinear_coefficients(polynomial: &BivariatePolynomial) -> Option<[Real; 4]> {
    for (power, row) in polynomial.coefficients.iter().enumerate() {
        let keep = if power < 2 { 2 } else { 0 };
        if row
            .iter()
            .skip(keep)
            .any(|coefficient| strict_real_sign(coefficient) != Some(RealSign::Zero))
        {
            return None;
        }
    }
    Some(std::array::from_fn(|index| {
        polynomial
            .coefficients
            .get(index / 2)
            .and_then(|coefficients| coefficients.get(index % 2))
            .cloned()
            .unwrap_or_else(Real::zero)
    }))
}

/// Apply `target += scale * source`, padding both extents of the target
/// with zeros to fit all stored powers. A refused reservation returns
/// `None` before any scaled addition. The target may already have more
/// zero padding or spare capacity, preserving its polynomial value.
pub fn bivariate_add_scaled_assign(
    target: &mut BivariatePolynomial,
    source: &BivariatePolynomial,
    scale: &Real,
) -> Option<()> {
    let first_count = target.coefficients.len().max(source.coefficients.len());
    let second_count = target
        .coefficients
        .iter()
        .chain(&source.coefficients)
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    target
        .coefficients
        .try_reserve(first_count.saturating_sub(target.coefficients.len()))
        .ok()?;
    while target.coefficients.len() < first_count {
        let mut row = Vec::new();
        row.try_reserve_exact(second_count).ok()?;
        row.resize_with(second_count, Real::zero);
        target.coefficients.push(row);
    }
    for row in &mut target.coefficients {
        row.try_reserve(second_count.saturating_sub(row.len()))
            .ok()?;
        row.resize(second_count, Real::zero());
    }
    for (target, source) in target.coefficients.iter_mut().zip(&source.coefficients) {
        for (target, source) in target.iter_mut().zip(source) {
            *target += source * scale;
        }
    }
    Some(())
}

/// Evaluate the homogeneous resultant of `defining` and
/// `constant + axis * linear` using the stored degree `n = len - 1`.
///
/// For nonzero `linear` this is `linear^n * defining(-constant / linear)`.
/// At zero it is the leading coefficient times `(-constant)^n`. No
/// division occurs. If both leading coefficients vanish, a zero can
/// reflect degree loss. Check candidate roots in the original equations.
/// Fewer than two defining entries give `Ok(None)`. Refused constant
/// rows, grid copies or intermediate products stop the proof. Poll
/// shared work before construction and before returning the result.
pub fn bivariate_linear_root_resultant(
    constant: &BivariatePolynomial,
    linear: &BivariatePolynomial,
    defining: &[Real],
) -> Result<Option<BivariatePolynomial>, PolynomialProofError> {
    check_work()?;
    if defining.len() < 2 {
        return Ok(None);
    }
    let degree = defining.len() - 1;
    // Homogeneous Horner evaluation retains only the current result and
    // the current power of the slope.
    let singleton = |value: &Real| -> Result<_, TryReserveError> {
        let row = copy_row(std::slice::from_ref(value))?;
        let mut grid = reserved_row(1)?;
        grid.push(row);
        Ok(BivariatePolynomial::new(grid))
    };
    let mut result = singleton(&defining[degree])?;
    let mut linear_power = singleton(&Real::one())?;
    let negative_constant = bivariate_scale(
        BivariatePolynomial::new(constant.copy_coefficients()?),
        &(-Real::one()),
    );
    for coefficient in defining[..degree].iter().rev() {
        linear_power = try_bivariate_multiply(&linear_power, linear)
            .ok_or(PolynomialProofError::StorageUnavailable)?;
        result = try_bivariate_multiply(&negative_constant, &result)
            .ok_or(PolynomialProofError::StorageUnavailable)?;
        bivariate_add_scaled_assign(&mut result, &linear_power, coefficient)
            .ok_or(PolynomialProofError::StorageUnavailable)?;
    }
    check_work()?;
    Ok(Some(result))
}

/// Returns the target-axis coefficients of the exact resultant between one
/// bivariate polynomial of degree at most two in its first axis and one
/// constant-coefficient quadratic constraint on that axis.
///
/// For `F=a*x^2+b*x+c` and `G=d*x^2+e*x+f`, the Sylvester determinant is
///
/// `(a*f-c*d)^2 - (a*e-b*d)*(b*f-c*e)`.
///
/// Evaluating this closed form avoids the generic interpolation/resultant
/// path's exact divisions. Selected circle-pair projections reach this case
/// after eliminating their other quadratic source root, and their target-axis
/// coefficients may already be large exact rationals.
///
/// Supply at most three stored rows and exactly three entries for
/// `G`. Other shapes return `Ok(None)`. Missing rows count as zero.
/// The determinant retains the quadratic padding even when a leading
/// coefficient vanishes. Its zeros require the original incidence checks.
/// A refused row or stopped shared work returns an error. Individual
/// scalar operations can allocate separately.
pub fn bivariate_quadratic_constraint_resultant(
    polynomial: &BivariatePolynomial,
    defining: &[Real],
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    use crate::curve_resultant::scale_exact_polynomial;
    check_work()?;
    if polynomial.coefficients.len() > 3 || defining.len() != 3 {
        return Ok(None);
    }
    let coefficient = |power: usize| match polynomial.coefficients.get(power) {
        Some(row) => copy_row(row),
        None => copy_row(&[Real::zero()]),
    };
    let c = coefficient(0)?;
    let b = coefficient(1)?;
    let a = coefficient(2)?;
    let minor = |first: &[Real],
                 left: &Real,
                 second: &[Real],
                 right: &Real|
     -> Result<_, TryReserveError> {
        let mut product = scale_exact_polynomial(first, left)?;
        let other = scale_exact_polynomial(second, right)?;
        product.try_reserve_exact(other.len().saturating_sub(product.len()))?;
        Ok(subtract_products(product, other))
    };
    let af_minus_cd = minor(&a, &defining[0], &c, &defining[2])?;
    let ae_minus_bd = minor(&a, &defining[1], &b, &defining[2])?;
    let bf_minus_ce = minor(&b, &defining[0], &c, &defining[1])?;
    let determinant =
        polynomial_product_difference(&af_minus_cd, &af_minus_cd, &ae_minus_bd, &bf_minus_ce)
            .ok_or(PolynomialProofError::StorageUnavailable)?;
    check_work()?;
    Ok(Some(determinant))
}

/// Compose `p(start + (end - start) * u)` in ascending powers of `u`.
/// The supplied order determines traversal. Equal endpoints yield a
/// padded constant. The output preserves the input length, including
/// empty input, and uses quadratic scalar work without a range check.
///
/// Reserve one output row before substitution. A refused row returns
/// an error. Allocations within individual scalars are separate.
pub fn polynomial_restrict_to_interval(
    coefficients: &[Real],
    start: &Real,
    end: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let mut restricted = crate::root_isolation::copy_row(coefficients)?;
    restrict_power_row(&mut restricted, start, end);
    Ok(restricted)
}

/// Compose an ascending power row with the oriented affine map in place.
/// Each Horner step extends the transformed suffix one slot to its left.
/// Carry the higher power's contribution until its old slot has been read.
/// Empty rows require no scalar work. No leading zeros are removed.
pub(crate) fn restrict_power_row(row: &mut [Real], start: &Real, end: &Real) {
    if row.is_empty() {
        return;
    }
    let extent = end - start;
    for first in (0..row.len() - 1).rev() {
        let zero = Real::zero();
        let coefficient = std::mem::replace(&mut row[first], zero.clone());
        let mut carry = zero.clone();
        for index in first + 1..row.len() {
            let next = &carry + &row[index] * start;
            carry = &zero + &row[index] * &extent;
            row[index - 1] = next;
        }
        row[row.len() - 1] = carry;
        row[first] = &row[first] + coefficient;
    }
}

/// Divide a polynomial by `x - root` and write the quotient in ascending
/// powers into the first `coefficients.len() - 1` slots of `output`.
///
/// Supply coefficients in ascending powers. Returns the written prefix
/// or `None` before any write if the input has fewer than two entries
/// or the destination is too short. Extra output slots are untouched.
/// Trailing zero coefficients keep their
/// positions, including a zero leading term in a fixed-degree basis.
///
/// The recurrence is `q[n-1] = a[n]`, then `q[i-1] = a[i] + root*q[i]`.
/// It never reads the constant term or tests the remainder. When removing
/// a factor, the caller must supply evidence that the remainder vanishes.
/// No coefficient vector is allocated here. Cloning the leading scalar
/// and evaluating the products and sums may still allocate internally.
pub fn write_linear_quotient<'a>(
    coefficients: &[Real],
    root: &Real,
    output: &'a mut [Real],
) -> Option<&'a mut [Real]> {
    let [_, .., leading] = coefficients else {
        return None;
    };
    let degree = coefficients.len() - 1;
    let quotient = output.get_mut(..degree)?;
    quotient[degree - 1] = leading.clone();
    for index in (1..degree).rev() {
        quotient[index - 1] = &coefficients[index] + root * &quotient[index];
    }
    Some(quotient)
}

/// Converts quadratic Bernstein controls to ascending power coefficients.
/// The shared basis change keeps exact coefficient expressions identical
/// across every consumer.
pub fn quadratic_bernstein_to_power([start, control, end]: [&Real; 3]) -> [Real; 3] {
    let two = Real::from(2_i8);
    [
        start.clone(),
        &two * &(control - start),
        start - &(&two * control) + end,
    ]
}

/// Enumerate a positive integer’s divisors in ascending order, counting its square root once.
/// The rational-root search limits the input before this trial-division scan.
/// A refused low or high half discards the complete enumeration.
/// Poll shared work once per block of 256 possible divisors.
fn positive_divisors(value: u64) -> Result<Vec<u64>, PolynomialProofError> {
    let mut low = Vec::new();
    let mut high = Vec::new();
    let mut divisor = 1_u64;
    while divisor <= value / divisor {
        if (divisor - 1).is_multiple_of(256) {
            check_work()?;
        }
        if value.is_multiple_of(divisor) {
            low.try_reserve(1)?;
            low.push(divisor);
            let paired = value / divisor;
            if paired != divisor {
                high.try_reserve(1)?;
                high.push(paired);
            }
        }
        divisor += 1;
    }
    low.try_reserve(high.len())?;
    low.extend(high.into_iter().rev());
    Ok(low)
}

/// Maximum stored power count across all slices for one coordinate.
/// An absent row cannot establish a column extent. A stored empty row
/// establishes width zero.
fn lift_extent(coefficients: &[BivariatePolynomial], coordinate: usize) -> Option<usize> {
    match coordinate {
        0 => coefficients
            .iter()
            .map(|grid| grid.coefficients.len())
            .max(),
        1 => coefficients
            .iter()
            .flat_map(|grid| &grid.coefficients)
            .map(Vec::len)
            .max(),
        _ => None,
    }
}

/// Read one stored term in lift and retained order. Callers supply
/// coordinate 0 or 1 and use zero for a missing entry in the ragged grid.
fn lift_entry(
    grid: &BivariatePolynomial,
    coordinate: usize,
    lift: usize,
    retained: usize,
) -> Option<&Real> {
    let (row, column) = if coordinate == 0 {
        (lift, retained)
    } else {
        (retained, lift)
    };
    grid.coefficients.get(row)?.get(column)
}

/// Returns one `(axis, retained)` bivariate coefficient slice at a fixed power
/// of the other coefficient coordinate. Axis 0 selects rows and axis
/// 1 selects columns. Missing coefficients contribute zero, even for
/// a power beyond the degree. An invalid axis or no stored extent
/// from which to derive the retained width gives `Ok(None)`. A refused
/// output table or row returns an error.
pub fn trivariate_axis_lift_power_slice(
    coefficients: &[BivariatePolynomial],
    lift_coordinate: usize,
    lift_power: usize,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    if lift_coordinate >= 2 {
        return Ok(None);
    }
    let Some(retained_count) = lift_extent(coefficients, 1 - lift_coordinate) else {
        return Ok(None);
    };
    let mut slice = zero_grid(coefficients.len(), retained_count)?;
    for (coefficient, target_row) in coefficients.iter().zip(&mut slice) {
        for (retained_power, target) in target_row.iter_mut().enumerate() {
            let value = lift_entry(coefficient, lift_coordinate, lift_power, retained_power);
            if let Some(value) = value {
                *target = value.clone();
            }
        }
    }
    Ok(Some(BivariatePolynomial::new(slice)))
}

/// Find the highest lift power with a certified nonzero coefficient. All
/// higher slices must be certified zero. An unresolved leading slice, a
/// zero tensor or an axis outside 0 and 1 gives `Ok(None)`. A refused
/// slice stops the search before any lower degree can be returned.
pub fn trivariate_axis_lift_degree(
    coefficients: &[BivariatePolynomial],
    lift_coordinate: usize,
) -> Result<Option<usize>, TryReserveError> {
    let Some(count) = lift_extent(coefficients, lift_coordinate) else {
        return Ok(None);
    };
    for power in (0..count).rev() {
        let Some(slice) = trivariate_axis_lift_power_slice(coefficients, lift_coordinate, power)?
        else {
            return Ok(None);
        };
        let mut unresolved = false;
        for coefficient in slice.coefficients.iter().flatten() {
            match strict_real_sign(coefficient) {
                Some(RealSign::Negative | RealSign::Positive) => return Ok(Some(power)),
                Some(RealSign::Zero) => {}
                None => unresolved = true,
            }
        }
        if unresolved {
            return Ok(None);
        }
    }
    Ok(None)
}

/// Returns the constant or first-order Taylor slice after translating the lift
/// coordinate by `anchor`. For each outer power and retained power,
/// evaluate the lift polynomial at the anchor, or its first derivative
/// when `derivative` is true. Missing coefficients contribute zero.
/// An axis outside 0 and 1, missing grid extents or a derivative power
/// outside `i64` gives `Ok(None)`. A refused output grid or scratch
/// fiber returns an error without publishing a partial expansion.
pub fn trivariate_axis_lift_taylor_slice(
    coefficients: &[BivariatePolynomial],
    lift_coordinate: usize,
    anchor: &Real,
    derivative: bool,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    if lift_coordinate >= 2 {
        return Ok(None);
    }
    let Some(retained_count) = lift_extent(coefficients, 1 - lift_coordinate) else {
        return Ok(None);
    };
    let Some(lift_count) = lift_extent(coefficients, lift_coordinate) else {
        return Ok(None);
    };
    let mut slice = zero_grid(coefficients.len(), retained_count)?;
    let mut fiber = reserved_row(lift_count)?;
    for (coefficient, target_row) in coefficients.iter().zip(&mut slice) {
        for (retained_power, target) in target_row.iter_mut().enumerate() {
            fiber.clear();
            for lift_power in 0..lift_count {
                let value = lift_entry(coefficient, lift_coordinate, lift_power, retained_power);
                fiber.push(value.cloned().unwrap_or_else(Real::zero));
            }
            if derivative {
                for power in 1..fiber.len() {
                    let Ok(multiplier) = i64::try_from(power) else {
                        return Ok(None);
                    };
                    fiber[power - 1] = fiber[power].clone() * Real::from(multiplier);
                }
                fiber.pop();
            }
            *target = Real::eval_poly(&fiber, anchor);
        }
    }
    Ok(Some(BivariatePolynomial::new(slice)))
}

/// Probe a linear anchor factor against the Taylor slice. A certified nonzero
/// ratio at a defined sample proposes a lift scale for subsequent exact division.
/// Try retained coordinates 0, ±1, ±2 and ±3 in that order. Higher anchor
/// rows must be certified zero. No usable sample gives `Ok(None)` and
/// leaves other coordinates open. A refused product grid or shared
/// work denial stops the lift and discards any proposed scale.
pub fn rational_multi_affine_lift_scale(
    first_taylor_slice: &BivariatePolynomial,
    anchor_factor: &BivariatePolynomial,
    top_factor: &BivariatePolynomial,
    anchor_quotient: &BivariatePolynomial,
) -> Result<Option<Real>, PolynomialProofError> {
    check_work()?;
    let [constant_row, linear_row, higher_rows @ ..] = anchor_factor.coefficients.as_slice() else {
        return Ok(None);
    };
    if higher_rows
        .iter()
        .flatten()
        .any(|c| strict_real_sign(c) != Some(RealSign::Zero))
    {
        check_work()?;
        return Ok(None);
    }
    let base = try_bivariate_multiply(top_factor, anchor_quotient)
        .ok_or(PolynomialProofError::StorageUnavailable)?;
    for retained in [0_i8, 1, -1, 2, -2, 3, -3].map(Real::from) {
        let constant = Real::eval_poly(constant_row, &retained);
        let linear = Real::eval_poly(linear_row, &retained);
        if !matches!(
            strict_real_sign(&linear),
            Some(RealSign::Negative | RealSign::Positive)
        ) {
            continue;
        }
        let Some(root) = (-constant / &linear).ok() else {
            continue;
        };
        let denominator = bivariate_evaluate_exact(&base, &root, &retained);
        if !matches!(
            strict_real_sign(&denominator),
            Some(RealSign::Negative | RealSign::Positive)
        ) {
            continue;
        }
        let numerator = bivariate_evaluate_exact(first_taylor_slice, &root, &retained);
        let Some(scale) = (numerator / denominator).ok() else {
            continue;
        };
        if matches!(
            strict_real_sign(&scale),
            Some(RealSign::Negative | RealSign::Positive)
        ) {
            check_work()?;
            return Ok(Some(scale));
        }
    }
    check_work()?;
    Ok(None)
}

/// Construct the factor A + (l−anchor) scale T from two bilinear slices A and T.
/// Return `Ok(None)` for an invalid lift coordinate or a slice with higher terms
/// that cannot be certified zero. The two returned grids multiply the
/// outer powers zero and one. The caller verifies the proposed factor
/// by exact division. A refused grid discards both coefficients.
pub fn rational_multi_affine_lift_factor_coefficients(
    anchor_factor: &BivariatePolynomial,
    top_factor: &BivariatePolynomial,
    scale: &Real,
    anchor: &Real,
    lift_coordinate: usize,
) -> Result<Option<[BivariatePolynomial; 2]>, TryReserveError> {
    if lift_coordinate >= 2 {
        return Ok(None);
    }
    let Some(anchor_terms) = bivariate_bilinear_coefficients(anchor_factor) else {
        return Ok(None);
    };
    let Some(top_terms) = bivariate_bilinear_coefficients(top_factor) else {
        return Ok(None);
    };
    let mut result = [
        BivariatePolynomial::new(zero_grid(2, 2)?),
        BivariatePolynomial::new(zero_grid(2, 2)?),
    ];
    for (axis_power, target) in result.iter_mut().enumerate() {
        for retained_power in 0..2 {
            let index = 2 * axis_power + retained_power;
            let at_anchor = &anchor_terms[index];
            let lift = &top_terms[index] * scale;
            let constant = at_anchor - anchor * &lift;
            if lift_coordinate == 0 {
                target.coefficients[0][retained_power] = constant;
                target.coefficients[1][retained_power] = lift;
            } else {
                target.coefficients[retained_power][0] = constant;
                target.coefficients[retained_power][1] = lift;
            }
        }
    }
    Ok(Some(result))
}

/// Aligns three projective slice factors exactly. If `A`, `B`, and `T` are
/// factors at two lift anchors and at the highest lift coefficient, then
/// `s_b*B-s_a*A-(b-a)*s_t*T=0`. A right null vector with all three multipliers
/// nonzero gives the exact lift scale `s_t/s_a`. Complete tensor division
/// by the caller validates the assembled factor. Return `None` if the
/// slices cannot be certified bilinear or no usable scale is recovered,
/// including underdetermined or undecided alignments.
pub fn rational_multi_affine_lift_scale_from_anchor_pair(
    anchor_factor: &BivariatePolynomial,
    other_factor: &BivariatePolynomial,
    top_factor: &BivariatePolynomial,
    anchor_delta: &Real,
) -> Option<Real> {
    let anchor = bivariate_bilinear_coefficients(anchor_factor)?;
    let other = bivariate_bilinear_coefficients(other_factor)?;
    let top = bivariate_bilinear_coefficients(top_factor)?;
    let rows: [[Real; 3]; 4] = std::array::from_fn(|index| {
        [
            other[index].clone(),
            -anchor[index].clone(),
            -(anchor_delta * &top[index]),
        ]
    });
    for first in 0..rows.len() {
        for second in first + 1..rows.len() {
            let scales = [
                &rows[first][1] * &rows[second][2] - &rows[first][2] * &rows[second][1],
                &rows[first][2] * &rows[second][0] - &rows[first][0] * &rows[second][2],
                &rows[first][0] * &rows[second][1] - &rows[first][1] * &rows[second][0],
            ];
            if scales
                .iter()
                .all(|scale| strict_real_sign(scale) == Some(RealSign::Zero))
            {
                continue;
            }
            let relation_holds = rows.iter().all(|row| {
                strict_real_sign(
                    &(&row[0] * &scales[0] + &row[1] * &scales[1] + &row[2] * &scales[2]),
                ) == Some(RealSign::Zero)
            });
            if !relation_holds
                || strict_real_sign(&scales[1]) == Some(RealSign::Zero)
                || strict_real_sign(&scales[2]) == Some(RealSign::Zero)
                || !matches!(
                    strict_real_sign(&scales[0]),
                    Some(RealSign::Negative | RealSign::Positive)
                )
            {
                continue;
            }
            let scale = (&scales[2] / &scales[1]).ok()?;
            if matches!(
                strict_real_sign(&scale),
                Some(RealSign::Negative | RealSign::Positive)
            ) {
                return Some(scale);
            }
        }
    }
    None
}

/// Compute `n choose k` exactly when it fits in `u64`. Return `None` when
/// `k > n` or the coefficient itself exceeds that range.
pub fn checked_binomial(n: usize, k: usize) -> Option<u64> {
    let k = k.min(n.checked_sub(k)?);
    (0..k).try_fold(1_u64, |result, index| {
        let numerator = u64::try_from(n.checked_sub(index)?).ok()?;
        let denominator = u64::try_from(index.checked_add(1)?).ok()?;
        if let Some(product) = result.checked_mul(numerator) {
            Some(product / denominator)
        } else {
            // Both factors fit in u64. The exact division can recover a
            // representable coefficient even when their product needs u128.
            let quotient = u128::from(result) * u128::from(numerator) / u128::from(denominator);
            u64::try_from(quotient).ok()
        }
    })
}

#[cfg(test)]
/// Rational-root, support metadata and bivariate factor reconstruction witnesses.
mod tests {
    use super::*;

    /// Embed a signed fixture coefficient in the exact scalar field.
    fn r(value: i64) -> Real {
        Real::from(value)
    }

    /// Substitute a recovered rational root and inspect the independent axis degrees and leading term.
    #[test]
    fn rational_roots_and_metadata_are_exact() {
        // (2x - 1)(x + 3) = 2x^2 + 5x - 3.
        let root = exact_rational_polynomial_root(&[r(-3), r(5), r(2)])
            .unwrap()
            .unwrap();
        assert_eq!(Real::eval_poly(&[r(-3), r(5), r(2)], &root), Real::zero());
        // 3 + 4st + 5s^2 has degrees (2, 1) and leading term 5s^2.
        let polynomial = BivariatePolynomial::new(vec![vec![r(3)], vec![r(0), r(4)], vec![r(5)]]);
        let (first_degree, second_degree, first, second, coefficient) =
            bivariate_exact_nonzero_metadata(&polynomial)
                .unwrap()
                .unwrap();
        assert_eq!((first_degree, second_degree, first, second), (2, 1, 2, 0));
        assert_eq!(coefficient, r(5));
        assert_eq!(
            bivariate_exact_nonzero_metadata(&BivariatePolynomial::new(vec![vec![r(0)]])),
            Some(None)
        );
    }

    /// Square a bivariate affine polynomial, reject its unit perturbation, and check all proposed bilinear factors.
    #[test]
    fn square_roots_and_bilinear_factors_reproduce_the_input() {
        let base = BivariatePolynomial::new(vec![vec![r(1), r(2)], vec![r(3)]]);
        let square = bivariate_multiply(&base, &base);
        let root = bivariate_exact_square_root(&square).unwrap().unwrap();
        let (s, t) = (r(2), r(-5));
        let value = bivariate_evaluate_exact(&base, &s, &t);
        assert_eq!(
            bivariate_evaluate_exact(&root, &s, &t) * bivariate_evaluate_exact(&root, &s, &t),
            &value * &value
        );
        assert!(
            bivariate_exact_square_root(&bivariate_add(
                &square,
                &BivariatePolynomial::new(vec![vec![r(1)]])
            ))
            .unwrap()
            .is_none()
        );

        // (s - 2 + st)(1 + 3t - s) factors into two bilinear polynomials.
        let first = BivariatePolynomial::new(vec![vec![r(-2)], vec![r(1), r(1)]]);
        let second = BivariatePolynomial::new(vec![vec![r(1), r(3)], vec![r(-1)]]);
        let product = bivariate_multiply(&first, &second);
        let factorizations = bivariate_bilinear_factorizations_bounded(&product, 4, 64).unwrap();
        assert!(!factorizations.is_empty());
        for (left, right) in factorizations {
            for (s, t) in [(r(0), r(0)), (r(3), r(-2)), (r(-1), r(4))] {
                assert_eq!(
                    bivariate_evaluate_exact(&left, &s, &t)
                        * bivariate_evaluate_exact(&right, &s, &t),
                    bivariate_evaluate_exact(&product, &s, &t)
                );
            }
        }
    }
}
