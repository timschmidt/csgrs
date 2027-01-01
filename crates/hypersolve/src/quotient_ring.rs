//! Rational-map images over all roots of one polynomial via quotient-ring
//! multiplication matrices.
//!
//! For `y = numerator(x) / denominator(x)` and the roots of `source`, the
//! pencil determinant `det(N - y D)` is the product of the factors
//! `numerator(a) - y denominator(a)` over source roots `a`, counted with
//! multiplicity. Each root with a nonzero denominator contributes its finite
//! image. A common zero of source, numerator and denominator annihilates the
//! determinant. Callers selecting an image retain the original pole guards.
//!
//! Both proof stages poll for cancellation and prior denials without
//! charging promotions or refinements. Interrupted work publishes no
//! matrix or sign list. Retry with the original data in a fresh scope.
//! Scalar arithmetic can allocate and run between polls. The work scope
//! does not limit total bytes or the cost of the exponential subset table.

use hyperreal::{Rational as HyperRational, Real, RealSign};

use crate::bivariate_arithmetic::zero_power_row;
use crate::curve_resultant::{PolynomialProofError, checked_polynomial_proof};
use crate::exact_factor::checked_binomial;
use crate::integer_interpolation::{array_row, reserved_row};
use crate::work_budget::check_work;

/// Largest source degree admitted by the multiplication-matrix constructor.
const MAX_QUOTIENT_RING_RATIONAL_IMAGE_DEGREE: usize = 12;

/// Closed rational enclosure for one matrix entry or determinant coefficient.
#[derive(Clone)]
#[cfg_attr(test, derive(Debug, PartialEq))]
struct CertifiedRationalInterval {
    /// Inclusive lower endpoint.
    lower: HyperRational,
    /// Inclusive upper endpoint, at least the lower endpoint.
    upper: HyperRational,
}

impl CertifiedRationalInterval {
    /// Additive identity for a fresh determinant coefficient.
    fn zero() -> Self {
        Self::point(HyperRational::zero())
    }

    /// Enclose an exact rational as a singleton.
    fn point(value: HyperRational) -> Self {
        Self {
            lower: value.clone(),
            upper: value,
        }
    }

    /// Accumulate a Minkowski sum by adding corresponding endpoints.
    fn add_assign(&mut self, other: &Self) {
        self.lower = &self.lower + &other.lower;
        self.upper = &self.upper + &other.upper;
    }

    /// Enclose all differences by pairing each endpoint with the opposite endpoint.
    fn subtract(&self, other: &Self) -> Self {
        Self {
            lower: &self.lower - &other.upper,
            upper: &self.upper - &other.lower,
        }
    }

    /// Accumulate a negative term using the upper subtrahend for the new lower bound.
    fn subtract_assign(&mut self, other: &Self) {
        self.lower = &self.lower - &other.upper;
        self.upper = &self.upper - &other.lower;
    }

    /// Scale the interval, reversing endpoint order for a negative multiplier.
    fn multiply_scalar(&self, scalar: &HyperRational) -> Self {
        if scalar >= &HyperRational::zero() {
            Self {
                lower: &self.lower * scalar,
                upper: &self.upper * scalar,
            }
        } else {
            Self {
                lower: &self.upper * scalar,
                upper: &self.lower * scalar,
            }
        }
    }

    /// Bound independent products using the endpoint extrema selected by operand signs.
    fn multiply(&self, other: &Self) -> Self {
        let zero = HyperRational::zero();
        if self.lower >= zero {
            if other.lower >= zero {
                Self {
                    lower: &self.lower * &other.lower,
                    upper: &self.upper * &other.upper,
                }
            } else if other.upper <= zero {
                Self {
                    lower: &self.upper * &other.lower,
                    upper: &self.lower * &other.upper,
                }
            } else {
                Self {
                    lower: &self.upper * &other.lower,
                    upper: &self.upper * &other.upper,
                }
            }
        } else if self.upper <= zero {
            if other.lower >= zero {
                Self {
                    lower: &self.lower * &other.upper,
                    upper: &self.upper * &other.lower,
                }
            } else if other.upper <= zero {
                Self {
                    lower: &self.upper * &other.upper,
                    upper: &self.lower * &other.lower,
                }
            } else {
                Self {
                    lower: &self.lower * &other.upper,
                    upper: &self.lower * &other.lower,
                }
            }
        } else if other.lower >= zero {
            Self {
                lower: &self.lower * &other.upper,
                upper: &self.upper * &other.upper,
            }
        } else if other.upper <= zero {
            Self {
                lower: &self.upper * &other.lower,
                upper: &self.lower * &other.lower,
            }
        } else {
            let lower_left = &self.lower * &other.upper;
            let lower_right = &self.upper * &other.lower;
            let upper_left = &self.lower * &other.lower;
            let upper_right = &self.upper * &other.upper;
            Self {
                lower: if lower_left < lower_right {
                    lower_left
                } else {
                    lower_right
                },
                upper: if upper_left > upper_right {
                    upper_left
                } else {
                    upper_right
                },
            }
        }
    }

    /// Certify strict positivity, strict negativity or singleton zero. A wider interval touching zero gives no sign.
    fn sign(&self) -> Option<RealSign> {
        if self.lower > HyperRational::zero() {
            Some(RealSign::Positive)
        } else if self.upper < HyperRational::zero() {
            Some(RealSign::Negative)
        } else if self.lower == HyperRational::zero() && self.upper == HyperRational::zero() {
            Some(RealSign::Zero)
        } else {
            None
        }
    }
}

/// Multiplication matrices of a rational map `numerator / denominator` in the power
/// basis modulo the supplied source. Coefficients may be nonrational exact reals.
pub struct QuotientRingRationalMapMatrices {
    /// Degree of the source polynomial and matrix dimension.
    pub degree: usize,
    /// Row-major multiplication matrix of the numerator.
    pub numerator: Vec<Real>,
    /// Row-major multiplication matrix of the denominator.
    pub denominator: Vec<Real>,
}

/// Construct multiplication by the numerator and denominator modulo
/// `source` in ascending powers. Column j represents the image of x^j.
/// Supply a source of degree 1 through 12 with a nonzero final coefficient
/// and two nonempty map rows. A singular denominator matrix is permitted.
/// Check the denominator at the selected root before using its image.
///
/// `Ok(None)` declines an unsupported shape, a known zero leading
/// coefficient or a failed division. [`PolynomialProofError`] distinguishes
/// refused matrix or reduction storage from a stopped work scope.
/// Each matrix holds degree² entries. Scratch space grows with the longer
/// map row. A successful construction alone does not establish a finite image.
pub fn quotient_ring_rational_map_matrices(
    source: &[Real],
    numerator: &[Real],
    denominator: &[Real],
) -> Result<Option<QuotientRingRationalMapMatrices>, PolynomialProofError> {
    checked_polynomial_proof(|| {
        let Some((leading, lower)) = source.split_last() else {
            return Ok(None);
        };
        let degree = lower.len();
        if !(1..=MAX_QUOTIENT_RING_RATIONAL_IMAGE_DEGREE).contains(&degree)
            || numerator.is_empty()
            || denominator.is_empty()
        {
            return Ok(None);
        }
        let facts = leading.structural_facts();
        if facts.sign == Some(RealSign::Zero) {
            return Ok(None);
        }
        let Ok(inverse) = (!facts.exact_rational)
            .then(|| leading.inverse_ref())
            .transpose()
        else {
            return Ok(None);
        };
        let Some(numerator) =
            quotient_multiplication_matrix(lower, leading, numerator, inverse.as_ref())?
        else {
            return Ok(None);
        };
        let Some(denominator) =
            quotient_multiplication_matrix(lower, leading, denominator, inverse.as_ref())?
        else {
            return Ok(None);
        };
        Ok(Some(QuotientRingRationalMapMatrices {
            degree,
            numerator,
            denominator,
        }))
    })
}

/// Reduce x^j times the relation for each column of the row-major matrix.
/// The caller bounds the source degree by twelve. Reserve one scratch row
/// for the largest shift, then drain it into each column before reuse.
/// Combine the lower source terms using a shared reciprocal when available.
fn quotient_multiplication_matrix(
    lower: &[Real],
    leading: &Real,
    relation: &[Real],
    inverse_leading: Option<&Real>,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    let degree = lower.len();
    let mut matrix = zero_power_row(degree * degree)?;
    let mut remainder = reserved_row(relation.len() + (degree - 1))?;
    for column in 0..degree {
        check_work()?;
        remainder.resize(relation.len() + column, Real::zero());
        remainder[column..].clone_from_slice(relation);
        while remainder.len() > degree {
            check_work()?;
            let coefficient = remainder.pop().expect("power above the source degree");
            let shift = remainder.len() - degree;
            let factor = if let Some(inverse) = inverse_leading {
                coefficient * inverse
            } else {
                let Ok(factor) = coefficient / leading else {
                    return Ok(None);
                };
                factor
            };
            for (index, source_coefficient) in lower.iter().enumerate() {
                remainder[shift + index] -= &factor * source_coefficient;
            }
        }
        remainder.resize(degree, Real::zero());
        for (row, coefficient) in remainder.drain(..).enumerate() {
            matrix[row * degree + column] = coefficient;
        }
    }
    Ok(Some(matrix))
}

/// Certify signs of the Bernstein controls of det(N − yD) on the
/// oriented segment y = lower + (upper − lower)t. Return the signs
/// in control order and the sign of the coefficient of t^degree.
///
/// `Ok(None)` declines nonsquare data, a dimension too wide for a subset
/// mask, unavailable enclosures or weights, undecided signs or a zero
/// leading term. In particular a constant segment cannot give a full-degree
/// certificate for positive degree. Reversing the segment reverses control
/// order and changes the leading sign in odd degree.
///
/// [`PolynomialProofError`] preserves a stopped scope or a refused
/// collection, including an unaddressable subset table. The table has
/// 2^degree slots. Precision controls scalar enclosures only.
pub fn determinant_local_bernstein_signs_from_enclosures(
    matrices: &QuotientRingRationalMapMatrices,
    lower: &HyperRational,
    upper: &HyperRational,
    precision: i32,
) -> Result<Option<(Vec<RealSign>, RealSign)>, PolynomialProofError> {
    checked_polynomial_proof(|| {
        let degree = matrices.degree;
        if degree >= usize::BITS as usize
            || matrices.numerator.len() != degree * degree
            || matrices.denominator.len() != degree * degree
        {
            return Ok(None);
        }
        let enclose = |entries: &[Real]| {
            let mut row = reserved_row(entries.len())?;
            for value in entries {
                check_work()?;
                let Some([lower, upper]) = value.certified_rational_interval(precision) else {
                    return Ok::<_, PolynomialProofError>(None);
                };
                row.push(CertifiedRationalInterval { lower, upper });
            }
            Ok(Some(row))
        };
        let Some(mut constants) = enclose(&matrices.numerator)? else {
            return Ok(None);
        };
        let Some(mut linear) = enclose(&matrices.denominator)? else {
            return Ok(None);
        };
        let span = upper - lower;
        for (constant, denominator) in constants.iter_mut().zip(&linear) {
            *constant = constant.subtract(&denominator.multiply_scalar(lower));
        }
        for coefficient in &mut linear {
            *coefficient = coefficient.multiply_scalar(&span);
        }

        check_work()?;
        let state_count = 1_usize << degree;
        let mut partials = reserved_row(state_count)?;
        partials.resize_with(state_count, || None);
        partials[0] = Some(array_row([CertifiedRationalInterval::point(
            HyperRational::one(),
        )])?);
        for mask in 0..state_count {
            check_work()?;
            let row = mask.count_ones() as usize;
            if row == matrices.degree {
                continue;
            }
            let Some(partial) = partials[mask].take() else {
                continue;
            };
            for column in 0..matrices.degree {
                let column_bit = 1_usize << column;
                if mask & column_bit != 0 {
                    continue;
                }
                let entry_index = row * matrices.degree + column;
                let negative = (mask >> (column + 1)).count_ones() % 2 != 0;
                let slot = &mut partials[mask | column_bit];
                let next = if let Some(next) = slot {
                    next
                } else {
                    let mut coefficients = reserved_row(partial.len() + 1)?;
                    coefficients.resize(partial.len() + 1, CertifiedRationalInterval::zero());
                    slot.insert(coefficients)
                };
                for (power, coefficient) in partial.iter().enumerate() {
                    let constant = coefficient.multiply(&constants[entry_index]);
                    let linear = coefficient.multiply(&linear[entry_index]);
                    if negative {
                        next[power].subtract_assign(&constant);
                        next[power + 1].add_assign(&linear);
                    } else {
                        next[power].add_assign(&constant);
                        next[power + 1].subtract_assign(&linear);
                    }
                }
            }
        }
        let power = partials
            .pop()
            .flatten()
            .expect("every column subset is reachable");
        check_work()?;
        let mut signs = reserved_row(degree + 1)?;
        Ok(bernstein_signs(&power, degree, &mut signs).map(|leading| (signs, leading)))
    })
}

/// Convert the complete localized power row to control signs using
/// C(i,k)/C(n,k). The caller reserves all n+1 slots and discards any
/// prefix if a binomial, weight, leading term or control is inconclusive.
fn bernstein_signs(
    power: &[CertifiedRationalInterval],
    degree: usize,
    signs: &mut Vec<RealSign>,
) -> Option<RealSign> {
    let leading_power_sign = match power.last()?.sign()? {
        RealSign::Positive => RealSign::Positive,
        RealSign::Negative => RealSign::Negative,
        RealSign::Zero => return None,
    };
    for index in 0..=degree {
        let mut coefficient = CertifiedRationalInterval::zero();
        for (power_index, power_coefficient) in power.iter().enumerate().take(index + 1) {
            let numerator = checked_binomial(index, power_index)?;
            let denominator = checked_binomial(degree, power_index)?;
            let weight =
                HyperRational::fraction(i64::try_from(numerator).ok()?, denominator).ok()?;
            coefficient.add_assign(&power_coefficient.multiply_scalar(&weight));
        }
        signs.push(coefficient.sign()?);
    }
    Some(leading_power_sign)
}

/// Independent interval-product oracle and invalid input regressions.
#[cfg(test)]
mod tests {
    use super::*;

    /// Constant maps need no reduction, but their source must still have its declared degree.
    #[test]
    fn constant_maps_require_a_nonzero_leading_source_coefficient() {
        let unit = [Real::one()];
        for source in [[Real::one(), Real::zero()], [Real::zero(), Real::zero()]] {
            assert!(
                quotient_ring_rational_map_matrices(&source, &unit, &unit)
                    .unwrap()
                    .is_none()
            );
        }
        let valid = quotient_ring_rational_map_matrices(&[Real::zero(), Real::one()], &unit, &unit)
            .unwrap();
        assert!(valid.is_some());
    }

    /// A malformed public matrix pair must decline certification before indexing either array.
    #[test]
    fn determinant_requires_two_square_matrices_of_the_declared_dimension() {
        for (numerator, denominator) in [(0, 1), (1, 0), (2, 1), (1, 2), (2, 2)] {
            let matrices = QuotientRingRationalMapMatrices {
                degree: 1,
                numerator: vec![Real::one(); numerator],
                denominator: vec![Real::one(); denominator],
            };
            assert_eq!(
                determinant_local_bernstein_signs_from_enclosures(
                    &matrices,
                    &HyperRational::zero(),
                    &HyperRational::one(),
                    -16,
                )
                .unwrap(),
                None
            );
        }
    }

    /// The entries of this pencil fit in memory, but the subset table cannot fit
    /// in an address space of this width.
    #[test]
    fn determinant_reports_unrepresentable_subset_storage() {
        let degree = usize::BITS as usize - 1;
        let matrices = QuotientRingRationalMapMatrices {
            degree,
            numerator: vec![Real::one(); degree * degree],
            denominator: vec![Real::one(); degree * degree],
        };
        assert_eq!(
            determinant_local_bernstein_signs_from_enclosures(
                &matrices,
                &HyperRational::zero(),
                &HyperRational::one(),
                -16,
            ),
            Err(PolynomialProofError::StorageUnavailable)
        );
    }

    /// Compare each sign combination and integer scalar against the four exact endpoint products.
    #[test]
    fn certified_rational_interval_sign_products_match_four_corner_enclosure() {
        for first_lower in -3_i64..=3 {
            for first_upper in first_lower..=3 {
                let first = CertifiedRationalInterval {
                    lower: HyperRational::new(first_lower),
                    upper: HyperRational::new(first_upper),
                };
                for second_lower in -3_i64..=3 {
                    for second_upper in second_lower..=3 {
                        let second = CertifiedRationalInterval {
                            lower: HyperRational::new(second_lower),
                            upper: HyperRational::new(second_upper),
                        };
                        let products = [
                            &first.lower * &second.lower,
                            &first.lower * &second.upper,
                            &first.upper * &second.lower,
                            &first.upper * &second.upper,
                        ];
                        let mut expected_lower = products[0].clone();
                        let mut expected_upper = products[0].clone();
                        for product in products.into_iter().skip(1) {
                            if product < expected_lower {
                                expected_lower = product.clone();
                            }
                            if product > expected_upper {
                                expected_upper = product;
                            }
                        }

                        let product = first.multiply(&second);
                        assert_eq!(product.lower, expected_lower);
                        assert_eq!(product.upper, expected_upper);
                        for scalar in -3_i64..=3 {
                            assert_eq!(
                                first.multiply_scalar(&HyperRational::new(scalar)),
                                first.multiply(&CertifiedRationalInterval::point(
                                    HyperRational::new(scalar),
                                ))
                            );
                        }
                    }
                }
            }
        }
    }
}
