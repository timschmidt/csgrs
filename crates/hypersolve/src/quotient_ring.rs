//! Rational-map images over all roots of one polynomial via quotient-ring
//! multiplication matrices.
//!
//! For `y = numerator(x) / denominator(x)` and the roots of `source`, the
//! pencil determinant `det(N - y D)` is the product of the factors
//! `numerator(a) - y denominator(a)` over source roots `a`, counted with
//! multiplicity. Each root with a nonzero denominator contributes its finite
//! image. A common zero of source, numerator and denominator annihilates the
//! determinant. Callers selecting an image retain the original pole guards.

use hyperreal::{Rational as HyperRational, Real, RealSign};

use crate::exact_factor::checked_binomial;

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

/// Builds the quotient-ring multiplication matrices of `numerator /
/// denominator` modulo `source` from ascending power coefficients. Supply a source
/// of degree 1 through 12 with a nonzero final coefficient and nonempty map
/// polynomials. Returns `None` on invalid shape or failed scalar division.
/// The denominator matrix may be singular. The caller checks poles at selected roots.
pub fn quotient_ring_rational_map_matrices(
    source: &[Real],
    numerator: &[Real],
    denominator: &[Real],
) -> Option<QuotientRingRationalMapMatrices> {
    let degree = source.len().checked_sub(1)?;
    if degree == 0
        || degree > MAX_QUOTIENT_RING_RATIONAL_IMAGE_DEGREE
        || numerator.is_empty()
        || denominator.is_empty()
    {
        return None;
    }
    let leading = source.last()?;
    let facts = leading.structural_facts();
    if facts.sign == Some(RealSign::Zero) {
        return None;
    }
    let inverse_leading = (!facts.exact_rational)
        .then(|| leading.inverse_ref())
        .transpose()
        .ok()?;
    let numerator_matrix =
        quotient_multiplication_matrix(source, numerator, inverse_leading.as_ref())?;
    let denominator_matrix =
        quotient_multiplication_matrix(source, denominator, inverse_leading.as_ref())?;
    Some(QuotientRingRationalMapMatrices {
        degree,
        numerator: numerator_matrix,
        denominator: denominator_matrix,
    })
}

/// Column `j` contains the ascending coefficients of `x^j relation mod source`.
/// Reuse a supplied reciprocal or divide each eliminated coefficient by the source lead.
fn quotient_multiplication_matrix(
    source: &[Real],
    relation: &[Real],
    inverse_leading: Option<&Real>,
) -> Option<Vec<Real>> {
    let degree = source.len().checked_sub(1)?;
    let leading = source.last()?;
    let mut matrix = vec![Real::zero(); degree.checked_mul(degree)?];
    for column in 0..degree {
        let mut remainder = vec![Real::zero(); relation.len().checked_add(column)?];
        remainder[column..].clone_from_slice(relation);
        while remainder.len() > degree {
            let coefficient = remainder.pop()?;
            let shift = remainder.len().checked_sub(degree)?;
            let factor = if let Some(inverse) = inverse_leading {
                coefficient * inverse
            } else {
                (coefficient / leading).ok()?
            };
            for (index, source_coefficient) in source[..degree].iter().enumerate() {
                remainder[shift + index] -= &factor * source_coefficient;
            }
        }
        remainder.resize(degree, Real::zero());
        for (row, coefficient) in remainder.into_iter().enumerate() {
            matrix[row * degree + column] = coefficient;
        }
    }
    Some(matrix)
}

/// Encloses the local Bernstein coefficients of `det(N - y*D)` for `y` in
/// `[lower, upper]` from rational enclosures of the matrices at `precision`,
/// returning signs in Bernstein index order and the sign of the highest power of
/// `t` after substituting `y = lower + (upper - lower) t`. Both arrays must
/// contain exactly `degree²` entries. Returns `None` for malformed dimensions,
/// an unrepresentable or refused subset-table allocation, unavailable enclosures,
/// unresolved signs, or a vanishing highest power.
/// Subset expansion uses up to `2^degree` states. The precision argument controls
/// scalar enclosure width and supplies no total work or memory budget.
pub fn determinant_local_bernstein_signs_from_enclosures(
    matrices: &QuotientRingRationalMapMatrices,
    lower: &HyperRational,
    upper: &HyperRational,
    precision: i32,
) -> Option<(Vec<RealSign>, RealSign)> {
    let entries = matrices.degree.checked_mul(matrices.degree)?;
    if matrices.numerator.len() != entries || matrices.denominator.len() != entries {
        return None;
    }
    let enclose = |value: &Real| {
        value
            .certified_rational_interval(precision)
            .map(|interval| CertifiedRationalInterval {
                lower: interval[0].clone(),
                upper: interval[1].clone(),
            })
    };
    let numerator = matrices
        .numerator
        .iter()
        .map(enclose)
        .collect::<Option<Vec<_>>>()?;
    let denominator = matrices
        .denominator
        .iter()
        .map(enclose)
        .collect::<Option<Vec<_>>>()?;
    let span = upper - lower;
    let constants = numerator
        .iter()
        .zip(&denominator)
        .map(|(numerator, denominator)| numerator.subtract(&denominator.multiply_scalar(lower)))
        .collect::<Vec<_>>();
    let linear = denominator
        .iter()
        .map(|coefficient| coefficient.multiply_scalar(&span))
        .collect::<Vec<_>>();

    let state_count = 1_usize.checked_shl(u32::try_from(matrices.degree).ok()?)?;
    let mut partials = Vec::new();
    partials.try_reserve_exact(state_count).ok()?;
    partials.resize_with(state_count, || None);
    partials[0] = Some(vec![CertifiedRationalInterval::point(HyperRational::one())]);
    for mask in 0..state_count {
        let row = usize::try_from(mask.count_ones()).ok()?;
        if row == matrices.degree {
            continue;
        }
        let Some(partial) = partials[mask].take() else {
            continue;
        };
        for column in 0..matrices.degree {
            let column_bit = 1_usize.checked_shl(u32::try_from(column).ok()?)?;
            if mask & column_bit != 0 {
                continue;
            }
            let entry_index = row * matrices.degree + column;
            let negative = (mask >> (column + 1)).count_ones() % 2 != 0;
            let next = partials[mask | column_bit]
                .get_or_insert_with(|| vec![CertifiedRationalInterval::zero(); partial.len() + 1]);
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
    let power = partials.pop()??;
    let leading_power_sign = match power.last()?.sign()? {
        RealSign::Positive => RealSign::Positive,
        RealSign::Negative => RealSign::Negative,
        RealSign::Zero => return None,
    };
    let mut signs = Vec::with_capacity(matrices.degree + 1);
    for index in 0..=matrices.degree {
        let mut coefficient = CertifiedRationalInterval::zero();
        for (power_index, power_coefficient) in power.iter().enumerate().take(index + 1) {
            let numerator = checked_binomial(index, power_index)?;
            let denominator = checked_binomial(matrices.degree, power_index)?;
            let weight =
                HyperRational::fraction(i64::try_from(numerator).ok()?, denominator).ok()?;
            coefficient.add_assign(&power_coefficient.multiply_scalar(&weight));
        }
        signs.push(coefficient.sign()?);
    }
    Some((signs, leading_power_sign))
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
            assert!(quotient_ring_rational_map_matrices(&source, &unit, &unit).is_none());
        }
        let valid = quotient_ring_rational_map_matrices(&[Real::zero(), Real::one()], &unit, &unit);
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
                ),
                None
            );
        }
    }

    /// The entries of this pencil fit in memory, but the subset table cannot fit
    /// in an address space of this width.
    #[test]
    fn determinant_declines_unrepresentable_subset_storage() {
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
            None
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
