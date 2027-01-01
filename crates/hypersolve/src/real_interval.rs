//! Conservative intervals over arbitrary exact scalar endpoints.
//!
//! Enclosures use only certified STRICT sign and order decisions. An
//! unresolved enclosure returns `None`; terminal approximation belongs to
//! the consuming predicate, never to interval arithmetic.

use std::cmp::Ordering;

use hyperreal::{Rational as HyperRational, Real, RealSign, ZeroKnowledge};
use num::bigint::Sign;

use crate::curve_resultant::{BivariatePolynomial, PolynomialProofError};
use crate::work_budget::{self, WorkKind};

/// Reuse a known zero from the scalar or its retained evidence before
/// asking the strict sign predicate. An unresolved sign returns `None`.
pub(crate) fn strict_real_sign(value: &Real) -> Option<RealSign> {
    if value.zero_status() == ZeroKnowledge::Zero {
        return Some(RealSign::Zero);
    }
    match crate::classify_real_sign_predicate(value, hyperlimit::PredicatePolicy::STRICT).value()? {
        crate::PredicateSign::Negative => Some(RealSign::Negative),
        crate::PredicateSign::Zero => Some(RealSign::Zero),
        crate::PredicateSign::Positive => Some(RealSign::Positive),
    }
}

/// Exact STRICT order: identity and rational shortcuts, then a certified
/// comparison predicate, then the certified sign of the difference.
pub(crate) fn strict_compare_reals(left: &Real, right: &Real) -> Option<Ordering> {
    if std::ptr::eq(left, right) {
        return Some(Ordering::Equal);
    }
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        return left.partial_cmp(right);
    }
    if let Some(ordering) =
        crate::compare_real_predicate(left, right, hyperlimit::PredicatePolicy::STRICT).value()
    {
        return Some(ordering);
    }
    strict_real_sign(&(left - right)).map(|sign| match sign {
        RealSign::Negative => Ordering::Less,
        RealSign::Zero => Ordering::Equal,
        RealSign::Positive => Ordering::Greater,
    })
}

/// A closed interval `[lower, upper]` with exact endpoints. Callers constructing
/// or modifying the public bounds must establish `lower <= upper`. Arithmetic
/// uses that ordering. [`Self::from_values`] computes an ordered hull when all
/// required comparisons can be proved.
#[derive(Clone, Debug, PartialEq)]
pub struct RealInterval {
    /// Included minimum. Arithmetic assumes this is at most [`Self::upper`].
    pub lower: Real,
    /// Included maximum. Equal endpoints represent a single value.
    pub upper: Real,
}

impl RealInterval {
    #[inline]
    /// Returns the sign of every value in a certified interval that excludes zero.
    pub fn strict_nonzero_sign(&self) -> Option<RealSign> {
        if Self::compare_to_zero(&self.lower) == Some(Ordering::Greater) {
            Some(RealSign::Positive)
        } else if Self::compare_to_zero(&self.upper) == Some(Ordering::Less) {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    /// Use the scalar's immediate sign first, then ask the strict comparison predicate.
    fn compare_to_zero(value: &Real) -> Option<Ordering> {
        value
            .immediate_sign()
            .map(|sign| match sign {
                RealSign::Negative => Ordering::Less,
                RealSign::Zero => Ordering::Equal,
                RealSign::Positive => Ordering::Greater,
            })
            .or_else(|| strict_compare_reals(value, &Real::zero()))
    }

    /// Returns the exact interval sum.
    pub fn add(&self, other: &Self) -> Self {
        Self {
            lower: &self.lower + &other.lower,
            upper: &self.upper + &other.upper,
        }
    }

    /// Returns the exact interval difference.
    pub fn subtract(&self, other: &Self) -> Self {
        Self {
            lower: &self.lower - &other.upper,
            upper: &self.upper - &other.lower,
        }
    }

    /// Enclose all products. When both inputs straddle zero, sums of same-sign
    /// corner products give conservative bounds. If the remaining corner
    /// comparisons needed for an enclosure are undecided, return `None`.
    pub fn multiply(&self, other: &Self) -> Option<Self> {
        let first_lower = Self::compare_to_zero(&self.lower);
        let first_upper = Self::compare_to_zero(&self.upper);
        let second_lower = Self::compare_to_zero(&other.lower);
        let second_upper = Self::compare_to_zero(&other.upper);
        let first_nonnegative = matches!(first_lower, Some(Ordering::Equal | Ordering::Greater));
        let first_nonpositive = matches!(first_upper, Some(Ordering::Less | Ordering::Equal));
        let second_nonnegative = matches!(second_lower, Some(Ordering::Equal | Ordering::Greater));
        let second_nonpositive = matches!(second_upper, Some(Ordering::Less | Ordering::Equal));
        let first_spans_zero =
            first_lower == Some(Ordering::Less) && first_upper == Some(Ordering::Greater);
        let second_spans_zero =
            second_lower == Some(Ordering::Less) && second_upper == Some(Ordering::Greater);
        if first_nonnegative {
            if second_nonnegative {
                return Some(Self {
                    lower: &self.lower * &other.lower,
                    upper: &self.upper * &other.upper,
                });
            } else if second_nonpositive {
                return Some(Self {
                    lower: &self.upper * &other.lower,
                    upper: &self.lower * &other.upper,
                });
            } else if second_spans_zero {
                return Some(Self {
                    lower: &self.upper * &other.lower,
                    upper: &self.upper * &other.upper,
                });
            }
        }
        if first_nonpositive {
            if second_nonnegative {
                return Some(Self {
                    lower: &self.lower * &other.upper,
                    upper: &self.upper * &other.lower,
                });
            } else if second_nonpositive {
                return Some(Self {
                    lower: &self.upper * &other.upper,
                    upper: &self.lower * &other.lower,
                });
            } else if second_spans_zero {
                return Some(Self {
                    lower: &self.lower * &other.upper,
                    upper: &self.lower * &other.lower,
                });
            }
        }
        if first_spans_zero && second_nonnegative {
            return Some(Self {
                lower: &self.lower * &other.upper,
                upper: &self.upper * &other.upper,
            });
        }
        if first_spans_zero && second_nonpositive {
            return Some(Self {
                lower: &self.upper * &other.lower,
                upper: &self.lower * &other.lower,
            });
        }

        // Both intervals cross zero. The sums are conservative exact bounds:
        // each lower product is nonpositive and each upper product is
        // nonnegative, so no comparison between deep exact expressions is
        // required merely to select a corner.
        if first_spans_zero && second_spans_zero {
            return Some(Self {
                lower: &self.lower * &other.upper + &self.upper * &other.lower,
                upper: &self.lower * &other.lower + &self.upper * &other.upper,
            });
        }

        let products = [
            &self.lower * &other.lower,
            &self.lower * &other.upper,
            &self.upper * &other.lower,
            &self.upper * &other.upper,
        ];
        Self::from_values(products)
    }

    /// Enclose the image of one variable under squaring. Both endpoint
    /// signs must be decidable. Across zero the minimum is zero. If the
    /// larger magnitude is undecided, the sum of the endpoint squares
    /// supplies a conservative upper bound.
    pub fn square(&self) -> Option<Self> {
        let zero = Real::zero();
        let lower_sign = Self::compare_to_zero(&self.lower)?;
        let upper_sign = Self::compare_to_zero(&self.upper)?;
        if lower_sign != Ordering::Less {
            return Some(Self {
                lower: &self.lower * &self.lower,
                upper: &self.upper * &self.upper,
            });
        }
        if upper_sign != Ordering::Greater {
            return Some(Self {
                lower: &self.upper * &self.upper,
                upper: &self.lower * &self.lower,
            });
        }
        let lower_magnitude = -self.lower.clone();
        let lower_square = &self.lower * &self.lower;
        let upper_square = &self.upper * &self.upper;
        let upper = match strict_compare_reals(&lower_magnitude, &self.upper) {
            Some(Ordering::Greater) => lower_square,
            Some(Ordering::Less | Ordering::Equal) => upper_square,
            None => lower_square + upper_square,
        };
        Some(Self { lower: zero, upper })
    }

    /// Multiply by the reciprocal interval once a strict sign separates
    /// the denominator from zero. Return `None` if separation, either
    /// reciprocal or the product enclosure cannot be certified.
    pub fn divide(&self, other: &Self) -> Option<Self> {
        let denominator_is_positive =
            Self::compare_to_zero(&other.lower) == Some(Ordering::Greater);
        let denominator_is_negative = Self::compare_to_zero(&other.upper) == Some(Ordering::Less);
        if !denominator_is_positive && !denominator_is_negative {
            return None;
        }
        self.divide_by_separated(other)
    }

    /// Enclose division on the positive-denominator chart. A lower endpoint
    /// with unknown, negative, or zero sign cannot certify this chart.
    pub(crate) fn divide_by_positive(&self, other: &Self) -> Option<Self> {
        if Self::compare_to_zero(&other.lower) != Some(Ordering::Greater) {
            return None;
        }
        self.divide_by_separated(other)
    }

    /// Form reciprocal bounds after the caller has proved the entire
    /// denominator interval lies on one side of zero.
    fn divide_by_separated(&self, other: &Self) -> Option<Self> {
        // Reciprocal is strictly decreasing on either side of zero.  Once the
        // denominator interval is certified not to cross zero, its endpoint
        // order therefore supplies the reciprocal bounds directly; asking the
        // generic exact comparator to rediscover that order only replays the
        // denominator DAG and can turn a proved division into uncertainty.
        let reciprocal = Self {
            lower: (Real::one() / &other.upper).ok()?,
            upper: (Real::one() / &other.lower).ok()?,
        };
        self.multiply(&reciprocal)
    }

    /// Enclose a polynomial with coefficients in ascending power order.
    /// An empty slice gives zero. Horner evaluation can overestimate the
    /// range and returns `None` if a product enclosure is undecided.
    pub fn evaluate_power_basis(coefficients: &[Real], parameter: &Self) -> Option<Self> {
        let mut value = Self {
            lower: Real::zero(),
            upper: Real::zero(),
        };
        for coefficient in coefficients.iter().rev() {
            value = value.multiply(parameter)?;
            value.lower += coefficient;
            value.upper += coefficient;
        }
        Some(value)
    }

    /// Enclose a bivariate polynomial over a parameter box. Rows ascend
    /// in powers of `first`, with each row evaluated in `second`. Empty
    /// rows contribute zero. Either Horner pass can return `None` if a
    /// required product enclosure is undecided.
    pub fn evaluate_bivariate_power_basis(
        polynomial: &BivariatePolynomial,
        first: &Self,
        second: &Self,
    ) -> Option<Self> {
        let mut value = Self {
            lower: Real::zero(),
            upper: Real::zero(),
        };
        for row in polynomial.coefficients.iter().rev() {
            value = value.multiply(first)?;
            value = value.add(&Self::evaluate_power_basis(row, second)?);
        }
        Some(value)
    }

    /// Enclose square roots of the input's nonnegative part. A negative lower
    /// bound is clipped to zero. A wholly negative interval or an undecided
    /// required endpoint sign yields `None`. With a precision, the result uses
    /// outward dyadic bounds when they can be certified.
    ///
    /// With `None`, positive endpoints retain their exact scalar roots. For a grid
    /// exponent `p <= 0`, the rational path scales the numerator by `2^(-2p)` before
    /// integer square root. A nonrational radicand is first enclosed on the requested
    /// grid. A coarser positive exponent uses a certified grid enclosure of the scalar
    /// root. Intersecting that enclosure with the nonnegative half-line
    /// preserves the principal branch even when the grid is coarse.
    /// The exponent sets the spacing, with no independent bound on
    /// enclosure width, temporary integer size or total work.
    pub fn nonnegative_square_root(&self, precision: Option<i32>) -> Option<Self> {
        let zero = Real::zero();
        if Self::compare_to_zero(&self.upper)? == Ordering::Less {
            return None;
        }
        let endpoint = |value: &Real, lower: bool| {
            if let Some(precision) = precision {
                // Round the radicand outward first when it is not already
                // rational; the integer root of that bound stays outward.
                let enclosed;
                let radicand = match value.exact_rational_ref() {
                    Some(rational) => rational,
                    None => {
                        let [low, high] = value.certified_dyadic_interval(precision)?;
                        enclosed = if lower { low } else { high };
                        &enclosed
                    }
                };
                if radicand.sign() == num::bigint::Sign::Minus {
                    return lower.then(Real::zero);
                }
                if let Some(bound) = rational_dyadic_square_root_bound(radicand, precision, lower) {
                    return Some(Real::new(bound));
                }
            }
            let root = value.clone().sqrt().ok()?;
            let Some(precision) = precision else {
                return Some(root);
            };
            let [low, high] = root.certified_dyadic_interval(precision)?;
            if lower && low.sign() == Sign::Minus {
                return Some(Real::zero());
            }
            Some(Real::new(if lower { low } else { high }))
        };
        let lower = match Self::compare_to_zero(&self.lower)? {
            Ordering::Greater => endpoint(&self.lower, true)?,
            Ordering::Equal | Ordering::Less => zero,
        };
        let upper = match Self::compare_to_zero(&self.upper)? {
            Ordering::Greater => endpoint(&self.upper, false)?,
            Ordering::Equal => Real::zero(),
            Ordering::Less => return None,
        };
        Some(Self { lower, upper })
    }

    /// Return the minimum and maximum of a nonempty array. An empty array or
    /// an undecided comparison with a current extremum gives `None`.
    pub fn from_values<const N: usize>(values: [Real; N]) -> Option<Self> {
        let mut values = values.into_iter();
        let first = values.next()?;
        let mut lower = first.clone();
        let mut upper = first;
        for value in values {
            if strict_compare_reals(&value, &lower)? == Ordering::Less {
                lower = value.clone();
            }
            if strict_compare_reals(&value, &upper)? == Ordering::Greater {
                upper = value;
            }
        }
        Some(Self { lower, upper })
    }
}

/// Certifies one strict sign of a polynomial whose Bernstein controls are
/// rational intervals `[lower, upper]`, by bounded de Casteljau subdivision.
/// Returns `Ok(None)` for an empty control net, reversed bounds, or failure to
/// certify a single sign. Subdivision stops at an unresolved node at depth
/// ten or after at least 256 visited nodes. A failed bound at a shared
/// endpoint also ends the search. None of these outcomes proves a root.
///
/// Each attempted midpoint split costs one [`WorkKind::RootRefinement`]
/// unit for the lower and upper bounds together. A direct convex hull
/// proof needs none. Work denial or cancellation preserves the receipt in
/// [`PolynomialProofError::BudgetExceeded`]. A refused table or stack
/// reservation returns [`PolynomialProofError::StorageUnavailable`].
/// The counter does not bound integer sizes or scalar allocations.
pub fn rational_interval_bernstein_strict_sign(
    controls: Vec<[HyperRational; 2]>,
) -> Result<Option<RealSign>, PolynomialProofError> {
    work_budget::check_work()?;
    let result = certify_bernstein_bounds(controls);
    work_budget::check_work()?;
    result
}

/// Try the convex hull first, then traverse dyadic children left first.
/// Keep the independent positive scales of both integer bounds intact.
/// The caller checks the work scope on entry and before publication.
fn certify_bernstein_bounds(
    controls: Vec<[HyperRational; 2]>,
) -> Result<Option<RealSign>, PolynomialProofError> {
    use crate::integer_interpolation::reserved_row;
    use crate::root_isolation::midpoint_subdivide_integer_bernstein;

    if controls.iter().any(|[lower, upper]| lower > upper) {
        return Ok(None);
    }
    // Preserve the cheap convex-hull certificate before clearing denominators.
    if strict_bernstein_bound(controls.iter().map(|control| control[0].sign()), Sign::Plus) {
        return Ok(Some(RealSign::Positive));
    }
    if strict_bernstein_bound(
        controls.iter().map(|control| control[1].sign()),
        Sign::Minus,
    ) {
        return Ok(Some(RealSign::Negative));
    }
    let (Some(first), Some(last)) = (controls.first(), controls.last()) else {
        return Ok(None);
    };
    let positive_endpoints = first[0].sign() == Sign::Plus && last[0].sign() == Sign::Plus;
    let negative_endpoints = first[1].sign() == Sign::Minus && last[1].sign() == Sign::Minus;
    // Subdivision preserves both outer endpoint intervals. A uniform strict
    // sign needs both of those intervals to certify it.
    if !positive_endpoints && !negative_endpoints {
        return Ok(None);
    }

    // Midpoint subdivision is linear and the tests compare each bound with
    // zero. Clear each bound's denominators once. The integer midpoint helper
    // keeps every child vector under one positive scale, so lower and upper
    // signs are the same as in the rational interval tableau.
    let mut integer_bounds = [Vec::new(), Vec::new()];
    let mut values = reserved_row(controls.len())?;
    for (bound, integers) in integer_bounds.iter_mut().enumerate() {
        values.clear();
        values.extend(controls.iter().map(|control| &control[bound]));
        HyperRational::write_primitive_bigint_ratio(&values, integers)?;
    }
    drop(values);
    drop(controls);
    let mut pending = Vec::new();
    pending.try_reserve(1)?;
    pending.push((integer_bounds, 0_u8));
    let mut certified_sign = None;
    let mut visited = 0_usize;
    while let Some(([lower, upper], depth)) = pending.pop() {
        work_budget::check_work()?;
        visited += 1;
        let segment_sign =
            if strict_bernstein_bound(lower.iter().map(|value| value.sign()), Sign::Plus) {
                Some(RealSign::Positive)
            } else if strict_bernstein_bound(upper.iter().map(|value| value.sign()), Sign::Minus) {
                Some(RealSign::Negative)
            } else {
                None
            };
        if let Some(segment_sign) = segment_sign {
            match certified_sign {
                Some(previous) if previous != segment_sign => return Ok(None),
                Some(_) => {}
                None => certified_sign = Some(segment_sign),
            }
            continue;
        }
        if depth == 10 || visited >= 256 {
            return Ok(None);
        }

        work_budget::consume(WorkKind::RootRefinement, 1)?;
        pending.try_reserve(2)?;
        let Some((lower_left, lower_right)) = midpoint_subdivide_integer_bernstein(lower)? else {
            return Ok(None);
        };
        let Some((upper_left, upper_right)) = midpoint_subdivide_integer_bernstein(upper)? else {
            return Ok(None);
        };
        // The original endpoints force the only possible strict sign.
        // Every further partition keeps this midpoint. Its bound must
        // certify that sign for this interval proof to succeed.
        if (positive_endpoints && lower_right[0].sign() != Sign::Plus)
            || (negative_endpoints && upper_right[0].sign() != Sign::Minus)
        {
            return Ok(None);
        }
        pending.push(([lower_right, upper_right], depth + 1));
        pending.push(([lower_left, upper_left], depth + 1));
    }
    Ok(certified_sign)
}

/// Test for strict endpoint signs and compatible weak interior signs. Bernstein
/// convex combinations then have the required strict sign on the closed unit interval.
fn strict_bernstein_bound(
    mut signs: impl DoubleEndedIterator<Item = Sign>,
    required: Sign,
) -> bool {
    signs.next() == Some(required)
        && signs.next_back().is_none_or(|last| last == required)
        && signs.all(|sign| sign == required || sign == Sign::NoSign)
}

/// Whether two certified signs are strictly positive and strictly negative.
pub fn strict_signs_are_opposite(first: Option<RealSign>, second: Option<RealSign>) -> bool {
    matches!(
        (first, second),
        (Some(RealSign::Positive), Some(RealSign::Negative))
            | (Some(RealSign::Negative), Some(RealSign::Positive))
    )
}

/// Round a nonnegative rational square root down (`lower`) or up to a
/// multiple of `2^precision`. The integer root of the scaled quotient is
/// exact only if its square equals the quotient and the division was exact.
/// Returns `None` for negative input, a positive exponent, or a shift count
/// that cannot fit in `usize`. Temporary integer sizes grow with the input
/// and requested precision.
fn rational_dyadic_square_root_bound(
    value: &HyperRational,
    precision: i32,
    lower: bool,
) -> Option<HyperRational> {
    use num::bigint::{BigInt, BigUint, Sign};
    use num::{Integer, One, Zero};
    if value.sign() == Sign::Minus || precision > 0 {
        return None;
    }
    let shift = usize::try_from(precision.unsigned_abs()).ok()?;
    // floor(sqrt(n / d) * 2^shift) = floor(sqrt(floor(n * 4^shift / d))).
    let scaled = value.numerator() << shift.checked_mul(2)?;
    let (quotient, remainder) = scaled.div_rem(value.denominator());
    let root = quotient.sqrt();
    let exact = remainder.is_zero() && &root * &root == quotient;
    let grid = if lower || exact {
        root
    } else {
        root + BigUint::one()
    };
    HyperRational::from_bigint_fraction(
        BigInt::from_biguint(Sign::Plus, grid),
        BigUint::one() << shift,
    )
    .ok()
}

#[cfg(test)]
/// Independent square-root oracles for outward rounding on a dyadic grid.
mod square_root_tests {
    use super::*;

    #[test]
    /// Verify exact squares, adjacent bounds on √2, negative input, and enclosure of an interval.
    fn rational_square_root_bounds_are_outward_dyadic_and_exact_on_squares() {
        let quarter_nine = HyperRational::new(9) / HyperRational::new(4);
        for lower in [true, false] {
            assert_eq!(
                rational_dyadic_square_root_bound(&quarter_nine, -8, lower),
                Some(HyperRational::new(3) / HyperRational::new(2))
            );
        }
        let two = HyperRational::new(2);
        let low = rational_dyadic_square_root_bound(&two, -20, true).unwrap();
        let high = rational_dyadic_square_root_bound(&two, -20, false).unwrap();
        assert!(&low * &low < two && two < &high * &high);
        assert_eq!(
            &high - &low,
            HyperRational::new(1) / HyperRational::new(1 << 20)
        );
        assert_eq!(
            rational_dyadic_square_root_bound(&HyperRational::new(-1), -4, true),
            None
        );
        let interval = RealInterval {
            lower: Real::new(two.clone()),
            upper: Real::new(quarter_nine),
        };
        let root = interval.nonnegative_square_root(Some(-20)).unwrap();
        assert_eq!(root.lower, Real::new(low));
        assert_eq!(
            root.upper,
            Real::new(HyperRational::new(3) / HyperRational::new(2))
        );
    }

    /// The scaled integer quotient can be a perfect square while the rational
    /// radicand lies strictly above it. Check the neighboring grid points
    /// through the interval consumer at unit and fractional spacing.
    #[test]
    fn square_quotient_with_remainder_rounds_upper_endpoint_up() {
        for precision in [0, -1, -4] {
            let scale = HyperRational::new(1 << -precision);
            let value = HyperRational::new(17) / (HyperRational::new(16) * &scale * &scale);
            let interval = RealInterval {
                lower: Real::new(value.clone()),
                upper: Real::new(value.clone()),
            };
            let root = interval.nonnegative_square_root(Some(precision)).unwrap();
            let low = HyperRational::new(1) / &scale;
            let high = HyperRational::new(2) / &scale;
            assert!(&low * &low < value && value < &high * &high);
            assert_eq!(root.lower, Real::new(low));
            assert_eq!(root.upper, Real::new(high));
        }
    }
}
