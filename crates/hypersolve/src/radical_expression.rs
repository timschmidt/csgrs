//! Exact expressions with one or two square-root generators over a
//! polynomial coefficient ring.
//!
//! [`SquareRootExpression`] is `rational + radical*sqrt(D)` and
//! [`TwoSquareRootExpression`] is
//! `rational + first*sqrt(A) + second*sqrt(B) + product*sqrt(A)*sqrt(B)`.
//! The radicands are supplied to the operations that need them, so the same
//! coefficients can be replayed against either sign branch. Arithmetic uses
//! the formal relations g²=D or g²=A, h²=B. Real evaluation additionally
//! needs admissible radicands and a choice of sheet. A conjugate norm can
//! vanish even when the selected real value is nonzero.

use hyperreal::Real;

use crate::DenseTensorPolynomial;
use crate::algebraic::AlgebraicRootRepresentation;
use crate::classification::UncertaintyReason::{
    self, BudgetExhausted, StorageUnavailable, Unsupported,
};
use crate::curve_resultant::TrivariatePolynomial;
use crate::tensor_support::{
    dense_reduce_selected_root_relations, dense_tensor_is_stored_zero, reduce_source_axes,
};
use crate::work_budget::check_work;

/// Exact polynomial arithmetic shared by radical expression coefficients.
///
/// Arithmetic combines compatible axes without selecting roots or deciding
/// signs. Incompatible shapes give `Unsupported`, unrepresentable grids and
/// refused buffers give `StorageUnavailable`, and a work denial gives
/// `BudgetExhausted`. Copying checks storage alone. Scalar payloads can
/// allocate independently of these container checks.
pub trait ExactPolynomialRing: Clone + Sized {
    /// Returns the zero polynomial with the smallest shape compatible with `self`.
    fn zero_like(&self) -> Result<Self, UncertaintyReason>;
    /// Copy the complete stored layout, including zeros and empty rows.
    /// Return `None` on refused container storage. Scalar payloads can
    /// allocate separately. No coefficient is evaluated or normalized.
    fn checked_copy(&self) -> Option<Self>;
    /// Returns the exact sum.
    fn add(&self, other: &Self) -> Result<Self, UncertaintyReason>;
    /// Returns the exact difference.
    fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason>;
    /// Multiplies every coefficient by `scale`.
    fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason>;
    /// Returns the exact product.
    fn multiply(&self, other: &Self) -> Result<Self, UncertaintyReason>;
    /// Combine a nonempty list of scaled polynomials in a common coefficient layout.
    fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason>;
    /// Returns a signed sum of products in one result, subtracting each
    /// product whose flag is set.
    fn sum_products(terms: &[(&Self, &Self, bool)]) -> Result<Self, UncertaintyReason>;
}

/// Once ranks and nonempty term lists have been checked, a dense operation
/// can fail on storage or on a recorded work limit. Poll before and after
/// the operation so a coefficient-bit denial survives the dense kernel.
fn dense_arithmetic(
    build: impl FnOnce() -> Option<DenseTensorPolynomial>,
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    check_work().map_err(|_| BudgetExhausted)?;
    let result = build();
    check_work().map_err(|_| BudgetExhausted)?;
    result.ok_or(StorageUnavailable)
}

impl ExactPolynomialRing for DenseTensorPolynomial {
    /// Create a constant zero with one coefficient along each existing axis.
    fn zero_like(&self) -> Result<Self, UncertaintyReason> {
        dense_arithmetic(|| {
            Self::zero(crate::tensor_resultant::unit_extents(
                self.dimensions().len(),
            )?)
        })
    }
    /// Check the shape and flat coefficient buffers independently.
    fn checked_copy(&self) -> Option<Self> {
        crate::tensor_support::try_clone_dense_tensor(self)
    }
    /// Add same-rank tensors, embedding both coefficient grids in their common extents.
    fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        if self.dimensions().len() != other.dimensions().len() {
            return Err(Unsupported);
        }
        dense_arithmetic(|| Self::add(self, other))
    }
    /// Subtract same-rank tensors in their common extents.
    fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        if self.dimensions().len() != other.dimensions().len() {
            return Err(Unsupported);
        }
        dense_arithmetic(|| Self::subtract(self, other))
    }
    /// Scale each coefficient while keeping the original axis extents.
    fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        dense_arithmetic(|| Self::scale(self, scale))
    }
    /// Convolve same-rank coefficient grids with checked result dimensions.
    fn multiply(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        if self.dimensions().len() != other.dimensions().len() {
            return Err(Unsupported);
        }
        dense_arithmetic(|| Self::multiply(self, other))
    }
    /// Accumulate a nonempty weighted sum on the common tensor axes.
    fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason> {
        let rank = terms.first().ok_or(Unsupported)?.0.dimensions().len();
        if terms.iter().any(|(p, _)| p.dimensions().len() != rank) {
            return Err(Unsupported);
        }
        dense_arithmetic(|| Self::linear_combination(terms))
    }
    /// Convolve each signed product directly into a common same-rank result.
    fn sum_products(terms: &[(&Self, &Self, bool)]) -> Result<Self, UncertaintyReason> {
        let rank = terms.first().ok_or(Unsupported)?.0.dimensions().len();
        if terms
            .iter()
            .any(|(p, q, _)| p.dimensions().len() != rank || q.dimensions().len() != rank)
        {
            return Err(Unsupported);
        }
        dense_arithmetic(|| Self::sum_products(terms))
    }
}

impl ExactPolynomialRing for TrivariatePolynomial {
    /// Create a trivariate constant with a single zero coefficient.
    fn zero_like(&self) -> Result<Self, UncertaintyReason> {
        Self::from_axis_polynomial(&[Real::zero()], 0)
    }
    /// Retain even ragged planes in their original order. A failed copy
    /// drops every provisional row without changing the input.
    fn checked_copy(&self) -> Option<Self> {
        use crate::integer_interpolation::reserved_row;
        let mut coefficients = reserved_row(self.coefficients.len()).ok()?;
        for plane in &self.coefficients {
            let mut rows = reserved_row(plane.len()).ok()?;
            for row in plane {
                rows.push(crate::root_isolation::copy_row(row).ok()?);
            }
            coefficients.push(rows);
        }
        Some(Self { coefficients })
    }
    /// Embed both three-axis grids in common extents and add their coefficients.
    fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Self::add(self, other)
    }
    /// Subtract the embedded coefficients on the three polynomial axes.
    fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Self::subtract(self, other)
    }
    /// Multiply each stored trivariate coefficient by the given scalar.
    fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        Self::scale(self, scale)
    }
    /// Convolve the three-axis power coefficients of both factors.
    fn multiply(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Self::multiply(self, other)
    }
    /// Accumulate the weighted terms using the largest extent on each axis.
    fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason> {
        Self::linear_combination(terms)
    }
    /// Accumulate signed trivariate products with checked convolution extents.
    fn sum_products(terms: &[(&Self, &Self, bool)]) -> Result<Self, UncertaintyReason> {
        Self::sum_products(terms)
    }
}

/// `rational + radical*sqrt(D)` with exact polynomial coefficients.
///
/// Use the same ordered variables and formal generator in both operands.
/// The caller supplies D when a product needs the relation g² = D. No
/// method chooses a sign of g. Arithmetic propagates the first failed
/// [coefficient operation](ExactPolynomialRing).
#[derive(Clone, Debug)]
pub struct SquareRootExpression<P> {
    /// Coefficient independent of the square-root generators.
    pub rational: P,
    /// Coefficient of `sqrt(D)`.
    pub radical: P,
}

impl<P: ExactPolynomialRing> SquareRootExpression<P> {
    /// Embeds a rational polynomial with a zero radical part.
    pub fn from_rational(rational: P) -> Result<Self, UncertaintyReason> {
        let radical = rational.zero_like()?;
        Ok(Self { rational, radical })
    }

    /// Returns the exact sum.
    pub fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.add(&other.rational)?,
            radical: self.radical.add(&other.radical)?,
        })
    }

    /// Returns the exact difference.
    pub fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.subtract(&other.rational)?,
            radical: self.radical.subtract(&other.radical)?,
        })
    }

    /// Multiplies both parts by `scale`.
    pub fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.scale(scale)?,
            radical: self.radical.scale(scale)?,
        })
    }

    /// Combine a nonempty list in the common generator. Reserve both
    /// lists of coefficient and weight references before computing the
    /// rational part. Either refusal gives `StorageUnavailable`.
    pub fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| BudgetExhausted)?;
        let mut rational = crate::integer_interpolation::reserved_row(terms.len())
            .map_err(|_| StorageUnavailable)?;
        let mut radical = crate::integer_interpolation::reserved_row(terms.len())
            .map_err(|_| StorageUnavailable)?;
        for (expression, scale) in terms {
            rational.push((&expression.rational, *scale));
            radical.push((&expression.radical, *scale));
        }
        Ok(Self {
            rational: P::linear_combination(&rational)?,
            radical: P::linear_combination(&radical)?,
        })
    }

    /// Multiplies both parts by a rational polynomial.
    pub fn multiply_rational(&self, polynomial: &P) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.multiply(polynomial)?,
            radical: self.radical.multiply(polynomial)?,
        })
    }

    /// Returns the exact product for radicand `D`.
    pub fn multiply(&self, other: &Self, radicand: &P) -> Result<Self, UncertaintyReason> {
        let radical_product = self.radical.multiply(&other.radical)?;
        Ok(Self {
            rational: P::sum_products(&[
                (&self.rational, &other.rational, false),
                (&radical_product, radicand, false),
            ])?,
            radical: P::sum_products(&[
                (&self.rational, &other.radical, false),
                (&self.radical, &other.rational, false),
            ])?,
        })
    }

    /// Returns the exact square for radicand `D`.
    pub fn square(&self, radicand: &P) -> Result<Self, UncertaintyReason> {
        self.multiply(self, radicand)
    }

    /// Returns the norm `rational^2 - radical^2*D`, whose zeros contain the
    /// zeros of both sign branches.
    pub fn projection(&self, radicand: &P) -> Result<P, UncertaintyReason> {
        let rational_squared = self.rational.multiply(&self.rational)?;
        let radical_squared = self.radical.multiply(&self.radical)?;
        rational_squared.subtract(&radical_squared.multiply(radicand)?)
    }
}

/// `rational + first*sqrt(A) + second*sqrt(B) + product*sqrt(A)*sqrt(B)`
/// with exact polynomial coefficients.
///
/// The caller fixes the generator order and the correspondence of the
/// polynomial axes. A and B can be dependent or vanish. Arithmetic only
/// substitutes g² = A and h² = B, so a nonzero coefficient tuple can
/// still represent zero on a selected sheet. Propagate failures from the
/// [coefficient ring](ExactPolynomialRing) before testing any sheet.
#[derive(Clone, Debug)]
pub struct TwoSquareRootExpression<P> {
    /// Coefficient independent of the square-root generators.
    pub rational: P,
    /// Coefficient of `sqrt(A)`.
    pub first: P,
    /// Coefficient of `sqrt(B)`.
    pub second: P,
    /// Coefficient of `sqrt(A)*sqrt(B)`.
    pub product: P,
}

impl<P: ExactPolynomialRing> TwoSquareRootExpression<P> {
    /// Copy all four coefficient layouts without evaluating either radical.
    /// A refused component discards the partial copy and leaves the source intact.
    pub(crate) fn checked_copy(&self) -> Option<Self> {
        Some(Self {
            rational: self.rational.checked_copy()?,
            first: self.first.checked_copy()?,
            second: self.second.checked_copy()?,
            product: self.product.checked_copy()?,
        })
    }

    /// Embed a rational polynomial using one zero and two checked copies.
    /// Propagate a refused zero or either refused copy.
    pub fn from_rational(rational: P) -> Result<Self, UncertaintyReason> {
        let zero = rational.zero_like()?;
        Ok(Self {
            rational,
            first: zero.checked_copy().ok_or(StorageUnavailable)?,
            second: zero.checked_copy().ok_or(StorageUnavailable)?,
            product: zero,
        })
    }

    /// Return `first * sqrt(A)` or propagate a refused zero coefficient.
    pub fn from_first_radical(first: P) -> Result<Self, UncertaintyReason> {
        let zero = first.zero_like()?;
        Ok(Self {
            rational: zero.checked_copy().ok_or(StorageUnavailable)?,
            first,
            second: zero.checked_copy().ok_or(StorageUnavailable)?,
            product: zero,
        })
    }

    /// Return `second * sqrt(B)` or propagate a refused zero coefficient.
    pub fn from_second_radical(second: P) -> Result<Self, UncertaintyReason> {
        let zero = second.zero_like()?;
        Ok(Self {
            rational: zero.checked_copy().ok_or(StorageUnavailable)?,
            first: zero.checked_copy().ok_or(StorageUnavailable)?,
            second,
            product: zero,
        })
    }

    /// Returns the exact sum, or difference when `subtract` is set.
    pub fn combine(&self, other: &Self, subtract: bool) -> Result<Self, UncertaintyReason> {
        let combine = |left: &P, right: &P| {
            if subtract {
                left.subtract(right)
            } else {
                left.add(right)
            }
        };
        Ok(Self {
            rational: combine(&self.rational, &other.rational)?,
            first: combine(&self.first, &other.first)?,
            second: combine(&self.second, &other.second)?,
            product: combine(&self.product, &other.product)?,
        })
    }

    /// Returns the exact sum.
    pub fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        self.combine(other, false)
    }

    /// Returns the exact difference.
    pub fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        self.combine(other, true)
    }

    /// Multiplies every part by `scale`.
    pub fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.scale(scale)?,
            first: self.first.scale(scale)?,
            second: self.second.scale(scale)?,
            product: self.product.scale(scale)?,
        })
    }

    /// Multiplies every part by a rational polynomial.
    pub fn multiply_rational(&self, polynomial: &P) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: self.rational.multiply(polynomial)?,
            first: self.first.multiply(polynomial)?,
            second: self.second.multiply(polynomial)?,
            product: self.product.multiply(polynomial)?,
        })
    }

    /// Returns the exact product for radicands `A` and `B`.
    pub fn multiply(
        &self,
        other: &Self,
        first_speed_squared: &P,
        second_speed_squared: &P,
    ) -> Result<Self, UncertaintyReason> {
        let speed_product = first_speed_squared.multiply(second_speed_squared)?;
        let rational = self
            .rational
            .multiply(&other.rational)?
            .add(
                &self
                    .first
                    .multiply(&other.first)?
                    .multiply(first_speed_squared)?,
            )?
            .add(
                &self
                    .second
                    .multiply(&other.second)?
                    .multiply(second_speed_squared)?,
            )?
            .add(
                &self
                    .product
                    .multiply(&other.product)?
                    .multiply(&speed_product)?,
            )?;
        let first = self
            .rational
            .multiply(&other.first)?
            .add(&self.first.multiply(&other.rational)?)?
            .add(
                &self
                    .second
                    .multiply(&other.product)?
                    .multiply(second_speed_squared)?,
            )?
            .add(
                &self
                    .product
                    .multiply(&other.second)?
                    .multiply(second_speed_squared)?,
            )?;
        let second = self
            .rational
            .multiply(&other.second)?
            .add(&self.second.multiply(&other.rational)?)?
            .add(
                &self
                    .first
                    .multiply(&other.product)?
                    .multiply(first_speed_squared)?,
            )?
            .add(
                &self
                    .product
                    .multiply(&other.first)?
                    .multiply(first_speed_squared)?,
            )?;
        let product = self
            .rational
            .multiply(&other.product)?
            .add(&self.product.multiply(&other.rational)?)?
            .add(&self.first.multiply(&other.second)?)?
            .add(&self.second.multiply(&other.first)?)?;
        Ok(Self {
            rational,
            first,
            second,
            product,
        })
    }
    /// Returns the exact square, given the radicands `A` and `B`.
    pub fn square(
        &self,
        first_speed_squared: &P,
        second_speed_squared: &P,
    ) -> Result<Self, UncertaintyReason> {
        let speed_product = first_speed_squared.multiply(second_speed_squared)?;
        let rational = self
            .rational
            .multiply(&self.rational)?
            .add(
                &self
                    .first
                    .multiply(&self.first)?
                    .multiply(first_speed_squared)?,
            )?
            .add(
                &self
                    .second
                    .multiply(&self.second)?
                    .multiply(second_speed_squared)?,
            )?
            .add(
                &self
                    .product
                    .multiply(&self.product)?
                    .multiply(&speed_product)?,
            )?;
        let two = Real::from(2_i8);
        let first = self
            .rational
            .multiply(&self.first)?
            .add(
                &self
                    .second
                    .multiply(&self.product)?
                    .multiply(second_speed_squared)?,
            )?
            .scale(&two)?;
        let second = self
            .rational
            .multiply(&self.second)?
            .add(
                &self
                    .first
                    .multiply(&self.product)?
                    .multiply(first_speed_squared)?,
            )?
            .scale(&two)?;
        let product = self
            .rational
            .multiply(&self.product)?
            .add(&self.first.multiply(&self.second)?)?
            .scale(&two)?;
        Ok(Self {
            rational,
            first,
            second,
            product,
        })
    }

    /// Eliminates the second radical, returning `(rational + first*sqrt(A))^2
    /// - B*(second + product*sqrt(A))^2` as an expression in `sqrt(A)`.
    pub fn second_norm(
        &self,
        first_radicand: &P,
        second_radicand: &P,
    ) -> Result<SquareRootExpression<P>, UncertaintyReason> {
        let first_squared = self.first.multiply(&self.first)?;
        let product_squared = self.product.multiply(&self.product)?;
        let rational = self
            .rational
            .multiply(&self.rational)?
            .add(&first_squared.multiply(first_radicand)?)?
            .subtract(
                &second_radicand.multiply(
                    &self
                        .second
                        .multiply(&self.second)?
                        .add(&product_squared.multiply(first_radicand)?)?,
                )?,
            )?;
        let radical = P::sum_products(&[
            (&self.rational, &self.first, false),
            (second_radicand, &self.second.multiply(&self.product)?, true),
        ])?
        .scale(&Real::from(2_i8))?;
        Ok(SquareRootExpression { rational, radical })
    }
}

impl TwoSquareRootExpression<DenseTensorPolynomial> {
    /// Whether every part is stored as the exact rational zero.
    pub fn is_stored_zero(&self) -> bool {
        [&self.rational, &self.first, &self.second, &self.product]
            .into_iter()
            .all(dense_tensor_is_stored_zero)
    }
    /// Whether the expression is stored as the exact constant one.
    pub fn is_stored_one(&self) -> bool {
        let Some((constant, remainder)) = self.rational.coefficients().split_first() else {
            return false;
        };
        constant
            .exact_rational_ref()
            .is_some_and(|value| value.is_one())
            && remainder.iter().all(|value| {
                value
                    .exact_rational_ref()
                    .is_some_and(|value| value.is_zero())
            })
            && [&self.first, &self.second, &self.product]
                .into_iter()
                .all(dense_tensor_is_stored_zero)
    }
    /// Reduce source powers modulo the defining equation on each selected axis.
    /// Preserve the trailing free output axis. Each tensor needs that rank.
    /// A refused copy or failed reduction retains the reason and preserves
    /// the expression for another attempt.
    pub fn reduced(
        &self,
        sources: &[AlgebraicRootRepresentation],
    ) -> Result<Self, UncertaintyReason> {
        check_work().map_err(|_| BudgetExhausted)?;
        Ok(TwoSquareRootExpression {
            rational: dense_reduce_selected_root_relations(
                self.rational.checked_copy().ok_or(StorageUnavailable)?,
                sources,
            )?,
            first: dense_reduce_selected_root_relations(
                self.first.checked_copy().ok_or(StorageUnavailable)?,
                sources,
            )?,
            second: dense_reduce_selected_root_relations(
                self.second.checked_copy().ok_or(StorageUnavailable)?,
                sources,
            )?,
            product: dense_reduce_selected_root_relations(
                self.product.checked_copy().ok_or(StorageUnavailable)?,
                sources,
            )?,
        })
    }
    /// Consume the four coefficient tensors, each with one axis per selected
    /// source and no output axis. Reuse each row until a remainder needs
    /// replacement storage. The caller supplies valid source equations.
    ///
    /// Each remainder agrees with its input at the selected tuple. A reducible
    /// equation can leave a nonzero remainder that vanishes at that tuple.
    /// A rank mismatch or empty equation is unsupported. Propagate the first
    /// failed strict reduction, including work or storage refusal, without
    /// publishing a partial expression.
    pub fn reduced_at_source_tuple(
        self,
        sources: &[AlgebraicRootRepresentation],
    ) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational: reduce_source_axes(self.rational, sources, 0)?,
            first: reduce_source_axes(self.first, sources, 0)?,
            second: reduce_source_axes(self.second, sources, 0)?,
            product: reduce_source_axes(self.product, sources, 0)?,
        })
    }
    /// Eliminate the radical variables to obtain a polynomial in the free
    /// output and retained source axes. Skip redundant squaring when a radical
    /// coefficient is stored zero, preserving radicand factors that may vanish.
    /// A zero of the returned polynomial still needs a selected-sheet check.
    /// Propagate refused coefficient copies, failed source reductions and
    /// denied products. A failed elimination does not certify an empty fiber.
    pub fn projection(
        &self,
        first_speed_squared: &DenseTensorPolynomial,
        second_speed_squared: &DenseTensorPolynomial,
        sources: &[AlgebraicRootRepresentation],
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        let expression = self.reduced(sources)?;
        let first_speed_squared = dense_reduce_selected_root_relations(
            first_speed_squared
                .checked_copy()
                .ok_or(StorageUnavailable)?,
            sources,
        )?;
        let second_speed_squared = dense_reduce_selected_root_relations(
            second_speed_squared
                .checked_copy()
                .ok_or(StorageUnavailable)?,
            sources,
        )?;
        let reduce = |polynomial| dense_reduce_selected_root_relations(polynomial, sources);
        let multiply = <DenseTensorPolynomial as ExactPolynomialRing>::multiply;
        let add = <DenseTensorPolynomial as ExactPolynomialRing>::add;
        let subtract = <DenseTensorPolynomial as ExactPolynomialRing>::subtract;
        let (retained_rational, retained_radical) =
            if dense_tensor_is_stored_zero(&expression.second)
                && dense_tensor_is_stored_zero(&expression.product)
            {
                // An absent second generator would only square the retained
                // first-generator equation, doubling its eventual norm degree.
                (expression.rational, expression.first)
            } else {
                let rational_squared =
                    reduce(multiply(&expression.rational, &expression.rational)?)?;
                let first_squared = reduce(multiply(&expression.first, &expression.first)?)?;
                let second_squared = reduce(multiply(&expression.second, &expression.second)?)?;
                let product_squared = reduce(multiply(&expression.product, &expression.product)?)?;
                let positive = add(
                    &rational_squared,
                    &reduce(multiply(&first_squared, &first_speed_squared)?)?,
                )?;
                let negative = add(
                    &second_squared,
                    &reduce(multiply(&product_squared, &first_speed_squared)?)?,
                )?;
                let retained_rational = reduce(subtract(
                    &positive,
                    &reduce(multiply(&second_speed_squared, &negative)?)?,
                )?)?;
                let cross = multiply(&expression.rational, &expression.first)?;
                let mixed = reduce(multiply(
                    &second_speed_squared,
                    &multiply(&expression.second, &expression.product)?,
                )?)?;
                let retained_radical = reduce(ExactPolynomialRing::scale(
                    &subtract(&cross, &mixed)?,
                    &Real::from(2_i8),
                )?)?;
                (retained_rational, retained_radical)
            };
        if dense_tensor_is_stored_zero(&retained_radical) {
            // The final norm would be a square. Keep its base, including any
            // radicand factors: their zeros have not been proved absent.
            return Ok(retained_rational);
        }
        let positive = multiply(&retained_rational, &retained_rational)?;
        let negative = reduce(multiply(
            &multiply(&retained_radical, &retained_radical)?,
            &first_speed_squared,
        )?)?;
        reduce(subtract(&positive, &negative)?)
    }
}
