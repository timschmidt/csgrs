//! A formal perturbation retains isolated projection evidence beside overlaps.
use super::bounded::Counted;
use super::{
    BoundedOrderedFieldResultantError as Error, OrderedFieldResultantConfig,
    OrderedFieldResultantError as ArithmeticError, PolynomialArithmetic, check, copy_polynomial,
    reserve, resultant_bivariate_ordered_field, trim,
};
use crate::OrderedFieldPolynomialContext;
use crate::bareiss::DeterminantArithmetic;
use hyperreal::Real;
use std::cmp::Ordering;

/// First nonzero coefficient of `Res_y(F(x,y), P(x,y)+z)` in ascending `z`.
#[derive(Clone, Debug)]
pub struct OrderedFieldResultantPerturbation<C> {
    /// Lowest power of the formal perturbation with a nonzero coefficient.
    /// It counts common roots over the generic first-variable fiber, with
    /// their multiplicity in `F`; it does not select a real component.
    pub first_nonzero_power: usize,
    /// The nonzero coefficient, in ascending powers of the first variable.
    pub coefficients: Vec<C>,
    /// Charged base-field operations including embeddings during lifting and
    /// the final scan. Copying stored terms does not consume the allowance.
    pub coefficient_operations: usize,
}

/// Arithmetic on polynomials in the formal perturbation z. The sign of the
/// highest nonzero coefficient orders them as elements of K(z) at positive infinity.
struct PolynomialField<'a, F>(
    /// Base field that performs and accounts for operations on coefficients of z.
    &'a mut F,
);
impl<C: Clone, F: OrderedFieldPolynomialContext<C>> OrderedFieldPolynomialContext<Vec<C>>
    for PolynomialField<'_, F>
{
    /// Wrap a base-field failure or an arithmetic storage or work-scope failure.
    type Error = ArithmeticError<F::Error>;
    /// A denied workspace consumes no coefficient operation.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        Self::Error::StorageUnavailable
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {
        Self::Error::BudgetExhausted
    }
    /// Retain every stored power of z without trimming or charging a field operation.
    fn copy_coefficient(&mut self, value: &Vec<C>) -> Result<Vec<C>, Self::Error> {
        copy_polynomial(value, self.0)
    }
    /// Represent a known zero by the empty polynomial. Lift other scalars through the base context.
    fn constant(&mut self, value: &Real) -> Result<Vec<C>, Self::Error> {
        PolynomialArithmetic(self.0).constant(value)
    }
    /// Add coefficients of matching powers using the shared polynomial arithmetic.
    fn add(&mut self, a: &Vec<C>, b: &Vec<C>) -> Result<Vec<C>, Self::Error> {
        PolynomialArithmetic(self.0).add(a, b)
    }
    /// Multiply the two ascending power series as finite polynomials.
    fn multiply(&mut self, a: &Vec<C>, b: &Vec<C>) -> Result<Vec<C>, Self::Error> {
        PolynomialArithmetic(self.0).multiply(a, b)
    }
    /// Apply the real scale to each coefficient through the base field.
    fn scale(&mut self, value: &Vec<C>, scale: &Real) -> Result<Vec<C>, Self::Error> {
        PolynomialArithmetic(self.0).scale(value, scale)
    }
    /// Scan downward to the first nonzero coefficient, checking cancellation at each power.
    fn sign(&mut self, value: &Vec<C>) -> Result<Ordering, Self::Error> {
        for coefficient in value.iter().rev() {
            check()?;
            let sign = self.0.sign(coefficient).map_err(ArithmeticError::Context)?;
            if sign != Ordering::Equal {
                return Ok(sign);
            }
        }
        Ok(Ordering::Equal)
    }
    /// Stop at the highest unresolved or nonzero coefficient. An unresolved sign remains undecided.
    fn sign_if_separated(&mut self, value: &Vec<C>) -> Result<Option<Ordering>, Self::Error> {
        for coefficient in value.iter().rev() {
            check()?;
            let sign = self
                .0
                .sign_if_separated(coefficient)
                .map_err(ArithmeticError::Context)?;
            if sign != Some(Ordering::Equal) {
                return Ok(sign);
            }
        }
        Ok(Some(Ordering::Equal))
    }
    /// Retain the formal coefficients and their exact common scale.
    fn normalize_positive_scale(&mut self, _: &mut [Vec<C>]) -> Result<(), Self::Error> {
        Ok(())
    }
}

/// Unwrap a counted field error and preserve storage or work-scope failures from polynomial arithmetic.
fn arithmetic_error<E>(error: ArithmeticError<Error<E>>) -> Error<E> {
    match error {
        ArithmeticError::Context(error) => error,
        ArithmeticError::StorageUnavailable => Error::StorageUnavailable,
        ArithmeticError::BudgetExhausted => Error::BudgetExhausted,
    }
}

/// Translate the lifted resultant error back to the original coefficient field, retaining limits and required sizes.
fn nested_error<E>(error: Error<ArithmeticError<Error<E>>>) -> Error<E> {
    match error {
        Error::Coefficient(error) => arithmetic_error(error),
        Error::OperationLimit { limit } => Error::OperationLimit { limit },
        Error::MatrixLimit { required, limit } => Error::MatrixLimit { required, limit },
        Error::SizeOverflow => Error::SizeOverflow,
        Error::StorageUnavailable => Error::StorageUnavailable,
        Error::BudgetExhausted => Error::BudgetExhausted,
    }
}

/// Return the lowest nonzero term in `z` of `Res_y(F(x,y), P(x,y)+z)`.
///
/// If the ordinary resultant is nonzero it is the term of order zero.
/// Otherwise the perturbation can retain finite-contact candidates alongside
/// a common component.
///
/// Inputs have ascending `[first_power][second_power]` coefficients. The
/// original field and exact coefficient scales are preserved. `None` means
/// the entire formal resultant is zero, as for a zero first input. This
/// gives no empty-intersection certificate. For nonzero `F` of degree `d`
/// in `y` and zero `P`, the resultant is `z^d` with coefficient one. The
/// lifted second operand then has degree zero in `y`, so matrix admission
/// requires `d²` entries even though the constant shortcut avoids the matrix.
///
/// Over the generic first-variable fiber, split `F=C*Q`, where `C` contains
/// every factor supported on `P`, with its multiplicity in `F`. For positive
/// second-variable degree `m` of `P`, the first nonzero coefficient is
/// `lc_y(C)^m * Res_y(Q,P)`. Constant cases use the ordinary resultant identity.
/// Every finite isolated contact on `Q` therefore projects to a zero of this
/// coefficient. This is candidate evidence only: consumers must select the
/// original real branch, distinguish continuous contact, and validate original
/// equations, domains and denominator guards, including boundary fibers.
///
/// The existing resultant engine is lifted to polynomials in the formal `z`;
/// no specialization, interpolation, scalar materialization, or division is
/// used. One coefficient-call limit covers all original-field operations,
/// including the final coefficient scan. Copying stored terms does not
/// charge arithmetic. The original matrix admission limit
/// applies. Neither limit bounds coefficient growth, total work, heap, or one
/// caller-field operation; cancellation has the shared engine's contract.
pub fn resultant_bivariate_perturbation_ordered_field<
    C: Clone,
    F: OrderedFieldPolynomialContext<C>,
>(
    first: &[Vec<C>],
    second: &[Vec<C>],
    config: OrderedFieldResultantConfig,
    field: &mut F,
) -> Result<Option<OrderedFieldResultantPerturbation<C>>, Error<F::Error>> {
    let mut counted = Counted {
        field,
        limit: config.max_coefficient_operations,
        calls: 0,
    };
    let mut lift = |input: &[Vec<C>]| {
        check()?;
        let mut lifted = reserve(input.len())?;
        for row in input {
            check()?;
            let mut values = reserve(row.len())?;
            for coefficient in row {
                check()?;
                let copy = counted
                    .copy_coefficient(coefficient)
                    .map_err(ArithmeticError::Context)?;
                values.push(crate::integer_interpolation::array_row([copy])?);
            }
            lifted.push(values);
        }
        Ok::<_, ArithmeticError<Error<F::Error>>>(lifted)
    };
    let first = lift(first).map_err(arithmetic_error)?;
    let mut second = lift(second).map_err(arithmetic_error)?;
    if second.is_empty() {
        second
            .try_reserve(1)
            .map_err(|_| Error::StorageUnavailable)?;
        second.push(Vec::new());
    }
    if second[0].is_empty() {
        second[0]
            .try_reserve(1)
            .map_err(|_| Error::StorageUnavailable)?;
        let zero = counted.constant(&Real::zero())?;
        second[0].push(
            crate::integer_interpolation::array_row([zero])
                .map_err(|_| Error::StorageUnavailable)?,
        );
    }
    second[0][0]
        .try_reserve(1)
        .map_err(|_| Error::StorageUnavailable)?;
    second[0][0].push(counted.constant(&Real::one())?);
    let report = resultant_bivariate_ordered_field(
        &first,
        &second,
        OrderedFieldResultantConfig {
            // Inner operations are counted at the original field, not at
            // the polynomial wrapper, whose calls have variable cost.
            max_coefficient_operations: usize::MAX,
            ..config
        },
        &mut PolynomialField(&mut counted),
    )
    .map_err(nested_error)?;
    let powers = report.coefficients.iter().map(Vec::len).max().unwrap_or(0);
    for power in 0..powers {
        let mut coefficients = reserve(report.coefficients.len()).map_err(arithmetic_error)?;
        for polynomial in &report.coefficients {
            check().map_err(arithmetic_error)?;
            coefficients.push(match polynomial.get(power) {
                Some(value) => counted.copy_coefficient(value)?,
                None => counted.constant(&Real::zero())?,
            });
        }
        trim(&mut coefficients, &mut counted).map_err(arithmetic_error)?;
        if !coefficients.is_empty() {
            check().map_err(arithmetic_error)?;
            return Ok(Some(OrderedFieldResultantPerturbation {
                first_nonzero_power: power,
                coefficients,
                coefficient_operations: counted.calls,
            }));
        }
    }
    check().map_err(arithmetic_error)?;
    Ok(None)
}
