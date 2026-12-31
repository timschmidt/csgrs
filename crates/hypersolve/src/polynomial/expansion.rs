//! Shared expression grammar for exact root equations and quadratic
//! coefficient forms. Each consumer supplies its symbol, degree and
//! arithmetic rules and selects the powers it can expand.

use crate::symbolic::{Expr, ExprEvalError, ExpressionStack};
use hyperreal::Real;
use std::collections::TryReserveError;
use std::ops::RangeBounds;

/// Why an expression could not supply coefficients for isolation or report replay.
pub(crate) enum ExtractionError {
    /// Unsupported expression, incompatible variables or a noninvertible denominator.
    Unsupported,
    /// A sign or exact division needed for a nonzero guard was inconclusive.
    Undecided,
    /// A pending operation, guard, proof or coefficient row could not be reserved.
    StorageUnavailable,
}

impl From<TryReserveError> for ExtractionError {
    /// A failed reservation provides no evidence about polynomial structure.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Suspended coefficient work. Binary arithmetic visits the left
/// operand first. Division checks its constant denominator first.
enum Pending<'a, T> {
    /// Resume the parent after extracting its first operand.
    First(
        /// Unary operation to apply or binary parent whose right operand is still pending.
        &'a Expr,
    ),
    /// Combine the saved left polynomial with the next result.
    Combine(
        /// Source node selecting addition, subtraction or multiplication.
        &'a Expr,
        /// Completed left operand, retained in the consumer's coefficient representation.
        T,
    ),
    /// Apply a certified reciprocal after the numerator is complete.
    Scale(
        /// Inverse of the constant divisor, computed before visiting the numerator.
        Real,
    ),
}

/// Visit a borrowed tree left to right, except for checking divisors
/// before numerators. Decline powers outside the admitted grammar before
/// inspecting the base. The power callback may retain nonzero guards
/// needed after finishing the complete expression.
pub(crate) fn expand<T>(
    expression: &Expr,
    exponents: impl RangeBounds<i64>,
    leaf: impl Fn(&Expr) -> Result<T, ExtractionError>,
    scale: impl Fn(T, Real) -> T,
    add: impl Fn(T, T) -> Result<T, ExtractionError>,
    multiply: impl Fn(T, T) -> Result<T, ExtractionError>,
    mut power: impl FnMut(T, i64) -> Result<T, ExtractionError>,
) -> Result<T, ExtractionError> {
    let mut pending = ExpressionStack::new();
    let mut node = expression;
    loop {
        let mut row = match node {
            Expr::Constant(_) | Expr::Symbol(_) => leaf(node)?,
            Expr::PowI(_, exponent) if !exponents.contains(exponent) => {
                return Err(ExtractionError::Unsupported);
            }
            Expr::Add(left, _)
            | Expr::Sub(left, _)
            | Expr::Mul(left, _)
            | Expr::Neg(left)
            | Expr::PowI(left, _) => {
                pending.push(Pending::First(node))?;
                node = left;
                continue;
            }
            Expr::Div(left, right) => {
                let denominator = match right.constant_value() {
                    Ok(Some(value)) => value,
                    Err(ExprEvalError::StorageUnavailable) => {
                        return Err(ExtractionError::StorageUnavailable);
                    }
                    _ => return Err(ExtractionError::Unsupported),
                };
                let reciprocal =
                    (Real::one() / denominator).map_err(|_| ExtractionError::Unsupported)?;
                pending.push(Pending::Scale(reciprocal))?;
                node = left;
                continue;
            }
            Expr::Sqrt(_)
            | Expr::Sin(_)
            | Expr::Cos(_)
            | Expr::Ln(_)
            | Expr::Log10(_)
            | Expr::Asin(_)
            | Expr::Acos(_)
            | Expr::Acosh(_)
            | Expr::Atanh(_) => return Err(ExtractionError::Unsupported),
        };
        loop {
            row = match pending.pop() {
                None => return Ok(row),
                Some(Pending::First(Expr::Neg(_))) => scale(row, -Real::one()),
                Some(Pending::First(Expr::PowI(_, exponent))) => power(row, *exponent)?,
                Some(Pending::First(parent)) => {
                    pending.push(Pending::Combine(parent, row))?;
                    node = parent.inputs().1.expect("binary polynomial operation");
                    break;
                }
                Some(Pending::Combine(Expr::Add(..), left)) => add(left, row)?,
                Some(Pending::Combine(Expr::Sub(..), left)) => add(left, scale(row, -Real::one()))?,
                Some(Pending::Combine(Expr::Mul(..), left)) => multiply(left, row)?,
                Some(Pending::Combine(_, _)) => {
                    unreachable!("only sums, differences and products combine two rows")
                }
                Some(Pending::Scale(factor)) => scale(row, factor),
            };
        }
    }
}
