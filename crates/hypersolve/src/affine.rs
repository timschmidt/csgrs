//! Affine residual forms for exact solver evaluation.
//!
//! This module keeps affine row structure next to the solver model instead of
//! rediscovering it while forming residuals or Jacobians. The dense f64 solver
//! adapter still owns lossy lowering, but affine rows can now preserve exact
//! coefficient/product-sum shape up to that boundary.

use std::collections::HashMap;

use hyperreal::{Real, RealExactSetFacts};

use crate::model::{Problem, Variable};
use crate::symbolic::{Expr, ExprEvalError, ExpressionStack, SymbolId, SymbolRef};

/// Exact coefficients for one affine residual row.
///
/// Stores `constant + sum(coefficients[i] * variables[i])` in the extraction problem’s
/// column order. Direct replay takes the caller’s variable slice in that order.
#[derive(Clone, Debug, PartialEq)]
pub struct AffineResidual {
    /// Exact contribution independent of all model columns.
    constant: Real,
    /// One scalar per model column, retaining zero coefficients.
    coefficients: Vec<Real>,
    /// Joint scalar representation facts for the constant and the complete coefficient vector.
    coefficient_exact: RealExactSetFacts,
    /// Count of coefficients whose structural facts do not establish zero.
    nonzero_coefficient_count: usize,
}

impl AffineResidual {
    /// Extract an affine residual form from an expression.
    ///
    /// Collect sums, differences, negation, scalar multiples, division by an evaluable
    /// nonzero constant and first powers. Unknown symbols, unsupported shapes and
    /// failed constant evaluation decline extraction, as does a refused
    /// traversal stack. Coefficient storage still allocates independently.
    /// A mathematically affine expression
    /// can still require simplification before this collector recognizes it.
    pub fn from_expr(expression: &Expr, problem: &Problem) -> Option<Self> {
        let mut builder = AffineBuilder::new(problem);
        builder.collect(expression, Real::one())?;
        Some(builder.finish())
    }

    /// Return the residual constant term.
    pub fn constant(&self) -> &Real {
        &self.constant
    }

    /// Return coefficients in source-problem variable order.
    pub fn coefficients(&self) -> &[Real] {
        &self.coefficients
    }

    /// Return exact-set facts for coefficients plus the constant term.
    pub fn coefficient_exact(&self) -> RealExactSetFacts {
        self.coefficient_exact
    }

    /// Count coefficients that may contribute, including those with undecided zero status.
    pub fn nonzero_coefficient_count(&self) -> usize {
        self.nonzero_coefficient_count
    }

    /// Return true when all variable coefficients have a structural zero proof.
    pub fn is_constant(&self) -> bool {
        self.nonzero_coefficient_count == 0
    }

    /// Returns whether all coefficients and the constant are exact rationals.
    pub fn is_exact_rational(&self) -> bool {
        self.coefficient_exact.all_exact_rational
    }

    /// Evaluate the constant and dense coefficient vector against the supplied columns.
    ///
    /// Requires the extraction-time column order, the same number of columns and a binding
    /// for each column, including zero coefficients. A length mismatch or missing binding
    /// returns [`ExprEvalError`]. Up to four columns use a fixed-arity product sum.
    /// Larger rows accumulate products in column order.
    pub fn eval_real(
        &self,
        variables: &[Variable],
        bindings: &HashMap<SymbolId, Real>,
    ) -> Result<Real, ExprEvalError> {
        if self.coefficients.len() != variables.len() {
            return Err(ExprEvalError::ResidualShapeMismatch {
                expected_coefficients: self.coefficients.len(),
                actual_variables: variables.len(),
            });
        }

        let values = variables
            .iter()
            .map(|variable| {
                bindings.get(&variable.symbol).ok_or_else(|| {
                    ExprEvalError::UnboundSymbol(SymbolRef::new(
                        variable.symbol,
                        Some(variable.name.clone()),
                    ))
                })
            })
            .collect::<Result<Vec<_>, _>>()?;

        let value_exact = Real::exact_set_facts(values.iter().copied());
        if self.is_exact_rational() && value_exact.all_exact_rational {
            match self.coefficients.len() {
                0 => return Ok(self.constant.clone()),
                1 => {
                    let one = Real::one();
                    return Ok(Real::exact_rational_signed_product_sum_known_exact(
                        [true, true],
                        [[&self.coefficients[0], values[0]], [&self.constant, &one]],
                    ));
                }
                2 => {
                    let one = Real::one();
                    return Ok(Real::exact_rational_signed_product_sum_known_exact(
                        [true, true, true],
                        [
                            [&self.coefficients[0], values[0]],
                            [&self.coefficients[1], values[1]],
                            [&self.constant, &one],
                        ],
                    ));
                }
                3 => {
                    let one = Real::one();
                    return Ok(Real::exact_rational_signed_product_sum_known_exact(
                        [true, true, true, true],
                        [
                            [&self.coefficients[0], values[0]],
                            [&self.coefficients[1], values[1]],
                            [&self.coefficients[2], values[2]],
                            [&self.constant, &one],
                        ],
                    ));
                }
                4 => {
                    let one = Real::one();
                    return Ok(Real::exact_rational_signed_product_sum_known_exact(
                        [true, true, true, true, true],
                        [
                            [&self.coefficients[0], values[0]],
                            [&self.coefficients[1], values[1]],
                            [&self.coefficients[2], values[2]],
                            [&self.coefficients[3], values[3]],
                            [&self.constant, &one],
                        ],
                    ));
                }
                _ => {}
            }
        }

        match self.coefficients.len() {
            0 => Ok(self.constant.clone()),
            1 => {
                let one = Real::one();
                Ok(Real::signed_product_sum(
                    [true, true],
                    [[&self.coefficients[0], values[0]], [&self.constant, &one]],
                ))
            }
            2 => {
                let one = Real::one();
                Ok(Real::signed_product_sum(
                    [true, true, true],
                    [
                        [&self.coefficients[0], values[0]],
                        [&self.coefficients[1], values[1]],
                        [&self.constant, &one],
                    ],
                ))
            }
            3 => {
                let one = Real::one();
                Ok(Real::signed_product_sum(
                    [true, true, true, true],
                    [
                        [&self.coefficients[0], values[0]],
                        [&self.coefficients[1], values[1]],
                        [&self.coefficients[2], values[2]],
                        [&self.constant, &one],
                    ],
                ))
            }
            4 => {
                let one = Real::one();
                Ok(Real::signed_product_sum(
                    [true, true, true, true, true],
                    [
                        [&self.coefficients[0], values[0]],
                        [&self.coefficients[1], values[1]],
                        [&self.coefficients[2], values[2]],
                        [&self.coefficients[3], values[3]],
                        [&self.constant, &one],
                    ],
                ))
            }
            _ => self.eval_fallback(variables, bindings),
        }
    }

    /// Accumulate a dense row in order, looking up each variable’s symbol before multiplying.
    fn eval_fallback(
        &self,
        variables: &[Variable],
        bindings: &HashMap<SymbolId, Real>,
    ) -> Result<Real, ExprEvalError> {
        let mut value = self.constant.clone();
        for (coefficient, variable) in self.coefficients.iter().zip(variables) {
            let binding = bindings.get(&variable.symbol).ok_or_else(|| {
                ExprEvalError::UnboundSymbol(SymbolRef::new(
                    variable.symbol,
                    Some(variable.name.clone()),
                ))
            })?;
            value += coefficient.clone() * binding.clone();
        }
        Ok(value)
    }
}

/// Collect affine terms using the variable order of the borrowed problem.
struct AffineBuilder<'a> {
    /// Model whose symbol table assigns columns during collection.
    problem: &'a Problem,
    /// Running sum of scaled symbol contributions in column order.
    coefficients: Vec<Real>,
    /// Running sum of scaled scalar contributions.
    constant: Real,
}

impl<'a> AffineBuilder<'a> {
    /// Start a zero residual with one coefficient per problem variable.
    fn new(problem: &'a Problem) -> Self {
        Self {
            problem,
            coefficients: vec![Real::zero(); problem.variables.len()],
            constant: Real::zero(),
        }
    }

    /// Accumulate scaled leaves in source order. Delay a subtraction's
    /// sign reversal until the left subtree has finished. Scalar products
    /// retain their original order, including the left constant check.
    fn collect(&mut self, mut expression: &Expr, mut scale: Real) -> Option<()> {
        let mut pending = ExpressionStack::new();
        loop {
            match expression {
                Expr::Constant(value) => {
                    self.constant = self.constant.clone() + scale * value.clone();
                }
                Expr::Symbol(symbol) => {
                    let column = self
                        .problem
                        .variables
                        .iter()
                        .position(|variable| variable.symbol == symbol.id)?;
                    self.coefficients[column] = self.coefficients[column].clone() + scale;
                }
                Expr::Add(left, right) | Expr::Sub(left, right) => {
                    pending
                        .push((
                            right.as_ref(),
                            scale.clone(),
                            matches!(expression, Expr::Sub(..)),
                        ))
                        .ok()?;
                    expression = left;
                    continue;
                }
                Expr::Neg(value) => {
                    scale = -scale;
                    expression = value;
                    continue;
                }
                Expr::Mul(left, right) => {
                    if let Some(constant) = left.constant_value().ok().flatten() {
                        (expression, scale) = (right, scale * constant);
                    } else {
                        let constant = right.constant_value().ok().flatten()?;
                        (expression, scale) = (left, scale * constant);
                    }
                    continue;
                }
                Expr::Div(left, right) => {
                    let denominator = right.constant_value().ok().flatten()?;
                    let reciprocal = (Real::one() / denominator).ok()?;
                    (expression, scale) = (left, scale * reciprocal);
                    continue;
                }
                Expr::PowI(value, 1) => {
                    expression = value;
                    continue;
                }
                // A zeroth power still excludes a zero base.
                Expr::PowI(..)
                | Expr::Sqrt(_)
                | Expr::Sin(_)
                | Expr::Cos(_)
                | Expr::Ln(_)
                | Expr::Log10(_)
                | Expr::Asin(_)
                | Expr::Acos(_)
                | Expr::Acosh(_)
                | Expr::Atanh(_) => return None,
            }
            let Some((right, saved, subtract)) = pending.pop() else {
                return Some(());
            };
            expression = right;
            scale = if subtract { -saved } else { saved };
        }
    }

    /// Compute representation and structural zero facts, then move the coefficients into the retained form.
    fn finish(self) -> AffineResidual {
        let mut values = self.coefficients.iter().collect::<Vec<_>>();
        values.push(&self.constant);
        let coefficient_exact = Real::exact_set_facts(values);
        let nonzero_coefficient_count = self
            .coefficients
            .iter()
            .filter(|coefficient| {
                !matches!(
                    coefficient.structural_facts().zero,
                    hyperreal::ZeroKnowledge::Zero
                )
            })
            .count();
        AffineResidual {
            constant: self.constant,
            coefficients: self.coefficients,
            coefficient_exact,
            nonzero_coefficient_count,
        }
    }
}
