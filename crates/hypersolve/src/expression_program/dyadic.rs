//! Enclose demanded expression nodes over a Cartesian product of dyadic intervals.
use crate::integer_interpolation::reserved_row;
use hyperinterval::{DomainCoverage, DyadicBudget, DyadicInterval, IntervalError, RangeEnclosure};
use hyperreal::Real;

use super::{
    BinaryOperation, ExpressionBudget, ExpressionError, ExpressionNode, ExpressionProgram,
    UnaryOperation,
};

/// Additional smooth-domain checks for source-bound Jacobian enclosures.
mod regularity;
/// The derivative domain check can remain inconclusive at a removable singularity.
///
pub use regularity::RegularJacobianEnclosure;
/// Read column-major partials as interval matrix entries.
#[cfg(feature = "interval-lattice")]
mod matrix;
#[cfg(feature = "interval-lattice")]
/// Columns follow the chosen derivative variables even if binding order differs.
///
pub use matrix::JacobianMatrix;

impl ExpressionProgram {
    /// Enclose every output over the Cartesian product of the input intervals.
    ///
    /// Success certifies that each reached operation covers its whole operand
    /// enclosure. Partial-domain images are refused, including when dependency
    /// overestimation prevents a proof for otherwise valid exact inputs. Original
    /// domain guards remain active under zero factors or zero powers. An empty
    /// input product maps to canonical empty outputs after binding/graph checks;
    /// zero input dimensions instead form the nonempty unit product.
    ///
    /// The exact owned definition stays authoritative. Graph traversal uses
    /// `graph_budget`; interval arithmetic uses the separate `arithmetic_budget`.
    /// `precision` is spacing for rounded native operations and constant
    /// enclosures, not a final-width guarantee. Exact sums/products keep their
    /// native grids. Structurally rational constants use native budgeted
    /// conversion before coefficient copies or normalization. Other Hyperreal
    /// constant enclosure refinement is outside both
    /// budgets' total-work accounting; this API is not a wholly bounded field
    /// evaluator. Graph cancellation cannot interrupt that scalar refinement or
    /// a native interval operation. No interval result is retained between calls.
    pub fn eval_dyadic(
        &self,
        values: &[DyadicInterval],
        precision: i32,
        graph_budget: &mut ExpressionBudget,
        arithmetic_budget: &mut DyadicBudget,
    ) -> Result<Vec<DyadicInterval>, ExpressionError> {
        graph_budget.charge(0)?;
        let source = self.definition();
        if values.len() != source.variables.len() {
            return Err(ExpressionError::BindingCount {
                expected: source.variables.len(),
                actual: values.len(),
            });
        }
        graph_budget.entries(&[
            source.variables.len(),
            source.nodes.len(),
            source.outputs.len(),
        ])?;
        graph_budget.charge(values.len())?;
        if values.iter().any(DyadicInterval::is_empty) {
            graph_budget.charge(source.outputs.len())?;
            let mut outputs = reserved_row(source.outputs.len())?;
            outputs.resize_with(source.outputs.len(), DyadicInterval::empty);
            graph_budget.charge(0)?;
            return Ok(outputs);
        }
        self.evaluate_dyadic(
            values,
            graph_budget,
            &mut DyadicArithmetic {
                precision,
                budget: arithmetic_budget,
            },
            None,
        )
    }

    /// Evaluate the validated graph in output order and visit left operands first.
    /// A shared value is copied under the dyadic budget and moved on its last use.
    /// Marked unary nodes must also meet the requested regularity condition.
    fn evaluate_dyadic(
        &self,
        values: &[DyadicInterval],
        budget: &mut ExpressionBudget,
        arithmetic: &mut DyadicArithmetic<'_>,
        regularity: Option<&[bool]>,
    ) -> Result<Vec<DyadicInterval>, ExpressionError> {
        budget.charge(0)?;
        let source = self.definition();
        if values.len() != source.variables.len() {
            return Err(ExpressionError::BindingCount {
                expected: source.variables.len(),
                actual: values.len(),
            });
        }
        budget.entries(&[
            source.variables.len(),
            source.nodes.len(),
            source.outputs.len(),
        ])?;
        let mut uses = self.operand_uses(budget)?;
        budget.charge(source.nodes.len())?;
        let mut cache: Vec<Option<DyadicInterval>> = reserved_row(source.nodes.len())?;
        cache.resize_with(source.nodes.len(), || None);
        let mut outputs = Vec::new();
        let mut tasks = Vec::new();
        for &root in &source.outputs {
            budget.charge(1)?;
            tasks.try_reserve(1)?;
            tasks.push((root, false));
            while let Some((index, ready)) = tasks.pop() {
                budget.charge(1)?;
                if cache[index].is_some() {
                    continue;
                }
                let node = &source.nodes[index];
                if !ready {
                    let [left, right] = node.inputs();
                    super::schedule(&mut tasks, index, left, right)?;
                    continue;
                }
                let value = match node {
                    ExpressionNode::Constant(value) => arithmetic
                        .constant(value)
                        .map_err(|error| DyadicArithmetic::copy_error(index, error))?,
                    ExpressionNode::Variable(_) => arithmetic
                        .copy(&values[self.slots()[index].expect("validated binding")])
                        .map_err(|error| DyadicArithmetic::copy_error(index, error))?,
                    ExpressionNode::Unary { operation, input } => {
                        let value =
                            consume_dyadic_operand(&mut cache, &mut uses, *input, arithmetic)
                                .map_err(|error| DyadicArithmetic::copy_error(*input, error))?;
                        let regular = if regularity
                            .and_then(|active| active.get(index))
                            .copied()
                            .unwrap_or(false)
                        {
                            arithmetic
                                .regular_input(*operation, &value)
                                .map_err(|error| DyadicArithmetic::copy_error(index, error))?
                        } else {
                            true
                        };
                        let result = arithmetic
                            .unary(*operation, value)
                            .map_err(|error| DyadicArithmetic::operation_error(index, error))?;
                        // Preserve original domain failures before reporting a
                        // stronger differentiability proof as unavailable.
                        if !regular {
                            return Err(ExpressionError::RegularityNotCertified { node: index });
                        }
                        result
                    }
                    ExpressionNode::Binary {
                        operation,
                        left,
                        right,
                    } => {
                        let left = consume_dyadic_operand(&mut cache, &mut uses, *left, arithmetic)
                            .map_err(|error| DyadicArithmetic::copy_error(*left, error))?;
                        let right =
                            consume_dyadic_operand(&mut cache, &mut uses, *right, arithmetic)
                                .map_err(|error| DyadicArithmetic::copy_error(*right, error))?;
                        arithmetic
                            .binary(*operation, left, right)
                            .map_err(|error| DyadicArithmetic::operation_error(index, error))?
                    }
                };
                cache[index] = Some(value);
            }
            outputs.try_reserve(1)?;
            outputs.push(
                consume_dyadic_operand(&mut cache, &mut uses, root, arithmetic)
                    .map_err(|error| DyadicArithmetic::copy_error(root, error))?,
            );
        }
        budget.charge(0)?;
        Ok(outputs)
    }
}

/// Requested rounding grid and shared native arithmetic account for one evaluation.
struct DyadicArithmetic<'a> {
    /// Binary grid exponent for constants and operations that round outward.
    precision: i32,
    /// Per-stage magnitude limit and remaining arithmetic work.
    budget: &'a mut DyadicBudget,
}

/// Distinguish a native arithmetic error from inability to certify the whole operand domain.
enum DyadicFailure {
    /// Error returned by the underlying dyadic operation.
    Native(
        /// Native cause retained for node attribution.
        IntervalError,
    ),
    /// The native image covers only part of the operand enclosure.
    DomainNotCertified,
}

impl From<IntervalError> for DyadicFailure {
    /// Preserve the native error until the traversal attaches its node index.
    fn from(error: IntervalError) -> Self {
        Self::Native(error)
    }
}

/// Grid-aligned range of `value^power` for a positive integer power, or `None`
/// when the general rational-power path must be used.
///
/// Such a power is defined on every real, and its exact image of a closed
/// interval is a closed interval, so the tight outward grid image of the
/// general rational power equals the exact interval power enclosed outward on
/// the same grid. This skips the branch, pole and extended-interval machinery.
/// When the exact endpoint powers could exceed the per-stage bit limit, the
/// general path, which first removes each endpoint's own trailing zeros, keeps
/// its original size behavior. If an exact endpoint falls below the stored
/// exponent floor, defer to that same path to round directly to the requested grid.
pub(crate) fn positive_power(
    value: &DyadicInterval,
    power: u32,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, IntervalError> {
    debug_assert!(power >= 1);
    let Some((lower, upper, scale)) = value.bounds() else {
        return Ok(None);
    };
    let bits = lower.bits().max(upper.bits()).checked_mul(u64::from(power));
    if bits.is_none_or(|bits| bits > budget.max_bits()) {
        return Ok(None);
    }
    let power_scale = i64::from(scale) * i64::from(power);
    if power_scale < i64::from(i32::MIN) {
        // A normalized interval at this scale has at least one odd endpoint.
        // Its power keeps that odd endpoint unless an even power across zero
        // selects zero and the power of the larger magnitude instead.
        if !power.is_multiple_of(2) || !value.signs().contains_zero() {
            return Ok(None);
        }
        let largest = lower.magnitude().max(upper.magnitude());
        let twos = largest
            .trailing_zeros()
            .expect("nonzero interval at a negative scale");
        let required = (i64::from(i32::MIN) - power_scale) as u64;
        if twos < required.div_ceil(u64::from(power)) {
            return Ok(None);
        }
    }
    Ok(Some(
        value
            .checked_pow(power, budget)?
            .regrid(precision, budget)?,
    ))
}
/// Image of one unary primitive over a whole interval, with the same domain
/// and guard contract as [`ExpressionProgram::eval_dyadic`]; `None` when the
/// operand is not certified to lie inside the primitive's domain.
#[cfg(feature = "taylor-model")]
pub(crate) fn unary_image(
    operation: UnaryOperation,
    value: DyadicInterval,
    precision: i32,
    budget: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, IntervalError> {
    match (DyadicArithmetic { precision, budget }).unary(operation, value) {
        Ok(value) => Ok(Some(value)),
        Err(DyadicFailure::DomainNotCertified) => Ok(None),
        Err(DyadicFailure::Native(error)) => Err(error),
    }
}
/// Extract the range only after proving that the image covers the entire operand box.
fn complete<T>(image: RangeEnclosure<T>) -> Result<T, DyadicFailure> {
    if image.domain == DomainCoverage::Complete {
        Ok(image.range)
    } else {
        Err(DyadicFailure::DomainNotCertified)
    }
}

impl DyadicArithmetic<'_> {
    /// Attach the failing node to a constant, binding, copy or comparison error.
    fn copy_error(node: usize, source: IntervalError) -> ExpressionError {
        ExpressionError::Enclosure { node, source }
    }
    /// Attribute a domain refusal or native arithmetic failure to its operation node.
    fn operation_error(node: usize, error: DyadicFailure) -> ExpressionError {
        match error {
            DyadicFailure::Native(source) => ExpressionError::Enclosure { node, source },
            DyadicFailure::DomainNotCertified => ExpressionError::DomainNotCertified { node },
        }
    }
    /// Enclose the exact scalar constant at the requested precision.
    fn constant(&mut self, value: &Real) -> Result<DyadicInterval, IntervalError> {
        DyadicInterval::from_real(value, self.precision, self.budget)
    }
    /// Copy a retained interval on its original grid under the native magnitude and work limits.
    fn copy(&mut self, value: &DyadicInterval) -> Result<DyadicInterval, IntervalError> {
        // Native exponent one copies on the original grid and charges its
        // mantissas. Calling Clone here would escape arithmetic accounting.
        value.checked_pow(1, self.budget)
    }
    /// Evaluate one unary node with its original domain guard, including exclusion of zero to the zeroth power.
    fn unary(
        &mut self,
        operation: UnaryOperation,
        value: DyadicInterval,
    ) -> Result<DyadicInterval, DyadicFailure> {
        let p = self.precision;
        let b = &mut *self.budget;
        match operation {
            UnaryOperation::Neg => Ok(value.neg(b)?),
            UnaryOperation::PowI(exponent) => {
                // Hyperinterval's set power deliberately defines x^0 at zero;
                // the original Expr/Real grammar does not. Do not erase it.
                if exponent == 0 && value.signs().contains_zero() {
                    return Err(if value.is_singleton() {
                        IntervalError::EmptyDomain.into()
                    } else {
                        DyadicFailure::DomainNotCertified
                    });
                }
                if let Ok(power @ 1..) = u32::try_from(exponent)
                    && let Some(range) = positive_power(&value, power, p, b)?
                {
                    return Ok(range);
                }
                let image = value.pow_rational(&exponent.into(), &1.into(), p, b)?;
                Ok(complete(image)?.hull(b)?.finite_range(b)?)
            }
            UnaryOperation::Sqrt => complete(value.sqrt(p, b)?),
            UnaryOperation::Sin => complete(value.sin(p, b)?),
            UnaryOperation::Cos => complete(value.cos(p, b)?),
            UnaryOperation::Ln | UnaryOperation::Log10 => {
                let range = complete(value.log(p, b)?)?.finite_range(b)?;
                if operation == UnaryOperation::Log10 {
                    // Keep the constant denominator positive even when the
                    // requested output grid is coarser than log(10).
                    let ten = DyadicInterval::point(10.into(), 0)?;
                    let denominator = complete(ten.log(p.min(0), b)?)?.finite_range(b)?;
                    Ok(range.div(&denominator, p, b)?)
                } else {
                    Ok(range)
                }
            }
            UnaryOperation::Asin => complete(value.asin(p, b)?),
            UnaryOperation::Acos => complete(value.acos(p, b)?),
            UnaryOperation::Acosh => complete(value.acosh(p, b)?),
            UnaryOperation::Atanh => Ok(complete(value.atanh(p, b)?)?.finite_range(b)?),
        }
    }
    /// Use exact dyadic sums, differences and products, and outward grid division with its denominator guard.
    fn binary(
        &mut self,
        operation: BinaryOperation,
        left: DyadicInterval,
        right: DyadicInterval,
    ) -> Result<DyadicInterval, DyadicFailure> {
        Ok(match operation {
            BinaryOperation::Add => left.add(&right, self.budget)?,
            BinaryOperation::Sub => left.sub(&right, self.budget)?,
            BinaryOperation::Mul => left.mul(&right, self.budget)?,
            BinaryOperation::Div => left.div(&right, self.precision, self.budget)?,
        })
    }
}

/// Consume one counted reference. Move the final use out of its slot or make a charged copy for a shared use.
fn consume_dyadic_operand(
    cache: &mut [Option<DyadicInterval>],
    uses: &mut [usize],
    index: usize,
    arithmetic: &mut DyadicArithmetic<'_>,
) -> Result<DyadicInterval, IntervalError> {
    uses[index] -= 1;
    if uses[index] == 0 {
        Ok(cache[index].take().expect("last use of evaluated operand"))
    } else {
        arithmetic.copy(cache[index].as_ref().expect("shared evaluated operand"))
    }
}
