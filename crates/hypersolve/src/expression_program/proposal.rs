//! Prepared primitive estimates for exploring an exact expression graph.
//! Only the retained source can supply input to a subsequent proof.
use super::*;

/// Failure of a primitive proposal, not a domain or nonexistence proof for its source.
#[derive(Clone, Debug)]
pub enum FloatProposalError {
    /// Graph validation, resource or cancellation failure. A stopped
    /// constant projection retains its node in [`ExpressionError::Scalar`].
    Expression(
        /// Underlying expression diagnostic, including the reached resource limit.
        ExpressionError,
    ),
    /// A supplied primitive argument is NaN or infinite.
    NonFiniteArgument {
        /// Original ordered argument slot.
        slot: usize,
    },
    /// An exact constant has no finite lossy primitive view.
    ConstantUnavailable {
        /// Original source node.
        node: usize,
    },
    /// Rounded operands fail a native operation's domain guard.
    NativeDomain {
        /// Original source node; this does not classify its exact domain.
        node: usize,
    },
    /// A native operation produced NaN or infinity.
    NonFiniteResult {
        /// Original source node.
        node: usize,
    },
}
impl fmt::Display for FloatProposalError {
    /// Include the failure variant and its source-node or argument index when available.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "primitive proposal: {self:?}")
    }
}
impl std::error::Error for FloatProposalError {
    /// Expose the underlying graph diagnostic for validation, budget and cancellation failures.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expression(error) => Some(error),
            _ => None,
        }
    }
}
impl From<ExpressionError> for FloatProposalError {
    /// Carry the original graph error through preparation or estimation.
    fn from(error: ExpressionError) -> Self {
        Self::Expression(error)
    }
}

/// Immutable association between an exact expression graph and its primitive evaluation schedule.
#[derive(Debug)]
struct ProposalData {
    /// Validated expression and binding slots that give each scheduled node its identity.
    source: ExpressionProgram,
    /// Demanded nodes in left-first dependency order, shared subexpressions appearing once.
    order: Vec<usize>,
    /// Finite projected values by original node index, populated only for demanded constants.
    constants: Vec<Option<f64>>,
}

/// An exact owned source and a prepared, explicitly lossy primitive view.
///
/// Native rounding, underflow and platform math-library differences are allowed.
/// Values are proposals only: they cannot establish containment, exclusion, signs,
/// regularity or existence. Recompute any consumed proof from `source()` using an
/// authoritative evaluator. Preparation projects demanded constants once and
/// retains the original graph; clones share this association. Replay the original
/// definition and prepare again, never deserialize a projected graph as evidence.
#[derive(Clone, Debug)]
pub struct FloatProposalProgram {
    /// Shares the exact definition and prepared estimates across clones.
    data: Arc<ProposalData>,
}

impl ExpressionProgram {
    /// Prepare primitive estimates of the demanded source DAG, in left-first order.
    ///
    /// Domain guards and sharing remain in the schedule; unused nodes are not
    /// evaluated. Constant projection uses Hyperreal's explicit lossy edge and can
    /// refine or populate primitive caches outside the graph work/heap contract.
    /// Graph cancellation is checked between charges and before publication.
    /// Failed schedule, projection table or owner reservations return
    /// [`ExpressionError::StorageUnavailable`] inside [`FloatProposalError::Expression`].
    /// Each demanded constant's [abort signal](Real::abort_signal) is checked
    /// before and after projection. An observed request returns
    /// [`ExpressionError::Scalar`] with [`Problem::Cancelled`] and the source
    /// node. Keep the signal set until this call returns. Clear it before a
    /// fresh attempt. Unused constants require no projection or signal check.
    pub fn float_proposal(
        &self,
        budget: &mut ExpressionBudget,
    ) -> Result<FloatProposalProgram, FloatProposalError> {
        budget.charge(0)?;
        let source = self.definition();
        let nodes = source.nodes.len();
        budget.check_entries(&[
            source.variables.len(),
            source.outputs.len(),
            nodes.checked_mul(5).ok_or(ExpressionError::SizeExhausted)?,
        ])?;
        budget.charge(nodes.checked_mul(2).ok_or(ExpressionError::SizeExhausted)?)?;
        let mut seen = graph_row(nodes)?;
        seen.resize(nodes, false);
        let mut constants = graph_row(nodes)?;
        constants.resize(nodes, None);
        let mut order = Vec::new();
        let mut tasks = Vec::new();
        for &root in &source.outputs {
            budget.charge(1)?;
            tasks.try_reserve_exact(1).map_err(ExpressionError::from)?;
            tasks.push((root, false));
            while let Some((node, ready)) = tasks.pop() {
                budget.charge(1)?;
                if seen[node] {
                    continue;
                }
                if !ready {
                    let [left, right] = source.nodes[node].inputs();
                    schedule(&mut tasks, node, left, right)?;
                    continue;
                }
                budget.charge(1)?;
                if let ExpressionNode::Constant(value) = &source.nodes[node] {
                    constants[node] = Some(project_constant(value, node)?);
                }
                order.try_reserve(1).map_err(ExpressionError::from)?;
                order.push(node);
                seen[node] = true;
            }
        }
        budget.charge(1)?;
        drop(tasks);
        drop(seen);
        let result = FloatProposalProgram {
            data: shared(ProposalData {
                source: self.clone(),
                order,
                constants,
            })?,
        };
        budget.charge(0)?;
        Ok(result)
    }
}

/// A stopped refinement can return a finite placeholder. Observe the
/// attached signal on both sides of the lossy conversion before accepting
/// even a cached value or classifying overflow.
fn project_constant(value: &Real, node: usize) -> Result<f64, FloatProposalError> {
    use crate::eval::{DenseEstimateError, dense_estimate};
    dense_estimate(value, &[]).map_err(|error| match error {
        DenseEstimateError::Cancelled => FloatProposalError::Expression(ExpressionError::Scalar {
            node,
            source: Problem::Cancelled,
        }),
        DenseEstimateError::Unavailable => FloatProposalError::ConstantUnavailable { node },
    })
}

impl FloatProposalProgram {
    /// Original exact source, including all bindings and unused definitions.
    pub fn source(&self) -> &ExpressionProgram {
        &self.data.source
    }

    /// Estimate outputs from finite native arguments; no enclosure is established.
    ///
    /// Each demanded node executes once, preserving left-first source guards.
    /// Constants use the estimates retained at preparation. Later changes
    /// to their scalar abort signals do not cancel this primitive evaluation.
    /// Set [`ExpressionBudget::cancellation`] to cancel the estimate itself.
    /// All native intermediates must be finite; underflow to zero is permitted.
    /// Full-width integer powers use bounded binary exponentiation, with graph
    /// admission per iteration. This is not a CPU-instruction or total-heap bound.
    /// Refused value or output storage returns [`ExpressionError::StorageUnavailable`]
    /// through the proposal error without returning a partial estimate.
    pub fn estimate(
        &self,
        arguments: &[f64],
        budget: &mut ExpressionBudget,
    ) -> Result<Vec<f64>, FloatProposalError> {
        budget.charge(0)?;
        let source = self.source().definition();
        if arguments.len() != source.variables.len() {
            return Err(ExpressionError::BindingCount {
                expected: source.variables.len(),
                actual: arguments.len(),
            }
            .into());
        }
        budget.check_entries(&[
            arguments.len(),
            source.nodes.len(),
            self.data.order.len(),
            source.outputs.len(),
        ])?;
        for (slot, value) in arguments.iter().enumerate() {
            budget.charge(1)?;
            if !value.is_finite() {
                return Err(FloatProposalError::NonFiniteArgument { slot });
            }
        }
        budget.charge(source.nodes.len())?;
        let mut values = graph_row(source.nodes.len())?;
        values.resize(source.nodes.len(), 0.0);
        for &node in &self.data.order {
            budget.charge(1)?;
            let value = match source.nodes[node] {
                ExpressionNode::Constant(_) => {
                    self.data.constants[node].expect("prepared constant")
                }
                ExpressionNode::Variable(_) => {
                    arguments[self.source().slots()[node].expect("validated binding")]
                }
                ExpressionNode::Unary { operation, input } => {
                    estimate_unary(operation, values[input], node, budget)?
                }
                ExpressionNode::Binary {
                    operation,
                    left,
                    right,
                } => match operation {
                    BinaryOperation::Add => values[left] + values[right],
                    BinaryOperation::Sub => values[left] - values[right],
                    BinaryOperation::Mul => values[left] * values[right],
                    BinaryOperation::Div => {
                        if values[right] == 0.0 {
                            return Err(FloatProposalError::NativeDomain { node });
                        }
                        values[left] / values[right]
                    }
                },
            };
            values[node] = finite(value, node)?;
        }
        budget.charge(source.outputs.len())?;
        let mut result = graph_row(source.outputs.len())?;
        result.extend(source.outputs.iter().map(|&node| values[node]));
        budget.charge(0)?;
        Ok(result)
    }
}

/// Reject a nonfinite intermediate with the index of the node that produced it.
fn finite(value: f64, node: usize) -> Result<f64, FloatProposalError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(FloatProposalError::NonFiniteResult { node })
    }
}

/// Check the domain of the rounded operand and evaluate the native operation. Integral
/// powers use the unsigned exponent magnitude and charge each repeated-squaring iteration.
fn estimate_unary(
    operation: UnaryOperation,
    value: f64,
    node: usize,
    budget: &mut ExpressionBudget,
) -> Result<f64, FloatProposalError> {
    let domain = match operation {
        UnaryOperation::PowI(exponent) => exponent > 0 || value != 0.0,
        UnaryOperation::Sqrt => value >= 0.0,
        UnaryOperation::Ln | UnaryOperation::Log10 => value > 0.0,
        UnaryOperation::Asin | UnaryOperation::Acos => value.abs() <= 1.0,
        UnaryOperation::Acosh => value >= 1.0,
        UnaryOperation::Atanh => value.abs() < 1.0,
        _ => true,
    };
    if !domain {
        return Err(FloatProposalError::NativeDomain { node });
    }
    Ok(match operation {
        UnaryOperation::Neg => -value,
        UnaryOperation::PowI(exponent) => {
            let mut n = exponent.unsigned_abs();
            let mut power = if exponent < 0 {
                finite(1.0 / value, node)?
            } else {
                value
            };
            let mut result = 1.0;
            while n != 0 {
                budget.charge(2)?;
                if n & 1 != 0 {
                    result = finite(result * power, node)?;
                }
                n >>= 1;
                if n != 0 {
                    power = finite(power * power, node)?;
                }
            }
            result
        }
        UnaryOperation::Sqrt => value.sqrt(),
        UnaryOperation::Sin => value.sin(),
        UnaryOperation::Cos => value.cos(),
        UnaryOperation::Ln => value.ln(),
        UnaryOperation::Log10 => value.log10(),
        UnaryOperation::Asin => value.asin(),
        UnaryOperation::Acos => value.acos(),
        UnaryOperation::Acosh => value.acosh(),
        UnaryOperation::Atanh => value.atanh(),
    })
}
