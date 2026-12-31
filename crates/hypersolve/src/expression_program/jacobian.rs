//! Source-bound differentiation through bounded local Expr templates.
use crate::integer_interpolation::reserved_row;
use triomphe::Arc;

use hyperreal::Real;

use super::{
    BinaryOperation, ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode,
    ExpressionProgram, UnaryOperation,
};
use crate::{Expr, SymbolId};

/// An owned source and its generated symbolic partial derivatives.
///
/// The executable program first evaluates every original output, then partials
/// in column-major order. Keeping these source outputs preserves domain guards
/// even when a derivative is identically zero. A derivative formula can have a
/// smaller domain than a differentiable composite (for example at a removable
/// chain-rule singularity); failure to evaluate it is not proof of
/// nondifferentiability. Construction alone makes no smoothness or trajectory
/// certificate. The `interval-program` feature supplies `enclose_regular` for
/// a separate sufficient source-domain regularity proof.
///
/// Identity and replay consist of [`Self::source`]'s complete definition and the
/// ordered [`Self::variables`]. Replay validates the source and calls
/// [`ExpressionProgram::jacobian`] again; serialized derivative nodes or flags
/// are not evidence of the association.
#[derive(Clone, Debug)]
pub struct JacobianProgram {
    /// Original graph whose outputs and domain guards precede the generated partials.
    source: ExpressionProgram,
    /// Distinct binding identifiers in derivative-column order.
    variables: Arc<[SymbolId]>,
    /// Executable graph containing the source outputs and each requested derivative column.
    program: ExpressionProgram,
}

impl JacobianProgram {
    /// Original validated source, including its exact constants and bindings.
    pub fn source(&self) -> &ExpressionProgram {
        &self.source
    }

    /// Distinct differentiation variables, in column order.
    pub fn variables(&self) -> &[SymbolId] {
        &self.variables
    }

    /// Borrow the executable whose outputs are the original values followed
    /// by all requested columns of symbolic partial derivatives.
    ///
    /// Its ordinary point and interval evaluators retain their resource and
    /// domain contracts. Do not discard the original outputs' domain checks
    /// when using derivative values as evidence about the source.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }

    /// Index of the requested partial in the combined evaluation output.
    pub fn partial_output(&self, row: usize, column: usize) -> Option<usize> {
        let rows = self.source.definition().outputs.len();
        (row < rows && column < self.variables.len()).then(|| rows + column * rows + row)
    }
}

impl ExpressionProgram {
    /// Build source-bound symbolic partials with bounded graph expansion.
    ///
    /// Each reachable source node is visited once per requested variable. Small
    /// local templates use the existing `Expr::derivative` rules, then substitute
    /// original node references into a shared flat graph. No source expression
    /// tree is reconstructed. Generated zero derivatives elide only derivative
    /// work. Evaluation still checks every original output. Nodes unreachable
    /// from those outputs remain in the validated definition and contribute
    /// no derivative or domain constraint.
    ///
    /// Graph budget charges include source copies, variable validation, local
    /// rule expansions, template compilation/import and final validation.
    /// Template expansion is a fixed-size operation for one grammar node,
    /// including i64 exponent boundaries. Scalar cloning and arithmetic inside
    /// those templates remain outside total-work/heap accounting, as with
    /// `compile`. Cancellation is cooperative between charged stages. Work
    /// already spent is not refunded. Flat graph tables, names and owners
    /// report storage refusal before publication. The fixed local boxed
    /// `Expr` templates and scalar payloads retain their own allocation
    /// behavior. Failed attempts retain no derived cache.
    pub fn jacobian(
        &self,
        variables: &[SymbolId],
        budget: &mut ExpressionBudget,
    ) -> Result<JacobianProgram, ExpressionError> {
        budget.charge(0)?;
        let source = self.definition();
        let outputs = source
            .outputs
            .len()
            .checked_mul(variables.len())
            .and_then(|n| n.checked_add(source.outputs.len()))
            .ok_or(ExpressionError::SizeExhausted)?;
        budget.entries(&[source.variables.len(), source.nodes.len(), outputs])?;
        super::bindings(variables, Some(&source.variables), budget)?;
        budget.charge(variables.len())?;
        let variables: Arc<[SymbolId]> = Arc::try_from_header_and_slice((), variables)
            .map_err(|_| ExpressionError::StorageUnavailable)?
            .into();
        if variables.is_empty() || source.outputs.is_empty() {
            budget.charge(0)?;
            return Ok(JacobianProgram {
                source: self.clone(),
                variables,
                program: self.clone(),
            });
        }
        let uses = self.operand_uses(budget)?;
        let mut builder = Builder::from_source(source, outputs, budget)?;
        let zero = builder.push(ExpressionNode::Constant(Real::zero()))?;
        let one = builder.push(ExpressionNode::Constant(Real::one()))?;
        let mut derivatives = Vec::new();
        for variable in variables.iter() {
            builder.budget.charge(source.nodes.len())?;
            derivatives.clear();
            derivatives.try_reserve_exact(source.nodes.len())?;
            derivatives.resize(source.nodes.len(), zero);
            for (index, node) in source.nodes.iter().enumerate() {
                builder.budget.charge(1)?;
                if uses[index] == 0 {
                    continue;
                }
                derivatives[index] = match node {
                    ExpressionNode::Constant(_) => zero,
                    ExpressionNode::Variable(reference) => {
                        if reference.id == *variable {
                            one
                        } else {
                            zero
                        }
                    }
                    ExpressionNode::Unary { operation, input } => {
                        let derivative = derivatives[*input];
                        if derivative == zero {
                            zero
                        } else {
                            let template = unary(*operation, Expr::anonymous_symbol(SymbolId(0)));
                            let partial = builder.partial(template, 0, &[*input], zero, one)?;
                            builder.chain(partial, derivative, zero, one)?
                        }
                    }
                    ExpressionNode::Binary {
                        operation,
                        left,
                        right,
                    } => {
                        let mut terms = [zero; 2];
                        for (column, input) in [*left, *right].into_iter().enumerate() {
                            let derivative = derivatives[input];
                            if derivative != zero {
                                let template = binary(
                                    *operation,
                                    Expr::anonymous_symbol(SymbolId(0)),
                                    Expr::anonymous_symbol(SymbolId(1)),
                                );
                                let partial = builder.partial(
                                    template,
                                    column as u32,
                                    &[*left, *right],
                                    zero,
                                    one,
                                )?;
                                terms[column] = builder.chain(partial, derivative, zero, one)?;
                            }
                        }
                        match terms {
                            [a, b] if a == zero => b,
                            [a, b] if b == zero => a,
                            [left, right] => builder.push(ExpressionNode::Binary {
                                operation: BinaryOperation::Add,
                                left,
                                right,
                            })?,
                        }
                    }
                };
            }
            for &root in &source.outputs {
                builder.budget.charge(1)?;
                builder.definition.outputs.push(derivatives[root]);
            }
        }
        let program = Self::from_definition(builder.definition, builder.budget)?;
        budget.charge(0)?;
        Ok(JacobianProgram {
            source: self.clone(),
            variables,
            program,
        })
    }
}

/// Append nodes to a shared expression definition under its final output and graph resource allowance.
pub(super) struct Builder<'a> {
    /// Working binding, node and output tables prior to final validation.
    pub(super) definition: ExpressionDefinition,
    /// Final output count reserved in definition-size checks, including roots still to be appended.
    pub(super) outputs: usize,
    /// Shared work, entry and cancellation authority for graph generation.
    pub(super) budget: &'a mut ExpressionBudget,
}
impl<'a> Builder<'a> {
    /// Copy every source guard and node before appending derivatives.
    /// Both callers check the final output count, including the source
    /// prefix, before entering. Each additional output spends at least
    /// one work unit, so cap the reservation at the remaining work.
    pub(super) fn from_source(
        source: &ExpressionDefinition,
        outputs: usize,
        budget: &'a mut ExpressionBudget,
    ) -> Result<Self, ExpressionError> {
        budget.charge(source.variables.len() + source.outputs.len())?;
        let mut definition = ExpressionDefinition {
            variables: reserved_row(source.variables.len())?,
            nodes: Vec::new(),
            outputs: reserved_row(
                outputs.min(source.outputs.len().saturating_add(budget.remaining_work())),
            )?,
        };
        definition.variables.extend_from_slice(&source.variables);
        definition.outputs.extend_from_slice(&source.outputs);
        for node in &source.nodes {
            budget.charge(1)?;
            definition.nodes.try_reserve(1)?;
            definition.nodes.push(node.copied(None)?);
        }
        Ok(Self {
            definition,
            outputs,
            budget,
        })
    }

    /// Check entry capacity and charge work before appending a node and returning its index.
    pub(super) fn push(&mut self, node: ExpressionNode) -> Result<usize, ExpressionError> {
        self.budget.entries(&[
            self.definition.variables.len(),
            self.definition.nodes.len(),
            1,
            self.outputs,
        ])?;
        self.budget.charge(1)?;
        let index = self.definition.nodes.len();
        self.definition.nodes.try_reserve(1)?;
        self.definition.nodes.push(node);
        Ok(index)
    }
    /// Multiply a local partial and its input derivative, reusing the designated zero and one nodes.
    pub(super) fn chain(
        &mut self,
        partial: usize,
        derivative: usize,
        zero: usize,
        one: usize,
    ) -> Result<usize, ExpressionError> {
        if partial == zero || derivative == zero {
            Ok(zero)
        } else if partial == one {
            Ok(derivative)
        } else if derivative == one {
            Ok(partial)
        } else {
            self.push(ExpressionNode::Binary {
                operation: BinaryOperation::Mul,
                left: partial,
                right: derivative,
            })
        }
    }
    /// Differentiate a local operator template, compile it and import its nodes with operand references bound to the source graph.
    pub(super) fn partial(
        &mut self,
        template: Expr,
        variable: u32,
        inputs: &[usize],
        zero: usize,
        one: usize,
    ) -> Result<usize, ExpressionError> {
        self.budget.charge(1)?;
        let derivative = template.derivative(SymbolId(variable));
        let parameters = [SymbolId(0), SymbolId(1)];
        let program =
            ExpressionProgram::compile(&[derivative], &parameters[..inputs.len()], self.budget)?;
        let source = program.definition();
        let mut imported = reserved_row(source.nodes.len().min(self.budget.remaining_work()))?;
        for node in &source.nodes {
            self.budget.charge(1)?;
            let index = match node {
                ExpressionNode::Variable(reference) => inputs[reference.id.0 as usize],
                ExpressionNode::Constant(value) if value == &Real::zero() => zero,
                ExpressionNode::Constant(value) if value == &Real::one() => one,
                ExpressionNode::Constant(value) => {
                    self.push(ExpressionNode::Constant(value.clone()))?
                }
                ExpressionNode::Unary { operation, input } => self.push(ExpressionNode::Unary {
                    operation: *operation,
                    input: imported[*input],
                })?,
                ExpressionNode::Binary {
                    operation,
                    left,
                    right,
                } => self.push(ExpressionNode::Binary {
                    operation: *operation,
                    left: imported[*left],
                    right: imported[*right],
                })?,
            };
            imported.push(index);
        }
        Ok(imported[source.outputs[0]])
    }
}

/// Build the symbolic binary expression used by local differentiation and graph replay.
pub(super) fn binary(operation: BinaryOperation, left: Expr, right: Expr) -> Expr {
    match operation {
        BinaryOperation::Add => left + right,
        BinaryOperation::Sub => left - right,
        BinaryOperation::Mul => left * right,
        BinaryOperation::Div => left / right,
    }
}
/// Build the symbolic unary expression with the original operation and integer exponent, where applicable.
pub(super) fn unary(operation: UnaryOperation, value: Expr) -> Expr {
    match operation {
        UnaryOperation::Neg => -value,
        UnaryOperation::PowI(n) => value.powi(n),
        UnaryOperation::Sqrt => value.sqrt(),
        UnaryOperation::Sin => value.sin(),
        UnaryOperation::Cos => value.cos(),
        UnaryOperation::Ln => value.ln(),
        UnaryOperation::Log10 => value.log10(),
        UnaryOperation::Asin => value.asin(),
        UnaryOperation::Acos => value.acos(),
        UnaryOperation::Acosh => value.acosh(),
        UnaryOperation::Atanh => value.atanh(),
    }
}
