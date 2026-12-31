//! Source-bound affine parameter changes, retaining graph sharing and guards.
use super::{
    Arc, BinaryOperation, ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode,
    ExpressionProgram, HeaderSlice, copy_row, reserved_row,
};
use crate::SymbolId;
use hyperreal::Real;

/// Exact affine parameter change for a vector-valued derivative program.
///
/// Replaces the selected input `t` by `offset + scale*tau` and multiplies each
/// output by `scale`: `g(tau,x) = scale*f(offset+scale*tau,x)`. This is an
/// algebraic program transformation, not an ODE or invertibility certificate.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AffineParameterization {
    /// Binding identifier to reinterpret as the new parameter.
    pub variable: SymbolId,
    /// Exact input and output scale, shared by the generated graph.
    pub scale: Real,
    /// Exact offset of the selected input.
    pub offset: Real,
}

/// Immutable association between an original program and its parameter change.
/// Replay the original definition and specification; generated nodes or flags
/// alone do not establish the transformation's meaning.
#[derive(Clone, Debug)]
pub struct AffineProgram {
    /// Original validated graph retained for replay.
    source: ExpressionProgram,
    /// The parameter change and each original node's index before
    /// output scaling share one immutable allocation.
    association: Arc<HeaderSlice<AffineParameterization, [usize]>>,
    /// Executable transformed graph with output scaling applied.
    program: ExpressionProgram,
}
impl AffineProgram {
    /// Original complete source, including unused nodes and variable metadata.
    pub fn source(&self) -> &ExpressionProgram {
        &self.source
    }
    /// Exact input/output transformation.
    pub fn parameterization(&self) -> &AffineParameterization {
        &self.association.header
    }
    /// Validated transformed graph, in the original binding and output order.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }
    /// Transformed node implementing an original node, before final output scaling.
    /// Repeated references to the selected variable share one affine expression.
    /// An index outside the original node table returns `None`.
    pub fn transformed_node(&self, source_node: usize) -> Option<usize> {
        self.association.slice.get(source_node).copied()
    }
}

impl ExpressionProgram {
    /// Change a parameter and scale vector outputs through an owned shared DAG.
    ///
    /// Guards reachable from a source output remain reachable even for zero output scale. All
    /// selected-variable nodes share one affine expression, and all outputs share
    /// its scale constant. No expression tree is reconstructed or simplified.
    /// Work and entry checks cover linear graph construction, source mapping,
    /// validation and publication. Existing scalar payload/ingress and total-heap
    /// exclusions remain; cancellation is checked at charged stages. A variable
    /// missing from the source binding table produces an unbound-variable error.
    /// Refused graph storage returns [`ExpressionError::StorageUnavailable`].
    /// A failed attempt consumes the parameterization and leaves the source intact.
    pub fn reparameterize(
        &self,
        parameterization: AffineParameterization,
        budget: &mut ExpressionBudget,
    ) -> Result<AffineProgram, ExpressionError> {
        budget.charge(0)?;
        let source = self.definition();
        budget.charge(source.variables.len())?;
        if !source.variables.contains(&parameterization.variable) {
            return Err(ExpressionError::UnboundVariable(parameterization.variable));
        }
        let nodes = source
            .nodes
            .len()
            .checked_add(4)
            .and_then(|n| n.checked_add(source.outputs.len()))
            .ok_or(ExpressionError::SizeExhausted)?;
        budget.check_entries(&[
            source.variables.len(),
            nodes,
            source.outputs.len(),
            source.nodes.len(),
        ])?;
        budget.charge(
            source
                .variables
                .len()
                .checked_add(2)
                .ok_or(ExpressionError::SizeExhausted)?,
        )?;
        let mut definition = ExpressionDefinition {
            variables: copy_row(&source.variables)?,
            // Two constants, then at most two initial source records before
            // the first growth. Avoid reserving a full row of repeated substitutions.
            nodes: reserved_row(2 + source.nodes.len().min(2).min(budget.remaining_work()))?,
            outputs: reserved_row(source.outputs.len().min(budget.remaining_work() / 2))?,
        };
        definition
            .nodes
            .push(ExpressionNode::Constant(parameterization.offset.clone()));
        definition
            .nodes
            .push(ExpressionNode::Constant(parameterization.scale.clone()));
        let mut mapping = reserved_row(source.nodes.len().min(budget.remaining_work() / 2))?;
        let mut parameter = None;
        for node in &source.nodes {
            budget.charge(2)?;
            if let ExpressionNode::Variable(reference) = node
                && reference.id == parameterization.variable
            {
                let index = match parameter {
                    Some(index) => index,
                    None => {
                        budget.charge(3)?;
                        let variable = definition.nodes.len();
                        definition.nodes.try_reserve(3)?;
                        definition.nodes.push(node.copied(None)?);
                        definition.nodes.push(ExpressionNode::Binary {
                            operation: BinaryOperation::Mul,
                            left: 1,
                            right: variable,
                        });
                        definition.nodes.push(ExpressionNode::Binary {
                            operation: BinaryOperation::Add,
                            left: 0,
                            right: variable + 1,
                        });
                        let index = variable + 2;
                        parameter = Some(index);
                        index
                    }
                };
                mapping.push(index);
                continue;
            }
            definition.nodes.try_reserve(1)?;
            let transformed = node.copied(Some(&mapping))?;
            mapping.push(definition.nodes.len());
            definition.nodes.push(transformed);
        }
        for &root in &source.outputs {
            budget.charge(2)?;
            definition.nodes.try_reserve(1)?;
            definition.outputs.push(definition.nodes.len());
            definition.nodes.push(ExpressionNode::Binary {
                operation: BinaryOperation::Mul,
                left: 1,
                right: mapping[root],
            });
        }
        let program = Self::from_definition(definition, budget)?;
        budget.charge(
            mapping
                .len()
                .checked_add(2)
                .ok_or(ExpressionError::SizeExhausted)?,
        )?;
        let result = AffineProgram {
            source: self.clone(),
            association: Arc::try_from_header_and_slice(parameterization, &mapping)
                .map_err(|_| ExpressionError::StorageUnavailable)?,
            program,
        };
        budget.charge(0)?;
        Ok(result)
    }
}
