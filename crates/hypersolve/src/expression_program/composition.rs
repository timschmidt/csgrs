//! Strict partial-function composition with retained inner output guards.
use super::{
    Arc, ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionProgram, HeaderSlice,
    copy_row, graph_row,
};
use std::fmt;

/// Invalid composition bindings or an original graph/resource diagnostic.
#[derive(Clone, Debug)]
pub enum CompositionError {
    /// There must be one selected inner output per outer binding slot.
    BindingCount {
        /// Number of input slots declared by the outer program.
        expected: usize,
        /// Number of inner output selections supplied by the caller.
        actual: usize,
    },
    /// A binding selects an output outside the inner program's output table.
    InvalidInput {
        /// First outer binding slot whose selection is out of range.
        binding: usize,
        /// Requested index in the inner output table.
        output: usize,
    },
    /// Original validation, resource or cooperative cancellation failure.
    Expression(
        /// Cause returned by graph validation or the caller's structural budget.
        ExpressionError,
    ),
}
impl fmt::Display for CompositionError {
    /// Include the composition operation and the structured diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "program composition: {self:?}")
    }
}
impl std::error::Error for CompositionError {
    /// Expose the graph failure when validation, work limits or cancellation stopped construction.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expression(error) => Some(error),
            _ => None,
        }
    }
}
impl From<ExpressionError> for CompositionError {
    /// Carry the exact graph error through the composition boundary.
    fn from(error: ExpressionError) -> Self {
        Self::Expression(error)
    }
}

/// Immutable association of two sources and their selected input bindings.
///
/// For outer `f`, inner `g` and selection `s`, the executable outputs are
/// `(g(x), f(g(x)[s]))`. The inner prefix is mandatory: strict partial-function
/// composition preserves the domain of every inner output, even if the outer
/// program ignores it or has no outputs. Original unreachable nodes remain
/// validated data and are not forced into evaluation.
///
/// Use [`Self::composed_output`] to locate a composed value after evaluating or
/// certifying the complete program. Selecting only its final roots into a new
/// definition discards this domain contract. Existing Jacobian and Taylor
/// consumers retain the prefix; Taylor output projection can select the final
/// values while retaining the complete source proof. Their existing regularity
/// restrictions apply to all retained outputs, including the inner prefix.
///
/// Replay both original definitions and [`Self::bindings`] through
/// [`ExpressionProgram::compose`]. Generated nodes, structural equality or
/// serialized validity flags alone do not prove the composition association.
#[derive(Clone, Debug)]
pub struct CompositionProgram {
    /// Original function whose binding slots receive selected inner outputs.
    outer: ExpressionProgram,
    /// Original argument program whose complete output domain constrains the composition.
    inner: ExpressionProgram,
    /// The header maps every outer node, including substitutions and
    /// unused nodes. The tail stores selections in outer binding order.
    association: Arc<HeaderSlice<Vec<usize>, [usize]>>,
    /// Validated executable with the original inner nodes and guard outputs first.
    program: ExpressionProgram,
}
impl CompositionProgram {
    /// Original outer source; its identifiers are scoped independently of the inner source.
    pub fn outer(&self) -> &ExpressionProgram {
        &self.outer
    }
    /// Original inner source, including its complete ordered output contract.
    pub fn inner(&self) -> &ExpressionProgram {
        &self.inner
    }
    /// Inner output indices in outer binding-slot order; repetition is permitted.
    pub fn bindings(&self) -> &[usize] {
        &self.association.slice
    }
    /// Guard-preserving executable: every inner output, then every composed output.
    /// Its argument order is exactly the inner source's binding order.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }
    /// Position of one outer result in the complete executable's output vector.
    /// An index outside the original outer output table returns `None`.
    pub fn composed_output(&self, output: usize) -> Option<usize> {
        (output < self.outer.definition().outputs.len())
            .then(|| self.inner.definition().outputs.len() + output)
    }
    /// Generated node implementing one outer node, including selected variables.
    /// Inner nodes retain their original indices. This map also locates an outer
    /// operation's scalar/domain diagnostic in the generated program.
    /// An index outside the original outer node table returns `None`.
    pub fn outer_node(&self, node: usize) -> Option<usize> {
        self.association.header.get(node).copied()
    }
}

impl ExpressionProgram {
    /// Compose this outer program with selected outputs of an inner program.
    ///
    /// `bindings[i]` selects the inner output substituted for outer binding slot
    /// `i`; identifiers in the two programs need not match and never capture one
    /// another. All variable occurrences selecting the same inner output share
    /// its existing node. This builds a linear-size flat DAG without reconstructing
    /// expression trees, changing arithmetic or simplifying away source guards.
    /// The returned program retains all inner outputs before the outer results.
    ///
    /// One caller-owned budget covers source visits/copies, binding and node maps,
    /// validation and publication. Entry checks include the new definition and
    /// composition mappings at construction stages, not total retained input
    /// storage, scalar payloads or heap bytes. Scalar cloning/destruction retain
    /// `ExpressionBudget`'s exclusions. Cancellation is checked between charges
    /// and before publication. Refused graph rows, labels or association
    /// storage propagate [`ExpressionError::StorageUnavailable`] through
    /// [`CompositionError::Expression`]. Neither source is mutated.
    #[inline]
    pub fn compose(
        &self,
        inner: &ExpressionProgram,
        bindings: &[usize],
        budget: &mut ExpressionBudget,
    ) -> Result<CompositionProgram, CompositionError> {
        budget.charge(0)?;
        let outer = self.definition();
        let input = inner.definition();
        if bindings.len() != outer.variables.len() {
            return Err(CompositionError::BindingCount {
                expected: outer.variables.len(),
                actual: bindings.len(),
            });
        }
        for (binding, &output) in bindings.iter().enumerate() {
            budget.charge(1)?;
            if output >= input.outputs.len() {
                return Err(CompositionError::InvalidInput { binding, output });
            }
        }
        budget.charge(outer.nodes.len())?;
        let nonvariables = self.slots().iter().filter(|slot| slot.is_none()).count();
        let nodes = input
            .nodes
            .len()
            .checked_add(nonvariables)
            .ok_or(ExpressionError::SizeExhausted)?;
        let outputs = input
            .outputs
            .len()
            .checked_add(outer.outputs.len())
            .ok_or(ExpressionError::SizeExhausted)?;
        budget.check_entries(&[
            input.variables.len(),
            nodes,
            outputs,
            bindings.len(),
            outer.nodes.len(),
        ])?;
        budget.charge(input.variables.len())?;
        budget.charge(input.outputs.len())?;
        let mut definition = ExpressionDefinition {
            variables: copy_row(&input.variables).map_err(ExpressionError::from)?,
            nodes: graph_row(nodes.min(budget.remaining_work()))?,
            outputs: graph_row(
                outputs.min(input.outputs.len().saturating_add(budget.remaining_work())),
            )?,
        };
        definition.outputs.extend_from_slice(&input.outputs);
        for node in &input.nodes {
            budget.charge(1)?;
            definition.nodes.push(node.copied(None)?);
        }
        let mut mapping = graph_row(outer.nodes.len().min(budget.remaining_work() / 2))?;
        for (index, node) in outer.nodes.iter().enumerate() {
            budget.charge(2)?;
            if let Some(slot) = self.slots()[index] {
                mapping.push(input.outputs[bindings[slot]]);
                continue;
            }
            budget.charge(1)?;
            let mapped = node.copied(Some(&mapping))?;
            mapping.push(definition.nodes.len());
            definition.nodes.push(mapped);
        }
        for &output in &outer.outputs {
            budget.charge(1)?;
            definition.outputs.push(mapping[output]);
        }
        let program = Self::from_definition(definition, budget)?;
        budget.charge(mapping.len())?;
        budget.charge(bindings.len())?;
        budget.charge(3)?;
        let result = CompositionProgram {
            outer: self.clone(),
            inner: inner.clone(),
            association: Arc::try_from_header_and_slice(mapping, bindings)
                .map_err(|_| ExpressionError::StorageUnavailable)?,
            program,
        };
        budget.charge(0)?;
        Ok(result)
    }
}
