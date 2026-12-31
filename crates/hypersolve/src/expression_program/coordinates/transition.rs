//! Source-bound composition of two already certified exact charts.
use super::*;

/// Incompatible chart associations or original arithmetic/resource failure.
#[derive(Clone, Debug)]
pub enum CoordinateTransitionError {
    /// Charts refer to different structural source definitions.
    SourceMismatch,
    /// Charts reinterpret different variables or a different variable order.
    VariableMismatch,
    /// Original coordinate arithmetic or graph diagnostic.
    Coordinate(
        /// Original graph or exact-scalar failure during composition.
        CoordinateError,
    ),
}
impl fmt::Display for CoordinateTransitionError {
    /// Include the transition operation and its typed diagnostic in the display message.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "coordinate transition: {self:?}")
    }
}
impl std::error::Error for CoordinateTransitionError {
    /// Expose the wrapped coordinate failure when composition reached graph or scalar work.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Coordinate(e) => Some(e),
            _ => None,
        }
    }
}
impl From<ExpressionError> for CoordinateTransitionError {
    /// Preserve the expression error inside the coordinate diagnostic.
    fn from(e: ExpressionError) -> Self {
        Self::Coordinate(e.into())
    }
}
impl From<Problem> for CoordinateTransitionError {
    /// Retain the original scalar problem from exact coefficient construction.
    fn from(e: Problem) -> Self {
        Self::Coordinate(CoordinateError::Scalar(e))
    }
}

/// Shared charts, exact coefficients and executable retained by a completed transition.
#[derive(Debug)]
struct TransitionData {
    /// Validated chart in which input coordinates are expressed.
    from: CoordinateProgram,
    /// Validated chart in which the output coordinates are expressed.
    to: CoordinateProgram,
    /// Exact target inverse multiplied by the source chart matrix, in row order.
    matrix: Vec<Vec<Real>>,
    /// Offset obtained by applying the target inverse to the difference of chart origins.
    origin: Vec<Real>,
    /// Executable graph for the affine rows in chart variable order.
    program: ExpressionProgram,
}

/// Exact affine relation between two charts of the same structural source.
///
/// For x=c0+A0*y=c1+A1*z, this retains z=B1*A0*y+B1*(c0-c1).
/// The target chart already proves B1*A1=I under STRICT. Composing exact
/// coefficients before enclosure avoids an intermediate Cartesian projection.
/// Evaluation gives an outer enclosure of this retained exact affine image;
/// it does not assert that the image is Cartesian or that projections are equal.
///
/// Replay source and both coordinate changes, then regenerate this relation.
/// It cannot be deserialized as a certificate. Scalar arithmetic/refinement and
/// payload lifecycle, predicate internals, total heap bytes and cancellation
/// inside scalar work retain the coordinate program's accounting exclusions.
#[derive(Clone, Debug)]
pub struct CoordinateTransition(
    /// Shared chart associations and the generated affine program.
    Arc<TransitionData>,
);
impl CoordinateTransition {
    /// Original chart, including its source and strict inverse proof.
    pub fn from(&self) -> &CoordinateProgram {
        &self.0.from
    }
    /// Destination chart with the same structural source and ordered variables.
    pub fn to(&self) -> &CoordinateProgram {
        &self.0.to
    }
    /// Exact row-major B1*A0, computed before native enclosure.
    pub fn matrix(&self) -> &[Vec<Real>] {
        &self.0.matrix
    }
    /// Exact B1*(c0-c1).
    pub fn origin(&self) -> &[Real] {
        &self.0.origin
    }
    /// Executable affine relation with inputs in `from().change().variables` order.
    /// Other source bindings, such as time, are not inputs to this state map.
    /// This map alone makes no source-domain or ODE existence claim.
    pub fn program(&self) -> &ExpressionProgram {
        &self.0.program
    }
}
impl CoordinateProgram {
    /// Compose exact chart coefficients, preserving both validated associations.
    ///
    /// Structural source equality permits independently reconstructed definitions;
    /// allocation identity is not required. Equality of arbitrary mathematical
    /// functions is not inferred. No chart is selected or declared optimal here.
    /// Storage refusal for matrix rows, graph tables or the shared transition
    /// retains [`ExpressionError::StorageUnavailable`] inside the coordinate error.
    pub fn transition_to(
        &self,
        target: &Self,
        budget: &mut ExpressionBudget,
    ) -> Result<CoordinateTransition, CoordinateTransitionError> {
        budget.charge(0)?;
        let source = self.source().definition();
        let other = target.source().definition();
        // Fixed-arity node scans are charged; exact scalar payload comparison
        // retains the original ExpressionBudget exclusions.
        for definition in [source, other] {
            budget.charge(definition.variables.len())?;
            budget.charge(definition.nodes.len())?;
            budget.charge(definition.outputs.len())?;
        }
        if source != other {
            return Err(CoordinateTransitionError::SourceMismatch);
        }
        let n = self.change().variables.len();
        budget.charge(n)?;
        budget.charge(target.change().variables.len())?;
        if self.change().variables != target.change().variables {
            return Err(CoordinateTransitionError::VariableMismatch);
        }
        let square = n.checked_mul(n).ok_or(ExpressionError::SizeExhausted)?;
        budget.check_entries(&[square, n, n, n, n])?;
        let a = self.change();
        let b = target.change();
        let mut delta = graph_row(n)?;
        for (old, new) in a.origin.iter().zip(&b.origin) {
            budget.charge(1)?;
            delta.push(old - new);
        }
        let mut matrix = graph_row(n)?;
        let mut origin = graph_row(n)?;
        let mut axis = graph_row(n)?;
        for row in &b.from_source {
            budget.charge(n)?;
            origin.push(Real::sum_products(row, &delta)?);
            budget.charge(1)?;
            let mut values = graph_row(n)?;
            for column in 0..n {
                budget.charge(n)?;
                read_column(&mut axis, &a.to_source, column);
                budget.charge(n)?;
                values.push(Real::sum_products(row, &axis)?);
            }
            matrix.push(values);
        }
        drop(axis);
        drop(delta);
        budget.charge(n)?;
        let mut builder = Builder {
            definition: ExpressionDefinition {
                variables: copy_row(&a.variables).map_err(ExpressionError::from)?,
                nodes: Vec::new(),
                outputs: graph_row(n)?,
            },
            outputs: n,
            budget,
        };
        let mut inputs = graph_row(n)?;
        for &variable in &a.variables {
            inputs.push(builder.push(ExpressionNode::Variable(SymbolRef::new(variable, None)))?);
        }
        for (row, offset) in matrix.iter().zip(&origin) {
            let root = affine_row(&mut builder, row, &inputs, offset)?;
            builder.budget.charge(1)?;
            builder.definition.outputs.push(root);
        }
        let program = ExpressionProgram::from_definition(builder.definition, builder.budget)?;
        budget.charge(1)?;
        let transition = CoordinateTransition(shared(TransitionData {
            from: self.clone(),
            to: target.clone(),
            matrix,
            origin,
            program,
        })?);
        budget.charge(0)?;
        Ok(transition)
    }
}
