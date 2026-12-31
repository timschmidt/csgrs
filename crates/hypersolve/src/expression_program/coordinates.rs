//! Certified finite affine coordinate changes of vector-valued programs.
use super::{jacobian::Builder, *};
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign, classify_real_sign};

/// Overwrite a reserved row with one column of a shape-checked matrix.
/// Reuse its storage across successive dot products.
fn read_column(axis: &mut Vec<Real>, matrix: &[Vec<Real>], column: usize) {
    axis.clear();
    axis.extend(matrix.iter().map(|row| row[column].clone()));
}

/// Replay data for `x = origin + to_source*y` and `y' = from_source*f(x)`.
/// All matrices are square in `variables` order. Other bindings are unchanged.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CoordinateChange {
    /// Distinct source inputs reinterpreted as the new coordinates.
    pub variables: Vec<SymbolId>,
    /// Exact matrix A taking new coordinates to original coordinates.
    pub to_source: Vec<Vec<Real>>,
    /// Proposed exact inverse B. Admission proves B*A=I under STRICT.
    pub from_source: Vec<Vec<Real>>,
    /// Exact original-coordinate translation c.
    pub origin: Vec<Real>,
}
/// Shape, inverse-proof or original source/resource failure.
#[derive(Clone, Debug)]
pub enum CoordinateError {
    /// A vector, matrix or row has an incorrect dimension.
    Shape {
        /// Name of the vector or matrix whose shape was checked.
        field: &'static str,
        /// Zero-based matrix row for a width check, or None for a whole collection.
        row: Option<usize>,
        /// Number of selected state coordinates required by this chart.
        expected: usize,
        /// Observed length of the offending collection.
        actual: usize,
    },
    /// A product entry differs exactly from the identity entry.
    NotInverse {
        /// Zero-based row of the proposed inverse.
        row: usize,
        /// Zero-based column of the forward matrix.
        column: usize,
        /// STRICT sign receipt for the corresponding entry of B*A minus the identity.
        outcome: PredicateOutcome<Sign>,
    },
    /// An identity entry could not be proved exactly; not evidence of singularity.
    InverseUndecided {
        /// Zero-based row of the proposed inverse.
        row: usize,
        /// Zero-based column of the forward matrix.
        column: usize,
        /// STRICT sign receipt for the corresponding entry of B*A minus the identity.
        outcome: PredicateOutcome<Sign>,
    },
    /// Original binding, source or graph-budget diagnostic.
    Expression(
        /// Graph or binding failure from the expression owner.
        ExpressionError,
    ),
    /// Original exact product-sum diagnostic.
    Scalar(
        /// Product-sum failure from exact scalar arithmetic.
        Problem,
    ),
}
impl fmt::Display for CoordinateError {
    /// Include the coordinate operation and its structured diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "coordinate change: {self:?}")
    }
}
impl std::error::Error for CoordinateError {
    /// Expose the original scalar or expression failure for error traversal.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expression(e) => Some(e),
            Self::Scalar(e) => Some(e),
            _ => None,
        }
    }
}
impl From<ExpressionError> for CoordinateError {
    /// Retain a graph or binding diagnostic while building a chart.
    fn from(e: ExpressionError) -> Self {
        Self::Expression(e)
    }
}
/// Retain replay data and strict proofs beside the substitution map.
#[derive(Debug)]
struct ChartData {
    /// Replay inputs in the caller's selected order.
    change: CoordinateChange,
    /// Certified zero residuals for B*A minus identity in row-major order.
    inverse_evidence: Vec<PredicateOutcome<Sign>>,
}

/// Source-bound exact chart and derivative program. No executable proof is deserialized.
///
/// In finite dimension B*A=I proves invertibility. The retained STRICT predicate
/// outcomes certify each entry; replay regenerates them from the exact input data.
/// This is an algebraic change of coordinates, not an ODE existence certificate.
#[derive(Clone, Debug)]
pub struct CoordinateProgram {
    /// Original DAG supplying bindings and vector outputs.
    source: ExpressionProgram,
    /// Shared chart and proofs followed by the transformed index
    /// of each source node before output mixing.
    data: Arc<HeaderSlice<ChartData, [usize]>>,
    /// DAG evaluating the transformed derivative in the original binding order.
    program: ExpressionProgram,
}
impl CoordinateProgram {
    /// Original complete source and binding metadata.
    pub fn source(&self) -> &ExpressionProgram {
        &self.source
    }
    /// Exact retained chart and inverse proposal, validated at construction.
    pub fn change(&self) -> &CoordinateChange {
        &self.data.header.change
    }
    /// Transformed derivative program in original binding/output order.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }
    /// Generated node implementing the original node before output mixing.
    pub fn transformed_node(&self, source_node: usize) -> Option<usize> {
        self.data.slice.get(source_node).copied()
    }
    /// Row-major proofs that B*A minus identity is exactly zero.
    pub fn inverse_evidence(&self) -> &[PredicateOutcome<Sign>] {
        &self.data.header.inverse_evidence
    }
}
/// Report the observed length and location of a dimension mismatch.
fn shape(
    field: &'static str,
    row: Option<usize>,
    actual: usize,
    expected: usize,
) -> Result<(), CoordinateError> {
    if actual == expected {
        Ok(())
    } else {
        Err(CoordinateError::Shape {
            field,
            row,
            actual,
            expected,
        })
    }
}
impl ExpressionProgram {
    /// Certify an exact affine chart and retain `B*f(c+A*y)` as a shared DAG.
    ///
    /// Preserves source operations and guards, including zero-weighted outputs;
    /// all selected-variable occurrences share one generated affine expression.
    /// No expression tree is reconstructed. The original bodies and all inverse
    /// residuals are consumed in deterministic row/column order.
    ///
    /// Graph work/entries cover shape scans, structural product-sum preparation,
    /// generated nodes, mapping, validation and publication. Exact scalar payload,
    /// arithmetic/refinement and predicate internals, heap bytes, serialization and
    /// cancellation inside one scalar/predicate stage remain outside those bounds.
    /// An undecided inverse is typed, never silently treated as invertible.
    /// A refused row, graph table, label or chart owner returns
    /// [`ExpressionError::StorageUnavailable`] via [`CoordinateError::Expression`].
    /// No partial inverse evidence is published.
    pub fn change_coordinates(
        &self,
        change: CoordinateChange,
        budget: &mut ExpressionBudget,
    ) -> Result<CoordinateProgram, CoordinateError> {
        budget.charge(0)?;
        let source = self.definition();
        let n = change.variables.len();
        shape("outputs", None, source.outputs.len(), n)?;
        shape("origin", None, change.origin.len(), n)?;
        let square = n.checked_mul(n).ok_or(ExpressionError::SizeExhausted)?;
        let row_nodes = n
            .checked_mul(3)
            .and_then(|x| x.checked_add(1))
            .ok_or(ExpressionError::SizeExhausted)?;
        let nodes = n
            .checked_mul(row_nodes)
            .and_then(|x| x.checked_mul(2))
            .and_then(|x| x.checked_add(n))
            .and_then(|x| x.checked_add(source.nodes.len()))
            .ok_or(ExpressionError::SizeExhausted)?;
        budget.check_entries(&[
            nodes,
            source.variables.len(),
            source.nodes.len(),
            square,
            square,
            square,
            n,
            n,
            n,
            n,
            n,
            n,
            n,
            n,
            n,
        ])?;
        for (field, matrix) in [
            ("to_source", &change.to_source),
            ("from_source", &change.from_source),
        ] {
            shape(field, None, matrix.len(), n)?;
            for (row, values) in matrix.iter().enumerate() {
                budget.charge(1)?;
                shape(field, Some(row), values.len(), n)?;
            }
        }
        let slots = bindings(&change.variables, Some(&source.variables), budget)?;
        let mut inverse_evidence = graph_row(square.min(budget.remaining_work()))?;
        let mut axis = graph_row(n)?;
        for (row, values) in change.from_source.iter().enumerate() {
            budget.charge(1)?;
            for column in 0..n {
                budget.charge(n)?;
                read_column(&mut axis, &change.to_source, column);
                budget.charge(n)?;
                let residual = Real::sum_products(values, &axis)
                    .map_err(CoordinateError::Scalar)?
                    - Real::from(u8::from(row == column));
                budget.charge(1)?;
                let outcome = classify_real_sign(&residual, PredicatePolicy::STRICT);
                match outcome {
                    PredicateOutcome::Decided {
                        value: Sign::Zero,
                        certainty: Certainty::Exact | Certainty::Filtered,
                        ..
                    } => inverse_evidence.push(outcome),
                    PredicateOutcome::Decided {
                        value: Sign::Negative | Sign::Positive,
                        certainty: Certainty::Exact | Certainty::Filtered,
                        ..
                    } => {
                        return Err(CoordinateError::NotInverse {
                            row,
                            column,
                            outcome,
                        });
                    }
                    _ => {
                        return Err(CoordinateError::InverseUndecided {
                            row,
                            column,
                            outcome,
                        });
                    }
                }
            }
        }
        drop(axis);
        budget.charge(source.variables.len())?;
        let mut builder = Builder {
            definition: ExpressionDefinition {
                variables: copy_row(&source.variables).map_err(ExpressionError::from)?,
                nodes: Vec::new(),
                outputs: graph_row(n)?,
            },
            outputs: n,
            budget,
        };
        let mut coordinates = graph_row(n)?;
        for &variable in &change.variables {
            coordinates
                .push(builder.push(ExpressionNode::Variable(SymbolRef::new(variable, None)))?);
        }
        let mut replacements = graph_row(n)?;
        for row in 0..n {
            builder.budget.charge(1)?;
            let root = affine_row(
                &mut builder,
                &change.to_source[row],
                &coordinates,
                &change.origin[row],
            )?;
            replacements.push(root);
        }
        drop(coordinates);
        let mut mapping = graph_row(source.nodes.len().min(builder.budget.remaining_work()))?;
        for node in &source.nodes {
            builder.budget.charge(1)?;
            if let ExpressionNode::Variable(reference) = node
                && let Some(slot) = binding_slot(&slots, &change.variables, reference.id)
            {
                mapping.push(replacements[slot]);
                continue;
            }
            let node = node.copied(Some(&mapping))?;
            mapping.push(builder.push(node)?);
        }
        drop(slots);
        builder.budget.charge(n)?;
        let mut roots = replacements;
        roots.clear();
        roots.extend(source.outputs.iter().map(|&root| mapping[root]));
        for row in &change.from_source {
            builder.budget.charge(1)?;
            let root = affine_row(&mut builder, row, &roots, &Real::zero())?;
            builder.definition.outputs.push(root);
        }
        drop(roots);
        let program = Self::from_definition(builder.definition, builder.budget)?;
        budget.charge(source.nodes.len())?;
        budget.charge(square)?;
        budget.charge(3)?;
        let result = CoordinateProgram {
            source: self.clone(),
            data: Arc::try_from_header_and_slice(
                ChartData {
                    change,
                    inverse_evidence,
                },
                &mapping,
            )
            .map_err(|_| ExpressionError::StorageUnavailable)?,
            program,
        };
        budget.charge(0)?;
        Ok(result)
    }
}
/// Append the offset and each weighted input in order, returning the final sum node.
/// Keeping zero-weight terms preserves the domain guards of their operands.
/// A builder failure aborts construction of the surrounding program.
fn affine_row(
    builder: &mut Builder<'_>,
    weights: &[Real],
    inputs: &[usize],
    offset: &Real,
) -> Result<usize, ExpressionError> {
    let mut root = builder.push(ExpressionNode::Constant(offset.clone()))?;
    for (weight, &input) in weights.iter().zip(inputs) {
        builder.budget.charge(1)?;
        let coefficient = builder.push(ExpressionNode::Constant(weight.clone()))?;
        let product = builder.push(ExpressionNode::Binary {
            operation: BinaryOperation::Mul,
            left: coefficient,
            right: input,
        })?;
        root = builder.push(ExpressionNode::Binary {
            operation: BinaryOperation::Add,
            left: root,
            right: product,
        })?;
    }
    Ok(root)
}

#[cfg(feature = "coordinate-transition")]
mod transition;
#[cfg(feature = "coordinate-transition")]
/// The target inverse acts on both the incoming basis and the difference of origins.
///
pub use transition::CoordinateTransition;
#[cfg(feature = "coordinate-transition")]
/// Transitions require matching variable order as well as matching definitions.
///
pub use transition::CoordinateTransitionError;

#[cfg(feature = "qr-coordinates")]
mod qr;
#[cfg(feature = "qr-coordinates")]
/// A failed reconstruction test retains its decision separately from shape errors.
///
pub use qr::QrCoordinateError;
#[cfg(feature = "qr-coordinates")]
/// The changes of basis use the computed orthogonal frame and its transpose.
///
pub use qr::QrCoordinateProgram;
#[cfg(feature = "qr-coordinates")]
/// Basis columns keep their input order during orthogonalization.
///
pub use qr::QrCoordinateRequest;
