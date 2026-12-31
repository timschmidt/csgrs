//! Owned, flat symbolic definitions with explicit ordered bindings.
//!
//! This experimental prerequisite for enclosed vector fields preserves every
//! [`Expr`] operation and its domain guards. The `interval-program` feature adds
//! certified dyadic images with complete-domain checks. Source-bound Jacobian
//! construction has graph limits; trajectory certification remains separate.
//! Compilation, validation, differentiation, composition, affine and
//! coordinate changes, primitive proposals and point and dyadic traversal
//! report [`ExpressionError::StorageUnavailable`] for refused graph tables,
//! symbol labels and shared owners. Scalar and predicate internals,
//! including primitive projection, have separate limits. Scalar
//! payloads and caller-owned expression trees have separate allocation behavior.
//!
//! Definitions are data, not evidence. After deserialization, call
//! [`ExpressionProgram::from_definition`] to validate references and bindings.
//! Scalar deserialization uses Hyperreal's validation; it is outside the graph
//! budget, as are scalar cloning, arithmetic, equality and destruction.

use crate::{integer_interpolation::reserved_row, root_isolation::copy_row};
use std::{
    collections::{HashMap, TryReserveError},
    fmt,
};
use triomphe::{Arc, HeaderSlice};

use hyperreal::{Problem, Real};

use crate::{Expr, SymbolId, SymbolRef, work_budget::CancellationToken};

#[cfg(feature = "interval-program")]
mod dyadic;
#[cfg(feature = "interval-lattice")]
/// Stores partial derivative bounds by row with the regularity evidence used to obtain them.
///
pub use dyadic::JacobianMatrix;
#[cfg(feature = "interval-program")]
/// Retains continuity and selected derivative bounds on a specified argument box.
///
pub use dyadic::RegularJacobianEnclosure;
mod affine;
/// Changes one input affinely and scales every derivative output by the same factor.
///
pub use affine::AffineParameterization;
/// Links a transformed graph to its original definition and parameter substitution.
///
pub use affine::AffineProgram;
mod jacobian;
/// Keeps the source outputs ahead of the generated partials to preserve domain checks.
///
pub use jacobian::JacobianProgram;
mod bivariate;

/// An operation on two expressions, preserving left-to-right evaluation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BinaryOperation {
    /// Addition.
    Add,
    /// Subtraction.
    Sub,
    /// Multiplication.
    Mul,
    /// Division, including its nonzero-denominator obligation.
    Div,
}

/// An operation on one expression, including the original domain obligation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum UnaryOperation {
    /// Negation.
    Neg,
    /// Integer power. Nonpositive exponents require a nonzero base.
    PowI(
        /// Signed exponent of the source operation, including the full i64 range.
        i64,
    ),
    /// Nonnegative square root on nonnegative real operands.
    Sqrt,
    /// Sine of a real angle in radians.
    Sin,
    /// Cosine of a real angle in radians.
    Cos,
    /// Natural logarithm of a positive operand.
    Ln,
    /// Base-ten logarithm of a positive operand.
    Log10,
    /// Principal inverse sine on the closed unit interval `[-1, 1]`.
    Asin,
    /// Principal inverse cosine on `[-1, 1]`, with values from zero to π.
    Acos,
    /// Nonnegative inverse hyperbolic cosine on `[1, ∞)`.
    Acosh,
    /// Real inverse hyperbolic tangent on `(-1, 1)`.
    Atanh,
}

/// A flat expression node. Child indices must be strictly less than its index.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ExpressionNode {
    /// An authoritative exact scalar definition.
    Constant(
        /// Exact scalar retained in the executable definition.
        Real,
    ),
    /// A variable whose identifier occurs in the ordered binding table.
    Variable(
        /// Source symbol, resolved by identifier against the program’s ordered bindings.
        SymbolRef,
    ),
    /// A unary operation on an earlier node.
    Unary {
        /// Operation to evaluate.
        operation: UnaryOperation,
        /// Earlier operand index.
        input: usize,
    },
    /// A binary operation on earlier nodes.
    Binary {
        /// Operation to evaluate.
        operation: BinaryOperation,
        /// Earlier left operand index.
        left: usize,
        /// Earlier right operand index.
        right: usize,
    },
}

/// Unvalidated replay data, including the full source and binding order.
///
/// Equality is structural, using Hyperreal's structural scalar equality. It
/// includes node order, sharing, names and output order; it neither proves
/// equality of functions nor assigns an allocation-based identity. The serde
/// form is experimental and not yet a versioned interchange format.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExpressionDefinition {
    /// Distinct variable identifiers, in evaluation argument order.
    pub variables: Vec<SymbolId>,
    /// Flat source graph, in dependency order. Unused nodes are permitted.
    pub nodes: Vec<ExpressionNode>,
    /// Output node indices, in result order. Repeated outputs are permitted.
    pub outputs: Vec<usize>,
}

/// Structural limits shared across compilation, validation and evaluation.
///
/// One work unit admits one visited input, emitted node, validated record,
/// traversal task, or initialized cache entry. `max_entries` bounds the sum of
/// definition variables, nodes and outputs; temporary graph storage is linear
/// in that sum. Neither limit bounds heap bytes, scalar arithmetic, coefficient
/// growth, scalar cloning/destruction, serialization, or elapsed time. A
/// binding lookup charges one record regardless of hash table probes.
///
/// Cancellation is checked before each charge and before publication.
/// It cannot interrupt scalar operations. Failed charges spend no work; work
/// already done is not refunded. There is no global cache to poison on retry.
#[derive(Clone, Debug)]
pub struct ExpressionBudget {
    /// Largest admitted sum of structural entries in a checked stage.
    max_entries: usize,
    /// Structural work still available to this call and its consumers.
    remaining_work: usize,
    /// Optional shared cooperative cancellation request.
    pub cancellation: Option<CancellationToken>,
}

impl ExpressionBudget {
    /// Configure graph entry and work limits; cancellation is initially absent.
    pub const fn new(max_entries: usize, work: usize) -> Self {
        Self {
            max_entries,
            remaining_work: work,
            cancellation: None,
        }
    }

    /// Work units not yet consumed.
    pub const fn remaining_work(&self) -> usize {
        self.remaining_work
    }

    /// Admit structural work, including a consumer adapter's own graph work.
    /// Checks cancellation before spending; a failed charge spends no units.
    /// This does not account for scalar arithmetic or heap bytes.
    pub fn charge(&mut self, amount: usize) -> Result<(), ExpressionError> {
        if self
            .cancellation
            .as_ref()
            .is_some_and(CancellationToken::is_cancelled)
        {
            return Err(ExpressionError::Cancelled);
        }
        if amount > self.remaining_work {
            return Err(ExpressionError::WorkExhausted);
        }
        self.remaining_work -= amount;
        Ok(())
    }

    /// Check a consumer's aggregate structural entry count without allocating.
    /// Counts use the same configured limit and checked sum as program builds.
    /// This is a stage size check, not a retained-memory reservation.
    pub fn check_entries(&self, counts: &[usize]) -> Result<(), ExpressionError> {
        self.entries(counts)
    }

    /// Reject an overflowing sum or one above the inclusive per-stage limit.
    fn entries(&self, counts: &[usize]) -> Result<(), ExpressionError> {
        let total = counts
            .iter()
            .try_fold(0_usize, |sum, count| sum.checked_add(*count));
        if total.is_none_or(|total| total > self.max_entries) {
            return Err(ExpressionError::SizeExhausted);
        }
        Ok(())
    }
}

/// Validation, graph resource, or scalar evaluation failure.
#[derive(Clone, Debug)]
pub enum ExpressionError {
    /// Two binding slots name the same variable.
    DuplicateVariable(
        /// Identifier encountered a second time in the ordered variable list.
        SymbolId,
    ),
    /// A source variable has no binding slot.
    UnboundVariable(
        /// Requested identifier absent from the program’s binding table.
        SymbolId,
    ),
    /// An operand is not an earlier node (including cycles and forward edges).
    InvalidReference {
        /// Index of the node being validated.
        node: usize,
        /// Operand index that does not precede that node.
        input: usize,
    },
    /// An output index is outside the node table.
    InvalidOutput {
        /// Position in the ordered output list.
        output: usize,
        /// Referenced index outside the node table.
        node: usize,
    },
    /// Evaluation arguments do not match the explicit binding table.
    BindingCount {
        /// Number of binding slots required by the program.
        expected: usize,
        /// Number of arguments or bindings supplied.
        actual: usize,
    },
    /// Requested matrix rows differ from the source output count.
    #[cfg(feature = "interval-lattice")]
    JacobianRows {
        /// Requested matrix row count.
        expected: usize,
        /// Number of source outputs.
        actual: usize,
    },
    /// Requested matrix columns differ from the selected variable count.
    #[cfg(feature = "interval-lattice")]
    JacobianColumns {
        /// Requested matrix column count.
        expected: usize,
        /// Number of selected variables.
        actual: usize,
    },
    /// Native matrix construction failure, preserving the lattice diagnostic.
    #[cfg(feature = "interval-lattice")]
    Lattice(
        /// Original error from constructing the interval Jacobian matrix.
        hyperlattice::IntervalLatticeError,
    ),
    /// The configured definition-entry limit was exceeded.
    SizeExhausted,
    /// A graph table, shared definition, column list or symbol label could
    /// not be reserved. A larger work allowance need not resolve this.
    StorageUnavailable,
    /// The next graph work charge could not be admitted.
    WorkExhausted,
    /// Cooperative cancellation was observed.
    Cancelled,
    /// Scalar failure, retaining its source node and original diagnostic.
    Scalar {
        /// Index of the failing operation in the validated graph.
        node: usize,
        /// Underlying exact scalar diagnostic.
        source: Problem,
    },
    /// The operand enclosure does not certify the operation's whole domain.
    /// Dependency overestimation can cause this even for valid exact inputs.
    #[cfg(feature = "interval-program")]
    DomainNotCertified {
        /// Operation whose operands failed the whole-domain check.
        node: usize,
    },
    /// A state-dependent primitive enclosure touches a differentiability boundary.
    /// This is a failed sufficient proof, not a claim of nondifferentiability.
    #[cfg(feature = "interval-program")]
    RegularityNotCertified {
        /// Operation whose active operand failed the regularity check.
        node: usize,
    },
    /// Native failure while retaining an argument for a domain certificate.
    #[cfg(feature = "interval-program")]
    ArgumentEnclosure {
        /// Original binding slot.
        slot: usize,
        /// Native resource/domain cause.
        source: hyperinterval::IntervalError,
    },
    /// Interval failure, preserving the node and native resource/domain cause.
    #[cfg(feature = "interval-program")]
    Enclosure {
        /// Index of the node where interval evaluation failed.
        node: usize,
        /// Original interval diagnostic, including arithmetic resource limits.
        source: hyperinterval::IntervalError,
    },
}

impl From<TryReserveError> for ExpressionError {
    /// Keep allocation and layout refusal separate from configured graph limits.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl fmt::Display for ExpressionError {
    /// Format the diagnostic variant and its payload with the expression-program prefix.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "expression program: {self:?}")
    }
}

impl std::error::Error for ExpressionError {
    /// Expose the underlying scalar, interval or lattice failure when present.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            #[cfg(feature = "interval-lattice")]
            Self::Lattice(source) => Some(source),
            Self::Scalar { source, .. } => Some(source),
            #[cfg(feature = "interval-program")]
            Self::Enclosure { source, .. } => Some(source),
            #[cfg(feature = "interval-program")]
            Self::ArgumentEnclosure { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Immutable validated definition, cheaply shared without cloning its scalars.
///
/// The definition itself is the replayable source identity. No externally
/// mutable evaluation context or serialized validity flag is trusted.
#[derive(Clone, Debug)]
pub struct ExpressionProgram {
    /// One immutable owner keeps each node's argument slot beside its
    /// validated source. Nonvariable nodes have no slot.
    data: Arc<HeaderSlice<ExpressionDefinition, [Option<usize>]>>,
}

/// Schedule the parent after both children. Reserve the complete stack
/// extension before mutation, then push the right child first for LIFO.
#[inline]
fn schedule<T>(
    tasks: &mut Vec<(T, bool)>,
    parent: T,
    left: Option<T>,
    right: Option<T>,
) -> Result<(), ExpressionError> {
    tasks.try_reserve(1 + usize::from(left.is_some()) + usize::from(right.is_some()))?;
    tasks.push((parent, true));
    if let Some(right) = right {
        tasks.push((right, false));
    }
    if let Some(left) = left {
        tasks.push((left, false));
    }
    Ok(())
}

/// Validate identifiers in caller order. Derivative columns must also
/// belong to the source. Charge a full scan even on an early match.
/// Unary and binary templates need at most two slots. Scan these short
/// tables directly. Larger sets use a fallible index, never its iteration order.
fn bindings(
    variables: &[SymbolId],
    source: Option<&[SymbolId]>,
    budget: &mut ExpressionBudget,
) -> Result<Option<HashMap<SymbolId, usize>>, ExpressionError> {
    let mut slots = (variables.len() > 2).then(HashMap::new);
    for (slot, &id) in variables.iter().enumerate() {
        budget.charge(1)?;
        let duplicate = if let Some(index) = &mut slots {
            index.try_reserve(1)?;
            index.insert(id, slot).is_some()
        } else {
            variables[..slot].contains(&id)
        };
        if duplicate {
            return Err(ExpressionError::DuplicateVariable(id));
        }
        if let Some(source) = source {
            budget.charge(source.len())?;
            if !source.contains(&id) {
                return Err(ExpressionError::UnboundVariable(id));
            }
        }
    }
    Ok(slots)
}

/// Locate a validated binding. Only the short lists omitted by
/// [`bindings`] need a linear search.
fn binding_slot(
    index: &Option<HashMap<SymbolId, usize>>,
    variables: &[SymbolId],
    id: SymbolId,
) -> Option<usize> {
    match index {
        Some(slots) => slots.get(&id).copied(),
        None => variables.iter().position(|&variable| variable == id),
    }
}

/// Reserve a graph row with an expression diagnostic that adapters can wrap.
#[inline]
fn graph_row<T>(length: usize) -> Result<Vec<T>, ExpressionError> {
    Ok(reserved_row(length)?)
}

/// Publish a completed association only after securing its shared owner.
#[cfg(any(
    feature = "coordinate-transition",
    feature = "qr-coordinates",
    feature = "float-proposal-program",
    feature = "taylor-model"
))]
fn shared<T>(data: T) -> Result<Arc<T>, ExpressionError> {
    Arc::try_new(data).map_err(|_| ExpressionError::StorageUnavailable)
}

/// Copy an optional diagnostic name without losing it on allocation refusal.
#[inline]
fn copy_symbol(reference: &SymbolRef) -> Result<ExpressionNode, ExpressionError> {
    let name = if let Some(name) = &reference.name {
        let mut copy = String::new();
        copy.try_reserve_exact(name.len())?;
        copy.push_str(name);
        Some(copy)
    } else {
        None
    };
    Ok(ExpressionNode::Variable(SymbolRef::new(reference.id, name)))
}

impl ExpressionProgram {
    /// Validate all nodes, including unused ones, before publishing the program.
    /// Bindings, slots and the shared owner use fallible storage. A stop
    /// during construction drops the unpublished owner.
    /// The caller's definition is consumed even on failure.
    pub fn from_definition(
        definition: ExpressionDefinition,
        budget: &mut ExpressionBudget,
    ) -> Result<Self, ExpressionError> {
        budget.charge(0)?;
        budget.entries(&[
            definition.variables.len(),
            definition.nodes.len(),
            definition.outputs.len(),
        ])?;
        let variables = bindings(&definition.variables, None, budget)?;
        // Every slot requires at least one more charge. An insufficient
        // budget stops the loop before indexing beyond the allocated tail.
        let count = definition.nodes.len().min(budget.remaining_work());
        let mut data = Arc::try_from_header_and_iter(definition, std::iter::repeat_n(None, count))
            .map_err(|_| ExpressionError::StorageUnavailable)?;
        let owner = Arc::get_mut(&mut data).expect("unpublished definition has one owner");
        let definition = &owner.header;
        for (index, node) in definition.nodes.iter().enumerate() {
            budget.charge(1)?;
            if let ExpressionNode::Variable(reference) = node {
                let slot = binding_slot(&variables, &definition.variables, reference.id);
                owner.slice[index] =
                    Some(slot.ok_or(ExpressionError::UnboundVariable(reference.id))?);
            }
            for input in node.inputs().into_iter().flatten() {
                if input >= index {
                    return Err(ExpressionError::InvalidReference { node: index, input });
                }
            }
        }
        for (output, &node) in definition.outputs.iter().enumerate() {
            budget.charge(1)?;
            if node >= definition.nodes.len() {
                return Err(ExpressionError::InvalidOutput { output, node });
            }
        }
        drop(variables);
        budget.charge(0)?;
        Ok(Self { data })
    }

    /// Import borrowed trees without recursive traversal or simplification.
    ///
    /// Every tree occurrence is retained; this import does not infer common
    /// subexpressions. Constants and symbol names are cloned once. Their byte
    /// sizes and cloning costs are outside the structural graph budget.
    pub fn compile(
        sources: &[Expr],
        variables: &[SymbolId],
        budget: &mut ExpressionBudget,
    ) -> Result<Self, ExpressionError> {
        Self::compile_trees(sources, variables, budget, expression_inputs, import_node)
    }

    /// Traverse owned expression trees or borrowed local partials under the
    /// same entry and work policy. Each occurrence gets a fresh node after
    /// its operands. Only the child lookup and node conversion differ.
    fn compile_trees<'a, T: 'a>(
        sources: &'a [T],
        variables: &[SymbolId],
        budget: &mut ExpressionBudget,
        children: impl Fn(&'a T) -> (Option<&'a T>, Option<&'a T>),
        import: impl Fn(&'a T, &mut Vec<usize>) -> Result<ExpressionNode, ExpressionError>,
    ) -> Result<Self, ExpressionError> {
        budget.charge(0)?;
        budget.entries(&[variables.len(), sources.len()])?;
        budget.charge(variables.len())?;
        let mut identifiers = reserved_row(variables.len())?;
        identifiers.extend_from_slice(variables);
        let mut definition = ExpressionDefinition {
            variables: identifiers,
            nodes: Vec::new(),
            outputs: Vec::new(),
        };
        let mut visited = 0_usize;
        let mut tasks = Vec::new();
        let mut results = Vec::new();
        for source in sources {
            budget.charge(1)?;
            tasks.try_reserve(1)?;
            tasks.push((source, false));
            while let Some((expression, ready)) = tasks.pop() {
                budget.charge(1)?;
                if !ready {
                    // Bound before growing stacks or cloning source payloads.
                    budget.entries(&[variables.len(), sources.len(), visited, 1])?;
                    visited += 1;
                    let (left, right) = children(expression);
                    schedule(&mut tasks, expression, left, right)?;
                } else {
                    definition.nodes.try_reserve(1)?;
                    let node = import(expression, &mut results)?;
                    results.try_reserve(1)?;
                    results.push(definition.nodes.len());
                    definition.nodes.push(node);
                }
            }
            definition.outputs.try_reserve(1)?;
            definition
                .outputs
                .push(results.pop().expect("one root per imported tree"));
        }
        // Release the traversal stacks before allocating the immutable program.
        drop((tasks, results));
        Self::from_definition(definition, budget)
    }

    /// Full immutable source identity; cheap program clones share this data.
    pub fn definition(&self) -> &ExpressionDefinition {
        &self.data.header
    }

    /// Copy the validated graph for editing, preserving every node, binding,
    /// diagnostic name and output in order. The returned definition needs
    /// validation again after edits. Charges one unit per binding, node and
    /// output and checks cancellation before publishing the copy. Refused
    /// table or name storage is an error. Scalar payloads keep their own limits.
    pub fn copy_definition(
        &self,
        budget: &mut ExpressionBudget,
    ) -> Result<ExpressionDefinition, ExpressionError> {
        let source = self.definition();
        budget.check_entries(&[
            source.variables.len(),
            source.nodes.len(),
            source.outputs.len(),
        ])?;
        budget.charge(source.variables.len())?;
        budget.charge(source.nodes.len())?;
        budget.charge(source.outputs.len())?;
        let mut nodes = graph_row(source.nodes.len())?;
        for node in &source.nodes {
            budget.charge(0)?;
            nodes.push(node.copied(None)?);
        }
        let definition = ExpressionDefinition {
            variables: copy_row(&source.variables)?,
            nodes,
            outputs: copy_row(&source.outputs)?,
        };
        budget.charge(0)?;
        Ok(definition)
    }

    /// Variable bindings indexed by node, in the same order as the shared definition.
    fn slots(&self) -> &[Option<usize>] {
        &self.data.slice
    }

    /// Evaluate selected outputs in order, with left operands before right.
    ///
    /// Each reached DAG node is evaluated at most once per call. The program
    /// keeps no additional evaluation cache between calls; Hyperreal constants
    /// retain their own scalar caches. Unreached nodes cannot cause domain
    /// errors. Argument values correspond exactly to `variables`.
    /// Successful values are exact Hyperreal definitions, not interval proofs.
    pub fn eval_real(
        &self,
        values: &[Real],
        budget: &mut ExpressionBudget,
    ) -> Result<Vec<Real>, ExpressionError> {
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
        let mut cache: Vec<Option<Real>> = reserved_row(source.nodes.len())?;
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
                    schedule(&mut tasks, index, left, right)?;
                    continue;
                }
                let value = match node {
                    ExpressionNode::Constant(value) => value.clone(),
                    ExpressionNode::Variable(_) => {
                        values[self.slots()[index].expect("validated binding")].clone()
                    }
                    ExpressionNode::Unary { operation, input } => operation
                        .eval(consume_operand(&mut cache, &mut uses, *input))
                        .map_err(|source| ExpressionError::Scalar {
                            node: index,
                            source,
                        })?,
                    ExpressionNode::Binary {
                        operation,
                        left,
                        right,
                    } => operation
                        .eval(
                            consume_operand(&mut cache, &mut uses, *left),
                            consume_operand(&mut cache, &mut uses, *right),
                        )
                        .map_err(|source| ExpressionError::Scalar {
                            node: index,
                            source,
                        })?,
                };
                cache[index] = Some(value);
            }
            outputs.try_reserve(1)?;
            outputs.push(consume_operand(&mut cache, &mut uses, root));
        }
        budget.charge(0)?;
        Ok(outputs)
    }

    /// Count each requested root occurrence and each child edge of a reachable
    /// parent. A shared parent evaluates once even if several roots demand it.
    /// These counts permit moving a scalar on its final use, preserving
    /// Hyperreal’s unique-ownership dispatch on unshared operands.
    fn operand_uses(&self, budget: &mut ExpressionBudget) -> Result<Vec<usize>, ExpressionError> {
        let source = self.definition();
        budget.charge(source.nodes.len())?;
        let mut uses = reserved_row(source.nodes.len())?;
        uses.resize(source.nodes.len(), 0_usize);
        budget.charge(source.nodes.len())?;
        let mut expanded = reserved_row(source.nodes.len())?;
        expanded.resize(source.nodes.len(), false);
        let mut tasks = Vec::new();
        for &root in &source.outputs {
            budget.charge(1)?;
            uses[root] = uses[root]
                .checked_add(1)
                .ok_or(ExpressionError::SizeExhausted)?;
            tasks.try_reserve(1)?;
            tasks.push(root);
            while let Some(index) = tasks.pop() {
                budget.charge(1)?;
                if expanded[index] {
                    continue;
                }
                expanded[index] = true;
                for input in source.nodes[index].inputs().into_iter().flatten() {
                    uses[input] = uses[input]
                        .checked_add(1)
                        .ok_or(ExpressionError::SizeExhausted)?;
                    tasks.try_reserve(1)?;
                    tasks.push(input);
                }
            }
        }
        Ok(uses)
    }
}

/// Consume one counted use of a ready scalar. Move it out of the cache on its last use.
fn consume_operand(cache: &mut [Option<Real>], uses: &mut [usize], index: usize) -> Real {
    uses[index] -= 1;
    if uses[index] == 0 {
        cache[index].take().expect("last use of evaluated operand")
    } else {
        cache[index]
            .as_ref()
            .expect("shared evaluated operand")
            .clone()
    }
}

impl ExpressionNode {
    /// Copy one validated node, optionally translating its earlier operands
    /// through a topologically ordered source map. Preserve symbol spelling
    /// even on unused branches. Scalar payloads retain their own limits.
    #[inline]
    fn copied(&self, mapping: Option<&[usize]>) -> Result<Self, ExpressionError> {
        let index = |i: usize| mapping.map_or(i, |m| m[i]);
        Ok(match self {
            Self::Constant(_) => self.clone(),
            Self::Variable(reference) => copy_symbol(reference)?,
            Self::Unary { operation, input } => Self::Unary {
                operation: *operation,
                input: index(*input),
            },
            Self::Binary {
                operation,
                left,
                right,
            } => Self::Binary {
                operation: *operation,
                left: index(*left),
                right: index(*right),
            },
        })
    }

    /// Return child indices in operand order, leaving unused positions empty.
    fn inputs(&self) -> [Option<usize>; 2] {
        match self {
            Self::Constant(_) | Self::Variable(_) => [None, None],
            Self::Unary { input, .. } => [Some(*input), None],
            Self::Binary { left, right, .. } => [Some(*left), Some(*right)],
        }
    }
}

/// Borrow the tree operands in the order required by postorder import.
fn expression_inputs(expression: &Expr) -> (Option<&Expr>, Option<&Expr>) {
    match expression {
        Expr::Constant(_) | Expr::Symbol(_) => (None, None),
        Expr::Add(a, b) | Expr::Sub(a, b) | Expr::Mul(a, b) | Expr::Div(a, b) => (Some(a), Some(b)),
        Expr::Neg(a)
        | Expr::PowI(a, _)
        | Expr::Sqrt(a)
        | Expr::Sin(a)
        | Expr::Cos(a)
        | Expr::Ln(a)
        | Expr::Log10(a)
        | Expr::Asin(a)
        | Expr::Acos(a)
        | Expr::Acosh(a)
        | Expr::Atanh(a) => (Some(a), None),
    }
}

/// Pop already imported operands from the result stack and preserve the source operation.
/// The right child of a binary expression is on top after left-first traversal.
fn import_node(
    expression: &Expr,
    results: &mut Vec<usize>,
) -> Result<ExpressionNode, ExpressionError> {
    match expression {
        Expr::Constant(value) => return Ok(ExpressionNode::Constant(value.clone())),
        Expr::Symbol(reference) => return copy_symbol(reference),
        _ => {}
    }
    let last = results.pop().expect("postorder operand");
    let binary = match expression {
        Expr::Add(..) => Some(BinaryOperation::Add),
        Expr::Sub(..) => Some(BinaryOperation::Sub),
        Expr::Mul(..) => Some(BinaryOperation::Mul),
        Expr::Div(..) => Some(BinaryOperation::Div),
        _ => None,
    };
    if let Some(operation) = binary {
        return Ok(ExpressionNode::Binary {
            operation,
            left: results.pop().expect("left postorder operand"),
            right: last,
        });
    }
    let operation = match expression {
        Expr::Neg(_) => UnaryOperation::Neg,
        Expr::PowI(_, exponent) => UnaryOperation::PowI(*exponent),
        Expr::Sqrt(_) => UnaryOperation::Sqrt,
        Expr::Sin(_) => UnaryOperation::Sin,
        Expr::Cos(_) => UnaryOperation::Cos,
        Expr::Ln(_) => UnaryOperation::Ln,
        Expr::Log10(_) => UnaryOperation::Log10,
        Expr::Asin(_) => UnaryOperation::Asin,
        Expr::Acos(_) => UnaryOperation::Acos,
        Expr::Acosh(_) => UnaryOperation::Acosh,
        Expr::Atanh(_) => UnaryOperation::Atanh,
        _ => unreachable!("leaves and binary operators handled above"),
    };
    Ok(ExpressionNode::Unary {
        operation,
        input: last,
    })
}

impl BinaryOperation {
    /// Evaluate in source operand order and propagate the scalar division diagnostic.
    fn eval(self, left: Real, right: Real) -> Result<Real, Problem> {
        match self {
            Self::Add => Ok(left + right),
            Self::Sub => Ok(left - right),
            Self::Mul => Ok(left * right),
            Self::Div => left / right,
        }
    }
}

impl UnaryOperation {
    /// Apply the original Hyperreal operation with its real-domain checks.
    fn eval(self, value: Real) -> Result<Real, Problem> {
        match self {
            Self::Neg => Ok(-value),
            Self::PowI(exponent) => value.powi(exponent.into()),
            Self::Sqrt => value.sqrt(),
            Self::Sin => Ok(value.sin()),
            Self::Cos => Ok(value.cos()),
            Self::Ln => value.ln(),
            Self::Log10 => value.log10(),
            Self::Asin => value.asin(),
            Self::Acos => value.acos(),
            Self::Acosh => value.acosh(),
            Self::Atanh => value.atanh(),
        }
    }
}

#[cfg(feature = "float-proposal-program")]
mod proposal;
#[cfg(feature = "float-proposal-program")]
/// Reports why a floating-point estimate failed without deciding the exact source domain.
///
pub use proposal::FloatProposalError;
#[cfg(feature = "float-proposal-program")]
/// Estimates outputs using rounded arithmetic while retaining the exact graph for verification.
///
pub use proposal::FloatProposalProgram;

#[cfg(feature = "taylor-model")]
mod taylor;
#[cfg(feature = "taylor-model")]
/// Evaluates normalized mixed partials after the original outputs in the same graph.
///
pub use taylor::CoefficientProgram;
#[cfg(feature = "taylor-model")]
/// Selects one output and a sparse multi-index for differentiation with factorial scaling.
///
pub use taylor::CoefficientRequest;
#[cfg(feature = "taylor-model")]
/// Feeds time or a selected state component into a differential equation input.
///
pub use taylor::OdeBinding;
#[cfg(feature = "taylor-model")]
/// Identifies invalid derivative requests and failures in source evaluation or model construction.
///
pub use taylor::TaylorError;
#[cfg(feature = "taylor-model")]
/// Encloses each source output by a centered polynomial and a bounded residual on one box.
///
pub use taylor::TaylorModel;
#[cfg(feature = "taylor-model")]
/// Selects how to bound omitted terms, including a first-order mean-value option.
///
pub use taylor::TaylorRemainder;
#[cfg(feature = "taylor-model")]
/// Records a bounded contribution to one output's remainder on the certified domain.
///
pub use taylor::TaylorRemainderTerm;
#[cfg(feature = "taylor-model")]
/// Specifies a dyadic center, bounding box, total order and enclosure precision.
///
pub use taylor::TaylorRequest;
#[cfg(feature = "taylor-model")]
/// Associates a normalized partial at the center with its coefficient request.
///
pub use taylor::TaylorTerm;

#[cfg(feature = "taylor-affine")]
/// Distinguishes invalid affine dimensions from failures computing the image.
///
pub use taylor::TaylorAffineError;
#[cfg(feature = "taylor-affine")]
/// Combines model outputs using exact linear weights and translations.
///
pub use taylor::TaylorAffineMap;
#[cfg(feature = "taylor-affine")]
/// Retains an exact affine transformation of the source polynomial and its residuals.
///
pub use taylor::TaylorAffineModel;
#[cfg(feature = "taylor-affine")]
/// Carries outer bounds for the mapped rows and records empty input separately.
///
pub use taylor::TaylorAffineRange;
#[cfg(feature = "taylor-affine")]
/// Specifies the weights and offset for one transformed output.
///
pub use taylor::TaylorAffineRow;
#[cfg(feature = "taylor-affine")]
/// Groups coefficients of one centered monomial across the transformed rows.
///
pub use taylor::TaylorAffineTerm;

#[cfg(feature = "coordinate-program")]
mod coordinates;
#[cfg(feature = "coordinate-program")]
/// Specifies the origin, ordered variables and both matrices of a proposed chart.
///
pub use coordinates::CoordinateChange;
#[cfg(feature = "coordinate-program")]
/// Separates malformed charts from unsuccessful inverse checks and computation errors.
///
pub use coordinates::CoordinateError;
#[cfg(feature = "coordinate-program")]
/// Retains the transformed derivative graph together with strict inverse evidence.
///
pub use coordinates::CoordinateProgram;

mod composition;
/// Describes incompatible input selections and failures building a composed graph.
///
pub use composition::CompositionError;
/// Evaluates all inner outputs before the outer function, including unused arguments.
///
pub use composition::CompositionProgram;

#[cfg(feature = "taylor-polynomial")]
/// Reports invalid polynomial maps and failures transporting the source model.
///
pub use taylor::TaylorPolynomialError;
#[cfg(feature = "taylor-polynomial")]
/// Carries the retained terms, bounded residuals and history of polynomial transformations.
///
pub use taylor::TaylorPolynomialModel;
#[cfg(feature = "taylor-polynomial")]
/// Accounts for discarded high powers and products involving one or both residuals.
///
pub use taylor::TaylorPolynomialProduct;
#[cfg(feature = "taylor-polynomial")]
/// Maps sparse powers of source variables to exact coefficients in canonical order.
///
pub use taylor::TaylorPolynomialTerms;
#[cfg(feature = "taylor-polynomial")]
/// Provides the same Cartesian enclosure as the affine range for polynomial images.
///
pub use taylor::TaylorRange;

#[cfg(feature = "taylor-combination")]
/// Supplies a base or transformed model for a join over shared parameter symbols.
///
pub use taylor::TaylorOperand;

#[cfg(feature = "coordinate-transition")]
/// Maps coordinates between two validated charts of the same source.
///
pub use coordinates::CoordinateTransition;
#[cfg(feature = "coordinate-transition")]
/// Identifies differing source definitions or variable orders and failures composing charts.
///
pub use coordinates::CoordinateTransitionError;

#[cfg(feature = "qr-coordinates")]
/// Distinguishes a proved dependent column from a norm that could not be certified.
///
pub use coordinates::QrCoordinateError;
#[cfg(feature = "qr-coordinates")]
/// Retains an exact unpivoted factorization and the corresponding orthonormal chart.
///
pub use coordinates::QrCoordinateProgram;
#[cfg(feature = "qr-coordinates")]
/// Supplies ordered variables, a square basis and the frame origin for exact QR.
///
pub use coordinates::QrCoordinateRequest;

#[cfg(feature = "taylor-noise")]
/// Tracks a selected shared monomial and its bounded contribution to output variation.
///
pub use taylor::TaylorNoiseColumn;
#[cfg(feature = "taylor-noise")]
/// Encloses an affine model with a limited number of independently ranged monomials.
///
pub use taylor::TaylorNoiseModel;
