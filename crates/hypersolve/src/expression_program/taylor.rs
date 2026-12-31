//! Demanded normalized mixed partials, with source guards and shared derivatives.
mod model;
use super::jacobian::Builder;
use super::{
    ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode, ExpressionProgram,
};
use crate::SymbolId;
use hyperreal::{Rational, Real};
/// Each binding selects the independent variable or one indexed state lane.
///
pub use model::OdeBinding;
/// The certified domain constrains subsequent enclosure queries.
///
pub use model::TaylorModel;
/// The adaptive first-order rule may intersect two independent remainder bounds.
///
pub use model::TaylorRemainder;
/// An adaptive result can retain contributions from both estimates.
///
pub use model::TaylorRemainderTerm;
/// A precision exponent sets the outward grid without guaranteeing final width.
///
pub use model::TaylorRequest;
/// The request index identifies the output and sparse powers for this scalar.
///
pub use model::TaylorTerm;
use num::BigInt;
#[cfg(feature = "taylor-polynomial")]
use std::collections::BTreeMap;
#[cfg(feature = "taylor-affine")]
use std::sync::Arc;
use std::{
    collections::{HashMap, TryReserveError},
    fmt,
};
use triomphe::Arc as Shared;

/// One normalized partial D^alpha f / alpha!, in canonical sparse form.
/// This is input data, not a differentiability certificate.
#[derive(Clone, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CoefficientRequest {
    /// Original output row.
    pub output: usize,
    /// Strictly increasing bound symbol identifiers and nonzero powers.
    /// An empty list requests the original output (degree zero).
    pub powers: Vec<(SymbolId, usize)>,
}

/// Invalid Taylor/coefficient input or an original graph/scalar failure.
#[derive(Clone, Debug)]
pub enum TaylorError {
    /// A requested output row does not exist.
    InvalidOutput {
        /// Zero-based position in the caller’s request list.
        request: usize,
        /// Requested row in the original source output list.
        output: usize,
    },
    /// Sparse powers contain a zero exponent or non-increasing identifiers.
    InvalidPowers {
        /// Zero-based position in the caller’s request list.
        request: usize,
        /// Position of the first zero exponent or out-of-order symbol in that request.
        power: usize,
    },
    /// Center dimension differs from the source binding dimension.
    CenterCount {
        /// Number of bound source variables.
        expected: usize,
        /// Number of center coordinates supplied.
        actual: usize,
    },
    /// A center coordinate is empty or not an exact singleton.
    NonPointCenter {
        /// Zero-based position in the source binding table.
        slot: usize,
    },
    /// A center coordinate lies outside the nonempty model domain.
    CenterOutsideDomain {
        /// Zero-based position in the source binding table.
        slot: usize,
    },
    /// Reuse was requested outside the certified model domain.
    OutsideDomain {
        /// Coordinate whose proposed interval exceeds the certified domain.
        slot: usize,
    },
    /// A required derivative or composed monomial degree cannot be represented by usize.
    DegreeOverflow,
    /// A native monomial image did not cover its whole operand domain.
    MonomialDomain {
        /// Bound symbol of the centered factor.
        variable: SymbolId,
        /// Unsigned power applied to its shift interval.
        exponent: usize,
    },
    /// [`TaylorRemainder::MeanValue`] is defined only for order-one models.
    RemainderOrder {
        /// Polynomial degree supplied with the mean-value remainder request.
        order: usize,
    },
    /// Two independently valid enclosures unexpectedly have empty intersection.
    InconsistentEnclosure {
        /// Row for which the two computed enclosures are disjoint.
        output: usize,
    },
    /// ODE outputs, state lanes and bindings disagree (`lane` is out of range,
    /// or the output count differs from the state dimension).
    OdeShape {
        /// Number of scalar derivatives returned by the source.
        outputs: usize,
        /// Number of initial state coordinates.
        state: usize,
        /// First out-of-range state index, or `None` for a dimension mismatch.
        lane: Option<usize>,
    },
    /// Native interval resource, domain or representation failure.
    Interval(
        /// Native interval arithmetic failure encountered while building the enclosure.
        hyperinterval::IntervalError,
    ),
    /// Original validation, resource, cancellation or scalar diagnostic.
    Expression(
        /// Source program failure, including its work, domain or binding diagnostic.
        ExpressionError,
    ),
}
impl fmt::Display for TaylorError {
    /// Format the construction failure together with its variant and payload.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Taylor construction: {self:?}")
    }
}
impl std::error::Error for TaylorError {
    /// Expose the original interval or expression diagnostic when construction wrapped one.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expression(error) => Some(error),
            Self::Interval(error) => Some(error),
            _ => None,
        }
    }
}
impl From<ExpressionError> for TaylorError {
    /// Preserve a source expression failure during Taylor construction.
    fn from(error: ExpressionError) -> Self {
        Self::Expression(error)
    }
}

impl From<TryReserveError> for TaylorError {
    /// Preserve the graph storage diagnostic through the model layer.
    fn from(error: TryReserveError) -> Self {
        ExpressionError::from(error).into()
    }
}

/// Publish a complete ordered request list for a model or its derivative program.
fn shared_requests(
    requests: Vec<CoefficientRequest>,
) -> Result<Shared<[CoefficientRequest]>, ExpressionError> {
    Ok(Shared::try_from_header_and_vec((), requests)
        .map_err(|_| ExpressionError::StorageUnavailable)?
        .into())
}

/// Immutable association of an exact source and requested normalized partials.
///
/// The executable retains every original output first, then one coefficient per
/// request. Original domain checks cannot disappear under a zero derivative.
/// Partial formulas alone do not establish source smoothness. Replay the original
/// definition and requests through `ExpressionProgram::coefficients`; generated
/// nodes and serialized flags are not proof of their association.
#[derive(Clone, Debug)]
pub struct CoefficientProgram {
    /// Validated graph whose binding and output order define every request.
    source: ExpressionProgram,
    /// Validated requests in output order, including duplicates.
    requests: Shared<[CoefficientRequest]>,
    /// Executable graph with the source output prefix and one row per request.
    program: ExpressionProgram,
}
impl CoefficientProgram {
    /// Original exact source and ordered bindings.
    pub fn source(&self) -> &ExpressionProgram {
        &self.source
    }
    /// Canonical sparse requests, preserving caller order and repetitions.
    pub fn requests(&self) -> &[CoefficientRequest] {
        &self.requests
    }
    /// Original outputs followed by the requested normalized coefficient values.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }
    /// Map a request index to the executable output row after the source prefix.
    /// Returns `None` when the index is outside the request list.
    pub fn coefficient_output(&self, request: usize) -> Option<usize> {
        (request < self.requests.len()).then(|| self.source.definition().outputs.len() + request)
    }
}
impl ExpressionProgram {
    /// Generate only requested mixed partial paths into a shared flat graph.
    ///
    /// Repeated node/variable derivatives are memoized within this construction;
    /// common prefix paths and repeated requests reuse those nodes. Local rules
    /// are the same authority as `jacobian`, with the same left-before-right
    /// derivative order. No source expression tree is reconstructed. The powers
    /// must be canonical and bound; formulas follow increasing identifier order.
    ///
    /// Graph and temporary derivative-workspace entries are each bounded by the
    /// shared entry limit; all visits, copies and new records spend graph work.
    /// Exact factorial/coefficient arithmetic and scalar payloads retain the
    /// existing accounting exclusions. These are not CPU or heap-byte bounds.
    /// Request and graph tables, traversal stacks and memo indices report
    /// storage refusal through the expression error. Local boxed derivative
    /// formulas and scalar arithmetic still have separate allocation costs.
    /// Cancellation is checked before publication. Failed attempts retain no
    /// derivative cache, so a larger-budget retry is independent.
    pub fn coefficients(
        &self,
        requests: &[CoefficientRequest],
        budget: &mut ExpressionBudget,
    ) -> Result<CoefficientProgram, TaylorError> {
        budget.charge(0)?;
        let source = self.definition();
        let outputs = source
            .outputs
            .len()
            .checked_add(requests.len())
            .ok_or(ExpressionError::SizeExhausted)?;
        budget.check_entries(&[source.variables.len(), source.nodes.len(), outputs])?;
        let mut powers = 0usize;
        for (index, request) in requests.iter().enumerate() {
            budget.charge(1)?;
            powers = powers
                .checked_add(request.powers.len())
                .ok_or(ExpressionError::SizeExhausted)?;
            budget.check_entries(&[requests.len(), powers])?;
            if request.output >= source.outputs.len() {
                return Err(TaylorError::InvalidOutput {
                    request: index,
                    output: request.output,
                });
            }
            let mut previous = None;
            for (power, &(variable, exponent)) in request.powers.iter().enumerate() {
                budget.charge(1)?;
                if exponent == 0 || previous.is_some_and(|p| p >= variable) {
                    return Err(TaylorError::InvalidPowers {
                        request: index,
                        power,
                    });
                }
                budget.charge(source.variables.len())?;
                if !source.variables.contains(&variable) {
                    return Err(ExpressionError::UnboundVariable(variable).into());
                }
                previous = Some(variable);
            }
        }
        budget.charge(
            requests
                .len()
                .checked_add(powers)
                .ok_or(ExpressionError::SizeExhausted)?,
        )?;
        let mut copied = super::graph_row(requests.len())?;
        for request in requests {
            budget.charge(0)?;
            copied.push(CoefficientRequest {
                output: request.output,
                powers: super::copy_row(&request.powers).map_err(ExpressionError::from)?,
            });
        }
        let requests = shared_requests(copied)?;
        if requests.is_empty() {
            budget.charge(0)?;
            return Ok(CoefficientProgram {
                source: self.clone(),
                requests,
                program: self.clone(),
            });
        }
        let mut builder = Builder::from_source(source, outputs, budget)?;
        let zero = builder.push(ExpressionNode::Constant(Real::zero()))?;
        let one = builder.push(ExpressionNode::Constant(Real::one()))?;
        // Both tables are lookup-only. Traversal and emission follow source
        // operands and request order, independent of bucket order.
        let mut derivatives = Derivatives::default();
        let mut normalized = Memo::Short(Vec::new());
        for request in requests.iter() {
            builder.budget.charge(1)?;
            let value = if let Some(value) = normalized.get(request) {
                value
            } else {
                let mut root = source.outputs[request.output];
                for &(variable, exponent) in &request.powers {
                    for _ in 0..exponent {
                        builder.budget.charge(1)?;
                        root = derive(
                            &mut builder,
                            root,
                            variable,
                            zero,
                            one,
                            &mut derivatives,
                            requests
                                .len()
                                .checked_add(powers)
                                .and_then(|n| n.checked_add(normalized.len()))
                                .ok_or(ExpressionError::SizeExhausted)?,
                        )?;
                    }
                }
                let value = if root == zero {
                    zero
                } else {
                    let mut factorial = BigInt::from(1);
                    for &(_, exponent) in &request.powers {
                        for k in 2..=exponent {
                            builder.budget.charge(1)?;
                            factorial *= BigInt::from(k);
                        }
                    }
                    if factorial == BigInt::from(1) {
                        root
                    } else {
                        let factor = builder.push(ExpressionNode::Constant(Real::from(
                            Rational::from(1) / Rational::from_bigint(factorial),
                        )))?;
                        builder.push(ExpressionNode::Binary {
                            operation: super::BinaryOperation::Mul,
                            left: root,
                            right: factor,
                        })?
                    }
                };
                builder.budget.check_entries(&[
                    requests.len(),
                    powers,
                    normalized.len(),
                    1,
                    derivatives.memo.len(),
                ])?;
                builder.budget.charge(1)?;
                normalized.insert(request, value)?;
                value
            };
            builder.budget.charge(1)?;
            builder.definition.outputs.push(value);
        }
        let program = Self::from_definition(builder.definition, builder.budget)?;
        budget.charge(0)?;
        Ok(CoefficientProgram {
            source: self.clone(),
            requests,
            program,
        })
    }
}
/// Short derivative paths, monomial groups and small request lists can scan contiguous
/// entries. Once a list grows, index its keys without changing emission order.
enum Memo<K> {
    /// Search recently computed entries first for short partial paths.
    Short(
        /// Distinct keys in insertion order paired with node or group indices.
        Vec<(K, usize)>,
    ),
    /// Promote larger sets once to bound the cost of scanning for a match.
    Indexed(
        /// All earlier associations plus new entries, used only for lookup.
        HashMap<K, usize>,
    ),
}
impl<K: Eq + std::hash::Hash + Copy> Memo<K> {
    /// Number of distinct records charged to the graph workspace.
    fn len(&self) -> usize {
        match self {
            Self::Short(rows) => rows.len(),
            Self::Indexed(index) => index.len(),
        }
    }
    /// Look up a request, sparse power list or original node and symbol.
    fn get(&self, key: K) -> Option<usize> {
        match self {
            Self::Short(rows) => rows.iter().rev().find(|row| row.0 == key).map(|row| row.1),
            Self::Indexed(index) => index.get(&key).copied(),
        }
    }
    /// Record a previously unseen key after graph admission. Reserve the
    /// complete replacement before moving any entries during promotion.
    fn insert(&mut self, key: K, value: usize) -> Result<(), ExpressionError> {
        match self {
            Self::Short(rows) if rows.len() < 32 => {
                rows.try_reserve(1)?;
                rows.push((key, value));
            }
            Self::Short(rows) => {
                let mut index = HashMap::new();
                index.try_reserve(rows.len() + 1)?;
                index.extend(rows.drain(..));
                index.insert(key, value);
                *self = Self::Indexed(index);
            }
            Self::Indexed(index) => {
                index.try_reserve(1)?;
                index.insert(key, value);
            }
        }
        Ok(())
    }
}

/// Workspace for one construction. Every successful derivative drains
/// the stack. The next one reuses its capacity and all proved node indices.
struct Derivatives {
    /// Generated derivative of a node with respect to one bound symbol.
    memo: Memo<(usize, SymbolId)>,
    /// Pending postorder visits with a flag for the return from children.
    tasks: Vec<(usize, bool)>,
}
impl Default for Derivatives {
    /// A new construction starts with no allocated rows or retained proofs.
    fn default() -> Self {
        Self {
            memo: Memo::Short(Vec::new()),
            tasks: Vec::new(),
        }
    }
}

/// Append the derivative of one graph root with respect to a bound symbol.
/// Visit operands left first using an explicit postorder stack. Memo entries
/// hold node indices and can also refer to earlier generated derivatives.
/// `retained` counts the caller’s request and normalization records when
/// checking temporary stack and memo growth against the shared entry limit.
fn derive(
    builder: &mut Builder<'_>,
    root: usize,
    variable: SymbolId,
    zero: usize,
    one: usize,
    workspace: &mut Derivatives,
    retained: usize,
) -> Result<usize, ExpressionError> {
    let Derivatives { memo, tasks } = workspace;
    builder.budget.check_entries(&[retained, memo.len(), 1])?;
    builder.budget.charge(1)?;
    tasks.try_reserve(1)?;
    tasks.push((root, false));
    while let Some((index, ready)) = tasks.pop() {
        builder.budget.charge(1)?;
        if !ready && memo.get((index, variable)).is_some() {
            continue;
        }
        let node = &builder.definition.nodes[index];
        if !ready {
            let children = node.inputs();
            let count = 1 + children.iter().flatten().count();
            builder
                .budget
                .check_entries(&[retained, memo.len(), tasks.len(), count])?;
            builder.budget.charge(count)?;
            super::schedule(tasks, index, children[0], children[1])?;
            continue;
        }
        // Demand scheduling differs from the complete-column Jacobian loop.
        // Reuse its construction primitives and Expr's local derivative rules;
        // combine the nonzero operand contributions in original input order.
        let value = match node {
            ExpressionNode::Constant(_) => zero,
            ExpressionNode::Variable(reference) => {
                if reference.id == variable {
                    one
                } else {
                    zero
                }
            }
            ExpressionNode::Unary { .. } | ExpressionNode::Binary { .. } => {
                let operands = node.inputs();
                let first = operands[0].expect("nonleaf has an operand");
                let inputs = [first, operands[1].unwrap_or(first)];
                let arity = if operands[1].is_some() { 2 } else { 1 };
                let mut terms = [zero; 2];
                for column in 0..arity {
                    let derivative = memo
                        .get((inputs[column], variable))
                        .expect("completed child");
                    if derivative == zero {
                        continue;
                    }
                    let template = match &builder.definition.nodes[index] {
                        ExpressionNode::Unary { operation, .. } => super::jacobian::unary(
                            *operation,
                            crate::Expr::anonymous_symbol(SymbolId(0)),
                        ),
                        ExpressionNode::Binary { operation, .. } => super::jacobian::binary(
                            *operation,
                            crate::Expr::anonymous_symbol(SymbolId(0)),
                            crate::Expr::anonymous_symbol(SymbolId(1)),
                        ),
                        _ => unreachable!("nonleaf already selected"),
                    };
                    let partial =
                        builder.partial(template, column as u32, &inputs[..arity], zero, one)?;
                    terms[column] = builder.chain(partial, derivative, zero, one)?;
                }
                match terms {
                    [a, b] if a == zero => b,
                    [a, b] if b == zero => a,
                    [left, right] => builder.push(ExpressionNode::Binary {
                        operation: super::BinaryOperation::Add,
                        left,
                        right,
                    })?,
                }
            }
        };
        builder
            .budget
            .check_entries(&[retained, memo.len(), tasks.len(), 1])?;
        builder.budget.charge(1)?;
        memo.insert((index, variable), value)?;
    }
    Ok(memo.get((root, variable)).expect("completed derivative"))
}

impl From<hyperinterval::IntervalError> for TaylorError {
    /// Preserve an interval arithmetic failure during Taylor construction.
    fn from(error: hyperinterval::IntervalError) -> Self {
        Self::Interval(error)
    }
}

#[cfg(feature = "taylor-affine")]
/// Map width errors identify the first row that disagrees with the declared input count.
///
pub use model::TaylorAffineError;
#[cfg(feature = "taylor-affine")]
/// The number of outputs can differ from the input dimension.
///
pub use model::TaylorAffineMap;
#[cfg(feature = "taylor-affine")]
/// Repeated maps retain their association with the original output errors.
///
pub use model::TaylorAffineModel;
#[cfg(feature = "taylor-affine")]
/// An empty list of bounds alone does not identify the empty set.
///
pub use model::TaylorAffineRange;
#[cfg(feature = "taylor-affine")]
/// Weights address the immediately preceding output order.
///
pub use model::TaylorAffineRow;
#[cfg(feature = "taylor-affine")]
/// The constant term includes any additive translation.
///
pub use model::TaylorAffineTerm;

#[cfg(feature = "taylor-polynomial")]
/// The map input count must match the preceding output count.
///
pub use model::TaylorPolynomialError;
#[cfg(feature = "taylor-polynomial")]
/// Earlier stages remain available for domain checks and replay.
///
pub use model::TaylorPolynomialModel;
#[cfg(feature = "taylor-polynomial")]
/// The truncation bound applies to the original full parameter box.
///
pub use model::TaylorPolynomialProduct;
#[cfg(feature = "taylor-polynomial")]
/// The keys refer to original source symbols across transformed stages.
///
pub use model::TaylorPolynomialTerms;
#[cfg(feature = "taylor-polynomial")]
/// The intervals bound the requested output rows independently.
///
pub use model::TaylorRange;

#[cfg(feature = "taylor-noise")]
/// The term index refers to the source affine model.
///
pub use model::TaylorNoiseColumn;
#[cfg(feature = "taylor-noise")]
/// Omitted monomial contributions remain in output residual bounds.
///
pub use model::TaylorNoiseModel;
#[cfg(feature = "taylor-combination")]
/// The receiving center can differ from the original expansion center.
///
pub use model::TaylorOperand;
