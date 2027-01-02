//! Proposed arithmetic expressions over exact real inputs.
//!
//! Build a tree with [`GpRealExpr::input`], [`GpRealExpr::constant`] and
//! arithmetic operators. Operators build syntax, including divisions whose
//! domains are unknown. Validation inspects the proposal. Evaluation applies
//! checked scalar arithmetic to a particular set of bindings.

use std::collections::{HashMap, VecDeque};
use std::ops::{Add, Div, Mul, Neg, Sub};

use hyperreal::{Problem, Real, RealSign};

/// One occurrence in the prefix traversal returned by [`GpRealExpr::nodes`].
/// Leaves consume no children, negation consumes one and other operators
/// consume two, left subtree first.
#[derive(Clone, Debug, PartialEq)]
pub enum GpNode {
    /// Exact constant cloned during evaluation.
    Constant(
        /// Scalar payload stored separately to keep operator nodes compact.
        Box<Real>,
    ),
    /// Input read from a dense slice or a sparse binding map.
    Input(
        /// Zero-based index in the evaluator's bindings.
        usize,
    ),
    /// A two-operand operation with both subtree roots accessible by index.
    Binary {
        /// Operation to apply after both children finish.
        operator: GpBinaryOp,
        /// Forward distance from this node to its second child.
        /// The first child begins at distance one.
        right_offset: usize,
    },
    /// Reverse the sign of the sole operand.
    Neg,
}

/// Scalar operation stored in a [`GpNode::Binary`]. Both operands are
/// evaluated from left to right, including the divisor of a zero numerator.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GpBinaryOp {
    /// Sum of the two operands.
    Add,
    /// Subtract the second operand from the first.
    Sub,
    /// Product of the two operands.
    Mul,
    /// Divide the first operand by the second after checking the divisor.
    Div,
}

impl GpBinaryOp {
    /// Combine completed operands, distinguishing a proved zero from other
    /// scalar failures such as an undecided denominator sign.
    fn apply(self, lhs: Real, rhs: Real) -> Result<Real, GpValidationIssue> {
        match self {
            Self::Add => Ok(lhs + rhs),
            Self::Sub => Ok(lhs - rhs),
            Self::Mul => Ok(lhs * rhs),
            Self::Div => (lhs / rhs).map_err(|problem| match problem {
                Problem::DivideByZero => GpValidationIssue::DivisionByZero,
                other => GpValidationIssue::DivisionFailed(other),
            }),
        }
    }
}

/// An owned expression built from leaves and arithmetic operators.
///
/// Each leaf counts once and has depth one. Composition consumes its
/// operands and retains their order and grouping, with no simplification.
/// The flat prefix sequence keeps traversal, cloning and destruction of
/// the expression independent of the native call stack's depth limit.
/// Scalar operations and storage still have their own resource limits.
///
/// ```
/// use hyperevolution::{GpRealExpr, Real, GpValidationIssue};
///
/// let x = GpRealExpr::input(0);
/// let reciprocal = GpRealExpr::constant(Real::one()) / x;
/// assert_eq!(reciprocal.eval(&[Real::one()]), Ok(Real::one()));
/// assert_eq!(reciprocal.eval(&[Real::zero()]), Err(GpValidationIssue::DivisionByZero));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct GpRealExpr {
    /// Stored inline so leaves do not allocate a node buffer.
    root: GpNode,
    /// Children in prefix order. Only constructors and composition write this sequence.
    descendants: VecDeque<GpNode>,
    /// Longest root-to-leaf path including both ends.
    depth: usize,
}

impl Add for GpRealExpr {
    /// A new expression with both subtrees under a sum.
    type Output = Self;

    /// Build a sum without evaluating either operand.
    fn add(self, rhs: Self) -> Self {
        self.binary(GpBinaryOp::Add, rhs)
    }
}

impl Sub for GpRealExpr {
    /// A new expression with ordered minuend and subtrahend.
    type Output = Self;

    /// Build a difference without evaluating either operand.
    fn sub(self, rhs: Self) -> Self {
        self.binary(GpBinaryOp::Sub, rhs)
    }
}

impl Mul for GpRealExpr {
    /// A new expression retaining both factors.
    type Output = Self;

    /// Build a product without evaluating either operand.
    fn mul(self, rhs: Self) -> Self {
        self.binary(GpBinaryOp::Mul, rhs)
    }
}

impl Div for GpRealExpr {
    /// A proposed quotient whose denominator still needs admission.
    type Output = Self;

    /// Record the start of the divisor so validation can inspect it directly.
    fn div(self, rhs: Self) -> Self {
        self.binary(GpBinaryOp::Div, rhs)
    }
}

impl Neg for GpRealExpr {
    /// An expression one level deeper than the original.
    type Output = Self;

    /// Prepend a negation, retaining even repeated sign reversals.
    fn neg(mut self) -> Self {
        self.descendants.push_front(self.root);
        self.root = GpNode::Neg;
        self.depth += 1;
        self
    }
}

/// Validation limits for GP expression genomes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GpValidationLimits {
    /// Number of input slots available to the expression.
    pub input_arity: usize,
    /// Maximum allowed tree depth. A leaf has depth 1.
    pub max_depth: usize,
    /// Maximum allowed node count.
    pub max_nodes: usize,
}

/// One validation or evaluation issue.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GpValidationIssue {
    /// An input index was outside the declared arity.
    InputOutOfBounds {
        /// Referenced input.
        input: usize,
        /// Declared arity.
        arity: usize,
    },
    /// Tree exceeded the configured depth budget.
    DepthExceeded {
        /// Observed depth.
        depth: usize,
        /// Allowed depth.
        max_depth: usize,
    },
    /// Tree exceeded the configured node budget.
    NodeBudgetExceeded {
        /// Observed node count.
        nodes: usize,
        /// Allowed nodes.
        max_nodes: usize,
    },
    /// Validation recognized a constant zero divisor or evaluation proved division by zero.
    DivisionByZero,
    /// Evaluation input was missing.
    MissingInput {
        /// Missing input index.
        input: usize,
    },
    /// A scalar failure other than a proved zero prevented division.
    ///
    /// In particular, [`Problem::UnknownZero`] leaves the nonzero condition unresolved.
    DivisionFailed(
        /// Original diagnostic from the checked scalar operation.
        Problem,
    ),
}

impl std::fmt::Display for GpValidationIssue {
    /// Identify the failing input, exceeded threshold or arithmetic obstruction.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InputOutOfBounds { input, arity } => {
                write!(f, "input index {input} is outside arity {arity}")
            }
            Self::DepthExceeded { depth, max_depth } => {
                write!(f, "tree depth {depth} exceeds {max_depth}")
            }
            Self::NodeBudgetExceeded { nodes, max_nodes } => {
                write!(f, "node count {nodes} exceeds {max_nodes}")
            }
            Self::MissingInput { input } => write!(f, "missing input at index {input}"),
            Self::DivisionByZero => f.write_str("division by zero"),
            Self::DivisionFailed(problem) => write!(f, "division failed ({problem})"),
        }
    }
}

impl std::error::Error for GpValidationIssue {
    /// Expose a retained scalar diagnostic. Structural validation issues have no source.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::DivisionFailed(problem) => Some(problem),
            _ => None,
        }
    }
}

/// Report produced before evaluating a GP expression.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GpValidationReport {
    /// Observed depth.
    pub depth: usize,
    /// Observed node count.
    pub nodes: usize,
    /// Validation issues.
    pub issues: Vec<GpValidationIssue>,
}

impl GpValidationReport {
    /// Returns whether the expression passed all checks.
    pub fn is_valid(&self) -> bool {
        self.issues.is_empty()
    }
}

impl GpRealExpr {
    /// Refer to a zero-based input slot. Validation checks the declared
    /// arity and evaluation checks the actual binding.
    pub fn input(index: usize) -> Self {
        Self {
            root: GpNode::Input(index),
            descendants: VecDeque::new(),
            depth: 1,
        }
    }

    /// Retain a constant without converting its representation.
    pub fn constant(value: Real) -> Self {
        Self {
            root: GpNode::Constant(Box::new(value)),
            descendants: VecDeque::new(),
            depth: 1,
        }
    }

    /// Join two complete trees after a binary operator. Extend the larger
    /// buffer at either end so building a chain in either direction costs
    /// amortized linear work. Relative child offsets survive both moves.
    fn binary(self, operator: GpBinaryOp, rhs: Self) -> Self {
        let right_offset = self.node_count() + 1;
        let depth = 1 + self.depth.max(rhs.depth);
        let mut descendants = if self.descendants.len() >= rhs.descendants.len() {
            let mut left = self.descendants;
            left.reserve(rhs.descendants.len() + 2);
            left.push_back(rhs.root);
            left.extend(rhs.descendants);
            left
        } else {
            let mut right = rhs.descendants;
            right.reserve(self.descendants.len() + 2);
            right.push_front(rhs.root);
            for node in self.descendants.into_iter().rev() {
                right.push_front(node);
            }
            right
        };
        descendants.push_front(self.root);
        Self {
            root: GpNode::Binary {
                operator,
                right_offset,
            },
            descendants,
            depth,
        }
    }

    /// Inspect the root and all descendants in prefix order without
    /// copying the tree. The first child immediately follows its parent.
    pub fn nodes(&self) -> impl Iterator<Item = &GpNode> {
        std::iter::once(&self.root).chain(&self.descendants)
    }

    /// Return the longest root-to-leaf path in constant time. A leaf has depth one.
    pub fn depth(&self) -> usize {
        self.depth
    }

    /// Count all operator and leaf occurrences in constant time.
    pub fn node_count(&self) -> usize {
        1 + self.descendants.len()
    }

    /// Report depth and size violations first, then input and recognized
    /// constant divisor issues in prefix order. Even a size violation returns
    /// the complete report. The thresholds do not bound traversal work.
    ///
    /// Each division folds its divisor independently, stopping at an input
    /// or failed division. Nested divisors can repeat this work. Only a
    /// structurally proved zero is flagged here. Evaluation must still
    /// check each divisor against the supplied bindings.
    pub fn validate(&self, limits: GpValidationLimits) -> GpValidationReport {
        let mut issues = Vec::new();
        let depth = self.depth();
        let nodes = self.node_count();
        if depth > limits.max_depth {
            issues.push(GpValidationIssue::DepthExceeded {
                depth,
                max_depth: limits.max_depth,
            });
        }
        if nodes > limits.max_nodes {
            issues.push(GpValidationIssue::NodeBudgetExceeded {
                nodes,
                max_nodes: limits.max_nodes,
            });
        }
        let mut fold = Evaluation::default();
        for (index, node) in self.nodes().enumerate() {
            match node {
                GpNode::Input(input) if *input >= limits.input_arity => {
                    issues.push(GpValidationIssue::InputOutOfBounds {
                        input: *input,
                        arity: limits.input_arity,
                    });
                }
                GpNode::Binary {
                    operator: GpBinaryOp::Div,
                    right_offset,
                } => {
                    if let Ok(value) = fold.run(self, index + right_offset, |_| None)
                        && value.structural_facts().sign == Some(RealSign::Zero)
                    {
                        issues.push(GpValidationIssue::DivisionByZero);
                    }
                }
                _ => {}
            }
        }
        GpValidationReport {
            depth,
            nodes,
            issues,
        }
    }

    /// Evaluate left to right with exact inputs indexed from zero. Call
    /// [`Self::validate`] separately for size and arity checks. Failure in
    /// the left subtree prevents evaluation of its right sibling.
    ///
    /// A proved zero divisor returns [`GpValidationIssue::DivisionByZero`].
    /// Other division failures retain the [`Problem`] in [`GpValidationIssue::DivisionFailed`].
    /// The divisor must be admitted even when the numerator is zero.
    pub fn eval(&self, inputs: &[Real]) -> Result<Real, GpValidationIssue> {
        Evaluation::default().run(self, 0, |index| inputs.get(index).cloned())
    }
}

/// A suspended operator. Only a right operand has a saved left value.
enum Pending {
    /// Reverse the sign of the next completed subtree.
    Neg,
    /// Save the next result and begin the second child.
    Left(
        /// Operation awaiting its first value.
        GpBinaryOp,
    ),
    /// Combine the next result with the most recently saved left operand.
    Right(
        /// Operation whose first value is on the operand stack.
        GpBinaryOp,
    ),
}

/// Call-local storage reused across divisor checks or batch entries.
/// Left-deep trees need only compact operators for their pending spine.
/// Right-deep trees can also retain one scalar per pending binary operation.
#[derive(Default)]
struct Evaluation {
    /// Unfinished operations from the subtree root to the current position.
    pending: Vec<Pending>,
    /// Completed left operands, in the order of their matching right frames.
    left: Vec<Real>,
}

impl Evaluation {
    /// Evaluate exactly one complete subtree at `start`. Clear any suspended
    /// state from a previous failure before reading an input. Return as soon
    /// as the subtree root completes, even if the sequence has more siblings.
    fn run(
        &mut self,
        expr: &GpRealExpr,
        start: usize,
        input: impl Fn(usize) -> Option<Real>,
    ) -> Result<Real, GpValidationIssue> {
        self.pending.clear();
        self.left.clear();
        for node in expr.nodes().skip(start) {
            let mut value = match node {
                GpNode::Constant(value) => (**value).clone(),
                GpNode::Input(index) => {
                    input(*index).ok_or(GpValidationIssue::MissingInput { input: *index })?
                }
                GpNode::Neg => {
                    self.pending.push(Pending::Neg);
                    continue;
                }
                GpNode::Binary { operator, .. } => {
                    self.pending.push(Pending::Left(*operator));
                    continue;
                }
            };
            loop {
                match self.pending.pop() {
                    None => return Ok(value),
                    Some(Pending::Neg) => value = -value,
                    Some(Pending::Left(op)) => {
                        self.left.push(value);
                        self.pending.push(Pending::Right(op));
                        break;
                    }
                    Some(Pending::Right(op)) => {
                        let lhs = self.left.pop().expect("right frame has a left value");
                        value = op.apply(lhs, value)?;
                    }
                }
            }
        }
        unreachable!("constructors always supply a complete subtree")
    }
}

/// Evaluate each expression against the same sparse input map and retain its result
/// in expression order. Missing slots and failed divisions affect only that result.
/// Division reports the same typed causes as [`GpRealExpr::eval`].
/// Call [`GpRealExpr::validate`] separately to check tree limits and input arity.
///
/// ```
/// use hyperevolution::{GpRealExpr, GpValidationIssue, Real, eval_gp_batch};
/// use std::collections::HashMap;
///
/// let expressions = [GpRealExpr::input(0), GpRealExpr::input(7)];
/// let bindings = HashMap::from([(7, Real::from(3))]);
/// assert_eq!(eval_gp_batch(&expressions, &bindings), vec![
///     Err(GpValidationIssue::MissingInput { input: 0 }),
///     Ok(Real::from(3)),
/// ]);
/// ```
pub fn eval_gp_batch(
    expressions: &[GpRealExpr],
    inputs: &HashMap<usize, Real>,
) -> Vec<Result<Real, GpValidationIssue>> {
    let mut evaluation = Evaluation::default();
    expressions
        .iter()
        .map(|expression| evaluation.run(expression, 0, |index| inputs.get(&index).cloned()))
        .collect()
}
