//! Typed genetic-programming expression genomes.
//!
//! Genetic programming can propose symbolic expressions, residual templates, or
//! domain constructors, but generated programs must be checked before
//! evaluation. This module starts with a small typed `Real` expression AST and
//! report-bearing validation for arity, depth, node budget, unbound inputs, and
//! division by structurally zero constants. Candidate programs propose
//! structure, but exact values and domain reports decide acceptance. The README
//! lists the genetic-programming and exact-computation references.

use std::collections::HashMap;

use hyperreal::{Problem, Real, RealSign};

/// Typed GP expression over exact `Real` values.
#[derive(Clone, Debug, PartialEq)]
pub enum GpRealExpr {
    /// Exact constant.
    Constant(
        /// Exact scalar cloned when this leaf is evaluated.
        Box<Real>,
    ),
    /// Input slot by arity index.
    Input(
        /// Zero-based slot resolved in the input slice or sparse batch bindings.
        usize,
    ),
    /// Addition.
    Add(
        /// First summand, evaluated before the second.
        Box<GpRealExpr>,
        /// Second summand, evaluated after the first succeeds.
        Box<GpRealExpr>,
    ),
    /// Subtraction.
    Sub(
        /// Minuend, evaluated first.
        Box<GpRealExpr>,
        /// Subtrahend deducted from the first value.
        Box<GpRealExpr>,
    ),
    /// Multiplication.
    Mul(
        /// First factor, evaluated before the second.
        Box<GpRealExpr>,
        /// Second factor, evaluated after the first succeeds.
        Box<GpRealExpr>,
    ),
    /// Checked division.
    Div(
        /// Numerator, evaluated first.
        Box<GpRealExpr>,
        /// Denominator passed to checked scalar division. Validation flags a constant subtree with structurally proved zero sign.
        Box<GpRealExpr>,
    ),
    /// Negation.
    Neg(
        /// Subtree whose evaluated scalar has its sign reversed.
        Box<GpRealExpr>,
    ),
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
    /// Legacy diagnostic that lost the scalar cause. Evaluation no longer emits it.
    #[deprecated(
        since = "0.3.0",
        note = "handle DivisionByZero and DivisionFailed instead"
    )]
    UnsupportedDivision,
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
            #[expect(deprecated, reason = "format legacy diagnostics during migration")]
            Self::UnsupportedDivision => f.write_str("division failed without a recorded cause"),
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
    /// Traverse the entire tree, then compare its size against the limits. These thresholds
    /// qualify the returned report and do not cap traversal work or recursion depth.
    pub fn validate(&self, limits: GpValidationLimits) -> GpValidationReport {
        let mut issues = Vec::new();
        let (depth, nodes) = self.collect_validation_metrics(limits.input_arity, &mut issues);
        if depth > limits.max_depth {
            issues.insert(
                0,
                GpValidationIssue::DepthExceeded {
                    depth,
                    max_depth: limits.max_depth,
                },
            );
        }
        if nodes > limits.max_nodes {
            issues.insert(
                usize::from(depth > limits.max_depth),
                GpValidationIssue::NodeBudgetExceeded {
                    nodes,
                    max_nodes: limits.max_nodes,
                },
            );
        }
        GpValidationReport {
            depth,
            nodes,
            issues,
        }
    }

    /// Evaluate recursively using exact inputs indexed from zero. Callers that require
    /// size or arity checks must call `validate` separately.
    ///
    /// A proved zero divisor returns [`GpValidationIssue::DivisionByZero`].
    /// Other division failures retain the [`Problem`] in [`GpValidationIssue::DivisionFailed`].
    /// The divisor must be admitted even when the numerator is zero.
    pub fn eval(&self, inputs: &[Real]) -> Result<Real, GpValidationIssue> {
        self.eval_with(&|index| inputs.get(index).cloned())
    }

    /// Recursively evaluate both operands in order, reporting a missing input or failed scalar division.
    fn eval_with(&self, input: &impl Fn(usize) -> Option<Real>) -> Result<Real, GpValidationIssue> {
        match self {
            Self::Constant(value) => Ok((**value).clone()),
            Self::Input(index) => {
                input(*index).ok_or(GpValidationIssue::MissingInput { input: *index })
            }
            Self::Add(left, right) => Ok(left.eval_with(input)? + right.eval_with(input)?),
            Self::Sub(left, right) => Ok(left.eval_with(input)? - right.eval_with(input)?),
            Self::Mul(left, right) => Ok(left.eval_with(input)? * right.eval_with(input)?),
            Self::Div(left, right) => (left.eval_with(input)? / right.eval_with(input)?).map_err(
                |problem| match problem {
                    Problem::DivideByZero => GpValidationIssue::DivisionByZero,
                    other => GpValidationIssue::DivisionFailed(other),
                },
            ),
            Self::Neg(value) => Ok(-value.eval_with(input)?),
        }
    }

    /// Returns the expression depth. A leaf has depth 1.
    pub fn depth(&self) -> usize {
        match self {
            Self::Constant(_) | Self::Input(_) => 1,
            Self::Neg(value) => 1 + value.depth(),
            Self::Add(left, right)
            | Self::Sub(left, right)
            | Self::Mul(left, right)
            | Self::Div(left, right) => 1 + left.depth().max(right.depth()),
        }
    }

    /// Returns the expression node count.
    pub fn node_count(&self) -> usize {
        match self {
            Self::Constant(_) | Self::Input(_) => 1,
            Self::Neg(value) => 1 + value.node_count(),
            Self::Add(left, right)
            | Self::Sub(left, right)
            | Self::Mul(left, right)
            | Self::Div(left, right) => 1 + left.node_count() + right.node_count(),
        }
    }

    /// Visit the full tree to count nodes and depth and record arity and recognized zero-denominator issues.
    fn collect_validation_metrics(
        &self,
        arity: usize,
        issues: &mut Vec<GpValidationIssue>,
    ) -> (usize, usize) {
        match self {
            Self::Input(index) if *index >= arity => {
                issues.push(GpValidationIssue::InputOutOfBounds {
                    input: *index,
                    arity,
                });
            }
            Self::Div(_, right)
                if matches!(
                    right
                        .constant_value()
                        .map(|value| value.structural_facts().sign),
                    Some(Some(RealSign::Zero))
                ) =>
            {
                issues.push(GpValidationIssue::DivisionByZero);
            }
            _ => {}
        }
        match self {
            Self::Constant(_) | Self::Input(_) => (1, 1),
            Self::Neg(value) => {
                let (depth, nodes) = value.collect_validation_metrics(arity, issues);
                (1 + depth, 1 + nodes)
            }
            Self::Add(left, right)
            | Self::Sub(left, right)
            | Self::Mul(left, right)
            | Self::Div(left, right) => {
                let (left_depth, left_nodes) = left.collect_validation_metrics(arity, issues);
                let (right_depth, right_nodes) = right.collect_validation_metrics(arity, issues);
                (
                    1 + left_depth.max(right_depth),
                    1 + left_nodes + right_nodes,
                )
            }
        }
    }

    /// Fold an input-free subtree using exact scalar arithmetic. Inputs and failed divisions yield None.
    fn constant_value(&self) -> Option<Real> {
        match self {
            Self::Constant(value) => Some((**value).clone()),
            Self::Neg(value) => value.constant_value().map(|value| -value),
            Self::Add(left, right) => Some(left.constant_value()? + right.constant_value()?),
            Self::Sub(left, right) => Some(left.constant_value()? - right.constant_value()?),
            Self::Mul(left, right) => Some(left.constant_value()? * right.constant_value()?),
            Self::Div(left, right) => (left.constant_value()? / right.constant_value()?).ok(),
            Self::Input(_) => None,
        }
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
/// let expressions = [GpRealExpr::Input(0), GpRealExpr::Input(7)];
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
    expressions
        .iter()
        .map(|expression| expression.eval_with(&|index| inputs.get(&index).cloned()))
        .collect()
}
