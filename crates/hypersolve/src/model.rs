//! Ordered variables and symbolic residual rows shared by analysis, candidate replay and numerical proposals.

use hyperreal::Real;

use crate::analysis::ProblemAnalysis;
use crate::symbolic::{Expr, SymbolId};

/// Model-local identifier. Variables appended by the builder use their zero-based table index.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct VariableId(
    /// Numeric identity also used as the initial expression symbol.
    pub u32,
);

/// Exact current binding and solver metadata for one model variable.
#[derive(Clone, Debug)]
pub struct Variable {
    /// Model-local identity assigned when the variable is created.
    pub id: VariableId,
    /// Symbol bound to the current value when forming an evaluation context.
    pub symbol: SymbolId,
    /// Human-readable name retained for solver reports.
    pub name: String,
    /// Exact starting value, updated when the caller applies a solver step.
    pub value: Real,
    /// Caller-supplied scale metadata, initialized to one. Raw candidate replay reads the symbol binding directly.
    pub scale: Real,
    /// Requests that solver steps preserve the current value.
    pub fixed: bool,
    /// Optional inclusive lower bound for solver updates.
    pub lower: Option<Real>,
    /// Optional inclusive upper bound for solver updates.
    pub upper: Option<Real>,
}

impl Variable {
    /// Create an unfixed, unbounded variable with unit scale and the symbol numbered by `id`.
    pub fn new(id: VariableId, name: impl Into<String>, value: Real) -> Self {
        Self {
            id,
            symbol: SymbolId(id.0),
            name: name.into(),
            value,
            scale: Real::one(),
            fixed: false,
            lower: None,
            upper: None,
        }
    }

    /// Replace both bounds. Bounds are stored as supplied without ordering or checking the current value.
    pub fn with_bounds(mut self, lower: Option<Real>, upper: Option<Real>) -> Self {
        self.lower = lower;
        self.upper = upper;
        self
    }
}

/// Relation imposed on the sign of an active row’s unweighted residual at a candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConstraintKind {
    /// Require the raw residual to equal zero.
    Equality,
    /// Admit negative and zero residuals.
    LessOrEqual,
    /// Admit positive and zero residuals.
    GreaterOrEqual,
    /// Use the residual as a soft objective during proposal generation. Exact row replay checks equality to zero.
    Soft,
    /// The raw residual must be strictly positive. A certified zero violates
    /// this row. Numerical distance to the feasible set is only a proposal
    /// metric and can vanish on the excluded boundary.
    GreaterThan,
}

/// A named symbolic residual and its evaluation and proposal conventions.
#[derive(Clone, Debug)]
pub struct Constraint {
    /// Source label retained in row reports.
    pub name: String,
    /// Relation between the residual and zero.
    pub kind: ConstraintKind,
    /// Authoritative expression evaluated at the candidate bindings.
    pub residual: Expr,
    /// Multiplier applied to the proposal residual after its sign convention. Exact certification checks the raw relation.
    pub weight: Real,
    /// Include this row in candidate replay and solver work. Inactive rows retain their source indices in analysis.
    pub active: bool,
}

impl Constraint {
    /// Construct an active equality with unit weight.
    pub fn equality(name: impl Into<String>, residual: Expr) -> Self {
        Self {
            name: name.into(),
            kind: ConstraintKind::Equality,
            residual,
            weight: Real::one(),
            active: true,
        }
    }
}

/// Source tables for exact problem analysis. The default problem has zero variables and zero rows.
#[derive(Clone, Debug, Default)]
pub struct Problem {
    /// Variables in binding and Jacobian-column order.
    pub variables: Vec<Variable>,
    /// Rows in source order, including inactive constraints.
    pub constraints: Vec<Constraint>,
}

impl Problem {
    /// Returns structural forms for repeated exact replay and solver work.
    ///
    /// Borrows the source and builds structural facts, Jacobian sparsity and available
    /// polynomial forms. Reuse this analysis when replaying multiple candidate bindings.
    #[inline]
    pub fn analyze(&self) -> ProblemAnalysis<'_> {
        ProblemAnalysis::new(self)
    }

    /// Append an unbounded variable and return its zero-based index as a 32-bit identifier.
    /// The index must fit in `u32` to identify the new variable uniquely.
    pub fn add_variable(&mut self, name: impl Into<String>, value: Real) -> VariableId {
        let id = VariableId(self.variables.len() as u32);
        self.variables.push(Variable::new(id, name, value));
        id
    }

    /// Append the supplied row in source order. Expression evaluation and sign decisions occur during replay.
    pub fn add_constraint(&mut self, constraint: Constraint) {
        self.constraints.push(constraint);
    }
}
