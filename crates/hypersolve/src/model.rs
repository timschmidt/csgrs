//! Ordered variables and symbolic residual rows shared by analysis, candidate replay and numerical proposals.

use hyperreal::{Real, RealSign};

use crate::analysis::ProblemAnalysis;
use crate::symbolic::{Expr, SymbolId};

/// Table whose proposed length exceeds the host length or 32-bit handle space.
///
/// Capacity checks concern insertion-order identifiers only. Vector allocation,
/// heap limits and the validity of hand-authored references are separate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HandleCapacityError {
    /// A generic solver variable would lack a distinct table index and expression symbol.
    Variables,
    /// A sketch parameter would lack a distinct handle for its solver binding.
    Parameters,
    /// A sketch entity would lack a distinct handle for its definition.
    Entities,
    /// A sketch constraint would lack a distinct handle for row attribution.
    Constraints,
}

impl std::fmt::Display for HandleCapacityError {
    /// Identify the table whose proposed growth cannot be represented.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let table = match self {
            Self::Variables => "variable",
            Self::Parameters => "sketch parameter",
            Self::Entities => "sketch entity",
            Self::Constraints => "sketch constraint",
        };
        write!(f, "{table} table exceeds handle capacity")
    }
}

impl std::error::Error for HandleCapacityError {}

impl HandleCapacityError {
    /// Convert an actual or prospective table index without truncating its high bits.
    pub(crate) fn index(self, index: usize) -> Result<u32, Self> {
        u32::try_from(index).map_err(|_| self)
    }

    /// Check the resulting length and highest occupied index without allocating.
    pub(crate) fn check_growth(self, len: usize, additional: usize) -> Result<(), Self> {
        let end = len.checked_add(additional).ok_or(self)?;
        if let Some(last) = end.checked_sub(1) {
            self.index(last)?;
        }
        Ok(())
    }
}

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

impl ConstraintKind {
    /// Test a certified sign of the raw, unweighted residual against this relation.
    /// Exact replay of a soft objective checks equality to zero.
    pub(crate) const fn accepts_sign(self, sign: RealSign) -> bool {
        match self {
            Self::Equality | Self::Soft => matches!(sign, RealSign::Zero),
            Self::LessOrEqual => !matches!(sign, RealSign::Positive),
            Self::GreaterOrEqual => !matches!(sign, RealSign::Negative),
            Self::GreaterThan => matches!(sign, RealSign::Positive),
        }
    }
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
    /// This method uses ordinary allocating collections. To recover from a
    /// refused analysis table, use `ProblemAnalysis::try_from(&problem)`.
    #[inline]
    pub fn analyze(&self) -> ProblemAnalysis<'_> {
        ProblemAnalysis::new(self)
    }

    /// Check whether appending `additional` variables would fit the table length and identifier width.
    /// This reads the current length without reserving storage or inspecting existing bindings.
    pub fn check_variable_capacity(&self, additional: usize) -> Result<(), HandleCapacityError> {
        HandleCapacityError::Variables.check_growth(self.variables.len(), additional)
    }

    /// Append an unbounded variable and return its zero-based index as a 32-bit identifier.
    ///
    /// # Panics
    ///
    /// Panics before insertion if the next index exceeds `u32::MAX`. Use
    /// [`Self::check_variable_capacity`] to admit an input-dependent number of variables.
    pub fn add_variable(&mut self, name: impl Into<String>, value: Real) -> VariableId {
        let id = VariableId(
            HandleCapacityError::Variables
                .index(self.variables.len())
                .expect("variable handle space exhausted"),
        );
        self.variables.push(Variable::new(id, name, value));
        id
    }

    /// Append the supplied row in source order. Expression evaluation and sign decisions occur during replay.
    pub fn add_constraint(&mut self, constraint: Constraint) {
        self.constraints.push(constraint);
    }
}

/// Synthetic table lengths exercise boundaries that would require billions of stored variables.
#[cfg(test)]
mod tests {
    use super::HandleCapacityError;

    /// Exercise the exact narrowing and length checks used by insertion without allocating the table.
    #[test]
    fn handle_indices_include_the_last_u32_and_never_wrap() {
        for table in [
            HandleCapacityError::Variables,
            HandleCapacityError::Parameters,
            HandleCapacityError::Entities,
            HandleCapacityError::Constraints,
        ] {
            let last = u32::MAX as usize;
            assert_eq!(table.index(last), Ok(u32::MAX));
            assert_eq!(table.check_growth(last - 1, 1), Ok(()));
            assert_eq!(table.check_growth(usize::MAX, 1), Err(table));
            if let Some(full) = last.checked_add(1) {
                assert_eq!(table.check_growth(last - 1, 2), Ok(()));
                assert_eq!(table.check_growth(last - 1, 3), Err(table));
                assert_eq!(table.check_growth(full, 0), Ok(()));
                assert_eq!(table.check_growth(full, 1), Err(table));
                assert_eq!(table.index(full), Err(table));
            } else {
                assert_eq!(table.check_growth(last, 1), Err(table));
            }
        }
    }
}
