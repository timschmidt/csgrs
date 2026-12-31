//! Solver expressions with explicit symbol bindings, structural degree analysis and formal differentiation.
//!
//! Tree operations recurse over owned operands. Analysis and simplification have no caller-supplied
//! depth or work bound. Evaluation delegates scalar arithmetic and its errors to Hyperreal.

use std::collections::{BTreeSet, HashMap};
use std::ops::{Add, Div, Mul, Neg, Sub};

use hyperreal::{Problem as HyperProblem, Rational, Real, SymbolicDependencyMask};

/// Stable identifier for a solve variable.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SymbolId(
    /// Binding-table key within the problem or expression program.
    pub u32,
);

/// Metadata attached to a symbolic variable reference.
#[derive(Clone, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SymbolRef {
    /// Key used to look up the bound value and identify differentiation variables.
    pub id: SymbolId,
    /// Optional label carried into diagnostics. Different labels can refer to the same binding.
    pub name: Option<String>,
}

impl SymbolRef {
    /// Associate a binding key with an optional diagnostic label.
    pub fn new(id: SymbolId, name: Option<String>) -> Self {
        Self { id, name }
    }
}

/// Conservative degree classification for a solver expression.
///
/// The classification describes the expression on its domain. Addition takes the larger degree,
/// multiplication adds degrees, and neither cancels terms. Positive powers multiply the degree.
/// The stored degree saturates at `u32::MAX`. Check [`ExprFacts::dependencies`] for symbols
/// needed to evaluate a guarded constant such as `x^0`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExprDegree {
    /// The value is structurally constant wherever the expression is defined.
    Constant,
    /// The expression is structurally polynomial in solver variables.
    Polynomial(
        /// Structural degree estimate after saturation at the largest representable value.
        u32,
    ),
    /// The tree contains a variable-dependent operation outside the structural polynomial rules.
    NonPolynomial,
}

impl ExprDegree {
    /// Returns whether this expression is structurally affine or constant.
    pub const fn is_affine_or_constant(self) -> bool {
        matches!(self, Self::Constant | Self::Polynomial(0 | 1))
    }

    /// Returns whether this expression is structurally polynomial.
    pub const fn is_polynomial(self) -> bool {
        matches!(self, Self::Constant | Self::Polynomial(_))
    }
}

/// Conservative structural facts for a solver expression.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExprFacts {
    /// Solver variables referenced by the expression.
    pub dependencies: BTreeSet<SymbolId>,
    /// Degree class on the expression’s domain, before algebraic cancellation.
    pub degree: ExprDegree,
    /// Coarse symbolic families present in embedded [`Real`] constants.
    pub real_symbolic_dependencies: SymbolicDependencyMask,
}

impl ExprFacts {
    /// Returns whether the expression has no solver-variable dependencies.
    pub fn is_constant(&self) -> bool {
        self.dependencies.is_empty()
    }

    /// Returns whether the expression is structurally affine in solver
    /// variables.
    pub fn is_affine(&self) -> bool {
        !self.is_constant() && self.degree == ExprDegree::Polynomial(1)
    }
}

/// An owned expression evaluated with exact scalar values bound by [`SymbolId`].
///
/// Arithmetic operators construct nodes. [`Self::simplify`] applies local identities and folds
/// constants. [`Self::eval_real`] evaluates the resulting tree with the supplied bindings.
/// Derived equality compares the node structure, including labels on symbol occurrences.
/// Two differently labeled occurrences of the same ID read the same binding.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{Expr, ExprDegree, SymbolId};
/// use std::collections::HashMap;
///
/// let id = SymbolId(3);
/// let source = Expr::symbol(id, "radius").powi(0);
/// let facts = source.structural_facts();
/// assert_eq!(facts.degree, ExprDegree::Constant);
/// assert!(facts.dependencies.contains(&id));
/// assert_eq!(source.eval_real(&HashMap::from([(id, Real::from(2))])).unwrap(), Real::one());
/// assert!(source.eval_real(&HashMap::from([(id, Real::zero())])).is_err());
/// ```
#[derive(Clone, Debug, PartialEq)]
pub enum Expr {
    /// A scalar leaf that retains its Hyperreal representation.
    Constant(
        /// Value returned independently of the binding table.
        Real,
    ),
    /// An occurrence of a solver variable.
    Symbol(
        /// Binding key and optional diagnostic label for this occurrence.
        SymbolRef,
    ),
    /// Sum of two evaluated operands.
    Add(
        /// Left summand.
        Box<Expr>,
        /// Right summand.
        Box<Expr>,
    ),
    /// Difference in the recorded operand order.
    Sub(
        /// Minuend.
        Box<Expr>,
        /// Subtrahend.
        Box<Expr>,
    ),
    /// Product of two evaluated operands.
    Mul(
        /// Left factor.
        Box<Expr>,
        /// Right factor.
        Box<Expr>,
    ),
    /// Quotient on the domain where the denominator is nonzero.
    Div(
        /// Numerator.
        Box<Expr>,
        /// Denominator whose zero excludes the binding.
        Box<Expr>,
    ),
    /// Additive inverse.
    Neg(
        /// Operand whose sign is reversed.
        Box<Expr>,
    ),
    /// Integer power with the scalar convention that zero to the zeroth power is undefined.
    PowI(
        /// Base, required to be nonzero for nonpositive exponents.
        Box<Expr>,
        /// Signed exponent retained at its full 64-bit width.
        i64,
    ),
    /// Principal square root.
    Sqrt(
        /// Radicand, required to be nonnegative.
        Box<Expr>,
    ),
    /// Sine of a real angle.
    Sin(
        /// Angle in radians.
        Box<Expr>,
    ),
    /// Cosine of a real angle.
    Cos(
        /// Angle in radians.
        Box<Expr>,
    ),
    /// Natural logarithm.
    Ln(
        /// Strictly positive argument.
        Box<Expr>,
    ),
    /// Base-ten logarithm.
    Log10(
        /// Strictly positive argument.
        Box<Expr>,
    ),
    /// Principal inverse sine, in radians.
    Asin(
        /// Argument in the closed interval from −1 to 1.
        Box<Expr>,
    ),
    /// Principal inverse cosine, in radians.
    Acos(
        /// Argument in the closed interval from −1 to 1.
        Box<Expr>,
    ),
    /// Nonnegative inverse hyperbolic cosine.
    Acosh(
        /// Argument greater than or equal to one.
        Box<Expr>,
    ),
    /// Real inverse hyperbolic tangent.
    Atanh(
        /// Argument strictly between −1 and 1.
        Box<Expr>,
    ),
}

impl Expr {
    /// Embed a scalar with its exact representation as a constant leaf.
    pub fn real(value: Real) -> Self {
        Self::Constant(value)
    }

    /// Embed a signed 64-bit integer as an exact rational.
    pub fn int(value: i64) -> Self {
        Self::Constant(Real::new(Rational::new(value)))
    }

    /// Construct the rational zero leaf used in residuals and derivatives.
    pub fn zero() -> Self {
        Self::int(0)
    }

    /// Construct a named occurrence whose evaluation looks up `id`.
    pub fn symbol(id: SymbolId, name: impl Into<String>) -> Self {
        Self::Symbol(SymbolRef::new(id, Some(name.into())))
    }

    /// Construct an occurrence with a binding key and no diagnostic label.
    pub fn anonymous_symbol(id: SymbolId) -> Self {
        Self::Symbol(SymbolRef::new(id, None))
    }

    /// Raise the expression to a signed integer power. Evaluation checks the base for nonpositive exponents.
    pub fn powi(self, exponent: i64) -> Self {
        Self::PowI(Box::new(self), exponent)
    }

    /// Construct the principal square root, defined for nonnegative bindings of the operand.
    pub fn sqrt(self) -> Self {
        Self::Sqrt(Box::new(self))
    }

    /// Take the sine with the operand interpreted in radians.
    pub fn sin(self) -> Self {
        Self::Sin(Box::new(self))
    }

    /// Take the cosine with the operand interpreted in radians.
    pub fn cos(self) -> Self {
        Self::Cos(Box::new(self))
    }

    /// Construct the natural logarithm on the positive real axis.
    pub fn ln(self) -> Self {
        Self::Ln(Box::new(self))
    }

    /// Construct the base-ten logarithm on the positive real axis.
    pub fn log10(self) -> Self {
        Self::Log10(Box::new(self))
    }

    /// Construct the principal inverse sine on the closed interval from −1 to 1.
    pub fn asin(self) -> Self {
        Self::Asin(Box::new(self))
    }

    /// Construct the principal inverse cosine on the closed interval from −1 to 1.
    pub fn acos(self) -> Self {
        Self::Acos(Box::new(self))
    }

    /// Construct the nonnegative inverse hyperbolic cosine on arguments at least one.
    pub fn acosh(self) -> Self {
        Self::Acosh(Box::new(self))
    }

    /// Construct the real inverse hyperbolic tangent on the open interval from −1 to 1.
    pub fn atanh(self) -> Self {
        Self::Atanh(Box::new(self))
    }

    /// Collect distinct symbol keys in sorted order, including occurrences used only by a domain guard.
    pub fn dependencies(&self) -> BTreeSet<SymbolId> {
        let mut deps = BTreeSet::new();
        self.visit_leaves(
            &mut |id| {
                deps.insert(id);
            },
            &mut |_| {},
        );
        deps
    }

    /// Returns conservative structural facts for this expression.
    ///
    /// The facts are intended for solver dispatch and Jacobian sparsity:
    /// residual blocks can detect constants, affine rows, polynomial rows, and
    /// non-polynomial rows before asking for dense f64 estimates. Embedded
    /// `Real` constants contribute only their public symbolic dependency mask,
    /// preserving `hyperreal`'s scalar abstraction boundary.
    pub fn structural_facts(&self) -> ExprFacts {
        let mut dependencies = BTreeSet::new();
        let mut real_symbolic_dependencies = SymbolicDependencyMask::NONE;
        let degree = self.collect_facts(&mut dependencies, &mut real_symbolic_dependencies);
        ExprFacts {
            dependencies,
            degree,
            real_symbolic_dependencies,
        }
    }

    /// Visit each occurrence in evaluation order, including both operands of
    /// a product and terms that can cancel during coefficient extraction.
    /// The walk borrows the tree and uses stack space proportional to depth.
    pub(crate) fn visit_leaves(
        &self,
        symbol: &mut impl FnMut(SymbolId),
        constant: &mut impl FnMut(&Real),
    ) {
        match self {
            Self::Constant(value) => constant(value),
            Self::Symbol(reference) => symbol(reference.id),
            Self::Add(left, right)
            | Self::Sub(left, right)
            | Self::Mul(left, right)
            | Self::Div(left, right) => {
                left.visit_leaves(symbol, constant);
                right.visit_leaves(symbol, constant);
            }
            Self::Neg(value)
            | Self::PowI(value, _)
            | Self::Sqrt(value)
            | Self::Sin(value)
            | Self::Cos(value)
            | Self::Ln(value)
            | Self::Log10(value)
            | Self::Asin(value)
            | Self::Acos(value)
            | Self::Acosh(value)
            | Self::Atanh(value) => value.visit_leaves(symbol, constant),
        }
    }

    /// Accumulate symbol IDs and the dependency masks of scalar leaves while classifying each enclosing operation.
    fn collect_facts(
        &self,
        deps: &mut BTreeSet<SymbolId>,
        real_dependencies: &mut SymbolicDependencyMask,
    ) -> ExprDegree {
        match self {
            Self::Constant(value) => {
                *real_dependencies =
                    real_dependencies.union(value.detailed_facts().symbolic.dependencies);
                ExprDegree::Constant
            }
            Self::Symbol(symbol) => {
                deps.insert(symbol.id);
                ExprDegree::Polynomial(1)
            }
            Self::Add(left, right) | Self::Sub(left, right) => merge_additive_degrees(
                left.collect_facts(deps, real_dependencies),
                right.collect_facts(deps, real_dependencies),
            ),
            Self::Mul(left, right) => merge_multiplicative_degrees(
                left.collect_facts(deps, real_dependencies),
                right.collect_facts(deps, real_dependencies),
            ),
            Self::Div(left, right) => {
                let left_degree = left.collect_facts(deps, real_dependencies);
                let right_degree = right.collect_facts(deps, real_dependencies);
                match (left_degree, right_degree) {
                    (degree, ExprDegree::Constant) => degree,
                    (ExprDegree::Constant, ExprDegree::Polynomial(_)) => ExprDegree::NonPolynomial,
                    (ExprDegree::Polynomial(_), ExprDegree::Polynomial(_))
                    | (ExprDegree::NonPolynomial, _)
                    | (_, ExprDegree::NonPolynomial) => ExprDegree::NonPolynomial,
                }
            }
            Self::Neg(value) => value.collect_facts(deps, real_dependencies),
            Self::PowI(value, exponent) => {
                let degree = value.collect_facts(deps, real_dependencies);
                pow_degree(degree, *exponent)
            }
            Self::Sqrt(value)
            | Self::Sin(value)
            | Self::Cos(value)
            | Self::Ln(value)
            | Self::Log10(value)
            | Self::Asin(value)
            | Self::Acos(value)
            | Self::Acosh(value)
            | Self::Atanh(value) => match value.collect_facts(deps, real_dependencies) {
                ExprDegree::Constant => ExprDegree::Constant,
                ExprDegree::Polynomial(_) | ExprDegree::NonPolynomial => ExprDegree::NonPolynomial,
            },
        }
    }

    /// Evaluate recursively with `bindings` keyed by symbol ID. Binary operands are evaluated left to right.
    /// A missing binding retains its reference. Fallible scalar operations propagate the Hyperreal cause.
    pub fn eval_real(&self, bindings: &HashMap<SymbolId, Real>) -> Result<Real, ExprEvalError> {
        match self {
            Self::Constant(value) => Ok(value.clone()),
            Self::Symbol(symbol) => bindings
                .get(&symbol.id)
                .cloned()
                .ok_or(ExprEvalError::UnboundSymbol(symbol.clone())),
            Self::Add(left, right) => Ok(left.eval_real(bindings)? + right.eval_real(bindings)?),
            Self::Sub(left, right) => Ok(left.eval_real(bindings)? - right.eval_real(bindings)?),
            Self::Mul(left, right) => Ok(left.eval_real(bindings)? * right.eval_real(bindings)?),
            Self::Div(left, right) => (left.eval_real(bindings)? / right.eval_real(bindings)?)
                .map_err(ExprEvalError::Hyperreal),
            Self::Neg(value) => Ok(-value.eval_real(bindings)?),
            Self::PowI(value, exponent) => value
                .eval_real(bindings)?
                .powi((*exponent).into())
                .map_err(ExprEvalError::Hyperreal),
            Self::Sqrt(value) => value
                .eval_real(bindings)?
                .sqrt()
                .map_err(ExprEvalError::Hyperreal),
            Self::Sin(value) => Ok(value.eval_real(bindings)?.sin()),
            Self::Cos(value) => Ok(value.eval_real(bindings)?.cos()),
            Self::Ln(value) => value
                .eval_real(bindings)?
                .ln()
                .map_err(ExprEvalError::Hyperreal),
            Self::Log10(value) => value
                .eval_real(bindings)?
                .log10()
                .map_err(ExprEvalError::Hyperreal),
            Self::Asin(value) => value
                .eval_real(bindings)?
                .asin()
                .map_err(ExprEvalError::Hyperreal),
            Self::Acos(value) => value
                .eval_real(bindings)?
                .acos()
                .map_err(ExprEvalError::Hyperreal),
            Self::Acosh(value) => value
                .eval_real(bindings)?
                .acosh()
                .map_err(ExprEvalError::Hyperreal),
            Self::Atanh(value) => value
                .eval_real(bindings)?
                .atanh()
                .map_err(ExprEvalError::Hyperreal),
        }
    }

    /// Fold scalar constants and local identities from the leaves upward. A failed scalar fold leaves the
    /// operation in the tree for later replay. An annihilating zero may remove variables that only
    /// occur in a factor built from operations defined on all real inputs.
    pub fn simplify(self) -> Self {
        match self {
            Self::Add(left, right) => simplify_add(left.simplify(), right.simplify(), |a, b| a + b),
            Self::Sub(left, right) => simplify_sub(left.simplify(), right.simplify(), |a, b| a - b),
            Self::Mul(left, right) => simplify_mul(left.simplify(), right.simplify(), |a, b| a * b),
            Self::Div(left, right) => simplify_div(left.simplify(), right.simplify()),
            Self::Neg(value) => simplify_neg(value.simplify()),
            Self::PowI(value, exponent) => simplify_powi(value.simplify(), exponent),
            Self::Sqrt(value) => simplify_sqrt(value.simplify()),
            Self::Sin(value) => simplify_sin(value.simplify()),
            Self::Cos(value) => simplify_cos(value.simplify()),
            Self::Ln(value) => simplify_ln(value.simplify()),
            Self::Log10(value) => simplify_log10(value.simplify()),
            Self::Asin(value) => simplify_asin(value.simplify()),
            Self::Acos(value) => simplify_acos(value.simplify()),
            Self::Acosh(value) => simplify_acosh(value.simplify()),
            Self::Atanh(value) => simplify_atanh(value.simplify()),
            value => value,
        }
    }

    /// Build a formal partial derivative with respect to the supplied symbol.
    /// Evaluate it on the differentiable domain of the original expression.
    /// The resulting tree alone need not encode that domain. For example, the
    /// derivative of a logarithm can evaluate at a negative argument.
    /// Negative powers at the minimum stored exponent retain the nonzero-base
    /// guard through division. Traversal is recursive and can grow the tree.
    pub fn derivative(&self, symbol: SymbolId) -> Self {
        match self {
            Self::Constant(_) => Self::zero(),
            Self::Symbol(reference) if reference.id == symbol => Self::int(1),
            Self::Symbol(_) => Self::zero(),
            Self::Add(left, right) => {
                left.derivative(symbol).simplify() + right.derivative(symbol).simplify()
            }
            Self::Sub(left, right) => {
                left.derivative(symbol).simplify() - right.derivative(symbol).simplify()
            }
            Self::Mul(left, right) => {
                ((*left.clone()) * right.derivative(symbol))
                    + (left.derivative(symbol) * (*right.clone()))
            }
            Self::Div(left, right) => {
                let numerator = (left.derivative(symbol) * (*right.clone()))
                    - ((*left.clone()) * right.derivative(symbol));
                let denominator = (*right.clone()).powi(2);
                numerator / denominator
            }
            Self::Neg(value) => -value.derivative(symbol),
            Self::PowI(value, exponent) => {
                if *exponent == 0 {
                    Self::zero()
                } else if *exponent == 1 {
                    // x^0 excludes zero in the scalar grammar. Retain the
                    // base's domain checks without inventing that exclusion.
                    Self::zero() * (*value.clone()) + value.derivative(symbol)
                } else if *exponent == i64::MIN {
                    // The derivative exponent is below this node's storage range.
                    // x^n / x retains the original negative power's x != 0 domain.
                    Self::int(*exponent)
                        * ((*value.clone()).powi(*exponent) / (*value.clone()))
                        * value.derivative(symbol)
                } else {
                    Self::int(*exponent)
                        * (*value.clone()).powi(*exponent - 1)
                        * value.derivative(symbol)
                }
            }
            Self::Sqrt(value) => {
                value.derivative(symbol) / (Self::int(2) * (*value.clone()).sqrt())
            }
            Self::Sin(value) => value.derivative(symbol) * (*value.clone()).cos(),
            Self::Cos(value) => -(value.derivative(symbol) * (*value.clone()).sin()),
            Self::Ln(value) => value.derivative(symbol) / (*value.clone()),
            Self::Log10(value) => {
                let ln_10 = Real::new(Rational::new(10))
                    .ln()
                    .expect("ln(10) is in domain");
                value.derivative(symbol) / ((*value.clone()) * Self::real(ln_10))
            }
            Self::Asin(value) => {
                value.derivative(symbol) / (Self::int(1) - (*value.clone()).powi(2)).sqrt()
            }
            Self::Acos(value) => {
                -(value.derivative(symbol) / (Self::int(1) - (*value.clone()).powi(2)).sqrt())
            }
            Self::Acosh(value) => {
                value.derivative(symbol)
                    / (((*value.clone()) - Self::int(1)).sqrt()
                        * ((*value.clone()) + Self::int(1)).sqrt())
            }
            Self::Atanh(value) => {
                value.derivative(symbol) / (Self::int(1) - (*value.clone()).powi(2))
            }
        }
        .simplify()
    }
}

/// Use the larger polynomial degree for a sum or difference before cancellation.
fn merge_additive_degrees(left: ExprDegree, right: ExprDegree) -> ExprDegree {
    match (left, right) {
        (ExprDegree::NonPolynomial, _) | (_, ExprDegree::NonPolynomial) => {
            ExprDegree::NonPolynomial
        }
        (ExprDegree::Constant, degree) | (degree, ExprDegree::Constant) => degree,
        (ExprDegree::Polynomial(left), ExprDegree::Polynomial(right)) => {
            ExprDegree::Polynomial(left.max(right))
        }
    }
}

/// Add polynomial degrees with saturation. A non-polynomial operand propagates its classification.
fn merge_multiplicative_degrees(left: ExprDegree, right: ExprDegree) -> ExprDegree {
    match (left, right) {
        (ExprDegree::NonPolynomial, _) | (_, ExprDegree::NonPolynomial) => {
            ExprDegree::NonPolynomial
        }
        (ExprDegree::Constant, ExprDegree::Constant) => ExprDegree::Constant,
        (ExprDegree::Constant, degree) | (degree, ExprDegree::Constant) => degree,
        (ExprDegree::Polynomial(left), ExprDegree::Polynomial(right)) => {
            ExprDegree::Polynomial(left.saturating_add(right))
        }
    }
}

/// Classify integer powers on their defined domain, capping positive polynomial degrees at `u32::MAX`.
fn pow_degree(value: ExprDegree, exponent: i64) -> ExprDegree {
    match (value, exponent) {
        (_, 0) => ExprDegree::Constant,
        (ExprDegree::Constant, _) => ExprDegree::Constant,
        (ExprDegree::Polynomial(degree), exponent) if exponent > 0 => ExprDegree::Polynomial(
            degree.saturating_mul(u32::try_from(exponent).unwrap_or(u32::MAX)),
        ),
        (ExprDegree::Polynomial(_), _) | (ExprDegree::NonPolynomial, _) => {
            ExprDegree::NonPolynomial
        }
    }
}

/// Failure to evaluate an expression or an extracted residual at the supplied bindings.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExprEvalError {
    /// A symbol lookup failed during evaluation.
    UnboundSymbol(
        /// Original occurrence, including its diagnostic label when supplied.
        SymbolRef,
    ),
    /// The number of variables supplied for affine replay differs from the stored coefficient count.
    ResidualShapeMismatch {
        /// Number of coefficients in the extracted residual.
        expected_coefficients: usize,
        /// Length of the variable slice supplied by the caller.
        actual_variables: usize,
    },
    /// The underlying scalar operation failed during evaluation.
    Hyperreal(
        /// Original domain, arithmetic or resource failure from Hyperreal.
        HyperProblem,
    ),
}

impl std::fmt::Display for ExprEvalError {
    /// Display the failed operation and its diagnostic payload.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Debug::fmt(self, f)
    }
}

impl std::error::Error for ExprEvalError {
    /// Expose the underlying scalar failure when present.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Hyperreal(source) => Some(source),
            Self::UnboundSymbol(_) | Self::ResidualShapeMismatch { .. } => None,
        }
    }
}

impl Add for Expr {
    /// Owned expression representing the sum.
    type Output = Self;

    /// Construct an [`Expr::Add`] node for subsequent binding and evaluation.
    fn add(self, rhs: Self) -> Self::Output {
        Self::Add(Box::new(self), Box::new(rhs))
    }
}

impl Sub for Expr {
    /// Owned expression representing the ordered difference.
    type Output = Self;

    /// Construct an [`Expr::Sub`] node for subsequent binding and evaluation.
    fn sub(self, rhs: Self) -> Self::Output {
        Self::Sub(Box::new(self), Box::new(rhs))
    }
}

impl Mul for Expr {
    /// Owned expression representing the product.
    type Output = Self;

    /// Construct an [`Expr::Mul`] node for subsequent binding and evaluation.
    fn mul(self, rhs: Self) -> Self::Output {
        Self::Mul(Box::new(self), Box::new(rhs))
    }
}

impl Div for Expr {
    /// Owned expression representing the quotient.
    type Output = Self;

    /// Construct an [`Expr::Div`] node for subsequent binding and evaluation.
    fn div(self, rhs: Self) -> Self::Output {
        Self::Div(Box::new(self), Box::new(rhs))
    }
}

impl Neg for Expr {
    /// Owned expression representing the negation.
    type Output = Self;

    /// Construct an [`Expr::Neg`] node for subsequent binding and evaluation.
    fn neg(self) -> Self::Output {
        Self::Neg(Box::new(self))
    }
}

/// Scalar leaves and domain checks needed by both symbolic trees and
/// borrowed derivative rules. Other nodes stay with their owning grammar.
pub(crate) trait Operand: Sized {
    /// Borrow an exact scalar only for a literal leaf.
    fn literal(&self) -> Option<&Real>;
    /// Keep all guards when multiplication by zero would remove a subtree.
    fn can_discard(&self) -> bool;
    /// Embed a scalar result of an exact fold.
    fn scalar(value: Real) -> Self;
}
impl Operand for Expr {
    /// Constant expressions alone expose a scalar without evaluation.
    fn literal(&self) -> Option<&Real> {
        if let Self::Constant(value) = self {
            Some(value)
        } else {
            None
        }
    }
    /// Structural proof of totality on real bindings.
    fn can_discard(&self) -> bool {
        has_no_domain_obligations(self)
    }
    /// Store the exact folded value as a leaf.
    fn scalar(value: Real) -> Self {
        Self::Constant(value)
    }
}

/// Remove additive zeros or fold two scalar leaves before building a sum.
pub(crate) fn simplify_add<T: Operand>(left: T, right: T, build: impl FnOnce(T, T) -> T) -> T {
    match (left.literal(), right.literal()) {
        (_, Some(value)) if *value == Real::zero() => left,
        (Some(value), _) if *value == Real::zero() => right,
        (Some(a), Some(b)) => T::scalar(a + b),
        _ => build(left, right),
    }
}

/// Drop a zero subtrahend or subtract two literal leaves in operand order.
pub(crate) fn simplify_sub<T: Operand>(left: T, right: T, build: impl FnOnce(T, T) -> T) -> T {
    match (left.literal(), right.literal()) {
        (_, Some(value)) if *value == Real::zero() => left,
        (Some(a), Some(b)) => T::scalar(a - b),
        _ => build(left, right),
    }
}

/// Drop a zero product only when the other factor has no domain obligations.
/// Preserve the original right-before-left zero and unit checks.
pub(crate) fn simplify_mul<T: Operand>(left: T, right: T, build: impl FnOnce(T, T) -> T) -> T {
    match (left.literal(), right.literal()) {
        (_, Some(value)) if *value == Real::zero() && left.can_discard() => {
            T::scalar(Real::new(Rational::new(0)))
        }
        (Some(value), _) if *value == Real::zero() && right.can_discard() => {
            T::scalar(Real::new(Rational::new(0)))
        }
        (_, Some(value)) if *value == Real::one() => left,
        (Some(value), _) if *value == Real::one() => right,
        (Some(a), Some(b)) => T::scalar(a * b),
        _ => build(left, right),
    }
}

/// Recognize expressions defined for all real bindings of their symbols. This permits discarding a factor multiplied by zero.
fn has_no_domain_obligations(value: &Expr) -> bool {
    match value {
        Expr::Constant(_) | Expr::Symbol(_) => true,
        Expr::Add(left, right) | Expr::Sub(left, right) | Expr::Mul(left, right) => {
            has_no_domain_obligations(left) && has_no_domain_obligations(right)
        }
        Expr::Neg(value) | Expr::Sin(value) | Expr::Cos(value) => has_no_domain_obligations(value),
        Expr::Div(_, _)
        | Expr::PowI(_, i64::MIN..=0)
        | Expr::Sqrt(_)
        | Expr::Ln(_)
        | Expr::Log10(_)
        | Expr::Asin(_)
        | Expr::Acos(_)
        | Expr::Acosh(_)
        | Expr::Atanh(_) => false,
        Expr::PowI(value, 1..) => has_no_domain_obligations(value),
    }
}

/// Remove a unit denominator or fold a defined constant quotient, retaining both operands if scalar division fails.
fn simplify_div(left: Expr, right: Expr) -> Expr {
    match (left, right) {
        (left, Expr::Constant(value)) if value == Real::one() => left,
        (Expr::Constant(left), Expr::Constant(right)) => match left.clone() / right.clone() {
            Ok(value) => Expr::Constant(value),
            Err(_) => Expr::Div(
                Box::new(Expr::Constant(left)),
                Box::new(Expr::Constant(right)),
            ),
        },
        (left, right) => Expr::Div(Box::new(left), Box::new(right)),
    }
}

/// Negate a constant or unwrap a double negative.
fn simplify_neg(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => Expr::Constant(-value),
        Expr::Neg(value) => *value,
        value => Expr::Neg(Box::new(value)),
    }
}

/// Remove an identity power and fold a constant power when the scalar operation succeeds.
fn simplify_powi(value: Expr, exponent: i64) -> Expr {
    match (value, exponent) {
        (value, 1) => value,
        (Expr::Constant(value), exponent) => match value.clone().powi(exponent.into()) {
            Ok(result) => Expr::Constant(result),
            Err(_) => Expr::PowI(Box::new(Expr::Constant(value)), exponent),
        },
        (value, exponent) => Expr::PowI(Box::new(value), exponent),
    }
}

/// Fold a constant root when Hyperreal accepts the radicand. Preserve the original node on failure.
fn simplify_sqrt(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().sqrt() {
            Ok(sqrt) => Expr::Constant(sqrt),
            Err(_) => Expr::Sqrt(Box::new(Expr::Constant(value))),
        },
        value => Expr::Sqrt(Box::new(value)),
    }
}

/// Evaluate the sine of a scalar leaf in Hyperreal, retaining symbolic or computable values.
fn simplify_sin(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => Expr::Constant(value.sin()),
        value => Expr::Sin(Box::new(value)),
    }
}

/// Simplify exact cosine endpoints through `hyperreal`.
fn simplify_cos(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => Expr::Constant(value.cos()),
        value => Expr::Cos(Box::new(value)),
    }
}

/// Simplify exact natural-logarithm endpoints without hiding invalid domains.
fn simplify_ln(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().ln() {
            Ok(log) => Expr::Constant(log),
            Err(_) => Expr::Ln(Box::new(Expr::Constant(value))),
        },
        value => Expr::Ln(Box::new(value)),
    }
}

/// Simplify exact base-10 logarithm endpoints without hiding invalid domains.
fn simplify_log10(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().log10() {
            Ok(log) => Expr::Constant(log),
            Err(_) => Expr::Log10(Box::new(Expr::Constant(value))),
        },
        value => Expr::Log10(Box::new(value)),
    }
}

/// Simplify exact inverse-sine endpoints without hiding invalid domains.
fn simplify_asin(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().asin() {
            Ok(asin) => Expr::Constant(asin),
            Err(_) => Expr::Asin(Box::new(Expr::Constant(value))),
        },
        value => Expr::Asin(Box::new(value)),
    }
}

/// Simplify exact inverse-cosine endpoints without hiding invalid domains.
fn simplify_acos(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().acos() {
            Ok(acos) => Expr::Constant(acos),
            Err(_) => Expr::Acos(Box::new(Expr::Constant(value))),
        },
        value => Expr::Acos(Box::new(value)),
    }
}

/// Simplify exact inverse-hyperbolic-cosine endpoints without hiding invalid domains.
fn simplify_acosh(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().acosh() {
            Ok(acosh) => Expr::Constant(acosh),
            Err(_) => Expr::Acosh(Box::new(Expr::Constant(value))),
        },
        value => Expr::Acosh(Box::new(value)),
    }
}

/// Simplify exact inverse-hyperbolic-tangent endpoints without hiding invalid domains.
fn simplify_atanh(value: Expr) -> Expr {
    match value {
        Expr::Constant(value) => match value.clone().atanh() {
            Ok(atanh) => Expr::Constant(atanh),
            Err(_) => Expr::Atanh(Box::new(Expr::Constant(value))),
        },
        value => Expr::Atanh(Box::new(value)),
    }
}
