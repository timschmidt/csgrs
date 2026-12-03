//! Exact coefficient extraction and evaluation for polynomials of degree at most two.
//!
//! The univariate and multivariate collectors expand the supported expression grammar and
//! retain higher terms temporarily so exact cancellations can expose a quadratic result.
//! Extraction returns `None` when it cannot establish a form within its structural limits.

use std::collections::{BTreeMap, HashMap};

use hyperreal::{Real, RealExactSetFacts};

use crate::model::{Problem, Variable};
use crate::symbolic::{Expr, ExprEvalError, SymbolId, SymbolRef};

/// Maximum total degree of a higher term admitted during multiplication.
const MAX_CANCELLATION_DEGREE: usize = 64;
/// Maximum number of distinct higher monomials retained after a multivariate sum or during a product.
const MAX_CANCELLATION_TERMS: usize = 256;

/// One exact linear term retained in a multivariate quadratic row.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticLinearTerm {
    /// Solver symbol multiplied by this coefficient.
    pub symbol: SymbolId,
    /// Exact coefficient for `symbol`.
    pub coefficient: Real,
}

/// One exact quadratic term retained in a multivariate quadratic row.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticTerm {
    /// First solver symbol in canonical sorted order.
    pub first: SymbolId,
    /// Second solver symbol in canonical sorted order.
    pub second: SymbolId,
    /// Exact coefficient for `first * second`.
    pub coefficient: Real,
}

/// Exact coefficients for one degree-at-most-two residual.
///
/// Represents a constant plus linear terms and unordered pairs of variables with exact
/// coefficients. Direct evaluation requires only symbols present in the retained terms.
/// Candidate replay through [`crate::ProblemAnalysis`] also enforces source binding requirements.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticResidual {
    /// Scalar term independent of the variables.
    constant: Real,
    /// Linear terms ordered by symbol ID after structural zero removal.
    linear_terms: Vec<QuadraticLinearTerm>,
    /// Square and cross terms in lexicographic order of their sorted symbol pairs.
    quadratic_terms: Vec<QuadraticTerm>,
    /// Joint representation facts for the constant and retained coefficients.
    coefficient_exact: RealExactSetFacts,
}

impl QuadraticResidual {
    /// Extract a degree-at-most-two residual form from an expression.
    ///
    /// Returns `None` when the expression is not quadratic in the problem's
    /// variables or refers to a symbol outside the problem.
    /// Intermediate higher-degree cancellations are retained through degree
    /// 64. Multiplication checks the 256-higher-term cap as it accumulates products.
    /// Addition checks the merged sum. Terms whose scalar coefficients cannot be proved
    /// zero count toward the cap. Exceeding a limit declines extraction.
    pub fn from_expr(expression: &Expr, problem: &Problem) -> Option<Self> {
        let poly = collect_multivariate_quadratic(expression, problem)?;
        if !poly.is_higher_zero() {
            return None;
        }
        let mut constant = Real::zero();
        let mut linear_terms = Vec::new();
        let mut quadratic_terms = Vec::new();
        let mut coefficient_refs = Vec::new();

        for (symbols, coefficient) in poly.terms {
            if is_structural_zero(&coefficient) {
                continue;
            }
            match symbols.as_slice() {
                [] => constant = coefficient,
                [symbol] => linear_terms.push(QuadraticLinearTerm {
                    symbol: *symbol,
                    coefficient,
                }),
                [first, second] => quadratic_terms.push(QuadraticTerm {
                    first: *first,
                    second: *second,
                    coefficient,
                }),
                _ => return None,
            }
        }
        coefficient_refs.push(&constant);
        coefficient_refs.extend(linear_terms.iter().map(|term| &term.coefficient));
        coefficient_refs.extend(quadratic_terms.iter().map(|term| &term.coefficient));
        let coefficient_exact = Real::exact_set_facts(coefficient_refs);

        Some(Self {
            constant,
            linear_terms,
            quadratic_terms,
            coefficient_exact,
        })
    }

    /// Return the constant coefficient.
    pub fn constant(&self) -> &Real {
        &self.constant
    }

    /// Return exact retained linear terms.
    pub fn linear_terms(&self) -> &[QuadraticLinearTerm] {
        &self.linear_terms
    }

    /// Return exact retained quadratic and cross terms.
    pub fn quadratic_terms(&self) -> &[QuadraticTerm] {
        &self.quadratic_terms
    }

    /// Return exact-set facts for all retained coefficients.
    pub fn coefficient_exact(&self) -> RealExactSetFacts {
        self.coefficient_exact
    }

    /// Evaluate the collected coefficients. Each retained symbol must occur in both the
    /// variable table and the supplied bindings, or replay returns an unbound-symbol error.
    pub fn eval_real(
        &self,
        variables: &[Variable],
        bindings: &HashMap<SymbolId, Real>,
    ) -> Result<Real, ExprEvalError> {
        for term in &self.linear_terms {
            ensure_problem_symbol(variables, term.symbol)?;
        }
        for term in &self.quadratic_terms {
            ensure_problem_symbol(variables, term.first)?;
            ensure_problem_symbol(variables, term.second)?;
        }

        let mut value = self.constant.clone();
        for term in &self.linear_terms {
            let variable = bindings
                .get(&term.symbol)
                .ok_or_else(|| ExprEvalError::UnboundSymbol(SymbolRef::new(term.symbol, None)))?;
            value += term.coefficient.clone() * variable.clone();
        }
        for term in &self.quadratic_terms {
            let first = bindings
                .get(&term.first)
                .ok_or_else(|| ExprEvalError::UnboundSymbol(SymbolRef::new(term.first, None)))?;
            let second = bindings
                .get(&term.second)
                .ok_or_else(|| ExprEvalError::UnboundSymbol(SymbolRef::new(term.second, None)))?;
            value += term.coefficient.clone() * first.clone() * second.clone();
        }
        Ok(value)
    }
}

/// Exact coefficients for one univariate quadratic residual.
///
/// Stores `quadratic * x² + linear * x + constant` and retains the one source symbol
/// even if cancellation leaves a constant or the zero polynomial.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateQuadraticResidual {
    /// Symbol shared by all variable leaves admitted by extraction.
    symbol: SymbolId,
    /// Coefficient of the degree-zero term.
    constant: Real,
    /// Coefficient of the first power of the retained symbol.
    linear: Real,
    /// Coefficient of the square of the retained symbol.
    quadratic: Real,
    /// Joint scalar representation facts for the three coefficients.
    coefficient_exact: RealExactSetFacts,
}

impl UnivariateQuadraticResidual {
    /// Extract a univariate quadratic residual form from an expression.
    ///
    /// Requires exactly one source symbol declared by the problem. The resulting
    /// polynomial may have degree zero, one or two. Unsupported expressions return `None`.
    /// Intermediate higher-degree cancellations are retained through degree
    /// 64; exceeding this expansion limit returns `None`.
    pub fn from_expr(expression: &Expr, problem: &Problem) -> Option<Self> {
        let poly = collect_polynomial(expression)?;
        let symbol = poly.symbol?;
        if !problem
            .variables
            .iter()
            .any(|variable| variable.symbol == symbol)
        {
            return None;
        }
        if !poly.is_higher_zero() {
            return None;
        }
        let coefficient_exact =
            Real::exact_set_facts([&poly.constant, &poly.linear, &poly.quadratic]);
        Some(Self {
            symbol,
            constant: poly.constant,
            linear: poly.linear,
            quadratic: poly.quadratic,
            coefficient_exact,
        })
    }

    /// Return the solver symbol used by this polynomial row.
    pub const fn symbol(&self) -> SymbolId {
        self.symbol
    }

    /// Return the constant coefficient.
    pub fn constant(&self) -> &Real {
        &self.constant
    }

    /// Return the linear coefficient.
    pub fn linear(&self) -> &Real {
        &self.linear
    }

    /// Return the quadratic coefficient.
    pub fn quadratic(&self) -> &Real {
        &self.quadratic
    }

    /// Return exact-set facts for the three retained coefficients.
    pub fn coefficient_exact(&self) -> RealExactSetFacts {
        self.coefficient_exact
    }

    /// Evaluate all three terms using the retained symbol. It must occur in the supplied
    /// variable table and bindings even when its coefficients canceled to zero.
    pub fn eval_real(
        &self,
        variables: &[Variable],
        bindings: &HashMap<SymbolId, Real>,
    ) -> Result<Real, ExprEvalError> {
        if !variables
            .iter()
            .any(|variable| variable.symbol == self.symbol)
        {
            return Err(ExprEvalError::UnboundSymbol(SymbolRef::new(
                self.symbol,
                None,
            )));
        }
        let value = bindings
            .get(&self.symbol)
            .ok_or_else(|| ExprEvalError::UnboundSymbol(SymbolRef::new(self.symbol, None)))?;
        Ok(self.quadratic.clone() * value.clone() * value.clone()
            + self.linear.clone() * value.clone()
            + self.constant.clone())
    }
}

/// Accumulate dense low coefficients and a sparse tail for at most one distinct symbol.
#[derive(Clone, Debug)]
struct PolynomialAccumulator {
    /// Unique encountered symbol, retained through cancellation. Literal-only expressions have none.
    symbol: Option<SymbolId>,
    /// Coefficient at degree zero.
    constant: Real,
    /// Coefficient at degree one.
    linear: Real,
    /// Coefficient at degree two.
    quadratic: Real,
    /// Sorted degree–coefficient pairs for powers above two whose coefficients may be nonzero.
    higher: Vec<(usize, Real)>,
}

impl PolynomialAccumulator {
    /// Start from a scalar leaf without choosing a symbol.
    fn constant(value: Real) -> Self {
        Self {
            symbol: None,
            constant: value,
            linear: Real::zero(),
            quadratic: Real::zero(),
            higher: Vec::new(),
        }
    }

    /// Start from the degree-one monomial for this symbol.
    fn symbol(symbol: SymbolId) -> Self {
        Self {
            symbol: Some(symbol),
            constant: Real::zero(),
            linear: Real::one(),
            quadratic: Real::zero(),
            higher: Vec::new(),
        }
    }

    /// Scale all coefficients and prune higher terms that become structurally zero.
    fn scale(mut self, scale: Real) -> Self {
        self.constant *= scale.clone();
        self.linear *= scale.clone();
        self.quadratic *= scale.clone();
        self.higher.retain_mut(|(_, coefficient)| {
            *coefficient *= scale.clone();
            !is_structural_zero(coefficient)
        });
        self
    }

    /// Merge compatible symbols and add corresponding low and high coefficients.
    fn add(self, other: Self) -> Option<Self> {
        let symbol = merge_symbol(self.symbol, other.symbol)?;
        let mut higher = self.higher;
        for (degree, coefficient) in other.higher {
            add_univariate_coefficient(&mut higher, degree, coefficient);
        }
        Some(Self {
            symbol,
            constant: self.constant + other.constant,
            linear: self.linear + other.linear,
            quadratic: self.quadratic + other.quadratic,
            higher,
        })
    }

    /// Convolve low terms explicitly and accumulate products involving a higher term within the degree limit.
    fn multiply(self, other: Self) -> Option<Self> {
        let symbol = merge_symbol(self.symbol, other.symbol)?;
        let constant = self.constant.clone() * other.constant.clone();
        let linear = self.constant.clone() * other.linear.clone()
            + self.linear.clone() * other.constant.clone();
        let quadratic = self.constant.clone() * other.quadratic.clone()
            + self.linear.clone() * other.linear.clone()
            + self.quadratic.clone() * other.constant.clone();
        let mut higher = Vec::new();
        add_univariate_coefficient(
            &mut higher,
            3,
            self.linear.clone() * other.quadratic.clone()
                + self.quadratic.clone() * other.linear.clone(),
        );
        add_univariate_coefficient(
            &mut higher,
            4,
            self.quadratic.clone() * other.quadratic.clone(),
        );
        if !self.higher.is_empty() || !other.higher.is_empty() {
            multiply_higher_terms(&mut higher, &self, &other)?;
        }
        Some(Self {
            symbol,
            constant,
            linear,
            quadratic,
            higher,
        })
    }

    /// Return true when no higher coefficient survives structural zero filtering.
    fn is_higher_zero(&self) -> bool {
        self.higher.is_empty()
    }
}

/// Merge a contribution by degree in the sorted tail, omitting proved zeros and removing exact cancellations.
fn add_univariate_coefficient(terms: &mut Vec<(usize, Real)>, degree: usize, coefficient: Real) {
    if is_structural_zero(&coefficient) {
        return;
    }
    match terms.binary_search_by_key(&degree, |(degree, _)| *degree) {
        Ok(index) => {
            terms[index].1 += coefficient;
            if is_structural_zero(&terms[index].1) {
                terms.remove(index);
            }
        }
        Err(index) => terms.insert(index, (degree, coefficient)),
    }
}

/// Merge a coefficient at its sorted monomial key, dropping terms proved to vanish.
fn add_coefficient(
    terms: &mut BTreeMap<Vec<SymbolId>, Real>,
    key: Vec<SymbolId>,
    coefficient: Real,
) {
    use std::collections::btree_map::Entry;
    if is_structural_zero(&coefficient) {
        return;
    }
    match terms.entry(key) {
        Entry::Vacant(entry) => {
            entry.insert(coefficient);
        }
        Entry::Occupied(mut entry) => {
            *entry.get_mut() += coefficient;
            if is_structural_zero(entry.get()) {
                entry.remove();
            }
        }
    }
}

/// Convolve the high tail of each factor with the other factor’s low terms and include each high–high pair once.
#[cold]
fn multiply_higher_terms(
    higher: &mut Vec<(usize, Real)>,
    left: &PolynomialAccumulator,
    right: &PolynomialAccumulator,
) -> Option<()> {
    let left_low = [&left.constant, &left.linear, &left.quadratic];
    let right_low = [&right.constant, &right.linear, &right.quadratic];
    let mut accumulate = |degree: usize, first: &Real, second: &Real| {
        if is_structural_zero(first) || is_structural_zero(second) {
            return Some(());
        }
        if degree > MAX_CANCELLATION_DEGREE {
            return None;
        }
        add_univariate_coefficient(higher, degree, first.clone() * second.clone());
        Some(())
    };
    for (degree, coefficient) in &left.higher {
        for (offset, low) in right_low.iter().enumerate() {
            accumulate(degree + offset, coefficient, low)?;
        }
        for (other_degree, other_coefficient) in &right.higher {
            accumulate(degree + other_degree, coefficient, other_coefficient)?;
        }
    }
    for (degree, coefficient) in &right.higher {
        for (offset, low) in left_low.iter().enumerate() {
            accumulate(degree + offset, low, coefficient)?;
        }
    }
    Some(())
}

/// Collect single-symbol arithmetic with constant divisors and first or second powers. Other powers and analytic nodes decline extraction.
fn collect_polynomial(expression: &Expr) -> Option<PolynomialAccumulator> {
    match expression {
        Expr::Constant(value) => Some(PolynomialAccumulator::constant(value.clone())),
        Expr::Symbol(symbol) => Some(PolynomialAccumulator::symbol(symbol.id)),
        Expr::Add(left, right) => collect_polynomial(left)?.add(collect_polynomial(right)?),
        Expr::Sub(left, right) => {
            collect_polynomial(left)?.add(collect_polynomial(right)?.scale(-Real::one()))
        }
        Expr::Neg(value) => Some(collect_polynomial(value)?.scale(-Real::one())),
        Expr::Mul(left, right) => collect_polynomial(left)?.multiply(collect_polynomial(right)?),
        Expr::Div(left, right) => {
            let denominator = constant_value(right)?;
            let reciprocal = (Real::one() / denominator).ok()?;
            Some(collect_polynomial(left)?.scale(reciprocal))
        }
        // Constant nonzero bases are folded by `Expr::simplify`. A remaining
        // zero exponent still carries the `base != 0` domain obligation and
        // therefore cannot be replaced by a total polynomial constant.
        Expr::PowI(_, 0) => None,
        Expr::PowI(value, 1) => collect_polynomial(value),
        Expr::PowI(value, 2) => {
            let value = collect_polynomial(value)?;
            value.clone().multiply(value)
        }
        Expr::PowI(_, _)
        | Expr::Sqrt(_)
        | Expr::Sin(_)
        | Expr::Cos(_)
        | Expr::Ln(_)
        | Expr::Log10(_)
        | Expr::Asin(_)
        | Expr::Acos(_)
        | Expr::Acosh(_)
        | Expr::Atanh(_) => None,
    }
}

/// Accept zero or one distinct symbol identity across both operands, preserving it if present.
fn merge_symbol(left: Option<SymbolId>, right: Option<SymbolId>) -> Option<Option<SymbolId>> {
    match (left, right) {
        (None, None) => Some(None),
        (Some(symbol), None) | (None, Some(symbol)) => Some(Some(symbol)),
        (Some(left), Some(right)) if left == right => Some(Some(left)),
        (Some(_), Some(_)) => None,
    }
}

/// Evaluate a symbol-free candidate denominator and decline extraction on a scalar error.
fn constant_value(expression: &Expr) -> Option<Real> {
    let facts = expression.structural_facts();
    if !facts.dependencies.is_empty() {
        return None;
    }
    expression.eval_real(&HashMap::new()).ok()
}

/// Accumulate exact monomial coefficients keyed by sorted symbol occurrences, including repeated factors.
#[derive(Clone, Debug)]
struct MultivariateQuadraticAccumulator {
    /// Monomial coefficients in lexicographic order. The empty key denotes the constant.
    terms: BTreeMap<Vec<SymbolId>, Real>,
}

impl MultivariateQuadraticAccumulator {
    /// Construct a single constant term at the empty key.
    fn constant(value: Real) -> Self {
        let mut terms = BTreeMap::new();
        terms.insert(Vec::new(), value);
        Self { terms }
    }

    /// Construct a unit coefficient for a single model symbol.
    fn symbol(symbol: SymbolId) -> Self {
        let mut terms = BTreeMap::new();
        terms.insert(vec![symbol], Real::one());
        Self { terms }
    }

    /// Multiply every coefficient and remove proved zeros.
    fn scale(mut self, scale: Real) -> Self {
        self.terms.retain(|_, coefficient| {
            *coefficient *= scale.clone();
            !is_structural_zero(coefficient)
        });
        self
    }

    /// Merge equal monomials and check the higher-term count of the resulting sum.
    fn add(mut self, other: Self) -> Option<Self> {
        for (symbols, coefficient) in other.terms {
            add_coefficient(&mut self.terms, symbols, coefficient);
        }
        self.within_cancellation_limit().then_some(self)
    }

    /// Form all retained term pairs, sort their factors, combine like terms and enforce both cancellation limits.
    fn multiply(self, other: Self) -> Option<Self> {
        let mut result = Self {
            terms: BTreeMap::new(),
        };
        let mut higher_count = 0;
        for (left_symbols, left_coefficient) in self.terms {
            if is_structural_zero(&left_coefficient) {
                continue;
            }
            for (right_symbols, right_coefficient) in &other.terms {
                if is_structural_zero(right_coefficient) {
                    continue;
                }
                if left_symbols.len() + right_symbols.len() > MAX_CANCELLATION_DEGREE {
                    return None;
                }
                let mut symbols = left_symbols.clone();
                symbols.extend(right_symbols.iter().copied());
                symbols.sort();
                let coefficient = left_coefficient.clone() * right_coefficient.clone();
                let higher = symbols.len() > 2;
                let before = result.terms.len();
                add_coefficient(&mut result.terms, symbols, coefficient);
                if higher {
                    higher_count = higher_count + result.terms.len() - before;
                    if higher_count > MAX_CANCELLATION_TERMS {
                        return None;
                    }
                }
            }
        }
        Some(result)
    }

    /// Check that every retained key contains at most two symbol occurrences.
    fn is_higher_zero(&self) -> bool {
        self.terms.keys().all(|symbols| symbols.len() <= 2)
    }

    /// Check the number of distinct retained monomials of degree above two.
    fn within_cancellation_limit(&self) -> bool {
        self.terms
            .keys()
            .filter(|symbols| symbols.len() > 2)
            .count()
            <= MAX_CANCELLATION_TERMS
    }
}

/// Resolve every symbol against the model while collecting products, sums, first or second powers, and quotients by invertible constants.
fn collect_multivariate_quadratic(
    expression: &Expr,
    problem: &Problem,
) -> Option<MultivariateQuadraticAccumulator> {
    match expression {
        Expr::Constant(value) => Some(MultivariateQuadraticAccumulator::constant(value.clone())),
        Expr::Symbol(symbol) => problem
            .variables
            .iter()
            .any(|variable| variable.symbol == symbol.id)
            .then(|| MultivariateQuadraticAccumulator::symbol(symbol.id)),
        Expr::Add(left, right) => collect_multivariate_quadratic(left, problem)?
            .add(collect_multivariate_quadratic(right, problem)?),
        Expr::Sub(left, right) => collect_multivariate_quadratic(left, problem)?
            .add(collect_multivariate_quadratic(right, problem)?.scale(-Real::one())),
        Expr::Neg(value) => {
            Some(collect_multivariate_quadratic(value, problem)?.scale(-Real::one()))
        }
        Expr::Mul(left, right) => collect_multivariate_quadratic(left, problem)?
            .multiply(collect_multivariate_quadratic(right, problem)?),
        Expr::Div(left, right) => {
            let denominator = constant_value(right)?;
            let reciprocal = (Real::one() / denominator).ok()?;
            Some(collect_multivariate_quadratic(left, problem)?.scale(reciprocal))
        }
        // See the univariate collector above: retaining `x^0` is necessary to
        // preserve the undefined `0^0` case.
        Expr::PowI(_, 0) => None,
        Expr::PowI(value, 1) => collect_multivariate_quadratic(value, problem),
        Expr::PowI(value, 2) => {
            let value = collect_multivariate_quadratic(value, problem)?;
            value.clone().multiply(value)
        }
        Expr::PowI(_, _)
        | Expr::Sqrt(_)
        | Expr::Sin(_)
        | Expr::Cos(_)
        | Expr::Ln(_)
        | Expr::Log10(_)
        | Expr::Asin(_)
        | Expr::Acos(_)
        | Expr::Acosh(_)
        | Expr::Atanh(_) => None,
    }
}

/// Require the supplied symbol to appear in the variable table before coefficient replay.
fn ensure_problem_symbol(variables: &[Variable], symbol: SymbolId) -> Result<(), ExprEvalError> {
    if variables.iter().any(|variable| variable.symbol == symbol) {
        Ok(())
    } else {
        Err(ExprEvalError::UnboundSymbol(SymbolRef::new(symbol, None)))
    }
}

/// Accept a cheap zero proof or consult structural facts when zero status is unresolved. Unknown coefficients remain in the expansion.
fn is_structural_zero(value: &Real) -> bool {
    match value.zero_status() {
        hyperreal::ZeroKnowledge::Zero => true,
        hyperreal::ZeroKnowledge::NonZero => false,
        // Preserve any additional exact-rational normalization available to
        // structural_facts without collecting magnitude facts in the common
        // rational and named-symbolic cases.
        hyperreal::ZeroKnowledge::Unknown => matches!(
            value.structural_facts().zero,
            hyperreal::ZeroKnowledge::Zero
        ),
    }
}
