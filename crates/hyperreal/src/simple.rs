//! Feature-gated prefix-expression syntax with exact scalar leaves and retained Real
//! evaluation.
//!
//! This is a fixed expression grammar, not a general Lisp interpreter: no assignment,
//! user-defined operators, quoting, comments or lexical scopes are introduced. Literal
//! text is normalized and parsed by Rational, never through a primitive float. Nested
//! expressions retain operator/operand structure; evaluation delegates mathematics,
//! domain decisions and resource limitations to Rational and Real.
//!
//! Parsing and evaluation are separate: parsing accepts wrong operator arity and
//! unbound names; evaluate checks them when their paths are reached. The parser uses
//! static text errors, sometimes with an additional stderr diagnostic, while evaluation
//! returns Problem. Neither API has a recursion, input-length, total-work or memory
//! budget. Large nested inputs and exact powers can grow stack/storage without a typed
//! parser-resource outcome. Retained exact meaning is not a universal completion claim.
//!
//! Only ASCII space and tab are separators. Simple::parse consumes one expression from
//! a stream; FromStr requires that the remaining characters are only space/tab. Neither
//! skips leading whitespace. The calculator trims its input separately. Symbol spelling,
//! operator aliases and numeric token boundaries follow the scanners below, not a
//! conventional S-expression tokenizer. Display assertions in these examples concern
//! formatted output, not exact interchange or a proof of every numerical digit.
//!
//! # Examples
//!
//! Basic arithmetic:
//!
//! ```
//! # use hyperreal::Simple;
//! use std::collections::HashMap;
//! let expr: Simple = "(+ 1 2 3)".parse().unwrap();
//! let result = expr.evaluate(&HashMap::new()).unwrap();
//! assert_eq!(result.to_string(), "6");
//! ```
//!
//! Nested expressions:
//!
//! ```
//! # use hyperreal::Simple;
//! use std::collections::HashMap;
//! let expr: Simple = "(* (+ 1 2) (- 5 3))".parse().unwrap();
//! let result = expr.evaluate(&HashMap::new()).unwrap();
//! assert_eq!(result.to_string(), "6");
//! ```
//!
//! Mathematical constants and functions:
//!
//! ```
//! # use hyperreal::Simple;
//! use std::collections::HashMap;
//! let expr: Simple = "(√ (+ pi pi))".parse().unwrap();
//! let result = expr.evaluate(&HashMap::new()).unwrap();
//! assert_eq!(format!("{result:.4e}"), "2.5066e0");
//! ```

use crate::{Problem, Rational, Real};
use num::ToPrimitive;
use std::collections::HashMap;
use std::iter::Peekable;
use std::str::Chars;

/// Caller-supplied exact values indexed by case-sensitive symbol spelling.
/// Evaluation borrows this table without inserting answers; built-in pi, tau and e take
/// precedence. The calculator owns its separate last/#n history convention.
type Symbols = HashMap<String, Real>;

/// Closed dispatch vocabulary for parsed scalar operations.
/// Variants determine operand layout and the Real/Rational entry point; they contain no
/// values, arity proof or domain certificate. Spelling aliases sometimes share a tag,
/// while separate normal-distribution tags preserve their named delegation routes.
/// Clone copies the tag, Debug prints it and PartialEq compares tags only. Individual
/// operations retain the callee's domain, uncertainty and resource restrictions.
#[derive(Clone, Debug, PartialEq)]
enum Operator {
    /// `+`: sum any number of operands, with zero as the empty result.
    Plus,
    /// `-`: negate one operand or subtract subsequent operands left to right; empty is an
    /// arity error.
    Minus,
    /// `*`: multiply any number of operands, with one as the empty result.
    Star,
    /// `/`: reciprocate one operand or divide left to right; empty is an arity error and
    /// zero divisors fail.
    Slash,
    /// `sqrt` or `√`: one real principal square root; the scalar owner checks the radicand.
    Sqrt,
    /// `sqrt1pm1 x`: evaluate `sqrt(1+x)-1` through the cancellation-aware scalar
    /// primitive.
    Sqrt1pm1,
    /// `sqrt1m1 x`: evaluate `sqrt(1-x)-1` through the scalar primitive.
    Sqrt1m1,
    /// `floor_certified x`: obtain a proved floor integer and wrap it as Real; unresolved
    /// decisions propagate.
    FloorCertified,
    /// `ceil_certified x`: obtain a proved ceiling integer and wrap it as Real.
    CeilCertified,
    /// `round_certified x`: nearest integer with half ties away from zero, using the
    /// checked scalar operation.
    RoundCertified,
    /// `trunc_certified x`: checked integer truncation toward zero, returned as Real.
    TruncCertified,
    /// `fract_certified x`: checked fractional remainder `x-trunc(x)`.
    FractCertified,
    /// `rem_euclid_certified x modulus`: checked nonnegative Euclidean remainder for an
    /// admitted positive modulus.
    RemEuclidCertified,
    /// `cbrt x`: real cube root, including negative arguments admitted by Real.
    Cbrt,
    /// `root_n x n`: evaluate x, then admit n as exact u64 and narrow to u32; zero degree
    /// fails in Real.
    RootN,
    /// `exp x`: natural exponential through Real::exp.
    Exp,
    /// `exp2 x`: base-two exponential through Real::exp2.
    Exp2,
    /// `exp10 x`: base-ten exponential through Real::exp10.
    Exp10,
    /// `log10 x`: checked base-ten logarithm.
    Log10,
    /// `log2 x`: checked base-two logarithm.
    Log2,
    /// `ln x`: checked natural logarithm.
    Ln,
    /// `ln_1p x` or `log1p x`: checked `ln(1+x)` through the stable scalar entry point.
    Ln1p,
    /// `ln_1m x` or `log1m x`: checked `ln(1-x)` through the stable scalar entry point.
    Ln1m,
    /// `expm1 x`: `exp(x)-1` retaining the scalar primitive's cancellation handling.
    Expm1,
    /// `softplus x`: checked `ln(1+exp(x))`.
    Softplus,
    /// `logaddexp a b`: checked `ln(exp(a)+exp(b))` in that operand order.
    Logaddexp,
    /// `logsubexp a b`: checked `ln(exp(a)-exp(b))`, subject to the positive-difference
    /// domain.
    Logsubexp,
    /// `logit p`: checked `ln(p/(1-p))`.
    Logit,
    /// `sigmoid x`: checked logistic function `1/(1+exp(-x))`.
    Sigmoid,
    /// `cos x`: cosine of a radian argument.
    Cos,
    /// `sin x`: sine of a radian argument.
    Sin,
    /// `tan x`: checked tangent of a radian argument; pole decisions belong to Real.
    Tan,
    /// `sin_pi x`: sine of pi times x, preserving the specialized scalar route.
    SinPi,
    /// `cos_pi x`: cosine of pi times x.
    CosPi,
    /// `tan_pi x`: checked tangent of pi times x.
    TanPi,
    /// `sinc x`: `sin(x)/x` with the admitted removable value one at zero.
    Sinc,
    /// `sinc_pi x`: `sin(pi*x)/(pi*x)` with the admitted removable value one at zero.
    SincPi,
    /// `cosc x`: `(1-cos(x))/x^2` with the admitted removable value one half at zero.
    Cosc,
    /// `mul_add a b c`: exact scalar composition `a*b+c`; this is not a float FMA contract.
    MulAdd,
    /// `sum_products a b ...`: sum adjacent operand-pair products; even arity including
    /// zero is admitted.
    SumProducts,
    /// `diff_of_products a b c d`: exact scalar composition `a*b-c*d`.
    DiffOfProducts,
    /// `eval_poly x c0 ...`: polynomial in x with at least one coefficient, ordered by
    /// ascending degree.
    EvalPoly,
    /// `eval_rational_poly x n ...`: x, exact usize numerator count, then numerator and
    /// denominator coefficients in ascending degree.
    /// Requires at least four operands and a nonempty denominator slice; n may be zero.
    EvalRationalPoly,
    /// `hypot_minus x y`: checked `sqrt(x^2+y^2)-x` through the stable scalar primitive.
    HypotMinus,
    /// `hypot2 x y`: checked two-coordinate Euclidean norm.
    Hypot2,
    /// `hypot3 x y z`: checked three-coordinate Euclidean norm.
    Hypot3,
    /// `erf x`: error function through Real::erf.
    Erf,
    /// `erfc x`: complementary error function through Real::erfc.
    Erfc,
    /// `erfcx x`: checked scaled complementary error function `exp(x^2)*erfc(x)`.
    Erfcx,
    /// `dnorm x`: standard-normal density under the scalar kernel's supported domain/work
    /// guards.
    Dnorm,
    /// `pnorm x`: standard-normal lower-tail probability under the scalar kernel's guards.
    Pnorm,
    /// `normal_sf x`: standard-normal upper-tail probability through that named Real
    /// method.
    NormalSf,
    /// `pnorm_upper x`: standard-normal upper tail through the pnorm_upper alias.
    PnormUpper,
    /// `normal_interval lo hi`: standard-normal probability between ordered finite bounds.
    NormalInterval,
    /// `pnorm_diff lo hi`: interval probability through Real::pnorm_diff.
    PnormDiff,
    /// `log_pnorm x`: natural logarithm of the standard-normal lower tail.
    LogPnorm,
    /// `log_normal_sf x`: natural logarithm of the standard-normal upper tail.
    LogNormalSf,
    /// `log_dnorm x`: natural logarithm of the standard-normal density.
    LogDnorm,
    /// `erfinv x`: checked inverse error function on its admitted finite-real domain.
    Erfinv,
    /// `erfcinv x`: checked inverse complementary error function.
    Erfcinv,
    /// `qnorm p`: checked standard-normal lower-tail quantile.
    Qnorm,
    /// `qnorm_upper p`: checked standard-normal upper-tail quantile.
    QnormUpper,
    /// `normal_pdf x mean sigma`: density with a scalar-validated positive standard
    /// deviation.
    NormalPdf,
    /// `normal_cdf x mean sigma`: lower-tail probability after scalar standardization.
    NormalCdf,
    /// `normal_survival x mean sigma`: upper-tail probability after scalar standardization.
    NormalSurvival,
    /// `normal_quantile p mean sigma`: lower-tail quantile with an admitted probability and
    /// positive sigma.
    NormalQuantile,
    /// `normal_hazard x`: standard-normal density divided by upper-tail probability.
    NormalHazard,
    /// `normal_log_hazard x`: natural logarithm of the standard-normal hazard.
    NormalLogHazard,
    /// `normal_mills x`: upper-tail probability divided by standard-normal density.
    NormalMills,
    /// `normal_inverse_mills x`: standard-normal density divided by lower-tail probability.
    NormalInverseMills,
    /// `hermite_probabilists n x`: probabilists' Hermite polynomial He_n(x); admit exact
    /// usize n before evaluating x.
    HermiteProbabilists,
    /// `dnorm_derivative n x`: nth derivative of standard-normal density; admit exact usize
    /// n first.
    DnormDerivative,
    /// `gaussian_derivative n x`: alias of the standard-normal density derivative, with
    /// exact usize n first.
    GaussianDerivative,
    /// `standard_normal_moment n`: raw standard-normal moment for an admitted exact usize
    /// order.
    StandardNormalMoment,
    /// `normal_interval_moment lo hi n`: raw unnormalized standard-normal interval moment;
    /// admit order after both bounds.
    NormalIntervalMoment,
    /// `truncated_normal_mean lo hi`: conditional standard-normal mean on the admitted
    /// interval.
    TruncatedNormalMean,
    /// `truncated_normal_variance lo hi`: conditional standard-normal variance on the
    /// admitted interval.
    TruncatedNormalVariance,
    /// `gamma x`: gamma through the scalar kernel's supported integer/half-integer
    /// specialization, not a general argument promise.
    Gamma,
    /// `lgamma x`: natural logarithm of absolute gamma within that scalar specialization.
    Lgamma,
    /// `beta a b`: beta through Real::beta and its supported gamma/integer paths.
    Beta,
    /// `ln_beta a b` or `lbeta a b`: natural logarithm of beta through Real::ln_beta.
    LnBeta,
    /// `regularized_beta a b x`: lower regularized incomplete beta with scalar-admitted
    /// parameters.
    RegularizedBeta,
    /// `regularized_beta_q a b x`: complementary regularized incomplete beta with
    /// scalar-admitted parameters.
    RegularizedBetaQ,
    /// `regularized_gamma_p a x`: lower regularized incomplete gamma under the scalar
    /// support envelope.
    RegularizedGammaP,
    /// `regularized_gamma_q a x`: upper regularized incomplete gamma under the scalar
    /// support envelope.
    RegularizedGammaQ,
    /// `chi_square_cdf x k`: chi-square lower tail; admit exact u64 degrees of freedom
    /// after evaluating x.
    ChiSquareCdf,
    /// `chi_square_sf x k`: chi-square upper tail; admit exact u64 degrees of freedom after
    /// evaluating x.
    ChiSquareSf,
    /// `acos x`: checked principal inverse cosine in radians.
    Acos,
    /// `asin x`: checked principal inverse sine in radians.
    Asin,
    /// `atan x`: checked principal inverse tangent in radians.
    Atan,
    /// `acosh x`: checked real inverse hyperbolic cosine.
    Acosh,
    /// `asinh x`: checked real inverse hyperbolic sine.
    Asinh,
    /// `atanh x`: checked inverse hyperbolic tangent; recognized endpoints +/-1 return
    /// Infinity.
    Atanh,
    /// `pow base exponent` or `^`: try rational integer exponentiation before the general
    /// Real power route.
    Pow,
    /// `pow_rational base exponent`: require a rational-fast-path exponent before
    /// evaluating the base.
    PowRational,
}

/// One retained leaf or nested expression, without source positions or original spelling.
/// Clone recursively copies owned strings/trees and clones shared rational storage.
/// Derived equality compares variants and their contents, not evaluated Real values.
#[derive(Clone, Debug, PartialEq)]
enum Operand {
    /// An exact parsed scalar leaf after separator normalization.
    Literal(
        /// Exact value, with authored grouping and numeric spelling discarded.
        Rational,
    ),
    /// An unresolved case-sensitive name, looked up at evaluation time.
    Symbol(
        /// Owned scanner spelling; no symbol-table binding or value is captured.
        String,
    ),
    /// A recursively parsed expression evaluated against the same borrowed names.
    SubExpression(
        /// Owned subtree; parsing does not establish arity or mathematical domain.
        Simple,
    ),
}

/// Resolve retained operands through general or rational-only evaluation without changing
/// the tree.
impl Operand {
    /// Obtain an exact Real by cloning a literal, resolving a name or recursively
    /// evaluating.
    /// Missing names and nested failures propagate; evaluation can allocate/refine through
    /// the scalar owner, with no independent budget or cached subtree result here.
    pub fn value(&self, names: &Symbols) -> Result<Real, Problem> {
        match self {
            Operand::Literal(n) => Ok(Real::new(n.clone())),
            Operand::Symbol(s) => Simple::lookup(s, names),
            Operand::SubExpression(xpr) => xpr.evaluate(names),
        }
    }

    /// Try the restricted rational route: literal clone, exact stored symbol or arithmetic
    /// subtree.
    /// None means unavailable to this route, including a missing symbol; it does not prove
    /// irrationality or validity. Nested arithmetic failures remain typed. This differs
    /// from value, which diagnoses a missing name as NotFound.
    fn exact_value(&self, names: &Symbols) -> Result<Option<Rational>, Problem> {
        match self {
            Operand::Literal(n) => Ok(Some(n.clone())),
            Operand::Symbol(s) => Ok(Simple::lookup_exact(s, names)),
            Operand::SubExpression(xpr) => xpr.evaluate_exact(names),
        }
    }

    /// Borrow only an authored literal leaf; do not resolve names or evaluate
    /// subexpressions.
    fn literal(&self) -> Option<&Rational> {
        match self {
            Operand::Literal(n) => Some(n),
            _ => None,
        }
    }

    /// Cheap syntax-only permission to attempt rational folding, not a value/domain proof.
    /// Literals pass, pi/e fail, other symbols (including tau and missing names) pass;
    /// subexpressions delegate recursively. The exact lookup later rejects tau too.
    fn could_be_exact(&self) -> bool {
        match self {
            Operand::Literal(_) => true,
            Operand::Symbol(s) => s != "pi" && s != "e",
            Operand::SubExpression(xpr) => xpr.could_evaluate_exact(),
        }
    }
}

/// Owned prefix-expression tree with exact Rational leaves and deferred symbol resolution.
///
/// Parse with FromStr for a complete input, or Simple::parse for a stream prefix.
/// Successful parsing checks syntax only; evaluate owns arity checks and delegates
/// mathematical operations to the scalar types. No source positions, original number
/// spelling, symbol bindings, evaluation cache or certainty receipt is stored here.
/// Clone copies the owned tree/strings while cloning rational handles. Debug exposes
/// internal tags and values; PartialEq compares tree contents, so distinct expressions
/// with equal evaluated values need not compare equal. Debug is not a replay grammar.
///
/// ```rust
/// # use hyperreal::Simple;
/// let expression: Simple = "(+ 1 4)".parse().unwrap();
/// assert_eq!(format!("{:?}", expression), "Simple { op: Plus, operands: [Literal(Rational { sign: Plus, numerator: 1, denominator: 1 }), Literal(Rational { sign: Plus, numerator: 4, denominator: 1 })] }");
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Simple {
    /// Selected dispatch tag; it carries no evidence that the operand count or values are
    /// admitted.
    op: Operator,
    /// Source-ordered owned operands. General evaluation and rational probes may traverse
    /// them separately.
    operands: Vec<Operand>,
}

/// Collapse selected numeric-parser categories into static user text.
/// DivideByZero, NotFound and ParseError have dedicated messages; every other category
/// also prints its Debug spelling to stderr, then returns a generic message. The typed
/// cause and location are lost; stderr write failure retains ordinary panic behavior.
fn parse_problem(problem: Problem) -> &'static str {
    use Problem::*;
    match problem {
        DivideByZero => "Attempting to divide by zero",
        NotFound => "Symbol not found",
        ParseError => "Unable to parse number",
        _ => {
            eprintln!("Specifically the problem is {problem:?}");
            "Some unknown problem during parsing"
        }
    }
}

/// Evaluate the fixed operator vocabulary and scan its stream grammar.
/// Private helpers share the same scalar authority; none adds an independent resource
/// policy.
impl Simple {
    /// Resolve pi, tau and e before consulting the caller table; clone the selected Real.
    /// Built-ins cannot be shadowed. Other absent names return NotFound; no bindings are
    /// inserted.
    fn lookup(name: &str, names: &Symbols) -> Result<Real, Problem> {
        match name {
            "pi" => Ok(Real::pi()),
            "tau" => Ok(Real::tau()),
            "e" => Ok(Real::e()),
            _ => names.get(name).cloned().ok_or(Problem::NotFound),
        }
    }

    /// Read only a symbol's currently exposed exact rational form.
    /// Built-ins always return None, even if shadowed in the table; an absent or
    /// nonrational
    /// entry also returns None. This helper performs no general evaluation/nonrationality
    /// proof.
    fn lookup_exact(name: &str, names: &Symbols) -> Option<Rational> {
        match name {
            "pi" | "tau" | "e" => None,
            _ => names.get(name).and_then(Real::exact_rational),
        }
    }

    /// Require the indexed operand's restricted rational evaluation to yield a nonnegative
    /// usize integer.
    /// Callers must establish index validity first; get(index).unwrap() otherwise panics.
    /// Unavailable rational form, fractional/negative values and width overflow map to
    /// NotANumber, including missing symbols; nested evaluation errors propagate
    /// separately.
    fn exact_usize_operand(&self, index: usize, names: &Symbols) -> Result<usize, Problem> {
        let Some(exact) = self.operands.get(index).unwrap().exact_value(names)? else {
            return Err(Problem::NotANumber);
        };
        let Some(integer) = exact.to_big_integer() else {
            return Err(Problem::NotANumber);
        };
        integer.to_usize().ok_or(Problem::NotANumber)
    }

    /// Require the indexed operand's restricted rational evaluation to yield a nonnegative
    /// u64 integer.
    /// The caller must prove the index exists. Missing rational form, fractional/negative
    /// values or width overflow return NotANumber; nested arithmetic failures propagate.
    /// Some callers impose additional nonzero or u32-width constraints afterward.
    fn exact_u64_operand(&self, index: usize, names: &Symbols) -> Result<u64, Problem> {
        let Some(exact) = self.operands.get(index).unwrap().exact_value(names)? else {
            return Err(Problem::NotANumber);
        };
        let Some(integer) = exact.to_big_integer() else {
            return Err(Problem::NotANumber);
        };
        integer.to_u64().ok_or(Problem::NotANumber)
    }

    /// Try exact rational evaluation only for `+`, `-`, `*`, `/` and integer powers.
    /// Operands are visited in source order until failure or unavailable rational form;
    /// the latter returns Ok(None) without visiting later operands. Other operators return
    /// Ok(None) without checking arity. Empty `+`/`*` yield zero/one, empty -/division
    /// fail,
    /// and zero divisors are rejected before the Rational division operator. A rational
    /// noninteger power exponent falls back via None. No successful result is approximate;
    /// this restricted route is not a decision procedure for every rational-valued tree.
    fn evaluate_exact(&self, names: &Symbols) -> Result<Option<Rational>, Problem> {
        use Operator::*;
        match self.op {
            Plus => {
                let mut operands = self.operands.iter();
                let Some(first) = operands.next() else {
                    return Ok(Some(Rational::zero()));
                };
                let Some(mut value) = first.exact_value(names)? else {
                    return Ok(None);
                };
                for operand in operands {
                    let Some(exact) = operand.exact_value(names)? else {
                        return Ok(None);
                    };
                    value = value + exact;
                }
                Ok(Some(value))
            }
            Minus => match self.operands.len() {
                0 => Err(Problem::InsufficientParameters),
                1 => Ok(self.operands[0].exact_value(names)?.map(|value| -value)),
                _ => {
                    let Some(mut value) = self.operands[0].exact_value(names)? else {
                        return Ok(None);
                    };
                    for operand in self.operands.iter().skip(1) {
                        let Some(exact) = operand.exact_value(names)? else {
                            return Ok(None);
                        };
                        value = value - exact;
                    }
                    Ok(Some(value))
                }
            },
            Star => {
                let mut operands = self.operands.iter();
                let Some(first) = operands.next() else {
                    return Ok(Some(Rational::one()));
                };
                let Some(mut value) = first.exact_value(names)? else {
                    return Ok(None);
                };
                for operand in operands {
                    let Some(exact) = operand.exact_value(names)? else {
                        return Ok(None);
                    };
                    value *= exact;
                }
                Ok(Some(value))
            }
            Slash => match self.operands.len() {
                0 => Err(Problem::InsufficientParameters),
                1 => Ok(self.operands[0]
                    .exact_value(names)?
                    .map(|value| value.inverse())
                    .transpose()?),
                _ => {
                    let Some(mut value) = self.operands[0].exact_value(names)? else {
                        return Ok(None);
                    };
                    for operand in self.operands.iter().skip(1) {
                        let Some(exact) = operand.exact_value(names)? else {
                            return Ok(None);
                        };
                        if exact.sign() == num::bigint::Sign::NoSign {
                            return Err(Problem::DivideByZero);
                        }
                        value = value / exact;
                    }
                    Ok(Some(value))
                }
            },
            Pow => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let Some(base) = self.operands[0].exact_value(names)? else {
                    return Ok(None);
                };
                let Some(exponent) = self.operands[1].exact_value(names)? else {
                    return Ok(None);
                };
                let Some(exponent) = exponent.to_big_integer() else {
                    return Ok(None);
                };
                Ok(Some(base.powi(exponent)?))
            }
            _ => Ok(None),
        }
    }

    /// Check whether an arithmetic-tagged tree may use the rational fast path.
    /// Only +, -, *, / and pow qualify, and every operand must pass its syntax heuristic.
    /// This checks neither arity nor symbol presence nor integer exponent/domain
    /// constraints;
    /// it may return true before evaluate_exact returns None or an error.
    fn could_evaluate_exact(&self) -> bool {
        use Operator::*;
        match self.op {
            Plus | Minus | Star | Slash | Pow => self.operands.iter().all(Operand::could_be_exact),
            _ => false,
        }
    }

    /// Evaluate against borrowed names, preserving exact scalar representations and typed
    /// failures.
    ///
    /// Most fixed-arity operators reject the count before evaluating operands, then visit
    /// arguments in source order. Empty +/* return zero/one; empty -/division return
    /// InsufficientParameters, while other count/layout errors use ParseError. Arithmetic
    /// may first traverse a rational-only path, then revisit operands on fallback. A
    /// missing
    /// name normally returns NotFound, but required exact-integer/rational arguments can
    /// return NotANumber when their restricted evaluation is unavailable.
    ///
    /// Evaluation order is part of failure behavior: pow_rational admits its exponent
    /// before its base; Hermite/derivative/moment orders use the exact-parameter helper;
    /// root_n instead evaluates its value before admitting the degree. Rational-polynomial
    /// evaluation reads x and the numerator count before checking the coefficient split.
    /// No operand is rounded to a primitive float. Returning a Real does not mean that its
    /// later formatting/refinement will complete. Scalar errors propagate without a new
    /// policy, cancellation token, work/memory cap or operation-wide certainty receipt.
    pub fn evaluate(&self, names: &Symbols) -> Result<Real, Problem> {
        use Operator::*;
        match self.op {
            Plus => {
                if self.could_evaluate_exact()
                    && let Some(value) = self.evaluate_exact(names)?
                {
                    // Fold fully exact parser subtrees immediately.  This avoids building
                    // symbolic/computable expression graphs for literal arithmetic that the
                    // caller expects to stay cheap and exact.
                    return Ok(Real::new(value));
                }
                if let Some(first) = self.operands.first().and_then(Operand::literal) {
                    let mut value = first.clone();
                    let literals = self.operands.iter().skip(1);
                    if literals.clone().all(|operand| operand.literal().is_some()) {
                        // The all-literal path keeps simple parsed sums in the rational
                        // representation instead of allocating a chain of Real additions.
                        for operand in literals {
                            value = value + operand.literal().unwrap();
                        }
                        return Ok(Real::new(value));
                    }
                }
                let mut operands = self.operands.iter();
                let Some(first) = operands.next() else {
                    return Ok(Real::zero());
                };
                let mut value = first.value(names)?;
                for operand in operands {
                    value += operand.value(names)?;
                }
                Ok(value)
            }
            Minus => match self.operands.len() {
                0 => Err(Problem::InsufficientParameters),
                1 => {
                    if self.could_evaluate_exact()
                        && let Some(value) = self.evaluate_exact(names)?
                    {
                        // Unary exact negation is kept rational so sign/MSD queries can be
                        // answered structurally without touching computable approximations.
                        return Ok(Real::new(value));
                    }
                    let operand = self.operands.first().unwrap();
                    if let Some(literal) = operand.literal() {
                        return Ok(Real::new(-literal.clone()));
                    }
                    let value = -(operand.value(names)?);
                    Ok(value)
                }
                _ => {
                    if self.could_evaluate_exact()
                        && let Some(value) = self.evaluate_exact(names)?
                    {
                        // Multi-operand exact subtraction is another parser-level fold; it
                        // prevents cheap constants such as "pi - 3" from being polluted by
                        // unrelated literal arithmetic around them.
                        return Ok(Real::new(value));
                    }
                    if let Some(first) = self.operands.first().and_then(Operand::literal) {
                        let mut value = first.clone();
                        let literals = self.operands.iter().skip(1);
                        if literals.clone().all(|operand| operand.literal().is_some()) {
                            for operand in literals {
                                value = value - operand.literal().unwrap();
                            }
                            return Ok(Real::new(value));
                        }
                    }
                    let mut value: Real = self.operands.first().unwrap().value(names)?;
                    let operands = self.operands.iter().skip(1);
                    for operand in operands {
                        value -= operand.value(names)?;
                    }
                    Ok(value)
                }
            },
            Star => {
                if self.could_evaluate_exact()
                    && let Some(value) = self.evaluate_exact(names)?
                {
                    // Preserve exact products as rationals whenever every operand can be
                    // evaluated exactly; generic multiplication is much more expensive for
                    // values that do not need symbolic structure.
                    return Ok(Real::new(value));
                }
                if let Some(first) = self.operands.first().and_then(Operand::literal) {
                    let mut value = first.clone();
                    let literals = self.operands.iter().skip(1);
                    if literals.clone().all(|operand| operand.literal().is_some()) {
                        for operand in literals {
                            value *= operand.literal().unwrap();
                        }
                        return Ok(Real::new(value));
                    }
                }
                let mut operands = self.operands.iter();
                let Some(first) = operands.next() else {
                    return Ok(Real::one());
                };
                let mut value = first.value(names)?;
                for operand in operands {
                    value *= operand.value(names)?;
                }
                Ok(value)
            }
            Slash => match self.operands.len() {
                0 => Err(Problem::InsufficientParameters),
                1 => {
                    if self.could_evaluate_exact()
                        && let Some(value) = self.evaluate_exact(names)?
                    {
                        return Ok(Real::new(value));
                    }
                    let operand = self.operands.first().unwrap();
                    if let Some(literal) = operand.literal() {
                        return Ok(Real::new(literal.clone().inverse()?));
                    }
                    operand.value(names)?.inverse()
                }
                _ => {
                    if self.could_evaluate_exact()
                        && let Some(value) = self.evaluate_exact(names)?
                    {
                        return Ok(Real::new(value));
                    }
                    if let Some(first) = self.operands.first().and_then(Operand::literal) {
                        let mut value = first.clone();
                        let literals = self.operands.iter().skip(1);
                        if literals.clone().all(|operand| operand.literal().is_some()) {
                            for operand in literals {
                                let literal = operand.literal().unwrap();
                                if literal.sign() == num::bigint::Sign::NoSign {
                                    return Err(Problem::DivideByZero);
                                }
                                value = value / literal;
                            }
                            return Ok(Real::new(value));
                        }
                    }
                    let mut value: Real = self.operands.first().unwrap().value(names)?;
                    let operands = self.operands.iter().skip(1);
                    for operand in operands {
                        value = (value / operand.value(names)?)?;
                    }
                    Ok(value)
                }
            },
            Exp => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.exp()?;
                Ok(value)
            }
            Exp2 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.exp2()
            }
            Exp10 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.exp10()
            }
            Log10 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.log10()?;
                Ok(value)
            }
            Log2 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.log2()?;
                Ok(value)
            }
            Ln => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.ln()?;
                Ok(value)
            }
            Ln1p => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.ln_1p()
            }
            Ln1m => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.ln_1m()
            }
            Expm1 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(self.operands.first().unwrap().value(names)?.expm1())
            }
            Softplus => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.softplus()
            }
            Logaddexp => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                Real::logaddexp(&a, &b)
            }
            Logsubexp => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                Real::logsubexp(&a, &b)
            }
            Logit => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.logit()
            }
            Sigmoid => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.sigmoid()
            }
            Sqrt => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.sqrt()?;
                Ok(value)
            }
            Sqrt1pm1 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.sqrt1pm1()
            }
            Sqrt1m1 => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.sqrt1m1()
            }
            FloorCertified => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(Real::integer(
                    self.operands
                        .first()
                        .unwrap()
                        .value(names)?
                        .floor_certified()?,
                ))
            }
            CeilCertified => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(Real::integer(
                    self.operands
                        .first()
                        .unwrap()
                        .value(names)?
                        .ceil_certified()?,
                ))
            }
            RoundCertified => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(Real::integer(
                    self.operands
                        .first()
                        .unwrap()
                        .value(names)?
                        .round_certified()?,
                ))
            }
            TruncCertified => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(Real::integer(
                    self.operands
                        .first()
                        .unwrap()
                        .value(names)?
                        .trunc_certified()?,
                ))
            }
            FractCertified => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands
                    .first()
                    .unwrap()
                    .value(names)?
                    .fract_certified()
            }
            RemEuclidCertified => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let value = self.operands.first().unwrap().value(names)?;
                let modulus = self.operands.get(1).unwrap().value(names)?;
                value.rem_euclid_certified(&modulus)
            }
            Cbrt => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.cbrt()
            }
            RootN => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let value = self.operands.first().unwrap().value(names)?;
                let n = self.exact_u64_operand(1, names)?;
                let n = u32::try_from(n).map_err(|_| Problem::OutOfRange)?;
                value.root_n(n)
            }
            Cos => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.cos();
                Ok(value)
            }
            Sin => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.sin();
                Ok(value)
            }
            Tan => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let operand = self.operands.first().unwrap();
                let value = operand.value(names)?.tan()?;
                Ok(value)
            }
            SinPi => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(self.operands.first().unwrap().value(names)?.sin_pi())
            }
            CosPi => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(self.operands.first().unwrap().value(names)?.cos_pi())
            }
            TanPi => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.tan_pi()
            }
            Sinc => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.sinc()
            }
            SincPi => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.sinc_pi()
            }
            Cosc => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.cosc()
            }
            MulAdd => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                let c = self.operands.get(2).unwrap().value(names)?;
                Ok(Real::mul_add(&a, &b, &c))
            }
            SumProducts => {
                if !self.operands.len().is_multiple_of(2) {
                    return Err(Problem::ParseError);
                }
                let mut left = Vec::with_capacity(self.operands.len() / 2);
                let mut right = Vec::with_capacity(self.operands.len() / 2);
                for pair in self.operands.as_chunks::<2>().0 {
                    left.push(pair[0].value(names)?);
                    right.push(pair[1].value(names)?);
                }
                Real::sum_products(&left, &right)
            }
            DiffOfProducts => {
                if self.operands.len() != 4 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                let c = self.operands.get(2).unwrap().value(names)?;
                let d = self.operands.get(3).unwrap().value(names)?;
                Ok(Real::diff_of_products(&a, &b, &c, &d))
            }
            EvalPoly => {
                if self.operands.len() < 2 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let coeffs = self
                    .operands
                    .iter()
                    .skip(1)
                    .map(|operand| operand.value(names))
                    .collect::<Result<Vec<_>, _>>()?;
                Ok(Real::eval_poly(&coeffs, &x))
            }
            EvalRationalPoly => {
                if self.operands.len() < 4 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let numerator_len = self.exact_usize_operand(1, names)?;
                if numerator_len > self.operands.len() - 2 {
                    return Err(Problem::ParseError);
                }
                let denominator_start = 2 + numerator_len;
                if denominator_start == self.operands.len() {
                    return Err(Problem::ParseError);
                }
                let numerator = self.operands[2..denominator_start]
                    .iter()
                    .map(|operand| operand.value(names))
                    .collect::<Result<Vec<_>, _>>()?;
                let denominator = self.operands[denominator_start..]
                    .iter()
                    .map(|operand| operand.value(names))
                    .collect::<Result<Vec<_>, _>>()?;
                Real::eval_rational_poly(&numerator, &denominator, &x)
            }
            HypotMinus => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let y = self.operands.get(1).unwrap().value(names)?;
                Real::hypot_minus(&x, &y)
            }
            Hypot2 => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let y = self.operands.get(1).unwrap().value(names)?;
                Real::hypot2(&x, &y)
            }
            Hypot3 => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let y = self.operands.get(1).unwrap().value(names)?;
                let z = self.operands.get(2).unwrap().value(names)?;
                Real::hypot3(&x, &y, &z)
            }
            Erf => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(self.operands.first().unwrap().value(names)?.erf())
            }
            Erfc => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                Ok(self.operands.first().unwrap().value(names)?.erfc())
            }
            Erfcx => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.erfcx()
            }
            Dnorm => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.dnorm()
            }
            Pnorm => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.pnorm()
            }
            NormalSf => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.normal_sf()
            }
            PnormUpper => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.pnorm_upper()
            }
            NormalInterval => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let lo = self.operands.first().unwrap().value(names)?;
                let hi = self.operands.get(1).unwrap().value(names)?;
                Real::normal_interval(&lo, &hi)
            }
            PnormDiff => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let lo = self.operands.first().unwrap().value(names)?;
                let hi = self.operands.get(1).unwrap().value(names)?;
                Real::pnorm_diff(&lo, &hi)
            }
            LogPnorm => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.log_pnorm()
            }
            LogNormalSf => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.log_normal_sf()
            }
            LogDnorm => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.log_dnorm()
            }
            Erfinv => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.erfinv()
            }
            Erfcinv => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.erfcinv()
            }
            Qnorm => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.qnorm()
            }
            QnormUpper => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.qnorm_upper()
            }
            NormalPdf => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let mean = self.operands.get(1).unwrap().value(names)?;
                let sigma = self.operands.get(2).unwrap().value(names)?;
                x.normal_pdf(&mean, &sigma)
            }
            NormalCdf => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let mean = self.operands.get(1).unwrap().value(names)?;
                let sigma = self.operands.get(2).unwrap().value(names)?;
                x.normal_cdf(&mean, &sigma)
            }
            NormalSurvival => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let mean = self.operands.get(1).unwrap().value(names)?;
                let sigma = self.operands.get(2).unwrap().value(names)?;
                x.normal_survival(&mean, &sigma)
            }
            NormalQuantile => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let p = self.operands.first().unwrap().value(names)?;
                let mean = self.operands.get(1).unwrap().value(names)?;
                let sigma = self.operands.get(2).unwrap().value(names)?;
                p.normal_quantile(&mean, &sigma)
            }
            NormalHazard => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.normal_hazard()
            }
            NormalLogHazard => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands
                    .first()
                    .unwrap()
                    .value(names)?
                    .normal_log_hazard()
            }
            NormalMills => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.normal_mills()
            }
            NormalInverseMills => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands
                    .first()
                    .unwrap()
                    .value(names)?
                    .normal_inverse_mills()
            }
            HermiteProbabilists => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let n = self.exact_usize_operand(0, names)?;
                let x = self.operands.get(1).unwrap().value(names)?;
                Ok(Real::hermite_probabilists(n, &x))
            }
            DnormDerivative => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let n = self.exact_usize_operand(0, names)?;
                self.operands
                    .get(1)
                    .unwrap()
                    .value(names)?
                    .dnorm_derivative(n)
            }
            GaussianDerivative => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let n = self.exact_usize_operand(0, names)?;
                self.operands
                    .get(1)
                    .unwrap()
                    .value(names)?
                    .gaussian_derivative(n)
            }
            StandardNormalMoment => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                let n = self.exact_usize_operand(0, names)?;
                Ok(Real::standard_normal_moment(n))
            }
            NormalIntervalMoment => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let lo = self.operands.first().unwrap().value(names)?;
                let hi = self.operands.get(1).unwrap().value(names)?;
                let n = self.exact_usize_operand(2, names)?;
                Real::normal_interval_moment(&lo, &hi, n)
            }
            TruncatedNormalMean => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let lo = self.operands.first().unwrap().value(names)?;
                let hi = self.operands.get(1).unwrap().value(names)?;
                Real::truncated_normal_mean(&lo, &hi)
            }
            TruncatedNormalVariance => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let lo = self.operands.first().unwrap().value(names)?;
                let hi = self.operands.get(1).unwrap().value(names)?;
                Real::truncated_normal_variance(&lo, &hi)
            }
            Gamma => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.gamma()
            }
            Lgamma => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.lgamma()
            }
            Beta | LnBeta => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                match self.op {
                    Beta => Real::beta(&a, &b),
                    LnBeta => Real::ln_beta(&a, &b),
                    _ => unreachable!("beta operator handled above"),
                }
            }
            RegularizedBeta | RegularizedBetaQ => {
                if self.operands.len() != 3 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let b = self.operands.get(1).unwrap().value(names)?;
                let x = self.operands.get(2).unwrap().value(names)?;
                match self.op {
                    RegularizedBeta => Real::regularized_beta(&a, &b, &x),
                    RegularizedBetaQ => Real::regularized_beta_q(&a, &b, &x),
                    _ => unreachable!("regularized beta operator handled above"),
                }
            }
            RegularizedGammaP => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let x = self.operands.get(1).unwrap().value(names)?;
                Real::regularized_gamma_p(&a, &x)
            }
            RegularizedGammaQ => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let a = self.operands.first().unwrap().value(names)?;
                let x = self.operands.get(1).unwrap().value(names)?;
                Real::regularized_gamma_q(&a, &x)
            }
            ChiSquareCdf => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let k = self.exact_u64_operand(1, names)?;
                Real::chi_square_cdf(&x, k)
            }
            ChiSquareSf => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let x = self.operands.first().unwrap().value(names)?;
                let k = self.exact_u64_operand(1, names)?;
                Real::chi_square_sf(&x, k)
            }
            Acos => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.acos()
            }
            Asin => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.asin()
            }
            Atan => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.atan()
            }
            Acosh => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.acosh()
            }
            Asinh => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.asinh()
            }
            Atanh => {
                if self.operands.len() != 1 {
                    return Err(Problem::ParseError);
                }
                self.operands.first().unwrap().value(names)?.atanh()
            }
            Pow => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                if self.could_evaluate_exact()
                    && let Some(value) = self.evaluate_exact(names)?
                {
                    return Ok(Real::new(value));
                }
                let op1 = &self.operands[0];
                let op2 = &self.operands[1];
                let v1 = op1.value(names)?;
                let v2 = op2.value(names)?;
                let value = v1.pow(v2)?;
                Ok(value)
            }
            PowRational => {
                if self.operands.len() != 2 {
                    return Err(Problem::ParseError);
                }
                let Some(exponent) = self.operands.get(1).unwrap().exact_value(names)? else {
                    return Err(Problem::NotANumber);
                };
                self.operands
                    .first()
                    .unwrap()
                    .value(names)?
                    .pow_rational(exponent)
            }
        }
    }

    /// Consume a maximal ASCII alphanumeric/underscore token, leaving the first delimiter.
    /// The caller restricts its initial character to lowercase; this scanner itself accepts
    /// uppercase letters and digits too. It allocates the token without a length bound.
    fn consume_operator_token(chars: &mut Peekable<Chars>) -> String {
        let mut token = String::new();
        while let Some(c) = chars.peek() {
            match c {
                'A'..='Z' | 'a'..='z' | '0'..='9' | '_' => token.push(*c),
                _ => break,
            }
            chars.next();
        }
        token
    }

    /// Map a greedily consumed named token to its exact, case-sensitive dispatch tag.
    /// Only the listed spellings/aliases are admitted; symbolic one-character operators
    /// are handled by parse instead. An unknown token is already consumed when the static
    /// No such operator error returns; no arity or mathematical domain is checked.
    fn operator(chars: &mut Peekable<Chars>) -> Result<Operator, &'static str> {
        use Operator::*;
        match Self::consume_operator_token(chars).as_str() {
            "log10" => Ok(Log10),
            "log2" => Ok(Log2),
            "ln" => Ok(Ln),
            "ln_1p" | "log1p" => Ok(Ln1p),
            "ln_1m" | "log1m" => Ok(Ln1m),
            "exp" => Ok(Exp),
            "exp2" => Ok(Exp2),
            "exp10" => Ok(Exp10),
            "expm1" => Ok(Expm1),
            "softplus" => Ok(Softplus),
            "logaddexp" => Ok(Logaddexp),
            "logsubexp" => Ok(Logsubexp),
            "logit" => Ok(Logit),
            "sigmoid" => Ok(Sigmoid),
            "sqrt" => Ok(Sqrt),
            "sqrt1pm1" => Ok(Sqrt1pm1),
            "sqrt1m1" => Ok(Sqrt1m1),
            "floor_certified" => Ok(FloorCertified),
            "ceil_certified" => Ok(CeilCertified),
            "round_certified" => Ok(RoundCertified),
            "trunc_certified" => Ok(TruncCertified),
            "fract_certified" => Ok(FractCertified),
            "rem_euclid_certified" => Ok(RemEuclidCertified),
            "cbrt" => Ok(Cbrt),
            "root_n" => Ok(RootN),
            "cos" => Ok(Cos),
            "sin" => Ok(Sin),
            "pow" => Ok(Pow),
            "tan" => Ok(Tan),
            "sin_pi" => Ok(SinPi),
            "cos_pi" => Ok(CosPi),
            "tan_pi" => Ok(TanPi),
            "sinc" => Ok(Sinc),
            "sinc_pi" => Ok(SincPi),
            "cosc" => Ok(Cosc),
            "mul_add" => Ok(MulAdd),
            "sum_products" => Ok(SumProducts),
            "diff_of_products" => Ok(DiffOfProducts),
            "eval_poly" => Ok(EvalPoly),
            "eval_rational_poly" => Ok(EvalRationalPoly),
            "hypot_minus" => Ok(HypotMinus),
            "hypot2" => Ok(Hypot2),
            "hypot3" => Ok(Hypot3),
            "erf" => Ok(Erf),
            "erfc" => Ok(Erfc),
            "erfcx" => Ok(Erfcx),
            "dnorm" => Ok(Dnorm),
            "pnorm" => Ok(Pnorm),
            "normal_sf" => Ok(NormalSf),
            "pnorm_upper" => Ok(PnormUpper),
            "normal_interval" => Ok(NormalInterval),
            "pnorm_diff" => Ok(PnormDiff),
            "log_pnorm" => Ok(LogPnorm),
            "log_normal_sf" => Ok(LogNormalSf),
            "log_dnorm" => Ok(LogDnorm),
            "erfinv" => Ok(Erfinv),
            "erfcinv" => Ok(Erfcinv),
            "qnorm" => Ok(Qnorm),
            "qnorm_upper" => Ok(QnormUpper),
            "normal_pdf" => Ok(NormalPdf),
            "normal_cdf" => Ok(NormalCdf),
            "normal_survival" => Ok(NormalSurvival),
            "normal_quantile" => Ok(NormalQuantile),
            "normal_hazard" => Ok(NormalHazard),
            "normal_log_hazard" => Ok(NormalLogHazard),
            "normal_mills" => Ok(NormalMills),
            "normal_inverse_mills" => Ok(NormalInverseMills),
            "hermite_probabilists" => Ok(HermiteProbabilists),
            "dnorm_derivative" => Ok(DnormDerivative),
            "gaussian_derivative" => Ok(GaussianDerivative),
            "standard_normal_moment" => Ok(StandardNormalMoment),
            "normal_interval_moment" => Ok(NormalIntervalMoment),
            "truncated_normal_mean" => Ok(TruncatedNormalMean),
            "truncated_normal_variance" => Ok(TruncatedNormalVariance),
            "gamma" => Ok(Gamma),
            "lgamma" => Ok(Lgamma),
            "beta" => Ok(Beta),
            "ln_beta" | "lbeta" => Ok(LnBeta),
            "regularized_beta" => Ok(RegularizedBeta),
            "regularized_beta_q" => Ok(RegularizedBetaQ),
            "regularized_gamma_p" => Ok(RegularizedGammaP),
            "regularized_gamma_q" => Ok(RegularizedGammaQ),
            "chi_square_cdf" => Ok(ChiSquareCdf),
            "chi_square_sf" => Ok(ChiSquareSf),
            "acos" => Ok(Acos),
            "asin" => Ok(Asin),
            "atan" => Ok(Atan),
            "acosh" => Ok(Acosh),
            "asinh" => Ok(Asinh),
            "atanh" => Ok(Atanh),
            "pow_rational" => Ok(PowRational),
            _ => Err("No such operator"),
        }
    }

    /// Consume one parenthesized prefix expression, leaving any suffix in the iterator.
    ///
    /// The next character must be `(`, immediately followed by a symbolic operator or a
    /// lowercase-starting named token, then at least one ASCII space/tab. Operand scanning
    /// accepts further spaces/tabs, lowercase/# names, minus/digit numeric candidates and
    /// nested expressions. A closing `)` completes this node; newlines, leading whitespace,
    /// leading plus/dot literals and uppercase-starting symbols are not admitted here.
    /// Token boundaries are scanner-driven: separators between operands are not mandatory,
    /// so `(+ 1-2)` parses as one plus negative two. This is not conventional Lisp
    /// tokenization.
    ///
    /// Arity, names and mathematical domains are checked later. Static-text errors can
    /// leave the iterator partly consumed; there is no rollback. Numeric errors pass
    /// through
    /// parse_problem and can print an extra stderr line. Recursive nesting, operand vectors
    /// and token allocation have no parser-specific depth/work/memory limit. FromStr adds
    /// full-input checking but does not change these rules.
    pub fn parse(chars: &mut Peekable<Chars>) -> Result<Self, &'static str> {
        if let Some('(') = chars.peek() {
            chars.next();
        } else {
            return Err("No parenthetical expression");
        }

        use Operator::*;
        // One operator
        let op: Operator = match chars.peek() {
            Some('+') => {
                chars.next();
                Plus
            }
            Some('-') => {
                chars.next();
                Minus
            }
            Some('*') => {
                chars.next();
                Star
            }
            Some('/') => {
                chars.next();
                Slash
            }
            Some('^') => {
                chars.next();
                Pow
            }
            Some('√') => {
                chars.next();
                Sqrt
            }
            Some('a'..='z') => Self::operator(chars)?,
            _ => return Err("Unexpected symbol while looking for an operator"),
        };

        // One whitespace character
        match chars.peek() {
            Some(' ' | '\t') => {
                chars.next();
            }
            _ => return Err("No whitespace after operator"),
        }

        let mut operands: Vec<Operand> = Vec::new();

        // Operands
        while let Some(c) = chars.peek() {
            match c {
                ' ' | '\t' => {
                    // ignore
                    chars.next();
                }
                '#' | 'a'..='z' => {
                    let operand = Self::consume_symbol(chars);
                    operands.push(operand);
                }
                '-' | '0'..='9' => {
                    let operand = Self::consume_literal(chars).map_err(parse_problem)?;
                    operands.push(operand);
                }
                '(' => {
                    let xpr = Self::parse(chars)?;
                    operands.push(Operand::SubExpression(xpr));
                }
                ')' => {
                    chars.next();
                    return Ok(Simple { op, operands });
                }
                _ => return Err("Unexpected character while looking for operands ..."),
            }
        }

        Err("Incomplete expression")
    }

    /// Consume an optional leading # and subsequent ASCII letters/digits into an unresolved
    /// name.
    /// The parser calls this only at # or lowercase ASCII. Uppercase letters are allowed
    /// after that start; underscores are not consumed.
    /// A lone # is a valid stored name. No lookup occurs and the first delimiter remains.
    fn consume_symbol(c: &mut Peekable<Chars>) -> Operand {
        let mut sym = String::new();

        if let Some('#') = c.peek() {
            sym.push('#');
            c.next();
        }
        while let Some(item) = c.peek() {
            match item {
                'A'..='Z' | 'a'..='z' | '0'..='9' => sym.push(*item),
                _ => break,
            }
            c.next();
        }

        Operand::Symbol(sym)
    }

    /// Scan a numeric candidate, remove separators, then delegate exact parsing to
    /// Rational.
    /// The parser enters at a minus or digit; an optional initial minus is retained.
    /// Digits,
    /// dots and slashes are collected, and one e/E may consume an immediately following
    /// sign. Underscores, commas and apostrophes are discarded wherever encountered; group
    /// placement is not validated. A second exponent marker ends this token. Rational owns
    /// syntax/range checks after normalization; failure leaves consumed input advanced.
    /// No float conversion, rollback, source span or scanner length bound is supplied.
    fn consume_literal(c: &mut Peekable<Chars>) -> Result<Operand, Problem> {
        let mut num = String::new();
        let mut seen_exponent = false;

        if let Some('-') = c.peek() {
            num.push('-');
            c.next();
        }
        while let Some(item) = c.peek() {
            match item {
                '0'..='9' | '.' | '/' => num.push(*item),
                'e' | 'E' if !seen_exponent => {
                    seen_exponent = true;
                    num.push(*item);
                    c.next();
                    if let Some(sign @ ('-' | '+')) = c.peek() {
                        num.push(*sign);
                        c.next();
                    }
                    continue;
                }
                '_' | ',' | '\'' => { /* ignore */ }
                _ => break,
            }
            c.next();
        }

        let n: Rational = num.parse()?;

        Ok(Operand::Literal(n))
    }
}

/// Parse a complete expression without leading trimming; accept only trailing ASCII
/// spaces/tabs.
/// The CLI's line trimming is a separate boundary and is not performed by this trait impl.
impl std::str::FromStr for Simple {
    /// Static syntax text; numeric Problem detail and source positions are not retained.
    type Err = &'static str;

    /// Parse one node, then reject every trailing character except space/tab.
    /// An empty string or leading whitespace fails the opening-parenthesis check. Trailing
    /// newlines are errors; streaming callers that need the suffix must use Simple::parse.
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let mut chars = s.chars().peekable();
        let parsed = Simple::parse(&mut chars)?;
        while let Some(c) = chars.peek() {
            match c {
                ' ' | '\t' => {
                    chars.next();
                }
                _ => return Err("Trailing input after expression"),
            }
        }
        Ok(parsed)
    }
}

#[cfg(test)]
/// Fixed parser/evaluator regressions for syntax, exact folding and delegated scalar
/// behavior.
/// Some witnesses compare exact rationals, some formatted digits and others lossy f64
/// tolerances; these distinct checks do not establish general numerical completeness,
/// resource bounds or independent proofs of every delegated special function.
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[test]
    /// Require an unfinished nested expression to report Incomplete expression.
    fn missing_close() {
        let xpr: Result<Simple, &str> = "(+ (* (exp 4) (exp 6))".parse();
        assert_eq!(xpr, Err("Incomplete expression"))
    }

    #[test]
    /// Reject trailing nonseparator text while accepting a trailing space/tab suffix.
    fn parse_rejects_trailing_input() {
        let xpr: Result<Simple, &str> = "(+ 1 2) junk".parse();
        assert_eq!(xpr, Err("Trailing input after expression"));

        let xpr: Result<Simple, &str> = "(+ 1 2) \t".parse();
        assert!(xpr.is_ok());
    }

    #[test]
    /// Check the named spelling corpus parses, without evaluating its domains or asserting
    /// every enum tag.
    fn parse_named_operators() {
        let cases = [
            "(ln 5)",
            "(ln_1p 5)",
            "(log1p 5)",
            "(ln_1m 1/2)",
            "(log1m 1/2)",
            "(log10 5)",
            "(log2 5)",
            "(exp 5)",
            "(exp2 5)",
            "(exp10 5)",
            "(expm1 5)",
            "(softplus 5)",
            "(logaddexp 5 6)",
            "(logsubexp 6 5)",
            "(logit 1/2)",
            "(sigmoid 5)",
            "(sqrt 5)",
            "(sqrt1pm1 5)",
            "(sqrt1m1 1/2)",
            "(floor_certified 7/3)",
            "(ceil_certified 7/3)",
            "(round_certified 1/2)",
            "(trunc_certified -7/3)",
            "(fract_certified 7/3)",
            "(rem_euclid_certified -7 3)",
            "(cbrt 27)",
            "(root_n 81 4)",
            "(cos 5)",
            "(sin 5)",
            "(tan 5)",
            "(sin_pi 1/6)",
            "(cos_pi 1/3)",
            "(tan_pi 1/4)",
            "(sinc 0)",
            "(sinc_pi 1/2)",
            "(cosc 0)",
            "(hypot2 3 4)",
            "(hypot3 2 3 6)",
            "(mul_add 2 3 4)",
            "(sum_products 1 2 3 4)",
            "(diff_of_products 2 5 3 4)",
            "(eval_poly 2 1 2 3)",
            "(eval_rational_poly 2 2 1 1 1 -1)",
            "(erf 1)",
            "(erfc 1)",
            "(erfcx 1)",
            "(dnorm 0)",
            "(pnorm 1)",
            "(normal_sf 1)",
            "(pnorm_upper 1)",
            "(normal_interval 0 1)",
            "(pnorm_diff 0 1)",
            "(log_pnorm 0)",
            "(log_normal_sf 0)",
            "(log_dnorm 0)",
            "(erfinv 0)",
            "(erfcinv 1)",
            "(qnorm 1/2)",
            "(qnorm_upper 1/2)",
            "(normal_pdf 5 2 3)",
            "(normal_cdf 5 2 3)",
            "(normal_survival 5 2 3)",
            "(normal_quantile 975/1000 2 3)",
            "(normal_hazard 1)",
            "(normal_log_hazard 1)",
            "(normal_mills 1)",
            "(normal_inverse_mills 1)",
            "(hermite_probabilists 3 2)",
            "(dnorm_derivative 1 1)",
            "(gaussian_derivative 3 1)",
            "(standard_normal_moment 6)",
            "(normal_interval_moment 0 1 2)",
            "(truncated_normal_mean 0 1)",
            "(truncated_normal_variance 0 1)",
            "(gamma 5)",
            "(lgamma 5)",
            "(beta 2 3)",
            "(ln_beta 2 3)",
            "(lbeta 2 3)",
            "(regularized_beta 2 3 1/2)",
            "(regularized_beta_q 2 3 1/2)",
            "(regularized_gamma_p 3/2 1)",
            "(regularized_gamma_q 3/2 1)",
            "(chi_square_cdf 2 2)",
            "(chi_square_sf 1 1)",
            "(acos 1/2)",
            "(asin 1/2)",
            "(atan 1)",
            "(acosh 1)",
            "(asinh 0)",
            "(atanh 0)",
            "(pow 5 2)",
            "(pow_rational 16 3/2)",
        ];
        for case in cases {
            let parsed: Result<Simple, &str> = case.parse();
            assert!(parsed.is_ok(), "{case}");
        }
    }

    #[test]
    /// Keep the five removed abbreviations rejected as No such operator.
    fn parser_rejects_removed_short_operator_names() {
        for case in ["(l 5)", "(log 5)", "(lg 5)", "(e 5)", "(s 5)"] {
            let parsed: Result<Simple, &str> = case.parse();
            assert_eq!(parsed, Err("No such operator"), "{case}");
        }
    }

    #[test]
    /// Require a mixed fraction/decimal product to format as exact integer two.
    fn two() {
        let empty = HashMap::new();
        let xpr: Simple = "(* 1/3 15/4 1.6)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result}");
        assert_eq!(ans, "2");
    }

    #[test]
    /// Require mixed scientific spellings to retain exact 3971/4, separately from Real
    /// equality.
    fn scientific_literals_delegate_to_exact_rational_parsing() {
        let empty = HashMap::new();
        let xpr: Simple = "(+ 1e3 2.5E-1 -7.5e+0)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert_eq!(result, "992.75".parse::<Real>().unwrap());
        assert_eq!(result.exact_rational(), Some("3971/4".parse().unwrap()));
    }

    #[test]
    /// Require unary reciprocal of parsed zero to return DivideByZero.
    fn division_zero() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ 0)".parse().unwrap();
        let result = xpr.evaluate(&empty);
        assert_eq!(result, Err(Problem::DivideByZero))
    }

    #[test]
    /// Check a nested sum/product remains integer-valued and formats as eleven.
    fn simple_arithmetic() {
        let empty = HashMap::new();
        let xpr: Simple = "(+ 1 (* 2 3) 4)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert!(result.is_integer());
        let ans = format!("{result}");
        assert_eq!(ans, "11");
    }

    #[test]
    /// Check nested rational division displays 1/4 and its scientific decimal view displays
    /// 2.5e-1.
    fn fractions() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ (+ 1 2) (* 3 4))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result}");
        assert_eq!(ans, "1/4");
        let decimal = format!("{result:e}");
        assert_eq!(decimal, "2.5e-1");
    }

    #[test]
    /// Check two products of parsed square roots simplify to the expected integer strings.
    fn sqrts() {
        let empty = HashMap::new();
        let xpr: Simple = "(* (√ 40) (√ 90))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result}");
        assert_eq!(ans, "60");
        let xpr: Simple = "(* (√ 14) (√ 1666350))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result}");
        assert_eq!(ans, "4830");
    }

    #[test]
    /// Compare one parsed root-of-pi composition with its fixed 32-place scientific
    /// fixture.
    fn sqrt_pi() {
        let empty = HashMap::new();
        let xpr: Simple = "(√ (+ pi pi pi pi))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:.32e}");
        assert_eq!(ans, "3.54490770181103205459633496668229e0");
    }

    #[test]
    /// Compare a nested pi product with a fixed scientific display; this is a formatting
    /// fixture, not a set/equality proof.
    fn pi() {
        let empty = HashMap::new();
        let xpr: Simple = "(* (+ pi pi) (* 3 pi))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:.32e}");
        assert_eq!(ans, "5.92176264065361517130069459992569e1");
    }

    #[test]
    /// Compare `4*pi*e` with a fixed 32-place scientific display.
    fn pi_e_4() {
        let empty = HashMap::new();
        let xpr: Simple = "(* pi e 4)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:.32e}");
        assert_eq!(ans, "3.41589368906942682618542034781863e1");
    }

    #[test]
    /// Require the logarithm of two exponential factors to simplify to integer ten.
    fn ln_e() {
        let empty = HashMap::new();
        let xpr: Simple = "(ln (* (exp 4) (exp 6)))".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert!(result.is_integer());
        let ans = format!("{result}");
        assert_eq!(ans, "10");
    }

    #[test]
    /// Require log10(100) to retain integer two, distinct from natural-log dispatch.
    fn log10_parses_as_base10() {
        let empty = HashMap::new();
        let xpr: Simple = "(log10 100)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert!(result.is_integer());
        assert_eq!(format!("{result}"), "2");
    }

    #[test]
    /// Require log2(1024) to retain integer ten.
    fn log2_parses_as_base2() {
        let empty = HashMap::new();
        let xpr: Simple = "(log2 1024)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert!(result.is_integer());
        assert_eq!(format!("{result}"), "10");
    }

    #[test]
    /// Check inverse log/exp compositions equal exact integers and two invalid arities
    /// remain ParseError.
    fn exp2_and_exp10_parse_and_preserve_exact_results() {
        let empty = HashMap::new();

        let exp2: Simple = "(exp2 (log2 3))".parse().unwrap();
        assert_eq!(exp2.evaluate(&empty).unwrap(), Real::from(3_i32));

        let exp10: Simple = "(exp10 (log10 2))".parse().unwrap();
        assert_eq!(exp10.evaluate(&empty).unwrap(), Real::from(2_i32));

        for case in ["(exp2 )", "(exp10 1 2)"] {
            let expression: Simple = case.parse().unwrap();
            assert_eq!(expression.evaluate(&empty), Err(Problem::ParseError));
        }
    }

    #[test]
    /// Distinguish the negative log2 domain error from the two-operand arity error.
    fn log2_parser_rejects_bad_domain_and_arity() {
        let empty = HashMap::new();

        let negative: Simple = "(log2 -1)".parse().unwrap();
        assert_eq!(negative.evaluate(&empty), Err(Problem::NotANumber));

        let wrong_arity: Simple = "(log2 2 4)".parse().unwrap();
        assert_eq!(wrong_arity.evaluate(&empty), Err(Problem::ParseError));
    }

    #[test]
    /// Check multi-operand division is left-associative through its fixed pi/e/4 display.
    fn div_pi_e_4() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ pi e 4)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:.32e}");
        assert_eq!(ans, "2.88931837447730429477523295828174e-1");
    }

    #[test]
    /// Despite the historical name, check unary division computes reciprocal e by its
    /// scientific display.
    fn e_minus_one() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ e)".parse().unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:.32e}");
        assert_eq!(ans, "3.67879441171442321595523770161461e-1");
    }

    #[test]
    /// Square a long exact decimal and compare the requested fixed decimal view, without
    /// adopting display as source data.
    fn precision() {
        let empty = HashMap::new();
        let xpr: Simple =
            "(* 35088.93592003040493454779969771102629 35088.93592003040493454779969771102629)"
                .parse()
                .unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let ans = format!("{result:#.29}");
        assert_eq!(ans, "1231233424.00000000000000000000000000032");
    }

    #[test]
    /// Require a parsed tangent-ratio identity to equal exact -79/10.
    fn tan() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ (* (tan (* pi 3.8)) 7.9) (tan (/ pi 5)))"
            .parse()
            .unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        let m79: Real = "-7.9".parse().unwrap();
        assert_eq!(result, m79);
    }

    #[test]
    /// Exercise delegated special functions using three distinct expectation styles: fixed
    /// scientific strings,
    /// scaled f64 tolerances and fixed decimal strings. These are finite
    /// presentation/numeric
    /// fixtures, not universal exact-value certificates or independent kernel proofs.
    fn normal_functions_evaluate() {
        let empty = HashMap::new();
        for (case, expected) in [
            ("(erf 1)", "8.42700792949714869341220635082609e-1"),
            ("(erfc 1)", "1.57299207050285130658779364917391e-1"),
            ("(erfcx 1)", "4.27583576155807004410750344490515e-1"),
            ("(dnorm 0)", "3.98942280401432677939946059934382e-1"),
            ("(pnorm 1)", "8.41344746068542948585232545632038e-1"),
            ("(normal_sf 1)", "1.58655253931457051414767454367962e-1"),
            ("(pnorm_upper 1)", "1.58655253931457051414767454367962e-1"),
            (
                "(normal_interval 0 1)",
                "3.41344746068542948585232545632038e-1",
            ),
            ("(pnorm_diff 0 1)", "3.41344746068542948585232545632038e-1"),
            ("(log_pnorm 0)", "-6.93147180559945309417232121458177e-1"),
            (
                "(log_normal_sf 0)",
                "-6.93147180559945309417232121458177e-1",
            ),
            ("(log_dnorm 0)", "-9.18938533204672741780329736405618e-1"),
            ("(qnorm 975/1000)", "1.95996398454005423552459443052055e0"),
            (
                "(qnorm_upper 25/1000)",
                "1.95996398454005423552459443052055e0",
            ),
        ] {
            let xpr: Simple = case.parse().unwrap();
            let result = xpr.evaluate(&empty).unwrap();
            assert_eq!(format!("{result:.32e}"), expected, "{case}");
        }

        for (case, expected, tolerance) in [
            ("(normal_pdf 5 2 3)", 0.08065690817304778, 1e-15),
            ("(normal_cdf 5 2 3)", 0.8413447460685429, 1e-15),
            ("(normal_survival 5 2 3)", 0.15865525393145707, 1e-15),
            ("(normal_quantile 975/1000 2 3)", 7.879891953620163, 1e-14),
            ("(normal_mills 1)", 0.6556795424187986, 1e-15),
            ("(normal_hazard 1)", 1.525135276160981, 1e-15),
            ("(normal_log_hazard 1)", 0.4220831118045907, 1e-15),
            ("(normal_inverse_mills 1)", 0.2875999709391784, 1e-15),
            ("(dnorm_derivative 1 1)", -0.24197072451914337, 1e-15),
            ("(gaussian_derivative 3 1)", 0.48394144903828673, 1e-15),
            ("(normal_interval_moment 0 1 1)", 0.15697155588228934, 1e-15),
            ("(normal_interval_moment 0 1 2)", 0.09937402154939956, 1e-15),
            ("(regularized_gamma_p 3/2 1)", 0.4275932955291202, 1e-15),
            ("(regularized_gamma_q 3/2 1)", 0.5724067044708798, 1e-15),
            ("(chi_square_cdf 2 2)", 0.6321205588285577, 1e-15),
            ("(chi_square_sf 1 1)", 0.31731050786291404, 1e-15),
        ] as [(&str, f64, f64); 16]
        {
            let xpr: Simple = case.parse().unwrap();
            let actual = xpr.evaluate(&empty).unwrap().to_f64_lossy().unwrap();
            let scale = expected.abs().max(1.0);
            assert!(
                (actual - expected).abs() <= tolerance * scale,
                "actual {actual}, expected {expected}, tolerance {tolerance}, case {case}"
            );
        }

        for (case, expected) in [
            (
                "(truncated_normal_mean 0 1)",
                "0.45986222928642650033302670255646",
            ),
            (
                "(truncated_normal_variance 0 1)",
                "0.07965182484851131233334055314679",
            ),
        ] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(
                format!("{:#}", xpr.evaluate(&empty).unwrap()),
                expected,
                "{case}"
            );
        }
    }

    #[test]
    /// Check exact endpoint/identity and rational-composition cases, then preserve domain,
    /// unsupported-parameter, pole, resource-guard and denominator failure categories. The
    /// current NotANumber/Exhausted cases document kernel restrictions, not full
    /// mathematical support.
    fn normal_functions_exact_cases_and_domains() {
        let empty = HashMap::new();

        let erf_zero: Simple = "(erf 0)".parse().unwrap();
        assert!(erf_zero.evaluate(&empty).unwrap().definitely_zero());

        let erfc_zero: Simple = "(erfc 0)".parse().unwrap();
        assert_eq!(erfc_zero.evaluate(&empty).unwrap(), Real::one());

        let erfcx_zero: Simple = "(erfcx 0)".parse().unwrap();
        assert_eq!(erfcx_zero.evaluate(&empty).unwrap(), Real::one());

        let pnorm_zero: Simple = "(pnorm 0)".parse().unwrap();
        assert_eq!(
            pnorm_zero.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let normal_sf_zero: Simple = "(normal_sf 0)".parse().unwrap();
        assert_eq!(
            normal_sf_zero.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let normal_interval_zero: Simple = "(normal_interval 1 1)".parse().unwrap();
        assert!(
            normal_interval_zero
                .evaluate(&empty)
                .unwrap()
                .definitely_zero()
        );

        let qnorm_half: Simple = "(qnorm 1/2)".parse().unwrap();
        assert!(qnorm_half.evaluate(&empty).unwrap().definitely_zero());

        let erfinv_zero: Simple = "(erfinv 0)".parse().unwrap();
        assert!(erfinv_zero.evaluate(&empty).unwrap().definitely_zero());

        let erfcinv_one: Simple = "(erfcinv 1)".parse().unwrap();
        assert!(erfcinv_one.evaluate(&empty).unwrap().definitely_zero());

        let qnorm_upper_half: Simple = "(qnorm_upper 1/2)".parse().unwrap();
        assert!(qnorm_upper_half.evaluate(&empty).unwrap().definitely_zero());

        let normal_cdf_mean: Simple = "(normal_cdf 2 2 3)".parse().unwrap();
        assert_eq!(
            normal_cdf_mean.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let normal_survival_mean: Simple = "(normal_survival 2 2 3)".parse().unwrap();
        assert_eq!(
            normal_survival_mean.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let normal_quantile_half: Simple = "(normal_quantile 1/2 2 3)".parse().unwrap();
        assert_eq!(
            normal_quantile_half.evaluate(&empty).unwrap(),
            Real::from(2_i32)
        );

        let hermite: Simple = "(hermite_probabilists 3 2)".parse().unwrap();
        assert_eq!(hermite.evaluate(&empty).unwrap(), Real::from(2_i32));

        let standard_moment: Simple = "(standard_normal_moment 6)".parse().unwrap();
        assert_eq!(
            standard_moment.evaluate(&empty).unwrap(),
            Real::from(15_i32)
        );

        let ln_1p_zero: Simple = "(ln_1p 0)".parse().unwrap();
        assert!(ln_1p_zero.evaluate(&empty).unwrap().definitely_zero());

        let log1p_zero: Simple = "(log1p 0)".parse().unwrap();
        assert!(log1p_zero.evaluate(&empty).unwrap().definitely_zero());

        let ln_1m_zero: Simple = "(ln_1m 0)".parse().unwrap();
        assert!(ln_1m_zero.evaluate(&empty).unwrap().definitely_zero());

        let log1m_zero: Simple = "(log1m 0)".parse().unwrap();
        assert!(log1m_zero.evaluate(&empty).unwrap().definitely_zero());

        let expm1_zero: Simple = "(expm1 0)".parse().unwrap();
        assert!(expm1_zero.evaluate(&empty).unwrap().definitely_zero());

        let logaddexp_zeroes: Simple = "(logaddexp 0 0)".parse().unwrap();
        assert_eq!(
            logaddexp_zeroes.evaluate(&empty).unwrap(),
            Real::from(2_i32).ln().unwrap()
        );

        let logsubexp_ln2: Simple = "(logsubexp (ln 2) 0)".parse().unwrap();
        let logsubexp_ln2 = logsubexp_ln2
            .evaluate(&empty)
            .unwrap()
            .to_f64_lossy()
            .unwrap();
        assert!(logsubexp_ln2.abs() < 1e-14);

        let logit_half: Simple = "(logit 1/2)".parse().unwrap();
        assert!(logit_half.evaluate(&empty).unwrap().definitely_zero());

        let sigmoid_zero: Simple = "(sigmoid 0)".parse().unwrap();
        assert_eq!(
            sigmoid_zero.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let sqrt1pm1_zero: Simple = "(sqrt1pm1 0)".parse().unwrap();
        assert!(sqrt1pm1_zero.evaluate(&empty).unwrap().definitely_zero());

        let sqrt1m1_zero: Simple = "(sqrt1m1 0)".parse().unwrap();
        assert!(sqrt1m1_zero.evaluate(&empty).unwrap().definitely_zero());

        let floor_certified: Simple = "(floor_certified 7/3)".parse().unwrap();
        assert_eq!(floor_certified.evaluate(&empty).unwrap(), Real::from(2_i32));

        let ceil_certified: Simple = "(ceil_certified 7/3)".parse().unwrap();
        assert_eq!(ceil_certified.evaluate(&empty).unwrap(), Real::from(3_i32));

        let round_certified: Simple = "(round_certified -1/2)".parse().unwrap();
        assert_eq!(
            round_certified.evaluate(&empty).unwrap(),
            Real::from(-1_i32)
        );

        let trunc_certified: Simple = "(trunc_certified -7/3)".parse().unwrap();
        assert_eq!(
            trunc_certified.evaluate(&empty).unwrap(),
            Real::from(-2_i32)
        );

        let fract_certified: Simple = "(fract_certified 7/3)".parse().unwrap();
        assert_eq!(
            fract_certified.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 3).unwrap())
        );

        let rem_euclid_certified: Simple = "(rem_euclid_certified -7 3)".parse().unwrap();
        assert_eq!(
            rem_euclid_certified.evaluate(&empty).unwrap(),
            Real::from(2_i32)
        );

        let sin_pi_sixth: Simple = "(sin_pi 1/6)".parse().unwrap();
        assert_eq!(
            sin_pi_sixth.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let cos_pi_third: Simple = "(cos_pi 1/3)".parse().unwrap();
        assert_eq!(
            cos_pi_third.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let tan_pi_quarter: Simple = "(tan_pi 1/4)".parse().unwrap();
        assert_eq!(tan_pi_quarter.evaluate(&empty).unwrap(), Real::one());

        let sinc_zero: Simple = "(sinc 0)".parse().unwrap();
        assert_eq!(sinc_zero.evaluate(&empty).unwrap(), Real::one());

        let sinc_pi_zero: Simple = "(sinc_pi 0)".parse().unwrap();
        assert_eq!(sinc_pi_zero.evaluate(&empty).unwrap(), Real::one());

        let sinc_pi_half: Simple = "(sinc_pi 1/2)".parse().unwrap();
        assert_eq!(
            sinc_pi_half.evaluate(&empty).unwrap(),
            (Real::from(2_i32) / Real::pi()).unwrap()
        );

        let cosc_zero: Simple = "(cosc 0)".parse().unwrap();
        assert_eq!(
            cosc_zero.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 2).unwrap())
        );

        let hypot2: Simple = "(hypot2 3 4)".parse().unwrap();
        assert_eq!(hypot2.evaluate(&empty).unwrap(), Real::from(5_i32));

        let hypot3: Simple = "(hypot3 2 3 6)".parse().unwrap();
        assert_eq!(hypot3.evaluate(&empty).unwrap(), Real::from(7_i32));

        let hypot_minus: Simple = "(hypot_minus 3 4)".parse().unwrap();
        assert_eq!(hypot_minus.evaluate(&empty).unwrap(), Real::from(2_i32));

        let mul_add: Simple = "(mul_add 2 3 4)".parse().unwrap();
        assert_eq!(mul_add.evaluate(&empty).unwrap(), Real::from(10_i32));

        let sum_products: Simple = "(sum_products 1 2 3 4 5 6)".parse().unwrap();
        assert_eq!(sum_products.evaluate(&empty).unwrap(), Real::from(44_i32));

        let diff_of_products: Simple = "(diff_of_products 2 5 3 4)".parse().unwrap();
        assert_eq!(
            diff_of_products.evaluate(&empty).unwrap(),
            Real::from(-2_i32)
        );

        let eval_poly: Simple = "(eval_poly 2 1 2 3)".parse().unwrap();
        assert_eq!(eval_poly.evaluate(&empty).unwrap(), Real::from(17_i32));

        let eval_rational_poly: Simple = "(eval_rational_poly 2 2 1 1 1 -1)".parse().unwrap();
        assert_eq!(
            eval_rational_poly.evaluate(&empty).unwrap(),
            Real::from(-3_i32)
        );

        let cbrt: Simple = "(cbrt -27)".parse().unwrap();
        assert_eq!(cbrt.evaluate(&empty).unwrap(), Real::from(-3_i32));

        let root_n: Simple = "(root_n 81 4)".parse().unwrap();
        assert_eq!(root_n.evaluate(&empty).unwrap(), Real::from(3_i32));

        let pow_rational: Simple = "(pow_rational -8 2/3)".parse().unwrap();
        assert_eq!(pow_rational.evaluate(&empty).unwrap(), Real::from(4_i32));

        let gamma_integer: Simple = "(gamma 5)".parse().unwrap();
        assert_eq!(gamma_integer.evaluate(&empty).unwrap(), Real::from(24_i32));

        let beta_integer: Simple = "(beta 2 3)".parse().unwrap();
        assert_eq!(
            beta_integer.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(1, 12).unwrap())
        );

        let regularized_beta: Simple = "(regularized_beta 2 3 1/2)".parse().unwrap();
        assert_eq!(
            regularized_beta.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(11, 16).unwrap())
        );

        let regularized_beta_q: Simple = "(regularized_beta_q 2 3 1/2)".parse().unwrap();
        assert_eq!(
            regularized_beta_q.evaluate(&empty).unwrap(),
            Real::new(Rational::fraction(5, 16).unwrap())
        );

        let gamma_zero: Simple = "(regularized_gamma_p 1 0)".parse().unwrap();
        assert!(gamma_zero.evaluate(&empty).unwrap().definitely_zero());

        let gamma_q_zero: Simple = "(regularized_gamma_q 1 0)".parse().unwrap();
        assert_eq!(gamma_q_zero.evaluate(&empty).unwrap(), Real::one());

        for case in [
            "(qnorm 0)",
            "(qnorm 1)",
            "(qnorm -1)",
            "(qnorm 2)",
            "(erfinv 1)",
            "(erfinv -1)",
            "(erfcinv 0)",
            "(erfcinv 2)",
            "(qnorm_upper 0)",
            "(qnorm_upper 1)",
            "(normal_pdf 5 0 0)",
            "(normal_cdf 5 0 -1)",
            "(normal_survival 5 0 -1)",
            "(normal_quantile 1/2 0 0)",
            "(hermite_probabilists -1 2)",
            "(hermite_probabilists 3/2 2)",
            "(dnorm_derivative -1 1)",
            "(gaussian_derivative 3/2 1)",
            "(standard_normal_moment -1)",
            "(standard_normal_moment 3/2)",
            "(normal_interval_moment 0 1 -1)",
            "(normal_interval_moment 0 1 3/2)",
            "(normal_interval_moment 2 1 1)",
            "(truncated_normal_mean 1 1)",
            "(truncated_normal_variance 2 1)",
            "(ln_1p -1)",
            "(log1p -2)",
            "(ln_1m 1)",
            "(log1m 2)",
            "(logsubexp 0 0)",
            "(logsubexp 0 1)",
            "(logit 0)",
            "(logit 1)",
            "(tan_pi 1/2)",
            "(rem_euclid_certified 7 0)",
            "(rem_euclid_certified 7 -3)",
            "(gamma 0)",
            "(gamma 1/3)",
            "(lgamma 0)",
            "(beta 0 1)",
            "(beta 1/3 1)",
            "(regularized_beta 0 1 1/2)",
            "(regularized_beta 1 1/3 1/2)",
            "(regularized_beta 1 1 -1)",
            "(regularized_beta_q 1 1 2)",
            "(regularized_gamma_p 0 1)",
            "(regularized_gamma_q 1/3 1)",
            "(regularized_gamma_p 1 -1)",
            "(chi_square_cdf 1 0)",
            "(chi_square_sf -1 1)",
            "(root_n 16 0)",
        ] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::NotANumber), "{case}");
        }

        let negative_even_denominator_power: Simple = "(pow_rational -16 1/4)".parse().unwrap();
        assert_eq!(
            negative_even_denominator_power.evaluate(&empty),
            Err(Problem::NotAnInteger)
        );

        let even_negative_root: Simple = "(root_n -16 4)".parse().unwrap();
        assert_eq!(
            even_negative_root.evaluate(&empty),
            Err(Problem::SqrtNegative)
        );

        for case in ["(sqrt1pm1 -2)", "(sqrt1m1 2)"] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::SqrtNegative), "{case}");
        }

        for case in [
            "(pnorm 11)",
            "(normal_sf 11)",
            "(pnorm_upper 11)",
            "(normal_interval -11 0)",
            "(log_pnorm 11)",
            "(log_normal_sf 11)",
            "(normal_log_hazard 11)",
            "(normal_inverse_mills 11)",
            "(dnorm_derivative 1 11)",
            "(gaussian_derivative 1 11)",
            "(normal_interval_moment -11 0 1)",
            "(dnorm -600)",
        ] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::Exhausted), "{case}");
        }

        let reversed: Simple = "(normal_interval 2 1)".parse().unwrap();
        assert_eq!(reversed.evaluate(&empty), Err(Problem::NotANumber));

        let rational_poly_zero_denominator: Simple =
            "(eval_rational_poly 2 1 1 -2 1)".parse().unwrap();
        assert_eq!(
            rational_poly_zero_denominator.evaluate(&empty),
            Err(Problem::DivideByZero)
        );
    }

    #[test]
    /// Require the fixed wrong-count/layout corpus to parse first and then return
    /// ParseError during evaluation.
    fn normal_function_wrong_arity_errors() {
        let empty = HashMap::new();
        for case in [
            "(erf )",
            "(erfc 1 2)",
            "(erfcx )",
            "(dnorm 0 1)",
            "(pnorm )",
            "(normal_sf )",
            "(pnorm_upper 1 2)",
            "(normal_interval 0)",
            "(pnorm_diff 0 1 2)",
            "(log_pnorm )",
            "(log_normal_sf 0 1)",
            "(log_dnorm )",
            "(ln_1m )",
            "(logaddexp 1)",
            "(logsubexp 1)",
            "(sin_pi )",
            "(cos_pi 0 1)",
            "(tan_pi )",
            "(sinc )",
            "(sinc_pi 0 1)",
            "(cosc )",
            "(sqrt1pm1 )",
            "(sqrt1m1 0 1)",
            "(floor_certified )",
            "(ceil_certified 1 2)",
            "(round_certified )",
            "(trunc_certified 1 2)",
            "(fract_certified )",
            "(rem_euclid_certified 1)",
            "(hypot_minus 3)",
            "(hypot2 3)",
            "(hypot3 1 2)",
            "(mul_add 1 2)",
            "(sum_products 1 2 3)",
            "(diff_of_products 1 2 3)",
            "(eval_poly )",
            "(eval_poly 2)",
            "(eval_rational_poly )",
            "(eval_rational_poly 2 3 1)",
            "(eval_rational_poly 2 2 1 1)",
            "(cbrt )",
            "(root_n 16)",
            "(pow_rational 16)",
            "(erfinv )",
            "(erfcinv 1 2)",
            "(qnorm 1/2 3/4)",
            "(qnorm_upper )",
            "(normal_pdf 5 2)",
            "(normal_cdf 5 2 3 4)",
            "(normal_survival 5)",
            "(normal_quantile 1/2 2)",
            "(normal_hazard )",
            "(normal_log_hazard 1 2)",
            "(normal_mills )",
            "(normal_inverse_mills 1 2)",
            "(hermite_probabilists 3)",
            "(dnorm_derivative 1)",
            "(gaussian_derivative 1 1 1)",
            "(standard_normal_moment )",
            "(normal_interval_moment 0 1)",
            "(truncated_normal_mean 0)",
            "(truncated_normal_variance 0 1 2)",
            "(gamma )",
            "(gamma 1 2)",
            "(lgamma )",
            "(lgamma 1 2)",
            "(beta 1)",
            "(beta 1 2 3)",
            "(ln_beta 1)",
            "(regularized_beta 1 1)",
            "(regularized_beta_q 1 1 1/2 1/3)",
            "(regularized_gamma_p 1)",
            "(regularized_gamma_q 1 2 3)",
            "(chi_square_cdf 1)",
            "(chi_square_sf 1 2 3)",
        ] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::ParseError), "{case}");
        }
    }

    #[test]
    /// Keep rejected inverse-function domains typed, including Infinity at both atanh
    /// endpoints.
    fn inverse_function_domain_errors_propagate() {
        let empty = HashMap::new();
        for case in [
            "(asin 11/10)",
            "(acos -11/10)",
            "(asin (sqrt 2))",
            "(acos (sqrt 2))",
            "(acosh 0)",
            "(acosh -2)",
            "(atanh (sqrt 2))",
        ] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::NotANumber), "{case}");
        }

        for case in ["(atanh 1)", "(atanh -1)"] {
            let xpr: Simple = case.parse().unwrap();
            assert_eq!(xpr.evaluate(&empty), Err(Problem::Infinity), "{case}");
        }
    }

    #[test]
    /// Compare three valid nested inverse-function compositions with fixed scientific
    /// displays.
    fn inverse_function_nested_valid_values_evaluate() {
        let empty = HashMap::new();
        for (case, expected) in [
            ("(asinh (sqrt 2))", "1.14621583478058884390039365567401e0"),
            ("(acosh (sqrt 2))", "8.81373587019543025232609324979792e-1"),
            ("(atanh -1/2)", "-5.49306144334054845697622618461263e-1"),
        ] {
            let xpr: Simple = case.parse().unwrap();
            let result = xpr.evaluate(&empty).unwrap();
            assert_eq!(format!("{result:.32e}"), expected, "{case}");
        }
    }

    #[test]
    /// Require an arithmetic-only nested tree to equal exact 35/18.
    fn nested_exact_subexpressions() {
        let empty = HashMap::new();
        let xpr: Simple = "(/ (* (+ 1/2 1/3) (- 7/5 2/5)) (+ 1/7 2/7))"
            .parse()
            .unwrap();
        let result = xpr.evaluate(&empty).unwrap();
        assert_eq!(result, Real::new(Rational::fraction(35, 18).unwrap()));
    }

    #[test]
    /// Require rational symbol lookup and nested folding to produce exact one.
    fn exact_symbol_subexpressions() {
        let mut names = HashMap::new();
        names.insert(
            "x".to_string(),
            Real::new(Rational::fraction(3, 2).unwrap()),
        );
        names.insert(
            "y".to_string(),
            Real::new(Rational::fraction(5, 4).unwrap()),
        );
        let xpr: Simple = "(* (+ x 1/2) (/ y 5/2))".parse().unwrap();
        let result = xpr.evaluate(&names).unwrap();
        assert_eq!(result, Real::new(Rational::one()));
    }
}
