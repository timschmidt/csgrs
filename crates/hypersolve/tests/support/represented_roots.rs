//! Shared inputs and independent oracles for the represented-root suites.
//!
//! The checks replay local validation and independently verify the value
//! by exact evaluation or divisibility by a known polynomial factor,
//! certified `hyperreal` signs against its isolating interval, and a
//! test-local Sturm count for rational polynomials or Vieta’s relation for
//! quadratics with nonrational coefficients.

#![allow(dead_code)]

use std::cell::Cell;

use hyperreal::{Problem, Rational, Real, RealSign, ZeroKnowledge};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    ApproximationPolicy, DenseTensorPolynomial, FieldInvariantError, IsolatedRootInterval,
    PredicatePolicy, RealInterval, SelectedAlgebraContext, SymbolId,
    validate_algebraic_root_representation,
};

/// Lift a signed fixture integer into the exact scalar domain.
pub fn int(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact fraction. A zero denominator is a fixture error.
pub fn q(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).unwrap())
}

/// Use the principal real square root of a nonnegative fixture integer.
pub fn sqrt(value: i64) -> Real {
    Real::from(value).sqrt().unwrap()
}

/// Use the real cube root of a fixture integer, retaining an exact expression.
pub fn cbrt(value: i64) -> Real {
    Real::from(value).cbrt().unwrap()
}

/// `sin(1)^2 + cos(1)^2 - 1`: exactly zero by the Pythagorean identity, but
/// not structurally recognized, so STRICT predicates cannot decide its sign.
pub fn unknown_zero() -> Real {
    let sine = Real::from(1).sin();
    let cosine = Real::from(1).cos();
    &sine * &sine + &cosine * &cosine - Real::from(1)
}

/// Lift coefficients in their supplied order, including stored zero terms.
pub fn ints(values: &[i64]) -> Vec<Real> {
    values.iter().copied().map(Real::from).collect()
}

/// A selected root with the given defining polynomial and isolator. The
/// stored validation is recomputed and may be invalid.
pub fn unchecked_root(
    coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
) -> AlgebraicRootRepresentation {
    let mut root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: coefficients,
        interval: IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    root
}

/// A valid selected root whose isolation is proved by the test-local Sturm
/// chain before it is used as an input.
pub fn root(coefficients: &[i64], lower: Real, upper: Real) -> AlgebraicRootRepresentation {
    let root = unchecked_root(ints(coefficients), lower, upper);
    assert!(root.is_valid(), "{:?}", root.validation);
    let polynomial = coefficients
        .iter()
        .map(|coefficient| Rational::new(*coefficient))
        .collect::<Vec<_>>();
    assert_eq!(
        sturm_root_count(
            &polynomial,
            &rational(&root.interval.lower),
            &rational(&root.interval.upper)
        ),
        1,
        "test input must isolate one root"
    );
    root
}

/// A selected root isolated by the degenerate interval `[value, value]`
/// without an exact point witness; `value` must be a root of `coefficients`.
pub fn point_isolator(coefficients: &[i64], value: Real) -> AlgebraicRootRepresentation {
    let root = unchecked_root(ints(coefficients), value.clone(), value);
    assert!(root.is_valid(), "{:?}", root.validation);
    assert!(root.exact_point_witness().is_none());
    root
}

/// A selected root whose payload fails structural validation: its claimed
/// distinct-root count is two.
pub fn non_unit_root() -> AlgebraicRootRepresentation {
    let mut root = unchecked_root(ints(&[-2, 0, 1]), int(-2), int(2));
    root.interval.distinct_root_count = 2;
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert_eq!(
        root.validation.status,
        AlgebraicRootValidationStatus::NonUnitIsolation
    );
    root
}

/// Select the positive root of x² − 2 between one and two.
pub fn sqrt2() -> AlgebraicRootRepresentation {
    root(&[-2, 0, 1], int(1), int(2))
}

/// Select the negative conjugate of √2 between minus two and minus one.
pub fn negative_sqrt2() -> AlgebraicRootRepresentation {
    root(&[-2, 0, 1], int(-2), int(-1))
}

/// Isolate the positive root of x² − 3 with rational endpoints.
pub fn sqrt3() -> AlgebraicRootRepresentation {
    root(&[-3, 0, 1], int(1), int(2))
}

/// Isolate the real root of x³ − 2 between one and two.
pub fn cbrt2() -> AlgebraicRootRepresentation {
    root(&[-2, 0, 0, 1], int(1), int(2))
}

/// `sqrt(2)` selected from `(x^2 - 2)(x - 3)`, a different defining
/// polynomial for the same algebraic number.
pub fn sqrt2_from_cubic() -> AlgebraicRootRepresentation {
    root(&[6, -2, -3, 1], int(1), int(2))
}

/// Retain a known scalar as a point witness, using a rational quadratic
/// equation when its quadratic normal form has a nonzero radical term.
pub fn exact(value: &Real) -> AlgebraicRootRepresentation {
    AlgebraicRootRepresentation::from_exact_value(value).unwrap()
}

/// Extract an exact rational normal form, failing the test if unavailable.
pub fn rational(value: &Real) -> Rational {
    value
        .exact_rational_normal_form()
        .unwrap_or_else(|| panic!("{value} is not an exact rational"))
}

/// Certified sign from `hyperreal`, independent of Hypersolve's predicates.
pub fn certified_sign(value: &Real) -> RealSign {
    if value.zero_status() == ZeroKnowledge::Zero {
        return RealSign::Zero;
    }
    value
        .certified_sign_until(-2048)
        .sign()
        .unwrap_or_else(|| panic!("the oracle could not certify the sign of {value}"))
}

/// Require structural knowledge of zero without a numerical tolerance.
pub fn assert_exact_zero(value: &Real) {
    assert_eq!(
        value.zero_status(),
        ZeroKnowledge::Zero,
        "{value} is not exactly zero"
    );
}

/// Require exact cancellation of the difference of two expected scalars.
pub fn assert_equal(left: &Real, right: &Real) {
    assert_exact_zero(&(left - right));
}

/// Strict order `lower < value < upper`, certified by `hyperreal`.
pub fn assert_strictly_between(value: &Real, lower: &Real, upper: &Real) {
    assert_eq!(certified_sign(&(value - lower)), RealSign::Positive);
    assert_eq!(certified_sign(&(upper - value)), RealSign::Positive);
}

/// The closed interval contains `value`.
pub fn assert_encloses(interval: &RealInterval, value: &Real) {
    assert_ne!(
        certified_sign(&(value - &interval.lower)),
        RealSign::Negative
    );
    assert_ne!(
        certified_sign(&(&interval.upper - value)),
        RealSign::Negative
    );
}

/// Drop trailing zero coefficients. The empty vector denotes the zero polynomial.
fn trim(mut polynomial: Vec<Rational>) -> Vec<Rational> {
    while polynomial.last().is_some_and(Rational::is_zero) {
        polynomial.pop();
    }
    polynomial
}

/// Compute the rational long-division remainder for a nonzero divisor.
fn remainder(dividend: &[Rational], divisor: &[Rational]) -> Vec<Rational> {
    let divisor = trim(divisor.to_vec());
    let mut remainder = trim(dividend.to_vec());
    let leading = divisor.last().expect("nonzero divisor").clone();
    while remainder.len() >= divisor.len() {
        let shift = remainder.len() - divisor.len();
        let factor = remainder.last().unwrap() / &leading;
        for (index, coefficient) in divisor.iter().enumerate() {
            remainder[shift + index] = &remainder[shift + index] - &(&factor * coefficient);
        }
        remainder.pop();
        remainder = trim(remainder);
    }
    remainder
}

/// Differentiate ascending-power coefficients over the rationals.
fn derivative(polynomial: &[Rational]) -> Vec<Rational> {
    polynomial
        .iter()
        .enumerate()
        .skip(1)
        .map(|(power, coefficient)| coefficient * &Rational::new(power as i64))
        .collect()
}

/// Evaluate an ascending-power polynomial at an exact rational by Horner’s rule.
fn evaluate_rational(polynomial: &[Rational], point: &Rational) -> Rational {
    polynomial
        .iter()
        .rev()
        .fold(Rational::zero(), |value, coefficient| {
            &(&value * point) + coefficient
        })
}

/// Count adjacent sign changes in the evaluated Sturm chain after skipping zeros.
fn sign_variations(chain: &[Vec<Rational>], point: &Rational) -> usize {
    let signs = chain
        .iter()
        .map(|polynomial| evaluate_rational(polynomial, point))
        .filter(|value| !value.is_zero())
        .map(|value| value.is_positive())
        .collect::<Vec<_>>();
    signs.windows(2).filter(|pair| pair[0] != pair[1]).count()
}

/// Divide out every factor (x − point) by synthetic division. The caller
/// supplies a nonzero trimmed polynomial. Return whether the endpoint was a root.
fn remove_endpoint_root(polynomial: &mut Vec<Rational>, point: &Rational) -> bool {
    let mut found = false;
    while polynomial.len() > 1 && evaluate_rational(polynomial, point).is_zero() {
        let mut carry = polynomial.pop().unwrap();
        for coefficient in polynomial.iter_mut().rev() {
            let next = &*coefficient + &(&carry * point);
            *coefficient = carry;
            carry = next;
        }
        assert!(carry.is_zero());
        found = true;
    }
    found
}

/// Distinct real roots of a rational polynomial in `(lower, upper]`, by a
/// Sturm chain written only for these tests.
pub fn sturm_root_count(polynomial: &[Rational], lower: &Rational, upper: &Rational) -> usize {
    let mut polynomial = trim(polynomial.to_vec());
    assert!(!polynomial.is_empty() && lower <= upper);
    if lower == upper {
        return 0;
    }
    remove_endpoint_root(&mut polynomial, lower);
    let include_upper = usize::from(remove_endpoint_root(&mut polynomial, upper));
    let mut chain = vec![polynomial.clone(), trim(derivative(&polynomial))];
    while chain.last().is_some_and(|last| !last.is_empty()) {
        let length = chain.len();
        let next = remainder(&chain[length - 2], &chain[length - 1])
            .into_iter()
            .map(|coefficient| -coefficient)
            .collect::<Vec<_>>();
        chain.push(trim(next));
    }
    chain.pop();
    sign_variations(&chain, lower) - sign_variations(&chain, upper) + include_upper
}

/// Independent oracle that `representation` selects exactly `value`:
/// structural validation, exact polynomial replay at `value`, certified
/// containment in the isolator, and uniqueness of that root inside it.
pub fn assert_selects(representation: &AlgebraicRootRepresentation, value: &Real) {
    assert_selects_impl(representation, value, None);
}

/// Check a value whose exact polynomial replay may resist simplification.
/// The fixture must derive a rational factor with `value` as a simple root,
/// in ascending powers. The factor can be reducible, as for sums of radicals
/// with square radicands. For a rational defining polynomial, verify exact
/// divisibility and an endpoint zero or sign change in a certified enclosure.
/// The sign test alone cannot establish the fixture's algebraic identity.
pub fn assert_selects_root_of(
    representation: &AlgebraicRootRepresentation,
    value: &Real,
    factor: &[i64],
) {
    let factor = factor
        .iter()
        .map(|coefficient| Rational::new(*coefficient))
        .collect::<Vec<_>>();
    assert_selects_impl(representation, value, Some(&factor));
}

/// [`assert_selects_root_of`] with arbitrary rational coefficients.
pub fn assert_selects_root_of_rationals(
    representation: &AlgebraicRootRepresentation,
    value: &Real,
    factor: &[Rational],
) {
    assert_selects_impl(representation, value, Some(factor));
}

/// Check the defining relation, point incidence and root ownership for one selection.
fn assert_selects_impl(
    representation: &AlgebraicRootRepresentation,
    value: &Real,
    factor: Option<&[Rational]>,
) {
    match check_selection(representation, value, factor) {
        Ok(()) => {}
        Err(OwnershipError::ExcludedLowerEndpoint) => {
            panic!("the expected value is the excluded lower endpoint")
        }
        Err(OwnershipError::RootCount(count)) => panic!("owned distinct-root count: {count}"),
    }
}

/// Two failures deliberately exercised on targets without panic unwinding.
#[derive(Debug, PartialEq, Eq)]
pub enum OwnershipError {
    /// The expected value is not strictly above an unwitnessed lower bound.
    ExcludedLowerEndpoint,
    /// The number of owned rational-polynomial roots differs from one.
    RootCount(
        /// Distinct roots including the lower endpoint only for closed brackets.
        usize,
    ),
}

/// Run the same selection oracle on positive and negative fixtures. Return
/// the two ownership failures under test. Invalid structure, failed incidence,
/// inconclusive signs and the other violated invariants still panic.
pub fn check_selection(
    representation: &AlgebraicRootRepresentation,
    value: &Real,
    factor: Option<&[Rational]>,
) -> Result<(), OwnershipError> {
    assert!(representation.is_valid(), "{:?}", representation.validation);
    assert_eq!(
        validate_algebraic_root_representation(representation, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid
    );
    assert_eq!(representation.interval.distinct_root_count, 1);
    let coefficients = &representation.polynomial_coefficients;
    let rational_polynomial = coefficients
        .iter()
        .map(Real::exact_rational_normal_form)
        .collect::<Option<Vec<_>>>();
    match (factor, &rational_polynomial) {
        (Some(factor), Some(polynomial)) => {
            let [below, above] = value.certified_rational_interval(-512).unwrap();
            let below = evaluate_rational(factor, &below);
            let above = evaluate_rational(factor, &above);
            assert!(
                below.is_zero() || above.is_zero() || below.is_positive() != above.is_positive(),
                "the supplied factor does not vanish near {value}"
            );
            assert!(
                remainder(polynomial, factor).is_empty(),
                "the supplied factor for {value} does not divide the defining polynomial"
            );
        }
        _ => assert_exact_zero(&Real::eval_poly(coefficients, value)),
    }
    let interval = RealInterval {
        lower: representation.interval.lower.clone(),
        upper: representation.interval.upper.clone(),
    };
    assert_encloses(&interval, value);
    let witness = representation.exact_point_witness();
    if let Some(point) = witness {
        assert_equal(point, value);
    }
    if certified_sign(&(&interval.upper - &interval.lower)) == RealSign::Zero {
        return Ok(()); // Polynomial incidence and singleton containment were checked above.
    }
    if witness.is_none() && certified_sign(&(value - &interval.lower)) != RealSign::Positive {
        return Err(OwnershipError::ExcludedLowerEndpoint);
    }
    if let Some(polynomial) = rational_polynomial {
        let [lower, _] = interval.lower.certified_rational_interval(-160).unwrap();
        let [_, upper] = interval.upper.certified_rational_interval(-160).unwrap();
        let include_lower = witness.is_some() && evaluate_rational(&polynomial, &lower).is_zero();
        let count = sturm_root_count(&polynomial, &lower, &upper) + usize::from(include_lower);
        if count != 1 {
            return Err(OwnershipError::RootCount(count));
        }
    } else if coefficients.len() != 2 {
        // A quadratic over an irrational coefficient field has at most one other root.
        assert_eq!(coefficients.len(), 3, "oracle supports linear or quadratic");
        let other = -(&coefficients[1] / &coefficients[2]).unwrap() - value;
        let lower_order = certified_sign(&(&other - &interval.lower));
        assert!(
            lower_order == RealSign::Negative
                || (lower_order == RealSign::Zero && witness.is_none())
                || certified_sign(&(&other - &interval.upper)) == RealSign::Positive
                || certified_sign(&(&other - value)) == RealSign::Zero,
            "a second root lies in the isolator"
        );
    }
    Ok(())
}

/// Extract a decided result and report any unexpected uncertainty.
pub fn decided<T: std::fmt::Debug>(classification: Classification<T>) -> T {
    match classification {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("expected a decided value, got {reason:?}"),
    }
}

/// Extract the precise blocker so each failure assertion can distinguish its cause.
pub fn uncertain<T: std::fmt::Debug>(classification: Classification<T>) -> UncertaintyReason {
    match classification {
        Classification::Decided(value) => panic!("expected uncertainty, got {value:?}"),
        Classification::Uncertain(reason) => reason,
    }
}

/// Dense tensor helper in row-major order.
pub fn tensor(dimensions: &[usize], coefficients: Vec<Real>) -> DenseTensorPolynomial {
    DenseTensorPolynomial::try_new(dimensions.to_vec(), coefficients).unwrap()
}

/// `coefficients` on `axis` of a rank-`rank` tensor.
pub fn on_axis(rank: usize, axis: usize, coefficients: Vec<Real>) -> DenseTensorPolynomial {
    DenseTensorPolynomial::from_axis_polynomial(rank, axis, &coefficients).unwrap()
}

/// Embed a constant on the first axis of a positive-rank tensor.
pub fn constant(rank: usize, value: Real) -> DenseTensorPolynomial {
    on_axis(rank, 0, vec![value])
}

/// Exact evaluation of a dense tensor at a point, written for these tests.
pub fn evaluate_tensor(polynomial: &DenseTensorPolynomial, point: &[Real]) -> Real {
    let dimensions = polynomial.dimensions();
    assert_eq!(dimensions.len(), point.len());
    let mut total = Real::zero();
    for (flat, coefficient) in polynomial.coefficients().iter().enumerate() {
        let mut remaining = flat;
        let mut term = coefficient.clone();
        for axis in (0..dimensions.len()).rev() {
            let exponent = remaining % dimensions[axis];
            remaining /= dimensions[axis];
            for _ in 0..exponent {
                term = &term * &point[axis];
            }
        }
        total += term;
    }
    total
}

/// Which approximation protocol a test policy follows.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mode {
    /// Certified STRICT decisions only.
    Strict,
    /// `APPROXIMATE_512` selected and consumable.
    Approximate,
    /// `APPROXIMATE_512` selected, inside a pass that forbids consuming it.
    StrictPassOfApproximate,
}

/// A recording approximation policy.
#[derive(Debug)]
pub struct Policy {
    /// Selects the protocol whose permitted terminals this fixture records.
    pub mode: Mode,
    /// Number of approximation notifications received by this policy instance.
    pub observed: Cell<usize>,
}

impl Policy {
    /// Start the chosen protocol with zero recorded approximation receipts.
    pub fn new(mode: Mode) -> Self {
        Self {
            mode,
            observed: Cell::new(0),
        }
    }
}

impl ApproximationPolicy for Policy {
    /// Both approximate modes select the 512-bit protocol.
    fn selects_approximate_512(&self) -> bool {
        self.mode != Mode::Strict
    }

    /// Only the unrestricted approximate mode can consume the terminal.
    fn permits_approximate_512(&self) -> bool {
        self.mode == Mode::Approximate
    }

    /// Record one consumed approximate terminal.
    fn observe_approximate_512(&self) {
        self.observed.set(self.observed.get() + 1);
    }
}

/// The context's one-root sign authority.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Authority {
    /// Declines every query, leaving the decision to Hypersolve.
    Defer,
    /// Returns a typed resource refusal from the specialized authority.
    Refuse(
        /// Reason injected into the authority response to test propagation through the caller.
        UncertaintyReason,
    ),
    /// Fails with a typed context error.
    Fail,
}

/// Failures exposed by the selected-algebra context during a test.
#[derive(Debug, PartialEq)]
pub enum ContextError {
    /// Retains the diagnostic from an inconsistent selected-field construction.
    Invariant(
        /// Message carried by the failed field operation.
        String,
    ),
    /// Preserves the underlying scalar arithmetic failure.
    Scalar(
        /// Original error reported by hyperreal.
        Problem,
    ),
    /// Marks a deliberately failing one-root authority, independently of the polynomial.
    Authority,
}

impl From<FieldInvariantError> for ContextError {
    /// Keep the operation-specific invariant diagnostic in the test error.
    fn from(error: FieldInvariantError) -> Self {
        Self::Invariant(error.0)
    }
}

impl From<Problem> for ContextError {
    /// Wrap the original scalar problem for assertions about propagated errors.
    fn from(error: Problem) -> Self {
        Self::Scalar(error)
    }
}

/// A selected-algebra context with a recording policy and a configurable
/// one-root authority.
#[derive(Debug)]
pub struct Context {
    /// Controls approximate terminals and counts their consumption.
    pub policy: Policy,
    /// Determines how the specialized one-root sign query responds.
    pub authority: Authority,
    /// Reports whether the simulated context has a bounded exact predicate budget.
    pub bounded: bool,
    /// Number of requests reaching the specialized sign authority.
    pub authority_calls: Cell<usize>,
    /// Optional test hook run just before returning a one-root decision.
    pub on_authority_return: Option<fn()>,
}

impl Context {
    /// Create the configured context with fresh policy and authority counters.
    pub fn new(mode: Mode, authority: Authority, bounded: bool) -> Self {
        Self {
            policy: Policy::new(mode),
            authority,
            bounded,
            authority_calls: Cell::new(0),
            on_authority_return: None,
        }
    }

    /// Use exact-only decisions, a deferring authority and an unbounded pass.
    pub fn strict() -> Self {
        Self::new(Mode::Strict, Authority::Defer, false)
    }
}

impl ApproximationPolicy for Context {
    /// Read protocol selection from the recording policy.
    fn selects_approximate_512(&self) -> bool {
        self.policy.selects_approximate_512()
    }

    /// Ask the recording policy whether the active pass may consume approximation.
    fn permits_approximate_512(&self) -> bool {
        self.policy.permits_approximate_512()
    }

    /// Count the terminal on this context’s recording policy.
    fn observe_approximate_512(&self) {
        self.policy.observe_approximate_512();
    }
}

impl SelectedAlgebraContext for Context {
    /// Propagate selected-field, scalar and simulated authority errors through one type.
    type Error = ContextError;

    /// Recognize known zeros first, then try a sign certificate down to precision −256.
    fn real_sign(&self, value: &Real) -> Option<RealSign> {
        (value.zero_status() == ZeroKnowledge::Zero)
            .then_some(RealSign::Zero)
            .or_else(|| value.certified_sign_until(-256).sign())
    }

    /// Keep authority and budget settings, starting a fresh strict policy and counters.
    fn strict_counterpart(&self) -> Self {
        Self::new(Mode::Strict, self.authority, self.bounded)
    }

    /// Run the closure once under the mode already selected for the fixture.
    fn strict_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        evaluate()
    }

    /// Run the closure once. The fixture simulates budget availability through its flag.
    fn bounded_exact_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        evaluate()
    }

    /// Expose the configured budget flag to the predicate dispatcher.
    fn has_bounded_exact_predicate_budget(&self) -> bool {
        self.bounded
    }

    /// Count the call, then return predicate uncertainty or the configured authority error.
    fn univariate_sign_at_root(
        &self,
        _coefficients: &[Real],
        _root: &AlgebraicRootRepresentation,
    ) -> Result<Classification<RealSign>, ContextError> {
        self.authority_calls.set(self.authority_calls.get() + 1);
        if let Some(hook) = self.on_authority_return {
            hook();
        }
        match self.authority {
            Authority::Defer => Ok(Classification::Uncertain(UncertaintyReason::Predicate)),
            Authority::Refuse(reason) => Ok(Classification::Uncertain(reason)),
            Authority::Fail => Err(ContextError::Authority),
        }
    }
}
