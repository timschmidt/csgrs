//! Shared fixtures for the recursive quadratic field suites.
//!
//! Closed-form value oracles use independently constructed exact scalars and
//! STRICT comparisons. Other fixtures inspect retained identities, policy receipts and errors.
//! Each interval-only source has one root in its half-open interval, counted by
//! its Sturm chain before the local root evidence is validated.

use std::cell::Cell;
use std::cmp::Ordering;
use std::rc::Rc;
use triomphe::Arc;

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign};
use hyperreal::{Problem, Rational, Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::radical_expression::TwoSquareRootExpression;
use hypersolve::recursive_quadratic_field::*;
use hypersolve::selected_polynomial_field::SelectedPolynomialField;
use hypersolve::{
    AlgebraicRootRepresentation, AlgebraicRootValidationStatus, ApproximationPolicy,
    DenseTensorPolynomial, FieldInvariantError, IsolatedRootInterval, RealInterval,
    SelectedAlgebraContext, SymbolId, sign_at_selected_root,
    validate_algebraic_root_representation,
};

/// Require a completed classification before using a selected field or quotient.
pub fn decided<T: std::fmt::Debug>(value: Classification<T>) -> T {
    match value {
        Classification::Decided(value) => value,
        other => panic!("expected exact completion, got {other:?}"),
    }
}

/// Error type of the test evaluation context.
#[derive(Debug)]
pub enum TestError {
    /// A solver invariant failed on the retained field.
    Field(
        /// Original field diagnostic.
        FieldInvariantError,
    ),
    /// Hyperreal rejected a scalar operation.
    Problem(
        /// Original arithmetic category.
        Problem,
    ),
}

impl From<FieldInvariantError> for TestError {
    /// Retain the field error for inspection by the test.
    fn from(error: FieldInvariantError) -> Self {
        Self::Field(error)
    }
}

impl From<Problem> for TestError {
    /// Retain the scalar error for inspection by the test.
    fn from(error: Problem) -> Self {
        Self::Problem(error)
    }
}

/// How the context answers a univariate sign query at one selected root.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RootAuthority {
    /// Exact witness substitution or a Sturm-Tarski query on the isolator.
    Exact,
    /// Every query stays undecided, as a specialized authority may.
    Undecided,
    /// Return the storage failure a selected-root computation may encounter.
    StorageUnavailable,
}

/// Pass bookkeeping shared by a context and its strict counterpart.
#[derive(Debug, Default)]
pub struct PassState {
    /// Active nested passes suppressing the approximate terminal.
    strict_depth: Cell<usize>,
    /// Active bounded exact passes.
    bounded_depth: Cell<usize>,
    /// Number of terminal interpretations consumed through this context.
    approximations: Cell<usize>,
    /// Number of requests received by the univariate root authority.
    root_queries: Cell<usize>,
}

/// A minimal selected-algebra context. It selects either STRICT or
/// APPROXIMATE_512 and records every approximate decision it consumes.
/// Consuming an approximation inside a strict pass panics, so any test
/// that reaches such a decision fails loudly.
#[derive(Debug)]
pub struct TestContext {
    /// Whether this context selects the approximate policy outside strict passes.
    approximate: bool,
    /// Configured behavior for univariate sign queries.
    authority: RootAuthority,
    /// Counters and pass depths shared with the strict counterpart.
    state: Rc<PassState>,
}

impl TestContext {
    /// Construct a strict test context with exact root queries and fresh counters.
    pub fn strict() -> Self {
        Self {
            approximate: false,
            authority: RootAuthority::Exact,
            state: Rc::default(),
        }
    }

    /// Permit terminal decisions in a fresh context with exact root queries.
    pub fn approximate() -> Self {
        Self {
            approximate: true,
            authority: RootAuthority::Exact,
            state: Rc::default(),
        }
    }

    /// Select how the root authority answers while retaining the same pass counters.
    pub fn with_authority(mut self, authority: RootAuthority) -> Self {
        self.authority = authority;
        self
    }

    /// Read the shared count of consumed approximate terminals.
    pub fn approximations(&self) -> usize {
        self.state.approximations.get()
    }

    /// Read the shared count of root sign requests, including undecided ones.
    pub fn root_queries(&self) -> usize {
        self.state.root_queries.get()
    }

    /// Select the actual Hyperlimit policy for this nesting depth.
    fn policy(&self) -> PredicatePolicy {
        if self.permits_approximate_512() {
            PredicatePolicy::APPROXIMATE_512
        } else {
            PredicatePolicy::STRICT
        }
    }
}

/// Balance one pass-depth counter through normal return or unwinding.
struct DepthGuard<'a>(
    /// Counter incremented on entry and decremented on drop.
    &'a Cell<usize>,
);

impl<'a> DepthGuard<'a> {
    /// Increment the supplied pass depth and arrange to restore it at scope exit.
    fn enter(depth: &'a Cell<usize>) -> Self {
        depth.set(depth.get() + 1);
        Self(depth)
    }
}

impl Drop for DepthGuard<'_> {
    /// Restore the pass depth for enclosing queries.
    fn drop(&mut self) {
        self.0.set(self.0.get() - 1);
    }
}

impl ApproximationPolicy for TestContext {
    /// Report the policy chosen when this context was constructed.
    fn selects_approximate_512(&self) -> bool {
        self.approximate
    }

    /// Allow the selected terminal only outside all strict passes.
    fn permits_approximate_512(&self) -> bool {
        self.approximate && self.state.strict_depth.get() == 0
    }

    /// Record terminal consumption and fail the fixture if the active pass forbids it.
    fn observe_approximate_512(&self) {
        assert!(
            self.permits_approximate_512(),
            "an approximate terminal was consumed where it is forbidden"
        );
        self.state
            .approximations
            .set(self.state.approximations.get() + 1);
    }
}

/// Translate the three decided predicate signs to scalar signs.
fn hyperlimit_sign(sign: Sign) -> RealSign {
    match sign {
        Sign::Negative => RealSign::Negative,
        Sign::Zero => RealSign::Zero,
        Sign::Positive => RealSign::Positive,
    }
}

impl SelectedAlgebraContext for TestContext {
    /// Keep native field-invariant and scalar causes distinct in test results.
    type Error = TestError;

    /// Query Hyperlimit under the active policy, counting a consumed terminal and preserving an unknown result.
    fn real_sign(&self, value: &Real) -> Option<RealSign> {
        match hyperlimit::classify_real_sign(value, self.policy()) {
            PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                if certainty == Certainty::Approximate {
                    self.observe_approximate_512();
                }
                Some(hyperlimit_sign(value))
            }
            PredicateOutcome::Unknown { .. } => None,
        }
    }

    /// Create a strict view with the same root authority and shared counters.
    fn strict_counterpart(&self) -> Self {
        Self {
            approximate: false,
            authority: self.authority,
            state: self.state.clone(),
        }
    }

    /// Disable terminal decisions for the synchronous callback.
    fn strict_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        let _strict = DepthGuard::enter(&self.state.strict_depth);
        evaluate()
    }

    /// Suppress terminals and mark the callback as bounded until its guards drop.
    fn bounded_exact_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        let _strict = DepthGuard::enter(&self.state.strict_depth);
        let _bounded = DepthGuard::enter(&self.state.bounded_depth);
        evaluate()
    }

    /// Test whether a bounded pass is active on the shared state.
    fn has_bounded_exact_predicate_budget(&self) -> bool {
        self.state.bounded_depth.get() > 0
    }

    /// Count the query and return either the configured blocker, an exact witness sign, or the isolator-based sign.
    fn univariate_sign_at_root(
        &self,
        coefficients: &[Real],
        root: &AlgebraicRootRepresentation,
    ) -> Result<Classification<RealSign>, TestError> {
        self.state
            .root_queries
            .set(self.state.root_queries.get() + 1);
        if self.authority == RootAuthority::Undecided {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        if self.authority == RootAuthority::StorageUnavailable {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        if !root.has_valid_local_evidence() {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        if let Some(witness) = root.exact_point_witness() {
            return Ok(strict_sign(&Real::eval_poly(coefficients, witness)).map_or(
                Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided,
            ));
        }
        Ok(
            match sign_at_selected_root(&root.polynomial_coefficients, coefficients, &root.interval)
            {
                Ok(Some(Ordering::Less)) => Classification::Decided(RealSign::Negative),
                Ok(Some(Ordering::Equal)) => Classification::Decided(RealSign::Zero),
                Ok(Some(Ordering::Greater)) => Classification::Decided(RealSign::Positive),
                Err(reason) => Classification::Uncertain(reason),
                Ok(None) => Classification::Uncertain(UncertaintyReason::Predicate),
            },
        )
    }
}

/// Lift a fixture integer exactly.
pub fn real(value: i64) -> Real {
    Real::from(value)
}

/// Form an exact rational scalar with a nonzero denominator.
pub fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Take the principal square root of a known nonnegative fixture value.
pub fn sqrt(value: Real) -> Real {
    value.sqrt().expect("nonnegative radicand")
}

/// Compute the principal square root of a nonnegative fixture integer.
pub fn root_of(value: i64) -> Real {
    sqrt(real(value))
}

/// A STRICT Hyperlimit sign, or `None` when STRICT cannot decide it.
pub fn strict_sign(value: &Real) -> Option<RealSign> {
    hyperlimit::classify_real_sign(value, PredicatePolicy::STRICT)
        .value()
        .map(hyperlimit_sign)
}

/// Asserts exact equality of two independently built reals under STRICT.
#[track_caller]
pub fn assert_real_eq(actual: &Real, expected: &Real) {
    assert_eq!(
        strict_sign(&(actual - expected)),
        Some(RealSign::Zero),
        "expected {expected:?}, found {actual:?}"
    );
}

/// Asserts a certified strict order `lower < upper`.
#[track_caller]
pub fn assert_real_lt(lower: &Real, upper: &Real) {
    assert_eq!(
        strict_sign(&(upper - lower)),
        Some(RealSign::Positive),
        "expected {lower:?} < {upper:?}"
    );
}

/// Asserts `lower <= value <= upper` for a certified enclosure.
#[track_caller]
pub fn assert_encloses(interval: &RealInterval, value: &Real) {
    assert_ne!(
        strict_sign(&(value - &interval.lower)),
        Some(RealSign::Negative),
        "lower endpoint {:?} exceeds {value:?}",
        interval.lower
    );
    assert_ne!(
        strict_sign(&(&interval.upper - value)),
        Some(RealSign::Negative),
        "upper endpoint {:?} is below {value:?}",
        interval.upper
    );
    assert!(
        strict_sign(&(value - &interval.lower)).is_some()
            && strict_sign(&(&interval.upper - value)).is_some(),
        "enclosure of {value:?} was not certified"
    );
}

/// Asserts the field value's retained exact witness equals `expected`.
#[track_caller]
pub fn assert_value(value: &RecursiveQuadraticValue, expected: &Real) {
    let actual = value
        .exact_real_value_with_retained_witnesses()
        .expect("every generator in this value carries an exact witness");
    assert_real_eq(&actual, expected);
}

/// Asserts a bounded-pass outcome for a value that is zero by construction:
/// the pass may certify zero or decline, but never reports a nonzero sign.
#[track_caller]
pub fn assert_zero_or_undecided<E: std::fmt::Debug>(result: Result<Classification<RealSign>, E>) {
    match result {
        Ok(Classification::Decided(RealSign::Zero) | Classification::Uncertain(_)) => {}
        other => panic!("a zero was misclassified: {other:?}"),
    }
}

/// Asserts a bounded-pass outcome for a value of known nonzero sign.
#[track_caller]
pub fn assert_sign_or_undecided<E: std::fmt::Debug>(
    result: Result<Classification<RealSign>, E>,
    expected: RealSign,
) {
    match result {
        Ok(Classification::Uncertain(_)) => {}
        Ok(Classification::Decided(sign)) => assert_eq!(sign, expected),
        other => panic!("expected {expected:?} or undecided, found {other:?}"),
    }
}

/// Asserts a decided sign.
#[track_caller]
pub fn assert_sign<E: std::fmt::Debug>(
    result: Result<Classification<RealSign>, E>,
    expected: RealSign,
) {
    match result {
        Ok(Classification::Decided(sign)) => assert_eq!(sign, expected),
        other => panic!("expected decided {expected:?}, found {other:?}"),
    }
}

/// Construct a fixture selection only after counting exactly one distinct root
/// in `(lower, upper]` and replaying the resulting interval’s local evidence.
/// A different count or failed validation gives `None`. A failed Sturm
/// proof is a fixture error and fails the test with the precise cause.
pub fn selected_root(
    coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
    symbol: u32,
) -> Option<AlgebraicRootRepresentation> {
    let strict = PredicatePolicy::STRICT;
    let chain = hypersolve::UnivariateSturmSequence::from_coefficients(&coefficients, strict)
        .expect("fixture must have a nonzero defining polynomial and a certified chain");
    if chain
        .root_count(&lower, &upper, strict)
        .expect("fixture needs a certified count")
        != 1
    {
        return None;
    }
    let mut root = AlgebraicRootRepresentation {
        constraint_index: symbol as usize,
        symbol: SymbolId(symbol),
        interval_index: 0,
        polynomial_coefficients: coefficients,
        interval: IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: hypersolve::AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::NonUnitIsolation,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, strict);
    root.is_valid().then_some(root)
}

/// `sqrt(2)` as the unique root of `x^2 - 2` in `(1, 2]`.
pub fn sqrt_two_root() -> AlgebraicRootRepresentation {
    selected_root(vec![real(-2), real(0), real(1)], real(1), real(2), 1)
        .expect("the positive square root of two is isolated")
}

/// `2^(1/3)` as the unique root of `x^3 - 2` in `(1, 2]`. No compact
/// witness is supplied on the isolator. Operations can use its defining relation and bounds.
pub fn cube_root_two() -> AlgebraicRootRepresentation {
    selected_root(
        vec![real(-2), real(0), real(0), real(1)],
        real(1),
        real(2),
        2,
    )
    .expect("the designated positive cubic root is isolated")
}

/// `3^(1/3)` as the unique root of `x^3 - 3` in `(1, 2]`.
pub fn cube_root_three() -> AlgebraicRootRepresentation {
    selected_root(
        vec![real(-3), real(0), real(0), real(1)],
        real(1),
        real(2),
        3,
    )
    .expect("the designated positive cubic root is isolated")
}

/// Construct the cube root of two from exp and log independently of the selected-root fixture.
pub fn cube_root_two_real() -> Real {
    // 2^(1/3) = exp(ln(2) / 3), independent of every isolator.
    ((real(2).ln().expect("positive") / real(3)).expect("nonzero"))
        .exp()
        .expect("finite exponent")
}

/// `sin(1)^2 + cos(1)^2 - 1`: zero by the Pythagorean identity, but beyond
/// Hyperreal's STRICT sign authority. APPROXIMATE_512 may call it zero.
pub fn undecidable_zero() -> Real {
    let one = real(1);
    let sine = one.clone().sin();
    let cosine = one.cos();
    let value = &sine * &sine + &cosine * &cosine - real(1);
    assert_eq!(
        strict_sign(&value),
        None,
        "fixture premise: STRICT cannot decide this zero"
    );
    value
}

/// `sqrt(2 + sqrt3) - (sqrt6 + sqrt2)/2`: zero by denesting, and certified
/// zero structurally without being stored as an exact rational.
pub fn denested_zero() -> Real {
    let value =
        sqrt(real(2) + root_of(3)) - ((root_of(6) + root_of(2)) / real(2)).expect("nonzero");
    assert!(
        value.exact_rational_ref().is_none()
            && value.zero_status() == hyperreal::ZeroKnowledge::Zero,
        "fixture premise: a structural zero that is not a stored rational"
    );
    value
}

/// Build one constant coefficient with singleton extent along every axis.
pub fn constant_tensor(rank: usize, value: Real) -> DenseTensorPolynomial {
    DenseTensorPolynomial::try_new(vec![1; rank], vec![value]).expect("constant tensor")
}

/// Copy a nonempty ascending row onto the sole axis of a dense tensor.
/// Empty inputs and storage failures are fixture errors.
pub fn axis_tensor(coefficients: &[Real]) -> DenseTensorPolynomial {
    DenseTensorPolynomial::from_axis_polynomial(1, 0, coefficients).expect("axis tensor")
}

/// Clone only the selected base handle for fixtures that retain it.
/// The two speed equations stay shared. No extension path is built.
pub fn base_arc(field: &RecursiveQuadraticField) -> Arc<RecursiveQuadraticBaseField> {
    field.retained_base().clone()
}

/// Clone the handle to the outer extension. A base-only fixture fails.
pub fn extension_arc(field: &RecursiveQuadraticField) -> Arc<RecursiveQuadraticExtension> {
    match field {
        RecursiveQuadraticField::Extension(extension) => extension.clone(),
        RecursiveQuadraticField::Base(_) => panic!("expected an extension field"),
    }
}

/// `Q(sqrt(first), sqrt(second))` over the empty selected tuple.
/// The fixture supplies nonnegative radicands for the two speed roots.
pub fn quadratic_base(first: i64, second: i64) -> RecursiveQuadraticField {
    decided(RecursiveQuadraticField::base(
        Vec::new(),
        constant_tensor(0, real(first)),
        constant_tensor(0, real(second)),
    ))
    .expect("rank-zero speeds match the empty tuple")
}

/// Wrap a fresh native field over the empty source tuple with unit
/// speed squares. Every call gives independent authority for rational
/// coefficients, so joins cannot assume a common allocation.
pub fn selected_base() -> SelectedPolynomialField {
    SelectedPolynomialField::from_recursive(quadratic_base(1, 1)).unwrap()
}

/// Exact polynomial extensions and residuals over the native test fields.
pub mod selected {
    use super::{Real, RealSign, SelectedPolynomialField, TestContext, assert_sign, decided, real};
    use hypersolve::selected_polynomial_field::SelectedPolynomialValue;

    /// Lift integer coefficients in ascending power order into the supplied field.
    pub fn coefficients(
        field: &SelectedPolynomialField,
        values: &[i32],
    ) -> Vec<SelectedPolynomialValue> {
        values
            .iter()
            .map(|v| field.constant(Real::from(*v)).unwrap())
            .collect()
    }

    /// Require a strict proof of one distinct root in the open interval.
    /// Either bound being a root, an invalid equation or an undecided count fails the fixture.
    pub fn select(
        field: &SelectedPolynomialField,
        values: Vec<SelectedPolynomialValue>,
        lo: i32,
        hi: i32,
    ) -> SelectedPolynomialField {
        decided(
            field
                .select(
                    values,
                    Real::from(lo),
                    Real::from(hi),
                    &TestContext::strict(),
                )
                .unwrap(),
        )
    }

    /// Raise a retained value to a nonnegative integer power by squaring within its field.
    pub fn power_by_squaring(
        value: &SelectedPolynomialValue,
        mut exponent: usize,
    ) -> SelectedPolynomialValue {
        let mut result = value.field().constant(real(1)).unwrap();
        let mut factor = value.clone();
        while exponent != 0 {
            if exponent % 2 == 1 {
                result = result.multiply(&factor).unwrap();
            }
            exponent /= 2;
            if exponent != 0 {
                factor = factor.multiply(&factor).unwrap();
            }
        }
        result
    }

    /// Multiply from left to right starting at one. Keep the sequence of
    /// intermediate products used by join, enclosure and replay fixtures.
    pub fn power(value: &SelectedPolynomialValue, exponent: usize) -> SelectedPolynomialValue {
        (0..exponent).fold(value.field().constant(real(1)).unwrap(), |result, _| {
            result.multiply(value).unwrap()
        })
    }

    /// Require a strict proof that the expression vanishes at its selected roots.
    #[track_caller]
    pub fn is_zero(value: &SelectedPolynomialValue) {
        assert_sign(value.sign(&TestContext::strict()), RealSign::Zero);
    }
}

/// `a + b*sqrt(A) + c*sqrt(B) + d*sqrt(A*B)` in a rank-zero base.
pub fn base_value(field: &RecursiveQuadraticField, parts: [Real; 4]) -> RecursiveQuadraticValue {
    let [rational, first, second, product] = parts;
    RecursiveQuadraticValue::from_base(
        base_arc(field),
        TwoSquareRootExpression {
            rational: constant_tensor(0, rational),
            first: constant_tensor(0, first),
            second: constant_tensor(0, second),
            product: constant_tensor(0, product),
        },
    )
    .expect("rank-zero value")
}

/// Lift four integer coefficients into the rank-zero two-radical basis.
pub fn int_value(field: &RecursiveQuadraticField, parts: [i64; 4]) -> RecursiveQuadraticValue {
    base_value(field, parts.map(real))
}

/// Evaluate the four-term closed form for nonnegative integer radicands,
/// forming their product in exact scalar arithmetic.
pub fn base_closed_form(first: i64, second: i64, parts: [i64; 4]) -> Real {
    real(parts[0])
        + real(parts[1]) * root_of(first)
        + real(parts[2]) * root_of(second)
        + real(parts[3]) * sqrt(real(first) * real(second))
}

/// Build the positive generator from the parent coefficients zero and one.
/// A base field or a failed coefficient construction fails the fixture.
pub fn generator(field: &RecursiveQuadraticField) -> RecursiveQuadraticValue {
    let extension = extension_arc(field);
    field
        .element(
            extension.parent().constant(Real::zero()).expect("zero"),
            extension.parent().constant(Real::one()).expect("one"),
        )
        .expect("generator")
}

/// Form a two-radical value over a rank-one base. Each argument is a
/// nonempty dense row in ascending powers of the selected source axis.
/// Invalid fixture rows or failed tensor construction panic in `axis_tensor`.
/// Reduction failures retain their uncertainty reason.
pub fn axis_value(
    field: &RecursiveQuadraticField,
    rational: &[Real],
    first: &[Real],
    second: &[Real],
    product: &[Real],
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    RecursiveQuadraticValue::from_base(
        base_arc(field),
        TwoSquareRootExpression {
            rational: axis_tensor(rational),
            first: axis_tensor(first),
            second: axis_tensor(second),
            product: axis_tensor(product),
        },
    )
}

/// The standard tower `Q(sqrt2, sqrt3)(sqrt(1 + sqrt2))(sqrt(sqrt(1 + sqrt2)))`.
pub struct Tower {
    /// Common field containing the original two radicals.
    pub base: RecursiveQuadraticField,
    /// First extension, adjoining the positive root of one plus the first base radical.
    pub first: RecursiveQuadraticField,
    /// Second extension, adjoining the positive root of the first extension generator.
    pub second: RecursiveQuadraticField,
}

impl Tower {
    /// Build the standard two-extension tower above the √2 and √3 base.
    pub fn new() -> Self {
        Self::over(quadratic_base(2, 3))
    }

    /// Build the two positive-root extensions over the supplied compatible rank-zero base.
    pub fn over(base: RecursiveQuadraticField) -> Self {
        let first = base
            .extension(int_value(&base, [1, 1, 0, 0]))
            .expect("radicand belongs to the base");
        let first_generator = generator(&first);
        let second = first
            .extension(first_generator)
            .expect("radicand belongs to the first extension");
        Self {
            base,
            first,
            second,
        }
    }

    /// `sqrt(1 + sqrt2)`.
    pub fn first_closed_form() -> Real {
        sqrt(real(1) + root_of(2))
    }

    /// `(1 + sqrt2)^(1/4)`.
    pub fn second_closed_form() -> Real {
        sqrt(Self::first_closed_form())
    }
}
