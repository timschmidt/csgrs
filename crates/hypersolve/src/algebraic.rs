//! Represent selected roots, compare them and construct arithmetic images.
//!
//! A defining equation can have several real roots. Each representation
//! retains its selection and source identifiers. Local validation checks
//! the payload and any explicit witness. Callers importing an untrusted
//! interval must also verify the root count, for example with
//! [`represent_univariate_algebraic_roots_from_reports`] for an entire
//! equation. Ordering and construction use only certified predicates.
//! Symbolic coefficients can leave a question unresolved.

use std::borrow::Cow;
use std::cmp::Ordering;
use std::collections::TryReserveError;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::{Rational, Real};

use crate::analysis::ProblemAnalysis;
use crate::classification::UncertaintyReason;
use crate::integer_interpolation::reserved_row;
use crate::interval::rational_interval_product;
use crate::model::{ConstraintKind, Problem};
use crate::polynomial::expansion::ExtractionError;
use crate::root_isolation::{
    ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS, ALGEBRAIC_IMAGE_REFINEMENT_STEPS, IsolatedRootInterval,
    IsolatedRootRefinementReport, IsolatedRootRefinementStatus, RootIsolationConfig,
    RootIsolationStatus, SturmError, UnivariateRootIsolationReport, collect_univariate_polynomial,
    isolate_univariate_polynomial_roots_with_config, polynomials_share_one_root_in_interval,
    refine_isolated_univariate_polynomial_interval,
};
#[cfg(test)]
use crate::symbolic::Expr;
use crate::symbolic::SymbolId;
use crate::{
    AlgebraicRootBinaryTransformStatus, AlgebraicRootMobiusTransformStatus,
    AlgebraicRootPolynomialImageStatus, transform_algebraic_root_mobius,
    transform_algebraic_root_polynomial_image, transform_algebraic_roots_binary,
};

/// Validation status for represented algebraic-root evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootValidationStatus {
    /// The representation is structurally valid.
    Valid,
    /// The coefficient vector is empty, constant, or has a certified zero leading coefficient.
    InvalidPolynomial,
    /// The interval endpoints are ordered incorrectly.
    InvalidInterval,
    /// The interval does not claim exactly one distinct root.
    NonUnitIsolation,
    /// The exact point witness is outside the interval.
    WitnessOutsideInterval,
    /// The explicit point or the sole endpoint of a collapsed interval has a nonzero residual.
    WitnessDoesNotSatisfyPolynomial,
    /// Exact comparisons did not decide.
    Undecided,
}

/// Status for comparing two represented algebraic roots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootComparisonStatus {
    /// Both inputs were valid and the ordering was certified.
    Compared,
    /// Both inputs name the same represented root evidence.
    SameRepresentation,
    /// One or both inputs failed structural validation.
    InvalidEvidence,
    /// The isolating intervals overlap, so this narrow comparison could not
    /// decide without further refinement or algebraic-number arithmetic.
    OverlappingIntervals,
    /// Strict replay could not establish an input witness, or the certified comparison could not order the values.
    Undecided,
    /// A shared-root, translation, refinement or difference proof could not reserve a required row.
    StorageUnavailable,
    /// The active work scope recorded a denial or observed cancellation.
    /// Its receipt identifies the limiting resource. Retry in a fresh scope.
    BudgetExhausted,
}

/// Certified or conservative comparison report for represented algebraic roots.
/// Only a completed comparison supplies an ordering. In particular, an
/// interrupted proof cannot justify an equality or a different fallback.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootComparisonReport {
    /// Final comparison status.
    pub status: AlgebraicRootComparisonStatus,
    /// Certified ordering when available. `None` means the comparison is
    /// intentionally unresolved, not guessed from approximations.
    pub ordering: Option<Ordering>,
    /// Compact diagnostic reason for invalid or unresolved comparisons.
    pub message: Option<String>,
}

/// Configuration for overlap-aware algebraic-root comparison.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRefinementComparisonConfig {
    /// Refinement uses the certified portion of this policy for root ordering.
    pub policy: PredicatePolicy,
    /// Maximum rounds while the selected intervals overlap. Zero allows
    /// direct comparisons and any difference-stage proofs requested by the caller.
    pub max_refinement_rounds: usize,
    /// Maximum bisections per non-point root per round. An exact point may
    /// be found before all steps are used.
    pub steps_per_round: usize,
}

impl Default for AlgebraicRootRefinementComparisonConfig {
    /// Select the certified stages of APPROXIMATE_512, allowing sixteen rounds of one bisection per root.
    fn default() -> Self {
        Self {
            policy: PredicatePolicy::APPROXIMATE_512,
            max_refinement_rounds: 16,
            steps_per_round: 1,
        }
    }
}

/// Overlap-aware comparison report for represented algebraic roots.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRefinementComparisonReport<'a> {
    /// Final comparison after optional refinement.
    pub comparison: AlgebraicRootComparisonReport,
    /// Last left selection. Borrow the original until a refinement needs its own bracket.
    pub refined_left: Cow<'a, AlgebraicRootRepresentation>,
    /// Last right selection. Borrow the original until a refinement needs its own bracket.
    pub refined_right: Cow<'a, AlgebraicRootRepresentation>,
    /// Left-side attempts, including any failure that stopped refinement.
    pub left_refinements: Vec<IsolatedRootRefinementReport>,
    /// Right-side attempts, including any failure that stopped refinement.
    pub right_refinements: Vec<IsolatedRootRefinementReport>,
    /// Number of refinement rounds entered.
    pub refinement_rounds: usize,
}

/// Difference-backed comparison report for constructed algebraic values.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootDifferenceComparisonReport<'a> {
    /// First comparison pass, using direct interval order and configured
    /// source-root refinement. A stopped initial shared-root proof appears
    /// here with zero rounds. Later stops preserve the completed refinement pass.
    pub refinement: AlgebraicRootRefinementComparisonReport<'a>,
    /// Arithmetic evidence for `left - right` when the refinement pass still
    /// left overlapping intervals.
    pub difference: Option<AlgebraicRootArithmeticReport>,
    /// Final comparison after optional difference construction.
    pub comparison: AlgebraicRootComparisonReport,
}

/// Arithmetic operation over represented algebraic roots.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicRootArithmeticOp {
    /// Add two represented roots.
    Add,
    /// Subtract the right represented root from the left.
    Subtract,
    /// Multiply two represented roots.
    Multiply,
    /// Divide the left represented root by the right.
    Divide,
    /// Negate the left represented root.
    Negate,
}

/// Arithmetic status for represented algebraic roots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootArithmeticStatus {
    /// The scalar result has a stored rational payload. It may also follow
    /// from an exact identity between interval-selected operands.
    ComputedExactRationalWitness,
    /// The operation produced a general exact [`Real`] witness without a
    /// stored rational payload.
    ComputedExactRealWitness,
    /// The operation produced an exact representation. Structural negation transports
    /// the source selection and does not independently certify its declared root count.
    ComputedRepresentation,
    /// A required operand was missing, or source or image validation failed.
    InvalidEvidence,
    /// The chosen image constructor cannot use the supplied scalar representation.
    /// Other arithmetic paths can accept nonrational coefficients or witnesses.
    NonRationalInput,
    /// Source replay, a scalar predicate or an image construction did
    /// not produce a value. This includes a divisor that could not be proved
    /// nonzero and a resultant beyond the binary constructor's degree limit.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A required root refinement or image construction could not reserve a proof row.
    StorageUnavailable,
    /// Division is undefined because the selected denominator is exactly zero.
    CertifiedZeroDenominator,
}

/// Report for a narrow exact arithmetic operation on represented roots.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootArithmeticReport {
    /// Operation requested by the caller.
    pub operation: AlgebraicRootArithmeticOp,
    /// Arithmetic status.
    pub status: AlgebraicRootArithmeticStatus,
    /// The scalar value for either computed-witness status.
    pub exact_result: Option<Real>,
    /// The selected image for `ComputedRepresentation`. A failed image
    /// construction may retain its rejected payload here for diagnosis.
    pub result_representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Status for constructing an affine image of a represented algebraic root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootAffineTransformStatus {
    /// The affine image was represented exactly.
    Transformed,
    /// The input representation failed structural validation.
    InvalidEvidence,
    /// The scale was exactly zero, so the image is not an invertible algebraic
    /// coordinate transform.
    ZeroScale,
    /// A structural or incidence check refuted the transformed payload.
    InvalidTransformedEvidence,
    /// Source replay, coefficient construction or a required image predicate remained unresolved.
    Undecided,
    /// The enclosing work scope denied refinement or stopped publication.
    BudgetExhausted,
    /// Endpoint refinement, substitution or image selection could not reserve a row.
    StorageUnavailable,
}

/// Report for `beta = scale * alpha + offset`.
///
/// A nonzero scale transports the selected root and its source identifiers.
/// An explicit point can be evaluated directly. Otherwise the image carries
/// a transformed polynomial and ordered bounds.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootAffineTransformReport {
    /// Final transform status.
    pub status: AlgebraicRootAffineTransformStatus,
    /// Exact scale supplied by the caller.
    pub scale: Real,
    /// Exact offset supplied by the caller.
    pub offset: Real,
    /// The exact image on success. If final validation refuted the payload or
    /// stayed undecided, the candidate and its validation report are retained for diagnosis.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Strictly certified exact affine relation between two selected algebraic roots.
///
/// A returned relation certifies `right = scale * left + offset`.
/// [`algebraic_root_affine_relation`] checks candidates inferred from
/// centered coefficients against the selected affine image.
/// [`crate::represented_affine_relation`] can also certify the identity
/// directly from equal selections.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootAffineRelation {
    /// Nonzero exact scale from the left root to the right root.
    pub scale: Real,
    /// Exact offset from the scaled left root to the right root.
    pub offset: Real,
}

/// Status for evaluating a polynomial at a represented algebraic root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootPolynomialEvaluationStatus {
    /// Exact point evaluation produced a rational value.
    EvaluatedExactRationalWitness,
    /// Exact point evaluation produced a general exact [`Real`] value without
    /// a stored rational payload.
    EvaluatedExactRealWitness,
    /// Interval arithmetic proved the polynomial value is strictly positive
    /// throughout the isolating interval.
    IntervalCertifiedPositive,
    /// Interval arithmetic proved the polynomial value is strictly negative
    /// throughout the isolating interval.
    IntervalCertifiedNegative,
    /// Both endpoint signs prove that the conservative enclosure contains zero.
    IntervalContainsZero,
    /// The represented root failed structural validation.
    InvalidEvidence,
    /// The evaluated polynomial is empty or has unsupported coefficients.
    InvalidPolynomial,
    /// Strict source replay or a scalar decision needed by evaluation did not finish.
    Undecided,
}

/// Exact or conservative value report for `q(alpha)`.
///
/// The input polynomial is stored in ascending power order. For exact point
/// witnesses, `exact_value` is filled and compared exactly. For interval-only
/// represented roots, `interval_value` is a conservative exact interval
/// enclosure produced without primitive-float sampling.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootPolynomialEvaluationReport {
    /// Final evaluation status.
    pub status: AlgebraicRootPolynomialEvaluationStatus,
    /// Exact value when the represented root has a point witness.
    pub exact_value: Option<Real>,
    /// Conservative interval value for interval-only roots.
    pub interval_value: Option<AlgebraicPolynomialValueInterval>,
    /// Certified sign when the report proves one.
    pub sign: Option<Ordering>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Conservative exact interval enclosure for a polynomial value.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicPolynomialValueInterval {
    /// Lower endpoint of the value enclosure.
    pub lower: Real,
    /// Upper endpoint of the value enclosure.
    pub upper: Real,
}

/// Status for evaluating a rational expression at a represented root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootRationalEvaluationStatus {
    /// Exact point evaluation produced a rational quotient.
    EvaluatedExactRationalWitness,
    /// Exact point evaluation produced a general exact [`Real`] quotient
    /// without a stored rational payload.
    EvaluatedExactRealWitness,
    /// Interval arithmetic certified a nonzero denominator and produced a
    /// rational value enclosure.
    IntervalEvaluated,
    /// The denominator is exactly zero at the selected algebraic root.
    CertifiedZeroDenominator,
    /// The denominator enclosure did not certify a strict sign.
    DenominatorMayContainZero,
    /// The represented root failed structural validation.
    InvalidEvidence,
    /// The numerator or denominator polynomial was empty or unsupported.
    InvalidPolynomial,
    /// Strict source replay or a scalar decision needed by evaluation did not finish.
    Undecided,
}

/// Exact or conservative report for `p(alpha) / q(alpha)`.
///
/// This is intentionally a domain-checking operation, not algebraic field
/// construction. It reports the numerator and denominator evidence separately
/// so callers can distinguish an unknown denominator from an unknown quotient.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRationalEvaluationReport {
    /// Final rational evaluation status.
    pub status: AlgebraicRootRationalEvaluationStatus,
    /// Numerator evaluation evidence.
    pub numerator: AlgebraicRootPolynomialEvaluationReport,
    /// Denominator evaluation evidence.
    pub denominator: AlgebraicRootPolynomialEvaluationReport,
    /// Exact quotient when the root has a point witness and the denominator
    /// is certified nonzero.
    pub exact_value: Option<Real>,
    /// Conservative interval quotient for interval-only roots.
    pub interval_value: Option<AlgebraicPolynomialValueInterval>,
    /// Certified sign when the quotient sign is proved.
    pub sign: Option<Ordering>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Validation report for a represented algebraic root.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootValidationReport {
    /// Validation status.
    pub status: AlgebraicRootValidationStatus,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

impl AlgebraicRootValidationReport {
    /// Record successful local validation without a failure diagnostic.
    pub(crate) fn valid() -> Self {
        Self {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        }
    }

    /// Pair the first failed validation condition with its explanation.
    fn invalid(status: AlgebraicRootValidationStatus, message: impl Into<String>) -> Self {
        Self {
            status,
            message: Some(message.into()),
        }
    }
}

/// One selected real root over the field of the stored coefficients.
///
/// For an exact point the coefficients may themselves be symbolic.
/// Such a linear equation does not imply algebraicity over the rationals.
///
/// Coefficients are in ascending power order. A point witness selects
/// its value within inclusive bounds. Without a witness, a positive-width
/// isolator selects the unique root in `(lower, upper]`. Keep the upstream
/// isolation proof with the selection. [Local validation](Self::has_valid_local_evidence)
/// checks the declared count without recounting the roots.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRepresentation {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol represented by the polynomial variable.
    pub symbol: SymbolId,
    /// Root interval ordinal within the source isolation report.
    pub interval_index: usize,
    /// Exact coefficients in ascending power order.
    pub polynomial_coefficients: Vec<Real>,
    /// Bounds and optional point witness. Changing either can change the selected root.
    pub interval: IsolatedRootInterval,
    /// Saved local validation result. Direct edits leave this record unchanged.
    pub validation: AlgebraicRootValidationReport,
}

impl AlgebraicRootRepresentation {
    /// Represents an arbitrary exact `Real` as a selected point root.
    ///
    /// A proved rational or quadratic normal form supplies a rational
    /// polynomial and a compact exact witness. Other exact values retain the
    /// linear equation `x - value = 0` over their exact coefficient field.
    /// For `a + b√d` with nonzero b, the equation is `(x−a)²−b²d`.
    /// The closed singleton selects the supplied conjugate. The source
    /// constraint, symbol and ordinal start at zero.
    ///
    /// Reserve two or three coefficient slots before building the row.
    /// A refused reservation leaves the input available for retry. The
    /// scalar operations and normal form have separate storage costs.
    pub fn from_exact_value(value: &Real) -> Result<Self, TryReserveError> {
        let polynomial_coefficients;
        let witness = match value.exact_quadratic_normal_form() {
            Some((constant, scale, _)) if scale == hyperreal::Rational::zero() => {
                let rational = Real::new(constant);
                polynomial_coefficients = linear_point_equation(&rational)?;
                rational
            }
            Some((constant, scale, radicand)) => {
                let mut coefficients = reserved_row(3)?;
                coefficients.push(Real::new(
                    &constant * &constant - &scale * &scale * &radicand,
                ));
                coefficients.push(Real::new(-(&constant + &constant)));
                coefficients.push(Real::one());
                let selected = Real::new(constant)
                    + Real::new(scale)
                        * Real::new(radicand)
                            .sqrt()
                            .expect("a quadratic normal form has a nonnegative radicand");
                polynomial_coefficients = coefficients;
                selected
            }
            None => {
                polynomial_coefficients = linear_point_equation(value)?;
                value.clone()
            }
        };
        Ok(Self {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients,
            interval: IsolatedRootInterval {
                lower: witness.clone(),
                upper: witness.clone(),
                exact_root: Some(witness),
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport::valid(),
        })
    }

    /// Returns the stored exact point witness, when present.
    ///
    /// Point witnesses may be any exact `Real`, not only rationals.
    #[inline]
    pub fn exact_point_witness(&self) -> Option<&Real> {
        self.interval.exact_root.as_ref()
    }

    /// Read the point selected by an admitted witness or by certified equal
    /// bounds. An interval-only operand relies on its upstream unit-root proof.
    fn admitted_point_value(&self) -> Option<&Real> {
        self.exact_point_witness().or_else(|| {
            let lower = &self.interval.lower;
            let upper = &self.interval.upper;
            let coincident = match (lower.exact_rational_ref(), upper.exact_rational_ref()) {
                (Some(a), Some(b)) => a == b,
                _ => {
                    compare_reals(lower, upper, PredicatePolicy::STRICT).value()
                        == Some(Ordering::Equal)
                }
            };
            coincident.then_some(lower)
        })
    }

    /// Replay the local evidence of an already isolated root under strict policy.
    /// Checks the saved status, degree, leading coefficient, interval order and
    /// declared singleton count. An explicit point must also satisfy the
    /// equation and lie in the bounds. An interval-only selection relies on
    /// the caller’s upstream proof that it owns one root. For coincident
    /// bounds, a strictly nonzero residual refutes that claim. Use
    /// [`refine_isolated_univariate_polynomial_interval`] to recount an
    /// untrusted interval before treating it as a selection. That check
    /// requires an explicit witness for coincident bounds.
    ///
    /// For example, 1 satisfies `x(x − 1) = 0`. Widening its point bounds
    /// to `[0, 1]` preserves that fact but admits a second root. Even with
    /// zero bisections, refinement checks uniqueness on the closed interval
    /// when a witness is present.
    ///
    /// ```
    /// use hypersolve::{
    ///     AlgebraicRootRepresentation, IsolatedRootRefinementStatus, RootIsolationConfig,
    ///     refine_isolated_univariate_polynomial_interval,
    /// };
    ///
    /// let mut root = AlgebraicRootRepresentation::from_exact_value(&1.into()).unwrap();
    /// root.polynomial_coefficients = vec![0.into(), (-1).into(), 1.into()];
    /// root.interval.lower = 0.into();
    /// assert!(root.has_valid_local_evidence());
    /// let check = refine_isolated_univariate_polynomial_interval(
    ///     &root.polynomial_coefficients,
    ///     &root.interval,
    ///     RootIsolationConfig { max_refinement_steps: 0, ..Default::default() },
    /// );
    /// assert_eq!(check.status, IsolatedRootRefinementStatus::NonUnitIsolation);
    /// assert!(check.refined_interval.is_none());
    /// ```
    pub fn has_valid_local_evidence(&self) -> bool {
        self.is_valid() && algebraic_root_payload_replays_strictly(self)
    }

    /// Read the stored validation status. Use [`Self::has_valid_local_evidence`]
    /// to replay the current payload after a field has changed.
    pub fn is_valid(&self) -> bool {
        self.validation.status == AlgebraicRootValidationStatus::Valid
    }
}

/// Row-level status for algebraic-root representation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootRepresentationStatus {
    /// Every isolated interval in the row was converted to a valid
    /// representation.
    Represented,
    /// The row was supported and certified to have no real roots.
    NoRealRoots,
    /// The equation vanishes identically and has no isolated roots.
    IdenticallyZero,
    /// A required isolation, census or representation row could not be reserved.
    /// No partial representation is returned. A later attempt can retry.
    StorageUnavailable,
    /// Isolation or replay stopped on denied work or cancellation. Retry
    /// from the equation if isolation itself was interrupted.
    BudgetExhausted,
    /// The upstream isolation row was unsupported or undecided.
    UnsupportedIsolationStatus,
    /// A finite root report omitted its symbol, or a retained symbol is absent from the problem.
    MissingSymbol,
    /// The current row is missing, inactive, not an equality, or fails extraction
    /// as a univariate polynomial matching the reported variable.
    MissingPolynomial,
    /// The retained census contradicts the current equality, or an interval failed validation.
    InvalidEvidence,
}

/// Algebraic-root representation report for one active equality row.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRepresentationReport {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol represented by the polynomial variable, when available.
    pub symbol: Option<SymbolId>,
    /// Row status.
    pub status: AlgebraicRootRepresentationStatus,
    /// Represented roots for supported rows.
    pub roots: Vec<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Build represented algebraic roots for active univariate equality rows.
///
/// This function runs the existing exact root isolator, then wraps each
/// unit-root interval with the exact polynomial coefficients that define the
/// root. Conversion re-extracts the equation, including the nonzero
/// conditions of zeroth powers. Its coefficients define the allowed roots
/// and need not reproduce the residual value at other points.
/// The result is suitable for downstream APIs that need a persistent
/// algebraic object but are not yet implementing arithmetic on algebraic
/// numbers. A refused isolation, census or retained coefficient row gives
/// [`AlgebraicRootRepresentationStatus::StorageUnavailable`] with no roots
/// for the affected equality. Other equalities retain their own reports.
/// Isolation precedes conversion of the batch. If the scope is exhausted
/// before conversion starts, every pending row reports
/// [`AlgebraicRootRepresentationStatus::BudgetExhausted`] without roots.
pub fn represent_univariate_algebraic_roots(
    analysis: &ProblemAnalysis<'_>,
    config: RootIsolationConfig,
) -> Vec<AlgebraicRootRepresentationReport> {
    let reports = isolate_univariate_polynomial_roots_with_config(analysis, config.clone());
    reports
        .iter()
        .map(|report| {
            represent_one_report(
                analysis.problem(),
                report,
                config.policy.certified_only(),
                false,
            )
        })
        .collect()
}

/// Build represented algebraic roots from existing isolation reports.
///
/// Reuse the supplied interval endpoints and order. Match each successful report
/// to the current active equality and symbol, then check its complete distinct-root
/// census against that polynomial. A Sturm chain replays the bounds without
/// rerunning subdivision. An unavailable sign leaves the census undecided.
/// A refused proof or output row reports [`AlgebraicRootRepresentationStatus::StorageUnavailable`].
/// An exhausted isolation report retains its failure on replay, including
/// in a fresh scope. Repeat isolation to obtain a complete census.
/// The outer report list, constant evaluation and scalar arithmetic can still
/// allocate without a recoverable failure path.
pub fn represent_univariate_algebraic_roots_from_reports(
    analysis: &ProblemAnalysis<'_>,
    reports: &[UnivariateRootIsolationReport],
    policy: PredicatePolicy,
) -> Vec<AlgebraicRootRepresentationReport> {
    let policy = policy.certified_only();
    reports
        .iter()
        .map(|report| represent_one_report(analysis.problem(), report, policy, true))
        .collect()
}

/// Validate one represented algebraic root.
///
/// This checks the representation payload itself: a nonconstant polynomial
/// over exact [`Real`] coefficients, an ordered interval, a unit distinct-root
/// claim, and, when a point witness is present, exact polynomial replay at
/// that witness. Coincident bounds with a proved nonzero residual
/// contradict an interval-only selection. The upstream isolation report
/// supplies the root count, including when local replay cannot decide the
/// residual of an unwitnessed endpoint. Rational-only construction
/// packages may impose a narrower coefficient field at their own boundary.
/// Validation uses only certified decisions for interval order, witness
/// containment and polynomial replay, even if the supplied policy permits
/// a terminal approximation.
pub fn validate_algebraic_root_representation(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicRootValidationReport {
    validate_root_payload(&root.polynomial_coefficients, &root.interval, policy)
}

/// Compare two represented algebraic roots without leaving the exact boundary.
///
/// This is deliberately narrower than a complete algebraic-number ordering
/// package. Both cached-valid payloads are replayed under [`PredicatePolicy::STRICT`]
/// before ordering uses the certified portion of the requested policy. It certifies order when
/// exact point witnesses compare directly or when the effective isolating
/// intervals are disjoint. A point witness supersedes its stored outer bounds.
/// Interval-only inputs require an upstream isolation proof as described by
/// [`AlgebraicRootRepresentation::has_valid_local_evidence`]. An unresolved strict
/// point-witness replay yields [`AlgebraicRootComparisonStatus::Undecided`].
/// Nested singleton isolators of the same polynomial certify equality,
/// independently of their source metadata. Positive-width intervals own
/// `(lower, upper]`; a point at an excluded lower endpoint is a different root.
/// Otherwise, overlapping intervals produce
/// [`AlgebraicRootComparisonStatus::OverlappingIntervals`] instead of sampling
/// a primitive approximation. A recorded work denial or observed cancellation suppresses
/// even an identity ordering. A zero allowance still permits direct
/// comparisons that require no charged work.
pub fn compare_algebraic_root_representations(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicRootComparisonReport {
    if let Err(status) = replay_root_comparison_inputs(left, right) {
        return algebraic_comparison_report(
            status,
            None,
            Some(
                "both algebraic roots must replay valid local evidence before comparison"
                    .to_owned(),
            ),
        );
    }
    compare_admitted_algebraic_root_representations(left, right, policy.certified_only())
}

/// Compare previously validated selections by source identity, exact witnesses,
/// separated bounds or containment of singleton isolators for the same polynomial.
/// The caller supplies a certified-only ordering policy.
pub(super) fn compare_admitted_algebraic_root_representations(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicRootComparisonReport {
    if same_represented_root(left, right) {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::SameRepresentation,
            Some(Ordering::Equal),
            None,
        );
    }
    if let (Some(left), Some(right)) = (left.exact_point_witness(), right.exact_point_witness()) {
        let Some(ordering) = compare_algebraic_values(left, right, policy) else {
            return algebraic_comparison_report(
                AlgebraicRootComparisonStatus::Undecided,
                None,
                Some("could not compare exact point witnesses".to_owned()),
            );
        };
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(ordering),
            None,
        );
    }

    let left_lower = left.exact_point_witness().unwrap_or(&left.interval.lower);
    let left_upper = left.exact_point_witness().unwrap_or(&left.interval.upper);
    let right_lower = right.exact_point_witness().unwrap_or(&right.interval.lower);
    let right_upper = right.exact_point_witness().unwrap_or(&right.interval.upper);

    let Some(left_before_right) = compare_algebraic_values(left_upper, right_lower, policy) else {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Undecided,
            None,
            Some("could not compare left upper endpoint to right lower endpoint".to_owned()),
        );
    };
    if left_before_right == Ordering::Less
        || (left_before_right == Ordering::Equal
            && compare_algebraic_values(right_lower, right_upper, PredicatePolicy::STRICT)
                == Some(Ordering::Less))
    {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(Ordering::Less),
            None,
        );
    }

    let Some(left_after_right) = compare_algebraic_values(left_lower, right_upper, policy) else {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Undecided,
            None,
            Some("could not compare left lower endpoint to right upper endpoint".to_owned()),
        );
    };
    if left_after_right == Ordering::Greater
        || (left_after_right == Ordering::Equal
            && compare_algebraic_values(left_lower, left_upper, PredicatePolicy::STRICT)
                == Some(Ordering::Less))
    {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(Ordering::Greater),
            None,
        );
    }

    // A validated unit-root isolator whose exact endpoints coincide is
    // already an exact point even when the producer did not populate the
    // optional point cache. Recognize two such points here so every consumer
    // shares the same equality authority instead of reconstructing a
    // difference merely to rediscover coincident singleton intervals.
    if compare_algebraic_values(left_lower, left_upper, PredicatePolicy::STRICT)
        == Some(Ordering::Equal)
        && compare_algebraic_values(right_lower, right_upper, PredicatePolicy::STRICT)
            == Some(Ordering::Equal)
        && compare_algebraic_values(left_lower, right_lower, policy) == Some(Ordering::Equal)
    {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(Ordering::Equal),
            None,
        );
    }

    // Each admitted interval owns exactly one root of its polynomial. If
    // those polynomials agree and one isolator contains the other, both
    // witnesses select that same root. Overlap alone is insufficient: two
    // non-nested isolators can select different conjugates.
    if left.polynomial_coefficients == right.polynomial_coefficients
        && (singleton_isolator_contains(left_lower, left_upper, right_lower, right_upper)
            || singleton_isolator_contains(right_lower, right_upper, left_lower, left_upper))
    {
        return algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(Ordering::Equal),
            None,
        );
    }

    algebraic_comparison_report(
        AlgebraicRootComparisonStatus::OverlappingIntervals,
        None,
        Some("isolating intervals overlap; refine before ordering".to_owned()),
    )
}

/// Compare represented algebraic roots, refining overlapping intervals first.
///
/// Replays local admission before comparing. On overlap, each round attempts
/// up to `steps_per_round` bisections per non-point operand, then compares
/// the new selections. A stored witness or certified coincident bounds select
/// a point and need no bisection. A direct solve or a midpoint can also
/// produce a point during refinement. Each side retains its attempted reports.
/// Reaching the round limit can leave `OverlappingIntervals`. A failed
/// geometric refinement gives `Undecided`. A refused history or selection
/// copy gives `StorageUnavailable` and retains the earlier completed evidence.
/// A denied bisection or observed cancellation gives `BudgetExhausted`.
/// Preserve attempts through the stop, including the accepted step count
/// of an interrupted attempt. Do not start the other operand after denial.
/// Unchanged operands borrow the inputs for the lifetime of the report.
pub fn compare_algebraic_root_representations_with_refinement<'a>(
    left: &'a AlgebraicRootRepresentation,
    right: &'a AlgebraicRootRepresentation,
    mut config: AlgebraicRootRefinementComparisonConfig,
) -> AlgebraicRootRefinementComparisonReport<'a> {
    config.policy = config.policy.certified_only();
    if let Err(status) = replay_root_comparison_inputs(left, right) {
        return algebraic_refinement_comparison_report(
            algebraic_comparison_report(
                status,
                None,
                Some(
                    "both algebraic roots must replay valid local evidence before refinement"
                        .to_owned(),
                ),
            ),
            Cow::Borrowed(left),
            Cow::Borrowed(right),
            Vec::new(),
            Vec::new(),
            0,
        );
    }
    let comparison = compare_admitted_algebraic_root_representations(left, right, config.policy);
    compare_admitted_algebraic_root_representations_with_refinement(left, right, config, comparison)
}

/// Starting from the initial comparison, refine only while intervals overlap.
/// Retain both final roots and the individual refinement reports up to the
/// configured round limit. Point witnesses need no bisection.
fn compare_admitted_algebraic_root_representations_with_refinement<'a>(
    left: &'a AlgebraicRootRepresentation,
    right: &'a AlgebraicRootRepresentation,
    config: AlgebraicRootRefinementComparisonConfig,
    mut comparison: AlgebraicRootComparisonReport,
) -> AlgebraicRootRefinementComparisonReport<'a> {
    let mut refined_left = Cow::Borrowed(left);
    let mut refined_right = Cow::Borrowed(right);
    let mut left_refinements = Vec::new();
    let mut right_refinements = Vec::new();
    let mut refinement_rounds = 0;
    if comparison.status != AlgebraicRootComparisonStatus::OverlappingIntervals
        || config.max_refinement_rounds == 0
    {
        return algebraic_refinement_comparison_report(
            comparison,
            refined_left,
            refined_right,
            left_refinements,
            right_refinements,
            refinement_rounds,
        );
    }

    let left_starts_at_point = left.admitted_point_value().is_some();
    let right_starts_at_point = right.admitted_point_value().is_some();
    for round in 0..config.max_refinement_rounds {
        refinement_rounds = round + 1;
        let root_config = RootIsolationConfig {
            policy: config.policy,
            max_interval_width: None,
            max_refinement_steps: config.steps_per_round,
        };
        let advance = |root: &mut Cow<'_, AlgebraicRootRepresentation>,
                       history: &mut Vec<IsolatedRootRefinementReport>,
                       point: bool| {
            crate::work_budget::check_work()
                .map_err(|_| AlgebraicRootComparisonStatus::BudgetExhausted)?;
            if point || root.exact_point_witness().is_some() {
                return Ok(true);
            }
            history
                .try_reserve(1)
                .map_err(|_| AlgebraicRootComparisonStatus::StorageUnavailable)?;
            let attempt =
                crate::root_isolation::refine_owned_isolated_univariate_polynomial_interval(
                    &root.polynomial_coefficients,
                    &root.interval,
                    root_config.clone(),
                );
            let progress = crate::work_budget::check_work()
                .map_err(|_| AlgebraicRootComparisonStatus::BudgetExhausted)
                .and_then(|()| apply_refined_interval(root, &attempt, config.policy));
            history.push(attempt);
            progress
        };
        let progress = advance(
            &mut refined_left,
            &mut left_refinements,
            left_starts_at_point,
        )
        .and_then(|left| {
            advance(
                &mut refined_right,
                &mut right_refinements,
                right_starts_at_point,
            )
            .map(|right| (left, right))
        });
        let (left_progress, right_progress) = match progress {
            Ok(pair) => pair,
            Err(status) => {
                comparison = algebraic_comparison_report(status, None, None);
                break;
            }
        };

        if !left_progress || !right_progress {
            comparison = algebraic_comparison_report(
                AlgebraicRootComparisonStatus::Undecided,
                None,
                Some(
                    "algebraic root refinement did not produce valid interval evidence".to_owned(),
                ),
            );
            break;
        }
        comparison = compare_admitted_algebraic_root_representations(
            &refined_left,
            &refined_right,
            config.policy,
        );
        if comparison.status != AlgebraicRootComparisonStatus::OverlappingIntervals {
            break;
        }
    }

    algebraic_refinement_comparison_report(
        comparison,
        refined_left,
        refined_right,
        left_refinements,
        right_refinements,
        refinement_rounds,
    )
}

/// Only a positive shared-root proof decides equality. A refused reservation
/// or interrupted work stops comparison. A negative or inconclusive proof
/// leaves ordering open only while the active scope can continue.
fn shared_root_comparison(
    proof: Result<bool, SturmError>,
) -> Option<AlgebraicRootComparisonReport> {
    match proof {
        _ if crate::work_budget::exhaustion().is_some() => Some(algebraic_comparison_report(
            AlgebraicRootComparisonStatus::BudgetExhausted, None, None,
        )),
        Ok(true) => Some(algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(Ordering::Equal),
            Some("equality certified by a shared polynomial root in the overlapping isolating intervals".to_owned()),
        )),
        Err(SturmError::StorageUnavailable) => Some(algebraic_comparison_report(
            AlgebraicRootComparisonStatus::StorageUnavailable, None, None,
        )),
        _ => None,
    }
}

/// Compare represented roots by constructing and signing `left - right`.
///
/// Direct ordering and a shared-root proof precede refinement. For an admitted
/// point, equality with an interval selection requires membership in its owned
/// bounds and incidence with its polynomial. Two positive-width selections
/// can certify equality by a common root in their intersection.
///
/// If these checks and the configured rounds leave the order open, the
/// remaining paths use the last selected operands to prove a translation or
/// construct and sign the difference. Inspect the final comparison for the
/// order and the optional arithmetic report for construction evidence.
/// A refused shared-root or translation proof stops the attempt without
/// an ordering or subtraction. A work denial or cancellation yields
/// `BudgetExhausted` even if observed during difference construction.
/// Earlier refinement evidence survives. Reaching the configured round
/// count alone permits the next proof and does not exhaust the work scope.
/// Borrow original selections until a bracket changes. Refused history
/// or equation storage stops the comparison. Diagnostic strings and
/// arbitrary-precision arithmetic can still allocate.
pub fn compare_algebraic_root_representations_by_difference<'a>(
    left: &'a AlgebraicRootRepresentation,
    right: &'a AlgebraicRootRepresentation,
    mut config: AlgebraicRootRefinementComparisonConfig,
) -> AlgebraicRootDifferenceComparisonReport<'a> {
    config.policy = config.policy.certified_only();
    if let Err(status) = replay_root_comparison_inputs(left, right) {
        let comparison = algebraic_comparison_report(
            status,
            None,
            Some(
                "both algebraic roots must replay valid local evidence before difference comparison"
                    .to_owned(),
            ),
        );
        let refinement = algebraic_refinement_comparison_report(
            comparison.clone(),
            Cow::Borrowed(left),
            Cow::Borrowed(right),
            Vec::new(),
            Vec::new(),
            0,
        );
        return algebraic_difference_comparison_report(comparison, refinement, None);
    }
    let direct = compare_admitted_algebraic_root_representations(left, right, config.policy);
    if matches!(
        direct.status,
        AlgebraicRootComparisonStatus::Compared
            | AlgebraicRootComparisonStatus::SameRepresentation
            | AlgebraicRootComparisonStatus::BudgetExhausted
    ) {
        let refinement = algebraic_refinement_comparison_report(
            direct.clone(),
            Cow::Borrowed(left),
            Cow::Borrowed(right),
            Vec::new(),
            Vec::new(),
            0,
        );
        return algebraic_difference_comparison_report(direct, refinement, None);
    }
    let common_root =
        admitted_represented_roots_share_isolated_common_root(left, right, config.policy);
    if let Some(comparison) = shared_root_comparison(common_root) {
        let refinement = algebraic_refinement_comparison_report(
            comparison.clone(),
            Cow::Borrowed(left),
            Cow::Borrowed(right),
            Vec::new(),
            Vec::new(),
            0,
        );
        return algebraic_difference_comparison_report(comparison, refinement, None);
    }
    let refinement = compare_admitted_algebraic_root_representations_with_refinement(
        left,
        right,
        config.clone(),
        direct,
    );
    if matches!(
        refinement.comparison.status,
        AlgebraicRootComparisonStatus::Compared
            | AlgebraicRootComparisonStatus::SameRepresentation
            | AlgebraicRootComparisonStatus::StorageUnavailable
            | AlgebraicRootComparisonStatus::BudgetExhausted
    ) {
        return algebraic_difference_comparison_report(
            refinement.comparison.clone(),
            refinement,
            None,
        );
    }
    if common_root.is_err()
        && let Some(comparison) =
            shared_root_comparison(admitted_represented_roots_share_isolated_common_root(
                &refinement.refined_left,
                &refinement.refined_right,
                config.policy,
            ))
    {
        return algebraic_difference_comparison_report(comparison, refinement, None);
    }
    if refinement.comparison.status != AlgebraicRootComparisonStatus::OverlappingIntervals {
        return algebraic_difference_comparison_report(
            refinement.comparison.clone(),
            refinement,
            None,
        );
    }
    let translation = match translated_algebraic_root_difference(
        &refinement.refined_left,
        &refinement.refined_right,
        config.policy,
    ) {
        Ok(result) => result,
        Err(reason) => {
            let status = match reason {
                UncertaintyReason::StorageUnavailable => {
                    AlgebraicRootComparisonStatus::StorageUnavailable
                }
                UncertaintyReason::BudgetExhausted => {
                    AlgebraicRootComparisonStatus::BudgetExhausted
                }
                _ => AlgebraicRootComparisonStatus::Undecided,
            };
            return algebraic_difference_comparison_report(
                algebraic_comparison_report(status, None, None),
                refinement,
                None,
            );
        }
    };
    if let Some(difference_value) = translation
        && let Some(ordering) = algebraic_value_sign(&difference_value, config.policy)
    {
        let difference = algebraic_arithmetic_report(
            AlgebraicRootArithmeticOp::Subtract,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
            Some(difference_value),
            None,
            Some("selected roots are exact translates of one another".to_owned()),
        );
        let comparison = algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Compared,
            Some(ordering),
            Some("comparison decided by an exact translated-root difference".to_owned()),
        );
        return algebraic_difference_comparison_report(comparison, refinement, Some(difference));
    }

    let difference = arithmetic_algebraic_root_representations(
        &refinement.refined_left,
        Some(&refinement.refined_right),
        AlgebraicRootArithmeticOp::Subtract,
        config.policy,
    );
    let comparison = match difference.status {
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
        | AlgebraicRootArithmeticStatus::ComputedExactRealWitness => {
            let Some(value) = difference.exact_result.as_ref() else {
                return algebraic_difference_comparison_report(
                    algebraic_comparison_report(
                        AlgebraicRootComparisonStatus::Undecided,
                        None,
                        Some("difference arithmetic omitted exact witness".to_owned()),
                    ),
                    refinement,
                    Some(difference),
                );
            };
            match algebraic_value_sign(value, config.policy) {
                Some(ordering) => algebraic_comparison_report(
                    AlgebraicRootComparisonStatus::Compared,
                    Some(ordering),
                    Some("comparison decided by exact difference witness".to_owned()),
                ),
                None => algebraic_comparison_report(
                    AlgebraicRootComparisonStatus::Undecided,
                    None,
                    Some("could not compare exact difference to zero".to_owned()),
                ),
            }
        }
        AlgebraicRootArithmeticStatus::ComputedRepresentation => {
            let Some(root) = difference.result_representation.as_ref() else {
                return algebraic_difference_comparison_report(
                    algebraic_comparison_report(
                        AlgebraicRootComparisonStatus::Undecided,
                        None,
                        Some("difference arithmetic omitted represented result".to_owned()),
                    ),
                    refinement,
                    Some(difference),
                );
            };
            match represented_root_sign(root, config.policy) {
                Some(ordering) => algebraic_comparison_report(
                    AlgebraicRootComparisonStatus::Compared,
                    Some(ordering),
                    Some("comparison decided by constructed algebraic difference".to_owned()),
                ),
                None => algebraic_comparison_report(
                    AlgebraicRootComparisonStatus::Undecided,
                    None,
                    Some("constructed difference interval did not separate from zero".to_owned()),
                ),
            }
        }
        AlgebraicRootArithmeticStatus::InvalidEvidence
        | AlgebraicRootArithmeticStatus::CertifiedZeroDenominator => algebraic_comparison_report(
            AlgebraicRootComparisonStatus::InvalidEvidence,
            None,
            difference.message.clone(),
        ),
        AlgebraicRootArithmeticStatus::StorageUnavailable => algebraic_comparison_report(
            AlgebraicRootComparisonStatus::StorageUnavailable,
            None,
            None,
        ),
        AlgebraicRootArithmeticStatus::BudgetExhausted => algebraic_comparison_report(
            AlgebraicRootComparisonStatus::BudgetExhausted,
            None,
            difference.message.clone(),
        ),
        AlgebraicRootArithmeticStatus::NonRationalInput
        | AlgebraicRootArithmeticStatus::Undecided => algebraic_comparison_report(
            AlgebraicRootComparisonStatus::Undecided,
            None,
            difference.message.clone(),
        ),
    };
    algebraic_difference_comparison_report(comparison, refinement, Some(difference))
}

/// Finds `left - right` when the selected roots are related by an exact
/// translation inferred from their defining polynomials.
///
/// For degree `n` polynomials, translating `P(x)` to `P(y - offset)` changes
/// the normalized next-to-leading coefficient by `-n * offset`. The resulting
/// candidate is accepted only after affine construction and an exact
/// common-root proof on the translated isolator, so unrelated polynomials
/// cannot turn the coefficient heuristic into topology evidence.
///
/// Both policies require certified evidence. `Ok(None)` means the inputs
/// failed local replay, the equations lack equal degree or rational coefficients,
/// or no translation was certified. It does not rule out an affine map.
/// A refused proof row returns `StorageUnavailable`. Denied work or
/// observed cancellation returns `BudgetExhausted`. Retry these errors
/// in a fresh scope before attempting another proof. The work scope
/// does not bound all scalar arithmetic or allocation.
pub fn translated_algebraic_root_difference(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<Option<Real>, UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let offset = translation_offset(left, right);
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let Some(offset) = offset else {
        return Ok(None);
    };
    Ok(affine_candidate_certified(
        left,
        right,
        Real::one(),
        offset.clone(),
        policy.certified_only(),
    )?
    .then(|| -offset))
}

/// Infer the shift of two equal-degree rational polynomials from the
/// difference of their root means. This does not certify either selection.
fn translation_offset(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Option<Real> {
    replay_root_comparison_inputs(left, right).ok()?;
    let left_coefficients = &left.polynomial_coefficients;
    let right_coefficients = &right.polynomial_coefficients;
    if left_coefficients.len() != right_coefficients.len() || left_coefficients.len() < 2 {
        return None;
    }
    if left_coefficients
        .iter()
        .chain(right_coefficients)
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return None;
    }
    let degree = left_coefficients.len() - 1;
    let left_leading = left_coefficients.last()?;
    let right_leading = right_coefficients.last()?;
    let left_next = &left_coefficients[degree - 1];
    let right_next = &right_coefficients[degree - 1];
    let left_normalized = (left_next.clone() / left_leading.clone()).ok()?;
    let right_normalized = (right_next.clone() / right_leading.clone()).ok()?;
    let degree = u64::try_from(degree).ok()?;
    ((left_normalized - right_normalized) / Real::from(degree)).ok()
}

/// Test a candidate by transporting the left selection and proving a
/// common root. False means the candidate was not certified. Resource
/// stops must reach the caller before it considers another candidate.
#[inline]
fn affine_candidate_certified(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    policy: PredicatePolicy,
) -> Result<bool, UncertaintyReason> {
    let image = transform_algebraic_root_affine(left, scale, offset, policy);
    match image.status {
        AlgebraicRootAffineTransformStatus::StorageUnavailable => {
            return Err(UncertaintyReason::StorageUnavailable);
        }
        AlgebraicRootAffineTransformStatus::BudgetExhausted => {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        AlgebraicRootAffineTransformStatus::Transformed => {}
        _ => return Ok(false),
    }
    let transformed = image
        .representation
        .as_ref()
        .expect("a transformed affine root retains its representation");
    let proof = admitted_represented_roots_share_isolated_common_root(transformed, right, policy);
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    match proof {
        Err(SturmError::StorageUnavailable) => Err(UncertaintyReason::StorageUnavailable),
        result => Ok(result == Ok(true)),
    }
}

/// Finds a strictly certified exact affine relation between two selected roots.
///
/// The defining polynomials are first centered at the mean of all of their
/// complex roots.  If `right = scale * left + offset`, corresponding centered
/// monic coefficients of codimension `m` differ by `scale^m`.  The first
/// informative coefficient therefore supplies at most two exact scale
/// candidates.  A candidate is returned only after [`transform_algebraic_root_affine`]
/// and an exact common-root proof certify the selected isolating intervals;
/// coefficient inference alone is never accepted as evidence.
///
/// `Ok(None)` includes failed local replay, unequal degrees and
/// inconclusive candidates. It does not prove independence. Use
/// [`crate::represented_affine_relation`] to also test equality across
/// different equations. A refused proof row (`StorageUnavailable`) or
/// interrupted work (`BudgetExhausted`) stops the search before any
/// further candidate. Scalar arithmetic and allocation can still grow
/// with the degree and coefficient complexity.
pub fn algebraic_root_affine_relation(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Result<Option<AlgebraicRootAffineRelation>, UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let candidates = affine_candidates(left, right);
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let Some(candidates) = candidates else {
        return Ok(None);
    };
    for scale in candidates.scales.into_iter().flatten() {
        let offset = &candidates.right_mean - &scale * &candidates.left_mean;
        if affine_candidate_certified(
            left,
            right,
            scale.clone(),
            offset.clone(),
            PredicatePolicy::STRICT,
        )? {
            return Ok(Some(AlgebraicRootAffineRelation { scale, offset }));
        }
    }
    Ok(None)
}

/// Coefficient evidence for possible affine substitutions before checking
/// the two selected real roots.
struct AffineCandidates {
    /// Mean of all complex roots of the left polynomial with multiplicity.
    left_mean: Real,
    /// Corresponding mean for the target, fixing the offset for each scale.
    right_mean: Real,
    /// Principal scale and, for even powers, its opposite. Identically
    /// vanishing centered coefficients use just the unit scale.
    scales: [Option<Real>; 2],
}

/// Read centered coefficients in descending order. A mismatched zero,
/// failed division or unresolved sign yields no candidates.
// Release coefficient arithmetic temporaries before certifying a candidate.
#[inline(never)]
fn affine_candidates(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Option<AffineCandidates> {
    let policy = PredicatePolicy::STRICT;
    let left_coefficients = &left.polynomial_coefficients;
    let right_coefficients = &right.polynomial_coefficients;
    replay_root_comparison_inputs(left, right).ok()?;
    if left_coefficients.len() != right_coefficients.len() || left_coefficients.len() < 2 {
        return None;
    }

    let degree = left_coefficients.len() - 1;
    let degree_real = Real::from(u64::try_from(degree).ok()?);
    let left_leading = left_coefficients.last()?;
    let right_leading = right_coefficients.last()?;
    let left_mean = -((left_coefficients[degree - 1].clone() / left_leading.clone()).ok()?
        / degree_real.clone())
    .ok()?;
    let right_mean = -((right_coefficients[degree - 1].clone() / right_leading.clone()).ok()?
        / degree_real)
        .ok()?;
    // Only the first informative centered coefficient is needed. Shifting
    // the whole polynomial by a mean with a wide denominator inflates every
    // coefficient; each needed one is instead the O(degree) sum
    // c_k = sum_{j >= k} a_j C(j, k) mean^(j - k).
    let centered_coefficient = |coefficients: &[Real], mean: &Real, index: usize| {
        let mut sum = Real::zero();
        let mut power = Real::one();
        // C(index, index) = 1 and C(j + 1, index) = C(j, index) (j + 1) / (j + 1 - index).
        let mut binomial = Real::one();
        for (offset, coefficient) in coefficients[index..].iter().enumerate() {
            if offset != 0 {
                let row = u64::try_from(index + offset).ok()?;
                let column = u64::try_from(offset).ok()?;
                binomial = ((&binomial * &Real::from(row)) / Real::from(column)).ok()?;
            }
            sum += &(coefficient * &binomial) * &power;
            power = &power * mean;
        }
        Some(sum)
    };

    let mut scales = [None, None];
    for coefficient_index in (0..degree.saturating_sub(1)).rev() {
        let left = (centered_coefficient(left_coefficients, &left_mean, coefficient_index)?
            / left_leading.clone())
        .ok()?;
        let right = (centered_coefficient(right_coefficients, &right_mean, coefficient_index)?
            / right_leading.clone())
        .ok()?;
        let left_zero = algebraic_value_sign(&left, policy)? == Ordering::Equal;
        let right_zero = algebraic_value_sign(&right, policy)? == Ordering::Equal;
        if left_zero || right_zero {
            if left_zero != right_zero {
                return None;
            }
            continue;
        }
        let exponent = degree.checked_sub(coefficient_index)?;
        let exponent_u32 = u32::try_from(exponent).ok()?;
        // Centering may cancel nonrational coefficients without producing a
        // rational payload. Normalize a proved rational power before taking
        // its root, while retaining every genuinely nonrational candidate.
        let power = (right / left).ok()?;
        let power = power
            .exact_rational_normal_form()
            .map(Real::new)
            .unwrap_or(power);
        let scale = power.root_n(exponent_u32).ok()?;
        scales[0] = Some(scale.clone());
        if exponent.is_multiple_of(2) {
            scales[1] = Some(-scale);
        }
        break;
    }
    if scales[0].is_none() {
        scales[0] = Some(Real::one());
    }
    Some(AffineCandidates {
        left_mean,
        right_mean,
        scales,
    })
}

/// Compare admitted points by value or incidence. For two proper intervals,
/// count common roots in their half-open intersection. Failure to order the
/// bounds leaves the question open. A refused proof row stops this attempt.
pub(super) fn admitted_represented_roots_share_isolated_common_root(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<bool, SturmError> {
    match (left.admitted_point_value(), right.admitted_point_value()) {
        (Some(left), Some(right)) => {
            return compare_algebraic_values(left, right, policy)
                .map(|order| order == Ordering::Equal)
                .ok_or(SturmError::Undecided);
        }
        (Some(point), None) => {
            return admitted_exact_point_is_represented_root(point, right, policy)
                .ok_or(SturmError::Undecided);
        }
        (None, Some(point)) => {
            return admitted_exact_point_is_represented_root(point, left, policy)
                .ok_or(SturmError::Undecided);
        }
        (None, None) => {}
    }
    let lower = match compare_algebraic_values(&left.interval.lower, &right.interval.lower, policy)
        .ok_or(SturmError::Undecided)?
    {
        Ordering::Less => &right.interval.lower,
        Ordering::Equal | Ordering::Greater => &left.interval.lower,
    };
    let upper = match compare_algebraic_values(&left.interval.upper, &right.interval.upper, policy)
        .ok_or(SturmError::Undecided)?
    {
        Ordering::Greater => &right.interval.upper,
        Ordering::Equal | Ordering::Less => &left.interval.upper,
    };
    polynomials_share_one_root_in_interval(
        &left.polynomial_coefficients,
        &right.polynomial_coefficients,
        lower,
        upper,
        policy,
    )
}

/// Decide whether a proposed scalar is the value selected by an admitted
/// root. A stored witness takes precedence. Otherwise require incidence in
/// the owned interval, including its lower bound only for a singleton.
pub(super) fn admitted_exact_point_is_represented_root(
    point: &Real,
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<bool> {
    if let Some(witness) = root.exact_point_witness() {
        return Some(compare_algebraic_values(point, witness, policy)? == Ordering::Equal);
    }
    let lower_order = compare_algebraic_values(point, &root.interval.lower, policy)?;
    if lower_order == Ordering::Less
        || (lower_order == Ordering::Equal
            && compare_algebraic_values(&root.interval.lower, &root.interval.upper, policy)?
                == Ordering::Less)
        || compare_algebraic_values(point, &root.interval.upper, policy)? == Ordering::Greater
    {
        return Some(false);
    }
    Some(
        algebraic_value_sign(
            &evaluate_polynomial(&root.polynomial_coefficients, point),
            policy,
        )? == Ordering::Equal,
    )
}

/// Compute exact arithmetic for represented roots under an explicit predicate
/// policy.
///
/// Binary operations require a right operand. Pass `None` for unary negation.
/// Two stored point witnesses can supply a scalar result. One stored witness
/// can act as a scalar in an affine or linear-fractional map. For two matching
/// selections, identities and the defining polynomial can avoid a binary
/// resultant. Independent interval selections use the degree-limited
/// [`transform_algebraic_roots_binary`]. Its source refinement can exceed
/// 64 steps per root for rational data. Supply a [`crate::work_budget`]
/// scope to limit bisections. Negation reflects the root and preserves endpoint
/// ownership. Interval-only inputs rely on upstream one-root isolation.
///
/// Division distinguishes a proved zero denominator from an unresolved
/// domain. The identities `0/α = 0` and `α/α = 1` require only a proof that
/// α is nonzero. General quotients may still require bounds excluding zero.
///
/// Input replay and construction use certified predicates under both
/// policies. Check the status before reading either payload. Exhaustion of
/// the enclosing work scope suppresses both scalar and represented output.
pub fn arithmetic_algebraic_root_representations(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootArithmeticReport {
    let policy = policy.certified_only();
    if let Some(error) = crate::work_budget::exhaustion() {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::BudgetExhausted,
            None,
            None,
            Some(error.to_string()),
        );
    }
    if !left.is_valid() || right.is_some_and(|root| !root.is_valid()) {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::InvalidEvidence,
            None,
            None,
            Some("algebraic root arithmetic requires valid represented inputs".to_owned()),
        );
    }
    if operation != AlgebraicRootArithmeticOp::Negate && right.is_none() {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::InvalidEvidence,
            None,
            None,
            Some("binary algebraic root arithmetic requires a right input".to_owned()),
        );
    }
    if let Some(report) = arithmetic_with_exact_point_operands(left, right, operation, policy) {
        return report;
    }
    if let Some(report) = arithmetic_with_one_exact_point_scalar(left, right, operation, policy) {
        return report;
    }
    if let Some(report) = arithmetic_with_same_representation(left, right, operation, policy) {
        return report;
    }
    if let Some(report) =
        arithmetic_with_independent_representations(left, right, operation, policy)
    {
        return report;
    }
    if operation == AlgebraicRootArithmeticOp::Negate {
        if let Some(report) = arithmetic_replay_failure(left, right, operation) {
            return report;
        }
        return match negate_algebraic_root_representation(left) {
            Ok(image) => algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::ComputedRepresentation,
                None,
                Some(image),
                None,
            ),
            Err(status) => algebraic_arithmetic_report(
                operation,
                status,
                None,
                None,
                Some("could not certify root ownership across negation".to_owned()),
            ),
        };
    }
    algebraic_arithmetic_report(
        operation,
        AlgebraicRootArithmeticStatus::NonRationalInput,
        None,
        None,
        Some("represented-root arithmetic exceeded the supported exact constructions".to_owned()),
    )
}

/// Check the live fields independently of the saved report. Rational data
/// and canonical linear point equations have direct exact checks. Other
/// payloads use the strict structural validator.
pub(super) fn algebraic_root_payload_replays_strictly(root: &AlgebraicRootRepresentation) -> bool {
    strict_root_payload_validity(root) == Some(true)
}

/// Replay the current payload, distinguishing proved invalidity from a strict
/// decision that could not finish. The stored admission is checked by callers.
pub(super) fn strict_root_payload_validity(root: &AlgebraicRootRepresentation) -> Option<bool> {
    if let Some(valid) = replay_rational_arithmetic_input(root) {
        return Some(valid);
    }
    if let Some(point) = root.interval.exact_root.as_ref()
        && root.interval.distinct_root_count == 1
        && root.interval.lower == *point
        && root.interval.upper == *point
        && root.polynomial_coefficients.len() == 2
        && root.polynomial_coefficients[1]
            .exact_rational_ref()
            .is_some_and(Rational::is_one)
        && exact_values_are_negations(&root.polynomial_coefficients[0], point)
    {
        return Some(true);
    }
    match validate_algebraic_root_representation(root, PredicatePolicy::STRICT).status {
        AlgebraicRootValidationStatus::Valid => Some(true),
        AlgebraicRootValidationStatus::Undecided => None,
        _ => Some(false),
    }
}

#[inline]
/// Check both saved admissions, then replay the left and right payloads in order.
/// Stop before inspecting either payload on an already denied scope.
/// A refuted payload and an unresolved strict proof have distinct comparison outcomes.
fn replay_root_comparison_inputs(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Result<(), AlgebraicRootComparisonStatus> {
    crate::work_budget::check_work().map_err(|_| AlgebraicRootComparisonStatus::BudgetExhausted)?;
    if !left.is_valid() || !right.is_valid() {
        return Err(AlgebraicRootComparisonStatus::InvalidEvidence);
    }
    for root in [left, right] {
        match strict_root_payload_validity(root) {
            Some(true) => {}
            Some(false) => return Err(AlgebraicRootComparisonStatus::InvalidEvidence),
            None => return Err(AlgebraicRootComparisonStatus::Undecided),
        }
    }
    Ok(())
}

/// Compare rational scalars directly, otherwise ask the scalar policy for an
/// ordering. A caller publishing certified evidence must use a certified policy.
#[inline]
fn compare_algebraic_values(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        return left.partial_cmp(right);
    }
    compare_reals(left, right, policy).value()
}

#[inline]
/// Read a rational sign directly and otherwise compare the exact value to zero under the given policy.
fn algebraic_value_sign(value: &Real, policy: PredicatePolicy) -> Option<Ordering> {
    if let Some(value) = value.exact_rational_ref() {
        return Some(if value.is_negative() {
            Ordering::Less
        } else if value.is_zero() {
            Ordering::Equal
        } else {
            Ordering::Greater
        });
    }
    compare_reals(value, &Real::zero(), policy).value()
}

/// Check rational opposite values or the retained structural negation of two scalar expressions.
fn exact_values_are_negations(left: &Real, right: &Real) -> bool {
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        return rational_values_are_negations(left, right);
    }
    left.is_structural_negation_of(right)
}

#[inline]
/// Compare signs and stored numerator and denominator magnitudes, treating two zeros alike.
fn rational_values_are_negations(left: &Rational, right: &Rational) -> bool {
    if left.is_zero() || right.is_zero() {
        left.is_zero() && right.is_zero()
    } else {
        left.is_negative() != right.is_negative()
            && left.numerator() == right.numerator()
            && left.denominator() == right.denominator()
    }
}

/// Replay the live operands in dispatch order. A strict predicate can leave a
/// point equation unresolved even when the source carries a valid admission.
fn arithmetic_replay_failure(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
) -> Option<AlgebraicRootArithmeticReport> {
    for root in std::iter::once(left).chain(right) {
        match strict_root_payload_validity(root) {
            Some(true) => {}
            Some(false) => return Some(stale_arithmetic_input_report(operation)),
            None => {
                return Some(algebraic_arithmetic_report(
                    operation,
                    AlgebraicRootArithmeticStatus::Undecided,
                    None,
                    None,
                    Some(
                        "could not certify represented input evidence under strict replay"
                            .to_owned(),
                    ),
                ));
            }
        }
    }
    None
}

/// Reject the operation after a saved admission disagrees with the current operand.
fn stale_arithmetic_input_report(
    operation: AlgebraicRootArithmeticOp,
) -> AlgebraicRootArithmeticReport {
    algebraic_arithmetic_report(
        operation,
        AlgebraicRootArithmeticStatus::InvalidEvidence,
        None,
        None,
        Some("algebraic root arithmetic rejected stale represented input evidence".to_owned()),
    )
}

/// Replay rational bounds, the claimed root count and any rational point
/// equation. A collapsed interval supplies its own candidate. Return
/// `None` when nonrational data needs the general strict replay.
fn replay_rational_arithmetic_input(root: &AlgebraicRootRepresentation) -> Option<bool> {
    if root.polynomial_coefficients.len() <= 1 {
        return Some(false);
    }
    let leading = root.polynomial_coefficients.last()?.exact_rational_ref()?;
    let lower = root.interval.lower.exact_rational_ref()?;
    let upper = root.interval.upper.exact_rational_ref()?;
    if let Some(point) = root
        .interval
        .exact_root
        .as_ref()
        .and_then(Real::exact_rational_ref)
        && root.interval.distinct_root_count == 1
        && root.polynomial_coefficients.len() == 2
        && leading.is_one()
        && lower == point
        && upper == point
        && root.polynomial_coefficients[0]
            .exact_rational_ref()
            .is_some_and(|constant| rational_values_are_negations(constant, point))
    {
        return Some(true);
    }
    if leading.is_zero() || lower > upper || root.interval.distinct_root_count != 1 {
        return Some(false);
    }
    let point = match &root.interval.exact_root {
        Some(point) => point.exact_rational_ref()?,
        None if lower == upper => lower,
        None => {
            return root
                .polynomial_coefficients
                .iter()
                .all(|coefficient| coefficient.exact_rational_ref().is_some())
                .then_some(true);
        }
    };
    if point < lower || point > upper {
        return Some(false);
    }
    if root.polynomial_coefficients.len() == 2
        && leading.is_one()
        && root.polynomial_coefficients[0]
            .exact_rational_ref()
            .is_some_and(|constant| rational_values_are_negations(constant, point))
    {
        return Some(true);
    }
    let mut value = Rational::zero();
    for coefficient in root.polynomial_coefficients.iter().rev() {
        value = &value * point + coefficient.exact_rational_ref()?;
    }
    Some(value.is_zero())
}

/// Replay the required point operands and evaluate their scalar operation. A binary operation needs two witnesses.
fn arithmetic_with_exact_point_operands(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootArithmeticReport> {
    let left_value = left.exact_point_witness()?;
    let right_value = if operation == AlgebraicRootArithmeticOp::Negate {
        None
    } else {
        Some(right?.exact_point_witness()?)
    };
    if let Some(report) = arithmetic_replay_failure(left, right, operation) {
        return Some(report);
    }
    let result = match operation {
        AlgebraicRootArithmeticOp::Negate => -left_value.clone(),
        AlgebraicRootArithmeticOp::Add
        | AlgebraicRootArithmeticOp::Subtract
        | AlgebraicRootArithmeticOp::Multiply
        | AlgebraicRootArithmeticOp::Divide => {
            let right_value = right_value.expect("binary exact-point arithmetic has a right value");
            match operation {
                AlgebraicRootArithmeticOp::Add => left_value.clone() + right_value.clone(),
                AlgebraicRootArithmeticOp::Subtract => left_value.clone() - right_value.clone(),
                AlgebraicRootArithmeticOp::Multiply => left_value.clone() * right_value.clone(),
                AlgebraicRootArithmeticOp::Divide => {
                    match left_value.clone() / right_value.clone() {
                        Ok(quotient) => quotient,
                        Err(hyperreal::Problem::DivideByZero) => {
                            return Some(zero_denominator_report());
                        }
                        Err(_) => {
                            let Some(reciprocal) =
                                crate::policy_division::reciprocal_with_policy(right_value, policy)
                            else {
                                if algebraic_value_sign(right_value, policy)
                                    == Some(Ordering::Equal)
                                {
                                    return Some(zero_denominator_report());
                                }
                                return Some(algebraic_arithmetic_report(
                                    operation,
                                    AlgebraicRootArithmeticStatus::Undecided,
                                    None,
                                    None,
                                    Some("exact point division failed".to_owned()),
                                ));
                            };
                            left_value.clone() * reciprocal
                        }
                    }
                }
                AlgebraicRootArithmeticOp::Negate => unreachable!("handled above"),
            }
        }
    };
    Some(exact_point_arithmetic_report(operation, result))
}

/// Report a certified pole after operand admission. The enclosing work scope
/// can still supersede this result with exhaustion.
fn zero_denominator_report() -> AlgebraicRootArithmeticReport {
    algebraic_arithmetic_report(
        AlgebraicRootArithmeticOp::Divide,
        AlgebraicRootArithmeticStatus::CertifiedZeroDenominator,
        None,
        None,
        Some("division by a selected zero root is undefined".to_owned()),
    )
}

/// Return the exact scalar result with the status matching its rational or general real storage.
fn exact_point_arithmetic_report(
    operation: AlgebraicRootArithmeticOp,
    result: Real,
) -> AlgebraicRootArithmeticReport {
    if result.exact_rational_ref().is_some() {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
            Some(result),
            None,
            None,
        );
    }
    algebraic_arithmetic_report(
        operation,
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness,
        Some(result),
        None,
        None,
    )
}

/// Reserve both coefficients of y−v before negating the exact point.
/// The selector retains its own bounds and provenance.
#[inline(always)]
pub(crate) fn linear_point_equation(value: &Real) -> Result<Vec<Real>, TryReserveError> {
    let mut coefficients = reserved_row(2)?;
    coefficients.push(-value.clone());
    coefficients.push(Real::one());
    Ok(coefficients)
}

#[inline(always)]
/// Represent the supplied point v by y−v and a closed singleton, preserving the source identifiers.
/// Reserve both coefficients before publishing either endpoint. Callers
/// that need a fresh validation report replay the resulting polynomial.
pub(crate) fn linear_point_carrier(
    source: &AlgebraicRootRepresentation,
    value: Real,
) -> Result<AlgebraicRootRepresentation, std::collections::TryReserveError> {
    let polynomial_coefficients = linear_point_equation(&value)?;
    let exact_root = Some(value.clone());
    Ok(AlgebraicRootRepresentation {
        constraint_index: source.constraint_index,
        symbol: source.symbol,
        interval_index: source.interval_index,
        polynomial_coefficients,
        interval: IsolatedRootInterval {
            lower: value.clone(),
            upper: value,
            exact_root,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport::valid(),
    })
}

/// The equation y−v and its singleton select v by construction. Check
/// this invariant under strict predicates in debug builds.
#[inline(always)]
pub(crate) fn canonical_linear_value_representation(
    source: &AlgebraicRootRepresentation,
    value: Real,
) -> Result<AlgebraicRootRepresentation, std::collections::TryReserveError> {
    let representation = linear_point_carrier(source, value)?;
    debug_assert_eq!(
        validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid,
        "canonical linear exact-value representation must validate",
    );
    Ok(representation)
}

/// Treat the sole explicit witness as a scalar. Apply an affine map
/// for a translation or a nonzero scale, and a linear-fractional map
/// for a nonzero scalar divided by a selected root. Zero products and
/// dividends need separate validation because those maps are singular.
/// Return no report for unary operations or matching witness counts.
fn arithmetic_with_one_exact_point_scalar(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootArithmeticReport> {
    if operation == AlgebraicRootArithmeticOp::Negate {
        return None;
    }
    let right = right?;
    let left_value = left.exact_point_witness();
    let right_value = right.exact_point_witness();
    match (left_value, right_value) {
        (Some(_), Some(_)) | (None, None) => None,
        (Some(scalar), None) => {
            if let Some(report) = arithmetic_replay_failure(left, None, operation) {
                return Some(report);
            }
            match operation {
                AlgebraicRootArithmeticOp::Add => Some(affine_transform_arithmetic_report(
                    right,
                    Real::one(),
                    scalar.clone(),
                    operation,
                    policy,
                    "left exact point scalar added to represented right root",
                )),
                AlgebraicRootArithmeticOp::Subtract => Some(affine_transform_arithmetic_report(
                    right,
                    -Real::one(),
                    scalar.clone(),
                    operation,
                    policy,
                    "represented right root subtracted from left exact point scalar",
                )),
                AlgebraicRootArithmeticOp::Multiply => Some(multiply_by_exact_scalar_report(
                    right, scalar, operation, policy,
                )),
                AlgebraicRootArithmeticOp::Divide => Some(divide_exact_scalar_by_root_report(
                    right, scalar, operation, policy,
                )),
                AlgebraicRootArithmeticOp::Negate => unreachable!("handled above"),
            }
        }
        (None, Some(scalar)) => {
            if let Some(report) = arithmetic_replay_failure(right, None, operation) {
                return Some(report);
            }
            match operation {
                AlgebraicRootArithmeticOp::Add => Some(affine_transform_arithmetic_report(
                    left,
                    Real::one(),
                    scalar.clone(),
                    operation,
                    policy,
                    "right exact point scalar added to represented left root",
                )),
                AlgebraicRootArithmeticOp::Subtract => Some(affine_transform_arithmetic_report(
                    left,
                    Real::one(),
                    -scalar.clone(),
                    operation,
                    policy,
                    "right exact point scalar subtracted from represented left root",
                )),
                AlgebraicRootArithmeticOp::Multiply => Some(multiply_by_exact_scalar_report(
                    left, scalar, operation, policy,
                )),
                AlgebraicRootArithmeticOp::Divide => Some(divide_by_exact_scalar_report(
                    left, scalar, operation, policy,
                )),
                AlgebraicRootArithmeticOp::Negate => unreachable!("handled above"),
            }
        }
    }
}

/// Select the exact zero product or transport the root by the certified nonzero scale.
fn multiply_by_exact_scalar_report(
    root: &AlgebraicRootRepresentation,
    scalar: &Real,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootArithmeticReport {
    let Some(ordering) = algebraic_value_sign(scalar, policy) else {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            None,
            Some("could not certify exact point scalar zero/nonzero for multiplication".to_owned()),
        );
    };
    if ordering == Ordering::Equal {
        if let Some(report) = arithmetic_replay_failure(root, None, operation) {
            return report;
        }
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
            Some(Real::zero()),
            None,
            None,
        );
    }
    affine_transform_arithmetic_report(
        root,
        scalar.clone(),
        Real::zero(),
        operation,
        policy,
        "represented root multiplied by nonzero exact point scalar",
    )
}

/// Require a nonzero scalar and use its exact inverse as the scale of the affine image.
fn divide_by_exact_scalar_report(
    root: &AlgebraicRootRepresentation,
    scalar: &Real,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootArithmeticReport {
    let Some(ordering) = algebraic_value_sign(scalar, policy) else {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            None,
            Some("could not certify exact point divisor zero/nonzero".to_owned()),
        );
    };
    if ordering == Ordering::Equal {
        if let Some(report) = arithmetic_replay_failure(root, None, operation) {
            return report;
        }
        return zero_denominator_report();
    }
    let Ok(scale) = crate::policy_division::reciprocal_after_certified_nonzero(scalar) else {
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            None,
            Some("could not invert exact point divisor exactly".to_owned()),
        );
    };
    affine_transform_arithmetic_report(
        root,
        scale,
        Real::zero(),
        operation,
        policy,
        "represented root divided by nonzero exact point scalar",
    )
}

/// Check the zero-dividend domain or construct the linear-fractional image c/x on its selected branch.
fn divide_exact_scalar_by_root_report(
    root: &AlgebraicRootRepresentation,
    scalar: &Real,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootArithmeticReport {
    let Some(ordering) = algebraic_value_sign(scalar, policy) else {
        if let Some(report) = arithmetic_replay_failure(root, None, operation) {
            return report;
        }
        if admitted_root_is_zero(root, policy) == Some(true) {
            return zero_denominator_report();
        }
        return algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            None,
            Some("could not certify exact point dividend zero/nonzero".to_owned()),
        );
    };
    if ordering == Ordering::Equal {
        if let Some(report) = arithmetic_replay_failure(root, None, operation) {
            return report;
        }
        return match admitted_root_is_zero(root, policy) {
            Some(false) => algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                Some(Real::zero()),
                None,
                None,
            ),
            Some(true) => zero_denominator_report(),
            None => algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::Undecided,
                None,
                None,
                Some("could not certify the represented divisor away from zero".to_owned()),
            ),
        };
    }
    let transform = transform_algebraic_root_mobius(
        root,
        Real::zero(),
        scalar.clone(),
        Real::one(),
        Real::zero(),
        policy,
    );
    match transform.status {
        AlgebraicRootMobiusTransformStatus::Transformed => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedRepresentation,
            None,
            transform.representation,
            Some("left exact point scalar divided by represented right root".to_owned()),
        ),
        AlgebraicRootMobiusTransformStatus::InvalidEvidence
        | AlgebraicRootMobiusTransformStatus::InvalidTransformedEvidence => {
            algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::InvalidEvidence,
                None,
                transform.representation,
                transform.message,
            )
        }
        AlgebraicRootMobiusTransformStatus::StorageUnavailable => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::StorageUnavailable,
            None,
            None,
            transform.message,
        ),
        AlgebraicRootMobiusTransformStatus::BudgetExhausted => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::BudgetExhausted,
            None,
            None,
            transform.message,
        ),
        AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator => zero_denominator_report(),
        AlgebraicRootMobiusTransformStatus::DenominatorMayVanish
            if admitted_root_is_zero(root, policy) == Some(true) =>
        {
            zero_denominator_report()
        }
        AlgebraicRootMobiusTransformStatus::NonInvertible
        | AlgebraicRootMobiusTransformStatus::DenominatorMayVanish
        | AlgebraicRootMobiusTransformStatus::Undecided => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            transform.representation,
            transform.message,
        ),
    }
}

/// Reduce two references to the same selected root α to a single-source
/// construction. Addition scales α by two. Subtraction and nonzero division
/// replay the source before returning zero or one. Squaring first tries the
/// quadratic defining relation and otherwise requests the polynomial image x².
/// Independent selections continue to binary resultant dispatch.
fn arithmetic_with_same_representation(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootArithmeticReport> {
    let right = right?;
    if !same_represented_root(left, right) {
        return None;
    }
    let image = match operation {
        AlgebraicRootArithmeticOp::Add => {
            return Some(affine_transform_arithmetic_report(
                left,
                Real::from(2),
                Real::zero(),
                operation,
                policy,
                "same represented root addition lowered to affine image",
            ));
        }
        AlgebraicRootArithmeticOp::Subtract => {
            if let Some(report) = arithmetic_replay_failure(left, None, operation) {
                return Some(report);
            }
            return Some(algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                Some(Real::zero()),
                None,
                Some("same represented root subtracted from itself".to_owned()),
            ));
        }
        AlgebraicRootArithmeticOp::Multiply => {
            if let Some(report) = same_rational_quadratic_square_report(left, operation, policy) {
                return Some(report);
            }
            // The polynomial constructor reserves its own report row.
            // Borrow the fixed map so no unchecked allocation precedes it.
            [Real::zero(), Real::zero(), Real::one()]
        }
        AlgebraicRootArithmeticOp::Divide => {
            if let Some(report) = arithmetic_replay_failure(left, None, operation) {
                return Some(report);
            }
            match admitted_root_is_zero(left, policy) {
                Some(true) => return Some(zero_denominator_report()),
                Some(false) => {}
                None => {
                    return Some(algebraic_arithmetic_report(
                        operation,
                        AlgebraicRootArithmeticStatus::Undecided,
                        None,
                        None,
                        Some(
                            "same represented root division requires nonzero root evidence"
                                .to_owned(),
                        ),
                    ));
                }
            }
            return Some(algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                Some(Real::one()),
                None,
                Some("same nonzero represented root divided by itself".to_owned()),
            ));
        }
        AlgebraicRootArithmeticOp::Negate => return None,
    };
    let transform = transform_algebraic_root_polynomial_image(left, &image, policy);
    Some(match transform.status {
        AlgebraicRootPolynomialImageStatus::Transformed => {
            let exact_result = transform
                .representation
                .as_ref()
                .and_then(AlgebraicRootRepresentation::exact_point_witness)
                .filter(|value| value.exact_rational_ref().is_some())
                .cloned();
            if exact_result.is_some() {
                algebraic_arithmetic_report(
                    operation,
                    AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
                    exact_result,
                    None,
                    Some(
                        "same represented root arithmetic reduced to an exact rational witness"
                            .to_owned(),
                    ),
                )
            } else {
                algebraic_arithmetic_report(
                    operation,
                    AlgebraicRootArithmeticStatus::ComputedRepresentation,
                    None,
                    transform.representation,
                    Some("same represented root arithmetic lowered to polynomial image".to_owned()),
                )
            }
        }
        AlgebraicRootPolynomialImageStatus::InvalidEvidence
        | AlgebraicRootPolynomialImageStatus::InvalidTransformedEvidence => {
            algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::InvalidEvidence,
                None,
                transform.representation,
                transform.message,
            )
        }
        AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation => {
            algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::NonRationalInput,
                None,
                transform.representation,
                transform.message,
            )
        }
        AlgebraicRootPolynomialImageStatus::InvalidImagePolynomial
        | AlgebraicRootPolynomialImageStatus::ImageIsolationFailed
        | AlgebraicRootPolynomialImageStatus::UnsupportedDegree
        | AlgebraicRootPolynomialImageStatus::Undecided => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            transform.representation,
            transform.message,
        ),
        AlgebraicRootPolynomialImageStatus::StorageUnavailable => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::StorageUnavailable,
            None,
            None,
            transform.message,
        ),
        AlgebraicRootPolynomialImageStatus::BudgetExhausted => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::BudgetExhausted,
            None,
            None,
            transform.message,
        ),
    })
}

/// For ax²+bx+c=0, express the selected square as (−b/a)x−c/a, with a direct constant when b=0.
fn same_rational_quadratic_square_report(
    left: &AlgebraicRootRepresentation,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootArithmeticReport> {
    let [constant, linear, quadratic] = left.polynomial_coefficients.as_slice() else {
        return None;
    };
    let constant = constant.exact_rational_ref()?;
    let linear = linear.exact_rational_ref()?;
    let quadratic = quadratic.exact_rational_ref()?;
    if quadratic.is_zero() {
        return Some(stale_arithmetic_input_report(operation));
    }
    let scale = -(linear / quadratic);
    let offset = -(constant / quadratic);
    if scale.is_zero() {
        if let Some(report) = arithmetic_replay_failure(left, None, operation) {
            return Some(report);
        }
        return Some(algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedExactRationalWitness,
            Some(Real::new(offset)),
            None,
            Some("same quadratic root square reduced to an exact rational witness".to_owned()),
        ));
    }
    Some(affine_transform_arithmetic_report(
        left,
        Real::new(scale),
        Real::new(offset),
        operation,
        policy,
        "same quadratic root square reduced through its defining relation",
    ))
}

/// Lowers independent add/subtract/multiply/divide to resultant-backed construction.
///
/// Independent unwitnessed selections use [`crate::transform_algebraic_roots_binary`].
/// It can narrow a divisor around its selected root to exclude zero,
/// then contract both sources to separate competing resultant roots.
/// A failed separation leaves the arithmetic value undecided.
fn arithmetic_with_independent_representations(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<AlgebraicRootArithmeticReport> {
    let right = right?;
    if left.exact_point_witness().is_some() || right.exact_point_witness().is_some() {
        return None;
    }
    if !matches!(
        operation,
        AlgebraicRootArithmeticOp::Add
            | AlgebraicRootArithmeticOp::Subtract
            | AlgebraicRootArithmeticOp::Multiply
            | AlgebraicRootArithmeticOp::Divide
    ) {
        return None;
    }
    let transform = transform_algebraic_roots_binary(left, right, operation, policy);
    Some(match transform.status {
        AlgebraicRootBinaryTransformStatus::Transformed => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedRepresentation,
            None,
            transform.representation,
            Some("independent represented-root arithmetic lowered to exact resultant".to_owned()),
        ),
        AlgebraicRootBinaryTransformStatus::InvalidEvidence
        | AlgebraicRootBinaryTransformStatus::InvalidTransformedEvidence => {
            algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::InvalidEvidence,
                None,
                transform.representation,
                transform.message,
            )
        }
        AlgebraicRootBinaryTransformStatus::UnsupportedCoefficient => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::NonRationalInput,
            None,
            transform.representation,
            transform.message,
        ),
        AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
            if admitted_root_is_zero(right, policy) == Some(true) =>
        {
            zero_denominator_report()
        }
        AlgebraicRootBinaryTransformStatus::UnsupportedOperation
        | AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero
        | AlgebraicRootBinaryTransformStatus::UnsupportedDegree
        | AlgebraicRootBinaryTransformStatus::NonIsolatingImageInterval
        | AlgebraicRootBinaryTransformStatus::Undecided => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            transform.representation,
            transform.message,
        ),
        AlgebraicRootBinaryTransformStatus::StorageUnavailable => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::StorageUnavailable,
            None,
            None,
            transform.message,
        ),
        AlgebraicRootBinaryTransformStatus::BudgetExhausted => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::BudgetExhausted,
            None,
            None,
            transform.message,
        ),
    })
}

/// Translate affine image outcomes into arithmetic status while retaining the selected output and diagnostics.
fn affine_transform_arithmetic_report(
    root: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
    success_message: &str,
) -> AlgebraicRootArithmeticReport {
    let transform = transform_algebraic_root_affine(root, scale, offset, policy);
    match transform.status {
        AlgebraicRootAffineTransformStatus::Transformed => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::ComputedRepresentation,
            None,
            transform.representation,
            Some(success_message.to_owned()),
        ),
        AlgebraicRootAffineTransformStatus::InvalidEvidence
        | AlgebraicRootAffineTransformStatus::InvalidTransformedEvidence => {
            algebraic_arithmetic_report(
                operation,
                AlgebraicRootArithmeticStatus::InvalidEvidence,
                None,
                transform.representation,
                transform.message,
            )
        }
        AlgebraicRootAffineTransformStatus::ZeroScale
        | AlgebraicRootAffineTransformStatus::Undecided => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::Undecided,
            None,
            transform.representation,
            transform.message,
        ),
        AlgebraicRootAffineTransformStatus::StorageUnavailable => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::StorageUnavailable,
            None,
            None,
            transform.message,
        ),
        AlgebraicRootAffineTransformStatus::BudgetExhausted => algebraic_arithmetic_report(
            operation,
            AlgebraicRootArithmeticStatus::BudgetExhausted,
            None,
            None,
            transform.message,
        ),
    }
}

/// Require every saved admission before replaying the live payloads in
/// operand order. Return the image operation's own failure status on the
/// first refuted or unresolved source. This uses the full structural validator
/// used by the image constructors, including its strict leading-coefficient test.
pub(super) fn transform_input_failure<S>(
    roots: &[&AlgebraicRootRepresentation],
    invalid: S,
    undecided: S,
) -> Option<S> {
    if roots.iter().any(|root| !root.is_valid()) {
        return Some(invalid);
    }
    for root in roots {
        match validate_algebraic_root_representation(root, PredicatePolicy::STRICT).status {
            AlgebraicRootValidationStatus::Valid => {}
            AlgebraicRootValidationStatus::Undecided => return Some(undecided),
            _ => return Some(invalid),
        }
    }
    None
}

/// Construct the exact affine image `beta = scale * alpha + offset`.
///
/// If `alpha` is represented by `P(x)` of degree `n` and `scale != 0`, then
/// `beta` is represented by `scale^n * P((y - offset) / scale)`. This keeps
/// all coefficients exact and preserves the isolating interval by transforming
/// endpoints, rather than sampling a midpoint. Positive-width isolators own
/// `(lower, upper]`. A decreasing transform separates boundary roots
/// before reversing a proper interval. After eight batches of eight
/// bisections, rational source rows and bounds admit doubling the
/// cumulative depth until separation or work refusal. Coincident
/// bounds transport the selected point directly. If the mapped payload cannot
/// be certified, one outward dyadic enclosure can supply independently ordered
/// bounds when strict polynomial replay isolates a unique root there. An
/// inconclusive source or image proof returns [`AlgebraicRootAffineTransformStatus::Undecided`].
/// The alternative enclosure costs one root-refinement unit in an active work
/// scope. A resource refusal or observed cancellation suppresses the output.
/// A refused point or interval polynomial row reports
/// [`AlgebraicRootAffineTransformStatus::StorageUnavailable`]. Scalar arithmetic,
/// scalar payloads and owned diagnostic copies can still allocate.
pub fn transform_algebraic_root_affine(
    root: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootAffineTransformReport {
    let policy = policy.certified_only();
    if let Some(status) = transform_input_failure(
        &[root],
        AlgebraicRootAffineTransformStatus::InvalidEvidence,
        AlgebraicRootAffineTransformStatus::Undecided,
    ) {
        return algebraic_affine_transform_report(
            status,
            scale,
            offset,
            None,
            Some("algebraic root representation must be valid before transformation".to_owned()),
        );
    }
    let Some(scale_sign) = algebraic_value_sign(&scale, policy) else {
        return algebraic_affine_transform_report(
            AlgebraicRootAffineTransformStatus::Undecided,
            scale,
            offset,
            None,
            Some("could not certify affine transform scale sign".to_owned()),
        );
    };
    if scale_sign == Ordering::Equal {
        return algebraic_affine_transform_report(
            AlgebraicRootAffineTransformStatus::ZeroScale,
            scale,
            offset,
            None,
            Some("affine algebraic-root construction requires nonzero scale".to_owned()),
        );
    }
    if root.exact_point_witness().is_none() && scale_sign == Ordering::Less {
        match reversing_interval_requires_refinement(root, policy) {
            Some(true) => {
                return transform_affine_after_ownership_refinement(root, scale, offset, policy);
            }
            Some(false) => {}
            None => {
                return algebraic_affine_transform_report(
                    AlgebraicRootAffineTransformStatus::Undecided,
                    scale,
                    offset,
                    None,
                    Some(
                        "could not decide source endpoint ownership for decreasing affine transform"
                            .to_owned(),
                    ),
                );
            }
        }
    }
    if let Some(source_value) = root.exact_point_witness() {
        if let (Some(source_value), Some(scale_value), Some(offset_value)) = (
            source_value.exact_rational_ref(),
            scale.exact_rational_ref(),
            offset.exact_rational_ref(),
        ) {
            let value = Real::from(scale_value * source_value + offset_value);
            return exact_affine_image(root, scale, offset, value);
        }
        let value = eval_affine(source_value, &scale, &offset);
        return exact_affine_image(root, scale, offset, value);
    }
    let polynomial_coefficients =
        match affine_transformed_polynomial(&root.polynomial_coefficients, &scale, &offset, policy)
        {
            Ok(Some(coefficients)) => coefficients,
            Ok(None) => {
                return algebraic_affine_transform_report(
                    AlgebraicRootAffineTransformStatus::Undecided,
                    scale,
                    offset,
                    None,
                    Some("could not construct transformed polynomial exactly".to_owned()),
                );
            }
            Err(_) => {
                return algebraic_affine_transform_report(
                    AlgebraicRootAffineTransformStatus::StorageUnavailable,
                    scale,
                    offset,
                    None,
                    None,
                );
            }
        };
    let Some(interval) = affine_transformed_interval(&root.interval, &scale, &offset, scale_sign)
    else {
        return algebraic_affine_transform_report(
            AlgebraicRootAffineTransformStatus::Undecided,
            scale,
            offset,
            None,
            Some("could not construct transformed isolating interval exactly".to_owned()),
        );
    };
    finish_affine_transform(
        root,
        scale,
        offset,
        polynomial_coefficients,
        interval,
        policy,
    )
}

#[cold]
/// Refine the source selection before applying a decreasing map with a root on a boundary.
fn transform_affine_after_ownership_refinement(
    root: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootAffineTransformReport {
    let refined =
        match refine_reversed_algebraic_root_ownership(root, policy) {
            Ok(refined) => refined,
            Err(IsolatedRootRefinementStatus::StorageUnavailable) => {
                return algebraic_affine_transform_report(
                    AlgebraicRootAffineTransformStatus::StorageUnavailable,
                    scale,
                    offset,
                    None,
                    None,
                );
            }
            Err(_) => return algebraic_affine_transform_report(
                AlgebraicRootAffineTransformStatus::Undecided,
                scale,
                offset,
                None,
                Some(
                    "could not refine source endpoint ownership for decreasing affine transform"
                        .to_owned(),
                ),
            ),
        };
    transform_algebraic_root_affine(&refined[0], scale, offset, policy)
}

/// Decides whether either stored endpoint annihilates a represented root's
/// defining polynomial.
///
/// Positive-width isolators own `(lower, upper]`.  An orientation-reversing
/// map swaps the numeric endpoints but not that ownership convention, so any
/// defining-polynomial root at either endpoint must be removed or collapsed
/// before the image interval can be stored safely.
#[inline(never)]
pub(crate) fn algebraic_root_interval_endpoints_are_roots(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<bool> {
    let policy = policy.certified_only();
    if integer_polynomial_modularly_excludes_endpoint_roots(
        &root.polynomial_coefficients,
        [&root.interval.lower, &root.interval.upper],
    ) {
        return Some(false);
    }
    algebraic_root_interval_endpoints_are_roots_slow(root, policy)
}

/// Decide whether reversing the bounds of an admitted selection could exchange
/// an owned root and an excluded endpoint. Root-free endpoints are safe at any
/// width. A point owns its value in either direction, even when only its bounds
/// record the selection. An unresolved endpoint test can still block reversal
/// of a positive-width interval.
pub(crate) fn reversing_interval_requires_refinement(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<bool> {
    let endpoint_root = algebraic_root_interval_endpoints_are_roots(root, policy);
    if endpoint_root == Some(false) || root.admitted_point_value().is_some() {
        Some(false)
    } else {
        endpoint_root
    }
}

#[cold]
/// Evaluate the defining polynomial at each endpoint in order when modular exclusion was inconclusive.
fn algebraic_root_interval_endpoints_are_roots_slow(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<bool> {
    for endpoint in [&root.interval.lower, &root.interval.upper] {
        if compare_reals(
            &Real::eval_poly(&root.polynomial_coefficients, endpoint),
            &Real::zero(),
            policy,
        )
        .value()?
            == Ordering::Equal
        {
            return Some(true);
        }
    }
    Some(false)
}

/// Prime below 2³² used for both endpoint Horner evaluations so a modular multiply-add fits u64.
const ENDPOINT_NONVANISHING_PRIME: u64 = 4_294_967_291;

#[inline(always)]
/// Certify two nonroots when both integer endpoint evaluations have nonzero residues modulo the test prime.
fn integer_polynomial_modularly_excludes_endpoint_roots(
    polynomial: &[Real],
    endpoints: [&Real; 2],
) -> bool {
    // One nonzero modular image is a complete certificate that an integer
    // polynomial does not vanish.  This keeps the overwhelmingly common small
    // integer endpoint check allocation-free; a zero residue is only
    // inconclusive and falls through to exact rational or Real evaluation.
    let Some(lower) = endpoints[0]
        .exact_rational_ref()
        .and_then(integer_mod_prime)
    else {
        return false;
    };
    let Some(upper) = endpoints[1]
        .exact_rational_ref()
        .and_then(integer_mod_prime)
    else {
        return false;
    };
    let mut values = [0_u64; 2];
    for coefficient in polynomial.iter().rev() {
        let Some(coefficient) = coefficient.exact_rational_ref().and_then(integer_mod_prime) else {
            return false;
        };
        values[0] = (values[0] * lower + coefficient) % ENDPOINT_NONVANISHING_PRIME;
        values[1] = (values[1] * upper + coefficient) % ENDPOINT_NONVANISHING_PRIME;
    }
    values.into_iter().all(|value| value != 0)
}

#[inline(always)]
/// Return the signed residue for integer inputs whose numerator magnitude fits a machine u64.
fn integer_mod_prime(value: &Rational) -> Option<u64> {
    if !value.is_integer() {
        return None;
    }
    let magnitude = u64::try_from(value.numerator()).ok()? % ENDPOINT_NONVANISHING_PRIME;
    Some(if value.is_negative() && magnitude != 0 {
        ENDPOINT_NONVANISHING_PRIME - magnitude
    } else {
        magnitude
    })
}

/// Schedule short batches first so easy images stop at the original
/// depths. After 64 steps, double the cumulative depth only when
/// shrinking the bounds must eventually separate the selected value.
/// A depth that would overflow ends the schedule without a proof.
/// Each refiner charges its own bisections, including partial batches.
pub(crate) fn image_refinement_batches(
    can_continue: impl FnOnce() -> bool,
) -> impl Iterator<Item = usize> {
    let initial = std::iter::repeat_n(
        ALGEBRAIC_IMAGE_REFINEMENT_STEPS,
        ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS,
    );
    let deeper = std::iter::once_with(can_continue).flat_map(|allowed| {
        let depth = ALGEBRAIC_IMAGE_REFINEMENT_STEPS * ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS;
        // Generate representable cumulative depths, then request only
        // the new half of each one.
        std::iter::successors(allowed.then_some(2 * depth), |total| total.checked_mul(2))
            .map(|total| total / 2)
    });
    initial.chain(deeper)
}

/// Require stored rational data for adaptive bisection. Exact midpoint
/// signs then decide every split. Symbolic endpoints or coefficients
/// keep the finite schedule because sign decisions can remain open.
pub(crate) fn rational_image_source(interval: &IsolatedRootInterval, polynomial: &[Real]) -> bool {
    polynomial
        .iter()
        .chain([&interval.lower, &interval.upper])
        .chain(interval.exact_root.as_ref())
        .all(|v| v.exact_rational_ref().is_some())
}

/// Refine until reversing the isolator preserves `(l, u]` ownership or
/// yields a point. A distinct excluded endpoint has positive distance
/// from the selected root, so rational bisection eventually removes it.
/// Propagate invalid or nonunit evidence. Inconclusive endpoint tests,
/// stagnation and the end of the schedule leave ownership undecided.
/// Reserve the source equation and diagnostic before refining. A refusal
/// leaves the original ownership intact and returns `StorageUnavailable`.
pub(crate) fn refine_reversed_algebraic_root_ownership(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<Box<[AlgebraicRootRepresentation; 1]>, IsolatedRootRefinementStatus> {
    crate::work_budget::check_work().map_err(|_| IsolatedRootRefinementStatus::BudgetExhausted)?;
    let mut owner =
        copy_boxed_selector(root).map_err(|_| IsolatedRootRefinementStatus::StorageUnavailable)?;
    let refined_root = &mut owner[0];
    let mut batches = image_refinement_batches(|| {
        rational_image_source(&root.interval, &root.polynomial_coefficients)
    });
    loop {
        if refined_root.interval.exact_root.is_some()
            || !algebraic_root_interval_endpoints_are_roots(refined_root, policy)
                .ok_or(IsolatedRootRefinementStatus::Undecided)?
        {
            return Ok(owner);
        }
        let Some(steps) = batches.next() else {
            break;
        };
        let refinement = refine_isolated_univariate_polynomial_interval(
            &refined_root.polynomial_coefficients,
            &refined_root.interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: steps,
            },
        );
        if !matches!(
            refinement.status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ) {
            return Err(refinement.status);
        }
        if refinement.refined_interval.as_ref() == Some(&refined_root.interval) {
            return Err(IsolatedRootRefinementStatus::Undecided);
        }
        refined_root.interval = refinement
            .refined_interval
            .ok_or(IsolatedRootRefinementStatus::Undecided)?;
        refined_root.validation = validate_algebraic_root_representation(refined_root, policy);
        if !refined_root.is_valid() {
            return Err(IsolatedRootRefinementStatus::Undecided);
        }
    }
    Err(IsolatedRootRefinementStatus::Undecided)
}

/// Keep the selector off recursive transform frames. A single reserved
/// slot makes both the owner and its contents fallible on stable Rust.
/// Release the copy scratch before starting an endpoint or pole proof.
#[inline(never)]
pub(crate) fn copy_boxed_selector(
    root: &AlgebraicRootRepresentation,
) -> Result<Box<[AlgebraicRootRepresentation; 1]>, TryReserveError> {
    let mut owner = reserved_row(1)?;
    owner.push(crate::represented_root::copy_represented_root(root)?);
    Ok(owner
        .into_boxed_slice()
        .try_into()
        .expect("one reserved selector"))
}

/// Attach the source identity to a linear carrier for an already evaluated affine point image.
fn exact_affine_image(
    root: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    value: Real,
) -> AlgebraicRootAffineTransformReport {
    let (status, representation) = match canonical_linear_value_representation(root, value) {
        Ok(point) => (AlgebraicRootAffineTransformStatus::Transformed, Some(point)),
        Err(_) => (AlgebraicRootAffineTransformStatus::StorageUnavailable, None),
    };
    algebraic_affine_transform_report(status, scale, offset, representation, None)
}

/// Validate the mapped isolator first. If a predicate stays undecided, try
/// a closed enclosure containing the entire image interval. Uniqueness there
/// selects the same root, including when a mapped endpoint is itself a root.
fn finish_affine_transform(
    root: &AlgebraicRootRepresentation,
    scale: Real,
    offset: Real,
    polynomial_coefficients: Vec<Real>,
    interval: IsolatedRootInterval,
    policy: PredicatePolicy,
) -> AlgebraicRootAffineTransformReport {
    let mut representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport::valid(),
    };
    if let Err(reason) = validate_transported_root_image(&mut representation, policy) {
        return algebraic_affine_transform_report(
            if reason == UncertaintyReason::StorageUnavailable {
                AlgebraicRootAffineTransformStatus::StorageUnavailable
            } else {
                AlgebraicRootAffineTransformStatus::BudgetExhausted
            },
            scale,
            offset,
            None,
            None,
        );
    }
    if representation.validation.status == AlgebraicRootValidationStatus::Undecided {
        return algebraic_affine_transform_report(
            AlgebraicRootAffineTransformStatus::Undecided,
            scale,
            offset,
            Some(representation),
            Some("could not certify the transformed algebraic-root evidence".to_owned()),
        );
    }
    if !representation.is_valid() {
        return algebraic_affine_transform_report(
            AlgebraicRootAffineTransformStatus::InvalidTransformedEvidence,
            scale,
            offset,
            Some(representation),
            Some("transformed algebraic-root evidence did not validate".to_owned()),
        );
    }
    algebraic_affine_transform_report(
        AlgebraicRootAffineTransformStatus::Transformed,
        scale,
        offset,
        Some(representation),
        None,
    )
}

/// Replay the transported isolator. Only an undecided predicate permits
/// one new incidence or monotonicity proof over an outward dyadic box at
/// binary precision −64. An ordinary decline leaves the original evidence
/// and diagnostic intact. A refused row or denied refinement stops publication.
/// The grid precision does not bound total polynomial work.
pub(super) fn validate_transported_root_image(
    image: &mut AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<(), UncertaintyReason> {
    use crate::classification::Classification;
    image.validation = validate_algebraic_root_representation(image, policy);
    if image.validation.status != AlgebraicRootValidationStatus::Undecided {
        return Ok(());
    }
    crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
        .map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let Some([lower, _]) = image.interval.lower.certified_dyadic_interval(-64) else {
        return Ok(());
    };
    let Some([_, upper]) = image.interval.upper.certified_dyadic_interval(-64) else {
        return Ok(());
    };
    match crate::represented_univariate_coordinate(
        &image.polynomial_coefficients,
        &Real::new(lower),
        &Real::new(upper),
        image,
    ) {
        Classification::Decided(selected) => *image = selected,
        Classification::Uncertain(reason) if reason.is_resource_failure() => return Err(reason),
        Classification::Uncertain(_) => {}
    }
    Ok(())
}

/// Evaluate an exact [`Real`]-coefficient polynomial at a represented
/// algebraic root.
///
/// Coefficients are in ascending power order. A point witness yields an exact
/// Horner value, which remains available if its sign cannot be certified.
/// An interval-only selection yields a conservative closed Horner enclosure
/// when its intermediate bounds can be ordered. An enclosure that reaches
/// zero can leave the sign undetermined. Empty coefficient storage is invalid.
/// An unresolved strict source replay yields [`AlgebraicRootPolynomialEvaluationStatus::Undecided`]
/// with no value or sign.
pub fn evaluate_polynomial_at_algebraic_root(
    root: &AlgebraicRootRepresentation,
    polynomial_coefficients: &[Real],
    policy: PredicatePolicy,
) -> AlgebraicRootPolynomialEvaluationReport {
    if let Some(report) = polynomial_evaluation_input_failure(root) {
        return report;
    }
    evaluate_polynomial_at_admitted_algebraic_root(root, polynomial_coefficients, policy)
}

/// Diagnose a missing admission, refuted evidence or an unresolved strict
/// replay before evaluating any coefficients at the selected root.
fn polynomial_evaluation_input_failure(
    root: &AlgebraicRootRepresentation,
) -> Option<AlgebraicRootPolynomialEvaluationReport> {
    let replay = if root.is_valid() {
        strict_root_payload_validity(root)
    } else {
        Some(false)
    };
    let (status, message) = match replay {
        Some(true) => return None,
        Some(false) => (
            AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence,
            "algebraic root representation must be cached-valid and replay strictly before evaluation",
        ),
        None => (
            AlgebraicRootPolynomialEvaluationStatus::Undecided,
            "strict replay could not certify the represented root before evaluation",
        ),
    };
    Some(algebraic_polynomial_evaluation_report(
        status,
        None,
        None,
        None,
        Some(message.to_owned()),
    ))
}

/// Evaluate at an admitted point or over its isolator. Bounds, coefficient trimming and sign reports consume certified comparisons.
fn evaluate_polynomial_at_admitted_algebraic_root(
    root: &AlgebraicRootRepresentation,
    polynomial_coefficients: &[Real],
    policy: PredicatePolicy,
) -> AlgebraicRootPolynomialEvaluationReport {
    let policy = policy.certified_only();
    if polynomial_coefficients.is_empty() {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::InvalidPolynomial,
            None,
            None,
            None,
            Some("polynomial evaluation requires at least one coefficient".to_owned()),
        );
    }
    let polynomial = trim_polynomial_for_evaluation(polynomial_coefficients, policy);
    if let Some(witness) = root.exact_point_witness() {
        let value = evaluate_polynomial(polynomial, witness);
        let is_rational = value.exact_rational_ref().is_some();
        let Some(sign) = algebraic_value_sign(&value, policy) else {
            return algebraic_polynomial_evaluation_report(
                AlgebraicRootPolynomialEvaluationStatus::Undecided,
                Some(value),
                None,
                None,
                Some("could not certify exact point value sign".to_owned()),
            );
        };
        let status = if is_rational {
            AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
        } else {
            AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
        };
        return algebraic_polynomial_evaluation_report(status, Some(value), None, Some(sign), None);
    }

    let Some(interval) = evaluate_polynomial_interval(
        polynomial,
        &AlgebraicPolynomialValueInterval {
            lower: root.interval.lower.clone(),
            upper: root.interval.upper.clone(),
        },
        policy,
    ) else {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::Undecided,
            None,
            None,
            None,
            Some("could not order interval polynomial endpoints exactly".to_owned()),
        );
    };
    let Some(lower_cmp) = compare_reals(&interval.lower, &Real::zero(), policy).value() else {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::Undecided,
            None,
            Some(interval),
            None,
            Some("could not compare interval lower endpoint with zero".to_owned()),
        );
    };
    let Some(upper_cmp) = compare_reals(&interval.upper, &Real::zero(), policy).value() else {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::Undecided,
            None,
            Some(interval),
            None,
            Some("could not compare interval upper endpoint with zero".to_owned()),
        );
    };
    if lower_cmp == Ordering::Greater {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedPositive,
            None,
            Some(interval),
            Some(Ordering::Greater),
            None,
        );
    }
    if upper_cmp == Ordering::Less {
        return algebraic_polynomial_evaluation_report(
            AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedNegative,
            None,
            Some(interval),
            Some(Ordering::Less),
            None,
        );
    }
    algebraic_polynomial_evaluation_report(
        AlgebraicRootPolynomialEvaluationStatus::IntervalContainsZero,
        None,
        Some(interval),
        None,
        Some("interval polynomial enclosure contains zero".to_owned()),
    )
}

/// Evaluate an exact [`Real`]-coefficient rational expression at a represented root.
///
/// Numerator and denominator are supplied in ascending power order. The
/// denominator must be certified nonzero before division is performed. For
/// point witnesses, this is exact scalar division in [`Real`]. For
/// interval-only roots, denominator intervals that contain zero remain explicit
/// domain uncertainty; certified positive or negative denominator intervals
/// are inverted conservatively and multiplied by the numerator interval. This
/// is the rational-expression companion to [`evaluate_polynomial_at_algebraic_root`].
/// An unresolved source replay propagates to both components and the quotient.
pub fn evaluate_rational_expression_at_algebraic_root(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
) -> AlgebraicRootRationalEvaluationReport {
    if let Some(failure) = polynomial_evaluation_input_failure(root) {
        return rational_expression_evaluation_from_polynomial_reports(
            failure.clone(),
            failure,
            policy,
        );
    }
    let numerator =
        evaluate_polynomial_at_admitted_algebraic_root(root, numerator_coefficients, policy);
    let denominator =
        evaluate_polynomial_at_admitted_algebraic_root(root, denominator_coefficients, policy);
    rational_expression_evaluation_from_polynomial_reports(numerator, denominator, policy)
}

/// Reuse a denominator report made for the same immutable root, then evaluate the numerator and check division.
pub(crate) fn evaluate_rational_expression_with_denominator_evaluation(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator: AlgebraicRootPolynomialEvaluationReport,
    policy: PredicatePolicy,
) -> AlgebraicRootRationalEvaluationReport {
    let numerator = match denominator.status {
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence => denominator.clone(),
        // Uncertainty may originate in the shared source or only in the
        // denominator. Evaluate the numerator with its own admission check.
        AlgebraicRootPolynomialEvaluationStatus::Undecided => {
            evaluate_polynomial_at_algebraic_root(root, numerator_coefficients, policy)
        }
        _ => evaluate_polynomial_at_admitted_algebraic_root(root, numerator_coefficients, policy),
    };
    rational_expression_evaluation_from_polynomial_reports(numerator, denominator, policy)
}

/// Divide point values or conservative interval images only after checking denominator evidence. Retain both input reports.
fn rational_expression_evaluation_from_polynomial_reports(
    numerator: AlgebraicRootPolynomialEvaluationReport,
    denominator: AlgebraicRootPolynomialEvaluationReport,
    policy: PredicatePolicy,
) -> AlgebraicRootRationalEvaluationReport {
    let policy = policy.certified_only();
    if matches!(
        numerator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence
    ) || matches!(
        denominator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence
    ) {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::InvalidEvidence,
            numerator,
            denominator,
            None,
            None,
            None,
            Some(
                "algebraic root representation must be cached-valid and replay strictly before evaluation"
                    .to_owned(),
            ),
        );
    }
    if matches!(
        numerator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidPolynomial
    ) || matches!(
        denominator.status,
        AlgebraicRootPolynomialEvaluationStatus::InvalidPolynomial
    ) {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::InvalidPolynomial,
            numerator,
            denominator,
            None,
            None,
            None,
            Some("rational expression evaluation requires supported numerator and denominator polynomials".to_owned()),
        );
    }

    if let (Some(numerator_value), Some(denominator_value)) = (
        numerator.exact_value.as_ref(),
        denominator.exact_value.as_ref(),
    ) {
        let Some(denominator_sign) = denominator.sign else {
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::Undecided,
                numerator,
                denominator,
                None,
                None,
                None,
                Some("could not certify exact denominator sign".to_owned()),
            );
        };
        if denominator_sign == Ordering::Equal {
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator,
                numerator,
                denominator,
                None,
                None,
                None,
                Some("denominator evaluates exactly to zero".to_owned()),
            );
        }
        if numerator.sign == Some(Ordering::Equal) {
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness,
                numerator,
                denominator,
                Some(Real::zero()),
                None,
                Some(Ordering::Equal),
                None,
            );
        }
        let quotient_sign = numerator.sign.map(|numerator_sign| {
            if denominator_sign == Ordering::Less {
                numerator_sign.reverse()
            } else {
                numerator_sign
            }
        });
        if numerator_value == denominator_value {
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness,
                numerator,
                denominator,
                Some(Real::one()),
                None,
                Some(Ordering::Greater),
                None,
            );
        }
        if denominator_value
            .exact_rational_ref()
            .is_some_and(Rational::is_one)
        {
            let quotient = numerator_value.clone();
            let status = if quotient.exact_rational_ref().is_some() {
                AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
            } else {
                AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness
            };
            return algebraic_rational_evaluation_report(
                status,
                numerator,
                denominator,
                Some(quotient),
                None,
                quotient_sign,
                None,
            );
        }
        if let (Some(numerator_value), Some(denominator_value)) = (
            numerator_value.exact_rational_ref(),
            denominator_value.exact_rational_ref(),
        ) {
            let quotient = Real::from(numerator_value / denominator_value);
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness,
                numerator,
                denominator,
                Some(quotient),
                None,
                quotient_sign,
                None,
            );
        }
        let Ok(reciprocal) =
            crate::policy_division::reciprocal_after_certified_nonzero(denominator_value)
        else {
            return algebraic_rational_evaluation_report(
                AlgebraicRootRationalEvaluationStatus::Undecided,
                numerator,
                denominator,
                None,
                None,
                None,
                Some("exact point division failed".to_owned()),
            );
        };
        let quotient = numerator_value.clone() * reciprocal;
        let sign = quotient_sign.or_else(|| algebraic_value_sign(&quotient, policy));
        let status = if quotient.exact_rational_ref().is_some() {
            AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
        } else {
            AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness
        };
        return algebraic_rational_evaluation_report(
            status,
            numerator,
            denominator,
            Some(quotient),
            None,
            sign,
            None,
        );
    }

    let Some(numerator_interval) = numerator.interval_value.as_ref() else {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::Undecided,
            numerator,
            denominator,
            None,
            None,
            None,
            Some("numerator interval was not available".to_owned()),
        );
    };
    let Some(denominator_interval) = denominator.interval_value.as_ref() else {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::Undecided,
            numerator,
            denominator,
            None,
            None,
            None,
            Some("denominator interval was not available".to_owned()),
        );
    };
    let Some(denominator_sign) = denominator.sign.filter(|sign| *sign != Ordering::Equal) else {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::DenominatorMayContainZero,
            numerator,
            denominator,
            None,
            None,
            None,
            Some(
                "denominator interval contains zero or could not be separated from zero".to_owned(),
            ),
        );
    };
    let Some(denominator_reciprocal) =
        interval_reciprocal_after_certified_nonzero(denominator_interval)
    else {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::Undecided,
            numerator,
            denominator,
            None,
            None,
            None,
            Some("could not invert denominator interval exactly".to_owned()),
        );
    };
    let Some(quotient) = interval_mul(numerator_interval, &denominator_reciprocal, policy) else {
        return algebraic_rational_evaluation_report(
            AlgebraicRootRationalEvaluationStatus::Undecided,
            numerator,
            denominator,
            None,
            None,
            None,
            Some("could not multiply numerator and reciprocal intervals exactly".to_owned()),
        );
    };
    let sign = numerator
        .sign
        .map(|numerator_sign| {
            if denominator_sign == Ordering::Less {
                numerator_sign.reverse()
            } else {
                numerator_sign
            }
        })
        .or_else(|| interval_sign(&quotient, policy));
    algebraic_rational_evaluation_report(
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated,
        numerator,
        denominator,
        None,
        Some(quotient),
        sign,
        None,
    )
}

/// Substitute `-x` while preserving the selected root of a strictly replayed
/// payload. Singletons own their point. Proper intervals own only their upper
/// endpoint, so a boundary root requires a new selector before reflection.
/// A refused selector or reflected coefficient row leaves no partial image.
fn negate_algebraic_root_representation(
    root: &AlgebraicRootRepresentation,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootArithmeticStatus> {
    let policy = PredicatePolicy::STRICT;
    let refined;
    let root = if compare_algebraic_values(&root.interval.lower, &root.interval.upper, policy)
        .ok_or(AlgebraicRootArithmeticStatus::Undecided)?
        == Ordering::Less
        && algebraic_root_interval_endpoints_are_roots(root, policy)
            .ok_or(AlgebraicRootArithmeticStatus::Undecided)?
    {
        refined =
            refine_reversed_algebraic_root_ownership(root, policy).map_err(
                |status| match status {
                    IsolatedRootRefinementStatus::BudgetExhausted => {
                        AlgebraicRootArithmeticStatus::BudgetExhausted
                    }
                    IsolatedRootRefinementStatus::StorageUnavailable => {
                        AlgebraicRootArithmeticStatus::StorageUnavailable
                    }
                    IsolatedRootRefinementStatus::InvalidInterval
                    | IsolatedRootRefinementStatus::InvalidPolynomial
                    | IsolatedRootRefinementStatus::NonUnitIsolation => {
                        AlgebraicRootArithmeticStatus::InvalidEvidence
                    }
                    _ => AlgebraicRootArithmeticStatus::Undecided,
                },
            )?;
        &refined[0]
    } else {
        root
    };
    reflect_owned_root(root)
}

/// Reflect a selector whose boundaries can be exchanged safely. Reserve
/// the entire equation before negating odd powers or swapping bounds.
#[inline(never)]
fn reflect_owned_root(
    root: &AlgebraicRootRepresentation,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootArithmeticStatus> {
    let mut polynomial_coefficients = reserved_row(root.polynomial_coefficients.len())
        .map_err(|_| AlgebraicRootArithmeticStatus::StorageUnavailable)?;
    for (degree, coefficient) in root.polynomial_coefficients.iter().enumerate() {
        polynomial_coefficients.push(if degree % 2 == 0 {
            coefficient.clone()
        } else {
            -coefficient.clone()
        });
    }
    let interval = IsolatedRootInterval {
        lower: -root.interval.upper.clone(),
        upper: -root.interval.lower.clone(),
        exact_root: root
            .interval
            .exact_root
            .as_ref()
            .map(|value| -value.clone()),
        distinct_root_count: root.interval.distinct_root_count,
    };
    let representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport::valid(),
    };
    debug_assert_eq!(
        validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid,
        "negation of strictly replayed algebraic-root evidence must validate",
    );
    Ok(representation)
}

/// Bind an isolation result to a source equality. Externally retained successful reports also need a fresh census.
fn represent_one_report(
    problem: &Problem,
    report: &UnivariateRootIsolationReport,
    policy: PredicatePolicy,
    replay_census: bool,
) -> AlgebraicRootRepresentationReport {
    let locus = match report.status {
        RootIsolationStatus::NoRealRoots => Some(AlgebraicRootRepresentationStatus::NoRealRoots),
        RootIsolationStatus::IdenticallyZero => {
            Some(AlgebraicRootRepresentationStatus::IdenticallyZero)
        }
        _ => None,
    };
    let row = |status, message| {
        representation_report(
            report.constraint_index,
            report.symbol,
            status,
            Vec::new(),
            message,
        )
    };
    if report.status == RootIsolationStatus::BudgetExhausted
        || crate::work_budget::check_work().is_err()
    {
        return row(
            AlgebraicRootRepresentationStatus::BudgetExhausted,
            report.message.clone(),
        );
    }
    if report.status == RootIsolationStatus::StorageUnavailable {
        return row(AlgebraicRootRepresentationStatus::StorageUnavailable, None);
    }
    if !replay_census && let Some(status) = locus {
        return row(status, None);
    }
    if locus.is_none()
        && !matches!(
            report.status,
            RootIsolationStatus::Isolated | RootIsolationStatus::MultipleRoot
        )
    {
        return representation_report(
            report.constraint_index,
            report.symbol,
            AlgebraicRootRepresentationStatus::UnsupportedIsolationStatus,
            Vec::new(),
            report
                .message
                .clone()
                .or_else(|| Some("isolation report did not contain represented roots".to_owned())),
        );
    }
    if locus.is_none() && report.symbol.is_none() {
        return row(
            AlgebraicRootRepresentationStatus::MissingSymbol,
            Some("root selection has no matching problem variable".into()),
        );
    }
    let Some(constraint) = problem.constraints.get(report.constraint_index) else {
        return representation_report(
            report.constraint_index,
            report.symbol,
            AlgebraicRootRepresentationStatus::MissingPolynomial,
            Vec::new(),
            Some("constraint index is outside the analysis problem".to_owned()),
        );
    };
    if !constraint.active || constraint.kind != ConstraintKind::Equality {
        return representation_report(
            report.constraint_index,
            report.symbol,
            AlgebraicRootRepresentationStatus::MissingPolynomial,
            Vec::new(),
            Some("algebraic root representation requires an active equality row".to_owned()),
        );
    }
    if replay_census
        && report
            .symbol
            .is_some_and(|id| !problem.variables.iter().any(|v| v.symbol == id))
    {
        return row(
            AlgebraicRootRepresentationStatus::MissingSymbol,
            Some("isolation symbol is absent from the current problem".into()),
        );
    }
    let extracted = match collect_univariate_polynomial(&constraint.residual, policy) {
        Ok(extracted) => extracted,
        Err(ExtractionError::StorageUnavailable) => {
            return row(AlgebraicRootRepresentationStatus::StorageUnavailable, None);
        }
        Err(ExtractionError::Undecided) => {
            return row(
                AlgebraicRootRepresentationStatus::UnsupportedIsolationStatus,
                Some("could not certify a zeroth-power domain guard".to_owned()),
            );
        }
        Err(ExtractionError::Unsupported) => {
            return row(
                AlgebraicRootRepresentationStatus::MissingPolynomial,
                Some("constraint residual is not a supported univariate polynomial".to_owned()),
            );
        }
    };
    if extracted.symbol != report.symbol {
        return representation_report(
            report.constraint_index,
            report.symbol,
            AlgebraicRootRepresentationStatus::MissingPolynomial,
            Vec::new(),
            Some("isolation symbol does not match extracted polynomial symbol".to_owned()),
        );
    }
    let Some(polynomial) = trim_polynomial(extracted.coefficients, policy) else {
        return representation_report(
            report.constraint_index,
            report.symbol,
            AlgebraicRootRepresentationStatus::MissingPolynomial,
            Vec::new(),
            Some("could not trim polynomial coefficients exactly".to_owned()),
        );
    };

    if replay_census {
        let consistent = if polynomial.len() == 1 {
            algebraic_value_sign(&polynomial[0], policy)
                .map(|sign| {
                    report.intervals.is_empty()
                        && match report.status {
                            RootIsolationStatus::IdenticallyZero => sign == Ordering::Equal,
                            RootIsolationStatus::NoRealRoots => sign != Ordering::Equal,
                            _ => false,
                        }
                })
                .ok_or(SturmError::Undecided)
        } else if report.status == RootIsolationStatus::IdenticallyZero
            || (report.status == RootIsolationStatus::NoRealRoots) != report.intervals.is_empty()
        {
            Ok(false)
        } else {
            crate::UnivariateSturmSequence::from_coefficients(&polynomial, policy)
                .and_then(|chain| chain.certifies_complete_selection(&report.intervals, policy))
        };
        match consistent {
            Ok(true) => {}
            Ok(false) => {
                return row(
                    AlgebraicRootRepresentationStatus::InvalidEvidence,
                    Some("retained root census contradicts the current equality".into()),
                );
            }
            Err(SturmError::StorageUnavailable) => {
                return row(AlgebraicRootRepresentationStatus::StorageUnavailable, None);
            }
            Err(_) => {
                return row(
                    AlgebraicRootRepresentationStatus::UnsupportedIsolationStatus,
                    Some("could not certify the retained root census".into()),
                );
            }
        }
    }
    if let Some(status) = locus {
        return row(status, None);
    }
    let Some(symbol) = report.symbol else {
        return representation_report(
            report.constraint_index,
            None,
            AlgebraicRootRepresentationStatus::MissingSymbol,
            Vec::new(),
            Some("isolation report did not carry a polynomial symbol".to_owned()),
        );
    };
    let mut saw_invalid = false;
    let unavailable = || row(AlgebraicRootRepresentationStatus::StorageUnavailable, None);
    let Ok(mut roots) = crate::integer_interpolation::reserved_row(report.intervals.len()) else {
        return unavailable();
    };
    for (interval_index, interval) in report.intervals.iter().enumerate() {
        let validation = validate_root_payload(&polynomial, interval, policy);
        if validation.status != AlgebraicRootValidationStatus::Valid {
            saw_invalid = true;
        }
        let Ok(mut polynomial_coefficients) =
            crate::integer_interpolation::reserved_row(polynomial.len())
        else {
            return unavailable();
        };
        polynomial_coefficients.extend_from_slice(&polynomial);
        roots.push(AlgebraicRootRepresentation {
            constraint_index: report.constraint_index,
            symbol,
            interval_index,
            polynomial_coefficients,
            interval: interval.clone(),
            validation,
        });
    }
    representation_report(
        report.constraint_index,
        Some(symbol),
        if saw_invalid {
            AlgebraicRootRepresentationStatus::InvalidEvidence
        } else {
            AlgebraicRootRepresentationStatus::Represented
        },
        roots,
        saw_invalid.then(|| "one or more isolated roots failed validation".to_owned()),
    )
}

/// Check degree, ordered bounds, singleton count and point incidence. Strict
/// nonzero leading coefficient evidence is required under either policy.
/// A bare interval relies on upstream isolation, subject to any locally
/// provable contradiction at coincident bounds.
fn validate_root_payload(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    policy: PredicatePolicy,
) -> AlgebraicRootValidationReport {
    let policy = policy.certified_only();
    if polynomial.len() <= 1 {
        return AlgebraicRootValidationReport::invalid(
            AlgebraicRootValidationStatus::InvalidPolynomial,
            "represented algebraic roots require a nonconstant exact polynomial",
        );
    }
    match compare_reals(
        polynomial
            .last()
            .expect("a nonconstant polynomial has a leading coefficient"),
        &Real::zero(),
        PredicatePolicy::STRICT,
    )
    .value()
    {
        Some(Ordering::Less | Ordering::Greater) => {}
        Some(Ordering::Equal) => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::InvalidPolynomial,
                "represented algebraic roots require a nonzero leading coefficient",
            );
        }
        None => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::Undecided,
                "represented algebraic root leading coefficient was not certified under STRICT",
            );
        }
    }
    let bounds_order = match compare_reals(&interval.lower, &interval.upper, policy).value() {
        Some(Ordering::Greater) => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::InvalidInterval,
                "isolating interval lower endpoint is greater than upper endpoint",
            );
        }
        Some(order @ (Ordering::Less | Ordering::Equal)) => order,
        None => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::Undecided,
                "could not compare isolating interval endpoints",
            );
        }
    };
    if interval.distinct_root_count != 1 {
        return AlgebraicRootValidationReport::invalid(
            AlgebraicRootValidationStatus::NonUnitIsolation,
            "represented algebraic roots require exactly one distinct root",
        );
    }
    let Some(root) = &interval.exact_root else {
        if bounds_order == Ordering::Equal
            && matches!(
                algebraic_value_sign(
                    &evaluate_polynomial(polynomial, &interval.lower),
                    PredicatePolicy::STRICT
                ),
                Some(Ordering::Less | Ordering::Greater)
            )
        {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial,
                "collapsed isolating interval does not satisfy the represented polynomial",
            );
        }
        return AlgebraicRootValidationReport::valid();
    };
    match point_lies_in_interval(root, &interval.lower, &interval.upper, policy) {
        Some(true) => {}
        Some(false) => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::WitnessOutsideInterval,
                "exact point witness is outside its isolating interval",
            );
        }
        None => {
            return AlgebraicRootValidationReport::invalid(
                AlgebraicRootValidationStatus::Undecided,
                "could not certify witness containment in the isolating interval",
            );
        }
    }
    match compare_reals(
        &evaluate_polynomial(polynomial, root),
        &Real::zero(),
        policy,
    )
    .value()
    {
        Some(Ordering::Equal) => AlgebraicRootValidationReport::valid(),
        Some(Ordering::Less | Ordering::Greater) => AlgebraicRootValidationReport::invalid(
            AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial,
            "exact point witness does not satisfy the represented polynomial",
        ),
        None => AlgebraicRootValidationReport::invalid(
            AlgebraicRootValidationStatus::Undecided,
            "could not replay exact point witness",
        ),
    }
}

/// Check the stored point witness against its inclusive outer bounds. Compare
/// the lower bound first. An unresolved comparison cannot prove exclusion.
fn point_lies_in_interval(
    point: &Real,
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower_cmp = compare_reals(point, lower, policy).value()?;
    let upper_cmp = compare_reals(point, upper, policy).value();
    if lower_cmp == Ordering::Less {
        Some(false)
    } else {
        upper_cmp.map(|order| order != Ordering::Greater)
    }
}

/// Remove certified high zeros, retaining one scalar zero for the zero polynomial. A required but unresolved degree returns no polynomial.
pub(crate) fn trim_polynomial(
    mut polynomial: Vec<Real>,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let policy = policy.certified_only();
    while polynomial.len() > 1 {
        let trailing = polynomial.last()?;
        match compare_reals(trailing, &Real::zero(), policy).value()? {
            Ordering::Equal => {
                polynomial.pop();
            }
            Ordering::Less | Ordering::Greater => break,
        }
    }
    if polynomial.is_empty() {
        polynomial.push(Real::zero());
    }
    Some(polynomial)
}

/// Remove only proved zero high coefficients. Horner evaluation is defined for
/// any stored degree, so a coefficient with an undecided sign stays in the input.
fn trim_polynomial_for_evaluation(polynomial: &[Real], policy: PredicatePolicy) -> &[Real] {
    let mut len = polynomial.len();
    while len > 1 && algebraic_value_sign(&polynomial[len - 1], policy) == Some(Ordering::Equal) {
        len -= 1;
    }
    &polynomial[..len]
}

/// Evaluate ascending coefficients by Horner arithmetic, preserving exact reduction for symbolic constants.
fn evaluate_polynomial(polynomial: &[Real], point: &Real) -> Real {
    if let [constant] = polynomial {
        if constant.exact_rational_ref().is_some() {
            return constant.clone();
        }
        // Preserve the scalar reducer's canonicalization for symbolic
        // constants. Besides proving the `0*x + c` identity, this can expose
        // sign facts that a bare clone deliberately does not recompute.
        return Real::zero() * point.clone() + constant.clone();
    }
    Real::eval_poly(polynomial, point)
}

/// Build sⁿP((y−b)/s) by homogeneous Horner steps on a known nonzero scale s and offset b.
/// Empty input and an undecided degree give no polynomial. A refused
/// coefficient row must stop substitution before an alternative proof.
fn affine_transformed_polynomial(
    polynomial: &[Real],
    scale: &Real,
    offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    if polynomial.is_empty() {
        return Ok(None);
    }
    if polynomial
        .iter()
        .chain([scale, offset])
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        return affine_transformed_polynomial_rational_horner(polynomial, scale, offset).map(Some);
    }
    affine_transformed_polynomial_real_horner(polynomial, scale, offset, policy)
}

/// Accumulate a nonempty, verified rational row and remove high zeros.
/// Reserve both the rational work row and the final exact scalar row.
/// Each multiply by a monic linear factor grows the row by one term.
fn affine_transformed_polynomial_rational_horner(
    polynomial: &[Real],
    scale: &Real,
    offset: &Real,
) -> Result<Vec<Real>, TryReserveError> {
    let scale = scale.exact_rational_ref().expect("checked rational scale");
    let negative_offset = -offset
        .exact_rational_ref()
        .expect("checked rational offset");
    let mut transformed = reserved_row(polynomial.len())?;
    let mut coefficients = polynomial.iter().rev().map(|c| {
        c.exact_rational_ref()
            .expect("checked rational coefficient")
    });
    transformed.push(
        coefficients
            .next()
            .expect("nonempty affine polynomial")
            .clone(),
    );
    let mut scale_power = Rational::one();
    for coefficient in coefficients {
        rational_polynomial_mul_monic_linear_in_place(&mut transformed, &negative_offset);
        scale_power = &scale_power * scale;
        transformed[0] = &transformed[0] + coefficient * &scale_power;
    }
    while transformed.len() > 1 && transformed.last().is_some_and(Rational::is_zero) {
        transformed.pop();
    }
    let mut result = reserved_row(transformed.len())?;
    result.extend(transformed.into_iter().map(Real::from));
    Ok(result)
}

/// Substitute into a nonempty exact real row. Reserve its maximum length
/// before the first Horner step, then certify the resulting degree.
fn affine_transformed_polynomial_real_horner(
    polynomial: &[Real],
    scale: &Real,
    offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, TryReserveError> {
    let negative_offset = -offset.clone();
    let mut transformed = reserved_row(polynomial.len())?;
    transformed.push(
        polynomial
            .last()
            .expect("nonempty affine polynomial")
            .clone(),
    );
    let mut scale_power = Real::one();
    for coefficient in polynomial[..polynomial.len() - 1].iter().rev() {
        real_polynomial_mul_monic_linear_in_place(&mut transformed, &negative_offset);
        scale_power *= scale.clone();
        transformed[0] = transformed[0].clone() + coefficient.clone() * scale_power.clone();
    }
    Ok(trim_polynomial(transformed, policy))
}

/// Multiply ascending rational coefficients by y+c, updating high powers first.
fn rational_polynomial_mul_monic_linear_in_place(
    polynomial: &mut Vec<Rational>,
    constant: &Rational,
) {
    let old_len = polynomial.len();
    debug_assert!(old_len < polynomial.capacity());
    polynomial.push(polynomial[old_len - 1].clone());
    for index in (1..old_len).rev() {
        polynomial[index] = &polynomial[index] * constant + &polynomial[index - 1];
    }
    polynomial[0] = &polynomial[0] * constant;
}

/// Multiply ascending exact real coefficients by y+c with one additional coefficient slot.
fn real_polynomial_mul_monic_linear_in_place(polynomial: &mut Vec<Real>, constant: &Real) {
    let old_len = polynomial.len();
    debug_assert!(old_len < polynomial.capacity());
    polynomial.push(polynomial[old_len - 1].clone());
    for index in (1..old_len).rev() {
        polynomial[index] =
            polynomial[index].clone() * constant.clone() + polynomial[index - 1].clone();
    }
    polynomial[0] = polynomial[0].clone() * constant.clone();
}

#[cfg(test)]
/// Independently expand the affine substitution by the binomial theorem for the Horner regression tests.
fn affine_transformed_polynomial_power_sum(
    polynomial: &[Real],
    scale: &Real,
    offset: &Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let degree = polynomial.len().checked_sub(1)?;
    let mut transformed = vec![Real::zero(); degree + 1];
    for (power, coefficient) in polynomial.iter().enumerate() {
        let scale_factor = real_pow_nonnegative(scale, degree - power);
        let term_scale = coefficient.clone() * scale_factor;
        for binomial_power in 0..=power {
            let coefficient_index = binomial_power;
            let binomial =
                num::integer::binomial(num::BigInt::from(power), num::BigInt::from(binomial_power));
            let binomial = Real::from(Rational::from_bigint(binomial));
            let offset_power = real_pow_nonnegative(&(-offset.clone()), power - binomial_power);
            transformed[coefficient_index] = transformed[coefficient_index].clone()
                + term_scale.clone() * binomial * offset_power;
        }
    }
    trim_polynomial(transformed, policy)
}

/// Map both interval bounds and the optional witness, exchanging the bounds when the scale is negative.
fn affine_transformed_interval(
    interval: &IsolatedRootInterval,
    scale: &Real,
    offset: &Real,
    scale_sign: Ordering,
) -> Option<IsolatedRootInterval> {
    let first = eval_affine(&interval.lower, scale, offset);
    let second = eval_affine(&interval.upper, scale, offset);
    let (lower, upper) = match scale_sign {
        Ordering::Less => (second, first),
        Ordering::Greater => (first, second),
        Ordering::Equal => return None,
    };
    Some(IsolatedRootInterval {
        lower,
        upper,
        exact_root: interval
            .exact_root
            .as_ref()
            .map(|root| eval_affine(root, scale, offset)),
        distinct_root_count: interval.distinct_root_count,
    })
}

/// Evaluate scale times value plus offset without converting the scalar representation.
fn eval_affine(value: &Real, scale: &Real, offset: &Real) -> Real {
    if let (Some(value), Some(scale), Some(offset)) = (
        value.exact_rational_ref(),
        scale.exact_rational_ref(),
        offset.exact_rational_ref(),
    ) {
        return Real::from(scale * value + offset);
    }
    scale.clone() * value.clone() + offset.clone()
}

#[cfg(test)]
/// Compute a small nonnegative integer power for the independent affine expansion.
fn real_pow_nonnegative(value: &Real, exponent: usize) -> Real {
    let mut result = Real::one();
    for _ in 0..exponent {
        result *= value.clone();
    }
    result
}

/// Enclose a polynomial on a closed source interval by rational or exact-real interval Horner arithmetic.
fn evaluate_polynomial_interval(
    polynomial: &[Real],
    point: &AlgebraicPolynomialValueInterval,
    policy: PredicatePolicy,
) -> Option<AlgebraicPolynomialValueInterval> {
    if let Some(value) = evaluate_rational_polynomial_interval(polynomial, point) {
        return Some(value);
    }
    let mut coefficients = polynomial.iter().rev();
    let leading = coefficients.next()?;
    let mut value = AlgebraicPolynomialValueInterval {
        lower: leading.clone(),
        upper: leading.clone(),
    };
    for coefficient in coefficients {
        value = interval_add(
            interval_mul(&value, point, policy)?,
            &AlgebraicPolynomialValueInterval {
                lower: coefficient.clone(),
                upper: coefficient.clone(),
            },
        );
    }
    Some(value)
}

/// Use rational Horner bounds when every coefficient and both endpoints carry rational payloads.
fn evaluate_rational_polynomial_interval(
    polynomial: &[Real],
    point: &AlgebraicPolynomialValueInterval,
) -> Option<AlgebraicPolynomialValueInterval> {
    let point_lower = point.lower.exact_rational_ref()?;
    let point_upper = point.upper.exact_rational_ref()?;
    if point_lower > point_upper {
        return None;
    }
    let mut coefficients = polynomial.iter().rev();
    let leading = coefficients.next()?.exact_rational_ref()?;
    let mut lower = leading.clone();
    let mut upper = leading.clone();
    for coefficient in coefficients {
        let coefficient = coefficient.exact_rational_ref()?;
        (lower, upper) = rational_interval_product(&lower, &upper, point_lower, point_upper);
        lower = lower + coefficient;
        upper = upper + coefficient;
    }
    Some(AlgebraicPolynomialValueInterval {
        lower: Real::from(lower),
        upper: Real::from(upper),
    })
}

/// Add the two lower and the two upper bounds of closed finite intervals.
fn interval_add(
    left: AlgebraicPolynomialValueInterval,
    right: &AlgebraicPolynomialValueInterval,
) -> AlgebraicPolynomialValueInterval {
    AlgebraicPolynomialValueInterval {
        lower: left.lower + right.lower.clone(),
        upper: left.upper + right.upper.clone(),
    }
}

/// Enclose a product by ordering the four endpoint products under the supplied policy.
fn interval_mul(
    left: &AlgebraicPolynomialValueInterval,
    right: &AlgebraicPolynomialValueInterval,
    policy: PredicatePolicy,
) -> Option<AlgebraicPolynomialValueInterval> {
    if let (Some(left_lower), Some(left_upper), Some(right_lower), Some(right_upper)) = (
        left.lower.exact_rational_ref(),
        left.upper.exact_rational_ref(),
        right.lower.exact_rational_ref(),
        right.upper.exact_rational_ref(),
    ) {
        let (lower, upper) =
            rational_interval_product(left_lower, left_upper, right_lower, right_upper);
        return Some(AlgebraicPolynomialValueInterval {
            lower: Real::from(lower),
            upper: Real::from(upper),
        });
    }
    let mut products = [
        left.lower.clone() * right.lower.clone(),
        left.lower.clone() * right.upper.clone(),
        left.upper.clone() * right.lower.clone(),
        left.upper.clone() * right.upper.clone(),
    ];
    sort_reals_with_policy(&mut products, policy)?;
    Some(AlgebraicPolynomialValueInterval {
        lower: products[0].clone(),
        upper: products[3].clone(),
    })
}

/// Invert a finite interval already proved strictly on one side of zero, reversing its bounds.
fn interval_reciprocal_after_certified_nonzero(
    value: &AlgebraicPolynomialValueInterval,
) -> Option<AlgebraicPolynomialValueInterval> {
    // Reciprocal is strictly decreasing on each side of zero. The caller has
    // already certified that the whole ordered interval lies on one side, so
    // swapping the endpoint images is exact and needs no second predicate.
    let lower = crate::policy_division::reciprocal_after_certified_nonzero(&value.upper).ok()?;
    let upper = crate::policy_division::reciprocal_after_certified_nonzero(&value.lower).ok()?;
    Some(AlgebraicPolynomialValueInterval { lower, upper })
}

/// Read a strict sign or exact zero from closed bounds when their comparisons permit it.
fn interval_sign(
    value: &AlgebraicPolynomialValueInterval,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if let (Some(lower), Some(upper)) = (
        value.lower.exact_rational_ref(),
        value.upper.exact_rational_ref(),
    ) {
        return if lower.is_positive() {
            Some(Ordering::Greater)
        } else if upper.is_negative() {
            Some(Ordering::Less)
        } else if lower.is_zero() && upper.is_zero() {
            Some(Ordering::Equal)
        } else {
            None
        };
    }
    let lower = compare_reals(&value.lower, &Real::zero(), policy).value()?;
    let upper = compare_reals(&value.upper, &Real::zero(), policy).value()?;
    if lower == Ordering::Greater {
        Some(Ordering::Greater)
    } else if upper == Ordering::Less {
        Some(Ordering::Less)
    } else if lower == Ordering::Equal && upper == Ordering::Equal {
        Some(Ordering::Equal)
    } else {
        None
    }
}

/// Insertion-sort under the caller’s policy. Certified enclosure builders must supply
/// its certified stages. An undecided comparison leaves the slice partially sorted.
pub(crate) fn sort_reals_with_policy(values: &mut [Real], policy: PredicatePolicy) -> Option<()> {
    for index in 1..values.len() {
        let mut cursor = index;
        while cursor > 0 {
            let ordering = compare_reals(&values[cursor], &values[cursor - 1], policy).value()?;
            if ordering != Ordering::Less {
                break;
            }
            values.swap(cursor, cursor - 1);
            cursor -= 1;
        }
    }
    Some(())
}

/// Recognize identical source identifiers, coefficient vectors and isolation
/// payloads as one representation. Different records may still select equal roots.
fn same_represented_root(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> bool {
    left.constraint_index == right.constraint_index
        && left.symbol == right.symbol
        && left.interval_index == right.interval_index
        && left.polynomial_coefficients == right.polynomial_coefficients
        && left.interval == right.interval
}

/// Containment of admitted singleton isolators, using their effective bounds.
/// A positive-width isolator excludes its lower endpoint; a degenerate one
/// denotes an exact point. All containment predicates must be certified.
fn singleton_isolator_contains(
    outer_lower: &Real,
    outer_upper: &Real,
    inner_lower: &Real,
    inner_upper: &Real,
) -> bool {
    let strict = PredicatePolicy::STRICT;
    let lower = compare_algebraic_values(inner_lower, outer_lower, strict);
    let upper = compare_algebraic_values(inner_upper, outer_upper, strict);
    matches!(upper, Some(Ordering::Less | Ordering::Equal))
        && (lower == Some(Ordering::Greater)
            || (lower == Some(Ordering::Equal)
                && (compare_algebraic_values(inner_lower, inner_upper, strict)
                    == Some(Ordering::Less)
                    || compare_algebraic_values(outer_lower, outer_upper, strict)
                        == Some(Ordering::Equal))))
}

/// Install a successful refinement and validate its updated root payload before further comparison.
/// A refused proof or copy returns an error before changing the selection.
/// An ordinary failure to obtain valid interval evidence returns false.
fn apply_refined_interval(
    root: &mut Cow<'_, AlgebraicRootRepresentation>,
    refinement: &IsolatedRootRefinementReport,
    policy: PredicatePolicy,
) -> Result<bool, AlgebraicRootComparisonStatus> {
    if refinement.status == IsolatedRootRefinementStatus::BudgetExhausted {
        return Err(AlgebraicRootComparisonStatus::BudgetExhausted);
    }
    if refinement.status == IsolatedRootRefinementStatus::StorageUnavailable {
        return Err(AlgebraicRootComparisonStatus::StorageUnavailable);
    }
    if !matches!(
        refinement.status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ) {
        return Ok(false);
    }
    let Some(interval) = &refinement.refined_interval else {
        return Ok(false);
    };
    let root = match root {
        Cow::Owned(root) => root,
        Cow::Borrowed(original) => {
            let copy = crate::represented_root::copy_represented_root(original)
                .map_err(|_| AlgebraicRootComparisonStatus::StorageUnavailable)?;
            *root = Cow::Owned(copy);
            root.to_mut()
        }
    };
    root.interval = interval.clone();
    root.validation = validate_algebraic_root_representation(root, policy);
    Ok(root.is_valid())
}

/// Compare the selected root with zero, replaying local evidence under
/// [`PredicatePolicy::STRICT`] and using only certified sign decisions.
/// An interval-only selection requires an upstream proof of one distinct root.
///
/// A stored witness supplies its own sign. Otherwise a proper interval owns
/// `(lower, upper]`, so a zero lower bound excludes zero. When the interval
/// owns zero, the constant coefficient determines whether zero is the selected
/// root. If the interval straddles zero and that coefficient is nonzero,
/// this query leaves the sign open. It performs no isolation or bisection.
///
/// Returns `None` for invalid local evidence or an unresolved decision.
pub fn represented_root_sign(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if !root.has_valid_local_evidence() {
        return None;
    }
    represented_root_sign_admitted(root, policy)
}

/// Test zero for an admitted root. When bounds cannot determine a sign,
/// a nonzero constant coefficient still excludes zero from every root.
fn admitted_root_is_zero(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<bool> {
    if let Some(sign) = represented_root_sign_admitted(root, policy) {
        return Some(sign == Ordering::Equal);
    }
    let constant = root.polynomial_coefficients.first()?;
    let nonzero = constant.zero_status() == hyperreal::ZeroKnowledge::NonZero
        || matches!(
            algebraic_value_sign(constant, policy.certified_only()),
            Some(Ordering::Less | Ordering::Greater)
        );
    nonzero.then_some(false)
}

/// Determine the sign from an admitted point, half-open bounds or the constant term.
/// A nonpoint isolator crossing zero can leave the sign unresolved.
pub(crate) fn represented_root_sign_admitted(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    let policy = policy.certified_only();
    if let Some(value) = root.exact_point_witness() {
        return algebraic_value_sign(value, policy);
    }
    let upper = algebraic_value_sign(&root.interval.upper, policy)?;
    if upper == Ordering::Less {
        return Some(Ordering::Less);
    }
    let lower = algebraic_value_sign(&root.interval.lower, policy)?;
    if lower == Ordering::Greater {
        return Some(Ordering::Greater);
    }
    // Positive-width isolators exclude the lower endpoint. A polynomial root
    // at lower=0 therefore cannot be the selected root of (0, upper].
    if lower == Ordering::Equal && upper == Ordering::Greater {
        return Some(Ordering::Greater);
    }
    // Zero is now inside the owned interval, if present. The constant term
    // decides whether it is the unique selected root without refinement.
    let zero_is_root = algebraic_value_sign(root.polynomial_coefficients.first()?, policy)?;
    if zero_is_root == Ordering::Equal {
        return Some(Ordering::Equal);
    }
    if upper == Ordering::Equal && lower == Ordering::Less {
        return Some(Ordering::Less);
    }
    None
}

/// Publish a comparison only while its work scope is live. A denial
/// supersedes any proposed ordering or unrelated predicate diagnostic.
fn algebraic_comparison_report(
    status: AlgebraicRootComparisonStatus,
    ordering: Option<Ordering>,
    message: Option<String>,
) -> AlgebraicRootComparisonReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return AlgebraicRootComparisonReport {
            status: AlgebraicRootComparisonStatus::BudgetExhausted,
            ordering: None,
            message: Some(error.to_string()),
        };
    }
    AlgebraicRootComparisonReport {
        status,
        ordering,
        message,
    }
}

/// Retain the refinement history and optional difference construction underlying the final ordering.
fn algebraic_difference_comparison_report<'a>(
    comparison: AlgebraicRootComparisonReport,
    refinement: AlgebraicRootRefinementComparisonReport<'a>,
    difference: Option<AlgebraicRootArithmeticReport>,
) -> AlgebraicRootDifferenceComparisonReport<'a> {
    AlgebraicRootDifferenceComparisonReport {
        refinement,
        difference,
        comparison,
    }
}

/// Report both final selections, their per-operand refinement histories and the number of rounds.
fn algebraic_refinement_comparison_report<'a>(
    comparison: AlgebraicRootComparisonReport,
    refined_left: Cow<'a, AlgebraicRootRepresentation>,
    refined_right: Cow<'a, AlgebraicRootRepresentation>,
    left_refinements: Vec<IsolatedRootRefinementReport>,
    right_refinements: Vec<IsolatedRootRefinementReport>,
    refinement_rounds: usize,
) -> AlgebraicRootRefinementComparisonReport<'a> {
    AlgebraicRootRefinementComparisonReport {
        comparison,
        refined_left,
        refined_right,
        left_refinements,
        right_refinements,
        refinement_rounds,
    }
}

/// Assemble an arithmetic outcome, dropping unpublished results if the enclosing work scope exhausted.
fn algebraic_arithmetic_report(
    operation: AlgebraicRootArithmeticOp,
    mut status: AlgebraicRootArithmeticStatus,
    mut exact_result: Option<Real>,
    mut result_representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootArithmeticReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootArithmeticStatus::BudgetExhausted;
        exact_result = None;
        result_representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootArithmeticReport {
        operation,
        status,
        exact_result,
        result_representation,
        message,
    }
}

/// Record the supplied map and its optional image. A stopped work scope
/// takes precedence over both successful geometry and diagnostic payloads.
fn algebraic_affine_transform_report(
    mut status: AlgebraicRootAffineTransformStatus,
    scale: Real,
    offset: Real,
    mut representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootAffineTransformReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootAffineTransformStatus::BudgetExhausted;
        representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootAffineTransformReport {
        status,
        scale,
        offset,
        representation,
        message,
    }
}

/// Keep the scalar or interval image and its separately established sign.
fn algebraic_polynomial_evaluation_report(
    status: AlgebraicRootPolynomialEvaluationStatus,
    exact_value: Option<Real>,
    interval_value: Option<AlgebraicPolynomialValueInterval>,
    sign: Option<Ordering>,
    message: Option<String>,
) -> AlgebraicRootPolynomialEvaluationReport {
    AlgebraicRootPolynomialEvaluationReport {
        status,
        exact_value,
        interval_value,
        sign,
        message,
    }
}

/// Retain numerator and denominator evidence alongside the optional quotient, sign and domain diagnostic.
fn algebraic_rational_evaluation_report(
    status: AlgebraicRootRationalEvaluationStatus,
    numerator: AlgebraicRootPolynomialEvaluationReport,
    denominator: AlgebraicRootPolynomialEvaluationReport,
    exact_value: Option<Real>,
    interval_value: Option<AlgebraicPolynomialValueInterval>,
    sign: Option<Ordering>,
    message: Option<String>,
) -> AlgebraicRootRationalEvaluationReport {
    AlgebraicRootRationalEvaluationReport {
        status,
        numerator,
        denominator,
        exact_value,
        interval_value,
        sign,
        message,
    }
}

/// Associate represented roots or the construction failure with the original row and symbol.
fn representation_report(
    constraint_index: usize,
    symbol: Option<SymbolId>,
    status: AlgebraicRootRepresentationStatus,
    roots: Vec<AlgebraicRootRepresentation>,
    message: Option<String>,
) -> AlgebraicRootRepresentationReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return AlgebraicRootRepresentationReport {
            constraint_index,
            symbol,
            status: AlgebraicRootRepresentationStatus::BudgetExhausted,
            roots: Vec::new(),
            message: Some(error.to_string()),
        };
    }
    AlgebraicRootRepresentationReport {
        constraint_index,
        symbol,
        status,
        roots,
        message,
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
#[path = "interval_migration/algebraic.rs"]
mod interval_migration;
