//! Exact univariate algebraic root isolation.
//!
//! Whole-line isolation extracts a univariate equation with rational
//! coefficients, removes repeated factors and partitions its distinct real
//! roots by Sturm variations. A [Sturm chain](UnivariateSturmSequence) can
//! also count roots of polynomials with exact real coefficients when the
//! required comparisons and divisions can be certified.
//!
//! Descartes and Bernstein variation bounds concern roots counted with
//! multiplicity. The Bernstein interval bound excludes its endpoints. A
//! selected Sturm interval instead counts distinct roots and normally owns
//! its upper endpoint. See [interval refinement](refine_isolated_univariate_polynomial_interval)
//! for the convention when an explicit witness is present.
//!
//! Root and degree decisions use the certified stages of the requested
//! predicate policy. Candidate replay has its own precision limit and report.

use std::cmp::Ordering;
use std::collections::{HashMap, TryReserveError};

use hyperlimit::{PredicatePolicy, compare_reals, reciprocal_real};
use hyperreal::{Rational as HyperRational, Real};
use num::bigint::Sign;
use num::{BigInt, One, Zero};

use crate::algebraic::trim_polynomial;
use crate::analysis::ProblemAnalysis;
use crate::certification::{
    CandidateCertificationConfig, CandidateCertificationReport, certify_candidate_with_config,
};
use crate::classification::UncertaintyReason;
use crate::eval::EvaluationContext;
use crate::integer_interpolation::{
    primitive_gcd_rows, primitive_integer_sturm_sequence, rational_integer_row,
    rational_polynomial_exact_quotient, reserved_row, sturm_primitive_row,
};
use crate::interval::rational_interval_product;
use crate::model::{ConstraintKind, Problem};
use crate::symbolic::{Expr, SymbolId};

/// Maximum number of additional source contractions attempted while separating an image root.
pub(crate) const ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS: usize = 8;
/// Bisection allowance for each contraction of an algebraic image source.
pub(crate) const ALGEBRAIC_IMAGE_REFINEMENT_STEPS: usize = 8;

/// Multiplicity evidence found before Sturm isolation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RootMultiplicityStatus {
    /// The input polynomial is square-free.
    SquareFree,
    /// A nonconstant gcd with the derivative was found exactly.
    RepeatedRootsDetected {
        /// Degree of `gcd(p, p')`.
        gcd_degree: usize,
    },
}

/// Status for one univariate root-isolation row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RootIsolationStatus {
    /// Every coefficient vanishes. Every real argument is a root and no finite count exists.
    IdenticallyZero,
    /// Every distinct real root was isolated.
    Isolated,
    /// Real roots were isolated after removing repeated factors.
    /// The repeated factors themselves need not have real roots.
    MultipleRoot,
    /// The nonzero polynomial has no real roots.
    NoRealRoots,
    /// The row is outside the exact-rational univariate package.
    UnsupportedCoefficient,
    /// A coefficient row, chain, pending cell or output reservation failed.
    /// The affected equation publishes no intervals.
    StorageUnavailable,
    /// A work denial or cancellation stopped this row. No intervals are available.
    BudgetExhausted,
    /// Exact comparisons or polynomial division did not decide.
    Undecided,
}

/// Exact bounds and optional point evidence for a distinct real root.
/// When constructing this record directly, pass it with the defining polynomial
/// to [interval refinement](refine_isolated_univariate_polynomial_interval) to validate the claim.
#[derive(Clone, Debug, PartialEq)]
pub struct IsolatedRootInterval {
    /// Lower endpoint. Unwitnessed partition intervals exclude it. Explicit
    /// witness validation includes it when checking containment and uniqueness.
    pub lower: Real,
    /// Upper exact endpoint, included by positive-width partitioned proofs.
    pub upper: Real,
    /// Exact selected value, which may be nonrational even for a point interval.
    pub exact_root: Option<Real>,
    /// Number of distinct roots certified in the interval.
    pub distinct_root_count: usize,
}

/// One exact, sign-preserving Sturm chain for a univariate polynomial.
///
/// Rational inputs use the shared fraction-free primitive-integer kernel;
/// exact nonrational coefficients retain exact field division. The internal
/// polynomials stay opaque so callers share root-count evidence instead of
/// rebuilding or interpreting remainder infrastructure. At a common root of
/// the chain, right-hand Taylor signs preserve `(lower, upper]` ownership even
/// when the source polynomial has repeated factors.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateSturmSequence {
    /// Ascending coefficients of the source and successive signed remainders, in evaluation order.
    polynomials: Vec<Vec<Real>>,
}

/// Exact evidence at one point of a univariate Sturm chain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnivariateSturmPoint {
    /// The source polynomial vanishes at the point.
    Root,
    /// The source polynomial is nonzero and the chain has this many sign
    /// variations after zero-valued remainder members are omitted.
    NonRoot(
        /// Sign changes after omitting zero chain members at this nonroot.
        usize,
    ),
}

/// Why a certified univariate sign or root-count proof could not be completed.
/// Only explicit table reservations are fallible here. Scalar expressions,
/// arbitrary-precision arithmetic and caches have separate storage costs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SturmError {
    /// Supply at least one ascending coefficient, including for zero.
    EmptyPolynomial,
    /// The identically zero polynomial has no finite distinct-root count.
    ZeroPolynomial,
    /// The supplied lower bound exceeds the upper bound.
    ReversedInterval,
    /// A required sign, division or variation difference could not be certified.
    Undecided,
    /// A coefficient row, chain table or subdivision stack could not be reserved.
    StorageUnavailable,
}

impl std::fmt::Display for SturmError {
    /// Report the failed proof obligation without inventing a numerical result.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::EmptyPolynomial => "no polynomial coefficients supplied",
            Self::ZeroPolynomial => "the zero polynomial has no finite root count",
            Self::ReversedInterval => "the lower endpoint exceeds the upper endpoint",
            Self::Undecided => "could not certify the polynomial proof",
            Self::StorageUnavailable => "could not reserve storage for the polynomial proof",
        })
    }
}

impl std::error::Error for SturmError {}

impl From<TryReserveError> for SturmError {
    /// Decline the proof without changing arithmetic domains or publishing partial rows.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Decides whether a polynomial is nonnegative throughout a closed interval.
///
/// A shared exact Sturm chain separates intervals with at most one distinct
/// root. Inward Taylor signs at their endpoints then decide every open cell,
/// including repeated roots and stationary endpoints. Zero polynomials are
/// nonnegative. A singleton interval needs only the value at that point.
/// `Ok(false)` certifies a negative value somewhere in the interval. Empty
/// input, reversed bounds, unresolved predicates and failed row or stack
/// reservations return distinct [`SturmError`]s. Only certified policy stages
/// may establish a sign law. Bisection has no configured total-work bound.
/// Its cost depends on degree, coefficients and root separation.
pub fn prove_univariate_nonnegativity(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Result<bool, SturmError> {
    let policy = policy.certified_only();
    if polynomial.is_empty() {
        return Err(SturmError::EmptyPolynomial);
    }
    match compare_reals(lower, upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
    {
        Ordering::Greater => return Err(SturmError::ReversedInterval),
        Ordering::Equal => {
            return Ok(
                sign_at(polynomial, lower, policy).ok_or(SturmError::Undecided)? != Ordering::Less,
            );
        }
        Ordering::Less => {}
    }
    let polynomial = trim_polynomial(copy_row(polynomial)?, policy).ok_or(SturmError::Undecided)?;
    if polynomial.len() == 1 {
        return Ok(
            sign_at(&polynomial, lower, policy).ok_or(SturmError::Undecided)? != Ordering::Less,
        );
    }
    if polynomial_inward_sign(&polynomial, lower, false, policy)? == Ordering::Less
        || polynomial_inward_sign(&polynomial, upper, true, policy)? == Ordering::Less
    {
        return Ok(false);
    }
    let sturm = UnivariateSturmSequence::from_coefficients(&polynomial, policy)?;
    let mut intervals = Vec::new();
    let roots = sturm.root_count(lower, upper, policy)?;
    if roots > 1 {
        intervals.try_reserve(1)?;
        intervals.push((lower.clone(), upper.clone(), roots));
    }
    while let Some((lower, upper, roots)) = intervals.pop() {
        let midpoint = ((&lower + &upper) / Real::from(2)).map_err(|_| SturmError::Undecided)?;
        if polynomial_inward_sign(&polynomial, &midpoint, false, policy)? == Ordering::Less
            || polynomial_inward_sign(&polynomial, &midpoint, true, policy)? == Ordering::Less
        {
            return Ok(false);
        }
        let left_roots = sturm.root_count(&lower, &midpoint, policy)?;
        let right_roots = roots.checked_sub(left_roots).ok_or(SturmError::Undecided)?;
        // Inherit the already proved inward signs on both child endpoints.
        // Root-free and singleton cells are complete, so do not accumulate
        // empty siblings while separating an arbitrarily narrow root cluster.
        // Popping the parent freed the first slot. Only a second child can grow the stack.
        if right_roots > 1 {
            intervals.push((midpoint.clone(), upper, right_roots));
        }
        if left_roots > 1 {
            intervals.try_reserve(1)?;
            intervals.push((lower, midpoint, left_roots));
        }
    }
    Ok(true)
}

/// Sign immediately inside an endpoint. The first nonvanishing Taylor derivative fixes the sign,
/// with odd derivatives reversed on approach from the left.
fn polynomial_inward_sign(
    polynomial: &[Real],
    point: &Real,
    from_left: bool,
    policy: PredicatePolicy,
) -> Result<Ordering, SturmError> {
    let sign = sign_at(polynomial, point, policy).ok_or(SturmError::Undecided)?;
    if sign != Ordering::Equal {
        return Ok(sign);
    }
    taylor_sign(polynomial, point, from_left, policy)
}

/// At a proved zero, differentiate until the first nonzero term. Reuse
/// the first derivative row as the degree decreases. Even multiplicity
/// preserves the sign on both sides of the point.
fn taylor_sign(
    polynomial: &[Real],
    point: &Real,
    from_left: bool,
    policy: PredicatePolicy,
) -> Result<Ordering, SturmError> {
    let mut jet = derivative_row(polynomial)?;
    let mut odd = true;
    loop {
        let sign = sign_at(&jet, point, policy).ok_or(SturmError::Undecided)?;
        if sign != Ordering::Equal {
            return Ok(if from_left && odd {
                sign.reverse()
            } else {
                sign
            });
        }
        if jet.len() <= 1 {
            return Err(SturmError::Undecided);
        }
        for degree in 1..jet.len() {
            jet[degree - 1] = jet[degree].clone() * Real::from(degree as i64);
        }
        jet.pop();
        odd = !odd;
    }
}

impl UnivariateSturmSequence {
    /// Build a chain for a nonzero polynomial in ascending powers, using
    /// only certified policy stages. A nonrational coefficient selects field
    /// arithmetic. Failure to reserve integer rows ends the attempt immediately.
    /// Empty input and a polynomial whose coefficients all vanish have separate
    /// errors. A nonzero constant supplies a one-member chain with no roots.
    pub fn from_coefficients(
        polynomial: &[Real],
        policy: PredicatePolicy,
    ) -> Result<Self, SturmError> {
        let policy = policy.certified_only();
        if polynomial.is_empty() {
            return Err(SturmError::EmptyPolynomial);
        }
        let polynomials = match primitive_integer_sturm_sequence(polynomial)? {
            Some(rows) => rows,
            None => field_sturm_sequence(polynomial, policy)?,
        };
        if polynomials[0].len() == 1
            && compare_reals(&polynomials[0][0], &Real::zero(), policy)
                .value()
                .ok_or(SturmError::Undecided)?
                == Ordering::Equal
        {
            return Err(SturmError::ZeroPolynomial);
        }
        Ok(Self { polynomials })
    }

    /// Returns the terminal nonzero remainder. For a chain of `p` and `p'`,
    /// this is their GCD up to a nonzero constant scale.
    pub fn terminal_polynomial(&self) -> &[Real] {
        self.polynomials
            .last()
            .expect("a Sturm chain retains its source polynomial")
    }

    /// Certify root membership and, at a nonroot, the number of variations.
    /// Only certified signs count. A common zero may require derivative rows
    /// for right-hand signs even when the source already vanishes. Refusing
    /// those rows returns [`SturmError::StorageUnavailable`].
    pub fn evaluate_at(
        &self,
        point: &Real,
        policy: PredicatePolicy,
    ) -> Result<UnivariateSturmPoint, SturmError> {
        let evaluation = evaluate_sturm_at(self, point, policy.certified_only())?;
        Ok(if evaluation.polynomial_sign == Ordering::Equal {
            UnivariateSturmPoint::Root
        } else {
            UnivariateSturmPoint::NonRoot(evaluation.variations)
        })
    }

    /// Count distinct roots in `(lower, upper]` from right-hand variations.
    /// The caller must supply ordered endpoints. The count does not separately
    /// compare them. Equal bounds own no roots. A repeated root counts once
    /// at the upper bound and never at the lower bound. Both evaluations
    /// use certified signs and propagate Taylor storage failures. A negative
    /// variation difference returns [`SturmError::Undecided`].
    pub fn root_count(
        &self,
        lower: &Real,
        upper: &Real,
        policy: PredicatePolicy,
    ) -> Result<usize, SturmError> {
        let policy = policy.certified_only();
        let lower = evaluate_sturm_at(self, lower, policy)?;
        let upper = evaluate_sturm_at(self, upper, policy)?;
        lower
            .variations
            .checked_sub(upper.variations)
            .ok_or(SturmError::Undecided)
    }

    /// Recount retained isolators using closed bounds for explicit point witnesses
    /// and half-open ownership for positive-width unwitnessed intervals.
    /// The signs of the leading terms at both infinities give its total real
    /// root count. Right-hand variations at a selected root's upper bound
    /// identify its position in that count, even for repeated roots.
    pub(super) fn certifies_complete_selection(
        &self,
        intervals: &[IsolatedRootInterval],
        policy: PredicatePolicy,
    ) -> Result<bool, SturmError> {
        let policy = policy.certified_only();
        let mut negative = 0_usize;
        let mut positive = 0_usize;
        let mut previous = None;
        for member in &self.polynomials {
            let leading = compare_reals(
                member.last().ok_or(SturmError::Undecided)?,
                &Real::zero(),
                policy,
            )
            .value()
            .ok_or(SturmError::Undecided)?;
            if leading == Ordering::Equal {
                return Err(SturmError::Undecided);
            }
            let at_negative = if member.len() % 2 == 0 {
                leading.reverse()
            } else {
                leading
            };
            if let Some((left, right)) = previous {
                negative += usize::from(left != at_negative);
                positive += usize::from(right != leading);
            }
            previous = Some((at_negative, leading));
        }
        let total = negative
            .checked_sub(positive)
            .ok_or(SturmError::Undecided)?;
        if total != intervals.len() {
            return Ok(false);
        }
        // At the upper bound, V(upper) − V(+∞) counts roots still to the
        // right. It is a dense rank even when the terminal GCD is nonconstant.
        let mut positions = reserved_row(total)?;
        positions.resize(total, false);
        for interval in intervals {
            let upper = evaluate_sturm_at(self, &interval.upper, policy)?;
            let owns_one = match compare_reals(&interval.lower, &interval.upper, policy)
                .value()
                .ok_or(SturmError::Undecided)?
            {
                Ordering::Greater => false,
                Ordering::Equal => upper.polynomial_sign == Ordering::Equal,
                Ordering::Less => {
                    let lower = evaluate_sturm_at(self, &interval.lower, policy)?;
                    // Explicit point witnesses use closed bounds, just as in refinement.
                    // V(lower) - V(upper) counts only (lower, upper].
                    let lower_root_is_owned =
                        interval.exact_root.is_some() && lower.polynomial_sign == Ordering::Equal;
                    lower.variations.checked_sub(upper.variations)
                        == Some(usize::from(!lower_root_is_owned))
                }
            };
            if interval.distinct_root_count != 1 || !owns_one {
                return Ok(false);
            }
            let rank = upper
                .variations
                .checked_sub(positive)
                .ok_or(SturmError::Undecided)?;
            let seen = positions.get_mut(rank).ok_or(SturmError::Undecided)?;
            if std::mem::replace(seen, true) {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// Report for isolating roots of one active univariate equality residual.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateRootIsolationReport {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol used by the univariate polynomial, if extraction reached
    /// symbol discovery.
    pub symbol: Option<SymbolId>,
    /// Degree of the extracted polynomial after trimming structural zeros.
    pub degree: Option<usize>,
    /// Final isolation status.
    pub status: RootIsolationStatus,
    /// Multiplicity evidence for supported nonconstant rows.
    pub multiplicity: Option<RootMultiplicityStatus>,
    /// Exact isolating intervals for distinct real roots.
    pub intervals: Vec<IsolatedRootInterval>,
    /// Compact unsupported/undecided reason for diagnostics.
    pub message: Option<String>,
}

/// Controls for optional bisection after a univariate interval owns one distinct root.
///
/// Root separation, verification of the polynomial and admission of the interval
/// can require work before optional bisection begins. A successful bracket can
/// still exceed the requested width when the step allowance runs out.
#[derive(Clone, Debug, PartialEq)]
pub struct RootIsolationConfig {
    /// Exact comparison/refinement policy used by `hyperlimit`.
    pub policy: PredicatePolicy,
    /// Stop optional bisection once the width is at most this value. With
    /// `None`, initial isolation skips optional splits, while explicit
    /// [interval refinement](refine_isolated_univariate_polynomial_interval)
    /// uses its step allowance. A negative target is unreachable.
    pub max_interval_width: Option<Real>,
    /// Maximum optional bisections per one-root interval. Initial isolation
    /// may still need to separate clustered roots or clear a root at a boundary.
    pub max_refinement_steps: usize,
}

impl Default for RootIsolationConfig {
    /// Use APPROXIMATE_512 with no width target and no optional singleton bisections.
    fn default() -> Self {
        Self {
            policy: PredicatePolicy::APPROXIMATE_512,
            max_interval_width: None,
            max_refinement_steps: 0,
        }
    }
}

/// Status for refining one already-isolated algebraic root interval.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum IsolatedRootRefinementStatus {
    /// The interval was validated and optionally refined while preserving one root.
    Refined,
    /// The result is a witnessed singleton. Its value may come from a supplied
    /// witness, direct linear solution, an owned endpoint or a bisection midpoint.
    ExactRoot,
    /// The coefficient vector is empty or constant.
    InvalidPolynomial,
    /// The endpoints are reversed, a collapsed interval lacks a witness, or
    /// the supplied witness lies outside the closed bounds.
    InvalidInterval,
    /// The supplied interval did not certify exactly one distinct root.
    NonUnitIsolation,
    /// A Sturm chain, one-sided endpoint calculation or square-free quotient
    /// could not reserve its row. No bisections or partial bracket are published.
    StorageUnavailable,
    /// Work was denied or cancellation observed. The original interval and
    /// accepted step count remain available, without a replacement interval.
    BudgetExhausted,
    /// Required arithmetic or a predicate did not decide.
    Undecided,
}

/// Refinement report for one isolated algebraic root interval.
///
/// Both successful statuses retain the input interval and a validated replacement.
/// A bracket owns one distinct root of the source polynomial, including a root
/// of higher multiplicity. A point also carries its exact value. On failure
/// the report keeps the original interval and the number of accepted steps.
#[derive(Clone, Debug, PartialEq)]
pub struct IsolatedRootRefinementReport {
    /// Final refinement status.
    pub status: IsolatedRootRefinementStatus,
    /// Original interval supplied by the caller.
    pub original_interval: IsolatedRootInterval,
    /// Refined interval when refinement or exact-root replay succeeded.
    pub refined_interval: Option<IsolatedRootInterval>,
    /// Number of bisection steps accepted.
    pub refinement_steps: usize,
    /// Compact diagnostic reason for invalid or undecided reports.
    pub message: Option<String>,
}

/// Outcome of testing one isolated point against the current problem.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootCandidateStatus {
    /// The interval supplied no point. A bracket can still contain a rational root.
    NoPointWitness,
    /// A point was supplied but its symbol is absent from the report or problem.
    MissingSymbol,
    /// At least one active residual was checked and every active row was proved satisfied.
    ReplayCertified,
    /// At least one active residual was proved violated. Other rows may be unresolved.
    ReplayRejected,
    /// Evaluation failed for a row and no violation was proved. Inspect the row diagnostic.
    ReplayDomainFailure,
    /// No violation or evaluation failure was found, but a sign remains
    /// unresolved at the precision limit or there are no active rows.
    ReplayUndecided,
}

/// Candidate replay for one reported interval. The indices identify the
/// proposed witness. Certification concerns only the current active rows
/// under the candidate bindings.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootCandidateReport {
    /// Source constraint index copied from the isolation report.
    pub constraint_index: usize,
    /// Proposed binding key. A missing or unknown key prevents replay.
    pub symbol: Option<SymbolId>,
    /// Root interval ordinal within the isolation report.
    pub interval_index: usize,
    /// Supplied point, including when the binding key is missing.
    pub exact_root: Option<Real>,
    /// Full active-row evidence whenever the point could be bound.
    pub certification: Option<CandidateCertificationReport>,
    /// Summary of the replay or the reason it could not start.
    pub status: AlgebraicRootCandidateStatus,
}

/// Status for Descartes-sign root-count bounds.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DescartesRootCountStatus {
    /// Every coefficient vanishes. Every real argument is a root and no finite count exists.
    IdenticallyZero,
    /// Descartes variation bounds were computed exactly.
    Counted,
    /// The expression is outside the exact-rational univariate package.
    UnsupportedCoefficient,
    /// Exact coefficient signs or degree trimming did not decide.
    Undecided,
    /// An expression coefficient row could not be reserved before counting.
    StorageUnavailable,
}

/// Descartes sign-variation bounds for one univariate polynomial row.
///
/// Descartes' rule of signs gives an exact upper bound on positive real roots
/// and the parity of the gap to the true count. Applying the same rule to
/// `p(-x)` gives the negative-root bound. This is not full isolation, but it
/// is a cheap proof-producing algebraic filter that can reject impossible
/// root topologies before Sturm subdivision, using Descartes' rule of signs and
/// the standard real-root isolation model.
#[derive(Clone, Debug, PartialEq)]
pub struct DescartesRootCountReport {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol used by the univariate polynomial, when supported.
    pub symbol: Option<SymbolId>,
    /// Degree after exact trimming.
    pub degree: Option<usize>,
    /// Count status.
    pub status: DescartesRootCountStatus,
    /// Multiplicity of the root at zero, detected from leading zero
    /// coefficients. This is exact for supported rows.
    pub zero_root_multiplicity: Option<usize>,
    /// Descartes upper bound for positive roots.
    pub positive_variations: Option<usize>,
    /// Descartes upper bound for negative roots, computed from `p(-x)`.
    pub negative_variations: Option<usize>,
    /// Parity of the positive root count including multiplicities.
    pub positive_root_count_parity: Option<usize>,
    /// Parity of the negative root count including multiplicities.
    pub negative_root_count_parity: Option<usize>,
    /// Compact unsupported/undecided reason.
    pub message: Option<String>,
}

/// Status for Bernstein interval root-count bounds.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BernsteinRootCountStatus {
    /// Every coefficient vanishes. Every real argument is a root and no finite count exists.
    IdenticallyZero,
    /// Bernstein variation bounds were computed exactly.
    Counted,
    /// The interval is invalid, usually because `lower >= upper`.
    InvalidInterval,
    /// The expression is outside the exact-rational univariate package.
    UnsupportedCoefficient,
    /// Exact signs, endpoint comparisons, or coefficient conversion did not decide.
    Undecided,
    /// Expression extraction, affine composition or the initial Bernstein
    /// control row needed storage that could not be reserved.
    StorageUnavailable,
}

/// Bernstein sign-variation bounds over one exact interval.
///
/// The polynomial is transformed from the power basis on `[lower, upper]` into
/// Bernstein form and Descartes sign variation is applied to the Bernstein
/// control coefficients. This gives a proof-producing bound for roots inside a
/// finite interval and is the standard subdivision-facing sibling of the
/// global Descartes count, using Bernstein-form root counting and the standard
/// real-root isolation model.
#[derive(Clone, Debug, PartialEq)]
pub struct BernsteinRootCountReport {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol used by the univariate polynomial, when supported.
    pub symbol: Option<SymbolId>,
    /// Degree after exact trimming.
    pub degree: Option<usize>,
    /// Interval lower endpoint.
    pub lower: Real,
    /// Interval upper endpoint.
    pub upper: Real,
    /// Count status.
    pub status: BernsteinRootCountStatus,
    /// Exact Bernstein coefficients over `[lower, upper]`, when supported.
    pub bernstein_coefficients: Vec<Real>,
    /// Upper bound on open-interval roots counted with multiplicity.
    pub variation_bound: Option<usize>,
    /// Parity of that count, excluding both endpoints.
    pub root_count_parity: Option<usize>,
    /// Whether `p(lower) == 0` was certified.
    pub root_at_lower: Option<bool>,
    /// Whether `p(upper) == 0` was certified.
    pub root_at_upper: Option<bool>,
    /// Compact unsupported/undecided reason.
    pub message: Option<String>,
}

/// Terminal status for one interval in recursive Bernstein subdivision.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BernsteinSubdivisionIntervalStatus {
    /// No roots lie strictly inside. Either endpoint can still have a
    /// separate point witness.
    Empty,
    /// A root was certified exactly at an interval endpoint.
    EndpointRoot,
    /// Exactly one simple interior root. Variation one bounds the count
    /// with multiplicity and forces odd parity. Neither endpoint is a root.
    Isolating,
    /// The interval still has multiple-root variation, or an interior root has
    /// not yet been separated from an endpoint root, at the configured depth.
    DepthLimit,
}

/// One terminal interval from recursive Bernstein subdivision.
#[derive(Clone, Debug, PartialEq)]
pub struct BernsteinSubdivisionInterval {
    /// Lower endpoint.
    pub lower: Real,
    /// Upper endpoint.
    pub upper: Real,
    /// Exact root witness for endpoint roots.
    pub exact_root: Option<Real>,
    /// Bernstein variation bound for this terminal interval.
    pub variation_bound: Option<usize>,
    /// Terminal interval status.
    pub status: BernsteinSubdivisionIntervalStatus,
}

/// Status for recursive Bernstein subdivision of one row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BernsteinSubdivisionStatus {
    /// Every coefficient vanishes. Every real argument is a root and no finite count exists.
    IdenticallyZero,
    /// Subdivision completed within the configured depth.
    Completed,
    /// At least one interval still had multiple possible roots, or had not yet
    /// separated interior root evidence from an endpoint root, at the depth
    /// limit.
    DepthLimit,
    /// The input interval was invalid.
    InvalidInterval,
    /// The expression is outside the exact-rational univariate package.
    UnsupportedCoefficient,
    /// Exact signs, endpoint comparisons, or coefficient conversion did not decide.
    Undecided,
    /// A coefficient, pending node or output reservation failed.
    /// No endpoint or terminal interval is retained for this row.
    StorageUnavailable,
    /// A work refusal or observed cancellation stopped the row. Retry
    /// from the original interval. No partial partition is published.
    BudgetExhausted,
}

/// Configuration for recursive Bernstein subdivision.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BernsteinSubdivisionConfig {
    /// Exact comparison policy used by `hyperlimit`.
    pub policy: PredicatePolicy,
    /// Maximum splits along any one branch. The shared work budget
    /// separately counts attempted splits across the entire tree.
    pub max_depth: usize,
}

impl Default for BernsteinSubdivisionConfig {
    /// Use APPROXIMATE_512 and permit up to 32 subdivision levels.
    fn default() -> Self {
        Self {
            policy: PredicatePolicy::APPROXIMATE_512,
            max_depth: 32,
        }
    }
}

/// Recursive Bernstein subdivision report for one univariate row.
///
/// Endpoint witnesses are emitted once per point. Open cells with
/// variation zero are empty. A variation-one cell isolates a simple
/// root once both endpoints are clear. Other cells require subdivision.
/// A depth-limited partition retains unresolved leaves. An undecided
/// sign can leave a diagnostic prefix. Only
/// [`BernsteinSubdivisionStatus::Completed`] certifies a complete
/// partition without unresolved leaves.
#[derive(Clone, Debug, PartialEq)]
pub struct BernsteinSubdivisionReport {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Solver symbol used by the univariate polynomial, when supported.
    pub symbol: Option<SymbolId>,
    /// Degree after exact trimming.
    pub degree: Option<usize>,
    /// Initial lower endpoint.
    pub lower: Real,
    /// Initial upper endpoint.
    pub upper: Real,
    /// Final subdivision status.
    pub status: BernsteinSubdivisionStatus,
    /// Terminal intervals and exact endpoint roots.
    pub intervals: Vec<BernsteinSubdivisionInterval>,
    /// Compact unsupported/undecided reason.
    pub message: Option<String>,
}

/// Isolate distinct real roots for active univariate equality residuals.
///
/// Returns one report per active equality in source order. Other rows are skipped.
/// Whole-line isolation of a nonconstant polynomial requires exact-rational
/// coefficients. Unsupported expressions and coefficient domains receive a
/// status in their row's report. To refine a known interval for an exact-real
/// coefficient polynomial, use [interval refinement](refine_isolated_univariate_polynomial_interval).
/// A refused checked polynomial, Sturm or interval row returns
/// [`RootIsolationStatus::StorageUnavailable`] without partial intervals for
/// that equality. Constant evaluation, scalar arithmetic and the outer
/// report list can still allocate outside these checks.
/// A denied split or observed cancellation leaves earlier completed rows
/// intact. The interrupted and subsequent rows report
/// [`RootIsolationStatus::BudgetExhausted`] without intervals.
pub fn isolate_univariate_polynomial_roots(
    analysis: &ProblemAnalysis<'_>,
    policy: PredicatePolicy,
) -> Vec<UnivariateRootIsolationReport> {
    isolate_univariate_polynomial_roots_with_config(
        analysis,
        RootIsolationConfig {
            policy,
            ..RootIsolationConfig::default()
        },
    )
}

/// Apply [the same per-equality isolation rules](isolate_univariate_polynomial_roots)
/// with explicit refinement limits. A storage refusal is independent of those limits.
pub fn isolate_univariate_polynomial_roots_with_config(
    analysis: &ProblemAnalysis<'_>,
    config: RootIsolationConfig,
) -> Vec<UnivariateRootIsolationReport> {
    let mut reports = Vec::new();
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        if constraint.kind != ConstraintKind::Equality {
            continue;
        }
        reports.push(isolate_univariate_polynomial_expr_with_config(
            constraint_index,
            &constraint.residual,
            analysis.problem(),
            config.clone(),
        ));
    }
    reports
}

/// Isolate distinct real roots for one univariate polynomial expression.
/// Uses [the configured isolator](isolate_univariate_polynomial_expr_with_config)
/// without optional bisections. Separating multiple roots can still cost work.
///
/// This lower-level entry point is useful for tests and domain builders that
/// want the exact algebraic package without constructing a full solver pass.
pub fn isolate_univariate_polynomial_expr(
    constraint_index: usize,
    expression: &Expr,
    problem: &Problem,
    policy: PredicatePolicy,
) -> UnivariateRootIsolationReport {
    isolate_univariate_polynomial_expr_with_config(
        constraint_index,
        expression,
        problem,
        RootIsolationConfig {
            policy,
            ..RootIsolationConfig::default()
        },
    )
}

/// Isolate distinct real roots for one expression with refinement controls.
///
/// Return distinct roots in increasing order. The initial symmetric
/// power-of-two bounds exclude all roots at and beyond their endpoints.
/// A root found at a midpoint is emitted once as a singleton after
/// its left subtree. A bracket without a witness has two nonroot ends.
///
/// Each split consumes one root-refinement unit, including mandatory
/// separation and clearing a root on an open boundary. A zero allowance
/// permits a split-free result. A recorded refusal or cancellation instead
/// stops even a constant row. Retry the original expression in a fresh scope.
///
/// Subdivision uses constant call depth. It keeps the nearest deferred
/// right cell inline and reserves space for older cells as needed. Each
/// deferred cell accounts for at least one distinct root, so separation
/// depth alone cannot grow this stack. A refused reservation withholds
/// all intervals for this row. These limits do not cover recursive source
/// extraction, coefficient growth or scalar arithmetic.
pub fn isolate_univariate_polynomial_expr_with_config(
    constraint_index: usize,
    expression: &Expr,
    problem: &Problem,
    mut config: RootIsolationConfig,
) -> UnivariateRootIsolationReport {
    config.policy = config.policy.certified_only();
    let policy = config.policy;
    if crate::work_budget::check_work().is_err() {
        return root_isolation_report(
            constraint_index,
            None,
            None,
            RootIsolationStatus::BudgetExhausted,
            None,
            Vec::new(),
            None,
        );
    }
    let extracted = match collect_univariate_polynomial(expression) {
        Ok(extracted) => extracted,
        Err(error) => {
            let storage = matches!(error, ExtractionError::StorageUnavailable);
            return root_isolation_report(
                constraint_index,
                None,
                None,
                if storage {
                    RootIsolationStatus::StorageUnavailable
                } else {
                    RootIsolationStatus::UnsupportedCoefficient
                },
                None,
                Vec::new(),
                (!storage)
                    .then(|| "expression is not a supported univariate polynomial".to_owned()),
            );
        }
    };
    let symbol = extracted.symbol;
    if let Some(id) = symbol
        && !problem
            .variables
            .iter()
            .any(|variable| variable.symbol == id)
    {
        return root_isolation_report(
            constraint_index,
            symbol,
            None,
            RootIsolationStatus::UnsupportedCoefficient,
            None,
            Vec::new(),
            Some("polynomial symbol is not present in the problem".to_owned()),
        );
    }
    let Some(poly) = trim_polynomial(extracted.coefficients, policy) else {
        return root_isolation_report(
            constraint_index,
            symbol,
            None,
            RootIsolationStatus::Undecided,
            None,
            Vec::new(),
            Some("could not decide polynomial degree".to_owned()),
        );
    };
    let degree = poly.len().saturating_sub(1);
    if degree == 0 {
        let status = match trimmed_polynomial_is_zero(&poly, policy) {
            Some(true) => RootIsolationStatus::IdenticallyZero,
            Some(false) => RootIsolationStatus::NoRealRoots,
            None => RootIsolationStatus::Undecided,
        };
        let nonzero = status == RootIsolationStatus::NoRealRoots;
        return root_isolation_report(
            constraint_index,
            symbol,
            nonzero.then_some(0),
            status,
            nonzero.then_some(RootMultiplicityStatus::SquareFree),
            Vec::new(),
            None,
        );
    }
    if poly
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return root_isolation_report(
            constraint_index,
            symbol,
            Some(degree),
            RootIsolationStatus::UnsupportedCoefficient,
            None,
            Vec::new(),
            Some("all root-isolation coefficients must be exact rationals".to_owned()),
        );
    }

    let failed = |status, multiplicity, message: &str| {
        let diagnostic = (status == RootIsolationStatus::Undecided).then(|| message.to_owned());
        root_isolation_report(
            constraint_index,
            symbol,
            Some(degree),
            status,
            multiplicity,
            Vec::new(),
            diagnostic,
        )
    };
    let gcd = match derivative_row(&poly)
        .map_err(SturmError::from)
        .and_then(|derivative| gcd_for_proof(copy_row(&poly)?, derivative, policy))
    {
        Ok(gcd) => gcd,
        Err(error) => {
            return failed(
                isolation_failure(error),
                None,
                "polynomial gcd was undecided",
            );
        }
    };
    let gcd_degree = gcd.len().saturating_sub(1);
    let multiplicity = if gcd_degree > 0 {
        RootMultiplicityStatus::RepeatedRootsDetected { gcd_degree }
    } else {
        RootMultiplicityStatus::SquareFree
    };
    let square_free = if gcd_degree > 0 {
        match exact_quotient_for_proof(poly, &gcd, policy) {
            Ok(square_free) => square_free,
            Err(error) => {
                return failed(
                    isolation_failure(error),
                    Some(multiplicity),
                    "square-free quotient was undecided",
                );
            }
        }
    } else {
        // The original polynomial is already square-free.
        trim_polynomial(
            match collect_univariate_polynomial(expression) {
                Ok(extracted) => extracted.coefficients,
                Err(ExtractionError::StorageUnavailable) => {
                    return failed(
                        RootIsolationStatus::StorageUnavailable,
                        Some(multiplicity),
                        "",
                    );
                }
                Err(ExtractionError::Unsupported) => {
                    return failed(
                        RootIsolationStatus::Undecided,
                        Some(multiplicity),
                        "could not extract the polynomial again",
                    );
                }
            },
            policy,
        )
        .expect("already trimmed")
    };

    let intervals = match isolate_square_free_roots(&square_free, &config) {
        Ok(intervals) => intervals,
        Err(error) => return failed(error, Some(multiplicity), "Sturm isolation did not decide"),
    };
    let status = if intervals.is_empty() {
        RootIsolationStatus::NoRealRoots
    } else if matches!(
        multiplicity,
        RootMultiplicityStatus::RepeatedRootsDetected { .. }
    ) {
        RootIsolationStatus::MultipleRoot
    } else {
        RootIsolationStatus::Isolated
    };
    root_isolation_report(
        constraint_index,
        symbol,
        Some(degree),
        status,
        Some(multiplicity),
        intervals,
        None,
    )
}

/// Refine one exact isolating interval for a univariate polynomial.
///
/// Supply ascending coefficients of a nonconstant polynomial and an interval
/// claiming one distinct root. An unwitnessed interval owns `(lower, upper]`.
/// With an explicit witness, both ends are included when checking containment
/// and uniqueness. A collapsed interval requires a witness.
///
/// Decisions use the certified-only form of the requested policy. A linear
/// solve can return an exact point immediately, including a nonrational one.
/// Opposite nonzero endpoint signs suffice to prove uniqueness for a quadratic.
/// Otherwise a Sturm count verifies ownership, and its terminal GCD supplies
/// the square-free quotient when repeated factors would obscure a sign change.
/// Bisection keeps the child containing the root and stops at an exact midpoint,
/// the width target or the step cap. Check the returned status and endpoints
/// before relying on a point value or a particular width.
///
/// [`IsolatedRootRefinementStatus::StorageUnavailable`] identifies a refused
/// proof row before bisection. A work denial or cancellation gives
/// [`IsolatedRootRefinementStatus::BudgetExhausted`] even for a zero-step
/// replay. Keep the original interval for retry in a fresh scope. Reaching
/// the configured step cap alone still permits a validated bracket.
/// Scalar arithmetic and diagnostic strings can still allocate independently.
pub fn refine_isolated_univariate_polynomial_interval(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    config: RootIsolationConfig,
) -> IsolatedRootRefinementReport {
    refine_interval_with_ownership(polynomial, interval, config, IntervalOwnership::Partitioned)
}

/// Ownership of an unwitnessed lower endpoint during root counting.
/// Both conventions include the upper endpoint and validate explicit witnesses.
#[derive(Clone, Copy, Eq, PartialEq)]
pub(crate) enum IntervalOwnership {
    /// Positive-width intervals from a root partition own (lower, upper].
    Partitioned,
    /// Interval evaluation bounds the image on `[lower, upper]`.
    Closed,
}

/// Count with the input's endpoint convention before returning a partitioned
/// isolator. A uniquely owned lower root becomes a point witness.
pub(crate) fn refine_interval_with_ownership(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    config: RootIsolationConfig,
    ownership: IntervalOwnership,
) -> IsolatedRootRefinementReport {
    refine_interval_with_selection(polynomial, interval, config, ownership, None)
}

/// Refine using the declared endpoint convention. A closed image can
/// additionally supply a proof that selects or excludes a lower root
/// when other roots compete with it. Ask only on that ambiguity, after
/// proving incidence. A unique root needs no additional selection proof.
///
/// The callback must decide whether the selected source maps exactly
/// to the lower bound. An inconclusive answer blocks publication.
pub(crate) fn refine_interval_with_selection(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    mut config: RootIsolationConfig,
    ownership: IntervalOwnership,
    select_lower: Option<&dyn Fn() -> Option<bool>>,
) -> IsolatedRootRefinementReport {
    config.policy = config.policy.certified_only();
    if crate::work_budget::check_work().is_err() {
        return root_refinement_report(
            IsolatedRootRefinementStatus::BudgetExhausted,
            interval.clone(),
            None,
            0,
            None,
        );
    }
    let policy = config.policy;
    if interval.distinct_root_count != 1 {
        return root_refinement_report(
            IsolatedRootRefinementStatus::NonUnitIsolation,
            interval.clone(),
            None,
            0,
            Some("refinement requires an interval with exactly one distinct root".to_owned()),
        );
    }
    let endpoint_ordering = match compare_reals(&interval.lower, &interval.upper, policy).value() {
        Some(ordering @ (Ordering::Less | Ordering::Equal)) => ordering,
        Some(Ordering::Greater) => {
            return root_refinement_report(
                IsolatedRootRefinementStatus::InvalidInterval,
                interval.clone(),
                None,
                0,
                Some("refinement interval endpoints are reversed".to_owned()),
            );
        }
        None => {
            return root_refinement_report(
                IsolatedRootRefinementStatus::Undecided,
                interval.clone(),
                None,
                0,
                Some("could not compare refinement interval endpoints".to_owned()),
            );
        }
    };
    if endpoint_ordering == Ordering::Equal && interval.exact_root.is_none() {
        return root_refinement_report(
            IsolatedRootRefinementStatus::InvalidInterval,
            interval.clone(),
            None,
            0,
            Some("a collapsed refinement interval requires an exact witness".to_owned()),
        );
    }
    let Some(trimmed) = trim_polynomial_slice(polynomial, policy) else {
        return root_refinement_report(
            IsolatedRootRefinementStatus::Undecided,
            interval.clone(),
            None,
            0,
            Some("could not decide polynomial degree".to_owned()),
        );
    };
    if trimmed.len() <= 1 {
        return root_refinement_report(
            IsolatedRootRefinementStatus::InvalidPolynomial,
            interval.clone(),
            None,
            0,
            Some("refinement requires a nonconstant exact polynomial".to_owned()),
        );
    }
    if let Some(root) = &interval.exact_root {
        let lower_ordering = compare_reals(root, &interval.lower, policy).value();
        let upper_ordering = compare_reals(root, &interval.upper, policy).value();
        match (lower_ordering, upper_ordering) {
            (Some(Ordering::Less), _) | (_, Some(Ordering::Greater)) => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::InvalidInterval,
                    interval.clone(),
                    None,
                    0,
                    Some("exact root witness lies outside the refinement interval".to_owned()),
                );
            }
            (Some(Ordering::Equal | Ordering::Greater), Some(Ordering::Less | Ordering::Equal)) => {
            }
            _ => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::Undecided,
                    interval.clone(),
                    None,
                    0,
                    Some("could not prove exact root witness containment".to_owned()),
                );
            }
        }
        match sign_at(trimmed, root, policy) {
            Some(Ordering::Equal) => {}
            Some(Ordering::Less | Ordering::Greater) => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::NonUnitIsolation,
                    interval.clone(),
                    None,
                    0,
                    Some("exact root witness does not satisfy the polynomial".to_owned()),
                );
            }
            None => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::Undecided,
                    interval.clone(),
                    None,
                    0,
                    Some("could not replay the exact root witness".to_owned()),
                );
            }
        }
        // A vanishing singleton contains exactly one distinct root. A valid
        // linear polynomial has exactly one root globally, so containment is
        // already a complete uniqueness proof in that case.
        if endpoint_ordering == Ordering::Equal || trimmed.len() == 2 {
            return exact_root_refinement_report(interval, root.clone(), 0);
        }
    }
    if trimmed.len() == 2
        && let Ok(inverse) = crate::policy_division::reciprocal_after_certified_nonzero(&trimmed[1])
    {
        let root = -(&trimmed[0] * inverse);
        let lower_ordering = compare_reals(&root, &interval.lower, policy).value();
        let upper_ordering = compare_reals(&root, &interval.upper, policy).value();
        match (lower_ordering, upper_ordering) {
            (Some(Ordering::Equal), _) if ownership == IntervalOwnership::Closed => {
                // The bounds were already proved ordered before solving the linear equation.
                return exact_root_refinement_report(interval, root, 0);
            }
            (Some(Ordering::Less | Ordering::Equal), _) | (_, Some(Ordering::Greater)) => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::NonUnitIsolation,
                    interval.clone(),
                    None,
                    0,
                    Some("linear polynomial root lies outside the owned interval".to_owned()),
                );
            }
            (Some(Ordering::Greater), Some(Ordering::Less | Ordering::Equal)) => {
                return exact_root_refinement_report(interval, root, 0);
            }
            _ => {}
        }
    }
    if trimmed.len() <= 3 {
        let endpoint_signs = sign_at(trimmed, &interval.lower, policy).zip(sign_at(
            trimmed,
            &interval.upper,
            policy,
        ));
        if let Some((lower_sign, upper_sign)) = endpoint_signs {
            if lower_sign != Ordering::Equal
                && upper_sign != Ordering::Equal
                && lower_sign != upper_sign
            {
                // A sign-changing nonconstant polynomial of degree at most two
                // has exactly one root in the open interval. It cannot also
                // contain a double root or a second simple root within its
                // degree budget.
                if let Some(root) = &interval.exact_root {
                    return exact_root_refinement_report(interval, root.clone(), 0);
                }
                return refine_owned_one_root_interval(trimmed, interval, config, upper_sign);
            }
            if trimmed.len() == 2 {
                return match (lower_sign, upper_sign) {
                    (Ordering::Equal, _) if ownership == IntervalOwnership::Closed => {
                        exact_root_refinement_report(interval, interval.lower.clone(), 0)
                    }
                    (Ordering::Less | Ordering::Greater, Ordering::Equal) => {
                        exact_root_refinement_report(interval, interval.upper.clone(), 0)
                    }
                    _ => root_refinement_report(
                        IsolatedRootRefinementStatus::NonUnitIsolation,
                        interval.clone(),
                        None,
                        0,
                        Some("linear polynomial has no unique root in the interval".to_owned()),
                    ),
                };
            }
        }
    }
    // One chain supplies both the distinct-root count and its terminal GCD.
    // Do not build a separate GCD chain before preparing the counting chain.
    let failed = |error, message: &str| {
        let storage = error == SturmError::StorageUnavailable;
        root_refinement_report(
            if storage {
                IsolatedRootRefinementStatus::StorageUnavailable
            } else {
                IsolatedRootRefinementStatus::Undecided
            },
            interval.clone(),
            None,
            0,
            (!storage).then(|| message.to_owned()),
        )
    };
    let sturm = match UnivariateSturmSequence::from_coefficients(trimmed, policy) {
        Ok(chain) => chain,
        Err(error) => return failed(error, "could not build Sturm sequence for refinement"),
    };
    let lower_evaluation = match evaluate_sturm_at(&sturm, &interval.lower, policy) {
        Ok(evaluation) => evaluation,
        Err(error) => {
            return failed(
                error,
                "could not evaluate the refinement interval's lower endpoint",
            );
        }
    };
    let upper_evaluation = match evaluate_sturm_at(&sturm, &interval.upper, policy) {
        Ok(evaluation) => evaluation,
        Err(error) => {
            return failed(
                error,
                "could not evaluate the refinement interval's upper endpoint",
            );
        }
    };
    let Some(mut root_count) = lower_evaluation
        .variations
        .checked_sub(upper_evaluation.variations)
    else {
        return root_refinement_report(
            IsolatedRootRefinementStatus::Undecided,
            interval.clone(),
            None,
            0,
            Some("could not count roots in the half-open refinement interval".to_owned()),
        );
    };
    let mut owns_lower_root = (ownership == IntervalOwnership::Closed
        || interval.exact_root.is_some())
        && lower_evaluation.polynomial_sign == Ordering::Equal;
    if owns_lower_root
        && root_count != 0
        && interval.exact_root.is_none()
        && let Some(select) = select_lower
    {
        match select() {
            Some(true) => return exact_root_refinement_report(interval, interval.lower.clone(), 0),
            Some(false) => owns_lower_root = false,
            None => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::Undecided,
                    interval.clone(),
                    None,
                    0,
                    Some("could not decide whether the image selects the lower root".to_owned()),
                );
            }
        }
    }
    if owns_lower_root {
        let Some(closed_root_count) = root_count.checked_add(1) else {
            return root_refinement_report(
                IsolatedRootRefinementStatus::Undecided,
                interval.clone(),
                None,
                0,
                Some("could not include the owned lower endpoint in the root count".to_owned()),
            );
        };
        root_count = closed_root_count;
    }
    if root_count != 1 {
        return root_refinement_report(
            IsolatedRootRefinementStatus::NonUnitIsolation,
            interval.clone(),
            None,
            0,
            Some("Sturm count did not confirm exactly one owned root in interval".to_owned()),
        );
    }
    if let Some(root) = &interval.exact_root {
        return exact_root_refinement_report(interval, root.clone(), 0);
    }
    if owns_lower_root {
        return exact_root_refinement_report(interval, interval.lower.clone(), 0);
    }
    if upper_evaluation.polynomial_sign == Ordering::Equal {
        return exact_root_refinement_report(interval, interval.upper.clone(), 0);
    }
    // Only the source and terminal GCD are still needed. Reuse the source
    // row as the remainder and release intermediate rows before division.
    let mut rows = sturm.polynomials.into_iter();
    let source = rows
        .next()
        .expect("a Sturm chain retains its source polynomial");
    let gcd = rows.next_back().filter(|gcd| gcd.len() > 1);
    drop(rows);
    let (square_free, endpoint_signs) = if let Some(gcd) = gcd {
        let quotient = match exact_quotient_for_proof(source, &gcd, policy) {
            Ok(quotient) => quotient,
            Err(error) => {
                return failed(error, "could not divide the retained Sturm GCD exactly");
            }
        };
        let signs = sign_at(&quotient, &interval.lower, policy).zip(sign_at(
            &quotient,
            &interval.upper,
            policy,
        ));
        (quotient, signs)
    } else {
        (
            source,
            Some((
                lower_evaluation.polynomial_sign,
                upper_evaluation.polynomial_sign,
            )),
        )
    };
    let Some((lower_sign, upper_sign)) = endpoint_signs else {
        return root_refinement_report(
            IsolatedRootRefinementStatus::Undecided,
            interval.clone(),
            None,
            0,
            Some("could not evaluate square-free refinement endpoint signs".to_owned()),
        );
    };
    if upper_sign == Ordering::Equal || (lower_sign != Ordering::Equal && lower_sign == upper_sign)
    {
        return root_refinement_report(
            IsolatedRootRefinementStatus::Undecided,
            interval.clone(),
            None,
            0,
            Some("square-free endpoint signs did not bracket the unique root".to_owned()),
        );
    }

    refine_owned_one_root_interval(&square_free, interval, config, upper_sign)
}

// A square-free polynomial with exactly one root in `(lower, upper]` changes
// sign exactly once before its non-root upper endpoint. Comparing each
// midpoint only with that stable upper sign therefore selects the owned child
// even when the excluded lower endpoint is itself another root.
/// Refines an interval whose single distinct root is already owned by an
/// admitted representation. Opposite nonzero endpoint signs make bisection by
/// sign exact, so the Sturm chain that re-proves uniqueness is not rebuilt
/// for each refinement; other intervals take the complete refinement.
pub(crate) fn refine_owned_isolated_univariate_polynomial_interval(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    mut config: RootIsolationConfig,
) -> IsolatedRootRefinementReport {
    config.policy = config.policy.certified_only();
    if crate::work_budget::check_work().is_err() {
        return root_refinement_report(
            IsolatedRootRefinementStatus::BudgetExhausted,
            interval.clone(),
            None,
            0,
            None,
        );
    }
    if interval.distinct_root_count == 1
        && interval.exact_root.is_none()
        && let Some(trimmed) = trim_polynomial_slice(polynomial, config.policy)
        && trimmed.len() > 1
        && let Some(lower_sign) = sign_at(trimmed, &interval.lower, config.policy)
        && let Some(upper_sign) = sign_at(trimmed, &interval.upper, config.policy)
        && lower_sign != Ordering::Equal
        && upper_sign != Ordering::Equal
        && lower_sign != upper_sign
    {
        return refine_owned_one_root_interval(trimmed, interval, config, upper_sign);
    }
    refine_isolated_univariate_polynomial_interval(polynomial, interval, config)
}

/// Bisect an admitted singleton bracket with opposite endpoint signs. Compare each midpoint
/// to the known upper sign and retain an exact midpoint root immediately.
fn refine_owned_one_root_interval(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
    config: RootIsolationConfig,
    upper_sign: Ordering,
) -> IsolatedRootRefinementReport {
    let policy = config.policy;
    let mut lower = interval.lower.clone();
    let mut upper = interval.upper.clone();
    let mut steps = 0;
    for _ in 0..config.max_refinement_steps {
        if let Some(max_width) = &config.max_interval_width {
            let width = &upper - &lower;
            match compare_reals(&width, max_width, policy).value() {
                Some(Ordering::Less | Ordering::Equal) => break,
                Some(Ordering::Greater) => {}
                None => {
                    return root_refinement_report(
                        IsolatedRootRefinementStatus::Undecided,
                        interval.clone(),
                        None,
                        steps,
                        Some("could not compare refined interval width".to_owned()),
                    );
                }
            }
        }
        if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1).is_err() {
            return root_refinement_report(
                IsolatedRootRefinementStatus::BudgetExhausted,
                interval.clone(),
                None,
                steps,
                None,
            );
        }
        let midpoint = Real::average_pair(&lower, &upper);
        match sign_at(polynomial, &midpoint, policy) {
            Some(Ordering::Equal) => {
                return exact_root_refinement_report(interval, midpoint, steps + 1);
            }
            Some(sign) if sign == upper_sign => upper = midpoint,
            Some(Ordering::Less | Ordering::Greater) => lower = midpoint,
            None => {
                return root_refinement_report(
                    IsolatedRootRefinementStatus::Undecided,
                    interval.clone(),
                    None,
                    steps,
                    Some("could not evaluate polynomial at refinement midpoint".to_owned()),
                );
            }
        }
        steps += 1;
    }

    root_refinement_report(
        IsolatedRootRefinementStatus::Refined,
        interval.clone(),
        Some(IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        }),
        steps,
        None,
    )
}

/// Replay supplied root witnesses as candidates for all active constraints.
///
/// Return one result per interval in report order. Rows with no intervals
/// produce no candidates. A bracket without a witness is never sampled.
/// Bind each supplied `Real` point, including a nonrational one, in a fresh
/// clone of `base_context`. All other bindings retain their original values.
///
/// The source indices are provenance. Replay checks the current problem
/// at the proposed point without authenticating the interval or census.
/// Use [`crate::represent_univariate_algebraic_roots_from_reports`] to check
/// retained isolation evidence. A certified violation takes precedence over
/// evaluation failures and unresolved signs. The nested report keeps every
/// row. The precision floor limits sign refinement, leaving total evaluation
/// work, context copies and report storage unbounded.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{AlgebraicRootCandidateStatus, CandidateCertificationConfig, Constraint,
///     Expr, PredicatePolicy, Problem, RootIsolationConfig, certify_isolated_root_witnesses,
///     context_from_problem, isolate_univariate_polynomial_roots_with_config};
///
/// let mut problem = Problem::default();
/// let x = Expr::anonymous_symbol(problem.add_variable("x", Real::one()).into());
/// problem.add_constraint(Constraint::equality("origin", x));
/// let analysis = problem.analyze();
/// let roots = isolate_univariate_polynomial_roots_with_config(&analysis, RootIsolationConfig {
///     policy: PredicatePolicy::STRICT,
///     max_interval_width: Some(Real::one()),
///     max_refinement_steps: 1,
/// });
/// let candidates = certify_isolated_root_witnesses(
///     &analysis, &context_from_problem(&problem), &roots, CandidateCertificationConfig::default(),
/// );
/// assert_eq!(candidates[0].status, AlgebraicRootCandidateStatus::ReplayCertified);
/// assert_eq!(candidates[0].exact_root, Some(Real::zero()));
/// ```
pub fn certify_isolated_root_witnesses(
    analysis: &ProblemAnalysis<'_>,
    base_context: &EvaluationContext,
    reports: &[UnivariateRootIsolationReport],
    certification_config: CandidateCertificationConfig,
) -> Vec<AlgebraicRootCandidateReport> {
    use AlgebraicRootCandidateStatus::*;
    let mut candidates = Vec::new();
    for report in reports {
        let symbol = report
            .symbol
            .filter(|id| analysis.problem().variables.iter().any(|v| v.symbol == *id));
        for (interval_index, interval) in report.intervals.iter().enumerate() {
            let (status, certification) = match (&interval.exact_root, symbol) {
                (None, _) => (NoPointWitness, None),
                (Some(_), None) => (MissingSymbol, None),
                (Some(root), Some(symbol)) => {
                    let mut candidate = base_context.clone();
                    candidate.bind(symbol, root.clone());
                    let replay =
                        certify_candidate_with_config(analysis, &candidate, certification_config);
                    let status = if replay.all_satisfied() {
                        ReplayCertified
                    } else if replay.has_certified_violation() {
                        ReplayRejected
                    } else if replay.domain_failure_rows != 0 {
                        ReplayDomainFailure
                    } else {
                        ReplayUndecided
                    };
                    (status, Some(replay))
                }
            };
            candidates.push(AlgebraicRootCandidateReport {
                constraint_index: report.constraint_index,
                symbol: report.symbol,
                interval_index,
                exact_root: interval.exact_root.clone(),
                certification,
                status,
            });
        }
    }
    candidates
}

/// Compute Descartes sign-variation root-count bounds for active equality rows.
///
/// This is a bounded algebraic prefilter. It reports exact upper bounds and
/// parity constraints for positive and negative real roots of supported
/// exact-rational univariate polynomials. It deliberately does not estimate
/// roots numerically or certify a candidate solution.
pub fn count_descartes_univariate_polynomial_roots(
    analysis: &ProblemAnalysis<'_>,
    policy: PredicatePolicy,
) -> Vec<DescartesRootCountReport> {
    let mut reports = Vec::new();
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        reports.push(count_descartes_univariate_polynomial_expr(
            constraint_index,
            &constraint.residual,
            analysis.problem(),
            policy,
        ));
    }
    reports
}

/// Count coefficient variations of `p(x)` and `p(-x)` in that order.
/// Each bounds the corresponding positive or negative real roots with
/// multiplicity. Powers of x at zero are counted separately. For a
/// nonconstant row the coefficients must have stored rational values.
/// Reuse the extracted row for reflection after the positive count.
pub fn count_descartes_univariate_polynomial_expr(
    constraint_index: usize,
    expression: &Expr,
    problem: &Problem,
    policy: PredicatePolicy,
) -> DescartesRootCountReport {
    let policy = policy.certified_only();
    let extracted = match collect_univariate_polynomial(expression) {
        Ok(extracted) => extracted,
        Err(error) => {
            let storage = matches!(error, ExtractionError::StorageUnavailable);
            return descartes_report(
                constraint_index,
                None,
                None,
                if storage {
                    DescartesRootCountStatus::StorageUnavailable
                } else {
                    DescartesRootCountStatus::UnsupportedCoefficient
                },
                None,
                None,
                None,
                (!storage)
                    .then(|| "expression is not a supported univariate polynomial".to_owned()),
            );
        }
    };
    let symbol = extracted.symbol;
    if let Some(id) = symbol
        && !problem
            .variables
            .iter()
            .any(|variable| variable.symbol == id)
    {
        return descartes_report(
            constraint_index,
            symbol,
            None,
            DescartesRootCountStatus::UnsupportedCoefficient,
            None,
            None,
            None,
            Some("polynomial symbol is not present in the problem".to_owned()),
        );
    }

    let zero_root_multiplicity = match leading_zero_multiplicity(&extracted.coefficients, policy) {
        Some(multiplicity) => multiplicity,
        None => {
            return descartes_report(
                constraint_index,
                symbol,
                None,
                DescartesRootCountStatus::Undecided,
                None,
                None,
                None,
                Some("could not decide zero-root multiplicity".to_owned()),
            );
        }
    };
    if zero_root_multiplicity == extracted.coefficients.len() {
        return descartes_report(
            constraint_index,
            symbol,
            None,
            DescartesRootCountStatus::IdenticallyZero,
            None,
            None,
            None,
            None,
        );
    }
    let Some(poly) = trim_polynomial(extracted.coefficients, policy) else {
        return descartes_report(
            constraint_index,
            symbol,
            None,
            DescartesRootCountStatus::Undecided,
            Some(zero_root_multiplicity),
            None,
            None,
            Some("could not decide polynomial degree".to_owned()),
        );
    };
    if poly.len() == 1 {
        return descartes_report(
            constraint_index,
            symbol,
            Some(0),
            DescartesRootCountStatus::Counted,
            Some(0),
            Some(0),
            Some(0),
            None,
        );
    }
    if poly
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return descartes_report(
            constraint_index,
            symbol,
            Some(poly.len().saturating_sub(1)),
            DescartesRootCountStatus::UnsupportedCoefficient,
            Some(zero_root_multiplicity),
            None,
            None,
            Some("all Descartes coefficients must be exact rationals".to_owned()),
        );
    }
    let positive = match sign_variations_for_coefficients(&poly, policy) {
        Some(variations) => variations,
        None => {
            return descartes_report(
                constraint_index,
                symbol,
                Some(poly.len().saturating_sub(1)),
                DescartesRootCountStatus::Undecided,
                Some(zero_root_multiplicity),
                None,
                None,
                Some("could not decide positive coefficient signs".to_owned()),
            );
        }
    };
    let mut reflected = poly;
    for (degree, coefficient) in reflected.iter_mut().enumerate() {
        if degree % 2 == 1 {
            *coefficient = -coefficient.clone();
        }
    }
    let negative = match sign_variations_for_coefficients(&reflected, policy) {
        Some(variations) => variations,
        None => {
            return descartes_report(
                constraint_index,
                symbol,
                Some(reflected.len().saturating_sub(1)),
                DescartesRootCountStatus::Undecided,
                Some(zero_root_multiplicity),
                Some(positive),
                None,
                Some("could not decide negative coefficient signs".to_owned()),
            );
        }
    };
    descartes_report(
        constraint_index,
        symbol,
        Some(reflected.len().saturating_sub(1)),
        DescartesRootCountStatus::Counted,
        Some(zero_root_multiplicity),
        Some(positive),
        Some(negative),
        None,
    )
}

/// Compute Bernstein interval root-count bounds for active equality rows.
///
/// Each supported row is converted exactly to Bernstein form over the supplied
/// interval. The sign variation of the Bernstein coefficients is an exact upper
/// bound on the number of interior roots counted with multiplicity,
/// with the same parity as that count. Endpoint roots are separate.
/// A refused power or control row reports `StorageUnavailable` without
/// a variation bound. The outer report list and scalar arithmetic have
/// separate allocation costs.
pub fn count_bernstein_univariate_polynomial_interval_roots(
    analysis: &ProblemAnalysis<'_>,
    lower: Real,
    upper: Real,
    policy: PredicatePolicy,
) -> Vec<BernsteinRootCountReport> {
    let mut reports = Vec::new();
    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        reports.push(count_bernstein_univariate_polynomial_interval_expr(
            constraint_index,
            &constraint.residual,
            analysis.problem(),
            lower.clone(),
            upper.clone(),
            policy,
        ));
    }
    reports
}

/// Bound the interior roots of one supported univariate expression
/// on increasing finite bounds. Count multiplicity and report endpoint
/// zeros separately. A refused conversion row preserves the known
/// endpoint flags and publishes neither controls nor a variation bound.
pub fn count_bernstein_univariate_polynomial_interval_expr(
    constraint_index: usize,
    expression: &Expr,
    problem: &Problem,
    lower: Real,
    upper: Real,
    policy: PredicatePolicy,
) -> BernsteinRootCountReport {
    let policy = policy.certified_only();
    match compare_reals(&lower, &upper, policy).value() {
        Some(Ordering::Less) => {}
        Some(Ordering::Equal | Ordering::Greater) => {
            return bernstein_report(
                constraint_index,
                None,
                None,
                lower,
                upper,
                BernsteinRootCountStatus::InvalidInterval,
                Vec::new(),
                None,
                None,
                None,
                Some("Bernstein interval requires lower < upper".to_owned()),
            );
        }
        None => {
            return bernstein_report(
                constraint_index,
                None,
                None,
                lower,
                upper,
                BernsteinRootCountStatus::Undecided,
                Vec::new(),
                None,
                None,
                None,
                Some("could not compare Bernstein interval endpoints".to_owned()),
            );
        }
    }

    let extracted = match collect_univariate_polynomial(expression) {
        Ok(extracted) => extracted,
        Err(error) => {
            let storage = matches!(error, ExtractionError::StorageUnavailable);
            return bernstein_report(
                constraint_index,
                None,
                None,
                lower,
                upper,
                if storage {
                    BernsteinRootCountStatus::StorageUnavailable
                } else {
                    BernsteinRootCountStatus::UnsupportedCoefficient
                },
                Vec::new(),
                None,
                None,
                None,
                (!storage)
                    .then(|| "expression is not a supported univariate polynomial".to_owned()),
            );
        }
    };
    let symbol = extracted.symbol;
    if let Some(id) = symbol
        && !problem
            .variables
            .iter()
            .any(|variable| variable.symbol == id)
    {
        return bernstein_report(
            constraint_index,
            symbol,
            None,
            lower,
            upper,
            BernsteinRootCountStatus::UnsupportedCoefficient,
            Vec::new(),
            None,
            None,
            None,
            Some("polynomial symbol is not present in the problem".to_owned()),
        );
    }
    let Some(poly) = trim_polynomial(extracted.coefficients, policy) else {
        return bernstein_report(
            constraint_index,
            symbol,
            None,
            lower,
            upper,
            BernsteinRootCountStatus::Undecided,
            Vec::new(),
            None,
            None,
            None,
            Some("could not decide polynomial degree".to_owned()),
        );
    };
    if poly.len() == 1 {
        let zero = trimmed_polynomial_is_zero(&poly, policy);
        let status = match zero {
            Some(true) => BernsteinRootCountStatus::IdenticallyZero,
            Some(false) => BernsteinRootCountStatus::Counted,
            None => BernsteinRootCountStatus::Undecided,
        };
        let degree = (zero == Some(false)).then_some(0);
        return bernstein_report(
            constraint_index,
            symbol,
            degree,
            lower,
            upper,
            status,
            poly,
            zero,
            zero,
            degree,
            None,
        );
    }
    if poly
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return bernstein_report(
            constraint_index,
            symbol,
            Some(poly.len().saturating_sub(1)),
            lower,
            upper,
            BernsteinRootCountStatus::UnsupportedCoefficient,
            Vec::new(),
            None,
            None,
            None,
            Some("all Bernstein coefficients must start from exact rationals".to_owned()),
        );
    }
    let endpoint_lower =
        match compare_reals(&Real::eval_poly(&poly, &lower), &Real::zero(), policy).value() {
            Some(ordering) => ordering == Ordering::Equal,
            None => {
                return bernstein_report(
                    constraint_index,
                    symbol,
                    Some(poly.len().saturating_sub(1)),
                    lower,
                    upper,
                    BernsteinRootCountStatus::Undecided,
                    Vec::new(),
                    None,
                    None,
                    None,
                    Some("could not decide lower endpoint sign".to_owned()),
                );
            }
        };
    let endpoint_upper =
        match compare_reals(&Real::eval_poly(&poly, &upper), &Real::zero(), policy).value() {
            Some(ordering) => ordering == Ordering::Equal,
            None => {
                return bernstein_report(
                    constraint_index,
                    symbol,
                    Some(poly.len().saturating_sub(1)),
                    lower,
                    upper,
                    BernsteinRootCountStatus::Undecided,
                    Vec::new(),
                    Some(endpoint_lower),
                    None,
                    None,
                    Some("could not decide upper endpoint sign".to_owned()),
                );
            }
        };
    let bernstein = match power_to_bernstein_on_interval(&poly, &lower, &upper) {
        Ok(coefficients) => coefficients,
        Err(error) => {
            let storage = error == SturmError::StorageUnavailable;
            return bernstein_report(
                constraint_index,
                symbol,
                Some(poly.len().saturating_sub(1)),
                lower,
                upper,
                if storage {
                    BernsteinRootCountStatus::StorageUnavailable
                } else {
                    BernsteinRootCountStatus::Undecided
                },
                Vec::new(),
                Some(endpoint_lower),
                Some(endpoint_upper),
                None,
                (!storage).then(|| "could not convert polynomial to Bernstein form".to_owned()),
            );
        }
    };
    let variations = match sign_variations_for_coefficients(&bernstein, policy) {
        Some(variations) => variations,
        None => {
            return bernstein_report(
                constraint_index,
                symbol,
                Some(poly.len().saturating_sub(1)),
                lower,
                upper,
                BernsteinRootCountStatus::Undecided,
                bernstein,
                Some(endpoint_lower),
                Some(endpoint_upper),
                None,
                Some("could not decide Bernstein coefficient signs".to_owned()),
            );
        }
    };
    bernstein_report(
        constraint_index,
        symbol,
        Some(poly.len().saturating_sub(1)),
        lower,
        upper,
        BernsteinRootCountStatus::Counted,
        bernstein,
        Some(endpoint_lower),
        Some(endpoint_upper),
        Some(variations),
        None,
    )
}

/// Recursively subdivide active equality rows with Bernstein root-count bounds.
///
/// This produces terminal interval evidence over a caller-supplied exact
/// interval. It is useful as a finite-interval algebraic filter before a
/// stronger Sturm proof or future algebraic-number construction.
/// Active equalities share the enclosing work scope in source order.
/// Completed rows survive a later denial. The interrupted row and all
/// remaining rows report [`BernsteinSubdivisionStatus::BudgetExhausted`].
/// Reserve one report per active equality before processing the batch.
/// Failure here returns [`TryReserveError`]. Storage failures within a
/// row leave its report in place with an empty partition.
pub fn subdivide_bernstein_univariate_polynomial_interval_roots(
    analysis: &ProblemAnalysis<'_>,
    lower: Real,
    upper: Real,
    config: BernsteinSubdivisionConfig,
) -> Result<Vec<BernsteinSubdivisionReport>, TryReserveError> {
    let rows = analysis
        .problem()
        .constraints
        .iter()
        .enumerate()
        .filter(|(_, row)| row.active && row.kind == ConstraintKind::Equality);
    let mut reports = reserved_row(rows.clone().count())?;
    for (constraint_index, constraint) in rows {
        reports.push(subdivide_bernstein_univariate_polynomial_interval_expr(
            constraint_index,
            &constraint.residual,
            analysis.problem(),
            lower.clone(),
            upper.clone(),
            config,
        ));
    }
    Ok(reports)
}

/// Subdivide one expression with Bernstein root-count bounds.
///
/// Charge one [`RootRefinement`](crate::work_budget::WorkKind::RootRefinement)
/// unit before each midpoint split. A terminal cell or a depth stop
/// needs no split. Denial or cancellation discards all cells and endpoint
/// witnesses for the row, including those from completed siblings.
/// The step count does not bound control storage, coefficient growth
/// or the cost of scalar operations inside one split. Traversal keeps
/// at most one pending sibling per level on the heap. Refusal of a
/// control, sibling or output buffer discards the row's whole partition.
/// Individual scalar operations can still allocate independently.
pub fn subdivide_bernstein_univariate_polynomial_interval_expr(
    constraint_index: usize,
    expression: &Expr,
    problem: &Problem,
    lower: Real,
    upper: Real,
    mut config: BernsteinSubdivisionConfig,
) -> BernsteinSubdivisionReport {
    config.policy = config.policy.certified_only();
    if crate::work_budget::check_work().is_err() {
        return bernstein_subdivision_report(
            constraint_index,
            None,
            None,
            lower,
            upper,
            BernsteinSubdivisionStatus::BudgetExhausted,
            Vec::new(),
            None,
        );
    }
    let first = count_bernstein_univariate_polynomial_interval_expr(
        constraint_index,
        expression,
        problem,
        lower.clone(),
        upper.clone(),
        config.policy,
    );
    if first.status != BernsteinRootCountStatus::Counted {
        return bernstein_subdivision_report(
            constraint_index,
            first.symbol,
            first.degree,
            lower,
            upper,
            match first.status {
                BernsteinRootCountStatus::IdenticallyZero => {
                    BernsteinSubdivisionStatus::IdenticallyZero
                }
                BernsteinRootCountStatus::InvalidInterval => {
                    BernsteinSubdivisionStatus::InvalidInterval
                }
                BernsteinRootCountStatus::UnsupportedCoefficient => {
                    BernsteinSubdivisionStatus::UnsupportedCoefficient
                }
                BernsteinRootCountStatus::Undecided => BernsteinSubdivisionStatus::Undecided,
                BernsteinRootCountStatus::StorageUnavailable => {
                    BernsteinSubdivisionStatus::StorageUnavailable
                }
                BernsteinRootCountStatus::Counted => unreachable!(),
            },
            Vec::new(),
            first.message,
        );
    }

    let symbol = first.symbol;
    let degree = first.degree;
    let (Some(root_at_lower), Some(root_at_upper), Some(variation_bound)) = (
        first.root_at_lower,
        first.root_at_upper,
        first.variation_bound,
    ) else {
        return bernstein_subdivision_report(
            constraint_index,
            symbol,
            degree,
            lower,
            upper,
            BernsteinSubdivisionStatus::Undecided,
            Vec::new(),
            Some("counted Bernstein interval omitted terminal evidence".to_owned()),
        );
    };

    let mut intervals = Vec::new();
    let mut undecided = None;
    let subdivision = subdivide_bernstein_interval(
        BernsteinSubdivisionNode {
            lower: lower.clone(),
            upper: upper.clone(),
            coefficients: BernsteinControls::Real(first.bernstein_coefficients),
            variation_bound,
            root_at_lower,
            root_at_upper,
        },
        config,
        &mut intervals,
        &mut undecided,
    );
    let status = subdivision.unwrap_or(BernsteinSubdivisionStatus::StorageUnavailable);
    if matches!(
        status,
        BernsteinSubdivisionStatus::StorageUnavailable
            | BernsteinSubdivisionStatus::BudgetExhausted
    ) {
        intervals = Vec::new();
    }
    bernstein_subdivision_report(
        constraint_index,
        symbol,
        degree,
        lower,
        upper,
        status,
        intervals,
        undecided,
    )
}

/// Why an expression could not supply coefficients for isolation or report replay.
pub(crate) enum ExtractionError {
    /// Unsupported expression, incompatible variables or a noninvertible denominator.
    Unsupported,
    /// A dense coefficient row could not be reserved.
    StorageUnavailable,
}

impl From<TryReserveError> for ExtractionError {
    /// A failed reservation provides no evidence about polynomial structure.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Dense ascending coefficients extracted from a scalar expression involving at most one symbol.
pub(crate) struct ExtractedPolynomial {
    /// Original variable shared by all nonconstant input terms, even when those terms cancel.
    pub(crate) symbol: Option<SymbolId>,
    /// Power coefficients before degree trimming.
    pub(crate) coefficients: Vec<Real>,
}

impl ExtractedPolynomial {
    /// An expression independent of the model variables has one coefficient and no symbol.
    fn constant(value: Real) -> Result<Self, ExtractionError> {
        let mut coefficients = reserved_row(1)?;
        coefficients.push(value);
        Ok(Self {
            symbol: None,
            coefficients,
        })
    }

    /// Represent the identity x by coefficients zero and one on the specified axis.
    fn symbol(symbol: SymbolId) -> Result<Self, ExtractionError> {
        let mut coefficients = reserved_row(2)?;
        coefficients.extend([Real::zero(), Real::one()]);
        Ok(Self {
            symbol: Some(symbol),
            coefficients,
        })
    }

    /// Multiply every coefficient by the exact scale while retaining the source symbol.
    fn scale(mut self, scale: Real) -> Self {
        for coefficient in &mut self.coefficients {
            *coefficient = coefficient.clone() * scale.clone();
        }
        self
    }

    /// Allocate the complete accumulator before adding any terms.
    fn accumulator(len: usize) -> Result<Vec<Real>, ExtractionError> {
        let mut row = reserved_row(len)?;
        row.resize(len, Real::zero());
        Ok(row)
    }

    /// Align powers and add coefficients when both expressions use a common variable or a constant.
    fn add(self, other: Self) -> Result<Self, ExtractionError> {
        let symbol = merge_symbol(self.symbol, other.symbol).ok_or(ExtractionError::Unsupported)?;
        let len = self.coefficients.len().max(other.coefficients.len());
        let mut coefficients = Self::accumulator(len)?;
        for (index, coefficient) in self.coefficients.into_iter().enumerate() {
            coefficients[index] = coefficients[index].clone() + coefficient;
        }
        for (index, coefficient) in other.coefficients.into_iter().enumerate() {
            coefficients[index] = coefficients[index].clone() + coefficient;
        }
        Ok(Self {
            symbol,
            coefficients,
        })
    }

    /// Convolve the ascending coefficients and decline operands with different variables.
    fn multiply(self, other: &Self) -> Result<Self, ExtractionError> {
        let symbol = merge_symbol(self.symbol, other.symbol).ok_or(ExtractionError::Unsupported)?;
        let len = self
            .coefficients
            .len()
            .checked_add(other.coefficients.len() - 1)
            .ok_or(ExtractionError::StorageUnavailable)?;
        let mut coefficients = Self::accumulator(len)?;
        for (left_index, left) in self.coefficients.into_iter().enumerate() {
            for (right_index, right) in other.coefficients.iter().enumerate() {
                let index = left_index + right_index;
                coefficients[index] = coefficients[index].clone() + left.clone() * right.clone();
            }
        }
        Ok(Self {
            symbol,
            coefficients,
        })
    }

    /// Form a nonnegative integer power by repeated multiplication. Exponent zero returns one.
    fn powi(self, exponent: i64) -> Result<Self, ExtractionError> {
        if exponent < 0 {
            return Err(ExtractionError::Unsupported);
        }
        let mut result = Self::constant(Real::one())?;
        for _ in 0..exponent {
            result = result.multiply(&self)?;
        }
        Ok(result)
    }
}

/// Extract constants, one symbol and polynomial arithmetic. Division requires an invertible
/// constant denominator. Unsupported functions and distinct symbols are
/// separate from a refused coefficient row. Constant evaluation and scalar arithmetic
/// may allocate outside these checks.
pub(crate) fn collect_univariate_polynomial(
    expression: &Expr,
) -> Result<ExtractedPolynomial, ExtractionError> {
    match expression {
        Expr::Constant(value) => ExtractedPolynomial::constant(value.clone()),
        Expr::Symbol(symbol) => ExtractedPolynomial::symbol(symbol.id),
        Expr::Add(left, right) => {
            collect_univariate_polynomial(left)?.add(collect_univariate_polynomial(right)?)
        }
        Expr::Sub(left, right) => collect_univariate_polynomial(left)?
            .add(collect_univariate_polynomial(right)?.scale(-Real::one())),
        Expr::Neg(value) => Ok(collect_univariate_polynomial(value)?.scale(-Real::one())),
        Expr::Mul(left, right) => {
            collect_univariate_polynomial(left)?.multiply(&collect_univariate_polynomial(right)?)
        }
        Expr::Div(left, right) => {
            let denominator = constant_value(right).ok_or(ExtractionError::Unsupported)?;
            let reciprocal =
                (Real::one() / denominator).map_err(|_| ExtractionError::Unsupported)?;
            Ok(collect_univariate_polynomial(left)?.scale(reciprocal))
        }
        Expr::PowI(value, exponent) => collect_univariate_polynomial(value)?.powi(*exponent),
        Expr::Sqrt(_)
        | Expr::Sin(_)
        | Expr::Cos(_)
        | Expr::Ln(_)
        | Expr::Log10(_)
        | Expr::Asin(_)
        | Expr::Acos(_)
        | Expr::Acosh(_)
        | Expr::Atanh(_) => Err(ExtractionError::Unsupported),
    }
}

/// Propagate the sole variable through constants and reject two distinct variable identities.
fn merge_symbol(left: Option<SymbolId>, right: Option<SymbolId>) -> Option<Option<SymbolId>> {
    match (left, right) {
        (None, None) => Some(None),
        (Some(symbol), None) | (None, Some(symbol)) => Some(Some(symbol)),
        (Some(left), Some(right)) if left == right => Some(Some(left)),
        (Some(_), Some(_)) => None,
    }
}

/// Evaluate a dependency-free expression using empty bindings. Any evaluation error declines extraction.
fn constant_value(expression: &Expr) -> Option<Real> {
    let facts = expression.structural_facts();
    if !facts.dependencies.is_empty() {
        return None;
    }
    expression.eval_real(&HashMap::new()).ok()
}

/// A failed Sturm proof cannot certify the root census. Keep a refused
/// row distinct from failure to establish a sign or a division.
fn isolation_failure(error: SturmError) -> RootIsolationStatus {
    match error {
        SturmError::StorageUnavailable => RootIsolationStatus::StorageUnavailable,
        SturmError::Undecided
        | SturmError::EmptyPolynomial
        | SturmError::ZeroPolynomial
        | SturmError::ReversedInterval => RootIsolationStatus::Undecided,
    }
}

/// Build a Sturm chain, count the roots within the rational outer bound and subdivide to isolate them.
fn isolate_square_free_roots(
    polynomial: &[Real],
    config: &RootIsolationConfig,
) -> Result<Vec<IsolatedRootInterval>, RootIsolationStatus> {
    let policy = config.policy;
    let sturm = UnivariateSturmSequence::from_coefficients(polynomial, policy)
        .map_err(isolation_failure)?;
    let bound = power_of_two_fujiwara_bound(polynomial).ok_or(RootIsolationStatus::Undecided)?;
    let lower = -bound.clone();
    let upper = bound;
    if sign_at(&sturm.polynomials[0], &lower, policy).ok_or(RootIsolationStatus::Undecided)?
        == Ordering::Equal
        || sign_at(&sturm.polynomials[0], &upper, policy).ok_or(RootIsolationStatus::Undecided)?
            == Ordering::Equal
    {
        // Fujiwara's inequality is strict at these endpoints.  Refuse to use
        // a broken bound rather than silently changing the open-interval
        // counting invariant below.
        return Err(RootIsolationStatus::Undecided);
    }
    let root_count = sturm
        .root_count(&lower, &upper, policy)
        .map_err(isolation_failure)?;
    let mut intervals =
        reserved_row(root_count).map_err(|_| RootIsolationStatus::StorageUnavailable)?;
    isolate_interval(
        &sturm,
        SturmIsolationNode {
            lower,
            upper,
            lower_is_root: false,
            upper_is_root: false,
            root_count,
            refinement_step: 0,
        },
        config,
        &mut intervals,
    )?;
    Ok(intervals)
}

/// One open cell in the square-free bisection tree. Known endpoint roots are owned separately.
struct SturmIsolationNode {
    /// Left boundary excluded from the open cell count.
    lower: Real,
    /// Right boundary excluded from the open cell count.
    upper: Real,
    /// Whether the source vanishes at the left boundary.
    lower_is_root: bool,
    /// Whether the source vanishes at the right boundary.
    upper_is_root: bool,
    /// Distinct roots strictly inside the two bounds.
    root_count: usize,
    /// Additional singleton splits since separating this cell from the other roots.
    refinement_step: usize,
}

/// Visit open cells in source order. Each deferred right cell owns a
/// distinct future output, either its left boundary or an interior root.
/// A run of splits with just one occupied child needs no pending storage.
/// The caller reserves one output per root and discards the row on error.
fn isolate_interval(
    sturm: &UnivariateSturmSequence,
    mut node: SturmIsolationNode,
    config: &RootIsolationConfig,
    intervals: &mut Vec<IsolatedRootInterval>,
) -> Result<(), RootIsolationStatus> {
    // Keep the nearest sibling inline. Two-root splits need no heap stack.
    let mut nearest = None;
    let mut pending = Vec::new();
    loop {
        let right = loop {
            if node.root_count == 0 {
                break None;
            }
            if node.root_count == 1 {
                let refine = should_refine_one_root_interval(
                    &node.lower,
                    &node.upper,
                    config,
                    node.refinement_step,
                )
                .ok_or(RootIsolationStatus::Undecided)?;
                if !node.lower_is_root && !node.upper_is_root && !refine {
                    intervals.push(IsolatedRootInterval {
                        lower: node.lower,
                        upper: node.upper,
                        exact_root: None,
                        distinct_root_count: 1,
                    });
                    break None;
                }
            }
            let (left, right) = split_sturm_cell(sturm, node, config.policy)?;
            if left.root_count == 0 {
                break Some(right);
            }
            if (right.lower_is_root || right.root_count != 0)
                && let Some(older) = nearest.replace(right)
            {
                pending
                    .try_reserve(1)
                    .map_err(|_| RootIsolationStatus::StorageUnavailable)?;
                pending.push(older);
            }
            node = left;
        };
        let Some(right) = right.or_else(|| nearest.take()).or_else(|| pending.pop()) else {
            return Ok(());
        };
        // A midpoint is the lower boundary of its right child. Emit it
        // once after all smaller roots, even if that child has no interior roots.
        if right.lower_is_root {
            intervals.push(IsolatedRootInterval {
                lower: right.lower.clone(),
                upper: right.lower.clone(),
                exact_root: Some(right.lower.clone()),
                distinct_root_count: 1,
            });
        }
        node = right;
    }
}

/// Charge one bisection and partition the open count between the two
/// open children and a possible root at their shared endpoint.
fn split_sturm_cell(
    sturm: &UnivariateSturmSequence,
    node: SturmIsolationNode,
    policy: PredicatePolicy,
) -> Result<(SturmIsolationNode, SturmIsolationNode), RootIsolationStatus> {
    let SturmIsolationNode {
        lower,
        upper,
        lower_is_root,
        upper_is_root,
        root_count,
        refinement_step,
    } = node;
    crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
        .map_err(|_| RootIsolationStatus::BudgetExhausted)?;
    let midpoint = ((lower.clone() + upper.clone()) / Real::from(2))
        .map_err(|_| RootIsolationStatus::Undecided)?;
    let first = &sturm.polynomials[0];
    let midpoint_is_root =
        sign_at(first, &midpoint, policy).ok_or(RootIsolationStatus::Undecided)? == Ordering::Equal;
    // For a square-free Sturm chain, V(a)-V(b) counts roots in (a,b].  Remove
    // a midpoint root from the raw left count; the parent's open-interval
    // count then determines the disjoint right count without a second walk of
    // the whole Sturm chain.  Known roots at either parent endpoint were
    // already excluded from that invariant.
    let midpoint_count = usize::from(midpoint_is_root);
    let left_count = sturm
        .root_count(&lower, &midpoint, policy)
        .map_err(isolation_failure)?
        .checked_sub(midpoint_count)
        .ok_or(RootIsolationStatus::Undecided)?;
    let right_count = root_count
        .checked_sub(midpoint_count)
        .ok_or(RootIsolationStatus::Undecided)?
        .checked_sub(left_count)
        .ok_or(RootIsolationStatus::Undecided)?;
    let child_refinement_step = if root_count == 1 {
        refinement_step
            .checked_add(1)
            .ok_or(RootIsolationStatus::Undecided)?
    } else {
        0
    };
    Ok((
        SturmIsolationNode {
            lower,
            upper: midpoint.clone(),
            lower_is_root,
            upper_is_root: midpoint_is_root,
            root_count: left_count,
            refinement_step: child_refinement_step,
        },
        SturmIsolationNode {
            lower: midpoint,
            upper,
            lower_is_root: midpoint_is_root,
            upper_is_root,
            root_count: right_count,
            refinement_step: child_refinement_step,
        },
    ))
}

/// Within the additional step allowance, request a split only when the configured width is exceeded.
fn should_refine_one_root_interval(
    lower: &Real,
    upper: &Real,
    config: &RootIsolationConfig,
    refinement_step: usize,
) -> Option<bool> {
    if refinement_step >= config.max_refinement_steps {
        return Some(false);
    }
    let Some(max_width) = &config.max_interval_width else {
        return Some(false);
    };
    let width = upper.clone() - lower.clone();
    match compare_reals(&width, max_width, config.policy).value()? {
        Ordering::Greater => Some(true),
        Ordering::Equal | Ordering::Less => Some(false),
    }
}

/// Copy an ascending row only after securing space for every coefficient.
pub(crate) fn copy_row<T: Clone>(polynomial: &[T]) -> Result<Vec<T>, TryReserveError> {
    let mut row = reserved_row(polynomial.len())?;
    row.extend_from_slice(polynomial);
    Ok(row)
}

/// Construct signed negative remainders over exact real coefficients until
/// the divisor is constant or divides exactly. Reserve rows before publication.
fn field_sturm_sequence(
    polynomial: &[Real],
    policy: PredicatePolicy,
) -> Result<Vec<Vec<Real>>, SturmError> {
    let first = sign_preserving_primitive_polynomial(copy_row(polynomial)?, policy)?;
    let mut sequence = reserved_row(if first.len() == 1 { 1 } else { 2 })?;
    sequence.push(first);
    if sequence[0].len() == 1 {
        return Ok(sequence);
    }
    sequence.push(sign_preserving_primitive_polynomial(
        derivative_row(&sequence[0])?,
        policy,
    )?);
    loop {
        let last = &sequence[sequence.len() - 1];
        if last.len() == 1 {
            break;
        }
        let previous = copy_row(&sequence[sequence.len() - 2])?;
        let (_, mut remainder) = divide_trimmed(previous, last, policy)?;
        if trimmed_polynomial_is_zero(&remainder, policy).ok_or(SturmError::Undecided)? {
            break;
        }
        sequence.try_reserve(1)?;
        for value in &mut remainder {
            *value = -&*value;
        }
        sequence.push(sign_preserving_primitive_polynomial(remainder, policy)?);
    }
    Ok(sequence)
}

/// Clear rational denominators and coefficient content by a positive scale.
/// Multiplying an individual Sturm-chain member by a positive constant leaves
/// every sign variation unchanged. Keep nonrational field rows as supplied.
fn sign_preserving_primitive_polynomial(
    polynomial: Vec<Real>,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    let polynomial = trim_polynomial(polynomial, policy).ok_or(SturmError::Undecided)?;
    let leading = |row: &[Real]| {
        compare_reals(&row[row.len() - 1], &Real::zero(), policy)
            .value()
            .ok_or(SturmError::Undecided)
    };
    let leading_sign = leading(&polynomial)?;
    if leading_sign == Ordering::Equal {
        return Err(SturmError::ZeroPolynomial);
    }
    let Some(primitive) = sturm_primitive_row(&polynomial)? else {
        return Ok(polynomial);
    };
    if leading(&primitive)? != leading_sign {
        return Err(SturmError::Undecided);
    }
    Ok(primitive)
}

#[derive(Clone, Copy)]
/// Variation count on the right of a point, paired with the source polynomial’s sign at the point.
struct SturmPointEvaluation {
    /// Right-hand sign changes, omitting intermediate zeros.
    variations: usize,
    /// Sign of the first chain member at the point itself.
    polynomial_sign: Ordering,
}

/// Skip zero signs when counting chain variations. At a common zero, use the right-hand Taylor signs
/// of all members to retain the half-open endpoint convention.
fn evaluate_sturm_at(
    sturm: &UnivariateSturmSequence,
    point: &Real,
    policy: PredicatePolicy,
) -> Result<SturmPointEvaluation, SturmError> {
    let mut previous = None;
    let mut variations = 0;
    let mut polynomial_sign = None;
    for (index, polynomial) in sturm.polynomials.iter().enumerate() {
        let sign = sign_at(polynomial, point, policy).ok_or(SturmError::Undecided)?;
        if index == 0 {
            polynomial_sign = Some(sign);
        }
        if sign == Ordering::Equal {
            continue;
        }
        if let Some(previous) = previous
            && previous != sign
        {
            variations += 1;
        }
        previous = Some(sign);
    }
    if previous.is_none() {
        // Every chain member vanishes exactly when the point is a root of
        // their common GCD. Merely omitting those zeros would report V=0 and
        // lose later roots. Use V(point+): the sign of each polynomial just
        // to the right is its first nonzero Taylor derivative's sign. This
        // counts an upper endpoint and excludes a lower endpoint, independent
        // of multiplicity. Ordinary points need no Taylor row.
        for polynomial in &sturm.polynomials {
            let sign = taylor_sign(polynomial, point, false, policy)?;
            if let Some(previous) = previous
                && previous != sign
            {
                variations += 1;
            }
            previous = Some(sign);
        }
    }
    Ok(SturmPointEvaluation {
        variations,
        polynomial_sign: polynomial_sign.ok_or(SturmError::Undecided)?,
    })
}

/// Compare one residual with zero. Each row and point can discard its
/// own positive denominator. The comparison policy, zero multiplicity
/// checks and right-hand Taylor signs still apply to the original row.
/// A missing decision remains unknown.
pub(crate) fn sign_at(
    polynomial: &[Real],
    point: &Real,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    let value = Real::eval_poly_up_to_positive_scale(polynomial, point);
    compare_reals(&value, &Real::zero(), policy).value()
}

/// Return a rational power-of-two instance of Fujiwara's real-root bound.
///
/// For `p(x) = a_n x^n + ... + a_0`, put
/// `M = max_i |a_i/a_n|^(1/(n-i))`.  If `|x| > 2M`, the lower terms divided
/// by the leading term are bounded by a strict geometric series with ratio
/// one half, so `p(x)` cannot be zero.  Each radical is rounded upward to a
/// power of two using exact numerator/denominator product bit lengths.  The
/// resulting endpoint is exact, cheap for the dyadic scalar kernels, and much
/// tighter than `1 + max_i |a_i/a_n|` on common high-degree polynomials.
fn power_of_two_fujiwara_bound(polynomial: &[Real]) -> Option<Real> {
    let degree = polynomial.len().checked_sub(1)?;
    let leading = polynomial.last()?.exact_rational_ref()?;
    if leading.is_zero() {
        return None;
    }

    let mut radical_exponent = 0_i128;
    for (index, coefficient) in polynomial[..degree].iter().enumerate() {
        let coefficient = coefficient.exact_rational_ref()?;
        if coefficient.is_zero() {
            continue;
        }
        let ratio_numerator = coefficient.numerator() * leading.denominator();
        let ratio_denominator = coefficient.denominator() * leading.numerator();
        let ratio_upper_exponent =
            i128::from(ratio_numerator.bits()) - i128::from(ratio_denominator.bits()) + 1;
        if ratio_upper_exponent <= 0 {
            continue;
        }
        let root_degree = i128::try_from(degree.checked_sub(index)?).ok()?;
        let candidate = (ratio_upper_exponent + root_degree - 1) / root_degree;
        radical_exponent = radical_exponent.max(candidate);
    }
    let bound_exponent = usize::try_from(radical_exponent.checked_add(1)?).ok()?;
    Some(Real::from(HyperRational::from_bigint(
        BigInt::one() << bound_exponent,
    )))
}

/// Taylor signs and field remainders require a constant slot even
/// for the zero derivative. Reserve that slot on empty or constant input.
/// Higher degrees use the same untrimmed derivative as geometric callers.
pub(crate) fn derivative_row(polynomial: &[Real]) -> Result<Vec<Real>, TryReserveError> {
    if polynomial.len() > 1 {
        return crate::bivariate_arithmetic::polynomial_derivative(polynomial);
    }
    let mut row = reserved_row(1)?;
    row.push(Real::zero());
    Ok(row)
}

/// Reserve the constant zero slot before canonicalizing an empty row.
/// A nonempty row already owns this space, even after high zeros are removed.
fn trim_for_proof(mut row: Vec<Real>, policy: PredicatePolicy) -> Result<Vec<Real>, SturmError> {
    if row.is_empty() {
        row.try_reserve_exact(1)?;
    }
    trim_polynomial(row, policy).ok_or(SturmError::Undecided)
}

/// Preserve unavailable row storage separately from a nonrational coefficient
/// or an undecided field reduction. Normalize the surviving factor to monic form.
pub(crate) fn gcd_for_proof(
    mut left: Vec<Real>,
    mut right: Vec<Real>,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    let policy = policy.certified_only();
    left = trim_for_proof(left, policy)?;
    right = trim_for_proof(right, policy)?;
    if let Some(gcd) = primitive_gcd_rows(&left, &right)? {
        return monic_normalize(gcd, policy).ok_or(SturmError::Undecided);
    }
    loop {
        let right_is_zero =
            trimmed_polynomial_is_zero(&right, policy).ok_or(SturmError::Undecided)?;
        if right_is_zero {
            break;
        }
        let (_, remainder) = divide_trimmed(left, &right, policy)?;
        left = right;
        right = remainder;
    }
    monic_normalize(left, policy).ok_or(SturmError::Undecided)
}

/// Decide whether the square-free GCD has one distinct root in `(lower, upper]`.
/// Empty or reversed bounds exclude a common root. More than one root
/// cannot identify a unique selection. Preserve storage failure through
/// both input copies, reduction, chain construction and endpoint signs.
#[inline]
pub(crate) fn polynomials_share_one_root_in_interval(
    left: &[Real],
    right: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Result<bool, SturmError> {
    let policy = policy.certified_only();
    if compare_reals(lower, upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
        != Ordering::Less
    {
        return Ok(false);
    }
    let gcd = if left == right {
        copy_row(left)?
    } else {
        gcd_for_proof(copy_row(left)?, copy_row(right)?, policy)?
    };
    if gcd.len() <= 1 {
        return Ok(false);
    }
    let square_free = square_free_part(gcd, policy)?;
    let sturm = UnivariateSturmSequence::from_coefficients(&square_free, policy)?;
    match sturm.root_count(lower, upper, policy)? {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(SturmError::Undecided),
    }
}

/// Decides whether `candidate` vanishes at the defining polynomial's one root
/// in the partition-owned `(lower, upper]` interval.
///
/// This is narrower than a generic common-root query: callers must supply an
/// interval whose `distinct_root_count` already certifies one defining root.
/// The GCD can therefore own either that same root or no root in the interval.
/// An explicit witness is evaluated directly. Coincident bounds without a
/// witness select their common value when it satisfies the defining polynomial.
/// A refused proof row is separate from an inconclusive comparison.
pub(crate) fn polynomial_vanishes_at_owned_root(
    defining_polynomial: &[Real],
    candidate: &[Real],
    interval: &IsolatedRootInterval,
    policy: PredicatePolicy,
) -> Result<bool, SturmError> {
    let (vanishes, _) =
        owned_root_vanishing_evidence(defining_polynomial, candidate, interval, policy)?;
    Ok(vanishes)
}

/// Decide vanishing and return a newly verified point when a bare singleton
/// proves its defining relation. A mutable field can retain the witness without
/// re-evaluating that relation. Proper intervals use the owned GCD root count.
pub(crate) fn owned_root_vanishing_evidence<'a>(
    defining_polynomial: &[Real],
    candidate: &[Real],
    interval: &'a IsolatedRootInterval,
    policy: PredicatePolicy,
) -> Result<(bool, Option<&'a Real>), SturmError> {
    let policy = policy.certified_only();
    if interval.distinct_root_count != 1 {
        return Err(SturmError::Undecided);
    }
    if let Some(root) = interval.exact_root.as_ref() {
        return Ok((
            sign_at(candidate, root, policy).ok_or(SturmError::Undecided)? == Ordering::Equal,
            None,
        ));
    }
    match compare_reals(&interval.lower, &interval.upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
    {
        Ordering::Greater => return Err(SturmError::Undecided),
        Ordering::Equal => {
            if sign_at(defining_polynomial, &interval.lower, policy).ok_or(SturmError::Undecided)?
                != Ordering::Equal
            {
                return Err(SturmError::Undecided);
            }
            return Ok((
                sign_at(candidate, &interval.lower, policy).ok_or(SturmError::Undecided)?
                    == Ordering::Equal,
                Some(&interval.lower),
            ));
        }
        Ordering::Less => {}
    }
    let gcd = if defining_polynomial == candidate {
        copy_row(defining_polynomial)?
    } else {
        gcd_for_proof(copy_row(defining_polynomial)?, copy_row(candidate)?, policy)?
    };
    if gcd.len() <= 1 {
        return Ok((false, None));
    }
    let vanishes =
        prove_one_owned_root(&gcd, &interval.lower, &interval.upper, policy, false, true)?;
    Ok((vanishes, None))
}

/// Proves whether the polynomial with ascending power coefficients has
/// exactly one distinct real root in `(lower, upper)`.
///
/// Endpoint roots are excluded. An interior root counts once at any multiplicity.
/// `Some(false)` covers zero, multiple or infinitely many roots and proved
/// non-increasing bounds. Both policies require certified comparisons.
/// If a Bernstein control sign is unresolved, a Sturm count can still decide
/// the question. This can require a full polynomial remainder sequence and
/// endpoint sign evaluations. The policy sets no bound on coefficient growth.
/// `None` includes unavailable proof rows. For a typed result use
/// [`prove_one_owned_root`] with both endpoint flags set to false.
pub fn polynomial_has_one_distinct_root_in_open_interval(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    polynomial_has_one_distinct_root_with_ownership(polynomial, lower, upper, policy, false, false)
}

/// Decide uniqueness on an increasing interval with independently owned endpoints.
///
/// Count endpoint roots separately from interior roots. An identically zero
/// polynomial has infinitely many roots on an increasing interval for every
/// ownership choice. The Sturm fallback uses the same endpoint convention
/// whether it receives the original polynomial or its square-free part.
pub(crate) fn polynomial_has_one_distinct_root_with_ownership(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
    lower_included: bool,
    upper_included: bool,
) -> Option<bool> {
    prove_one_owned_root(
        polynomial,
        lower,
        upper,
        policy,
        lower_included,
        upper_included,
    )
    .ok()
}

/// Decide whether an ascending power polynomial has exactly one
/// distinct real root between the supplied bounds. The two flags
/// independently include the lower and upper endpoints. A repeated
/// root counts once. Non-increasing bounds and the zero polynomial
/// cannot certify a singleton by this test. Use a separate exact
/// evaluation to test a point interval.
///
/// Both policies require certified signs. Endpoint and derivative
/// tests precede Bernstein variation and, when necessary, a Sturm
/// count. An inconclusive enclosure can still lead to an exact count.
/// [`SturmError::StorageUnavailable`] stops the proof before fallback.
/// Scalar payloads, integer magnitudes and total work remain unbounded
/// by the precision policy.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{PredicatePolicy, root_isolation::prove_one_owned_root};
///
/// // x(x − 1)² on (0, 1] owns only the double root at one.
/// let p = [0, 1, -2, 1].map(Real::from);
/// let count = |a, b| prove_one_owned_root(
///     &p, &Real::zero(), &Real::one(), PredicatePolicy::STRICT, a, b,
/// );
/// assert_eq!(count(false, true), Ok(true));
/// assert_eq!(count(true, true), Ok(false));
/// ```
pub fn prove_one_owned_root(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
    lower_included: bool,
    upper_included: bool,
) -> Result<bool, SturmError> {
    let policy = policy.certified_only();
    if compare_reals(lower, upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
        != Ordering::Less
    {
        return Ok(false);
    }
    let lower_value = Real::eval_poly(polynomial, lower);
    let upper_value = Real::eval_poly(polynomial, upper);
    let lower_sign = compare_reals(&lower_value, &Real::zero(), policy)
        .value()
        .ok_or(SturmError::Undecided)?;
    let upper_sign = compare_reals(&upper_value, &Real::zero(), policy)
        .value()
        .ok_or(SturmError::Undecided)?;
    let root_at_lower = lower_sign == Ordering::Equal;
    let root_at_upper = upper_sign == Ordering::Equal;
    let endpoint_roots =
        usize::from(lower_included && root_at_lower) + usize::from(upper_included && root_at_upper);
    if !root_at_lower && !root_at_upper && polynomial.len() <= 3 && lower_sign != upper_sign {
        return Ok(true);
    }
    // A narrow candidate interval commonly arrives with an independent exact
    // existence proof (for example, selected algebraic-fiber isolation). An
    // exact Horner enclosure of the derivative certifies monotonicity in
    // linear work and avoids a high-degree Bernstein basis change whenever it
    // excludes zero. Endpoint signs then decide whether the interval owns one
    // root or none. Quadratics instead take their complete constant-size
    // Bernstein/discriminant path below.
    if polynomial.len() != 3
        && polynomial_derivative_interval_excludes_zero(polynomial, lower, upper, policy)?
            == Some(true)
    {
        let open_root_count =
            usize::from(!root_at_lower && !root_at_upper && lower_sign != upper_sign);
        let root_count = open_root_count
            .checked_add(endpoint_roots)
            .ok_or(SturmError::Undecided)?;
        return Ok(root_count == 1);
    }
    // Sturm counts (lower, upper] even on a polynomial with repeated factors.
    // The source and its square-free part vanish at the same endpoints.
    let sturm_has_one = |coefficients: &[Real]| {
        let sturm = UnivariateSturmSequence::from_coefficients(coefficients, policy)?;
        let half_open_count = sturm.root_count(lower, upper, policy)?;
        let owned_count = half_open_count
            .checked_sub(usize::from(!upper_included && root_at_upper))
            .ok_or(SturmError::Undecided)?
            .checked_add(usize::from(lower_included && root_at_lower))
            .ok_or(SturmError::Undecided)?;
        Ok(owned_count == 1)
    };
    let Some(variations) = polynomial_interval_bernstein_variations(
        polynomial,
        lower,
        upper,
        lower_value,
        upper_value,
        Some((lower_sign, upper_sign)),
        policy,
    )?
    else {
        return sturm_has_one(polynomial);
    };
    if variations == 0 && root_at_lower && root_at_upper && endpoint_roots == 1 {
        // Zero variation bounds the open roots only for a nonzero polynomial.
        // Both endpoints vanish, so neither can serve as a nonzero witness.
        return crate::resultant::is_zero_polynomial(
            polynomial,
            PredicatePolicy::MAX_REFINEMENT_PRECISION,
        )
        .map(|zero| !zero)
        .map_err(|_| SturmError::Undecided);
    }
    if variations <= 1 {
        let root_count = variations
            .checked_add(endpoint_roots)
            .ok_or(SturmError::Undecided)?;
        return Ok(root_count == 1);
    }
    if let [constant, linear, quadratic] = polynomial
        && let Some(has_one_root) = quadratic_multiple_variation_has_one_distinct_root(
            constant,
            linear,
            quadratic,
            root_at_lower,
            root_at_upper,
            policy,
        )
    {
        return Ok(has_one_root);
    }
    let square_free = square_free_part(copy_row(polynomial)?, policy)?;
    // Equal length leaves the degree unchanged. Removing rational content
    // preserves variations, so a new bound is useful only if the degree fell.
    if square_free.len() != polynomial.len()
        && let Some(variations @ 0..=1) = polynomial_interval_bernstein_variations(
            &square_free,
            lower,
            upper,
            Real::eval_poly(&square_free, lower),
            Real::eval_poly(&square_free, upper),
            None,
            policy,
        )?
    {
        let root_count = variations
            .checked_add(endpoint_roots)
            .ok_or(SturmError::Undecided)?;
        return Ok(root_count == 1);
    }
    sturm_has_one(&square_free)
}

/// Resolve the only degree-two case that a multiple Bernstein variation can
/// still certify as one *distinct* root. For a zero-discriminant quadratic
/// `a(x-r)^2`, the interval Bernstein controls have signs proportional to
/// `(lower-r)^2`, `(lower-r)(upper-r)`, and `(upper-r)^2`; variation two is
/// therefore possible exactly when the repeated root is interior. A nonzero
/// discriminant leaves either zero or two open roots, never one distinct root.
fn quadratic_multiple_variation_has_one_distinct_root(
    constant: &Real,
    linear: &Real,
    quadratic: &Real,
    root_at_lower: bool,
    root_at_upper: bool,
    policy: PredicatePolicy,
) -> Option<bool> {
    let discriminant = linear * linear - Real::from(4_i8) * quadratic * constant;
    Some(
        compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal
            && !root_at_lower
            && !root_at_upper,
    )
}

/// Proves that a closed exact interval contains no distinct root.
///
/// A Horner interval exclusion handles the common narrow-interval case in
/// linear work. Endpoint replay and a square-free Sturm count remain the
/// exact fallback. A failed reservation cannot certify an empty interval
/// or be mistaken for an inconclusive sign.
pub(crate) fn polynomial_has_no_distinct_root_in_closed_interval(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Result<bool, SturmError> {
    let policy = policy.certified_only();
    match compare_reals(lower, upper, policy)
        .value()
        .ok_or(SturmError::Undecided)?
    {
        Ordering::Greater => return Err(SturmError::ReversedInterval),
        Ordering::Equal => {
            return Ok(
                compare_reals(&Real::eval_poly(polynomial, lower), &Real::zero(), policy)
                    .value()
                    .ok_or(SturmError::Undecided)?
                    != Ordering::Equal,
            );
        }
        Ordering::Less => {}
    }
    let lower_sign = compare_reals(&Real::eval_poly(polynomial, lower), &Real::zero(), policy)
        .value()
        .ok_or(SturmError::Undecided)?;
    let upper_sign = compare_reals(&Real::eval_poly(polynomial, upper), &Real::zero(), policy)
        .value()
        .ok_or(SturmError::Undecided)?;
    if lower_sign == Ordering::Equal || upper_sign == Ordering::Equal {
        return Ok(false);
    }
    if polynomial_interval_excludes_zero(polynomial, lower, upper, policy) == Some(true) {
        return Ok(true);
    }
    let square_free = square_free_part(copy_row(polynomial)?, policy)?;
    let sturm = UnivariateSturmSequence::from_coefficients(&square_free, policy)?;
    Ok(sturm.root_count(lower, upper, policy)? == 0)
}

/// Enclose a nonempty power polynomial on ordered closed bounds with interval Horner arithmetic.
/// Return no enclosure if an extremal product comparison is unresolved.
fn polynomial_interval_enclosure(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Option<(Real, Real)> {
    let leading = polynomial.last()?.clone();
    let mut range_lower = leading.clone();
    let mut range_upper = leading;
    for coefficient in polynomial[..polynomial.len().saturating_sub(1)]
        .iter()
        .rev()
    {
        let products = [
            &range_lower * lower,
            &range_lower * upper,
            &range_upper * lower,
            &range_upper * upper,
        ];
        let mut product_lower = products[0].clone();
        let mut product_upper = products[0].clone();
        for product in &products[1..] {
            if compare_reals(product, &product_lower, policy).value()? == Ordering::Less {
                product_lower = product.clone();
            }
            if compare_reals(product, &product_upper, policy).value()? == Ordering::Greater {
                product_upper = product.clone();
            }
        }
        range_lower = product_lower + coefficient;
        range_upper = product_upper + coefficient;
    }
    Some((range_lower, range_upper))
}

/// Try rational and then exact-real Horner bounds. A bound containing zero leaves root presence open.
fn polynomial_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    if let Some(excludes_zero) =
        exact_rational_polynomial_interval_excludes_zero(polynomial, lower, upper)
    {
        return Some(excludes_zero);
    }
    let (range_lower, range_upper) =
        polynomial_interval_enclosure(polynomial, lower, upper, policy)?;
    let range_lower_sign = compare_reals(&range_lower, &Real::zero(), policy).value()?;
    let range_upper_sign = compare_reals(&range_upper, &Real::zero(), policy).value()?;
    Some(range_lower_sign == Ordering::Greater || range_upper_sign == Ordering::Less)
}

/// Certify a strict derivative sign across the interval when its enclosure excludes zero.
/// A refused nonrational derivative row stops the proof.
fn polynomial_derivative_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    policy: PredicatePolicy,
) -> Result<Option<bool>, TryReserveError> {
    if polynomial.len() <= 1 {
        return Ok(Some(false));
    }
    if let Some(excludes_zero) =
        exact_rational_polynomial_derivative_interval_excludes_zero(polynomial, lower, upper)
    {
        return Ok(Some(excludes_zero));
    }
    Ok(polynomial_interval_excludes_zero(
        &derivative_row(polynomial)?,
        lower,
        upper,
        policy,
    ))
}

/// Test zero exclusion directly on ordered rational bounds with rational coefficients.
fn exact_rational_polynomial_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    if lower > upper {
        return None;
    }
    let mut coefficients = polynomial.iter().rev();
    let leading = coefficients.next()?.exact_rational_ref()?;
    let mut range_lower = leading.clone();
    let mut range_upper = leading.clone();
    for coefficient in coefficients {
        let coefficient = coefficient.exact_rational_ref()?;
        let (product_lower, product_upper) =
            rational_interval_product(&range_lower, &range_upper, lower, upper);
        range_lower = product_lower + coefficient;
        range_upper = product_upper + coefficient;
    }
    Some(range_lower.is_positive() || range_upper.is_negative())
}

/// Fold each rational derivative coefficient into the Horner enclosure as it is needed.
fn exact_rational_polynomial_derivative_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    if lower > upper {
        return None;
    }
    let mut coefficients = polynomial.iter().enumerate().skip(1).rev();
    let (degree, leading) = coefficients.next()?;
    let degree = HyperRational::new(i64::try_from(degree).ok()?);
    let leading = leading.exact_rational_ref()? * &degree;
    let mut range_lower = leading.clone();
    let mut range_upper = leading;
    for (degree, coefficient) in coefficients {
        let (product_lower, product_upper) =
            rational_interval_product(&range_lower, &range_upper, lower, upper);
        let degree = HyperRational::new(i64::try_from(degree).ok()?);
        let coefficient = coefficient.exact_rational_ref()? * degree;
        range_lower = product_lower + &coefficient;
        range_upper = product_upper + coefficient;
    }
    Some(range_lower.is_positive() || range_upper.is_negative())
}

/// A finite image enclosure, before any root count has been certified.
/// Unlike a selected-root isolator, it may own either, both, or neither endpoint.
#[derive(Clone)]
pub(crate) struct AlgebraicImageEnclosure {
    /// Infimum of the finite image enclosure.
    pub lower: Real,
    /// Supremum of the finite image enclosure.
    pub upper: Real,
    /// Whether the enclosure owns its lower endpoint.
    pub lower_included: bool,
    /// Whether the enclosure owns its upper endpoint.
    pub upper_included: bool,
}

impl AlgebraicImageEnclosure {
    /// Form the closed singleton containing the supplied image value.
    pub(crate) fn point(value: Real) -> Self {
        Self {
            lower: value.clone(),
            upper: value,
            lower_included: true,
            upper_included: true,
        }
    }

    /// Map the endpoints of `(lower, upper]` under a certified monotone map.
    pub(crate) fn monotone(first: Real, second: Real) -> Option<Self> {
        Some(
            match compare_reals(&first, &second, PredicatePolicy::STRICT).value()? {
                Ordering::Less => Self {
                    lower: first,
                    upper: second,
                    lower_included: false,
                    upper_included: true,
                },
                Ordering::Greater => Self {
                    lower: second,
                    upper: first,
                    lower_included: true,
                    upper_included: false,
                },
                Ordering::Equal => Self::point(first),
            },
        )
    }
}

/// Refines one represented source root until its conservative image enclosure
/// contains one distinct root of the exact image polynomial.
///
/// Construction is strict. Endpoint ownership belongs to the enclosure and
/// is checked before producing a selected-root `(lower, upper]` isolator.
/// An owned endpoint root becomes an exact point. An excluded upper root is
/// refined away before that endpoint can become included in the output.
/// An unavailable enclosure permits refinement. An error constructing
/// the enclosure propagates just like a refused count or refinement row.
/// Other inconclusive counts permit the next source enclosure. An
/// unresolved sign or exhausted schedule leaves the selection undecided.
pub(crate) fn certify_algebraic_image_interval<F>(
    source_polynomial: &[Real],
    source_interval: &IsolatedRootInterval,
    image_polynomial: &[Real],
    mut enclosure: F,
) -> Result<IsolatedRootInterval, SturmError>
where
    F: FnMut(&IsolatedRootInterval) -> Result<Option<AlgebraicImageEnclosure>, SturmError>,
{
    let policy = PredicatePolicy::STRICT;
    let image_polynomial =
        trim_polynomial_slice(image_polynomial, policy).ok_or(SturmError::Undecided)?;
    if image_polynomial.len() <= 1 {
        return Err(SturmError::Undecided);
    }
    let mut refined_source_interval = None;
    for round in 0..=ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS {
        let current_source_interval = refined_source_interval.as_ref().unwrap_or(source_interval);
        if let Some(image) = enclosure(current_source_interval)? {
            let point = match compare_reals(&image.lower, &image.upper, policy)
                .value()
                .ok_or(SturmError::Undecided)?
            {
                Ordering::Greater => return Err(SturmError::Undecided),
                Ordering::Equal => {
                    if !image.lower_included
                        || !image.upper_included
                        || sign_at(image_polynomial, &image.lower, policy)
                            .ok_or(SturmError::Undecided)?
                            != Ordering::Equal
                    {
                        return Err(SturmError::Undecided);
                    }
                    true
                }
                Ordering::Less => false,
            };
            let singleton = point
                || match prove_one_owned_root(
                    image_polynomial,
                    &image.lower,
                    &image.upper,
                    policy,
                    image.lower_included,
                    image.upper_included,
                ) {
                    Ok(singleton) => singleton,
                    Err(SturmError::StorageUnavailable) => {
                        return Err(SturmError::StorageUnavailable);
                    }
                    Err(_) => false,
                };
            if singleton {
                let exact_root = if point
                    || (image.lower_included
                        && sign_at(image_polynomial, &image.lower, policy)
                            .ok_or(SturmError::Undecided)?
                            == Ordering::Equal)
                {
                    Some(image.lower.clone())
                } else if image.upper_included
                    && sign_at(image_polynomial, &image.upper, policy)
                        .ok_or(SturmError::Undecided)?
                        == Ordering::Equal
                {
                    Some(image.upper.clone())
                } else {
                    None
                };
                if let Some(root) = exact_root {
                    return Ok(IsolatedRootInterval {
                        lower: root.clone(),
                        upper: root.clone(),
                        exact_root: Some(root),
                        distinct_root_count: 1,
                    });
                }
                if image.upper_included
                    || sign_at(image_polynomial, &image.upper, policy)
                        .ok_or(SturmError::Undecided)?
                        != Ordering::Equal
                {
                    return Ok(IsolatedRootInterval {
                        lower: image.lower,
                        upper: image.upper,
                        exact_root: None,
                        distinct_root_count: 1,
                    });
                }
            }
        }
        if round == ALGEBRAIC_IMAGE_REFINEMENT_ROUNDS {
            break;
        }
        let refinement = refine_isolated_univariate_polynomial_interval(
            source_polynomial,
            current_source_interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: ALGEBRAIC_IMAGE_REFINEMENT_STEPS,
            },
        );
        match refinement.status {
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot => {}
            IsolatedRootRefinementStatus::StorageUnavailable => {
                return Err(SturmError::StorageUnavailable);
            }
            _ => return Err(SturmError::Undecided),
        }
        let refined = refinement.refined_interval.ok_or(SturmError::Undecided)?;
        if refined == *current_source_interval {
            return Err(SturmError::Undecided);
        }
        refined_source_interval = Some(refined);
    }
    Err(SturmError::Undecided)
}

/// Count changes between nonzero Bernstein control signs on the interval.
/// For a nonzero polynomial, zero or one variation determines the number of
/// interior roots. Larger counts bound roots with multiplicity. Reuse supplied
/// endpoint signs for the linear and quadratic formulas. An undecided control
/// comparison can leave the variation unknown even when the root count is decidable.
/// A checked rational row refusal stops the proof before Sturm fallback.
fn polynomial_interval_bernstein_variations(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    lower_value: Real,
    upper_value: Real,
    endpoint_signs: Option<(Ordering, Ordering)>,
    policy: PredicatePolicy,
) -> Result<Option<usize>, SturmError> {
    if matches!(polynomial, [_, _] | [_, _, _]) {
        return Ok(low_degree_bernstein_variations(
            polynomial,
            lower,
            upper,
            lower_value,
            upper_value,
            endpoint_signs,
            policy,
        ));
    }
    if let Some(count) =
        exact_rational_polynomial_interval_bernstein_variations(polynomial, lower, upper)?
    {
        return Ok(Some(count));
    }
    match power_to_bernstein_on_interval(polynomial, lower, upper) {
        Ok(controls) => Ok(sign_variations_for_coefficients(&controls, policy)),
        Err(SturmError::Undecided) => Ok(None),
        Err(error) => Err(error),
    }
}

/// Reuse the endpoint signs of a linear or quadratic polynomial, computing
/// only the middle control for a quadratic. Unresolved signs decline the bound.
fn low_degree_bernstein_variations(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
    lower_value: Real,
    upper_value: Real,
    endpoint_signs: Option<(Ordering, Ordering)>,
    policy: PredicatePolicy,
) -> Option<usize> {
    if let [_, _] = polynomial {
        let (lower_sign, upper_sign) = match endpoint_signs {
            Some(signs) => signs,
            None => (
                compare_reals(&lower_value, &Real::zero(), policy).value()?,
                compare_reals(&upper_value, &Real::zero(), policy).value()?,
            ),
        };
        return Some(sign_variations_for_orderings(&[lower_sign, upper_sign]));
    }
    if let [_, linear, quadratic] = polynomial {
        let derivative_at_lower = linear + &(quadratic * lower * Real::from(2_i8));
        let half_width_derivative =
            ((upper - lower) * derivative_at_lower / Real::from(2_i8)).ok()?;
        let middle = &lower_value + &half_width_derivative;
        let (lower_sign, upper_sign) = match endpoint_signs {
            Some(signs) => signs,
            None => (
                compare_reals(&lower_value, &Real::zero(), policy).value()?,
                compare_reals(&upper_value, &Real::zero(), policy).value()?,
            ),
        };
        let middle_sign = compare_reals(&middle, &Real::zero(), policy).value()?;
        return Some(sign_variations_for_orderings(&[
            lower_sign,
            middle_sign,
            upper_sign,
        ]));
    }
    None
}

/// Count changes between successive nonzero signs, skipping any intervening zeros.
fn sign_variations_for_orderings(signs: &[Ordering]) -> usize {
    let mut previous = None;
    let mut variations = 0;
    for &sign in signs {
        if sign == Ordering::Equal {
            continue;
        }
        if previous.is_some_and(|previous| previous != sign) {
            variations += 1;
        }
        previous = Some(sign);
    }
    variations
}

/// Computes the same affine power-to-Bernstein sign sequence as the generic
/// `Real` path after clearing every positive denominator once. Resultants and
/// isolator endpoints are exact rationals, so this fraction-free path avoids a
/// rational reduction after every intermediate multiply and add.
/// Return no bound for unsupported input. The borrowed coefficients,
/// integer rows and shifted powers reserve their slots fallibly. Integer
/// magnitudes and arithmetic still have independent allocation costs.
fn exact_rational_polynomial_interval_bernstein_variations(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Result<Option<usize>, SturmError> {
    let Some(coefficients) = crate::integer_interpolation::rational_integer_row(polynomial)? else {
        return Ok(None);
    };
    let (Some(lower), Some(upper), Some(leading)) = (
        lower.exact_rational_ref(),
        upper.exact_rational_ref(),
        coefficients.last(),
    ) else {
        return Ok(None);
    };
    let one = HyperRational::one();
    let mut endpoints = Vec::new();
    HyperRational::write_primitive_bigint_ratio(&[lower, upper, &one], &mut endpoints)?;
    let [lower, upper, scale] = endpoints.as_slice() else {
        return Ok(None);
    };
    if scale.sign() != Sign::Plus {
        return Ok(None);
    }
    let width = upper - lower;
    let degree = coefficients.len() - 1;

    // S^n p((L + W x) / S), formed by affine Horner composition. The positive
    // factor S^n preserves every Bernstein coefficient sign.
    let mut shifted_power = reserved_row(coefficients.len())?;
    shifted_power.push(leading.clone());
    let mut scale_power = BigInt::one();
    for coefficient in coefficients[..degree].iter().rev() {
        scale_power *= scale;
        let old_len = shifted_power.len();
        shifted_power.push(BigInt::zero());
        for power in (1..=old_len).rev() {
            shifted_power[power] =
                &shifted_power[power] * lower + &shifted_power[power - 1] * &width;
        }
        shifted_power[0] = &shifted_power[0] * lower + coefficient * &scale_power;
    }

    // Multiplying control i by the positive falling factorial (n)_i clears
    // every C(n,k) denominator. The weight recurrence remains integral:
    // w[k+1] = w[k] (i-k)/(n-k).
    let mut previous = None;
    let mut variations = 0_usize;
    let mut degree_falling = BigInt::one();
    for index in 0..=degree {
        if index != 0 {
            degree_falling *= BigInt::from(degree - index + 1);
        }
        let mut weight = degree_falling.clone();
        let mut value = BigInt::zero();
        for (power, coefficient) in shifted_power.iter().enumerate().take(index + 1) {
            value += coefficient * &weight;
            if power != index {
                weight *= BigInt::from(index - power);
                weight /= BigInt::from(degree - power);
            }
        }
        let sign = value.sign();
        if sign == Sign::NoSign {
            continue;
        }
        if previous.is_some_and(|previous| previous != sign) {
            variations += 1;
        }
        previous = Some(sign);
    }
    Ok(Some(variations))
}

/// Remove repeated factors from a nonzero ascending coefficient row.
/// The result preserves every distinct root, including conjugates.
/// Rational inputs can change scale. This does not select a particular
/// root or preserve multiplicity. An empty or all-zero input represents
/// zero and returns a single zero, with no square-free certificate.
///
/// Only certified signs may lower the degree. A refused primitive,
/// derivative or GCD row gives [`SturmError::StorageUnavailable`]
/// before any alternate division. Unresolved signs or division may
/// yield [`SturmError::Undecided`]. Checked integer reconstruction
/// and exact quotient rows also propagate storage refusal. Scalar
/// operations and integer magnitudes allocate independently.
pub fn square_free_part(
    mut polynomial: Vec<Real>,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    if polynomial.is_empty() {
        polynomial.try_reserve_exact(1)?;
    }
    let policy = policy.certified_only();
    let polynomial = trim_polynomial(polynomial, policy).ok_or(SturmError::Undecided)?;
    // Root evidence is unchanged by a nonzero rational content. Keep that
    // content out of the defining polynomial, its boundary evaluations and
    // subsequent coefficient fields. Arbitrary exact coefficients retain
    // their existing field and never undergo rational reconstruction.
    let polynomial = sturm_primitive_row(&polynomial)?.unwrap_or(polynomial);
    let derivative = derivative_row(&polynomial)?;
    let gcd = if polynomial
        .iter()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        let derivative = trim_polynomial(derivative, policy).ok_or(SturmError::Undecided)?;
        if let Some(gcd) = primitive_gcd_rows(&polynomial, &derivative)? {
            gcd
        } else {
            gcd_for_proof(copy_row(&polynomial)?, derivative, policy)?
        }
    } else {
        gcd_for_proof(copy_row(&polynomial)?, derivative, policy)?
    };
    if gcd.len() <= 1 {
        return Ok(polynomial);
    }
    if let Some(quotient) = rational_polynomial_exact_quotient(&polynomial, &gcd)? {
        return Ok(quotient);
    }
    exact_quotient_for_proof(polynomial, &gcd, policy)
}

/// Divide trimmed rows and require a certified zero remainder before
/// admitting the quotient as the source's square-free representative.
fn exact_quotient_for_proof(
    polynomial: Vec<Real>,
    gcd: &[Real],
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    let (quotient, remainder) = divide_trimmed(polynomial, gcd, policy)?;
    (trimmed_polynomial_is_zero(&remainder, policy) == Some(true))
        .then_some(quotient)
        .ok_or(SturmError::Undecided)
}

/// Trim the divisor first, then the dividend, with certified signs.
/// Zero divisors and unresolved arithmetic return `Undecided`. Preserve
/// a refusal to copy, canonicalize or divide either operand so a caller
/// cannot switch algorithms or accept a partial remainder.
pub(crate) fn divide_for_proof(
    dividend: Vec<Real>,
    divisor: &[Real],
    policy: PredicatePolicy,
) -> Result<(Vec<Real>, Vec<Real>), SturmError> {
    let policy = policy.certified_only();
    let divisor = trim_for_proof(copy_row(divisor)?, policy)?;
    let dividend = trim_for_proof(dividend, policy)?;
    divide_trimmed(dividend, &divisor, policy)
}

/// Trim the divisor by borrowing its certified prefix before trimming
/// the owned dividend. An unresolved trim or zero divisor gives
/// `Undecided`. Failure to reserve the quotient gives `StorageUnavailable`.
#[inline]
pub(crate) fn polynomial_div_rem_borrowed_divisor(
    dividend: Vec<Real>,
    divisor: &[Real],
    policy: PredicatePolicy,
) -> Result<(Vec<Real>, Vec<Real>), SturmError> {
    let policy = policy.certified_only();
    let divisor = trim_polynomial_slice(divisor, policy).ok_or(SturmError::Undecided)?;
    let dividend = trim_for_proof(dividend, policy)?;
    divide_trimmed(dividend, divisor, policy)
}

/// Divide canonical ascending rows. Keep an unavailable quotient distinct
/// from unresolved elimination when building an exact field chain.
fn divide_trimmed(
    mut remainder: Vec<Real>,
    divisor: &[Real],
    policy: PredicatePolicy,
) -> Result<(Vec<Real>, Vec<Real>), SturmError> {
    if trimmed_polynomial_is_zero(divisor, policy).ok_or(SturmError::Undecided)? {
        return Err(SturmError::Undecided);
    }
    let length = remainder.len().saturating_sub(divisor.len()) + 1;
    let mut quotient = reserved_row(length)?;
    quotient.resize(length, Real::zero());
    if remainder.len() < divisor.len() {
        return Ok((quotient, remainder));
    }
    let divisor_degree = divisor.len() - 1;
    let divisor_leading_inverse = reciprocal_real(&divisor[divisor_degree], policy)
        .value()
        .ok_or(SturmError::Undecided)?
        .map_err(|_| SturmError::Undecided)?;
    while remainder.len() >= divisor.len()
        && !trimmed_polynomial_is_zero(&remainder, policy).ok_or(SturmError::Undecided)?
    {
        let degree_delta = remainder.len() - divisor.len();
        let scale = remainder.last().ok_or(SturmError::Undecided)? * &divisor_leading_inverse;
        for (index, divisor_coefficient) in divisor.iter().enumerate().take(divisor_degree) {
            let target = degree_delta + index;
            remainder[target] -= &scale * divisor_coefficient;
        }
        // The selected quotient coefficient cancels the leading term by
        // construction. Remove that slot directly instead of materializing and
        // then certifying `(a / b) * b == a`. Each quotient degree is reached
        // only once, so its preallocated zero can likewise be replaced.
        remainder.pop();
        quotient[degree_delta] = scale;
        remainder = trim_polynomial(remainder, policy).ok_or(SturmError::Undecided)?;
    }
    // The highest assigned quotient coefficient is a product of two values
    // already certified nonzero above, so the preallocated vector is canonical
    // without asking the scalar layer to prove that product again.
    Ok((quotient, remainder))
}

/// One polynomial divisor whose leading degree and reciprocal have already
/// been certified for repeated quotient-ring reductions.
pub(crate) struct CertifiedPolynomialDivisor {
    /// Trimmed low-to-high coefficients with a certified nonzero final term.
    coefficients: Vec<Real>,
    /// Reciprocal reused for each elimination of a high power.
    leading_inverse: Real,
}

impl CertifiedPolynomialDivisor {
    /// Certify the nonconstant degree and reciprocal without using an
    /// approximate sign. Distinguish a constant after trimming from an
    /// unresolved leading term and a refused copy of the modulus.
    pub(crate) fn new(
        divisor: &[Real],
        policy: PredicatePolicy,
    ) -> Result<Self, UncertaintyReason> {
        if divisor.len() < 2 {
            return Err(UncertaintyReason::Unsupported);
        }
        let policy = policy.certified_only();
        let row = copy_row(divisor).map_err(|_| UncertaintyReason::StorageUnavailable)?;
        let coefficients = trim_polynomial(row, policy).ok_or(UncertaintyReason::RealSign)?;
        if coefficients.len() <= 1 {
            return Err(UncertaintyReason::Unsupported);
        }
        let leading_inverse = reciprocal_real(&coefficients[coefficients.len() - 1], policy)
            .value()
            .ok_or(UncertaintyReason::RealSign)?
            .map_err(UncertaintyReason::from_real_division)?;
        Ok(Self {
            coefficients,
            leading_inverse,
        })
    }

    /// Returns the certified divisor degree.
    pub(crate) fn degree(&self) -> usize {
        self.coefficients.len() - 1
    }

    /// Replaces `remainder` by its fixed-degree exact polynomial remainder.
    ///
    /// Quotient-ring tensor reduction does not need a trimmed quotient or
    /// remainder: every power at or above the divisor degree is eliminated by
    /// an exact field operation. Avoiding intermediate zero tests is essential
    /// when coefficients are correlated `Real` expressions whose cancellation
    /// follows from the very divisor relation being applied.
    ///
    /// Preserve the dividend buffer for the next fiber. A row no longer
    /// than the degree needs no padding here. For longer inputs the
    /// degree fits in the original capacity, even when the rational
    /// remainder trims to zero. Refused integer scratch leaves the
    /// dividend unchanged. Scalar payloads may still allocate.
    pub(crate) fn remainder_in_place(
        &self,
        remainder: &mut Vec<Real>,
    ) -> Result<(), TryReserveError> {
        let divisor_degree = self.degree();
        if remainder.len() <= divisor_degree {
            return Ok(());
        }
        if let Some(reduced) = crate::integer_interpolation::rational_polynomial_remainder_modulo(
            remainder,
            &self.coefficients,
        )? {
            remainder.clear();
            remainder.extend(reduced);
            remainder.resize(divisor_degree, Real::zero());
            return Ok(());
        }
        for power in (divisor_degree..remainder.len()).rev() {
            if remainder[power].definitely_zero() {
                continue;
            }
            let scale = &remainder[power] * &self.leading_inverse;
            let target_start = power - divisor_degree;
            for (index, divisor_coefficient) in
                self.coefficients.iter().take(divisor_degree).enumerate()
            {
                let target = target_start + index;
                remainder[target] = remainder[target].clone() - &scale * divisor_coefficient;
            }
        }
        remainder.truncate(divisor_degree);
        Ok(())
    }
}

/// Keep the original isolator and work count alongside the optional replacement and diagnostic.
fn root_refinement_report(
    status: IsolatedRootRefinementStatus,
    original_interval: IsolatedRootInterval,
    refined_interval: Option<IsolatedRootInterval>,
    refinement_steps: usize,
    message: Option<String>,
) -> IsolatedRootRefinementReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return IsolatedRootRefinementReport {
            status: IsolatedRootRefinementStatus::BudgetExhausted,
            original_interval,
            refined_interval: None,
            refinement_steps,
            message: Some(error.to_string()),
        };
    }
    IsolatedRootRefinementReport {
        status,
        original_interval,
        refined_interval,
        refinement_steps,
        message,
    }
}

/// Record a proved point root as a closed singleton and retain the isolator from which it was obtained.
fn exact_root_refinement_report(
    original_interval: &IsolatedRootInterval,
    root: Real,
    refinement_steps: usize,
) -> IsolatedRootRefinementReport {
    root_refinement_report(
        IsolatedRootRefinementStatus::ExactRoot,
        original_interval.clone(),
        Some(IsolatedRootInterval {
            lower: root.clone(),
            upper: root.clone(),
            exact_root: Some(root),
            distinct_root_count: 1,
        }),
        refinement_steps,
        None,
    )
}

/// Borrow the prefix ending at the highest coefficient the policy classifies
/// as nonzero. Empty and scalar inputs pass through. A longer zero polynomial
/// keeps its constant term, and an undecided trailing comparison gives `None`.
#[inline]
pub(crate) fn trim_polynomial_slice(
    mut polynomial: &[Real],
    policy: PredicatePolicy,
) -> Option<&[Real]> {
    while polynomial.len() > 1 {
        let trailing = polynomial.last()?;
        if let Some(trailing) = trailing.exact_rational_ref() {
            if trailing.is_zero() {
                polynomial = &polynomial[..polynomial.len() - 1];
                continue;
            }
            break;
        }
        match compare_reals(trailing, &Real::zero(), policy).value()? {
            Ordering::Equal => polynomial = &polynomial[..polynomial.len() - 1],
            Ordering::Less | Ordering::Greater => break,
        }
    }
    Some(polynomial)
}

/// Tests a polynomial after `trim_polynomial` has already certified its final
/// stored coefficient. A canonical vector with more than one coefficient is
/// therefore nonzero; only the scalar constant case still needs a predicate.
fn trimmed_polynomial_is_zero(polynomial: &[Real], policy: PredicatePolicy) -> Option<bool> {
    if polynomial.len() > 1 {
        return Some(false);
    }
    let coefficient = polynomial.first()?;
    Some(compare_reals(coefficient, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Monic-normalizes a polynomial whose producing kernel has already
/// returned canonical coefficient storage. The root set is preserved;
/// callers needing the polynomial's sign must restore its leading sign.
/// Reuse the input allocation, including for the canonical scalar zero.
pub(crate) fn monic_normalize(
    mut polynomial: Vec<Real>,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let policy = policy.certified_only();
    if polynomial.len() == 1 {
        polynomial[0] = if trimmed_polynomial_is_zero(&polynomial, policy)? {
            Real::zero()
        } else {
            Real::one()
        };
    } else {
        let (leading, lower) = polynomial.split_last_mut()?;
        let inverse = reciprocal_real(leading, policy).value()?.ok()?;
        for coefficient in lower {
            *coefficient = &*coefficient * &inverse;
        }
        // The certified nonzero leading term normalizes to one exactly.
        *leading = Real::one();
    }
    Some(polynomial)
}

/// Count consecutive zero coefficients starting at power zero. A count equal to the storage length
/// identifies the zero polynomial. An unresolved sign declines the count.
fn leading_zero_multiplicity(polynomial: &[Real], policy: PredicatePolicy) -> Option<usize> {
    let mut multiplicity = 0;
    for coefficient in polynomial {
        match compare_reals(coefficient, &Real::zero(), policy).value()? {
            Ordering::Equal => multiplicity += 1,
            Ordering::Less | Ordering::Greater => return Some(multiplicity),
        }
    }
    Some(multiplicity)
}

/// Count successive sign changes across nonzero coefficients in storage order.
fn sign_variations_for_coefficients(
    coefficients: &[Real],
    policy: PredicatePolicy,
) -> Option<usize> {
    let mut previous = None;
    let mut variations = 0;
    for coefficient in coefficients.iter().rev() {
        let sign = compare_reals(coefficient, &Real::zero(), policy).value()?;
        if sign == Ordering::Equal {
            continue;
        }
        if let Some(previous) = previous
            && previous != sign
        {
            variations += 1;
        }
        previous = Some(sign);
    }
    Some(variations)
}

/// Compose the power polynomial with the affine interval chart and convert to Bernstein controls
/// with their original magnitudes. Reserve both complete rows before
/// filling each one. Distinguish a refused row from a scalar operation
/// that cannot decide the bound.
fn power_to_bernstein_on_interval(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Result<Vec<Real>, SturmError> {
    let leading = polynomial
        .last()
        .ok_or(SturmError::EmptyPolynomial)?
        .clone();
    let degree = polynomial.len().saturating_sub(1);
    let width = upper.clone() - lower.clone();
    // Horner composition by `lower + width*x` performs the affine power-basis
    // change in quadratic time without materializing large binomial integers.
    let mut shifted_power = reserved_row(polynomial.len())?;
    shifted_power.push(leading);
    for coefficient in polynomial[..degree].iter().rev() {
        let old_len = shifted_power.len();
        shifted_power.push(Real::zero());
        for power in (1..=old_len).rev() {
            shifted_power[power] =
                shifted_power[power].clone() * lower + shifted_power[power - 1].clone() * &width;
        }
        shifted_power[0] = shifted_power[0].clone() * lower + coefficient;
    }

    let mut bernstein = reserved_row(polynomial.len())?;
    bernstein.resize(polynomial.len(), Real::zero());
    for (i, target) in bernstein.iter_mut().enumerate().take(degree + 1) {
        let mut value = Real::zero();
        let mut ratio = Real::one();
        for (j, coefficient) in shifted_power.iter().enumerate().take(i + 1) {
            value += coefficient * &ratio;
            if j != i {
                let numerator =
                    Real::from(u64::try_from(i - j).map_err(|_| SturmError::Undecided)?);
                let denominator =
                    Real::from(u64::try_from(degree - j).map_err(|_| SturmError::Undecided)?);
                ratio = ((ratio * numerator) / denominator).map_err(|_| SturmError::Undecided)?;
            }
        }
        *target = value;
    }
    Ok(bernstein)
}

/// Evidence for one restricted polynomial before deciding whether to bisect it.
struct BernsteinSubdivisionNode {
    /// Left parameter endpoint.
    lower: Real,
    /// Right parameter endpoint.
    upper: Real,
    /// Controls of the polynomial restricted to this node.
    coefficients: BernsteinControls,
    /// Sign-variation upper bound for interior roots counted with multiplicity.
    variation_bound: usize,
    /// Whether the first control certifies a zero at the left endpoint.
    root_at_lower: bool,
    /// Whether the last control certifies a zero at the right endpoint.
    root_at_upper: bool,
}

/// Controls used for subdivision, where a shared positive factor preserves endpoint zeros and signs.
enum BernsteinControls {
    /// Controls in the exact scalar field.
    Real(
        /// Coefficients in Bernstein index order.
        Vec<Real>,
    ),
    /// Rational controls with a common denominator cleared.
    Integer(
        /// Integer coefficients sharing one positive scale.
        Vec<BigInt>,
    ),
}

impl BernsteinControls {
    /// Bisect the controls, clearing rational denominators for repeated or higher-degree splits.
    /// A missing tableau or failed scalar division leaves the split undecided.
    /// Propagate allocation errors even when a real fallback would be possible.
    fn split_midpoint(self, depth: usize) -> Result<Option<(Self, Self)>, TryReserveError> {
        let integers = match self {
            Self::Real(coefficients) => {
                // A quadratic often finishes after one cheap split.
                let integers = if depth != 0 || coefficients.len() > 3 {
                    rational_integer_row(&coefficients)?
                } else {
                    None
                };
                let Some(integers) = integers else {
                    return Ok(midpoint_subdivide_bernstein(coefficients)?
                        .map(|(left, right)| (Self::Real(left), Self::Real(right))));
                };
                integers
            }
            Self::Integer(coefficients) => coefficients,
        };
        Ok(midpoint_subdivide_integer_bernstein(integers)?
            .map(|(left, right)| (Self::Integer(left), Self::Integer(right))))
    }

    /// Determine the sign of the left endpoint from the first control.
    fn first_sign(&self, policy: PredicatePolicy) -> Option<Ordering> {
        match self {
            Self::Real(coefficients) => {
                compare_reals(coefficients.first()?, &Real::zero(), policy).value()
            }
            Self::Integer(coefficients) => Some(coefficients.first()?.cmp(&BigInt::zero())),
        }
    }

    /// Count sign changes across nonzero controls, declining any unresolved scalar sign.
    fn variations(&self, policy: PredicatePolicy) -> Option<usize> {
        match self {
            Self::Real(coefficients) => sign_variations_for_coefficients(coefficients, policy),
            Self::Integer(coefficients) => {
                let mut previous = None;
                let mut variations = 0;
                for coefficient in coefficients {
                    let sign = coefficient.sign();
                    if sign == Sign::NoSign {
                        continue;
                    }
                    if previous.is_some_and(|previous| previous != sign) {
                        variations += 1;
                    }
                    previous = Some(sign);
                }
                Some(variations)
            }
        }
    }
}

/// Two full rows in traversal order, including zero boundary controls.
type BernsteinRows<T> = (Vec<T>, Vec<T>);

/// Split an integer de Casteljau tableau at one half. Both child rows have
/// the same positive scale factor 2^degree relative to ordinary subdivision.
/// Empty input has no children. Reserve both rows before changing the parent.
pub(crate) fn midpoint_subdivide_integer_bernstein(
    mut work: Vec<BigInt>,
) -> Result<Option<BernsteinRows<BigInt>>, TryReserveError> {
    let Some(degree) = work.len().checked_sub(1) else {
        return Ok(None);
    };
    let mut left = reserved_row(work.len())?;
    let mut right = reserved_row(work.len())?;
    right.resize(work.len(), BigInt::zero());
    left.push(&work[0] << degree);
    right[degree] = &work[degree] << degree;

    // At level l, unhalved sums are 2^l times the usual tableau. Scale each
    // emitted boundary by 2^(n-l), giving every child control the SAME
    // positive factor 2^n. Keep one work row instead of the whole tableau.
    for level in 1..=degree {
        for index in 0..=degree - level {
            let (prefix, suffix) = work.split_at_mut(index + 1);
            prefix[index] += &suffix[0];
        }
        left.push(&work[0] << (degree - level));
        right[degree - level] = &work[degree - level] << (degree - level);
    }
    Ok(Some((left, right)))
}

/// Reuse the parent as the de Casteljau work row. The final midpoint
/// belongs to both children. Empty input and a failed division supply
/// no tableau. Refused child storage is a separate error.
fn midpoint_subdivide_bernstein(
    mut work: Vec<Real>,
) -> Result<Option<BernsteinRows<Real>>, TryReserveError> {
    let Some(degree) = work.len().checked_sub(1) else {
        return Ok(None);
    };
    let mut left = reserved_row(work.len())?;
    let mut right = reserved_row(work.len())?;
    right.resize(work.len(), Real::zero());
    left.push(work[0].clone());
    right[degree] = work[degree].clone();

    for level in 1..=degree {
        for index in 0..=degree - level {
            let Ok(value) = (work[index].clone() + work[index + 1].clone()) / Real::from(2) else {
                return Ok(None);
            };
            work[index] = value;
        }
        left.push(work[0].clone());
        right[degree - level] = work[degree - level].clone();
    }
    Ok(Some((left, right)))
}

/// Emit endpoints before leaves and visit each left subtree before its
/// right sibling. Save only deferred right nodes, so a repeated root
/// can reach the caller's depth limit without recursive call frames.
/// An undecided sign preserves the diagnostic prefix. Resource failure
/// invalidates the entire partition at the reporting boundary.
fn subdivide_bernstein_interval(
    mut node: BernsteinSubdivisionNode,
    config: BernsteinSubdivisionConfig,
    intervals: &mut Vec<BernsteinSubdivisionInterval>,
    undecided: &mut Option<String>,
) -> Result<BernsteinSubdivisionStatus, TryReserveError> {
    use BernsteinSubdivisionStatus::{BudgetExhausted, Completed, DepthLimit, Undecided};
    let mut status = Completed;
    let mut pending = Vec::new();
    let mut depth = 0;
    loop {
        if crate::work_budget::check_work().is_err() {
            return Ok(BudgetExhausted);
        }
        let BernsteinSubdivisionNode {
            lower,
            upper,
            coefficients,
            variation_bound,
            root_at_lower,
            root_at_upper,
        } = node;
        if root_at_lower {
            push_unique_bernstein_endpoint(intervals, lower.clone())?;
        }
        if root_at_upper {
            push_unique_bernstein_endpoint(intervals, upper.clone())?;
        }

        let leaf = match variation_bound {
            0 => BernsteinSubdivisionIntervalStatus::Empty,
            1 if !root_at_lower && !root_at_upper => BernsteinSubdivisionIntervalStatus::Isolating,
            _ if depth >= config.max_depth => {
                status = DepthLimit;
                BernsteinSubdivisionIntervalStatus::DepthLimit
            }
            _ => {
                if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                    .is_err()
                {
                    return Ok(BudgetExhausted);
                }
                pending.try_reserve(1)?;
                let Some(midpoint) = ((lower.clone() + upper.clone()) / Real::from(2)).ok() else {
                    *undecided = Some("could not bisect Bernstein interval".to_owned());
                    return Ok(Undecided);
                };
                let Some((left_coefficients, right_coefficients)) =
                    coefficients.split_midpoint(depth)?
                else {
                    *undecided =
                        Some("could not subdivide exact Bernstein coefficients".to_owned());
                    return Ok(Undecided);
                };
                let Some(midpoint_sign) = right_coefficients.first_sign(config.policy) else {
                    *undecided = Some("could not decide Bernstein midpoint sign".to_owned());
                    return Ok(Undecided);
                };
                let midpoint_is_root = midpoint_sign == Ordering::Equal;
                let Some(left_variation) = left_coefficients.variations(config.policy) else {
                    *undecided =
                        Some("could not decide left Bernstein coefficient signs".to_owned());
                    return Ok(Undecided);
                };
                let Some(right_variation) = right_coefficients.variations(config.policy) else {
                    *undecided =
                        Some("could not decide right Bernstein coefficient signs".to_owned());
                    return Ok(Undecided);
                };

                depth += 1;
                node = BernsteinSubdivisionNode {
                    lower,
                    upper: midpoint.clone(),
                    coefficients: left_coefficients,
                    variation_bound: left_variation,
                    root_at_lower,
                    root_at_upper: midpoint_is_root,
                };
                pending.push((
                    BernsteinSubdivisionNode {
                        lower: midpoint,
                        upper,
                        coefficients: right_coefficients,
                        variation_bound: right_variation,
                        root_at_lower: midpoint_is_root,
                        root_at_upper,
                    },
                    depth,
                ));
                continue;
            }
        };
        intervals.try_reserve(1)?;
        intervals.push(BernsteinSubdivisionInterval {
            lower,
            upper,
            exact_root: None,
            variation_bound: Some(variation_bound),
            status: leaf,
        });
        let Some(next) = pending.pop() else {
            return Ok(status);
        };
        (node, depth) = next;
    }
}

/// Emit a point only on its first visit. Duplicate witnesses need no new slot.
fn push_unique_bernstein_endpoint(
    intervals: &mut Vec<BernsteinSubdivisionInterval>,
    root: Real,
) -> Result<(), TryReserveError> {
    if intervals
        .iter()
        .any(|interval| interval.exact_root.as_ref() == Some(&root))
    {
        return Ok(());
    }
    intervals.try_reserve(1)?;
    intervals.push(BernsteinSubdivisionInterval {
        lower: root.clone(),
        upper: root.clone(),
        exact_root: Some(root),
        variation_bound: Some(0),
        status: BernsteinSubdivisionIntervalStatus::EndpointRoot,
    });
    Ok(())
}

/// Assemble the source index, symbol and degree evidence alongside the isolation outcome and its intervals.
fn root_isolation_report(
    constraint_index: usize,
    symbol: Option<SymbolId>,
    degree: Option<usize>,
    status: RootIsolationStatus,
    multiplicity: Option<RootMultiplicityStatus>,
    intervals: Vec<IsolatedRootInterval>,
    message: Option<String>,
) -> UnivariateRootIsolationReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return UnivariateRootIsolationReport {
            constraint_index,
            symbol,
            degree,
            status: RootIsolationStatus::BudgetExhausted,
            multiplicity,
            intervals: Vec::new(),
            message: Some(error.to_string()),
        };
    }
    UnivariateRootIsolationReport {
        constraint_index,
        symbol,
        degree,
        status,
        multiplicity,
        intervals,
        message,
    }
}

#[allow(clippy::too_many_arguments)]
/// Record endpoint incidence and derive parity only when a finite variation bound is available.
fn bernstein_report(
    constraint_index: usize,
    symbol: Option<SymbolId>,
    degree: Option<usize>,
    lower: Real,
    upper: Real,
    status: BernsteinRootCountStatus,
    bernstein_coefficients: Vec<Real>,
    root_at_lower: Option<bool>,
    root_at_upper: Option<bool>,
    variation_bound: Option<usize>,
    message: Option<String>,
) -> BernsteinRootCountReport {
    BernsteinRootCountReport {
        constraint_index,
        symbol,
        degree,
        lower,
        upper,
        status,
        bernstein_coefficients,
        root_count_parity: variation_bound.map(|count| count % 2),
        variation_bound,
        root_at_lower,
        root_at_upper,
        message,
    }
}

#[allow(clippy::too_many_arguments)]
/// Attach a terminal subdivision status and its produced cells to the original row and interval.
fn bernstein_subdivision_report(
    constraint_index: usize,
    symbol: Option<SymbolId>,
    degree: Option<usize>,
    lower: Real,
    upper: Real,
    status: BernsteinSubdivisionStatus,
    intervals: Vec<BernsteinSubdivisionInterval>,
    message: Option<String>,
) -> BernsteinSubdivisionReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return BernsteinSubdivisionReport {
            constraint_index,
            symbol,
            degree,
            lower,
            upper,
            status: BernsteinSubdivisionStatus::BudgetExhausted,
            intervals: Vec::new(),
            message: Some(error.to_string()),
        };
    }
    BernsteinSubdivisionReport {
        constraint_index,
        symbol,
        degree,
        lower,
        upper,
        status,
        intervals,
        message,
    }
}

#[allow(clippy::too_many_arguments)]
/// Derive the positive and negative parities independently from the corresponding available variation bounds.
fn descartes_report(
    constraint_index: usize,
    symbol: Option<SymbolId>,
    degree: Option<usize>,
    status: DescartesRootCountStatus,
    zero_root_multiplicity: Option<usize>,
    positive_variations: Option<usize>,
    negative_variations: Option<usize>,
    message: Option<String>,
) -> DescartesRootCountReport {
    DescartesRootCountReport {
        constraint_index,
        symbol,
        degree,
        status,
        zero_root_multiplicity,
        positive_root_count_parity: positive_variations.map(|count| count % 2),
        positive_variations,
        negative_root_count_parity: negative_variations.map(|count| count % 2),
        negative_variations,
        message,
    }
}

#[cfg(test)]
#[path = "root_isolation_monic_tests.rs"]
mod monic_tests;

/// Independent endpoint, root-count, coefficient and interval-partition controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::context_from_problem;
    use crate::model::Constraint;
    use proptest::prelude::*;

    /// Lift a small integer fixture exactly into the scalar field.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// A bare singleton selects its endpoint only with a valid defining
    /// relation and unit count. Check both vanishing and nonvanishing queries.
    #[test]
    fn owned_root_vanishing_replays_a_bare_singleton() {
        let mut point = IsolatedRootInterval {
            lower: real(2),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        };
        let defining = [real(-4), real(0), real(1)];
        let zero = [real(-2), real(1)];
        let nonzero = [real(-3), real(1)];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            point.distinct_root_count = 1;
            assert_eq!(
                polynomial_vanishes_at_owned_root(&defining, &zero, &point, policy),
                Ok(true)
            );
            assert_eq!(
                polynomial_vanishes_at_owned_root(&defining, &nonzero, &point, policy),
                Ok(false)
            );
            assert_eq!(
                polynomial_vanishes_at_owned_root(&nonzero, &zero, &point, policy),
                Err(SturmError::Undecided)
            );
            point.distinct_root_count = 0;
            assert_eq!(
                polynomial_vanishes_at_owned_root(&defining, &zero, &point, policy),
                Err(SturmError::Undecided)
            );
        }
    }

    /// For (2t−1)², moving from 1/4 to 3/4 removes one variation.
    /// At 1/2 the two original members vanish. Only their right-hand
    /// Taylor signs determine endpoint ownership. Keep every comparison
    /// while avoiding full rational values on the nonconstant rows.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn sturm_scaled_residuals_keep_the_right_hand_signs() {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        let row = [1, -4, 4].map(real);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let chain = UnivariateSturmSequence::from_coefficients(&row, policy).unwrap();
            for (n, expected, comparisons, scaled) in [
                (1, UnivariateSturmPoint::NonRoot(1), 2, 2),
                (2, UnivariateSturmPoint::Root, 5, 3),
                (3, UnivariateSturmPoint::NonRoot(0), 2, 2),
            ] {
                let point = (real(n) / real(4)).unwrap();
                reset();
                let evidence = with_recording(|| chain.evaluate_at(&point, policy));
                let trace = take_trace();
                assert_eq!(evidence, Ok(expected));
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
                assert_eq!(
                    trace.path_count("real", "polynomial", "word-horner-numerator"),
                    scaled
                );
            }
        }
    }

    /// Compare half-open counts, terminal GCDs and point classifications for scaled repeated-root relations.
    #[test]
    fn sturm_counts_repeated_roots_at_owned_partition_boundaries() {
        let alpha = real(2).sqrt().unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for scale in [real(1), real(-3), alpha.clone(), -alpha.clone()] {
                for (coefficients, gcd) in [
                    (vec![1, 0, -2, 0, 1], vec![-1, 0, 1]), // (x²-1)²
                    (vec![-1, -2, 0, 2, 1], vec![1, 2, 1]), // (x+1)³(x-1)
                ] {
                    let polynomial = coefficients
                        .into_iter()
                        .map(|coefficient| real(coefficient) * &scale)
                        .collect::<Vec<_>>();
                    let sturm =
                        UnivariateSturmSequence::from_coefficients(&polynomial, policy).unwrap();
                    for lower in -2..=1 {
                        for upper in lower + 1..=2 {
                            let expected = [-1, 1]
                                .into_iter()
                                .filter(|root| lower < *root && *root <= upper)
                                .count();
                            assert_eq!(
                                sturm.root_count(&real(lower), &real(upper), policy),
                                Ok(expected),
                                "distinct roots in ({lower},{upper}] must own repeated endpoints",
                            );
                        }
                    }
                    // Root counting must not erase the original GCD evidence
                    // used by callers to recognize repeated factors.
                    let terminal = sturm.terminal_polynomial();
                    assert_eq!(terminal.len(), gcd.len());
                    for (coefficient, expected) in terminal.iter().zip(gcd) {
                        let residual = coefficient - real(expected) * terminal.last().unwrap();
                        assert_eq!(
                            compare_reals(&residual, &real(0), policy).value(),
                            Some(Ordering::Equal)
                        );
                    }
                    for root in [-1, 1] {
                        assert_eq!(
                            sturm.evaluate_at(&real(root), policy),
                            Ok(UnivariateSturmPoint::Root)
                        );
                    }
                }
            }
        }
    }

    /// Isolation retains an explicit zero for a constant derivative and
    /// all dense slots when the original row has positive stored degree.
    #[test]
    fn derivative_row_preserves_isolation_zero() {
        for p in [vec![], vec![real(7)]] {
            assert_eq!(super::derivative_row(&p).unwrap(), vec![real(0)]);
        }
        assert_eq!(
            super::derivative_row(&[real(2), real(0), real(0)]).unwrap(),
            vec![real(0), real(0)]
        );
    }

    /// A certified nonzero constant has one chain member, zero variations and zero roots.
    #[test]
    fn nonzero_constant_sturm_chains_need_no_derivative() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for constant in [
                Real::pi(),
                -Real::pi(),
                real(2).sqrt().unwrap(),
                -real(2).sqrt().unwrap(),
                real(5),
                real(-5),
            ] {
                for padding in 0..=2 {
                    let mut polynomial = vec![constant.clone()];
                    polynomial.resize(padding + 1, Real::zero());
                    let sequence = UnivariateSturmSequence::from_coefficients(&polynomial, policy)
                        .expect("a certified nonzero constant owns an exact one-row Sturm chain");
                    assert_eq!(sequence.terminal_polynomial().len(), 1);
                    for point in [real(-1), Real::zero(), Real::pi()] {
                        assert_eq!(
                            sequence.evaluate_at(&point, policy),
                            Ok(UnivariateSturmPoint::NonRoot(0))
                        );
                    }
                    assert_eq!(sequence.root_count(&real(-1), &real(1), policy), Ok(0));
                }
            }
            assert_eq!(
                UnivariateSturmSequence::from_coefficients(&[], policy),
                Err(SturmError::EmptyPolynomial)
            );
            assert_eq!(
                UnivariateSturmSequence::from_coefficients(&[Real::zero(), Real::zero()], policy),
                Err(SturmError::ZeroPolynomial)
            );
        }
    }

    /// Exercise integer exponent selection on a polynomial with the coefficient −2³⁰⁰.
    #[test]
    fn dyadic_fujiwara_bound_is_exact_and_tightens_large_middle_coefficients() {
        let huge = BigInt::one() << 300_usize;
        let polynomial = vec![
            Real::one(),
            Real::from(HyperRational::from_bigint(-huge)),
            Real::zero(),
            Real::one(),
        ];
        assert_eq!(
            power_of_two_fujiwara_bound(&polynomial),
            Some(Real::from(HyperRational::from_bigint(
                BigInt::one() << 152_usize
            )))
        );

        let rational_polynomial = vec![
            Real::from(HyperRational::fraction(1, 3).expect("nonzero denominator")),
            Real::zero(),
            Real::from(HyperRational::fraction(1, 5).expect("nonzero denominator")),
        ];
        assert_eq!(
            power_of_two_fujiwara_bound(&rational_polynomial),
            Some(real(4))
        );
    }

    proptest! {
        /// Check every planted integer root against the computed dyadic extent.
        #[test]
        fn dyadic_fujiwara_bound_contains_generated_rational_roots(
            roots in prop::collection::vec(-64_i16..=64, 1..=6),
            scale in 1_i16..=16,
        ) {
            let mut polynomial = vec![real(i64::from(scale))];
            for root in &roots {
                let root = real(i64::from(*root));
                let mut next = vec![Real::zero(); polynomial.len() + 1];
                for (index, coefficient) in polynomial.iter().enumerate() {
                    next[index] = next[index].clone() - coefficient.clone() * root.clone();
                    next[index + 1] = next[index + 1].clone() + coefficient.clone();
                }
                polynomial = next;
            }

            let bound = power_of_two_fujiwara_bound(&polynomial)
                .expect("generated integer polynomial has a bound");
            for root in roots {
                prop_assert!(real(i64::from(root)).abs() < bound);
            }
        }
    }

    /// A known divisor degree permits reduction without deciding an unrelated correlated scalar zero.
    #[test]
    fn fixed_degree_remainder_does_not_predicate_on_unresolved_correlated_coefficients() {
        let sqrt_two = real(2).sqrt().expect("positive square root");
        let sqrt_three = real(3).sqrt().expect("positive square root");
        let sum = &sqrt_two + &sqrt_three;
        let radical_zero =
            &sum * &sum - (real(5) + real(2) * real(6).sqrt().expect("positive square root"));
        assert!(!radical_zero.definitely_zero());

        let modulus = [real(-2), Real::zero(), Real::one()];
        let radical_dividend = vec![Real::zero(), Real::zero(), radical_zero, Real::one()];
        let (quotient, remainder) =
            divide_for_proof(radical_dividend, &modulus, PredicatePolicy::STRICT)
                .expect("bounded algebraic separation now certifies the radical identity");
        assert_eq!(quotient, vec![Real::zero(), Real::one()]);
        assert_eq!(remainder, vec![Real::zero(), real(2)]);

        // Keep the fixed-degree contract covered by an exact identity outside
        // the bounded algebraic certificate surface. Generic trimming cannot
        // classify this coefficient, while quotient-ring reduction must not
        // ask for its sign.
        let sine = real(1).sin();
        let cosine = real(1).cos();
        let unresolved_zero = &sine * &sine + &cosine * &cosine - real(1);
        assert!(!unresolved_zero.definitely_zero());
        let dividend = vec![Real::zero(), Real::zero(), unresolved_zero, Real::one()];
        assert_eq!(
            divide_for_proof(dividend.clone(), &modulus, PredicatePolicy::STRICT),
            Err(SturmError::Undecided),
            "generic division should expose the unresolved leading cancellation"
        );
        let divisor = CertifiedPolynomialDivisor::new(&modulus, PredicatePolicy::STRICT)
            .expect("the quadratic modulus is certified once");
        let mut remainder = dividend;
        divisor.remainder_in_place(&mut remainder).unwrap();
        assert_eq!(remainder.len(), 2);
        assert_eq!(remainder[1], real(2));
    }

    /// Check factor removal for both integer and exact-real coefficient domains.
    #[test]
    fn square_free_part_preserves_rational_and_exact_real_gcd_paths() {
        assert_eq!(
            square_free_part(
                vec![Real::one(), real(-2), Real::one()],
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            vec![real(-1), Real::one()]
        );

        let sqrt_two = real(2).sqrt().expect("positive square root");
        let square_free = square_free_part(
            vec![real(2), real(-2) * &sqrt_two, Real::one()],
            PredicatePolicy::STRICT,
        )
        .expect("the exact-real repeated quadratic has a square-free part");
        assert_eq!(square_free.len(), 2);
        assert_eq!(
            compare_reals(&square_free[0], &(-sqrt_two), PredicatePolicy::STRICT).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(square_free[1], Real::one());
    }

    proptest! {
        /// Reconstruct generated dividend products and compare the quotient and remainder.
        #[test]
        fn polynomial_division_recovers_generated_exact_products(
            divisor in prop::collection::vec(-5_i16..=5, 1..=8),
            quotient in prop::collection::vec(-5_i16..=5, 1..=8),
            divisor_padding in 0_usize..=3,
            dividend_padding in 0_usize..=3,
        ) {
            prop_assume!(divisor.last().is_some_and(|coefficient| *coefficient != 0));
            prop_assume!(quotient.last().is_some_and(|coefficient| *coefficient != 0));
            let mut divisor = divisor
                .into_iter()
                .map(|coefficient| real(i64::from(coefficient)))
                .collect::<Vec<_>>();
            let expected = quotient
                .into_iter()
                .map(|coefficient| real(i64::from(coefficient)))
                .collect::<Vec<_>>();
            let mut dividend = vec![Real::zero(); divisor.len() + expected.len() - 1];
            for (left_power, left) in divisor.iter().enumerate() {
                for (right_power, right) in expected.iter().enumerate() {
                    dividend[left_power + right_power] += left * right;
                }
            }
            dividend.extend((0..dividend_padding).map(|_| Real::zero()));
            divisor.extend((0..divisor_padding).map(|_| Real::zero()));

            let (borrowed, borrowed_remainder) = polynomial_div_rem_borrowed_divisor(
                dividend.clone(),
                &divisor,
                PredicatePolicy::STRICT,
            )
            .expect("borrowed generated exact product is divisible");
            prop_assert_eq!(borrowed, expected.clone());
            prop_assert_eq!(borrowed_remainder, vec![Real::zero()]);

            let (owned, remainder) = divide_for_proof(
                dividend,
                &divisor,
                PredicatePolicy::STRICT,
            )
            .expect("owned generated exact product is divisible");
            prop_assert_eq!(owned, expected);
            prop_assert_eq!(remainder, vec![Real::zero()]);
        }
    }

    /// A degree-80 polynomial with a known interior root exercises binomial factors beyond u64.
    #[test]
    fn fraction_free_bernstein_exceeds_machine_binomial_range_exactly() {
        // (x - 1/2)(x + 1)^79 has exactly one root in (2/5, 3/5). Degree 80
        // makes its central binomial coefficient larger than u64, exercising
        // the fraction-free falling-factorial basis conversion directly.
        let mut repeated_factor = vec![Real::one()];
        for _ in 0..79 {
            let mut next = vec![Real::zero(); repeated_factor.len() + 1];
            for (index, coefficient) in repeated_factor.iter().enumerate() {
                next[index] += coefficient.clone();
                next[index + 1] += coefficient.clone();
            }
            repeated_factor = next;
        }
        let half = (real(1) / real(2)).unwrap();
        let mut polynomial = vec![Real::zero(); repeated_factor.len() + 1];
        for (index, coefficient) in repeated_factor.iter().enumerate() {
            polynomial[index] -= half.clone() * coefficient.clone();
            polynomial[index + 1] += coefficient.clone();
        }

        assert_eq!(
            exact_rational_polynomial_interval_bernstein_variations(
                &polynomial,
                &(real(2) / real(5)).unwrap(),
                &(real(3) / real(5)).unwrap(),
            ),
            Ok(Some(1))
        );
    }

    /// Three control sign changes still allow a single root of a strictly increasing cubic.
    #[test]
    fn open_interval_one_root_falls_back_after_inconclusive_bernstein_bound() {
        // In Bernstein form on [0, 1], this cubic has controls
        // [-2, 1, -1, 2], hence three sign variations. Its derivative
        // 30*x^2 - 30*x + 9 is strictly positive (negative discriminant), so
        // x = 1/2 is nevertheless its only real root. Bernstein variation
        // three is an upper bound of matching parity, not a proof that the
        // open interval contains something other than one distinct root.
        let polynomial = [real(-2), real(9), real(-15), real(10)];
        assert_eq!(
            exact_rational_polynomial_interval_bernstein_variations(
                &polynomial,
                &Real::zero(),
                &Real::one(),
            ),
            Ok(Some(3))
        );
        let square_free = square_free_part(polynomial.to_vec(), PredicatePolicy::STRICT)
            .expect("the cubic is square-free");
        let sturm =
            UnivariateSturmSequence::from_coefficients(&square_free, PredicatePolicy::STRICT)
                .expect("the exact cubic has a Sturm sequence");
        assert_eq!(
            sturm.root_count(&Real::zero(), &Real::one(), PredicatePolicy::STRICT,),
            Ok(1)
        );
        assert_eq!(
            sturm.evaluate_at(&(real(1) / real(2)).unwrap(), PredicatePolicy::STRICT,),
            Ok(UnivariateSturmPoint::Root)
        );
        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                &polynomial,
                &Real::zero(),
                &Real::one(),
                PredicatePolicy::STRICT,
            ),
            Some(true)
        );
    }

    /// Check distinct-root decisions for quadratic controls with multiple variations.
    #[test]
    fn quadratic_multiple_bernstein_variation_distinguishes_repeated_root() {
        let cases = [
            // (2*x - 1)^2: one repeated interior root.
            ([real(1), real(-4), real(4)], true),
            // (4*x - 1)(4*x - 3): two distinct interior roots.
            ([real(3), real(-16), real(16)], false),
            // 20*x^2 - 20*x + 7: variation two but negative discriminant.
            ([real(7), real(-20), real(20)], false),
        ];
        for (polynomial, expected) in cases {
            assert_eq!(
                exact_rational_polynomial_interval_bernstein_variations(
                    &polynomial,
                    &Real::zero(),
                    &Real::one(),
                ),
                Ok(Some(2))
            );
            assert_eq!(
                polynomial_has_one_distinct_root_in_open_interval(
                    &polynomial,
                    &Real::zero(),
                    &Real::one(),
                    PredicatePolicy::STRICT,
                ),
                Some(expected)
            );
        }
    }

    /// Separate the interior-root census from zeros on either end of the open interval.
    #[test]
    fn open_interval_one_root_excludes_endpoint_roots_without_discarding_interior_roots() {
        let cases = [
            // x(2x - 1): lower endpoint plus one interior root.
            vec![Real::zero(), real(-1), real(2)],
            // (x - 1)(2x - 1): upper endpoint plus one interior root.
            vec![Real::one(), real(-3), real(2)],
            // x(x - 1)(2x - 1): both endpoints plus one interior root.
            vec![Real::zero(), Real::one(), real(-3), real(2)],
        ];
        for polynomial in cases {
            assert_eq!(
                polynomial_has_one_distinct_root_in_open_interval(
                    &polynomial,
                    &Real::zero(),
                    &Real::one(),
                    PredicatePolicy::STRICT,
                ),
                Some(true)
            );
        }

        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                &[Real::zero(), Real::one()],
                &Real::zero(),
                &Real::one(),
                PredicatePolicy::STRICT,
            ),
            Some(false),
            "an endpoint root alone is not an open-interval root"
        );
    }

    /// Exercise closed point images and ownership of each boundary in a transported enclosure.
    #[test]
    fn algebraic_image_admission_preserves_enclosure_endpoints_and_exact_points() {
        let source_polynomial = [real(-1), Real::one()];
        let source_interval = IsolatedRootInterval {
            lower: Real::zero(),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        };
        let candidate = AlgebraicImageEnclosure {
            lower: Real::zero(),
            upper: Real::one(),
            lower_included: false,
            upper_included: true,
        };
        let lower_endpoint_and_interior = [Real::zero(), real(-1), real(2)];
        let accepted = certify_algebraic_image_interval(
            &source_polynomial,
            &source_interval,
            &lower_endpoint_and_interior,
            |_| Ok(Some(candidate.clone())),
        )
        .expect("the excluded lower root does not add an owned root");
        assert_eq!(accepted.distinct_root_count, 1);
        let closed = AlgebraicImageEnclosure {
            lower_included: true,
            ..candidate.clone()
        };
        assert!(
            certify_algebraic_image_interval(
                &source_polynomial,
                &source_interval,
                &lower_endpoint_and_interior,
                |_| Ok(Some(closed.clone())),
            )
            .is_err_and(|error| error == SturmError::Undecided),
            "a closed enclosure must count the lower root too"
        );
        let half = Real::average_pair(&Real::zero(), &Real::one());
        let reversed = AlgebraicImageEnclosure {
            lower: Real::zero(),
            upper: half.clone(),
            lower_included: true,
            upper_included: false,
        };
        let exact = certify_algebraic_image_interval(
            &source_polynomial,
            &source_interval,
            &lower_endpoint_and_interior,
            |_| Ok(Some(reversed.clone())),
        )
        .unwrap();
        assert_eq!(exact.exact_root, Some(Real::zero()));
        assert_eq!(exact.lower, exact.upper);

        let upper_endpoint_and_interior = [Real::one(), real(-3), real(2)];
        assert!(
            certify_algebraic_image_interval(
                &source_polynomial,
                &source_interval,
                &upper_endpoint_and_interior,
                |_| Ok(Some(candidate.clone())),
            )
            .is_err_and(|error| error == SturmError::Undecided),
            "the included upper endpoint makes the enclosure nonunit"
        );
        let exact = certify_algebraic_image_interval(
            &source_polynomial,
            &source_interval,
            &upper_endpoint_and_interior,
            |source| {
                Ok(Some(if source.exact_root.is_some() {
                    AlgebraicImageEnclosure::point(half.clone())
                } else {
                    AlgebraicImageEnclosure {
                        upper_included: false,
                        ..candidate.clone()
                    }
                }))
            },
        )
        .unwrap();
        assert_eq!(
            exact.exact_root,
            Some(half.clone()),
            "an excluded upper root must not become included in the stored isolator"
        );
        for value in [real(2), Real::average_pair(&Real::zero(), &half)] {
            assert!(
                certify_algebraic_image_interval(
                    &source_polynomial,
                    &source_interval,
                    &[real(-1), real(2)],
                    |_| Ok(Some(AlgebraicImageEnclosure::point(value.clone()))),
                )
                .is_err_and(|error| error == SturmError::Undecided),
                "an exact point must annihilate the image polynomial"
            );
        }
        assert!(
            certify_algebraic_image_interval(
                &source_polynomial,
                &source_interval,
                &[Real::zero()],
                |_| Ok(Some(AlgebraicImageEnclosure::point(half.clone()))),
            )
            .is_err_and(|error| error == SturmError::Undecided),
            "a point cannot turn the zero polynomial into an isolated root"
        );
        assert!(
            certify_algebraic_image_interval(
                &source_polynomial,
                &source_interval,
                &[real(-1), real(2)],
                |_| Ok(Some(AlgebraicImageEnclosure {
                    lower_included: false,
                    ..AlgebraicImageEnclosure::point(half.clone())
                })),
            )
            .is_err_and(|error| error == SturmError::Undecided),
            "a singleton missing either endpoint is empty"
        );
    }

    /// Every point of a nonempty open interval annihilates the zero polynomial.
    /// Assigning either endpoint to a neighboring cell cannot yield an isolated root.
    #[test]
    fn zero_polynomial_has_no_unique_root_under_any_endpoint_ownership() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for length in 1..=4 {
                let coefficients = vec![Real::zero(); length];
                for lower in [false, true] {
                    for upper in [false, true] {
                        assert_eq!(
                            polynomial_has_one_distinct_root_with_ownership(
                                &coefficients,
                                &real(0),
                                &real(1),
                                policy,
                                lower,
                                upper,
                            ),
                            Some(false),
                            "length {length}, endpoint ownership ({lower}, {upper})"
                        );
                    }
                }
            }
        }
    }

    /// Compare endpoint contributions under open, closed and half-open ownership.
    #[test]
    fn distinct_root_counts_include_each_owned_endpoint_once() {
        for (coefficients, lower_root, upper_root, interior) in [
            (vec![real(0), real(1)], true, false, 0),
            (vec![real(-1), real(1)], false, true, 0),
            (vec![real(0), real(-1), real(1)], true, true, 0),
            (vec![real(0), real(1), real(-3), real(2)], true, true, 1),
            (
                vec![real(0), real(0), real(1), real(-2), real(1)],
                true,
                true,
                0,
            ),
            (vec![real(1), real(-4), real(4)], false, false, 1),
        ] {
            for lower_included in [false, true] {
                for upper_included in [false, true] {
                    let count = interior
                        + usize::from(lower_included && lower_root)
                        + usize::from(upper_included && upper_root);
                    assert_eq!(
                        polynomial_has_one_distinct_root_with_ownership(
                            &coefficients,
                            &Real::zero(),
                            &Real::one(),
                            PredicatePolicy::STRICT,
                            lower_included,
                            upper_included,
                        ),
                        Some(count == 1)
                    );
                }
            }
        }
    }

    /// Exercise exact-real endpoint and coefficient decisions, including inconclusive signs.
    #[test]
    fn interval_presence_helpers_preserve_exact_real_and_undecided_boundaries() {
        let sqrt_two = real(2).sqrt().expect("positive exact square root");
        let linear = vec![-sqrt_two.clone(), Real::one()];
        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                &linear,
                &Real::one(),
                &real(2),
                PredicatePolicy::STRICT,
            ),
            Some(true)
        );
        assert_eq!(
            polynomial_has_no_distinct_root_in_closed_interval(
                &linear,
                &Real::zero(),
                &Real::one(),
                PredicatePolicy::STRICT,
            ),
            Ok(true)
        );
        let repeated = vec![real(2), real(-2) * &sqrt_two, Real::one()];
        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                &repeated,
                &Real::one(),
                &real(2),
                PredicatePolicy::STRICT,
            ),
            Some(true)
        );

        let sine = Real::one().sin();
        let cosine = Real::one().cos();
        let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
        assert_eq!(
            polynomial_has_one_distinct_root_in_open_interval(
                core::slice::from_ref(&unresolved_zero),
                &real(-1),
                &Real::one(),
                PredicatePolicy::STRICT,
            ),
            None
        );
        assert_eq!(
            polynomial_has_no_distinct_root_in_closed_interval(
                core::slice::from_ref(&unresolved_zero),
                &Real::zero(),
                &Real::zero(),
                PredicatePolicy::STRICT,
            ),
            Err(SturmError::Undecided)
        );
    }

    proptest! {
        /// Compare interval presence predicates against generated sets of planted distinct roots.
        #[test]
        fn generated_interval_presence_helpers_match_distinct_root_sets(
            roots in prop::collection::vec(-5_i8..=5, 1..=7),
            first_bound in -6_i8..=6,
            second_bound in -6_i8..=6,
            denominator in 1_u8..=5,
        ) {
            let mut polynomial = vec![Real::one()];
            for root in &roots {
                let root = Real::from(
                    HyperRational::fraction(i64::from(*root), u64::from(denominator))
                        .expect("generated denominator is positive"),
                );
                let mut next = vec![Real::zero(); polynomial.len() + 1];
                for (index, coefficient) in polynomial.iter().enumerate() {
                    next[index] -= coefficient * &root;
                    next[index + 1] += coefficient;
                }
                polynomial = next;
            }
            let mut distinct_roots = roots;
            distinct_roots.sort_unstable();
            distinct_roots.dedup();
            let (lower, upper) = if first_bound <= second_bound {
                (first_bound, second_bound)
            } else {
                (second_bound, first_bound)
            };
            let expected_open = lower < upper
                && distinct_roots
                    .iter()
                    .filter(|root| lower < **root && **root < upper)
                    .count()
                    == 1;
            let expected_half_open = lower < upper
                && distinct_roots
                    .iter()
                    .filter(|root| lower < **root && **root <= upper)
                    .count()
                    == 1;
            let expected_closed_empty = distinct_roots
                .iter()
                .all(|root| *root < lower || upper < *root);
            let lower = Real::from(
                HyperRational::fraction(i64::from(lower), u64::from(denominator))
                    .expect("generated denominator is positive"),
            );
            let upper = Real::from(
                HyperRational::fraction(i64::from(upper), u64::from(denominator))
                    .expect("generated denominator is positive"),
            );

            prop_assert_eq!(
                polynomial_has_one_distinct_root_in_open_interval(
                    &polynomial,
                    &lower,
                    &upper,
                    PredicatePolicy::STRICT,
                ),
                Some(expected_open)
            );
            prop_assert_eq!(
                polynomial_has_one_distinct_root_with_ownership(
                    &polynomial,
                    &lower,
                    &upper,
                    PredicatePolicy::STRICT,
                    false, true,
                ),
                Some(expected_half_open)
            );
            prop_assert_eq!(
                polynomial_has_no_distinct_root_in_closed_interval(
                    &polynomial,
                    &lower,
                    &upper,
                    PredicatePolicy::STRICT,
                ),
                Ok(expected_closed_empty)
            );
        }
    }

    /// Check isolation and multiplicity outcomes against factored rational equations.
    #[test]
    fn sturm_isolates_distinct_repeated_and_no_real_roots() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "three roots",
            x.clone().powi(3) - Expr::int(6) * x.clone().powi(2) + Expr::int(11) * x.clone()
                - Expr::int(6),
        ));
        problem.add_constraint(Constraint::equality(
            "repeated root",
            (x.clone() - Expr::int(2)).powi(2) * (x.clone() + Expr::int(1)),
        ));
        problem.add_constraint(Constraint::equality(
            "no real roots",
            x.powi(2) + Expr::int(1),
        ));

        let reports = isolate_univariate_polynomial_roots(
            &problem.analyze(),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].status, RootIsolationStatus::Isolated);
        assert_eq!(reports[0].intervals.len(), 3);
        assert_eq!(
            reports[0]
                .intervals
                .iter()
                .filter_map(|interval| interval.exact_root.clone())
                .collect::<Vec<_>>(),
            vec![real(1), real(2), real(3)]
        );
        assert!(
            reports[0]
                .intervals
                .windows(2)
                .all(|pair| pair[0].upper < pair[1].lower)
        );
        assert_eq!(
            reports[0].multiplicity,
            Some(RootMultiplicityStatus::SquareFree)
        );
        assert_eq!(reports[1].status, RootIsolationStatus::MultipleRoot);
        assert_eq!(
            reports[1].multiplicity,
            Some(RootMultiplicityStatus::RepeatedRootsDetected { gcd_degree: 1 })
        );
        assert_eq!(reports[1].intervals.len(), 2);
        assert_eq!(reports[2].status, RootIsolationStatus::NoRealRoots);
        assert!(reports[2].intervals.is_empty());
    }

    /// Ensure an equality depending on two variables retains its unsupported-row outcome.
    #[test]
    fn sturm_rejects_multivariate_rows_explicitly() {
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_variable("y", real(0));
        problem.add_constraint(Constraint::equality("xy", x * y));

        let reports = isolate_univariate_polynomial_roots(
            &problem.analyze(),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(reports.len(), 1);
        assert_eq!(
            reports[0].status,
            RootIsolationStatus::UnsupportedCoefficient
        );
        assert!(reports[0].message.is_some());
    }

    /// A witness for x=0 satisfies that equality. A second active row may
    /// lack a sign proof or fail evaluation. Neither proves a violation.
    #[test]
    fn isolated_candidate_replay_requires_a_proved_violation_for_rejection() {
        for (extra, unknown, failed) in [
            (Expr::real(crate::test_support::terminal_zero()), 1, 0),
            (Expr::int(-1).sqrt(), 0, 1),
        ] {
            let mut problem = Problem::default();
            let x = Expr::anonymous_symbol(problem.add_variable("x", real(7)).into());
            problem.add_constraint(Constraint::equality("zero", x));
            problem.add_constraint(Constraint::equality("extra", extra));
            let analysis = problem.analyze();
            let reports = isolate_univariate_polynomial_roots_with_config(
                &analysis,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: Some(real(1)),
                    max_refinement_steps: 1,
                },
            );
            let context = context_from_problem(&problem);
            let candidates = certify_isolated_root_witnesses(
                &analysis,
                &context,
                &reports,
                CandidateCertificationConfig::default(),
            );
            assert_eq!(candidates.len(), 1);
            let candidate = &candidates[0];
            assert_eq!(candidate.exact_root, Some(real(0)));
            let replay = candidate.certification.as_ref().unwrap();
            assert_eq!(replay.certified_satisfied_rows, 1);
            assert_eq!(replay.bounded_unknown_rows, unknown);
            assert_eq!(replay.domain_failure_rows, failed);
            assert!(!replay.has_certified_violation());
            assert_eq!(
                candidate.status,
                if failed == 1 {
                    AlgebraicRootCandidateStatus::ReplayDomainFailure
                } else {
                    AlgebraicRootCandidateStatus::ReplayUndecided
                }
            );
            assert_eq!(context.bindings()[&SymbolId(0)], real(7));
        }
    }

    /// Replay one proposal against each active set. An empty set supplies
    /// no evidence and a proved violation survives a different row's failure.
    #[test]
    fn isolated_replay_retains_mixed_outcomes_and_requires_active_evidence() {
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", real(0)).into());
        problem.add_constraint(Constraint::equality("zero", x));
        let context = context_from_problem(&problem);
        let reports = isolate_univariate_polynomial_roots_with_config(
            &problem.analyze(),
            RootIsolationConfig {
                max_interval_width: Some(real(1)),
                max_refinement_steps: 1,
                ..Default::default()
            },
        );
        let replay = |p: &Problem| {
            certify_isolated_root_witnesses(&p.analyze(), &context, &reports, Default::default())
        };
        problem.constraints[0].active = false;
        let empty = replay(&problem);
        assert_eq!(
            empty[0].status,
            AlgebraicRootCandidateStatus::ReplayUndecided
        );
        assert!(empty[0].certification.as_ref().unwrap().rows.is_empty());

        problem.add_constraint(Constraint::equality("domain", Expr::int(-1).sqrt()));
        problem.add_constraint(Constraint::equality("violation", Expr::int(1)));
        let mixed = replay(&problem);
        assert_eq!(
            mixed[0].status,
            AlgebraicRootCandidateStatus::ReplayRejected
        );
        let report = mixed[0].certification.as_ref().unwrap();
        assert_eq!(report.domain_failure_rows, 1);
        assert_eq!(report.certified_violation_rows, 1);
        assert!(report.has_certified_violation());
    }

    /// A radical witness can be proposed directly. A stale or missing
    /// binding key must never certify the unchanged, already valid context.
    #[test]
    fn isolated_replay_checks_the_binding_key_before_certification() {
        use AlgebraicRootCandidateStatus::*;
        let mut problem = Problem::default();
        let point = real(2).sqrt().unwrap();
        let x = Expr::anonymous_symbol(problem.add_variable("x", point.clone()).into());
        problem.add_constraint(Constraint::equality("square", x.powi(2) - Expr::int(2)));
        let analysis = problem.analyze();
        let mut rows = isolate_univariate_polynomial_roots(&analysis, PredicatePolicy::STRICT);
        let replay = |rows: &[_]| {
            certify_isolated_root_witnesses(
                &analysis,
                &context_from_problem(&problem),
                rows,
                Default::default(),
            )
        };
        let before = replay(&rows);
        assert!(
            before
                .iter()
                .all(|c| c.status == NoPointWitness && c.certification.is_none())
        );
        rows[0].intervals[1].exact_root = Some(point.clone());
        let valid = replay(&rows);
        assert_eq!(valid[1].status, ReplayCertified);
        assert_eq!(valid[1].interval_index, 1);
        for key in [None, Some(SymbolId(27))] {
            rows[0].symbol = key;
            let result = replay(&rows);
            assert_eq!(result[0].status, NoPointWitness);
            let candidate = &result[1];
            assert_eq!(candidate.status, MissingSymbol);
            assert_eq!(candidate.symbol, key);
            assert_eq!(candidate.exact_root.as_ref(), Some(&point));
            assert!(candidate.certification.is_none());
        }
    }

    /// Check bounded isolation and replay the retained rational candidate against its equality.
    #[test]
    fn bounded_refinement_and_rational_witness_replay_are_explicit() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "root minus one or one",
            x.clone().powi(2) - Expr::int(1),
        ));
        problem.add_constraint(Constraint::equality("select root one", x - Expr::int(1)));
        let analysis = problem.analyze();
        let reports = isolate_univariate_polynomial_roots_with_config(
            &analysis,
            RootIsolationConfig {
                policy: PredicatePolicy::APPROXIMATE_512,
                max_interval_width: Some(Real::one()),
                max_refinement_steps: 8,
            },
        );

        assert_eq!(reports[0].intervals.len(), 2);
        assert!(
            reports[0]
                .intervals
                .iter()
                .any(|interval| interval.exact_root == Some(real(1)))
        );
        let candidates = certify_isolated_root_witnesses(
            &analysis,
            &context_from_problem(&problem),
            &reports,
            CandidateCertificationConfig::default(),
        );

        assert!(candidates.iter().any(|candidate| {
            candidate.exact_root == Some(real(1))
                && candidate.status == AlgebraicRootCandidateStatus::ReplayCertified
        }));
        assert!(candidates.iter().any(|candidate| {
            candidate.exact_root == Some(real(-1))
                && candidate.status == AlgebraicRootCandidateStatus::ReplayRejected
        }));
    }

    /// Four bisections preserve the positive square root of two inside its original unit-width bracket.
    #[test]
    fn isolated_interval_refinement_separates_nested_quadratic_roots() {
        let report = refine_isolated_univariate_polynomial_interval(
            &[real(-2), Real::zero(), Real::one()],
            &IsolatedRootInterval {
                lower: real(1),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig {
                max_refinement_steps: 4,
                ..RootIsolationConfig::default()
            },
        );

        assert_eq!(report.status, IsolatedRootRefinementStatus::Refined);
        assert_eq!(report.refinement_steps, 4);
        let refined = report.refined_interval.expect("refined interval");
        assert_eq!(refined.distinct_root_count, 1);
        assert!(refined.lower >= real(1));
        assert!(refined.upper <= real(2));
    }

    /// Exercise malformed polynomial, interval and root-count evidence at the refinement boundary.
    #[test]
    fn isolated_interval_refinement_rejects_bad_evidence_antagonistically() {
        let bad_count = refine_isolated_univariate_polynomial_interval(
            &[real(-1), Real::zero(), Real::one()],
            &IsolatedRootInterval {
                lower: real(-2),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 2,
            },
            RootIsolationConfig::default(),
        );
        assert_eq!(
            bad_count.status,
            IsolatedRootRefinementStatus::NonUnitIsolation
        );

        let bad_polynomial = refine_isolated_univariate_polynomial_interval(
            &[real(0)],
            &IsolatedRootInterval {
                lower: real(0),
                upper: real(1),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig::default(),
        );
        assert_eq!(
            bad_polynomial.status,
            IsolatedRootRefinementStatus::InvalidPolynomial
        );
    }

    /// Check both equation membership and interval ownership before retaining a point root.
    #[test]
    fn isolated_interval_refinement_strictly_replays_exact_witnesses() {
        let polynomial = [real(-2), Real::one()];
        let report = |lower: i64, upper: i64, root: i64| {
            refine_isolated_univariate_polynomial_interval(
                &polynomial,
                &IsolatedRootInterval {
                    lower: real(lower),
                    upper: real(upper),
                    exact_root: Some(real(root)),
                    distinct_root_count: 1,
                },
                RootIsolationConfig::default(),
            )
        };

        assert_eq!(
            report(3, 1, 2).status,
            IsolatedRootRefinementStatus::InvalidInterval
        );
        assert_eq!(
            report(0, 1, 2).status,
            IsolatedRootRefinementStatus::InvalidInterval
        );
        assert_eq!(
            report(1, 4, 3).status,
            IsolatedRootRefinementStatus::NonUnitIsolation
        );
        assert_eq!(
            report(2, 3, 2).status,
            IsolatedRootRefinementStatus::ExactRoot
        );

        let constant = refine_isolated_univariate_polynomial_interval(
            &[Real::zero()],
            &IsolatedRootInterval {
                lower: Real::zero(),
                upper: Real::zero(),
                exact_root: Some(Real::zero()),
                distinct_root_count: 1,
            },
            RootIsolationConfig::default(),
        );
        assert_eq!(
            constant.status,
            IsolatedRootRefinementStatus::InvalidPolynomial
        );

        let nonunique = refine_isolated_univariate_polynomial_interval(
            &[real(6), real(-5), Real::one()],
            &IsolatedRootInterval {
                lower: Real::one(),
                upper: real(4),
                exact_root: Some(real(2)),
                distinct_root_count: 1,
            },
            RootIsolationConfig::default(),
        );
        assert_eq!(
            nonunique.status,
            IsolatedRootRefinementStatus::NonUnitIsolation
        );

        let valid = refine_isolated_univariate_polynomial_interval(
            &[real(-4), Real::zero(), Real::one()],
            &IsolatedRootInterval {
                lower: Real::one(),
                upper: real(3),
                exact_root: Some(real(2)),
                distinct_root_count: 1,
            },
            RootIsolationConfig::default(),
        );
        assert_eq!(valid.status, IsolatedRootRefinementStatus::ExactRoot);
        let exact = valid.refined_interval.expect("replayed exact witness");
        assert_eq!(exact.lower, real(2));
        assert_eq!(exact.upper, real(2));
    }

    /// A lower endpoint belongs to the adjoining interval and an upper root belongs to this one.
    #[test]
    fn isolated_interval_refinement_uses_half_open_endpoint_ownership() {
        let refine = |polynomial: &[Real]| {
            refine_isolated_univariate_polynomial_interval(
                polynomial,
                &IsolatedRootInterval {
                    lower: Real::one(),
                    upper: real(2),
                    exact_root: None,
                    distinct_root_count: 1,
                },
                RootIsolationConfig::default(),
            )
        };

        let lower = refine(&[real(-1), Real::zero(), Real::one()]);
        assert_eq!(lower.status, IsolatedRootRefinementStatus::NonUnitIsolation);
        assert!(lower.refined_interval.is_none());

        let upper = refine(&[real(-4), Real::zero(), Real::one()]);
        assert_eq!(upper.status, IsolatedRootRefinementStatus::ExactRoot);
        assert_eq!(
            upper
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some(real(2))
        );

        let both = refine(&[real(2), real(-3), Real::one()]);
        assert_eq!(both.status, IsolatedRootRefinementStatus::ExactRoot);
        assert_eq!(
            both.refined_interval
                .and_then(|interval| interval.exact_root),
            Some(real(2))
        );

        let endpoint_and_interior = refine_isolated_univariate_polynomial_interval(
            &[real(3), real(-5), real(2)],
            &IsolatedRootInterval {
                lower: Real::one(),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig {
                max_refinement_steps: 1,
                ..RootIsolationConfig::default()
            },
        );
        assert_eq!(
            endpoint_and_interior.status,
            IsolatedRootRefinementStatus::ExactRoot
        );
        assert_eq!(endpoint_and_interior.refinement_steps, 1);
        assert_eq!(
            endpoint_and_interior
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some((real(3) / real(2)).expect("nonzero divisor"))
        );

        let midpoint = refine_isolated_univariate_polynomial_interval(
            &[
                (real(-9) / real(4)).expect("nonzero divisor"),
                Real::zero(),
                Real::one(),
            ],
            &IsolatedRootInterval {
                lower: Real::one(),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig {
                max_refinement_steps: 4,
                ..RootIsolationConfig::default()
            },
        );
        assert_eq!(midpoint.status, IsolatedRootRefinementStatus::ExactRoot);
        assert_eq!(midpoint.refinement_steps, 1);
        assert_eq!(
            midpoint
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some((real(3) / real(2)).expect("nonzero divisor"))
        );
    }

    proptest! {
        /// Refine generated repeated-root equations while preserving their selected distinct root.
        #[test]
        fn isolated_interval_refinement_preserves_generated_repeated_root_carriers(
            numerator in -31_i16..=31,
            denominator in prop_oneof![Just(3_i16), Just(5_i16), Just(7_i16)],
            root_multiplicity in 1_usize..=3,
            outside_multiplicity in 1_usize..=2,
        ) {
            prop_assume!(numerator % denominator != 0);
            let root = Real::from(
                HyperRational::fraction(
                    i64::from(numerator),
                    u64::try_from(denominator).expect("generated positive denominator"),
                )
                    .expect("positive denominator"),
            );
            let outside = &root + real(4);
            let multiply = |left: &[Real], right: &[Real]| {
                let mut product = vec![Real::zero(); left.len() + right.len() - 1];
                for (left_power, left_coefficient) in left.iter().enumerate() {
                    for (right_power, right_coefficient) in right.iter().enumerate() {
                        product[left_power + right_power] +=
                            left_coefficient * right_coefficient;
                    }
                }
                product
            };
            let root_factor = [-root.clone(), Real::one()];
            let outside_factor = [-outside, Real::one()];
            let mut polynomial = vec![Real::one()];
            for _ in 0..root_multiplicity {
                polynomial = multiply(&polynomial, &root_factor);
            }
            for _ in 0..outside_multiplicity {
                polynomial = multiply(&polynomial, &outside_factor);
            }
            let lower = &root - real(1);
            let upper = &root + real(2);
            let report = refine_isolated_univariate_polynomial_interval(
                &polynomial,
                &IsolatedRootInterval {
                    lower,
                    upper,
                    exact_root: None,
                    distinct_root_count: 1,
                },
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 8,
                },
            );

            prop_assert_eq!(report.status, IsolatedRootRefinementStatus::Refined);
            prop_assert_eq!(report.refinement_steps, 8);
            let refined = report.refined_interval.expect("generated interval refines");
            prop_assert!(refined.lower < root);
            prop_assert!(root < refined.upper);
            prop_assert_eq!(
                &refined.upper - &refined.lower,
                Real::from(HyperRational::fraction(3, 256).expect("positive denominator")),
            );
        }

        /// Compare refined quadratic selections with direct half-open membership of their known roots.
        #[test]
        fn isolated_interval_refinement_matches_generated_half_open_quadratic_counts(
            first_root in -8_i16..=8,
            second_root in -8_i16..=8,
            lower in -12_i16..=11,
            width in 1_i16..=8,
        ) {
            prop_assume!(first_root != second_root);
            let upper = lower + width;
            let first_root = i64::from(first_root);
            let second_root = i64::from(second_root);
            let lower = i64::from(lower);
            let upper = i64::from(upper);
            let polynomial = [
                real(first_root * second_root),
                real(-(first_root + second_root)),
                Real::one(),
            ];
            let roots = [first_root, second_root]
                .into_iter()
                .filter(|root| lower < *root && *root <= upper)
                .collect::<Vec<_>>();
            let report = refine_isolated_univariate_polynomial_interval(
                &polynomial,
                &IsolatedRootInterval {
                    lower: real(lower),
                    upper: real(upper),
                    exact_root: None,
                    distinct_root_count: 1,
                },
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 4,
                },
            );

            if let [root] = roots.as_slice() {
                prop_assert!(matches!(
                    report.status,
                    IsolatedRootRefinementStatus::Refined
                        | IsolatedRootRefinementStatus::ExactRoot
                ));
                let refined = report.refined_interval.expect("unit interval refines");
                if let Some(exact_root) = refined.exact_root {
                    prop_assert_eq!(exact_root, real(*root));
                } else {
                    prop_assert!(refined.lower < real(*root));
                    prop_assert!(real(*root) < refined.upper);
                }
            } else {
                prop_assert_eq!(
                    report.status,
                    IsolatedRootRefinementStatus::NonUnitIsolation,
                );
                prop_assert!(report.refined_interval.is_none());
            }
        }
    }

    /// Count distinct roots of `(t−a)(t−b)` in `[a,a+w]`, including a repeated
    /// lower root and a distinct second root at either side of the upper endpoint.
    #[test]
    fn closed_image_refinement_counts_every_distinct_endpoint_root() {
        for lower in -3..=3 {
            for other in -5..=7 {
                let polynomial = [real(lower * other), real(-(lower + other)), Real::one()];
                for width in 1..=3 {
                    let upper = lower + width;
                    let interval = IsolatedRootInterval {
                        lower: real(lower),
                        upper: real(upper),
                        exact_root: None,
                        distinct_root_count: 1,
                    };
                    let report = refine_interval_with_ownership(
                        &polynomial,
                        &interval,
                        RootIsolationConfig::default(),
                        IntervalOwnership::Closed,
                    );
                    if lower < other && other <= upper {
                        assert_eq!(
                            report.status,
                            IsolatedRootRefinementStatus::NonUnitIsolation
                        );
                        assert!(report.refined_interval.is_none());
                    } else {
                        assert_eq!(report.status, IsolatedRootRefinementStatus::ExactRoot);
                        let point = report.refined_interval.unwrap();
                        assert_eq!(point.lower, real(lower));
                        assert_eq!(point.upper, real(lower));
                        assert_eq!(point.exact_root, Some(real(lower)));
                    }
                }
            }
        }
    }

    /// Solve the linear residue after trimming and verify that its root belongs to the supplied bracket.
    #[test]
    fn isolated_interval_refinement_solves_trimmed_linear_carriers_exactly() {
        let refine = |lower, upper| {
            refine_isolated_univariate_polynomial_interval(
                &[real(-6), real(3), Real::zero(), Real::zero()],
                &IsolatedRootInterval {
                    lower: real(lower),
                    upper: real(upper),
                    exact_root: None,
                    distinct_root_count: 1,
                },
                RootIsolationConfig::default(),
            )
        };

        let contained = refine(1, 3);
        assert_eq!(contained.status, IsolatedRootRefinementStatus::ExactRoot);
        assert_eq!(contained.refinement_steps, 0);
        assert_eq!(
            contained
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some(real(2)),
        );

        let outside = refine(3, 4);
        assert_eq!(
            outside.status,
            IsolatedRootRefinementStatus::NonUnitIsolation
        );
        assert!(outside.refined_interval.is_none());

        let excluded_lower = refine(2, 3);
        assert_eq!(
            excluded_lower.status,
            IsolatedRootRefinementStatus::NonUnitIsolation
        );
        let included_upper = refine(1, 2);
        assert_eq!(
            included_upper
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some(real(2))
        );
    }

    /// Check zero-work admission, exact width attainment and partial narrowing at the bisection cap.
    #[test]
    fn isolated_interval_refinement_obeys_width_and_step_budgets_exactly() {
        let polynomial = [real(-2), Real::zero(), Real::one()];
        let interval = IsolatedRootInterval {
            lower: Real::one(),
            upper: real(2),
            exact_root: None,
            distinct_root_count: 1,
        };
        let refine = |max_interval_width, max_refinement_steps| {
            refine_isolated_univariate_polynomial_interval(
                &polynomial,
                &interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width,
                    max_refinement_steps,
                },
            )
        };

        let validated = refine(None, 0);
        assert_eq!(validated.status, IsolatedRootRefinementStatus::Refined);
        assert_eq!(validated.refinement_steps, 0);
        assert_eq!(validated.refined_interval, Some(interval.clone()));

        let already_narrow = refine(Some(Real::one()), 8);
        assert_eq!(already_narrow.refinement_steps, 0);
        assert_eq!(already_narrow.refined_interval, Some(interval.clone()));

        let quarter = (Real::one() / real(4)).expect("nonzero divisor");
        let width_limited = refine(Some(quarter.clone()), 8);
        assert_eq!(width_limited.refinement_steps, 2);
        let width_limited = width_limited
            .refined_interval
            .expect("width-limited interval");
        assert_eq!(&width_limited.upper - &width_limited.lower, quarter);

        let step_limited = refine(Some((Real::one() / real(16)).expect("nonzero divisor")), 1);
        assert_eq!(step_limited.refinement_steps, 1);
        let step_limited = step_limited
            .refined_interval
            .expect("step-limited interval");
        assert_eq!(
            &step_limited.upper - &step_limited.lower,
            (Real::one() / real(2)).expect("nonzero divisor"),
        );

        let unreachable_width = refine(Some(real(-1)), 3);
        assert_eq!(unreachable_width.refinement_steps, 3);
        let unreachable_width = unreachable_width
            .refined_interval
            .expect("step cap still returns the valid interval");
        assert_eq!(
            &unreachable_width.upper - &unreachable_width.lower,
            (Real::one() / real(8)).expect("nonzero divisor"),
        );
    }

    /// Replay a selected interval whose defining coefficients require exact-real arithmetic.
    #[test]
    fn isolated_interval_refinement_accepts_exact_real_coefficient_fields() {
        let sqrt_two = real(2).sqrt().expect("positive exact square root");
        let polynomial = vec![-sqrt_two, Real::one()];
        let refinement = refine_isolated_univariate_polynomial_interval(
            &polynomial,
            &IsolatedRootInterval {
                lower: real(1),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig {
                policy: PredicatePolicy::STRICT,
                max_interval_width: Some((Real::one() / real(4)).expect("nonzero divisor")),
                max_refinement_steps: 4,
            },
        );
        assert_eq!(refinement.status, IsolatedRootRefinementStatus::ExactRoot);
        assert_eq!(refinement.refinement_steps, 0);
        assert_eq!(
            refinement
                .refined_interval
                .and_then(|interval| interval.exact_root),
            Some(real(2).sqrt().expect("positive exact square root")),
        );
    }

    /// Initial isolation separates both real roots of x⁴ − 2 with no width
    /// target, regardless of the optional step allowance.
    #[test]
    fn whole_line_isolation_without_width_skips_optional_bisection() {
        let mut problem = Problem::default();
        let x = problem.add_variable("x", Real::zero());
        problem.add_constraint(Constraint::equality(
            "fourth roots of two",
            Expr::symbol(x.into(), "x").powi(4) - Expr::int(2),
        ));
        let analysis = problem.analyze();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let initial = isolate_univariate_polynomial_roots(&analysis, policy);
            assert_eq!(initial.len(), 1);
            assert_eq!(initial[0].status, RootIsolationStatus::Isolated);
            assert_eq!(initial[0].intervals.len(), 2);
            for (interval, lower_sign) in initial[0]
                .intervals
                .iter()
                .zip([Ordering::Greater, Ordering::Less])
            {
                assert_eq!(interval.distinct_root_count, 1);
                for (bound, expected) in [
                    (&interval.lower, lower_sign),
                    (&interval.upper, lower_sign.reverse()),
                ] {
                    let fourth_power = bound.clone().powi_i64(4).unwrap();
                    assert_eq!(
                        compare_reals(&fourth_power, &real(2), policy).value(),
                        Some(expected)
                    );
                }
            }
            assert_eq!(
                isolate_univariate_polynomial_roots_with_config(
                    &analysis,
                    RootIsolationConfig {
                        policy,
                        max_interval_width: None,
                        max_refinement_steps: 4
                    },
                ),
                initial
            );
        }
    }

    /// Four bisections for x² − √2 select (19/16, 20/16], since
    /// 19⁴ < 2·16⁴ < 20⁴. Reuse that bracket in a fifth bisection.
    #[test]
    fn algebraic_quadratic_refinement_preserves_the_positive_fourth_root() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let polynomial = [-real(2).sqrt().unwrap(), Real::zero(), Real::one()];

            let mut interval = IsolatedRootInterval {
                lower: Real::one(),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            };
            for (steps, lower, upper, denominator) in [(4, 19, 20, 16), (1, 38, 39, 32)] {
                let report = refine_isolated_univariate_polynomial_interval(
                    &polynomial,
                    &interval,
                    RootIsolationConfig {
                        max_refinement_steps: steps,
                        max_interval_width: None,
                        policy,
                    },
                );
                assert_eq!(report.status, IsolatedRootRefinementStatus::Refined);
                assert_eq!(report.original_interval, interval);
                assert_eq!(report.refinement_steps, steps);
                interval = report
                    .refined_interval
                    .expect("a certified fourth-root bracket");
                assert_eq!(interval.lower, (real(lower) / real(denominator)).unwrap());
                assert_eq!(interval.upper, (real(upper) / real(denominator)).unwrap());
                assert_eq!(interval.distinct_root_count, 1);
                assert!(interval.exact_root.is_none());
            }
        }
    }

    /// Check positive and negative variation bounds separately from the multiplicity at zero.
    #[test]
    fn descartes_counts_positive_negative_and_zero_root_bounds() {
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_variable("y", real(0));
        problem.add_constraint(Constraint::equality(
            "mixed signs",
            x.clone().powi(3) - Expr::int(6) * x.clone().powi(2) + Expr::int(11) * x.clone()
                - Expr::int(6),
        ));
        problem.add_constraint(Constraint::equality(
            "zero and negative roots",
            x.clone() * (x.clone() + Expr::int(2)),
        ));
        problem.add_constraint(Constraint::equality("multivariate unsupported", x * y));

        let reports = count_descartes_univariate_polynomial_roots(
            &problem.analyze(),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].status, DescartesRootCountStatus::Counted);
        assert_eq!(reports[0].positive_variations, Some(3));
        assert_eq!(reports[0].positive_root_count_parity, Some(1));
        assert_eq!(reports[0].negative_variations, Some(0));
        assert_eq!(reports[0].negative_root_count_parity, Some(0));
        assert_eq!(reports[0].zero_root_multiplicity, Some(0));

        assert_eq!(reports[1].status, DescartesRootCountStatus::Counted);
        assert_eq!(reports[1].zero_root_multiplicity, Some(1));
        assert_eq!(reports[1].positive_variations, Some(0));
        assert_eq!(reports[1].negative_variations, Some(1));

        assert_eq!(
            reports[2].status,
            DescartesRootCountStatus::UnsupportedCoefficient
        );
    }

    /// Check control sign variation and endpoint evaluations on the restricted polynomial.
    #[test]
    fn bernstein_counts_interval_roots_and_endpoint_witnesses() {
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_variable("y", real(0));
        problem.add_constraint(Constraint::equality(
            "three roots",
            x.clone().powi(3) - Expr::int(6) * x.clone().powi(2) + Expr::int(11) * x.clone()
                - Expr::int(6),
        ));
        problem.add_constraint(Constraint::equality(
            "endpoint root",
            x.clone() - Expr::int(2),
        ));
        problem.add_constraint(Constraint::equality("multivariate unsupported", x * y));

        let reports = count_bernstein_univariate_polynomial_interval_roots(
            &problem.analyze(),
            real(0),
            real(2),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].status, BernsteinRootCountStatus::Counted);
        assert_eq!(reports[0].variation_bound, Some(1));
        assert_eq!(reports[0].root_count_parity, Some(1));
        assert_eq!(reports[0].root_at_lower, Some(false));
        assert_eq!(reports[0].root_at_upper, Some(true));
        assert_eq!(reports[0].bernstein_coefficients.len(), 4);

        assert_eq!(reports[1].status, BernsteinRootCountStatus::Counted);
        assert_eq!(reports[1].root_at_lower, Some(false));
        assert_eq!(reports[1].root_at_upper, Some(true));
        assert_eq!(reports[1].variation_bound, Some(0));

        assert_eq!(
            reports[2].status,
            BernsteinRootCountStatus::UnsupportedCoefficient
        );
    }

    /// The repeated root 1/3 cannot land on a dyadic midpoint. Each
    /// bisection leaves one empty sibling and one variation-two cell.
    /// A narrow native stack must suffice even at 512 splits.
    #[test]
    fn bernstein_subdivision_deep_double_root() {
        let check = || {
            use crate::work_budget::{WorkBudget, with_budget};
            let mut problem = Problem::default();
            let x = Expr::anonymous_symbol(problem.add_variable("x", real(0)).into());
            let equation = (Expr::int(3) * x - Expr::int(1)).powi(2);
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let result = with_budget(
                    WorkBudget {
                        refinements: 512,
                        promotions: 0,
                    },
                    || {
                        subdivide_bernstein_univariate_polynomial_interval_expr(
                            0,
                            &equation,
                            &problem,
                            real(0),
                            real(1),
                            BernsteinSubdivisionConfig {
                                policy,
                                max_depth: 512,
                            },
                        )
                    },
                );
                assert_eq!(result.usage.refinements, 512);
                let row = result.result.unwrap();
                assert_eq!(row.status, BernsteinSubdivisionStatus::DepthLimit);
                assert_eq!(row.intervals.len(), 513);
                let mut boundary = real(0);
                let mut unresolved = 0;
                for cell in row.intervals {
                    assert_eq!(cell.lower, boundary);
                    assert!(cell.exact_root.is_none());
                    if cell.status == BernsteinSubdivisionIntervalStatus::DepthLimit {
                        unresolved += 1;
                        assert_eq!(cell.variation_bound, Some(2));
                        assert_eq!(
                            compare_reals(&(real(3) * cell.lower), &real(1), policy).value(),
                            Some(Ordering::Less)
                        );
                        assert_eq!(
                            compare_reals(&(real(3) * cell.upper.clone()), &real(1), policy)
                                .value(),
                            Some(Ordering::Greater)
                        );
                    } else {
                        assert_eq!(cell.status, BernsteinSubdivisionIntervalStatus::Empty);
                        assert_eq!(cell.variation_bound, Some(0));
                    }
                    boundary = cell.upper;
                }
                assert_eq!(boundary, real(1));
                assert_eq!(unresolved, 1);
            }
        };
        #[cfg(not(target_family = "wasm"))]
        std::thread::Builder::new()
            .stack_size(256 * 1024)
            .spawn(check)
            .unwrap()
            .join()
            .unwrap();
        #[cfg(target_family = "wasm")]
        check();
    }

    /// On [−2,2], x²−2 has variation two and each half has one simple
    /// root. A depth stop is free. The split requires one unit and an
    /// earlier denial or cancellation blocks even a depth-zero query.
    #[test]
    fn bernstein_work_distinguishes_depth_denial_and_cancellation() {
        use crate::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
        };
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", real(0)).into());
        let equation = x.powi(2) - Expr::int(2);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = |max_depth| {
                subdivide_bernstein_univariate_polynomial_interval_expr(
                    7,
                    &equation,
                    &problem,
                    real(-2),
                    real(2),
                    BernsteinSubdivisionConfig { policy, max_depth },
                )
            };
            let stopped = |depth| {
                let report = run(depth);
                assert_eq!(report.status, BernsteinSubdivisionStatus::BudgetExhausted);
                assert_eq!(report.constraint_index, 7);
                assert_eq!((report.lower, report.upper), (real(-2), real(2)));
                assert!(report.intervals.is_empty());
                assert!(report.message.is_some());
            };
            let short = with_budget(WorkBudget::ZERO, || {
                let limited = run(0);
                assert_eq!(limited.status, BernsteinSubdivisionStatus::DepthLimit);
                assert_eq!(limited.intervals.len(), 1);
                assert_eq!(limited.intervals[0].variation_bound, Some(2));
                stopped(1);
                stopped(0);
            });
            assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(short.usage.refinements, 0);
            let token = CancellationToken::new();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                stopped(1);
                stopped(0);
            });
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(cancelled.usage.refinements, 0);
            let retry = with_budget(
                WorkBudget {
                    refinements: 1,
                    promotions: 0,
                },
                || run(1),
            );
            assert_eq!(retry.usage.refinements, 1);
            let complete = retry.result.unwrap();
            assert_eq!(complete.status, BernsteinSubdivisionStatus::Completed);
            assert_eq!(complete.intervals.len(), 2);
            for (cell, (a, b)) in complete.intervals.iter().zip([(-2, 0), (0, 2)]) {
                assert_eq!(cell.status, BernsteinSubdivisionIntervalStatus::Isolating);
                assert_eq!(cell.variation_bound, Some(1));
                assert_eq!((&cell.lower, &cell.upper), (&real(a), &real(b)));
            }
            #[cfg(feature = "dispatch-trace")]
            for (depth, comparisons) in [(0, 7), (1, 14)] {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let _report = dispatch_trace::with_recording(|| run(depth));
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
                assert_eq!(
                    trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                    0
                );
            }
        }
    }

    /// The midpoint split of `(x−1)(x−2)(x−3)` on `[0, 4]` discovers 2.
    /// Each half needs one more split beside that endpoint. A refusal
    /// on the right must discard both previously discovered witnesses.
    #[test]
    fn bernstein_work_discards_partial_witnesses_and_stops_later_rows() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(problem.add_variable("x", real(0)).into());
        let cubic =
            (x.clone() - Expr::int(1)) * (x.clone() - Expr::int(2)) * (x.clone() - Expr::int(3));
        problem.add_constraint(Constraint::equality("no root", x.clone() + Expr::int(1)));
        problem.add_constraint(Constraint::equality("three roots", cubic.clone()));
        problem.add_constraint(Constraint::equality("linear", x - Expr::int(1)));
        let analysis = problem.analyze();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let config = BernsteinSubdivisionConfig {
                policy,
                max_depth: 2,
            };
            let run = || {
                subdivide_bernstein_univariate_polynomial_interval_roots(
                    &analysis,
                    real(0),
                    real(4),
                    config,
                )
                .expect("subdivision report slots")
            };
            let short = with_budget(
                WorkBudget {
                    refinements: 2,
                    promotions: 0,
                },
                || {
                    let rows = run();
                    assert_eq!(rows.len(), 3);
                    assert_eq!(rows[0].status, BernsteinSubdivisionStatus::Completed);
                    assert_eq!(
                        rows[0].intervals[0].status,
                        BernsteinSubdivisionIntervalStatus::Empty
                    );
                    for row in &rows[1..] {
                        assert_eq!(row.status, BernsteinSubdivisionStatus::BudgetExhausted);
                        assert!(row.intervals.is_empty());
                    }
                    assert_eq!(rows[1].degree, Some(3));
                    assert_eq!(rows[2].degree, None);
                },
            );
            assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(short.usage.refinements, 2);
            let retry = with_budget(
                WorkBudget {
                    refinements: 3,
                    promotions: 0,
                },
                run,
            );
            assert_eq!(retry.usage.refinements, 3);
            let rows = retry.result.unwrap();
            assert_eq!(rows.len(), 3);
            assert!(
                rows.iter()
                    .all(|r| r.status == BernsteinSubdivisionStatus::Completed)
            );
            assert_eq!(
                rows[2].intervals[0].status,
                BernsteinSubdivisionIntervalStatus::Isolating
            );
            let cells = &rows[1].intervals;
            assert_eq!(cells.len(), 7);
            for value in 1..=3 {
                assert_eq!(
                    cells
                        .iter()
                        .filter(|cell| cell.status
                            == BernsteinSubdivisionIntervalStatus::EndpointRoot
                            && cell.exact_root.as_ref() == Some(&real(value)))
                        .count(),
                    1
                );
            }
            let mut empty = cells
                .iter()
                .filter(|cell| cell.status == BernsteinSubdivisionIntervalStatus::Empty);
            for i in 0..4 {
                let cell = empty.next().unwrap();
                assert_eq!(cell.lower, real(i));
                assert_eq!(cell.upper, real(i + 1));
                assert_eq!(cell.variation_bound, Some(0));
            }
            assert!(empty.next().is_none());
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let replay = dispatch_trace::with_recording(|| {
                    subdivide_bernstein_univariate_polynomial_interval_expr(
                        1,
                        &cubic,
                        &problem,
                        real(0),
                        real(4),
                        config,
                    )
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(replay, rows[1]);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    8
                );
                assert_eq!(
                    trace.path_count("rational", "common-scale", "primitive-bigint-ratio"),
                    1
                );
            }
        }
    }

    /// Check that partition leaves distinguish proved empty cells, endpoint roots, isolated and unresolved cells.
    #[test]
    fn bernstein_subdivision_partitions_empty_endpoint_isolating_and_depth_limit() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "three roots",
            x.clone().powi(3) - Expr::int(6) * x.clone().powi(2) + Expr::int(11) * x.clone()
                - Expr::int(6),
        ));
        problem.add_constraint(Constraint::equality(
            "empty interval",
            x.clone().powi(2) + Expr::int(1),
        ));
        let analysis = problem.analyze();
        let complete = subdivide_bernstein_univariate_polynomial_interval_roots(
            &analysis,
            real(0),
            real(4),
            BernsteinSubdivisionConfig {
                policy: PredicatePolicy::APPROXIMATE_512,
                max_depth: 8,
            },
        )
        .expect("subdivision report slots");

        assert_eq!(complete.len(), 2);
        assert_eq!(complete[0].status, BernsteinSubdivisionStatus::Completed);
        assert!(complete[0].intervals.iter().any(|interval| {
            interval.status == BernsteinSubdivisionIntervalStatus::EndpointRoot
                && interval.exact_root == Some(real(2))
        }));
        let endpoint_roots = complete[0]
            .intervals
            .iter()
            .filter(|interval| interval.status == BernsteinSubdivisionIntervalStatus::EndpointRoot)
            .count();
        assert_eq!(endpoint_roots, 3);
        for root in [real(1), real(2), real(3)] {
            assert!(
                complete[0]
                    .intervals
                    .iter()
                    .any(|interval| interval.exact_root.as_ref() == Some(&root))
            );
        }
        assert!(
            complete[1]
                .intervals
                .iter()
                .any(|interval| interval.status == BernsteinSubdivisionIntervalStatus::Empty)
        );

        let depth_limited = subdivide_bernstein_univariate_polynomial_interval_roots(
            &analysis,
            real(0),
            real(4),
            BernsteinSubdivisionConfig {
                policy: PredicatePolicy::APPROXIMATE_512,
                max_depth: 0,
            },
        )
        .expect("subdivision report slots");
        assert_eq!(
            depth_limited[0].status,
            BernsteinSubdivisionStatus::DepthLimit
        );
        assert!(depth_limited[0].intervals.iter().any(|interval| {
            interval.status == BernsteinSubdivisionIntervalStatus::DepthLimit
                && interval.variation_bound.unwrap_or(0) > 1
        }));
    }

    /// Preserve both roots when a child interval contains an interior zero beside a boundary zero.
    #[test]
    fn bernstein_subdivision_keeps_an_interior_root_beside_an_endpoint_root() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        problem.add_constraint(Constraint::equality(
            "endpoint and interior roots",
            x.clone() * (x - Expr::int(2)),
        ));

        let reports = subdivide_bernstein_univariate_polynomial_interval_roots(
            &problem.analyze(),
            real(0),
            real(4),
            BernsteinSubdivisionConfig {
                policy: PredicatePolicy::APPROXIMATE_512,
                max_depth: 4,
            },
        )
        .expect("subdivision report slots");

        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0].status, BernsteinSubdivisionStatus::Completed);
        let exact_roots = reports[0]
            .intervals
            .iter()
            .filter_map(|interval| interval.exact_root.clone())
            .collect::<Vec<_>>();
        assert_eq!(exact_roots, vec![real(0), real(2)]);
    }

    /// Evaluate the child boundary sums from the binomial formula to check the de Casteljau recurrence.
    fn binomial_midpoint_controls(
        coefficients: &[num::BigRational],
    ) -> (Vec<num::BigRational>, Vec<num::BigRational>) {
        let binomial = |n: usize, k: usize| {
            let mut value = BigInt::one();
            for i in 0..k {
                value *= n - i;
                value /= i + 1;
            }
            value
        };
        let n = coefficients.len() - 1;
        let left = (0..=n)
            .map(|j| {
                (0..=j)
                    .map(|k| &coefficients[k] * binomial(j, k))
                    .sum::<num::BigRational>()
                    / (BigInt::one() << j)
            })
            .collect();
        let right = (0..=n)
            .map(|j| {
                (0..=n - j)
                    .map(|k| &coefficients[j + k] * binomial(n - j, k))
                    .sum::<num::BigRational>()
                    / (BigInt::one() << (n - j))
            })
            .collect();
        (left, right)
    }

    /// Compare integer child controls against scaled binomial boundary sums at every index.
    #[test]
    fn integer_bernstein_subdivision_preserves_one_positive_scale() {
        use num::{BigRational, Signed};

        assert!(
            midpoint_subdivide_integer_bernstein(Vec::new())
                .unwrap()
                .is_none()
        );
        for degree in (0..=8).chain([16, 32, 64]) {
            for seed in 0..6 {
                let mut values: Vec<_> = (0..=degree)
                    .map(|i| {
                        let numerator = match seed {
                            0 => BigInt::zero(),
                            1 => BigInt::from(if i % 2 == 0 { 1 } else { -1 }),
                            2 if i % 3 != 0 => BigInt::zero(),
                            _ => {
                                BigInt::from(((i * 17 + seed * 13) % 31) as i64 - 15) << (seed * 30)
                            }
                        };
                        let denominator = if seed == 1 {
                            BigInt::one()
                        } else {
                            BigInt::from(1 + (i * 7 + seed) % 23)
                        };
                        BigRational::new(numerator, denominator)
                    })
                    .collect();
                let rationals: Vec<_> = values
                    .iter()
                    .map(|q| {
                        HyperRational::from_bigint_fraction(
                            q.numer().clone(),
                            q.denom().to_biguint().unwrap(),
                        )
                        .unwrap()
                    })
                    .collect();
                let mut controls =
                    HyperRational::primitive_bigint_ratio(&rationals.iter().collect::<Vec<_>>());
                let mut scale = values
                    .iter()
                    .zip(&controls)
                    .find(|(q, _)| !q.is_zero())
                    .map(|(q, c)| BigRational::from_integer(c.clone()) / q)
                    .unwrap_or_else(BigRational::one);
                assert!(scale.is_positive());
                for depth in 0..3 {
                    let (expected_left, expected_right) = binomial_midpoint_controls(&values);
                    let (left, right) = midpoint_subdivide_integer_bernstein(controls)
                        .unwrap()
                        .unwrap();
                    scale *= BigInt::one() << degree;
                    for (expected, actual) in expected_left
                        .iter()
                        .chain(&expected_right)
                        .zip(left.iter().chain(&right))
                    {
                        assert_eq!(
                            expected * &scale,
                            BigRational::from_integer(actual.clone()),
                            "degree={degree}, seed={seed}, depth={depth}"
                        );
                    }
                    assert_eq!(left.last(), right.first());
                    if (seed + depth) % 2 == 0 {
                        values = expected_left;
                        controls = left;
                    } else {
                        values = expected_right;
                        controls = right;
                    }
                }
            }
        }
    }

    /// Exercise exact-real subdivision when integer conversion or a control sign is unavailable.
    #[test]
    fn bernstein_subdivision_keeps_nonrational_and_undecided_controls() {
        let coefficients: Vec<_> = [2, -1, 0, 4, -3]
            .into_iter()
            .map(|value| real(value) * Real::pi())
            .collect();
        let expected = midpoint_subdivide_bernstein(coefficients.clone())
            .unwrap()
            .unwrap();
        let (left, right) = BernsteinControls::Real(coefficients)
            .split_midpoint(0)
            .unwrap()
            .unwrap();
        for (actual, expected) in [(left, expected.0), (right, expected.1)] {
            let BernsteinControls::Real(actual) = actual else {
                panic!("nonrational controls must keep exact Real arithmetic");
            };
            assert_eq!(actual, expected);
        }
        let undecided =
            BernsteinControls::Real(vec![crate::test_support::terminal_zero(), real(1)]);
        assert_eq!(undecided.first_sign(PredicatePolicy::STRICT), None);
        assert_eq!(undecided.variations(PredicatePolicy::STRICT), None);
    }

    /// Exercise subdivision on nonrational interval bounds and explicit unresolved reports.
    #[test]
    fn bernstein_subdivision_preserves_nonrational_interval_and_unknown_reports() {
        let x = Expr::symbol(SymbolId(0), "x");
        let expression = (x.clone() - Expr::int(1)) * (x - Expr::int(2));
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let config = BernsteinSubdivisionConfig {
            policy: PredicatePolicy::STRICT,
            max_depth: 4,
        };
        let report = subdivide_bernstein_univariate_polynomial_interval_expr(
            0,
            &expression,
            &problem,
            real(0),
            Real::pi(),
            config,
        );
        assert_eq!(report.status, BernsteinSubdivisionStatus::Completed);
        assert_eq!(report.intervals.len(), 2);
        let midpoint = (Real::pi() / real(2)).unwrap();
        for (interval, (lower, upper)) in report
            .intervals
            .iter()
            .zip([(real(0), midpoint.clone()), (midpoint, Real::pi())])
        {
            assert_eq!(
                interval.status,
                BernsteinSubdivisionIntervalStatus::Isolating
            );
            assert_eq!(interval.lower, lower);
            assert_eq!(interval.upper, upper);
            assert_eq!(interval.variation_bound, Some(1));
            assert!(interval.exact_root.is_none());
        }
        let limited = subdivide_bernstein_univariate_polynomial_interval_expr(
            0,
            &expression,
            &problem,
            real(0),
            Real::pi(),
            BernsteinSubdivisionConfig {
                max_depth: 0,
                ..config
            },
        );
        assert_eq!(limited.status, BernsteinSubdivisionStatus::DepthLimit);
        assert_eq!(limited.intervals.len(), 1);
        assert_eq!(limited.intervals[0].variation_bound, Some(2));
        let unknown = subdivide_bernstein_univariate_polynomial_interval_expr(
            0,
            &expression,
            &problem,
            real(0),
            crate::test_support::terminal_zero(),
            config,
        );
        assert_eq!(unknown.status, BernsteinSubdivisionStatus::Undecided);
        assert!(unknown.intervals.is_empty());
    }

    /// Check reported controls before the internal positive rescaling used during subdivision.
    #[test]
    fn bernstein_public_coefficients_keep_actual_magnitudes() {
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let expression = (x.clone() - Expr::real((real(1) / real(3)).unwrap()))
            * (x - Expr::real((real(2) / real(3)).unwrap()));
        let report = count_bernstein_univariate_polynomial_interval_expr(
            0,
            &expression,
            &problem,
            real(0),
            real(1),
            PredicatePolicy::STRICT,
        );
        assert_eq!(report.status, BernsteinRootCountStatus::Counted);
        assert_eq!(
            report.bernstein_coefficients,
            vec![
                (real(2) / real(9)).unwrap(),
                (real(-5) / real(18)).unwrap(),
                (real(2) / real(9)).unwrap(),
            ]
        );
    }

    /// Compare subdivision leaves with independently factored polynomials, retaining repeated roots.
    #[test]
    fn bernstein_subdivision_partitions_known_rational_root_multisets() {
        let compare = |a: &Real, b: &Real| {
            compare_reals(a, b, PredicatePolicy::STRICT)
                .value()
                .unwrap()
        };
        let ratio = |n, d| (real(n) / real(d)).unwrap();
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", real(0));
        let config = BernsteinSubdivisionConfig {
            policy: PredicatePolicy::STRICT,
            max_depth: 24,
        };
        for degree in [2, 4, 8] {
            for seed in 0..3 {
                for kind in ["spread", "cluster", "repeated", "endpoint", "positive"] {
                    let mut roots: Vec<_> = (0..degree)
                        .map(|i| match kind {
                            "cluster" => ratio(1, 3) + ratio(i + 1 + seed, 1 << 12),
                            "repeated" => ratio(1, 3) + ratio(seed, 64),
                            "endpoint" if i == 0 => real(0),
                            "endpoint" if i == degree - 1 => real(1),
                            _ => ratio(8 * (i + 1) + seed, 8 * (degree + 1)),
                        })
                        .collect();
                    let mut expression =
                        Expr::int(if seed % 2 == 0 { seed + 1 } else { -seed - 1 });
                    if kind == "positive" {
                        let factor = (x.clone() - Expr::real(ratio(1, 2))).powi(2)
                            + Expr::real(ratio(1, 1 << 20));
                        for _ in 0..degree / 2 {
                            expression = expression * factor.clone();
                        }
                        roots.clear();
                    } else {
                        for root in &roots {
                            expression = expression * (x.clone() - Expr::real(root.clone()));
                        }
                    }
                    let report = subdivide_bernstein_univariate_polynomial_interval_expr(
                        7,
                        &expression,
                        &problem,
                        real(0),
                        real(1),
                        config,
                    );
                    assert!(matches!(
                        report.status,
                        BernsteinSubdivisionStatus::Completed
                            | BernsteinSubdivisionStatus::DepthLimit
                    ));
                    assert_eq!(report.constraint_index, 7);
                    assert_eq!(report.degree, Some(degree as usize));
                    assert_eq!(report.symbol, Some(SymbolId(0)));
                    let mut cursor = real(0);
                    let mut points = Vec::new();
                    let mut limited = false;
                    for interval in &report.intervals {
                        if interval.status == BernsteinSubdivisionIntervalStatus::EndpointRoot {
                            assert_eq!(interval.lower, interval.upper);
                            assert_eq!(interval.exact_root.as_ref(), Some(&interval.lower));
                            assert_eq!(interval.variation_bound, Some(0));
                            assert!(roots.contains(&interval.lower));
                            assert!(!points.contains(&interval.lower));
                            points.push(interval.lower.clone());
                            continue;
                        }
                        assert_eq!(compare(&interval.lower, &interval.upper), Ordering::Less);
                        assert_eq!(interval.lower, cursor);
                        cursor = interval.upper.clone();
                        assert!(interval.exact_root.is_none());
                        let inside = roots
                            .iter()
                            .filter(|root| {
                                compare(&interval.lower, root) == Ordering::Less
                                    && compare(root, &interval.upper) == Ordering::Less
                            })
                            .count();
                        let variation = interval.variation_bound.unwrap();
                        assert!(inside <= variation);
                        assert_eq!(inside % 2, variation % 2);
                        match interval.status {
                            BernsteinSubdivisionIntervalStatus::Empty => {
                                assert_eq!(inside, 0);
                                assert_eq!(variation, 0);
                            }
                            BernsteinSubdivisionIntervalStatus::Isolating => {
                                assert_eq!(inside, 1);
                                assert_eq!(variation, 1);
                                assert!(!roots.contains(&interval.lower));
                                assert!(!roots.contains(&interval.upper));
                            }
                            BernsteinSubdivisionIntervalStatus::DepthLimit => {
                                limited = true;
                                assert_eq!(
                                    interval.upper.clone() - &interval.lower,
                                    ratio(1, 1 << 24)
                                );
                            }
                            BernsteinSubdivisionIntervalStatus::EndpointRoot => unreachable!(),
                        }
                    }
                    assert_eq!(cursor, real(1));
                    assert_eq!(
                        report.status == BernsteinSubdivisionStatus::DepthLimit,
                        limited
                    );
                    for root in roots {
                        assert!(
                            points.contains(&root)
                                || report.intervals.iter().any(|interval| {
                                    interval.status != BernsteinSubdivisionIntervalStatus::Empty
                                        && compare(&interval.lower, &root) == Ordering::Less
                                        && compare(&root, &interval.upper) == Ordering::Less
                                })
                        );
                    }
                }
            }
        }
    }

    proptest! {
        /// Compare midpoint child controls with independent interval restriction on generated inputs.
        #[test]
        fn midpoint_de_casteljau_matches_direct_exact_bernstein_conversion(
            a in -8_i16..=8,
            b in -8_i16..=8,
            c in -8_i16..=8,
            d in -8_i16..=8,
            lower in -8_i16..=8,
            width in 1_i16..=8,
        ) {
            let polynomial = [a, b, c, d]
                .into_iter()
                .map(|coefficient| real(i64::from(coefficient)))
                .collect::<Vec<_>>();
            let lower = real(i64::from(lower));
            let upper = lower.clone() + real(i64::from(width));
            let midpoint = ((lower.clone() + upper.clone()) / real(2))
                .expect("two is nonzero");
            let parent = power_to_bernstein_on_interval(&polynomial, &lower, &upper)
                .expect("fixed polynomial conversion");
            let (left, right) = midpoint_subdivide_bernstein(parent).expect("child storage")
                .expect("nonempty Bernstein coefficients");

            prop_assert_eq!(
                left,
                power_to_bernstein_on_interval(&polynomial, &lower, &midpoint)
                    .expect("left exact conversion")
            );
            prop_assert_eq!(
                right,
                power_to_bernstein_on_interval(&polynomial, &midpoint, &upper)
                    .expect("right exact conversion")
            );
        }

        /// Construct quadratics with a known interior zero and check the interval variation result.
        #[test]
        fn bernstein_generated_quadratic_interval_counts_one_interior_root(
            root in -16_i16..=16,
            other in -32_i16..=32,
        ) {
            let root = i64::from(root);
            let other = i64::from(other);
            prop_assume!(other < root - 1 || other > root + 1);
            let x = Expr::symbol(SymbolId(0), "x");
            let mut problem = Problem::default();
            problem.add_variable("x", real(0));
            problem.add_constraint(Constraint::equality(
                "generated one interval root",
                (x.clone() - Expr::int(root)) * (x - Expr::int(other)),
            ));

            let reports = count_bernstein_univariate_polynomial_interval_roots(
                &problem.analyze(),
                real(root - 1),
                real(root + 1),
                PredicatePolicy::APPROXIMATE_512,
            );

            prop_assert_eq!(reports.len(), 1);
            prop_assert_eq!(&reports[0].status, &BernsteinRootCountStatus::Counted);
            prop_assert_eq!(reports[0].root_at_lower, Some(false));
            prop_assert_eq!(reports[0].root_at_upper, Some(false));
            prop_assert_eq!(reports[0].variation_bound, Some(1));
            prop_assert_eq!(reports[0].root_count_parity, Some(1));
        }
    }
}

/// Check primitive signed rational-polynomial evidence after square-free reduction,
/// including a radical root of a sextic and exact division of a repeated factor.
#[cfg(test)]
mod primitive_root_evidence_regression {
    use super::*;

    /// Check primitive root evidence when a product of quadratic and sextic factors is rescaled.
    #[test]
    fn square_free_root_evidence_removes_common_rational_scale() {
        // This is (25t^2-14)(400t^6+300t^4+75t^2-14).
        // alpha^2=(cbrt(81/25)-1)/4 is a root of the second factor.
        let original = [196, 0, -1400, 0, -2325, 0, 1900, 0, 10000].map(Real::from);
        let alpha = ((Real::new(HyperRational::fraction(81, 25).unwrap())
            .root_n(3)
            .unwrap()
            - Real::one())
            / Real::from(4))
        .unwrap()
        .sqrt()
        .unwrap();
        let wide = HyperRational::from_bigint_fraction(
            BigInt::from(1_u8) << 1024_usize,
            num::BigUint::from(625_u32),
        )
        .unwrap();
        for scale in [HyperRational::fraction(16777216, 625).unwrap(), wide] {
            for negative in [false, true] {
                let scale = Real::new(if negative {
                    -scale.clone()
                } else {
                    scale.clone()
                });
                let input = original.iter().map(|value| value * &scale).collect();
                let reduced = square_free_part(input, PredicatePolicy::STRICT)
                    .expect("rational root evidence must normalize");
                let expected = original
                    .iter()
                    .map(|value| {
                        if negative {
                            -value.clone()
                        } else {
                            value.clone()
                        }
                    })
                    .collect::<Vec<_>>();
                assert_eq!(reduced.len(), expected.len());
                for (actual, expected) in reduced.iter().zip(&expected) {
                    assert_eq!(actual.exact_rational_ref(), expected.exact_rational_ref());
                }
                assert_eq!(
                    Real::eval_poly(&reduced, &alpha)
                        .certified_sign_until(-512)
                        .sign(),
                    Some(hyperreal::RealSign::Zero)
                );
            }
        }
    }

    /// Remove a repeated linear factor while retaining primitive integer coefficients.
    #[test]
    fn square_free_root_evidence_keeps_primitive_repeated_factor_quotients() {
        // (2t-1)^2(3t+1) -> (2t-1)(3t+1), without a monic
        // GCD reintroducing a redundant factor of two in the quotient.
        let scale = Real::new(HyperRational::fraction(-17, 625).unwrap());
        let input = [1, -1, -8, 12]
            .map(|value| Real::from(value) * &scale)
            .to_vec();
        let reduced = square_free_part(input, PredicatePolicy::STRICT)
            .expect("exact repeated factor division");
        assert_eq!(reduced.len(), 3);
        for (actual, expected) in reduced.iter().zip([1, 1, -6].map(HyperRational::new)) {
            assert_eq!(actual.exact_rational_ref(), Some(&expected));
        }
        for root in [
            HyperRational::fraction(1, 2).unwrap(),
            HyperRational::fraction(-1, 3).unwrap(),
        ] {
            assert!(Real::eval_poly(&reduced, &Real::new(root)).definitely_zero());
        }
    }
}

#[cfg(test)]
#[path = "interval_migration/root_isolation.rs"]
mod interval_migration;
