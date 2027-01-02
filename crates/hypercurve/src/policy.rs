//! Predicate-controlled topology and explicit edge-preview policy.

use std::cell::Cell;
use std::sync::{Mutex, OnceLock};

use crate::{
    Classification, CurveFamily2, CurveOperation2, ExactCurveBlocker, ExactCurveError,
    ExactCurveResult, UncertaintyReason,
};

/// Immutable predicate policy for a curve operation.
///
/// [`CurveContext::STRICT`] accepts only exact or certified-refinement
/// predicate decisions. [`CurveContext::APPROXIMATE_512`] additionally permits
/// Hyperlimit's terminal 512-bit interpretation.
///
/// Rendering tolerances are intentionally absent. Lossy inspection uses
/// [`CurvePreviewOptions`] and cannot enlarge the topology context.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub(crate) struct CurveContext(
    /// Policy and scoped edge-preview flags. Only the two declared bits are set by constructors.
    u8,
);

/// Permit the terminal predicate when the active pass allows approximation.
const APPROXIMATE_512_CONTEXT: u8 = 1 << 0;
/// Permit preview-only predicates while this thread has active preview tolerances.
const EDGE_PREVIEW_CONTEXT: u8 = 1 << 1;

std::thread_local! {
    /// Certainty observation for the innermost composite operation on this thread.
    ///
    /// Frames save and restore the bit, so nested operations report their own
    /// certainty and propagate every consumed terminal to their caller.
    /// Predicate work is currently synchronous; parallel kernels must carry
    /// the observation frame explicitly rather than relying on this scope.
    /// `None` denotes the absence of an enclosing observation. A raw kernel
    /// that consumes a terminal directly keeps that fact for retained objects.
    static APPROXIMATE_512_CONSUMED: Cell<Option<bool>> = const { Cell::new(None) };

    /// Temporarily suppresses terminal approximation while preserving the
    /// caller's retained-object policy identity. Composite kernels use this
    /// to exhaust their complete STRICT dispatch graph before a local fast
    /// path is allowed to consume APPROXIMATE_512.
    static STRICT_PREDICATE_PASS: Cell<bool> = const { Cell::new(false) };

    /// Suppresses unbounded exact field promotion while retaining the
    /// operation's actual STRICT/APPROXIMATE_512 identity. Complete kernels
    /// use this for a cheap exact dispatch pass before their cold authority.
    static BOUNDED_EXACT_PREDICATE_PASS: Cell<bool> = const { Cell::new(false) };

    /// Lossy tolerances scoped to an explicit preview adapter.
    static ACTIVE_PREVIEW_TOLERANCE: Cell<Option<PreviewTolerance>> = const { Cell::new(None) };

    /// Edge-preview predicate context of the innermost preview adapter, which
    /// principal operations inside it use.
    static ACTIVE_PREVIEW_CONTEXT: Cell<Option<CurveContext>> = const { Cell::new(None) };

    /// Policy for principal operations outside a preview, including any strict caller requirement.
    static PRINCIPAL_POLICY: Cell<PrincipalPolicy> = const { Cell::new(PrincipalPolicy::Strict) };
}

/// Distinguish a default strict policy from one a topology consumer requires for its whole callback.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PrincipalPolicy {
    /// Principal operations start strict and a nested caller can select a different policy.
    Strict,
    /// Principal operations may consume the terminal approximation.
    Provisional,
    /// All nested principal operations use strict topology without preview tolerances.
    StrictTopology,
}

/// Restore the enclosing principal-operation policy when the callback exits or unwinds.
struct PrincipalScope {
    /// Policy to reinstate when this callback ends.
    prior: PrincipalPolicy,
}

impl PrincipalScope {
    /// Honor a strict topology requirement inherited from any enclosing callback.
    fn begin(requested: PrincipalPolicy) -> Self {
        let prior = PRINCIPAL_POLICY.get();
        if prior != PrincipalPolicy::StrictTopology {
            PRINCIPAL_POLICY.set(requested);
        }
        Self { prior }
    }
}

impl Drop for PrincipalScope {
    /// Reinstate the principal policy saved on entry.
    fn drop(&mut self) {
        PRINCIPAL_POLICY.set(self.prior);
    }
}

/// A callback result with the weakest Hypercurve predicate certainty observed on this
/// thread. Promoting it with [`Self::certified`] requires that no terminal approximation
/// contributed to its receipt. This observation concerns the evaluated decisions. A
/// caller importing preview geometry or previously unverified inputs owns their fidelity.
#[derive(Clone, Debug, Eq, PartialEq)]
#[must_use = "a provisional value must be certified or explicitly used unverified"]
pub struct Provisional<T> {
    /// Callback output, including domain errors when the output is a result.
    value: T,
    /// Aggregate qualification of the observed predicates and any mapped input.
    certainty: CurveCertainty,
}

impl<T> Provisional<T> {
    /// Weakest certainty consumed while producing this value.
    pub const fn certainty(&self) -> CurveCertainty {
        self.certainty
    }

    /// Whether the receipt records only certified decisions. This does
    /// not validate inputs supplied from outside the observation.
    pub fn is_certified(&self) -> bool {
        self.certainty == CurveCertainty::Certified
    }

    /// Return the value if its receipt is certified, or `None` after a terminal decision.
    pub fn certified(self) -> Option<T> {
        self.is_certified().then_some(self.value)
    }

    /// Borrows the value without certification, for example for display.
    pub const fn as_unverified(&self) -> &T {
        &self.value
    }

    /// Returns the value without certification, for example for display.
    pub fn into_unverified(self) -> T {
        self.value
    }

    /// Transform the value under the currently active policy. The returned receipt
    /// includes both the input’s qualification and terminals consumed by the callback.
    pub fn map<U>(self, map: impl FnOnce(T) -> U) -> Provisional<U> {
        let mut mapped = Provisional::observe(|| map(self.value));
        if self.certainty == CurveCertainty::Approximate512Consumed {
            mapped.certainty = self.certainty;
        }
        mapped
    }

    /// Collect the callback’s own predicate observations without changing the active policy.
    /// The observation guard also propagates consumed terminals to any enclosing callback.
    fn observe(evaluate: impl FnOnce() -> T) -> Self {
        let observation = OperationObservation::begin();
        Self {
            value: evaluate(),
            certainty: observation.finish(),
        }
    }
}

/// Evaluates principal operations on this thread under the provisional
/// `APPROXIMATE_512` policy.
///
/// Topology decisions that exact predicates cannot settle may then consume
/// Hyperlimit's terminal 512-bit interpretation; the returned
/// [`Provisional`] records whether any did. A retained object may use strict evidence
/// across policies when its dependencies permit that replay. Inside an explicit preview
/// this function keeps the tolerances and enables the provisional terminal
/// even for a strict preview. Use [`evaluate_under`] to suspend the preview.
/// Inside [`with_strict_topology`] the callback keeps that scope's strict predicates.
pub fn provisional<T>(evaluate: impl FnOnce() -> T) -> Provisional<T> {
    let _scope = PrincipalScope::begin(PrincipalPolicy::Provisional);
    Provisional::observe(evaluate)
}

/// Evaluates principal operations on this thread under a selected predicate
/// policy.
///
/// [`PredicatePolicy::STRICT`](hyperlimit::PredicatePolicy::STRICT) evaluates
/// them exactly, even inside an enclosing [`provisional`] scope. If the callback
/// explicitly opens a nested provisional scope, its consumed terminals also
/// qualify the outer receipt. Any other policy permits provisional decisions. This
/// is the entry point for callers whose predicate policy is configuration.
/// An enclosing [`CurvePreviewOptions::evaluate`] scope is suspended: its
/// display tolerances and preview policy cannot change this operation's
/// topology decisions or retained evidence. The enclosing scope is restored
/// on return or panic unwinding. An enclosing [`with_strict_topology`]
/// requires strict decisions for either requested policy.
pub fn evaluate_under<T>(
    policy: hyperlimit::PredicatePolicy,
    evaluate: impl FnOnce() -> T,
) -> Provisional<T> {
    let _preview = PreviewFrame::suspend();
    let _scope = PrincipalScope::begin(if policy == hyperlimit::PredicatePolicy::STRICT {
        PrincipalPolicy::Strict
    } else {
        PrincipalPolicy::Provisional
    });
    Provisional::observe(evaluate)
}

/// Require strict Hypercurve topology throughout a synchronous callback on this thread.
///
/// Nested provisional, explicit-policy and preview callbacks still run. Their principal
/// curve queries use strict predicates and have no preview tolerances. An unresolved
/// query keeps its ordinary strict outcome. The caller's settings return on exit or
/// unwinding. Previously constructed inputs keep their own provenance, and calculations
/// outside Hypercurve remain the responsibility of the callback.
pub fn with_strict_topology<T>(evaluate: impl FnOnce() -> T) -> T {
    let _preview = PreviewFrame::suspend();
    let _scope = PrincipalScope::begin(PrincipalPolicy::StrictTopology);
    let _pass = StrictPredicatePass::begin();
    Provisional::observe(evaluate)
        .certified()
        .expect("strict topology disables terminal decisions throughout the callback")
}

/// Evaluate under an explicit predicate policy and shared work budget.
///
/// The budget is independent of certainty: exhaustion never authorizes an
/// approximate decision. The returned outer result reports resource exhaustion
/// before a caller can consume a successful [`Provisional`] value. Domain
/// errors remain inside the callback's return type.
///
/// Units, nesting, thread behavior, and current instrumentation limits are
/// documented in [`hypersolve::work_budget`]. For square-free Bézier
/// projections, each bisection toward a rational witness costs one
/// refinement in addition to the splits needed for isolation. Testing
/// the denominator bound and replaying a candidate cost no refinement
/// units. These counts leave time and coefficient sizes unbounded.
///
/// ```
/// use std::cmp::Ordering;
/// use hypercurve::{BezierParameter2, PredicatePolicy, Real, WorkBudget, evaluate_with_budget};
///
/// let left = BezierParameter2::Exact(Real::from(1));
/// let right = BezierParameter2::Exact(Real::from(2));
/// let attempt = evaluate_with_budget(PredicatePolicy::STRICT, WorkBudget::ZERO, || {
///     left.cmp_by_refinement(&right)
/// });
/// // Handle resource failure before inspecting the certainty or domain result.
/// let provisional = attempt.result?;
/// let ordering = provisional.certified().expect("STRICT requires certification")?;
/// assert_eq!(ordering, Ordering::Less);
/// assert_eq!(attempt.usage.refinements, 0);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn evaluate_with_budget<T>(
    policy: hyperlimit::PredicatePolicy,
    budget: crate::WorkBudget,
    evaluate: impl FnOnce() -> T,
) -> crate::BudgetOutcome<Provisional<T>> {
    hypersolve::work_budget::with_budget(budget, || evaluate_under(policy, evaluate))
}

/// Evaluate under an explicit predicate policy, shared work budget and
/// cooperative cancellation request.
///
/// This is [`evaluate_with_budget`] with a [`crate::CancellationToken`] that
/// another thread may cancel. A cancelled evaluation reports
/// [`crate::WorkKind::Cancellation`] in the outer result and publishes no
/// value; it is never an approximate or partial success. Cancellation is
/// observed at instrumented work units and once more before publication, so
/// it is not a wall-clock deadline. The final check does not preempt the callback
/// or undo its side effects; a request arriving afterward may race with success.
/// A retry needs a new token. Pass [`crate::WorkBudget::UNLIMITED`] to select
/// cancellation without unit limits; no time or memory bound follows.
///
/// ```
/// use hypercurve::{
///     BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
///     BezierParameterPolynomial, CancellationToken, PredicatePolicy, Real, WorkBudget, WorkKind,
///     evaluate_with_cancellable_budget,
/// };
///
/// // The root of 2t^2 - 1 in [2/3, 3/4] is 1/sqrt(2); ordering it against a
/// // nearby rational needs root refinement.
/// let polynomial = BezierParameterPolynomial::try_new_power_basis(
///     [-1, 0, 2].into_iter().map(Real::from).collect(),
/// )?;
/// let interval = BezierParameterInterval::try_new(
///     (Real::from(2) / Real::from(3))?,
///     (Real::from(3) / Real::from(4))?,
/// )?;
/// let root = BezierParameter2::Algebraic(BezierAlgebraicParameter2::try_isolate(
///     polynomial, interval,
/// )?);
/// let nearby = BezierParameter2::Exact((Real::from(353_553) / Real::from(500_000))?);
/// let compare = || nearby.cmp_by_refinement(&root);
///
/// let cancelled = CancellationToken::new();
/// cancelled.cancel();
/// let attempt = evaluate_with_cancellable_budget(
///     PredicatePolicy::STRICT,
///     WorkBudget::UNLIMITED,
///     &cancelled,
///     compare,
/// );
/// assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
///
/// let retry = evaluate_with_cancellable_budget(
///     PredicatePolicy::STRICT,
///     WorkBudget::UNLIMITED,
///     &CancellationToken::new(),
///     compare,
/// );
/// assert!(retry.result?.certified().is_some());
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn evaluate_with_cancellable_budget<T>(
    policy: hyperlimit::PredicatePolicy,
    budget: crate::WorkBudget,
    cancellation: &crate::CancellationToken,
    evaluate: impl FnOnce() -> T,
) -> crate::BudgetOutcome<Provisional<T>> {
    hypersolve::work_budget::with_cancellable_budget(budget, cancellation, || {
        evaluate_under(policy, evaluate)
    })
}

/// Resolve the policy for a principal operation on this thread. A preview
/// supplies tolerances and a base policy. A provisional scope enables the
/// terminal with or without a preview. A strict topology scope suppresses both.
pub(crate) fn principal_context() -> CurveContext {
    let provisional = PRINCIPAL_POLICY.get() == PrincipalPolicy::Provisional;
    match ACTIVE_PREVIEW_CONTEXT.with(Cell::get) {
        Some(_) if provisional => CurveContext::APPROXIMATE_512.with_edge_preview(),
        Some(preview) => preview,
        None if provisional => CurveContext::APPROXIMATE_512,
        None => CurveContext::STRICT,
    }
}

/// Temporarily suppress terminal approximation on this thread.
struct StrictPredicatePass {
    /// Terminal suppression to restore on exit.
    prior: bool,
}

/// Limit speculative exact work while testing a cheaper dispatch path.
struct BoundedExactPredicatePass {
    /// Previous bounded-pass flag to restore on exit.
    prior: bool,
}

impl BoundedExactPredicatePass {
    /// Enter a bounded exact pass and save its previous state.
    fn begin() -> Self {
        Self {
            prior: BOUNDED_EXACT_PREDICATE_PASS.with(|active| active.replace(true)),
        }
    }
}

impl Drop for BoundedExactPredicatePass {
    /// Restore the enclosing pass’s work mode on this thread.
    fn drop(&mut self) {
        BOUNDED_EXACT_PREDICATE_PASS.with(|active| active.set(self.prior));
    }
}

impl StrictPredicatePass {
    /// Enter a strict predicate pass and save its previous state.
    fn begin() -> Self {
        Self {
            prior: STRICT_PREDICATE_PASS.with(|active| active.replace(true)),
        }
    }
}

impl Drop for StrictPredicatePass {
    /// Restore the enclosing pass’s terminal permission.
    fn drop(&mut self) {
        STRICT_PREDICATE_PASS.with(|active| active.set(self.prior));
    }
}

/// Observe terminal consumption during one synchronous operation. Nested
/// observations contribute to their caller. An outermost receipt ends with
/// the operation that produced it.
struct OperationObservation {
    /// Enclosing consumption state to restore when the current operation exits.
    prior: Option<bool>,
}

impl OperationObservation {
    /// Start a local observation with no terminal consumed yet.
    fn begin() -> Self {
        Self {
            prior: APPROXIMATE_512_CONSUMED.with(|current| current.replace(Some(false))),
        }
    }

    /// Read the local receipt before dropping this frame and restoring its parent.
    fn finish(self) -> CurveCertainty {
        if APPROXIMATE_512_CONSUMED.with(Cell::get) == Some(true) {
            CurveCertainty::Approximate512Consumed
        } else {
            CurveCertainty::Certified
        }
    }
}

impl Drop for OperationObservation {
    /// Propagate consumption to an enclosing observation on success, error or unwind.
    /// With no enclosing state, the returned receipt is the sole owner of the decision.
    fn drop(&mut self) {
        APPROXIMATE_512_CONSUMED.with(|current| {
            current.set(self.prior.map(|prior| prior || current.get() == Some(true)));
        });
    }
}

/// Restore preview tolerances and the policy context together when a preview scope exits.
struct PreviewFrame {
    /// Saved thresholds, including absence outside a preview.
    prior: Option<PreviewTolerance>,
    /// Policy paired with the saved thresholds.
    prior_context: Option<CurveContext>,
    /// Whether restoration is still needed.
    active: bool,
}

impl PreviewFrame {
    /// Temporarily remove both preview settings for a policy-explicit operation.
    fn suspend() -> Self {
        Self {
            prior: ACTIVE_PREVIEW_TOLERANCE.with(Cell::take),
            prior_context: ACTIVE_PREVIEW_CONTEXT.with(Cell::take),
            active: true,
        }
    }

    /// Install both display tolerances and their owning predicate context.
    fn begin(tolerance: PreviewTolerance, context: CurveContext) -> Self {
        Self {
            prior: ACTIVE_PREVIEW_TOLERANCE.with(|active| active.replace(Some(tolerance))),
            prior_context: ACTIVE_PREVIEW_CONTEXT.with(|active| active.replace(Some(context))),
            active: true,
        }
    }

    /// Restore the two saved preview settings exactly once.
    fn restore(&mut self) {
        if self.active {
            ACTIVE_PREVIEW_TOLERANCE.with(|active| active.set(self.prior));
            ACTIVE_PREVIEW_CONTEXT.with(|active| active.set(self.prior_context));
            self.active = false;
        }
    }
}

impl Drop for PreviewFrame {
    /// Restore the enclosing tolerances and policy on every exit path.
    fn drop(&mut self) {
        self.restore();
    }
}

/// Aggregate certainty consumed by a completed curve operation.
#[repr(u8)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum CurveCertainty {
    /// Every topology decision was exact or certified.
    Certified,
    /// At least one decision consumed Hyperlimit's policy-authorized 512-bit terminal.
    Approximate512Consumed,
}

/// A completed curve operation paired with its aggregate predicate certainty.
#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) struct CurveOutcome<T> {
    /// Completed operation value.
    pub value: T,
    /// Weakest certainty consumed while producing `value`.
    pub certainty: CurveCertainty,
}

impl<T> CurveOutcome<T> {
    /// Associate a completed kernel value with the observed predicate certainty.
    pub(crate) const fn new(value: T, certainty: CurveCertainty) -> Self {
        Self { value, certainty }
    }

    /// Project the payload under its existing receipt. Kernel callers use this for structural
    /// conversions. Predicate work requiring new evidence belongs inside an observed operation.
    #[inline]
    pub fn map<U>(self, map: impl FnOnce(T) -> U) -> CurveOutcome<U> {
        CurveOutcome::new(map(self.value), self.certainty)
    }

    /// Consume the outcome and return its value.
    #[inline]
    pub fn into_value(self) -> T {
        self.value
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
/// Finite nonnegative thresholds available only during explicit preview evaluation.
pub(crate) struct PreviewTolerance {
    /// Absolute tolerance in model coordinate units.
    pub(crate) absolute: f64,
    /// Dimensionless tolerance scaled by the consuming preview calculation.
    pub(crate) relative: f64,
}

/// Explicit lossy edge-preview adapter.
///
/// Preview tolerances may recover finite display evidence from rounded input,
/// but they never authorize exact topology or replacement geometry. The
/// adapter scopes its tolerances only for the synchronous operation passed to
/// [`Self::evaluate`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePreviewOptions {
    /// Base predicate policy selected for this preview adapter.
    context: CurveContext,
    /// Validated tolerances installed for the duration of the preview callback.
    tolerance: PreviewTolerance,
}

impl CurvePreviewOptions {
    /// Construct validated preview options around an immutable topology context.
    pub(crate) fn try_new(
        context: CurveContext,
        absolute_tolerance: f64,
        relative_tolerance: f64,
    ) -> crate::CurveResult<Self> {
        if !absolute_tolerance.is_finite()
            || !relative_tolerance.is_finite()
            || absolute_tolerance < 0.0
            || relative_tolerance < 0.0
        {
            return Err(crate::CurveError::InvalidPreviewOptions);
        }
        Ok(Self {
            context,
            tolerance: PreviewTolerance {
                absolute: absolute_tolerance,
                relative: relative_tolerance,
            },
        })
    }

    /// Construct strict-predicate preview options. Both tolerances must be finite and nonnegative.
    pub fn try_strict(
        absolute_tolerance: f64,
        relative_tolerance: f64,
    ) -> crate::CurveResult<Self> {
        Self::try_new(CurveContext::STRICT, absolute_tolerance, relative_tolerance)
    }

    /// Construct approximate-512 preview options. Both tolerances must be finite and nonnegative.
    pub fn try_approximate_512(
        absolute_tolerance: f64,
        relative_tolerance: f64,
    ) -> crate::CurveResult<Self> {
        Self::try_new(
            CurveContext::APPROXIMATE_512,
            absolute_tolerance,
            relative_tolerance,
        )
    }

    /// Whether this preview requests the 512-bit terminal. The active
    /// principal policy and strict predicate passes control its use.
    pub const fn is_approximate_512(self) -> bool {
        self.context.selects_approximate_512()
    }

    /// Return the absolute finite preview tolerance.
    pub const fn absolute_tolerance(self) -> f64 {
        self.tolerance.absolute
    }

    /// Return the relative finite preview tolerance.
    pub const fn relative_tolerance(self) -> f64 {
        self.tolerance.relative
    }

    /// Evaluate one synchronous lossy preview operation.
    ///
    /// Principal operations called inside `evaluate` run under this adapter's
    /// edge-preview context. A [`provisional`] scope can enable the
    /// terminal even for a strict preview. The result is preview evidence. It must
    /// not be retained as certified topology or exact construction provenance.
    /// Inside [`with_strict_topology`] the callback runs with preview disabled.
    pub fn evaluate<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        if PRINCIPAL_POLICY.get() == PrincipalPolicy::StrictTopology {
            return evaluate();
        }
        let context = self.context.with_edge_preview();
        let _frame = PreviewFrame::begin(self.tolerance, context);
        // A preview supplies policy and tolerances to the callback. Share an
        // existing receipt, including any terminals its caller already used.
        let _observation = APPROXIMATE_512_CONSUMED
            .with(|state| state.get().is_none().then(OperationObservation::begin));
        evaluate()
    }
}

#[cold]
#[inline(never)]
/// Read the active preview thresholds on this thread, if any.
pub(crate) fn preview_tolerance() -> Option<PreviewTolerance> {
    ACTIVE_PREVIEW_TOLERANCE.with(Cell::get)
}

impl CurveContext {
    /// Topology accepts only certified predicate decisions.
    pub const STRICT: Self = Self(0);

    /// Topology may consume Hyperlimit's terminal 512-bit interpretation.
    pub const APPROXIMATE_512: Self = Self(APPROXIMATE_512_CONTEXT);

    /// Return the selected Hyperlimit predicate policy.
    pub fn predicate_policy(self) -> hypersolve::PredicatePolicy {
        if !self.permits_approximate_512() {
            hypersolve::PredicatePolicy::STRICT
        } else {
            hypersolve::PredicatePolicy::APPROXIMATE_512
        }
    }

    #[inline]
    /// Test terminal permission after accounting for a nested strict predicate pass.
    pub(crate) fn permits_approximate_512(&self) -> bool {
        self.selects_approximate_512() && !STRICT_PREDICATE_PASS.with(Cell::get)
    }

    /// Returns whether this operation selected APPROXIMATE_512, including
    /// while a STRICT pass suppresses the terminal. This retains the object's
    /// replay policy identity; work budgets are explicit and independent.
    /// Consuming approximation requires [`Self::permits_approximate_512`].
    #[inline]
    pub(crate) const fn selects_approximate_512(&self) -> bool {
        self.0 & APPROXIMATE_512_CONTEXT != 0
    }

    /// Evaluate one complete kernel pass with terminal approximation disabled
    /// while retaining this context's object-replay authority.
    pub(crate) fn strict_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        if self.0 & APPROXIMATE_512_CONTEXT == 0 {
            return evaluate();
        }
        let _pass = StrictPredicatePass::begin();
        evaluate()
    }

    /// Evaluate one bounded exact dispatch pass before permitting either an
    /// unbounded algebraic promotion or an APPROXIMATE_512 terminal. This is
    /// policy-neutral: STRICT remains STRICT, and retained-object replay keeps
    /// the caller's original policy identity.
    pub(crate) fn bounded_exact_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        let _strict = StrictPredicatePass::begin();
        let _bounded = BoundedExactPredicatePass::begin();
        evaluate()
    }

    /// Whether this pass explicitly limits exact predicate work. A complete
    /// strict pass may suppress approximation while still requiring exact
    /// refinement; that alone does not impose this speculative budget.
    #[inline]
    pub(crate) fn has_bounded_exact_predicate_budget(&self) -> bool {
        BOUNDED_EXACT_PREDICATE_PASS.with(Cell::get)
    }

    /// Set the preview bit while retaining the existing terminal policy.
    const fn with_edge_preview(self) -> Self {
        Self(self.0 | EDGE_PREVIEW_CONTEXT)
    }

    #[inline]
    /// Require both the preview bit and an active thread-local tolerance.
    pub(crate) fn is_edge_preview(&self) -> bool {
        self.0 & EDGE_PREVIEW_CONTEXT != 0 && preview_tolerance().is_some()
    }

    #[track_caller]
    /// Mark a terminal decision or replay as consumed by the current observation.
    pub(crate) fn observe_approximate_512(&self) {
        debug_assert!(
            !STRICT_PREDICATE_PASS.with(Cell::get),
            "a strict predicate pass cannot consume APPROXIMATE_512"
        );
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_APPROXIMATE_CONSUMPTION").is_some() {
            let caller = std::panic::Location::caller();
            eprintln!(
                "approximate-512 consumed caller={}:{}",
                caller.file(),
                caller.line(),
            );
        }
        APPROXIMATE_512_CONSUMED.with(|consumed| consumed.set(Some(true)));
    }

    /// Consume retained evidence in this observation only if the active pass permits its certainty.
    pub(crate) fn consume_certainty(&self, certainty: CurveCertainty) -> bool {
        if certainty == CurveCertainty::Certified {
            return true;
        }
        if !self.permits_approximate_512() {
            return false;
        }
        self.observe_approximate_512();
        true
    }

    /// Returns the weakest policy actually consumed by retained construction
    /// up to this point in the active composite operation.
    ///
    /// Requesting `APPROXIMATE_512` does not by itself weaken an exact object.
    /// Only a terminal decision observed before the object is published binds
    /// that object to the approximate policy.
    pub(crate) fn retained_object_policy(&self) -> Self {
        if self.0 & APPROXIMATE_512_CONTEXT != 0
            && APPROXIMATE_512_CONSUMED.with(Cell::get) != Some(true)
        {
            self.strict_counterpart()
        } else {
            *self
        }
    }

    /// Retains both the current construction decisions and the replay
    /// requirements of its already-validated dependencies. A certified local
    /// computation cannot upgrade an approximate input's evidence.
    pub(crate) fn retained_object_policy_with_dependencies(
        &self,
        dependencies: impl IntoIterator<Item = Self>,
    ) -> Self {
        let retained = self.retained_object_policy();
        if dependencies
            .into_iter()
            .any(|dependency| !retained.accepts_retained_policy(dependency))
        {
            *self
        } else {
            retained
        }
    }

    #[track_caller]
    /// Return a decision admitted by this consumer. Replaying a terminal
    /// requires current permission and qualifies the receiving observation.
    /// An unknown or inadmissible decision supplies no value.
    pub(crate) fn consume_predicate<T>(
        &self,
        outcome: hypersolve::PredicateOutcome<T>,
    ) -> Option<T> {
        match outcome {
            hypersolve::PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                if certainty == hypersolve::PredicateCertainty::Approximate
                    && !self.consume_certainty(CurveCertainty::Approximate512Consumed)
                {
                    return None;
                }
                Some(value)
            }
            hypersolve::PredicateOutcome::Unknown { .. } => None,
        }
    }

    /// Remove terminal permission while preserving the edge-preview bit.
    pub(crate) const fn strict_counterpart(&self) -> Self {
        Self(self.0 & EDGE_PREVIEW_CONTEXT)
    }

    /// Whether this requested policy may replay an object retained under
    /// `retained`. Certified STRICT evidence remains valid for an
    /// APPROXIMATE_512 caller; approximate construction evidence never
    /// answers a STRICT request.
    #[inline]
    pub(crate) const fn accepts_retained_policy(&self, retained: Self) -> bool {
        retained.0 == self.0 || retained.0 == self.strict_counterpart().0
    }

    /// Consume a retained image policy for a geometric decision. A qualified
    /// dependency needs terminal permission in this pass and contributes to
    /// the enclosing observation even when the decision uses shared storage.
    pub(crate) fn consume_retained_policy(&self, retained: Self) -> Classification<()> {
        if !self.accepts_retained_policy(retained) {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
        if retained.selects_approximate_512() {
            if !self.permits_approximate_512() {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
            self.observe_approximate_512();
        }
        Classification::Decided(())
    }

    /// Reject an incompatible caller before checking the shared work scope.
    /// If work remains, replay the stored qualification in this observation.
    /// A forced strict pass can still decline an otherwise compatible request.
    pub(crate) fn admit_retained_policy(
        &self,
        retained: Self,
    ) -> crate::CurveResult<Classification<()>> {
        self.validate_retained_policy(retained)?;
        decided!(decided_after_work(()), Ok);
        Ok(self.consume_retained_policy(retained))
    }

    /// Validates replay admissibility without treating a policy mismatch as
    /// malformed geometry. The consumer still owns certainty observation for
    /// the retained decisions it actually uses.
    pub(crate) const fn validate_retained_policy(&self, retained: Self) -> crate::CurveResult<()> {
        if self.accepts_retained_policy(retained) {
            Ok(())
        } else {
            Err(crate::CurveError::IncompatiblePredicatePolicy)
        }
    }
}

/// One retained result from a bounded, policy-aware operation cache.
///
/// A strict blocker may later be paired with an approximate result. Certified
/// values and invalid inputs need only one slot because they answer both
/// policies identically.
#[derive(Clone, Debug)]
pub(crate) enum PolicyResultCacheEntry<T> {
    /// Certified value reusable by either policy.
    Decided(
        /// Completed certified value.
        T,
    ),
    /// Error established on the strict path, including its operation and family.
    Invalid(
        /// Strict operation error with its diagnostic context.
        Box<ExactCurveError>,
    ),
    /// Strict evaluation stopped here. An approximate caller can still try its own pass.
    StrictBlocked(
        /// Original strict operation and uncertainty reason.
        ExactCurveBlocker,
    ),
    /// Separate strict and approximate outcomes for the same key.
    Approximate512(
        /// Shared-key fallback outcome and strict blocker.
        Box<ApproximateResult<T>>,
    ),
}

/// Retain both policy paths when an approximate evaluation follows a strict blocker.
#[derive(Clone, Debug)]
pub(crate) struct ApproximateResult<T> {
    /// The exact decision still unavailable to strict callers.
    strict_blocker: ExactCurveBlocker,
    /// The attempted result and the terminals consumed in obtaining it, including on failure.
    result: Provisional<ExactCurveResult<T>>,
}

impl<T> PolicyResultCacheEntry<T> {
    /// Run the fallback outside the cache lock, observing its local certainty even on error.
    fn evaluate_fallback(
        strict_blocker: ExactCurveBlocker,
        evaluate: impl FnOnce() -> ExactCurveResult<T>,
    ) -> Classification<Self> {
        crate::storage::boxed(ApproximateResult {
            strict_blocker,
            result: Provisional::observe(evaluate),
        })
        .map(Self::Approximate512)
    }
}

/// Lazily allocated keyed entries with FIFO eviction at the caller’s positive capacity.
pub(crate) type BoundedPolicyResultCache<K, T> =
    OnceLock<Mutex<Vec<(K, PolicyResultCacheEntry<T>)>>>;

/// Resolve and retain one exact operation result in a small keyed cache.
///
/// Expensive evaluation runs outside the cache mutex. On a cache miss
/// without a work scope, an approximate request first tries strict evaluation.
/// Work and storage blockers prevent fallback. Active previews and bounded
/// dispatch passes bypass the cache. Explicit work scopes may reuse retained
/// results, but evaluate misses directly under the requested policy without
/// inserting entries. A denied scope blocks replay and a denial during evaluation
/// takes precedence over its result. Nested principal queries use the policy of the
/// attempt whose result will be retained. A refused diagnostic box, fallback
/// record or entry buffer blocks the operation without publishing the new
/// key or overwriting a retained strict blocker.
pub(crate) fn resolve_bounded_cached_result<K, T>(
    cache: &BoundedPolicyResultCache<K, T>,
    key: K,
    capacity: usize,
    policy: &CurveContext,
    operation: CurveOperation2,
    family: CurveFamily2,
    mut evaluate: impl FnMut(&K, &CurveContext) -> ExactCurveResult<T>,
) -> ExactCurveResult<T>
where
    K: PartialEq,
    T: Clone,
{
    debug_assert!(capacity > 0);
    let check_work = || ExactCurveError::decided_for(operation, family, decided_after_work(()));
    check_work()?;
    if policy.is_edge_preview() || policy.has_bounded_exact_predicate_budget() {
        let result = evaluate(&key, policy);
        check_work()?;
        return result;
    }

    let entries = cache.get_or_init(|| Mutex::new(Vec::new()));
    let cached_strict_blocker = {
        let entries = entries.lock().expect("policy result cache mutex poisoned");
        let cached = entries
            .iter()
            .find(|(retained_key, _)| retained_key == &key)
            .map(|(_, entry)| entry);
        check_work()?;
        match cached {
            Some(PolicyResultCacheEntry::StrictBlocked(strict_blocker))
                if policy.permits_approximate_512() =>
            {
                Some(*strict_blocker)
            }
            Some(entry) => return replay_cached_result(entry, policy),
            None => None,
        }
    };

    let mut attempt = |context: &CurveContext| {
        let result = evaluate_without_preview(context, |context| evaluate(&key, context));
        check_work()?;
        result
    };

    if hypersolve::work_budget::is_active() {
        return attempt(policy);
    }

    let resolved = match cached_strict_blocker {
        Some(strict_blocker) => {
            PolicyResultCacheEntry::evaluate_fallback(strict_blocker, || attempt(policy))
        }
        None if policy.permits_approximate_512() => {
            let strict = attempt(&policy.strict_counterpart());
            match strict {
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason().is_resource_failure() =>
                {
                    return Err(ExactCurveError::Blocked(blocker));
                }
                Err(ExactCurveError::Blocked(blocker)) => {
                    PolicyResultCacheEntry::evaluate_fallback(blocker, || attempt(policy))
                }
                result => retain_strict_result(result),
            }
        }
        None => retain_strict_result(attempt(policy)),
    };

    let resolved = ExactCurveError::decided_for(operation, family, resolved)?;
    let resource_blocked = match &resolved {
        PolicyResultCacheEntry::StrictBlocked(blocker) => blocker.reason().is_resource_failure(),
        PolicyResultCacheEntry::Approximate512(resolved) => matches!(
            resolved.result.as_unverified(),
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason().is_resource_failure()
        ),
        _ => false,
    };
    if resource_blocked {
        return replay_cached_result(&resolved, policy);
    }

    let mut entries = entries.lock().expect("policy result cache mutex poisoned");
    if let Some((_, entry)) = entries
        .iter_mut()
        .find(|(retained_key, _)| retained_key == &key)
    {
        if matches!(
            (&*entry, &resolved),
            (
                PolicyResultCacheEntry::StrictBlocked(_),
                PolicyResultCacheEntry::Approximate512(_)
            )
        ) {
            *entry = resolved;
        }
        return replay_cached_result(entry, policy);
    }
    if entries.len() == capacity {
        let _ = entries.remove(0);
    }
    ExactCurveError::decided_for(
        operation,
        family,
        crate::storage::push(&mut entries, (key, resolved)),
    )?;
    replay_cached_result(
        &entries.last().expect("a policy result was retained").1,
        policy,
    )
}

#[inline]
/// Store a completed strict evaluation in its matching value, invalid-input or blocker variant.
fn retain_strict_result<T>(
    result: ExactCurveResult<T>,
) -> Classification<PolicyResultCacheEntry<T>> {
    match result {
        Ok(value) => Classification::Decided(PolicyResultCacheEntry::Decided(value)),
        Err(error @ ExactCurveError::Invalid { .. }) => {
            crate::storage::boxed(error).map(PolicyResultCacheEntry::Invalid)
        }
        Err(ExactCurveError::Blocked(blocker)) => {
            Classification::Decided(PolicyResultCacheEntry::StrictBlocked(blocker))
        }
    }
}

#[inline]
/// Replay the requested policy’s result, recording the cached fallback’s certainty even when it failed.
fn replay_cached_result<T: Clone>(
    entry: &PolicyResultCacheEntry<T>,
    policy: &CurveContext,
) -> ExactCurveResult<T> {
    match entry {
        PolicyResultCacheEntry::Decided(value) => Ok(value.clone()),
        PolicyResultCacheEntry::Invalid(error) => Err((**error).clone()),
        PolicyResultCacheEntry::StrictBlocked(blocker) => Err(ExactCurveError::Blocked(*blocker)),
        PolicyResultCacheEntry::Approximate512(resolved) if policy.permits_approximate_512() => {
            if !resolved.result.is_certified() {
                policy.observe_approximate_512();
            }
            resolved.result.as_unverified().clone()
        }
        PolicyResultCacheEntry::Approximate512(resolved) => {
            Err(ExactCurveError::Blocked(resolved.strict_blocker))
        }
    }
}

/// Clone-shared carrier cache with separate certified and approximate slots.
///
/// A successful strict computation may answer either policy. An
/// approximate-512 computation retains the strict blocker beside its value so
/// a later strict operation cannot consume the weaker fact. Separate
/// `OnceLock`s permit independently obtained certified construction evidence
/// to upgrade the cache without replacing or synchronizing mutable carrier
/// state.
#[derive(Debug)]
pub(crate) struct PolicyClassificationCache<T> {
    /// Independently proved value, preferred under either policy when present.
    certified: OnceLock<T>,
    /// Fallback decision paired with the reason the strict attempt stopped.
    approximate_512: OnceLock<(T, UncertaintyReason)>,
}

impl<T> PolicyClassificationCache<T> {
    /// Create empty storage. The first decided result supplies the cache’s evidence.
    pub(crate) const fn new() -> Self {
        Self {
            certified: OnceLock::new(),
            approximate_512: OnceLock::new(),
        }
    }

    /// Publish exact evidence once. Readers prefer it to a previously retained approximate decision.
    pub(crate) fn certify(&self, value: T) {
        let _ = self.certified.set(value);
    }

    /// Borrow a retained certified value, if one has been published.
    pub(crate) fn certified(&self) -> Option<&T> {
        self.certified.get()
    }

    #[cfg(test)]
    /// Check that no completed evidence was published by the attempted evaluation.
    pub(crate) fn is_empty(&self) -> bool {
        self.certified.get().is_none() && self.approximate_512.get().is_none()
    }
}

/// Compact policy-aware cache for immutable evaluations.
///
/// The optional reason records that the value required an approximate-512
/// terminal and preserves the strict blocker in the same `OnceLock`. A cache
/// may be seeded with certified construction evidence before its owner is
/// published, but unlike [`PolicyClassificationCache`] it cannot later be
/// upgraded after an approximate value has been retained.
#[derive(Debug)]
pub(crate) struct PolicyEvaluationCache<T> {
    /// First retained value and its optional strict blocker. Later queries reuse this slot.
    resolved: OnceLock<(T, Option<UncertaintyReason>)>,
}

impl<T> PolicyEvaluationCache<T> {
    /// Create empty storage. The first decided result supplies the cache’s evidence.
    pub(crate) const fn new() -> Self {
        Self {
            resolved: OnceLock::new(),
        }
    }

    /// Borrow a retained certified value, if one has been published.
    pub(crate) fn certified(&self) -> Option<&T> {
        self.resolved
            .get()
            .and_then(|(value, reason)| reason.is_none().then_some(value))
    }

    /// Initialize an unpublished carrier with a known certified value.
    pub(crate) fn seed_certified(&self, value: T) {
        let seeded = self.resolved.set((value, None));
        debug_assert!(
            seeded.is_ok(),
            "an immutable evaluation cache is seeded only before publication"
        );
    }

    #[cfg(test)]
    /// Check that no completed evidence was published by the attempted evaluation.
    pub(crate) fn is_empty(&self) -> bool {
        self.resolved.get().is_none()
    }
}

/// Evaluate one publishable carrier fact under its requested predicate policy.
/// The stored slots can retain a certified proof or an observed terminal fallback.
/// Both the explicit context and nested principal queries must exclude preview signs.
pub(crate) fn evaluate_carrier_fact<T, E>(
    context: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<Classification<T>, E> {
    decided!(decided_after_work(()), Ok);
    evaluate_without_preview(context, evaluate).map(classification_after_work)
}

/// Run a cacheable attempt with matching explicit and principal policies so nested
/// operations cannot consume a preview sign or an enclosing provisional terminal.
fn evaluate_without_preview<T>(
    context: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> T,
) -> T {
    let base = CurveContext(context.0 & !EDGE_PREVIEW_CONTEXT);
    if principal_context() == base {
        evaluate(&base)
    } else {
        evaluate_under(base.predicate_policy(), || evaluate(&base)).into_unverified()
    }
}

#[inline]
/// Reuse the immutable slot under the requested policy or populate it on a decided evaluation.
pub(crate) fn resolve_cached_evaluation<'a, T, E>(
    cache: &'a PolicyEvaluationCache<T>,
    policy: &CurveContext,
    evaluate: impl FnMut(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<Classification<&'a T>, E> {
    decided!(decided_after_work(()), Ok);
    if let Some(resolved) = cache.resolved.get() {
        return Ok(classify_cached_evaluation(resolved, policy));
    }
    resolve_uncached_evaluation(cache, policy, evaluate)
}

#[cold]
#[inline(never)]
/// Try the strict evaluation first. Propagate resource failure before fallback and reuse the winning published slot.
fn resolve_uncached_evaluation<'a, T, E>(
    cache: &'a PolicyEvaluationCache<T>,
    policy: &CurveContext,
    mut evaluate: impl FnMut(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<Classification<&'a T>, E> {
    let mut evaluate = |context: &CurveContext| evaluate_carrier_fact(context, &mut evaluate);
    let resolved = if policy.permits_approximate_512() {
        match evaluate(&policy.strict_counterpart())? {
            Classification::Decided(value) => (value, None),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(strict_reason) => match evaluate(policy)? {
                Classification::Decided(value) => (value, Some(strict_reason)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
        }
    } else {
        match evaluate(policy)? {
            Classification::Decided(value) => (value, None),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    };
    let _ = cache.resolved.set(resolved);
    Ok(classify_cached_evaluation(
        cache
            .resolved
            .get()
            .expect("a decided policy evaluation was retained"),
        policy,
    ))
}

#[inline(always)]
/// Return a certified value freely. A fallback value requires terminal permission and records its consumption.
fn classify_cached_evaluation<'a, T>(
    resolved: &'a (T, Option<UncertaintyReason>),
    policy: &CurveContext,
) -> Classification<&'a T> {
    let (value, strict_reason) = resolved;
    match strict_reason {
        None => Classification::Decided(value),
        Some(reason) if policy.permits_approximate_512() => {
            policy.observe_approximate_512();
            Classification::Decided(value)
        }
        Some(reason) => Classification::Uncertain(*reason),
    }
}

#[inline]
/// Prefer the certified slot. Replay a fallback value or its strict blocker according to the active policy.
pub(crate) fn resolve_cached_classification<'a, T, E>(
    cache: &'a PolicyClassificationCache<T>,
    policy: &CurveContext,
    evaluate: impl FnMut(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<Classification<&'a T>, E> {
    decided!(decided_after_work(()), Ok);
    if let Some(value) = cache.certified.get() {
        return Ok(Classification::Decided(value));
    }

    if policy.permits_approximate_512() {
        if let Some((value, _)) = cache.approximate_512.get() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(value));
        }
    } else if let Some((_, strict_reason)) = cache.approximate_512.get() {
        return Ok(Classification::Uncertain(*strict_reason));
    }
    resolve_uncached_classification(cache, policy, evaluate)
}

#[cold]
#[inline(never)]
/// Fill the appropriate slot after a decided evaluation. Resource limits end the attempt before any retry.
fn resolve_uncached_classification<'a, T, E>(
    cache: &'a PolicyClassificationCache<T>,
    policy: &CurveContext,
    mut evaluate: impl FnMut(&CurveContext) -> Result<Classification<T>, E>,
) -> Result<Classification<&'a T>, E> {
    let mut evaluate = |context: &CurveContext| evaluate_carrier_fact(context, &mut evaluate);
    if policy.permits_approximate_512() {
        match evaluate(&policy.strict_counterpart())? {
            Classification::Decided(value) => {
                let _ = cache.certified.set(value);
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(strict_reason) => match evaluate(policy)? {
                Classification::Decided(value) => {
                    let _ = cache.approximate_512.set((value, strict_reason));
                    policy.observe_approximate_512();
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
        }
    } else {
        if let Some((_, strict_reason)) = cache.approximate_512.get() {
            return Ok(Classification::Uncertain(*strict_reason));
        }
        match evaluate(policy)? {
            Classification::Decided(value) => {
                let _ = cache.certified.set(value);
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    if let Some(value) = cache.certified.get() {
        Ok(Classification::Decided(value))
    } else if policy.permits_approximate_512() {
        Ok(Classification::Decided(
            &cache
                .approximate_512
                .get()
                .expect("a decided approximate classification was retained")
                .0,
        ))
    } else {
        unreachable!("a decided strict classification was retained")
    }
}

/// Preserve a stopped solver's work or storage reason at a curve query.
/// A successful optional result may still decline a geometric shortcut.
pub(crate) fn polynomial_proof<T>(
    proof: Result<T, hypersolve::PolynomialProofError>,
) -> Classification<T> {
    Classification::from(proof.map_err(hypersolve::PolynomialProofError::reason))
}

/// Return a shared work blocker if the callback exhausted the scope before producing its classification.
pub(crate) fn classification_after_work<T>(value: Classification<T>) -> Classification<T> {
    if hypersolve::work_budget::exhaustion().is_some() {
        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
    } else {
        value
    }
}

/// Poll a hot traversal that has no value to publish yet. The common
/// unscoped case only reads the thread-local flag. An active scope uses
/// the same cancellation and exhaustion check as final publication.
#[inline]
pub(crate) fn poll_work() -> Classification<()> {
    if hypersolve::work_budget::is_active() {
        decided_after_work(())
    } else {
        Classification::Decided(())
    }
}

/// Check for denied work before invoking a classification and again before
/// publishing its result. The callback can still poll inside a long loop.
/// Neither check charges units or changes predicate policy.
pub(crate) fn classify_with_work<T>(
    classify: impl FnOnce() -> Classification<T>,
) -> Classification<T> {
    decided!(decided_after_work(()));
    classification_after_work(classify())
}

/// Check shared work on entry and publication for a fallible predicate.
/// Keep invalid-input errors distinct from a blocked classification.
pub(crate) fn classify_result_with_work<T, E>(
    classify: impl FnOnce() -> Result<Classification<T>, E>,
) -> Result<Classification<T>, E> {
    decided!(decided_after_work(()), Ok);
    classify().map(classification_after_work)
}

/// Stop a construction at a loop boundary if a shared work limit or
/// cancellation has been observed. A poll does not charge for the next step.
#[inline]
pub(crate) fn check_curve_work() -> crate::CurveResult<()> {
    require_projection(Classification::Decided(()))
}

/// Check shared work before starting a fallible construction and before
/// publishing a successful value, including an empty one. Preserve errors
/// raised by the construction itself. Neither poll consumes work units.
#[inline]
pub(crate) fn curve_result_with_work<T>(
    construct: impl FnOnce() -> crate::CurveResult<T>,
) -> crate::CurveResult<T> {
    check_curve_work()?;
    require_projection(Classification::Decided(construct()?))
}

/// Publish a value from a non-classifying proof only while its shared work scope
/// permits completion. This also applies to an optional proof that found no witness.
pub(crate) fn decided_after_work<T>(value: T) -> Classification<T> {
    classification_after_work(Classification::Decided(value))
}

/// Keep the value of an optional geometric specialization or allow its fallback
/// after an ordinary predicate decline. An explicit storage refusal or exhausted
/// work scope terminates the caller, including when a cheap predicate decided.
pub(crate) fn optional_specialization<T>(
    result: Classification<Option<T>>,
) -> Classification<Option<T>> {
    match classification_after_work(result) {
        Classification::Uncertain(reason) if !reason.is_resource_failure() => {
            Classification::Decided(None)
        }
        result => result,
    }
}

/// Use a decided predicate as optional evidence. An ordinary geometric decline
/// permits another proof, while work and storage refusals stop the operation.
pub(crate) fn optional_predicate<T>(result: Classification<T>) -> Classification<Option<T>> {
    optional_specialization(result.map(Some))
}

/// Require a decision on a `CurveResult` path. Check for a work refusal
/// even on a decided value, then carry any uncertainty as
/// [`crate::CurveError::Blocked`]. No alternate proof is attempted here.
pub(crate) fn require_projection<T>(projection: Classification<T>) -> crate::CurveResult<T> {
    match classification_after_work(projection) {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(crate::CurveError::Blocked { reason }),
    }
}

/// Read an optional predicate in a construction returning `CurveResult`.
/// A geometric decline supplies no witness. Storage and work failures
/// remain blockers so the caller cannot try another algorithm.
pub(crate) fn optional_projection<T>(
    predicate: Classification<T>,
) -> crate::CurveResult<Option<T>> {
    require_projection(optional_predicate(predicate))
}

/// Return work and storage refusals as terminal uncertainty when a nested
/// proof uses the error channel. This lets the consumer report its operation
/// and support without trying a fallback. Preserve all other errors verbatim.
pub(crate) fn classify_resource_errors<T>(
    proof: crate::CurveResult<Classification<T>>,
) -> crate::CurveResult<Classification<T>> {
    match proof {
        Err(crate::CurveError::StorageUnavailable) => Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        )),
        Err(
            crate::CurveError::Blocked { reason }
            | crate::CurveError::UncertainSimilarityTransform { reason },
        ) if reason.is_resource_failure() => Ok(Classification::Uncertain(reason)),
        result => result,
    }
}

/// Recover a blocker, storage refusal or similarity uncertainty on a path that
/// returns only a classification. Other kernel errors mean the attempted
/// representation is unsupported. Only geometric declines allow a retry.
pub(crate) fn projection_failure<T>(error: crate::CurveError) -> Classification<T> {
    Classification::Uncertain(projection_reason(error))
}

/// Retain work, storage and decision failures on a curve path
/// that can report only a reason. Other errors decline the representation.
pub(crate) fn projection_reason(error: crate::CurveError) -> UncertaintyReason {
    match error {
        crate::CurveError::StorageUnavailable => UncertaintyReason::StorageUnavailable,
        crate::CurveError::Blocked { reason }
        | crate::CurveError::UncertainSimilarityTransform { reason } => reason,
        _ => UncertaintyReason::Unsupported,
    }
}

/// Optional projection evidence may decline when an image has no usable
/// representation in that chart. Preserve work or storage denial from
/// either the projection error or the underlying classification.
pub(crate) fn optional_coordinate_proof<T>(
    proof: crate::CurveResult<Classification<T>>,
) -> Classification<Option<T>> {
    optional_predicate(proof.unwrap_or_else(projection_failure))
}

/// Evaluate one kernel operation whose predicate calls use the supplied context.
///
/// `APPROXIMATE_512` follows the same operation once. Hyperlimit performs its
/// certified pipeline before any terminal interpretation, and only a terminal
/// decision actually consumed by the operation weakens the returned certainty.
#[inline(always)]
pub(crate) fn resolve_certified_operation<T, E>(
    policy: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> Result<T, E>,
) -> Result<CurveOutcome<T>, E> {
    if *policy == CurveContext::STRICT {
        return evaluate(&CurveContext::STRICT)
            .map(|value| CurveOutcome::new(value, CurveCertainty::Certified));
    }
    if !policy.permits_approximate_512() {
        return evaluate(policy).map(|value| CurveOutcome::new(value, CurveCertainty::Certified));
    }
    let observation = OperationObservation::begin();
    evaluate(policy).map(|value| CurveOutcome::new(value, observation.finish()))
}

#[inline(always)]
/// Evaluate an infallible kernel under its supplied context, observing terminal use in an approximate pass.
pub(crate) fn resolve_certified_value<T>(
    policy: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> T,
) -> CurveOutcome<T> {
    if *policy == CurveContext::STRICT {
        return CurveOutcome::new(evaluate(&CurveContext::STRICT), CurveCertainty::Certified);
    }
    if !policy.permits_approximate_512() {
        return CurveOutcome::new(evaluate(policy), CurveCertainty::Certified);
    }
    let observation = OperationObservation::begin();
    CurveOutcome::new(evaluate(policy), observation.finish())
}

#[cfg(test)]
mod budget_tests;

#[cfg(test)]
/// Check compact layout and thread-transfer requirements for the policy carriers.
mod layout_tests {
    use super::{CurveCertainty, CurveContext, PolicyResultCacheEntry};
    use crate::ExactCurveResult;

    #[test]
    /// Guard the single-byte policy and receipt representations and the bounded cache entry size.
    fn curve_context_and_certainty_are_one_byte() {
        /// Use trait bounds to require both cross-thread transfer and shared-reference access at compile time.
        fn assert_send_sync<T: Send + Sync>() {}

        assert_send_sync::<CurveContext>();
        assert_eq!(core::mem::size_of::<CurveContext>(), 1);
        assert_eq!(core::mem::size_of::<CurveCertainty>(), 1);
        assert!(
            core::mem::size_of::<PolicyResultCacheEntry<usize>>()
                <= core::mem::size_of::<ExactCurveResult<usize>>()
        );
    }
}

#[cfg(test)]
mod tests;

impl hypersolve::ApproximationPolicy for CurveContext {
    /// Expose policy selection to solver dispatch, including during a strict-first pass.
    fn selects_approximate_512(&self) -> bool {
        Self::selects_approximate_512(self)
    }

    /// Expose current terminal permission to solver dispatch.
    fn permits_approximate_512(&self) -> bool {
        Self::permits_approximate_512(self)
    }

    #[track_caller]
    /// Forward a solver terminal decision to the enclosing curve observation.
    fn observe_approximate_512(&self) {
        Self::observe_approximate_512(self);
    }
}

#[cfg(test)]
/// Check the principal policy visible inside preview and provisional scopes.
mod principal_context_tests {
    use super::*;

    /// Explicit policy changes, nested strict calls and preview adapters must
    /// retain strict topology and restore the preview after return.
    /// On unwinding targets the same guards must survive a panic.
    #[test]
    fn strict_topology_survives_nested_requests_and_restores_preview_on_unwind() {
        let preview = CurvePreviewOptions::try_approximate_512(2.0, 0.5).unwrap();
        preview.evaluate(|| {
            let before = principal_context();
            assert!(before.permits_approximate_512() && before.is_edge_preview());
            let verify_nested = || {
                with_strict_topology(|| {
                    let checked =
                        evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
                            preview.evaluate(|| {
                                assert_eq!(principal_context(), CurveContext::STRICT);
                                assert!(preview_tolerance().is_none());
                                assert!(
                                    !CurveContext::APPROXIMATE_512
                                        .consume_certainty(CurveCertainty::Approximate512Consumed)
                                );
                            })
                        });
                    assert!(checked.is_certified());
                });
                assert_eq!(principal_context(), CurveContext::STRICT);
            };
            with_strict_topology(verify_nested);
            assert_eq!(principal_context(), before);
            assert_eq!(preview_tolerance(), Some(preview.tolerance));
            #[cfg(panic = "unwind")]
            {
                let unwind = std::panic::catch_unwind(|| {
                    with_strict_topology(|| {
                        verify_nested();
                        panic!("unwind the strict topology scope");
                    })
                });
                assert_eq!(
                    unwind.unwrap_err().downcast_ref::<&str>(),
                    Some(&"unwind the strict topology scope")
                );
            }
            assert_eq!(principal_context(), before);
            assert!(before.permits_approximate_512());
            assert_eq!(preview_tolerance(), Some(preview.tolerance));
        });
        assert!(preview_tolerance().is_none());
    }

    #[test]
    /// Nested provisional mode enables the terminal inside a preview and restores the outer policy afterward.
    fn principal_operations_follow_preview_and_provisional_scopes() {
        assert_eq!(principal_context(), CurveContext::STRICT);
        let preview = CurvePreviewOptions::try_strict(1e-7, 1e-7).unwrap();
        preview.evaluate(|| {
            assert!(principal_context().is_edge_preview());
            assert!(!principal_context().selects_approximate_512());
            let _ = provisional(|| {
                assert!(principal_context().is_edge_preview());
                assert!(principal_context().selects_approximate_512());
            });
        });
        assert_eq!(principal_context(), CurveContext::STRICT);
        let _ = provisional(|| {
            assert_eq!(principal_context(), CurveContext::APPROXIMATE_512);
        });
    }
}
