//! Shared work accounting for one synchronous exact computation.
//!
//! A budget limits admitted root-subdivision and algebraic-promotion attempts.
//! It does not select a predicate policy or permit approximation. Exhaustion
//! is a resource failure, not a proof that a value is zero or unsupported.
//!
//! These units count algorithmic work, not elapsed time, bytes, or scalar
//! arithmetic. A single admitted attempt can still manipulate large exact
//! coefficients. Only instrumented paths participate; this is not yet a
//! whole-solver resource bound. Callers must not infer a hard time limit from
//! the counters. Work outside a budget keeps its existing behavior.
//!
//! Current instrumentation includes native univariate Sturm isolation,
//! Bernstein subdivision, singleton and represented-root sign-change refinement, tensor-image
//! promotion, and Hypercurve's Bernstein/Sturm parameter subdivisions, native
//! recursive-field refinements, and selected-fiber/local-field promotions.
//! The shared ordered-field Bernstein isolator, selected-fiber Sturm isolator,
//! reusable fiber-root refiner, and retained local-field root refinements also
//! participate. The rational interval Bernstein sign filter charges one
//! refinement for a split of both bounds together. Hypercurve also charges
//! each split of its exact polynomial controls in the fiber sign fallback.
//! A failed sign filter can consume work before projection starts.
//! Complete ordered-field Sturm discovery charges each dyadic
//! subdivision, including exclusion of separately emitted exact roots.
//! Its root counts and coefficient arithmetic are not bounded by that counter.
//! Reusable Sturm chains and polynomial nonnegativity certificates are outside
//! these counters, including the latter's sign-cell subdivisions. A zero
//! refinement receipt is not evidence that those computations did no work.
//! Polynomial, rational, and binary represented-root images charge
//! their eliminant constructions; rational maps can reuse a cached eliminant
//! without a new promotion charge. Constant and affine shortcuts need no
//! promotion units. Selected-fiber polynomial-image norms, bivariate quotient
//! norms, tagged tensor-fiber projections, bivariate system resultants,
//! constrained tensor-axis resultants, fixed-rank three/four-variable norms,
//! their subresultants, selected polynomial-field extension validation,
//! bivariate cofactor parameter lifts, common-component
//! discovery, and axis-factor extraction also participate.
//! [Ordered-field elimination](crate::ordered_field_resultant_bivariate) charges
//! one promotion even for an empty grid. Its bounded wrappers check matrix
//! admission first and count field calls separately. Polling for cancellation
//! between coefficient callbacks spends no additional promotion units.
//! Bivariate finite-fiber topology charges its construction entry, its existing
//! projection/fiber operations, and connection-strip or outer-separator
//! refinement attempts. Reusing a topology for a rational slice charges only
//! the root work actually required; its earlier graph proof is not rebuilt.
//! Other elimination entry points,
//! remaining curve dispatch paths,
//! scalar precision refinement, and arbitrary caller arithmetic are not
//! comprehensively instrumented. Those paths need additional work
//! before any whole-operation completion or time bound can be claimed.
//!
//! A [subresultant over a selected fiber](crate::subresultant_in_algebraic_fiber)
//! can require base-root refinements inside a rational-unit determinant pivot.
//! A denied refinement stops the operation before another determinant algorithm
//! can publish coefficients. Forming its minors and doing arithmetic in the
//! quotient ring have no per-entry charge.
//!
//! A new selected polynomial extension charges one promotion unit before its
//! singleton root count and local monic normalization. Reusing an admitted
//! field or performing its arithmetic charges no extension unit. The count
//! and arithmetic are not bounded by this entry counter.
//!
//! Selected polynomial value bracketing and enclosure refinement charge one
//! root-refinement unit per new bound comparison. Existing checked bounds and
//! structural zeros can be reused without a new comparison. This count does
//! not bound the algebraic work inside a sign decision.
//! Optional selected-field sign filters additionally charge each performed
//! selected-root bisection, including nested coefficient selections. Native
//! source refinement keeps its existing shared accounting and evidence reuse.
//! Rational-coefficient queries retain the exact remainder path without these
//! optional refinements. The counters still do not bound coefficient arithmetic.
//!
//! One promotion unit admits one instrumented projection entry, regardless of
//! its degree or number of eliminated axes; root subdivisions performed inside
//! it consume separate refinement units. Nested projection entries share the
//! budget and charge additional units: a tagged tensor-fiber projection charges
//! its entry, each needed tensor-axis resultant, and its final bivariate quotient
//! norm. Degree-limit admission alone does not charge a bivariate or fixed-rank
//! resultant. Fixed-rank subresultants also charge once before interpolation;
//! a terminal-order subresultant reuses an input without a promotion charge.
//! Cofactor parameter lifts charge one attempt after degree admission; their
//! curve replay cache can reuse a completed report without a new charge and
//! never retains a report of resource exhaustion.
//! Common-component discovery charges once after degree admission, including
//! its sampled-GCD and subresultant continuations. Axis-factor extraction
//! charges once for a nonzero system and again before a projective-scale retry.
//! Successive factor removals share the allowance. Saturation, multiplicity
//! reduction, selector splitting, and trivariate factor normalization preserve
//! exhaustion instead of publishing partially processed supports or factors.
//! Usage depends on retained evidence,
//! representation, and algorithm version. A ready proof may require no units.
//! Resource blockers must not be retained as mathematical capability facts.
//! Budgeted rational-map requests may read existing elimination caches but
//! leave new eliminants uncached, including failed construction attempts.
//!
//! Nested scopes share their actual charges: an inner budget cannot replenish
//! its parent. A failed charge spends no units. An exhausted scope cannot
//! publish a successful result, even if an intermediate caller ignores the
//! failure. A smaller inner budget may fail without exhausting its parent.
//!
//! Scopes are thread-local and restore on return and unwinding. They do not
//! follow a future or propagate to spawned threads; configure each synchronous
//! worker explicitly.
//!
//! A scope can also carry a [`CancellationToken`]. Cancellation is cooperative:
//! the computing thread polls before admitting work, on [`exhaustion`] and
//! before publishing a result from a cancellable scope or any nested scope.
//! A request cannot interrupt an arithmetic step or force the callback to
//! return. The scope with the outermost matching token and its descendants
//! publish no value. Each reports [`WorkKind::Cancellation`] unless it
//! already recorded another denial.
//!
//! A child with its own independent token can cancel locally. Clones share
//! a request, including across threads. A worker must enter its own scope
//! with a clone to participate. A cancelled token stays cancelled. Retry
//! with a fresh token outside any cancelled parent.
//!
//! Some long loops charge no units but still observe [`exhaustion`] between
//! steps, so cancelled or exhausted scopes leave them promptly: integer
//! polynomial Bareiss determinants, pseudo-quotient multiplication matrices and
//! dense tensor products. They report their existing "unavailable" outcome,
//! never a zero or partial value. Other uninstrumented arithmetic, such as one
//! large integer product or a scalar refinement, still runs to completion.
//! Dense scalar Bareiss elimination and dense linear residual replay also
//! poll between rows and report the first denial, including cancellation.
//! General candidate certification has no such row poll.
//! The dense workspace and a single scalar operation have no byte or time cap here.
//!
//! [`with_coefficient_bit_limit`] bounds instrumented Bareiss and pseudo-quotient
//! matrix entries. [`crate::DenseTensorPolynomial::multiply`],
//! [`crate::DenseTensorPolynomial::sum_products`] and
//! [`crate::resultant_tensor_polynomial_univariate_constraint`] observe the
//! final stored rational coefficients before returning the tensor. Each
//! contributes its numerator plus denominator bit length to a maximum
//! over the tensor. An oversized observation fails
//! with [`WorkKind::CoefficientGrowth`] before it is used. Unlike cancellation
//! the bound is deterministic. It covers only these constructions: other
//! coefficient arithmetic, such as subresultant and Sturm sequences or scalar
//! approximations, is not measured, so it is not a memory bound.

use std::cell::{Cell, RefCell};
use std::fmt;
use std::num::NonZeroU32;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Maximum admitted work of each kind in a synchronous operation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct WorkBudget {
    /// Root and Bernstein sign subdivisions, singleton refinements and selected-field bound comparisons.
    pub refinements: usize,
    /// Admitted algebraic projection, lifting, and common-factor attempts.
    pub promotions: usize,
}

impl WorkBudget {
    /// Admit no new refinement or promotion work. Existing proofs can be reused.
    pub const ZERO: Self = Self {
        refinements: 0,
        promotions: 0,
    };

    /// Admit up to `usize::MAX` units of each kind, for scopes limited primarily
    /// by a [`CancellationToken`].
    pub const UNLIMITED: Self = Self {
        refinements: usize::MAX,
        promotions: usize::MAX,
    };
}

/// A cooperative request to stop one or more budgeted operations.
///
/// Clones share one irreversible request. A synchronous budget scope checks
/// its token before admitting work and before publishing a result. Once a
/// scope observes cancellation, it and its nested scopes publish no value.
/// The callback can still run. Retry outside the cancelled scope with a
/// fresh token. See `hypersolve::work_budget` for the polling rules.
#[derive(Clone, Debug, Default)]
pub struct CancellationToken(
    /// Shared one-way flag. Cancelling any clone releases a request visible to all acquire loads.
    Arc<AtomicBool>,
);

impl CancellationToken {
    /// A token that has not been cancelled.
    pub fn new() -> Self {
        Self::default()
    }

    /// Request that every scope carrying this token stop at its next check.
    pub fn cancel(&self) {
        self.0.store(true, Ordering::Release);
    }

    /// Whether [`cancel`](Self::cancel) has been called on this token or a clone.
    pub fn is_cancelled(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// Actual work admitted by a budget, including nested operations.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct WorkUsage {
    /// Admitted root and Bernstein sign subdivisions, singleton refinements and selected-field bound comparisons.
    pub refinements: usize,
    /// Admitted algebraic-promotion attempts.
    pub promotions: usize,
}

/// The resource whose next unit could not be admitted.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WorkKind {
    /// One root or Bernstein sign subdivision, singleton refinement or selected-field bound comparison.
    RootRefinement,
    /// One algebraic projection/promotion attempt.
    AlgebraicPromotion,
    /// Any further work after the scope's [`CancellationToken`] was cancelled.
    Cancellation,
    /// An instrumented exact coefficient larger than the scope's bit limit.
    CoefficientGrowth,
}

/// A denied work request, before any of its units were performed.
///
/// A [`WorkKind::Cancellation`] failure has zero `limit` and `used`; it
/// reports only the size of the request that observed the cancellation. A
/// [`WorkKind::CoefficientGrowth`] failure reports the bit limit as `limit`,
/// zero `used`, and the observed coefficient's bit length as `requested`.
/// Every count is exact on every target, including full-width `u64`
/// coefficient limits and observations on 32-bit targets. The receipt stays
/// the size of one tag and three words, and `Option<BudgetExceeded>` the size
/// of the receipt.
#[derive(Clone, Copy, Eq, PartialEq)]
pub struct BudgetExceeded {
    /// A nonzero unit/cancellation tag, or the growth flag and high bits of the folded first count.
    tag: NonZeroU32,
    /// Limit, usage and request for unit denials, or three 32-bit limbs for a coefficient denial.
    words: [usize; 3],
}

/// High tag bit marking a packed coefficient-size receipt.
const GROWTH: u32 = 1 << 31;
/// Mask for the low 32 bits of each packed count.
const LOW: u64 = 0xffff_ffff;
/// Threshold at which both ordered 64-bit counts are shifted down and swapped.
const FOLD: u64 = 1 << 63;

impl BudgetExceeded {
    /// Encode a denied unit request or a cancellation poll in native-word counts.
    const fn units(kind: WorkKind, limit: usize, used: usize, requested: usize) -> Self {
        let tag = match kind {
            WorkKind::RootRefinement => NonZeroU32::MIN,
            WorkKind::AlgebraicPromotion => NonZeroU32::MIN.saturating_add(1),
            WorkKind::Cancellation => NonZeroU32::MIN.saturating_add(2),
            WorkKind::CoefficientGrowth => unreachable!(),
        };
        Self {
            tag,
            words: [limit, used, requested],
        }
    }

    /// Record a cancellation with zero usage and limit, retaining the observing request size.
    const fn cancelled(requested: usize) -> Self {
        Self::units(WorkKind::Cancellation, 0, 0, requested)
    }

    /// A denied observation exceeds its limit, so the pair is strictly ordered
    /// and fits the 127 bits left beside the growth flag. A limit below 2^63 is
    /// stored as (limit, observation). Otherwise both values are at least
    /// 2^63 and are stored shifted down and swapped, so the stored second value
    /// is then below the first; the order of the stored pair selects the case.
    /// Only 32 bits of each word are used, keeping the layout target-neutral.
    const fn growth(limit: u64, observed: u64) -> Self {
        debug_assert!(limit < observed);
        let (first, second) = if limit < FOLD {
            (limit, observed)
        } else {
            (observed - FOLD, limit - FOLD)
        };
        let Some(tag) = NonZeroU32::new(GROWTH | (first >> 32) as u32) else {
            unreachable!()
        };
        Self {
            tag,
            words: [
                (second & LOW) as usize,
                (second >> 32) as usize,
                (first & LOW) as usize,
            ],
        }
    }

    /// Recover the full-width limit and observation from the order of the two packed counts.
    const fn growth_pair(&self) -> (u64, u64) {
        let first = ((self.tag.get() & !GROWTH) as u64) << 32 | self.words[2] as u64;
        let second = (self.words[1] as u64) << 32 | self.words[0] as u64;
        if second > first {
            (first, second)
        } else {
            (second + FOLD, first + FOLD)
        }
    }

    /// Build a receipt with exactly these counts, if a denial could report them.
    ///
    /// A root-refinement or algebraic-promotion denial needs `used <= limit`,
    /// `requested > limit - used` and counts that fit `usize`. A cancellation
    /// needs zero `limit` and `used` and a request that fits `usize`, including
    /// zero for a poll. A coefficient-growth denial needs zero `used` and
    /// `requested > limit`. Both bit counts retain the full `u64` range even
    /// on 32-bit targets. Other combinations return `None`.
    #[must_use]
    pub fn new(kind: WorkKind, limit: u64, used: u64, requested: u64) -> Option<Self> {
        match kind {
            WorkKind::RootRefinement | WorkKind::AlgebraicPromotion => {
                let limit = usize::try_from(limit).ok()?;
                let used = usize::try_from(used).ok()?;
                let requested = usize::try_from(requested).ok()?;
                (used <= limit && requested > limit - used)
                    .then(|| Self::units(kind, limit, used, requested))
            }
            WorkKind::Cancellation => (limit == 0 && used == 0)
                .then(|| usize::try_from(requested).ok().map(Self::cancelled))
                .flatten(),
            WorkKind::CoefficientGrowth => {
                (used == 0 && requested > limit).then(|| Self::growth(limit, requested))
            }
        }
    }

    /// Work that the operation attempted to perform.
    #[must_use]
    pub const fn kind(&self) -> WorkKind {
        match self.tag.get() {
            1 => WorkKind::RootRefinement,
            2 => WorkKind::AlgebraicPromotion,
            3 => WorkKind::Cancellation,
            _ => WorkKind::CoefficientGrowth,
        }
    }

    /// The exhausted scope's unit or bit ceiling, or zero for cancellation.
    #[must_use]
    pub const fn limit(&self) -> u64 {
        if self.tag.get() & GROWTH == 0 {
            self.words[0] as u64
        } else {
            self.growth_pair().0
        }
    }

    /// Units already admitted against this counter. Cancellation and
    /// coefficient growth report zero here. See [`BudgetOutcome::usage`]
    /// for work admitted before either event.
    #[must_use]
    pub const fn used(&self) -> u64 {
        if self.tag.get() & GROWTH == 0 {
            self.words[1] as u64
        } else {
            0
        }
    }

    /// Additional units denied, the request size that observed cancellation
    /// (zero for a publication check), or the observed coefficient bit length.
    #[must_use]
    pub const fn requested(&self) -> u64 {
        if self.tag.get() & GROWTH == 0 {
            self.words[2] as u64
        } else {
            self.growth_pair().1
        }
    }
}

impl fmt::Debug for BudgetExceeded {
    /// Show the decoded kind, limit, usage and request at their original widths.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("BudgetExceeded")
            .field("kind", &self.kind())
            .field("limit", &self.limit())
            .field("used", &self.used())
            .field("requested", &self.requested())
            .finish()
    }
}

impl fmt::Display for BudgetExceeded {
    /// Describe a unit denial, cancellation or coefficient observation in its own units.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let kind = self.kind();
        if kind == WorkKind::CoefficientGrowth {
            return write!(
                formatter,
                "coefficient growth limit exceeded: {} bits against a limit of {}",
                self.requested(),
                self.limit()
            );
        }
        if kind == WorkKind::Cancellation {
            return write!(
                formatter,
                "work cancelled; {} more units requested",
                self.requested()
            );
        }
        write!(
            formatter,
            "{:?} budget exhausted: {} of {} units used; {} more requested",
            kind,
            self.used(),
            self.limit(),
            self.requested()
        )
    }
}

impl std::error::Error for BudgetExceeded {}

/// An operation's value or resource failure, paired with admitted work.
#[derive(Clone, Debug, Eq, PartialEq)]
#[must_use = "budget exhaustion must be handled before using the operation result"]
pub struct BudgetOutcome<T> {
    /// A value is published only if this scope and its parents did not exhaust.
    /// The value can itself be a domain-specific `Result` or classification.
    pub result: Result<T, BudgetExceeded>,
    /// Work actually admitted within this scope, excluding denied attempts.
    pub usage: WorkUsage,
}

/// One active scope on the current thread, with its charged work and first denial.
struct Frame {
    /// Inclusive unit limits for subdivisions and algebraic promotion.
    budget: WorkBudget,
    /// Units admitted since entry, including work in nested callbacks.
    usage: WorkUsage,
    /// First observed denial that applies to this scope, including an inherited denial.
    exhausted: Option<BudgetExceeded>,
    /// Token introduced by this scope. Enclosing tokens remain on the stack.
    cancellation: Option<CancellationToken>,
    /// Optional maximum observed coefficient bit length, inclusive.
    max_coefficient_bits: Option<u64>,
}

impl Frame {
    /// Return the limit and previously admitted count for a work-unit request.
    const fn available(&self, kind: WorkKind) -> (usize, usize) {
        match kind {
            WorkKind::RootRefinement => (self.budget.refinements, self.usage.refinements),
            WorkKind::AlgebraicPromotion => (self.budget.promotions, self.usage.promotions),
            WorkKind::Cancellation | WorkKind::CoefficientGrowth => (0, 0),
        }
    }

    /// Add an already admitted charge after every enclosing frame has passed its limit check.
    fn spend(&mut self, kind: WorkKind, amount: usize) {
        match kind {
            WorkKind::RootRefinement => self.usage.refinements += amount,
            WorkKind::AlgebraicPromotion => self.usage.promotions += amount,
            WorkKind::Cancellation | WorkKind::CoefficientGrowth => {}
        }
    }
}

/// Observe the outermost cancelled token and propagate the receipt to its descendants,
/// preserving any earlier denial already recorded in each frame.
fn observe_cancellation(frames: &mut [Frame], requested: usize) -> Option<BudgetExceeded> {
    let index = frames.iter().position(|frame| {
        frame
            .cancellation
            .as_ref()
            .is_some_and(CancellationToken::is_cancelled)
    })?;
    let error = BudgetExceeded::cancelled(requested);
    for frame in &mut frames[index..] {
        frame.exhausted.get_or_insert(error);
    }
    frames.last().and_then(|frame| frame.exhausted)
}

std::thread_local! {
    /// Whether this thread has a frame, readable without borrowing the stack.
    static ACTIVE: Cell<bool> = const { Cell::new(false) };
    /// Enclosing scopes in entry order. The last frame owns the current publication boundary.
    static FRAMES: RefCell<Vec<Frame>> = const { RefCell::new(Vec::new()) };
}

/// Whether a caller has selected a work budget on this thread.
///
/// Operation caches use this to avoid retaining budget-dependent blockers as
/// permanent facts about an input's mathematical capabilities.
#[inline]
pub fn is_active() -> bool {
    ACTIVE.with(Cell::get)
}

/// Return the innermost recorded denial or poll the active tokens with a zero-unit request.
#[inline]
fn exhaustion_in(frames: &mut [Frame]) -> Option<BudgetExceeded> {
    frames
        .last()
        .and_then(|frame| frame.exhausted)
        .or_else(|| observe_cancellation(frames, 0))
}

/// The innermost scope's first resource failure, if any.
#[inline]
pub fn exhaustion() -> Option<BudgetExceeded> {
    if !is_active() {
        return None;
    }
    FRAMES.with_borrow_mut(|frames| exhaustion_in(frames))
}

/// Poll cancellation and any recorded denial without consuming refinement or promotion units.
#[inline]
pub(crate) fn check_work() -> Result<(), BudgetExceeded> {
    consume(WorkKind::Cancellation, 0)
}

/// Admit work before performing it, charging every active enclosing budget.
///
/// Kernel extensions call this at the actual work site, not at a caller's
/// speculative estimate. Without an active scope this is a no-op. A denied
/// request leaves all counters unchanged and exhausts the limiting scope and
/// its children. Larger subsequent scopes must retry the operation; they
/// cannot clear an enclosing failure.
///
/// Refinements and promotions consume units. For [`WorkKind::Cancellation`], poll the
/// active tokens and retain `amount` in a newly observed cancellation receipt.
/// For [`WorkKind::CoefficientGrowth`], observe `amount` bits against the active
/// coefficient limits. Use [`observe_coefficient_bits`] for full-width `u64` observations
/// on 32-bit targets. Both observations leave unit counters unchanged.
#[inline]
pub fn consume(kind: WorkKind, amount: usize) -> Result<(), BudgetExceeded> {
    if !is_active() {
        return Ok(());
    }
    if kind == WorkKind::CoefficientGrowth {
        return observe_coefficient_bits(amount as u64);
    }
    FRAMES.with_borrow_mut(|frames| {
        if let Some(error) = frames.last().and_then(|frame| frame.exhausted) {
            return Err(error);
        }
        if let Some(error) = observe_cancellation(frames, amount) {
            return Err(error);
        }
        if kind == WorkKind::Cancellation {
            return Ok(());
        }
        for index in 0..frames.len() {
            let (limit, used) = frames[index].available(kind);
            if amount > limit - used {
                let error = BudgetExceeded::units(kind, limit, used, amount);
                for frame in &mut frames[index..] {
                    frame.exhausted = Some(error);
                }
                return Err(error);
            }
        }
        for frame in frames {
            frame.spend(kind, amount);
        }
        Ok(())
    })
}

/// Evaluate one synchronous operation with a shared, explicit work budget.
///
/// A resource failure takes precedence over any value the callback returns.
/// Domain errors and predicate uncertainty remain inside the callback's own
/// return type. Panic unwinding restores the enclosing scope without refunding
/// work already admitted by that scope. Publication observes enclosing cancellation tokens
/// even when the callback performs no instrumented work.
pub fn with_budget<T>(budget: WorkBudget, operation: impl FnOnce() -> T) -> BudgetOutcome<T> {
    enter::<false, T>(budget, None, None, operation)
}

/// Evaluate one synchronous operation with a work budget and a cancellation token.
///
/// The callback runs even when the token was cancelled before entry. Poll
/// [`exhaustion`] to stop early. A final check after the callback returns
/// also observes requests made during uninstrumented work. An earlier
/// resource failure keeps precedence within the scope that recorded it.
/// An unpublished value is dropped after restoring the enclosing budget.
///
/// During the callback, [transient rational arithmetic](hyperreal::TransientArithmetic::ReuseOnly)
/// keeps temporary arithmetic results out of protected process-lifetime
/// caches on this thread, even if cancellation comes after the last unit.
/// Existing cache entries remain readable.
///
/// This check does not preempt the callback or undo its side effects. A request
/// arriving after the final check may race with successful publication. Use
/// [`WorkBudget::UNLIMITED`] to select cancellation without unit limits; it does
/// not impose a time or memory bound.
///
/// Cancelling a clone reaches the parent even when the child already has a
/// local failure. The child keeps its first denial and the parent retains
/// the work admitted before it.
///
/// ```
/// use hypersolve::work_budget::{
///     CancellationToken, WorkBudget, WorkKind, consume, with_cancellable_budget,
/// };
///
/// let token = CancellationToken::new();
/// let shared = token.clone();
/// let outer = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
///     let one = WorkBudget { refinements: 1, promotions: 0 };
///     let child = with_cancellable_budget(one, &shared, || {
///         consume(WorkKind::RootRefinement, 1).unwrap();
///         let denial = consume(WorkKind::RootRefinement, 1).unwrap_err();
///         assert_eq!(denial.kind(), WorkKind::RootRefinement);
///         shared.cancel();
///     });
///     assert_eq!(child.result.unwrap_err().kind(), WorkKind::RootRefinement);
///     assert_eq!(child.usage.refinements, 1);
/// });
/// assert_eq!(outer.result.unwrap_err().kind(), WorkKind::Cancellation);
/// assert_eq!(outer.usage.refinements, 1);
/// ```
pub fn with_cancellable_budget<T>(
    budget: WorkBudget,
    cancellation: &CancellationToken,
    operation: impl FnOnce() -> T,
) -> BudgetOutcome<T> {
    hyperreal::TransientArithmetic::ReuseOnly
        .run(|| enter::<true, T>(budget, Some(cancellation.clone()), None, operation))
}

/// Evaluate one synchronous operation whose instrumented exact coefficients
/// may not exceed `bits` bits.
///
/// The unit counters use [`WorkBudget::UNLIMITED`]. Nest this scope inside
/// [`with_budget`] or [`with_cancellable_budget`] to combine limits. An
/// observed coefficient larger than `bits` fails with
/// [`WorkKind::CoefficientGrowth`] and no value is published.
/// The outermost exceeded limit owns the failure. Scopes nested
/// inside it inherit the denial, and enclosing scopes may continue. See the
/// [module documentation](self) for the constructions that report sizes.
pub fn with_coefficient_bit_limit<T>(bits: u64, operation: impl FnOnce() -> T) -> BudgetOutcome<T> {
    enter::<false, T>(WorkBudget::UNLIMITED, None, Some(bits), operation)
}

/// Report the bit length of an exact coefficient that an instrumented
/// construction has produced, before it is used.
///
/// Fails, exhausting the outermost scope whose limit it exceeds and every
/// scope nested in it, when the coefficient is larger than an active limit.
/// An already exhausted or cancelled scope also fails. Without an active
/// scope this is a no-op.
#[inline]
pub fn observe_coefficient_bits(bits: u64) -> Result<(), BudgetExceeded> {
    if !is_active() {
        return Ok(());
    }
    FRAMES.with_borrow_mut(|frames| {
        if let Some(error) = frames.last().and_then(|frame| frame.exhausted) {
            return Err(error);
        }
        if let Some(error) = observe_cancellation(frames, 0) {
            return Err(error);
        }
        let Some(index) = frames
            .iter()
            .position(|frame| frame.max_coefficient_bits.is_some_and(|limit| bits > limit))
        else {
            return Ok(());
        };
        let limit = frames[index].max_coefficient_bits.unwrap_or(0);
        let error = BudgetExceeded::growth(limit, bits);
        for frame in &mut frames[index..] {
            frame.exhausted.get_or_insert(error);
        }
        Err(frames
            .last()
            .and_then(|frame| frame.exhausted)
            .unwrap_or(error))
    })
}

/// Run a callback under a fresh frame inheriting its parent’s denial. Restore the stack
/// before publishing the value or dropping it after a resource failure.
fn enter<const CHECK_CANCELLATION: bool, T>(
    budget: WorkBudget,
    cancellation: Option<CancellationToken>,
    max_coefficient_bits: Option<u64>,
    operation: impl FnOnce() -> T,
) -> BudgetOutcome<T> {
    /// Removes this call’s frame if unwinding interrupts normal completion.
    struct Scope(
        /// True until the finishing path takes responsibility for popping the frame.
        bool,
    );

    impl Scope {
        /// Poll applicable tokens and pop the frame, transferring its receipt and usage to the caller.
        fn finish<const CHECK_CANCELLATION: bool>(mut self) -> Frame {
            self.0 = false;
            FRAMES.with_borrow_mut(|frames| {
                if CHECK_CANCELLATION || frames.len() > 1 {
                    let _ = exhaustion_in(frames);
                }
                let frame = frames.pop().expect("a budget scope owns its frame");
                ACTIVE.with(|active| active.set(!frames.is_empty()));
                frame
            })
        }
    }

    impl Drop for Scope {
        /// Restore the parent frame on unwind, retaining any charges already made against it.
        fn drop(&mut self) {
            if self.0 {
                FRAMES.with_borrow_mut(|frames| {
                    let _ = frames.pop();
                    ACTIVE.with(|active| active.set(!frames.is_empty()));
                });
            }
        }
    }

    FRAMES.with_borrow_mut(|frames| {
        let exhausted = frames.last().and_then(|frame| frame.exhausted);
        frames.push(Frame {
            budget,
            usage: WorkUsage::default(),
            exhausted,
            cancellation,
            max_coefficient_bits,
        });
        ACTIVE.with(|active| active.set(true));
    });
    let scope = Scope(true);
    let value = operation();
    let frame = scope.finish::<CHECK_CANCELLATION>();
    BudgetOutcome {
        result: match frame.exhausted {
            Some(error) => Err(error),
            None => Ok(value),
        },
        usage: frame.usage,
    }
}

/// Check nested accounting, cancellation, unwind cleanup and publication at the work boundary.
#[cfg(test)]
mod tests;
