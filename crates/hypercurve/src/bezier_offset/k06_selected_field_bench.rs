//! Compare the selected polynomial field circle solver and the semicircle
//! chord kernel on finite rational lines (K06). Each route must produce
//! certified points that match in both directions. The comparison concerns
//! point sets only. The kernel's contact parameters and tangent signs have
//! no counterpart in the filtered section list.
//!
//! Run the long comparison and the import diagnostic with
//! `cargo test --release -p hypercurve --lib k06_ -- --ignored --nocapture`.
//! Enable `dispatch-trace` to collect paths and use one timed sample.
//! Neither configuration establishes equivalence on other partner families.

use super::*;
use crate::bezier_algebraic_image::parameter_representation;
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::time::{Duration, Instant};

/// Count allocation traffic on this thread, including failed requests.
/// Regressions can refuse one checked row by layout. Other
/// requests go to the system. Neither peak live storage nor worker traffic
/// contributes to the benchmark totals on the calling thread.
struct CountingAllocator;
/// Shared by all tests linked into this library test binary.
#[global_allocator]
static K06_ALLOCATOR: CountingAllocator = CountingAllocator;
thread_local! {
    /// Number of allocation and reallocation requests on this thread.
    static CALLS: Cell<u64> = const { Cell::new(0) };
    /// Sum of requested sizes, counting a resize at its full new size.
    static BYTES: Cell<u64> = const { Cell::new(0) };
    /// Requested layout and matching allocations to skip before a single refusal.
    static REFUSE_ROW: Cell<Option<(Layout, usize)>> = const { Cell::new(None) };
}

/// Reject the first seven-entry borrowed rational row of the clipping
/// or selected-root comparison fixture.
pub(crate) fn refuse_comparison_row<T>(query: impl FnOnce() -> T) -> T {
    refuse_seven_word_row(0, query)
}

/// Refuse a checked tensor shape, stride or borrowed rational row.
/// Count only matching layouts on this thread and require the selected
/// request to occur. Only use when the target allocation is fallible.
pub(super) fn refuse_seven_word_row<T>(skip: usize, query: impl FnOnce() -> T) -> T {
    refuse_matching_row::<&hyperreal::Rational, _>(7, skip, query)
}

/// Count a completed prefix on the calling thread so a refusal can
/// target the next matching request across different pointer widths.
/// Only plain allocations match. Zeroed allocations and resizes still
/// contribute to benchmark totals. A second pending row probe panics.
/// Unwinding releases this count.
pub(crate) fn matching_rows<T>(len: usize, prefix: impl FnOnce()) -> usize {
    let request = (Layout::array::<T>(len).unwrap(), usize::MAX);
    let ((), pending) = crate::storage::with_allocation_probe(&REFUSE_ROW, request, prefix);
    usize::MAX - pending.unwrap().1
}

/// Reject one fallible plain allocation matching the array layout on this
/// thread. Count only matching requests and require the target to occur.
/// A second pending probe panics. Unwinding disarms an unused refusal.
pub(crate) fn refuse_matching_row<T, R>(len: usize, skip: usize, query: impl FnOnce() -> R) -> R {
    let request = (Layout::array::<T>(len).unwrap(), skip);
    let (result, pending) = crate::storage::with_allocation_probe(&REFUSE_ROW, request, query);
    assert_eq!(pending, None, "checked row was never requested");
    result
}

/// A panic before the target must leave the next checked allocation free.
/// Use an unusual size to avoid targeting the panic payload itself.
#[cfg(panic = "unwind")]
#[test]
fn k06_row_scope_clears_after_unwind() {
    use std::panic::catch_unwind;

    let refused = catch_unwind(|| {
        refuse_matching_row::<u8, _>(12_281, 0, || panic!("before allocation"));
    });
    let refusal_leaked = REFUSE_ROW.take().is_some();
    let counted = catch_unwind(|| {
        matching_rows::<u8>(12_281, || panic!("before counting"));
    });
    let count_leaked = REFUSE_ROW.take().is_some();
    assert!(refused.is_err() && counted.is_err());
    assert_eq!((refusal_leaked, count_leaked), (false, false));
    Vec::<u8>::new().try_reserve_exact(12_281).unwrap();
}

/// A second probe cannot replace a pending refusal or corrupt the prefix count.
#[cfg(panic = "unwind")]
#[test]
fn k06_row_scope_preserves_outer_request() {
    use std::panic::catch_unwind;

    let reserve = || Vec::<u8>::new().try_reserve_exact(12_281);
    let refused = refuse_matching_row::<u8, _>(12_281, 1, || {
        reserve().unwrap();
        let nested = catch_unwind(|| matching_rows::<u8>(12_283, || {}));
        let result = reserve();
        assert!(nested.is_err());
        result
    });
    assert!(refused.is_err());
    let count = matching_rows::<u8>(12_281, || {
        reserve().unwrap();
        let nested = catch_unwind(|| refuse_matching_row::<u8, _>(12_283, 0, || {}));
        assert!(nested.is_err());
        reserve().unwrap();
    });
    assert_eq!(count, 2);
    reserve().unwrap();
}

/// Add a request to each available thread-local counter. The benchmark
/// assumes totals fit in u64. During thread teardown either update can decline.
fn count(bytes: usize) {
    let _ = CALLS.try_with(|calls| calls.set(calls.get() + 1));
    let _ = BYTES.try_with(|total| total.set(total.get() + bytes as u64));
}
// SAFETY: refusal returns null before allocating. All successful requests
// and all deallocations use System with the original layout.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the request. Refuse the armed layout once, including it in
    /// the totals. During thread teardown always delegate to the system.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count(layout.size());
        if REFUSE_ROW
            .try_with(|slot| {
                let Some((target, remaining)) = slot.get() else {
                    return false;
                };
                if layout != target {
                    return false;
                }
                slot.set(remaining.checked_sub(1).map(|n| (target, n)));
                remaining == 0
            })
            .unwrap_or(false)
        {
            return std::ptr::null_mut();
        }
        unsafe { System.alloc(layout) }
    }
    /// Count one request and preserve the allocator's zero-initialization contract.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Release the original system block with its matching layout, leaving totals cumulative.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
    /// Count the full new size and delegate resizing of the caller's live block to `System`.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        count(size);
        unsafe { System.realloc(pointer, layout, size) }
    }
}
/// Snapshot this thread's cumulative request count and bytes for differencing.
pub(crate) fn allocations() -> (u64, u64) {
    (CALLS.with(Cell::get), BYTES.with(Cell::get))
}

/// Form an exact fixture ratio. Every supplied denominator must be nonzero.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
use crate::test_support::{decided, decided_ok};

/// `sqrt(1/2)` center, radius 2, cardinal frame: the existing exact-oblique
/// chord fixture (`algebraic_cusp_semicircle_intersects_exact_oblique_chords_exactly`).
fn sqrt_center(policy: &CurveContext) -> BezierAlgebraicCuspSemicircle2 {
    let polynomial = decided(
        BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![-q(1, 2), Real::zero(), Real::one()],
            policy,
        )
        .unwrap(),
    );
    let interval = decided(
        BezierParameterInterval::try_new_with_policy(q(1, 2), Real::one(), policy).unwrap(),
    );
    let parameter = decided(
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy).unwrap(),
    );
    let center = CurvePoint2::from(
        RationalBezierAlgebraicPointImage2::from_retained_expression(
            parameter.clone(),
            parameter_representation(&parameter, policy).unwrap(),
            vec![Real::zero(), Real::one()],
            vec![Real::zero()],
            vec![Real::one()],
            "K06 sqrt(1/2) center",
        )
        .unwrap(),
    );
    decided(
        BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
            &center,
            (1, 0),
            Real::from(2_i8),
            false,
            policy,
        )
        .unwrap(),
    )
    .unwrap()
}

/// Select the first reported cusp on the unit source interval. These fixtures
/// require a decided singularity analysis and an isolated algebraic parameter.
fn first_cusp(parallel: &BezierParallel2, policy: &CurveContext) -> BezierAlgebraicParameter2 {
    let analysis = decided(
        parallel
            .singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)
            .unwrap(),
    );
    let BezierParameter2::Algebraic(parameter) = &analysis.parallel_cusps()[0] else {
        panic!("the selected cusp must be algebraic");
    };
    parameter.clone()
}

/// The existing cubic parallel cusp fixture (`general_algebraic_cusp_semicircle`):
/// rational frame, center at the cusp of the distance-1/2 parallel, radius 1/4.
fn cubic_cusp(policy: &CurveContext) -> BezierAlgebraicCuspSemicircle2 {
    let parallel = CubicBezier2::new(
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::zero(), Real::from(4_i8)),
        Point2::new(Real::from(4_i8), Real::from(-4_i8)),
        Point2::new(Real::from(4_i8), Real::zero()),
    )
    .parallel_left(q(1, 2))
    .unwrap();
    let parameter = first_cusp(&parallel, policy);
    decided(
        parallel
            .algebraic_cusp_semicircle(&parameter, q(1, 4), true, policy)
            .unwrap(),
    )
    .unwrap()
}

/// Production parallel-normal frame on the inward distance-1 offset of the
/// ellipse quarter `x^2/4 + y^2 = 1` (rational quadratic, weights 1, 1, 2).
/// The center is the offset's cusp, where the curvature radius equals 1.
fn ellipse_cusp(policy: &CurveContext) -> BezierAlgebraicCuspSemicircle2 {
    let ellipse = RationalQuadraticBezier2::try_new(
        Point2::new(Real::from(2_i8), Real::zero()),
        Point2::new(Real::from(2_i8), Real::one()),
        Point2::new(Real::zero(), Real::one()),
        Real::one(),
        Real::one(),
        Real::from(2_i8),
    )
    .unwrap();
    let parallel = ellipse.parallel_left(Real::one()).unwrap();
    let parameter = first_cusp(&parallel, policy);
    decided(
        BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
            parallel,
            BezierParameter2::Algebraic(parameter).into(),
            q(1, 4),
            false,
            policy,
        )
        .unwrap(),
    )
    .unwrap()
}

/// Construct a fresh semicircle with its selected center for the requested policy.
type Fixture = fn(&CurveContext) -> BezierAlgebraicCuspSemicircle2;

/// Import one Cartesian coordinate (true for x) as a strict polynomial
/// point form with unit denominator. Propagate a failed field import.
fn coordinate(
    point: &CurvePoint2,
    x: bool,
) -> crate::selected_field::Result<crate::selected_field::Value> {
    let numerator = if x {
        BivariatePolynomial::new(vec![vec![], vec![Real::one()]])
    } else {
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]])
    };
    selected_field_query(
        &PointFormSource2::new(
            point.clone(),
            numerator,
            BivariatePolynomial::new(vec![vec![Real::one()]]),
        ),
        &CurveContext::STRICT,
    )
}

/// Diagnostic midpoint estimates after 60 requested refinement steps.
/// An unavailable coordinate becomes NaN. Neither estimate enters a predicate.
fn approximate(point: &CurvePoint2) -> (f64, f64) {
    let refined = |x: bool| {
        let interval =
            crate::selected_field::bounds(&coordinate(point, x).ok()?, 60, &CurveContext::STRICT)
                .ok()?;
        Some((interval.lower.to_f64_lossy()? + interval.upper.to_f64_lossy()?) / 2.0)
    };
    (
        refined(true).unwrap_or(f64::NAN),
        refined(false).unwrap_or(f64::NAN),
    )
}

/// Number of polynomial generators adjoined above the first ancestor that
/// shares authority with `base`, or `None` when no ancestor does (a foreign
/// field was joined in).
fn generators_above(
    field: &crate::selected_field::Field,
    base: &crate::selected_field::Field,
) -> Option<usize> {
    let mut depth = 0;
    let mut field = field;
    loop {
        if field.shares_authority(base) {
            return Some(depth);
        }
        field = field.parent()?;
        depth += 1;
    }
}

/// A finite rational line `y = x/3 + k` for `x0 <= x <= x1`, as both an exact
/// chord and a polynomial branch whose endpoints are the chord endpoints.
struct Line {
    /// Positive rational slope shared by the chord and implicit equation.
    slope: Real,
    /// Exact y coordinate at x = 0 on the supporting line.
    intercept: Real,
    /// Increasing rational abscissas of the two endpoints.
    x: [Real; 2],
}
impl Line {
    /// Decode the intercept in units of 1/1024 and both abscissas in units of 1/64.
    fn new(intercept_over_1024: i64, x_over_64: [i64; 2]) -> Self {
        Self {
            slope: q(1, 3),
            intercept: q(intercept_over_1024, 1024),
            x: x_over_64.map(|x| q(x, 64)),
        }
    }
    /// Evaluate the support without clipping to the finite segment.
    fn y(&self, x: &Real) -> Real {
        &self.slope * x + &self.intercept
    }
    /// Require a decided chord on the two rational endpoints in increasing x order.
    fn chord(&self, policy: &CurveContext) -> BezierAlgebraicChord2 {
        decided(
            BezierAlgebraicChord2::try_new(
                CurvePoint2::from(Point2::new(self.x[0].clone(), self.y(&self.x[0]))),
                CurvePoint2::from(Point2::new(self.x[1].clone(), self.y(&self.x[1]))),
                policy,
            )
            .unwrap(),
        )
    }
    /// Decompose the implicit line over the same x extent with at least unit vertical
    /// clearance. Require one branch and exact agreement at both endpoints.
    fn branch(&self) -> crate::Curve2 {
        // m*x - y + k = 0; coefficients[i][j] multiplies x^i y^j.
        let equation = BivariatePolynomial::new(vec![
            vec![self.intercept.clone(), Real::from(-1_i8)],
            vec![self.slope.clone()],
        ]);
        // The slope is positive and the fixture endpoints are increasing.
        // Leave a unit of clearance without converting either ordinate to f64.
        let topology = decompose_bivariate_curve(
            &equation,
            &BivariateCurveDomain {
                first: self.x.clone(),
                second: [
                    Real::from(
                        i64::try_from(self.y(&self.x[0]).floor_certified().unwrap()).unwrap(),
                    ) - Real::one(),
                    Real::from(
                        i64::try_from(self.y(&self.x[1]).ceil_certified().unwrap()).unwrap(),
                    ) + Real::one(),
                ],
            },
            BivariateTopologyConfig::default(),
        )
        .unwrap();
        let set = crate::PolynomialCurveSet2::from_topology(
            topology,
            hypersolve::AlgebraicFiberRootIsolationConfig::default(),
        )
        .unwrap();
        assert_eq!(
            set.curves().len(),
            1,
            "a line crossing the box is one branch"
        );
        let curve = set.curves()[0].clone();
        assert!(
            curve
                .start()
                .coincides_with(&Point2::new(self.x[0].clone(), self.y(&self.x[0])).into())
                .unwrap()
                && curve
                    .end()
                    .coincides_with(&Point2::new(self.x[1].clone(), self.y(&self.x[1])).into())
                    .unwrap(),
            "the branch and the chord must have identical endpoints"
        );
        curve
    }
}

/// The benchmark compares selected point lists only after the enclosing
/// policy observation has accepted the full computation.
#[derive(Debug)]
enum Outcome {
    /// Complete point list. Its enclosing observation must also certify the computation.
    Certified(
        /// Selected points, empty for a proved miss.
        Vec<CurvePoint2>,
    ),
    /// The computation consumed a policy terminal, so its result cannot qualify for timing.
    Approximate,
    /// The predicate declined or the cooperative agreement budget expired.
    Uncertain(
        /// Debug form of the blocker or the exceeded resource.
        String,
    ),
    /// An operation returned an error before a complete contact list was available.
    Failed(
        /// Debug form of the underlying error.
        String,
    ),
}

impl Outcome {
    /// Describe completion or the failure that makes timing ineligible.
    fn certainty(&self) -> String {
        match self {
            Self::Certified(_) => "certified".into(),
            Self::Approximate => "approximate terminal consumed".into(),
            Self::Uncertain(reason) => format!("uncertain({reason})"),
            Self::Failed(error) => format!("failed({error})"),
        }
    }
}

/// Collect points through the semicircle chord kernel used by region and
/// corner operations. The enclosing `certified` observation must validate
/// the receipt before the caller uses the decided list.
fn kernel_route(
    circle: &BezierAlgebraicCuspSemicircle2,
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> Outcome {
    match circle.chord_intersections(chord, policy) {
        Ok(Classification::Decided(contacts)) => {
            Outcome::Certified(contacts.into_iter().map(|contact| contact.point).collect())
        }
        Ok(Classification::Uncertain(reason)) => Outcome::Uncertain(format!("{reason:?}")),
        Err(error) => Outcome::Failed(format!("{error:?}")),
    }
}

/// Return the exact center and full-circle contacts on the finite polynomial
/// branch. Preserve center uncertainty and section errors. The caller times
/// half-circle selection separately and observes both stages for certainty.
fn general_route_sections(
    circle: &BezierAlgebraicCuspSemicircle2,
    branch: &crate::Curve2,
    policy: &CurveContext,
) -> Result<(CurvePoint2, Vec<CurvePoint2>), Outcome> {
    let center = match circle.center_point_evidence(policy) {
        Ok(Classification::Decided(center)) => center,
        Ok(Classification::Uncertain(reason)) => {
            return Err(Outcome::Uncertain(format!("{reason:?}")));
        }
        Err(error) => return Err(Outcome::Failed(format!("{error:?}"))),
    };
    match branch
        .polynomial_branch()
        .expect("polynomial branch")
        .selected_circle_sections(&center, circle.radial_distance(), policy)
    {
        Ok(sections) => Ok((
            center,
            sections.into_iter().map(|(_, point)| point).collect(),
        )),
        Err(error) => Err(Outcome::Failed(format!("{error:?}"))),
    }
}
/// Filter full-circle sections by membership on the same semicircle as
/// the chord kernel. Discard the partial list if any membership fails.
/// The enclosing `certified` observation checks the complete selection.
fn general_route_select(
    circle: &BezierAlgebraicCuspSemicircle2,
    sections: Vec<CurvePoint2>,
    policy: &CurveContext,
) -> Outcome {
    let half = match BezierAlgebraicCuspSemicircleFragment2::full(circle.clone(), policy) {
        Ok(half) => half,
        Err(error) => return Outcome::Failed(format!("{error:?}")),
    };
    let mut points = Vec::new();
    for point in sections {
        match half.contains_point(&point, policy) {
            Ok(Classification::Decided(true)) => points.push(point),
            Ok(Classification::Decided(false)) => {}
            Ok(Classification::Uncertain(reason)) => {
                return Outcome::Uncertain(format!("{reason:?}"));
            }
            Err(error) => return Outcome::Failed(format!("{error:?}")),
        }
    }
    Outcome::Certified(points)
}

/// One cooperative allowance per route in the agreement pass. Fixture
/// construction, cross-route checks and the timing loops are outside it.
const AGREEMENT_DEADLINE: Duration = Duration::from_secs(120);

/// Run a complete route with a shared cancellation token for all phases.
/// The timer starts before spawning the watchdog. A late return cannot
/// publish success even if no work checkpoint observed cancellation.
/// Blocking work can still overrun the allowance. Dropping the sender on
/// unwind wakes the scoped watchdog without leaving a sleeping thread.
/// Threadless hosts check elapsed time at entry and return. They cannot
/// interrupt an active callback. Other watchdog startup errors fail the route.
fn with_deadline<T>(
    limit: Duration,
    work: impl FnOnce() -> Result<T, Outcome>,
) -> Result<T, Outcome> {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    use std::sync::mpsc::{RecvTimeoutError, channel};
    let start = Instant::now();
    let token = CancellationToken::new();
    std::thread::scope(|scope| {
        let (done, receiver) = channel();
        let watchdog = token.clone();
        let worker = std::thread::Builder::new().spawn_scoped(scope, move || {
            if receiver.recv_timeout(limit.saturating_sub(start.elapsed()))
                == Err(RecvTimeoutError::Timeout)
            {
                watchdog.cancel();
            }
        });
        if let Err(error) = worker
            && error.kind() != std::io::ErrorKind::Unsupported
        {
            return Err(Outcome::Failed(format!("watchdog startup failed: {error}")));
        }
        if start.elapsed() >= limit {
            token.cancel();
        }
        let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, work);
        let elapsed = start.elapsed();
        let _ = done.send(());
        if elapsed >= limit {
            return Err(Outcome::Uncertain(format!(
                "agreement deadline {limit:?} reached"
            )));
        }
        result
            .result
            .map_err(|reason| Outcome::Uncertain(format!("{reason:?}")))?
    })
}

/// Observe the whole operation, including nested predicates. A decided
/// result is eligible for comparison only if it consumed no terminal.
fn certified<T>(policy: &CurveContext, work: impl FnOnce() -> T) -> Result<T, Outcome> {
    crate::evaluate_under(policy.predicate_policy(), work)
        .certified()
        .ok_or(Outcome::Approximate)
}

/// Failure to establish certified point-set agreement in an initial or timed run.
#[derive(Debug)]
enum ComparisonFailure {
    /// At least one route or point predicate lacked a certified answer.
    Incomplete(
        /// The affected computation and its reason for declining.
        String,
    ),
    /// Completed comparisons refuted agreement.
    Disagreement(
        /// The count, predicate or matching condition that failed.
        String,
    ),
}

impl std::fmt::Display for ComparisonFailure {
    /// Use separate labels so a missed deadline cannot be read as conflicting geometry.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Incomplete(reason) => write!(f, "INCOMPLETE ({reason})"),
            Self::Disagreement(reason) => write!(f, "DISAGREE ({reason})"),
        }
    }
}

/// Require equal counts and a unique counterpart in each direction. Both
/// point APIs must agree without consuming terminal equality. This checks
/// correspondence between routes, independent of the order of their lists.
fn agreement(
    kernel: &Outcome,
    general: &Outcome,
    policy: &CurveContext,
) -> Result<usize, ComparisonFailure> {
    use ComparisonFailure::{Disagreement, Incomplete};
    let (Outcome::Certified(kernel), Outcome::Certified(general)) = (kernel, general) else {
        return Err(Incomplete(format!(
            "kernel={} general={}",
            kernel.certainty(),
            general.certainty()
        )));
    };
    if kernel.len() != general.len() {
        return Err(Disagreement(format!(
            "count differs: kernel={} general={}",
            kernel.len(),
            general.len()
        )));
    }
    let equal = |a: &CurvePoint2, b: &CurvePoint2| -> Result<bool, ComparisonFailure> {
        let proof = crate::evaluate_under(policy.predicate_policy(), || {
            let public = a
                .coincides_with(b)
                .map_err(|error| Incomplete(format!("coincides_with: {error:?}")))?;
            let local = match a.same_point(b, policy) {
                Classification::Decided(value) => value,
                Classification::Uncertain(reason) => {
                    return Err(Incomplete(format!("same_point: {reason:?}")));
                }
            };
            if public != local {
                return Err(Disagreement(
                    "coincides_with and same_point disagree".into(),
                ));
            }
            Ok(public)
        });
        proof
            .certified()
            .ok_or_else(|| Incomplete("contact comparison consumed a terminal".into()))?
    };
    for (first, second, name) in [(kernel, general, "kernel"), (general, kernel, "general")] {
        for point in first {
            let mut matches = 0;
            for other in second {
                matches += usize::from(equal(point, other)?);
            }
            if matches != 1 {
                return Err(Disagreement(format!(
                    "a {name} contact matched {matches} contacts of the other route"
                )));
            }
        }
    }
    Ok(kernel.len())
}

/// Time one black-boxed result through materialization, before validation
/// or drop. Return this thread's allocation call and requested byte deltas.
fn measured<T>(work: impl FnOnce() -> T) -> (T, Duration, (u64, u64)) {
    let before = allocations();
    let start = Instant::now();
    let value = std::hint::black_box(work());
    let elapsed = start.elapsed();
    let after = allocations();
    (value, elapsed, (after.0 - before.0, after.1 - before.1))
}

/// Format the upper median and extremes of a nonempty timing sample in microseconds.
fn spread(mut samples: Vec<Duration>) -> String {
    samples.sort();
    let us = |d: Duration| d.as_secs_f64() * 1e6;
    format!(
        "{:.1} [{:.1}..{:.1}]",
        us(samples[samples.len() / 2]),
        us(samples[0]),
        us(samples[samples.len() - 1])
    )
}
/// Return the upper median of nonempty allocation counts or byte totals.
fn median_u64(mut samples: Vec<u64>) -> u64 {
    samples.sort_unstable();
    samples[samples.len() / 2]
}

/// Runs `work`, returning its hypercurve/hypersolve dispatch paths when the
/// `dispatch-trace` feature is enabled.
fn traced<T>(work: impl FnOnce() -> T) -> (T, Vec<String>) {
    #[cfg(feature = "dispatch-trace")]
    {
        hyperreal::dispatch_trace::reset();
        let value = hyperreal::dispatch_trace::with_recording(work);
        (value, trace_lines())
    }
    #[cfg(not(feature = "dispatch-trace"))]
    {
        (work(), Vec::new())
    }
}

/// Drain the trace and sort only the curve and solver path counts for display.
#[cfg(feature = "dispatch-trace")]
fn trace_lines() -> Vec<String> {
    let trace = hyperreal::dispatch_trace::take_trace();
    let mut lines: Vec<String> = trace
        .dispatch
        .iter()
        .filter(|entry| entry.layer == "hypercurve" || entry.layer == "hypersolve")
        .map(|entry| {
            format!(
                "{}/{}/{}={}",
                entry.layer, entry.operation, entry.path, entry.count
            )
        })
        .collect();
    lines.sort();
    lines
}

/// Time one repetition with tracing and nine otherwise, subject to the
/// smaller general-route sample count for slow initial calls.
const REPETITIONS: usize = if cfg!(feature = "dispatch-trace") {
    1
} else {
    9
};

/// Compare nine line and semicircle pairs under both policies. Each route
/// gets one deadline for initial agreement. Require certified, matching
/// contacts again after every timed call. Timed runs have no watchdog.
/// General calls over five seconds in the initial check get at most three
/// cold samples and skip the warm loop. Field-import diagnostics are advisory.
#[test]
#[ignore = "K06 benchmark: run in release with --ignored --nocapture"]
fn k06_selected_field_route_versus_cusp_chord_kernel() {
    // Lines have slope 1/3. Intercepts are in 1/1024 and x ranges in 1/64.
    // The center lines pass near the centers. Cusp lines shift vertically
    // by ±154/1024 from those lines. The square-root fixture uses absolute
    // intercepts ±1. Centers (from 60-step field enclosures):
    // sqrt-center (0.70711, 0) r=2 upper half; cubic-cusp (3.54969, -0.65526)
    // r=1/4; ellipse-cusp (1.08178, -0.25992) r=1/4.
    let cases: [(&str, Fixture, &str, i64, [i64; 2]); 9] = [
        ("sqrt-center", sqrt_center, "center", -241, [-338, 430]),
        ("sqrt-center", sqrt_center, "above", 1024, [-338, 430]),
        ("sqrt-center", sqrt_center, "below", -1024, [-338, 430]),
        ("cubic-cusp", cubic_cusp, "center", -1883, [179, 275]),
        ("cubic-cusp", cubic_cusp, "above", -1883 + 154, [179, 275]),
        ("cubic-cusp", cubic_cusp, "below", -1883 - 154, [179, 275]),
        ("ellipse-cusp", ellipse_cusp, "center", -635, [21, 117]),
        ("ellipse-cusp", ellipse_cusp, "above", -635 + 154, [21, 117]),
        ("ellipse-cusp", ellipse_cusp, "below", -635 - 154, [21, 117]),
    ];
    for (name, fixture) in [
        ("sqrt-center", sqrt_center as Fixture),
        ("cubic-cusp", cubic_cusp),
        ("ellipse-cusp", ellipse_cusp),
    ] {
        let circle = fixture(&CurveContext::STRICT);
        let center = decided_ok(circle.center_point_evidence(&CurveContext::STRICT));
        let arc = [q(0, 1), q(1, 2), q(1, 1)].map(|t| {
            approximate(&decided(
                circle.point_evidence_at(&t, &CurveContext::STRICT).unwrap(),
            ))
        });
        eprintln!(
            "K06 fixture {name}: center~{:?} start/mid/end~{arc:?}",
            approximate(&center)
        );
    }
    let mut failures = Vec::new();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (fixture_name, fixture, line_name, intercept, x) in cases {
            let line = Line::new(intercept, x);
            let label = format!("{fixture_name}/{line_name}/{policy:?}");

            // Agreement first, on fresh objects.
            // Report incomplete routes and skip their timed repetitions.
            let (circle, chord) = certified(&policy, || (fixture(&policy), line.chord(&policy)))
                .expect("certified kernel inputs");
            let started = Instant::now();
            let (kernel, kernel_trace) = traced(|| {
                with_deadline(AGREEMENT_DEADLINE, || {
                    certified(&policy, || kernel_route(&circle, &chord, &policy))
                })
                .unwrap_or_else(|outcome| outcome)
            });
            let kernel_agreement_time = started.elapsed();
            let (circle, branch) = certified(&policy, || (fixture(&policy), line.branch()))
                .expect("certified general inputs");
            let started = Instant::now();
            let (general_result, general_trace) = traced(|| {
                with_deadline(AGREEMENT_DEADLINE, || {
                    let (center, sections) = certified(&policy, || {
                        general_route_sections(&circle, &branch, &policy)
                    })??;
                    let full_count = sections.len();
                    let selected =
                        certified(&policy, || general_route_select(&circle, sections, &policy))?;
                    Ok((selected, center, full_count))
                })
            });
            let (general, center, full_count) = match general_result {
                Ok((outcome, center, count)) => (outcome, Some(center), Some(count)),
                Err(outcome) => (outcome, None, None),
            };
            let general_agreement_time = started.elapsed();
            eprintln!(
                "K06 {label}: agreement-step wall time kernel={:.3}s general={:.3}s",
                kernel_agreement_time.as_secs_f64(),
                general_agreement_time.as_secs_f64()
            );
            if cfg!(feature = "dispatch-trace") {
                eprintln!("K06 {label} kernel trace: {kernel_trace:?}");
                eprintln!("K06 {label} general trace: {general_trace:?}");
            }
            let count = match agreement(&kernel, &general, &policy) {
                Ok(count) => count,
                Err(reason) => {
                    eprintln!("K06 {label}: {reason}");
                    failures.push(format!("{label}: {reason}"));
                    continue;
                }
            };

            // Report whether each general contact field extends the retained
            // center field. A missing import or unrelated field gives None.
            let center_field = center
                .as_ref()
                .and_then(|center| coordinate(center, true).ok())
                .map(|value| value.field().clone());
            let general_fields = match (&general, &center_field) {
                (Outcome::Certified(points), Some(center_field)) => points
                    .iter()
                    .map(|point| {
                        coordinate(point, true)
                            .ok()
                            .and_then(|value| generators_above(value.field(), center_field))
                    })
                    .collect::<Vec<_>>(),
                _ => Vec::new(),
            };
            let kernel_importable = match &kernel {
                Outcome::Certified(points) => points
                    .iter()
                    .map(|point| coordinate(point, true).is_ok())
                    .collect::<Vec<_>>(),
                _ => Vec::new(),
            };

            // Cold timings: fresh fixture objects per repetition, construction
            // outside the timed region. Warm repeats the call on the same
            // objects. Slow general cases get fewer repetitions and no warm.
            // Compare after the warm call so the validation cannot warm its caches.
            let check = |sample: &Outcome| {
                agreement(&kernel, sample, &policy)
                    .unwrap_or_else(|reason| panic!("{label}: timed result {reason}"));
            };
            let slow = general_agreement_time > Duration::from_secs(5);
            let general_repetitions = if slow {
                REPETITIONS.min(3)
            } else {
                REPETITIONS
            };
            let mut kernel_time = Vec::new();
            let mut kernel_warm = Vec::new();
            let mut kernel_alloc = (Vec::new(), Vec::new());
            for _ in 0..REPETITIONS {
                let (circle, chord) =
                    certified(&policy, || (fixture(&policy), line.chord(&policy)))
                        .expect("certified kernel inputs");
                let (cold, elapsed, alloc) = certified(&policy, || {
                    measured(|| kernel_route(&circle, &chord, &policy))
                })
                .expect("certified cold kernel sample");
                let (warm, repeated, _) = certified(&policy, || {
                    measured(|| kernel_route(&circle, &chord, &policy))
                })
                .expect("certified warm kernel sample");
                check(&cold);
                check(&warm);
                kernel_time.push(elapsed);
                kernel_alloc.0.push(alloc.0);
                kernel_alloc.1.push(alloc.1);
                kernel_warm.push(repeated);
            }
            let mut general_time = Vec::new();
            let mut general_warm = Vec::new();
            let mut select_time = Vec::new();
            let mut general_alloc = (Vec::new(), Vec::new());
            for _ in 0..general_repetitions {
                let (circle, branch) = certified(&policy, || (fixture(&policy), line.branch()))
                    .expect("certified general inputs");
                let (sections, solve, solve_alloc) = certified(&policy, || {
                    measured(|| general_route_sections(&circle, &branch, &policy))
                })
                .expect("certified cold section sample");
                let (_, sections) = sections.expect("complete cold sections");
                assert_eq!(Some(sections.len()), full_count);
                let (cold, select, select_alloc) = certified(&policy, || {
                    measured(|| general_route_select(&circle, sections, &policy))
                })
                .expect("certified cold selection sample");
                if !slow {
                    let ((warm, count), elapsed, _) = certified(&policy, || {
                        measured(|| {
                            let (_, sections) = general_route_sections(&circle, &branch, &policy)
                                .expect("complete warm sections");
                            let count = sections.len();
                            (general_route_select(&circle, sections, &policy), count)
                        })
                    })
                    .expect("certified warm general sample");
                    assert_eq!(Some(count), full_count);
                    check(&warm);
                    general_warm.push(elapsed);
                }
                check(&cold);
                general_time.push(solve + select);
                select_time.push(select);
                general_alloc.0.push(solve_alloc.0 + select_alloc.0);
                general_alloc.1.push(solve_alloc.1 + select_alloc.1);
            }
            eprintln!(
                "K06 {label}: AGREE count={count} full_circle_sections={full_count:?} certainty={} \
                 | kernel n={} cold us={} warm us={} allocs={} bytes={} \
                 | general n={general_repetitions} cold us={} (half-selection us={}) warm us={} allocs={} bytes={} \
                 | general generators-above-center={general_fields:?} kernel points importable={kernel_importable:?}",
                general.certainty(),
                REPETITIONS,
                spread(kernel_time),
                spread(kernel_warm),
                median_u64(kernel_alloc.0),
                median_u64(kernel_alloc.1),
                spread(general_time),
                spread(select_time),
                if general_warm.is_empty() {
                    "-".into()
                } else {
                    spread(general_warm)
                },
                median_u64(general_alloc.0),
                median_u64(general_alloc.1),
            );
        }
    }
    assert!(failures.is_empty(), "K06 comparison failures: {failures:?}");
}

/// The general route imports every substituted coefficient from the circle
/// center separately and joins each import with the first
/// (`PolynomialPoint2::selected_root_candidates`). This reports whether two
/// imports of one retained center share field authority, and what joining
/// them costs, for each fixture.
#[test]
#[ignore = "K06 diagnostic: run in release with --ignored --nocapture"]
fn k06_center_field_imports() {
    for (name, fixture) in [
        ("sqrt-center", sqrt_center as Fixture),
        ("cubic-cusp", cubic_cusp),
        ("ellipse-cusp", ellipse_cusp),
    ] {
        let policy = CurveContext::STRICT;
        let circle = fixture(&policy);
        let center = decided_ok(circle.center_point_evidence(&policy));
        let ((first, second), import, _) = measured(|| {
            (
                coordinate(&center, true).unwrap(),
                coordinate(&center, false).unwrap(),
            )
        });
        let shared = first.field().shares_authority(second.field());
        let (joined, join, (calls, bytes)) =
            measured(|| crate::selected_field::joined(&first, &second, &policy).unwrap());
        eprintln!(
            "K06 center imports {name}: shared_authority={shared} \
             joined_is_first={} import_us={:.1} join_us={:.1} join_allocs={calls} join_bytes={bytes}",
            joined[0].field().shares_authority(first.field()),
            import.as_secs_f64() * 1e6,
            join.as_secs_f64() * 1e6,
        );
    }
}

/// Agreement must reject terminal equality even when both point APIs return true.
#[test]
fn k06_qualified_agreement_is_not_certified() {
    let policy = CurveContext::APPROXIMATE_512;
    let point = |x| CurvePoint2::from(Point2::new(x, Real::zero()));
    let exact = Outcome::Certified(vec![point(Real::zero())]);
    let symbolic = Outcome::Certified(vec![point(
        crate::test_support::terminally_unresolved_zero(),
    )]);
    let result = crate::evaluate_under(policy.predicate_policy(), || {
        agreement(&exact, &symbolic, &policy)
    });
    assert_eq!(
        result.certainty(),
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        result.into_unverified(),
        Err(ComparisonFailure::Incomplete(_))
    ));
}

/// A callback that never polls still loses its result when no time remains.
#[test]
fn k06_overdue_route_is_not_certified() {
    let overdue = with_deadline(Duration::ZERO, || Ok(42)).unwrap_err();
    let checked = with_deadline(Duration::ZERO, || {
        let stop = hypersolve::work_budget::exhaustion().expect("expired budget");
        assert_eq!(stop.kind(), hypersolve::work_budget::WorkKind::Cancellation);
        Ok(42)
    })
    .unwrap_err();
    assert!(matches!(&checked, Outcome::Uncertain(reason) if reason.contains("deadline")));
    assert!(matches!(&overdue, Outcome::Uncertain(reason) if reason.contains("deadline")));
    let empty = Outcome::Certified(Vec::new());
    let error = agreement(&empty, &overdue, &CurveContext::STRICT).unwrap_err();
    assert!(matches!(error, ComparisonFailure::Incomplete(_)));
    assert!(error.to_string().starts_with("INCOMPLETE"));
    assert_eq!(with_deadline(AGREEMENT_DEADLINE, || Ok(42)).unwrap(), 42);
}

/// A qualified step cannot be used as a certified empty contact set.
/// Neither a changed count, a duplicate nor a different point may pass.
#[test]
fn k06_timed_result_requires_certified_matching_points() {
    let policy = CurveContext::APPROXIMATE_512;
    assert!(matches!(
        certified(&policy, || {
            policy.observe_approximate_512();
            Outcome::Certified(Vec::new())
        }),
        Err(Outcome::Approximate)
    ));
    let point = |x: i32| CurvePoint2::from(Point2::new(Real::from(x), Real::zero()));
    let pair = Outcome::Certified(vec![point(0), point(1)]);
    for other in [vec![], vec![point(0), point(0)], vec![point(1), point(2)]] {
        let error = agreement(&pair, &Outcome::Certified(other), &policy).unwrap_err();
        assert!(matches!(error, ComparisonFailure::Disagreement(_)));
        assert!(error.to_string().starts_with("DISAGREE"));
    }
    let reversed = Outcome::Certified(vec![point(1), point(0)]);
    assert_eq!(agreement(&pair, &reversed, &policy).unwrap(), 2);
}

/// For the upper half of the radius-two circle centered at (√½, 0),
/// y = x/3 + 1 crosses twice, while y = x/3 − 1 stays below the diameter
/// throughout the disk. Both supporting lines cut the full circle twice.
#[test]
fn k06_square_root_center_keeps_both_and_neither_section() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (intercept, expected) in [(1024, 2), (-1024, 0)] {
            let line = Line::new(intercept, [-338, 430]);
            let (circle, chord, branch) = certified(&policy, || {
                (sqrt_center(&policy), line.chord(&policy), line.branch())
            })
            .unwrap();
            let kernel = certified(&policy, || kernel_route(&circle, &chord, &policy)).unwrap();
            let (_, sections) = certified(&policy, || {
                general_route_sections(&circle, &branch, &policy)
            })
            .unwrap()
            .unwrap();
            assert_eq!(sections.len(), 2);
            let general =
                certified(&policy, || general_route_select(&circle, sections, &policy)).unwrap();
            assert_eq!(agreement(&kernel, &general, &policy).unwrap(), expected);
        }
    }
}
