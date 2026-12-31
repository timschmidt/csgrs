//! Performance atlas for Hyperdynamics: validated ODE preparation, single-step
//! certification and whole-horizon integration across fields, horizons, Taylor
//! orders, state dimensions, initial-box widths, step sizes, noise-column caps
//! and nonlinearity. Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperdynamics --all-features --example perf_atlas -- --out atlas.json`.
//!
//! Each kernel budget has finite graph and scalar allowances. Most series
//! allow 2^20 scalar bits per stage. One series uses the library default.
//! A native worker requests cancellation if a watched budget exceeds 1.5 times
//! the sampling ceiling. Only checked stages observe it. Setup, uninstrumented
//! arithmetic and cleanup have no wall-time bound. Hosts without a worker use
//! the same finite budgets and print the missing deadline at startup.
//!
//! Sweep and fuzz failures carry preparation, proposal or proof diagnostics.
//! Resource shapes describe the returned result. Counts depend on the operation
//! (graph nodes, box lanes, matrix entries, segments, windows, cells or noise
//! columns). Depth describes graph depth, trajectory order, subdivision depth
//! or the most nonconstant sensitivity terms retained in any one step.
//! Bit counts measure stored constant payloads or endpoint mantissas. Reports
//! with a shape retain the measured result in one box until the reader runs.
#[path = "perf_atlas/report.rs"]
mod report;
use report::{Job, JobResult, checked, measured, result_status, status_only};

use hyperdynamics::field::{
    EnclosedVectorField, EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    clock::{ClockEvolution, ClockStatus},
    coordinates::{
        CoordinateField,
        qr_evolution::{QrEvolution, QrEvolutionOptions, QrEvolutionStatus, QrProposalPolicy},
    },
    evolution::{
        EvolutionFailure, EvolutionOptions, EvolutionReport, EvolutionRequest, EvolutionStatus,
    },
    picard::{PicardProposal, PicardReport, PicardStatus},
    proposal::Rk4Options,
    reachability::{
        ReachabilityPolicy, ReachabilityReport, ReachabilityRequest, ReachabilityStatus,
    },
    sensitivity::{FlowSensitivity, SensitivityOptions},
    taylor::{FieldTaylorModel, FieldTaylorRequest},
    taylor_flow::{
        FlowTaylorProgram, FlowTaylorReport, FlowTaylorStatus,
        adaptive::{AdaptiveTaylorEvolution, AdaptiveTaylorOptions, AdaptiveTaylorStatus},
        evolution::{FlowTaylorEvolution, FlowTaylorEvolutionStatus},
        noise::{
            FlowNoiseReport, FlowNoiseRequest, FlowNoiseState, FlowNoiseStatus,
            evolution::{FlowNoiseEvolution, FlowNoiseEvolutionOptions, FlowNoiseEvolutionStatus},
        },
    },
};
use hyperinterval::DyadicInterval;
use hyperlattice_interval::{BoxN, IntervalMatrix, IntervalVector};
use hyperreal::{Rational, Real};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{CoordinateChange, ExpressionBudget, ExpressionProgram},
    work_budget::CancellationToken,
};
use perf_atlas::{Atlas, Rng, Shaped, powers_of_two};
use std::{
    any::Any,
    cell::{Cell, RefCell},
    collections::HashMap,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

// ---------------------------------------------------------------------------
// Budgets and the watchdog
// ---------------------------------------------------------------------------

thread_local! {
    /// Per-stage scalar ceiling for this thread's currently executing atlas job.
    static SCALAR_BITS: Cell<u64> = const { Cell::new(1 << 20) };
}

/// Atlas work limits at the current scalar ceiling. Graph work saturates at the host word size.
fn policy() -> EnclosurePolicy {
    EnclosurePolicy {
        graph_entries: 100_000_000,
        graph_work: usize::try_from(1_000_000_000_000u64).unwrap_or(usize::MAX),
        scalar_bits: SCALAR_BITS.get(),
        scalar_work: 1 << 62,
        ..EnclosurePolicy::default()
    }
}

/// Latest watched budget for a single serial atlas invocation.
type Watch = Arc<Mutex<Option<(Instant, CancellationToken)>>>;
thread_local! {
    /// Present only while this thread runs with a live watchdog worker.
    static WATCH: RefCell<Option<Watch>> = const { RefCell::new(None) };
}

/// Restore the previous registration on normal exit or unwind.
struct InstalledWatch(
    /// Worker state that was active before this invocation, if any.
    Option<Watch>,
);
impl Drop for InstalledWatch {
    /// Release this run's budget token and restore the previous registration.
    fn drop(&mut self) {
        WATCH.replace(self.0.take());
    }
}

/// Start fresh finite counters and register this budget with the active worker.
fn budget() -> EnclosureBudget {
    let mut budget = EnclosureBudget::new(policy());
    WATCH.with_borrow(|watch| {
        if let Some(watch) = watch {
            let token = CancellationToken::new();
            *watch.lock().unwrap() = Some((Instant::now(), token.clone()));
            budget.set_cancellation(Some(token));
        }
    });
    budget
}

/// Run the serial atlas while a scoped worker polls the latest budget. Dropping
/// the channel wakes the worker on return or unwind.
fn with_watchdog(limit: Duration, run: impl FnOnce()) {
    std::thread::scope(|scope| {
        let (stop, running) = std::sync::mpsc::channel::<()>();
        let watch: Watch = Arc::default();
        let active = watch.clone();
        let worker = std::thread::Builder::new().spawn_scoped(scope, move || {
            while let Err(std::sync::mpsc::RecvTimeoutError::Timeout) =
                running.recv_timeout(Duration::from_millis(5))
            {
                let mut watched = active.lock().unwrap();
                if let Some((start, token)) = watched.as_ref()
                    && start.elapsed() > limit
                {
                    token.cancel();
                    *watched = None;
                }
            }
        });
        let registration = match worker {
            Ok(_) => Some(watch),
            Err(error) => {
                eprintln!("atlas watchdog unavailable ({error}); running with finite work budgets");
                None
            }
        };
        let _installed = InstalledWatch(WATCH.replace(registration));
        run();
        drop(stop);
    });
}

// ---------------------------------------------------------------------------
// Exact inputs
// ---------------------------------------------------------------------------

/// State coordinates are exact dyadics on a 2^-48 grid.
const GRID: i32 = -48;

/// Round a fixture center to the nearest 2^-48 grid coordinate. All authored and jittered centers fit in the signed mantissa.
fn center_mantissa(center: f64) -> i64 {
    (center * 2f64.powi(-GRID)).round() as i64
}

/// Construct the exact singleton mantissa × 2^exponent used for times, durations and tolerances.
fn time(mantissa: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::point(mantissa.into(), exponent).unwrap()
}

/// Center a closed interval of width 2^w on the rounded fixture center. With no width, return the singleton.
fn interval(center: f64, width_log2: Option<i32>) -> DyadicInterval {
    let c = time(center_mantissa(center), GRID);
    match width_log2 {
        None => c,
        Some(w) => {
            let radius = DyadicInterval::new((-1).into(), 1.into(), w - 1).unwrap();
            c.add(
                &radius,
                &mut hyperinterval::DyadicBudget::new(1 << 20, 1 << 30),
            )
            .unwrap()
        }
    }
}

/// Insert an exact coefficient with the recipe’s nonzero denominator.
fn rational(numerator: i64, denominator: i64) -> Expr {
    Expr::real(Real::new(
        Rational::from(numerator) / Rational::from(denominator),
    ))
}

/// `2^k` as an exact constant.
fn power_of_two(k: i32) -> Rational {
    Rational::from(2).powi(k.into()).expect("nonzero base")
}

// ---------------------------------------------------------------------------
// Fields
// ---------------------------------------------------------------------------

/// A vector field with its default initial center and step caps.
#[derive(Clone)]
struct Spec {
    /// Cache key and series label.
    name: String,
    /// State dimension.
    n: usize,
    /// Ordered state derivatives shared by jittered fixtures and cached preparations.
    outputs: Arc<[Expr]>,
    /// Prototype state rounded onto the fixture grid before enclosure.
    center: Vec<f64>,
    /// log2 of the step cap for Taylor (order >= 1) integration.
    taylor_step: i32,
    /// log2 of the step cap for first-order Picard integration.
    picard_step: i32,
}

/// Make the symbol for zero-based state coordinate i, reserving symbol zero for time.
fn x(i: usize) -> Expr {
    Expr::anonymous_symbol(SymbolId(i as u32 + 1))
}

/// Time binding shared by the source and the field definition.
const T: SymbolId = SymbolId(0);

impl Spec {
    /// Bind one derivative and one prototype center per state coordinate with family-specific step caps.
    fn new(name: &str, outputs: Vec<Expr>, center: Vec<f64>, taylor: i32, picard: i32) -> Self {
        Self {
            name: name.to_owned(),
            n: outputs.len(),
            outputs: outputs.into(),
            center,
            taylor_step: taylor,
            picard_step: picard,
        }
    }
    /// x' = -x.
    fn decay() -> Self {
        Self::new("linear decay", vec![-x(0)], vec![1.0], -3, -6)
    }
    /// x' = -y, y' = x.
    fn rotation() -> Self {
        Self::new("linear rotation", vec![-x(1), x(0)], vec![1.0, 0.0], -3, -6)
    }
    /// x' = x^2 from 1/2: blows up at t = 2.
    fn riccati() -> Self {
        Self::new("Riccati x'=x²", vec![x(0) * x(0)], vec![0.5], -5, -7)
    }
    /// Van der Pol with mu = 2^k.
    fn van_der_pol_mu(k: i32) -> Self {
        let mu = Expr::real(Real::new(power_of_two(k)));
        let outputs = vec![x(1), mu * (Expr::int(1) - x(0) * x(0)) * x(1) - x(0)];
        Self::new(
            &format!("Van der Pol mu=2^{k}"),
            outputs,
            vec![2.0, 0.0],
            -4,
            -7,
        )
    }
    /// Use unit damping and the standard atlas center (2, 0).
    fn van_der_pol() -> Self {
        Self {
            name: "Van der Pol".to_owned(),
            ..Self::van_der_pol_mu(0)
        }
    }
    /// x' = x - xy, y' = xy - y.
    fn lotka_volterra() -> Self {
        Self::new(
            "Lotka-Volterra",
            vec![x(0) - x(0) * x(1), x(0) * x(1) - x(1)],
            vec![1.5, 1.0],
            -4,
            -7,
        )
    }
    /// Classic Lorenz (10, 28, 8/3).
    fn lorenz() -> Self {
        Self::new(
            "Lorenz",
            vec![
                Expr::int(10) * (x(1) - x(0)),
                x(0) * (Expr::int(28) - x(2)) - x(1),
                x(0) * x(1) - rational(8, 3) * x(2),
            ],
            vec![1.0, 1.0, 1.0],
            -7,
            -10,
        )
    }
    /// Lorenz-96 with forcing 8 near its equilibrium, in the positive dimensions compiled by this atlas.
    fn lorenz96(n: usize) -> Self {
        let outputs = (0..n)
            .map(|i| {
                let previous = (i + n - 1) % n;
                let previous_two = (previous + n - 1) % n;
                (x((i + 1) % n) - x(previous_two)) * x(previous) - x(i) + Expr::int(8)
            })
            .collect();
        let center = (0..n)
            .map(|i| if i == 0 { 8.015625 } else { 8.0 })
            .collect();
        Self::new(&format!("Lorenz-96 n={n}"), outputs, center, -6, -9)
    }
    /// Bidiagonal linear chain x_i' = -x_i + x_{i+1}.
    fn chain(n: usize) -> Self {
        let outputs = (0..n)
            .map(|i| if i + 1 < n { x(i + 1) - x(i) } else { -x(i) })
            .collect();
        Self::new(
            &format!("linear chain n={n}"),
            outputs,
            vec![1.0; n],
            -3,
            -6,
        )
    }
    /// Dense linear x_i' = -x_i + sum_j (j-i)/(4n) x_j.
    fn dense(n: usize) -> Self {
        let outputs = (0..n)
            .map(|i| {
                (0..n).fold(-x(i), |sum, j| {
                    if i == j {
                        sum
                    } else {
                        sum + rational(j as i64 - i as i64, 4 * n as i64) * x(j)
                    }
                })
            })
            .collect();
        Self::new(
            &format!("dense linear n={n}"),
            outputs,
            vec![1.0; n],
            -3,
            -6,
        )
    }
    /// x' = -x^p.
    fn power(p: i64) -> Self {
        Self::new(
            &format!("x'=-x^{p}"),
            vec![-x(0).powi(p)],
            vec![1.0],
            -4,
            -7,
        )
    }
    /// x' = -sum_{k=1..p} x^k / k, written as separate monomials.
    fn polynomial(p: i64) -> Self {
        let rhs = (1..=p).fold(Expr::int(0), |sum, k| sum - rational(1, k) * x(0).powi(k));
        Self::new(&format!("poly deg {p}"), vec![rhs], vec![0.5], -4, -7)
    }
    /// x' = -(x*x*...*x), a product chain of p factors.
    fn product(p: i64) -> Self {
        let rhs = (1..p).fold(x(0), |prod, _| prod * x(0));
        Self::new(&format!("product {p}"), vec![-rhs], vec![1.0], -4, -7)
    }
    /// The same field with a randomly moved center.
    fn jitter(&self, rng: &mut Rng, scale: f64) -> Self {
        let mut out = self.clone();
        for c in &mut out.center {
            *c += (rng.unit() - 0.5) * scale;
        }
        out
    }
    /// Compile the time binding followed by state bindings and retain the authoritative graph.
    fn definition(&self) -> Setup<FieldDefinition> {
        let state: Vec<_> = (0..self.n).map(|i| SymbolId(i as u32 + 1)).collect();
        let bindings: Vec<_> = std::iter::once(T).chain(state.iter().copied()).collect();
        let source = ExpressionProgram::compile(
            &self.outputs,
            &bindings,
            &mut ExpressionBudget::new(100_000_000, 1_000_000_000),
        )?;
        Ok(FieldDefinition {
            source: source.definition().clone(),
            time: T,
            state,
        })
    }
}

/// Use two nominal steps for the Lorenz short-horizon fixture and four for the other families.
fn short(spec: &Spec) -> u64 {
    if spec.name == "Lorenz" { 2 } else { 4 }
}

thread_local! {
    /// Successful preparations indexed by workload and checked against the original derivatives.
    static CACHE: RefCell<HashMap<String, Box<dyn Any>>> = RefCell::new(HashMap::new());
}

/// Input preparation can fail before the timed operation starts.
type Setup<T> = Result<T, Box<dyn std::error::Error>>;

/// Reuse a successful preparation when type and source agree. A changed source replaces the entry only after a successful build.
fn cached<V: Clone + 'static>(
    spec: &Spec,
    key: String,
    build: impl FnOnce() -> Setup<V>,
) -> Setup<V> {
    if let Some(v) = CACHE.with(|c| {
        c.borrow()
            .get(&key)
            .and_then(|v| v.downcast_ref::<(Arc<[Expr]>, V)>())
            .filter(|(source, _)| Arc::ptr_eq(source, &spec.outputs) || source == &spec.outputs)
            .map(|(_, value)| value.clone())
    }) {
        return Ok(v);
    }
    let v = build()?;
    CACHE.with(|c| {
        c.borrow_mut()
            .insert(key, Box::new((spec.outputs.clone(), v.clone())))
    });
    Ok(v)
}

/// Prepare the field and symbolic Jacobian, sharing a prior preparation of the same source.
fn field<const N: usize>(spec: &Spec) -> Setup<ExpressionField<N>> {
    cached(spec, format!("field:{}", spec.name), || {
        Ok(ExpressionField::from_definition(
            spec.definition()?,
            &mut budget(),
        )?)
    })
}

/// Prepare or reuse the trajectory coefficient stages for this source and order.
fn program<const N: usize>(spec: &Spec, order: usize) -> Setup<FlowTaylorProgram<N>> {
    cached(spec, format!("program:{}:{order}", spec.name), || {
        Ok(field::<N>(spec)?.flow_taylor(order, &mut budget())?)
    })
}

/// Round each recipe center onto the common grid and attach the requested exact width.
fn initial<const N: usize>(spec: &Spec, width: Option<i32>) -> BoxN<DyadicInterval, N> {
    BoxN::new(std::array::from_fn(|i| interval(spec.center[i], width))).unwrap()
}

/// Horizon `[0, steps * 2^step]`.
fn request<const N: usize>(
    spec: &Spec,
    width: Option<i32>,
    steps: u64,
    step: i32,
) -> EvolutionRequest<N> {
    EvolutionRequest {
        start: time(0, 0),
        end: time(steps as i64, step),
        initial: initial(spec, width),
    }
}

/// Step cap `2^step`, with room for halvings over `steps` nominal steps.
fn options(steps: u64, step: i32) -> EvolutionOptions {
    EvolutionOptions {
        maximum_step: Some(time(1, step)),
        maximum_steps: (steps as usize).saturating_mul(64).saturating_add(256),
        ..EvolutionOptions::default()
    }
}

/// Search for a single unhalved Picard step. A halving-limit stop retains the
/// last actually tested candidate for the certification workload. Propagate a
/// budget or field failure even when an earlier attempt produced a proposal.
fn proposal<const N: usize>(
    f: &ExpressionField<N>,
    initial: BoxN<DyadicInterval, N>,
    step: i32,
    budget: &mut EnclosureBudget,
) -> Setup<PicardProposal<N>> {
    let search = f.integrate(
        EvolutionRequest {
            start: time(0, 0),
            end: time(1, step),
            initial,
        },
        EvolutionOptions {
            maximum_step: Some(time(1, step)),
            maximum_steps: 1,
            maximum_halvings: 0,
            maximum_expansions: 48,
        },
        budget,
    );
    let proposal = match search.status() {
        EvolutionStatus::Completed => search.segments().next(),
        EvolutionStatus::Stopped(EvolutionFailure::HalvingLimit { .. }) => {
            search.attempts().last().map(|a| a.report())
        }
        status => return Err(format!("Picard proposal search: {status:?}").into()),
    };
    Ok(proposal
        .ok_or("Picard search returned no attempted candidate")?
        .proposal()
        .clone())
}

/// Prepare the exact identity basis with zero origin for frame comparisons and transitions.
fn identity_chart<const N: usize>(spec: &Spec) -> Setup<CoordinateField<N>> {
    cached(spec, format!("chart:{}", spec.name), || {
        let a: Vec<Vec<Real>> = (0..N)
            .map(|i| {
                (0..N)
                    .map(|j| if i == j { Real::one() } else { Real::zero() })
                    .collect()
            })
            .collect();
        Ok(field::<N>(spec)?.in_coordinates(
            CoordinateChange {
                variables: (0..N).map(|i| SymbolId(i as u32 + 1)).collect(),
                to_source: a.clone(),
                from_source: a,
                origin: vec![Real::zero(); N],
            },
            &mut budget(),
        )?)
    })
}

/// Unit upper-bidiagonal `A = I + superdiagonal`, its exact inverse and the
/// rounded initial-box center as origin.
fn bidiagonal_change(spec: &Spec) -> CoordinateChange {
    let n = spec.n;
    let to_source = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| Real::from(i64::from(i == j || j == i + 1)))
                .collect()
        })
        .collect();
    let from_source = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| {
                    if j < i {
                        Real::zero()
                    } else if (j - i) % 2 == 0 {
                        Real::one()
                    } else {
                        -Real::one()
                    }
                })
                .collect()
        })
        .collect();
    CoordinateChange {
        variables: (0..n).map(|i| SymbolId(i as u32 + 1)).collect(),
        to_source,
        from_source,
        origin: spec
            .center
            .iter()
            .map(|&c| Real::new(Rational::from(center_mantissa(c)) * power_of_two(GRID)))
            .collect(),
    }
}

// ---------------------------------------------------------------------------
// Timed operations
// ---------------------------------------------------------------------------

/// Print recorded failures when ATLAS_DEBUG is present in the environment.
fn debug() -> bool {
    /// Sample presence of the debug environment variable once per process.
    static DEBUG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *DEBUG.get_or_init(|| std::env::var_os("ATLAS_DEBUG").is_some())
}

/// Preserve the original proof status when the requested operation stopped or rejected its input.
macro_rules! done {
    ($status:expr, $pattern:pat) => {
        match $status {
            $pattern => Ok(()),
            status => Err(format!("{status:?}")),
        }
    };
}

// ---------------------------------------------------------------------------
// Per-series policy and timed operations
// ---------------------------------------------------------------------------

/// Restore the caller's scalar limit after a default-limit job, including on unwind.
struct RestoreBits(
    /// Previous per-stage bit limit on the current thread.
    u64,
);
impl Drop for RestoreBits {
    /// Reinstate the saved allowance before any later callback runs.
    fn drop(&mut self) {
        SCALAR_BITS.set(self.0);
    }
}

/// Apply the library's scalar ceiling during this call, including nested budget creation.
fn default_bits(job: Job) -> Job {
    Box::new(move || {
        let _restore = RestoreBits(SCALAR_BITS.replace(EnclosurePolicy::default().scalar_bits));
        job()
    })
}

/// Execute the prepared workload and optionally print its recorded failure.
fn call(job: &Job) -> Shaped<JobResult> {
    let report = job();
    if let Err(error) = &report.value
        && debug()
    {
        eprintln!("    failed: {error}");
    }
    report
}

/// Offer a new QR frame at each eligible window.
const EVERY: QrProposalPolicy = QrProposalPolicy::EveryWindow;
/// After a retained-frame win, bound the deferred proposal interval at sixteen windows.
const BACKOFF: QrProposalPolicy = QrProposalPolicy::Backoff {
    maximum_interval: 16,
};

/// Whole-horizon integration method.
#[derive(Clone, Copy)]
enum Method {
    /// Native first-order Picard steps (`ExpressionField::integrate`).
    Picard,
    /// Cartesian Taylor evolution (`FlowTaylorProgram::integrate`).
    Taylor(
        /// Trajectory Taylor order.
        usize,
    ),
    /// Correlated affine-noise evolution (`integrate_noise`) with a column cap.
    Noise(
        /// Trajectory Taylor order.
        usize,
        /// Maximum retained noise columns.
        usize,
    ),
    /// QR-frame evolution (`integrate_qr`) with a Taylor order and proposal schedule.
    Qr(
        /// Taylor order, with zero selecting Picard.
        usize,
        /// Schedule for frame proposals.
        QrProposalPolicy,
    ),
    /// Adaptive Taylor order up to the maximum, with an endpoint remainder limit 2^k.
    Adaptive(
        /// Highest selectable Taylor order.
        usize,
        /// Base-two logarithm of the endpoint remainder limit.
        i32,
    ),
}

/// A prepared or timed operation and the independent inputs varied by its series.
enum Op {
    /// Validate a compiled field definition and construct its Jacobian.
    FromDefinition,
    /// Enclose the state derivative at time zero.
    Image(
        /// Log2 state width, or a point when absent.
        Option<i32>,
    ),
    /// Enclose the state Jacobian at time zero.
    Jacobian(
        /// Log2 state width, or a point when absent.
        Option<i32>,
    ),
    /// Construct a multivariate field model over a time/state box.
    TaylorModel {
        /// Requested polynomial or trajectory order.
        order: usize,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
    },
    /// Prepare trajectory Taylor coefficient stages.
    Prepare(
        /// Highest trajectory order requested.
        usize,
    ),
    /// Restrict an already prepared program to a supported lower order.
    Restrict {
        /// Order of the prepared source.
        from: usize,
        /// Order of the restricted result.
        to: usize,
    },
    /// Replay exact first-order certification on one candidate.
    Picard {
        /// Base-two logarithm of the step cap.
        step: i32,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
    },
    /// Certify one trajectory Taylor step.
    TaylorStep {
        /// Requested polynomial or trajectory order.
        order: usize,
        /// Base-two logarithm of the step cap.
        step: i32,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
    },
    /// Propagate one correlated affine state and certify its residual.
    NoiseStep {
        /// Requested polynomial or trajectory order.
        order: usize,
        /// Base-two logarithm of the step cap.
        step: i32,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
        /// Maximum number of retained noise columns.
        noise: usize,
    },
    /// Build a floating proposal and optionally replay the exact verifier.
    Rk4 {
        /// Base-two logarithm of the step cap.
        step: i32,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
        /// Require the Picard proof after generating the candidate.
        certify: bool,
    },
    /// Evolve the full requested horizon from a state box.
    Integrate {
        /// Whole-horizon method used to construct the source trajectory.
        method: Method,
        /// Number of nominal step caps in the horizon.
        steps: u64,
        /// Base-two logarithm of the step cap.
        step: Option<i32>,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
    },
    /// Cover the endpoint by subdividing the initial state.
    Reach {
        /// Number of nominal step caps in the horizon.
        steps: u64,
        /// Base-two logarithm of the initial state width.
        width: Option<i32>,
        /// Base-two logarithm of the reachability tolerance.
        epsilon: i32,
    },
    /// Solve on the normalized clock over physical time [0, steps/3].
    RationalTime {
        /// Numerator n in the physical duration n/3.
        steps: u64,
    },
    /// Derive a whole-horizon initial-state derivative from the prepared source.
    Sensitivity {
        /// Whole-horizon method used to construct the source trajectory.
        method: Method,
        /// Number of nominal step caps in the horizon.
        steps: u64,
        /// Number of nonconstant Peano–Baker terms per segment.
        terms: usize,
        /// Base-two logarithm of the initial state width.
        width: i32,
    },
    /// Certify the bidiagonal basis and prepare the transformed field.
    InCoordinates,
    /// Factor a supplied triangular basis and prepare its transformed field.
    InQr,
    /// Prepare a chart transition or evaluate a box using the prepared transition.
    Transition {
        /// Time evaluation of a box through the transition when set.
        enclose: bool,
    },
}

/// Dispatch only the six compiled state dimensions and return preparation errors through the harness.
fn job(spec: &Spec, op: Op) -> Job {
    /// Instantiate the matching fixed-size field operations for the runtime fixture dimension.
    macro_rules! with_n {
        ($($n:literal)*) => {
            match spec.n {
                $($n => { job_n::<$n>(spec, op) })*
                n => Err(format!("unsupported atlas dimension {n}").into()),
            }
        };
    }
    with_n!(1 2 3 4 6 8).unwrap_or_else(|error| {
        let diagnostic = format!("fixture preparation: {error}");
        status_only(move || Err(diagnostic.clone()))
    })
}

/// Prepare typed inputs before the timer. Call the selected kernel with a fresh budget per invocation.
fn job_n<const N: usize>(spec: &Spec, op: Op) -> Setup<Job> {
    Ok(match op {
        Op::FromDefinition => {
            let definition = spec.definition()?;
            measured(
                move || ExpressionField::<N>::from_definition(definition.clone(), &mut budget()),
                result_status,
            )
        }
        Op::Image(width) => {
            let (f, b) = (field::<N>(spec)?, initial::<N>(spec, width));
            measured(
                move || f.image(&time(0, 0), &b, &mut budget()),
                result_status,
            )
        }
        Op::Jacobian(width) => {
            let (f, b) = (field::<N>(spec)?, initial::<N>(spec, width));
            measured(
                move || f.jacobian(&time(0, 0), &b, &mut budget()),
                result_status,
            )
        }
        Op::TaylorModel { order, width } => {
            let f = field::<N>(spec)?;
            let request = FieldTaylorRequest {
                time: DyadicInterval::new(0.into(), 1.into(), spec.taylor_step).unwrap(),
                state: initial::<N>(spec, width),
                order,
            };
            measured(
                move || f.taylor_model(request.clone(), &mut budget()),
                result_status,
            )
        }
        Op::Prepare(order) => {
            let f = field::<N>(spec)?;
            measured(move || f.flow_taylor(order, &mut budget()), result_status)
        }
        Op::Restrict { from, to } => {
            let p = program::<N>(spec, from)?;
            measured(move || p.restrict_order(to, &mut budget()), result_status)
        }
        Op::Picard { step, width } => {
            let f = field::<N>(spec)?;
            let p = proposal(&f, initial(spec, width), step, &mut budget())?;
            measured(
                move || f.certify_step(p.clone(), &mut budget()),
                |r| done!(r.status(), PicardStatus::Certified),
            )
        }
        Op::TaylorStep { order, step, width } => {
            let program = program::<N>(spec, order)?;
            let p = proposal(
                &field::<N>(spec)?,
                initial(spec, width),
                step,
                &mut budget(),
            )?;
            measured(
                move || program.certify_step(p.clone(), &mut budget()),
                |r| done!(r.status(), FlowTaylorStatus::Certified),
            )
        }
        Op::NoiseStep {
            order,
            step,
            width,
            noise,
        } => {
            let program = program::<N>(spec, order)?;
            let start = initial::<N>(spec, width);
            let p = proposal(&field::<N>(spec)?, start.clone(), step, &mut budget())?;
            let state = Arc::new(FlowNoiseState::new(time(0, 0), start, &mut budget())?);
            let request = FlowNoiseRequest {
                end: time(1, step),
                candidate: p.candidate,
                maximum_noise: noise,
                remainder: Default::default(),
                round_coefficients: true,
                column_cutoff_bits: Some(16),
            };
            measured(
                move || program.certify_noise_step(state.clone(), request.clone(), &mut budget()),
                |r| done!(r.status(), FlowNoiseStatus::Certified),
            )
        }
        Op::Rk4 {
            step,
            width,
            certify,
        } => {
            let f = field::<N>(spec)?;
            let proposer = f.rk4_proposer(&mut budget())?;
            let request = request::<N>(spec, width, 1, step);
            status_only(move || {
                let mut b = budget();
                match proposer.propose(request.clone(), Rk4Options::default(), &mut b) {
                    Ok(p) if certify => {
                        done!(p.certify(&mut b).proof().status(), PicardStatus::Certified)
                    }
                    Ok(_) => Ok(()),
                    Err(error) => Err(error.to_string()),
                }
            })
        }
        Op::Integrate {
            method,
            steps,
            step,
            width,
        } => integrate::<N>(spec, method, steps, step, width)?,
        Op::Sensitivity {
            method,
            steps,
            terms,
            width,
        } => sensitivity::<N>(spec, method, steps, terms, width)?,
        Op::Reach {
            steps,
            width,
            epsilon,
        } => {
            let f = field::<N>(spec)?;
            let step = spec.picard_step;
            let request = ReachabilityRequest {
                evolution: request::<N>(spec, width, steps, step),
                epsilon: time(1, epsilon),
            };
            let policy = ReachabilityPolicy {
                evolution: options(steps, step),
                ..ReachabilityPolicy::default()
            };
            measured(
                move || f.reach(request.clone(), policy.clone(), &mut budget()),
                |r| done!(r.status(), ReachabilityStatus::Completed),
            )
        }
        Op::RationalTime { steps } => {
            // Physical span [0, steps/3]; tau steps keep physical steps <= 2^picard_step.
            let f = field::<N>(spec)?;
            let clock = f.on_time_span(
                Rational::from(0),
                Rational::from(steps as i64) / Rational::from(3),
                &mut budget(),
            )?;
            let tau = -(((steps as f64 / 3.0).log2().ceil() as i32) - spec.picard_step);
            let start = initial::<N>(spec, Some(-20));
            let opts = options(steps, tau);
            measured(
                move || clock.integrate(start.clone(), opts.clone(), &mut budget()),
                |r| done!(r.status(), ClockStatus::Completed),
            )
        }
        Op::InCoordinates => {
            let f = field::<N>(spec)?;
            let change = bidiagonal_change(spec);
            measured(
                move || f.in_coordinates(change.clone(), &mut budget()),
                result_status,
            )
        }
        Op::InQr => {
            // Lower-triangular all-ones basis: orthonormalization needs square roots.
            let f = field::<N>(spec)?;
            let basis: Vec<Vec<Real>> = (0..N)
                .map(|i| (0..N).map(|j| Real::from(i64::from(j <= i))).collect())
                .collect();
            let origin = bidiagonal_change(spec).origin;
            status_only(move || {
                checked(f.in_qr_coordinates(basis.clone(), origin.clone(), &mut budget()))
                    .map(|_| ())
            })
        }
        Op::Transition { enclose } => {
            let from = identity_chart::<N>(spec)?;
            let to = field::<N>(spec)?.in_coordinates(bidiagonal_change(spec), &mut budget())?;
            if enclose {
                let transition = from.transition_to(&to, &mut budget())?;
                let b = initial::<N>(spec, Some(-8));
                status_only(move || {
                    checked(transition.enclose(b.clone(), &mut budget())).map(|_| ())
                })
            } else {
                status_only(move || checked(from.transition_to(&to, &mut budget())).map(|_| ()))
            }
        }
    })
}

/// Prepare the chosen whole-horizon controller, step cap and enclosure, then require completion.
fn integrate<const N: usize>(
    spec: &Spec,
    method: Method,
    steps: u64,
    step: Option<i32>,
    width: Option<i32>,
) -> Setup<Job> {
    let step = step.unwrap_or(match method {
        Method::Picard => spec.picard_step,
        Method::Taylor(0) | Method::Noise(0, _) | Method::Qr(0, _) => spec.picard_step,
        _ => spec.taylor_step,
    });
    let request = request::<N>(spec, width, steps, step);
    let opts = options(steps, step);
    Ok(match method {
        Method::Picard => {
            let f = field::<N>(spec)?;
            measured(
                move || f.integrate(request.clone(), opts.clone(), &mut budget()),
                |r| done!(r.status(), EvolutionStatus::Completed),
            )
        }
        Method::Taylor(order) => {
            let p = program::<N>(spec, order)?;
            measured(
                move || p.integrate(request.clone(), opts.clone(), &mut budget()),
                |r| done!(r.status(), FlowTaylorEvolutionStatus::Completed),
            )
        }
        Method::Noise(order, noise) => {
            let p = program::<N>(spec, order)?;
            let state = Arc::new(FlowNoiseState::new(
                time(0, 0),
                request.initial,
                &mut budget(),
            )?);
            let options = FlowNoiseEvolutionOptions {
                maximum_noise: noise,
                remainder: Default::default(),
                native: opts,
                ..FlowNoiseEvolutionOptions::default()
            };
            let end = request.end;
            measured(
                move || {
                    p.integrate_noise(state.clone(), end.clone(), options.clone(), &mut budget())
                },
                |r| done!(r.status(), FlowNoiseEvolutionStatus::Completed),
            )
        }
        Method::Qr(order, proposals) => {
            let chart = identity_chart::<N>(spec)?;
            // One frame selection per four nominal steps.
            let windows = steps.div_ceil(4);
            let options = QrEvolutionOptions {
                window: time(1, step + 2),
                maximum_windows: windows as usize + 4,
                taylor_order: (order > 0).then_some(order),
                native: opts,
                proposals,
            };
            measured(
                move || chart.integrate_qr(request.clone(), options.clone(), &mut budget()),
                |r| done!(r.status(), QrEvolutionStatus::Completed),
            )
        }
        Method::Adaptive(maximum_order, limit) => {
            let controller = field::<N>(spec)?.adaptive_taylor(AdaptiveTaylorOptions {
                minimum_order: 1,
                maximum_order,
                remainder_limits: std::array::from_fn(|_| time(1, limit)),
                maximum_quality_halvings: 16,
                native: opts,
            });
            measured(
                move || controller.integrate(request.clone(), &mut budget()),
                |r| done!(r.status(), AdaptiveTaylorStatus::Completed),
            )
        }
    })
}

/// Times `sensitivity` over a source evolution built once, outside the timer,
/// from a box of width 2^width. Stopped sources are marked as failures.
fn sensitivity<const N: usize>(
    spec: &Spec,
    method: Method,
    steps: u64,
    terms: usize,
    width: i32,
) -> Setup<Job> {
    let step = match method {
        Method::Picard | Method::Taylor(0) | Method::Noise(0, _) | Method::Qr(0, _) => {
            spec.picard_step
        }
        _ => spec.taylor_step,
    };
    let request = request::<N>(spec, Some(width), steps, step);
    let opts = options(steps, step);
    let options = SensitivityOptions { terms };
    let build = budget;
    /// Require the derivative for the whole horizon, including a zero-duration
    /// identity. Report the original stop if only a prefix was available.
    macro_rules! timed {
        ($source:expr) => {{
            let source = Arc::new($source);
            measured(
                move || source.sensitivity(options, &mut budget()),
                |r| {
                    let sensitivity = checked(r.as_ref())?;
                    sensitivity
                        .end_matrix()
                        .map(|_| ())
                        .ok_or_else(|| format!("{:?}", sensitivity.source().status()))
                },
            )
        }};
    }
    Ok(match method {
        Method::Picard => timed!(field::<N>(spec)?.integrate(request, opts, &mut build())),
        Method::Taylor(order) => {
            timed!(program::<N>(spec, order)?.integrate(request, opts, &mut build()))
        }
        Method::Qr(order, proposals) => timed!(identity_chart::<N>(spec)?.integrate_qr(
            request,
            QrEvolutionOptions {
                window: time(1, step + 2),
                maximum_windows: steps.div_ceil(4) as usize + 4,
                taylor_order: (order > 0).then_some(order),
                native: opts,
                proposals,
            },
            &mut build()
        )),
        Method::Adaptive(maximum_order, limit) => timed!(
            field::<N>(spec)?
                .adaptive_taylor(AdaptiveTaylorOptions {
                    minimum_order: 1,
                    maximum_order,
                    remainder_limits: std::array::from_fn(|_| time(1, limit)),
                    maximum_quality_halvings: 16,
                    native: opts,
                })
                .integrate(request, &mut build())
        ),
        Method::Noise(order, noise) => timed!(program::<N>(spec, order)?.integrate_noise(
            Arc::new(FlowNoiseState::new(
                time(0, 0),
                request.initial,
                &mut build()
            )?),
            request.end,
            FlowNoiseEvolutionOptions {
                maximum_noise: noise,
                remainder: Default::default(),
                native: opts,
                ..FlowNoiseEvolutionOptions::default()
            },
            &mut build()
        )),
    })
}

// ---------------------------------------------------------------------------
// Sweeps
// ---------------------------------------------------------------------------

/// Publish small exact integer exponents, orders or limits as binary64 axis coordinates.
fn ints(values: &[i32]) -> Vec<f64> {
    values.iter().map(|&v| f64::from(v)).collect()
}

/// Random log2 width in `lo..=hi`.
fn random_width(rng: &mut Rng, lo: i32, hi: i32) -> Option<i32> {
    Some(rng.range(i64::from(lo), i64::from(hi)) as i32)
}

/// Read CLI settings, run the selected series under the available watchdog, and write the atlas.
fn main() {
    let mut atlas = Atlas::from_args("hyperdynamics");
    with_watchdog(atlas.config().single_ceiling * 3 / 2, || {
        run_atlas(&mut atlas)
    });
    atlas.finish();
}

/// Register and execute the selected field, step, evolution, reachability and coordinate workloads.
fn run_atlas(atlas: &mut Atlas) {
    let quick = atlas.config().quick;

    let decay = Spec::decay();
    let rotation = Spec::rotation();
    let riccati = Spec::riccati();
    let vdp = Spec::van_der_pol();
    let lv = Spec::lotka_volterra();
    let lorenz = Spec::lorenz();
    let nonlinear = [&riccati, &vdp, &lv, &lorenz];
    let evolving = [&rotation, &riccati, &vdp, &lorenz];

    let dims: Vec<f64> = vec![1.0, 2.0, 3.0, 4.0, 6.0, 8.0];
    let dim = |m: f64| m as usize;
    let orders: Vec<f64> = ints(&[0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 16]);
    let widths: Vec<f64> = ints(&[-40, -32, -24, -16, -12, -8, -6, -4, -3, -2, -1, 0, 1, 2]);
    let width = |m: f64| Some(m as i32);
    let horizons = powers_of_two(0, if quick { 8 } else { 11 });
    let steps = |m: f64| m as u64;
    let noise_width = Some(-6);
    let near_point = Some(-20);

    // ----- field construction and images -----
    atlas.operation(
        "field",
        "from_definition by dimension",
        "state dimension",
        "ExpressionField::from_definition: validate the source and regenerate the symbolic Jacobian, for N-dimensional families.",
    );
    for (kind, family) in [
        ("linear chain", Spec::chain as fn(usize) -> Spec),
        ("dense linear", Spec::dense),
        ("Lorenz-96", Spec::lorenz96),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| job(&family(dim(m)), Op::FromDefinition),
            call,
        );
    }

    atlas.operation(
        "field",
        "from_definition by nonlinearity",
        "polynomial degree",
        "ExpressionField::from_definition for a one-dimensional field of growing polynomial degree (Jacobian regeneration grows with the expression).",
    );
    let degrees = powers_of_two(0, 6);
    for (kind, family) in [
        ("monomial -x^p", Spec::power as fn(i64) -> Spec),
        ("dense polynomial", Spec::polynomial),
        ("product chain", Spec::product),
    ] {
        atlas.sweep(
            kind,
            &degrees,
            |m, _| job(&family(m as i64), Op::FromDefinition),
            call,
        );
    }

    atlas.operation(
        "field",
        "image by initial width",
        "log2 state-box width",
        "EnclosedVectorField::image: interval enclosure of f(t, X) on a state box of width 2^k around the field's reference point.",
    );
    for spec in nonlinear {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| job(spec, Op::Image(width(m))),
            call,
        );
    }
    atlas.fuzz(
        "Van der Pol, random center and width",
        &ints(&[-32, -16, -8, -4, -2, 0]),
        |m, rng| {
            job(
                &vdp.jitter(rng, 8.0),
                Op::Image(random_width(rng, m as i32 - 4, m as i32)),
            )
        },
        call,
    );

    atlas.operation(
        "field",
        "jacobian by initial width",
        "log2 state-box width",
        "EnclosedVectorField::jacobian: interval enclosure of the state Jacobian on a box of width 2^k.",
    );
    for spec in nonlinear {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| job(spec, Op::Jacobian(width(m))),
            call,
        );
    }

    atlas.operation(
        "field",
        "taylor_model by order",
        "total polynomial degree",
        "ExpressionField::taylor_model: certified multivariate Taylor model of the field on a box with state width 2^-4 and time interval from zero to the field's Taylor step cap.",
    );
    for spec in nonlinear {
        atlas.sweep(
            &spec.name,
            &ints(&[0, 1, 2, 3, 4, 5, 6, 8, 10]),
            |m, _| {
                job(
                    spec,
                    Op::TaylorModel {
                        order: m as usize,
                        width: Some(-4),
                    },
                )
            },
            call,
        );
    }

    // ----- Taylor flow preparation -----
    atlas.operation(
        "taylor-flow",
        "flow_taylor preparation by order",
        "Taylor order",
        "ExpressionField::flow_taylor: build the Lie-derivative coefficient programs through the next-order remainder.",
    );
    for spec in [&decay, &riccati, &vdp, &lorenz] {
        atlas.sweep(
            &spec.name,
            &orders,
            |m, _| job(spec, Op::Prepare(m as usize)),
            call,
        );
    }

    atlas.operation(
        "taylor-flow",
        "flow_taylor preparation by dimension",
        "state dimension",
        "ExpressionField::flow_taylor at order 3 for N-dimensional families.",
    );
    for (kind, family) in [
        ("linear chain", Spec::chain as fn(usize) -> Spec),
        ("dense linear", Spec::dense),
        ("Lorenz-96", Spec::lorenz96),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| job(&family(dim(m)), Op::Prepare(3)),
            call,
        );
    }

    atlas.operation(
        "taylor-flow",
        "flow_taylor preparation by nonlinearity",
        "polynomial degree p of x' = -x^p",
        "ExpressionField::flow_taylor for x' = -x^p at several orders: coefficient programs grow with both degree and order.",
    );
    for order in [2usize, 4, 8] {
        atlas.sweep(
            &format!("order {order}"),
            &powers_of_two(0, 6),
            |m, _| job(&Spec::power(m as i64), Op::Prepare(order)),
            call,
        );
    }

    atlas.operation(
        "taylor-flow",
        "restrict_order from order 10",
        "restricted order",
        "FlowTaylorProgram::restrict_order: share a prepared order-10 program's stages at a lower order.",
    );
    for spec in nonlinear {
        atlas.sweep(
            &spec.name,
            &ints(&[0, 1, 2, 3, 4, 6, 8, 10]),
            |m, _| {
                job(
                    spec,
                    Op::Restrict {
                        from: 10,
                        to: m as usize,
                    },
                )
            },
            call,
        );
    }

    // ----- single steps -----
    let step_sizes = ints(&[-20, -16, -12, -10, -8, -7, -6, -5, -4, -3, -2, -1, 0, 1]);
    atlas.operation(
        "step",
        "Picard certify_step by step size",
        "log2 step size",
        "ExpressionField::certify_step on a proposal found by the native search (no halving), box width 2^-10. Large steps fail the self-map or contraction checks.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &step_sizes,
            |m, _| {
                job(
                    spec,
                    Op::Picard {
                        step: m as i32,
                        width: Some(-10),
                    },
                )
            },
            call,
        );
    }
    atlas.fuzz(
        "Lotka-Volterra, random center and width",
        &ints(&[-12, -8, -6, -4, -2]),
        |m, rng| {
            job(
                &lv.jitter(rng, 1.0),
                Op::Picard {
                    step: m as i32,
                    width: random_width(rng, -24, -2),
                },
            )
        },
        call,
    );

    atlas.operation(
        "step",
        "Taylor certify_step by order",
        "Taylor order",
        "FlowTaylorProgram::certify_step: Picard existence, analytic-domain proof and the trajectory Taylor formula for one step of each field's Taylor step cap, box width 2^-10.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &orders,
            |m, _| {
                job(
                    spec,
                    Op::TaylorStep {
                        order: m as usize,
                        step: spec.taylor_step,
                        width: Some(-10),
                    },
                )
            },
            call,
        );
    }
    atlas.grid(
        "Van der Pol",
        ("Taylor order", &ints(&[0, 1, 2, 3, 4, 6, 8])),
        ("log2 step size", &ints(&[-10, -8, -6, -4, -3, -2, -1])),
        |order, step, _| {
            job(
                &vdp,
                Op::TaylorStep {
                    order: order as usize,
                    step: step as i32,
                    width: Some(-10),
                },
            )
        },
        call,
    );

    atlas.operation(
        "step",
        "Taylor certify_step by initial width",
        "log2 state-box width",
        "FlowTaylorProgram::certify_step at order 4 over one Taylor step cap, for initial boxes of width 2^k.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| {
                job(
                    spec,
                    Op::TaylorStep {
                        order: 4,
                        step: spec.taylor_step,
                        width: width(m),
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "step",
        "affine-noise certify_noise_step by initial width",
        "log2 state-box width",
        "FlowTaylorProgram::certify_noise_step at order 4: one correlated affine endpoint step (up to 16 retained columns) for boxes of width 2^k.",
    );
    for spec in [&rotation, &vdp, &lv, &lorenz] {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| {
                job(
                    spec,
                    Op::NoiseStep {
                        order: 4,
                        step: spec.taylor_step,
                        width: width(m),
                        noise: 16,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "step",
        "RK4 proposal by step size",
        "log2 step size",
        "Rk4Proposer::propose: floating-point RK4 stages and a padded candidate box (no proof), box width 2^-10.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &step_sizes,
            |m, _| {
                job(
                    spec,
                    Op::Rk4 {
                        step: m as i32,
                        width: Some(-10),
                        certify: false,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "step",
        "RK4 proposal + certify by step size",
        "log2 step size",
        "Rk4Proposer::propose followed by exact Picard certification of the padded RK4 candidate; failures can arise in proposal generation or verification.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &step_sizes,
            |m, _| {
                job(
                    spec,
                    Op::Rk4 {
                        step: m as i32,
                        width: Some(-10),
                        certify: true,
                    },
                )
            },
            call,
        );
    }

    // ----- whole-horizon evolution -----
    atlas.operation(
        "evolution",
        "Picard integrate by horizon",
        "horizon (multiples of the Picard step cap)",
        "ExpressionField::integrate (first-order native Picard steps) over n step caps, near-point box (width 2^-20). Exact Cartesian endpoints of nonlinear fields grow and can reach the per-stage scalar bit limit (2^20 here).",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Picard,
                        steps: steps(m),
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "initial-state sensitivity by horizon",
        "horizon (multiples of the Picard step cap)",
        "EvolutionReport::sensitivity with up to 8 nonconstant series terms, over a completed first-order Picard evolution of n step caps from a near-point box (width 2^-20). The evolution is built outside the timer; each call derives every segment's Peano–Baker terms, tail and composed derivative. Stopped sources are marked as failures.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                job(
                    spec,
                    Op::Sensitivity {
                        method: Method::Picard,
                        steps: steps(m),
                        terms: 8,
                        width: -20,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "initial-state sensitivity by series terms",
        "Peano–Baker terms per segment",
        "EvolutionReport::sensitivity over 16 Picard step caps, by the requested cap on nonconstant series terms per segment. Depth records the largest count actually retained. Zero terms keep identity plus the certified tail.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &orders,
            |m, _| {
                job(
                    spec,
                    Op::Sensitivity {
                        method: Method::Picard,
                        steps: 16,
                        terms: m as usize,
                        width: -20,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "initial-state sensitivity by source method",
        "horizon (multiples of the source step cap)",
        "sensitivity with up to 8 nonconstant series terms over completed Picard, order-4 Taylor, adaptive Taylor (orders 1..=6, endpoint remainder limit 2^-20), order-3 QR-frame and order-4 affine-noise (at most 2 columns, default rounding and cutoff) evolutions of n step caps from a box of width 2^-6, as in the QR integrate sweep. Each source is built outside the timer; every method derives from the Picard proofs its segments retain, and QR adds two chart products per segment plus one exact transition per frame change.",
    );
    for (label, method) in [
        ("Picard", Method::Picard),
        ("Taylor 4", Method::Taylor(4)),
        ("adaptive Taylor", Method::Adaptive(6, -20)),
        ("QR frames", Method::Qr(3, EVERY)),
        ("affine noise", Method::Noise(4, 2)),
    ] {
        for spec in [&rotation, &vdp] {
            atlas.sweep(
                &format!("{}, {label}", spec.name),
                &horizons,
                |m, _| {
                    job(
                        spec,
                        Op::Sensitivity {
                            method,
                            steps: steps(m),
                            terms: 8,
                            width: -6,
                        },
                    )
                },
                call,
            );
        }
    }

    atlas.operation(
        "evolution",
        "Taylor integrate by horizon",
        "horizon (multiples of the Taylor step cap)",
        "FlowTaylorProgram::integrate at order 4 (Cartesian boxes) over n step caps, near-point box. Cartesian endpoints stay exact, so endpoint mantissa growth can reach the per-stage scalar bit limit (atlas: 2^20 bits; last series: the default 16384-bit scalar ceiling). The Riccati trajectory from the box center blows up at t = 2 (n = 64). Other positive initial values blow up at their reciprocals.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Taylor(4),
                        steps: steps(m),
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }
    atlas.sweep(
        "Van der Pol, default scalar-bit limit",
        &horizons,
        |m, _| {
            default_bits(job(
                &vdp,
                Op::Integrate {
                    method: Method::Taylor(4),
                    steps: steps(m),
                    step: None,
                    width: near_point,
                },
            ))
        },
        call,
    );
    atlas.fuzz(
        "Van der Pol, random center",
        &powers_of_two(0, 6),
        |m, rng| {
            job(
                &vdp.jitter(rng, 2.0),
                Op::Integrate {
                    method: Method::Taylor(4),
                    steps: steps(m),
                    step: None,
                    width: near_point,
                },
            )
        },
        call,
    );
    atlas.grid(
        "Van der Pol",
        ("Taylor order", &ints(&[1, 2, 3, 4, 6, 8])),
        ("horizon (step caps)", &powers_of_two(0, 8)),
        |order, n, _| {
            job(
                &vdp,
                Op::Integrate {
                    method: Method::Taylor(order as usize),
                    steps: steps(n),
                    step: None,
                    width: near_point,
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "Taylor integrate by order",
        "Taylor order",
        "FlowTaylorProgram::integrate over 4 step caps (Lorenz: 2), near-point box, by order (order 0 uses the Picard step cap).",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &orders,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Taylor(m as usize),
                        steps: short(spec),
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "Taylor integrate by step count",
        "steps n over a fixed horizon (step cap = horizon / n)",
        "FlowTaylorProgram::integrate at order 4 over a fixed horizon of two Taylor step caps with step cap horizon/n. Few large steps risk halvings and wide tubes; many small steps multiply work and, for nonlinear fields, endpoint mantissa growth.",
    );
    for spec in evolving {
        let horizon_log2 = spec.taylor_step + 1;
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                let n = steps(m);
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Taylor(4),
                        steps: n,
                        step: Some(horizon_log2 - n.ilog2() as i32),
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "Taylor integrate by initial width",
        "log2 state-box width",
        "FlowTaylorProgram::integrate at order 4 over 4 step caps (Lorenz: 2) for boxes of width 2^k: wider inputs can change proof outcomes.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Taylor(4),
                        steps: short(spec),
                        step: None,
                        width: width(m),
                    },
                )
            },
            call,
        );
    }
    let grid_widths = ints(&[-24, -16, -10, -6, -4, -2, 0]);
    let grid_horizons = powers_of_two(0, 7);
    atlas.grid(
        "linear rotation, Cartesian",
        ("log2 state-box width", &grid_widths),
        ("horizon (step caps)", &grid_horizons),
        |w, n, _| {
            job(
                &rotation,
                Op::Integrate {
                    method: Method::Taylor(4),
                    steps: steps(n),
                    step: None,
                    width: Some(w as i32),
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "Taylor integrate by dimension",
        "state dimension",
        "FlowTaylorProgram::integrate at order 3 over 4 step caps for N-dimensional families, near-point boxes.",
    );
    for (kind, family) in [
        ("linear chain", Spec::chain as fn(usize) -> Spec),
        ("dense linear", Spec::dense),
        ("Lorenz-96", Spec::lorenz96),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| {
                job(
                    &family(dim(m)),
                    Op::Integrate {
                        method: Method::Taylor(3),
                        steps: 4,
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "Taylor integrate by nonlinearity",
        "Van der Pol mu",
        "FlowTaylorProgram::integrate of Van der Pol over [0, 1/4] with step cap 1/16 as mu grows: the report records whether the requested horizon completed.",
    );
    let mus = ints(&[-4, -2, 0, 1, 2, 3, 4, 5, 6]);
    for order in [2usize, 4, 8] {
        atlas.sweep(
            &format!("order {order}"),
            &mus.iter().map(|&k| 2f64.powf(k)).collect::<Vec<_>>(),
            |m, _| {
                job(
                    &Spec::van_der_pol_mu(m.log2().round() as i32),
                    Op::Integrate {
                        method: Method::Taylor(order),
                        steps: 4,
                        step: Some(-4),
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "adaptive Taylor by horizon",
        "horizon (multiples of the Taylor step cap)",
        "AdaptiveTaylorField::integrate (orders 1..8, endpoint remainder limit 2^-24 per coordinate) over n step caps, near-point box; includes lazy program preparation.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Adaptive(8, -24),
                        steps: steps(m),
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "adaptive Taylor by remainder limit",
        "log2 remainder limit",
        "AdaptiveTaylorField::integrate (orders 1..10) over 4 step caps (Lorenz: 2) as the per-step remainder limit tightens: higher orders, then quality halvings.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &ints(&[-4, -8, -12, -16, -24, -32, -40, -48, -56]),
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Adaptive(10, m as i32),
                        steps: short(spec),
                        step: None,
                        width: near_point,
                    },
                )
            },
            call,
        );
    }
    atlas.grid(
        "Van der Pol",
        ("log2 remainder limit", &ints(&[-8, -16, -24, -32, -40])),
        ("horizon (step caps)", &powers_of_two(0, 6)),
        |limit, n, _| {
            job(
                &vdp,
                Op::Integrate {
                    method: Method::Adaptive(10, limit as i32),
                    steps: steps(n),
                    step: None,
                    width: near_point,
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "affine-noise integrate_noise by horizon",
        "horizon (multiples of the Taylor step cap)",
        "FlowTaylorProgram::integrate_noise at order 4 (correlated affine endpoints, at most 16 columns) over n step caps from a box of width 2^-6.",
    );
    for spec in [&rotation, &lv, &vdp, &lorenz] {
        atlas.sweep(
            &spec.name,
            &horizons,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Noise(4, 16),
                        steps: steps(m),
                        step: None,
                        width: noise_width,
                    },
                )
            },
            call,
        );
    }
    atlas.fuzz(
        "Lotka-Volterra, random center and width",
        &powers_of_two(0, 5),
        |m, rng| {
            job(
                &lv.jitter(rng, 1.0),
                Op::Integrate {
                    method: Method::Noise(4, 16),
                    steps: steps(m),
                    step: None,
                    width: random_width(rng, -12, -4),
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "affine-noise integrate_noise by column cap",
        "maximum retained noise columns",
        "FlowTaylorProgram::integrate_noise at order 3 over 4 step caps (Lorenz: 2) from a box of width 2^-6, by retained-column capacity (0 folds everything into residuals).",
    );
    let lorenz96 = Spec::lorenz96(4);
    let caps = ints(&[0, 1, 2, 3, 4, 6, 8, 12, 16, 24, 32]);
    for spec in [&vdp, &lorenz, &lorenz96] {
        atlas.sweep(
            &spec.name,
            &caps,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Noise(3, m as usize),
                        steps: short(spec),
                        step: None,
                        width: noise_width,
                    },
                )
            },
            call,
        );
    }
    atlas.grid(
        "Lorenz-96 n=4",
        (
            "maximum retained noise columns",
            &ints(&[0, 2, 4, 8, 16, 32]),
        ),
        ("horizon (step caps)", &powers_of_two(0, 4)),
        |cap, n, _| {
            job(
                &lorenz96,
                Op::Integrate {
                    method: Method::Noise(3, cap as usize),
                    steps: steps(n),
                    step: None,
                    width: noise_width,
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "affine-noise integrate_noise by initial width",
        "log2 state-box width",
        "FlowTaylorProgram::integrate_noise at order 4 (up to 16 columns) over 4 step caps (Lorenz: 2) for boxes of width 2^k; compare with the Cartesian width sweep.",
    );
    for spec in evolving {
        atlas.sweep(
            &spec.name,
            &widths,
            |m, _| {
                job(
                    spec,
                    Op::Integrate {
                        method: Method::Noise(4, 16),
                        steps: short(spec),
                        step: None,
                        width: width(m),
                    },
                )
            },
            call,
        );
    }
    atlas.grid(
        "linear rotation, correlated",
        ("log2 state-box width", &grid_widths),
        ("horizon (step caps)", &grid_horizons),
        |w, n, _| {
            job(
                &rotation,
                Op::Integrate {
                    method: Method::Noise(4, 16),
                    steps: steps(n),
                    step: None,
                    width: Some(w as i32),
                },
            )
        },
        call,
    );

    atlas.operation(
        "evolution",
        "method comparison: rotation of a wide box",
        "horizon (multiples of 1/8)",
        "Linear rotation of a box of width 1/4 over n eighths of a time unit by each integrator (Picard at step 1/64, the others at 1/8). The report compares completion and resource use for these representations.",
    );
    let wide = Some(-2);
    for (kind, method, step) in [
        ("Picard (Cartesian)", Method::Picard, -6),
        ("Taylor order 4 (Cartesian)", Method::Taylor(4), -3),
        ("affine noise order 4", Method::Noise(4, 16), -3),
        ("QR frames order 4", Method::Qr(4, EVERY), -3),
    ] {
        atlas.sweep(
            kind,
            &horizons,
            |m, _| {
                let n = steps(m) << (-3 - step);
                job(
                    &rotation,
                    Op::Integrate {
                        method,
                        steps: n,
                        step: Some(step),
                        width: wide,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "method comparison: Van der Pol",
        "horizon (multiples of 1/16)",
        "Van der Pol from a box of width 2^-6 over n sixteenths of a time unit by each whole-horizon integrator at order 4 (adaptive: orders 1..8, limit 2^-24). Shows which method reaches longer horizons and at what cost.",
    );
    for (kind, method) in [
        ("Taylor order 4 (Cartesian)", Method::Taylor(4)),
        ("adaptive Taylor", Method::Adaptive(8, -24)),
        ("affine noise order 4", Method::Noise(4, 16)),
        ("QR frames order 4", Method::Qr(4, EVERY)),
    ] {
        atlas.sweep(
            kind,
            &horizons,
            |m, _| {
                job(
                    &vdp,
                    Op::Integrate {
                        method,
                        steps: steps(m),
                        step: Some(-4),
                        width: noise_width,
                    },
                )
            },
            call,
        );
    }

    atlas.operation(
        "evolution",
        "QR-frame integrate_qr by horizon",
        "horizon (multiples of the Taylor step cap)",
        "CoordinateField::integrate_qr at order 4 (one frame selection per 4 step caps) from the identity chart, box width 2^-6. Series named by system alone compare frames in every window; \"backoff 16\" series defer proposals after retained wins (QrProposalPolicy::Backoff, runs of at most 16 windows).",
    );
    for spec in [&rotation, &vdp, &lv, &lorenz] {
        for (suffix, proposals) in [("", EVERY), (", backoff 16", BACKOFF)] {
            atlas.sweep(
                &format!("{}{suffix}", spec.name),
                &horizons,
                |m, _| {
                    job(
                        spec,
                        Op::Integrate {
                            method: Method::Qr(4, proposals),
                            steps: steps(m),
                            step: None,
                            width: noise_width,
                        },
                    )
                },
                call,
            );
        }
    }

    atlas.operation(
        "evolution",
        "rational-time integrate by horizon",
        "horizon n (physical span [0, n/3])",
        "RationalTimeField::integrate: Picard evolution of the clock-normalized field over the exact rational span [0, n/3], near-point box, physical steps at most the Picard step cap. The report records the reached status for each field.",
    );
    for spec in [&decay, &rotation, &vdp] {
        atlas.sweep(
            &spec.name,
            &powers_of_two(0, if quick { 6 } else { 9 }),
            |m, _| job(spec, Op::RationalTime { steps: steps(m) }),
            call,
        );
    }

    // ----- reachability -----
    atlas.operation(
        "reachability",
        "reach by initial width",
        "log2 state-box width",
        "ExpressionField::reach: certified endpoint cover within epsilon = 1/16 by exact initial-box subdivision, over 4 Picard step caps.",
    );
    for spec in [&decay, &rotation, &riccati, &vdp] {
        atlas.sweep(
            &spec.name,
            &ints(&[-24, -16, -12, -10, -8, -7, -6, -5, -4, -3, -2]),
            |m, _| {
                job(
                    spec,
                    Op::Reach {
                        steps: 4,
                        width: width(m),
                        epsilon: -4,
                    },
                )
            },
            call,
        );
    }
    atlas.fuzz(
        "Van der Pol, random center",
        &ints(&[-12, -8, -6, -4]),
        |m, rng| {
            job(
                &vdp.jitter(rng, 1.0),
                Op::Reach {
                    steps: 4,
                    width: width(m),
                    epsilon: -4,
                },
            )
        },
        call,
    );

    atlas.operation(
        "reachability",
        "reach by epsilon",
        "log2 epsilon",
        "ExpressionField::reach over 4 Picard step caps from a box of width 2^-6 as the thickening bound epsilon tightens.",
    );
    for spec in [&decay, &rotation, &riccati, &vdp] {
        atlas.sweep(
            &spec.name,
            &ints(&[0, -2, -4, -6, -8, -10, -12, -16, -20]),
            |m, _| {
                job(
                    spec,
                    Op::Reach {
                        steps: 4,
                        width: Some(-6),
                        epsilon: m as i32,
                    },
                )
            },
            call,
        );
    }

    // ----- coordinates -----
    atlas.operation(
        "coordinates",
        "in_coordinates by dimension",
        "state dimension",
        "ExpressionField::in_coordinates: certify an exact bidiagonal chart and its inverse, and construct the transformed field.",
    );
    for (kind, family) in [
        ("linear chain", Spec::chain as fn(usize) -> Spec),
        ("dense linear", Spec::dense),
        ("Lorenz-96", Spec::lorenz96),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| job(&family(dim(m)), Op::InCoordinates),
            call,
        );
    }

    atlas.operation(
        "coordinates",
        "in_qr_coordinates by dimension",
        "state dimension",
        "ExpressionField::in_qr_coordinates: exact QR of a lower-triangular all-ones basis (nontrivial radicals for dimension above one), then the transformed field.",
    );
    for (kind, family) in [
        ("linear chain", Spec::chain as fn(usize) -> Spec),
        ("dense linear", Spec::dense),
        ("Lorenz-96", Spec::lorenz96),
    ] {
        atlas.sweep(kind, &dims, |m, _| job(&family(dim(m)), Op::InQr), call);
    }

    atlas.operation(
        "coordinates",
        "chart transition by dimension",
        "state dimension",
        "CoordinateField::transition_to between the identity and a bidiagonal chart, and enclosing a box (width 2^-8) through a prepared transition.",
    );
    for (kind, enclose) in [
        ("prepare transition_to", false),
        ("enclose through transition", true),
    ] {
        atlas.sweep(
            kind,
            &dims,
            |m, _| job(&Spec::lorenz96(dim(m)), Op::Transition { enclose }),
            call,
        );
    }
}

/// Regression witnesses for the fields and receipts published in the atlas.
#[cfg(test)]
mod tests {
    use super::report::Measure;
    use super::*;
    use perf_atlas::Outcome;
    use std::rc::Rc;

    /// All three periodic neighbors coincide in one dimension, giving x' = 8 - x.
    #[test]
    fn scalar_lorenz96_has_the_periodic_linear_field() {
        let spec = Spec::lorenz96(1);
        let f = field::<1>(&spec).unwrap();
        let image = f
            .image(
                &time(0, 0),
                &BoxN::new([time(3, 0)]).unwrap(),
                &mut budget(),
            )
            .unwrap();
        assert_eq!(image.lanes().unwrap()[0], time(5, 0));
    }

    /// Reading a resource shape repeatedly must describe the single timed execution.
    #[test]
    fn resource_shape_uses_the_returned_value() {
        let calls = Rc::new(Cell::new(0));
        let counter = calls.clone();
        let job = measured(
            move || {
                let n = counter.get() + 1;
                counter.set(n);
                BoxN::new([time(n, 0)]).unwrap()
            },
            |_| Ok(()),
        );
        let result = job();
        assert!(result.succeeded());
        assert_eq!(result.shape().unwrap().bits, 1);
        assert_eq!(result.shape().unwrap().bits, 1);
        assert_eq!(calls.get(), 1);
    }
    /// A box narrower than the center grid keeps its requested width and center.
    #[test]
    fn narrow_width_and_coordinate_origin_share_the_authored_center() {
        let spec = Spec::decay().jitter(&mut Rng::new(42), 1.0);
        let center = time(center_mantissa(spec.center[0]), GRID);
        let b = interval(spec.center[0], Some(-55));
        let mut arithmetic = hyperinterval::DyadicBudget::new(1024, 1_000_000);
        assert_eq!(b.width(&mut arithmetic).unwrap(), time(1, -55));
        assert_eq!(b.midpoint(&mut arithmetic).unwrap(), center);
        assert_eq!(
            bidiagonal_change(&spec).origin,
            [Real::new(
                Rational::from(center_mantissa(spec.center[0])) * power_of_two(-48)
            )]
        );
    }

    /// A label collision cannot replace a derivative or turn an invalid source into a cache hit.
    #[test]
    fn preparations_are_bound_to_the_derivatives_and_preserve_failures() {
        let make = |rhs| Spec::new("shared test label", vec![rhs], vec![2.0], -3, -6);
        let probe = |spec| {
            field::<1>(&spec)
                .unwrap()
                .image(
                    &time(0, 0),
                    &BoxN::new([time(2, 0)]).unwrap(),
                    &mut budget(),
                )
                .unwrap()
        };
        assert_eq!(probe(make(-x(0))).lanes().unwrap()[0], time(-2, 0));
        assert_eq!(probe(make(x(0))).lanes().unwrap()[0], time(2, 0));
        let invalid = call(&job(&make(x(17)), Op::Image(None)));
        assert!(!invalid.succeeded());
        assert!(invalid.reason().unwrap().contains("fixture preparation"));
        assert!(invalid.shape().is_none());
        assert_eq!(probe(make(x(0))).lanes().unwrap()[0], time(2, 0));
    }

    /// An interrupted proposal search cannot supply an invented candidate.
    #[test]
    fn cancelled_proposal_search_reports_the_stop_and_can_retry() {
        let spec = Spec::decay();
        let field = field::<1>(&spec).unwrap();
        let token = CancellationToken::new();
        token.cancel();
        let mut stopped = EnclosureBudget::new(policy());
        stopped.set_cancellation(Some(token));
        let error = proposal(&field, initial(&spec, Some(-8)), -6, &mut stopped).unwrap_err();
        assert!(format!("{error}").contains("Cancel"), "{error}");
        assert!(proposal(&field, initial(&spec, Some(-8)), -6, &mut budget()).is_ok());
    }

    /// Order belongs to the retained proof even when only a few noise columns survive.
    #[test]
    fn noise_and_sensitivity_shapes_follow_the_completed_proofs() {
        let spec = Spec::decay();
        let noise = call(&job(
            &spec,
            Op::NoiseStep {
                order: 3,
                step: -6,
                width: Some(-6),
                noise: 2,
            },
        ));
        assert!(noise.succeeded(), "{:?}", noise.reason());
        let shape = noise.shape().unwrap();
        assert_eq!(shape.depth, 3);
        assert!(shape.nodes <= 2);
        let derivative = call(&job(
            &spec,
            Op::Sensitivity {
                method: Method::Picard,
                steps: 1,
                terms: 4,
                width: -6,
            },
        ));
        assert!(derivative.succeeded(), "{:?}", derivative.reason());
        let shape = derivative.shape().unwrap();
        assert_eq!((shape.nodes, shape.depth), (1, 4));
        assert!(shape.bits > 0);
    }

    /// A constant field has a zero Jacobian. Each step stores the identity
    /// and at most one nonconstant term, even under a much higher cap.
    #[test]
    fn sensitivity_depth_counts_the_retained_series() {
        let spec = Spec::new("constant", vec![Expr::int(2)], vec![0.0], -3, -6);
        for (steps, terms, depth) in [(2, 8, 1), (2, 0, 0), (0, 8, 0)] {
            let result = call(&job(
                &spec,
                Op::Sensitivity {
                    method: Method::Picard,
                    steps,
                    terms,
                    width: -6,
                },
            ));
            assert!(result.succeeded(), "{:?}", result.reason());
            let shape = result.shape().unwrap();
            assert_eq!((shape.nodes, shape.depth), (steps, depth));
            assert_eq!(shape.bits, 1);
        }
    }

    /// Every supported source yields the identity derivative at time
    /// zero without constructing a segment or a sensitivity series.
    #[test]
    fn sensitivity_identity_has_no_series_for_any_source() {
        let spec = Spec::decay();
        for method in [
            Method::Picard,
            Method::Taylor(2),
            Method::Adaptive(3, -10),
            Method::Qr(2, QrProposalPolicy::EveryWindow),
            Method::Noise(2, 1),
        ] {
            let result = call(&job(
                &spec,
                Op::Sensitivity {
                    method,
                    steps: 0,
                    terms: 8,
                    width: -6,
                },
            ));
            assert!(result.succeeded(), "{:?}", result.reason());
            let shape = result.shape().unwrap();
            assert_eq!((shape.nodes, shape.depth, shape.bits), (0, 0, 1));
        }
    }

    /// Empty Cartesian carriers retain no lane or matrix-entry payloads.
    #[test]
    fn empty_carriers_report_zero_stored_entries() {
        assert_eq!(
            BoxN::<DyadicInterval, 2>::empty()
                .unwrap()
                .measure()
                .unwrap()
                .nodes,
            0
        );
        assert_eq!(
            IntervalMatrix::<DyadicInterval, 2, 2>::empty()
                .unwrap()
                .measure()
                .unwrap()
                .nodes,
            0
        );
    }

    /// Normal completion restores a distinct caller ceiling even on panic-abort targets.
    #[test]
    fn default_scalar_limit_is_restored_after_return() {
        let previous = EnclosurePolicy::default().scalar_bits - 1;
        let _restore = RestoreBits(SCALAR_BITS.replace(previous));
        let run = default_bits(status_only(|| {
            assert_eq!(policy().scalar_bits, EnclosurePolicy::default().scalar_bits);
            Ok(())
        }));
        assert!(run().value.is_ok());
        assert_eq!(policy().scalar_bits, previous);
    }

    /// A caught callback panic restores the ceiling for the next measurement.
    #[cfg(panic = "unwind")]
    #[test]
    fn default_scalar_limit_is_restored_after_unwind() {
        let previous = EnclosurePolicy::default().scalar_bits - 1;
        let _restore = RestoreBits(SCALAR_BITS.replace(previous));
        let run = default_bits(status_only(|| {
            assert_eq!(policy().scalar_bits, EnclosurePolicy::default().scalar_bits);
            panic!("test interruption");
        }));
        let interruption = std::panic::catch_unwind(std::panic::AssertUnwindSafe(run))
            .err()
            .expect("the callback must unwind");
        assert_eq!(
            interruption.downcast_ref::<&str>(),
            Some(&"test interruption")
        );
        assert_eq!(policy().scalar_bits, previous);
    }
    /// On a threadless host the atlas still executes; on native hosts its worker cancels charged stages.
    #[test]
    fn watchdog_lifetime_matches_the_atlas_run() {
        let mut ran = false;
        with_watchdog(Duration::ZERO, || {
            ran = true;
            let mut watched = budget();
            if WATCH.with_borrow(Option::is_some) {
                let started = Instant::now();
                while watched.graph_budget().charge(0).is_ok() {
                    assert!(started.elapsed() < Duration::from_secs(5));
                    std::thread::yield_now();
                }
            }
        });
        assert!(ran);
        assert!(WATCH.with_borrow(Option::is_none));
        assert!(budget().graph_budget().charge(0).is_ok());
    }
}
