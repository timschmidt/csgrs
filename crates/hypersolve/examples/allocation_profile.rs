//! Count process-wide system allocator requests during repeated solver operations.
//!
//! The default workload uses 22 finite scalar recipes. Setting
//! `HYPERSOLVE_INTERVAL_MIGRATION` selects polynomial evaluation and root
//! validation workloads on three isolating records. Eight unmeasured warm-up calls
//! precede each epoch. The default rows require all three constraints satisfied,
//! accepted dense replay under the stated policy and accepted strict sparse replay.
//! Any further cache growth during the epoch is counted.
//! Rows include dropping each returned report. The counters describe requested
//! bytes and exclude allocator metadata, stack space and resident-page accounting.

use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicIsize, AtomicUsize, Ordering};

use hyperlimit::PredicatePolicy;
use hyperreal::{Rational, Real};
use hypersolve::{
    Expr, Problem, SparseResidualTerm, SymbolId, certify_candidate, context_from_problem,
    replay_sparse_linear_residuals, solve_dense_linear_system_bareiss,
};

/// Number of measured calls per row when the command line omits a count.
const DEFAULT_ITERATIONS: usize = 32;
/// Allow terminal approximation during the default dense solve and its residual replay.
const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Binary refinement floor passed to the dense solve and sparse candidate replay.
const MIN_PRECISION: i32 = -256;

/// Forward requests to the system allocator and count successful operations during a
/// measurement epoch.
struct CountingAllocator;

/// Install the counting wrapper for the whole example, including library allocations.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Whether allocator calls on this process contribute to the current epoch.
static ENABLED: AtomicBool = AtomicBool::new(false);
/// Number of successful allocation calls observed during this epoch.
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
/// Number of deallocations issued during this epoch, including blocks allocated earlier.
static DEALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
/// Number of successful reallocations, including in-place resizes.
static REALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested allocation sizes and full replacement sizes for successful reallocations.
static ALLOCATED_BYTES: AtomicUsize = AtomicUsize::new(0);
/// Signed change in requested live bytes since the counters were reset.
static LIVE_BYTES: AtomicIsize = AtomicIsize::new(0);
/// Largest observed signed change in live bytes during the epoch, starting at zero.
static PEAK_LIVE_BYTES: AtomicIsize = AtomicIsize::new(0);

/// Delegate allocation safety and alignment to `System`. Counter updates use atomics and
/// allocate no memory.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count a successful allocation and its requested size before returning the system
    /// pointer.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() && ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
            add_live_bytes(layout.size());
        }
        pointer
    }

    /// Subtract the original layout size while counting, then free the block through
    /// `System`.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        if ENABLED.load(Ordering::Relaxed) {
            DEALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            subtract_live_bytes(layout.size());
        }
        unsafe { System.dealloc(pointer, layout) };
    }

    /// On success, count the full new size as requested bytes and only the size difference as
    /// live bytes.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let replacement = unsafe { System.realloc(pointer, layout, new_size) };
        if !replacement.is_null() && ENABLED.load(Ordering::Relaxed) {
            REALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(new_size, Ordering::Relaxed);
            if new_size >= layout.size() {
                add_live_bytes(new_size - layout.size());
            } else {
                subtract_live_bytes(layout.size() - new_size);
            }
        }
        replacement
    }
}

/// Record a positive live-byte change and raise the peak if this observation exceeds it.
fn add_live_bytes(bytes: usize) {
    let bytes = bytes as isize;
    let live = LIVE_BYTES.fetch_add(bytes, Ordering::Relaxed) + bytes;
    let mut peak = PEAK_LIVE_BYTES.load(Ordering::Relaxed);
    while live > peak {
        match PEAK_LIVE_BYTES.compare_exchange_weak(
            peak,
            live,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => break,
            Err(observed) => peak = observed,
        }
    }
}

/// Record released bytes even when the epoch did not observe the corresponding allocation.
fn subtract_live_bytes(bytes: usize) {
    LIVE_BYTES.fetch_sub(bytes as isize, Ordering::Relaxed);
}

/// Counter readings for a single epoch, taken after all measured results have been dropped.
#[derive(Clone, Copy)]
struct AllocationStats {
    /// Successful fresh allocations during the epoch.
    allocations: usize,
    /// Blocks released during the epoch.
    deallocations: usize,
    /// Successful resize requests during the epoch.
    reallocations: usize,
    /// Total requested bytes across fresh allocations and successful resizes.
    allocated_bytes: usize,
    /// Largest live-byte delta observed relative to the beginning of the epoch.
    peak_live_bytes: isize,
    /// Net change in requested live bytes at the end of the epoch.
    live_bytes: isize,
}

impl AllocationStats {
    /// Read the counters individually. Concurrent allocator activity can change them between
    /// reads.
    fn snapshot() -> Self {
        Self {
            allocations: ALLOCATIONS.load(Ordering::Relaxed),
            deallocations: DEALLOCATIONS.load(Ordering::Relaxed),
            reallocations: REALLOCATIONS.load(Ordering::Relaxed),
            allocated_bytes: ALLOCATED_BYTES.load(Ordering::Relaxed),
            peak_live_bytes: PEAK_LIVE_BYTES.load(Ordering::Relaxed),
            live_bytes: LIVE_BYTES.load(Ordering::Relaxed),
        }
    }
}

/// Keep counting active for one nonoverlapping measurement epoch.
struct CountingGuard;

impl CountingGuard {
    /// Reset every counter to zero, then enable process-wide accounting.
    fn start() -> Self {
        for counter in [
            &ALLOCATIONS,
            &DEALLOCATIONS,
            &REALLOCATIONS,
            &ALLOCATED_BYTES,
        ] {
            counter.store(0, Ordering::Relaxed);
        }
        LIVE_BYTES.store(0, Ordering::Relaxed);
        PEAK_LIVE_BYTES.store(0, Ordering::Relaxed);
        ENABLED.store(true, Ordering::SeqCst);
        Self
    }
}

impl Drop for CountingGuard {
    /// Disable accounting on scope exit, including panic unwinding.
    fn drop(&mut self) {
        ENABLED.store(false, Ordering::SeqCst);
    }
}

/// Warm the same operation eight times, then count construction and destruction of each
/// measured result.
fn measure<T>(iterations: usize, mut operation: impl FnMut() -> T) -> AllocationStats {
    for _ in 0..8 {
        drop(black_box(operation()));
    }
    let guard = CountingGuard::start();
    for _ in 0..iterations {
        drop(black_box(operation()));
    }
    let stats = AllocationStats::snapshot();
    drop(guard);
    stats
}

/// Print per-call averages and epoch-wide peak and final deltas. A nonzero final delta fails
/// the run.
fn print_row(name: &str, operation: &str, iterations: usize, stats: AllocationStats) {
    let divisor = iterations as f64;
    println!(
        "| {name} | {operation} | {:.2} | {:.2} | {:.1} | {:.2} | {} | {} |",
        stats.allocations as f64 / divisor,
        stats.deallocations as f64 / divisor,
        stats.allocated_bytes as f64 / divisor,
        stats.reallocations as f64 / divisor,
        stats.peak_live_bytes,
        stats.live_bytes,
    );
    assert_eq!(
        stats.live_bytes, 0,
        "{name}/{operation} retained or released foreign bytes during the counting epoch"
    );
}

/// Construct an exact rational fixture. Its denominator must be nonzero.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

#[path = "../benches/support/solver_boundary.rs"]
mod solver_boundary;

/// Read a positive iteration count (default 32) and run the selected workload. The default
/// prints three rows per coefficient.
fn main() {
    let iterations = std::env::args()
        .nth(1)
        .map(|value| value.parse().expect("iteration count must be an integer"))
        .unwrap_or(DEFAULT_ITERATIONS);
    assert!(iterations > 0, "iteration count must be positive");
    if std::env::var_os("HYPERSOLVE_INTERVAL_MIGRATION").is_some() {
        interval_migration_profile(iterations);
        return;
    }

    println!("Hypersolve allocation profile ({iterations} iterations per row)\n");
    println!(
        "Type sizes: Real={} Problem={} Expr={} SparseResidualTerm={} bytes\n",
        size_of::<Real>(),
        size_of::<Problem>(),
        size_of::<Expr>(),
        size_of::<SparseResidualTerm>(),
    );
    println!(
        "| Certificate | Operation | allocs/op | deallocs/op | bytes/op | reallocs/op | peak live bytes | end live delta |"
    );
    println!("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |");

    for (name, value) in solver_boundary::coefficients() {
        let problem = solver_boundary::representation_problem(&value);
        let context = context_from_problem(&problem);
        print_row(
            name,
            "analysis + certification",
            iterations,
            measure(iterations, || {
                let analysis = problem.analyze();
                let report = certify_candidate(&analysis, &context);
                assert!(report.all_satisfied(), "{name}");
                assert_eq!(report.rows.len(), 3);
                report
            }),
        );

        let system = solver_boundary::DiagonalSystem::new(&value);
        print_row(
            name,
            "dense Bareiss + proof",
            iterations,
            measure(iterations, || {
                let report = solve_dense_linear_system_bareiss(
                    &system.matrix,
                    &system.rhs,
                    MIN_PRECISION,
                    APPROX,
                )
                .expect("dense solve with approximate terminal permitted");
                assert!(report.residual_replay.accepted, "{name}");
                report
            }),
        );

        print_row(
            name,
            "sparse exact replay",
            iterations,
            measure(iterations, || {
                let report = replay_sparse_linear_residuals(
                    2,
                    2,
                    &system.terms,
                    &system.rhs,
                    &system.candidate,
                    MIN_PRECISION,
                )
                .expect("identity-preserving sparse replay");
                assert!(report.accepted, "{name}");
                report
            }),
        );
    }
}

/// Validate the positive roots in (1, 2) of x³ − 2, x⁵ − 2 and (x³ − 2)². Emit replay records
/// and allocation rows for five query degrees and both policies, plus a distinct-root proof
/// per root and policy.
fn interval_migration_profile(iterations: usize) {
    use hypersolve::{
        AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
        IsolatedRootInterval, evaluate_polynomial_at_algebraic_root,
        polynomial_has_one_distinct_root_in_open_interval, validate_algebraic_root_representation,
    };
    for defining in [
        vec![-2, 0, 0, 1],
        vec![-2, 0, 0, 0, 0, 1],
        vec![4, 0, 0, -4, 0, 0, 1],
    ] {
        let mut root = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: defining.iter().copied().map(Real::from).collect(),
            interval: IsolatedRootInterval {
                lower: Real::one(),
                upper: Real::from(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
        assert!(root.is_valid(), "{:?}", root.validation);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for degree in [0, 1, 3, 8, 16] {
                let coefficients = (0..=degree)
                    .map(|i| fraction((i * 7 % 17) - 3, (i % 5 + 1) as u64))
                    .collect::<Vec<_>>();
                let report = evaluate_polynomial_at_algebraic_root(&root, &coefficients, policy);
                let encoded = serde_json::json!([
                    defining,
                    format!("{policy:?}"),
                    degree,
                    format!("{:?}", report.status),
                    report.sign.map(|s| format!("{s:?}")),
                    report.message,
                    report.exact_value.as_ref().map(Real::to_json),
                    report
                        .interval_value
                        .as_ref()
                        .map(|v| [v.lower.to_json(), v.upper.to_json()]),
                ]);
                println!("REPORT {encoded}");
                print_row(
                    &format!(
                        "root-degree-{} query-degree-{degree} {policy:?}",
                        defining.len() - 1
                    ),
                    "interval Horner",
                    iterations,
                    measure(iterations, || {
                        evaluate_polynomial_at_algebraic_root(&root, &coefficients, policy)
                    }),
                );
            }
            let proof = polynomial_has_one_distinct_root_in_open_interval(
                &root.polynomial_coefficients,
                &root.interval.lower,
                &root.interval.upper,
                policy,
            );
            assert_eq!(proof, Some(true));
            print_row(
                &format!("root-degree-{} {policy:?}", defining.len() - 1),
                "root interval proof",
                iterations,
                measure(iterations, || {
                    polynomial_has_one_distinct_root_in_open_interval(
                        &root.polynomial_coefficients,
                        &root.interval.lower,
                        &root.interval.upper,
                        policy,
                    )
                }),
            );
        }
    }
}
