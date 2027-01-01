//! Criterion comparison of owned and borrowed exact arithmetic on fixed operands.
//!
//! Rational, rational-backed `Real` and square-root groups each have three
//! timings per operation. Compare `owned` with `refs_batched` for matching
//! setup and output destruction boundaries. Both use Criterion small batches.
//! Setup supplies owned clones or references. The timed routine consumes
//! those inputs, so it can still include destruction of owned operands.
//! Output collection can contribute overhead. The separate `refs` control
//! uses ordinary iteration and includes output destruction.
//!
//! Operands can share warmed internal evidence. Results are black-boxed
//! without an independent equality, evaluation or certainty assertion.
//! These timings supply no general resource or completion guarantee.

use criterion::{BatchSize, BenchmarkGroup, Criterion, black_box, measurement::WallTime};
use hyperreal::{Rational, Real};

/// Authored per-binary catalogue writer; reads existing estimates and logs write failures.
#[path = "support/bench_docs.rs"]
mod bench_docs;
/// Shared report aggregator invoked after the per-binary catalogue callback.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

use bench_docs::{BenchDoc, BenchGroupDoc};

/// Twelve shared catalogue rows for add/subtract/multiply/divide in two ownership forms.
///
/// The owned descriptions refer to cloned inputs, but cloning occurs outside the
/// measured interval. These strings do not register or validate benchmark cases.
const OWNED_REF_BENCHES: &[BenchDoc] = &[
    BenchDoc {
        name: "add_owned",
        description: "Adds owned operands with cloning and output destruction outside timing.",
    },
    BenchDoc {
        name: "add_refs",
        description: "Adds borrowed operands including output destruction.",
    },
    BenchDoc {
        name: "add_refs_batched",
        description: "Adds borrowed operands in batches with output destruction outside timing.",
    },
    BenchDoc {
        name: "sub_owned",
        description: "Subtracts owned operands with cloning and output destruction outside timing.",
    },
    BenchDoc {
        name: "sub_refs",
        description: "Subtracts borrowed operands including output destruction.",
    },
    BenchDoc {
        name: "sub_refs_batched",
        description: "Subtracts borrowed operands in batches with output destruction outside timing.",
    },
    BenchDoc {
        name: "mul_owned",
        description: "Multiplies owned operands with cloning and output destruction outside timing.",
    },
    BenchDoc {
        name: "mul_refs",
        description: "Multiplies borrowed operands including output destruction.",
    },
    BenchDoc {
        name: "mul_refs_batched",
        description: "Multiplies borrowed operands in batches with output destruction outside timing.",
    },
    BenchDoc {
        name: "div_owned",
        description: "Divides owned operands with cloning and output destruction outside timing.",
    },
    BenchDoc {
        name: "div_refs",
        description: "Divides borrowed operands including output destruction.",
    },
    BenchDoc {
        name: "div_refs_batched",
        description: "Divides borrowed operands in batches with output destruction outside timing.",
    },
];

/// Catalogue order and labels for the three twelve-case arithmetic groups.
///
/// Each group reuses the same row metadata; labels do not assert equivalent total
/// work across ownership forms or scalar representations.
const BORROWED_OP_GROUPS: &[BenchGroupDoc] = &[
    BenchGroupDoc {
        name: "rational_ops",
        description: "Owned versus borrowed arithmetic for exact `Rational` values.",
        benches: OWNED_REF_BENCHES,
    },
    BenchGroupDoc {
        name: "real_ops",
        description: "Owned versus borrowed arithmetic for exact rational-backed `Real` values.",
        benches: OWNED_REF_BENCHES,
    },
    BenchGroupDoc {
        name: "real_irrational_ops",
        description: "Owned versus borrowed arithmetic for symbolic irrational `Real` values.",
        benches: OWNED_REF_BENCHES,
    },
];

/// Construct a fixed exact fraction for benchmark setup.
///
/// Panics when `d` is zero because construction is unwrapped. Current callers use
/// nonzero denominators; setup is outside the measured arithmetic loops.
fn rational(n: i64, d: u64) -> Rational {
    Rational::fraction(n, d).unwrap()
}

/// Wrap the setup fraction as a rational-backed `Real` without float conversion.
///
/// Inherits the zero-denominator panic of [`rational`]. This does not evaluate a
/// computable approximation or supply a separate certainty receipt.
fn real(n: i64, d: u64) -> Real {
    Real::new(rational(n, d))
}

/// Register one operation with identical batch settings for the ownership pair.
///
/// Supply the same operands to the ordinary borrowed control. All three rows
/// black-box the result. Any panic in the supplied operation fails the run.
fn bench_operation<T: Clone>(
    group: &mut BenchmarkGroup<'_, WallTime>,
    name: &str,
    lhs: &T,
    rhs: &T,
    owned: impl Fn(T, T) -> T,
    borrowed: impl Fn(&T, &T) -> T,
) {
    group.bench_function(format!("{name}_owned"), |b| {
        b.iter_batched(
            || (lhs.clone(), rhs.clone()),
            |(a, b)| black_box(owned(a, b)),
            BatchSize::SmallInput,
        )
    });
    group.bench_function(format!("{name}_refs"), |b| {
        b.iter(|| black_box(borrowed(black_box(lhs), black_box(rhs))))
    });
    group.bench_function(format!("{name}_refs_batched"), |b| {
        b.iter_batched(
            || (lhs, rhs),
            |(a, b)| black_box(borrowed(a, b)),
            BatchSize::SmallInput,
        )
    });
}

/// Register twelve rational operations on 123456789/987654321 and its reciprocal.
///
/// Refreshes catalogue text from stored estimates before registering the group.
/// Both operands are nonzero, so the fixed division input is valid. Owned setup
/// clones and both batched output drops occur outside measurement. Ordinary
/// borrowed iterations include output destruction.
fn bench_rational(c: &mut Criterion) {
    bench_docs::write_benchmark_docs(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")),
        "borrowed_ops",
        "Compare owned with refs_batched to exclude setup and output destruction. The refs rows include output destruction.",
        BORROWED_OP_GROUPS,
    );

    let mut group = c.benchmark_group("rational_ops");
    let lhs = rational(123_456_789, 987_654_321);
    let rhs = rational(987_654_321, 123_456_789);

    bench_operation(&mut group, "add", &lhs, &rhs, |a, b| a + b, |a, b| a + b);
    bench_operation(&mut group, "sub", &lhs, &rhs, |a, b| a - b, |a, b| a - b);
    bench_operation(&mut group, "mul", &lhs, &rhs, |a, b| a * b, |a, b| a * b);
    bench_operation(&mut group, "div", &lhs, &rhs, |a, b| a / b, |a, b| a / b);

    group.finish();
}

/// Register the same twelve ownership cases with rational-backed `Real` operands.
///
/// The reciprocal setup fractions are constructed before timing. Division results
/// are unwrapped inside the timed routine and would panic on failure. The fixed
/// nonzero operands satisfy division's domain; no result evaluation or independent
/// correctness/receipt assertion is added. Timing boundaries follow the module overview.
fn bench_real(c: &mut Criterion) {
    let mut group = c.benchmark_group("real_ops");
    let lhs = real(123_456_789, 987_654_321);
    let rhs = real(987_654_321, 123_456_789);

    bench_operation(&mut group, "add", &lhs, &rhs, |a, b| a + b, |a, b| a + b);
    bench_operation(&mut group, "sub", &lhs, &rhs, |a, b| a - b, |a, b| a - b);
    bench_operation(&mut group, "mul", &lhs, &rhs, |a, b| a * b, |a, b| a * b);
    bench_operation(
        &mut group,
        "div",
        &lhs,
        &rhs,
        |a, b| (a / b).unwrap(),
        |a, b| (a / b).unwrap(),
    );

    group.finish();
}

/// Register twelve ownership cases using the positive square roots of two and three.
///
/// Square-root construction and its unwraps occur before timing. Division is
/// unwrapped within the timed routine. Shared operands can retain internal work
/// across iterations; returned exact expressions are black-boxed without explicitly
/// requesting numerical evaluation or checking their mathematical values.
fn bench_real_irrational(c: &mut Criterion) {
    let mut group = c.benchmark_group("real_irrational_ops");
    let lhs = Real::new(Rational::new(2)).sqrt().unwrap();
    let rhs = Real::new(Rational::new(3)).sqrt().unwrap();

    bench_operation(&mut group, "add", &lhs, &rhs, |a, b| a + b, |a, b| a + b);
    bench_operation(&mut group, "sub", &lhs, &rhs, |a, b| a - b, |a, b| a - b);
    bench_operation(&mut group, "mul", &lhs, &rhs, |a, b| a * b, |a, b| a * b);
    bench_operation(
        &mut group,
        "div",
        &lhs,
        &rhs,
        |a, b| (a / b).unwrap(),
        |a, b| (a / b).unwrap(),
    );

    group.finish();
}

/// Refresh this binary's catalogue, then invoke the shared report callback.
///
/// Called after all three groups by the Criterion runner. Each writer
/// applies its own argument/environment guard and logs write errors; report work
/// is not part of the measured arithmetic closures. The catalogue reads whatever
/// estimate files currently exist, not a receipt of this run's completion.
fn finish_benchmark_report(c: &mut Criterion) {
    bench_docs::write_benchmark_docs(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")),
        "borrowed_ops",
        "Compare owned with refs_batched to exclude setup and output destruction. The refs rows include output destruction.",
        BORROWED_OP_GROUPS,
    );
    benchmark_report::finish_benchmark_report(c);
}

/// Run the rational, rational-backed and symbolic operand groups in order, then refresh reports.
///
/// All callbacks share one Criterion instance configured from the command line.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_rational(&mut criterion);
    bench_real(&mut criterion);
    bench_real_irrational(&mut criterion);
    finish_benchmark_report(&mut criterion);
}

/// Run the suite, then request Criterion’s final summary with the same command-line options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
