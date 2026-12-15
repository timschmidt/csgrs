//! Shared timing boundary for the four standalone Criterion targets.
//! Each target supplies its report label and its own operation closures.

use std::hint::black_box;
use std::time::Instant;

use criterion::Criterion;
use exactcore_hyper_comparison::{COMPARABLE_OPERATION_IDS, PreparedBenchmark};

use super::HYPER_LABEL;

/// Check a discrete native result or an exactly representable projection
/// before returning it to the timing loop. Adapter failures must abort.
pub(super) fn checked<T: PartialEq + std::fmt::Debug>(
    mut read: impl FnMut() -> T,
    expected: T,
) -> impl FnMut() -> T {
    move || {
        let value = read();
        assert_eq!(value, expected);
        value
    }
}

/// Register an adapter call, a batched native loop timed after setup, and a
/// Rust closure. Require a catalog ID and successful native construction and
/// iteration. Black-boxing a return value does not check its success or certainty.
pub(super) fn pair<Exact, Hyper, ExactOutput, HyperOutput>(
    criterion: &mut Criterion,
    id: &str,
    mut exact: Exact,
    mut hyper: Hyper,
) where
    Exact: FnMut() -> ExactOutput,
    Hyper: FnMut() -> HyperOutput,
{
    assert!(
        COMPARABLE_OPERATION_IDS.contains(&id),
        "{id} is missing from the memory-operation catalog"
    );
    let exact_id = format!("{id}/exactCorelib");
    let retained_id = format!("{id}/exactCorelib-retained");
    let hyper_id = format!("{id}/{HYPER_LABEL}");
    criterion.bench_function(&exact_id, |bencher| bencher.iter(|| black_box(exact())));
    let mut retained = PreparedBenchmark::new(id).expect("construct retained exactCore fixture");
    criterion.bench_function(&retained_id, |bencher| {
        bencher.iter_custom(|iterations| {
            let started = Instant::now();
            retained
                .run_iterations(iterations)
                .expect("run retained exactCore fixture");
            started.elapsed()
        })
    });
    criterion.bench_function(&hyper_id, |bencher| bencher.iter(|| black_box(hyper())));
}
