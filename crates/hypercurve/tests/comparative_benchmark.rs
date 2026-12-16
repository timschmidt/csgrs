//! Regression tests for the comparative harness. Use synthetic callbacks to
//! place failures after a successful warm-up without relying on wall time.

/// Compile the same serial runner as the harness-free Cargo benchmark.
#[path = "../benches/common/comparative_runner.rs"]
mod comparative_runner;
/// Build predicate receipts for successful and qualified callbacks.
mod support;

use comparative_runner::{Runner, completed};
use hypercurve::CurveCertainty;
use support::Outcome;

/// Limit each selected row to one warm-up and one measured call.
fn single_sample(name: &str) -> Option<String> {
    match name {
        "HYPERCURVE_COMPARE_ITERS" | "HYPERCURVE_COMPARE_SAMPLES" => Some("1".into()),
        _ => None,
    }
}

/// The old example used an obsolete implementation name and exited successfully
/// with just the header, despite the group matching the requested workload.
#[test]
#[should_panic(expected = "no comparative rows measured")]
fn stale_implementation_filter_fails_the_run() {
    Runner::run(
        |name| match name {
            "HYPERCURVE_COMPARE_IMPL" => Some("hypercurve_contours".into()),
            "HYPERCURVE_COMPARE_GROUP" => Some("star64".into()),
            _ => single_sample(name),
        },
        |runner| {
            runner.measure("polygon_boolean/star64_intersection", "hypercurve", || {
                panic!("implementation filter was ignored")
            });
        },
    );
}

/// A zero result weight is legitimate. Require both filters and count the
/// warm-up and measured calls even though the printed checksum is zero.
#[test]
fn empty_output_still_measures_the_selected_row() {
    let mut calls = 0;
    Runner::run(
        |name| match name {
            "HYPERCURVE_COMPARE_IMPL" => Some("hypercurve".into()),
            "HYPERCURVE_COMPARE_GROUP" => Some("star64".into()),
            _ => single_sample(name),
        },
        |runner| {
            runner.measure("star256", "hypercurve", || panic!("wrong group"));
            runner.measure("star64", "hypercurve_exact_batch", || panic!("wrong row"));
            runner.measure("polygon_boolean/star64_intersection", "hypercurve", || {
                calls += 1;
                completed(Ok::<_, ()>(Outcome {
                    value: 0,
                    certainty: CurveCertainty::Certified,
                }))
            });
        },
    );
    assert_eq!(calls, 2);
}

/// A successful probe cannot turn a later operation error into a zero weight.
#[test]
#[should_panic(expected = "timed operation refused")]
fn refusal_after_warmup_stops_the_sample() {
    Runner::run(single_sample, |runner| {
        let mut calls = 0;
        runner.measure("reentry", "hypercurve_exact_all_four", || {
            calls += 1;
            completed(if calls == 1 {
                Ok(Outcome {
                    value: 45,
                    certainty: CurveCertainty::Certified,
                })
            } else {
                Err("timed operation refused")
            })
        });
    });
}

/// With a zero target, calibration still calls the same checked closure once.
/// A qualified receipt here must prevent an exact timing from being emitted.
#[test]
#[should_panic(expected = "Approximate512Consumed")]
fn calibration_rejects_a_qualified_receipt() {
    Runner::run(
        |name| (name == "HYPERCURVE_COMPARE_SAMPLE_MS").then(|| "0".into()),
        |runner| {
            let mut calls = 0;
            runner.measure("reentry", "hypercurve_exact_intersection", || {
                calls += 1;
                completed(Ok::<_, ()>(Outcome {
                    value: 6,
                    certainty: if calls == 2 {
                        CurveCertainty::Approximate512Consumed
                    } else {
                        CurveCertainty::Certified
                    },
                }))
            });
        },
    );
}
