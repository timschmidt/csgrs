//! Preserve callback outcomes across time stops and repeated measurements.
mod support;

use perf_atlas::{Atlas, Config, CountingAllocator, Outcome};
use serde_json::{Value, json};
use std::time::Duration;

/// Enable private resource measurements in this isolated process.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// A callback can qualify its success or fail with or without a diagnostic.
struct Probe {
    /// Whether the operation met its caller's contract.
    pass: bool,
    /// Evidence for this particular outcome, independent of its duration.
    message: Option<&'static str>,
}

impl Outcome for Probe {
    /// Keep the decision separate from the presence of text.
    fn succeeded(&self) -> bool {
        self.pass
    }

    /// Only successful probes may request this evidence.
    fn success_note(&self) -> Option<String> {
        assert!(self.pass);
        self.message.map(str::to_owned)
    }

    /// Only failed probes may request a diagnostic.
    fn reason(&self) -> Option<String> {
        assert!(!self.pass);
        self.message.map(str::to_owned)
    }
}

/// A zero ceiling forces a stop after any positive duration. Each operation must
/// execute once in sweep and grid, and once at each of two fuzz magnitudes.
#[test]
fn initial_call_outcomes_survive_time_stops() {
    let axis = [1., 2., 3.];
    let cases = [
        (false, None),
        (false, Some("bad \"input\"")),
        (true, Some("qualified")),
    ];
    for resources in [false, true] {
        let path = support::report_path();
        let mut atlas = Atlas::new(
            "test",
            Config {
                resources,
                single_ceiling: Duration::ZERO,
                stack_reserve: 1 << 20,
                ..Config::quick()
            },
            Some(path.to_str().unwrap().to_owned()),
        );
        for (pass, message) in cases {
            atlas.operation("time", message.unwrap_or("silent"), "n", "slow probe");
            let mut calls = 0;
            let mut run = |_: &()| {
                calls += 1;
                std::thread::sleep(Duration::from_millis(1));
                Probe { pass, message }
            };
            atlas.sweep("s", &axis, |_, _| (), &mut run);
            atlas.fuzz("f", &axis, |_, _| (), &mut run);
            atlas.grid("g", ("x", &axis), ("y", &axis), |_, _, _| (), &mut run);
            assert_eq!(calls, 4);
        }
        atlas.finish();
        let bytes = std::fs::read(&path).unwrap();
        path.close().unwrap();
        let report: Value = serde_json::from_slice(&bytes).unwrap();
        for (index, (pass, message)) in cases.into_iter().enumerate() {
            let op = &report["operations"][index];
            let grid = &op["grids"][0];
            assert_eq!(grid["errors"][0][0], !pass);
            assert_eq!(grid["errors"][1][0], false);
            assert!(grid["ns"][0][0].as_f64().unwrap() > 0.);
            assert!(grid["ns"][1][0].is_null());
            assert!(grid["resources"][0][0].is_null());
            assert_eq!(grid["time_ceilings"], json!([[0, 0, message]]));
            let series = &op["series"][0]["points"];
            let fuzz = op["fuzz"][0]["points"].as_array().unwrap();
            assert_eq!(series[1][5], "skipped");
            assert_eq!(fuzz.len(), 2);
            for point in [&series[0], &fuzz[0], &fuzz[1]] {
                assert_eq!(point[5], if pass { "ok-ceiling" } else { "error-ceiling" });
                assert_eq!(point[6], json!(message));
                assert_eq!(point[4], 1);
                assert!(point[1].as_f64().unwrap() > 0.);
                assert_eq!(point[1], point[2]);
                assert_eq!(point[2], point[3]);
                assert!(point[7].is_null());
            }
        }
    }
}

/// Each composite must skip successes before a failure and between a
/// silent failure and the first diagnostic. Probe rejects the wrong
/// accessor even if another member could supply the right text.
#[test]
fn composite_failure_skips_successes() {
    let success = || Probe {
        pass: true,
        message: Some("qualified"),
    };
    let silent = || Probe {
        pass: false,
        message: None,
    };
    let failure = |message| Probe {
        pass: false,
        message: Some(message),
    };
    let pair = (success(), failure("pair"));
    let list = vec![silent(), success(), failure("list"), failure("later")];
    assert!(!pair.succeeded());
    assert_eq!(pair.reason().as_deref(), Some("pair"));
    assert!(!list.succeeded());
    assert_eq!(list.reason().as_deref(), Some("list"));
    assert_eq!((silent(), success()).reason(), None);
    assert_eq!(
        (vec![silent(), success()], pair).reason().as_deref(),
        Some("pair")
    );
}

/// Keep the nested failure text when inspecting the timing probe and
/// the fresh measured call in resource mode. A caught panic or a note
/// on the successful prefix cannot stand in for the failed operation.
#[test]
fn nested_failure_reaches_the_report() {
    for resources in [false, true] {
        let path = support::report_path();
        let mut atlas = Atlas::new(
            "nested",
            Config {
                resources,
                stack_reserve: 1 << 20,
                ..Config::quick()
            },
            Some(path.to_str().unwrap().to_owned()),
        );
        atlas.operation("outcome", "nested", "count", "failure inside a vector");
        atlas.sweep(
            "mixed",
            &[1.0],
            |_, _| (),
            |_| {
                let pass = || Probe {
                    pass: true,
                    message: Some("qualified"),
                };
                (
                    pass(),
                    vec![
                        pass(),
                        Probe {
                            pass: false,
                            message: Some("invalid"),
                        },
                    ],
                )
            },
        );
        atlas.finish();
        let report: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        path.close().unwrap();
        let point = &report["operations"][0]["series"][0]["points"][0];
        assert_eq!(point[5], "error");
        assert_eq!(point[6], "invalid");
        if resources {
            assert_eq!(point[7]["succeeded"], false);
        }
    }
}

/// Each batch contains one call. A failed repetition must displace the
/// probe's qualification in all three report shapes, even if a later
/// batch succeeds. A silent failure must clear the success note too.
#[test]
fn failed_repetition_overrides_the_probe() {
    for reuse in [false, true] {
        let path = support::report_path();
        let mut atlas = Atlas::new(
            "batches",
            Config {
                target_batch: Duration::ZERO,
                samples: 3,
                fuzz_per_magnitude: 1,
                single_ceiling: Duration::from_secs(30),
                point_budget: Duration::from_secs(30),
                ..Config::quick()
            },
            Some(path.to_str().unwrap().to_owned()),
        );
        atlas.reuse_inputs(reuse);
        let cases = [
            (1, Some("probe")),
            (2, Some("repeat")),
            (2, None),
            (3, Some("middle")),
        ];
        for (fail, message) in cases {
            atlas.operation("time", message.unwrap_or("silent"), "n", "changing result");
            for mode in ["sweep", "fuzz", "grid"] {
                let mut calls = 0;
                let run = |_: &()| {
                    calls += 1;
                    Probe {
                        pass: calls != fail,
                        message: if calls == fail {
                            message
                        } else {
                            Some("qualified")
                        },
                    }
                };
                match mode {
                    "sweep" => atlas.sweep("s", &[1.], |_, _| (), run),
                    "fuzz" => atlas.fuzz("f", &[1.], |_, _| (), run),
                    _ => atlas.grid("g", ("x", &[1.]), ("y", &[1.]), |_, _, _| (), run),
                }
                assert_eq!(calls, if mode == "fuzz" { 2 } else { 4 });
            }
        }
        atlas.finish();
        let report: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        path.close().unwrap();
        for (index, (fail, message)) in cases.into_iter().enumerate() {
            let op = &report["operations"][index];
            for mode in ["series", "fuzz"] {
                let point = &op[mode][0]["points"][0];
                assert!(point[1].is_number());
                assert_eq!(point[4], 1);
                if mode == "fuzz" && fail == 3 {
                    assert_eq!(point[5], "ok");
                    assert_eq!(point[6], "qualified");
                } else {
                    assert_eq!(point[5], "error", "{mode} {fail} {point}");
                    assert_eq!(point[6], json!(message));
                }
            }
            assert_eq!(op["grids"][0]["errors"][0][0], true);
            assert!(op["grids"][0]["ns"][0][0].is_number());
        }
    }
}
