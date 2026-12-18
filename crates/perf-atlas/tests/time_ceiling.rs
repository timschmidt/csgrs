//! Preserve the initial callback outcome even when there is no second call.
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
        let path = std::env::temp_dir().join(format!("atlas-time-{}.json", std::process::id()));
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
        std::fs::remove_file(path).unwrap();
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
