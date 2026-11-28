//! Public resource reports retain callback outcomes independently of sampling stops.
use perf_atlas::{Atlas, Config, CountingAllocator};
use serde_json::Value;

/// Count the deliberate allocation in each measured callback.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Return the requested Boolean outcome after allocating above the test ceiling.
/// A false Boolean carries no reason string, so the report must retain its status.
fn allocate(outcome: &bool) -> bool {
    drop(std::hint::black_box(vec![0_u8; 4096]));
    *outcome
}

/// Compare identical workloads with opposite outcomes across all three sampling APIs.
#[test]
fn heap_ceiling_preserves_failure_and_success_across_sampling_modes() {
    let path = std::env::temp_dir().join(format!("atlas-ceiling-{}.json", std::process::id()));
    let mut atlas = Atlas::new(
        "test",
        Config {
            resources: true,
            peak_ceiling: 1024,
            stack_reserve: 1 << 20,
            ..Config::quick()
        },
        Some(path.to_str().unwrap().to_owned()),
    );
    let axis = [1., 2., 3.];
    for pass in [false, true] {
        atlas.operation(
            "heap",
            if pass { "pass" } else { "fail" },
            "n",
            "one allocation",
        );
        atlas.sweep("s", &axis, |_, _| pass, allocate);
        atlas.fuzz("f", &axis, |_, _| pass, allocate);
        atlas.grid("g", ("x", &axis), ("y", &axis), |_, _, _| pass, allocate);
    }
    atlas.finish();
    let report: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    std::fs::remove_file(path).unwrap();
    for (i, pass) in [false, true].into_iter().enumerate() {
        let op = &report["operations"][i];
        let grid = &op["grids"][0];
        assert_eq!(grid["errors"][0][0], !pass);
        assert_eq!(grid["errors"][0][1], false);
        assert!(grid["resources"][0][1].is_null());
        let series = &op["series"][0]["points"];
        let fuzz = op["fuzz"][0]["points"].as_array().unwrap();
        assert_eq!(series[1][5], "skipped");
        assert_eq!(fuzz.len(), 2);
        for point in [&series[0], &fuzz[0], &fuzz[1]] {
            assert_eq!(point[5], "memory-ceiling");
            assert!(point[6].is_null());
            assert_eq!(point[7]["succeeded"], pass);
        }
        let resources = &grid["resources"][0][0];
        assert!(resources["peak"].as_u64().unwrap() > 1024);
        assert_eq!(resources["succeeded"], pass);
    }
}
