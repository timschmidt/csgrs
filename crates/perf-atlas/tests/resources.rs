//! Resource atlases measure heap, stack, shape and counters per call.
mod support;

use perf_atlas::{Atlas, Config, CountingAllocator, Shape, Shaped};
use std::sync::atomic::{AtomicU64, Ordering};

/// Install the process-wide allocator observed by resource-mode calls.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Synthetic operation counter incremented by the retained-buffer case.
static EVENTS: AtomicU64 = AtomicU64::new(0);
/// Serialize atlas windows because the allocator shares its peak across measurements.
static SERIAL: std::sync::Mutex<()> = std::sync::Mutex::new(());
/// Sample the synthetic counter registered with the atlas.
fn events() -> u64 {
    EVENTS.load(Ordering::Relaxed)
}

/// Retain a 1 KiB buffer across each recursive call and consume one byte on return.
#[inline(never)]
fn recurse(depth: u64) -> u64 {
    let mut buffer = [0u8; 1024];
    buffer[(depth % 1024) as usize] = depth as u8;
    let buffer = std::hint::black_box(buffer);
    if depth == 0 {
        u64::from(buffer[0])
    } else {
        recurse(depth - 1).wrapping_add(u64::from(buffer[(depth % 1024) as usize]))
    }
}

/// Extract emitted numeric fields in order. JSON null maps to NaN.
fn resources(json: &str, key: &str) -> Vec<f64> {
    // Values of `"key":N` in order of appearance.
    json.split(&format!("\"{key}\":"))
        .skip(1)
        .map(|rest| {
            let end = rest.find([',', '}']).unwrap();
            match &rest[..end] {
                "null" => f64::NAN,
                value => value.parse().expect("numeric resource field"),
            }
        })
        .collect()
}

/// Exercise heap, recursion depth, deferred shape, counters and explicit failure.
/// An unwinding target must also report a caught panic as an error point.
#[test]
fn resource_points_record_heap_stack_shape_counters_and_failures() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let path = support::report_path();
    let mut atlas = Atlas::new(
        "test",
        Config {
            resources: true,
            stack_reserve: 64 << 20,
            peak_ceiling: 48 << 20,
            ..Config::quick()
        },
        Some(path.to_str().unwrap().to_owned()),
    );
    atlas.counter("events", events);
    // Allocate m KiB and either retain the buffer or drop it inside the call.
    atlas.operation("g", "buffer", "KiB", "allocate a buffer");
    atlas.sweep(
        "returned",
        &[1.0, 1024.0, 65536.0],
        |m, _| m as usize * 1024,
        |&bytes| std::hint::black_box(vec![1u8; bytes]).len(),
    );
    atlas.sweep(
        "kept",
        &[1024.0],
        |m, _| m as usize * 1024,
        |&bytes| {
            EVENTS.fetch_add(3, Ordering::Relaxed);
            Shaped::new(vec![1u8; bytes], |v| {
                Some(Shape {
                    nodes: v.len() as u64,
                    depth: 1,
                    bits: 8,
                })
            })
        },
    );
    // Stack: recursion depth 16 to 1024 frames of at least 1 KiB.
    atlas.operation("g", "recursion", "frames", "recursive frames");
    // Unsupported hosts run on the ordinary test thread stack.
    let native_probe = cfg!(all(
        not(miri),
        target_os = "linux",
        any(target_arch = "x86_64", target_arch = "aarch64")
    ));
    let depths = if native_probe {
        [16.0, 256.0, 1024.0]
    } else {
        [1.0, 2.0, 3.0]
    };
    atlas.sweep("frames", &depths, |m, _| m as u64, |&d| recurse(d));
    atlas.operation("g", "failure", "m", "returns error code 17");
    atlas.sweep("k", &[1.0], |m, _| m, |_| Err::<u64, _>(17));
    // An aborting panic cannot reach the atlas's catch_unwind boundary.
    #[cfg(panic = "unwind")]
    {
        atlas.operation("g", "panics", "m", "panics");
        atlas.sweep("k", &[1.0], |m, _| m, |_: &f64| -> u64 { panic!("boom") });
    }
    atlas.finish();
    let json = std::fs::read_to_string(&path).unwrap();
    path.close().unwrap();
    assert!(json.contains("\"metric\":\"resources\""));
    assert!(json.contains("\"counters\":[\"events\"]"));

    let peaks = resources(&json, "peak");
    let retained = resources(&json, "retained");
    let stacks = resources(&json, "stack");
    // Returned buffers: 1 KiB, 1 MiB and 64 MiB, the last over the 48 MiB
    // ceiling. A returned `len` retains nothing.
    assert!(peaks[0] >= 1024.0 && peaks[0] < 64.0 * 1024.0, "{peaks:?}");
    assert!(peaks[1] >= 1048576.0, "{peaks:?}");
    assert!(json.contains("\"memory-ceiling\""));
    assert_eq!(
        retained[0],
        0.0,
        "{retained:?} {peaks:?} {:?}",
        resources(&json, "allocations")
    );
    // The kept buffer is still held when measured, with its shape and counter.
    assert!(retained[3] >= 1048576.0, "{retained:?}");
    assert!(json.contains("\"shape\":{\"nodes\":1048576,\"depth\":1,\"bits\":8}"));
    assert!(json.contains("\"counters\":[3]"));
    // Stack grows with recursion: 1024 frames of >= 1 KiB use >= 1 MiB.
    let (s16, s256, s1024) = (stacks[4], stacks[5], stacks[6]);
    if native_probe {
        assert!(s16 < s256 && s256 < s1024, "{stacks:?}");
        assert!(s1024 >= 1048576.0, "{stacks:?}");
    } else {
        assert!(stacks.iter().all(|s| s.is_nan()));
        assert!(json.contains("\"stack_measured\":false"));
    }
    let report: serde_json::Value = serde_json::from_str(&json).unwrap();
    let failure = &report["operations"][2]["series"][0]["points"][0];
    assert_eq!(failure[5], "error");
    assert_eq!(failure[6], "17");
    assert_eq!(failure[7]["succeeded"], false);
    #[cfg(panic = "unwind")]
    assert!(json.contains("\"panic: boom\""));
}

/// Keep newly allocated buffers in thread-local storage beyond the measured result.
#[test]
fn residue_counts_bytes_left_after_the_result_is_dropped() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use std::cell::RefCell;
    thread_local! {
        /// Hold buffers for the lifetime of this test thread.
        static CACHE: RefCell<Vec<Vec<u8>>> = const { RefCell::new(Vec::new()) };
    }
    let path = support::report_path();
    let mut atlas = Atlas::new(
        "test",
        Config {
            resources: true,
            stack_reserve: 16 << 20,
            ..Config::quick()
        },
        Some(path.to_str().unwrap().to_owned()),
    );
    atlas.operation("g", "cache", "KiB", "grows a cache each call");
    atlas.sweep(
        "k",
        &[64.0],
        |m, _| m as usize * 1024,
        |&bytes| CACHE.with(|c| c.borrow_mut().push(vec![0u8; bytes])),
    );
    atlas.finish();
    let json = std::fs::read_to_string(&path).unwrap();
    path.close().unwrap();
    let residue = resources(&json, "residue");
    assert!(residue[0] >= 65536.0, "{residue:?}");
}

/// An impossible stack reservation still produces a completed ordinary-thread point.
#[test]
fn unavailable_stack_preserves_callback_and_reports_null_depth() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let path = support::report_path();
    let mut atlas = Atlas::new(
        "fallback",
        Config {
            resources: true,
            stack_reserve: usize::MAX,
            ..Config::quick()
        },
        Some(path.to_str().unwrap().to_owned()),
    );
    atlas.operation("g", "fallback", "m", "exercise ordinary thread fallback");
    let mut calls = 0;
    atlas.sweep(
        "k",
        &[1.0],
        |_, _| (),
        |()| {
            calls += 1;
            true
        },
    );
    atlas.finish();
    let json = std::fs::read_to_string(&path).unwrap();
    path.close().unwrap();
    assert_eq!(calls, 2);
    assert!(json.contains(",1,\"ok\",null,{"));
    assert!(json.contains("\"stack_measured\":false"));
    assert!(json.contains("\"stack\":null"));
}
