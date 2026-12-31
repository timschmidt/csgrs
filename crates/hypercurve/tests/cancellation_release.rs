//! Requested heap growth during cancellation of a fillet and stroke attempt.
//! The host counter includes the test harness and all worker threads. The
//! deadline may arrive during construction, filleting or stroking. The
//! receipt identifies cancellation without pinpointing the interrupted step.
//! Single-threaded WASI checks disposal of the source path at publication.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, Ordering};

use hypercurve::{
    CancellationToken, CurvePath2, Point2, PredicatePolicy, RationalQuadraticBezier2,
    RationalQuadraticConicKind, Real, WorkBudget, WorkKind, evaluate_with_cancellable_budget,
};

/// Forwards allocations to the system allocator and tracks requested live heap bytes across all threads.
struct CountingAllocator;
/// Installs the counter process-wide so allocations inside the geometry worker are included.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;
/// Sum of requested sizes of successful allocations that have yet to be freed.
static LIVE_BYTES: AtomicIsize = AtomicIsize::new(0);
/// Maximum observed live byte count since the start of the current attempt.
static PEAK_BYTES: AtomicIsize = AtomicIsize::new(0);
unsafe impl GlobalAlloc for CountingAllocator {
    /// Adds the requested size to the live count on success and records the new peak.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(layout) };
        if !p.is_null() {
            let live = LIVE_BYTES.fetch_add(layout.size() as isize, Ordering::Relaxed);
            PEAK_BYTES.fetch_max(live + layout.size() as isize, Ordering::Relaxed);
        }
        p
    }
    /// Subtracts the allocation’s original layout size before returning it to the system.
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        LIVE_BYTES.fetch_sub(layout.size() as isize, Ordering::Relaxed);
        unsafe { System.dealloc(p, layout) };
    }
    /// Accounts for the size difference on success. A failed resize preserves the original allocation.
    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let new = unsafe { System.realloc(p, layout, size) };
        if !new.is_null() {
            let delta = size as isize - layout.size() as isize;
            let live = LIVE_BYTES.fetch_add(delta, Ordering::Relaxed);
            PEAK_BYTES.fetch_max(live + delta, Ordering::Relaxed);
        }
        new
    }
}

/// Builds an exact rational fixture coordinate or weight from a nonzero denominator.
fn fraction(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Places an integer control point in the exact Cartesian plane.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// A weight-2/3 rational quadratic from `start` to `end`, its middle control
/// at the chord midpoint moved vertically by `outward`.
fn elliptic_arc(start: Point2, end: Point2, outward: i32) -> RationalQuadraticBezier2 {
    let middle = Point2::new(
        (start.x() + end.x()) * fraction(1, 2),
        (start.y() + end.y()) * fraction(1, 2) + Real::from(outward),
    );
    RationalQuadraticBezier2::try_new(start, middle, end, Real::one(), fraction(2, 3), Real::one())
        .unwrap()
}

/// Returns the two noncollinear, positive-weight elliptic arcs meeting at (9, 7).
fn stroke_source_arcs() -> [RationalQuadraticBezier2; 2] {
    [
        elliptic_arc(point(3, 8), point(9, 7), -1),
        elliptic_arc(point(9, 7), point(15, 7), -2),
    ]
}

/// Build the same directed two-arc path on the host and WASI. Both
/// conversions allocate exact curve charts. A refused chart or invalid
/// path must fail the fixture before it can count as a cancellation.
fn stroke_source_path() -> CurvePath2 {
    let [first, second] = stroke_source_arcs();
    CurvePath2::try_new(vec![first.try_into().unwrap(), second.try_into().unwrap()]).unwrap()
}

/// Strokes the first trim-only radius-1/2 fillet solution with bevel joins and round caps.
#[cfg(not(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
)))]
fn filleted_arc_bevel_stroke() -> hypercurve::ExactCurveResult<hypercurve::CurveRegion2> {
    use hypercurve::{CurveCornerMode2, CurveFillet2, CurveRegion2, OffsetCap, OffsetCornerStyle2};
    let path = stroke_source_path();
    let filleted = path
        .fillet_vertex(
            1,
            &CurveFillet2::new(fraction(1, 2)),
            CurveCornerMode2::TrimOnly,
        )?
        .into_solutions()
        .into_iter()
        .next()
        .expect("the elliptic arcs admit a fillet at their common corner");
    CurveRegion2::stroke_path(
        &filleted,
        fraction(3, 4),
        &OffsetCornerStyle2::Bevel,
        OffsetCap::Round,
    )
}

/// Starts a strict worker with an unlimited work budget and a 256 MiB stack. Cancel
/// after `running_for`. Requires a typed cancellation on join. Returns process-wide live
/// heap growth just before cancellation, peak growth and growth after
/// the worker exits. The caller still owns the cancellation token when
/// measuring retention. Stack space and allocator overhead are excluded.
#[cfg(not(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
)))]
fn cancelled_attempt(running_for: std::time::Duration) -> (isize, isize, isize) {
    let baseline = LIVE_BYTES.load(Ordering::Relaxed);
    PEAK_BYTES.store(baseline, Ordering::Relaxed);
    let token = CancellationToken::new();
    let worker = {
        let token = token.clone();
        std::thread::Builder::new()
            .stack_size(256 << 20)
            .spawn(move || {
                evaluate_with_cancellable_budget(
                    PredicatePolicy::STRICT,
                    WorkBudget::UNLIMITED,
                    &token,
                    || filleted_arc_bevel_stroke().is_ok(),
                )
                .result
                .map(|value| value.into_unverified())
            })
            .unwrap()
    };
    std::thread::sleep(running_for);
    let running = LIVE_BYTES.load(Ordering::Relaxed) - baseline;
    token.cancel();
    let result = worker.join().unwrap();
    assert_eq!(result.unwrap_err().kind(), WorkKind::Cancellation);
    let peak = PEAK_BYTES.load(Ordering::Relaxed) - baseline;
    let retained = LIVE_BYTES.load(Ordering::Relaxed) - baseline;
    (running, peak, retained)
}

/// Each of six attempts must show positive live growth after a one-second wait.
/// After four warm-ups each of the last two must retain less than 1% of its peak growth.
#[cfg(not(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
)))]
#[test]
fn cancelled_stalled_stroke_releases_its_temporary_heap() {
    let attempts = [1; 6].map(|seconds| cancelled_attempt(std::time::Duration::from_secs(seconds)));
    eprintln!("(live while running, peak, retained) bytes per attempt: {attempts:?}");
    for (running, peak, _) in attempts {
        assert!(running > 0 && peak >= running);
    }
    for (_, peak, retained) in &attempts[4..] {
        assert!(
            retained * 100 < *peak,
            "a warm cancelled attempt retained {retained} of its {peak} peak bytes"
        );
    }
    check_elliptic_sources();
}

/// Verify both exact conic classes and oriented control determinants after cleanup.
fn check_elliptic_sources() {
    for (arc, determinant) in stroke_source_arcs().into_iter().zip([-6, -12]) {
        assert_eq!(
            arc.conic_kind().unwrap(),
            RationalQuadraticConicKind::EllipseLike
        );
        let [start, middle, end] = arc.control_points();
        let area = (end.x() - start.x()) * (middle.y() - start.y())
            - (end.y() - start.y()) * (middle.x() - start.x());
        assert_eq!(area, Real::from(determinant));
    }
}

/// On a single-threaded runner, cancel after building the exact source path.
/// This checks disposal at publication, without claiming mid-stroke preemption.
#[cfg(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
))]
#[test]
fn cancelled_path_publication_releases_owned_geometry() {
    use std::sync::Arc;
    let token = CancellationToken::new();
    let mut witness = None;
    let mut live = 0;
    let attempt = evaluate_with_cancellable_budget(
        PredicatePolicy::STRICT,
        WorkBudget::UNLIMITED,
        &token,
        || {
            let path = Arc::new(stroke_source_path());
            assert_eq!(path.curves().len(), 2);
            witness = Some(Arc::downgrade(&path));
            live = LIVE_BYTES.load(Ordering::Relaxed);
            token.cancel();
            path
        },
    );
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(witness.as_ref().unwrap().upgrade().is_none());
    assert!(LIVE_BYTES.load(Ordering::Relaxed) < live);
    check_elliptic_sources();
}
