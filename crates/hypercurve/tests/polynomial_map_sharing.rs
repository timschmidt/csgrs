//! Construction traffic and retained map-prefix storage measured independently of native wire size.
use hypercurve::{BezierParameter2, CurvePoint2, CurvePointDefinition2, RationalMap2, Real};
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, Ordering};

/// Delegate to the system allocator and count live requested heap bytes and blocks process-wide.
/// This integration binary has one test, so another witness cannot overlap the measured window.
struct CountingAllocator;
/// Install the counter for the entire test binary, including library allocations.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;
/// Sum of requested sizes for currently live blocks, excluding allocator overhead.
static LIVE_BYTES: AtomicIsize = AtomicIsize::new(0);
/// Number of allocations still outstanding at the observation point.
static LIVE_BLOCKS: AtomicIsize = AtomicIsize::new(0);
/// Successful allocation and resize requests, including temporary
/// polynomial substitutions released before the retained-size sample.
static REQUESTS: AtomicIsize = AtomicIsize::new(0);
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the requested layout only when the system allocator supplies a block.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(layout) };
        if !p.is_null() {
            REQUESTS.fetch_add(1, Ordering::Relaxed);
            LIVE_BYTES.fetch_add(layout.size() as isize, Ordering::Relaxed);
            LIVE_BLOCKS.fetch_add(1, Ordering::Relaxed);
        }
        p
    }
    /// Remove the original layout and block before forwarding the deallocation.
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        LIVE_BYTES.fetch_sub(layout.size() as isize, Ordering::Relaxed);
        LIVE_BLOCKS.fetch_sub(1, Ordering::Relaxed);
        unsafe { System.dealloc(p, layout) };
    }
    /// Apply the size difference on success. A failed resize leaves the old block live.
    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let new = unsafe { System.realloc(p, layout, size) };
        if !new.is_null() {
            REQUESTS.fetch_add(1, Ordering::Relaxed);
            LIVE_BYTES.fetch_add(size as isize - layout.size() as isize, Ordering::Relaxed);
        }
        new
    }
}
/// Read integer rows as coefficients in ascending powers of x and then y.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|r| r.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Select (2, ∛2) by isolating the positive ordinate of y³ − x on [1, 2].
fn source() -> CurvePoint2 {
    CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
        parameter: BezierParameter2::Exact(2.into()).into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}
/// Translate the abscissa by one with constant denominator one.
fn translation() -> RationalMap2 {
    RationalMap2::new(
        [polynomial(&[&[1], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    )
}
/// Prove x equals the expected integer and y equals the unique real root of y³ − 2.
fn check_coordinates(point: &CurvePoint2, x: usize) {
    assert_eq!(
        point
            .affine_form(1.into(), 0.into(), 0.into())
            .compare_to_real(&Real::from(x as u64))
            .unwrap(),
        std::cmp::Ordering::Equal
    );
    assert_eq!(
        point
            .rational_form(polynomial(&[&[-2, 0, 0, 1]]), polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        std::cmp::Ordering::Equal
    );
}

/// Distinguish the two orders of translation and scaling, and exercise shared and
/// independently allocated map prefixes in structural comparisons.
fn check_map_order(source: &CurvePoint2, translate: &RationalMap2) {
    let scale = RationalMap2::new(
        [polynomial(&[&[0], &[2]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    );
    let translated = source.rational_image(translate).unwrap();
    let translated_then_scaled = translated.rational_image(&scale).unwrap();
    let scaled_then_translated = source
        .rational_image(&scale)
        .unwrap()
        .rational_image(translate)
        .unwrap();
    check_coordinates(&translated_then_scaled, 6);
    check_coordinates(&scaled_then_translated, 5);
    assert_ne!(translated_then_scaled, scaled_then_translated);
    assert_eq!(
        translated_then_scaled,
        translated.rational_image(&scale).unwrap()
    );
    assert_eq!(
        translated_then_scaled,
        source
            .rational_image(translate)
            .unwrap()
            .rational_image(&scale)
            .unwrap()
    );
}

/// Every translation must still check its original weight, including
/// after changing policy on a point with a previously queried fiber.
#[cfg(feature = "dispatch-trace")]
fn check_weight_dispatch(source: &CurvePoint2, step: &RationalMap2) {
    use hypercurve::{CurveCertainty, PredicatePolicy, evaluate_under};
    use hyperreal::dispatch_trace;
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = evaluate_under(policy, || {
            let mut point = source.clone();
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                for _ in 0..32 {
                    point = point.rational_image(step).unwrap();
                }
            });
            let trace = dispatch_trace::take_trace();
            eprintln!("weight dispatch: {:?}", trace.dispatch);
            assert_eq!(
                trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                32
            );
            // One original weight, then a denominator and numerator per mapped point.
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-interval-sign"
                ),
                1 + 2 * 31
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                126
            );
            check_coordinates(&point, 34);
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
        assert!(outcome.certified().is_some());
    }
}

/// Retain every translation prefix, compare heap deltas at two depths and release
/// the points on a 128 KiB worker stack where threads are available.
/// Single-threaded Wasm releases the same chain on the guest stack.
/// Count transient requests separately
/// to detect repeated pullback of the constant denominator. With SVG
/// enabled, check every reloaded oriented segment.
#[test]
fn retained_polynomial_map_prefix_allocations_grow_linearly() {
    let source = source();
    let map = translation();
    check_map_order(&source, &map);
    drop(source.rational_image(&map).unwrap());
    let mut samples = Vec::new();
    let mut requests = Vec::new();
    for count in [128_usize, 512] {
        let before = REQUESTS.load(Ordering::Relaxed);
        let bytes = LIVE_BYTES.load(Ordering::Relaxed);
        let blocks = LIVE_BLOCKS.load(Ordering::Relaxed);
        let mut points = Vec::with_capacity(count + 1);
        points.push(source.clone());
        for i in 0..count {
            points.push(points[i].rational_image(&map).unwrap());
        }
        let retained_bytes = LIVE_BYTES.load(Ordering::Relaxed) - bytes;
        let retained_blocks = LIVE_BLOCKS.load(Ordering::Relaxed) - blocks;
        requests.push(REQUESTS.load(Ordering::Relaxed) - before);
        samples.push((count, retained_bytes, retained_blocks));
        let last = points.last().unwrap();
        check_coordinates(last, count + 2);
        #[cfg(all(target_arch = "wasm32", not(target_feature = "atomics")))]
        drop(points);
        #[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
        std::thread::Builder::new()
            .stack_size(128 * 1024)
            .spawn(move || drop(points))
            .unwrap()
            .join()
            .unwrap();
    }
    #[cfg(feature = "svg")]
    for count in [4, 8, 16] {
        let mut point = source.clone();
        let mut curves = Vec::new();
        for _ in 0..count {
            let next = point.rational_image(&map).unwrap();
            curves.push(hypercurve::Curve2::try_line(point, next.clone()).unwrap());
            point = next;
        }
        let geometry = hypercurve::SvgGeometry2::new(
            hypercurve::CurveRegion2::empty(),
            vec![],
            vec![hypercurve::CurvePath2::try_new(curves).unwrap()],
        );
        let text = hypercurve::export_svg_document(&geometry).unwrap();
        let replay = hypercurve::import_svg_document(&text).unwrap();
        assert!(replay.region().is_empty() && replay.wires().is_empty());
        let [path] = replay.paths() else {
            panic!("expected one retained open path");
        };
        assert_eq!(path.curves().len(), count);
        for (index, segment) in path.curves().iter().enumerate() {
            assert_eq!(segment.family(), hypercurve::CurveFamily2::Line);
            check_coordinates(&segment.start(), index + 2);
            check_coordinates(&segment.end(), index + 3);
        }
        assert_eq!(hypercurve::export_svg_document(&replay).unwrap(), text);
        eprintln!(
            "retained map prefix wire: {count} spans, {} bytes",
            text.len()
        );
        if let Some(directory) = std::env::var_os("HYPERCURVE_MAP_SHARING_EVIDENCE") {
            std::fs::write(
                std::path::Path::new(&directory).join(format!("{count}.svg")),
                &text,
            )
            .unwrap();
        }
    }
    eprintln!("retained map prefixes (count, bytes, allocations): {samples:?}");
    eprintln!("translation allocation requests: {requests:?}");
    #[cfg(feature = "dispatch-trace")]
    check_weight_dispatch(&source, &map);
    assert!(
        requests[0] > 0 && requests[1] <= 6 * requests[0],
        "four times as many unit-weight maps must not require quadratic temporary allocations: {requests:?}"
    );
    assert!(
        samples
            .iter()
            .all(|(_, bytes, blocks)| *bytes > 0 && *blocks > 0)
    );
    assert!(
        samples[1].1 <= 6 * samples[0].1,
        "four times as many retained prefixes must not require quadratic heap bytes: {samples:?}"
    );
    assert!(
        samples[1].2 <= 6 * samples[0].2,
        "retained allocation count must scale with the shared chain"
    );
}
