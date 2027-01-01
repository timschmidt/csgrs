//! Counting-allocator profile of 20 fixed exact-real construction recipes.
//!
//! From the workspace root, use a release build for allocation measurements:
//!
//! ```text
//! cargo run -p hyperreal --release --example allocation_profile -- 64
//! ```
//!
//! The optional positive `u64` argument defaults to 64 lifecycles per recipe.
//! Rows contain totals, not per-iteration averages. Recipe names describe intended
//! scalar forms; this executable neither asserts their actual dispatch tags nor
//! covers every certificate family (for example, Pow2 and Pow10 have no recipes).
//!
//! Each recipe first warms construction, a certified interval at precision -128,
//! and a lossy float view. The measured loop additionally queries detailed facts
//! and constructs an inverse. Those extra operations may populate shared caches;
//! retained bytes are a process-wide net change, not necessarily a leak or bytes
//! owned by the dropped value. Earlier rows also influence later cache state.
//!
//! The allocator tracks requested Rust allocation sizes, not allocator overhead,
//! resident memory, stack use or allocations bypassing the global allocator.
//! Successful reallocations count as both a deallocation and an allocation, even
//! in place; their internal simultaneous storage is not captured by the peak.
//! Relaxed counters are independent observations, not a coherent concurrent
//! snapshot. Finite counters assume no overflow. The iteration count and numeric
//! precision are not total-work, memory or cancellation bounds. This is a
//! measurement tool, not a mathematical accuracy or representation-coverage test.

use std::{
    alloc::{GlobalAlloc, Layout, System},
    hint::black_box,
    io::{self, Write},
    sync::atomic::{AtomicU64, Ordering},
};

use hyperreal::{Rational, Real};

/// Forward Rust global allocations to the system allocator while recording requested sizes.
/// Instrumentation does not allocate; callers retain the GlobalAlloc layout and pointer
/// obligations. Failed allocation/reallocation attempts leave the counters unchanged.
struct CountingAllocator;

/// Successful allocation events, including the replacement side of successful reallocations.
static ALLOCATIONS: AtomicU64 = AtomicU64::new(0);
/// Deallocation events, including the old block of successful reallocations.
static DEALLOCATIONS: AtomicU64 = AtomicU64::new(0);
/// Successful reallocations, whether or not the pointer changes.
static REALLOCATIONS: AtomicU64 = AtomicU64::new(0);
/// Cumulative requested bytes for successful allocations and replacement blocks.
static ALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
/// Cumulative layout bytes released, including replaced blocks.
static DEALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
/// Requested bytes currently accounted as live; excludes allocator bookkeeping.
static LIVE_BYTES: AtomicU64 = AtomicU64::new(0);
/// Maximum observed live-byte count since the current measurement reset.
static PEAK_LIVE_BYTES: AtomicU64 = AtomicU64::new(0);

/// Nonzero only while testing cache allocation. Counts from one so the
/// witness can distinguish a refused request from an unexercised path.
#[cfg(test)]
static REFUSALS: AtomicU64 = AtomicU64::new(0);

/// Process-wide allocator used by this executable, including its output and runtime support.
#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

/// Raise the peak with relaxed compare/exchange until this candidate is covered.
/// Concurrent updates may require retries; there is no fixed retry bound or snapshot lock.
fn update_peak(candidate: u64) {
    let mut peak = PEAK_LIVE_BYTES.load(Ordering::Relaxed);
    while candidate > peak {
        match PEAK_LIVE_BYTES.compare_exchange_weak(
            peak,
            candidate,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => break,
            Err(observed) => peak = observed,
        }
    }
}

/// Count one successful allocation, add its requested bytes, and offer the new live total.
/// The size must fit u64 and counters must not overflow; this hook does not allocate.
fn record_allocation(size: usize) {
    let size = u64::try_from(size).expect("allocation size fits u64");
    ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
    ALLOCATED_BYTES.fetch_add(size, Ordering::Relaxed);
    let live = LIVE_BYTES.fetch_add(size, Ordering::Relaxed) + size;
    update_peak(live);
}

/// Count a released block and subtract its layout size from live bytes.
/// Requires a matching recorded allocation and representable counters; no pointer is inspected.
fn record_deallocation(size: usize) {
    let size = u64::try_from(size).expect("deallocation size fits u64");
    DEALLOCATIONS.fetch_add(1, Ordering::Relaxed);
    DEALLOCATED_BYTES.fetch_add(size, Ordering::Relaxed);
    LIVE_BYTES.fetch_sub(size, Ordering::Relaxed);
}

/// Delegate allocation and pointer validity to System, instrumenting only successful changes.
/// The unsafe contract is preserved by forwarding each original layout and pointer unchanged.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Forward an allocation request and count its layout size only for a non-null result.
    ///
    /// # Safety
    /// The caller must satisfy GlobalAlloc::alloc layout requirements.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        #[cfg(test)]
        if REFUSALS.load(Ordering::Relaxed) != 0 {
            REFUSALS.fetch_add(1, Ordering::Relaxed);
            return std::ptr::null_mut();
        }
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            record_allocation(layout.size());
        }
        pointer
    }

    /// Forward a zero-initialized allocation request and count only a non-null result.
    ///
    /// # Safety
    /// The caller must satisfy GlobalAlloc::alloc_zeroed layout requirements.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            record_allocation(layout.size());
        }
        pointer
    }

    /// Subtract the recorded layout bytes, then free the original block through System.
    ///
    /// # Safety
    /// The pointer and layout must identify a live allocation owned by this allocator.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        record_deallocation(layout.size());
        unsafe { System.dealloc(pointer, layout) };
    }

    /// Forward resizing, leaving accounting unchanged on failure. On success, count a
    /// reallocation and replace the old layout size by the full new requested size.
    /// The sequential accounting cannot observe temporary overlap inside System.
    ///
    /// # Safety
    /// The pointer, old layout and nonzero new size must satisfy GlobalAlloc::realloc.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(pointer, layout, new_size) };
        if !resized.is_null() {
            REALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            record_deallocation(layout.size());
            record_allocation(new_size);
        }
        resized
    }
}

/// Copyable sample of independently loaded process counters; excludes the separately reset peak.
/// Derived Clone and Copy duplicate numeric observations without sampling again.
#[derive(Clone, Copy)]
struct Snapshot {
    /// Cumulative successful allocation events at this load.
    allocations: u64,
    /// Cumulative deallocation events at this load.
    deallocations: u64,
    /// Cumulative successful resize events at this load.
    reallocations: u64,
    /// Cumulative requested bytes allocated at this load.
    allocated_bytes: u64,
    /// Cumulative layout bytes released at this load.
    deallocated_bytes: u64,
    /// Current requested live-byte total at this load.
    live_bytes: u64,
}

/// Load the six cumulative counters in field order using relaxed atomics.
/// The returned Copy value is suitable for this sequential profiler; another allocating
/// thread could change counters between loads, so it is not an atomic process snapshot.
fn snapshot() -> Snapshot {
    Snapshot {
        allocations: ALLOCATIONS.load(Ordering::Relaxed),
        deallocations: DEALLOCATIONS.load(Ordering::Relaxed),
        reallocations: REALLOCATIONS.load(Ordering::Relaxed),
        allocated_bytes: ALLOCATED_BYTES.load(Ordering::Relaxed),
        deallocated_bytes: DEALLOCATED_BYTES.load(Ordering::Relaxed),
        live_bytes: LIVE_BYTES.load(Ordering::Relaxed),
    }
}

/// Finite corpus of scalar expressions selected for allocation profiling.
/// Names are intended certificate labels, not observed dispatch results. Derived
/// Clone and Copy duplicate only this selector; Real values are constructed separately.
#[derive(Clone, Copy)]
enum Recipe {
    /// The rational 3/2, whose unit basis carries an exact outer rational scale.
    One,
    /// The constant pi.
    Pi,
    /// The product pi*pi.
    PiPow,
    /// The reciprocal 1/pi.
    PiInv,
    /// The product pi*e.
    PiExp,
    /// The quotient e/pi.
    PiInvExp,
    /// The product pi*sqrt(2).
    PiSqrt,
    /// The product pi^2*e.
    ConstProduct,
    /// The positive difference pi-3.
    ConstOffset,
    /// The product pi^2*e*sqrt(2).
    ConstProductSqrt,
    /// The positive square root of two.
    Sqrt,
    /// The exponential exp(2).
    Exp,
    /// The natural logarithm ln(3).
    Ln,
    /// The natural logarithm ln(2*e), mathematically 1+ln(2).
    LnAffine,
    /// The product ln(2)*ln(3).
    LnProduct,
    /// The base-ten logarithm of two.
    Log10,
    /// The base-two logarithm of three.
    Log2,
    /// The sine of pi/5.
    SinPi,
    /// The tangent of pi/5.
    TanPi,
    /// The sine of one radian, used as an opaque computable recipe.
    Irrational,
}

/// The 20 recipes in CSV order, each measured once after its own partial warm-up.
/// Order affects shared-cache state; this list is not an exhaustive Class inventory.
const RECIPES: [Recipe; 20] = [
    Recipe::One,
    Recipe::Pi,
    Recipe::PiPow,
    Recipe::PiInv,
    Recipe::PiExp,
    Recipe::PiInvExp,
    Recipe::PiSqrt,
    Recipe::ConstProduct,
    Recipe::ConstOffset,
    Recipe::ConstProductSqrt,
    Recipe::Sqrt,
    Recipe::Exp,
    Recipe::Ln,
    Recipe::LnAffine,
    Recipe::LnProduct,
    Recipe::Log10,
    Recipe::Log2,
    Recipe::SinPi,
    Recipe::TanPi,
    Recipe::Irrational,
];

/// Map each fixed selector to its CSV label and authored exact scalar expression.
impl Recipe {
    /// Return the fixed CSV label without inspecting or evaluating a Real.
    const fn name(self) -> &'static str {
        match self {
            Self::One => "One",
            Self::Pi => "Pi",
            Self::PiPow => "PiPow",
            Self::PiInv => "PiInv",
            Self::PiExp => "PiExp",
            Self::PiInvExp => "PiInvExp",
            Self::PiSqrt => "PiSqrt",
            Self::ConstProduct => "ConstProduct",
            Self::ConstOffset => "ConstOffset",
            Self::ConstProductSqrt => "ConstProductSqrt",
            Self::Sqrt => "Sqrt",
            Self::Exp => "Exp",
            Self::Ln => "Ln",
            Self::LnAffine => "LnAffine",
            Self::LnProduct => "LnProduct",
            Self::Log10 => "Log10",
            Self::Log2 => "Log2",
            Self::SinPi => "SinPi",
            Self::TanPi => "TanPi",
            Self::Irrational => "Irrational",
        }
    }

    /// Construct the selected finite, nonzero real using exact rational inputs and public
    /// operations. Construction may simplify or populate shared caches; it does not
    /// assert a particular Class tag or force every later evaluation. Panics if an
    /// expected valid domain operation fails; this helper does not accept arbitrary inputs.
    fn real(self) -> Real {
        match self {
            Self::One => Real::new(Rational::fraction(3, 2).unwrap()),
            Self::Pi => Real::pi(),
            Self::PiPow => {
                let pi = Real::pi();
                &pi * &pi
            }
            Self::PiInv => Real::pi().inverse().expect("pi is nonzero"),
            Self::PiExp => Real::pi() * Real::e(),
            Self::PiInvExp => (Real::e() / Real::pi()).expect("pi is nonzero"),
            Self::PiSqrt => Real::pi() * Real::from(2).sqrt().expect("positive radicand"),
            Self::ConstProduct => {
                let pi = Real::pi();
                (&pi * &pi) * Real::e()
            }
            Self::ConstOffset => Real::pi() - Real::from(3),
            Self::ConstProductSqrt => {
                let pi = Real::pi();
                (&pi * &pi) * Real::e() * Real::from(2).sqrt().expect("positive radicand")
            }
            Self::Sqrt => Real::from(2).sqrt().expect("positive radicand"),
            Self::Exp => Real::from(2).exp().expect("finite exponential"),
            Self::Ln => Real::from(3).ln().expect("positive input"),
            Self::LnAffine => (Real::from(2) * Real::e())
                .ln()
                .expect("positive logarithm input"),
            Self::LnProduct => {
                Real::from(2).ln().expect("positive input")
                    * Real::from(3).ln().expect("positive input")
            }
            Self::Log10 => Real::from(2).log10().expect("positive input"),
            Self::Log2 => Real::from(3).log2().expect("positive input"),
            Self::SinPi => Real::new(Rational::fraction(1, 5).unwrap()).sin_pi(),
            Self::TanPi => Real::new(Rational::fraction(1, 5).unwrap())
                .tan_pi()
                .expect("not a tangent pole"),
            Self::Irrational => Real::one().sin(),
        }
    }
}

/// Aggregate allocation changes across all measured lifecycles of one recipe.
/// These process-wide requested-byte metrics do not attribute ownership to a Real.
struct Measurement {
    /// Allocation-event total, including successful reallocations.
    allocations: u64,
    /// Deallocation-event total, including successful reallocations.
    deallocations: u64,
    /// Successful resize total, also included in both event columns.
    reallocations: u64,
    /// Total requested allocation bytes, including full replacement sizes.
    allocated_bytes: u64,
    /// Total released layout bytes, including replaced blocks.
    deallocated_bytes: u64,
    /// Observed peak requested live bytes above the starting total, saturated at zero.
    peak_live_delta_bytes: u64,
    /// Signed final minus initial live bytes; includes shared-cache growth or release.
    retained_bytes: i128,
}

/// Warm construction, an interval at -128, and float conversion, then snapshot and
/// reset the peak. Each iteration constructs a fresh value, queries detailed facts,
/// requires its interval, requests a lossy float and constructs/drops an inverse
/// before dropping the value. No numeric query is made on the returned inverse.
///
/// Warm-up and measurement both require a certified interval and a finite
/// float. A missing result or failed inverse panics before the row can be
/// reported. The float remains approximate. Zero iterations is allowed here
/// (the CLI rejects it). Snapshots include temporary query results but exclude CSV
/// formatting; shared caches can survive every value. No cancellation or total-work
/// limit is installed. Counter subtraction assumes no overflow or concurrent reset.
fn measure(recipe: Recipe, iterations: u64) -> Measurement {
    // Populate shared constants and process-lifetime caches outside the measured
    // window. Each measured value and all of its owned accelerators are dropped.
    let warm = recipe.real();
    black_box(
        warm.certified_rational_interval(-128)
            .expect("warm representative is certifiable"),
    );
    assert!(black_box(warm.to_f64_lossy()).is_some_and(f64::is_finite));
    drop(warm);

    let before = snapshot();
    PEAK_LIVE_BYTES.store(before.live_bytes, Ordering::Relaxed);

    for _ in 0..iterations {
        let value = recipe.real();
        black_box(value.detailed_facts());
        black_box(
            value
                .certified_rational_interval(-128)
                .expect("finite representative is certifiable"),
        );
        assert!(black_box(value.to_f64_lossy()).is_some_and(f64::is_finite));
        black_box(value.inverse_ref().expect("representative is nonzero"));
        drop(value);
    }

    let after = snapshot();
    Measurement {
        allocations: after.allocations - before.allocations,
        deallocations: after.deallocations - before.deallocations,
        reallocations: after.reallocations - before.reallocations,
        allocated_bytes: after.allocated_bytes - before.allocated_bytes,
        deallocated_bytes: after.deallocated_bytes - before.deallocated_bytes,
        peak_live_delta_bytes: PEAK_LIVE_BYTES
            .load(Ordering::Relaxed)
            .saturating_sub(before.live_bytes),
        retained_bytes: i128::from(after.live_bytes) - i128::from(before.live_bytes),
    }
}

/// Parse the first argument as a positive u64 lifecycle count (default 64), ignore
/// later arguments, and emit a header plus one CSV row per recipe. The length check
/// requires 20 recipes but does not verify certificate coverage. Invalid/zero counts,
/// failed expected scalar operations, or stdout write errors panic. Rows preserve
/// corpus order and report totals across iterations, with measurements excluding
/// their own CSV writes.
fn main() {
    let iterations = std::env::args()
        .nth(1)
        .map(|text| text.parse::<u64>().expect("iteration count must be u64"))
        .unwrap_or(64);
    assert!(iterations > 0, "iteration count must be positive");
    assert_eq!(RECIPES.len(), 20, "update every representation profile");

    let stdout = io::stdout();
    let mut output = stdout.lock();
    writeln!(
        output,
        "representation,iterations,allocations,deallocations,reallocations,allocated_bytes,deallocated_bytes,peak_live_delta_bytes,retained_bytes"
    )
    .expect("write profile heading");

    for recipe in RECIPES {
        let result = measure(recipe, iterations);
        writeln!(
            output,
            "{},{},{},{},{},{},{},{},{}",
            recipe.name(),
            iterations,
            result.allocations,
            result.deallocations,
            result.reallocations,
            result.allocated_bytes,
            result.deallocated_bytes,
            result.peak_live_delta_bytes,
            result.retained_bytes,
        )
        .expect("write profile row");
    }
}

/// Check negation before arithmetic can initialize shared comparison values,
/// then isolate the unit difference used by translated tensor controls. Keep
/// this test alone in its executable because allocator counters are process-wide.
/// With fresh nonpooled inputs, a first weak backlink must cost exactly as
/// much as a later one, without first constructing an unrelated zero.
/// Two live reuse-only results must stay distinct until ordinary construction
/// fills the signed slot. With both operands and the result warm, even a
/// temporary limb allocation would make the subtraction vulnerable to refusal.
/// The next translation must survive refusal of both optional cache writes
/// and install a reusable sum on a later attempt.
/// A cold reuse-only negation leaves its opposite slot empty. Once both signs
/// are available, reversing an ellipse axis must reuse the signed integer
/// already constructed for the opposite direction, even on the first negation.
/// Canonical integer checks must work before any shared comparison constant
/// is available. Decimal termination must use no heap storage when the odd
/// part of the denominator fits one word, even after a large binary shift.
/// Alternate display of a canonical fraction must stream to a fixed buffer
/// without heap storage when the numerator and ten times the largest
/// possible remainder fit in 128 bits.
/// For a wider denominator, extra digits must reuse the remainder storage.
/// Refusing a long decimal parser's first cache request must return typed
/// exhaustion before any limb work. Retrying must preserve every digit.
/// Form the unit complement of a half through both scalar layers
/// without allocating an intermediate numerator or owner.
/// A first 1 − 4 must form −3 directly. A reuse-only integer shift must
/// leave an unpublished slot empty and
/// use no allocation when its exact signed result has already been published.
/// The integer mode must handle the first 53 − 1 and 1 − 53 without
/// heap storage while a nested reuse-only calculation stays private.
/// Require large right shifts and fine-grid singleton bounds to use at
/// most the storage of the reduced result, even at the precision limit.
/// Reject an oversized transform before allocating any digits.
/// Compare peak live storage during exact wide cancellation. Finally
/// require all profile recipes to complete warm-up and one measurement
/// without running another test against the process-wide allocator.
#[test]
fn opposite_units_reuse_warm_storage_without_allocating() {
    use hyperreal::TransientArithmetic;

    // A quadratic Bernstein conversion needs 1 − 4 before −3 exists.
    let one = Rational::one();
    let four = Rational::new(4);
    let before = snapshot();
    let negative_three = black_box(&one) - black_box(&four);
    assert_eq!(snapshot().allocations, before.allocations);
    assert_eq!(
        negative_three.storage_identity(),
        Rational::new(-3).storage_identity()
    );

    let value = Rational::new(53);
    let shift = || black_box(&value) - black_box(&one);
    let private =
        TransientArithmetic::ReuseOnly.run(|| TransientArithmetic::InternIntegers.run(shift));
    let before = snapshot();
    let (positive, negative) =
        TransientArithmetic::InternIntegers.run(|| (shift(), black_box(&one) - black_box(&value)));
    assert_eq!(snapshot().allocations, before.allocations);
    assert_eq!(private, positive);
    assert_ne!(private.storage_identity(), positive.storage_identity());
    for (actual, expected) in [(positive, 52), (negative, -52)] {
        assert_eq!(
            actual.storage_identity(),
            Rational::new(expected).storage_identity()
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        let another = Rational::new(49);
        reset();
        let (cold, warm) = with_recording(|| {
            TransientArithmetic::InternIntegers.run(|| (&another - &one, &another - &one))
        });
        let trace = take_trace();
        assert_eq!(
            trace.path_count("rational", "unit-shift", "intern-integer"),
            1
        );
        assert_eq!(
            trace.path_count("rational", "unit-shift", "published-integer"),
            1
        );
        assert_eq!(trace.rational.temporary_rationals, 2);
        assert_eq!(cold.storage_identity(), warm.storage_identity());
        assert_eq!(cold, Rational::new(48));
    }

    let axis = Rational::new(63);
    let opposite = Rational::new(-63);
    let before = snapshot();
    let reversed = -black_box(&axis);
    let restored = -black_box(&opposite);
    assert_eq!(snapshot().allocations, before.allocations);
    assert_eq!(reversed.storage_identity(), opposite.storage_identity());
    assert_eq!(restored.storage_identity(), axis.storage_identity());

    let before = snapshot();
    assert!(black_box(&axis).is_integer());
    assert_eq!(snapshot().allocations, before.allocations);

    let measure_unary = |n, inverse| {
        let value = Rational::new(n);
        let before = snapshot();
        let result = if inverse {
            black_box(value.clone()).inverse().unwrap()
        } else {
            -black_box(&value)
        };
        let after = snapshot();
        if inverse {
            assert_eq!(result, Rational::fraction(1, n as u64).unwrap());
            assert_eq!(
                result.inverse().unwrap().storage_identity(),
                value.storage_identity()
            );
        } else {
            assert_eq!(result, Rational::new(-n));
            assert_eq!((-&result).storage_identity(), value.storage_identity());
        }
        (
            after.allocations - before.allocations,
            after.allocated_bytes - before.allocated_bytes,
        )
    };
    let first = measure_unary(65, false);
    assert_eq!(first, measure_unary(66, false));
    assert_eq!(first, measure_unary(67, true));

    let zero = Rational::zero();
    let real = Real::from(axis.clone());
    let before = snapshot();
    assert!(axis.checked_exact_integer_quotient(&zero).is_none());
    assert!(real.detailed_facts().rational.exact_integer);
    assert!(!real.prefer_fraction());
    assert_eq!(snapshot().allocations, before.allocations);

    for (odd, repeats) in [(1, false), (5_u64.pow(27), false), (u64::MAX, true)] {
        for shift in [0_u32, 63, 64, 4096] {
            let denominator = num::BigUint::from(odd) << shift;
            let value = Rational::from_bigint_fraction((-1).into(), denominator).unwrap();
            let before = snapshot();
            assert_eq!(black_box(&value).prefer_fraction(), repeats);
            assert_eq!(snapshot().allocations, before.allocations);
        }
    }

    let mut output = [0_u8; 1100];
    let limit = u128::MAX / 10;
    for (value, expected) in [
        (
            Rational::fraction(1, 7).unwrap(),
            "0.14285714285714285714285714285714",
        ),
        (Rational::fraction(-13, 8).unwrap(), "-1.625"),
        (
            Rational::from_bigint_fraction(limit.into(), (limit + 1).into()).unwrap(),
            "0.99999999999999999999999999999999",
        ),
        (
            Rational::fraction(1, u64::MAX).unwrap(),
            "0.00000000000000000005421010862427",
        ),
        (
            Rational::from_bigint_fraction(u128::MAX.into(), 2_u8.into()).unwrap(),
            "170141183460469231731687303715884105727.5",
        ),
    ] {
        let mut sink = &mut output[..];
        let before = snapshot();
        write!(sink, "{:#.32}", black_box(&value)).unwrap();
        assert_eq!(snapshot().allocations, before.allocations);
        let remaining = sink.len();
        assert_eq!(&output[..output.len() - remaining], expected.as_bytes());
    }

    // All digits are nine up to the first power of ten larger than the
    // denominator. Each scaled remainder needs the same extra limb.
    let denominator = (num::BigUint::from(1_u8) << 4096_u32) - 1_u8;
    let wide = Rational::from_bigint_fraction((&denominator - 1_u8).into(), denominator).unwrap();
    let mut display_cost = |digits| {
        let mut sink = &mut output[..];
        let before = snapshot();
        write!(sink, "{wide:#.digits$}").unwrap();
        let after = snapshot();
        let remaining = sink.len();
        assert_eq!(output.len() - remaining, digits + 2);
        assert_eq!(&output[..2], b"0.");
        assert!(output[2..digits + 2].iter().all(|&byte| byte == b'9'));
        (
            after.allocations - before.allocations,
            after.allocated_bytes - before.allocated_bytes,
        )
    };
    assert_eq!(display_cost(1), display_cost(1000));

    let digits = format!("1{}1", "0".repeat(8190));
    let expected = Rational::from_bigint((num::BigUint::from(10_u8).pow(8191) + 1_u8).into());
    for text in [
        digits.clone(),
        format!("{digits}/1"),
        format!("{digits}.0"),
        format!("{digits}e0"),
    ] {
        REFUSALS.store(1, Ordering::Relaxed);
        let result = black_box(&text).parse::<Rational>();
        let refused = REFUSALS.swap(0, Ordering::Relaxed) - 1;
        assert_eq!(refused, 1);
        assert_eq!(result, Err(hyperreal::Problem::Exhausted));
        assert_eq!(text.parse::<Rational>().unwrap(), expected);
    }
    // Real retries a scientific significand on exhaustion. Deny both
    // table requests, then verify that a later attempt exposes exact parts.
    for (text, attempts) in [(digits.clone(), 1), (format!("{digits}e0"), 2)] {
        REFUSALS.store(1, Ordering::Relaxed);
        let result = black_box(&text).parse::<Real>();
        let refused = REFUSALS.swap(0, Ordering::Relaxed) - 1;
        assert_eq!(refused, attempts);
        assert_eq!(result.err(), Some(hyperreal::Problem::Exhausted));
        assert_eq!(
            text.parse::<Real>().unwrap().exact_rational_ref(),
            Some(&expected)
        );
    }
    for (text, problem) in [
        (format!("{digits}_"), hyperreal::Problem::BadInteger),
        (format!("{digits}_/1"), hyperreal::Problem::BadFraction),
        (format!("{digits}_.0"), hyperreal::Problem::BadDecimal),
        (format!("{digits}_e0"), hyperreal::Problem::BadDecimal),
    ] {
        REFUSALS.store(1, Ordering::Relaxed);
        let result = black_box(&text).parse::<Rational>();
        let refused = REFUSALS.swap(0, Ordering::Relaxed) - 1;
        assert_eq!(refused, 0);
        assert_eq!(result, Err(problem));
    }

    for sign in [1, -1] {
        let left = Rational::new(sign);
        let right = Rational::new(-sign);
        let subtract = || black_box(&left) - black_box(&right);
        let first = TransientArithmetic::ReuseOnly.run(subtract);
        let second = TransientArithmetic::ReuseOnly.run(subtract);
        assert_ne!(first.storage_identity(), second.storage_identity());
        let expected = Rational::new(2 * sign);
        assert_eq!(first, expected);
        assert_eq!(second, expected);

        let before = snapshot();
        let ordinary = subtract();
        let transient = TransientArithmetic::ReuseOnly.run(subtract);
        let after = snapshot();
        assert_eq!(after.allocations, before.allocations);
        for result in [ordinary, transient] {
            assert_eq!(result.storage_identity(), expected.storage_identity());
            assert_eq!(result, expected);
        }
    }

    let minus_two = Rational::new(-2);
    let before = snapshot();
    let forward = black_box(&minus_two) + black_box(&one);
    let reverse = black_box(&one) + black_box(&minus_two);
    assert_eq!(snapshot().allocations, before.allocations);
    for result in [forward, reverse] {
        assert_eq!(
            result.storage_identity(),
            Rational::new(-1).storage_identity()
        );
    }

    let start = Rational::new(-1);
    let end = Rational::one();
    let direction = &end - &start;
    let translate = || black_box(&start) + black_box(&direction);
    assert_eq!(translate(), end);
    REFUSALS.store(1, Ordering::Relaxed);
    let translated = translate();
    let refused = REFUSALS.swap(0, Ordering::Relaxed) - 1;
    assert_eq!(translated, end);
    assert_eq!(refused, 2);
    let before = snapshot();
    assert_eq!(translate(), end);
    assert_eq!(snapshot().allocations - before.allocations, 1);
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        reset();
        let repeated = with_recording(translate);
        let trace = take_trace();
        assert_eq!(repeated, end);
        assert_eq!(trace.path_count("rational", "linear", "retained-sum"), 1);
        assert_eq!(trace.operation_count("rational", "add"), 0);
    }

    // Leave the negative endpoint unpublished for the independent
    // negation test below. A cold predecessor must stay private.
    let one = Rational::one();
    let negative = Rational::new(-63);
    let cold = &negative - &one;
    let second_cold = TransientArithmetic::ReuseOnly.run(|| &negative - &one);
    assert_ne!(cold.storage_identity(), second_cold.storage_identity());

    let axis = Rational::new(64);
    let (first, second) = TransientArithmetic::ReuseOnly.run(|| (-&axis, -&axis));
    let before = snapshot();
    let ordinary = -black_box(&axis);
    assert_eq!(snapshot().allocations, before.allocations);
    let opposite = Rational::new(-64);
    assert_eq!(ordinary.storage_identity(), opposite.storage_identity());
    assert_eq!(cold, opposite);
    assert_eq!(second_cold, opposite);
    assert_ne!(cold.storage_identity(), opposite.storage_identity());
    assert_ne!(first.storage_identity(), second.storage_identity());
    for result in [first, second] {
        assert_eq!(result, opposite);
        assert_ne!(result.storage_identity(), opposite.storage_identity());
    }

    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        let ratio = Rational::new(13) / Rational::new(17);
        reset();
        let opposite = with_recording(|| -&ratio);
        let trace = take_trace();
        assert_eq!(trace.path_count("rational", "neg", "inline-miss"), 1);
        assert_eq!(trace.operation_count("rational", "neg"), 1);
        assert_eq!(trace.rational.temporary_rationals, 1);
        let repeated = with_recording(|| TransientArithmetic::ReuseOnly.run(|| -&ratio));
        let trace = take_trace();
        assert_eq!(trace.path_count("rational", "neg", "pooled-fraction"), 1);
        assert_eq!(trace.operation_count("rational", "neg"), 1);
        assert_eq!(trace.rational.temporary_rationals, 0);
        assert_eq!(opposite, Rational::fraction(-13, 17).unwrap());
        assert_eq!(opposite.storage_identity(), repeated.storage_identity());
    }

    for magnitude in 2..=64 {
        let positive = Rational::new(magnitude);
        let negative = Rational::new(-magnitude);
        for (axis, opposite) in [(&positive, &negative), (&negative, &positive)] {
            let before = snapshot();
            let borrowed = -black_box(axis);
            let shared = -black_box(axis.clone());
            let transient = TransientArithmetic::ReuseOnly.run(|| -black_box(axis));
            assert_eq!(snapshot().allocations, before.allocations);
            for result in [borrowed, shared, transient] {
                assert_eq!(result, *opposite);
                assert_eq!(result.storage_identity(), opposite.storage_identity());
            }
        }
    }

    let one = Rational::one();
    let half = Rational::fraction(1, 2).unwrap();
    let unit = Real::new(one.clone());
    let midpoint = Real::new(half.clone());
    let before = snapshot();
    let ordinary = black_box(&one) - black_box(&half);
    let transient = TransientArithmetic::ReuseOnly.run(|| black_box(&one) - black_box(&half));
    let scalar = black_box(&unit) - black_box(&midpoint);
    assert_eq!(snapshot().allocations, before.allocations);
    for result in [&ordinary, &transient, scalar.exact_rational_ref().unwrap()] {
        assert_eq!(result, &half);
        assert_eq!(result.storage_identity(), half.storage_identity());
    }

    // Cover the translations in inverse homogeneous interpolation
    // and interval subtraction, including the signed pool endpoints.
    for n in [-63, -2, 3, 65] {
        let source = Rational::new(n);
        let scalar = Real::new(source.clone());
        let expected = Rational::new(n - 1);
        let opposite = Rational::new(1 - n);
        let before = snapshot();
        let (forward, reversed, shifted, reflected) = TransientArithmetic::ReuseOnly.run(|| {
            (
                black_box(&source) - black_box(&one),
                black_box(&one) - black_box(&source),
                black_box(&scalar) - black_box(&unit),
                black_box(&unit) - black_box(&scalar),
            )
        });
        assert_eq!(snapshot().allocations, before.allocations);
        for (result, exact) in [
            (&forward, &expected),
            (&reversed, &opposite),
            (shifted.exact_rational_ref().unwrap(), &expected),
            (reflected.exact_rational_ref().unwrap(), &opposite),
        ] {
            assert_eq!(result, exact);
            assert_eq!(result.storage_identity(), exact.storage_identity());
        }
    }

    wide_product_storage();
    binary_grid_storage();
    transform_capacity_storage();
    for recipe in RECIPES {
        black_box(measure(recipe, 1));
    }
}

/// Compare two lengths whose unsigned subtotals need the same number
/// of limbs. Each side sums copies of (2^63 − 1)^4, with identical
/// product denominators. The input iterator stores no table. The long
/// walk must release its scratch and fit the short walk's peak despite
/// using sixteen times as many live products.
#[cfg(test)]
fn wide_product_storage() {
    let one = Rational::one();
    let wide = Rational::new(i64::MAX).powi(4.into()).unwrap();
    let peak = |pairs: usize| {
        let terms = (0..2 * pairs).map(|i| (i < pairs, [&wide, &one]));
        let base = snapshot().live_bytes;
        PEAK_LIVE_BYTES.store(base, Ordering::Relaxed);
        let sign = Rational::signed_product_sum2_ordering_iter(black_box(terms));
        let peak = PEAK_LIVE_BYTES.load(Ordering::Relaxed) - base;
        assert_eq!(sign, std::cmp::Ordering::Equal);
        assert_eq!(snapshot().live_bytes, base);
        peak
    };
    let short = peak(128);
    let long = peak(2048);
    assert!(
        long <= short,
        "wide cancellation grew from {short} to {long} bytes"
    );
}

/// Large negative shifts and fine grids need no shift-sized storage when
/// the integer vanishes and a deferred line coordinate is already on the
/// grid. Measure a modest shift first so a regression fails before the
/// full i32 boundary. Run inside the sole allocator-sensitive test.
#[cfg(test)]
fn binary_grid_storage() {
    for sign in [1, -1] {
        let x = f64::from(sign) * 6.0;
        let line = hyperreal::ExactDyadicLine2::from_f64([0., 0.], [x, 6.]).unwrap();
        let (_, [coordinate, _]) = line.intersection_point_f64([0., 1.5], [x, 1.5]).unwrap();
        let raw = coordinate.exact_rational_ref().unwrap();
        let width = raw.reduction_input_bits();
        assert!(width > 0);
        let base = snapshot();
        let expected = Rational::from_bigint_fraction((sign * 3).into(), 2_u8.into()).unwrap();
        let endpoint_bytes = snapshot().allocated_bytes - base.allocated_bytes;
        for precision in [-(1 << 20), i32::MIN] {
            let before = snapshot();
            let integer = black_box(raw).shifted_big_integer(black_box(precision));
            let middle = snapshot();
            let bounds = black_box(&coordinate)
                .certified_dyadic_interval(black_box(precision))
                .unwrap();
            let after = snapshot();
            assert_eq!(integer, num::BigInt::ZERO);
            assert_eq!(bounds, [expected.clone(), expected.clone()]);
            assert_eq!(raw.reduction_input_bits(), width);
            let shift_bytes = middle.allocated_bytes - before.allocated_bytes;
            let grid_bytes = after.allocated_bytes - middle.allocated_bytes;
            assert_eq!(shift_bytes, 0, "precision {precision}");
            assert!(
                grid_bytes <= endpoint_bytes,
                "{grid_bytes} bytes at {precision}"
            );
            assert_eq!(bounds[0].storage_identity(), bounds[1].storage_identity());
            assert_eq!(bounds[0].reduction_input_bits(), 0);
        }
    }
}

/// The first bit past 2^23 full digits exceeds the common transform
/// length even when multiplying by one. Require refusal before any
/// allocation, the zero shortcut in both orders and an exact retry.
#[cfg(test)]
fn transform_capacity_storage() {
    use hyperreal::Problem;
    use num::BigUint;
    let one = BigUint::from(1_u8);
    let large = &one << (15_usize << 23);
    let multiply = Rational::multiply_magnitudes_ntt_candidate;
    let before = snapshot();
    let refused = multiply(black_box(&large), black_box(&one));
    let after = snapshot();
    assert_eq!(refused, Err(Problem::Exhausted));
    assert_eq!(after.allocated_bytes, before.allocated_bytes);
    for (left, right) in [(&large, &BigUint::ZERO), (&BigUint::ZERO, &large)] {
        assert_eq!(multiply(left, right), Ok(BigUint::ZERO));
    }
    assert_eq!(multiply(&one, &one), Ok(one.clone()));
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        reset();
        let refused = with_recording(|| multiply(&one, &large));
        assert_eq!(refused, Err(Problem::Exhausted));
        assert_eq!(
            take_trace().path_count(
                "rational_algorithm",
                "multiplication-candidate",
                "rust-native-ntt-crt"
            ),
            1
        );
    }
}
