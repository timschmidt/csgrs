//! Refuse Rust allocations only in the calling thread of this integration
//! binary. The external scalar implementation allocates independently.

use exactcore_hyper_comparison::{empty_circle_triples, polynomial_root_interval_projections};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    /// Number of successful allocations allowed before returning one null
    /// pointer. None disables injection, including during error reporting.
    static ALLOW: Cell<Option<usize>> = const { Cell::new(None) };
}

/// Route all ordinary allocations to System.
struct DenyOnce;

// SAFETY: Every successful allocation and all deallocations use System with
// the original layout. The flag has no destructor and requires no storage
// from this allocator. A denied request acquires no memory.
unsafe impl GlobalAlloc for DenyOnce {
    /// Disarm on refusal. Thread teardown always permits allocation.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ALLOW
            .try_with(|remaining| {
                let Some(n) = remaining.get() else {
                    return false;
                };
                remaining.set(n.checked_sub(1));
                n == 0
            })
            .unwrap_or(false)
        {
            return std::ptr::null_mut();
        }
        unsafe { System.alloc(layout) }
    }

    /// Free only storage obtained through the underlying allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// Keep the failure injection local to this executable.
#[global_allocator]
static ALLOCATOR: DenyOnce = DenyOnce;

/// Collinear sites have no output. The adapter can borrow their original
/// coordinates without allocating a flattened copy or space for triples.
#[test]
fn no_rust_allocation_for_empty_output() {
    let points = std::array::from_fn::<_, 18, _>(|i| [i as i64, 5]);
    ALLOW.set(Some(0));
    let result = empty_circle_triples(&points);
    assert_eq!(ALLOW.replace(None), Some(0));
    assert!(result.unwrap().is_empty());
}

/// Eight distinct points on x²+y²=25 admit all 56 triples. Refusing
/// the single result reservation must discard the complete native list.
/// Permit exactly one allocation on retry, with no spare capacity.
#[test]
fn refusal_is_atomic_and_retry_keeps_every_tie() {
    let points = [
        [5, 0],
        [3, 4],
        [0, 5],
        [-3, 4],
        [-5, 0],
        [-3, -4],
        [0, -5],
        [3, -4],
    ];
    ALLOW.set(Some(0));
    let result = empty_circle_triples(&points);
    assert_eq!(ALLOW.replace(None), None, "probe missed allocation");
    let error = result.unwrap_err();
    assert_eq!(error.operation, "empty_circle_triples");
    assert_eq!(error.status, -3);

    ALLOW.set(Some(1));
    let retry = empty_circle_triples(&points);
    assert_eq!(ALLOW.replace(None), Some(0), "expected one allocation");
    let result = retry.unwrap();
    assert_eq!(result.capacity(), result.len());
    let mut triples = result.iter();
    for i in 0..8 {
        for j in i + 1..8 {
            for k in j + 1..8 {
                assert_eq!(triples.next(), Some(&[i, j, k]));
            }
        }
    }
    assert_eq!(triples.next(), None);
}

/// Empty projections need no Rust storage. A failed cubic reservation
/// returns a status. One allocation on retry holds every projected pair.
#[test]
fn root_pairs_reserve_only_for_real_roots() {
    ALLOW.set(Some(0));
    let empty = polynomial_root_interval_projections(&[1, 0, 1]);
    assert_eq!(ALLOW.replace(None), Some(0));
    assert!(empty.unwrap().is_empty());

    let cubic = [-6, 11, -6, 1];
    ALLOW.set(Some(0));
    let failure = polynomial_root_interval_projections(&cubic);
    assert_eq!(ALLOW.replace(None), None);
    let error = failure.unwrap_err();
    assert_eq!(error.operation, "polynomial_root_interval_projections");
    assert_eq!(error.status, -3);

    ALLOW.set(Some(1));
    let retry = polynomial_root_interval_projections(&cubic);
    assert_eq!(ALLOW.replace(None), Some(0));
    assert_eq!(
        retry.unwrap(),
        [[0.0, 1.625], [1.625, 2.4375], [2.4375, 3.25]]
    );

    let one = polynomial_root_interval_projections(&[-2, 0, 0, 1]).unwrap();
    assert_eq!(one.len(), 1);
    assert_eq!(one.capacity(), 1);
}

/// Run the native allocation regression as a separate executable so
/// overriding C++ allocation cannot affect the test harness or profiler.
#[test]
fn native_allocation_refusal_and_retry() {
    use std::path::Path;
    use std::process::Command;

    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = Path::new(env!("OUT_DIR"));
    let binary = out.join(format!("native-allocations-{}", std::process::id()));
    let compiled = Command::new(std::env::var_os("CXX").unwrap_or_else(|| "g++".into()))
        .args(["-std=c++11", "-I"])
        .arg(root.join("cpp"))
        .arg(root.join("tests/native_allocations.cpp"))
        .arg(out.join("libexactcore_oracle.a"))
        .args(["-lmpfr", "-lgmp", "-o"])
        .arg(&binary)
        .status()
        .unwrap();
    assert!(compiled.success());
    let run = Command::new(&binary).status();
    std::fs::remove_file(binary).unwrap();
    assert!(run.unwrap().success());
}

/// Refuse each Rust allocation in turn. No refusal may commit a partial
/// result. Permit exactly the expected reservations on retry.
fn check_reservations<T: std::fmt::Debug + PartialEq>(
    name: &'static str,
    allocations: usize,
    query: impl Fn() -> Result<T, exactcore_hyper_comparison::OracleError>,
    expected: T,
) {
    for n in 0..allocations {
        ALLOW.set(Some(n));
        let failure = query();
        assert_eq!(ALLOW.replace(None), None, "{name} allocation {n}");
        let error = failure.unwrap_err();
        assert_eq!(error.operation, name);
        assert_eq!(error.status, -5);
    }
    ALLOW.set(Some(allocations));
    let result = query();
    assert_eq!(ALLOW.replace(None), Some(0), "{name} allocation count");
    assert_eq!(result.unwrap(), expected);
}

/// Cover queries with zero, one, two and four textual inputs and both
/// result shapes. The fraction and complex queries used to allocate
/// two 64 KiB buffers and copy each component a second time.
#[test]
fn input_and_output_refusals_are_recoverable() {
    use exactcore_hyper_comparison::{
        complex, polynomial_eval,
        rational::{self, Binary, Unary},
        real,
    };
    check_reservations(
        "expr_unary_projection",
        1,
        || real::unary_projection(real::Unary::Absolute, "-2"),
        2.,
    );
    check_reservations(
        "expr_binary_projection",
        2,
        || real::binary_projection(real::Binary::Add, "2", "3"),
        5.,
    );
    check_reservations(
        "expr_power_projection",
        1,
        || real::power_projection("2", 3),
        8.,
    );
    check_reservations(
        "expr_sign_unary",
        1,
        || real::sign(real::Unary::Negate, "2"),
        hyperreal::RealSign::Negative,
    );
    check_reservations(
        "expr_round",
        2,
        || real::round(real::Rounding::Ceil, "7/3"),
        "3".into(),
    );
    check_reservations(
        "polynomial_eval",
        1,
        || polynomial_eval(&[3, 2], 1),
        "5".into(),
    );
    check_reservations(
        "rational_parts",
        3,
        || rational::parts("7/13"),
        ("7".into(), "13".into()),
    );
    check_reservations(
        "rational_compare",
        2,
        || rational::compare("1", "2"),
        std::cmp::Ordering::Less,
    );
    check_reservations(
        "rational_binary",
        3,
        || rational::binary(Binary::Divide, "-2", "3"),
        "-2/3".into(),
    );
    check_reservations(
        "rational_unary",
        2,
        || rational::unary(Unary::Reciprocal, "-2/3"),
        "-3/2".into(),
    );
    check_reservations(
        "complex_binary",
        6,
        || complex::binary(complex::Binary::Add, ("1", "2"), ("3", "4")),
        ("4".into(), "6".into()),
    );
    check_reservations(
        "complex_norm_squared",
        3,
        || complex::norm_squared(("3", "-4")),
        "25".into(),
    );
}

/// Each nonempty array projection needs one fallible Rust allocation.
/// Rejecting it must publish neither a partial array nor a scalar alone.
#[test]
fn linear_projection_refusal_and_retry() {
    use exactcore_hyper_comparison::linear::{
        BareissInverseProjection, InverseCheck, MatrixBinary, VectorBinary,
        bareiss_inverse_projection, matrix_binary_projection, matrix_transpose_projection,
        vector_binary_projection,
    };
    let a = [1, 2, 3, 4];
    check_reservations(
        "vector_binary_projection",
        1,
        || vector_binary_projection(VectorBinary::Add, &a, &a),
        vec![2., 4., 6., 8.],
    );
    check_reservations(
        "matrix_binary_projection",
        1,
        || matrix_binary_projection(MatrixBinary::Multiply, &a, &a),
        vec![7., 10., 15., 22.],
    );
    check_reservations(
        "matrix_transpose_projection",
        1,
        || matrix_transpose_projection(&a),
        vec![1., 3., 2., 4.],
    );
    check_reservations(
        "bareiss_inverse_projection",
        1,
        || bareiss_inverse_projection(&a),
        BareissInverseProjection {
            reported_determinant: -2.,
            inverse_check: InverseCheck::Verified,
            output_block: vec![4., -2., -3., 1.],
        },
    );
    check_reservations(
        "matrix_transpose_projection",
        0,
        || matrix_transpose_projection(&[]),
        Vec::new(),
    );
}
