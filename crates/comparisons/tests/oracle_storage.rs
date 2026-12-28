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
