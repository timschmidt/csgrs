//! Public pool lifetimes across rejected indices, destructor unwinding and reuse.
use std::{
    cell::Cell,
    panic::{AssertUnwindSafe, catch_unwind},
};
use voxelis_memory::{PoolAllocator, PoolAllocatorLite};

/// The external free-index pool tracks issued and retired slots across bitmap words.
#[test]
fn checked_external_reuse_across_word_boundaries() {
    let mut pool = PoolAllocatorLite::new(66);
    for i in 0..65 {
        assert_eq!(pool.allocate(i, None), i);
    }
    for i in [0, 63, 64] {
        pool.deallocate(i);
        assert!(catch_unwind(AssertUnwindSafe(|| pool.get(i))).is_err());
        assert!(
            catch_unwind(AssertUnwindSafe(|| {
                *pool.get_mut(i) = 7;
            }))
            .is_err()
        );
        assert!(catch_unwind(AssertUnwindSafe(|| pool.deallocate(i))).is_err());
    }
    for invalid in [1, 65, u32::MAX] {
        assert!(catch_unwind(AssertUnwindSafe(|| pool.allocate(42, Some(invalid)))).is_err());
    }
    for i in [65, u32::MAX] {
        assert!(catch_unwind(AssertUnwindSafe(|| pool.get(i))).is_err());
        assert!(catch_unwind(AssertUnwindSafe(|| pool.deallocate(i))).is_err());
    }
    for i in [63, 0, 64] {
        assert_eq!(pool.allocate(100 + i, Some(i)), i);
    }
    assert_eq!(pool.allocate(65, None), 65);
    for i in 0..66 {
        let expected = if matches!(i, 0 | 63 | 64) { 100 + i } else { i };
        assert_eq!(*pool.get(i), expected);
    }
}

/// A managed pool rejects invalid accesses and reuses aligned, odd-sized values in LIFO order.
#[test]
fn checked_managed_reuse_preserves_neighbors() {
    let mut pool = PoolAllocator::new(4);
    for i in 0_u8..3 {
        assert_eq!(pool.allocate([i; size_of::<usize>() + 1]), u32::from(i));
    }
    pool.deallocate(1);
    for i in [1, 3, u32::MAX] {
        assert!(catch_unwind(AssertUnwindSafe(|| pool.get(i))).is_err());
        assert!(
            catch_unwind(AssertUnwindSafe(|| {
                pool.get_mut(i)[0] = 7;
            }))
            .is_err()
        );
        assert!(catch_unwind(AssertUnwindSafe(|| pool.deallocate(i))).is_err());
    }
    pool.deallocate(0);
    assert_eq!(pool.allocate([11; size_of::<usize>() + 1]), 0);
    assert_eq!(pool.allocate([12; size_of::<usize>() + 1]), 1);
    assert_eq!(*pool.get(2), [2; size_of::<usize>() + 1]);
}

/// Records destructor calls and optionally unwinds after recording the call.
struct CountDrop<'a> {
    /// Count shared by the fixtures in one pool.
    count: &'a Cell<usize>,
    /// Whether this destructor simulates a failing client cleanup.
    panic_on_drop: bool,
}

impl Drop for CountDrop<'_> {
    /// Increment once per owned instance, including a rejected input value.
    fn drop(&mut self) {
        self.count.set(self.count.get() + 1);
        assert!(!self.panic_on_drop, "test destructor");
    }
}

/// Retire before invoking user code. Rejected owned inputs are still dropped,
/// and the historical pool-drop contract leaves a remaining live value alone.
#[test]
fn destructor_panic_and_full_pool_preserve_ownership() {
    for managed in [false, true] {
        let count = Cell::new(0);
        let value = |panic_on_drop| CountDrop {
            count: &count,
            panic_on_drop,
        };
        if managed {
            let mut pool = PoolAllocator::new(1);
            let i = pool.allocate(value(true));
            assert!(catch_unwind(AssertUnwindSafe(|| pool.allocate(value(false)))).is_err());
            assert_eq!(count.get(), 1);
            assert!(catch_unwind(AssertUnwindSafe(|| pool.deallocate(i))).is_err());
            assert_eq!(pool.allocate(value(false)), i);
        } else {
            let mut pool = PoolAllocatorLite::new(1);
            let i = pool.allocate(value(true), None);
            assert!(catch_unwind(AssertUnwindSafe(|| pool.allocate(value(false), None))).is_err());
            assert_eq!(count.get(), 1);
            assert!(catch_unwind(AssertUnwindSafe(|| pool.deallocate(i))).is_err());
            assert_eq!(pool.allocate(value(false), Some(i)), i);
        }
        assert_eq!(count.get(), 2);
    }
}

/// Zero-sized slots have distinct logical lifetimes and satisfy the type's alignment.
#[test]
fn zero_sized_slots_remain_distinct() {
    /// Over-aligned marker with no payload bytes.
    #[repr(align(64))]
    struct Marker;
    let mut pool = PoolAllocatorLite::new(2);
    let a = pool.allocate(Marker, None);
    let b = pool.allocate(Marker, None);
    assert_ne!(a, b);
    assert_eq!((pool.get(a) as *const Marker as usize) % 64, 0);
    pool.deallocate(a);
    assert!(catch_unwind(AssertUnwindSafe(|| pool.get(a))).is_err());
    let _live = pool.get(b);
    assert_eq!(pool.allocate(Marker, Some(a)), a);
    #[cfg(feature = "memory_stats")]
    assert_eq!(pool.stats().memory_budget, 0);
}

/// Public statistics separate unused capacity, live values and retired slots.
#[cfg(feature = "memory_stats")]
#[test]
fn stats_follow_managed_reuse() {
    let mut pool = PoolAllocator::<[u8; 9]>::new(3);
    assert_eq!(
        pool.stats().memory_budget,
        3 * PoolAllocator::<[u8; 9]>::block_size()
    );
    assert_eq!(
        (pool.stats().allocated_blocks, pool.stats().free_blocks),
        (0, 0)
    );
    let i = pool.allocate([1; 9]);
    pool.deallocate(i);
    assert_eq!(
        (pool.stats().allocated_blocks, pool.stats().free_blocks),
        (0, 1)
    );
    assert_eq!(pool.allocate([2; 9]), i);
    assert_eq!(
        (pool.stats().allocated_blocks, pool.stats().free_blocks),
        (1, 0)
    );
}
