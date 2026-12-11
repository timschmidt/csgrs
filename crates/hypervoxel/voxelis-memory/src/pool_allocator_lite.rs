//! Fixed-capacity value storage with caller-selected reuse order.

use std::mem::MaybeUninit;

#[cfg(feature = "memory_stats")]
use super::AllocatorStats;

/// Fixed-capacity pool whose caller selects the next recycled index.
/// Passing `None` to [`Self::allocate`] issues a new index. Passing
/// `Some(index)` reuses a previously deallocated slot. Each live slot can
/// be borrowed or deallocated. After reuse, its index identifies the new value.
///
/// Explicit deallocation runs the value's destructor. Dropping the pool
/// releases its storage without running destructors for remaining live values.
/// Zero-sized values have logical indices and need no payload allocation.
pub struct PoolAllocatorLite<T> {
    /// Stable storage reserved at construction. Length counts indices ever issued.
    slots: Vec<MaybeUninit<T>>,
    /// One set bit per currently deallocated index. Grows on demand up to
    /// the highest word containing a retired slot and stays empty for dense columns.
    vacant: Vec<u64>,
    /// Logical capacity, including for zero-sized elements.
    capacity: usize,
    #[cfg(feature = "memory_stats")]
    /// Current live/free counts and the reserved payload layout.
    stats: AllocatorStats,
}

impl<T> PoolAllocatorLite<T> {
    /// Payload bytes per slot, zero for a zero-sized type.
    #[inline(always)]
    pub const fn block_size() -> usize {
        size_of::<T>()
    }

    /// Alignment of each stored value.
    #[inline(always)]
    pub const fn align() -> usize {
        align_of::<T>()
    }

    /// Reserve payload storage for `1..u32::MAX` slots. Zero capacity,
    /// an excessive slot count or an unrepresentable layout panics. A host
    /// allocation failure follows the standard vector allocation policy.
    pub fn new(capacity: usize) -> Self {
        assert!(capacity > 0, "Capacity must be greater than 0");
        assert!(
            capacity < u32::MAX as usize,
            "Capacity must be less than u32::MAX"
        );

        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("PoolAllocatorLite::new");

        Self {
            slots: Vec::with_capacity(capacity),
            vacant: Vec::new(),
            capacity,
            #[cfg(feature = "memory_stats")]
            stats: AllocatorStats {
                block_size: Self::block_size(),
                block_align: Self::align(),
                memory_budget: capacity * Self::block_size(),
                ..Default::default()
            },
        }
    }

    /// Return the bit for a logical index within its 64-slot vacancy word.
    fn bit(index: usize) -> u64 {
        1 << (index % 64)
    }

    /// Test whether a previously issued index is available for reuse.
    fn is_vacant(&self, index: usize) -> bool {
        self.vacant
            .get(index / 64)
            .is_some_and(|word| word & Self::bit(index) != 0)
    }

    /// Borrow the current occupant. A never-issued or vacant index panics.
    #[inline(always)]
    pub fn get(&self, index: u32) -> &T {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("PoolAllocatorLite::get");

        let index = index as usize;
        assert!(!self.is_vacant(index), "Vacant slot");
        // SAFETY: indexing checks issuance, and every issued, nonvacant slot holds a T.
        unsafe { self.slots[index].assume_init_ref() }
    }

    /// Mutably borrow the current occupant. A never-issued or vacant index panics.
    #[inline(always)]
    pub fn get_mut(&mut self, index: u32) -> &mut T {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("PoolAllocatorLite::get_mut");

        let index = index as usize;
        assert!(!self.is_vacant(index), "Vacant slot");
        // SAFETY: issuance and occupancy establish initialization; the pool is exclusively borrowed.
        unsafe { self.slots[index].assume_init_mut() }
    }

    /// Store a value at the next fresh index or at the supplied vacant index.
    /// Exhaustion and invalid reuse panic before changing the pool.
    pub fn allocate(&mut self, value: T, next_free: Option<u32>) -> u32 {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("PoolAllocatorLite::allocate");

        self.insert_with(next_free, || value)
    }

    /// Validate the destination before transferring ownership into its storage
    /// representation. A rejected insertion still drops the caller's input.
    pub(super) fn insert_with(&mut self, next_free: Option<u32>, make: impl FnOnce() -> T) -> u32 {
        let index = if let Some(index) = next_free {
            let i = index as usize;
            assert!(
                self.is_vacant(i),
                "Reuse requires a previously deallocated slot"
            );
            self.slots[i].write(make());
            self.vacant[i / 64] &= !Self::bit(i);
            #[cfg(feature = "memory_stats")]
            {
                self.stats.free_blocks -= 1;
            }
            index
        } else {
            let index = self.slots.len();
            assert!(index < self.capacity, "Out of memory");
            self.slots.push(MaybeUninit::new(make()));
            index as u32
        };
        #[cfg(feature = "memory_stats")]
        {
            self.stats.allocated_blocks += 1;
        }
        index
    }

    /// Mark one live slot vacant and move out its value. Completing the state
    /// transition first keeps the slot reusable if the value's destructor panics.
    pub(super) fn take(&mut self, index: u32) -> T {
        let index = index as usize;
        assert!(index < self.slots.len(), "Unissued slot");
        assert!(!self.is_vacant(index), "Double free detected");
        let word = index / 64;
        if word >= self.vacant.len() {
            self.vacant.resize(word + 1, 0);
        }
        self.vacant[word] |= Self::bit(index);
        #[cfg(feature = "memory_stats")]
        {
            self.stats.allocated_blocks -= 1;
            self.stats.free_blocks += 1;
        }
        // SAFETY: the slot held a live T on entry and is now inaccessible through get/get_mut.
        unsafe { self.slots[index].assume_init_read() }
    }

    /// Borrow vacant backing storage for the managed pool's intrusive free-list link.
    pub(super) fn vacant_storage(&mut self, index: u32) -> &mut MaybeUninit<T> {
        let i = index as usize;
        assert!(self.is_vacant(i), "Expected a vacant slot");
        &mut self.slots[i]
    }

    /// Drop a live value and make its index available to a future explicit reuse.
    /// A never-issued or already vacant index panics.
    pub fn deallocate(&mut self, index: u32) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("PoolAllocatorLite::deallocate");

        drop(self.take(index));
    }

    /// Borrow the current counters and reserved payload layout.
    #[cfg(feature = "memory_stats")]
    pub fn stats(&self) -> &AllocatorStats {
        &self.stats
    }
}
#[cfg(test)]
mod tests {
    //! Capacity, layout and slot reuse through the public operations.
    use super::*;

    #[test]
    /// Reusing a retired slot preserves distinct initial allocations.
    fn test_pool_allocator_basic() {
        let mut allocator: PoolAllocatorLite<u32> = PoolAllocatorLite::new(4);
        let mut free_list = Vec::new();

        let id1 = allocator.allocate(42, None);
        let id2 = allocator.allocate(24, None);

        assert_ne!(id1, id2);

        assert_eq!(*allocator.get(id1), 42);
        assert_eq!(*allocator.get(id2), 24);

        allocator.deallocate(id1);
        free_list.push(id1);
        let id3 = allocator.allocate(242, free_list.pop());
        assert_eq!(id1, id3);
    }

    #[test]
    #[should_panic(expected = "Out of memory")]
    /// A fresh request beyond capacity panics.
    fn test_pool_allocator_out_of_memory() {
        let mut allocator: PoolAllocatorLite<u32> = PoolAllocatorLite::new(2);

        let _id1 = allocator.allocate(42, None);
        let _id2 = allocator.allocate(24, None);
        let _id3 = allocator.allocate(22, None);
    }

    #[repr(align(16))]
    /// Zero-sized marker with a stronger alignment than its payload requires.
    struct Aligned16;

    #[test]
    /// Slot layout respects the alignment of an over-aligned value.
    fn test_pool_allocator_alignment() {
        let _allocator: PoolAllocatorLite<Aligned16> = PoolAllocatorLite::new(4);
        assert_eq!(PoolAllocatorLite::<Aligned16>::align(), 16);
    }

    #[test]
    /// Retired indices are reused in the order supplied by the free list.
    fn test_pool_allocator_reuse_order() {
        let mut allocator: PoolAllocatorLite<u32> = PoolAllocatorLite::new(4);
        let mut free_list = Vec::new();

        let id1 = allocator.allocate(1, None);
        let id2 = allocator.allocate(2, None);
        let _id3 = allocator.allocate(3, None);

        allocator.deallocate(id2);
        free_list.push(id2);
        allocator.deallocate(id1);
        free_list.push(id1);

        let new_id1 = allocator.allocate(4, free_list.pop());
        let new_id2 = allocator.allocate(5, free_list.pop());

        assert_eq!(new_id1, id1);
        assert_eq!(new_id2, id2);
    }

    #[test]
    /// A single-slot pool can be filled, retired and filled again.
    fn test_pool_allocator_capacity_edge() {
        let mut allocator: PoolAllocatorLite<u32> = PoolAllocatorLite::new(1);
        let mut free_list = Vec::new();

        let id = allocator.allocate(42, None);
        assert_eq!(id, 0);

        allocator.deallocate(id);
        free_list.push(id);

        let new_id = allocator.allocate(24, free_list.pop());
        assert_eq!(new_id, 0);
    }
    /// A refused fresh allocation leaves both counts and the live value intact.
    #[cfg(feature = "memory_stats")]
    #[test]
    fn full_pool_retains_original_accounting() {
        let mut pool = PoolAllocatorLite::new(1);
        let first = pool.allocate(7_u8, None);
        assert!(
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| pool.allocate(9, None)))
                .is_err()
        );
        assert_eq!(pool.stats.allocated_blocks, 1);
        assert_eq!(pool.stats.free_blocks, 0);
        assert_eq!(*pool.get(first), 7);
    }
}
