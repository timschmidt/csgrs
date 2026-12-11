//! Fixed-capacity storage with an intrusive last-in, first-out free list.

use std::mem::ManuallyDrop;

#[cfg(feature = "memory_stats")]
use super::AllocatorStats;
use super::PoolAllocatorLite;

/// A live value and a free-list link occupy the same storage at different
/// times. The union gives every slot the alignment and padded stride of both.
union Slot<T> {
    /// Initialized while the index is occupied. The pool controls destruction.
    value: ManuallyDrop<T>,
    /// Initialized in each vacant slot. The terminal link is `u32::MAX`.
    next: usize,
}

/// Fixed-capacity pool with LIFO index reuse. Only issued, occupied indices
/// can be borrowed or deallocated. An index reused by a later allocation
/// identifies the new occupant. Deallocation runs the value's destructor.
/// Dropping the pool releases storage without dropping remaining live values.
pub struct PoolAllocator<T> {
    /// Owns the backing allocation and validates the lifetime of each slot.
    slots: PoolAllocatorLite<Slot<T>>,
    /// First available index, or `u32::MAX` when no slot has been retired.
    head: u32,
}

impl<T> PoolAllocator<T> {
    /// Padded stride required to store either a value or a machine-word free-list link.
    #[inline(always)]
    pub const fn block_size() -> usize {
        size_of::<Slot<T>>()
    }

    /// Alignment required by both the value and the free-list link.
    #[inline(always)]
    pub const fn align() -> usize {
        align_of::<Slot<T>>()
    }

    /// Reserve a fixed number of slots. The capacity and allocation limits
    /// are the same as for [`PoolAllocatorLite::new`].
    pub fn new(capacity: usize) -> Self {
        Self {
            slots: PoolAllocatorLite::new(capacity),
            head: u32::MAX,
        }
    }

    /// Borrow the current occupant. A never-issued or vacant index panics.
    pub fn get(&self, index: u32) -> &T {
        // SAFETY: every occupied slot was installed with the value field active.
        unsafe { &self.slots.get(index).value }
    }

    /// Mutably borrow the current occupant. A never-issued or vacant index panics.
    pub fn get_mut(&mut self, index: u32) -> &mut T {
        // SAFETY: the exclusive borrow is of an occupied slot with its value field active.
        unsafe { &mut self.slots.get_mut(index).value }
    }

    /// Store a value and return its index. Reuse the most recently retired
    /// slot before issuing a fresh index. Exhaustion panics.
    pub fn allocate(&mut self, value: T) -> u32 {
        let make_slot = || Slot {
            value: ManuallyDrop::new(value),
        };
        if self.head == u32::MAX {
            return self.slots.insert_with(None, make_slot);
        }
        let index = self.head;
        // SAFETY: deallocate installs a link before publishing the index as head.
        let next = unsafe { self.slots.vacant_storage(index).assume_init_ref().next };
        self.slots.insert_with(Some(index), make_slot);
        self.head = next as u32;
        index
    }

    /// Drop a live value and return its index to the free list. An unissued
    /// index or repeated deallocation panics before changing the list.
    pub fn deallocate(&mut self, index: u32) {
        let slot = self.slots.take(index);
        self.slots.vacant_storage(index).write(Slot {
            next: self.head as usize,
        });
        self.head = index;
        // SAFETY: take returned the occupied slot before its storage was repurposed.
        drop(ManuallyDrop::into_inner(unsafe { slot.value }));
    }

    /// Borrow the current counters and padded slot layout.
    #[cfg(feature = "memory_stats")]
    pub fn stats(&self) -> &AllocatorStats {
        self.slots.stats()
    }
}
#[cfg(test)]
mod tests {
    //! Capacity, layout and slot reuse through the public operations.
    use super::*;

    #[test]
    /// Reusing a retired slot preserves distinct initial allocations.
    fn test_pool_allocator_basic() {
        let mut allocator: PoolAllocator<u32> = PoolAllocator::new(4);

        let id1 = allocator.allocate(42);
        let id2 = allocator.allocate(24);

        assert_ne!(id1, id2);

        assert_eq!(*allocator.get(id1), 42);
        assert_eq!(*allocator.get(id2), 24);

        allocator.deallocate(id1);
        let id3 = allocator.allocate(242);
        assert_eq!(id1, id3);
    }

    #[test]
    #[should_panic(expected = "Out of memory")]
    /// A fresh request beyond capacity panics.
    fn test_pool_allocator_out_of_memory() {
        let mut allocator: PoolAllocator<u32> = PoolAllocator::new(2);

        let _id1 = allocator.allocate(42);
        let _id2 = allocator.allocate(24);
        let _id3 = allocator.allocate(22);
    }

    #[test]
    #[should_panic(expected = "Double free detected")]
    /// A second release of the same slot is rejected.
    fn test_pool_allocator_double_free() {
        let mut allocator: PoolAllocator<u32> = PoolAllocator::new(2);

        let id = allocator.allocate(42);
        allocator.deallocate(id);
        allocator.deallocate(id);
    }

    #[repr(align(16))]
    /// Zero-sized marker with a stronger alignment than its payload requires.
    struct Aligned16;

    #[test]
    /// Slot layout respects the alignment of an over-aligned value.
    fn test_pool_allocator_alignment() {
        assert_eq!(PoolAllocator::<u8>::block_size(), size_of::<usize>());
        assert_eq!(PoolAllocator::<Aligned16>::align(), 16);
    }

    #[test]
    /// Retired indices are reused in the order supplied by the free list.
    fn test_pool_allocator_reuse_order() {
        let mut allocator: PoolAllocator<u32> = PoolAllocator::new(4);

        let id1 = allocator.allocate(1);
        let id2 = allocator.allocate(2);
        let _ = allocator.allocate(3);

        allocator.deallocate(id2);
        allocator.deallocate(id1);

        let new_id1 = allocator.allocate(4);
        let new_id2 = allocator.allocate(5);

        assert_eq!(new_id1, id1);
        assert_eq!(new_id2, id2);
    }

    #[test]
    /// A single-slot pool can be filled, retired and filled again.
    fn test_pool_allocator_capacity_edge() {
        let mut allocator: PoolAllocator<u32> = PoolAllocator::new(1);

        let id = allocator.allocate(42);
        assert_eq!(id, 0);

        allocator.deallocate(id);
        let new_id = allocator.allocate(24);
        assert_eq!(new_id, 0);
    }
    /// Every slot boundary must meet the alignment used by the free list.
    #[test]
    fn odd_sized_payload_stride_preserves_link_alignment() {
        /// One byte longer than a link on the current target.
        type Odd = [u8; size_of::<usize>() + 1];
        assert_eq!(PoolAllocator::<Odd>::block_size(), 2 * size_of::<usize>());
    }
}
