//! Stage C owners until every component can be transferred together.
//!
//! Borrowed ABI rows and exported rows have the same layout. Only fresh
//! exports may enter a pending table. C copies have no destructor.

use super::{
    CsgrsGraphicsVertexReal, CsgrsReal, CsgrsVec2Real, CsgrsVec3Real, FfiResult,
    ValidationError, free_real_vec2, free_real_vec3,
};
use std::alloc::{Layout, alloc};
use std::mem::MaybeUninit;

/// Check a destination without requiring an initialized value or dropping
/// previous contents. No borrow is formed for a null destination.
///
/// # Safety
/// A non-null pointer must name aligned writable storage for one `T`
/// exclusively for the chosen lifetime. It need not contain a valid `T`.
pub(super) unsafe fn out_ptr<'a, T>(out: *mut T) -> FfiResult<&'a mut MaybeUninit<T>> {
    // SAFETY: the caller grants exclusive access to storage with this layout.
    unsafe { out.cast::<MaybeUninit<T>>().as_mut() }.ok_or(super::FfiError::NullPointer)
}

/// Allocate a single owner with the global allocator. On refusal drop
/// the unpublished value and retain the one-element reservation failure.
fn owner<T>(value: T) -> FfiResult<Box<T>> {
    let layout = Layout::new::<T>();
    if layout.size() == 0 {
        return Ok(Box::new(value));
    }
    // SAFETY: this nonzero allocation has exactly the size and alignment
    // Box<T> will use for deallocation. Initialize it once before adoption.
    unsafe {
        let slot = alloc(layout).cast::<T>();
        if slot.is_null() {
            return Err(ValidationError::AllocationFailed { elements: 1 }.into());
        }
        slot.write(value);
        Ok(Box::from_raw(slot))
    }
}

/// Check the destination and allocate one handle before the sole write.
///
/// # Safety
/// Follow [`out_ptr`]. Overwriting the slot does not free its previous owner.
pub(super) unsafe fn out_handle<T>(out: *mut *mut T, value: T) -> FfiResult<()> {
    let slot = unsafe { out_ptr(out) }?;
    slot.write(Box::into_raw(owner(value)?));
    Ok(())
}

/// Stage one opaque scalar. The box releases it if any sibling fails.
pub(super) fn scalar(value: super::Real) -> FfiResult<Box<CsgrsReal>> {
    owner(CsgrsReal { inner: value })
}

/// Stage a complete coordinate or normal in order. AABB and graphics
/// exports keep both triples owned until all six allocations succeed.
pub(super) fn triple([x, y, z]: [super::Real; 3]) -> FfiResult<[Box<CsgrsReal>; 3]> {
    Ok([scalar(x)?, scalar(y)?, scalar(z)?])
}

/// Transfer a completed triple without any further allocation.
pub(super) fn publish_triple([x, y, z]: [Box<CsgrsReal>; 3]) -> CsgrsVec3Real {
    CsgrsVec3Real {
        x: Box::into_raw(x),
        y: Box::into_raw(y),
        z: Box::into_raw(z),
    }
}

/// Reserve a complete ABI table. Count and inline size overflow differ
/// from allocator refusal. This is not a bound on any nested storage.
pub(super) fn table<T>(count: usize) -> FfiResult<Vec<T>> {
    Layout::array::<T>(count).map_err(|_| ValidationError::CapacityOverflow)?;
    let mut rows = Vec::new();
    rows.try_reserve_exact(count)
        .map_err(|_| ValidationError::AllocationFailed { elements: count })?;
    Ok(rows)
}

/// Cleanup for completed output rows. Primitive rows have no child owners.
pub(super) trait OutputRow: Copy {
    /// Reclaim all nested handles without releasing the enclosing array.
    ///
    /// # Safety
    /// Each component must be an exclusively owned, unfreed export.
    unsafe fn release(self) {}
}

impl OutputRow for CsgrsVec2Real {
    /// Free both independently owned coordinates of an exported point.
    unsafe fn release(self) {
        unsafe { free_real_vec2(self) }
    }
}

impl OutputRow for CsgrsVec3Real {
    /// Free all three independently owned coordinates of a mesh position.
    unsafe fn release(self) {
        unsafe { free_real_vec3(self) }
    }
}

impl OutputRow for CsgrsGraphicsVertexReal {
    /// Free both position and normal components exactly once.
    unsafe fn release(self) {
        unsafe {
            free_real_vec3(self.position);
            free_real_vec3(self.normal);
        }
    }
}

/// Own completed rows during conversion. A later refusal or unwind frees
/// their components. The final C descriptor assumes ownership on success.
pub(super) struct Pending<T: OutputRow>(
    /// Exact-capacity destination, containing only fully initialized rows.
    Vec<T>,
);

impl<T: OutputRow> Pending<T> {
    /// Reserve all rows before acquiring the first child owner.
    pub(super) fn new(count: usize) -> FfiResult<Self> {
        Ok(Self(table(count)?))
    }

    /// Number of completed rows, used for ring offsets.
    pub(super) fn len(&self) -> usize {
        self.0.len()
    }

    /// Take ownership of one completed row within the reserved count.
    ///
    /// # Safety
    /// Pass only a fresh export satisfying [`OutputRow::release`]. Do not
    /// use another copy to release or transfer its nested handles.
    pub(super) unsafe fn push(&mut self, row: T) {
        self.0.push(row)
    }

    /// Disarm cleanup at the final handoff to the C descriptor constructor.
    pub(super) fn publish(mut self) -> Vec<T> {
        std::mem::take(&mut self.0)
    }
}

impl<T: OutputRow> Drop for Pending<T> {
    /// Roll back the initialized prefix if ownership never reached C.
    fn drop(&mut self) {
        for &row in &self.0 {
            // SAFETY: only fresh owners enter via push. Publication empties
            // the vector before this destructor runs.
            unsafe { row.release() };
        }
    }
}
