//! Fixed-length mesh buffers with distinct owner and slice identities.

use std::ops::{Deref, DerefMut};
use std::sync::Arc;

/// Position or index rows shared by native meshes and their consumers.
///
/// [`MeshRows::share`] separates the reference counts from the payload.
/// An exact-capacity vector transfers its allocation, and the final strong
/// owner releases the rows even when a mesh still holds a weak cache key.
/// Clones of the outer [`Arc`] share the rows. Use [`Arc::make_mut`] for a
/// writable slice. The first such edit invalidates facts tied to the old
/// owner and can clone the rows if other strong owners still exist.
///
/// Compare owners with [`Arc::ptr_eq`] when checking cache identity.
/// Equality of row values alone cannot authorize reuse of construction
/// evidence. A borrow of an empty table has its own address too, so
/// swapping even an empty slice in a mesh view is observable. This concerns
/// live mesh buffers. Nonempty slices of zero-sized elements can share a
/// dangling data pointer and cannot establish identity in this way.
#[derive(Clone, PartialEq, Eq)]
pub struct MeshRows<T> {
    /// Exactly the published rows. No unused vector capacity is retained.
    data: Box<[T]>,
    /// Address inside this owner for zero-length borrows. Empty boxes
    /// otherwise use a common dangling pointer regardless of provenance.
    empty: [T; 0],
}

impl<T> MeshRows<T> {
    /// Publish a fixed-length table, preserving input order without validating
    /// coordinates or indices. Exact-capacity vectors transfer without copying.
    /// Excess capacity can require a resize. Borrowed slices require a copy.
    /// Conversion and the shared header allocation are infallible Rust APIs
    /// and can abort on allocator exhaustion.
    pub fn share(rows: impl Into<Box<[T]>>) -> Arc<Self> {
        Arc::new(rows.into().into())
    }
}

/// Adopt fixed rows without choosing a reference-counting strategy.
impl<T> From<Box<[T]>> for MeshRows<T> {
    /// Preserve the allocation and order. The owner supplies the address
    /// for empty borrows. No validation, resize or further allocation occurs.
    fn from(data: Box<[T]>) -> Self {
        Self { data, empty: [] }
    }
}

impl<T> Deref for MeshRows<T> {
    /// The complete row order available through indexing and slice methods.
    type Target = [T];

    /// Borrow this owner's rows, preserving identity even for an empty table.
    fn deref(&self) -> &[T] {
        if self.data.is_empty() {
            &self.empty
        } else {
            &self.data
        }
    }
}

impl<T> DerefMut for MeshRows<T> {
    /// Edit values in place under exclusive access without changing the length.
    fn deref_mut(&mut self) -> &mut [T] {
        if self.data.is_empty() {
            &mut self.empty
        } else {
            &mut self.data
        }
    }
}

impl<T: std::fmt::Debug> std::fmt::Debug for MeshRows<T> {
    /// Show the ordered slice without addresses or cache bookkeeping.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.data.fmt(f)
    }
}
