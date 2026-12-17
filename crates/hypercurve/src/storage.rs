//! Fallible contiguous storage for curve kernels. Reservation covers the vector
//! slots. The elements may have separate allocation and work requirements.

use crate::{Classification, UncertaintyReason::StorageUnavailable};

/// Reserve all slots before forming any values. An unaddressable element
/// layout and a refused allocation both prevent publication of the result.
pub(crate) fn workspace<T>(len: usize) -> Classification<Vec<T>> {
    let mut values = Vec::new();
    if values.try_reserve_exact(len).is_err() {
        return Classification::Uncertain(StorageUnavailable);
    }
    Classification::Decided(values)
}

/// Reserve the full slice before cloning the elements.
pub(crate) fn copy<T: Clone>(values: &[T]) -> Classification<Vec<T>> {
    let mut result = decided!(workspace(values.len()));
    result.extend_from_slice(values);
    Classification::Decided(result)
}
