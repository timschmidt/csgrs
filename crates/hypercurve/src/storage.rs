//! Fallible contiguous storage for curve kernels. Reservation covers the vector
//! slots. The elements may have separate allocation and work requirements.

use crate::{Classification, UncertaintyReason::StorageUnavailable};

/// Reserve all slots before forming any values. An unaddressable element
/// layout and a refused allocation both prevent publication of the result.
pub(crate) fn workspace<T>(len: usize) -> Classification<Vec<T>> {
    #[cfg(test)]
    if let Some((size, skip)) = REFUSAL.get()
        && size == len
    {
        if skip == 0 {
            REFUSAL.set(None);
            return Classification::Uncertain(StorageUnavailable);
        }
        REFUSAL.set(Some((size, skip - 1)));
    }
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

#[cfg(test)]
thread_local! {
    /// Requested slot count and number of matching reservations to skip on this test thread.
    static REFUSAL: std::cell::Cell<Option<(usize,usize)>> = const { std::cell::Cell::new(None) };
}

/// Skip the given number of reservations of this length. Deny the next one and require the query to
/// reach it. Subsequent reservations, including retries, remain available.
#[cfg(test)]
pub(crate) fn with_refused_workspace<T>(len: usize, skip: usize, query: impl FnOnce() -> T) -> T {
    assert_eq!(REFUSAL.replace(Some((len, skip))), None);
    let value = query();
    assert_eq!(
        REFUSAL.take(),
        None,
        "query missed the intended reservation"
    );
    value
}
