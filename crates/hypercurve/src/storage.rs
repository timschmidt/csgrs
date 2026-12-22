//! Fallible collection growth for curve kernels. Reservation covers collection
//! slots. The elements may have separate allocation and work requirements.

use crate::{Classification, UncertaintyReason::StorageUnavailable};

/// Reserve all slots before forming any values. An unaddressable element
/// layout and a refused allocation both prevent publication of the result.
pub(crate) fn workspace<T>(len: usize) -> Classification<Vec<T>> {
    let mut values = Vec::new();
    decided!(reserve(len, |count| values.try_reserve_exact(count)));
    Classification::Decided(values)
}

/// Move one completed value into a fallibly allocated result list.
/// A refused slot drops the value without publishing an empty list.
pub(crate) fn singleton<T>(value: T) -> Classification<Vec<T>> {
    let mut values = decided!(workspace(1));
    values.push(value);
    Classification::Decided(values)
}

/// Admit an entire run before appending its elements. Use spare capacity
/// first. Refused growth leaves the previous entries untouched.
pub(crate) fn reserve_for_append<T>(values: &mut Vec<T>, count: usize) -> Classification<()> {
    if count <= values.capacity() - values.len() {
        return Classification::Decided(());
    }
    reserve(count, |additional| values.try_reserve(additional))
}

/// Append a value, requesting amortized growth only when the vector is full.
pub(crate) fn push<T>(values: &mut Vec<T>, value: T) -> Classification<()> {
    if values.len() == values.capacity() {
        decided!(reserve(1, |count| values.try_reserve(count)));
    }
    values.push(value);
    Classification::Decided(())
}

/// Run a fallible reservation for the requested additional slots. A failed
/// layout or allocation is a storage refusal. Tests can refuse one request
/// before the allocator runs, on the current thread only.
pub(crate) fn reserve(
    len: usize,
    allocate: impl FnOnce(usize) -> Result<(), std::collections::TryReserveError>,
) -> Classification<()> {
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
    match allocate(len) {
        Ok(()) => Classification::Decided(()),
        Err(_) => Classification::Uncertain(StorageUnavailable),
    }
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
    static REFUSAL: std::cell::Cell<Option<(usize, usize)>> = const { std::cell::Cell::new(None) };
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
