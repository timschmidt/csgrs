//! Checked reservations for geometry, mesh and topology arrays.

use crate::{GeometryError, GeometryResult};

/// Reserve one empty array for a known number of geometry records. An
/// impossible byte layout is out of range. A refused reservation is exhausted.
pub(crate) fn reserved_geometry_buffer<T>(count: usize) -> GeometryResult<Vec<T>> {
    check_layout::<T>(count)?;
    #[cfg(test)]
    check_refusal::<T>(count, Some(count))?;
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    Ok(values)
}

/// Prepare a set for at most `count` distinct records. Reject an
/// unaddressable element array before asking the table for its buckets.
/// A failure to reserve the table, including overhead, is exhaustion.
pub(crate) fn reserved_geometry_set<T: Eq + std::hash::Hash>(
    count: usize,
) -> GeometryResult<std::collections::HashSet<T>> {
    check_layout::<T>(count)?;
    let mut set = std::collections::HashSet::new();
    set.try_reserve(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    Ok(set)
}

/// Insert an identity into a growing set. A duplicate requires no
/// capacity even in a full set. Check the minimum element layout before
/// asking for another bucket, preserving range and exhaustion failures.
pub(crate) fn insert_geometry<T: Eq + std::hash::Hash>(
    set: &mut std::collections::HashSet<T>,
    value: T,
) -> GeometryResult<bool> {
    if set.len() == set.capacity() {
        if set.contains(&value) {
            return Ok(false);
        }
        let count = set
            .len()
            .checked_add(1)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        check_layout::<T>(count)?;
        set.try_reserve(1)
            .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    }
    Ok(set.insert(value))
}

/// An impossible array of key-value pairs is out of range. Failure
/// to reserve buckets for `count` pairs, including overhead, is exhaustion.
pub(crate) fn reserved_geometry_map<K: Eq + std::hash::Hash, V>(
    count: usize,
) -> GeometryResult<std::collections::HashMap<K, V>> {
    check_layout::<(K, V)>(count)?;
    let mut table = std::collections::HashMap::new();
    table
        .try_reserve(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    Ok(table)
}

/// Look up an incidence record, reserving room before a new key
/// can grow the table. At capacity an existing entry still needs no
/// allocation. The minimum layout covers entries, excluding buckets.
pub(crate) fn geometry_entry<K: Eq + std::hash::Hash, V>(
    table: &mut std::collections::HashMap<K, V>,
    key: K,
) -> GeometryResult<std::collections::hash_map::Entry<'_, K, V>> {
    if table.len() == table.capacity() && !table.contains_key(&key) {
        let count = table
            .len()
            .checked_add(1)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        check_layout::<(K, V)>(count)?;
        table
            .try_reserve(1)
            .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    }
    Ok(table.entry(key))
}

/// Collect in traversal order, dropping the partial array on failure.
/// Read the first result before reserving so an immediately unsupported
/// representation needs no buffer. Reserve the iterator's lower bound
/// and check any growth beyond it.
pub(crate) fn collect_geometry<T, E: From<GeometryError>>(
    mut records: impl Iterator<Item = Result<T, E>>,
) -> Result<Vec<T>, E> {
    let count = records.size_hint().0;
    let Some(first) = records.next().transpose()? else {
        return Ok(Vec::new());
    };
    let mut values = reserved_geometry_buffer(count)?;
    push_geometry(&mut values, first)?;
    for record in records {
        push_geometry(&mut values, record?)?;
    }
    Ok(values)
}

/// Check a fixed table's exact length before materializing any slot.
/// The iterator yields one infallible record per position.
pub(crate) fn geometry_table<T>(
    records: impl ExactSizeIterator<Item = T>,
) -> GeometryResult<Vec<T>> {
    let mut values = reserved_geometry_buffer(records.len())?;
    values.extend(records);
    Ok(values)
}

/// Copy an authored sequence after checking the exact output layout.
pub(crate) fn copy_slice<T: Clone>(source: &[T]) -> GeometryResult<Vec<T>> {
    let mut copy = reserved_geometry_buffer(source.len())?;
    copy.extend_from_slice(source);
    Ok(copy)
}

/// Move a fixed group of records into a result vector. Check the full
/// layout and reservation before moving any element into the buffer.
pub(crate) fn geometry_vec<T, const N: usize>(records: [T; N]) -> GeometryResult<Vec<T>> {
    let mut values = reserved_geometry_buffer(N)?;
    values.extend(records);
    Ok(values)
}

/// Append one geometry record when the final count depends on discovery.
/// Grow only at capacity and leave all earlier entries intact on failure.
pub(crate) fn push_geometry<T>(values: &mut Vec<T>, value: T) -> GeometryResult<()> {
    reserve_geometry_slot(values)?;
    values.push(value);
    Ok(())
}

/// Move a completed batch in order, reusing its allocation for an
/// empty destination. On refused growth, discard the staged destination
/// since it can contain a prefix of the batch.
pub(crate) fn append_geometry<T>(target: &mut Vec<T>, incoming: Vec<T>) -> GeometryResult<()> {
    if target.is_empty() {
        *target = incoming;
    } else {
        for value in incoming {
            push_geometry(target, value)?;
        }
    }
    Ok(())
}

/// Make room for one append or ordered insertion without moving any
/// record within the sequence. Report an impossible minimum layout as
/// out of range and a refused growth request as exhaustion.
pub(crate) fn reserve_geometry_slot<T>(values: &mut Vec<T>) -> GeometryResult<()> {
    if values.len() == values.capacity() {
        let count = values
            .len()
            .checked_add(1)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        check_layout::<T>(count)?;
        values
            .try_reserve(1)
            .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    }
    Ok(())
}

/// Reject an unaddressable minimum layout before requesting memory.
/// Tests can simulate an allocator refusal after this check.
fn check_layout<T>(count: usize) -> GeometryResult<()> {
    std::alloc::Layout::array::<T>(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    #[cfg(test)]
    check_refusal::<T>(count, None)?;
    Ok(())
}

/// A length filter selects only the initial vector reservation.
/// Without one, check every layout, including sets and table growth.
#[cfg(test)]
fn check_refusal<T>(count: usize, buffer: Option<usize>) -> GeometryResult<()> {
    if count != 0
        && let Some((name, length, skip)) = REFUSAL.get()
        && length == buffer
        && name == std::any::type_name::<T>()
    {
        if skip == 0 {
            REFUSAL.set(None);
            return Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        }
        REFUSAL.set(Some((name, length, skip - 1)));
    }
    Ok(())
}

#[cfg(test)]
thread_local! {
    /// Target type, optional initial buffer length and matching requests to skip.
    static REFUSAL: std::cell::Cell<Option<(&'static str, Option<usize>, usize)>> = const { std::cell::Cell::new(None) };
}

/// Deny one nonempty geometry reservation for T. Require the query
/// to reach it and leave subsequent attempts available for retry.
#[cfg(test)]
pub(crate) fn with_refused_reservation<T, R>(skip: usize, run: impl FnOnce() -> R) -> R {
    with_refused_layout::<T, R>(None, skip, run)
}

/// Select an initial vector length to distinguish a shell's face list
/// from the shorter connectivity frontier or the set of unvisited IDs.
#[cfg(test)]
pub(crate) fn with_refused_layout<T, R>(
    length: Option<usize>,
    skip: usize,
    run: impl FnOnce() -> R,
) -> R {
    assert!(
        REFUSAL
            .replace(Some((std::any::type_name::<T>(), length, skip)))
            .is_none()
    );
    let result = run();
    assert_eq!(REFUSAL.take(), None, "missing reservation");
    result
}

/// Exercise growth after filling an existing buffer, retry without
/// dropping its prefix and distinguish an unaddressable request.
#[cfg(test)]
#[test]
fn geometry_buffer_growth_retry() {
    let mut values = vec![1_u64, 2];
    let result = with_refused_reservation::<u64, _>(0, || push_geometry(&mut values, 3));
    assert_eq!(
        result,
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    assert_eq!(values, [1, 2]);
    push_geometry(&mut values, 3).unwrap();
    assert_eq!(values, [1, 2, 3]);
    assert_eq!(
        reserved_geometry_buffer::<u64>(usize::MAX),
        Err(GeometryError::Numeric(hyperreal::Problem::OutOfRange))
    );
}

/// A repeated incidence at capacity must leave the refusal for the
/// first new ID. Both the existing IDs and the vacant slot survive.
#[cfg(test)]
#[test]
fn geometry_set_growth_retry() {
    let mut ids = reserved_geometry_set::<usize>(1).unwrap();
    let next = ids.capacity();
    ids.extend(0..next);
    let refused = with_refused_reservation::<usize, _>(0, || {
        assert!(!insert_geometry(&mut ids, 0).unwrap());
        insert_geometry(&mut ids, next)
    });
    assert_eq!(
        refused,
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    assert_eq!(ids.len(), next);
    assert!((0..next).all(|i| ids.contains(&i)));
    assert!(insert_geometry(&mut ids, next).unwrap());
}
