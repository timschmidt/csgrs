//! Geometry array layout and initial reservation shared with the coverage benchmark.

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

/// Reject an unaddressable minimum layout before requesting memory.
/// Tests can simulate an allocator refusal after this check.
pub(super) fn check_layout<T>(count: usize) -> GeometryResult<()> {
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
    pub(super) static REFUSAL: std::cell::Cell<Option<(&'static str, Option<usize>, usize)>> = const { std::cell::Cell::new(None) };
}
