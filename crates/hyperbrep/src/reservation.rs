//! Checked reservations for geometry, mesh and topology arrays.

use crate::{GeometryError, GeometryResult};

/// Reserve one empty array for a known number of geometry records. An
/// impossible byte layout is out of range. A refused reservation is exhausted.
pub(crate) fn reserved_geometry_buffer<T>(count: usize) -> GeometryResult<Vec<T>> {
    std::alloc::Layout::array::<T>(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|_| GeometryError::Numeric(hyperreal::Problem::Exhausted))?;
    Ok(values)
}
