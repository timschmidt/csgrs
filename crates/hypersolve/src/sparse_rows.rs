//! Checked sparse assembly and ordered traversal for structural and numeric elimination.
//! Rows carry only supplied or filled columns. No operation here certifies a coefficient.

use crate::residual_replay::SparseResidualTerm;
use hyperreal::Real;
use std::collections::{HashMap, TryReserveError};

/// Grow a variable-length row or report before committing the next entry.
pub(crate) fn push<T>(row: &mut Vec<T>, entry: T) -> Result<(), TryReserveError> {
    row.try_reserve(1)?;
    row.push(entry);
    Ok(())
}

/// Add one validated stamp to its source row, retaining explicit zeros.
/// Pattern analysis copies the first coefficient. Replay starts a sum at zero.
/// In both cases subsequent additions follow the input order. The temporary
/// index stores positions only and becomes invalid when the rows are sorted.
pub(crate) fn accumulate(
    row: &mut Vec<(usize, Real)>,
    slots: &mut HashMap<(usize, usize), usize>,
    term: &SparseResidualTerm,
    first: impl FnOnce(&Real) -> Real,
) -> Result<(), TryReserveError> {
    /// Search short rows directly and index only the suffix of wider rows.
    const DIRECT_COLUMNS: usize = 8;
    let next = row.len();
    let slot = if let Some(index) = row[..next.min(DIRECT_COLUMNS)]
        .iter()
        .position(|&(column, _)| column == term.column)
    {
        index
    } else if next < DIRECT_COLUMNS {
        next
    } else {
        slots.try_reserve(1)?;
        *slots.entry((term.row, term.column)).or_insert(next)
    };
    if slot == next {
        row.try_reserve(1)?;
        row.push((term.column, first(&term.coefficient)));
    } else {
        let value = &mut row[slot].1;
        *value = value.clone() + term.coefficient.clone();
    }
    Ok(())
}

/// Visit the union of two strictly increasing column streams once, preserving
/// both payloads at shared columns. A missing side denotes an absent entry.
/// The caller decides whether a new position is fill or cancels numerically.
pub(crate) fn merge_columns<L, R>(
    left: impl Iterator<Item = (usize, L)>,
    right: impl Iterator<Item = (usize, R)>,
) -> impl Iterator<Item = (usize, Option<L>, Option<R>)> {
    let mut left = left.peekable();
    let mut right = right.peekable();
    std::iter::from_fn(move || {
        let column = match (left.peek(), right.peek()) {
            (Some((a, _)), Some((b, _))) => *a.min(b),
            (Some((a, _)), None) => *a,
            (None, Some((b, _))) => *b,
            (None, None) => return None,
        };
        let a = left.next_if(|(c, _)| *c == column).map(|(_, value)| value);
        let b = right.next_if(|(c, _)| *c == column).map(|(_, value)| value);
        Some((column, a, b))
    })
}
