//! Coefficient matching for Hermite reduction and factored weights.
//! Columns follow the supplied primitive order. The last column holds
//! the proper remainder in ascending degree order.

use super::coefficient;
use crate::classify::compare_reals;
use crate::policy::check_curve_work;
use crate::storage::{require_slots, workspace};
use crate::{CurveContext, CurveError, CurveResult, Real};

/// Solve for the coefficients of a proper remainder of degree below n
/// in a basis of n polynomials, each also of degree below n. Missing
/// coefficients denote zero. Reserve the row table and each augmented
/// row before filling them. Refusal or interrupted work discards the
/// private system. Scalar arithmetic can still allocate independently.
///
/// Gauss–Jordan elimination takes the first proved nonzero pivot in
/// row order. An undecided pivot, singular column or unavailable
/// normalization returns `None`. The pivot row stays in place throughout
/// elimination. The solution uses the same order as the input columns.
pub(super) fn solve_exact_linear_system<'a>(
    basis: impl ExactSizeIterator<Item = &'a [Real]> + Clone,
    remainder: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<Real>>> {
    let dimension = basis.len();
    let width = dimension
        .checked_add(1)
        .ok_or(CurveError::StorageUnavailable)?;
    let mut augmented = require_slots(workspace(dimension))?;
    for degree in 0..dimension {
        check_curve_work()?;
        let mut row = require_slots(workspace(width))?;
        row.extend(basis.clone().map(|p| coefficient(p, degree)));
        row.push(coefficient(remainder, degree));
        augmented.push(row);
    }
    for column in 0..dimension {
        check_curve_work()?;
        let mut pivot = None;
        for (row, values) in augmented.iter().enumerate().skip(column) {
            match compare_reals(&values[column], &Real::zero(), policy) {
                Some(std::cmp::Ordering::Equal) => {}
                Some(_) => {
                    pivot = Some(row);
                    break;
                }
                None => return Ok(None),
            }
        }
        let Some(pivot) = pivot else {
            return Ok(None);
        };
        augmented.swap(column, pivot);
        let pivot_value = augmented[column][column].clone();
        for entry in &mut augmented[column][column..=dimension] {
            *entry = match entry.clone() / &pivot_value {
                Ok(value) => value,
                Err(_) => return Ok(None),
            };
        }
        let (before, rest) = augmented.split_at_mut(column);
        let (pivot, after) = rest.split_at_mut(1);
        let pivot_row = &pivot[0];
        for values in before.iter_mut().chain(after) {
            let factor = values[column].clone();
            for entry_column in column..=dimension {
                values[entry_column] =
                    &values[entry_column] - &(&factor * &pivot_row[entry_column]);
            }
        }
    }
    check_curve_work()?;
    let mut solution = require_slots(workspace(dimension))?;
    for mut row in augmented {
        solution.push(row.swap_remove(dimension));
    }
    check_curve_work()?;
    Ok(Some(solution))
}
