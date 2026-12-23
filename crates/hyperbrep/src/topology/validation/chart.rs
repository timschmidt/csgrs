//! Exact coverage in one chart. Keep the input order throughout each
//! search because swapping out a match changes which comparisons run next.
//! The caller supplies increasing interval bounds and certifies incidence.

use crate::reservation::{geometry_table, push_geometry};
use crate::topology::*;

/// Check that an unordered collection of chart segments tiles each
/// of the four given sides once. Traversal is immaterial here. Reject
/// point segments, oblique lines and unmatched intervals. The caller
/// checks the winding and incidence of the underlying loop. Resolve each
/// pcurve only when reached. A missing line defeats the proof and a
/// reference, comparison or side storage error stops it immediately.
pub(in crate::topology) fn axis_aligned_lines_tile_rectangle<'a>(
    lines: impl Iterator<Item = Result<Option<&'a LineSeg2>, BuildError>>,
    u_start: &Real,
    u_end: &Real,
    v_start: &Real,
    v_end: &Real,
) -> Result<bool, BuildError> {
    let mut sides = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
    for line in lines {
        let Some(line) = line? else {
            return Ok(false);
        };
        let x_constant = real_values_equal(line.start().x(), line.end().x())?;
        let y_constant = real_values_equal(line.start().y(), line.end().y())?;
        let (side, first, second) = if x_constant && real_values_equal(line.start().x(), u_start)? {
            (0, line.start().y(), line.end().y())
        } else if x_constant && real_values_equal(line.start().x(), u_end)? {
            (1, line.start().y(), line.end().y())
        } else if y_constant && real_values_equal(line.start().y(), v_start)? {
            (2, line.start().x(), line.end().x())
        } else if y_constant && real_values_equal(line.start().y(), v_end)? {
            (3, line.start().x(), line.end().x())
        } else {
            return Ok(false);
        };
        let order = decided_model_order(compare_reals(first, second, crate::STRICT_PREDICATES))?;
        if order == std::cmp::Ordering::Equal {
            return Ok(false);
        }
        push_geometry(
            &mut sides[side],
            if order == std::cmp::Ordering::Less {
                (first, second)
            } else {
                (second, first)
            },
        )?;
    }
    for (intervals, start, end) in [
        (&sides[0], v_start, v_end),
        (&sides[1], v_start, v_end),
        (&sides[2], u_start, u_end),
        (&sides[3], u_start, u_end),
    ] {
        if !exact_intervals_tile(intervals, start, end)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Follow increasing intervals from the requested start, requiring
/// one unused continuation per step and the requested final endpoint.
/// Uses quadratic comparisons and linear scratch space. Propagate
/// unknown endpoint equality without merging nearby coordinates.
pub(in crate::topology) fn exact_intervals_tile(
    intervals: &[(&Real, &Real)],
    start: &Real,
    end: &Real,
) -> Result<bool, BuildError> {
    if intervals.is_empty() {
        return Ok(false);
    }
    if let &[(first, last)] = intervals {
        return Ok(real_values_equal(first, start)? && real_values_equal(last, end)?);
    }
    let mut used = geometry_table(std::iter::repeat_n(false, intervals.len()))?;
    let mut current = start;
    for _ in 0..intervals.len() {
        let mut next = None;
        for (index, &(start, end)) in intervals.iter().enumerate() {
            if used[index] || !real_values_equal(start, current)? {
                continue;
            }
            if next.replace((index, end)).is_some() {
                return Ok(false);
            }
        }
        let Some((index, end)) = next else {
            return Ok(false);
        };
        used[index] = true;
        current = end;
    }
    real_values_equal(current, end)
}
