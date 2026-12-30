//! Ordered sums of Green integrals over whole segments. The tables
//! neither check connectivity nor close a path. Each caller retains
//! the traversal and the certainty of any supplied contributions.
//!
//! Construction keeps the running sum in the output table. An empty
//! input still needs a slot for zero. A failed segment, refused table
//! allocation or denied work scope stops the query without publishing
//! a partial table. Reservation covers the slots. It excludes scalar internals
//! and work performed by an input iterator.

use super::BezierAreaMoments2;
use crate::policy::{check_curve_work, curve_result_with_work};
use crate::storage::{require_slots, reserve_for_append, workspace};
use crate::{CubicBezier2, CurveError, CurveResult, QuadraticBezier2, Real};
use std::ops::Range;

/// Reserve the iterator's lower bound plus one for the initial zero.
/// Consume each contribution once, in order, growing fallibly when
/// the length was unknown. A failed item stops the iterator immediately.
fn accumulate<T>(
    contributions: impl Iterator<Item = CurveResult<T>>,
    zero: T,
    plus: impl Fn(&T, &T) -> T,
) -> CurveResult<Vec<T>> {
    curve_result_with_work(|| {
        let capacity = contributions
            .size_hint()
            .0
            .checked_add(1)
            .ok_or(CurveError::StorageUnavailable)?;
        let mut prefixes = require_slots(workspace(capacity))?;
        prefixes.push(zero);
        check_curve_work()?;
        for contribution in contributions {
            let value = contribution?;
            check_curve_work()?;
            require_slots(reserve_for_append(&mut prefixes, 1))?;
            check_curve_work()?;
            let next = plus(prefixes.last().expect("initial zero"), &value);
            prefixes.push(next);
        }
        Ok(prefixes)
    })
}

/// Cumulative signed area in segment order.
/// The sum starts at zero. Reversing a segment negates its contribution.
/// Empty paths and empty subranges are valid.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierAreaPrefixSums2 {
    /// Entry k sums the first k oriented contributions.
    prefixes: Vec<Real>,
}

impl BezierAreaPrefixSums2 {
    /// Sum exact contributions in iteration order. A refused table
    /// reservation returns [`CurveError::StorageUnavailable`]. Denied
    /// work blocks even the empty input. Retain any policy receipt
    /// separately from the returned table.
    pub fn from_contributions(contributions: impl IntoIterator<Item = Real>) -> CurveResult<Self> {
        let prefixes = accumulate(contributions.into_iter().map(Ok), Real::zero(), |a, b| {
            a + b
        })?;
        Ok(Self { prefixes })
    }

    /// Integrate quadratic segments and accumulate signed area.
    /// Propagate the first segment error and the same table failures
    /// as [`Self::from_contributions`].
    pub fn from_quadratics<'a>(
        curves: impl IntoIterator<Item = &'a QuadraticBezier2>,
    ) -> CurveResult<Self> {
        let prefixes = accumulate(
            curves
                .into_iter()
                .map(QuadraticBezier2::signed_area_contribution),
            Real::zero(),
            |a, b| a + b,
        )?;
        Ok(Self { prefixes })
    }

    /// Integrate cubic segments and accumulate signed area.
    /// Propagate the first segment error and the same table failures
    /// as [`Self::from_contributions`].
    pub fn from_cubics<'a>(
        curves: impl IntoIterator<Item = &'a CubicBezier2>,
    ) -> CurveResult<Self> {
        let prefixes = accumulate(
            curves
                .into_iter()
                .map(CubicBezier2::signed_area_contribution),
            Real::zero(),
            |a, b| a + b,
        )?;
        Ok(Self { prefixes })
    }

    /// Count the supplied contributions, excluding the initial zero.
    pub fn segment_count(&self) -> usize {
        self.prefixes.len() - 1
    }

    /// Borrow the complete sum, including zero for an empty input.
    pub fn total(&self) -> &Real {
        self.prefixes.last().expect("initial zero")
    }

    /// Borrow every cumulative value, starting at zero and ending at the total.
    pub fn prefixes(&self) -> &[Real] {
        &self.prefixes
    }

    /// Subtract cumulative values for the half-open range of segments.
    /// Equal indices give zero. Reversed or out-of-bounds indices yield
    /// [`CurveError::InvalidBezierRange`]. A denied work scope blocks subtraction.
    pub fn range_contribution(&self, range: Range<usize>) -> CurveResult<Real> {
        curve_result_with_work(|| {
            if range.start > range.end || range.end > self.segment_count() {
                return Err(CurveError::InvalidBezierRange);
            }
            Ok(&self.prefixes[range.end] - &self.prefixes[range.start])
        })
    }
}

/// Cumulative signed area and first moments in segment order.
/// The sum starts at the zero triple. Reversing a segment negates its contribution.
/// Empty paths and empty subranges are valid.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierAreaMomentPrefixSums2 {
    /// Entry k sums the first k oriented contributions.
    prefixes: Vec<BezierAreaMoments2>,
}

impl BezierAreaMomentPrefixSums2 {
    /// Sum exact contributions in iteration order. A refused table
    /// reservation returns [`CurveError::StorageUnavailable`]. Denied
    /// work blocks even the empty input. Retain any policy receipt
    /// separately from the returned table.
    pub fn from_contributions(
        contributions: impl IntoIterator<Item = BezierAreaMoments2>,
    ) -> CurveResult<Self> {
        let prefixes = accumulate(
            contributions.into_iter().map(Ok),
            BezierAreaMoments2::zero(),
            BezierAreaMoments2::plus,
        )?;
        Ok(Self { prefixes })
    }

    /// Integrate quadratic segments and accumulate signed area and first moments.
    /// Propagate the first segment error and the same table failures
    /// as [`Self::from_contributions`].
    pub fn from_quadratics<'a>(
        curves: impl IntoIterator<Item = &'a QuadraticBezier2>,
    ) -> CurveResult<Self> {
        let prefixes = accumulate(
            curves
                .into_iter()
                .map(QuadraticBezier2::area_moments_contribution),
            BezierAreaMoments2::zero(),
            BezierAreaMoments2::plus,
        )?;
        Ok(Self { prefixes })
    }

    /// Integrate cubic segments and accumulate signed area and first moments.
    /// Propagate the first segment error and the same table failures
    /// as [`Self::from_contributions`].
    pub fn from_cubics<'a>(
        curves: impl IntoIterator<Item = &'a CubicBezier2>,
    ) -> CurveResult<Self> {
        let prefixes = accumulate(
            curves
                .into_iter()
                .map(CubicBezier2::area_moments_contribution),
            BezierAreaMoments2::zero(),
            BezierAreaMoments2::plus,
        )?;
        Ok(Self { prefixes })
    }

    /// Count the supplied contributions, excluding the initial zero.
    pub fn segment_count(&self) -> usize {
        self.prefixes.len() - 1
    }

    /// Borrow the complete sum, including zero for an empty input.
    pub fn total(&self) -> &BezierAreaMoments2 {
        self.prefixes.last().expect("initial zero")
    }

    /// Borrow every cumulative value, starting at zero and ending at the total.
    pub fn prefixes(&self) -> &[BezierAreaMoments2] {
        &self.prefixes
    }

    /// Subtract cumulative values for the half-open range of segments.
    /// Equal indices give zero. Reversed or out-of-bounds indices yield
    /// [`CurveError::InvalidBezierRange`]. A denied work scope blocks subtraction.
    pub fn range_contribution(&self, range: Range<usize>) -> CurveResult<BezierAreaMoments2> {
        curve_result_with_work(|| {
            if range.start > range.end || range.end > self.segment_count() {
                return Err(CurveError::InvalidBezierRange);
            }
            Ok(self.prefixes[range.end].minus(&self.prefixes[range.start]))
        })
    }
}

#[cfg(test)]
mod tests;
