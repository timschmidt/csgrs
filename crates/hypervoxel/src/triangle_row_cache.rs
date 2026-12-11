//! Retained row certificates for component-local triangle-solid schedules.
//!
//! The cache in this module is deliberately an exact replay cache, not a
//! geometric oracle. A row key is just the integer arrangement row
//! `(axis, row_a, row_b)` in the current grid frame, and the cached value is
//! the certified or ambiguous row result represented by
//! [`crate::triangle_solid::AxisRowParity`]. Acceleration may reuse retained object facts,
//! but it must not introduce approximate decisions or unreported topology.

use std::collections::BTreeMap;

use crate::HypervoxelResult;
use crate::triangle_solid::AxisRowParity;

/// One scheduler result and the earliest coordinate its ray window covered.
#[derive(Clone, Debug, PartialEq)]
struct RetainedAxisRowParity {
    /// Lower bound on the retained positive-axis ray window.
    min_axis_coord: u64,
    /// Certified parameters or the retained ambiguity for that window.
    row: AxisRowParity,
}

/// Integer identity of an axis-parallel row in a voxel frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct ComponentAxisRowKey {
    /// Sweep axis, where `0`, `1`, and `2` are `+X`, `+Y`, and `+Z`.
    pub axis: usize,
    /// First perpendicular grid-row coordinate.
    pub row_a: u64,
    /// Second perpendicular grid-row coordinate.
    pub row_b: u64,
}

impl ComponentAxisRowKey {
    /// Build a component row key from a sweep axis and perpendicular row pair.
    pub(crate) fn new(axis: usize, row: [u64; 2]) -> Self {
        Self {
            axis,
            row_a: row[0],
            row_b: row[1],
        }
    }
}

/// In-memory exact row-certificate cache for one voxelization pass.
#[derive(Clone, Debug, Default)]
pub(crate) struct ComponentAxisRowCache {
    /// One currently retained window per axis and perpendicular coordinate pair.
    rows: BTreeMap<ComponentAxisRowKey, RetainedAxisRowParity>,
}

impl ComponentAxisRowCache {
    /// Return a retained row certificate or compute, retain, and return it for
    /// a component row window.
    ///
    /// A certified window contains all crossings needed at or beyond its lower bound.
    /// The cell classifier compares them with its own threshold. A wider window's
    /// ambiguity can come from a candidate that a narrower window would discard,
    /// so an ambiguous result is reused only for an identical window. An earlier
    /// lower bound always requires a new computation.
    ///
    /// Return the row, whether it was reused, and whether this call replaced
    /// a narrower window. A failed computation leaves the previous entry intact.
    pub(crate) fn get_or_insert_window_with<F>(
        &mut self,
        key: ComponentAxisRowKey,
        min_axis_coord: u64,
        compute: F,
    ) -> HypervoxelResult<(AxisRowParity, bool, bool)>
    where
        F: FnOnce() -> HypervoxelResult<AxisRowParity>,
    {
        let mut broadened = false;
        if let Some(retained) = self.rows.get(&key) {
            if retained.min_axis_coord == min_axis_coord
                || (retained.min_axis_coord < min_axis_coord
                    && matches!(retained.row, AxisRowParity::Certified { .. }))
            {
                return Ok((retained.row.clone(), true, false));
            }
            broadened = min_axis_coord < retained.min_axis_coord;
        }

        let row = compute()?;
        self.rows.insert(
            key,
            RetainedAxisRowParity {
                min_axis_coord,
                row: row.clone(),
            },
        );
        Ok((row, false, broadened))
    }
}

/// Check the lower-bound condition required for exact cache reuse.
#[cfg(test)]
mod tests {
    use super::*;

    /// An empty certified parameter list for a disjoint row.
    fn certified() -> AxisRowParity {
        AxisRowParity::Certified {
            parameters: Vec::new(),
        }
    }

    /// A request farther along the ray can reuse a window, while an earlier start recomputes.
    #[test]
    fn window_cache_reuses_only_when_retained_lower_bound_is_broad_enough() {
        let mut cache = ComponentAxisRowCache::default();
        let key = ComponentAxisRowKey::new(0, [2, 3]);

        let (_, hit, broadened) = cache
            .get_or_insert_window_with(key, 5, || Ok(certified()))
            .unwrap();
        assert!(!hit);
        assert!(!broadened);

        let (_, hit, broadened) = cache
            .get_or_insert_window_with(key, 7, || Ok(AxisRowParity::Ambiguous))
            .unwrap();
        assert!(hit);
        assert!(!broadened);

        let (row, hit, broadened) = cache
            .get_or_insert_window_with(key, 4, || Ok(AxisRowParity::Ambiguous))
            .unwrap();
        assert!(!hit);
        assert!(broadened);
        assert_eq!(row, AxisRowParity::Ambiguous);
    }
    /// A boundary touch at coordinate five can disappear from the window beginning at seven.
    #[test]
    fn an_ambiguous_prefix_does_not_block_a_certified_suffix() {
        let mut cache = ComponentAxisRowCache::default();
        let key = ComponentAxisRowKey::new(0, [1, 1]);
        assert_eq!(
            cache
                .get_or_insert_window_with(key, 5, || Ok(AxisRowParity::Ambiguous))
                .unwrap(),
            (AxisRowParity::Ambiguous, false, false)
        );
        assert_eq!(
            cache
                .get_or_insert_window_with(key, 5, || panic!("same window"))
                .unwrap(),
            (AxisRowParity::Ambiguous, true, false)
        );
        assert_eq!(
            cache
                .get_or_insert_window_with(key, 7, || Ok(certified()))
                .unwrap(),
            (certified(), false, false)
        );
        let failure = crate::HypervoxelError::AddressOverflow;
        assert_eq!(
            cache.get_or_insert_window_with(key, 4, || Err(failure.clone())),
            Err(failure)
        );
        assert_eq!(
            cache
                .get_or_insert_window_with(key, 8, || panic!("retained certified suffix"))
                .unwrap(),
            (certified(), true, false)
        );
    }
}
