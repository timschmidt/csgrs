//! Conservative candidate scheduling shared by native polygons, points and disks.

use std::collections::HashMap;

use crate::PcbGeometryUncertainty;
use crate::geometry::Rect;
use crate::operations::{buffer, collect_buffer, reservation_failure};

use super::{Candidates, Neighborhood, SPATIAL_GRID_EPSILON, bucket_coordinate};

/// Each indexed enclosure occupies all cells between its endpoint keys.
/// Monotone conversion preserves closed contacts despite rounding/saturation.
/// Unknown or oversized enclosures remain explicit fallback candidates.
pub(super) struct EnvelopeSpatialIndex {
    /// Source indexes in each occupied grid cell. A large feature may occupy several cells.
    buckets: HashMap<(i64, i64), Vec<usize>>,
    /// Outward finite enclosures in original order, with gaps for unknown bounds.
    bounds: Vec<Option<Rect<f64>>>,
    /// Entries without a bounded cell range. Axis refinement can still reject
    /// an oversized box when its finite bounds prove separation.
    unindexed: Vec<usize>,
    /// Maximum of the upper median positive finite span, finite nominal
    /// radius and minimum grid stride. Later queries can use a different radius.
    cell_size: f64,
}

impl EnvelopeSpatialIndex {
    /// Size the grid from finite positive spans and the nominal radius.
    /// Retain source indexes when a box is missing or spans too many cells.
    /// A refused span, cell, bucket or fallback allocation rejects the
    /// entire index. A missing enclosure remains an ordinary candidate.
    pub(super) fn new(
        bounds: Vec<Option<Rect<f64>>>,
        nominal_radius: f64,
    ) -> Result<Self, PcbGeometryUncertainty> {
        let mut spans = collect_buffer(
            bounds
                .iter()
                .flatten()
                .map(|bounds| bounds.width().max(bounds.height()))
                .filter(|span| span.is_finite() && *span > 0.0),
            "spatial-spans",
            None,
        )?;
        spans.sort_unstable_by(f64::total_cmp);
        let median = spans.get(spans.len() / 2).copied().unwrap_or(0.0);
        drop(spans);
        let radius = if nominal_radius.is_finite() {
            nominal_radius.max(0.0)
        } else {
            0.0
        };
        let cell_size = median.max(radius).max(SPATIAL_GRID_EPSILON);
        let mut buckets = HashMap::<_, Vec<_>>::new();
        let mut unindexed = Vec::new();
        for (index, bound) in bounds.iter().enumerate() {
            let Some((min_x, max_x, min_y, max_y)) = bound
                .as_ref()
                .and_then(|bound| cell_range(bound, 0.0, cell_size))
            else {
                unindexed
                    .try_reserve(1)
                    .map_err(|e| reservation_failure("spatial-unindexed", None, 1, e))?;
                unindexed.push(index);
                continue;
            };
            for x in min_x..=max_x {
                for y in min_y..=max_y {
                    // Only a new key can require growth at capacity.
                    if buckets.len() == buckets.capacity() && !buckets.contains_key(&(x, y)) {
                        buckets
                            .try_reserve(1)
                            .map_err(|e| reservation_failure("spatial-cells", None, 1, e))?;
                    }
                    let bucket = buckets.entry((x, y)).or_default();
                    bucket
                        .try_reserve(1)
                        .map_err(|e| reservation_failure("spatial-bucket", None, 1, e))?;
                    bucket.push(index);
                }
            }
        }
        Ok(Self {
            buckets,
            bounds,
            unindexed,
            cell_size,
        })
    }

    /// Count occupied cells, excluding the unindexed fallback list.
    pub(super) fn bucket_count(&self) -> usize {
        self.buckets.len()
    }

    /// Query an indexed enclosure, including its own position. The caller
    /// supplies a valid source index and an upper bound on the radius.
    pub(super) fn near_index(&self, index: usize, radius: f64) -> Candidates {
        self.near_enclosure(self.bounds[index], radius)
    }

    /// Query only the selected sources, in order. Apply the filter before
    /// searching the grid. Every other entry remains a possible neighbor,
    /// including skipped sources, unknown bounds and coincident profiles.
    /// A refused candidate list yields an error at that source.
    pub(super) fn neighborhoods(
        &self,
        radius: f64,
        select: impl Fn(usize) -> bool,
    ) -> impl Iterator<Item = Neighborhood> {
        self.bounds
            .iter()
            .enumerate()
            .filter(move |(i, _)| select(*i))
            .map(move |(i, &bounds)| {
                let mut nearby = self.near_enclosure_by_axis(bounds, radius)?;
                nearby.retain(|&j| i != j);
                Ok((i, nearby))
            })
    }

    /// Keep only later entries whose closed boxes may be within the
    /// radius along both axes. A shared grid cell can be much wider than
    /// the actual query. Round sums outward and keep missing bounds.
    pub(super) fn later_candidates_near(&self, index: usize, radius: f64) -> Candidates {
        let mut candidates = self.near_index(index, radius)?;
        candidates.retain(|&other| {
            other > index && may_be_within(self.bounds[index], self.bounds[other], radius)
        });
        Ok(candidates)
    }

    /// Refine the grid result with outward axis bounds, keeping source
    /// order and all candidates without enough evidence for separation.
    pub(super) fn near_enclosure_by_axis(
        &self,
        bounds: Option<Rect<f64>>,
        radius: f64,
    ) -> Candidates {
        let mut candidates = self.near_enclosure(bounds, radius)?;
        candidates.retain(|&other| may_be_within(bounds, self.bounds[other], radius));
        Ok(candidates)
    }

    /// Return unique ascending source indices. A missing box or a query
    /// beyond the cell limit returns the full source range. Otherwise merge
    /// unindexed sources with bucket hits, including repeated hits for boxes
    /// that cross cells, before sorting and deduplicating.
    /// Fail before returning any hits if a buffer cannot grow, even if
    /// those hits might disappear during deduplication or axis refinement.
    pub(super) fn near_enclosure(&self, bounds: Option<Rect<f64>>, radius: f64) -> Candidates {
        let Some((min_x, max_x, min_y, max_y)) =
            bounds.and_then(|bounds| cell_range(&bounds, radius, self.cell_size))
        else {
            return collect_buffer(0..self.bounds.len(), "spatial-candidates", None);
        };
        let mut candidates = buffer(self.unindexed.len(), "spatial-candidates", None)?;
        candidates.extend_from_slice(&self.unindexed);
        for x in min_x..=max_x {
            for y in min_y..=max_y {
                if let Some(bucket) = self.buckets.get(&(x, y)) {
                    candidates.try_reserve(bucket.len()).map_err(|e| {
                        reservation_failure("spatial-candidates", None, bucket.len(), e)
                    })?;
                    candidates.extend_from_slice(bucket);
                }
            }
        }
        candidates.sort_unstable();
        candidates.dedup();
        Ok(candidates)
    }
}

/// Two closed envelopes may be within the supplied distance only
/// if neither axis proves a larger gap. Round sums upward so contact
/// survives, including overflow. Unknown boxes or nonfinite distances
/// cannot rule out a pair. Negative distances use the zero-radius box.
fn may_be_within(left: Option<Rect<f64>>, right: Option<Rect<f64>>, radius: f64) -> bool {
    let (Some(left), Some(right)) = (left, right) else {
        return true;
    };
    if !radius.is_finite() {
        return true;
    }
    let upper = |value: f64| (value + radius.max(0.0)).next_up();
    upper(left.max().x) >= right.min().x
        && upper(right.max().x) >= left.min().x
        && upper(left.max().y) >= right.min().y
        && upper(right.max().y) >= left.min().y
}

/// Expand a finite box outward and bound the resulting inclusive grid
/// rectangle to 256 cells. Decline on overflow, nonfinite radius or
/// excessive span so the caller can retain candidates without enumeration.
fn cell_range(bounds: &Rect<f64>, radius: f64, cell_size: f64) -> Option<(i64, i64, i64, i64)> {
    if !radius.is_finite() {
        return None;
    }
    let radius = radius.max(0.0);
    let lower = |value: f64| {
        if radius == 0.0 {
            value
        } else {
            (value - radius).next_down()
        }
    };
    let upper = |value: f64| {
        if radius == 0.0 {
            value
        } else {
            (value + radius).next_up()
        }
    };
    let coordinates = [
        lower(bounds.min().x),
        upper(bounds.max().x),
        lower(bounds.min().y),
        upper(bounds.max().y),
    ];
    if !coordinates.iter().all(|coordinate| coordinate.is_finite()) {
        return None;
    }
    let [min_x, max_x, min_y, max_y] = coordinates.map(|value| bucket_coordinate(value, cell_size));
    let width = i128::from(max_x) - i128::from(min_x) + 1;
    let height = i128::from(max_y) - i128::from(min_y) + 1;
    // Bound scheduling work without dropping large or unrepresentable boxes.
    (width > 0 && height > 0 && width.saturating_mul(height) <= 256)
        .then_some((min_x, max_x, min_y, max_y))
}

/// Count both endpoint cells. A single row of 256 cells fits, the next
/// cell forces fallback, and the same cap applies to the two-dimensional product.
#[test]
fn cell_limit_counts_the_closed_grid_rectangle() {
    use crate::geometry::Coord;

    let range = |x, y| {
        let bounds = Rect::new(Coord { x: 0.0, y: 0.0 }, Coord { x, y });
        cell_range(&bounds, 0.0, 1.0)
    };
    assert_eq!(range(255.0, 0.0), Some((0, 255, 0, 0)));
    assert_eq!(range(256.0, 0.0), None);
    assert_eq!(range(15.0, 15.0), Some((0, 15, 0, 15)));
    assert_eq!(range(15.0, 16.0), None);
}
