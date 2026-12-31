//! Shared polygon input normalization.
//!
//! Polygon triangulation algorithms should consume this module rather than
//! reading hole indices independently. The separation keeps region semantics
//! explicit and prevents algorithms from interpreting the same flat input
//! differently.

use crate::error::{Error, Result};
#[cfg(any(feature = "earcut", all(feature = "cdt", feature = "runtime-select")))]
use crate::predicate_evaluator::PredicateEvaluator;
use crate::types::ExactPoint;

/// Reserve a known number of planar records before filling the array.
/// Preserve the failing operation and the collection's original cause for
/// both unaddressable capacities and allocator refusal.
pub(crate) fn polygon_buffer<T>(count: usize, operation: &'static str) -> Result<Vec<T>> {
    let mut buffer = Vec::new();
    buffer
        .try_reserve_exact(count)
        .map_err(|source| Error::ReservationFailed { operation, source })?;
    Ok(buffer)
}

/// Copy a slice into one fallibly reserved table. Nested storage owned by
/// each cloned element can still allocate independently.
#[cfg(any(feature = "cdt", feature = "runtime-select"))]
pub(crate) fn copy_buffer<T: Clone>(values: &[T], operation: &'static str) -> Result<Vec<T>> {
    let mut buffer = polygon_buffer(values.len(), operation)?;
    buffer.extend_from_slice(values);
    Ok(buffer)
}

/// Half-open vertex offsets. The range owns no coordinates and can outlive the input.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RingRange {
    /// First vertex index in the flat input.
    pub start: usize,
    /// One-past-the-end vertex index in the flat input.
    pub end: usize,
}

impl RingRange {
    /// Number of indices in the half-open interval. Reversed bounds give zero.
    pub const fn len(self) -> usize {
        self.end.saturating_sub(self.start)
    }

    /// Returns true for equal or reversed bounds without accessing any vertices.
    pub const fn is_empty(self) -> bool {
        self.start >= self.end
    }
}

/// Owned offsets for a validated layout. Coordinate geometry is checked by consumers.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PolygonRings {
    /// Exterior interval, empty only for empty input.
    exterior: RingRange,
    /// Consecutive hole intervals in authored order.
    holes: Vec<RingRange>,
}

impl PolygonRings {
    /// Return the raw exterior interval, retaining any explicit closing vertex.
    pub const fn exterior(&self) -> RingRange {
        self.exterior
    }

    /// Borrow the raw hole intervals in increasing start order.
    pub fn holes(&self) -> &[RingRange] {
        &self.holes
    }

    /// Returns true when the polygon has holes.
    pub fn has_holes(&self) -> bool {
        !self.holes.is_empty()
    }
}

/// Check the flat buffer layout without evaluating any coordinates. The empty
/// buffer with no holes yields an empty exterior. Otherwise every ring needs
/// at least three entries and the hole starts must increase strictly inside
/// the buffer. Violations return [`Error::InvalidInput`]. Explicit closing
/// vertices count toward this raw length. Failure to store the hole
/// ranges returns [`Error::ReservationFailed`].
pub fn rings_from_hole_indices(
    vertices: &[ExactPoint],
    hole_indices: &[usize],
) -> Result<PolygonRings> {
    if vertices.is_empty() {
        if hole_indices.is_empty() {
            return Ok(PolygonRings {
                exterior: RingRange { start: 0, end: 0 },
                holes: Vec::new(),
            });
        }
        return Err(Error::InvalidInput {
            reason: "holes require exterior vertices",
        });
    }

    let mut previous = 0;
    for &hole_start in hole_indices {
        if hole_start <= previous || hole_start >= vertices.len() {
            return Err(Error::InvalidInput {
                reason: "hole indices must be strictly increasing interior starts",
            });
        }
        previous = hole_start;
    }

    let exterior_end = hole_indices.first().copied().unwrap_or(vertices.len());
    if exterior_end < 3 {
        return Err(Error::InvalidInput {
            reason: "exterior ring requires at least three vertices",
        });
    }

    let mut holes = polygon_buffer(hole_indices.len(), "partition polygon holes")?;
    for (i, &start) in hole_indices.iter().enumerate() {
        let end = hole_indices.get(i + 1).copied().unwrap_or(vertices.len());
        if end - start < 3 {
            return Err(Error::InvalidInput {
                reason: "hole ring requires at least three vertices",
            });
        }
        holes.push(RingRange { start, end });
    }

    Ok(PolygonRings {
        exterior: RingRange {
            start: 0,
            end: exterior_end,
        },
        holes,
    })
}

/// Collect a validated in-bounds range in order, omitting one repeated closing
/// point when equality is decided. Its predicate certainty joins the evaluator;
/// undecided equality leaves the operation incomplete. Propagate a refused index table.
#[cfg(any(
    feature = "earcut",
    all(test, feature = "cdt", feature = "runtime-select")
))]
pub(crate) fn open_ring_indices(
    evaluator: &PredicateEvaluator,
    vertices: &[ExactPoint],
    range: RingRange,
) -> Result<Vec<usize>> {
    let range = open_ring_range(evaluator, vertices, range)?;
    let mut indices = polygon_buffer(range.len(), "open polygon ring")?;
    indices.extend(range);
    Ok(indices)
}

/// Borrow the contiguous index range after testing for explicit closure.
/// Callers supply an in-bounds range from a validated layout. Empty ranges
/// and singletons need no predicate or coordinate access. Longer ranges use
/// the active policy for endpoint equality and propagate an unresolved result.
///
/// # Panics
///
/// A range of length at least two outside the vertex buffer can panic.
#[cfg(any(feature = "earcut", all(feature = "cdt", feature = "runtime-select")))]
pub(crate) fn open_ring_range(
    evaluator: &PredicateEvaluator,
    vertices: &[ExactPoint],
    range: RingRange,
) -> Result<std::ops::Range<usize>> {
    let mut end = range.end;
    if range.len() >= 2
        && crate::predicates::points_equal(evaluator, &vertices[range.start], &vertices[end - 1])?
    {
        end -= 1;
    }
    Ok(range.start..end)
}

#[cfg(all(
    test,
    any(feature = "earcut", all(feature = "cdt", feature = "runtime-select"))
))]
/// Point-equality normalization on short and explicitly closed source ranges.
mod tests {
    use super::*;
    use crate::context::TriangulationContext;
    use crate::types::Real;

    /// Keep a singleton and omit the repeated endpoint of a closed triangle.
    #[test]
    fn open_ring_handles_short_and_explicitly_closed_ranges() {
        let context = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let evaluator = PredicateEvaluator::new(&context);
        let points = vec![
            ExactPoint::new(Real::from(0), Real::from(0)),
            ExactPoint::new(Real::from(2), Real::from(0)),
            ExactPoint::new(Real::from(0), Real::from(2)),
            ExactPoint::new(Real::from(0), Real::from(0)),
        ];

        assert_eq!(
            open_ring_indices(&evaluator, &points, RingRange { start: 1, end: 2 }).unwrap(),
            vec![1]
        );
        assert_eq!(
            open_ring_indices(&evaluator, &points, RingRange { start: 0, end: 4 }).unwrap(),
            vec![0, 1, 2]
        );
    }
}

/// Publicly constructed half-open ranges follow the slice iterator’s empty-range convention.
#[test]
fn reversed_public_ring_range_is_empty() {
    let range = RingRange {
        start: usize::MAX,
        end: 0,
    };
    assert_eq!(range.len(), 0);
    assert!(range.is_empty());
}
