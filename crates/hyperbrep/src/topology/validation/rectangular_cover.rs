//! Exact multiplicity-one coverage after scalar boundaries have been ordered.
//!
//! Sweeping rectangle events needs linear storage in the rectangles and x cuts;
//! it does not materialize the Cartesian product of the two coordinate grids.
use crate::{BuildError, GeometryError};
use hyperreal::Problem;

#[derive(Clone, Copy)]
/// Change in multiplicity on one half-open horizontal span at a y cut.
struct Event {
    /// Height index where the span starts or stops contributing.
    y: usize,
    /// Inclusive left index of the span.
    start: usize,
    /// Exclusive right index of the span.
    end: usize,
    /// One on a bottom edge and minus one on a top edge.
    delta: i64,
}
#[derive(Clone, Copy, Default)]
/// Extrema of a horizontal interval, including its own offset and excluding ancestor offsets.
struct Node {
    /// Least cell multiplicity in this subtree relative to ancestor offsets.
    minimum: i64,
    /// Greatest cell multiplicity in this subtree relative to ancestor offsets.
    maximum: i64,
    /// Accumulated changes applied to the entire interval without descending.
    offset: i64,
}
/// Reserve an empty typed vector, distinguishing an unrepresentable layout from a refused allocation.
fn reserved<T>(count: usize) -> Result<Vec<T>, BuildError> {
    std::alloc::Layout::array::<T>(count)
        .map_err(|_| GeometryError::Numeric(Problem::OutOfRange))?;
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|_| GeometryError::Numeric(Problem::Exhausted))?;
    Ok(values)
}
/// Segment tree over elementary x cells for the current y slab.
struct Coverage {
    /// Heap-indexed tree with its root at index one.
    nodes: Vec<Node>,
    /// Number of elementary horizontal cells in the admitted grid.
    width: usize,
}
impl Coverage {
    /// Allocate zero multiplicities for a positive width, checking the tree size before allocation.
    fn new(width: usize) -> Result<Self, BuildError> {
        let count = width
            .checked_mul(4)
            .ok_or(GeometryError::Numeric(Problem::OutOfRange))?;
        let mut nodes = reserved(count)?;
        nodes.resize(count, Node::default());
        Ok(Self { nodes, width })
    }
    /// Apply a validated event to the tree rooted at the entire horizontal interval.
    fn update(&mut self, event: Event) {
        self.add(1, 0, self.width, event);
    }
    /// Apply the event on intersecting descendants and recompute both extrema.
    /// Halving bounds recursion by the host word width. Valid events cannot split a leaf.
    fn add(&mut self, node: usize, left: usize, right: usize, event: Event) {
        if event.start <= left && right <= event.end {
            let cell = &mut self.nodes[node];
            cell.minimum += event.delta;
            cell.maximum += event.delta;
            cell.offset += event.delta;
            return;
        }
        let middle = left + (right - left) / 2;
        if event.start < middle {
            self.add(2 * node, left, middle, event);
        }
        if event.end > middle {
            self.add(2 * node + 1, middle, right, event);
        }
        let minimum = self.nodes[2 * node]
            .minimum
            .min(self.nodes[2 * node + 1].minimum);
        let maximum = self.nodes[2 * node]
            .maximum
            .max(self.nodes[2 * node + 1].maximum);
        self.nodes[node].minimum = self.nodes[node].offset + minimum;
        self.nodes[node].maximum = self.nodes[node].offset + maximum;
    }
    /// Test both root extrema to certify a uniform count across the current slab.
    fn uniformly(&self, count: i64) -> bool {
        self.nodes[1].minimum == count && self.nodes[1].maximum == count
    }
}

/// Half-open index rectangles `[x0, x1) × [y0, y1)` cover every cell exactly once.
/// Index ordering must already correspond to strictly ordered exact coordinates.
/// Empty grids, malformed rectangles, gaps and multiple coverage give `false`.
/// Counts and allocation layouts that cannot be represented give `OutOfRange`;
/// an event or tree reservation failure gives `Exhausted`. Storage is linear
/// in the rectangle count and width, independent of the number of y cells.
pub(super) fn exactly_covers(
    width: usize,
    height: usize,
    rectangles: &[[usize; 4]],
) -> Result<bool, BuildError> {
    if width == 0 || height == 0 || rectangles.is_empty() {
        return Ok(false);
    }
    // Every live multiplicity and tree offset is bounded by the rectangle count.
    i64::try_from(rectangles.len()).map_err(|_| GeometryError::Numeric(Problem::OutOfRange))?;
    let count = rectangles
        .len()
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(Problem::OutOfRange))?;
    let mut events = reserved(count)?;
    for &[start, end, bottom, top] in rectangles {
        if start >= end || end > width || bottom >= top || top > height {
            return Ok(false);
        }
        events.push(Event {
            y: bottom,
            start,
            end,
            delta: 1,
        });
        events.push(Event {
            y: top,
            start,
            end,
            delta: -1,
        });
    }
    events.sort_unstable_by_key(|event| event.y);
    let mut coverage = Coverage::new(width)?;
    let mut previous_y = 0;
    let mut index = 0;
    while index < events.len() {
        let y = events[index].y;
        if y > previous_y && !coverage.uniformly(1) {
            return Ok(false);
        }
        while index < events.len() && events[index].y == y {
            coverage.update(events[index]);
            index += 1;
        }
        previous_y = y;
    }
    Ok(previous_y == height && coverage.uniformly(0))
}
