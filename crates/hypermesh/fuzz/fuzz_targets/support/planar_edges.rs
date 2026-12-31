//! Compare finite oriented faces by their edge multiplicities. One accumulator
//! serves a family of parallel planes with the same injective projection.

use hyperreal::Rational;
use std::collections::HashMap;

/// Endpoint changes along directed lines. The full 3D point locates the
/// plane and line intercept. Projected slope distinguishes lines through
/// that point, with `None` for a vertical. Finite support fixes the edge
/// multiplicity between consecutive endpoints, including after subdivision.
#[derive(Default)]
pub(crate) struct PlanarEdges {
    /// Net signed change at each endpoint. Rational keys compare and hash by value.
    counts: HashMap<([Rational; 3], Option<Rational>), i64>,
}

/// Accumulate exact directed edge weights for one choice of projection.
/// Fixture totals at every key must fit in an i64.
impl PlanarEdges {
    /// Whether every oriented line cancels. Compact planar face chains with
    /// the same boundary have identical signed face multiplicities.
    pub(crate) fn is_balanced(&self) -> bool {
        self.counts.values().all(|&n| n == 0)
    }

    /// Record a weighted directed segment. Interior endpoints cancel when a
    /// segment is subdivided, including for reversed or overlapping segments.
    /// Drop the same axis for every edge in this accumulator. Its normal
    /// component must be nonzero so the projection is injective on the plane.
    pub(crate) fn add_edge(
        &mut self,
        axis: usize,
        a: &[Rational; 3],
        b: &[Rational; 3],
        weight: i64,
    ) {
        let u = (axis + 1) % 3;
        let v = (axis + 2) % 3;
        let slope = if a[u] == b[u] {
            None
        } else {
            Some(
                (&b[v] - &a[v])
                    .checked_div(&(&b[u] - &a[u]))
                    .expect("nonvertical projected edge"),
            )
        };
        *self.counts.entry((a.clone(), slope.clone())).or_default() += weight;
        *self.counts.entry((b.clone(), slope)).or_default() -= weight;
    }
}
