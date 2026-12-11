//! Compare oriented polygonal boundaries in the common translation frame of
//! two axis-aligned boxes. Each coordinate must have an exact rational proof.

use std::collections::HashMap;

use hypermesh::{BooleanMeshResult, BooleanOp, Point3, Real};
use hyperreal::Rational;

/// Undo the common translation without rounding. Decline the whole chart if
/// any output coordinate lacks a rational normal form in this frame.
pub(super) fn local_vertices(vertices: &[Point3], base: &Real) -> Option<Vec<[Rational; 3]>> {
    vertices
        .iter()
        .map(|p| {
            Some([
                (&p.x - base).exact_rational_normal_form()?,
                (&p.y - base).exact_rational_normal_form()?,
                (&p.z - base).exact_rational_normal_form()?,
            ])
        })
        .collect()
}

/// Endpoint changes of directed edge multiplicity on each line in a face
/// plane. The key holds the normal axis, full point and projected slope.
/// The point fixes the plane and line intercept. `None` denotes a vertical line.
#[derive(Default)]
struct EdgeChanges {
    /// Net change at each endpoint. Rational equality and hashing use the
    /// canonical value, independently of any cached arithmetic facts.
    counts: HashMap<(usize, [Rational; 3], Option<Rational>), i64>,
}

impl EdgeChanges {
    /// Record a weighted directed segment. Interior endpoints cancel when a
    /// segment is subdivided, including for reversed or overlapping segments.
    fn add_edge(&mut self, axis: usize, a: &[Rational; 3], b: &[Rational; 3], weight: i64) {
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
        *self
            .counts
            .entry((axis, a.clone(), slope.clone()))
            .or_default() += weight;
        *self.counts.entry((axis, b.clone(), slope)).or_default() -= weight;
    }

    /// Add the six outward rectangular faces directly from box bounds. Empty
    /// intersections and lower-dimensional contacts have no regularized faces.
    fn add_box(&mut self, low: [i64; 3], high: [i64; 3], weight: i64) {
        if weight == 0 || (0..3).any(|axis| low[axis] >= high[axis]) {
            return;
        }
        for axis in 0..3 {
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            for (plane, sign) in [(low[axis], -weight), (high[axis], weight)] {
                let corners = [
                    (low[u], low[v]),
                    (high[u], low[v]),
                    (high[u], high[v]),
                    (low[u], high[v]),
                ]
                .map(|(x, y)| {
                    let mut p = low;
                    p[axis] = plane;
                    p[u] = x;
                    p[v] = y;
                    p.map(Rational::new)
                });
                for i in 0..4 {
                    self.add_edge(axis, &corners[i], &corners[(i + 1) % 4], sign);
                }
            }
        }
    }
}

/// Compare each face plane as a compact oriented planar chain. The boundary
/// of the expected solid follows by linearity from the indicator functions of
/// the two boxes and their intersection. On each line, endpoint changes fix
/// the edge multiplicities because they vanish beyond the finite segments.
/// On each plane, those edges fix the signed face multiplicities for the same
/// reason. Coplanar retriangulation and edge subdivision preserve the test.
/// Mesh validity and provenance are separate checks.
pub(super) fn matches(
    vertices: &[[Rational; 3]],
    row: &BooleanMeshResult,
    op: BooleanOp,
    shift: [i64; 3],
) -> bool {
    let mut changes = EdgeChanges::default();
    for triangle in &row.triangles {
        let [a, b, c] = triangle.map(|index| &vertices[index as usize]);
        let Some(axis) = (0..3).find(|&axis| a[axis] == b[axis] && b[axis] == c[axis]) else {
            return false;
        };
        for (start, end) in [(a, b), (b, c), (c, a)] {
            changes.add_edge(axis, start, end, 1);
        }
    }
    let (left, right, intersection) = match op {
        BooleanOp::Union => (1, 1, -1),
        BooleanOp::Intersection => (0, 0, 1),
        BooleanOp::Difference => (1, 0, -1),
        BooleanOp::SymmetricDifference => (1, 1, -2),
    };
    let high = shift.map(|n| n + 3);
    changes.add_box([0; 3], [3; 3], -left);
    changes.add_box(shift, high, -right);
    changes.add_box(
        shift.map(|n| n.max(0)),
        high.map(|n| n.min(3)),
        -intersection,
    );
    changes.counts.values().all(|&n| n == 0)
}
