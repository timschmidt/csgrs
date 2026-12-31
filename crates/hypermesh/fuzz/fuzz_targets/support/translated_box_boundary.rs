//! Compare oriented polygonal boundaries in the common translation frame of
//! one to four axis-aligned boxes. Each coordinate needs a rational proof.
//! The integer fixture uses zero translation.

use crate::planar_edges::PlanarEdges;

use hypermesh::{BooleanMeshResult, BooleanOp, Point3, Real};
use hyperreal::Rational;

/// Low and high corners of a positive-volume box in the local integer frame.
pub(super) type Bounds = ([i64; 3], [i64; 3]);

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

/// Oriented edges grouped by the axis normal to each box face.
#[derive(Default)]
struct EdgeChanges {
    /// Parallel planes use one projection. Full endpoints distinguish their offsets.
    planes: [PlanarEdges; 3],
}

impl EdgeChanges {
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
                    self.planes[axis].add_edge(axis, &corners[i], &corners[(i + 1) % 4], sign);
                }
            }
        }
    }
}

/// Coefficient of a nonempty subset intersection in the result indicator.
/// Union expands 1 − ∏(1 − xᵢ), difference expands x₀ times the product of (1 − xᵢ)
/// over the remaining operands, and parity expands (1 − ∏(1 − 2xᵢ))/2.
/// Operand zero occupies the low bit. At most four boxes give magnitude ≤ 8.
fn coefficient(op: BooleanOp, subset: u32, all: u32) -> i64 {
    let degree = subset.count_ones();
    match op {
        BooleanOp::Intersection => i64::from(subset == all),
        BooleanOp::Difference if subset & 1 == 0 => 0,
        BooleanOp::Union | BooleanOp::Difference => (-1_i64).pow(degree - 1),
        BooleanOp::SymmetricDifference => (-2_i64).pow(degree - 1),
    }
}

/// Compare a validated, nondegenerate row to the bounded result on one to
/// four boxes. The indicator expansion gives at most fifteen intersections.
/// Linearity gives the oriented boundary even when operands coincide.
/// Lower-dimensional intersections make no contribution after regularization.
///
/// Endpoint changes fix edge multiplicities on each line because they vanish
/// beyond the finite segments. Those edges fix signed face multiplicities
/// on each plane for the same reason. Retriangulation and subdivision are
/// immaterial. Check mesh validity, canonical emptiness and provenance separately.
pub(super) fn matches(
    vertices: &[[Rational; 3]],
    row: &BooleanMeshResult,
    op: BooleanOp,
    boxes: &[Bounds],
) -> bool {
    assert!((1..=4).contains(&boxes.len()));
    if row.exterior_inside {
        return false;
    }
    let mut changes = EdgeChanges::default();
    for triangle in &row.triangles {
        let [a, b, c] = triangle.map(|index| &vertices[index as usize]);
        let Some(axis) = (0..3).find(|&axis| a[axis] == b[axis] && b[axis] == c[axis]) else {
            return false;
        };
        for (start, end) in [(a, b), (b, c), (c, a)] {
            changes.planes[axis].add_edge(axis, start, end, 1);
        }
    }
    let all = (1_u32 << boxes.len()) - 1;
    for subset in 1..=all {
        let weight = coefficient(op, subset, all);
        if weight == 0 {
            continue;
        }
        let (mut low, mut high) = boxes[subset.trailing_zeros() as usize];
        let mut rest = subset & (subset - 1);
        while rest != 0 {
            let (min, max) = boxes[rest.trailing_zeros() as usize];
            for axis in 0..3 {
                low[axis] = low[axis].max(min[axis]);
                high[axis] = high[axis].min(max[axis]);
            }
            rest &= rest - 1;
        }
        changes.add_box(low, high, -weight);
    }
    changes.planes.iter().all(PlanarEdges::is_balanced)
}
