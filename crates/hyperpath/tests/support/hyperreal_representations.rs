//! Check translated square arrangements across all eight Hyperreal structural kinds.

use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperpath::{LineArrangementCellFaceClass, LinePathSegment, arrange_line_segments};
use hyperreal::{Rational, Real, StructuralKind};

/// Exercise all 64 pairs of independent translations. Empty input retains
/// the original side length two. The first byte cycles through lengths
/// 2..=17 and the second chooses the starting corner and traversal.
pub(super) fn check(data: &[u8]) {
    let side = 2 + i64::from(data.first().copied().unwrap_or(0) % 16);
    let order = data.get(1).copied().unwrap_or(0);
    let values = representative_values();
    for tx in &values {
        for ty in &values {
            let mut points = [
                Point2::new(tx.clone(), ty.clone()),
                Point2::new(tx + Real::from(side), ty.clone()),
                Point2::new(tx + Real::from(side), ty + Real::from(side)),
                Point2::new(tx.clone(), ty + Real::from(side)),
            ];
            points.rotate_left(usize::from(order % 4));
            if order & 4 != 0 {
                points.reverse();
            }
            let segments: [_; 4] = std::array::from_fn(|i| {
                LinePathSegment::new(
                    points[i].clone(),
                    points[(i + 1) % 4].clone(),
                    PredicatePolicy::STRICT,
                )
                .expect("strict square edge")
            });
            let report =
                arrange_line_segments(&segments, PredicatePolicy::STRICT).expect("exact square");
            let graph = &report.cell_graph;
            assert_eq!(graph.vertices.len(), 4);
            assert_eq!(graph.edges.len(), 4);
            assert_eq!(graph.half_edges.len(), 8);
            assert_eq!(graph.faces.len(), 2);
            for (class, sign) in [
                (LineArrangementCellFaceClass::Bounded, 1),
                (LineArrangementCellFaceClass::Exterior, -1),
            ] {
                let face = graph
                    .faces
                    .iter()
                    .find(|f| f.class == class)
                    .expect("both face walks");
                assert_eq!(face.half_edges.len(), 4);
                assert_eq!(
                    strict_order(&face.signed_area_twice, &Real::from(sign * 2 * side * side)),
                    Ordering::Equal
                );
            }
            for segment in &segments {
                assert_eq!(
                    strict_order(&segment.length_squared(), &Real::from(side * side)),
                    Ordering::Equal
                );
                assert!(segment.facts().axis_aligned.is_some());
            }
        }
    }
}

/// Require a strict order decision. Overlapping enclosures alone
/// cannot identify the underlying values. An unresolved order fails.
pub(super) fn strict_order(left: &Real, right: &Real) -> Ordering {
    compare_reals(left, right, PredicatePolicy::STRICT)
        .value()
        .expect("order of controlled measurements must resolve")
}

/// Build one value per structural kind and verify the dispatch inputs
/// before translating the square. The final sine is intentionally opaque.
fn representative_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().expect("positive"),
        Real::new(Rational::new(3)).ln().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::ProductConstant,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}
