//! Resource measurements of exact Hyperreal scalars stored in atlas results.
use hyperreal::Real;

use crate::Shape;

/// How a result's resource reader counts the nodes of several scalar expressions.
#[derive(Clone, Copy, Debug)]
pub enum ScalarNodes {
    /// Report the largest individual scalar graph.
    Maximum,
    /// Count scalar entries, including repeated references and exact rationals.
    Coordinates,
    /// Sum individual graph sizes. Shared nodes in separate coordinates count
    /// once per coordinate that references them.
    Sum,
}

/// Adapt Hyperreal’s representation measures to the atlas result fields.
impl Shape {
    /// Measure each scalar with the supplied per-graph node limit. Depth and
    /// counted payload width are independent maxima. [`Real::representation_size`]
    /// counts canonical numerator and denominator bits for rationals and magnitude
    /// bits for selected integer payloads. An empty collection has zero shape.
    /// A truncated traversal or an unrepresentable total yields `None`.
    /// The limit bounds each opaque graph walk. It does not bound aggregate
    /// work, rational normalization or memory use.
    pub fn from_scalars<'a>(
        values: impl IntoIterator<Item = &'a Real>,
        node_limit: usize,
        nodes: ScalarNodes,
    ) -> Option<Self> {
        values
            .into_iter()
            .try_fold(Self::default(), |shape, value| {
                let size = value.representation_size(node_limit);
                if !size.complete {
                    return None;
                }
                let count = size.nodes as u64;
                Some(Self {
                    nodes: match nodes {
                        ScalarNodes::Coordinates => shape.nodes.checked_add(1)?,
                        ScalarNodes::Maximum => shape.nodes.max(count),
                        ScalarNodes::Sum => shape.nodes.checked_add(count)?,
                    },
                    depth: shape.depth.max(size.depth as u64),
                    bits: shape.bits.max(size.max_rational_bits),
                })
            })
    }
}

#[cfg(test)]
/// Regression fixtures for completed, empty and truncated scalar traversals.
mod tests {
    use super::*;

    /// A later truncated graph invalidates even earlier completed maxima. A
    /// sufficient limit recovers the same results regardless of operand order.
    #[test]
    fn truncated_coordinate_cannot_publish_a_shape() {
        let rational = Real::from(255);
        let opaque = Real::one().sin();
        let size = opaque.representation_size(128);
        assert!(size.complete && size.nodes > 0);
        for (nodes, expected) in [
            (ScalarNodes::Maximum, size.nodes as u64),
            (ScalarNodes::Sum, size.nodes as u64),
            (ScalarNodes::Coordinates, 2),
        ] {
            for pair in [[&rational, &opaque], [&opaque, &rational]] {
                assert_eq!(Shape::from_scalars(pair, 0, nodes), None);
                assert_eq!(
                    Shape::from_scalars(pair, 128, nodes),
                    Some(Shape {
                        nodes: expected,
                        depth: size.depth as u64,
                        bits: 9.max(size.max_rational_bits),
                    })
                );
            }
        }
    }

    /// Empty results have a shape and repeated references preserve the reader's
    /// chosen node convention. Named roots need no opaque-graph traversal.
    #[test]
    fn empty_and_repeated_roots_keep_their_node_conventions() {
        let root = Real::from(2).sqrt().unwrap();
        for (nodes, count) in [
            (ScalarNodes::Maximum, 1),
            (ScalarNodes::Sum, 2),
            (ScalarNodes::Coordinates, 2),
        ] {
            assert_eq!(Shape::from_scalars([], 0, nodes), Some(Shape::default()));
            assert_eq!(
                Shape::from_scalars([&root, &root], 0, nodes),
                Some(Shape {
                    nodes: count,
                    depth: 1,
                    bits: 3
                })
            );
        }
    }
}
