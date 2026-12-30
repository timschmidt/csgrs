//! Exact graph and segment constructors for polynomial line section tests.

use hypercurve::{Curve2, LineSeg2, Point2, Real};

/// Preserve the selected graph domains when testing a native section.
#[path = "polynomial_graph.rs"]
mod graph;
pub(super) use graph::curves;

/// Construct a directed native segment between distinct Cartesian endpoints.
/// Its source parameter runs from zero to one.
pub(super) fn line(x0: Real, y0: Real, x1: Real, y1: Real) -> Curve2 {
    LineSeg2::try_new(Point2::new(x0, y0), Point2::new(x1, y1))
        .unwrap()
        .try_into()
        .unwrap()
}
