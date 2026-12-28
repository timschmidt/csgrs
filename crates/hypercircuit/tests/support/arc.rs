//! Algebraic circular inputs shared by display and interchange tests.

use hypercircuit::Real;
use hyperlattice::Point2;
use hyperpath::{ArcDirection, ExplicitCircularArc};

/// Select a directed unit arc between two nearby first-quadrant rays.
/// As x² increases the angle decreases, so clockwise takes the short arc.
pub(super) fn algebraic_bend(direction: ArcDirection) -> ExplicitCircularArc {
    let unit = |x: Real| Point2::new(x.clone().sqrt().unwrap(), (Real::one() - x).sqrt().unwrap());
    ExplicitCircularArc::new(
        Point2::new(Real::zero(), Real::zero()),
        Real::one(),
        unit("0.5".parse().unwrap()),
        unit("0.500001".parse().unwrap()),
        direction,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap()
}
