//! A shared intersection fixture for receipt replay within and across threads.
use hypercurve::{CircularArc2, Curve2, LineSeg2, Point2, Real};

/// A vertical diameter with a hidden zero in its center and a line crossing the right half.
pub(super) fn ambiguous_semicircle_and_line() -> (Curve2, Curve2) {
    let undecidable_zero = crate::support::terminally_unresolved_zero();
    let arc = Curve2::try_from(
        CircularArc2::try_from_center(
            Point2::from_values(3, 0),
            Point2::from_values(3, 2),
            Point2::new(Real::from(3_i8) + undecidable_zero, Real::one()),
            false,
        )
        .unwrap(),
    )
    .unwrap();
    let line = Curve2::try_from(
        LineSeg2::try_new(Point2::from_values(2, 1), Point2::from_values(5, 1)).unwrap(),
    )
    .unwrap();
    (arc, line)
}
