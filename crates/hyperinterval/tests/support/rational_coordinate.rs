//! Exact rational coordinates from dyadic line intersections, retaining the stored ratio parts.
use hyperreal::{ExactDyadicLine2, Rational};

/// Intersect y=x with a horizontal line at the given finite ordinate.
/// Fixture spans are finite and nonzero. The x-coordinate equals `y`,
/// while `span` influences the size and reduction state of its stored ratio.
pub fn coordinate(span: f64, y: f64) -> Rational {
    let line = ExactDyadicLine2::from_f64([0., 0.], [span, span]).unwrap();
    let (_, point) = line.intersection_point_f64([0., y], [span, y]).unwrap();
    point[0].exact_rational_ref().unwrap().clone()
}
