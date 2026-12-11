//! Triangulate an exact integer triangle through the polygon API.

use hypertri::{Point2, PredicatePolicy, Real, TriangulationContext};

/// Check that Earcut returns one triangle with a certified predicate receipt.
fn main() -> hypertri::Result<()> {
    let points = vec![
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(1), Real::from(0)),
        Point2::new(Real::from(0), Real::from(1)),
    ];

    let context = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
    let outcome = hypertri::earcut(&context, &points, &[])?;
    assert_eq!(
        outcome.certainty,
        hypertri::TriangulationCertainty::Certified
    );
    assert_eq!(outcome.value.len(), 3);
    Ok(())
}
