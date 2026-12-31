//! Validate unconstrained and constrained triangulations of the same four integer sites.

use hypertri::{
    Constraint, Point2, PredicatePolicy, Real, TriangulationCertainty, TriangulationContext, cdt,
};

/// Require certified construction and validation with and without two protected
/// sides. Either diagonal is legal because the four sites are cocircular.
fn main() -> hypertri::Result<()> {
    let points = vec![
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(2), Real::from(0)),
        Point2::new(Real::from(2), Real::from(2)),
        Point2::new(Real::from(0), Real::from(2)),
    ];

    let context = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
    let delaunay = cdt::delaunay(&context, &points)?;
    assert_eq!(delaunay.certainty, TriangulationCertainty::Certified);
    let validation = delaunay.value.validate(&context)?;
    assert_eq!(validation.certainty, TriangulationCertainty::Certified);
    assert_eq!(delaunay.value.triangles().len(), 2);

    let sides = [Constraint::new(0, 1), Constraint::new(1, 2)];
    let constrained = cdt::constrained_delaunay(&context, &points, &sides)?;
    assert_eq!(constrained.certainty, TriangulationCertainty::Certified);
    let validation = constrained.value.validate(&context)?;
    assert_eq!(validation.certainty, TriangulationCertainty::Certified);
    assert_eq!(constrained.value.constraints(), sides);
    assert_eq!(constrained.value.triangles().len(), 2);
    Ok(())
}

/// Exercise the example's receipt and protected-side assertions in the crate tests.
#[test]
fn square_with_and_without_constraints() -> hypertri::Result<()> {
    main()
}
