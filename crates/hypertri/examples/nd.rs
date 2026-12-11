//! Construct a Delaunay complex from three exact two-dimensional sites.

use hypertri::{PointD, PredicatePolicy, Real, TriangulationContext, nd};

/// Validate the complex under the construction policy and require a single triangular cell.
fn main() -> hypertri::Result<()> {
    let points = vec![
        PointD::new(vec![Real::from(0), Real::from(0)]),
        PointD::new(vec![Real::from(1), Real::from(0)]),
        PointD::new(vec![Real::from(0), Real::from(1)]),
    ];

    let context = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
    let complex = nd::delaunay_complex(&context, &points)?.value;
    complex.validate(&context)?;
    assert_eq!(complex.cells().len(), 1);
    Ok(())
}
