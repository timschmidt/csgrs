//! Construct a Delaunay complex from three exact two-dimensional sites.

use hypertri::{PointD, PredicatePolicy, Real, TriangulationCertainty, TriangulationContext, nd};

/// Check both receipts and require one cell containing all three sites.
/// The geometric validator alone does not prove that any cell is present.
fn main() -> hypertri::Result<()> {
    let points = vec![
        PointD::new(vec![Real::from(0), Real::from(0)]),
        PointD::new(vec![Real::from(1), Real::from(0)]),
        PointD::new(vec![Real::from(0), Real::from(1)]),
    ];

    let context = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
    let complex = nd::delaunay_complex(&context, &points)?;
    assert_eq!(complex.certainty, TriangulationCertainty::Certified);
    let validation = complex.value.validate(&context)?;
    assert_eq!(validation.certainty, TriangulationCertainty::Certified);
    assert_eq!(complex.value.cells().len(), 1);
    let indices = complex.value.cells()[0].indices();
    assert!((0..points.len()).all(|site| indices.contains(&site)));
    Ok(())
}

/// Exercise the example's receipt and cell coverage assertions in the crate tests.
#[test]
fn triangle_covers_all_sites() -> hypertri::Result<()> {
    main()
}
