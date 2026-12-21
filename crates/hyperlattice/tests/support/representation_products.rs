//! The timed representation workload and its deterministic test use the same operations.

use hyperlattice::{Complex, Matrix3, Real, Vector3};

/// Consume a retained scalar clone and return a self-dot, determinant
/// and complex cube. The positive exponent cannot request an inverse.
/// Scalar evaluation can be deferred until a consumer asks for a value.
#[inline]
pub(crate) fn evaluate(value: Real) -> (Real, Real, Complex) {
    let vector = Vector3::new([value.clone(), Real::one(), Real::from(2)]);
    let matrix = Matrix3::new([
        [value.clone(), Real::one(), Real::zero()],
        [Real::zero(), Real::from(2), Real::one()],
        [Real::one(), Real::zero(), Real::from(3)],
    ]);
    let complex = Complex::new(value, Real::one());
    (
        vector.dot(&vector),
        matrix.determinant(),
        complex.powi(3).expect("positive power"),
    )
}
