//! Row-major integer fixtures shared by the matrix timing and allocation runs.
//!
//! The inverse workloads materialize the inverse and verify both matrix
//! products on every call. A successful run includes the products' cost.
//! The one-shot CORE path also transfers the raw binary64 observations.
//! See [`crate::linear::InverseCheck`] for the separate exact check.

use hyperlattice::{Matrix3, Matrix4, Real};

/// Resolve only current inverse-product IDs. The retained native constructor
/// copies this same input before the measurement loop.
pub(super) fn inverse_input(id: &str) -> Option<&'static [i64]> {
    match id {
        "matrix3.inverse_products" => Some(&LEFT3),
        "matrix4.inverse_products" => Some(&LEFT4),
        _ => None,
    }
}

/// Input to order-3 unary and binary probes. Its determinant is 28.
pub const LEFT3: [i64; 9] = [2, -1, 3, 4, 0, 5, -2, 7, 1];

/// Second operand for the order-3 sum, difference and product.
pub const RIGHT3: [i64; 9] = [1, 2, 0, -3, 4, 1, 5, -2, 6];

/// Lift each signed integer directly into its row and column.
pub fn matrix3(values: [i64; 9]) -> Matrix3 {
    Matrix3::new(std::array::from_fn(|i| {
        std::array::from_fn(|j| Real::from(values[3 * i + j]))
    }))
}

/// Invert the retained order-3 input by cloning it for the consuming
/// operation. Panic on inversion failure or a nonidentity product.
/// Intended for the exact integer fixture [`LEFT3`].
pub fn inverse_products3(input: &Matrix3) -> Matrix3 {
    let inverse = input.clone().inverse().expect("invertible matrix fixture");
    let unit = Matrix3::identity();
    assert_eq!(input * &inverse, unit);
    assert_eq!(&inverse * input, unit);
    inverse
}

/// Input to order-4 unary and binary probes. Its determinant is 267.
pub const LEFT4: [i64; 16] = [2, 1, 0, 3, -1, 4, 2, 0, 5, 0, 3, 1, 2, -2, 1, 6];

/// Second operand for the order-4 sum, difference and product.
pub const RIGHT4: [i64; 16] = [1, 0, 2, -1, 3, 1, 0, 4, -2, 5, 1, 0, 0, 2, 3, 1];

/// Lift each signed integer directly into its row and column.
pub fn matrix4(values: [i64; 16]) -> Matrix4 {
    Matrix4::new(std::array::from_fn(|i| {
        std::array::from_fn(|j| Real::from(values[4 * i + j]))
    }))
}

/// Invert the retained order-4 input by cloning it for the consuming
/// operation. Panic on inversion failure or a nonidentity product.
/// Intended for the exact integer fixture [`LEFT4`].
pub fn inverse_products4(input: &Matrix4) -> Matrix4 {
    let inverse = input.clone().inverse().expect("invertible matrix fixture");
    let unit = Matrix4::identity();
    assert_eq!(input * &inverse, unit);
    assert_eq!(&inverse * input, unit);
    inverse
}
