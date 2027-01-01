//! Binary64 observations of exactCore vector and square matrix calls.
//!
//! Inputs are signed integers. CORE operates on rationals before projection,
//! except that the norm takes the square root as an expression. Projection
//! can discard low bits. The two Bareiss calls also expose native pivot
//! errors. Never decide invertibility or exact equality from these samples.
//! [`InverseCheck`] instead records the two exact rational product checks.
//!
//! Matrices are flat row-major squares. Zero-dimensional vectors have zero
//! dot product and norm. Order zero gives determinant one and empty arrays.
//! [`OracleError::status`] distinguishes invalid shape or arguments (−1),
//! native exception (−4), refused allocation (−5), excessive dimension
//! (−6) and nonfinite projection (−7). A failure publishes no Rust result.
//! These guards do not bound native arithmetic or prevent allocator aborts.
//! Run small fixtures serially.

use super::{OracleError, finish};
use std::ffi::c_int;

/// The two componentwise operations on equal-length vectors.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum VectorBinary {
    /// Sum corresponding components.
    Add = 0,
    /// Subtract right components from left components.
    Subtract = 1,
}

/// Operations on two squares of the same order.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum MatrixBinary {
    /// Sum corresponding entries.
    Add = 0,
    /// Subtract right entries from left entries.
    Subtract = 1,
    /// Matrix product with the left operand first.
    Multiply = 2,
}

/// Outcome of scaling CORE's unrounded block by the reciprocal of its
/// reported divisor and checking the candidate against the input A.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InverseCheck {
    /// CORE reported zero. Column pivots can do this even on an invertible A.
    ZeroDivisor,
    /// At least one of AX and XA differs from the identity. This rejects
    /// the candidate X without deciding whether A has another inverse.
    FailedIdentity,
    /// Both exact products equal the identity, including the empty case.
    /// The reported determinant can still have the wrong sign.
    Verified,
}

/// Raw projections and an independent exact check from one invocation
/// of CORE's augmented Bareiss routine. No pivot correction is applied.
#[derive(Debug, PartialEq)]
pub struct BareissInverseProjection {
    /// Native return value. Column swaps can change its sign or leave
    /// it zero even when the input is invertible.
    pub reported_determinant: f64,
    /// Row-major lower-right block after elimination, or the untouched
    /// zero buffer when pivot search fails. This gives the unscaled
    /// adjugate on nonsingular inputs requiring no swaps. A singular
    /// matrix can have a nonzero adjugate even when this block is zero.
    pub output_block: Vec<f64>,
    /// Result for the original rational block and divisor. Even a
    /// verified pair may round on projection. Dividing the two public
    /// outputs can therefore give a different matrix.
    pub inverse_check: InverseCheck,
}

unsafe extern "C" {
    /// Accumulate a rational dot product and write one finite observation.
    fn ec_vector_dot_projection(
        count: usize,
        left: *const i64,
        right: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Project count sums or differences. Other selectors fail before reading either array.
    fn ec_vector_binary_projection(
        operation: c_int,
        count: usize,
        left: *const i64,
        right: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Require count three for both inputs and the right-handed output.
    fn ec_vector_cross3_projection(
        count: usize,
        left: *const i64,
        right: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Write the square root of the sum of squares via CORE Expr.
    fn ec_vector_norm_projection(count: usize, values: *const i64, out: *mut f64) -> c_int;
    /// Write the projected square sum, difference or product in row order.
    fn ec_matrix_binary_projection(
        operation: c_int,
        order: usize,
        left: *const i64,
        right: *const i64,
        out: *mut f64,
    ) -> c_int;
    /// Transpose a square before projecting its entries.
    fn ec_matrix_transpose_projection(order: usize, values: *const i64, out: *mut f64) -> c_int;
    /// Project CORE's standalone determinant report, including any pivot error.
    fn ec_bareiss_determinant_projection(order: usize, values: *const i64, out: *mut f64) -> c_int;
    /// Write the raw scalar, raw block and exact normalization outcome.
    fn ec_bareiss_inverse_projection(
        order: usize,
        values: *const i64,
        reported: *mut f64,
        block: *mut f64,
        inverse_check: *mut c_int,
    ) -> c_int;
}

/// Check both slices before reserving a component array or borrowing
/// their pointers as native vectors of signed length.
fn vector_count(left: usize, right: usize, operation: &'static str) -> Result<usize, OracleError> {
    if left != right {
        return Err(OracleError {
            operation,
            status: -1,
        });
    }
    if left > c_int::MAX as usize {
        return Err(OracleError {
            operation,
            status: -6,
        });
    }
    Ok(left)
}

/// CORE stores the product of both dimensions in a signed int. The
/// augmented square has four times as many entries as its input.
fn matrix_order(
    len: usize,
    augmented: bool,
    operation: &'static str,
) -> Result<usize, OracleError> {
    let entries_per_input = if augmented { 4 } else { 1 };
    if len > c_int::MAX as usize / entries_per_input {
        return Err(OracleError {
            operation,
            status: -6,
        });
    }
    let order = len.isqrt();
    if order * order != len {
        return Err(OracleError {
            operation,
            status: -1,
        });
    }
    Ok(order)
}

/// Reserve the full projection once, including the zero-length case.
fn output(len: usize, operation: &'static str) -> Result<Vec<f64>, OracleError> {
    let mut out = Vec::new();
    out.try_reserve_exact(len).map_err(|_| OracleError {
        operation,
        status: -5,
    })?;
    out.resize(len, 0.0);
    Ok(out)
}

/// Project the exact dot product of equal-length integer vectors.
/// The component count must fit a signed C++ int.
pub fn vector_dot_projection(left: &[i64], right: &[i64]) -> Result<f64, OracleError> {
    let op = "vector_dot_projection";
    let count = vector_count(left.len(), right.len(), op)?;
    let mut out = 0.0;
    // SAFETY: both inputs have count entries and out is a separate scalar.
    let status =
        unsafe { ec_vector_dot_projection(count, left.as_ptr(), right.as_ptr(), &mut out) };
    finish(op, status, out)
}

/// Project componentwise sums or differences in input order. Both
/// vectors must have the same length fitting a signed C++ int.
pub fn vector_binary_projection(
    operation: VectorBinary,
    left: &[i64],
    right: &[i64],
) -> Result<Vec<f64>, OracleError> {
    let op = "vector_binary_projection";
    let count = vector_count(left.len(), right.len(), op)?;
    let mut out = output(count, op)?;
    // SAFETY: all slices have count entries and out is exclusively borrowed.
    let status = unsafe {
        ec_vector_binary_projection(
            operation as i32,
            count,
            left.as_ptr(),
            right.as_ptr(),
            out.as_mut_ptr(),
        )
    };
    finish(op, status, out)
}

/// Project the three components of left × right after rational evaluation.
pub fn vector_cross3_projection(left: [i64; 3], right: [i64; 3]) -> Result<[f64; 3], OracleError> {
    let mut out = [0.0; 3];
    // SAFETY: each array supplies exactly three entries.
    let status = unsafe {
        ec_vector_cross3_projection(left.len(), left.as_ptr(), right.as_ptr(), out.as_mut_ptr())
    };
    finish("vector_cross3_projection", status, out)
}

/// Project the Euclidean norm through CORE's square-root expression.
/// The adapter accumulates rational squares before building one root,
/// keeping expression depth independent of the number of components.
/// Counts above `u32::MAX` fail with −6. Empty input projects to zero.
/// The finite observation need not be correctly rounded.
pub fn vector_norm_projection(values: &[i64]) -> Result<f64, OracleError> {
    let mut out = 0.0;
    // SAFETY: the native call borrows only this slice and one writable scalar.
    let status = unsafe { ec_vector_norm_projection(values.len(), values.as_ptr(), &mut out) };
    finish("vector_norm_projection", status, out)
}

/// Project the selected operation on two equal-order squares. The
/// number of entries in each input must fit a signed C++ int.
pub fn matrix_binary_projection(
    operation: MatrixBinary,
    left: &[i64],
    right: &[i64],
) -> Result<Vec<f64>, OracleError> {
    let op = "matrix_binary_projection";
    if left.len() != right.len() {
        return Err(OracleError {
            operation: op,
            status: -1,
        });
    }
    let order = matrix_order(left.len(), false, op)?;
    let mut out = output(left.len(), op)?;
    // SAFETY: each buffer covers one square of the checked order.
    let status = unsafe {
        ec_matrix_binary_projection(
            operation as i32,
            order,
            left.as_ptr(),
            right.as_ptr(),
            out.as_mut_ptr(),
        )
    };
    finish(op, status, out)
}

/// Project the row-major transpose of a square whose entry count
/// fits a signed C++ int.
pub fn matrix_transpose_projection(values: &[i64]) -> Result<Vec<f64>, OracleError> {
    let op = "matrix_transpose_projection";
    let order = matrix_order(values.len(), false, op)?;
    let mut out = output(values.len(), op)?;
    // SAFETY: input and output cover the same checked square.
    let status =
        unsafe { ec_matrix_transpose_projection(order, values.as_ptr(), out.as_mut_ptr()) };
    finish(op, status, out)
}

/// Observe CORE's standalone Bareiss determinant on a square whose
/// entry count fits a signed C++ int. The pinned routine can miss the
/// last pivot column and lose swap parity. A finite result can be wrong.
pub fn bareiss_determinant_projection(values: &[i64]) -> Result<f64, OracleError> {
    let op = "bareiss_determinant_projection";
    let order = matrix_order(values.len(), false, op)?;
    let mut out = 0.0;
    // SAFETY: values covers the checked square. The scalar is disjoint.
    let status = unsafe { ec_bareiss_determinant_projection(order, values.as_ptr(), &mut out) };
    finish(op, status, out)
}

/// Observe CORE's augmented Bareiss elimination, including the raw
/// output for singular and pivoted matrices. Four times the entry count
/// must fit a signed C++ int. See [`BareissInverseProjection`] for the
/// meaning of the raw outputs. If the divisor or any unscaled block
/// entry projects to a nonfinite value, the call fails with status −7
/// before verification. Otherwise, for a nonempty matrix and nonzero
/// divisor, CORE's rational entries supply both inverse products. The
/// projections play no role in those identities.
pub fn bareiss_inverse_projection(values: &[i64]) -> Result<BareissInverseProjection, OracleError> {
    let op = "bareiss_inverse_projection";
    let order = matrix_order(values.len(), true, op)?;
    let mut output_block = output(values.len(), op)?;
    let mut reported_determinant = 0.0;
    let mut check = -1;
    // SAFETY: the square buffers have the checked order. The two
    // writable scalars and the block are live and disjoint.
    let status = unsafe {
        ec_bareiss_inverse_projection(
            order,
            values.as_ptr(),
            &mut reported_determinant,
            output_block.as_mut_ptr(),
            &mut check,
        )
    };
    finish(op, status, ())?;
    let inverse_check = match check {
        0 => InverseCheck::ZeroDivisor,
        1 => InverseCheck::FailedIdentity,
        2 => InverseCheck::Verified,
        _ => {
            return Err(OracleError {
                operation: op,
                status: -1,
            });
        }
    };
    Ok(BareissInverseProjection {
        reported_determinant,
        output_block,
        inverse_check,
    })
}

#[cfg(test)]
mod tests {
    //! Shape checks and native argument rejection independent of numerical comparisons.
    use super::*;

    /// Order zero has no native element zero to borrow. Preserve the
    /// empty sum, empty product and every output shape.
    #[test]
    fn empty_linear_algebra_uses_the_dimension_zero_identities() {
        assert_eq!(vector_dot_projection(&[], &[]), Ok(0.0));
        assert_eq!(vector_norm_projection(&[]), Ok(0.0));
        for op in [VectorBinary::Add, VectorBinary::Subtract] {
            assert!(vector_binary_projection(op, &[], &[]).unwrap().is_empty());
        }
        for op in [
            MatrixBinary::Add,
            MatrixBinary::Subtract,
            MatrixBinary::Multiply,
        ] {
            assert!(matrix_binary_projection(op, &[], &[]).unwrap().is_empty());
        }
        assert!(matrix_transpose_projection(&[]).unwrap().is_empty());
        assert_eq!(bareiss_determinant_projection(&[]), Ok(1.0));
        assert_eq!(
            bareiss_inverse_projection(&[]),
            Ok(BareissInverseProjection {
                reported_determinant: 1.0,
                output_block: Vec::new(),
                inverse_check: InverseCheck::Verified,
            })
        );
    }

    /// Check the largest representable dimensions and their immediate
    /// successors without constructing the corresponding arrays.
    #[test]
    fn signed_products_include_the_augmented_square() {
        let max = c_int::MAX as usize;
        assert_eq!(vector_count(max, max, "test"), Ok(max));
        assert_eq!(
            vector_count(max + 1, max + 1, "test").unwrap_err().status,
            -6
        );
        for (augmented, n) in [(false, max.isqrt()), (true, max.isqrt() / 2)] {
            assert_eq!(matrix_order(n * n, augmented, "test"), Ok(n));
            let next = (n + 1) * (n + 1);
            assert_eq!(
                matrix_order(next, augmented, "test").unwrap_err().status,
                -6
            );
            if augmented {
                assert_eq!(matrix_order(next, false, "test"), Ok(n + 1));
            }
        }
        assert_eq!(matrix_transpose_projection(&[1, 2]).unwrap_err().status, -1);
        assert_eq!(
            matrix_binary_projection(MatrixBinary::Add, &[], &[1])
                .unwrap_err()
                .status,
            -1
        );
        assert_eq!(vector_dot_projection(&[1], &[]).unwrap_err().status, -1);
        assert_eq!(
            vector_binary_projection(VectorBinary::Subtract, &[], &[1])
                .unwrap_err()
                .status,
            -1
        );
    }

    /// A cross product consumes exactly three entries from each input.
    /// A short or surplus count and null ranges leave all lanes intact.
    #[test]
    fn cross_requires_complete_triples() {
        let input = [1, 2, 3, 4];
        let mut out = [17.; 4];
        let p = input.as_ptr();
        let null = std::ptr::null();
        // SAFETY: every nonnull buffer covers the declared count. The
        // adapter rejects null ranges before reading or writing.
        unsafe {
            for count in [0, 1, 2, 4] {
                assert_eq!(
                    ec_vector_cross3_projection(count, p, p, out.as_mut_ptr()),
                    -1
                );
                assert_eq!(out, [17.; 4]);
            }
            for (a, b) in [(null, p), (p, null)] {
                assert_eq!(ec_vector_cross3_projection(3, a, b, out.as_mut_ptr()), -1);
            }
            assert_eq!(
                ec_vector_cross3_projection(3, p, p, std::ptr::null_mut()),
                -1
            );
        }
        assert_eq!(out, [17.; 4]);
    }

    /// Invalid selectors must never become subtraction or multiplication.
    /// Oversized shapes fail before reading a coefficient or writing output.
    #[test]
    fn native_rejections_precede_access() {
        let max = c_int::MAX as usize;
        let entry = 7_i64;
        let mut scalar = 17.0;
        let mut check = 9;
        let mut out = 19.0;
        // SAFETY: the native contract rejects null and oversized ranges
        // before access. Each valid range below contains one element.
        unsafe {
            assert_eq!(
                ec_vector_binary_projection(2, 1, &entry, &entry, &mut out),
                -1
            );
            assert_eq!(
                ec_matrix_binary_projection(3, 1, &entry, &entry, &mut out),
                -1
            );
            assert_eq!(
                ec_vector_dot_projection(max + 1, &entry, &entry, &mut out),
                -6
            );
            assert_eq!(
                ec_matrix_transpose_projection(max.isqrt() + 1, &entry, &mut out),
                -6
            );
            assert_eq!(
                ec_bareiss_determinant_projection(65_536, &entry, &mut out),
                -6
            );
            assert_eq!(
                ec_bareiss_inverse_projection(
                    max.isqrt() / 2 + 1,
                    &entry,
                    &mut scalar,
                    &mut out,
                    &mut check
                ),
                -6
            );
            assert_eq!(ec_vector_norm_projection(1, std::ptr::null(), &mut out), -1);
            if let Some(oversized) = (u32::MAX as usize).checked_add(1) {
                assert_eq!(ec_vector_norm_projection(oversized, &entry, &mut out), -6);
            }
            assert_eq!(
                ec_bareiss_determinant_projection(1, &entry, std::ptr::null_mut()),
                -1
            );
            assert_eq!(
                ec_bareiss_inverse_projection(
                    1,
                    &entry,
                    &mut scalar,
                    &mut out,
                    std::ptr::null_mut()
                ),
                -1
            );
            assert_eq!(
                ec_bareiss_inverse_projection(
                    1,
                    &entry,
                    &mut scalar,
                    std::ptr::null_mut(),
                    &mut check
                ),
                -1
            );
        }
        assert_eq!(check, 9);
        assert_eq!((scalar, out), (17.0, 19.0));
    }
}
