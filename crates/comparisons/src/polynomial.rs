//! CORE polynomial queries on small integer fixtures. Run serially.
//!
//! Coefficients ascend by exponent. Use a nonempty slice, including
//! `&[0]` for zero. The adapter removes high zeros before univariate
//! construction. Otherwise CORE can skip a reduction and recurse
//! indefinitely in GCD or resultant computation. Integer results use
//! exact decimal text. Root interval projections are lossy.
//!
//! [`OracleError::status`] distinguishes invalid inputs (−1), inconsistent
//! results (−2), native exceptions (−4), caught allocation failures (−5)
//! and unrepresentable sizes (−6). See the [crate] for delivery failures.
//! Counts must fit C++ int. Composition, both resultants and the
//! discriminant proxy check products of input degrees. These
//! checks do not bound intermediate degree growth, work or memory.
//! Large degrees or coefficients
//! can exhaust native storage or stack. CORE can leak storage during
//! pseudo-division, including inside other operations.

use crate::{
    OracleError, finish,
    text::{TextReceiver, text_output},
};
use std::ffi::{c_int, c_void};

unsafe extern "C" {
    /// Write the integer value of an ascending coefficient array at x.
    fn ec_polynomial_eval(
        coefficients: *const i64,
        coefficient_count: usize,
        x: i64,
        out: TextReceiver,
    ) -> c_int;
    /// Combine two polynomial arrays before evaluation and write integer text.
    /// Selector 3 returns −3 for an all-zero divisor, including padded encodings.
    fn ec_polynomial_binary_eval(
        operation: c_int,
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
        x: i64,
        out: TextReceiver,
    ) -> c_int;
    /// Differentiate the input the supplied number of times, then write its value at x.
    fn ec_polynomial_derivative_eval(
        coefficients: *const i64,
        coefficient_count: usize,
        order: u32,
        x: i64,
        out: TextReceiver,
    ) -> c_int;
    /// Write the native resultant of two integer polynomials.
    fn ec_polynomial_resultant(
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
        out: TextReceiver,
    ) -> c_int;
    /// Write the legacy disc result without correcting its sign or scaling.
    fn ec_polynomial_discriminant(
        coefficients: *const i64,
        coefficient_count: usize,
        out: TextReceiver,
    ) -> c_int;
    /// Write the native GCD degree only on success. Degree −1 denotes zero.
    fn ec_polynomial_gcd_degree(
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
        degree: *mut c_int,
    ) -> c_int;
    /// Write the degree of the mutated square-free part only on success.
    fn ec_polynomial_square_free_degree(
        coefficients: *const i64,
        coefficient_count: usize,
        degree: *mut c_int,
    ) -> c_int;
    /// Count distinct real roots. −7 denotes infinitely many, other negatives are failures.
    fn ec_polynomial_root_count(coefficients: *const i64, coefficient_count: usize) -> c_int;
    /// Count on the closed interval of exact integers with the same status convention.
    fn ec_polynomial_root_count_interval(
        coefficients: *const i64,
        coefficient_count: usize,
        lower: i64,
        upper: i64,
    ) -> c_int;
    /// Reserve once for a nonempty projection. Only zero commits the returned pairs.
    fn ec_polynomial_root_interval_projections(
        coefficients: *const i64,
        coefficient_count: usize,
        reserve: Option<unsafe extern "C" fn(*mut c_void, usize, *mut *mut [f64; 2]) -> c_int>,
        context: *mut c_void,
    ) -> c_int;
    /// Read a dense grid with the y exponent varying fastest and write its integer value.
    fn ec_bivariate_eval(
        coefficients: *const i64,
        x_count: usize,
        y_count: usize,
        x: i64,
        y: i64,
        out: TextReceiver,
    ) -> c_int;
    /// Eliminate one coordinate from two same-shaped grids and evaluate in the other.
    fn ec_bivariate_resultant(
        eliminate_y: c_int,
        left: *const i64,
        right: *const i64,
        x_count: usize,
        y_count: usize,
        retained_value: i64,
        out: TextReceiver,
    ) -> c_int;
}

/// Operation applied before evaluation at an integer site.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Binary {
    /// Add the two polynomials coefficient by coefficient.
    Add,
    /// Subtract the right polynomial from the left.
    Subtract,
    /// Multiply by convolution.
    Multiply,
    /// Reduce the left polynomial by the nonzero right one using CORE's scale.
    PseudoRemainder,
    /// Substitute the right polynomial into the left.
    Compose,
}

/// Variable removed by bivariate elimination.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Eliminate {
    /// Retain y and evaluate at the supplied y coordinate.
    X,
    /// Retain x and evaluate at the supplied x coordinate.
    Y,
}

/// Evaluates an ascending-coefficient integer polynomial in CORE.
pub fn eval(coefficients: &[i64], x: i64) -> Result<String, OracleError> {
    text_output("polynomial_eval", |out| {
        // SAFETY: the coefficient slice stays live through synchronous delivery.
        unsafe { ec_polynomial_eval(coefficients.as_ptr(), coefficients.len(), x, out) }
    })
}

/// Combine the inputs and evaluate at `x`. A zero pseudo-divisor
/// returns −3. CORE can cancel common factors of leading coefficients,
/// so a nonmonic divisor may change the scale relative to the first
/// signed Hypersolve remainder even after sign correction.
pub fn binary_eval(
    operation: Binary,
    left: &[i64],
    right: &[i64],
    x: i64,
) -> Result<String, OracleError> {
    text_output("polynomial_binary_eval", |out| {
        // SAFETY: the input slices cover the declared lengths.
        unsafe {
            ec_polynomial_binary_eval(
                operation as c_int,
                left.as_ptr(),
                left.len(),
                right.as_ptr(),
                right.len(),
                x,
                out,
            )
        }
    })
}

/// Differentiate ascending integer coefficients `order` times and evaluate
/// at `x`. Order zero preserves the input. An order above the true
/// degree returns zero without constructing a native polynomial.
pub fn derivative_eval(coefficients: &[i64], order: u32, x: i64) -> Result<String, OracleError> {
    text_output("polynomial_derivative_eval", |out| {
        // SAFETY: the coefficient slice stays live through synchronous delivery.
        unsafe {
            ec_polynomial_derivative_eval(coefficients.as_ptr(), coefficients.len(), order, x, out)
        }
    })
}

/// Return CORE's integer resultant for two nonempty coefficient lists.
/// Nonzero results can differ from the Sylvester determinant in both
/// sign and magnitude. A shared factor can hide both discrepancies.
pub fn resultant(left: &[i64], right: &[i64]) -> Result<String, OracleError> {
    text_output("polynomial_resultant", |out| {
        // SAFETY: the input slices cover the declared lengths.
        unsafe {
            ec_polynomial_resultant(left.as_ptr(), left.len(), right.as_ptr(), right.len(), out)
        }
    })
}

/// Return CORE's legacy `disc` proxy. It calls CORE's resultant with the
/// derivative, omitting conventional sign and leading-coefficient factors.
/// CORE's resultant can itself differ from the Sylvester determinant.
pub fn discriminant_proxy(coefficients: &[i64]) -> Result<String, OracleError> {
    text_output("polynomial_discriminant", |out| {
        // SAFETY: the input slices cover the declared lengths.
        unsafe { ec_polynomial_discriminant(coefficients.as_ptr(), coefficients.len(), out) }
    })
}

/// Degree of a polynomial after discarding high zero coefficients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Degree {
    /// Every coefficient vanishes. CORE represents this by −1.
    ZeroPolynomial,
    /// Highest exponent with nonzero coefficient, including zero for a nonzero constant.
    Finite(
        /// Exponent in the input variable.
        usize,
    ),
}

/// Interpret the native sentinel only on success. A nonzero result
/// must have degree below the supplied coefficient count.
fn degree_result(
    name: &'static str,
    status: c_int,
    degree: c_int,
    count: usize,
) -> Result<Degree, OracleError> {
    match finish(name, status, degree)? {
        -1 => Ok(Degree::ZeroPolynomial),
        n if n >= 0 && (n as usize) < count => Ok(Degree::Finite(n as usize)),
        _ => Err(OracleError {
            operation: name,
            status: -2,
        }),
    }
}

/// Return the degree of CORE's GCD. With one zero operand the result
/// has the other operand's degree. Two zeros give [`Degree::ZeroPolynomial`].
pub fn gcd_degree(left: &[i64], right: &[i64]) -> Result<Degree, OracleError> {
    let mut degree = -2;
    // SAFETY: both input slices and the exclusive output are live throughout.
    let status = unsafe {
        ec_polynomial_gcd_degree(
            left.as_ptr(),
            left.len(),
            right.as_ptr(),
            right.len(),
            &mut degree,
        )
    };
    degree_result(
        "polynomial_gcd_degree",
        status,
        degree,
        left.len().max(right.len()),
    )
}

/// Return the degree after removing repeated factors. Read the mutated
/// polynomial because the value returned by CORE's sqFreePart describes
/// a different polynomial. Zero retains [`Degree::ZeroPolynomial`].
pub fn square_free_degree(coefficients: &[i64]) -> Result<Degree, OracleError> {
    let mut degree = -2;
    // SAFETY: the input covers the declared length and the output is exclusive.
    let status = unsafe {
        ec_polynomial_square_free_degree(coefficients.as_ptr(), coefficients.len(), &mut degree)
    };
    degree_result(
        "polynomial_square_free_degree",
        status,
        degree,
        coefficients.len(),
    )
}

/// Cardinality of the distinct real zeros in the requested domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RealRootCount {
    /// Every distinct root contributes one, irrespective of multiplicity.
    Finite(
        /// Number of roots in the domain, including zero for an empty solution set.
        usize,
    ),
    /// The polynomial vanishes throughout a domain of positive length.
    Infinite,
}

/// Decode the zero-polynomial sentinel separately from adapter failures.
fn root_count_result(value: c_int, operation: &'static str) -> Result<RealRootCount, OracleError> {
    match value {
        -7 => Ok(RealRootCount::Infinite),
        0.. => Ok(RealRootCount::Finite(value as usize)),
        status => Err(OracleError { status, operation }),
    }
}

/// Count distinct real roots of an integer polynomial by CORE Sturm
/// variations at its Cauchy bounds. Supply nonempty coefficients in
/// ascending powers. Trailing zeros are allowed. The zero polynomial
/// gives [`RealRootCount::Infinite`].
///
/// [`OracleError::status`] distinguishes invalid input (−1), inconsistent
/// counts (−2), native exceptions (−4), caught native allocation failures
/// (−5) and coefficient counts beyond C++ `int` (−6). Use small fixtures.
/// The native sequence has no work or memory budget.
pub fn root_count(coefficients: &[i64]) -> Result<RealRootCount, OracleError> {
    // SAFETY: the native query borrows exactly this slice and rejects empty input.
    let value = unsafe { ec_polynomial_root_count(coefficients.as_ptr(), coefficients.len()) };
    root_count_result(value, "polynomial_root_count")
}

/// Count distinct real roots in `[lower, upper]` with both signed integer
/// bounds represented exactly. A singleton contributes one if the polynomial
/// vanishes there, even for the zero polynomial. Reversed bounds give −1.
/// Coefficients, other failures and resource limits follow [`root_count`].
pub fn root_count_interval(
    coefficients: &[i64],
    lower: i64,
    upper: i64,
) -> Result<RealRootCount, OracleError> {
    // SAFETY: the native query checks the bounds and borrows only this slice.
    let value = unsafe {
        ec_polynomial_root_count_interval(coefficients.as_ptr(), coefficients.len(), lower, upper)
    };
    root_count_result(value, "polynomial_root_count_interval")
}

/// Lend the native writer exactly one vector of initialized pairs.
/// Keep the pointer unpublished on refusal and contain unwinding panics.
///
/// # Safety
/// Non-null arguments must give exclusive access to a fresh result vector
/// and a separate pointer slot. The writer may fill only the requested
/// pairs, synchronously, before Rust uses the vector again.
unsafe extern "C" fn reserve_root_pairs(
    context: *mut c_void,
    count: usize,
    out: *mut *mut [f64; 2],
) -> c_int {
    if context.is_null() || out.is_null() || count == 0 {
        return -1;
    }
    if count > isize::MAX as usize / size_of::<[f64; 2]>() {
        return -6;
    }
    std::panic::catch_unwind(|| {
        // SAFETY: the caller grants exclusive access through the callback.
        let pairs = unsafe { &mut *context.cast::<Vec<[f64; 2]>>() };
        if pairs.try_reserve_exact(count).is_err() {
            return -3;
        }
        pairs.resize(count, [0.0; 2]);
        // SAFETY: the separate slot is writable and no resize follows.
        unsafe { out.write(pairs.as_mut_ptr()) };
        0
    })
    .unwrap_or(255)
}

/// Project CORE's Sturm intervals to binary64 `[lower, upper]` pairs in
/// native order, one per distinct real root. Rounding can lose containment
/// or collapse separate intervals to identical pairs. Use these observations
/// only for comparison. No real roots yields an empty vector. Infinitely
/// many roots preclude enumeration (status −7).
///
/// Input and native failures follow [`root_count`]. Status −2
/// also covers nonfinite or reversed pairs. The recursive native isolator
/// keeps its intervals live during one fallible Rust reservation for the
/// actual output (−3 on refusal, −6 on size overflow, 255 on caught panic).
/// No partial vector escapes. Native stack and allocator aborts remain
/// possible.
pub fn root_interval_projections(coefficients: &[i64]) -> Result<Vec<[f64; 2]>, OracleError> {
    let mut pairs = Vec::new();
    // SAFETY: both borrows last through this synchronous call. The writer
    // obtains its sole output buffer from reserve_root_pairs and fills at
    // most the declared pair count before returning.
    let status = unsafe {
        ec_polynomial_root_interval_projections(
            coefficients.as_ptr(),
            coefficients.len(),
            Some(reserve_root_pairs),
            std::ptr::from_mut(&mut pairs).cast(),
        )
    };
    finish("polynomial_root_interval_projections", status, pairs)
}

/// Validate a dense grid before constructing native coefficient rows. Each
/// axis must be positive and fit the oracle's signed polynomial dimensions.
/// Compare the checked product so release builds cannot accept a wrapped size.
fn check_grid(
    operation: &'static str,
    length: usize,
    x_count: usize,
    y_count: usize,
) -> Result<(), OracleError> {
    let status = if x_count == 0 || y_count == 0 {
        -1
    } else if c_int::try_from(x_count).is_err()
        || c_int::try_from(y_count).is_err()
        || x_count > isize::MAX as usize / size_of::<i64>() / y_count
    {
        -6
    } else if x_count.checked_mul(y_count) != Some(length) {
        -1
    } else {
        return Ok(());
    };
    Err(OracleError { operation, status })
}

/// Evaluate a dense grid at `(x,y)`. Entry `i * y_count + j` multiplies
/// xⁱ yʲ. Require exactly `x_count * y_count` entries and positive
/// dimensions (−1). Each axis must fit C++ int and the byte extent
/// must fit isize (−6).
pub fn bivariate_eval(
    coefficients: &[i64],
    x_count: usize,
    y_count: usize,
    x: i64,
    y: i64,
) -> Result<String, OracleError> {
    check_grid("bivariate_eval", coefficients.len(), x_count, y_count)?;
    text_output("bivariate_eval", |out| {
        // SAFETY: the checked grid outlives the synchronous call.
        unsafe { ec_bivariate_eval(coefficients.as_ptr(), x_count, y_count, x, y, out) }
    })
}

/// Eliminate one variable, then evaluate CORE's resultant in the
/// retained variable. Both grids must satisfy [`bivariate_eval`]'s
/// shape requirements with the same dimensions. Each call constructs
/// fresh rows indexed by the eliminated power for CORE's destructive
/// `resY`. Eliminating x reads contiguous rows, eliminating y reads
/// strided rows. Zero rows retain their power. If the product of the
/// true eliminated degrees exceeds the signed native bound, the query
/// fails with −6. This reports CORE's signed observation without
/// certifying it as a Sylvester determinant.
///
/// The adapter preserves the signs of both inputs on either axis.
/// For [`Eliminate::X`], Hypersolve's
/// [`hypersolve::resultant_bivariate_polynomial_system`] retains the
/// second axis and negates both equations. For eliminated degrees
/// `m` and `n` this multiplies the determinant by `(-1)^(m+n)`.
/// Use the degrees before evaluating the retained variable, even
/// where a leading coefficient vanishes.
pub fn bivariate_resultant_eval(
    eliminate: Eliminate,
    left: &[i64],
    right: &[i64],
    x_count: usize,
    y_count: usize,
    retained_value: i64,
) -> Result<String, OracleError> {
    check_grid("bivariate_resultant", left.len(), x_count, y_count)?;
    check_grid("bivariate_resultant", right.len(), x_count, y_count)?;
    text_output("bivariate_resultant", |out| {
        // SAFETY: both checked grids outlive the synchronous call.
        unsafe {
            ec_bivariate_resultant(
                eliminate as c_int,
                left.as_ptr(),
                right.as_ptr(),
                x_count,
                y_count,
                retained_value,
                out,
            )
        }
    })
}

#[cfg(test)]
/// Exercise shape and callback failures before any result can escape.
mod tests {
    use super::*;
    /// Reject impossible shapes before reading coefficients or publishing
    /// a buffer. Even positive callback failures must reach the caller.
    #[test]
    fn sturm_queries_check_lengths_and_forward_refusal() {
        /// Decline a reservation without dereferencing either pointer.
        unsafe extern "C" fn decline(_: *mut c_void, _: usize, _: *mut *mut [f64; 2]) -> c_int {
            255
        }

        let p = [0_i64, 1];
        let oversized = c_int::MAX as usize + 1;
        let mut pairs = Vec::<[f64; 2]>::new();
        let context = std::ptr::from_mut(&mut pairs).cast();
        let mut out = std::ptr::null_mut();
        // SAFETY: null and oversized shapes are rejected before access.
        // The accepted input has two coefficients. The callback borrows
        // only this vector and pointer slot for the duration of each call.
        unsafe {
            assert_eq!(ec_polynomial_root_count(std::ptr::null(), 1), -1);
            assert_eq!(ec_polynomial_root_count(p.as_ptr(), oversized), -6);
            assert_eq!(
                ec_polynomial_root_count_interval(p.as_ptr(), oversized, 0, 1),
                -6
            );
            let project = ec_polynomial_root_interval_projections;
            assert_eq!(project(p.as_ptr(), oversized, Some(decline), context), -6);
            assert_eq!(project(p.as_ptr(), 2, None, context), -1);
            assert_eq!(
                project(p.as_ptr(), 2, Some(decline), std::ptr::null_mut()),
                -1
            );
            assert_eq!(project(p.as_ptr(), 2, Some(decline), context), 255);
            assert_eq!(reserve_root_pairs(context, usize::MAX, &mut out), -6);
            assert_eq!(reserve_root_pairs(context, 0, &mut out), -1);
            assert_eq!(reserve_root_pairs(std::ptr::null_mut(), 1, &mut out), -1);
            assert_eq!(reserve_root_pairs(context, 1, std::ptr::null_mut()), -1);
        }
        assert!(out.is_null());
        assert!(pairs.is_empty());
    }

    /// Invalid bivariate shapes must fail before native construction.
    #[test]
    fn bivariate_shapes_do_not_truncate() {
        let maximum = c_int::MAX as usize;
        for (x, y, status) in [
            (0, 1, -1),
            (1, 0, -1),
            (usize::MAX / 2 + 1, 2, -6),
            (maximum + 1, 1, -6),
            (maximum, maximum, -6),
            (2, 2, -1),
        ] {
            assert_eq!(bivariate_eval(&[], x, y, 0, 0).unwrap_err().status, status);
            assert_eq!(
                bivariate_resultant_eval(Eliminate::Y, &[], &[], x, y, 0)
                    .unwrap_err()
                    .status,
                status
            );
        }
        assert_eq!(
            bivariate_resultant_eval(Eliminate::X, &[1], &[], 1, 1, 0)
                .unwrap_err()
                .status,
            -1
        );
    }

    /// Degree −1 and a failure with status −1 must remain distinguishable.
    #[test]
    fn degree_requires_success_and_a_possible_exponent() {
        assert_eq!(
            degree_result("degree", 0, -1, 1),
            Ok(Degree::ZeroPolynomial)
        );
        assert_eq!(degree_result("degree", -1, -1, 1).unwrap_err().status, -1);
        for n in [-2, 1] {
            assert_eq!(degree_result("degree", 0, n, 1).unwrap_err().status, -2);
        }
    }
}
