//! Exact comparisons and arithmetic on small rational fixtures.
//!
//! Supply an integer or a fraction with nonzero denominator. GMP
//! detects each base (`010` means eight, `0x10/02` reduces to eight).
//! The adapter checks the parse status and denominator before
//! normalizing. Results use decimal integers or reduced fractions
//! with positive denominator. No approximate conversion occurs.
//!
//! Run serially. A malformed input or interior NUL gives −4 on
//! text queries and −2 on [`compare`]. Recoverable allocation
//! failures give −5. See the [crate] for delivery failures and
//! length limits. Native termination, including GMP allocation
//! failure, cannot be caught here. No work budget is enforced.

use crate::{
    OracleError,
    text::{TextReceiver, c_string, text_output, text_pair},
};
use std::{
    cmp::Ordering,
    ffi::{c_char, c_int},
};

unsafe extern "C" {
    /// Parse two C strings and write canonical fraction text. A zero divisor returns −3.
    fn ec_rational_binary(
        operation: c_int,
        left: *const c_char,
        right: *const c_char,
        out: TextReceiver,
    ) -> c_int;
    /// Write a canonical unary fraction result. Reciprocating zero returns −3.
    fn ec_rational_unary(operation: c_int, value: *const c_char, out: TextReceiver) -> c_int;
    /// Order two fractions as −1, 0 or 1, with −5 for allocation failure and −2 for other exceptions.
    fn ec_rational_compare(left: *const c_char, right: *const c_char) -> c_int;
    /// Write separate reduced numerator and denominator strings, stopping on error.
    fn ec_rational_parts(value: *const c_char, out: TextReceiver) -> c_int;
}

/// Rational arithmetic operations shared by CORE `BigRat` and Hyperreal `Rational`.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Binary {
    /// Sum both arguments.
    Add = 0,
    /// Subtract the right argument from the left.
    Subtract = 1,
    /// Multiply both arguments.
    Multiply = 2,
    /// Divide the left argument by the nonzero right argument.
    Divide = 3,
}

/// Unary exact-rational operations.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Unary {
    /// Reverse the sign, preserving zero.
    Negate = 0,
    /// Return the nonnegative magnitude.
    Absolute = 1,
    /// Exchange numerator and denominator and normalize the sign.
    Reciprocal = 2,
}

/// Evaluate `left op right` and return canonical text. Division by
/// any spelling of zero, including zero divided by zero, gives −3.
pub fn binary(operation: Binary, left: &str, right: &str) -> Result<String, OracleError> {
    let left = c_string(left, "rational_binary", -4)?;
    let right = c_string(right, "rational_binary", -4)?;
    text_output("rational_binary", |out| {
        // SAFETY: all terminated inputs live through the synchronous call.
        unsafe { ec_rational_binary(operation as i32, left.as_ptr(), right.as_ptr(), out) }
    })
}

/// Return canonical text or −3 for reciprocal of zero. Normalization
/// here matters for negative reciprocals. The pinned CORE version
/// exchanges the parts and can leave a negative denominator.
pub fn unary(operation: Unary, value: &str) -> Result<String, OracleError> {
    let value = c_string(value, "rational_unary", -4)?;
    text_output("rational_unary", |out| {
        // SAFETY: all terminated inputs live through the synchronous call.
        unsafe { ec_rational_unary(operation as i32, value.as_ptr(), out) }
    })
}

/// Compare values exactly after normalization. Invalid input and
/// native failures cannot be mistaken for a strict ordering.
pub fn compare(left: &str, right: &str) -> Result<Ordering, OracleError> {
    let left = c_string(left, "rational_compare", -2)?;
    let right = c_string(right, "rational_compare", -2)?;
    // SAFETY: both C strings live through the call.
    let status = unsafe { ec_rational_compare(left.as_ptr(), right.as_ptr()) };
    match status {
        -1 => Ok(Ordering::Less),
        0 => Ok(Ordering::Equal),
        1 => Ok(Ordering::Greater),
        _ => Err(OracleError {
            status,
            operation: "rational_compare",
        }),
    }
}

/// Return the signed numerator and positive denominator as a pair
/// of decimal integers. Zero gives `("0", "1")`. If either copy fails,
/// neither part is delivered.
pub fn parts(value: &str) -> Result<(String, String), OracleError> {
    let value = c_string(value, "rational_parts", -4)?;
    text_pair("rational_parts", |out| {
        // SAFETY: all terminated inputs live through the synchronous call.
        unsafe { ec_rational_parts(value.as_ptr(), out) }
    })
}
