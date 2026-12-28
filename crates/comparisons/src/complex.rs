//! Serial Cartesian queries on pairs of rational strings, real part first.
//!
//! Inputs follow GMP integer or fraction syntax with base detection
//! (`010` means eight, `0xA` ten). CORE canonicalizes each fraction
//! after denominator validation. Outputs are reduced decimal integers
//! or fractions with positive denominator. No floating conversion,
//! argument calculation or polar conversion occurs.
//!
//! Both calls report malformed input, interior NULs and zero denominators
//! as −4. The [crate] text transport limits apply, including −5 for
//! recoverable allocation failures and −6 for excessive output length.
//! Use small fixtures. These calls provide no work budget or protection
//! against native process termination.

use crate::{
    OracleError,
    text::{TextReceiver, c_string, text_output, text_pair},
};
use std::ffi::{c_char, c_int};

unsafe extern "C" {
    /// Read two pairs of fraction strings and write real and imaginary outputs.
    fn ec_complex_binary(
        operation: c_int,
        ar: *const c_char,
        ai: *const c_char,
        br: *const c_char,
        bi: *const c_char,
        out: TextReceiver,
    ) -> c_int;
    /// Write the rational sum of the squares of the two Cartesian components.
    fn ec_complex_norm_squared(
        real: *const c_char,
        imag: *const c_char,
        out: TextReceiver,
    ) -> c_int;
}

/// Cartesian complex arithmetic operations.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Binary {
    /// Add corresponding Cartesian components.
    Add = 0,
    /// Subtract right components from left components.
    Subtract = 1,
    /// Use complex multiplication with rational components.
    Multiply = 2,
    /// Divide by a nonzero complex number.
    Divide = 3,
}

/// Apply `left op right` and return both components together. A valid
/// zero complex divisor gives −3. A nonzero imaginary part suffices for
/// division even when the real part is zero. Addition and subtraction
/// use CORE compound assignments on independently owned components
/// so a refused copy allocation cannot invalidate another owner.
pub fn binary(
    operation: Binary,
    left: (&str, &str),
    right: (&str, &str),
) -> Result<(String, String), OracleError> {
    let ar = c_string(left.0, "complex_binary", -4)?;
    let ai = c_string(left.1, "complex_binary", -4)?;
    let br = c_string(right.0, "complex_binary", -4)?;
    let bi = c_string(right.1, "complex_binary", -4)?;
    text_pair("complex_binary", |out| {
        // SAFETY: all terminated inputs live through the synchronous call.
        unsafe {
            ec_complex_binary(
                operation as i32,
                ar.as_ptr(),
                ai.as_ptr(),
                br.as_ptr(),
                bi.as_ptr(),
                out,
            )
        }
    })
}

/// Return `re² + im²`, including zero at the origin. The adapter
/// composes exact CORE rational products and addition. Calling
/// `ComplexT::mod` would also take a potentially irrational square root.
pub fn norm_squared((real, imag): (&str, &str)) -> Result<String, OracleError> {
    let real = c_string(real, "complex_norm_squared", -4)?;
    let imag = c_string(imag, "complex_norm_squared", -4)?;
    text_output("complex_norm_squared", |out| {
        // SAFETY: all terminated inputs live through the synchronous call.
        unsafe { ec_complex_norm_squared(real.as_ptr(), imag.as_ptr(), out) }
    })
}
