//! Validate floating determinant samples before using them for parity or timing.
//! Finite values can still suffer underflow or rounding. This check alone
//! cannot establish agreement with the exact geometric predicate.

/// The numeric reference can supply a sign only when its determinant is finite.
#[inline]
pub fn finite_reference(value: f64) -> Result<f64, &'static str> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err("nonfinite reference determinant")
    }
}
