//! Residuals for the binary64 projection round-trip comparisons.

/// Largest absolute component error, also used to accumulate errors over a trial.
/// An undefined component makes the reported maximum undefined.
pub(crate) fn max_abs_error(first: f64, second: f64) -> f64 {
    if first.is_nan() || second.is_nan() {
        f64::NAN
    } else {
        first.abs().max(second.abs())
    }
}
