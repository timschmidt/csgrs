//! Division checks and deterministic input encodings for the dyadic targets.

use hyperlattice::{BlasResult, Problem};

/// Require the precise domain outcome for an exact rational divisor.
///
/// The caller establishes singularity from coordinates or a determinant.
/// A zero divisor must give division by zero even for a zero dividend.
/// Otherwise run the reconstruction check on the completed quotient.
/// Opaque inputs would need a separate rule for undecided divisors.
#[track_caller]
pub(crate) fn check_division<T: std::fmt::Debug>(
    result: BlasResult<T>,
    singular: bool,
    verify: impl FnOnce(T),
) {
    if singular {
        assert_eq!(result.unwrap_err(), Problem::DivideByZero);
    } else {
        verify(result.expect("nonzero rational divisor"));
    }
}

/// Encode the integer branch of each coordinate in cursor order.
/// The odd selector consumes one byte before the little-endian i128.
#[cfg(test)]
pub(crate) fn integer_bytes(values: &[i128]) -> Vec<u8> {
    values
        .iter()
        .flat_map(|value| std::iter::once(1).chain(value.to_le_bytes()))
        .collect()
}
