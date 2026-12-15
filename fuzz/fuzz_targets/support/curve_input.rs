//! Bounded rational fixtures for the Boolean, catalog and swept-solid targets.

use hyperlattice::Real;
use hyperlimit::PredicatePolicy;

/// Lift a finite decoder value or constant with its exact binary representation.
pub(super) fn real(value: f64) -> Real {
    Real::try_from(value).expect("fuzz decoder clamps to finite values")
}

/// Positive floor for selected dimensions, independent of projection error.
fn tolerance() -> Real {
    real(1.0e-9)
}

/// Clamp an exactly ordered rational from the decoder to the positive floor.
pub(super) fn at_least_tolerance(value: Real) -> Real {
    let tolerance = tolerance();
    hyperlimit::real_max(&value, &tolerance, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

/// Advance eight cyclic bytes in a nonempty buffer. Scale a signed little-endian
/// integer by 10⁻¹² in binary floating point and clamp to ±`limit` (100 or 1,000).
pub(super) fn decode_real(bytes: &[u8], idx: &mut usize, limit: f64) -> Real {
    let mut raw = [0u8; 8];
    for slot in &mut raw {
        *slot = bytes[*idx % bytes.len()];
        *idx += 1;
    }
    let value = i64::from_le_bytes(raw) as f64 / 1.0e12;
    real(value.clamp(-limit, limit))
}
