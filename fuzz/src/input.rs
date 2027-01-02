//! Bounded rational fixtures for cyclic byte streams and fixed part records.

use hyperlattice::Real;
use hyperlimit::PredicatePolicy;

/// Lift a finite decoder value or constant with its exact binary representation. Nonfinite input panics.
pub fn real(value: f64) -> Real {
    Real::try_from(value).expect("fuzz decoder clamps to finite values")
}

/// Positive floor for selected dimensions, exactly the binary64 value of 1e−9.
fn tolerance() -> Real {
    real(1.0e-9)
}

/// Clamp an exactly ordered rational from the decoder to the positive floor.
pub fn at_least_tolerance(value: Real) -> Real {
    let tolerance = tolerance();
    hyperlimit::real_max(&value, &tolerance, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

/// Advance eight cyclic bytes in a nonempty buffer. Scale a signed little-endian
/// integer by 10⁻¹² in binary floating point and clamp to ±`limit`.
/// The limit must be finite and nonnegative. Exact promotion preserves
/// the rounded binary value, including rounding in the initial conversion.
pub fn decode_real(bytes: &[u8], idx: &mut usize, limit: f64) -> Real {
    let value = cyclic_word(bytes, idx) as f64 / 1.0e12;
    real(value.clamp(-limit, limit))
}

/// Decode one signed coordinate in billionths and clamp to ±1,000,000.
/// Keep the polygon corpus scale distinct from the other shape drivers.
pub fn polygon_coordinate(bytes: &[u8], idx: &mut usize) -> Real {
    let value = cyclic_word(bytes, idx) as f64 / 1.0e9;
    real(value.clamp(-1.0e6, 1.0e6))
}

/// Consume one little-endian word. Only the byte lookup wraps. Supply
/// nonempty input and a cursor with room to advance by eight.
fn cyclic_word(bytes: &[u8], idx: &mut usize) -> i64 {
    let mut raw = [0u8; 8];
    for slot in &mut raw {
        *slot = bytes[*idx % bytes.len()];
        *idx += 1;
    }
    i64::from_le_bytes(raw)
}

/// Limit a decoded rational to the inclusive fixture range. Callers supply
/// finite ordered bounds. Strict comparison must decide for these rationals.
pub fn clamp_real(value: Real, min: f64, max: f64) -> Real {
    let min = real(min);
    let max = real(max);
    let value = hyperlimit::real_max(&value, &min, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order");
    hyperlimit::real_min(&value, &max, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

/// Borrow the first twelve complete six-byte part records in input order.
/// Projection flags overlap the first record. Ignore any trailing fragment.
pub fn blueprint_records(bytes: &[u8]) -> &[[u8; 6]] {
    let (records, _) = bytes.as_chunks::<6>();
    &records[..records.len().min(12)]
}

/// A seven-byte input formerly indexed a one-byte tail as a full part.
/// Check every remainder before, at and beyond the twelve-record cap.
#[test]
fn blueprint_records_preserve_only_complete_parts() {
    let bytes: [u8; 84] = std::array::from_fn(|i| i as u8);
    for len in 0..=bytes.len() {
        let records = blueprint_records(&bytes[..len]);
        let used = len.min(72) / 6 * 6;
        assert_eq!(records.as_flattened(), &bytes[..used]);
    }
}

/// A cyclic read advances eight places even when the word straddles the
/// end of the input. Clamping precedes promotion to the exact binary value.
#[test]
fn cyclic_words_preserve_cursor_scale_and_bounds() {
    let mut bytes = 1_250_000_000_000_i64.to_le_bytes();
    bytes.rotate_right(3);
    let mut cursor = 3;
    assert_eq!(decode_real(&bytes, &mut cursor, 100.0), real(1.25));
    assert_eq!(cursor, 11);
    assert_eq!(polygon_coordinate(&bytes, &mut cursor), real(1250.0));
    assert_eq!(cursor, 19);
    let mut cursor = 0;
    assert_eq!(
        polygon_coordinate(&i64::MIN.to_le_bytes(), &mut cursor),
        real(-1.0e6)
    );
    assert_eq!(
        polygon_coordinate(&i64::MAX.to_le_bytes(), &mut cursor),
        real(1.0e6)
    );
    assert_eq!(cursor, 16);
    for limit in [100.0, 1000.0, 1.0e4, 1.0e6] {
        let mut cursor = 0;
        assert_eq!(
            decode_real(&i64::MIN.to_le_bytes(), &mut cursor, limit),
            real(-limit)
        );
        assert_eq!(
            decode_real(&i64::MAX.to_le_bytes(), &mut cursor, limit),
            real(limit)
        );
        assert_eq!(cursor, 16);
    }
}
