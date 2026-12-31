//! Independent signed scale and source shape selection for rational-power fixtures.

/// Use the signed remainder for a dyadic exponent from −4 through 4 and
/// the next base-five digit of the magnitude for the shape. Every shape
/// admits every scale, including negative scales and the minimum input word.
pub fn scale_and_shape(word: i16) -> (i32, u16) {
    (i32::from(word % 5), (word.unsigned_abs() / 5) % 5)
}
