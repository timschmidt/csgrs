//! Choose the division grid and nonnegative exponent for the dyadic arithmetic campaign.

/// Take both remainders from the original word. Since 9 and 8 are coprime,
/// stepping the magnitude by 9 preserves the signed grid and visits every power.
pub fn grid_and_power(word: i16) -> (i32, u32) {
    (i32::from(word % 9), u32::from(word.unsigned_abs() % 8))
}
