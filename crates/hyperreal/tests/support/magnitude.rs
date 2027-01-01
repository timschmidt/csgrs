//! Deterministic positive integers for exact arithmetic tests and benchmark inputs.

use num::BigUint;

/// Concatenate successive wrapping generator words, keep the low `bits`
/// bits and force the high bit. The first word goes at the most significant
/// end, so a partial word retains its low bits. Advance the caller's state
/// by exactly ceil(bits / 64) steps, including when only one bit is used.
///
/// Require a positive, allocatable width. Fill the little-endian limb buffer
/// once to avoid repeatedly shifting an ever larger integer. The distribution
/// is deliberately reproducible and makes no coverage or uniformity claim.
pub(crate) fn generated_magnitude(bits: usize, state: &mut u64) -> BigUint {
    assert!(bits > 0);
    let mut limbs = vec![0; bits.div_ceil(32)];
    for pair in limbs.chunks_mut(2).rev() {
        *state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        pair[0] = *state as u32;
        if pair.len() == 2 {
            pair[1] = (*state >> 32) as u32;
        }
    }
    let high_bit = (bits - 1) % 32;
    let high = limbs.last_mut().expect("positive width");
    *high = (*high & ((1 << high_bit) - 1)) | (1 << high_bit);
    BigUint::new(limbs)
}
