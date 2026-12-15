//! Strict equality and face orientation for translated square fixtures.

#[path = "support/hyperreal_representations.rs"]
mod hyperreal_representations;

use hyperreal::{Rational, Real};

/// Preserve the original 64 side-two cases and reverse the largest
/// square from a different corner. Both must retain both face walks.
#[test]
fn translation_preserves_length_and_signed_area() {
    hyperreal_representations::check(&[]);
    hyperreal_representations::check(&[255, 255]);
}

/// The opaque sine and its translate by 2⁻⁶⁰⁰ have overlapping
/// enclosures at precision −512. Their shared source proves a difference.
#[test]
fn overlapping_intervals_do_not_prove_equality() {
    let half = Real::new(Rational::fraction(1, 2).unwrap());
    let delta = (0..600).fold(Real::one(), |v, _| v * &half);
    let x = Real::one().sin();
    let y = &x + delta;
    let [a, b] = x.certified_rational_interval(-512).unwrap();
    let [c, d] = y.certified_rational_interval(-512).unwrap();
    assert!(a <= d && c <= b);
    assert_eq!(
        hyperreal_representations::strict_order(&x, &y),
        std::cmp::Ordering::Less
    );
}
