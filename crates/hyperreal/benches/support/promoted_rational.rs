//! Exact decimal integer, fraction and mixed-number values in benchmark reports.

use hyperreal::Rational;
use num::bigint::Sign;

/// Read one rational from a promoted row, including every default `Rational`
/// display form. Whole parts and numerators can be signed. A negative whole
/// part subtracts the fraction, and a parsed zero whole part adds it. This
/// preserves the history reader's signed-numerator and negative-zero conventions.
/// Integer magnitudes can grow with the input. Invalid syntax and denominator
/// zero return `None`. Decimal points, exponents and digit separators are outside
/// this report grammar.
pub(super) fn parse(value: &str) -> Option<Rational> {
    // Big integer conversion accepts underscores as separators. Reports use
    // uninterrupted decimal digits, just like the word-sized fast path.
    if value.contains('_') {
        return None;
    }
    if let Some((whole, fraction)) = value.split_once(' ') {
        let whole = integer(whole)?;
        let fraction = ratio(fraction)?;
        return Some(if whole.sign() == Sign::Minus {
            whole - fraction
        } else {
            whole + fraction
        });
    }
    if value.contains('/') {
        ratio(value)
    } else {
        integer(value)
    }
}

/// Decode a signed base-ten integer, retaining the native constructor for small inputs.
fn integer(text: &str) -> Option<Rational> {
    if let Ok(word) = text.parse::<i64>() {
        return Some(Rational::new(word));
    }
    Some(Rational::from_bigint(text.parse().ok()?))
}

/// Reduce a signed numerator over a positive denominator. Both constructors
/// report zero denominators, including when the numerator is also zero.
fn ratio(text: &str) -> Option<Rational> {
    let (numerator, denominator) = text.split_once('/')?;
    if let (Ok(n), Ok(d)) = (numerator.parse::<i64>(), denominator.parse::<u64>()) {
        return Rational::fraction(n, d).ok();
    }
    Rational::from_bigint_fraction(numerator.parse().ok()?, denominator.parse().ok()?).ok()
}
