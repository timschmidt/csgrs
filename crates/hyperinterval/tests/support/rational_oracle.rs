//! Exact value transfer to the independent GMP oracle; no floating conversion.
use hyperreal::Rational;
use rug::Rational as Mpq;

/// Transfer the stored magnitudes through decimal strings and apply the source
/// sign. GMP reduces the resulting ratio, so observing a lazy coordinate here
/// leaves its Hyperreal canonicalization cache available for a cold operation.
pub fn mpq(value: &Rational) -> Mpq {
    let (_, numerator, denominator) = value.ratio_parts();
    let numerator: rug::Integer = numerator.to_string().parse().unwrap();
    let denominator: rug::Integer = denominator.to_string().parse().unwrap();
    Mpq::from((
        if value.is_negative() {
            -numerator
        } else {
            numerator
        },
        denominator,
    ))
}
