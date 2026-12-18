//! WASM entry points for exact millimetre measurement fixtures.
//!
//! Each call constructs the measurement afresh and can allocate. No shared
//! result buffer, work budget or cancellation interface is provided.

use alumina_interface_core::{BoundaryError, BoundedMeasurement, Millimetres};
use hyperreal::Rational;

/// Nonzero status returned by selector zero of [`measurement_word`].
enum Rejection {
    /// The common denominator is zero, regardless of the numerator signs.
    ZeroDenominator = 1,
    /// A negative radius cannot describe the uncertainty interval.
    NegativeUncertainty = 2,
    /// Another boundary error invalidates the fixture run.
    Unexpected = 3,
}

/// Pass both exact fractions to the unit-bearing constructor. A zero
/// denominator is the only possible failure of [`Rational::fraction`].
fn bounds(
    nominal: i64,
    uncertainty: i64,
    denominator: u64,
) -> Result<BoundedMeasurement<Millimetres>, Rejection> {
    let (Ok(n), Ok(u)) = (
        Rational::fraction(nominal, denominator),
        Rational::fraction(uncertainty, denominator),
    ) else {
        return Err(Rejection::ZeroDenominator);
    };
    BoundedMeasurement::from_nominal_uncertainty(n, u).map_err(|error| match error {
        BoundaryError::NegativeUncertainty => Rejection::NegativeUncertainty,
        _ => Rejection::Unexpected,
    })
}

/// Interpret nominal and uncertainty numerators over the common denominator.
/// Return FNV-1a over the exact lower and upper endpoint text and its unit.
/// A zero denominator returns `u64::MAX`, negative uncertainty returns zero,
/// and any other boundary error returns `u64::MAX - 1`. These words can collide
/// with a digest. Check [`measurement_word`] for status and exact bounds.
#[unsafe(no_mangle)]
pub extern "C" fn measurement(nominal: i64, uncertainty: i64, denominator: u64) -> u64 {
    match bounds(nominal, uncertainty, denominator) {
        Err(Rejection::ZeroDenominator) => u64::MAX,
        Err(Rejection::NegativeUncertainty) => 0,
        Err(Rejection::Unexpected) => u64::MAX - 1,
        Ok(value) => {
            let text = format!("{} {} mm", value.lower(), value.upper());
            text.bytes().fold(0xcbf29ce484222325, |hash, byte| {
                (hash ^ u64::from(byte)).wrapping_mul(0x100000001b3)
            })
        }
    }
}

/// Read one unsigned word of the exact result for the same inputs as [`measurement`].
/// Selector 0 returns success (0), zero denominator (1), negative uncertainty
/// (2) or an unexpected error (3). Selector 1 sets bit 0 for a negative lower
/// bound and bit 1 for a negative upper bound. Selectors 2 and 3 return the
/// reduced lower numerator magnitude and denominator, 4 and 5 the upper pair.
///
/// Before reduction the endpoint numerators are `nominal ± uncertainty`.
/// Their magnitudes fit in `u64` even at `i64::MIN - i64::MAX`, and reduction
/// cannot increase the denominator. Reinterpret the i64 ABI result as unsigned.
/// Invalid selectors, requests for fields after an error and violated width
/// invariants trap in the release WebAssembly module.
#[unsafe(no_mangle)]
pub extern "C" fn measurement_word(
    nominal: i64,
    uncertainty: i64,
    denominator: u64,
    selector: u32,
) -> u64 {
    let result = bounds(nominal, uncertainty, denominator);
    if selector == 0 {
        return result.map_or_else(|error| error as u64, |_| 0);
    }
    let Ok(value) = result else {
        panic!("measurement fields require success");
    };
    match selector {
        1 => u64::from(value.lower().is_negative()) | (u64::from(value.upper().is_negative()) << 1),
        2 => value.lower().numerator().try_into().unwrap(),
        3 => value.lower().denominator().try_into().unwrap(),
        4 => value.upper().numerator().try_into().unwrap(),
        5 => value.upper().denominator().try_into().unwrap(),
        _ => panic!("unknown measurement selector"),
    }
}
