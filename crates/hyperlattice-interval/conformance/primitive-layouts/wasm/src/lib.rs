//! Standard-library Wasm conformance client exposing complete chain endpoint values.
//!
//! This is an asserted fixture ABI, not general geometry ingress: selectors choose
//! a layout, scalar width, fixed dimension and endpoint, while seeds reduce modulo
//! 17. Every endpoint call reconstructs and evaluates the entire chain; no shared
//! status/result cache or certainty receipt is exported. Invalid selectors and
//! failed construction/evaluation panic; the release manifest uses panic=abort,
//! producing traps on the tested Wasm targets rather than typed error results.
//!
//! JavaScript receives i64 results as BigInt. Fixed endpoints are signed values;
//! floating endpoints are bit patterns and require BigInt.asUintN(64, result)
//! before interpreting binary64 sign bits. The separate qualification probe does
//! not validate selectors or certify a previous/future chain. Preview 1 floating
//! ingress requires the float-enclosure-wasip1 feature; target qualification stays
//! in Hyperinterval. This client supplies no timeout or allocation/stack budget.
use hyperlattice_interval::hyperinterval::{
    F32Enclosure, F64Enclosure, FixedInterval, IntervalError,
};
use interval_layout_conformance::workload::{Fixture, inputs, native_chain, soa_chain};
use interval_layout_conformance::{Primitive, Soa};

/// Build bounded inputs and run the chosen layout's full chain, unwrapping failures.
/// Separate arrays are imported here for each SoA call. N=0 yields a unit-product
/// dot result of scalar zero, whose construction still requires the backend to admit it.
fn evaluate<I: Fixture, const N: usize>(soa: bool, seed: u32) -> I {
    let (a, b) = inputs::<I, N>(seed);
    if soa {
        soa_chain(&Soa::from_vector(&a), &Soa::from_vector(&b)).unwrap()
    } else {
        native_chain(&a, &b).unwrap()
    }
}

/// Reevaluate the chain and select its lower endpoint or, when upper is true, its upper.
/// The bounded fixtures have nonempty results; unexpected emptiness panics on unwrap.
fn endpoint<I: Fixture, const N: usize>(soa: bool, seed: u32, upper: bool) -> I::Endpoint {
    let (l, u) = Primitive::bounds(&evaluate::<I, N>(soa, seed)).unwrap();
    if upper { u } else { l }
}

/// Full final endpoints, returned independently so i64 values are not truncated
/// or replaced by checksums. Invalid fixture selectors trap, never certify.
///
/// soa selects native (0) or separate arrays (1); wide selects i32 Q8 (0) or
/// i64 Q32 (1). upper selects lower (0) or upper (1). dimension is the actual
/// dimension, one of 0,1,2,3,4,16,64,256,1024, not an index into that list.
/// All u32 seeds are accepted and reduced modulo 17 by fixture ingress.
/// Return the signed raw numerator, in units of 2^-8 or 2^-32 respectively;
/// JavaScript must retain the BigInt result. Dimension zero returns exact zero.
#[unsafe(no_mangle)]
pub extern "C" fn fixed(soa: u32, wide: u32, dimension: u32, seed: u32, upper: u32) -> i64 {
    assert!(soa <= 1 && wide <= 1 && upper <= 1);
    /// Instantiate one dimension and select the fixed grid, widening i32 results exactly.
    macro_rules! dimension {
        ($n:literal) => {
            if wide == 0 {
                i64::from(endpoint::<FixedInterval<i32, 8>, $n>(
                    soa == 1,
                    seed,
                    upper == 1,
                ))
            } else {
                endpoint::<FixedInterval<i64, 32>, $n>(soa == 1, seed, upper == 1)
            }
        };
    }
    match dimension {
        0 => dimension!(0),
        1 => dimension!(1),
        2 => dimension!(2),
        3 => dimension!(3),
        4 => dimension!(4),
        16 => dimension!(16),
        64 => dimension!(64),
        256 => dimension!(256),
        1024 => dimension!(1024),
        _ => panic!("invalid fixture dimension"),
    }
}

/// Encode only an explicit environment rejection. Unexpected failures,
/// empty results and changed endpoints invalidate the probe and must trap.
fn rejection_bit<I: Primitive>(
    ingress: Result<I, IntervalError>,
    expected: (I::Endpoint, I::Endpoint),
) -> u32
where
    I::Endpoint: PartialEq,
{
    match ingress {
        Ok(interval) => {
            assert!(
                interval.bounds() == Some(expected),
                "unexpected IEEE bounds"
            );
            0
        }
        Err(IntervalError::UnqualifiedEnvironment) => 1,
        Err(error) => panic!("unexpected IEEE ingress error: {error}"),
    }
}

/// Report which IEEE constructors reject `[0,1]` as an unqualified environment.
///
/// Bit zero is binary32 rejection and bit one binary64 rejection. Zero means
/// both reconstructed the expected bounds. Other errors or different bounds
/// trap. This performs two fresh ingress checks and stores no state.
/// wasm32-unknown-unknown is qualified; Preview 1 needs the manifest's opt-in
/// float feature. This convention differs from probes whose set bits mean success.
#[unsafe(no_mangle)]
pub extern "C" fn float_qualification() -> u32 {
    rejection_bit(F32Enclosure::new(0.0, 1.0), (0.0, 1.0))
        | (rejection_bit(F64Enclosure::new(0.0, 1.0), (0.0, 1.0)) << 1)
}

/// Complete IEEE endpoint bits for the same retained vector chain. Call
/// [`float_qualification`] first to check whether the target admits the inputs.
///
/// soa, dimension, seed and upper follow fixed's selector rules. wide selects
/// binary32 (0) or binary64 (1). Return raw bits, zero-extending binary32 to u64;
/// this is not a numeric float-to-integer conversion. JavaScript sees a signed
/// BigInt at the Wasm boundary and must reinterpret it as unsigned 64-bit bits.
/// Each query recomputes the result and panics on unqualified ingress/evaluation.
#[unsafe(no_mangle)]
pub extern "C" fn floating(soa: u32, wide: u32, dimension: u32, seed: u32, upper: u32) -> u64 {
    assert!(soa <= 1 && wide <= 1 && upper <= 1);
    /// Instantiate one dimension and transfer all bits of the selected IEEE endpoint.
    macro_rules! dimension {
        ($n:literal) => {
            if wide == 0 {
                u64::from(endpoint::<F32Enclosure, $n>(soa == 1, seed, upper == 1).to_bits())
            } else {
                endpoint::<F64Enclosure, $n>(soa == 1, seed, upper == 1).to_bits()
            }
        };
    }
    match dimension {
        0 => dimension!(0),
        1 => dimension!(1),
        2 => dimension!(2),
        3 => dimension!(3),
        4 => dimension!(4),
        16 => dimension!(16),
        64 => dimension!(64),
        256 => dimension!(256),
        1024 => dimension!(1024),
        _ => panic!("invalid fixture dimension"),
    }
}

/// Check qualification and the raw unsigned seed boundary through the exported ABI.
#[cfg(test)]
mod tests {
    use super::*;

    /// Both widths must agree with their own environment gates. At dimension
    /// one seed zero gives `[-8,-6]` times -8 in units of 1/256. The largest
    /// u32 has residue zero modulo 17 and must give the same endpoints.
    /// The WASI driver supplies an independent expected rejection mask.
    #[test]
    fn qualification_and_wrapped_seed() {
        let mask = u32::from(!F32Enclosure::backend_supported())
            | (u32::from(!F64Enclosure::backend_supported()) << 1);
        assert_eq!(float_qualification(), mask);
        if let Ok(expected) = std::env::var("EXPECTED_LAYOUT_MASK") {
            assert_eq!(mask, expected.parse::<u32>().unwrap());
        }
        for soa in [0, 1] {
            for seed in [0, 17, u32::MAX] {
                for (upper, raw) in [(0, 48_i32), (1, 64)] {
                    assert_eq!(fixed(soa, 0, 1, seed, upper), i64::from(raw));
                    assert_eq!(fixed(soa, 1, 1, seed, upper), i64::from(raw) << 24);
                    if mask & 1 == 0 {
                        assert_eq!(
                            floating(soa, 0, 1, seed, upper),
                            u64::from((raw as f32 / 256.0).to_bits())
                        );
                    }
                    if mask & 2 == 0 {
                        assert_eq!(
                            floating(soa, 1, 1, seed, upper),
                            (f64::from(raw) / 256.0).to_bits()
                        );
                    }
                }
            }
        }
    }

    /// An unrelated error used to clear the rejection bit just like successful ingress.
    #[cfg(panic = "unwind")]
    #[test]
    #[should_panic(expected = "unexpected IEEE ingress error")]
    fn unexpected_failure_cannot_qualify() {
        rejection_bit::<F32Enclosure>(Err(IntervalError::Overflow), (0.0, 1.0));
    }

    /// A successful constructor with the wrong result also fails the witness.
    #[cfg(panic = "unwind")]
    #[test]
    #[should_panic(expected = "unexpected IEEE bounds")]
    fn empty_cannot_qualify() {
        rejection_bit(Ok(F64Enclosure::empty()), (0.0, 1.0));
    }
}
