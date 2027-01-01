//! Public admission metadata for rational coordinates with a deferred reduction.
use hyperreal::{ExactDyadicLine2, Rational};
use num::BigInt;

/// Canonical integers and fractions require zero reduction width even for a 1,025-bit magnitude.
#[test]
fn canonical_parts_need_no_reduction_regardless_of_size_or_sign() {
    for value in [
        Rational::from(0),
        Rational::from(-1),
        Rational::fraction(17, 31).unwrap(),
        Rational::from_bigint(BigInt::from(1) << 1024),
    ] {
        assert_eq!(value.reduction_input_bits(), 0);
    }
}

/// Intersect signed dyadic lines at x = ±3. Probing the 7- or 98-bit raw
/// ratio through an alias preserves its width before and after canonicalization.
/// With tracing enabled, only the first canonical read records a reduction.
#[test]
fn generated_coordinate_width_is_available_before_and_after_reduction() {
    for span in [6., 281_474_976_710_662.] {
        for x in [span, -span] {
            let line = ExactDyadicLine2::from_f64([0., 0.], [x, span]).unwrap();
            let (_, point) = line.intersection_point_f64([0., 3.], [x, 3.]).unwrap();
            let value = point[0].exact_rational_ref().unwrap();
            let alias = value.clone();
            let probe = || {
                let (_, numerator, denominator) = value.ratio_parts();
                let width = numerator.bits().max(denominator.bits());
                assert_eq!(width, if span == 6. { 7 } else { 98 });
                assert_eq!(value.reduction_input_bits(), width);
                assert_eq!(alias.reduction_input_bits(), width);
            };
            let reduce = || {
                assert_eq!(alias.numerator(), &3_u8.into());
                assert_eq!(alias.denominator(), &1_u8.into());
                assert_eq!(alias.is_negative(), x < 0.);
            };
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                dispatch_trace::with_recording(probe);
                assert!(dispatch_trace::take_trace().dispatch.is_empty());
                dispatch_trace::with_recording(reduce);
                assert_eq!(
                    dispatch_trace::take_trace().path_count(
                        "rational",
                        "canonicalization",
                        "lazy-internal-coordinate"
                    ),
                    1
                );
                dispatch_trace::with_recording(probe);
                assert!(dispatch_trace::take_trace().dispatch.is_empty());
            }
            #[cfg(not(feature = "dispatch-trace"))]
            {
                probe();
                reduce();
                probe();
            }
        }
    }
}

/// A lazy determinant quotient can land exactly on a fine grid or
/// between adjacent units. Check the next coarser grid too. The source
/// stays deferred until a caller explicitly asks for its canonical parts.
#[test]
fn deferred_grid_probes_preserve_the_input_and_round_outward() {
    for sign in [1, -1] {
        for (rise, n, d, lower, upper) in [
            (6., 3, 2, 384, 384),
            (9., 1, 1, 256, 256),
            (27., 1, 3, 85, 86),
        ] {
            let x = f64::from(sign) * 6.;
            let line = ExactDyadicLine2::from_f64([0., 0.], [x, rise]).unwrap();
            let (_, [point, _]) = line.intersection_point_f64([0., 1.5], [x, 1.5]).unwrap();
            let raw = point.exact_rational_ref().unwrap();
            let width = raw.reduction_input_bits();
            assert!(width > 0);
            let expected = Rational::fraction(i64::from(sign) * n, d).unwrap();
            for precision in [-128, -8, 0, -8] {
                let grid = || point.certified_dyadic_interval(precision).unwrap();
                #[cfg(feature = "dispatch-trace")]
                let bounds = {
                    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
                    reset();
                    let bounds = with_recording(grid);
                    let trace = take_trace();
                    assert_eq!(trace.operation_count("rational", "canonicalization"), 0);
                    if precision == -128 {
                        let endpoints = if d == 3 { 2 } else { 1 };
                        assert_eq!(trace.rational.temporary_rationals, endpoints);
                        assert_eq!(trace.rational.gcds, 0);
                    }
                    bounds
                };
                #[cfg(not(feature = "dispatch-trace"))]
                let bounds = grid();
                assert!(bounds[0] <= expected && bounds[1] >= expected);
                assert_eq!(bounds[0] == bounds[1], d == 1 || (d == 2 && precision < 0));
                if precision == -8 {
                    let pair = if sign < 0 {
                        [-upper, -lower]
                    } else {
                        [lower, upper]
                    };
                    assert_eq!(bounds, pair.map(|k| Rational::fraction(k, 256).unwrap()));
                }
                assert_eq!(raw.reduction_input_bits(), width);
            }
            assert_eq!(raw.numerator(), expected.numerator());
            assert_eq!(raw.denominator(), expected.denominator());
            assert_eq!(raw.sign(), expected.sign());
            assert_eq!(raw.reduction_input_bits(), width);
        }
    }
}
