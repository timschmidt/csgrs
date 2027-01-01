//! Retained line parameters must remain consumable beyond native quotient width.
//!
//! Supporting-line intersections may have parameters outside `[0,1]`. Exact point
//! reconstruction, independent rational expectations and native replay check the
//! returned parameters without introducing a segment-selection or tolerance rule.

use core::cmp::Ordering;
use hyperreal::{ExactDyadicLine2, Rational, Real};

/// Construct the exact signed dyadic mantissa*2^exponent used by the fixtures.
fn dyadic(mantissa: i64, exponent: i64) -> Real {
    Real::from(mantissa) * Real::from(2).powi_i64(exponent).unwrap()
}

/// Preserve the original 2^-200 parameter and its large, signed and non-dyadic
/// quotient counterparts. Swapping the lines exercises both accessors; reversing
/// the vertical line exercises determinant signs without changing the intersection.
#[test]
fn compact_parameters_materialize_beyond_native_quotient_width() {
    let half = Real::new(Rational::fraction(1, 2).unwrap());
    for (point_power, end_power) in [(-100, 100), (100, -100)] {
        for (point_scale, end_scale) in [(1, 1), (-3, 5), (3, -5), (-3, -5)] {
            let x = dyadic(point_scale, point_power);
            let end = dyadic(end_scale, end_power);
            let expected_parameter =
                (dyadic(point_scale, point_power - end_power) / Real::from(end_scale)).unwrap();
            for orientation in [-1, 1] {
                let horizontal_start = [Real::zero(), Real::zero()];
                let horizontal_end = [end.clone(), Real::zero()];
                let vertical_start = [x.clone(), Real::from(orientation)];
                let vertical_end = [x.clone(), Real::from(-orientation)];
                for swap in [false, true] {
                    let (a, b, c, d, expected) = if swap {
                        (
                            &vertical_start,
                            &vertical_end,
                            &horizontal_start,
                            &horizontal_end,
                            [half.clone(), expected_parameter.clone()],
                        )
                    } else {
                        (
                            &horizontal_start,
                            &horizontal_end,
                            &vertical_start,
                            &vertical_end,
                            [expected_parameter.clone(), half.clone()],
                        )
                    };
                    let line = ExactDyadicLine2::from_reals(a.each_ref(), b.each_ref()).unwrap();
                    let (parameters, point) =
                        line.intersection_point(c.each_ref(), d.each_ref()).unwrap();
                    assert_eq!(point, [x.clone(), Real::zero()]);
                    let actual = [
                        parameters.materialize_first_parameter(),
                        parameters.materialize_second_parameter(),
                    ];
                    assert_eq!(actual, expected);
                    for ((start, end), parameter) in [(a, b), (c, d)].into_iter().zip(&actual) {
                        for axis in 0..2 {
                            assert_eq!(
                                &start[axis] + (&end[axis] - &start[axis]) * parameter,
                                point[axis]
                            );
                        }
                    }
                    let (wide, _) = line
                        .wide_intersection_point(c.each_ref(), d.each_ref())
                        .unwrap();
                    assert_eq!(
                        wide.compare_first_parameter_to_compact(&parameters),
                        Ordering::Equal
                    );
                    assert_eq!(
                        wide.compare_second_parameter_to_compact(&parameters),
                        Ordering::Equal
                    );
                    #[cfg(feature = "serde")]
                    for parameter in actual {
                        assert_eq!(Real::from_json(&parameter.to_json()).unwrap(), parameter);
                    }
                }
            }
        }
    }
}

/// Exact binary64 ingress and deferred-point construction must expose the same
/// original 2^-200 witness without rounding its materialized parameter to a word.
#[test]
fn binary64_and_deferred_line_queries_preserve_tiny_parameters() {
    let huge = 2_f64.powi(100);
    let tiny = 2_f64.powi(-100);
    let line = ExactDyadicLine2::from_f64([0.0, 0.0], [huge, 0.0]).unwrap();
    let (parameters, point) = line
        .intersection_point_f64([tiny, -1.0], [tiny, 1.0])
        .unwrap();
    let (retained, deferred) = line
        .retained_intersection_point_f64([tiny, -1.0], [tiny, 1.0])
        .unwrap();
    let expected = dyadic(1, -200);
    assert_eq!(parameters.materialize_first_parameter(), expected);
    assert_eq!(retained.materialize_first_parameter(), expected);
    assert_eq!(deferred.materialize(), point);
    assert_eq!(point, [dyadic(1, -100), Real::zero()]);
}

/// Each coordinate may have a dyadic scale without being a rational value.
/// The diagonals still cross if that coordinate is replaced by its scale,
/// so a zero determinant cannot mask a lost symbolic factor.
#[test]
fn dyadic_lines_require_the_entire_coordinate_to_be_rational() {
    for position in 0..8 {
        for (coordinate, eligible) in [
            (Real::one(), true),
            (Real::pi(), false),
            (Real::from(2).sqrt().unwrap(), false),
            (Real::new(Rational::fraction(1, 3).unwrap()), false),
        ] {
            let mut values = [0, 0, 4, 4, 0, 4, 4, 0].map(Real::from);
            values[position] = coordinate;
            let [ax, ay, bx, by, cx, cy, dx, dy] = values.each_ref();
            let (a, b, c, d) = ([ax, ay], [bx, by], [cx, cy], [dx, dy]);
            let first = ExactDyadicLine2::from_reals(a, b);
            let second = ExactDyadicLine2::from_reals(c, d);
            let (line, start, end) = if position < 4 {
                (second.unwrap(), a, b)
            } else {
                (first.unwrap(), c, d)
            };
            let accepted = [
                ExactDyadicLine2::from_reals(start, end).is_some(),
                line.intersection_point(start, end).is_some(),
                line.wide_intersection_point(start, end).is_some(),
                Real::exact_rational_line_intersection2_point_known_dyadic(a, b, c, d).is_some(),
                Real::exact_rational_line_intersection2_point_known_dyadic_wide(a, b, c, d)
                    .is_some(),
                Real::exact_rational_line_intersection2_known_dyadic(a, b, c, d).is_some(),
            ];
            assert_eq!(accepted, [eligible; 6], "position {position} in {values:?}");
            assert_eq!(
                Real::exact_rational_line_intersection2_point_known_exact(a, b, c, d).is_some(),
                values[position].exact_rational_ref().is_some(),
            );
        }
    }
}
