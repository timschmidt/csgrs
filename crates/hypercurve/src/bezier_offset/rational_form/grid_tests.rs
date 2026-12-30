//! Reservation and algebra checks for shared projections and their consumers.

use super::*;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, bivariate, check_rational_dispatch, decided_ok, point};
use std::cmp::Ordering;

/// The displacement (3,4) projects positively along (1,1). Both
/// original grids must be available even when the operands are exact.
#[test]
fn projection_and_displacement() {
    let a = point(3, 4).into();
    let b = point(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let order = || common_point_linear_order(&a, &b, &Real::one(), &Real::one(), &policy);
        let delta = || common_point_constant_displacement(&a, &b, &policy);
        for skip in [0, 1] {
            assert_eq!(
                interrupt_workspace_for::<Vec<Real>, _>(2, skip, None, order).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                interrupt_workspace_for::<Vec<Real>, _>(2, skip, None, delta).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        after_denial(|| {
            assert_eq!(
                order().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                delta().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 8), order)),
            Ordering::Greater
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 12), delta)),
            Some((3.into(), 4.into()))
        );
    }
}

/// The stored sixth power cancels exactly. Subtraction still needs
/// all seven slots of the result row before it can expose that zero.
#[test]
fn difference_row() {
    let source: CurvePoint2 = point(1, 1).into();
    let form = || {
        PointFormSource2::new(
            source.clone(),
            bivariate(&[&[1, 2, 3, 4, 5, 6, 7]]),
            bivariate(&[&[1]]),
        )
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (a, b) = (form(), form());
        let result =
            refuse_matching_row::<Real, _>(7, 0, || point_form_difference(a, b, &policy)).unwrap();
        assert!(matches!(
            result,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let zero = decided_ok(point_form_difference(form(), form(), &policy));
        assert_eq!(zero.numerator, bivariate(&[&[0; 7]]));
        assert_eq!(zero.denominator, bivariate(&[&[1]]));
    }
}

/// The dot product of (P,P) with itself is 2P². The degree-twelve
/// row has leading coefficient 98. No intermediate vector is needed.
#[test]
fn dot_product_storage() {
    let source: CurvePoint2 = point(3, 4).into();
    let form = || {
        PointFormSource2::new(
            source.clone(),
            bivariate(&[&[1, 2, 3, 4, 5, 6, 7]]),
            bivariate(&[&[1]]),
        )
    };
    let vector = [form(), form()];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let dot = || point_form_dot(&vector, &vector, &policy);
        assert_eq!(
            matching_rows::<PointFormSource2>(2, || {
                let _ = decided_ok(dot());
            }),
            0
        );
        assert!(matches!(
            refuse_matching_row::<Real, _>(13, 0, dot).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let square = decided_ok(check_rational_dispatch((0, 100), dot));
        assert_eq!(
            square.numerator,
            bivariate(&[&[2, 8, 20, 40, 70, 112, 168, 208, 230, 232, 212, 168, 98]])
        );
        assert_eq!(square.denominator, bivariate(&[&[1]]));
    }
}

/// Moving the weight y of 3/y into the numerator of (2/x)/(3/y)
/// must not admit y=0. The stored quotient is 2y²/(3xy).
#[test]
fn division_keeps_both_weights() {
    let source: CurvePoint2 = point(4, 5).into();
    let divide = || {
        let a = PointFormSource2::new(source.clone(), bivariate(&[&[2]]), bivariate(&[&[0], &[1]]));
        let b = PointFormSource2::new(source.clone(), bivariate(&[&[3]]), bivariate(&[&[0, 1]]));
        guarded_quotient(a, b)
    };
    let quotient = crate::test_support::decided(divide());
    assert_eq!(quotient.numerator, bivariate(&[&[0, 0, 2]]));
    assert_eq!(quotient.denominator, bivariate(&[&[0, 0], &[0, 3]]));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let sign = |x, y| {
            point_rational_form_sign(
                &point(x, y).into(),
                &quotient.numerator,
                &quotient.denominator,
                &policy,
            )
        };
        for (x, y) in [(0, 5), (4, 0), (0, 0)] {
            assert!(matches!(
                sign(x, y),
                Err(CurveError::ZeroRationalPointDenominator)
            ));
        }
        assert_eq!(decided_ok(sign(4, 5)), RealSign::Positive);
        assert_eq!(decided_ok(sign(4, -5)), RealSign::Negative);
    }
}

/// Centers five units apart with radii three and two are externally
/// tangent. A blocked projection is distinct from a zero discriminant.
#[test]
fn circle_discriminant() {
    let a = point(3, 4).into();
    let b = point(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let discriminant = || {
            common_point_circle_pair_discriminant_sign(
                &a,
                &b,
                &Real::from(9),
                &Real::from(4),
                &policy,
            )
        };
        assert_eq!(
            refuse_workspace_for::<Vec<Real>, _>(2, discriminant).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((0, 20), discriminant)),
            RealSign::Zero
        );
    }
}

/// Both alignment shortcuts and plain point pullback must respect a
/// denied work scope. Retry on shared and distinct exact ordinates.
#[test]
fn alignment_replays_work() {
    let a: CurvePoint2 = point(2, 3).into();
    let y = bivariate(&[&[0, 1]]);
    let one = bivariate(&[&[1]]);
    let form = |source| PointFormSource2::new(source, y.clone(), one.clone());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let pull = || point_form_source(&a, &y, &one, &policy);
        after_denial(|| {
            assert!(matches!(
                pull(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let view = decided_ok(pull());
        assert_eq!(
            (&view.source, &view.numerator, &view.denominator),
            (&a, &y, &one)
        );
        for (b, expected) in [
            (a.clone(), Ordering::Equal),
            (point(4, 5).into(), Ordering::Less),
        ] {
            let align = || common_point_form_sources(form(a.clone()), form(b.clone()), &policy);
            after_denial(|| {
                assert!(matches!(
                    align(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            let [left, right] = decided_ok(align());
            assert!(left.same_source(&right));
            assert_eq!(
                decided_ok(common_point_linear_order(
                    &a,
                    &b,
                    &Real::zero(),
                    &Real::one(),
                    &policy,
                )),
                expected
            );
        }
    }
}

/// With P = 1+2y+3y²+4y³+xy, multiply both numerators and the weight
/// of (P,1)/(-y) by x³. This preserves the map and its first coordinate
/// at both inputs because x is nonzero. Seven powers per row distinguish
/// these reservations from the smaller integer buffers on native and WASI.
#[test]
fn recursive_power_tables() {
    let a: CurvePoint2 = point(2, 3).into();
    let n = bivariate(&[&[], &[], &[], &[1, 2, 3, 4], &[0, 1]]);
    let w = bivariate(&[&[], &[], &[], &[0, -1]]);
    let x3 = bivariate(&[&[], &[], &[], &[1]]);
    let map = crate::RationalMap2::new([n.clone(), x3], w.clone());
    let image = crate::curve_point::RationalPointImage2::construct(&a, &map, &CurveContext::STRICT)
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, expected, weight, tables) in [(&a, -148, 3, 6), (&image, 458, 9, 15)] {
            let query = || recursive_rational_value(source, &n, &w, &policy);
            let count = matching_rows::<RecursiveQuadraticValue>(7, || {
                decided_ok(query()).unwrap();
            });
            // Each homogeneous evaluation constructs x, y and weight
            // powers. The image adds three evaluations to the two queries.
            assert_eq!(count, tables);
            for skip in 0..count {
                assert!(matches!(
                    refuse_matching_row::<RecursiveQuadraticValue, _>(7, skip, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let value = decided_ok(query()).unwrap();
            check_quotient(&value, expected, weight, &policy);
        }
    }
}

/// Check a finite quotient by its original cross product, including
/// when the evaluated denominator is negative.
fn check_quotient(
    value: &RecursiveQuadraticProjectiveScalar,
    expected: i32,
    weight: i32,
    policy: &CurveContext,
) {
    assert_ne!(decided_ok(value.denominator.sign(policy)), RealSign::Zero);
    let left = value.numerator.scale(&Real::from(weight)).unwrap();
    let right = value.denominator.scale(&Real::from(expected)).unwrap();
    assert_eq!(
        decided_ok(left.subtract(&right).unwrap().sign(policy)),
        RealSign::Zero
    );
}

/// P = 1+2y+3y²+4y³+xy gives 148 at (2,3). The map (P,1)/(-y)
/// takes it to (-148/3,-1/3), where P is 458/27. The quotient
/// P/(-y) must use one degree even with the explicit padding.
#[test]
fn recursive_quotient_storage() {
    let a: CurvePoint2 = point(2, 3).into();
    let n = bivariate(&[&[1, 2, 3, 4, 0, 0], &[0, 1], &[0, 0, 0]]);
    let w = bivariate(&[&[0, -1]]);
    let map = crate::RationalMap2::new([n.clone(), bivariate(&[&[1]])], w.clone());
    let before = allocations();
    let degree = crate::rational_map::common_homogeneous_degree;
    assert_eq!(degree(&[&n, &w]), Classification::Decided(3));
    assert_eq!(
        degree(&[
            &map.numerators()[0],
            &map.numerators()[1],
            map.denominator()
        ]),
        Classification::Decided(3)
    );
    assert_eq!(allocations(), before);
    let image = crate::curve_point::RationalPointImage2::construct(&a, &map, &CurveContext::STRICT)
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, expected, weight, products, rows) in
            [(&a, -148, 3, 13, 7), (&image, 458, 9, 39, 17)]
        {
            let query = || recursive_rational_value(source, &n, &w, &policy);
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            // The source row and three power tables per polynomial all
            // request four words. The mapped point adds one source and
            // three polynomials. Refusing this layout used to abort in
            // scalar addition when a single digit needed a vector.
            assert_eq!(
                matching_rows::<usize>(4, || {
                    decided_ok(query()).unwrap();
                }),
                rows
            );
            for skip in 0..rows {
                assert!(matches!(
                    refuse_matching_row::<usize, _>(4, skip, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
            let value = check_rational_dispatch((0, products), || {
                let v = decided_ok(query()).unwrap();
                assert_eq!(decided_ok(v.numerator.sign(&policy)), RealSign::Positive);
                let sign = if expected < 0 {
                    RealSign::Negative
                } else {
                    RealSign::Positive
                };
                assert_eq!(decided_ok(v.denominator.sign(&policy)), sign);
                v
            });
            check_quotient(&value, expected, weight, &policy);
        }
    }
}

/// The stored degree includes padding in all four radical components.
/// A scalar lacks the target axis and cannot supply a degree, even if
/// another component already supplies a positive bound.
#[test]
fn dense_degree_without_storage() {
    let grid =
        |n: usize| DenseTensorPolynomial::try_new(vec![1, n], vec![Real::zero(); n]).unwrap();
    let mut p = TwoSquareRootExpression {
        rational: grid(2),
        first: grid(4),
        second: grid(3),
        product: grid(6),
    };
    let q = TwoSquareRootExpression::from_rational(grid(8)).unwrap();
    let before = allocations();
    assert_eq!(dense_expression_last_axis_degree(&[]), None);
    assert_eq!(dense_expression_last_axis_degree(&[&p]), Some(5));
    assert_eq!(dense_expression_last_axis_degree(&[&q, &p]), Some(7));
    assert_eq!(allocations(), before);
    p.first = DenseTensorPolynomial::try_new(vec![], vec![Real::zero()]).unwrap();
    assert_eq!(dense_expression_last_axis_degree(&[&q, &p]), None);
}
