//! Exact arithmetic for rational forms on a common point.
//!
//! A numerator and its original pole guards travel together. Products
//! retain both denominators, even if their coefficients would cancel.
//! A refused coefficient grid discards the partial expression. Scalar
//! payloads and the source point have independent storage requirements.

use super::*;
use crate::policy::decided_after_work;
use crate::storage::{copy_bivariate, first_variable};

/// Apply the same polynomial to two points before subtracting. Copy
/// the query before alignment so either operand can keep its own chart.
pub(super) fn projection_difference(
    first: &CurvePoint2,
    second: &CurvePoint2,
    numerator: BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    let one = decided!(first_variable(&[Real::one()]), Ok);
    point_form_difference(
        decided!(PointFormSource2::copy_from(first, &numerator, &one), Ok),
        PointFormSource2::new(second.clone(), numerator, one),
        policy,
    )
}

/// Subtract two aligned quotients. Keep an identical denominator once.
/// Otherwise use both cross products and retain the product of the guards.
pub(super) fn point_form_difference(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    let [first, second] = decided!(common_point_form_sources(first, second, policy)?, Ok);
    let (source, [left, right], denominator) = decided!(common_coordinates(first, second), Ok);
    let numerator = decided!(coefficient_storage(left.difference(&right)), Ok);
    Ok(decided_after_work(PointFormSource2::new(
        source,
        numerator,
        denominator,
    )))
}

/// Put two already aligned values over one weight, without dividing or
/// cancelling. Both numerators refer to the first selection after alignment.
pub(super) fn common_coordinates(
    x: PointFormSource2,
    y: PointFormSource2,
) -> Classification<(CurvePoint2, [BivariatePolynomial; 2], BivariatePolynomial)> {
    let (numerators, denominator) = if x.denominator == y.denominator {
        ([x.numerator, y.numerator], x.denominator)
    } else {
        let first = decided!(coefficient_storage(x.numerator.product(&y.denominator)));
        let second = decided!(coefficient_storage(y.numerator.product(&x.denominator)));
        let weight = decided!(coefficient_storage(x.denominator.product(&y.denominator)));
        ([first, second], weight)
    };
    decided_after_work((x.source, numerators, denominator))
}

/// Divide aligned forms after the caller proves the divisor nonzero.
/// Multiplying both output grids by the divisor's denominator keeps its
/// original zeros excluded even though division moves that factor upstairs.
pub(super) fn guarded_quotient(
    dividend: PointFormSource2,
    divisor: PointFormSource2,
) -> Classification<PointFormSource2> {
    let numerator = decided!(coefficient_storage(
        dividend
            .numerator
            .product(&divisor.denominator)
            .and_then(|value| value.product(&divisor.denominator))
    ));
    let denominator = decided!(coefficient_storage(
        dividend
            .denominator
            .product(&divisor.numerator)
            .and_then(|value| value.product(&divisor.denominator))
    ));
    decided_after_work(PointFormSource2::new(
        dividend.source,
        numerator,
        denominator,
    ))
}

/// Project two already aligned field coordinates onto (a,b). Keep a
/// shared denominator once even when a projection coefficient is zero.
/// The caller establishes the original guards before using the result.
pub(in crate::bezier_offset) fn point_form_linear_combination(
    [x, y]: &[PointFormSource2; 2],
    a: &Real,
    b: &Real,
) -> Classification<PointFormSource2> {
    decided!(decided_after_work(()));
    let (numerator, denominator) = if x.denominator == y.denominator {
        let left = bivariate_scale(decided!(copy_bivariate(&x.numerator)), a);
        let right = bivariate_scale(decided!(copy_bivariate(&y.numerator)), b);
        let sum = decided!(coefficient_storage(left.sum(&right)));
        (sum, decided!(copy_bivariate(&x.denominator)))
    } else {
        let left = bivariate_scale(
            decided!(coefficient_storage(x.numerator.product(&y.denominator))),
            a,
        );
        let right = bivariate_scale(
            decided!(coefficient_storage(y.numerator.product(&x.denominator))),
            b,
        );
        let sum = decided!(coefficient_storage(left.sum(&right)));
        (
            sum,
            decided!(coefficient_storage(x.denominator.product(&y.denominator))),
        )
    };
    decided_after_work(PointFormSource2::new(
        x.source.clone(),
        numerator,
        denominator,
    ))
}

/// Align both selections before multiplying the numerator and denominator
/// independently. An unresolved alignment supplies no product.
pub(super) fn point_form_product(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    let [first, second] = decided!(common_point_form_sources(first, second, policy)?, Ok);
    let numerator = decided!(
        coefficient_storage(first.numerator.product(&second.numerator)),
        Ok
    );
    let denominator = decided!(
        coefficient_storage(first.denominator.product(&second.denominator)),
        Ok
    );
    Ok(decided_after_work(PointFormSource2::new(
        first.source,
        numerator,
        denominator,
    )))
}

/// Form x products before y products. Only align and add when both
/// components have complete selections and weight grids.
pub(super) fn point_form_dot(
    first: &[PointFormSource2; 2],
    second: &[PointFormSource2; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    let component = |i: usize| {
        point_form_product(
            decided!(first[i].checked_copy(), Ok),
            decided!(second[i].checked_copy(), Ok),
            policy,
        )
    };
    let x = decided!(component(0)?, Ok);
    let y = decided!(component(1)?, Ok);
    let forms = decided!(common_point_form_sources(x, y, policy)?, Ok);
    Ok(point_form_linear_combination(
        &forms,
        &Real::one(),
        &Real::one(),
    ))
}
