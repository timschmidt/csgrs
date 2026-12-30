//! Time strict Bézier splits through the public curve API and certified cubic
//! flattening. Scalar half-cuts materialize native pieces. Selected algebraic
//! cuts retain two source ranges, including when the selected root equals 1/2.

#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;
use support::{IntoCertified, decided};

use hypercurve::{
    BezierAlgebraicParameter2, BezierFlatteningOptions, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, CubicBezier2, Curve2, CurveParameter2, Point2, PredicatePolicy,
    RationalQuadraticBezier2, Real,
};

/// Embed a small integer control coordinate or polynomial coefficient exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Form an exact fixture ratio with a nonzero integer denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Construct a Cartesian control point from integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Check the source family, parameter charts and certified join for this fixture,
/// then time repeated splits. The checksum adds one per result pair and one for
/// matching families. The positive iteration count is the timing divisor.
fn time_cuts(
    label: &str,
    curve: &Curve2,
    parameter: &CurveParameter2,
    iterations: u32,
    policy: &PredicatePolicy,
) -> Result<(), Box<dyn std::error::Error>> {
    let cut = || support::under(policy, || curve.split_at(parameter.clone()));
    let (first, second) = cut()?.into_certified();
    let native = matches!(
        parameter.as_bezier_parameter(),
        Some(BezierParameter2::Exact(_))
    );
    for piece in [&first, &second] {
        assert_eq!(piece.family(), curve.family(), "{label}");
        assert_eq!(piece.geometry().is_some(), native, "{label}");
    }
    if native {
        assert_eq!(
            first.parameter_domain(),
            curve.parameter_domain(),
            "{label}"
        );
        assert_eq!(
            second.parameter_domain(),
            curve.parameter_domain(),
            "{label}"
        );
    } else {
        assert_eq!(
            first.parameter_domain().start(),
            curve.parameter_domain().start(),
            "{label}"
        );
        assert_eq!(first.parameter_domain().end(), parameter, "{label}");
        assert_eq!(second.parameter_domain().start(), parameter, "{label}");
        assert_eq!(
            second.parameter_domain().end(),
            curve.parameter_domain().end(),
            "{label}"
        );
    }
    let join = support::under(policy, || curve.point_at(parameter))?.into_certified();
    for endpoint in [first.end(), second.start()] {
        assert!(
            support::under(policy, || endpoint.coincides_with(&join))?.into_certified(),
            "{label}"
        );
    }

    let started = Instant::now();
    let mut total = 0_usize;
    for _ in 0..iterations {
        let (first, second) = cut()?.into_certified();
        total += black_box(usize::from(first.family() == second.family()) + 1);
    }
    let elapsed = started.elapsed();
    println!(
        "{label}: {iterations} iterations in {elapsed:?} ({:?}/iter), total={total}",
        elapsed / iterations
    );
    Ok(())
}

/// Select the unique root in the supplied interval and preserve its algebraic
/// parameter tag when passing it to the public splitter.
fn algebraic(
    coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
    policy: &PredicatePolicy,
) -> Result<CurveParameter2, Box<dyn std::error::Error>> {
    let polynomial = decided(crate::support::under_classified_result(policy, || {
        BezierParameterPolynomial::try_new_power_basis(coefficients)
    })?);
    let interval = decided(crate::support::under_classified_result(policy, || {
        BezierParameterInterval::try_new(lower, upper)
    })?);
    Ok(
        BezierParameter2::Algebraic(decided(crate::support::under_classified_result(
            policy,
            || BezierAlgebraicParameter2::try_isolate(polynomial, interval),
        )?))
        .into(),
    )
}

/// Run the cubic and rational-quadratic cuts, flatten the cubic with error 1/10
/// and depth limit 16, and repeat the cubic cuts at two selected roots.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let policy = PredicatePolicy::STRICT;
    let cubic = CubicBezier2::new(p(0, 0), p(2, 6), p(6, -2), p(8, 0));
    let curve = Curve2::try_from(cubic.clone()).unwrap();
    let iterations = 25_000_u32;
    let half: CurveParameter2 = BezierParameter2::Exact(q(1, 2)).into();
    time_cuts(
        "bezier_split_materialization_cubic",
        &curve,
        &half,
        iterations,
        &policy,
    )?;

    let flattening_options =
        crate::support::under_value(&policy, || BezierFlatteningOptions::try_new(q(1, 10), 16))?;
    let flatten_iterations = 10_000_u32;
    let started = Instant::now();
    let mut flattened_total = 0_usize;
    for _ in 0..flatten_iterations {
        let flattened = decided(crate::support::under_classified(&policy, || {
            cubic.flatten_certified(&flattening_options)
        }));
        flattened_total += black_box(flattened.points().len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_flatten_materialization_cubic: {flatten_iterations} iterations in {elapsed:?} ({:?}/iter), total={flattened_total}",
        elapsed / flatten_iterations
    );

    let rational_curve = Curve2::try_from(RationalQuadraticBezier2::try_new(
        p(0, 0),
        p(4, 8),
        p(8, 0),
        r(1),
        r(2),
        r(1),
    )?)
    .unwrap();
    time_cuts(
        "bezier_split_materialization_rational_quadratic",
        &rational_curve,
        &half,
        iterations,
        &policy,
    )?;

    // The selected root of 2t − 1 equals 1/2 and retains the source chart.
    let linear = algebraic(vec![r(-1), r(2)], q(2, 5), q(3, 5), &policy)?;
    time_cuts(
        "bezier_split_linear_algebraic_source_range_cubic",
        &curve,
        &linear,
        iterations,
        &policy,
    )?;

    // 2t^2 - 1 retains the selected root sqrt(1/2) and its endpoint images.
    let quadratic = algebraic(vec![r(-1), r(0), r(2)], q(2, 3), q(3, 4), &policy)?;
    time_cuts(
        "bezier_split_algebraic_endpoint_images_cubic",
        &curve,
        &quadratic,
        iterations,
        &policy,
    )?;

    Ok(())
}
