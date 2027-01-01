//! Record conversion paths with a private small-integer cache, then repeat
//! with the same cache to check the steady-state counts.
#![cfg(feature = "dispatch-trace")]

use hyperreal::{Real, dispatch_trace};
use hypersolve::{
    BezierPowerBasisSubstitutionConfig, PolynomialCurvePoint2, RationalCurveControlPoint2,
    substitute_bezier_power_basis, substitute_bspline_knot_span_power_basis,
    substitute_nurbs_knot_span_power_basis, substitute_rational_bezier_power_basis,
};

/// Include the complete report in the comparison and exclude assertion work.
fn trace<T>(call: impl FnOnce() -> T) -> (T, [u64; 4]) {
    dispatch_trace::reset();
    let report = dispatch_trace::with_recording(call);
    let trace = dispatch_trace::take_trace();
    let summary = trace.correlation_summary();
    assert_eq!(summary.approximation_events, 0);
    let counts = [
        summary.dispatch_events,
        summary.predicate_events,
        trace.path_count("real", "constructor", "zero"),
        trace.path_count("real", "constructor", "one"),
    ];
    (report, counts)
}

/// Convert the clamped quadratic on [−3,2] with and without a double
/// weight zero. Also exercise forward differences above degree 32.
#[test]
fn conversion_paths() {
    let net = [(0, 0), (1, 2), (2, 0)].map(|(x, y)| PolynomialCurvePoint2::new(x.into(), y.into()));
    let weighted = [(0, 0, 1), (1, 2, -1), (2, 0, 1)]
        .map(|(x, y, w)| RationalCurveControlPoint2::new(x.into(), y.into(), w.into()));
    let knots = [-3, -3, -3, 2, 2, 2].map(Real::from);
    let mut high = vec![net[0].clone(); 34];
    high[33] = net[1].clone();
    let convert = || {
        let (polynomial, a) = trace(|| substitute_bezier_power_basis(&net, Default::default()));
        let (rational, b) =
            trace(|| substitute_rational_bezier_power_basis(&weighted, Default::default()));
        let (spline, c) = trace(|| {
            substitute_bspline_knot_span_power_basis(&net, &knots, 2, 2, Default::default())
        });
        let (nurbs, d) = trace(|| {
            substitute_nurbs_knot_span_power_basis(&weighted, &knots, 2, 2, Default::default())
        });
        let (large, e) = trace(|| {
            substitute_bezier_power_basis(
                &high,
                BezierPowerBasisSubstitutionConfig { max_degree: 33 },
            )
        });
        (
            (polynomial, rational, spline, nurbs, large),
            [a, b, c, d, e],
        )
    };
    let (cold, first) = convert();
    let (warm, second) = convert();
    assert_eq!(
        first,
        [
            [58, 0, 9, 3],
            [113, 0, 9, 9],
            [313, 0, 35, 12],
            [741, 0, 65, 30],
            [3087, 0, 1056, 6]
        ]
    );
    assert_eq!(
        second,
        [
            [56, 0, 9, 3],
            [111, 0, 9, 9],
            [311, 0, 35, 12],
            [741, 0, 65, 30],
            [3086, 0, 1056, 6]
        ]
    );
    assert_eq!(cold, warm);
    assert_eq!(cold.0.power_basis, cold.2.power_basis);
    assert_eq!(
        cold.1.homogeneous_power_basis,
        cold.3.homogeneous_power_basis
    );
    let curve = cold.4.power_basis.unwrap();
    assert_eq!(curve.x_coefficients[33], Real::one());
    assert_eq!(curve.y_coefficients[33], Real::from(2));
}
