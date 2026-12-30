//! Exact control nets, native diagnostic causes and closed-boundary composition.
//!
//! The modeling inputs are exact controls, spline degree where applicable, and policy.

#![cfg(feature = "curve")]

use csgrs::{
    GeometryCertainty, GeometryContext, Real, curve,
    errors::{ValidationError, ValidationErrorKind},
};
use hypercurve::{BooleanOp, CurveError, CurveFamily2, CurvePath2, ExactCurveError};
use std::error::Error;

/// Converts an integer fixture coordinate exactly.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Forms an exact rational fixture value; denominators must be nonzero.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Returns the closed cubic with coordinates `x = 9t(1-t)^2`, `y = 9t^2(1-t)`.
fn cubic_controls() -> [[Real; 2]; 4] {
    [[r(0), r(0)], [r(3), r(0)], [r(0), r(3)], [r(0), r(0)]]
}

/// Requires an invalid-input error and returns it for native-source inspection.
fn invalid<T: std::fmt::Debug>(result: Result<T, ValidationError>) -> ValidationError {
    let error = result.expect_err("invalid construction must not publish geometry");
    assert_eq!(error.kind(), ValidationErrorKind::InvalidInput);
    error
}

#[test]
/// Reject malformed controls, open region endpoints and inadmissible degrees
/// before publishing a path or filled set under either policy.
fn malformed_controls_and_degrees_are_typed_failures() {
    let closed = cubic_controls();
    let open = [[r(0), r(0)], [r(1), r(0)], [r(1), r(1)], [r(0), r(1)]];
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for controls in [&[][..], &closed[..1]] {
            invalid(curve::bezier_path(controls, context));
            invalid(curve::bezier_region(controls, context));
        }
        invalid(curve::bezier_region(&open, context));
        for (controls, degree) in [(&[][..], 2), (&open[..], usize::MAX), (&open[..], 4)] {
            invalid(curve::bspline_path(controls, degree, context));
        }
    }
}

#[test]
/// Checks repeated line endpoints and degree-zero splines preserve native error variants and sources.
fn native_line_and_spline_errors_retain_their_causes() {
    let repeated = [[r(0), r(0)], [r(0), r(0)]];
    let controls = cubic_controls();
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let line = invalid(curve::bezier_path(&repeated, context));
        assert!(matches!(
            line,
            ValidationError::Curve(CurveError::ZeroLengthLine)
        ));
        assert!(line.source().unwrap().downcast_ref::<CurveError>().is_some());
        let spline = invalid(curve::bspline_path(&controls, 0, context));
        assert!(matches!(spline, ValidationError::ExactCurve(_)));
        assert!(
            spline
                .source()
                .unwrap()
                .downcast_ref::<ExactCurveError>()
                .is_some()
        );
    }
    assert!(matches!(
        invalid(curve::bezier_path(&repeated, GeometryContext::STRICT)),
        ValidationError::Curve(CurveError::ZeroLengthLine)
    ));
    assert!(matches!(
        invalid(curve::bspline_path(&controls, 0, GeometryContext::STRICT)),
        ValidationError::ExactCurve(_)
    ));
}

#[test]
/// Requires undecided native errors for the historical symbolic-endpoint cubic fixture.
///
/// The strict/approximate/strict sequence checks categories and downcastable
/// causes. It does not independently assert endpoint-equality uncertainty or
/// identify which native admission stage blocked.
fn unresolved_closure_is_undecided_across_policy_reuse() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    let controls = [[r(0), r(0)], [r(3), r(0)], [r(0), r(3)], [zero, r(0)]];
    for context in [
        GeometryContext::STRICT,
        GeometryContext::APPROXIMATE_512,
        GeometryContext::STRICT,
    ] {
        let error = curve::bezier_region(&controls, context)
            .expect_err("unresolved closure must not become empty geometry");
        assert_eq!(error.kind(), ValidationErrorKind::Undecided);
        assert!(matches!(error, ValidationError::ExactCurve(_)));
        assert!(
            error
                .source()
                .unwrap()
                .downcast_ref::<ExactCurveError>()
                .is_some()
        );
    }
    assert_eq!(
        curve::bezier_region(&controls, GeometryContext::STRICT)
            .unwrap_err()
            .kind(),
        ValidationErrorKind::Undecided
    );
}

/// Checks a single retained curve evaluates to represented exact coordinates at parameter one half.
fn assert_midpoint(path: &CurvePath2, x: &Real, y: &Real) {
    assert_eq!(path.curves().len(), 1);
    let point = path.curves()[0].point_at(&q(1, 2).into()).unwrap();
    let coordinates = point
        .coordinates()
        .expect("rational evaluation stays represented");
    assert_eq!(coordinates.x(), x);
    assert_eq!(coordinates.y(), y);
}

#[test]
/// Checks independent Bernstein midpoint values for control nets of sizes two through five.
///
/// Matching single-span splines retain the same values. Both policies,
/// native family tags, reversal and endpoint
/// correspondence are checked without replacing the control nets by samples.
fn exact_control_nets_survive_policy_changes_and_reversal() {
    let controls = [
        [r(0), r(0)],
        [r(1), r(2)],
        [r(2), r(1)],
        [r(3), r(0)],
        [r(4), r(2)],
    ];
    // Independently evaluated Bernstein polynomials at t=1/2. A clamped
    // single-span polynomial B-spline has these same polynomial values.
    let expected = [
        (q(1, 2), r(1), CurveFamily2::Line),
        (r(1), q(5, 4), CurveFamily2::QuadraticBezier),
        (q(3, 2), q(9, 8), CurveFamily2::CubicBezier),
        (r(2), r(1), CurveFamily2::RationalBezier),
    ];
    for (count, (x, y, family)) in (2..=5).zip(expected) {
        let control = &controls[..count];
        for context in [
            GeometryContext::STRICT,
            GeometryContext::APPROXIMATE_512,
            GeometryContext::STRICT,
        ] {
            let bezier = curve::bezier_path(control, context).unwrap();
            let spline = curve::bspline_path(control, count - 1, context).unwrap();
            assert_eq!(bezier.value.curves()[0].family(), family);
            assert_eq!(
                spline.value.curves()[0].family(),
                CurveFamily2::PolynomialBSpline
            );
            for outcome in [bezier, spline] {
                assert_eq!(outcome.certainty, GeometryCertainty::Certified);
                assert_midpoint(&outcome.value, &x, &y);
                let reversed = outcome.value.reversed().unwrap();
                assert_midpoint(&reversed, &x, &y);
                assert!(reversed.start().coincides_with(&outcome.value.end()).unwrap());
                assert!(reversed.end().coincides_with(&outcome.value.start()).unwrap());
            }
        }
    }
}

#[test]
/// Checks the closed cubic against its integral area 27/20 and selected membership probes.
///
/// Both policies must certify the fixture; empty union and nonuniform scaling
/// retain expected signed areas and tested memberships.
fn closed_cubic_preserves_exact_area_membership_and_composition() {
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let outcome = curve::bezier_region(&cubic_controls(), context).unwrap();
        assert_eq!(outcome.certainty, GeometryCertainty::Certified);
        // x=9t(1-t)^2, y=9t^2(1-t); 1/2 integral(x y'-y x') = 27/20.
        let region = outcome.value;
        assert_eq!(region.signed_area().unwrap(), Some(q(27, 20)));
        for (x, y, expected) in [
            (q(1, 2), q(1, 2), curve::RegionPointLocation::Inside),
            (q(9, 8), q(9, 8), curve::RegionPointLocation::Boundary),
            (q(3, 2), q(3, 2), curve::RegionPointLocation::Outside),
        ] {
            let location = curve::classify_xy(&region, x, y, context).unwrap();
            assert_eq!(location.certainty, GeometryCertainty::Certified);
            assert_eq!(location.value, expected);
        }
        let restored = region
            .boolean_region(&curve::empty(), BooleanOp::Union)
            .unwrap();
        assert_eq!(restored.signed_area().unwrap(), Some(q(27, 20)));
        let scaled = curve::scaled(&restored, r(2), r(3), csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert_eq!(scaled.signed_area().unwrap(), Some(q(81, 10)));
        assert_eq!(
            curve::classify_xy(&scaled, r(1), q(3, 2), csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            curve::RegionPointLocation::Inside
        );
        assert_eq!(
            curve::classify_xy(&scaled, r(3), q(9, 2), csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            curve::RegionPointLocation::Outside
        );
    }
}

#[test]
/// Checks a retraced quadratic is certified empty and composes with scaling and square union.
fn certified_retraced_boundary_is_empty_and_remains_composable() {
    let controls = [[r(0), r(0)], [r(1), r(0)], [r(0), r(0)]];
    assert!(
        curve::bezier_region(&controls, GeometryContext::STRICT)
            .unwrap()
            .value
            .is_empty()
    );
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let empty = curve::bezier_region(&controls, context).unwrap();
        assert_eq!(empty.certainty, GeometryCertainty::Certified);
        assert!(empty.value.is_empty());
        assert!(
            curve::scaled(&empty.value, r(2), r(3), csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap()
                .is_empty()
        );
        let square = curve::square(r(2), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        let restored = empty.value.boolean_region(&square, BooleanOp::Union).unwrap();
        assert_eq!(restored.signed_area().unwrap(), Some(r(4)));
        assert_eq!(
            curve::classify_xy(&restored, r(1), r(1), csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            curve::RegionPointLocation::Inside
        );
        assert_eq!(
            curve::classify_xy(&restored, r(3), r(1), csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            curve::RegionPointLocation::Outside
        );
    }
}

/// The four-span knot chart must survive path admission intact.
/// Check its interior knot and reversal against the original net.
#[test]
fn clamped_spline_retains_its_nonunit_domain() {
    let net = [0, 1, 2, 3, 4, 5, 6].map(|x| [r(x), r(1)]);
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let path = curve::bspline_path(&net, 3, context).unwrap();
        assert_eq!(path.certainty, GeometryCertainty::Certified);
        let curve = &path.value.curves()[0];
        let Some(hypercurve::CurveGeometry2::PolynomialBSpline(spline)) = curve.geometry()
        else {
            panic!("expected the clamped cubic carrier");
        };
        assert_eq!(spline.degree(), 3);
        assert_eq!(spline.knots(), &[0, 0, 0, 0, 1, 2, 3, 4, 4, 4, 4].map(r));
        assert_eq!(spline.control_points().len(), net.len());
        for (p, [x, y]) in spline.control_points().iter().zip(&net) {
            assert_eq!((p.x(), p.y()), (x, y));
        }
        for p in [path.value.reversed().unwrap(), path.value] {
            let mid = p.curves()[0].point_at(&r(2).into()).unwrap();
            assert_eq!(
                mid.coordinates(),
                Some(&hypercurve::Point2::from_values(3, 1))
            );
        }
    }
}

/// Retain the native predicate dispatch of line, quadratic, cubic,
/// unit-weight and spline paths followed by closed cubic admission.
#[cfg(feature = "dispatch-trace")]
#[test]
fn control_net_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let a = [(0, 0), (1, 2), (2, 1), (3, 0), (4, 2)].map(|(x, y)| [r(x), r(y)]);
    let closed = cubic_controls();
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        trace::reset();
        trace::with_recording(|| {
            for count in 2..=5 {
                assert_eq!(
                    curve::bezier_path(&a[..count], context).unwrap().certainty,
                    GeometryCertainty::Certified
                );
            }
            assert_eq!(
                curve::bspline_path(&a, 2, context).unwrap().certainty,
                GeometryCertainty::Certified
            );
            assert_eq!(
                curve::bezier_region(&closed, context).unwrap().certainty,
                GeometryCertainty::Certified
            );
        });
        let counts = trace::take_trace();
        let admissions =
            counts.path_count("hypercurve", "line-endpoint-admission", "distinct-rational");
        assert_eq!(admissions, 3);
        assert_eq!(counts.layer_count("hypercurve"), 4 + admissions);
        // Debug builds validate two canonical linear point witnesses.
        // Each validation adds exactly five rational comparisons.
        let comparisons = if cfg!(debug_assertions) { 131 } else { 121 };
        assert_eq!(counts.layer_count("hyperlimit"), comparisons + 8 + 74);
        for (op, path) in [
            ("boolean-carrier-preparation", "prepared"),
            ("curve-region-parameter-interior", "stored-envelope-separated"),
            ("regularization-successor", "forced-bijection"),
            ("retained-endpoint-scope", "topology-connectivity-first"),
        ] {
            assert_eq!(counts.path_count("hypercurve", op, path), 1);
        }
        assert_eq!(
            counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
        assert_eq!(
            counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            8
        );
        assert_eq!(
            counts.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            74
        );
    }
}
