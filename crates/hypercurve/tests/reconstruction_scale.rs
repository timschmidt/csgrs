//! Changes of length unit in the binary64 fitting adapter.
//! Coordinates and expected retained vertices are exact dyadics.

use hypercurve::{
    BulgeVertex2, Contour2, CurveString2, Point2, PolylineReconstructionOptions, Real, Segment2,
};

/// Require exact collinearity of projected samples. Three points
/// cannot promote an arc unless a test explicitly opts in.
const ZERO: PolylineReconstructionOptions = PolylineReconstructionOptions {
    distance_tolerance: 0.0,
    relative_tolerance: 0.0,
    duplicate_point_tolerance: 0.0,
    collinear_tolerance: 0.0,
    ..PolylineReconstructionOptions::DEFAULT
};

/// Embed each finite coordinate without decimal rounding.
fn point(x: f64, y: f64) -> Point2 {
    Point2::new(Real::try_from(x).unwrap(), Real::try_from(y).unwrap())
}

/// Require every input edge to survive in traversal order.
fn check_edges(points: &[Point2], options: PolylineReconstructionOptions) {
    let curve = CurveString2::reconstruct_from_polyline(points, options).unwrap();
    assert_eq!(curve.len(), points.len() - 1, "{points:?}");
    for (segment, pair) in curve.segments().iter().zip(points.windows(2)) {
        assert!(matches!(segment, Segment2::Line(_)));
        assert_eq!(segment.start(), &pair[0]);
        assert_eq!(segment.end(), &pair[1]);
    }
}

/// The midpoint is h above the chord, even if 2h² rounds to zero.
/// Keep the archived scales and the smallest positive binary64 height.
#[test]
fn nonzero_triangle_height() {
    for h in [
        1.,
        2f64.powi(-500),
        2f64.powi(-540),
        2f64.powi(-600),
        f64::from_bits(1),
        2f64.powi(600),
    ] {
        for sign in [-1., 1.] {
            let mut pts = [point(0., 0.), point(h, sign * h), point(2. * h, 0.)];
            check_edges(&pts, ZERO);
            pts.reverse();
            check_edges(&pts, ZERO);
        }
    }
}

/// At ordinary scale the rounded product (1+e)(2−2e) is 2.
/// Its exact value differs by 2e², so the middle point is off the line.
#[test]
fn cancellation_in_dyadic_determinant() {
    let e = f64::EPSILON;
    check_edges(
        &[point(0., 0.), point(1., 1. + e), point(2. - 2. * e, 2.)],
        ZERO,
    );
}

/// A directed diagonal stays straight even if its squared length overflows.
/// Passing the endpoint and coming back must still leave the return edge.
#[test]
fn straight_and_reversed_diagonals() {
    for h in [2f64.powi(-600), 1., 2f64.powi(600), f64::MAX] {
        let pts = [point(-h, h), point(0., 0.), point(h, -h)];
        let curve = CurveString2::reconstruct_from_polyline(&pts, ZERO).unwrap();
        let [Segment2::Line(edge)] = curve.segments() else {
            panic!("one chord at {h}")
        };
        assert_eq!(edge.start(), &pts[0]);
        assert_eq!(edge.end(), &pts[2]);
        check_edges(&[pts[0].clone(), pts[2].clone(), pts[1].clone()], ZERO);
    }
}

/// For a horizontal chord of length 2h the permitted distance is
/// inclusive at h. A half-height allowance must retain the turn.
#[test]
fn finite_tolerance_has_length_units() {
    for h in [2f64.powi(-600), 1., 2f64.powi(600)] {
        let pts = [point(0., 0.), point(h, h), point(2. * h, 0.)];
        for (absolute, relative) in [(h, 0.), (0., 0.5), (h * 0.5, 0.25)] {
            let opts = PolylineReconstructionOptions {
                distance_tolerance: absolute,
                relative_tolerance: relative,
                ..ZERO
            };
            let curve = CurveString2::reconstruct_from_polyline(&pts, opts).unwrap();
            assert_eq!(curve.len(), 1);
            check_edges(
                &pts,
                PolylineReconstructionOptions {
                    distance_tolerance: absolute / 2.,
                    relative_tolerance: relative / 2.,
                    ..ZERO
                },
            );
        }
    }
}

/// The first three samples determine a radius-five circle. Its fourth
/// sample completes a half turn, with the opposite bulge on reversal.
#[test]
fn semicircle_extension_keeps_scale_and_direction() {
    let options = PolylineReconstructionOptions {
        relative_tolerance: 1e-12,
        collinear_tolerance: 1e-12,
        ..ZERO
    };
    for h in [1., 2f64.powi(-600), 2f64.powi(600)] {
        for sign in [-1., 1.] {
            let pts = [
                point(5. * h, 0.),
                point(3. * h, sign * 4. * h),
                point(-3. * h, sign * 4. * h),
                point(-5. * h, 0.),
            ];
            let vertices = BulgeVertex2::reconstruct_polyline(&pts, options).unwrap();
            assert_eq!(vertices.len(), 2, "scale {h}");
            assert_eq!(vertices[0].point(), &pts[0]);
            assert_eq!(vertices[1].point(), &pts[3]);
            assert!((vertices[0].bulge().to_f64_lossy().unwrap() - sign).abs() < 1e-15);
            let curve = CurveString2::reconstruct_from_polyline(&pts, options).unwrap();
            assert!(matches!(curve.segments(),[Segment2::Arc(a)] if a.is_clockwise()==(sign<0.)));
        }
    }
}

/// Closing the sample chain keeps the apex. Its exact area is h².
#[test]
fn closed_triangle_survives_import() {
    for h in [1., 2f64.powi(-600), 2f64.powi(600)] {
        let pts = [point(0., 0.), point(2. * h, 0.), point(h, h)];
        let contour = Contour2::reconstruct_from_closed_polyline(&pts, ZERO).unwrap();
        assert_eq!(contour.len(), 3);
        let height = Real::try_from(h).unwrap();
        assert_eq!(contour.signed_area().unwrap(), Some(&height * &height));
    }
}

/// A long axis-aligned chord must not scale the measured height or
/// its absolute tolerance to zero. Check both axes and directions.
#[test]
fn small_height_on_long_chord() {
    let h = 2f64.powi(-600);
    let w = 2f64.powi(600);
    for mut pts in [
        [point(-w, 0.), point(0., h), point(w, 0.)],
        [point(0., -w), point(h, 0.), point(0., w)],
    ] {
        for _ in 0..2 {
            check_edges(
                &pts,
                PolylineReconstructionOptions {
                    distance_tolerance: h / 2.,
                    ..ZERO
                },
            );
            let options = PolylineReconstructionOptions {
                distance_tolerance: h,
                ..ZERO
            };
            assert_eq!(
                CurveString2::reconstruct_from_polyline(&pts, options)
                    .unwrap()
                    .len(),
                1
            );
            pts.reverse();
        }
    }
}

/// The signed height is 2e² divided by a chord length between 2 and 3.
/// The same observations bracket the exact threshold under a change of unit.
#[test]
fn small_allowance_on_nearly_collinear_diagonal() {
    let e = f64::EPSILON;
    for h in [1., 2f64.powi(-600), 2f64.powi(600)] {
        let pts = [
            point(0., 0.),
            point(h, h * (1. + e)),
            point(h * (2. - 2. * e), 2. * h),
        ];
        check_edges(
            &pts,
            PolylineReconstructionOptions {
                distance_tolerance: h * e * e / 2.,
                ..ZERO
            },
        );
        let options = PolylineReconstructionOptions {
            distance_tolerance: h * e * e,
            ..ZERO
        };
        assert_eq!(
            CurveString2::reconstruct_from_polyline(&pts, options)
                .unwrap()
                .len(),
            1
        );
    }
}

/// The first rising chord puts the sample at x = 2 within 2/√10
/// of the chord. Returning to the axis would put the peak a full unit
/// away. Keep the first acceptable bend and reject the next extension.
#[test]
fn axis_prefix_rechecks_every_sample_after_a_bend() {
    for vertical in [false, true] {
        let pts = [(0., 0.), (1., 0.), (2., 0.), (3., 1.), (4., 0.)]
            .map(|(x, y)| if vertical { point(y, x) } else { point(x, y) });
        let opts = PolylineReconstructionOptions {
            distance_tolerance: 0.75,
            ..ZERO
        };
        let curve = CurveString2::reconstruct_from_polyline(&pts, opts).unwrap();
        let [Segment2::Line(first), Segment2::Line(last)] = curve.segments() else {
            panic!("two directed lines");
        };
        assert_eq!(first.start(), &pts[0]);
        assert_eq!(first.end(), &pts[3]);
        assert_eq!(last.start(), &pts[3]);
        assert_eq!(last.end(), &pts[4]);
    }
}

/// A directed horizontal run needs only the native endpoint checks.
/// Pin the dispatch totals of the original 256-sample fit under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn directed_axis_dispatch() {
    use hypercurve::{PredicatePolicy, evaluate_under};
    use hyperreal::dispatch_trace;

    let pts: Vec<_> = (0..256).map(|x| point(x.into(), 0.)).collect();
    let opts = PolylineReconstructionOptions {
        min_arc_points: 3,
        distance_tolerance: 1e-8,
        ..Default::default()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            CurveString2::reconstruct_from_polyline(&pts, opts)
        })
        .certified()
        .unwrap()
        .unwrap();
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            let curve = evaluate_under(policy, || {
                CurveString2::reconstruct_from_polyline(&pts, opts)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(curve.len(), 1);
            assert_eq!(curve.segments()[0].start(), &pts[0]);
            assert_eq!(curve.segments()[0].end(), &pts[255]);
        });
        let trace = dispatch_trace::take_trace().correlation_summary();
        assert_eq!(trace.dispatch_events, 14);
        assert_eq!(trace.predicate_events, 0);
        assert_eq!(trace.approximation_events, 0);
    }
}
