//! Rational images of selected parameter points through native replay, exact queries and bounded work.

#[cfg(feature = "svg")]
#[path = "support/replay.rs"]
mod replay;

#[cfg(feature = "dispatch-trace")]
#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;

use hypercurve::*;
use hypersolve::BivariatePolynomial;
use std::cmp::Ordering;

/// Constructs a rational fixture coordinate with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Builds a bivariate polynomial whose row i stores the coefficients of xⁱ in ascending y powers.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Evaluates separate Bernstein nets for the parabola and its circle image at the positive root of 2t⁷ = 1.
fn source_and_independent_circle_point() -> (CurvePoint2, CurvePoint2) {
    let parameter = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                (-1).into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                2.into(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(q(3, 4), Real::one()).unwrap(),
        )
        .unwrap(),
    );
    let parabola = Curve2::try_from(
        RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::new(q(1, 2), 0.into()),
                Point2::from_values(1, 1),
            ],
            vec![1.into(); 3],
        )
        .unwrap(),
    )
    .unwrap();
    // Independent Bernstein data for (2t/(1+t²), (1-t²)/(1+t²)).
    let circle = Curve2::try_from(
        RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 1),
                Point2::from_values(1, 1),
                Point2::from_values(1, 0),
            ],
            vec![1.into(), 1.into(), 2.into()],
        )
        .unwrap(),
    )
    .unwrap();
    (
        parabola.point_at(&parameter.clone().into()).unwrap(),
        circle.point_at(&parameter.into()).unwrap(),
    )
}

/// Maps (t,t²) to the unit circle using the common denominator 1+t².
fn circle_map() -> RationalMap2 {
    RationalMap2::new(
        [polynomial(&[&[0], &[2]]), polynomial(&[&[1, -1]])],
        polynomial(&[&[1, 1]]),
    )
}

/// Checks each mapped coordinate against its independently evaluated circle coordinate.
#[test]
fn native_scalar_image_rational_query_control() {
    let (source, expected) = source_and_independent_circle_point();
    assert!(source.coordinates().is_none());
    for (numerator, coordinate) in [
        (polynomial(&[&[0], &[2]]), polynomial(&[&[0], &[1]])),
        (polynomial(&[&[1, -1]]), polynomial(&[&[0, 1]])),
    ] {
        let actual = source
            .rational_form(numerator, polynomial(&[&[1, 1]]))
            .unwrap();
        let independent = expected
            .rational_form(coordinate, polynomial(&[&[1]]))
            .unwrap();
        assert_eq!(actual.compare(&independent).unwrap(), Ordering::Equal);
    }
}

/// Checks circle incidence and recovers the original parabola point from a replayed image.
#[test]
fn native_scalar_point_image_replays_and_reenters_another_rational_map() {
    let (source, expected) = source_and_independent_circle_point();
    let mapped = source.rational_image(&circle_map()).unwrap();
    assert!(mapped.coincides_with(&expected).unwrap());
    let unit = mapped
        .rational_form(polynomial(&[&[-1, 0, 1], &[], &[1]]), polynomial(&[&[1]]))
        .unwrap();
    assert_eq!(
        unit.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Equal
    );
    let replay = mapped.definition().unwrap().into_point().unwrap();
    assert!(replay.coincides_with(&expected).unwrap());
    // Recover (t,t²), using t = X/(1+Y) and preserving its original guard.
    let inverse = RationalMap2::new(
        [polynomial(&[&[0], &[1, 1]]), polynomial(&[&[], &[], &[1]])],
        polynomial(&[&[1, 2, 1]]),
    );
    assert!(
        replay
            .rational_image(&inverse)
            .unwrap()
            .coincides_with(&source)
            .unwrap()
    );
}

/// Uses the selecting polynomial as a common factor to keep the original 0/0 invalid.
#[test]
fn native_scalar_point_map_rejects_the_original_pole() {
    let (source, _) = source_and_independent_circle_point();
    let pole = polynomial(&[&[-1], &[], &[], &[], &[], &[], &[], &[2]]);
    let invalid = RationalMap2::new([pole.clone(), pole.clone()], pole);
    assert!(matches!(
        source.rational_image(&invalid),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
}

/// Replays a translation of a retained source to make independently located comparison points.
fn shifted(point: CurvePoint2, dx: Real, dy: Real) -> CurvePoint2 {
    CurvePointDefinition2::Similarity {
        source: point,
        transform: Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            dx,
            dy,
        )
        .unwrap(),
    }
    .into_point()
    .unwrap()
}

/// Checks order, enclosure and guarded replay after changing the sign of all map coefficients.
#[test]
fn native_scalar_point_images_preserve_negative_denominators_and_order() {
    let (source, expected) = source_and_independent_circle_point();
    let negative = RationalMap2::new(
        [polynomial(&[&[0], &[-2]]), polynomial(&[&[-1, 1]])],
        polynomial(&[&[-1, -1]]),
    );
    let mapped = source.rational_image(&negative).unwrap();
    assert!(mapped.coincides_with(&expected).unwrap());
    let near = shifted(expected.clone(), q(1, 1_000_000), 0.into());
    assert_eq!(
        mapped.compare_coordinate(&near, Axis2::X).unwrap(),
        Ordering::Less
    );
    assert_eq!(
        near.compare_coordinate(&mapped, Axis2::X).unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        mapped.compare_coordinate(&near, Axis2::Y).unwrap(),
        Ordering::Equal
    );
    assert!(!mapped.coincides_with(&near).unwrap());
    for image in [
        mapped.clone(),
        shifted(mapped.clone(), 1.into(), (-1).into()),
    ] {
        let replay = image.definition().unwrap().into_point().unwrap();
        assert!(image.coincides_with(&replay).unwrap());
        let bounds = image.bounds().unwrap();
        for axis in [Axis2::X, Axis2::Y] {
            assert!(matches!(
                image
                    .compare_coordinate(&bounds.min().clone().into(), axis)
                    .unwrap(),
                Ordering::Equal | Ordering::Greater
            ));
            assert!(matches!(
                image
                    .compare_coordinate(&bounds.max().clone().into(), axis)
                    .unwrap(),
                Ordering::Equal | Ordering::Less
            ));
        }
    }
    // A downstream 0/0 must remain invalid even when numerator and denominator cancel.
    let unit = polynomial(&[&[-1, 0, 1], &[], &[1]]);
    let bad = CurvePointDefinition2::RationalImage {
        source: mapped.clone(),
        map: RationalMap2::new([unit.clone(), unit.clone()], unit),
    };
    assert!(matches!(
        bad.into_point(),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
    assert!(mapped.coincides_with(&expected).unwrap());
}

/// Loads a generated line in a fresh process, locates and splits its midpoint, and maps its endpoint again.
#[test]
#[cfg(feature = "svg")]
fn native_scalar_point_images_replay_in_a_fresh_process_before_exact_split() {
    let document = |path| {
        export_svg_document(&SvgGeometry2::new(
            CurveRegion2::empty(),
            vec![],
            vec![path],
        ))
        .unwrap()
    };
    let verify = |text: &str| {
        let replay = import_svg_document(text).unwrap();
        let (_, expected) = source_and_independent_circle_point();
        let line = &replay.paths()[0].curves()[0];
        assert!(line.start().coincides_with(&expected).unwrap());
        assert!(
            line.end()
                .coincides_with(&shifted(expected.clone(), 1.into(), 0.into()))
                .unwrap()
        );
        let midpoint = shifted(expected, q(1, 2), 0.into());
        let CurvePointLocations2::Locations(locations) = line.point_locations(&midpoint).unwrap()
        else {
            panic!("exact midpoint location")
        };
        assert_eq!(locations.len(), 1);
        let (first, second) = line.split_at(locations[0].parameter().unwrap()).unwrap();
        assert!(first.end().coincides_with(&midpoint).unwrap());
        assert!(second.start().coincides_with(&midpoint).unwrap());
        let next = document(CurvePath2::try_new(vec![first, second]).unwrap());
        assert_eq!(
            export_svg_document(&import_svg_document(&next).unwrap()).unwrap(),
            next
        );
        assert_eq!(export_svg_document(&replay).unwrap(), text);
        // Continue with a rational map after native reconstruction.
        let identity = RationalMap2::new(
            [polynomial(&[&[0], &[1]]), polynomial(&[&[0, 1]])],
            polynomial(&[&[1]]),
        );
        assert!(
            line.start()
                .rational_image(&identity)
                .unwrap()
                .coincides_with(&line.start())
                .unwrap()
        );
    };
    replay::in_fresh_process(
        "native_scalar_point_images_replay_in_a_fresh_process_before_exact_split",
        || {
            let (source, _) = source_and_independent_circle_point();
            let mapped = source.rational_image(&circle_map()).unwrap();
            let line =
                Curve2::try_line(mapped.clone(), shifted(mapped, 1.into(), 0.into())).unwrap();
            let text = document(CurvePath2::try_new(vec![line]).unwrap());
            verify(&text);
            text
        },
        verify,
    );
}

/// Requires the retained construction and independent incidence proof to complete with zero promotions.
#[test]
fn native_scalar_point_map_uses_no_independent_coordinate_promotion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let (source, expected) = source_and_independent_circle_point();
    let attempt = with_budget(
        WorkBudget {
            refinements: 4096,
            promotions: 0,
        },
        || {
            let image = source.rational_image(&circle_map())?;
            image.coincides_with(&expected)
        },
    );
    assert!(attempt.result.unwrap().unwrap());
    assert_eq!(attempt.usage.promotions, 0);
}

/// Checks the inner construction reports the same reached budget that the enclosing scope observes.
#[test]
fn native_scalar_point_image_does_not_publish_after_reached_exhaustion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let (source, _) = source_and_independent_circle_point();
    let attempt = with_budget(WorkBudget::ZERO, || {
        let result = source.rational_image(&circle_map());
        assert!(hypersolve::work_budget::exhaustion().is_some());
        assert!(
            matches!(result,Err(ExactCurveError::Blocked(blocker)) if blocker.reason()==UncertaintyReason::BudgetExhausted)
        );
    });
    let reached = attempt.result.unwrap_err();
    assert_eq!((reached.limit(), reached.used()), (0, 0));
    assert!(reached.requested() > 0);
}

/// Reuses the denied source with more work and checks its certainty through policy transitions.
#[test]
fn native_scalar_point_images_retry_after_actual_exhaustion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    for _ in 0..2 {
        let (source, expected) = source_and_independent_circle_point();
        let denied = with_budget(WorkBudget::ZERO, || source.rational_image(&circle_map()));
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                let image = source.rational_image(&circle_map())?;
                image.coincides_with(&expected)
            },
        );
        assert!(retry.result.unwrap().unwrap());
        assert_eq!(retry.usage.promotions, 0);
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let request = evaluate_under(policy, || source.rational_image(&circle_map()).unwrap());
            assert_eq!(request.certainty(), CurveCertainty::Certified);
            assert!(
                request
                    .certified()
                    .unwrap()
                    .coincides_with(&expected)
                    .unwrap()
            );
        }
    }
}

/// Count polynomial-sign dispatches while constructing x/(2+x) at four identity-image depths.
/// Compare each constructed query with the source only after reading the trace.
#[test]
#[cfg(feature = "dispatch-trace")]
fn nested_identity_images_use_linear_successful_sign_dispatch() {
    let (source, _) = source_and_independent_circle_point();
    let identity = RationalMap2::new(
        [polynomial(&[&[0], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    );
    let expected = source
        .rational_form(polynomial(&[&[0], &[1]]), polynomial(&[&[2], &[1]]))
        .unwrap();
    let mut point = source;
    let mut counts = Vec::new();
    for depth in 0..=8 {
        if depth != 0 {
            point = point.rational_image(&identity).unwrap();
        }
        if [0, 2, 4, 8].contains(&depth) {
            hyperreal::dispatch_trace::reset();
            let query = hyperreal::dispatch_trace::with_recording(|| {
                point.rational_form(polynomial(&[&[0], &[1]]), polynomial(&[&[2], &[1]]))
            })
            .unwrap();
            let count = hyperreal::dispatch_trace::take_trace().path_count(
                "hypercurve",
                "point-polynomial-sign",
                "dispatch",
            );
            counts.push((depth, count));
            assert_eq!(query.compare(&expected).unwrap(), Ordering::Equal);
        }
    }
    assert_eq!(counts, [(0, 1), (2, 5), (4, 9), (8, 17)]);
}

/// Bounds and cross-source comparisons convert the query to a parameter by
/// pulling it back through every image. That walk must share one sign scope:
/// a fresh scope per ancestor re-proves each remaining guard and is quadratic
/// in the image depth.
#[test]
#[cfg(feature = "dispatch-trace")]
fn nested_identity_image_bounds_and_comparisons_use_linear_sign_dispatch() {
    use fixture_order::real_order;

    let (source, _) = source_and_independent_circle_point();
    let identity = RationalMap2::new(
        [polynomial(&[&[0], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    );
    let expected = source
        .rational_form(polynomial(&[&[0], &[1]]), polynomial(&[&[2], &[1]]))
        .unwrap();
    let expected_bounds = expected.bounds().unwrap();
    // For u = t/(2+t), 2(2u)⁷ − (1−u)⁷ vanishes. This polynomial is strictly
    // increasing on the real line, so its sign certifies either enclosure end.
    let residual = |u: &Real| {
        Real::from(2) * (Real::from(2) * u.clone()).powi(7.into()).unwrap()
            - (Real::one() - u.clone()).powi(7.into()).unwrap()
    };
    let count = |operation: &dyn Fn()| {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::with_recording(operation);
        hyperreal::dispatch_trace::take_trace().path_count(
            "hypercurve",
            "point-polynomial-sign",
            "dispatch",
        )
    };
    let mut point = source;
    let mut counts = Vec::new();
    for depth in 0..=16 {
        if depth != 0 {
            point = point.rational_image(&identity).unwrap();
        }
        if [0, 4, 8, 16].contains(&depth) {
            let query = point
                .rational_form(polynomial(&[&[0], &[1]]), polynomial(&[&[2], &[1]]))
                .unwrap();
            let bounds = count(&|| {
                let (lower, upper) = query.bounds().unwrap();
                assert!(
                    real_order(&lower, &expected_bounds.1).is_le()
                        && real_order(&expected_bounds.0, &upper).is_le()
                );
                assert!(real_order(&residual(&lower), &Real::zero()).is_le());
                assert!(real_order(&residual(&upper), &Real::zero()).is_ge());
            });
            let comparison = count(&|| {
                assert_eq!(query.compare(&expected).unwrap(), Ordering::Equal);
            });
            counts.push((depth, bounds, comparison));
        }
    }
    eprintln!("nested identity bounds/comparison sign dispatches: {counts:?}");
    for (depth, bounds, comparison) in counts {
        assert!(
            bounds <= 4 * (depth + 1),
            "depth {depth} bounds used {bounds}"
        );
        assert!(
            comparison <= 8 * (depth + 1),
            "depth {depth} comparison used {comparison}"
        );
    }
}

/// A direct point enclosure walks every image ancestor too. Each guard must be
/// proved once in one validation scope: a fresh scope per ancestor re-proves
/// every remaining guard and is quadratic in the image depth.
#[test]
#[cfg(feature = "dispatch-trace")]
fn nested_identity_image_point_bounds_use_linear_sign_dispatch() {
    let (source, _) = source_and_independent_circle_point();
    let identity = RationalMap2::new(
        [polynomial(&[&[0], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    );
    let source_bounds = source.bounds().unwrap();
    let mut point = source.clone();
    let mut counts = Vec::new();
    for depth in 0..=16 {
        if depth != 0 {
            point = point.rational_image(&identity).unwrap();
        }
        if [0, 4, 8, 16].contains(&depth) {
            hyperreal::dispatch_trace::reset();
            let bounds = hyperreal::dispatch_trace::with_recording(|| point.bounds()).unwrap();
            let count = hyperreal::dispatch_trace::take_trace().path_count(
                "hypercurve",
                "point-polynomial-sign",
                "dispatch",
            );
            // Identity images enclose the source point by its own box.
            assert_eq!(bounds, source_bounds, "depth {depth}");
            assert!(point.coincides_with(&source).unwrap(), "depth {depth}");
            counts.push((depth, count));
        }
    }
    eprintln!("nested identity point bounds sign dispatches: {counts:?}");
    for (depth, count) in counts {
        assert!(
            count <= 4 * (depth + 1),
            "depth {depth} point bounds used {count} sign dispatches"
        );
    }
}

/// Cross-source arithmetic pulls each operand back to a common field. The
/// pullback must check every image guard in one sign scope: a fresh scope per
/// ancestor re-proves each remaining guard and is quadratic in the image depth.
#[test]
#[cfg(feature = "dispatch-trace")]
fn nested_identity_image_arithmetic_uses_linear_sign_dispatch() {
    let (source, _) = source_and_independent_circle_point();
    let identity = RationalMap2::new(
        [polynomial(&[&[0], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    );
    let form = |point: &CurvePoint2| {
        point
            .rational_form(polynomial(&[&[0], &[1]]), polynomial(&[&[2], &[1]]))
            .unwrap()
    };
    let base = form(&source);
    let doubled = source
        .rational_form(polynomial(&[&[0], &[2]]), polynomial(&[&[2], &[1]]))
        .unwrap();
    let squared = source
        .rational_form(
            polynomial(&[&[0], &[0], &[1]]),
            polynomial(&[&[4], &[4], &[1]]),
        )
        .unwrap();
    let count = |operation: &dyn Fn()| {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::with_recording(operation);
        hyperreal::dispatch_trace::take_trace().path_count(
            "hypercurve",
            "point-polynomial-sign",
            "dispatch",
        )
    };
    let mut point = source;
    let mut counts = Vec::new();
    for depth in 0..=16 {
        if depth != 0 {
            point = point.rational_image(&identity).unwrap();
        }
        if [0, 4, 8, 16].contains(&depth) {
            let nested = form(&point);
            let [sum, difference, product] =
                <[std::cell::OnceCell<CurvePointRationalForm2>; 3]>::default();
            let add = count(&|| _ = sum.set(nested.add(&base).unwrap()));
            let subtract = count(&|| _ = difference.set(nested.subtract(&base).unwrap()));
            let multiply = count(&|| _ = product.set(base.multiply(&nested).unwrap()));
            assert_eq!(
                sum.get().unwrap().compare(&doubled).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                difference
                    .get()
                    .unwrap()
                    .compare_to_real(&Real::zero())
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                product.get().unwrap().compare(&squared).unwrap(),
                Ordering::Equal
            );
            counts.push((depth, add, subtract, multiply));
        }
    }
    eprintln!("nested identity arithmetic sign dispatches: {counts:?}");
    for (depth, add, subtract, multiply) in counts {
        for (name, count) in [("add", add), ("subtract", subtract), ("multiply", multiply)] {
            assert!(
                count <= 4 * (depth + 1),
                "depth {depth} {name} used {count}"
            );
        }
    }
}
