//! Exact evaluation and comparison of spatial points whose parameter is a selected algebraic root.

// The selected point graph crosses the default trait depth when checking Send.
#![recursion_limit = "256"]

use std::cmp::Ordering;

use hyperbrep::{
    Axis, Curve3, CurveParameterLocation, GeometricPoint3, GeometryError, Matrix4,
    OperationContext, Parameter, Point3, Real, Vector3, WorkBudget, WorkUsage,
};

/// Build a represented spatial point with integer coordinates.
fn point(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Construct an exact fixture coefficient from integers with a nonzero denominator.
fn rational(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Place the Bernstein controls of 32t⁵ − 2t − 1 on the x axis of a unit-chart curve.
fn quintic_controls() -> Vec<Point3> {
    [-5, -7, -9, -11, -13, 145]
        .map(|n| Point3::new(rational(n, 5), Real::zero(), Real::zero()))
        .to_vec()
}

/// Locate the origin and require each returned parameter to retain its root selection.
fn parameters(curve: &Curve3) -> Vec<Parameter> {
    let CurveParameterLocation::Parameters(parameters) =
        curve.parameters_of(Point3::origin()).unwrap()
    else {
        panic!("expected finite selected parameters");
    };
    assert!(
        parameters
            .iter()
            .all(|parameter| parameter.try_real().is_none())
    );
    parameters
}

/// Select the unique unit-interval root of the quintic for evaluation on a second curve.
fn root() -> Parameter {
    parameters(&Curve3::rational_bezier(quintic_controls(), vec![Real::one(); 6]).unwrap())
        .remove(0)
}

/// Check the generating line and selected parameter, then evaluate a represented midpoint.
#[test]
fn public_evaluation_retains_selected_images_and_authored_coordinate_views() {
    let parameter = root();
    let curve = Curve3::line(point(1, 2, 3), point(3, 5, 7)).unwrap();
    let selected = curve.point_at(&parameter).unwrap();
    assert!(selected.try_coordinates().is_none());
    let (source, retained) = selected.curve_source().unwrap();
    assert_eq!(source.kind(), curve.kind());
    assert_eq!(source.start().unwrap(), point(1, 2, 3));
    assert_eq!(source.end().unwrap(), point(3, 5, 7));
    assert_eq!(retained.compare(&parameter).unwrap(), Ordering::Equal);
    let lower = GeometricPoint3::from_coordinates(point(2, 3, 5));
    let upper = GeometricPoint3::from_coordinates(point(3, 5, 6));
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(
            selected.compare_coordinate(&lower, axis).unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            selected.compare_coordinate(&upper, axis).unwrap(),
            Ordering::Less
        );
    }
    let authored = curve
        .point_at(&Parameter::from_real(rational(1, 2)))
        .unwrap();
    assert_eq!(
        authored.try_coordinates(),
        Some(&Point3::new(Real::from(2), rational(7, 2), Real::from(5)))
    );
    assert!(authored.curve_source().is_none());
}

/// Distinguish independent equal images from a translation of exactly 10⁻¹⁰⁰⁰ along z.
#[test]
fn independent_curves_compare_selected_images_and_preserve_tiny_separation() {
    let parameter = root();
    let first = Curve3::line(point(0, 0, 0), point(2, 3, 4))
        .unwrap()
        .point_at(&parameter)
        .unwrap();
    let second = Curve3::line(point(0, 0, 0), point(2, 3, 4))
        .unwrap()
        .point_at(&root())
        .unwrap();
    assert!(first.coincides_with(&second).unwrap());
    let tiny: Real = "1e-1000".parse().unwrap();
    let shifted = Curve3::line(
        Point3::new(Real::zero(), Real::zero(), tiny.clone()),
        Point3::new(Real::from(2), Real::from(3), Real::from(4) + tiny),
    )
    .unwrap()
    .point_at(&parameter)
    .unwrap();
    assert!(!first.coincides_with(&shifted).unwrap());
    assert_eq!(
        first.compare_coordinate(&shifted, Axis::X).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        first.compare_coordinate(&shifted, Axis::Y).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        first.compare_coordinate(&shifted, Axis::Z).unwrap(),
        Ordering::Less
    );
}

/// Locate two ordered quartic roots and certify that both spatial images equal the origin.
#[test]
fn distinct_selected_parameters_can_reach_the_same_spatial_point() {
    let curve = Curve3::rational_bezier(
        [3, 3, -2, -12, 21]
            .map(|n| Point3::new(rational(n, 48), Real::zero(), Real::zero()))
            .to_vec(),
        vec![Real::one(); 5],
    )
    .unwrap();
    let parameters = parameters(&curve);
    assert_eq!(parameters.len(), 2);
    assert_eq!(
        parameters[0].compare(&parameters[1]).unwrap(),
        Ordering::Less
    );
    let first = curve.point_at(&parameters[0]).unwrap();
    let second = curve.point_at(&parameters[1]).unwrap();
    assert!(first.coincides_with(&second).unwrap());
    assert!(
        first
            .coincides_with(&GeometricPoint3::from_coordinates(Point3::origin()))
            .unwrap()
    );
}

/// Evaluate a selected quintic root in the NURBS knot interval [2, 5].
#[test]
fn selected_nurbs_evaluation_uses_the_authored_knot_chart() {
    let curve = Curve3::nurbs(
        5,
        quintic_controls(),
        vec![Real::one(); 6],
        std::iter::repeat_n(Real::from(2), 6)
            .chain(std::iter::repeat_n(Real::from(5), 6))
            .collect(),
    )
    .unwrap();
    let selected = curve.point_at(&parameters(&curve)[0]).unwrap();
    assert!(selected.try_coordinates().is_none());
    assert!(
        selected
            .coincides_with(&GeometricPoint3::from_coordinates(Point3::origin()))
            .unwrap()
    );
}

/// Compare a selected line point against both bounds on every axis, including constant axes.
#[test]
fn retained_point_bounds_enclose_all_coordinates_including_constant_projections() {
    let parameter = root();
    for curve in [
        Curve3::line(point(1, 2, 3), point(3, 5, 7)).unwrap(),
        Curve3::line(point(0, 0, 0), point(0, 0, 1)).unwrap(),
    ] {
        let selected = curve.point_at(&parameter).unwrap();
        let bounds = selected.bounds().unwrap();
        let lower = GeometricPoint3::from_coordinates(bounds.mins);
        let upper = GeometricPoint3::from_coordinates(bounds.maxs);
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            assert_ne!(
                selected.compare_coordinate(&lower, axis).unwrap(),
                Ordering::Less
            );
            assert_ne!(
                selected.compare_coordinate(&upper, axis).unwrap(),
                Ordering::Greater
            );
        }
        assert!(selected.try_coordinates().is_none());
    }
}

/// Compare transformed line endpoints and replay 64 inverse transforms on the same root.
#[test]
fn affine_transform_composition_keeps_selected_points_exact() {
    let parameter = root();
    let start = point(1, 2, 3);
    let end = point(3, 5, 7);
    let original = Curve3::line(start.clone(), end.clone())
        .unwrap()
        .point_at(&parameter)
        .unwrap();
    let transform =
        Matrix4::from_row_major([1, 2, 0, 3, 0, -1, 0, 4, 0, 0, 2, 5, 0, 0, 0, 1].map(Real::from));
    let inverse = transform.clone().inverse().unwrap();
    let expected = Curve3::line(
        transform.transform_point3(&start).unwrap(),
        transform.transform_point3(&end).unwrap(),
    )
    .unwrap()
    .point_at(&parameter)
    .unwrap();
    let mut replayed = original.clone();
    for _ in 0..64 {
        let moved = replayed.transformed(&transform).unwrap();
        assert!(moved.try_coordinates().is_none());
        assert!(moved.coincides_with(&expected).unwrap());
        replayed = moved.transformed(&inverse).unwrap();
        assert!(replayed.coincides_with(&original).unwrap());
        assert_eq!(
            replayed
                .curve_source()
                .unwrap()
                .1
                .compare(&parameter)
                .unwrap(),
            Ordering::Equal
        );
    }
}

/// Check distinct errors for an out-of-domain root, selected circle evaluation and affine collapse.
#[test]
fn selected_domain_errors_and_unsupported_angular_evaluation_remain_distinct() {
    let line = Curve3::line(point(0, 0, 0), point(1, 1, 1)).unwrap();
    let outside_source = Curve3::nurbs(
        5,
        quintic_controls(),
        vec![Real::one(); 6],
        std::iter::repeat_n(Real::from(2), 6)
            .chain(std::iter::repeat_n(Real::from(5), 6))
            .collect(),
    )
    .unwrap();
    assert_eq!(
        line.point_at(&parameters(&outside_source)[0]).unwrap_err(),
        GeometryError::ParameterOutsideDomain
    );
    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Real::one(),
        Real::zero(),
        Real::tau(),
    )
    .unwrap();
    assert_eq!(
        circle.point_at(&root()).unwrap_err(),
        GeometryError::UnsupportedSelectedEvaluation
    );
    assert_eq!(
        circle
            .point_at(&Parameter::from_real(Real::zero()))
            .unwrap()
            .try_coordinates(),
        Some(&point(1, 0, 0))
    );
    let mut singular = Matrix4::identity();
    singular.0[0][0] = Real::zero();
    let selected = line.point_at(&root()).unwrap();
    assert_eq!(
        selected.transformed(&singular).unwrap_err(),
        GeometryError::SingularTransform
    );
}

/// Compare shared point and source identities inside a zero-work operation context.
#[test]
fn shared_point_and_source_identity_do_not_require_solver_work() {
    let curve = Curve3::line(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let parameter = root();
    let first = curve.point_at(&parameter).unwrap();
    let same_source = curve.point_at(&parameter).unwrap();
    let outcome = OperationContext::strict(WorkBudget::ZERO).evaluate(|| {
        assert!(first.coincides_with(&first.clone()).unwrap());
        assert!(first.coincides_with(&same_source).unwrap());
    });
    outcome.result.unwrap();
    assert_eq!(outcome.usage, WorkUsage::default());
}

/// An exactly positive displacement whose strict sign initially needs more precision.
fn tiny_positive_difference() -> Real {
    let tiny: Real = "1e-2000".parse().unwrap();
    (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap()
}

/// A selected point outside the z axis has a nonzero x residual even if y order is unresolved.
#[test]
fn selected_line_inverse_recovers_a_proved_exclusion() {
    let line = Curve3::line(Point3::origin(), point(0, 0, 1)).unwrap();
    let parameter = root();
    for x in [0, 1] {
        let source = Curve3::rational_bezier(
            vec![
                point(x, 0, 0),
                Point3::new(x.into(), tiny_positive_difference(), 1.into()),
            ],
            vec![Real::one(); 2],
        )
        .unwrap();
        let query = source.point_at(&parameter).unwrap();
        let first_error = query
            .compare_linear_form(&(-Vector3::y()), &Real::zero())
            .unwrap_err();
        let locus = line.parameters_of(&query);
        if x == 0 {
            assert_eq!(locus.unwrap_err(), first_error);
        } else {
            assert!(matches!(locus.unwrap(), CurveParameterLocation::None));
        }
    }
}

/// A selected quintic image survives an oblique sweep. A different source
/// can supply an exact height even when its first control suggests a wrong visit.
#[test]
fn translation_inverse_certifies_the_query_independently_of_source_controls() {
    let parameter = root();
    let selected = |a, b| Curve3::line(a, b).unwrap().point_at(&parameter).unwrap();
    let origin = selected(point(0, 0, 0), point(3, 6, 0));
    let sweep =
        Curve3::translation(origin.clone(), Vector3::new([3.into(), 6.into(), 9.into()])).unwrap();
    let third = rational(1, 3);
    let query = sweep.point_at(&third.clone().into()).unwrap();
    let same = Curve3::line(point(4, 8, 3), point(1, 2, 3))
        .unwrap()
        .point_at(
            &parameter
                .affine_image(&(-Real::one()), &Real::one())
                .unwrap(),
        )
        .unwrap();
    let wrong = selected(point(1, 2, 3), point(4, 9, 3));
    for query in [&query, &same] {
        let CurveParameterLocation::Parameters(visits) = sweep.parameters_of(query).unwrap() else {
            panic!("the translated point needs one visit");
        };
        assert_eq!(visits.len(), 1);
        assert_eq!(visits[0].try_real(), Some(&third));
        assert!(
            sweep
                .point_at(&visits[0])
                .unwrap()
                .coincides_with(query)
                .unwrap()
        );
    }
    for miss in [wrong, point(1, 2, 3).into(), point(1, 2, 10).into()] {
        assert!(matches!(
            sweep.parameters_of(miss).unwrap(),
            CurveParameterLocation::None
        ));
    }
    // Matching controls are insufficient. The only varying coordinate
    // requires a difference of selected values without a represented view.
    let horizontal =
        Curve3::translation(selected(point(0, 0, 0), point(1, 0, 0)), Vector3::x()).unwrap();
    let query = selected(point(0, 0, 0), point(2, 0, 0));
    assert_eq!(
        horizontal.parameters_of(query).unwrap_err(),
        GeometryError::UnsupportedParameterLocation
    );
}

/// Keep exact comparison counts on a represented line and the selected
/// translation through the same displacement in both policy scopes.
#[cfg(feature = "dispatch-trace")]
#[test]
fn translation_inverse_preserves_certified_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let selected = Curve3::line(Point3::origin(), point(3, 6, 0))
            .unwrap()
            .point_at(&root())
            .unwrap();
        let line = Curve3::line(Point3::origin(), point(3, 6, 9)).unwrap();
        let sweep =
            Curve3::translation(selected, Vector3::new([3.into(), 6.into(), 9.into()])).unwrap();
        let third = rational(1, 3);
        let result = hypercurve::evaluate_under(policy, || {
            for (curve, counts) in [(&line, [5, 5]), (&sweep, [16, 12])] {
                let query = curve.point_at(&third.clone().into()).unwrap();
                // The first query prepares the selected coordinate projections.
                for expected in counts {
                    dispatch_trace::reset();
                    let location =
                        dispatch_trace::with_recording(|| curve.parameters_of(&query)).unwrap();
                    let trace = dispatch_trace::take_trace();
                    assert_eq!(
                        trace.operation_count("hyperlimit", "compare_reals"),
                        expected
                    );
                    let CurveParameterLocation::Parameters(visits) = location else {
                        panic!("expected one visit");
                    };
                    assert_eq!(visits.len(), 1);
                    assert_eq!(visits[0].try_real(), Some(&third));
                }
            }
        });
        assert_eq!(result.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// An easy off-axis exclusion cannot override exhaustion or cancellation
/// during an earlier endpoint comparison. A fresh attempt can still decide.
#[test]
fn translation_inverse_retains_resource_stops_and_retries() {
    use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};

    let selected = Curve3::line(Point3::origin(), point(1, 0, 0))
        .unwrap()
        .point_at(&root())
        .unwrap();
    let sweep = Curve3::translation(selected, Vector3::z()).unwrap();
    let query = Point3::new(rational(1, 2), Real::one(), rational(1, 2));
    let locate = || sweep.parameters_of(&query);
    let mut observed = None;
    let denied = OperationContext::strict(WorkBudget::ZERO).evaluate(|| observed = Some(locate()));
    assert_eq!(
        denied.result.unwrap_err().kind(),
        hyperbrep::WorkKind::RootRefinement
    );
    let failure = observed.take().unwrap().unwrap_err();
    assert!(
        matches!(&failure, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(b))
        if b.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
    );
    let token = CancellationToken::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        observed = Some(locate());
    });
    assert_eq!(
        cancelled.result.unwrap_err().kind(),
        hyperbrep::WorkKind::Cancellation
    );
    assert_eq!(observed.unwrap().unwrap_err(), failure);
    assert!(matches!(locate().unwrap(), CurveParameterLocation::None));
    assert!(matches!(
        hypercurve::provisional(locate).into_unverified().unwrap(),
        CurveParameterLocation::None
    ));
}

/// Require strict point equality to decline an unresolved displacement inside either policy scope.
#[test]
fn point_comparison_cannot_consume_ambient_approximate_equality() {
    let delta = tiny_positive_difference();
    let first = GeometricPoint3::from_coordinates(Point3::origin());
    let second = GeometricPoint3::from_coordinates(Point3::new(delta, Real::zero(), Real::zero()));
    assert!(first.coincides_with(&second).is_err());
    let approximate = hypercurve::provisional(|| first.coincides_with(&second));
    assert!(approximate.into_unverified().is_err());
}

/// Retry x order after refining the source scalar and independently certify separation along y.
#[test]
fn selected_comparison_retries_after_stronger_scalar_evidence() {
    let delta = tiny_positive_difference();
    let curve = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(delta.clone(), Real::one(), Real::zero()),
        ],
        vec![Real::one(); 2],
    )
    .unwrap();
    let selected = curve.point_at(&root()).unwrap();
    let origin = GeometricPoint3::from_coordinates(Point3::origin());
    assert!(selected.compare_coordinate(&origin, Axis::X).is_err());
    let provisional = hypercurve::provisional(|| selected.compare_coordinate(&origin, Axis::X));
    assert!(provisional.into_unverified().is_err());
    // An unresolved coordinate does not hide a certified separation in another.
    assert!(!selected.coincides_with(&origin).unwrap());
    assert_eq!(
        delta.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(
        selected.compare_coordinate(&origin, Axis::X).unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        selected
            .clone()
            .compare_coordinate(&origin, Axis::X)
            .unwrap(),
        Ordering::Greater
    );
    assert!(selected.try_coordinates().is_none());
}

/// Use a positive variable denominator and the quintic root to certify the spatial image (0, 1, 3).
#[test]
fn weighted_selected_image_preserves_the_shared_denominator_in_every_coordinate() {
    let weights = (1..=6).map(Real::from).collect::<Vec<_>>();
    let controls = quintic_controls()
        .into_iter()
        .zip(&weights)
        .map(|(point, weight)| {
            let x = (point.x / weight).unwrap();
            Point3::new(x.clone(), Real::one(), Real::from(2) * x + Real::from(3))
        })
        .collect();
    let curve = Curve3::rational_bezier(controls, weights).unwrap();
    let selected = curve.point_at(&root()).unwrap();
    assert!(selected.try_coordinates().is_none());
    assert!(selected.coincides_with(&point(0, 1, 3).into()).unwrap());
    let bounds = selected.bounds().unwrap();
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_ne!(
            selected
                .compare_coordinate(&bounds.mins.clone().into(), axis)
                .unwrap(),
            Ordering::Less
        );
        assert_ne!(
            selected
                .compare_coordinate(&bounds.maxs.clone().into(), axis)
                .unwrap(),
            Ordering::Greater
        );
    }
}

/// Check shared selections on eight native threads. Single-threaded Wasm
/// repeats the same evidence queries serially without claiming concurrency.
#[test]
fn concurrent_selected_queries_share_successful_evidence() {
    let parameter = root();
    let first = Curve3::line(point(0, 0, 0), point(2, 3, 4))
        .unwrap()
        .point_at(&parameter)
        .unwrap();
    let second = Curve3::line(point(0, 0, 0), point(2, 3, 4))
        .unwrap()
        .point_at(&root())
        .unwrap();
    let check = || {
        assert!(first.coincides_with(&second).unwrap());
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            assert_eq!(
                first.compare_coordinate(&second, axis).unwrap(),
                Ordering::Equal
            );
        }
        assert!(first.bounds().is_ok());
        assert!(second.bounds().is_ok());
    };
    #[cfg(not(target_arch = "wasm32"))]
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(check);
        }
    });
    #[cfg(target_arch = "wasm32")]
    for _ in 0..8 {
        check();
    }
}

/// Certify the same weighted linear form on a Bézier span and its nonunit NURBS chart.
#[test]
fn linear_forms_preserve_selected_roots_weights_and_nonunit_knot_charts() {
    let direction = Vector3::from_xyz(Real::from(2), Real::from(-3), Real::from(5));
    let weights = (1..=6).map(Real::from).collect::<Vec<_>>();
    // 2x - 3y + 5z = 20 + P(t)/W(t), with P(root) = 0.
    // Neither the point nor its individual coordinates are materialized.
    let controls = quintic_controls()
        .into_iter()
        .zip(&weights)
        .enumerate()
        .map(|(i, (p, w))| {
            let x = Real::from(i as i32);
            let y = &x * &x;
            let z = ((Real::from(20) + (p.x / w).unwrap() - Real::from(2) * &x
                + Real::from(3) * &y)
                / Real::from(5))
            .unwrap();
            Point3::new(x, y, z)
        })
        .collect::<Vec<_>>();
    let bezier = Curve3::rational_bezier(controls.clone(), weights.clone()).unwrap();
    let nurbs = Curve3::nurbs(
        5,
        controls,
        weights,
        std::iter::repeat_n(Real::from(2), 6)
            .chain(std::iter::repeat_n(Real::from(5), 6))
            .collect(),
    )
    .unwrap();
    let root_source = Curve3::nurbs(
        5,
        quintic_controls(),
        vec![Real::one(); 6],
        std::iter::repeat_n(Real::from(2), 6)
            .chain(std::iter::repeat_n(Real::from(5), 6))
            .collect(),
    )
    .unwrap();
    for (source, parameter) in [
        (bezier, root()),
        (nurbs, parameters(&root_source).remove(0)),
    ] {
        let selected = source.point_at(&parameter).unwrap();
        for _ in 0..2 {
            assert_eq!(
                selected
                    .compare_linear_form(&direction, &Real::from(20))
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                selected
                    .compare_linear_form(&direction, &Real::from(19))
                    .unwrap(),
                Ordering::Greater
            );
            assert_eq!(
                selected
                    .compare_linear_form(&direction, &Real::from(21))
                    .unwrap(),
                Ordering::Less
            );
            assert_eq!(
                selected
                    .compare_linear_form(&Vector3::zeros(), &Real::zero())
                    .unwrap(),
                Ordering::Equal
            );
            assert!(selected.try_coordinates().is_none());
        }
    }
    let line = Curve3::line(point(1, 2, 3), point(4, 4, 3)).unwrap();
    let selected = line.point_at(&root()).unwrap();
    assert_eq!(
        selected
            .compare_linear_form(&direction, &Real::from(11))
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        GeometricPoint3::from_coordinates(point(1, 2, 3))
            .compare_linear_form(&direction, &Real::from(11))
            .unwrap(),
        Ordering::Equal
    );
}

/// Refine a retained linear form’s source coefficient and retry its previously undecided sign.
#[test]
fn linear_form_uncertainty_is_strict_and_retries_after_refinement() {
    let delta = tiny_positive_difference();
    let selected = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(delta.clone(), Real::one(), Real::zero()),
        ],
        vec![Real::one(); 2],
    )
    .unwrap()
    .point_at(&root())
    .unwrap();
    assert!(
        selected
            .compare_linear_form(&Vector3::x(), &Real::zero())
            .is_err()
    );
    assert!(
        hypercurve::provisional(|| selected.compare_linear_form(&Vector3::x(), &Real::zero()))
            .into_unverified()
            .is_err()
    );
    assert_eq!(
        delta.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(
        selected
            .compare_linear_form(&Vector3::x(), &Real::zero())
            .unwrap(),
        Ordering::Greater
    );
}

/// Preserve a resource stop on the second axis-clearance test after an undecided first normal.
#[test]
fn rotation_clearance_preserves_a_resource_stop_after_an_undecided_normal() {
    let dx = tiny_positive_difference();
    let curve = Curve3::rational_bezier(
        vec![
            Point3::origin(),
            Point3::new(dx.clone(), tiny_positive_difference(), 1.into()),
        ],
        vec![Real::one(); 2],
    )
    .unwrap();
    let selected = curve.point_at(&root()).unwrap();
    let full = OperationContext::strict(WorkBudget::UNLIMITED);
    let first = full.evaluate(|| selected.compare_linear_form(&Vector3::y(), &Real::zero()));
    let unresolved = first.result.unwrap().unwrap_err();
    assert!(
        matches!(unresolved, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(b)) if b.reason()==hypercurve::UncertaintyReason::RealSign),
        "{unresolved:?}"
    );
    let budget = OperationContext::strict(WorkBudget {
        refinements: first.usage.refinements,
        promotions: first.usage.promotions,
    });
    let orbit = || {
        Curve3::rotation(
            selected.clone(),
            Point3::origin(),
            Vector3::z(),
            Real::zero(),
            Real::one(),
        )
    };
    let mut observed = None;
    let denied = budget.evaluate(|| observed = Some(orbit()));
    assert_eq!(
        denied.result.unwrap_err().kind(),
        hyperbrep::WorkKind::RootRefinement
    );
    let error = observed.unwrap().unwrap_err();
    assert!(
        matches!(error, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(b)) if b.reason()==hypercurve::UncertaintyReason::BudgetExhausted),
        "{error:?}"
    );
    assert_eq!(
        dx.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    let start = orbit().unwrap().point_at(&Real::zero().into()).unwrap();
    assert!(start.coincides_with(&selected).unwrap());
}

/// Inverse location can exclude the off-axis vertex without work. It must
/// never replace a refusal from the earlier x comparison with a mismatch.
#[test]
fn edge_endpoint_refusal_survives_an_easy_inverse_exclusion() {
    use hyperbrep::{BuildError, Endpoint, ModelBuilder, ParameterRange, WorkKind};
    use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};

    for endpoint in [Endpoint::Start, Endpoint::End] {
        let t = root();
        let curve = Curve3::line(Point3::origin(), point(1, 0, 0)).unwrap();
        let off_axis = Point3::new(rational(1, 2), Real::one(), Real::zero());
        let image = curve.point_at(&t).unwrap();
        let mut builder = ModelBuilder::new();
        let wrong = builder.vertex(off_axis.clone().into()).unwrap();
        let right = builder.vertex(image.clone()).unwrap();
        let key = builder.curve(curve.clone()).unwrap();
        let (fixed, range) = match endpoint {
            Endpoint::Start => (
                point(1, 0, 0),
                ParameterRange::new(t.clone(), Real::one().into()),
            ),
            Endpoint::End => (
                Point3::origin(),
                ParameterRange::new(Real::zero().into(), t.clone()),
            ),
        };
        let fixed = builder.vertex(fixed.into()).unwrap();
        let range = range.unwrap();
        let mut stage = |vertex| {
            let (start, end) = match endpoint {
                Endpoint::Start => (vertex, &fixed),
                Endpoint::End => (&fixed, vertex),
            };
            builder.edge(start, end, &key, range.clone()).map(|_| ())
        };
        let zero = OperationContext::strict(WorkBudget::ZERO);
        let mut reference = None;
        let denied = zero.evaluate(|| reference = Some(image.coincides_with(&off_axis.into())));
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let failure = reference.unwrap().unwrap_err();
        assert!(
            matches!(&failure, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(b))
            if b.reason() == hypercurve::UncertaintyReason::BudgetExhausted
                && b.operation() == hypercurve::CurveOperation2::Classification)
        );

        let mut observed = None;
        let attempt = zero.evaluate(|| observed = Some(stage(&wrong)));
        assert_eq!(attempt.result, denied.result);
        assert_eq!(
            observed.take(),
            Some(Err(BuildError::Geometry(failure.clone())))
        );
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            observed = Some(stage(&wrong));
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(observed, Some(Err(BuildError::Geometry(failure))));
        assert_eq!(
            stage(&wrong),
            Err(BuildError::EdgeEndpointMismatch { endpoint })
        );
        stage(&right).unwrap();
    }
}
