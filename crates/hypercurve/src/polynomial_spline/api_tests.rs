use crate::test_support as support;

use crate::{Curve2, CurveParameterSide2, Similarity2};
use crate::{
    CurveContext, CurveError, CurveFamily2, CurveGeometry2, CurveOperation2, ExactCurveError,
    Point2, PolynomialSplineCurve2, Real, SplinePeriodicity2,
};

/// Embed an integer knot, coordinate or weight exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Build a planar control point from two integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Construct a fixture ratio from integer parts with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Create the clamped cubic on `[0,2]` with one interior knot at one.
fn two_span_cubic() -> PolynomialSplineCurve2 {
    PolynomialSplineCurve2::try_new_with_policy(
        3,
        vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
        vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value()
}

/// Retain an interior knot expressed using an unresolved symbolic zero under the terminal policy.
fn terminal_polynomial_spline() -> (PolynomialSplineCurve2, Real) {
    let half = q(1, 2);
    let symbolic_half = &half + support::terminally_unresolved_zero();
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 2), p(2, 0), p(3, -2), p(4, 0)],
        vec![
            r(0),
            r(0),
            r(0),
            half,
            symbolic_half.clone(),
            r(1),
            r(1),
            r(1),
        ],
        &CurveContext::APPROXIMATE_512,
    )
    .expect("the terminal policy must retain the symbolically repeated knot")
    .into_value();
    (curve, symbolic_half)
}

/// Compare strict blockers and provisional receipts for symbolically repeated knots, then
/// evaluate the retained source.
#[test]
fn polynomial_spline_construction_obeys_terminal_policy_without_replacing_knots() {
    let undecidable_zero = support::terminally_unresolved_zero();
    let symbolic_end = r(1) + undecidable_zero.clone();
    let controls = vec![p(0, 0), p(2, 0)];
    let knots = vec![r(0), r(0), symbolic_end.clone(), r(1)];

    assert!(matches!(
        PolynomialSplineCurve2::try_new_with_policy(
            1,
            controls.clone(),
            knots.clone(),
            &CurveContext::STRICT,
        ),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Construction
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));

    let constructed = PolynomialSplineCurve2::try_new_with_policy(
        1,
        controls,
        knots.clone(),
        &CurveContext::APPROXIMATE_512,
    )
    .expect("the terminal policy must validate the symbolic clamped knot");
    assert_eq!(
        constructed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(constructed.value.knots(), knots);
    assert_eq!(constructed.value.parameter_domain().1, &symbolic_end);

    let half = q(1, 2);
    let symbolic_half = &half + undecidable_zero;
    let evaluation_curve = PolynomialSplineCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 2), p(2, 0), p(3, -2), p(4, 0)],
        vec![
            r(0),
            r(0),
            r(0),
            half,
            symbolic_half.clone(),
            r(1),
            r(1),
            r(1),
        ],
        &CurveContext::APPROXIMATE_512,
    )
    .expect("the terminal policy must retain the symbolically repeated interior knot")
    .into_value();

    assert!(matches!(
        evaluation_curve.bezier_decomposition(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::BezierDecomposition
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
    let decomposition = evaluation_curve
        .bezier_decomposition(&CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must decompose the exact symbolic carrier");
    assert_eq!(
        decomposition.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(decomposition.value.spans().len(), 2);
    assert!(
        decomposition
            .value
            .refined_knots()
            .iter()
            .any(|knot| knot == &symbolic_half)
    );
    let spans = evaluation_curve
        .bezier_decomposition(&CurveContext::APPROXIMATE_512)
        .expect("borrowed spans must preserve terminal decomposition ownership");
    assert_eq!(
        spans.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(spans.value.spans().len(), 2);

    assert!(matches!(
        evaluation_curve.point_at_with_policy(&symbolic_half, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Evaluation
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
    let point = evaluation_curve
        .point_at_with_policy(&symbolic_half, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must evaluate the exact symbolic knot");
    assert_eq!(
        point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(point.value, p(2, 0));
    let derivatives = evaluation_curve
        .derivatives_at_side_with_policy(
            &symbolic_half,
            2,
            CurveParameterSide2::Left,
            &CurveContext::APPROXIMATE_512,
        )
        .expect("higher derivatives must use the selected terminal policy");
    assert_eq!(
        derivatives.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(derivatives.value.len(), 2);

    let top_level = Curve2::try_from(evaluation_curve).unwrap();
    let top_level_point = top_level
        .point_at_with_policy(
            &symbolic_half.clone().into(),
            &CurveContext::APPROXIMATE_512,
        )
        .expect("Curve2 must preserve spline evaluation certainty");
    assert_eq!(
        top_level_point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(top_level_point.value, p(2, 0).into());
    assert!(matches!(
        top_level.point_at_with_policy(&symbolic_half.clone().into(), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Evaluation
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
}

/// Split at the symbolic parameter and check the resulting authored parameter domains and policy
/// receipts.
#[test]
fn polynomial_subdivision_reconstruction_obeys_terminal_policy() {
    let curve = two_span_cubic();
    let undecidable_zero = support::terminally_unresolved_zero();
    let parameter = r(1) + undecidable_zero;

    assert!(matches!(
        curve.split_at_with_policy(parameter.clone(), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Subdivision
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));

    let split = curve
        .split_at_with_policy(parameter.clone(), &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must reach the unit-weight NURBS kernel");
    assert_eq!(
        split.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let (left, right) = split.into_value();
    assert_eq!(left.parameter_domain(), (&r(0), &parameter));
    assert_eq!(right.parameter_domain(), (&parameter, &r(2)));
    assert_eq!(left.end(), right.start());

    let clamped = curve
        .clamped_subcurve_with_policy(parameter.clone(), r(2), &CurveContext::APPROXIMATE_512)
        .expect("terminal policy must reach clamped polynomial reconstruction");
    assert_eq!(
        clamped.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(clamped.value.parameter_domain(), (&parameter, &r(2)));

    assert!(matches!(
        curve.subcurve_with_policy(parameter, r(2), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Subdivision
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
}

/// Check the receipts and operation labels of knot insertion, reversal
/// and similarity transformation with a symbolic repeated knot.
#[test]
fn polynomial_exact_edits_obey_terminal_policy_through_unit_weight_nurbs() {
    let (curve, symbolic_half) = terminal_polynomial_spline();
    let knot = q(3, 4);

    let strict_insertion = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap_err();
    assert!(matches!(
        strict_insertion,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::KnotInsertion
                && blocker.family() == Some(CurveFamily2::PolynomialBSpline)
    ));
    let inserted = curve
        .insert_knot_with_policy(knot, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must refine the polynomial carrier");
    assert_eq!(
        inserted.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(inserted.value.control_points().len(), 6);
    assert!(
        inserted
            .value
            .knots()
            .iter()
            .any(|value| value == &symbolic_half)
    );
    assert_eq!(
        curve
            .insert_knot_with_policy(q(3, 4), &CurveContext::STRICT)
            .unwrap_err(),
        strict_insertion
    );

    assert!(matches!(
        curve.reversed_with_policy(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Reversal
                && blocker.family() == Some(CurveFamily2::PolynomialBSpline)
    ));
    let reversed = curve
        .reversed_with_policy(&CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must validate reflected polynomial knots");
    assert_eq!(
        reversed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(reversed.value.start(), curve.end());
    assert_eq!(reversed.value.end(), curve.start());

    let transform = Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        r(5),
        r(-2),
    )
    .unwrap();
    assert!(matches!(
        curve.transform_similarity_with_policy(&transform, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Transformation
                && blocker.family() == Some(CurveFamily2::PolynomialBSpline)
    ));
    let transformed = Curve2::try_from(curve.clone())
        .unwrap()
        .transform_similarity_with_policy(&transform, &CurveContext::APPROXIMATE_512)
        .expect("Curve2 must propagate the policy through polynomial reconstruction");
    assert_eq!(
        transformed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        Curve2::try_from(curve).unwrap().reversed_with_policy(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Reversal
    ));
}

/// Exercise point and derivative evaluation of a degree-one source represented by elevated
/// quadratic spans.
#[test]
fn linear_polynomial_spline_evaluates_elevated_spans() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(2, 2), p(4, 0)],
        vec![r(0), r(0), r(1), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let half = (r(1) / r(2)).unwrap();
    let three_halves = (r(3) / r(2)).unwrap();

    assert_eq!(curve.degree(), 1);
    for (parameter, dy) in [(&half, 2), (&three_halves, -2)] {
        let tangent = support::certified(
            curve
                .derivative_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap(),
        );
        assert_eq!((tangent.dx(), tangent.dy()), (&r(2), &r(dy)));
    }
    assert_eq!(
        curve
            .point_at_with_policy(&half, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(1, 1)
    );
    assert_eq!(
        curve
            .point_at_with_policy(&three_halves, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(3, 1)
    );
    assert_eq!(
        curve
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
            .spans()
            .len(),
        2
    );
    assert!(
        curve
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
            .spans()
            .iter()
            .all(|span| matches!(span, CurveGeometry2::QuadraticBezier(_)))
    );
}

/// Require clones to borrow the same extraction and check its span and insertion counts.
#[test]
fn polynomial_spline_clones_share_one_decomposition() {
    let curve = two_span_cubic();
    let clone = curve.clone();

    let first = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let second = clone
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert!(std::ptr::eq(first, second));
    assert_eq!(first.spans().len(), 2);
    assert_eq!(first.inserted_knot_count(), 2);
    assert_eq!(
        first.refined_knots(),
        &[
            r(0),
            r(0),
            r(0),
            r(0),
            r(1),
            r(1),
            r(1),
            r(2),
            r(2),
            r(2),
            r(2)
        ]
    );
    assert_eq!(first.intervals(), &[(r(0), r(1)), (r(1), r(2))]);
    assert_eq!(first.intervals().len(), first.spans().len());
}
/// Evaluate a quartic through its unit-weight rational span and check its derivative.
#[test]
fn higher_degree_polynomial_spline_uses_exact_unit_weight_bezier_spans() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        4,
        vec![p(0, 0), p(1, 4), p(2, 0), p(3, 4), p(4, 0)],
        [vec![r(0); 5], vec![r(1); 5]].concat(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert_eq!(curve.degree(), 4);
    assert_eq!(
        curve
            .point_at_with_policy(&(r(1) / r(2)).unwrap(), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(2, 2)
    );
    let spans = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value()
        .spans();
    assert_eq!(spans.len(), 1);
    let CurveGeometry2::RationalBezier(span) = &spans[0] else {
        panic!("degree-four polynomial span did not use the general exact carrier");
    };
    assert_eq!(span.degree(), 4);
    assert!(span.weights().all(|weight| *weight == r(1)));

    let clone = curve.clone();
    let derivatives = clone
        .derivatives_at_with_policy(&(r(1) / r(2)).unwrap(), 4, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(
        curve
            .derivatives_at_with_policy(&(r(1) / r(2)).unwrap(), 4, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        derivatives
    );
    assert_eq!((derivatives[0].dx(), derivatives[0].dy()), (&r(4), &r(0)));
    assert_eq!((derivatives[1].dx(), derivatives[1].dy()), (&r(0), &r(0)));
    assert_eq!((derivatives[2].dx(), derivatives[2].dy()), (&r(0), &r(0)));
    assert_eq!(
        (derivatives[3].dx(), derivatives[3].dy()),
        (&r(0), &r(-768))
    );
}

/// Check the evaluated endpoints at knots two and four and preserve them through exact edits.
#[test]
fn unclamped_polynomial_spline_retains_exact_active_domain_endpoints() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
        (0..=6).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert_eq!(curve.parameter_domain(), (&r(2), &r(4)));
    assert_eq!(curve.start(), &Point2::new(r(1), r(2)));
    assert_eq!(curve.end(), &Point2::new(r(5), r(2)));
    assert_eq!(
        curve
            .point_at_with_policy(&r(2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve.start().clone()
    );
    assert_eq!(
        curve
            .point_at_with_policy(&r(4), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve.end().clone()
    );

    let reversed = curve
        .reversed_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(reversed.start(), curve.end());
    assert_eq!(reversed.end(), curve.start());
    assert_eq!(
        reversed
            .point_at_with_policy(&r(3), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&r(3), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// At a right-angle corner verify the automatic blocker and the horizontal and vertical one-sided
/// tangents.
#[test]
fn polynomial_spline_corner_requires_explicit_derivative_side() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(1, 0), p(1, 1)],
        vec![r(0), r(0), r(1), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert!(matches!(
        curve.derivative_at_with_policy(&r(1), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == crate::UncertaintyReason::Boundary
    ));
    let left = curve
        .derivative_at_side_with_policy(
            &r(1),
            crate::CurveParameterSide2::Left,
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
    let right = curve
        .derivative_at_side_with_policy(
            &r(1),
            crate::CurveParameterSide2::Right,
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
    assert_eq!((left.dx(), left.dy()), (&r(1), &r(0)));
    assert_eq!((right.dx(), right.dy()), (&r(0), &r(1)));
}

/// Distinguish the two one-sided positions at a full-multiplicity knot and check the automatic
/// blocker.
#[test]
fn discontinuous_polynomial_knot_requires_explicit_point_side() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 1), p(2, 0), p(10, 0), p(11, 1), p(12, 0)],
        vec![r(0), r(0), r(0), r(1), r(1), r(1), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert!(matches!(
        curve.point_at_with_policy(&r(1), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == crate::UncertaintyReason::Boundary
    ));
    assert_eq!(
        curve
            .point_at_side_with_policy(
                &r(1),
                crate::CurveParameterSide2::Left,
                &CurveContext::STRICT
            )
            .unwrap()
            .into_value(),
        p(2, 0)
    );
    assert_eq!(
        curve
            .point_at_side_with_policy(
                &r(1),
                crate::CurveParameterSide2::Right,
                &CurveContext::STRICT
            )
            .unwrap()
            .into_value(),
        p(10, 0)
    );
}

/// Compare the value at the shared knot with the exact endpoint of its extracted cubic span.
#[test]
fn polynomial_spline_interior_knot_uses_retained_span_boundary() {
    let curve = two_span_cubic();
    let decomposition = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let expected = match &decomposition.spans()[0] {
        CurveGeometry2::CubicBezier(span) => span.end().clone(),
        _ => panic!("cubic B-spline produced a non-cubic span"),
    };

    assert_eq!(
        curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        expected
    );
}

/// Reverse the traversal, compare values in reflected parameters and recover the original spline
/// on a second reversal.
#[test]
fn polynomial_spline_reversal_preserves_domain_source_and_image() {
    let curve = two_span_cubic();
    let reversed = curve
        .reversed_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(reversed.parameter_domain(), curve.parameter_domain());
    assert_eq!(reversed.start(), curve.end());
    assert_eq!(reversed.end(), curve.start());
    assert_eq!(
        reversed
            .point_at_with_policy(&(r(1) / r(2)).unwrap(), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&(r(3) / r(2)).unwrap(), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        reversed
            .reversed_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
    );
}

/// Check the refined net, split domains and a proper trim's endpoints against the authored curve.
#[test]
fn polynomial_spline_knot_insertion_split_and_subcurve_are_exact() {
    let curve = PolynomialSplineCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        vec![r(0), r(0), r(0), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let samples = [
        r(0),
        (r(1) / r(2)).unwrap(),
        r(1),
        (r(3) / r(2)).unwrap(),
        r(2),
    ];
    let expected = samples
        .iter()
        .map(|parameter| {
            curve
                .point_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap()
                .into_value()
        })
        .collect::<Vec<_>>();

    let inserted = curve
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(
        inserted.control_points().len(),
        curve.control_points().len() + 1
    );
    assert_eq!(
        inserted.control_points(),
        &[p(0, 0), p(1, 2), p(3, 2), p(4, 0)]
    );
    assert_eq!(
        inserted.knots(),
        &[r(0), r(0), r(0), r(1), r(2), r(2), r(2)]
    );
    assert_eq!(
        samples
            .iter()
            .map(|parameter| inserted
                .point_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap()
                .into_value())
            .collect::<Vec<_>>(),
        expected
    );

    let (left, right) = curve
        .split_at_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.parameter_domain(), (&r(0), &r(1)));
    assert_eq!(right.parameter_domain(), (&r(1), &r(2)));
    assert_eq!(
        left.end(),
        &curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(right.start(), left.end());
    assert_eq!(left.end(), &p(2, 2));

    let middle = curve
        .subcurve_with_policy(
            (r(1) / r(2)).unwrap(),
            (r(3) / r(2)).unwrap(),
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
    assert_eq!(middle.start(), &Point2::new(r(1), q(3, 2)));
    assert_eq!(middle.end(), &Point2::new(r(3), q(3, 2)));
    assert_eq!(
        middle.start(),
        &curve
            .point_at_with_policy(&(r(1) / r(2)).unwrap(), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        middle.end(),
        &curve
            .point_at_with_policy(&(r(3) / r(2)).unwrap(), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// Require invalid spline data to retain its construction operation, polynomial family and layout
/// cause.
#[test]
fn invalid_polynomial_spline_evidence_context_and_source() {
    let error = PolynomialSplineCurve2::try_new_with_policy(
        4,
        vec![p(0, 0), p(1, 1), p(2, 1), p(3, 1), p(4, 0)],
        vec![r(0); 10],
        &CurveContext::STRICT,
    )
    .unwrap_err();

    assert_eq!(error.operation(), CurveOperation2::Construction);
    assert_eq!(error.family(), Some(CurveFamily2::PolynomialBSpline));
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: CurveError::InvalidBSpline,
            ..
        }
    ));
}

/// Require an exterior parameter to report polynomial spline evaluation and the invalid-parameter
/// cause.
#[test]
fn polynomial_spline_out_of_domain_evaluation_is_contextual() {
    let curve = two_span_cubic();
    let error = curve
        .point_at_with_policy(&r(3), &CurveContext::STRICT)
        .unwrap_err();

    assert_eq!(error.operation(), CurveOperation2::Evaluation);
    assert_eq!(error.family(), Some(CurveFamily2::PolynomialBSpline));
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: CurveError::InvalidCurveParameter,
            ..
        }
    ));
}

/// Compare wrapped evaluation with the active chart, including derivatives through fourth order.
#[test]
fn periodic_polynomial_spline_wraps_and_reuses_exact_native_evaluation() {
    let curve = PolynomialSplineCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert!(matches!(
        curve.periodicity(),
        SplinePeriodicity2::Periodic { .. }
    ));
    assert_eq!(curve.period(), Some(&r(4)));
    assert_eq!(curve.start(), curve.end());
    assert_eq!(
        curve
            .point_at_wrapped_with_policy(&r(-1), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(0, 1)
    );
    assert_eq!(
        curve
            .point_at_wrapped_with_policy(&r(5), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(2, 1)
    );
    assert_eq!(
        curve
            .derivatives_at_wrapped_with_policy(&q(11, 2), 4, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .derivatives_at_with_policy(&q(3, 2), 4, &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// Check the strict ordering blocker at a symbolic seam and the qualified point returned through
/// Curve2.
#[test]
fn periodic_polynomial_wrapping_obeys_terminal_policy() {
    let curve = PolynomialSplineCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let undecidable_zero = support::terminally_unresolved_zero();
    let wrapped_seam = r(4) + undecidable_zero;

    assert!(matches!(
        curve.point_at_wrapped_with_policy(&wrapped_seam, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Evaluation
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
    let point = curve
        .point_at_wrapped_with_policy(&wrapped_seam, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must resolve an undecidable periodic seam");
    assert_eq!(
        point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(point.value, curve.start().clone());

    let derivative = curve
        .derivative_at_wrapped_side_with_policy(
            &wrapped_seam,
            CurveParameterSide2::Right,
            &CurveContext::APPROXIMATE_512,
        )
        .expect("wrapped derivative selection must share the terminal policy");
    assert_eq!(
        derivative.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        derivative.value,
        curve
            .derivative_at_side_with_policy(
                &r(0),
                CurveParameterSide2::Right,
                &CurveContext::STRICT,
            )
            .unwrap()
            .into_value()
    );

    let top_level = Curve2::try_from(curve).unwrap();
    let top_level_point = top_level
        .point_at_wrapped_with_policy(&wrapped_seam, &CurveContext::APPROXIMATE_512)
        .expect("Curve2 must preserve wrapped terminal certainty");
    assert_eq!(
        top_level_point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        Some(&top_level_point.value),
        top_level.start().coordinates()
    );
}

/// Compare whole-period refinement and reversal with finite split, trim and clamped children.
#[test]
fn periodic_polynomial_editing_preserves_only_whole_curve_periodicity() {
    let curve = PolynomialSplineCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let inserted = curve
        .insert_knot_with_policy(q(1, 2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(inserted.period(), curve.period());
    assert_eq!(
        inserted
            .point_at_wrapped_with_policy(&r(5), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_wrapped_with_policy(&r(5), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );

    let reversed = curve
        .reversed_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(reversed.period(), curve.period());
    assert_eq!(
        reversed
            .point_at_wrapped_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_wrapped_with_policy(&r(3), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );

    let (left, right) = curve
        .split_at_with_policy(r(2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.period(), None);
    assert_eq!(right.period(), None);

    let clamped = curve
        .clamped_subcurve_with_policy(r(0), r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(clamped.period(), None);
    assert_eq!(clamped.parameter_domain(), (&r(0), &r(1)));
    assert_eq!(clamped.knots(), &[r(0), r(0), r(0), r(1), r(1), r(1)]);
    assert_eq!(
        clamped.start(),
        &curve
            .point_at_with_policy(&r(0), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        clamped.end(),
        &curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// Distinguish invalid periodic layout from a wrap request on an open spline.
#[test]
fn periodic_polynomial_spline_evidence_layout_and_wrapping_errors() {
    let invalid = PolynomialSplineCurve2::try_new_periodic_with_policy(
        3,
        vec![p(0, 0), p(1, 0), p(1, 1)],
        vec![r(0), r(1), r(2), r(3)],
        &CurveContext::STRICT,
    )
    .unwrap_err();
    assert!(matches!(
        invalid,
        ExactCurveError::Invalid {
            cause: CurveError::InvalidPeriodicSpline,
            ..
        }
    ));

    let open = two_span_cubic();
    let error = open
        .point_at_wrapped_with_policy(&r(3), &CurveContext::STRICT)
        .unwrap_err();
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: CurveError::CurveIsNotPeriodic,
            ..
        }
    ));
}

/// Refuse the shared spline after preparing its endpoints. Cancellation at
/// the same boundary must discard a seeded extraction as well. Retry from
/// the same controls and evaluate the surviving clone on its original chart.
#[test]
fn polynomial_spline_owner_retry() {
    use super::PolynomialSplineData2;
    use crate::{UncertaintyReason, storage::interrupt_owner};
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_cancellable_budget};

    let controls = [p(0, 0), p(2, 4), p(4, 4), p(6, 0)];
    let blocked = |reason| {
        ExactCurveError::blocked(
            CurveOperation2::Construction,
            CurveFamily2::PolynomialBSpline,
            reason,
        )
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (knots, period, lo, hi, start, end) in [
            (vec![0, 0, 0, 1, 2, 2, 2], None, 0, 2, p(0, 0), p(6, 0)),
            ((0..=6).collect(), None, 2, 4, p(1, 2), p(5, 2)),
            ((0..=4).collect(), Some(r(4)), 0, 4, p(1, 2), p(1, 2)),
        ] {
            let build = || {
                let breaks = knots.iter().copied().map(r).collect();
                if period.is_some() {
                    PolynomialSplineCurve2::try_new_periodic_with_policy(
                        2,
                        controls.to_vec(),
                        breaks,
                        &policy,
                    )
                } else {
                    PolynomialSplineCurve2::try_new_with_policy(
                        2,
                        controls.to_vec(),
                        breaks,
                        &policy,
                    )
                }
            };
            assert_eq!(
                interrupt_owner::<PolynomialSplineData2, _>(0, None, build).unwrap_err(),
                blocked(UncertaintyReason::StorageUnavailable)
            );
            let token = crate::CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    interrupt_owner::<PolynomialSplineData2, _>(0, Some(token.clone()), build)
                        .unwrap_err(),
                    blocked(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);

            let source = support::certified(build().unwrap());
            let curve = source.clone();
            drop(source);
            assert_eq!(curve.period(), period.as_ref());
            assert_eq!(curve.parameter_domain(), (&r(lo), &r(hi)));
            assert_eq!((curve.start(), curve.end()), (&start, &end));
            assert_eq!(
                support::certified(curve.point_at_with_policy(&r(lo + 1), &policy).unwrap()),
                p(3, 4)
            );
            if period.is_some() {
                assert_eq!(
                    curve.control_points(),
                    [&controls[..], &controls[..2]].concat()
                );
                assert_eq!(curve.knots(), (-2..=6).map(r).collect::<Vec<_>>());
                assert_eq!(curve.point_at_wrapped(&r(-1)).unwrap(), p(3, 0));
            } else {
                assert_eq!(curve.control_points(), controls);
                assert_eq!(
                    curve.knots(),
                    knots.iter().copied().map(r).collect::<Vec<_>>()
                );
            }
            assert_eq!(
                interrupt_owner::<PolynomialSplineData2, _>(0, None, || curve
                    .reversed_with_policy(&policy))
                .unwrap_err(),
                blocked(UncertaintyReason::StorageUnavailable)
                    .with_operation(CurveOperation2::Reversal)
            );
            let reversed = support::certified(curve.reversed_with_policy(&policy).unwrap());
            assert_eq!((reversed.start(), reversed.end()), (&end, &start));
            assert_eq!(reversed.point_at(&r(hi - 1)).unwrap(), p(3, 4));
        }
    }
}

/// Warm the operation, then count the reused integer differences
/// for this operation independently of the coordinate checks.
fn shifted<T>(count: u64, query: impl Fn() -> T) -> T {
    drop(query());
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        let answer = trace::with_recording(query);
        let events = trace::take_trace();
        assert_eq!(
            events.path_count("rational", "unit-shift", "published-integer"),
            count
        );
        assert_eq!(events.correlation_summary().approximation_events, 0);
        answer
    }
    #[cfg(not(feature = "dispatch-trace"))]
    {
        let _ = count;
        query()
    }
}

/// On [1,5] use u = (t − 1)/4. The quadratic has x = 8u and
/// y = 16u(1 − u). Its first derivative is (2, 4 − 8u) and its
/// second is (0, −2). Exercise both carriers on the same chart.
#[test]
fn translated_knot_arithmetic() {
    let points = vec![p(0, 0), p(4, 8), p(8, 0)];
    let knots = [1, 1, 1, 5, 5, 5].map(r);
    let polynomial = PolynomialSplineCurve2::try_new(2, points.clone(), knots.to_vec()).unwrap();
    let weighted = crate::NurbsCurve2::try_new(2, points, vec![r(1); 3], knots.to_vec()).unwrap();
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        crate::evaluate_under(policy, || {
            // One addition forms the reflection sum. Each of the three
            // unit knots then reflects to five.
            let reversed = shifted(4, || polynomial.reversed().unwrap());
            assert_eq!(reversed.knots(), knots);
            assert_eq!(reversed.control_points(), [p(8, 0), p(4, 8), p(0, 0)]);
            assert_eq!(reversed.point_at(&r(2)).unwrap(), p(6, 3));
            assert_eq!(reversed.reversed().unwrap(), polynomial);
            let t = r(3);
            for mid in [
                shifted(2, || polynomial.point_at(&t).unwrap()),
                shifted(2, || weighted.point_at(&t).unwrap()),
            ] {
                assert_eq!(mid, p(4, 4));
            }
            for (t, dy, count) in [(1, 4, 1), (3, 0, 3), (5, -4, 1)] {
                let t = r(t);
                for row in [
                    shifted(count, || polynomial.derivatives_at(&t, 2).unwrap()),
                    shifted(count, || weighted.derivatives_at(&t, 2).unwrap()),
                ] {
                    assert_eq!(row.len(), 2);
                    assert_eq!((row[0].dx(), row[0].dy()), (&r(2), &r(dy)));
                    assert_eq!((row[1].dx(), row[1].dy()), (&r(0), &r(-2)));
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// A degree-one periodic out-and-back chart closes at 1 and 5.
/// Parameter 9 reaches the seam two periods after the start. The two
/// one-sided velocities are opposite and have no automatic value.
#[test]
fn translated_periodic_seam() {
    use CurveParameterSide2::{Left, Right};
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        crate::evaluate_under(policy, || {
            let build = || {
                PolynomialSplineCurve2::try_new_periodic(
                    1,
                    vec![p(0, 0), p(2, 0)],
                    vec![r(1), r(3), r(5)],
                )
                .unwrap()
            };
            let curve = shifted(2, build);
            assert_eq!(curve.knots(), [-1, 1, 3, 5, 7].map(r));
            assert_eq!(curve.period(), Some(&r(4)));
            let t = r(9);
            assert_eq!(shifted(1, || curve.point_at_wrapped(&t).unwrap()), p(0, 0));
            for (side, dx) in [(Left, -1), (Right, 1)] {
                let tangent = curve.derivative_at_wrapped_side(&t, side).unwrap();
                assert_eq!((tangent.dx(), tangent.dy()), (&r(dx), &r(0)));
            }
            assert_eq!(
                curve.derivative_at_wrapped(&t).unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::PolynomialBSpline,
                    crate::UncertaintyReason::Boundary
                )
            );
            assert_eq!(curve.point_at_wrapped(&r(11)).unwrap(), p(2, 0));
            assert_eq!(curve.point_at_wrapped(&r(-2)).unwrap(), p(1, 0));
        })
        .certified()
        .unwrap();
    }
}
