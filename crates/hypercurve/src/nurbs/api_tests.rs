use crate::test_support as support;

use crate::Similarity2;
use crate::{
    Curve2, CurveContext, CurveError, CurveFamily2, CurveGeometry2, CurveOperation2,
    CurveParameterSide2, ExactCurveError, NurbsCurve2, Point2, Real, SplinePeriodicity2,
};

/// Embed an integer knot, coordinate or weight exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Construct a fixture ratio from integer parts with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Build a planar control point from two integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Construct the clamped two-span quadratic with weights 1, 2, 4 and 1.
fn quadratic_nurbs() -> NurbsCurve2 {
    NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
        vec![r(1), r(2), r(4), r(1)],
        vec![r(0), r(0), r(0), r(1), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value()
}

/// Construct a quadratic with a symbolically repeated half knot under the terminal policy and
/// return the disputed parameter.
fn terminal_nurbs() -> (NurbsCurve2, Real) {
    let half = q(1, 2);
    let symbolic_half = &half + support::terminally_unresolved_zero();
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 2), p(2, 0), p(3, -2), p(4, 0)],
        vec![Real::one(); 5],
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

/// Verify strict ordering blockers, terminal receipts and the original symbolic knots during
/// construction and reuse.
#[test]
fn nurbs_construction_obeys_terminal_policy_without_replacing_knots() {
    let undecidable_zero = support::terminally_unresolved_zero();
    let symbolic_end = r(1) + undecidable_zero.clone();
    let controls = vec![p(0, 0), p(2, 0)];
    let weights = vec![Real::one(), Real::one()];
    let knots = vec![r(0), r(0), symbolic_end.clone(), r(1)];

    assert!(matches!(
        NurbsCurve2::try_new_with_policy(
            1,
            controls.clone(),
            weights.clone(),
            knots.clone(),
            &CurveContext::STRICT,
        ),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Construction
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));

    let constructed = NurbsCurve2::try_new_with_policy(
        1,
        controls.clone(),
        weights.clone(),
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
    let evaluation_curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 2), p(2, 0), p(3, -2), p(4, 0)],
        vec![Real::one(); 5],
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
    assert!(
        decomposition
            .value
            .refined_knots()
            .iter()
            .any(|knot| knot == &symbolic_half)
    );

    let spans = evaluation_curve
        .bezier_decomposition(&CurveContext::APPROXIMATE_512)
        .expect("the retained decomposition must preserve approximate ownership");
    assert_eq!(
        spans.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(spans.value.spans().len(), 2);
    let native = evaluation_curve
        .native_subcurves_with_policy(&CurveContext::APPROXIMATE_512)
        .expect("native promotion must use the same terminal policy");
    assert_eq!(
        native.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(native.value.len(), 2);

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
    let derivative = evaluation_curve
        .derivative_at_side_with_policy(
            &symbolic_half,
            CurveParameterSide2::Left,
            &CurveContext::APPROXIMATE_512,
        )
        .expect("the terminal policy must evaluate the exact symbolic derivative");
    assert_eq!(
        derivative.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(derivative.value.dx(), &r(4));
    assert_eq!(derivative.value.dy(), &r(-8));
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
    assert_eq!(derivatives.value[0], derivative.value);

    let evaluation_top_level = Curve2::try_from(evaluation_curve.clone()).unwrap();
    let top_level_point = evaluation_top_level
        .point_at_with_policy(
            &symbolic_half.clone().into(),
            &CurveContext::APPROXIMATE_512,
        )
        .expect("Curve2 must preserve NURBS evaluation certainty");
    assert_eq!(
        top_level_point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(top_level_point.value, p(2, 0).into());
    assert!(matches!(
        evaluation_top_level.point_at_with_policy(&symbolic_half.clone().into(), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Evaluation
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));

    assert!(matches!(
        evaluation_curve.bezier_decomposition(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::BezierDecomposition
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
    assert!(matches!(
        evaluation_curve.native_subcurves_with_policy(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::NativeTopology
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));

    let top_level = Curve2::try_nurbs_with_policy(
        1,
        controls,
        weights,
        vec![r(0), r(0), symbolic_end, r(1)],
        &CurveContext::APPROXIMATE_512,
    )
    .expect("Curve2 must preserve construction certainty");
    assert_eq!(
        top_level.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
}

/// Check the two reconstructed knot domains and the receipt when deciding a symbolic split
/// requires the terminal.
#[test]
fn nurbs_subdivision_reconstruction_obeys_terminal_policy() {
    let curve = quadratic_nurbs();
    let undecidable_zero = support::terminally_unresolved_zero();
    let parameter = r(1) + undecidable_zero;

    let strict = curve
        .split_at_with_policy(parameter.clone(), &CurveContext::STRICT)
        .unwrap_err();
    assert!(
        matches!(
            &strict,
            ExactCurveError::Blocked(blocker)
                if blocker.operation() == CurveOperation2::Subdivision
                    && blocker.reason() == crate::UncertaintyReason::Ordering
        ),
        "{strict:?}"
    );

    let split = curve
        .split_at_with_policy(parameter.clone(), &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must resolve the symbolically equal knot");
    assert_eq!(
        split.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let (left, right) = split.into_value();
    assert_eq!(left.parameter_domain(), (&r(0), &parameter));
    assert_eq!(right.parameter_domain(), (&parameter, &r(2)));
    assert_eq!(left.end(), right.start());

    let subcurve = curve
        .subcurve_with_policy(r(0), parameter.clone(), &CurveContext::APPROXIMATE_512)
        .expect("terminal policy must propagate through reconstructed subcurves");
    assert_eq!(
        subcurve.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(subcurve.value.parameter_domain(), (&r(0), &parameter));

    let top_level = Curve2::try_from(curve.clone()).unwrap();
    let top_level_split = top_level
        .split_at_with_policy(parameter.clone().into(), &CurveContext::APPROXIMATE_512)
        .expect("Curve2 must propagate the selected policy into its NURBS carrier");
    assert_eq!(
        top_level_split.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(
        top_level_split
            .value
            .0
            .parameter_domain()
            .end()
            .scalar()
            .expect("native parameter")
            .eq(&parameter)
    );

    assert!(matches!(
        curve.split_at_with_policy(parameter, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Subdivision
                && blocker.reason() == crate::UncertaintyReason::Ordering
    ));
}

/// Exercise policy transitions and clone-shared evidence through insertion, inverse removal and
/// degree elevation.
#[test]
fn nurbs_exact_edits_isolate_terminal_policy_and_replay_retained_proofs() {
    let (curve, symbolic_half) = terminal_nurbs();
    let knot = q(3, 4);

    let strict_insertion = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap_err();
    assert!(matches!(
        strict_insertion,
        ExactCurveError::Blocked(blocker)
            if blocker.operation() == CurveOperation2::KnotInsertion
    ));
    let inserted = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must refine the exact symbolic carrier");
    assert_eq!(
        inserted.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(inserted.value.homogeneous_controls().len(), 6);
    assert!(
        inserted
            .value
            .knots()
            .iter()
            .any(|value| value == &symbolic_half)
    );
    let inserted_replay = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::APPROXIMATE_512)
        .expect("the retained terminal refinement must replay");
    assert_eq!(
        inserted_replay.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(std::ptr::eq(
        inserted.value.homogeneous_controls(),
        inserted_replay.value.homogeneous_controls()
    ));
    assert_eq!(
        curve
            .insert_knot_with_policy(knot.clone(), &CurveContext::STRICT)
            .unwrap_err(),
        strict_insertion
    );
    let approximate_first_knot = q(7, 8);
    let approximate_first = curve
        .insert_knot_with_policy(
            approximate_first_knot.clone(),
            &CurveContext::APPROXIMATE_512,
        )
        .expect("an approximate-first cache entry must preserve its strict blocker");
    assert_eq!(
        approximate_first.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        curve.insert_knot_with_policy(approximate_first_knot, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::KnotInsertion
    ));

    let strict_removal = inserted
        .value
        .remove_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap_err();
    let removed = inserted
        .value
        .remove_knot_with_policy(knot, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must certify inverse knot removal");
    assert_eq!(
        removed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let removed_curve = removed
        .value
        .as_ref()
        .expect("the inserted knot must remain exactly removable");
    assert_eq!(removed_curve.degree(), curve.degree());
    assert_eq!(removed_curve.knots(), curve.knots());
    assert_eq!(removed_curve.start(), curve.start());
    assert_eq!(removed_curve.end(), curve.end());
    assert_eq!(
        inserted
            .value
            .remove_knot_with_policy(q(3, 4), &CurveContext::STRICT)
            .unwrap_err(),
        strict_removal
    );

    let strict_spans = curve
        .degree_elevation(3, &CurveContext::STRICT)
        .unwrap_err();
    let spans = curve
        .degree_elevation(3, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must elevate every exact symbolic span");
    assert_eq!(
        spans.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let span_replay = curve
        .degree_elevation(3, &CurveContext::APPROXIMATE_512)
        .expect("the retained span elevation must replay");
    assert_eq!(
        span_replay.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(std::ptr::eq(
        spans.value.spans().as_ptr(),
        span_replay.value.spans().as_ptr()
    ));
    assert_eq!(
        curve
            .degree_elevation(3, &CurveContext::STRICT)
            .unwrap_err(),
        strict_spans
    );

    let strict_carrier = curve
        .elevated_to_degree_with_policy(3, &CurveContext::STRICT)
        .unwrap_err();
    let elevated = curve
        .elevated_to_degree_with_policy(3, &CurveContext::APPROXIMATE_512)
        .expect("the terminal policy must reconstruct the elevated carrier");
    assert_eq!(
        elevated.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(elevated.value.degree(), 3);
    let elevated_replay = curve
        .elevated_to_degree_with_policy(3, &CurveContext::APPROXIMATE_512)
        .expect("the retained elevated carrier must replay");
    assert_eq!(
        elevated_replay.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(std::ptr::eq(
        elevated.value.homogeneous_controls(),
        elevated_replay.value.homogeneous_controls()
    ));
    assert_eq!(
        curve
            .elevated_to_degree_with_policy(3, &CurveContext::STRICT)
            .unwrap_err(),
        strict_carrier
    );

    let reversed = curve
        .reversed_with_policy(&CurveContext::APPROXIMATE_512)
        .expect("reversal must validate exact reflected symbolic knots");
    assert_eq!(
        reversed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        curve.reversed_with_policy(&CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Reversal
    ));

    let transform = Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        r(2),
        r(3),
    )
    .unwrap();
    let transformed = Curve2::try_from(curve.clone())
        .unwrap()
        .transform_similarity_with_policy(&transform, &CurveContext::APPROXIMATE_512)
        .expect("Curve2 transformation must preserve the terminal policy");
    assert_eq!(
        transformed.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert!(matches!(
        Curve2::try_from(curve).unwrap().transform_similarity_with_policy(&transform, &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.operation() == CurveOperation2::Transformation
    ));
}

/// Check the unequal-weight midpoint, its derivative and the unchanged rational degree and source
/// chart after native promotion.
#[test]
fn linear_nurbs_evaluates_and_promotes_with_source_provenance() {
    let curve = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(4, 0)],
        vec![r(1), r(3)],
        vec![r(0), r(0), r(1), r(1)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let half = (r(1) / r(2)).unwrap();

    assert_eq!(curve.degree(), 1);
    assert_eq!(curve.parameter_domain(), (&r(0), &r(1)));
    assert_eq!(
        curve
            .point_at_with_policy(&half, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(3, 0)
    );
    let derivative = curve
        .derivative_at_with_policy(&half, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(derivative.dx(), &r(3));
    assert_eq!(derivative.dy(), &r(0));
    assert_eq!(
        curve
            .derivative_at_with_policy(&half, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        derivative
    );
    let decomposition = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(decomposition.spans().len(), 1);
    assert_eq!(decomposition.spans()[0].knot_interval(), (&r(0), &r(1)));
    let native = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let CurveGeometry2::RationalBezier(span) = &native[0] else {
        panic!("linear NURBS must keep its original rational degree");
    };
    assert_eq!(span.degree(), 1);

    let top_level = Curve2::try_from(curve).unwrap();
    let fragments = top_level
        .native_bezier_fragments_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(fragments.len(), 1);
    assert_eq!(fragments[0].parameter_range(), (&r(0), &r(1)));
}

/// Check the first derivative on `[2,6]` after rescaling from the local rational chart.
#[test]
fn nurbs_derivative_uses_authored_knot_parameter_and_shared_span_evaluators() {
    let curve = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(4, 8)],
        vec![r(1), r(1)],
        vec![r(2), r(2), r(6), r(6)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let clone = curve.clone();

    assert_eq!(curve.parameter_domain(), (&r(2), &r(6)));
    let derivative = curve
        .derivative_at_with_policy(&r(3), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(derivative.dx(), &r(1));
    assert_eq!(derivative.dy(), &r(2));
    assert_eq!(
        clone
            .derivative_at_with_policy(&r(5), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        derivative
    );
}

/// Verify three successive rational derivatives using exact coordinate ratios in the authored
/// knot parameter.
#[test]
fn nurbs_higher_derivatives_use_each_authored_parameter_chain_power() {
    let curve = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(4, 0)],
        vec![r(1), r(3)],
        vec![r(2), r(2), r(6), r(6)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let derivatives = curve
        .derivatives_at_with_policy(&r(4), 3, &CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(derivatives.len(), 3);
    assert_eq!(
        (derivatives[0].dx(), derivatives[0].dy()),
        (&q(3, 4), &r(0))
    );
    assert_eq!(
        (derivatives[1].dx(), derivatives[1].dy()),
        (&q(-3, 8), &r(0))
    );
    assert_eq!(
        (derivatives[2].dx(), derivatives[2].dy()),
        (&q(9, 32), &r(0))
    );
}

/// Require a boundary blocker at a right angle and recover each exact tangent with an explicit
/// side.
#[test]
fn nurbs_internal_corner_requires_explicit_derivative_side() {
    let curve = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(1, 0), p(1, 1)],
        vec![r(1), r(1), r(1)],
        vec![r(0), r(0), r(1), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let error = curve
        .derivative_at_with_policy(&r(1), &CurveContext::STRICT)
        .unwrap_err();
    assert!(matches!(
        error,
        ExactCurveError::Blocked(blocker)
            if blocker.reason() == crate::UncertaintyReason::Boundary
    ));
    let left = curve
        .derivative_at_side_with_policy(&r(1), CurveParameterSide2::Left, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let right = curve
        .derivative_at_side_with_policy(&r(1), CurveParameterSide2::Right, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!((left.dx(), left.dy()), (&r(1), &r(0)));
    assert_eq!((right.dx(), right.dy()), (&r(0), &r(1)));

    let top_level = Curve2::try_from(curve).unwrap();
    assert!(
        top_level
            .derivative_at_with_policy(&r(1).into(), &CurveContext::STRICT)
            .is_err()
    );
    assert_eq!(
        top_level
            .derivative_at_side_with_policy(
                &r(1).into(),
                CurveParameterSide2::Right,
                &CurveContext::STRICT
            )
            .unwrap()
            .into_value(),
        crate::CurveVector2::from(right)
    );
}

/// Check positions (2,0) and (10,0) on the two sides of a jump and preserve both when splitting.
#[test]
fn discontinuous_nurbs_knot_requires_explicit_point_side() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 1), p(2, 0), p(10, 0), p(11, 1), p(12, 0)],
        vec![r(1); 6],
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
            .point_at_side_with_policy(&r(1), CurveParameterSide2::Left, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(2, 0)
    );
    assert_eq!(
        curve
            .point_at_side_with_policy(&r(1), CurveParameterSide2::Right, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(10, 0)
    );

    let (left, right) = curve
        .split_at_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.parameter_domain(), (&r(0), &r(1)));
    assert_eq!(right.parameter_domain(), (&r(1), &r(2)));
    assert_eq!(left.end(), &p(2, 0));
    assert_eq!(right.start(), &p(10, 0));

    let top_level = Curve2::try_from(curve).unwrap();
    assert_eq!(
        top_level
            .point_at_side_with_policy(
                &r(1).into(),
                CurveParameterSide2::Right,
                &CurveContext::STRICT
            )
            .unwrap()
            .into_value(),
        p(10, 0).into()
    );
}

/// Refine to Bézier multiplicity, compare values with the source and verify a further insertion
/// reuses the saturated net.
#[test]
fn nurbs_knot_insertion_preserves_exact_image_source_and_full_multiplicity_cache() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        vec![r(1), r(2), r(1)],
        vec![r(0), r(0), r(0), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let samples = [r(0), (r(1) / r(2)).unwrap(), r(1), r(2)];
    let expected = samples
        .iter()
        .map(|parameter| {
            curve
                .point_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap()
                .into_value()
        })
        .collect::<Vec<_>>();

    let once = curve
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let twice = once
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(
        once.homogeneous_controls().len(),
        curve.homogeneous_controls().len() + 1
    );
    assert_eq!(
        twice.homogeneous_controls().len(),
        curve.homogeneous_controls().len() + 2
    );
    assert_eq!(
        twice.knots().iter().filter(|knot| **knot == r(1)).count(),
        2
    );
    assert_eq!(
        samples
            .iter()
            .map(|parameter| twice
                .point_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap()
                .into_value())
            .collect::<Vec<_>>(),
        expected
    );

    let cached = twice
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let no_op = twice
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert!(std::ptr::eq(
        cached,
        no_op
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
    ));
    assert_eq!(no_op, twice);
}

/// Compare sequential insertion with the batch result and require a repeated batch to share its
/// control net.
#[test]
fn nurbs_batch_knot_refinement_projects_once_and_reuses_clone_shared_result() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        vec![r(1), r(2), r(1)],
        vec![r(0), r(0), r(0), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let clone = curve.clone();
    let request = vec![r(1), r(1)];

    let batch = curve
        .insert_knots_with_policy(request.clone(), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let sequential = curve
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value()
        .insert_knot_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(batch, sequential);
    for parameter in [r(0), q(1, 2), r(1), q(3, 2), r(2)] {
        assert_eq!(
            batch.point_at_with_policy(&parameter, &CurveContext::STRICT),
            curve.point_at_with_policy(&parameter, &CurveContext::STRICT)
        );
    }

    let retained = batch
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let replay = clone
        .insert_knots_with_policy(request, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert!(std::ptr::eq(
        retained,
        replay
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
    ));
}

/// Repeat a failing batch and check its attributed error and the unchanged source net.
#[test]
fn nurbs_batch_knot_refinement_retains_contextual_failure_without_mutating_source() {
    let curve = quadratic_nurbs();
    let source_control_count = curve.homogeneous_controls().len();
    let request = vec![r(1), r(3)];

    let first = curve
        .insert_knots_with_policy(request.clone(), &CurveContext::STRICT)
        .unwrap_err();
    assert_eq!(first.operation(), CurveOperation2::KnotInsertion);
    assert_eq!(first.family(), Some(CurveFamily2::Nurbs));
    assert_eq!(
        curve
            .insert_knots_with_policy(request, &CurveContext::STRICT)
            .unwrap_err(),
        first
    );
    assert_eq!(curve.homogeneous_controls().len(), source_control_count);
    assert_eq!(
        curve.homogeneous_controls(),
        [(0, 0, 1), (4, 8, 2), (16, 16, 4), (6, 0, 1)]
            .map(|(x, y, w)| crate::HomogeneousControl2::new(r(x), r(y), r(w)))
    );
    assert_eq!(curve.knots(), [0, 0, 0, 1, 2, 2, 2].map(r));
}

/// Recover the original knots, weights and homogeneous controls, then check reuse of the
/// successful removal.
#[test]
fn nurbs_knot_removal_exactly_inverts_insertion_and_reuses_clone_shared_proof() {
    let curve = NurbsCurve2::try_new_with_policy(
        3,
        vec![p(0, 0), p(1, 4), p(4, 3), p(6, 0)],
        vec![r(1), r(2), r(5), r(3)],
        vec![r(0), r(0), r(0), r(0), r(2), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let knot = q(3, 4);
    let refined = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let clone = refined.clone();

    let removed = refined
        .remove_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap()
        .into_value()
        .unwrap();
    assert_eq!(removed.degree(), curve.degree());
    assert_eq!(removed.knots(), curve.knots());
    assert_eq!(removed.homogeneous_controls(), curve.homogeneous_controls());
    assert!(removed.weights().eq(curve.weights()));
    for parameter in [r(0), q(1, 4), q(3, 4), q(3, 2), r(2)] {
        assert_eq!(
            removed.point_at_with_policy(&parameter, &CurveContext::STRICT),
            curve.point_at_with_policy(&parameter, &CurveContext::STRICT)
        );
    }

    let retained = removed
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let replay = clone
        .remove_knot_with_policy(knot, &CurveContext::STRICT)
        .unwrap()
        .into_value()
        .unwrap();
    assert!(std::ptr::eq(
        retained,
        replay
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
    ));
}

/// Distinguish a valid but unsuccessful removal from an invalid exterior knot request.
#[test]
fn nurbs_knot_removal_retains_exact_negative_result_and_contextual_domain_errors() {
    let curve = quadratic_nurbs();
    let clone = curve.clone();
    assert!(
        curve
            .remove_knot_with_policy(r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
            .is_none()
    );
    assert!(
        clone
            .remove_knot_with_policy(r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
            .is_none()
    );

    for knot in [r(-1), r(0), r(2), r(3)] {
        let error = curve
            .remove_knot_with_policy(knot, &CurveContext::STRICT)
            .unwrap_err();
        assert_eq!(error.operation(), CurveOperation2::KnotRemoval);
        assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
        assert!(matches!(
            error,
            ExactCurveError::Invalid {
                cause: CurveError::InvalidCurveParameter,
                ..
            }
        ));
    }
}

/// Remove an inserted knot and compare the period, seam and five wrapped evaluations with the
/// source.
#[test]
fn periodic_nurbs_knot_removal_preserves_period_and_wrapped_image() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(3, 0), p(4, 2), p(2, 5), p(-1, 2)],
        vec![r(1), r(2), r(5), r(3), r(4)],
        vec![r(0), r(1), r(1), r(3), r(5), r(8)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let knot = q(5, 2);
    let refined = curve
        .insert_knot_with_policy(knot.clone(), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let removed = refined
        .remove_knot_with_policy(knot, &CurveContext::STRICT)
        .unwrap()
        .into_value()
        .unwrap();

    assert_eq!(removed.period(), curve.period());
    assert_eq!(removed.start(), removed.end());
    for parameter in [r(-3), r(0), q(5, 2), r(7), r(13)] {
        assert_eq!(
            removed.point_at_wrapped_with_policy(&parameter, &CurveContext::STRICT),
            curve.point_at_wrapped_with_policy(&parameter, &CurveContext::STRICT)
        );
    }
}

/// Two continuous spans share one endpoint control. A full interior knot
/// keeps both controls, even at the last addressable vector length.
#[test]
fn nurbs_degree_elevation_storage_accounts_for_knot_discontinuities() {
    let max = (isize::MAX as usize) / size_of::<crate::HomogeneousControl2>();
    let discontinuous = NurbsCurve2::try_new(
        1,
        vec![p(0, 0), p(1, 0), p(3, 0), p(4, 0)],
        vec![r(1); 4],
        vec![r(0), r(0), r(1), r(1), r(2), r(2)],
    )
    .unwrap();
    for (curve, extra) in [(quadratic_nurbs(), 1), (discontinuous, 2)] {
        // Check dimensions alone so the largest admissible net is never allocated.
        let last = (max - extra) / 2;
        assert_eq!(
            curve.check_elevated_net_capacity(last, &CurveContext::STRICT),
            Ok(())
        );
        assert!(
            matches!(curve.check_elevated_net_capacity(last + 1, &CurveContext::STRICT),
            Err(ExactCurveError::Blocked(b)) if b.reason() == crate::UncertaintyReason::StorageUnavailable)
        );
    }
}

/// A span can fit on its own while the assembled two-span net exceeds the
/// platform's vector length. Both policies must preserve the source for retry.
#[test]
fn nurbs_degree_elevation_checks_assembled_storage_before_elevating_spans() {
    let max_controls = (isize::MAX as usize) / size_of::<crate::HomogeneousControl2>();
    let curve = quadratic_nurbs();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for target in [usize::MAX, max_controls / 2 + 1] {
            let error = curve
                .elevated_to_degree_with_policy(target, &policy)
                .unwrap_err();
            assert_eq!(error.operation(), CurveOperation2::DegreeElevation);
            assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
            assert!(matches!(error, ExactCurveError::Blocked(b)
                if b.reason() == crate::UncertaintyReason::StorageUnavailable));
        }
        let elevated = curve
            .elevated_to_degree_with_policy(3, &policy)
            .unwrap()
            .into_value();
        assert_eq!(elevated.degree(), 3);
        for knot in [r(0), r(1), r(2)] {
            assert_eq!(
                elevated.point_at(&knot).unwrap(),
                curve.point_at(&knot).unwrap()
            );
        }
    }
}

/// Elevate both quadratic spans to degree four and compare each local curve, original interval
/// and cached extraction.
#[test]
fn nurbs_degree_elevation_retains_exact_span_image_intervals_and_source() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 3), p(3, 3), p(4, 0)],
        vec![r(1), r(2), r(3), r(4)],
        vec![r(0), r(0), r(0), r(1), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let clone = curve.clone();

    let elevation = curve
        .degree_elevation(4, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(elevation.source_degree(), 2);
    assert_eq!(elevation.target_degree(), 4);
    assert_eq!(elevation.spans().len(), 2);
    for span in elevation.spans() {
        assert_eq!(span.curve().degree(), 4);
        let (start, end) = span.parameter_interval();
        for local in [r(0), q(1, 2), r(1)] {
            let source_parameter = start + &local * (end - start);
            assert_eq!(
                span.curve()
                    .point_at_with_policy(&local, &CurveContext::STRICT)
                    .unwrap(),
                curve
                    .point_at_side_with_policy(
                        &source_parameter,
                        if local == r(0) {
                            CurveParameterSide2::Right
                        } else {
                            CurveParameterSide2::Left
                        },
                        &CurveContext::STRICT,
                    )
                    .unwrap()
                    .into_value()
            );
        }
    }
    let replay = clone
        .degree_elevation(4, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert!(std::ptr::eq(
        elevation.spans().as_ptr(),
        replay.spans().as_ptr()
    ));
}

/// Verify the reconstructed degree-four NURBS has the source domain, continuity multiplicities
/// and evaluated image.
#[test]
fn nurbs_elevated_carrier_preserves_image_source_and_source_continuity() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 3), p(3, 3), p(4, 0)],
        vec![r(1), r(2), r(3), r(4)],
        vec![r(0), r(0), r(0), r(1), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let clone = curve.clone();

    let elevated = curve
        .elevated_to_degree_with_policy(4, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(elevated.degree(), 4);
    assert_eq!(elevated.parameter_domain(), curve.parameter_domain());
    assert_eq!(
        elevated
            .knots()
            .iter()
            .filter(|knot| **knot == r(1))
            .count(),
        3
    );
    for parameter in [r(0), q(1, 4), q(3, 4), r(1), q(3, 2), r(2)] {
        assert_eq!(
            elevated.point_at_with_policy(&parameter, &CurveContext::STRICT),
            curve.point_at_with_policy(&parameter, &CurveContext::STRICT)
        );
    }
    for parameter in [q(1, 2), r(1), q(3, 2)] {
        assert_eq!(
            elevated.derivative_at_with_policy(&parameter, &CurveContext::STRICT),
            curve.derivative_at_with_policy(&parameter, &CurveContext::STRICT)
        );
    }

    let retained = elevated
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let replay = clone
        .elevated_to_degree_with_policy(4, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert!(std::ptr::eq(
        retained,
        replay
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
    ));
}

/// Keep the full-multiplicity jump after elevation and check both positions and the automatic
/// blocker.
#[test]
fn nurbs_elevated_carrier_preserves_discontinuous_knot_sides() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 1), p(2, 0), p(10, 0), p(11, 1), p(12, 0)],
        vec![r(1); 6],
        vec![r(0), r(0), r(0), r(1), r(1), r(1), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let elevated = curve
        .elevated_to_degree_with_policy(4, &CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(elevated.degree(), 4);
    assert_eq!(
        elevated
            .knots()
            .iter()
            .filter(|knot| **knot == r(1))
            .count(),
        5
    );
    assert_eq!(
        elevated.point_at_side_with_policy(&r(1), CurveParameterSide2::Left, &CurveContext::STRICT),
        curve.point_at_side_with_policy(&r(1), CurveParameterSide2::Left, &CurveContext::STRICT)
    );
    assert_eq!(
        elevated.point_at_side_with_policy(
            &r(1),
            CurveParameterSide2::Right,
            &CurveContext::STRICT
        ),
        curve.point_at_side_with_policy(&r(1), CurveParameterSide2::Right, &CurveContext::STRICT)
    );
    assert!(matches!(
        elevated.point_at_with_policy(&r(1), &CurveContext::STRICT),
        Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == crate::UncertaintyReason::Boundary
    ));
}

/// Compare wrapped points and first derivatives across the seam before and after degree
/// elevation.
#[test]
fn periodic_nurbs_elevated_carrier_preserves_wrapped_points_and_derivatives() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        vec![r(1), r(2), r(3), r(4)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let elevated = curve
        .elevated_to_degree_with_policy(3, &CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(elevated.degree(), 3);
    assert_eq!(elevated.period(), curve.period());
    assert_eq!(elevated.start(), elevated.end());
    for parameter in [r(-3), q(1, 2), q(7, 2), r(4), q(17, 2)] {
        assert_eq!(
            elevated.point_at_wrapped_with_policy(&parameter, &CurveContext::STRICT),
            curve.point_at_wrapped_with_policy(&parameter, &CurveContext::STRICT)
        );
        assert_eq!(
            elevated.derivative_at_wrapped_with_policy(&parameter, &CurveContext::STRICT),
            curve.derivative_at_wrapped_with_policy(&parameter, &CurveContext::STRICT)
        );
    }
}

/// Preserve the pole at one half and the zero interior weight introduced by elevating the
/// mixed-sign line.
#[test]
fn nurbs_degree_elevation_retains_homogeneous_spans_and_actual_poles() {
    let curve = quadratic_nurbs();
    let invalid = curve
        .degree_elevation(1, &CurveContext::STRICT)
        .unwrap_err();
    assert_eq!(invalid.operation(), CurveOperation2::DegreeElevation);
    assert_eq!(invalid.family(), Some(CurveFamily2::Nurbs));

    let singular = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(2, 0)],
        vec![r(1), r(-1)],
        vec![r(0), r(0), r(1), r(1)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let elevated = singular
        .degree_elevation(2, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(elevated.spans().len(), 1);
    let span = elevated.spans()[0].curve();
    assert_eq!(span.degree(), 2);
    assert!(span.affine_control_points().unwrap().is_none());
    assert!(span.weights().eq(&[r(1), r(0), r(-1)]));
    assert!(
        span.point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .is_err()
    );
    assert!(span.certified_bounds().is_err());
}

/// Require the NURBS family and knot-insertion operation on an exterior request.
#[test]
fn out_of_domain_nurbs_knot_insertion_has_contextual_error() {
    let curve = quadratic_nurbs();
    let error = curve
        .insert_knot_with_policy(r(3), &CurveContext::STRICT)
        .unwrap_err();

    assert_eq!(error.operation(), CurveOperation2::KnotInsertion);
    assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
}

/// Compare the split domains, common endpoint and trimmed values against the original
/// parameterization.
#[test]
fn nurbs_split_and_subcurve_preserve_authored_parameters_and_exact_image() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 0)],
        vec![r(1), r(2), r(1)],
        vec![r(0), r(0), r(0), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let (left, right) = curve
        .split_at_with_policy(r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.parameter_domain(), (&r(0), &r(1)));
    assert_eq!(right.parameter_domain(), (&r(1), &r(2)));
    assert_eq!(left.end(), right.start());
    assert_eq!(
        left.end(),
        &curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        left.point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        right
            .point_at_with_policy(&q(3, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&q(3, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );

    let middle = curve
        .subcurve_with_policy(q(1, 2), q(3, 2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(middle.parameter_domain(), (&q(1, 2), &q(3, 2)));
    assert_eq!(
        middle.start(),
        &curve
            .point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        middle.end(),
        &curve
            .point_at_with_policy(&q(3, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        middle
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// Check swapped endpoints, reflected parameters and derivative sign under reversal.
#[test]
fn nurbs_reversal_preserves_domain_source_and_exact_parameter_mapping() {
    let curve = quadratic_nurbs();
    let reversed = curve
        .reversed_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(reversed.parameter_domain(), curve.parameter_domain());
    assert_eq!(reversed.start(), curve.end());
    assert_eq!(reversed.end(), curve.start());
    assert_eq!(
        reversed
            .point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&q(3, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    let forward_derivative = curve
        .derivative_at_with_policy(&q(3, 2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    let reverse_derivative = reversed
        .derivative_at_with_policy(&q(1, 2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(reverse_derivative.dx(), &(-forward_derivative.dx()));
    assert_eq!(reverse_derivative.dy(), &(-forward_derivative.dy()));
    assert_eq!(
        reversed
            .reversed_with_policy(&CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
    );
}

/// Require out-of-domain splits and invalid trims to identify NURBS subdivision.
#[test]
fn invalid_nurbs_split_and_trim_ranges_evidence_subdivision_context() {
    let curve = quadratic_nurbs();
    for error in [
        curve
            .split_at_with_policy(r(0), &CurveContext::STRICT)
            .unwrap_err(),
        curve
            .subcurve_with_policy(r(1), r(1), &CurveContext::STRICT)
            .unwrap_err(),
        curve
            .subcurve_with_policy(r(-1), r(1), &CurveContext::STRICT)
            .unwrap_err(),
    ] {
        assert_eq!(error.operation(), CurveOperation2::Subdivision);
        assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
    }
}

/// Inspect the authored degree, finite endpoints, control count and weights of the retained
/// quadratic.
#[test]
fn top_level_nurbs_retains_source_and_exact_geometry_under_explicit_policy() {
    let curve = quadratic_nurbs();

    assert_eq!(curve.degree(), 2);
    assert_eq!(curve.start(), &p(0, 0));
    assert_eq!(curve.end(), &p(6, 0));
    assert_eq!(curve.homogeneous_controls().len(), 4);
    assert!(curve.weights().eq(&[r(1), r(2), r(4), r(1)]));
}

/// Require pointer-identical extraction from clones, with two spans and one effective insertion.
#[test]
fn nurbs_clones_share_one_retained_bezier_decomposition() {
    let curve = quadratic_nurbs();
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
    assert_eq!(first.inserted_knot_count(), 1);
}

/// Check both returned native representations and their corresponding retained source intervals.
#[test]
fn native_nurbs_spans_are_cached_and_borrowed() {
    let curve = quadratic_nurbs();

    let first = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let second = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();

    assert_eq!(first, second);
    assert_eq!(first.len(), 2);
    assert!(
        first
            .iter()
            .all(|span| matches!(span, CurveGeometry2::RationalQuadraticBezier(_)))
    );

    let retained = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(retained.spans().len(), 2);
    assert_eq!(retained.spans()[0].knot_interval(), (&r(0), &r(1)));
    assert_eq!(retained.spans()[1].knot_interval(), (&r(1), &r(2)));
}

/// Require the interior knot to evaluate to (10/3,4) and check reuse of the extracted charts.
#[test]
fn nurbs_evaluation_reuses_decomposition_and_preserves_exact_coordinates() {
    let curve = quadratic_nurbs();

    assert_eq!(
        curve
            .point_at_with_policy(&r(0), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(0, 0)
    );
    let join = curve
        .point_at_with_policy(&r(1), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(join.x(), &r!(10 / 3));
    assert_eq!(join.y(), &r(4));
    assert_eq!(
        curve
            .point_at_with_policy(&r(2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(6, 0)
    );
    assert_eq!(
        curve
            .point_at_with_policy(&r(1), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        join
    );
}

/// Require an exterior knot parameter to report the NURBS family and evaluation operation.
#[test]
fn out_of_domain_nurbs_evaluation_has_contextual_error() {
    let curve = quadratic_nurbs();

    let error = curve
        .point_at_with_policy(&r(3), &CurveContext::STRICT)
        .unwrap_err();

    assert_eq!(error.operation(), CurveOperation2::Evaluation);
    assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: crate::CurveError::InvalidCurveParameter,
            ..
        }
    ));
}

/// Check that both unequal-weight cubic spans stay rational and retain their source intervals.
#[test]
fn unequal_weight_cubic_nurbs_promotes_once_with_provenance() {
    let curve = NurbsCurve2::try_new_with_policy(
        3,
        vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
        vec![r(1), r(2), r(4), r(8), r(16)],
        vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let first = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    let second = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(first, second);
    assert_eq!(first.len(), 2);
    assert!(
        first
            .iter()
            .all(|span| matches!(span, CurveGeometry2::RationalBezier(_)))
    );

    let spans = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(spans.len(), 2);
    let source = Curve2::try_from(curve).unwrap();
    let fragments = support::certified(
        source
            .native_bezier_fragments_with_policy(&CurveContext::STRICT)
            .unwrap(),
    );
    assert_eq!(fragments.len(), 2);
    for (index, (start, end)) in [(0, 1), (1, 2)].into_iter().enumerate() {
        assert_eq!(fragments[index].curve(), spans[index]);
        assert_eq!(fragments[index].parameter_range(), (&r(start), &r(end)));
    }
    assert!(std::ptr::eq(
        fragments,
        source.native_bezier_fragments().unwrap()
    ));
}

/// Evaluate the higher-degree rational span and check both children meet at (2,2) after splitting
/// at one half.
#[test]
fn higher_degree_nurbs_promotes_evaluates_and_splits_exactly() {
    let curve = NurbsCurve2::try_new_with_policy(
        4,
        vec![p(0, 0), p(1, 4), p(2, 0), p(3, 4), p(4, 0)],
        vec![r(1); 5],
        [vec![r(0); 5], vec![r(1); 5]].concat(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert_eq!(curve.degree(), 4);
    assert_eq!(
        curve
            .point_at_with_policy(&q(1, 2), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(2, 2)
    );
    let decomposition = curve
        .bezier_decomposition(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(decomposition.spans().len(), 1);
    assert_eq!(decomposition.spans()[0].curve().degree(), 4);
    let native = curve
        .native_subcurves_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert!(matches!(native[0], CurveGeometry2::RationalBezier(_)));

    let (left, right) = curve
        .split_at_with_policy(q(1, 2), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.end(), &p(2, 2));
    assert_eq!(right.start(), &p(2, 2));
}

/// Compare evaluated active endpoints and exact parameter values through edits on the unclamped
/// curve.
#[test]
fn unclamped_nurbs_retains_active_endpoints_and_exact_editing() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
        vec![r(1); 4],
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
            .point_at_with_policy(&r(3), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(3, 4)
    );

    let inserted = curve
        .insert_knot_with_policy(r(3), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(inserted.start(), curve.start());
    assert_eq!(inserted.end(), curve.end());
    assert_eq!(
        inserted
            .point_at_with_policy(&r(3), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(3, 4)
    );

    let (left, right) = curve
        .split_at_with_policy(r(3), &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(left.parameter_domain(), (&r(2), &r(3)));
    assert_eq!(right.parameter_domain(), (&r(3), &r(4)));
    assert_eq!(left.start(), curve.start());
    assert_eq!(left.end(), &p(3, 4));
    assert_eq!(right.start(), &p(3, 4));
    assert_eq!(right.end(), curve.end());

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

/// Check the finite endpoints of the weighted unclamped net and nonzero refined control weights.
#[test]
fn unclamped_weighted_nurbs_projects_homogeneous_endpoint_evidence() {
    let curve = NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
        vec![r(1), r(2), r(3), r(4)],
        (0..=6).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert_eq!(curve.start(), &Point2::new(q(4, 3), q(8, 3)));
    assert_eq!(curve.end(), &Point2::new(q(36, 7), q(12, 7)));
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
    assert!(
        curve
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
            .refined_homogeneous_controls()
            .iter()
            .all(|control| control.weight().zero_status() == hyperreal::ZeroKnowledge::NonZero)
    );
}

/// Require invalid source data to retain the NURBS construction context and underlying cause.
#[test]
fn invalid_nurbs_construction_returns_contextual_error() {
    let error = NurbsCurve2::try_new_with_policy(
        1,
        vec![p(0, 0), p(1, 1)],
        vec![r(1), r(1)],
        vec![r(0), r(0), r(1)],
        &CurveContext::STRICT,
    )
    .unwrap_err();

    assert_eq!(error.operation(), CurveOperation2::Construction);
    assert_eq!(error.family(), Some(CurveFamily2::Nurbs));
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: crate::CurveError::InvalidBSpline,
            ..
        }
    ));
}

/// Check finite seam closure and compare wrapped points and derivatives with canonical-chart
/// evaluation.
#[test]
fn periodic_nurbs_wraps_exact_points_derivatives_and_retains_source() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        vec![r(1), r(1), r(1), r(1)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    assert_eq!(curve.period(), Some(&r(4)));
    assert!(matches!(
        curve.periodicity(),
        SplinePeriodicity2::Periodic { .. }
    ));
    assert_eq!(curve.parameter_domain(), (&r(0), &r(4)));
    assert_eq!(curve.homogeneous_controls().len(), 6);
    assert_eq!(curve.knots().len(), 9);
    assert_eq!(curve.start(), curve.end());
    assert_eq!(
        curve
            .point_at_with_policy(&r(0), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(1, 0)
    );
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
            .point_at_wrapped_with_policy(&r(9), &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        p(2, 1)
    );
    assert_eq!(
        curve
            .derivatives_at_wrapped_with_policy(&q(11, 2), 3, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .derivatives_at_with_policy(&q(3, 2), 3, &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        curve
            .derivatives_at_wrapped_with_policy(&r(4), 1, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .derivatives_at_with_policy(&r(0), 1, &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
}

/// Compare strict refusal and qualified seam evaluation through the direct and Curve2 APIs.
#[test]
fn periodic_nurbs_wrapping_obeys_terminal_policy() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        vec![r(1), r(2), r(3), r(4)],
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
        .expect("the terminal policy must resolve an undecidable NURBS seam");
    assert_eq!(
        point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(point.value, curve.start().clone());

    let derivatives = curve
        .derivatives_at_wrapped_side_with_policy(
            &wrapped_seam,
            2,
            CurveParameterSide2::Right,
            &CurveContext::APPROXIMATE_512,
        )
        .expect("wrapped NURBS derivatives must share the terminal policy");
    assert_eq!(
        derivatives.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        derivatives.value,
        curve
            .derivatives_at_side_with_policy(
                &r(0),
                2,
                CurveParameterSide2::Right,
                &CurveContext::STRICT,
            )
            .unwrap()
            .into_value()
    );

    let top_level = Curve2::try_from(curve).unwrap();
    let top_level_point = top_level
        .point_at_wrapped_with_policy(&wrapped_seam, &CurveContext::APPROXIMATE_512)
        .expect("Curve2 must preserve wrapped NURBS certainty");
    assert_eq!(
        top_level_point.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        top_level_point.value,
        (top_level.start().clone())
            .coordinates()
            .expect("native endpoint")
            .clone()
    );
}

/// Check periodicity through whole-curve edits and finite endpoints after splitting, trimming and
/// clamping.
#[test]
fn periodic_nurbs_editing_preserves_period_only_for_whole_curve_operations() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
        vec![r(1), r(2), r(3), r(4)],
        (0..=4).map(r).collect(),
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();

    let inserted = curve
        .insert_knots_with_policy(vec![q(1, 2), q(3, 2)], &CurveContext::STRICT)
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

    let elevated = curve
        .degree_elevation(3, &CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(elevated.source_degree(), 2);
    assert_eq!(elevated.target_degree(), 3);
    assert_eq!(
        elevated.spans().first().unwrap().parameter_interval().0,
        &r(0)
    );
    assert_eq!(
        elevated.spans().last().unwrap().parameter_interval().1,
        &r(4)
    );
    assert_eq!(
        elevated
            .spans()
            .first()
            .unwrap()
            .curve()
            .point_at_with_policy(&Real::zero(), &CurveContext::STRICT)
            .unwrap(),
        curve.start().clone()
    );
    assert_eq!(
        elevated
            .spans()
            .last()
            .unwrap()
            .curve()
            .point_at_with_policy(&Real::one(), &CurveContext::STRICT)
            .unwrap(),
        curve.end().clone()
    );

    let reversed = curve
        .reversed_with_policy(&CurveContext::STRICT)
        .unwrap()
        .into_value();
    assert_eq!(reversed.period(), curve.period());
    assert_eq!(reversed.start(), reversed.end());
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
    assert_ne!(left.start(), left.end());
    assert_ne!(right.start(), right.end());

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

/// Check periodic evaluation with a nonuniform knot sequence, repeated interior knots and
/// nonconstant weights.
#[test]
fn nonuniform_weighted_periodic_nurbs_supports_repeated_interior_knots() {
    let curve = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(3, 0), p(4, 2), p(2, 5), p(-1, 2)],
        vec![r(1), r(2), r(5), r(3), r(4)],
        vec![r(0), r(1), r(1), r(3), r(5), r(8)],
        &CurveContext::STRICT,
    )
    .unwrap()
    .into_value();
    let parameter = q(5, 2);
    let shifted = q(21, 2);

    assert_eq!(curve.period(), Some(&r(8)));
    assert_eq!(curve.start(), curve.end());
    assert_eq!(
        curve
            .point_at_wrapped_with_policy(&shifted, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .point_at_with_policy(&parameter, &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert_eq!(
        curve
            .derivative_at_wrapped_with_policy(&shifted, &CurveContext::STRICT)
            .unwrap()
            .into_value(),
        curve
            .derivative_at_with_policy(&parameter, &CurveContext::STRICT)
            .unwrap()
            .into_value()
    );
    assert!(
        curve
            .bezier_decomposition(&CurveContext::STRICT)
            .unwrap()
            .into_value()
            .spans()
            .len()
            >= 4
    );
}

/// Distinguish malformed periodic construction from requesting a wrapped point on an open NURBS.
#[test]
fn periodic_nurbs_rejects_invalid_layout_and_nonperiodic_wrapping() {
    let invalid = NurbsCurve2::try_new_periodic_with_policy(
        2,
        vec![p(0, 0), p(1, 0), p(1, 1)],
        vec![r(1), r(1)],
        (0..=3).map(r).collect(),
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

    let open = quadratic_nurbs();
    let error = open
        .point_at_wrapped_with_policy(&r(3), &CurveContext::STRICT)
        .unwrap_err();
    assert_eq!(error.operation(), CurveOperation2::Evaluation);
    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: CurveError::CurveIsNotPeriodic,
            ..
        }
    ));
}

/// Build the finite mixed-weight fixture used to exercise homogeneous edits through zero
/// intermediate weights.
fn finite_mixed_weight_nurbs(policy: &CurveContext) -> NurbsCurve2 {
    NurbsCurve2::try_new_with_policy(
        2,
        vec![p(0, 0), p(1, 1), p(2, 0)],
        vec![r(1), q(-1, 2), r(1)],
        vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        policy,
    )
    .unwrap()
    .into_value()
}

/// Consume the elevated homogeneous net in subsequent edits and compare the represented parameter
/// values.
#[test]
fn homogeneous_nurbs_elevation_remains_recomposable_and_refinable() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = finite_mixed_weight_nurbs(&policy);
        let elevated = source.elevated_to_degree_with_policy(3, &policy).unwrap();
        assert_eq!(elevated.certainty, crate::CurveCertainty::Certified);
        let elevated = elevated.into_value();
        assert_eq!(elevated.degree(), 3);
        assert!(elevated.weights().eq(&[r(1), r(0), r(0), r(1)]));
        let inserted = elevated
            .insert_knot_with_policy(q(2, 3), &policy)
            .unwrap()
            .into_value();
        let removed = inserted
            .remove_knot_with_policy(q(2, 3), &policy)
            .unwrap()
            .into_value()
            .expect("an inserted exact knot must remain removable");
        for curve in [&elevated, &inserted, &removed] {
            assert_eq!(curve.parameter_domain(), source.parameter_domain());
            for parameter in [r(0), q(1, 4), q(1, 2), q(2, 3), r(1)] {
                assert_eq!(
                    curve
                        .point_at_with_policy(&parameter, &policy)
                        .unwrap()
                        .into_value(),
                    source
                        .point_at_with_policy(&parameter, &policy)
                        .unwrap()
                        .into_value()
                );
            }
        }
    }
}

/// Check that an inserted zero-weight control stays homogeneous and the refined curve remains
/// evaluable.
#[test]
fn homogeneous_nurbs_knot_insertion_retains_infinite_controls() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = finite_mixed_weight_nurbs(&policy);
        // Boehm insertion creates a zero intermediate weight while the
        // denominator 1-3t+3t^2 remains strictly positive on the whole span.
        let inserted = source
            .insert_knot_with_policy(q(2, 3), &policy)
            .unwrap()
            .into_value();
        assert!(inserted.weights().any(|w| w == &r(0)));
        let (left, right) = inserted
            .split_at_with_policy(q(2, 3), &policy)
            .unwrap()
            .into_value();
        assert_eq!(left.end(), right.start());
        for (curve, parameters) in [
            (&left, [r(0), q(1, 3), q(2, 3)]),
            (&right, [q(2, 3), q(5, 6), r(1)]),
        ] {
            for parameter in parameters {
                assert_eq!(
                    curve
                        .point_at_with_policy(&parameter, &policy)
                        .unwrap()
                        .into_value(),
                    source
                        .point_at_with_policy(&parameter, &policy)
                        .unwrap()
                        .into_value()
                );
            }
        }
    }
}

/// Compare evaluations through homogeneous edits on unclamped spans and at a full-multiplicity
/// discontinuity.
#[test]
fn homogeneous_nurbs_unclamped_and_discontinuous_edits_preserve_parameterization() {
    use crate::HomogeneousControl2;
    let h = |x, y, w| HomogeneousControl2::new(r(x), r(y), r(w));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let unclamped = NurbsCurve2::from_homogeneous_controls_with_policy(
            2,
            vec![h(0, 1, 0), h(0, 0, 1), h(2, 0, 1)],
            (0..=5).map(r).collect(),
            SplinePeriodicity2::NonPeriodic,
            &policy,
        )
        .unwrap()
        .into_value();
        assert_eq!(unclamped.start(), &p(0, 1));
        assert_eq!(unclamped.end(), &p(1, 0));
        let discontinuous = NurbsCurve2::from_homogeneous_controls_with_policy(
            2,
            vec![
                h(1, 0, 1),
                h(0, 1, 0),
                h(-1, 0, 1),
                h(-15, 0, -3),
                h(0, -3, 0),
                h(-9, 0, -3),
            ],
            vec![r(0), r(0), r(0), r(1), r(1), r(1), r(2), r(2), r(2)],
            SplinePeriodicity2::NonPeriodic,
            &policy,
        )
        .unwrap()
        .into_value();
        let transform =
            Similarity2::try_from_real_affine(r(0), r(-2), r(2), r(0), r(3), r(4)).unwrap();
        for source in [unclamped, discontinuous] {
            assert!(source.affine_control_points().unwrap().is_none());
            let elevated = source
                .elevated_to_degree_with_policy(4, &policy)
                .unwrap()
                .into_value();
            let reversed = source.reversed_with_policy(&policy).unwrap().into_value();
            let transformed = source
                .transform_similarity_with_policy(&transform, &policy)
                .unwrap()
                .into_value();
            let (start, end) = source.parameter_domain();
            let sum = start + end;
            for i in 0..=8 {
                let parameter = start + (end - start) * q(i, 8);
                for side in [CurveParameterSide2::Left, CurveParameterSide2::Right] {
                    let opposite = match side {
                        CurveParameterSide2::Left => CurveParameterSide2::Right,
                        _ => CurveParameterSide2::Left,
                    };
                    let point = source
                        .point_at_side_with_policy(&parameter, side, &policy)
                        .unwrap()
                        .into_value();
                    assert_eq!(
                        elevated
                            .point_at_side_with_policy(&parameter, side, &policy)
                            .unwrap()
                            .into_value(),
                        point
                    );
                    assert_eq!(
                        reversed
                            .point_at_side_with_policy(&(&sum - &parameter), opposite, &policy)
                            .unwrap()
                            .into_value(),
                        point
                    );
                    assert_eq!(
                        transformed
                            .point_at_side_with_policy(&parameter, side, &policy)
                            .unwrap()
                            .into_value(),
                        Point2::new(r(3) - r(2) * point.y(), r(4) + r(2) * point.x())
                    );
                }
            }
        }
    }
}

/// Check the selected knot side across a sequence of discontinuous spans in both spline families.
#[test]
fn spline_parameter_search_preserves_every_discontinuous_knot_side() {
    /// Use 65 linear spans of increasing width with repeated knots and
    /// disjoint endpoint values to distinguish both one-sided limits.
    const SPANS: i32 = 65;
    let controls: Vec<_> = (0..SPANS)
        .flat_map(|i| [p(2 * i, 0), p(2 * i + 1, 0)])
        .collect();
    let knots: Vec<_> = (0..=SPANS).flat_map(|i| [r(i * i), r(i * i)]).collect();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let polynomial = crate::PolynomialSplineCurve2::try_new_with_policy(
            1,
            controls.clone(),
            knots.clone(),
            &policy,
        )
        .unwrap()
        .into_value();
        let rational = NurbsCurve2::try_new_with_policy(
            1,
            controls.clone(),
            (0..SPANS).flat_map(|_| [r(1), r(3)]).collect(),
            knots.clone(),
            &policy,
        )
        .unwrap()
        .into_value();
        for (curve, local_x, local_dx) in [
            (Curve2::try_from(polynomial).unwrap(), q(1, 4), r(1)),
            (Curve2::try_from(rational).unwrap(), q(1, 2), q(4, 3)),
        ] {
            for i in 0..SPANS {
                let width = r(2 * i + 1);
                let parameter = r(i * i) + &width * q(1, 4);
                let point = curve
                    .point_at_with_policy(&parameter.clone().into(), &policy)
                    .unwrap();
                assert_eq!(point.certainty, crate::CurveCertainty::Certified);
                assert_eq!(
                    point.value.coordinates(),
                    Some(&Point2::new(r(2 * i) + &local_x, r(0)))
                );
                let derivative = curve
                    .derivative_at_with_policy(&parameter.clone().into(), &policy)
                    .unwrap();
                assert_eq!(derivative.certainty, crate::CurveCertainty::Certified);
                assert_eq!(
                    derivative
                        .value
                        .represented_coordinates()
                        .expect("represented derivative")
                        .0,
                    &(&local_dx / &width).unwrap()
                );
                assert_eq!(
                    derivative
                        .value
                        .represented_coordinates()
                        .expect("represented derivative")
                        .1,
                    &r(0)
                );
            }
            for i in 0..=SPANS {
                let parameter = r(i * i).into();
                for (side, expected_x) in [
                    (
                        CurveParameterSide2::Left,
                        if i == 0 { 0 } else { 2 * i - 1 },
                    ),
                    (
                        CurveParameterSide2::Right,
                        if i == SPANS { 2 * i - 1 } else { 2 * i },
                    ),
                ] {
                    let point = curve
                        .point_at_side_with_policy(&parameter, side, &policy)
                        .unwrap();
                    assert_eq!(point.certainty, crate::CurveCertainty::Certified);
                    assert_eq!(point.value.coordinates(), Some(&p(expected_x, 0)));
                }
                if i > 0 && i < SPANS {
                    assert!(
                        matches!(curve.point_at_with_policy(&parameter, &policy), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == crate::UncertaintyReason::Boundary)
                    );
                }
            }
            for parameter in [r(-1), r(SPANS * SPANS + 1)] {
                assert!(matches!(
                    curve.point_at_with_policy(&parameter.into(), &policy),
                    Err(ExactCurveError::Invalid {
                        cause: CurveError::InvalidCurveParameter,
                        ..
                    })
                ));
            }
        }
    }
}

/// A saturated insertion returns the existing source and caches that decision
/// without making the source own a strong reference to itself.
#[test]
fn nurbs_cached_noop_releases_its_source() {
    let source = quadratic_nurbs().insert_knot(r(1)).unwrap();
    for _ in 0..2 {
        let unchanged = source.insert_knots(vec![r(1), r(1)]).unwrap();
        assert!(triomphe::Arc::ptr_eq(&source.data, &unchanged.data));
        assert_eq!(triomphe::Arc::strong_count(&source.data), 2);
    }
    // Consuming the final handle must recover and drop the complete
    // source. A retained self-reference would prevent unique ownership.
    drop(triomphe::Arc::try_unwrap(source.data).expect("cache retained its own source"));
}

/// Check the operation and family on denied insertion, removal and degree elevation,
/// including identity edits. A fresh zero-work scope can reuse each completed result.
#[test]
fn nurbs_cached_edits_observe_denial_before_replay() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let source = quadratic_nurbs();
    let inserted = source.insert_knot(r(1)).unwrap();
    let elevated = source.elevated_to_degree(3).unwrap();
    assert!(source.remove_knot(q(1, 2)).unwrap().is_none());
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        for (result, operation) in [
            (
                source.elevated_to_degree(3).map(|_| ()),
                CurveOperation2::DegreeElevation,
            ),
            (
                source.insert_knot(r(1)).map(|_| ()),
                CurveOperation2::KnotInsertion,
            ),
            (
                source.remove_knot(q(1, 2)).map(|_| ()),
                CurveOperation2::KnotRemoval,
            ),
            (
                source.insert_knots(Vec::new()).map(|_| ()),
                CurveOperation2::KnotInsertion,
            ),
            (
                source.elevated_to_degree(source.degree()).map(|_| ()),
                CurveOperation2::DegreeElevation,
            ),
        ] {
            assert!(
                matches!(result, Err(ExactCurveError::Blocked(b)) if b.operation()==operation && b.family()==Some(CurveFamily2::Nurbs) && b.reason()==crate::UncertaintyReason::BudgetExhausted),
                "{operation:?}: {result:?}"
            );
        }
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    with_budget(WorkBudget::ZERO, || {
        let retry = source.elevated_to_degree(3).unwrap();
        assert!(triomphe::Arc::ptr_eq(&elevated.data, &retry.data));
        let retry = source.insert_knot(r(1)).unwrap();
        assert!(triomphe::Arc::ptr_eq(&inserted.data, &retry.data));
        assert!(source.remove_knot(q(1, 2)).unwrap().is_none());
    })
    .result
    .unwrap();
}
