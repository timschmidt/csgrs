//! Pole guards of composed rational queries through arithmetic, scalar charts and native replay.

#[cfg(feature = "svg")]
#[path = "support/svg_replay.rs"]
mod svg_replay;

/// Provides exact rational literals for the replay fixture.
#[macro_use]
#[path = "../src/test_macros.rs"]
mod test_macros;

use hypercurve::*;
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
use std::cmp::Ordering;

/// Builds a polynomial from rows in ascending x power, each in ascending y power.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Selects (value, ∛value) with the positive root isolated between one and two.
fn cube_point(value: i32) -> CurvePoint2 {
    CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
        parameter: BezierParameter2::Exact(value.into()).into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}

/// Divides 1/(1+y) by 1/(y³−3) at y³ = 2, retaining both original guards.
fn quotient() -> CurvePointRationalForm2 {
    let source = cube_point(2);
    let first = source
        .rational_form(polynomial(&[&[1]]), polynomial(&[&[1, 1]]))
        .unwrap();
    let second = source
        .rational_form(polynomial(&[&[1]]), polynomial(&[&[-3, 0, 0, 1]]))
        .unwrap();
    first.divide(&second).unwrap()
}

/// Checks the quotient times 1+y equals −1 and survives conversion to a parameter recipe.
#[test]
fn rational_quotient_preserves_its_exact_value() {
    let quotient = quotient();
    let y_plus_one = quotient
        .source()
        .rational_form(polynomial(&[&[1, 1]]), polynomial(&[&[1]]))
        .unwrap();
    assert_eq!(
        quotient
            .multiply(&y_plus_one)
            .unwrap()
            .compare_to_real(&(-1).into())
            .unwrap(),
        Ordering::Equal
    );
    assert!(quotient.operands().is_some());
    let parameter = quotient.parameter().unwrap();
    assert_eq!(
        parameter
            .retained_rational_form()
            .unwrap()
            .unwrap()
            .compare(&quotient)
            .unwrap(),
        Ordering::Equal
    );
}

/// Rebinds the recipe at y³ = 3, where the original divisor was undefined.
#[test]
fn rational_quotient_recipe_rejects_the_original_divisor_pole() {
    let quotient = quotient();
    let recipe = quotient
        .parameter()
        .unwrap()
        .retained_rational_form()
        .unwrap()
        .unwrap();
    // The changed source remains a valid selected algebraic point. Its y^3=3
    // violates the original divisor's pole guard. A serialized recipe must
    // retain that exclusion even though cancellation yields a finite zero.
    let result = CurvePointDefinition2::RationalQueryPair {
        sources: [cube_point(3), Point2::from_values(0, 0).into()],
        numerators: [recipe.numerator().clone(), polynomial(&[&[0]])],
        denominators: [recipe.denominator().clone(), polynomial(&[&[1]])],
    }
    .into_point();
    assert!(
        matches!(
            result,
            Err(ExactCurveError::Invalid {
                cause: CurveError::ZeroRationalPointDenominator,
                ..
            })
        ),
        "the original divisor pole must remain invalid: {result:?}"
    );
}

/// Evaluates a stored recipe at a replacement source as the first coordinate of a new point.
fn rebound(recipe: &CurvePointRationalForm2, source: CurvePoint2) -> ExactCurveResult<CurvePoint2> {
    CurvePointDefinition2::RationalQueryPair {
        sources: [source, Point2::from_values(0, 0).into()],
        numerators: [recipe.numerator().clone(), polynomial(&[&[0]])],
        denominators: [recipe.denominator().clone(), polynomial(&[&[1]])],
    }
    .into_point()
}

/// Requires replay on the excluded source to identify a zero denominator.
fn assert_pole(recipe: &CurvePointRationalForm2, source: CurvePoint2) {
    assert!(matches!(
        rebound(recipe, source),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
}

/// Checks shared and distinct pole factors at excluded and admissible replacement points under both policies.
#[test]
fn rational_quotients_keep_both_guards_and_shared_denominators() {
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = evaluate_under(policy, || {
            let source = cube_point(2);
            let first = source
                .rational_form(polynomial(&[&[1]]), polynomial(&[&[-3, 0, 0, 1]]))
                .unwrap();
            for shared in [false, true] {
                let second = source
                    .rational_form(
                        polynomial(&[&[1]]),
                        polynomial(&[&[if shared { -3 } else { -5 }, 0, 0, 1]]),
                    )
                    .unwrap();
                let quotient = first.divide(&second).unwrap();
                assert_eq!(
                    quotient
                        .compare_to_real(&Real::from(if shared { 1 } else { 3 }))
                        .unwrap(),
                    Ordering::Equal
                );
                let recipe = quotient
                    .parameter()
                    .unwrap()
                    .retained_rational_form()
                    .unwrap()
                    .unwrap();
                assert_pole(&recipe, cube_point(3));
                if !shared {
                    assert_pole(&recipe, cube_point(5));
                }
                let valid = rebound(&recipe, cube_point(4)).unwrap();
                assert_eq!(
                    valid
                        .affine_form(1.into(), 0.into(), 0.into())
                        .compare_to_real(&Real::from(if shared { 1 } else { -1 }))
                        .unwrap(),
                    Ordering::Equal
                );
            }
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
        assert!(outcome.certified().is_some());
    }
}

/// Distinguishes division by zero from exhausted parameter conversion and repeats the latter with more work.
#[test]
fn rational_quotient_zero_divisor_and_exhaustion_do_not_become_success() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let source = cube_point(2);
    let one = source
        .rational_form(polynomial(&[&[1]]), polynomial(&[&[1]]))
        .unwrap();
    let zero = source
        .rational_form(polynomial(&[&[-2, 0, 0, 1]]), polynomial(&[&[-3, 0, 0, 1]]))
        .unwrap();
    assert!(matches!(
        one.divide(&zero),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
    let quotient = quotient();
    let denied = with_budget(WorkBudget::ZERO, || {
        assert!(
            matches!(quotient.parameter(), Err(ExactCurveError::Blocked(ref blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(denied.result.is_err());
    for _ in 0..2 {
        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 64,
            },
            || {
                let recipe = quotient
                    .parameter()
                    .unwrap()
                    .retained_rational_form()
                    .unwrap()
                    .unwrap();
                assert_eq!(recipe.compare(&quotient).unwrap(), Ordering::Equal);
                assert_pole(&recipe, cube_point(3));
            },
        );
        assert!(retry.result.is_ok());
    }
}

#[cfg(feature = "svg")]
/// Checks a restricted parabola endpoint and its excluded divisor source after cold replay and subdivision.
#[test]
fn rational_quotient_guards_survive_cold_native_replay_and_subdivision() {
    /// Checks the endpoint equations, subdivision, stable bytes and retained exclusion.
    fn verify(text: &str) {
        let geometry = import_svg_document(text).unwrap();
        let curve = &geometry.paths()[0].curves()[0];
        let end = curve.parameter_domain().end();
        let recipe = end
            .retained_rational_form()
            .unwrap()
            .expect("retained original query recipe");
        assert_pole(&recipe, cube_point(3));
        assert_eq!(
            curve
                .end()
                .rational_form(polynomial(&[&[-2], &[6], &[-6], &[3]]), polynomial(&[&[1]]))
                .unwrap()
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            curve
                .end()
                .rational_form(polynomial(&[&[0, -1], &[], &[1]]), polynomial(&[&[1]]))
                .unwrap()
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(export_svg_document(&geometry).unwrap(), text);
        let half = end.affine_image(&r!(1 / 2), &Real::zero()).unwrap();
        let (first, second) = curve.split_at(half).unwrap();
        assert!(first.end().coincides_with(&second.start()).unwrap());
        let again = SvgGeometry2::new(
            CurveRegion2::empty(),
            vec![],
            vec![CurvePath2::try_new(vec![first, second]).unwrap()],
        );
        let replay = import_svg_document(&export_svg_document(&again).unwrap()).unwrap();
        let final_end = replay.paths()[0].curves()[1]
            .parameter_domain()
            .end()
            .clone();
        assert_eq!(final_end.compare(end).unwrap(), Ordering::Equal);
        assert_pole(
            &final_end.retained_rational_form().unwrap().unwrap(),
            cube_point(3),
        );
        assert!(
            replay.paths()[0]
                .end()
                .coincides_with(&curve.end())
                .unwrap()
        );
    }
    svg_replay::in_fresh_process(
        "rational_quotient_guards_survive_cold_native_replay_and_subdivision",
        || {
            let quotient = quotient();
            let one = quotient
                .source()
                .rational_form(polynomial(&[&[1]]), polynomial(&[&[1]]))
                .unwrap();
            let end = quotient.add(&one).unwrap().parameter().unwrap();
            let source: Curve2 = RationalBezier2::try_new(
                vec![
                    Point2::from_values(0, 0),
                    Point2::new(r!(1 / 2), 0.into()),
                    Point2::from_values(1, 1),
                ],
                vec![Real::one(); 3],
            )
            .unwrap()
            .try_into()
            .unwrap();
            let curve = source
                .restrict_source(CurveParameterRange2::try_new(Real::zero().into(), end).unwrap())
                .unwrap();
            let geometry = SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![CurvePath2::try_new(vec![curve]).unwrap()],
            );
            let text = export_svg_document(&geometry).unwrap();
            verify(&text);
            text
        },
        verify,
    );
}

/// Pairs an authored zero with the selected cube root of two in a joint coordinate recipe.
fn joint_cube_point() -> CurvePoint2 {
    CurvePointDefinition2::RationalQueryPair {
        sources: [Point2::from_values(0, 0).into(), cube_point(2)],
        numerators: [polynomial(&[&[0]]), polynomial(&[&[0, 1]])],
        denominators: [polynomial(&[&[1]]), polynomial(&[&[1]])],
    }
    .into_point()
    .unwrap()
}

/// Checks 32 affine images and a constant image against independent numerators and the original pole.
#[test]
fn affine_selected_queries_keep_denominator_degree_values_and_poles() {
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = evaluate_under(policy, || {
            let source = joint_cube_point();
            let original = source
                .rational_form(polynomial(&[&[0, 1]]), polynomial(&[&[1, 1]]))
                .unwrap();
            for offset in [0, -1] {
                let mut image = original.parameter().unwrap();
                for iteration in 1..=32 {
                    image = image.affine_image(&2.into(), &offset.into()).unwrap();
                    let recipe = image.retained_rational_form().unwrap().unwrap();
                    // This checks retained representation cost before a later
                    // iteration could expand an already squared denominator.
                    assert_eq!(recipe.denominator(), &polynomial(&[&[1, 1]]));
                    let factor = Real::from(1_u64 << iteration);
                    let constant = Real::from(offset) * (&factor - Real::one());
                    let expected = source
                        .rational_form(
                            BivariatePolynomial::new(vec![vec![
                                constant.clone(),
                                &factor + &constant,
                            ]]),
                            polynomial(&[&[1, 1]]),
                        )
                        .unwrap();
                    assert_eq!(recipe.compare(&expected).unwrap(), Ordering::Equal);
                    assert_pole(&recipe, Point2::from_values(0, -1).into());
                }
            }
            let constant = original
                .parameter()
                .unwrap()
                .affine_image(&Real::zero(), &7.into())
                .unwrap();
            let recipe = constant.retained_rational_form().unwrap().unwrap();
            assert_eq!(recipe.compare_to_real(&7.into()).unwrap(), Ordering::Equal);
            assert_eq!(recipe.denominator(), &polynomial(&[&[1, 1]]));
            assert_pole(&recipe, Point2::from_values(0, -1).into());
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}

/// Comparing on the shared cube-root fiber needs exactly the product
/// denominator and cross-difference signs. The second divisor is −1, so
/// the sign of the negative cross-difference must reverse.
#[cfg(feature = "dispatch-trace")]
#[test]
fn compare_on_the_original_fiber() {
    use hyperreal::dispatch_trace;
    let quotient = quotient();
    let (positive, negative) = quotient.operands().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        let result = dispatch_trace::with_recording(|| {
            evaluate_under(policy, || positive.compare(negative))
        });
        let trace = dispatch_trace::take_trace();
        assert_eq!(result.certified().unwrap().unwrap(), Ordering::Greater);
        assert_eq!(
            trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
            2
        );
    }
}
