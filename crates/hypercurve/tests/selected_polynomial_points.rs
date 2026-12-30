//! Field operations, restrictions and native replay on independently selected polynomial roots.

#[cfg(feature = "svg")]
#[path = "support/svg_replay.rs"]
mod svg_replay;

#[path = "support/cube_point.rs"]
mod cube_point;
use cube_point::cube_point;
use hypercurve::*;
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
use std::cmp::Ordering;

/// Converts integer coefficient rows indexed by the ascending powers of x and y.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Queries the ordinate in the field carried by the selected point.
fn y(point: &CurvePoint2) -> CurvePointRationalForm2 {
    point
        .rational_form(polynomial(&[&[0, 1]]), polynomial(&[&[1]]))
        .unwrap()
}
/// Embeds an integer as a rational function on the given point source.
fn constant(point: &CurvePoint2, n: i32) -> CurvePointRationalForm2 {
    point
        .rational_form(polynomial(&[&[n]]), polynomial(&[&[1]]))
        .unwrap()
}
/// Substitutes both selected cube roots into their defining equations and checks their positive branch.
#[test]
fn independent_polynomial_point_sources_satisfy_original_equations() {
    for n in [2, 3] {
        let p = cube_point(n);
        assert!(p.coordinates().is_none());
        let relation = p
            .rational_form(polynomial(&[&[0, 0, 0, 1], &[-1]]), polynomial(&[&[1]]))
            .unwrap();
        assert_eq!(
            relation.compare_to_real(&Real::zero()).unwrap(),
            Ordering::Equal
        );
        let cubic = p
            .rational_form(polynomial(&[&[0, 0, 0, 1]]), polynomial(&[&[1]]))
            .unwrap();
        assert_eq!(
            cubic.compare_to_real(&Real::from(n)).unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            y(&p).compare_to_real(&Real::one()).unwrap(),
            Ordering::Greater
        );
    }
}
/// Checks the degree-nine relation for the cube-root sum and rebuilds the sum from its source definition.
#[test]
fn independent_polynomial_point_queries_compose_and_replay() {
    let first = cube_point(2);
    let second = cube_point(3);
    let sum = y(&first)
        .add(&y(&second))
        .expect("independent exact point fields must compose");
    assert!(sum.operands().is_some());
    assert_eq!(sum.compare_to_real(&2.into()).unwrap(), Ordering::Greater);
    assert_eq!(sum.compare_to_real(&3.into()).unwrap(), Ordering::Less);
    let cube = sum.multiply(&sum).unwrap().multiply(&sum).unwrap();
    let shifted = cube.subtract(&constant(&first, 5)).unwrap();
    // (a+b)^3-5=3ab(a+b), with a^3=2 and b^3=3.
    let residual = shifted
        .multiply(&shifted)
        .unwrap()
        .multiply(&shifted)
        .unwrap()
        .subtract(&cube.scaled(&162.into()).unwrap())
        .unwrap();
    assert_eq!(
        residual.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Equal
    );
    let replayed_source = sum.source().definition().unwrap().into_point().unwrap();
    let replayed = replayed_source
        .rational_form(sum.numerator().clone(), sum.denominator().clone())
        .unwrap();
    assert_eq!(sum.compare(&replayed).unwrap(), Ordering::Equal);
}
/// Divides across two fields by a denominator that vanishes only after applying the second cubic relation.
#[test]
fn independent_polynomial_point_zero_divisor_stays_invalid() {
    let first = cube_point(2);
    let second = cube_point(3);
    let zero = second
        .rational_form(polynomial(&[&[-3, 0, 0, 1]]), polynomial(&[&[1]]))
        .unwrap();
    assert!(matches!(
        y(&first).divide(&zero),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
}

/// Builds an exact fixture ratio with nonzero denominator.
fn q(a: i32, b: i32) -> Real {
    (Real::from(a) / Real::from(b)).unwrap()
}
/// Retains the two selected cube roots as coordinates of the source of their sum.
fn joint() -> CurvePoint2 {
    y(&cube_point(2))
        .add(&y(&cube_point(3)))
        .unwrap()
        .source()
        .clone()
}
/// Evaluates a polynomial on the selected coordinates and requires exact equality to zero.
fn assert_relation(point: &CurvePoint2, relation: BivariatePolynomial) {
    assert_eq!(
        point
            .rational_form(relation, polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
}

/// Cancels independent equal root selections and verifies the retained reciprocal guard on the second source.
#[test]
fn independent_equal_selections_and_original_denominators_compose() {
    let a = y(&cube_point(2));
    let b = y(&cube_point(2));
    assert_eq!(
        a.subtract(&b)
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    let point = cube_point(3);
    let denominator = polynomial(&[&[-1, 1]]);
    let reciprocal = point
        .rational_form(polynomial(&[&[1]]), denominator.clone())
        .unwrap();
    let product = a.multiply(&reciprocal).unwrap();
    assert_eq!(
        product
            .multiply(
                &point
                    .rational_form(denominator, polynomial(&[&[1]]))
                    .unwrap()
            )
            .unwrap()
            .compare(&a)
            .unwrap(),
        Ordering::Equal
    );
    let CurvePointDefinition2::RationalQueryPair {
        sources,
        denominators,
        ..
    } = product.source().definition().unwrap()
    else {
        panic!("joint source")
    };
    assert!(sources[1].coincides_with(&point).unwrap());
    assert_eq!(denominators[1], polynomial(&[&[-1, 1]]));
}

/// Uses the scaled cube-root sum as a parameter on a line and parabola and rechecks their equations.
#[test]
fn selected_query_parameters_feed_affine_and_rational_evaluation() {
    let point = joint();
    let sum = point
        .affine_form(1.into(), 1.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(sum.scalar().is_none());
    assert_eq!(
        sum.compare(&CurveParameter2::from(Real::from(2))).unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        sum.compare(&CurveParameter2::from(Real::from(3))).unwrap(),
        Ordering::Less
    );
    let t = sum.affine_image(&q(1, 4), &Real::zero()).unwrap();
    let inverse = t.affine_image(&4.into(), &Real::zero()).unwrap();
    assert_eq!(inverse.compare(&sum).unwrap(), Ordering::Equal);
    let image = t
        .affine_point(4.into(), 0.into(), (-4).into(), 5.into())
        .unwrap();
    assert_relation(&image, polynomial(&[&[-5, 1], &[1]]));
    assert_eq!(
        image
            .affine_form(1.into(), 0.into(), 0.into())
            .parameter()
            .unwrap()
            .compare(&sum)
            .unwrap(),
        Ordering::Equal
    );
    // Rational quadratic t -> (t, t^2), evaluated in the same retained field.
    let curve: Curve2 = RationalBezier2::try_new(
        vec![
            Point2::new(0.into(), 0.into()),
            Point2::new(q(1, 2), 0.into()),
            Point2::new(1.into(), 1.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap()
    .try_into()
    .unwrap();
    let evaluated = curve.point_at(&t).unwrap();
    assert_relation(&evaluated, polynomial(&[&[0, -1], &[], &[1]]));
    assert_eq!(
        evaluated
            .affine_form(1.into(), 0.into(), 0.into())
            .parameter()
            .unwrap()
            .compare(&t)
            .unwrap(),
        Ordering::Equal
    );
    let replay = evaluated.definition().unwrap().into_point().unwrap();
    assert!(replay.coincides_with(&evaluated).unwrap());
}

/// Checks the degree-21 dependency and independent cubic after a joint field operation and definition replay.
#[test]
fn mixed_algebraic_base_and_independent_fiber_keep_original_relations() {
    let base = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                (-2).into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(1.into(), 2.into()).unwrap(),
        )
        .unwrap(),
    );
    let point = CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
        parameter: base.into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let result = y(&point).add(&y(&cube_point(3))).unwrap();
    let mut relation = vec![vec![Real::zero()]; 22];
    relation[0][0] = (-2).into();
    relation[21][0] = Real::one();
    assert_relation(result.source(), BivariatePolynomial::new(relation));
    assert_relation(result.source(), polynomial(&[&[-3, 0, 0, 1]]));
    assert!(
        result
            .source()
            .definition()
            .unwrap()
            .into_point()
            .unwrap()
            .coincides_with(result.source())
            .unwrap()
    );
}

/// Replaces a retained denominator with the source equation and requires typed rejection during replay.
#[test]
fn joint_query_replay_rejects_a_zero_original_guard() {
    let point = joint();
    let CurvePointDefinition2::RationalQueryPair {
        sources,
        numerators,
        mut denominators,
    } = point.definition().unwrap()
    else {
        panic!("joint source")
    };
    denominators[1] = polynomial(&[&[-3, 0, 0, 1]]);
    assert!(matches!(
        CurvePointDefinition2::RationalQueryPair {
            sources,
            numerators,
            denominators
        }
        .into_point(),
        Err(ExactCurveError::Invalid {
            cause: CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
}

/// Forbids algebraic promotion on the first join and checks a subsequent ordinary join on the same operands.
#[test]
fn independent_query_budget_refusal_does_not_poison_retry() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let a = y(&cube_point(2));
    let b = y(&cube_point(3));
    let result = with_budget(
        WorkBudget {
            refinements: 4096,
            promotions: 0,
        },
        || {
            assert!(
                matches!(a.add(&b), Err(ExactCurveError::Blocked(ref blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
            );
        },
    );
    assert!(result.result.is_err());
    let result = a.add(&b).unwrap();
    assert_eq!(
        result.compare_to_real(&2.into()).unwrap(),
        Ordering::Greater
    );
}

/// Encodes a line from the joint cube roots to their translate by (1, y_offset).
#[cfg(feature = "svg")]
fn joint_line_document(y_offset: i32) -> String {
    let point = joint();
    let end = point
        .rational_image(&RationalMap2::new(
            [polynomial(&[&[1], &[1]]), polynomial(&[&[y_offset, 1]])],
            polynomial(&[&[1]]),
        ))
        .unwrap();
    let line = Curve2::try_line(point, end).unwrap();
    let geometry = SvgGeometry2::new(
        CurveRegion2::empty(),
        vec![],
        vec![CurvePath2::try_new(vec![line]).unwrap()],
    );
    export_svg_document(&geometry).unwrap()
}

/// Checks the two defining cubics, further field arithmetic and the selected line endpoint.
#[cfg(feature = "svg")]
fn verify_joint_line(text: &str) {
    let replay = import_svg_document(text).unwrap();
    assert!(replay.region().is_empty() && replay.wires().is_empty());
    let [path] = replay.paths() else {
        panic!("expected the joint line path")
    };
    let [line] = path.curves() else {
        panic!("expected exactly one joint line")
    };
    assert_eq!(line.family(), CurveFamily2::Line);
    let point = line.start();
    assert_relation(&point, polynomial(&[&[-2], &[], &[], &[1]]));
    assert_relation(&point, polynomial(&[&[-3, 0, 0, 1]]));
    let sum = point
        .rational_form(polynomial(&[&[0, 1], &[1]]), polynomial(&[&[1]]))
        .unwrap();
    assert_eq!(sum.compare_to_real(&2.into()).unwrap(), Ordering::Greater);
    assert_eq!(sum.compare_to_real(&3.into()).unwrap(), Ordering::Less);
    assert_eq!(
        sum.add(&y(&cube_point(2)))
            .unwrap()
            .subtract(&sum)
            .unwrap()
            .compare(&y(&cube_point(2)))
            .unwrap(),
        Ordering::Equal
    );
    let end = line.end();
    assert_eq!(
        end.affine_form(1.into(), 0.into(), (-1).into())
            .parameter()
            .unwrap()
            .compare(
                &point
                    .affine_form(1.into(), 0.into(), 0.into())
                    .parameter()
                    .unwrap()
            )
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        y(&end).compare(&y(&point)).unwrap(),
        Ordering::Equal,
        "replayed endpoint y must equal the selected ordinate"
    );
    assert_eq!(export_svg_document(&replay).unwrap(), text);
}

/// A valid document with the same x translation can still represent a different line.
#[cfg(feature = "svg")]
#[test]
#[should_panic(expected = "replayed endpoint y must equal the selected ordinate")]
fn joint_line_replay_rejects_a_shifted_ordinate() {
    verify_joint_line(&joint_line_document(1));
}

/// Validates the line translated by (1, 0) before and after transmission to a fresh receiver.
#[cfg(feature = "svg")]
#[test]
fn joint_point_native_replay_in_fresh_process_then_further_queries() {
    /// Optional saved fixture for directly exercising the receiver.
    const INPUT: &str = "HYPERCURVE_JOINT_QUERY_REPLAY";
    if let Some(path) = std::env::var_os(INPUT) {
        verify_joint_line(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "joint_point_native_replay_in_fresh_process_then_further_queries",
        || {
            let text = joint_line_document(0);
            verify_joint_line(&text);
            text
        },
        verify_joint_line,
    );
}

/// Recovers both selected coordinates through an inverse similarity under strict, approximate and strict requests.
#[test]
fn joint_queries_keep_certainty_across_policy_transitions_and_transforms() {
    let point = joint();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = evaluate_under(policy, || {
            let transform = Similarity2::try_from_real_affine(
                0.into(),
                (-2).into(),
                2.into(),
                0.into(),
                1.into(),
                3.into(),
            )
            .unwrap();
            let transformed = CurvePointDefinition2::Similarity {
                source: point.clone(),
                transform,
            }
            .into_point()
            .unwrap();
            // u=1-2b and v=3+2a, with a^3=2 and b^3=3.
            let a = transformed
                .affine_form(0.into(), q(1, 2), q(-3, 2))
                .parameter()
                .unwrap();
            let b = transformed
                .affine_form(q(-1, 2), 0.into(), q(1, 2))
                .parameter()
                .unwrap();
            assert_eq!(
                a.compare(
                    &point
                        .affine_form(1.into(), 0.into(), 0.into())
                        .parameter()
                        .unwrap()
                )
                .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                b.compare(
                    &point
                        .affine_form(0.into(), 1.into(), 0.into())
                        .parameter()
                        .unwrap()
                )
                .unwrap(),
                Ordering::Equal
            );
            let replay = transformed.definition().unwrap().into_point().unwrap();
            assert!(replay.coincides_with(&transformed).unwrap());
        });
        assert_eq!(result.certainty(), CurveCertainty::Certified);
    }
}

/// Checks depth exhaustion, then splits and rebuilds a parabola restricted at the selected cube-root sum divided by four.
#[cfg(feature = "svg")]
#[test]
fn selected_query_restriction_reconstruction_and_native_replay() {
    /// Optional saved fixture for directly exercising the receiver.
    const INPUT: &str = "HYPERCURVE_SELECTED_QUERY_RESTRICTION_REPLAY";
    /// Checks the selected trim and both halves against independently evaluated source points.
    fn verify(text: &str, source: &Curve2, end: &CurveParameter2) {
        let replay = import_svg_document(text).unwrap();
        assert!(replay.region().is_empty() && replay.wires().is_empty());
        let [path] = replay.paths() else {
            panic!("expected one restricted path")
        };
        let [curve] = path.curves() else {
            panic!("expected one restricted parabola")
        };
        let start = source.point_at(&Real::zero().into()).unwrap();
        assert!(curve.start().coincides_with(&start).unwrap());
        assert_eq!(
            curve.parameter_domain().end().compare(end).unwrap(),
            Ordering::Equal
        );
        let reversed = curve.reversed().unwrap();
        assert!(
            reversed
                .start()
                .coincides_with(&source.point_at(end).unwrap())
                .unwrap()
        );
        let halfway = end.affine_image(&q(1, 2), &Real::zero()).unwrap();
        let (first, second) = curve.split_at(halfway.clone()).unwrap();
        assert!(
            first
                .end()
                .coincides_with(&source.point_at(&halfway).unwrap())
                .unwrap()
        );
        assert!(second.start().coincides_with(&first.end()).unwrap());
        let again = CurvePath2::try_new(vec![first, second]).unwrap();
        let text = export_svg_document(&SvgGeometry2::new(
            CurveRegion2::empty(),
            vec![],
            vec![again],
        ))
        .unwrap();
        let replay = import_svg_document(&text).unwrap();
        let [path] = replay.paths() else {
            panic!("expected one reconstructed path")
        };
        let [first, second] = path.curves() else {
            panic!("expected both split pieces")
        };
        assert!(first.start().coincides_with(&start).unwrap());
        assert!(
            first
                .end()
                .coincides_with(&source.point_at(&halfway).unwrap())
                .unwrap()
        );
        assert!(second.start().coincides_with(&first.end()).unwrap());
        assert!(
            second
                .end()
                .coincides_with(&source.point_at(end).unwrap())
                .unwrap()
        );
    }

    let point = joint();
    let end = point
        .affine_form(q(1, 4), q(1, 4), 0.into())
        .parameter()
        .unwrap();
    let source: Curve2 = RationalBezier2::try_new(
        vec![
            Point2::new(0.into(), 0.into()),
            Point2::new(q(1, 2), 0.into()),
            Point2::new(1.into(), 1.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap()
    .try_into()
    .unwrap();
    if let Some(path) = std::env::var_os(INPUT) {
        verify(&std::fs::read_to_string(path).unwrap(), &source, &end);
        return;
    }
    svg_replay::in_fresh_process(
        "selected_query_restriction_reconstruction_and_native_replay",
        || {
            let range =
                CurveParameterRange2::try_new(CurveParameter2::from(Real::zero()), end.clone())
                    .unwrap();
            let restriction = source.restrict_source(range).unwrap();
            assert_relation(&restriction.end(), polynomial(&[&[0, -1], &[], &[1]]));
            assert!(
                restriction
                    .end()
                    .coincides_with(&source.point_at(&end).unwrap())
                    .unwrap()
            );
            let path = CurvePath2::try_new(vec![restriction]).unwrap();
            let geometry = SvgGeometry2::new(CurveRegion2::empty(), vec![], vec![path]);
            let small = SvgOptions {
                max_point_definition_depth: 1,
                ..SvgOptions::default()
            };
            assert!(matches!(
                export_svg_document_with_options(&geometry, small),
                Err(SvgError::SizeOverflow {
                    limit: "configured exact point-definition depth"
                })
            ));
            let text = export_svg_document(&geometry).unwrap();
            assert!(matches!(
                import_svg_document_with_options(&text, small),
                Err(SvgError::SizeOverflow {
                    limit: "configured exact point-definition depth"
                })
            ));
            verify(&text, &source, &end);
            text
        },
        |text| verify(text, &source, &end),
    );
}

/// Orders cube roots whose radicands differ by 2⁻¹⁶⁰ and verifies the difference again after source replay.
#[test]
fn nearby_polynomial_queries_remain_distinct_after_join_and_replay() {
    let tiny = (0..160).fold(Real::one(), |value, _| (value / Real::from(2)).unwrap());
    let first = cube_point(2);
    let second = CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
        parameter: BezierParameter2::Exact(Real::from(2) + &tiny).into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let difference = y(&second).subtract(&y(&first)).unwrap();
    assert_eq!(
        difference.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Greater
    );
    // The positive cubic is strictly increasing here; its input separation
    // remains exactly 2^-160, even though both floating projections coincide.
    let cube = |point: &CurvePoint2| {
        point
            .rational_form(polynomial(&[&[0, 0, 0, 1]]), polynomial(&[&[1]]))
            .unwrap()
    };
    assert_eq!(
        cube(&second)
            .subtract(&cube(&first))
            .unwrap()
            .compare_to_real(&tiny)
            .unwrap(),
        Ordering::Equal
    );
    let replay = difference
        .source()
        .definition()
        .unwrap()
        .into_point()
        .unwrap();
    let replayed = replay
        .rational_form(
            difference.numerator().clone(),
            difference.denominator().clone(),
        )
        .unwrap();
    assert_eq!(
        replayed.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Greater
    );
    assert_eq!(replayed.compare(&difference).unwrap(), Ordering::Equal);
}
