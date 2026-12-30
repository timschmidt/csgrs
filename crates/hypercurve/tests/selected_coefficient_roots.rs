//! Select real roots over retained coefficient fields and consume them as geometric parameters.

#[cfg(feature = "svg")]
#[path = "support/svg_replay.rs"]
mod svg_replay;

use hypercurve::*;
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial, IsolatedRootInterval};
use std::cmp::Ordering;

/// Construct the exact fixture ratio n/d, requiring a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Build the bivariate polynomial whose row i lists ascending powers of y multiplying xⁱ.
fn p(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Return the first coordinate polynomial x.
fn x() -> BivariatePolynomial {
    p(&[&[], &[1]])
}
/// Return the second coordinate polynomial y.
fn y() -> BivariatePolynomial {
    p(&[&[0, 1]])
}
/// Retain a polynomial query on the supplied point with constant denominator one.
fn form(point: &CurvePoint2, numerator: BivariatePolynomial) -> CurvePointRationalForm2 {
    point.rational_form(numerator, p(&[&[1]])).unwrap()
}
/// Require the supplied polynomial to vanish exactly at the retained point.
fn zero(point: &CurvePoint2, equation: BivariatePolynomial) {
    assert_eq!(
        form(point, equation)
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
}
/// Select the positive a with 8a² = 1 and the positive ordinate satisfying 16y³ = a over that same base.
fn source() -> CurvePoint2 {
    let parameter = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![q(-1, 8), 0.into(), 1.into()])
                .unwrap(),
            BezierParameterInterval::try_new(q(1, 3), q(1, 2)).unwrap(),
        )
        .unwrap(),
    );
    CurvePointDefinition2::PolynomialFiber {
        equation: p(&[&[0, 0, 0, 16], &[-1]]),
        parameter: parameter.into(),
        root: IsolatedRootInterval {
            lower: q(1, 4),
            upper: q(3, 8),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}
/// Admit the selected graph branches using the default fiber isolation limits.
fn curves(equation: BivariatePolynomial) -> PolynomialCurveSet2 {
    curves_with_config(equation, AlgebraicFiberRootIsolationConfig::default())
}
/// Decompose on [−1, 1] × [−2, 2] with default topology limits, then admit fibers under the supplied isolation limits.
fn curves_with_config(
    equation: BivariatePolynomial,
    config: AlgebraicFiberRootIsolationConfig,
) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-2).into(), 2.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, config).unwrap()
}

/// Select the positive root of 17y⁵ = 1 over x = 0 independently of the quadratic base.
fn independent_coefficient_source() -> CurvePoint2 {
    CurvePointDefinition2::PolynomialFiber {
        equation: p(&[&[-1, 0, 0, 0, 0, 17]]),
        parameter: Real::zero().into(),
        root: IsolatedRootInterval {
            lower: q(1, 2),
            upper: q(3, 4),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}

/// Select the unique root of z³ + az − b in (1/2, 3/4), retaining the two independent coefficient queries.
fn coefficient_root() -> (
    CurvePoint2,
    CurvePointRationalForm2,
    CurvePointRationalForm2,
) {
    let first = source();
    let second = independent_coefficient_source();
    let a = form(&first, x());
    let b = form(&second, y());
    // The independent positive selections satisfy 8a²=1 and 17b⁵=1.
    // z³+a z-b is strictly increasing, negative at 1/2 and positive at 3/4.
    let point = CurvePointDefinition2::SelectedPolynomialRoot {
        coefficients: vec![
            b.scaled(&Real::from(-1)).unwrap(),
            a.clone(),
            form(&Point2::new(0.into(), 0.into()).into(), p(&[&[0]])),
            form(&Point2::new(0.into(), 0.into()).into(), p(&[&[1]])),
        ],
        root: IsolatedRootInterval {
            lower: q(1, 2),
            upper: q(3, 4),
            exact_root: None,
            // A supplied count is not a selection proof.
            distinct_root_count: 999,
        },
    }
    .into_point()
    .expect("a root over independent selected coefficient queries is exact geometry");
    (point, a, b)
}

/// Prove the cubic residual and isolator, then compose square-root and square graph evaluations at the replayed root.
#[test]
fn selected_coefficient_root_preserves_its_equation_and_feeds_geometry() {
    let (point, a, b) = coefficient_root();
    let z = form(&point, x());
    zero(&point, y());
    let residual = z
        .multiply(&z)
        .unwrap()
        .multiply(&z)
        .unwrap()
        .add(&a.multiply(&z).unwrap())
        .unwrap()
        .subtract(&b)
        .unwrap();
    assert_eq!(
        residual.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Equal
    );
    assert_eq!(z.compare_to_real(&q(1, 2)).unwrap(), Ordering::Greater);
    assert_eq!(z.compare_to_real(&q(3, 4)).unwrap(), Ordering::Less);
    let replay = point.definition().unwrap().into_point().unwrap();
    assert!(replay.coincides_with(&point).unwrap());
    let parabola = curves(p(&[&[0, 0, 1], &[-1]]));
    let lifted = parabola.curves()[1]
        .point_at(&form(&replay, x()).parameter().unwrap())
        .unwrap();
    zero(&lifted, p(&[&[0, 0, 1], &[-1]]));
    assert_eq!(form(&lifted, x()).compare(&z).unwrap(), Ordering::Equal);
    let square = curves(p(&[&[0, 1], &[], &[-1]]));
    let returned = square.curves()[0]
        .point_at(&form(&lifted, y()).parameter().unwrap())
        .unwrap();
    assert_eq!(form(&returned, y()).compare(&z).unwrap(), Ordering::Equal);
}

/// Represent a constant coefficient as a denominator-one query at the Cartesian origin.
fn constant(value: Real) -> CurvePointRationalForm2 {
    form(
        &Point2::from_values(0, 0).into(),
        BivariatePolynomial::new(vec![vec![value]]),
    )
}
/// Request the root in the supplied isolator with a deliberately incorrect count so construction must check the selector.
fn select(
    coefficients: Vec<CurvePointRationalForm2>,
    lower: Real,
    upper: Real,
    exact_root: Option<Real>,
) -> ExactCurveResult<CurvePoint2> {
    CurvePointDefinition2::SelectedPolynomialRoot {
        coefficients,
        root: IsolatedRootInterval {
            lower,
            upper,
            exact_root,
            distinct_root_count: 999,
        },
    }
    .into_point()
}
/// Select the positive square root of the positive coefficient a satisfying 8a² = 1.
fn simple_root() -> CurvePoint2 {
    let a = form(&source(), x());
    select(
        vec![
            a.scaled(&(-1).into()).unwrap(),
            constant(0.into()),
            constant(1.into()),
        ],
        q(1, 2),
        q(3, 4),
        None,
    )
    .unwrap()
}

/// Select both roots of (z² − a)² separately, retaining the trailing zero coefficient and rejecting a selector containing both.
#[test]
fn selected_coefficient_roots_keep_repeated_factors_and_opposite_selections() {
    let a = form(&source(), x());
    let coefficients = vec![
        a.multiply(&a).unwrap(),
        constant(0.into()),
        a.scaled(&(-2).into()).unwrap(),
        constant(0.into()),
        constant(1.into()),
        constant(0.into()),
    ];
    let positive = select(coefficients.clone(), q(1, 2), q(3, 4), None).unwrap();
    let negative = select(coefficients.clone(), q(-3, 4), q(-1, 2), None).unwrap();
    for point in [&positive, &negative] {
        let z = form(point, x());
        assert_eq!(
            z.multiply(&z).unwrap().compare(&a).unwrap(),
            Ordering::Equal
        );
        let CurvePointDefinition2::SelectedPolynomialRoot { coefficients, root } =
            point.definition().unwrap()
        else {
            panic!("selected relation lost")
        };
        assert_eq!(coefficients.len(), 6);
        assert_eq!(root.distinct_root_count, 1);
        assert!(
            select(coefficients, root.lower, root.upper, root.exact_root)
                .unwrap()
                .coincides_with(point)
                .unwrap()
        );
    }
    assert!(!positive.coincides_with(&negative).unwrap());
    assert_eq!(
        form(&positive, x())
            .add(&form(&negative, x()))
            .unwrap()
            .compare_to_real(&0.into())
            .unwrap(),
        Ordering::Equal
    );
    assert!(matches!(
        select(coefficients, (-1).into(), 1.into(), None),
        Err(ExactCurveError::Invalid { .. })
    ));
}

/// Prove 3z¹⁷ = a and recover the same selected parameter through a two-coordinate affine image.
#[test]
fn selected_coefficient_roots_keep_degree_seventeen_and_nonmonic_relations() {
    let a = form(&source(), x());
    let mut coefficients = vec![constant(0.into()); 18];
    coefficients[0] = a.scaled(&(-1).into()).unwrap();
    coefficients[17] = constant(3.into());
    let point = select(coefficients, 0.into(), 1.into(), None).unwrap();
    let mut power = vec![vec![]; 18];
    power[17] = vec![3.into()];
    assert_eq!(
        form(&point, BivariatePolynomial::new(power))
            .compare(&a)
            .unwrap(),
        Ordering::Equal
    );
    let parameter = form(&point, x()).parameter().unwrap();
    let image = parameter
        .affine_point(2.into(), 1.into(), 3.into(), (-1).into())
        .unwrap();
    zero(&image, p(&[&[-5, -2], &[3]]));
    assert_eq!(
        image
            .affine_form(q(1, 2), 0.into(), q(-1, 2))
            .parameter()
            .unwrap()
            .compare(&parameter)
            .unwrap(),
        Ordering::Equal
    );
}

/// Check a valid exact singleton and reject false singleton, boundary, reversed, empty, zero and constant selections.
#[test]
fn selected_coefficient_roots_check_exact_roots_and_invalid_selectors() {
    let a = form(&source(), x());
    let linear = vec![a.scaled(&(-1).into()).unwrap(), a.clone()];
    let exact = select(linear.clone(), 1.into(), 1.into(), Some(1.into())).unwrap();
    assert_eq!(
        form(&exact, x()).compare_to_real(&1.into()).unwrap(),
        Ordering::Equal
    );
    for result in [
        select(linear.clone(), 0.into(), 0.into(), Some(0.into())),
        select(linear.clone(), 0.into(), 2.into(), Some(1.into())),
        select(linear.clone(), 1.into(), 2.into(), None),
        select(linear.clone(), 2.into(), 0.into(), None),
        select(linear, 2.into(), 3.into(), None),
        select(vec![], 0.into(), 1.into(), None),
        select(
            vec![a.subtract(&a).unwrap()],
            0.into(),
            0.into(),
            Some(0.into()),
        ),
        select(vec![constant(1.into())], 0.into(), 1.into(), None),
    ] {
        assert!(matches!(result, Err(ExactCurveError::Invalid { .. })));
    }
}

/// Separate 1 and 1 + 10⁻¹² with disjoint isolators and prove the signed gap exactly.
#[test]
fn selected_coefficient_roots_distinguish_close_roots_without_tolerance() {
    let a = form(&source(), x());
    let epsilon = q(1, 1_000_000) * q(1, 1_000_000);
    let quarter = &epsilon * q(1, 4);
    let coefficients = vec![
        a.scaled(&(Real::one() + &epsilon)).unwrap(),
        a.scaled(&(Real::from(-2) - &epsilon)).unwrap(),
        a,
    ];
    let first = select(
        coefficients.clone(),
        Real::one() - &quarter,
        Real::one() + &quarter,
        None,
    )
    .unwrap();
    let second = select(
        coefficients,
        Real::one() + &epsilon - &quarter,
        Real::one() + &epsilon + &quarter,
        None,
    )
    .unwrap();
    assert_eq!(
        form(&first, x()).compare_to_real(&Real::one()).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        form(&second, x())
            .subtract(&form(&first, x()))
            .unwrap()
            .compare_to_real(&epsilon)
            .unwrap(),
        Ordering::Equal
    );
    assert!(!first.coincides_with(&second).unwrap());
}

/// Replay the original pole guard of a zero coefficient and retry the selected root after a zero-work budget refusal.
#[test]
fn selected_coefficient_roots_retain_zero_coefficient_guards_and_retry_after_exhaustion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let source: CurvePoint2 = Point2::from_values(0, 2).into();
    let guarded = source.rational_form(p(&[&[0]]), p(&[&[-1, 0, 1]])).unwrap();
    let coefficients = vec![constant((-1).into()), guarded, constant(1.into())];
    let point = select(coefficients.clone(), q(1, 2), q(3, 2), None).unwrap();
    let CurvePointDefinition2::SelectedPolynomialRoot {
        coefficients: retained,
        ..
    } = point.definition().unwrap()
    else {
        panic!("lost coefficient definitions")
    };
    assert_eq!(retained[1].denominator(), coefficients[1].denominator());
    assert!(
        CurvePoint2::from(Point2::from_values(0, 1))
            .rational_form(
                retained[1].numerator().clone(),
                retained[1].denominator().clone()
            )
            .is_err()
    );
    let limited = with_budget(WorkBudget::ZERO, || {
        assert!(
            matches!(select(coefficients.clone(), q(1, 2), q(3, 2), None), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted)
        );
    });
    assert!(limited.result.is_err());
    assert!(
        select(coefficients, q(1, 2), q(3, 2), None)
            .unwrap()
            .coincides_with(&point)
            .unwrap()
    );
}

/// Consume the replayed fourth root as a derivative parameter and check both graph-depth refusals in the authoring process.
#[cfg(feature = "svg")]
#[test]
fn selected_coefficient_roots_replay_in_a_fresh_process_and_feed_derivatives() {
    /// Read a saved coefficient-root line directly when checking the receiver in isolation.
    const INPUT: &str = "HYPERCURVE_SELECTED_COEFFICIENT_ROOT_REPLAY";
    /// Recover the coefficient source and both endpoints, then consume the selected abscissa as a derivative parameter.
    fn verify(text: &str) {
        let geometry = import_svg_document(text).unwrap();
        assert!(geometry.region().is_empty() && geometry.wires().is_empty());
        let [path] = geometry.paths() else {
            panic!("expected one coefficient-root path")
        };
        let [line] = path.curves() else {
            panic!("expected one line segment")
        };
        assert_eq!(line.family(), CurveFamily2::Line);
        assert!(
            line.end()
                .coincides_with(&Point2::from_values(1, 1).into())
                .unwrap(),
            "incorrect coefficient-line endpoint"
        );
        let point = line.start();
        zero(&point, y());
        let CurvePointDefinition2::SelectedPolynomialRoot { coefficients, root } =
            point.definition().unwrap()
        else {
            panic!("expected the retained selection over a coefficient field")
        };
        let [negative_a, linear, leading] = coefficients.as_slice() else {
            panic!("expected the original quadratic over the selected coefficient")
        };
        assert_eq!(root.distinct_root_count, 1);
        assert_eq!((root.lower, root.upper), (q(1, 2), q(3, 4)));
        let base = negative_a.source();
        let CurvePointDefinition2::PolynomialFiber { equation, .. } = base.definition().unwrap()
        else {
            panic!("expected the selected coefficient fiber")
        };
        assert_eq!(equation, p(&[&[0, 0, 0, 16], &[-1]]));
        assert!(base.coincides_with(&source()).unwrap());
        let a = form(base, x());
        assert_eq!(
            negative_a
                .compare(&a.scaled(&(-1).into()).unwrap())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(linear.compare_to_real(&0.into()).unwrap(), Ordering::Equal);
        assert_eq!(leading.compare_to_real(&1.into()).unwrap(), Ordering::Equal);
        let z = form(&point, x());
        assert_eq!(
            z.multiply(&z).unwrap().compare(&a).unwrap(),
            Ordering::Equal
        );
        // z²=a and 8a²=1; the positive selector determines the fourth root.
        zero(&point, p(&[&[-1], &[], &[], &[], &[8]]));
        assert_eq!(
            form(&point, x()).compare_to_real(&0.into()).unwrap(),
            Ordering::Greater
        );
        let parameter = form(&point, x()).parameter().unwrap();
        let curve = RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::new(q(1, 2), 0.into()),
                Point2::from_values(1, 1),
            ],
            vec![Real::one(); 3],
        )
        .unwrap();
        let derivative = Curve2::try_from(curve)
            .unwrap()
            .derivative_at(&parameter)
            .unwrap()
            .coordinate_image()
            .unwrap();
        assert_eq!(
            form(&derivative, x()).compare_to_real(&1.into()).unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            form(&derivative, y())
                .scaled(&q(1, 2))
                .unwrap()
                .compare(&form(&point, x()))
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        verify(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "selected_coefficient_roots_replay_in_a_fresh_process_and_feed_derivatives",
        || {
            let point = simple_root();
            let line = Curve2::try_line(point, Point2::from_values(1, 1).into()).unwrap();
            let geometry = SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![CurvePath2::try_new(vec![line]).unwrap()],
            );
            let text = export_svg_document(&geometry).unwrap();
            verify(&text);
            let limited = SvgOptions {
                max_point_definition_depth: 0,
                ..SvgOptions::default()
            };
            assert!(matches!(
                import_svg_document_with_options(&text, limited),
                Err(SvgError::SizeOverflow { .. })
            ));
            assert!(matches!(
                export_svg_document_with_options(&geometry, limited),
                Err(SvgError::SizeOverflow { .. })
            ));
            text
        },
        verify,
    );
}

/// Check selected endpoint identity and inverse similarity across strict, approximate and renewed strict evaluation.
#[test]
fn selected_coefficient_roots_survive_restriction_reversal_and_similarity() {
    let point = simple_root();
    let parameter = form(&point, x()).parameter().unwrap();
    let curve: Curve2 = RationalBezier2::try_new(
        vec![
            Point2::from_values(0, 0),
            Point2::new(q(1, 2), 0.into()),
            Point2::from_values(1, 1),
        ],
        vec![Real::one(); 3],
    )
    .unwrap()
    .try_into()
    .unwrap();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = evaluate_under(policy, || {
            let evaluated = curve.point_at(&parameter).unwrap();
            zero(&evaluated, p(&[&[0, -1], &[], &[1]]));
            let restricted = curve
                .restrict_source(
                    CurveParameterRange2::try_new(parameter.clone(), Real::one().into()).unwrap(),
                )
                .unwrap();
            assert!(restricted.start().coincides_with(&evaluated).unwrap());
            assert!(
                restricted
                    .reversed()
                    .unwrap()
                    .end()
                    .coincides_with(&evaluated)
                    .unwrap()
            );
            let transform = Similarity2::try_from_real_affine(
                0.into(),
                (-2).into(),
                2.into(),
                0.into(),
                1.into(),
                3.into(),
            )
            .unwrap();
            let moved = CurvePointDefinition2::Similarity {
                source: evaluated,
                transform,
            }
            .into_point()
            .unwrap();
            assert_eq!(
                moved
                    .affine_form(0.into(), q(1, 2), q(-3, 2))
                    .parameter()
                    .unwrap()
                    .compare(&parameter)
                    .unwrap(),
                Ordering::Equal
            );
            let replay = moved.definition().unwrap().into_point().unwrap();
            assert!(replay.coincides_with(&moved).unwrap());
            assert!(
                replay
                    .affine_form(0.into(), q(1, 2), q(-3, 2))
                    .parameter()
                    .unwrap()
                    .affine_point(1.into(), 0.into(), 0.into(), 0.into())
                    .unwrap()
                    .coincides_with(&point)
                    .unwrap()
            );
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}
