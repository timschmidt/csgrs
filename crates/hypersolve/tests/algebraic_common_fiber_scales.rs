//! Check a selected common ordinate under exact equation scaling and
//! perturbation. Revalidate root ownership when entering a field, projecting
//! or reflecting a selection, even when the supplied status says it is valid.

use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::Real;
use hypersolve::algebraic::{
    AlgebraicRootArithmeticOp, AlgebraicRootArithmeticStatus, AlgebraicRootRepresentation,
    AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    arithmetic_algebraic_root_representations, validate_algebraic_root_representation,
};
use hypersolve::algebraic_fiber::{
    AlgebraicFiberProjectionStatus, AlgebraicFiberRootCountStatus, AlgebraicField,
    AlgebraicFieldError, count_bivariate_common_fiber_roots_at_algebraic_parameter,
    project_bivariate_fiber_at_algebraic_parameter,
};
use hypersolve::root_isolation::IsolatedRootInterval;
use hypersolve::symbolic::SymbolId;
use hypersolve::{BivariatePolynomial, CurveResultantParameter};

/// Construct an exact rational test coefficient with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Select the abscissa shared by the parabola and quintic in (3/5, 7/10].
/// Substitution gives y = (x − 5)/(x² + 5), so the common ordinate is negative.
/// The eliminant changes sign and has positive derivative throughout this interval.
fn retained_root() -> AlgebraicRootRepresentation {
    // Eliminating y from y^2=x and y^5+5y+5=x gives this equation.
    // Its unique root in (3/5,7/10) has the negative common ordinate.
    let mut root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![
            (-25).into(),
            35.into(),
            (-1).into(),
            10.into(),
            0.into(),
            1.into(),
        ],
        interval: IsolatedRootInterval {
            lower: q(3, 5),
            upper: q(7, 10),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert!(root.is_valid());
    root
}

/// Multiply the second equation by the supplied nonzero constant and require one exact negative common ordinate.
fn check_count(scale: Real) {
    let root = retained_root();
    let g = BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]);
    let f = BivariatePolynomial::new(vec![
        vec![
            Real::from(5) * &scale,
            Real::from(5) * &scale,
            0.into(),
            0.into(),
            0.into(),
            scale.clone(),
        ],
        vec![-scale],
    ]);
    let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
        &g,
        &f,
        CurveResultantParameter::First,
        &root,
        &(-1).into(),
        &q(-1, 2),
        PredicatePolicy::STRICT,
    );
    assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(report.certainty, Certainty::Exact);
    assert_eq!(report.distinct_root_count, Some(1));
}

/// Establish the rational unit-scale control for the selected negative ordinate.
#[test]
fn unscaled_quintic_common_fiber_is_exact() {
    check_count(Real::one());
}

/// Scale all quintic coefficients by the fifth power of the real seventh root of two.
#[test]
fn common_fiber_count_preserves_algebraic_constant_scaling() {
    let s = Real::from(2).root_n(7).unwrap();
    let square = &s * &s;
    let fourth = &square * &square;
    let fifth = &fourth * &s;
    check_count(fifth);
}

/// Pull the world quintic back under seventh-root scaling, with an optional perturbation of its leading coefficient.
fn composed_scaled_quintic(delta: Real) -> BivariatePolynomial {
    use hypersolve::bivariate_arithmetic::bivariate_compose;
    let s = Real::from(2).root_n(7).unwrap();
    let square = &s * &s;
    let fourth = &square * &square;
    let fifth = &fourth * &s;
    let world = BivariatePolynomial::new(vec![
        vec![
            Real::from(5) * &fifth,
            Real::from(5) * &fourth,
            0.into(),
            0.into(),
            0.into(),
            Real::one() + delta,
        ],
        vec![-fourth],
    ]);
    let x = BivariatePolynomial::new(vec![vec![], vec![s.clone()]]);
    let y = BivariatePolynomial::new(vec![vec![0.into(), s]]);
    bivariate_compose(&world, &x, &y).unwrap()
}

/// Count distinct common ordinates in the negative test interval at the retained quintic abscissa.
fn check_composed_count(f: BivariatePolynomial, count: usize) {
    let g = BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]);
    let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
        &g,
        &f,
        CurveResultantParameter::First,
        &retained_root(),
        &(-1).into(),
        &q(-1, 2),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberRootCountStatus::Counted,
        "{report:?}"
    );
    assert_eq!(report.certainty, Certainty::Exact);
    assert_eq!(report.distinct_root_count, Some(count));
}

/// Recover the common ordinate after constructing scaled coefficients by polynomial composition.
#[test]
fn common_fiber_count_preserves_composed_seventh_root_scale() {
    check_composed_count(composed_scaled_quintic(Real::zero()), 1);
}

/// Require the common root to disappear for both signs of a nonzero leading-coefficient perturbation.
#[test]
fn common_fiber_count_keeps_nearby_distinct_composed_equations() {
    let unit = q(1, 1 << 20);
    let delta = &unit * &unit * &unit * &unit;
    // At the retained negative common ordinate, changing just the leading
    // coefficient adds delta*s^5*y^5 != 0. The original shared root is lost.
    for delta in [delta.clone(), -delta] {
        check_composed_count(composed_scaled_quintic(delta), 0);
    }
}

/// Exchange the coordinate axes and equation order after applying a negative equation scale.
#[test]
fn common_fiber_count_keeps_signed_scales_and_transposed_parameters() {
    use hypersolve::bivariate_arithmetic::{bivariate_scale, bivariate_swap_parameters};
    let f = bivariate_scale(composed_scaled_quintic(Real::zero()), &(-3).into());
    let g = BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]);
    let f = bivariate_swap_parameters(&f).unwrap();
    let g = bivariate_swap_parameters(&g).unwrap();
    // The exchanged parabola is x² − y. Swapping must pad its ragged rows.
    assert_eq!(
        g.coefficients,
        [
            vec![Real::zero(), -Real::one()],
            vec![Real::zero(), Real::zero()],
            vec![Real::one(), Real::zero()],
        ]
    );
    for (first, second) in [(&f, &g), (&g, &f)] {
        let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            first,
            second,
            CurveResultantParameter::Second,
            &retained_root(),
            &(-1).into(),
            &q(-1, 2),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberRootCountStatus::Counted,
            "{report:?}"
        );
        assert_eq!(report.certainty, Certainty::Exact);
        assert_eq!(report.distinct_root_count, Some(1));
    }
}

/// Preserve a factor that vanishes only on the selected fiber and reject a displaced abscissa selector.
#[test]
fn common_fiber_count_preserves_vanishing_parameter_factors_and_selector_validation() {
    use hypersolve::bivariate_arithmetic::bivariate_multiply;
    let root = retained_root();
    let factor = BivariatePolynomial::new(
        root.polynomial_coefficients
            .iter()
            .cloned()
            .map(|c| vec![c])
            .collect(),
    );
    let vanished = bivariate_multiply(&composed_scaled_quintic(Real::zero()), &factor);
    let g = BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]);
    // The second equation is identically zero on this selected fiber. Keep
    // the negative root of g even though its positive root is outside the box.
    let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
        &g,
        &vanished,
        CurveResultantParameter::First,
        &root,
        &(-1).into(),
        &q(-1, 2),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberRootCountStatus::Counted,
        "{report:?}"
    );
    assert_eq!(report.certainty, Certainty::Exact);
    assert_eq!(report.distinct_root_count, Some(1));
    let mut invalid = root;
    invalid.interval.lower = 2.into();
    invalid.interval.upper = 3.into();
    let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
        &g,
        &vanished,
        CurveResultantParameter::First,
        &invalid,
        &(-1).into(),
        &q(-1, 2),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberRootCountStatus::InvalidEvidence
    );
}

/// Replace the polynomial and bounds of an interval-only selection and recompute its validation report.
fn revalidated_root(
    coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
) -> AlgebraicRootRepresentation {
    let mut root = retained_root();
    root.polynomial_coefficients = coefficients;
    root.interval.lower = lower;
    root.interval.upper = upper;
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    root
}

/// Require structural admission of a proper interval before testing its independently claimed root count.
fn declared_root(coefficients: Vec<Real>, lower: Real, upper: Real) -> AlgebraicRootRepresentation {
    let root = revalidated_root(coefficients, lower, upper);
    assert_eq!(root.validation.status, AlgebraicRootValidationStatus::Valid);
    root
}

/// Reject empty and nonunit selections at field admission and fiber counting across policy changes.
#[test]
fn selected_root_replay_rejects_empty_and_multiple_isolators() {
    let unit = q(1, 1 << 20);
    let delta = &unit * &unit * &unit * &unit;
    let invalid = [
        declared_root(vec![(-1).into(), 0.into(), 1.into()], (-2).into(), 2.into()),
        declared_root(vec![1.into(), (-2).into(), 1.into()], (-2).into(), 0.into()),
        declared_root(
            vec![-Real::from(2).sqrt().unwrap(), 0.into(), 1.into()],
            2.into(),
            3.into(),
        ),
        declared_root(vec![-Real::pi(), 1.into()], 4.into(), 5.into()),
        declared_root(
            vec![Real::one() + &delta, -Real::from(2) - delta, 1.into()],
            0.into(),
            2.into(),
        ),
        declared_root(vec![(-1).into(), 1.into()], 1.into(), 2.into()),
    ];
    let constant = BivariatePolynomial::new(vec![vec![1.into()]]);
    for root in invalid {
        assert_eq!(
            AlgebraicField::new(&root).err(),
            Some(AlgebraicFieldError::InvalidEvidence)
        );
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &constant,
                &constant,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::one(),
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicFiberRootCountStatus::InvalidEvidence
            );
        }
    }
}

/// Count roots of constant fiber equations after admitting upper endpoints, repeated roots and exact nonrational coefficients.
#[test]
fn selected_root_replay_preserves_owned_endpoints_repetitions_and_exact_coefficients() {
    let valid = [
        // Zero is excluded; the upper endpoint one is owned.
        declared_root(vec![0.into(), (-1).into(), 1.into()], 0.into(), 1.into()),
        declared_root(vec![1.into(), (-2).into(), 1.into()], 0.into(), 2.into()),
        declared_root(
            vec![-Real::from(2).sqrt().unwrap(), 0.into(), 1.into()],
            1.into(),
            2.into(),
        ),
        declared_root(vec![-Real::pi(), 1.into()], 3.into(), 4.into()),
    ];
    let constant = BivariatePolynomial::new(vec![vec![1.into()]]);
    for root in valid {
        assert!(hypersolve::algebraic_fiber::AlgebraicField::new(&root).is_ok());
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &constant,
                &constant,
                CurveResultantParameter::First,
                &root,
                &Real::zero(),
                &Real::one(),
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicFiberRootCountStatus::Counted,
                "{report:?}"
            );
            assert_eq!(report.certainty, Certainty::Exact);
            assert_eq!(report.distinct_root_count, Some(0));
        }
    }
}

/// Verify uncached singleton membership for rational, radical and symbolic points at two admission boundaries.
#[test]
fn selected_root_replay_checks_uncached_singleton_membership() {
    let constant = BivariatePolynomial::new(vec![vec![1.into()]]);
    for point in [q(1, 2), Real::from(2).sqrt().unwrap(), Real::pi()] {
        let neighbor = &point + Real::one();
        let coefficients = vec![&point * &neighbor, -(&point + &neighbor), Real::one()];
        for (selected, valid) in [(point.clone(), true), (&point + Real::from(2), false)] {
            let mut root = revalidated_root(coefficients.clone(), selected.clone(), selected);
            assert_eq!(
                root.validation.status,
                if valid {
                    AlgebraicRootValidationStatus::Valid
                } else {
                    AlgebraicRootValidationStatus::WitnessDoesNotSatisfyPolynomial
                }
            );
            // Replay must also reject the same non-root when the caller supplies a stale success.
            root.validation = AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            };
            let field = AlgebraicField::new(&root);
            if valid {
                assert!(field.is_ok(), "{field:?}");
            } else {
                assert_eq!(field.err(), Some(AlgebraicFieldError::InvalidEvidence));
            }
            let projection = project_bivariate_fiber_at_algebraic_parameter(
                &constant,
                CurveResultantParameter::First,
                &root,
                8,
            );
            assert_eq!(
                projection.status,
                if valid {
                    AlgebraicFiberProjectionStatus::Constructed
                } else {
                    AlgebraicFiberProjectionStatus::InvalidEvidence
                }
            );
        }
    }
}

/// Keep the rootless quadratic as a structural substitution and require field admission to reject both payloads.
#[test]
fn structural_negation_does_not_certify_a_selected_field() {
    // Preserve the original structural-negation generator's minimized case.
    // x^2 + 7 has no real root, before or after reflecting (0, 1].
    let root = declared_root(vec![7.into(), 0.into(), 1.into()], 0.into(), 1.into());
    let report = arithmetic_algebraic_root_representations(
        &root,
        None,
        AlgebraicRootArithmeticOp::Negate,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        report.status,
        AlgebraicRootArithmeticStatus::ComputedRepresentation
    );
    let reflected = report.result_representation.unwrap();
    assert_eq!(
        reflected.polynomial_coefficients,
        root.polynomial_coefficients
    );
    assert_eq!(reflected.interval.lower, Real::from(-1));
    assert_eq!(reflected.interval.upper, Real::zero());
    for candidate in [&root, &reflected] {
        assert_eq!(
            AlgebraicField::new(candidate).err(),
            Some(AlgebraicFieldError::InvalidEvidence)
        );
    }
}

/// Negate proper half-open and singleton selections and consume each image as a new field.
/// Endpoint roots on either side must keep their original ownership.
#[test]
fn negation_preserves_the_selected_root_through_field_admission() {
    for (polynomial, lower, upper, expected) in [
        (vec![0.into(), (-1).into(), 1.into()], 0, 1, Real::from(-1)),
        (
            vec![0.into(), (-2).into(), 0.into(), 1.into()],
            0,
            2,
            -Real::from(2).sqrt().unwrap(),
        ),
        (vec![1.into(), (-2).into(), 1.into()], 0, 1, Real::from(-1)),
        (vec![(-2).into(), 1.into()], 2, 2, Real::from(-2)),
    ] {
        let source = declared_root(polynomial, lower.into(), upper.into());
        AlgebraicField::new(&source).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = arithmetic_algebraic_root_representations(
                &source,
                None,
                AlgebraicRootArithmeticOp::Negate,
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicRootArithmeticStatus::ComputedRepresentation
            );
            let image = report.result_representation.unwrap();
            let mut field = AlgebraicField::new(&image).unwrap();
            let residual = field
                .rational_function(
                    &image,
                    vec![-expected.clone(), Real::one()],
                    vec![Real::one()],
                )
                .unwrap();
            assert_eq!(
                field.sign(&residual).unwrap(),
                std::cmp::Ordering::Equal,
                "{image:?}"
            );
        }
    }
}

/// Reversing ownership must reject both a foreign lower root alone and two owned roots.
#[test]
fn negation_rejects_nonunit_boundary_selections() {
    for coefficients in [
        vec![0.into(), 1.into()],
        vec![2.into(), (-3).into(), 1.into()],
    ] {
        let root = declared_root(coefficients, 0.into(), 2.into());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = arithmetic_algebraic_root_representations(
                &root,
                None,
                AlgebraicRootArithmeticOp::Negate,
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicRootArithmeticStatus::InvalidEvidence
            );
            assert!(report.result_representation.is_none());
        }
    }
}

/// Deny the bisection needed to exclude a foreign lower root, then retry the same payload.
#[test]
fn negation_reports_refinement_exhaustion_before_publishing() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let root = declared_root(
        vec![0.into(), (-2).into(), 0.into(), 1.into()],
        0.into(),
        2.into(),
    );
    let negate = || {
        arithmetic_algebraic_root_representations(
            &root,
            None,
            AlgebraicRootArithmeticOp::Negate,
            PredicatePolicy::STRICT,
        )
    };
    let denied = with_budget(WorkBudget::ZERO, || {
        let report = negate();
        assert_eq!(
            report.status,
            AlgebraicRootArithmeticStatus::BudgetExhausted
        );
        assert!(report.result_representation.is_none());
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let image = with_budget(WorkBudget::UNLIMITED, negate)
        .result
        .unwrap()
        .result_representation
        .unwrap();
    AlgebraicField::new(&image).unwrap();
}

/// For p = 2³¹−1 the first modular image sees x²=0, where x has no inverse.
/// In characteristic zero, 1/α = α/p on both real sheets of α²=p.
#[test]
fn a_bad_modular_image_does_not_remove_a_selected_field_inverse() {
    let p = i32::MAX;
    for (lower, upper, sign) in [
        (46340, 46341, std::cmp::Ordering::Greater),
        (-46341, -46340, std::cmp::Ordering::Less),
    ] {
        let root = declared_root(
            vec![(-p).into(), 0.into(), 1.into()],
            lower.into(),
            upper.into(),
        );
        let mut field = AlgebraicField::new(&root).unwrap();
        let inverse = field
            .rational_function(&root, vec![1.into()], vec![0.into(), 1.into()])
            .unwrap();
        let expected = field
            .rational_function(&root, vec![0.into(), q(1, p)], vec![1.into()])
            .unwrap();
        let residual = field.subtract(&inverse, &expected).unwrap();
        assert_eq!(field.sign(&inverse).unwrap(), sign);
        assert_eq!(field.sign(&residual).unwrap(), std::cmp::Ordering::Equal);
    }
}
