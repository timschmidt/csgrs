//! Check primitive content, degree admission, saturation and composition of local and global norms.

use super::*;
use crate::algebraic_fiber::tests::{rational, real, represented_root};

/// Remove a certified radical zero during content division and verify the surviving linear image
/// through public projection.
#[test]
fn primitive_local_image_content_accepts_policy_certified_zero_remainders() {
    let sqrt_two = real(2).sqrt().expect("positive square root");
    let sqrt_three = real(3).sqrt().expect("positive square root");
    let sum = &sqrt_two + &sqrt_three;
    let radical_zero =
        &sum * &sum - (real(5) + real(2) * real(6).sqrt().expect("positive square root"));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
        let image = vec![
            LocalFieldElement::from_polynomial(vec![Real::one(), Real::one()], &field)
                .expect("reduced first coefficient"),
            LocalFieldElement::from_polynomial(
                vec![Real::one() + radical_zero.clone(), Real::one()],
                &field,
            )
            .expect("reduced second coefficient"),
        ];

        let primitive = primitive_local_image_coefficients(image, &mut field)
            .expect("the exact common content should divide both coefficients")
            .expect("the image is not identically zero");
        assert_eq!(primitive, vec![vec![Real::one()], vec![Real::one()]]);
        assert_eq!(field.certainty, Certainty::Exact);

        // u = alpha and (1 + u)(1 + z) + radical_zero = 0 reduce to
        // the primitive image relation 1 + z = 0. Exercise the public
        // projection boundary, not only its local content helper.
        let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
        let image = BivariatePolynomial::new(vec![
            vec![Real::one() + radical_zero.clone(), Real::one()],
            vec![Real::one(), Real::one()],
        ]);
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 1,
                max_retained_degree: 2,
                max_image_degree_bound: 1,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.coefficients, vec![Real::one(), Real::one()]);
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Leave content division undecided when strict scalar predicates cannot certify a trigonometric
/// zero remainder.
#[test]
fn primitive_local_image_content_rejects_unsupported_zero_remainders() {
    let sine = real(1).sin();
    let cosine = real(1).cos();
    let unsupported_zero = &sine * &sine + &cosine * &cosine - Real::one();
    assert_eq!(unsupported_zero.zero_status(), ZeroKnowledge::Unknown);

    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        policy,
    );
    let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
    let image = vec![
        LocalFieldElement::from_polynomial(vec![Real::one(), Real::one()], &field)
            .expect("reduced first coefficient"),
        LocalFieldElement::from_polynomial(
            vec![Real::one() + unsupported_zero, Real::one()],
            &field,
        )
        .expect("reduced second coefficient"),
    ];

    assert_eq!(
        primitive_local_image_coefficients(image, &mut field),
        Err(LocalFieldError::Undecided)
    );
}

/// Project a cubic fiber of √2 under a quadratic image relation. Check the degree-six global
/// polynomial, the local relation and the degree-limit report.
#[test]
fn polynomial_fiber_image_projects_a_nonsquare_radical_relation_directly() {
    // alpha^2 = 2, u^3 = alpha, and z^2 = 1 + u^2 imply
    // (z^2 - 1)^3 - 2 = 0. The construction must eliminate the complete
    // tower without first representing the degree-six scalar u.
    let fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::zero(), Real::zero(), Real::one()],
        vec![real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![real(-1), Real::zero(), Real::one()],
        vec![Real::zero()],
        vec![real(-1)],
    ]);
    let expected = vec![
        real(-3),
        Real::zero(),
        real(3),
        Real::zero(),
        real(-3),
        Real::zero(),
        Real::one(),
    ];
    // Local primitive normalization is projective; alpha^2 reduces to 2
    // in the retained field before this relation is exported.
    let expected_retained = BivariatePolynomial::new(vec![vec![
        Real::one(),
        Real::zero(),
        real(-1),
        Real::zero(),
        Real::one(),
        Real::zero(),
        rational(-1, 3),
    ]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 6,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.fiber_degree, 3);
        assert_eq!(report.image_degree_bound, 6);
        assert_eq!(report.coefficients, expected);
        assert_eq!(report.retained_relation, Some(expected_retained.clone()));
        assert_eq!(report.certainty, Certainty::Exact);

        let retained = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 6,
            },
            policy,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert!(retained.coefficients.is_empty());
        assert_eq!(retained.retained_relation, Some(expected_retained.clone()));
        assert_eq!(retained.certainty, Certainty::Exact);

        let bounded = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 5,
            },
            policy,
        );
        assert_eq!(
            bounded.status,
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
        );
        assert_eq!(bounded.image_degree_bound, 6);
    }
}

/// Project the identity on the selected fiber and check that the local equation retains its
/// linear dependence on the base coordinate.
#[test]
fn polynomial_fiber_image_retains_base_parameter_axis() {
    // u=alpha and z=u must remain z-alpha over the selected base instead
    // of being flattened immediately to the global z^2-2 eliminant.
    let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let image = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let expected = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 1,
                max_retained_degree: 2,
                max_image_degree_bound: 1,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.retained_relation, Some(expected.clone()));
        assert!(report.coefficients.is_empty());
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Enforce the image degree limit after exact cancellation of a leading coefficient and preserve
/// the degree when zero has only terminal evidence.
#[test]
fn polynomial_fiber_image_trims_only_strictly_exact_zero_degree() {
    let positive = crate::test_support::exact_normal_positive();
    let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();
    let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let relation = |trailing| {
        BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::one(), trailing],
            vec![real(-1)],
        ])
    };
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        PredicatePolicy::STRICT,
    );
    let config = AlgebraicFiberPolynomialImageProjectionConfig {
        max_fiber_degree: 1,
        max_retained_degree: 2,
        max_image_degree_bound: 1,
    };

    assert_eq!(
        normalize_projective_image_polynomial(vec![Real::one(), normalized_zero.clone(),]),
        vec![Real::one()]
    );
    let retained = local_image_retained_relation(vec![
        vec![Real::one()],
        vec![Real::zero()],
        vec![normalized_zero.clone()],
    ])
    .unwrap();
    assert_eq!(retained.coefficients, vec![vec![Real::one()]]);

    let report = project_algebraic_fiber_polynomial_image(
        &fiber,
        CurveResultantParameter::First,
        &relation(normalized_zero),
        CurveResultantParameter::Second,
        &alpha,
        config,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberPolynomialImageProjectionStatus::Constructed
    );
    assert_eq!(report.image_degree_bound, 1);
    assert_eq!(
        report.coefficients,
        vec![real(-2), Real::zero(), Real::one()]
    );

    let terminal_zero = crate::test_support::terminal_zero();
    assert_eq!(
        normalize_projective_image_polynomial(vec![Real::one(), terminal_zero.clone()]).len(),
        2
    );
    assert_eq!(
        local_image_retained_relation(vec![
            vec![Real::one()],
            vec![Real::zero()],
            vec![terminal_zero.clone()],
        ])
        .unwrap()
        .coefficients[0]
            .len(),
        3
    );
    for trailing in [positive, terminal_zero] {
        let retained = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &relation(trailing),
            CurveResultantParameter::Second,
            &alpha,
            config,
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
        );
        assert_eq!(retained.image_degree_bound, 2);
    }
}

/// Remove a repeated zero-image component and verify its factor record and the remaining local
/// and global image relations.
#[test]
fn polynomial_fiber_image_saturates_an_identically_zero_source_conjugate() {
    // F=(u-alpha)(u-1)^2. The image G=(u-1)(z-u) vanishes for every z on
    // the unrelated repeated u=1 source component, so the raw resultant
    // is zero. Saturation must remove the whole primary component, retain
    // it explicitly, and project the residual selected image instead of
    // discarding every z root.
    let fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one(), real(-2), Real::one()],
        vec![real(-1), real(2), real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![Real::zero(), real(-1)],
        vec![Real::one(), Real::one()],
        vec![real(-1)],
    ]);
    let expected_factor = BivariatePolynomial::new(vec![vec![Real::one(), real(-2), Real::one()]]);
    let expected_retained = BivariatePolynomial::new(vec![
        vec![real(-2), real(-1)],
        vec![Real::one(), Real::one()],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let config = AlgebraicFiberPolynomialImageProjectionConfig {
            max_fiber_degree: 3,
            max_retained_degree: 2,
            max_image_degree_bound: 3,
        };
        let retained = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            config,
            policy,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(
            retained.identically_zero_fiber_factor,
            Some(expected_factor.clone())
        );
        assert_eq!(retained.retained_relation, Some(expected_retained.clone()));
        assert!(retained.coefficients.is_empty());
        assert_eq!(retained.certainty, Certainty::Exact);

        let global = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            config,
            policy,
        );
        assert_eq!(
            global.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(
            global.identically_zero_fiber_factor,
            Some(expected_factor.clone())
        );
        assert_eq!(global.retained_relation, Some(expected_retained.clone()));
        assert_eq!(
            global.coefficients,
            vec![real(-2), Real::zero(), Real::one()]
        );
        assert_eq!(global.certainty, Certainty::Exact);
    }
}

/// Saturate all four copies of a foreign fiber component that occurs only once in the content of
/// the image coefficients.
#[test]
fn polynomial_fiber_image_saturates_a_fourfold_multicoefficient_component() {
    // F=(u-alpha)(u-1)^4 and every z coefficient of G=(u-1)Q shares the
    // unrelated u=1 component. Saturation must remove all four source
    // multiplicities even though the image content contains it once.
    let fiber = BivariatePolynomial::new(vec![
        vec![real(0), real(1), real(-4), real(6), real(-4), real(1)],
        vec![real(-1), real(4), real(-6), real(4), real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![real(-1), real(-1), real(0), real(-1)],
        vec![real(1), real(0), real(-1), real(1)],
        vec![real(-1), real(1), real(1)],
        vec![real(1)],
    ]);
    let expected_factor =
        BivariatePolynomial::new(vec![vec![real(1), real(-4), real(6), real(-4), real(1)]]);
    let irreducible_retained = BivariatePolynomial::new(vec![
        vec![real(-3), real(1), real(2), real(-1)],
        vec![real(3), real(0), real(-1), real(1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (defining, lower, upper, expected_retained) in [
            (
                vec![real(-2), Real::zero(), Real::one()],
                Real::one(),
                real(2),
                irreducible_retained.clone(),
            ),
            (
                vec![real(6), real(-2), real(-3), real(1)],
                rational(7, 5),
                rational(3, 2),
                BivariatePolynomial::new(vec![
                    vec![real(-7), real(-1), real(0), real(-1)],
                    vec![real(3), real(0), real(-1), real(1)],
                    vec![real(2), real(1), real(1)],
                ]),
            ),
        ] {
            let alpha = represented_root(defining, lower, upper, policy);
            let report = project_algebraic_fiber_polynomial_image_relation(
                &fiber,
                CurveResultantParameter::First,
                &image,
                CurveResultantParameter::Second,
                &alpha,
                AlgebraicFiberPolynomialImageProjectionConfig {
                    max_fiber_degree: 5,
                    max_retained_degree: 3,
                    max_image_degree_bound: 15,
                },
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicFiberPolynomialImageProjectionStatus::Constructed
            );
            assert_eq!(
                report.identically_zero_fiber_factor,
                Some(expected_factor.clone())
            );
            assert_eq!(report.retained_relation, Some(expected_retained));
            assert!(report.coefficients.is_empty());
            assert_eq!(report.certainty, Certainty::Exact);
        }
    }
}

/// Compose degrees nine and fifteen and compare every coefficient of the resulting monic
/// degree-135 image with direct substitution.
#[test]
fn polynomial_fiber_image_preserves_a_degree_135_selected_tower() {
    let mut retained_polynomial = vec![Real::zero(); 10];
    retained_polynomial[0] = -rational(1, 2);
    retained_polynomial[9] = Real::one();
    let mut fiber_row = vec![Real::zero(); 16];
    fiber_row[15] = real(32_768);
    let fiber = BivariatePolynomial::new(vec![fiber_row, vec![real(-1)]]);
    let image = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let mut denominator = real(2);
    for _ in 0..9 {
        denominator *= real(32_768);
    }
    let expected_constant = -(Real::one() / denominator).unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            retained_polynomial.clone(),
            rational(9, 10),
            Real::one(),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 15,
                max_retained_degree: 9,
                max_image_degree_bound: 15,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.fiber_degree, 15);
        assert_eq!(report.image_degree_bound, 15);
        assert_eq!(report.coefficients.len(), 136);
        assert_eq!(report.coefficients[0], expected_constant);
        assert!(
            report.coefficients[1..135]
                .iter()
                .all(|coefficient| coefficient == &Real::zero())
        );
        assert_eq!(report.coefficients[135], Real::one());
        assert_eq!(report.certainty, Certainty::Exact);
    }
}
