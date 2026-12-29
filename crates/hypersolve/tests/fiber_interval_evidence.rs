//! Replay selected fiber points and intervals against exact scalar bounds.

use hyperreal::Real;
use hypersolve::{
    AlgebraicFiberRootCountStatus as Count, AlgebraicFiberRootIsolationConfig,
    AlgebraicFiberRootIsolationStatus as Isolation, AlgebraicFiberRootRefiner,
    AlgebraicRootRepresentation, BivariatePolynomial, CurveResultantParameter,
    IsolatedRootInterval, PredicatePolicy,
    count_bivariate_fiber_roots_at_algebraic_parameter as open_count,
    count_bivariate_fiber_roots_at_algebraic_parameter_closed as closed_count,
    count_bivariate_fiber_roots_at_algebraic_parameter_intervals as batch_count,
    isolate_bivariate_fiber_roots_at_algebraic_parameter as isolate,
};

include!("support/hidden_positive.rs");

/// The equation y=0 has one point at zero. Widening one bound by a positive
/// amount cannot preserve the refiner's exact-point encoding.
#[test]
fn approximate_equality_cannot_validate_a_malformed_fiber_point() {
    let base = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let axis = CurveResultantParameter::First;
    let equation = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let mut refiner =
            AlgebraicFiberRootRefiner::try_new(&equation, axis, &base, policy).unwrap();
        let point = IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::zero(),
            exact_root: Some(Real::zero()),
            distinct_root_count: 1,
        };
        let stale = IsolatedRootInterval {
            upper: hidden_positive(),
            ..point.clone()
        };
        let rejected = refiner.refine(&stale, 0);
        assert!(
            matches!(
                rejected.status,
                Isolation::InvalidEvidence | Isolation::Undecided
            ),
            "{rejected:?}"
        );
        assert!(rejected.intervals.is_empty());
        assert_eq!(refiner.refine(&point, 0).intervals, [point]);
    }
}

/// A zero-width closed interval owns its point once, including at a multiple
/// root. Consume a point produced by isolation on the same selected sheet.
#[test]
fn closed_fiber_count_consumes_an_isolated_point() {
    let base = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let axis = CurveResultantParameter::First;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let equation =
            BivariatePolynomial::new(vec![vec![Real::one(), Real::from(-2), Real::one()]]);
        let selected = isolate(
            &equation,
            axis,
            &base,
            &Real::zero(),
            &Real::one(),
            AlgebraicFiberRootIsolationConfig::default(),
            policy,
        );
        assert_eq!(selected.status, Isolation::Isolated);
        let [point] = selected.intervals.as_slice() else {
            panic!("expected the double root at one");
        };
        assert_eq!(point.exact_root, Some(Real::one()));
        let report = closed_count(&equation, axis, &base, &point.lower, &point.upper, policy);
        assert_eq!(
            (report.status, report.distinct_root_count),
            (Count::Counted, Some(1))
        );
        assert_eq!(report.sturm_sequence_length, 0);
        let zero = Real::zero();
        assert_eq!(
            closed_count(&equation, axis, &base, &zero, &zero, policy).distinct_root_count,
            Some(0)
        );
        let everywhere = BivariatePolynomial::new(vec![vec![zero.clone()]]);
        assert_eq!(
            closed_count(&everywhere, axis, &base, &zero, &zero, policy).status,
            Count::IdenticallyZeroFiber
        );
        assert_eq!(
            open_count(&equation, axis, &base, &zero, &zero, policy).status,
            Count::InvalidInterval
        );
    }
}

/// The interval from zero to 2⁻²⁰⁴⁸ has positive width. Unresolved scalar
/// order may block counting or isolation, but cannot prove malformed bounds.
#[test]
fn fiber_interval_order_requires_certified_comparisons() {
    let base = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let axis = CurveResultantParameter::First;
    let equation = BivariatePolynomial::new(vec![vec![Real::one()]]);
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let lower = Real::zero();
        let upper = hidden_positive();
        for report in [
            open_count(&equation, axis, &base, &lower, &upper, policy),
            closed_count(&equation, axis, &base, &lower, &upper, policy),
            batch_count(&equation, axis, &base, &[(&lower, &upper)], policy)
                .unwrap()
                .remove(0),
        ] {
            assert!(
                matches!(
                    (report.status, report.distinct_root_count),
                    (Count::Counted, Some(0)) | (Count::Undecided, None)
                ),
                "{report:?}"
            );
        }
        let report = isolate(
            &equation,
            axis,
            &base,
            &lower,
            &upper,
            AlgebraicFiberRootIsolationConfig::default(),
            policy,
        );
        assert!(
            matches!(report.status, Isolation::NoRoots | Isolation::Undecided),
            "{report:?}"
        );
        assert!(report.intervals.is_empty());
    }
}

/// Separating sqrt(2) from 3/2 requires narrowing the selected source on this
/// path. Both the local error and the enclosing budget must record denial.
#[test]
fn selected_field_and_fiber_count_preserve_a_denied_refinement() {
    use hypersolve::{
        AlgebraicField, AlgebraicRootValidationReport, AlgebraicRootValidationStatus, SymbolId,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    let base = AlgebraicRootRepresentation {
        symbol: SymbolId(0),
        constraint_index: 0,
        interval_index: 0,
        polynomial_coefficients: vec![Real::from(-2), Real::zero(), Real::one()],
        interval: IsolatedRootInterval {
            lower: Real::one(),
            upper: Real::from(2),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    let point = (Real::from(3) / Real::from(2)).unwrap();
    let equation =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![Real::from(-1)]]);
    let count = || {
        closed_count(
            &equation,
            CurveResultantParameter::First,
            &base,
            &point,
            &point,
            PredicatePolicy::STRICT,
        )
    };
    let no_work = WorkBudget {
        refinements: 0,
        promotions: 0,
    };
    let denied = with_budget(no_work, || {
        let report = count();
        assert_eq!(report.status, Count::BudgetExhausted);
        assert_eq!(report.distinct_root_count, None);
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(count().distinct_root_count, Some(0));
    let mut field = AlgebraicField::new(&base).unwrap();
    let value = field
        .rational_function(&base, vec![-point, Real::one()], vec![Real::one()])
        .unwrap();
    let denied = with_budget(no_work, || {
        assert_eq!(
            field.sign(&value),
            Err(hypersolve::AlgebraicFieldError::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert_eq!(field.sign(&value), Ok(std::cmp::Ordering::Less));
}

/// An already denied shared scope cannot publish a cheap algebraic result.
/// Fresh admission and a cached refiner must agree, and the next scope may retry.
#[test]
fn prior_exhaustion_survives_fiber_shortcuts() {
    use hypersolve::{
        AlgebraicFiberDiagonalDeflationStatus as Deflation,
        AlgebraicFiberRationalReductionStatus as Reduction, AlgebraicFiberSubresultantError,
        deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter as deflate,
        reduce_bivariate_rational_function_at_algebraic_parameter as reduce,
        subresultant_in_algebraic_fiber,
        work_budget::{WorkBudget, WorkKind, consume, with_budget},
    };
    let base = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let axis = CurveResultantParameter::First;
    let policy = PredicatePolicy::STRICT;
    let unit = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let y = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
    let point = base.interval.clone();
    let mut cached = AlgebraicFiberRootRefiner::try_new(&y, axis, &base, policy).unwrap();
    let products = || {
        (
            deflate(&y, axis, &base, policy),
            reduce(&y, &unit, &unit, axis, &base, policy),
            subresultant_in_algebraic_fiber(
                std::slice::from_ref(&unit),
                std::slice::from_ref(&unit),
                0,
                &y,
                &base,
            ),
        )
    };
    let denied = with_budget(WorkBudget::ZERO, || {
        assert!(consume(WorkKind::AlgebraicPromotion, 1).is_err());
        let (d, r, s) = products();
        assert_eq!(d.status, Deflation::BudgetExhausted);
        assert!(d.reduced_polynomial.is_none());
        assert_eq!(r.status, Reduction::BudgetExhausted);
        assert!(r.numerator_coefficients.is_empty() && r.denominator_coefficients.is_empty());
        assert_eq!(s, Err(AlgebraicFiberSubresultantError::BudgetExhausted));
        let isolated = cached.refine(&point, 0);
        assert_eq!(isolated.status, Isolation::BudgetExhausted);
        assert!(isolated.intervals.is_empty());
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    let (d, r, s) = products();
    assert_eq!((d.status, d.multiplicity), (Deflation::Deflated, 1));
    assert_eq!(r.status, Reduction::ReducedToRetainedField);
    assert!(s.is_ok());
    assert_eq!(cached.refine(&point, 0).intervals, [point]);
}

/// An exact zero by the sine addition identity, expressed without simplifying either side.
fn sine_addition_residual() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// A trigonometric identity gives the exact root zero. When strict replay
/// cannot certify its residual, field admission must preserve that uncertainty.
#[test]
fn unresolved_point_replay_does_not_disprove_a_selected_field() {
    use hypersolve::{AlgebraicField, AlgebraicFieldError};
    let zero = sine_addition_residual();
    let mut root = AlgebraicRootRepresentation::from_exact_value(&zero).unwrap();
    root.polynomial_coefficients = vec![Real::zero(), Real::one()];
    let field = AlgebraicField::new(&root);
    assert!(
        matches!(field, Ok(_) | Err(AlgebraicFieldError::Undecided)),
        "{field:?}"
    );
}

/// The sine addition formula supplies a true zero whose residual can be undecidable under
/// strict replay. A witnessed point at one on the same polynomial is provably invalid.
/// Exercise direct, refinement and difference comparison with the suspect operand on either side.
#[test]
fn root_comparisons_distinguish_unresolved_and_refuted_point_evidence() {
    use hypersolve::{
        AlgebraicRootComparisonStatus as Status, AlgebraicRootRefinementComparisonConfig,
        compare_algebraic_root_representations as compare,
        compare_algebraic_root_representations_by_difference as difference,
        compare_algebraic_root_representations_with_refinement as refine,
    };
    let known = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let zero = sine_addition_residual();
    for (point, valid) in [(zero, true), (Real::one(), false)] {
        let mut selected = AlgebraicRootRepresentation::from_exact_value(&point).unwrap();
        selected.polynomial_coefficients = known.polynomial_coefficients.clone();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let config = AlgebraicRootRefinementComparisonConfig {
                policy,
                ..Default::default()
            };
            for (left, right) in [(&known, &selected), (&selected, &known)] {
                let refined = refine(left, right, config.clone());
                let diff = difference(left, right, config.clone());
                assert_eq!(refined.refinement_rounds, 0);
                assert_eq!(diff.refinement.refinement_rounds, 0);
                assert!(diff.difference.is_none());
                for report in [
                    compare(left, right, policy),
                    refined.comparison,
                    diff.comparison,
                ] {
                    if valid {
                        assert!(
                            matches!(
                                (&report.status, report.ordering),
                                (Status::Undecided, None)
                                    | (
                                        Status::Compared | Status::SameRepresentation,
                                        Some(std::cmp::Ordering::Equal)
                                    )
                            ),
                            "{report:?}"
                        );
                    } else {
                        assert_eq!(
                            (report.status, report.ordering),
                            (Status::InvalidEvidence, None)
                        );
                    }
                }
            }
        }
    }
}

/// Keep the saved admission while replacing the equation with x=0. The sine
/// identity leaves its replay unresolved, while x=1 refutes it exactly.
fn replay_operands() -> [(AlgebraicRootRepresentation, bool); 2] {
    [(sine_addition_residual(), false), (Real::one(), true)].map(|(point, refuted)| {
        let mut root = AlgebraicRootRepresentation::from_exact_value(&point).unwrap();
        root.polynomial_coefficients = vec![Real::zero(), Real::one()];
        (root, refuted)
    })
}

/// Unary and binary arithmetic must propagate a failed strict replay before
/// publishing a scalar or an image, whichever operand carries the evidence.
#[test]
fn arithmetic_preserves_strict_replay_status() {
    use hypersolve::{
        AlgebraicRootArithmeticOp as Op, AlgebraicRootArithmeticStatus as Status,
        arithmetic_algebraic_root_representations as arithmetic,
    };
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    for (root, refuted) in replay_operands() {
        let expected = if refuted {
            Status::InvalidEvidence
        } else {
            Status::Undecided
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (left, right, op) in [
                (&root, None, Op::Negate),
                (&root, Some(&one), Op::Add),
                (&one, Some(&root), Op::Subtract),
                (&root, Some(&one), Op::Multiply),
                (&one, Some(&root), Op::Divide),
            ] {
                let report = arithmetic(left, right, op, policy);
                assert_eq!(report.status, expected, "{report:?}");
                assert!(report.exact_result.is_none() && report.result_representation.is_none());
            }
        }
    }
}

/// A unit denominator and constant numerator still require an admitted
/// source. Neither component can publish a sign on an unresolved selection.
#[test]
fn evaluation_preserves_strict_replay_status() {
    use hypersolve::{
        AlgebraicRootPolynomialEvaluationStatus as Polynomial,
        AlgebraicRootRationalEvaluationStatus as Quotient,
        evaluate_polynomial_at_algebraic_root as evaluate,
        evaluate_rational_expression_at_algebraic_root as divide,
    };
    for (root, refuted) in replay_operands() {
        let (polynomial, quotient) = if refuted {
            (Polynomial::InvalidEvidence, Quotient::InvalidEvidence)
        } else {
            (Polynomial::Undecided, Quotient::Undecided)
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = divide(&root, &[Real::zero()], &[Real::one()], policy);
            assert_eq!(result.status, quotient, "{result:?}");
            assert!(
                result.exact_value.is_none()
                    && result.interval_value.is_none()
                    && result.sign.is_none()
            );
            for component in [
                evaluate(&root, &[Real::one()], policy),
                result.numerator,
                result.denominator,
            ] {
                assert_eq!(component.status, polynomial);
                assert!(
                    component.exact_value.is_none()
                        && component.interval_value.is_none()
                        && component.sign.is_none()
                );
            }
        }
    }
}

/// Shared-denominator images propagate a failed source replay to every
/// component. If only the denominator sign is unresolved, the admitted
/// numerator retains its exact value.
#[test]
fn shared_denominator_images_preserve_strict_replay_status() {
    use hypersolve::{
        AlgebraicRootPolynomialEvaluationStatus as Polynomial,
        AlgebraicRootRationalImageStatus as Image, transform_algebraic_root_rational_images,
    };
    let one = [Real::one()];
    let zero = [Real::zero()];
    let numerators: [&[Real]; 2] = [&zero, &one];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (root, refuted) in replay_operands() {
            let (status, component) = if refuted {
                (Image::InvalidEvidence, Polynomial::InvalidEvidence)
            } else {
                (Image::Undecided, Polynomial::Undecided)
            };
            for image in transform_algebraic_root_rational_images(&root, numerators, &one, policy) {
                assert_eq!(image.status, status);
                assert!(image.representation.is_none() && image.quotient.is_none());
                for part in [image.evaluation.numerator, image.evaluation.denominator] {
                    assert_eq!(part.status, component);
                    assert!(
                        part.exact_value.is_none()
                            && part.interval_value.is_none()
                            && part.sign.is_none()
                    );
                }
            }
        }
        let admitted = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
        let denominator = [sine_addition_residual()];
        let images =
            transform_algebraic_root_rational_images(&admitted, numerators, &denominator, policy);
        for (image, expected) in images.into_iter().zip(numerators) {
            assert_eq!(image.status, Image::Undecided);
            assert!(image.representation.is_none());
            assert_eq!(
                image.evaluation.numerator.exact_value.as_ref(),
                Some(&expected[0])
            );
            assert_eq!(
                image.evaluation.denominator.exact_value.as_ref(),
                Some(&denominator[0])
            );
            assert!(image.evaluation.denominator.sign.is_none());
        }
    }
}

/// Reflection preserves mathematical existence. Its input replay must
/// distinguish an unresolved point equation from an exactly false one.
#[test]
fn affine_image_preserves_strict_replay_status() {
    use hypersolve::{
        AlgebraicRootAffineTransformStatus as Status, transform_algebraic_root_affine,
    };
    for (root, refuted) in replay_operands() {
        let expected = if refuted {
            Status::InvalidEvidence
        } else {
            Status::Undecided
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = transform_algebraic_root_affine(&root, -Real::one(), Real::zero(), policy);
            assert_eq!(report.status, expected, "{report:?}");
            assert!(report.representation.is_none());
        }
    }
}

/// A resultant, polynomial map, Möbius map and signed radical all need a
/// selected source before constructing an image. Replay both binary positions.
#[test]
fn constructed_images_preserve_strict_replay_status() {
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootBinaryTransformStatus as Binary,
        AlgebraicRootMobiusTransformStatus as Mobius,
        AlgebraicRootPolynomialImageStatus as Polynomial, AlgebraicRootSquareRootStatus as Radical,
        square_root_algebraic_root_representation, transform_algebraic_root_mobius,
        transform_algebraic_root_polynomial_image, transform_algebraic_roots_binary,
    };
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    for (root, refuted) in replay_operands() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let polynomial = transform_algebraic_root_polynomial_image(
                &root,
                &[Real::zero(), Real::zero(), Real::one()],
                policy,
            );
            let mobius = transform_algebraic_root_mobius(
                &root,
                Real::one(),
                Real::zero(),
                Real::one(),
                Real::one(),
                policy,
            );
            let radical = square_root_algebraic_root_representation(&root, 1);
            let (poly_status, mobius_status, radical_status, binary_status) = if refuted {
                (
                    Polynomial::InvalidEvidence,
                    Mobius::InvalidEvidence,
                    Radical::InvalidEvidence,
                    Binary::InvalidEvidence,
                )
            } else {
                (
                    Polynomial::Undecided,
                    Mobius::Undecided,
                    Radical::UndecidedEvidence,
                    Binary::Undecided,
                )
            };
            assert_eq!(polynomial.status, poly_status);
            assert_eq!(mobius.status, mobius_status);
            assert_eq!(radical.status, radical_status);
            for (left, right) in [(&root, &one), (&one, &root)] {
                let binary = transform_algebraic_roots_binary(
                    left,
                    right,
                    AlgebraicRootArithmeticOp::Add,
                    policy,
                );
                assert_eq!(binary.status, binary_status);
                assert!(binary.representation.is_none());
            }
            assert!(
                polynomial.representation.is_none()
                    && mobius.representation.is_none()
                    && radical.representation.is_none()
            );
        }
    }
}

/// The source tuple can contain a point with an unresolved residual on
/// either axis. Project y = x + u and distinguish it from a disproved
/// point before substituting even the independently certified zero.
#[test]
fn tensor_sources_preserve_strict_replay_status() {
    use hypersolve::{
        AlgebraicFiberProjectionStatus as Projection, AlgebraicTensorImageStatus as Image,
        DenseTensorPolynomial, project_selected_tensor_fiber_via_tagged_norm as project,
        represent_algebraic_tensor_image as image,
    };
    let relation = DenseTensorPolynomial::try_new(
        vec![2, 2, 2],
        [0, 1, -1, 0, -1, 0, 0, 0].map(Real::from).to_vec(),
    )
    .unwrap();
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    for (suspect, refuted) in replay_operands() {
        let (image_status, projection_status) = if refuted {
            (Image::InvalidSourceEvidence, Projection::InvalidEvidence)
        } else {
            (Image::Undecided, Projection::Undecided)
        };
        for tuple in [
            [suspect.clone(), zero.clone()],
            [zero.clone(), suspect.clone()],
        ] {
            let projection = project(&relation, &tuple);
            let result = image(&relation, &tuple, &zero.interval);
            assert_eq!(
                (&result.status, projection.status),
                (&image_status, projection_status)
            );
            assert_eq!(result.elimination_count, 0);
            assert!(result.failed_elimination.is_none() && result.representation.is_none());
            assert!(projection.coefficients.is_empty());
        }
    }
    let sources = [zero.clone(), zero.clone()];
    let retry = image(&relation, &sources, &zero.interval);
    assert_eq!(retry.status, Image::Transformed);
    assert_eq!(retry.elimination_count, 2);
    let value = retry.representation.unwrap();
    assert_eq!(value.exact_point_witness(), Some(&Real::zero()));
    assert!(value.has_valid_local_evidence());
    let projection = project(&relation, &sources);
    assert_eq!(projection.status, Projection::Constructed);
    assert!(projection.coefficients.iter().any(|c| !c.definitely_zero()));
    assert_eq!(
        Real::eval_poly(&projection.coefficients, &Real::zero()),
        Real::zero()
    );
}

/// Replay a selected source before constructing the dense equation y = x.
/// Both the one-shot enclosure and refinement must preserve a strict
/// predicate failure separately from an invalid payload.
#[test]
fn dense_value_sources_keep_uncertainty() {
    use hypersolve::{
        DenseTensorPolynomial,
        classification::{Classification, UncertaintyReason},
        represented_dense_value_refined as refine,
        represented_dense_value_with_coefficient_precision as enclose,
    };
    let x = DenseTensorPolynomial::try_new(vec![2, 1], vec![Real::zero(), Real::one()]).unwrap();
    for (root, refuted) in replay_operands() {
        let sources = [root];
        let expected = if refuted {
            UncertaintyReason::Unsupported
        } else {
            UncertaintyReason::Predicate
        };
        for value in [refine(&x, &sources), enclose(&x, &sources, -64)] {
            assert_eq!(value, Classification::Uncertain(expected));
        }
    }
}

/// Unknown and refuted point equations must remain distinguishable
/// through scalar and image boxes, affine substitution, ratio selection
/// and admission of a recursive field. A zero grid still needs replay.
#[test]
fn dense_enclosures_replay_sources_before_stored_zero() {
    use hypersolve::{
        DenseTensorPolynomial,
        classification::{Classification, UncertaintyReason},
        dense_image_interval, dense_polynomial_interval, dense_substitute_affinely_related_sources,
        recursive_quadratic_field::RecursiveQuadraticField,
        represented_tensor_ratio,
    };
    let zero = DenseTensorPolynomial::try_new(vec![1], vec![Real::zero()]).unwrap();
    let image = DenseTensorPolynomial::try_new(vec![1, 1], vec![Real::zero()]).unwrap();
    let one = DenseTensorPolynomial::try_new(vec![1, 1], vec![Real::one()]).unwrap();
    for (source, refuted) in replay_operands() {
        let tuple = [source];
        let reason = if refuted {
            UncertaintyReason::Unsupported
        } else {
            UncertaintyReason::Predicate
        };
        assert_eq!(
            dense_polynomial_interval(&zero, &tuple, Default::default()),
            Err(reason)
        );
        assert_eq!(
            dense_image_interval(&image, &tuple, Default::default()),
            Err(reason)
        );
        assert_eq!(
            dense_substitute_affinely_related_sources(zero.clone(), &tuple),
            Err(reason)
        );
        assert_eq!(
            represented_tensor_ratio(&image, &one, &tuple),
            Classification::Uncertain(reason)
        );
        let field = RecursiveQuadraticField::base(tuple.to_vec(), zero.clone(), zero.clone());
        if refuted {
            assert!(matches!(field, Classification::Decided(None)));
        } else {
            assert!(matches!(
                field,
                Classification::Uncertain(UncertaintyReason::Predicate)
            ));
        }
    }
}
