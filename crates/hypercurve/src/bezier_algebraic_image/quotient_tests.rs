//! Resource refusals in selected rational points and successive quotient derivatives.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::test_support::{after_denial, decided, decided_ok, sqrt_half_parameter};
use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

/// The unit-weight quadratic (2t², 4t²) has point (1, 2) at the
/// positive root of 2t² = 1 and constant second derivative (4, 8).
fn quadratic() -> RationalQuadraticBezier2 {
    RationalQuadraticBezier2::try_new(pt!(0, 0), pt!(0, 0), pt!(2, 4), r!(1), r!(1), r!(1)).unwrap()
}

/// Distinguish a missing optional chart from refusal even after the
/// first successful projection. The warm retry needs no more work.
#[test]
fn resolved_image() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let image = RationalBezierAlgebraicPointImage2::from_parametric_source(
            RationalBezier2::try_from(&quadratic()).unwrap(),
            sqrt_half_parameter(),
            &policy,
        )
        .unwrap();
        let query = || image.resolved(&policy);
        let warm = decided(query()).unwrap();
        assert_eq!(warm.exact_point(&policy).unwrap(), Some(pt!(1, 2)));
        after_denial(|| {
            assert!(matches!(
                query(),
                Classification::Uncertain(BudgetExhausted)
            ))
        });
        let retry = decided(with_budget(WorkBudget::ZERO, query).result.unwrap()).unwrap();
        assert!(warm.shares_storage(retry));
    }
}

/// Cache both the specialized conic and its general rational counterpart.
/// The same evidence is available again once the failed scope has ended.
fn check_cache<T: std::fmt::Debug + PartialEq>(query: impl Fn() -> CurveResult<Classification<T>>) {
    let expected = decided_ok(query());
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(BudgetExhausted))
        ))
    });
    assert_eq!(
        decided_ok(with_budget(WorkBudget::ZERO, query).result.unwrap()),
        expected
    );
}

/// Even a projected conic point cannot be published in a refused operation.
#[test]
fn cached_conic_point() {
    let curve = quadratic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        check_cache(|| curve.point_at_algebraic_parameter(&root, &policy));
    }
}

/// The promoted representation observes the same rule as the conic.
#[test]
fn cached_general_point() {
    let curve = RationalBezier2::try_from(&quadratic()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        check_cache(|| curve.point_at_algebraic_parameter(&root, &policy));
    }
}

/// The conic cache must not bypass the earlier work refusal.
#[test]
fn cached_conic_jet() {
    let curve = quadratic();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        check_cache(|| curve.derivatives_at_algebraic_parameter(&root, 2, &policy));
    }
}

/// A cached derivative prefix has the same resource contract as a fresh one.
#[test]
fn cached_general_jet() {
    let curve = RationalBezier2::try_from(&quadratic()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        check_cache(|| curve.derivatives_at_algebraic_parameter(&root, 2, &policy));
    }
}

/// A stored scalar comparison still belongs to its active work scope.
#[test]
fn projected_axis() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let image =
            decided_ok(quadratic().point_at_algebraic_parameter(&sqrt_half_parameter(), &policy));
        let compare = || image.coordinate_order_to_real(false, &r!(2), &policy);
        after_denial(|| assert_eq!(compare(), Ok(Classification::Uncertain(BudgetExhausted))));
        assert_eq!(decided_ok(compare()), Ordering::Equal);
    }
}

/// At zero, the k-th derivative of 1/(1+t) is (-1)^k k!.
/// The other coordinate t/(1+t) has the opposite derivatives.
fn jet(
    mut reduce: impl FnMut(Vec<Real>) -> Result<Vec<Real>, ()>,
    image: impl FnMut(RationalTangentPolynomials) -> Result<Classification<(Real, Real)>, ()>,
) -> Classification<Vec<(Real, Real)>> {
    map_rational_derivatives_from_power_basis(
        vec![r!(1)],
        vec![r!(0), r!(1)],
        vec![r!(1), r!(1)],
        4,
        |v| reduce(v).map(Classification::Decided),
        image,
    )
    .unwrap()
}

/// Evaluate each homogeneous derivative at zero using the original weight.
fn constant(image: RationalTangentPolynomials) -> Result<Classification<(Real, Real)>, ()> {
    assert_eq!(image.denominator[0], r!(1));
    Ok(Classification::Decided((
        image.dx_numerator[0].clone(),
        image.dy_numerator[0].clone(),
    )))
}

/// Refusing a reduction must stop before image creation even if the
/// reducer returns its unchanged input as a geometric fallback.
#[test]
fn reduction_refusal() {
    let refused = with_budget(WorkBudget::ZERO, || {
        let answer = jet(
            |v| {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                Ok(v)
            },
            |_| panic!("image after refused reduction"),
        );
        assert_eq!(answer, Classification::Uncertain(BudgetExhausted));
    });
    assert!(refused.result.is_err());
    assert_eq!(
        decided(jet(Ok, constant)),
        vec![
            (r!(-1), r!(1)),
            (r!(2), r!(-2)),
            (r!(-6), r!(6)),
            (r!(24), r!(-24))
        ]
    );
}

/// A denial during either an early or the last image withholds the
/// complete jet. A storage refusal has the same all-or-nothing rule.
#[test]
fn image_refusal() {
    for stop in [1, 4] {
        let mut count = 0;
        let refused = with_budget(WorkBudget::ZERO, || {
            let answer = jet(Ok, |image| {
                count += 1;
                if count == stop {
                    consume(WorkKind::RootRefinement, 1).unwrap_err();
                }
                constant(image)
            });
            assert_eq!(answer, Classification::Uncertain(BudgetExhausted));
        });
        assert_eq!(count, stop);
        assert!(refused.result.is_err());
        let mut count = 0;
        assert_eq!(
            jet(Ok, |image| {
                count += 1;
                if count == stop {
                    return Ok(Classification::Uncertain(StorageUnavailable));
                }
                constant(image)
            }),
            Classification::Uncertain(StorageUnavailable)
        );
        assert_eq!(count, stop);
        assert_eq!(decided(jet(Ok, constant))[3], (r!(24), r!(-24)));
    }
}

/// Exercise the exact dimension calculation without forging oversized slices
/// or attempting a large allocation. A zero polynomial needs no product slots.
#[test]
fn product_dimensions() {
    for sizes in [
        [(usize::MAX, 2), (1, 1)],
        [(2, 3), (2, usize::MAX)],
        [(1, isize::MAX as usize), (0, 0)],
    ] {
        assert_eq!(
            quotient::product_buffer(&sizes),
            Classification::Uncertain(StorageUnavailable)
        );
    }
    assert!(
        decided(quotient::product_buffer(&[
            (0, usize::MAX),
            (usize::MAX, 0)
        ]))
        .is_empty()
    );
    assert_eq!(
        decided(quotient::product_buffer(&[(3, 2), (2, 4)])),
        vec![r!(0); 5]
    );
}

/// The zero derivative of a constant has no coefficient slots. Preserve
/// the other term in both the determinant and the dot product, even
/// when its polynomial has more slots than the initial product.
#[test]
fn unequal_products() {
    let y = [r!(2), r!(-1)];
    let u = [r!(3), r!(1), r!(2)];
    let v = [r!(-1), r!(2)];
    assert_eq!(
        decided(quotient::bilinear(&[], &y, &u, &v, false)),
        vec![r!(-6), r!(1), r!(-3), r!(2)]
    );
    assert_eq!(
        decided(quotient::bilinear(&[], &y, &u, &v, true)),
        vec![r!(-2), r!(5), r!(-2)]
    );
    assert_eq!(
        decided(quotient::bilinear(&u, &v, &[], &y, false)),
        vec![r!(6), r!(-1), r!(3), r!(-2)]
    );
}

/// Neither overflowing the order count nor refusing the field's temporary
/// storage can authorize a lower-order prefix or even the first image.
#[test]
fn refused_workspace() {
    for order in [usize::MAX, usize::MAX - 1, 2] {
        let mut reductions = 0;
        let result = map_rational_derivatives_from_power_basis::<Real, ()>(
            vec![r!(1)],
            vec![r!(0)],
            vec![r!(1)],
            order,
            |_| {
                reductions += 1;
                Ok(Classification::Uncertain(StorageUnavailable))
            },
            |_| panic!("image built from an incomplete selection"),
        );
        assert_eq!(result, Ok(Classification::Uncertain(StorageUnavailable)));
        assert_eq!(reductions, usize::from(order == 2));
    }
}

/// A cancellation observed after the second image must withhold both
/// results and suppress the third call. The next scope starts clean.
#[test]
fn cancelled_jet() {
    use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};
    let token = CancellationToken::new();
    let mut calls = 0;
    let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let result = jet(Ok, |image| {
            calls += 1;
            if calls == 2 {
                token.cancel();
            }
            constant(image)
        });
        assert_eq!(result, Classification::Uncertain(BudgetExhausted));
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(calls, 2);
    assert_eq!(decided(jet(Ok, constant))[2], (r!(-6), r!(6)));
}

/// A short cache hit cannot replace the longer derivative sequence.
/// A failed extension must leave the cached second derivative usable.
#[test]
fn cached_prefix() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let curve = quadratic();
        let root = sqrt_half_parameter();
        let derivatives = |n| curve.derivatives_at_algebraic_parameter(&root, n, &policy);
        // Even the first derivative must remain unpublished if its
        // successor cannot acquire its final shared owner.
        let refused = crate::storage::interrupt_owner::<RationalBezierAlgebraicTangentImageData, _>(
            1,
            None,
            || derivatives(2),
        );
        assert_eq!(refused.unwrap_err(), CurveError::StorageUnavailable);
        assert!(decided(root.cached_rational_quadratic_derivative_images(&curve, 1)).is_none());
        let initial = decided_ok(derivatives(2));
        assert_eq!(
            decided_ok(initial[1].scalar_vector_witness(&policy)),
            Some((r!(4), r!(8)))
        );
        let prefix = decided_ok(derivatives(1));
        assert_eq!(prefix, initial[..1]);
        assert_eq!(
            derivatives(usize::MAX),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        assert_eq!(
            decided(root.cached_rational_quadratic_derivative_images(&curve, 2)),
            Some(initial)
        );
        assert!(decided(root.cached_rational_quadratic_derivative_images(&curve, 3)).is_none());
        assert_eq!(
            decided_ok(decided_ok(derivatives(3))[2].scalar_vector_witness(&policy)),
            Some((r!(0), r!(0)))
        );
    }
}

/// At t = sqrt(1/2), (2t, 2t²) has velocity (2, 4t). A single
/// scalar coordinate cannot stand in for a vector. With both
/// witnesses present a prior denial still precludes publication.
#[test]
fn optional_velocity_requires_both_coordinates_and_live_work() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = sqrt_half_parameter();
        let curve =
            RationalQuadraticBezier2::try_new(pt!(0, 0), pt!(1, 0), pt!(2, 2), r!(1), r!(1), r!(1))
                .unwrap();
        let partial = decided_ok(curve.derivatives_at_algebraic_parameter(&root, 1, &policy));
        let velocity = &partial[0];
        assert_eq!(
            velocity
                .dx()
                .unwrap()
                .representation()
                .unwrap()
                .exact_point_witness(),
            Some(&r!(2))
        );
        assert!(
            velocity
                .dy()
                .unwrap()
                .representation()
                .unwrap()
                .exact_point_witness()
                .is_none()
        );
        assert_eq!(decided_ok(velocity.scalar_vector_witness(&policy)), None);
        let full = decided_ok(curve.derivatives_at_algebraic_parameter(&root, 2, &policy));
        after_denial(|| {
            for tangent in [velocity, &full[1]] {
                assert_eq!(
                    tangent.scalar_vector_witness(&policy),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
            }
        });
        assert_eq!(
            decided_ok(full[1].scalar_vector_witness(&policy)),
            Some((r!(0), r!(4)))
        );
    }
}

/// Project ((1 + 2t)/2, 3t²) jointly at the selected source. The
/// rational midpoint gives (1, 3/4). At sqrt(1/2) the scalar chart
/// can decline, even though its second coordinate alone is rational.
/// Negation followed by scaling by two must agree with scaling by −2.
/// Neither operation can substitute another representation on refusal.
#[test]
fn retained_velocity_needs_a_shared_scalar_parameter() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let midpoint = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        for (parameter, expected) in [
            (midpoint, Some((r!(1), r!(3 / 4)))),
            (sqrt_half_parameter(), None),
        ] {
            let tangent = RationalBezierAlgebraicTangentImage2::from_definition(
                parameter_representation(&parameter, &policy).unwrap(),
                RationalTangentDefinition::Expression(RetainedRationalTangentExpression {
                    parameter,
                    dx_numerator: vec![r!(1), r!(2)],
                    dy_numerator: vec![r!(0), r!(0), r!(6)],
                    denominator: vec![r!(2)],
                }),
            )
            .unwrap();
            // Deny each of the two scaled numerator rows and the copied
            // denominator. No fallback may consume the original derivative.
            let scale = r!(-2);
            let project = || tangent.coordinate_image(&scale, &policy);
            for len in [2, 3, 1] {
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Real, _>(len, project),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                );
            }
            let vector = crate::BezierAlgebraicTangentVector2::from_image(&tangent);
            let reverse = || vector.negated(&policy);
            for len in [2, 3, 1] {
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Real, _>(len, reverse),
                    Classification::Uncertain(StorageUnavailable)
                );
            }
            assert_eq!(
                crate::storage::interrupt_owner::<RationalBezierAlgebraicTangentImageData, _>(
                    0, None, reverse,
                ),
                Classification::Uncertain(StorageUnavailable)
            );
            let reversed = decided(reverse()).unwrap();
            assert_eq!(decided(reversed.negated(&policy)), Some(vector));
            let unscaled = decided_ok(reversed.coordinate_image(&r!(2), &policy));
            let point = decided_ok(project());
            crate::test_support::assert_same_point(&unscaled, &point, &policy);
            let value = if expected.is_some() {
                r!(-3 / 2)
            } else {
                r!(-3)
            };
            assert_eq!(
                point
                    .affine_form(r!(0), r!(1), r!(0))
                    .compare_to_real(&value)
                    .unwrap(),
                std::cmp::Ordering::Equal
            );
            let query = || tangent.scalar_vector_witness(&policy);
            after_denial(|| assert_eq!(query(), Ok(Classification::Uncertain(BudgetExhausted))));
            assert_eq!(decided_ok(query()), expected);
            check_cache(query);
        }
    }
}

/// A preview may consume a certified point or jet. Its own decisions
/// must never populate either persistent parameter cache.
#[test]
fn preview_cannot_seed_coordinate_caches() {
    for preview in [
        crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap(),
        crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap(),
    ] {
        let conic = quadratic();
        let general = RationalBezier2::try_from(&conic).unwrap();
        let root = sqrt_half_parameter();
        let evaluate = |policy: &CurveContext| {
            decided_ok(conic.point_at_algebraic_parameter(&root, policy));
            decided_ok(general.point_at_algebraic_parameter(&root, policy));
            decided_ok(conic.derivatives_at_algebraic_parameter(&root, 2, policy));
            decided_ok(general.derivatives_at_algebraic_parameter(&root, 2, policy));
        };
        let cached = || {
            [
                root.cached_rational_quadratic_point_image(&conic).is_some(),
                root.cached_rational_bezier_point_image(&general).is_some(),
                decided(root.cached_rational_quadratic_derivative_images(&conic, 2)).is_some(),
                decided(root.cached_rational_bezier_derivative_images(&general, 2)).is_some(),
            ]
        };
        let render = || preview.evaluate(|| evaluate(&crate::policy::principal_context()));
        render();
        assert_eq!(cached(), [false; 4]);
        evaluate(&CurveContext::STRICT);
        assert_eq!(cached(), [true; 4]);
        with_budget(WorkBudget::ZERO, render).result.unwrap();
    }
}

/// Refuse each numerator and the shared denominator before either the
/// affine projection or a derivative can publish a partial conic.
#[test]
fn conic_power_rows_retry() {
    use crate::bezier_offset::refuse_matching_row;
    let conic = quadratic();
    let root = sqrt_half_parameter();
    let policy = CurveContext::STRICT;
    let point = || conic.point_at_algebraic_parameter(&root, &policy);
    let jet = || conic.derivatives_at_algebraic_parameter(&root, 2, &policy);
    for skip in 0..3 {
        assert_eq!(
            refuse_matching_row::<Real, _>(3, skip, point),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
        assert_eq!(
            refuse_matching_row::<Real, _>(3, skip, jet),
            Ok(Classification::Uncertain(StorageUnavailable))
        );
    }
    assert_eq!(
        decided_ok(point()).exact_point(&policy).unwrap(),
        Some(pt!(1, 2))
    );
    assert_eq!(
        decided_ok(decided_ok(jet())[1].scalar_vector_witness(&policy)),
        Some((r!(4), r!(8)))
    );
}

/// Evaluate the same guarded formula (2t², 4t²)/1 as coordinates
/// for t = 1/2 and as a shared expression for t = √(1/2).
/// A refused final owner must not replace either result by a fallback.
#[test]
fn rational_replay_point_owners() {
    use crate::test_support::{assert_same_point, check_rational_dispatch};
    use crate::{CurveFamily2, CurveOperation2, CurvePointDefinition2, ExactCurveError};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (parameter, expected) in [
            (BezierParameter2::Exact(r!(1 / 2)), pt!(r!(1 / 2), 1)),
            (
                BezierParameter2::Algebraic(sqrt_half_parameter()),
                pt!(1, 2),
            ),
        ] {
            let exact = matches!(parameter, BezierParameter2::Exact(_));
            let definition = CurvePointDefinition2::RationalExpression {
                parameter,
                x_numerator: vec![r!(0), r!(0), r!(2)],
                y_numerator: vec![r!(0), r!(0), r!(4)],
                denominator: vec![r!(1)],
            };
            let replay = || definition.clone().into_point();
            let denied = if exact {
                Point2::refuse_storage(0, replay)
            } else {
                crate::storage::interrupt_owner::<RationalBezierAlgebraicPointImageData, _>(
                    0, None, replay,
                )
            };
            assert!(matches!(denied, Err(ExactCurveError::Blocked(b))
                if b.reason() == StorageUnavailable
                    && b.operation() == CurveOperation2::Evaluation
                    && b.family() == Some(CurveFamily2::RationalBezier)));
            let value = check_rational_dispatch(if exact { (0, 7) } else { (2, 0) }, || {
                crate::evaluate_under(policy.predicate_policy(), replay)
            })
            .certified()
            .unwrap()
            .unwrap();
            let expected = expected.into();
            assert_same_point(&value, &expected, &policy);
            let next = value.definition().unwrap();
            assert_eq!(matches!(next, CurvePointDefinition2::Coordinates(_)), exact);
            assert_same_point(&next.into_point().unwrap(), &expected, &policy);
        }
    }
}

/// Refuse both the deferred point and its later coordinate image.
/// Cancellation at the image owner must also leave the lazy cell empty.
#[test]
fn deferred_point_owners() {
    use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // Use a separate parameter to measure a cold success. After a
        // refusal the point is absent but lower-level work can be reused.
        let cold = RationalBezierAlgebraicPointImage2::from_parametric_source(
            RationalBezier2::try_from(&quadratic()).unwrap(),
            sqrt_half_parameter(),
            &policy,
        )
        .unwrap();
        let first = decided(crate::test_support::check_rational_dispatch(
            (QUADRATIC_IMAGE_COMPARISONS, 10),
            || cold.resolved(&policy),
        ))
        .unwrap();
        assert_eq!(first.exact_point(&policy).unwrap(), Some(pt!(1, 2)));
        let curve = RationalBezier2::try_from(&quadratic()).unwrap();
        let parameter = sqrt_half_parameter();
        let construct = || {
            RationalBezierAlgebraicPointImage2::from_parametric_source(
                curve.clone(),
                parameter.clone(),
                &policy,
            )
        };
        assert!(matches!(
            crate::storage::interrupt_owner::<RationalBezierAlgebraicPointImageData, _>(
                0, None, construct,
            ),
            Err(CurveError::StorageUnavailable)
        ));
        let source = crate::test_support::check_rational_dispatch((2, 0), construct).unwrap();
        let resolve = || source.resolved(&policy);
        let interrupt = |token| {
            crate::storage::interrupt_owner::<RationalBezierAlgebraicPointImageData, _>(
                0, token, resolve,
            )
        };
        assert_eq!(
            interrupt(None),
            Classification::Uncertain(StorageUnavailable)
        );
        let cell = &source.parametric_source().unwrap().resolved;
        assert!(cell.get().is_none());
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt(Some(token.clone())),
                Classification::Uncertain(BudgetExhausted)
            );
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(cell.get().is_none());
        let result = decided(crate::test_support::check_rational_dispatch(
            (QUADRATIC_IMAGE_COMPARISONS, 4),
            resolve,
        ))
        .unwrap();
        assert_eq!(result.exact_point(&policy).unwrap(), Some(pt!(1, 2)));
        assert!(result.shares_storage(decided(resolve()).unwrap()));
    }
}

/// Both projected coordinates must be shared before the point itself.
/// Refusing either report leaves the parameter cache reusable.
#[test]
fn projected_coordinate_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let conic = quadratic();
        let root = sqrt_half_parameter();
        let point = || conic.point_at_algebraic_parameter(&root, &policy);
        for skip in 0..2 {
            let result = crate::storage::interrupt_owner::<AlgebraicRootRationalImageReport, _>(
                skip, None, point,
            );
            assert_eq!(
                crate::policy::classify_resource_errors(result).unwrap(),
                Classification::Uncertain(StorageUnavailable)
            );
            assert!(root.cached_rational_quadratic_point_image(&conic).is_none());
        }
        let image = decided_ok(point());
        assert_eq!(image.exact_point(&policy).unwrap(), Some(pt!(1, 2)));
        assert!(image.shares_storage(&decided_ok(point())));
    }
}

/// A failed solver may retain a candidate. Neither that value nor an
/// available joint expression can discharge a work or storage refusal.
#[test]
fn affine_selection_failures() {
    use hypersolve::AlgebraicRootAffineTransformStatus as Status;
    for (status, expected) in [
        (
            Status::StorageUnavailable,
            Classification::Uncertain(StorageUnavailable),
        ),
        (
            Status::BudgetExhausted,
            Classification::Uncertain(BudgetExhausted),
        ),
        (Status::Undecided, Classification::Decided(None)),
        (Status::ZeroScale, Classification::Decided(None)),
    ] {
        let report = hypersolve::AlgebraicRootAffineTransformReport {
            scale: if status == Status::ZeroScale {
                r!(0)
            } else {
                r!(1)
            },
            status,
            offset: r!(0),
            representation: Some(AlgebraicRootRepresentation::from_exact_value(&r!(0)).unwrap()),
            message: None,
        };
        assert_eq!(
            BezierAlgebraicRationalCoordinateImage::affine_selection(report),
            expected
        );
    }
}

/// Transform (1,2) to (5,−5) with nonzero axis scales. A refused
/// point owner after both projections prevents a geometric fallback.
#[test]
fn affine_point_owner() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point =
            decided_ok(quadratic().point_at_algebraic_parameter(&sqrt_half_parameter(), &policy));
        let transform = || point.axis_affine_image(&r!(2), &r!(3), &r!(-3), &r!(1));
        assert_eq!(
            crate::storage::interrupt_owner::<RationalBezierAlgebraicPointImageData, _>(
                0, None, transform,
            ),
            Classification::Uncertain(StorageUnavailable)
        );
        let result = decided(transform()).unwrap();
        assert_eq!(result.exact_point(&policy).unwrap(), Some(pt!(5, -5)));
        assert_eq!(point.exact_point(&policy).unwrap(), Some(pt!(1, 2)));
    }
}
