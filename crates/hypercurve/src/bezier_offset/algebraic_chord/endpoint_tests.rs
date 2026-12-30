//! Exact images of represented and selected chord endpoints. Each
//! unsuccessful attempt must leave the original point available for retry.

use super::*;
use crate::test_support::{assert_same_point, decided_ok, sqrt_half_parameter};

/// Translate by (2,−3), scale by −2 about (1,−1), or apply
/// (x+2y+3,−x+y−1). Each map acts on the same input chart.
fn transport(
    point: &CurvePoint2,
    origin: &Point2,
    index: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    match index {
        0 => BezierAlgebraicChord2::translated_endpoint(point, &r!(2), &r!(-3), policy),
        1 => BezierAlgebraicChord2::scaled_about_point_endpoint(point, origin, &r!(-2), policy),
        2 => BezierAlgebraicChord2::affine_transformed_endpoint(
            point,
            &r!(1),
            &r!(2),
            &r!(-1),
            &r!(1),
            &r!(3),
            &r!(-1),
            None,
            None,
            policy,
        ),
        _ => unreachable!(),
    }
}

/// Expected values at (1,2) for the three independent constructions.
fn images() -> [Point2; 3] {
    [pt!(3, -1), pt!(1, -7), pt!(8, 0)]
}

/// Refuse the actual point pair, including after an earlier translated
/// endpoint. The source chord must remain valid when the second pair fails.
#[test]
fn represented_endpoint_owners() {
    let point = pt!(1, 2).into();
    let origin = pt!(1, -1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (index, expected) in images().into_iter().enumerate() {
            let query = || transport(&point, &origin, index, &policy);
            assert_eq!(
                Point2::refuse_storage(0, query).unwrap_err(),
                CurveError::StorageUnavailable
            );
            assert_same_point(&decided_ok(query()), &expected.into(), &policy);
        }
        let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            point.clone(),
            pt!(3, 2).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let shift = || chord.translated(&r!(2), &r!(-3), &policy);
        assert_eq!(
            Point2::refuse_storage(1, shift).unwrap_err(),
            CurveError::StorageUnavailable
        );
        let moved = decided_ok(shift());
        assert_same_point(moved.start(), &pt!(3, -1).into(), &policy);
        assert_same_point(moved.end(), &pt!(5, -1).into(), &policy);
        assert_same_point(chord.start(), &point, &policy);
    }
}

/// At the positive root of 2t² = 1, (3t²,3)/(1+t²) is (1,2).
/// Explicit trailing zeros are part of each seven-slot recipe.
#[test]
fn selected_endpoint_rows() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let parameter = sqrt_half_parameter();
    let row = |n: i32, q: i32| [n, 0, q, 0, 0, 0, 0].map(Real::from).to_vec();
    let denominator = row(1, 1);
    let image = RationalBezierAlgebraicPointImage2::from_retained_expression(
        parameter.clone(),
        parameter_representation(&parameter, &CurveContext::STRICT).unwrap(),
        row(0, 3),
        row(3, 0),
        denominator.clone(),
        "guarded chord endpoint",
    )
    .unwrap();
    let point = image.into();
    let origin = pt!(1, -1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (index, expected) in images().into_iter().enumerate() {
            let query = || transport(&point, &origin, index, &policy);
            // Three copies followed by two output coordinates. Each
            // scaled addition needs one product and one sum workspace.
            for skip in 0..[7, 9, 13][index] {
                let refused = crate::bezier_offset::refuse_matching_row::<Real, _>(7, skip, query);
                assert_eq!(
                    crate::policy::classify_resource_errors(refused).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            let token = CancellationToken::new();
            let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let stopped =
                    storage::interrupt_workspace_for::<Real, _>(7, 2, Some(token.clone()), query);
                assert_eq!(
                    crate::policy::classify_resource_errors(stopped).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let result = decided_ok(crate::test_support::check_rational_dispatch(
                (2, [14, 30, 42][index]),
                query,
            ));
            let retained = result.as_algebraic().unwrap();
            assert_eq!(retained.retained_parameter(), Some(&parameter));
            let (x, y, w) = retained.retained_coordinate_polynomials().unwrap().unwrap();
            assert_eq!(w, denominator);
            assert_eq!(x, [row(2, 5), row(3, -3), row(9, 6)][index]);
            assert_eq!(y, [row(0, -3), row(-9, -3), row(2, -4)][index]);
            let expected = expected.into();
            assert_same_point(&result, &expected, &policy);
            let replay = result.definition().unwrap().into_point().unwrap();
            assert_same_point(&replay, &expected, &policy);
        }
    }
}

/// A cold power-basis failure on the joint source (2t,t²) must not
/// vanish into a second extraction. Retry still selects the same root.
#[test]
fn deferred_endpoint_basis() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..3 {
            let parameter = sqrt_half_parameter();
            let image = RationalBezierAlgebraicPointImage2::from_parametric_source(
                crate::test_support::homogeneous_parabola(),
                parameter.clone(),
                &policy,
            )
            .unwrap();
            let point = image.into();
            let query =
                || BezierAlgebraicChord2::translated_endpoint(&point, &r!(2), &r!(-3), &policy);
            let stopped = storage::interrupt_workspace_for::<Real, _>(3, skip, None, query);
            assert_eq!(
                crate::policy::classify_resource_errors(stopped).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let next = decided_ok(query());
            assert_eq!(
                next.as_algebraic().unwrap().retained_parameter(),
                Some(&parameter)
            );
            let expected = Point2::new(r!(2) + r!(2).sqrt().unwrap(), r!(-5 / 2)).into();
            assert_same_point(&next, &expected, &policy);
        }
    }
}
