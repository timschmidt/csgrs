//! Admission, allocation and retry of selected offsets and their corner supports.

use super::*;
use crate::storage::refuse_workspace_for;
use crate::test_support::{
    after_denial, assert_same_point, assert_storage_blocker, check_rational_dispatch, decided_ok,
    displaced_point,
};

/// Reject a lost fragment slot and cancel during a successful reservation.
/// Neither attempt may publish the span. Retry the same selected endpoints.
fn retry_span(
    build: impl Fn() -> CurveResult<Classification<ExactOffsetSpan2>>,
) -> ExactOffsetSpan2 {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    assert!(matches!(
        refuse_workspace_for::<BezierSplitFragment2, _>(1, &build),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert!(matches!(
            crate::storage::interrupt_workspace_for::<BezierSplitFragment2, _>(
                1,
                0,
                Some(token.clone()),
                &build
            ),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    decided_ok(build())
}

/// The displaced endpoints of the eastward chord (1,0) to (3,0)
/// must remain selected. One unit left moves both to y = 1.
#[test]
fn selected_chord_row() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            displaced_point(&p(1, 0), &policy),
            displaced_point(&p(3, 0), &policy),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let span =
            retry_span(|| exact_offset_span_from_algebraic_chord(&chord, &Real::one(), &policy));
        let [BezierSplitFragment2::AlgebraicChord(offset)] = span.fragments.as_slice() else {
            panic!("one selected chord")
        };
        for (point, vertex, x) in [
            (&span.offset_start, offset.start(), 1),
            (&span.offset_end, offset.end(), 3),
        ] {
            assert_same_point(point, &p(x, 1).into(), &policy);
            assert_same_point(vertex, point, &policy);
        }
        assert_same_point(&span.source_end, &p(3, 0).into(), &policy);
    }
}

/// Both clockwise frames start at (3/2,0) and end at (−1/2,0).
/// The left offset by 1/2 increases the radius to 3/2 about (1/2,0).
#[test]
fn selected_circle_row() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for circle in [
            selected_chord_normal_circle(&policy),
            selected_parallel_normal_circle(&policy),
        ] {
            let source =
                crate::BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy).unwrap();
            let span = retry_span(|| {
                exact_offset_span_from_algebraic_cusp_semicircle(&source, &q(1, 2), &policy)
            });
            let [BezierSplitFragment2::AlgebraicCuspSemicircle(offset)] = span.fragments.as_slice()
            else {
                panic!("one selected semicircle")
            };
            for (start, point, x) in [(true, &span.offset_start, 2), (false, &span.offset_end, -1)]
            {
                assert_same_point(point, &p(x, 0).into(), &policy);
                let replay = decided_ok(exact_algebraic_cusp_semicircle_endpoint(
                    offset, start, &policy,
                ));
                assert_same_point(&replay, point, &policy);
            }
            assert!(span.start_tangent.is_some() && span.end_tangent.is_some());
            let collapse = || {
                exact_offset_span_from_algebraic_cusp_semicircle(&source, &(-Real::one()), &policy)
            };
            after_denial(|| {
                assert!(matches!(
                    collapse(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            let center = decided_ok(collapse());
            assert!(center.fragments.is_empty());
            assert!(center.start_tangent.is_none() && center.end_tangent.is_none());
            for point in [&center.offset_start, &center.offset_end] {
                assert_same_point(point, &Point2::new(q(1, 2), Real::zero()).into(), &policy);
            }
        }
    }
}

/// The trimmed homogeneous quadratic x=4t lies on y=0.
/// Refusing projection of its three controls cannot dispatch the
/// incident corner to a general parallel in place of the chord.
#[test]
fn corner_line_fit() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for operation in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
            let source = RationalBezier2::from_homogeneous_controls(
                [0, 2, 4]
                    .map(|x| crate::HomogeneousControl2::new(x.into(), Real::zero(), Real::one()))
                    .into(),
            )
            .unwrap();
            let fragment = BezierSplitFragment2::RetainedBezier {
                source_curve: BezierSubcurve2::Rational(source),
                reversed: false,
                start: BezierParameter2::Exact(q(1, 4)),
                end: BezierParameter2::Exact(q(3, 4)),
                start_image: None,
                end_image: None,
            };
            let query = || promoted_endpoint_image_corner_chord(&fragment, operation, &policy);
            assert_storage_blocker(refuse_workspace_for::<Point2, _>(3, query), operation);
            after_denial(|| {
                assert!(matches!(
                    query(),
                    Err(ExactCurveError::Blocked(b))
                        if b.operation() == operation
                            && b.reason() == UncertaintyReason::BudgetExhausted
                ))
            });
            // The first successful projection multiplies the controls.
            // Reusing its proof must preserve both exact trim endpoints.
            for counts in [(0, 6), (0, 0)] {
                let chord = check_rational_dispatch(counts, query).unwrap().unwrap();
                assert_same_point(chord.start(), &p(1, 0).into(), &policy);
                assert_same_point(chord.end(), &p(3, 0).into(), &policy);
            }
        }
    }
}

/// Translate the diagonal's first point to (0,−2). The northward
/// chord ending at the origin is certified only in Y. Establishing
/// zero X displacement needs the affine pullback before a right turn
/// to the east can select the bevel's increasing Y chart.
#[test]
fn bevel_component_refusal() {
    use crate::BezierAlgebraicChord2;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let translation = crate::Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            1.into(),
            (-1).into(),
        )
        .unwrap();
        let start = crate::BezierSimilarityPoint2::new(
            crate::test_support::polynomial_diagonal().start(),
            translation,
            &policy,
        )
        .unwrap();
        let north = BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
            start.into(),
            p(0, 0).into(),
            crate::Axis2::Y,
            true,
            &policy,
        )
        .unwrap();
        let east = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            p(0, 0).into(),
            p(1, 0).into(),
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap();
        let previous = CurveTangent2::AlgebraicChord(north);
        let next = CurveTangent2::AlgebraicChord(east);
        let chart = || {
            exact_offset_bevel_parameter_axis(
                &previous,
                &next,
                RealSign::Negative,
                RealSign::Positive,
                &policy,
            )
        };
        assert_eq!(
            refuse_workspace_for::<Vec<Real>, _>(2, chart),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            chart(),
            Classification::Decided(Some((crate::Axis2::Y, true)))
        );
    }
}

/// A refusal at the final join reservation must leave the boundary prefix
/// intact for a retry, even if cancellation arrives during successful growth.
#[test]
fn selected_round_pieces_commit_together() {
    use crate::storage::interrupt_growth;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let half = crate::BezierAlgebraicCuspSemicircleFragment2::full(
            selected_chord_normal_circle(&policy),
            &policy,
        )
        .unwrap();
        let back = half.reversed().unwrap();
        let split = BezierSplitFragment2::AlgebraicCuspSemicircle;
        for both in [false, true] {
            let mut boundary = vec![split(back.clone())];
            let append = |out: &mut Vec<_>| {
                append_selected_round_pieces(out, half.clone(), both.then(|| back.clone()))
            };
            assert!(matches!(
                interrupt_growth::<BezierSplitFragment2, _>(0, None, || append(&mut boundary)),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            assert_eq!(boundary, [split(back.clone())]);
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(matches!(
                    interrupt_growth::<BezierSplitFragment2, _>(0, Some(token.clone()), || append(
                        &mut boundary
                    )),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(boundary, [split(back.clone())]);
            assert_eq!(append(&mut boundary), Classification::Decided(()));
            assert_eq!(boundary.len(), 2 + usize::from(both));
            assert_eq!(boundary[0], split(back.clone()));
            assert_eq!(boundary[1], split(half.clone()));
            if both {
                assert_eq!(boundary[2], split(back.clone()));
            }
        }
    }
}
