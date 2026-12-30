//! Allocation failures while enumerating, pairing and publishing exact corner cuts.

use super::*;
use crate::test_support::{point, ratio};
use crate::{CurveCertainty, UncertaintyReason};

/// Use the three-contact cubic from the public path regression. Its unit
/// circle contacts have parameters 1/4, 1/2 and 3/4. Only the incoming
/// line has zero setback, so each contact must generate a separate path.
fn cubic_path() -> CurvePath2 {
    let cubic = CubicBezier2::new(
        point(0, 0),
        Point2::new(ratio(266, 195), ratio(200, 117)),
        Point2::new(ratio(28, 65), ratio(272, 585)),
        Point2::new(-ratio(30, 13), ratio(56, 65)),
    );
    CurvePath2::try_new(vec![
        LineSeg2::try_new(point(-1, 0), point(0, 0))
            .unwrap()
            .try_into()
            .unwrap(),
        cubic.try_into().unwrap(),
    ])
    .unwrap()
}

/// Check both the operation and the source attribution of a storage blocker.
/// Joint solution lists belong to the edit, individual cuts to their carrier.
fn refused<T>(
    result: ExactCurveResult<T>,
    operation: CurveOperation2,
    family: Option<CurveFamily2>,
) {
    let Err(ExactCurveError::Blocked(blocker)) = result else {
        panic!("a refused corner list must stop publication")
    };
    assert_eq!(blocker.operation(), operation);
    assert_eq!(blocker.family(), family);
    assert_eq!(blocker.reason(), UncertaintyReason::StorageUnavailable);
}

/// Check all three independently known Cartesian contacts and the
/// surviving carrier after each failure. The original path remains usable.
fn verify(edit: CurveOutcome<CurveCornerSolutions2<CurvePath2>>) {
    assert_eq!(edit.certainty, CurveCertainty::Certified);
    let CurveCornerSolutions2::Multiple(paths) = edit.value else {
        panic!("the cubic must retain all three cuts")
    };
    assert_eq!(paths.len(), 3);
    for (path, (x, y)) in paths.iter().zip([
        (ratio(3, 5), ratio(4, 5)),
        (ratio(5, 13), ratio(12, 13)),
        (-ratio(3, 5), ratio(4, 5)),
    ]) {
        assert_eq!(path.curves()[2].family(), CurveFamily2::CubicBezier);
        assert_eq!(
            path.curves()[2].start(),
            CurvePoint2::from(Point2::new(x, y))
        );
    }
}

/// Only the third outgoing cut needs overflow storage. Losing it
/// would turn a complete set of three solutions into a plausible pair.
#[test]
fn third_cut() {
    let path = cubic_path();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            path.chamfer_vertex_by_setbacks_with_policy(
                1,
                Real::zero(),
                Real::one(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        verify(run().unwrap());
        refused(
            crate::storage::interrupt_growth::<CornerCut2, _>(0, None, run),
            CurveOperation2::Chamfer,
            Some(CurveFamily2::CubicBezier),
        );
        verify(run().unwrap());
    }
}

/// Refuse the transition from unique to multiple solutions, growth
/// of the pair list, and storage for reconstructed paths separately.
#[test]
fn paired_and_reconstructed() {
    let path = cubic_path();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            path.chamfer_vertex_by_setbacks_with_policy(
                1,
                Real::zero(),
                Real::one(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        refused(
            crate::storage::refuse_workspace_for::<ChamferCorner2, _>(2, run),
            CurveOperation2::Chamfer,
            None,
        );
        verify(run().unwrap());
        refused(
            crate::storage::interrupt_growth::<ChamferCorner2, _>(0, None, run),
            CurveOperation2::Chamfer,
            None,
        );
        verify(run().unwrap());
        refused(
            crate::storage::refuse_workspace_for::<CurvePath2, _>(2, run),
            CurveOperation2::Chamfer,
            None,
        );
        verify(run().unwrap());
        refused(
            crate::storage::interrupt_growth::<CurvePath2, _>(0, None, run),
            CurveOperation2::Chamfer,
            None,
        );
        verify(run().unwrap());
    }
}

/// Cancel when the third admissible cut needs storage. The inner
/// solve must report exhaustion before the outer scope drops the result.
#[test]
fn cancelled_cut_growth() {
    let path = cubic_path();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            path.chamfer_vertex_by_setbacks_with_policy(
                1,
                Real::zero(),
                Real::one(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result =
                    crate::storage::interrupt_growth::<CornerCut2, _>(0, Some(token.clone()), run);
                let Err(ExactCurveError::Blocked(blocker)) = result else {
                    panic!("cancelled cut escaped")
                };
                assert_eq!(blocker.operation(), CurveOperation2::Chamfer);
                assert_eq!(blocker.family(), Some(CurveFamily2::CubicBezier));
                assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        verify(run().unwrap());
    }
}

/// Four spans of a closed square give four unit fillets. Losing a chart,
/// a directional bucket or the combined solution list must block the edit.
#[test]
fn square_fillet() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = Curve2::try_polynomial_bspline_with_policy(
            1,
            vec![
                point(0, 0),
                point(4, 0),
                point(4, 4),
                point(0, 4),
                point(0, 0),
            ],
            [3, 3, 4, 5, 6, 7, 7].into_iter().map(Real::from).collect(),
            &policy,
        )
        .unwrap()
        .value;
        let path = CurvePath2::try_new(vec![source]).unwrap();
        let run = || {
            path.fillet_vertex_with_policy(
                0,
                &CurveFillet2::new(Real::one()),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        let check = || {
            let outcome = run().unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value.candidate_count(), 4);
            for candidate in outcome.value.solutions() {
                assert_eq!(candidate.curves().len(), 2);
                assert_eq!(
                    candidate.start().same_point(&candidate.end(), &policy),
                    Classification::Decided(true)
                );
            }
        };
        check();
        refused(
            crate::storage::refuse_workspace_for::<Curve2, _>(2, run),
            CurveOperation2::Fillet,
            None,
        );
        check();
        for skip in [0, 1] {
            refused(
                crate::storage::interrupt_workspace_for::<
                    crate::bezier_region::CornerCarrierPreparation2<'_>,
                    _,
                >(4, skip, None, run),
                CurveOperation2::Fillet,
                None,
            );
            check();
        }
        refused(
            crate::storage::interrupt_growth::<CurvePath2, _>(0, None, run),
            CurveOperation2::Fillet,
            None,
        );
        check();
        refused(
            crate::storage::refuse_workspace_for::<CurvePath2, _>(2, run),
            CurveOperation2::Fillet,
            None,
        );
        check();
    }
}

/// The upper semicircle has two rational charts. Extension admits
/// two lower contacts beyond the two upper trim contacts. Both sweeps
/// are required to exclude points that the finite charts already own.
#[test]
fn circular_extension() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = Curve2::try_nurbs_with_policy(
            2,
            vec![
                point(1, 0),
                point(1, 1),
                point(0, 1),
                point(-1, 1),
                point(-1, 0),
            ],
            [2, 1, 1, 1, 2].into_iter().map(Real::from).collect(),
            [0, 0, 0, 1, 1, 2, 2, 2]
                .into_iter()
                .map(Real::from)
                .collect(),
            &policy,
        )
        .unwrap()
        .value;
        let family = circle.family();
        let path = CurvePath2::try_new(vec![
            QuadraticBezier2::new(point(-3, 0), point(-1, 0), point(1, 0))
                .try_into()
                .unwrap(),
            circle,
        ])
        .unwrap();
        let run = || {
            path.fillet_vertex_with_policy(
                1,
                &CurveFillet2::new(ratio(12, 25)),
                CurveCornerMode2::TrimOrExtend,
                &policy,
            )
        };
        let check = || {
            let outcome = run().unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value.candidate_count(), 4);
            for sign in [-1, 1] {
                for expected in [
                    Point2::new(ratio(5 * sign, 13), ratio(12, 13)),
                    Point2::new(ratio(35 * sign, 37), -ratio(12, 37)),
                ] {
                    let expected = CurvePoint2::from(expected);
                    assert!(outcome.value.solutions().iter().any(|candidate| {
                        candidate.curves().windows(2).any(|pair| {
                            pair[0].end().same_point(&expected, &policy)
                                == Classification::Decided(true)
                        })
                    }));
                }
            }
        };
        check();
        refused(
            crate::storage::refuse_box_for::<
                PolicyEvaluationCache<curve_corner_domain::AuthoredCircularDomain2>,
                _,
            >(run),
            CurveOperation2::Fillet,
            Some(family),
        );
        check();
        refused(
            crate::storage::interrupt_growth::<(crate::BezierAlgebraicChord2, LineSide), _>(
                0, None, run,
            ),
            CurveOperation2::Fillet,
            Some(family),
        );
        check();
    }
}

/// A third isolated center must not evict either inline witness. Reuse
/// the accumulator after refusal and check exact insertion order.
#[test]
fn third_center() {
    let witness = |x| FilletCenterWitness2 {
        source_frames: [None, None],
        point: point(x, 1).into(),
        previous_parameter: None,
        next_parameter: None,
        retained_anchor_evidence: None,
    };
    let mut centers = FilletCenters2::default();
    centers.push(witness(-1)).unwrap();
    centers.push(witness(0)).unwrap();
    refused(
        crate::storage::interrupt_growth::<FilletCenterWitness2, _>(0, None, || {
            centers.push(witness(1))
        }),
        CurveOperation2::Fillet,
        None,
    );
    assert_eq!(centers.iter().count(), 2);
    centers.push(witness(1)).unwrap();
    assert_eq!(centers.iter().count(), 3);
    for (x, w) in (-1..=1).zip(centers.iter()) {
        assert_eq!(w.point, CurvePoint2::from(point(x, 1)));
    }
}

/// Filtering can turn a branch set into a singleton or a proof that
/// every cut lies outside the trim domain. A prior exclusion keeps its
/// own reason. Aborted reconstruction cannot publish a unique survivor.
#[test]
fn filter_multiplicity() {
    let operation = CurveOperation2::Fillet;
    let solve = || CurveCornerSolutions2::Multiple(vec![1, 2, 3]);
    let keep_second = |v| Ok((v == 2).then_some(v));
    assert_eq!(
        filter_map_corner_solutions(operation, solve(), keep_second).unwrap(),
        CurveCornerSolutions2::Unique(2)
    );
    assert_eq!(
        filter_map_corner_solutions(operation, solve(), |_| Ok(None::<i32>)).unwrap(),
        CurveCornerSolutions2::NoSolution(CurveCornerNoSolution2::OutsideTrimDomain)
    );
    let excluded =
        CurveCornerSolutions2::NoSolution(CurveCornerNoSolution2::UnsatisfiedConstraints);
    assert_eq!(
        filter_map_corner_solutions(operation, excluded.clone(), keep_second).unwrap(),
        excluded
    );
    crate::test_support::after_denial(|| {
        let Err(ExactCurveError::Blocked(blocker)) =
            filter_map_corner_solutions(operation, solve(), keep_second)
        else {
            panic!("an exhausted edit returned its survivor")
        };
        assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
        assert_eq!(blocker.operation(), operation);
    });
}

/// Both vertical unit-circle points are trims on the incoming major arc.
/// On the outgoing horizontal line the half-unit setback gives one trim
/// and one extension. Publish both trim pairs first in either orientation.
#[test]
fn major_arc_trim_groups() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for clockwise in [false, true] {
            let start = Point2::new(ratio(3, 5), ratio(if clockwise { -4 } else { 4 }, 5));
            let arc =
                CircularArc2::try_from_center(start, point(1, 0), point(0, 0), clockwise).unwrap();
            let line = LineSeg2::try_new(point(1, 0), point(3, 0)).unwrap();
            let path = CurvePath2::try_new(vec![arc.try_into().unwrap(), line.try_into().unwrap()])
                .unwrap();
            let outcome = path
                .chamfer_vertex_by_setbacks_with_policy(
                    1,
                    Real::from(2).sqrt().unwrap(),
                    ratio(1, 2),
                    CurveCornerMode2::TrimOrExtend,
                    &policy,
                )
                .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let paths = outcome.value.solutions();
            assert_eq!(paths.len(), 4);
            for (group, x) in paths
                .as_chunks::<2>()
                .0
                .iter()
                .zip([ratio(3, 2), ratio(1, 2)])
            {
                for path in group {
                    assert_eq!(
                        path.curves()[1].end(),
                        CurvePoint2::from(Point2::new(x.clone(), Real::zero()))
                    );
                }
                for y in [-1, 1] {
                    assert!(group.iter().any(|path| {
                        path.curves()[1]
                            .start()
                            .same_point(&point(0, y).into(), &policy)
                            == Classification::Decided(true)
                    }));
                }
            }
        }
    }
}

/// Exhaust every five-candidate sequence of the four placement pairs.
/// Preserve the original indices inside a group and ignore excluded cuts.
#[test]
fn stable_placement_order() {
    use CornerPlacement2::{Extension, Trim};
    let placements = [
        (Trim, Trim),
        (Trim, Extension),
        (Extension, Trim),
        (Extension, Extension),
    ];
    for mask in 0usize..1024 {
        let mut order = ChamferOrder::default();
        let mut expected = vec![];
        let rank = |index: usize| (mask >> (2 * index)) & 3;
        for i in 0..5 {
            let (a, b) = placements[rank(i)];
            assert_eq!(order.record(a, b, None::<usize>).unwrap(), None);
            assert_eq!(order.record(a, b, Some(i)).unwrap(), Some(i));
        }
        for group in 0..4 {
            expected.extend((0..5).filter(|&i| rank(i) == group));
        }
        let solutions = CurveCornerSolutions2::Multiple((0usize..5).collect());
        assert_eq!(order.finish(solutions).solutions(), expected);
    }
}

/// The first inversion needs a permutation even when a later cut
/// restores the original order. Refuse its initial table and its growth.
#[test]
fn placement_storage() {
    use CornerPlacement2::{Corner, Extension, Trim};
    let run = || {
        let mut order = ChamferOrder::default();
        for (i, placement) in [Extension, Trim, Extension].into_iter().enumerate() {
            order.record(Corner, placement, Some(i))?;
        }
        Ok(order.finish(CurveCornerSolutions2::Multiple(vec![0, 1, 2])))
    };
    refused(
        crate::storage::refuse_workspace_for::<usize, _>(2, run),
        CurveOperation2::Chamfer,
        None,
    );
    refused(
        crate::storage::interrupt_growth::<usize, _>(0, None, run),
        CurveOperation2::Chamfer,
        None,
    );
    assert_eq!(run().unwrap().solutions(), &[1, 0, 2]);
}

/// Editing the seam of a three-edge path starts the result with the
/// connector. Reject loss of its four-slot buffer, then retry on the
/// original triangle and check traversal across the untouched diagonal.
#[test]
fn native_path_splice() {
    let path = crate::test_support::triangle_path(0, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            path.chamfer_vertex_by_setbacks_with_policy(
                0,
                Real::one(),
                Real::one(),
                CurveCornerMode2::TrimOnly,
                &policy,
            )
        };
        refused(
            crate::storage::refuse_workspace_for::<Curve2, _>(4, run),
            CurveOperation2::Chamfer,
            None,
        );
        let solutions = crate::test_support::certified(run().unwrap());
        let [edited] = solutions.solutions() else {
            panic!("unique triangle chamfer")
        };
        assert_eq!(edited.curves().len(), 4);
        for (curve, (x, y)) in edited.curves().iter().zip([(0, 1), (1, 0), (4, 0), (0, 4)]) {
            assert_eq!(curve.start(), point(x, y).into());
        }
        assert_eq!(edited.end(), edited.start());
    }
}
