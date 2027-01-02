//! Exact boundary oracles for signed offset bands, stroke caps and
//! dilation walks. Retry after refusal or cancellation on the same inputs.

use super::miter_joins::{assert_chain, outer};
use super::*;
use crate::storage::{interrupt_growth, interrupt_workspace_for};
use crate::test_support::{after_denial, assert_storage_blocker, certified, decided, decided_ok};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// Refuse a specific reservation, then let it succeed while withdrawing
/// permission to publish. Check the shared cancellation record separately.
fn interrupt(mut attempt: impl FnMut(Option<CancellationToken>, UncertaintyReason)) {
    attempt(None, UncertaintyReason::StorageUnavailable);
    let token = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        attempt(Some(token.clone()), UncertaintyReason::BudgetExhausted);
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// Refuse the exact number of slots needed by a complete chain and
/// retry. An existing work refusal also stops the chain at entry.
fn retry_chain(
    count: usize,
    make: impl Fn() -> CurveResult<Classification<CurveRegionBoundaryLoop2>>,
) -> CurveRegionBoundaryLoop2 {
    after_denial(|| {
        assert!(matches!(
            make().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ))
    });
    interrupt(|token, expected| {
        assert!(
            matches!(interrupt_workspace_for::<BezierSplitFragment2,_>(count,0,token,&make).unwrap(),
            Classification::Uncertain(reason) if reason==expected)
        );
    });
    decided_ok(make())
}

/// Compare an entire result with the exact closed polygon in the given
/// cyclic order. Also require one material loop, its orientation and area.
fn check_polygon(region: &CurveRegion2, vertices: &[Point2], area: Real, policy: &CurveContext) {
    let polygon = crate::region_pipeline_tests::quadratic_polygon_path(vertices);
    let expected = certified(
        CurveRegion2::try_from_boundary_paths_with_policy(&[polygon], FillRule::NonZero, policy)
            .unwrap(),
    );
    assert_eq!(region.len(), 1);
    assert_eq!(
        region.loop_roles().unwrap(),
        [CurveRegionLoopRole::Material]
    );
    assert_eq!(region.filled_side_is_left().unwrap(), [true]);
    assert_eq!(region.signed_area().unwrap(), Some(area));
    assert!(
        region
            .boolean_region_raw(&expected, BooleanOp::Xor, policy)
            .unwrap()
            .is_empty()
    );
}

/// Two unit parallels of the horizontal segment enclose a rectangle.
/// Each represented midpoint adds exactly one leg to its own connector.
/// Reversal of the upper side must keep both vertical edges connected.
#[test]
fn span_connector_slots() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let line = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let source = BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(line).unwrap());
        let side = |amount: i32| {
            decided_ok(exact_offset_spans_from_materialized_curve(
                &source,
                &Real::from(amount),
                &policy,
            ))
            .pop()
            .unwrap()
        };
        let a = side(-1);
        let b = side(1);
        let start = p(0, 0).into();
        let end = p(4, 0).into();
        for s in [None, Some(&start)] {
            for e in [None, Some(&end)] {
                let build = || exact_offset_span_band_loop(&a, &b, s, e, &policy);
                let boundary = retry_chain(
                    4 + usize::from(s.is_some()) + usize::from(e.is_some()),
                    build,
                );
                if s.is_some() && e.is_some() {
                    let replay = crate::test_support::check_rational_dispatch((0, 16), || {
                        decided_ok(build())
                    });
                    assert_eq!(replay.fragments(), boundary.fragments());
                }
                let mut vertices = vec![p(0, -1), p(4, -1)];
                if e.is_some() {
                    vertices.push(p(4, 0));
                }
                vertices.extend([p(4, 1), p(0, 1)]);
                if s.is_some() {
                    vertices.push(p(0, 0));
                }
                vertices.push(p(0, -1));
                assert_chain(boundary.fragments(), &vertices);
            }
        }
    }
}

/// The two unit offsets at a right turn need one clockwise sector.
/// Its bevel lies between (0,1) and (1,0). The two radius legs must
/// survive replay for both represented lines and retained chords.
#[test]
fn corner_sector_slots() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            let (a, b) = outer(retained);
            let build = || {
                exact_offset_corner_band(&a, &b, &Real::one(), &OffsetCornerStyle2::Bevel, &policy)
                    .map(|result| {
                        result.map(|piece| {
                            let (boundary, left) = piece.unwrap();
                            assert!(!left);
                            boundary
                        })
                    })
            };
            assert_chain(
                retry_chain(3, build).fragments(),
                &[p(0, 0), p(0, 1), p(1, 0), p(0, 0)],
            );
        }
    }
}

/// Both the loop and the side must be recorded exactly once, including
/// after an interruption between their two reservations. The retry must
/// still give a single positive square in the regularized arrangement.
#[test]
fn paired_growth() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = single_quadratic_loop_region(false);
        for sides in [false, true] {
            let mut bands = OffsetBands::default();
            interrupt(|token, expected| {
                let push = || bands.push(source.boundary_loops()[0].clone(), true);
                let result = if sides {
                    interrupt_growth::<bool, _>(0, token, push)
                } else {
                    interrupt_growth::<CurveRegionBoundaryLoop2, _>(0, token, push)
                };
                assert_eq!(result, Classification::Uncertain(expected));
                assert!(bands.is_empty());
            });
            decided(bands.push(source.boundary_loops()[0].clone(), true));
            let retry = bands.regularized(&policy).unwrap();
            check_polygon(
                &retry,
                &[p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
                r!(4),
                &policy,
            );
        }
    }
}

/// The outer operation must still describe an offset after a nested
/// allocation or work interruption. A refusal cannot be a geometric miss.
fn offset_blocker(result: ExactCurveResult<CurveOutcome<CurveRegion2>>, reason: UncertaintyReason) {
    if reason == UncertaintyReason::StorageUnavailable {
        assert_storage_blocker(result, CurveOperation2::Offset);
    } else {
        assert!(matches!(result,Err(ExactCurveError::Blocked(blocker))
            if blocker.operation()==CurveOperation2::Offset && blocker.reason()==reason));
    }
}

/// A four-unit segment stroked at unit half-width with square caps
/// covers precisely [−1,5] × [−1,1]. Both the loop and side tables must admit all
/// three bands before the central rectangle or either cap is published.
#[test]
fn square_cap_band_tables() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let line = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let path = CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap();
        let build = || {
            CurveRegion2::stroke_path_with_policy(
                &path,
                Real::one(),
                &OffsetCornerStyle2::Round,
                OffsetCap::Square,
                &policy,
            )
        };
        interrupt(|token, reason| {
            offset_blocker(
                interrupt_workspace_for::<CurveRegionBoundaryLoop2, _>(3, 0, token, build),
                reason,
            )
        });
        interrupt(|token, reason| {
            offset_blocker(
                interrupt_workspace_for::<bool, _>(3, 0, token, build),
                reason,
            )
        });
        let stroke = certified(build().unwrap());
        check_polygon(
            &stroke,
            &[p(-1, -1), p(5, -1), p(5, 1), p(-1, 1)],
            r!(12),
            &policy,
        );
    }
}

/// Dilate the two-unit square by one half. The walk plans four spans
/// and up to eight join pieces. Bevels use four of those join slots.
/// Erode the same source through the paired band arrangement.
#[test]
fn signed_square_offset_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = single_quadratic_loop_region(false)
            .regularized_region_raw(&policy)
            .unwrap();
        let expand = || source.offset_with_policy(r!(1 / 2), &OffsetCornerStyle2::Bevel, &policy);
        interrupt(|token, reason| {
            offset_blocker(
                interrupt_workspace_for::<BezierSplitFragment2, _>(12, 0, token, expand),
                reason,
            )
        });
        interrupt(|token, reason| {
            offset_blocker(
                interrupt_workspace_for::<CurveRegionFragmentSource2, _>(8, 0, token, expand),
                reason,
            )
        });
        let outer = certified(expand().unwrap());
        let half = |x, y| Point2::new(q(x, 2), q(y, 2));
        check_polygon(
            &outer,
            &[
                half(0, -1),
                half(4, -1),
                half(5, 0),
                half(5, 4),
                half(4, 5),
                half(0, 5),
                half(-1, 4),
                half(-1, 0),
            ],
            r!(17 / 2),
            &policy,
        );
        let shrink = || source.offset_with_policy(r!(-1 / 2), &OffsetCornerStyle2::Bevel, &policy);
        interrupt(|token, reason| {
            offset_blocker(
                interrupt_growth::<CurveRegionBoundaryLoop2, _>(0, token, shrink),
                reason,
            )
        });
        let inner = certified(shrink().unwrap());
        check_polygon(
            &inner,
            &[half(1, 1), half(3, 1), half(3, 3), half(1, 3)],
            r!(1),
            &policy,
        );
    }
}

/// A square of width two excludes disks of radius greater than one.
/// Equality must decline this shortcut. A retained rational loop is
/// outside the polynomial control-hull proof, even at a large radius.
#[test]
fn strip_exclusion_is_strict() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = single_quadratic_loop_region(false);
        let test = |r| source.boundary_fits_strip_narrower_than(&r, &policy);
        after_denial(|| {
            assert_eq!(
                test(r!(3 / 2)),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert!(!decided(test(r!(1))));
        assert!(decided(test(r!(3 / 2))));
        let empty = certified(
            source
                .offset_with_policy(r!(-3 / 2), &OffsetCornerStyle2::Round, &policy)
                .unwrap(),
        );
        assert!(empty.is_empty());
        assert!(
            empty
                .boolean_region_raw(&source, BooleanOp::Intersection, &policy)
                .unwrap()
                .is_empty()
        );
        let retained = CurveRegion2::new(vec![crate::test_support::cubic_loop(&policy)]).unwrap();
        assert!(!decided(
            retained.boundary_fits_strip_narrower_than(&r!(100), &policy)
        ));
    }
}

/// The upper edge has two cubic interior controls at height three.
/// Both must participate in the strip test despite the endpoints at
/// height two. Subdividing the lower edge past the search limit must
/// decline only the shortcut, leaving the valid region available.
#[test]
fn strip_includes_cubic_controls_and_bounds_the_search() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for n in [253, 254] {
            let width = 2 * n;
            let mut edges: Vec<_> = (0..n)
                .map(|i| quadratic_fragment(p(2 * i, 0), p(2 * i + 1, 0), p(2 * i + 2, 0)))
                .collect();
            edges.extend([
                quadratic_fragment(p(width, 0), p(width, 1), p(width, 2)),
                materialized_offset_fragment(BezierSubcurve2::Cubic(CubicBezier2::new(
                    p(width, 2),
                    p(width - 1, 3),
                    p(1, 3),
                    p(0, 2),
                ))),
                quadratic_fragment(p(0, 2), p(0, 1), p(0, 0)),
            ]);
            let boundary = CurveRegionBoundaryLoop2::new(edges, &policy).unwrap();
            let region = CurveRegion2::new(vec![boundary]).unwrap();
            let fits = |radius| decided(region.boundary_fits_strip_narrower_than(&radius, &policy));
            assert!(!fits(r!(5 / 4)));
            assert!(!fits(r!(3 / 2)));
            assert_eq!(fits(r!(2)), n == 253);
            assert_eq!(region.boundary_loops()[0].len(), n as usize + 3);
        }
    }
}
