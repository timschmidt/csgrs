//! Source ownership and qualification after a chord enters region winding.

use super::chord_joins::qualified_chord;
use super::*;
use crate::BezierAlgebraicChord2;
use crate::test_support::{after_denial, decided_ok, qualified_replay, sqrt_half_parameter};

/// Select (1+t,y) at the positive root t²=1/2, between the vertical sides.
pub(super) fn origin(y: i32) -> RationalBezierAlgebraicPointImage2 {
    let line = RationalBezier2::try_new(vec![p(1, y), p(2, y)], vec![Real::one(); 2]).unwrap();
    decided_ok(line.point_at_algebraic_parameter(&sqrt_half_parameter(), &CurveContext::STRICT))
}

/// Return the counterclockwise square `[1,3]` × `[0,2]`, with a retained
/// bottom chord and three native edges. Connectivity consumes a qualified
/// chord in its own observation, leaving the next query independent.
fn square(qualified: bool) -> CurveRegion2 {
    let policy = if qualified {
        CurveContext::APPROXIMATE_512
    } else {
        CurveContext::STRICT
    };
    let base = if qualified {
        qualified_chord()
    } else {
        decided_ok(BezierAlgebraicChord2::try_new(
            p(1, 0).into(),
            p(3, 0).into(),
            &policy,
        ))
    };
    let line = |a, b| BezierSplitFragment2::Materialized {
        curve: BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(LineSeg2::try_new(a, b).unwrap()).unwrap(),
        ),
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
    };
    let prior = policy.retained_object_policy();
    let boundary = crate::evaluate_under(policy.predicate_policy(), || {
        CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicChord(base),
                line(p(3, 0), p(3, 2)),
                line(p(3, 2), p(1, 2)),
                line(p(1, 2), p(1, 0)),
            ],
            &policy,
        )
        .unwrap()
    });
    assert_eq!(policy.retained_object_policy(), prior);
    assert_eq!(
        boundary.certainty(),
        if qualified {
            CurveCertainty::Approximate512Consumed
        } else {
            CurveCertainty::Certified
        }
    );
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary.into_unverified()],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![CurveBoundaryInteriorSide2::Left],
    )
    .unwrap()
}

/// The ray starts on the bottom edge. Omitting that crossing leaves
/// the top edge to contribute one northward and no hit southward.
#[test]
fn exact_source() {
    let region = square(false);
    let start = origin(0);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (dy, expected) in [(1, 1), (-1, 0)] {
            let query = || {
                region.algebraic_loop_windings_from_boundary_side_ray(
                    &start,
                    Real::zero(),
                    Real::from(dy),
                    0,
                    0,
                    &policy,
                )
            };
            assert_eq!(decided_ok(query()), vec![expected]);
            after_denial(|| {
                assert_eq!(
                    query().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert_eq!(decided_ok(query()), vec![expected]);
        }
    }
}

/// Replaying the same side contact under a fresh observation needs the
/// qualification of the represented bottom chord.
#[test]
fn qualified_source() {
    let region = square(true);
    let start = origin(0);
    assert_eq!(
        qualified_replay(|| region.algebraic_loop_windings_from_boundary_side_ray(
            &start,
            Real::zero(),
            Real::one(),
            0,
            0,
            &CurveContext::APPROXIMATE_512
        )),
        vec![1]
    );
}

/// The line fast path uses the bottom chord even if the selected origin
/// lies strictly above it and hence its contribution is zero.
#[test]
fn line_conversion() {
    let fragment = BezierSplitFragment2::AlgebraicChord(qualified_chord());
    let line = qualified_replay(|| {
        retained_line_fragment_segment(&fragment, &CurveContext::APPROXIMATE_512)
    });
    assert_eq!(line.start(), &p(1, 0));
    assert_eq!(line.end(), &p(3, 0));
    assert!(matches!(
        retained_line_fragment_segment(&fragment, &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// A prepared collection can outlive the observation that built it.
/// Southward from inside the square, only the qualified bottom edge crosses.
#[test]
fn prepared_collection() {
    let region = square(true);
    let policy = CurveContext::APPROXIMATE_512;
    let fragments = decided_ok(prepare_algebraic_ray_retained_fragments(
        &region.boundary_loops()[0],
        None,
        &policy,
    ));
    let start = origin(1);
    let query = decided_ok(start.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(|| algebraic_ray_retained_fragments_winding(
            &fragments,
            &query,
            &Real::zero(),
            &-Real::one(),
            None,
            false,
            &policy
        )),
        1
    );
}

/// A requested omission needs incidence on the designated chord.
/// Merely naming a chord above the origin would subtract a real crossing.
#[test]
fn missing_source_contact() {
    let policy = CurveContext::STRICT;
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        p(1, 2).into(),
        p(3, 2).into(),
        &policy,
    ));
    let fragments = [AlgebraicRayRetainedFragment2::AlgebraicChord(chord)];
    let start = origin(1);
    let query = decided_ok(start.predicate_evaluator(&policy));
    let winding = |skip| {
        algebraic_ray_retained_fragments_winding(
            &fragments,
            &query,
            &Real::zero(),
            &Real::one(),
            skip,
            true,
            &policy,
        )
    };
    assert_eq!(decided_ok(winding(None)), -1);
    assert!(matches!(winding(Some(0)), Err(CurveError::Topology(_))));
}

/// Losing the right to resolve an endpoint leaves the boundary intact.
/// Retry on the same directed edge and recover both original witnesses.
#[test]
fn endpoint_replay() {
    let region = square(false);
    let edge = &region.boundary_loops()[0].fragments()[0];
    let query = || {
        super::super::point_location::retained_fragment_algebraic_ray_endpoints(
            edge,
            &CurveContext::STRICT,
        )
    };
    after_denial(|| {
        assert_eq!(
            query().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(decided_ok(query()), [p(1, 0).into(), p(3, 0).into()]);
}

/// The source chord is the bottom of the square. Refuse the selected
/// weight sign, per-loop counts, fragment evaluators or incidence mask.
/// A retry still omits the origin and counts one crossing of the top.
#[test]
fn side_ray_storage_retry() {
    use crate::storage::{refuse_workspace_for, with_refused_workspace};
    let region = square(false);
    let selected = CurvePoint2::from(origin(0));
    let midpoint = CurvePoint2::from(p(2, 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // Only the general point route builds an incidence mask.
        for (point, refusals) in [
            (&selected, &[(1, 0), (4, 0)][..]),
            (&midpoint, &[(1, 0), (4, 0), (4, 1)][..]),
        ] {
            let ray = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    region.point_evidence_loop_windings_from_boundary_side_ray(
                        point,
                        Real::zero(),
                        Real::one(),
                        0,
                        0,
                        &policy,
                    )
                })
                .certified()
                .unwrap()
            };
            assert_eq!(decided_ok(ray()), [1]);
            for refused in [
                refuse_workspace_for::<i32, _>(1, ray),
                refuse_workspace_for::<AlgebraicRayRetainedFragment2, _>(4, ray),
                if matches!(point.0, CurvePointData2::Algebraic(_)) {
                    refuse_workspace_for::<num::BigInt, _>(1, ray)
                } else {
                    refuse_workspace_for::<bool, _>(4, ray)
                },
            ] {
                assert_eq!(
                    refused,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                );
                assert_eq!(decided_ok(ray()), [1]);
            }
            for &(slots, skip) in refusals {
                assert_eq!(
                    with_refused_workspace(slots, skip, ray).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(decided_ok(ray()), [1]);
            }
            after_denial(|| {
                assert_eq!(
                    ray().unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
        }
    }
}

/// A direct ray through the interior crosses only the right edge. The
/// exterior probe must remain unprepared after a refused ray allocation.
#[test]
fn point_ray_storage_retry() {
    use crate::curve_region_boolean::classify_retained_point_evidence_against_region_by_probe as locate;
    let region = square(false);
    let center = CurvePoint2::from(p(2, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut prepared = None;
        for (slots, skip) in [(1, 0), (4, 0), (4, 1)] {
            let result = crate::storage::with_refused_workspace(slots, skip, || {
                locate(&region, center.clone(), &policy, &mut prepared)
            });
            assert_eq!(
                result.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(prepared.is_none());
            assert_eq!(
                decided_ok(region.classify_point_evidence_by_ray(&center, &policy)),
                RegionPointLocation::Inside
            );
        }
        after_denial(|| {
            assert_eq!(
                region
                    .classify_point_evidence_by_ray(&center, &policy)
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
    }
}

/// A point on the bottom edge does not authorize skipping the top.
/// An interior point cannot serve as the origin of either side probe.
#[test]
fn represented_side_ray_validates_the_named_fragment() {
    let region = square(false);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let ray = |height, source| {
            region.point_evidence_loop_windings_from_boundary_side_ray(
                &CurvePoint2::from(p(2, height)),
                Real::zero(),
                Real::one(),
                0,
                source,
                &policy,
            )
        };
        assert!(matches!(ray(0, 2), Err(CurveError::Topology(_))));
        assert!(matches!(ray(1, 0), Err(CurveError::Topology(_))));
        assert_eq!(decided_ok(ray(0, 0)), [1]);
        assert_eq!(decided_ok(ray(2, 2)), [0]);
    }
}

/// The repeated bottom chord qualifies both the positive nonzero
/// result and the parity cancellation. Neither result is reusable as
/// an exact proof when permission is withdrawn.
#[test]
fn qualified_repeated_area() {
    use crate::test_support::qualified_observation;
    let source = square(true);
    let lap = source.boundary_loops()[0].fragments();
    for (rule, expected) in [(FillRule::EvenOdd, 0), (FillRule::NonZero, 4)] {
        let boundary = qualified_observation(|| {
            CurveRegionBoundaryLoop2::new([lap, lap].concat(), &CurveContext::APPROXIMATE_512)
                .unwrap()
        });
        let region = CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![rule],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap();
        for _ in 0..2 {
            assert_eq!(
                qualified_observation(|| region.filled_area()).unwrap(),
                Some(Real::from(expected))
            );
            let strict =
                crate::evaluate_under(crate::PredicatePolicy::STRICT, || region.filled_area());
            assert!(matches!(
                strict.certified().unwrap(),
                Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::Classification
                    && b.reason() == UncertaintyReason::Predicate
            ));
        }
    }
}
