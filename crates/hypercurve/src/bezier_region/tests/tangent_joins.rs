//! Offset corner direction queries with retained evidence in either operand.

use super::chord_joins::qualified_chord;
use super::*;
use crate::test_support::{after_denial, qualified_replay};

/// East and west have a negative factor in either operand order.
#[test]
fn parallel_factor() {
    let chord = qualified_chord();
    let policy = CurveContext::APPROXIMATE_512;
    let CurveTangent2::AlgebraicChord(other) =
        tangent_family_with_cardinal_direction(2, -1, 0, &CurveContext::STRICT)
    else {
        unreachable!()
    };
    for (a, b) in [(&chord, &other), (&other, &chord)] {
        assert_eq!(
            qualified_replay(|| Ok(exact_algebraic_chord_parallel_factor(a, b, &policy))),
            RealSign::Negative
        );
    }
}

/// The parallel derivative points north at zero. Reversing the source
/// traversal negates the cross but keeps the projection zero.
#[test]
fn parallel_relation() {
    let chord = qualified_chord();
    let policy = CurveContext::APPROXIMATE_512;
    let CurveTangent2::RetainedParallel {
        parallel,
        parameter,
        ..
    } = tangent_family_with_cardinal_direction(1, 0, 1, &CurveContext::STRICT)
    else {
        panic!("expected retained parallel")
    };
    for direction in [RealSign::Positive, RealSign::Negative] {
        for cross in [true, false] {
            assert_eq!(
                qualified_replay(|| Ok(exact_algebraic_chord_retained_parallel_relation(
                    &chord, &parallel, &parameter, direction, cross, &policy
                ))),
                if cross { direction } else { RealSign::Zero }
            );
        }
    }
}

/// Compare an eastward qualified chord to six certified northward
/// tangents. The cross depends on operand order, opposition does not.
#[test]
fn transverse_tangents() {
    let chord = CurveTangent2::AlgebraicChord(qualified_chord());
    let policy = CurveContext::APPROXIMATE_512;
    for family in 0..6 {
        let other = tangent_family_with_cardinal_direction(family, 0, 1, &CurveContext::STRICT);
        for (a, b, sign) in [
            (&chord, &other, RealSign::Positive),
            (&other, &chord, RealSign::Negative),
        ] {
            assert_eq!(
                qualified_replay(|| Ok(curve_tangent_cross_sign(a, b, &policy))),
                sign
            );
            assert!(!qualified_replay(|| Ok(curve_tangents_are_opposite(
                a, b, &policy
            ))));
        }
    }
}

/// Opposition needs both zero cross and negative dot. Reuse of an
/// existing sign or a circle contact must keep the chord's policy.
#[test]
fn opposite_tangents() {
    let chord = CurveTangent2::AlgebraicChord(qualified_chord());
    let policy = CurveContext::APPROXIMATE_512;
    for family in 0..6 {
        let other = tangent_family_with_cardinal_direction(family, -1, 0, &CurveContext::STRICT);
        for (a, b) in [(&chord, &other), (&other, &chord)] {
            assert!(qualified_replay(|| Ok(curve_tangents_are_opposite(
                a, b, &policy
            ))));
        }
    }
}

/// A refused scope cannot certify even a represented direction. The
/// original six-family corpus supplies the retry oracle for all pairs.
#[test]
fn refused_tangents() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let families = (0..6)
            .map(|family| tangent_family_with_cardinal_direction(family, 1, 0, &policy))
            .collect::<Vec<_>>();
        for a in &families {
            for b in &families {
                after_denial(|| {
                    assert_eq!(
                        curve_tangent_cross_sign(a, b, &policy),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                    assert_eq!(
                        curve_tangents_are_opposite(a, b, &policy),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
            }
        }
    }
}

/// A qualified chord declines under strict policy. A zero allowance
/// still admits the sign of the parabola tangent at 2t² = 1 from
/// existing evidence, so the original decline must survive.
#[test]
fn free_second_half() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let policy = &CurveContext::STRICT;
    let base = tangent_family_with_cardinal_direction(0, 1, 0, policy);
    let chord = CurveTangent2::AlgebraicChord(qualified_chord());
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let other = CurveTangent2::RetainedParallel {
        source_parallel: parallel.clone(),
        parallel,
        source_range: CurveParameterRange2::unit(),
        parameter: BezierParameter2::Algebraic(crate::test_support::sqrt_half_parameter()),
        selected_source_parameter: None,
        source_direction: RealSign::Positive,
    };
    for (a, b) in [(&chord, &other), (&other, &chord)] {
        let compare = || base.compare_filled_left_turn(a, b, policy);
        assert_eq!(
            with_budget(WorkBudget::ZERO, compare).result.unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// An eastward chord needs an approximate policy. The northeast chord’s
/// selected origin requires refinement for the determinant against north.
/// Refusal must survive the strict decline in either candidate order.
#[test]
fn refused_second_half() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let policy = &CurveContext::STRICT;
    let base = tangent_family_with_cardinal_direction(0, 0, 1, policy);
    let chord = CurveTangent2::AlgebraicChord(qualified_chord());
    for reverse in [false, true] {
        let (selected, _, _) = crate::bezier_offset::selected_fiber_chord_pair(policy);
        let other = CurveTangent2::AlgebraicChord(selected);
        let (a, b) = if reverse {
            (&other, &chord)
        } else {
            (&chord, &other)
        };
        let compare = || base.compare_filled_left_turn(a, b, policy);
        let refused = with_budget(WorkBudget::ZERO, compare);
        assert!(refused.result.is_err());
        let refused = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                compare(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(refused.result.is_err());
        assert_eq!(
            compare(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// At zero the weighted quadratic has weight one and derivative (4,0).
/// Give each attempt its own unexpanded basis so a warm cache cannot
/// bypass a refused x, y or weight row.
fn rational_east() -> CurveTangent2 {
    let parallel =
        RationalBezier2::try_new(vec![p(0, 0), p(1, 0), p(2, 1)], vec![r!(1), r!(2), r!(1)])
            .unwrap()
            .parallel_left(Real::zero())
            .unwrap();
    CurveTangent2::RetainedParallel {
        source_parallel: parallel.clone(),
        parallel,
        source_range: CurveParameterRange2::unit(),
        parameter: BezierParameter2::Exact(Real::zero()),
        selected_source_parameter: None,
        source_direction: RealSign::Positive,
    }
}

/// A refused coordinate row cannot separate two eastward spans. Exercise
/// both orders against a vector, a polynomial parallel and a chord.
#[test]
fn rational_join_projection() {
    let vertex = p(0, 0).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for family in 0..=2 {
            let east = tangent_family_with_cardinal_direction(family, 1, 0, &policy);
            for reverse in [false, true] {
                for row in 0..3 {
                    let tangent = rational_east();
                    let pair = if reverse {
                        (&east, &tangent)
                    } else {
                        (&tangent, &east)
                    };
                    let join = || offset_continues_smoothly(&vertex, &vertex, Some(pair), &policy);
                    assert_eq!(
                        crate::storage::with_refused_workspace(3, row, join),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                        "family {family}, reversed {reverse}, row {row}"
                    );
                    assert_eq!(join(), Classification::Decided(true));
                }
            }
        }
    }
}

/// From the northward reference, west precedes east in filled-left order.
/// A refusal on either candidate must stop ordering before selecting a ray.
#[test]
fn rational_turn_projection() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for family in 0..=4 {
            let north = tangent_family_with_cardinal_direction(family, 0, 1, &policy);
            let west = tangent_family_with_cardinal_direction(0, -1, 0, &policy);
            for reverse in [false, true] {
                let east = rational_east();
                let (a, b, expected) = if reverse {
                    (&east, &west, Ordering::Greater)
                } else {
                    (&west, &east, Ordering::Less)
                };
                let order = || north.compare_filled_left_turn(a, b, &policy);
                assert_eq!(
                    crate::storage::with_refused_workspace(3, 0, order),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                    "family {family}, reversed {reverse}"
                );
                assert_eq!(order(), Classification::Decided(expected));
            }
        }
    }
}

/// The convexity shortcut accepts straight continuation and left turns.
/// A right turn, reversal or missing strict evidence still permits the
/// arrangement. Refusal while reading the first derivative permits neither.
#[test]
fn rational_convex_join_projection() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (dx, dy, expected) in [(1, 0, true), (0, 1, true), (-1, 0, false), (0, -1, false)] {
            let east = rational_east();
            let next = tangent_family_with_cardinal_direction(2, dx, dy, &policy);
            let query = || join_certifies_nonnegative_turn(&east, &next, &policy);
            assert_eq!(
                crate::storage::with_refused_workspace(3, 2, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query(), Classification::Decided(expected));
        }
    }
    assert_eq!(
        join_certifies_nonnegative_turn(
            &rational_east(),
            &CurveTangent2::AlgebraicChord(qualified_chord()),
            &CurveContext::STRICT
        ),
        Classification::Decided(false)
    );
}

/// The first four-slot row belongs to a rational quadratic curvature
/// certificate during dilation and to the whole span list during erosion.
/// Retry each offset and consume the new circular boundary.
#[test]
fn circular_offset_run_storage() {
    let circle = CurvePath2::try_new(vec![
        CircularArc2::try_from_center(p(2, 0), p(-2, 0), p(0, 0), false)
            .unwrap()
            .try_into()
            .unwrap(),
        CircularArc2::try_from_center(p(-2, 0), p(2, 0), p(0, 0), false)
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let disk = CurveRegion2::try_from_boundary_paths(&[circle], FillRule::NonZero).unwrap();
    let count = disk.boundary_loops()[0].fragments().len();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for distance in [1, -1] {
            let query = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    disk.offset(Real::from(distance), &OffsetCornerStyle2::Round)
                })
                .certified()
                .unwrap()
            };
            let Err(ExactCurveError::Blocked(blocker)) =
                crate::storage::with_refused_workspace(count, 0, query)
            else {
                panic!("expected an offset storage blocker")
            };
            assert_eq!(blocker.operation(), CurveOperation2::Offset);
            assert_eq!(blocker.reason(), UncertaintyReason::StorageUnavailable);
            assert_eq!(
                blocker.family(),
                (distance > 0).then_some(CurveFamily2::RationalQuadraticBezier)
            );
            assert_eq!(blocker.counterpart_family(), None);
            let result = query().unwrap();
            let radius = 2 + distance;
            assert_eq!(result.boundary_loops().len(), 1);
            assert_eq!(
                result
                    .classify_points(&[
                        p(0, 0).into(),
                        p(radius, 0).into(),
                        p(radius + 1, 0).into()
                    ])
                    .unwrap(),
                [
                    RegionPointLocation::Inside,
                    RegionPointLocation::Boundary,
                    RegionPointLocation::Outside
                ]
            );
        }
    }
}

/// Miter options are validated before any boundary is visited. Even an
/// empty input can report this error and has no supporting line.
#[test]
fn empty_offset_invalid_limit() {
    assert!(matches!(
        CurveRegion2::empty().offset(r!(1), &OffsetCornerStyle2::Miter { limit: -r!(1) }),
        Err(ExactCurveError::Invalid {
            operation: CurveOperation2::Offset,
            cause: CurveError::InvalidOffsetOptions,
            family: None,
        })
    ));
}

/// The regular parabola turns left everywhere. Its full-range certificate
/// must surface a denied work scope before taking a wider envelope or
/// falling back to an arrangement. Reversal is a genuine geometric miss.
#[test]
fn convexity_after_denial() {
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = |reverse| {
            parallel.certifies_nonnegative_turn(&CurveParameterRange2::unit(), reverse, &policy)
        };
        after_denial(|| {
            assert_eq!(
                query(false),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            );
        });
        assert_eq!(query(false), Ok(true));
        assert_eq!(query(true), Ok(false));
    }
}
