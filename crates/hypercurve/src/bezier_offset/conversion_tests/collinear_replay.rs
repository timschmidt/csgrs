//! Evidence and traversal on finite collinear intersections.

use super::chord_builders::horizontal;
use super::chord_pair_replay::qualified_horizontal;
use super::*;
use crate::test_support::{check_rational_dispatch, decided_ok};

/// Unit-parameter affine line at y = 1 in the requested x direction.
fn affine(a: i32, b: i32) -> RationalBezier2 {
    RationalBezier2::try_new(
        vec![Point2::from_values(a, 1), Point2::from_values(b, 1)],
        vec![Real::one(); 2],
    )
    .unwrap()
}

/// A partially shared segment has the same two points in each chart,
/// ordered along the first chord even when the second runs backward.
#[test]
fn partial_overlap() {
    let policy = CurveContext::APPROXIMATE_512;
    let a = qualified_horizontal();
    let b = horizontal(-1, 5);
    for (first, second) in [(&a, &b), (&b, &a)] {
        for (first, reverse_first) in [(first.clone(), false), (first.reversed().unwrap(), true)] {
            for (second, reverse_second) in
                [(second.clone(), false), (second.reversed().unwrap(), true)]
            {
                let result = qualified_replay(|| first.chord_intersections(&second, &policy));
                let BezierAlgebraicChordPairIntersection2::Overlap(overlap) = result else {
                    panic!("expected overlap")
                };
                assert_eq!(
                    overlap.orientation,
                    if reverse_first == reverse_second {
                        CurveOverlapOrientation2::Same
                    } else {
                        CurveOverlapOrientation2::Reversed
                    }
                );
                for (i, x) in (if reverse_first { [3, -1] } else { [-1, 3] })
                    .into_iter()
                    .enumerate()
                {
                    let point = Point2::from_values(x, 1);
                    assert_eq!(overlap.first_range[i].point().coordinates(), Some(&point));
                    assert_eq!(overlap.second_range[i].point().coordinates(), Some(&point));
                }
            }
        }
    }
}

/// Even a separation from exact boxes uses the originating finite chord.
#[test]
fn disjoint_pair() {
    let a = qualified_horizontal();
    let b = horizontal(4, 5);
    for (first, second) in [(&a, &b), (&b, &a)] {
        let result =
            qualified_replay(|| first.chord_intersections(second, &CurveContext::APPROXIMATE_512));
        assert!(matches!(
            result,
            BezierAlgebraicChordPairIntersection2::Disjoint
        ));
    }
}

/// A cardinal crossing uses both selected supports even when its coordinates are integers.
#[test]
fn transverse_pair() {
    let a = qualified_horizontal();
    let b = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(0, 0).into(),
        pt!(0, 2).into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        &CurveContext::STRICT,
    )
    .unwrap();
    for (first, second, expected) in [(&a, &b, RealSign::Positive), (&b, &a, RealSign::Negative)] {
        let result =
            qualified_replay(|| first.chord_intersections(second, &CurveContext::APPROXIMATE_512));
        let BezierAlgebraicChordPairIntersection2::Contact(contact) = result else {
            panic!("one crossing")
        };
        assert_eq!(contact.tangent_cross_sign, expected);
    }
}

/// The same support in opposite directions has a full reversed overlap.
#[test]
fn shared_support() {
    let a = qualified_horizontal();
    let b = a.reversed().unwrap();
    let result =
        qualified_replay(|| a.collinear_chord_intersections(&b, &CurveContext::APPROXIMATE_512));
    assert!(
        matches!(result,BezierAlgebraicChordPairIntersection2::Overlap(part) if part.orientation == CurveOverlapOrientation2::Reversed)
    );
}

/// Disjoint rational and chord domains still need the chord traversal.
#[test]
fn disjoint_rational() {
    let a = qualified_horizontal();
    let source = affine(4, 6);
    let result = qualified_replay(|| {
        a.collinear_rational_intersections(
            &source,
            &CurveParameterRange2::unit(),
            None,
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert!(
        matches!(result,BezierAlgebraicChordRationalIntersections2::Contacts(c) if c.is_empty())
    );
}

/// A shared endpoint is one contact unless explicitly excluded.
#[test]
fn rational_contact() {
    let a = qualified_horizontal();
    let source = affine(3, 6);
    for exclude in [None, Some(CurveParameter2::from(Real::zero()))] {
        let result = qualified_replay(|| {
            a.collinear_rational_intersections(
                &source,
                &CurveParameterRange2::unit(),
                exclude.as_ref(),
                &CurveContext::APPROXIMATE_512,
            )
        });
        let BezierAlgebraicChordRationalIntersections2::Contacts(c) = result else {
            panic!("expected contact list")
        };
        assert_eq!(c.len(), usize::from(exclude.is_none()));
        if let Some(contact) = c.first() {
            assert_eq!(contact.point.coordinates(), Some(&pt!(3, 1)));
            assert_eq!(contact.tangent_cross_sign, RealSign::Zero);
            assert_eq!(contact.chord_parameter.endpoint_of(&a), Some(true));
        }
    }
}

/// The descending source reaches the chord's start at its own end.
#[test]
fn rational_overlap() {
    let a = qualified_horizontal();
    let source = affine(3, -3);
    let result = qualified_replay(|| {
        a.collinear_rational_intersections(
            &source,
            &CurveParameterRange2::unit(),
            None,
            &CurveContext::APPROXIMATE_512,
        )
    });
    let BezierAlgebraicChordRationalIntersections2::Overlaps(v) = result else {
        panic!("full overlap")
    };
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].orientation, CurveOverlapOrientation2::Reversed);
    assert_eq!(v[0].chord_range[0].endpoint_of(&a), Some(false));
    assert_eq!(v[0].chord_range[1].endpoint_of(&a), Some(true));
}

/// Cutting a strict subrange uses the partition route. Both endpoint
/// points remain selected by the rational source's parameter chart.
#[test]
fn partitioned_overlap() {
    let a = qualified_horizontal();
    let source = affine(-4, 4);
    let policy = CurveContext::APPROXIMATE_512;
    let range = CurveParameterRange2::try_new(r!(1 / 4).into(), r!(3 / 4).into()).unwrap();
    let result =
        qualified_replay(|| a.collinear_rational_intersections(&source, &range, None, &policy));
    let BezierAlgebraicChordRationalIntersections2::Overlaps(v) = result else {
        panic!("strict subrange")
    };
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].source_range, range);
    for (cut, x) in v[0].chord_range.iter().zip([-2, 2]) {
        assert!(qualified_observation(|| crate::test_support::decided(
            cut.point()
                .same_point(&Point2::from_values(x, 1).into(), &policy)
        )));
    }
}

/// A chord's chosen coordinate runs backward on reversal.
#[test]
fn parameter_order() {
    let a = qualified_horizontal();
    for (chord, expected) in [
        (a.clone(), std::cmp::Ordering::Less),
        (a.reversed().unwrap(), std::cmp::Ordering::Greater),
    ] {
        assert_eq!(
            qualified_replay(|| chord.point_parameter_order(
                a.start(),
                a.end(),
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// Whole-support rejection uses the original direction even for exact endpoints.
#[test]
fn support_line() {
    let a = qualified_horizontal();
    for (y, expected) in [(0, true), (1, false)] {
        let line = LineSeg2::try_new(Point2::from_values(0, y), Point2::from_values(1, y)).unwrap();
        assert_eq!(
            qualified_replay(|| a
                .has_non_collinear_support_with_exact_line(&line, &CurveContext::APPROXIMATE_512)),
            expected
        );
    }
}

/// Both endpoints lie above the x axis, hence the whole finite chord does.
#[test]
fn one_sided_chord() {
    let a = qualified_horizontal();
    let line = LineSeg2::try_new(pt!(0, 0), pt!(1, 0)).unwrap();
    assert!(qualified_replay(|| a.is_strictly_one_sided_of_exact_line(
        &line,
        &CurveContext::APPROXIMATE_512
    )));
}

/// A positive-weight control hull above the support cannot cross it.
#[test]
fn one_sided_hull() {
    let a = qualified_horizontal();
    let source =
        RationalBezier2::try_new(vec![pt!(-3, 2), pt!(0, 4), pt!(3, 2)], vec![Real::one(); 3])
            .unwrap();
    assert!(qualified_replay(|| a
        .rational_control_hull_is_strictly_one_sided(
            &source,
            &CurveParameterRange2::unit(),
            &CurveContext::APPROXIMATE_512
        )));
}

/// Exact contact and separation keep the same meanings under both policies.
#[test]
fn strict_pair_control() {
    let a = horizontal(-3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (start, n) in [(3, 1), (4, 0)] {
            let result = decided_ok(a.chord_intersections(&horizontal(start, 5), &policy));
            match result {
                BezierAlgebraicChordPairIntersection2::Contact(contact) => {
                    assert_eq!(n, 1);
                    assert_eq!(contact.point.coordinates(), Some(&pt!(3, 1)));
                    assert_eq!(contact.tangent_cross_sign, RealSign::Zero);
                }
                BezierAlgebraicChordPairIntersection2::Disjoint => assert_eq!(n, 0),
                BezierAlgebraicChordPairIntersection2::Overlap(_) => panic!("no shared interval"),
            }
        }
    }
}

/// Exact extrema are still properties of the finite selected traversal.
#[test]
fn qualified_bounds() {
    let a = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    for local in [true, false] {
        let bounds = qualified_replay(|| {
            if local {
                a.conservative_local_bounds_refined(0, &policy)
            } else {
                a.conservative_bounds(&policy)
            }
        });
        assert_eq!(bounds.min(), &pt!(-3, 1));
        assert_eq!(bounds.max(), &pt!(3, 1));
    }
}

/// The enclosing rational kernel must propagate a rejected finite pair.
#[test]
fn rational_rejection() {
    let a = qualified_horizontal();
    let source = affine(4, 6);
    let result = qualified_replay(|| {
        a.rational_intersections(
            &source,
            &CurveParameterRange2::unit(),
            None,
            &CurveContext::APPROXIMATE_512,
        )
    });
    assert!(
        matches!(result,BezierAlgebraicChordRationalIntersections2::Contacts(c) if c.is_empty())
    );
}

/// Retain a qualified traversal from (0,0) to (t,1) for t²=1/2.
/// The endpoint itself is selected under strict predicates.
fn slanted() -> (
    BezierAlgebraicChord2,
    RationalBezier2,
    BezierAlgebraicParameter2,
) {
    let source = affine(0, 1);
    let root = crate::test_support::sqrt_half_parameter();
    let end = CurvePoint2::from(decided_ok(
        source.point_at_algebraic_parameter(&root, &CurveContext::STRICT),
    ));
    let policy = CurveContext::APPROXIMATE_512;
    let chord = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
            pt!(0, 0).into(),
            end,
            Axis2::Y,
            true,
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    (chord, source, root)
}

/// The two parameter axes must retain the root even though the origin is constant.
#[test]
fn support_system() {
    let (a, _, root) = slanted();
    let policy = CurveContext::APPROXIMATE_512;
    let query = || a.independent_support_system(&policy);
    let system = qualified_replay(query);
    qualified_observation(|| decided_ok(check_rational_dispatch((2, 5), query)));
    assert_eq!(system.chord_denominator_sign, RealSign::Positive);
    for axis in [system.first_parameter, system.second_parameter] {
        assert!(decided_ok(axis.same_value(
            &BezierParameter2::Algebraic(root.clone()),
            &policy
        )));
    }
}

/// The chord from (0,0) to (t,1) meets (s,1) where t−s vanishes.
/// The retained endpoint parameter is the first axis. Check the full
/// determinant so an axis swap or sign reversal cannot pass at s=t.
#[test]
fn source_system() {
    let (a, source, root) = slanted();
    let policy = CurveContext::APPROXIMATE_512;
    let query = || a.source_incidence_system(&source, &root, &policy);
    let system = qualified_replay(query);
    qualified_observation(|| decided_ok(check_rational_dispatch((2, 19), query)));
    assert_eq!(system.chord_denominator_sign, RealSign::Positive);
    assert_eq!(system.line_x, vec![Real::zero(), Real::one()]);
    assert_eq!(system.line_y, vec![Real::one()]);
    assert_eq!(
        system.incidence,
        crate::test_support::bivariate(&[&[0, -1], &[1, 0]])
    );
}

/// A finite tangent decision must consume the collinear direction flags.
#[test]
fn collinear_orientation() {
    let a = qualified_horizontal();
    let b = horizontal(-1, 5).reversed().unwrap();
    for (first, second) in [(&a, &b), (&b, &a)] {
        assert!(qualified_replay(|| first.collinear_traversal_reversed(
            second,
            &CurveContext::APPROXIMATE_512
        )));
    }
}

/// On `[2,3]` the regular interior of x=(t−2)² traverses `[0,1]`
/// eastward. Its unit left offset is the segment at y=1.
/// The strict direction proof must allow a qualified finite clip.
#[test]
fn regular_component() {
    let source =
        RationalBezier2::try_new(vec![pt!(4, 0), pt!(2, 0), pt!(1, 0)], vec![Real::one(); 3])
            .unwrap()
            .parallel_left(Real::one())
            .unwrap();
    let range = CurveParameterRange2::try_new(Real::from(2).into(), Real::from(3).into()).unwrap();
    let component = decided_ok(
        source.exact_rational_parallel_component_on_regular_range(&range, &CurveContext::STRICT),
    )
    .unwrap();
    assert!(component.support_line().is_some());
    let chord = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    let result = qualified_replay(|| {
        chord.collinear_rational_intersections_on_regular_component(&component, None, &policy)
    });
    let BezierAlgebraicChordRationalIntersections2::Overlaps(v) = result else {
        panic!("one regular overlap")
    };
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].source_range, range);
    assert_eq!(v[0].orientation, CurveOverlapOrientation2::Same);
    for (cut, x) in v[0].chord_range.iter().zip([0, 1]) {
        assert!(qualified_observation(|| crate::test_support::decided(
            cut.point()
                .same_point(&Point2::from_values(x, 1).into(), &policy)
        )));
    }
}

/// A rational line may need a contact or an interval in the general
/// rational result. Refusal of the output slot must stop specialization.
#[test]
fn affine_output_refusal_and_retry() {
    let chord = horizontal(-3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, overlap) in [(affine(3, 6), false), (affine(3, -3), true)] {
            let query = || chord.exact_linear_rational_intersections(&source, &policy);
            assert!(matches!(
                crate::storage::with_refused_workspace(1, 0, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            match decided_ok(query()).unwrap() {
                BezierAlgebraicChordRationalIntersections2::Contacts(points) => {
                    assert!(!overlap);
                    let [point] = points.as_slice() else {
                        panic!("one endpoint")
                    };
                    assert_eq!(point.point.coordinates(), Some(&pt!(3, 1)));
                    assert_eq!(point.other_parameter, CurveParameter2::from(Real::zero()));
                    assert_eq!(point.tangent_cross_sign, RealSign::Zero);
                }
                BezierAlgebraicChordRationalIntersections2::Overlaps(parts) => {
                    assert!(overlap);
                    let [part] = parts.as_slice() else {
                        panic!("one shared interval")
                    };
                    assert_eq!(part.orientation, CurveOverlapOrientation2::Reversed);
                    assert_eq!(
                        part.source_range.start(),
                        &CurveParameter2::from(Real::one())
                    );
                    assert_eq!(
                        part.source_range.end(),
                        &CurveParameter2::from(Real::zero())
                    );
                }
                other => panic!("unexpected affine result {other:?}"),
            }
        }
    }
}

/// Check all three finite outcomes, distinguishing an isolated crossing
/// from a collinear endpoint. The same four comparisons must keep the
/// measured box, coordinate and collinearity proofs under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn finite_pair_dispatch() {
    use BezierAlgebraicChordPairIntersection2::{Contact, Disjoint, Overlap};
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let base = horizontal(-3, 3);
        let vertical = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(0, 2).into(),
            &policy,
        ));
        reset();
        let results = with_recording(|| {
            [
                vertical,
                horizontal(3, 6),
                horizontal(4, 6),
                horizontal(0, 5).reversed().unwrap(),
            ]
            .map(|other| decided_ok(base.chord_intersections(&other, &policy)))
        });
        let trace = take_trace();
        let [
            Contact(crossing),
            Contact(touch),
            Disjoint,
            Overlap(interval),
        ] = results
        else {
            panic!("expected a crossing, a touch, a gap and a partial overlap")
        };
        assert_eq!(crossing.tangent_cross_sign, RealSign::Positive);
        assert_eq!(touch.tangent_cross_sign, RealSign::Zero);
        assert_eq!(interval.orientation, CurveOverlapOrientation2::Reversed);
        for (operation, path, count) in [
            (
                "algebraic-chord-pair-side-kernel",
                "perpendicular-axis-coordinates",
                1,
            ),
            (
                "algebraic-chord-pair-side-kernel",
                "refined-chord-box-disjointness",
                1,
            ),
            (
                "algebraic-chord-collinear-range",
                "exact-tangent-orientation",
                2,
            ),
        ] {
            assert_eq!(
                trace.path_count("hypercurve", operation, path),
                count,
                "{path}"
            );
        }
    }
}

/// An isolated visit and a reversed overlap each need one output record.
/// Neither can be turned into a successful empty intersection.
#[test]
fn collinear_output_storage() {
    use crate::storage::refuse_workspace_for;
    let chord = horizontal(0, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (source, touch) in [(affine(3, 5), true), (affine(3, 0), false)] {
            let query = || {
                chord.collinear_rational_intersections(
                    &source,
                    &CurveParameterRange2::unit(),
                    None,
                    &policy,
                )
            };
            let denied = if touch {
                refuse_workspace_for::<BezierAlgebraicChordRationalContact2, _>(1, query)
            } else {
                refuse_workspace_for::<BezierAlgebraicChordRationalOverlap2, _>(1, query)
            };
            assert!(matches!(
                denied,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            match decided_ok(check_rational_dispatch((0, 0), query)) {
                BezierAlgebraicChordRationalIntersections2::Contacts(c) => {
                    assert!(touch);
                    assert_eq!(c.len(), 1);
                    assert_eq!(c[0].point.coordinates(), Some(&pt!(3, 1)));
                    assert_eq!(c[0].other_parameter.scalar(), Some(&r!(0)));
                    assert_eq!(c[0].chord_parameter.endpoint_of(&chord), Some(true));
                    assert_eq!(c[0].tangent_cross_sign, RealSign::Zero);
                }
                BezierAlgebraicChordRationalIntersections2::Overlaps(v) => {
                    assert!(!touch);
                    assert_eq!(v.len(), 1);
                    assert_eq!(v[0].orientation, CurveOverlapOrientation2::Reversed);
                    assert_eq!(v[0].source_range.start().scalar(), Some(&r!(1)));
                    assert_eq!(v[0].source_range.end().scalar(), Some(&r!(0)));
                }
                other => panic!("unexpected intersection {other:?}"),
            }
        }
    }
}

/// At y=1 the cubic x=12(t−1/2)²(4t−3) touches x=0 at 1/2, then
/// covers [0,3] on [3/4,1]. Its stationary cuts are 1/2 and 2/3.
/// Seven candidate cuts merge into five distinct visits. The last
/// result allocation holds the isolated contact after overlap assembly.
#[test]
fn folded_partition_storage() {
    use crate::storage::{interrupt_growth, refuse_workspace_for};
    use BezierAlgebraicChordRationalIntersections2::{ContactsAndOverlaps, Overlaps};
    use BezierAlgebraicChordRationalPartitionBoundary2 as Cut;
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_cancellable_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = horizontal(0, 3);
        let source = RationalBezier2::try_new(
            vec![pt!(-9, 1), pt!(7, 1), pt!(-5, 1), pt!(3, 1)],
            vec![r!(1); 4],
        )
        .unwrap();
        let range = CurveParameterRange2::unit();
        let query = || chord.collinear_rational_intersections(&source, &range, None, &policy);
        let cold = decided_ok(check_rational_dispatch((80, 205), query));
        for denied in [
            refuse_workspace_for::<Cut, _>(2, query),
            interrupt_growth::<Cut, _>(0, None, query),
            refuse_workspace_for::<CurveParameter2, _>(2, query),
            refuse_workspace_for::<CurveParameter2, _>(1, query),
            refuse_workspace_for::<Cut, _>(7, query),
            refuse_workspace_for::<bool, _>(5, query),
            interrupt_growth::<BezierAlgebraicChordRationalOverlap2, _>(0, None, query),
            interrupt_growth::<BezierAlgebraicChordRationalContact2, _>(0, None, query),
        ] {
            assert!(
                matches!(
                    denied,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ),
                "{denied:?}"
            );
        }
        let token = crate::CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let result = interrupt_growth::<BezierAlgebraicChordRationalContact2, _>(
                0,
                Some(token.clone()),
                query,
            );
            assert!(matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let check = |v: &[BezierAlgebraicChordRationalOverlap2]| {
            assert_eq!(v.len(), 1);
            assert_eq!(v[0].orientation, CurveOverlapOrientation2::Same);
            assert_eq!(v[0].source_range.start().scalar(), Some(&r!(3 / 4)));
            assert_eq!(v[0].source_range.end().scalar(), Some(&r!(1)));
            assert_eq!(v[0].chord_range[0].endpoint_of(&chord), Some(false));
            assert_eq!(v[0].chord_range[1].endpoint_of(&chord), Some(true));
        };
        for result in [cold, decided_ok(check_rational_dispatch((56, 143), query))] {
            let ContactsAndOverlaps { contacts, overlaps } = result else {
                panic!("both visits must survive")
            };
            assert_eq!(contacts.len(), 1);
            assert_eq!(contacts[0].other_parameter.scalar(), Some(&r!(1 / 2)));
            assert_eq!(contacts[0].chord_parameter.endpoint_of(&chord), Some(false));
            assert_eq!(contacts[0].point.coordinates(), Some(&pt!(0, 1)));
            assert_eq!(contacts[0].tangent_cross_sign, RealSign::Zero);
            check(&overlaps);
        }
        let owned = CurveParameter2::from(r!(1 / 2));
        let Overlaps(remaining) = decided_ok(chord.collinear_rational_intersections(
            &source,
            &range,
            Some(&owned),
            &policy,
        )) else {
            panic!("excluding one visit must preserve the interval")
        };
        check(&remaining);
    }
}

/// On x=4t−1 the chord's initial x=0 occurs at t=1/4. Once the
/// source basis is cached, deny the scaled weight, the difference
/// and the subsequent solver row separately. Retry the original cut.
#[test]
fn monotone_inverse_storage() {
    let chord = horizontal(0, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = affine(-1, 3);
        let bounds = [r!(0).into(), r!(1).into()];
        let query = || {
            chord.collinear_monotone_source_parameter_at_chord_endpoint(
                &source,
                chord.start(),
                &bounds,
                std::cmp::Ordering::Less,
                &policy,
            )
        };
        let check = |counts| {
            let cut = decided_ok(check_rational_dispatch(counts, query)).unwrap();
            assert_eq!(cut.scalar(), Some(&r!(1 / 4)));
        };
        check((12, 40));
        let deny = |skip| crate::storage::interrupt_workspace_for::<Real, _>(2, skip, None, query);
        for skip in 0..2 {
            assert!(matches!(deny(skip), Err(CurveError::StorageUnavailable)));
        }
        assert!(matches!(
            deny(2),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        check((12, 34));
    }
}
