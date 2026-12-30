//! Affine signs and retained policies in the recursive line and side predicates.

use super::chord_builders::horizontal;
use super::chord_contact_replay::check_optional_contact;
use super::chord_pair_replay::{crossing, qualified_horizontal};
use super::*;
use crate::classify::LineSide::{Left, On, Right};
use crate::test_support::{after_denial, decided, decided_ok};

/// At t²=1/2, t>0, the selected point has x=2t/(1+t) in (0,1).
/// Multiplying both weights by −1 changes only the homogeneous scale.
pub(super) fn signed_point(scale: i32, y: i32) -> CurvePoint2 {
    let source = RationalBezier2::try_new(
        vec![Point2::from_values(0, y), Point2::from_values(1, y)],
        vec![Real::from(scale), Real::from(2 * scale)],
    )
    .unwrap();
    let policy = CurveContext::STRICT;
    let point = CurvePoint2::from(decided_ok(
        source.point_at_algebraic_parameter(&crate::test_support::sqrt_half_parameter(), &policy),
    ));
    assert_eq!(
        decided_ok(recursive_projective_evidence_denominator_sign(
            &point, &policy
        )),
        if scale < 0 {
            RealSign::Negative
        } else {
            RealSign::Positive
        }
    );
    point
}

/// The orientation of y=1 depends on traversal and the affine ordinate.
#[test]
fn homogeneous_scale() {
    let line = horizontal(-3, 3);
    for scale in [1, -1] {
        for (y, forward, reverse) in [(2, Left, Right), (0, Right, Left), (1, On, On)] {
            let point = signed_point(scale, y);
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for (support, side) in [(&line, forward), (&line.reversed().unwrap(), reverse)] {
                    assert_eq!(
                        support
                            .recursive_support_line_oriented_side(&point, &policy)
                            .unwrap(),
                        Some(side),
                        "scale={scale} y={y}"
                    );
                }
            }
        }
    }
}

/// Both recursive and Cartesian fallback callers must preserve the left
/// side of the eastward support for a point at y=2.
#[test]
fn recursive_side_scale() {
    let line = horizontal(-3, 3);
    let point = signed_point(-1, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for nonzero in [true, false] {
            assert_eq!(
                decided_ok(line.recursive_projective_oriented_side(&point, nonzero, &policy)),
                Some(Left)
            );
        }
        assert_eq!(
            decided_ok(line.represented_oriented_side(&point, &policy)),
            Left
        );
    }
}

/// The diagonal y=x crosses the descending segment (x,2) to (0,−1)
/// for every 0<x<1. Its endpoints have determinants x−6 and 9−4x.
fn signed_crossing() -> (BezierAlgebraicChord2, BezierAlgebraicChord2) {
    let policy = CurveContext::STRICT;
    let a = decided_ok(BezierAlgebraicChord2::try_new(
        pt!(-2, -2).into(),
        pt!(3, 3).into(),
        &policy,
    ));
    let b = decided_ok(BezierAlgebraicChord2::try_new(
        signed_point(-1, 2),
        pt!(0, -1).into(),
        &policy,
    ));
    (a, b)
}

/// Both traversals straddle the opposite support. A different sign for
/// the selected start point would incorrectly certify separation.
#[test]
fn paired_scale() {
    let (a, b) = signed_crossing();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retain in [false, true] {
            let sides = decided_ok(a.pair_sides_by_refinement(&b, retain, &policy));
            assert!(
                matches!(
                    sides,
                    BezierAlgebraicChordPairSides2::Complete([Right, Left], [Left, Right])
                ),
                "both segments straddle the opposite line"
            );
        }
    }
}

/// Swapping the two finite chords changes only the turn at their
/// unique interior crossing, whose coordinate is x/(3−x).
#[test]
fn finite_crossing_scale() {
    let (a, b) = signed_crossing();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, sign) in [(&a, &b, RealSign::Negative), (&b, &a, RealSign::Positive)] {
            let BezierAlgebraicChordPairIntersection2::Contact(contact) =
                decided_ok(first.chord_intersections(second, &policy))
            else {
                panic!("transverse crossing")
            };
            assert_eq!(contact.tangent_cross_sign, sign);
        }
    }
}

/// A qualified line still decides the side of an ordinary exact point.
#[test]
fn compact_side() {
    let line = qualified_horizontal();
    check_optional_contact(
        || {
            line.recursive_support_line_oriented_side(
                &pt!(0, 2).into(),
                &CurveContext::APPROXIMATE_512,
            )
        },
        Left,
    );
}

/// The oriented projective line coefficients are proportional to (0,1,−1).
#[test]
fn support_line() {
    let line = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    check_optional_contact(
        || {
            line.recursive_projective_support_line(&policy).map(|v| {
                v.map(|line| {
                    [
                        line.x.exact_real_value_with_retained_witnesses(),
                        line.y.exact_real_value_with_retained_witnesses(),
                        line.denominator.exact_real_value_with_retained_witnesses(),
                    ]
                })
            })
        },
        [
            Some(Real::zero()),
            Some(Real::from(6)),
            Some(Real::from(-6)),
        ],
    );
}

/// The ordered east and north supports have positive determinant.
#[test]
fn compact_cross() {
    let a = qualified_horizontal();
    let b = crossing(0, false, false).data.second.clone();
    for norm in [false, true] {
        for (first, second, expected) in [
            (&a, &b, RealSign::Positive),
            (&b, &a, RealSign::Negative),
            (&a.reversed().unwrap(), &b, RealSign::Negative),
        ] {
            check_optional_contact(
                || {
                    first.recursive_support_tangent_cross_sign(
                        second,
                        norm,
                        &CurveContext::APPROXIMATE_512,
                    )
                },
                expected,
            );
        }
    }
}

/// The exact cardinal shortcut depends on the retained direction.
#[test]
fn joint_side() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(
            || a.joint_field_oriented_side(&pt!(0, 2).into(), &CurveContext::APPROXIMATE_512)
        ),
        Left
    );
}

/// Retaining an exact endpoint is enough to prove incidence and still
/// consumes the qualification of the support that owns the endpoint.
#[test]
fn shared_endpoint() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(
            || a.oriented_side_by_refinement(a.start(), &CurveContext::APPROXIMATE_512)
        ),
        On
    );
}

/// Local-only refinement uses the chord even on the first box.
#[test]
fn local_side() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| a.strict_oriented_side_by_local_interval_refinement(
            &pt!(0, 0).into(),
            &CurveContext::APPROXIMATE_512
        )),
        Right
    );
}

/// The short refinement path must also preserve inherited certainty.
#[test]
fn fast_side() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| a.strict_oriented_side_by_fast_refinement(
            &pt!(0, 2).into(),
            &CurveContext::APPROXIMATE_512
        )),
        Left
    );
}

/// The general projective determinant must retain the chord policy.
#[test]
fn projective_side() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| a.recursive_projective_oriented_side(
            &pt!(0, 2).into(),
            true,
            &CurveContext::APPROXIMATE_512
        )),
        Some(Left)
    );
}

/// A Cartesian point on the line still requires the directed support.
#[test]
fn represented_side() {
    let a = qualified_horizontal();
    assert_eq!(
        qualified_replay(
            || a.represented_oriented_side(&pt!(0, 1).into(), &CurveContext::APPROXIMATE_512)
        ),
        On
    );
}

/// The retained horizontal is the only qualified input. A transverse
/// pair uses it in either operand order, with or without incidence reuse.
#[test]
fn pair_sides() {
    let a = qualified_horizontal();
    let b = crossing(0, false, false).data.second.clone();
    for retain in [false, true] {
        for (first, second, expected) in [
            (&a, &b, ([Left, Right], [Right, Left])),
            (&b, &a, ([Right, Left], [Left, Right])),
        ] {
            let result = qualified_replay(|| {
                first.pair_sides_by_refinement(second, retain, &CurveContext::APPROXIMATE_512)
            });
            let BezierAlgebraicChordPairSides2::Complete(x, y) = result else {
                panic!("crossing")
            };
            assert_eq!((x, y), expected);
        }
    }
}

/// Refusing work must prevent publication even on a strict cardinal line.
#[test]
fn denied_line() {
    let line = horizontal(-3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || line.recursive_projective_support_line(&policy);
        after_denial(|| {
            assert!(matches!(
                query(),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        assert!(query().unwrap().is_some());
    }
}

/// A vertical segment through the middle of the horizontal, with unit speed scaled by four.
fn vertical_source() -> RationalBezier2 {
    RationalBezier2::try_new(vec![pt!(0, -1), pt!(0, 3)], vec![Real::one(); 2]).unwrap()
}

/// Both positive-weight projective endpoints carry the construction policy.
#[test]
fn endpoints() {
    let a = qualified_horizontal();
    let endpoints =
        qualified_replay(|| a.recursive_projective_endpoints(&CurveContext::APPROXIMATE_512))
            .unwrap();
    assert_eq!(
        endpoints.map(|p| decided(p.exact_point_with_retained_witnesses())),
        [Some(pt!(-3, 1)), Some(pt!(3, 1))]
    );
}

/// Displaced and direction endpoints agree on an undisplaced chord.
#[test]
fn direction_frame() {
    let a = qualified_horizontal();
    let frame = qualified_replay(|| {
        a.recursive_projective_endpoints_with_direction(&CurveContext::APPROXIMATE_512)
    })
    .unwrap();
    for points in [frame.displaced, frame.direction_endpoints] {
        assert_eq!(
            points.map(|p| decided(p.exact_point_with_retained_witnesses())),
            [Some(pt!(-3, 1)), Some(pt!(3, 1))]
        );
    }
}

/// Building the rational incidence equation consumes the supporting line.
#[test]
fn rational_system() {
    let a = qualified_horizontal();
    let source = vertical_source();
    let system = qualified_replay(|| {
        a.recursive_projective_rational_system(&source, &CurveContext::APPROXIMATE_512)
    })
    .unwrap();
    assert_eq!(
        decided(system.start.unwrap().exact_point_with_retained_witnesses()),
        Some(pt!(-3, 1))
    );
    assert_eq!(
        decided(system.end.unwrap().exact_point_with_retained_witnesses()),
        Some(pt!(3, 1))
    );
}

/// The vertical's unit left parallel lies at x=−1. A finite-system
/// request must retain coordinate differences for clipping.
#[test]
fn parallel_system() {
    let a = qualified_horizontal();
    let source = vertical_source().parallel_left(Real::one()).unwrap();
    for clip in [false, true] {
        let system = qualified_replay(|| {
            a.recursive_projective_parallel_system_with_frame(
                &source,
                None,
                clip,
                &CurveContext::APPROXIMATE_512,
            )
        })
        .unwrap();
        assert_eq!(system.coordinate_differences.is_some(), clip);
    }
}

/// A qualified carrier cannot enter a new strict query even on shared
/// endpoints or when the choice of an axis is already known.
#[test]
fn strict_rejection() {
    let a = qualified_horizontal();
    let policy = CurveContext::STRICT;
    assert_eq!(
        a.joint_field_oriented_side(a.start(), &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
    assert_eq!(
        a.recursive_projective_oriented_side(a.start(), false, &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
    assert_eq!(
        a.represented_oriented_side(a.start(), &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
    assert_eq!(
        a.recursive_support_line_oriented_side(a.start(), &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    );
    assert!(matches!(
        a.recursive_projective_support_line(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        a.recursive_projective_endpoints(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        a.recursive_projective_endpoints_with_direction(&policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    let source = vertical_source();
    assert!(matches!(
        a.recursive_projective_rational_system(&source, &policy),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert!(matches!(
        a.recursive_projective_parallel_system_with_frame(
            &source.parallel_left(Real::one()).unwrap(),
            None,
            true,
            &policy
        ),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// Keep the lower endpoint as a constructed support intersection.
/// This representation sends the finite pair through the batched sides.
#[test]
fn generated_crossing_scale() {
    let (a, b) = signed_crossing();
    let b = BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
        b.start().clone(),
        crossing(-1, false, false).into(),
        Axis2::Y,
        false,
        &CurveContext::STRICT,
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, sign) in [
            (&a, &b, RealSign::Negative),
            (&b, &a, RealSign::Positive),
            (&a.reversed().unwrap(), &b, RealSign::Positive),
            (&b.reversed().unwrap(), &a, RealSign::Negative),
        ] {
            let BezierAlgebraicChordPairIntersection2::Contact(contact) =
                decided_ok(first.chord_intersections(second, &policy))
            else {
                panic!("transverse crossing")
            };
            assert_eq!(contact.tangent_cross_sign, sign);
            let point = contact.point();
            let t = r!(1 / 2).sqrt().unwrap();
            let u = ((Real::from(2) * &t) / (Real::from(3) + t)).unwrap();
            assert!(crate::test_support::decided(
                point.same_point(&Point2::new(u.clone(), u).into(), &policy)
            ));
        }
    }
}

/// The original selected endpoint may have negative weight. Both
/// projective endpoints used to build the line must have positive weight.
#[test]
fn positive_frame() {
    let (_, chord) = signed_crossing();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for support in [&chord, &chord.reversed().unwrap()] {
            let points = decided_ok(support.recursive_projective_endpoints(&policy)).unwrap();
            for p in points {
                assert_eq!(
                    decided_ok(p.denominator.sign_with_nonzero_certificate()),
                    RealSign::Positive
                );
            }
        }
    }
}

/// The parallel is (−1,4t−1), so only t=1/2 satisfies y=1.
/// Replaying a supplied candidate must check the original equation.
#[test]
fn candidate_replay() {
    check_candidates();
}

/// Replay in a qualified outer operation, then start an independent
/// clipping query on the same thread. The outer receipt must stay
/// qualified while the exact arch keeps its certified dispatch.
#[test]
fn clipping_after_qualified_replay() {
    qualified_observation(|| {
        check_candidates();
        check_clipping();
    });
}

/// Supply both a spurious endpoint and the true vertical crossing.
fn check_candidates() {
    let a = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    let source = vertical_source().parallel_left(Real::one()).unwrap();
    let system = decided_ok(qualified_observation(|| {
        a.recursive_projective_parallel_system_with_frame(&source, None, true, &policy)
    }))
    .unwrap();
    let result = qualified_replay(|| {
        a.recursive_projective_parallel_contacts(
            &source,
            &system,
            vec![Real::zero().into(), r!(1 / 2).into()],
            BezierRecursiveParallelCandidateEvidence2::Replay,
            None,
            None,
            true,
            &policy,
        )
    });
    let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) = result else {
        panic!("isolated crossing")
    };
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].parallel_parameter().scalar(), Some(&r!(1 / 2)));
    assert_eq!(contacts[0].tangent_cross_sign(), RealSign::Positive);
}

/// Materializing the set of parallel contacts uses the same traversal
/// as replaying one candidate. The chosen half-parameter lies inside.
#[test]
fn parallel_contact() {
    let a = qualified_horizontal();
    let source = vertical_source().parallel_left(Real::one()).unwrap();
    let result =
        qualified_replay(|| a.parallel_intersections(&source, &CurveContext::APPROXIMATE_512));
    let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) = result else {
        panic!("isolated crossing")
    };
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].tangent_cross_sign(), RealSign::Positive);
    assert!(crate::test_support::decided(
        contacts[0]
            .point()
            .same_point(&pt!(-1, 1).into(), &CurveContext::APPROXIMATE_512)
    ));
}

/// A disjoint parallel at x=−4 has no finite contacts. An exhausted
/// work scope must not certify this conclusion from an empty list.
#[test]
fn empty_candidates() {
    let a = horizontal(-3, 3);
    let source = vertical_source().parallel_left(Real::from(4)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let system = decided_ok(
            a.recursive_projective_parallel_system_with_frame(&source, None, true, &policy),
        )
        .unwrap();
        let query = || {
            a.recursive_projective_parallel_contacts(
                &source,
                &system,
                Vec::new(),
                BezierRecursiveParallelCandidateEvidence2::Replay,
                None,
                None,
                true,
                &policy,
            )
        };
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        assert!(
            matches!(decided_ok(query()),BezierAlgebraicChordParallelIntersections2::Contacts(v) if v.is_empty())
        );
    }
}

/// Classifying an ordinary point by a cached cardinal direction
/// requires the same replay permission as the general determinant.
#[test]
fn axis_side() {
    let line = qualified_horizontal();
    let direction = line.certified_axis_direction().unwrap();
    assert_eq!(
        qualified_replay(|| Ok(line
            .axis_oriented_side(&pt!(1, 2).into(), direction, &CurveContext::APPROXIMATE_512)
            .unwrap())),
        Left
    );
}

/// A chord from the center to the upper contact should reuse the
/// circle's local frame. Its traversal was selected in a prior operation.
#[test]
fn center_frame() {
    let contact = cusp_contact::vertical_contact(2, &CurveContext::STRICT);
    let center = decided_ok(
        contact
            .map_contact()
            .0
            .data
            .semicircle
            .center_point_evidence(&CurveContext::STRICT),
    );
    let policy = CurveContext::APPROXIMATE_512;
    let chord = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            center.clone(),
            contact.clone().into(),
            BezierAlgebraicChordAxisDirection2::PositiveY,
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    for (line, expected) in [
        (&chord, [Some(pt!(0, 0)), Some(pt!(0, 1))]),
        (
            &chord.reversed().unwrap(),
            [Some(pt!(0, 1)), Some(pt!(0, 0))],
        ),
    ] {
        check_optional_contact(
            || {
                line.recursive_cusp_contact_frame_endpoints(&policy)
                    .map(|frame| {
                        frame.map(|ends| {
                            ends.map(|p| decided(p.exact_point_with_retained_witnesses()))
                        })
                    })
            },
            expected,
        );
    }
}

/// An exact point needs no new field generators. Refused work still
/// prevents the positive-denominator importer from publishing it.
#[test]
fn import_refusal() {
    let point = CurvePoint2::from(pt!(2, -1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || positive_recursive_projective_evidence_points(&[&point], &policy);
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let points = decided_ok(query()).unwrap();
        assert_eq!(points.len(), 1);
        assert_eq!(
            decided(points[0].exact_point_with_retained_witnesses()),
            Some(pt!(2, -1))
        );
    }
}

/// For x=1/2 the equation 2t−2x=0 has a single root at 1/2.
/// A denied projection must stop before a fallback can publish it.
#[test]
fn projection_refusal() {
    let polynomial = trivariate_multi_affine([0, 2, 0, 0, -2, 0, 0, 0]);
    let first = BezierParameter2::Exact(r!(1 / 2));
    let second = BezierParameter2::Exact(Real::zero());
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            selected_trivariate_third_axis_parameters(
                &polynomial,
                &first,
                &second,
                SelectedThirdAxisDomain2::Finite(&range),
                &policy,
            )
        };
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let BezierAlgebraicFiberProjection2::Parameters(parameters) = decided_ok(query()) else {
            panic!("one isolated root")
        };
        assert_eq!(parameters.len(), 1);
        assert!(decided_ok(parameters[0].same_value(&first, &policy)));
    }
}

/// A support-only system has no differences against finite endpoints.
/// A caller requesting finite clipping must receive a typed decline.
#[test]
fn missing_clip() {
    let a = horizontal(-3, 3);
    let source = vertical_source().parallel_left(Real::one()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let system = decided_ok(
            a.recursive_projective_parallel_system_with_frame(&source, None, false, &policy),
        )
        .unwrap();
        assert!(system.coordinate_differences.is_none());
        let query = |system| {
            a.recursive_projective_parallel_contacts(
                &source,
                system,
                vec![r!(1 / 2).into()],
                BezierRecursiveParallelCandidateEvidence2::Replay,
                None,
                None,
                true,
                &policy,
            )
        };
        assert!(matches!(
            query(&system),
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        ));
        let complete = decided_ok(
            a.recursive_projective_parallel_system_with_frame(&source, None, true, &policy),
        )
        .unwrap();
        let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) =
            decided_ok(query(&complete))
        else {
            panic!("one contact")
        };
        assert_eq!(contacts.len(), 1);
        assert_eq!(contacts[0].parallel_parameter().scalar(), Some(&r!(1 / 2)));
    }
}

/// Unit tangent setback from the east end reaches x=2. Reversing
/// the traversal selects the other end and reverses the setback.
#[test]
fn tangent_setback() {
    let a = qualified_horizontal();
    for (line, x) in [(&a, 2), (&a.reversed().unwrap(), -2)] {
        let point = qualified_replay(|| {
            line.endpoint_at_signed_tangent_distance(
                true,
                Real::from(-1),
                &CurveContext::APPROXIMATE_512,
            )
        });
        assert_eq!(point.coordinates(), Some(&Point2::from_values(x, 1)));
    }
}

/// For x = 4t − 2 and y = 16t(1 − t) − 2, the line y = 1 meets the
/// arch at (−1,1) and (1,1). Neither allocation failure nor cancellation
/// can certify a partial set. Retry with both chord orientations.
fn check_arch_contacts(range: CurveParameterRange2, path: (&str, &str)) {
    use crate::test_support::assert_same_point;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let forward = horizontal(-3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for scale in [1, -3] {
            let source = RationalBezier2::try_new(
                vec![pt!(-2, -2), pt!(0, 6), pt!(2, -2)],
                vec![Real::from(scale); 3],
            )
            .unwrap();
            for (chord, signs) in [
                (forward.clone(), [RealSign::Positive, RealSign::Negative]),
                (
                    forward.reversed().unwrap(),
                    [RealSign::Negative, RealSign::Positive],
                ),
            ] {
                let query = || chord.rational_intersections(&source, &range, None, &policy);
                let refused = crate::storage::refuse_workspace_for::<
                    BezierAlgebraicChordRationalContact2,
                    _,
                >(2, query);
                assert!(matches!(
                    refused.unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
                let token = CancellationToken::new();
                let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                    let cancelled = crate::storage::interrupt_workspace_for::<
                        BezierAlgebraicChordRationalContact2,
                        _,
                    >(2, 0, Some(token.clone()), query);
                    assert!(matches!(
                        cancelled.unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    ));
                });
                assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
                #[cfg(feature = "dispatch-trace")]
                let result = {
                    use hyperreal::dispatch_trace as trace;
                    trace::reset();
                    let result = trace::with_recording(query);
                    let snapshot = trace::take_trace();
                    assert_eq!(snapshot.path_count("hypercurve", path.0, path.1), 1);
                    assert_eq!(snapshot.correlation_summary().approximation_events, 0);
                    result
                };
                #[cfg(not(feature = "dispatch-trace"))]
                let result = {
                    let _ = path;
                    query()
                };
                let BezierAlgebraicChordRationalIntersections2::Contacts(contacts) =
                    decided_ok(result)
                else {
                    panic!("expected two isolated roots");
                };
                assert_eq!(contacts.len(), 2);
                for (index, (t, x)) in [(r!(1 / 4), -1), (r!(3 / 4), 1)].into_iter().enumerate() {
                    let contact = &contacts[index];
                    assert!(decided_ok(
                        contact.other_parameter.same_value(&t.into(), &policy)
                    ));
                    assert_eq!(contact.tangent_cross_sign, signs[index]);
                    let point = Point2::from_values(x, 1).into();
                    assert_same_point(&contact.point, &point, &policy);
                    let expected = decided_ok(chord.point_parameter(&point, &policy)).unwrap();
                    let parameter =
                        CurveParameter2::from_algebraic_chord(contact.chord_parameter.clone());
                    assert!(decided_ok(parameter.same_value(
                        &CurveParameter2::from_algebraic_chord(expected),
                        &policy
                    )));
                }
            }
        }
    }
}

/// The finite unit chart uses the exact line relation before clipping.
#[test]
fn chord_rational_unit_contact_storage() {
    check_arch_contacts(
        CurveParameterRange2::unit(),
        ("algebraic-chord-pair", "general-rational"),
    );
}

/// The wider pole-free chart requires projective root isolation and replay.
#[test]
fn chord_rational_exterior_contact_storage() {
    check_arch_contacts(
        CurveParameterRange2::new_validated(Real::from(-1).into(), Real::from(2).into()),
        ("algebraic-chord-rational-kernel", "recursive-projective"),
    );
}

/// The open quartic (4t, t⁴) has positive vertical velocity even though
/// the horizontal chord is parallel to its initial tangent. Refuse the
/// Bernstein proof before accepting the strict open-interval sign.
#[test]
fn chord_parallel_quartic_monotonicity_refusal() {
    let source = RationalBezier2::try_new(
        vec![pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0), pt!(4, 1)],
        vec![Real::one(); 5],
    )
    .unwrap()
    .parallel_left(Real::zero())
    .unwrap();
    let chord = horizontal(-3, 5);
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || chord.parallel_tangent_cross_sign_on_region_range(&source, &range, &policy);
        assert_eq!(decided_ok(query()), RealSign::Positive);
        // Ten vertical derivative enclosures use two rows each. The final
        // three rows hold the cross polynomial, controls and binomial table.
        for skip in 0..23 {
            assert_eq!(
                crate::storage::interrupt_workspace_for::<Real, _>(4, skip, None, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                "row {skip}",
            );
        }
        crate::test_support::after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert_eq!(decided_ok(trace::with_recording(query)), RealSign::Positive);
            let snapshot = trace::take_trace();
            assert_eq!(
                snapshot.path_count(
                    "hypercurve",
                    "algebraic-chord-parallel-monotonicity",
                    "retained-range-sign"
                ),
                1
            );
            assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        }
        assert_eq!(decided_ok(query()), RealSign::Positive);
    }
}

/// The vertical derivative 24(t−1/2)² + 3 is strictly positive.
/// Its mixed Bernstein controls [9, −3, 9] force the low-degree
/// root check. Reserve the copy for isolation before sampling the sign.
#[test]
fn chord_parallel_mixed_controls_require_complete_root_isolation() {
    let parallel = CubicBezier2::new(pt!(0, 0), pt!(1, 3), pt!(2, 2), pt!(4, 5))
        .parallel_left(Real::zero())
        .unwrap();
    let chord = horizontal(-3, 5);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for range in [
            CurveParameterRange2::unit(),
            CurveParameterRange2::new_validated(Real::one().into(), Real::zero().into()),
        ] {
            let query =
                || chord.parallel_tangent_cross_sign_on_region_range(&parallel, &range, &policy);
            assert_eq!(decided_ok(query()), RealSign::Positive);
            // Both field lifts, the open-interval Bernstein row and the
            // isolation copy are shared. Only the canonical [0, 1] chart
            // attempts a second, closed-interval Bernstein proof.
            let rows = 4 + usize::from(range == CurveParameterRange2::unit());
            for skip in 0..rows {
                assert_eq!(
                    crate::storage::interrupt_workspace_for::<RecursiveQuadraticValue, _>(
                        3, skip, None, query
                    )
                    .unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                    "row {skip}"
                );
            }
            assert_eq!(decided_ok(query()), RealSign::Positive);
        }
    }
}

/// The vertical parallel crosses y=1 at (−1,1). Reserve the candidate
/// output before replay and retry in both directions. Moving the start
/// past the crossing must clip the only hit from the support.
#[test]
fn chord_parallel_replay_storage() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = vertical_source().parallel_left(Real::one()).unwrap();
        for (chord, expected) in [
            (horizontal(-3, 3), Some(RealSign::Positive)),
            (
                horizontal(-3, 3).reversed().unwrap(),
                Some(RealSign::Negative),
            ),
            (horizontal(0, 3), None),
        ] {
            let query = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    chord.parallel_intersections(&parallel, &policy)
                })
                .certified()
                .expect("rational clipping needs no terminal")
            };
            let denied = crate::storage::refuse_workspace_for::<
                BezierAlgebraicChordParallelContact2,
                _,
            >(1, query);
            assert!(matches!(
                denied.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let cancelled = crate::storage::interrupt_workspace_for::<
                    BezierAlgebraicChordParallelContact2,
                    _,
                >(1, 0, Some(token.clone()), query);
                assert!(matches!(
                    cancelled.unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(query);
                let snapshot = trace::take_trace();
                for path in ["recursive-projective", "support-first-finite-clipping"] {
                    assert_eq!(
                        snapshot.path_count("hypercurve", "algebraic-chord-parallel-kernel", path),
                        1
                    );
                }
                assert_eq!(snapshot.correlation_summary().approximation_events, 0);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) = decided_ok(result)
            else {
                panic!("the crossing is isolated");
            };
            assert_eq!(contacts.len(), usize::from(expected.is_some()));
            if let Some(sign) = expected {
                let hit = &contacts[0];
                assert_eq!(hit.tangent_cross_sign(), sign);
                assert_eq!(hit.tangent_dot_sign(), RealSign::Zero);
                assert!(decided_ok(
                    hit.parallel_parameter()
                        .same_value(&r!(1 / 2).into(), &policy)
                ));
                crate::test_support::assert_same_point(hit.point(), &pt!(-1, 1).into(), &policy);
            }
        }
    }
}

/// The zero-distance arch has support hits at t=1/4 and t=3/4.
/// Reject the first and retain the second without changing its chart,
/// point or oriented tangent evidence when closing the gap in the list.
#[test]
fn chord_parallel_clipping_retains_the_later_root() {
    check_clipping();
}

/// Check both traversal directions in fresh operation scopes so
/// unrelated terminal consumption cannot qualify the retained hit.
fn check_clipping() {
    let arch = QuadraticBezier2::new(pt!(-2, -2), pt!(0, 6), pt!(2, -2))
        .parallel_left(Real::zero())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = horizontal(0, 3);
        for (chord, sign) in [
            (&chord, RealSign::Negative),
            (&chord.reversed().unwrap(), RealSign::Positive),
        ] {
            let query = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    chord.parallel_intersections(&arch, &policy)
                })
                .certified()
                .expect("rational clipping needs no terminal")
            };
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(query);
                let snapshot = trace::take_trace();
                assert_eq!(
                    snapshot.path_count(
                        "hypercurve",
                        "algebraic-chord-parallel-kernel",
                        "support-first-finite-clipping"
                    ),
                    1
                );
                assert_eq!(snapshot.correlation_summary().approximation_events, 0);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) = decided_ok(result)
            else {
                panic!("the two support crossings are isolated");
            };
            let [hit] = contacts.as_slice() else {
                panic!("the chord admits only the positive x crossing");
            };
            assert_eq!(hit.tangent_cross_sign(), sign);
            assert_eq!(
                hit.tangent_dot_sign(),
                product_sign(sign, RealSign::Negative)
            );
            assert!(decided_ok(
                hit.parallel_parameter()
                    .same_value(&r!(3 / 4).into(), &policy)
            ));
            let point = pt!(1, 1).into();
            crate::test_support::assert_same_point(hit.point(), &point, &policy);
            let expected = decided_ok(chord.point_parameter(&point, &policy)).unwrap();
            assert!(decided_ok(
                CurveParameter2::from_algebraic_chord(hit.chord_parameter().clone())
                    .same_value(&CurveParameter2::from_algebraic_chord(expected), &policy)
            ));
        }
    }
}

/// The parabola (4t−2,4(t−1)²) crosses y=1 at t=1/2 on the
/// authored span and at t=3/2 on the open incident ray. Refused
/// growth must not publish the finite prefix. A barrier at the
/// second root excludes it without disturbing the first.
#[test]
fn chord_parallel_incident_contact_growth() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = QuadraticBezier2::new(pt!(-2, 4), pt!(0, 0), pt!(2, 0))
            .parallel_left(Real::zero())
            .unwrap();
        let mut incident = incident_domain(
            &parallel,
            Real::one(),
            BezierParameterRayDirection2::Increasing,
            &policy,
        );
        let chord = horizontal(-3, 3);
        let query =
            || chord.parallel_intersections_with_incident_ray(&parallel, &incident, &policy);
        let refused = crate::storage::interrupt_growth::<BezierAlgebraicChordParallelContact2, _>(
            0, None, query,
        );
        assert!(matches!(
            refused.unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        ));
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let cancelled = crate::storage::interrupt_growth::<
                BezierAlgebraicChordParallelContact2,
                _,
            >(0, Some(token.clone()), query);
            assert!(matches!(
                cancelled.unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let BezierAlgebraicChordParallelIntersections2::Contacts(contacts) = decided_ok(query())
        else {
            panic!("both domains have isolated support crossings");
        };
        assert_eq!(contacts.len(), 2);
        for (contact, (t, x, sign)) in contacts.iter().zip([
            (r!(1 / 2), 0, RealSign::Negative),
            (r!(3 / 2), 4, RealSign::Positive),
        ]) {
            assert!(decided_ok(
                contact.parallel_parameter().same_value(&t.into(), &policy)
            ));
            crate::test_support::assert_same_point(
                contact.point(),
                &Point2::from_values(x, 1).into(),
                &policy,
            );
            assert_eq!(contact.tangent_cross_sign(), sign);
            assert_eq!(contact.tangent_dot_sign(), RealSign::Positive);
        }
        incident.barrier = Some(BezierParameter2::Exact(r!(3 / 2)));
        let BezierAlgebraicChordParallelIntersections2::Contacts(clipped) = decided_ok(
            chord.parallel_intersections_with_incident_ray(&parallel, &incident, &policy),
        ) else {
            panic!("the barrier excludes the exterior contact");
        };
        assert_eq!(clipped.len(), 1);
        assert!(decided_ok(
            clipped[0]
                .parallel_parameter()
                .same_value(&r!(1 / 2).into(), &policy)
        ));
    }
}
