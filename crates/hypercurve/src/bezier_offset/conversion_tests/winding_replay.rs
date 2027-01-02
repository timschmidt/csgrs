//! Winding at exact and selected origins on retained chords.

use super::chord_builders::horizontal;
use super::chord_pair_replay::qualified_horizontal;
use super::side_replay::signed_point;
use super::*;
use crate::test_support::{after_denial, decided_ok, sqrt_half_parameter};
use crate::{PredicatePolicy, evaluate_under};

/// One endpoint is at x=2t/(1+t), where t²=1/2 and 0<t<1.
/// The selected query at x=t therefore lies strictly between the x limits.
fn east(qualified: bool) -> BezierAlgebraicChord2 {
    let end = signed_point(-1, 1);
    let policy = CurveContext::APPROXIMATE_512;
    evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        if qualified {
            policy.observe_approximate_512();
        }
        BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(-3, 1).into(),
            end,
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified()
}

/// Map the selected positive square root of one half to (t,y).
fn image(y: i32) -> RationalBezierAlgebraicPointImage2 {
    let line = RationalBezier2::try_new(
        vec![Point2::from_values(0, y), Point2::from_values(1, y)],
        vec![Real::one(); 2],
    )
    .unwrap();
    decided_ok(line.point_at_algebraic_parameter(&sqrt_half_parameter(), &CurveContext::STRICT))
}

/// Build the ray evaluator from a previously qualified chord.
/// A later query must recover the qualification from the evaluator.
fn prepared() -> BezierAlgebraicChordAlgebraicRay2 {
    decided_ok(east(true).algebraic_ray_evaluator(&CurveContext::APPROXIMATE_512))
}

/// The normal to a northward ray points west. The initial endpoint
/// lies on its positive side and the final endpoint on its negative side.
#[test]
fn endpoint_signs() {
    let chord = east(true);
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(|| chord.algebraic_ray_endpoint_side_signs(
            &query,
            &-Real::one(),
            &Real::zero(),
            &policy
        )),
        [RealSign::Positive, RealSign::Negative]
    );
}

/// The prepared endpoint fields cannot erase the traversal qualification.
#[test]
fn prepared_signs() {
    let ray = prepared();
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(|| ray.endpoint_side_signs(&query, &-Real::one(), &Real::zero(), &policy)),
        [RealSign::Positive, RealSign::Negative]
    );
}

/// A selected interior point is incident. Its unit translate is not.
#[test]
fn selected_incidence() {
    let chord = east(true);
    let policy = CurveContext::APPROXIMATE_512;
    for y in [1, 2] {
        let origin = image(y);
        let query = decided_ok(origin.predicate_evaluator(&policy));
        assert_eq!(
            qualified_replay(|| chord.contains_algebraic_point(&query, &policy)),
            y == 1
        );
    }
}

/// A constant image over the selected endpoint field still uses the chord.
#[test]
fn prepared_incidence() {
    let ray = prepared();
    for (origin, inside) in [(pt!(0, 1), true), (pt!(2, 1), false)] {
        assert_eq!(
            qualified_replay(|| ray.contains_exact_point(&origin, &CurveContext::APPROXIMATE_512)),
            inside
        );
    }
}

/// A selected ray through x=t sees a downward crossing in its own frame.
#[test]
fn selected_crossing() {
    let chord = east(true);
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    for (line, expected) in [(&chord, -1), (&chord.reversed().unwrap(), 1)] {
        assert_eq!(
            qualified_replay(|| line.algebraic_forward_ray_winding_delta(
                &query,
                &Real::zero(),
                &Real::one(),
                &policy
            )),
            expected
        );
    }
}

/// An exact origin between the endpoint abscissae sees the same crossing.
#[test]
fn prepared_crossing() {
    let ray = prepared();
    assert_eq!(
        qualified_replay(|| ray.forward_ray_winding_delta_from_exact(
            &pt!(0, 0),
            &Real::zero(),
            &Real::one(),
            &CurveContext::APPROXIMATE_512
        )),
        -1
    );
}

/// Prepared evidence cannot migrate into an incompatible strict request.
#[test]
fn strict_replay() {
    let ray = prepared();
    assert!(matches!(
        ray.contains_exact_point(&pt!(0, 1), &CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

/// A failed preparation cannot publish even previously normalized endpoints.
#[test]
fn preparation_denial() {
    let chord = east(false);
    let prepare = || chord.algebraic_ray_evaluator(&CurveContext::STRICT);
    after_denial(|| {
        assert!(matches!(
            prepare(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ))
    });
    decided_ok(prepare());
}

/// This ray starts away from the chord. The decision to keep the segment
/// for ordinary winding still depends on its finite limits.
#[test]
fn off_segment() {
    let chord = east(true);
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(
            || chord.algebraic_forward_ray_winding_delta_skipping_incident_origin(
                &query,
                &Real::zero(),
                &Real::one(),
                &policy
            )
        ),
        None
    );
}

/// A certified transverse origin has no residual intersection.
/// A parallel direction at the same point cannot decide a side.
#[test]
fn incident_origin() {
    let chord = east(true);
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(1);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(
            || chord.algebraic_forward_ray_winding_delta_skipping_incident_origin(
                &query,
                &Real::zero(),
                &Real::one(),
                &policy
            )
        ),
        Some(0)
    );
    assert_eq!(
        qualified_observation(|| chord
            .algebraic_forward_ray_winding_delta_skipping_incident_origin(
                &query,
                &Real::one(),
                &Real::zero(),
                &policy
            ))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// A matching coordinate on another support cannot justify suppressing
/// the actual crossing one unit beyond this origin.
#[test]
fn foreign_support() {
    let target = horizontal(-3, 3);
    let other = decided_ok(BezierAlgebraicChord2::try_new(
        pt!(-3, 0).into(),
        pt!(3, 0).into(),
        &CurveContext::STRICT,
    ));
    let parameter = other
        .parameter_at_certified_interior_point(pt!(0, 0).into())
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            decided_ok(target.forward_ray_winding_delta(
                &pt!(0, 0),
                &Real::zero(),
                &Real::one(),
                &policy
            )),
            -1
        );
        assert!(matches!(
            target.forward_ray_winding_delta_skipping_origin(
                &pt!(0, 0),
                &Real::zero(),
                &Real::one(),
                &parameter,
                BezierLineCrossingDirection::PositiveToNegative,
                &policy
            ),
            Err(CurveError::Topology(_))
        ));
    }
}

/// A distinct parameter owner can certify the same geometric contact.
/// Consuming its evidence qualifies the omission on the strict target.
#[test]
fn foreign_policy() {
    let target = horizontal(-2, 2);
    let parameter = qualified_horizontal()
        .parameter_at_certified_interior_point(pt!(0, 1).into())
        .unwrap();
    let query = |policy| {
        target.forward_ray_winding_delta_skipping_origin(
            &pt!(0, 1),
            &Real::zero(),
            &Real::one(),
            &parameter,
            BezierLineCrossingDirection::PositiveToNegative,
            policy,
        )
    };
    assert!(matches!(
        query(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
    assert_eq!(
        qualified_replay(|| query(&CurveContext::APPROXIMATE_512)),
        0
    );
}

/// Denied work takes precedence over ambiguity about the supplied origin.
#[test]
fn origin_denial() {
    let chord = horizontal(-3, 3);
    let parameter = chord
        .parameter_at_certified_interior_point(pt!(0, 1).into())
        .unwrap();
    let query = || {
        chord.forward_ray_winding_delta_skipping_origin(
            &pt!(1, 1),
            &Real::zero(),
            &Real::one(),
            &parameter,
            BezierLineCrossingDirection::PositiveToNegative,
            &CurveContext::STRICT,
        )
    };
    after_denial(|| {
        assert_eq!(
            query().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(
        query().unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// No oriented ray exists for a zero vector, even on a native segment.
#[test]
fn exact_zero_direction() {
    let chord = horizontal(-3, 3);
    assert!(matches!(
        chord.forward_ray_winding_delta(
            &pt!(0, 0),
            &Real::zero(),
            &Real::zero(),
            &CurveContext::STRICT
        ),
        Err(CurveError::Topology(_))
    ));
}

/// The selected-point route must reject the same invalid ray.
#[test]
fn selected_zero_direction() {
    let chord = east(false);
    let policy = CurveContext::STRICT;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert!(matches!(
        chord.algebraic_forward_ray_winding_delta(&query, &Real::zero(), &Real::zero(), &policy),
        Err(CurveError::Topology(_))
    ));
}

/// The horizontal extent is unchanged by converting exact endpoints into
/// point predicates. Separated y signs remain a qualified zero crossing.
#[test]
fn fallback_separation() {
    let chord = qualified_horizontal();
    let policy = CurveContext::APPROXIMATE_512;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    assert_eq!(
        qualified_replay(|| chord.algebraic_forward_ray_winding_delta(
            &query,
            &Real::one(),
            &Real::zero(),
            &policy
        )),
        0
    );
}

/// A transverse hit on a restricted descendant may be certified by a
/// different parameter owner. Recheck its finite extent on the target.
#[test]
fn reclip_contact() {
    let base = horizontal(-3, 3);
    for x in [0, 2] {
        let parameter = base
            .parameter_at_certified_interior_point(Point2::from_values(x, 1).into())
            .unwrap();
        let target = horizontal(-1, 1);
        let result = target.forward_ray_winding_delta_skipping_origin(
            &Point2::from_values(x, 1),
            &Real::zero(),
            &Real::one(),
            &parameter,
            BezierLineCrossingDirection::PositiveToNegative,
            &CurveContext::STRICT,
        );
        if x == 0 {
            assert_eq!(decided_ok(result), 0);
        } else {
            assert!(matches!(result, Err(CurveError::Topology(_))));
        }
    }
}

/// A transverse direction through the east endpoint owns the crossing
/// when the other endpoint lies on its positive side. The adjacent
/// continuation begins there on the nonpositive side and contributes zero.
#[test]
fn shared_vertex() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let left = east(false);
        let right = decided_ok(BezierAlgebraicChord2::try_new(
            left.end().clone(),
            pt!(3, 1).into(),
            &policy,
        ));
        let CurvePoint2(CurvePointData2::Algebraic(origin)) = signed_point(1, 0) else {
            panic!("selected origin")
        };
        let query = decided_ok(origin.predicate_evaluator(&policy));
        for (line, expected) in [
            (&left, -1),
            (&right, 0),
            (&left.reversed().unwrap(), 1),
            (&right.reversed().unwrap(), 0),
        ] {
            assert_eq!(
                decided_ok(line.algebraic_forward_ray_winding_delta(
                    &query,
                    &Real::zero(),
                    &Real::one(),
                    &policy
                )),
                expected
            );
        }
    }
}

/// A selected query has no permission to return a projection sign
/// after a refusal, even when the other endpoint is represented.
#[test]
fn exact_projection_denial() {
    let policy = CurveContext::STRICT;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    for endpoint in [
        pt!(0, 1).into(),
        super::chord_pair_replay::crossing(1, false, false).into(),
    ] {
        let project = || {
            retained_point_linear_difference_to_algebraic_sign(
                &endpoint,
                &query,
                &Real::zero(),
                &Real::one(),
                &policy,
            )
        };
        after_denial(|| {
            assert_eq!(
                project().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(decided_ok(project()), RealSign::Positive);
    }
}

/// The exactly zero functional needs no sign work, but evaluating it
/// still depends on a live operation and the admitted input point.
#[test]
fn zero_projection() {
    let point = super::chord_pair_replay::crossing(1, false, true).into();
    assert_eq!(
        qualified_replay(|| algebraic_chord_point_linear_order_to_exact(
            &point,
            &pt!(0, 0),
            &Real::zero(),
            &Real::zero(),
            &CurveContext::APPROXIMATE_512
        )),
        std::cmp::Ordering::Equal
    );
}

/// Projection order on two independently selected images must preserve
/// denial before trying a common field or a strict fallback.
#[test]
fn projection_order_denial() {
    let a = signed_point(1, 1);
    let b = signed_point(-1, 0);
    let order = || {
        algebraic_chord_points_linear_order(
            &a,
            &b,
            &Real::one(),
            &Real::one(),
            &CurveContext::STRICT,
        )
    };
    after_denial(|| {
        assert_eq!(
            order().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(decided_ok(order()), std::cmp::Ordering::Greater);
}

/// Refusing an oblique query cannot become an undecided comparison.
#[test]
fn projection_to_origin_denial() {
    let a = signed_point(-1, 1);
    let order = || {
        algebraic_chord_point_linear_order_to_exact(
            &a,
            &pt!(0, 0),
            &Real::one(),
            &Real::one(),
            &CurveContext::STRICT,
        )
    };
    after_denial(|| {
        assert_eq!(
            order().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(decided_ok(order()), std::cmp::Ordering::Greater);
}

/// Translate the parabola (t,t²) by one quarter of its left unit
/// normal. At x=√(1/2) it crosses the northward ray once above y=0.
fn parallel_ray(reverse: bool) -> CurveResult<Classification<BezierParallelAlgebraicRay2>> {
    let source = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), Real::zero()), pt!(1, 1));
    let parallel = source.parallel_left(r!(1 / 4))?;
    let policy = CurveContext::STRICT;
    let mut endpoints = [Real::zero(), Real::one()].map(|parameter| {
        CurvePoint2::from(decided_ok(
            parallel.point_at_with_policy(&parameter, &policy),
        ))
    });
    if reverse {
        endpoints.reverse();
    }
    BezierParallelAlgebraicRay2::try_new(
        parallel,
        CurveParameterRange2::unit(),
        reverse,
        endpoints,
        &policy,
    )
}

/// A denied parallel projection cannot publish cached endpoint signs.
#[test]
fn parallel_signs() {
    let policy = CurveContext::STRICT;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    for reverse in [false, true] {
        let ray = decided_ok(parallel_ray(reverse));
        let signs = || ray.endpoint_side_signs(&query, &-Real::one(), &Real::zero(), &policy);
        after_denial(|| {
            assert_eq!(
                signs().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        let mut expected = [RealSign::Positive, RealSign::Negative];
        if reverse {
            expected.reverse();
        }
        assert_eq!(decided_ok(signs()), expected);
    }
}

/// Winding rejects a zero direction before projecting the squared
/// equation. Reversal negates the transverse contribution.
#[test]
fn parallel_direction() {
    let policy = CurveContext::STRICT;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    for reverse in [false, true] {
        let ray = decided_ok(parallel_ray(reverse));
        let count =
            |y| ray.forward_ray_winding_delta(&query, &Real::zero(), &Real::from(y), &policy);
        assert_eq!(decided_ok(count(1)), if reverse { 1 } else { -1 });
        assert!(matches!(count(0), Err(CurveError::Topology(_))));
    }
}

/// The query is below every point on the offset. A refused membership
/// test must still retry before concluding that the origin is absent.
#[test]
fn parallel_incidence() {
    let ray = decided_ok(parallel_ray(false));
    let policy = CurveContext::STRICT;
    let origin = image(0);
    let query = decided_ok(origin.predicate_evaluator(&policy));
    let hit = || ray.contains_point(&query, None, &policy);
    after_denial(|| {
        assert_eq!(
            hit().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert!(!decided_ok(hit()));
}

/// A singleton zero is exact. A box crossing zero is usable only as
/// overlap evidence, and separated projections have opposite signs.
#[test]
fn projected_interval_states() {
    use std::cmp::Ordering::{Equal, Greater, Less};
    let interval = |a, b| RealInterval {
        lower: Real::from(a),
        upper: Real::from(b),
    };
    let one = interval(1, 1);
    for (lo, hi, order) in [
        (0, 0, Some(Equal)),
        (-1, 1, None),
        (0, 1, None),
        (-2, -1, Some(Less)),
        (1, 2, Some(Greater)),
    ] {
        assert_eq!(
            projected_delta_order(interval(lo, hi), interval(0, 0), &one, &one),
            Classification::Decided(order)
        );
    }
}
