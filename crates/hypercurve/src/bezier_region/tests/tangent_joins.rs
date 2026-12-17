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
