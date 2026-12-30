//! Exact expectations for a line that is a component of an implicit zero set.
//! The remaining branches are retained separately, including their contacts
//! with that line. These tests do not construct filled polynomial regions.

/// Shared exact literals for rational parameters and the small disjoint gap.
#[macro_use]
#[path = "../src/test_macros.rs"]
mod test_macros;

/// Native segments and selected branches shared by the line section fixtures.
#[path = "support/polynomial_line_fixtures.rs"]
mod fixtures;
use fixtures::{curves, line};

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveOverlapOrientation2, CurveParameter2,
    CurveParameterRange2, Point2, PolynomialCurveSet2, Real, Similarity2,
};
use hyperreal::RealSign;
use hypersolve::BivariatePolynomial;
use std::cmp::Ordering;

/// Expand distinct integer monomials `(x degree, y degree, coefficient)`.
/// Require a complete decomposition on [−1, 1] × [−2, 2] with default limits
/// and keep the selected graph branches in topology order.
fn set(coefficients: &[(usize, usize, i64)]) -> PolynomialCurveSet2 {
    let mut rows = Vec::<Vec<Real>>::new();
    for &(i, j, coefficient) in coefficients {
        rows.resize_with(rows.len().max(i + 1), Vec::new);
        let width = rows[i].len().max(j + 1);
        rows[i].resize(width, Real::zero());
        rows[i][j] = coefficient.into();
    }
    curves(BivariatePolynomial::new(rows), [(-2).into(), 2.into()])
}

/// Restrict `y = x` to the segment from abscissa `a` to `b`, allowing descent.
fn diagonal(a: Real, b: Real) -> Curve2 {
    line(a.clone(), a, b.clone(), b)
}

/// Require mathematical equality with the expected scalar, regardless of parameter storage.
fn equals(parameter: &CurveParameter2, expected: Real) {
    assert_eq!(
        parameter.compare(&expected.into()).unwrap(),
        Ordering::Equal
    );
}

/// Check the affine correspondence `t = (x + 2)/4` through an algebraic trim,
/// similarities, traversal reversal, operand exchange, clipping and reuse.
/// A singleton gives a tangent contact and a positive gap gives no contact.
/// Reauthoring the line backwards changes its map to `t = (2 − x)/4`.
#[test]
fn component_overlap_keeps_algebraic_trims_and_original_correspondence() {
    // F = y - x, with one complete graph branch on [-1, 1].
    let source = set(&[(0, 1, 1), (1, 0, -1)]);
    assert_eq!(source.curves().len(), 1);
    let curve = &source.curves()[0];
    let native = diagonal((-2).into(), 2.into());
    // beta is the positive root of 2 beta^2 - 1. The line restriction
    // t in [1/2, beta] corresponds to x in [0, 4 beta - 2].
    let beta = CurveParameter2::from(BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![(-1).into(), 0.into(), 2.into()])
                .unwrap(),
            BezierParameterInterval::try_new(r!(1 / 2), 1.into()).unwrap(),
        )
        .unwrap(),
    ));
    let native = native
        .restrict_source(CurveParameterRange2::try_new(r!(1 / 2).into(), beta.clone()).unwrap())
        .unwrap();
    for transform in [
        None,
        Some(
            Similarity2::try_from_real_affine(
                0.into(),
                (-1).into(),
                1.into(),
                0.into(),
                3.into(),
                4.into(),
            )
            .unwrap(),
        ),
        Some(
            Similarity2::try_from_real_affine(
                (-3).into(),
                4.into(),
                4.into(),
                3.into(),
                (-2).into(),
                1.into(),
            )
            .unwrap(),
        ),
    ] {
        let (curve, native) = match transform {
            Some(transform) => (
                curve.transform_similarity(&transform).unwrap(),
                native.transform_similarity(&transform).unwrap(),
            ),
            None => (curve.clone(), native.clone()),
        };
        for curve_reversed in [false, true] {
            for line_reversed in [false, true] {
                let curve = if curve_reversed {
                    curve.reversed().unwrap()
                } else {
                    curve.clone()
                };
                let native = if line_reversed {
                    native.reversed().unwrap()
                } else {
                    native.clone()
                };
                for (first, second, branch_first) in
                    [(&curve, &native, true), (&native, &curve, false)]
                {
                    let result = first.intersect_curve(second).unwrap();
                    assert!(result.is_complete());
                    assert!(
                        result.contacts().is_empty() && result.parameter_components().is_empty()
                    );
                    assert_eq!(result.overlaps().len(), 1);
                    let overlap = &result.overlaps()[0];
                    assert_eq!(
                        overlap.orientation(),
                        if curve_reversed ^ line_reversed {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                    assert!(overlap.includes_start() && overlap.includes_end());
                    for (s, t) in [
                        (
                            overlap.first_range().start(),
                            overlap.second_range().start(),
                        ),
                        (overlap.first_range().end(), overlap.second_range().end()),
                    ] {
                        assert!(
                            first
                                .point_at(s)
                                .unwrap()
                                .coincides_with(&second.point_at(t).unwrap())
                                .unwrap()
                        );
                    }
                    let (branch_range, line_range) = if branch_first {
                        (overlap.first_range(), overlap.second_range())
                    } else {
                        (overlap.second_range(), overlap.first_range())
                    };
                    assert!(
                        [branch_range.start(), branch_range.end()]
                            .iter()
                            .any(|p| p.compare(&Real::zero().into()).unwrap() == Ordering::Equal)
                    );
                    assert!(
                        [line_range.start(), line_range.end()]
                            .iter()
                            .any(|p| p.compare(&beta).unwrap() == Ordering::Equal)
                    );

                    // This clips both active domains using the original map
                    // t = (x + 2)/4, not a map rebased on the current overlap.
                    let branch_limit = [r!(1 / 4).into(), r!(1 / 2).into()];
                    let line_limit = [r!(3 / 5).into(), Real::one().into()];
                    let clipped = if branch_first {
                        overlap.restrict(branch_limit, line_limit)
                    } else {
                        overlap.restrict(line_limit, branch_limit)
                    }
                    .unwrap()
                    .unwrap();
                    let (s, t) = if branch_first {
                        (clipped.first_range(), clipped.second_range())
                    } else {
                        (clipped.second_range(), clipped.first_range())
                    };
                    // Every range follows the traversal of the first operand.
                    let descending = if branch_first {
                        curve_reversed
                    } else {
                        line_reversed
                    };
                    let mut expected = [(r!(2 / 5), r!(3 / 5)), (r!(1 / 2), r!(5 / 8))];
                    if descending {
                        expected.reverse();
                    }
                    for ((s, t), (x, parameter)) in [(s.start(), t.start()), (s.end(), t.end())]
                        .into_iter()
                        .zip(expected)
                    {
                        equals(s, x);
                        equals(t, parameter);
                    }
                    assert_eq!(clipped.orientation(), overlap.orientation());
                    assert!(clipped.includes_start() && clipped.includes_end());

                    // Probe the interior map and a pair that only belonged to the original overlap.
                    let (a, b, outside_a, outside_b) = if branch_first {
                        (r!(9 / 20), r!(49 / 80), r!(1 / 4), r!(9 / 16))
                    } else {
                        (r!(49 / 80), r!(9 / 20), r!(9 / 16), r!(1 / 4))
                    };
                    equals(
                        &clipped
                            .second_parameter(&a.clone().into())
                            .unwrap()
                            .unwrap(),
                        b.clone(),
                    );
                    equals(&clipped.first_parameter(&b.into()).unwrap().unwrap(), a);
                    assert!(
                        clipped
                            .second_parameter(&outside_a.into())
                            .unwrap()
                            .is_none()
                    );
                    assert!(
                        clipped
                            .first_parameter(&outside_b.into())
                            .unwrap()
                            .is_none()
                    );
                    let topology = first.intersection_topology(second).unwrap();
                    assert_eq!(
                        (topology.first().len(), topology.second().len()),
                        if branch_first { (3, 1) } else { (1, 3) }
                    );
                    let (branch_piece, line_piece) = if branch_first {
                        (&topology.first()[1], &topology.second()[0])
                    } else {
                        (&topology.second()[1], &topology.first()[0])
                    };
                    assert!(
                        branch_piece
                            .polynomial_branch()
                            .unwrap()
                            .shares_source(source.curves()[0].polynomial_branch().unwrap())
                    );
                    let next = line_piece.intersection_topology(branch_piece).unwrap();
                    assert_eq!((next.first().len(), next.second().len()), (1, 1));
                    assert_eq!(next.result().overlaps().len(), 1);
                }
            }
        }
    }
    for native in [
        diagonal((-3).into(), (-2).into()),
        diagonal(Real::one() + r!(1 / 1_000_000_000_000_i64), 2.into()),
    ] {
        assert!(curve.intersect_curve(&native).unwrap().is_disjoint());
    }
    let touching = diagonal(1.into(), 2.into());
    let result = curve.intersect_curve(&touching).unwrap();
    assert!(result.is_complete() && result.overlaps().is_empty());
    assert_eq!(result.contacts().len(), 1);
    let contact = &result.contacts()[0];
    equals(&contact.first().parameter().unwrap(), Real::one());
    equals(&contact.second().parameter().unwrap(), Real::zero());
    assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Zero));

    // Reversing an authored line changes its parameter basis, independently
    // of the retained-traversal reversals exercised above.
    let backwards = diagonal(2.into(), (-2).into());
    for (first, second, branch_first) in [(curve, &backwards, true), (&backwards, curve, false)] {
        let result = first.intersect_curve(second).unwrap();
        assert!(result.is_complete());
        assert_eq!(result.overlaps().len(), 1);
        let overlap = &result.overlaps()[0];
        assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
        for (a, b) in [
            (
                overlap.first_range().start(),
                overlap.second_range().start(),
            ),
            (overlap.first_range().end(), overlap.second_range().end()),
        ] {
            assert!(
                first
                    .point_at(a)
                    .unwrap()
                    .coincides_with(&second.point_at(b).unwrap())
                    .unwrap()
            );
        }
        equals(
            overlap.first_range().start(),
            if branch_first { (-1).into() } else { r!(1 / 4) },
        );
        equals(
            overlap.first_range().end(),
            if branch_first { 1.into() } else { r!(3 / 4) },
        );
    }
}

/// At the node of `y² − x²`, require two diagonal overlaps and two transverse
/// contacts with the opposite diagonal. Reversal, operand order and reflection
/// each change the sign of the tangent determinant.
#[test]
fn component_line_keeps_transverse_contacts_with_other_branches() {
    // y^2 - x^2 = (y - x)(y + x). On each side of the node,
    // one ordered branch overlaps y=x; the other crosses it at the origin.
    let source = set(&[(0, 2, 1), (2, 0, -1)]);
    assert_eq!(source.curves().len(), 4);
    for (transform, origin, reflected) in [
        (None, Point2::new(0.into(), 0.into()), false),
        (
            Some(
                Similarity2::try_from_real_affine(
                    0.into(),
                    (-1).into(),
                    1.into(),
                    0.into(),
                    3.into(),
                    4.into(),
                )
                .unwrap(),
            ),
            Point2::new(3.into(), 4.into()),
            false,
        ),
        (
            Some(
                Similarity2::try_from_real_affine(
                    (-3).into(),
                    4.into(),
                    4.into(),
                    3.into(),
                    (-2).into(),
                    1.into(),
                )
                .unwrap(),
            ),
            Point2::new((-2).into(), 1.into()),
            true,
        ),
    ] {
        let native = diagonal((-2).into(), 2.into());
        let native = match &transform {
            Some(transform) => native.transform_similarity(transform).unwrap(),
            None => native,
        };
        for (curve, component) in source.curves().iter().zip([true, false, false, true]) {
            let curve = match &transform {
                Some(transform) => curve.transform_similarity(transform).unwrap(),
                None => curve.clone(),
            };
            for reversed in [false, true] {
                let curve = if reversed {
                    curve.reversed().unwrap()
                } else {
                    curve.clone()
                };
                for (first, second, branch_first) in
                    [(&curve, &native, true), (&native, &curve, false)]
                {
                    let result = first.intersect_curve(second).unwrap();
                    assert!(result.is_complete());
                    if component {
                        assert_eq!(result.overlaps().len(), 1);
                        assert!(result.contacts().is_empty());
                    } else {
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 1);
                        let contact = &result.contacts()[0];
                        assert!(
                            contact
                                .point()
                                .coincides_with(&origin.clone().into())
                                .unwrap()
                        );
                        assert!(contact.is_certified_transverse());
                        assert_eq!(
                            contact.tangent_cross_sign(),
                            Some(if reversed ^ !branch_first ^ reflected {
                                RealSign::Negative
                            } else {
                                RealSign::Positive
                            })
                        );
                    }
                    let topology = first.intersection_topology(second).unwrap();
                    for piece in topology.first() {
                        assert!(piece.intersect_curve(second).unwrap().is_complete());
                    }
                }
            }
        }
    }
}

/// The horizontal section of `y² − x²` has one double root. Both diagonals
/// cross the line. Each incident half retains the node, where the implicit
/// gradient vanishes and supplies no certificate of either tangent sign.
#[test]
fn repeated_section_root_at_a_node_does_not_certify_tangency() {
    let source = set(&[(0, 2, 1), (2, 0, -1)]);
    let cut = line((-1).into(), 0.into(), 1.into(), 0.into());
    assert_eq!(source.curves().len(), 4);
    for branch in source.curves() {
        let result = branch.intersect_curve(&cut).unwrap();
        assert!(result.is_complete());
        assert!(result.overlaps().is_empty());
        let [contact] = result.contacts() else {
            panic!("expected one contact at the node");
        };
        assert!(
            contact
                .point()
                .coincides_with(&Point2::new(0.into(), 0.into()).into())
                .unwrap()
        );
        assert_eq!(contact.tangent_cross_sign(), None);
        assert!(!contact.is_certified_transverse());
    }
}

/// Distinguish both halves of the horizontal component of `y(y − x²)` from
/// the two parabola halves that touch the same line only at the origin.
#[test]
fn component_line_keeps_tangent_contacts_with_other_branches() {
    // y(y-x^2) has a line branch and a parabola tangent to it at the origin.
    // Both are split at x=0 by the original topology authority.
    let source = set(&[(0, 2, 1), (2, 1, -1)]);
    assert_eq!(source.curves().len(), 4);
    let native = line((-2).into(), 0.into(), 2.into(), 0.into());
    for (curve, component) in source.curves().iter().zip([true, false, true, false]) {
        for (first, second) in [(curve, &native), (&native, curve)] {
            let result = first.intersect_curve(second).unwrap();
            assert!(result.is_complete());
            if component {
                assert_eq!(result.overlaps().len(), 1);
                assert!(result.contacts().is_empty());
            } else {
                assert!(result.overlaps().is_empty());
                assert_eq!(result.contacts().len(), 1);
                let contact = &result.contacts()[0];
                assert!(
                    contact
                        .point()
                        .coincides_with(&Point2::new(0.into(), 0.into()).into())
                        .unwrap()
                );
                assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Zero));
                assert!(!contact.is_certified_transverse());
            }
        }
    }
}

/// Only the middle branch of `y(y² − 2)` may overlap the axis. Both
/// irrational horizontal branches must be disjoint in either operand order.
#[test]
fn component_selection_keeps_distinct_irrational_branches() {
    // y(y^2-2) has three horizontal branches. The rational component at
    // y=0 must not also select either of the distinct irrational roots.
    let source = set(&[(0, 3, 1), (0, 1, -2)]);
    assert_eq!(source.curves().len(), 3);
    let native = line((-2).into(), 0.into(), 2.into(), 0.into());
    for (index, curve) in source.curves().iter().enumerate() {
        for (first, second) in [(curve, &native), (&native, curve)] {
            let result = first.intersect_curve(second).unwrap();
            assert!(result.is_complete());
            if index == 1 {
                assert_eq!(result.overlaps().len(), 1);
                assert!(result.contacts().is_empty());
            } else {
                assert!(result.is_disjoint());
            }
        }
    }
}

/// Deny the first charged section step, retry with finite allowances, and
/// recover both selected endpoints of `y = 2x² − 1` on the axis. Check
/// incidence, derivative signs, point definitions and certified reuse of
/// the split pieces through a strict, approximate and strict policy sequence.
#[test]
fn component_sections_retry_a_reached_budget() {
    // y(y + 1 - 2x^2) has nonrational transverse intersections at
    // x = +-sqrt(1/2). The middle lower branch meets y=0 at both ends.
    let source = set(&[(0, 2, 1), (0, 1, 1), (2, 1, -2)]);
    assert_eq!(source.curves().len(), 6);
    let curve = &source.curves()[2];
    let native = line((-2).into(), 0.into(), 2.into(), 0.into());
    let denied =
        hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
            let error = curve.intersect_curve(&native).unwrap_err();
            assert!(
                matches!(error, hypercurve::ExactCurveError::Blocked(blocker)
            if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
            );
        });
    let reached = denied.result.unwrap_err();
    assert_eq!((reached.limit(), reached.used()), (0, 0));
    assert!(reached.requested() > 0);
    let retry = hypersolve::work_budget::with_budget(
        hypersolve::work_budget::WorkBudget {
            refinements: 100_000,
            promotions: 100_000,
        },
        || curve.intersection_topology(&native),
    );
    let topology = retry.result.unwrap().unwrap();
    assert!(topology.result().is_complete() && topology.result().overlaps().is_empty());
    assert_eq!(topology.result().contacts().len(), 2);
    assert_eq!((topology.first().len(), topology.second().len()), (1, 3));
    for (contact, sign) in topology
        .result()
        .contacts()
        .iter()
        .zip([RealSign::Positive, RealSign::Negative])
    {
        assert_eq!(contact.tangent_cross_sign(), Some(sign));
        assert!(contact.is_certified_transverse());
        assert_eq!(
            contact
                .point()
                .rational_form(
                    BivariatePolynomial::new(vec![
                        vec![(-1).into()],
                        vec![0.into()],
                        vec![2.into()]
                    ]),
                    BivariatePolynomial::new(vec![vec![Real::one()]]),
                )
                .unwrap()
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            contact
                .point()
                .affine_form(0.into(), 1.into(), 0.into())
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        // Cross((1, 4x), (4, 0)) = −16x. Require opposite roots independently of
        // the quadratic relation, which alone also accepts the same root twice.
        assert_eq!(
            contact
                .point()
                .affine_form(1.into(), 0.into(), 0.into())
                .compare_to_real(&Real::zero())
                .unwrap(),
            if sign == RealSign::Positive {
                Ordering::Less
            } else {
                Ordering::Greater
            }
        );
        let s = contact.first().parameter().unwrap();
        let t = contact.second().parameter().unwrap();
        assert!(
            curve
                .point_at(&s)
                .unwrap()
                .coincides_with(contact.point())
                .unwrap()
        );
        assert!(
            native
                .point_at(&t)
                .unwrap()
                .coincides_with(contact.point())
                .unwrap()
        );
        assert!(
            contact
                .point()
                .definition()
                .unwrap()
                .into_point()
                .unwrap()
                .coincides_with(contact.point())
                .unwrap()
        );
    }
    let continued = topology.first()[0]
        .intersection_topology(&topology.second()[1])
        .unwrap();
    assert_eq!(continued.result().contacts().len(), 2);
    assert_eq!((continued.first().len(), continued.second().len()), (1, 1));
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let next = topology.second()[1]
                .intersection_topology(&topology.first()[0])
                .unwrap();
            assert_eq!(next.result().contacts().len(), 2);
            assert!(next.result().is_complete());
            assert_eq!((next.first().len(), next.second().len()), (1, 1));
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.certified().unwrap();
    }
}
