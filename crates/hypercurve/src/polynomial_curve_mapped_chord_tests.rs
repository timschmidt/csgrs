//! Selected-field rows and the sections that consume them.

use super::*;
use crate::storage::{interrupt_growth, interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{
    assert_same_point, assert_storage_blocker as blocked_at, bivariate as p,
    check_rational_dispatch as trace, cube_root_half_point, decided_ok, point, polynomial_diagonal,
    ratio,
};
use crate::{Point2, RationalMap2};
use CurveOperation2::Evaluation;
use hypersolve::OrderedFieldPolynomialContext;

/// Check each ascending coefficient, including stored zeros and empty rows.
fn check_rows(rows: &[Vec<Form>], expected: &[&[i32]]) {
    assert_eq!(rows.len(), expected.len());
    for (row, values) in rows.iter().zip(expected) {
        assert_eq!(row.len(), values.len());
        for (value, &n) in row.iter().zip(*values) {
            assert_eq!(value.compare_to_real(&n.into()).unwrap(), Ordering::Equal);
        }
    }
}

/// Refuse each level of a ragged grid before evaluating the sum
/// 3(x+y) + 3(2xy−x) + 3. The x terms cancel in a retained row.
#[test]
fn mapped_coefficient_rows() {
    let origin = point(1, 2).into();
    let lift = || Coefficients { origin: &origin }.constant(&Real::from(3));
    blocked_at(refuse_workspace_for::<Vec<Real>, _>(1, lift), Evaluation);
    let weights = [lift().unwrap(), lift().unwrap(), lift().unwrap()];
    let empty = p(&[&[], &[], &[], &[]]);
    blocked_at(
        refuse_workspace_for::<Vec<Form>, _>(4, || combination([&empty; 3], &weights)),
        Evaluation,
    );
    let a = p(&[&[0, 1], &[1], &[]]);
    let b = p(&[&[], &[-1, 2]]);
    let c = p(&[&[1]]);
    let combine = || combination([&a, &b, &c], &weights);
    let original = || lift_equation(&origin, &a);
    blocked_at(
        refuse_workspace_for::<Vec<Form>, _>(3, original),
        Evaluation,
    );
    blocked_at(refuse_workspace_for::<Form, _>(1, original), Evaluation);
    for skip in 0..2 {
        blocked_at(
            interrupt_workspace_for::<Form, _>(2, skip, None, combine),
            Evaluation,
        );
    }
    check_rows(&original().unwrap(), &[&[0, 1], &[1], &[]]);
    let row = p(&[&[1], &[], &[], &[], &[], &[], &[1]]);
    let eval = || evaluate(&origin, [&row; 3], &weights);
    // Keep earlier products constant so only the targeted numerator
    // needs seven rows. Later copies inside the query belong to construction.
    for index in 0..3 {
        let mut inputs = [&c; 3];
        inputs[index] = &row;
        blocked_at(
            refuse_workspace_for::<Vec<Real>, _>(7, || evaluate(&origin, inputs, &weights)),
            Evaluation,
        );
    }
    blocked_at(
        interrupt_workspace_for::<Vec<Real>, _>(7, 1, None, eval),
        CurveOperation2::Construction,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let value = trace((0, 1), || {
            crate::evaluate_under(policy.predicate_policy(), lift)
        })
        .certified()
        .unwrap()
        .unwrap();
        assert_eq!(value.compare_to_real(&3.into()).unwrap(), Ordering::Equal);
        let rows = trace((0, 20), || {
            crate::evaluate_under(policy.predicate_policy(), combine)
        })
        .certified()
        .unwrap()
        .unwrap();
        check_rows(&rows, &[&[3, 3], &[0, 6], &[]]);
        let result = trace((0, 17), || {
            crate::evaluate_under(policy.predicate_policy(), eval)
        })
        .certified()
        .unwrap()
        .unwrap();
        assert_eq!(result.compare_to_real(&18.into()).unwrap(), Ordering::Equal);
    }
}

/// Return the same image and abscissa after rebuilding the point definition.
fn contact(
    section: &PolynomialLineSection2,
    parameter: Real,
    expected: &CurvePoint2,
    policy: &CurveContext,
) {
    assert_eq!(
        section.parameter.compare(&parameter.into()).unwrap(),
        Ordering::Equal
    );
    assert_same_point(&section.point, expected, policy);
    let replay = section.point.definition().unwrap().into_point().unwrap();
    assert_same_point(&replay, expected, policy);
}

/// The diagonal crosses x+y=1 at t=1/2 with determinant −2.
/// Cancellation at publication must discard the validated contact.
#[test]
fn mapped_chord_publication() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let source = polynomial_diagonal();
    let branch = source.polynomial_branch().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            point(0, 1).into(),
            point(1, 0).into(),
            &policy,
        ));
        let cut = || branch.mapped_selected_chord_sections(&chord, &policy);
        let interrupt = |token| interrupt_growth::<PolynomialLineSection2, _>(0, token, cut);
        blocked_at(interrupt(None), Evaluation);
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert!(
                matches!(interrupt(Some(token.clone())),Err(ExactCurveError::Blocked(b)) if b.operation()==Evaluation && b.reason()==UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let cuts = trace((31, 210), || {
            crate::evaluate_under(policy.predicate_policy(), cut)
        })
        .certified()
        .unwrap()
        .unwrap()
        .unwrap();
        assert_eq!(cuts.len(), 1);
        assert_eq!(cuts[0].cross, Some(RealSign::Negative));
        contact(
            &cuts[0],
            ratio(1, 2),
            &Point2::new(ratio(1, 2), ratio(1, 2)).into(),
            &policy,
        );
    }
}

/// For (t²,t), x=1/4 has two preimages. An original factor
/// 1+2t excludes the negative one even though it cancels algebraically.
#[test]
fn mapped_axis_guards() {
    let source = polynomial_diagonal();
    let branch = source.polynomial_branch().unwrap();
    let query = CurvePoint2::from(Point2::new(ratio(1, 4), ratio(1, 2)));
    let fold = RationalMap2::new([p(&[&[], &[], &[1]]), p(&[&[0, 1]])], p(&[&[1]]));
    let guarded = RationalMap2::new(
        [p(&[&[], &[], &[1], &[2]]), p(&[&[0, 1], &[0, 2]])],
        p(&[&[1], &[2]]),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (axis, map, counts, signs) in [
            (Axis2::X, &fold, (58, 638), &[-1, 1][..]),
            (Axis2::X, &guarded, (47, 967), &[1][..]),
            (Axis2::Y, &fold, (31, 168), &[1][..]),
        ] {
            let cut = || {
                branch.mapped_selected_axis_sections(
                    &query,
                    axis,
                    Some(map),
                    &policy,
                    &mut CommonSectionAttempt2::complete(),
                )
            };
            let cuts = trace(counts, || {
                crate::evaluate_under(policy.predicate_policy(), cut)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(cuts.len(), signs.len());
            for (section, &sign) in cuts.iter().zip(signs) {
                assert!(section.cross.is_none());
                contact(
                    section,
                    ratio(sign, 2),
                    &Point2::new(ratio(1, 4), ratio(sign, 2)).into(),
                    &policy,
                );
            }
        }
    }
}

/// A selected query with y³=1/2 supplies x=1/2 without sharing the
/// source graph. Both signs of sqrt(1/2) survive the x section.
#[test]
fn mapped_foreign_abscissa() {
    let source = polynomial_diagonal();
    let branch = source.polynomial_branch().unwrap();
    let query = cube_root_half_point();
    let fold = RationalMap2::new([p(&[&[], &[], &[1]]), p(&[&[0, 1]])], p(&[&[1]]));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cut = || {
            branch.mapped_selected_axis_sections(
                &query,
                Axis2::X,
                Some(&fold),
                &policy,
                &mut CommonSectionAttempt2::complete(),
            )
        };
        // Populate the selected point's comparison proofs before measuring reuse.
        assert_eq!(cut().unwrap().len(), 2);
        let cuts = trace((366, 7214), || {
            crate::evaluate_under(policy.predicate_policy(), cut)
        })
        .certified()
        .unwrap()
        .unwrap();
        assert_eq!(cuts.len(), 2);
        for (section, sign) in cuts.iter().zip([Ordering::Less, Ordering::Greater]) {
            let replay = section.point.definition().unwrap().into_point().unwrap();
            let [x, y] = coordinates(&replay).unwrap();
            assert_eq!(x.compare_to_real(&ratio(1, 2)).unwrap(), Ordering::Equal);
            assert_eq!(y.compare_to_real(&Real::zero()).unwrap(), sign);
            assert_eq!(
                y.multiply(&y)
                    .unwrap()
                    .compare_to_real(&ratio(1, 2))
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                section.parameter.compare(&y.parameter().unwrap()).unwrap(),
                Ordering::Equal
            );
        }
    }
}

/// On (1/2,t/2) the x level contains the entire image. Refusal
/// while solving y=1/4 must block even after x was proved common.
#[test]
fn mapped_common_level_retry() {
    let source = polynomial_diagonal();
    let branch = source.polynomial_branch().unwrap();
    let query = CurvePoint2::from(Point2::new(ratio(1, 2), ratio(1, 4)));
    let vertical = RationalMap2::new([p(&[&[1]]), p(&[&[0, 1]])], p(&[&[2]]));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let find = |state: &mut _| {
            branch.nonlinear_point_parameters_in_map(&query, &policy, Some(&vertical), state)
        };
        let mut common = [CommonSectionAttempt2::default(); 2];
        blocked_at(
            refuse_workspace_for::<Vec<Real>, _>(1, || find(&mut common)),
            Evaluation,
        );
        assert!(!common.iter().any(|axis| axis.zero_resultant));
        blocked_at(
            interrupt_growth::<PolynomialLineSection2, _>(0, None, || find(&mut common)),
            Evaluation,
        );
        assert!(common[0].zero_resultant && !common[1].zero_resultant);
        let parameters = find(&mut [CommonSectionAttempt2::default(); 2]).unwrap();
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0].compare(&ratio(1, 2).into()).unwrap(),
            Ordering::Equal
        );
    }
}

/// Lift the same linear equation twice over a selected cubic point.
/// A refusal in either original grid is a construction blocker even
/// when the two equations have a common root. Their resultant after
/// adding z to the second equation is exactly z.
#[test]
fn mapped_perturbation_copies() {
    let origin = cube_root_half_point();
    let coefficient = origin
        .rational_form(p(&[&[0, 1], &[0, 2]]), p(&[&[1], &[2]]))
        .unwrap();
    let input = [vec![
        coefficient,
        constant_form(&origin, &Real::one()).unwrap(),
    ]];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            resultant_bivariate_perturbation_ordered_field(
                &input,
                &input,
                OrderedFieldResultantConfig::default(),
                &mut Coefficients { origin: &origin },
            )
        };
        for skip in 0..4 {
            let Err(OrderedFieldResultantError::Coefficient(error)) =
                interrupt_workspace_for::<Vec<Real>, _>(2, skip, None, run)
            else {
                panic!("failure must retain its original field error")
            };
            blocked_at::<()>(Err(error), CurveOperation2::Construction);
        }
        let copy = Coefficients { origin: &origin }
            .copy_coefficient(&input[0][0])
            .unwrap();
        assert_eq!(copy.numerator(), input[0][0].numerator());
        assert_eq!(copy.denominator(), input[0][0].denominator());
        assert_same_point(copy.source(), &origin, &policy);
        let retry = crate::evaluate_under(policy.predicate_policy(), run)
            .certified()
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(retry.first_nonzero_power, 1);
        assert_eq!(retry.coefficients.len(), 1);
        assert_eq!(
            retry.coefficients[0].compare_to_real(&Real::one()).unwrap(),
            Ordering::Equal
        );
    }
}

/// Retain the chart t in [−1,1] when both mapped coordinates are
/// monomials. The zero parameter is stationary if both powers exceed one.
fn monomial_image(x: usize, y: usize) -> Curve2 {
    let power = |degree| {
        let mut rows = vec![Vec::new(); degree];
        rows.push(vec![Real::one()]);
        hypersolve::BivariatePolynomial::new(rows)
    };
    polynomial_diagonal()
        .rational_image(&RationalMap2::new([power(x), power(y)], p(&[&[1]])))
        .unwrap()
}

/// A vertical line cuts (t³,t⁴) transversely. Swapping the powers
/// gives a vertical tangent. At the interior turn (t²,t³), increasing
/// t induces opposite one-sided directions, so there is no signed tangent.
#[test]
fn stationary_line_contacts() {
    let line: Curve2 = crate::LineSeg2::try_new(point(0, -1), point(0, 1))
        .unwrap()
        .try_into()
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (x, y, expected) in [
            (3, 4, Some(RealSign::Positive)),
            (4, 3, Some(RealSign::Zero)),
            (2, 3, None),
            (2, 1, Some(RealSign::Zero)),
        ] {
            let image = monomial_image(x, y);
            for (curve, sign) in [
                (image.clone(), expected),
                (image.reversed().unwrap(), expected.map(negate)),
            ] {
                for (a, b, cross) in [(&curve, &line, sign), (&line, &curve, sign.map(negate))] {
                    let result = crate::test_support::certified(
                        a.intersect_curve_with_policy(b, &policy).unwrap(),
                    );
                    assert!(result.is_complete() && result.overlaps().is_empty());
                    let [hit] = result.contacts() else {
                        panic!("one isolated origin");
                    };
                    assert_eq!(hit.tangent_cross_sign(), cross, "powers {x}, {y}");
                    assert_eq!(
                        hit.is_certified_transverse(),
                        cross.is_some_and(|s| s != RealSign::Zero)
                    );
                    let origin = point(0, 0).into();
                    assert_same_point(hit.point(), &origin, &policy);
                    for (operand, at) in [(a, hit.first()), (b, hit.second())] {
                        let replay = operand.point_at(&at.parameter().unwrap()).unwrap();
                        assert_same_point(&replay, &origin, &policy);
                    }
                }
            }
        }
    }
}

/// Exercise the selected-field pullback directly, independently of
/// whether the caller can also recover a scalar supporting line.
#[test]
fn stationary_selected_chord_contacts() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            point(0, -1).into(),
            point(0, 1).into(),
            &policy,
        ));
        for (x, y, expected) in [
            (3, 4, Some(RealSign::Positive)),
            (4, 3, Some(RealSign::Zero)),
            (2, 3, None),
        ] {
            let image = monomial_image(x, y);
            let cuts = image
                .polynomial_branch()
                .unwrap()
                .mapped_selected_chord_sections(&chord, &policy)
                .unwrap()
                .unwrap();
            assert_eq!(cuts.len(), 1);
            assert_eq!(cuts[0].cross, expected, "powers {x}, {y}");
            contact(&cuts[0], Real::zero(), &point(0, 0).into(), &policy);
        }
    }
}

/// Restricting the fold (t²,t³) to either side selects a unique
/// one-sided direction. Its sign depends on which endpoint was retained.
#[test]
fn stationary_endpoint_directions() {
    let fold = monomial_image(2, 3);
    for (a, b, expected) in [(-1, 0, RealSign::Negative), (0, 1, RealSign::Positive)] {
        let half = fold
            .restrict_source(
                CurveParameterRange2::try_new(Real::from(a).into(), Real::from(b).into()).unwrap(),
            )
            .unwrap();
        let direction = half
            .polynomial_branch()
            .unwrap()
            .tangent_direction_at(&Real::zero().into())
            .unwrap();
        assert_eq!(direction.coordinate_sign(Axis2::X).unwrap(), expected);
        assert_eq!(direction.coordinate_sign(Axis2::Y).unwrap(), RealSign::Zero);
    }
}

/// The velocity of (t⁷,t⁸) vanishes through five further derivatives.
/// Refuse intermediate coefficient storage, then cancel at the same
/// reservation. Neither attempt may publish a direction or poison retry.
#[test]
fn stationary_direction_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };

    let image = monomial_image(7, 8);
    let branch = image.polynomial_branch().unwrap();
    let zero = Real::zero().into();
    let direction = || branch.tangent_direction_at(&zero);
    // Each order retains eight x rows, copied into the vector and its
    // point image. Stop at the fourth order after three complete pairs.
    let interrupt = |token| interrupt_workspace_for::<Vec<Real>, _>(8, 6, token, direction);
    blocked_at(interrupt(None), Evaluation);
    let token = CancellationToken::new();
    let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let error = interrupt(Some(token.clone())).unwrap_err();
        assert!(
            matches!(error, ExactCurveError::Blocked(b) if b.reason() == UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    let v = direction().unwrap();
    assert_eq!(v.coordinate_sign(Axis2::X).unwrap(), RealSign::Positive);
    assert_eq!(v.coordinate_sign(Axis2::Y).unwrap(), RealSign::Zero);
}

/// Neither a constant rational image nor a two-sided reversal has a
/// unique oriented tangent. The defining point still exists in both cases.
#[test]
fn stationary_direction_requires_an_oriented_germ() {
    let zero = Real::zero().into();
    for image in [monomial_image(0, 0), monomial_image(2, 3)] {
        let branch = image.polynomial_branch().unwrap();
        assert!(
            matches!(branch.tangent_direction_at(&zero), Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::Unsupported)
        );
        image.point_at(&zero).unwrap();
    }
}
