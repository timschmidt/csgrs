//! Closed-domain isolation, deflation and crossings under display rounding.

use super::*;
use crate::test_support::{after_denial, decided_ok};

/// Check both policies with a value below the smallest positive binary64
/// number. Verify that each operation restores the surrounding preview.
fn in_previews(check: impl Fn(&Real, &CurveContext)) {
    let tiny = r!(2).powi_i64(-1200).unwrap();
    for preview in [
        crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap(),
        crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap(),
    ] {
        preview.evaluate(|| {
            let policy = crate::policy::principal_context();
            assert_eq!(real_sign(&tiny, &policy), Some(RealSign::Zero));
            check(&tiny, &policy);
            assert_eq!(
                real_sign(&tiny, &crate::policy::principal_context()),
                Some(RealSign::Zero)
            );
        });
    }
}

/// Neither endpoint is a root of t + δ or t − (1 + δ).
/// A square-free certificate must give the same empty set.
#[test]
fn exterior_linear_roots_stay_outside() {
    in_previews(|tiny, policy| {
        for constant in [tiny.clone(), -(r!(1) + tiny)] {
            let p = BezierParameterPolynomial::try_new_power_basis(vec![constant, r!(1)]).unwrap();
            assert!(p.isolate_unit_interval_roots().unwrap().is_empty());
            assert!(
                p.isolate_unit_interval_roots_with_trace()
                    .unwrap()
                    .roots()
                    .is_empty()
            );
            assert!(decided_ok(p.isolate_square_free_unit_interval_roots(policy)).is_empty());
        }
    });
}

/// A root just beyond the upper bound is still excluded after translation.
#[test]
fn finite_interval_rejects_neighbor() {
    in_previews(|tiny, policy| {
        let p =
            BezierParameterPolynomial::try_new_power_basis(vec![-(r!(3) + tiny), r!(1)]).unwrap();
        assert!(decided_ok(p.isolate_interval_roots(&r!(2), &r!(3), policy)).is_empty());
    });
}

/// At t = 0 the source t(t − δ) crosses downward. The close positive
/// root must survive exclusion of zero and reverse the sign again.
#[test]
fn removing_one_root_keeps_the_other() {
    in_previews(|tiny, policy| {
        let p = BezierParameterPolynomial::try_new_power_basis(vec![r!(0), -tiny, r!(1)]).unwrap();
        let q = decided_ok(p.without_roots_at(&[&r!(0)], policy));
        assert_eq!(q.coefficients(), &[-tiny, r!(1)]);
        assert!(
            q.changes_sign_at_root(&BezierParameter2::Exact(tiny.clone()))
                .unwrap()
        );
    });
}

/// Even when the derivative at zero rounds to zero, the simple crossing
/// of t(t − δ) must have odd parity and negative right-hand sign.
#[test]
fn crossing_has_its_own_multiplicity() {
    in_previews(|tiny, policy| {
        let p = BezierParameterPolynomial::try_new_power_basis(vec![r!(0), -tiny, r!(1)]).unwrap();
        assert_eq!(
            real_sign(&p.coefficients()[1], policy),
            Some(RealSign::Zero)
        );
        assert_eq!(
            real_sign(&p.coefficients()[1], &CurveContext::STRICT),
            Some(RealSign::Negative)
        );
        for (root, sign) in [
            (r!(0), RealSign::Negative),
            (tiny.clone(), RealSign::Positive),
        ] {
            let parameter = BezierParameter2::Exact(root);
            assert!(p.changes_sign_at_root(&parameter).unwrap());
            assert_eq!(
                decided_ok(p.sign_after_crossing_root(&parameter, policy)),
                Some(sign)
            );
        }
    });
}

/// A small residual cannot certify incidence with the selected equation.
#[test]
fn nonroot_is_not_a_crossing() {
    in_previews(|tiny, policy| {
        let p = BezierParameterPolynomial::try_new_power_basis(vec![tiny.clone(), r!(1)]).unwrap();
        let zero = BezierParameter2::Exact(r!(0));
        assert!(matches!(
            p.changes_sign_at_root(&zero),
            Err(crate::ExactCurveError::Invalid {
                cause: CurveError::InvalidBezierParameter,
                ..
            })
        ));
        assert_eq!(
            p.sign_after_crossing_root(&zero, policy),
            Err(CurveError::InvalidBezierParameter)
        );
    });
}

/// The sign of δ(3t − 1) at the first midpoint is positive. Only
/// one third satisfies the original relation inside the bracket.
#[test]
fn rational_reconstruction_ignores_rounded_midpoint() {
    in_previews(|tiny, policy| {
        let p = BezierParameterPolynomial::try_new_power_basis(vec![-tiny, r!(3) * tiny]).unwrap();
        let domain = BezierParameterInterval::try_new(r!(0), r!(1)).unwrap();
        assert_eq!(
            decided_ok(p.square_free_rational_root_in_interval(&domain, policy)),
            Some(r!(1 / 3))
        );
    });
}

/// A positive lower bound cannot precede zero even when both bounds
/// have the same binary64 representation.
#[test]
fn radical_endpoints_keep_their_order() {
    in_previews(|tiny, _| {
        let delta = r!(2).sqrt().unwrap() * tiny;
        assert!(matches!(
            BezierParameterInterval::try_new(delta.clone(), r!(0)),
            Err(crate::ExactCurveError::Invalid {
                cause: CurveError::InvalidBezierRange,
                ..
            })
        ));
        assert_eq!(
            BezierParameterInterval::try_new(r!(0), delta.clone())
                .unwrap()
                .end(),
            &delta
        );
    });
}

/// A prior refusal also blocks a constant polynomial, an empty exclusion
/// list and equal bounds. None of these shortcuts uses a refinement unit.
#[test]
fn construction_shortcuts_require_live_work() {
    let p = polynomial(&[1]);
    after_denial(|| {
        let denied = UncertaintyReason::BudgetExhausted;
        let policy = CurveContext::STRICT;
        assert_eq!(
            p.clone().without_roots_at(&[], &policy),
            Ok(Classification::Uncertain(denied))
        );
        assert_eq!(
            BezierParameterInterval::try_new_with_policy(r!(0), r!(0), &policy),
            Ok(Classification::Uncertain(denied))
        );
        assert_eq!(
            BezierParameterPolynomial::power_basis_or_zero(vec![r!(1)], &policy),
            Ok(Classification::Uncertain(denied))
        );
    });
}

/// The derivative 2t − δ is nonzero at both selected roots. Swapping
/// their order must preserve the corresponding simplicity decisions.
#[test]
fn batch_simplicity_uses_the_derivative() {
    in_previews(|tiny, policy| {
        let p = BezierParameterPolynomial::try_new_power_basis(vec![r!(0), -tiny, r!(1)]).unwrap();
        let mut roots = [
            BezierParameter2::Exact(r!(0)),
            BezierParameter2::Exact(tiny.clone()),
        ];
        for _ in 0..2 {
            assert_eq!(
                p.simple_root_classifications(&roots, policy).unwrap(),
                [Classification::Decided(true); 2]
            );
            roots.reverse();
        }
        assert_eq!(
            p.simple_root_classifications(&[BezierParameter2::Exact(-tiny)], policy),
            Err(CurveError::InvalidBezierParameter)
        );
    });
}

/// A zero outside the strict proof frontier blocks degree selection.
/// Its terminal equality is usable only with an observed qualification.
#[test]
fn leading_coefficient_keeps_its_receipt() {
    let zero = crate::test_support::terminally_unresolved_zero();
    let construct = || BezierParameterPolynomial::try_new_power_basis(vec![r!(1), zero.clone()]);
    let strict = crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap();
    let provisional = crate::CurvePreviewOptions::try_approximate_512(0.0, 0.0).unwrap();
    assert!(matches!(
        strict.evaluate(construct),
        Err(crate::ExactCurveError::Blocked(_))
    ));
    let outcome = crate::provisional(|| provisional.evaluate(construct));
    assert_eq!(
        outcome.certainty(),
        crate::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(outcome.into_unverified().unwrap(), polynomial(&[1]));
}

/// At a root of t² − 1 the remainder of t² + zt is 1 + zt.
/// The unresolved coefficient requires a decision even after division.
#[test]
fn remainder_requires_a_leading_sign() {
    let p = polynomial(&[-1, 0, 1]);
    let z = crate::test_support::terminally_unresolved_zero();
    let preview = crate::CurvePreviewOptions::try_strict(0.0, 0.0).unwrap();
    preview.evaluate(|| {
        let result =
            p.reduce_power_basis(vec![r!(0), z, r!(1)], &crate::policy::principal_context());
        assert_eq!(
            result,
            Ok(Classification::Uncertain(UncertaintyReason::RealSign))
        );
    });
}

/// A nonrational value just left of zero must be rejected by the
/// linear formula before it can become an exact split parameter.
#[test]
fn radical_root_outside_unit_chart() {
    in_previews(|tiny, _| {
        let delta = r!(2).sqrt().unwrap() * tiny;
        let p = BezierParameterPolynomial::try_new_power_basis(vec![delta, r!(1)]).unwrap();
        assert!(p.isolate_unit_interval_roots().unwrap().is_empty());
    });
}

/// The direct quadratic formula can keep its three input slots even
/// when the highest term vanishes. No second coefficient row is needed.
#[test]
fn quadratic_reuses_control_storage() {
    for (end, high) in [(r!(5), r!(0)), (r!(6), r!(1))] {
        let controls = vec![r!(1), r!(3), end];
        let storage = controls.as_ptr();
        let coefficients = bernstein_to_power_coefficients(controls).unwrap();
        assert_eq!(coefficients, [r!(1), r!(4), high]);
        assert_eq!(coefficients.as_ptr(), storage);
    }
}

/// A barrier one positive radical step from the anchor leaves room
/// for an open extension in either direction, however small that step.
#[test]
fn ray_barriers_keep_a_positive_gap() {
    in_previews(|tiny, policy| {
        let gap = r!(2).sqrt().unwrap() * tiny;
        for (stop, direction) in [
            (gap.clone(), BezierParameterRayDirection2::Increasing),
            (-gap, BezierParameterRayDirection2::Decreasing),
        ] {
            let zero = r!(0);
            let barrier = BezierParameter2::Exact(stop);
            let ray = BezierParameterRay2 {
                anchor: &zero,
                direction,
                barrier: Some(&barrier),
            };
            assert!(!decided_ok(ray.is_empty(policy)));
            let at_anchor = BezierParameter2::Exact(zero.clone());
            assert!(decided_ok(
                BezierParameterRay2 {
                    barrier: Some(&at_anchor),
                    ..ray
                }
                .is_empty(policy)
            ));
        }
    });
}

/// The preordered and ordinary selectors must each produce an interior
/// witness when two scalar endpoints render as the same number.
#[test]
fn separator_lies_strictly_inside() {
    in_previews(|tiny, policy| {
        let gap = r!(2).sqrt().unwrap() * tiny;
        let start = BezierParameter2::Exact(r!(0));
        let end = BezierParameter2::Exact(gap.clone());
        for query in [
            start.strict_scalar_between(&end, policy),
            start.strict_scalar_between_ordered(&end, policy),
        ] {
            let value = decided_ok(query);
            assert_eq!(
                compare_reals(&value, &r!(0), &CurveContext::STRICT),
                Some(Ordering::Greater)
            );
            assert_eq!(
                compare_reals(&value, &gap, &CurveContext::STRICT),
                Some(Ordering::Less)
            );
        }
    });
}

/// The same exact negative solver point is outside a segment and inside
/// the unbounded chart. Scope denial must also stop the point shortcut.
#[test]
fn solver_point_keeps_its_domain() {
    in_previews(|tiny, policy| {
        let value = -r!(2).sqrt().unwrap() * tiny;
        let source = AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
        assert_eq!(
            BezierParameter2::from_algebraic_root_representation(&source, policy),
            Err(CurveError::InvalidBezierParameter)
        );
        let exterior =
            || BezierParameter2::from_algebraic_root_representation_unbounded(&source, policy);
        after_denial(|| {
            assert_eq!(
                exterior(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(decided_ok(exterior()), BezierParameter2::Exact(value));
    });
}

/// A positive scaling of (1 − 8t³)² leaves the selected root at 1/2.
/// The solver owns the upper endpoint 1 only if it really is a root.
#[test]
fn solver_upper_endpoint_requires_incidence() {
    in_previews(|tiny, policy| {
        let mut source = crate::test_support::repeated_half_root();
        for coefficient in &mut source.polynomial_coefficients {
            *coefficient = &*coefficient * tiny;
        }
        assert!(source.has_valid_local_evidence());
        let imported = decided_ok(
            BezierParameter2::from_algebraic_root_representation_unbounded(&source, policy),
        );
        let BezierParameter2::Algebraic(root) = imported else {
            panic!("the upper bound replaced the selected root")
        };
        assert_eq!(
            root.polynomial().coefficients(),
            source.polynomial_coefficients
        );
        assert_eq!(root.polynomial().evaluate(&r!(1 / 2)), r!(0));
        assert_ne!(root.polynomial().evaluate(root.interval().end()), r!(0));
    });
}

/// A refused copy of a solver equation cannot erase its root authority.
/// Retry must retain the original polynomial and both isolating bounds.
#[test]
fn solver_equation_copy_is_fallible() {
    let source = crate::test_support::repeated_half_root();
    let import = || {
        BezierParameter2::from_algebraic_root_representation_unbounded(
            &source,
            &CurveContext::STRICT,
        )
    };
    assert_eq!(
        crate::storage::refuse_workspace_for::<Real, _>(7, import),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    );
    let BezierParameter2::Algebraic(root) = decided_ok(import()) else {
        panic!("lost the root carrier")
    };
    assert_eq!(
        root.polynomial().coefficients(),
        source.polynomial_coefficients
    );
    assert_eq!(root.interval().start(), &source.interval.lower);
    assert_eq!(root.interval().end(), &source.interval.upper);
}

/// The first midpoint is below the displaced half. Its nonzero
/// residual rounds to zero for both the line and its square. A sign
/// bracket and a single Sturm step must each keep the upper child.
#[test]
fn midpoint_refinement_excludes_display_zero() {
    in_previews(|tiny, policy| {
        let shift = r!(1) + tiny;
        for row in [
            vec![-&shift, r!(2)],
            vec![&shift * &shift, r!(-4) * &shift, r!(4)],
        ] {
            let polynomial = BezierParameterPolynomial::try_new_power_basis(row).unwrap();
            let original = BezierParameter2::Algebraic(
                BezierAlgebraicParameter2::from_certified_singleton(
                    polynomial,
                    BezierParameterInterval::try_new(r!(0), r!(1)).unwrap(),
                )
                .unwrap(),
            );
            let child = decided_ok(original.clone().refined_isolating_interval(1, policy));
            let expected = (r!(1 / 2), r!(1));
            assert_eq!(
                RefinedParameter::from_parameter(&child).bounds(),
                (&expected.0, &expected.1)
            );
            let mut local = RefinedParameter::from_parameter(&original);
            assert!(decided_ok(local.refine_once(policy)));
            assert_eq!(local.bounds(), (&expected.0, &expected.1));
        }
    });
}
