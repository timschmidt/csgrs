//! Evidence from strict range and domain comparisons in cell and differential queries.

use core::cmp::Ordering;
use hyperlimit::{Certainty, Escalation, Point3, PredicateOutcome, PredicatePolicy};
use hyperreal::Real;
use hypersdf::{Sdf, SdfCellLocation, SdfEvidenceStatus, SdfExpr};

/// Put an exact endpoint on the x axis.
fn x(value: Real) -> Point3 {
    Point3::new(value, Real::zero(), Real::zero())
}

/// Both endpoints are positive and e < pi. Comparing the retained
/// transcendental constants requires certified refinement on this revision.
#[test]
fn projected_and_composed_ranges_keep_endpoint_refinement() {
    let (lo, hi) = (Real::e(), Real::pi());
    let refined = SdfEvidenceStatus::Certified {
        certainty: Certainty::Exact,
        stage: Escalation::Refined,
    };
    assert_eq!(
        hyperlimit::compare_reals(&lo, &hi, PredicatePolicy::STRICT),
        PredicateOutcome::decided(Ordering::Less, Certainty::Exact, Escalation::Refined)
    );
    let a = x(hi.clone());
    let b = x(lo.clone());
    for expr in [SdfExpr::x(), SdfExpr::x().abs().offset(Real::zero())] {
        let field = Sdf::new(expr);
        let report = field.interval_cell(&a, &b);
        let range = report.interval.unwrap();
        assert_eq!((range.lower, range.upper), (lo.clone(), hi.clone()));
        assert_eq!(report.evidence, refined);
        let classified = field.classify_cell(&a, &b);
        assert_eq!(classified.location, SdfCellLocation::ConservativeOutside);
        assert_eq!(classified.evidence, refined);
    }
}

/// A minimum chosen between two singleton ranges uses a comparison that
/// neither child needed. The interval must retain that new comparison.
#[test]
fn minimum_records_its_own_comparison() {
    let expr = SdfExpr::constant(Real::pi()).union(SdfExpr::constant(Real::e()));
    let point = x(0.into());
    let report = Sdf::new(expr).interval_cell(&point, &point);
    let range = report.interval.unwrap();
    assert_eq!((range.lower, range.upper), (Real::e(), Real::e()));
    assert_eq!(
        report.evidence,
        SdfEvidenceStatus::Certified {
            certainty: Certainty::Exact,
            stage: Escalation::Refined
        }
    );
}

/// These extrema are attained on the positive x axis. A sphere's local bound
/// uses the same farthest squared distance before taking its square root.
#[test]
fn sphere_range_and_local_bound_retain_distance_comparisons() {
    let e = Real::e();
    let pi = Real::pi();
    let field = Sdf::new(SdfExpr::sphere(x(Real::zero()), Real::one()));
    let a = x(e.clone());
    let b = x(pi.clone());
    let report = field.interval_cell(&a, &b);
    let expected = SdfEvidenceStatus::Certified {
        certainty: Certainty::Exact,
        stage: Escalation::Refined,
    };
    assert_eq!(report.evidence, expected);
    let range = report.interval.unwrap();
    assert_eq!(range.lower, &e * &e - Real::one());
    assert_eq!(range.upper, &pi * &pi - Real::one());
    let lipschitz = field.lipschitz_cell(&a, &b);
    assert_eq!(lipschitz.evidence, expected);
    assert_eq!(
        hyperlimit::compare_reals(
            &lipschitz.bound.unwrap(),
            &(Real::from(2) * pi),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(Ordering::Equal)
    );
}

/// A constant child never orders the input cell. Any refinement during its
/// affine replay comes from constructing the child-space query box.
#[test]
fn affine_query_carries_cell_evidence_even_for_a_constant_child() {
    let field = Sdf::new(
        SdfExpr::constant(1.into())
            .affine_transform(hyperlattice::Matrix4::identity())
            .unwrap(),
    );
    let a = x(Real::pi());
    let b = x(Real::e());
    let expected = SdfEvidenceStatus::Certified {
        certainty: Certainty::Exact,
        stage: Escalation::Refined,
    };
    let report = field.interval_cell(&a, &b);
    assert_eq!(report.evidence, expected);
    let range = report.interval.unwrap();
    assert_eq!((range.lower, range.upper), (Real::one(), Real::one()));
    assert_eq!(field.classify_cell(&a, &b).evidence, expected);
    let bound = field.lipschitz_cell(&a, &b);
    assert_eq!(bound.bound, Some(Real::zero()));
    assert_eq!(bound.evidence, expected);

    let b = x(uncertainty::terminal_zero(Real::zero()));
    let a = x(Real::zero());
    let outcome = hyperlimit::compare_reals(&a.x, &b.x, PredicatePolicy::STRICT);
    assert!(matches!(outcome, PredicateOutcome::Unknown { .. }));
    let unknown = SdfEvidenceStatus::from_outcome(&outcome);
    let report = field.interval_cell(&a, &b);
    assert_eq!(report.interval, None);
    assert_eq!(report.evidence, unknown);
    assert_eq!(field.classify_cell(&a, &b).evidence, unknown);
    let bound = field.lipschitz_cell(&a, &b);
    assert_eq!(bound.bound, None);
    assert_eq!(bound.evidence, unknown);
}

/// The slab's gradient norm bounds its admitted field. A negative width or
/// undecided width domain prevents that field from supplying a bound.
#[test]
fn slab_lipschitz_bound_requires_a_valid_half_width() {
    let point = x(Real::zero());
    let plane = hyperlimit::Plane3 {
        normal: x(Real::one()),
        offset: Real::zero(),
    };
    let valid = Sdf::new(SdfExpr::slab(plane.clone(), Real::zero())).lipschitz_cell(&point, &point);
    assert!(valid.is_certified());
    assert_eq!(valid.bound, Some(Real::one()));
    for width in [Real::from(-1), uncertainty::terminal_zero(Real::zero())] {
        let field = Sdf::new(SdfExpr::slab(plane.clone(), width.clone()));
        assert!(field.evaluate_point(&point).is_err());
        let report = field.lipschitz_cell(&point, &point);
        assert!(report.bound.is_none());
        let expected =
            match hyperlimit::compare_reals(&width, &Real::zero(), PredicatePolicy::STRICT) {
                PredicateOutcome::Decided {
                    value: Ordering::Less,
                    ..
                } => SdfEvidenceStatus::Unknown {
                    needed: hyperlimit::RefinementNeed::Unsupported,
                    stage: Escalation::Undecided,
                },
                unknown @ PredicateOutcome::Unknown { .. } => {
                    SdfEvidenceStatus::from_outcome(&unknown)
                }
                other => panic!("invalid test domain: {other:?}"),
            };
        assert_eq!(report.evidence, expected);
    }
}

/// The formal derivative at x=1 is nonzero for both formulas. An invalid
/// squared radius or half-width still prevents a gradient and a normal.
#[test]
fn primitive_differentials_require_admitted_dimensions() {
    let point = x(Real::one());
    let plane = hyperlimit::Plane3 {
        normal: x(Real::one()),
        offset: Real::zero(),
    };
    let unknown = |needed| SdfEvidenceStatus::Unknown {
        needed,
        stage: Escalation::Undecided,
    };
    for (dimension, failure) in [
        (Real::zero(), None),
        (
            (-1).into(),
            Some(unknown(hyperlimit::RefinementNeed::Unsupported)),
        ),
        (
            uncertainty::terminal_zero(Real::zero()),
            Some(unknown(hyperlimit::RefinementNeed::RealRefinement)),
        ),
    ] {
        for (expr, slope) in [
            (SdfExpr::sphere(x(Real::zero()), dimension.clone()), 2),
            (SdfExpr::slab(plane.clone(), dimension.clone()), 1),
        ] {
            let field = Sdf::new(expr);
            let gradient = field.gradient_point(&point);
            let normal = field.normal_point(&point);
            if let Some(expected) = failure {
                assert!(field.evaluate_point(&point).is_err());
                assert_eq!(gradient.gradient, None);
                assert_eq!(normal.normal, None);
                assert_eq!(gradient.evidence, expected);
                assert_eq!(normal.evidence, expected);
            } else {
                let expected = hyperlattice::Vector3([slope.into(), 0.into(), 0.into()]);
                assert_eq!(field.evaluate_point(&point).unwrap(), Real::one());
                assert_eq!(gradient.gradient.as_ref(), Some(&expected));
                assert_eq!(normal.normal.as_ref(), Some(&expected));
                assert!(gradient.is_certified());
                assert!(normal.is_certified_direction());
            }
        }
    }
}

/// A scalar branch prerequisite for the chain or product rule can need
/// refinement even when the outer derivative rule itself is implemented.
#[test]
fn composed_differentials_forward_scalar_branch_failure() {
    let hidden = uncertainty::terminal_zero(Real::zero());
    let origin = x(Real::zero());
    let expr = SdfExpr::rounded_aabb(origin.clone(), x(hidden), Real::one());
    let Err(hypersdf::SdfEvaluationError::Undecided { needed, stage, .. }) =
        Sdf::new(expr.clone()).evaluate_point(&origin)
    else {
        panic!("undecided corner order required")
    };
    for outer in [
        expr.clone().abs(),
        SdfExpr::x().mul_expr(expr.clone()),
        expr.clone().sin(),
        expr.clone().cos(),
        expr.clone().sqrt(),
        expr.clone().tan(),
        expr.union(SdfExpr::z()),
    ] {
        let report = Sdf::new(outer).gradient_point(&origin);
        assert_eq!(report.gradient, None);
        assert_eq!(
            report.evidence,
            SdfEvidenceStatus::Unknown { needed, stage }
        );
    }
}

/// Independent mathematical zero for strict branch and domain refusal tests.
#[path = "support/uncertainty.rs"]
mod uncertainty;

/// Applying an identity frame preserves both a refined active-branch proof
/// and an unresolved branch. A tie still has no selected derivative.
#[test]
fn affine_gradients_transport_branch_evidence_without_promotion() {
    let origin = x(0.into());
    for (value, expected, gradient) in [
        (
            Real::pi() - Real::e(),
            SdfEvidenceStatus::Certified {
                certainty: Certainty::Exact,
                stage: Escalation::Refined,
            },
            Some(hyperlattice::Vector3([1.into(), 0.into(), 0.into()])),
        ),
        (
            uncertainty::terminal_zero(Real::zero()),
            SdfEvidenceStatus::Unknown {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: Escalation::Undecided,
            },
            None,
        ),
        (
            Real::zero(),
            SdfEvidenceStatus::Unknown {
                needed: hyperlimit::RefinementNeed::Unsupported,
                stage: Escalation::Undecided,
            },
            None,
        ),
    ] {
        let child = SdfExpr::x().union(SdfExpr::constant(value));
        let transformed = Sdf::new(
            child
                .affine_transform(hyperlattice::Matrix4::identity())
                .unwrap(),
        );
        let report = transformed.gradient_point(&origin);
        assert_eq!(report.evidence, expected);
        assert_eq!(report.gradient, gradient);
        assert_eq!(
            report.gradient_status,
            hypersdf::SdfGradientStatus::PiecewiseExact
        );
        if gradient.is_none() {
            let normal = transformed.normal_point(&origin);
            assert!(normal.normal.is_none());
            assert_eq!(normal.evidence, expected);
        }
    }
}

/// Differentiate a non-unit linear argument at exact trigonometric angles
/// and a positive square root, including a vanishing outer derivative.
#[test]
fn unary_derivatives_keep_scale_and_domain() {
    use hyperlattice::Vector3;
    let u = SdfExpr::linear(Vector3([2.into(), (-3).into(), 0.into()]), Real::zero());
    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let quarter = &half * &half;
    for expr in [u.clone().sin(), u.clone().cos()] {
        assert_eq!(
            Sdf::new(expr).facts().gradient_status,
            hypersdf::SdfGradientStatus::ExactSymbolic
        );
    }
    for expr in [
        u.clone().sqrt(),
        u.clone().tan(),
        u.clone().abs().sin(),
        u.clone().abs().cos(),
    ] {
        assert_eq!(
            Sdf::new(expr).facts().gradient_status,
            hypersdf::SdfGradientStatus::PiecewiseExact
        );
    }
    for (expr, point, factor) in [
        (u.clone().sin(), x(0.into()), Real::one()),
        (u.clone().cos(), x(&half_pi * &half), -Real::one()),
        (u.clone().cos(), x(0.into()), Real::zero()),
        (u.clone().tan(), x(&half_pi * &quarter), Real::from(2)),
        (u.clone().sqrt(), x(2.into()), quarter),
    ] {
        let field = Sdf::new(expr);
        let gradient = field.gradient_point(&point);
        assert!(gradient.is_certified(), "{gradient:?}");
        assert_eq!(
            gradient.gradient,
            Some(Vector3([
                Real::from(2) * &factor,
                Real::from(-3) * &factor,
                Real::zero()
            ]))
        );
        let normal = field.normal_point(&point);
        if factor == Real::zero() {
            assert_eq!(
                normal.normal_status,
                hypersdf::SdfNormalStatus::ZeroGradient
            );
        } else {
            assert!(normal.is_certified_direction());
            assert_eq!(normal.normal, gradient.gradient);
        }
    }
    for (expr, point) in [
        (u.clone().sqrt(), x(0.into())),
        (u.clone().sqrt(), x((-1).into())),
        (u.tan(), x(half_pi * half)),
    ] {
        let field = Sdf::new(expr);
        let gradient = field.gradient_point(&point);
        let normal = field.normal_point(&point);
        assert_eq!(gradient.gradient, None);
        assert_eq!(normal.normal, None);
        assert_eq!(
            gradient.evidence,
            SdfEvidenceStatus::Unknown {
                needed: hyperlimit::RefinementNeed::Unsupported,
                stage: Escalation::Undecided,
            }
        );
        assert_eq!(normal.evidence, gradient.evidence);
    }
}

/// An unresolved scalar guard stops differentiation. Even at a zero outer
/// slope the chain rule needs a derivative of its inner argument.
#[test]
fn unary_derivatives_preserve_unresolved_guards_and_child_kinks() {
    let opaque = uncertainty::terminal_zero(Real::zero());
    for (expr, point, needed) in [
        (
            SdfExpr::x().sqrt(),
            x(opaque.clone()),
            hyperlimit::RefinementNeed::RealRefinement,
        ),
        (
            SdfExpr::x().tan(),
            x((Real::pi() / Real::from(2)).unwrap() + opaque),
            hyperlimit::RefinementNeed::RealRefinement,
        ),
        (
            SdfExpr::x().abs().cos(),
            x(Real::zero()),
            hyperlimit::RefinementNeed::Unsupported,
        ),
    ] {
        let field = Sdf::new(expr);
        let gradient = field.gradient_point(&point);
        let normal = field.normal_point(&point);
        assert_eq!(gradient.gradient, None);
        assert_eq!(normal.normal, None);
        assert_eq!(
            gradient.evidence,
            SdfEvidenceStatus::Unknown {
                needed,
                stage: Escalation::Undecided
            }
        );
        assert_eq!(normal.evidence, gradient.evidence);
    }
}

/// A scalar sign that needs more precision keeps its reason when the
/// value becomes an operand of another expression or a point classification.
#[test]
fn nested_unary_scalar_guards_keep_their_refinement_request() {
    let point = x(uncertainty::terminal_zero(Real::zero()));
    let field = Sdf::new(SdfExpr::x().sqrt().sin());
    assert!(matches!(
        field.evaluate_point(&point),
        Err(hypersdf::SdfEvaluationError::Scalar {
            source: hyperreal::Problem::Exhausted | hyperreal::Problem::UnknownZero,
            ..
        })
    ));
    let expected = SdfEvidenceStatus::Unknown {
        needed: hyperlimit::RefinementNeed::RealRefinement,
        stage: Escalation::Undecided,
    };
    assert_eq!(field.gradient_point(&point).evidence, expected);
    assert_eq!(field.normal_point(&point).evidence, expected);
    assert_eq!(field.classify_point(&point).evidence, expected);
}

/// At displacement (1,−2,3) from the center, the quartic has axial
/// derivative 68 times the axial displacement and radial derivatives
/// 36 times each transverse displacement. The gradient keeps its magnitude.
#[test]
fn torus_gradient_and_normal_follow_the_selected_axis() {
    use hypersdf::SdfCoordinate::{X, Y, Z};
    let center = Point3::new(7.into(), 5.into(), (-4).into());
    let point = Point3::new(8.into(), 3.into(), (-1).into());
    for (axis, expected) in [
        (X, [68, -72, 108]),
        (Y, [36, -136, 108]),
        (Z, [36, -72, 204]),
    ] {
        let field = Sdf::new(SdfExpr::torus(axis, center.clone(), 4.into(), 1.into()));
        let gradient = field.gradient_point(&point);
        let normal = field.normal_point(&point);
        assert!(gradient.is_certified(), "{gradient:?}");
        assert_eq!(
            gradient.gradient,
            Some(hyperlattice::Vector3(expected.map(Real::from)))
        );
        assert!(normal.is_certified_direction());
        assert_eq!(normal.normal, gradient.gradient);
        assert_eq!(
            gradient.gradient_status,
            hypersdf::SdfGradientStatus::ExactSymbolic
        );
    }
}

/// The degenerate tube has a stationary zero on its center circle. A
/// spindle still differentiates the authored quartic through its inner sheet.
#[test]
fn torus_gradient_respects_radius_domain_and_singular_points() {
    use hypersdf::SdfCoordinate::Z;
    let field = |major, minor| Sdf::new(SdfExpr::torus(Z, Point3::origin(), major, minor));
    let circle = field(4.into(), 0.into());
    let point = x(2.into());
    assert_eq!(circle.evaluate_point(&point).unwrap(), Real::zero());
    let gradient = circle.gradient_point(&point);
    assert!(gradient.is_certified(), "{gradient:?}");
    assert_eq!(
        gradient.gradient,
        Some(hyperlattice::Vector3([0.into(), 0.into(), 0.into()]))
    );
    assert_eq!(
        circle.normal_point(&point).normal_status,
        hypersdf::SdfNormalStatus::ZeroGradient
    );
    let spindle = field(4.into(), 9.into());
    assert_eq!(
        spindle.gradient_point(&x(1.into())).gradient,
        Some(hyperlattice::Vector3([(-48).into(), 0.into(), 0.into()]))
    );
    for (major, minor, needed) in [
        (
            Real::zero(),
            Real::one(),
            hyperlimit::RefinementNeed::Unsupported,
        ),
        (
            Real::one(),
            Real::from(-1),
            hyperlimit::RefinementNeed::Unsupported,
        ),
        (
            Real::one(),
            uncertainty::terminal_zero(Real::zero()),
            hyperlimit::RefinementNeed::RealRefinement,
        ),
    ] {
        let field = field(major, minor);
        let gradient = field.gradient_point(&point);
        let normal = field.normal_point(&point);
        assert!(gradient.gradient.is_none());
        assert!(normal.normal.is_none());
        assert_eq!(
            gradient.evidence,
            SdfEvidenceStatus::Unknown {
                needed,
                stage: Escalation::Undecided
            }
        );
        assert_eq!(normal.evidence, gradient.evidence);
    }
}
