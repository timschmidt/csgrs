//! Domain checks for PH length and smoothing and rational quadratic weights.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BezierParameter, CubicPythagoreanHodograph, PhCurveError, QuinticPythagoreanHodograph,
    certify_cubic_ph_inverse_length, certify_quintic_ph_g1_smoothing,
    certify_quintic_ph_inverse_length,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Embed a scalar as the horizontal component of a point or direction.
fn axial(x: Real) -> Point2 {
    Point2::new(x, Real::zero())
}

/// A constant real hodograph has total length equal to the square of its value.
fn cubic(u: Real, policy: PredicatePolicy) -> Result<CubicPythagoreanHodograph, PhCurveError> {
    CubicPythagoreanHodograph::new(axial(0.into()), u.clone(), 0.into(), u, 0.into(), policy)
}

/// Encode the same constant in the quintic carrier's power basis.
fn quintic(u: Real, policy: PredicatePolicy) -> Result<QuinticPythagoreanHodograph, PhCurveError> {
    QuinticPythagoreanHodograph::new(
        axial(0.into()),
        u,
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        policy,
    )
}

/// A positive length below sign resolution and an exactly collapsed span have distinct outcomes.
#[test]
fn span_construction_requires_proof_of_collapse() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (u, error) in [
            (hidden_positive(), PhCurveError::PredicateUnresolved),
            (Real::zero(), PhCurveError::DegenerateHodograph),
        ] {
            assert_eq!(cubic(u.clone(), policy).unwrap_err(), error);
            assert_eq!(quintic(u, policy).unwrap_err(), error);
        }
    }
}

/// A tiny negative target cannot pass the nonnegative length gate for either degree.
#[test]
fn inverse_length_requires_a_certified_target_sign() {
    let t = BezierParameter::new(0, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cubic = cubic(1.into(), policy).unwrap();
        let quintic = quintic(1.into(), policy).unwrap();
        for (target, error) in [
            (-hidden_positive(), PhCurveError::PredicateUnresolved),
            ((-1).into(), PhCurveError::NegativeLength),
        ] {
            assert_eq!(
                certify_cubic_ph_inverse_length(&cubic, target.clone(), t, policy).unwrap_err(),
                error
            );
            assert_eq!(
                certify_quintic_ph_inverse_length(&quintic, target, t, policy).unwrap_err(),
                error
            );
        }
    }
}

/// A tiny horizontal join tangent still has a direction even if its squared norm is unresolved.
#[test]
fn smoothing_requires_proof_of_tangent_degeneracy() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = quintic(1.into(), policy).unwrap();
        for (x, error) in [
            (hidden_positive(), PhCurveError::PredicateUnresolved),
            (Real::zero(), PhCurveError::DegenerateTangent),
        ] {
            assert_eq!(
                certify_quintic_ph_g1_smoothing(
                    &curve,
                    curve.start().clone(),
                    axial(x),
                    curve.end().clone(),
                    axial(1.into()),
                    policy,
                )
                .unwrap_err(),
                error
            );
        }
    }
}

/// A rational quadratic retains only weights whose nonnegative sign can be certified.
#[test]
fn rational_quadratic_weight_requires_a_certified_sign() {
    use hyperpath::{RationalQuadraticBezier, RationalQuadraticBezierError};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = |weight| {
            RationalQuadraticBezier::new(
                axial(0.into()),
                axial(1.into()),
                axial(2.into()),
                weight,
                policy,
            )
        };
        assert_eq!(
            curve(-hidden_positive()).unwrap_err(),
            RationalQuadraticBezierError::PredicateUnresolved
        );
        assert_eq!(
            curve((-1).into()).unwrap_err(),
            RationalQuadraticBezierError::NegativeWeight
        );
        assert_eq!(
            curve(0.into())
                .unwrap()
                .eval(BezierParameter::new(1, 2).unwrap())
                .unwrap(),
            axial(1.into())
        );
    }
}

/// With v = 0 and u = 2t - 1 or its square, the horizontal speed
/// vanishes at the midpoint. The two power integrals give lengths
/// 1/3 and 1/5, split equally at that same parameter. Both exact
/// inverse-length replays must accept it without dividing by speed.
#[test]
fn isolated_zero_speed_preserves_partial_length_and_replay() {
    let half = BezierParameter::new(1, 2).unwrap();
    let reciprocal = |d: i32| (Real::from(1) / Real::from(d)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cubic = CubicPythagoreanHodograph::new(
            axial(0.into()),
            (-1).into(),
            0.into(),
            1.into(),
            0.into(),
            policy,
        )
        .unwrap();
        assert_eq!(
            cubic.speed_polynomial_coefficients(),
            (1.into(), (-4).into(), 4.into())
        );
        assert_eq!(cubic.end(), &axial(reciprocal(3)));
        assert_eq!(cubic.exact_length(), reciprocal(3));
        assert_eq!(cubic.partial_length(half).unwrap(), reciprocal(6));
        let replay = certify_cubic_ph_inverse_length(&cubic, reciprocal(6), half, policy).unwrap();
        assert!(replay.all_satisfied());

        let quintic = QuinticPythagoreanHodograph::new(
            axial(0.into()),
            1.into(),
            (-4).into(),
            4.into(),
            0.into(),
            0.into(),
            0.into(),
            policy,
        )
        .unwrap();
        assert_eq!(
            quintic.speed_polynomial_coefficients(),
            [1, -8, 24, -32, 16].map(Real::from)
        );
        assert_eq!(quintic.end(), &axial(reciprocal(5)));
        assert_eq!(quintic.exact_length(), reciprocal(5));
        assert_eq!(quintic.partial_length(half).unwrap(), reciprocal(10));
        let replay =
            certify_quintic_ph_inverse_length(&quintic, reciprocal(10), half, policy).unwrap();
        assert!(replay.all_satisfied());
    }
}

/// A zero outgoing tangent or stationary PH endpoint rules out the join even
/// when the incoming tangent's squared norm cannot be resolved.
#[test]
fn smoothing_preserves_independent_tangent_rejections() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let regular = quintic(1.into(), policy).unwrap();
        let stationary = |u: i32| {
            QuinticPythagoreanHodograph::new(
                axial(0.into()),
                u.into(),
                (-1).into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                policy,
            )
            .unwrap()
        };
        for (curve, outgoing) in [(regular, 0), (stationary(0), 1), (stationary(1), 1)] {
            assert_eq!(
                certify_quintic_ph_g1_smoothing(
                    &curve,
                    curve.start().clone(),
                    axial(hidden_positive()),
                    curve.end().clone(),
                    axial(outgoing.into()),
                    policy,
                )
                .unwrap_err(),
                PhCurveError::DegenerateTangent
            );
        }
    }
}

/// Dropping the failed dot product and updating the totals cannot turn a
/// reversed end tangent into a certified join.
#[test]
fn smoothing_requires_both_direction_rows() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = quintic(1.into(), policy).unwrap();
        let mut report = certify_quintic_ph_g1_smoothing(
            &curve,
            curve.start().clone(),
            axial(1.into()),
            curve.end().clone(),
            axial((-1).into()),
            policy,
        )
        .unwrap();
        assert!(!report.all_satisfied());
        assert!(
            report
                .certification
                .rows
                .pop()
                .unwrap()
                .status
                .is_certified_violation()
        );
        report.certification.certified_violation_rows = 0;
        assert!(report.certification.all_satisfied());
        assert!(!report.all_satisfied());
    }
}

/// A satisfied status alone cannot stand in for the endpoint residual,
/// its position in the model, or its constraint kind.
#[test]
fn smoothing_requires_ordered_endpoint_evidence() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = quintic(1.into(), policy).unwrap();
        let report = certify_quintic_ph_g1_smoothing(
            &curve,
            curve.start().clone(),
            axial(1.into()),
            curve.end().clone(),
            axial(1.into()),
            policy,
        )
        .unwrap();
        assert!(report.all_satisfied());
        let mut missing = report.clone();
        missing.certification.rows[0].signed_residual = None;
        assert!(!missing.all_satisfied());
        let mut swapped = report.clone();
        swapped.certification.rows.swap(1, 2);
        assert!(!swapped.all_satisfied());
        let mut changed = report.clone();
        changed.certification.rows[3].kind = hypersolve::ConstraintKind::GreaterOrEqual;
        assert!(!changed.all_satisfied());
        let mut extra = report;
        extra
            .certification
            .rows
            .push(extra.certification.rows[7].clone());
        extra.certification.certified_satisfied_rows += 1;
        assert!(!extra.all_satisfied());
    }
}

/// The target is provably positive, but its excess over the full unit
/// length is below the replay precision. A target of two is decidable.
#[test]
fn inverse_length_distinguishes_unresolved_and_violated_rows() {
    let t = BezierParameter::new(1, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cubic = cubic(1.into(), policy).unwrap();
        let quintic = quintic(1.into(), policy).unwrap();
        for (target, unknown) in [(Real::one() + hidden_positive(), true), (2.into(), false)] {
            let c = certify_cubic_ph_inverse_length(&cubic, target.clone(), t, policy).unwrap();
            let q = certify_quintic_ph_inverse_length(&quintic, target, t, policy).unwrap();
            assert!(!c.all_satisfied());
            assert!(!q.all_satisfied());
            for (evidence, scale) in [(c.certification, 6), (q.certification, 60)] {
                assert_eq!(evidence.rows.len(), 1);
                assert_eq!(evidence.has_only_uncertainty(), unknown);
                assert_eq!(evidence.has_certified_violation(), !unknown);
                if !unknown {
                    assert_eq!(evidence.rows[0].signed_residual, Some(Real::from(scale)));
                }
            }
        }
    }
}

/// The model needs its one equality even if all surviving statuses
/// still say satisfied and the generic solver counts agree.
#[test]
fn inverse_length_requires_the_original_equality() {
    let t = BezierParameter::new(1, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut c =
            certify_cubic_ph_inverse_length(&cubic(1.into(), policy).unwrap(), 1.into(), t, policy)
                .unwrap();
        let mut q = certify_quintic_ph_inverse_length(
            &quintic(1.into(), policy).unwrap(),
            1.into(),
            t,
            policy,
        )
        .unwrap();
        assert!(c.all_satisfied());
        assert!(q.all_satisfied());
        c.certification.rows[0].constraint_index = 1;
        q.certification.rows[0].signed_residual = None;
        assert!(!c.all_satisfied());
        assert!(!q.all_satisfied());
    }
}

/// A tiny endpoint discrepancy can remain unresolved alongside a
/// certified reversed tangent. Keep both results and the other six proofs.
#[test]
fn smoothing_keeps_unresolved_and_violated_rows_together() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = quintic(1.into(), policy).unwrap();
        let report = certify_quintic_ph_g1_smoothing(
            &curve,
            axial(hidden_positive()),
            axial(1.into()),
            curve.end().clone(),
            axial((-1).into()),
            policy,
        )
        .unwrap();
        assert!(!report.all_satisfied());
        let evidence = report.certification;
        assert_eq!(evidence.rows.len(), 8);
        assert!(evidence.rows[0].status.is_unknown());
        assert!(evidence.rows[7].status.is_certified_violation());
        assert_eq!(evidence.certified_satisfied_rows, 6);
        assert!(!evidence.has_only_uncertainty());
    }
}

/// Valid and reversed joins check all four directions. A degenerate
/// source tangent stops the guard sequence at its first proved zero.
#[cfg(feature = "dispatch-trace")]
#[test]
fn smoothing_checks_each_required_norm_once() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = quintic(1.into(), policy).unwrap();
        for (start, end, count) in [(1, 1, 4), (1, -1, 4), (0, 1, 1), (1, 0, 2)] {
            dispatch_trace::reset();
            let report = dispatch_trace::with_recording(|| {
                certify_quintic_ph_g1_smoothing(
                    &curve,
                    curve.start().clone(),
                    axial(start.into()),
                    curve.end().clone(),
                    axial(end.into()),
                    policy,
                )
            });
            let trace = dispatch_trace::take_trace();
            if count == 4 {
                assert_eq!(report.unwrap().all_satisfied(), end == 1);
            } else {
                assert_eq!(report.unwrap_err(), PhCurveError::DegenerateTangent);
            }
            assert_eq!(
                trace.operation_count("hyperlimit", "resolve_real_sign_direct"),
                count
            );
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}
