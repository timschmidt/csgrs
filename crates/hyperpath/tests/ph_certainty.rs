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
        assert!(replay.certification.all_satisfied());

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
        assert!(replay.certification.all_satisfied());
    }
}
