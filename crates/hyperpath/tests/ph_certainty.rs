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
