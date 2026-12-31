//! Scalar failures in vector lengths and aggregate diagnostic displays.
//!
//! Check typed length failures separately from rendered diagnostic markers.
//! Scalar proofs and caches can be shared across clones.

use hyperlattice::{Complex, Matrix3, Matrix4, Problem, UnitVector3, Vector2, Vector3, Vector4};
use hyperreal::Real;
use std::sync::{Arc, atomic::AtomicBool};

/// Construct sin(e)^2+cos(e)^2-1, mathematically zero but opaque to the intended cheap zero path; this helper itself does not assert its knowledge status.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

/// The sum of squares is mathematically zero in all three dimensions.
/// The scalar sign query currently exhausts its precision before proving
/// that identity. Neither the square root nor a unit direction may be
/// published after that failure.
#[test]
fn opaque_zero_length_preserves_scalar_exhaustion() {
    let v2 = Vector2::from_xy(unresolved_zero(), Real::zero());
    let v3 = Vector3::from_xyz(Real::zero(), unresolved_zero(), Real::zero());
    let v4 = Vector4::from_xyzw(Real::zero(), Real::zero(), Real::zero(), unresolved_zero());
    assert_eq!(v2.magnitude(), Err(Problem::Exhausted));
    assert_eq!(v3.magnitude(), Err(Problem::Exhausted));
    assert_eq!(v4.magnitude(), Err(Problem::Exhausted));
    assert_eq!(v3.normalize_checked(), Err(Problem::UnknownZero));
    assert_eq!(UnitVector3::from_direction(&v3), Err(Problem::Exhausted));
    assert_eq!(Vector3::zero().magnitude(), Ok(Real::zero()));
    assert_eq!(
        UnitVector3::from_direction(&Vector3::zero()),
        Err(Problem::DivideByZero)
    );
}

/// Check exact expected alternate strings for rational 1/8, tiny 10^-40, and explicit matrix zeros in Complex, Vector2, and Matrix3.
#[test]
fn aggregate_alternate_display_retains_ordinary_numeric_notation() {
    let ordinary: Real = "1/8".parse().unwrap();
    let tiny: Real = "1e-40".parse().unwrap();
    assert_eq!(
        format!("{:#}", Complex::new(ordinary.clone(), tiny.clone())),
        "(0.125 + 1e-40i)"
    );
    assert_eq!(
        format!("{:#}", Vector2::new([ordinary.clone(), tiny.clone()])),
        "[0.125, 1e-40]"
    );
    assert_eq!(
        format!(
            "{:#}",
            Matrix3::new([
                [ordinary, tiny, Real::zero()],
                [Real::one(), Real::zero(), Real::one()],
                [Real::zero(), Real::zero(), Real::one()],
            ])
        ),
        "[[0.125, 1e-40, 0e0], [1, 0e0, 1], [0e0, 0e0, 1]]"
    );
}

/// Distinguish an unresolved zero, an ambiguous notation choice at the
/// fixed-format threshold 2⁻¹⁹ and an explicit cancellation in Complex,
/// Vector2/3/4 and Matrix3/4. Check the typed error behind each marker.
///
/// For each scalar, first format clones, then attempt a -512 interval and format again.
/// This is sequential shared-cache exercise, not independent cold/warm fixtures; the
/// preparation result is discarded. Count one marker per component, including 9/16
/// matrix entries. No timeout, full-string assertion, or numeric error bound is added.
#[test]
fn aggregate_diagnostics_distinguish_unknown_exhausted_and_cancelled() {
    let mut aborted = Real::pi();
    aborted.abort(Arc::new(AtomicBool::new(true)));
    let boundary = unresolved_zero() + "1/524288".parse::<Real>().unwrap();
    for (value, problem, marker) in [
        (unresolved_zero(), Problem::UnknownZero, "[UnknownZero]"),
        (boundary, Problem::Exhausted, "[Exhausted]"),
        (aborted, Problem::Cancelled, "[Cancelled]"),
    ] {
        for prepared in [false, true] {
            if prepared {
                let _ = value.certified_rational_interval(-512);
            }
            let outputs = [
                (
                    format!("{:#}", Complex::new(value.clone(), value.clone())),
                    2,
                ),
                (
                    format!("{:#}", Vector2::new(std::array::from_fn(|_| value.clone()))),
                    2,
                ),
                (
                    format!("{:#}", Vector3::new(std::array::from_fn(|_| value.clone()))),
                    3,
                ),
                (
                    format!("{:#}", Vector4::new(std::array::from_fn(|_| value.clone()))),
                    4,
                ),
                (
                    format!(
                        "{:#}",
                        Matrix3::new(std::array::from_fn(|_| std::array::from_fn(
                            |_| value.clone()
                        )))
                    ),
                    9,
                ),
                (
                    format!(
                        "{:#}",
                        Matrix4::new(std::array::from_fn(|_| std::array::from_fn(
                            |_| value.clone()
                        )))
                    ),
                    16,
                ),
            ];
            assert_eq!(value.try_decimal(32, -256), Err(problem));
            for (text, count) in outputs {
                assert_eq!(text.matches(marker).count(), count, "{text}");
            }
        }
    }
}
