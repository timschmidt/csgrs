//! Ownership-path comparisons on fixed exact scalar, complex, vector and matrix inputs.
//!
//! Equality checks compare owned and borrowed implementations, with selected checked
//! paths and an unset abort flag. Before selected comparisons, verify exact
//! rational intermediates and require finite lossy projections. These checks
//! do not establish cache hits or measure performance.

/// Shared exact rational, scalar-status and abort fixtures used by this integration target.
mod common;

use common::{frac, r};
use hyperlattice::{Complex, Matrix3, Matrix4, Real, Vector3, Vector4};

/// Compares arithmetic ownership forms on five exact integer/rational/binary64-derived pairs.
///
/// All five divisors must be known nonzero before testing division.
/// The binary64 fixtures 0.125 and -0.25 are exactly representable dyadics.
#[test]
fn scalar_owned_and_borrowed_paths_match_for_adversarial_values() {
    let cases: [(Real, Real); 5] = [
        (frac(1, 3), frac(5, 7)),
        (frac(-11, 13), frac(17, 19)),
        (frac(1 << 20, 3), frac(-99, 70)),
        (
            Real::try_from(0.125).unwrap(),
            Real::try_from(-0.25).unwrap(),
        ),
        (r(-64), r(8)),
    ];

    for (left, right) in cases {
        assert_eq!(&left + &right, left.clone() + right.clone());
        assert_eq!(&left - &right, left.clone() - right.clone());
        assert_eq!(&left * &right, left.clone() * right.clone());
        assert_eq!(right.zero_status(), hyperlattice::ZeroKnowledge::NonZero);
        assert_eq!(
            (&left / &right).unwrap(),
            (left.clone() / right.clone()).unwrap()
        );
    }
}

/// Compares complex arithmetic and scalar-division ownership forms on rational fixtures.
///
/// Check both squared norms after projection. The quotient expectation uses
/// the conjugate and the independently reduced squared norm of the divisor.
#[test]
fn complex_owned_and_borrowed_division_paths_match_after_cache_warming() {
    let lhs = Complex::new(frac(11, 7), frac(-13, 5));
    let rhs = Complex::new(frac(7, 5), frac(-17, 11));
    let scalar = frac(13, 8);

    for (norm, expected) in [
        (lhs.norm_squared(), frac(11_306, 1_225)),
        (rhs.norm_squared(), frac(13_154, 3_025)),
    ] {
        assert!(norm.to_f64_lossy().is_some_and(f64::is_finite));
        assert_eq!(norm, expected);
    }

    assert_eq!(&lhs + &rhs, lhs.clone() + rhs.clone());
    assert_eq!(&lhs - &rhs, lhs.clone() - rhs.clone());
    assert_eq!(&lhs * &rhs, lhs.clone() * rhs.clone());
    assert_eq!((&lhs / &rhs).unwrap(), (lhs.clone() / rhs.clone()).unwrap());
    assert_eq!(
        lhs.clone().div_checked(rhs).unwrap(),
        Complex::new(frac(9_405, 6_577), frac(-12_826, 46_039))
    );
    assert_eq!((lhs.clone() / &scalar).unwrap(), (lhs / scalar).unwrap());
}

/// Compare Vector4 ownership forms after a finite projection of a dot product.
///
/// Both inputs have a zero third lane. The fourth lane contributes to the
/// independently reduced dot product.
#[test]
fn vector_owned_borrowed_and_cached_paths_are_semantically_flat() {
    let lhs = Vector4::new([frac(11, 7), frac(1, 3), r(0), frac(-13, 5)]);
    let rhs = Vector4::new([frac(-5, 7), frac(17, 11), r(0), frac(99, 70)]);
    let scalar = frac(9, 4);

    let dot = lhs.dot(&rhs);
    assert!(dot.to_f64_lossy().is_some_and(f64::is_finite));
    assert_eq!(dot, frac(-346_397, 80_850));

    assert_eq!(&lhs + &rhs, lhs.clone() + rhs.clone());
    assert_eq!(&lhs - &rhs, lhs.clone() - rhs.clone());
    assert_eq!(-&lhs, -lhs.clone());
    assert_eq!(lhs.clone() + &scalar, lhs.clone() + scalar.clone());
    assert_eq!(lhs.clone() - &scalar, lhs.clone() - scalar.clone());
    assert_eq!(lhs.clone() * &scalar, lhs.clone() * scalar.clone());
    assert_eq!((lhs.clone() / &scalar).unwrap(), (lhs / scalar).unwrap());
}

/// Compares 3×3 matrix/scalar ownership forms and checked division on rational matrices.
///
/// Check the exact left determinant and its finite projection. The transform
/// uses π and compares the two implementations structurally.
#[test]
fn matrix_owned_borrowed_and_checked_paths_match_on_mixed_forms() {
    let lhs = Matrix3::new([
        [frac(11, 7), frac(1, 3), r(0)],
        [r(0), frac(17, 11), frac(-5, 7)],
        [frac(13, 5), r(0), frac(9, 4)],
    ]);
    let rhs = Matrix3::new([[r(2), r(0), r(1)], [r(1), r(3), r(0)], [r(0), r(2), r(1)]]);
    let vector = Vector3::new([frac(2, 3), Real::pi(), r(-1)]);
    let scalar = frac(7, 3);

    let determinant = lhs.determinant();
    assert!(determinant.to_f64_lossy().is_some_and(f64::is_finite));
    assert_eq!(determinant, frac(407, 84));

    assert_eq!(&lhs + &rhs, lhs.clone() + rhs.clone());
    assert_eq!(&lhs - &rhs, lhs.clone() - rhs.clone());
    assert_eq!(&lhs * &rhs, lhs.clone() * rhs.clone());
    assert_eq!((&lhs / &rhs).unwrap(), (lhs.clone() / rhs.clone()).unwrap());
    assert_eq!(&lhs * &vector, lhs.clone() * vector.clone());
    assert_eq!(lhs.clone() + &scalar, lhs.clone() + scalar.clone());
    assert_eq!(lhs.clone() - &scalar, lhs.clone() - scalar.clone());
    assert_eq!(lhs.clone() * &scalar, lhs.clone() * scalar.clone());
    assert_eq!(
        (lhs.clone() / &scalar).unwrap(),
        (lhs.clone() / scalar.clone()).unwrap()
    );
    assert_eq!(
        lhs.clone().div_matrix_checked(rhs.clone()).unwrap(),
        (lhs / rhs).unwrap()
    );
}

/// Compares checked inverse and negative-square results with and without an unset abort flag.
///
/// Also checks signal-accepting self-division gives identity. The flag is never set,
/// so this verifies successful cooperative APIs rather than cancellation behavior.
#[test]
fn matrix4_checked_abort_paths_match_non_abort_paths() {
    let matrix = Matrix4::new([
        [r(2), r(0), r(1), r(0)],
        [r(1), r(3), r(0), r(1)],
        [r(0), r(2), r(1), r(0)],
        [r(1), r(0), r(0), r(2)],
    ]);
    let signal = common::abort_signal();

    assert_eq!(
        matrix.clone().inverse_checked_with_abort(&signal).unwrap(),
        matrix.clone().inverse_checked().unwrap()
    );
    assert_eq!(
        matrix.clone().powi_checked_with_abort(-2, &signal).unwrap(),
        matrix.clone().powi_checked(-2).unwrap()
    );
    assert_eq!(
        matrix
            .clone()
            .div_matrix_checked_with_abort(matrix.clone(), &signal)
            .unwrap(),
        Matrix4::identity()
    );
}
