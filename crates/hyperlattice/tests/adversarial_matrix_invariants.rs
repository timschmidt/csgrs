//! Fixed matrix/vector regressions for exact algebra, rejection and retained zero facts.
//!
//! Independent rational determinants and inverses accompany the composition
//! checks. A shear with a symbolic off-diagonal tests exact cancellation
//! without turning a transcendental value into a floating approximation.

/// Shared exact rational, scalar-status and abort fixtures used by this integration target.
mod common;

use common::{abort_signal, frac, r, unknown_zero};
use hyperlattice::{Matrix3, Matrix4, Problem, Real, RealSign, Vector3, Vector4, ZeroKnowledge};

/// Check both matrix dimensions against independent determinants and
/// inverses. Run the ordinary inverse first, then require checked inverse
/// and right division to agree, including with a clear abort flag.
/// Verify identity, transpose, powers and composition in both orders.
macro_rules! assert_inverse_invariants {
    ($kind:ident, $input:expr, $det:expr, $expected:expr $(,)?) => {{
        let matrix = $input;
        let expected = $expected;
        let identity = $kind::identity();
        let inverse = matrix.clone().inverse().unwrap();
        assert_eq!(inverse, expected);
        assert_eq!(matrix.determinant(), $det);
        assert_eq!(matrix.clone().inverse_checked().unwrap(), expected);
        assert_eq!(
            matrix
                .clone()
                .inverse_checked_with_abort(&abort_signal())
                .unwrap(),
            expected
        );
        assert_eq!(
            identity.clone().div_matrix_checked(matrix.clone()).unwrap(),
            expected
        );
        assert_eq!(
            identity
                .clone()
                .div_matrix_checked_with_abort(matrix.clone(), &abort_signal())
                .unwrap(),
            expected
        );
        assert_eq!(matrix.clone() * identity.clone(), matrix);
        assert_eq!(identity.clone() * matrix.clone(), matrix);
        assert_eq!(matrix.transpose().transpose(), matrix);
        assert_eq!(matrix.clone() * inverse.clone(), identity);
        assert_eq!(inverse * matrix.clone(), identity);
        assert_eq!((matrix.clone() / matrix.clone()).unwrap(), identity);
        assert_eq!(matrix.clone().powi(0).unwrap(), identity);
        assert_eq!(matrix.clone().powi(1).unwrap(), matrix);
        assert_eq!(matrix.clone().powi(-1).unwrap(), matrix.inverse().unwrap());
    }};
}

/// Compare a dense dyadic case with exact elimination and a shear
/// with its unit determinant and inverse obtained by negating π.
#[test]
fn matrix3_adversarial_exact_and_symbolic_kernels_obey_algebra() {
    assert_inverse_invariants!(
        Matrix3,
        Matrix3::new([
            [frac(9, 8), frac(3, 16), frac(-5, 8)],
            [frac(7, 4), frac(-11, 8), frac(13, 16)],
            [frac(5, 8), frac(17, 16), frac(19, 8)],
        ]),
        frac(-7197, 1024),
        Matrix3::new([
            [frac(4228, 7197), frac(1136, 7197), frac(724, 7197)],
            [frac(3736, 7197), frac(-3136, 7197), frac(2056, 7197)],
            [frac(-928, 2399), frac(368, 2399), frac(640, 2399)],
        ]),
    );

    assert_inverse_invariants!(
        Matrix3,
        Matrix3::new([
            [r(1), Real::pi(), r(0)],
            [r(0), r(1), r(0)],
            [r(0), r(0), r(1)],
        ]),
        r(1),
        Matrix3::new([
            [r(1), -Real::pi(), r(0)],
            [r(0), r(1), r(0)],
            [r(0), r(0), r(1)],
        ]),
    );
}

/// Use Gauss–Jordan results for a dense mixed-denominator matrix and
/// a sparse integer matrix. Both have a nontrivial last row.
#[test]
fn matrix4_adversarial_exact_kernels_obey_algebra() {
    assert_inverse_invariants!(
        Matrix4,
        Matrix4::new([
            [frac(11, 10), frac(2, 10), frac(3, 10), frac(4, 10)],
            [frac(5, 10), frac(17, 10), frac(7, 10), frac(-8, 10)],
            [frac(9, 10), frac(-10, 10), frac(23, 10), frac(12, 10)],
            [frac(-13, 10), frac(14, 10), frac(-15, 10), frac(19, 10)],
        ]),
        frac(75933, 5000),
        Matrix4::new([
            [
                frac(71855, 75933),
                frac(-900, 8437),
                frac(-115, 649),
                frac(-10040, 75933),
            ],
            [
                frac(860, 25311),
                frac(3590, 8437),
                frac(-10, 649),
                frac(4600, 25311),
            ],
            [
                frac(-4065, 8437),
                frac(2560, 8437),
                frac(255, 649),
                frac(-160, 8437),
            ],
            [
                frac(18380, 75933),
                frac(-1240, 8437),
                frac(130, 649),
                frac(21790, 75933),
            ],
        ]),
    );
    assert_inverse_invariants!(
        Matrix4,
        Matrix4::new([
            [r(2), r(0), r(1), r(0)],
            [r(1), r(3), r(0), r(1)],
            [r(0), r(2), r(1), r(0)],
            [r(1), r(0), r(0), r(2)],
        ]),
        r(14),
        Matrix4::new([
            [frac(3, 7), frac(2, 7), frac(-3, 7), frac(-1, 7)],
            [frac(-1, 14), frac(2, 7), frac(1, 14), frac(-1, 7)],
            [frac(1, 7), frac(-4, 7), frac(6, 7), frac(2, 7)],
            [frac(-3, 14), frac(-1, 7), frac(3, 14), frac(4, 7)],
        ]),
    );
}

/// Check multiplicativity on diagonal rational pairs and on two dense
/// integer factors per size. Row swaps and mixed signs exercise orientation.
#[test]
fn determinant_product_identity_holds_for_mixed_matrices() {
    let a = Matrix3::new([[r(2), r(0), r(0)], [r(0), r(3), r(0)], [r(0), r(0), r(5)]]);
    let b = Matrix3::new([
        [frac(5, 3), r(0), r(0)],
        [r(0), frac(7, 5), r(0)],
        [r(0), r(0), frac(11, 7)],
    ]);
    assert_eq!(
        (a.clone() * b.clone()).determinant(),
        a.determinant() * b.determinant()
    );

    let c = Matrix4::new([
        [r(2), r(0), r(0), r(0)],
        [r(0), r(3), r(0), r(0)],
        [r(0), r(0), r(5), r(0)],
        [r(0), r(0), r(0), r(7)],
    ]);
    let d = Matrix4::new([
        [frac(3, 2), r(0), r(0), r(0)],
        [r(0), frac(5, 3), r(0), r(0)],
        [r(0), r(0), frac(7, 5), r(0)],
        [r(0), r(0), r(0), frac(11, 7)],
    ]);
    assert_eq!(
        (c.clone() * d.clone()).determinant(),
        c.determinant() * d.determinant()
    );

    let a = Matrix3::new([[r(1), r(2), r(3)], [r(4), r(5), r(6)], [r(7), r(8), r(10)]]);
    let b = Matrix3::new([[r(4), r(5), r(6)], [r(1), r(2), r(3)], [r(7), r(8), r(10)]]);
    assert_eq!(a.determinant(), r(-3));
    assert_eq!(b.determinant(), r(3));
    assert_eq!((a * b).determinant(), r(-9));

    // The rows are orthogonal with squared norm four. Swapping
    // the first two rows gives a product determinant of −16².
    let c = Matrix4::new([
        [r(1), r(1), r(1), r(1)],
        [r(1), r(-1), r(1), r(-1)],
        [r(1), r(1), r(-1), r(-1)],
        [r(1), r(-1), r(-1), r(1)],
    ]);
    let d = Matrix4::new([
        [r(1), r(-1), r(1), r(-1)],
        [r(1), r(1), r(1), r(1)],
        [r(1), r(1), r(-1), r(-1)],
        [r(1), r(-1), r(-1), r(1)],
    ]);
    assert_eq!(c.determinant(), r(16));
    assert_eq!(d.determinant(), r(-16));
    assert_eq!((c * d).determinant(), r(-256));
}

/// Require definite singularity for dependent rational rows. The sine
/// difference is mathematically nonzero but lacks a cheap certificate.
/// Both guards must retain this distinction with a clear abort flag.
#[test]
fn singular_and_unknown_pivot_cases_remain_rejected_by_checked_paths() {
    let singular = Matrix3::new([[r(1), r(2), r(3)], [r(2), r(4), r(6)], [r(0), r(0), r(1)]]);
    assert_eq!(
        singular.clone().inverse_checked_with_abort(&abort_signal()),
        Err(Problem::DivideByZero)
    );
    assert_eq!(singular.inverse_checked(), Err(Problem::DivideByZero));

    let unknown_pivot = Matrix3::new([
        [unknown_zero(), r(0), r(0)],
        [r(0), r(1), r(0)],
        [r(0), r(0), r(1)],
    ]);
    assert_eq!(
        unknown_pivot
            .clone()
            .inverse_checked_with_abort(&abort_signal()),
        Err(Problem::UnknownZero)
    );
    assert_eq!(unknown_pivot.inverse_checked(), Err(Problem::UnknownZero));
}

/// Checks zero/nonzero status of the four coordinates of a sparse π/e direction transform.
///
/// The e coefficient multiplies zero. Read each structural sign before
/// comparing the exact coordinates with (3π, 0, −14, 0).
#[test]
fn sparse_symbolic_transform_preserves_zero_and_sign_facts() {
    let matrix = Matrix4::new([
        [Real::pi(), r(0), Real::e(), r(0)],
        [r(0), r(0), r(0), r(0)],
        [r(0), frac(-2, 1), r(0), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let direction = Vector4::new([r(3), r(7), r(0), r(0)]);
    let transformed = matrix * direction;

    assert_eq!(transformed[0].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(transformed[1].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(transformed[2].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(transformed[3].zero_status(), ZeroKnowledge::Zero);
    use RealSign::{Negative, Positive, Zero};
    for (index, sign) in [Positive, Zero, Negative, Zero].into_iter().enumerate() {
        assert_eq!(transformed[index].structural_facts().sign, Some(sign));
    }
    assert_eq!(
        transformed,
        Vector4::new([r(3) * Real::pi(), r(0), r(-14), r(0)])
    );
}

/// Check the exact direction and unit squared norm for (6,8,0) and exact arithmetic cancellation of 1000001-1000000.
///
/// The latter difference is expressed through a rational product before a dot sum;
/// this is arithmetic cancellation, not a cooperative abort test.
#[test]
fn vector_normalize_and_dot_invariants_cover_cancellation_and_huge_tiny_mix() {
    let v = Vector3::new([r(6), r(8), r(0)]);
    let unit = v.normalize_checked().unwrap();
    assert_eq!(unit, Vector3::new([frac(3, 5), frac(4, 5), r(0)]));
    assert_eq!(
        v.normalize_checked_with_abort(&abort_signal()).unwrap(),
        unit
    );
    assert_eq!(unit.dot(&unit), r(1));

    let huge_tiny = Vector3::new([
        r(1_000_000) * (r(1) + frac(1, 1_000_000)),
        -r(1_000_000),
        r(0),
    ]);
    assert_eq!(huge_tiny.dot(&Vector3::new([r(1), r(1), r(0)])), r(1));
}
