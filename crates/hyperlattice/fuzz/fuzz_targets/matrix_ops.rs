//! Fuzz selected Matrix3/Matrix4 operations and facts over unconstrained dyadic seeds.
//!
//! Exercises matrix arithmetic ownership forms, owned-left scalar broadcast, matrix-
//! vector products, determinant/inverse/power/division, and one-element batch
//! transforms. Checked paths use a clear flag and test a pre-set flag for
//! exponent zero. Singular, non-affine, and otherwise unstructured inputs are admitted.
//! Fact helpers check
//! lane counts against entries and transform tags against related flags.
//! Invertibility uses the native determinant and products check both orders.
//!
//! Dyadic cancellation must yield a known zero. The quotient checks
//! require division by zero or exact reconstruction, as appropriate. These
//! identities share arithmetic with the implementation. Discarded calls
//! test panic resistance only. Input length bounds neither total work
//! nor memory use.
//!
//! The manual decoder retains Arbitrary's zero lower size hint. Unit
//! tests replay decoded fixtures through the same callback body. The
//! generated libFuzzer entry points are present only in driver builds.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

use std::sync::{Arc, atomic::AtomicBool};

#[path = "../support.rs"]
mod support;
use support::check_division;

use arbitrary::Arbitrary;
use hyperlattice::{
    Matrix3, Matrix3StructuralFacts, Matrix3TransformKind, Matrix4, Matrix4StructuralFacts,
    Matrix4TransformKind, Problem, Real, Vector3, Vector4, ZeroKnowledge,
};
#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

/// Decoded controls for this target; field order determines input consumption and the generated fixtures.
#[derive(Debug)]
struct Input {
    /// Unconstrained m3 matrix seed; no invertibility or affine constraint.
    m3a: Matrix3,
    /// Unconstrained m3 matrix seed; no invertibility or affine constraint.
    m3b: Matrix3,
    /// Unconstrained m4 matrix seed; no invertibility or affine constraint.
    m4a: Matrix4,
    /// Unconstrained m4 matrix seed; no invertibility or affine constraint.
    m4b: Matrix4,
    /// Generated vector for immediate multiplication/batch comparisons.
    v3: Vector3,
    /// Generated vector for immediate multiplication/batch comparisons.
    v4: Vector4,
}

impl<'a> Arbitrary<'a> for Input {
    /// Generate fields in declaration order from one cursor, propagating the first error.
    ///
    /// No custom size hint is supplied; current primitive decoding can zero-pad short
    /// input, including synthesizing all-zero operands from an empty byte slice.
    fn arbitrary(u: &mut arbitrary::Unstructured<'a>) -> arbitrary::Result<Self> {
        Ok(Self {
            m3a: Arbitrary::arbitrary(u)?,
            m3b: Arbitrary::arbitrary(u)?,
            m4a: Arbitrary::arbitrary(u)?,
            m4b: Arbitrary::arbitrary(u)?,
            v3: Arbitrary::arbitrary(u)?,
            v4: Arbitrary::arbitrary(u)?,
        })
    }
}

#[cfg(not(test))]
fuzz_target!(|input: Input| {
    matrix_fuzz(input);
});

/// Require dyadic determinant, inversion and division paths to agree
/// on the domain. Verify both inverse products and the right quotient
/// equation. Nonnegative powers never require an inverse, even on a
/// singular matrix. Only exponent zero also uses a pre-set signal.
macro_rules! check_matrix {
    ($kind:ident, $a:ident, $b:ident, $signal:ident) => {{
        let _ = $a.clone().transpose();
        let singular = $a.determinant() == Real::zero();
        let inverse = $a.clone().inverse();
        assert_eq!(inverse, $a.clone().inverse_checked());
        assert_eq!(inverse, $a.clone().inverse_checked_with_abort(&$signal));
        check_division(inverse, singular, |inv| {
            assert_eq!(&$a * &inv, $kind::identity());
            assert_eq!(&inv * &$a, $kind::identity());
        });

        for e in -3_i32..=5 {
            let power = $a.clone().powi(e);
            assert_eq!(power, $a.clone().powi_checked(e));
            assert_eq!(power, $a.clone().powi_checked_with_abort(e, &$signal));
            if e < 0 && singular {
                assert_eq!(power, Err(Problem::DivideByZero));
            } else {
                power.expect("defined matrix power");
            }
        }
        let requested = Arc::new(AtomicBool::new(true));
        assert_eq!(
            $a.clone().powi_checked_with_abort(0, &requested),
            Ok($kind::identity())
        );

        let quotient = $a.clone() / $b.clone();
        assert_eq!(quotient, $a.clone() / &$b);
        assert_eq!(quotient, &$a / $b.clone());
        assert_eq!(quotient, &$a / &$b);
        assert_eq!(quotient, $a.clone().div_matrix_checked($b.clone()));
        assert_eq!(
            quotient,
            $a.clone()
                .div_matrix_checked_with_abort($b.clone(), &$signal)
        );
        check_division(quotient, $b.determinant() == Real::zero(), |q| {
            assert_eq!(q * &$b, $a)
        });

        let scalar = &$b[0][0];
        let quotient = $a.clone().div_scalar_checked(scalar.clone());
        assert_eq!(
            quotient,
            $a.clone()
                .div_scalar_checked_with_abort(scalar.clone(), &$signal)
        );
        check_division(quotient, *scalar == Real::zero(), |q| {
            assert_eq!(q * scalar, $a)
        });
    }};
}

/// Check structural facts, arithmetic domains and identities in each
/// dimension. One-element immediate batches must match multiplication.
/// A refused one-vector buffer fails the fixture before comparison.
fn matrix_fuzz(input: Input) {
    let Input {
        m3a,
        m3b,
        m4a,
        m4b,
        v3,
        v4,
    } = input;

    let signal = Arc::new(AtomicBool::new(false));

    assert_matrix3_fact_helpers(&m3a, m3a.structural_facts());
    assert_matrix4_fact_helpers(&m4a, m4a.structural_facts());

    // ── Matrix3: no-panic — matrix-matrix arithmetic ─────────────────────────
    let _ = m3a.clone() + m3b.clone();
    let _ = m3a.clone() - m3b.clone();
    let _ = m3a.clone() * m3b.clone();
    let _ = &m3a + &m3b;
    let _ = &m3a - &m3b;
    let _ = &m3a * &m3b;
    let _ = m3a.clone() + &m3b;
    let _ = m3a.clone() - &m3b;
    let _ = m3a.clone() * &m3b;
    let _ = &m3a + m3b.clone();
    let _ = &m3a - m3b.clone();
    let _ = &m3a * m3b.clone();
    let _ = -m3a.clone();
    let _ = -&m3a;

    // ── Matrix3: no-panic — scalar broadcast arithmetic ──────────────────────
    let _ = m3a.clone() * m3b[0][0].clone();
    let _ = m3a.clone() * &m3b[0][0];
    let _ = m3a.clone() + m3b[0][0].clone();
    let _ = m3a.clone() + &m3b[0][0];
    let _ = m3a.clone() - m3b[0][0].clone();
    let _ = m3a.clone() - &m3b[0][0];
    let _ = m3a.clone() / m3b[0][0].clone();
    let _ = m3a.clone() / &m3b[0][0];

    // ── Matrix3: no-panic — matrix-vector products ───────────────────────────
    let _ = m3a.clone() * v3.clone();
    let _ = m3a.clone() * &v3;
    let _ = &m3a * v3.clone();
    let _ = &m3a * &v3;

    check_matrix!(Matrix3, m3a, m3b, signal);
    assert_eq!(
        m3b.transform_vec3_batch(std::slice::from_ref(&v3)).unwrap(),
        vec![m3b.clone() * v3.clone()],
        "Matrix3 immediate batch transform must match multiplication"
    );

    // ── Matrix3: no-panic — ^ (BitXor) operator ──────────────────────────────
    let _ = m3a.clone() ^ 0_i32;
    let _ = m3a.clone() ^ 1_i32;
    let _ = m3a.clone() ^ 2_i32;
    let _ = m3a.clone() ^ -1_i32;

    // ── Matrix4: no-panic — matrix-matrix arithmetic ─────────────────────────
    let _ = m4a.clone() + m4b.clone();
    let _ = m4a.clone() - m4b.clone();
    let _ = m4a.clone() * m4b.clone();
    let _ = &m4a + &m4b;
    let _ = &m4a - &m4b;
    let _ = &m4a * &m4b;
    let _ = m4a.clone() + &m4b;
    let _ = m4a.clone() - &m4b;
    let _ = m4a.clone() * &m4b;
    let _ = &m4a + m4b.clone();
    let _ = &m4a - m4b.clone();
    let _ = &m4a * m4b.clone();
    let _ = -m4a.clone();
    let _ = -&m4a;

    // ── Matrix4: no-panic — scalar broadcast arithmetic ──────────────────────
    let _ = m4a.clone() * m4b[0][0].clone();
    let _ = m4a.clone() * &m4b[0][0];
    let _ = m4a.clone() + m4b[0][0].clone();
    let _ = m4a.clone() + &m4b[0][0];
    let _ = m4a.clone() - m4b[0][0].clone();
    let _ = m4a.clone() - &m4b[0][0];
    let _ = m4a.clone() / m4b[0][0].clone();
    let _ = m4a.clone() / &m4b[0][0];

    // ── Matrix4: no-panic — matrix-vector products ───────────────────────────
    let _ = m4a.clone() * v4.clone();
    let _ = m4a.clone() * &v4;
    let _ = &m4a * v4.clone();
    let _ = &m4a * &v4;

    check_matrix!(Matrix4, m4a, m4b, signal);
    assert_eq!(
        m4b.transform_vec4_batch(std::slice::from_ref(&v4)).unwrap(),
        vec![m4b.clone() * v4.clone()],
        "Matrix4 immediate batch transform must match multiplication"
    );

    // ── Matrix4: no-panic — ^ (BitXor) operator ──────────────────────────────
    let _ = m4a.clone() ^ 0_i32;
    let _ = m4a.clone() ^ 1_i32;
    let _ = m4a.clone() ^ 2_i32;
    let _ = m4a.clone() ^ -1_i32;

    // ── Matrix3: algebraic invariants ────────────────────────────────────────

    // −(−M) is the exact identity for every entry.
    assert_eq!(
        -(-m3a.clone()),
        m3a,
        "Matrix3 double negation must be identity"
    );

    // Transpose is an involution: (M^T)^T == M exactly (clone then rearrange).
    assert_eq!(
        m3a.clone().transpose().transpose(),
        m3a,
        "Matrix3 transpose must be an involution"
    );

    // Every dyadic entry must cancel exactly.
    let zero3 = m3a.clone() + (-m3a.clone());
    for row in 0..3 {
        for (col, value) in zero3[row].iter().enumerate() {
            assert_eq!(
                value.zero_status(),
                ZeroKnowledge::Zero,
                "Matrix3 entry [{row}][{col}] of M + (-M) must be known zero"
            );
        }
    }

    // Addition is commutative (element-wise commutativity).
    assert_eq!(
        m3a.clone() + m3b.clone(),
        m3b.clone() + m3a.clone(),
        "Matrix3 addition must be commutative"
    );

    // Identity multiplication: I·M == M and M·I == M.
    let i3 = Matrix3::identity();
    assert_eq!(
        i3.clone() * m3a.clone(),
        m3a,
        "I · M must equal M for Matrix3"
    );
    assert_eq!(
        m3a.clone() * i3.clone(),
        m3a,
        "M · I must equal M for Matrix3"
    );

    // powi(M, 0) always returns the identity, regardless of M.
    match m3a.clone().powi(0) {
        Ok(result) => assert_eq!(result, i3.clone(), "Matrix3 powi(M, 0) must equal identity"),
        Err(e) => panic!("Matrix3 powi(M, 0) must succeed; got {e:?}"),
    }

    // powi(M, 1) returns M unchanged.
    match m3a.clone().powi(1) {
        Ok(result) => assert_eq!(result, m3a, "Matrix3 powi(M, 1) must equal M"),
        Err(e) => panic!("Matrix3 powi(M, 1) must succeed; got {e:?}"),
    }

    // powi(M, 2) == M * M (same multiply_arrays call with identical inputs).
    let m3a_sq = m3a.clone() * m3a.clone();
    match m3a.clone().powi(2) {
        Ok(result) => assert_eq!(result, m3a_sq, "Matrix3 powi(M, 2) must equal M * M"),
        Err(e) => panic!("Matrix3 powi(M, 2) must succeed; got {e:?}"),
    }

    // Compare the exact identity determinant with the scalar multiplicative identity.
    let one = Real::one();
    assert_eq!(
        i3.clone().determinant(),
        one.clone(),
        "det(I₃) must equal 1"
    );

    // Every component of M times the exact zero vector must be definitely_zero.
    let zero_v3 = Vector3::zero();
    let mv_zero3 = m3a.clone() * zero_v3.clone();
    for i in 0..3 {
        assert!(
            mv_zero3[i].definitely_zero(),
            "Matrix3 · 0 component {i} must be exactly zero"
        );
    }

    // I · v == v for any vector (dot of a basis row with v returns v's component).
    assert_eq!(
        i3.clone() * v3.clone(),
        v3,
        "I₃ · v must equal v for Vector3"
    );

    // Owned + borrowed agrees with owned + owned.
    assert_eq!(
        m3a.clone() + m3b.clone(),
        m3a.clone() + &m3b,
        "Matrix3 + Matrix3 must equal Matrix3 + &Matrix3"
    );

    // ── Matrix4: algebraic invariants ────────────────────────────────────────

    assert_eq!(
        -(-m4a.clone()),
        m4a,
        "Matrix4 double negation must be identity"
    );

    assert_eq!(
        m4a.clone().transpose().transpose(),
        m4a,
        "Matrix4 transpose must be an involution"
    );

    let zero4 = m4a.clone() + (-m4a.clone());
    for row in 0..4 {
        for (col, value) in zero4[row].iter().enumerate() {
            assert_eq!(
                value.zero_status(),
                ZeroKnowledge::Zero,
                "Matrix4 entry [{row}][{col}] of M + (-M) must be known zero"
            );
        }
    }

    assert_eq!(
        m4a.clone() + m4b.clone(),
        m4b.clone() + m4a.clone(),
        "Matrix4 addition must be commutative"
    );

    let i4 = Matrix4::identity();
    assert_eq!(
        i4.clone() * m4a.clone(),
        m4a,
        "I · M must equal M for Matrix4"
    );
    assert_eq!(
        m4a.clone() * i4.clone(),
        m4a,
        "M · I must equal M for Matrix4"
    );

    match m4a.clone().powi(0) {
        Ok(result) => assert_eq!(result, i4.clone(), "Matrix4 powi(M, 0) must equal identity"),
        Err(e) => panic!("Matrix4 powi(M, 0) must succeed; got {e:?}"),
    }

    match m4a.clone().powi(1) {
        Ok(result) => assert_eq!(result, m4a, "Matrix4 powi(M, 1) must equal M"),
        Err(e) => panic!("Matrix4 powi(M, 1) must succeed; got {e:?}"),
    }

    let m4a_sq = m4a.clone() * m4a.clone();
    match m4a.clone().powi(2) {
        Ok(result) => assert_eq!(result, m4a_sq, "Matrix4 powi(M, 2) must equal M * M"),
        Err(e) => panic!("Matrix4 powi(M, 2) must succeed; got {e:?}"),
    }

    assert_eq!(
        i4.clone().determinant(),
        one.clone(),
        "det(I₄) must equal 1"
    );

    let zero_v4 = Vector4::zero();
    let mv_zero4 = m4a.clone() * zero_v4.clone();
    for i in 0..4 {
        assert!(
            mv_zero4[i].definitely_zero(),
            "Matrix4 · 0 component {i} must be exactly zero"
        );
    }

    assert_eq!(i4 * v4.clone(), v4, "I₄ · v must equal v for Vector4");

    assert_eq!(
        m4a.clone() + m4b.clone(),
        m4a.clone() + &m4b,
        "Matrix4 + Matrix4 must equal Matrix4 + &Matrix4"
    );
}

/// Check determinant category exclusivity and count dyadic zeros
/// directly by row and column. The first out-of-range index must yield
/// no count and no classification.
macro_rules! check_lanes {
    ($matrix:ident, $facts:ident, $n:literal) => {{
        let hint = $facts.determinant_schedule_hint();
        assert_eq!(
            u8::from(hint.requires_generic_real_fallback())
                + u8::from(hint.is_shape_driven())
                + u8::from(hint.is_exact_rational_driven()),
            1,
            "one determinant category"
        );
        let mut columns = [0_u32; $n];
        let mut any_zero_row = false;
        let mut any_zero_column = false;
        for row in 0..$n {
            let mut count = 0;
            for (column, value) in $matrix[row].iter().enumerate() {
                if *value == Real::zero() {
                    count += 1;
                    columns[column] += 1;
                }
            }
            assert_eq!($facts.row_known_zero_count(row), Some(count));
            assert_eq!($facts.row_is_known_zero(row), Some(count == $n));
            any_zero_row |= count == $n;
        }
        for (column, count) in columns.into_iter().enumerate() {
            assert_eq!($facts.column_known_zero_count(column), Some(count));
            assert_eq!($facts.column_is_known_zero(column), Some(count == $n));
            any_zero_column |= count == $n;
        }
        assert_eq!($facts.has_known_zero_row(), any_zero_row);
        assert_eq!($facts.has_known_zero_column(), any_zero_column);
        assert_eq!(
            $facts.has_known_zero_lane(),
            any_zero_row || any_zero_column
        );
        assert_eq!($facts.row_known_zero_count($n), None);
        assert_eq!($facts.column_known_zero_count($n), None);
        assert_eq!($facts.row_is_known_zero($n), None);
        assert_eq!($facts.column_is_known_zero($n), None);
    }};
}

/// Check 3D lane counts against the input and reject index 3.
/// Exactly one determinant category must apply. Transform tags are
/// checked for consistency with related flags, without a geometric oracle.
fn assert_matrix3_fact_helpers(matrix: &Matrix3, facts: Matrix3StructuralFacts) {
    check_lanes!(matrix, facts, 3);
    match facts.transform_kind {
        Matrix3TransformKind::Identity => assert!(facts.is_identity),
        Matrix3TransformKind::AffineTranslation => assert!(facts.is_affine_translation),
        Matrix3TransformKind::AffineDiagonalLinear => assert!(facts.is_affine),
        Matrix3TransformKind::Affine => assert!(facts.is_affine),
        Matrix3TransformKind::Projective => assert!(!facts.is_affine),
    }
}

/// Check 4D lane counts against the input and reject index 4.
/// Exactly one determinant category must apply. Transform tags are
/// checked for consistency with related flags, without a geometric oracle.
fn assert_matrix4_fact_helpers(matrix: &Matrix4, facts: Matrix4StructuralFacts) {
    check_lanes!(matrix, facts, 4);
    match facts.transform_kind {
        Matrix4TransformKind::Identity => assert!(facts.is_identity),
        Matrix4TransformKind::SignedPermutation => assert!(facts.signed_permutation.is_some()),
        Matrix4TransformKind::AffineTranslation => assert!(facts.is_affine_translation),
        Matrix4TransformKind::AffineDiagonalLinear => {
            assert!(facts.is_affine);
            assert!(facts.linear_is_diagonal);
        }
        Matrix4TransformKind::Affine => assert!(facts.is_affine),
        Matrix4TransformKind::Projective => {
            assert!(!facts.is_affine);
            assert!(facts.signed_permutation.is_none());
        }
    }
}

/// Replay zero matrices, invertible triangular left operands and
/// noncommuting right operands. Swapping two rows of the 3D identity
/// supplies an invertible divisor whose first scalar is zero.
#[test]
fn replay_matrix_domains() {
    use arbitrary::Unstructured;
    assert_eq!(Input::size_hint(0).0, 0);
    matrix_fuzz(Input::arbitrary_take_rest(Unstructured::new(&[])).unwrap());
    let bytes = support::integer_bytes(&[
        // Two 3×3 matrices in row order.
        2, 1, 0, 0, 3, 2, 0, 0, 5, 0, 1, 0, 1, 0, 0, 0, 0, 1,
        // Two 4×4 matrices in row order.
        1, 2, 0, 0, 0, 3, 0, 0, 0, 0, 2, 4, 0, 0, 0, 1, -1, 0, 0, 0, 1, 2, 0, 0, 0, 0, 1, 0, 0, 0,
        0, 1, // Vector3 then Vector4.
        1, 2, 3, 4, 5, 6, 7,
    ]);
    let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
    assert_eq!(input.m3a.determinant(), Real::from(30));
    assert_eq!(input.m3b.determinant(), Real::from(-1));
    assert_eq!(input.m4a.determinant(), Real::from(6));
    assert_eq!(input.m4b.determinant(), Real::from(-2));
    assert_eq!(input.m4b[1][0], Real::one());
    assert_eq!(input.v4[3], Real::from(7));
    matrix_fuzz(input);

    // Nonzero singular inputs with no zero rows or columns.
    let repeated = support::integer_bytes(&[1; 57]);
    let input = Input::arbitrary_take_rest(Unstructured::new(&repeated)).unwrap();
    assert_eq!(input.m3a.determinant(), Real::zero());
    assert_eq!(input.m4a.determinant(), Real::zero());
    matrix_fuzz(input);
}
