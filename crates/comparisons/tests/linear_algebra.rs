//! Compare rational complex results exactly and vector and matrix observations
//! in binary64. Independently verify exact inverse identities and keep the
//! native column-pivot discrepancy separate from no-swap cases.

use exactcore_hyper_comparison::linear::{
    InverseCheck, MatrixBinary, VectorBinary, bareiss_determinant_projection,
    bareiss_inverse_projection, matrix_binary_projection, matrix_transpose_projection,
    vector_binary_projection, vector_cross3_projection, vector_dot_projection,
    vector_norm_projection,
};
use exactcore_hyper_comparison::matrix_benchmark::{self as matrices, matrix3, matrix4};
use exactcore_hyper_comparison::{
    complex::{self, Binary},
    determinants::determinant2_projection,
};
use hyperlattice::{Complex, Matrix3, Matrix4, Rational, Real, Vector2, Vector3, Vector4};
use proptest::prelude::*;

/// Embed one integer component exactly.
fn r(value: i64) -> Real {
    value.into()
}

/// Parse a fixture fraction as an exact real component.
fn rr(text: &str) -> Real {
    Real::new(text.parse::<Rational>().unwrap())
}

/// Require a rational normal form for the exact arithmetic result.
fn exact(value: &Real) -> Rational {
    value
        .exact_rational_normal_form()
        .unwrap_or_else(|| panic!("expected exact rational, got {value}"))
}

/// Compare the native fraction with the exact rational component, identifying the operation on failure.
fn assert_exact_text(value: &Real, expected: &str, context: &str) {
    assert_eq!(
        exact(value),
        expected.parse::<Rational>().unwrap(),
        "{context}"
    );
}

/// Bound the finite projection difference by 2e-12 times the maximum of one and the two magnitudes.
fn assert_close(left: f64, right: f64, context: &str) {
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        left.is_finite() && right.is_finite() && (left - right).abs() <= 2.0e-12 * scale,
        "{context}: exactCore={left:.17e}, Hyperlattice={right:.17e}"
    );
}

/// Require equal component counts and check finite projections in storage order.
fn assert_real_vector(core: &[f64], hyper: &[Real], context: &str) {
    assert_eq!(core.len(), hyper.len());
    for (index, (core, hyper)) in core.iter().zip(hyper).enumerate() {
        assert_close(
            *core,
            hyper.to_f64_lossy().unwrap(),
            &format!("{context}[{index}]"),
        );
    }
}

/// Copy all three rows in order for component-wise observation.
fn flatten3(matrix: &Matrix3) -> Vec<Real> {
    matrix.0.iter().flatten().cloned().collect()
}

/// Copy all four rows in order for component-wise observation.
fn flatten4(matrix: &Matrix4) -> Vec<Real> {
    matrix.0.iter().flatten().cloned().collect()
}

#[test]
/// Check both Cartesian components and squared norm as fractions, using nonzero right operands.
fn complex_cartesian_arithmetic_and_norm_match() {
    let cases = [
        (("1/3", "-2/5"), ("7/11", "13/17")),
        (("0", "1"), ("1", "0")),
        (("8", "10"), ("0", "-2")),
        (("1", "1"), ("1", "-1")),
        (("123/97", "-41/53"), ("-19/29", "23/31")),
    ];

    for (left, right) in cases {
        let a = Complex::new(rr(left.0), rr(left.1));
        let b = Complex::new(rr(right.0), rr(right.1));
        let operations = [
            (Binary::Add, &a + &b),
            (Binary::Subtract, &a - &b),
            (Binary::Multiply, &a * &b),
            (Binary::Divide, (&a / &b).unwrap()),
        ];

        for (operation, hyper) in operations {
            let (core_re, core_im) = complex::binary(operation, left, right).unwrap();
            assert_exact_text(&hyper.re, &core_re, &format!("{operation:?}.re"));
            assert_exact_text(&hyper.im, &core_im, &format!("{operation:?}.im"));
        }

        let core_norm = complex::norm_squared(left).unwrap();
        assert_exact_text(&a.norm_squared(), &core_norm, "complex norm squared");
    }
}

/// Check denominator rejection before complex zero detection, then
/// exercise exact base conversion and division on the imaginary axis.
#[test]
fn cartesian_divisors_and_normalization() {
    let a = ("010", "0xA");
    for (b, status) in [(("0", "0/2"), -3), (("0", "1/0"), -4), (("0", "2\0"), -4)] {
        let error = complex::binary(Binary::Divide, a, b).unwrap_err();
        assert_eq!((error.operation, error.status), ("complex_binary", status));
        assert_eq!(
            complex::binary(Binary::Divide, a, ("0", "-2")).unwrap(),
            ("-5".into(), "4".into())
        );
    }
    assert_eq!(complex::norm_squared(("0", "0")).unwrap(), "0");
    assert_eq!(complex::norm_squared(("1", "1")).unwrap(), "2");
    assert_eq!(
        complex::binary(Binary::Multiply, ("1", "1"), ("1", "-1")).unwrap(),
        ("2".into(), "0".into())
    );
    assert_eq!(
        complex::binary(Binary::Add, ("6/-4", "0"), ("0", "0")).unwrap(),
        ("-3/2".into(), "0".into())
    );
}

#[test]
/// Compare component arithmetic, dot products and lengths, with the planar wedge and spatial cross product.
fn vector_arithmetic_dot_norm_wedge_and_cross_match() {
    let left2 = [3, -4];
    let right2 = [7, 11];
    let a2 = Vector2::new(left2.map(r));
    let b2 = Vector2::new(right2.map(r));
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Add, &left2, &right2).unwrap(),
        &(&a2 + &b2).0,
        "vector2 add",
    );
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Subtract, &left2, &right2).unwrap(),
        &(&a2 - &b2).0,
        "vector2 subtract",
    );
    assert_close(
        vector_dot_projection(&left2, &right2).unwrap(),
        a2.dot(&b2).to_f64_lossy().unwrap(),
        "vector2 dot",
    );
    assert_close(
        vector_norm_projection(&left2).unwrap(),
        a2.magnitude().unwrap().to_f64_lossy().unwrap(),
        "vector2 norm",
    );
    assert_close(
        determinant2_projection([0, 0, left2[0], left2[1], right2[0], right2[1]]).unwrap(),
        a2.wedge(&b2).to_f64_lossy().unwrap(),
        "vector2 wedge",
    );

    let left3 = [3, -4, 5];
    let right3 = [7, 11, -13];
    let a3 = Vector3::new(left3.map(r));
    let b3 = Vector3::new(right3.map(r));
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Add, &left3, &right3).unwrap(),
        &(&a3 + &b3).0,
        "vector3 add",
    );
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Subtract, &left3, &right3).unwrap(),
        &(&a3 - &b3).0,
        "vector3 subtract",
    );
    assert_close(
        vector_dot_projection(&left3, &right3).unwrap(),
        a3.dot(&b3).to_f64_lossy().unwrap(),
        "vector3 dot",
    );
    assert_close(
        vector_norm_projection(&left3).unwrap(),
        a3.magnitude().unwrap().to_f64_lossy().unwrap(),
        "vector3 norm",
    );
    assert_real_vector(
        &vector_cross3_projection(left3, right3).unwrap(),
        &a3.cross(&b3).0,
        "vector3 cross",
    );

    let left4 = [3, -4, 5, -6];
    let right4 = [7, 11, -13, 17];
    let a4 = Vector4::new(left4.map(r));
    let b4 = Vector4::new(right4.map(r));
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Add, &left4, &right4).unwrap(),
        &(&a4 + &b4).0,
        "vector4 add",
    );
    assert_real_vector(
        &vector_binary_projection(VectorBinary::Subtract, &left4, &right4).unwrap(),
        &(&a4 - &b4).0,
        "vector4 subtract",
    );
    assert_close(
        vector_dot_projection(&left4, &right4).unwrap(),
        a4.dot(&b4).to_f64_lossy().unwrap(),
        "vector4 dot",
    );
    assert_close(
        vector_norm_projection(&left4).unwrap(),
        a4.magnitude().unwrap().to_f64_lossy().unwrap(),
        "vector4 norm",
    );
}

#[test]
/// Compare the self-dot and Euclidean norm in dimensions two through four, including zero vectors.
fn vector_squared_norm_and_zero_vectors_match() {
    let vectors: [&[i64]; 4] = [&[0, 0], &[0, 0, 0], &[3, 4, 0], &[1, -2, 3, -4]];
    for values in vectors {
        let core_squared = vector_dot_projection(values, values).unwrap();
        let core_norm = vector_norm_projection(values).unwrap();
        let (hyper_squared, hyper_norm) = match values.len() {
            2 => {
                let vector = Vector2::new([r(values[0]), r(values[1])]);
                (vector.norm_squared(), vector.magnitude().unwrap())
            }
            3 => {
                let vector = Vector3::new([r(values[0]), r(values[1]), r(values[2])]);
                (vector.norm_squared(), vector.magnitude().unwrap())
            }
            4 => {
                let vector = Vector4::new([r(values[0]), r(values[1]), r(values[2]), r(values[3])]);
                (vector.norm_squared(), vector.magnitude().unwrap())
            }
            _ => unreachable!(),
        };
        assert_close(
            core_squared,
            hyper_squared.to_f64_lossy().unwrap(),
            "squared norm",
        );
        assert_close(core_norm, hyper_norm.to_f64_lossy().unwrap(), "norm");
    }
}

/// Compare row-major operations and the inverse from a no-swap native block. Check both exact products or the zero divisor.
fn check_matrix3(left: [i64; 9], right: [i64; 9]) {
    let a = matrix3(left);
    let b = matrix3(right);
    for (operation, hyper) in [
        (MatrixBinary::Add, &a + &b),
        (MatrixBinary::Subtract, &a - &b),
        (MatrixBinary::Multiply, &a * &b),
    ] {
        assert_real_vector(
            &matrix_binary_projection(operation, &left, &right).unwrap(),
            &flatten3(&hyper),
            &format!("matrix3 {operation:?}"),
        );
    }
    assert_real_vector(
        &matrix_transpose_projection(&left).unwrap(),
        &flatten3(&a.transpose()),
        "matrix3 transpose",
    );
    assert_close(
        bareiss_determinant_projection(&left).unwrap(),
        a.determinant().to_f64_lossy().unwrap(),
        "matrix3 determinant",
    );

    let report = bareiss_inverse_projection(&left).unwrap();
    let core_det = report.reported_determinant;
    let output_block = report.output_block;
    let determinant = a.determinant();
    assert_close(
        core_det,
        determinant.to_f64_lossy().unwrap(),
        "augmented Bareiss scalar",
    );
    if determinant != r(0) {
        assert_eq!(report.inverse_check, InverseCheck::Verified);
        let inverse = a.clone().inverse().unwrap();
        assert_eq!(&a * &inverse, Matrix3::identity());
        assert_eq!(&inverse * &a, Matrix3::identity());
        let expected_inverse: Vec<f64> =
            output_block.iter().map(|value| value / core_det).collect();
        assert_real_vector(&expected_inverse, &flatten3(&inverse), "matrix3 inverse");
    } else {
        assert_eq!(report.inverse_check, InverseCheck::ZeroDivisor);
        assert_eq!(a.inverse(), Err(hyperlattice::Problem::DivideByZero));
    }
}

/// Check four-dimensional matrix operations, both exact inverse products and the singular error.
fn check_matrix4(left: [i64; 16], right: [i64; 16]) {
    let a = matrix4(left);
    let b = matrix4(right);
    for (operation, hyper) in [
        (MatrixBinary::Add, &a + &b),
        (MatrixBinary::Subtract, &a - &b),
        (MatrixBinary::Multiply, &a * &b),
    ] {
        assert_real_vector(
            &matrix_binary_projection(operation, &left, &right).unwrap(),
            &flatten4(&hyper),
            &format!("matrix4 {operation:?}"),
        );
    }
    assert_real_vector(
        &matrix_transpose_projection(&left).unwrap(),
        &flatten4(&a.transpose()),
        "matrix4 transpose",
    );
    assert_close(
        bareiss_determinant_projection(&left).unwrap(),
        a.determinant().to_f64_lossy().unwrap(),
        "matrix4 determinant",
    );

    let report = bareiss_inverse_projection(&left).unwrap();
    let core_det = report.reported_determinant;
    let output_block = report.output_block;
    let determinant = a.determinant();
    assert_close(
        core_det,
        determinant.to_f64_lossy().unwrap(),
        "augmented Bareiss scalar",
    );
    if determinant != r(0) {
        assert_eq!(report.inverse_check, InverseCheck::Verified);
        let inverse = a.clone().inverse().unwrap();
        assert_eq!(&a * &inverse, Matrix4::identity());
        assert_eq!(&inverse * &a, Matrix4::identity());
        let expected_inverse: Vec<f64> =
            output_block.iter().map(|value| value / core_det).collect();
        assert_real_vector(&expected_inverse, &flatten4(&inverse), "matrix4 inverse");
    } else {
        assert_eq!(report.inverse_check, InverseCheck::ZeroDivisor);
        assert_eq!(a.inverse(), Err(hyperlattice::Problem::DivideByZero));
    }
}

#[test]
/// Use one invertible matrix and one with a doubled first row as its second row.
fn matrix3_operations_determinant_and_inverse_match() {
    check_matrix3([2, -1, 3, 4, 0, 5, -2, 7, 1], [1, 2, 0, -3, 4, 1, 5, -2, 6]);
    check_matrix3([1, 2, 3, 2, 4, 6, 7, 8, 9], [9, 8, 7, 6, 5, 4, 3, 2, 1]);
}

#[test]
/// Exercise an invertible matrix and a rank-deficient matrix with proportional rows.
fn matrix4_operations_determinant_and_inverse_match() {
    check_matrix4(
        [2, 1, 0, 3, -1, 4, 2, 0, 5, 0, 3, 1, 2, -2, 1, 6],
        [1, 0, 2, -1, 3, 1, 0, 4, -2, 5, 1, 0, 0, 2, 3, 1],
    );
    check_matrix4(
        [1, 2, 3, 4, 2, 4, 6, 8, 0, 1, 0, 1, 5, 6, 7, 8],
        [8, 7, 6, 5, 4, 3, 2, 1, 1, 0, 1, 0, 2, 3, 4, 5],
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(128))]

    #[test]
    /// Require identical binary64 observations of small integer products and sums, all within exact range.
    fn vector3_integer_properties_match(left in prop::array::uniform3(-100_i64..=100), right in prop::array::uniform3(-100_i64..=100)) {
        let a = Vector3::new(left.map(r));
        let b = Vector3::new(right.map(r));
        prop_assert_eq!(vector_dot_projection(&left, &right).unwrap(), a.dot(&b).to_f64_lossy().unwrap());
        prop_assert_eq!(vector_cross3_projection(left, right).unwrap(), a.cross(&b).0.map(|value| value.to_f64_lossy().unwrap()));
        prop_assert_eq!(vector_binary_projection(VectorBinary::Add, &left, &right).unwrap(), (&a + &b).0.map(|value| value.to_f64_lossy().unwrap()));
        prop_assert_eq!(vector_binary_projection(VectorBinary::Subtract, &left, &right).unwrap(), (&a - &b).0.map(|value| value.to_f64_lossy().unwrap()));
    }

    #[test]
    /// Compare integer determinants with nonzero first and second leading minors to avoid native pivot swaps.
    fn matrix3_integer_determinants_match(values in prop::array::uniform9(-12_i64..=12)) {
        // CORE's legacy Bareiss implementation performs untracked column swaps.
        // Exercise its correctly implemented no-swap path here; the swap defect
        // is retained as a separate ignored characterization test below.
        prop_assume!(values[0] != 0);
        prop_assume!(values[0] * values[4] - values[1] * values[3] != 0);
        let core = bareiss_determinant_projection(&values).unwrap();
        let hyper = matrix3(values).determinant().to_f64_lossy().unwrap();
        prop_assert_eq!(core, hyper);
    }
}

#[test]
#[ignore = "known exactCorelib Bareiss column-pivot defect; run with --ignored to characterize"]
/// Preserve the determinant-one signed permutation that triggers the native pivot defect.
fn exactcore_matrix_determinant_loses_column_swap_sign_and_position() {
    let values = [0, 0, -1, 0, 1, 0, 1, 0, 0];
    let core = bareiss_determinant_projection(&values).unwrap();
    assert_eq!(matrix3(values).determinant(), r(1));
    let hyper = matrix3(values).determinant().to_f64_lossy().unwrap();
    assert_eq!(
        core, hyper,
        "exactCore currently returns 0 while the determinant is 1"
    );
}

/// A recursive sum of 65,536 expression nodes overflowed a 2 MiB
/// stack. The sum is 2¹⁶ and its positive root is exactly 2⁸.
#[test]
fn long_norm_projects_without_recursive_sum() {
    let values = vec![1_i64; 65_536];
    assert_eq!(vector_norm_projection(&values), Ok(256.));
    assert_eq!(vector_dot_projection(&values, &values), Ok(65_536.));
}

/// Form small exact differences before any projection. Rounding the
/// inputs independently would erase the unit in both products.
#[test]
fn large_integer_components_cancel_before_projection() {
    let x = i64::MIN;
    let y = i64::MAX;
    assert_eq!(vector_dot_projection(&[x, y], &[1, 1]), Ok(-1.0));
    assert_eq!(
        vector_cross3_projection([x, y, 0], [-1, 1, 0]),
        Ok([0., 0., -1.])
    );
    assert_eq!(
        vector_binary_projection(VectorBinary::Add, &[x], &[y]).unwrap(),
        [-1.]
    );
    assert_eq!(vector_norm_projection(&[x]), Ok(2.0_f64.powi(63)));
    assert_eq!(
        matrix_binary_projection(MatrixBinary::Multiply, &[x, y, 1, 0], &[1, 0, 1, 0]).unwrap(),
        [-1., 0., 1., 0.]
    );
    assert_eq!(bareiss_determinant_projection(&[x, y, -1, 1]), Ok(-1.0));
    // The rational projection can lose a low bit even on a 1x1 input.
    let odd = 9_007_199_254_740_995;
    let projected = bareiss_determinant_projection(&[odd]).unwrap();
    assert_ne!(projected as i64, odd);
    assert_eq!(projected, 9_007_199_254_740_994.0);
    let report = bareiss_inverse_projection(&[odd]).unwrap();
    assert_eq!(report.inverse_check, InverseCheck::Verified);
    assert_eq!(report.output_block, [1.0]);
    assert_eq!(report.reported_determinant, projected);
}

/// Column pivoting can return a nonzero scale unrelated to the block.
/// Even when the projected scale and pivot coincide, the exact product
/// retains the unit difference.
#[test]
fn nonzero_scale_does_not_certify_an_inverse() {
    let wrong = bareiss_inverse_projection(&[0, 1, 2, 3]).unwrap();
    assert_eq!(wrong.reported_determinant, 3.);
    assert_eq!(wrong.output_block, [-3., 1., 2., 0.]);
    assert_eq!(wrong.inverse_check, InverseCheck::FailedIdentity);

    let x = 1_i64 << 53;
    let rounded = bareiss_inverse_projection(&[0, 1, x + 1, x]).unwrap();
    assert_eq!(rounded.reported_determinant, x as f64);
    assert_eq!(rounded.output_block[2], rounded.reported_determinant);
    assert_eq!(rounded.inverse_check, InverseCheck::FailedIdentity);
}

/// Check both benchmark inverses entry by entry against signed cofactors
/// divided by the determinant. Each native block fits exactly in binary64.
#[test]
fn benchmark_inverses_match_cofactor_fractions() {
    for (input, entries, scale, cofactors) in [
        (
            &matrices::LEFT3[..],
            flatten3(&matrices::inverse_products3(&matrix3(matrices::LEFT3))),
            28,
            &[-35, 22, -5, -14, 8, 2, 28, -12, 4][..],
        ),
        (
            &matrices::LEFT4[..],
            flatten4(&matrices::inverse_products4(&matrix4(matrices::LEFT4))),
            267,
            &[
                64, -35, 36, -38, 73, 31, -9, -35, -114, 54, 36, 51, 22, 13, -21, 37,
            ][..],
        ),
    ] {
        let report = bareiss_inverse_projection(input).unwrap();
        assert_eq!(report.inverse_check, InverseCheck::Verified);
        assert_eq!(report.reported_determinant, f64::from(scale));
        assert_eq!(entries.len(), cofactors.len());
        assert_eq!(report.output_block.len(), cofactors.len());
        for (i, &numerator) in cofactors.iter().enumerate() {
            assert_eq!(report.output_block[i], f64::from(numerator));
            assert_exact_text(
                &entries[i],
                &format!("{numerator}/{scale}"),
                "inverse entry",
            );
        }
    }
}

/// A failed pivot search leaves a zero block, even for rank n−1.
/// The cofactor formula gives [[4,−2],[−2,1]] for this singular square.
#[test]
fn failed_pivot_block_is_not_an_adjugate() {
    let a = [1, 2, 2, 4];
    let report = bareiss_inverse_projection(&a).unwrap();
    assert_eq!(report.reported_determinant, 0.);
    assert_eq!(report.inverse_check, InverseCheck::ZeroDivisor);
    assert_eq!(report.output_block, [0.; 4]);
    assert_ne!(report.output_block, [4., -2., -2., 1.]);
    let singleton = bareiss_inverse_projection(&[0]).unwrap();
    assert_eq!(singleton.reported_determinant, 0.);
    assert_eq!(singleton.inverse_check, InverseCheck::ZeroDivisor);
    assert_eq!(singleton.output_block, [0.]);
    let unit = bareiss_inverse_projection(&[-3]).unwrap();
    assert_eq!(unit.reported_determinant, -3.);
    assert_eq!(unit.inverse_check, InverseCheck::Verified);
    assert_eq!(unit.output_block, [1.]);
}

/// Both native routines can report zero for an invertible input.
/// The augmented routine also returns a nonzero block.
/// Check the exact determinant and both inverse products independently
/// on the original column-pivot counterexample.
#[test]
fn pivoted_observations_cannot_decide_singularity() {
    let values = [0, 0, -1, 0, 1, 0, 1, 0, 0];
    let a = matrix3(values);
    assert_eq!(a.determinant(), r(1));
    assert_eq!(bareiss_determinant_projection(&values), Ok(0.));
    let inverse = a.clone().inverse().unwrap();
    assert_eq!(&a * &inverse, Matrix3::identity());
    assert_eq!(&inverse * &a, Matrix3::identity());
    let report = bareiss_inverse_projection(&values).unwrap();
    assert_eq!(report.reported_determinant, 0.);
    assert_eq!(report.inverse_check, InverseCheck::ZeroDivisor);
    assert_eq!(report.output_block, [0., 0., -1., 0., -1., 0., 1., 0., 0.]);
}

/// Swapping just the first two columns leaves the last pivot in place.
/// Both reports lose the odd permutation sign even when nonzero.
#[test]
fn bareiss_reports_lose_odd_swap_parity() {
    let values = [0, 1, 0, 1, 0, 0, 0, 0, 1];
    let a = matrix3(values);
    assert_eq!(a.determinant(), r(-1));
    assert_eq!(&a * &a, Matrix3::identity());
    assert_eq!(bareiss_determinant_projection(&values), Ok(1.));
    let report = bareiss_inverse_projection(&values).unwrap();
    assert_eq!(report.reported_determinant, 1.);
    assert_eq!(report.inverse_check, InverseCheck::Verified);
    assert_eq!(report.output_block, values.map(|v| v as f64));
}

/// (2⁶³−1)¹⁸ exceeds the largest finite binary64 number. Both native
/// calls must reject the observation without publishing infinity.
#[test]
fn oversized_determinant_has_no_finite_projection() {
    let mut a = [0; 18 * 18];
    for i in 0..18 {
        a[i * 18 + i] = i64::MAX;
    }
    assert_eq!(bareiss_determinant_projection(&a).unwrap_err().status, -7);
    assert_eq!(bareiss_inverse_projection(&a).unwrap_err().status, -7);
}

/// A unit upper bidiagonal matrix has determinant one. The inverse
/// reaches (−2⁶¹)¹⁷ in the top right corner. Removing the last edge
/// bounds every entry by 2⁹⁷⁶ and isolates the last diagonal entry.
#[test]
fn finite_divisor_does_not_guarantee_a_finite_block() {
    /// The smallest order with a path of 17 steps of magnitude 2⁶¹.
    const N: usize = 18;
    let mut a = [0; N * N];
    for i in 0..N {
        a[i * N + i] = 1;
        if i + 1 < N {
            a[i * N + i + 1] = 1_i64 << 61;
        }
    }
    assert_eq!(bareiss_determinant_projection(&a), Ok(1.0));
    assert_eq!(bareiss_inverse_projection(&a).unwrap_err().status, -7);

    a[(N - 2) * N + N - 1] = 0;
    let report = bareiss_inverse_projection(&a).unwrap();
    assert_eq!(report.inverse_check, InverseCheck::Verified);
    assert_eq!(report.reported_determinant, 1.0);
    assert_eq!(report.output_block.len(), N * N);
    for (k, entry) in report.output_block.into_iter().enumerate() {
        let (i, j) = (k / N, k % N);
        let expected = if i == j {
            1.0
        } else if i < j && j < N - 1 {
            (-2.0_f64).powi(61 * (j - i) as i32)
        } else {
            0.0
        };
        assert_eq!(entry, expected, "row {i}, column {j}");
    }
}
