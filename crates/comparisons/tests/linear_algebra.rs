//! Compare rational complex results exactly and vector and matrix observations
//! in binary64. Independently verify exact inverse identities and keep the
//! native column-pivot discrepancy separate from no-swap cases.

use exactcore_hyper_comparison::linear::{
    MatrixBinary, VectorBinary, bareiss_determinant_projection, bareiss_inverse_projection,
    matrix_binary_projection, matrix_transpose_projection, vector_binary_projection,
    vector_cross3_projection, vector_dot_projection, vector_norm_projection,
};
use exactcore_hyper_comparison::{ComplexBinary, area2, complex_binary, complex_norm_squared};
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

/// Require a rational normal form for the complex arithmetic result.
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

/// Lay out nine exact integers in row-major order to match the native buffer.
fn matrix3(values: [i64; 9]) -> Matrix3 {
    Matrix3::new([
        [r(values[0]), r(values[1]), r(values[2])],
        [r(values[3]), r(values[4]), r(values[5])],
        [r(values[6]), r(values[7]), r(values[8])],
    ])
}

/// Lay out sixteen exact integers in row-major order to match the native buffer.
fn matrix4(values: [i64; 16]) -> Matrix4 {
    Matrix4::new([
        [r(values[0]), r(values[1]), r(values[2]), r(values[3])],
        [r(values[4]), r(values[5]), r(values[6]), r(values[7])],
        [r(values[8]), r(values[9]), r(values[10]), r(values[11])],
        [r(values[12]), r(values[13]), r(values[14]), r(values[15])],
    ])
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
        (("123/97", "-41/53"), ("-19/29", "23/31")),
    ];

    for (left, right) in cases {
        let a = Complex::new(rr(left.0), rr(left.1));
        let b = Complex::new(rr(right.0), rr(right.1));
        let operations = [
            (ComplexBinary::Add, &a + &b),
            (ComplexBinary::Subtract, &a - &b),
            (ComplexBinary::Multiply, &a * &b),
            (ComplexBinary::Divide, (&a / &b).unwrap()),
        ];

        for (operation, hyper) in operations {
            let (core_re, core_im) = complex_binary(operation, left, right).unwrap();
            assert_exact_text(&hyper.re, &core_re, &format!("{operation:?}.re"));
            assert_exact_text(&hyper.im, &core_im, &format!("{operation:?}.im"));
        }

        let core_norm = complex_norm_squared(left.0, left.1).unwrap();
        assert_exact_text(&a.norm_squared(), &core_norm, "complex norm squared");
    }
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
        a2.norm().to_f64_lossy().unwrap(),
        "vector2 norm",
    );
    assert_close(
        area2([0, 0, left2[0], left2[1], right2[0], right2[1]]),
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
        a3.norm().to_f64_lossy().unwrap(),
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
        a4.norm().to_f64_lossy().unwrap(),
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
                (vector.norm_squared(), vector.norm())
            }
            3 => {
                let vector = Vector3::new([r(values[0]), r(values[1]), r(values[2])]);
                (vector.norm_squared(), vector.norm())
            }
            4 => {
                let vector = Vector4::new([r(values[0]), r(values[1]), r(values[2]), r(values[3])]);
                (vector.norm_squared(), vector.norm())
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
        let inverse = a.clone().inverse().unwrap();
        assert_eq!(&a * &inverse, Matrix3::identity());
        assert_eq!(&inverse * &a, Matrix3::identity());
        let expected_inverse: Vec<f64> =
            output_block.iter().map(|value| value / core_det).collect();
        assert_real_vector(&expected_inverse, &flatten3(&inverse), "matrix3 inverse");
    } else {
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
        let inverse = a.clone().inverse().unwrap();
        assert_eq!(&a * &inverse, Matrix4::identity());
        assert_eq!(&inverse * &a, Matrix4::identity());
        let expected_inverse: Vec<f64> =
            output_block.iter().map(|value| value / core_det).collect();
        assert_real_vector(&expected_inverse, &flatten4(&inverse), "matrix4 inverse");
    } else {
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
}

/// A failed pivot search leaves a zero block, even for rank n−1.
/// The cofactor formula gives [[4,−2],[−2,1]] for this singular square.
#[test]
fn failed_pivot_block_is_not_an_adjugate() {
    let a = [1, 2, 2, 4];
    let report = bareiss_inverse_projection(&a).unwrap();
    assert_eq!(report.reported_determinant, 0.);
    assert_eq!(report.output_block, [0.; 4]);
    assert_ne!(report.output_block, [4., -2., -2., 1.]);
    let singleton = bareiss_inverse_projection(&[0]).unwrap();
    assert_eq!(singleton.reported_determinant, 0.);
    assert_eq!(singleton.output_block, [0.]);
    let unit = bareiss_inverse_projection(&[-3]).unwrap();
    assert_eq!(unit.reported_determinant, -3.);
    assert_eq!(unit.output_block, [1.]);
}

/// The augmented routine can report zero alongside a nonzero block.
/// Check the exact determinant and both inverse products independently
/// on the original column-pivot counterexample.
#[test]
fn pivoted_observations_cannot_decide_singularity() {
    let values = [0, 0, -1, 0, 1, 0, 1, 0, 0];
    let a = matrix3(values);
    assert_eq!(a.determinant(), r(1));
    let inverse = a.clone().inverse().unwrap();
    assert_eq!(&a * &inverse, Matrix3::identity());
    assert_eq!(&inverse * &a, Matrix3::identity());
    let report = bareiss_inverse_projection(&values).unwrap();
    assert_eq!(report.reported_determinant, 0.);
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
