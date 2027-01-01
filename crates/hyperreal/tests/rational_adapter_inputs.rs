//! Representation checks for specialized arithmetic, including inactive entries.
use hyperreal::{Problem, Rational, Real};

/// Exercise every position independently. A misplaced scale of one is
/// indistinguishable from the original coefficient after losing the basis.
fn substituted<'a, const N: usize>(
    one: &'a Real,
    other: &'a Real,
) -> impl Iterator<Item = [&'a Real; N]> {
    (0..N).map(move |i| {
        let mut values = [one; N];
        values[i] = other;
        values
    })
}

/// A symbolic factor in any position must survive the signed reduction.
/// Subtract one and add it back to consume the result as an exact scalar.
#[test]
fn signed_products_preserve_the_symbolic_basis() {
    let one = Real::one();
    for symbolic in [Real::pi(), Real::from(2).sqrt().unwrap()] {
        for (index, [a, b, c, d]) in substituted(&one, &symbolic).enumerate() {
            let terms = [[a, b], [c, d]];
            let signs = [index < 2, index >= 2];
            for result in [
                Real::exact_rational_signed_product_sum_known_exact(signs, terms),
                Real::exact_rational_signed_product_sum2_known_exact(signs, terms),
                Real::exact_rational_signed_product_sum_known_dyadic(signs, terms),
                Real::exact_rational_signed_product_sum_known_shared_denominator(signs, terms),
            ] {
                assert!(matches!(
                    result.certified_sign_until(-64),
                    hyperreal::CertifiedRealSign::Known {
                        sign: hyperreal::RealSign::Positive,
                        ..
                    }
                ));
                assert_eq!(
                    ((result + &one) - &symbolic).zero_status(),
                    hyperreal::ZeroKnowledge::Zero
                );
            }
        }
    }
}

/// Active odd denominators must use exact rational arithmetic, even if
/// the dyadic plan was requested. Check a mixed sum and cancellation.
#[test]
fn dyadic_products_recover_from_an_odd_denominator() {
    let third = Rational::fraction(1, 3).unwrap();
    let one = Rational::one();
    for (factor, expected) in [
        (&one, Rational::fraction(2, 3).unwrap()),
        (&third, Rational::zero()),
    ] {
        let terms = [[factor, &one], [&third, &one]];
        assert_eq!(
            Rational::signed_product_sum_known_dyadic([true, false], terms),
            expected
        );
        let values = terms.map(|row| row.map(|v| Real::new(v.clone())));
        assert_eq!(
            Real::exact_rational_signed_product_sum_known_dyadic(
                [true, false],
                values.each_ref().map(|r| r.each_ref())
            ),
            Real::new(expected)
        );
    }
}

/// The complex product has one rational and one symbolic component
/// when multiplying by the real unit. Division requires rational storage.
#[test]
fn complex_components_keep_their_basis() {
    let (one, zero, pi) = (Real::one(), Real::zero(), Real::pi());
    let rotated = Real::exact_rational_complex_product_known_exact([&one, &pi], [&zero, &one]);
    assert_eq!(rotated, (-pi.clone(), one.clone()));
    for pair in [[&one, &pi], [&pi, &one]] {
        for (left, right) in [(pair, [&one, &zero]), ([&one, &zero], pair)] {
            let (re, im) = Real::exact_rational_complex_product_known_exact(left, right);
            assert_eq!([&re, &im], pair);
            assert_eq!(
                Real::exact_rational_complex_quotient_known_exact(left, right),
                Err(Problem::StructureMismatch)
            );
        }
    }
    assert_eq!(
        Real::exact_rational_complex_quotient_known_exact([&pi, &one], [&zero, &zero]),
        Err(Problem::DivideByZero)
    );
}

/// Dyadic quotients, affine coordinates and parameters require both a
/// rational class and a power-of-two denominator, even at zero weight.
#[test]
fn dyadic_constructions_check_each_operand_before_reduction() {
    let zero = Real::zero();
    let one = Real::one();
    for other in [
        Real::pi(),
        Real::from(2).sqrt().unwrap(),
        Real::new(Rational::fraction(1, 3).unwrap()),
    ] {
        assert_eq!(
            Real::exact_rational_parameterized_point2_known_dyadic(
                [&one; 2],
                [&other; 2],
                &one,
                &zero
            ),
            Err(Problem::DivideByZero)
        );
        assert_eq!(
            Real::exact_rational_interpolate_point3_known_dyadic(
                [&other; 3],
                [&one; 3],
                &one,
                &zero
            ),
            Err(Problem::DivideByZero)
        );
        for [n, d] in substituted(&one, &other) {
            assert_eq!(
                Real::exact_rational_quotient_known_dyadic(n, d),
                Err(Problem::StructureMismatch)
            );
        }
        for [a, b, c, d, n, den] in substituted(&one, &other) {
            assert_eq!(
                Real::exact_rational_parameterized_point2_known_dyadic([a, b], [c, d], n, den),
                Err(Problem::StructureMismatch)
            );
        }
        for [a, b, c, d, e, f, n, den] in substituted(&one, &other) {
            assert_eq!(
                Real::exact_rational_interpolate_point3_known_dyadic([a, b, c], [d, e, f], n, den),
                Err(Problem::StructureMismatch)
            );
        }
        assert_eq!(
            Real::exact_rational_quotient_known_dyadic(&zero, &other),
            Err(Problem::StructureMismatch)
        );
        assert_eq!(
            Real::exact_rational_quotient_known_dyadic(&other, &zero),
            Err(Problem::DivideByZero)
        );
        assert_eq!(
            Real::exact_rational_parameterized_point2_known_dyadic(
                [&one; 2],
                [&other; 2],
                &zero,
                &one
            ),
            Err(Problem::StructureMismatch)
        );
        assert_eq!(
            Real::exact_rational_interpolate_point3_known_dyadic(
                [&one; 3],
                [&other; 3],
                &zero,
                &one
            ),
            Err(Problem::StructureMismatch)
        );
    }
}

/// A square inverse kernel borrowing all input entries and returning owned rows.
type Inverse<const N: usize> = fn([[&Real; N]; N]) -> Result<[[Real; N]; N], Problem>;

/// A single replacement in the identity leaves a nonsingular matrix.
/// For 1/3 the exact inverse has diagonal 3 or an off-diagonal −1/3.
fn inverse_entries<const N: usize>(exact: Inverse<N>, dyadic: Inverse<N>) {
    let identity: [[Real; N]; N] =
        std::array::from_fn(|i| std::array::from_fn(|j| Real::from(i32::from(i == j))));
    let third = Real::new(Rational::fraction(1, 3).unwrap());
    let pi = Real::pi();
    for i in 0..N {
        for j in 0..N {
            let mut matrix = identity.each_ref().map(|row| row.each_ref());
            matrix[i][j] = &pi;
            assert_eq!(exact(matrix), Err(Problem::StructureMismatch));
            assert_eq!(dyadic(matrix), Err(Problem::StructureMismatch));
            matrix[i][j] = &third;
            assert_eq!(dyadic(matrix), Err(Problem::StructureMismatch));
            let mut expected = identity.clone();
            expected[i][j] = if i == j {
                Real::from(3)
            } else {
                -third.clone()
            };
            assert_eq!(exact(matrix).unwrap(), expected);
        }
    }
}

/// Exercise all entries of both inverse sizes, including sparse paths.
#[test]
fn inverse_checks_precede_cofactor_shortcuts() {
    inverse_entries(
        Real::exact_rational_matrix3_inverse_known_exact,
        Real::exact_rational_matrix3_inverse_known_dyadic,
    );
    inverse_entries(
        Real::exact_rational_matrix4_inverse_known_exact,
        Real::exact_rational_matrix4_inverse_known_dyadic,
    );
}

/// Normalization distinguishes an empty dimension, a zero direction,
/// and a vector outside the rational representation.
#[test]
fn normalization_has_typed_input_failures() {
    assert_eq!(
        Real::exact_rational_normalize_known_exact([]),
        Err(Problem::DimensionMismatch)
    );
    assert_eq!(
        Real::exact_rational_normalize_known_exact([&Real::zero()]),
        Err(Problem::DivideByZero)
    );
    for values in substituted::<3>(&Real::one(), &Real::pi()) {
        assert_eq!(
            Real::exact_rational_normalize_known_exact(values),
            Err(Problem::StructureMismatch)
        );
    }
}
