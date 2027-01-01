//! Independent small determinants and sparse convolution over a selected base.

use super::*;
use crate::algebraic_fiber::tests::{real, represented_root};

/// Check the signed two-by-two determinant against −2 and reject the matrix with one missing
/// entry.
#[test]
fn local_two_by_two_determinant_checks_sign_and_matrix_length() {
    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        policy,
    );
    let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
    let constant = |value| {
        vec![
            LocalFieldElement::from_polynomial(vec![real(value)], &field)
                .expect("constant local coefficient"),
        ]
    };
    let entries = vec![constant(1), constant(2), constant(3), constant(4)];
    let actual = determinant(&entries, 2, None, &mut field).expect("valid two-by-two determinant");

    assert_eq!(actual.len(), 1);
    assert_eq!(actual[0].numerator, vec![real(-2)]);
    assert!(actual[0].denominator.is_none());
    assert_eq!(field.certainty, Certainty::Exact);
    assert!(matches!(
        determinant(&entries[..3], 2, None, &mut field),
        Err(LocalFieldError::Undecided)
    ));
}

/// Square 1 + u² and verify all five coefficients, including structural zeros at the two odd
/// powers.
#[test]
fn local_image_convolution_preserves_sparse_zero_slots() {
    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        policy,
    );
    let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
    let one =
        LocalFieldElement::from_polynomial(vec![Real::one()], &field).expect("unit coefficient");
    let sparse = vec![
        one.clone(),
        LocalFieldElement::constant(Real::zero()).unwrap(),
        one,
    ];
    let product = multiply(&sparse, &sparse, &mut field).expect("sparse local convolution");

    assert_eq!(product.len(), 5);
    assert_eq!(product[0].numerator, vec![Real::one()]);
    assert!(local_field_element_is_structurally_zero(&product[1]));
    assert_eq!(product[2].numerator, vec![real(2)]);
    assert!(local_field_element_is_structurally_zero(&product[3]));
    assert_eq!(product[4].numerator, vec![Real::one()]);
    assert!(
        product
            .iter()
            .all(|coefficient| coefficient.denominator.is_none())
    );
    assert_eq!(field.certainty, Certainty::Exact);
}

/// For A with diagonal u and off-diagonal rows (1,2), (3,0), (1,4),
/// expansion gives det(tI−A) = (t−u)³ − 5(t−u) − 24. Check every
/// coefficient with u free and with u²=u. The quotient determinant
/// also exercises the independent rational pivot at column one.
#[test]
fn characteristic_coefficients_keep_the_free_and_idempotent_variables_distinct() {
    let row = |values: &[i64]| {
        values
            .iter()
            .map(|&n| LocalFieldElement::constant(real(n)).unwrap())
            .collect::<LocalPolynomial>()
    };
    let matrix = [
        row(&[0, 1]),
        row(&[1]),
        row(&[2]),
        row(&[3]),
        row(&[0, 1]),
        row(&[0]),
        row(&[1]),
        row(&[4]),
        row(&[0, 1]),
    ];
    let fiber = row(&[0, -1, 1]);
    let export = |p| {
        local_fiber_to_bivariate(p, CurveResultantParameter::First)
            .unwrap()
            .unwrap()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(vec![real(-2), real(0), real(1)], real(1), real(2), policy);
        for (modulus, linear, constant, expected) in [
            (
                None,
                row(&[-5, 0, 3]),
                row(&[-24, 5, 0, -1]),
                row(&[24, -5, 0, 1]),
            ),
            (
                Some(fiber.as_slice()),
                row(&[-5, 3]),
                row(&[-24, 4]),
                row(&[24, -4]),
            ),
        ] {
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            assert_eq!(
                characteristic_polynomial(&matrix, 3, modulus, &mut field)
                    .unwrap()
                    .into_iter()
                    .map(export)
                    .collect::<Vec<_>>(),
                [row(&[1]), row(&[0, -3]), linear, constant].map(export)
            );
            assert_eq!(
                export(determinant(&matrix, 3, modulus, &mut field).unwrap()),
                export(expected)
            );
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}
